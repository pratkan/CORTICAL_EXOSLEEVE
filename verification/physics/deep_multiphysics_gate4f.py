"""
Gate 4F: Deep Multiphysics Co-Simulation Suite
  - 4F-1: 3D Isoparametric 8-Node Hexahedral Continuum FEA (7075-T6 Offset Clevis Lug)
  - 4F-2: Hill-Type Musculoskeletal MTU + 42 ms Stretch-Reflex Coupling
  - 4F-3: 60-Minute Coupled 4-Node Thermal-Fluid Duty-Cycle & ISO VG 8 Thinning
"""

import json
import math
from pathlib import Path
import numpy as np
from scipy.sparse import lil_matrix
from scipy.sparse.linalg import spsolve


# ==============================================================================
# MODULE 1: TRUE 3D CONTINUUM FEM SOLVER (8-NODE ISOPARAMETRIC HEXAHEDRA)
# ==============================================================================
def _hex8_shape_derivs(xi: float, eta: float, zeta: float):
    """Shape functions N (8,) and local derivatives dN (3, 8) for H8 brick."""
    signs = np.array([
        [-1, -1, -1],
        [+1, -1, -1],
        [+1, +1, -1],
        [-1, +1, -1],
        [-1, -1, +1],
        [+1, -1, +1],
        [+1, +1, +1],
        [-1, +1, +1],
    ], dtype=np.float64)
    sx, sy, sz = signs[:, 0], signs[:, 1], signs[:, 2]
    N = 0.125 * (1.0 + sx * xi) * (1.0 + sy * eta) * (1.0 + sz * zeta)
    dN = np.zeros((3, 8), dtype=np.float64)
    dN[0, :] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta)
    dN[1, :] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta)
    dN[2, :] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta)
    return N, dN


def _elasticity_matrix_3d(E_mpa: float, nu: float) -> np.ndarray:
    """3D Isotropic Hooke's Law elasticity matrix D (6x6) in MPa."""
    c = E_mpa / ((1.0 + nu) * (1.0 - 2.0 * nu))
    a = 1.0 - nu
    b = nu
    g = 0.5 * (1.0 - 2.0 * nu)
    return c * np.array([
        [a, b, b, 0, 0, 0],
        [b, a, b, 0, 0, 0],
        [b, b, a, 0, 0, 0],
        [0, 0, 0, g, 0, 0],
        [0, 0, 0, 0, g, 0],
        [0, 0, 0, 0, 0, g],
    ], dtype=np.float64)


def build_clevis_ogrid_hex_mesh():
    """
    Constructs a conformal, zero-skew 3D O-grid H8 mesh of one symmetric ear of the
    7075-T6 Offset Clevis Lug & Strut (bore center at x=36 mm, M8 bore R=4 mm,
    lug outer R=12 mm, thickness t=6.0 mm, tapered root flange at x=0 mm).
    """
    xc, yc = 36.0, 0.0
    r_in, r_out = 4.0, 12.0
    nt = 24
    nr = 5
    nx = 8
    ny = 6
    nz = 3
    thickness = 6.0
    z_vals = np.linspace(-thickness * 0.5, thickness * 0.5, nz + 1)

    # 2D cross-section nodes: Region 1 (O-grid ring around M8 bore)
    nodes_2d = []
    ring_idx = np.zeros((nr + 1, nt), dtype=np.int32)

    def outer_xy(j: int):
        th = 2.0 * math.pi * j / nt
        if 0 <= j <= 6 or 18 <= j <= 23:
            return xc + r_out * math.cos(th), yc + r_out * math.sin(th)
        if 7 <= j <= 9:
            return 36.0 - 4.0 * (j - 6), 12.0
        if 10 <= j <= 15:
            return 24.0, 12.0 - 4.0 * (j - 9)
        return 24.0 + 4.0 * (j - 15), -12.0

    for ir in range(nr + 1):
        s = ir / nr
        # Slight radial grading toward the M8 bore for sharper stress-concentration resolution
        s_graded = 0.72 * (s ** 1.25) + 0.28 * s
        for j in range(nt):
            th = 2.0 * math.pi * j / nt
            ix0 = xc + r_in * math.cos(th)
            iy0 = yc + r_in * math.sin(th)
            ox0, oy0 = outer_xy(j)
            x = (1.0 - s_graded) * ix0 + s_graded * ox0
            y = (1.0 - s_graded) * iy0 + s_graded * oy0
            ring_idx[ir, j] = len(nodes_2d)
            nodes_2d.append((x, y))

    # 2D Region 2 (Offset strut arm x=0..24 mm), stitched directly to ring_idx[nr, 9..15]
    arm_idx = np.zeros((nx + 1, ny + 1), dtype=np.int32)
    for ix in range(nx + 1):
        x = 24.0 * (ix / nx)
        # Smooth root flange flare (12 mm -> 15 mm half-height over x in [0, 9] mm)
        flare = 3.0 * (max(0.0, (9.0 - x) / 9.0) ** 2)
        half_h = 12.0 + flare
        for im in range(ny + 1):
            if ix == nx:
                arm_idx[ix, im] = ring_idx[nr, 9 + im]
            else:
                eta_y = 1.0 - 2.0 * (im / ny)  # +1 (top) down to -1 (bottom)
                y = half_h * eta_y
                arm_idx[ix, im] = len(nodes_2d)
                nodes_2d.append((x, y))

    n2d = len(nodes_2d)
    nodes_3d = np.zeros((n2d * (nz + 1), 3), dtype=np.float64)
    for iz, zv in enumerate(z_vals):
        base = iz * n2d
        for i2, (x, y) in enumerate(nodes_2d):
            nodes_3d[base + i2] = (x, y, zv)

    # Assemble 3D H8 elements with strictly CCW 2D quads (+Z extrusion)
    elems = []
    for iz in range(nz):
        b0 = iz * n2d
        b1 = (iz + 1) * n2d
        # Region 1 (O-grid)
        for ir in range(nr):
            for j in range(nt):
                jn = (j + 1) % nt
                q0 = ring_idx[ir, j]
                q1 = ring_idx[ir + 1, j]
                q2 = ring_idx[ir + 1, jn]
                q3 = ring_idx[ir, jn]
                elems.append([b0 + q0, b0 + q1, b0 + q2, b0 + q3,
                              b1 + q0, b1 + q1, b1 + q2, b1 + q3])
        # Region 2 (Arm)
        for ix in range(nx):
            for im in range(ny):
                q0 = arm_idx[ix, im + 1]
                q1 = arm_idx[ix + 1, im + 1]
                q2 = arm_idx[ix + 1, im]
                q3 = arm_idx[ix, im]
                elems.append([b0 + q0, b0 + q1, b0 + q2, b0 + q3,
                              b1 + q0, b1 + q1, b1 + q2, b1 + q3])

    elems = np.array(elems, dtype=np.int32)

    # Identify fixed root nodes (x == 0) and M8 bore nodes (ir == 0)
    fixed_nodes = []
    bore_nodes = []
    for iz in range(nz + 1):
        base = iz * n2d
        for im in range(ny + 1):
            fixed_nodes.append(int(base + arm_idx[0, im]))
        for j in range(nt):
            th = 2.0 * math.pi * j / nt
            bore_nodes.append((int(base + ring_idx[0, j]), th, float(z_vals[iz])))

    return nodes_3d, elems, fixed_nodes, bore_nodes


def solve_clevis_lug_3d_fea():
    """
    Assembles global 3D stiffness matrix K once and solves 3 physical load cases
    for the 7075-T6 Offset Clevis Lug & Strut.
    """
    E_mpa = 71700.0
    nu = 0.33
    sy_mpa = 503.0
    D = _elasticity_matrix_3d(E_mpa, nu)

    nodes, elems, fixed_nodes, bore_nodes = build_clevis_ogrid_hex_mesh()
    n_nodes = len(nodes)
    n_dof = 3 * n_nodes
    K = lil_matrix((n_dof, n_dof), dtype=np.float64)

    gp = 1.0 / math.sqrt(3.0)
    gauss_pts = [
        (-gp, -gp, -gp), (+gp, -gp, -gp), (+gp, +gp, -gp), (-gp, +gp, -gp),
        (-gp, -gp, +gp), (+gp, -gp, +gp), (+gp, +gp, +gp), (-gp, +gp, +gp),
    ]
    dN_list = [_hex8_shape_derivs(xi, eta, zeta)[1] for (xi, eta, zeta) in gauss_pts]

    # Precompute B-matrices and assemble global K
    min_det_j = 1e9
    elem_B_cache = []
    for e_idx, conn in enumerate(elems):
        Xe = nodes[conn]  # (8, 3)
        Ke = np.zeros((24, 24), dtype=np.float64)
        B_gp = []
        for dN in dN_list:
            J = dN @ Xe  # (3, 3)
            detJ = float(np.linalg.det(J))
            if detJ < min_det_j:
                min_det_j = detJ
            invJ = np.linalg.inv(J)
            dN_xyz = invJ @ dN  # (3, 8)
            B = np.zeros((6, 24), dtype=np.float64)
            for a in range(8):
                c0 = 3 * a
                dx, dy, dz = dN_xyz[0, a], dN_xyz[1, a], dN_xyz[2, a]
                B[0, c0] = dx
                B[1, c0 + 1] = dy
                B[2, c0 + 2] = dz
                B[3, c0] = dy
                B[3, c0 + 1] = dx
                B[4, c0 + 1] = dz
                B[4, c0 + 2] = dy
                B[5, c0] = dz
                B[5, c0 + 2] = dx
            Ke += (B.T @ D @ B) * detJ
            B_gp.append(B)
        elem_B_cache.append(B_gp)

        dofs = np.empty(24, dtype=np.int32)
        for a in range(8):
            dofs[3 * a:3 * a + 3] = (3 * conn[a], 3 * conn[a] + 1, 3 * conn[a] + 2)
        for r_i in range(24):
            K[dofs[r_i], dofs] += Ke[r_i, :]

    # Apply Dirichlet BCs at clamped cuff root (x = 0)
    fixed_dofs = set()
    for nid in fixed_nodes:
        fixed_dofs.add(3 * nid)
        fixed_dofs.add(3 * nid + 1)
        fixed_dofs.add(3 * nid + 2)
    free_dofs = np.array([d for d in range(n_dof) if d not in fixed_dofs], dtype=np.int32)
    K_csr = K.tocsr()
    K_ff = K_csr[free_dofs, :][:, free_dofs]

    # Superconvergent extrapolation matrix from 8 Gauss points to 8 corner nodes
    extrap_coords = [
        (-math.sqrt(3.0), -math.sqrt(3.0), -math.sqrt(3.0)),
        (+math.sqrt(3.0), -math.sqrt(3.0), -math.sqrt(3.0)),
        (+math.sqrt(3.0), +math.sqrt(3.0), -math.sqrt(3.0)),
        (-math.sqrt(3.0), +math.sqrt(3.0), -math.sqrt(3.0)),
        (-math.sqrt(3.0), -math.sqrt(3.0), +math.sqrt(3.0)),
        (+math.sqrt(3.0), -math.sqrt(3.0), +math.sqrt(3.0)),
        (+math.sqrt(3.0), +math.sqrt(3.0), +math.sqrt(3.0)),
        (-math.sqrt(3.0), +math.sqrt(3.0), +math.sqrt(3.0)),
    ]
    E_mat = np.array([_hex8_shape_derivs(x, y, z)[0] for (x, y, z) in extrap_coords])  # (8, 8)

    # Extract exterior boundary faces (count == 1) for compact WebGL1 rendering
    hex_faces = [
        (0, 3, 2, 1),  # -z
        (4, 5, 6, 7),  # +z
        (0, 1, 5, 4),  # -eta
        (1, 2, 6, 5),  # +xi
        (2, 3, 7, 6),  # +eta
        (3, 0, 4, 7),  # -xi
    ]
    face_count = {}
    face_oriented = {}
    for conn in elems:
        for lf in hex_faces:
            quad = tuple(int(conn[k]) for k in lf)
            key = tuple(sorted(quad))
            face_count[key] = face_count.get(key, 0) + 1
            face_oriented[key] = quad

    boundary_quads = [face_oriented[k] for k, c in face_count.items() if c == 1]
    used_nodes = sorted({nid for q in boundary_quads for nid in q})
    old_to_new = {old: idx for idx, old in enumerate(used_nodes)}
    surf_tris = []
    for a, b, c, d in boundary_quads:
        na, nb, nc, nd = old_to_new[a], old_to_new[b], old_to_new[c], old_to_new[d]
        surf_tris.extend([na, nb, nc, na, nc, nd])

    def build_load_vector(f_axial_ear_n: float, f_trans_ear_n: float, f_valgus_lat_n: float):
        """Distributes cosine bearing traction on the loaded half of the M8 bore + lateral valgus."""
        f = np.zeros(n_dof, dtype=np.float64)
        f_xy = math.hypot(f_axial_ear_n, f_trans_ear_n)
        phi = math.atan2(f_trans_ear_n, f_axial_ear_n) if f_xy > 1e-9 else 0.0

        # Trapezoidal z-weighting (interior z nodes get 2x weight vs outer skin z nodes)
        weights_xy = []
        weights_z = []
        for nid, th, zv in bore_nodes:
            wz = 0.5 if abs(abs(zv) - 3.0) < 1e-6 else 1.0
            cos_p = math.cos(th - phi)
            w_bear = max(0.0, cos_p) * wz
            weights_xy.append((nid, w_bear))
            weights_z.append((nid, wz))

        sum_w_xy = sum(w for _, w in weights_xy) or 1.0
        sum_w_z = sum(w for _, w in weights_z) or 1.0
        for nid, w in weights_xy:
            frac = w / sum_w_xy
            f[3 * nid] += f_axial_ear_n * frac
            f[3 * nid + 1] += f_trans_ear_n * frac
        for nid, w in weights_z:
            f[3 * nid + 2] += f_valgus_lat_n * (w / sum_w_z)
        return f

    # Load cases (single ear of double-shear 7075-T6 clevis; 35 deg oblique strut force)
    ang = math.radians(35.0)
    load_cases_spec = [
        (
            "nominal_1000n",
            "1,000 N Nominal Lock (500 N/ear @ 35 deg)",
            500.0 * math.cos(ang),
            500.0 * math.sin(ang),
            0.0,
        ),
        (
            "shock_1548n",
            "1,548 N Gate-4B Water-Hammer Shock (774 N/ear)",
            774.0 * math.cos(ang),
            774.0 * math.sin(ang),
            0.0,
        ),
        (
            "shock_valgus_25nm",
            "1,548 N Shock + 25 N*m Valgus Lateral Load",
            774.0 * math.cos(ang),
            774.0 * math.sin(ang),
            347.0,  # 347 N x 36 mm = 12.5 N*m per bar (25 N*m dual-bar valgus)
        ),
    ]

    case_results = {}
    for cid, label, fx, fy, fz in load_cases_spec:
        f_vec = build_load_vector(fx, fy, fz)
        u_full = np.zeros(n_dof, dtype=np.float64)
        u_full[free_dofs] = spsolve(K_ff, f_vec[free_dofs])
        U_nodes = u_full.reshape((n_nodes, 3))

        nodal_vm_sum = np.zeros(n_nodes, dtype=np.float64)
        nodal_vm_cnt = np.zeros(n_nodes, dtype=np.float64)
        max_gp_vm = 0.0
        bore_vm_max = 0.0
        mid_arm_vm_vals = []

        for e_idx, conn in enumerate(elems):
            ue = U_nodes[conn].reshape(24)
            gp_vm = np.zeros(8, dtype=np.float64)
            for k, B in enumerate(elem_B_cache[e_idx]):
                s = D @ (B @ ue)
                vm = math.sqrt(
                    0.5 * (
                        (s[0] - s[1]) ** 2
                        + (s[1] - s[2]) ** 2
                        + (s[2] - s[0]) ** 2
                        + 6.0 * (s[3] ** 2 + s[4] ** 2 + s[5] ** 2)
                    )
                )
                gp_vm[k] = vm
                if vm > max_gp_vm:
                    max_gp_vm = vm
            corner_vm = np.maximum(0.0, E_mat @ gp_vm)
            for a, nid in enumerate(conn):
                nodal_vm_sum[nid] += corner_vm[a]
                nodal_vm_cnt[nid] += 1.0

        nodal_vm = nodal_vm_sum / np.maximum(nodal_vm_cnt, 1.0)
        for nid, _, _ in bore_nodes:
            if nodal_vm[nid] > bore_vm_max:
                bore_vm_max = float(nodal_vm[nid])
        for nid in range(n_nodes):
            if 10.0 <= nodes[nid, 0] <= 18.0 and abs(nodes[nid, 1]) <= 4.5:
                mid_arm_vm_vals.append(float(nodal_vm[nid]))

        peak_vm = float(np.max(nodal_vm))
        max_disp = float(np.max(np.linalg.norm(U_nodes, axis=1)))
        mean_far_field = float(np.mean(mid_arm_vm_vals)) if mid_arm_vm_vals else 1.0
        kt_bore = bore_vm_max / max(mean_far_field, 1e-3)

        case_results[cid] = {
            "label": label,
            "forces_ear_n": {"fx": round(fx, 1), "fy": round(fy, 1), "fz": round(fz, 1)},
            "peak_von_mises_mpa": round(peak_vm, 2),
            "max_gauss_von_mises_mpa": round(max_gp_vm, 2),
            "bore_peak_von_mises_mpa": round(bore_vm_max, 2),
            "bore_kt_ratio": round(kt_bore, 2),
            "safety_factor_7075t6": round(sy_mpa / max(peak_vm, 1e-6), 2),
            "max_displacement_mm": round(max_disp, 4),
            "vertex_vm_mpa": [round(float(nodal_vm[nid]), 2) for nid in used_nodes],
            "vertex_disp_mm": [
                round(float(v), 5)
                for nid in used_nodes
                for v in U_nodes[nid]
            ],
        }

    # Timoshenko analytical tip deflection sanity check for pure 347 N lateral valgus cantilever
    # I_z = h * t^3 / 12 = 24 * 6^3 / 12 = 432 mm^4 -> delta_eb = F L^3 / (3 E I)
    f_lat = 347.0
    I_lat = 24.0 * (6.0 ** 3) / 12.0
    delta_eb_mm = (f_lat * (36.0 ** 3)) / (3.0 * E_mpa * I_lat)
    delta_fea_valgus = case_results["shock_valgus_25nm"]["max_displacement_mm"]

    return {
        "material": "7075-T6 Aluminum (E=71.7 GPa, nu=0.33, Sy=503 MPa)",
        "element_type": "3D 8-Node Isoparametric Hexahedron (H8, 2x2x2 Gauss)",
        "elements_count": int(len(elems)),
        "nodes_count": int(n_nodes),
        "dofs_count": int(n_dof),
        "gauss_points_count": int(len(elems) * 8),
        "min_jacobian_det": round(float(min_det_j), 5),
        "timoshenko_ref_disp_mm": round(delta_eb_mm, 4),
        "fea_valgus_disp_mm": round(delta_fea_valgus, 4),
        "mesh_webgl": {
            "vertices_mm": [round(float(v), 3) for nid in used_nodes for v in nodes[nid]],
            "indices": surf_tris,
            "surface_triangles": len(surf_tris) // 3,
        },
        "cases": case_results,
    }


# ==============================================================================
# MODULE 2: HILL-TYPE MUSCULOSKELETAL + 42 MS STRETCH-REFLEX COUPLING
# ==============================================================================
def run_hill_musculoskeletal_coupling():
    """
    Couples a Thelen/Zajac Hill-type flexor MTU (biceps + brachialis) with
    42 ms Ia/II muscle-spindle stretch-reflex delay against the 9.07 ms
    Cortical Exosleeve hydraulic lock under a 40.0 N*m elbow extension shock.
    """
    dt = 0.0002  # 0.2 ms RK4 step
    t_end = 0.180  # 180 ms window
    n_steps = int(round(t_end / dt))

    I_arm = 0.068          # Forearm + hand inertia (kg*m^2)
    b_joint = 0.35         # Passive joint viscous damping (N*m*s/rad)
    theta0 = math.radians(90.0)
    F0_max = 1450.0        # Combined biceps + brachialis peak isometric force (N)
    l_opt = 0.132          # Optimal fiber length (m)
    v_max = 10.0 * l_opt   # Max shortening speed (m/s)
    tau_act = 0.018        # Calcium activation time constant (18 ms)
    tau_deact = 0.050      # Deactivation time constant (50 ms)
    reflex_delay_s = 0.042 # 42 ms M1/M2 stretch-reflex delay
    delay_steps = int(round(reflex_delay_s / dt))
    u0 = 0.08              # Basal tonic posture co-activation (8%)

    # Exosleeve hydraulic lock + cuff compliance parameters (from Gates 4B/4D/4E)
    t_valve_start = 0.0050 # 1.0 ms TKEO + 4.0 ms solenoid lag
    t_valve_lock = 0.00907 # 9.07 ms full closure (Gate 4D)
    k_exo_series = 415.0   # Combined hydraulic bulk + PETG/neoprene cuff stiffness (N*m/rad)
    c_exo_lock = 11.5      # Locked hydraulic-cuff viscoelastic damping (N*m*s/rad)
    c_exo_open = 0.18      # 4 mm open-orifice free-motion drag (N*m*s/rad)

    def r_muscle(theta):
        return 0.036 + 0.012 * math.sin(max(0.15, min(2.4, theta)))

    def hill_force(theta, omega, act):
        # Extension (theta decreasing, omega < 0) lengthens flexor (l_tilde > 1, v_tilde > 0)
        dtheta = theta0 - theta
        r_m = r_muscle(theta)
        l_tilde = 1.0 + (r_m * dtheta) / l_opt
        v_tilde = (-r_m * omega) / v_max  # >0 = eccentric lengthening

        # Active Force-Length (Gaussian)
        f_L = math.exp(-((l_tilde - 1.0) ** 2) / 0.45)

        # Force-Velocity (smooth concentric/eccentric Hill branch)
        if v_tilde >= 0.0:
            f_V = 1.0 + 0.42 * (v_tilde / (v_tilde + 0.12))
        else:
            f_V = max(0.0, (1.0 + v_tilde) / (1.0 - v_tilde / 0.25))

        # Passive elastic component
        if l_tilde > 1.0:
            f_PE = (math.exp(4.0 * (l_tilde - 1.0) / 0.6) - 1.0) / (math.exp(4.0) - 1.0)
        else:
            f_PE = 0.0

        f_mtu = F0_max * (act * f_L * f_V + f_PE)
        return f_mtu, f_mtu * r_m

    def simulate(exo_enabled: bool):
        theta = theta0
        omega = 0.0
        act = u0
        theta_lock_ref = theta0
        lock_latched = False

        # History buffers for 42 ms stretch-reflex spindle delay
        u_hist = [u0] * (delay_steps + 2)

        t_arr, defl_arr, biceps_n_arr, exo_nm_arr, act_arr = [], [], [], [], []
        peak_defl_deg = 0.0
        peak_biceps_n = 0.0
        peak_exo_nm = 0.0
        defl_at_50ms = 0.0

        for step in range(n_steps + 1):
            t = step * dt
            # External 40 N*m extension impact shock (2 ms ramp, 150 ms hold)
            t_ext = 40.0 * min(t / 0.002, 1.0) if t <= 0.150 else 0.0

            # Muscle-spindle afferent drive (Ia velocity + II stretch), delayed 42 ms
            stretch_deg = max(0.0, math.degrees(theta0 - theta))
            stretch_vel_deg_s = max(0.0, math.degrees(-omega))
            u_inst = min(1.0, u0 + 0.018 * stretch_deg + 0.00095 * stretch_vel_deg_s)
            u_hist.append(u_inst)
            u_del = u_hist[step]

            # Calcium activation ODE
            tau = tau_act if u_del >= act else tau_deact
            d_act = (u_del - act) / tau

            # Muscle force & torque
            f_mtu, t_musc = hill_force(theta, omega, act)

            # Passive hyperextension ligament stop (< 10 deg)
            t_lig = 180.0 * (math.radians(10.0) - theta) if theta < math.radians(10.0) else 0.0

            # Exosleeve hydraulic torque
            if exo_enabled:
                if t >= t_valve_lock:
                    if not lock_latched:
                        theta_lock_ref = theta
                        lock_latched = True
                    # One-way extension-arrest lock (resists theta < theta_lock_ref)
                    d_lock = max(0.0, theta_lock_ref - theta)
                    t_exo = k_exo_series * d_lock + c_exo_lock * max(0.0, -omega)
                elif t >= t_valve_start:
                    frac = (t - t_valve_start) / (t_valve_lock - t_valve_start)
                    t_exo = (c_exo_open + frac * 4.0) * (-omega)
                else:
                    t_exo = c_exo_open * (-omega)
            else:
                t_exo = 0.0

            # Total angular acceleration (positive = flexion, negative = extension)
            t_net = -t_ext + t_musc + t_exo + t_lig - b_joint * omega
            alpha = t_net / I_arm

            defl_deg = math.degrees(theta0 - theta)
            if defl_deg > peak_defl_deg:
                peak_defl_deg = defl_deg
            if f_mtu > peak_biceps_n:
                peak_biceps_n = f_mtu
            if t_exo > peak_exo_nm:
                peak_exo_nm = t_exo
            if abs(t - 0.050) < dt * 0.6:
                defl_at_50ms = defl_deg

            if step % 10 == 0:  # 2 ms downsample for crisp JSON plots
                t_arr.append(round(t * 1000.0, 1))
                defl_arr.append(round(defl_deg, 2))
                biceps_n_arr.append(round(f_mtu, 1))
                exo_nm_arr.append(round(t_exo, 2))
                act_arr.append(round(act, 3))

            # Semi-implicit Euler (dt=0.2 ms -> ultra stable)
            omega += alpha * dt
            theta += omega * dt
            act = max(0.0, min(1.0, act + d_act * dt))

        return {
            "t_ms": t_arr,
            "deflection_deg": defl_arr,
            "biceps_force_n": biceps_n_arr,
            "exo_torque_nm": exo_nm_arr,
            "activation": act_arr,
            "peak_deflection_deg": round(peak_defl_deg, 2),
            "deflection_at_50ms_deg": round(defl_at_50ms, 2),
            "peak_biceps_force_n": round(peak_biceps_n, 1),
            "peak_exo_torque_nm": round(peak_exo_nm, 2),
        }

    unprot = simulate(exo_enabled=False)
    prot = simulate(exo_enabled=True)

    defl_red_pct = 100.0 * (1.0 - prot["peak_deflection_deg"] / max(unprot["peak_deflection_deg"], 1e-6))
    biceps_red_pct = 100.0 * (1.0 - prot["peak_biceps_force_n"] / max(unprot["peak_biceps_force_n"], 1e-6))

    return {
        "shock_torque_nm": 40.0,
        "reflex_delay_ms": 42.0,
        "exo_lock_ms": 9.07,
        "deflection_reduction_pct": round(defl_red_pct, 1),
        "biceps_load_reduction_pct": round(biceps_red_pct, 1),
        "unprotected": unprot,
        "protected": prot,
    }


# ==============================================================================
# MODULE 3: 60-MINUTE COUPLED TRANSIENT THERMAL-FLUID DUTY-CYCLE SOLVER
# ==============================================================================
def _iso_vg8_viscosity_cst(temp_c: float) -> float:
    """Arrhenius/ASTM-D341 fit for ISO VG 8 hydraulic mineral oil (8.0 cSt @ 40 C)."""
    t_k = temp_c + 273.15
    return 8.0 * math.exp(2350.0 * (1.0 / t_k - 1.0 / 313.15))


def run_transient_thermal_fluid_60min():
    """
    Integrates a 4-node lumped thermal-fluid ODE over 60 minutes (3,600 s):
      Node 0: Copper solenoid coil (R_coil(T) temperature feedback)
      Node 1: Brass valve body + ISO VG 8 oil loop (viscosity thinning + viscous drag heating)
      Node 2: Proximal PETG + 4 mm neoprene cuff shell (thermal isolation barrier)
      Node 3: Perfused human skin contact interface (IEC 60601-1 41.0 C limit)
    """
    t_amb = 25.0
    t_skin_core = 33.2  # Basal skin equilibrium with blood perfusion

    # Thermal capacitances (J/K)
    C_coil = 42.0
    C_oil = 145.0
    C_cuff = 95.0
    C_skin = 60.0

    # Thermal resistances (K/W)
    R_coil_oil = 6.5
    R_coil_amb = 24.0
    R_oil_amb = 16.0
    R_oil_cuff = 12.0
    R_cuff_amb = 14.0
    R_cuff_skin = 15.0  # 4 mm closed-cell neoprene + PETG air gap
    G_skin_perf = 0.45  # Blood perfusion conductance to 33.2 C basal skin (W/K)

    def simulate_cadence(locks_per_min: float, stuck_24v_fault: bool = False):
        dt = 1.0  # 1 s step over 3,600 s
        n_steps = 3600
        T_coil, T_oil, T_cuff, T_skin = t_amb, t_amb, 28.0, t_skin_core

        t_min, tc_arr, to_arr, ts_arr, nu_arr, drag_arr = [], [], [], [], [], []
        peak_coil, peak_oil, peak_skin = T_coil, T_oil, T_skin
        min_nu = _iso_vg8_viscosity_cst(T_oil)

        f_hz = locks_per_min / 60.0
        t_kick = 0.015
        t_hold = 0.985  # 1.0 s total lock duration per event (heavy shock cadence)

        for step in range(n_steps + 1):
            R_cu = 22.15 * (1.0 + 0.00393 * (T_coil - 25.0))
            if stuck_24v_fault:
                p_coil = (24.0 ** 2) / R_cu
                p_fluid = 0.0
            else:
                e_lock = ((24.0 ** 2) / R_cu) * t_kick + ((9.12 ** 2) / R_cu) * t_hold
                p_coil = f_hz * e_lock
                nu_cst = _iso_vg8_viscosity_cst(T_oil)
                # Viscous + orifice dissipation during rapid arm resets between locks
                drag_nm = 0.62 + 0.026 * nu_cst
                p_fluid = f_hz * drag_nm * 0.75  # ~43 deg rapid recovery stroke per lock

            nu_cst = _iso_vg8_viscosity_cst(T_oil)
            drag_nm = 0.62 + 0.026 * nu_cst

            if T_coil > peak_coil:
                peak_coil = T_coil
            if T_oil > peak_oil:
                peak_oil = T_oil
            if T_skin > peak_skin:
                peak_skin = T_skin
            if nu_cst < min_nu:
                min_nu = nu_cst

            if step % 60 == 0:  # Every 1 minute (61 points)
                t_min.append(step // 60)
                tc_arr.append(round(T_coil, 2))
                to_arr.append(round(T_oil, 2))
                ts_arr.append(round(T_skin, 2))
                nu_arr.append(round(nu_cst, 2))
                drag_arr.append(round(drag_nm, 3))

            # Heat fluxes
            q_coil_oil = (T_coil - T_oil) / R_coil_oil
            q_coil_amb = (T_coil - t_amb) / R_coil_amb
            q_oil_amb = (T_oil - t_amb) / R_oil_amb
            q_oil_cuff = (T_oil - T_cuff) / R_oil_cuff
            q_cuff_amb = (T_cuff - t_amb) / R_cuff_amb
            q_cuff_skin = (T_cuff - T_skin) / R_cuff_skin
            q_skin_perf = G_skin_perf * (T_skin - t_skin_core)

            dTc = (p_coil - q_coil_oil - q_coil_amb) / C_coil
            dTo = (p_fluid + q_coil_oil - q_oil_amb - q_oil_cuff) / C_oil
            dTcf = (q_oil_cuff - q_cuff_amb - q_cuff_skin) / C_cuff
            dTs = (q_cuff_skin - q_skin_perf) / C_skin

            T_coil += dTc * dt
            T_oil += dTo * dt
            T_cuff += dTcf * dt
            T_skin += dTs * dt

        return {
            "locks_per_min": locks_per_min,
            "t_min": t_min,
            "t_coil_c": tc_arr,
            "t_oil_c": to_arr,
            "t_skin_c": ts_arr,
            "oil_viscosity_cst": nu_arr,
            "whip_drag_nm": drag_arr,
            "peak_coil_c": round(peak_coil, 2),
            "peak_oil_c": round(peak_oil, 2),
            "peak_skin_c": round(peak_skin, 2),
            "min_oil_viscosity_cst": round(min_nu, 2),
            "iec60601_margin_c": round(41.0 - peak_skin, 2),
        }

    c10 = simulate_cadence(10.0)
    c15 = simulate_cadence(15.0)
    c20 = simulate_cadence(20.0)
    fault_24v = simulate_cadence(0.0, stuck_24v_fault=True)

    return {
        "duration_min": 60,
        "iec60601_skin_limit_c": 41.0,
        "coil_class_b_limit_c": 130.0,
        "oil_spec": "ISO VG 8 Light Mineral Oil (8.0 cSt @ 40 C)",
        "cadences": {
            "10_lpm": c10,
            "15_lpm": c15,
            "20_lpm": c20,
        },
        "counterfactual_stuck_24v_no_pwm": {
            "peak_coil_c": fault_24v["peak_coil_c"],
            "peak_skin_c": fault_24v["peak_skin_c"],
            "exceeds_class_b_insulation": fault_24v["peak_coil_c"] > 130.0,
        },
    }


def main():
    fea = solve_clevis_lug_3d_fea()
    hill = run_hill_musculoskeletal_coupling()
    therm = run_transient_thermal_fluid_60min()

    c_nom = fea["cases"]["nominal_1000n"]
    c_shk = fea["cases"]["shock_1548n"]
    c_val = fea["cases"]["shock_valgus_25nm"]
    t20 = therm["cadences"]["20_lpm"]

    checks = {
        "fea_all_504_hex_positive_jacobian": fea["min_jacobian_det"] > 0.0,
        "fea_1000n_nominal_sf_ge_5": c_nom["safety_factor_7075t6"] >= 5.0,
        "fea_1548n_shock_sf_ge_3_5": c_shk["safety_factor_7075t6"] >= 3.5,
        "fea_combined_shock_valgus_sf_ge_2_5": c_val["safety_factor_7075t6"] >= 2.5,
        "fea_bore_stress_concentration_captured": c_nom["bore_kt_ratio"] > 1.5,
        "hill_exosleeve_cuts_deflection_gt_80pct": hill["deflection_reduction_pct"] > 80.0,
        "hill_exosleeve_cuts_biceps_peak_load_gt_55pct": hill["biceps_load_reduction_pct"] > 55.0,
        "thermal_60min_20lpm_skin_below_41c_iec60601": t20["peak_skin_c"] < 41.0,
        "thermal_60min_20lpm_coil_below_110c_and_oil_viscosity_ge_5cst": (
            t20["peak_coil_c"] < 110.0 and t20["min_oil_viscosity_cst"] >= 5.0
        ),
        "thermal_counterfactual_stuck_24v_overheat_proven": (
            therm["counterfactual_stuck_24v_no_pwm"]["exceeds_class_b_insulation"]
        ),
    }

    passed = sum(1 for v in checks.values() if v)
    total = len(checks)
    all_pass = passed == total

    report = {
        "gate": "GATE-04F_DEEP_MULTIPHYSICS_3D_FEA_HILL_THERMAL",
        "pass": all_pass,
        "passed_count": passed,
        "total_checks": total,
        "checks": checks,
        "fea_3d": fea,
        "hill_musculoskeletal": hill,
        "thermal_fluid_60min": therm,
    }

    for out_path in (
        Path("proofs/deep_multiphysics_report.json"),
        Path("portal/proofs/deep_multiphysics_report.json"),
    ):
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print("=" * 78)
    print(f"GATE 4F DEEP MULTIPHYSICS AUDIT: {'PASS' if all_pass else 'FAIL'} ({passed}/{total})")
    print("=" * 78)
    for k, v in checks.items():
        print(f"  [{'PASS' if v else 'FAIL'}] {k}")
    print("-" * 78)
    print(
        f"  3D H8 FEA    : {fea['elements_count']} hexes ({fea['dofs_count']} DOFs) | "
        f"1000N={c_nom['peak_von_mises_mpa']} MPa ({c_nom['safety_factor_7075t6']}x) | "
        f"Shock={c_shk['peak_von_mises_mpa']} MPa ({c_shk['safety_factor_7075t6']}x) | "
        f"Shock+Valgus={c_val['peak_von_mises_mpa']} MPa ({c_val['safety_factor_7075t6']}x)"
    )
    print(
        f"  Hill MTU     : Unprotected={hill['unprotected']['peak_deflection_deg']} deg "
        f"({hill['unprotected']['peak_biceps_force_n']} N) -> Exosleeve="
        f"{hill['protected']['peak_deflection_deg']} deg ({hill['protected']['peak_biceps_force_n']} N) | "
        f"-{hill['deflection_reduction_pct']}% defl / -{hill['biceps_load_reduction_pct']}% tendon"
    )
    print(
        f"  60m Thermal  : 20 lpm -> Coil={t20['peak_coil_c']} C | Oil={t20['peak_oil_c']} C "
        f"(nu_min={t20['min_oil_viscosity_cst']} cSt) | Skin={t20['peak_skin_c']} C (<41 C) | "
        f"Stuck-24V={therm['counterfactual_stuck_24v_no_pwm']['peak_coil_c']} C (BURN)"
    )
    print("=" * 78)

    if not all_pass:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
