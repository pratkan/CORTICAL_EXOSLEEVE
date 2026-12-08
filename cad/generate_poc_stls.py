import math
import struct
from pathlib import Path
import numpy as np


def write_binary_stl(path: Path, triangles: list[tuple[np.ndarray, np.ndarray, np.ndarray]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    header = b"CORTICAL_EXOSLEEVE_PARAMETRIC_CAD".ljust(80, b" ")
    with path.open("wb") as f:
        f.write(header)
        f.write(struct.pack("<I", len(triangles)))
        for v0, v1, v2 in triangles:
            n = np.cross(v1 - v0, v2 - v0)
            norm = np.linalg.norm(n)
            if norm > 1e-12:
                n = n / norm
            else:
                n = np.array([0.0, 0.0, 0.0])
            f.write(struct.pack("<3f3f3f3fH", *n, *v0, *v1, *v2, 0))


def add_hollow_cylinder(tris, cx, cy, z0, z1, r_in, r_out, segs=64):
    """Generates a watertight hollow cylindrical shell centered at (cx, cy)."""
    angles = np.linspace(0.0, 2.0 * math.pi, segs + 1)
    for k in range(segs):
        a0, a1 = angles[k], angles[k + 1]
        c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        p_o0b = np.array([cx + r_out * c0, cy + r_out * s0, z0])
        p_o1b = np.array([cx + r_out * c1, cy + r_out * s1, z0])
        p_o0t = np.array([cx + r_out * c0, cy + r_out * s0, z1])
        p_o1t = np.array([cx + r_out * c1, cy + r_out * s1, z1])

        p_i0b = np.array([cx + r_in * c0, cy + r_in * s0, z0])
        p_i1b = np.array([cx + r_in * c1, cy + r_in * s1, z0])
        p_i0t = np.array([cx + r_in * c0, cy + r_in * s0, z1])
        p_i1t = np.array([cx + r_in * c1, cy + r_in * s1, z1])

        # Outer wall
        tris.append((p_o0b, p_o1b, p_o1t))
        tris.append((p_o0b, p_o1t, p_o0t))
        # Inner wall
        tris.append((p_i1b, p_i0b, p_i1t))
        tris.append((p_i0b, p_i0t, p_i1t))
        # Top cap
        tris.append((p_i0t, p_o0t, p_o1t))
        tris.append((p_i0t, p_o1t, p_i1t))
        # Bottom cap
        tris.append((p_o0b, p_i0b, p_o1b))
        tris.append((p_i0b, p_i1b, p_o1b))


def add_box(tris, x0, x1, y0, y1, z0, z1):
    p = [
        np.array([x0, y0, z0]), np.array([x1, y0, z0]),
        np.array([x1, y1, z0]), np.array([x0, y1, z0]),
        np.array([x0, y0, z1]), np.array([x1, y0, z1]),
        np.array([x1, y1, z1]), np.array([x0, y1, z1]),
    ]
    faces = [
        (0, 2, 1), (0, 3, 2),  # bottom
        (4, 5, 6), (4, 6, 7),  # top
        (0, 1, 5), (0, 5, 4),  # front
        (2, 3, 7), (2, 7, 6),  # back
        (0, 4, 7), (0, 7, 3),  # left
        (1, 2, 6), (1, 6, 5),  # right
    ]
    for a, b, c in faces:
        tris.append((p[a], p[b], p[c]))


def build_poc01_saddle(out_dir: Path) -> Path:
    """
    POC-01 Anti-Torque Dual-Bore Clamp (mm):
      - Bore 1: MAL 20x75 aluminum barrel (OD 24.0 mm -> 24.3 mm slip fit, 4.5 mm PETG/PLA+ wall)
      - Bore 2: 10 mL Spring Accumulator sleeve (OD 17.5 mm -> 17.8 mm slip fit)
      - Center-to-center spacing: 28.0 mm bridged by 10 mm structural web
      - Height: 22.0 mm (print 2x to mount top & bottom of cylinder)
    """
    tris = []
    add_hollow_cylinder(tris, cx=0.0, cy=0.0, z0=0.0, z1=22.0, r_in=12.15, r_out=16.65, segs=72)
    add_hollow_cylinder(tris, cx=28.0, cy=0.0, z0=0.0, z1=22.0, r_in=8.90, r_out=12.90, segs=64)
    add_box(tris, x0=13.5, x1=19.5, y0=-6.0, y1=6.0, z0=0.0, z1=22.0)  # rigid bridge web
    add_box(tris, x0=-24.0, x1=-15.5, y0=-4.5, y1=4.5, z0=0.0, z1=22.0)  # mounting lug for valve bracket
    out = out_dir / "poc01_strut_accumulator_saddle.stl"
    write_binary_stl(out, tris)
    return out


def build_poc05_capstan(out_dir: Path) -> Path:
    """
    POC-05 Euler-Eytelwein Capstan Drum (mm):
      - Working wrap diameter: 25.0 mm (for 2.5 turns of 1.5 mm UHMWPE/steel cable, e^(mu*theta) ~ 31.6x)
      - Central shaft bore: 8.15 mm (fits standard M8 Grade 10.9 bolt / 608ZZ bearing shaft)
      - Retention flanges: 34.0 mm OD x 3.5 mm thick on top & bottom
      - Total drum height: 28.0 mm
    """
    tris = []
    add_hollow_cylinder(tris, cx=0.0, cy=0.0, z0=0.0, z1=3.5, r_in=4.08, r_out=17.0, segs=72)    # bottom flange
    add_hollow_cylinder(tris, cx=0.0, cy=0.0, z0=3.5, z1=24.5, r_in=4.08, r_out=12.5, segs=72)   # 25mm capstan core
    add_hollow_cylinder(tris, cx=0.0, cy=0.0, z0=24.5, z1=28.0, r_in=4.08, r_out=17.0, segs=72)  # top flange
    out = out_dir / "poc05_capstan_drum_25mm.stl"
    write_binary_stl(out, tris)
    return out


if __name__ == "__main__":
    stl_dir = Path("cad/stl")
    p1 = build_poc01_saddle(stl_dir)
    p5 = build_poc05_capstan(stl_dir)
    print(f"[OK] Generated 3D-printable STLs:\n  - {p1}\n  - {p5}")
