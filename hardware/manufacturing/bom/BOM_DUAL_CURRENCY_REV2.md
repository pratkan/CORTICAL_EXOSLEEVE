# Dual-Currency Manufacturing BOM — Cortical Exosleeve (Rev 2)

> **Pricing Disclaimer:** All INR and USD figures below are **planning estimates pending formal vendor RFQ** (not live distributor quotes). Verify currency exchange rate, CNC setup fees, GST/freight, and lead times before purchase orders.

* **1-Unit Prototype Total (Bhubaneswar / India Online Est.):** **INR 8,315** (includes PCB, electronics, CNC manifold & clevis, hydraulics, cuffs, and 3S LiPo)
* **50-Unit Pilot Total (DigiKey / McMaster / CNC Batch Est.):** **USD $207.54 / unit** (**USD $10,377.00** batch total)

| ID | Subsystem | Rev 2 Spec / MPN | Qty | 1-Unit BBSR Est (INR) | 50-Unit Est/Unit (USD) | Ext 50-Unit (USD) | Notes |
| :--- | :--- | :--- | :---: | ---: | ---: | ---: | :--- |
| `M-01` | Hydraulics | MAL 20x75-CA cyl (20mm bore, 75mm stroke, G1/8F, M8x1.25) | 1 | 750 | $14.50 | $725.00 | Rev 2 baseline |
| `M-02` | Hydraulics | 2W-040-08-NO 12V DC Normally-Open brass valve (4mm, G1/4F) | 1 | 1,050 | $22.00 | $1,100.00 | Rev 2 (replaces killed Rev 1 2V025) |
| `M-03` | Hydraulics | Custom CNC 6061-T6 Manifold Block (MFG-01, G1/8 BSPP) | 1 | 900 | $18.00 | $900.00 | Rev 2 REQ-27 (replaces FDM PETG-CF) |
| `M-04` | Hydraulics | SAE 100R7 1/4in 200-bar crimped hoses (2x ~250mm, BSPP) | 2 | 450 | $11.50 | $1,150.00 | High-P lock line |
| `M-05` | Hydraulics | Brass G1/8 run tee, hex nipple, barb + Dowty seals (10 pc) | 1 | 260 | $9.80 | $490.00 | BSPP face-seal pack |
| `M-06` | Hydraulics | 10 mL spring micro-accumulator (~1.5 bar low-P compensation) | 1 | 140 | $8.50 | $425.00 | Rod delta 3.77 mL |
| `M-07` | Hydraulics | 95A PU U-cups + PTFE backup rings (piston & rod) + Loctite 542 | 1 | 180 | $6.50 | $325.00 | Zero-extrusion @ 5.08 MPa |
| `M-08` | Hydraulics | ISO VG 8 light hydraulic oil (500 mL anti-foam mineral) | 1 | 180 | $4.20 | $210.00 | Rev 2 ISO VG 8 spec |
| `M-09` | Mechanics | SI8T/K M8x1.25 RH female rod-end bearing (PTFE lined) | 1 | 165 | $6.20 | $310.00 | Zero bending moment |
| `M-10` | Mechanics | CNC 6061-T6 Double-Shear Clevis Fork pair (MFG-02) | 1 | 700 | $15.00 | $750.00 | Rev 2 KILL-04 fix |
| `M-11` | Mechanics | M8x40 Gr 10.9 bolts (2x), Nyloc (4x), spacers, washers | 1 | 80 | $2.90 | $145.00 | Double-shear (replaces legacy M5) |
| `M-12` | Ergonomics | Non-structural forearm/bicep cuff shells (PETG-CF / Nylon-12) | 1 | 450 | $16.00 | $800.00 | Non-structural cuffs only (KILL-04) |
| `M-13` | Mechanics | CNC 6061-T6 Dual Brace Uprights, 6x20x240mm pair (MFG-03) | 1 | 600 | $14.00 | $700.00 | FEA Model C verified 6.0 mm plate |
| `E-01` | Electronics | 2-layer PCB (CORTICAL_EXOSLEEVE, HASL/ENIG, edge-cuts) | 1 | 250 | $3.50 | $175.00 | v2.0 Gerbers in CI (Rev 2 ECO done) |
| `E-02` | Electronics | ESP32-S3-DevKitC-1 (dual-core 240 MHz MCU) | 1 | 480 | $9.80 | $490.00 | Core 0 TKEO + Core 1 actuation |
| `E-03` | Electronics | INA333AIDGKR instrumentation amp (MSOP-8) | 1 | 320 | $4.45 | $222.50 | Rev 2 split-gain front end |
| `E-04` | Electronics | MCP6001T-I/OT op-amp (2x Rev 2 split-gain: U5 + U6) | 2 | 90 | $0.42 | $42.00 | U5 V_REF + Rev 2 U6 2nd stage |
| `E-05` | Electronics | IRLZ44NPBF MOSFET + PN2222A + UF4007 + 1N5355B + 1N5819 | 1 | 110 | $3.10 | $155.00 | Active-LOW + 18V Zener clamp |
| `E-06` | Electronics | MP1584EN buck + MT3608 24V boost + 1000uF/35V + 2x2200uF bank | 1 | 250 | $7.50 | $375.00 | 24V overdrive tank |
| `E-07` | Electronics | Passives kit: R1=24.9k, R6=4.7k, R9=10k, R10=82k, R11=4.7k, R12=470k, C4/C7/C9=100nF, C8=10uF | 1 | 60 | $1.25 | $62.50 | Rev 2.0 schematic & PCB baseline |
| `E-08` | Power | 3S 11.1V 2200mAh 25C LiPo pack + XT60 + harness | 1 | 850 | $16.50 | $825.00 | Bench/portable power |
| **TOTAL** | — | **Complete Rev 2 System** | — | **8,315** | **$207.54** | **$10,377.00** | Planning estimate |
