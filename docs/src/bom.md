---
title: "Hardware BOM (draft v3)"
subtitle: "GrayMatter Hangar Scan Challenge · prices in USD · Fri Dec 4, 2026, 9:55 AM ET · EUR→USD at ~1.16"
---

| # | Item (make / model) | Qty | Unit price | Line total | Price basis & source | Notes / premium justification |
|---|---|---|---|---|---|---|
| **A** | **Tier 1: search & map** | | | | | |
| A1 | Livox Mid-360 lidar (12 fixed + 1 on floor robot) | 13 | $749 | $9,737 | New, manufacturer list: livoxtech.com/showcase/13 | Not premium. 12 fixed units, symmetric (3 per wall, 12 m gallery): smallest symmetric layout with every floor spot and the 15 m level seen by ≥2 lidars (trade study). |
| **B** | **Tier 2: precision scanning** | | | | | |
| B1 | Zivid 2+ MR130 structured-light 3D camera | 2 | ~$15,700 (€13,500) | $31,400 | Distributor list, stemmer-imaging.com (MR130) | **Premium.** The only sensor class with sub-mm noise at arm standoff; the 3 mm coverage rule is impossible without it. Same camera family GMR used. |
| B2 | MiR MC250 mobile cobot (MiR250 base + UR10e arm) | 1 | ~$80,000 (est.) | $80,000 | Estimate = MiR250 $30,000 (robotomated.com MSRP) + UR10e $48,623 (vention.io) + top module ~$1,500 (vention.io) | **Premium.** Sold as one integrated product with published battery life (4.5 h); carries arm + Zivid + T-Mac + lidar under the aircraft. |
| B3 | Universal Robots UR10e (crane head arm) | 1 | $48,623 | $48,623 | New, vention.io | **Premium.** Aims the crane-head Zivid at upper surfaces; same arm as B2 (one software stack, one URDF). |
| B4 | Crane-head frame (hook-suspended steel frame for inverted UR10e) | 1 | ~$10,000 | $10,000 | Tentative structure estimate | Hangs from the existing crane hook (crane not in BOM: already installed). |
| **C** | **Pose reference (the 3 mm enabler)** | | | | | |
| C1 | Leica Absolute Tracker AT960 (6DoF) | 2 | ~$43,800 (€37,760) | $87,600 | Secondhand market: machineseeker.com listing (2016 AT960-MR). New price is quote-only | **Premium.** Measures each Zivid's pose to ~0.2 mm. Without it, pose error is ~20 mm (GMR sample) and 3 mm coverage collapses to ~0%. Secondhand pricing allowed by the brief. |
| C2 | Leica T-Mac 6DoF probe (TMC30) | 2 | ~$30,000 (est.) | $60,000 | **Placeholder: no public price found.** To verify | **Premium.** The tracker's target on each Zivid; 30 m range, ±15 µm + 6 µm/m. |
| C3 | MiR250 AMR (tracker carts) | 2 | $30,000 | $60,000 | MSRP, robotomated.com | Carries each tracker to within 30 m of the work zone (T-Mac range limit). |
| C4 | Leica Red-Ring Reflector 7/8" (reference network, 16 nests) | 4 packs of 5 | $8,900 / pack | $35,600 | Hexagon MI online shop | Fixed world-frame targets on gallery columns; each tracker re-locates itself after every move. |
| **D** | **Installation & infrastructure** | | | | | |
| D1 | Lidar mounts, reflector nests, cabling, network switch, compute, chargers | lot | ~$15,000 | $15,000 | Tentative estimate | Structures: tentative estimate allowed by the brief. |
| | **TOTAL (draft)** | | | **≈ $438,000** | | |

**Excluded (already installed):** hangar overhead bridge crane (runways, bridge, hoist).

**Biggest uncertainties:** T-Mac price (C2, placeholder); MC250 bundle price (B2, estimated from components). Comparable integrated bundle for context: IMR250 (MiR250 + FANUC CRX10L) from $159,615 (howtorobot.com).

**Benchmarks:** GMR sample ≈ $336K (10.9% coverage at 100 mm, 0.13% at 3 mm). Only judged entry so far: $697K.

**Cost-down options if needed:** one shared tracker + one cart (−$43.8K −$30K −$30K; ~2× scan time); buy UR10e used (~€27,500, machineseeker.ie).
