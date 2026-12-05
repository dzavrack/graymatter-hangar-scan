---
title: "Hangar Scan Challenge: bill of materials"
subtitle: "David Zavracky · GrayMatter Robotics FDE take-home · Sat Dec 5, 2026"
---

A floor robot (MiR MC250: MiR250 base + UR10e arm) and an inverted UR10e hanging from the hangar's own overhead crane each carry a **Zivid 2+ MR130** structured-light camera. Two **Leica AT960** laser trackers on MiR250 carts measure each camera's pose through a **T-Mac** probe. Ten **Livox Mid-360** lidars (9 on the galleries, 1 on the crane head) find the object and map free space. Prices are in USD. They are estimates from public sources, not quotes. For each item of premium hardware, the Notes column gives the justification. The system write-up is at the end.

<div class="kpis">
<div><span>POINT ESTIMATE</span><b>$483,925</b></div>
<div><span>RANGE</span><b>$375,310 to $739,474</b></div>
<div><span>LINE ITEMS</span><b>26</b></div>
<div><span>NO PUBLIC PRICE</span><b>17 lines, 55% of the value</b></div>
<div><span>PERCEPTION SENSORS</span><b>19 of 20</b></div>
</div>

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|----------|------------------|--:|------------|-------:|---------|------------|----------------------------------------|
| **SEARCH AND MAP** | | | | | | | |
| Search lidar | **Livox**<br>Mid-360 | 10 | $749<br><small>$637 to $861</small> | $7,490 | list | livoxtech.com | **Justification:** 9 on the gallery rails or under the deck edge, 1 on the crane head. 360° × 59° view, ~2 cm noise. The lidars find the object, measure its size and map free space; their points never go into scan.ply. An optimiser proved 9 wall units is the minimum for two views of every floor spot. **Price:** Manufacturer list price. Single source: range ±15%. |
| Lidar power and sync | **Various**<br>Power + Ethernet breakout, 24 V supply | 10 | $60<br><small>$40 to $90</small> | $600 | estimate | estimate, see note | **Justification:** Power, Ethernet and time sync for each Mid-360. **Price:** Estimate: breakout cable plus a DIN-rail supply per lidar. |
| *Subtotal, search and map* | | | | **$8,090** | | *Range $6,770 to $9,510* | |
| **FLOOR SYSTEM** | | | | | | | |
| Mobile manipulator | **MiR**<br>MC250 (MiR250 + UR10e + top module) | 1 | $80,000<br><small>$70,000 to $100,000</small> | $80,000 | estimate | robotomated.com, vention.io | **Justification:** Sold as one product with a published battery life (4.5 h). Low enough to work under wings and engines; the UR10e reaches 1.3 m and is the same arm as the crane head (one software stack, one model). **Price:** No bundle price is public. Sum of parts: MiR250 $30,000 (robotomated.com), UR10e $48,623 (vention.io), top module ~$1,500. Comparable IMR250 bundle from $159,615 (howtorobot.com) sets the context for the high value. |
| Structured-light 3D camera | **Zivid**<br>2+ MR130 | 1 | $15,660<br><small>$13,311 to $18,009</small> | $15,660 | distributor | stemmer-imaging.com | **Justification:** The scan sensor. Sub-millimetre noise at 0.8–2.7 m; one 150 ms shot covers 79 × 66 cm at 1.3 m. Without it, 3 mm coverage is not possible. **Price:** €13,500 distributor list. Single source: range ±15%. |
| 6-DOF tracker probe | **Leica**<br>T-Mac TMC30 | 1 | $30,000<br><small>$20,000 to $45,000</small> | $30,000 | quote required | estimate, see note | **Justification:** Mounted beside the camera. The laser tracker measures its full 6-DOF pose (±15 µm + 6 µm/m, up to 30 m), so the camera pose is known to ~0.3 mm, not the robot's ~1–2 cm. **Price:** Leica publishes no price. Placeholder from used-equipment listings of similar probes; widest uncertainty in this BOM. |
| *Subtotal, floor system* | | | | **$125,660** | | *Range $103,311 to $163,009* | |
| **CRANE SYSTEM** | | | | | | | |
| Robot arm | **Universal Robots**<br>UR10e (mounted inverted) | 1 | $48,623<br><small>$31,900 to $52,000</small> | $48,623 | list | vention.io | **Justification:** Hangs under the hook frame and aims the second camera at everything above ~2.5 m. The hangar crane gives it x-y-z travel over the whole floor, so no second mobile base is needed for height. **Price:** New $48,623 (vention.io). Low: used, €27,500 (machineseeker). |
| Structured-light 3D camera | **Zivid**<br>2+ MR130 | 1 | $15,660<br><small>$13,311 to $18,009</small> | $15,660 | distributor | stemmer-imaging.com | **Justification:** Same camera as the floor system: one calibration and one data path for both. **Price:** As above. |
| 6-DOF tracker probe | **Leica**<br>T-Mac TMC30 | 1 | $30,000<br><small>$20,000 to $45,000</small> | $30,000 | quote required | estimate, see note | **Justification:** Measured by the second tracker. **Price:** As above. |
| Hook rotator | **Crane supplier**<br>Motorised, lockable rotating hook | 1 | $8,000<br><small>$5,000 to $15,000</small> | $8,000 | quote required | estimate, see note | **Justification:** Stops the frame turning on its ropes; the tracker still measures any residual rotation. **Price:** Estimate for a powered rotator in the 1 t class. |
| Crane automation retrofit | **Crane service provider**<br>Drive interface, PLC, radio override | 1 | $20,000<br><small>$12,000 to $40,000</small> | $20,000 | quote required | estimate, see note | **Justification:** The planner drives bridge, trolley and hoist. Speeds used: 0.75 / 0.30 / 0.25 m/s (US DoD crane spec UFGS 41 22 13.14). **Price:** Estimate; depends on the existing drives. |
| Head power | **Various**<br>Battery, inverter, cable reel | 1 | $2,500<br><small>$1,500 to $4,000</small> | $2,500 | estimate | estimate, see note | **Justification:** Powers the arm controller, camera and lidar on the hook frame. **Price:** Materials estimate. |
| *Subtotal, crane system* | | | | **$124,783** | | *Range $83,711 to $174,009* | |
| **POSE REFERENCE** | | | | | | | |
| Laser tracker | **Leica**<br>Absolute Tracker AT960 | 2 | $43,800<br><small>$35,000 to $110,000</small> | $87,600 | secondhand | machineseeker.com | **Justification:** The 3 mm enabler: each tracker measures one camera's pose to ~0.3 mm. GMR's sample used odometry (~20 mm) and reached 0.13% within 3 mm. **Price:** Used 2016 AT960-MR, €37,760 (machineseeker). High: new, quote-only. |
| Tracker cart | **MiR**<br>MiR250 + tracker stand | 2 | $31,500<br><small>$27,000 to $38,000</small> | $63,000 | list + estimate | robotomated.com | **Justification:** Carries each tracker to stations with line of sight to its camera, within the 30 m T-Mac range. 13 h battery. **Price:** MiR250 $30,000 MSRP + stand ~$1,500. |
| Reference reflectors | **Leica**<br>Red-Ring Reflector 7/8" (pack of 5) | 4 | $8,900<br><small>$7,565 to $10,235</small> | $35,600 | list | Hexagon MI online shop | **Justification:** 16 fixed nests on the gallery columns, surveyed once. Each cart re-locates itself on them after every move (45 s). **Price:** List price. Single source: ±15%. |
| *Subtotal, pose reference* | | | | **$186,200** | | *Range $154,260 to $336,940* | |
| **COMPUTE AND NETWORKING** | | | | | | | |
| Planning and merge workstation | **Various**<br>16-core, 64 GB RAM, 4 TB NVMe | 1 | $4,000<br><small>$3,000 to $6,000</small> | $4,000 | estimate | estimate, see note | **Justification:** Runs detection, planning and the merge; the full 787 pipeline ran on a 16 GB laptop. **Price:** Estimate from current workstation prices. |
| Industrial 10 GbE switch | **Various** | 1 | $1,200<br><small>$1,020 to $1,380</small> | $1,200 | estimate | zoro.com | **Justification:** Lidars, trackers and compute. **Price:** Same basis as GMR sample. |
| Industrial Wi-Fi clients | **Moxa**<br>AWK series | 3 | $663<br><small>$564 to $762</small> | $1,989 | distributor | zoro.com | **Justification:** Crane head and two tracker carts (the MC250 has its own). **Price:** Same basis as GMR sample. |
| Hangar Wi-Fi access point | **Moxa** | 1 | $1,000<br><small>$800 to $1,300</small> | $1,000 | estimate | estimate, see note | **Price:** Same basis as GMR sample. |
| *Subtotal, compute and networking* | | | | **$8,189** | | *Range $6,512 to $10,966* | |
| **SAFETY AND CALIBRATION** | | | | | | | |
| Safety laser scanner, crane head | **SICK**<br>microScan3 | 1 | $5,579<br><small>$4,742 to $6,416</small> | $5,579 | distributor | digikey.com | **Justification:** Protective field around the hanging arm; the MiR bases already carry their own safety scanners. **Price:** Same basis as GMR sample. |
| Wireless emergency stop | **FORT Robotics (or equivalent)** | 1 | $1,500<br><small>$1,200 to $2,000</small> | $1,500 | quote | automate.org | **Justification:** Stops all four machines. **Price:** Same basis as GMR sample. |
| Emergency stop buttons | **Schneider Electric (or equivalent)** | 4 | $150<br><small>$120 to $200</small> | $600 | estimate | estimate, see note |  |
| Hand-eye calibration board | **Zivid** | 2 | $412 | $824 | list | shop.zivid.com | **Justification:** Calibrates each camera to its T-Mac (~0.2 mm).  |
| *Subtotal, safety and calibration* | | | | **$8,503** | | *Range $7,246 to $10,040* | |
| **INTEGRATION AND FABRICATION** | | | | | | | |
| Crane-head frame | **Custom fabrication**<br>1.2 × 1.2 × 0.6 m steel frame | 1 | $10,000<br><small>$6,000 to $15,000</small> | $10,000 | estimate | estimate, see note | **Justification:** Carries the inverted arm, camera, T-Mac, lidar and safety scanner under the hook. **Price:** Materials plus outside fabrication. |
| Lidar and nest mounts | **Custom fabrication**<br>9 rail clamps / deck brackets, 16 nest plates | 1 | $3,500<br><small>$2,000 to $6,000</small> | $3,500 | estimate | estimate, see note | **Justification:** Lidars clamp to the existing gallery rails or hang under the deck edge (23–39 cm from the structure). **Price:** Materials plus outside fabrication. |
| Cabling and electrical | **Various** | 1 | $5,000<br><small>$3,000 to $8,000</small> | $5,000 | estimate | estimate, see note | **Justification:** Lidar runs along the galleries, chargers, UPS.  |
| Crane load test | **Crane service provider** | 1 | $4,000<br><small>$2,500 to $6,000</small> | $4,000 | estimate | estimate, see note | **Justification:** Required after adding the hook frame and rotator. **Price:** Same basis as GMR sample. |
| *Subtotal, integration and fabrication* | | | | **$22,500** | | *Range $13,500 to $35,000* | |
| **Total** | | | | **$483,925** | | **Range $375,310 to $739,474** | |

# Assumptions and exclusions

**Scope.** The overhead crane is already in the hangar, and the BOM does not include its price. The BOM includes only what the system adds to it: the automation retrofit, the hook rotator, the hook frame and a load test after the modification. The total does not include facility power, charging outlets, transport, import duties or sales tax. It also does not include integration labour (software, robot programs, commissioning); at 400 to 1,000 engineer hours at an assumed $150 per hour, that adds $60,000 to $150,000.

**Prices and ranges.** Euro prices are converted at about 1.16 USD per EUR. Where a line has two or more prices, they set its low and high values. A price from a single list or distributor has a range of ±15%. Lines marked *estimate*, *quote* or *quote required* have no public price; their notes give the basis. Fabricated parts are priced as materials plus outside fabrication, with no in-house labour. Where a line is the same kind of part as in GMR's sample BOM (switch, Wi-Fi, safety scanner, e-stops, calibration board, load test), the same price basis is used.

**Sensor count (Rule 4, GMR's ruling).** 10 lidars + 2 Zivid + 3 tracker/T-Mac units (a tracker with its first T-Mac = 1, each additional tracker or T-Mac = 1) + 3 MiR250 bases = 18. The crane-head safety scanner is counted conservatively: **19 of 20**.

**Technical assumptions.** Crane speeds come from the US DoD crane specification (UFGS 41 22 13.14): bridge 0.75, trolley 0.30, hoist 0.25 m/s. The crane's control system can accept position commands after the retrofit; this depends on the existing drives and needs a survey. Sensor noise is simulated at 1.5× the datasheet values. The MC250 battery runs 4.5 h; the carts 13 h. The hook frame's mass (arm, camera, probe, lidar, battery, frame: about 150 to 200 kg) is far below the crane's rating, and a load test is included.

**Excluded from the total.** Overhead crane (installed); facility power and charging outlets; integration labour; transport, duties and tax.

**Cost-down options.** One shared tracker and cart (about −$105,000, roughly 2× scan time). Used UR10e arms (about −$17,000 each).

# System write-up

## Architecture

Two tiers, each doing only what it is best at. **Tier 1** (10 lidars) sees the whole 80 × 72 m hangar at once: it finds the object by comparing every beam with the empty-hangar map and proves which space is free, so robots never move into space nobody has seen. **Tier 2** (two Zivid cameras on UR10e arms, one on a mobile robot for low surfaces and one hanging from the hangar's own crane for high ones) takes ~3,300 close-up pictures. **Two Leica laser trackers on carts measure each camera's pose to ~0.3 mm**, so the pictures merge into one cloud accurate to ~1 mm. Lidar points never go into scan.ply: they are 2 cm sensors and the score is 3 mm.

![](arch.png)

## Scan strategy

| # | Step | What happens |
|--:|----------|------------------------------------------------------------------------------------|
| 1 | **Detect** | Wall lidars scan 5 s. Beams clearly shorter than the empty-hangar map are the object (threshold from each lidar's *measured* noise). Clusters seen by 2+ lidars win. |
| 2 | **Map** | 25 cm voxels: free (a beam passed through), occupied, or **unknown = blocked**. |
| 3 | **Crane lidar** | The raised crane head scans from up to 10 positions (fixed + beside each end of the object) to map tall parts and the space around them. Objects too tall for the bridge are refused here, before anything moves. |
| 4 | **Surface** | 30 cm surface patches with outward normals, plus **guesses for hidden undersides** where free space ends below a surface (confirmed or dropped by the camera). Small objects: guesses on every face of the detected box. |
| 5 | **Views** | Camera positions along each normal at 1.0–2.2 m (≤ 60° incidence), plus angled views for high undersides and low sides; a greedy set cover picks the fewest pictures (central 80% of each image, so neighbours overlap). |
| 6 | **Reach** | UR10e inverse kinematics + collision check against the map: floor robot first, crane otherwise. Unreachable views are banned and re-planned. |
| 7 | **Routes** | Floor: shortest paths on a drivable-floor grid. Crane: time-optimal order (the bridge is 2.5–3× faster than trolley and hoist) and the fastest proven-clear detour around wings and engines. Tracker stations: line of sight through free space, ≤ 30 m, kept clear of robot work areas. |
| 8 | **Execute** | Simulator: true poses with error, true collisions (object, hangar, other robot on a shared clock), tracker line of sight, battery and charging. |
| 9 | **Re-plan** | New surface seen in the pictures and remaining holes get another round (up to 3). |
| 10 | **Merge** | Every picture placed with its *tracker* pose, averaged on a 4 mm grid, floor points removed → scan.ply (metres, hangar frame). |

## Position estimation, registration and merging

The planner never sees a true pose. Lidar poses come from matching each scan to the hangar model (~1.5 mm); robot and crane poses carry 1–2 cm error; camera poses come from the tracker chain: **reflector network → tracker locates itself → tracker measures the T-Mac (6-DOF) → calibrated T-Mac-to-camera offset → Zivid**. Combined error ≈ 0.3–0.4 mm, about 7× inside the 3 mm limit. Because every picture is placed in one tracker frame, the two platforms agree: **floor-robot and crane pictures of the same surface sit 0.52 mm apart, the same as two floor pictures (0.47 mm)**, measured without the true object (V7).

## Safety

**Planning:** unknown space is blocked; 15 cm (floor) / 30 cm (crane, sway) margins from everything sensed; arm and camera stay 5 cm off the floor. **Robots never share space:** tracker carts park ≥ 2.2 m from robot work, the floor robot drives around parked carts and parks at its charger when done, a shared-clock interlock holds one robot if two would meet, and on small objects the robots take turns. **Simulator checks** every view against the true object, hangar and other robots. **787 final run: 0 collisions, 0 robot contacts (closest 30 cm), 0 lost tracker lock.**

## Results

| Case (final code, no tuning between cases) | Scannable surface imaged | Time | Collisions |
|----------------------------|------------------------------|----------|------|
| **787, final build (scan.ply)** | **90.9% imaged · 90.1% within 3 mm · RMS 0.95 mm · 0.000% strays** | **5 h 27** | 0 |
| 787 turned 180° / moved + turned 15° *(pre-final code)* | 90.7% / 89.0% | 5 h 32 / 5 h 46 | 0 |
| 787 sensitivity: noise ×2 / wall lidar failed *(pre-final)* | 92.7% / 92.0% | 7 h 14 / 6 h 23 | 0 |
| Vehicle, tank, engine, 8 m pole, random placements, noise seeds | **99.8–100%** | 8–41 min | 0 |
| Vehicle 2 m from a wall (robots take turns) | 98.9% | 10 min | 0 |
| Tank: noise ×2, tracker error ×3, lidar failed, crane 25% slower | 99.9–100% | 37–47 min | 0 |
| 30 cm part / bracket with a 10 cm slot | 93.4% / 96.9% | 3–5 min | 0 |
| 10 m I-beam / table on legs *(physical limit: channels and underside too close for a camera that needs 0.8 m)* | 49% / 55% | 4 min | 0 |
| 1 cm sheet on the floor | not detected (below lidar noise); reported cleanly | — | — |
| 30 m tank (too tall for the bridge) | refused before any robot moved, with the reason | — | — |

**Rule 7 (STL boundary), verified:** a test records every file opened during a real job; the object STL was opened only by the simulator (`sim/scene.py`). A static check confirms `autonomy/` never imports the simulator scene.

## Approaches considered

| Approach | Why not, for this Brief |
|--------------------|------------------------------------------------------------|
| Robots only (search by driving) | Slow search of 5,760 m²; robots plan blind; no safe reach above ~4 m |
| Drones | No drone carries a 3 mm sensor; drone pose is cm-level; heavy rule overhead |
| Fixed precision cameras | 1–2 m working range: 20 sensors cannot cover an object anywhere |
| **Terrestrial laser scanner on a cart** | **Strongest alternative**: far fewer stops, likely faster, but ~2 mm at 10 m leaves no margin on a 3 mm score |
| Leica AS1 line scanner, tracked | Close runner-up; quote-only, and sweeping is harder to plan and simulate |
| Bigger robot fleet | Sensor cap and cost; robots crowd each other |

## Limits and next steps

- **Scan time** is the weak point (~3,300 small shots + a slow crane). Next version: a hybrid, with a survey scanner for large easy surfaces and the Zivid only where 3 mm is at risk.
- High outer-wing undersides (~2% of the 787) are out of reach; a lift column would close it.
- Objects under ~5 cm tall are below lidar noise (a 1 cm sheet is not detected; reported cleanly). Narrow channels near the floor (an I-beam) and a low table's underside are too close for a camera that needs 0.8 m; a small hand-held-class scanner on the arm would cover them.
- Crane moves with no proven-clear path: 8 of ~1,300 on the 787 (flown over the top); a real system would fly them slowly with live sensing.
- Real-world items modelled simply: hook-frame spin (rotator), crane sway (3 s settle + 30 cm margin), people blocking tracker lines of sight (re-station, 60 s).

## Software and boundary

The software is a Python simulation with a strict boundary. Only the simulator (`sim/`) and the scorer (`eval/`) open the object STL: it builds the scene, generates sensor data with noise and pose errors, and detects collisions. The pipeline (`autonomy/`) receives only what real hardware gives (points in each sensor's frame and estimated poses) and never reads object geometry; an automated test proves it. All sensor values with datasheet links are in `config/sensors.yaml`. Every decision, every bug and every test is documented in `docs/`: Decision Record, Bug and Fix Log (41 entries), V&V Plan.
