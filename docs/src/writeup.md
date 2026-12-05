---
title: "Hangar Scan Challenge: bill of materials"
subtitle: "David Zavracky · GrayMatter Robotics FDE take-home · Sat Dec 5, 2026"
---

A floor robot (MiR MC250: MiR250 base + UR10e arm) and an inverted UR10e hanging from the hangar's own overhead crane each carry a **Zivid 2+ MR130** structured-light camera. Two **Leica AT960-XR** laser trackers on MiR250 carts measure each camera's pose through a **T-Mac** probe. Ten **Livox Mid-360** lidars (9 on the galleries, 1 on the crane head) find the object and map free space. Prices are in USD. They are estimates from public sources, not quotes. For each item of premium hardware, the Notes column gives the justification. The system write-up is at the end.

<div class="kpis">
<div><span>POINT ESTIMATE</span><b>$494,435</b></div>
<div><span>RANGE</span><b>$400,817 to $752,028</b></div>
<div><span>LINE ITEMS</span><b>27</b></div>
<div><span>NO PUBLIC PRICE</span><b>15 lines, 70% of the value</b></div>
<div><span>PERCEPTION SENSORS</span><b>19 of 20</b></div>
</div>

| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |
|----------|------------------|--:|------------|-------:|---------|------------|----------------------------------------|
| **SEARCH AND MAP** | | | | | | | |
| Search lidar | **Livox**<br>Mid-360 | 10 | $749<br><small>$637 to $861</small> | $7,490 | list | livoxtech.com | **Justification:** 9 on the gallery rails or under the deck edge, 1 on the crane head. Datasheet (livoxtech.com/mid-360/specs): 360° × 59° view (-7° to 52°), 40 m range at 10% reflectivity, ≤ 2 cm range noise (1σ at 10 m), 200,000 points/s, IP67. The lidars find the object, measure its size and map free space; their points never go into scan.ply (2 cm sensors, 3 mm score). An optimizer proved 9 wall units is the minimum for two views of every floor spot. **Price:** Manufacturer list price. Single source: range ±15%. |
| Lidar power and sync | **Various**<br>Power + Ethernet breakout, 24 V supply | 10 | $60<br><small>$40 to $90</small> | $600 | estimate | estimate, see note | **Justification:** Power, Ethernet and time sync for each Mid-360. Datasheet: 9–27 V DC, 6.5 W (14 W peak when self-heating), 100BASE-TX Ethernet on an M12 connector, IEEE 1588 PTP time sync, so all 10 lidars share one clock through the switches. **Price:** Estimate: breakout cable plus a share of a 24 V DIN-rail supply per lidar. |
| *Subtotal, search and map* | | | | **$8,090** | | *Range $6,770 to $9,510* | |
| **FLOOR SYSTEM** | | | | | | | |
| Mobile manipulator | **MiR**<br>MC250 (MiR250 + UR10e + top module) | 1 | $80,000<br><small>$70,000 to $100,000</small> | $80,000 | estimate | robotomated.com, vention.io | **Justification:** Sold as one product (MiR250 base + Universal Robots arm). Datasheet (Konica Minolta MC250 page): runs up to 4.5 h, charges 20–80% in 40 min, 2.0 m/s, 161–174 kg. The base is 300 mm high and 580 × 800 mm, so it works under wings and engines. The UR10e reaches 1.3 m and is the same arm as the crane head (one software stack, one model). **Price:** No bundle price is public. Sum of parts: MiR250 $30,000 (robotomated.com), UR10e $48,623 (vention.io), top module ~$1,500. Comparable IMR250 bundle from $159,615 (howtorobot.com) sets the context for the high value. |
| Structured-light 3D camera | **Zivid**<br>2+ MR130 | 1 | $15,660<br><small>$13,311 to $18,009</small> | $15,660 | distributor | stemmer-imaging.com | **Justification:** The scan sensor. Datasheet (zivid.com): recommended working distance 0.8–2.7 m (optimal 1.0–1.6 m), point precision 210 µm, 79 × 66 cm field of view and 0.32 mm resolution at 1.3 m, 5 MP, about 1 kg. Without it, 3 mm coverage is not possible. **Price:** €13,500 distributor list. Single source: range ±15%. |
| 6-DOF tracker probe | **Leica**<br>T-Mac TMC30 | 1 | $30,000<br><small>$20,000 to $45,000</small> | $30,000 | quote required | estimate, see note | **Justification:** Mounted beside the camera. The laser tracker measures its full 6-DOF pose up to 30 m (hexagon.com/products/leica-t-mac) at up to 1,000 Hz, with positioning precision ±15 µm + 6 µm/m (Fraunhofer IGP data sheet), so the camera pose is known to ~0.3 mm, not the robot's ~1–2 cm. **Price:** Leica publishes no price. Placeholder from used-equipment listings of similar probes; widest uncertainty in this BOM. |
| *Subtotal, floor system* | | | | **$125,660** | | *Range $103,311 to $163,009* | |
| **CRANE SYSTEM** | | | | | | | |
| Robot arm | **Universal Robots**<br>UR10e (mounted inverted) | 1 | $48,623<br><small>$31,900 to $52,000</small> | $48,623 | list | vention.io | **Justification:** Hangs under the hook frame and aims the second camera at everything above ~2.5 m. Datasheet (universal-robots.com): 12.5 kg payload, 1,300 mm reach, ±0.05 mm repeatability, 33.5 kg, and rated for mounting in any orientation, so hanging upside down is supported. The hangar crane gives it x-y-z travel over the whole floor, so no second mobile base is needed for height. **Price:** New $48,623 (vention.io). Low: used, €27,500 (machineseeker). |
| Structured-light 3D camera | **Zivid**<br>2+ MR130 | 1 | $15,660<br><small>$13,311 to $18,009</small> | $15,660 | distributor | stemmer-imaging.com | **Justification:** Same camera as the floor system: one calibration and one data path for both. **Price:** As above. |
| 6-DOF tracker probe | **Leica**<br>T-Mac TMC30 | 1 | $30,000<br><small>$20,000 to $45,000</small> | $30,000 | quote required | estimate, see note | **Justification:** Measured by the second tracker. **Price:** As above. |
| Hook rotator | **Crane supplier**<br>Motorized, lockable rotating hook | 1 | $8,000<br><small>$5,000 to $15,000</small> | $8,000 | quote required | estimate, see note | **Justification:** Stops the frame turning on its ropes; the tracker still measures any residual rotation. **Price:** Estimate for a powered rotator in the 1 t class. |
| Crane automation retrofit | **Crane service provider**<br>Drive interface, PLC, radio override | 1 | $20,000<br><small>$12,000 to $40,000</small> | $20,000 | quote required | estimate, see note | **Justification:** The planner drives bridge, trolley and hoist. Speeds used: 0.75 / 0.30 / 0.25 m/s (US DoD crane spec UFGS 41 22 13.14). **Price:** Estimate; depends on the existing drives. |
| Head power | **Various**<br>Battery, inverter, cable reel | 1 | $2,500<br><small>$1,500 to $4,000</small> | $2,500 | estimate | estimate, see note | **Justification:** Powers the arm controller, camera, onboard computer, lidar and safety scanner on the hook frame. Load from datasheets: UR10e ~350 W typical, computer ~150 W, Zivid 24 V supply up to 120 W, Mid-360 6.5 W, so about 0.6 kW, or ~3.3 kWh for a 5.5 h scan. One 5.12 kWh 48 V LiFePO4 module covers that with margin; the cable reel charges it between rounds. **Price:** Materials estimate: one EG4 LifePower4 module ($1,199, the module GMR's sample uses), plus an inverter, cable reel and wiring. |
| *Subtotal, crane system* | | | | **$124,783** | | *Range $83,711 to $174,009* | |
| **POSE REFERENCE** | | | | | | | |
| Laser tracker | **Leica**<br>Absolute Tracker AT960-XR | 2 | $43,800<br><small>$43,800 to $110,000</small> | $87,600 | quote required | machineseeker.com, hexagon.com | **Justification:** The 3 mm enabler: each tracker measures one camera's pose to ~0.3 mm. Datasheet (hexagon.com): accuracy ±15 µm + 6 µm/m, so about 0.2 mm at 30 m. The XR model is needed because the simulation follows each T-Mac out to 30 m: the XR covers 6DoF up to 60 m in diameter (30 m from the tracker); the standard MR covers only 20 m in diameter. GMR's sample used odometry (~20 mm) and reached 0.13% within 3 mm. **Price:** No public price for the XR. Placeholder: a used 2016 AT960-MR at €37,760 (machineseeker) sets the floor; the XR costs more. High: new, quote-only. |
| Tracker cart | **MiR**<br>MiR250 + tracker stand | 2 | $31,500<br><small>$27,000 to $38,000</small> | $63,000 | list + estimate | robotomated.com | **Justification:** Carries each tracker to stations with line of sight to its camera, within the 30 m T-Mac range. Datasheet (MiR250): 250 kg payload, 13 h running time at full load, so no charging during a 5.5 h scan, 2.0 m/s, two SICK nanoScan3 safety scanners. **Price:** MiR250 $30,000 MSRP + stand ~$1,500. |
| Reference reflectors | **Leica**<br>Red-Ring Reflector 7/8" (pack of 5) | 4 | $8,900<br><small>$7,565 to $10,235</small> | $35,600 | list | Hexagon MI online shop | **Justification:** 16 fixed nests on the gallery columns, surveyed once. Each cart re-locates itself on them after every move (45 s). Datasheet (Hexagon shop): centering of optics ±0.003 mm, ±30° acceptance angle, magnetic stainless ball, compatible with the AT960. **Price:** List price. Single source: ±15%. |
| *Subtotal, pose reference* | | | | **$186,200** | | *Range $171,860 to $336,940* | |
| **COMPUTE AND NETWORKING** | | | | | | | |
| Onboard camera computer | **Neousys**<br>Nuvo-9160GC: Core i5, 16 GB, 1 TB NVMe, RTX 2000E Ada 16 GB | 2 | $4,435<br><small>$4,030 to $5,865</small> | $8,870 | list | coastipc.com | **Justification:** One on the floor robot, one on the crane head, wired to its Zivid. Zivid's SDK needs a GPU on the host computer and a 10 GbE link for full speed (support.zivid.com, System Requirements). Rugged, -25 to 60 °C, built for mobile robots. Stores each capture (~100 MB) and sends it over Wi-Fi. **Price:** Coast IPC configured price: base $1,880 + 16 GB $965 + 1 TB $455 + RTX 2000E Ada $1,135 = $4,435. Low: 8 GB RAM ($4,030). High: 32 GB + 2 TB ($5,865). Same computer family as GMR's sample. |
| Planning and merge workstation | **Dell**<br>Pro Max Tower T2: Core Ultra 7 265, 64 GB, RTX 2000 Ada | 1 | $3,649<br><small>$2,344 to $4,387</small> | $3,649 | distributor | monitors.com | **Justification:** Runs detection, planning and the merge of ~217 million points into scan.ply (2.6 GB). The full 787 pipeline ran on a 16 GB laptop; 64 GB gives headroom. **Price:** $3,648.94 for this configuration (monitors.com). Low: same tower with an AMD W6600, $2,343.93. High: Core Ultra 9 + RTX 5070, $4,386.95. |
| Industrial managed Ethernet switch | **Avcomm**<br>8010GX4, 10-port gigabit, DIN-rail | 2 | $1,390<br><small>$480 to $1,923</small> | $2,780 | distributor | zoro.com | **Justification:** One on each long gallery, linked by fiber, so every lidar cable stays under Ethernet's 100 m limit. Ports for 9 lidars, the Wi-Fi access point and the workstation. The cameras use 10 GbE only to their onboard computers, so this switch needs no 10 GbE. **Price:** Zoro $1,389.99 each. Low: TRENDnet TI-PG102, $479.99 (Zoro). High: Perle IDS-710, $1,922.99 (Zoro). |
| Industrial Wi-Fi clients | **Moxa**<br>AWK-1137C-US | 3 | $663<br><small>$663 to $705</small> | $1,989 | distributor | zoro.com | **Justification:** Crane head and two tracker carts (the MC250 has its own Wi-Fi). **Price:** Zoro $662.99 each (same part and price as GMR's sample). High: industrialnetworking.com, $704.83. |
| Hangar Wi-Fi access point | **Moxa**<br>AWK-3131A-US | 1 | $1,411<br><small>$1,066 to $1,442</small> | $1,411 | distributor | digikey.com | **Justification:** High on the hangar wall, with line of sight to the crane, the floor robot and both carts. **Price:** DigiKey $1,411. Low: RS $1,065.95 (via findchips). High: wide-temperature -T model, $1,441.99 (Zoro). |
| *Subtotal, compute and networking* | | | | **$18,699** | | *Range $14,419 to $23,520* | |
| **SAFETY AND CALIBRATION** | | | | | | | |
| Safety laser scanner, crane head | **SICK**<br>microScan3 Core I/O (MICS3-AAAZ40AZ1P01) | 1 | $5,579<br><small>$4,742 to $6,416</small> | $5,579 | distributor | digikey.com | **Justification:** Protective field around the hanging arm; the MiR bases already carry their own safety scanners. Datasheet (sick.com, MICS3-AAAZ40AZ1P01): 4 m protective field, 40 m warning field, 275° scan, PL d / SIL 2, 70 ms response. **Price:** Same basis as GMR sample. |
| Wireless emergency stop | **FORT Robotics (or equivalent)** | 1 | $1,500<br><small>$1,200 to $2,000</small> | $1,500 | quote | automate.org | **Justification:** Stops all four machines. Datasheet (automate.org): one handset pairs with up to 11 machines, up to 1 km line of sight, all-day battery; FORT's wireless link is designed to ISO 13849 Cat 3, PL d. **Price:** Same basis as GMR sample: no public price. |
| Emergency stop buttons | **Schneider Electric (or equivalent)**<br>Harmony XB4 mushroom e-stop in enclosure | 4 | $150<br><small>$120 to $200</small> | $600 | estimate | estimate, see note | **Justification:** One on each tracker cart, the crane pendant and the operator station, wired into each machine's e-stop circuit (the MiR250 has an auxiliary e-stop input). **Price:** Same part and basis as GMR's sample (engineer estimate for a button in an enclosure). |
| Hand-eye calibration board | **Zivid**<br>Calibration board 7x8 30 mm (ZVDA-CB01) | 2 | $412 | $824 | list | shop.zivid.com | **Justification:** Calibrates each camera to its T-Mac. Zivid specifies this board for its M-class cameras, which includes the MR130. **Price:** Zivid webshop, €370 (same part and price as GMR's sample). |
| *Subtotal, safety and calibration* | | | | **$8,503** | | *Range $7,246 to $10,040* | |
| **INTEGRATION AND FABRICATION** | | | | | | | |
| Crane-head frame | **Custom fabrication**<br>1.2 × 1.2 × 0.6 m steel frame | 1 | $10,000<br><small>$6,000 to $15,000</small> | $10,000 | estimate | estimate, see note | **Justification:** Carries the inverted arm, camera, T-Mac, lidar and safety scanner under the hook. **Price:** Materials plus outside fabrication. |
| Lidar and nest mounts | **Custom fabrication**<br>9 rail clamps / deck brackets, 16 nest plates | 1 | $3,500<br><small>$2,000 to $6,000</small> | $3,500 | estimate | estimate, see note | **Justification:** Lidars clamp to the existing gallery rails or hang under the deck edge (23–39 cm from the structure). **Price:** Materials plus outside fabrication. |
| Cabling and electrical | **Various** | 1 | $5,000<br><small>$3,000 to $8,000</small> | $5,000 | estimate | estimate, see note | **Justification:** Lidar runs along the galleries, chargers, UPS.  |
| Crane load test | **Crane service provider** | 1 | $4,000<br><small>$2,500 to $6,000</small> | $4,000 | estimate | estimate, see note | **Justification:** Required after adding the hook frame and rotator: OSHA 29 CFR 1910.179(k) requires a rated load test for new and altered cranes, at up to 125% of rated load (OSHA interpretation letters). **Price:** Same basis as GMR sample. |
| *Subtotal, integration and fabrication* | | | | **$22,500** | | *Range $13,500 to $35,000* | |
| **Total** | | | | **$494,435** | | **Range $400,817 to $752,028** | |

# Assumptions and exclusions

**Scope.** The overhead crane is already in the hangar, so the BOM does not include its price. The BOM includes only what the proposed system adds to it. This includes the automation retrofit, the hook rotator, the hook frame and a load test after the modification. The total does not include facility power, charging outlets, transport, import duties or sales tax. It also does not include integration labor (installation, software, robot programs, commissioning). That work is estimated at 538 to 1,068 hours, or about $70,000 to $139,000 at an assumed $130 per hour (breakdown below).

**Integration labor estimate.** The rate assumes a robotics integrator's average pay of about $53 per hour (ZipRecruiter, 2026) times about 2.5 for benefits, overhead and margin.

| Work | Hours |
|----------------------------------------------------------|-------:|
| Lidar mounting, cabling and calibration (10 lidars, 3–6 h each) | 30–60 |
| Reflector nest installation and survey (16 nests, 1–2 h each) | 16–32 |
| Crane interface testing (the provider's retrofit work is already in the BOM) | 40–80 |
| Crane-head assembly and wiring (the frame itself is already in the BOM) | 40–80 |
| Camera-to-T-Mac and tracker calibration (2 cameras, 2 trackers) | 24–48 |
| MC250 and tracker cart setup (maps, missions, safety fields) | 24–48 |
| Software: replace the simulator with real drivers, using each vendor's software kit (Livox, Zivid, Leica, UR, MiR, crane PLC) | 200–400 |
| Safety: risk assessment, safety configuration and validation | 60–120 |
| Commissioning and acceptance scans (a few full scans of ~5.5 h, plus fixes) | 80–160 |
| Training and documentation | 24–40 |
| **Total** | **538–1,068** |

**Prices and Ranges.** Euro prices are converted at about 1.16 USD per EUR, the rate at the time of this report. Where a line has two or more prices, they set its low and high values. A price from a single list or distributor has a range of ±15%. Lines marked estimate, quote or quote required have no public price; see their notes. Fabricated parts are priced as materials plus outside fabrication, with no in-house labor. Where a line is the same kind of part as in GMR's sample BOM (switch, Wi-Fi, safety scanner, e-stops, calibration board, load test), the same price basis is used.

**Sensor Count (Rule 4).** 10 lidars + 2 Zivid + 3 tracker/T-Mac units (a tracker with its first T-Mac = 1, each additional tracker or T-Mac = 1) + 3 MiR250 bases = 18. Counting the crane-head safety scanner conservatively brings the total to 19 of 20.

**Technical Assumptions.** Crane speeds come from the US DoD crane specification (UFGS 41 22 13.14): bridge 0.75, trolley 0.30, hoist 0.25 m/s. The crane's control system can accept position commands after the retrofit; this depends on the existing drives and needs a survey. Sensor noise is simulated at 1.5× the datasheet values. The MC250 battery runs 4.5 h; the carts run 13 h. The hook frame's mass (arm, camera, probe, lidar, battery, frame: about 150 to 200 kg) is far below the crane's rating, and a load test is included.

**Excluded from the Total.** Overhead crane (installed); facility power and charging outlets; integration labor; transport, duties and tax.

**Cost-Down Options.** One shared tracker and cart (about −$105,000, roughly 2× scan time). Used UR10e arms (about −$17,000 each).

# System write-up

## Architecture

**Tier 1:** 10 lidars are placed so that they see the whole 80 × 72 m hangar at once. They have two jobs: find the object by comparing every beam with the empty-hangar map, and prove which space is free. A robot never moves into space that hasn't been seen.

**Tier 2:** Two Zivid cameras on UR10e arms take ~3,300 close-up pictures. One is on a mobile robot for low surfaces, and the other is hanging from the crane for high surfaces. **Two Leica laser trackers on carts measure each camera's pose to ~0.3 mm**, so the pictures merge into one cloud accurate to ~1 mm. Lidar points never go into scan.ply, as the lidars are 2 cm sensors and the desired accuracy is 3 mm.

![](arch.png)

## Scan strategy

| # | Step | What happens |
|--:|----------|------------------------------------------------------------------------------------|
| 1 | **Detect** | Wall lidars scan for 5 seconds. Any beam clearly shorter than the empty-hangar map is part of the object (threshold from each lidar's *measured* noise). Clusters seen by 2+ lidars win. |
| 2 | **Map** | 25 cm voxels: free (a beam passed through), occupied, or **unknown = blocked**. |
| 3 | **Crane lidar** | The raised crane head scans from up to 10 positions (fixed + beside each end of the object) to map tall parts and the space around them. Objects too tall for the bridge are refused here, before anything moves. |
| 4 | **Surface** | 30 cm surface patches with outward normals, plus **guesses for hidden undersides** where free space ends below a surface (confirmed or dropped by the camera). Small objects: guesses on every face of the detected box. |
| 5 | **Views** | Camera positions along each normal at 1.0–2.2 m (≤ 60° incidence), plus angled views for high undersides and low sides; a greedy set-cover algorithm picks the fewest pictures (central 80% of each image, so neighboring images overlap). |
| 6 | **Reach** | UR10e inverse kinematics + collision check against the map: floor robot first, crane otherwise. Unreachable views are banned and re-planned. |
| 7 | **Routes** | Floor: shortest paths on a drivable-floor grid. Crane: time-optimal order (the bridge is 2.5–3× faster than trolley and hoist) and the fastest proven-clear detour around wings and engines. Tracker stations: line of sight through free space, ≤ 30 m, kept clear of robot work areas. |
| 8 | **Execute** | Simulator: true poses with error, true collisions (object, hangar, other robot on a shared clock), tracker line of sight, battery and charging. |
| 9 | **Re-plan** | New surface seen in the pictures and remaining holes get another round (up to 3). |
| 10 | **Merge** | Every picture placed with its *tracker* pose, averaged on a 4 mm grid, floor points removed → scan.ply (meters, hangar frame). |

## Position estimation, registration and merging

The planner never sees a true pose. Lidar poses come from matching each scan to the hangar model (~1.5 mm); robot and crane poses carry 1–2 cm error; camera poses come from the tracker chain: **reflector network → tracker locates itself → tracker measures the T-Mac (6-DOF) → calibrated T-Mac-to-camera offset → Zivid**. Combined error ≈ 0.3–0.4 mm, about 7× inside the 3 mm limit. Because every picture is placed in one tracker frame, the two platforms agree: **floor-robot and crane pictures of the same surface sit 0.52 mm apart, the same as two floor pictures (0.47 mm)**, measured without the true object.

## Safety

**Planning:** unknown space is blocked; 15 cm (floor) / 30 cm (crane, to allow for sway) margins from everything sensed. Arm and camera stay 5 cm off the floor. **Robots never share space.** The tracker carts park ≥ 2.2 m from robot work, the floor robot drives around parked carts and parks at its charger when done, a shared-clock interlock holds one robot if two would meet, and on small objects the robots take turns. **Simulator checks** every view against the true object, hangar and other robots. **787 final run: 0 collisions, 0 robot contacts (closest 30 cm), 0 lost tracker lock.**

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
| Robots only (search by driving) | It takes too long to drive over 5,760 m², robots plan blind, and there is no safe reach above ~4 m |
| Drones | No drone carries a 3 mm sensor; drone pose is cm-level; heavy rule overhead |
| Fixed precision cameras | 1–2 m working range: 20 sensors cannot cover an object anywhere |
| **Terrestrial laser scanner on a cart** | **Strongest alternative**: far fewer stops, likely faster, but ~2 mm at 10 m leaves no margin on a 3 mm score |
| Leica AS1 line scanner, tracked | Close runner-up (quote-only). However, sweeping is harder to plan and simulate |
| Bigger robot fleet | Sensor cap and cost, and robots would crowd each other |

## Limits and next steps

- **Scan time** is the weak point (~3,300 small shots + a slow crane). A potential V2 would be a hybrid: a survey scanner for large easy surfaces and the Zivid only where 3 mm is at risk.
- High outer-wing undersides (~2% of the 787) are out of reach; a lift column would close it.
- Objects under ~5 cm tall are below lidar noise (a 1 cm sheet is not detected; reported cleanly). Narrow channels near the floor (an I-beam) and a low table's underside are too close for a camera that needs 0.8 m; a small hand-held-class scanner on the arm would cover them.
- Crane moves with no proven-clear path: 8 of ~1,300 on the 787 (flown over the top); a real system would fly them slowly with live sensing.
- Real-world items modeled simply: hook-frame spin (rotator), crane sway (3 s settle + 30 cm margin), people blocking tracker lines of sight (re-station, 60 s).

## Software and boundary

The software is a Python simulation with a strict boundary. Only the simulator (`sim/`) and the scorer (`eval/`) open the object STL: it builds the scene, generates sensor data with noise and pose errors, and detects collisions. The pipeline (`autonomy/`) receives only what real hardware gives (points in each sensor's frame and estimated poses) and never reads object geometry; an automated test proves it. All sensor values with datasheet links are in `config/sensors.yaml`. Every decision, every bug and every test is documented in `docs/`: Decision Record, Bug and Fix Log (41 entries), V&V Plan.
