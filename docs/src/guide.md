---
title: "System Guide: the Hangar Scan Robotic System"
subtitle: "Every part, what it does, how the parts work together · updated Sat Dec 5, 2026, 9:00 PM ET (as submitted)"
---

# 1 · The whole system in one picture

![](arch.png)

**In one sentence:** fixed lidars find the unknown object and map it roughly. Then a floor robot and a crane-carried head scan every surface up close with a precision 3D camera. Laser trackers measure exactly where each camera is, so every point lands within 3 mm of the truth.

There are **three layers**:

| Layer | What | Accuracy | Job |
|---|---|---|---|
| **Tier 1: Search** | 9 fixed lidars + 1 on the crane head | ~2–3 cm | Find the object anywhere in the hangar, measure its size and height, and map the free space so robots don't hit anything |
| **Tier 2: Precision scan** | Floor robot + crane head, each with a Zivid 3D camera | ~0.3 mm (camera) | Capture every surface up close: these are the only points in the final scan |
| **Pose reference** | 2 laser trackers on carts + reflector network | ~0.2 mm | Measure exactly where each Zivid is when it takes a picture |

---

# 2 · How one scan runs, start to finish

**Phase 0 · One-time installation (before any test)**

1. The 9 wall lidars are mounted on the 6 m and 12 m catwalks at the positions the solver chose (Decision D22). Each one calibrates itself by matching its scan to the hangar STL (measured: 1–2 mm).
2. 16 reflector nests are fixed to the gallery columns and surveyed once. They're the permanent reference the trackers use to locate themselves.
3. The robots park at their chargers. The crane head hangs from the hook at its home position.

**Phase 1 · Search (about 5–10 s)**

4. A judge uploads an object STL. The **simulator** places the object (the autonomy software never sees that file).
5. All 9 wall lidars scan for 5 s; then the crane-head lidar scans the top of the hangar from the raised head. **Detection** compares every laser beam with what the empty hangar map predicts. Beams that come back short hit something new, and clustering those points gives the object's location, size and **height**.

**Phase 2 · Plan (seconds)**

6. The **planner** builds a 3D occupancy map from the lidar points (unknown space is treated as blocked). It decides which surfaces each scanner covers: the floor robot takes everything below ~4 m, the crane head everything above. Tall features (like the tail) are a keep-out zone for the crane **head**: to cross one, the head moves sideways to a low area and the bridge rolls over (the bridge clears anything under ~19.2 m; Decision D16).
7. It picks **viewpoints** (Zivid poses about 1.3 m from the surface, facing it) and orders them into efficient routes.
8. It picks a **station for each tracker cart**, within 30 m of its scanner's work zone and with a clear line of sight.

**Phase 3 · Deploy the trackers (about 1–2 min)**

9. Each tracker cart (MiR250) drives to its station and stops. Its AT960 measures 4 or more reflector nests and computes its own exact position in the hangar.

**Phase 4 · Scan loop (most of the run time)**

10. Floor robot: drive to the next stop → the arm moves the Zivid to the viewpoint → the tracker locks onto the T-Mac → capture (0.15 s) → record the points with the tracker-measured pose → next viewpoint.
11. Crane head: the same loop, with the crane moving the head (bridge along x, trolley along y, hoist up and down) instead of wheels.
12. After each batch, the planner updates its map with what was just seen and re-plans. Newly revealed surfaces get added as targets.
13. Throughout, the simulator checks **collisions** (robot vs hangar, object and each other), tracks **battery** charge (robots return to charge below 20%), and checks **tracker line of sight**. If it's blocked, the cart moves.

**Phase 5 · Merge and output (minutes)**

14. **Registration:** each capture is placed using its tracker-measured pose (already sub-mm accurate), then refined against its neighbours with ICP, followed by a global adjustment.
15. Clean-up: remove hangar and floor points and outliers, then even out the density, keeping points dense enough for the 3 mm rule.
16. Write **scan.ply** plus a run report: time, coverage estimate, collisions, battery cycles, and anything that couldn't be reached.

---

# 3 · Each part of the system

## 3.1 Search lidars: 9 × Livox Mid-360 on the walls

| | |
|---|---|
| **What** | Compact 360° lidar: 360° × 59° field of view, ~40 m range on dark surfaces, 200,000 points/s, ~2 cm noise (simulated at 3 cm) |
| **Where** | 6 on the 6 m catwalk (4 on the railing at 6.6 m, 2 under the deck at 5.6 m) and 3 on the 12 m catwalk (1 railing at 12.6 m, 2 under the deck at 11.6 m). Mounted **upside down**, so they look from 52° down to 7° up. Exact positions and the reason for each: *Lidar Placement Rationale*. |
| **Job** | Find the object; measure its size and height (crane safety); provide the coarse map for planning; keep watching the hangar during the scan |
| **Why 9** | An exact solver (integer linear programming) **proved** 9 is the minimum that sees every floor spot twice and gives two good views of a 30 cm part everywhere. Tall-object tops are the crane-head lidar's job (Decisions D18, D22). History: 12 symmetric → 11 (GMR's sensor ruling) → 9 |
| **Pose** | Installation survey + ICP to the hangar map → 1–2 mm (measured in simulation) |
| **Points in the final scan?** | **No.** At 2–3 cm of noise they can't meet 3 mm, so they would only add error |
| **Cost** | $749 each |
| **Status** | ✅ Model built, layout solved, detection validated |

## 3.2 Network and compute cabinet

| | |
|---|---|
| **What** | 2 PoE network switches (one per long side, because Ethernet tops out at 100 m), a fiber link between them, the main PC, a UPS battery backup |
| **Where** | A cabinet at the stair tower (NE corner); cables run in a tray along the 12 m catwalk |
| **Job** | Power and data for the lidars (one Ethernet cable each, PoE splitter at the lidar); a shared clock so all scans are timestamped consistently; runs all the software |
| **Status** | ✅ Itemized in the BOM: 2 Avcomm industrial switches, Moxa Wi-Fi access point and clients, Dell planning workstation, plus a Neousys GPU computer on each robot for its Zivid; cabling and electrical as one estimate |

## 3.3 Reference reflector network: 16 nests

| | |
|---|---|
| **What** | Leica Red-Ring Reflectors (laser-tracker targets) in fixed nests on the gallery columns |
| **Job** | A permanent, surveyed "ruler" for the hangar. After each move, a tracker measures 4 or more of them and knows exactly where it is (sub-mm) |
| **Sensor?** | No: they're passive targets and don't count toward the 20-sensor limit (FAQ) |
| **Cost** | $8,900 per pack of 5 (4 packs) |
| **Status** | In the BOM; modeled in Step 8 |

## 3.4 Tracker carts: 2 × (MiR250 + Leica AT960)

| | |
|---|---|
| **MiR250** | Autonomous mobile robot: 250 kg payload, 2.0 m/s, 13 h runtime at full load. It carries the tracker. |
| **Leica AT960** | 6-DOF laser tracker: follows a T-Mac probe and reports its position **and** orientation. 6-DOF range with the T-Mac is 30 m. |
| **Why carts** | The T-Mac must be within 30 m of its tracker, but the hangar centre is 36–40 m from every wall. Fixed trackers would need 4 or more; carts bring 2 trackers to wherever the object is (Decision D10) |
| **Why 2** | One tracker follows one probe at a time, and there are two scanners (floor robot + crane head) working in parallel |
| **How it works** | Drive to the station → stop → measure the reflector network (self-locate) → lock onto its scanner's T-Mac → report the Zivid pose at every capture → move if the line of sight gets blocked |
| **Cost** | MiR250 ~$30K each; AT960 ~$43.8K each (secondhand market) |
| **Status** | ✅ Motion and line-of-sight check built (Step 8). Test: a cart at 13.5 m tracked the floor robot; a cart parked **under the wing** could not see the crane head (wing in the way). So parking spots are chosen against the object's shape: a floor-wide station map is the first part of Step 9 |

## 3.5 Floor robot: MiR MC250 + Zivid + T-Mac

| Component | What it is | Job |
|---|---|---|
| **MiR250 base** | Autonomous wheeled platform: 2.0 m/s, up to 4.5 h running time (MC250) | Drives around and under the object |
| **UR10e arm** | 6-joint cobot: 1.3 m reach, 12.5 kg payload, 33.5 kg | Points the Zivid at each viewpoint; reaches under wings and into gaps |
| **Zivid 2+ MR130** | Structured-light 3D camera: 5 MP, 79 × 66 cm field of view at 1.3 m, best range 1.0–1.6 m, 150 ms per capture, ~0.2–0.3 mm noise | **The 3 mm sensor.** Each capture covers about 0.5 m² |
| **Leica T-Mac** | 6-DOF target for the tracker, bolted next to the Zivid | Lets the tracker measure the camera's exact pose |
| **Built-in MiR sensors** | Two safety laser scanners + 3D cameras (part of the base) | Safe driving: stop for anything at floor level. (The separate Mid-360 planned here was dropped: the wall lidars already map under the object, Decision D17) |

**Reach:** the arm base sits about 0.84 m up, and the camera can be about 1.3 m from the surface, so it covers surfaces up to ~4 m high. That includes the 787's belly (2.0 m off the floor), engines and lower wings.

**Status:** ✅ Step 8 built and tested: drove 41 m in 38.5 s, arm aimed the camera exactly (0.000 mm IK error), belly scan **0.17 mm RMS, 100% within 3 mm**, no collisions, 0.25% battery used.

## 3.6 Crane head: hangar crane + hook frame + UR10e + Zivid + T-Mac

| Component | Job |
|---|---|
| **Overhead bridge crane** (already in the hangar) | Moves the head anywhere: the bridge travels along x, the trolley along y, the hoist raises and lowers. Bridge underside at 19.5 m. Not in the BOM. |
| **Hook frame** (steel, tentative $10K) | Hangs from the hook; holds an **inverted** UR10e |
| **UR10e + Zivid + T-Mac** | Same scanning package as the floor robot, pointed down and sideways at upper surfaces |

**Why it works despite crane sway:** the tracker measures where the camera *actually* is at each capture, so swinging doesn't add error. The crane only has to get the camera roughly in place.

**Limits and assumption:** the **bridge** (underside 19.5 m) can roll over anything shorter than about 19.2 m; the **head** hanging below it can't pass over a tall feature such as the 787 tail. So to cross one, the trolley moves the head sideways to a low area, the hoist raises it, the bridge rolls across, and the head comes back in on the other side. We assume every object fits under the bridge, which is what defines the hangar's working envelope. If Tier 1 measures a top within 30 cm of the bridge, the planner won't cross it and the report flags what it couldn't reach (Decision D16).

**Crane-head lidar (Decision D18):** a Livox Mid-360 under the hook frame. The wall lidars can't see above ~16–17 m, which is where the head and its cables travel. From the raised head (17.9 m) this lidar maps the top of the hangar, and the head only moves to spots it has already proven free.

**Assumption to state:** the brief doesn't give the crane's speeds. We'll use typical overhead-crane values and label them as assumptions.

**Status:** ✅ Step 8 built and tested: the bridge is cut out of the hangar STL and moves in the simulation; the inverted arm aimed the camera exactly; fuselage-top scan **0.29 mm RMS, 100% within 3 mm**; 1.35 m clearance. Move time 55.8 s, mostly the hoist lowering 8.3 m (crane speeds are assumptions).

---

# 4 · How 3 mm is achieved: the "pose chain"

A point's final position is only as good as the chain of measurements behind it:

```
reflector nests (surveyed) → tracker locates itself → tracker measures T-Mac (6-DOF)
      → fixed T-Mac-to-Zivid offset (calibrated once) → Zivid measures the surface → point
```

| Link | Error (1σ) | Source |
|---|---|---|
| Tracker → T-Mac | ~0.2 mm | Leica T-Mac spec: ±15 µm + 6 µm/m at up to 30 m |
| T-Mac → Zivid (hand-eye calibration) | ~0.2 mm | Calibrated once; modeled |
| Zivid surface measurement | ~0.3 mm | Simulated at 1.5× the datasheet value; measured 0.23–0.29 mm RMS in simulation |
| **Combined** | **≈ 0.4 mm** | ~7× inside the 3 mm limit |

**Why GrayMatter's sample failed this:** its camera pose came from robot odometry (~20 mm error), so only 0.13% of the surface landed within 3 mm. The tracker is the difference.

**Density matters too:** a point "covers" only the surface within 3 mm of itself, so the final cloud has to be dense (points roughly every 3–4 mm). The Zivid gives about 0.3 mm spacing, so we thin it to an even grid just under the limit.

---

# 5 · Safety and rules built into the system

| Concern | How it's handled | Rule |
|---|---|---|
| Robot hits the object, hangar or each other | Planner keeps a clearance margin from all *sensed* geometry; simulator checks every move; collisions are shown in red and logged with time and parts | 11, 17 |
| Crane hits a tall object | Tier 1 measures the object's top before the crane moves; the head steps aside to cross tall features; the bridge never crosses a top within 30 cm of its underside | 11, 17 |
| Robot runs out of battery | Charge tracked continuously; returns to the charger below 20%; real runtime and charge numbers | 3 |
| Reading the object STL | Only `sim/` can open it; `autonomy/` gets sensor points and estimated poses only; an automated test enforces this | 7, 12 |
| Using true positions | The simulator moves sensors to true poses, but autonomy only ever receives estimates (ICP, tracker, odometry with noise) | 8 |
| Tracker can't see the probe | Line-of-sight check before every capture; if blocked, re-position the arm or move the cart | 2 |

---

# 6 · Status at submission

| Part | Status |
|---|---|
| Sensor models (Mid-360, Zivid) | ✅ Built and validated (Zivid 0.23–0.29 mm RMS) |
| Scoring tool | ✅ Validated against GMR's published sample |
| Lidar layout (9, solver-proven minimum) | ✅ Done (D22) |
| Detection (change detection) | ✅ Validated: 30 cm part 20/20, all test objects, 787 height |
| Lidar self-localization | ✅ 1–2 mm |
| Robots: kinematics, motion timing, batteries, collisions (floor robot, crane head, carts) | ✅ Built and tested (Step 8); tracker parking spots must be chosen against the object's shape (Step 9) |
| Planner part 1: maps, surface, views, robot assignment | ✅ Step 9a: 2,717 views for the 787; floor robot 14%, crane 80%, unreachable 6% |
| Planner part 2: routes, scan order, tracker stations, re-planning, scan time | ✅ Final 787: **90.9% imaged, 5 h 27 min, 0 collisions, 0 robot contacts**; vehicle 99.8% of scannable surface in 9 min; tank 99.9% in 41 min |
| Sanity-check tool (any STL, anywhere) | ✅ `scripts/try_object.py` (`--random`, `--full`) |
| Registration and merge → scan.ply | ✅ 787: **90.1% within 3 mm, RMS 0.95 mm**, 0.000% strays; floor-vs-crane alignment 0.52 mm (V7) |
| Website (upload STL → download PLY) + 3D viewer | ✅ Live at dzavrack-hangar-scan.hf.space; 3D playback for every job |
| BOM, write-up, sensor config, README | ✅ BOM $494,435 with sources; write-up; `config/sensors.yaml` with datasheet links; README |
| Demo video, final checks, submit | ✅ Video recorded; fresh-clone test passed; V&V gallery (`viewer/vv.html`) |

---

# 7 · Assumptions and open questions

- **Crane speeds:** not given in the brief → values from the US DoD crane guide spec (UFGS 41 22 13.14): bridge 0.75, trolley 0.30, hoist 0.25 m/s (Decision D20).
- **Object height:** the object must fit under the crane bridge (top below 18.9 m); a taller object is refused before anything moves. The head steps aside to cross tall features (Decision D16).
- **MiR charge time and the UR10e joint speeds:** checked against the datasheets (Sat Dec 5); the simulation uses a conservative 1.5 h charge.
- **T-Mac price:** no public price; placeholder $30K each.
- **Answered by GMR (Fri 2:49 PM):** each MiR250 base counts as one sensor; one tracker + one T-Mac = one unit, each extra tracker or T-Mac +1 (Decision D21).
- **Sensor count: 19 of 20** under GMR's ruling: 9 wall lidars + 1 crane-head lidar, 2 Zivids, 3 tracker/T-Mac units, 3 MiR250 bases = 18, plus the crane-head safety scanner counted conservatively.
