---
title: "Design Decisions & Equipment Rationale"
subtitle: "GrayMatter Hangar Scan Challenge · every choice, every option considered, and why · v6, Fri Dec 4, 2026, 10:15 PM ET"
---

# How to use this document

This is the complete record of how the system was designed. Part A is the **decision register**: one line per decision, in the order we made them. Part B goes through every decision in detail: **the requirement**, **every option we considered** (with specs and prices), **what we chose**, **why the others lost**, and **what would make us change our mind**.

Prices are the best public numbers found, with sources at the end. *Quote-only* means the manufacturer doesn't publish a price. Those get an estimate before the BOM is final.

**The one requirement behind almost every hardware decision:** a surface point only counts as covered if one of our points lies within **3 mm** of it, *in the world frame*. Two things must both be true:

1. **The sensor must be precise:** its own noise well under 3 mm.
2. **We must know exactly where the sensor was:** its pose error well under 3 mm too.

GMR's own sample shows why #2 matters. Its pose error was ~20 mm, so only **0.13%** of the aircraft landed within 3 mm, even though its sensors were good.

---

# Part A · Decision register

| # | Date / time | Decision | Options considered | Chosen | Status |
|---|---|---|---|---|---|
| D1 | Fri 6:56 AM | Overall architecture | Fixed sensors only · mobile only · drones · **two tiers: fixed search + mobile precision** | Two tiers | ✅ Final |
| D2 | Fri 6:56 AM | Simulator | Isaac Sim · Gazebo · MuJoCo · **own Python raycasting sim** | Own raycaster (Open3D) | ✅ Final |
| D3 | Fri 7:04 AM | Coverage target | **3 mm (Brief's definition)** · 100 mm (Results page) | 3 mm | ✅ Final (asking GMR to confirm) |
| D4 | Fri 7:07 AM | Search sensors | **Livox Mid-360** · Ouster OS1-128 · Ouster OS0-128 · drone lidar · cameras | Livox Mid-360 | ✅ Final |
| D5 | Fri 7:30 AM | Precision 3D sensor | **Zivid 2+** · Leica AS1-XL · Photoneo MotionCam-3D · LMI Gocator · RealSense | Zivid 2+ MR130 | ✅ Final |
| D6 | Fri 7:04 AM | Pose reference for the precision sensor | **Laser tracker (Leica AT960 + T-Mac)** · odometry + ICP · fiducials · RTK | AT960 + T-Mac | ✅ Final |
| D7 | Fri 6:56 AM | Arm | **UR10e** · UR5e · FANUC industrial · Spot Arm | UR10e | ✅ Final |
| D8 | Fri 8:20 AM | Floor robot (mobile base) | **MiR MC250 (MiR250 + UR10e)** · Clearpath Ridgeback + UR10e · Spot · Husky · SlipBot | MiR MC250 | ✅ Final (changed from Ridgeback) |
| D9 | Fri 7:30 AM | Reaching surfaces above ~4 m | **Hangar overhead crane** · lidar-only tops · drone · lift mast | Overhead crane with arm head | ✅ Final (asking GMR to confirm) |
| D10 | Fri 8:15 AM | Getting the tracker within 30 m of the work | **Tracker carts** · fixed trackers on galleries · one shared tracker | 2 trackers on MiR250 carts | ✅ Final |
| D11 | Fri 8:20 AM | How each tracker locates itself | **Reference reflector network on galleries** · survey once & never move · lidar localization | Reflector network (16 nests) | ✅ Final |
| D12 | Fri 7:20 AM | Code structure (STL rule) | One codebase · **sim / autonomy / eval split + enforcement test** | Split + test | ✅ Final |
| D13 | Fri 9:14 AM | Search approach | **Fixed wall/gallery lidars** · crane sweep (1 moving lidar + 4 corner lidars) | Fixed lidars | ✅ Final (sweep tested & rejected) |
| D14 | Fri 11:12 AM | How many fixed lidars, and where | Solved exactly by integer linear programming over 470 candidate mounts at 5 heights | 12 symmetric → 11 (D21) → **9** (D22) | 🔁 Superseded by D22 |
| D15 | Fri 9:10 AM | How detection decides "this isn't hangar" | Distance-to-surface > 15 cm · **beam-range change detection + edge filter + ≥2-sensor confirmation** | Range change detection | ✅ Final |
| D16 | Fri 11:28 AM | Objects taller than the crane head can clear | **Assume the bridge clears every object; park the head aside to cross tall parts** · stop the crane at tall objects (work from one side only) · drone for tops | Bridge always passes; head steps aside | ✅ Final (stated assumption) |
| D17 | Fri 12:11 PM | Mapping under the object for the floor robot | Mid-360 on the floor robot · **wall lidars + no-echo carving + MiR's built-in safety sensors + Zivid exploration** | Floor-robot lidar dropped | ✅ Final |
| D18 | Fri 12:11 PM | Mapping the top of the hangar (above the wall lidars' reach) | **Mid-360 on the crane head** · assume space above the object is free · crane sweep (D13) | Crane-head lidar added | ✅ Final |
| D19 | Fri 12:20 PM | Reading of Rule 4 (what counts as a sensor) | Asked GMR; working reading until answered | Superseded by GMR's ruling | 🔁 See D21 |
| D20 | Fri 1:45 PM | Scan speed: camera distance, overlap, crane speeds | **2.2 m first · plan with central 80% of each image · crane speeds from the US DoD crane spec** · 1.8 m only · edge-to-edge planning + re-visits · guessed speeds | 2.2 m, 80% overlap, UFGS speeds | ✅ Final |
| D21 | Fri 2:52 PM | GMR's official Rule 4 ruling: 21 of 20 | **11 wall lidars (solver layout)** · one tracker cart | 11 lidars (20 of 20) | 🔁 Superseded by D22 |
| D22 | Fri 3:59 PM | Wall lidars once the crane-head lidar covers tall objects | 11 · **9 (proven minimum without the 8/15 m rules)** | **9 lidars (18 of 20)** | ✅ Final |
| D23 | Fri 4:50 PM | Which robot takes low surfaces | default distance first (crane often) · 1.0 m close-ups forced on the floor robot (backfired) · **extra floor-robot-only views + floor views weighted 2×** | Floor-first v2 | ✅ Final |
| D24 | Fri 9:50 PM | Keeping robots and tracker carts apart | timing (cart waits) · **space keep-outs: carts 2.2 m from robot stops, 1.4 m from each other; floor robot drives around parked carts** | Keep-outs | 🔶 re-run pending |

---

# Part B · Each decision in detail

## D1 · Overall architecture: two tiers

**Requirement:** find an object of unknown size, position and orientation anywhere in an 80 × 72 × 31 m hangar, then scan every surface to 3 mm, autonomously, with ≤ 20 sensors.

| Option | How it would work | Why it won or lost |
|---|---|---|
| Fixed sensors only | Mount scanners around the hangar | ❌ Fixed lidars are ~2 cm noise; a fixed precision camera only works at ~1–2 m. Can't reach 3 mm on an object anywhere in the hangar. |
| Mobile robots only | Robots search the hangar, then scan | ❌ Searching 5,760 m² of floor by driving is slow, and robots would be planning blind. |
| Drones | Drones search and scan | ❌ No commercial drone carries a 3 mm-class sensor; drone pose is cm-level; heavy rule overhead (flight display, batteries). |
| **Two tiers ✅** | **Tier 1:** cheap fixed lidars see the whole hangar at once, find the object and map it coarsely. **Tier 2:** tracked precision scanners (floor robot + crane head) scan it to 3 mm. | Each tier does what it's best at. Search takes seconds. Precision hardware is only used where needed. |

**Change our mind if:** testing showed fixed lidars miss small objects. Then the floor robot would do a short search drive as a backup.

---

## D2 · Simulator: our own Python raycasting simulator

| Option | Pros | Cons | Verdict |
|---|---|---|---|
| NVIDIA Isaac Sim | Photorealistic, built-in sensors | **Needs an NVIDIA GPU** (David has a Mac); heavy to host behind a public link | ❌ |
| Gazebo | ROS standard, robot models available | Heavy install; hard to host; slow to learn in 48 h | ❌ |
| MuJoCo | Fast physics | Physics isn't our bottleneck; sensor models still hand-built | ❌ |
| **Own raycaster (Open3D + trimesh) ✅** | Runs on a laptop and a cheap server; exact sensor geometry; same approach as GMR's own sample | We write the sensor models ourselves | ✅ |

**Why it's allowed:** Rule 6 says "any simulator." GMR's sample is itself a precomputed raycast run with web playback.

---

## D3 · Coverage target: 3 mm

| Option | Meaning | Verdict |
|---|---|---|
| **3 mm ✅** | The Brief's written scoring rule | ✅ Design target |
| 100 mm | What the Results page reports | ❌ The one entry shown there isn't a reliable target |

**Consequences:** (1) lidar points stay out of the final PLY. They can't hit 3 mm and only add RMS error. (2) Pose accuracy becomes the main engineering problem (→ D6). (3) We need close-range access to tall surfaces (→ D9).

---

## D4 · Search sensors: Livox Mid-360 × 10

**Requirement:** see the whole volume quickly and cheaply, any object size or position, no moving parts. Centimeter accuracy is enough. These sensors only find and map.

| Option | Key specs | Price | Verdict |
|---|---|---|---|
| **Livox Mid-360 ✅** | 360° × 59° FOV, ~40 m @ 10% reflectivity, 70 m @ 80%, ~2 cm noise, 0.1 m min range | $749 | ✅ |
| Ouster OS1-128 | 360° × 45°, 90 m @ 10%, ±0.5–3 cm | ~$18,000 | ❌ 24× the price for range we don't need |
| Ouster OS0-128 | 360° × 90°, shorter range | $18,000 (launch) | ❌ Same cost problem |
| Drone lidar (DJI M350 + Zenmuse L2) | 4–5 cm system accuracy, ~55 min flight | — | ❌ Has to fly a pattern; lots of rule overhead |
| Ceiling cameras (photogrammetry) | Cheap | low | ❌ Surfaces are plain and matte: no texture to match |

**Why Mid-360:** ~$7.5K covers the whole hangar. Mounted on the 6 m and 12 m galleries and the crane runways (~20 m), the 360° FOV sees across the floor, and the 59° vertical FOV looks down steeply. The non-repetitive scan pattern fills in detail the longer it dwells, which suits a static object.

**Change our mind if:** Step 6 shows blind spots in far corners (the hangar diagonal is ~108 m). Then we'd add Mid-360s first. We have spare sensor slots.

---

## D5 · Precision 3D sensor: Zivid 2+ MR130

**Requirement:** noise well under 1 mm at a standoff an arm can reach; commercial; robot-mountable; real 3D model available.

| Option | Key specs | Price | Verdict |
|---|---|---|---|
| **Zivid 2+ MR130 ✅** | Structured light, 5 MP, working range 0.8–2.7 m (best 1.0–1.6 m), FOV 79 × 66 cm at 1.3 m, 0.32 mm spatial resolution, 150 ms capture, ~1 kg | ~€12,500 | ✅ |
| Leica Absolute Scanner AS1-XL (+ AP21) | Laser line scanner, 0.134 mm, 1.2 M pts/s; ~50 µm system accuracy up to 30 m when tracked by an AT960 | quote-only | ⚖️ Runner-up |
| Photoneo MotionCam-3D M+ | 0.63–1.57 m, < 0.6 mm accuracy, < 0.1 mm noise | quote-only | ⚖️ Similar class |
| LMI Gocator 2490 (GMR sample) | Line profiler, long standoff | — | ❌ Copying the sample; it needs a sweeping motion |
| Intel RealSense D455 | Stereo depth, ~2% of distance error | ~hundreds of $ | ❌ Centimeter error at 2 m (one user measured 55 mm) |

**Why Zivid over the AS1:** public price; GMR's own sample used a Zivid 2+ (they know the product); one shot captures a whole ~0.5 m² patch, which is simpler to simulate and to plan than a sweeping line. **What we gave up:** the AS1 is tracked natively by the AT960. With the Zivid, we mount a separate T-Mac probe next to it, which adds a camera-to-probe calibration (~0.2 mm, still tiny vs 3 mm).

**Change our mind if:** the error budget in testing doesn't close. Then the AS1 is the fallback.

---

## D6 · Pose reference: Leica AT960 laser tracker + T-Mac probe

**Requirement:** know the Zivid's position to well under 3 mm, anywhere around the object.

| Option | Accuracy | Price | Verdict |
|---|---|---|---|
| **Leica AT960 + T-Mac ✅** | T-Mac: ±15 µm + 6 µm/m (≈ 0.2 mm at 30 m); 30 m max range; 360° horizontal, ±45° vertical acceptance | AT960: used ~€37,760 (2016); new quote-only. T-Mac: quote-only | ✅ |
| Robot odometry + ICP (GMR sample) | ~20 mm RMS | free | ❌ ~7× too coarse |
| Fiducials / AprilTags | mm-level at best | cheap | ❌ The camera faces the object, not tags |
| Drone-style RTK | ~1 cm + 1 ppm; GPS is poor indoors | — | ❌ |

**Error budget (why 3 mm is achievable):** tracker/T-Mac ≈ 0.2 mm + camera-to-probe calibration ≈ 0.2 mm + Zivid noise ≈ 0.3 mm → combined ≈ **0.4 mm**, about 7× inside the 3 mm limit.

**Limits to be ready for:** needs **line of sight**, and **one tracker follows one probe at a time** (→ D10).

---

## D7 · Arm: Universal Robots UR10e

| Option | Reach / payload | Price | Verdict |
|---|---|---|---|
| **UR10e ✅** | 1.3 m, 12.5 kg, 6 joints, 33.5 kg | ~$45–48.6K new; ~€27.5K used | ✅ |
| UR5e | Shorter reach, 5 kg | $30–45K | ❌ Reach too short for undersides |
| FANUC industrial (GMR sample) | Larger | higher | ❌ Heavy; needs fencing; copying the sample |
| Spot Arm | Integrated gripper arm | Spot + Arm ≈ $120–140K | ❌ See D8 |

**Why UR10e:** official URDF (Rule 16), longest reach in its class, carries Zivid + T-Mac (~2–3 kg) easily, and is sold as an option on the MiR MC250 (D8).

---

## D8 · Floor robot: MiR MC250 (changed from Clearpath Ridgeback)

| Option | Key specs | Price | Verdict |
|---|---|---|---|
| **MiR MC250 ✅** | One commercial product: MiR250 base + UR10e (UR5e/UR16e options). Up to 4.5 h running time, 2.0 m/s, 186 kg payload | quote-only | ✅ |
| Clearpath Ridgeback + UR10e | Omnidirectional, 100 kg payload, 1.1 m/s | $37,500 (base only) | ⚖️ Original pick, now runner-up |
| Boston Dynamics Spot | 14 kg payload, ~1.5 h battery, 1.6 m/s | $74,500 base | ❌ Can't carry a UR10e (33 kg); FAQ requires leg animation |
| Spot + Spot Arm | Integrated | ~$120–140K | ❌ Shorter-reach gripper arm; same animation cost |
| Clearpath Husky | Outdoor rough terrain | — | ❌ Hangar floor doesn't need it |
| Slip Robotics SlipBot (GMR sample) | Heavy duty | — | ❌ Copying the sample |

**Why we switched (Fri 8:20 AM):** the MC250 is **sold as one integrated product** (base + arm), which is stronger evidence for Rule 1 ("real commercial product"), and MiR **publishes battery running time** (Rule 3 needs real battery numbers; we couldn't find the Ridgeback's). It's also faster (2.0 vs 1.1 m/s). **What we gave up:** the Ridgeback's sideways (omnidirectional) motion and its public price.

---

## D9 · Reaching surfaces above ~4 m: the hangar's overhead crane

**What we found (Step 2):** the hangar STL includes an overhead bridge crane. Its runways run along both long walls at ~20 m, the bridge underside is at 19.5 m, and a trolley/hoist covers the whole floor.

| Option | Pros | Cons | Verdict |
|---|---|---|---|
| **Crane carrying a UR10e + Zivid + T-Mac head ✅** | Already in the hangar (no added structure cost); reaches any height; GMR's sample used it | Head sways, but the tracker measures the *actual* pose, so sway doesn't add error. Only 2.5 m clearance above a 787 tail. | ✅ |
| Lidar-only top surfaces | Free | ~2 cm noise → no 3 mm coverage on tops | ❌ |
| Drone + precision scanner | Reaches anywhere | No commercial drone carries a tracker-grade scanner; vibration | ❌ |
| Telescoping mast on floor robot | Commercial columns exist | Tip-over limits; still short of a 17 m tail | ❌ |

---

## D10 · Getting each tracker within 30 m of the work: tracker carts

**The problem:** the T-Mac's maximum range is 30 m, but the hangar is 80 × 72 m and the object can be anywhere. The hangar centre is ~36–40 m from every wall.

| Option | How it works | Pros | Cons | Verdict |
|---|---|---|---|---|
| **Tracker carts ✅** | Each AT960 rides a MiR250. After Tier 1 finds the object, each cart drives to a station within 30 m of its robot's work zone, stops, and re-locates itself (D11) | Works for any object position; both scanners work in parallel; standard tracker practice ("move the tracker, re-orient to the network") | Adds 2 carts to the BOM; tracker must be stationary while measuring | ✅ Chosen by David, Fri 8:15 AM |
| Fixed trackers on galleries | Bolted to the 6 m / 12 m galleries | No extra robots | Centre of floor is beyond 30 m from every wall → need 4+ trackers (very expensive) | ❌ |
| One shared tracker | One tracker on a cart, alternating between the floor robot and the crane head | Cheapest | Scanners can't work at the same time → about 2× scan time | ❌ (fallback if budget forces it) |

---

## D11 · How each tracker locates itself: reference reflector network

| Option | Accuracy | Verdict |
|---|---|---|
| **16 reflector nests fixed on gallery columns ✅** | The tracker measures 4+ known nests after each move → sub-mm world-frame pose (standard tracker practice) | ✅ |
| Survey the tracker once and never move it | sub-mm | ❌ Conflicts with D10 (carts move) |
| Cart's own lidar localization | ~cm | ❌ Not accurate enough to anchor 3 mm work |

Reflector nests are **targets, not sensors**, so they don't count toward the 20-sensor limit (FAQ). Their positions are surveyed once at installation (modeled with ~0.05 mm error).

---

## D12 · Code structure: enforce the STL rule

| Option | Verdict |
|---|---|
| One codebase, rely on discipline | ❌ A reviewer can't easily verify it; instant DQ risk |
| **`sim/` (may read object STL) · `autonomy/` (may not) · `eval/` (dev scoring only) + an automated test that fails if `autonomy/` opens any STL but the hangar ✅** | ✅ |

---

## D13 · Search approach: fixed lidars vs crane sweep

**David's idea (Fri 9:00 AM):** put one lidar on the crane head and sweep the hangar first, instead of many fixed lidars.

| Option | Sensors | Test results | Verdict |
|---|---|---|---|
| **Fixed lidars on galleries ✅** | 7 (after D14) | Floor 99.6% visible, 99.6% around the 787; 30 cm part 8/8; all test objects found | ✅ |
| Crane sweep, 1 pass + 4 corner lidars at 3 m | 5 | Floor 99.6%, but only **93.4% around the 787** (aircraft shadows); 2–3× more raw hits on small parts | ❌ fails shadow check |
| Crane sweep, 2 passes (y = ±12 m) + 4 corners | 5 | Floor 99.6%, **98.0% around the 787**; detection produced false objects from moving-sensor pose error | ❌ not pursued |

**Why fixed lidars won** (compared on time, setup, calibration and error):

- **Setup:** bolt on once; self-calibrate by ICP to the hangar map (measured 1–2 mm). Sweep: crane head + 4 corner lidars + the bridge's moving position added to the map.
- **Calibration:** static and one-time. Sweep: continuous (encoders + ICP every 0.5 s + motion deskew).
- **Error:** static is the lowest possible. Sweep: moving-pose error caused false detections at grazing angles.
- **Time:** search in ~5 s. Sweep: +2.5–5 min.
- **Risk:** none. Sweep: blind first pass could hit an object taller than the bridge (19.5 m underside); crane speed isn't given in the brief.
- **During scanning:** fixed lidars watch the whole hangar the entire time (collision monitoring, robot tracking). Sweep: only 4 corners watch.
- **What we gave up:** 2 sensor slots and ~$1,500. We aren't short of either.

**Engineering lesson recorded:** a lidar mounted on the crane would also have to account for the bridge itself moving. In the hangar STL the bridge sits at x ≈ −12 m; once the crane moves, the map must be updated from the crane encoders or the bridge shows up as a false "object."

---

## D14 · How many fixed lidars, and where: 12, proven minimum (symmetric)

**Superseded:** 12 → 11 after GMR's Rule 4 ruling (D21) → **9** once the crane-head lidar took over the tall-object rules (D22). This section records how the method was built.

**Method: exact optimization, not trial and error.** Choosing sensor positions so that every point is seen enough times is a *set-cover* problem. We solve it with **integer linear programming (ILP)**, using the open-source HiGHS solver. It returns the minimum number of lidars and **proves** that no smaller layout among the candidates meets the requirements.

**Candidates:** a possible mount every 2.5 m along all four walls at **five heights**: the 6 m catwalk (on the railing, 6.6 m, or hung under the deck lip, 5.6 m), the 12 m catwalk (12.6 m / 11.6 m), and under the crane runway beams (19.0 m). 470 candidates in total. Each is a Livox Mid-360 mounted upside down, aimed at the hangar centre.

**Formulation:**
- **Variables:** x_i ∈ {0, 1}, meaning "is there a lidar at candidate i?"
- **Objective:** minimize Σ x_i (the number of lidars).
- **Constraints:** for every test point p, Σ_i V(i, p) · x_i ≥ k, where V(i, p) = 1 if candidate i can see p (inside its 360° × 59° field of view, within 40 m, and with nothing in the way: catwalks, railings, stairs and crane are all raycast).

**Requirements ("thorough"), about 8,000 test points:**

| Test points | Requirement | Why |
|---|---|---|
| Floor (0.3 m), 3 m level | seen by **≥ 2** lidars | no single point of failure |
| Floor around and under a 787 | seen by **≥ 2** | big objects cast shadows |
| 8 m and 15 m levels | seen by **≥ 1** | must see the **tops** of tall objects (crane safety) |
| Floor | **≥ 2 "good" views**, each ≥ 6 expected returns on a 30 × 20 × 10 cm part | small parts must get enough points to detect |

The expected-returns physics: returns = point rate × scan time ÷ FOV solid angle × (part's projected area ÷ range²). It was calibrated against the full simulation: the model predicts ≥ 24 returns over 99% of the floor for the chosen layout, and the simulation measured ≥ 28.

Points that **no** candidate can see (0.2–0.4%, behind the stair tower) are reported and excluded.

**Results:**

| Solve | Lidars | Status |
|---|---|---|
| Symmetric (every lidar's mirror image also chosen) | **12** | **Proven optimal** |
| Unrestricted | 11 found (lower bound 9) | Not proven within 3 min; asymmetric, mixed heights |

**Choice:** a symmetric layout (David: consistent, easy to install and explain), so **12 is the proven minimum**. Among the 12-lidar optimal layouts we chose **3 per wall, all on the 12 m catwalk** (long walls at x = 0, ±20 m; end walls at y = 0, ±15 m; z = 12.6 m). It wins every tiebreaker:
- One mounting height: one bracket design, one cable route along a single catwalk.
- The most returns on small parts: at least 28 points in simulation, vs 19 for the solver's own 12.
- The 15 m level seen by ≥ 2 lidars everywhere: 100%, vs 75%.

**Verified in the full simulation** (`scripts/eval_layouts.py`):
- Floor seen 99.6% (≥ 2× everywhere it can be seen); 15 m level 100% (≥ 2×); around the 787 99.6%.
- 30 cm part found **20/20** (8 random spots plus directly under every lidar), with at least 28 points each.
- All 5 test objects and the 787 found; the 787's top detected at 16.6 m vs 17.0 m true.

**Trade-off accepted:** the sensor budget is 19 of 20 if the T-Mac probes count as sensors (17 if they count as tracker targets; question sent to GMR). **Fallback:** the solver's asymmetric 11-lidar layout (also passes the full test), or re-solve with a longer time limit for the exact asymmetric minimum.

---

## D15 · Detection method: beam-range change detection

| Version | How it decided "not hangar" | Problem found | Fix |
|---|---|---|---|
| v1 | Point is > 15 cm from the hangar surface | **Missed a 10 cm part lying flat** (all its points are within 15 cm of the floor) | → v2 |
| v2 | Beam came back shorter than the map predicts (> 10 cm) | Moving/edge beams near thin railings came back "short" from tiny pose error → false objects | → v3 |
| **v3 ✅** | Shorter than predicted by > 4σ, where σ is computed **per beam** from range noise, pose uncertainty and incidence angle; points sitting on known structure (not floor) are ignored; clusters seen by ≥ 2 sensors are preferred | — | ✅ 8/8 small part, 6/6 objects, no false clusters |

---

## D16 · Tall objects: the bridge passes over, the head steps aside

**The question (David):** if the crane can't pass over a tall object, how does the top get scanned?

**Key distinction:** the crane has two parts that clear objects differently.

- The **bridge** spans the full hangar width. Its underside is at **19.5 m**, so it can roll over anything shorter than about **19.2 m** (30 cm margin).
- The **head** (hook frame + arm + camera) hangs below the bridge. Even fully raised, it can't pass over a tall feature such as the 787 tail (17.0 m).

| Case | What happens | Verdict |
|---|---|---|
| **Object top below ~19.2 m (the 787 and every test object)** | To cross a tall feature, the trolley moves the head sideways to a low area (e.g. beyond the wingtips) and the hoist raises it fully; the bridge rolls across; the head comes back in on the other side. The tall feature is a **keep-out zone for the head only**, so it gets scanned from both sides. | ✅ **Design case** |
| Object top above ~19.3 m (reaches the bridge) | The bridge physically can't cross. The crane reaches only the near side; the arm's ~1.3 m reach can't stretch over; the 12.6 m lidars can't see that high; the floor robot can't reach. The far side of the top **cannot be scanned**. | ❌ **Outside the design envelope** |
| Drone for the tops | Would cover the second case | ❌ No 3 mm-class drone sensor; cm-level drone pose (see D1) |

**Decision:** we **assume the bridge can always pass over the object**, moving the head aside when necessary. This is a stated assumption, not a gap: the crane's height sets the tallest object the hangar can work on (an object taller than the bridge would have hit it on the way in unless the bridge was parked out of the way first), and real hangars are sized around the aircraft they serve.

**What the system still does (safety):**

- Tier 1 measures the object's height **before** the crane moves (the lidars see the 8 m and 15 m levels, D14).
- If the measured top is within 30 cm of the bridge underside, the planner does **not** move the bridge across it. It scans what it can reach and the report flags the uncovered strip.
- In the head's keep-out zones the planner routes the head around, never over.

**Test object:** an **~18.5 m tall** object (the bridge passes, the head can't) to exercise the "step aside" maneuver in Step 9. This replaces the 22 m object proposed earlier, which tests the out-of-envelope case.

---

## D17 · Floor-robot lidar dropped

**Question (David):** do we need a lidar on the floor robot just to map under the aircraft?

**Why the map under the object matters:** the floor robot works under the belly and wings. With "unknown = blocked," it can only drive and move its arm where a sensor has proven the space empty, so it needs a map of that space.

**Finding (Step 9a):** after fixing how the map treats beams with no echo (D18), the **wall lidars alone** prove 80% of the space around the 787 free, including under the fuselage. The MiR250's own safety scanners and 3D cameras (part of the base, always on) see obstacles at floor level, and the Zivid on the arm sees what is directly above.

**Decision:** drop the floor-robot Mid-360 (frees a sensor slot and $749). **Cost found:** before scanning, the lidars now see 84% of the 787's true surface instead of 99%. The missing 16% is low (median 2.4 m: lower fuselage, engine bottoms, gear area). Step 9b finds it from the floor robot's own Zivid captures (re-planning). **Change our mind if:** 9b can't recover that surface.

---

## D18 · Crane-head lidar added

**Problem found in Step 9a:** the crane head reached almost none of its views. Two causes:
1. **No-echo beams (modeling fix).** Near-horizontal lidar beams travel past 40 m and return nothing, so the upper hangar was never proven free. A beam with no echo still proves its path is empty for 35 m (a Mid-360 detects a 10%-reflective surface at 40 m; 5 m margin).
2. **The wall lidars (12.6 m) can't see above ~16–17 m.** That is where the crane head and its cables move, so the crane could never prove its path safe. It also means a very tall object's top would be under-measured.

| Option | Verdict |
|---|---|
| **Mid-360 under the crane hook frame ✅** | From the raised head (17.9 m) it maps the whole top layer in a few scans; the head only moves to spots already proven free ("prove before move"). ~$749, 1 sensor slot. |
| Assume the space above the object is free | ❌ Unsafe: an 18.5 m tail would be measured as ~16.5 m |
| Crane sweep before scanning (D13) | ❌ Same sensor, but moving blind on the first pass |

**Result:** unknown space dropped from 41% to **3%**; the crane head now reaches **80%** of views, unreachable **6%** (after also fixing the crane arm placement: the frame hangs 0.6 m to the side of the camera, not straight above).

---

## D19 · How we read Rule 4 (sensor count)

**Superseded (Fri 2:49 PM): GMR answered. See D21.**

Rule 4 / FAQ: one commercial product = one sensor; fixed targets and fiducials don't count. Two items are unclear, so we **asked GMR**: (1) do the three MiR250 bases count (built-in safety scanners and cameras, not used for scanning)? (2) does the T-Mac count (it is measured, it doesn't measure)?

| Reading | Count |
|---|---|
| Neither counts | 17 |
| **Our working reading: T-Mac counts, bases don't** | **19** |
| Both count | 22 → **fallback: one tracker cart serving both scanners in turns = 20** (−1 AT960, −1 MiR250; slower, ~$74K cheaper) |

**Plan:** build the main design; make the planner support one or two tracker carts and simulate both; state the reading in the write-up. Cut-off: no answer by Sat ~6 PM → submit the main design with the stated reading and the fallback's numbers.

---

## D20 · Making the scan faster without losing coverage

| Change | Before | After | Why |
|---|---|---|---|
| Camera distance tried first | 1.8 m | **2.2 m** | ~50% more area per picture; Zivid noise ~0.9 mm (sim), still far inside 3 mm |
| Planning footprint | whole image | **central 80%** | Neighbouring pictures overlap, so no thin unimaged strips; removed 9 h of re-visits (Bug B20) |
| Later rounds | any gap | **only holes worth ≥ 15 pieces** | No crane trips for slivers |
| Crane speeds | guessed 0.5 / 0.3 / 0.15 m/s | **0.75 / 0.30 / 0.25 m/s** (bridge / trolley / hoist) | US DoD crane guide spec (UFGS 41 22 13.14): bridge ≤ ~750 mm/s, trolley 250–300 mm/s, hoist 10–50 ft/min for a 3 t hoist; our head weighs ~0.2 t, so the top of the hoist range |

**Result on the 787:** 16 h 56 → 5 h 55 at the same coverage (11 lidars). **Sensitivity:** a faster (computer-controlled) crane would help, but the crane head's time is ~50% moving, ~25% arm, ~20% settling; we report faster speeds only as a what-if.

---

## D21 · GMR's Rule 4 ruling (Fri 2:49 PM): we were at 21 of 20

**GMR's answer:** each **MiR250 base counts as one sensor** (built-in scanners/cameras are part of the product). **One tracker + one T-Mac = one unit; each additional tracker or T-Mac = +1.** Both go in the BOM and sensor config.

| Item | Units |
|---|---|
| Mid-360: 12 wall + 1 crane head | 13 |
| Zivid 2+ | 2 |
| 2 AT960 + 2 T-Mac (1 + 1 + 1) | 3 |
| 3 MiR250 bases | 3 |
| **Total** | **21** |

**Options:** (A) 11 wall lidars, the solver's proven layout → 20 of 20, no time penalty; (B) one tracker cart shared by both scanners → 19, slower. **Chose A** (time is scored against cost).

---

## D22 · 9 wall lidars: proven minimum once the crane-head lidar covers tall objects

**Question (David):** what does each lidar actually add? L10 of the 11-layout mostly served the **15 m level**, a rule added before the crane-head lidar existed. The crane-head lidar now measures tall-object tops and maps above ~16 m.

**Re-solve** without the 8 m / 15 m rules: **9 lidars, optimality proven** (11 s). Detection test: 30 cm part found at 17/17 spots (min 14 points), all test objects found; tall-object checks handled by the crane-head lidar (787 top raised from 15.5 to 17.1 m; Bug B23 fixed first). **Full scan:** 87.9% vs 88.3% with 11 lidars (same within run-to-run variation). **Sensors: 18 of 20 (2 spare).**

**Placement of each lidar** (why that wall, that spot, that height) and the **two alternatives David proposed** (L3 to the west wall: 7.1% of the floor fails; L6 stacked with L7: 3.6% fails) are in the separate document *Lidar Placement Rationale*.

---

## D23 · Floor robot first for low surfaces

**Found with the sanity-check tool** on a car-sized box (1.5 m tall): the crane imaged the roof. Views were tried at 2.2 m first, which puts the camera above a low roof out of the floor robot's reach.

| Version | What it did | Result |
|---|---|---|
| v1 | forced 1.0 m close-ups for the floor robot | **Backfired:** the floor robot can't reach the middle of a 3.5 m roof, so the crane took many small views (3 → 17 min) |
| **v2 ✅** | extra floor-height views **reserved for the floor robot** (dropped if it can't reach them, never handed to the crane); floor-height views count 2× when choosing | Box: 96.5% of the scannable surface in 4 min, crane only for the roof middle. 787: **6 h 52 → 6 h 30** at the same coverage |

**Pre-scan assessment (added):** before any robot moves, the planner prints the object's size, the share the floor robot can image, the share that needs the crane, and which robots and how many tracker carts to deploy. If nothing needs the crane, it stays parked and one cart is enough.


---

## D24 · Machines never share floor space (robot-vs-robot collisions)

**Found by the new robot-vs-robot check (V8):** on the 787 the floor robot stopped within arm reach of its own tracker cart 10 times. The carts' stations had been chosen only for line of sight to the camera.

| Rule | Distance | Why that number |
|---|---|---|
| A cart may not park near a floor-robot stop, a low crane stop (arm can reach 2.2 m height) or the charger | **2.2 m** | arm reach 1.42 m + arm mount 0.2 m + cart radius 0.4 m + 0.2 m margin |
| The two carts may not park near each other | **1.4 m** | 2 × cart radius 0.4 m + 0.6 m margin |
| The floor robot drives around every parked cart | **1.1 m** | cart radius 0.4 m + robot half-width 0.6 m + 0.1 m |

**Alternative considered:** timing (a cart waits until the robot leaves). Rejected: the cart must already be parked and locked on before the robot's first picture at that stop, so space separation is simpler and always safe. **Cost:** fewer stations to choose from; the run reports any view no station can see (0 so far).
---

# Sensor count (Rule 4: max 20)

| Item | Count |
|---|---|
Counted per **GMR's official ruling** (Fri 2:49 PM, D21):

| Item | Units |
|---|---|
| Livox Mid-360, wall (D22) | 9 |
| Livox Mid-360, crane head (D18) | 1 |
| ~~Livox Mid-360, floor robot~~ (dropped, D17) | 0 |
| Zivid 2+ MR130 (floor robot + crane head) | 2 |
| Leica AT960 + T-Mac: 1st tracker with 1 T-Mac = 1, 2nd tracker +1, 2nd T-Mac +1 | 3 |
| MiR250 bases (floor robot MC250 + 2 tracker carts) | 3 |
| Crane-head SICK safety scanner (counted conservatively) | 1 |
| **Total** | **19 of 20** (1 spare) |

Reflector nests and fiducials don't count (FAQ).

---

# Sources
- Livox Mid-360 price ($749): livoxtech.com/showcase/13
- Ouster OS1/OS0 specs and prices: ouster.com; OS1 rev7 datasheet; roboticscenter.ai; investors.ouster.com
- DJI Zenmuse L2 / Matrice 350: enterprise.dji.com
- Zivid 2+ MR130 specs: zivid.com/zivid-2-plus-mr130; price (€12,500, M130): stemmer-imaging.com
- Photoneo MotionCam-3D: photoneo.com
- Leica AS1 / AS1-XL: hexagon.com (product page, AS1-XL datasheet, 2021 press release)
- Leica AT960: hexagon.com; used price: machineseeker.com
- Leica T-Mac: hexagon.com/products/leica-t-mac; precision: Fraunhofer IGP T-Probe/T-Mac data sheet
- UR10e: vention.io; standardbots.com; machineseeker.ie; UR10e datasheet
- MiR MC250 / MiR250: Konica Minolta Australia product pages; mobile-industrial-robots.com; MiR250 datasheet (howtorobot.com)
- Clearpath Ridgeback: roboticscenter.ai; uwaterloo.ca
- Boston Dynamics Spot: standardbots.com; robotomated.com; grabarobot.com
- Intel RealSense D455: support.realsenseai.com
