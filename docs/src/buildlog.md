---
title: "Build Log: GrayMatter Hangar Scan Challenge"
subtitle: "Everything we did, in order, and why · updated Sat Dec 5, 2026, 3:10 PM ET"
---

# Status at a glance

| | |
|---|---|
| **Deadline** | ~6:45 AM ET Sun Dec 6 (our target: submit by 4:00 AM) |
| **Current step** | Step 10: scan.ply (code written; run pending) → Steps 11–12 viewer and website |
| **Done** | Scope read · plan written · 3 mm decision · cost estimate · Mac environment set up · project folders created · equipment rationale v1 |
| **Open decisions** | None right now |
| **Questions for GMR** | Drafted in plan; not yet sent |

---

# Log

### 1 · Read the challenge (Fri 6:53–6:56 AM)
- **What:** Signed in to the challenge site in Claude's browser and read every tab (Brief, Environment, Sample Submission, Upload Submissions, Ask Questions with all FAQ answers, Results).
- **Output:** *GrayMatter Hangar Scan Challenge - Scope Notes.pdf*
- **Key facts:** 48 h, simulation only. One unknown object per test; 10 hidden test objects. Max 20 sensors, real products and specs only. Output: one stitched PLY. Deliverables: BOM PDF + write-up, sensor config, GitHub repo, public sim link (live 120 h), optional video. Reading the object STL in the pipeline = instant disqualification.

### 2 · Wrote the build plan (6:56–7:00 AM)
- **What:** A 15-step plan with a goal, method, "done when," and "defend it" for each step, plus likely interview questions.
- **Output:** *GrayMatter Take-Home Build Plan.pdf* (also saved to the Job Search project).
- **Core design:** Tier 1 = fixed lidars find the object by subtracting the known hangar map. Tier 2 = mobile arm robots scan up close. All poses estimated, never read from the sim.

### 3 · Decision: build for the 3 mm rule (7:04 AM)
- **Why:** the Brief defines coverage as a point within 3 mm. The Results page reports coverage at 100 mm, but its one entry isn't a reliable target.
- **Consequences:**
  1. Lidar points don't go in the final PLY (2 cm noise can't hit 3 mm and only hurts RMS).
  2. Pose accuracy becomes the main problem. GMR's sample had ~20 mm pose error → 0.13% coverage at 3 mm. **Added a laser tracker** to measure the scanner pose to sub-mm.
  3. Tall surfaces (>~4 m) are a reach problem → ask GMR about the overhead crane.

### 4 · First cost estimate (7:07 AM)
- ≈ **$230K** without a laser tracker; ≈ **$275K–$430K** with one (tracker price is quote-only).
- Benchmarks: GMR sample ≈ $336K; the one judged entry = $697K.
- Biggest cost drivers: 2 × UR10e (~$97K), 2 × Ridgeback ($75K), tracker.

### 5 · Set up the Mac (7:03–7:20 AM)
- **Problem:** Claude's own workspaces can't install Python packages (network blocked), so the code runs on David's Mac.
- **Did:** `pip3 install open3d trimesh numpy scipy fastapi uvicorn` → Open3D failed to load (missing `libusb`) → installed **Homebrew** → `brew install libusb` → verified.
- **Result:** Python 3.14.7 · Open3D 0.20.0 · trimesh 5.2.2 ✅

### 6 · Created the project structure (7:20 AM)
```
GrayMatter Hangar Project/
  sim/        simulator: MAY read the object STL (scene, raycasting, collisions)
  autonomy/   pipeline: may NOT read the object STL
  eval/       dev-only scoring against ground truth
  web/        website backend + viewer
  config/     sensors.yaml (specs + datasheet links)
  data/       hangar STL, sample 787, sample scan
  docs/       BOM, write-up, these logs
  scripts/    one-off dev tools (e.g. inspect_scene.py)
  tests/      includes the "autonomy never reads the object STL" test
  out/        generated results
```
- **Why:** the folder split makes the STL rule (Rule 7 / Rule 12) visible to a code reviewer.

### 7 · Wrote the Step 2 inspection script (7:20 AM)
- `scripts/inspect_scene.py` loads the hangar and the 787 and reports size, units, which axis is up, where the structure is by height, and cross-section drawings (SVG) at 2 m, 12 m and 22 m.
- **Download attempt:** `curl` → **HTTP 401**. The files need the logged-in browser session. **Fix:** download through the site's buttons in Chrome, then move the files into `data/`.

### 8 · Equipment research (7:21–7:25 AM)
- Compared alternatives for every job (search sensors, precision sensor, pose reference, arm, base, high reach).
- **New finding:** Hexagon's **Absolute Scanner AS1** is built to be tracked by the Leica AT960 (~50 µm system accuracy at up to 30 m). It's a stronger precision option than Zivid + a separate tracker probe. Open decision.
- **Output:** *Design Decisions & Equipment Rationale.pdf*

### 9 · Step 2: inspected the hangar (7:26–7:35 AM)
- **Files:** `curl` couldn't download them (HTTP 401, the site needs your login), so they were downloaded in Chrome and moved into `data/` (hangar STL, 787 STL, sample scan) and `docs/` (sample BOM).
- **Ran** `scripts/inspect_scene.py`, then analyzed the geometry further (views saved in `out/step2/hangar_views.png` and `bands.png`).
- **Findings:**
  - Units are **metres**, **z is up**, and the origin is at the floor centre. Interior is **80 × 72 m** (x from −40 to 40, y from −36 to 36). Walls are 0.5 m thick. The mesh is watertight.
  - **Pitched roof:** eaves ~24 m, ridge **31 m** running along x (peak at y = 0).
  - **Overhead bridge crane is in the model:** runway rails along both long walls (y = ±35) at ~20 m. The bridge girder spans the hangar at x ≈ −12 (z 19.5–23.4 m) with a trolley/hoist at y ≈ 6. **Underside of the bridge = 19.5 m.**
  - **Two perimeter galleries (catwalks)** at ~6 m and ~12 m run around all four walls, ~4.5–6 m deep.
  - **Stair tower** in the east side (x ≈ 36–40), climbing to the 6 m gallery.
  - The **floor is otherwise completely clear**.
  - The **sample 787-10** is 68.3 × 60.1 × 17.0 m and is centred on the floor. Its tail top (17.0 m) is only **2.5 m below the crane bridge**.
- **What this means for the design:**
  1. **The crane solves the "reach tall surfaces" problem.** It can carry a scanner head anywhere over the floor (bridge moves along x, trolley along y, hoist lowers). Because the laser tracker measures the scanner's actual pose, crane sway doesn't hurt accuracy. *We'll still ask GMR to confirm we can use it.*
  2. **The galleries are ready-made mounting points** for fixed lidars and the laser tracker (6 m and 12 m high, around the whole perimeter). They also block some views from the walls, which the sensor placement must account for.
  3. The ground robots must stay clear of the stair tower, and the crane hook path must stay clear of the object (sample keep-clear zone: z ≥ 18 m).

### 10 · Decisions locked (7:30 AM)
- **Precision scanner: Zivid 2+** (not the Leica AS1). Why: public price (~€12,500), GMR's own sample used a Zivid 2+, and an area camera is simpler to simulate than a sweeping line scanner. Its pose comes from a Leica AT960 laser tracker via a 6-DOF probe mounted next to it.
- **Use the hangar's overhead crane** to carry a scanner head for surfaces above floor-robot reach.
- **Design target: 3 mm coverage** (the Brief's definition).

### 11 · Step 3 started: sensor config + robot choices (7:40–8:25 AM)
- **Researched specs:** Zivid 2+ MR130 (0.8–2.7 m working range, 79 × 66 cm FOV at 1.3 m, 150 ms capture) and Leica T-Mac (30 m max range, ±15 µm + 6 µm/m).
- **New problem found:** the T-Mac only works within **30 m** of its tracker, but the hangar centre is ~36–40 m from every wall.
- **Decision (David, 8:15 AM): tracker carts.** Each AT960 rides a MiR250 cart that parks near the work and re-locates itself by measuring 16 reference reflectors fixed on the gallery columns. Options considered: fixed gallery trackers (needs 4+), one shared tracker (2× slower).
- **Change: floor robot is now the MiR MC250** (MiR250 + UR10e, sold as one product, published 4.5 h battery) instead of Clearpath Ridgeback + UR10e. Why: stronger "real commercial product" evidence and real battery numbers for Rule 3.
- **Wrote `config/sensors.yaml`:** every sensor with FOV, range, resolution, noise (sim noise = 1.5× datasheet), datasheet link; robots; reference network. **17 of 20 sensors.** Values still marked VERIFY get checked against PDF datasheets.
- **Error budget:** tracker ≈ 0.2 mm + camera-to-probe calibration ≈ 0.2 mm + Zivid noise ≈ 0.3 mm → ≈ 0.4 mm total, ~7× inside the 3 mm limit.
- **Expanded the rationale document** into a full decision record: *Design Decisions & Equipment Rationale.pdf* (12 decisions, every option considered).

### 12 · Step 3 done: BOM draft v1 (8:25–8:35 AM)
- **Priced every line** with a source or an estimate basis. **Draft total ≈ $436,500.**
- Notable choices: **secondhand AT960 trackers** (~€37,760 each, machineseeker listing). The brief allows secondhand prices, and this cuts the biggest cost.
- **Still soft:** T-Mac price (placeholder $30K each, no public price found); MC250 bundle (estimated from MiR250 $30K + UR10e $48.6K + top module).
- Crane excluded (already installed). Reflector reference network = 4 packs of Leica Red-Ring Reflectors ($8,900/pack, Hexagon shop).
- **Output:** *BOM draft v1.pdf* (landscape, same columns the final BOM needs: make/model, qty, unit price, source, premium justification in Notes).

### 13 · Step 4: simulator core + sensor models (8:25–8:33 AM)
- **Wrote:** `sim/poses.py` (4×4 pose math; `perturb()` models an *estimated* pose), `sim/scene.py` (hangar + object in Open3D's raycasting engine; the only code allowed to read the object STL), `sim/sensors.py` (Livox Mid-360 and Zivid 2+ models, specs read from `config/sensors.yaml`), `scripts/step4_test.py`.
- **How the models work:** each sensor shoots rays in its real pattern (lidar: random directions in 360° × 59°, 200k/s; Zivid: a pinhole pixel grid with the real FOV). Hits outside the working range or at grazing angles are dropped; Gaussian noise is added (Zivid noise grows with distance²).
- **Results (run on David's Mac):**
  - Zivid under the fuselage: 313,344 points in 0.08 s, **0.29 mm RMS error, 100% within 3 mm**.
  - Zivid beside the fuselage: 117,550 points, **0.23 mm RMS, 100% within 3 mm**.
  - Gallery lidar (12 m): 156,621 returns in 0.07 s, 9.1% on the 787, max range 40 m (as specified).
  - The 787 belly is only 2.0 m off the floor → the floor robot reaches it easily.
- **Meaning:** the precision sensor clears 3 mm ~10× over (sensor noise only; tracker + calibration error added in Step 10). Raycasting is fast enough to use a finer pixel grid than planned.

### 14 · Step 5: scoring tool validated (8:37–8:40 AM)
- **Wrote** `eval/score.py` (dev only). It applies the Brief's rules: covered = a cloud point within 3 mm; points >100 mm from the surface are thrown out; points 3–100 mm count in RMS only; coverage is area-weighted (2M uniform surface samples).
- **Validation on GMR's sample scan:** ours **0.13% @ 3 mm** (GMR: 0.13%) and **10.83% @ 100 mm** (GMR: 10.9%). ✅ The scorer matches.
- **Key insight: coverage at 3 mm needs DENSITY, not just accuracy.** GMR's points were accurate (3.4 mm RMS to the surface, all accepted), but they were downsampled to ~2–3 cm spacing, so almost no surface lies within 3 mm of a point.
- **Consequence / known issue:** a 787 at ~3.5 mm spacing ≈ 170 M points ≈ 2 GB PLY. Plan for Step 10: output on an even grid just under the coverage limit (minimum points, full coverage) and test the download size on the website.
- **Side check (David asked about hidden AI instructions):** scanned every page of the challenge site (including hidden elements and HTML comments) and the sample BOM PDF. Nothing hidden; the only AI mention is Rule 14 ("AI tools are permitted").

### 15 · Step 6: object detection + lidar self-localization (8:40–9:22 AM)
- **Wrote:** `autonomy/localize.py` (ICP of a scan onto the hangar map), `autonomy/detect.py` (change detection), `scripts/make_test_objects.py` (5 test objects), `scripts/step6_test.py`.
- **Self-localization:** each fixed lidar starts from an installation-survey pose (8–28 mm off) and ICP-matches its scan to the hangar STL → **1.0–1.8 mm, ≤ 0.002°**. No expensive survey needed.
- **Detection bug found and fixed:** the first version ("> 15 cm from the hangar surface") silently threw away a 10 cm part lying on the floor. Now **beam-range change detection** (is each beam shorter than the empty hangar predicts?), with a per-beam uncertainty threshold, edge-artifact filter, and preference for clusters seen by ≥ 2 lidars.
- **Crane-sweep search** (David's idea: one lidar on the crane head + 4 corner lidars) tested and rejected (D13): it fails the aircraft-shadow check on one pass; moving-sensor pose error caused false detections. Kept in the report.

### 16 · Step 6: lidar placement solved exactly (9:26–11:12 AM)
- **Early hand-placed and greedy layouts superseded.** They taught us three requirements: no single-coverage zones (David spotted them), the **tops of tall objects** must be seen (a low-only layout saw the 787 tail at 10 m instead of 17 m), and a symmetric, consistent layout (David).
- **Method: integer linear programming** (`scripts/step6_ilp.py`, HiGHS solver). 470 candidate mounts (every 2.5 m, 4 walls, 5 heights); minimize the lidar count subject to ~8,000 visibility/redundancy/small-part constraints (D14).
- The small-part constraint uses a **physics model** of expected lidar returns, **calibrated** against the full simulation (two earlier thresholds were too strict and forced 17–20 lidars; recorded).
- **Results:** symmetric minimum **12 (proven optimal)**; unrestricted 11 found (9–11). All pass the full detection test.
- **Decision: 12 symmetric, 3 per wall on the 12 m catwalk.** Same count as the proven optimum; best tiebreakers (single height, ≥ 28 points on a 30 cm part, 15 m level seen ≥ 2× everywhere).
- **Housekeeping:** old exploration scripts/layouts/graphics moved to `archive/` folders. **All code commented line by line** (David's request).
- **Outputs:** *Lidar layout (ILP, 12).png*, Decision Record v5 (D14 rewritten around the solver).

### 17 · Step 8: robots built and tested (11:13–11:30 AM)
- **Wrote:** `shared/hangar_geometry.py` (cuts the crane bridge out of the hangar STL so it can move), an updated `sim/scene.py` (bridge at any x), `sim/robots.py` (UR10e kinematics, floor robot, crane head, tracker carts, batteries, motion timing), `sim/collision.py` (clearance checks), `scripts/step8_test.py`. All commented.
- **UR10e kinematics check:** forward kinematics reproduce UR's published reference pose exactly; inverse kinematics aim the camera with 0.000 mm / 0.0000° error.
- **Results (David's Mac):**
  - **Floor robot:** drove 41.4 m in 38.5 s; arm move 2.5 s; belly scan (1.0 m standoff) **0.17 mm RMS, max 0.76 mm, 100% within 3 mm**; no collisions; 0.25% battery.
  - **Crane head:** bridge 17 m + hoist 8.3 m in 55.8 s (hoist is the slow axis; speeds assumed); fuselage-top scan (1.3 m) **0.29 mm RMS, max 1.48 mm, 100% within 3 mm**; 1.35 m clearance.
  - **Tracker carts:** cart 1 tracked the floor robot at 13.5 m. **Cart 2, parked under the wing, could NOT see the crane head**: the wing blocked the line of sight.
- **Meaning:** robots, timing and collisions work. Tracker parking spots can't be arbitrary; they must be chosen against the object's shape. Wrote `scripts/step8_stations.py` (map of where a cart can park and see each scanner) as the first piece of Step 9.
- **Decision D16 closed (David):** assume the crane **bridge** can always pass over the object (it clears anything under ~19.2 m); the **head** steps aside to cross tall features such as the tail. Taller objects are outside the hangar's working envelope. Test object changed from 22 m to ~18.5 m.

### 18 · Step 9a: maps, surface, camera views, robot assignment (11:35 AM–12:50 PM)
- **Tracker station map** (`scripts/step8_stations.py`, graphic *Tracker station map (Step 8).png*): where a cart can park and still see each scanner's T-Mac. Fixed a bug first (the parking check counted the floor as an obstacle). Result: the crane head is trackable from 22% of parkable floor spots, both scanners from 13%.
- **Wrote:** `autonomy/occupancy.py` (25 cm cube map: unknown / free / occupied; unknown = blocked), `autonomy/surface.py` (30 cm surface pieces with outward normals), `autonomy/views.py` (camera candidates at 1.8 / 1.3 / 1.0 m, undersides from 2.2 m height; greedy set cover), `autonomy/reach.py` (floor robot / crane head with IK + collision margins against the maps only), `scripts/step9a_test.py`.
- **Run 1:** crane reached ~0 views (71% unreachable). Cause: the upper hangar stayed "unknown".
- **Fixes and decisions:** no-echo beams now carve free space (35 m); **crane-head lidar added (D18)**; **floor-robot lidar dropped (D17)**; crane frame now hangs 0.6 m to the side of the camera (with the frame straight above, the inverted arm's IK failed for most down-looking views; tested on 120 views: all solved first try).
- **Final run (787):** unknown space 3%; 23,236 surface pieces; **2,717 views covering 98.6%**; floor robot 14% / crane head 80% / **unreachable 6%**; 5 min on the Mac. Lidars saw 84% of the true surface before scanning (the rest is low; found from Zivid captures in 9b).
- **Sensor rule check (David):** re-read all FAQ answers. New open question: do the MiR bases' built-in safety sensors count? Question sent to GMR; working reading + fallback recorded (D19).
- **Sanity-check tool (David's request):** `scripts/try_object.py` places any STL anywhere in the hangar, runs the system on simulated sensor data only, grades it against the STL, and opens an interactive 3D page. To be used once the full system is built.
- **Outputs:** *Step 9a coverage plan (787).png*, *Step 9a robot positions (787).png*.
- **Seen in the graphics, for 9b:** a few stray surface pieces from lidar noise send the floor robot to empty floor spots (filter them out); the wing undersides are mostly unseen by the lidars and are the hardest area to reach.

### 19 · Step 9b: the full simulated scan (12:55–1:45 PM)
- **Wrote:** `autonomy/planner.py` (views with a repair loop: unreachable views are banned and re-planned), `autonomy/route.py` (stops, nearest-neighbour + 2-opt tours, floor driving graph, crane moves), `autonomy/tracking.py` (tracker cart stations with line of sight through proven-free space only), `sim/execute.py` (true robot poses with positioning error, true collisions, true tracker line of sight, Zivid captures, batteries, timing), `scripts/step9b_test.py`.
- **First runs:** 82.7% of the 787 imaged in 7 h 40 → stricter "imaged" check 88.6% but 16 h 56 (re-visits) → overlap planning + no trips for slivers + 2.2 m distance + crane speeds from the US DoD spec: **88.9%, 8 h 45 → 5 h 55** (Bugs B17–B21, Decision D20).

### 20 · Sensor count: GMR's ruling, 12 → 11 → 9 wall lidars (2:49–4:30 PM)
- **GMR ruled** (Rule 4): each MiR250 base = 1 sensor; tracker + T-Mac = 1 unit, each extra tracker or T-Mac +1. With 12 wall lidars we were at **21 of 20** → switched to the solver's **11** (D21).
- **David asked what lidar 10 adds** → mostly the 15 m level, a rule that predates the crane-head lidar. Re-solved without the tall-object rules: **9, proven minimum**; full scan 87.9% (vs 88.3%). **18 of 20** (D22). Fixed: crane-lidar points above the wall lidars' measured top were being discarded (B23).
- **Lidar Placement Rationale** written (David's request): one map per lidar showing the floor where it is the *only* second view, its partners, and why that height; plus David's two proposed moves, simulated (L3 to the west wall: 7.1% of the floor fails; L6 stacked with L7: 3.6% fails).

### 21 · Wing undersides, sanity checks, bug log (4:05–5:05 PM)
- **Outer wing undersides were never planned** (B25): the thin wing's top skin "hid" the underside in a distance-only test. Fixed with a facing-direction check → **787: 91.3% imaged, undersides 76% → 86%**; out-of-reach undersides now ~2% of the plane.
- **Sanity-check tool extended** (`--random`, `--full`): car-sized box at a random spot: 96.5% of the scannable surface in 4 min; 12 m tank: 96.5% in 29 min; detection within 3–6 cm of the true size and position; 0 collisions. The unscannable part is the bottom resting on the floor, now reported separately.
- **Floor robot first for low surfaces** (D23, B26): first fix backfired (3 → 17 min on the box), second fix kept: 787 **6 h 52 → 6 h 30**.
- **Bug and Fix Log** started (David's request): 26 bugs + 4 setup issues, each with root cause, fix and verification.

### 22 · Step 10 code + pre-scan assessment (gig time, 5:58 PM–)
- **Wrote** `autonomy/merge.py` (tracker-pose registration; 4 mm grid merge, one averaged point per cube) and `scripts/step10_merge.py` (re-takes every logged capture at 1.25 MP from its true pose, places it with its tracked pose, merges slab by slab to stay within a 16 GB laptop, writes `out/step10/scan.ply`, scores coverage at 3 mm / 100 mm and RMS). Grid size tested on noisy planes at 4 tilts: 4.0 mm keeps 99.9–100% of the surface within 3 mm with ~25% fewer points than 3.4 mm.
- **Pre-scan assessment** added to the scan: object size, share the floor robot can image, share needing the crane, which robots and how many tracker carts to deploy. One cart is used automatically when only one robot has work.


### 23 · Verification tools (gig time + evening, 9:26–10:15 PM)
- **787 re-run (9 lidars, all fixes):** 91.2% imaged, undersides 86.1%, 6 h 31 min, 0 collisions with the object or hangar, 0 lost lock.
- **Robot-vs-robot check (V8)** built into every run (`sim/interference.py`). It found 10 real overlaps (floor robot vs its own cart) → **D24 / B27** keep-out rules for cart stations and floor routes.
- **Rule 7 boundary test (V6)** `tests/test_boundary.py`; **alignment check (V7)** `scripts/v7_alignment.py`; **test matrix** `scripts/run_matrix.py` with new knobs in the scan (`--seed`, `--noise-x`, `--track-x`, `--drop-lidar`, `--crane-speed`); **README** written.

### 24 · Final code, final build, live website (Sat 8 AM – 3 PM)
- **Matrix found and fixed:** 30 cm part (filtered as noise; sides unseen), noise ×2 flooding detection (34 h scan), 30 m object not refused, 787 turned 180° losing its tail fin (crane-lidar scan points), 787 moved + turned crashing (out of memory in detection), robot contacts at a wall, I-beam channels (camera too high). Bugs B28–B39.
- **David spotted in the viewer:** the crane "jumping around" (51 over-the-top detours, 1.25 h → fixed, −54 min) and **lidars floating 3–4 m off the galleries** (a step-6 geometry error → all moved onto the real rails, coverage re-checked). B36, B40.
- **Final 787:** 90.1% within 3 mm, RMS 0.95 mm, 0.000% strays, 5 h 27 min, 0 collisions, 0 robot contacts; floor-vs-crane alignment PASS.
- **Website live** on Hugging Face (Docker, CPU Upgrade): end-to-end upload → scan.ply → 3D playback tested. Two missing server libraries fixed on the way (S5).
- **Docs:** BOM + write-up in GMR's sample format, interview sheet, updated V&V, bug log (41).
---

# Next up
1. Run the verification tools (V&V Plan, section 4), then re-run the 787 + Step 10 with the D24 fix for the final scan.ply.
2. Steps 11–12: 3D viewer (real robot models, paths, camera views, collisions, growing point cloud) + website (upload STL → download PLY).
3. Step 13: BOM (MiR bases, trackers, each T-Mac, cabling), write-up, README, sensor config check, STL-boundary test.
4. Steps 14–15: test matrix with try_object.py, demo video, fresh-clone check, submit by 4 AM Sunday.
