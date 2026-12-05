---
title: "Bug & Fix Log: GrayMatter Hangar Scan Challenge"
subtitle: "Every defect found, how it was found, its root cause, the fix, and how the fix was verified · updated Fri Dec 4, 2026, 10:15 PM ET"
---

**Why this log exists:** a simulation can look right and be wrong. Each entry below was caught by a test, a graphic, or a question, not by luck. The pattern worth noting for the report: most bugs were found by **comparing against ground truth in test-only code** (allowed by the rules) or by **looking at a picture of the result**.

| | |
|---|---|
| **Entries** | 26 bugs + 4 setup issues |
| **Status** | 26 fixed and verified |

# Summary

| # | Step | Bug (symptom) | Root cause | Fix | Verified by |
|--|--|----------|----------|----------|--------|
| B1 | 6 | Small 30 cm part on the floor **never detected** (0/8) | "Foreground = > 15 cm from the hangar surface" also threw away anything lying ON the floor | Beam-range change detection: is each beam shorter than the empty hangar predicts? | Small part found 8/8, later 20/20 |
| B2 | 6 | **False objects** when a lidar moved (crane-sweep test) | Fixed 10 cm threshold; small pose errors make grazing beams look "short" | Per-beam threshold from range noise + pose error × incidence angle | No false clusters; sweep later rejected on other grounds (D13) |
| B3 | 6 | False clusters on **catwalk railings** (6 m mounts) | Beams grazing thin edges come back short from tiny pose error | Ignore points lying on known structure (not floor); prefer clusters seen by ≥ 2 lidars | All 6 test objects, no false clusters |
| B4 | 6 | Greedy 7-lidar layout: zones seen by **only one lidar**; 787 tail measured at **10 m instead of 17 m** | Requirements too weak (no redundancy, no "see tall tops" rule) | Added ≥ 2-view and tall-top rules (David spotted the single-coverage zones on the graphic) | Later layouts pass both |
| B5 | 6 | Lidar-coverage graphic **ran out of memory**; contour lines looked **wavy** | Raycasting every 0.25 m at once; raw grid edges | Chunked rays at 0.5 m; smoothed contour lines | Graphics render; contours explained |
| B6 | 6 | Solver demanded **17–18 lidars** | "Within 25 m" was a bad stand-in for "enough points on a small part" | Physics model of expected returns (rate × time / field of view × area / range²) | Solver result matched by the full detection simulation |
| B7 | 6 | Solver **very slow and couldn't be stopped** with Ctrl+C | Continuous "sum of returns" constraint made the problem hard; HiGHS ignores Ctrl+C | Binary "good view" constraint, 180 s time limit, progress display; force-stop instructions | Solved in seconds; 9-lidar minimum later **proven** in 11 s |
| B8 | 6 | Solver demanded **20–22 lidars** | Good-view threshold (12 returns) was too strict, not calibrated | Calibrated against simulation: 6 per view (2 views ≥ 12 > 10 needed) | Proven 12-lidar layout met it on 99.6% |
| B9 | 8 | Camera pointed the **wrong way** in the first arm model | Camera-axis matrix mapped tool axes incorrectly | Corrected mapping (camera forward = tool z); checked it is a proper rotation | IK error 0.000 mm / 0.0000°; captures land on the 787 |
| B10 | 8 | Robots reported **touching the floor** as a collision | Collision shapes for the base and tracker cart reached z = 0 | Base shapes 2 cm above the floor; cart shape starts at 0.42 m | Clearance checks positive |
| B11 | 8 | Tracker station map was **all "can't park"** | Parking check counted the floor as an obstacle | Floor-free parking check (sideways rays at 3 heights + headroom) | Map shows real blocked areas only (walls, stairs, gear, engines) |
| B12 | 9a | Crane head reached **almost no views** (71% unreachable) | Upper hangar stayed "unknown": near-horizontal lidar beams travel past 40 m and return **no echo**, which carved nothing | A beam with no echo proves its path empty for 35 m (40 m detection spec − 5 m margin) | Unknown space 41% → 20% |
| B13 | 9a | Same symptom, second cause: crane **cables** always in "unknown" space | Wall lidars at 12.6 m **cannot see above ~16–17 m**: a design gap, not a code bug | **Crane-head lidar** added; head only moves to spots it has proven free (D18) | Unknown 20% → 3%; crane reaches 51% → later 80% of views |
| B14 | 9a | Crane arm **IK failed** for most down-looking views | Frame hung straight above the camera; the inverted arm had to fold back on itself | Frame placed 0.6–0.9 m to the **side** of the camera (behind first) | 120/120 sampled failures solved on the first try; unreachable 34% → 6% |
| B15 | 9a | Crane rejected near the **tail and nose** (cables) | Map had **speckled unknown cubes** near the top: 1–2 s scans leave ~1 in 10 directions with no beam | Scans lengthened to 5 s (≈ 12 beams per direction) | Speckle gone; cable checks pass |
| B16 | 9a | Floor robot sent to **empty floor spots** | Stray lidar-noise points became "surface" | Remove surface pieces with < 4 neighbours within 1 m | Stray stops gone (92–99 noise pieces removed per run) |
| B17 | 9b | Crane took a **new position for nearly every view** (2,007 stops for 2,171 views); detours always lifted to the top | Views assigned in random order; each solved from scratch; detours used the maximum height | Views planned in neighbour order and each first tries the robot's **current** position; lowest clear detour height; tour ordered by crane travel time | Offline test: stops 2,007 → 1,065; crane travel 12.6 h → 4.6 h |
| B18 | 9b | Floor robot reported **2 cm "closest approach"** | True-collision check counted the floor under the wheels | Ignore the floor directly below the robot (other surfaces still checked) | Closest approach now reports real obstacles (16–30 cm) |
| B19 | 9b | **Thin unimaged strips** between captures (true coverage 82.7%) | "Imaged" if ≥ 5 points within 20 cm of a piece's centre: a half-imaged piece counted as done | Piece counts only if its centre **and** 4 points 10 cm around it have camera points | Coverage 82.7% → 88.6% |
| B20 | 9b | Fixing B19 made the scan **17 h** (from 7.7 h) | Round 1 still planned edge-to-edge; rounds 2–3 sent the crane back over the plane for slivers | Plan with the central 80% of each image (overlap); later rounds only for real holes (≥ 15 pieces per view) | 16 h 56 → 5 h 55 at the same coverage |
| B21 | 9b | **Lower fuselage curve** never planned | Hidden-surface guess only looked straight up (flat bottoms) | Guess any downward-facing surface where free space ends, with its real tilt (gradient of the free-space map) | Wrong guesses dropped after a camera looks; more lower surface imaged |
| B22 | 9b | Battery would **never trigger charging** (caught in code review, before running) | Battery drained once at the end of the run, not per stop | Drain per stop; charging trip inserted when below 20% | Logic reviewed; runs report charges (0 needed so far) |
| B23 | 9b | 9-lidar layout: object top measured at **15.5 m, true 17.0 m**; crane-lidar points above it **discarded** | Box filter used the wall lidars' (too low) top | Box open to the bridge (19.5 m); crane-head lidar raises the top | Log: "object top raised from 15.49 m to 17.09 m" |
| B24 | 9b | Config file **failed to load** | Unquoted colon inside a description in `sensors.yaml` | Quoted the text; added a load check after every config edit | Loads cleanly |
| B25 | 9b | **Outer wing undersides never planned** (wider crane search had no effect) | Thin wing: top skin 0.2–0.5 m above the underside; "already known surface within 45 cm" test ignored which way the surface faces | Known surface must also **face the same way**; same fix for discovering new surface in captures | **Imaged 87.7% → 91.3%; undersides 75.9% → 85.8%**; high undersides 41% → 25% of the gap |
| B26 | 9b | Car-sized box (1.5 m tall) used the **crane for its roof**; first fix made it **worse** (26 crane views, 3 → 17 min) | Views tried 2.2 m first: above a low roof the camera is out of floor-robot reach. Fix v1 forced 1.0 m close-ups, which the floor robot couldn't reach in the roof's middle, so the crane took many small views | v2: extra floor-height views **reserved for the floor robot** (dropped, not handed to the crane, if unreachable); floor-height views weighted 2× when choosing | Box: 96.5% of scannable surface in 4 min (crane only for the roof middle, out of arm reach). 787: 91.2%, **6 h 52 → 6 h 30** |
| B27 | 9b | **Floor robot stopped within arm reach of its own tracker cart** (10 times on the 787; overlaps up to 23 cm) | Cart stations were chosen for line of sight only, without knowing where the robots would stop or drive. The scan never checked machines against each other | New shared-clock check of all four machines (`sim/interference.py`, V8). Planner: carts may not park within 2.2 m of a robot stop / low crane stop / charger, or within 1.4 m of the other cart; floor robot drives around parked carts | Unit tests: station inside a keep-out is dropped; drive detours to 1.12 m from a parked cart. Full re-run pending |
| B28 | Matrix | **30 cm part: crash, nothing scanned** | The noise filter drops patches with fewer than 4 neighbours within 1 m; the whole part is only 4 patches, so all were "noise". Also a round only started if ≥ 30 patches needed imaging | If the filter would remove most of the surface, it is the object: keep it. Round 1 always runs; a scan with no captures ends with a clear message instead of a crash | Re-run pending |
| B29 | Matrix | **Lidar noise ×2: the whole hangar floor detected as the object** → no drivable floor, no tracker stations, 34 h of crane views | Change detection used a fixed noise value (3 cm); at 6 cm, 1 floor beam in 40 looked "short" and the clusters merged | Each lidar's noise is **measured from its own scan** (robust spread of measured vs expected range on the empty hangar) and the larger of that and the datasheet value is used | Re-run pending |
| B30 | Matrix | Views that **no tracker station could see were still captured** (and counted) in B29's run | The simulator only checked line of sight for views inside a tracker block; views outside every block kept the last station or none | A view with no tracker station is skipped (no pose = no usable picture) and counted in the log | Re-run pending |
| B31 | Matrix | **30 m object scanned anyway** (60%, 1.7 h): the crane bridge would have hit it | No check that the crane bridge can pass over the object; the simulator also doesn't model bridge-vs-object contact | Before any robot moves: object top above 18.9 m (bridge underside 19.4 m − 0.5 m) → **clean refusal with the reason**, no robot moves | Re-run pending |

# Setup issues (not code bugs)

| # | Issue | Fix |
|--|-----------|-----------|
| S1 | Challenge files wouldn't download with `curl` (HTTP 401: login required) | Downloaded in the browser, moved into `data/` |
| S2 | Open3D wouldn't load on the Mac (missing `libusb`) | Installed Homebrew, then `brew install libusb` |
| S3 | No package installs allowed in the cloud workspace | All simulation runs on David's Mac; graphics and documents built in the cloud |
| S4 | A run started seconds before a code change ran the old version | Stopped and restarted; checking start time vs edit time is now routine |

# Lessons that shaped the design

1. **Unknown = blocked exposes mapping bugs early.** B12, B13, B15 all showed up as "robot refuses to move," not as a silent collision. A permissive rule would have hidden them.
2. **Ground-truth grading in test-only code is essential.** B1, B19, B21, B25 were invisible in the planner's own bookkeeping and only showed up against the true surface.
3. **Pictures catch what numbers hide.** B4 (single-coverage zones) and B16 (stray stops) were spotted on graphics.
4. **Fixing coverage can break time (B19 → B20), and a fix can backfire (B26 v1).** Every change is now judged on both coverage and scan time, on both the 787 and a small object.
