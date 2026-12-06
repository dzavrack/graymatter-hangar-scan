# GrayMatter Hangar Scan: autonomous multi-robot 3D scanning (simulation)

David Zavracky's submission for the GrayMatter Robotics FDE take-home ("Hangar Scan Challenge").
Given any object STL placed in the hangar, the system finds the object with fixed lidars, plans and
drives two scanning robots (a floor robot and a crane head) with laser-tracker carts, re-plans for gaps,
and produces one registered point cloud, `scan.ply`, in metres in the hangar frame.

## Install (macOS / Linux, Python 3.10+)
```
pip3 install -r requirements.txt
```

## Run
| What | Command | Time (M1 laptop) |
|---|---|---|
| Full scan of the 787 (perception, planning, robots, re-planning) | `python3 scripts/step9b_test.py` | ~12 min |
| Look at the result (thinned copy of scan.ply in a 3D window) | `python3 scripts/preview_scan.py` | 1 min |
| Build the deliverable `out/step10/scan.ply` and score it | `python3 scripts/step10_merge.py` | 30-45 min |
| 3D playback of the scan (robots, paths, fields of view, tracker lines) | `python3 viewer/export.py && python3 -m http.server 8000 -d viewer`, then open http://localhost:8000 | 1 min |
| Your own STL, placed where you like | `python3 scripts/try_object.py --stl my.stl --x 5 --y -3 --yaw 30 --full` | 1-15 min |
| Website (upload an STL, download scan.ply) | `python3 -m uvicorn server.app:app --port 8001`, then open http://localhost:8001 | per job |

## Verification
| Check | Command |
|---|---|
| Rule 7 boundary (planner never reads the object STL) | `python3 tests/test_boundary.py` |
| Cross-platform alignment (floor vs crane points) | `python3 scripts/v7_alignment.py` |
| Test matrix: objects, invariance, seeds, sensitivity | `python3 scripts/run_matrix.py --tier quick` (then `--tier full`) |

Robot-vs-robot collisions are checked inside every scan run (shared clock, all four machines).

**See every check visually:** `python3 -m http.server 8000 -d viewer`, then open http://localhost:8000/vv.html. It lists each test with its result and a button that opens its 3D playback. The pages are already in `viewer/cases/`; `python3 scripts/vv_gallery.py` rebuilds them after a new test run.

## Layout: simulator vs autonomy (Rule 12)
| Folder | Side | May read the object STL? |
|---|---|---|
| `sim/` | Simulator: hangar + object scene, sensor models, robots, execution, collisions | yes (to make sensor data and detect collisions) |
| `autonomy/` | Perception maps, view planning, reach, routes, tracker stations, merge | **no**: it gets only sensor data and estimated poses |
| `shared/` | Fixed hangar facts (crane rails, bridge) | no |
| `eval/` | Scoring against the true object (development only) | yes |
| `scripts/` | Entry points that wire sim and autonomy together | through `sim/` only |
| `viewer/`, `server/` | 3D playback, website | display only |
| `config/` | Sensor specs with datasheet links (`sensors.yaml`), lidar layout | - |
| `docs/` | Build Log, Decision Record, System Guide, Bug and Fix Log, Lidar Placement Rationale, V&V Plan, BOM | - |

**Live website:** https://dzavrack-hangar-scan.hf.space · **Final 787 result:** 90.1% of the surface within 3 mm, RMS 0.95 mm, 5 h 27 min simulated scan, 0 collisions. Full write-up and BOM: `docs/BOM and System Write-up.pdf`.

## Hardware (19 of the 20 allowed perception sensors)
9 wall Livox Mid-360 lidars + 1 on the crane head; 2 Zivid 2+ MR130 cameras (floor robot: MiR MC250 base +
UR10e arm; crane head: inverted UR10e); 2 Leica AT960-XR laser trackers on MiR250 carts with a T-Mac on each
camera; 16 reflector nests; a safety scanner on the crane head. Counting per GMR's ruling: each MiR250 = 1, tracker + first
T-Mac = 1, each extra T-Mac = 1, and the safety scanner counted conservatively. Full list and prices: `docs/BOM and System Write-up.pdf`.
