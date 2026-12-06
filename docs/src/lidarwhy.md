---
title: "Lidar Placement Rationale: the 9 Wall Lidars"
subtitle: "Why each search lidar is exactly where it is · GrayMatter Hangar Scan Challenge · Fri Dec 4, 2026"
---

# 1 · How the positions were chosen

The positions were **not hand-picked**. They are the output of an exact optimisation (integer linear programming, `scripts/step6_ilp.py --no-tall`, HiGHS solver):

- **Candidates:** a possible mount every 2.5 m along all four walls, at the heights where a lidar can physically be fixed: the 6 m catwalk (on the railing 6.6 m, or hung under the deck lip 5.6 m) and the 12 m catwalk (railing 12.6 m, under the deck 11.6 m). 470 candidates.
- **Goal:** the fewest lidars.
- **Rules every floor spot must meet** (≈ 8,000 test points):
    1. seen by **at least 2 lidars** (one lidar can be blocked by the object itself);
    2. **at least 2 "good views"**: each of two lidars alone puts ≥ 6 expected points on a 30 × 20 × 10 cm part in a 5 s scan (so the smallest test part always gets ≥ 12 points; we need ≥ 10). The model was calibrated against the full simulation;
    3. the 3 m level and the area around a parked 787 also seen by ≥ 2.
- **Result:** **9 lidars, optimality proven**. No arrangement of 8 meets the rules. The 8 m and 15 m level rules used for the earlier 12- and 11-lidar layouts were dropped because the **crane-head lidar** now measures tall-object tops and maps the upper hangar (Decision D18/D22).

**Detection test of this layout (5 s scan):** the 30 cm part was found at all 17 test spots (minimum 14 points); every test object was found; the wall lidars measure the 787's top at 15.5 m and the crane-head lidar raises it to the true 17.1 m. **Full scan with this layout:** 87.9% of the 787 imaged, 6 h 36 min, 0 collisions.

# 2 · Three pieces of geometry that decide everything

| Effect | What it means | Numbers |
|---|---|---|
| **Blind cone under each lidar** | A Mid-360 mounted upside down sees from 7° above horizontal to 52° below. Straight down is blind. | Blind circle on the floor: **4.4 m** radius at 5.6 m, **5.2 m** at 6.6 m, **9.1 m** at 11.6 m, **9.8 m** at 12.6 m |
| **Catwalk decks** | The 6 m and 12 m decks stick out 4.5–6 m from the walls and block the view of the floor beneath them from far away. | Low mounts (5.6–6.6 m) see along and under the deck edges; high mounts don't |
| **Good-view range** | Points on a small part fall off with distance squared. | A lidar's good views reach about **33–35 m**. The hangar is 80 × 72 m, so no lidar covers the far side for small parts |

**Consequence:** the floor right under one lidar must be covered by **two others**, and every region needs two lidars within ~34 m with a clear line of sight. That is why the lidars sit in **interlocking pairs and triples**: each one fills the blind circles of its neighbours (visible as the red discs in the figure).

**Height choice:** low mounts (6 of 9) give small blind circles and see the floor along the walls and under the decks. High mounts (3 of 9) look down more steeply, so they see over and between objects and add the most points on part tops in the middle of the hangar.

# 3 · Each lidar

The figure shows, for each lidar, what it sees (blue) and the floor where it is the **only second view** (red): remove that lidar and those spots fall below 2 views or 2 good views. Green dots are its **partners**, the lidars that supply the other view there.

![](lpr9.png)

| # | Wall · position | Height / mount | Sees | Only 2nd view for | Where | Partners |
|---|---|---|---|---|---|---|
| L1 | North · x −12.5 | 6.6 m · 6 m railing | 44% | **14.1%** | northwest quarter + under L4 and L5 | L4, L5 |
| L2 | South · x −7.5 | 6.6 m · 6 m railing | 47% | 8.1% | south-centre + under L8 | L9, L8 |
| L3 | East · y −15 | 6.6 m · 6 m railing | 39% | 6.6% | southeast corner + under L7 | L6, L7 |
| L4 | West · y +12.5 | 6.6 m · 6 m railing | 41% | 9.9% | northwest corner + under L1 | L1, L5 |
| L5 | North · x +15 | 5.6 m · under 6 m deck | 42% | 6.4% | north-centre strip + under L1 | L1, L4 |
| L6 | East · y +10 | 5.6 m · under 6 m deck | 42% | 5.0% | east wall strip + under L7 + stair corner | L3, L7 |
| L7 | East · y 0 | 12.6 m · 12 m railing | 41% | 4.7% | southeast far field + under L3 | L6, L3 |
| L8 | South · x −22.5 | 11.6 m · under 12 m deck | 33% | 4.9% | south-centre + under L2 | L2, L9 |
| L9 | West · y −17.5 | 11.6 m · under 12 m deck | 33% | 6.7% | southwest quarter + under L8 and L2 | L2, L1 |

**L1 (north wall, x −12.5, 6.6 m).** The most important lidar: the only second view for 14% of the floor. It covers the **northwest quarter**, which is more than 34 m from every lidar on the south and east walls, so only L1, L4 and L5 can serve it. It also fills the blind circles under L4 and L5. Low on the railing so its own blind circle is small and it sees along the north deck.

**L2 (south wall, x −7.5, 6.6 m).** Covers the **south-centre** of the floor, including the strip under the south deck, and fills the 9 m blind circle under its high neighbour L8. Low mount for the same reason as L1: small blind circle, sees along the deck.

**L3 (east wall, y −15, 6.6 m).** Covers the **southeast corner** close in, where the east and south decks meet, and fills the 10 m blind circle under L7. Nothing on the south wall is east of x = −7.5, so the southeast corner can only be reached from the east wall.

**L4 (west wall, y +12.5, 6.6 m).** Covers the **northwest corner** and the west end, and fills the blind circle under L1. Together L1–L4–L5 form the triple that holds the north-west half of the hangar.

**L5 (north wall, x +15, 5.6 m, under the deck).** Covers the **north-centre strip** along the north wall toward the stair tower and fills the blind circle under L1. Hung under the deck lip (the lowest mount, 4.4 m blind circle) so it can see along under the 6 m deck, which a railing mount above the deck cannot.

**L6 (east wall, y +10, 5.6 m, under the deck). Why so close to L7?** L6 and L7 are 10 m apart but do opposite jobs. L6 is the **lowest** mount; it sees the floor **right along the east wall** and around the **stair tower**, including the 10 m blind circle directly under L7. L7 cannot see any of that.

**L7 (east wall, y 0, 12.6 m, railing).** The **only lidar this high**. From 12.6 m it looks steeply down over objects into the **east half** and supplies the second view for the **southeast far field**; it also fills the blind circle under L3. A low lidar here would be shadowed by a large object (e.g. a wing or engine) sitting between it and the floor.

**L3 vs L6 (25 m apart on the east wall).** Both are low; L3 serves the **south** half of the east end, L6 the **north** half. The stair tower in the northeast corner and the lack of any south-wall lidar east of x = −7.5 is why the east wall needs three lidars while the west wall has two.

**L8 (south wall, x −22.5, 11.6 m, under the 12 m deck).** High mount covering the **south-centre and southwest** from above, and filling the blind circle under L2. Paired with L2 the way L7 is paired with L3/L6: one low, one high on the same stretch of wall.

**L9 (west wall, y −17.5, 11.6 m, under the 12 m deck).** Covers the **southwest quarter** and fills the blind circles under L8 and L2. High because the west end is long and open; from 11.6 m it reaches farther across the southwest with good views.

# 4 · Alternatives tested

David asked whether two lidars could sit elsewhere. Both moves were simulated with the same visibility raycast (catwalk decks, stair tower and blind cones included) and the same rules:

| Layout | Floor seen by ≥ 2 | Floor with ≥ 2 good views | Floor failing a rule | Where it fails |
|---|---|---|---|---|
| **Chosen 9** | **99.6%** | **99.5%** | **0.5%** | (unreachable corner by the stair tower) |
| L3 moved to the **west wall** between L4 and L9 | 97.4% | 92.7% | **7.1%** | **southeast corner + east-wall strip**: nothing else is within good-view range (the west wall is ~70 m away) |
| L6 moved up **under the 12 m deck, stacked with L7** | 98.7% | 96.3% | **3.6%** | **east-wall strip**: L6 and L7 now share the same 9–10 m blind circle, so the floor at their feet has no second view; the 6 m deck also blocks a 12 m mount's view of the floor beneath it |

**Why height matters even though every mount is "above the catwalk":** the 6 m deck sits *between* a 12 m mount and the floor near the wall, and a higher mount has a bigger blind circle. L6 is low precisely to see the floor that L7 (high) cannot.

# 5 · Questions a reviewer may ask

**Why isn't it symmetric?** The solver only minimises the count. The hangar itself isn't symmetric (stair tower in the northeast corner). A symmetric layout needs at least **12** (proven in Step 6).

**Why not 8?** The solver **proves** no 8-lidar arrangement meets the rules: with any 8, some floor spots have only one view or one good view.

**What if one lidar fails?** Every floor spot is still seen by at least one lidar (the rules demand two), so detection continues; the second view is the redundancy. The planner also treats unseen space as blocked, so a failed lidar makes the robots more cautious, not less safe.

**Why did the count go 12 → 11 → 9?** 12: symmetric minimum with the tall-object rules. 11: solver minimum, needed once GMR ruled that each MiR250 base and each extra tracker/T-Mac counts (12 put us at 21 of 20). 9: the crane-head lidar took over the tall-object rules, so the wall lidars only need to cover the floor and lower levels. **Sensor total: 18 of 20**, or 19 of 20 with the crane-head safety scanner counted conservatively (as in the BOM).
