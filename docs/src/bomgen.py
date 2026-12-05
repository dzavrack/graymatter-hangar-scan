"""Generate the BOM section (GMR sample format) with exact subtotals/ranges."""
# item, make, model, qty, unit, lo, hi, basis, source, justification, price note
G = []
def grp(name): G.append((name, []))
def item(*a): G[-1][1].append(a)
grp("SEARCH AND MAP")
item("Search lidar", "Livox", "Mid-360", 10, 749, 637, 861, "list", "livoxtech.com",
     "9 on the gallery rails or under the deck edge, 1 on the crane head. 360° × 59° view, ~2 cm noise. The lidars find the object, measure its size and map free space; their points never go into scan.ply. An optimiser proved 9 wall units is the minimum for two views of every floor spot.",
     "Manufacturer list price. Single source: range ±15%.")
item("Lidar power and sync", "Various", "Power + Ethernet breakout, 24 V supply", 10, 60, 40, 90, "estimate", "estimate, see note",
     "Power, Ethernet and time sync for each Mid-360.", "Estimate: breakout cable plus a DIN-rail supply per lidar.")
grp("FLOOR SYSTEM")
item("Mobile manipulator", "MiR", "MC250 (MiR250 + UR10e + top module)", 1, 80000, 70000, 100000, "estimate", "robotomated.com, vention.io",
     "Sold as one product with a published battery life (4.5 h). Low enough to work under wings and engines; the UR10e reaches 1.3 m and is the same arm as the crane head (one software stack, one model).",
     "No bundle price is public. Sum of parts: MiR250 $30,000 (robotomated.com), UR10e $48,623 (vention.io), top module ~$1,500. Comparable IMR250 bundle from $159,615 (howtorobot.com) sets the context for the high value.")
item("Structured-light 3D camera", "Zivid", "2+ MR130", 1, 15660, 13311, 18009, "distributor", "stemmer-imaging.com",
     "The scan sensor. Sub-millimetre noise at 0.8–2.7 m; one 150 ms shot covers 79 × 66 cm at 1.3 m. Without it, 3 mm coverage is not possible.",
     "€13,500 distributor list. Single source: range ±15%.")
item("6-DOF tracker probe", "Leica", "T-Mac TMC30", 1, 30000, 20000, 45000, "quote required", "estimate, see note",
     "Mounted beside the camera. The laser tracker measures its full 6-DOF pose (±15 µm + 6 µm/m, up to 30 m), so the camera pose is known to ~0.3 mm, not the robot's ~1–2 cm.",
     "Leica publishes no price. Placeholder from used-equipment listings of similar probes; widest uncertainty in this BOM.")
grp("CRANE SYSTEM")
item("Robot arm", "Universal Robots", "UR10e (mounted inverted)", 1, 48623, 31900, 52000, "list", "vention.io",
     "Hangs under the hook frame and aims the second camera at everything above ~2.5 m. The hangar crane gives it x-y-z travel over the whole floor, so no second mobile base is needed for height.",
     "New $48,623 (vention.io). Low: used, €27,500 (machineseeker).")
item("Structured-light 3D camera", "Zivid", "2+ MR130", 1, 15660, 13311, 18009, "distributor", "stemmer-imaging.com",
     "Same camera as the floor system: one calibration and one data path for both.", "As above.")
item("6-DOF tracker probe", "Leica", "T-Mac TMC30", 1, 30000, 20000, 45000, "quote required", "estimate, see note",
     "Measured by the second tracker.", "As above.")
item("Hook rotator", "Crane supplier", "Motorised, lockable rotating hook", 1, 8000, 5000, 15000, "quote required", "estimate, see note",
     "Stops the frame turning on its ropes; the tracker still measures any residual rotation.", "Estimate for a powered rotator in the 1 t class.")
item("Crane automation retrofit", "Crane service provider", "Drive interface, PLC, radio override", 1, 20000, 12000, 40000, "quote required", "estimate, see note",
     "The planner drives bridge, trolley and hoist. Speeds used: 0.75 / 0.30 / 0.25 m/s (US DoD crane spec UFGS 41 22 13.14).", "Estimate; depends on the existing drives.")
item("Head power", "Various", "Battery, inverter, cable reel", 1, 2500, 1500, 4000, "estimate", "estimate, see note",
     "Powers the arm controller, camera and lidar on the hook frame.", "Materials estimate.")
grp("POSE REFERENCE")
item("Laser tracker", "Leica", "Absolute Tracker AT960", 2, 43800, 35000, 110000, "secondhand", "machineseeker.com",
     "The 3 mm enabler: each tracker measures one camera's pose to ~0.3 mm. GMR's sample used odometry (~20 mm) and reached 0.13% within 3 mm.",
     "Used 2016 AT960-MR, €37,760 (machineseeker). High: new, quote-only.")
item("Tracker cart", "MiR", "MiR250 + tracker stand", 2, 31500, 27000, 38000, "list + estimate", "robotomated.com",
     "Carries each tracker to stations with line of sight to its camera, within the 30 m T-Mac range. 13 h battery.", "MiR250 $30,000 MSRP + stand ~$1,500.")
item("Reference reflectors", "Leica", "Red-Ring Reflector 7/8\" (pack of 5)", 4, 8900, 7565, 10235, "list", "Hexagon MI online shop",
     "16 fixed nests on the gallery columns, surveyed once. Each cart re-locates itself on them after every move (45 s).", "List price. Single source: ±15%.")
grp("COMPUTE AND NETWORKING")
item("Planning and merge workstation", "Various", "16-core, 64 GB RAM, 4 TB NVMe", 1, 4000, 3000, 6000, "estimate", "estimate, see note",
     "Runs detection, planning and the merge; the full 787 pipeline ran on a 16 GB laptop.", "Estimate from current workstation prices.")
item("Industrial 10 GbE switch", "Various", "", 1, 1200, 1020, 1380, "estimate", "zoro.com", "Lidars, trackers and compute.", "Same basis as GMR sample.")
item("Industrial Wi-Fi clients", "Moxa", "AWK series", 3, 663, 564, 762, "distributor", "zoro.com", "Crane head and two tracker carts (the MC250 has its own).", "Same basis as GMR sample.")
item("Hangar Wi-Fi access point", "Moxa", "", 1, 1000, 800, 1300, "estimate", "estimate, see note", "", "Same basis as GMR sample.")
grp("SAFETY AND CALIBRATION")
item("Safety laser scanner, crane head", "SICK", "microScan3", 1, 5579, 4742, 6416, "distributor", "digikey.com",
     "Protective field around the hanging arm; the MiR bases already carry their own safety scanners.", "Same basis as GMR sample.")
item("Wireless emergency stop", "FORT Robotics (or equivalent)", "", 1, 1500, 1200, 2000, "quote", "automate.org", "Stops all four machines.", "Same basis as GMR sample.")
item("Emergency stop buttons", "Schneider Electric (or equivalent)", "", 4, 150, 120, 200, "estimate", "estimate, see note", "", "")
item("Hand-eye calibration board", "Zivid", "", 2, 412, 412, 412, "list", "shop.zivid.com", "Calibrates each camera to its T-Mac (~0.2 mm).", "")
grp("INTEGRATION AND FABRICATION")
item("Crane-head frame", "Custom fabrication", "1.2 × 1.2 × 0.6 m steel frame", 1, 10000, 6000, 15000, "estimate", "estimate, see note",
     "Carries the inverted arm, camera, T-Mac, lidar and safety scanner under the hook.", "Materials plus outside fabrication.")
item("Lidar and nest mounts", "Custom fabrication", "9 rail clamps / deck brackets, 16 nest plates", 1, 3500, 2000, 6000, "estimate", "estimate, see note",
     "Lidars clamp to the existing gallery rails or hang under the deck edge (23–39 cm from the structure).", "Materials plus outside fabrication.")
item("Cabling and electrical", "Various", "", 1, 5000, 3000, 8000, "estimate", "estimate, see note", "Lidar runs along the galleries, chargers, UPS.", "")
item("Crane load test", "Crane service provider", "", 1, 4000, 2500, 6000, "estimate", "estimate, see note", "Required after adding the hook frame and rotator.", "Same basis as GMR sample.")

def m(v): return f"${v:,.0f}"
rows = ["| Item | Make and model | Qty | Unit price | Extended | Basis | Source | Notes |",
        "|----------|------------------|--:|------------|-------:|---------|------------|----------------------------------------|"]
T = Lo = Hi = 0; nlines = 0; nopub = 0; nopub_val = 0
for name, items in G:
    rows.append(f"| **{name}** | | | | | | | |")
    st = slo = shi = 0
    for (it, make, model, q, u, lo, hi, basis, src, just, price) in items:
        ext = q * u; st += ext; slo += q * lo; shi += q * hi; nlines += 1
        if basis in ("quote required", "estimate", "list + estimate", "quote"): nopub += 1; nopub_val += ext
        note = (f"**Justification:** {just} " if just else "") + (f"**Price:** {price}" if price else "")
        mm = f"**{make}**" + (f"<br>{model}" if model else "")
        rng = f"{m(u)}<br><small>{m(lo)} to {m(hi)}</small>" if lo != hi else m(u)
        rows.append(f"| {it} | {mm} | {q} | {rng} | {m(ext)} | {basis} | {src} | {note} |")
    rows.append(f"| *Subtotal, {name.lower()}* | | | | **{m(st)}** | | *Range {m(slo)} to {m(shi)}* | |")
    T += st; Lo += slo; Hi += shi
rows.append(f"| **Total** | | | | **{m(T)}** | | **Range {m(Lo)} to {m(Hi)}** | |")
open('/home/claude/scope/bom_table.md', 'w').write("\n".join(rows) + "\n")
print(T, Lo, Hi, nlines, nopub, round(nopub_val / T * 100))
