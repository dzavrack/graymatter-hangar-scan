"""Generate the BOM section (GMR sample format) with exact subtotals/ranges."""
# item, make, model, qty, unit, lo, hi, basis, source, justification, price note
G = []
def grp(name): G.append((name, []))
def item(*a): G[-1][1].append(a)
grp("SEARCH AND MAP")
item("Search lidar", "Livox", "Mid-360", 10, 749, 637, 861, "list", "livoxtech.com",
     "9 on the gallery rails or under the deck edge, 1 on the crane head. Datasheet (livoxtech.com/mid-360/specs): 360° × 59° view (-7° to 52°), 40 m range at 10% reflectivity, ≤ 2 cm range noise (1σ at 10 m), 200,000 points/s, IP67. The lidars find the object, measure its size and map free space; their points never go into scan.ply (2 cm sensors, 3 mm score). An optimizer proved 9 wall units is the minimum for two views of every floor spot.",
     "Manufacturer list price. Single source: range ±15%.")
item("Lidar power and sync", "Various", "Power + Ethernet breakout, 24 V supply", 10, 60, 40, 90, "estimate", "estimate, see note",
     "Power, Ethernet and time sync for each Mid-360. Datasheet: 9–27 V DC, 6.5 W (14 W peak when self-heating), 100BASE-TX Ethernet on an M12 connector, IEEE 1588 PTP time sync, so all 10 lidars share one clock through the switches.", "Estimate: breakout cable plus a share of a 24 V DIN-rail supply per lidar.")
grp("FLOOR SYSTEM")
item("Mobile manipulator", "MiR", "MC250 (MiR250 + UR10e + top module)", 1, 80000, 70000, 100000, "estimate", "robotomated.com, vention.io",
     "Sold as one product (MiR250 base + Universal Robots arm). Datasheet (Konica Minolta MC250 page): runs up to 4.5 h, charges 20–80% in 40 min, 2.0 m/s, 161–174 kg. The base is 300 mm high and 580 × 800 mm, so it works under wings and engines. The UR10e reaches 1.3 m and is the same arm as the crane head (one software stack, one model).",
     "No bundle price is public. Sum of parts: MiR250 $30,000 (robotomated.com), UR10e $48,623 (vention.io), top module ~$1,500. Comparable IMR250 bundle from $159,615 (howtorobot.com) sets the context for the high value.")
item("Structured-light 3D camera", "Zivid", "2+ MR130", 1, 15660, 13311, 18009, "distributor", "stemmer-imaging.com",
     "The scan sensor. Datasheet (zivid.com): recommended working distance 0.8–2.7 m (optimal 1.0–1.6 m), point precision 210 µm, 79 × 66 cm field of view and 0.32 mm resolution at 1.3 m, 5 MP, about 1 kg. Without it, 3 mm coverage is not possible.",
     "€13,500 distributor list. Single source: range ±15%.")
item("6-DOF tracker probe", "Leica", "T-Mac TMC30", 1, 30000, 20000, 45000, "quote required", "estimate, see note",
     "Mounted beside the camera. The laser tracker measures its full 6-DOF pose up to 30 m (hexagon.com/products/leica-t-mac) at up to 1,000 Hz, with positioning precision ±15 µm + 6 µm/m (Fraunhofer IGP data sheet), so the camera pose is known to ~0.3 mm, not the robot's ~1–2 cm.",
     "Leica publishes no price. Placeholder from used-equipment listings of similar probes; widest uncertainty in this BOM.")
grp("CRANE SYSTEM")
item("Robot arm", "Universal Robots", "UR10e (mounted inverted)", 1, 48623, 31900, 52000, "list", "vention.io",
     "Hangs under the hook frame and aims the second camera at everything above ~2.5 m. Datasheet (universal-robots.com): 12.5 kg payload, 1,300 mm reach, ±0.05 mm repeatability, 33.5 kg, and rated for mounting in any orientation, so hanging upside down is supported. The hangar crane gives it x-y-z travel over the whole floor, so no second mobile base is needed for height.",
     "New $48,623 (vention.io). Low: used, €27,500 (machineseeker).")
item("Structured-light 3D camera", "Zivid", "2+ MR130", 1, 15660, 13311, 18009, "distributor", "stemmer-imaging.com",
     "Same camera as the floor system: one calibration and one data path for both.", "As above.")
item("6-DOF tracker probe", "Leica", "T-Mac TMC30", 1, 30000, 20000, 45000, "quote required", "estimate, see note",
     "Measured by the second tracker.", "As above.")
item("Hook rotator", "Crane supplier", "Motorized, lockable rotating hook", 1, 8000, 5000, 15000, "quote required", "estimate, see note",
     "Stops the frame turning on its ropes; the tracker still measures any residual rotation.", "Estimate for a powered rotator in the 1 t class.")
item("Crane automation retrofit", "Crane service provider", "Drive interface, PLC, radio override", 1, 20000, 12000, 40000, "quote required", "estimate, see note",
     "The planner drives bridge, trolley and hoist. Speeds used: 0.75 / 0.30 / 0.25 m/s (US DoD crane spec UFGS 41 22 13.14).", "Estimate; depends on the existing drives.")
item("Head power", "Various", "Battery, inverter, cable reel", 1, 2500, 1500, 4000, "estimate", "estimate, see note",
     "Powers the arm controller, camera, onboard computer, lidar and safety scanner on the hook frame. Load from datasheets: UR10e ~350 W typical, computer ~150 W, Zivid 24 V supply up to 120 W, Mid-360 6.5 W, so about 0.6 kW, or ~3.3 kWh for a 5.5 h scan. One 5.12 kWh 48 V LiFePO4 module covers that with margin; the cable reel charges it between rounds.", "Materials estimate: one EG4 LifePower4 module ($1,199, the module GMR's sample uses), plus an inverter, cable reel and wiring.")
grp("POSE REFERENCE")
item("Laser tracker", "Leica", "Absolute Tracker AT960-XR", 2, 43800, 43800, 110000, "quote required", "machineseeker.com, hexagon.com",
     "The 3 mm enabler: each tracker measures one camera's pose to ~0.3 mm. Datasheet (hexagon.com): accuracy ±15 µm + 6 µm/m, so about 0.2 mm at 30 m. The XR model is needed because the simulation follows each T-Mac out to 30 m: the XR covers 6DoF up to 60 m in diameter (30 m from the tracker); the standard MR covers only 20 m in diameter. GMR's sample used odometry (~20 mm) and reached 0.13% within 3 mm.",
     "No public price for the XR. Placeholder: a used 2016 AT960-MR at €37,760 (machineseeker) sets the floor; the XR costs more. High: new, quote-only.")
item("Tracker cart", "MiR", "MiR250 + tracker stand", 2, 31500, 27000, 38000, "list + estimate", "robotomated.com",
     "Carries each tracker to stations with line of sight to its camera, within the 30 m T-Mac range. Datasheet (MiR250): 250 kg payload, 13 h running time at full load, so no charging during a 5.5 h scan, 2.0 m/s, two SICK nanoScan3 safety scanners.", "MiR250 $30,000 MSRP + stand ~$1,500.")
item("Reference reflectors", "Leica", "Red-Ring Reflector 7/8\" (pack of 5)", 4, 8900, 7565, 10235, "list", "Hexagon MI online shop",
     "16 fixed nests on the gallery columns, surveyed once. Each cart re-locates itself on them after every move (45 s). Datasheet (Hexagon shop): centering of optics ±0.003 mm, ±30° acceptance angle, magnetic stainless ball, compatible with the AT960.", "List price. Single source: ±15%.")
grp("COMPUTE AND NETWORKING")
item("Onboard camera computer", "Neousys", "Nuvo-9160GC: Core i5, 16 GB, 1 TB NVMe, RTX 2000E Ada 16 GB", 2, 4435, 4030, 5865, "list", "coastipc.com",
     "One on the floor robot, one on the crane head, wired to its Zivid. Zivid's SDK needs a GPU on the host computer and a 10 GbE link for full speed (support.zivid.com, System Requirements). Rugged, -25 to 60 °C, built for mobile robots. Stores each capture (~100 MB) and sends it over Wi-Fi.",
     "Coast IPC configured price: base $1,880 + 16 GB $965 + 1 TB $455 + RTX 2000E Ada $1,135 = $4,435. Low: 8 GB RAM ($4,030). High: 32 GB + 2 TB ($5,865). Same computer family as GMR's sample.")
item("Planning and merge workstation", "Dell", "Pro Max Tower T2: Core Ultra 7 265, 64 GB, RTX 2000 Ada", 1, 3649, 2344, 4387, "distributor", "monitors.com",
     "Runs detection, planning and the merge of ~217 million points into scan.ply (2.6 GB). The full 787 pipeline ran on a 16 GB laptop; 64 GB gives headroom.",
     "$3,648.94 for this configuration (monitors.com). Low: same tower with an AMD W6600, $2,343.93. High: Core Ultra 9 + RTX 5070, $4,386.95.")
item("Industrial managed Ethernet switch", "Avcomm", "8010GX4, 10-port gigabit, DIN-rail", 2, 1390, 480, 1923, "distributor", "zoro.com",
     "One on each long gallery, linked by fiber, so every lidar cable stays under Ethernet's 100 m limit. Ports for 9 lidars, the Wi-Fi access point and the workstation. The cameras use 10 GbE only to their onboard computers, so this switch needs no 10 GbE.",
     "Zoro $1,389.99 each. Low: TRENDnet TI-PG102, $479.99 (Zoro). High: Perle IDS-710, $1,922.99 (Zoro).")
item("Industrial Wi-Fi clients", "Moxa", "AWK-1137C-US", 3, 663, 663, 705, "distributor", "zoro.com",
     "Crane head and two tracker carts (the MC250 has its own Wi-Fi).", "Zoro $662.99 each (same part and price as GMR's sample). High: industrialnetworking.com, $704.83.")
item("Hangar Wi-Fi access point", "Moxa", "AWK-3131A-US", 1, 1411, 1066, 1442, "distributor", "digikey.com",
     "High on the hangar wall, with line of sight to the crane, the floor robot and both carts.", "DigiKey $1,411. Low: RS $1,065.95 (via findchips). High: wide-temperature -T model, $1,441.99 (Zoro).")
grp("SAFETY AND CALIBRATION")
item("Safety laser scanner, crane head", "SICK", "microScan3 Core I/O (MICS3-AAAZ40AZ1P01)", 1, 5579, 4742, 6416, "distributor", "digikey.com",
     "Protective field around the hanging arm; the MiR bases already carry their own safety scanners. Datasheet (sick.com, MICS3-AAAZ40AZ1P01): 4 m protective field, 40 m warning field, 275° scan, PL d / SIL 2, 70 ms response.", "Same basis as GMR sample.")
item("Wireless emergency stop", "FORT Robotics (or equivalent)", "", 1, 1500, 1200, 2000, "quote", "automate.org", "Stops all four machines. Datasheet (automate.org): one handset pairs with up to 11 machines, up to 1 km line of sight, all-day battery; FORT's wireless link is designed to ISO 13849 Cat 3, PL d.", "Same basis as GMR sample: no public price.")
item("Emergency stop buttons", "Schneider Electric (or equivalent)", "Harmony XB4 mushroom e-stop in enclosure", 4, 150, 120, 200, "estimate", "estimate, see note", "One on each tracker cart, the crane pendant and the operator station, wired into each machine's e-stop circuit (the MiR250 has an auxiliary e-stop input).", "Same part and basis as GMR's sample (engineer estimate for a button in an enclosure).")
item("Hand-eye calibration board", "Zivid", "Calibration board 7x8 30 mm (ZVDA-CB01)", 2, 412, 412, 412, "list", "shop.zivid.com", "Calibrates each camera to its T-Mac. Zivid specifies this board for its M-class cameras, which includes the MR130.", "Zivid webshop, €370 (same part and price as GMR's sample).")
grp("INTEGRATION AND FABRICATION")
item("Crane-head frame", "Custom fabrication", "1.2 × 1.2 × 0.6 m steel frame", 1, 10000, 6000, 15000, "estimate", "estimate, see note",
     "Carries the inverted arm, camera, T-Mac, lidar and safety scanner under the hook.", "Materials plus outside fabrication.")
item("Lidar and nest mounts", "Custom fabrication", "9 rail clamps / deck brackets, 16 nest plates", 1, 3500, 2000, 6000, "estimate", "estimate, see note",
     "Lidars clamp to the existing gallery rails or hang under the deck edge (23–39 cm from the structure).", "Materials plus outside fabrication.")
item("Cabling and electrical", "Various", "", 1, 5000, 3000, 8000, "estimate", "estimate, see note", "Lidar runs along the galleries, chargers, UPS.", "")
item("Crane load test", "Crane service provider", "", 1, 4000, 2500, 6000, "estimate", "estimate, see note", "Required after adding the hook frame and rotator: OSHA 29 CFR 1910.179(k) requires a rated load test for new and altered cranes, at up to 125% of rated load (OSHA interpretation letters).", "Same basis as GMR sample.")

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
