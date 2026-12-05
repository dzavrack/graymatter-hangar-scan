# Architecture diagram on a fixed grid: three straight rows, right-angle connectors, colour per link type
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
from matplotlib.lines import Line2D

W, H = 16.4, 5.75
fig = plt.figure(figsize=(W, H)); ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, W); ax.set_ylim(0.05, H + 0.05); ax.axis("off")
BW, BH = 2.45, 0.95                      # box width / height
ROW = {"top": 4.35, "mid": 2.85, "bot": 1.35}
COL = {"c1": 1.55, "d": 4.55, "p": 7.35, "c3": 10.45, "m": 13.35, "o": 15.35}
INK = "#333333"; BLUE = "#1f5fbf"; ORANGE = "#c06a00"; GREEN = "#2e7d32"; GREY = "#888888"

def cluster(x0, x1, title, fill, edge):
    ax.add_patch(FancyBboxPatch((x0, 0.62), x1 - x0, 4.65, boxstyle="round,pad=0,rounding_size=0.18", fc=fill, ec=edge, lw=1.3, zorder=0))
    ax.text((x0 + x1) / 2, 5.05, title, ha="center", va="center", fontsize=12.5, fontweight="bold", color="#222222", zorder=1)

def box(c, r, text, fill, w=BW, h=BH, bold_first=False):
    x, y = COL[c], ROW[r]
    ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=0.12", fc=fill, ec="#555555", lw=1.1, zorder=3))
    ax.text(x, y, text, ha="center", va="center", fontsize=10.3, color="#111111", zorder=4, linespacing=1.35)

def path(pts, color, label=None, lpos=None, dashed=False):
    xs, ys = zip(*pts)
    ax.plot(xs[:-1] + (xs[-1],), ys, color=color, lw=1.8, ls=(0, (5, 3)) if dashed else "-", zorder=2, solid_capstyle="butt")
    (x0, y0), (x1, y1) = pts[-2], pts[-1]       # arrow head on the last segment
    ax.annotate("", xy=(x1, y1), xytext=(x0 + 0.85 * (x1 - x0), y0 + 0.85 * (y1 - y0)),
                arrowprops=dict(arrowstyle="-|>", color=color, lw=1.8, mutation_scale=15), zorder=5)
    if label:
        ax.text(*lpos, label, ha="center", va="center", fontsize=9.5, color=color, zorder=6,
                bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none", alpha=0.95))

# --- the four groups (background panels)
cluster(0.15, 2.95, "1 · INSTALLED IN THE HANGAR", "#f3f6fb", "#9db3d6")
cluster(3.15, 8.75, "2 · SOFTWARE: PLAN", "#f5f0fb", "#b6a3d6")
cluster(9.05, 11.85, "3 · MOBILE EQUIPMENT: SCAN", "#fbf6ef", "#d6b98a")
cluster(12.05, 16.25, "4 · SOFTWARE: OUTPUT", "#f5f0fb", "#b6a3d6")

# --- boxes: top row = crane, middle row = data path, bottom row = pose reference
box("c1", "top", "Overhead bridge crane\n(already installed)", "#eeeeee")
box("c1", "mid", "10 × Livox Mid-360 lidars\n9 on the walls + 1 on crane head\nfind object, map free space", "#dce8fb")
box("c1", "bot", "16 reflector nests\nfixed world reference", "#eeeeee")
box("d", "mid", "Detect + map\nobject box,\nfree / unknown space", "#ece3fb")
box("p", "mid", "Planner\ncamera views, robot + crane\nposes, routes, tracker stations", "#ece3fb")
box("c3", "top", "CRANE HEAD\nhook frame + inverted UR10e\n+ Zivid camera + T-Mac", "#fde7c8")
box("c3", "mid", "FLOOR ROBOT\nMiR base + UR10e arm\n+ Zivid camera + T-Mac", "#fde7c8")
box("c3", "bot", "2 TRACKER CARTS\nMiR250 + Leica AT960-XR\nmeasure each camera's pose", "#e6f2e6")
box("m", "mid", "Place + merge pictures\n(tracker poses, 4 mm grid)\ngaps go back to the planner", "#ece3fb")
box("o", "mid", "scan.ply", "#ffffff", w=1.35, h=0.6)

L = lambda c: COL[c] - BW / 2; R = lambda c: COL[c] + BW / 2
y = ROW
# sensing data path (middle row, straight)
path([(R("c1"), y["mid"]), (L("d"), y["mid"])], INK, "points", ((R("c1") + L("d")) / 2, y["mid"] + 0.2))
path([(R("d"), y["mid"]), (L("p"), y["mid"])], INK, "object + map", ((R("d") + L("p")) / 2, y["mid"] + 0.2))
# planner commands (blue): straight to the floor robot, right-angle up to the crane head and down to the carts
gx1, gx2 = 8.95, 8.95
path([(R("p"), y["mid"]), (L("c3"), y["mid"])], BLUE)
path([(R("p"), y["mid"] + 0.3), (gx1, y["mid"] + 0.3), (gx1, y["top"] - 0.18), (L("c3"), y["top"] - 0.18)], BLUE, "views", (gx1, 3.65))
path([(R("p"), y["mid"] - 0.3), (gx2, y["mid"] - 0.3), (gx2, y["bot"] + 0.18), (L("c3"), y["bot"] + 0.18)], BLUE, "stations", (gx2, 2.05))
# physical support (grey dashed, straight along the top and bottom rows)
path([(R("c1"), y["top"] + 0.18), (L("c3"), y["top"] + 0.18)], GREY, "carries", (5.9, y["top"] + 0.18), dashed=True)
path([(R("c1"), y["bot"] - 0.18), (L("c3"), y["bot"] - 0.18)], GREY, "locate", (5.9, y["bot"] - 0.18), dashed=True)
# pictures (orange) and poses (green) into the merge
mx = COL["m"]
path([(R("c3"), y["top"]), (mx, y["top"]), (mx, y["mid"] + BH / 2)], ORANGE, "pictures", (12.25, y["top"]))
path([(R("c3"), y["mid"]), (L("m"), y["mid"])], ORANGE)
path([(R("c3"), y["bot"]), (mx, y["bot"]), (mx, y["mid"] - BH / 2)], GREEN, "poses", (12.25, y["bot"]))
path([(R("m"), y["mid"]), (COL["o"] - 0.675, y["mid"])], INK)

# --- legend
items = [(INK, "-", "sensor data"), (BLUE, "-", "commands from the planner"), (ORANGE, "-", "camera pictures"),
         (GREEN, "-", "measured camera poses"), (GREY, (0, (5, 3)), "physical support / reference")]
handles = [Line2D([0], [0], color=c, lw=2.2, ls=s) for c, s, _ in items]
fig.legend(handles, [t for *_, t in items], loc="lower center", ncol=5, frameon=False, fontsize=10.5, bbox_to_anchor=(0.5, 0.0))
fig.savefig("/tmp/arch/arch_grid.png", dpi=180)
print("ok")
