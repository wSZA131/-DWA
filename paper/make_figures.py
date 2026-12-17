#!/usr/bin/env python3
"""Generate the figures used by main.tex from the real project data.

  fig_arch.pdf         system overview: closed-loop pipeline with illustrations
  fig_scenarios.pdf    the three Gazebo scenarios (top view)
  fig_trajectories.pdf measured trajectories, baseline vs. proposed
  fig_adapt.pdf        F_t, R~t, T_t, w_obs and speed over time (scenario C)
  fig_bars.pdf         ablation summary (time / clearance / success rate)

Run from /home/mn/paper:  python3 make_figures.py

All figures are laid out on a 84 mm wide canvas, i.e. one column of the
journal template, so the fonts in the PDF are the fonts that get printed.
"""

from __future__ import annotations

import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.patheffects as pe
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D
from matplotlib.patches import Arc, Circle, FancyBboxPatch, Patch, Rectangle

ROOT = Path(__file__).resolve().parent
PROJ = ROOT / "adaptive_dwa_nav"
OUT = ROOT / "figures"
OUT.mkdir(exist_ok=True)

# Measured data used by every figure. The directory holds the runs made with
# the final controller build (bearing gate + percentile threat distance), see
# tools/run_gazebo_suite.sh.
DATA = PROJ / "results/gazebo_core_fix"
# External-baseline campaign (DWB / MPPI / RPP / proposed), same recorder.
DATA_EXT = PROJ / "results/external"
# Five-method table assembled by tools/merge_final_table.py
DATA_FINAL = PROJ / "results/final"

MM = 1 / 25.4                      # millimetre -> inch
COLW = 84.0                         # single column width of the template

# --------------------------------------------------------------------------- #
# global style: sans-serif labels, Times-free maths, no chart junk
plt.rcParams.update({
    # a *list* enables per-glyph fallback (matplotlib >= 3.6): Latin from
    # DejaVu, CJK from the Droid fallback face
    "font.family": ["DejaVu Sans", "Droid Sans Fallback"],
    "mathtext.fontset": "dejavusans",
    "axes.unicode_minus": False,
    "font.size": 6,
    "axes.labelsize": 6, "xtick.labelsize": 5.2, "ytick.labelsize": 5.2,
    "legend.fontsize": 5.2,
    "axes.linewidth": 0.5, "xtick.major.width": 0.5, "ytick.major.width": 0.5,
    "xtick.major.size": 1.8, "ytick.major.size": 1.8,
    "xtick.major.pad": 1.2, "ytick.major.pad": 1.2,
    "legend.frameon": False, "legend.handlelength": 1.6,
    "lines.solid_joinstyle": "round", "lines.solid_capstyle": "round",
    "savefig.dpi": 300,
})

INK = "#1a1a1a"
C_WALL, C_WALL_EDGE, C_GRID = "#d4d4d4", "#8c8c8c", "#ececec"
C_START, C_GOAL, C_OBS = "#1f77b4", "#c0392b", "#f39c12"
C_BASE, C_PROP = "#8c8c8c", "#c0392b"
C_T, C_W, C_F, C_R, C_V = "#1f6fb5", "#2e8b57", "#17a2b8", "#e67e22", "#4a4a4a"
C_FREE_BEAM, C_BLOCK_BEAM = "#5dade2", "#e67e22"
C_CAND = "#85c1e9"

VAR = {"baseline": ("Baseline DWA", C_BASE),
       "adaptive_horizon": ("Adaptive-Horizon", "#1f6fb5"),
       "adaptive_weight": ("Adaptive-Weight", "#2e8b57"),
       "proposed": ("Proposed", C_PROP),
       "dwb": ("DWB", "#8c8c8c"),
       "mppi": ("MPPI", "#1f6fb5"),
       "rpp": ("RPP", "#2e8b57"),
       "ra_dwa": ("RA-DWA", "#7d3c98"),
       "dwa": ("DWA", "#8c8c8c")}
# (colour, linestyle) of the external comparison figure
CMP = {"dwa": ("#8c8c8c", (0, (1.0, 1.3))),
       "dwb": ("#1f6fb5", (0, (4, 1.6))),
       "mppi": ("#17a2b8", (0, (2.4, 1.2, 0.8, 1.2))),
       "ra_dwa": ("#7d3c98", (0, (3.0, 1.2))),
       "rpp": ("#2e8b57", (0, (1.0, 1.2))),
       "proposed": ("#c0392b", "-")}
SCEN_NAME = {"open_hall": "场景 A：开阔区域",
             "narrow_corridor": "场景 B：狭窄通道",
             "intersection": "场景 C：动态横穿",
             "dense_obstacles": "场景 D：密集障碍"}


# --------------------------------------------------------------------------- #
# data
def load_scenario(name: str) -> dict:
    return json.loads((PROJ / "scenarios" / f"{name}.json").read_text())


def load_csv(path: Path) -> dict[str, np.ndarray] | None:
    """Column-wise load; returns None for an empty / half-written file."""
    try:
        with path.open(encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        if len(rows) < 2:
            return None
        return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}
    except (ValueError, KeyError, OSError):
        return None


def episode_csv(variant: str, scenario: str) -> Path | None:
    """First repetition of the given (controller, scenario) episode."""
    pattern = "r1_p0" if scenario == "intersection" else "r1"
    candidates = []
    for base in (DATA_EXT, DATA, DATA_FINAL, PROJ / "results/external_v3"):
        candidates += [base / f"{variant}_{pattern}_{scenario}.csv",
                       base / f"{variant}_{scenario}.csv"]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return None


# --------------------------------------------------------------------------- #
# layout helpers: everything is positioned in millimetres
def canvas(width_mm: float, height_mm: float) -> plt.Figure:
    return plt.figure(figsize=(width_mm * MM, height_mm * MM))


def add_axes_mm(fig, W, H, x, y, w, h, **kw):
    return fig.add_axes([x / W, y / H, w / W, h / H], **kw)


def save(fig: plt.Figure, name: str) -> None:
    fig.savefig(OUT / f"{name}.pdf")
    fig.savefig(OUT / f"{name}.png", dpi=300)
    plt.close(fig)


def halo(ax, x, y, s, size=4.8, color=INK, ha="left", va="center", **kw):
    """Text with a thin white outline so it stays readable over grid / beams."""
    t = ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, zorder=9, **kw)
    t.set_path_effects([pe.withStroke(linewidth=1.2, foreground="white")])
    return t


def mixed_text(ax, x, y, segments, fontsize=5.0, ha="center", va="center", color=INK,
               transform=None, zorder=4, halo_=False, **kw):
    """One line made of alternating plain (CJK-capable) and $mathtext$ pieces.

    matplotlib 3.6 renders every string that contains maths through mathtext,
    whose default font has no CJK fallback, so CJK and maths must live in
    neighbouring text objects. Returns the rendered width in data units.
    """
    transform = transform or ax.transData
    renderer = ax.figure.canvas.get_renderer()
    inv = transform.inverted()
    widths, texts = [], []
    for seg in segments:
        t = ax.text(0, 0, seg, fontsize=fontsize, color=color, ha="left", va=va,
                    zorder=zorder, transform=transform, **kw)
        if halo_:
            t.set_path_effects([pe.withStroke(linewidth=1.2, foreground="white")])
        bb = t.get_window_extent(renderer=renderer)
        (x0, _), (x1, _) = inv.transform([[bb.x0, bb.y0], [bb.x1, bb.y1]])
        widths.append(x1 - x0)
        texts.append(t)
    total = sum(widths)
    x_start = x - total / 2 if ha == "center" else (x - total if ha == "right" else x)
    for t, w in zip(texts, widths):
        t.set_x(x_start)
        t.set_y(y)
        x_start += w
    return total


def polyline_arrow(ax, pts, color=INK, lw=0.8, ms=2.6, zorder=1):
    """Orthogonal connector with a filled triangular head at its last point."""
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=color, linewidth=lw, zorder=zorder,
            solid_capstyle="butt", solid_joinstyle="miter")
    (x0, y0), (x1, y1) = pts[-2], pts[-1]
    if abs(x1 - x0) >= abs(y1 - y0):
        marker = ">" if x1 > x0 else "<"
    else:
        marker = "^" if y1 > y0 else "v"
    ax.plot([x1], [y1], marker=marker, markersize=ms, color=color, mec=color,
            mew=0, zorder=zorder + 0.1, clip_on=False)


def rounded_box(ax, x, y, w, h, fc="white", ec=INK, lw=0.9, r=1.4, zorder=3, ls="-"):
    ax.add_patch(FancyBboxPatch((x, y), w, h,
                                boxstyle=f"round,pad=0,rounding_size={r}",
                                facecolor=fc, edgecolor=ec, linewidth=lw,
                                linestyle=ls, zorder=zorder))


# --------------------------------------------------------------------------- #
# map drawing (shared by the scenario and the trajectory figure)
def map_axes(fig, W, H, x, y_top, w, xlim, ylim, tick=2.0):
    """Axes whose data box is exactly (xlim x ylim) scaled to `w` mm wide."""
    h = w * (ylim[1] - ylim[0]) / (xlim[1] - xlim[0])
    ax = add_axes_mm(fig, W, H, x, y_top - h, w, h)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)
    ax.set_aspect("equal", adjustable="box")
    ax.set_facecolor("white")
    for spine in ax.spines.values():
        spine.set_visible(True)
        spine.set_color("#9a9a9a")
        spine.set_linewidth(0.5)
    ax.set_xticks(np.arange(np.ceil(xlim[0] / tick) * tick, xlim[1] + 1e-9, tick))
    ax.set_yticks(np.arange(np.ceil(ylim[0] / tick) * tick, ylim[1] + 1e-9, tick))
    ax.grid(True, color=C_GRID, linewidth=0.4, zorder=0)
    ax.set_axisbelow(True)
    ax.tick_params(labelsize=4.6, length=1.4, width=0.4, pad=0.9, colors="#4a4a4a")
    return ax, h


def draw_walls(ax, sc):
    for x, y, w, h in sc["walls"]:
        ax.add_patch(Rectangle((x, y), w, h, facecolor=C_WALL, edgecolor=C_WALL_EDGE,
                               linewidth=0.3, zorder=2))


def draw_start_goal(ax, sc, labels=True, where=None):
    sx, sy = sc["start"][:2]
    gx, gy = sc["goal"]
    ax.plot(sx, sy, marker="o", ms=2.9, color=C_START, mec="white", mew=0.4, zorder=6)
    ax.plot(gx, gy, marker="*", ms=7, color=C_GOAL, mec="white", mew=0.4, zorder=6)
    if labels:
        (sdx, sdy, sha), (gdx, gdy, gha) = where
        xlim, ylim = ax.get_xlim(), ax.get_ylim()

        def visible(px, py):
            # The corridor panel is wrapped into two strips: the marker that
            # belongs to the other strip must not print its label here, where it
            # would float at an arbitrary position outside the axes.
            return xlim[0] <= px <= xlim[1] and ylim[0] <= py <= ylim[1]

        if visible(sx, sy):
            halo(ax, sx + sdx, sy + sdy, "起点", ha=sha, size=4.6)
        if visible(gx, gy):
            halo(ax, gx + gdx, gy + gdy, "目标", ha=gha, size=4.6)


# label placement (dx, dy, ha) for start and goal, per scenario
LABEL_POS = {
    "open_hall": ((0.5, -0.25, "left"), (-0.45, 0.45, "right")),
    "narrow_corridor": ((0.55, 0.28, "left"), (-0.55, 0.28, "right")),
    "intersection": ((0.55, 0.28, "left"), (-0.55, 0.28, "right")),
    "dense_obstacles": ((0.45, -0.32, "left"), (-0.45, 0.42, "right")),
}


def draw_obstacle(ax, sc):
    ob = sc.get("obstacle")
    if not ob:
        return
    ax.plot([ob["x"], ob["x"]], [ob["y_min"], ob["y_max"]], linestyle=(0, (3, 2)),
            color=C_OBS, linewidth=0.8, zorder=4)
    for y0, y1 in ((ob["y_min"], ob["y_min"] + 0.8), (ob["y_max"], ob["y_max"] - 0.8)):
        ax.annotate("", xy=(ob["x"], y1), xytext=(ob["x"], y0), zorder=4,
                    arrowprops=dict(arrowstyle="-|>", color=C_OBS, lw=0.7,
                                    mutation_scale=5, shrinkA=0, shrinkB=0))
    ax.add_patch(Circle((ob["x"], ob["y"]), ob["radius"], facecolor=C_OBS,
                        edgecolor="#b9770e", linewidth=0.4, zorder=5))


def legend_cell(fig, W, H, rect, entries, notes=(), size=5.0):
    x, y, w, h = rect
    ax = add_axes_mm(fig, W, H, x, y, w, h)
    ax.axis("off")
    ax.set_xlim(0, w)
    ax.set_ylim(0, h)
    handles, labels = zip(*entries)
    ax.legend(handles, labels, loc="upper left", bbox_to_anchor=(0.0, 1.02),
              fontsize=size, frameon=False, handlelength=1.5, handletextpad=0.5,
              labelspacing=0.38, borderaxespad=0.0)
    yy = h - len(entries) * 2.75 - 2.2
    for note in notes:
        ax.text(0.0, yy, note, fontsize=4.5, color="#4a4a4a", va="top", ha="left")
        yy -= 2.0


def break_marks(ax, side):
    """Axis-break slash at the cut edge of a wrapped strip."""
    if side == "right":
        xs = (0.985, 1.015)
    else:
        xs = (-0.015, 0.015)
    for lw, color in ((2.4, "white"), (0.5, "#6f6f6f")):
        ax.plot(xs, (-0.06, 1.06), transform=ax.transAxes, color=color, lw=lw,
                clip_on=False, zorder=20)
    ax.text(1.03 if side == "right" else -0.03, 0.5,
            "\u25B6", transform=ax.transAxes, fontsize=3.5, color="#6f6f6f",
            ha="left" if side == "right" else "right", va="center", clip_on=False)


def four_scenario_layout(draw_panel, legend_entries, legend_notes):
    """
    Compact 2x2 layout over the four scenarios, A -> B -> C -> D:

        [A open hall]  [B corridor, wrapped in two strips]
        [C junction  ]  [D dense field]
        [legend / notes in one row at the bottom]
    """
    W = COLW
    XL, XR, PW = 6.0, 46.5, 36.0
    XA_LIM, YA_LIM = (-0.2, 12.2), (-0.2, 10.2)
    B_Y = (3.6, 6.4)
    B_CUT = 6.0

    h_A = PW * (YA_LIM[1] - YA_LIM[0]) / (XA_LIM[1] - XA_LIM[0])          # 30.4
    h_B = PW * (B_Y[1] - B_Y[0]) / (B_CUT + 0.3 - 0.0)                    # ~16
    row1 = max(h_A + 4.6, h_B + 4.0 + h_B + 4.6)
    legend_h = 4.2 * len(legend_entries) / 2.0 + 4.4 * len(legend_notes) + 3.0
    H = 1.0 + row1 + 1.0 + h_A + 6.6 + 2.0 + legend_h
    fig = canvas(W, H)

    top = H - 1.0
    cap_y = top - row1 - 0.2

    # (a) open hall
    sc = load_scenario("open_hall")
    ax, _ = map_axes(fig, W, H, XL, top, PW, XA_LIM, YA_LIM)
    draw_panel(ax, sc, "open_hall")

    # (b) corridor, wrapped
    sc = load_scenario("narrow_corridor")
    ax1, hb1 = map_axes(fig, W, H, XR, top, PW, (0.0, B_CUT + 0.3), B_Y)
    draw_panel(ax1, sc, "narrow_corridor")
    break_marks(ax1, "right")
    ax2, _ = map_axes(fig, W, H, XR, top - hb1 - 4.0, PW, (B_CUT - 0.3, 12.0), B_Y)
    draw_panel(ax2, sc, "narrow_corridor")
    break_marks(ax2, "left")

    cap = add_axes_mm(fig, W, H, 0, cap_y - 2.6, W, 3.0)
    cap.axis("off")
    cap.set_xlim(0, W)
    cap.set_ylim(0, 3.0)
    for xc, s in ((XL + PW / 2, "(a) " + SCEN_NAME["open_hall"]),
                  (XR + PW / 2, "(b) " + SCEN_NAME["narrow_corridor"])):
        cap.text(xc, 1.5, s, fontsize=6, ha="center", va="center", color=INK)

    # (c) junction  /  (d) dense field
    top2 = cap_y - 5.0
    for name, xpos, tag in (("intersection", XL, "(c)"), ("dense_obstacles", XR, "(d)")):
        sc = load_scenario(name)
        ax, hc = map_axes(fig, W, H, xpos, top2, PW, XA_LIM, YA_LIM)
        draw_panel(ax, sc, name)
        capx = add_axes_mm(fig, W, H, xpos - 1.0, top2 - hc - 6.6, PW + 2.0, 3.0)
        capx.axis("off")
        capx.set_xlim(0, PW + 2.0)
        capx.set_ylim(0, 3.0)
        capx.text((PW + 2.0) / 2, 1.5, f"{tag} " + SCEN_NAME[name], fontsize=6,
                  ha="center", va="center", color=INK)
    bottom = top2 - h_A - 6.6 - 2.0

    leg = add_axes_mm(fig, W, H, 2.0, bottom - legend_h, W - 4.0, legend_h)
    leg.axis("off")
    leg.set_xlim(0, W - 4.0)
    leg.set_ylim(0, legend_h)
    handles, labels = zip(*legend_entries)
    leg.legend(handles, labels, loc="upper left", bbox_to_anchor=(0.0, 1.0), ncol=2,
               fontsize=5.0, frameon=False, handlelength=1.5, handletextpad=0.5,
               labelspacing=0.35, columnspacing=1.4, borderaxespad=0.0)
    yy = legend_h - 3.0 * len(legend_entries) / 2.0 - 2.0
    for note in legend_notes:
        leg.text(0.0, yy, note, fontsize=4.5, color="#4a4a4a", va="top", ha="left")
        yy -= 2.4
    return fig


# --------------------------------------------------------------------------- #
def fig_scenarios() -> None:
    def draw(ax, sc, name):
        draw_walls(ax, sc)
        draw_obstacle(ax, sc)
        draw_start_goal(ax, sc, where=LABEL_POS[name])

    entries = [
        (Line2D([], [], marker="o", ls="", color=C_START, ms=3, mec="white", mew=0.4), "起点"),
        (Line2D([], [], marker="*", ls="", color=C_GOAL, ms=7, mec="white", mew=0.4), "目标"),
        (Patch(facecolor=C_WALL, edgecolor=C_WALL_EDGE, lw=0.3), "墙体 / 立柱"),
        (Line2D([], [], ls=(0, (3, 2)), color=C_OBS, lw=0.8, marker="s", ms=2.6,
                mec="#b9770e"), "动态障碍物及其巡逻路径"),
    ]
    notes = [
        "A：12 m×10 m 大厅，6 根 0.6 m 立柱距起终点连线 ≥ 1.8 m；",
        "B：走廊宽 1.2 m，交替凸出 0.25 m，最窄 0.95 m（图中折为两段）；",
        "C：交汇口宽 2.4 m，r = 0.28 m 圆柱按 0.40 / 0.60 / 0.70 m/s 纵向往返巡逻；",
        "D：0.9 m 方块按 2.0 m 交错网格排布，净通道 1.1~1.2 m。",
    ]
    fig = four_scenario_layout(draw, entries, notes)
    save(fig, "fig_scenarios")


# --------------------------------------------------------------------------- #
def fig_trajectories() -> None:
    chosen = {}

    def draw(ax, sc, name):
        draw_walls(ax, sc)
        if name == "intersection":
            ob = sc["obstacle"]
            ax.plot([ob["x"], ob["x"]], [ob["y_min"], ob["y_max"]], linestyle=(0, (3, 2)),
                    color=C_OBS, linewidth=0.6, alpha=0.7, zorder=3)
        for variant, lw, z in (("dwb", 0.9, 4), ("mppi", 0.9, 4), ("ra_dwa", 0.9, 4),
                               ("proposed", 1.3, 6)):
            path = episode_csv(variant, name)
            if path is None:
                continue
            data = load_csv(path)
            if data is None:
                continue
            mx, my = data["map_x"], data["map_y"]
            mask = np.isfinite(mx) & np.isfinite(my)
            if mask.sum() < 2:
                continue
            color, style = CMP[variant]
            ax.plot(mx[mask], my[mask], color=color, linestyle=style, linewidth=lw,
                    zorder=z, solid_capstyle="round")
            chosen[(variant, name)] = path.stem
        draw_start_goal(ax, sc, where=LABEL_POS[name])

    entries = [
        (Line2D([], [], color=CMP["dwb"][0], ls=CMP["dwb"][1], lw=1.0), "DWB（固定时域）"),
        (Line2D([], [], color=CMP["mppi"][0], ls=CMP["mppi"][1], lw=1.0), "MPPI（采样优化）"),
        (Line2D([], [], color=CMP["ra_dwa"][0], ls=CMP["ra_dwa"][1], lw=1.0), "RA-DWA（自适应权重）"),
        (Line2D([], [], color=CMP["proposed"][0], lw=1.4), "Proposed（本文）"),
        (Line2D([], [], ls=(0, (3, 2)), color=C_OBS, lw=0.6, alpha=0.7), "动态障碍物巡逻路径"),
        (Line2D([], [], marker="o", ls="", color=C_START, ms=3, mec="white", mew=0.4), "起点"),
        (Line2D([], [], marker="*", ls="", color=C_GOAL, ms=7, mec="white", mew=0.4), "目标"),
    ]
    fig = four_scenario_layout(draw, entries, ())
    save(fig, "fig_trajectories")
    return chosen


# --------------------------------------------------------------------------- #
def fig_architecture() -> None:
    W, H = COLW, 77.0
    fig = canvas(W, H)
    ax = add_axes_mm(fig, W, H, 0, 0, W, H)
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.set_aspect("equal")
    ax.axis("off")

    L, Rr, gap = 8.0, 78.5, 6.0
    bw = (Rr - L - gap) / 2
    xL, xR = L, L + bw + gap
    mid = (xL + xR + bw) / 2
    box_h, pan_h = 10.5, 19.0
    xl_loop, xr_loop = 2.0, 82.0

    bar_bot = H - 5.2
    r1_top, r1_bot = bar_bot - 3.0, bar_bot - 3.0 - box_h
    p1_bot = r1_bot - 1.5 - pan_h
    r2_top, r2_bot = p1_bot - 4.6, p1_bot - 4.6 - box_h
    p2_bot = r2_bot - 1.5 - pan_h
    yc1, yc2 = (r1_top + r1_bot) / 2, (r2_top + r2_bot) / 2

    def box(x, y, title, lines):
        rounded_box(ax, x, y, bw, box_h)
        ax.text(x + bw / 2, y + box_h - 2.5, title, ha="center", va="center",
                fontsize=6.2, fontweight="bold", color=INK, zorder=4)
        for i, (segments, c) in enumerate(lines):
            mixed_text(ax, x + bw / 2, y + box_h - 5.7 - i * 3.1, segments,
                       fontsize=5.0, color=c)

    # --- stage 1: observation ---------------------------------------------
    box(xL, r1_bot, "① 多源状态与观测获取",
        [(["激光扫描 ", "$\\mathcal{S}_t$", "（前向扇区 ", "$\\Theta_f$", "）"], INK),
         (["$(v_t,\\omega_t)$", "，", "$\\mathcal{P}_{\\mathrm{global}}$", " → 局部子目标"], INK)])
    panel_observation(fig, W, H, xL, p1_bot, bw, pan_h)

    # --- stage 2: indicators ------------------------------------------------
    box(xR, r1_bot, "② 双指标提取",
        [(["$F_t=N_{\\mathrm{free}}/N_{\\mathrm{total}}$", "，", "$\\tilde{R}_t\\in[0,1]$"], INK),
         (["$R_t=a/(d_t+\\varepsilon)+b\\,c_t$"], INK)])
    panel_indicators(fig, W, H, xR, p1_bot, bw, pan_h)

    # --- stage 3: adaptation law ------------------------------------------
    box(xR, r2_bot, "③ 联合自适应律",
        [(["$T_t=\\mathrm{clip}(T_0+k_1F_t-k_2\\tilde{R}_t)$"], C_T),
         (["$w_{\\mathrm{obs}}(t)=w_0+k_3\\tilde{R}_t$"], C_W)])
    panel_laws(fig, W, H, xR, p2_bot, bw, pan_h)

    # --- stage 4: trajectory selection -------------------------------------
    box(xL, r2_bot, "④ 改进 DWA 轨迹优选",
        [(["$V_d$", " 采样 ", "$\\to$", " ", "$T_t$", " 推演 ", "$\\to$", " 碰撞剔除"], INK),
         (["按 ", "$G(v,\\omega)$", " 加权优选 ", "$\\to$", " ", "$(v^*,\\omega^*)$"], INK)])
    panel_selection(fig, W, H, xL, p2_bot, bw, pan_h)

    # --- upstream: global planner ------------------------------------------
    rounded_box(ax, L, bar_bot, Rr - L, 3.6, fc="#f2f2f2", ec="#7f7f7f", lw=0.5, r=1.2)
    mixed_text(ax, (L + Rr) / 2, bar_bot + 1.8,
               ["ROS 2 Nav2 全局规划器（NavFn / Smac） ", "$\\longrightarrow$",
                " 全局参考路径 ", "$\\mathcal{P}_{\\mathrm{global}}$"],
               fontsize=5.2, color="#333333")
    polyline_arrow(ax, [(xL + bw / 2, bar_bot), (xL + bw / 2, r1_top + 0.5)])

    # --- connectors --------------------------------------------------------
    polyline_arrow(ax, [(xL + bw, yc1), (xR - 0.6, yc1)])
    ax.text(mid, r1_top + 1.1, "$\\mathcal{S}_t$", ha="center", va="center", fontsize=5.2)
    polyline_arrow(ax, [(Rr, yc1), (xr_loop, yc1), (xr_loop, yc2), (Rr + 0.6, yc2)])
    ax.text(xr_loop - 0.8, r2_top + 1.1, "$F_t,\\ \\tilde{R}_t$", ha="right", va="center", fontsize=5.2)
    polyline_arrow(ax, [(xR, yc2), (xL + bw + 0.6, yc2)])
    ax.text(mid, r2_top + 1.1, "$T_t,\\ w_{\\mathrm{obs}}$", ha="center", va="center", fontsize=5.2)
    # closed loop through the robot back to the sensors
    polyline_arrow(ax, [(xL, yc2), (xl_loop, yc2), (xl_loop, yc1), (xL - 0.6, yc1)])
    ax.text(xl_loop + 1.0, yc2 + 1.4, "$(v^*,\\omega^*)$", ha="left", va="center", fontsize=5.0)
    ax.text(0.85, (yc1 + yc2) / 2, "/cmd_vel → 机器人 → /scan、/odom",
            rotation=90, ha="center", va="center", fontsize=4.6, color="#4a4a4a")

    save(fig, "fig_arch")


# --------------------------------------------------------------------------- #
# illustrative panels of the architecture figure
def _panel(fig, W, H, x, y, w, h):
    ax = add_axes_mm(fig, W, H, x, y, w, h)
    ax.set_facecolor("white")
    for s in ax.spines.values():
        s.set_visible(True)
        s.set_color("#a6a6a6")
        s.set_linewidth(0.5)
    ax.set_xticks([])
    ax.set_yticks([])
    return ax


def _scene(ax, w, h, wall_y=0.8, x0=-0.9):
    """Corridor seen from the robot frame; returns (x_min, x_max)."""
    y0, y1 = -0.95, 0.95
    xr = (y1 - y0) * w / h
    ax.set_xlim(x0, x0 + xr)
    ax.set_ylim(y0, y1)
    ax.set_aspect("equal", adjustable="box")
    for gx in np.arange(-0.5, 3.0, 0.5):
        ax.axvline(gx, color=C_GRID, lw=0.35, zorder=0)
    for gy in np.arange(-0.5, 1.0, 0.5):
        ax.axhline(gy, color=C_GRID, lw=0.35, zorder=0)
    for s in (1, -1):
        ax.add_patch(Rectangle((x0, wall_y if s > 0 else y1 - 0.15), xr, 0.15,
                              facecolor=C_WALL, edgecolor=C_WALL_EDGE, lw=0.3, zorder=2))
    return x0, x0 + xr


ROBOT_X = 0.3                      # robot position inside the illustrative scene
OBSTACLE = (1.45, 0.42, 0.14)     # (x, y, radius) of the crossing cylinder
SUBGOAL = (2.05, 0.05)


def _draw_obstacle(ax):
    ox, oy, r = OBSTACLE
    ax.add_patch(Circle((ox, oy), r, facecolor=C_OBS, edgecolor="#b9770e", lw=0.4, zorder=4))
    ax.annotate("", xy=(ox, oy - 0.32), xytext=(ox, oy - 0.1), zorder=4,
                arrowprops=dict(arrowstyle="-|>", color="#b9770e", lw=0.6,
                                mutation_scale=5, shrinkA=0, shrinkB=0))


def _draw_robot(ax):
    ax.add_patch(FancyBboxPatch((ROBOT_X - 0.15, -0.11), 0.30, 0.22,
                                boxstyle="round,pad=0,rounding_size=0.03",
                                facecolor="#34495e", edgecolor="none", zorder=6))
    ax.plot([ROBOT_X + 0.15, ROBOT_X + 0.25], [0, 0], color="white", lw=0.9, zorder=7)


def _draw_global_path(ax, xmin, xmax):
    ax.plot([xmin, SUBGOAL[0], xmax], [0.12, SUBGOAL[1], SUBGOAL[1] - 0.02],
            linestyle=(0, (2.5, 1.8)), color="#7f7f7f", lw=0.6, zorder=1)
    ax.plot(*SUBGOAL, marker="*", ms=6.5, color=C_GOAL, mec="white", mew=0.4, zorder=7)
    halo(ax, SUBGOAL[0], SUBGOAL[1] + 0.33, "子目标", ha="center", size=4.4)


def _ray_hit(theta, wall_y, xmax):
    d = wall_y / abs(np.sin(theta)) if abs(np.sin(theta)) > 1e-6 else np.inf
    ox, oy, r = OBSTACLE
    ox -= ROBOT_X
    ux, uy = np.cos(theta), np.sin(theta)
    b = ox * ux + oy * uy
    disc = b * b - (ox * ox + oy * oy - r * r)
    if disc > 0:
        t = b - np.sqrt(disc)
        if t > 0:
            d = min(d, t)
    return min(d, xmax)


def _mini_legend(ax, handles, labels, loc, fontsize=4.2, handlelength=1.0, **kw):
    leg = ax.legend(handles, labels, loc=loc, fontsize=fontsize, handlelength=handlelength,
                    handletextpad=0.4, labelspacing=0.25, borderaxespad=0.25,
                    borderpad=0.25, frameon=True, **kw)
    leg.get_frame().set_facecolor("white")
    leg.get_frame().set_alpha(1.0)
    leg.get_frame().set_edgecolor("none")
    leg.get_frame().set_linewidth(0)
    leg.set_zorder(10)


def panel_observation(fig, W, H, x, y, w, h):
    ax = _panel(fig, W, H, x, y, w, h)
    wall_y = 0.8
    xmin, xmax = _scene(ax, w, h, wall_y)
    d_free = 1.5
    ax.add_patch(Arc((ROBOT_X, 0), 2 * d_free, 2 * d_free, theta1=-90, theta2=90,
                     linestyle=(0, (2, 1.5)), color="#7f7f7f", lw=0.45, zorder=1))
    _draw_global_path(ax, xmin, xmax)
    for deg in np.arange(-90, 90.1, 5.0):
        th = np.deg2rad(deg)
        d = _ray_hit(th, wall_y, xmax - ROBOT_X + 0.3)
        ex, ey = ROBOT_X + d * np.cos(th), d * np.sin(th)
        if d >= d_free:
            ax.plot([ROBOT_X, ex], [0, ey], color=C_FREE_BEAM, lw=0.45, alpha=0.85, zorder=3)
        else:
            ax.plot([ROBOT_X, ex], [0, ey], color=C_BLOCK_BEAM, lw=0.55, zorder=3)
            ax.plot(ex, ey, marker="o", ms=1.3, color=C_BLOCK_BEAM, mec="none", zorder=3)
    _draw_obstacle(ax)
    _draw_robot(ax)
    halo(ax, ROBOT_X + d_free * np.cos(np.deg2rad(-28)) - 0.05,
          d_free * np.sin(np.deg2rad(-28)) - 0.18, "$d_{\\mathrm{free}}$",
          ha="center", size=4.4, color="#555555")
    _mini_legend(ax, [Line2D([], [], color=C_FREE_BEAM, lw=0.6),
                      Line2D([], [], color=C_BLOCK_BEAM, lw=0.6)],
                 ["自由束", "受阻束"], "center left")


def panel_indicators(fig, W, H, x, y, w, h):
    ax = _panel(fig, W, H, x, y, w, h)
    ax.set_aspect("auto")
    ax.set_xlim(-0.5, 1.55)
    ax.set_ylim(0, 1)
    f_free = 0.42
    r_static, r_dyn = 0.45, 0.26
    bars = [
        (0.60, f_free, 1 - f_free, "$F_t$", "0.42", "自由束", "受阻束", C_FREE_BEAM),
        (0.28, r_static, r_dyn, "$\\tilde{R}_t$", "0.71", "近距项", "逼近项", C_BLOCK_BEAM),
    ]
    for yb, a, b, sym, val, la, lb, ca in bars:
        ax.add_patch(Rectangle((0, yb), a, 0.2, facecolor=ca, edgecolor="none", zorder=2))
        ax.add_patch(Rectangle((a, yb), b, 0.2, facecolor=C_GOAL if sym != "$F_t$" else "#e59866",
                               edgecolor="none", zorder=2))
        ax.add_patch(Rectangle((0, yb), a + b, 0.2, facecolor="none", edgecolor="#4a4a4a",
                               lw=0.4, zorder=3))
        ax.text(-0.06, yb + 0.1, sym, ha="right", va="center", fontsize=5.4, color=INK)
        ax.text(a + b + 0.06, yb + 0.1, val, ha="left", va="center", fontsize=5.0, color="#4a4a4a")
        ax.text(a / 2, yb + 0.1, la, ha="center", va="center", fontsize=4.0, color="white", zorder=4)
        ax.text(a + b / 2, yb + 0.1, lb, ha="center", va="center", fontsize=4.0, color="white", zorder=4)
    ax.plot([0, 1], [0.14, 0.14], color="#7f7f7f", lw=0.5, zorder=2)
    for tv in (0, 0.5, 1):
        ax.plot([tv, tv], [0.14, 0.1], color="#7f7f7f", lw=0.5)
        ax.text(tv, 0.04, f"{tv:g}", ha="center", va="center", fontsize=4.0, color="#4a4a4a")


def panel_laws(fig, W, H, x, y, w, h):
    _panel(fig, W, H, x, y, w, h)          # frame
    T0, k1, k2, w0, k3 = 2.5, 1.0, 1.6, 0.35, 1.4
    TMIN, TMAX = 1.0, 4.5

    axl = add_axes_mm(fig, W, H, x + 3.3, y + 4.4, 9.0, 11.5)
    F = np.linspace(0, 1, 50)
    for r, c in zip((0.2, 0.5, 0.8), ("#f5b041", "#e67e22", "#b9770e")):
        T = np.clip(T0 + k1 * F - k2 * r, TMIN, TMAX)
        axl.plot(F, T, color=c, lw=0.9)
        axl.text(1.04, T[-1], f"$\\tilde{{R}}_t$={r:.1f}", fontsize=3.8, color=c,
                 va="center", ha="left")
    axl.set_xlim(0, 1.02)
    axl.set_ylim(1, 3.6)
    axl.set_xticks([0, 1])
    axl.set_yticks([1, 2, 3])
    axl.tick_params(labelsize=3.8, length=1.2, width=0.4, pad=0.8)
    for s in ("top", "right"):
        axl.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        axl.spines[s].set_color("#7f7f7f")
    axl.set_xlabel("$F_t$", fontsize=5.0, labelpad=1.0)
    axl.set_ylabel("$T_t$", fontsize=5.0, labelpad=1.5, color=C_T)

    axr = add_axes_mm(fig, W, H, x + 21.5, y + 4.4, 9.0, 11.5)
    R = np.linspace(0, 1, 20)
    axr.plot(R, w0 + k3 * R, color=C_W, lw=0.9)
    axr.axhline(w0, color="#7f7f7f", lw=0.5, ls=(0, (2, 1.5)))
    axr.text(0.04, w0 + 0.12, "$w_0$", fontsize=4.0, color="#555555", ha="left", va="bottom")
    axr.set_xlim(0, 1.02)
    axr.set_ylim(0, 2.0)
    axr.set_xticks([0, 1])
    axr.set_yticks([0, 1, 2])
    axr.tick_params(labelsize=3.8, length=1.2, width=0.4, pad=0.8)
    for s in ("top", "right"):
        axr.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        axr.spines[s].set_color("#7f7f7f")
    axr.set_xlabel("$\\tilde{R}_t$", fontsize=5.0, labelpad=1.0)
    axr.set_ylabel("$w_{\\mathrm{obs}}$", fontsize=5.0, labelpad=1.5, color=C_W)


def panel_selection(fig, W, H, x, y, w, h):
    ax = _panel(fig, W, H, x, y, w, h)
    wall_y = 0.8
    xmin, xmax = _scene(ax, w, h, wall_y)
    vmax, horizon = 0.45, 3.0
    s_tot = vmax * horizon
    inflate = 0.2
    s = np.linspace(0, s_tot, 240)
    ox, oy, orad = OBSTACLE
    ox -= ROBOT_X                       # work in the robot frame, shift when drawing

    def arc(kappa):
        if abs(kappa) < 1e-6:
            return np.c_[s, np.zeros_like(s)]
        return np.c_[np.sin(kappa * s) / kappa, (1 - np.cos(kappa * s)) / kappa]

    def first_collision(pts):
        hit = ((pts[:, 0] - ox) ** 2 + (pts[:, 1] - oy) ** 2 < (orad + inflate) ** 2) | \
              (np.abs(pts[:, 1]) > wall_y - inflate) | (pts[:, 0] > xmax - ROBOT_X - 0.15)
        idx = np.flatnonzero(hit)
        return idx[0] if idx.size else None

    _draw_global_path(ax, xmin, xmax)
    k_best = -0.28
    for kappa in np.linspace(-1.2, 1.2, 11):
        if abs(kappa - k_best) < 0.1:
            continue
        pts = arc(kappa)
        idx = first_collision(pts)
        if idx is None:
            ax.plot(pts[:, 0] + ROBOT_X, pts[:, 1], color=C_CAND, lw=0.5, zorder=3)
        else:
            ax.plot(pts[:idx + 1, 0] + ROBOT_X, pts[:idx + 1, 1], color="#9a9a9a", lw=0.5,
                    ls=(0, (2, 1.5)), zorder=3)
            ax.plot(pts[idx, 0] + ROBOT_X, pts[idx, 1], marker="x", ms=2.6, mew=0.8,
                    color=C_GOAL, mec=C_GOAL, zorder=5)
    pts = arc(k_best)
    pts[:, 0] += ROBOT_X
    ax.plot(pts[:, 0], pts[:, 1], color=C_PROP, lw=1.3, zorder=5)
    ax.annotate("", xy=pts[-1], xytext=pts[-12], zorder=5,
                arrowprops=dict(arrowstyle="-|>", color=C_PROP, lw=0.8,
                                mutation_scale=6, shrinkA=0, shrinkB=0))
    _draw_obstacle(ax)
    _draw_robot(ax)
    halo(ax, pts[-1, 0] + 0.12, pts[-1, 1] - 0.1, "最优轨迹", ha="left", va="center",
         size=4.3, color=C_PROP)
    _mini_legend(ax, [Line2D([], [], color=C_CAND, lw=0.7),
                      Line2D([], [], color="#9a9a9a", lw=0.6, ls=(0, (2, 1.5)), marker="x",
                             ms=2.6, mec=C_GOAL, mfc=C_GOAL)],
                 ["候选轨迹", "碰撞轨迹（剔除）"], "upper left", fontsize=4.0,
                 handlelength=1.3)


# --------------------------------------------------------------------------- #
def fig_adaptation() -> None:
    """Top row: real Gazebo renders of the run; below: the adapted signals."""
    path = episode_csv("proposed", "intersection")
    data = load_csv(path)
    t = data["t"]

    fig = plt.figure(figsize=(3.35, 5.2))
    grid = fig.add_gridspec(3, 1, height_ratios=[0.80, 1.0, 1.0], hspace=0.30)

    # ---- (a)(b) real simulator snapshots, side by side ----
    ax = fig.add_subplot(grid[0, 0])
    ax.imshow(plt.imread(OUT / "snap_pair.png"))
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_linewidth(0.5)
        spine.set_color("#888888")
    ax.set_title("仿真运行截图（Gazebo 实时渲染）", fontsize=5.6, pad=2)

    # ---- (c) horizon + risk ----
    ax = fig.add_subplot(grid[1, 0])
    ax.plot(t, data["horizon"], color="#1f77b4", linewidth=1.0, label="预测时域 Tt")
    ax.axhline(1.5, color="#4d4d4d", linestyle="--", linewidth=0.6, label="基准 T0")
    ax2 = ax.twinx()
    ax2.plot(t, data["risk"], color="#d62728", linewidth=0.9, alpha=0.85)
    ax2.set_ylim(-0.05, 1.05)
    lines = [ax.get_lines()[0], ax.get_lines()[1], ax2.get_lines()[0]]
    ax.legend(lines, ["预测时域 Tt", "基准 T0", "风险 R~t"], fontsize=5.0, loc="upper left",
              frameon=False, ncol=3, handlelength=1.3, columnspacing=0.8)
    ax.set_ylabel("Tt / s", fontsize=6)
    ax2.set_ylabel("R~t", fontsize=6, color="#d62728")
    ax2.tick_params(labelsize=5.5, colors="#d62728", length=2, pad=1)
    ax.tick_params(labelsize=5.5, length=2, pad=1)
    ax.set_title("(c) 时域与风险随环境演化", fontsize=5.8, pad=2)

    # ---- (d) weight + speed ----
    ax = fig.add_subplot(grid[2, 0])
    ax.plot(t, data["weight"], color="#2ca02c", linewidth=1.0)
    ax3 = ax.twinx()
    ax3.plot(t, data["v"], color="#ff7f0e", linewidth=0.9)
    ax.set_xlabel("时间 t / s", fontsize=6)
    ax.set_ylabel("w_obs", fontsize=6)
    ax3.set_ylabel("v / (m/s)", fontsize=6, color="#ff7f0e")
    ax3.set_ylim(0, 0.55)
    ax3.tick_params(labelsize=5.5, colors="#ff7f0e", length=2, pad=1)
    lines = [ax.get_lines()[0], ax3.get_lines()[0]]
    ax.legend(lines, ["避障权重 w_obs", "速度 v"], fontsize=5.0, loc="upper left",
              frameon=False, ncol=2, handlelength=1.3, columnspacing=0.8)
    ax.tick_params(labelsize=5.5, length=2, pad=1)
    ax.set_ylim(0.2, 1.3)
    ax.set_title("(d) 避障权重与速度", fontsize=5.8, pad=2)

    fig.savefig(OUT / "fig_adapt.pdf", bbox_inches="tight")
    fig.savefig(OUT / "fig_adapt.png", dpi=200, bbox_inches="tight")
    plt.close(fig)


# --------------------------------------------------------------------------- #
def _summary() -> dict:
    rows = list(csv.DictReader((DATA / "summary.csv").open(encoding="utf-8")))
    # one or more suffixes: _r<k> for repetitions, _p<delay> for dynamic phases
    pattern = re.compile(
        r"^(?P<v>baseline|adaptive_horizon|adaptive_weight|proposed)"
        r"(?:_r\d+)?(?:_p\d+)?$")
    groups: dict[tuple[str, str], list[dict]] = {}
    for row in rows:
        match = pattern.match(row.get("label") or "")
        if match:
            groups.setdefault((match.group("v"), row["scenario"]), []).append(row)
    out = {}
    for key, group in groups.items():
        def stats(k):
            vals = np.array([float(r[k]) for r in group if r.get(k)], dtype=float)
            vals = vals[np.isfinite(vals)]          # a half-written row must not poison the mean
            return (vals.mean(), vals.std()) if vals.size else (np.nan, 0.0)
        tm, ts = stats("duration")
        cm, cs = stats("min_clearance")
        out[key] = {
            "time": tm, "time_std": ts, "clear": cm, "clear_std": cs,
            "succ": 100.0 * np.mean([r.get("status") == "succeeded" for r in group]),
            "n": len(group),
        }
    return out


def fig_bars() -> None:
    summary = _summary()
    variants = ["baseline", "adaptive_horizon", "adaptive_weight", "proposed"]
    scenarios = ["open_hall", "narrow_corridor", "intersection", "dense_obstacles"]
    W, H = COLW, 48.5
    fig = canvas(W, H)
    metrics = [
        ("time", "(a) 到达时间 / s", None),
        ("clear", "(b) 最小安全距离 / m", None),
        ("succ", "(c) 导航成功率 / %", (0, 110)),
    ]
    x0, pw, pgap, ph = 8.5, 20.5, 7.0, 31.0
    x = np.arange(len(scenarios))
    bw = 0.19
    for k, (key, title, ylim) in enumerate(metrics):
        left = x0 + k * (pw + pgap)
        ax = add_axes_mm(fig, W, H, left, 7.5, pw, ph)
        vmax = 0.0
        for i, variant in enumerate(variants):
            items = [summary.get((variant, scenario)) for scenario in scenarios]
            if not any(items):
                continue
            values = np.array([item[key] if item else np.nan for item in items], dtype=float)
            errors = np.array([item[f"{key}_std"] if (item and key != "succ") else 0.0
                              for item in items], dtype=float)
            finite = np.isfinite(values)
            if finite.any():
                vmax = max(vmax, np.max((values + errors)[finite]))
            ax.bar(x + (i - 1.5) * bw, np.where(finite, values, 0.0), bw * 0.88,
                   yerr=np.where(finite, errors, 0.0),
                   color=VAR[variant][1], edgecolor=INK if variant == "proposed" else "white",
                   linewidth=0.45 if variant == "proposed" else 0.3, capsize=1.2,
                   error_kw={"linewidth": 0.5, "ecolor": "#333333", "capthick": 0.5})
        ax.set_xticks(x)
        ax.set_xticklabels(["场景 A", "场景 B", "场景 C", "场景 D"], fontsize=4.6)
        ax.set_title(title, fontsize=5.8, pad=2.6)
        ax.set_ylim(*(ylim if ylim else (0, vmax * 1.18)))
        ax.grid(axis="y", color=C_GRID, lw=0.4)
        ax.set_axisbelow(True)
        ax.spines["right"].set_visible(False)
        ax.spines["top"].set_visible(False)
        ax.tick_params(labelsize=4.6, length=1.5, width=0.45, pad=1.0)

    handles = [Patch(facecolor=VAR[v][1], edgecolor=INK if v == "proposed" else "white",
                     linewidth=0.5) for v in variants]
    fig.legend(handles, [VAR[v][0] for v in variants], ncol=4, loc="upper center",
               bbox_to_anchor=(0.5, 1.0), fontsize=5.0, handlelength=1.1,
               handleheight=0.8, columnspacing=1.3, handletextpad=0.4, borderaxespad=0.0)
    save(fig, "fig_bars")



# --------------------------------------------------------------------------- #
def _summary_ext() -> dict:
    """Aggregate the external campaign, dropping goal-less episodes."""
    source = DATA_FINAL / "summary.csv"
    if not source.is_file():
        source = DATA_EXT / "summary.csv"
    rows = list(csv.DictReader(source.open(encoding="utf-8")))
    pattern = re.compile(r"^(?P<v>dwa|dwb|mppi|rpp|ra_dwa|proposed)(?:_[rp]\d+)*$")
    groups: dict[tuple[str, str], list[dict]] = {}
    for row in rows:
        match = pattern.match(row.get("label") or "")
        if not match or row["status"] in ("rejected", "no_server"):
            continue
        groups.setdefault((match.group("v"), row["scenario"]), []).append(row)
    out = {}
    for key, group in groups.items():
        def stats(k):
            vals = np.array([float(r[k]) for r in group if r.get(k)], dtype=float)
            vals = vals[np.isfinite(vals)]
            return (vals.mean(), vals.std()) if vals.size else (np.nan, 0.0)
        tm, ts = stats("duration")
        cm, cs = stats("min_clearance")
        wm, ws = stats("latency_mean_ms")
        pm, ps = stats("latency_p95_ms")
        out[key] = {
            "time": tm, "time_std": ts, "clear": cm, "clear_std": cs,
            "wall": wm, "wall_std": ws, "wall_p95": pm,
            "succ": 100.0 * np.mean([r.get("status") == "succeeded" for r in group]),
            "n": len(group),
        }
    return out


def fig_compare() -> None:
    """Five-method comparison: time, clearance, success and per-cycle cost."""
    summary = _summary_ext()
    variants = ["dwa", "dwb", "mppi", "ra_dwa", "proposed"]
    scenarios = ["open_hall", "narrow_corridor", "intersection", "dense_obstacles"]
    W, H = 170.0, 56.0
    fig = canvas(W, H)
    metrics = [
        ("time", "(a) 到达时间 / s", None),
        ("clear", "(b) 最小安全距离 / m", None),
        ("succ", "(c) 导航成功率 / %", (0, 110)),
    ]
    x0, pw, pgap, ph = 10.0, 31.0, 9.5, 36.0
    x = np.arange(len(scenarios))
    bw = 0.155
    for k, (key, title, ylim) in enumerate(metrics):
        left = x0 + k * (pw + pgap)
        ax = add_axes_mm(fig, W, H, left, 9.0, pw, ph)
        vmax = 0.0
        for i, variant in enumerate(variants):
            items = [summary.get((variant, scenario)) for scenario in scenarios]
            if not any(items):
                continue
            values = np.array([item[key] if item else np.nan for item in items], dtype=float)
            errors = np.array([item[f"{key}_std"] if (item and key != "succ") else 0.0
                              for item in items], dtype=float)
            finite = np.isfinite(values)
            if finite.any():
                vmax = max(vmax, np.max((values + errors)[finite]))
            color = CMP[variant][0]
            ax.bar(x + (i - 2) * bw, np.where(finite, values, 0.0), bw * 0.9,
                   yerr=np.where(finite, errors, 0.0),
                   color=color, edgecolor=INK if variant == "proposed" else "white",
                   linewidth=0.45 if variant == "proposed" else 0.3, capsize=1.0,
                   error_kw={"linewidth": 0.45, "ecolor": "#333333", "capthick": 0.45})
        ax.set_xticks(x)
        ax.set_xticklabels(["A", "B", "C", "D"], fontsize=5.2)
        ax.set_title(title, fontsize=6.0, pad=2.6)
        ax.set_ylim(*(ylim if ylim else (0, vmax * 1.18)))
        ax.grid(axis="y", color=C_GRID, lw=0.4)
        ax.set_axisbelow(True)
        ax.spines["right"].set_visible(False)
        ax.spines["top"].set_visible(False)
        ax.tick_params(labelsize=5.0, length=1.5, width=0.45, pad=1.0)

    # (d) per-cycle wall-clock cost, mean and P95, averaged over the scenarios
    left = x0 + 3 * (pw + pgap)
    ax = add_axes_mm(fig, W, H, left, 9.0, pw, ph)
    means, p95s = [], []
    for variant in variants:
        cells = [summary.get((variant, s)) for s in scenarios]
        cells = [c for c in cells if c]
        means.append(float(np.mean([c["wall"] for c in cells])) if cells else np.nan)
        p95s.append(float(np.mean([c["wall_p95"] for c in cells])) if cells else np.nan)
    xd = np.arange(len(variants))
    ax.bar(xd - bw * 0.55, means, bw * 0.95, color=[CMP[v][0] for v in variants],
           edgecolor="white", linewidth=0.3, label="均值")
    ax.bar(xd + bw * 0.55, p95s, bw * 0.95, color=[CMP[v][0] for v in variants],
           edgecolor=INK, linewidth=0.3, alpha=0.45, hatch="////", label="P95")
    for xi, mu in zip(xd, means):
        if np.isfinite(mu):
            ax.text(xi - bw * 0.55, mu + 0.12, f"{mu:.2f}", ha="center", va="bottom",
                    fontsize=4.4, color=INK)
    ax.set_xticks(xd)
    ax.set_xticklabels(["DWA", "DWB", "MPPI", "RA-DWA", "本文"], fontsize=4.8, rotation=18)
    ax.set_title("(d) 单周期耗时 / ms", fontsize=6.0, pad=2.6)
    ax.set_ylim(0, np.nanmax(p95s) * 1.25)
    ax.grid(axis="y", color=C_GRID, lw=0.4)
    ax.set_axisbelow(True)
    ax.spines["right"].set_visible(False)
    ax.spines["top"].set_visible(False)
    ax.tick_params(labelsize=5.0, length=1.5, width=0.45, pad=1.0)
    ax.legend(fontsize=4.4, loc="upper right", frameon=False, handlelength=1.0,
              handleheight=0.7, labelspacing=0.2, borderaxespad=0.1)

    handles = [Patch(facecolor=CMP[v][0], edgecolor=INK if v == "proposed" else "white",
                     linewidth=0.5) for v in variants]
    fig.legend(handles, ["DWA", "DWB", "MPPI", "RA-DWA", "本文方法"], ncol=5,
               loc="upper center", bbox_to_anchor=(0.5, 1.0), fontsize=5.4,
               handlelength=1.1, handleheight=0.8, columnspacing=1.5,
               handletextpad=0.4, borderaxespad=0.0)
    save(fig, "fig_compare")


def fig_cost() -> None:
    """Per-cycle compute cost of the four controllers (mean and p95)."""
    summary = _summary_ext()
    variants = ["dwb", "mppi", "rpp", "proposed"]
    scenarios = ["open_hall", "narrow_corridor", "intersection", "dense_obstacles"]
    walls, p95s = {}, {}
    for variant in variants:
        cells = [summary.get((variant, s)) for s in scenarios]
        cells = [c for c in cells if c]
        walls[variant] = float(np.mean([c["wall"] for c in cells])) if cells else np.nan
        p95s[variant] = float(np.mean([c["wall_p95"] for c in cells])) if cells else np.nan

    W, H = COLW * 0.62, 34.0
    fig = canvas(W, H)
    ax = add_axes_mm(fig, W, H, 12.5, 9.0, W - 16.0, 21.0)
    y = np.arange(len(variants))[::-1]
    bh = 0.32
    ax.barh(y + bh * 0.55, [walls[v] for v in variants], bh, color=[CMP[v][0] for v in variants],
            edgecolor=INK, linewidth=0.3, label="均值")
    ax.barh(y - bh * 0.55, [p95s[v] for v in variants], bh,
            color=[CMP[v][0] for v in variants], alpha=0.45, edgecolor=INK,
            linewidth=0.3, hatch="////", label="P95")
    for yi, v in zip(y, variants):
        ax.text(walls[v] + 0.08, yi + bh * 0.55, f"{walls[v]:.2f}", va="center",
                fontsize=4.6, color=INK)
        ax.text(p95s[v] + 0.08, yi - bh * 0.55, f"{p95s[v]:.2f}", va="center",
                fontsize=4.6, color="#555555")
    ax.set_yticks(y)
    ax.set_yticklabels(["DWB", "MPPI", "RPP", "Proposed"], fontsize=5.2)
    ax.set_xlabel("单周期计算耗时 / ms", fontsize=5.6)
    ax.set_xlim(0, max(p95s.values()) * 1.22)
    ax.grid(axis="x", color=C_GRID, lw=0.4)
    ax.set_axisbelow(True)
    ax.spines["right"].set_visible(False)
    ax.spines["top"].set_visible(False)
    ax.tick_params(labelsize=4.8, length=1.5, width=0.45, pad=1.0)
    ax.legend(fontsize=4.6, loc="lower right", frameon=False, handlelength=1.2,
              handleheight=0.7)
    save(fig, "fig_cost")


# --------------------------------------------------------------------------- #
if __name__ == "__main__":
    fig_architecture()
    fig_scenarios()
    fig_trajectories()
    fig_adaptation()
    fig_bars()
    fig_compare()
    print("figures written to", OUT)
