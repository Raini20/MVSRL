"""Diagramme der Evaluierung (ohne ROS, braucht matplotlib).

    plot_run               ein Durchlauf: Fehler, Merkmalsfehler, Bildmerkmale, v, ω, 3D-Bahn
    plot_trajectories      alle Startkonfigurationen: Kamerabahn im Raum und Merkmale im Bild
    plot_start_comparison  Kennzahlen pro Startkonfiguration als Balken
    plot_errors_over_time  Verlauf von Positions- und Orientierungsfehler pro Startkonfiguration
    plot_gain_study        Einfluss von λ: Konvergenzzeit, Endfehler, Fehlerverlauf, Ruck
    plot_robustness        Endfehler und Konvergenzzeit unter Störungen
    plot_timing            Rechenzeit pro Detektor und im Regelkreis

Alle Vergleichsdiagramme zeigen beide Regler übereinander bzw. nebeneinander.
"""

import math
import os

import matplotlib

matplotlib.use("Agg")  # ohne Anzeige, nur Dateien

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.ticker import MaxNLocator  # noqa: E402

from vs_common.metrics import (camera_positions, corners, desired_corners,  # noqa: E402
                               image_height, image_width)

# --- PARAMETER ---
# Sollposition der Kamera im Ziel-KS (Ursprung Tafelmitte, z nach oben)
desired_mm = (0.0, 0.0, 300.0)
dpi = 130
# Schrift und Linien so groß, dass die Bilder auch am Beamer lesbar sind
plt.rcParams.update({"font.size": 18, "axes.titlesize": 20, "axes.labelsize": 18,
                     "xtick.labelsize": 16, "ytick.labelsize": 16, "legend.fontsize": 18,
                     "figure.titlesize": 23, "lines.linewidth": 3.0, "lines.markersize": 9,
                     "axes.linewidth": 1.3, "grid.linewidth": 1.0})

CONTROLLER_COLORS = {"pbvs": "#2a6fdb", "ibvs": "#e0782b"}
# IBVS breit, PBVS schmal und gestrichelt darüber: so bleiben auch deckungsgleiche Bahnen sichtbar
CONTROLLER_STYLES = {"ibvs": {"color": CONTROLLER_COLORS["ibvs"], "lw": 6.0, "ls": "-"},
                     "pbvs": {"color": CONTROLLER_COLORS["pbvs"], "lw": 3.0, "ls": "--"}}
CORNER_COLORS = ["#d62728", "#2ca02c", "#1f77b4", "#9467bd"]
DESIRED_COLOR = "#c2185b"


def start_label(start):
    """S3_combined -> S3 combined"""
    return start.replace("_", " ")


def start_number(start):
    """S3_combined -> 3"""
    return int(start.split("_")[0][1:])


def controller_legend(fig, controllers):
    """Eine gemeinsame Legende für alle Teildiagramme, am unteren Rand."""
    handles = [plt.Line2D([], [], label=c.upper(), **CONTROLLER_STYLES[c]) for c in controllers]
    fig.legend(handles=handles, loc="lower center", ncol=len(handles), handlelength=3)


def save_figure(fig, out_dir, name, row_gap=2.5, bottom=0.08):
    """Speichert mit Platz für die Legende unten und gibt den Pfad zurück."""
    fig.tight_layout(rect=(0, bottom, 1, 0.97), h_pad=row_gap)
    path = os.path.join(out_dir, name)
    fig.savefig(path, dpi=dpi)
    plt.close(fig)
    return path


def draw_image_frame(ax, desired):
    ax.plot([0, image_width, image_width, 0, 0], [
            0, 0, image_height, image_height, 0], color="0.4", lw=2)
    closed = np.vstack([desired, desired[:1]])
    ax.plot(closed[:, 0], closed[:, 1], color=DESIRED_COLOR, lw=2.5, ls="--", label="Soll")
    ax.set_xlim(-20, image_width + 20)
    ax.set_ylim(image_height + 20, -20)   # Bild-v nach unten
    ax.set_aspect("equal")
    ax.set_xlabel("u [px]")
    ax.set_ylabel("v [px]")


def setup_3d(ax, points, min_span=60.0):
    """
    Ausschnitt um Bahn und Sollposition, gleiche Skalierung auf allen Achsen.
    Die Tafel (z = 0) liegt meist außerhalb, sonst wäre die Bahn sehr klein.
    """
    ax.scatter(*desired_mm, color=DESIRED_COLOR, marker="*", s=220, label="Soll")
    all_points = np.vstack([points, [desired_mm]])
    center = (all_points.min(axis=0) + all_points.max(axis=0)) / 2
    half = max(np.max(all_points.max(axis=0) - all_points.min(axis=0)), min_span) / 2 * 1.1
    ax.set_xlim(center[0] - half, center[0] + half)
    ax.set_ylim(center[1] - half, center[1] + half)
    ax.set_zlim(center[2] - half, center[2] + half)
    ax.set_box_aspect((1, 1, 1))
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_major_locator(MaxNLocator(3))
    ax.set_xlabel("x [mm]", labelpad=12)
    ax.set_ylabel("y [mm]", labelpad=12)
    ax.set_zlabel("z [mm]", labelpad=10)


def run_title(run, metrics=None):
    title = f"{run['controller'].upper()}  {start_label(run['start'])}  λ = {run['gain']:g}"
    if metrics:
        title += f"   {metrics['outcome']}"
        if not math.isnan(metrics.get("t_conv", math.nan)):
            title += f" nach {metrics['t_conv']:.1f} s"
    return title


# ---------------------------------------------------------------------- ein Durchlauf
def plot_run(run, metrics, out_path):
    d = run["data"]
    t = d["t_run"]
    fig = plt.figure(figsize=(24, 14))
    fig.suptitle(run_title(run, metrics))

    # Regelfehler: echt (durchgezogen) und geschätzt (gestrichelt)
    ax = fig.add_subplot(2, 3, 1)
    est_t = np.linalg.norm(np.c_[d["e_tx"], d["e_ty"], d["e_tz"]], axis=1)
    est_r = np.degrees(np.linalg.norm(np.c_[d["e_rx"], d["e_ry"], d["e_rz"]], axis=1))
    ax.plot(t, d["gt_et"] * 1000, color="C0", label="Translation echt")
    ax.plot(t, est_t, color="C0", ls="--", label="Translation geschätzt")
    ax.set_ylabel("Positionsfehler [mm]", color="C0")
    ax2 = ax.twinx()
    ax2.plot(t, np.degrees(d["gt_er"]), color="C3", label="Rotation echt")
    ax2.plot(t, est_r, color="C3", ls="--", label="Rotation geschätzt")
    ax2.set_ylabel("Orientierungsfehler [°]", color="C3")
    ax.set_xlabel("t [s]")
    ax.set_title("Regelfehler (gestrichelt: geschätzt)")
    ax.grid(alpha=0.3)

    # Merkmalsfehler
    ax = fig.add_subplot(2, 3, 2)
    ax.plot(t, d["feature_error_px"], color="C2")
    ax.set_yscale("log")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("Merkmalsfehler [px]")
    ax.set_title("Fehler der Bildmerkmale")
    ax.grid(alpha=0.3, which="both")

    # Bildmerkmale in der Bildebene
    ax = fig.add_subplot(2, 3, 3)
    c = corners(d)
    draw_image_frame(ax, desired_corners(d))
    for i in range(4):
        ax.plot(c[:, i, 0], c[:, i, 1], color=CORNER_COLORS[i])
        ax.plot(c[0, i, 0], c[0, i, 1], "o", color=CORNER_COLORS[i])
    ax.set_title("Trajektorie der Tafelecken im Bild (● Start)")

    # Translationsgeschwindigkeit
    ax = fig.add_subplot(2, 3, 4)
    for key, label in zip(["vx", "vy", "vz"], ["v_x", "v_y", "v_z"]):
        ax.plot(t, d[key] * 1000, label=label)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("v [mm/s] (Kamera-KS)")
    ax.set_title("Geschwindigkeitsvorgabe: Translation")
    ax.legend()
    ax.grid(alpha=0.3)

    # Winkelgeschwindigkeit
    ax = fig.add_subplot(2, 3, 5)
    for key, label in zip(["wx", "wy", "wz"], ["ω_x", "ω_y", "ω_z"]):
        ax.plot(t, np.degrees(d[key]), label=label)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("ω [°/s] (Kamera-KS)")
    ax.set_title("Geschwindigkeitsvorgabe: Rotation")
    ax.legend()
    ax.grid(alpha=0.3)

    # Kamerabahn im Raum
    ax = fig.add_subplot(2, 3, 6, projection="3d")
    p = camera_positions(d)
    ax.plot(p[:, 0], p[:, 1], p[:, 2], color=CONTROLLER_COLORS.get(run["controller"], "C0"))
    ax.scatter(*p[0], color="k", s=80, label="Start")
    setup_3d(ax, p)
    ax.set_title("Kamerabahn im Ziel-KS")
    ax.legend()

    fig.tight_layout()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)


# ---------------------------------------------------------------------- Vergleich der Regler
def select_runs(runs, gain):
    """
    :return: (Läufe mit diesem λ und Daten, IBVS zuerst; Startnamen aufsteigend; Reglernamen)
    """
    selected = sorted((r for r in runs if math.isclose(r["gain"], gain) and r["data"]),
                      key=lambda r: r["controller"])
    starts = sorted({r["start"] for r in selected}, key=start_number)
    return selected, starts, sorted({r["controller"] for r in selected})


def plot_trajectories(runs, gain, out_dir):
    """Kamerabahnen und Bildtrajektorien aller Starts, Regler übereinander, bei einem λ."""
    selected, starts, controllers = select_runs(runs, gain)
    if not starts:
        return []
    cols = 4
    rows = math.ceil(len(starts) / cols)
    os.makedirs(out_dir, exist_ok=True)

    # Kamerabahn im Raum
    fig = plt.figure(figsize=(4.4 * cols, 5.2 * rows))
    fig.suptitle(f"Kamerabahn im Ziel-KS, λ = {gain:g}")
    for k, start in enumerate(starts):
        ax = fig.add_subplot(rows, cols, k + 1, projection="3d")
        points = []
        for run in [r for r in selected if r["start"] == start]:
            p = camera_positions(run["data"])
            points.append(p)
            ax.plot(p[:, 0], p[:, 1], p[:, 2], **CONTROLLER_STYLES[run["controller"]])
            ax.scatter(*p[0], color="k", s=80)
        setup_3d(ax, np.vstack(points))
        ax.set_title(start_label(start))
    controller_legend(fig, controllers)
    paths = [save_figure(fig, out_dir, f"trajektorien_3d_gain{gain:.2f}.png",
                         row_gap=7.0, bottom=0.12)]

    # Bildmerkmale
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 4.2 * rows), squeeze=False)
    fig.suptitle(
        f"Trajektorie der Tafelecken im Bild (● Start, rosa: Soll), λ = {gain:g}")
    for k, start in enumerate(starts):
        ax = axes.flat[k]
        start_runs = [r for r in selected if r["start"] == start]
        draw_image_frame(ax, desired_corners(start_runs[0]["data"]))
        for run in start_runs:
            c = corners(run["data"])
            for i in range(4):
                ax.plot(c[:, i, 0], c[:, i, 1], **CONTROLLER_STYLES[run["controller"]])
                ax.plot(c[0, i, 0], c[0, i, 1], "o", color="k")
        ax.set_title(start_label(start))
    for ax in axes.flat[len(starts):]:
        ax.axis("off")
    controller_legend(fig, controllers)
    paths.append(save_figure(fig, out_dir, f"trajektorien_bild_gain{gain:.2f}.png"))
    return paths


def plot_start_comparison(summary, gain, out_dir):
    """Balken pro Startkonfiguration: Zeit, Endfehler, Bahnlänge, Abstand zum Bildrand."""
    rows = [r for r in summary if math.isclose(r["gain"], gain) and "success" in r]
    if not rows:
        return None
    starts = sorted({r["start"] for r in rows}, key=start_number)
    controllers = sorted({r["controller"] for r in rows})
    width = 0.8 / len(controllers)
    panels = [("t_conv", "Konvergenzzeit [s]", ".1f"),
              ("final_err_mm", "Endfehler Position [mm]", ".1f"),
              ("path_ratio", "Bahn / Luftlinie (1 = Gerade)", ".1f"),
              ("min_border_px", "Tafel: Abstand zum Bildrand [px]", ".0f")]

    fig, axes = plt.subplots(2, 2, figsize=(17, 9.5))
    fig.suptitle(f"Vergleich IBVS / PBVS auf den Startkonfigurationen, λ = {gain:g}")
    for ax, (key, title, fmt) in zip(axes.flat, panels):
        for k, controller in enumerate(controllers):
            for x, start in enumerate(starts):
                match = [r for r in rows if r["controller"] == controller and r["start"] == start]
                if not match:
                    continue
                position = x + (k - (len(controllers) - 1) / 2) * width
                if match[0]["success"]:
                    bar = ax.bar(position, match[0][key], width,
                                 color=CONTROLLER_COLORS[controller])
                    ax.bar_label(bar, labels=[format(match[0][key], fmt)], fontsize=14)
                else:
                    # ohne Erfolg wäre der Zahlenwert nicht vergleichbar
                    ax.text(position, 0, "✗ Abbruch", rotation=90, ha="center", va="bottom",
                            color=CONTROLLER_COLORS[controller], fontsize=17, fontweight="bold")
        ax.set_xticks(range(len(starts)), [s.split("_")[0] for s in starts])
        ax.set_title(title)
        ax.margins(y=0.15)
        ax.grid(alpha=0.3, axis="y")
    controller_legend(fig, controllers)
    return save_figure(fig, out_dir, f"vergleich_starts_gain{gain:.2f}.png")


def plot_errors_over_time(runs, gain, out_dir):
    """Echter Positions- und Orientierungsfehler über der Zeit, Regler übereinander."""
    selected, starts, controllers = select_runs(runs, gain)
    if not starts:
        return []
    cols = 4
    rows = math.ceil(len(starts) / cols)
    panels = [("position", "gt_et", 1000.0, "Positionsfehler [mm]", "log"),
              ("orientierung", "gt_er", 180.0 / math.pi, "Orientierungsfehler [°]", "linear")]
    paths = []
    for name, key, scale, label, y_scale in panels:
        fig, axes = plt.subplots(rows, cols, figsize=(4.4 * cols, 4.3 * rows), squeeze=False)
        fig.suptitle(f"{label.split(' [')[0]} (echt) über der Zeit, λ = {gain:g}")
        for k, start in enumerate(starts):
            ax = axes.flat[k]
            for run in [r for r in selected if r["start"] == start]:
                d = run["data"]
                ax.plot(d["t_run"], d[key] * scale, **CONTROLLER_STYLES[run["controller"]])
            ax.set_yscale(y_scale)
            ax.set_xlabel("t [s]")
            if k % cols == 0:
                ax.set_ylabel(label)
            ax.set_title(start_label(start))
            ax.grid(alpha=0.3, which="both")
        for ax in axes.flat[len(starts):]:
            ax.axis("off")
        controller_legend(fig, controllers)
        paths.append(save_figure(fig, out_dir, f"vergleich_fehler_{name}_gain{gain:.2f}.png"))
    return paths


# ---------------------------------------------------------------------- Einfluss von λ
def plot_gain_study(runs, summary, out_dir, example_start="S3_combined"):
    """
    Einfluss von λ, beide Regler in denselben Achsen.
    Dünne Linien: einzelne Starts. Dicke Linien: Mittel über die Starts, die bei allen
    Reglern und allen λ erfolgreich waren (nur so ist das Mittel vergleichbar).
    """
    rows = [r for r in summary if "success" in r]
    if not rows:
        return None
    controllers = sorted({r["controller"] for r in rows})
    gains = sorted({r["gain"] for r in rows})
    starts = sorted({r["start"] for r in rows}, key=start_number)
    table = {(r["controller"], r["start"], r["gain"]): r for r in rows}

    def succeeded(controller, start, g):
        return (controller, start, g) in table and table[controller, start, g]["success"]

    common = [s for s in starts if all(succeeded(c, s, g) for c in controllers for g in gains)]
    common_label = ", ".join(s.split("_")[0] for s in common)

    fig, axes = plt.subplots(2, 2, figsize=(15, 11))
    fig.suptitle(f"Einfluss der Verstärkung λ "
                 f"\n(dick: Mittel über {common_label}; dünn: einzelne Starts)")
    panels = [(axes[0, 0], "t_conv", "Konvergenzzeit [s]", "Konvergenzzeit"),
              (axes[0, 1], "final_err_mm", "Endfehler [mm]",
               "Endfehler (Abbruch verschieden)"),
              (axes[1, 1], "max_qdd", "max. q̈ [rad/s²]",
               "Gelenkbeschleunigung")]
    for ax, key, label, title in panels:
        for controller in controllers:
            color = CONTROLLER_COLORS[controller]
            for start in starts:
                values = [table[controller, start, g][key]
                          if succeeded(controller, start, g) else np.nan
                          for g in gains]
                ax.plot(gains, values, color=color, lw=1.2, alpha=0.3)
            if common:
                mean = [np.mean([table[controller, s, g][key] for s in common]) for g in gains]
                ax.plot(gains, mean, marker="o", **CONTROLLER_STYLES[controller])
        ax.set_xlabel("λ [1/s]")
        ax.set_ylabel(label)
        ax.set_title(title)
        ax.set_xscale("log")   # λ über mehr als zwei Größenordnungen
        ax.set_xticks(gains, [f"{g:g}" for g in gains], rotation=45)
        ax.minorticks_off()
        ax.grid(alpha=0.3)

    # Fehlerverlauf eines Beispielstarts
    ax = axes[1, 0]
    # mm, Beschriftungen versetzt, damit sie sich nicht decken
    label_heights = [40.0, 20.0, 10.0, 5.0]
    # nur ein Teil der λ, sonst verdecken sich die Kurven
    shown = [g for g in gains if g in (0.1, 1.0, 2.0, 5.0)] or gains
    for controller in controllers:
        for k, g in enumerate(shown):
            match = [r for r in runs
                     if r["controller"] == controller and r["start"] == example_start
                     and math.isclose(r["gain"], g) and r["data"]]
            if not match:
                continue
            t = match[0]["data"]["t_run"]
            error = match[0]["data"]["gt_et"] * 1000
            ax.plot(t, error, **CONTROLLER_STYLES[controller])
            if controller == controllers[0]:
                height = label_heights[k % len(label_heights)]
                i = int(np.argmin(np.abs(error - height)))
                ax.annotate(f"λ = {g:g}", (t[i], error[i]), fontsize=15,
                            bbox={"fc": "white", "ec": "0.7", "pad": 1.5})
    ax.set_yscale("log")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("Positionsfehler [mm]")
    ax.set_title(f"Fehlerverlauf {start_label(example_start)}")
    ax.grid(alpha=0.3, which="both")

    controller_legend(fig, controllers)
    return save_figure(fig, out_dir, "vergleich_verstaerkung.png")


# ---------------------------------------------------------------------- Robustheit
def plot_robustness(table, out_path):
    """
    Endfehler und Konvergenzzeit pro Störung, beide Regler nebeneinander.

    :param table: Zeilen von robustness.collect (label, controller, success, outcome, ...)
    :param out_path: Zieldatei
    """
    labels = list(dict.fromkeys(row["label"] for row in table))
    controllers = sorted({row["controller"] for row in table})
    height = 0.8 / len(controllers)

    fig, axes = plt.subplots(1, 2, figsize=(16, 0.75 * len(labels) + 2), sharey=True)
    fig.suptitle("Robustheit: gleiche Startpose und λ, mit Störungen im Kamerabild")
    panels = [("final_err_mm", "Endfehler Position [mm]"),
              ("t_conv", "Konvergenzzeit [s]")]
    for ax, (key, title) in zip(axes, panels):
        for row in table:
            k = controllers.index(row["controller"])
            position = labels.index(row["label"]) + (k - (len(controllers) - 1) / 2) * height
            color = CONTROLLER_COLORS[row["controller"]]
            if row["success"]:
                bar = ax.barh(position, row[key], height, color=color)
                ax.bar_label(bar, labels=[format(row[key], ".1f")], fontsize=15, padding=3)
            else:
                ax.text(0, position, f" ✗ {row['outcome']}", va="center", color=color, fontsize=15,
                        fontweight="bold")
        ax.set_title(title)
        ax.margins(x=0.15)
        ax.grid(alpha=0.3, axis="x")
    axes[0].set_yticks(range(len(labels)), labels)
    axes[0].invert_yaxis()
    controller_legend(fig, controllers)
    fig.tight_layout(rect=(0, 0.07, 1, 0.96))
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)


# ---------------------------------------------------------------------- Rechenzeit
def plot_timing(detectors, compute_times, frame_period_ms, out_path):
    """
    Links die Zeit pro Verarbeitungsschritt je Detektor, rechts die Rechenzeit im Regelkreis.

    :param detectors: Zeilen von timing.detector_benchmark
    :param compute_times: dict Regler -> Rechenzeit jedes Bilds [ms]
    :param frame_period_ms: Abstand zweier Kamerabilder [ms]
    :param out_path: Zieldatei
    """
    fig, (ax, ax_loop) = plt.subplots(1, 2, figsize=(16, 7.5))
    fig.suptitle("Rechenzeit pro Kamerabild")

    labels = [row["detector"] for row in detectors]
    bottom = np.zeros(len(detectors))
    for key, label, color in [("detect_ms", "Merkmale", "0.35"), ("match_ms", "Matching", "0.6"),
                              ("pose_ms", "Pose (RANSAC + LM)", "0.8")]:
        values = np.array([row[key] for row in detectors])
        ax.bar(labels, values, bottom=bottom, color=color, label=label)
        bottom += values
    for i, row in enumerate(detectors):
        text = (f"{row['total_ms']:.0f} ms\n{row['usable_frames']}/{row['frames']} Bilder\n"
                f"{row['error_mm']:.1f} mm")
        ax.text(i, bottom[i], text, ha="center", va="bottom", fontsize=15, zorder=3,
                bbox={"fc": "white", "ec": "none", "pad": 1})
    ax.axhline(frame_period_ms, color="#c2185b", ls="--", label="Bildabstand (30 Hz)")
    ax.set_ylim(0, max(bottom.max(), frame_period_ms) * 1.75)
    ax.set_ylabel("Zeit [ms]")
    ax.set_title("Vergleich der Detektoren")
    ax.legend(fontsize=15)

    upper = max(np.percentile(times, 99.5) for times in compute_times.values())
    bins = np.linspace(0, upper, 60)
    for controller, times in compute_times.items():
        ax_loop.hist(times, bins=bins, histtype="step", lw=3,
                     color=CONTROLLER_COLORS[controller], label=controller.upper())
    ax_loop.axvline(frame_period_ms, color="#c2185b", ls="--", label="Bildabstand (30 Hz)")
    ax_loop.set_xlabel("Rechenzeit [ms]")
    ax_loop.set_ylabel("Anzahl Bilder")
    ax_loop.set_title("Im Regelkreis, alle Läufe")
    ax_loop.legend(fontsize=15)

    fig.tight_layout()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
