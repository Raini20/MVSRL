"""Diagramme der Evaluierung (ohne ROS, braucht matplotlib).

    plot_run          ein Durchlauf: Fehler, Merkmalsfehler, Bildmerkmale, v, ω, 3D-Bahn
    plot_trajectories alle Startkonfigurationen: Kamerabahn im Raum und Merkmale im Bild,
                      Regler im Vergleich bei gleichem λ
    plot_gain_study   Einfluss von λ: Konvergenzzeit, Endfehler, Fehlerverlauf, Ruck
"""

import math
import os

import matplotlib

matplotlib.use("Agg")  # ohne Anzeige, nur Dateien

import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from vs_common.metrics import (camera_positions, corners, desired_corners,  # noqa: E402
                               image_height, image_width)

# --- PARAMETER ---
desired_mm = (0.0, 0.0, 300.0)       # Sollposition der Kamera im Ziel-KS (Ursprung Tafelmitte, z nach oben)
dpi = 130

CONTROLLER_COLORS = {"pbvs": "#2a6fdb", "ibvs": "#e0782b"}
CORNER_COLORS = ["#d62728", "#2ca02c", "#1f77b4", "#9467bd"]
DESIRED_COLOR = "#c2185b"


def start_label(start):
    """S3_combined -> S3 combined"""
    return start.replace("_", " ", 1)


def draw_image_frame(ax, desired):
    ax.plot([0, image_width, image_width, 0, 0], [0, 0, image_height, image_height, 0], color="0.4", lw=1)
    closed = np.vstack([desired, desired[:1]])
    ax.plot(closed[:, 0], closed[:, 1], color=DESIRED_COLOR, lw=1.2, ls="--", label="Soll")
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
    ax.scatter(*desired_mm, color=DESIRED_COLOR, marker="*", s=80, label="Soll")
    all_points = np.vstack([points, [desired_mm]])
    center = (all_points.min(axis=0) + all_points.max(axis=0)) / 2
    half = max(np.max(all_points.max(axis=0) - all_points.min(axis=0)), min_span) / 2 * 1.1
    ax.set_xlim(center[0] - half, center[0] + half)
    ax.set_ylim(center[1] - half, center[1] + half)
    ax.set_zlim(center[2] - half, center[2] + half)
    ax.set_box_aspect((1, 1, 1))
    ax.set_xlabel("x [mm]")
    ax.set_ylabel("y [mm]")
    ax.set_zlabel("z [mm]")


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
    fig = plt.figure(figsize=(15, 8.5))
    fig.suptitle(run_title(run, metrics), fontsize=13)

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
    ax.set_title("Fehler der Bildmerkmale (mittlerer Eckenabstand)")
    ax.grid(alpha=0.3, which="both")

    # Bildmerkmale in der Bildebene
    ax = fig.add_subplot(2, 3, 3)
    c = corners(d)
    draw_image_frame(ax, desired_corners(d))
    for i in range(4):
        ax.plot(c[:, i, 0], c[:, i, 1], color=CORNER_COLORS[i], lw=1.2)
        ax.plot(c[0, i, 0], c[0, i, 1], "o", color=CORNER_COLORS[i], ms=4)
    ax.set_title("Trajektorie der Tafelecken im Bild (● Start)")

    # Translationsgeschwindigkeit
    ax = fig.add_subplot(2, 3, 4)
    for key, label in zip(["vx", "vy", "vz"], ["v_x", "v_y", "v_z"]):
        ax.plot(t, d[key] * 1000, label=label)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("v [mm/s] (Kamera-KS)")
    ax.set_title("Geschwindigkeitsvorgabe: Translation")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)

    # Winkelgeschwindigkeit
    ax = fig.add_subplot(2, 3, 5)
    for key, label in zip(["wx", "wy", "wz"], ["ω_x", "ω_y", "ω_z"]):
        ax.plot(t, np.degrees(d[key]), label=label)
    ax.set_xlabel("t [s]")
    ax.set_ylabel("ω [°/s] (Kamera-KS)")
    ax.set_title("Geschwindigkeitsvorgabe: Rotation")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)

    # Kamerabahn im Raum
    ax = fig.add_subplot(2, 3, 6, projection="3d")
    p = camera_positions(d)
    ax.plot(p[:, 0], p[:, 1], p[:, 2], color=CONTROLLER_COLORS.get(run["controller"], "C0"))
    ax.scatter(*p[0], color="k", s=15, label="Start")
    setup_3d(ax, p)
    ax.set_title("Kamerabahn im Ziel-KS (Tafelmitte, z oben)")
    ax.legend(fontsize=8)

    fig.tight_layout()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)


# ---------------------------------------------------------------------- Vergleich der Regler
def plot_trajectories(runs, gain, out_dir):
    """Kamerabahnen und Bildtrajektorien aller Starts, Regler übereinander, bei einem λ."""
    selected = [r for r in runs if math.isclose(r["gain"], gain) and r["data"]]
    starts = sorted({r["start"] for r in selected}, key=lambda s: int(s.split("_")[0][1:]))
    if not starts:
        return []
    cols = 4
    rows = math.ceil(len(starts) / cols)
    paths = []
    os.makedirs(out_dir, exist_ok=True)

    # Kamerabahn im Raum
    fig = plt.figure(figsize=(4.2 * cols, 4.2 * rows))
    fig.suptitle(f"Kamerabahn im Ziel-KS, λ = {gain:g}", fontsize=13)
    for k, start in enumerate(starts):
        ax = fig.add_subplot(rows, cols, k + 1, projection="3d")
        points = []
        for run in [r for r in selected if r["start"] == start]:
            p = camera_positions(run["data"])
            points.append(p)
            ax.plot(p[:, 0], p[:, 1], p[:, 2], color=CONTROLLER_COLORS.get(run["controller"]),
                    label=run["controller"].upper())
            ax.scatter(*p[0], color="k", s=10)
        setup_3d(ax, np.vstack(points))
        ax.set_title(start_label(start), fontsize=10)
        ax.legend(fontsize=7)
    fig.tight_layout()
    path = os.path.join(out_dir, f"trajektorien_3d_gain{gain:.2f}.png")
    fig.savefig(path, dpi=dpi)
    plt.close(fig)
    paths.append(path)

    # Bildmerkmale
    fig, axes = plt.subplots(rows, cols, figsize=(4.4 * cols, 3.6 * rows), squeeze=False)
    fig.suptitle(f"Trajektorie der Tafelecken im Bild, λ = {gain:g}", fontsize=13)
    for k, start in enumerate(starts):
        ax = axes.flat[k]
        first = True
        for run in [r for r in selected if r["start"] == start]:
            d = run["data"]
            if first:
                draw_image_frame(ax, desired_corners(d))
                first = False
            c = corners(d)
            for i in range(4):
                ax.plot(c[:, i, 0], c[:, i, 1], color=CONTROLLER_COLORS.get(run["controller"]), lw=1,
                        label=run["controller"].upper() if i == 0 else None)
                ax.plot(c[0, i, 0], c[0, i, 1], "o", color="k", ms=2.5)
        ax.set_title(start_label(start), fontsize=10)
        ax.legend(fontsize=7, loc="lower right")
    for ax in axes.flat[len(starts):]:
        ax.axis("off")
    fig.tight_layout()
    path = os.path.join(out_dir, f"trajektorien_bild_gain{gain:.2f}.png")
    fig.savefig(path, dpi=dpi)
    plt.close(fig)
    paths.append(path)
    return paths


# ---------------------------------------------------------------------- Einfluss von λ
def plot_gain_study(runs, summary, controller, out_dir, example_start="S3_combined"):
    rows = [r for r in summary if r["controller"] == controller]
    if not rows:
        return None
    gains = sorted({r["gain"] for r in rows})
    starts = sorted({r["start"] for r in rows}, key=lambda s: int(s.split("_")[0][1:]))
    cmap = plt.get_cmap("viridis")

    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle(f"{controller.upper()}: Einfluss der Verstärkung λ", fontsize=13)

    def by_start(key, scale=1.0):
        ax_values = {}
        for start in starts:
            values = []
            for g in gains:
                match = [r for r in rows if r["start"] == start and math.isclose(r["gain"], g)]
                ok = match and match[0]["success"]
                values.append(match[0][key] * scale if ok else np.nan)
            ax_values[start] = values
        return ax_values

    # Konvergenzzeit
    ax = axes[0, 0]
    for k, (start, values) in enumerate(by_start("t_conv").items()):
        ax.plot(gains, values, "o-", color=cmap(k / max(len(starts) - 1, 1)), label=start.split("_")[0])
    ax.set_xlabel("λ [1/s]")
    ax.set_ylabel("Konvergenzzeit [s]")
    ax.set_title("Konvergenzzeit (nur erfolgreiche Durchläufe)")
    ax.legend(fontsize=8, ncol=2)
    ax.grid(alpha=0.3)

    # Endfehler
    ax = axes[0, 1]
    for k, (start, values) in enumerate(by_start("final_err_mm").items()):
        ax.plot(gains, values, "o-", color=cmap(k / max(len(starts) - 1, 1)), label=start.split("_")[0])
    ax.set_xlabel("λ [1/s]")
    ax.set_ylabel("Positionsfehler in der Endlage [mm]")
    ax.set_title("Endfehler (echt)")
    ax.grid(alpha=0.3)

    # Fehlerverlauf eines Beispielstarts
    ax = axes[1, 0]
    for k, g in enumerate(gains):
        match = [r for r in runs if r["controller"] == controller and r["start"] == example_start
                 and math.isclose(r["gain"], g) and r["data"]]
        if match:
            d = match[0]["data"]
            ax.plot(d["t_run"], d["gt_et"] * 1000, color=cmap(k / max(len(gains) - 1, 1)), label=f"λ = {g:g}")
    ax.set_yscale("log")
    ax.set_xlabel("t [s]")
    ax.set_ylabel("Positionsfehler echt [mm]")
    ax.set_title(f"Fehlerverlauf {start_label(example_start)} (logarithmisch: Gerade = exponentiell)")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, which="both")

    # Ruhe der Bewegung: größte Gelenkbeschleunigung
    ax = axes[1, 1]
    for k, (start, values) in enumerate(by_start("max_qdd").items()):
        ax.plot(gains, values, "o-", color=cmap(k / max(len(starts) - 1, 1)), label=start.split("_")[0])
    ax.set_xlabel("λ [1/s]")
    ax.set_ylabel("max. Gelenkbeschleunigung [rad/s²]")
    ax.set_title("Bewegungsverhalten (Sprünge in q̇)")
    ax.grid(alpha=0.3)

    fig.tight_layout()
    path = os.path.join(out_dir, f"verstaerkung_{controller}.png")
    fig.savefig(path, dpi=dpi)
    plt.close(fig)
    return path
