"""Kennzahlen der Evaluierung aus den aufgezeichneten Durchläufen (ohne ROS).

Eingabe: CSV-Dateien aus vs_common.experiment, ein Durchlauf pro Datei,
Dateiname <regler>_<start>_gain<λ>.csv, z. B. pbvs_S3_combined_gain0.30.csv.

Kennzahlen pro Durchlauf (Ground Truth = echte Werte aus der Simulation):
    outcome             Endzustand des Reglers (CONVERGED, STOPPED_LOST, STOPPED_SAFETY, ...)
    success             1, wenn der Regler konvergiert ist UND der echte Endfehler innerhalb
                        der Erfolgstoleranz liegt (success_tol_mm, success_tol_deg)
    t_conv              Konvergenzzeit in Simulationszeit [s], NaN ohne Konvergenz
    final_err_mm/deg    echter Positions-/Orientierungsfehler der Kamera in der Endlage
    final_feature_px    verbleibender Fehler der Bildmerkmale (mittlerer Eckenabstand)
    path_mm, straight_mm, path_ratio
                        Länge der Kamerabahn, Luftlinie Start-Ende, Verhältnis (1 = Gerade)
    max_dev_mm          größter Abstand der Bahn von der Geraden Start-Ende
    min_border_px       kleinster Abstand einer Tafelecke zum Bildrand (Sichtbarkeit)
    lost_frames         Bilder ohne zuverlässige Pose
    max_v, max_w        größte Kamerageschwindigkeit [m/s], [rad/s]
    max_qd, max_qdd     größte Gelenkgeschwindigkeit [rad/s], -beschleunigung [rad/s²]
    compute_ms_mean/max Rechenzeit pro Bild
"""

import csv
import math
import os
import re

import numpy as np

# --- PARAMETER ---
success_tol_mm = 5.0          # Erfolg: echter Positionsfehler in der Endlage kleiner als
success_tol_deg = 1.0         # Erfolg: echter Orientierungsfehler in der Endlage kleiner als
image_width = 640             # Kamerabild der Simulation
image_height = 480

FILENAME = re.compile(r"^(?P<controller>[a-z]+)_(?P<start>S\d+_.+)_gain(?P<gain>[\d.]+)\.csv$")

STATE_NAMES = ["WAITING", "IDLE", "SERVOING", "CONVERGED", "STOPPED_LOST", "STOPPED_SAFETY"]

SUMMARY_FIELDS = [
    "controller", "start", "gain", "outcome", "success", "t_conv", "frames",
    "final_err_mm", "final_err_deg", "final_feature_px",
    "path_mm", "straight_mm", "path_ratio", "max_dev_mm", "min_border_px", "lost_frames",
    "max_v", "max_w", "max_qd", "max_qdd", "compute_ms_mean", "compute_ms_max",
]


def load_run(path):
    """Liest eine CSV-Datei: dict Spaltenname -> np.array, Regler, Start und λ aus dem Namen."""
    match = FILENAME.match(os.path.basename(path))
    if match is None:
        raise ValueError(f"Unbekannter Dateiname: {path}")
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    data = {key: np.array([float(r[key]) for r in rows]) for key in (rows[0] if rows else [])}
    return {
        "controller": match["controller"],
        "start": match["start"],
        "gain": float(match["gain"]),
        "path": path,
        "data": data,
    }


def corners(data):
    """Ist-Ecken im Bild: Array (N, 4, 2)."""
    return np.stack([np.c_[data[f"u{i}"], data[f"v{i}"]] for i in range(4)], axis=1)


def desired_corners(data):
    """Soll-Ecken im Bild: Array (4, 2)."""
    return np.array([[data[f"u{i}_des"][0], data[f"v{i}_des"][0]] for i in range(4)])


def camera_positions(data):
    """Echte Kameraposition im Tafel-KS in mm: Array (N, 3)."""
    return np.c_[data["gt_x"], data["gt_y"], data["gt_z"]] * 1000.0


def compute_metrics(run):
    """Kennzahlen eines Durchlaufs als dict (Felder wie SUMMARY_FIELDS)."""
    d = run["data"]
    result = {"controller": run["controller"], "start": run["start"], "gain": run["gain"]}

    if not d or len(d["t_run"]) == 0:
        result.update(outcome="NO_DATA", success=0, frames=0)
        return result

    last_state = int(d["state"][-1])
    outcome = STATE_NAMES[last_state] if last_state < len(STATE_NAMES) else "UNKNOWN"
    if outcome == "SERVOING":
        outcome = "TIMEOUT"   # Aufzeichnung endete ohne Endzustand

    final_mm = d["gt_et"][-1] * 1000.0
    final_deg = math.degrees(d["gt_er"][-1])
    converged = outcome == "CONVERGED"

    # Kamerabahn
    p = camera_positions(d)
    path_mm = float(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)))
    line = p[-1] - p[0]
    straight_mm = float(np.linalg.norm(line))
    if straight_mm > 1e-9:
        direction = line / straight_mm
        offsets = p - p[0]
        deviation = np.linalg.norm(offsets - np.outer(offsets @ direction, direction), axis=1)
        max_dev_mm = float(np.max(deviation))
    else:
        max_dev_mm = 0.0

    # Sichtbarkeit: Abstand der Ecken zum Bildrand (nur Bilder mit gültiger Pose)
    c = corners(d)[d["pose_valid"] > 0.5]
    if len(c):
        border = np.minimum.reduce([c[..., 0], image_width - c[..., 0],
                                   c[..., 1], image_height - c[..., 1]])
        min_border_px = float(np.min(border))
    else:
        min_border_px = math.nan

    # Geschwindigkeiten und Gelenkbeschleunigung
    v = np.linalg.norm(np.c_[d["vx"], d["vy"], d["vz"]], axis=1)
    w = np.linalg.norm(np.c_[d["wx"], d["wy"], d["wz"]], axis=1)
    qd = np.column_stack([d[f"qd{i}"] for i in range(1, 7)])
    dt = np.diff(d["t"])
    if len(dt) and np.all(dt > 0):
        max_qdd = float(np.max(np.abs(np.diff(qd, axis=0)) / dt[:, None]))
    else:
        max_qdd = math.nan

    result.update(
        outcome=outcome,
        success=int(converged and final_mm < success_tol_mm and final_deg < success_tol_deg),
        t_conv=float(d["t_run"][-1]) if converged else math.nan,
        frames=len(d["t_run"]),
        final_err_mm=final_mm,
        final_err_deg=final_deg,
        final_feature_px=float(d["feature_error_px"][-1]),
        path_mm=path_mm,
        straight_mm=straight_mm,
        path_ratio=path_mm / straight_mm if straight_mm > 1e-9 else math.nan,
        max_dev_mm=max_dev_mm,
        min_border_px=min_border_px,
        lost_frames=int(np.sum(d["pose_valid"] < 0.5)),
        max_v=float(np.max(v)),
        max_w=float(np.max(w)),
        max_qd=float(np.max(np.abs(qd))),
        max_qdd=max_qdd,
        compute_ms_mean=float(np.mean(d["compute_ms"])),
        compute_ms_max=float(np.max(d["compute_ms"])),
    )
    return result


def load_runs(runs_dir):
    """Alle Durchläufe eines Ordners, sortiert nach Regler, Start, λ."""
    runs = [load_run(os.path.join(runs_dir, name))
            for name in os.listdir(runs_dir) if FILENAME.match(name)]
    return sorted(runs, key=lambda r: (r["controller"], r["start"], r["gain"]))


def aggregate(summary):
    """
    Zusammenfassung pro Regler und λ über alle Startkonfigurationen.

    Mittelwerte über alle Durchläufe; Konvergenzzeit und Endfehler nur über erfolgreiche.
    """
    groups = {}
    for row in summary:
        groups.setdefault((row["controller"], row["gain"]), []).append(row)

    result = []
    for (controller, gain), rows in sorted(groups.items()):
        ok = [r for r in rows if r["success"]]

        def mean(key, subset):
            values = [r[key] for r in subset if key in r and not math.isnan(r[key])]
            return float(np.mean(values)) if values else math.nan

        result.append({
            "controller": controller,
            "gain": gain,
            "runs": len(rows),
            "success_rate": len(ok) / len(rows),
            "failed_starts": " ".join(r["start"].split("_")[0] for r in rows if not r["success"]),
            "t_conv_mean": mean("t_conv", ok),
            "final_err_mm_mean": mean("final_err_mm", ok),
            "final_err_deg_mean": mean("final_err_deg", ok),
            "final_feature_px_mean": mean("final_feature_px", ok),
            "path_ratio_mean": mean("path_ratio", rows),
            "min_border_px": min((r["min_border_px"] for r in rows if "min_border_px" in r),
                                 default=math.nan),
            "max_qdd": max((r["max_qdd"] for r in rows if "max_qdd" in r), default=math.nan),
        })
    return result


def write_csv(path, rows, fields=None):
    fields = fields or list(rows[0].keys())
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: (f"{v:.4g}" if isinstance(v, float) else v)
                            for k, v in row.items()})


def format_table(rows, columns):
    """Einfache Texttabelle für das Terminal. columns: Liste (Schlüssel, Überschrift, Format)."""
    def cell(row, key, fmt):
        value = row.get(key, "")
        return format(value, fmt) if isinstance(value, (int, float)) and fmt else str(value)

    table = [[title for _, title, _ in columns]]
    table += [[cell(row, key, fmt) for key, _, fmt in columns] for row in rows]
    widths = [max(len(line[i]) for line in table) for i in range(len(columns))]
    return "\n".join("  ".join(text.rjust(w) for text, w in zip(line, widths)) for line in table)
