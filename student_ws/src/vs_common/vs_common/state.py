import math

from std_msgs.msg import Float64MultiArray, MultiArrayDimension

# --- ZUSTANDS-TOPIC DER REGLER ---
# Gemeinsam für IBVS und PBVS: Jeder Regler veröffentlicht pro verarbeitetem Kamerabild
# eine Nachricht auf /<regler>/state (/pbvs/state, /ibvs/state). Die Aufzeichnung für die
# Evaluierung liest beide mit derselben Funktion.
#
# Nachrichtentyp std_msgs/Float64MultiArray, die Feldnamen stehen kommagetrennt in
# layout.dim[0].label. Fehlende Werte sind NaN (z. B. Fehler und Ecken ohne gültige Pose).
#
#   t                       Zeitstempel des Kamerabilds in Simulationszeit [s]
#   state                   Zustand als Index in STATES, nach diesem Bild
#   pose_valid              1, wenn die Pose zuverlässig war, sonst 0
#   e_tx, e_ty, e_tz        geschätzter Translationsfehler [mm] (PBVS: im Tafel-KS)
#   e_rx, e_ry, e_rz        geschätzter Rotationsfehler θu [rad] (Kamera-KS)
#   vx, vy, vz, wx, wy, wz  gesendete Kamerageschwindigkeit v_c [m/s, rad/s], 0 bei Stopp
#   qd1 ... qd6             gesendete Gelenkgeschwindigkeiten [rad/s], 0 bei Stopp
#   u0, v0 ... u3, v3       Tafelecken im Bild aus der geschätzten Pose [px]
#   u0_des ... v3_des       Tafelecken im Referenzbild (Sollmerkmale) [px]
#   feature_error_px        mittlerer Abstand Ist- zu Soll-Ecke [px]
#   num_matches, num_inliers, compute_ms, sigma_min

STATES = ["WAITING", "IDLE", "SERVOING", "CONVERGED", "STOPPED_LOST", "STOPPED_SAFETY"]

CORNER_FIELDS = [f"{axis}{i}" for i in range(4) for axis in ("u", "v")]

FIELDS = (
    ["t", "state", "pose_valid",
     "e_tx", "e_ty", "e_tz", "e_rx", "e_ry", "e_rz",
     "vx", "vy", "vz", "wx", "wy", "wz"]
    + [f"qd{i}" for i in range(1, 7)]
    + CORNER_FIELDS
    + [f"{name}_des" for name in CORNER_FIELDS]
    + ["feature_error_px", "num_matches", "num_inliers", "compute_ms", "sigma_min"]
)


def corners_to_fields(corners_px, suffix=""):
    """Vier Ecken (4 x 2) in die Felder u0, v0, ... u3, v3 (mit optionaler Endung)."""
    values = {}
    for i, (u, v) in enumerate(corners_px):
        values[f"u{i}{suffix}"] = float(u)
        values[f"v{i}{suffix}"] = float(v)
    return values


def make_state_msg(values):
    """
    Baut die Nachricht aus einem dict. Nicht angegebene Felder werden NaN.

    :param values: dict Feldname -> Zahl, "state" als Name aus STATES oder als Index
    """
    values = dict(values)
    if isinstance(values.get("state"), str):
        values["state"] = STATES.index(values["state"])

    msg = Float64MultiArray()
    msg.layout.dim = [MultiArrayDimension(label=",".join(
        FIELDS), size=len(FIELDS), stride=len(FIELDS))]
    msg.data = [float(values.get(name, math.nan)) for name in FIELDS]
    return msg


def parse_state_msg(msg):
    """Nachricht -> dict Feldname -> Zahl, zusätzlich "state_name"."""
    labels = msg.layout.dim[0].label.split(",")
    values = dict(zip(labels, msg.data))
    state = values.get("state", math.nan)
    values["state_name"] = STATES[int(state)] if not math.isnan(state) else ""
    return values
