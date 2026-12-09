import cv2
import numpy as np

# --- IBVS: REGELFEHLER UND GESCHWINDIGKEIT ---
# Wie compute_velocity in HÜ3 (visual_servoing.py), aber in m und m/s statt mm.
# Bildkoordinaten sind normiert: x = X/Z, y = Y/Z im Kamera-KS (z = Blickrichtung,
# x = rechts, y = unten). Sie haben keine Einheit.

# --- PARAMETER ---
max_translation_speed = 0.05     # m/s, wie bei PBVS
max_rotation_speed = 0.3         # rad/s, wie bei PBVS


def to_normalized(image_points, camera_matrix, dist_coeffs):
    """
    Rechnet Pixel in normierte Bildkoordinaten um und entfernt dabei die Verzeichnung.
    :param image_points: Bildpunkte (N, 2) in Pixel
    :param camera_matrix: Kameramatrix K (3x3)
    :param dist_coeffs: Verzeichnungskoeffizienten
    :return: normierte Punkte (N, 2), x = X/Z und y = Y/Z, ohne Einheit
    """
    points = np.float32(image_points).reshape(-1, 1, 2)
    return cv2.undistortPoints(points, camera_matrix, dist_coeffs).reshape(-1, 2)


def inlier_correspondences(pose, reference):
    """
    Sammelt für die Inlier einer Pose die Bildpunkte, die Sollpunkte und die 3D-Punkte.
    Das Referenzbild zeigt die Tafel in der Sollpose: Die Pixelposition eines Referenz-
    merkmals ist also seine Sollposition s*.
    :param pose: Rückgabe von estimate_pose (zuverlässige Pose)
    :param reference: Rückgabe von reference.create_reference
    :return: image_points (N, 2) in Pixel (Kamerabild), desired_points (N, 2) in Pixel
             (Referenzbild), object_points (N, 3) in mm (Objekt-KS)
    """
    matches = [pose["matches"][i] for i in pose["inlier_indices"]]
    image_points = np.float32([pose["keypoints_scene"][m.trainIdx].pt for m in matches])
    desired_points = np.float32([reference["keypoints"][m.queryIdx].pt for m in matches])
    object_points = np.float32([reference["object_points"][m.queryIdx] for m in matches])
    return image_points, desired_points, object_points


def point_depths(object_points, rvec, tvec):
    """
    Tiefe der Punkte im Kamera-KS: z-Komponente von P_kamera = R · P_objekt + t.
    :param object_points: 3D-Punkte (N, 3) in mm im Objekt-KS
    :param rvec: Rotationsvektor der Pose cTo in rad
    :param tvec: Translation der Pose cTo (3, 1) in mm
    :return: Tiefen (N,) in mm
    """
    R, _ = cv2.Rodrigues(rvec)
    return (R @ object_points.T + tvec).T[:, 2]


def interaction_matrix(xy, z):
    """
    Interaktionsmatrix L (2N x 6) für N Punkte, ṡ = L · v_c.
    Zeilen pro Punkt: erst ẋ, dann ẏ. Spalten: (vx, vy, vz, ωx, ωy, ωz) im Kamera-KS.
    :param xy: normierte Bildpunkte (N, 2), ohne Einheit
    :param z: Tiefe der Punkte im Kamera-KS (N,) in m
    :return: L (2N x 6)
    """
    x, y = xy[:, 0], xy[:, 1]
    L = np.zeros((2 * len(xy), 6))
    L[0::2, 0] = -1 / z
    L[0::2, 2] = x / z
    L[0::2, 3] = x * y
    L[0::2, 4] = -(1 + x ** 2)
    L[0::2, 5] = y
    L[1::2, 1] = -1 / z
    L[1::2, 2] = y / z
    L[1::2, 3] = 1 + y ** 2
    L[1::2, 4] = -x * y
    L[1::2, 5] = -x
    return L


def image_error_px(s, s_desired, camera_matrix):
    """
    Mittlerer Abstand der Bildpunkte zu ihren Sollpositionen in Pixel (zur Anschauung
    und für die Konvergenzprüfung).
    :param s: aktuelle Punkte (N, 2), normiert
    :param s_desired: Sollpunkte (N, 2), normiert
    :param camera_matrix: Kameramatrix K (3x3)
    :return: mittlerer Bildfehler in Pixel
    """
    focal = (camera_matrix[0, 0] + camera_matrix[1, 1]) / 2
    return float(np.mean(np.linalg.norm(s - s_desired, axis=1)) * focal)


def compute_velocity(s, s_desired, z_mm, gain,
                     max_linear=max_translation_speed, max_angular=max_rotation_speed):
    """
    IBVS-Regelgesetz: v_c = -λ · L⁺ · e mit e = s - s*.
    :param s: aktuelle Bildpunkte (N, 2), normiert
    :param s_desired: Bildpunkte der Sollpose (N, 2), normiert
    :param z_mm: Tiefe der Punkte im Kamera-KS aus der aktuellen Pose (N,) in mm
    :param gain: Verstärkung λ in 1/s
    :param max_linear: Grenze für |v| in m/s
    :param max_angular: Grenze für |ω| in rad/s
    :return: v_c = (vx, vy, vz, ωx, ωy, ωz) im Kamera-KS, v in m/s, ω in rad/s, begrenzt
    """
    e = (s - s_desired).reshape(-1)    # (x1, y1, x2, y2, ...), passend zu den Zeilen von L
    L = interaction_matrix(s, z_mm / 1000)    # mm -> m
    v_c = -gain * np.linalg.pinv(L) @ e

    # Begrenzung wie bei PBVS: ein gemeinsamer Faktor, damit die Richtung erhalten bleibt
    factor = min(
        1.0,
        max_linear / max(np.linalg.norm(v_c[:3]), 1e-12),
        max_angular / max(np.linalg.norm(v_c[3:]), 1e-12)
    )
    return factor * v_c
