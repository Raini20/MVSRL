import cv2
import numpy as np

# --- PBVS: REGELFEHLER UND GESCHWINDIGKEIT ---
# Wie simulate_pbvs im Colab (Abschnitt 11). Welt-KS im Colab = Objekt-KS hier.

# --- PARAMETER ---
max_translation_speed = 0.05     # m/s, Standardwert für die ersten Tests am Roboter
max_rotation_speed = 0.3         # rad/s


def camera_pose_in_object(R, t):
    """
    Berechnet die Kamerapose im Objektkoordinatensystem aus der Pose des Objekts in Kamerakoordinaten (cTo).
    :param R: Rotationsmatrix (3x3)
    :param t: Translationsvektor (3,) in mm
    :return: R_wc, t_wc (Kamerapose im Objekt-KS)
    """
    R_wc = R.T
    t_wc = -R.T @ t
    return R_wc, t_wc


def pose_error(R_wc, t_wc, R_target, t_target):
    """
    Berechnet den Posefehler zwischen der aktuellen Kamerapose und der Zielpose.
    :param R_wc: Rotationsmatrix der Istkamera im Objekt-KS (3x3)
    :param t_wc: Position der Istkamera im Objekt-KS (3,) in mm
    :param R_target: Rotationsmatrix der Sollkamera im Objekt-KS (3x3)
    :param t_target: Position der Sollkamera im Objekt-KS (3,) in mm
    :return: translation_error_world (mm, Objekt-KS), rotation_error_camera (θu in rad, Kamera-KS)
    """
    translation_error_world = t_target - t_wc
    R_error = R_wc.T @ R_target
    rotation_error_camera = cv2.Rodrigues(R_error)[0].ravel()  # Rotation in Kamera-Koordinaten
    return translation_error_world, rotation_error_camera


def compute_velocity(R_wc, translation_error_world, rotation_error_camera, gain,
                     max_linear=max_translation_speed, max_angular=max_rotation_speed):
    """
    PBVS-Regelgesetz wie im Colab (simulate_pbvs): P-Regler mit Verstärkung gain.
    Entspricht v_c = -λ · L_p⁻¹ · e_p (Folie 23).
    :param R_wc: Rotationsmatrix der Istkamera im Objekt-KS (3x3)
    :param translation_error_world: Translationsfehler im Objekt-KS (3,) in mm
    :param rotation_error_camera: Rotationsfehler θu im Kamera-KS (3,) in rad
    :param gain: Verstärkung λ in 1/s
    :param max_linear: Grenze für |v| in m/s
    :param max_angular: Grenze für |ω| in rad/s
    :return: v_c = (vx, vy, vz, ωx, ωy, ωz) im Kamera-KS, v in m/s, ω in rad/s, begrenzt
    """
    translation_error_world = translation_error_world / 1000  # mm -> m

    translation_command_camera = R_wc.T @ (gain * translation_error_world)
    rotation_command_camera = gain * rotation_error_camera
    v_c = np.hstack([translation_command_camera, rotation_command_camera])

    # Begrenzung: der ganze Twist wird mit einem gemeinsamen Faktor skaliert, damit
    # die Bewegungsrichtung erhalten bleibt (np.clip pro Komponente würde sie verändern)
    factor = min(
        1.0,
        max_linear / max(np.linalg.norm(v_c[:3]), 1e-12),
        max_angular / max(np.linalg.norm(v_c[3:]), 1e-12)
    )
    v_c = factor * v_c

    return v_c

