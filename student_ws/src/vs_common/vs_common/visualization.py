import cv2
import numpy as np

from vs_common.reference import object_height_mm, object_width_mm

# --- VISUALISIERUNG ---
# Zeichnet pro Frame den Istzustand, den Sollzustand und die berechnete Bewegung ins Bild.
# Text und Linien sind für das 640 x 480-Bild der Simulationskamera skaliert.


# --- PARAMETER ---
axis_length_mm = 50.0              # Länge der Objektachsen im Bild, wie in HÜ2
arrow_scale = 1000.0               # Pfeillänge in Pixel pro m/s: 0,1 m/s = 100 px

# Farben in BGR
color_inlier = (0, 255, 0)         # grün: verwendete Merkmale
color_current = (0, 255, 0)        # grün: Istzustand
color_desired = (255, 0, 255)      # magenta: Sollzustand
color_arrow = (0, 0, 255)          # rot: Bewegung (vx, vy)
color_invalid = (0, 0, 255)        # rot: Hinweis bei ungültigen Frames
color_outlier = (0, 165, 255)      # orange: Matches, die RANSAC verworfen hat

# Die vier Tafelecken in mm (Z = 0), gleiche Reihenfolge wie beim Anklicken:
# oben links, oben rechts, unten rechts, unten links
corners_3d = np.float32([
    [0, 0, 0],
    [object_width_mm, 0, 0],
    [object_width_mm, object_height_mm, 0],
    [0, object_height_mm, 0]
])


def put_text_lines(image, lines, origin=(10, 22), line_height=20, color=(255, 255, 255)):
    """
    Schreibt mehrere Textzeilen links oben ins Bild, in der Textfarbe mit schwarzem Rand.
    cv2.putText kann nur ASCII darstellen: keine Umlaute, kein ω oder θ.
    """
    x, y = origin

    for line in lines:
        cv2.putText(image, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(image, line, (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
        y += line_height


def draw_state(
    frame,
    pose,
    reference,
    camera_matrix,
    dist_coeffs,
    translation_error_world,
    rotation_error_camera,
    velocity,
    frame_index
):
    """
    Zeichnet Merkmale, Ist- und Sollzustand sowie die berechnete Bewegung in einen Frame.

    :param frame: Videoframe (BGR), wird nicht verändert
    :param pose: Rückgabe von estimate_pose (zuverlässige Pose)
    :param reference: Rückgabe von create_reference
    :param camera_matrix: Kameramatrix K
    :param dist_coeffs: Verzeichnungskoeffizienten
    :param translation_error_world: Translationsfehler in mm
    :param rotation_error_camera: Rotationsfehler θu in rad
    :param velocity: v_c = (vx, vy, vz, ωx, ωy, ωz) in m/s und rad/s
    :param frame_index: Framenummer im Video
    :return: gezeichnetes Bild
    """
    image = frame.copy()

    # --- VERWENDETE MERKMALE: INLIER ---
    for i in pose["inlier_indices"]:
        match = pose["matches"][i]
        point = pose["keypoints_scene"][match.trainIdx].pt
        center = tuple(np.round(point).astype(int))

        cv2.circle(image, center, 3, color_inlier, -1)

    # --- SOLLZUSTAND: UMRISS AUS DEM REFERENZBILD ---
    # Dort liegt der Deckel im Bild, wenn die Kamera am Ziel ist
    corners_desired = reference["corners_px"].astype(np.int32)

    cv2.polylines(image, [corners_desired.reshape(-1, 1, 2)], True, color_desired, 2)

    # --- ISTZUSTAND: UMRISS AUS DER GESCHÄTZTEN POSE ---
    projected, _ = cv2.projectPoints(
        corners_3d,
        pose["rvec"],
        pose["tvec"],
        camera_matrix,
        dist_coeffs
    )

    corners_current = projected.reshape(-1, 2).astype(np.int32)

    cv2.polylines(image, [corners_current.reshape(-1, 1, 2)], True, color_current, 2)

    # Linien von jeder Ist-Ecke zur zugehörigen Soll-Ecke
    for current, desired in zip(corners_current, corners_desired):
        cv2.line(image, tuple(map(int, current)), tuple(map(int, desired)), color_desired, 1)

    # Objektachsen: X rot, Y grün, Z blau
    cv2.drawFrameAxes(
        image,
        camera_matrix,
        dist_coeffs,
        pose["rvec"],
        pose["tvec"],
        axis_length_mm,
        2
    )

    # --- BEWEGUNG: PFEIL FÜR (vx, vy) AB DER BILDMITTE ---
    # Kamera-x zeigt nach rechts und Kamera-y nach unten, wie die Bildachsen
    height, width = image.shape[:2]
    start = (width // 2, height // 2)
    end = (
        int(start[0] + arrow_scale * velocity[0]),
        int(start[1] + arrow_scale * velocity[1])
    )

    cv2.arrowedLine(image, start, end, color_arrow, 2, tipLength=0.2)

    # --- TEXT ---
    v = velocity[:3]
    w = velocity[3:]

    put_text_lines(image, [
        f"Frame {frame_index}",
        f"|e_t| = {np.linalg.norm(translation_error_world):.1f} mm  "
        f"|theta| = {np.degrees(np.linalg.norm(rotation_error_camera)):.1f} deg",
        f"v = [{v[0]:+.3f}, {v[1]:+.3f}, {v[2]:+.3f}] m/s",
        f"w = [{w[0]:+.3f}, {w[1]:+.3f}, {w[2]:+.3f}] rad/s"
    ])

    return image


def draw_no_pose(frame, reference, reason, frame_index):
    """
    Zeichnet einen Frame ohne zuverlässige Pose: nur der Sollzustand und ein roter Hinweis.
    Für diesen Frame wird keine Bewegung berechnet, v = 0 (Stopp).

    :param frame: Videoframe (BGR), wird nicht verändert
    :param reference: Rückgabe von create_reference
    :param reason: Grund aus estimate_pose, z. B. "zu wenige Inlier"
    :param frame_index: Framenummer im Video
    :return: gezeichnetes Bild
    """
    image = frame.copy()

    corners_desired = reference["corners_px"].astype(np.int32)

    cv2.polylines(image, [corners_desired.reshape(-1, 1, 2)], True, color_desired, 2)

    put_text_lines(image, [f"Frame {frame_index}"])
    put_text_lines(
        image,
        [
            f"keine zuverlaessige Pose ({reason})",
            "v = 0 (Stopp)"
        ],
        origin=(10, 22 + 20),
        color=color_invalid
    )

    return image


def draw_features(frame, pose, reference, camera_matrix, dist_coeffs):
    """
    Zeichnet die erkannten Merkmale ohne Regelgrößen (Kontrollansicht vor dem Regelkreis).

    Orange: Matches, die RANSAC verworfen hat. Grün: Inlier der Pose.
    Magenta: Tafelumriss im Referenzbild (Sollzustand).
    Grün mit Achsen: Tafelumriss aus der geschätzten Pose (Istzustand).

    :param frame: Kamerabild (BGR), wird nicht verändert
    :param pose: Rückgabe von estimate_pose (auch unzuverlässige Posen)
    :param reference: Rückgabe von create_reference
    :param camera_matrix: Kameramatrix K
    :param dist_coeffs: Verzeichnungskoeffizienten
    :return: gezeichnetes Bild
    """
    image = frame.copy()

    inliers = set() if pose["inlier_indices"] is None else set(pose["inlier_indices"].tolist())
    for i, match in enumerate(pose["matches"]):
        point = pose["keypoints_scene"][match.trainIdx].pt
        center = tuple(np.round(point).astype(int))
        color = color_inlier if i in inliers else color_outlier
        cv2.circle(image, center, 3, color, -1)

    corners_desired = reference["corners_px"].astype(np.int32)
    cv2.polylines(image, [corners_desired.reshape(-1, 1, 2)], True, color_desired, 2)

    lines = [f"Merkmale {len(pose['keypoints_scene'])}  Matches {pose['num_matches']}  "
             f"Inlier {pose['num_inliers']}"]

    if pose["reliable"]:
        projected, _ = cv2.projectPoints(corners_3d, pose["rvec"], pose["tvec"],
                                         camera_matrix, dist_coeffs)
        corners_current = projected.reshape(-1, 1, 2).astype(np.int32)
        cv2.polylines(image, [corners_current], True, color_current, 2)
        cv2.drawFrameAxes(image, camera_matrix, dist_coeffs, pose["rvec"], pose["tvec"],
                          axis_length_mm, 2)
        lines.append(f"Reprojektionsfehler {pose['mean_error']:.2f} px")
        put_text_lines(image, lines)
    else:
        put_text_lines(image, lines)
        put_text_lines(image, [f"keine zuverlaessige Pose ({pose['reason']})"],
                       origin=(10, 22 + 20), color=color_invalid)

    return image
