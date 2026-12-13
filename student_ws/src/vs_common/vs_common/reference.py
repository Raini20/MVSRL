import os
import sys
from pathlib import Path

import cv2
import numpy as np

# --- REFERENZMERKMALE ERSTELLEN ---
# Aus dem Referenzbild werden SIFT-Merkmale auf dem Objekt ausgewählt und erhalten
# über eine Homographie ihre 3D-Koordinate (X, Y, 0) in mm.
# Objekt: texturierte Tafel (Ziel "feature" der Simulation), 200 x 150 mm.
# Ursprung an der Tafelecke oben links im Referenzbild, X nach rechts (lange Seite),
# Y nach unten, Z in die Tafel hinein.

# --- PARAMETER ---
object_width_mm = 200.0     # Tafelseite, die im Referenzbild waagrecht liegt
object_height_mm = 150.0

border_margin_px = 10            # Features näher am Rand enthalten Hintergrund
min_descriptor_distance = 200.0  # Mindestabstand zum ähnlichsten anderen Feature

# Die vier Tafelecken in mm (Z = 0), gleiche Reihenfolge wie beim Anklicken:
# oben links, oben rechts, unten rechts, unten links
board_corners_mm = np.float32([
    [0, 0, 0],
    [object_width_mm, 0, 0],
    [object_width_mm, object_height_mm, 0],
    [0, object_height_mm, 0]
])


def project_board_corners(rvec, tvec, camera_matrix, dist_coeffs):
    """
    Projiziert die vier Tafelecken mit der Pose cTo ins Bild.

    :return: Ecken in Pixel (4 x 2), Reihenfolge wie board_corners_mm
    """
    projected, _ = cv2.projectPoints(board_corners_mm, rvec, tvec, camera_matrix, dist_coeffs)
    return projected.reshape(-1, 2)


def load_or_click_corners(image, corners_file):
    """
    Lädt die vier Objektecken des Referenzbilds oder lässt sie einmalig anklicken.

    :param image: Referenzbild (BGR)
    :param corners_file: YAML-Datei der Ecken, wird beim Anklicken neu angelegt
    :return: Ecken in Pixel als float32-Array (4 x 2),
             Reihenfolge oben links, oben rechts, unten rechts, unten links
    """
    corners_file = Path(corners_file)

    if corners_file.exists():
        fs_corners = cv2.FileStorage(str(corners_file), cv2.FILE_STORAGE_READ)
        corners_px = fs_corners.getNode("corners_px").mat()
        fs_corners.release()

        if corners_px is None or corners_px.shape != (4, 2):
            raise ValueError(f"In {corners_file} stehen keine vier Ecken (corners_px).")

        print("Ecken geladen:", corners_px.tolist())

        return np.float32(corners_px)

    if sys.platform.startswith("linux") and not os.environ.get("DISPLAY"):
        raise RuntimeError(
            f"Die Ecken fehlen ({corners_file}) und zum Anklicken ist keine Anzeige "
            "verfügbar (DISPLAY)."
        )

    corners_px = []
    image_clicks = image.copy()

    def on_click(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and len(corners_px) < 4:
            corners_px.append([x, y])
            cv2.circle(image_clicks, (x, y), 8, (0, 0, 255), -1)

    print("Ecken anklicken: oben links, oben rechts, unten rechts, unten links")
    cv2.namedWindow("Ecken", cv2.WINDOW_NORMAL)
    cv2.setMouseCallback("Ecken", on_click)

    while len(corners_px) < 4:
        cv2.imshow("Ecken", image_clicks)
        cv2.waitKey(20)

    cv2.destroyAllWindows()

    corners_px = np.float32(corners_px)

    corners_file.parent.mkdir(parents=True, exist_ok=True)
    fs_corners = cv2.FileStorage(str(corners_file), cv2.FILE_STORAGE_WRITE)
    fs_corners.write("corners_px", corners_px)
    fs_corners.release()

    print("Ecken gespeichert:", corners_px.tolist())

    return corners_px


def create_reference(image, corners_px, camera_matrix, dist_coeffs, sift):
    """
    Wählt geeignete SIFT-Merkmale im Referenzbild aus und berechnet ihre 3D-Koordinaten.

    :param image: Referenzbild (BGR)
    :param corners_px: vier Objektecken in Pixel (aus load_or_click_corners)
    :param camera_matrix: Kameramatrix K
    :param dist_coeffs: Verzeichnungskoeffizienten
    :param sift: SIFT-Objekt, dasselbe wird später für die Kamerabilder verwendet
    :return: dict mit
             keypoints      ausgewählte Merkmale (cv2.KeyPoint)
             descriptors    zugehörige Deskriptoren, Zeile i gehört zu keypoints[i]
             object_points  zugehörige 3D-Punkte (X, Y, 0) in mm
             corners_px     die vier Objektecken in Pixel
             keypoints_all  alle SIFT-Merkmale, nur für die Kontrollbilder
    """
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    # --- HOMOGRAPHIE PIXEL -> MM ---
    # Die Homographie gilt nur für verzeichnungsfreie Punkte, daher wird zuerst entzerrt.
    corners_undistorted = cv2.undistortPoints(
        corners_px.reshape(-1, 1, 2),
        camera_matrix,
        dist_coeffs,
        P=camera_matrix
    ).reshape(-1, 2)

    corners_mm = np.float32([
        [0, 0],
        [object_width_mm, 0],
        [object_width_mm, object_height_mm],
        [0, object_height_mm]
    ])

    H = cv2.getPerspectiveTransform(
        corners_undistorted,
        corners_mm
    )

    # --- SIFT-FEATURES UND DESKRIPTOREN ---
    keypoints_all, descriptors_all = sift.detectAndCompute(
        gray,
        None
    )

    print("Anzahl SIFT-Features:", len(keypoints_all))

    # --- GEEIGNETE MERKMALE AUSWÄHLEN ---
    # 1. Das Feature liegt auf dem Objekt und nicht zu nahe am Rand.
    # 2. Kein anderes Feature sieht ähnlich aus (keine wiederholende Struktur).
    #    k=2, weil der beste Treffer das Feature selbst ist.
    matcher = cv2.BFMatcher(cv2.NORM_L2)

    self_matches = matcher.knnMatch(
        descriptors_all,
        descriptors_all,
        k=2
    )

    polygon = corners_px.reshape(-1, 1, 2)

    on_object_count = 0
    selected = []

    for i, keypoint in enumerate(keypoints_all):
        on_object = cv2.pointPolygonTest(polygon, keypoint.pt, True) >= border_margin_px
        distinctive = self_matches[i][1].distance >= min_descriptor_distance

        if on_object:
            on_object_count += 1

        if on_object and distinctive:
            selected.append(i)

    keypoints_selected = [keypoints_all[i] for i in selected]

    print("Features auf dem Objekt:", on_object_count)
    print("Davon eindeutig und ausgewählt:", len(keypoints_selected))

    if len(keypoints_selected) < 4:
        raise ValueError("Zu wenige Referenzmerkmale für die Pose.")

    # --- 3D-KOORDINATEN ---
    points_px = np.float32(
        [keypoint.pt for keypoint in keypoints_selected]
    ).reshape(-1, 1, 2)

    points_undistorted = cv2.undistortPoints(
        points_px,
        camera_matrix,
        dist_coeffs,
        P=camera_matrix
    )

    points_mm = cv2.perspectiveTransform(points_undistorted, H).reshape(-1, 2)

    object_points = np.zeros((len(points_mm), 3), dtype=np.float32)
    object_points[:, :2] = points_mm

    print("Erste fünf 3D-Punkte [mm]:")
    print(np.round(object_points[:5], 2))

    # Zeile i gehört überall zum selben Feature
    return {
        "keypoints": keypoints_selected,
        "descriptors": descriptors_all[selected],
        "object_points": object_points,
        "corners_px": corners_px,
        "keypoints_all": keypoints_all
    }


def save_reference_images(image, reference, results_dir):
    """
    Speichert die Kontrollbilder: alle SIFT-Merkmale und die ausgewählten Merkmale.

    :param image: Referenzbild (BGR)
    :param reference: Rückgabe von create_reference
    :param results_dir: Ergebnisordner
    """
    results_dir = Path(results_dir)
    results_dir.mkdir(parents=True, exist_ok=True)

    image_all = cv2.drawKeypoints(
        image,
        reference["keypoints_all"],
        None,
        flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS
    )

    image_selected = cv2.drawKeypoints(
        image,
        reference["keypoints"],
        None,
        color=(0, 255, 0),
        flags=cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS
    )

    polygon = reference["corners_px"].reshape(-1, 1, 2)

    cv2.polylines(
        image_selected,
        [polygon.astype(np.int32)],
        True,
        (255, 0, 0),
        2
    )

    cv2.imwrite(str(results_dir / "reference_keypoints_all.png"), image_all)
    cv2.imwrite(str(results_dir / "reference_keypoints_selected.png"), image_selected)
