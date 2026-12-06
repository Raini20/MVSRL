import cv2
import numpy as np

# --- POSE ESTIMATION EINES FLACHEN OBJEKTS ---
# Pro Bild: SIFT-Features -> Matching mit der Referenz -> 2D-3D-Korrespondenzen ->
# solvePnPRansac -> Verfeinerung mit LM -> Qualitätsprüfung
#
# Die Pose (rvec, tvec) beschreibt cTo: Transformation vom Objekt- ins Kamerakoordinatensystem,
# P_kamera = R * P_objekt + t, Einheit wie die Objektpunkte (mm).

# --- PARAMETER ---
distance_threshold = 200.0    # maximale Deskriptordistanz eines Matches
iterations_count = 100        # RANSAC
reprojection_error = 3.0      # maximaler Fehler eines Inliers [Pixel]
confidence = 0.99             # RANSAC
min_inliers = 15              # weniger Inlier -> Pose gilt als unzuverlässig
min_inlier_ratio = 0.40       # kleinerer Inlier-Anteil -> Pose gilt als unzuverlässig

criteria_lm = (
    cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT,
    30,
    1e-6
)


def create_matcher():
    """Brute-Force-Matcher mit euklidischer Distanz und gegenseitiger Prüfung."""
    return cv2.BFMatcher(
        cv2.NORM_L2,
        crossCheck=True
    )


def mean_reprojection_error(
    object_points,
    image_points,
    rvec,
    tvec,
    camera_matrix,
    dist_coeffs
):
    projected_points, _ = cv2.projectPoints(
        object_points,
        rvec,
        tvec,
        camera_matrix,
        dist_coeffs
    )

    projected_points = projected_points.reshape(-1, 2)

    errors = np.linalg.norm(
        image_points - projected_points,
        axis=1
    )

    return float(np.mean(errors)), projected_points


def estimate_pose(image, reference, sift, matcher, camera_matrix, dist_coeffs):
    """
    Schätzt die Pose des Objekts in einem Bild.

    :param image: Kamerabild (BGR)
    :param reference: Rückgabe von reference.create_reference
    :param sift: dasselbe SIFT-Objekt wie für die Referenz
    :param matcher: Rückgabe von create_matcher
    :param camera_matrix: Kameramatrix K
    :param dist_coeffs: Verzeichnungskoeffizienten
    :return: dict mit
             reliable        True, wenn die Pose alle Qualitätskriterien erfüllt
             reason          Grund, falls die Pose unzuverlässig ist, sonst None
             rvec, tvec      Pose cTo (Rotationsvektor in rad, Translation in mm)
             num_matches, num_inliers, inlier_ratio, mean_error
             keypoints_scene, matches, inlier_indices  zum Zeichnen
    """
    # Alle Einträge sind immer vorhanden, auch wenn die Pose scheitert
    result = {
        "reliable": False,
        "reason": None,
        "rvec": None,
        "tvec": None,
        "num_matches": 0,
        "num_inliers": 0,
        "inlier_ratio": None,
        "mean_error": None,
        "keypoints_scene": [],
        "matches": [],
        "inlier_indices": None
    }

    gray = cv2.cvtColor(
        image,
        cv2.COLOR_BGR2GRAY
    )

    # --- FEATURES UND MATCHING ---
    keypoints_scene, descriptors_scene = sift.detectAndCompute(
        gray,
        None
    )

    result["keypoints_scene"] = keypoints_scene

    if descriptors_scene is None:
        result["reason"] = "keine Merkmale im Bild"
        return result

    matches = matcher.match(
        reference["descriptors"],
        descriptors_scene
    )

    matches = sorted(
        matches,
        key=lambda match: match.distance
    )

    matches = [
        match for match in matches
        if match.distance < distance_threshold
    ]

    result["matches"] = matches
    result["num_matches"] = len(matches)

    if len(matches) < min_inliers:
        result["reason"] = "zu wenige Matches"
        return result

    # --- POSE SCHÄTZEN ---
    # Beide Listen haben dieselbe Reihenfolge: Zeile i gehört zu Match i
    match_object_points = np.float32([
        reference["object_points"][match.queryIdx] for match in matches
    ])
    match_image_points = np.float32([
        keypoints_scene[match.trainIdx].pt for match in matches
    ])

    success, rvec, tvec, inliers = cv2.solvePnPRansac(
        match_object_points,
        match_image_points,
        camera_matrix,
        dist_coeffs,
        iterationsCount=iterations_count,
        reprojectionError=reprojection_error,
        confidence=confidence,
        flags=cv2.SOLVEPNP_ITERATIVE
    )

    if not success or inliers is None or len(inliers) < min_inliers:
        result["reason"] = "zu wenige Inlier"
        return result

    # --- QUALITÄT PRÜFEN ---
    inlier_indices = inliers.ravel()
    inlier_ratio = len(inlier_indices) / len(matches)

    # Verfeinerung nur mit den Inliern (Levenberg-Marquardt)
    rvec, tvec = cv2.solvePnPRefineLM(
        match_object_points[inlier_indices],
        match_image_points[inlier_indices],
        camera_matrix,
        dist_coeffs,
        rvec,
        tvec,
        criteria=criteria_lm
    )

    mean_error, _ = mean_reprojection_error(
        match_object_points[inlier_indices],
        match_image_points[inlier_indices],
        rvec,
        tvec,
        camera_matrix,
        dist_coeffs
    )

    rotation_matrix, _ = cv2.Rodrigues(rvec)

    result.update({
        "rvec": rvec,
        "tvec": tvec,
        "num_inliers": len(inlier_indices),
        "inlier_ratio": inlier_ratio,
        "mean_error": mean_error,
        "inlier_indices": inlier_indices
    })

    # Geometrische Plausibilität: Objekt vor der Kamera, Vorderseite sichtbar
    plausible = tvec[2, 0] > 0 and rotation_matrix[2, 2] > 0

    if inlier_ratio < min_inlier_ratio:
        result["reason"] = "Inlier-Anteil zu klein"
    elif not plausible:
        result["reason"] = "Pose unplausibel"
    else:
        result["reliable"] = True

    return result
