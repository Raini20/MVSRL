import cv2

# --- MERKMALSEXTRAKTION UND MATCHING ---
# Gemeinsam für IBVS und PBVS: SIFT-Merkmale im Kamerabild und Zuordnung zu den
# Referenzmerkmalen (reference.create_reference). Dasselbe SIFT-Objekt und derselbe
# Matcher werden für Referenz- und Kamerabilder verwendet.

# --- PARAMETER ---
distance_threshold = 200.0    # maximale Deskriptordistanz eines Matches


def create_sift():
    """SIFT-Detektor mit OpenCV-Standardparametern."""
    return cv2.SIFT_create()


def create_matcher():
    """Brute-Force-Matcher mit euklidischer Distanz und gegenseitiger Prüfung."""
    return cv2.BFMatcher(
        cv2.NORM_L2,
        crossCheck=True
    )


def match_features(image, reference, sift, matcher):
    """
    Findet SIFT-Merkmale im Bild und ordnet sie den Referenzmerkmalen zu.

    :param image: Kamerabild (BGR)
    :param reference: Rückgabe von reference.create_reference
    :param sift: dasselbe SIFT-Objekt wie für die Referenz
    :param matcher: Rückgabe von create_matcher
    :return: keypoints_scene, matches
             matches ist None, wenn das Bild keine Merkmale enthält, sonst nach
             Distanz sortiert und gefiltert. match.queryIdx -> Referenzmerkmal,
             match.trainIdx -> keypoints_scene
    """
    gray = cv2.cvtColor(
        image,
        cv2.COLOR_BGR2GRAY
    )

    keypoints_scene, descriptors_scene = sift.detectAndCompute(
        gray,
        None
    )

    if descriptors_scene is None:
        return keypoints_scene, None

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

    return keypoints_scene, matches
