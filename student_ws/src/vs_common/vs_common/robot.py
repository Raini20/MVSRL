import numpy as np

# --- KAMERAGESCHWINDIGKEIT -> GELENKGESCHWINDIGKEITEN ---
# Gemeinsam für IBVS und PBVS. Die kinematische Kette (vs_sim.kinematics.Chain) reicht
# von "world" bis "camera_optical_frame". Ihre Jacobi-Matrix beschreibt damit direkt die
# Bewegung des Kameraursprungs: Die Hand-Auge-Transformation tool0 -> Kamera (aus der
# URDF auf /robot_description) ist in der Kette enthalten.

# --- PARAMETER ---
damping = 0.01    # Dämpfung λ_d der Pseudoinversen, wirkt erst bei σ_min in dieser Größenordnung


def scale_to_limit(vector, limit):
    """
    Skaliert einen Vektor als Ganzes, sodass keine Komponente größer als limit ist.
    Anders als komponentenweises Abschneiden bleibt die Richtung erhalten.
    """
    peak = np.max(np.abs(vector))
    if peak > limit:
        return vector * (limit / peak)
    return vector


def camera_to_joint_velocity(chain, q, v_c):
    """
    Rechnet die Kamerageschwindigkeit in Gelenkgeschwindigkeiten um.

    :param chain: vs_sim.kinematics.Chain von "world" bis "camera_optical_frame"
    :param q: Gelenkwinkel (N,) in rad, Reihenfolge wie chain.joint_names
    :param v_c: (vx, vy, vz, ωx, ωy, ωz) im Kamera-KS, in m/s und rad/s
    :return: qd (N,) in rad/s, sigma_min (kleinster Singulärwert der Jacobi-Matrix)
    """
    R = chain.fk(q)[:3, :3]      # Orientierung der Kamera im Welt-KS
    V = np.hstack([R @ v_c[:3], R @ v_c[3:]])    # Kamera-KS -> Welt-KS

    J = chain.jacobian(q)        # 6xN, Welt-KS, am Kameraursprung
    sigma_min = np.linalg.svd(J, compute_uv=False)[-1]

    # Gedämpfte Pseudoinverse: q̇ = Jᵀ (J Jᵀ + λ_d² I)⁻¹ V
    qd = J.T @ np.linalg.solve(J @ J.T + damping ** 2 * np.eye(6), V)
    return qd, sigma_min


def joint_limit_violation(chain, q, qd, margin):
    """
    Prüft, ob sich ein Gelenk innerhalb von margin auf seine Grenze zubewegt.

    :return: Name des Gelenks oder None
    """
    for i, name in enumerate(chain.joint_names):
        if q[i] < chain.lower[i] + margin and qd[i] < 0:
            return name
        if q[i] > chain.upper[i] - margin and qd[i] > 0:
            return name
    return None
