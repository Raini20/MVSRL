
# MVSR-Lab: Visual Servoing (KL – Klassische Bildverarbeitung)

Gruppe: Rainhard Wipp, Merle <Nachname></nachname>
Lehrveranstaltung: Moderne Verfahren der Sensorbasierten Roboterregelung, FH Technikum Wien

## Überblick

Visual Servoing für einen UR5e mit Handkamera (Eye-in-Hand) in Gazebo Harmonic / ROS 2 Jazzy. Der Endeffektor wird ausschließlich anhand der Kamerabilder in eine vorgegebene Sollpose relativ zum Zielobjekt geregelt.

Wir setzen zwei klassische Regelgesetze um und vergleichen sie:

- **IBVS** (bildbasiert, Rainhard Wipp): Der Regelfehler wird direkt im Bild definiert, die Interaktionsmatrix verwendet die Tiefe der Merkmale.
- **PBVS** (positionsbasiert, Merle <Nachname></nachname>): Aus den Merkmalen wird die Kamerapose relativ zum Objekt geschätzt, der Regelfehler ist der Posenfehler.
  Beide nutzen dieselbe Merkmalserkennung und Pose-Schätzung (SIFT-Merkmale, Brute-Force-Matching mit Cross-Check, Pose per PnP) auf dem Ziel `feature`. Basis dafür sind unsere eigenen Hausübungen 2 und 3. Der Vergleich erfolgt auf denselben Startkonfigurationen mit denselben Metriken.

Die Simulationsumgebung (Ordner `vs_sim/`, Docker-Setup) stammt von der FH und ist unverändert übernommen, mit einer Ausnahme: Im `Dockerfile` sind zwei apt-Pakete ergänzt (siehe Installation). Ihre Dokumentation steht in [README_FH.md](README_FH.md). Unsere Lösung liegt in `student_ws/src/`.

## Voraussetzungen

- Docker (Docker Engine, Docker Desktop oder Colima) mit `docker compose`
- ca. 10 min und einige GB Speicher für den einmaligen Image-Build
- Linux: X11 (für die GUI). Windows/macOS: ein Browser (GUI über noVNC); unter Windows alternativ WSL2 mit Ubuntu 24.04
- Alle weiteren Abhängigkeiten (Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, OpenCV) sind im Docker-Image enthalten, eine lokale ROS-Installation ist nicht nötig.

## Installation

ZIP entpacken, im Terminal in den entpackten Ordner wechseln und das Image bauen (einmalig):

    # Linux
    docker compose build

    # Windows / macOS
    docker compose -f docker-compose.novnc.yml build

Gegenüber dem Image der FH sind im `Dockerfile` `python3-matplotlib` (Diagramme der Evaluierung) und `python3-pyqt5` (GUI) ergänzt. Sie werden beim Bauen des Images automatisch installiert. Wer ein älteres Image hat, muss es einmal neu bauen.

## Programm starten

**1. Container starten**

    # Linux (X11)
    xhost +local:docker
    docker compose run --rm sim              # NVIDIA-GPU: docker compose run --rm sim-nvidia

    # Windows / macOS (GUI im Browser)
    docker compose -f docker-compose.novnc.yml up -d novnc
    docker compose -f docker-compose.novnc.yml run --rm sim
    # danach im Browser http://localhost:8080/vnc.html öffnen

**2. Simulation starten** (im Container)

    ros2 launch vs_sim vs_sim.launch.py
    # falls über Browser: ros2 launch vs_sim vs_sim.launch.py target:=feature gazebo_gui:=false

**3. Zweites Terminal im selben Container** (für Referenz, Startpose und Regler)

    docker exec -it $(docker ps -qf ancestor=vs-sim:jazzy | head -1) bash

**4. Referenzbild aufnehmen und Startkonfiguration anfahren** (im zweiten Terminal)

    ros2 run vs_sim capture_reference --target feature
    ros2 run vs_sim go_to_start --target feature --start 3

**5. Unsere Lösung bauen und starten** (im zweiten Terminal)

    cd /ws/student && colcon build --symlink-install && source install/setup.bash

    # IBVS
    ros2 run vs_ibvs <knoten></knoten>

    # PBVS
    ros2 run vs_pbvs servo_node --ros-args -p autostart:=true             # regelt sofort los
    ros2 run vs_pbvs servo_node                                           # startet gesperrt (IDLE)
    ros2 service call /pbvs/enable std_srvs/srv/SetBool "{data: true}"    # neuer Durchlauf
    ros2 service call /pbvs/enable std_srvs/srv/SetBool "{data: false}"   # stoppen
    ros2 topic echo /pbvs/status                                          # SERVOING -> CONVERGED
    # Parameter z. B. -p gain:=0.5 -p dry_run:=true (Trockenlauf, sendet q̇ = 0)

Die Regler starten gesperrt und senden dann nichts. So können beide gleichzeitig laufen, freigegeben wird immer nur einer. Nach einem Durchlauf (`CONVERGED` oder `STOPPED_*`) startet `enable true` einen neuen, ohne den Node neu zu starten.

    # Einen Durchlauf ausführen und aufzeichnen (fährt die Startpose selbst an, Regler muss laufen)
    ros2 run vs_common run_experiment --controller pbvs --start 3 --gain 0.3
    # -> data/results/runs/pbvs_S3_combined_gain0.30.csv, Kamerabahn live in RViz auf /vs/trajectory

    # Evaluierung: 8 Starts × laufende Regler × λ (0.1 0.3 0.6 1.0), danach Kennzahlen und Diagramme
    ros2 run vs_common evaluate
    ros2 run vs_common evaluate --controllers pbvs --gains 0.3 --starts 1-8   # Auswahl
    ros2 run vs_common evaluate --skip-existing    # abgebrochene Evaluierung fortsetzen
    ros2 run vs_common evaluate --analyze-only     # nur auswerten (geht auch ohne ROS)
    # -> data/results/summary.csv, summary_by_gain.csv, plots/

**6. Kamerabild live ansehen**

`vs_sim.launch.py` öffnet `rqt_image_view` mit `/camera/image_raw`. Das Debug-Bild der Regler (erkannte Merkmale, Sollpunkte, Fehler) lässt sich im selben Fenster über die Topic-Auswahl umschalten (PBVS: `/pbvs/debug_image`). Ein weiteres Fenster öffnet man im zweiten Terminal mit `ros2 run rqt_image_view rqt_image_view`. Unter Linux und WSL erscheint es als normales Fenster, unter Windows ohne WSLg und unter macOS im Browser (noVNC, siehe Schritt 1).

macOS (Apple Silicon): Funktionstest der Simulation ohne GUI mit `./run_headless_test.sh`.

## Projektstruktur

    student_ws/src/
      vs_common/            gemeinsam: Merkmale, Matching, Pose (PnP), Evaluierung
      vs_ibvs/              IBVS-Regler (Rainhard Wipp)
      vs_pbvs/              PBVS-Regler (Merle <Nachname></nachname>)
    vs_sim/                 Simulationspaket der FH (unverändert)
    Dockerfile, docker-compose*.yml, docker/, run_headless_test.sh
                            Docker-Setup der FH (Dockerfile: + python3-matplotlib, python3-pyqt5)
    data/                   im Container ~/vs_data: Referenz (capture_reference), reference_check/ (Kontrollbilder
                            der Referenzmerkmale), snapshots/ (werden zur Laufzeit erzeugt, nicht im Git)
    docs/                   Bilder aus der FH-Dokumentation
    results/                Evaluierung (Rohdaten, Plots, Tabellen)
    README_FH.md            Original-README der FH

## Methode

### Merkmalsextraktion und Pose (gemeinsam)

Code in `vs_common`:

- **Referenz** (`reference.py`): Das Referenzbild ist das Kamerabild in der Sollpose (`capture_reference --target feature`, 0,30 m senkrecht über der Tafel) und liegt in `vs_common/config/feature_reference.png`. Die vier Tafelecken wurden darin einmal angeklickt (`feature_corners.yaml`). Über die Homographie Ecken → Tafel (200 × 150 mm) erhält jedes SIFT-Merkmal auf der Tafel seine 3D-Koordinate (X, Y, 0).
- **Merkmale** (`features.py`): SIFT im Kamerabild, Brute-Force-Matching (L2) mit Cross-Check, Deskriptordistanz < 200.
- **Pose** (`pose_estimation.py`): 2D-3D-Korrespondenzen → `solvePnPRansac` (3 px) → Verfeinerung mit Levenberg-Marquardt. Unter 15 Inliern oder 40 % Inlier-Anteil gilt die Pose als unzuverlässig, dann wird q̇ = 0 gesendet.
- **Roboter** (`robot.py`): Die Jacobi-Matrix der Kette `world → camera_optical_frame` (aus `/robot_description`) enthält die Hand-Auge-Transformation. q̇ = Jᵀ(JJᵀ + λ_d²I)⁻¹ V mit λ_d = 0,01.

### IBVS

Regelfehler `e = s − s*` in normierten Bildkoordinaten, Interaktionsmatrix `L` mit der Tiefe der Punkte aus der Pose, Regelgesetz `v = −λ · L⁺ · e`. Die Kamerageschwindigkeit wird über die Jacobi-Matrix des UR5e in Gelenkgeschwindigkeiten umgerechnet. <Begründung der Wahl, Verstärkung>

### PBVS

Code in `vs_pbvs` (`servoing.py`, `servo_node.py`). Sollpose und Istpose werden mit derselben Pose-Schätzung bestimmt (Sollpose aus dem Referenzbild), die Ground Truth wird nicht verwendet.

- Fehler: Kameraposition im Tafel-KS t* − t, Rotationsfehler θu aus R_wcᵀ R* (Kamera-KS)
- Regelgesetz: v = λ · R_wcᵀ (t* − t), ω = λ · θu, die Kamera fährt auf einer Geraden zur Sollpose
- Begrenzung: Übersteigt |v| oder |ω| die Grenze, wird der ganze Twist mit einem Faktor skaliert (Richtung bleibt erhalten), danach max |q̇_i|
- Sicherheit: Tafel länger als `lost_timeout` nicht erkannt → `STOPPED_LOST`; Gelenk nahe der Grenze oder σ_min(J) < 0,02 → `STOPPED_SAFETY`; keine Kamerabilder → q̇ = 0
- Konvergenz: mittlerer Fehler über 10 Bilder < 2 mm und < 0,5° → `CONVERGED`

### Gewählte Parameter

| Parameter (PBVS) | Wert | Begründung |
|---|---|---|
| `gain` λ | 0,3 1/s | <Begründung nach Evaluierung> |
| `max_linear_speed` / `max_angular_speed` | 0,05 m/s / 0,3 rad/s | ruhige Bewegung, Tafel bleibt im Bild |
| `max_joint_speed` | 0,5 rad/s | |
| `joint_limit_margin` / `sigma_min_stop` | 0,1 rad / 0,02 | Sicherheitsabstand |
| `tol_translation` / `tol_rotation_deg` / `settle_frames` | 2 mm / 0,5° / 10 | Einzelposen schwanken, daher Mittelwert |

<IBVS-Parameter>

## Evaluierung und Ergebnisse

Beide Regler laufen auf denselben Startkonfigurationen S1–S8 mit denselben Abbruchkriterien. Verglichen werden Erfolg, Konvergenzzeit, Endfehler und der Verlauf des Fehlers. Als Fehlermaß dient `/ground_truth/pose_error`; die Ground-Truth-Topics werden **nicht** in der Regelung verwendet, sondern nur zum Anfahren der Startposen und zur Auswertung (`vs_common/experiment.py`). Die Regler-Nodes abonnieren keine Ground-Truth-Topics, sie veröffentlichen ihre Werte pro Bild auf `/<regler>/state` (Format in `vs_common/state.py`). Pro Regler wird zusätzlich der Einfluss der Verstärkung auf Konvergenz und Bewegungsverhalten untersucht.

<Beschreibung der Versuche, Verweis auf `results/`, Ergebnisse, Vergleich IBVS gegen PBVS, besondere Fälle wie S7 (170° Drehung um die optische Achse)>

## Quellen und Hilfsmittel

- Eigene Hausübungen HÜ 2 (Pose Estimation) und HÜ 3 (IBVS) aus diesem Lehrveranstaltungsblock, öffentliches Repo "MVSR". Der Code wurde für die Simulation angepasst (Einheiten, 3D-Punkte aus der Sollpose, Regelschleife in ROS 2).
- Simulationsumgebung der FH (`vs_sim`, Docker-Setup).
- F. Chaumette, S. Hutchinson: Visual Servo Control, Part I und II (IEEE Robotics & Automation Magazine, 2006/2007).
- OpenCV, NumPy, ROS 2 Jazzy.
- <Weitere Quellen und Hilfsmittel, auch KI-Tools, angeben>

## Autoren

Rainhard Wipp, Merle <Nachname></nachname>

---

## Arbeitsstand (vor der Abgabe entfernen)

Mindestanforderungen laut Angabe, Variante KL:

- [ ] Extraktion der Bildmerkmale mit klassischen Bildverarbeitungsverfahren (`vs_common`)
- [ ] Klassisches Visual-Servoing-Regelgesetz: IBVS (`vs_ibvs`, Rainhard) und PBVS (`vs_pbvs`, Merle; Regelkreis fertig, Evaluierung offen)
- [ ] Begründung der gewählten Merkmale und des Regelansatzes
- [ ] Untersuchung des Einflusses der Reglerparameter (z. B. Verstärkung) auf Konvergenz und Bewegungsverhalten, je Regler
- [ ] Keine Deep-Learning- oder Foundation-Model-Verfahren für die Merkmalsextraktion
- [ ] Vergleich IBVS/PBVS auf S1–S8 (`vs_common`, Evaluierung)
  Abgabe: ZIP über Moodle, benannt `MVSR-Lab_Visual-Servoing_KL_<Nachname1>_<Nachname2>.zip`, mit Code, README, Folien (PowerPoint) und Demovideo. Die README muss die Inbetriebnahme allein erklären (Test mit einem frischen Klon). Kein auskommentierter oder ungenutzter Code.
