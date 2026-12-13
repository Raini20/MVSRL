# MVSR-Lab: Visual Servoing (Variante KL – Klassische Bildverarbeitung)

Gruppe: Rainhard Wipp, Merle Rehpenn
Lehrveranstaltung: Moderne Verfahren der Sensorbasierten Roboterregelung, FH Technikum Wien

Ein UR5e mit Handkamera (Eye-in-Hand) in Gazebo Harmonic / ROS 2 Jazzy fährt ausschließlich anhand der Kamerabilder in eine Sollpose, 30 cm senkrecht über einer texturierten Tafel (20 × 15 cm, Ziel `feature`). Wir vergleichen zwei klassische Regelgesetze:

- **IBVS** (bildbasiert, Rainhard Wipp): Der Regelfehler wird direkt im Bild gebildet.
- **PBVS** (positionsbasiert, Merle Rehpenn): Der Regelfehler ist der Fehler der geschätzten Kamerapose.

## Schnellstart

Voraussetzung ist nur Docker mit `docker compose` (Docker Engine, Docker Desktop oder Colima), dazu einige GB Speicher. Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, OpenCV und alle Python-Pakete stecken im Docker-Image.

ZIP entpacken und im entpackten Ordner **einen** Befehl ausführen:

```bash
bash run.sh demo ibvs 3          # Linux (X11) und WSL2
bash run.sh demo ibvs 3 --novnc  # Windows / macOS: Anzeige unter http://localhost:8080/vnc.html
```

Beim ersten Mal wird das Image gebaut (ca. 10 min). Danach werden die Pakete gebaut, die Simulation und der Regler gestartet, die Startpose angefahren und geregelt. Rund 20 s nach dem Start beginnt die Bewegung; im Fenster `rqt_image_view` läuft das Debug-Bild mit erkannten Merkmalen und Bildfehler. Beenden mit Strg+C.

| Befehl | Wirkung |
|---|---|
| `bash run.sh demo [ibvs\|pbvs] [1-8]` | ein Durchlauf von Startkonfiguration 1–8 (Standard: `ibvs 3`) |
| `bash run.sh eval --headless` | Evaluierung: 8 Starts × 2 Regler × 8 Verstärkungen, ca. 45 min |
| `bash run.sh robustness --headless` | Robustheitstests, ca. 15 min |

Optionen: `--headless` ohne Fenster, `--nvidia` für Linux mit NVIDIA-GPU, `--novnc` für die Anzeige im Browser (Rendering auf der CPU, daher langsamer).

Ergebnisse eigener Läufe liegen danach in `data/results/`, Demo-Läufe in `data/demo/`. Unsere abgegebenen Ergebnisse liegen in [`results/`](results/).

### Einzelschritte von Hand

```bash
docker compose run --rm sim                                    # Container
cd /ws/student && colcon build --symlink-install && source install/setup.bash
ros2 launch vs_sim vs_sim.launch.py target:=feature            # Terminal 1
ros2 run vs_ibvs servo_node                                    # Terminal 2 (startet gesperrt)
ros2 run vs_pbvs servo_node                                    # Terminal 3 (startet gesperrt)
ros2 run vs_common run_experiment --controller ibvs --start 3  # Terminal 4: anfahren und regeln
ros2 run vs_common evaluate --analyze-only                     # nur auswerten
```

Weitere Terminals: `docker exec -it $(docker ps -qf ancestor=vs-sim:jazzy | head -1) bash`.

Die Regler starten gesperrt (`IDLE`) und senden nichts, deshalb können beide gleichzeitig laufen. Freigabe mit `ros2 service call /ibvs/enable std_srvs/srv/SetBool "{data: true}"`, Zustand auf `/ibvs/status` (PBVS analog). Parameter z. B. `--ros-args -p gain:=0.5 -p dry_run:=true`.

## Projektstruktur

```
run.sh                     Start mit einem Befehl
student_ws/src/
  vs_common/               gemeinsam: Merkmale, Pose (PnP), Jacobi-Matrix, Evaluierung, Robustheit
  vs_ibvs/                 IBVS-Regler
  vs_pbvs/                 PBVS-Regler
results/                   Evaluierung: Rohdaten (runs/), Kennzahlen, Diagramme, Robustheit
praesentation/             Folien
vs_sim/, Dockerfile, docker*, run_headless_test.sh, README_FH.md, docs/
                           Simulationsumgebung der FH
```

Die Simulationsumgebung der FH ist unverändert, mit einer Ausnahme: Im `Dockerfile` sind `python3-matplotlib` (Diagramme) und `python3-pyqt5` (Anzeige) ergänzt. Die ROS-Abhängigkeiten stehen in den `package.xml` der Pakete.

## Methode

### Merkmale und Pose (gemeinsam)

- **Referenz** (`reference.py`): Kamerabild in der Sollpose (`vs_common/config/feature_reference.png`) und die vier einmal angeklickten Tafelecken. Die Homographie Ecken → Tafel gibt jedem SIFT-Merkmal seine 3D-Koordinate (X, Y, 0) in mm.
- **Merkmale** (`features.py`): SIFT, Brute-Force-Matching (L2) mit Cross-Check, Deskriptordistanz < 200.
- **Pose** (`pose_estimation.py`): `solvePnPRansac` (3 px), danach Verfeinerung mit Levenberg-Marquardt. Unter 15 Inliern oder 40 % Inlier-Anteil gilt die Pose als unzuverlässig.

**Warum SIFT und Keypoint-Matching?** Die Tafel ist texturiert, SIFT liefert dort einige hundert Merkmale und ist robust gegen Drehung, Maßstab und Helligkeit. Viele Merkmale statt vier Ecken mitteln das Rauschen heraus, und bei Teilverdeckung bleiben genug übrig. Marker wären einfacher, die Aufgabenstellung für KL nennt aber Merkmalsextraktion und Matching. Es wird kein Deep Learning verwendet.

### IBVS

Mit normierten Bildkoordinaten `s` (aus Pixeln über `cv2.undistortPoints`) und den Sollpunkten `s*` aus dem Referenzbild:

```
e = s − s*            ṡ = L · v_c            v_c = −λ · L⁺ · e
```

`L` ist die Interaktionsmatrix (2N × 6) aller Inlier-Punkte. Die Tiefe Z jedes Punkts stammt aus der aktuellen PnP-Pose; die Pose geht **nicht** in den Fehler ein. `v_c` ist die Kamerageschwindigkeit im Kamera-KS.

### PBVS

Sollpose und Istpose werden mit derselben Pose-Schätzung bestimmt. Fehler: Position im Tafel-KS `t* − t`, Drehfehler `θu` aus `R_wcᵀ R*`. Regelgesetz: `v = λ · R_wcᵀ (t* − t)`, `ω = λ · θu`. Die Kamera fährt auf einer Geraden zur Sollpose.

### Von der Kamera zum Roboter

`robot.py` bildet aus `/robot_description` die Jacobi-Matrix der Kette `world → camera_optical_frame`. Die **Hand-Auge-Transformation** (Flansch → Kamera) ist Teil dieser Kette. Gelenkgeschwindigkeiten: `q̇ = Jᵀ (J Jᵀ + λ_d² I)⁻¹ v_c` mit Dämpfung λ_d = 0,01, gesendet auf `/forward_velocity_controller/commands`.

### Sicherheit

| Situation | Verhalten |
|---|---|
| Tafel nicht zuverlässig erkannt | sofort q̇ = 0; nach 1 s Abbruch (`STOPPED_LOST`) |
| Gelenk näher als 0,1 rad an der Grenze und in Richtung Grenze | q̇ = 0, `STOPPED_SAFETY` |
| Singularität (kleinster Singulärwert von J < 0,02) | q̇ = 0, `STOPPED_SAFETY` |
| keine Kamerabilder seit 1 s, Strg+C | q̇ = 0 |

**Warum anhalten statt weiterfahren oder suchen?** Ohne Erkennung gibt es keine Information, in welche Richtung richtig wäre. Blindes Weiterfahren kann in Gelenkgrenzen oder Hindernisse führen, auch Zurückfahren ist eine Bewegung ohne Rückmeldung. Stehenbleiben ist in jedem Fall sicher, und bei kurzen Aussetzern regelt der Roboter danach einfach weiter.

### Parameter

| Parameter | Wert | Begründung |
|---|---|---|
| `gain` λ | 0,3 1/s | vorsichtig gewählt: ruhig, in 12–15 s im Ziel, viel Reserve (siehe [Wahl von λ](#wahl-von-λ)) |
| `max_linear_speed` / `max_angular_speed` | 0,05 m/s / 0,3 rad/s | ruhige Bewegung, Tafel bleibt im Bild |
| `max_joint_speed` | 0,5 rad/s | weit unter den Grenzen des UR5e |
| `joint_limit_margin` / `sigma_min_stop` | 0,1 rad / 0,02 | Sicherheitsabstand |
| `lost_timeout` | 1 s | überbrückt kurze Aussetzer, hält sonst dauerhaft an |
| PBVS `tol_translation` / `tol_rotation_deg` | 2 mm / 0,5° | gemittelt über `settle_frames` = 10 Bilder |
| IBVS `tol_image_px` | 2 px | gemittelt über 10 Bilder |

Alle Grenzen wirken so, dass die Richtung erhalten bleibt (ein gemeinsamer Faktor für den ganzen Vektor).

### Rechenzeit und Reglerfrequenz

Der Regler hat keinen eigenen Takt: **Jedes verarbeitete Kamerabild** ergibt einen Geschwindigkeitsbefehl. Schneller zu regeln wäre sinnlos, weil neue Information nur mit den Bildern kommt (30 Hz). Der `forward_velocity_controller` läuft mit 500 Hz und hält den letzten Befehl bis zum nächsten.

| Im Regelkreis (alle Läufe der Evaluierung) | IBVS | PBVS |
|---|---|---|
| Rechenzeit pro Bild, Median / 95 % | 30 / 35 ms | 31 / 38 ms |
| erreichte Reglerfrequenz im Mittel | 27 Hz | 28 Hz |
| ausgelassene Bilder | 10 % | 9 % |

Die Rechenzeit liegt knapp unter dem Bildabstand von 33 ms. Dauert ein Bild länger, wird eines übersprungen und der alte Befehl gilt 67 ms. **Reicht das?** Zwischen zwei Befehlen bewegt sich die Kamera höchstens 1,9 mm (0,05 m/s × 37 ms) und dreht sich 0,6°, und für λ = 0,3 ist λ·T = 0,01: Die Abtastung ist sehr viel schneller als die Regelung selbst (Zeitkonstante 1/λ ≈ 3 s). Erst bei großem λ wird sie zum Problem (siehe [Wahl von λ](#wahl-von-λ)).

**Vergleich der Detektoren** auf je einem Kamerabild pro Start S1–S8 (Median aus 30 Wiederholungen, Ryzen 9 5900X, `ros2 run vs_common timing`, Werte in `results/timing/`):

| Detektor | Merkmale + Matching + Pose | Inlier | brauchbare Bilder | Posenfehler |
|---|---|---|---|---|
| SIFT | 35 + 0,3 + 1,0 = **36 ms** | 156 | 8/8 | **2,2 mm** |
| AKAZE | 24 + 0,2 + 1,5 = 26 ms | 107 | 8/8 | 3,8 mm |
| ORB | 3 + 1,2 + 1,7 = 6 ms | 329 | 6/8 | 3,5 mm |

![Rechenzeit](results/timing/timing.png)

Fast die ganze Zeit steckt in der Merkmalsextraktion. **Wir bleiben bei SIFT:** Es ist hier am genauesten und liefert auf allen Bildern eine brauchbare Pose (Fehler < 10 mm), und 27 Hz reichen für unsere Geschwindigkeiten. ORB wäre sechsmal schneller, versagt aber auf zwei der acht Bilder. Die Schwellen für Referenzauswahl und Matching sind auf SIFT abgestimmt; ORB und AKAZE wurden nicht eigens optimiert.

## Evaluierung

`vs_common/evaluate.py` fährt alle Durchläufe automatisch, zeichnet pro Kamerabild eine Zeile auf und berechnet Kennzahlen und Diagramme. Die Ground Truth wird **nur** zum Anfahren der Startposen und zur Auswertung verwendet (`experiment.py`); die Regler abonnieren keine Ground-Truth-Topics. Die Startkonfigurationen S1–S8 sind die vorgegebenen der FH (`vs_sim/config/targets.yaml`).

**Erfolg:** Der Regler meldet `CONVERGED` und der echte Endfehler ist kleiner als **5 mm und 1°**. 5 mm bei 30 cm Abstand entsprechen etwa 9 px im Bild: klar erreicht oder klar verfehlt, mit Reserve zur Streuung der Pose-Schätzung.

### Ergebnisse

Mittelwerte über die erfolgreichen Durchläufe (Quelle: `results/summary_by_gain.csv`):

| Regler | λ [1/s] | Erfolg | t [s] | e_t [mm] | e_r [°] | Merkmalsfehler [px] |
|---|---|---|---|---|---|---|
| IBVS | 0,1 | 7/8 | 36,0 | 2,84 | 0,56 | 3,23 |
| IBVS | 0,3 | 7/8 | 12,2 | 2,72 | 0,53 | 3,09 |
| IBVS | 0,6 | 7/8 | 6,6 | 2,53 | 0,49 | 2,91 |
| IBVS | 1,0 | 7/8 | 4,7 | 2,30 | 0,44 | 2,63 |
| IBVS | 2 | 7/8 | 3,5 | 1,93 | 0,37 | 2,19 |
| IBVS | 5 | 7/8 | 3,1 | 0,57 | 0,11 | 0,50 |
| IBVS | 10 | 7/8 | 3,1 | 0,62 | 0,12 | 0,68 |
| IBVS | 20 | 7/8 | 3,1 | 1,08 | 0,18 | 0,94 |
| PBVS | 0,1 | 8/8 | 43,8 | 1,31 | 0,38 | 2,03 |
| PBVS | 0,3 | 8/8 | 15,0 | 1,26 | 0,37 | 1,94 |
| PBVS | 0,6 | 8/8 | 8,2 | 1,17 | 0,34 | 1,82 |
| PBVS | 1,0 | 8/8 | 5,8 | 1,11 | 0,32 | 1,69 |
| PBVS | 2 | 8/8 | 4,3 | 0,90 | 0,25 | 1,33 |
| PBVS | 5 | 8/8 | 3,8 | 0,33 | 0,07 | 0,22 |
| PBVS | 10 | 8/8 | 3,7 | 0,39 | 0,07 | 0,18 |
| PBVS | 20 | 8/8 | 3,8 | 0,86 | 0,18 | 1,14 |

![Vergleich pro Startkonfiguration](results/plots/vergleich_starts_gain0.30.png)

![Einfluss der Verstärkung](results/plots/vergleich_verstaerkung.png)

![Trajektorien im Bild](results/plots/trajektorien_bild_gain0.30.png)

![Kamerabahnen](results/plots/trajektorien_3d_gain0.30.png)

Pro Durchlauf liegt in `results/plots/runs/` ein Diagramm mit Regelfehler, Merkmalsfehler, Geschwindigkeitsvorgaben, Merkmalstrajektorie und 3D-Bahn.

### Diskussion

#### Wahl von λ

Beide Regler wurden mit denselben acht Werten auf S1–S8 gefahren (λ = 0,1 bis 20). Der Bereich endet dort, wo ein höheres λ keinen Vorteil mehr bringt:

| Bereich | Beobachtung (IBVS und PBVS) |
|---|---|
| λ = 0,1 | stabil, aber 36–44 s pro Durchlauf |
| λ ≤ 1 | Fehler fällt exponentiell, die Zeit sinkt etwa mit 1/λ |
| λ = 2–5 | die Geschwindigkeitsgrenzen (0,05 m/s, 0,3 rad/s) bremsen den Anfang, ab 5 bleibt die Zeit bei 3–4 s |
| λ = 10–20 | nicht schneller, Endfehler steigt wieder, bei λ = 20 fährt PBVS keine saubere Gerade mehr (Bahn/Gerade 1,06) |

Die maximale Gelenkbeschleunigung wächst dabei ständig: im Mittel von etwa 0,1 rad/s² (λ = 0,3) über 0,4 (λ = 1) und 1,1 (λ = 5) auf über 4 rad/s² (λ = 20).

**Warum bringt großes λ nichts?** Geregelt wird in Schritten von im Mittel T ≈ 37 ms (siehe Reglerfrequenz). In einem Schritt baut der Roboter etwa den Anteil λ·T des Fehlers ab: 1 % bei λ = 0,3, 74 % bei λ = 20 und über 100 % (Überschwingen) bei einzelnen längeren Schritten von 67 ms. Selbst ideal wäre diese Regelung nur für λ·T < 2 stabil, mit Totzeit entsprechend früher.

**Warum trotzdem 0,3 und nicht 5?** In der Simulation gibt es weder Latenz im Antrieb noch nennenswertes Rauschen, ein echter Roboter verzeiht weniger. λ = 0,3 ist bewusst vorsichtig: kleine Beschleunigungen, man kann zuschauen und eingreifen. Wer kürzere Zeiten braucht, nimmt λ = 1 (rund 5–6 s, Beschleunigung unter 0,5 rad/s²). Der kleinere Endfehler bei λ = 2–10 kommt vor allem vom Abbruchkriterium: Während der 10 Bilder der Mittelung nähert sich der Roboter weiter an, bei hohem λ schneller.

**IBVS gegen PBVS.** PBVS erreicht alle acht Starts. Die Endfehler sind nur eingeschränkt vergleichbar, weil die Abbruchkriterien verschieden sind (2 mm / 0,5° gegen 2 px). IBVS führt die Bildpunkte fast gerade, PBVS führt die Kamera gerade und die Bildpunkte auf Bögen.

**S6 (90° um die optische Achse).** Gerade Linien im Bild kann die Kamera bei einer Drehung nur erreichen, indem sie zurückweicht (Camera Retreat): Die IBVS-Bahn ist 5,2-mal so lang wie die Luftlinie. Dafür bleibt die Tafel mindestens 82 px vom Bildrand entfernt, bei PBVS nur 12 px.

**S7 (170°).** IBVS scheitert bei jedem λ: Die Sollrichtungen im Bild zeigen fast durch die Bildmitte, die Kamera weicht zurück, bis der Arm nahe an eine Singularität kommt (`STOPPED_SAFETY`). Weil die Geschwindigkeitsbegrenzung dabei dauernd aktiv ist, hat λ keinen Einfluss. PBVS löst S7 problemlos.

**Grenzen des Ansatzes.** Beide Regler brauchen eine texturierte, ebene und bekannte Tafel. IBVS braucht eine Tiefenschätzung und versagt bei großen Drehungen um die optische Achse; PBVS hängt direkt von der Genauigkeit der Pose und der Kamerakalibrierung ab und achtet nicht darauf, ob das Ziel im Bild bleibt. Jede Konfiguration wurde einmal gefahren, die Werte zeigen also keine Streuung.

## Robustheit

Der Node `disturb` verändert das Kamerabild, die Regler bleiben unverändert (nur das Bild-Topic ist umgeleitet). Start S3, λ = 0,3, ein Durchlauf pro Bedingung und Regler. Tabelle: `results/robustness/robustness.csv`.

![Robustheit](results/robustness/robustness.png)

| Störung | PBVS | IBVS |
|---|---|---|
| Helligkeit 150 % und 50 %, Schattenverlauf bis 20 %, Rauschen σ = 20 | erreicht | erreicht |
| 25 % und 50 % der Tafelbreite verdeckt | erreicht | erreicht |
| Bild 0,5 s schwarz (während der Regelung) | angehalten, danach erreicht | angehalten, danach erreicht |
| Start in 60 cm und 70 cm Abstand | erreicht | erreicht |
| Helligkeit 15 % | `STOPPED_LOST` | `STOPPED_LOST` |
| 75 % verdeckt | `STOPPED_LOST` | `STOPPED_LOST` |
| Bild dauerhaft schwarz | `STOPPED_LOST` | `STOPPED_LOST` |

In allen Bildern ohne gültige Pose war die gesendete Gelenkgeschwindigkeit 0. Die Grenzen sind bei beiden Reglern gleich, weil sie sich die Merkmalserkennung teilen: Bei sehr dunklem Bild findet SIFT zu wenige Merkmale, bei 75 % Verdeckung bleiben weniger als 15 Inlier. Die Anzahl der Inlier sinkt von etwa 200 auf 120–150 bei Rauschen, Dunkelheit und Verdeckung, die Genauigkeit bleibt dabei fast gleich. Bei größerem Abstand steigt der Endfehler von IBVS (bis 4,3 mm), bleibt aber innerhalb der Toleranz. Die Störungen werden im Bild erzeugt, nicht in der Beleuchtung der Simulation.

## Quellen und Hilfsmittel

- Eigene Hausübungen HÜ 2 (Pose Estimation) und HÜ 3 (IBVS) dieser Lehrveranstaltung (GitHub `Raini20/MVSR`), für die Simulation angepasst
- Simulationsumgebung der FH: `TW-Robotics/MVSR`, `Lab/VisualServoing`
- F. Chaumette, S. Hutchinson: Visual Servo Control, Part I und II, IEEE Robotics & Automation Magazine, 2006/2007
- D. Lowe: Distinctive Image Features from Scale-Invariant Keypoints, IJCV 2004
- Bibliotheken: OpenCV, NumPy, Matplotlib, PyYAML, ROS 2 Jazzy, Gazebo Harmonic
- KI-Hilfsmittel: Claude (Anthropic) zur Unterstützung bei Programmierung, Fehlersuche, Auswertung und Dokumentation
