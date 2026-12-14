# MVSR-Lab: Visual Servoing (Variante KL – Klassische Bildverarbeitung)

Gruppe: Rainhard Wipp, Merle Rehpenn

Lehrveranstaltung: Moderne Verfahren der Sensorbasierten Roboterregelung, FH Technikum Wien

Ein UR5e mit Handkamera (Eye-in-Hand) in Gazebo Harmonic / ROS 2 Jazzy fährt ausschließlich anhand der Kamerabilder in eine Sollpose, 30 cm senkrecht über einer texturierten Tafel (20 × 15 cm, Ziel `feature`). Wir vergleichen zwei klassische Regelgesetze:

- **IBVS** (bildbasiert, Rainhard Wipp): Der Regelfehler wird direkt im Bild gebildet.
- **PBVS** (positionsbasiert, Merle Rehpenn): Der Regelfehler ist der Fehler der geschätzten Kamerapose.

![Demo S6: Bahnen und Kamerabilder beider Regler](results/demo_view.png)

*`demo both 6`: links die Simulation mit den Kamerabahnen (orange IBVS, blau PBVS), rechts die Bilder beider Regler am Ziel.*

## Schnellstart

Voraussetzung ist nur Docker mit `docker compose` (Docker Engine, Docker Desktop oder Colima), dazu einige GB Speicher. Alles andere steckt im Docker-Image.

ZIP entpacken und im entpackten Ordner **einen** Befehl ausführen:

```bash
bash run.sh demo ibvs 3           # Linux (X11) und WSL2
bash run.sh demo ibvs 3 --novnc   # Windows / macOS: Anzeige unter http://localhost:8080/vnc.html
```

Beim ersten Mal wird das Image gebaut (ca. 10 min). Rund 20 s nach dem Start beginnt die Bewegung. Es öffnen sich Gazebo (mit der Maus drehen und zoomen) und ein Fenster mit den Kamerabildern. Die Demo bleibt am Ende offen; eines der beiden Fenster schließen oder Strg+C beendet alles.

| Befehl                                | Wirkung                                                           |
| ------------------------------------- | ----------------------------------------------------------------- |
| `bash run.sh demo ibvs 3`           | ein Durchlauf mit IBVS oder `pbvs` von Startkonfiguration 1–8  |
| `bash run.sh demo both 6`           | erst IBVS, dann PBVS vom selben Start, beide Bahnen übereinander |
| `bash run.sh eval --headless`       | Evaluierung: 8 Starts × 2 Regler × 8 Verstärkungen, ca. 45 min |
| `bash run.sh robustness --headless` | Robustheitstests, ca. 6 min                                       |

Optionen: `--headless` ohne Fenster, `--nvidia` für Linux mit NVIDIA-GPU, `--novnc` für die Anzeige im Browser (Rendering auf der CPU, daher langsamer). Eigene Ergebnisse landen in `data/`, unsere abgegebenen liegen in [`results/`](results/).

## Methode

![Regelkreis von IBVS und PBVS](praesentation/regelkreis.png)

*Beide Regler teilen sich alles bis zur Pose. Erst das Regelgesetz unterscheidet IBVS und PBVS.*

### Merkmale und Pose (gemeinsam)

- **Referenz** (`reference.py`): Kamerabild in der Sollpose und die vier einmal angeklickten Tafelecken. Die Homographie Ecken → Tafel gibt jedem SIFT-Merkmal seine 3D-Koordinate (X, Y, 0) in mm.
- **Merkmale** (`features.py`): SIFT, Brute-Force-Matching (L2) mit Cross-Check, Deskriptordistanz < 200.
- **Pose** (`pose_estimation.py`): `solvePnPRansac` (3 px), danach Levenberg-Marquardt. Unter 15 Inliern oder 40 % Inlier-Anteil gilt die Pose als unzuverlässig.

SIFT und Keypoint-Matching, weil die Tafel texturiert ist: einige hundert Merkmale, robust gegen Drehung, Maßstab und Helligkeit, und bei Teilverdeckung bleiben genug übrig.

### Die zwei Regelgesetze

**IBVS:** mit normierten Bildkoordinaten `s` und den Sollpunkten `s*` aus dem Referenzbild

```
e = s − s*            ṡ = L · v_c            v_c = −λ · L⁺ · e
```

`L` ist die Interaktionsmatrix (2N × 6) aller Inlier-Punkte. Die Tiefe Z stammt aus der PnP-Pose; die Pose geht **nicht** in den Fehler ein.

**PBVS:** mit der Kameraposition `t` und -orientierung `R_wc` im Tafel-KS und der Sollpose `t*`, `R*`

```
e = (t* − t, θu)            v = λ · R_wcᵀ · (t* − t)            ω = λ · θu
```

`θu` ist der Drehfehler aus `R_wcᵀ R*` (Drehachse u, Winkel θ), `v` und `ω` sind die beiden Teile von `v_c`. Soll- und Istpose kommen aus derselben Pose-Schätzung. Das ist dasselbe Regelgesetz wie `v_c = −λ · L⁻¹ · e` aus der Vorlesung, dort ist der Fehler mit umgekehrtem Vorzeichen definiert.

### Von der Kamera zum Roboter

Die Regler berechnen, wie sich die Kamera bewegen soll (`v_c`). Der Roboter braucht dagegen Geschwindigkeiten für seine sechs Gelenke (`q̇`). Die Verbindung ist die Jacobi-Matrix `J` der Kette vom Roboterfuß bis zur Kamera (`world → camera_optical_frame`). Die Hand-Auge-Transformation steht in der URDF und ist Teil dieser Kette.

```
q̇ = Jᵀ · (J · Jᵀ + λ_d² · I)⁻¹ · v_c            λ_d = 0,01
```

Das ist die gedämpfte Pseudoinverse: Nahe einer Singularität verhindert `λ_d`, dass `q̇` sehr groß wird. `v_c` wird vorher ins Welt-KS gedreht, weil `J` dort aufgestellt ist. Die Gelenkgeschwindigkeiten gehen an `/forward_velocity_controller/commands` (`robot.py`).

### Sicherheit

| Situation                                                      | Verhalten                                           |
| -------------------------------------------------------------- | --------------------------------------------------- |
| Tafel nicht zuverlässig erkannt                               | sofort q̇ = 0; nach 1 s Abbruch (`STOPPED_LOST`) |
| Gelenk näher als 0,1 rad an der Grenze und in Richtung Grenze | q̇ = 0, `STOPPED_SAFETY`                         |
| Singularität (kleinster Singulärwert von J < 0,02)           | q̇ = 0, `STOPPED_SAFETY`                         |
| keine Kamerabilder seit 1 s, Strg+C                            | q̇ = 0                                             |

**Warum anhalten statt weiterfahren oder suchen?** Ohne Erkennung gibt es keine Information, welche Richtung richtig wäre. Jede Bewegung wäre blind. Stehenbleiben ist sicher, und bei kurzen Aussetzern regelt der Roboter danach weiter.

### Parameter

| Parameter                                       | Wert                 | Begründung                                                                              |
| ----------------------------------------------- | -------------------- | ---------------------------------------------------------------------------------------- |
| `gain` λ                                     | 2 1/s                | in 2–11 s im Ziel, höheres λ bringt kaum noch Zeit (siehe [Wahl von λ](#wahl-von-λ)) |
| `max_linear_speed` / `max_angular_speed`    | 0,05 m/s / 0,3 rad/s | ruhige Bewegung, Tafel bleibt im Bild                                                    |
| `max_joint_speed`                             | 0,5 rad/s            | weit unter den Grenzen des UR5e                                                          |
| `joint_limit_margin` / `sigma_min_stop`     | 0,1 rad / 0,02       | Sicherheitsabstand                                                                       |
| `lost_timeout`                                | 1 s                  | überbrückt kurze Aussetzer, hält sonst dauerhaft an                                   |
| PBVS `tol_translation` / `tol_rotation_deg` | 2 mm / 0,5°         | gemittelt über `settle_frames` = 10 Bilder                                            |
| IBVS `tol_image_px`                           | 2 px                 | gemittelt über 10 Bilder                                                                |

Alle Grenzen wirken mit einem gemeinsamen Faktor auf den ganzen Vektor, die Richtung bleibt erhalten.

## Evaluierung

`vs_common/evaluate.py` fährt alle Durchläufe automatisch, zeichnet pro Kamerabild eine Zeile auf und berechnet Kennzahlen und Diagramme. Die Ground Truth wird **nur** zum Anfahren der Startposen und zur Auswertung verwendet; die Regler abonnieren keine Ground-Truth-Topics. S1–S8 sind die Startkonfigurationen der FH (`vs_sim/config/targets.yaml`).

**Erfolg:** Der Regler meldet `CONVERGED` und der echte Endfehler ist kleiner als **5 mm und 1°** (5 mm bei 30 cm Abstand sind etwa 9 px im Bild: klar erreicht oder klar verfehlt).

### Ergebnisse

Mittelwerte über die erfolgreichen Durchläufe (`results/summary_by_gain.csv`). IBVS erreicht bei jedem λ 7/8, PBVS 8/8.

| λ [1/s]    | IBVS t [s]    | IBVS e_t [mm]  | IBVS e_r [°]  | PBVS t [s]    | PBVS e_t [mm]  | PBVS e_r [°]  |
| ----------- | ------------- | -------------- | -------------- | ------------- | -------------- | -------------- |
| 0,1         | 36,0          | 2,84           | 0,56           | 43,8          | 1,31           | 0,38           |
| 0,3         | 12,2          | 2,72           | 0,53           | 15,0          | 1,26           | 0,37           |
| 0,6         | 6,6           | 2,53           | 0,49           | 8,2           | 1,17           | 0,34           |
| 1           | 4,7           | 2,30           | 0,44           | 5,8           | 1,11           | 0,32           |
| **2** | **3,5** | **1,93** | **0,37** | **4,3** | **0,90** | **0,25** |
| 5           | 3,1           | 0,57           | 0,11           | 3,8           | 0,33           | 0,07           |
| 10          | 3,1           | 0,62           | 0,12           | 3,7           | 0,39           | 0,07           |
| 20          | 3,1           | 1,08           | 0,18           | 3,8           | 0,86           | 0,18           |

![Vergleich pro Startkonfiguration](results/plots/vergleich_starts_gain2.00.png)

![Trajektorien im Bild](results/plots/trajektorien_bild_gain2.00.png)

![Kamerabahnen](results/plots/trajektorien_3d_gain2.00.png)

Die Vergleichsbilder zeigen λ = 2. Für jeden Durchlauf mit λ = 2 liegt in `results/plots/runs/` ein Diagramm mit Regelfehler, Merkmalsfehler, Geschwindigkeiten, Merkmalstrajektorie und 3D-Bahn.

### IBVS gegen PBVS

IBVS führt die Bildpunkte fast gerade, PBVS führt die Kamera gerade und die Bildpunkte auf Bögen. PBVS erreicht alle acht Starts. Die Endfehler sind nur eingeschränkt vergleichbar, weil die Abbruchkriterien verschieden sind (2 mm / 0,5° gegen 2 px).

**S6 (90° um die optische Achse).** Gerade Linien im Bild kann die Kamera bei einer Drehung nur erreichen, indem sie zurückweicht (Camera Retreat): Die IBVS-Bahn ist 5,1-mal so lang wie die Luftlinie. Dafür bleibt die Tafel mindestens 82 px vom Bildrand entfernt, bei PBVS nur 12 px.

**S7 (170°): Warum IBVS scheitert.** IBVS will jeden Bildpunkt auf gerader Linie zu seinem Ziel bringen. Bei einer Drehung um θ geht diese Linie im Abstand cos(θ/2) an der Bildmitte vorbei, und näher zur Mitte heißt: Kamera weiter weg, ungefähr Z ≈ Z*/cos(θ/2). Für 90° sind das etwa 42 cm, für 170° über 3 m. Der UR5e reicht 85 cm: Nach 9 s ist der Arm fast gestreckt und der Regler stoppt wegen der Singularität (`STOPPED_SAFETY`). Das passiert bei jedem λ von 0,1 bis 20 und auch, wenn man den Lauf einzeln startet. Abhilfe wäre ein hybrides Verfahren (2½D), das die Drehung getrennt regelt.

### Wahl von λ

Beide Regler wurden mit denselben acht Werten gefahren. Der Bereich endet dort, wo ein höheres λ keinen Vorteil mehr bringt.

![Einfluss der Verstärkung](results/plots/vergleich_verstaerkung.png)

| Bereich     | Beobachtung (IBVS und PBVS)                                                                                    |
| ----------- | -------------------------------------------------------------------------------------------------------------- |
| λ = 0,1    | stabil, aber 36–44 s pro Durchlauf                                                                            |
| λ ≤ 1     | Fehler fällt exponentiell, die Zeit sinkt etwa mit 1/λ                                                       |
| λ = 2–5   | die Geschwindigkeitsgrenzen bremsen den Anfang, ab 5 bleibt die Zeit bei 3–4 s                                |
| λ = 10–20 | nicht schneller, Endfehler steigt wieder, PBVS fährt bei λ = 20 keine saubere Gerade mehr (Bahn/Gerade 1,06) |

Die maximale Gelenkbeschleunigung wächst dabei ständig: von etwa 0,1 rad/s² (λ = 0,3) über 0,4 (λ = 1) und 1,1 (λ = 5) auf über 4 rad/s² (λ = 20).

**Warum bringt großes λ nichts?** Geregelt wird in Schritten von T ≈ 37 ms. Pro Schritt baut der Roboter etwa den Anteil λ·T des Fehlers ab: 7 % bei λ = 2, aber 74 % bei λ = 20 und über 100 % (Überschwingen) bei einzelnen längeren Schritten.

**Warum λ = 2?** Unser Kriterium: der kleinste getestete Wert, bei dem beide Regler höchstens 20 % länger brauchen als die kürzeste gemessene Zeit (IBVS 3,5 gegen 3,1 s, PBVS 4,3 gegen 3,7 s; λ = 1 liegt noch über 50 % darüber). Oberhalb davon bremsen die Geschwindigkeitsgrenzen: λ = 5 spart nur noch rund 0,5 s, verlangt aber fast die doppelte Gelenkbeschleunigung (1,1 gegen 0,6 rad/s²). Mit λ·T ≈ 0,07 bleibt viel Abstand zum Schwingen. Einschränkung: Die Simulation hat keine Antriebslatenz und kaum Rauschen, an einem echten Roboter würden wir mit kleinerem λ beginnen. Der noch kleinere Endfehler ab λ = 5 kommt vor allem vom Abbruchkriterium: Während der 10 Bilder der Mittelung nähert sich der Roboter weiter an.

### Rechenzeit und Reglerfrequenz

Der Regler hat keinen eigenen Takt: **Jedes verarbeitete Kamerabild** ergibt einen Geschwindigkeitsbefehl. Schneller zu regeln wäre sinnlos, weil neue Information nur mit den Bildern kommt (30 Hz). Der `forward_velocity_controller` läuft mit 500 Hz und hält den letzten Befehl bis zum nächsten.

| Im Regelkreis (alle Läufe der Evaluierung) | IBVS       | PBVS       |
| ------------------------------------------- | ---------- | ---------- |
| Rechenzeit pro Bild, Median / 95 %          | 30 / 35 ms | 31 / 38 ms |
| erreichte Reglerfrequenz im Mittel          | 27 Hz      | 28 Hz      |
| ausgelassene Bilder                         | 10 %       | 9 %        |

Die Rechenzeit liegt knapp unter dem Bildabstand von 33 ms; dauert ein Bild länger, wird eines übersprungen. Das reicht: Zwischen zwei Befehlen bewegt sich die Kamera höchstens 1,9 mm und 0,6°, und mit λ·T ≈ 0,07 ist die Abtastung weiterhin viel schneller als die Regelung selbst.

Vergleich der Detektoren auf je einem Kamerabild pro Start (`ros2 run vs_common timing`, Median aus 30 Wiederholungen, CPU Ryzen 9 5900X, OpenCV ohne CUDA, Werte in `results/timing/`):

| Detektor | Merkmale + Matching + Pose       | Inlier | brauchbare Bilder | Posenfehler      |
| -------- | -------------------------------- | ------ | ----------------- | ---------------- |
| SIFT     | 35 + 0,3 + 1,0 = **36 ms** | 156    | 8/8               | **2,2 mm** |
| AKAZE    | 24 + 0,2 + 1,5 = 26 ms           | 107    | 8/8               | 3,8 mm           |
| ORB      | 3 + 1,2 + 1,7 = 6 ms             | 329    | 6/8               | 3,5 mm           |

![Rechenzeit](results/timing/timing.png)

**Wir bleiben bei SIFT:** am genauesten und auf allen Bildern brauchbar (Fehler < 10 mm). ORB wäre sechsmal schneller, versagt aber auf zwei von acht Bildern. Die Schwellen für Referenzauswahl und Matching sind auf SIFT abgestimmt; ORB und AKAZE wurden nicht eigens optimiert.

## Robustheit

Der Node `disturb` verändert das Kamerabild, die Regler bleiben unverändert. Start S3, λ = 2, ein Durchlauf pro Bedingung und Regler (`results/robustness/robustness.csv`).

| Störung                                                              | PBVS                        | IBVS                        |
| --------------------------------------------------------------------- | --------------------------- | --------------------------- |
| Helligkeit 150 % und 50 %, Schattenverlauf bis 20 %, Rauschen σ = 20 | erreicht                    | erreicht                    |
| 25 % und 50 % der Tafelbreite verdeckt                                | erreicht                    | erreicht                    |
| Bild 0,5 s schwarz (1 s nach Regelbeginn)                             | angehalten, danach erreicht | angehalten, danach erreicht |
| Start in 60 cm und 70 cm Abstand                                      | erreicht                    | erreicht                    |
| Helligkeit 15 %, 75 % verdeckt, Bild dauerhaft schwarz                | `STOPPED_LOST`            | `STOPPED_LOST`            |

![Robustheit](results/robustness/robustness.png)

In allen Bildern ohne gültige Pose war die gesendete Gelenkgeschwindigkeit 0. Die Grenzen sind bei beiden Reglern gleich, weil sie sich die Merkmalserkennung teilen. Bei größerem Abstand steigt der Endfehler von IBVS bis 2,8 mm, bleibt aber in der Toleranz. Die Störungen werden im Bild erzeugt, nicht in der Beleuchtung der Simulation.

## Grenzen des Ansatzes

Beide Regler brauchen eine texturierte, ebene und bekannte Tafel. IBVS braucht eine Tiefenschätzung und versagt bei großen Drehungen um die optische Achse; PBVS hängt direkt von Pose und Kamerakalibrierung ab und achtet nicht darauf, ob das Ziel im Bild bleibt. Jede Konfiguration wurde einmal gefahren, die Werte zeigen also keine Streuung.

## Für Entwickler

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

Weitere Terminals: `docker exec -it $(docker ps -qf ancestor=vs-sim:jazzy | head -1) bash`. Die Regler starten gesperrt (`IDLE`) und senden nichts. Freigabe mit `ros2 service call /ibvs/enable std_srvs/srv/SetBool "{data: true}"`, Zustand auf `/ibvs/status` (PBVS analog). Parameter z. B. `--ros-args -p gain:=0.5 -p dry_run:=true`.

### Projektstruktur

```
run.sh                     Start mit einem Befehl
student_ws/src/
  vs_common/               gemeinsam: Merkmale, Pose, Jacobi-Matrix, Evaluierung, Robustheit, Anzeige
  vs_ibvs/                 IBVS-Regler
  vs_pbvs/                 PBVS-Regler
results/                   Rohdaten (runs/), Kennzahlen, Diagramme, Robustheit, Rechenzeiten
praesentation/             Folien
vs_sim/, Dockerfile, docker*, run_headless_test.sh, README_FH.md, docs/
                           Simulationsumgebung der FH
```

Die Simulationsumgebung der FH ist unverändert, mit einer Ausnahme: Im `Dockerfile` sind `python3-matplotlib` (Diagramme) und `python3-pyqt5` (Anzeige) ergänzt.

## Quellen und Hilfsmittel

- Eigene Hausübungen HÜ 2 (Pose Estimation) und HÜ 3 (IBVS) dieser Lehrveranstaltung, für die Simulation angepasst
- Simulationsumgebung der FH: `TW-Robotics/MVSR`, `Lab/VisualServoing`
- Vorlesungsfolien und Colab-Notebook dieser Lehrveranstaltung (PBVS-Regelgesetz)
- F. Chaumette, S. Hutchinson: Visual Servo Control, Part I und II, IEEE Robotics & Automation Magazine, 2006/2007
- D. Lowe: Distinctive Image Features from Scale-Invariant Keypoints, IJCV 2004
- Bibliotheken: OpenCV, NumPy, Matplotlib, PyYAML, ROS 2 Jazzy, Gazebo Harmonic
- KI-Hilfsmittel: Claude (Anthropic) zur Unterstützung bei Programmierung, Fehlersuche, Auswertung und Dokumentation
