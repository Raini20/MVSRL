"""Evaluierung: alle Durchläufe ausführen, Kennzahlen berechnen, Diagramme erstellen.

Im Container (Simulation und die Regler-Nodes müssen laufen):

    ros2 run vs_common evaluate                                   # alles: 8 Starts × Regler × λ
    ros2 run vs_common evaluate --controllers pbvs --gains 0.3    # Auswahl
    ros2 run vs_common evaluate --skip-existing               # abgebrochene Evaluierung fortsetzen
    ros2 run vs_common evaluate --analyze-only                    # nur auswerten, nichts fahren

Ergebnisse in data/results/ (im Container ~/vs_data/results/):
    runs/<regler>_<start>_gain<λ>.csv   Aufzeichnung pro Durchlauf (vs_common.experiment)
    summary.csv                         Kennzahlen pro Durchlauf (vs_common.metrics)
    summary_by_gain.csv                 Erfolgsrate und Mittelwerte pro Regler und λ
    plots/runs/*.png                    ein Diagramm pro Durchlauf
    plots/trajektorien_*.png            Kamerabahn und Bildmerkmale, Regler im Vergleich
    plots/vergleich_starts_*.png        Kennzahlen pro Startkonfiguration, Regler im Vergleich
    plots/vergleich_fehler_*.png        Fehlerverlauf pro Startkonfiguration, Regler im Vergleich
    plots/vergleich_verstaerkung.png    Einfluss von λ, Regler im Vergleich

Die Auswertung (--analyze-only) braucht kein ROS, nur numpy und matplotlib.
"""

import argparse
import os
import sys
import time

from vs_common.metrics import (SUMMARY_FIELDS, aggregate, compute_metrics, format_table,
                               load_runs, success_tol_deg, success_tol_mm, write_csv)

# --- PARAMETER ---
# bis 1 fein abgestuft, darüber bis dorthin, wo höheres λ nichts mehr bringt
default_gains = [0.1, 0.3, 0.6, 1.0, 2.0, 5.0, 10.0, 20.0]
default_starts = list(range(1, 9))
compare_gain = 0.3          # λ für den Vergleich der Regler pro Startkonfiguration

RESULTS_DIR = os.path.join(os.path.expanduser("~/vs_data"), "results")


# ---------------------------------------------------------------------- Durchläufe fahren
def run_all(controllers, starts, gains, timeout, skip_existing):
    import rclpy

    from vs_common.experiment import RESULTS_DIR as RUNS_DIR
    from vs_common.experiment import Experiment
    from vs_sim.motion import RobotMover

    rclpy.init()
    mover = RobotMover("vs_evaluate_mover")
    experiment = Experiment()
    try:
        # nur Regler verwenden, deren Node läuft
        available = []
        for controller in controllers:
            if experiment.enable_clients[controller].wait_for_service(timeout_sec=3.0):
                available.append(controller)
            else:
                print(f"Regler {controller} läuft nicht (/{controller}/enable fehlt), "
                      "wird übersprungen")
        if not available:
            print("Kein Regler erreichbar. Zuerst z. B. 'ros2 run vs_pbvs servo_node' starten.")
            return

        plan = [(c, g, s) for c in available for g in gains for s in starts]
        print(f"{len(plan)} Durchläufe: Regler {available}, λ {gains}, Starts {starts}")
        wall_start = time.monotonic()

        for k, (controller, gain, start) in enumerate(plan, 1):
            _, start_name = mover.resolve_start(start)
            csv_path = os.path.join(RUNS_DIR, f"{controller}_{start_name}_gain{gain:.2f}.csv")
            if skip_existing and os.path.exists(csv_path):
                print(f"[{k}/{len(plan)}] {controller} {start_name} λ={gain:g}: "
                      "vorhanden, übersprungen")
                continue
            print(f"[{k}/{len(plan)}] {controller} {start_name} λ={gain:g} ...")
            try:
                result = experiment.run(mover, controller, start, gain, timeout)
                last = result["rows"][-1] if result["rows"] else None
                info = (f"{last['t_run']:.1f} s, {last['gt_et'] * 1000:.2f} mm"
                        if last else "keine Daten")
                print(f"    -> {result['outcome']} ({info})")
            except RuntimeError as e:
                print(f"    -> Fehler: {e}")
                experiment.disable_all()

        print(
            f"Alle Durchläufe fertig nach {(time.monotonic() - wall_start) / 60:.1f} min "
            "(Wanduhr)")
    finally:
        experiment.disable_all()
        experiment.destroy_node()
        mover.destroy_node()
        rclpy.try_shutdown()


# ---------------------------------------------------------------------- Auswertung
def analyze(results_dir, plot_runs=True):
    runs_dir = os.path.join(results_dir, "runs")
    if not os.path.isdir(runs_dir):
        print(f"Keine Durchläufe in {runs_dir}")
        return
    runs = load_runs(runs_dir)
    if not runs:
        print(f"Keine Durchläufe in {runs_dir}")
        return

    summary = [compute_metrics(run) for run in runs]
    by_gain = aggregate(summary)
    write_csv(os.path.join(results_dir, "summary.csv"), summary, SUMMARY_FIELDS)
    write_csv(os.path.join(results_dir, "summary_by_gain.csv"), by_gain)

    print(f"\nKennzahlen pro Durchlauf (Erfolg: konvergiert und echter Endfehler "
          f"< {success_tol_mm:g} mm, < {success_tol_deg:g}°)")
    print(format_table(summary, [
        ("controller", "Regler", ""), ("start", "Start", ""), ("gain", "λ", ".2f"),
        ("outcome", "Ergebnis", ""), ("t_conv", "t [s]", ".1f"),
        ("final_err_mm", "e_t [mm]", ".2f"), ("final_err_deg", "e_r [°]", ".2f"),
        ("final_feature_px", "e_s [px]", ".2f"), ("path_ratio", "Bahn/Gerade", ".3f"),
        ("min_border_px", "Rand [px]", ".0f"),
    ]))
    print("\nPro Regler und λ")
    print(format_table(by_gain, [
        ("controller", "Regler", ""), ("gain", "λ", ".2f"), ("runs", "Läufe", "d"),
        ("success_rate", "Erfolg", ".0%"), ("t_conv_mean", "t [s]", ".1f"),
        ("final_err_mm_mean", "e_t [mm]", ".2f"), ("final_err_deg_mean", "e_r [°]", ".2f"),
        ("final_feature_px_mean", "e_s [px]", ".2f"), ("path_ratio_mean", "Bahn/Gerade", ".3f"),
        ("failed_starts", "fehlgeschlagen", ""),
    ]))

    try:
        from vs_common import plots
    except ImportError:
        print("\nmatplotlib fehlt, keine Diagramme "
              "(im Container: apt-get install -y python3-matplotlib)")
        return

    plots_dir = os.path.join(results_dir, "plots")
    if plot_runs:
        for run, metrics in zip(runs, summary):
            if run["data"]:
                name = os.path.splitext(os.path.basename(run["path"]))[0]
                plots.plot_run(run, metrics, os.path.join(plots_dir, "runs", f"{name}.png"))
    gains = sorted({r["gain"] for r in runs})
    gain = min(gains, key=lambda g: abs(g - compare_gain))
    created = plots.plot_trajectories(runs, gain, plots_dir)
    created += plots.plot_errors_over_time(runs, gain, plots_dir)
    for path in (plots.plot_start_comparison(summary, gain, plots_dir),
                 plots.plot_gain_study(runs, summary, plots_dir)):
        if path:
            created.append(path)
    print(f"\nDiagramme in {plots_dir}")
    for path in created:
        print(f"  {os.path.basename(path)}")


def parse_starts(text):
    """'1-8' oder '1,3,7' -> Liste von Nummern."""
    starts = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            starts.extend(range(int(a), int(b) + 1))
        else:
            starts.append(int(part))
    return starts


def main(argv=None):
    argv = argv if argv is not None else sys.argv
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(argv)
    except ImportError:
        pass   # Auswertung außerhalb von ROS

    ap = argparse.ArgumentParser(description="Evaluierung von IBVS und PBVS.")
    ap.add_argument("--controllers", nargs="+", default=["pbvs", "ibvs"], choices=["pbvs", "ibvs"])
    ap.add_argument("--starts", type=parse_starts,
                    default=default_starts, help="z. B. 1-8 oder 1,3,7")
    ap.add_argument("--gains", type=float, nargs="+", default=default_gains)
    ap.add_argument("--timeout", type=float, default=60.0, help="s Simulationszeit pro Durchlauf")
    ap.add_argument("--skip-existing", action="store_true",
                    help="vorhandene Durchläufe nicht wiederholen")
    ap.add_argument("--analyze-only", action="store_true", help="nur auswerten, keine Durchläufe")
    ap.add_argument("--no-run-plots", action="store_true",
                    help="keine Einzeldiagramme pro Durchlauf")
    ap.add_argument("--results", default=RESULTS_DIR, help="Ergebnisordner für die Auswertung")
    args = ap.parse_args(argv[1:])

    if not args.analyze_only:
        run_all(args.controllers, args.starts, args.gains, args.timeout, args.skip_existing)
    analyze(args.results, plot_runs=not args.no_run_plots)


if __name__ == "__main__":
    main()
