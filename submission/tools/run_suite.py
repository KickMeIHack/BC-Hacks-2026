#!/usr/bin/env python3
"""Benchmark the controller over many generated scenarios.

For every (difficulty, seed) pair this generates a practice scenario with the
organisers' benchmark.py, runs our controller and the provided sample
controller for comparison (skip it with --no-sample), evaluates both and
prints a summary.

    python tools/run_suite.py --benchmark ../autonomous_control_benchmark \
        --seeds 1-20 --difficulties easy medium hard \
        --out results/benchmark_summary.md

Every finished run is also written straight away to results/live/ (runs.csv,
validation.csv and status.json). Unless --no-dashboard is given, the live
dashboard is started in the background (if it is not already running) and
opened in a new browser tab; it redraws within a couple of seconds of each
run and keeps showing the last run after this script ends.

Scenarios run in parallel, one per CPU core by default (--jobs N to change,
--jobs 1 for one at a time); results are the same either way.

Relative paths (--out, --live-dir, --params) are relative to the submission
folder, so this can be started from any directory.
"""
from __future__ import annotations

import argparse
import csv
import io
import json
import os
import statistics
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request
import webbrowser
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
CATEGORIES = ["target_selection", "drivetrain_control", "launcher_tracking",
              "firing_decisions", "safety_compliance", "robustness_execution"]


def parse_seeds(text: str):
    """'1-5,8' -> [1, 2, 3, 4, 5, 8]. Shared with check_compliance.py."""
    seeds = []
    for part in text.split(","):
        lo, _, hi = part.partition("-")
        seeds.extend(range(int(lo), int(hi or lo) + 1))
    return seeds


def run(cmd, cwd):
    result = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError(f"{' '.join(map(str, cmd))} failed:\n{result.stdout}\n{result.stderr}")
    return result


def evaluate_one(benchmark: Path, workdir: Path, controller_cmd, label: str) -> dict:
    run([sys.executable, str(benchmark / "benchmark.py"), "run", "--config", "interface_config.json",
         "--commands", f"commands_{label}.csv", "--"] + controller_cmd, workdir)
    run([sys.executable, str(benchmark / "benchmark.py"), "evaluate",
         "--commands", f"commands_{label}.csv", "--report-json", f"report_{label}.json",
         "--report-txt", f"report_{label}.txt"], workdir)
    return json.loads((workdir / f"report_{label}.json").read_text(encoding="utf-8"))


RUN_FIELDS = (["controller", "difficulty", "seed", "total_score"] + CATEGORIES
              + ["shots_requested", "successful_shots", "safety_violations"])
VALIDATION_FIELDS = ["controller", "total_score"] + CATEGORIES + [
    "shots_requested", "successful_shots", "safety_violations"]


def report_row(report: dict, **identity) -> dict:
    """Flatten one benchmark report into a CSV row."""
    return {**identity, "total_score": report["total_score"],
            **{c: report["categories"][c]["score"] for c in CATEGORIES},
            "shots_requested": report["shots_requested"], "successful_shots": report["successful_shots"],
            "safety_violations": report["safety_violations"]}


class LiveResults:
    """Results the live dashboard reads. Every write replaces the file atomically,
    so the dashboard never sees a half-written file."""

    def __init__(self, folder: Path, total_runs: int):
        self.folder = folder
        self.total = total_runs
        self.runs, self.validation = [], []
        self._lock = threading.Lock()          # runs finish on several threads at once
        folder.mkdir(parents=True, exist_ok=True)
        self._write_csv("runs.csv", RUN_FIELDS, [])
        self._write_csv("validation.csv", VALIDATION_FIELDS, [])
        self.status("running")

    def _replace(self, name: str, text: str) -> None:
        tmp = self.folder / (name + ".tmp")
        tmp.write_text(text, encoding="utf-8", newline="")
        # On Windows the replace fails while another process has the file open
        # (the dashboard reading it, an editor, antivirus). That is brief: retry.
        for attempt in range(40):
            try:
                os.replace(tmp, self.folder / name)
                return
            except PermissionError:
                time.sleep(0.025 * (attempt + 1) if attempt < 10 else 0.25)
        # Still locked after ~8 s: skip this update rather than stop the benchmark.
        # The next update rewrites the whole file, so the dashboard catches up.
        print(f"warning: could not update {self.folder / name} (file in use); continuing", file=sys.stderr)

    def _write_csv(self, name: str, fields, rows) -> None:
        buf = io.StringIO()
        writer = csv.DictWriter(buf, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
        self._replace(name, buf.getvalue())

    def status(self, state: str) -> None:
        with self._lock:
            self._write_status(state)

    def _write_status(self, state: str) -> None:
        self._replace("status.json", json.dumps({
            "state": state, "completed_runs": len(self.runs), "total_runs": self.total}, indent=2))

    def add_run(self, row: dict) -> None:
        with self._lock:
            self.runs.append(row)
            self._write_csv("runs.csv", RUN_FIELDS, self.runs)
            self._write_status("running")

    def add_validation(self, row: dict) -> None:
        with self._lock:
            self.validation.append(row)
            self._write_csv("validation.csv", VALIDATION_FIELDS, self.validation)
            self._write_status("running")


def _get_json(port: int, path: str):
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}", timeout=0.5) as res:
            return json.loads(res.read().decode())
    except Exception:
        return None


def _dashboard_at(port: int) -> bool:
    """True if any copy of our dashboard server answers on this port."""
    version = _get_json(port, "/api/version")
    return isinstance(version, dict) and "runs.csv" in version


def _same_path(a: str, b: Path) -> bool:
    return os.path.normcase(os.path.abspath(a)) == os.path.normcase(os.path.abspath(b))


def _dashboard_serves(port: int, live_dir: Path) -> bool:
    """True if the dashboard on this port is this checkout's, watching live_dir.
    An older or moved copy (e.g. from another folder) would show stale data or no page."""
    info = _get_json(port, "/api/info")
    return (isinstance(info, dict)
            and _same_path(info.get("page", ""), HERE / "tools" / "dashboard" / "index.html")
            and _same_path(info.get("live_dir", ""), live_dir))


def _stop_dashboard(port: int) -> None:
    try:
        req = urllib.request.Request(f"http://127.0.0.1:{port}/api/shutdown", data=b"", method="POST")
        urllib.request.urlopen(req, timeout=2).read()
    except Exception:
        return
    for _ in range(30):                       # wait for the port to be released
        if _port_free(port):
            return
        time.sleep(0.1)


def _port_free(port: int) -> bool:
    import socket
    with socket.socket() as sock:
        return sock.connect_ex(("127.0.0.1", port)) != 0


def open_dashboard(live_dir: Path, first_port: int = 8000) -> None:
    """Start the live dashboard in the background if needed, then open it in a new tab."""
    live_dir = Path(live_dir).resolve()
    port = None
    for candidate in range(first_port, first_port + 10):
        if _dashboard_at(candidate):
            if _dashboard_serves(candidate, live_dir):   # already running for this folder: reuse it
                port = candidate
                break
            # A dashboard from another copy of the project (or an older version): replace it.
            print(f"Replacing a stale dashboard on port {candidate}.")
            _stop_dashboard(candidate)
        if _port_free(candidate):
            kwargs = {"stdin": subprocess.DEVNULL, "stdout": subprocess.DEVNULL, "stderr": subprocess.DEVNULL}
            if os.name == "nt":               # keeps running after this script and its console close
                kwargs["creationflags"] = subprocess.DETACHED_PROCESS | subprocess.CREATE_NEW_PROCESS_GROUP
            else:
                kwargs["start_new_session"] = True
            subprocess.Popen([sys.executable, str(HERE / "tools" / "dashboard.py"), "--port", str(candidate),
                              "--live-dir", str(live_dir), "--no-browser"], **kwargs)
            for _ in range(50):
                if _dashboard_serves(candidate, live_dir):
                    port = candidate
                    break
                time.sleep(0.1)
            break
    if port is None:
        print("warning: could not start the live dashboard; run python tools/dashboard.py", file=sys.stderr)
        return
    url = f"http://127.0.0.1:{port}/"
    stop = "python tools/dashboard.py --stop" + ("" if port == 8000 else f" --port {port}")
    print(f"Live dashboard: {url}  (stop it with: {stop})")
    webbrowser.open_new_tab(url)


def _in_submission(path: str) -> Path:
    """Resolve a relative path against the submission folder, whatever the working directory."""
    p = Path(path)
    return p if p.is_absolute() else HERE / p


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--benchmark", default=str(HERE.parent / "autonomous_control_benchmark"))
    p.add_argument("--seeds", default="1-10")
    p.add_argument("--difficulties", nargs="+", default=["easy", "medium", "hard"])
    p.add_argument("--params", default=str(HERE / "controller_config.json"))
    p.add_argument("--no-sample", action="store_true",
                   help="skip the organisers' sample controller (it is compared by default)")
    p.add_argument("--compare-sample", action="store_true", help=argparse.SUPPRESS)  # old flag, now the default
    p.add_argument("--out", help="write a markdown summary here")
    p.add_argument("--live-dir", default=str(HERE / "results" / "live"),
                   help="folder the live dashboard watches (default: results/live)")
    p.add_argument("--no-live", action="store_true", help="do not write live dashboard files")
    p.add_argument("--no-dashboard", action="store_true", help="do not start or open the live dashboard")
    p.add_argument("--port", type=int, default=8000, help="first port to try for the live dashboard")
    p.add_argument("--jobs", "-j", type=int, default=os.cpu_count() or 1,
                   help="scenarios to run at once (default: number of CPU cores; 1 = one at a time)")
    args = p.parse_args()
    args.params = str(_in_submission(args.params))
    args.live_dir = str(_in_submission(args.live_dir))
    if args.out:
        args.out = str(_in_submission(args.out))

    benchmark = Path(args.benchmark).resolve()
    ours = [sys.executable, str(HERE / "controller.py"), "{observations}", "{commands}", "{config}",
            "--params", str(Path(args.params).resolve())]
    sample = [sys.executable, str(benchmark / "sample_controller.py"), "{observations}", "{commands}", "{config}"]
    labels = {"ours": ours}
    if not args.no_sample:
        labels["sample"] = sample

    seeds = parse_seeds(args.seeds)
    live = None if args.no_live else LiveResults(
        Path(args.live_dir), len(args.difficulties) * len(seeds) * len(labels))
    if live and not args.no_dashboard:
        open_dashboard(Path(args.live_dir), args.port)
    try:
        results = run_all(args, benchmark, labels, seeds, live)
    except BaseException:
        if live:
            live.status("failed")
        raise
    if live:
        live.status("done")
    print_summary(args, results)
    return 0


def run_all(args, benchmark: Path, labels: dict, seeds, live) -> dict:
    results = {label: {} for label in labels}
    with tempfile.TemporaryDirectory() as tmp:
        # The provided validation scenario first, if the benchmark package has one.
        if live and (benchmark / "observations.csv").exists() and (benchmark / "ground_truth.csv").exists():
            workdir = Path(tmp) / "validation"
            workdir.mkdir()
            for name in ("interface_config.json", "observations.csv", "ground_truth.csv"):
                (workdir / name).write_bytes((benchmark / name).read_bytes())
            for label, cmd in labels.items():
                live.add_validation(report_row(evaluate_one(benchmark, workdir, cmd, label), controller=label))

        def scenario(difficulty: str, seed: int) -> dict:
            # Each scenario has its own folder, so scenarios can run side by side.
            workdir = Path(tmp) / f"{difficulty}_{seed}"
            workdir.mkdir()
            (workdir / "interface_config.json").write_bytes(
                (benchmark / "interface_config.json").read_bytes())
            run([sys.executable, str(benchmark / "benchmark.py"), "generate", "--seed", str(seed),
                 "--difficulty", difficulty], workdir)
            reports = {}
            for label, cmd in labels.items():
                reports[label] = evaluate_one(benchmark, workdir, cmd, label)
                if live:
                    live.add_run(report_row(reports[label], controller=label, difficulty=difficulty, seed=seed))
            return reports

        jobs = [(d, s) for d in args.difficulties for s in seeds]
        pool = ThreadPoolExecutor(max_workers=max(1, args.jobs))
        try:
            futures = [pool.submit(scenario, d, s) for d, s in jobs]
            # Collect in scenario order so the summary is the same however the runs interleave.
            for (difficulty, _), future in zip(jobs, futures):
                for label, report in future.result().items():
                    results[label].setdefault(difficulty, []).append(report)
        except BaseException:
            pool.shutdown(wait=True, cancel_futures=True)   # stop queued scenarios, let running ones end
            raise
        pool.shutdown()
    return results


def print_summary(args, results: dict) -> None:
    lines = ["| Controller | Difficulty | Runs | Mean total | Max total | Min total | "
             + " | ".join(c.replace("_", " ") for c in CATEGORIES)
             + " | Shots | Good shots | Safety violations |",
             "|" + "---|" * (9 + len(CATEGORIES))]
    for label, by_difficulty in results.items():
        for difficulty, reports in by_difficulty.items():
            totals = [r["total_score"] for r in reports]
            cats = [statistics.mean(r["categories"][c]["score"] for r in reports) for c in CATEGORIES]
            lines.append(
                f"| {label} | {difficulty} | {len(reports)} | {statistics.mean(totals):.2f} | "
                f"{max(totals):.2f} | {min(totals):.2f} | "
                + " | ".join(f"{c:.2f}" for c in cats) + " | "
                f"{sum(r['shots_requested'] for r in reports)} | "
                f"{sum(r['successful_shots'] for r in reports)} | "
                f"{sum(r['safety_violations'] for r in reports)} |")
    table = "\n".join(lines)
    print(table)
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(
            f"# Benchmark summary\n\nSeeds: `{args.seeds}`\n\n{table}\n", encoding="utf-8")


if __name__ == "__main__":
    sys.exit(main())
