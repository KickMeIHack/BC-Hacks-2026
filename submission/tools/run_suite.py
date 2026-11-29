#!/usr/bin/env python3
"""Benchmark the controller over many generated scenarios.

For every (difficulty, seed) pair this generates a practice scenario with the
organisers' benchmark.py, runs our controller (and optionally the provided
sample controller for comparison), evaluates both and prints a summary.

    python tools/run_suite.py --benchmark ../autonomous_control_benchmark \
        --seeds 1-20 --difficulties easy medium hard --compare-sample \
        --out results/benchmark_summary.md
"""
from __future__ import annotations

import argparse
import json
import statistics
import subprocess
import sys
import tempfile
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


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--benchmark", default=str(HERE.parent / "autonomous_control_benchmark"))
    p.add_argument("--seeds", default="1-10")
    p.add_argument("--difficulties", nargs="+", default=["easy", "medium", "hard"])
    p.add_argument("--params", default=str(HERE / "controller_config.json"))
    p.add_argument("--compare-sample", action="store_true")
    p.add_argument("--out", help="write a markdown summary here")
    args = p.parse_args()

    benchmark = Path(args.benchmark).resolve()
    ours = [sys.executable, str(HERE / "controller.py"), "{observations}", "{commands}", "{config}",
            "--params", str(Path(args.params).resolve())]
    sample = [sys.executable, str(benchmark / "sample_controller.py"), "{observations}", "{commands}", "{config}"]
    labels = {"ours": ours}
    if args.compare_sample:
        labels["sample"] = sample

    results = {label: {} for label in labels}
    with tempfile.TemporaryDirectory() as tmp:
        for difficulty in args.difficulties:
            for seed in parse_seeds(args.seeds):
                workdir = Path(tmp) / f"{difficulty}_{seed}"
                workdir.mkdir()
                (workdir / "interface_config.json").write_bytes(
                    (benchmark / "interface_config.json").read_bytes())
                run([sys.executable, str(benchmark / "benchmark.py"), "generate", "--seed", str(seed),
                     "--difficulty", difficulty], workdir)
                for label, cmd in labels.items():
                    report = evaluate_one(benchmark, workdir, cmd, label)
                    results[label].setdefault(difficulty, []).append(report)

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
    return 0


if __name__ == "__main__":
    sys.exit(main())
