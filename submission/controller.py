#!/usr/bin/env python3
"""Program entry point.

    python controller.py observations.csv commands.csv interface_config.json
                         [--params controller_config.json] [--log diagnostics.csv]

Rows are processed strictly in file order: each observation row is read,
turned into exactly one command row, and written before the next row is read,
so no future observation can influence the current command.
"""
from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path

from heat_controller.config import load_interface, load_params
from heat_controller.pipeline import COMMAND_FIELDS, DIAGNOSTIC_FIELDS, AutonomousController

DEFAULT_PARAMS_PATH = Path(__file__).resolve().parent / "controller_config.json"


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("observations", help="input observations.csv")
    parser.add_argument("commands", help="output commands.csv")
    parser.add_argument("config", help="interface_config.json with the published limits")
    parser.add_argument("--params", default=str(DEFAULT_PARAMS_PATH),
                        help="controller tuning parameters (default: controller_config.json)")
    parser.add_argument("--log", help="optional per-frame diagnostics CSV")
    return parser.parse_args(argv)


def run(args: argparse.Namespace) -> int:
    interface = load_interface(args.config)
    params = load_params(args.params if Path(args.params).exists() else None)
    controller = AutonomousController(interface, params)

    Path(args.commands).parent.mkdir(parents=True, exist_ok=True)
    frames, worst_ms, total_ms = 0, 0.0, 0.0
    log_handle = open(args.log, "w", newline="", encoding="utf-8") if args.log else None
    try:
        with open(args.observations, newline="", encoding="utf-8-sig") as src, \
                open(args.commands, "w", newline="", encoding="utf-8") as dst:
            reader = csv.DictReader(src)
            writer = csv.DictWriter(dst, fieldnames=COMMAND_FIELDS)
            writer.writeheader()
            log = None
            if log_handle:
                log = csv.DictWriter(log_handle, fieldnames=DIAGNOSTIC_FIELDS)
                log.writeheader()
            for row in reader:                      # one row in ...
                start = time.perf_counter()
                command, diagnostics = controller.step(row)
                elapsed_ms = (time.perf_counter() - start) * 1000.0
                writer.writerow(command)            # ... one row out
                if log:
                    log.writerow(diagnostics)
                frames += 1
                total_ms += elapsed_ms
                worst_ms = max(worst_ms, elapsed_ms)
    finally:
        if log_handle:
            log_handle.close()

    mean_ms = total_ms / frames if frames else 0.0
    print(f"controller: {frames} frames, {controller.fire.shots} shots requested, "
          f"{controller.fallback_count} fallback rows, "
          f"frame time mean {mean_ms:.3f} ms / max {worst_ms:.3f} ms", file=sys.stderr)
    return 0


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        return run(args)
    except FileNotFoundError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
