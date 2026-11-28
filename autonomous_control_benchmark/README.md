# Autonomous Control Benchmark Tester

A standard-library-only Python benchmark for the **Offline Autonomous Targeting and Control Policy Challenge**.

## Requirements

- Python 3.9 or later
- No third-party packages

## Quick start

Run these commands from this folder:

1. Generate a deterministic practice scenario:

    python benchmark.py generate --seed 42 --difficulty medium

2. Run the included baseline controller:

    python benchmark.py run -- python sample_controller.py {observations} {commands} {config}

3. Evaluate the result:

    python benchmark.py evaluate

Outputs:

- `observations.csv`: public input stream
- `ground_truth.csv`: practice-only hidden truth
- `commands.csv`: controller output
- `report.json`: machine-readable result
- `report.txt`: readable score report

## Generate other practice cases

    python benchmark.py generate --seed 123 --difficulty hard --duration 45

Difficulty values are `easy`, `medium`, and `hard`.

## Controller contract

A controller receives three positional arguments:

    controller observations.csv commands.csv interface_config.json

It must read observations in chronological order and write one command row per observation row. See `sample_controller.py` for the expected output columns.

## Use another language

The runner accepts any executable command. Use the placeholders exactly as shown:

    python benchmark.py run --timeout 20 -- your_program {observations} {commands} {config}

For example, after compiling a C++ controller:

    python benchmark.py run -- ./controller {observations} {commands} {config}

## Important benchmark limitation

This is an offline replay benchmark, not a closed-loop simulator. Team drivetrain commands do not change later observation rows. Drivetrain output is scored against hidden reference behavior, safety conditions, boundaries, and collision warnings.

## Files

- `benchmark.py`: generator, runner, validator, evaluator, and report writer
- `sample_controller.py`: basic sequential controller
- `interface_config.json`: limits and score weights
- `README.md`: usage and controller contract
