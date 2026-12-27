#!/usr/bin/env python3
"""Report position RMSE from the deterministic simulation trace."""

import argparse
import csv
import math


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("csv_path")
    parser.add_argument("--assert", dest="check", action="store_true")
    args = parser.parse_args()
    raw_errors = []
    fused_errors = []
    with open(args.csv_path, newline="", encoding="utf-8") as source:
        for row in csv.DictReader(source):
            truth = float(row["true_position_m"])
            raw_errors.append(float(row["wheel_position_m"]) - truth)
            fused_errors.append(float(row["fused_position_m"]) - truth)
    if not raw_errors:
        raise SystemExit("trace has no samples")
    raw_rmse = math.sqrt(sum(error * error for error in raw_errors) / len(raw_errors))
    fused_rmse = math.sqrt(
        sum(error * error for error in fused_errors) / len(fused_errors)
    )
    improvement = 100.0 * (1.0 - fused_rmse / raw_rmse) if raw_rmse else 0.0
    print(f"samples={len(raw_errors)}")
    print(f"wheel_position_rmse_m={raw_rmse:.8f}")
    print(f"fused_position_rmse_m={fused_rmse:.8f}")
    print(f"rmse_reduction_percent={improvement:.2f}")
    if args.check and not fused_rmse < raw_rmse:
        raise SystemExit("fused estimate did not improve on the wheel-only estimate")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
