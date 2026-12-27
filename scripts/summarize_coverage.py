#!/usr/bin/env python3
"""Filter gcov text to first-party source paths for a compact report."""

from pathlib import Path
import re
import sys


FILE_LINE = re.compile(r"^File '(.+)'$")
LINE_COVERAGE = re.compile(r"^Lines executed:([0-9.]+)% of ([0-9]+)$")


def summarize(path: Path) -> list[tuple[str, str, int]]:
    lines = path.read_text(encoding="utf-8").splitlines()
    results = []
    index = 0
    while index < len(lines):
        file_match = FILE_LINE.match(lines[index])
        if file_match:
            name = file_match.group(1)
            if name.startswith(("src/", "apps/", "tests/")):
                for next_line in lines[index + 1:index + 8]:
                    coverage = LINE_COVERAGE.match(next_line)
                    if coverage:
                        results.append((
                            name, coverage.group(1), int(coverage.group(2))
                        ))
                        break
        index += 1
    return results


def main() -> int:
    if len(sys.argv) != 2:
        print("usage: summarize_coverage.py gcov-summary.txt", file=sys.stderr)
        return 2
    results = summarize(Path(sys.argv[1]))
    if not results:
        print("No first-party coverage entries found.", file=sys.stderr)
        return 1
    if not any(name == "tests/test_main.cpp" and float(percent) > 0
               for name, percent, _ in results):
        print("Test executable produced no usable coverage data.", file=sys.stderr)
        return 1
    print("| File | Executed lines | Instrumented lines |")
    print("| --- | ---: | ---: |")
    for name, percent, lines in results:
        print(f"| `{name}` | {percent}% | {lines} |")
    total_lines = sum(lines for _, _, lines in results)
    covered_estimate = sum(round(lines * float(percent) / 100)
                           for _, percent, lines in results)
    print(f"\nApproximate aggregate: {covered_estimate}/{total_lines} lines "
          f"({100 * covered_estimate / total_lines:.2f}%).")
    print("This is a host-test coverage measure; it is not hardware coverage.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
