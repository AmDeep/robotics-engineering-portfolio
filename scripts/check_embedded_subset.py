#!/usr/bin/env python3
"""Check a small documented safety-oriented C subset; not a MISRA checker."""

from pathlib import Path
import re
import sys


ROOT = Path(__file__).resolve().parents[1]
SOURCES = [ROOT / "src/embedded.c"]
for directory in ("targets", "rtos"):
    SOURCES.extend(sorted((ROOT / directory).rglob("*.c")))

FORBIDDEN = re.compile(
    r"\b(?:malloc|calloc|realloc|free|strcpy|strcat|sprintf|vsprintf|gets)\s*\("
)


def main() -> int:
    failures = []
    for path in SOURCES:
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if FORBIDDEN.search(line):
                failures.append(f"{path.relative_to(ROOT)}:{number}: forbidden API")
    if failures:
        print("\n".join(failures), file=sys.stderr)
        return 1
    print(f"Embedded subset check passed for {len(SOURCES)} C sources.")
    print("Rules cover selected unsafe APIs only; this is not MISRA certification.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
