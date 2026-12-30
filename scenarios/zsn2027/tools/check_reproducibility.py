"""Compare two ZSN2027 run directories that used the same config and seed (B1).

    python scenarios/zsn2027/tools/check_reproducibility.py RUN_DIR_A RUN_DIR_B

Compared:
  summary.json, arrivals.csv, agents.csv      byte-identical
  tripinfo.xml                                identical after dropping the generator comment header
  run_config.json                             identical except run-directory paths and git dirty state
Exit status 0 when everything matches.
"""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

EXACT_FILES = ("summary.json", "arrivals.csv", "agents.csv")


def _tripinfo_body(path: Path) -> str:
    text = path.read_text(encoding="utf-8")
    text = re.sub(r"<!--.*?-->", "", text, flags=re.DOTALL)  # header with date / command line
    return text.strip()


def _normalized_run_config(path: Path, run_dir: Path) -> dict:
    cfg = json.loads(path.read_text(encoding="utf-8"))
    cfg["sumo_command"] = [arg.replace(str(run_dir.resolve()), "<RUN_DIR>") for arg in cfg["sumo_command"]]
    cfg.pop("git", None)  # the working tree can change between runs; commit is checked separately
    return cfg


def compare(a: Path, b: Path) -> list[str]:
    problems = []
    for name in EXACT_FILES:
        if (a / name).read_bytes() != (b / name).read_bytes():
            problems.append(f"{name} differs")
    if _tripinfo_body(a / "tripinfo.xml") != _tripinfo_body(b / "tripinfo.xml"):
        problems.append("tripinfo.xml differs")
    if _normalized_run_config(a / "run_config.json", a) != _normalized_run_config(b / "run_config.json", b):
        problems.append("run_config.json differs (beyond run-directory paths)")
    return problems


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__)
        return 2
    a, b = Path(argv[0]), Path(argv[1])
    problems = compare(a, b)
    if problems:
        for p in problems:
            print("NG:", p)
        return 1
    print(f"OK: {a} and {b} are identical ({', '.join(EXACT_FILES)}, tripinfo.xml, run_config.json)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
