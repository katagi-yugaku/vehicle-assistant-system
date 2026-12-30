#!/usr/bin/env python3
"""ZSN2027 の 1 タスク（条件 × seed の 1 run）を、凍結したコードで回す（run_experiment.py から呼ばれる）。

    python3 runs/<実験ID>/frozen/scenarios/zsn2027/tools/run_task.py runs/<実験ID> <タスク番号>

- tasks.tsv の行を読み、frozen の run_zsn2027.py に --config・--seed・--set・--backend を渡す
- 出力は runs/<実験ID>/out/<条件>/seed_<seed>/。stdout・stderr は run.log、結果は status.txt（OK / FAILED と秒数）
- 凍結したときの commit を ZSN_GIT_COMMIT で渡す（run_config.json に記録される）
- すでに summary.json があるタスクは回さない（やり直しは status.txt と出力を消してから）
"""
from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from pathlib import Path

try:
    import tomllib as _toml
except ModuleNotFoundError:
    import tomli as _toml


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    run_root, index = Path(argv[0]).resolve(), int(argv[1])
    lines = (run_root / "tasks.tsv").read_text(encoding="utf-8").splitlines()[1:]
    row = dict(zip(("index", "condition", "seed", "sets"), lines[index - 1].split("\t")))
    if int(row["index"]) != index:
        raise SystemExit(f"tasks.tsv line {index} has index {row['index']}")
    manifest = json.loads((run_root / "manifest.json").read_text(encoding="utf-8"))
    spec = _toml.loads((run_root / "experiment.toml").read_text(encoding="utf-8"))["experiment"]
    zsn = run_root / "frozen" / "scenarios" / "zsn2027"
    out = run_root / "out" / row["condition"] / f"seed_{row['seed']}"
    if (out / "summary.json").exists():
        print(f"skip (done): {out}")
        return 0
    out.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, str(zsn / "code" / "run_zsn2027.py"), "--config", str(zsn / spec["config"]),
           "--seed", row["seed"], "--backend", spec.get("backend", "libsumo"), "--output-dir", str(out), "--overwrite"]
    for s in json.loads(row["sets"]):
        cmd += ["--set", s]
    frozen = manifest["frozen"]
    env = dict(os.environ, ZSN_FROZEN="1", ZSN_GIT_COMMIT=str(frozen.get("commit")),
               ZSN_GIT_STATUS="\n".join(frozen.get("status", [])), PYTHONDONTWRITEBYTECODE="1")
    host = os.uname().nodename
    t0 = time.time()
    with (out / "run.log").open("w", encoding="utf-8") as log:
        log.write(f"host={host} task={index} condition={row['condition']} seed={row['seed']}\n$ {' '.join(cmd)}\n")
        log.flush()
        code = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, env=env).returncode
    elapsed = time.time() - t0
    ok = code == 0 and (out / "summary.json").exists()
    (out / "status.txt").write_text(f"{'OK' if ok else 'FAILED'} exit={code} elapsed_s={elapsed:.1f} host={host}\n",
                                    encoding="utf-8")
    print(f"task {index} {row['condition']} seed {row['seed']}: {'OK' if ok else 'FAILED'} {elapsed:.1f}s")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
