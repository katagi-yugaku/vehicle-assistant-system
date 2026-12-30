"""Entry point for one ZSN2027 run.

    python scenarios/zsn2027/code/run_zsn2027.py --config scenarios/zsn2027/configs/base.toml --seed 1

- PYTHONHASHSEED is fixed to 0 (the process re-executes itself once if needed), because
  set/dict iteration order over strings must not differ between runs with the same seed.
- SUMO_HOME is taken from --sumo-home, else the repository's vendored sumo/ (SUMO 1.20.0).
  It must be set before TraCI is imported.
- Only scenarios/zsn2027/code is put on sys.path; the repository's evacsim package is never imported.
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

CODE_DIR = Path(__file__).resolve().parent
REPO_DIR = CODE_DIR.parent.parent.parent


def _option_value(argv: list[str], name: str) -> str | None:
    for i, arg in enumerate(argv):
        if arg == name and i + 1 < len(argv):
            return argv[i + 1]
        if arg.startswith(name + "="):
            return arg.split("=", 1)[1]
    return None


def resolve_sumo_home(argv: list[str], environ: dict, repo_dir: Path) -> str:
    """--sumo-home → repository の sumo/（bin/sumo があれば）→ 環境変数 SUMO_HOME の順。

    手元では repository の sumo/（SUMO 1.20.0）を使う。Docker image（docker/Dockerfile.ijdr）には
    sumo/ がなく、SUMO_HOME=/opt/sumo-1.20.0 なので、そちらを使う。
    """
    explicit = _option_value(argv, "--sumo-home")
    if explicit:
        return explicit
    vendored = repo_dir / "sumo"
    if (vendored / "bin" / "sumo").exists():
        return str(vendored)
    if environ.get("SUMO_HOME"):
        return environ["SUMO_HOME"]
    # 計算機: SUMO_HOME がなくても sumo が PATH にあれば、その場所から探す（tools/ がある directory）
    import shutil
    found = shutil.which("sumo", path=environ.get("PATH"))
    if found:
        prefix = Path(found).resolve().parent.parent
        for candidate in (prefix, prefix / "share" / "sumo"):
            if (candidate / "tools").is_dir():
                return str(candidate)
    raise SystemExit("SUMO not found: pass --sumo-home, or set SUMO_HOME")


def main() -> None:
    argv = sys.argv[1:]
    sumo_home = resolve_sumo_home(argv, os.environ, REPO_DIR)
    if os.environ.get("PYTHONHASHSEED") != "0" or os.environ.get("SUMO_HOME") != sumo_home:
        env = dict(os.environ, PYTHONHASHSEED="0", SUMO_HOME=sumo_home, PYTHONDONTWRITEBYTECODE="1")
        os.execve(sys.executable, [sys.executable, str(Path(__file__).resolve()), *argv], env)

    # The repository root must not shadow our package with evacsim/ or scenarios/.
    sys.path[:] = [p for p in sys.path if Path(p or ".").resolve() != REPO_DIR]
    sys.path.insert(0, str(CODE_DIR))

    # Backend: headless runs use libsumo (in-process, no socket round trips); --gui uses socket TraCI
    # with sumo-gui. libsumo is registered as the module name "traci" before any zsn2027sim module is
    # imported, so every `import traci` in the package uses it.
    gui = "--gui" in argv
    backend = _option_value(argv, "--backend") or ("traci" if gui else "libsumo")
    if gui and backend != "traci":
        raise SystemExit("--gui requires --backend traci (sumo-gui is driven through socket TraCI)")
    if backend not in ("libsumo", "traci"):
        raise SystemExit(f"unknown --backend {backend!r}")
    if "--backend" not in " ".join(argv):
        argv = [*argv, "--backend", backend]
    tools = str(Path(sumo_home) / "tools")
    if tools not in sys.path:
        sys.path.append(tools)
    if backend == "libsumo":
        import libsumo

        sys.modules["traci"] = libsumo

    from zsn2027sim.runner import main as run_main

    run_main(argv)


if __name__ == "__main__":
    main()
