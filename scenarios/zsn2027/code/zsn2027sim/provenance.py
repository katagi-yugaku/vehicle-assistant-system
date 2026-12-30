"""Reproducibility record for one run (run_config.json)."""

from __future__ import annotations

import hashlib
import os
import platform
import subprocess
import sys
from pathlib import Path

CODE_DIR = Path(__file__).resolve().parent.parent          # scenarios/zsn2027/code
ZSN_DIR = CODE_DIR.parent                                   # scenarios/zsn2027
REPO_DIR = ZSN_DIR.parent.parent                            # repository root
PACKAGE_DIR = CODE_DIR / "zsn2027sim"


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def code_tree_hash() -> str:
    """Hash of every .py file under scenarios/zsn2027/code (paths + contents)."""
    digest = hashlib.sha256()
    for path in sorted(CODE_DIR.rglob("*.py")):
        if "__pycache__" in path.parts:
            continue
        digest.update(str(path.relative_to(CODE_DIR)).encode("utf-8"))
        digest.update(sha256_file(path).encode("ascii"))
    return digest.hexdigest()


def _git(*args: str) -> str | None:
    try:
        out = subprocess.run(
            ["git", *args], cwd=str(REPO_DIR),          # -C は git 1.8.5 以降（計算機の git は古い）
            check=True, capture_output=True, text=True,
        )
        return out.stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def git_info() -> dict:
    """git がない環境（Docker image）では、host が環境変数で渡した値を使う。

    ZSN_GIT_COMMIT: commit、ZSN_GIT_STATUS: `git status --porcelain -- scenarios/zsn2027` の出力（改行区切り）。
    ZSN_FROZEN=1（計算機の投入）のときは、git があっても環境変数の値を使う。
    """
    commit = _git("rev-parse", "HEAD")
    status = _git("status", "--porcelain", "--", str(ZSN_DIR.relative_to(REPO_DIR)))
    source = "git"
    # 計算機の投入（tools/run_experiment.py）は、凍結したコピーを作ったときの commit を渡す。
    # 凍結したコピーは repository の作業ツリーの中にあるので、git に聞くと今の HEAD が返ってしまう
    if os.environ.get("ZSN_GIT_COMMIT") and (commit is None or os.environ.get("ZSN_FROZEN") == "1"):
        commit = os.environ["ZSN_GIT_COMMIT"]
        status = os.environ.get("ZSN_GIT_STATUS", "")
        source = "environment (ZSN_GIT_COMMIT)"
    return {
        "commit": commit,
        "source": source if commit is not None else None,
        "zsn2027_dir_dirty": None if status is None else bool(status),
        "zsn2027_dir_status": None if status is None else status.splitlines(),
    }


def sumo_version(sumo_binary: str) -> str | None:
    try:
        out = subprocess.run([sumo_binary, "--version"], check=True, capture_output=True, text=True)
        return out.stdout.splitlines()[0].strip()
    except (OSError, subprocess.CalledProcessError, IndexError):
        return None


def _is_under(path: Path, root: Path) -> bool:
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def loaded_module_report() -> dict:
    """Modules loaded from the repository must live under scenarios/zsn2027/code.

    Allowed exceptions inside the repository: third-party packages in a virtualenv
    (``site-packages``) and the vendored SUMO tools (``sumo/tools``: traci, sumolib).
    """
    local, foreign = [], []
    sumo_tools = REPO_DIR / "sumo" / "tools"
    for name, module in sorted(sys.modules.items()):
        path = getattr(module, "__file__", None)
        if not path:
            continue
        resolved = Path(path).resolve()
        if not _is_under(resolved, REPO_DIR):
            continue  # stdlib / site-packages outside the repository / external SUMO
        if _is_under(resolved, CODE_DIR):
            local.append(name)
        elif "site-packages" in resolved.parts or _is_under(resolved, sumo_tools):
            continue
        else:
            foreign.append(f"{name} ({resolved.relative_to(REPO_DIR)})")
    evacsim_loaded = sorted(n for n in sys.modules if n == "evacsim" or n.startswith("evacsim."))
    return {"local_modules": local, "foreign_repo_modules": foreign, "evacsim_modules": evacsim_loaded}


def environment_info(sumo_binary: str, sumo_home: str) -> dict:
    import numpy

    return {
        "python": sys.version,
        "python_executable": sys.executable,
        "numpy": numpy.__version__,
        "platform": platform.platform(),
        "pythonhashseed": os.environ.get("PYTHONHASHSEED"),
        "sumo_binary": sumo_binary,
        "sumo_home": sumo_home,
        "sumo_version": sumo_version(sumo_binary),
    }


def input_file_hashes(paths: dict[str, Path]) -> dict:
    return {
        key: {"path": str(Path(p).resolve().relative_to(REPO_DIR)), "sha256": sha256_file(Path(p))}
        for key, p in paths.items()
    }
