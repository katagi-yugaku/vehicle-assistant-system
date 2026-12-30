"""独立性・凍結・B24。

- 実行時に読み込まれる module がすべて scenarios/zsn2027/code のもの（evacsim を読まない）。
- scenarios/dicomo2026 が作業前（Phase 0 の記録）から変わっていない。
- copy した module に、--debug と無関係に出力する print が残っていない。
"""

from __future__ import annotations

import re
import subprocess
import sys
from pathlib import Path

ZSN_DIR = Path(__file__).resolve().parent.parent
CODE_DIR = ZSN_DIR / "code"
REPO_DIR = ZSN_DIR.parent.parent
PACKAGE_DIR = CODE_DIR / "zsn2027sim"


def test_no_evacsim_import_in_code():
    pattern = re.compile(r"^\s*(from|import)\s+evacsim\b", re.MULTILINE)
    offenders = [str(p.relative_to(ZSN_DIR)) for p in CODE_DIR.rglob("*.py") if pattern.search(p.read_text(encoding="utf-8"))]
    assert offenders == []


def test_runtime_modules_come_from_zsn2027_code():
    """runner を import した状態で、evacsim と repository 内の他の module が読み込まれていないこと。"""
    script = (
        "import sys, os\n"
        f"sys.path[:] = [p for p in sys.path if os.path.realpath(p or '.') != {str(REPO_DIR)!r}]\n"
        f"sys.path.insert(0, {str(CODE_DIR)!r})\n"
        "import zsn2027sim.runner\n"
        "from zsn2027sim import provenance\n"
        "r = provenance.loaded_module_report()\n"
        "print(len(r['local_modules']), r['evacsim_modules'], r['foreign_repo_modules'])\n"
        "assert not r['evacsim_modules'] and not r['foreign_repo_modules'], r\n"
        "assert 'zsn2027sim.core.motivation' in r['local_modules']\n"
    )
    env = {"SUMO_HOME": str(REPO_DIR / "sumo"), "PYTHONDONTWRITEBYTECODE": "1", "PATH": "/usr/bin:/bin"}
    result = subprocess.run([sys.executable, "-c", script], cwd=REPO_DIR, env=env, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


def test_dicomo2026_is_frozen():
    """凍結: git diff --stat -- scenarios/dicomo2026 が作業前（phase0 の記録）と同じ。"""
    baseline = (ZSN_DIR / "phase0" / "dicomo2026_diff_stat_before.txt").read_text(encoding="utf-8")
    current = subprocess.run(
        ["git", "-C", str(REPO_DIR), "diff", "--stat", "--", "scenarios/dicomo2026"],
        capture_output=True, text=True, check=True,
    ).stdout
    untracked = subprocess.run(
        ["git", "-C", str(REPO_DIR), "status", "--porcelain", "--", "scenarios/dicomo2026"],
        capture_output=True, text=True, check=True,
    ).stdout
    assert current == baseline
    assert untracked == ""


def test_no_unconditional_print_in_copied_modules():
    """B24: copy した module の print は dprint（--debug のときだけ出力）に置き換えた。"""
    allowed = {"runner.py"}  # 1 run に 1 行の要約だけ
    pattern = re.compile(r"^\s*print\(", re.MULTILINE)
    offenders = [
        str(p.relative_to(PACKAGE_DIR)) for p in PACKAGE_DIR.rglob("*.py")
        if p.name not in allowed and p.name != "diagnostics.py" and pattern.search(p.read_text(encoding="utf-8"))
    ]
    assert offenders == []


def test_dprint_is_silent_without_debug(capsys):
    from zsn2027sim import diagnostics

    diagnostics.set_debug(False)
    diagnostics.dprint("hidden")
    diagnostics.note_exception("x", RuntimeError("boom"))
    assert capsys.readouterr().out == ""
    assert diagnostics.exception_counts()["x"] == 1
    diagnostics.set_debug(True)
    diagnostics.dprint("shown")
    assert "shown" in capsys.readouterr().out
    diagnostics.set_debug(False)
    diagnostics.reset()
