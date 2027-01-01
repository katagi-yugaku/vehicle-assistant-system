"""信号（2026-12-30）: JIP 改訂版の方式（分岐・合流点の 4 か所だけ、青 35 s・黄 8 s の 2 現示）と、信号なし。"""

from __future__ import annotations

import subprocess
import sys
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import pytest

from conftest import BASE_CONFIG, ZSN_DIR
from zsn2027sim import runner
from zsn2027sim.config import load_config

DATA = ZSN_DIR / "data"


def test_generated_files_match_the_net():
    result = subprocess.run([sys.executable, str(ZSN_DIR / "tools" / "make_jip_tls_net.py"), "--check"],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


def test_only_four_signals_and_config_points_to_them():
    cfg = load_config(BASE_CONFIG)
    root = ET.parse(DATA / "ishinomaki_two_shelter_v2_jiptls.net.xml").getroot()
    tls_in_net = {c.get("tl") for c in root.iter("connection") if c.get("tl")}
    assert tls_in_net == set(cfg["signals"]["tls_ids"])
    sumocfg = ET.parse(DATA / cfg["network"]["sumocfg"]).getroot()
    assert sumocfg.find("input/net-file").get("value") == "ishinomaki_two_shelter_v2_jiptls.net.xml"
    assert "tls_jip.add.xml" in sumocfg.find("input/additional-files").get("value").split(",")
    add = ET.parse(DATA / "tls_jip.add.xml").getroot()
    for logic in add.iter("tlLogic"):
        assert logic.get("programID") == cfg["signals"]["program_id"]
        states = [p.get("state") for p in logic.findall("phase")]
        assert len(states) == 4
        # 現示 1 と現示 2 で同時に青になる動きはない
        assert all(not (a in "Gg" and b in "Gg") for a, b in zip(states[0], states[2]))


def test_sumocfg_additional_files_are_all_loaded():
    found = runner.sumocfg_input_files(DATA / "ishinomaki_two_shelter_v2_jiptls.sumocfg")
    assert [p.name for p in found["additional-files"]] == ["ishinomaki_two_shelter.add.xml", "tls_jip.add.xml"]


class _FakeTL:
    def __init__(self, ids):
        self.ids, self.set_logic, self.programs = ids, {}, {}
        phase = SimpleNamespace
        self.Phase = lambda dur, state, mn, mx: phase(duration=dur, state=state)
        self.Logic = lambda pid, typ, cur, phases: SimpleNamespace(programID=pid, phases=phases)

    def getIDList(self): return self.ids
    def getAllProgramLogics(self, tls): return [SimpleNamespace(programID="jip", phases=[SimpleNamespace(state=s) for s in "GyrR"])]
    def setProgramLogic(self, tls, logic): self.set_logic[tls] = logic
    def setProgram(self, tls, pid): self.programs[tls] = pid
    def setPhase(self, tls, i): pass


def test_apply_signals_sets_durations(monkeypatch):
    cfg = load_config(BASE_CONFIG, ["simulation.tls_all_off=false"])      # v5 の基準は信号なし
    tl = _FakeTL(cfg["signals"]["tls_ids"])
    monkeypatch.setattr(runner, "traci", SimpleNamespace(trafficlight=tl))
    runner.apply_signals(cfg)
    for tls in cfg["signals"]["tls_ids"]:
        assert [p.duration for p in tl.set_logic[tls].phases] == [35.0, 8.0, 35.0, 8.0]
        assert tl.programs[tls] == "jip"


def test_apply_signals_off_does_nothing_and_mismatch_is_error(monkeypatch):
    cfg = load_config(BASE_CONFIG)
    tl = _FakeTL(["x"])
    monkeypatch.setattr(runner, "traci", SimpleNamespace(trafficlight=tl))
    cfg["simulation"]["tls_all_off"] = True
    runner.apply_signals(cfg)
    assert tl.set_logic == {}
    cfg["simulation"]["tls_all_off"] = False
    with pytest.raises(RuntimeError, match="traffic lights in net"):
        runner.apply_signals(cfg)
