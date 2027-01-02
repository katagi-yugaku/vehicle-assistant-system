"""B22・B23: 設定は config だけから読み、未知のキー・不足・型違いはエラーにする。"""

from __future__ import annotations

import pytest

from conftest import LEGACY_CONFIG
from zsn2027sim.config import ConfigError, load_config


def test_base_config_loads(base_config_path):
    cfg = load_config(base_config_path)
    assert cfg["simulation"]["end_time"] == 7200.0          # v5 6.1 節
    assert cfg["demand"]["vehicle_interval"] == 5.0          # B4
    assert cfg["vehicle_type"]["max_speed"] == 9.0           # B2/B3
    assert cfg["shelters"]["ShelterA_1"]["capacity"] == 150           # v5 6.12 節
    assert cfg["shelters"]["ShelterB_1"]["capacity"] == 1600


def test_d1_attribute_values(base_config_path):
    """B22: 判断事項 D1 の値。"""
    attrs = load_config(base_config_path)["attributes"]
    for t in ("active", "cautious"):
        assert attrs[t]["U"] == {"mean": 700.0, "sd": 150.0}
        assert attrs[t]["D"] == {"mean": 300.0, "sd": 120.0}


def test_v5_single_distribution(base_config_path):
    """v5 3 節: 全員が [attributes.active] の 1 つの分布（θ_va は Δ = 450 の仮の値）。"""
    cfg = load_config(base_config_path)
    assert cfg["condition"]["active_rate"] == 1.0
    values = {k: (v["mean"], v["sd"]) for k, v in cfg["attributes"]["active"].items()}
    assert values == {"theta_rc": (4850.0, 732.0), "theta_va": (5700.0, 472.0), "theta_ww": (5750.0, 494.0),
                      "w_tsu": (500.0, 197.0), "w_jam": (450.0, 187.0), "w_full": (500.0, 197.0),
                      "U": (700.0, 150.0), "D": (300.0, 120.0)}


def test_d12_calibrated_values():
    """20270101-1400 の設定（v5 の key は今までの動作）: t1・t2 = 733・828、θ_va は D1 の値に +450、B(t) の表は終了時刻まで。"""
    cfg = load_config(LEGACY_CONFIG)
    assert (cfg["motivation"]["base"]["t1"], cfg["motivation"]["base"]["t2"]) == (733.0, 828.0)
    assert cfg["attributes"]["active"]["theta_va"] == {"mean": 5450.0, "sd": 400.0}
    assert cfg["attributes"]["cautious"]["theta_va"] == {"mean": 5950.0, "sd": 400.0}
    assert cfg["motivation"]["base"]["table_max_time"] >= cfg["simulation"]["end_time"]
    # θ_rc・θ_ww は D1 の値のまま（再調整の対象外）
    assert cfg["attributes"]["active"]["theta_rc"]["mean"] == 4500.0
    assert cfg["attributes"]["cautious"]["theta_ww"]["mean"] == 6000.0


def _write(tmp_path, text):
    path = tmp_path / "c.toml"
    path.write_text(text, encoding="utf-8")
    return path


def test_unknown_key_is_error(base_config_path, tmp_path):
    text = base_config_path.read_text(encoding="utf-8").replace(
        "[simulation]\n", "[simulation]\nalpha = 0.1\n", 1
    )
    with pytest.raises(ConfigError, match="unknown key"):
        load_config(_write(tmp_path, text))


def test_unknown_top_level_section_is_error(base_config_path, tmp_path):
    text = base_config_path.read_text(encoding="utf-8") + "\n[legacy]\nfollowing_rate = 0.2\n"
    with pytest.raises(ConfigError, match="unknown key"):
        load_config(_write(tmp_path, text))


def test_missing_key_is_error(base_config_path, tmp_path):
    text = base_config_path.read_text(encoding="utf-8").replace("end_time = 7200.0", "", 1)
    with pytest.raises(ConfigError, match="missing key"):
        load_config(_write(tmp_path, text))


def test_wrong_type_is_error(base_config_path, tmp_path):
    text = base_config_path.read_text(encoding="utf-8").replace("num_vehicles = 600", 'num_vehicles = "600"', 1)
    with pytest.raises(ConfigError):
        load_config(_write(tmp_path, text))


def test_vehicle_count_must_match(base_config_path):
    with pytest.raises(ConfigError, match="sums to"):
        load_config(base_config_path, ["demand.num_vehicles=401"])


def test_override(base_config_path):
    cfg = load_config(base_config_path, ["condition.active_rate=0.9", "attributes.active.U.mean=200.0"])
    assert cfg["condition"]["active_rate"] == 0.9
    assert cfg["attributes"]["active"]["U"]["mean"] == 200.0


def test_override_unknown_key_is_error(base_config_path):
    with pytest.raises(ConfigError):
        load_config(base_config_path, ["condition.early_rate=0.5"])


def test_invalid_communication_mode(base_config_path):
    with pytest.raises(ConfigError, match="communication_mode"):
        load_config(base_config_path, ['condition.communication_mode="dtn"'])
