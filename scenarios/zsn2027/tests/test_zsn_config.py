"""B22・B23: 設定は config だけから読み、未知のキー・不足・型違いはエラーにする。"""

from __future__ import annotations

import pytest

from zsn2027sim.config import ConfigError, load_config


def test_base_config_loads(base_config_path):
    cfg = load_config(base_config_path)
    assert cfg["simulation"]["end_time"] == 3500.0          # B5
    assert cfg["demand"]["vehicle_interval"] == 5.0          # B4
    assert cfg["vehicle_type"]["max_speed"] == 9.0           # B2/B3
    assert cfg["shelters"]["ShelterA_1"]["capacity"] == 100
    assert cfg["shelters"]["ShelterB_1"]["capacity"] == 300


def test_d1_attribute_values(base_config_path):
    """B22: 判断事項 D1 の値。"""
    attrs = load_config(base_config_path)["attributes"]
    for t in ("active", "cautious"):
        assert attrs[t]["U"] == {"mean": 700.0, "sd": 150.0}
        assert attrs[t]["D"] == {"mean": 300.0, "sd": 120.0}
    assert attrs["active"]["w_tsu"] == {"mean": 650.0, "sd": 150.0}


def test_d12_calibrated_values(base_config_path):
    """D12 再調整 v4（2027-01-01。phase4/CALIBRATION_PROPOSAL_v4.md）: t1・t2 = 733・828、θ_va は D1 の値に +450、B(t) の表は終了時刻まで。"""
    cfg = load_config(base_config_path)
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
    text = base_config_path.read_text(encoding="utf-8").replace("end_time = 3500.0", "", 1)
    with pytest.raises(ConfigError, match="missing key"):
        load_config(_write(tmp_path, text))


def test_wrong_type_is_error(base_config_path, tmp_path):
    text = base_config_path.read_text(encoding="utf-8").replace("num_vehicles = 400", 'num_vehicles = "400"', 1)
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
