"""行動の分布の集計（tools/action_distribution.py）。"""

from __future__ import annotations

import csv
import json
import sys

from conftest import ZSN_DIR

sys.path.insert(0, str(ZSN_DIR / "tools"))
import action_distribution as ad  # noqa: E402


def _write(path, rows, fields):
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _run(path, *, changes=(), left=(), wrong=(), arrivals=()):
    path.mkdir()
    _write(path / "route_changes.csv", [dict(zip(("success", "reason", "change_type", "from_edge_id", "execution_time"), c)) for c in changes],
           ["success", "reason", "change_type", "from_edge_id", "execution_time"])
    _write(path / "abandonment.csv", [{"abandoned_time": t, "edge": e} for t, e in left], ["abandoned_time", "edge"])
    _write(path / "wrong_way.csv", [{"time": t, "edge": e} for t, e in wrong], ["time", "edge"])
    _write(path / "vehicles.csv", [{"arrival_time": t, "arrival_mode": "vehicle", "arrival_shelter": "A"} for t in arrivals],
           ["arrival_time", "arrival_mode", "arrival_shelter"])
    (path / "run_config.json").write_text(json.dumps({"config": {"shelters": {"A": {"capacity": 2}, "B": {"capacity": 9}}}}))
    return path


def test_counts_by_time_place_and_run(tmp_path):
    runs = [_run(tmp_path / "seed_1", arrivals=(30.0, 10.0, 20.0), left=((150.0, "E107"),), wrong=((250.0, "E129"),),
                 changes=(("True", "motivation", "uturn", "-E106", 120.0), ("True", "shelter_full", "uturn", "-E107", 130.0),
                          ("False", "motivation", "uturn", "-E106", 125.0), ("True", "motivation", "route_change", "E144", 199.0))),
            _run(tmp_path / "seed_2", arrivals=(10.0,))]
    x = ad.write_tables({"g": runs}, tmp_path / "out")["g"]
    assert [m for _, m, *_ in x["over_time"]["route_change"]] == [0.0, 1.0, 0.0]      # 2 件 / 2 run。失敗は数えない
    place = {p: m for p, (_, m, *_) in x["by_place"]["route_change"]}
    assert place["A の手前 (E104–E106)"] == 0.5 and place["A と B をつなぐ道"] == 0.5   # U ターンは決めた場所で数える
    rows = list(csv.DictReader((tmp_path / "out" / "actions_per_run.csv").open(encoding="utf-8")))
    assert [(r["route_change"], r["forced_uturn"], r["abandonment"], r["wrong_way"], r["first_shelter_full_time"]) for r in rows] == [
        ("2", "1", "1", "1", "20.0"), ("0", "0", "0", "0", "")]
