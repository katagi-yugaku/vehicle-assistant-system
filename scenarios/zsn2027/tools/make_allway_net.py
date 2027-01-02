#!/usr/bin/env python3
"""信号なし（停電）のときの地図を作る（SPEC v5 6.11 節、2027-01-02）。

    python3 scenarios/zsn2027/tools/make_allway_net.py           # 作る（repository root から）
    python3 scenarios/zsn2027/tools/make_allway_net.py --check   # 作らずに検査だけ

A から来る車と本線が合流する交差点（Y2 = E127 の終わり、B の手前）を、SUMO の allway_stop（全方向が一度止まり、先に着いた車から 1 台ずつ進む）にする。
信号を消すだけだと、本線が優先のままで、本線の列が途切れるまで脇道の車がほとんど入れないため。
道路の形・長さ・道路どうしのつながりは変えない（交差点の中の待ち位置だけが変わる）。
ほかの 3 交差点（X1・Y1・X2）は変えず、実行時に信号を消す。4 つとも変えると、合流のない A 側でも全車が一時停止し、
流れが間引かれて A の手前の渋滞まで小さくなる（A の満車が 1,850 s → 1,430 s。seed 1001〜1010）。

入力: data/ishinomaki_two_shelter_v2_jiptls.net.xml
出力: data/ishinomaki_two_shelter_v2_allway.net.xml、data/ishinomaki_two_shelter_v2_allway.sumocfg
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

ZSN = Path(__file__).resolve().parent.parent
DATA = ZSN / "data"
SRC_NET = DATA / "ishinomaki_two_shelter_v2_jiptls.net.xml"
DST_NET = DATA / "ishinomaki_two_shelter_v2_allway.net.xml"
SRC_CFG = DATA / "ishinomaki_two_shelter_v2_jiptls.sumocfg"
DST_CFG = DATA / "ishinomaki_two_shelter_v2_allway.sumocfg"
JUNCTIONS = ("cluster_1203887591_8634522170",)   # Y2


def build() -> None:
    sumo_home = Path(os.environ.get("SUMO_HOME", ZSN.parent.parent / "sumo"))
    with tempfile.TemporaryDirectory() as tmp:
        nodes = Path(tmp) / "allway.nod.xml"
        nodes.write_text("<nodes>" + "".join(f'<node id="{j}" type="allway_stop"/>' for j in JUNCTIONS) + "</nodes>\n")
        subprocess.run([str(sumo_home / "bin" / "netconvert"), "--sumo-net-file", str(SRC_NET), "--node-files", str(nodes),
                        "--tls.unset", ",".join(JUNCTIONS), "--offset.disable-normalization", "true", "--no-turnarounds", "true",
                        "--junctions.corner-detail", "5", "--junctions.limit-turn-speed", "5.5",
                        "--rectangular-lane-cut", "false", "--walkingareas", "false",
                        "--geometry.min-radius.fix.railways", "false", "--geometry.max-grade.fix", "false",
                        "--output.street-names", "false", "--no-warnings", "true", "--output-file", str(DST_NET)],
                       check=True, env=dict(os.environ, SUMO_HOME=str(sumo_home)))
    tree = ET.parse(SRC_CFG)
    inputs = tree.getroot().find("input")
    inputs.find("net-file").set("value", DST_NET.name)
    extra = inputs.find("additional-files")
    extra.set("value", ",".join(x for x in extra.get("value").split(",") if x != "tls_jip.add.xml"))
    ET.indent(tree)
    tree.write(DST_CFG, encoding="UTF-8", xml_declaration=True)


def _roads(net: Path) -> tuple:
    root = ET.parse(net).getroot()
    lanes = {x.get("id"): tuple(x.get(k) for k in ("length", "shape", "speed", "allow", "disallow"))
             for x in root.iter("lane") if not x.get("id").startswith(":")}
    links = {tuple(c.get(k) for k in ("from", "to", "fromLane", "toLane")) for c in root.iter("connection")
             if not c.get("from").startswith(":")}
    types = {j.get("id"): j.get("type") for j in root.iter("junction") if not j.get("id").startswith(":")}
    return lanes, links, types


def check() -> None:
    (lanes0, links0, types0), (lanes1, links1, types1) = _roads(SRC_NET), _roads(DST_NET)
    if lanes0 != lanes1 or links0 != links1:
        raise SystemExit("道路の形・長さ・つながりが変わっている")
    changed = {j for j in types0 if types0[j] != types1.get(j)}
    if changed != set(JUNCTIONS) or {types1[j] for j in JUNCTIONS} != {"allway_stop"}:
        raise SystemExit(f"変わった交差点: {sorted(changed)}")
    if {c.get("tl") for c in ET.parse(DST_NET).getroot().iter("connection")} & set(JUNCTIONS):
        raise SystemExit("信号が残っている")
    print("OK: 変わったのは Y2 の規則だけ")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    if not parser.parse_args().check:
        build()
    sys.exit(check())
