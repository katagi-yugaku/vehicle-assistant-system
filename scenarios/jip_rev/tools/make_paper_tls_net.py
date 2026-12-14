#!/usr/bin/env python3
"""改訂(tls_layout = "paper_xyz"、revision/IMPL_TCUR_OWN_SPEED.md §11.3)。

元の net.xml から、信号を X・Y・Z の 3 交差点だけにした net・tlLogic の追加ファイル・sumocfg を作る。
元のファイルは変更しない。SUMO 1.20 の netconvert で確認済み。

  python3 tools/make_paper_tls_net.py            # 2 経路・4 経路の両方(+ v3 の 1-1-2-x)
  python3 tools/make_paper_tls_net.py --check    # 生成物の検査だけ
  python3 tools/make_paper_tls_net.py --layouts 1-1-2-x   # v3:2 経路の「信号は X だけ」だけを作る

v3(2026-12-14):1-1-2-x = 2 経路で信号を X だけにした net(tls_layout = "paper_x")。
  Y(2223514512)も unset に入れ、Z(2163628490)は信号にしない。出力は *_paper_x.net.xml・
  tls_paper_x.add.xml・*_paper_x.sumocfg(既存の *_paper_tls.* は変えない)。X の現示は paper_xyz と同じ。

秒数(青 35・黄 8)はここで書くが、実行時に runner が tls_green_s / tls_yellow_s で上書きする
(evacsim/sim/paper_tls.py)。state の並びは生成した net の connection の linkIndex。
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent / "code" / "scenarios" / "JIP"
X, Y, Z = "918333600", "2223514512", "2163628490"
COMMON_UNSET = ["918333092", "2166920661", "2163643376", "4159128435", "2177225809", "1203996219"]

# 流入(from edge)→ 現示(1 または 2)。表にない流入があればエラー。
LAYOUTS = {
    "1-1-2": dict(
        base="ishinomaki_one_two_one",
        suffix="paper_tls", add="tls_paper.add.xml", tls_set=[Z],
        unset=COMMON_UNSET,
        phases={
            X: {"E20": 1, "-E43": 1, "-E22": 2},
            Y: {"E41": 1, "-E14": 1},          # 脇道なし。現示 2 は全方向赤
            Z: {"E18": 1, "-E19": 1},
        },
    ),
    "1-1-4": dict(
        base="ishinomaki_one_four_one",
        suffix="paper_tls", add="tls_paper.add.xml", tls_set=[Z],
        unset=COMMON_UNSET + ["2163628485"],
        phases={
            X: {"E20": 1, "-E43": 1, "-E22": 2},
            Y: {"E41": 1, "E40": 2, "-E14": 2},  # 経路 A(E41)は脇道。t=0 に青
            Z: {"E18": 1, "-E19": 1, "-E38": 2},
        },
    ),
    # v3(12/14 著者決定):X の現示を「現示 1 = E20 だけ、現示 2 = -E43 と -E22(U ターンで戻る車)」に組み替えた版
    #   (tls_x_phase = "returns_together")。net は既存のものを使い、tlLogic の追加ファイルと sumocfg だけを作る。
    #   元の組み方では -E43 → E22 の右折が現示 1 で E20 に譲るしかなく、経路 A から戻った車が X で 2〜8 分止まった。
    "1-1-2-r": dict(
        dir="1-1-2", base="ishinomaki_one_two_one", net_suffix="paper_tls",
        suffix="paper_tls_ret", add="tls_paper_ret.add.xml",
        phases={
            X: {"E20": 1, "-E43": 2, "-E22": 2},
            Y: {"E41": 1, "-E14": 1},
            Z: {"E18": 1, "-E19": 1},
        },
    ),
    "1-1-2-xr": dict(
        dir="1-1-2", base="ishinomaki_one_two_one", net_suffix="paper_x",
        suffix="paper_x_ret", add="tls_paper_x_ret.add.xml",
        phases={
            X: {"E20": 1, "-E43": 2, "-E22": 2},
        },
    ),
    "1-1-4-r": dict(
        dir="1-1-4", base="ishinomaki_one_four_one", net_suffix="paper_tls",
        suffix="paper_tls_ret", add="tls_paper_ret.add.xml",
        phases={
            X: {"E20": 1, "-E43": 2, "-E22": 2},
            Y: {"E41": 1, "E40": 2, "-E14": 2},
            Z: {"E18": 1, "-E19": 1, "-E38": 2},
        },
    ),
    # v3:2 経路の Y・Z には交差道路がない(Y は E41→E14 の曲がり角、Z は E18↔E19 の直進だけ)ので信号は X だけ
    "1-1-2-x": dict(
        base="ishinomaki_one_two_one",
        dir="1-1-2", suffix="paper_x", add="tls_paper_x.add.xml", tls_set=[],
        unset=COMMON_UNSET + [Y],
        phases={
            X: {"E20": 1, "-E43": 1, "-E22": 2},
        },
    ),
}
GREEN, YELLOW = 35, 8


def run_netconvert(src: Path, dst: Path, unset: list[str], tls_set: list[str]) -> None:
    cmd = ["netconvert", "-s", str(src), "--tls.unset", ",".join(unset)]
    if tls_set:
        cmd += ["--tls.set", ",".join(tls_set)]
    cmd += ["-o", str(dst)]
    print("+", " ".join(cmd))
    subprocess.run(cmd, check=True)


MAJOR: dict[tuple[str, int], bool] = {}


def tls_links(net: Path) -> dict[str, dict[int, str]]:
    """tlsID -> {linkIndex: from edge}。あわせて MAJOR[(tls, idx)] に優先(state "O"/"M")かを入れる。"""
    out: dict[str, dict[int, str]] = {}
    for c in ET.parse(net).getroot().iter("connection"):
        tl = c.get("tl")
        if tl is None:
            continue
        idx = int(c.get("linkIndex"))
        prev = out.setdefault(tl, {}).get(idx)
        if prev is not None and prev != c.get("from"):
            raise SystemExit(f"{net.name}: {tl} linkIndex {idx} shared by {prev} and {c.get('from')}")
        out[tl][idx] = c.get("from")
        # 青のときの文字:優先の動き(信号を消したときの state が "O"/"M")は G、
        # 交差する流れに譲る動き(右折・U ターンなど、"o"/"m")は g(譲りながら進む)
        MAJOR[(tl, idx)] = MAJOR.get((tl, idx), True) and c.get("state") in ("O", "M")
    return out


def make_states(links: dict[int, str], phase_of: dict[str, int], tls: str) -> list[str]:
    n = max(links) + 1
    if sorted(links) != list(range(n)):
        raise SystemExit(f"{tls}: linkIndex not contiguous: {sorted(links)}")
    unknown = {e for e in links.values() if e not in phase_of}
    if unknown:
        raise SystemExit(f"{tls}: inflow edges without a phase: {sorted(unknown)}")
    def st(phase: int, ch: str) -> str:
        # 青の流入が 1 本だけの現示では交差する流れがないので、すべて G
        single = len({links[i] for i in range(n) if phase_of[links[i]] == phase}) == 1
        out = []
        for i in range(n):
            if phase_of[links[i]] != phase:
                out.append("r")
            elif ch == "G":
                out.append("G" if (single or MAJOR[(tls, i)]) else "g")
            else:
                out.append(ch)
        return "".join(out)
    return [st(1, "G"), st(1, "y"), st(2, "G"), st(2, "y")]


def write_add(path: Path, states_by_tls: dict[str, list[str]]) -> None:
    lines = ['<?xml version="1.0" encoding="UTF-8"?>',
             "<!-- generated by tools/make_paper_tls_net.py (JIP 26-S015f, §11). Do not edit. -->",
             "<additional>"]
    for tls, states in states_by_tls.items():
        lines.append(f'    <tlLogic id="{tls}" type="static" programID="paper" offset="0">')
        for i, s in enumerate(states):
            lines.append(f'        <phase duration="{GREEN if i % 2 == 0 else YELLOW}" state="{s}"/>')
        lines.append("    </tlLogic>")
    lines.append("</additional>")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def write_cfg(src_cfg: Path, dst_cfg: Path, net_name: str, add_name: str) -> None:
    tree = ET.parse(src_cfg)
    inp = tree.getroot().find("input")
    inp.find("net-file").set("value", net_name)
    af = inp.find("additional-files")
    af.set("value", af.get("value") + "," + add_name)
    ET.indent(tree)
    tree.write(dst_cfg, encoding="UTF-8", xml_declaration=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--layouts", default="1-1-2,1-1-4,1-1-2-x,1-1-2-r,1-1-2-xr,1-1-4-r")
    ap.add_argument("--check", action="store_true", help="生成せずに検査だけ")
    a = ap.parse_args()
    for layout in a.layouts.split(","):
        spec = LAYOUTS[layout]
        data = ROOT / spec.get("dir", layout) / "data"
        base = spec["base"]
        src_net = data / f"{base}.net.xml"
        # net_suffix があれば既存の net をそのまま使う(現示だけ違う版。netconvert は走らせない)
        dst_net = data / f"{base}_{spec.get('net_suffix', spec['suffix'])}.net.xml"
        add = data / spec["add"]
        src_cfg = data / f"{base}.sumocfg"
        dst_cfg = data / f"{base}_{spec['suffix']}.sumocfg"
        if not a.check and "net_suffix" not in spec:
            run_netconvert(src_net, dst_net, spec["unset"], spec["tls_set"])
        MAJOR.clear()
        links = tls_links(dst_net)
        expected = set(spec["phases"])
        if set(links) != expected:
            raise SystemExit(f"{layout}: traffic lights in new net = {sorted(links)}, expected {sorted(expected)}")
        # 追加ファイル・sumocfg も対応していること(--check のとき)
        if a.check:
            add_ids = {t.get("id") for t in ET.parse(add).getroot().iter("tlLogic")}
            if add_ids != expected:
                raise SystemExit(f"{layout}: tlLogic in {add.name} = {sorted(add_ids)}, expected {sorted(expected)}")
            inp = ET.parse(dst_cfg).getroot().find("input")
            if inp.find("net-file").get("value") != dst_net.name or add.name not in inp.find("additional-files").get("value").split(","):
                raise SystemExit(f"{layout}: {dst_cfg.name} does not point to {dst_net.name} / {add.name}")
        order = [t for t in (X, Y, Z) if t in expected]
        states = {t: make_states(links[t], spec["phases"][t], t) for t in order}
        for t, s in states.items():
            print(f"{layout} {t}: links={links[t]}")
            print(f"    phases={s}")
        print(f"[check] {layout}: traffic lights = {{{', '.join(order)}}}  ({dst_net.name})")
        if not a.check:
            write_add(add, states)
            write_cfg(src_cfg, dst_cfg, dst_net.name, add.name)
            print(f"wrote {dst_net.name} {add.name} {dst_cfg.name}")


if __name__ == "__main__":
    sys.exit(main())
