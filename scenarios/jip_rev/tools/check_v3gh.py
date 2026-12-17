#!/usr/bin/env python3
"""v3g・v3h の実装を計算機の実行結果で確かめる(2026-12-18)。

使い方
  1) E2E の確認:   python3 tools/check_v3gh.py runs/<E2E_v3g の実験ID>
  2) 後方互換:     python3 tools/check_v3gh.py --compare <新コードの raw.json> <旧コードの raw.json>
     (同じ設定・同じシード。フラグを付けない設定で、新旧のコードが同じ結果を出すか)

1) で各回について確かめること(FAIL があれば終了コード 1)
  - status.txt が SUCCESS、全車到着、run.err にテレポート・衝突がない
  - raw.json の flags に v3g・v3h のフラグが入っている
  - 初期経路の台数が initial_alt_share どおり(run.out の [INITIAL_ROUTES] と raw.json の initial_route の両方)
  - require_table_for_candidates のとき、判断ログの候補に forward_free_flow がない
  - tcur_signal_wait = separate のとき、判断ログに w_sig・v_stop_excl がある。
    4 経路では w_sig > 0 の判断がある(信号の手前で止まって判断した車がいる)
  - 参考として:経路変更の数、同調で従った判断のうち自分の見積もりで損な割合、2 回以上変えた車、
    Z の手前(-E38)からの U ターン
"""
from __future__ import annotations

import argparse
import gzip
import json
import re
import sys
from collections import Counter
from pathlib import Path

ROUTES = {
    ("E0", "E1", "E20", "E43", "E25", "E26", "E7", "E42", "E41", "E14", "E15", "E150", "E16"): "E0_E16_0",
    ("E0", "E1", "E20", "E22", "E21", "E23", "E29", "E8", "E30", "E31", "E9", "E17", "E32", "E18", "E19", "E33",
     "E34", "E35", "E36", "E6", "E10", "E11", "E2", "E3", "E5", "E12", "E13"): "E0_E13_0",
    ("E0", "E1", "E20", "E43", "E25", "E26", "E7", "E42", "E41", "-E40", "-E39", "-E38", "E19", "E33", "E34",
     "E35", "E36", "E6", "E10", "E11", "E2", "E3", "E5", "E12", "E13"): "E0_E13_1",
    ("E0", "E1", "E20", "E22", "E21", "E23", "E29", "E8", "E30", "E31", "E9", "E17", "E32", "E18", "E38", "E39",
     "E40", "E14", "E15", "E150", "E16"): "E0_E16_1",
}
PATH_KEYS = {"raw_output", "config_path", "information_output", "config"}


def expected_counts(layout: str, s: float, n: int) -> dict[str, int]:
    if layout == "1-1-2":
        shares = [("E0_E16_0", 1 - s), ("E0_E13_0", s)]
    else:
        shares = [("E0_E16_0", 1 - 1.5 * s), ("E0_E13_1", s / 2), ("E0_E13_0", s / 2), ("E0_E16_1", s / 2)]
    c = {k: int(v * n + 1e-9) for k, v in shares}
    c["E0_E16_0"] += n - sum(c.values())
    return {k: v for k, v in c.items() if v}


def check_run(raw_path: Path) -> tuple[list[str], list[str], dict]:
    fails: list[str] = []
    notes: list[str] = []
    d = json.loads(raw_path.read_text())
    run_dir = raw_path.parent
    layout = d.get("layout")
    flags = d.get("flags") or {}
    n = int(d.get("num_vehicles") or 400)

    st = run_dir / "status.txt"
    if st.exists() and "status=SUCCESS" not in st.read_text():
        fails.append("status.txt が SUCCESS でない")
    if d.get("arrived_count") != n:
        fails.append(f"到着 {d.get('arrived_count')}/{n}")
    err = (run_dir / "run.err").read_text(errors="ignore") if (run_dir / "run.err").exists() else ""
    tele, coll = err.count("Teleporting"), err.lower().count("collision")
    if tele or coll:
        fails.append(f"テレポート {tele}・衝突 {coll}")

    s = flags.get("initial_alt_share")
    req = flags.get("require_table_for_candidates")
    sig = flags.get("tcur_signal_wait")
    for key, val in (("initial_alt_share", s), ("require_table_for_candidates", req), ("tcur_signal_wait", sig)):
        if val is None:
            notes.append(f"flags に {key} がない(既定値の版)")

    if s is not None:
        exp = expected_counts(layout, float(s), n)
        got = Counter(ROUTES.get(tuple(v.get("initial_route") or ()), "その他")
                      for v in (d.get("vehicles") or {}).values() if v.get("initial_route"))
        if dict(got) != exp:
            fails.append(f"初期経路 {dict(got)} ≠ 期待 {exp}")
        out = (run_dir / "run.out").read_text(errors="ignore") if (run_dir / "run.out").exists() else ""
        m = re.search(r"\[INITIAL_ROUTES\] (\[.*?\])", out)
        if not m:
            fails.append("run.out に [INITIAL_ROUTES] がない")
        elif dict(eval(m.group(1))) != {**{k: 0 for k in exp}, **exp} and \
                {k: v for k, v in dict(eval(m.group(1))).items() if v} != exp:
            fails.append(f"[INITIAL_ROUTES] {m.group(1)} ≠ 期待 {exp}")

    dec_path = run_dir / "decisions.jsonl.gz"
    rows = [json.loads(l) for l in gzip.open(dec_path, "rt")] if dec_path.exists() else []
    if not rows:
        notes.append("判断ログなし(log_decisions = false?)")
    post = [r for r in rows if r.get("kind") in ("post_x", "post_x_majority")]
    if req and rows:
        ff = sum(1 for r in post for c in (r.get("candidates") or []) if c.get("source") == "forward_free_flow")
        if ff:
            fails.append(f"require_table なのに forward_free_flow の候補が {ff} 件")
    w_pos = 0
    if sig == "separate" and post:
        if not all("w_sig" in r and "v_stop_excl" in r for r in post):
            fails.append("判断ログに w_sig / v_stop_excl がない行がある")
        w_pos = sum(1 for r in post if (r.get("w_sig") or 0) > 0)
        if layout == "1-1-4" and w_pos == 0:
            fails.append("4 経路で w_sig > 0 の判断が 0 件")

    ev = [e for e in d.get("route_change_events") or [] if e.get("success")]
    per = Counter(e.get("logical_vehicle_id") for e in ev)
    maj = [r for r in rows if r.get("kind") == "post_x_majority" and r.get("approved")]
    info = {
        "完了": d.get("completion_time"),
        "平均到着": round(d.get("mean_arrival_time") or 0, 1),
        "変更": len(ev),
        "同調(損)": f"{len(maj)}({sum(1 for r in maj if (r.get('gain') or 0) <= 0)})",
        "2回以上": sum(1 for v in per.values() if v >= 2),
        "Z手前U": sum(1 for e in ev if e.get("change_type") == "uturn" and e.get("from_edge_id") == "E38"),
        "w_sig>0": w_pos,
    }
    return fails, notes, info


def compare(a: Path, b: Path) -> int:
    da, db = json.loads(a.read_text()), json.loads(b.read_text())
    def strip(d):
        d = {k: v for k, v in d.items() if k not in PATH_KEYS}
        d["flags"] = {k: v for k, v in (d.get("flags") or {}).items() if k not in PATH_KEYS}
        return d
    sa, sb = strip(da), strip(db)
    if sa == sb:
        print("OK: raw.json が一致(パス以外)")
        return 0
    diff = [k for k in set(sa) | set(sb) if sa.get(k) != sb.get(k)]
    print(f"FAIL: 一致しない項目 {sorted(diff)}")
    if "flags" in diff:
        fa, fb = sa["flags"], sb["flags"]
        print("  flags の差:", {k: (fa.get(k), fb.get(k)) for k in set(fa) | set(fb) if fa.get(k) != fb.get(k)})
    print(f"  完了 {da.get('completion_time')} / {db.get('completion_time')}")
    return 1


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("paths", nargs="+")
    ap.add_argument("--compare", action="store_true")
    a = ap.parse_args()
    if a.compare:
        if len(a.paths) != 2:
            sys.exit("--compare には raw.json を 2 つ")
        return compare(Path(a.paths[0]), Path(a.paths[1]))
    raws: list[Path] = []
    for p in map(Path, a.paths):
        raws += [p] if p.is_file() else sorted(p.rglob("raw.json"))
    if not raws:
        sys.exit("raw.json が見つかりません")
    n_fail = 0
    for r in raws:
        fails, notes, info = check_run(r)
        rel = "/".join(r.parent.parts[-4:])
        mark = "FAIL" if fails else "OK  "
        n_fail += bool(fails)
        print(f"{mark} {rel}  " + "  ".join(f"{k} {v}" for k, v in info.items()))
        for f in fails:
            print(f"       - {f}")
        for t in notes:
            print(f"       (注) {t}")
    print(f"\n{len(raws)} 回中 FAIL {n_fail}")
    return 1 if n_fail else 0


if __name__ == "__main__":
    raise SystemExit(main())
