#!/usr/bin/env python3
"""
判断の記録(log_decisions = true で runner が書く decisions.jsonl.gz)を、条件 × 版ごとにまとめる。

    python3 tools/analyze_decisions.py runs/<実験ID> --out results/<実験ID>/decisions

見るもの
  分岐前(E0/E1):表(経路 A・B の平均旅行時間)を持って判断した車・持たないまま通過した車の台数、
                 変更した車の短縮時間と θ、変更しなかった車の最後の判断の短縮時間と θ、情報の古さ、
                 時刻ごとの表の値(経路 A・B の平均と差)
  分岐後       :承認された U ターンの回数・短縮時間・θ
  θ < 0 の運転者の数
  v3(12/14):経路変更の車ごとの回数の分布(0/1/2/3/4 以上、raw.json から)、理由 × 種類、
             走った edge に戻るため除いた候補の数、期限切れで使わなかった件数、判断に使った表の古さの最大値
出力: decisions_summary.csv、decisions_timeline.csv、decisions.md
"""
from __future__ import annotations

import argparse
import csv
import gzip
import json
import statistics
from collections import defaultdict
from pathlib import Path

TIME_BIN = 300


def med(xs):
    xs = [x for x in xs if x is not None]
    return round(statistics.median(xs), 1) if xs else None


def mean(xs):
    xs = [x for x in xs if x is not None]
    return round(sum(xs) / len(xs), 1) if xs else None


def find_runs(root: Path) -> list[dict]:
    tasks = root / "tasks.tsv"
    if tasks.is_file():
        with open(tasks) as f:
            rows = list(csv.DictReader(f, delimiter="\t"))
        return [r for r in rows if (Path(r["run_dir"]) / "decisions.jsonl.gz").is_file()]
    return [{"layout": "", "condition": p.parent.parent.name, "variant": p.parent.name, "seed": p.name,
             "run_dir": str(p)} for p in sorted(q.parent for q in root.rglob("decisions.jsonl.gz"))]


def is_route_a(route_key: str) -> bool:
    return route_key.endswith("E16")


def analyze_run(run_dir: Path) -> dict:
    with gzip.open(run_dir / "decisions.jsonl.gz", "rt", encoding="utf-8") as f:
        recs = [json.loads(line) for line in f]
    theta = {}
    pre = defaultdict(list)
    noinfo = set()
    uturns = []
    timeline = defaultdict(list)
    draws, majority = [], []          # 改訂(§9.3)
    postx_v = defaultdict(list)       # 改訂(§3.4):T_cur の速度の出どころ
    postx_gain = []
    for d in recs:
        theta.setdefault(d["veh"], d.get("theta"))
        if d["kind"] == "pre_x":
            pre[d["veh"]].append(d)
            a = next((v for k, v in d["info"].items() if is_route_a(k)), None)
            b = next((v for k, v in d["info"].items() if not is_route_a(k)), None)
            timeline[int(d["t"] // TIME_BIN) * TIME_BIN].append((a, b, d["t"] - d["info_time"]))
        elif d["kind"] == "pre_x_no_info":
            noinfo.add(d["veh"])
        elif d["kind"] == "post_x" and d.get("approved") and d.get("candidates"):
            if d["candidates"][0]["type"] == "uturn":
                uturns.append(d)
        elif d["kind"] == "majority_draw":
            draws.append(d)
        elif d["kind"] == "post_x_majority" and d.get("note") is None:
            majority.append(d)
        elif d["kind"] == "post_x_majority":       # legacy_uturn の記録用の評価
            majority.append(d)
        if d["kind"] == "post_x":
            if d.get("v_source"):
                postx_v[d["v_source"]].append(d.get("v_used"))
            if d.get("candidates"):
                postx_gain.append(d.get("gain"))
    # v3:経路変更の回数(raw.json)、候補の除外・期限切れ(decisions)
    v3 = {"rc_dist": {}, "rc_reason_type": {}, "excluded_traveled": 0, "ttl_expired": 0, "used_info_age_max": None}
    for d in recs:
        if d.get("excluded_traveled"):
            v3["excluded_traveled"] += int(d["excluded_traveled"])
        if d["kind"] == "ttl_expired":
            v3["ttl_expired"] += 1
        elif d["kind"] in ("pre_x", "post_x", "post_x_majority", "majority_draw") and d.get("info_time") is not None:
            age = d["t"] - d["info_time"]
            v3["used_info_age_max"] = age if v3["used_info_age_max"] is None else max(v3["used_info_age_max"], age)
    raw_path = run_dir / "raw.json"
    if raw_path.is_file():
        raw = json.loads(raw_path.read_text())
        succ = [e for e in (raw.get("route_change_events") or []) if e.get("success")]
        per_veh = defaultdict(int)
        for e in succ:
            per_veh[e["logical_vehicle_id"]] += 1
        dist = defaultdict(int)
        dist[0] = int(raw.get("num_vehicles") or 0) - len(per_veh)
        for c in per_veh.values():
            dist[min(c, 4)] += 1
        v3["rc_dist"] = dict(dist)
        rt = defaultdict(int)
        for e in succ:
            rt[f"{e['reason']}/{'forward' if e['change_type'] == 'route_change' else e['change_type']}"] += 1
        v3["rc_reason_type"] = dict(rt)
    changed = [next(x for x in v if x["approved"]) for v in pre.values() if any(x["approved"] for x in v)]
    kept = [v[-1] for v in pre.values() if not any(x["approved"] for x in v)]
    return {
        "theta_negative": sum(1 for t in theta.values() if t is not None and t < 0),
        "prex_with_info": len(pre),
        "prex_without_info": len(noinfo - set(pre)),
        "prex_changed": len(changed),
        "prex_changed_gain": [x["gain"] for x in changed],
        "prex_changed_theta": [x["theta"] for x in changed],
        "prex_changed_time": [x["t"] for x in changed],
        "prex_kept_gain": [x["gain"] for x in kept],
        "prex_kept_theta": [x["theta"] for x in kept],
        "prex_info_age": [x["t"] - x["info_time"] for v in pre.values() for x in v],
        "uturn": len(uturns),
        "uturn_gain": [x["gain"] for x in uturns],
        "uturn_theta": [x["theta"] for x in uturns],
        "uturn_theta_negative": sum(1 for x in uturns if x["theta"] < 0),
        "majority_draws": len(draws),
        "majority_follow": sum(1 for x in draws if x.get("follow")),
        "majority_gain": [x.get("gain") for x in majority if x.get("candidates")],
        "majority_nonpos": sum(1 for x in majority if x.get("candidates") and (x.get("gain") or 0) <= 0),
        "majority_forward": sum(1 for x in majority if x.get("maneuver") == "forward_reroute"),
        "postx_gain": postx_gain,
        "postx_v_used": [v for vs in postx_v.values() for v in vs],
        "postx_v_source": {k: len(v) for k, v in postx_v.items()},
        "timeline": timeline,
        "v3": v3,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("root")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    root, out = Path(a.root).resolve(), Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    runs = find_runs(root)
    if not runs:
        print(f"[decisions] {root} に decisions.jsonl.gz がありません")
        return 0

    groups: dict[tuple, list[dict]] = defaultdict(list)
    for r in runs:
        groups[(r["layout"], r["condition"], r["variant"])].append(analyze_run(Path(r["run_dir"])))

    summary, timeline_rows = [], []
    for (layout, cond, var), rs in sorted(groups.items()):
        cat = lambda k: [x for r in rs for x in r[k]]
        summary.append({
            "layout": layout, "condition": cond, "variant": var, "n_runs": len(rs),
            "theta_negative_per_run": mean([r["theta_negative"] for r in rs]),
            "prex_with_info_per_run": mean([r["prex_with_info"] for r in rs]),
            "prex_without_info_per_run": mean([r["prex_without_info"] for r in rs]),
            "prex_changed_per_run": mean([r["prex_changed"] for r in rs]),
            "prex_changed_gain_median": med(cat("prex_changed_gain")),
            "prex_changed_theta_median": med(cat("prex_changed_theta")),
            "prex_changed_time_median": med(cat("prex_changed_time")),
            "prex_kept_gain_median": med(cat("prex_kept_gain")),
            "prex_kept_theta_median": med(cat("prex_kept_theta")),
            "prex_info_age_median": med(cat("prex_info_age")),
            "uturn_per_run": mean([r["uturn"] for r in rs]),
            "uturn_gain_median": med(cat("uturn_gain")),
            "uturn_theta_median": med(cat("uturn_theta")),
            "uturn_theta_negative_total": sum(r["uturn_theta_negative"] for r in rs),
            # 改訂(§9.6):同調で従った判断のうち、短縮時間 ≤ 0(損な変更)の割合
            "majority_draws_per_run": mean([r["majority_draws"] for r in rs]),
            "majority_follow_per_run": mean([r["majority_follow"] for r in rs]),
            "majority_gain_median": med(cat("majority_gain")),
            "majority_nonpositive_share": (round(sum(r["majority_nonpos"] for r in rs)
                                                 / max(1, len(cat("majority_gain"))), 3)
                                           if cat("majority_gain") else None),
            "majority_forward_total": sum(r["majority_forward"] for r in rs),
            # 改訂(§3.4):分岐後の判断の短縮時間と T_cur の速度
            "postx_gain_median": med(cat("postx_gain")),
            "postx_v_used_median": med(cat("postx_v_used")),
            "postx_v_source": json.dumps({k: sum(r["postx_v_source"].get(k, 0) for r in rs)
                                          for k in sorted({k for r in rs for k in r["postx_v_source"]})}),
            # v3:車ごとの回数の分布(1 回あたりの台数)、理由 × 種類(1 回あたり)、除外・期限切れ
            **{f"rc_veh_{k}_per_run": mean([r["v3"]["rc_dist"].get(k, 0) for r in rs]) for k in (0, 1, 2, 3, 4)},
            **{f"rc_{k.replace('/', '_')}_per_run": mean([r["v3"]["rc_reason_type"].get(k, 0) for r in rs])
               for k in ("normalcy/forward", "normalcy/uturn", "majority/forward", "majority/uturn")},
            "excluded_traveled_per_run": mean([r["v3"]["excluded_traveled"] for r in rs]),
            "ttl_expired_per_run": mean([r["v3"]["ttl_expired"] for r in rs]),
            "used_info_age_max": max((r["v3"]["used_info_age_max"] for r in rs
                                      if r["v3"]["used_info_age_max"] is not None), default=None),
        })
        bins = defaultdict(list)
        for r in rs:
            for k, v in r["timeline"].items():
                bins[k].extend(v)
        for k in sorted(bins):
            A = [x[0] for x in bins[k]]
            B = [x[1] for x in bins[k]]
            timeline_rows.append({
                "layout": layout, "condition": cond, "variant": var, "t_from": k, "t_to": k + TIME_BIN,
                "n_decisions": len(bins[k]), "route_a_median": med(A), "route_b_median": med(B),
                "gain_median": med([x - y for x, y in zip(A, B) if x is not None and y is not None]),
                "info_age_median": med([x[2] for x in bins[k]]),
            })

    for name, rows in (("decisions_summary.csv", summary), ("decisions_timeline.csv", timeline_rows)):
        with open(out / name, "w", newline="") as f:
            if not rows:          # 分岐前の判断が一度もない(短い試験など)
                continue
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)

    lines = ["## 判断の記録(1 回あたりの平均台数・回数、値は中央値)", "",
             "| 条件 | 版 | 回数 | 分岐前で表あり | 表なしで通過 | 分岐前で変更 | 変更時の短縮 / θ | 見送り時の短縮 / θ | 情報の古さ | U ターン | U ターンの短縮 / θ | θ<0 の人 |",
             "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for s in summary:
        lines.append(
            f"| {s['condition']} | {s['variant']} | {s['n_runs']} | {s['prex_with_info_per_run']} | "
            f"{s['prex_without_info_per_run']} | {s['prex_changed_per_run']} | "
            f"{s['prex_changed_gain_median']} / {s['prex_changed_theta_median']} | "
            f"{s['prex_kept_gain_median']} / {s['prex_kept_theta_median']} | {s['prex_info_age_median']} s | "
            f"{s['uturn_per_run']} | {s['uturn_gain_median']} / {s['uturn_theta_median']} | "
            f"{s['theta_negative_per_run']} |")
    lines += ["", "## 同調と分岐後の判断(改訂 12/10)", "",
              "| 条件 | 版 | 同調の抽選 | 従った | 従った判断の短縮(中央値) | 短縮 ≤ 0 の割合 | 前方変更 | 分岐後の短縮(中央値) | T_cur の速度(中央値) | 速度の出どころ |",
              "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for s in summary:
        lines.append(
            f"| {s['condition']} | {s['variant']} | {s['majority_draws_per_run']} | {s['majority_follow_per_run']} | "
            f"{s['majority_gain_median']} | {s['majority_nonpositive_share']} | {s['majority_forward_total']} | "
            f"{s['postx_gain_median']} | {s['postx_v_used_median']} | {s['postx_v_source']} |")
    lines += ["", "## 経路変更の回数と内訳(v3、1 回あたりの平均)", "",
              "| 条件 | 版 | 0 回 | 1 回 | 2 回 | 3 回 | 4 回以上 | 正常性・前方 | 正常性・U ターン | 同調・前方 | 同調・U ターン | 除いた候補 | 期限切れ | 使った表の古さ(最大) |",
              "| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
    for s in summary:
        lines.append(
            f"| {s['condition']} | {s['variant']} | {s['rc_veh_0_per_run']} | {s['rc_veh_1_per_run']} | "
            f"{s['rc_veh_2_per_run']} | {s['rc_veh_3_per_run']} | {s['rc_veh_4_per_run']} | "
            f"{s['rc_normalcy_forward_per_run']} | {s['rc_normalcy_uturn_per_run']} | "
            f"{s['rc_majority_forward_per_run']} | {s['rc_majority_uturn_per_run']} | "
            f"{s['excluded_traveled_per_run']} | {s['ttl_expired_per_run']} | {s['used_info_age_max']} |")
    lines += ["", "- 分岐前の判断:経路 A の平均 − 経路 B の平均(短縮)> θ なら経路 B へ。U ターン:T_cur − U ターンの見積もり > θ。",
              "- 見送り時 = 分岐前で表を持って判断したが一度も変えなかった車の、最後の判断の値。",
              f"- 時刻ごとの表の値は decisions_timeline.csv({TIME_BIN} s ごと)。"]
    (out / "decisions.md").write_text("\n".join(lines) + "\n")
    print(f"[decisions] {len(runs)} runs -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
