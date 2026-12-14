#!/usr/bin/env python3
"""
実験を 1 コマンドで投入する(JIP 26-S015f 改訂。scenarios/jip_rev の中だけで完結)。

    cd scenarios/jip_rev
    tools/run_experiment.sh experiments/E3.toml                 # Slurm に投入
    tools/run_experiment.sh experiments/E3.toml --print-only    # 投入せずに sbatch のコマンドを表示
    tools/run_experiment.sh experiments/E3.toml --backend local --seeds 1-2 --set end_simulation_time=300

流れ:
  1. jip_rev の code / tools / experiments に未コミットの変更があれば止める(--allow-dirty で試験時のみ許可)
  2. 実験 ID を決める: YYYYmmdd-HHMM_<名前>_<コミット短縮形>
  3. code / tools / experiments を runs/<実験ID>/frozen に凍結する(git archive)
  4. 実行ごとの設定 toml、tasks.tsv、manifest.json を作る
  5. Slurm のジョブ配列(1 実験 1 配列、同時実行数 --max-parallel)と、
     全タスク終了後に走る集計ジョブ(--dependency=afterany)を投入する
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import platform
import shlex
import shutil
import socket
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

if sys.version_info >= (3, 11):
    import tomllib as toml_loader
else:
    import tomli as toml_loader

ROOT = Path(__file__).resolve().parent.parent          # .../scenarios/jip_rev
FROZEN_PATHS = ["code", "tools", "experiments"]
TASK_FIELDS = ["task_id", "layout", "condition", "variant", "seed", "config", "run_dir",
               "early_rate", "v2v_rate"]
# 設定ファイルではなく runner の位置引数で渡す値。実験全体(spec 直下)でも、版ごと([variants.X])でも書ける。
RUN_ARG_KEYS = ("early_rate", "v2v_rate")


def sh(cmd: list[str], **kw) -> str:
    return subprocess.run(cmd, check=True, capture_output=True, text=True, **kw).stdout.strip()


def git(*args: str, cwd) -> str:
    """git を cwd で実行する(古い git 1.8 系は `git -C` に対応していないため cwd で渡す)。"""
    return sh(["git", *args], cwd=str(cwd))


def toml_value(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v)
    return json.dumps(str(v), ensure_ascii=False)


def variant_flags_for_layout(flags: dict, layout: str) -> dict:
    """v3:版のフラグに構成ごとの上書き([variants.<版>.by_layout."<構成>"])を当てる。
    by_layout がなければ元のフラグのまま(既存の実験定義は変わらない)。"""
    base = {k: v for k, v in flags.items() if k != "by_layout"}
    return {**base, **((flags.get("by_layout") or {}).get(layout) or {})}


def parse_seeds(text: str) -> list[int]:
    a, _, b = text.partition("-")
    return list(range(int(a), int(b or a) + 1))


def parse_set(items: list[str]) -> dict:
    out = {}
    for item in items:
        key, _, raw = item.partition("=")
        try:
            out[key.strip()] = toml_loader.loads(f"v = {raw.strip()}")["v"]
        except Exception:
            out[key.strip()] = raw.strip()
    return out


def git_state(ref: str | None, allow_dirty: bool) -> tuple[str, str, bool, str, str]:
    """
    凍結するコードのコミットを決める。

    --ref を指定した場合(計算機での通常の使い方):そのコミットの scenarios/jip_rev を
      git のオブジェクトから直接凍結する。作業ツリーの jip_rev は投入スクリプトとして使うだけ。
    --ref を省略した場合:HEAD に scenarios/jip_rev があれば HEAD を使い、
      jip_rev に未コミットの変更があれば止める(--allow-dirty なら作業ツリーをそのまま写す)。
    """
    top = git("rev-parse", "--show-toplevel", cwd=ROOT)
    prefix = os.path.relpath(ROOT, top)
    ref_name = ref or "HEAD"
    try:
        commit = git("rev-parse", "--verify", f"{ref_name}^{{commit}}", cwd=top)
    except subprocess.CalledProcessError:
        sys.exit(f"ERROR: git の参照 {ref_name!r} が見つかりません(git fetch origin を実行しましたか)")
    try:
        git("cat-file", "-e", f"{commit}:{prefix}/code", cwd=top)
    except subprocess.CalledProcessError:
        sys.exit(f"ERROR: {ref_name} ({commit[:7]}) に {prefix}/code がありません。"
                 "計算機では --ref origin/jip/revision-26S015f を指定してください。")
    dirty = False
    if ref is None:
        dirty_lines = git("status", "--porcelain", "--untracked-files=all", "--",
                          *[f"{prefix}/{p}" for p in FROZEN_PATHS], cwd=top)
        dirty = bool(dirty_lines)
        if dirty and not allow_dirty:
            sys.exit("ERROR: jip_rev に未コミットの変更があります。コミットしてから投入してください"
                     "(試験時のみ --allow-dirty)。\n" + dirty_lines)
    else:
        # 作業ツリーの投入スクリプトとコミットの内容が違えば知らせる(凍結はコミットから行う)
        differ = []
        for line in git("ls-tree", "-r", commit, "--", f"{prefix}/tools", cwd=top).splitlines():
            meta, path = line.split("\t", 1)
            blob = meta.split()[2]
            local = Path(top) / path
            if not local.is_file() or git("hash-object", str(local), cwd=top) != blob:
                differ.append(path)
        if differ:
            print(f"[warn] 作業ツリーの {prefix}/tools が {ref_name} と違います。"
                  f"実行には {ref_name} のコードを使います。", file=sys.stderr)
    return commit, commit[:7], dirty, prefix, ref_name


def freeze(dest: Path, commit: str, dirty: bool, prefix: str) -> None:
    dest.mkdir(parents=True)
    if not dirty:
        top = git("rev-parse", "--show-toplevel", cwd=ROOT)
        # パス指定はリポジトリ直下から解釈させる(サブディレクトリで実行すると失敗するため)
        archive = subprocess.Popen(
            ["git", "archive", f"{commit}:{prefix}", *FROZEN_PATHS],
            stdout=subprocess.PIPE, cwd=top,
        )
        subprocess.run(["tar", "-x", "-C", str(dest)], stdin=archive.stdout, check=True)
        if archive.wait() != 0:
            sys.exit("ERROR: git archive failed")
        return
    ignore = shutil.ignore_patterns("__pycache__", "*.pyc")
    for p in FROZEN_PATHS:
        shutil.copytree(ROOT / p, dest / p, ignore=ignore)


def tool_versions(python: str) -> dict:
    code = (
        "import json,sys\n"
        "d={'python':sys.version.split()[0]}\n"
        "for m in ('traci','sumolib','numpy','tomli'):\n"
        "    try:\n"
        "        mod=__import__(m); d[m]=getattr(mod,'__version__',None) or 'installed'\n"
        "    except Exception as e: d[m]=f'missing ({e.__class__.__name__})'\n"
        "print(json.dumps(d))\n"
    )
    try:
        info = json.loads(sh([python, "-c", code]))
    except Exception as exc:
        info = {"error": str(exc)}
    sumo_home = os.environ.get("SUMO_HOME", "")
    sumo_bin = shutil.which("sumo") or (os.path.join(sumo_home, "bin", "sumo") if sumo_home else "")
    try:
        info["sumo"] = sh([sumo_bin, "--version"]).splitlines()[0]
    except Exception:
        info["sumo"] = f"unknown (SUMO_HOME={sumo_home or 'unset'})"
    return info


def build(args) -> tuple[Path, dict]:
    spec_path = Path(args.spec).resolve()
    spec = toml_loader.loads(spec_path.read_text())
    name = args.name or spec["name"]
    commit, short, dirty, prefix, ref_name = git_state(args.ref, args.allow_dirty)
    stamp = dt.datetime.now().strftime("%Y%m%d-%H%M")
    exp_id = f"{stamp}_{name}_{short}{'-dirty' if dirty else ''}"
    run_root = (ROOT / args.runs_root / exp_id).resolve()
    if run_root.exists():
        sys.exit(f"ERROR: {run_root} already exists")

    aggregator = spec.get("aggregator", "aggregate_experiment.py")
    if "/" in aggregator or not (ROOT / "tools" / aggregator).is_file():
        sys.exit(f"ERROR: aggregator {aggregator!r} が tools/ にありません")

    seeds = parse_seeds(args.seeds) if args.seeds else list(range(spec["seed_start"], spec["seed_end"] + 1))
    layouts = args.layouts.split(",") if args.layouts else spec["layouts"]
    extra = parse_set(args.set or [])
    conditions = spec["conditions"]
    if args.conditions:
        wanted = args.conditions.split(",")
        unknown = [c for c in wanted if c not in conditions]
        if unknown:
            sys.exit(f"ERROR: --conditions の {unknown} が実験定義にありません({sorted(conditions)})")
        conditions = {c: conditions[c] for c in wanted}
    variants = spec["variants"]
    if args.variants:
        wanted = args.variants.split(",")
        unknown = [v for v in wanted if v not in variants]
        if unknown:
            sys.exit(f"ERROR: --variants の {unknown} が実験定義にありません({sorted(variants)})")
        variants = {v: variants[v] for v in wanted}
    # 版ごとの位置引数(早期避難率、通信可能な車両の割合)。版に書けばそれを、なければ実験全体の値を使う。
    run_args = {}
    for variant, flags in variants.items():
        by_layout = flags.get("by_layout") or {}
        unknown_layouts = set(by_layout) - set(spec["layouts"])
        if unknown_layouts:
            sys.exit(f"ERROR: {variant}: by_layout の構成 {sorted(unknown_layouts)} が layouts にありません")
        for lay, over in by_layout.items():
            bad = set(over) & set(RUN_ARG_KEYS)
            if bad:
                sys.exit(f"ERROR: {variant}: by_layout.{lay} に {sorted(bad)} は書けません(版の直下に書く)")
        ra = {k: float(flags.get(k, extra.get(k, spec.get(k, 1.0)))) for k in RUN_ARG_KEYS}
        for k, v in ra.items():
            if not 0.0 <= v <= 1.0:
                sys.exit(f"ERROR: {variant}: {k}={v} は 0〜1 にしてください")
        run_args[variant] = ra

    frozen = run_root / "frozen"
    freeze(frozen, commit, dirty, prefix)
    cfg_dir = run_root / "configs"
    cfg_dir.mkdir()
    shutil.copy2(spec_path, cfg_dir / f"spec_{spec_path.name}")

    tasks: list[dict] = []
    condition_meta = {}
    for layout in layouts:
        for cond, cinfo in conditions.items():
            base_text = (frozen / "code" / cinfo["config"]).read_text()
            base_cfg = toml_loader.loads(base_text)
            for key, val in (cinfo.get("expect") or {}).items():
                if base_cfg.get(key) != val:
                    sys.exit(f"ERROR: {cinfo['config']}: {key}={base_cfg.get(key)!r}, expected {val!r}")
            condition_meta[cond] = {
                "config": cinfo["config"],
                "mu_theta": base_cfg.get("active_route_change_threshold_center"),
                "sigma_theta": base_cfg.get("active_route_change_threshold_spread"),
                "p_follow": base_cfg.get("p_follow"),
            }
            for variant, flags in variants.items():
                merged = {k: v for k, v in {**variant_flags_for_layout(flags, layout), **extra}.items()
                          if k not in RUN_ARG_KEYS}
                overlap = set(merged) & set(base_cfg)
                if overlap:
                    sys.exit(f"ERROR: flags already defined in {cinfo['config']}: {sorted(overlap)}")
                cfg_file = cfg_dir / f"{layout}__{cond}__{variant}.toml"
                lines = [base_text.rstrip("\n"), "", f"# ---- {name} / {variant} (run_experiment.py) ----"]
                lines += [f"{k} = {toml_value(v)}" for k, v in merged.items()]
                cfg_file.write_text("\n".join(lines) + "\n")
                for seed in seeds:
                    tasks.append({
                        "task_id": len(tasks) + 1, "layout": layout, "condition": cond,
                        "variant": variant, "seed": seed, "config": str(cfg_file),
                        "run_dir": str(run_root / layout / cond / variant / f"r{seed:03d}"),
                        "early_rate": run_args[variant]["early_rate"],
                        "v2v_rate": run_args[variant]["v2v_rate"],
                    })

    with open(run_root / "tasks.tsv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=TASK_FIELDS, delimiter="\t", lineterminator="\n")
        w.writeheader()
        w.writerows(tasks)

    manifest = {
        "experiment_id": exp_id,
        "name": name,
        "description": spec.get("description", ""),
        "spec": os.path.relpath(spec_path, ROOT),
        "code_ref": ref_name,
        "code_commit": commit,
        "code_dirty": dirty,
        "code_path": str(frozen / "code"),
        "submit_command": " ".join(shlex.quote(a) for a in sys.argv),
        "backend": args.backend,
        "layouts": layouts,
        "conditions": condition_meta,
        "variants": variants,
        "run_args": run_args,
        "extra_flags": extra,
        "seeds": [seeds[0], seeds[-1]] if seeds else [],
        "early_rate": spec.get("early_rate", 1.0),
        "v2v_rate": spec.get("v2v_rate", 1.0),
        "compare": spec.get("compare", {}),
        "aggregator": spec.get("aggregator", "aggregate_experiment.py"),
        "planned_runs": len(tasks),
        "host": socket.gethostname(),
        "submitted_at": dt.datetime.now().isoformat(timespec="seconds"),
        "versions": tool_versions(args.python),
        "platform": platform.platform(),
    }
    (run_root / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False))
    (run_root / "slurm").mkdir()
    return run_root, manifest


def submit_slurm(run_root: Path, manifest: dict, args) -> None:
    """
    Slurm に投入する。配列ジョブのサイズ上限(MaxArraySize、初期設定 1001 → 番号は 1000 まで)を超えないよう、
    EVAC_MAX_ARRAY(既定 1000)タスクずつの配列に分ける。k 番目の配列のタスク i は、
    tasks.tsv の task_id = offset_k + i を実行する(run_task.sh が EVAC_TASK_OFFSET を足す)。
    集計ジョブはすべての配列が終わってから走る(afterany)。同時実行数 --max-parallel は配列ごとの上限。
    """
    n = manifest["planned_runs"]
    name = manifest["name"]
    tools = run_root / "frozen" / "tools"     # 凍結したスクリプトを使う
    env = f"ALL,EVAC_PYTHON={args.python}"
    chunk = max(1, int(os.environ.get("EVAC_MAX_ARRAY", "1000")))
    # 改訂(12/10):計算ノードの指定。--nodelist は配列ジョブだけ(集計ジョブはどこでもよい)、
    # --exclude と --sbatch-extra は配列・集計の両方に付ける。
    node_opts = ([f"--nodelist={args.nodelist}"] if args.nodelist else [])
    common_opts = ([f"--exclude={args.exclude}"] if args.exclude else []) + list(args.sbatch_extra or [])
    arrays = []
    for k, offset in enumerate(range(0, n, chunk)):
        size = min(chunk, n - offset)
        arrays.append([
            "sbatch", "--parsable", f"--job-name=va_{name}" + (f"_{k + 1}" if n > chunk else ""),
            f"--partition={args.partition}", *node_opts, *common_opts,
            f"--array=1-{size}%{args.max_parallel}", "--cpus-per-task=1", f"--mem={args.mem}",
            f"--time={args.time_limit}",
            f"--output={run_root}/slurm/task_%A_%a.out", f"--error={run_root}/slurm/task_%A_%a.out",
            f"--export={env},EVAC_TASK_OFFSET={offset}", str(tools / "slurm/run_task.sh"), str(run_root),
        ])
    finalize = [
        "sbatch", "--parsable", f"--job-name=va_{name}_finalize", f"--partition={args.partition}",
        *common_opts, "--dependency=afterany:{ARRAY_JOB_IDS}", "--cpus-per-task=1", "--mem=4G", "--time=02:00:00",
        f"--output={run_root}/slurm/finalize_%j.out", f"--error={run_root}/slurm/finalize_%j.out",
        f"--export={env},EVAC_JIP_REV={ROOT}", str(tools / "finalize_experiment.sh"), str(run_root),
    ] + (["--dry-run-mail"] if args.dry_run_mail else [])
    cmd_file = run_root / "slurm" / "submit_commands.sh"
    cmd_file.write_text("#!/usr/bin/env bash\n# run_experiment.py が組み立てた投入コマンド\n"
                        + "".join(" ".join(shlex.quote(c) for c in a) + "\n" for a in arrays)
                        + " ".join(shlex.quote(c) for c in finalize) + "\n")
    print(f"[experiment] {manifest['experiment_id']}  runs={n}  arrays={len(arrays)} (最大 {chunk} タスクずつ)")
    for a in arrays:
        print(" ".join(shlex.quote(c) for c in a))
    print(" ".join(shlex.quote(c) for c in finalize))
    if args.print_only:
        print(f"[print-only] 投入していません({cmd_file})。不要なら {run_root} を削除してください。")
        return
    array_ids = []
    for a in arrays:
        try:
            array_ids.append(sh(a).split(";")[0])
        except subprocess.CalledProcessError as exc:
            if array_ids:
                print(f"[error] 途中まで投入した配列を取り消してください: scancel {' '.join(array_ids)}", file=sys.stderr)
            sys.exit(f"ERROR: sbatch が失敗しました: {(exc.stderr or '').strip()}")
    finalize = [c.replace("{ARRAY_JOB_IDS}", ":".join(array_ids)) for c in finalize]
    fin_id = sh(finalize).split(";")[0]
    m = json.loads((run_root / "manifest.json").read_text())
    m["slurm"] = {"array_job_id": array_ids[0], "array_job_ids": array_ids, "finalize_job_id": fin_id,
                  "nodelist": args.nodelist, "exclude": args.exclude, "sbatch_extra": list(args.sbatch_extra or [])}
    (run_root / "manifest.json").write_text(json.dumps(m, indent=2, ensure_ascii=False))
    print(f"[submitted] array job(s) {' '.join(array_ids)} ({n} tasks, max {args.max_parallel} parallel each), "
          f"finalize job {fin_id}")
    print(f"  状況: squeue -u $USER   /   tools/experiment_status.sh {run_root}")
    print(f"  取消: scancel {' '.join(array_ids)} {fin_id}")


def run_local(run_root: Path, manifest: dict, args) -> int:
    n = manifest["planned_runs"]
    tools = run_root / "frozen" / "tools"
    env = dict(os.environ, EVAC_PYTHON=args.python, EVAC_JIP_REV=str(ROOT))

    def one(i: int) -> int:
        with open(run_root / "slurm" / f"task_local_{i}.out", "w") as out:
            return subprocess.run(["bash", str(tools / "slurm/run_task.sh"), str(run_root), str(i)],
                                  stdout=out, stderr=subprocess.STDOUT, env=env).returncode

    print(f"[local] {manifest['experiment_id']}  runs={n}  parallel={args.max_parallel}")
    if args.print_only:
        return 0
    with ThreadPoolExecutor(max_workers=args.max_parallel) as ex:
        codes = list(ex.map(one, range(1, n + 1)))
    print(f"[local] finished: {codes.count(0)}/{n} exit 0")
    fin = ["bash", str(tools / "finalize_experiment.sh"), str(run_root)]   # 実行権限がなくても動くように + (["--dry-run-mail"] if args.dry_run_mail else [])
    return subprocess.run(fin, env=env).returncode


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("spec", help="experiments/*.toml")
    p.add_argument("--name", help="実験名(既定は spec の name)")
    p.add_argument("--backend", choices=["slurm", "local"], default="slurm")
    p.add_argument("--print-only", action="store_true", help="投入せずにコマンドを表示する")
    p.add_argument("--ref", help="凍結するコードの git 参照(計算機では origin/jip/revision-26S015f)")
    p.add_argument("--allow-dirty", action="store_true", help="未コミットの変更を許す(試験用)")
    p.add_argument("--seeds", help="例: 1-2(試験用にシード範囲を上書き)")
    p.add_argument("--layouts", help="例: 1-1-2(試験用に構成を絞る)")
    p.add_argument("--conditions", help="例: mu150_p010(試験用に条件を絞る)")
    p.add_argument("--variants", help="例: v2v_only,v2v_dtn(試験用に版を絞る)")
    p.add_argument("--set", action="append", help="全実行に追加する設定 KEY=VALUE(試験用)")
    p.add_argument("--max-parallel", type=int, default=int(os.environ.get("EVAC_MAX_PARALLEL", "32")))
    p.add_argument("--partition", default=os.environ.get("EVAC_PARTITION", "ubuntu"))   # basic は bach が不調(11/19)なので当面 ubuntu
    p.add_argument("--nodelist", default=os.environ.get("EVAC_NODELIST"),
                   help="配列ジョブを走らせるノード(例: elgar)。sbatch --nodelist に渡す。"
                        "配列の各タスクはこのノードだけで走る")
    p.add_argument("--exclude", default=os.environ.get("EVAC_EXCLUDE"),
                   help="使わないノード(例: bach)。sbatch --exclude に渡す")
    p.add_argument("--sbatch-extra", action="append", default=[],
                   help="sbatch にそのまま足す引数(例: --sbatch-extra=--nice=0)。繰り返し可")
    p.add_argument("--mem", default="4G",
                   help="1 タスクのメモリ(sbatch --mem)。既定 4G。集計ジョブは常に 4G")
    p.add_argument("--time-limit", default="02:00:00")
    p.add_argument("--runs-root", default="runs")
    p.add_argument("--python", default=os.environ.get("EVAC_PYTHON", "python3"))
    p.add_argument("--dry-run-mail", action="store_true", help="メールを送らずに件名と本文を表示する")
    args = p.parse_args()
    run_root, manifest = build(args)
    print(f"[prepared] {run_root}")
    if args.backend == "slurm":
        submit_slurm(run_root, manifest, args)
        return 0
    return run_local(run_root, manifest, args)


if __name__ == "__main__":
    sys.exit(main())
