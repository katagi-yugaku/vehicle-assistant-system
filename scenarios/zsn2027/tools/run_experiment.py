#!/usr/bin/env python3
"""ZSN2027 の実験を計算機（Slurm）に投入する、または手元で回す（Phase 5、2026-12-30）。

    # repository root から
    python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml --print-only
    python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml           # Slurm に投入
    python3 scenarios/zsn2027/tools/run_experiment.py scenarios/zsn2027/experiments/smoke.toml --local --jobs 7

流れ（JIP 改訂版の tools/run_experiment.py と同じ考え方）:
  1. 実験定義（experiments/*.toml）から条件 × seed のタスク一覧を作る
  2. scenarios/zsn2027 の code / configs / data / tools / experiments を runs/<実験ID>/frozen/scenarios/zsn2027 に凍結する
     （--ref を付けると git archive でその commit から。付けなければ作業ツリーから copy し、git の状態を記録する）。
     投入後にファイルを変えても、実行中のジョブには影響しない
  3. Slurm のジョブ配列（1,000 タスクごとに分ける）と、全タスク終了後の集計ジョブ（--dependency=afterany）を投入する。
     集計ジョブは tools/finalize_experiment.py で集計・検証し、結果をメールで送る
  --local: Slurm を使わずに、同じタスクを手元で並列に回して集計まで行う（動作確認用）
  --print-only: 凍結とタスク一覧だけを作り、sbatch のコマンドを表示する（投入しない）
  --docker IMAGE: 各タスクと集計を docker の container（scenarios/zsn2027/docker/Dockerfile。SUMO 1.20.0 + libsumo）で回す。
     repository と runs を同じ path で mount し、呼び出した user の uid/gid で動かす。--docker-tar（tools/build_docker_image.sh
     が作る tar と指紋）が必要。image のない node はタスクの冒頭で tar を読み込み、image の指紋が投入時と一致するかを
     確かめる（違えばそのタスクは失敗）。login node では docker を使わない

出力: scenarios/zsn2027/runs/<YYYYmmdd-HHMM>_<name>/
  frozen/   凍結したコード（実行に使う）
  tasks.tsv タスク番号・条件・seed・--set の一覧
  out/<条件>/seed_<seed>/  各 run の出力（run_config.json など）と run.log・status.txt
  slurm/    sbatch の script と Slurm の log
  final/    集計（metrics.csv など）・検証・メールの本文
  manifest.json  実験定義・commit・引数・タスク数
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import datetime as dt
import itertools
import json
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

try:
    import tomllib as _toml
except ModuleNotFoundError:  # Python < 3.11
    import tomli as _toml

ZSN_DIR = Path(__file__).resolve().parent.parent
REPO_DIR = ZSN_DIR.parent.parent
FROZEN_PARTS = ("code", "configs", "data", "tools", "experiments")
MAX_ARRAY = int(os.environ.get("ZSN_MAX_ARRAY", "1000"))   # 計算機の MaxArraySize は 1001（JIP 改訂版の手順書）


def parse_seeds(text: str) -> list[int]:
    seeds = []
    for part in str(text).split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-")
            seeds += list(range(int(a), int(b) + 1))
        elif part:
            seeds.append(int(part))
    return seeds


def load_spec(path: Path) -> dict:
    spec = _toml.loads(path.read_text(encoding="utf-8"))
    if "experiment" not in spec or "factors" not in spec:
        raise SystemExit(f"{path}: [experiment] and [factors] are required")
    return spec


def expand_conditions(spec: dict) -> list[tuple[str, list[str]]]:
    """[factors] の各表の組み合わせ → (条件名, --set の並び)。"""
    factors = list(spec["factors"].items())
    names = [list(levels.items()) for _, levels in factors]
    out = []
    for combo in itertools.product(*names):
        name = "_".join(level for level, _ in combo)
        sets = [s for _, values in combo for s in values]
        out.append((name, sets))
    if len({n for n, _ in out}) != len(out):
        raise SystemExit("condition names are not unique")
    # [experiment] exclude: 組み合わせから除く条件名（例: 通信方式なしで通信の値を変える条件）。知らない名前は誤り
    exclude = set(spec["experiment"].get("exclude", []))
    unknown = exclude - {n for n, _ in out}
    if unknown:
        raise SystemExit(f"exclude: unknown conditions {sorted(unknown)}")
    return [c for c in out if c[0] not in exclude]


def make_tasks(spec: dict, seeds=None, only_conditions=None) -> list[dict]:
    conditions = expand_conditions(spec)
    if only_conditions:
        wanted = set(only_conditions)
        unknown = wanted - {n for n, _ in conditions}
        if unknown:
            raise SystemExit(f"unknown conditions: {sorted(unknown)}")
        conditions = [c for c in conditions if c[0] in wanted]
    seeds = seeds or parse_seeds(spec["experiment"]["seeds"])
    tasks = []
    for name, sets in conditions:
        for seed in seeds:
            tasks.append({"index": len(tasks) + 1, "condition": name, "seed": seed, "sets": sets})
    return tasks


def git(*args) -> str | None:
    try:
        # -C は使わない（計算機の git は -C のない古い版）
        return subprocess.run(["git", *args], cwd=str(REPO_DIR), check=True, capture_output=True,
                              text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def freeze(run_root: Path, ref: str | None) -> dict:
    """scenarios/zsn2027 の実行に必要な部分を run_root/frozen/scenarios/zsn2027 に置く。"""
    target = run_root / "frozen" / "scenarios" / "zsn2027"
    target.mkdir(parents=True)
    rel = ZSN_DIR.relative_to(REPO_DIR).as_posix()
    if ref:
        commit = git("rev-parse", ref)
        if commit is None:
            raise SystemExit(f"git ref not found: {ref}")
        archive = subprocess.run(["git", "archive", commit, *[f"{rel}/{p}" for p in FROZEN_PARTS]],
                                 cwd=str(REPO_DIR), check=True, capture_output=True).stdout
        subprocess.run(["tar", "-x", "-C", str(run_root / "frozen")], input=archive, check=True)
        return {"source": "git archive", "ref": ref, "commit": commit, "dirty": False, "status": []}
    for part in FROZEN_PARTS:
        shutil.copytree(ZSN_DIR / part, target / part, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    status = git("status", "--porcelain", "--", rel)
    return {"source": "working tree copy", "ref": None, "commit": git("rev-parse", "HEAD"),
            "dirty": bool(status), "status": (status or "").splitlines()}


def preflight(run_root: Path, backend: str, args=None) -> str:
    """投入の前に、実行に使う Python と SUMO で backend（libsumo / traci）を読み込めるかを確かめる。SUMO_HOME を返す。

    --docker のときは呼ばない（login node では docker を使えない。libsumo は image の build で、
    image の一致は各タスクの冒頭で、計算 node の上で確かめる）。
    """
    code_dir = run_root / "frozen" / "scenarios" / "zsn2027" / "code"
    probe = ("import os, sys, subprocess; sys.path.insert(0, sys.argv[1]); import run_zsn2027 as r; from pathlib import Path; "
             "h = r.resolve_sumo_home([], os.environ, Path(sys.argv[2])); sys.path.append(os.path.join(h, 'tools')); "
             f"import {backend}; "
             "v = subprocess.run([os.path.join(h, 'bin', 'sumo'), '--version'], capture_output=True, text=True).stdout; "
             "print(h, '/', (v.splitlines() or ['?'])[0])")
    cmd = [_python(), "-c", probe, str(code_dir), str(run_root / "frozen")]
    try:
        result = subprocess.run(cmd, capture_output=True, text=True)
    except OSError as exc:
        raise SystemExit(f"事前確認に失敗しました: {cmd[0]} を起動できません（{exc}）")
    if result.returncode != 0:
        raise SystemExit(f"事前確認に失敗しました: {_python()} と SUMO で {backend} を読み込めません。\n"
                         f"  SUMO_HOME={os.environ.get('SUMO_HOME')}\n  {result.stderr.strip().splitlines()[-1] if result.stderr else ''}\n"
                         "  SUMO_HOME を libsumo のある SUMO にする、ZSN_PYTHON で Python を指定する、"
                         "実験定義の backend を traci にする、のどれかで直してください（--skip-preflight で確認を飛ばせます）")
    return result.stdout.strip()


def write_tasks(run_root: Path, tasks: list[dict]) -> None:
    lines = ["index\tcondition\tseed\tsets"]
    for t in tasks:
        lines.append(f"{t['index']}\t{t['condition']}\t{t['seed']}\t{json.dumps(t['sets'], ensure_ascii=False)}")
    (run_root / "tasks.tsv").write_text("\n".join(lines) + "\n", encoding="utf-8")


def _python() -> str:
    return os.environ.get("ZSN_PYTHON", sys.executable if os.environ.get("ZSN_USE_CURRENT_PYTHON") else "python3")


def docker_mounts(run_root: Path) -> list[Path]:
    """container に同じ path で mount する directory（repository と、repository の外なら runs）。"""
    mounts = [REPO_DIR]
    if not run_root.is_relative_to(REPO_DIR):
        mounts.append(run_root.parent)
    return mounts


def docker_prefix(args, run_root: Path, network: bool, name: str | None = None, extra_env=()) -> str:
    """docker run の前半（image 名まで）。uid/gid は呼び出した user。path は host と同じにする。"""
    parts = ["docker", "run", "--rm", "--init", "--user", "$(id -u):$(id -g)", "-e", "HOME=/tmp",
             "-e", "PYTHONDONTWRITEBYTECODE=1", "-w", shlex.quote(str(REPO_DIR))]
    if not network:
        parts += ["--network", "none"]
    if name:
        # Slurm の cgroup は container に効かないので、1 タスク分の CPU・メモリを docker で制限する。
        # hostname は host と同じにする（run.log・status.txt にノード名を残すため）
        parts += ["--name", name, "--hostname", "$(hostname)"]
        if network is False:
            parts += ["--cpus", "1", "--memory", shlex.quote(args.mem)]
    for m in docker_mounts(run_root):
        parts += ["-v", shlex.quote(f"{m}:{m}")]
    for e in extra_env:
        parts += ["-e", e]
    parts += [shlex.quote(x) for x in args.docker_run_arg]
    parts.append(shlex.quote(args.docker))
    cmd = " ".join(parts)
    # preflight では shell を通さないので、$(id -u) をここで埋める
    return cmd if name or extra_env else cmd.replace("$(id -u):$(id -g)", f"{os.getuid()}:{os.getgid()}")


FINGERPRINT_IN_IMAGE = "/opt/zsn2027-image.fingerprint"   # docker/Dockerfile が build のときに書く


def read_docker_fingerprint(tar: str) -> str:
    """tools/build_docker_image.sh が tar の横に書いた指紋（image の中身: SUMO・libsumo・Python の package の sha256）。"""
    side = Path(os.path.abspath(tar) + ".fingerprint")
    if not Path(tar).exists() or not side.exists():
        raise SystemExit(f"{tar} と {side.name} がありません。先に image を build する:\n"
                         "  sbatch -p ubuntu -w chopin scenarios/zsn2027/tools/build_docker_image.sh")
    text = side.read_text(encoding="utf-8").strip()
    if not text:
        raise SystemExit(f"{side} が空です")
    return text


def docker_guard(args) -> str:
    """sbatch の script の冒頭: node に image がなければ --docker-tar から読み込み、投入時と同じ中身の image か
    （image に入っている指紋が一致するか）を確かめる。docker の image ID は image store によって表し方が違うので使わない。"""
    img, want = shlex.quote(args.docker), shlex.quote(args.docker_fingerprint)
    tar = shlex.quote(os.path.abspath(args.docker_tar))
    fp = f"docker run --rm --network none --entrypoint cat {img} {FINGERPRINT_IN_IMAGE} 2>/dev/null || true"
    lines = ["export PATH=\"$PATH:/snap/bin\"          # snap 版の docker（paganini）",
             f"if ! docker image inspect {img} >/dev/null 2>&1; then",
             f"  flock /tmp/zsn2027_docker_load.lock sh -c 'docker image inspect {img} >/dev/null 2>&1 || docker load -i {tar}'",
             "fi",
             f"have=$({fp})",
             f'if [ "$have" != {want} ]; then',
             f'  echo "docker image {args.docker} on $(hostname): 指紋 ${{have:-なし}}（投入時は {args.docker_fingerprint}）" >&2',
             "  exit 3", "fi"]
    return "\n".join(lines) + "\n"


def task_command(run_root: Path, index_expr: str, container: str | None, args=None) -> str:
    runner = run_root / "frozen" / "scenarios" / "zsn2027" / "tools" / "run_task.py"
    if args is not None and args.docker:
        name = 'zsn2027_${SLURM_JOB_ID:-local}_${SLURM_ARRAY_TASK_ID:-0}'
        return (f"{docker_prefix(args, run_root, network=False, name=name)} python3 {shlex.quote(str(runner))} "
                f"{shlex.quote(str(run_root))} {index_expr}")
    cmd = f"{shlex.quote(_python())} {shlex.quote(str(runner))} {shlex.quote(str(run_root))} {index_expr}"
    if container:
        cmd = f"apptainer exec --bind {shlex.quote(str(REPO_DIR))} {shlex.quote(container)} {cmd}"
    return cmd


def finalize_command(run_root: Path, args) -> str:
    final_tool = run_root / "frozen" / "scenarios" / "zsn2027" / "tools" / "finalize_experiment.py"
    tail = f"{shlex.quote(str(final_tool))} {shlex.quote(str(run_root))}" + (" --dry-run-mail" if args.dry_run_mail else "")
    if not args.docker:
        return f"{shlex.quote(_python())} {tail}"
    # メールの設定（~/.config/evac-mail）は読み取り専用で mount する。SMTP に出るので network は有効
    mail_dir = Path(os.environ.get("EVAC_MAIL_CONFIG", "~/.config/evac-mail/gmail.ini")).expanduser().parent
    env = ["EVAC_MAIL_CONFIG=/evac-mail/gmail.ini"] + (
        [shlex.quote(f"EVAC_MAIL_TO={os.environ['EVAC_MAIL_TO']}")] if os.environ.get("EVAC_MAIL_TO") else [])
    prefix = docker_prefix(args, run_root, network=True, name="zsn2027_finalize_${SLURM_JOB_ID:-local}", extra_env=env)
    mount = f"-v {shlex.quote(f'{mail_dir}:/evac-mail:ro')} " if mail_dir.is_dir() else ""
    return prefix.replace("docker run ", f"docker run {mount}", 1) + f" python3 {tail}"


def write_slurm(run_root: Path, tasks: list[dict], args) -> list[list[str]]:
    """sbatch の script を書き、投入するコマンド（配列ごと＋集計）を返す。集計の依存は {ARRAY_JOB_IDS} を後で埋める。"""
    slurm = run_root / "slurm"
    slurm.mkdir()
    n = len(tasks)
    commands = []
    common = [f"--partition={args.partition}", *([f"--exclude={args.exclude}"] if args.exclude else []),
              *args.sbatch_extra]
    for k, start in enumerate(range(0, n, MAX_ARRAY)):
        size = min(MAX_ARRAY, n - start)
        script = slurm / f"array_{k + 1}.sh"
        env_lines = "" if args.docker else "\n".join(
            f"export {v}={shlex.quote(os.environ[v])}" for v in ("SUMO_HOME", "ZSN_PYTHON") if os.environ.get(v)) + "\n"
        script.write_text("#!/bin/bash\nset -eu\n" + env_lines + (docker_guard(args) if args.docker else "")
                          + task_command(run_root, f"$((SLURM_ARRAY_TASK_ID + {start}))", args.container, args) + "\n",
                          encoding="utf-8")
        commands.append(["sbatch", "--parsable", f"--job-name=zsn_{args.name}" + (f"_{k + 1}" if n > MAX_ARRAY else ""),
                         *common, f"--array=1-{size}%{args.max_parallel}", "--cpus-per-task=1", f"--mem={args.mem}",
                         f"--time={args.time}", f"--output={slurm}/task_%A_%a.out", str(script)])
    finalize = slurm / "finalize.sh"
    finalize.write_text("#!/bin/bash\nset -eu\n" + (docker_guard(args) if args.docker else "")
                        + finalize_command(run_root, args) + "\n", encoding="utf-8")
    commands.append(["sbatch", "--parsable", f"--job-name=zsn_{args.name}_finalize", *common,
                     "--dependency=afterany:{ARRAY_JOB_IDS}", "--cpus-per-task=1", "--mem=4G", "--time=02:00:00",
                     f"--output={slurm}/finalize_%j.out", str(finalize)])
    return commands


def submit(commands: list[list[str]]) -> list[str]:
    ids = []
    for cmd in commands[:-1]:
        ids.append(subprocess.run(cmd, check=True, capture_output=True, text=True).stdout.strip().split(";")[0])
    final = [c.replace("{ARRAY_JOB_IDS}", ":".join(ids)) for c in commands[-1]]
    ids.append(subprocess.run(final, check=True, capture_output=True, text=True).stdout.strip().split(";")[0])
    return ids


def run_local(run_root: Path, tasks: list[dict], jobs: int, dry_run_mail: bool) -> int:
    runner = run_root / "frozen" / "scenarios" / "zsn2027" / "tools" / "run_task.py"

    def one(t):
        return subprocess.run([sys.executable, str(runner), str(run_root), str(t["index"])]).returncode

    with cf.ThreadPoolExecutor(max_workers=jobs) as pool:
        codes = list(pool.map(one, tasks))
    final_tool = run_root / "frozen" / "scenarios" / "zsn2027" / "tools" / "finalize_experiment.py"
    subprocess.run([sys.executable, str(final_tool), str(run_root), *(["--dry-run-mail"] if dry_run_mail else [])],
                   check=True)
    return 0 if all(c == 0 for c in codes) else 1


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("spec", help="experiments/*.toml")
    p.add_argument("--name", help="実験の名前（既定: 実験定義の name）")
    p.add_argument("--seeds", help="seed を絞る（例: 1-2）")
    p.add_argument("--conditions", help="条件を絞る（カンマ区切り。例: tls_dtn_R0.5,notls_dtn_R0.5）")
    p.add_argument("--ref", help="凍結する git の commit / ブランチ（例: origin/main）。なければ作業ツリーから copy")
    p.add_argument("--print-only", action="store_true", help="投入せずに sbatch のコマンドを表示する")
    p.add_argument("--local", action="store_true", help="Slurm を使わずに手元で回す（動作確認用）")
    p.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1), help="--local の並列数")
    p.add_argument("--partition", default=os.environ.get("ZSN_PARTITION", "ubuntu"))
    p.add_argument("--max-parallel", type=int, default=32, help="配列ごとの同時実行数（sbatch --array の %%）")
    p.add_argument("--mem", default="2G", help="1 タスクのメモリ（sbatch --mem）")
    p.add_argument("--time", default="00:30:00", help="1 タスクの上限時間（sbatch --time）")
    p.add_argument("--exclude", help="使わないノード（sbatch --exclude）")
    p.add_argument("--sbatch-extra", action="append", default=[], help="sbatch にそのまま足す引数。繰り返し可")
    p.add_argument("--container", help="apptainer の image（.sif）。指定すると各タスクを apptainer exec で回す")
    p.add_argument("--docker", default=os.environ.get("ZSN_DOCKER_IMAGE"),
                   help="docker の image（例: zsn2027-sumo:1.20.0）。各タスクと集計を docker run で回す")
    p.add_argument("--docker-tar", help="tools/build_docker_image.sh が作った image の tar（横に .fingerprint）。"
                   "image のない node で docker load する")
    p.add_argument("--docker-run-arg", action="append", default=[],
                   help="docker run にそのまま足す引数（例: --docker-run-arg=--userns=keep-id）。繰り返し可")
    p.add_argument("--dry-run-mail", action="store_true", help="メールを送らずに本文を表示する")
    p.add_argument("--runs-root", default=str(ZSN_DIR / "runs"))
    p.add_argument("--skip-preflight", action="store_true", help="libsumo / traci を読み込めるかの事前確認を飛ばす")
    args = p.parse_args(argv)
    if args.docker and args.container:
        raise SystemExit("--docker と --container は同時に使えません")
    if args.docker and args.local:
        raise SystemExit("--docker は Slurm への投入（と --print-only）だけで使えます")
    args.docker_fingerprint = None
    if args.docker:
        if not args.docker_tar:
            raise SystemExit("--docker には --docker-tar（tools/build_docker_image.sh が作る tar）が必要です")
        args.docker_fingerprint = read_docker_fingerprint(args.docker_tar)

    spec_path = Path(args.spec).resolve()
    spec = load_spec(spec_path)
    args.name = args.name or spec["experiment"]["name"]
    tasks = make_tasks(spec, parse_seeds(args.seeds) if args.seeds else None,
                       args.conditions.split(",") if args.conditions else None)
    run_id = dt.datetime.now().strftime("%Y%m%d-%H%M") + f"_{args.name}"
    run_root = Path(args.runs_root).resolve() / run_id
    if run_root.exists():
        raise SystemExit(f"{run_root} already exists (同じ分に同じ名前の実験。--name で名前を変える)")
    run_root.mkdir(parents=True)
    frozen = freeze(run_root, args.ref)
    shutil.copy2(spec_path, run_root / "experiment.toml")
    write_tasks(run_root, tasks)
    conditions = sorted({t["condition"] for t in tasks})
    manifest = {"run_id": run_id, "created": dt.datetime.now().isoformat(timespec="seconds"),
                "spec": str(spec_path.relative_to(REPO_DIR)) if spec_path.is_relative_to(REPO_DIR) else str(spec_path),
                "experiment": spec["experiment"], "factors": spec["factors"], "conditions": conditions,
                "tasks": len(tasks), "frozen": frozen, "mode": "local" if args.local else "slurm",
                "args": {k: v for k, v in vars(args).items() if k not in ("spec",)}}
    (run_root / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"実験ID: {run_id}\nタスク: {len(tasks)}（条件 {len(conditions)} × seed {len(tasks) // max(1, len(conditions))}）")
    print(f"凍結: {frozen['source']} commit={frozen['commit']} dirty={frozen['dirty']}")
    if args.docker:
        print(f"docker: {args.docker}（指紋 {args.docker_fingerprint}、tar {args.docker_tar}）")
    if frozen["dirty"]:
        print("注意: scenarios/zsn2027 に commit していない変更があります（manifest.json に記録しました）")
    if frozen["commit"] is None:
        print("注意: git の commit を取得できませんでした（各 run の run_config.json に commit が残りません）")
    if args.docker:
        print("事前確認: docker は login node で使えないので、計算 node の上で各タスクの冒頭に image の指紋を確かめます")
    elif not args.skip_preflight:
        sumo_home = preflight(run_root, spec["experiment"].get("backend", "libsumo"), args)
        print(f"事前確認: {_python()} + SUMO（{sumo_home}）で {spec['experiment'].get('backend', 'libsumo')} を読み込めました")
    if args.local:
        return run_local(run_root, tasks, args.jobs, args.dry_run_mail)
    commands = write_slurm(run_root, tasks, args)
    if args.print_only:
        print("投入するコマンド（--print-only なので投入しません）:")
        for c in commands:
            print("  " + " ".join(shlex.quote(x) for x in c))
        return 0
    if shutil.which("sbatch") is None:
        raise SystemExit("sbatch が見つかりません（計算機の login node で実行するか、--local / --print-only を使う）")
    ids = submit(commands)
    manifest["slurm_job_ids"] = ids
    (run_root / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print("投入しました。配列: " + " ".join(ids[:-1]) + f"、集計: {ids[-1]}")
    print(f"取り消し: scancel {' '.join(ids)}")
    print(f"進み具合: python3 {run_root}/frozen/scenarios/zsn2027/tools/experiment_status.py {run_root}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
