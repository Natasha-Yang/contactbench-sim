"""Compare every task's forces under the old contact settings and the fast ones.

    python -m force_bench.validate_fast_contact run [--workers 3] [--reps 2] [--only NAME ...]
    python -m force_bench.validate_fast_contact report

``run`` rolls out each task that is not in ``VALIDATED_FAST_CONTACT_RIGS`` ``reps`` times with the old settings
(``base``: 100 mm gap, eager stepping) and ``reps`` times with the defaults (``new``).  One job writes to
``outputs/fast_contact_validation/<task>/<config>_<rep>/``; a finished job is never repeated, so an interrupted run
resumes where it stopped.  ``report`` reads whatever has finished and writes ``summary.md`` and ``summary.json``.

GPU runs are not bit-reproducible, so a force channel is judged against the run-to-run noise: ``within`` is the
largest RMS difference between two runs of the SAME settings, ``cross`` the mean RMS difference between an old and
a new run.  A channel is flagged when ``cross`` is more than 1.5 times ``within`` and is also more than 1% of the
channel's peak (and the peak is above 0.05 N), so that a channel which is quiet in both configurations is not.
"""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import os
import signal
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

RATIO = 1.5            # cross / within above which a channel differs from run-to-run noise
MIN_REL = 0.01         # ... and cross RMS above this fraction of the channel's peak
MIN_PEAK_N = 0.05      # channels that never reach this are noise
CONFIGS = ("new", "base")
TIMEOUT_S = 4 * 3600


def default_root() -> Path:
    from force_bench.paths import OUTPUTS_ROOT
    return OUTPUTS_ROOT / "fast_contact_validation"


def task_order(only=None) -> list[str]:
    """Unvalidated tasks, one name per scene module first and then the rest of the variants."""
    from force_bench.appendix_tasks.registry import BY_NAME
    from force_bench.rig import EXCLUDED_FROM_FAST_CONTACT, VALIDATED_FAST_CONTACT_RIGS

    todo = [name for name in BY_NAME
            if name not in VALIDATED_FAST_CONTACT_RIGS and name not in EXCLUDED_FROM_FAST_CONTACT]
    if only:
        unknown = sorted(set(only) - set(BY_NAME))
        if unknown:
            raise SystemExit(f"unknown task(s): {', '.join(unknown)}")
        return [name for name in only]
    first, rest, seen = [], [], set()
    for name in todo:
        module = BY_NAME[name].dotted
        (rest if module in seen else first).append(name)
        seen.add(module)
    return first + rest


# ── running ─────────────────────────────────────────────────────────────
def run_job(root: Path, task: str, config: str, rep: int) -> dict:
    out = root / task / f"{config}_{rep}"
    done = out / "run.json"
    if done.exists():
        return json.loads(done.read_text())
    out.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, TB_OUT_ROOT=str(out), TB_RENDER_FAST="1", TB_GELSIGHT_RENDER="0")
    for key in ("TB_RIGID_GAP", "TB_CUDA_GRAPH", "TB_FAST_CONTACT"):
        env.pop(key, None)
    if config == "base":
        env["TB_FAST_CONTACT"] = "0"
    start = time.time()
    timed_out = False
    with open(out / "log.txt", "w") as log:
        proc = subprocess.Popen([sys.executable, "-m", "force_bench.cli", "run", task], env=env,
                                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            rc = proc.wait(timeout=TIMEOUT_S)
        except subprocess.TimeoutExpired:
            timed_out = True
            os.killpg(proc.pid, signal.SIGKILL)
            rc = proc.wait()
    record = {"task": task, "config": config, "rep": rep, "rc": rc, "timed_out": timed_out,
              "wall_s": round(time.time() - start, 1)}
    done.write_text(json.dumps(record))
    print(f"[validate] {task} {config}_{rep} rc={rc} {record['wall_s']:.0f}s", flush=True)
    return record


def run(args) -> None:
    root = Path(args.root) if args.root else default_root()
    tasks = task_order(args.only)
    # per task: new first, so the fast result and its QA appear early; then the old settings
    jobs = [(t, c, r) for t in tasks for r in range(1, args.reps + 1) for c in CONFIGS]
    print(f"[validate] {len(tasks)} tasks, {len(jobs)} runs, {args.workers} at a time -> {root}", flush=True)
    with ThreadPoolExecutor(args.workers) as pool:
        list(pool.map(lambda job: run_job(root, *job), jobs))
    report(args)


# ── reading results ─────────────────────────────────────────────────────
def _task_dir(run_dir: Path) -> Path | None:
    found = sorted(run_dir.glob("appendix_tasks/*/")) + sorted(run_dir.glob("task/*/"))
    return found[0] if found else None


def qa_verdict(task_dir: Path | None):
    if task_dir is None:
        return None
    verdicts = []
    for name in ("appendix_qa.json", "rollout_qa.json"):
        path = task_dir / name
        if path.exists():
            verdicts.append(bool(json.loads(path.read_text()).get("pass")))
    return all(verdicts) if verdicts else None


def load_forces(task_dir: Path | None) -> dict[str, np.ndarray]:
    path = None if task_dir is None else task_dir / "rollout_forces.csv"
    if path is None or not path.exists():
        return {}
    rows = list(csv.reader(open(path)))
    head, body = rows[0], rows[1:]
    columns = {}
    for j, name in enumerate(head):
        if name.endswith("_N"):
            try:
                columns[name] = np.array([float(r[j]) if r[j] not in ("", "None") else np.nan for r in body])
            except (ValueError, IndexError):
                pass
    return columns


def _rms(a, b) -> float:
    n = min(len(a), len(b))
    return float("nan") if n == 0 else float(np.sqrt(np.mean((np.nan_to_num(a[:n]) - np.nan_to_num(b[:n])) ** 2)))


def collect(root: Path, task: str) -> dict:
    runs = {c: [] for c in CONFIGS}
    for run_dir in sorted((root / task).glob("*_*")):
        config, _, _ = run_dir.name.partition("_")
        meta = json.loads((run_dir / "run.json").read_text()) if (run_dir / "run.json").exists() else None
        if config in runs and meta is not None:
            directory = _task_dir(run_dir)
            runs[config].append({"meta": meta, "qa": qa_verdict(directory), "forces": load_forces(directory)})
    return runs


def judge(task: str, runs: dict) -> dict:
    row = {"task": task, "runs": {c: len(v) for c, v in runs.items()}, "flagged": [], "channels": 0}
    crashed = [r["meta"] for v in runs.values() for r in v if r["meta"]["rc"] != 0]
    row["qa"] = {c: sorted({r["qa"] for r in v if r["qa"] is not None}) for c, v in runs.items()}
    row["frames"] = {c: sorted({len(next(iter(r["forces"].values()))) for r in v if r["forces"]})
                     for c, v in runs.items()}
    if crashed:
        row["status"] = "crashed" if len(crashed) == sum(len(v) for v in runs.values()) else "some runs crashed"
        row["detail"] = [f"{m['config']}_{m['rep']} rc={m['rc']}{' (timeout)' if m['timed_out'] else ''}"
                         for m in crashed]
        return row
    if not runs["base"] or not runs["new"]:
        row["status"] = "incomplete"
        return row
    qa_old, qa_new = row["qa"]["base"], row["qa"]["new"]
    if qa_old == [True] and qa_new != [True]:
        row["status"] = "REGRESSED (QA passed with old settings)"
    elif qa_old != [True] and qa_new == [True]:
        row["status"] = "QA passes only with new settings"
    elif len(qa_old) > 1 or len(qa_new) > 1:
        row["status"] = "QA flips between runs"
    else:
        row["status"] = "same QA verdict"
    same = [set(r["forces"]) for v in runs.values() for r in v if r["forces"]]
    channels = sorted(set.intersection(*same)) if same else []
    row["channels"] = len(channels)
    for channel in channels:
        series = {c: [r["forces"][channel] for r in v if channel in r["forces"]] for c, v in runs.items()}
        within = [_rms(a, b) for c in CONFIGS for a, b in itertools.combinations(series[c], 2)]
        cross = float(np.nanmean([_rms(a, b) for a in series["base"] for b in series["new"]]))
        peak = max(float(np.nanmax(np.abs(s))) for v in series.values() for s in v)
        if peak < MIN_PEAK_N or cross < MIN_REL * peak:
            continue
        noise = max(within) if within else None
        if noise is None or (cross > RATIO * noise):
            means = {c: [round(float(np.nanmean(s)), 3) for s in series[c]] for c in CONFIGS}
            row["flagged"].append({"channel": channel, "peak": round(peak, 3), "cross_rms": round(cross, 3),
                                   "noise_rms": None if noise is None else round(noise, 3), "mean": means})
    if row["flagged"] and row["status"] == "same QA verdict":
        row["status"] = "forces differ"
    return row


def report(args) -> None:
    root = Path(args.root) if getattr(args, "root", None) else default_root()
    tasks = sorted(p.name for p in root.iterdir() if p.is_dir()) if root.exists() else []
    rows = [judge(task, collect(root, task)) for task in tasks]
    (root / "summary.json").write_text(json.dumps(rows, indent=1))
    verdict = lambda v: "-" if not v else "/".join("pass" if x else "FAIL" for x in v)  # noqa: E731
    lines = ["| task | runs old/new | QA old | QA new | result | channels flagged |", "|---|---|---|---|---|---|"]
    for r in rows:
        flagged = ", ".join(f"{f['channel']} ({f['cross_rms']} N vs noise {f['noise_rms']} N)" for f in r["flagged"])
        lines.append(f"| {r['task']} | {r['runs']['base']}/{r['runs']['new']} | {verdict(r['qa']['base'])} | "
                     f"{verdict(r['qa']['new'])} | {r['status']} | {flagged or '-'} |")
    (root / "summary.md").write_text("\n".join(lines) + "\n")
    counts = {}
    for r in rows:
        counts[r["status"]] = counts.get(r["status"], 0) + 1
    print("\n".join(lines))
    print("\n" + ", ".join(f"{n} {s}" for s, n in sorted(counts.items())))
    print(f"[validate] wrote {root / 'summary.md'}")


def main(argv=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="command", required=True)
    runner = sub.add_parser("run", help="run the old and new settings for every untested task, then report")
    runner.add_argument("--workers", type=int, default=3, help="rollouts to run at the same time on the GPU")
    runner.add_argument("--reps", type=int, default=2, help="runs per configuration (2 gives a noise estimate)")
    runner.add_argument("--only", nargs="+", help="task names to run instead of every untested task")
    for p in (runner, sub.add_parser("report", help="summarize the runs that have finished")):
        p.add_argument("--root", help="output directory (default: outputs/fast_contact_validation)")
    args = parser.parse_args(argv)
    if args.command == "run" and (args.workers < 1 or args.reps < 1):
        parser.error("--workers and --reps must be positive")
    run(args) if args.command == "run" else report(args)


if __name__ == "__main__":
    main()
