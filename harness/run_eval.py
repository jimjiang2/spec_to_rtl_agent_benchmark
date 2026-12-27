"""Main CLI to evaluate an RTL submission (or Golden ref_rtl) across benchmark tasks using cocotb + VCS."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import shutil
import sys
from pathlib import Path
import yaml

from harness.models import RunMeta, TaskResult
from harness.prepare_workspace import REPO_ROOT, load_benchmark_config, load_task_config
from harness.score import aggregate_run_report, render_report_markdown
from harness.vcs_runner import evaluate_task


def _snapshot_rtl(src_dir: Path, dst_dir: Path) -> None:
    if dst_dir.exists():
        shutil.rmtree(dst_dir)
    dst_dir.mkdir(parents=True, exist_ok=True)
    if not src_dir.is_dir():
        return
    for item in src_dir.rglob("*"):
        if item.is_file() and item.suffix.lower() in {".sv", ".v", ".svh", ".vh", ".f"}:
            rel = item.relative_to(src_dir)
            target = dst_dir / rel
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(item, target)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run cocotb + VCS RTL-Coding Benchmark evaluation.")
    parser.add_argument("--run-id", required=True, help="Unique run identifier (creates runs/<run-id>/).")
    source_grp = parser.add_mutually_exclusive_group(required=True)
    source_grp.add_argument(
        "--submission-dir",
        type=Path,
        help="Path to agent workspace containing <task_id>/rtl/ subdirectories.",
    )
    source_grp.add_argument(
        "--use-ref-rtl",
        action="store_true",
        help="Evaluate built-in Golden Reference RTL (tasks/<task_id>/ref_rtl/) for benchmark self-check.",
    )
    parser.add_argument("--tasks", default="all", help="Comma-separated task IDs or 'all' (default: all).")
    parser.add_argument("--agent", default="unknown", help="Agent name (e.g., codex, antigravity, golden).")
    parser.add_argument("--model", default="unknown", help="LLM model name (e.g., gpt-5, gemini-3, golden).")
    parser.add_argument("--mode", default="agent_self_sim", help="Evaluation mode (agent_self_sim | blind | ref_golden).")
    parser.add_argument("--seed", type=int, default=None, help="Random seed (default from benchmark.yaml).")
    parser.add_argument("--wave", action="store_true", help="Enable FSDB waveform dump (+define+WAVE_DUMP).")
    parser.add_argument("--notes", default="", help="Optional notes recorded in meta.yaml and report.")
    parser.add_argument("--runs-dir", type=Path, default=REPO_ROOT / "runs", help="Directory to store run outputs.")
    parser.add_argument("--keep-work", action="store_true", help="Keep VCS sim_build work directories after run.")
    args = parser.parse_args(argv)

    bench = load_benchmark_config(REPO_ROOT)
    seed = args.seed if args.seed is not None else bench.default_seed
    selected = (
        bench.tasks
        if args.tasks.strip().lower() == "all"
        else [t.strip() for t in args.tasks.split(",") if t.strip()]
    )
    for tid in selected:
        if tid not in bench.tasks:
            raise ValueError(f"Unknown task '{tid}'. Available: {bench.tasks}")

    run_dir = (args.runs_dir / args.run_id).resolve()
    if run_dir.exists():
        shutil.rmtree(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)

    meta = RunMeta(
        run_id=args.run_id,
        timestamp=dt.datetime.now().isoformat(timespec="seconds"),
        agent="golden" if args.use_ref_rtl and args.agent == "unknown" else args.agent,
        model="ref_rtl" if args.use_ref_rtl and args.model == "unknown" else args.model,
        mode="ref_golden" if args.use_ref_rtl else args.mode,
        seed=seed,
        submission_dir="tasks/*/ref_rtl" if args.use_ref_rtl else str(args.submission_dir.resolve()),
        notes=args.notes,
    )
    (run_dir / "meta.yaml").write_text(yaml.safe_dump(meta.model_dump(), sort_keys=False), encoding="utf-8")

    print("=" * 72)
    print(f"RTL-Coding Benchmark Evaluation | run_id={meta.run_id} | SIM=vcs (cocotb)")
    print(f"Agent={meta.agent} | Model={meta.model} | Mode={meta.mode} | Seed={seed}")
    print("=" * 72)

    task_results: list[TaskResult] = []
    for tid in selected:
        tcfg = load_task_config(tid, REPO_ROOT)
        if args.use_ref_rtl:
            rtl_src = REPO_ROOT / "tasks" / tid / "ref_rtl"
        else:
            rtl_src = args.submission_dir / tid / "rtl"

        snap_dir = run_dir / "submissions" / tid / "rtl"
        _snapshot_rtl(rtl_src, snap_dir)

        work_dir = run_dir / "work" / tid
        log_dir = run_dir / "logs" / tid

        print(f"\n>>> [{tid}] ({tcfg.tier}) top={tcfg.top_module} ...")
        tr = evaluate_task(
            task_cfg=tcfg,
            rtl_dir=snap_dir,
            work_dir=work_dir,
            log_dir=log_dir,
            seed=seed,
            wave=args.wave,
            repo_root=REPO_ROOT,
        )
        task_results.append(tr)

        if not tr.compiled:
            print(f"    COMPILE FAIL ({tr.compile_duration_sec:.1f}s): {tr.compile_error_summary}")
        else:
            print(f"    COMPILE PASS ({tr.compile_duration_sec:.1f}s)")
            for tb in tr.tb_results:
                tag = "PASS" if tb.status == "pass" else tb.status.upper()
                print(
                    f"      - {tb.tb_name:18s}: {tag:13s} "
                    f"({tb.passed_tests}/{tb.expected_tests}, {tb.duration_sec:.2f}s)"
                )
        print(f"    => Task Score: {tr.score:.2f} / 100 (Strict: {tr.strict_score:.2f}, Full Pass: {tr.full_pass})")

        if not args.keep_work and work_dir.exists():
            shutil.rmtree(work_dir, ignore_errors=True)

    if not args.keep_work and (run_dir / "work").exists():
        shutil.rmtree(run_dir / "work", ignore_errors=True)

    report = aggregate_run_report(bench, meta, task_results)
    report_json = run_dir / "report.json"
    report_md = run_dir / "report.md"
    report_json.write_text(json.dumps(report.model_dump(), indent=2), encoding="utf-8")
    report_md.write_text(render_report_markdown(report), encoding="utf-8")

    print("\n" + "=" * 72)
    print(f"OVERALL WEIGHTED SCORE : {report.overall_score:.2f} / 100  (Strict: {report.overall_strict_score:.2f})")
    print(f"COMPILE RATE           : {report.compiled_tasks}/{report.num_tasks} ({report.compile_rate_pct:.1f}%)")
    print(f"FULL TASK PASS RATE    : {report.full_pass_tasks}/{report.num_tasks} ({report.full_pass_rate_pct:.1f}%)")
    print(f"Report saved to        : {report_md}")
    print("=" * 72)

    return 0


if __name__ == "__main__":
    sys.exit(main())
