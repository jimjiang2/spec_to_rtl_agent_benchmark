"""Prepare an isolated agent workspace containing ONLY spec.md and empty rtl/scratch dirs.

Strictly excludes official hidden testbenches (tb/), shared BFMs (common/), and Golden RTL (ref_rtl/).
"""

from __future__ import annotations

import argparse
import shutil
import sys
from pathlib import Path
import yaml

from harness.models import BenchmarkConfig, TaskConfig

REPO_ROOT = Path(__file__).resolve().parent.parent


def load_benchmark_config(repo_root: Path = REPO_ROOT) -> BenchmarkConfig:
    with open(repo_root / "benchmark.yaml", "r", encoding="utf-8") as f:
        return BenchmarkConfig(**yaml.safe_load(f))


def load_task_config(task_id: str, repo_root: Path = REPO_ROOT) -> TaskConfig:
    with open(repo_root / "tasks" / task_id / "task.yaml", "r", encoding="utf-8") as f:
        return TaskConfig(**yaml.safe_load(f))


AGENT_README_TEMPLATE = """# RTL-Coding Benchmark Workspace

You are tasked with implementing synthesizable RTL in SystemVerilog (`.sv`) and/or Verilog-2001 (`.v`)
strictly according to each task's `spec.md`.

## Workspace Layout

Each task folder contains:
- `spec.md` — Complete functional specification, top-level module/port table, register map, and edge-case rules.
- `rtl/` — **Deliverable directory.** Place all your RTL source files (`.sv`, `.v`, `.svh`, `.vh`) here.
- `scratch/` — Optional working directory where you may write your own temporary testbenches and run VCS to self-verify your RTL. Everything inside `scratch/` is ignored by the official evaluator.

## Rules & Deliverables

1. **Exact Top-Level Interface**: Your top-level module name, parameters, port names, directions, and bit widths MUST match `spec.md` exactly.
2. **Multi-file RTL**: You may split your design across multiple `.sv`/`.v` files inside `rtl/`.
   - By default, the evaluator compiles all `rtl/**/*.sv` and `rtl/**/*.v` files (sorted lexicographically) with `+incdir+<rtl_dir>`.
   - If you need a specific compilation order (e.g., packages compiled first), place a `rtl/filelist.f` listing relative paths inside `rtl/` (one file per line; `#` comments allowed).
3. **Self-Verification**: You are allowed to write your own temporary tests under `<task>/scratch/` and invoke `vcs` (`vcs -full64 -sverilog ...`) to verify your implementation before finishing.
4. **No Testbench Pollution in `rtl/`**: Do NOT put testbench modules or `$finish`-based test harnesses inside `rtl/`. Only put DUT RTL sources in `rtl/`.

## Assigned Tasks

{task_table}
"""


def prepare_workspace(
    out_dir: Path,
    task_ids: list[str] | None = None,
    force: bool = False,
    repo_root: Path = REPO_ROOT,
) -> Path:
    bench = load_benchmark_config(repo_root)
    selected = bench.tasks if not task_ids else task_ids
    for tid in selected:
        if tid not in bench.tasks:
            raise ValueError(f"Unknown task '{tid}'. Available: {bench.tasks}")

    out_dir = out_dir.resolve()
    if out_dir.exists():
        if not force:
            raise FileExistsError(
                f"Output workspace already exists: {out_dir}. Pass --force to overwrite."
            )
        shutil.rmtree(out_dir)

    out_dir.mkdir(parents=True, exist_ok=True)

    rows = ["| Task ID | Tier | Top Module | Spec Path | Deliverable Dir |", "| :--- | :--- | :--- | :--- | :--- |"]
    for tid in selected:
        tcfg = load_task_config(tid, repo_root)
        src_spec = repo_root / "tasks" / tid / "spec.md"
        if not src_spec.is_file():
            raise FileNotFoundError(f"Missing spec.md for task {tid}: {src_spec}")

        tdir = out_dir / tid
        (tdir / "rtl").mkdir(parents=True, exist_ok=True)
        (tdir / "scratch").mkdir(parents=True, exist_ok=True)
        shutil.copy2(src_spec, tdir / "spec.md")
        rows.append(f"| `{tid}` | {tcfg.tier} | `{tcfg.top_module}` | `{tid}/spec.md` | `{tid}/rtl/` |")

    (out_dir / "README_AGENT.md").write_text(
        AGENT_README_TEMPLATE.format(task_table="\n".join(rows)),
        encoding="utf-8",
    )
    return out_dir


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Prepare an isolated agent workspace for RTL-Coding Benchmark.")
    parser.add_argument("--out", required=True, type=Path, help="Target workspace directory (recommended outside benchmark repo).")
    parser.add_argument("--tasks", default="all", help="Comma-separated task IDs or 'all' (default: all).")
    parser.add_argument("--force", action="store_true", help="Overwrite target directory if it already exists.")
    args = parser.parse_args(argv)

    task_ids = None if args.tasks.strip().lower() == "all" else [t.strip() for t in args.tasks.split(",") if t.strip()]
    ws = prepare_workspace(args.out, task_ids=task_ids, force=args.force)
    print(f"[prepare_workspace] Created isolated workspace at: {ws}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
