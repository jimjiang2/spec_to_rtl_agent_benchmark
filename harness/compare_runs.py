"""Compare multiple benchmark runs to track LLM / Agent capability across iterations."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

from harness.models import RunReport


def load_run_report(run_path: Path) -> RunReport:
    report_file = run_path / "report.json" if run_path.is_dir() else run_path
    with open(report_file, "r", encoding="utf-8") as f:
        return RunReport(**json.load(f))


def render_comparison_markdown(reports: list[RunReport], baseline_id: str | None = None) -> str:
    if not reports:
        return "No runs found to compare.\n"

    # Sort descending by overall_score
    ordered = sorted(reports, key=lambda r: (r.overall_score, r.full_pass_rate_pct), reverse=True)
    baseline = None
    if baseline_id:
        for r in reports:
            if r.meta.run_id == baseline_id:
                baseline = r
                break

    lines = [
        "# RTL-Coding Benchmark — Model & Agent Leaderboard",
        "",
        "## Overall Ranking",
        "",
    ]

    if baseline is not None:
        lines.append(f"_Delta computed relative to baseline `{baseline.meta.run_id}` ({baseline.overall_score:.2f})._")
        lines.append("")
        lines.append("| Rank | Run ID | Agent | Model | Mode | Overall Score | Delta | Strict Score | Compile % | Full Pass % |")
        lines.append("| :---: | :--- | :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: |")
    else:
        lines.append("| Rank | Run ID | Agent | Model | Mode | Overall Score | Strict Score | Compile % | Full Pass % |")
        lines.append("| :---: | :--- | :--- | :--- | :--- | :---: | :---: | :---: | :---: |")

    for idx, r in enumerate(ordered, start=1):
        if baseline is not None:
            delta = r.overall_score - baseline.overall_score
            delta_str = f"{delta:+.2f}"
            lines.append(
                f"| {idx} | `{r.meta.run_id}` | `{r.meta.agent}` | `{r.meta.model}` | `{r.meta.mode}` | "
                f"**{r.overall_score:.2f}** | {delta_str} | {r.overall_strict_score:.2f} | "
                f"{r.compile_rate_pct:.1f}% | {r.full_pass_rate_pct:.1f}% |"
            )
        else:
            lines.append(
                f"| {idx} | `{r.meta.run_id}` | `{r.meta.agent}` | `{r.meta.model}` | `{r.meta.mode}` | "
                f"**{r.overall_score:.2f}** | {r.overall_strict_score:.2f} | "
                f"{r.compile_rate_pct:.1f}% | {r.full_pass_rate_pct:.1f}% |"
            )

    # Collect union of all task IDs preserving order
    all_tasks: list[str] = []
    for r in ordered:
        for tr in r.task_results:
            if tr.task_id not in all_tasks:
                all_tasks.append(tr.task_id)

    lines += [
        "",
        "## Per-Task Score Matrix (0–100)",
        "",
        "| Task | " + " | ".join(f"`{r.meta.run_id}`" for r in ordered) + " |",
        "| :--- | " + " | ".join(":---:" for _ in ordered) + " |",
    ]
    for tid in all_tasks:
        row_cells = [f"`{tid}`"]
        for r in ordered:
            match = next((t for t in r.task_results if t.task_id == tid), None)
            if match is None:
                row_cells.append("-")
            elif not match.compiled:
                row_cells.append("0.0 (CE)")
            elif match.full_pass:
                row_cells.append(f"**{match.score:.1f}**")
            else:
                row_cells.append(f"{match.score:.1f}")
        lines.append("| " + " | ".join(row_cells) + " |")

    lines.append("")
    return "\n".join(lines)


def write_comparison_csv(reports: list[RunReport], csv_path: Path) -> None:
    all_tasks: list[str] = []
    for r in reports:
        for tr in r.task_results:
            if tr.task_id not in all_tasks:
                all_tasks.append(tr.task_id)

    fieldnames = [
        "run_id", "timestamp", "agent", "model", "mode",
        "overall_score", "overall_strict_score", "compile_rate_pct", "full_pass_rate_pct",
    ] + [f"task_{tid}" for tid in all_tasks]

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in reports:
            row = {
                "run_id": r.meta.run_id,
                "timestamp": r.meta.timestamp,
                "agent": r.meta.agent,
                "model": r.meta.model,
                "mode": r.meta.mode,
                "overall_score": r.overall_score,
                "overall_strict_score": r.overall_strict_score,
                "compile_rate_pct": r.compile_rate_pct,
                "full_pass_rate_pct": r.full_pass_rate_pct,
            }
            for tid in all_tasks:
                match = next((t for t in r.task_results if t.task_id == tid), None)
                row[f"task_{tid}"] = match.score if match is not None else ""
            writer.writerow(row)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Compare multiple RTL-Coding Benchmark runs.")
    parser.add_argument("--runs", nargs="*", type=Path, help="Specific run directories or report.json files.")
    parser.add_argument("--runs-dir", type=Path, help="Directory containing run subdirectories (e.g., runs/).")
    parser.add_argument("--baseline", default=None, help="Optional run_id to compute score deltas against.")
    parser.add_argument("--out-md", type=Path, default=None, help="Optional path to write Markdown leaderboard.")
    parser.add_argument("--out-csv", type=Path, default=None, help="Optional path to write CSV table.")
    args = parser.parse_args(argv)

    run_paths: list[Path] = []
    if args.runs:
        run_paths.extend(args.runs)
    if args.runs_dir and args.runs_dir.is_dir():
        for p in sorted(args.runs_dir.iterdir()):
            if p.is_dir() and (p / "report.json").is_file():
                run_paths.append(p)

    # Deduplicate preserving order
    seen: set[Path] = set()
    unique_paths: list[Path] = []
    for p in run_paths:
        rp = p.resolve()
        if rp not in seen:
            seen.add(rp)
            unique_paths.append(rp)

    reports = [load_run_report(p) for p in unique_paths]
    md = render_comparison_markdown(reports, baseline_id=args.baseline)
    print(md)

    if args.out_md:
        args.out_md.parent.mkdir(parents=True, exist_ok=True)
        args.out_md.write_text(md, encoding="utf-8")
    if args.out_csv:
        args.out_csv.parent.mkdir(parents=True, exist_ok=True)
        write_comparison_csv(reports, args.out_csv)

    return 0


if __name__ == "__main__":
    sys.exit(main())
