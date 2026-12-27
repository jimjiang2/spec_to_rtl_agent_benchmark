"""Score parsing, anti-cheating testcase count validation, aggregation, and report rendering."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path

from harness.models import (
    BenchmarkConfig,
    RunMeta,
    RunReport,
    TBConfig,
    TBResult,
    TaskResult,
    TestCaseDetail,
    TierSummary,
)


def parse_cocotb_results_xml(
    xml_path: Path,
    tb_cfg: TBConfig,
    compiled: bool,
    duration_sec: float,
    log_path: str,
    timed_out: bool = False,
    runtime_error: str = "",
) -> TBResult:
    """Parse cocotb JUnit results.xml and compute granular & strict TB scores."""
    if not compiled:
        return TBResult(
            tb_name=tb_cfg.name,
            module=tb_cfg.module,
            weight=tb_cfg.weight,
            compiled=False,
            status="compile_error",
            expected_tests=tb_cfg.expected_tests,
            duration_sec=round(duration_sec, 3),
            log_path=log_path,
            results_xml_path=str(xml_path),
            error_summary="VCS compilation failed",
        )

    if timed_out:
        return TBResult(
            tb_name=tb_cfg.name,
            module=tb_cfg.module,
            weight=tb_cfg.weight,
            compiled=True,
            status="timeout",
            expected_tests=tb_cfg.expected_tests,
            duration_sec=round(duration_sec, 3),
            log_path=log_path,
            results_xml_path=str(xml_path),
            error_summary=f"Simulation exceeded timeout ({tb_cfg.timeout_sec}s)",
        )

    if not xml_path.is_file():
        return TBResult(
            tb_name=tb_cfg.name,
            module=tb_cfg.module,
            weight=tb_cfg.weight,
            compiled=True,
            status="runtime_error",
            expected_tests=tb_cfg.expected_tests,
            duration_sec=round(duration_sec, 3),
            log_path=log_path,
            results_xml_path=str(xml_path),
            error_summary=runtime_error or "results.xml not produced by cocotb simulation",
        )

    try:
        tree = ET.parse(xml_path)
        root = tree.getroot()
    except ET.ParseError as exc:
        return TBResult(
            tb_name=tb_cfg.name,
            module=tb_cfg.module,
            weight=tb_cfg.weight,
            compiled=True,
            status="runtime_error",
            expected_tests=tb_cfg.expected_tests,
            duration_sec=round(duration_sec, 3),
            log_path=log_path,
            results_xml_path=str(xml_path),
            error_summary=f"Malformed results.xml: {exc}",
        )

    testcases: list[TestCaseDetail] = []
    for tc in root.findall(".//testcase"):
        name = tc.attrib.get("name", "unknown")
        classname = tc.attrib.get("classname", "")
        time_sec = float(tc.attrib.get("time", "0") or 0)
        sim_time_ns = float(tc.attrib.get("sim_time_ns", "0") or 0)
        failure_el = tc.find("failure")
        error_el = tc.find("error")
        skipped_el = tc.find("skipped")

        if failure_el is not None:
            msg = (failure_el.attrib.get("message") or failure_el.text or "assertion failed").strip()
            testcases.append(TestCaseDetail(
                name=name, classname=classname, passed=False,
                time_sec=time_sec, sim_time_ns=sim_time_ns, failure_message=msg[:400],
            ))
        elif error_el is not None:
            msg = (error_el.attrib.get("message") or error_el.text or "runtime error").strip()
            testcases.append(TestCaseDetail(
                name=name, classname=classname, passed=False,
                time_sec=time_sec, sim_time_ns=sim_time_ns, failure_message=msg[:400],
            ))
        elif skipped_el is not None:
            testcases.append(TestCaseDetail(
                name=name, classname=classname, passed=False,
                time_sec=time_sec, sim_time_ns=sim_time_ns, failure_message="test skipped",
            ))
        else:
            testcases.append(TestCaseDetail(
                name=name, classname=classname, passed=True,
                time_sec=time_sec, sim_time_ns=sim_time_ns,
            ))

    executed = len(testcases)
    passed = sum(1 for t in testcases if t.passed)
    expected = max(tb_cfg.expected_tests, 1)

    # Anti-cheating / crash guard: denominator is max(expected_tests, executed)
    # so early $finish or skipped tests never inflate pass rate.
    denom = max(expected, executed)
    failed = denom - passed
    granular = min(passed / denom, 1.0)
    all_passed = (passed == expected and executed == expected)
    strict = 1.0 if all_passed else 0.0

    err_msgs = [f"{t.name}: {t.failure_message}" for t in testcases if not t.passed]
    if executed < expected:
        err_msgs.append(f"Only {executed}/{expected} expected tests executed (possible early termination)")
    if runtime_error and not all_passed:
        err_msgs.append(runtime_error)

    return TBResult(
        tb_name=tb_cfg.name,
        module=tb_cfg.module,
        weight=tb_cfg.weight,
        compiled=True,
        status="pass" if all_passed else "fail",
        expected_tests=expected,
        executed_tests=executed,
        passed_tests=passed,
        failed_tests=failed,
        granular_score=round(granular, 6),
        strict_score=strict,
        duration_sec=round(duration_sec, 3),
        log_path=log_path,
        results_xml_path=str(xml_path),
        error_summary=" | ".join(err_msgs)[:500],
        testcases=testcases,
    )


def finalize_task_result(task_result: TaskResult) -> TaskResult:
    """Compute task-level score (0-100), strict score (0-100), and full_pass flag."""
    if not task_result.compiled or not task_result.tb_results:
        task_result.score = 0.0
        task_result.strict_score = 0.0
        task_result.full_pass = False
        return task_result

    weight_sum = sum(tb.weight for tb in task_result.tb_results)
    if weight_sum <= 0:
        weight_sum = 1.0

    granular = sum(tb.weight * tb.granular_score for tb in task_result.tb_results) / weight_sum
    strict = sum(tb.weight * tb.strict_score for tb in task_result.tb_results) / weight_sum

    task_result.score = round(100.0 * granular, 2)
    task_result.strict_score = round(100.0 * strict, 2)
    task_result.full_pass = all(tb.status == "pass" for tb in task_result.tb_results)
    return task_result


def aggregate_run_report(
    bench: BenchmarkConfig,
    meta: RunMeta,
    task_results: list[TaskResult],
) -> RunReport:
    """Aggregate per-task results into a complete RunReport."""
    num_tasks = len(task_results)
    compiled_tasks = sum(1 for t in task_results if t.compiled)
    full_pass_tasks = sum(1 for t in task_results if t.full_pass)

    total_dw = sum(t.difficulty_weight for t in task_results) or 1.0
    overall_score = sum(t.difficulty_weight * t.score for t in task_results) / total_dw
    overall_strict = sum(t.difficulty_weight * t.strict_score for t in task_results) / total_dw

    # Tier breakdown
    tier_buckets: dict[str, list[TaskResult]] = {}
    for tr in task_results:
        tier_buckets.setdefault(tr.tier, []).append(tr)

    tier_summaries: dict[str, TierSummary] = {}
    for tier, items in sorted(tier_buckets.items()):
        n = len(items)
        tier_summaries[tier] = TierSummary(
            tier=tier,
            num_tasks=n,
            compiled_tasks=sum(1 for t in items if t.compiled),
            full_pass_tasks=sum(1 for t in items if t.full_pass),
            avg_score=round(sum(t.score for t in items) / n, 2),
            avg_strict_score=round(sum(t.strict_score for t in items) / n, 2),
        )

    # Failure taxonomy (counted at TB granularity)
    tax = Counter()
    for tr in task_results:
        for tb in tr.tb_results:
            if tb.status != "pass":
                tax[tb.status] += 1

    return RunReport(
        benchmark_name=bench.name,
        benchmark_version=bench.version,
        meta=meta,
        num_tasks=num_tasks,
        compiled_tasks=compiled_tasks,
        full_pass_tasks=full_pass_tasks,
        compile_rate_pct=round(100.0 * compiled_tasks / num_tasks, 2) if num_tasks else 0.0,
        full_pass_rate_pct=round(100.0 * full_pass_tasks / num_tasks, 2) if num_tasks else 0.0,
        overall_score=round(overall_score, 2),
        overall_strict_score=round(overall_strict, 2),
        tier_summaries=tier_summaries,
        failure_taxonomy=dict(sorted(tax.items())),
        task_results=task_results,
    )


def render_report_markdown(report: RunReport) -> str:
    """Render a human-readable Markdown summary report."""
    lines = [
        f"# RTL-Coding Benchmark Evaluation Report — `{report.meta.run_id}`",
        "",
        "## Run Metadata",
        f"- **Benchmark**: `{report.benchmark_name}` v{report.benchmark_version}",
        f"- **Timestamp**: `{report.meta.timestamp}`",
        f"- **Agent / Model**: `{report.meta.agent}` / `{report.meta.model}`",
        f"- **Mode**: `{report.meta.mode}` | **Seed**: `{report.meta.seed}`",
    ]
    if report.meta.notes:
        lines.append(f"- **Notes**: {report.meta.notes}")

    lines += [
        "",
        "## Overall Summary",
        "",
        "| Metric | Value |",
        "| :--- | :--- |",
        f"| **Overall Weighted Score (Granular)** | **{report.overall_score:.2f} / 100** |",
        f"| **Overall Strict TB Score** | **{report.overall_strict_score:.2f} / 100** |",
        f"| **Compile Rate** | {report.compiled_tasks}/{report.num_tasks} ({report.compile_rate_pct:.1f}%) |",
        f"| **Full Task Pass Rate** | {report.full_pass_tasks}/{report.num_tasks} ({report.full_pass_rate_pct:.1f}%) |",
        "",
        "## Per-Tier Breakdown",
        "",
        "| Tier | Tasks | Compiled | Full Pass | Avg Score | Avg Strict Score |",
        "| :--- | :---: | :---: | :---: | :---: | :---: |",
    ]
    for tier, ts in report.tier_summaries.items():
        lines.append(
            f"| {tier} | {ts.num_tasks} | {ts.compiled_tasks}/{ts.num_tasks} | "
            f"{ts.full_pass_tasks}/{ts.num_tasks} | {ts.avg_score:.2f} | {ts.avg_strict_score:.2f} |"
        )

    lines += [
        "",
        "## Per-Task Breakdown",
        "",
        "| Task | Tier | Weight | Compile | Score | Strict | Full Pass | TB Breakdown (passed/expected) |",
        "| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |",
    ]
    for tr in report.task_results:
        comp_str = "PASS" if tr.compiled else "FAIL"
        fp_str = "PASS" if tr.full_pass else "FAIL"
        tb_bits = [
            f"`{tb.tb_name}`:{tb.passed_tests}/{tb.expected_tests}({tb.status})"
            for tb in tr.tb_results
        ]
        lines.append(
            f"| `{tr.task_id}` | {tr.tier} | {tr.difficulty_weight:.1f} | {comp_str} | "
            f"**{tr.score:.2f}** | {tr.strict_score:.2f} | {fp_str} | {', '.join(tb_bits)} |"
        )

    if report.failure_taxonomy:
        lines += [
            "",
            "## Failure Taxonomy (TB Count)",
            "",
            "| Failure Type | Count |",
            "| :--- | :---: |",
        ]
        for k, v in report.failure_taxonomy.items():
            lines.append(f"| `{k}` | {v} |")

    # Detailed failure notes if any
    failed_items = [
        (tr.task_id, tb)
        for tr in report.task_results
        for tb in tr.tb_results
        if tb.status != "pass"
    ]
    if failed_items:
        lines += ["", "## Failure Details", ""]
        for tid, tb in failed_items:
            detail = tb.error_summary or "(see log)"
            lines.append(f"- **`{tid}` / `{tb.tb_name}`** (`{tb.status}`): {detail}")

    lines.append("")
    return "\n".join(lines)
