"""cocotb + VCS compilation and simulation runner aligned with ref_rtl_verify_env_example."""

from __future__ import annotations

import os
import re
import signal
import subprocess
import time
from pathlib import Path

from harness.models import TBConfig, TBResult, TaskConfig, TaskResult
from harness.score import finalize_task_result, parse_cocotb_results_xml

REPO_ROOT = Path(__file__).resolve().parent.parent

# Exact VCS flags from ref_rtl_verify_env_example/coco_sim/Makefile
DEFAULT_VCS_COM_ARGS = (
    "-full64 -LDFLAGS -Wl,--no-as-needed -sverilog "
    "-debug_access+all -kdb -lca -timescale=1ns/1ps"
)


def get_cocotb_makefiles_dir() -> Path:
    res = subprocess.run(
        ["cocotb-config", "--makefiles"],
        capture_output=True,
        text=True,
        check=True,
    )
    return Path(res.stdout.strip())


def discover_rtl_sources(rtl_dir: Path) -> tuple[list[Path], list[Path]]:
    """Discover RTL source files (.sv/.v) and include dirs from an RTL directory.

    Supports an optional `filelist.f` inside `rtl_dir` for explicit compilation order.
    Validates that every referenced path stays within `rtl_dir`.
    """
    rtl_dir = rtl_dir.resolve()
    if not rtl_dir.is_dir():
        return [], []

    inc_dirs: list[Path] = [rtl_dir]
    filelist = rtl_dir / "filelist.f"
    sources: list[Path] = []

    if filelist.is_file():
        for raw_line in filelist.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line or line.startswith("#") or line.startswith("//"):
                continue
            if line.startswith("+incdir+"):
                rel_inc = line[len("+incdir+"):].strip()
                cand_inc = (rtl_dir / rel_inc).resolve()
                if cand_inc.is_dir() and rtl_dir in (cand_inc, *cand_inc.parents):
                    if cand_inc not in inc_dirs:
                        inc_dirs.append(cand_inc)
                continue
            cand = (rtl_dir / line).resolve()
            if rtl_dir not in cand.parents:
                raise ValueError(f"filelist.f path escapes rtl_dir: {line}")
            if not cand.is_file():
                raise FileNotFoundError(f"filelist.f entry not found: {cand}")
            sources.append(cand)
    else:
        # Collect all .sv and .v files (sorted; *_pkg.sv first if present)
        found = [
            p.resolve()
            for p in rtl_dir.rglob("*")
            if p.is_file() and p.suffix.lower() in {".sv", ".v"}
        ]
        found.sort(key=lambda p: (0 if "pkg" in p.stem.lower() else 1, str(p)))
        sources = found
        # Add any subdirectories containing .svh/.vh headers to inc_dirs
        for p in rtl_dir.rglob("*"):
            if p.is_file() and p.suffix.lower() in {".svh", ".vh"}:
                parent = p.parent.resolve()
                if parent not in inc_dirs:
                    inc_dirs.append(parent)

    return sources, inc_dirs


def _extract_error_snippet(log_text: str, max_len: int = 500) -> str:
    """Extract the most informative VCS/cocotb error lines from a log."""
    error_lines: list[str] = []
    for line in log_text.splitlines():
        if re.search(r"\b(Error-|ERROR|Syntax error|Undefined|Port|AssertionError|Traceback)\b", line):
            error_lines.append(line.strip())
            if len(error_lines) >= 6:
                break
    if error_lines:
        return " | ".join(error_lines)[:max_len]
    tail = [l.strip() for l in log_text.splitlines() if l.strip()][-4:]
    return " | ".join(tail)[:max_len]


def _run_subprocess_with_timeout(
    cmd: list[str],
    cwd: Path,
    env: dict[str, str],
    log_path: Path,
    timeout_sec: int,
) -> tuple[int, bool, float, str]:
    """Run command in its own process group, writing combined output to log_path."""
    log_path.parent.mkdir(parents=True, exist_ok=True)
    t0 = time.monotonic()
    timed_out = False
    proc = subprocess.Popen(
        cmd,
        cwd=str(cwd),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        output, _ = proc.communicate(timeout=timeout_sec)
        rc = proc.returncode
    except subprocess.TimeoutExpired:
        timed_out = True
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            output, _ = proc.communicate(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
            output, _ = proc.communicate()
        rc = -1
    duration = time.monotonic() - t0
    log_path.write_text(output or "", encoding="utf-8", errors="replace")
    return rc, timed_out, duration, output or ""


def evaluate_task(
    task_cfg: TaskConfig,
    rtl_dir: Path,
    work_dir: Path,
    log_dir: Path,
    seed: int = 312,
    wave: bool = False,
    compile_timeout_sec: int = 180,
    repo_root: Path = REPO_ROOT,
) -> TaskResult:
    """Compile RTL once with VCS + harness.sv, then run all cocotb testbenches for this task."""
    task_tb_dir = (repo_root / "tasks" / task_cfg.id / "tb").resolve()
    harness_sv = task_tb_dir / "harness.sv"
    if not harness_sv.is_file():
        raise FileNotFoundError(f"Missing task harness.sv: {harness_sv}")

    work_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)

    # Discover RTL sources
    try:
        rtl_sources, inc_dirs = discover_rtl_sources(rtl_dir)
    except Exception as exc:
        tr = TaskResult(
            task_id=task_cfg.id,
            title=task_cfg.title,
            tier=task_cfg.tier,
            difficulty_weight=task_cfg.difficulty_weight,
            top_module=task_cfg.top_module,
            compiled=False,
            compile_error_summary=str(exc),
        )
        for tb in task_cfg.tbs:
            tr.tb_results.append(
                TBResult(
                    tb_name=tb.name,
                    module=tb.module,
                    weight=tb.weight,
                    compiled=False,
                    status="missing_rtl",
                    expected_tests=tb.expected_tests,
                    error_summary=str(exc),
                )
            )
        return finalize_task_result(tr)

    if not rtl_sources:
        msg = f"No .sv or .v RTL source files found in {rtl_dir}"
        tr = TaskResult(
            task_id=task_cfg.id,
            title=task_cfg.title,
            tier=task_cfg.tier,
            difficulty_weight=task_cfg.difficulty_weight,
            top_module=task_cfg.top_module,
            compiled=False,
            compile_error_summary=msg,
        )
        for tb in task_cfg.tbs:
            tr.tb_results.append(
                TBResult(
                    tb_name=tb.name,
                    module=tb.module,
                    weight=tb.weight,
                    compiled=False,
                    status="missing_rtl",
                    expected_tests=tb.expected_tests,
                    error_summary=msg,
                )
            )
        return finalize_task_result(tr)

    makefiles_dir = get_cocotb_makefiles_dir()
    makefile_sim = makefiles_dir / "Makefile.sim"
    sim_build = (work_dir / "sim_build").resolve()
    simv_path = sim_build / "simv"

    all_verilog = [str(p) for p in rtl_sources] + [str(harness_sv)]
    vcs_com_args = DEFAULT_VCS_COM_ARGS
    sim_args = ""
    if wave:
        vcs_com_args += " +define+WAVE_DUMP"
        sim_args += " +WAVE_DUMP"

    base_env = os.environ.copy()
    existing_pp = base_env.get("PYTHONPATH", "")
    pp_parts = [str(task_tb_dir), str(repo_root)]
    if existing_pp:
        pp_parts.append(existing_pp)
    base_env["PYTHONPATH"] = ":".join(pp_parts)
    base_env["RANDOM_SEED"] = str(seed)

    # Phase 1: VCS Compilation (build sim_build/simv once)
    compile_log = log_dir / "compile.log"
    compile_cmd = [
        "make",
        "-f",
        str(makefile_sim),
        "SIM=vcs",
        "TOPLEVEL_LANG=verilog",
        "TOPLEVEL=harness",
        f"SIM_BUILD={sim_build}",
        f"VERILOG_SOURCES={' '.join(all_verilog)}",
        f"VERILOG_INCLUDE_DIRS={' '.join(str(d) for d in inc_dirs)}",
        f"COMPILE_ARGS={vcs_com_args}",
        f"PLUSARGS=+ntb_random_seed={seed}",
        str(simv_path),
    ]

    rc_c, to_c, dur_c, out_c = _run_subprocess_with_timeout(
        compile_cmd, cwd=work_dir, env=base_env, log_path=compile_log, timeout_sec=compile_timeout_sec
    )
    compiled = (rc_c == 0) and (not to_c) and simv_path.is_file()
    compile_err = "" if compiled else (
        f"Compilation timed out after {compile_timeout_sec}s" if to_c else _extract_error_snippet(out_c)
    )

    tr = TaskResult(
        task_id=task_cfg.id,
        title=task_cfg.title,
        tier=task_cfg.tier,
        difficulty_weight=task_cfg.difficulty_weight,
        top_module=task_cfg.top_module,
        rtl_files=[str(p.relative_to(rtl_dir.resolve())) for p in rtl_sources],
        compiled=compiled,
        compile_duration_sec=round(dur_c, 3),
        compile_log_path=str(compile_log),
        compile_error_summary=compile_err,
    )

    if not compiled:
        for tb in task_cfg.tbs:
            tr.tb_results.append(
                parse_cocotb_results_xml(
                    xml_path=log_dir / f"results_{tb.name}.xml",
                    tb_cfg=tb,
                    compiled=False,
                    duration_sec=0.0,
                    log_path=str(compile_log),
                )
            )
        return finalize_task_result(tr)

    # Phase 2: Execute each cocotb testbench reusing sim_build/simv
    for tb in task_cfg.tbs:
        tb_log = log_dir / f"sim_{tb.name}.log"
        tb_xml = (log_dir / f"results_{tb.name}.xml").resolve()
        if tb_xml.exists():
            tb_xml.unlink()

        tb_env = base_env.copy()
        tb_env["COCOTB_RESULTS_FILE"] = str(tb_xml)

        sim_cmd = [
            "make",
            "-f",
            str(makefile_sim),
            "SIM=vcs",
            "TOPLEVEL_LANG=verilog",
            "TOPLEVEL=harness",
            f"MODULE={tb.module}",
            f"SIM_BUILD={sim_build}",
            f"VERILOG_SOURCES={' '.join(all_verilog)}",
            f"VERILOG_INCLUDE_DIRS={' '.join(str(d) for d in inc_dirs)}",
            f"COMPILE_ARGS={vcs_com_args}",
            f"SIM_ARGS={sim_args}",
            f"PLUSARGS=+ntb_random_seed={seed}",
            f"COCOTB_RESULTS_FILE={tb_xml}",
            str(tb_xml),
        ]

        rc_s, to_s, dur_s, out_s = _run_subprocess_with_timeout(
            sim_cmd, cwd=work_dir, env=tb_env, log_path=tb_log, timeout_sec=tb.timeout_sec
        )
        runtime_err = "" if (rc_s == 0 and not to_s) else _extract_error_snippet(out_s)
        tb_res = parse_cocotb_results_xml(
            xml_path=tb_xml,
            tb_cfg=tb,
            compiled=True,
            duration_sec=dur_s,
            log_path=str(tb_log),
            timed_out=to_s,
            runtime_error=runtime_err,
        )
        tr.tb_results.append(tb_res)

    return finalize_task_result(tr)
