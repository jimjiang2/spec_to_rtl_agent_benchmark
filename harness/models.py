"""Pydantic data models for benchmark configuration, execution results, and reports."""

from __future__ import annotations

from typing import Literal, Optional
from pydantic import BaseModel, Field


class TBConfig(BaseModel):
    name: str
    module: str
    weight: float
    expected_tests: int
    timeout_sec: int = 120
    description: str = ""


class TaskConfig(BaseModel):
    id: str
    title: str
    tier: Literal["Base", "L1", "L2", "L3", "L4", "L5"]
    difficulty_weight: float = 1.0
    top_module: str
    category: str = ""
    description: str = ""
    tbs: list[TBConfig]


class TierInfo(BaseModel):
    label: str
    weight: float


class BenchmarkConfig(BaseModel):
    name: str
    version: str
    simulator: str = "vcs"
    verify_framework: str = "cocotb"
    default_seed: int = 312
    default_timeout_sec: int = 120
    tiers: dict[str, TierInfo]
    tasks: list[str]


TBStatus = Literal["pass", "fail", "compile_error", "timeout", "runtime_error", "missing_rtl"]


class TestCaseDetail(BaseModel):
    name: str
    classname: str = ""
    passed: bool
    time_sec: float = 0.0
    sim_time_ns: float = 0.0
    failure_message: str = ""


class TBResult(BaseModel):
    tb_name: str
    module: str
    weight: float
    compiled: bool
    status: TBStatus
    expected_tests: int
    executed_tests: int = 0
    passed_tests: int = 0
    failed_tests: int = 0
    granular_score: float = 0.0
    strict_score: float = 0.0
    duration_sec: float = 0.0
    log_path: str = ""
    results_xml_path: str = ""
    error_summary: str = ""
    testcases: list[TestCaseDetail] = Field(default_factory=list)


class TaskResult(BaseModel):
    task_id: str
    title: str
    tier: str
    difficulty_weight: float
    top_module: str
    rtl_files: list[str] = Field(default_factory=list)
    compiled: bool = False
    compile_duration_sec: float = 0.0
    compile_log_path: str = ""
    compile_error_summary: str = ""
    score: float = 0.0          # 0.0 .. 100.0 (granular weighted)
    strict_score: float = 0.0   # 0.0 .. 100.0 (strict per-TB weighted)
    full_pass: bool = False
    tb_results: list[TBResult] = Field(default_factory=list)


class RunMeta(BaseModel):
    run_id: str
    timestamp: str
    agent: str = "unknown"
    model: str = "unknown"
    mode: str = "agent_self_sim"  # agent_self_sim | blind | ref_golden
    seed: int = 312
    submission_dir: str = ""
    notes: str = ""


class TierSummary(BaseModel):
    tier: str
    num_tasks: int
    compiled_tasks: int
    full_pass_tasks: int
    avg_score: float
    avg_strict_score: float


class RunReport(BaseModel):
    benchmark_name: str
    benchmark_version: str
    meta: RunMeta
    num_tasks: int
    compiled_tasks: int
    full_pass_tasks: int
    compile_rate_pct: float
    full_pass_rate_pct: float
    overall_score: float          # 0.0 .. 100.0 difficulty-weighted granular
    overall_strict_score: float   # 0.0 .. 100.0 difficulty-weighted strict
    tier_summaries: dict[str, TierSummary] = Field(default_factory=dict)
    failure_taxonomy: dict[str, int] = Field(default_factory=dict)
    task_results: list[TaskResult] = Field(default_factory=list)
