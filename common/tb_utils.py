"""Common timing, reset, seed, and watchdog helpers for cocotb + VCS tests."""

import os
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer


def get_seed(default: int = 312) -> int:
    """Read random seed from RANDOM_SEED environment variable."""
    raw = os.environ.get("RANDOM_SEED", "").strip()
    if raw:
        try:
            return int(raw)
        except ValueError:
            pass
    return default


def start_clock(clk_signal, period_ns: int = 10):
    """Start a clock coroutine on clk_signal."""
    return cocotb.start_soon(Clock(clk_signal, period_ns, units="ns").start())


async def reset_active_low(clk, rst_n, cycles: int = 5, post_cycles: int = 2):
    """Assert active-low reset, release cleanly 1ns after a posedge."""
    rst_n.value = 0
    await ClockCycles(clk, cycles)
    await Timer(1, units="ns")
    rst_n.value = 1
    await ClockCycles(clk, post_cycles)
    await Timer(1, units="ns")


async def step_cycle(clk, count: int = 1):
    """Advance `count` rising edges and settle 1ns after the last posedge."""
    for _ in range(count):
        await RisingEdge(clk)
    await Timer(1, units="ns")


async def sample_before_edge(clk):
    """Move to falling edge (mid-cycle) to safely sample stable signals before posedge."""
    await FallingEdge(clk)


async def wait_until(clk, predicate, timeout_cycles: int = 2000, msg: str = "Condition timed out"):
    """Poll `predicate()` at mid-cycle each clock until True or timeout."""
    for cycle in range(timeout_cycles):
        await FallingEdge(clk)
        if predicate():
            await RisingEdge(clk)
            await Timer(1, units="ns")
            return cycle + 1
        await RisingEdge(clk)
        await Timer(1, units="ns")
    raise AssertionError(f"{msg} (after {timeout_cycles} cycles)")


def safe_int(sig, default: int = 0) -> int:
    """Convert cocotb signal value to int, raising AssertionError on X/Z if not allowed."""
    val = sig.value
    if not val.is_resolvable:
        raise AssertionError(f"Signal {sig._path} has unresolved value: {val.binstr}")
    return int(val)
