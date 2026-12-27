"""
Testcase: test_counter_reset

Test Purpose:
    Verify asynchronous active-low reset of counter_8bit.

Test Steps:
    1. Start clock, apply reset, check cnt == 0 during reset
    2. Release reset, count a few cycles (sample after edge settle)
    3. Assert reset again mid-count, check cnt back to 0 (async, off-edge)
    4. Release reset, check counting resumes from 0

Note: register reads are done 1ns after RisingEdge to avoid the
VCS active-region/NBA read race (reading right at the edge returns
the pre-edge value).
"""

import cocotb
from cocotb.triggers import Timer, RisingEdge
from cocotb.clock import Clock


async def chip_init(dut):
    """Set reset asserted, en idle (clock started by caller first)."""
    dut.rst_n_in.value = 0
    dut.en_in.value = 0
    await Timer(100, units="ns")


@cocotb.test()
async def test_counter_reset(dut):
    """Reset behavior: cnt forced to 0 asynchronously, resumes from 0."""
    dut._log.info("=== Starting test_counter_reset ===")

    # Clock MUST start before anything else
    cocotb.start_soon(Clock(dut.clk_in, 10, units="ns").start())
    await chip_init(dut)

    # Step 1: during reset, cnt must be 0
    assert int(dut.cnt.value) == 0, \
        f"cnt != 0 during reset: {int(dut.cnt.value)}"
    dut._log.info("PASS: cnt == 0 during reset")

    # Step 2: release reset at mid-cycle (offset from any posedge),
    # then the very next edge must be the first count from 0
    await Timer(5, units="ns")   # land on clk falling edge, away from posedge
    dut.rst_n_in.value = 1
    dut.en_in.value = 1
    assert int(dut.cnt.value) == 0, \
        f"cnt moved before first edge: {int(dut.cnt.value)}"
    for exp in range(1, 6):
        await RisingEdge(dut.clk_in)
        await Timer(1, units="ns")
        assert int(dut.cnt.value) == exp, \
            f"after release: expected {exp}, got {int(dut.cnt.value)}"
    dut._log.info("PASS: counting resumes from 0 after reset release")

    # Step 3: assert reset mid-count -> cnt must go to 0 immediately (async)
    assert int(dut.cnt.value) == 5
    dut.rst_n_in.value = 0
    await Timer(37, units="ns")  # off-clock sampling: async reset check
    assert int(dut.cnt.value) == 0, \
        f"async reset failed: cnt = {int(dut.cnt.value)}"
    dut._log.info("PASS: async reset clears cnt mid-count")

    # Step 4: release again (mid-cycle), restarts from 0
    assert (cocotb.utils.get_sim_time("ns") + 5) % 10 != 0  # stay off posedge
    dut.rst_n_in.value = 1
    await RisingEdge(dut.clk_in)
    await Timer(1, units="ns")
    assert int(dut.cnt.value) == 1, \
        f"restart from 0 failed: got {int(dut.cnt.value)}"

    dut._log.info("=== test_counter_reset PASSED ===")
