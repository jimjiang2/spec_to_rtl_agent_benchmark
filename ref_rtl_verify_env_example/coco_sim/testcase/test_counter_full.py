"""
Testcase: test_counter_full

Test Purpose:
    Verify full 0 -> 255 wrap-around loop: per-cycle increment, enable
    hold, wrap-back-to-start, and carry pulse timing.

Test Steps:
    1. Init (reset, release, en=1), snapshot start cnt
    2. Count 100 cycles: check +1 per clock and carry only at cnt==255
    3. De-assert en for 10 cycles: check cnt holds, carry == 0
    4. Re-enable, count remaining 156 cycles
    5. After exactly 256 counting transitions, cnt must equal start value
"""

import cocotb
from cocotb.triggers import Timer, RisingEdge
from cocotb.clock import Clock


async def chip_init(dut):
    """Start-up: reset then release mid-cycle (avoid posedge delta races)."""
    dut.rst_n_in.value = 0
    dut.en_in.value = 0
    await Timer(105, units="ns")  # 105: clk just fell, off any posedge
    dut.rst_n_in.value = 1
    await Timer(3, units="ns")    # 108: stimulus changes never land on edges


async def check_one_cycle(dut, tag, en_exp):
    """Advance one clock; verify carry (pre-edge) and cnt (post-edge)."""
    pre_cnt = int(dut.cnt.value)
    pre_carry = int(dut.carry.value)  # carry is combinational: check it
    exp_carry = 1 if (en_exp and pre_cnt == 255) else 0  # while stable pre-edge
    exp_cnt = (pre_cnt + 1) & 0xFF if en_exp else pre_cnt

    assert pre_carry == exp_carry, \
        f"{tag}: carry expected {exp_carry}, got {pre_carry} (pre={pre_cnt})"

    await RisingEdge(dut.clk_in)
    await Timer(1, units="ns")  # settle: read post-NBA value

    got_cnt = int(dut.cnt.value)
    assert got_cnt == exp_cnt, \
        f"{tag}: cnt expected {exp_cnt}, got {got_cnt} (pre={pre_cnt})"
    return got_cnt


@cocotb.test()
async def test_counter_full(dut):
    """One full 0..255 loop with a 10-cycle enable-hold segment."""
    dut._log.info("=== Starting test_counter_full ===")

    cocotb.start_soon(Clock(dut.clk_in, 10, units="ns").start())
    await chip_init(dut)
    dut.en_in.value = 1
    await Timer(1, units="ns")

    start = int(dut.cnt.value)

    # Phase 1: 100 increments
    for i in range(100):
        await check_one_cycle(dut, f"run1[{i}]", en_exp=1)

    # Phase 2: hold 10 cycles with en=0
    dut.en_in.value = 0
    await Timer(1, units="ns")
    for i in range(10):
        await check_one_cycle(dut, f"hold[{i}]", en_exp=0)

    # Phase 3: re-enable, finish the remaining 156 increments
    dut.en_in.value = 1
    await Timer(1, units="ns")
    for i in range(156):
        await check_one_cycle(dut, f"run2[{i}]", en_exp=1)

    # 256 counting transitions total -> must be back at the start value,
    # meaning the 255 -> 0 wrap happened correctly
    final = int(dut.cnt.value)
    assert final == start, \
        f"after 256 counts expected {start}, got {final} (wrap check failed)"
    dut._log.info(f"PASS: full loop 0..255 with wrap, final cnt = {final}")
    dut._log.info("=== test_counter_full PASSED ===")
