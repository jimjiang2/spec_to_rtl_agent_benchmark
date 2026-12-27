"""
Testcase: test_counter_random

Test Purpose:
    Randomized stress: drive en with random values for N cycles and
    compare cnt/carry against a Python golden model each clock.

Test Steps:
    1. Init (reset, release)
    2. 1000 cycles with random en (weighted so rollover happens several times)
    3. Golden model checks every cycle; seed reported for reproducibility
"""

import os
import random

import cocotb
from cocotb.triggers import Timer, RisingEdge
from cocotb.clock import Clock

N_CYCLES = 1000


async def chip_init(dut):
    """Start-up: reset then release mid-cycle (avoid posedge delta races)."""
    dut.rst_n_in.value = 0
    dut.en_in.value = 0
    await Timer(105, units="ns")  # 105: clk just fell, off any posedge
    dut.rst_n_in.value = 1
    await Timer(3, units="ns")    # 108: stimulus changes never land on edges


@cocotb.test()
async def test_counter_random(dut):
    """Random-enable stress test against a golden reference model."""
    dut._log.info("=== Starting test_counter_random ===")

    cocotb.start_soon(Clock(dut.clk_in, 10, units="ns").start())
    await chip_init(dut)

    seed = int(os.environ.get("RANDOM_SEED", random.SystemRandom().randint(1, 2**31)))
    rnd = random.Random(seed)
    dut._log.info(f"Random seed = {seed}")

    # Golden model seeded with the DUT's post-reset value
    model = int(dut.cnt.value)
    wraps = 0

    for cyc in range(N_CYCLES):
        # pick next enable, bias to 1 (70%) so wrap-around is hit often
        en = 1 if rnd.random() < 0.7 else 0
        dut.en_in.value = en
        await Timer(1, units="ns")  # let en settle before the sampling edge

        pre_cnt = int(dut.cnt.value)
        pre_carry = int(dut.carry.value)
        assert pre_carry == (1 if (en and pre_cnt == 255) else 0), \
            f"cyc {cyc}: carry mismatch (en={en}, cnt={pre_cnt})"

        # golden model advances on this edge
        if en and model == 255:
            wraps += 1
        model = (model + en) & 0xFF  # hold when en=0

        await RisingEdge(dut.clk_in)
        await Timer(1, units="ns")  # settle post-NBA

        got = int(dut.cnt.value)
        assert got == model, \
            f"cyc {cyc}: golden model {model}, DUT {got} (en={en}, seed={seed})"

    dut._log.info(f"PASS: {N_CYCLES} random cycles, {wraps} wrap-arounds")
    dut._log.info("=== test_counter_random PASSED ===")
