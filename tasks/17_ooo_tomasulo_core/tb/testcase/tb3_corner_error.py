"""tb3_corner_error: Same-cycle CDB+dispatch wakeup, ROB saturation + 15-cyc slow mem, DIVU/0 + chained mispredict, reset."""

import random
import cocotb
from common.tb_utils import safe_int
from tomasulo_bfm import (
    TomasuloTestbench,
    golden_run_program,
    u_add,
    u_addi,
    u_bne,
    u_divu,
    u_ld,
    u_mul,
    u_st,
)


@cocotb.test()
async def test_same_cycle_cdb_broadcast_and_dispatch_wakeup(dut):
    """Tight back-to-back RAW chain where every instruction dispatches as its producer broadcasts on CDB."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    prog = {0x00: u_addi(0x00, 1, 0, 1)}
    for k in range(1, 20):
        pc = k * 4
        prog[pc] = u_add(pc, rd=(k % 14) + 1, rs1=((k - 1) % 14) + 1, rs2=((k - 1) % 14) + 1)
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)


@cocotb.test()
async def test_rob_full_saturation_and_slow_15cycle_memory(dut):
    """Saturate 8-entry ROB with 15-cycle memory read latency and stalled mem_wr_ready."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    tb.rd_latency = 15
    tb.rng = random.Random(170302)
    tb.mem_rd_ready_prob = 0.5
    tb.mem_wr_ready_prob = 0.5
    init_mem = {0x10: 0x100, 0x14: 0x200, 0x18: 0x300}
    tb.mem = dict(init_mem)
    prog = {}
    pc = 0
    for i in range(3):
        prog[pc] = u_ld(pc, i + 1, 0, 0x10 + i * 4); pc += 4
    for i in range(12):
        prog[pc] = u_add(pc, (i % 6) + 4, (i % 3) + 1, (i % 3) + 1); pc += 4
    prog[pc] = u_st(pc, 0, 4, 0x20, strb=0xF); pc += 4
    prog[pc] = u_ld(pc, 10, 0, 0x20); pc += 4

    exp, _, exp_mem = golden_run_program(prog, 0, init_mem)
    await tb.run_program(prog, 0, exp)
    assert tb.mem == exp_mem


@cocotb.test()
async def test_divu_by_zero_and_speculative_load_squash(dut):
    """DIVU by zero returns 0xFFFFFFFF; mispredicted branch squashes an in-flight external memory LD cleanly!"""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    tb.rd_latency = 10
    init_mem = {0x200: 0xBAD0_BAD0, 0x204: 0x600D_600D}
    tb.mem = dict(init_mem)
    prog = {
        0x00: u_addi(0x00, 1, 0, 55),
        0x04: u_divu(0x04, 2, 1, 0),                   # DIVU by R0=0 -> MUST return 0xFFFFFFFF!
        0x08: u_mul(0x08, 3, 1, 1),                    # 3-cyc MUL delays branch
        0x0C: u_bne(0x0C, 3, 0, target=0x40, pred_taken=0),  # Mispredicted TAKEN!
        # Speculative LD already sent to slow 10-cycle RAM before branch resolves -> MUST be discarded!
        0x10: u_ld(0x10, 4, 0, imm=0x200),
        0x14: u_add(0x14, 5, 4, 4),
        # Correct path loads 0x204 -> MUST get 0x600D_600D, NEVER the squashed 0xBAD0_BAD0!
        0x40: u_ld(0x40, 6, 0, imm=0x204),
        0x44: u_add(0x44, 7, 2, 6),
    }
    exp, _, _ = golden_run_program(prog, 0x00, init_mem)
    await tb.run_program(prog, 0x00, exp)


@cocotb.test()
async def test_mid_execution_async_reset_recovery(dut):
    """Assert async reset while DIVU, MUL, and ROB are active, then verify clean execution."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    await tb.step_cycle(u_addi(0x00, 1, 0, 99))
    await tb.step_cycle(u_divu(0x04, 2, 1, 1))
    await tb.step_cycle(u_mul(0x08, 3, 1, 1))

    dut.rst_n.value = 0
    await tb.step_cycle(None)
    assert safe_int(dut.disp_ready) == 0 and safe_int(dut.commit_valid) == 0

    await tb.reset()
    prog = {
        0x00: u_addi(0x00, 1, 0, 12),
        0x04: u_mul(0x04, 2, 1, 1),
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)
