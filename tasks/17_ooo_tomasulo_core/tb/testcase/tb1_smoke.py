"""tb1_smoke: Reset & R0 hardwired-zero, ALU/MUL/DIVU arithmetic, basic LD/ST, predicted branch."""

import cocotb
from common.tb_utils import safe_int
from tomasulo_bfm import (
    TomasuloTestbench,
    golden_run_program,
    u_add,
    u_addi,
    u_beq,
    u_divu,
    u_ld,
    u_mul,
    u_st,
    u_sub,
    u_xor,
)


@cocotb.test()
async def test_reset_and_r0_hardwired_zero(dut):
    """Reset clears all outputs; writing R0 is discarded and reading R0 always yields 0."""
    tb = TomasuloTestbench(dut)
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.disp_ready) == 0
    assert safe_int(dut.commit_valid) == 0
    assert safe_int(dut.mem_wr_valid) == 0
    assert safe_int(dut.br_mispredict) == 0

    await tb.reset()
    prog = {
        0x00: u_addi(0x00, rd=0, rs1=0, imm=0x1234),  # Attempt write to R0 -> discarded!
        0x04: u_addi(0x04, rd=1, rs1=0, imm=0x55),    # R1 = R0 + 0x55 = 0x55
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)


@cocotb.test()
async def test_basic_alu_mul_divu_arithmetic(dut):
    """Test ADD, SUB, XOR, ADDI, MUL, and DIVU with RAW dependencies."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    prog = {
        0x00: u_addi(0x00, 1, 0, 100),
        0x04: u_addi(0x04, 2, 0, 7),
        0x08: u_add(0x08, 3, 1, 2),       # 107
        0x0C: u_sub(0x0C, 4, 1, 2),       # 93
        0x10: u_xor(0x10, 5, 3, 4),       # 107 ^ 93
        0x14: u_mul(0x14, 6, 3, 2),       # 749
        0x18: u_divu(0x18, 7, 6, 4),      # 749 // 93 = 8
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)


@cocotb.test()
async def test_basic_load_and_non_speculative_store(dut):
    """Store a word and load it back; verify memory state matches golden."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    init_mem = {0x100: 0x1122_3344}
    tb.mem = dict(init_mem)
    prog = {
        0x00: u_addi(0x00, 1, 0, 0x100),
        0x04: u_ld(0x04, 2, 1, 0),
        0x08: u_addi(0x08, 3, 2, 0x10),
        0x0C: u_st(0x0C, 1, 3, 4, strb=0xF),
        0x10: u_ld(0x10, 4, 1, 4),
    }
    exp, _, exp_mem = golden_run_program(prog, 0x00, init_mem)
    await tb.run_program(prog, 0x00, exp)
    assert tb.mem == exp_mem


@cocotb.test()
async def test_correctly_predicted_branch(dut):
    """Correctly predicted taken BEQ skips skipped block with zero mispredicts."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    prog = {
        0x00: u_addi(0x00, 1, 0, 42),
        0x04: u_addi(0x04, 2, 0, 42),
        0x08: u_beq(0x08, 1, 2, target=0x14, pred_taken=1),
        0x0C: u_addi(0x0C, 3, 0, 0xBAD),
        0x14: u_addi(0x14, 4, 1, 8),
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)
    assert len(tb.mispredicts) == 0
