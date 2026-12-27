"""tb2_protocol: MANDATORY OOO CDB + In-Order Commit, WAR/WAW Rename, Branch Squash + Chained RAT Rollback, St->Ld Fwd."""

import cocotb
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
)


@cocotb.test()
async def test_mandatory_ooo_cdb_execution_and_inorder_commit(dut):
    """ANTI-IN-ORDER CONTRACT: Younger ADD (0x0C) MUST broadcast on CDB BEFORE older 6-cyc DIVU (0x08), yet commit AFTER!"""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    prog = {
        0x00: u_addi(0x00, 2, 0, 1000),
        0x04: u_addi(0x04, 3, 0, 7),
        0x08: u_divu(0x08, 1, 2, 3),   # Slow 6-cycle DIVU!
        0x0C: u_add(0x0C, 4, 2, 3),    # Independent fast 1-cycle ADD -> MUST overtake DIVU on CDB!
        0x10: u_sub(0x10, 5, 4, 1),    # Dependent on BOTH!
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)

    cdb_pcs = [pc for (_, pc) in tb.cdb_log]
    assert 0x0C in cdb_pcs and 0x08 in cdb_pcs
    assert cdb_pcs.index(0x0C) < cdb_pcs.index(0x08), (
        f"OOO VIOLATION: Younger independent ADD (0x0C) did NOT execute before older DIVU (0x08)! CDB order={cdb_pcs}"
    )


@cocotb.test()
async def test_war_and_waw_register_renaming(dut):
    """WAR on R2 & WAW on R1 behind slow DIVU: younger ops execute OOO without corrupting DIVU or final R1."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    prog = {
        0x00: u_addi(0x00, 2, 0, 200),
        0x04: u_addi(0x04, 3, 0, 10),
        0x08: u_divu(0x08, 1, 2, 3),   # R1 = 200 / 10 = 20 (slow!)
        0x0C: u_addi(0x0C, 2, 0, 999), # WAR on R2! Must NOT affect DIVU's operand 200!
        0x10: u_addi(0x10, 1, 0, 777), # WAW on R1! Must NOT be overwritten when DIVU finishes!
        0x14: u_add(0x14, 4, 1, 2),    # R4 = 777 + 999 = 1776
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)

    cdb_pcs = [pc for (_, pc) in tb.cdb_log]
    assert cdb_pcs.index(0x10) < cdb_pcs.index(0x08), "WAW renamed op 0x10 should execute OOO before DIVU 0x08!"


@cocotb.test()
async def test_branch_mispredict_squash_and_chained_prebranch_rat_rollback(dut):
    """CRITICAL L5 TEST: R1 overwritten in-flight BEFORE branch, overwritten AGAIN speculatively AFTER branch ->
    mispredict MUST squash speculative store & restore RAT[R1] to exact in-flight pre-branch writer!"""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    prog = {
        0x00: u_addi(0x00, 2, 0, 100),
        0x04: u_addi(0x04, 3, 0, 5),
        0x08: u_divu(0x08, 1, 2, 3),                   # In-flight pre-branch #1: R1 = 20
        0x0C: u_addi(0x0C, 1, 1, 1),                   # In-flight pre-branch #2: R1 = 21 (MUST survive RAT rollback!)
        0x10: u_mul(0x10, 5, 3, 3),                    # Slow MUL: R5 = 25 (delays branch resolution!)
        0x14: u_beq(0x14, 5, 5, target=0x40, pred_taken=0),  # MISPREDICTED (actually TAKEN to 0x40)!
        # Speculative wrong-path ops (MUST BE SQUASHED!):
        0x18: u_addi(0x18, 1, 0, 0xDEAD),              # Speculative overwrite of R1!
        0x1C: u_st(0x1C, 0, 1, imm=0x80, strb=0xF),    # Speculative store -> MUST NEVER HIT MEMORY!
        0x20: u_add(0x20, 6, 1, 1),
        # Correct recovery target:
        0x40: u_addi(0x40, 7, 1, 100),                 # Reads R1 -> MUST see 21 + 100 = 121 (NOT 0, NOT 0xDEAD!)
    }
    exp, _, _ = golden_run_program(prog, 0x00, {})
    await tb.run_program(prog, 0x00, exp)
    assert len(tb.mispredicts) == 1 and tb.mispredicts[0][1] == 0x40
    assert len(tb.mem_wr_log) == 0, f"SPECULATIVE STORE LEAKED TO MEMORY: {tb.mem_wr_log}!"


@cocotb.test()
async def test_store_to_load_forwarding_youngest_and_partial_strobe(dut):
    """Multiple uncommitted stores to 0x40 behind slow DIVU: LD forwards YOUNGEST full store, and handles partial strobe!"""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    init_mem = {0x40: 0x1122_3344}
    tb.mem = dict(init_mem)
    prog = {
        0x00: u_addi(0x00, 1, 0, 100),
        0x04: u_addi(0x04, 2, 0, 3),
        0x08: u_addi(0x08, 3, 0, 0xAAAA_1111),
        0x0C: u_addi(0x0C, 4, 0, 0xBBBB_2222),
        0x10: u_divu(0x10, 9, 1, 2),                   # Holds ROB head so ST1 & ST2 stay uncommitted!
        0x14: u_st(0x14, 0, 3, imm=0x40, strb=0xF),    # Older uncommitted ST1 = 0xAAAA_1111
        0x18: u_st(0x18, 0, 4, imm=0x40, strb=0xF),    # Younger uncommitted ST2 = 0xBBBB_2222
        0x1C: u_ld(0x1C, 5, 0, imm=0x40),              # MUST forward 0xBBBB_2222 (ZERO mem_rd issued!)
        0x20: u_addi(0x20, 6, 0, 0x00CC_00DD),
        0x24: u_st(0x24, 0, 6, imm=0x40, strb=0x5),    # Partial byte store -> 0xBBCC_22DD!
        0x28: u_ld(0x28, 7, 0, imm=0x40),              # MUST see 0xBBCC_22DD!
    }
    exp, _, exp_mem = golden_run_program(prog, 0x00, init_mem)
    await tb.run_program(prog, 0x00, exp)
    # 0x1C forwarded directly from ST2 -> at most 1 mem_rd total (for 0x28 after partial store)!
    assert len(tb.mem_rd_log) <= 1, f"Expected Store-to-Load forwarding on 0x1C, got {len(tb.mem_rd_log)} mem reads!"
    assert tb.mem == exp_mem


@cocotb.test()
async def test_memory_disambiguation_behind_unresolved_store_address(dut):
    """Older ST address depends on slow DIVU (evaluates to 0x60); younger LD [0x60] MUST wait & see stored value!"""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    init_mem = {0x60: 0x57A1_E000}
    tb.mem = dict(init_mem)
    prog = {
        0x00: u_addi(0x00, 1, 0, 0x180),
        0x04: u_addi(0x04, 2, 0, 4),
        0x08: u_addi(0x08, 3, 0, 0xCAFE_9999),
        0x0C: u_divu(0x0C, 4, 1, 2),                   # R4 = 0x180 / 4 = 0x60 (address unknown for 6 cycles!)
        0x10: u_st(0x10, 4, 3, imm=0, strb=0xF),       # ST [R4] = 0xCAFE_9999
        0x14: u_ld(0x14, 5, 0, imm=0x60),              # LD [0x60] -> MUST NOT bypass unresolved ST & read stale 0x57A1_E000!
    }
    exp, _, exp_mem = golden_run_program(prog, 0x00, init_mem)
    await tb.run_program(prog, 0x00, exp)
    assert tb.mem == exp_mem
