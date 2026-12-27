"""tb4_stress_rand: 200+ randomized OOO micro-op streams with RAW/WAR/WAW, LD/ST forwarding, and branch mispredicts."""

import random
import cocotb
from tomasulo_bfm import (
    TomasuloTestbench,
    golden_run_program,
    u_add,
    u_addi,
    u_beq,
    u_bne,
    u_divu,
    u_ld,
    u_mul,
    u_st,
    u_sub,
    u_xor,
)


@cocotb.test()
async def test_random_140_uop_hazards_and_forwarding(dut):
    """140 randomized ALU/MUL/DIVU/LD/ST instructions over 8 hot registers & 6 hot memory words vs golden ISA."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    rng = random.Random(202617)
    tb.rng = rng
    tb.rd_latency = 4
    tb.mem_rd_ready_prob = 0.75
    tb.mem_wr_ready_prob = 0.75

    hot_addrs = [0x100 + 4 * k for k in range(6)]
    init_mem = {a: rng.getrandbits(32) for a in hot_addrs}
    tb.mem = dict(init_mem)

    prog = {}
    pc = 0
    # Seed registers R1..R7
    for r in range(1, 8):
        prog[pc] = u_addi(pc, r, 0, rng.randint(1, 500)); pc += 4

    for _ in range(133):
        kind = rng.choice(["add", "sub", "xor", "addi", "mul", "divu", "ld", "st", "ld", "st"])
        rd = rng.randint(0, 7)
        rs1 = rng.randint(0, 7)
        rs2 = rng.randint(0, 7)
        if kind == "add":
            prog[pc] = u_add(pc, rd, rs1, rs2)
        elif kind == "sub":
            prog[pc] = u_sub(pc, rd, rs1, rs2)
        elif kind == "xor":
            prog[pc] = u_xor(pc, rd, rs1, rs2)
        elif kind == "addi":
            prog[pc] = u_addi(pc, rd, rs1, rng.randint(0, 255))
        elif kind == "mul":
            prog[pc] = u_mul(pc, rd, rs1, rs2)
        elif kind == "divu":
            prog[pc] = u_divu(pc, rd, rs1, rs2)
        elif kind == "ld":
            prog[pc] = u_ld(pc, rd, 0, imm=rng.choice(hot_addrs))
        else:
            prog[pc] = u_st(pc, 0, rs2, imm=rng.choice(hot_addrs), strb=rng.choice([0xF, 0xF, 0x3, 0xC, 0x5]))
        pc += 4

    exp, _, exp_mem = golden_run_program(prog, 0, init_mem)
    await tb.run_program(prog, 0, exp, max_cycles=4000)
    assert tb.mem == exp_mem


@cocotb.test()
async def test_random_speculative_branch_mispredict_blocks(dut):
    """12 chained basic blocks with frequent mispredicted BEQ/BNE, speculative stores, and pre-branch RAT overwrites."""
    tb = TomasuloTestbench(dut)
    await tb.reset()
    rng = random.Random(202671)
    tb.rd_latency = 3
    init_mem = {0x300 + 4 * k: k * 0x1111 for k in range(4)}
    tb.mem = dict(init_mem)

    prog = {}
    # Seed R1..R6 at PC 0x000..0x014, then jump into 12 blocks at 0x100, 0x200, ..., 0xC00
    for r in range(1, 7):
        prog[(r - 1) * 4] = u_addi((r - 1) * 4, r, 0, rng.randint(1, 30))
    prog[0x18] = u_beq(0x18, 0, 0, target=0x100, pred_taken=0)  # Mispredict jump to 0x100!
    prog[0x1C] = u_st(0x1C, 0, 1, imm=0x300, strb=0xF)         # Speculative store -> squashed!

    for blk in range(1, 13):
        base = blk * 0x100
        nxt_blk = (blk + 1) * 0x100
        # 4 pre-branch ops (including slow MUL/DIVU & register overwrites)
        prog[base + 0x00] = u_mul(base + 0x00, 1, rng.randint(1, 6), rng.randint(1, 6))
        prog[base + 0x04] = u_divu(base + 0x04, 2, rng.randint(1, 6), rng.randint(1, 6))
        prog[base + 0x08] = u_add(base + 0x08, 1, 1, 2)
        prog[base + 0x0C] = u_st(base + 0x0C, 0, 1, imm=0x300 + (blk & 3) * 4, strb=0xF)

        # Branch with deliberately flipped prediction ~70% of the time!
        pred = rng.randint(0, 1)
        if blk < 12:
            if blk % 2 == 0:
                prog[base + 0x10] = u_beq(base + 0x10, 0, 0, target=nxt_blk, pred_taken=pred)
            else:
                prog[base + 0x10] = u_bne(base + 0x10, 1, 0, target=nxt_blk, pred_taken=pred)
            # Wrong-path speculative poison ops right after branch (if predicted NT)
            prog[base + 0x14] = u_addi(base + 0x14, 1, 0, 0xDEAD)
            prog[base + 0x18] = u_st(base + 0x18, 0, 1, imm=0x300, strb=0xF)
            prog[base + 0x1C] = u_ld(base + 0x1C, 3, 0, imm=0x304)
            # And if BNE wasn't taken (R1==0), fall through to nxt_blk cleanly via unconditional BEQ R0,R0
            prog[base + 0x20] = u_beq(base + 0x20, 0, 0, target=nxt_blk, pred_taken=1)
        else:
            prog[base + 0x10] = u_ld(base + 0x10, 4, 0, imm=0x300)
            prog[base + 0x14] = u_add(base + 0x14, 5, 4, 1)

    exp, _, exp_mem = golden_run_program(prog, 0x00, init_mem)
    await tb.run_program(prog, 0x00, exp, max_cycles=4000)
    assert len(tb.mispredicts) >= 4, f"Expected >= 4 branch mispredicts, got {len(tb.mispredicts)}"
    assert tb.mem == exp_mem
