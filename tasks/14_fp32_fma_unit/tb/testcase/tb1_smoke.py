"""tb1_smoke: Reset outputs, exact normal FP32 FMA ops, pipelined throughput, single-vs-double rounding proof."""

import struct
import cocotb
from common.tb_utils import safe_int
from fma_bfm import FMATestbench, RM_RNE


def f2u(x: float) -> int:
    return struct.unpack(">I", struct.pack(">f", x))[0]


@cocotb.test()
async def test_reset_outputs(dut):
    """During async reset, in_ready and out_valid must be 0."""
    tb = FMATestbench(dut)
    tb.check_stability = False
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.in_ready) == 0
    assert safe_int(dut.out_valid) == 0


@cocotb.test()
async def test_basic_exact_normal_ops(dut):
    """Basic exact normal FP32 FMA calculations across positive and negative signs."""
    tb = FMATestbench(dut)
    await tb.reset()
    vecs = [
        (f2u(2.0), f2u(3.0), f2u(4.0), RM_RNE),
        (f2u(-2.5), f2u(4.0), f2u(10.0), RM_RNE),
        (f2u(1.5), f2u(1.5), f2u(-0.25), RM_RNE),
        (f2u(100.0), f2u(-0.5), f2u(25.0), RM_RNE),
        (f2u(0.125), f2u(8.0), f2u(-1.0), RM_RNE),
    ]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_tag_passthrough_and_pipelined_throughput(dut):
    """Stream 64 back-to-back FMA operations and verify tag ordering & <= 2 cycles/op throughput."""
    tb = FMATestbench(dut)
    await tb.reset()
    vecs = [(f2u(float(i + 1)), f2u(1.25), f2u(float(i) * -0.5), i % 5) for i in range(64)]
    await tb.run_vectors(vecs, check_throughput=True)


@cocotb.test()
async def test_single_rounding_vs_double_rounding_proof(dut):
    """Adversarial vectors where FMA rnd(A*B+C) STRICTLY DIFFERS from double-rounded rnd(rnd(A*B)+C)!"""
    tb = FMATestbench(dut)
    await tb.reset()
    # (1 + 2^-23) * (1 + 2^-23) - (1 + 2^-22) = EXACT 2^-46!
    # Double rounding would round A*B to (1 + 2^-22) and subtract -> 0.0 (WRONG!)
    # True FMA preserves all 48 bits of A*B and cancels to EXACT 2^-46 (0x2880_0000)!
    a = 0x3F80_0001  # 1 + 2^-23
    c = 0xBF80_0002  # -(1 + 2^-22)
    # Also (1 + 2^-12) * (1 - 2^-12) - 1 = EXACT -2^-24!
    a2 = 0x3F80_0800
    b2 = 0x3F7F_F000
    c2 = 0xBF80_0000
    # Also 2^100 * 2^100 + (-2^127) -> intermediate product > FP32 MAX_FINITE (2^200), still overflows;
    # AND 2^100 * 2^-100 + 2^-40, AND (MAX_FINITE * 2.0) - MAX_FINITE = EXACT +MAX_FINITE (NO OVERFLOW!)
    # Wait: MAX_FINITE * 2.0 overflows standalone mul, but MAX_FINITE * 2.0 + (-MAX_FINITE) = EXACT MAX_FINITE!
    max_f = 0x7F7F_FFFF
    neg_max_f = 0xFF7F_FFFF
    vecs = [
        (a, a, c, RM_RNE),
        (a2, b2, c2, RM_RNE),
        (max_f, f2u(2.0), neg_max_f, RM_RNE),  # Product > 2^128, but FMA cancels back to finite MAX_FINITE!
        (0x0080_0001, 0x0080_0001, 0x8000_0001, RM_RNE),
    ]
    await tb.run_vectors(vecs)
