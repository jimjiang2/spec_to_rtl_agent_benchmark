"""tb3_corner_error: Tininess-after-rounding UF boundary, sNaN/qNaN/0*Inf+qNaN NV, extreme shift borrow, stalls, reset."""

import cocotb
from common.tb_utils import safe_int
from fma_bfm import FMATestbench, NEG_INF, NEG_ZERO, POS_INF, POS_ZERO, QNAN, RM_RDN, RM_RMM, RM_RNE, RM_RTZ, RM_RUP

ALL_RMS = [RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM]


@cocotb.test()
async def test_tininess_after_rounding_subnormal_to_normal_boundary(dut):
    """CRITICAL IEEE-754-2008 / RISC-V RULE: subnormal rounding UP to 0x0080_0000 MUST have UF=0, NX=1!"""
    tb = FMATestbench(dut)
    await tb.reset()
    # 0x007F_FFFF = (2^23 - 1) * 2^-149 = 2^-126 - 2^-149.
    # Adding 0.75 * 2^-149 (0x0000_0003 * 2^-2 = 0x0000_0003 * 0x3E80_0000) gives 2^-126 - 0.25*2^-149:
    #   - Under RNE/RUP/RMM: rounds UP to 0x0080_0000 (min normal) => UF MUST BE 0, NX=1!
    #   - Under RTZ/RDN: stays 0x007F_FFFF (max subnormal) => UF=1, NX=1!
    # Also exact halfway 0x007F_FFFF + 0.5*2^-149 (odd LSB -> RNE rounds up to 0x0080_0000 => UF=0!)
    base = [
        (0x0000_0003, 0x3E80_0000, 0x007F_FFFF),  # +2^-126 - 0.25*ulp
        (0x8000_0003, 0x3E80_0000, 0x807F_FFFF),  # -(2^-126 - 0.25*ulp)
        (0x0000_0001, 0x3F00_0000, 0x007F_FFFF),  # +2^-126 - 0.5*ulp (halfway!)
        (0x8000_0001, 0x3F00_0000, 0x807F_FFFF),  # -(2^-126 - 0.5*ulp) (halfway!)
        (0x0000_0001, 0x3E80_0000, 0x007F_FFFF),  # +2^-126 - 0.75*ulp (stays subnormal in RNE, normal in RUP!)
    ]
    vecs = [(a, b, c, rm) for (a, b, c) in base for rm in ALL_RMS]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_nan_inf_invalid_flag_rules(dut):
    """Verify sNaN vs qNaN, 0*Inf+qNaN MUST set NV=1, Inf-Inf sets NV=1, same-sign Inf exact."""
    tb = FMATestbench(dut)
    await tb.reset()
    snan = 0x7F80_0001
    qnan_alt = 0xFFC1_2345
    one = 0x3F80_0000
    vecs = [
        (snan, one, one, RM_RNE),
        (one, snan, one, RM_RNE),
        (one, one, snan, RM_RNE),
        (qnan_alt, one, one, RM_RNE),
        (one, qnan_alt, one, RM_RNE),
        (one, one, qnan_alt, RM_RNE),
        # IEEE-754-2008 §7.2: 0 * Inf + qNaN MUST raise NV=1!
        (POS_ZERO, POS_INF, QNAN, RM_RNE),
        (NEG_INF, NEG_ZERO, qnan_alt, RM_RNE),
        (POS_ZERO, NEG_INF, POS_ZERO, RM_RDN),
        # Inf - Inf => NV=1
        (POS_INF, one, NEG_INF, RM_RNE),
        (NEG_INF, one, POS_INF, RM_RNE),
        # Same-sign Inf => exact Inf, NV=0
        (POS_INF, one, POS_INF, RM_RNE),
        (NEG_INF, one, NEG_INF, RM_RNE),
        (one, one, POS_INF, RM_RNE),
        (one, one, NEG_INF, RM_RNE),
    ]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_extreme_exponent_gap_sticky_and_sub_borrow(dut):
    """Huge exponent delta (>100) with both add and sub across all 5 rounding modes (sticky & sub-borrow)."""
    tb = FMATestbench(dut)
    await tb.reset()
    base = [
        (0x7E80_0000, 0x3F80_0000, 0x0000_0001),  # 2^126 + 2^-149 (diff=275!)
        (0x7E80_0000, 0x3F80_0000, 0x8000_0001),  # 2^126 - 2^-149 (diff=275 sub-borrow!)
        (0x0000_0001, 0x0000_0001, 0x7E80_0000),  # 2^-298 + 2^126 (diff=424!)
        (0x8000_0001, 0x0000_0001, 0x7E80_0000),  # -2^-298 + 2^126 (diff=424 sub-borrow!)
        (0x3F80_0000, 0x3F80_0000, 0x8000_0001),  # 1.0 - 2^-149 (exact power-of-2 borrow!)
        (0xBF80_0000, 0x3F80_0000, 0x0000_0001),  # -1.0 + 2^-149
    ]
    vecs = [(a, b, c, rm) for (a, b, c) in base for rm in ALL_RMS]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_out_ready_backpressure_stability(dut):
    """Heavy irregular out_ready stalls while streaming 48 vectors; verify zero drop/dup/instability."""
    tb = FMATestbench(dut)
    await tb.reset()
    vecs = [
        (0x3F80_0000 + i * 0x1001, 0x4000_0000 + i * 0x0303, 0xBF00_0000 + i * 0x0707, i % 5)
        for i in range(48)
    ]
    await tb.run_vectors(vecs, out_ready_pattern=[1, 0, 0, 0, 1, 0, 1, 1, 0, 0])


@cocotb.test()
async def test_mid_pipeline_async_reset_recovery(dut):
    """Assert async reset while pipeline is full, then verify clean subsequent results."""
    tb = FMATestbench(dut)
    await tb.reset()
    dut.in_valid.value = 1
    dut.in_a.value = 0x3F80_0000
    dut.in_b.value = 0x4000_0000
    dut.in_c.value = 0x4040_0000
    dut.out_ready.value = 0
    for _ in range(4):
        await tb.step_cycle()

    dut.rst_n.value = 0
    tb.check_stability = False
    await tb.step_cycle()
    assert safe_int(dut.out_valid) == 0 and safe_int(dut.in_ready) == 0

    await tb.reset()
    await tb.run_vectors([(0x4020_0000, 0x4080_0000, 0xBF80_0000, RM_RNE)])
