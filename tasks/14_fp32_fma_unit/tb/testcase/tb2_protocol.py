"""tb2_protocol: All 5 rounding modes, full subnormals, 48-bit cancellation, overflow modes, exact signed zeros."""

import cocotb
from fma_bfm import FMATestbench, NEG_ZERO, POS_ZERO, RM_RDN, RM_RMM, RM_RNE, RM_RTZ, RM_RUP

ALL_RMS = [RM_RNE, RM_RTZ, RM_RDN, RM_RUP, RM_RMM]


@cocotb.test()
async def test_all_five_rounding_modes_ties_and_directed(dut):
    """Test exact halfway ties (even vs odd LSB) & tiny positive/negative remainders across all 5 rounding modes."""
    tb = FMATestbench(dut)
    await tb.reset()
    base = [
        (0x3F80_0000, 0x3F80_0000, 0x3380_0000),  # 1.0 + 0.5 ULP (even LSB tie)
        (0x3F80_0001, 0x3F80_0000, 0x3380_0000),  # (1+1ulp) + 0.5 ULP (odd LSB tie)
        (0xBF80_0000, 0x3F80_0000, 0xB380_0000),  # -1.0 - 0.5 ULP (neg even tie)
        (0xBF80_0001, 0x3F80_0000, 0xB380_0000),  # -(1+1ulp) - 0.5 ULP (neg odd tie)
        (0x3F80_0000, 0x3F80_0000, 0x2000_0001),  # 1.0 + tiny sticky > 0
        (0x3F80_0000, 0x3F80_0000, 0xA000_0001),  # 1.0 - tiny sticky (sub borrow!)
        (0xBF80_0000, 0x3F80_0000, 0x2000_0001),  # -1.0 + tiny sticky
        (0xBF80_0000, 0x3F80_0000, 0xA000_0001),  # -1.0 - tiny sticky
    ]
    vecs = [(a, b, c, rm) for (a, b, c) in base for rm in ALL_RMS]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_full_subnormal_inputs_and_outputs(dut):
    """Subnormal A, B, C, subnormal*subnormal underflow, and normal*normal -> subnormal outputs."""
    tb = FMATestbench(dut)
    await tb.reset()
    base = [
        (0x0000_0001, 0x3F80_0000, 0x0000_0001),  # min_sub * 1 + min_sub = 2*min_sub
        (0x0000_0001, 0x0000_0001, 0x0000_0000),  # min_sub * min_sub -> underflow to +0 (or min_sub in RUP)
        (0x8000_0001, 0x0000_0001, 0x0000_0000),  # -min_sub * min_sub -> underflow to -0 (or -min_sub in RDN)
        (0x0000_0001, 0x0000_0001, 0x0000_0001),  # min_sub^2 + min_sub (tiny sticky into subnormal)
        (0x0000_0001, 0x0000_0001, 0x8000_0001),  # min_sub^2 - min_sub (sub borrow on subnormal!)
        (0x007F_FFFF, 0x3F00_0000, 0x0000_0001),  # max_sub * 0.5 + min_sub
        (0x0080_0000, 0x3F00_0000, 0x0000_0000),  # min_norm * 0.5 = exact subnormal 0x0040_0000 (UF=0, NX=0!)
        (0x0080_0001, 0x3F00_0000, 0x0000_0000),  # (min_norm + 1ulp) * 0.5 -> halfway subnormal tie!
        (0x0000_0001, 0x7F00_0000, 0x0000_0000),  # min_sub * huge_norm -> normal result!
    ]
    vecs = [(a, b, c, rm) for (a, b, c) in base for rm in ALL_RMS]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_catastrophic_cancellation_up_to_48bits(dut):
    """Exact and near-exact cancellation up to 48 bits leaving tiny normal or subnormal results."""
    tb = FMATestbench(dut)
    await tb.reset()
    base = [
        (0x3F80_0001, 0x3F80_0001, 0xBF80_0002),  # 46-bit cancellation -> exact 2^-46
        (0x3F80_0001, 0x3F80_0001, 0xBF80_0003),  # near-exact negative residual
        (0x3FFF_FFFF, 0x3FFF_FFFF, 0xC07F_FFFF),  # (2-ulp)^2 - (4-2ulp)
        (0x4B80_0001, 0x4B80_0001, 0xD780_0002),  # large exponent 46-bit cancellation
        (0x0D00_0001, 0x3F80_0001, 0x8D00_0002),  # cancels straight into subnormal range!
    ]
    vecs = [(a, b, c, rm) for (a, b, c) in base for rm in ALL_RMS]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_overflow_inf_vs_max_finite(dut):
    """Overflow for both positive and negative results across all 5 rounding modes (Inf vs MAX_FINITE)."""
    tb = FMATestbench(dut)
    await tb.reset()
    max_f = 0x7F7F_FFFF
    nmax_f = 0xFF7F_FFFF
    base = [
        (max_f, 0x4000_0000, 0x0000_0000),   # +MAX * 2 -> +OF
        (nmax_f, 0x4000_0000, 0x0000_0000),  # -MAX * 2 -> -OF
        (max_f, 0x3F80_0000, 0x7380_0000),   # +MAX + 0.5 ULP -> exact overflow boundary!
        (nmax_f, 0x3F80_0000, 0xF380_0000),  # -MAX - 0.5 ULP -> negative overflow boundary!
        (max_f, max_f, max_f),               # huge positive overflow
        (nmax_f, max_f, nmax_f),             # huge negative overflow
    ]
    vecs = [(a, b, c, rm) for (a, b, c) in base for rm in ALL_RMS]
    await tb.run_vectors(vecs)


@cocotb.test()
async def test_exact_signed_zero_rules(dut):
    """Check all ±0*±0 + ±0 and exact non-zero cancellation sign rules across all 5 rounding modes."""
    tb = FMATestbench(dut)
    await tb.reset()
    zeros = [POS_ZERO, NEG_ZERO]
    vecs = []
    for a in zeros:
        for b in zeros:
            for c in zeros:
                for rm in ALL_RMS:
                    vecs.append((a, b, c, rm))
    # Exact non-zero cancellations: +X + (-X) and (-X) + (+X)
    for rm in ALL_RMS:
        vecs.append((0x3F80_0000, 0x4040_0000, 0xC040_0000, rm))  # +3.0 - 3.0
        vecs.append((0xBF80_0000, 0x4040_0000, 0x4040_0000, rm))  # -3.0 + 3.0
        vecs.append((0x0000_0001, 0x3F80_0000, 0x8000_0001, rm))  # +min_sub - min_sub
    await tb.run_vectors(vecs)
