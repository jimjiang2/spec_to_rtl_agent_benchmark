"""Single-coroutine IEEE-754 FP32 FMA Testbench & Exact Arbitrary-Precision Fraction Oracle."""

from collections import deque
from fractions import Fraction
from cocotb.triggers import Timer
from common.tb_utils import safe_int

RM_RNE = 0
RM_RTZ = 1
RM_RDN = 2
RM_RUP = 3
RM_RMM = 4

FF_NX = 1 << 0
FF_UF = 1 << 1
FF_OF = 1 << 2
FF_DZ = 1 << 3
FF_NV = 1 << 4

QNAN = 0x7FC0_0000
POS_INF = 0x7F80_0000
NEG_INF = 0xFF80_0000
POS_ZERO = 0x0000_0000
NEG_ZERO = 0x8000_0000


def _classify(u: int):
    sign = (u >> 31) & 1
    exp = (u >> 23) & 0xFF
    frac = u & 0x7FFFFF
    is_zero = (exp == 0 and frac == 0)
    is_inf = (exp == 0xFF and frac == 0)
    is_nan = (exp == 0xFF and frac != 0)
    is_snan = is_nan and ((frac >> 22) == 0)
    return sign, exp, frac, is_zero, is_inf, is_nan, is_snan


def _to_fraction(u: int) -> Fraction:
    sign, exp, frac, is_zero, _, _, _ = _classify(u)
    if is_zero:
        return Fraction(0)
    if exp == 0:
        # Subnormal: frac * 2^-149
        val = Fraction(frac, 1 << 149)
    else:
        sig = (1 << 23) | frac
        shift = exp - 127 - 23
        val = Fraction(sig << shift, 1) if shift >= 0 else Fraction(sig, 1 << (-shift))
    return -val if sign else val


def golden_fp32_fma(a: int, b: int, c: int, rm: int) -> tuple[int, int]:
    """Mathematically exact IEEE-754-2008 / RISC-V FP32 FMA oracle using arbitrary-precision rationals."""
    sa, _, _, az, ai, an, asn = _classify(a)
    sb, _, _, bz, bi, bn, bsn = _classify(b)
    sc, _, _, cz, ci, cn, csn = _classify(c)

    sp = sa ^ sb
    zero_x_inf = (az and bi) or (ai and bz)
    pz = (az or bz) and not ai and not bi and not an and not bn
    pi = (ai or bi) and not az and not bz and not an and not bn

    if asn or bsn or csn or zero_x_inf:
        return QNAN, FF_NV
    if an or bn or cn:
        return QNAN, 0
    if pi and ci and (sp != sc):
        return QNAN, FF_NV
    if pi:
        return (sp << 31) | POS_INF, 0
    if ci:
        return (sc << 31) | POS_INF, 0
    if pz and cz:
        zsign = sp if (sp == sc) else (1 if rm == RM_RDN else 0)
        return zsign << 31, 0
    if pz:
        return c & 0xFFFFFFFF, 0

    exact = _to_fraction(a) * _to_fraction(b) + _to_fraction(c)
    if exact == 0:
        # Non-zero cancellation to exact zero
        return (NEG_ZERO if rm == RM_RDN else POS_ZERO), 0

    res_sign = 1 if exact < 0 else 0
    mag = -exact if res_sign else exact
    num, den = mag.numerator, mag.denominator

    # Find floor(log2(mag)) cleanly via bit_length
    e = num.bit_length() - den.bit_length()
    # Adjust e so that 2^e <= mag < 2^(e+1)
    if e >= 0:
        if num < (den << e):
            e -= 1
    else:
        if (num << (-e)) < den:
            e -= 1

    # Determine target ULP exponent: normal uses 2^(e-23), subnormal uses 2^-149
    if e < -126:
        ulp_exp = -149
        is_sub_pre = True
    else:
        ulp_exp = e - 23
        is_sub_pre = False

    # Compute q = floor(mag / 2^ulp_exp) and remainder r / d_eff
    if ulp_exp >= 0:
        d_eff = den << ulp_exp
        q, rem = divmod(num, d_eff)
    else:
        n_eff = num << (-ulp_exp)
        d_eff = den
        q, rem = divmod(n_eff, d_eff)

    inexact = 1 if rem != 0 else 0
    twice_rem = rem << 1
    if rm == RM_RNE:
        inc = 1 if (twice_rem > d_eff or (twice_rem == d_eff and (q & 1))) else 0
    elif rm == RM_RTZ:
        inc = 0
    elif rm == RM_RDN:
        inc = 1 if (res_sign == 1 and inexact) else 0
    elif rm == RM_RUP:
        inc = 1 if (res_sign == 0 and inexact) else 0
    elif rm == RM_RMM:
        inc = 1 if (twice_rem >= d_eff) else 0
    else:
        inc = 1 if (twice_rem > d_eff or (twice_rem == d_eff and (q & 1))) else 0

    q_rnd = q + inc

    if is_sub_pre:
        if q_rnd >= (1 << 23):
            # Rounded up to smallest normal 2^-126 -> Tininess AFTER rounding: UF = 0!
            return (res_sign << 31) | (1 << 23), (FF_NX if inexact else 0)
        flags = (FF_UF | FF_NX) if inexact else 0
        return (res_sign << 31) | (q_rnd & 0x7FFFFF), flags

    # Normal path
    exp_biased = e + 127
    if q_rnd >= (1 << 24):
        q_rnd >>= 1
        exp_biased += 1

    if exp_biased >= 255:
        to_max = (rm == RM_RTZ) or (rm == RM_RDN and res_sign == 0) or (rm == RM_RUP and res_sign == 1)
        bits = (0xFE << 23) | 0x7FFFFF if to_max else POS_INF
        return (res_sign << 31) | bits, (FF_OF | FF_NX)

    return (res_sign << 31) | (exp_biased << 23) | (q_rnd & 0x7FFFFF), (FF_NX if inexact else 0)


class FMATestbench:
    """Single-coroutine pipelined FP32 FMA testbench with stability & throughput checking."""

    def __init__(self, dut, half_ns: int = 5):
        self.dut = dut
        self.half_ns = half_ns
        self.cycle = 0
        self.stability_errors: list[str] = []
        self._prev_stalled = None
        self.check_stability = True

    async def step_cycle(self):
        self.dut.clk.value = 0
        await Timer(self.half_ns, units="ns")
        self.dut.clk.value = 1
        await Timer(self.half_ns, units="ns")
        self.cycle += 1

    async def reset(self, cycles: int = 5):
        self.cycle = 0
        self.stability_errors.clear()
        self._prev_stalled = None
        self.check_stability = False
        self.dut.in_valid.value = 0
        self.dut.in_a.value = 0
        self.dut.in_b.value = 0
        self.dut.in_c.value = 0
        self.dut.in_rm.value = 0
        self.dut.in_tag.value = 0
        self.dut.out_ready.value = 1
        self.dut.clk.value = 0
        self.dut.rst_n.value = 0
        await Timer(1, units="ns")
        for _ in range(cycles):
            await self.step_cycle()
        self.dut.rst_n.value = 1
        await Timer(1, units="ns")
        self.check_stability = True
        for _ in range(2):
            await self.step_cycle()

    async def run_vectors(
        self,
        vectors: list[tuple[int, int, int, int]],
        *,
        out_ready_pattern=None,
        check_throughput: bool = False,
    ) -> int:
        """Stream (a, b, c, rm) vectors into DUT and verify every result & flag bit-for-bit against golden oracle."""
        q_in = deque((a, b, c, rm, idx & 0xFF) for idx, (a, b, c, rm) in enumerate(vectors))
        expected = deque()
        total = len(vectors)
        done = 0
        t_start = self.cycle
        pat_idx = 0

        for _ in range(max(200, total * 8 + 100)):
            if q_in:
                a, b, c, rm, tag = q_in[0]
                self.dut.in_valid.value = 1
                self.dut.in_a.value = a
                self.dut.in_b.value = b
                self.dut.in_c.value = c
                self.dut.in_rm.value = rm
                self.dut.in_tag.value = tag
                in_v = 1
            else:
                self.dut.in_valid.value = 0
                in_v = 0

            if out_ready_pattern is not None:
                o_rdy = out_ready_pattern[pat_idx % len(out_ready_pattern)]
                pat_idx += 1
            else:
                o_rdy = 1
            self.dut.out_ready.value = o_rdy

            self.dut.clk.value = 0
            await Timer(self.half_ns, units="ns")

            in_rdy = safe_int(self.dut.in_ready)
            out_v = safe_int(self.dut.out_valid)
            o_res = safe_int(self.dut.out_res) if out_v else 0
            o_flg = safe_int(self.dut.out_fflags) if out_v else 0
            o_tag = safe_int(self.dut.out_tag) if out_v else 0

            if self.check_stability:
                if self._prev_stalled is not None:
                    if not out_v or (o_res, o_flg, o_tag) != self._prev_stalled:
                        self.stability_errors.append(
                            f"cycle {self.cycle}: out changed under !out_ready! prev={self._prev_stalled}, now={(out_v, o_res, o_flg, o_tag)}"
                        )
                if out_v and not o_rdy:
                    self._prev_stalled = (o_res, o_flg, o_tag)
                else:
                    self._prev_stalled = None

            self.dut.clk.value = 1
            await Timer(self.half_ns, units="ns")
            self.cycle += 1

            if in_v and in_rdy:
                a, b, c, rm, tag = q_in.popleft()
                exp_res, exp_flg = golden_fp32_fma(a, b, c, rm)
                expected.append((a, b, c, rm, tag, exp_res, exp_flg))

            if out_v and o_rdy:
                assert expected, "Unexpected extra out_valid!"
                a, b, c, rm, exp_tag, exp_res, exp_flg = expected.popleft()
                assert o_tag == exp_tag, f"Tag mismatch: got {o_tag}, exp {exp_tag}"
                assert o_res == exp_res and o_flg == exp_flg, (
                    f"FMA MISMATCH a=0x{a:08X} b=0x{b:08X} c=0x{c:08X} rm={rm}: "
                    f"got res=0x{o_res:08X} fflags=0b{o_flg:05b}, "
                    f"exp res=0x{exp_res:08X} fflags=0b{exp_flg:05b}"
                )
                done += 1
                if done == total:
                    self.dut.in_valid.value = 0
                    self.dut.out_ready.value = 1
                    assert not self.stability_errors, f"Stability errors: {self.stability_errors[:5]}"
                    elapsed = self.cycle - t_start
                    if check_throughput and total >= 32:
                        assert elapsed <= total * 2 + 12, (
                            f"Throughput too slow: {elapsed} cycles for {total} ops (need <= 2 cyc/op)"
                        )
                    return elapsed

        raise AssertionError(f"Timed out in run_vectors: completed {done}/{total}")
