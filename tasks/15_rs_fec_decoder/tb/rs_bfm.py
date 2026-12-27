"""Single-coroutine RS(255,239) GF(2^8) Testbench & Independent Python Systematic Encoder."""

from cocotb.triggers import Timer
from common.tb_utils import safe_int

# Build GF(2^8) tables with primitive polynomial x^8 + x^4 + x^3 + x^2 + 1 = 0x11D
_GF_EXP = [0] * 512
_GF_LOG = [0] * 256
_x = 1
for _i in range(255):
    _GF_EXP[_i] = _x
    _GF_LOG[_x] = _i
    _x <<= 1
    if _x & 0x100:
        _x ^= 0x11D
for _i in range(255, 512):
    _GF_EXP[_i] = _GF_EXP[_i - 255]


def gf_mul(a: int, b: int) -> int:
    if a == 0 or b == 0:
        return 0
    return _GF_EXP[_GF_LOG[a] + _GF_LOG[b]]


def _build_generator() -> list[int]:
    """g(x) = prod_{j=0..15} (x + alpha^j), highest-degree first [1, g15, ..., g0]."""
    g = [1]
    for j in range(16):
        root = _GF_EXP[j]
        nxt = [0] * (len(g) + 1)
        for i, c in enumerate(g):
            nxt[i] ^= c
            nxt[i + 1] ^= gf_mul(c, root)
        g = nxt
    return g


GEN_POLY = _build_generator()  # length 17, GEN_POLY[0] == 1


def rs_syndromes(cw: list[int]) -> list[int]:
    """Evaluate R(alpha^j) for j=0..15 via Horner's method (highest degree first)."""
    syns = [0] * 16
    for b in cw:
        for j in range(16):
            syns[j] = gf_mul(syns[j], _GF_EXP[j]) ^ (b & 0xFF)
    return syns


def rs_encode(msg239: list[int]) -> list[int]:
    """Systematic RS(255,239) encoder: returns 255-byte codeword [msg239..., parity16...]."""
    assert len(msg239) == 239
    rem = [0] * 16
    for b in msg239:
        fb = (b & 0xFF) ^ rem[0]
        rem = rem[1:] + [0]
        if fb != 0:
            for i in range(16):
                rem[i] ^= gf_mul(fb, GEN_POLY[i + 1])
    cw = [b & 0xFF for b in msg239] + rem
    assert all(s == 0 for s in rs_syndromes(cw)), "Internal RS encoder sanity check failed!"
    return cw


def inject_errors(cw: list[int], errors: dict[int, int]) -> list[int]:
    """Return corrupted copy of cw with cw[pos] ^= err_val (err_val in 1..255)."""
    out = list(cw)
    for pos, val in errors.items():
        assert 0 <= pos < 255 and 1 <= val <= 255
        out[pos] ^= val
    return out


class RSTestbench:
    """Single-coroutine RS(255,239) streaming testbench with stability & latency checks."""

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
        self.dut.in_data.value = 0
        self.dut.in_last.value = 0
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

    async def decode_codeword(
        self,
        rx_cw: list[int],
        *,
        in_valid_pat=None,
        out_ready_pat=None,
        check_latency: bool = False,
    ) -> tuple[list[int], int, int]:
        """Feed one 255-byte codeword and collect the 255-byte decoded output + (err_cnt, uncorr)."""
        assert len(rx_cw) == 255
        in_idx = 0
        out_bytes: list[int] = []
        latched_meta = None
        t_start = self.cycle
        iv_i = 0
        or_i = 0

        for _ in range(4000):
            if in_idx < 255:
                iv = in_valid_pat[iv_i % len(in_valid_pat)] if in_valid_pat else 1
                iv_i += 1
                self.dut.in_valid.value = iv
                self.dut.in_data.value = rx_cw[in_idx]
                self.dut.in_last.value = 1 if in_idx == 254 else 0
            else:
                iv = 0
                self.dut.in_valid.value = 0
                self.dut.in_last.value = 0

            o_rdy = out_ready_pat[or_i % len(out_ready_pat)] if out_ready_pat else 1
            or_i += 1
            self.dut.out_ready.value = o_rdy

            self.dut.clk.value = 0
            await Timer(self.half_ns, units="ns")

            in_rdy = safe_int(self.dut.in_ready)
            out_v = safe_int(self.dut.out_valid)
            o_dat = safe_int(self.dut.out_data) if out_v else 0
            o_lst = safe_int(self.dut.out_last) if out_v else 0
            o_ec = safe_int(self.dut.out_err_cnt) if out_v else 0
            o_uc = safe_int(self.dut.out_uncorr) if out_v else 0

            if self.check_stability:
                if self._prev_stalled is not None:
                    if not out_v or (o_dat, o_lst, o_ec, o_uc) != self._prev_stalled:
                        self.stability_errors.append(
                            f"cycle {self.cycle}: out changed while !out_ready!"
                        )
                if out_v and not o_rdy:
                    self._prev_stalled = (o_dat, o_lst, o_ec, o_uc)
                else:
                    self._prev_stalled = None

            self.dut.clk.value = 1
            await Timer(self.half_ns, units="ns")
            self.cycle += 1

            if iv and in_rdy:
                in_idx += 1

            if out_v and o_rdy:
                if latched_meta is None:
                    latched_meta = (o_ec, o_uc)
                else:
                    assert (o_ec, o_uc) == latched_meta, (
                        f"out_err_cnt/out_uncorr changed mid-codeword! first={latched_meta}, now={(o_ec, o_uc)}"
                    )
                exp_last = 1 if len(out_bytes) == 254 else 0
                assert o_lst == exp_last, f"out_last={o_lst} != exp {exp_last} at byte {len(out_bytes)}"
                out_bytes.append(o_dat)
                if len(out_bytes) == 255:
                    self.dut.in_valid.value = 0
                    self.dut.out_ready.value = 1
                    assert not self.stability_errors, f"Stability errors: {self.stability_errors[:5]}"
                    elapsed = self.cycle - t_start
                    if check_latency:
                        assert elapsed <= 1500, f"RS decode latency too high: {elapsed} cycles (> 1500)"
                    return out_bytes, latched_meta[0], latched_meta[1]

        raise AssertionError(f"Timed out decoding RS codeword (in={in_idx}/255, out={len(out_bytes)}/255)")
