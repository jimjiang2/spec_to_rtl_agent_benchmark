"""tb1_smoke: Reset outputs, 0-error passthrough, 1-error boundary positions (0 & 254), 2-error correction."""

import cocotb
from common.tb_utils import safe_int
from rs_bfm import RSTestbench, inject_errors, rs_encode


@cocotb.test()
async def test_reset_outputs(dut):
    """During async reset, in_ready and out_valid must be 0."""
    tb = RSTestbench(dut)
    tb.check_stability = False
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.in_ready) == 0
    assert safe_int(dut.out_valid) == 0


@cocotb.test()
async def test_zero_error_passthrough(dut):
    """Error-free RS(255,239) codeword passes through cleanly with err_cnt=0, uncorr=0."""
    tb = RSTestbench(dut)
    await tb.reset()
    cw = rs_encode([(i * 17 + 3) & 0xFF for i in range(239)])
    got, ec, uc = await tb.decode_codeword(cw, check_latency=True)
    assert uc == 0 and ec == 0 and got == cw


@cocotb.test()
async def test_single_error_boundary_positions(dut):
    """Correct 1-byte error at very first byte (pos=0, x^254) and very last parity byte (pos=254, x^0)."""
    tb = RSTestbench(dut)
    await tb.reset()
    cw = rs_encode([(i * 31 + 0x5A) & 0xFF for i in range(239)])
    for pos, val in [(0, 0xA5), (254, 0x3C), (127, 0xFF)]:
        rx = inject_errors(cw, {pos: val})
        got, ec, uc = await tb.decode_codeword(rx, check_latency=True)
        assert uc == 0 and ec == 1 and got == cw, f"Failed 1-err at pos={pos}: ec={ec}, uc={uc}"


@cocotb.test()
async def test_two_byte_error_correction(dut):
    """Correct 2 simultaneous byte errors."""
    tb = RSTestbench(dut)
    await tb.reset()
    cw = rs_encode([(i ^ 0xA3) & 0xFF for i in range(239)])
    rx = inject_errors(cw, {12: 0x77, 240: 0x91})
    got, ec, uc = await tb.decode_codeword(rx, check_latency=True)
    assert uc == 0 and ec == 2 and got == cw
