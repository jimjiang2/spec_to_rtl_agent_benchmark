"""tb2_protocol: 1..8 error sweep, 8-byte contiguous burst, parity-only errors, back-to-back, all-0/all-FF."""

import random
import cocotb
from rs_bfm import RSTestbench, inject_errors, rs_encode


@cocotb.test()
async def test_exact_1_to_8_error_sweep(dut):
    """Verify exact recovery & exact out_err_cnt for every error count nu = 1, 2, 3, 4, 5, 6, 7, 8."""
    tb = RSTestbench(dut)
    await tb.reset()
    rng = random.Random(150201)
    for nu in range(1, 9):
        cw = rs_encode([rng.randint(0, 255) for _ in range(239)])
        positions = rng.sample(range(255), nu)
        errs = {p: rng.randint(1, 255) for p in positions}
        rx = inject_errors(cw, errs)
        got, ec, uc = await tb.decode_codeword(rx, check_latency=True)
        assert uc == 0 and ec == nu and got == cw, f"Failed nu={nu}: ec={ec}, uc={uc}"


@cocotb.test()
async def test_8byte_contiguous_burst_spanning_data_and_parity(dut):
    """8-byte contiguous burst error right across the data/parity boundary (bytes 235..242)."""
    tb = RSTestbench(dut)
    await tb.reset()
    cw = rs_encode([(i * 7 + 0x11) & 0xFF for i in range(239)])
    errs = {235 + k: 0x11 * (k + 1) for k in range(8)}
    rx = inject_errors(cw, errs)
    got, ec, uc = await tb.decode_codeword(rx)
    assert uc == 0 and ec == 8 and got == cw


@cocotb.test()
async def test_parity_region_only_8_errors(dut):
    """8 errors placed strictly inside the 16-byte parity region (bytes 239..254)."""
    tb = RSTestbench(dut)
    await tb.reset()
    cw = rs_encode([(238 - i) & 0xFF for i in range(239)])
    errs = {239 + 2 * k: (0x80 + k * 13) & 0xFF for k in range(8)}
    rx = inject_errors(cw, errs)
    got, ec, uc = await tb.decode_codeword(rx)
    assert uc == 0 and ec == 8 and got == cw


@cocotb.test()
async def test_back_to_back_multi_codeword_streaming(dut):
    """Stream 4 consecutive codewords with 8, 0, 5, 8 errors without resetting between codewords."""
    tb = RSTestbench(dut)
    await tb.reset()
    rng = random.Random(150204)
    for nu in (8, 0, 5, 8):
        cw = rs_encode([rng.randint(0, 255) for _ in range(239)])
        errs = {p: rng.randint(1, 255) for p in rng.sample(range(255), nu)}
        rx = inject_errors(cw, errs)
        got, ec, uc = await tb.decode_codeword(rx)
        assert uc == 0 and ec == nu and got == cw


@cocotb.test()
async def test_all_zero_and_all_ff_codewords_with_8_errors(dut):
    """Test all-0x00 and all-0xFF codewords corrupted at 8 extreme positions including 0 and 254."""
    tb = RSTestbench(dut)
    await tb.reset()
    for fill in (0x00, 0xFF):
        cw = rs_encode([fill] * 239)
        errs = {0: 0x01, 1: 0x02, 64: 0x80, 127: 0x55, 128: 0xAA, 238: 0x1D, 239: 0xE8, 254: 0xFF}
        rx = inject_errors(cw, errs)
        got, ec, uc = await tb.decode_codeword(rx)
        assert uc == 0 and ec == 8 and got == cw
