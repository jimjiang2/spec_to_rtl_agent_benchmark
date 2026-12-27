"""tb1_smoke: Reset NOP state, single W/R ACT+CAS sequence, open-page row hit, partial WSTRB."""

import cocotb
from common.tb_utils import safe_int
from ddr_bfm import CMD_ACT, CMD_NOP, CMD_PRE, DDRTestbench


@cocotb.test()
async def test_reset_nop_state(dut):
    """Under async reset, ddr_cmd must be NOP and rsp_valid/req_ready must be 0."""
    tb = DDRTestbench(dut)
    tb.check_enabled = False
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.ddr_cmd) == CMD_NOP
    assert safe_int(dut.rsp_valid) == 0
    assert safe_int(dut.req_ready) == 0


@cocotb.test()
async def test_single_write_and_read(dut):
    """Single write followed by single read to same row/bank/col."""
    tb = DDRTestbench(dut)
    await tb.reset()
    tb.enqueue_write(req_id=3, row=5, bank=1, col=0x10, data=0xDEAD_BEEF)
    await tb.wait_responses(1)
    assert tb.rsp_log[0][1:] == (3, 1, 0)

    tb.enqueue_read(req_id=7, row=5, bank=1, col=0x10)
    await tb.wait_responses(2)
    assert tb.rsp_log[1][1:] == (7, 0, 0xDEAD_BEEF)
    tb.assert_clean()


@cocotb.test()
async def test_open_page_row_hit_no_redundant_pre_act(dut):
    """4 consecutive writes to same open row must incur ONLY 1 ACT and 0 PRE!"""
    tb = DDRTestbench(dut)
    await tb.reset()
    for c in range(4):
        tb.enqueue_write(req_id=c, row=2, bank=0, col=c, data=0x1111_0000 + c)
    await tb.wait_responses(4)
    assert tb.cmd_counts[CMD_ACT] == 1, f"Expected 1 ACT for open-page hits, got {tb.cmd_counts[CMD_ACT]}"
    assert tb.cmd_counts[CMD_PRE] == 0, f"Expected 0 PRE for open-page hits, got {tb.cmd_counts[CMD_PRE]}"
    tb.assert_clean()


@cocotb.test()
async def test_partial_wstrb_byte_masking(dut):
    """Verify partial req_wstrb updates only enabled byte lanes."""
    tb = DDRTestbench(dut)
    await tb.reset()
    tb.enqueue_write(req_id=1, row=1, bank=2, col=8, data=0x11223344, strb=0xF)
    tb.enqueue_write(req_id=2, row=1, bank=2, col=8, data=0xAA00BB00, strb=0xA)
    tb.enqueue_read(req_id=3, row=1, bank=2, col=8)
    await tb.wait_responses(3)
    assert tb.rsp_log[2][1:] == (3, 0, 0xAA22BB44)
    tb.assert_clean()
