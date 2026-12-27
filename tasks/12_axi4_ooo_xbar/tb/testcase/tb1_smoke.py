"""tb1_smoke: Reset outputs, 4x4 all-pairs single R/W, multi-beat INCR burst, unmapped DECERR W/R."""

import cocotb
from common.tb_utils import safe_int
from xbar_bfm import RESP_DECERR, RESP_OKAY, XbarTestbench


@cocotb.test()
async def test_reset_outputs(dut):
    """During async reset, all crossbar valid/ready outputs must be 0."""
    tb = XbarTestbench(dut)
    tb.check_stability = False
    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.m_awready) == 0
    assert safe_int(dut.m_wready) == 0
    assert safe_int(dut.m_bvalid) == 0
    assert safe_int(dut.m_arready) == 0
    assert safe_int(dut.m_rvalid) == 0
    assert safe_int(dut.s_awvalid) == 0
    assert safe_int(dut.s_wvalid) == 0
    assert safe_int(dut.s_arvalid) == 0


@cocotb.test()
async def test_all_4x4_master_slave_pairs(dut):
    """Every master M0..M3 writes and reads back every slave S0..S3."""
    tb = XbarTestbench(dut)
    await tb.reset()
    for m in range(4):
        for s in range(4):
            addr = (s << 16) + 0x0100 + m * 16
            val = 0xAA00_0000 | (m << 8) | s
            tb.masters[m].enqueue_write(awid=(m * 3 + s) & 0xF, addr=addr, data_list=[val])
            for _ in range(40):
                await tb.step_cycle()
                if len(tb.masters[m].b_log) == (s + 1):
                    break
            assert len(tb.masters[m].b_log) == (s + 1)
            _, bid, bresp = tb.masters[m].b_log[-1]
            assert bid == ((m * 3 + s) & 0xF) and bresp == RESP_OKAY

            tb.masters[m].enqueue_read(arid=(m * 2 + s) & 0xF, addr=addr, nbeats=1)
            for _ in range(40):
                await tb.step_cycle()
                if len(tb.masters[m].r_completed) == (s + 1):
                    break
            _, rid, beats = tb.masters[m].r_completed[-1]
            assert rid == ((m * 2 + s) & 0xF) and beats == [(val, RESP_OKAY)]
    tb.assert_clean()


@cocotb.test()
async def test_multibeat_incr_burst(dut):
    """8-beat INCR write & read burst through Slave 2."""
    tb = XbarTestbench(dut)
    await tb.reset()
    vals = [0x1111_0000 + i for i in range(8)]
    tb.masters[2].enqueue_write(awid=0xB, addr=0x0002_0400, data_list=vals)
    for _ in range(60):
        await tb.step_cycle()
        if tb.masters[2].b_log:
            break
    assert tb.masters[2].b_log[0][1:] == (0xB, RESP_OKAY)

    tb.masters[1].enqueue_read(arid=0xD, addr=0x0002_0400, nbeats=8)
    for _ in range(60):
        await tb.step_cycle()
        if tb.masters[1].r_completed:
            break
    _, rid, beats = tb.masters[1].r_completed[0]
    assert rid == 0xD and beats == [(v, RESP_OKAY) for v in vals]
    tb.assert_clean()


@cocotb.test()
async def test_unmapped_decerr_write_and_read(dut):
    """Unmapped address (>= 0x0004_0000) returns DECERR without touching any slave."""
    tb = XbarTestbench(dut)
    await tb.reset()
    tb.masters[0].enqueue_write(awid=5, addr=0x0004_0010, data_list=[0x1, 0x2, 0x3, 0x4])
    tb.masters[3].enqueue_read(arid=9, addr=0x0007_0020, nbeats=3)
    for _ in range(40):
        await tb.step_cycle()
        if tb.masters[0].b_log and tb.masters[3].r_completed:
            break
    assert tb.masters[0].b_log[0][1:] == (5, RESP_DECERR)
    assert tb.masters[3].r_completed[0][1:] == (9, [(0, RESP_DECERR)] * 3)
    for sp in tb.slaves:
        assert sp.aw_count == 0 and sp.ar_count == 0, f"Slave {sp.slave_idx} accessed on unmapped addr!"
    tb.assert_clean()
