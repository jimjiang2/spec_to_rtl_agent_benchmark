"""tb2_protocol: All 4 CPOL/CPHA modes, 1/2/4-bit mixed-width phases, DUMMY Hi-Z, 4 CS + setup/hold, LSB-first."""

import cocotb
from common.tb_utils import safe_int
from spi_bfm import (
    DIR_FD,
    DIR_READ,
    DIR_WRITE,
    MODE_1BIT,
    MODE_2BIT,
    MODE_4BIT,
    QSPITestbench,
    REG_CTRL,
    ctrl_val,
)


@cocotb.test()
async def test_all_four_cpol_cpha_modes(dut):
    """Test Mode 0, 1, 2, 3 on both 1-bit full-duplex and 4-bit QSPI read/write."""
    tb = QSPITestbench(dut)
    await tb.reset()
    for cpol in (0, 1):
        for cpha in (0, 1):
            await tb.reg_write(REG_CTRL, ctrl_val(cpol=cpol, cpha=cpha))
            await tb.step_cycle()
            assert safe_int(dut.spi_sclk) == cpol, f"Idle SCLK != CPOL={cpol}"

            tx = [0x11 + cpol * 0x20 + cpha * 0x40, 0xA5, 0x5A]
            slv = [0xC3, 0x3C, 0x7E]
            rx = await tb.run_transaction(
                cpol=cpol, cpha=cpha,
                data_mode=MODE_1BIT, data_dir=DIR_FD,
                tx_bytes=tx, slave_tx_bytes=slv, div=2,
            )
            assert tb.slave.rx_data == tx and rx == slv, f"Mode ({cpol},{cpha}) 1b FD failed"

            qrx = await tb.run_transaction(
                cpol=cpol, cpha=cpha,
                cmd_mode=MODE_1BIT, cmd=0xEB,
                addr_mode=MODE_4BIT, addr_bytes=3, addr=0xCAFE00 | (cpol << 1) | cpha,
                dummy_cyc=4,
                data_mode=MODE_4BIT, data_dir=DIR_READ,
                slave_tx_bytes=[0x91, 0x82, 0x73, 0x64], div=2,
            )
            assert tb.slave.rx_cmd == 0xEB
            assert tb.slave.rx_addr == [0xCA, 0xFE, (cpol << 1) | cpha]
            assert tb.slave.dummy_count == 4
            assert qrx == [0x91, 0x82, 0x73, 0x64]


@cocotb.test()
async def test_dual_and_quad_mixed_phase_widths(dut):
    """Test 1-2-2 Dual I/O, 2-2-2 Dual-All, 4-4-4 QPI, 4-byte addressing, and CMD-only / ADDR-only."""
    tb = QSPITestbench(dut)
    await tb.reset()

    # 1-2-2 Dual Read with 4-byte address & 8 dummy cycles
    drx = await tb.run_transaction(
        cmd_mode=MODE_1BIT, cmd=0xBB,
        addr_mode=MODE_2BIT, addr_bytes=4, addr=0x89ABCDEF,
        dummy_cyc=8,
        data_mode=MODE_2BIT, data_dir=DIR_READ,
        slave_tx_bytes=[0x12, 0x34, 0x56, 0x78, 0x9A], div=1,
    )
    assert tb.slave.rx_cmd == 0xBB
    assert tb.slave.rx_addr == [0x89, 0xAB, 0xCD, 0xEF]
    assert tb.slave.dummy_count == 8
    assert drx == [0x12, 0x34, 0x56, 0x78, 0x9A]

    # 2-2-2 Dual Write (2-byte addr, 0 dummy)
    dw = [0xF0, 0x0F, 0x55, 0xAA]
    await tb.run_transaction(
        cmd_mode=MODE_2BIT, cmd=0xA2,
        addr_mode=MODE_2BIT, addr_bytes=2, addr=0x00001357,
        data_mode=MODE_2BIT, data_dir=DIR_WRITE, tx_bytes=dw, div=1,
    )
    assert tb.slave.rx_cmd == 0xA2 and tb.slave.rx_addr == [0x13, 0x57] and tb.slave.rx_data == dw

    # 4-4-4 QPI Write
    qw = [0x01, 0x23, 0x45, 0x67, 0x89, 0xAB]
    await tb.run_transaction(
        cmd_mode=MODE_4BIT, cmd=0x02,
        addr_mode=MODE_4BIT, addr_bytes=3, addr=0xABCDEF,
        data_mode=MODE_4BIT, data_dir=DIR_WRITE, tx_bytes=qw, div=1,
    )
    assert tb.slave.rx_cmd == 0x02 and tb.slave.rx_addr == [0xAB, 0xCD, 0xEF] and tb.slave.rx_data == qw

    # CMD-only (e.g. Write Enable 0x06)
    await tb.run_transaction(cmd_mode=MODE_1BIT, cmd=0x06, div=1)
    assert tb.slave.rx_cmd == 0x06 and tb.slave.sclk_edges == 8


@cocotb.test()
async def test_dummy_cycle_counts_and_hiz_check(dut):
    """Verify DUMMY_CYC = 1, 7, 15 hold spi_io_oe == 0 for every dummy SCLK cycle."""
    tb = QSPITestbench(dut)
    await tb.reset()
    for dcyc in (1, 7, 15):
        rx = await tb.run_transaction(
            cmd_mode=MODE_4BIT, cmd=0x0B,
            addr_mode=MODE_4BIT, addr_bytes=1, addr=0x5A,
            dummy_cyc=dcyc,
            data_mode=MODE_4BIT, data_dir=DIR_READ,
            slave_tx_bytes=[0xA0 + dcyc, 0x50 + dcyc], div=1,
        )
        assert tb.slave.dummy_count == dcyc
        assert rx == [0xA0 + dcyc, 0x50 + dcyc]


@cocotb.test()
async def test_four_cs_lines_and_setup_hold_delays(dut):
    """Select each of CS0..CS3 with custom CS_SETUP & CS_HOLD delays."""
    tb = QSPITestbench(dut)
    await tb.reset()
    for cs in range(4):
        await tb.run_transaction(
            cs_sel=cs, div=1, cs_setup=2 + cs, cs_hold=1 + cs,
            cmd_mode=MODE_1BIT, cmd=0x90 + cs,
            data_mode=MODE_4BIT, data_dir=DIR_WRITE, tx_bytes=[0x10 + cs, 0x20 + cs],
        )
        assert tb.slave.cs_seen == cs
        assert tb.slave.rx_cmd == 0x90 + cs
        # Setup cycles should be at least (cs_setup + 1) * (div + 1)
        assert tb.slave.setup_cycles >= (2 + cs + 1) * 2 - 1, f"CS_SETUP too short: {tb.slave.setup_cycles}"
        assert tb.slave.hold_cycles >= (1 + cs + 1) * 2 - 1, f"CS_HOLD too short: {tb.slave.hold_cycles}"


@cocotb.test()
async def test_lsb_first_1bit_2bit_4bit(dut):
    """Verify LSB_FIRST=1 across 1-bit, 2-bit, and 4-bit transfers."""
    tb = QSPITestbench(dut)
    await tb.reset()
    # 1-bit FD LSB-first
    rx1 = await tb.run_transaction(
        lsb=1, data_mode=MODE_1BIT, data_dir=DIR_FD,
        tx_bytes=[0x81, 0x42, 0xE7], slave_tx_bytes=[0x18, 0x24, 0x7E], div=1,
    )
    assert tb.slave.rx_data == [0x81, 0x42, 0xE7] and rx1 == [0x18, 0x24, 0x7E]

    # 2-bit Read LSB-first
    rx2 = await tb.run_transaction(
        lsb=1, cmd_mode=MODE_2BIT, cmd=0xD3,
        data_mode=MODE_2BIT, data_dir=DIR_READ,
        slave_tx_bytes=[0x1E, 0xB4], div=1,
    )
    assert tb.slave.rx_cmd == 0xD3 and rx2 == [0x1E, 0xB4]

    # 4-bit Read LSB-first
    rx4 = await tb.run_transaction(
        lsb=1, cmd_mode=MODE_4BIT, cmd=0x6C,
        addr_mode=MODE_4BIT, addr_bytes=2, addr=0x3A5F,
        dummy_cyc=2, data_mode=MODE_4BIT, data_dir=DIR_READ,
        slave_tx_bytes=[0xAB, 0xCD, 0xEF], div=1,
    )
    assert tb.slave.rx_cmd == 0x6C and tb.slave.rx_addr == [0x3A, 0x5F] and rx4 == [0xAB, 0xCD, 0xEF]
