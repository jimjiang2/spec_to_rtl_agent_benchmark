"""tb3_corner_error: Multi-master bus-busy snoop, 9-SCL stuck-SDA recovery, NACK/stretch timeout, arb lost, reset."""

import cocotb
from common.tb_utils import safe_int
from i2c_bus_bfm import (
    CTRL_BUS_CLEAR,
    CTRL_ENABLE,
    INT_ARB_LOST,
    INT_CLEAR_FAIL,
    INT_DONE,
    INT_NACK,
    INT_TIMEOUT,
    I2CSlaveModel,
    I2CTestbench,
    REG_CMD,
    REG_CTRL,
    REG_INT_EN,
    REG_INT_STAT,
    REG_PRESCALE,
    REG_STATUS,
    REG_STRETCH_TO,
    REG_TX_DATA,
    STAT_BUSY,
    STAT_BUS_BUSY,
    make_cmd,
)


@cocotb.test()
async def test_external_multimaster_bus_busy_snooping_and_deferred_start(dut):
    """External master issues START -> DUT sets BUS_BUSY & defers its own START until external STOP!"""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x55))
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # External master takes the bus
    await tb.drive_external_start()
    st = await tb.apb_read(REG_STATUS)
    assert st & STAT_BUS_BUSY, "DUT failed to snoop external START -> BUS_BUSY=1"

    # Software launches a write while bus is busy -> DUT MUST stay off the bus (oen==1) and wait!
    await tb.apb_write(REG_TX_DATA, 0x6D)
    await tb.apb_write(REG_CMD, make_cmd(0x55, length=1, rw=0, gen_stop=1))
    for _ in range(30):
        await tb.step_cycle()
        assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1, (
            "DUT barged onto bus while external master owned it!"
        )
    assert (await tb.apb_read(REG_STATUS)) & STAT_BUSY

    # External master finishes with STOP -> DUT automatically wakes up and completes its write!
    await tb.drive_external_stop()
    ist = await tb.wait_idle()
    assert ist == INT_DONE
    assert slv.rx_log == [0x6D], f"Deferred START write failed: {slv.rx_log}"
    assert ((await tb.apb_read(REG_STATUS)) & STAT_BUS_BUSY) == 0


@cocotb.test()
async def test_9scl_stuck_sda_bus_recovery_pass_and_fail(dut):
    """Test hardware 9-SCL BUS_CLEAR both when slave releases SDA at pulse 5 AND when SDA stays stuck (CLEAR_FAIL)."""
    tb = I2CTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_INT_EN, INT_DONE | INT_CLEAR_FAIL)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # Case 1: Slave holds SDA low for 5 SCL pulses, then releases -> recovery succeeds with STOP + DONE!
    tb.stuck_sda_clocks_left = 5
    await tb.step_cycle()
    await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_BUS_CLEAR)
    ist = await tb.wait_idle()
    assert ist == INT_DONE and not (ist & INT_CLEAR_FAIL), f"Expected clean BUS_CLEAR recovery, ist=0x{ist:X}"
    assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1

    # Case 2: SDA permanently shorted to GND -> 9 SCL pulses exhaust -> CLEAR_FAIL set, DONE NOT set!
    await tb.apb_write(REG_INT_STAT, 0x3F)
    tb.stuck_sda_clocks_left = -1
    await tb.step_cycle()
    await tb.apb_write(REG_CTRL, CTRL_ENABLE | CTRL_BUS_CLEAR)
    ist = await tb.wait_idle()
    assert (ist & INT_CLEAR_FAIL) != 0, f"Expected CLEAR_FAIL when SDA stays stuck, ist=0x{ist:X}"
    assert (ist & INT_DONE) == 0, "Failed BUS_CLEAR must NOT set DONE"
    assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1
    assert safe_int(dut.irq) == 1
    tb.stuck_sda_clocks_left = 0


@cocotb.test()
async def test_nack_auto_stop_and_clock_stretch_timeout(dut):
    """Address NACK + data NACK auto-STOP, healthy clock stretching, and stretch timeout abort."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x60))
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # Unmapped slave address -> NACK + auto STOP
    await tb.apb_write(REG_CMD, make_cmd(0x77, length=0, rw=0, gen_stop=1))
    ist = await tb.wait_idle()
    assert ist == INT_NACK
    assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1

    # Healthy stretching (15 cycles < timeout 100)
    slv.stretch_cycles = 15
    await tb.apb_write(REG_STRETCH_TO, 100)
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_TX_DATA, 0x42)
    await tb.apb_write(REG_CMD, make_cmd(0x60, length=1, rw=0, gen_stop=1))
    assert await tb.wait_idle() == INT_DONE
    assert slv.rx_log == [0x42]

    # Excessive stretching (200 cycles > timeout 30) -> TIMEOUT abort
    slv.stretch_cycles = 200
    await tb.apb_write(REG_STRETCH_TO, 30)
    await tb.apb_write(REG_INT_STAT, 0x3F)
    await tb.apb_write(REG_TX_DATA, 0x99)
    await tb.apb_write(REG_CMD, make_cmd(0x60, length=1, rw=0, gen_stop=1))
    ist = await tb.wait_idle()
    assert ist == INT_TIMEOUT
    assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1


@cocotb.test()
async def test_multimaster_arbitration_lost(dut):
    """External master pulls SDA low when DUT transmits a '1' bit -> ARB_LOST, immediate bus release, BUS_BUSY=1."""
    tb = I2CTestbench(dut)
    tb.add_slave(I2CSlaveModel(0x7F))
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 3)
    await tb.apb_write(REG_INT_EN, INT_ARB_LOST)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)

    # Pull SDA low on 2nd SCL rise while DUT sends 0x7F (all 1s)
    tb.arb_pull_on_rise_num = 2
    await tb.apb_write(REG_CMD, make_cmd(0x7F, length=0, rw=0, gen_stop=1))
    ist = await tb.wait_idle()
    assert ist == INT_ARB_LOST, f"Expected ARB_LOST, got ist=0x{ist:X}"
    assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1
    assert safe_int(dut.irq) == 1
    assert (await tb.apb_read(REG_STATUS)) & STAT_BUS_BUSY
    # Release external bus cleanly
    await tb.drive_external_stop()


@cocotb.test()
async def test_mid_transaction_async_reset(dut):
    """Assert async reset mid-byte and verify clean recovery."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x22))
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 3)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)
    await tb.apb_write(REG_TX_DATA, 0xAA)
    await tb.apb_write(REG_CMD, make_cmd(0x22, length=1, rw=0, gen_stop=1))
    for _ in range(30):
        await tb.step_cycle()

    dut.rst_n.value = 0
    await tb.step_cycle()
    assert safe_int(dut.scl_oen) == 1 and safe_int(dut.sda_oen) == 1 and safe_int(dut.irq) == 0

    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 2)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)
    await tb.apb_write(REG_TX_DATA, 0x5C)
    await tb.apb_write(REG_CMD, make_cmd(0x22, length=1, rw=0, gen_stop=1))
    assert await tb.wait_idle() == INT_DONE
    assert slv.rx_log == [0x5C]
