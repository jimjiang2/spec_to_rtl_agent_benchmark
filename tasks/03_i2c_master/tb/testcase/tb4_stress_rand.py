"""tb4_stress_rand: Randomized multi-slave I2C/SMBus traffic with 7/10-bit, Sr, PEC, stretching, and NACK."""

import random
import cocotb
from i2c_bus_bfm import (
    CTRL_ENABLE,
    INT_DONE,
    INT_NACK,
    INT_PEC_ERR,
    I2CSlaveModel,
    I2CTestbench,
    REG_CMD,
    REG_CTRL,
    REG_INT_STAT,
    REG_PRESCALE,
    REG_RX_DATA,
    REG_TX_DATA,
    crc8_smbus,
    make_cmd,
)


@cocotb.test()
async def test_random_multislave_smbus_pec_and_stretch(dut):
    """25 randomized transactions across 7-bit & 10-bit slaves with PEC, stretching, and NACK injection."""
    tb = I2CTestbench(dut)
    s7a = tb.add_slave(I2CSlaveModel(0x24))
    s7b = tb.add_slave(I2CSlaveModel(0x5A))
    s10 = tb.add_slave(I2CSlaveModel(0x31B, is_10bit=True))
    for s in (s7a, s7b, s10):
        s.pec_mode = True

    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 1)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)
    rng = random.Random(202603)

    for idx in range(25):
        slv = rng.choice([s7a, s7b, s10])
        slv.rx_log.clear()
        slv.stretch_cycles = rng.choice([0, 0, 5, 12])
        slv.corrupt_pec = False
        slv.nack_addr = False
        pec = rng.choice([0, 1])
        rw = rng.choice([0, 1])
        n = rng.randint(1, 6)
        await tb.apb_write(REG_INT_STAT, 0x3F)

        if rng.random() < 0.12:
            # Missing slave NACK injection
            await tb.apb_write(REG_CMD, make_cmd(0x11, length=1, rw=0, gen_stop=1))
            assert await tb.wait_idle() == INT_NACK
            continue

        if rw == 0:
            payload = [rng.randint(0, 255) for _ in range(n)]
            for b in payload:
                await tb.apb_write(REG_TX_DATA, b)
            await tb.apb_write(
                REG_CMD,
                make_cmd(slv.addr, length=n, rw=0, addr_10bit=int(slv.is_10bit), gen_stop=1, pec_en=pec),
            )
            assert await tb.wait_idle() == INT_DONE, f"iter {idx} write failed"
            if pec:
                hdr = (
                    [0xF0 | (((slv.addr >> 8) & 3) << 1), slv.addr & 0xFF]
                    if slv.is_10bit
                    else [(slv.addr << 1) | 0]
                )
                assert slv.rx_log == payload + [crc8_smbus(hdr + payload)]
            else:
                assert slv.rx_log == payload
        else:
            payload = [rng.randint(0, 255) for _ in range(n)]
            slv.tx_queue = list(payload)
            bad_pec = bool(pec and rng.random() < 0.25)
            slv.corrupt_pec = bad_pec
            await tb.apb_write(
                REG_CMD,
                make_cmd(slv.addr, length=n, rw=1, addr_10bit=int(slv.is_10bit), gen_stop=1, pec_en=pec),
            )
            ist = await tb.wait_idle()
            assert ist & INT_DONE, f"iter {idx} read missing DONE"
            assert bool(ist & INT_PEC_ERR) == bad_pec, f"iter {idx} PEC_ERR mismatch: bad={bad_pec} ist=0x{ist:X}"
            got = [await tb.apb_read(REG_RX_DATA) for _ in range(n)]
            assert got == payload


@cocotb.test()
async def test_random_repeated_start_and_external_master_interleave(dut):
    """Interleave external master bursts with Repeated-START write-then-read SMBus PEC sequences."""
    tb = I2CTestbench(dut)
    slv = tb.add_slave(I2CSlaveModel(0x4C))
    slv.pec_mode = True
    await tb.reset()
    await tb.apb_write(REG_PRESCALE, 1)
    await tb.apb_write(REG_CTRL, CTRL_ENABLE)
    rng = random.Random(202633)

    for idx in range(10):
        # Occasional external master burst before our transaction
        if idx % 3 == 0:
            await tb.drive_external_start(hold_cycles=4)
            await tb.drive_external_stop(hold_cycles=4)

        slv.rx_log.clear()
        slv.corrupt_pec = False
        cmd_bytes = [rng.randint(0, 255) for _ in range(rng.randint(1, 2))]
        rd_bytes = [rng.randint(0, 255) for _ in range(rng.randint(1, 4))]

        await tb.apb_write(REG_INT_STAT, 0x3F)
        for b in cmd_bytes:
            await tb.apb_write(REG_TX_DATA, b)
        await tb.apb_write(REG_CMD, make_cmd(0x4C, length=len(cmd_bytes), rw=0, gen_stop=0, pec_en=0))
        assert await tb.wait_idle() == INT_DONE
        assert slv.rx_log == cmd_bytes

        slv.tx_queue = list(rd_bytes)
        await tb.apb_write(REG_INT_STAT, 0x3F)
        await tb.apb_write(REG_CMD, make_cmd(0x4C, length=len(rd_bytes), rw=1, gen_stop=1, pec_en=1))
        ist = await tb.wait_idle()
        assert ist == INT_DONE and not (ist & INT_PEC_ERR)
        assert [await tb.apb_read(REG_RX_DATA) for _ in range(len(rd_bytes))] == rd_bytes
