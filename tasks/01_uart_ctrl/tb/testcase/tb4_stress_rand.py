"""tb4_stress_rand: Constrained-random fractional-baud, multi-width, parity, CTS & noise-injection stress."""

import random
import cocotb
from common.tb_utils import get_seed
from uart_bfm import (
    CTRL_AUTO_CTS,
    CTRL_LOOPBACK,
    CTRL_RX_EN,
    CTRL_STOP_2BIT,
    CTRL_TX_EN,
    INT_NOISE_ERR,
    REG_BAUD_CFG,
    REG_CTRL,
    REG_INT_STAT,
    REG_RX_DATA,
    REG_STATUS,
    REG_TX_DATA,
    STAT_RX_EMPTY,
    STAT_TX_BUSY,
    STAT_TX_EMPTY,
    UARTTestbench,
    baud_cfg,
    bit_cycles_from_cfg,
)


@cocotb.test()
async def test_random_fractional_configs_with_noise_and_cts(dut):
    """6 randomized fractional-baud / 5-8b / parity / stop-bit configs with mid-bit noise & CTS toggling."""
    rng = random.Random(get_seed())
    tb = UARTTestbench(dut)
    await tb.reset()

    for cfg_i in range(6):
        bi = rng.choice([1, 2])
        bf = rng.choice([0, 3, 7, 11, 15])
        bc = bit_cycles_from_cfg(bi, bf)
        wcode_i = rng.randint(0, 3)
        nbits = 8 - wcode_i
        mask = (1 << nbits) - 1
        pmode = rng.randint(0, 4)
        stop2 = rng.choice([False, True])

        await tb.apb_write(REG_CTRL, 0)
        await tb.apb_write(REG_INT_STAT, 0xFC)
        await tb.apb_write(REG_BAUD_CFG, baud_cfg(bi, bf))
        ctrl = CTRL_TX_EN | CTRL_RX_EN | CTRL_AUTO_CTS | (wcode_i << 2) | (pmode << 4) | (CTRL_STOP_2BIT if stop2 else 0)
        await tb.apb_write(REG_CTRL, ctrl)

        for k in range(6):
            tx_v = rng.randint(0, 255) & mask
            rx_v = rng.randint(0, 255) & mask
            # Toggle cts_n briefly before releasing
            dut.cts_n.value = 1
            await tb.apb_write(REG_TX_DATA, tx_v)
            for _ in range(rng.randint(2, 8)):
                await tb.step_cycle()
            dut.cts_n.value = 0
            got_tx = await tb.capture_tx_frame(bit_cyc=bc, data_bits=nbits, pmode=pmode, stop_2bit=stop2)
            assert got_tx == tx_v, f"cfg[{cfg_i}][{k}] TX mismatch"

            # Inject 1-tick noise spike on 30% of RX bytes -> majority vote must STILL recover rx_v cleanly!
            noise_bit = rng.randint(0, nbits - 1) if (rng.random() < 0.30) else None
            await tb.drive_rx_frame(rx_v, bit_cyc=bc, data_bits=nbits, pmode=pmode, stop_2bit=stop2, noise_on_data_bit=noise_bit)
            for _ in range(bc):
                await tb.step_cycle()
            got_rx = await tb.apb_read(REG_RX_DATA)
            assert got_rx == rx_v, f"cfg[{cfg_i}][{k}] RX mismatch (noise_bit={noise_bit})"
            assert ((await tb.apb_read(REG_INT_STAT)) & 0x5C) == 0  # No overrun/frame/parity/break err


@cocotb.test()
async def test_random_loopback_fractional_burst(dut):
    """Stream 32 random 7-bit Odd-parity bytes at fractional baud (23 cycles/bit) through loopback."""
    rng = random.Random(get_seed() + 99)
    tb = UARTTestbench(dut)
    await tb.reset()
    await tb.apb_write(REG_BAUD_CFG, baud_cfg(1, 7))  # 23 cycles/bit
    await tb.apb_write(REG_CTRL, CTRL_TX_EN | CTRL_RX_EN | CTRL_LOOPBACK | (1 << 2) | (2 << 4))

    expected = [rng.randint(0, 127) for _ in range(32)]
    sent = 0
    recvd = []
    for _ in range(32 * 400):
        st = await tb.apb_read(REG_STATUS)
        if sent < 32 and not (st & 1):
            await tb.apb_write(REG_TX_DATA, expected[sent])
            sent += 1
        if not (st & STAT_RX_EMPTY):
            recvd.append(await tb.apb_read(REG_RX_DATA))
        if sent == 32 and len(recvd) == 32:
            break
        await tb.step_cycle()

    assert recvd == expected, f"Fractional loopback stream mismatch: got {len(recvd)}/32"
    assert ((await tb.apb_read(REG_INT_STAT)) & 0x7C) == 0
