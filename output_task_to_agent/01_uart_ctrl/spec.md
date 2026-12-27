# Task 01: Industrial Hardened UART Controller (`uart_ctrl`)

## 1. Overview

Implement an industrial **Full-Duplex UART Controller** (`uart_ctrl`) with an **APB4 slave** CSR interface, **16-entry TX and RX FIFOs**, **16× fractional oversampling baud generator**, **3-sample majority-vote glitch filter**, **5/6/7/8-bit data widths**, **Even/Odd/Mark/Space/None parity**, **hardware RTS/CTS flow control**, **line break generation & detection**, and **RX idle timeout interrupt**.

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `uart_ctrl`

```systemverilog
module uart_ctrl (
    input  logic        clk,
    input  logic        rst_n,
    // APB4 Slave
    input  logic        psel,
    input  logic        penable,
    input  logic        pwrite,
    input  logic [7:0]  paddr,
    input  logic [31:0] pwdata,
    input  logic [3:0]  pstrb,
    input  logic [2:0]  pprot,
    output logic        pready,
    output logic [31:0] prdata,
    output logic        pslverr,
    // UART + Hardware Flow Control
    input  logic        rxd,
    output logic        txd,
    input  logic        cts_n,
    output logic        rts_n,
    output logic        irq
);
```

- Async active-low `rst_n`: resets `txd = 1'b1`, `rts_n = 1'b1` (not ready while RX disabled / reset), `irq = 1'b0`, FIFOs empty, CSRs to defaults.
- APB4 slave completes in zero wait-states (`pready = 1'b1`, `pslverr = 1'b0`), respecting `pstrb[3:0]`.
- `irq = |(INT_STAT & INT_EN)`.

---

## 3. Register Map (APB4 CSR)

| Offset | Name | Access | Reset Value | Description |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `CTRL` | RW/WO | `0x0000_0000` | Control, frame format, flow control, break, FIFO clear |
| `0x04` | `BAUD_CFG` | RW | `0x0000_0010` | Fractional 16× baud divider (`INT=1, FRAC=0` -> 16 cycles/bit) |
| `0x08` | `TX_DATA` | WO | `0x0000_0000` | `[7:0]` Push byte to 16-entry TX FIFO (reads `0`) |
| `0x0C` | `RX_DATA` | RO (pop) | `0x0000_0000` | `[7:0]` Pop oldest byte from 16-entry RX FIFO (unused upper bits in 5/6/7-bit mode MUST be `0`) |
| `0x10` | `STATUS` | RO | `0x0000_000A` | `[0]` `TX_FULL`, `[1]` `TX_EMPTY`, `[2]` `RX_FULL`, `[3]` `RX_EMPTY`, `[4]` `TX_BUSY`, `[5]` `RX_BUSY`, `[6]` live `cts_n` |
| `0x14` | `FIFO_LEVEL` | RO | `0x0000_0000` | `[4:0]` `TX_LEVEL` (`0..16`), `[12:8]` `RX_LEVEL` (`0..16`) |
| `0x18` | `WATERMARK` | RW | `0x000C_0104` | `[4:0]` `TX_WM` (reset `4`), `[12:8]` `RX_WM` (reset `1`), `[20:16]` `RTS_THRESH` (reset `12`) |
| `0x1C` | `INT_EN` | RW | `0x0000_0000` | Interrupt enable mask `[7:0]` |
| `0x20` | `INT_STAT` | RO/W1C | `0x0000_0001` | Live `[1:0]` + Sticky W1C `[7:2]` (HW set wins same-cycle W1C race) |
| `0x24` | `RX_TIMEOUT_CFG` | RW | `0x0000_0004` | `[7:0]` `TO_BITS`: RX idle timeout threshold in bit-times (`0` disables timeout) |

### Detailed Bitfields

#### `0x00` — `CTRL` (Reset: `0x0000_0000`)
- `[0]` `TX_EN`, `[1]` `RX_EN`
- `[3:2]` `DATA_BITS`: `2'b00`=8-bit, `2'b01`=7-bit, `2'b10`=6-bit, `2'b11`=5-bit
- `[6:4]` `PARITY_MODE`: `3'b000`=None, `3'b001`=Even, `3'b010`=Odd, `3'b011`=Mark (always `1`), `3'b100`=Space (always `0`)
- `[7]` `STOP_2BIT`: `0`=1 stop bit, `1`=2 stop bits
- `[8]` `LOOPBACK`: `1` = RX receives internal `txd` instead of `rxd`
- `[9]` `AUTO_CTS`: `1` = TX will NOT start a new frame while `cts_n == 1` (in-progress frame finishes cleanly)
- `[10]` `AUTO_RTS`: `1` = `rts_n` automatically driven `0` when `RX_EN && (RX_LEVEL < RTS_THRESH)` and `1` when `!RX_EN || (RX_LEVEL >= RTS_THRESH)`. When `AUTO_RTS == 0`, `rts_n = ~RTS_FORCE`.
- `[11]` `RTS_FORCE`: Manual `rts_n` control when `AUTO_RTS == 0` (`1` -> `rts_n = 0`, `0` -> `rts_n = 1`)
- `[12]` `SEND_BREAK`: When `1` and TX is idle, forces `txd = 1'b0` (line break) and prevents starting new TX frames
- `[13]` `TX_FIFO_CLR` (WO, reads `0`), `[14]` `RX_FIFO_CLR` (WO, reads `0`)

#### `0x04` — `BAUD_CFG` (Reset: `0x0000_0010`)
- `[3:0]` `FRAC`: Fractional part (`0..15`, in 1/16ths of a `clk` cycle per 16× tick)
- `[15:4]` `INT`: Integer `clk` cycles per 16× oversampling tick (`>= 1`; `0` treated as `1`)
- **Exact Bit Duration**: A 4-bit fractional accumulator adds `FRAC` on each 16× tick; whenever it overflows, that 16× tick lasts `INT + 1` cycles instead of `INT` cycles. Over 16 oversampling ticks (1 UART bit), the exact total cycles per bit is **`16 * INT + FRAC`**! (Example: `INT=1, FRAC=5` -> exact `21` cycles/bit; `INT=2, FRAC=3` -> exact `35` cycles/bit.)

#### `0x1C` `INT_EN` & `0x20` `INT_STAT`
- `[0]` `TX_WM_STAT` (RO, live `TX_LEVEL <= TX_WM`)
- `[1]` `RX_WM_STAT` (RO, live `(RX_WM != 0) && (RX_LEVEL >= RX_WM)`)
- `[2]` `RX_OVERRUN` (W1C)
- `[3]` `FRAME_ERR` (W1C): Any stop bit majority-voted `0` (excluding pure Break)
- `[4]` `PARITY_ERR` (W1C): Parity mismatch when `PARITY_MODE != 0`
- `[5]` `NOISE_ERR` (W1C): Set whenever the 3 samples at 16× ticks `7, 8, 9` of ANY RX bit (start/data/parity/stop) are NOT all equal (majority vote still recovers the clean bit!)
- `[6]` `BREAK_ERR` (W1C): Set when a full frame has all data bits `0`, parity bit `0` (if enabled), and stop bit(s) `0`; break frame is **NOT pushed** to RX FIFO (and does NOT set `FRAME_ERR`)!
- `[7]` `RX_TIMEOUT` (W1C): Set when `RX_EN == 1`, `TO_BITS > 0`, `RX_LEVEL > 0`, RX is idle, and `TO_BITS` bit-times (`TO_BITS * 16` oversampling ticks) elapse with neither a new RX byte arriving nor an APB `RX_DATA` pop. Counter resets on any RX byte arrival, `RX_DATA` pop, or `RX_LEVEL == 0`.

---

## 4. RX 16× Oversampling & 3-Sample Majority Vote Rules

- When `RX_EN == 1` and RX is idle, a falling edge (`1 -> 0`) on `rx_line` starts bit reception synced to the 16× tick.
- For every bit (Start, D0..D(W-1), optional Parity, Stop1, optional Stop2), RX counts 16 oversampling ticks `0..15`:
  - Samples `rx_line` at ticks **`7`, `8`, and `9`**.
  - Majority-voted bit: `mv = (s7 & s8) | (s8 & s9) | (s7 & s9)`.
  - Noise detected: `noise = !(s7 == s8 && s8 == s9)`.
  - If Start bit `mv == 1`: false start glitch -> abort immediately back to idle (no error flags, no byte pushed).
  - If `noise == 1` on any bit of a valid frame -> set `INT_STAT.NOISE_ERR = 1` while still decoding using `mv`!
  - On the final stop bit (at tick `10` so RX is ready before the next frame's start bit arrives!):
    - If all data bits `== 0`, parity (if enabled) `== 0`, and all stop bit(s) `== 0`: set `BREAK_ERR = 1` (do NOT push to RX FIFO; wait for `rx_line == 1` before arming for next start bit!).
    - Else: check `PARITY_ERR` & `FRAME_ERR`; push zero-extended byte (`data & ((1<<W)-1)`) to RX FIFO (or drop & set `RX_OVERRUN` if full and not simultaneously popped).

---

## 5. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `uart_ctrl`.
