# Task 02: Industrial Quad-SPI (QSPI) Master Controller (`spi_master`)

## 1. Overview

Implement an industrial **Single / Dual / Quad-SPI (QSPI) Master Controller** (`spi_master`) featuring a structured **4-phase command sequencer (`CMD` → `ADDR` → `DUMMY` → `DATA`)**, independent per-phase bus width (`1-bit` / `2-bit` / `4-bit`), all four `(CPOL, CPHA)` SPI modes, 4 chip selects with programmable CS setup/hold delays, 16-byte TX/RX FIFOs, transaction `ABORT`, and **live SCLK clock-gating backpressure** (pausing `spi_sclk` at `CPOL` while keeping `spi_cs_n` asserted whenever TX FIFO runs empty or RX FIFO fills up during bursts longer than 16 bytes).

```text
                 +---------------------------------------------------------+
   Sync Reg Bus  |                       spi_master                        |
  -------------->|  CSR Bank + INT Logic                                   |---> irq
  reg_valid/wr   |    |                              ^                     |---> spi_sclk
  reg_addr/wdat  |    v                              |                     |---> spi_cs_n[3:0]
  <--------------| [16x8b TX FIFO]              [16x8b RX FIFO]            |---> spi_io_o[3:0]
  reg_ready/rdat |    |                              ^                     |---> spi_io_oe[3:0]
                 |    +--> [4-Phase QSPI Sequencer & Live Clock-Gater] <---|<--- spi_io_i[3:0]
                 +---------------------------------------------------------+
```

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `spi_master` (no required parameters).

| Port Name | Direction | Width | Clock Domain | Reset / Idle Value & Description |
| :--- | :---: | :---: | :---: | :--- |
| `clk` | `input` | 1 | `clk` | System clock (rising-edge triggered) |
| `rst_n` | `input` | 1 | async | Asynchronous active-low reset |
| `reg_valid` | `input` | 1 | `clk` | Register access request valid |
| `reg_ready` | `output` | 1 | `clk` | Register ready (always `1'b1`, single-cycle completion) |
| `reg_write` | `input` | 1 | `clk` | `1` = write, `0` = read |
| `reg_addr` | `input` | 8 | `clk` | Byte offset of target register |
| `reg_wdata` | `input` | 32 | `clk` | Write data |
| `reg_rdata` | `output` | 32 | `clk` | Read data (combinationally valid when `reg_valid && !reg_write`) |
| `spi_sclk` | `output` | 1 | `clk` | SPI serial clock (reset `1'b0`; idle & stalled value equals `CTRL.CPOL`) |
| `spi_cs_n` | `output` | 4 | `clk` | 4 active-low chip selects (reset & idle `4'hF`) |
| `spi_io_o` | `output` | 4 | `clk` | 4-bit QSPI pad output data (reset `4'h0`) |
| `spi_io_oe` | `output` | 4 | `clk` | 4-bit active-high pad output enables (reset & idle `4'h0`) |
| `spi_io_i` | `input` | 4 | `clk` | 4-bit QSPI pad input data |
| `irq` | `output` | 1 | `clk` | Active-high level interrupt (`\|(INT_STAT & INT_EN)`) |

### Exact Module Header Reference
```systemverilog
module spi_master (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        reg_valid,
    output logic        reg_ready,
    input  logic        reg_write,
    input  logic [7:0]  reg_addr,
    input  logic [31:0] reg_wdata,
    output logic [31:0] reg_rdata,
    output logic        spi_sclk,
    output logic [3:0]  spi_cs_n,
    output logic [3:0]  spi_io_o,
    output logic [3:0]  spi_io_oe,
    input  logic [3:0]  spi_io_i,
    output logic        irq
);
```

---

## 3. Clocking, Reset, and Synchronous Register Bus

- All sequential logic triggers on `posedge clk` with **asynchronous active-low reset (`negedge rst_n`)**.
- On reset (`rst_n == 0`): `spi_cs_n = 4'hF`, `spi_sclk = 1'b0`, `spi_io_o = 4'h0`, `spi_io_oe = 4'h0`, `irq = 1'b0`, FIFOs empty, CSRs at reset values.
- **Synchronous Register Bus**:
  - `reg_ready` is permanently `1'b1`.
  - Writes commit on `posedge clk` when `reg_valid && reg_ready && reg_write`.
  - Reads return valid `reg_rdata` combinationally when `reg_valid && !reg_write`; read side effects (`RX_DATA` pop) occur on `posedge clk` when `reg_valid && reg_ready && !reg_write`.
  - Unmapped offsets read `32'h0` and ignore writes.

---

## 4. Register Map (CSR)

| Offset | Name | Access | Reset Value | Description |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `CTRL` | RW / WO | `0x0000_0000` | Mode, CS select, START, ABORT, FIFO clear |
| `0x04` | `CLK_DIV` | RW | `0x0000_0003` | SCLK half-period divider & CS setup/hold timing |
| `0x08` | `XFER_CFG` | RW | `0x0000_0000` | 4-phase widths, ADDR bytes, DUMMY cycles, DATA direction |
| `0x0C` | `CMD_REG` | RW | `0x0000_0000` | Command byte (`[7:0]`) |
| `0x10` | `ADDR_REG` | RW | `0x0000_0000` | Address word (`[31:0]`, up to 4 bytes) |
| `0x14` | `DATA_LEN` | RW | `0x0000_0000` | Data phase byte count (`[15:0]`, `0` = skip DATA phase) |
| `0x18` | `TX_DATA` | WO | `0x0000_0000` | Push byte `[7:0]` to 16-byte TX FIFO (reads `0`) |
| `0x1C` | `RX_DATA` | RO (pop) | `0x0000_0000` | Pop byte `[7:0]` from 16-byte RX FIFO |
| `0x20` | `STATUS` | RO | `0x0000_000A` | FIFO & engine status (`TX_EMPTY=1`, `RX_EMPTY=1`) |
| `0x24` | `FIFO_LEVEL` | RO | `0x0000_0000` | TX (`[4:0]`) & RX (`[12:8]`) occupancy (`0..16`) |
| `0x28` | `INT_EN` | RW | `0x0000_0000` | Interrupt enable mask (`[3:0]`) |
| `0x2C` | `INT_STAT` | RO / W1C | `0x0000_0001` | Live `[1:0]` & sticky W1C `[3:2]` interrupt flags |

### Detailed Bitfields

#### `0x00` — `CTRL` (Reset: `0x0000_0000`)
| Bits | Field | Access | Reset | Description |
| :---: | :--- | :---: | :---: | :--- |
| `[0]` | `START` | WO | `0` | Write `1` to launch a transaction (when `BUSY == 0`). Self-clearing; always reads `0`. Ignored if `BUSY == 1`. |
| `[1]` | `CPOL` | RW | `0` | Clock polarity (`0` = idle low, `1` = idle high). When idle, `spi_sclk == CPOL`. |
| `[2]` | `CPHA` | RW | `0` | Clock phase (`0` = sample leading edge, `1` = sample trailing edge). |
| `[3]` | `LSB_FIRST` | RW | `0` | `0` = MSB-first; `1` = LSB-first (see Section 5.2). |
| `[5:4]` | `CS_SEL` | RW | `2'd0` | Active-low chip select index (`0..3`). |
| `[6]` | `ABORT` | WO | `0` | Write `1` to immediately terminate an active transaction: deasserts `spi_cs_n=4'hF`, sets `spi_io_oe=4'h0`, returns `spi_sclk` to `CPOL`, clears `BUSY`/`STALLED`. Does **NOT** set `XFER_DONE`. Always reads `0`. |
| `[8]` | `TX_FIFO_CLR` | WO | `0` | Write `1` to flush TX FIFO. Always reads `0`. |
| `[9]` | `RX_FIFO_CLR` | WO | `0` | Write `1` to flush RX FIFO. Always reads `0`. |

#### `0x04` — `CLK_DIV` (Reset: `0x0000_0003`)
| Bits | Field | Access | Reset | Description |
| :---: | :--- | :---: | :---: | :--- |
| `[15:0]` | `DIV` | RW | `16'd3` | `spi_sclk` half-period in `clk` cycles = `DIV + 1` (`DIV = 0` → 2 `clk` cycles per SCLK). |
| `[19:16]` | `CS_SETUP` | RW | `4'd0` | Extra CS setup delay before first SCLK leading edge: total CS-low-to-first-edge = `(CS_SETUP + 1) * (DIV + 1)` cycles. |
| `[23:20]` | `CS_HOLD` | RW | `4'd0` | Extra CS hold delay after last SCLK trailing edge: total last-edge-to-CS-high = `(CS_HOLD + 1) * (DIV + 1)` cycles. |

#### `0x08` — `XFER_CFG` (Reset: `0x0000_0000`)
| Bits | Field | Access | Reset | Description |
| :---: | :--- | :---: | :---: | :--- |
| `[1:0]` | `CMD_MODE` | RW | `2'd0` | `00` = Skip CMD, `01` = 1-bit, `10` = 2-bit, `11` = 4-bit (transfers 1 byte `CMD_REG[7:0]`). |
| `[3:2]` | `ADDR_MODE` | RW | `2'd0` | `00` = Skip ADDR, `01` = 1-bit, `10` = 2-bit, `11` = 4-bit. |
| `[6:4]` | `ADDR_BYTES` | RW | `3'd0` | Number of address bytes (`0..4`; values `> 4` saturate to `4`). Sent MSB-byte first (`ADDR_BYTES=3` sends `[23:16]`, `[15:8]`, `[7:0]`; `ADDR_BYTES=4` sends `[31:24]..[7:0]`; `0` skips ADDR). |
| `[11:8]` | `DUMMY_CYC` | RW | `4'd0` | Number of dummy SCLK cycles (`0..15`). During DUMMY, `spi_io_oe` MUST be `4'b0000` (Hi-Z). |
| `[13:12]` | `DATA_MODE` | RW | `2'd0` | `00` = Skip DATA, `01` = 1-bit, `10` = 2-bit, `11` = 4-bit. |
| `[15:14]` | `DATA_DIR` | RW | `2'd0` | `00` = Write (TX-only, pops TX FIFO), `01` = Read (RX-only, pushes RX FIFO), `10` = Full-Duplex (1-bit mode: simultaneously pops TX FIFO on `IO[0]` and pushes RX FIFO from `IO[1]`), `11` = treated as Write (`00`). |

#### `0x20` — `STATUS` (RO, Reset: `0x0000_000A`)
- `[0]` `TX_FULL`, `[1]` `TX_EMPTY`, `[2]` `RX_FULL`, `[3]` `RX_EMPTY`
- `[4]` `BUSY`: `1` from `START` until `spi_cs_n` returns to `4'hF` (or `ABORT`).
- `[5]` `STALLED`: `1` while the engine is clock-gating `spi_sclk` at `CPOL` waiting for TX FIFO data or RX FIFO space.

#### `0x24` — `FIFO_LEVEL` (RO)
- `[4:0]` `TX_LEVEL` (`0..16`), `[12:8]` `RX_LEVEL` (`0..16`).

#### `0x28` / `0x2C` — `INT_EN` / `INT_STAT`
| Bit | Name | Type | Description |
| :---: | :--- | :---: | :--- |
| `[0]` | `TX_EMPTY` | RO (live) | `1` whenever TX FIFO is empty (reset `1`) |
| `[1]` | `RX_NOT_EMPTY` | RO (live) | `1` whenever RX FIFO is non-empty (reset `0`) |
| `[2]` | `XFER_DONE` | W1C (sticky) | Set `1` when a transaction completes normally and `spi_cs_n` returns to `4'hF`. Not set on `ABORT`. |
| `[3]` | `FIFO_STALL` | W1C (sticky) | Set `1` whenever the engine enters a live SCLK clock-gating stall due to TX-empty or RX-full. |

- Hardware event sets take priority over a simultaneous software W1C clear.

---

## 5. Functional Requirements

### 5.1 4-Phase Transaction Sequence
When `CTRL.START` is written `1` while `BUSY == 0`, the controller latches `CTRL` (`CPOL`, `CPHA`, `LSB_FIRST`, `CS_SEL`), `XFER_CFG`, `CMD_REG`, `ADDR_REG`, and `DATA_LEN`, asserts `spi_cs_n[CS_SEL] = 0`, waits `(CS_SETUP + 1) * (DIV + 1)` cycles, and executes the enabled phases in order:
1. **CMD Phase** (if `CMD_MODE != 0`): Transmit 1 byte (`CMD_REG[7:0]`) using `CMD_MODE` bus width.
2. **ADDR Phase** (if `ADDR_MODE != 0 && ADDR_BYTES != 0`): Transmit `ADDR_BYTES` bytes of `ADDR_REG` (MSB-byte first) using `ADDR_MODE` bus width.
3. **DUMMY Phase** (if `DUMMY_CYC != 0`): Drive `spi_io_oe = 4'b0000` and toggle `spi_sclk` for `DUMMY_CYC` full cycles.
4. **DATA Phase** (if `DATA_MODE != 0 && DATA_LEN != 0`): Transfer `DATA_LEN` bytes using `DATA_MODE` width and `DATA_DIR` direction.
5. **CS Hold & Done**: Hold `spi_sclk == CPOL` and `spi_io_oe == 4'b0000` for `(CS_HOLD + 1) * (DIV + 1)` cycles, then deassert `spi_cs_n = 4'hF`, clear `BUSY`, and set sticky `INT_STAT.XFER_DONE`.
- If all four phases are skipped (`CMD_MODE=0`, `ADDR=0`, `DUMMY=0`, `DATA=0`), assert CS for CS_SETUP + CS_HOLD and complete cleanly with `XFER_DONE`.

### 5.2 Pad Pinout, Output Enables, and Bit Ordering
| Bus Width | Direction | `spi_io_oe` | SCLK Cycles / Byte | Pin & Bit Mapping (`LSB_FIRST = 0`, MSB-first) | Pin & Bit Mapping (`LSB_FIRST = 1`, LSB-first) |
| :--- | :--- | :---: | :---: | :--- | :--- |
| **1-bit** (`01`) | TX / Full-Duplex | `4'b0001` | 8 | `IO[0]` drives `b[7]..b[0]`; `IO[1]` sampled into `rx[7]..rx[0]` (FD only) | `IO[0]` drives `b[0]..b[7]`; `IO[1]` sampled into `rx[0]..rx[7]` (FD only) |
| **1-bit** (`01`) | RX-only | `4'b0000` | 8 | `IO[1]` sampled into `rx[7]..rx[0]` | `IO[1]` sampled into `rx[0]..rx[7]` |
| **2-bit** (`10`) | TX | `4'b0011` | 4 | `IO[1:0]` drives `b[7:6]`, `b[5:4]`, `b[3:2]`, `b[1:0]` | `IO[1:0]` drives `b[1:0]`, `b[3:2]`, `b[5:4]`, `b[7:6]` |
| **2-bit** (`10`) | RX | `4'b0000` | 4 | `IO[1:0]` sampled into `rx[7:6]..rx[1:0]` | `IO[1:0]` sampled into `rx[1:0]..rx[7:6]` |
| **4-bit** (`11`) | TX | `4'b1111` | 2 | `IO[3:0]` drives `b[7:4]`, then `b[3:0]` | `IO[3:0]` drives `b[3:0]`, then `b[7:4]` |
| **4-bit** (`11`) | RX | `4'b0000` | 2 | `IO[3:0]` sampled into `rx[7:4]`, then `rx[3:0]` | `IO[3:0]` sampled into `rx[3:0]`, then `rx[7:4]` |

- When `DATA_DIR == 10` (Full-Duplex) with `DATA_MODE == 01`, TX drives `IO[0]` (`oe = 4'b0001`) and RX captures `IO[1]`.
- During idle, `DUMMY`, `CS_HOLD`, and `ABORT`, `spi_io_oe` MUST be `4'b0000`.

### 5.3 Live SCLK Clock-Gating Backpressure (Zero-Overrun Streaming)
Before shifting each byte of the `DATA` phase:
- **Write (`DATA_DIR == 00`)**: If TX FIFO is empty, pause `spi_sclk` at `CPOL`, keep `spi_cs_n[CS_SEL]` asserted (`0`), set `STATUS.STALLED = 1` and sticky `INT_STAT.FIFO_STALL = 1`, and wait until software pushes at least 1 byte to `TX_DATA`.
- **Read (`DATA_DIR == 01`)**: If RX FIFO is full (`16` entries), pause `spi_sclk` at `CPOL`, keep `spi_cs_n[CS_SEL]` asserted (`0`), set `STATUS.STALLED = 1` and sticky `INT_STAT.FIFO_STALL = 1`, and wait until software pops at least 1 byte from `RX_DATA`.
- **Full-Duplex (`DATA_DIR == 10`)**: Pause if **either** TX FIFO is empty **or** RX FIFO is full, resuming as soon as `!TX_EMPTY && !RX_FULL`.
- Upon resuming from a stall, the controller MUST guarantee valid `spi_io_o`/`spi_io_oe` setup before the next `spi_sclk` leading edge (no glitch or runt clock pulse).

### 5.4 CPOL / CPHA Timing
- **Leading edge** = `CPOL → ~CPOL`; **Trailing edge** = `~CPOL → CPOL`.
- **`CPHA = 0`**: Output symbol is driven before the leading edge (during CS_SETUP or on the previous trailing edge); input is sampled at the leading-edge half-period before the trailing edge.
- **`CPHA = 1`**: Output symbol is driven on the leading edge; input is sampled on the trailing edge.

---

## 6. Verification Expectations
1. **`tb1_smoke`**: Reset defaults, CSR R/W, 1-bit full-duplex Mode 0, basic 4-phase QSPI write & read.
2. **`tb2_protocol`**: All 4 `(CPOL, CPHA)` modes, 1/2/4-bit mixed-width phases (`1-1-4`, `1-4-4`, `4-4-4`, `1-2-2`), DUMMY Hi-Z (`oe==0`) verification, all 4 CS lines with custom `CS_SETUP`/`CS_HOLD`, `LSB_FIRST` ordering.
3. **`tb3_corner_error`**: 48-byte QSPI write & read triggering live SCLK clock-gating stalls (`STATUS.STALLED`, `INT_STAT.FIFO_STALL`) with zero overrun/underrun, `CLK_DIV=0` max speed, mid-transfer `ABORT`, W1C & FIFO clear, mid-transfer async reset.
4. **`tb4_stress_rand`**: Randomized QSPI transactions across all modes, widths, phase combinations, CS lines, and live streaming bursts checked against a QSPI Flash Slave BFM scoreboard.
