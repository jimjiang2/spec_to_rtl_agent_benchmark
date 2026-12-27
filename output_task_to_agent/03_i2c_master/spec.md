# Task 03: Industrial I2C / SMBus Master Controller (`i2c_master`)

## 1. Overview

Implement an industrial-grade **I2C / SMBus Master Controller** (`i2c_master`) with an **APB4 slave** CSR interface, **8-entry TX and RX FIFOs**, **7-bit and 10-bit addressing**, **Repeated START (Sr)**, **Slave Clock Stretching** with programmable timeout, **Multi-Master Arbitration Lost**, **External Multi-Master Bus-Busy Snooping** (detecting external START/STOP and deferring START until bus free), **Hardware SMBus PEC (CRC-8 polynomial `0x07`)** generation & verification across single and Repeated-START transactions, and **Hardware 9-SCL Stuck-SDA Bus Recovery (`BUS_CLEAR`)**.

```text
                +--------------------------------------------------------+
   APB4 Slave   |                       i2c_master                       |
  ------------->|  CSR Bank + INT Logic + SMBus PEC CRC-8 (poly 0x07)    |---> irq
  paddr/pwdata  |    |                            ^                      |
  psel/penable  |    v                            |                      |<--- scl_i
  <-------------| [8B TX FIFO]               [8B RX FIFO]                |---> scl_oen
  prdata/pready |    |                            ^                      |<--- sda_i
                |    +--> [4-Phase I2C Engine + Snoop/Clear/Arb Mon] ----|---> sda_oen
                +--------------------------------------------------------+
```

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `i2c_master` (no required parameters).

| Port Name | Direction | Width | Clock Domain | Reset / Idle Value & Description |
| :--- | :---: | :---: | :---: | :--- |
| `clk` | `input` | 1 | `clk` | System clock (rising-edge triggered) |
| `rst_n` | `input` | 1 | async | Asynchronous active-low reset |
| `psel` | `input` | 1 | `clk` | APB4 slave select |
| `penable` | `input` | 1 | `clk` | APB4 enable |
| `pwrite` | `input` | 1 | `clk` | APB4 write (`1`) / read (`0`) |
| `paddr` | `input` | 8 | `clk` | APB4 byte address |
| `pwdata` | `input` | 32 | `clk` | APB4 write data |
| `pstrb` | `input` | 4 | `clk` | APB4 byte strobes |
| `pprot` | `input` | 3 | `clk` | APB4 protection (accepted, ignored) |
| `pready` | `output` | 1 | `clk` | APB4 ready (always `1'b1`) |
| `prdata` | `output` | 32 | `clk` | APB4 read data |
| `pslverr` | `output` | 1 | `clk` | APB4 slave error (always `1'b0`) |
| `scl_i` | `input` | 1 | `clk` | Sensed external SCL bus line (wired-AND) |
| `scl_oen` | `output` | 1 | `clk` | Active-low SCL drive enable (`0`=pull low, `1`=release/Hi-Z; reset `1'b1`) |
| `sda_i` | `input` | 1 | `clk` | Sensed external SDA bus line (wired-AND) |
| `sda_oen` | `output` | 1 | `clk` | Active-low SDA drive enable (`0`=pull low, `1`=release/Hi-Z; reset `1'b1`) |
| `irq` | `output` | 1 | `clk` | Active-high level interrupt (`\|(INT_STAT & INT_EN)`) |

### Exact Module Header Reference
```systemverilog
module i2c_master (
    input  logic        clk,
    input  logic        rst_n,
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
    input  logic        scl_i,
    output logic        scl_oen,
    input  logic        sda_i,
    output logic        sda_oen,
    output logic        irq
);
```

---

## 3. Clocking, Reset, and Open-Drain Pad Semantics

- All sequential elements trigger on `posedge clk` with **asynchronous active-low reset (`negedge rst_n`)**.
- On reset (`rst_n == 0`): `scl_oen = 1'b1`, `sda_oen = 1'b1`, `irq = 1'b0`, FIFOs empty, CSRs at reset values.
- **Open-drain convention**: `*_oen = 0` pulls external line low; `*_oen = 1` releases line to external pull-up. Always observe `scl_i` and `sda_i` (not `*_oen`) for stretching, ACK/NACK, RX data, arbitration, bus snooping, and bus recovery.
- APB4 slave completes in zero wait-states (`pready = 1'b1`, `pslverr = 1'b0`), respecting `pstrb[3:0]`.

---

## 4. Register Map (CSR)

| Offset | Name | Access | Reset Value | Description |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `CTRL` | RW / WO | `0x0000_0000` | Core enable, FIFO clears, 9-SCL `BUS_CLEAR` trigger |
| `0x04` | `PRESCALE` | RW | `0x0000_0003` | Quarter-SCL period divider |
| `0x08` | `STRETCH_TO` | RW | `0x0000_0400` | Clock-stretching timeout in `clk` cycles (`0` = disabled) |
| `0x0C` | `CMD` | RW / WO | `0x0000_0000` | Transaction command, `PEC_EN`, & `START` trigger |
| `0x10` | `TX_DATA` | WO | `0x0000_0000` | Push byte to 8-entry TX FIFO (reads `0`) |
| `0x14` | `RX_DATA` | RO (pop) | `0x0000_0000` | Pop oldest byte from 8-entry RX FIFO |
| `0x18` | `STATUS` | RO | `0x0000_0028` | Live engine, FIFO, pin, and `BUS_BUSY` status |
| `0x1C` | `FIFO_LEVEL` | RO | `0x0000_0000` | TX (`[3:0]`) & RX (`[11:8]`) occupancy (`0..8`) |
| `0x20` | `INT_EN` | RW | `0x0000_0000` | Interrupt enable mask (`[5:0]`) |
| `0x24` | `INT_STAT` | W1C | `0x0000_0000` | Sticky W1C interrupt flags (`[5:0]`) |
| `0x28` | `PEC_VAL` | RO | `0x0000_0000` | Current hardware-computed CRC-8 PEC byte (`[7:0]`) |

### Detailed Bitfields

#### `0x00` — `CTRL` (Reset: `0x0000_0000`)
| Bits | Field | Access | Reset | Description |
| :---: | :--- | :---: | :---: | :--- |
| `[0]` | `ENABLE` | RW | `0` | `1`: Enable I2C engine. `0`: Force idle, release `scl_oen=1, sda_oen=1`, clear `BUS_HOLD` & `ext_bus_busy`. |
| `[1]` | `TX_FIFO_CLR` | WO | `0` | Write `1` to clear TX FIFO (reads `0`). |
| `[2]` | `RX_FIFO_CLR` | WO | `0` | Write `1` to clear RX FIFO (reads `0`). |
| `[3]` | `BUS_CLEAR` | WO | `0` | Write `1` (when `ENABLE=1` and `BUSY=0`) to launch **9-SCL Stuck-SDA Bus Recovery** (reads `0`). |

#### `0x04` — `PRESCALE` (Reset: `0x0000_0003`)
- `[15:0]` `DIV`: Each quarter-phase of SCL lasts `DIV + 1` cycles (nominal SCL period = `4 * (DIV + 1)` cycles; `DIV >= 1`).

#### `0x08` — `STRETCH_TO` (Reset: `0x0000_0400`)
- `[15:0]` `TIMEOUT`: Max `clk` cycles to wait for `scl_i == 1` when `scl_oen == 1` (`0` = disabled).

#### `0x0C` — `CMD` (Reset: `0x0000_0000`)
| Bits | Field | Access | Reset | Description |
| :---: | :--- | :---: | :---: | :--- |
| `[9:0]` | `SLAVE_ADDR` | RW | `0` | Slave address (`[6:0]` in 7-bit; `[9:0]` in 10-bit). |
| `[10]` | `ADDR_10BIT` | RW | `0` | `0`: 7-bit addressing. `1`: 10-bit addressing. |
| `[11]` | `RW` | RW | `0` | `0`: Write. `1`: Read. |
| `[12]` | `GEN_STOP` | RW | `0` | `1`: End with STOP. `0`: Hold SCL low (`BUS_HOLD=1`) for Repeated START (Sr). |
| `[13]` | `PEC_EN` | RW | `0` | `1`: Append hardware CRC-8 PEC byte on Write, or receive & verify CRC-8 PEC byte on Read (see Section 5.2). |
| `[19:16]` | `LEN` | RW | `0` | Data byte count (`0..8`, values `> 8` clamped to `8`). Does **not** include the automatic PEC byte. |
| `[31]` | `START` | WO | `0` | Write `1` (with `pstrb[3]=1`) to launch transaction (when `ENABLE=1 && BUSY=0`). Always reads `0`. |

#### `0x18` — `STATUS` (RO)
- `[0]` `BUSY`: `1` while executing a transaction, waiting for external bus free, or running `BUS_CLEAR`.
- `[1]` `BUS_HOLD`: `1` while holding `scl_oen=0` between a `GEN_STOP=0` transaction and the next Repeated START.
- `[2]` `TX_FULL`, `[3]` `TX_EMPTY`, `[4]` `RX_FULL`, `[5]` `RX_EMPTY`
- `[6]` `SCL_VAL` (live `scl_i`), `[7]` `SDA_VAL` (live `sda_i`)
- `[8]` `BUS_BUSY`: `1` whenever the bus is occupied by **either** this master (`BUSY || BUS_HOLD`) **or** an external master (detected via external START before external STOP).

#### `0x20` / `0x24` — `INT_EN` / `INT_STAT` (W1C)
| Bit | Flag | Description |
| :---: | :--- | :--- |
| `[0]` | `DONE` | Set on clean transaction completion (including PEC check completion) or successful `BUS_CLEAR`. |
| `[1]` | `NACK` | Set on slave NACK to address, TX data, or TX PEC byte. Master auto-sends STOP; does NOT set `DONE`. |
| `[2]` | `ARB_LOST` | Set on arbitration loss (`sda_oen=1 && sda_i=0` while `scl_i=1`). Master immediately releases both lines (no STOP) and marks bus externally busy. |
| `[3]` | `TIMEOUT` | Set on clock-stretching timeout. Master immediately releases both lines. |
| `[4]` | `PEC_ERR` | Set when `CMD.PEC_EN=1` on a Read (`RW=1`) and the received PEC byte mismatches the hardware CRC-8 (`PEC_VAL`). |
| `[5]` | `CLEAR_FAIL` | Set when `CTRL.BUS_CLEAR` finishes 9 SCL pulses and `sda_i` is still `0` (does NOT set `DONE`). |

---

## 5. Protocol & Industrial Feature Specification

### 5.1 Standard I2C 7-bit, 10-bit, Repeated START, Stretching, Arbitration
- **7-bit Write / Read**, **10-bit Write / Read** (including internal `Sr` + read header), **Repeated START (`GEN_STOP=0` → `BUS_HOLD=1`)**, **NACK auto-STOP**, **Clock Stretching & Timeout**, and **Arbitration Loss** follow standard UM10204 I2C semantics.

### 5.2 Hardware SMBus PEC (CRC-8 Polynomial `0x07`)
- CRC-8 uses polynomial `x^8 + x^2 + x + 1` (`0x07`), MSB-first, initial seed `0x00`:
  ```text
  c = crc ^ byte;
  repeat 8 times: c = (c & 0x80) ? ((c << 1) ^ 0x07) : (c << 1);
  ```
- **Reset & Chaining Rule**:
  - `PEC_VAL` resets to `8'h00` on every **fresh START** (when `BUS_HOLD == 0`).
  - Across a **Repeated START** (when `BUS_HOLD == 1`), `PEC_VAL` **retains and continues** its running CRC-8 from the preceding `GEN_STOP=0` phase! This directly supports standard SMBus combined Write-Command + Sr + Read-Data + PEC transactions (`S | AddrW | Cmd... | Sr | AddrR | Data... | PEC | P`).
  - `PEC_VAL` updates on every transmitted address byte (7-bit or 10-bit headers), every transmitted TX data byte, and every received RX data byte.
- **When `CMD.PEC_EN == 1`**:
  - **Write (`RW=0`)**: After transmitting `LEN` TX data bytes and receiving ACK, hardware automatically transmits `PEC_VAL` (1 extra byte) and checks slave ACK (NACK triggers `NACK` + auto-STOP).
  - **Read (`RW=1`)**: Master sends **ACK (`0`)** after all `LEN` data bytes (including the `LEN`-th byte!), then receives 1 extra PEC byte from the slave (NOT pushed into RX FIFO) and sends **NACK (`1`)** after the PEC byte. If `rx_pec != PEC_VAL`, set sticky `INT_STAT.PEC_ERR = 1`. Finish with STOP (or `BUS_HOLD`) and set `DONE = 1`.

### 5.3 External Multi-Master Bus-Busy Snooping
- While idle (`BUSY == 0 && BUS_HOLD == 0`), the controller continuously snoops `scl_i` and `sda_i`:
  - External **START**: `scl_i == 1` and `sda_i` transitions `1 → 0` sets internal `ext_bus_busy = 1` (`STATUS.BUS_BUSY = 1`).
  - External **STOP**: `scl_i == 1` and `sda_i` transitions `0 → 1` clears `ext_bus_busy = 0`.
  - Losing arbitration (`ARB_LOST`) also sets `ext_bus_busy = 1` until an external STOP is observed (or `ENABLE` is cleared).
- **Deferred START**: If software triggers `CMD.START = 1` (fresh START, `BUS_HOLD == 0`) while `ext_bus_busy == 1` (or either line is low), the controller MUST set `STATUS.BUSY = 1`, keep `scl_oen = 1, sda_oen = 1`, wait until `ext_bus_busy == 0 && scl_i == 1 && sda_i == 1` for at least `PRESCALE + 1` bus-free cycles, and only then drive `START`!

### 5.4 Hardware 9-SCL Stuck-SDA Bus Recovery (`CTRL.BUS_CLEAR`)
- When `CTRL.BUS_CLEAR` is written `1` (with `ENABLE == 1 && BUSY == 0`):
  - Release `sda_oen = 1` and clock up to **9 full SCL pulses** at `PRESCALE` timing (honoring clock stretching).
  - During each SCL-high phase, sample `sda_i`:
    - As soon as `sda_i == 1`, stop pulsing further clocks, generate a clean **STOP** condition (`sda_oen=0` while SCL low → release SCL high → release SDA high), clear `ext_bus_busy`, set `INT_STAT.DONE = 1`, and return to idle.
    - If `sda_i` remains `0` through all 9 SCL pulses, release `scl_oen = 1, sda_oen = 1`, set `INT_STAT.CLEAR_FAIL = 1` (do **not** set `DONE`), and return to idle.

---

## 6. Verification Expectations
1. **`tb1_smoke`**: Reset Hi-Z pins & CSR defaults, CSR R/W, 7-bit single-byte write/read, basic SMBus PEC write & read.
2. **`tb2_protocol`**: Multi-byte bursts, Repeated START with chained SMBus PEC CRC-8, 10-bit addressing W/R, prescaler & address-only probe, PEC mismatch (`PEC_ERR`) verification.
3. **`tb3_corner_error`**: External multi-master bus-busy snooping + deferred START, 9-SCL stuck-SDA bus recovery (recovery pass + `CLEAR_FAIL`), NACK auto-STOP & stretching timeout, multi-master arbitration lost, mid-transaction async reset.
4. **`tb4_stress_rand`**: Randomized multi-slave traffic mixing 7/10-bit, Repeated START, valid & corrupted PEC, stretching, external bus traffic, and NACK injection.
