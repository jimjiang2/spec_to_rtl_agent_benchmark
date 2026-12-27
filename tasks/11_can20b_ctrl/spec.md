# Task 11: Industrial CAN 2.0B Protocol Controller (`can20b_ctrl`)

## 1. Overview

Implement an industrial **Controller Area Network (CAN 2.0B) Protocol Controller** (`can20b_ctrl`) with an **APB4 slave** CSR interface.
The controller implements the full CAN 2.0B data-link layer:
- **Standard (11-bit ID, `IDE=0`)** and **Extended (29-bit ID, `IDE=1`)** frames, both **Data (`RTR=0`)** and **Remote (`RTR=1`)**, `DLC = 0..8` bytes (per CAN 2.0B, `DLC > 8` transfers 8 data bytes while preserving the `DLC` field).
- **Live Bit Stuffing (TX) & Bit Destuffing (RX)** across SOF through CRC-15 (inserting/stripping a complementary bit after every 5 consecutive identical bits; disabled in CRC Delimiter, ACK, EOF, and Intermission).
- **Live CRC-15 (`0x4599`, `x^15 + x^14 + x^10 + x^8 + x^7 + x^4 + x^3 + 1`)** computed strictly on the **unstuffed** bitstream from SOF through the last data bit.
- **Non-Destructive Bitwise Arbitration**: If TX transmits recessive `1` during the arbitration field and senses dominant `0` on `can_rx`, TX immediately yields (`can_tx = 1`), sets `ARB_LOST`, and **seamlessly receives the winning node's frame** without dropping a single bit!
- **Hardware Acceptance Filter (`FILTER_ID`, `FILTER_MASK`)**: Valid frames on the bus are always ACKed (unless `LISTEN_ONLY=1`), and stored into the RX buffer only when `(rx_id & FILTER_MASK) == (FILTER_ID & FILTER_MASK)`.
- **Error Detection, Error Frames & TEC/REC Error Confinement FSM** (`Error Active -> Error Passive -> Bus Off` + automatic Bus-Off recovery).

```text
   APB4 Slave                    can20b_ctrl                      CAN Bus (Wired-AND)
  +----------+    +------------------------------------------+
  | CSR Bank |--->| TX Frame Builder -> Bit Stuffer + CRC-15 |---> can_tx (0=dom, 1=rec)
  |  TX Buf  |    | Arbitration Monitor & Error Confinement  |
  |  RX Buf  |<---| RX Destuffer + CRC-15 + Acceptance Filter|<--- can_rx
  |   IRQ    |<---| TEC/REC Counters (Active/Passive/BusOff) |
  +----------+    +------------------------------------------+
```

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `can20b_ctrl`

```systemverilog
module can20b_ctrl (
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
    input  logic        can_rx,
    output logic        can_tx,
    output logic        irq
);
```

- Async active-low `rst_n`: resets `can_tx = 1'b1` (recessive), `irq = 1'b0`, `TEC = 0`, `REC = 0`, Error Active state, and all CSRs to defaults.
- APB4 slave completes in zero wait-states (`pready = 1'b1`, `pslverr = 1'b0`), respecting `pstrb[3:0]`.
- `irq = |(INT_STAT & INT_EN)`.

---

## 3. Register Map (APB4 CSR)

| Offset | Name | Access | Reset Value | Description |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `CTRL` | RW/WO | `0x0000_0000` | `[0]` `ENABLE`; `[1]` `LOOPBACK` (`rx_in = can_tx`, self-ACKs own TX!); `[2]` `LISTEN_ONLY` (never drive dominant on `can_tx`, no ACK/TX); `[3]` `ONE_SHOT` (do not auto-retry TX on arb-loss/error); `[4]` `TX_REQ` (WO, self-clearing: launch TX buffer); `[5]` `RX_RELEASE` (WO, self-clearing: pop/release current RX frame) |
| `0x04` | `BIT_DIV` | RW | `0x0000_0007` | `[15:0]` Bit period in `clk` cycles = `DIV + 1` (valid `DIV >= 7`, i.e., `>= 8` cycles/bit; sample point at `(DIV + 1) * 3 / 4`) |
| `0x08` | `STATUS` | RO | `0x0000_0000` | `[0]` `TX_BUSY`; `[1]` `RX_AVAIL` (unread valid frame in RX buffer); `[2]` `BUS_BUSY`; `[4:3]` `ERR_STATE` (`2'b00`=Error Active, `2'b01`=Error Passive, `2'b10`=Bus Off) |
| `0x0C` | `ERR_CNT` | RO | `0x0000_0000` | `[8:0]` `TEC` (`0..256`); `[24:16]` `REC` (`0..255`) |
| `0x10` | `INT_EN` | RW | `0x0000_0000` | `[0]` `TX_DONE_IE`; `[1]` `RX_AVAIL_IE`; `[2]` `ARB_LOST_IE`; `[3]` `ERR_IE`; `[4]` `BUS_OFF_IE` |
| `0x14` | `INT_STAT` | W1C | `0x0000_0000` | `[0]` `TX_DONE`; `[1]` `RX_AVAIL_EVT` (set on each accepted RX frame); `[2]` `ARB_LOST`; `[3]` `ERR_EVT` (any stuff/CRC/ACK/form/bit error); `[4]` `BUS_OFF_EVT`; `[7:5]` `LAST_ERR` (RO: `0`=None, `1`=Stuff, `2`=CRC, `3`=ACK, `4`=Form, `5`=Bit) |
| `0x18` | `FILTER_ID` | RW | `0x0000_0000` | `[28:0]` Acceptance filter ID (aligned to `[10:0]` for 11-bit standard, `[28:0]` for 29-bit extended) |
| `0x1C` | `FILTER_MASK` | RW | `0x0000_0000` | `[28:0]` Acceptance filter mask (`1`=must match, `0`=don't care; reset `0` accepts all IDs!) |
| `0x20` | `TX_ID` | RW | `0x0000_0000` | `[28:0]` Frame ID (`[10:0]` for standard, `[28:0]` for extended); `[29]` `RTR`; `[30]` `IDE` (`0`=11b, `1`=29b) |
| `0x24` | `TX_DLC` | RW | `0x0000_0000` | `[3:0]` Data Length Code (`0..15`; values `> 8` transmit 8 data bytes) |
| `0x28` | `TX_DATA0` | RW | `0x0000_0000` | Bytes 0..3 (`[7:0]`=Byte0, `[15:8]`=Byte1, `[23:16]`=Byte2, `[31:24]`=Byte3; each byte transmitted MSB-first!) |
| `0x2C` | `TX_DATA1` | RW | `0x0000_0000` | Bytes 4..7 (`[7:0]`=Byte4 .. `[31:24]`=Byte7) |
| `0x30` | `RX_ID` | RO | `0x0000_0000` | `[28:0]` Received ID (`[10:0]` for 11b, `[28:0]` for 29b); `[29]` `RTR`; `[30]` `IDE` |
| `0x34` | `RX_DLC` | RO | `0x0000_0000` | `[3:0]` Received DLC |
| `0x38` | `RX_DATA0` | RO | `0x0000_0000` | Received Bytes 0..3 (unused bytes `0`) |
| `0x3C` | `RX_DATA1` | RO | `0x0000_0000` | Received Bytes 4..7 (unused bytes `0`) |

---

## 4. CAN 2.0B Frame Format & Protocol Rules

### 4.1 Bitstream Order (MSB-first within every field)
- **Standard Frame (`IDE = 0`)**:
  `SOF(0)` | `ID[10:0]` (11b) | `RTR` (1b) | `IDE(0)` (1b) | `r0(0)` (1b) | `DLC[3:0]` (4b) | `DATA[0..N-1]` (`8*N` bits, 0 if `RTR=1`) | `CRC[14:0]` (15b) | `CRC_DELIM(1)` | `ACK_SLOT(TX=1, RX=0)` | `ACK_DELIM(1)` | `EOF(7×1)` | `IFS(3×1)`
- **Extended Frame (`IDE = 1`)**:
  `SOF(0)` | `ID[28:18]` (11b) | `SRR(1)` (1b) | `IDE(1)` (1b) | `ID[17:0]` (18b) | `RTR` (1b) | `r1(0)` | `r0(0)` | `DLC[3:0]` (4b) | `DATA[0..N-1]` (`8*N` bits, 0 if `RTR=1`) | `CRC[14:0]` (15b) | `CRC_DELIM(1)` | `ACK_SLOT` | `ACK_DELIM(1)` | `EOF(7×1)` | `IFS(3×1)`

### 4.2 CRC-15 Algorithm (Exact)
Initialize `crc = 15'h0000`. For every **unstuffed** bit `b` from `SOF` through the last bit of `DATA` (or `DLC[0]` if `N == 0` / `RTR == 1`):
```systemverilog
crc_nxt = b ^ crc[14];
crc     = {crc[13:0], 1'b0} ^ (crc_nxt ? 15'h4599 : 15'h0000);
```

### 4.3 Bit Stuffing & Destuffing
- Active from `SOF` through the final bit of `CRC[14:0]`.
- **TX**: Track consecutive identical bits transmitted on the wire (including inserted stuff bits!). After 5 consecutive `0`s, insert `1`; after 5 consecutive `1`s, insert `0`. Do NOT feed stuff bits into CRC.
- **RX**: Track consecutive identical bits sampled on the wire. After 5 consecutive identical bits, the next bit MUST be the opposite polarity (stripped as a stuff bit and NOT fed into CRC or frame fields); if the 6th bit has the same polarity -> **Stuff Error (`LAST_ERR = 1`)**!

### 4.4 Arbitration, Errors & TEC/REC Confinement
1. **Arbitration Loss**: During `ID[10:0]`, `RTR/SRR`, `IDE`, `ID[17:0]`, `RTR`, if TX sends `1` and samples `0` on `can_rx`, TX immediately stops driving (`can_tx = 1`), sets `INT_STAT.ARB_LOST = 1`, and seamlessly continues receiving the winning frame into RX! (If `ONE_SHOT == 0`, TX automatically retries once the bus returns to idle after IFS; if `ONE_SHOT == 1`, TX clears `TX_BUSY` without retry.)
2. **Error Detection & Error Flags**:
   - **Stuff Error (`1`)**: 6 consecutive identical bits in stuffed region.
   - **CRC Error (`2`)**: Received 15-bit CRC != computed CRC-15.
   - **ACK Error (`3`)**: TX samples `can_rx == 1` during ACK Slot (except in `LOOPBACK=1`, which self-ACKs!).
   - **Form Error (`4`)**: Dominant `0` sampled in `CRC_DELIM`, `ACK_DELIM`, or `EOF` (first 6 bits).
   - **Bit Error (`5`)**: TX sends `0` or `1` outside arbitration/ACK-slot and samples opposite value on `can_rx`.
   - When an error is detected (and `LISTEN_ONLY == 0` and not Bus-Off):
     - **Error Active (`ERR_STATE == 0`)**: Drive **Active Error Flag** (`6` dominant `0` bits) followed by `8` recessive delimiter bits.
     - **Error Passive (`ERR_STATE == 1`)**: Drive **Passive Error Flag** (`6` recessive `1` bits) followed by `8` recessive delimiter bits.
3. **TEC / REC Updates**:
   - TX error: `TEC <= (TEC + 8 >= 256) ? 9'd256 : TEC + 9'd8`. If `TEC >= 256`, enter **Bus Off** (`ERR_STATE = 2'b10`, set `INT_STAT.BUS_OFF_EVT = 1`, abort TX, drive `can_tx = 1`).
   - Successful TX: `TEC <= (TEC > 0) ? TEC - 9'd1 : 9'd0`.
   - RX error: `REC <= (REC + 8 > 255) ? 9'd255 : REC + 9'd8`.
   - Successful RX: `REC <= (REC > 127) ? 9'd127 : ((REC > 0) ? REC - 9'd1 : 9'd0)`.
   - **Bus-Off Recovery**: While in Bus-Off, count consecutive recessive (`1`) bit-times on `can_rx`. After **128 consecutive recessive bit-times**, automatically recover to Error Active (`TEC <= 0`, `REC <= 0`, `ERR_STATE <= 2'b00`).

---

## 5. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `can20b_ctrl`.
