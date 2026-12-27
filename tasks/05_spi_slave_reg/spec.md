# Task 05: 4-Wire SCLK-Clocked Parameterized SPI Slave (`spi_slave_reg`)

## 1. Overview

Implement a **4-wire SPI Slave with internal register bank** (`spi_slave_reg`) that uses **`spi_sclk` directly as the module clock** (no separate system clock).
The design MUST support:
- Parameterized SPI clock/data phase modes (`CPOL` ∈ {0, 1}, `CPHA` ∈ {0, 1} — all 4 standard SPI modes).
- Parameterized byte width `N_BYTES` (`>= 1`) for register address and register data words.
- Frame format: **`reg_addr` (`8 * N_BYTES` bits) + `op` (`8` bits) + `data` (`8 * N_BYTES * X` bits)** where `X >= 1` is **unlimited** (continuous burst streaming while `spi_cs_n == 0`).
- **Auto-incrementing register addressing** (wrapping modulo `REG_DEPTH`) on both continuous writes and continuous reads.

```text
   SPI Master                     spi_slave_reg (clocked directly by spi_sclk)
  +----------+    spi_sclk   +---------------------------------------------------+
  |          |-------------->|  SCLK Edge Selector (CPOL/CPHA parameterized)     |
  |  4-Wire  |    spi_cs_n   |  Frame FSM: ADDR(8*N) -> OP(8b) -> DATA(8*N*X)    |
  |   SPI    |-------------->|    + Auto-Increment Address Counter               |
  |          |    spi_mosi   |    + Internal Register Bank [REG_DEPTH x (8*N)b]  |
  |          |<--------------|  spi_miso (MSB-first read data output)            |
  +----------+    spi_miso   +---------------------------------------------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `spi_slave_reg`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `CPOL` | `0` | Clock polarity (`0` = idle low, `1` = idle high) |
| `CPHA` | `0` | Clock phase (`0` = sample leading edge / drive trailing edge; `1` = drive leading edge / sample trailing edge) |
| `N_BYTES` | `1` | Byte width `n` of `reg_addr` and each register data word (`8 * N_BYTES` bits; tested at `N_BYTES=1` and `N_BYTES=2`) |
| `REG_DEPTH` | `256` | Number of registers in internal register bank (power of 2; address wraps modulo `REG_DEPTH`) |

| Port Name | Direction | Width | Reset / Idle Value & Description |
| :--- | :---: | :---: | :--- |
| `rst_n` | `input` | 1 | Asynchronous active-low reset (clears internal register bank to `0` and resets FSM) |
| `spi_sclk` | `input` | 1 | SPI serial clock — **used directly as module clock** |
| `spi_cs_n` | `input` | 1 | Active-low chip select (`1` = idle / ends frame; `0` = active SPI transaction) |
| `spi_mosi` | `input` | 1 | Master-Out Slave-In (MSB-first) |
| `spi_miso` | `output` | 1 | Master-In Slave-Out (MSB-first; `1'b0` when `spi_cs_n == 1` or during non-read phases) |

### Exact Module Header Reference
```systemverilog
module spi_slave_reg #(
    parameter int CPOL      = 0,
    parameter int CPHA      = 0,
    parameter int N_BYTES   = 1,
    parameter int REG_DEPTH = 256
) (
    input  logic rst_n,
    input  logic spi_sclk,
    input  logic spi_cs_n,
    input  logic spi_mosi,
    output logic spi_miso
);
```

---

## 3. SPI Frame Protocol & Register Semantics

All fields are shifted **MSB-first**. A transaction begins when `spi_cs_n` transitions `1 -> 0` and ends when `spi_cs_n` transitions `0 -> 1`.

```text
spi_cs_n == 0:
+----------------------+----------------+--------------------+--------------------+-----+
| reg_addr (8*N bits)  |   op (8 bits)  | data[0] (8*N bits) | data[1] (8*N bits) | ... |
+----------------------+----------------+--------------------+--------------------+-----+
                                          ^ reg[addr]          ^ reg[(addr+1)%D]     ^ unlimited X
```

### 3.1 Opcode (`op[7:0]`) Definition
| `op[7:0]` | Operation | Behavior during Data Phase (`8 * N_BYTES * X` bits, `X >= 1`, unlimited) |
| :---: | :--- | :--- |
| `8'h00` | **WRITE** | Every complete `8 * N_BYTES` bits received on `spi_mosi` is written to `reg_mem[cur_addr]`, then `cur_addr` increments by 1 (wrapping modulo `REG_DEPTH`). `spi_miso` stays `0`. |
| `8'h01` | **READ** | Starting immediately on the very first data bit after `op[0]`, the slave shifts out `reg_mem[cur_addr]` MSB-first on `spi_miso`. After each `8 * N_BYTES`-bit word completes, `cur_addr` increments by 1 (wrapping modulo `REG_DEPTH`) and the next register word is shifted out seamlessly with **zero dummy cycles**. |
| Other | **NOP** | Ignored; internal registers MUST NOT be modified and `spi_miso` remains `0`. |

### 3.2 Clocking & All 4 `(CPOL, CPHA)` Modes
Because `spi_sclk` is used directly as the module clock (no external high-speed clock):

| Mode | `CPOL` | `CPHA` | Idle `spi_sclk` | Slave Samples `spi_mosi` | Slave Drives `spi_miso` |
| :---: | :---: | :---: | :---: | :---: | :---: |
| **Mode 0** | `0` | `0` | `0` | `posedge spi_sclk` (leading) | `negedge spi_sclk` (trailing) |
| **Mode 1** | `0` | `1` | `0` | `negedge spi_sclk` (trailing) | `posedge spi_sclk` (leading) |
| **Mode 2** | `1` | `0` | `1` | `negedge spi_sclk` (leading) | `posedge spi_sclk` (trailing) |
| **Mode 3** | `1` | `1` | `1` | `posedge spi_sclk` (trailing) | `negedge spi_sclk` (leading) |

- Note that in **every** mode, the slave's sample edge for the last opcode bit (`op[0]`) occurs **half an SCLK cycle before** the slave's drive edge for the first read data bit (`rdata[MSB]`), so READ data begins immediately after `op[0]` with zero dummy clocks!
- Internal register contents MUST persist across `spi_cs_n` frames and reset to `0` ONLY when `rst_n == 0`.
- Transaction state (`state`, bit counter, shift registers, `spi_miso`) resets asynchronously whenever `spi_cs_n == 1` or `rst_n == 0`.

---

## 4. Edge Cases & Error Handling

| Case | Required Behavior |
| :--- | :--- |
| **Unlimited Burst (`X > REG_DEPTH`)** | Continuous bursts longer than `REG_DEPTH` (e.g., `X = 300` words) MUST wrap `cur_addr` cleanly modulo `REG_DEPTH` without hanging or stopping. |
| **Address Wrap-Around** | Starting a multi-word write/read near the end of address space (e.g., `addr = REG_DEPTH - 2`, `X = 5`) wraps `REG_DEPTH - 1 -> 0`. |
| **Early `spi_cs_n` Deassertion (Partial Word)** | If `spi_cs_n` rises to `1` mid-address, mid-opcode, or mid-data-word (before all `8 * N_BYTES` bits of the current write word arrive), the partial word MUST NOT corrupt `reg_mem[cur_addr]`, while all previously completed words in the burst remain committed; the next `spi_cs_n` falling edge starts a clean new transaction. |
| **Invalid Opcode** | Any `op` other than `8'h00` or `8'h01` leaves all registers untouched and keeps `spi_miso == 0`. |
| **Reset** | Asserting `rst_n = 0` asynchronously clears all `REG_DEPTH` registers to `0` and drives `spi_miso = 0`. |

---

## 5. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `spi_slave_reg`.
