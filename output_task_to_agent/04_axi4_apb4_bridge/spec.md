# Task 04: Full AXI4 Burst to 4-Slave APB4 Protocol Bridge (`axi4_apb4_bridge`)

## 1. Overview

Implement an AMBA **Full AXI4 Slave to 4-Slave APB4 Master Protocol Bridge** (`axi4_apb4_bridge`).
The bridge converts 32-bit **AXI4 burst transactions** (`FIXED`, `INCR`, `WRAP`, narrow/unaligned `SIZE`, 4-bit transaction `ID` echoing, `WLAST`/`RLAST`) into strictly compliant **4-slave APB4 transactions** (`m_apb_psel[3:0]`), supporting independent `AW`/`W` arrival ordering, starvation-free R/W arbitration, unmapped-address **`DECERR`** (without asserting any `psel`), cross-slave boundary bursts, sticky write burst error aggregation (`OKAY < SLVERR < DECERR`), arbitrary `PREADY`/`BREADY`/`RREADY` backpressure, and per-beat APB hang timeout recovery.

```text
     Full AXI4 Slave                                          4-Slave APB4 Master
  +--------------------+    +-----------------------------+    +------------------+
  | AW (id/addr/len/   |--->| Independent AW / W / AR     |    | m_apb_psel[3:0]  |
  |     size/burst/prot)    |   Channel Buffers           |--->| m_apb_penable    |
  | W  (data/strb/last)|--->| Fair Round-Robin R/W Arb    |    | m_apb_paddr/prot |
  | B  (bid/bresp)     |<---| Burst Addr Gen (FIX/INC/WRP)|    | m_apb_pwdata/strb|
  | AR (id/addr/len/   |--->| 4-Slave Decoder + DECERR    |<---| m_apb_pready[3:0]|
  |     size/burst/prot)    | APB4 FSM + Per-Beat Timeout |    | m_apb_prdata[127:0]
  | R  (rid/data/resp/ |<---|                             |    | m_apb_pslverr[3:0]
  |     rlast)         |    +-----------------------------+    +------------------+
  +--------------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `axi4_apb4_bridge`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `ADDR_WIDTH` | `32` | Address bus width (bits) |
| `DATA_WIDTH` | `32` | Data bus width (bits, 32-bit word) |
| `ID_WIDTH` | `4` | AXI4 transaction ID width (`awid`, `bid`, `arid`, `rid`) |
| `NUM_SLAVES` | `4` | Number of downstream APB4 slaves (`4`) |
| `APB_TIMEOUT_CYCLES` | `64` | Max cycles in APB ACCESS with `pready == 0` before aborting beat with `SLVERR` (`0` = disabled) |

### Exact Module Header Reference
```systemverilog
module axi4_apb4_bridge #(
    parameter int ADDR_WIDTH         = 32,
    parameter int DATA_WIDTH         = 32,
    parameter int ID_WIDTH           = 4,
    parameter int NUM_SLAVES         = 4,
    parameter int APB_TIMEOUT_CYCLES = 64
) (
    input  logic                              clk,
    input  logic                              rst_n,
    // Full AXI4 Slave
    input  logic [ID_WIDTH-1:0]               s_axi_awid,
    input  logic [ADDR_WIDTH-1:0]             s_axi_awaddr,
    input  logic [7:0]                        s_axi_awlen,
    input  logic [2:0]                        s_axi_awsize,
    input  logic [1:0]                        s_axi_awburst,
    input  logic [2:0]                        s_axi_awprot,
    input  logic                              s_axi_awvalid,
    output logic                              s_axi_awready,
    input  logic [DATA_WIDTH-1:0]             s_axi_wdata,
    input  logic [DATA_WIDTH/8-1:0]           s_axi_wstrb,
    input  logic                              s_axi_wlast,
    input  logic                              s_axi_wvalid,
    output logic                              s_axi_wready,
    output logic [ID_WIDTH-1:0]               s_axi_bid,
    output logic [1:0]                        s_axi_bresp,
    output logic                              s_axi_bvalid,
    input  logic                              s_axi_bready,
    input  logic [ID_WIDTH-1:0]               s_axi_arid,
    input  logic [ADDR_WIDTH-1:0]             s_axi_araddr,
    input  logic [7:0]                        s_axi_arlen,
    input  logic [2:0]                        s_axi_arsize,
    input  logic [1:0]                        s_axi_arburst,
    input  logic [2:0]                        s_axi_arprot,
    input  logic                              s_axi_arvalid,
    output logic                              s_axi_arready,
    output logic [ID_WIDTH-1:0]               s_axi_rid,
    output logic [DATA_WIDTH-1:0]             s_axi_rdata,
    output logic [1:0]                        s_axi_rresp,
    output logic                              s_axi_rlast,
    output logic                              s_axi_rvalid,
    input  logic                              s_axi_rready,
    // 4-Slave APB4 Master (packed slave return vectors)
    output logic [ADDR_WIDTH-1:0]             m_apb_paddr,
    output logic [2:0]                        m_apb_pprot,
    output logic [NUM_SLAVES-1:0]             m_apb_psel,
    output logic                              m_apb_penable,
    output logic                              m_apb_pwrite,
    output logic [DATA_WIDTH-1:0]             m_apb_pwdata,
    output logic [DATA_WIDTH/8-1:0]           m_apb_pstrb,
    input  logic [NUM_SLAVES-1:0]             m_apb_pready,
    input  logic [NUM_SLAVES*DATA_WIDTH-1:0]  m_apb_prdata,
    input  logic [NUM_SLAVES-1:0]             m_apb_pslverr
);
```

- **Packed APB4 Return Mapping**: Slave `k` (`0 <= k < NUM_SLAVES`) drives `m_apb_pready[k]`, `m_apb_pslverr[k]`, and `m_apb_prdata[k*DATA_WIDTH +: DATA_WIDTH]`.

---

## 3. Address Map & Decode Rules

Each beat's address `beat_addr` is decoded independently into one of 4 × 64 KB APB4 slave windows:

| Address Range | `beat_addr[31:16]` | Target | `m_apb_psel[3:0]` |
| :--- | :---: | :--- | :---: |
| `0x0000_0000` – `0x0000_FFFF` | `16'h0000` | APB Slave 0 | `4'b0001` |
| `0x0001_0000` – `0x0001_FFFF` | `16'h0001` | APB Slave 1 | `4'b0010` |
| `0x0002_0000` – `0x0002_FFFF` | `16'h0002` | APB Slave 2 | `4'b0100` |
| `0x0003_0000` – `0x0003_FFFF` | `16'h0003` | APB Slave 3 | `4'b1000` |
| `>= 0x0004_0000` | `>= 16'h0004` | **Unmapped** | `4'b0000` (**`DECERR = 2'b11`**) |

- **APB Word Alignment**: `m_apb_paddr` drives `{beat_addr[ADDR_WIDTH-1:2], 2'b00}` (word-aligned) for all mapped beats; byte lane selection is carried by `m_apb_pstrb` (`s_axi_wstrb` for writes; **`4'b0000` for reads**).
- **Unmapped Beats**: The bridge MUST **NOT** assert any `m_apb_psel` bit or `m_apb_penable`.
  - For reads: returns `s_axi_rresp = 2'b11` (`DECERR`), `s_axi_rdata = 32'h0`.
  - For writes: does not issue an APB transfer, continues accepting all remaining `W` beats through `WLAST`, and records `DECERR` (`2'b11`) in the burst's write response.
- **Cross-Slave Bursts**: An `INCR` burst crossing `0x0000_FFFC → 0x0001_0000` (or `0x0003_FFFC → 0x0004_0000`) MUST switch `m_apb_psel` (or return `DECERR`) seamlessly on a per-beat basis.

---

## 4. AXI4 Burst, Handshake, & Error Semantics

### 4.1 Burst Address Generation (`FIXED`, `INCR`, `WRAP`)
Let `eff_size = (size > 3'd2) ? 3'd2 : size` and `num_bytes = 1 << eff_size` (1, 2, or 4 bytes).
- **Beat 0**: `beat_addr = start_addr`.
- **Beat `k+1`** (from `cur_addr`):
  - `aligned_next = (cur_addr & ~(num_bytes - 1)) + num_bytes`.
  - **`FIXED` (`2'b00`)**: `next_addr = cur_addr` (every beat accesses the same address).
  - **`INCR` (`2'b01`)**: `next_addr = aligned_next`.
  - **`WRAP` (`2'b10`)**: `wrap_size = (len + 1) * num_bytes` (power-of-2 for `len ∈ {1, 3, 7, 15}`), `wrap_mask = wrap_size - 1`, `next_addr = (cur_addr & ~wrap_mask) | (aligned_next & wrap_mask)`.
  - **Reserved (`2'b11`)**: Do not issue APB accesses; drain all `W` beats (for writes) and return `SLVERR` (`2'b10`).

### 4.2 Channel Independence, ID Echoing, and Backpressure
- **Deadlock-Free `AW`/`W`**: `s_axi_awready` MUST NOT depend on `s_axi_wvalid`, and `s_axi_wready` MUST NOT depend on `s_axi_awvalid`. Write bursts MUST work whether `AW` arrives before `W`, `W` beat 0 arrives before `AW`, or both arrive simultaneously.
- **No Combinational Valid/Ready Loops**: `s_axi_bvalid` must not depend combinationally on `s_axi_bready`; `s_axi_rvalid` must not depend combinationally on `s_axi_rready`.
- **ID Echoing**: `s_axi_bid` MUST match `s_axi_awid`; `s_axi_rid` MUST match `s_axi_arid` on every beat of the read burst.
- **RLAST**: `s_axi_rlast` MUST be `1` ONLY on the final beat (`beat == arlen`) of a read burst.
- **Stability Under Stall**: While `s_axi_bvalid && !s_axi_bready`, `s_axi_bid` and `s_axi_bresp` MUST remain stable. While `s_axi_rvalid && !s_axi_rready`, `s_axi_rid`, `s_axi_rdata`, `s_axi_rresp`, and `s_axi_rlast` MUST remain stable.
- **Fair Round-Robin R/W Arbitration**: When both a read burst and a write burst are ready, alternate priority so neither channel starves.

### 4.3 Response Aggregation & APB4 Compliance
- **APB4 Two-Phase Protocol**:
  - SETUP phase (1 cycle): one-hot `m_apb_psel[k] = 1`, `m_apb_penable = 0`.
  - ACCESS phase (`>= 1` cycles): `m_apb_psel[k] = 1`, `m_apb_penable = 1`, with `paddr`, `pprot`, `pwrite`, `pwdata`, `pstrb` held completely constant until `m_apb_pready[k] == 1` (or timeout).
  - On reads, `m_apb_pstrb` MUST be `4'b0000`.
- **Sticky Write Burst `BRESP` Priority**:
  - All beats `OKAY` → `s_axi_bresp = 2'b00` (`OKAY`).
  - At least one beat `SLVERR` (`pslverr` or timeout) and no `DECERR` → `s_axi_bresp = 2'b10` (`SLVERR`).
  - At least one beat unmapped (`DECERR`) → `s_axi_bresp = 2'b11` (`DECERR`) — highest error precedence.
- **Per-Beat APB Hang Timeout**:
  - When `APB_TIMEOUT_CYCLES > 0`, if `m_apb_psel[k] && m_apb_penable && !m_apb_pready[k]` persists for `APB_TIMEOUT_CYCLES` consecutive cycles, abort that APB beat cleanly (deassert `m_apb_psel = 4'b0000`, `m_apb_penable = 1'b0`), record `SLVERR (2'b10)` for that beat, and continue cleanly with remaining beats / subsequent transactions!

---

## 5. Reset Behavior
- On asynchronous `rst_n == 0`: `m_apb_psel = 4'b0000`, `m_apb_penable = 1'b0`, `s_axi_bvalid = 1'b0`, `s_axi_rvalid = 1'b0`, `s_axi_awready = 1'b0`, `s_axi_wready = 1'b0`, `s_axi_arready = 1'b0`.

---

## 6. Verification Expectations
1. **`tb1_smoke`**: Reset pin levels, single-beat W/R across all 4 APB4 slaves, ID/`PSTRB`/`PPROT` propagation, 4-beat `INCR` burst.
2. **`tb2_protocol`**: `FIXED`/`INCR`/`WRAP` address wrapping, narrow/unaligned `SIZE`, cross-slave `INCR` burst, `AW`-first/`W`-first/simultaneous arrival + fair R/W arbitration, strict APB4 protocol monitor.
3. **`tb3_corner_error`**: Unmapped `DECERR` (no `psel`, drains `W` through `WLAST`), sticky `BRESP` precedence & per-beat `RRESP`, `PREADY`/`BREADY`/`RREADY` backpressure, per-beat APB timeout & recovery, mid-burst async reset.
4. **`tb4_stress_rand`**: Randomized interleaved `FIXED`/`INCR`/`WRAP` bursts across 4 APB4 slaves + unmapped addresses with random wait states, backpressure, and `PSLVERR` injection vs golden memory scoreboard.
