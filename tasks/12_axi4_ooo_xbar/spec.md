# Task 12: 4×4 Full AXI4 Out-of-Order Interleaved Crossbar (`axi4_ooo_xbar`)

## 1. Overview

Implement a **4-Master × 4-Slave Full AXI4 Out-of-Order Crossbar Interconnect** (`axi4_ooo_xbar`).
Unlike a simple blocking bus matrix, this crossbar supports **true 4×4 parallel concurrency**, up to **4 outstanding reads and 4 outstanding writes per master**, **strict AXI4 same-ID ordering** across different slaves, **mandatory different-ID out-of-order completion/overtaking** (a fast transaction on a different ID MUST overtake a stalled transaction to a slow slave), strict W-channel write data ordering per AW acceptance order, internal unmapped **`DECERR` (`2'b11`)** generation, fair round-robin arbitration, and deadlock-free handling under arbitrary AXI4 backpressure.

```text
   M0..M3 (4x AXI4 Masters, 4-bit ID)          S0..S3 (4x AXI4 Slaves, 6-bit ID)
  +-----------------------------------+       +-----------------------------------+
  | AW[3:0] (id/addr/len/size/burst)  |------>|  Per-Slave RR Arb + ID Prefixing  |
  | W [3:0] (data/strb/last)          |------>|    S_ID = {master_idx[1:0], M_ID} |
  | B [3:0] (bid/bresp)               |<------|  Per-Master Same-ID Order Tracker |
  | AR[3:0] (id/addr/len/size/burst)  |------>|    + W-Route & Slave-W-Owner FIFO |
  | R [3:0] (rid/rdata/rresp/rlast)   |<------|    + Unmapped DECERR Responder    |
  +-----------------------------------+       +-----------------------------------+
```

---

## 2. Parameters & Top-Level Interface Definition

**Top-level module name**: `axi4_ooo_xbar`

| Parameter | Default | Description |
| :--- | :---: | :--- |
| `NUM_MASTERS` | `4` | Number of upstream AXI4 masters (`M = 4`) |
| `NUM_SLAVES` | `4` | Number of downstream AXI4 slaves (`S = 4`) |
| `ADDR_WIDTH` | `32` | Address width (bits) |
| `DATA_WIDTH` | `32` | Data width (bits, 32-bit word) |
| `M_ID_WIDTH` | `4` | Upstream master AXI4 ID width |
| `S_ID_WIDTH` | `6` | Downstream slave AXI4 ID width (`M_ID_WIDTH + 2`) |
| `MAX_OUTSTANDING` | `4` | Max simultaneous outstanding reads (and writes) per master |

### Packed Port Convention
All multi-master and multi-slave ports are flattened packed vectors so both SystemVerilog and Verilog-2001 implementations compile cleanly:
- Master `m` (`0 <= m < 4`) occupies slice `[m*W +: W]` (1-bit signals use bit `[m]`).
- Slave `s` (`0 <= s < 4`) occupies slice `[s*W +: W]` (1-bit signals use bit `[s]`).

### Exact Module Header Reference
```systemverilog
module axi4_ooo_xbar #(
    parameter int NUM_MASTERS     = 4,
    parameter int NUM_SLAVES      = 4,
    parameter int ADDR_WIDTH      = 32,
    parameter int DATA_WIDTH      = 32,
    parameter int M_ID_WIDTH      = 4,
    parameter int S_ID_WIDTH      = 6,
    parameter int MAX_OUTSTANDING = 4
) (
    input  logic                                    clk,
    input  logic                                    rst_n,
    // Upstream Master Ports (Slave Interfaces of Crossbar)
    input  logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_awid,
    input  logic [NUM_MASTERS*ADDR_WIDTH-1:0]       m_awaddr,
    input  logic [NUM_MASTERS*8-1:0]                m_awlen,
    input  logic [NUM_MASTERS*3-1:0]                m_awsize,
    input  logic [NUM_MASTERS*2-1:0]                m_awburst,
    input  logic [NUM_MASTERS-1:0]                  m_awvalid,
    output logic [NUM_MASTERS-1:0]                  m_awready,
    input  logic [NUM_MASTERS*DATA_WIDTH-1:0]       m_wdata,
    input  logic [NUM_MASTERS*(DATA_WIDTH/8)-1:0]   m_wstrb,
    input  logic [NUM_MASTERS-1:0]                  m_wlast,
    input  logic [NUM_MASTERS-1:0]                  m_wvalid,
    output logic [NUM_MASTERS-1:0]                  m_wready,
    output logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_bid,
    output logic [NUM_MASTERS*2-1:0]                m_bresp,
    output logic [NUM_MASTERS-1:0]                  m_bvalid,
    input  logic [NUM_MASTERS-1:0]                  m_bready,
    input  logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_arid,
    input  logic [NUM_MASTERS*ADDR_WIDTH-1:0]       m_araddr,
    input  logic [NUM_MASTERS*8-1:0]                m_arlen,
    input  logic [NUM_MASTERS*3-1:0]                m_arsize,
    input  logic [NUM_MASTERS*2-1:0]                m_arburst,
    input  logic [NUM_MASTERS-1:0]                  m_arvalid,
    output logic [NUM_MASTERS-1:0]                  m_arready,
    output logic [NUM_MASTERS*M_ID_WIDTH-1:0]       m_rid,
    output logic [NUM_MASTERS*DATA_WIDTH-1:0]       m_rdata,
    output logic [NUM_MASTERS*2-1:0]                m_rresp,
    output logic [NUM_MASTERS-1:0]                  m_rlast,
    output logic [NUM_MASTERS-1:0]                  m_rvalid,
    input  logic [NUM_MASTERS-1:0]                  m_rready,
    // Downstream Slave Ports (Master Interfaces of Crossbar)
    output logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_awid,
    output logic [NUM_SLAVES*ADDR_WIDTH-1:0]        s_awaddr,
    output logic [NUM_SLAVES*8-1:0]                 s_awlen,
    output logic [NUM_SLAVES*3-1:0]                 s_awsize,
    output logic [NUM_SLAVES*2-1:0]                 s_awburst,
    output logic [NUM_SLAVES-1:0]                   s_awvalid,
    input  logic [NUM_SLAVES-1:0]                   s_awready,
    output logic [NUM_SLAVES*DATA_WIDTH-1:0]        s_wdata,
    output logic [NUM_SLAVES*(DATA_WIDTH/8)-1:0]    s_wstrb,
    output logic [NUM_SLAVES-1:0]                   s_wlast,
    output logic [NUM_SLAVES-1:0]                   s_wvalid,
    input  logic [NUM_SLAVES-1:0]                   s_wready,
    input  logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_bid,
    input  logic [NUM_SLAVES*2-1:0]                 s_bresp,
    input  logic [NUM_SLAVES-1:0]                   s_bvalid,
    output logic [NUM_SLAVES-1:0]                   s_bready,
    output logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_arid,
    output logic [NUM_SLAVES*ADDR_WIDTH-1:0]        s_araddr,
    output logic [NUM_SLAVES*8-1:0]                 s_arlen,
    output logic [NUM_SLAVES*3-1:0]                 s_arsize,
    output logic [NUM_SLAVES*2-1:0]                 s_arburst,
    output logic [NUM_SLAVES-1:0]                   s_arvalid,
    input  logic [NUM_SLAVES-1:0]                   s_arready,
    input  logic [NUM_SLAVES*S_ID_WIDTH-1:0]        s_rid,
    input  logic [NUM_SLAVES*DATA_WIDTH-1:0]        s_rdata,
    input  logic [NUM_SLAVES*2-1:0]                 s_rresp,
    input  logic [NUM_SLAVES-1:0]                   s_rlast,
    input  logic [NUM_SLAVES-1:0]                   s_rvalid,
    output logic [NUM_SLAVES-1:0]                   s_rready
);
```

---

## 3. Address Map & Unmapped `DECERR`

| Address Range | `addr[31:16]` | Destination |
| :--- | :---: | :--- |
| `0x0000_0000` – `0x0000_FFFF` | `16'h0000` | Slave 0 |
| `0x0001_0000` – `0x0001_FFFF` | `16'h0001` | Slave 1 |
| `0x0002_0000` – `0x0002_FFFF` | `16'h0002` | Slave 2 |
| `0x0003_0000` – `0x0003_FFFF` | `16'h0003` | Slave 3 |
| `>= 0x0004_0000` | `>= 16'h0004` | **Unmapped → `DECERR (2'b11)`** |

- Unmapped requests MUST **NOT** assert `s_awvalid`, `s_wvalid`, or `s_arvalid` on any slave port!
- Unmapped reads return `arlen + 1` beats with `m_rid == m_arid`, `m_rdata == 32'h0`, `m_rresp == 2'b11`, and `m_rlast == 1` on the final beat.
- Unmapped writes accept all `W` beats through `m_wlast == 1` and return `m_bid == m_awid`, `m_bresp == 2'b11`.

---

## 4. Mandatory Microarchitectural & AXI4 Ordering Contracts

### 4.1 ID Prefixing & Stripping
- Downstream slave IDs carry the originating master index in the top 2 bits:
  `s_awid = {master_idx[1:0], m_awid}`, `s_arid = {master_idx[1:0], m_arid}`.
- Upstream responses strip the top 2 bits to route back to `master_idx = s_bid[5:4]` (or `s_rid[5:4]`) with `m_bid = s_bid[3:0]` (or `m_rid = s_rid[3:0]`).

### 4.2 Mandatory Different-ID Out-of-Order Overtaking (Non-Blocking!)
- Each master MUST support up to `MAX_OUTSTANDING = 4` simultaneous outstanding reads and `4` simultaneous outstanding writes.
- **Reads**: If Master `m` issues Read A (`ARID = X`) to a slow Slave `S_slow` (stalled for 30+ cycles) and then issues Read B (`ARID = Y`, **`Y != X`**) to a fast Slave `S_fast`, the crossbar **MUST** accept Read B and return Read B's `R` beats (`RID = Y`) to Master `m` **BEFORE** `S_slow` releases Read A!
- **Writes**: If Master `m` issues Write A (`AWID = X`) to `S_slow` (whose `B` response is stalled for 30+ cycles) and then issues Write B (`AWID = Y`, **`Y != X`**) to `S_fast`, the crossbar **MUST** accept Write B (`AW` + `W`) and return `BID = Y` to Master `m` **BEFORE** `S_slow` releases `BID = X`!

### 4.3 Strict AXI4 Same-ID Ordering Across Different Slaves
- If Master `m` issues Transaction A (`ID = X`) to Slave `S_slow` and then issues Transaction B (**same `ID = X`**) to a **different** target (`S_fast` or unmapped `DECERR`), Transaction B **MUST NOT** return its response before Transaction A completes!
- Blocking/stalling the issue of Transaction B on `AR`/`AW` until all earlier outstanding transactions with the same `ID = X` to a different target have completed is the standard deadlock-free mechanism.
- Same-ID transactions to the **same** slave may be pipelined (AXI4 slaves guarantee in-order completion per ID) or serialized cleanly.

### 4.4 True 4×4 Parallel Concurrency & Fair Arbitration
- Independent master-slave pairs (`M0→S0`, `M1→S1`, `M2→S2`, `M3→S3`) MUST execute concurrently without blocking each other.
- When multiple masters contend for the same slave (`AW`, `AR`), or multiple slaves return responses (`B`, `R`) to the same master, arbitration MUST be **fair round-robin** (no starvation).

### 4.5 Strict W-Channel Ordering & Deadlock Freedom
- For each slave `s`, `W` beats MUST be delivered strictly in the order that `AW` handshakes were accepted at slave `s` (no illegal write data interleaving between masters on the same slave).
- Cross-traffic patterns (e.g., `M0` issuing `AW→S0` then `AW→S1` while `M1` issues `AW→S1` then `AW→S0`) MUST complete without deadlock.

### 4.6 AXI4 Stability & Reset Rules
- On asynchronous `rst_n == 0`: all `*valid` and `*ready` outputs MUST be `0`.
- **Stability under stall**: Once any output `*valid` (`s_awvalid`, `s_wvalid`, `s_arvalid`, `m_bvalid`, `m_rvalid`) is asserted `1`, it MUST remain `1` with identical payload (`id`, `addr`, `len`, `data`, `resp`, `last`, etc.) until the corresponding `*ready` is sampled `1` on `posedge clk`!
- No combinational `*valid → *ready` loops.

---

## 5. Verification Expectations
1. **`tb1_smoke`**: Reset state, all 4×4 master-to-slave single R/W, multi-beat `INCR` burst, unmapped `DECERR` W/R.
2. **`tb2_protocol`**: True 4×4 parallel timing test, **mandatory different-ID out-of-order Read & Write overtaking past a 35-cycle stalled slave**, **strict same-ID ordering across slow & fast slaves**, multi-master fair round-robin arbitration, W-channel ordering across interleaved multi-master AW bursts.
3. **`tb3_corner_error`**: 4-deep outstanding saturation, heavy `BREADY`/`RREADY`/`WREADY` stalls with strict AXI payload stability monitor, `SLVERR` + `DECERR` isolation, mid-burst async reset recovery.
4. **`tb4_stress_rand`**: 4-master concurrent randomized bursts with mixed IDs, variable slave latencies (0..18 cycles), `SLVERR`/`DECERR`, and circular cross-slave AW stress vs golden memory scoreboard.
