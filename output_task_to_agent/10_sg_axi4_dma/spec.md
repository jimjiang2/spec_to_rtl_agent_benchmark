# Task 10: 4-Channel Scatter-Gather AXI4 DMA Engine (`sg_axi4_dma`)

## 1. Overview

Implement a **4-Channel Scatter-Gather AXI4 DMA Engine** (`sg_axi4_dma`) configured via an **APB4 slave** CSR interface and transferring data through a **Full AXI4 Master** interface.

Key hardware requirements:
1. **4 Independent Scatter-Gather Channels (`ch = 0..3`)**: Each channel walks an in-memory linked list of 16-byte descriptors (`SRC_ADDR`, `DST_ADDR`, `CTRL_LEN`, `NEXT_DESC`) until `NEXT_DESC == 32'h0`.
2. **Arbitrary Unaligned Byte-Lane Realignment**: Both `SRC_ADDR` and `DST_ADDR` may have **any byte alignment** (`[1:0] ∈ {0, 1, 2, 3}`, independent of each other) and arbitrary `BYTE_LEN` (`1..65535`). Writes MUST generate exact byte strobes (`m_axi_wstrb`) so **zero neighboring bytes outside `[DST_ADDR, DST_ADDR + BYTE_LEN)` are ever overwritten**.
3. **Strict AXI4 4KB Boundary & `MAX_BURST` Burst Splitting**:
   - Every AXI4 read (`AR`) and write (`AW`) burst MUST respect `awlen/arlen <= MAX_BURST` (`<= 15`).
   - **NO single AXI4 burst may EVER cross a 4KB (`0x1000`) address boundary.**
4. **Weighted Round-Robin (WRR) Channel Arbitration**: Active channels are interleaved per chunk proportionally to their configured `WEIGHT` (`1..15`), preventing starvation.
5. **Channel Isolation on `ABORT` and `SLVERR`**: Aborting or encountering an AXI4 `SLVERR` on one channel stops only that channel (setting `CH_ERR[ch]` on error) without corrupting or halting the other 3 channels.

---

## 2. Top-Level Module & Interface Definition

**Top-level module name**: `sg_axi4_dma` (no required parameters).

```systemverilog
module sg_axi4_dma (
    input  logic        clk,
    input  logic        rst_n,
    // APB4 Slave CSR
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
    // Full AXI4 Master (32-bit data/addr)
    output logic [31:0] m_axi_awaddr,
    output logic [7:0]  m_axi_awlen,
    output logic [2:0]  m_axi_awsize,
    output logic [1:0]  m_axi_awburst,
    output logic        m_axi_awvalid,
    input  logic        m_axi_awready,
    output logic [31:0] m_axi_wdata,
    output logic [3:0]  m_axi_wstrb,
    output logic        m_axi_wlast,
    output logic        m_axi_wvalid,
    input  logic        m_axi_wready,
    input  logic [1:0]  m_axi_bresp,
    input  logic        m_axi_bvalid,
    output logic        m_axi_bready,
    output logic [31:0] m_axi_araddr,
    output logic [7:0]  m_axi_arlen,
    output logic [2:0]  m_axi_arsize,
    output logic [1:0]  m_axi_arburst,
    output logic        m_axi_arvalid,
    input  logic        m_axi_arready,
    input  logic [31:0] m_axi_rdata,
    input  logic [1:0]  m_axi_rresp,
    input  logic        m_axi_rlast,
    input  logic        m_axi_rvalid,
    output logic        m_axi_rready,
    // Interrupt
    output logic        irq
);
```

- All AXI4 bursts use `m_axi_awsize = 3'b010` (4 bytes/beat), `m_axi_arsize = 3'b010`, `m_axi_awburst = 2'b01` (`INCR`), `m_axi_arburst = 2'b01` (`INCR`), and word-aligned `m_axi_awaddr[1:0] == 2'b00` / `m_axi_araddr[1:0] == 2'b00`.
- APB4 slave completes in zero wait-states (`pready = 1'b1`, `pslverr = 1'b0`), respecting `pstrb[3:0]`.
- `irq = |(INT_STAT & INT_EN)`.

---

## 3. In-Memory Linked-List Descriptor Format (16 Bytes, Word-Aligned)

Each descriptor occupies 4 consecutive 32-bit words starting at a word-aligned `DESC_ADDR` (4-beat AXI4 read, `arlen = 3`, guaranteed not to cross a 4KB boundary):

| Offset | Field | Description |
| :---: | :--- | :--- |
| `+0x00` | `SRC_ADDR[31:0]` | Source byte address (arbitrary alignment `[1:0]`) |
| `+0x04` | `DST_ADDR[31:0]` | Destination byte address (arbitrary alignment `[1:0]`) |
| `+0x08` | `CTRL_LEN[31:0]` | `[15:0]` `BYTE_LEN` (`0` = empty/skip; `1..65535` bytes); `[19:16]` `MAX_BURST` (`awlen/arlen <= MAX_BURST`, `0..15`); `[31]` `IRQ_ON_DESC` (set `CH_DONE[ch]` when this descriptor completes) |
| `+0x0C` | `NEXT_DESC[31:0]` | Address of next 16B descriptor in chain (`32'h0` terminates chain and sets `CH_DONE[ch]`) |

---

## 4. Register Map (APB4 CSR)

### Global Registers
| Offset | Name | Access | Reset | Bitfields |
| :---: | :--- | :---: | :---: | :--- |
| `0x00` | `GLB_CTRL` | RW | `0x0` | `[0]` `DMA_EN` (global enable; `0` pauses launching new channels) |
| `0x04` | `INT_EN` | RW | `0x0` | `[3:0]` `CH_DONE_IE[3:0]`, `[7:4]` `CH_ERR_IE[3:0]` |
| `0x08` | `INT_STAT` | W1C | `0x0` | `[3:0]` `CH_DONE[3:0]`, `[7:4]` `CH_ERR[3:0]` (HW set wins same-cycle W1C race) |
| `0x0C` | `CH_STATUS` | RO | `0x0` | `[3:0]` `CH_BUSY[3:0]` (`1` while channel `ch` is active) |

### Per-Channel Registers (`ch = 0..3`, base = `0x20 + ch * 0x10`)
| Offset | Name | Access | Reset | Bitfields |
| :---: | :--- | :---: | :---: | :--- |
| `base+0x00` | `CH_DESC_PTR` | RW | `0x0` | `[31:0]` Current/head descriptor byte address |
| `base+0x04` | `CH_CTRL` | RW/WO | `0x10` | `[0]` `START` (WO, self-clearing: start channel if `DMA_EN && !CH_BUSY[ch]`, resets `CH_XFER_BYTES` to `0`); `[1]` `ABORT` (WO, self-clearing: gracefully stop channel after current burst without setting `CH_DONE`); `[7:4]` `WEIGHT` (RW, reset `4'd1`, WRR quantum `1..15`; `0` treated as `1`) |
| `base+0x08` | `CH_XFER_BYTES` | RO | `0x0` | `[31:0]` Cumulative bytes transferred by channel `ch` since last `START` |

---

## 5. Arbitration, Splitting & Error Rules

1. **Chunking & WRR Arbitration**:
   - An active channel transfers data in chunks of up to `min(rem_bytes, (MAX_BURST + 1) * 4, 60)` bytes per chunk (read chunk -> write chunk).
   - When a channel wins arbitration, it executes up to `WEIGHT` consecutive chunks (or fewer if its descriptor finishes/aborts/errors), then yields to the next active channel in round-robin order (`(ch + 1) % 4`).
2. **4KB Boundary Splitting**:
   - Every AXI4 read (`AR`) and write (`AW`) burst MUST be clamped so `(addr[11:0] + (len + 1) * 4) <= 4096`.
3. **Zero-Length Descriptor**:
   - If `BYTE_LEN == 0`, perform no data read/write; honor `IRQ_ON_DESC` and advance to `NEXT_DESC` (or finish if `NEXT_DESC == 0`).
4. **AXI4 Error (`SLVERR` / `DECERR`)**:
   - Any non-OKAY `m_axi_rresp` (during descriptor fetch or data read) or `m_axi_bresp` (during data write) immediately terminates **only** the faulting channel, clears `CH_BUSY[ch]`, sets `INT_STAT.CH_ERR[ch] = 1` (does NOT set `CH_DONE[ch]`), and leaves all other active channels running cleanly.
5. **Channel Abort (`CH_CTRL.ABORT = 1`)**:
   - Sets a pending abort flag for channel `ch`. If channel `ch` is queued (not currently on AXI), it clears `CH_BUSY[ch]` immediately; if currently mid-chunk on AXI, it finishes any in-flight AXI4 burst cleanly (preserving AXI4 protocol compliance!) then clears `CH_BUSY[ch]` without setting `CH_DONE[ch]` or `CH_ERR[ch]`.

---

## 6. Deliverables

Place your synthesizable RTL files (`.sv` and/or `.v`) in `rtl/` with top-level module `sg_axi4_dma`.
