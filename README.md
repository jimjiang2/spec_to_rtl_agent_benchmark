# RTL-Coding Benchmark (v4.0)

Automated **Spec-to-RTL** functional verification benchmark using **`cocotb + Synopsys VCS`**.
Designed to measure and strongly discriminate AI + Agent (Codex CLI, Antigravity, Claude Code CLI, etc.) and LLM iteration capability from fundamental protocol slaves all the way to **L5 Frontier IEEE-754 FMA, GF(2^8) Reed-Solomon FEC, Non-Blocking MSHR Cache, and Out-of-Order Tomasulo Execution Engines** — while keeping simulation fast (**~6.8 min** for all 17 tasks on VCS).

## Directory Layout

- `benchmark.yaml` — Global v4.0 task registry, tier difficulty weights, and defaults.
- `tasks/<task_id>/`
  - `spec.md` — Standalone Markdown specification + port table + protocol/microarchitecture contracts (**agent-visible**).
  - `task.yaml` — Task metadata, TB list, expected test counts, weights, timeouts.
  - `tb/` — Official **hidden** `cocotb + VCS` verification suite (`harness.sv`, `Makefile`, `testcase/tb1..tb4.py`).
  - `ref_rtl/` — Maintainer-only Golden Reference RTL (verified 100.00/100 on `cocotb + VCS`).
- `common/` — Shared cocotb helpers (`tb_utils.py`, `apb_driver.py`, `axilite_driver.py`).
- `harness/` — Automated workspace preparation, VCS runner, XML scorer, and run comparison CLI.
- `runs/<run_id>/` — Archived snapshots, compile/sim logs, `report.json`, and `report.md`.

## End-to-End Workflow

### 1. Prepare an Isolated Agent Workspace (No TB / Golden RTL Leakage)
```bash
python3 -m harness.prepare_workspace \
  --out /tmp/rtl_bench_ws/agent_modelX_v4 \
  --tasks all
```
Point your AI Agent (Codex / Antigravity / Claude Code CLI / etc.) at `/tmp/rtl_bench_ws/agent_modelX_v4`.
The agent reads `<task_id>/spec.md`, may run temporary VCS tests in `<task_id>/scratch/`, and delivers synthesizable `.sv`/`.v` files (and optional `rtl/filelist.f`) into `<task_id>/rtl/`.

### 2. Evaluate an Agent Submission with `cocotb + VCS`
```bash
python3 -m harness.run_eval \
  --run-id agent_modelX_v4 \
  --agent codex \
  --model modelX \
  --submission-dir /tmp/rtl_bench_ws/agent_modelX_v4
```

### 3. Self-Check Benchmark with Golden Reference RTL
```bash
python3 -m harness.run_eval --run-id ref_golden --use-ref-rtl
```

### 4. Compare Multiple Runs (Track LLM Iteration Progress)
```bash
python3 -m harness.compare_runs \
  --runs-dir runs/ \
  --baseline ref_golden \
  --out-md runs/leaderboard.md \
  --out-csv runs/leaderboard.csv
```

### 5. Debug a Single Task/TB Manually (Just Like `ref_rtl_verify_env_example`)
```bash
cd tasks/14_fp32_fma_unit/tb
make tc=tb1_smoke WAVE=1
```

## Scoring Rubric (v4.0)

Each task has 4 progressive cocotb testbenches:
- `tb1_smoke` (15%) — Reset state, CSR defaults, basic single-transaction smoke checks
- `tb2_protocol` (35%) — Full protocol modes, mandatory OOO / Hit-Under-Miss / FR-FCFS / rounding / burst contracts
- `tb3_corner_error` (30%) — Adversarial boundaries (tininess-after-rounding, >8 RS uncorrectable, MSHR/ROB saturation, stalls, error confinement, resets)
- `tb4_stress_rand` (20%) — Constrained-random stress (e.g. 2,200+ TestFloat FP32 vectors, randomized RS codewords, randomized OOO programs) vs independent Python golden oracle

Overall score (0–100) is the difficulty-weighted average across tiers:
- **`Base`** (`0.5`), **`L1`** (`0.8`), **`L2`** (`1.0`), **`L3`** (`1.5`), **`L4`** (`3.5`), **`L5`** (`5.0`)
- **L4 + L5 tasks account for `75.3%` (`30.5 / 40.5`)** of the total weighted score (**L5 alone = `49.4%`**).

## Task Catalog (v4.0 — 17 Tasks / 68 TBs / 259 Testcases)

| Task ID | Tier | Weight | Top Module | Summary |
| :--- | :---: | :---: | :--- | :--- |
| `01_uart_ctrl` | L2 | 1.0 | `uart_ctrl` | Industrial UART: 16× fractional baud, 3-sample majority-vote glitch rejection + `NOISE_ERR`, 5–8b width, 5 parity modes, auto `RTS/CTS`, Break gen/detect, RX timeout |
| `02_spi_master` | L2 | 1.0 | `spi_master` | Industrial QSPI Master: 4-phase (`CMD/ADDR/DUMMY/DATA`) 1/2/4-bit sequencer, 4 CPOL/CPHA modes, 4 CS + setup/hold, `ABORT`, live SCLK clock-gating backpressure |
| `03_i2c_master` | L2 | 1.0 | `i2c_master` | Industrial I2C/SMBus Master: 7/10-bit, Repeated START, clock stretching + timeout, multi-master arb lost, external bus-busy snoop, SMBus PEC CRC-8, 9-SCL `BUS_CLEAR` |
| `04_axi4_apb4_bridge` | L2 | 1.0 | `axi4_apb4_bridge` | Full AXI4 Burst (`FIXED/INCR/WRAP`, narrow/unaligned `SIZE`, 4-bit `ID`) ↔ 4-Slave APB4 Bridge, unmapped `DECERR`, cross-slave bursts, sticky `BRESP`, per-beat timeout |
| `05_spi_slave_reg` | Base | 0.5 | `spi_slave_reg` | Pure-`spi_sclk` 4-wire SPI Slave, parameterized CPOL/CPHA & `N_BYTES`, `addr(8*N)+op(8b)+data(8*N*X)` unlimited auto-inc burst |
| `06_i2c_slave_scl` | Base | 0.5 | `i2c_slave_scl` | Pure-`scl` 7-bit ID I2C Slave, 256×8b regs, auto-inc & Repeated START |
| `07_i2c_slave_sync` | Base | 0.5 | `i2c_slave_sync` | 36 MHz sync-`clk` 7-bit ID I2C Slave supporting up to 3 MHz `scl`, 256×8b regs, auto-inc & Sr |
| `08_async_pkt_fifo` | L3 | 1.5 | `async_pkt_fifo` | Dual-clock (`wr_clk`/`rd_clk`) packet-aware store-and-forward async AXI-Stream FIFO with Gray-code CDC & atomic bad-packet drop/rollback |
| `09_wb_cache_ctrl` | L3 | 1.5 | `wb_cache_ctrl` | 2-way set-associative Write-Back Cache Controller (16 sets, 16B lines, LRU, dirty WB, AXI4 bursts, coherent NC bypass, Flush/Invalidate) |
| `10_sg_axi4_dma` | L3 | 1.5 | `sg_axi4_dma` | 4-channel Scatter-Gather AXI4 DMA Engine (linked-list descriptors, arbitrary unaligned byte realignment, strict 4KB splitting, WRR, abort & `SLVERR` isolation) |
| `11_can20b_ctrl` | L4 | 3.5 | `can20b_ctrl` | Industrial CAN 2.0B Controller (11/29-bit Data/Remote, live 5-bit stuffing, CRC-15 `0x4599`, bitwise arb loss + seamless RX takeover, acceptance filter, TEC/REC Bus-Off) |
| `12_axi4_ooo_xbar` | L4 | 3.5 | `axi4_ooo_xbar` | 4×4 Full AXI4 Out-of-Order Crossbar (4 outstanding/master, strict same-ID ordering, mandatory diff-ID OOO overtaking past stalled slaves, strict W-order, `DECERR`) |
| `13_ddr_frfcfs_ctrl` | L4 | 3.5 | `ddr_frfcfs_ctrl` | 4-Bank Open-Page DDR/SDRAM FR-FCFS Scheduler (8-entry lookahead, mandatory row-hit overtaking, strict RAW/WAR/WAW hazards, cycle-exact JEDEC `tRCD/tRP/tRAS/tWR/tWTR/tRTW/tRFC` & `tREFI`) |
| `14_fp32_fma_unit` | L5 | 5.0 | `fp32_fma_unit` | Exact IEEE-754-2008 FP32 Fused Multiply-Add (`rnd(A*B+C)`, single rounding, all 5 RMs, full subnormals, 48b cancellation, tininess-after-rounding `UF`, 2,200+ TestFloat vectors) |
| `15_rs_fec_decoder` | L5 | 5.0 | `rs_fec_decoder` | Streaming Reed-Solomon `RS(255,239)` GF(2^8) Hardware FEC Decoder (16 syndromes, Berlekamp-Massey, Chien search, Forney error magnitudes, 0..8 byte correction & >8 uncorrectable detection) |
| `16_nb_cache_mshr` | L5 | 5.0 | `nb_cache_mshr` | Non-Blocking 2-Way Write-Back Cache with 4-Entry MSHR & 2-Entry Victim Write-Buffer (mandatory Hit-Under-Miss, OOO Miss-Under-Miss, MSHR coalescing + Store-to-Load forwarding, WB coherency) |
| `17_ooo_tomasulo_core` | L5 | 5.0 | `ooo_tomasulo_core` | Compact Out-of-Order Tomasulo Execution Engine (8-entry ROB, RAT with exact chained branch misprediction rollback, ALU/MUL/DIVU/LSQ, CDB wakeup, non-speculative Store commit & Store-to-Load forwarding) |
