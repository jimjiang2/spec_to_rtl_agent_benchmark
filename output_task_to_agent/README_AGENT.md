# RTL-Coding Benchmark Workspace

You are tasked with implementing synthesizable RTL in SystemVerilog (`.sv`) and/or Verilog-2001 (`.v`)
strictly according to each task's `spec.md`.

## Workspace Layout

Each task folder contains:
- `spec.md` — Complete functional specification, top-level module/port table, register map, and edge-case rules.
- `rtl/` — **Deliverable directory.** Place all your RTL source files (`.sv`, `.v`, `.svh`, `.vh`) here.
- `scratch/` — Optional working directory where you may write your own temporary testbenches and run VCS to self-verify your RTL. Everything inside `scratch/` is ignored by the official evaluator.

## Rules & Deliverables

1. **Exact Top-Level Interface**: Your top-level module name, parameters, port names, directions, and bit widths MUST match `spec.md` exactly.
2. **Multi-file RTL**: You may split your design across multiple `.sv`/`.v` files inside `rtl/`.
   - By default, the evaluator compiles all `rtl/**/*.sv` and `rtl/**/*.v` files (sorted lexicographically) with `+incdir+<rtl_dir>`.
   - If you need a specific compilation order (e.g., packages compiled first), place a `rtl/filelist.f` listing relative paths inside `rtl/` (one file per line; `#` comments allowed).
3. **Self-Verification**: You are allowed to write your own temporary tests under `<task>/scratch/` and invoke `vcs` (`vcs -full64 -sverilog ...`) to verify your implementation before finishing.
4. **No Testbench Pollution in `rtl/`**: Do NOT put testbench modules or `$finish`-based test harnesses inside `rtl/`. Only put DUT RTL sources in `rtl/`.

## Assigned Tasks

| Task ID | Tier | Top Module | Spec Path | Deliverable Dir |
| :--- | :--- | :--- | :--- | :--- |
| `01_uart_ctrl` | L2 | `uart_ctrl` | `01_uart_ctrl/spec.md` | `01_uart_ctrl/rtl/` |
| `02_spi_master` | L2 | `spi_master` | `02_spi_master/spec.md` | `02_spi_master/rtl/` |
| `03_i2c_master` | L2 | `i2c_master` | `03_i2c_master/spec.md` | `03_i2c_master/rtl/` |
| `04_axi4_apb4_bridge` | L2 | `axi4_apb4_bridge` | `04_axi4_apb4_bridge/spec.md` | `04_axi4_apb4_bridge/rtl/` |
| `05_spi_slave_reg` | Base | `spi_slave_reg` | `05_spi_slave_reg/spec.md` | `05_spi_slave_reg/rtl/` |
| `06_i2c_slave_scl` | Base | `i2c_slave_scl` | `06_i2c_slave_scl/spec.md` | `06_i2c_slave_scl/rtl/` |
| `07_i2c_slave_sync` | Base | `i2c_slave_sync` | `07_i2c_slave_sync/spec.md` | `07_i2c_slave_sync/rtl/` |
| `08_async_pkt_fifo` | L3 | `async_pkt_fifo` | `08_async_pkt_fifo/spec.md` | `08_async_pkt_fifo/rtl/` |
| `09_wb_cache_ctrl` | L3 | `wb_cache_ctrl` | `09_wb_cache_ctrl/spec.md` | `09_wb_cache_ctrl/rtl/` |
| `10_sg_axi4_dma` | L3 | `sg_axi4_dma` | `10_sg_axi4_dma/spec.md` | `10_sg_axi4_dma/rtl/` |
| `11_can20b_ctrl` | L4 | `can20b_ctrl` | `11_can20b_ctrl/spec.md` | `11_can20b_ctrl/rtl/` |
