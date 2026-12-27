# RTL-Coding Benchmark Evaluation Report — `ref_golden`

## Run Metadata
- **Benchmark**: `rtl-coding-benchmark` v4.0
- **Timestamp**: `2026-12-26T07:26:19`
- **Agent / Model**: `golden` / `ref_rtl`
- **Mode**: `ref_golden` | **Seed**: `312`
- **Notes**: Full 17-task v4.0 Golden Reference verification

## Overall Summary

| Metric | Value |
| :--- | :--- |
| **Overall Weighted Score (Granular)** | **100.00 / 100** |
| **Overall Strict TB Score** | **100.00 / 100** |
| **Compile Rate** | 17/17 (100.0%) |
| **Full Task Pass Rate** | 17/17 (100.0%) |

## Per-Tier Breakdown

| Tier | Tasks | Compiled | Full Pass | Avg Score | Avg Strict Score |
| :--- | :---: | :---: | :---: | :---: | :---: |
| Base | 3 | 3/3 | 3/3 | 100.00 | 100.00 |
| L2 | 4 | 4/4 | 4/4 | 100.00 | 100.00 |
| L3 | 3 | 3/3 | 3/3 | 100.00 | 100.00 |
| L4 | 3 | 3/3 | 3/3 | 100.00 | 100.00 |
| L5 | 4 | 4/4 | 4/4 | 100.00 | 100.00 |

## Per-Task Breakdown

| Task | Tier | Weight | Compile | Score | Strict | Full Pass | TB Breakdown (passed/expected) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `01_uart_ctrl` | L2 | 1.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `02_spi_master` | L2 | 1.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `03_i2c_master` | L2 | 1.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `04_axi4_apb4_bridge` | L2 | 1.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `05_spi_slave_reg` | Base | 0.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:4/4(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `06_i2c_slave_scl` | Base | 0.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:4/4(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `07_i2c_slave_sync` | Base | 0.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `08_async_pkt_fifo` | L3 | 1.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:4/4(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `09_wb_cache_ctrl` | L3 | 1.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `10_sg_axi4_dma` | L3 | 1.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:4/4(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `11_can20b_ctrl` | L4 | 3.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `12_axi4_ooo_xbar` | L4 | 3.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `13_ddr_frfcfs_ctrl` | L4 | 3.5 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `14_fp32_fma_unit` | L5 | 5.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:5/5(pass), `tb4_stress_rand`:2/2(pass) |
| `15_rs_fec_decoder` | L5 | 5.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `16_nb_cache_mshr` | L5 | 5.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
| `17_ooo_tomasulo_core` | L5 | 5.0 | PASS | **100.00** | 100.00 | PASS | `tb1_smoke`:4/4(pass), `tb2_protocol`:5/5(pass), `tb3_corner_error`:4/4(pass), `tb4_stress_rand`:2/2(pass) |
