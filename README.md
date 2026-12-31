![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# NusantaraCORE — Tiny Tapeout IHP 27a (	tihp27a)

Ultra-compact **RV32EM + Zicsr** microcontroller core (	t_um_nusantara_core) targeting the **Tiny Tapeout IHP 27a (ihp-sg13cmos5l)** shuttle in a 3x2 tile (636.96 x 313.74 um).

- [Read the project documentation](docs/info.md)
- Source repository: [Farrell-cs/NusantaraCORE](https://github.com/Farrell-cs/NusantaraCORE)

## Key Features
- **CPU**: Multi-cycle RV32EM + Zicsr core with an 8-bit shared ALU/MDU/CSR datapath, atomic mcycle, exception handling, and WFI low-noise sleep (uo_out[7]).
- **Memory**: Tiny Tapeout QSPI Flash (W25Q128JV) + PSRAM (APS6404L) Pmod controller (ui_in[0] = 1) with 24-bit Single-SPI RP2040/23LC1024 fallback (ui_in[0] = 0).
- **Pin Safety**: 2-FF async-assert/sync-release st_n synchronizer; uio_oe = 0x00 during reset; 2-FF synchronized ADC/EXT/TIMER interrupts (ui_in[3:1]) and GPIO inputs (ui_in[7:4]).