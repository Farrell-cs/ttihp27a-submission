## How it works

`tt_um_nusantara_core` is an RV32EM + Zicsr CPU core designed for Tiny Tapeout (3x2 tiles) with an external QSPI Flash/PSRAM Pmod controller, Single-SPI fallback mode, an 8N1 UART TX/RX serial console compatible with Tiny Tapeout's demo board (`uo[4]` TX / `ui[3]` RX), 2-FF synchronized external interrupts, WFI low-noise sleep output, and MMIO GPIO at `0x4000_0000`.

- **Reset & Pin Safety**: `rst_n` passes through a 2-FF async-assert, synchronous-release reset synchronizer (`rst_n_sync`) gated by `ena` and driving hardware `RESET_B` on all registers. While in reset or deselected (`ena = 0`), `uio_oe` is forced to `8'h00` so an external RP2040 or programmer can access the QSPI Pmod without bus contention, and `uo[4]` (`uart_tx`) idles high.
- **UART Console (`0x4000_0004..0x4000_000C`)**: Full-duplex 8N1 UART mapped to the standard Tiny Tapeout demo-board UART bridge (`uo[4]` TX, `ui[3]` RX) so `TinyTapeout/tt-riscv`'s `tools/uart_console.py` works out of the box. Registers: `0x4000_0000` GPIO/pin status (`W[5:0]` -> `uo[6:5,3:0]`), `0x4000_0004` `UART_DATA` (write TX byte / read & pop RX byte), `0x4000_0008` `UART_STATUS` (`[2]=rx_overrun`, `[1]=rx_valid`, `[0]=tx_busy`; write clears `rx_overrun`), and `0x4000_000C` `UART_DIV` (12-bit baud divider; `0` selects default `434` = `115200` baud at `50 MHz`).
- **QSPI Bring-Up (`ui_in[0] = 1`)**: After reset release, the controller waits `8000` cycles (160 µs at 50 MHz) and sends the `APS6404L` PSRAM power-on reset sequence (`0x66` RSTEN, `0x99` RST) on `CS1_N` (`uio[6]`). Flash `0xEB` reads on `CS0_N` (`uio[0]`) explicitly drive `M7:M0 = 0xFF` for 2 clocks before 4 Hi-Z dummy clocks to prevent Continuous Read Mode lockup on `W25Q128JV` Flash (ensure non-volatile `QE = 1` is programmed on blank Flash parts). Data is sampled on the falling edge of `SCK` (`clk/2`, 40 ns round-trip window), `CS_N` holds low for 1 full `clk` cycle after `SCK` falls before deasserting, and `SD[3:0]` stay Hi-Z during idle and `CS_N` turnaround. Note: to stay within the `APS6404L` `tCEM` refresh limit (8 µs typ / 4 µs > 85 °C), clock the chip at **>= 8 MHz** (>= 15 MHz above 85 °C) when using PSRAM.
- **Single-SPI Fallback (`ui_in[0] = 0`)**: Uses standard 24-bit-addressed `0x03` read / `0x02` write on `CS0_N` with a 64 KB Flash (`0x00_0000`) / 64 KB RAM (`0x01_0000`) split (`addr[29]` mapped to bit 16) so both an RP2040 emulator and a physical 128 KB `23LC1024` SRAM operate without address aliasing.

## How to test

1. Program `tt_firmware.hex` into the QSPI Flash on the Tiny Tapeout QSPI Pmod (or emulate it via the RP2040 in Single-SPI mode with `ui_in[0] = 0`).
2. Set `ui_in[0] = 1` for QSPI Pmod mode (or `0` for Single-SPI fallback), `ui_in[3] = 1` (UART RX idle high), and `ui_in[7:5] = 3'h6`.
3. Release `rst_n` high at up to 50 MHz (or open the demo-board console with `uart_console.py` on `uo[4]` TX / `ui[3]` RX at `115200` baud).
4. Send `'O'` and `'K'` over `ui_in[3]` when `gpio_out == 6'h05` to verify `"NCOK"` UART TX/RX echo on `uo_out[4]`, then pulse `ui_in[1]` (ADC IRQ), `ui_in[2]` (EXT IRQ), and `ui_in[4]` (TIMER IRQ) during WFI sleep.
5. Verify `{uo_out[6:5], uo_out[3:0]}` finishes at `6'h1B` (`27`) and PSRAM address `0x000` holds `0xCAFE_BABE`.

## External hardware

- [Tiny Tapeout QSPI Pmod](https://github.com/mole99/qspi-pmod) (`W25Q128JV` Flash with `QE=1` on `uio[0]` + `APS6404L` PSRAM on `uio[6]`) connected to the bidirectional `uio` port, or an RP2040 / `23LC1024` 24-bit Single-SPI fallback on `uio[0..3]`.
