import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

GPIO_IN_STIM = 0x6
GPIO_SCALED = 0x1B
GPIO_ARM_ADC = 0x01
GPIO_ARM_EXT = 0x02
GPIO_ARM_TMR = 0x03
GPIO_ARM_WFI0 = 0x04
GPIO_ARM_UART = 0x05
GPIO_ACK_EXT = 0x32
GPIO_ACK_TMR = 0x33
GPIO_ACK_WFI0 = 0x34
PASS_SIGNATURE = 0xCAFE_BABE
UART_DIV_SIM = 16
UART_EXPECT = b"NCOK"


def _read_psram_word(dut, byte_addr: int) -> int:
    mem = dut.u_ext.psram_mem
    vals = [mem[byte_addr + i].value for i in range(4)]
    if not all(v.is_resolvable for v in vals):
        return 0
    return int(vals[0]) | (int(vals[1]) << 8) | (int(vals[2]) << 16) | (int(vals[3]) << 24)


def _clear_psram(dut, size: int = 4096) -> None:
    for i in range(size):
        dut.u_ext.psram_mem[i].value = 0


def _unpack_gpio_out(uo: int) -> int:
    return ((uo >> 1) & 0x30) | (uo & 0x0F)


async def _run_boot_phase(dut, use_qspi: int, max_cycles: int) -> None:
    irq_adc = 0
    irq_ext = 0
    irq_tmr = 0
    uart_rx = 1

    def _pack_ui() -> int:
        return (
            ((GPIO_IN_STIM & 0x7) << 5)
            | ((irq_tmr & 1) << 4)
            | ((uart_rx & 1) << 3)
            | ((irq_ext & 1) << 2)
            | ((irq_adc & 1) << 1)
            | (use_qspi & 1)
        )

    dut.ena.value = 0
    dut.rst_n.value = 0
    dut.ui_in.value = _pack_ui()
    _clear_psram(dut)
    dut.u_ext.psram_rsten_seen.value = 0
    dut.u_ext.psram_init_done.value = 0
    dut.u_ext.flash_mode_errors.value = 0
    dut.u_ext.bus_contention_errors.value = 0
    dut.u_ext.cs_both_low_errors.value = 0
    dut.u_ext.dummy_hiz_errors.value = 0
    dut.u_ext.tcph_errors.value = 0
    dut.u_ext.tcem_errors.value = 0
    dut.u_ext.uart_rx_count.value = 0

    await ClockCycles(dut.clk, 10)
    assert int(dut.uio_oe.value) == 0x00, f"uio_oe must be 0x00 during reset, got 0x{int(dut.uio_oe.value):02x}"

    # Verify ena=0 keeps core cleanly held in reset even when rst_n=1, and uart_tx idles high
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_oe.value) == 0x00, f"uio_oe must stay 0x00 while ena=0, got 0x{int(dut.uio_oe.value):02x}"
    assert ((int(dut.uo_out.value) >> 4) & 1) == 1, "uart_tx (uo_out[4]) must idle high during reset"

    dut.ena.value = 1

    sleep_cycles = 0
    arm_wait = 0
    wfi0_fired = adc_fired = ext_fired = tmr_fired = False
    saw_wfi0 = saw_adc = saw_ext = saw_tmr = False

    # Non-blocking host UART stimulus queue (sends 'O' then 'K' on ui_in[3] when armed)
    uart_tx_started = False
    uart_bit_stream = []
    uart_bit_idx = 0
    uart_bit_cnt = 0

    def _enqueue_uart_bytes(payload: bytes) -> None:
        # Add generous inter-byte idle high gap (120 bit times @ div=16) for Single-SPI poll loop
        for idx, b in enumerate(payload):
            if idx > 0:
                uart_bit_stream.extend([1] * 120)
            uart_bit_stream.append(0)  # start
            for i in range(8):
                uart_bit_stream.append((b >> i) & 1)
            uart_bit_stream.append(1)  # stop
        uart_bit_stream.append(1)

    for cyc in range(1, max_cycles + 1):
        await RisingEdge(dut.clk)
        uo_val = dut.uo_out.value
        oe_val = dut.uio_oe.value
        if cyc >= 3:
            assert uo_val.is_resolvable, f"Unresolvable X/Z on uo_out at cycle {cyc}: {uo_val}"
            assert oe_val.is_resolvable, f"Unresolvable X/Z on uio_oe at cycle {cyc}: {oe_val}"
            uio_str = str(dut.uio_out.value)
            oe_int = int(oe_val)
            for bit in range(8):
                if (oe_int >> bit) & 1:
                    assert uio_str[7 - bit] in ("0", "1"), (
                        f"Unresolvable driven uio_out[{bit}] at cycle {cyc}: {uio_str}"
                    )
        elif not uo_val.is_resolvable:
            continue

        uo = int(uo_val)
        gpio_out = _unpack_gpio_out(uo)
        sleep_o = (uo >> 7) & 1

        # Drive host UART stimulus bits into ui_in[3]
        if uart_bit_idx < len(uart_bit_stream):
            if uart_bit_cnt == 0:
                uart_rx = uart_bit_stream[uart_bit_idx]
                dut.ui_in.value = _pack_ui()
                uart_bit_idx += 1
                uart_bit_cnt = UART_DIV_SIM - 1
            else:
                uart_bit_cnt -= 1

        if not uart_tx_started and gpio_out == GPIO_ARM_UART:
            uart_tx_started = True
            _enqueue_uart_bytes(b"OK")

        if sleep_o:
            sleep_cycles += 1

        if not wfi0_fired and gpio_out == GPIO_ARM_WFI0 and sleep_o:
            saw_wfi0 = True
            arm_wait += 1
            if arm_wait == 10:
                irq_tmr = 1
                wfi0_fired = True
                arm_wait = 0
                dut.ui_in.value = _pack_ui()
        elif wfi0_fired and not tmr_fired and irq_tmr and gpio_out == GPIO_ACK_WFI0:
            irq_tmr = 0
            dut.ui_in.value = _pack_ui()

        if not adc_fired and gpio_out == GPIO_ARM_ADC and sleep_o:
            saw_adc = True
            arm_wait += 1
            if arm_wait == 30:
                irq_adc = 1
                adc_fired = True
                arm_wait = 0
                dut.ui_in.value = _pack_ui()
        elif irq_adc and gpio_out == GPIO_SCALED:
            irq_adc = 0
            dut.ui_in.value = _pack_ui()

        if not ext_fired and gpio_out == GPIO_ARM_EXT and sleep_o:
            saw_ext = True
            arm_wait += 1
            if arm_wait == 15:
                irq_ext = 1
                ext_fired = True
                arm_wait = 0
                dut.ui_in.value = _pack_ui()
        elif irq_ext and gpio_out == GPIO_ACK_EXT:
            irq_ext = 0
            dut.ui_in.value = _pack_ui()

        if not tmr_fired and gpio_out == GPIO_ARM_TMR and sleep_o:
            saw_tmr = True
            arm_wait += 1
            if arm_wait == 15:
                irq_tmr = 1
                tmr_fired = True
                arm_wait = 0
                dut.ui_in.value = _pack_ui()
        elif tmr_fired and irq_tmr and gpio_out == GPIO_ACK_TMR:
            irq_tmr = 0
            dut.ui_in.value = _pack_ui()

        r_result = _read_psram_word(dut, 0x000)
        if (r_result >> 16) == 0xDEAD:
            raise AssertionError(f"Firmware FAIL code 0x{r_result:08x} at cycle {cyc}")

        if r_result == PASS_SIGNATURE:
            assert saw_wfi0 and saw_adc and saw_ext and saw_tmr, "Missing WFI sleep observation"
            assert sleep_cycles >= 70, f"Too few sleep cycles: {sleep_cycles}"
            assert sleep_o == 0, "sleep_o still asserted after completion"
            assert gpio_out == GPIO_SCALED, f"Expected gpio_out 0x{GPIO_SCALED:02x}, got 0x{gpio_out:02x}"
            assert ((uo >> 4) & 1) == 1, "uart_tx should idle high after completion"
            rx_cnt = int(dut.u_ext.uart_rx_count.value)
            assert rx_cnt == len(UART_EXPECT), f"Expected {len(UART_EXPECT)} UART TX bytes, got {rx_cnt}"
            got_bytes = bytes(int(dut.u_ext.uart_buf[i].value) for i in range(rx_cnt))
            assert got_bytes == UART_EXPECT, f"UART TX mismatch: got {got_bytes!r}, expected {UART_EXPECT!r}"
            if use_qspi:
                assert int(dut.u_ext.psram_init_done.value) == 1, "PSRAM 0x66/0x99 init not observed"
                assert int(dut.u_ext.flash_mode_errors.value) == 0, "Flash 0xEB mode byte errors detected"
                assert int(dut.u_ext.dummy_hiz_errors.value) == 0, "QSPI dummy Hi-Z errors detected"
                assert int(dut.u_ext.cs_both_low_errors.value) == 0, "CS0_N and CS1_N asserted simultaneously"
                assert int(dut.u_ext.tcph_errors.value) == 0, "APS6404L tCPH violation detected"
                assert int(dut.u_ext.tcem_errors.value) == 0, "APS6404L tCEM violation detected"
            assert int(dut.u_ext.bus_contention_errors.value) == 0, "QSPI/SPI bus contention detected"
            return

    raise AssertionError(f"Phase timeout after {max_cycles} cycles (use_qspi={use_qspi})")


@cocotb.test()
async def test_qspi_and_sspi_boot(dut):
    clock = Clock(dut.clk, 20, unit="ns")
    cocotb.start_soon(clock.start())

    await _run_boot_phase(dut, use_qspi=1, max_cycles=140000)
    await _run_boot_phase(dut, use_qspi=0, max_cycles=350000)
