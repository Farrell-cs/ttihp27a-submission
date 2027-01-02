`timescale 1ns/1ps

// Pin-level self-checking testbench for Lean Tiny Tapeout tt_um_nusantara_core
// (RV32EM CPU + QSPI controller + 1-register MMIO GPIO + 3x 2-FF synced IRQs + WFI sleep).
// Compatible with BOTH RTL simulation (Vivado xsim / iverilog) AND Post-Route GLS!
module tb_tt_um_nusantara_core;

    localparam CLK_HALF_PERIOD = 10;     // 20 ns = 50 MHz
    localparam MAX_CYCLES_QSPI = 140000;
    localparam MAX_CYCLES_SSPI = 350000;
    localparam UART_DIV_SIM    = 16;

    localparam [2:0]  GPIO_IN_STIM   = 3'h6;   // 6 decimal on ui_in[7:5]
    localparam [5:0]  GPIO_SCALED    = 6'h1B;  // (6 * 9) / 2 = 27
    localparam [5:0]  GPIO_ARM_ADC   = 6'h01;
    localparam [5:0]  GPIO_ARM_EXT   = 6'h02;
    localparam [5:0]  GPIO_ARM_TMR   = 6'h03;
    localparam [5:0]  GPIO_ARM_WFI0  = 6'h04;
    localparam [5:0]  GPIO_ARM_UART  = 6'h05;
    localparam [5:0]  GPIO_ACK_EXT   = 6'h32;
    localparam [5:0]  GPIO_ACK_TMR   = 6'h33;
    localparam [5:0]  GPIO_ACK_WFI0  = 6'h34;
    localparam [31:0] PASS_SIGNATURE = 32'hCAFE_BABE;

    reg        clk;
    reg        rst_n;
    reg        ena;
    reg        boot_qspi;
    reg        irq_adc_in;
    reg        irq_ext_in;
    reg        uart_rx_in;
    reg        irq_timer_in;
    reg [2:0]  gpio_in;

    wire [7:0] ui_in;
    wire [7:0] uo_out;
    wire [7:0] uio_in;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;

    assign ui_in = {gpio_in, irq_timer_in, uart_rx_in, irq_ext_in, irq_adc_in, boot_qspi};

    wire [5:0] gpio_out_o = {uo_out[6:5], uo_out[3:0]};
    wire       uart_tx_o  = uo_out[4];
    wire       sleep_o    = uo_out[7];
    wire       unused_comp;

    tt_um_nusantara_core dut (
        .ui_in   (ui_in),
        .uo_out  (uo_out),
        .uio_in  (uio_in),
        .uio_out (uio_out),
        .uio_oe  (uio_oe),
        .ena     (ena),
        .clk     (clk),
        .rst_n   (rst_n)
    );

`ifdef SDF_FILE
    initial begin
        $display("[TB] Annotating SDF: %s", `SDF_FILE);
        $sdf_annotate(`SDF_FILE, dut);
    end
`endif

    qspi_mem_model #(
        .FLASH_WORDS (1024),
        .PSRAM_BYTES (4096),
        .INIT_FILE   ("tt/test/tt_firmware.hex"),
        .AUX_REPLY   (8'hA5)
    ) u_ext (
        .clk           (clk),
        .rst_n         (rst_n),
        .boot_qspi_i   (boot_qspi),
        .uio_out_i     (uio_out),
        .uio_oe_i      (uio_oe),
        .uio_in_o      (uio_in),
        .dac_pdm_i     (1'b0),
        .v_analog_in_i (10'd0),
        .comp_out_o    (unused_comp),
        .uart_tx_i     (uart_tx_o),
        .uart_div_i    (16'd16)
    );

    initial begin
        clk = 1'b0;
        forever #CLK_HALF_PERIOD clk = ~clk;
    end

    integer total_errors;

    task run_boot_phase;
        input        use_qspi;
        input integer max_cycles;
        integer cyc;
        integer sleep_cycles;
        integer arm_wait_cnt;
        integer phase_errors;
        integer uart_tx_state;
        integer uart_bit_idx;
        integer uart_bit_cnt;
        reg [9:0] uart_frame;
        reg     saw_wfi0_sleep;
        reg     saw_adc_sleep;
        reg     saw_ext_sleep;
        reg     saw_tmr_sleep;
        reg     wfi0_fired;
        reg     adc_fired;
        reg     ext_fired;
        reg     tmr_fired;
        reg     prev_sleep;
        reg [31:0] prev_stage;
        reg [31:0] r_result;
        reg [31:0] r_stage;
        reg [31:0] r_actual;
        reg [31:0] r_expected;
        reg [31:0] r_scaled;
        reg        done_flag;
        begin
            boot_qspi      = use_qspi;
            rst_n          = 1'b0;
            ena            = 1'b0;
            irq_adc_in     = 1'b0;
            irq_ext_in     = 1'b0;
            uart_rx_in     = 1'b1;
            irq_timer_in   = 1'b0;
            gpio_in        = GPIO_IN_STIM;
            cyc            = 0;
            sleep_cycles   = 0;
            arm_wait_cnt   = 0;
            phase_errors   = 0;
            uart_tx_state  = 0;
            uart_bit_idx   = 0;
            uart_bit_cnt   = 0;
            uart_frame     = 10'h3FF;
            saw_wfi0_sleep = 1'b0;
            saw_adc_sleep  = 1'b0;
            saw_ext_sleep  = 1'b0;
            saw_tmr_sleep  = 1'b0;
            wfi0_fired     = 1'b0;
            adc_fired      = 1'b0;
            ext_fired      = 1'b0;
            tmr_fired      = 1'b0;
            prev_sleep     = 1'b0;
            prev_stage     = 32'hFFFF_FFFF;
            done_flag      = 1'b0;

            u_ext.clear_psram();
            u_ext.reset_checks();
            u_ext.reset_uart_monitor();

            $display("------------------------------------------------------------");
            if (use_qspi) begin
                $display("[TB] Starting Phase 1: QSPI Flash/PSRAM Pmod Mode (ui_in[0]=1)");
            end else begin
                $display("[TB] Starting Phase 2: Single-SPI RP2040 Fallback Mode (ui_in[0]=0)");
            end

            repeat (10) @(posedge clk);
            #1;
            if (uio_oe !== 8'h00) begin
                $display("[TB] ERROR: uio_oe must be 8'h00 during reset, got 0x%02h", uio_oe);
                phase_errors = phase_errors + 1;
            end
            @(negedge clk);
            rst_n = 1'b1;
            repeat (5) @(posedge clk);
            #1;
            if (uio_oe !== 8'h00) begin
                $display("[TB] ERROR: uio_oe must stay 8'h00 while ena=0, got 0x%02h", uio_oe);
                phase_errors = phase_errors + 1;
            end
            @(negedge clk);
            ena = 1'b1;

            while (cyc < max_cycles && !done_flag) begin
                @(posedge clk);
                #1;
                cyc = cyc + 1;

                if (cyc >= 3) begin
                    if (^uo_out === 1'bx || ^uio_oe === 1'bx || ^((uio_out & uio_oe) | (~uio_oe)) === 1'bx) begin
                        $display("[TB] ERROR: X/Z on outputs at cycle %0d (uo_out=%b uio_oe=%b uio_out=%b)",
                                 cyc, uo_out, uio_oe, uio_out);
                        phase_errors = phase_errors + 1;
                        done_flag    = 1'b1;
                    end
                end

                if (sleep_o === 1'b1) begin
                    sleep_cycles = sleep_cycles + 1;
                    if (!prev_sleep) begin
                        $display("[TB] Cycle %0d: sleep_o ASSERTED (gpio_out=0x%02h)", cyc, gpio_out_o);
                    end
                end else if (prev_sleep) begin
                    $display("[TB] Cycle %0d: sleep_o DEASSERTED (total sleep=%0d cycles)", cyc, sleep_cycles);
                end
                prev_sleep = (sleep_o === 1'b1);

                // Host 8N1 UART stimulus into ui_in[3]: send 'O' (0x4F), gap, then 'K' (0x4B)
                if (uart_tx_state == 0 && gpio_out_o === GPIO_ARM_UART) begin
                    uart_tx_state = 1;
                    uart_frame    = {1'b1, 8'h4F, 1'b0}; // 'O'
                    uart_bit_idx  = 0;
                    uart_bit_cnt  = 0;
                end else if (uart_tx_state == 1) begin
                    if (uart_bit_cnt == 0) begin
                        uart_rx_in   = uart_frame[uart_bit_idx];
                        uart_bit_idx = uart_bit_idx + 1;
                        uart_bit_cnt = UART_DIV_SIM - 1;
                        if (uart_bit_idx == 10) begin
                            uart_tx_state = 2;
                            uart_bit_cnt  = UART_DIV_SIM * 120;
                        end
                    end else begin
                        uart_bit_cnt = uart_bit_cnt - 1;
                    end
                end else if (uart_tx_state == 2) begin
                    uart_rx_in = 1'b1;
                    if (uart_bit_cnt == 0) begin
                        uart_tx_state = 3;
                        uart_frame    = {1'b1, 8'h4B, 1'b0}; // 'K'
                        uart_bit_idx  = 0;
                        uart_bit_cnt  = 0;
                    end else begin
                        uart_bit_cnt = uart_bit_cnt - 1;
                    end
                end else if (uart_tx_state == 3) begin
                    if (uart_bit_cnt == 0) begin
                        uart_rx_in   = uart_frame[uart_bit_idx];
                        uart_bit_idx = uart_bit_idx + 1;
                        uart_bit_cnt = UART_DIV_SIM - 1;
                        if (uart_bit_idx == 10) begin
                            uart_tx_state = 4;
                        end
                    end else begin
                        uart_bit_cnt = uart_bit_cnt - 1;
                    end
                end else if (uart_tx_state == 4) begin
                    uart_rx_in = 1'b1;
                end

                // External IRQ stimulus & handshake driven strictly on pins:
                // 0. WFI with mstatus.MIE == 0 (wake without trapping on TIMER IRQ)
                if (!wfi0_fired && gpio_out_o === GPIO_ARM_WFI0 && sleep_o === 1'b1) begin
                    saw_wfi0_sleep = 1'b1;
                    arm_wait_cnt   = arm_wait_cnt + 1;
                    if (arm_wait_cnt == 10) begin
                        irq_timer_in = 1'b1;
                        wfi0_fired   = 1'b1;
                        arm_wait_cnt = 0;
                    end
                end else if (wfi0_fired && !tmr_fired && irq_timer_in && gpio_out_o === GPIO_ACK_WFI0) begin
                    irq_timer_in = 1'b0;
                end
                // 1. ADC IRQ (ui_in[1]) after 30 quiet WFI sleep cycles
                if (!adc_fired && gpio_out_o === GPIO_ARM_ADC && sleep_o === 1'b1) begin
                    saw_adc_sleep = 1'b1;
                    arm_wait_cnt  = arm_wait_cnt + 1;
                    if (arm_wait_cnt == 30) begin
                        irq_adc_in   = 1'b1;
                        adc_fired    = 1'b1;
                        arm_wait_cnt = 0;
                        $display("[TB] Cycle %0d: Driving irq_adc_in=1 after 30 quiet sleep cycles", cyc);
                    end
                end else if (irq_adc_in && gpio_out_o === GPIO_SCALED) begin
                    irq_adc_in = 1'b0;
                end

                // 2. EXT IRQ (ui_in[2]) after 15 quiet WFI sleep cycles
                if (!ext_fired && gpio_out_o === GPIO_ARM_EXT && sleep_o === 1'b1) begin
                    saw_ext_sleep = 1'b1;
                    arm_wait_cnt  = arm_wait_cnt + 1;
                    if (arm_wait_cnt == 15) begin
                        irq_ext_in   = 1'b1;
                        ext_fired    = 1'b1;
                        arm_wait_cnt = 0;
                        $display("[TB] Cycle %0d: Driving irq_ext_in=1 after 15 quiet sleep cycles", cyc);
                    end
                end else if (irq_ext_in && gpio_out_o === GPIO_ACK_EXT) begin
                    irq_ext_in = 1'b0;
                end

                // 3. TIMER IRQ (ui_in[3]) after 15 quiet WFI sleep cycles
                if (!tmr_fired && gpio_out_o === GPIO_ARM_TMR && sleep_o === 1'b1) begin
                    saw_tmr_sleep = 1'b1;
                    arm_wait_cnt  = arm_wait_cnt + 1;
                    if (arm_wait_cnt == 15) begin
                        irq_timer_in = 1'b1;
                        tmr_fired    = 1'b1;
                        arm_wait_cnt = 0;
                        $display("[TB] Cycle %0d: Driving irq_timer_in=1 after 15 quiet sleep cycles", cyc);
                    end
                end else if (tmr_fired && irq_timer_in && gpio_out_o === GPIO_ACK_TMR) begin
                    irq_timer_in = 1'b0;
                end

                r_result   = u_ext.read_psram_word(12'h000);
                r_stage    = u_ext.read_psram_word(12'h004);
                r_actual   = u_ext.read_psram_word(12'h008);
                r_expected = u_ext.read_psram_word(12'h00C);

                if (r_stage !== prev_stage && (^r_stage !== 1'bx)) begin
                    $display("[TB] Cycle %0d: Entered Stage %0d", cyc, r_stage);
                    prev_stage = r_stage;
                end

                if (r_result[31:16] === 16'hDEAD) begin
                    $display("[TB] ERROR: Firmware FAIL at cycle %0d (Stage %0d)", cyc, r_stage);
                    $display("       Fail Code = 0x%08h (check ID %0d)", r_result, r_result[15:0]);
                    $display("       Actual    = 0x%08h", r_actual);
                    $display("       Expected  = 0x%08h", r_expected);
                    phase_errors = phase_errors + 1;
                    done_flag    = 1'b1;
                end else if (r_result === PASS_SIGNATURE) begin
                    r_scaled = u_ext.read_psram_word(12'h028);

                    if (!saw_wfi0_sleep || !saw_adc_sleep || !saw_ext_sleep || !saw_tmr_sleep) begin
                        $display("[TB] ERROR: Missing WFI sleep observation (wfi0=%b adc=%b ext=%b tmr=%b)",
                                 saw_wfi0_sleep, saw_adc_sleep, saw_ext_sleep, saw_tmr_sleep);
                        phase_errors = phase_errors + 1;
                    end
                    if (sleep_cycles < 70) begin
                        $display("[TB] ERROR: Too few total WFI sleep cycles (%0d < 70)", sleep_cycles);
                        phase_errors = phase_errors + 1;
                    end
                    if (sleep_o !== 1'b0) begin
                        $display("[TB] ERROR: sleep_o still asserted after completion!");
                        phase_errors = phase_errors + 1;
                    end
                    if (gpio_out_o !== GPIO_SCALED) begin
                        $display("[TB] ERROR: gpio_out_o mismatch: got 0x%02h, expected 0x%02h", gpio_out_o, GPIO_SCALED);
                        phase_errors = phase_errors + 1;
                    end
                    if (uart_tx_o !== 1'b1) begin
                        $display("[TB] ERROR: uart_tx_o must idle high after completion!");
                        phase_errors = phase_errors + 1;
                    end
                    if (u_ext.uart_rx_count != 4 ||
                        u_ext.uart_buf[0] !== 8'h4E || u_ext.uart_buf[1] !== 8'h43 ||
                        u_ext.uart_buf[2] !== 8'h4F || u_ext.uart_buf[3] !== 8'h4B) begin
                        $display("[TB] ERROR: UART TX mismatch: count=%0d bytes=%02h %02h %02h %02h (expected 4e 43 4f 4b)",
                                 u_ext.uart_rx_count, u_ext.uart_buf[0], u_ext.uart_buf[1], u_ext.uart_buf[2], u_ext.uart_buf[3]);
                        phase_errors = phase_errors + 1;
                    end
                    if (use_qspi && !u_ext.psram_init_done) begin
                        $display("[TB] ERROR: APS6404L PSRAM 0x66/0x99 init sequence was not observed!");
                        phase_errors = phase_errors + 1;
                    end
                    if (use_qspi && (u_ext.flash_mode_errors != 0)) begin
                        $display("[TB] ERROR: QSPI Flash 0xEB mode byte errors: %0d", u_ext.flash_mode_errors);
                        phase_errors = phase_errors + 1;
                    end
                    if (use_qspi && (u_ext.dummy_hiz_errors != 0)) begin
                        $display("[TB] ERROR: QSPI dummy Hi-Z errors: %0d", u_ext.dummy_hiz_errors);
                        phase_errors = phase_errors + 1;
                    end
                    if (use_qspi && (u_ext.cs_both_low_errors != 0)) begin
                        $display("[TB] ERROR: CS0_N/CS1_N simultaneous low errors: %0d", u_ext.cs_both_low_errors);
                        phase_errors = phase_errors + 1;
                    end
                    if (use_qspi && (u_ext.tcph_errors != 0)) begin
                        $display("[TB] ERROR: APS6404L tCPH violations: %0d", u_ext.tcph_errors);
                        phase_errors = phase_errors + 1;
                    end
                    if (use_qspi && (u_ext.tcem_errors != 0)) begin
                        $display("[TB] ERROR: APS6404L tCEM violations: %0d", u_ext.tcem_errors);
                        phase_errors = phase_errors + 1;
                    end
                    if (u_ext.bus_contention_errors != 0) begin
                        $display("[TB] ERROR: QSPI/SPI bus contention errors: %0d", u_ext.bus_contention_errors);
                        phase_errors = phase_errors + 1;
                    end

                    if (phase_errors == 0) begin
                        $display("[TB] PHASE PASSED in %0d cycles!", cyc);
                        $display("       WFI Sleep   : %0d total cycles across ADC/EXT/TIMER wakes", sleep_cycles);
                        $display("       ISR Scaled  : %0d (0x%02h) verified on uo_out[6:0]=0x%02h", r_scaled, r_scaled[6:0], gpio_out_o);
                        $display("       Silicon Chk : rst uio_oe=0x00, PSRAM init=%b, mode_err=%0d, contention=%0d",
                                 u_ext.psram_init_done, u_ext.flash_mode_errors, u_ext.bus_contention_errors);
                        $display("       PASS Marker : 0x%08h", r_result);
                    end
                    done_flag = 1'b1;
                end
            end

            if (!done_flag) begin
                $display("[TB] ERROR: Phase TIMEOUT after %0d cycles! Last Stage=%0d Result=0x%08h gpio_out=0x%02h sleep=%b",
                         max_cycles, prev_stage, u_ext.read_psram_word(12'h000), gpio_out_o, sleep_o);
                phase_errors = phase_errors + 1;
            end

            total_errors = total_errors + phase_errors;
        end
    endtask

    initial begin
        total_errors = 0;

        // Phase 1: QSPI Flash + PSRAM Pmod mode
        run_boot_phase(1'b1, MAX_CYCLES_QSPI);

        // Phase 2: Single-SPI RP2040 / 23LC512 fallback mode
        run_boot_phase(1'b0, MAX_CYCLES_SSPI);

        $display("============================================================");
        if (total_errors == 0) begin
            $display("  tt_um_nusantara_core (Lean RV32EM+QSPI): ALL PHASES PASSED!");
            $display("TESTBENCH_PASS");
        end else begin
            $display("  tt_um_nusantara_core (Lean RV32EM+QSPI): FAILED (%0d errors)", total_errors);
            $display("TESTBENCH_FAIL");
        end
        $display("============================================================");
        $finish;
    end

endmodule
