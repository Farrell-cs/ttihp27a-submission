`default_nettype none

module tt_um_nusantara_core (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    // 2-FF async-assert, synchronous-release reset synchronizer (gated by ena)
    reg rst_n_meta;
    reg rst_n_sync;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_n_meta <= 1'b0;
            rst_n_sync <= 1'b0;
        end else begin
            rst_n_meta <= ena;
            rst_n_sync <= rst_n_meta && ena;
        end
    end

    // 2-FF input synchronizers for async external IRQs, UART RX, GPIOs, and mode status
    // ui_in[3] (uart_rx) is stored active-low so async RESET_B=0 initializes it to idle HIGH (1).
    reg [7:0] ui_sync1;
    reg [7:0] ui_sync2;

    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            ui_sync1 <= 8'd0;
            ui_sync2 <= 8'd0;
        end else begin
            ui_sync1 <= {ui_in[7:4], !ui_in[3], ui_in[2:0]};
            ui_sync2 <= ui_sync1;
        end
    end

    wire       boot_qspi_sync = ui_sync2[0];
    wire       irq_adc_sync   = ui_sync2[1];
    wire       irq_ext_sync   = ui_sync2[2];
    wire       uart_rx_sync   = !ui_sync2[3];
    wire       irq_timer_sync = ui_sync2[4];
    wire [2:0] gpio_in_sync   = ui_sync2[7:5];

    // Core unified memory bus
    wire        mem_valid;
    wire        mem_instr;
    wire        mem_we;
    wire [3:0]  mem_wstrb;
    wire [31:0] mem_addr;
    wire [31:0] mem_wdata;
    wire [31:0] mem_rdata;
    wire        mem_ready;

    // Address decode: 0x4xxx_xxxx -> MMIO GPIO + UART, else -> QSPI memory
    wire        sel_periph;
    wire        qspi_req;
    wire        periph_req;
    wire [31:0] qspi_rdata;
    wire        qspi_ready;
    reg  [31:0] periph_rdata;
    reg         periph_ready;

    assign sel_periph = (mem_addr[31:28] == 4'h4);
    assign qspi_req   = mem_valid && !sel_periph;
    assign periph_req = mem_valid &&  sel_periph;
    assign mem_ready  = sel_periph ? periph_ready : qspi_ready;
    assign mem_rdata  = sel_periph ? periph_rdata : qspi_rdata;

    // Low-noise WFI sleep indicator, 6-bit MMIO GPIO output, and 8N1 UART TX/RX
    // Output pinout matches Tiny Tapeout demo board UART bridge (TX=uo[4], RX=ui[3]):
    //   uo[3:0] = gpio_out[3:0], uo[4] = uart_tx, uo[6:5] = gpio_out[5:4], uo[7] = sleep_o
    wire      cpu_sleep;
    reg [5:0] gpio_out_reg;

    // Compact 8N1 UART TX/RX (all FFs reset to 0 for 100% dfrbpq_1 RESET_B mapping)
    reg [11:0] uart_div_reg;
    wire [11:0] uart_div_eff  = (uart_div_reg == 12'd0) ? 12'd434 : uart_div_reg;
    wire [11:0] uart_div_m1   = uart_div_eff - 12'd1;
    wire [11:0] uart_div_half = (uart_div_eff[11:1] == 11'd0) ? 12'd0 :
                                ({1'b0, uart_div_eff[11:1]} - 12'd1);

    reg        uart_tx_low;
    reg [11:0] uart_tx_cnt;
    reg [7:0]  uart_tx_shift;
    reg [3:0]  uart_tx_bits;
    wire       uart_tx      = !uart_tx_low;
    wire       uart_tx_busy = (uart_tx_bits != 4'd0);

    reg        uart_rx_active;
    reg [11:0] uart_rx_cnt;
    reg [3:0]  uart_rx_bit;
    reg [7:0]  uart_rx_shift;
    reg [7:0]  uart_rx_data;
    reg        uart_rx_valid;
    reg        uart_rx_overrun;

    assign uo_out = {cpu_sleep, gpio_out_reg[5:4], uart_tx, gpio_out_reg[3:0]};

    wire periph_fire   = periph_req && !periph_ready;
    wire cpu_pop_rx    = periph_fire && !mem_we && (mem_addr[3:2] == 2'd1);
    wire cpu_clr_ovf   = periph_fire &&  mem_we && (mem_addr[3:2] == 2'd2);
    wire uart_rx_done  = uart_rx_active && (uart_rx_cnt == 12'd0) &&
                         (uart_rx_bit == 4'd9) && uart_rx_sync;

    // MMIO register block at 0x4000_0000:
    //   0x00 GPIO_STATUS : W:[5:0] gpio_out, R:{16'd0, uo_out[7:0], ui_sync[7:0]}
    //   0x04 UART_DATA   : W:[7:0] TX byte (if !tx_busy), R:{24'd0, rx_data} (pops rx_valid)
    //   0x08 UART_STATUS : W:clear rx_overrun, R:{29'd0, rx_overrun, rx_valid, tx_busy}
    //   0x0C UART_DIV    : W:[11:0] baud divider (0 -> default 434 = 115200 @ 50 MHz), R:eff_div
    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            gpio_out_reg    <= 6'd0;
            periph_ready    <= 1'b0;
            periph_rdata    <= 32'd0;
            uart_div_reg    <= 12'd0;
            uart_tx_low     <= 1'b0;
            uart_tx_cnt     <= 12'd0;
            uart_tx_shift   <= 8'd0;
            uart_tx_bits    <= 4'd0;
            uart_rx_active  <= 1'b0;
            uart_rx_cnt     <= 12'd0;
            uart_rx_bit     <= 4'd0;
            uart_rx_shift   <= 8'd0;
            uart_rx_data    <= 8'd0;
            uart_rx_valid   <= 1'b0;
            uart_rx_overrun <= 1'b0;
        end else begin
            periph_ready <= 1'b0;

            // UART TX state machine (1 start + 8 data LSB-first + 1 stop)
            if (uart_tx_busy) begin
                if (uart_tx_cnt == 12'd0) begin
                    if (uart_tx_bits == 4'd1) begin
                        uart_tx_bits <= 4'd0;
                        uart_tx_low  <= 1'b0;
                    end else begin
                        uart_tx_low   <= !uart_tx_shift[0];
                        uart_tx_shift <= {1'b1, uart_tx_shift[7:1]};
                        uart_tx_bits  <= uart_tx_bits - 4'd1;
                        uart_tx_cnt   <= uart_div_m1;
                    end
                end else begin
                    uart_tx_cnt <= uart_tx_cnt - 12'd1;
                end
            end

            // UART RX state machine (mid-bit sampling, false-start & stop-bit check)
            if (!uart_rx_active) begin
                if (!uart_rx_sync) begin
                    uart_rx_active <= 1'b1;
                    uart_rx_bit    <= 4'd0;
                    uart_rx_cnt    <= uart_div_half;
                end
            end else if (uart_rx_cnt == 12'd0) begin
                if (uart_rx_bit == 4'd0) begin
                    if (!uart_rx_sync) begin
                        uart_rx_bit <= 4'd1;
                        uart_rx_cnt <= uart_div_m1;
                    end else begin
                        uart_rx_active <= 1'b0;
                    end
                end else if (uart_rx_bit <= 4'd8) begin
                    uart_rx_shift <= {uart_rx_sync, uart_rx_shift[7:1]};
                    uart_rx_bit   <= uart_rx_bit + 4'd1;
                    uart_rx_cnt   <= uart_div_m1;
                end else begin
                    uart_rx_active <= 1'b0;
                end
            end else begin
                uart_rx_cnt <= uart_rx_cnt - 12'd1;
            end

            // Atomic RX buffer / valid / overrun updates (safe on simultaneous CPU read)
            if (uart_rx_done) begin
                uart_rx_data  <= uart_rx_shift;
                uart_rx_valid <= 1'b1;
                if (uart_rx_valid && !cpu_pop_rx) begin
                    uart_rx_overrun <= 1'b1;
                end
            end else if (cpu_pop_rx) begin
                uart_rx_valid <= 1'b0;
            end

            if (cpu_clr_ovf) begin
                uart_rx_overrun <= 1'b0;
            end

            // MMIO bus read / write
            if (periph_fire) begin
                periph_ready <= 1'b1;
                if (mem_we) begin
                    case (mem_addr[3:2])
                        2'd0: begin
                            if (mem_wstrb[0]) begin
                                gpio_out_reg <= mem_wdata[5:0];
                            end
                        end
                        2'd1: begin
                            if (mem_wstrb[0] && !uart_tx_busy) begin
                                uart_tx_low   <= 1'b1;
                                uart_tx_shift <= mem_wdata[7:0];
                                uart_tx_bits  <= 4'd10;
                                uart_tx_cnt   <= uart_div_m1;
                            end
                        end
                        2'd3: begin
                            if (mem_wstrb[0]) begin
                                uart_div_reg[7:0] <= mem_wdata[7:0];
                            end
                            if (mem_wstrb[1]) begin
                                uart_div_reg[11:8] <= mem_wdata[11:8];
                            end
                        end
                        default: begin
                        end
                    endcase
                end else begin
                    case (mem_addr[3:2])
                        2'd0: periph_rdata <= {
                            16'd0,
                            cpu_sleep,
                            gpio_out_reg[5:4],
                            uart_tx,
                            gpio_out_reg[3:0],
                            gpio_in_sync,
                            irq_timer_sync,
                            uart_rx_sync,
                            irq_ext_sync,
                            irq_adc_sync,
                            boot_qspi_sync
                        };
                        2'd1: periph_rdata <= {24'd0, uart_rx_data};
                        2'd2: periph_rdata <= {29'd0, uart_rx_overrun, uart_rx_valid, uart_tx_busy};
                        default: periph_rdata <= {20'd0, uart_div_eff};
                    endcase
                end
            end
        end
    end

    // Unused Aux SPI outputs on tt_qspi_ctrl (tied off in lean CPU+QSPI build)
    wire [7:0] aux_rx_data_unused;
    wire       aux_done_unused;
    wire       aux_busy_unused;

    // RV32EM + Zicsr CPU Core
    tt_core_rv32em #(
        .RESET_VECTOR(32'h0000_0000)
    ) u_core (
        .clk         (clk),
        .rst_n       (rst_n_sync),
        .mem_valid_o (mem_valid),
        .mem_instr_o (mem_instr),
        .mem_we_o    (mem_we),
        .mem_wstrb_o (mem_wstrb),
        .mem_addr_o  (mem_addr),
        .mem_wdata_o (mem_wdata),
        .mem_rdata_i (mem_rdata),
        .mem_ready_i (mem_ready),
        .irq_adc_i   (irq_adc_sync),
        .irq_ext_i   (irq_ext_sync),
        .irq_timer_i (irq_timer_sync),
        .sleep_o     (cpu_sleep)
    );

    // Tiny Tapeout QSPI Pmod + Single-SPI Fallback Controller
    tt_qspi_ctrl u_qspi (
        .clk           (clk),
        .rst_n         (rst_n_sync),
        .req_i         (qspi_req),
        .we_i          (mem_we),
        .wstrb_i       (mem_wstrb),
        .addr_i        (mem_addr),
        .wdata_i       (mem_wdata),
        .rdata_o       (qspi_rdata),
        .ready_o       (qspi_ready),
        .aux_req_i     (1'b0),
        .aux_cs_hold_i (1'b0),
        .aux_tx_data_i (8'd0),
        .aux_rx_data_o (aux_rx_data_unused),
        .aux_done_o    (aux_done_unused),
        .aux_busy_o    (aux_busy_unused),
        .boot_qspi_i   (boot_qspi_sync),
        .uio_in_i      (uio_in),
        .uio_out_o     (uio_out),
        .uio_oe_o      (uio_oe)
    );

    // Suppress unused signal warnings cleanly
    wire _unused = &{1'b0, mem_instr, aux_rx_data_unused, aux_done_unused, aux_busy_unused};

endmodule

`default_nettype wire
