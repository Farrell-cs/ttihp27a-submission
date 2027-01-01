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

    // 2-FF input synchronizers for async external IRQs, GPIOs, and mode status
    reg [7:0] ui_sync1;
    reg [7:0] ui_sync2;

    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            ui_sync1 <= 8'd0;
            ui_sync2 <= 8'd0;
        end else begin
            ui_sync1 <= ui_in;
            ui_sync2 <= ui_sync1;
        end
    end

    wire       boot_qspi_sync = ui_sync2[0];
    wire       irq_adc_sync   = ui_sync2[1];
    wire       irq_ext_sync   = ui_sync2[2];
    wire       irq_timer_sync = ui_sync2[3];
    wire [3:0] gpio_in_sync   = ui_sync2[7:4];

    // Core unified memory bus
    wire        mem_valid;
    wire        mem_instr;
    wire        mem_we;
    wire [3:0]  mem_wstrb;
    wire [31:0] mem_addr;
    wire [31:0] mem_wdata;
    wire [31:0] mem_rdata;
    wire        mem_ready;

    // Address decode: 0x4xxx_xxxx -> minimal MMIO GPIO, else -> QSPI memory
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

    // Low-noise WFI sleep indicator and 7-bit MMIO GPIO output register
    wire      cpu_sleep;
    reg [6:0] gpio_out_reg;

    assign uo_out = {cpu_sleep, gpio_out_reg};

    // Minimal 1-register MMIO GPIO block at 0x4000_0000
    // Write [6:0] (when wstrb[0]=1): updates uo_out[6:0]
    // Read: {16'd0, cpu_sleep, gpio_out_reg[6:0], gpio_in_sync[3:0],
    //        irq_timer_sync, irq_ext_sync, irq_adc_sync, boot_qspi_sync}
    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync) begin
            gpio_out_reg <= 7'd0;
            periph_ready <= 1'b0;
            periph_rdata <= 32'd0;
        end else begin
            periph_ready <= 1'b0;
            if (periph_req && !periph_ready) begin
                periph_ready <= 1'b1;
                if (mem_we) begin
                    if (mem_wstrb[0]) begin
                        gpio_out_reg <= mem_wdata[6:0];
                    end
                end else begin
                    periph_rdata <= {
                        16'd0,
                        cpu_sleep,
                        gpio_out_reg,
                        gpio_in_sync,
                        irq_timer_sync,
                        irq_ext_sync,
                        irq_adc_sync,
                        boot_qspi_sync
                    };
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
