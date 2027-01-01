// Tiny Tapeout QSPI Pmod + Single-SPI Fallback + Aux SPI Controller
// Pure Verilog-2001, async-assert / sync-release active-low reset (all FFs reset to 0 for dfrbpq_1).
//
// Pinout (Tiny Tapeout QSPI Pmod):
//   uio[0] : CS0_N    (QSPI Flash @ 0x0xxx_xxxx, or Single-SPI unified @ boot_qspi_i=0)
//   uio[1] : SD0/MOSI (bidir)
//   uio[2] : SD1/MISO (bidir)
//   uio[3] : SCK      (out, clk/2, SPI Mode 0: CPOL=0, CPHA=0)
//   uio[4] : SD2/WP_N (bidir)
//   uio[5] : SD3/HLD  (bidir)
//   uio[6] : CS1_N    (QSPI PSRAM @ 0x2xxx_xxxx when boot_qspi_i=1)
//   uio[7] : AUX_CS_N (Aux Mode-0 SPI peripheral)

module tt_qspi_ctrl #(
    parameter [13:0] PSRAM_INIT_CYCLES = 14'd8000 // >= 150 us at 50 MHz for APS6404L tPU
) (
    input  wire        clk,
    input  wire        rst_n,

    // CPU unified memory bus
    input  wire        req_i,
    input  wire        we_i,
    input  wire [3:0]  wstrb_i,
    input  wire [31:0] addr_i,
    input  wire [31:0] wdata_i,
    output wire [31:0] rdata_o,
    output reg         ready_o,

    // Auxiliary 8-bit SPI master port
    input  wire        aux_req_i,
    input  wire        aux_cs_hold_i,
    input  wire [7:0]  aux_tx_data_i,
    output reg  [7:0]  aux_rx_data_o,
    output reg         aux_done_o,
    output wire        aux_busy_o,

    // Mode strap and bidirectional QSPI Pmod pins
    input  wire        boot_qspi_i,
    input  wire [7:0]  uio_in_i,
    output wire [7:0]  uio_out_o,
    output wire [7:0]  uio_oe_o
);

    localparam [13:0] PSRAM_INIT_LAST = PSRAM_INIT_CYCLES - 14'd1;

    localparam [3:0] ST_INIT_WAIT = 4'd0;
    localparam [3:0] ST_CMD       = 4'd1;
    localparam [3:0] ST_ADDR      = 4'd2;
    localparam [3:0] ST_MODE      = 4'd3;
    localparam [3:0] ST_DUMMY     = 4'd4;
    localparam [3:0] ST_DATA      = 4'd5;
    localparam [3:0] ST_AUX       = 4'd6;
    localparam [3:0] ST_CS_HIGH   = 4'd7;
    localparam [3:0] ST_IDLE      = 4'd8;
    localparam [3:0] ST_INIT_CMD  = 4'd9;
    localparam [3:0] ST_INIT_GAP  = 4'd10;
    localparam [3:0] ST_CS_HOLD   = 4'd11;

    localparam [1:0] OE_QUAD_IN  = 2'd0;
    localparam [1:0] OE_1BIT     = 2'd1;
    localparam [1:0] OE_QUAD_OUT = 2'd2;

    reg [3:0]  state;
    reg        sck_reg;
    reg [5:0]  cnt;
    reg [13:0] init_cnt;
    reg        init_step;
    reg [31:0] shift_reg;
    reg        is_qspi_reg;
    reg        we_reg;
    reg [1:0]  nbytes_code; // 0:0B, 1:1B, 2:2B, 3:4B
    reg [1:0]  oe_mode;
    reg        cs0_en;
    reg        cs1_en;
    reg        aux_cs_en;
    reg        aux_pending;
    reg        aux_cs_held;

    wire cs0_n_reg    = !cs0_en;
    wire cs1_n_reg    = !cs1_en;
    wire aux_cs_n_reg = !aux_cs_en;

    wire _unused = &{1'b0, addr_i[27:24], addr_i[1:0], uio_in_i[7:6], uio_in_i[3], uio_in_i[0]};

    assign rdata_o    = {shift_reg[7:0], shift_reg[15:8], shift_reg[23:16], shift_reg[31:24]};
    assign aux_busy_o = aux_pending || (state == ST_AUX);

    wire quad_drive = (oe_mode == OE_QUAD_OUT);
    wire sd_out_en  = (oe_mode != OE_QUAD_IN);
    wire sd0_out    = quad_drive ? shift_reg[28] : shift_reg[31];
    wire sd1_out    = shift_reg[29];
    wire sd2_out    = quad_drive ? shift_reg[30] : 1'b1;
    wire sd3_out    = quad_drive ? shift_reg[31] : 1'b1;

    assign uio_out_o = {aux_cs_n_reg, cs1_n_reg, sd3_out, sd2_out, sck_reg, sd1_out, sd0_out, cs0_n_reg};
    // Release all uio pins while in reset so an external RP2040/programmer can access the QSPI Pmod
    assign uio_oe_o  = !rst_n ? 8'h00 :
                       {1'b1, 1'b1, sd_out_en, sd_out_en, 1'b1, quad_drive, sd_out_en, 1'b1};

    // Address decode
    wire is_flash     = (addr_i[31:28] == 4'h0);
    wire is_psram     = (addr_i[31:28] == 4'h2);
    wire is_valid_mem = is_flash || is_psram;

    // Contiguous byte-enable decode for SB / SH / SW
    wire [1:0] byte_off = wstrb_i[0] ? 2'd0 :
                          wstrb_i[1] ? 2'd1 :
                          wstrb_i[2] ? 2'd2 : 2'd3;

    wire [1:0] byte_code = (wstrb_i == 4'b1111)                      ? 2'd3 :
                           ((wstrb_i == 4'b0011) || (wstrb_i == 4'b1100)) ? 2'd2 :
                           (|wstrb_i)                                ? 2'd1 : 2'd0;

    // Little-endian packed write bytes (MSB byte transmitted first)
    reg [31:0] write_packed;
    always @(*) begin
        case (byte_off)
            2'd0:    write_packed = {wdata_i[7:0],  wdata_i[15:8], wdata_i[23:16], wdata_i[31:24]};
            2'd1:    write_packed = {wdata_i[15:8], wdata_i[23:16], wdata_i[31:24], 8'd0};
            2'd2:    write_packed = {wdata_i[23:16], wdata_i[31:24], 16'd0};
            default: write_packed = {wdata_i[31:24], 24'd0};
        endcase
    end

    // Write beat count from nbytes_code
    reg [5:0] wr_last_cnt;
    always @(*) begin
        if (is_qspi_reg) begin
            case (nbytes_code)
                2'd1:    wr_last_cnt = 6'd1;
                2'd2:    wr_last_cnt = 6'd3;
                default: wr_last_cnt = 6'd7;
            endcase
        end else begin
            case (nbytes_code)
                2'd1:    wr_last_cnt = 6'd7;
                2'd2:    wr_last_cnt = 6'd15;
                default: wr_last_cnt = 6'd31;
            endcase
        end
    end

    wire [1:0]  addr_lo   = we_i ? byte_off : 2'b00;
    // Single-SPI splits Flash (0x00_0000..0x00_FFFF) and RAM (0x01_0000..0x01_FFFF)
    // via addr_i[29] on bit 16 so both RP2040 and 128 KB 23LC1024 work without aliasing.
    wire [23:0] xfer_addr = boot_qspi_i ? {addr_i[23:2], addr_lo}
                                        : {addr_i[22:16], addr_i[29], addr_i[15:2], addr_lo};
    wire [7:0]  xfer_cmd  = boot_qspi_i ? (we_i ? 8'h38 : 8'hEB)
                                        : (we_i ? 8'h02 : 8'h03);

    wire [3:0] qspi_in_nib = {uio_in_i[5], uio_in_i[4], uio_in_i[2], uio_in_i[1]};

    // Shared active-transfer controls
    wire active_sck  = (state != ST_IDLE) && (state != ST_CS_HOLD) && (state != ST_CS_HIGH) &&
                       (state != ST_INIT_WAIT) && (state != ST_INIT_GAP);
    wire sck_fall    = active_sck && sck_reg;
    wire cnt_zero    = (cnt == 6'd0);
    wire shift_quad  = is_qspi_reg && ((state == ST_ADDR) || (state == ST_MODE) || (state == ST_DATA));
    wire [3:0] in4   = ((state == ST_DATA) && !we_reg) ? qspi_in_nib : 4'b0000;
    wire       in1   = ((state == ST_DATA) && !we_reg) ? uio_in_i[2] : 1'b0;
    wire [31:0] shift_step = shift_quad ? {shift_reg[27:0], in4} : {shift_reg[30:0], in1};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_INIT_WAIT;
            sck_reg       <= 1'b0;
            cnt           <= 6'd0;
            init_cnt      <= 14'd0;
            init_step     <= 1'b0;
            shift_reg     <= 32'd0;
            is_qspi_reg   <= 1'b0;
            we_reg        <= 1'b0;
            nbytes_code   <= 2'd0;
            oe_mode       <= OE_QUAD_IN;
            cs0_en        <= 1'b0;
            cs1_en        <= 1'b0;
            aux_cs_en     <= 1'b0;
            ready_o       <= 1'b0;
            aux_rx_data_o <= 8'd0;
            aux_done_o    <= 1'b0;
            aux_pending   <= 1'b0;
            aux_cs_held   <= 1'b0;
        end else begin
            ready_o    <= 1'b0;
            aux_done_o <= 1'b0;

            if (aux_req_i) begin
                aux_pending <= 1'b1;
            end

            if (state == ST_INIT_WAIT) begin
                sck_reg <= 1'b0;
                oe_mode <= OE_QUAD_IN;
                // Wait 4 cycles for 2-FF boot_qspi_i synchronizer to settle
                if ((init_cnt == 14'd3) && !boot_qspi_i) begin
                    state <= ST_IDLE;
                end else if (init_cnt == PSRAM_INIT_LAST) begin
                    // Send APS6404L PSRAM Reset Enable (0x66) on CS1_N
                    init_step <= 1'b0;
                    cs0_en    <= 1'b0;
                    cs1_en    <= 1'b1;
                    oe_mode   <= OE_1BIT;
                    shift_reg <= {8'h66, 24'd0};
                    cnt       <= 6'd7;
                    state     <= ST_INIT_CMD;
                end else begin
                    init_cnt <= init_cnt + 14'd1;
                end
            end else if (state == ST_INIT_GAP) begin
                sck_reg <= 1'b0;
                oe_mode <= OE_QUAD_IN;
                if (cs1_en) begin
                    // Separate CS1_N rise by 1 clk cycle (20 ns) after SCK falls
                    cs1_en <= 1'b0;
                end else if (!cnt_zero) begin
                    cnt <= cnt - 6'd1;
                end else if (!init_step) begin
                    // Send APS6404L PSRAM Reset (0x99) on CS1_N
                    init_step <= 1'b1;
                    cs0_en    <= 1'b0;
                    cs1_en    <= 1'b1;
                    oe_mode   <= OE_1BIT;
                    shift_reg <= {8'h99, 24'd0};
                    cnt       <= 6'd7;
                    state     <= ST_INIT_CMD;
                end else begin
                    state <= ST_IDLE;
                end
            end else if (state == ST_IDLE) begin
                sck_reg <= 1'b0;
                oe_mode <= OE_QUAD_IN;
                if (aux_pending) begin
                    aux_pending      <= 1'b0;
                    aux_cs_held      <= aux_cs_hold_i;
                    aux_cs_en        <= 1'b1;
                    cs0_en           <= 1'b0;
                    cs1_en           <= 1'b0;
                    oe_mode          <= OE_1BIT;
                    shift_reg[31:24] <= aux_tx_data_i;
                    cnt              <= 6'd7;
                    state            <= ST_AUX;
                end else if (req_i && !ready_o) begin
                    if (!is_valid_mem || (we_i && (is_flash || (byte_code == 2'd0)))) begin
                        if (!we_i) begin
                            shift_reg <= 32'd0;
                        end
                        ready_o <= 1'b1;
                    end else begin
                        is_qspi_reg <= boot_qspi_i;
                        we_reg      <= we_i;
                        nbytes_code <= byte_code;
                        oe_mode     <= OE_1BIT;
                        cs0_en      <= boot_qspi_i ? is_flash : 1'b1;
                        cs1_en      <= boot_qspi_i && is_psram;
                        aux_cs_en   <= aux_cs_held;
                        shift_reg   <= {xfer_cmd, xfer_addr};
                        cnt         <= 6'd7;
                        state       <= ST_CMD;
                    end
                end
            end else if (state == ST_CS_HOLD) begin
                // Hold CS_N low for 1 full clk cycle (20 ns) after final SCK falling edge
                sck_reg <= 1'b0;
                oe_mode <= OE_QUAD_IN;
                if (cs0_en || cs1_en) begin
                    cs0_en  <= 1'b0;
                    cs1_en  <= 1'b0;
                    ready_o <= 1'b1;
                end else begin
                    aux_cs_en  <= aux_cs_held;
                    aux_done_o <= 1'b1;
                end
                state <= ST_CS_HIGH;
            end else if (state == ST_CS_HIGH) begin
                sck_reg <= 1'b0;
                oe_mode <= OE_QUAD_IN;
                state   <= ST_IDLE;
            end else if (!sck_reg) begin
                sck_reg <= 1'b1;
            end else if (sck_fall) begin
                sck_reg <= 1'b0;
                if (state != ST_DUMMY) begin
                    shift_reg <= shift_step;
                end
                if (state == ST_AUX) begin
                    aux_rx_data_o <= {aux_rx_data_o[6:0], uio_in_i[2]};
                end

                if (!cnt_zero) begin
                    cnt <= cnt - 6'd1;
                end else begin
                    case (state)
                        ST_INIT_CMD: begin
                            oe_mode <= OE_QUAD_IN;
                            cnt     <= 6'd1; // 2 cycles CS1_N high = 40 ns >= APS6404L tCPH (18 ns)
                            state   <= ST_INIT_GAP;
                        end

                        ST_CMD: begin
                            oe_mode <= is_qspi_reg ? OE_QUAD_OUT : OE_1BIT;
                            cnt     <= is_qspi_reg ? 6'd5 : 6'd23;
                            state   <= ST_ADDR;
                        end

                        ST_ADDR: begin
                            if (!we_reg) begin
                                if (is_qspi_reg) begin
                                    if (!cs0_n_reg) begin
                                        // QSPI Flash 0xEB: drive M7:M0 = 0xFF for 2 clocks, then 4 Hi-Z dummy clocks
                                        oe_mode   <= OE_QUAD_OUT;
                                        shift_reg <= 32'hFF00_0000;
                                        cnt       <= 6'd1;
                                        state     <= ST_MODE;
                                    end else begin
                                        // QSPI PSRAM 0xEB: 6 Hi-Z wait clocks
                                        oe_mode <= OE_QUAD_IN;
                                        cnt     <= 6'd5;
                                        state   <= ST_DUMMY;
                                    end
                                end else begin
                                    oe_mode <= OE_1BIT;
                                    cnt     <= 6'd31;
                                    state   <= ST_DATA;
                                end
                            end else begin
                                oe_mode   <= is_qspi_reg ? OE_QUAD_OUT : OE_1BIT;
                                shift_reg <= write_packed;
                                cnt       <= wr_last_cnt;
                                state     <= ST_DATA;
                            end
                        end

                        ST_MODE: begin
                            oe_mode <= OE_QUAD_IN;
                            cnt     <= 6'd3; // 4 Hi-Z dummy clocks after 2-clock 0xFF mode byte
                            state   <= ST_DUMMY;
                        end

                        ST_DUMMY: begin
                            cnt   <= 6'd7;
                            state <= ST_DATA;
                        end

                        ST_DATA: begin
                            oe_mode <= OE_QUAD_IN;
                            state   <= ST_CS_HOLD;
                        end

                        ST_AUX: begin
                            oe_mode <= OE_QUAD_IN;
                            state   <= ST_CS_HOLD;
                        end

                        default: begin
                            state <= ST_IDLE;
                        end
                    endcase
                end
            end
        end
    end

endmodule
