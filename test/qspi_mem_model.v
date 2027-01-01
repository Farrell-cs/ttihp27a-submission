`timescale 1ns/1ps

// Pin-level external test harness model for Tiny Tapeout tt_um_nusantara_core:
//   - QSPI Flash (CS0_N = uio[0], cmd 0xEB, 24-bit quad addr, 6 dummy, quad read)
//   - QSPI PSRAM (CS1_N = uio[6], cmd 0xEB quad read, cmd 0x38 quad write)
//   - Single-SPI RP2040 / 23LC512 fallback (CS0_N = uio[0] when boot_qspi_i=0,
//     cmd 0x03 read, cmd 0x02 write across Flash + PSRAM space)
//   - External SPI Analog IC stub (AUX_CS_N = uio[7], Mode-0 8-bit returns 8'hA5)
//   - Closed-loop 2nd-order RC filter + comparator (dac_pdm_i -> comp_out_o)
//   - 8N1 UART RX monitor (uart_tx_i)
module qspi_mem_model #(
    parameter FLASH_WORDS   = 1024,
    parameter PSRAM_BYTES   = 4096,
    parameter INIT_FILE     = "tt/test/tt_firmware.hex",
    parameter AUX_REPLY     = 8'hA5,
    parameter real T_OUT    = 26.0,
    parameter real T_HZ     = 7.0
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        boot_qspi_i,
    input  wire [7:0]  uio_out_i,
    input  wire [7:0]  uio_oe_i,
    output wire [7:0]  uio_in_o,
    input  wire        dac_pdm_i,
    input  wire [9:0]  v_analog_in_i,
    output wire        comp_out_o,
    input  wire        uart_tx_i,
    input  wire [15:0] uart_div_i
);

    // Pin extraction from Tiny Tapeout QSPI Pmod mapping
    wire cs0_n    = uio_oe_i[0] ? uio_out_i[0] : 1'b1;
    wire sck      = uio_oe_i[3] ? uio_out_i[3] : 1'b0;
    wire cs1_n    = uio_oe_i[6] ? uio_out_i[6] : 1'b1;
    wire aux_cs_n = uio_oe_i[7] ? uio_out_i[7] : 1'b1;

    wire sd0_from_dut = uio_oe_i[1] ? uio_out_i[1] : 1'b0;
    wire sd1_from_dut = uio_oe_i[2] ? uio_out_i[2] : 1'b0;
    wire sd2_from_dut = uio_oe_i[4] ? uio_out_i[4] : 1'b0;
    wire sd3_from_dut = uio_oe_i[5] ? uio_out_i[5] : 1'b0;

    wire [3:0] quad_from_dut = {sd3_from_dut, sd2_from_dut, sd1_from_dut, sd0_from_dut};

    // Backing memories
    reg [31:0] flash_words [0:FLASH_WORDS-1];
    reg [7:0]  psram_mem   [0:PSRAM_BYTES-1];

    integer init_i;
    initial begin
        for (init_i = 0; init_i < FLASH_WORDS; init_i = init_i + 1) begin
            flash_words[init_i] = 32'h0000_0013;
        end
        $readmemh(INIT_FILE, flash_words);
        for (init_i = 0; init_i < PSRAM_BYTES; init_i = init_i + 1) begin
            psram_mem[init_i] = 8'h00;
        end
    end

    task clear_psram;
        integer k;
        begin
            for (k = 0; k < PSRAM_BYTES; k = k + 1) begin
                psram_mem[k] = 8'h00;
            end
        end
    endtask

    function [7:0] read_flash_byte;
        input [23:0] baddr;
        reg [31:0] w;
        begin
            if (baddr[23:2] < FLASH_WORDS) begin
                w = flash_words[baddr[23:2]];
                case (baddr[1:0])
                    2'd0: read_flash_byte = w[7:0];
                    2'd1: read_flash_byte = w[15:8];
                    2'd2: read_flash_byte = w[23:16];
                    default: read_flash_byte = w[31:24];
                endcase
            end else begin
                read_flash_byte = 8'h00;
            end
        end
    endfunction

    function [7:0] read_psram_byte;
        input [23:0] baddr;
        begin
            if (baddr[11:0] < PSRAM_BYTES) begin
                read_psram_byte = psram_mem[baddr[11:0]];
            end else begin
                read_psram_byte = 8'h00;
            end
        end
    endfunction

    function [31:0] read_psram_word;
        input [11:0] baddr;
        begin
            read_psram_word = {
                psram_mem[baddr + 3],
                psram_mem[baddr + 2],
                psram_mem[baddr + 1],
                psram_mem[baddr + 0]
            };
        end
    endfunction

    // =========================================================================
    // 1. QSPI Flash + QSPI PSRAM Behavioral Slave (active when boot_qspi_i == 1)
    // =========================================================================
    localparam [2:0] QS_CMD   = 3'd0;
    localparam [2:0] QS_ADDR  = 3'd1;
    localparam [2:0] QS_DUMMY = 3'd2;
    localparam [2:0] QS_READ  = 3'd3;
    localparam [2:0] QS_WRITE = 3'd4;

    reg [2:0]  q_state;
    reg [5:0]  q_cnt;
    reg [7:0]  q_cmd;
    reg [23:0] q_addr;
    reg [7:0]  q_cur_byte;
    reg        q_hi_nibble;
    reg        q_is_psram;
    reg        q_drive_en;
    reg [3:0]  q_drive_val;
    reg        psram_rsten_seen;
    reg        psram_init_done;
    integer    flash_mode_errors;
    integer    bus_contention_errors;
    integer    cs_both_low_errors;
    integer    dummy_hiz_errors;
    integer    tcph_errors;
    integer    tcem_errors;
    real       t_cs1_fall;
    real       t_cs1_rise;

    initial begin
        q_state               = QS_CMD;
        q_cnt                 = 6'd0;
        q_cmd                 = 8'h00;
        q_addr                = 24'h0;
        q_cur_byte            = 8'h00;
        q_hi_nibble           = 1'b1;
        q_is_psram            = 1'b0;
        q_drive_en            = 1'b0;
        q_drive_val           = 4'h0;
        psram_rsten_seen      = 1'b0;
        psram_init_done       = 1'b0;
        flash_mode_errors     = 0;
        bus_contention_errors = 0;
        cs_both_low_errors    = 0;
        dummy_hiz_errors      = 0;
        tcph_errors           = 0;
        tcem_errors           = 0;
        t_cs1_fall            = 0.0;
        t_cs1_rise            = 0.0;
    end

    task reset_checks;
        begin
            psram_rsten_seen      = 1'b0;
            psram_init_done       = 1'b0;
            flash_mode_errors     = 0;
            bus_contention_errors = 0;
            cs_both_low_errors    = 0;
            dummy_hiz_errors      = 0;
            tcph_errors           = 0;
            tcem_errors           = 0;
            t_cs1_fall            = 0.0;
            t_cs1_rise            = 0.0;
        end
    endtask

    wire qspi_active = boot_qspi_i && (!cs0_n || !cs1_n);

    always @(negedge cs0_n or negedge cs1_n or posedge cs0_n or posedge cs1_n) begin
        if (rst_n && !cs0_n && !cs1_n) begin
            cs_both_low_errors <= cs_both_low_errors + 1;
        end
        q_state     <= QS_CMD;
        q_cnt       <= 6'd0;
        q_cmd       <= 8'h00;
        q_addr      <= 24'h0;
        q_drive_en  <= #(T_HZ) 1'b0;
        q_drive_val <= #(T_HZ) 4'h0;
        q_hi_nibble <= 1'b1;
        q_is_psram  <= (boot_qspi_i && !cs1_n);
    end

    always @(negedge cs1_n) begin
        if (rst_n && boot_qspi_i) begin
            t_cs1_fall <= $realtime;
            if ((t_cs1_rise > 0.0) && (($realtime - t_cs1_rise) < 18.0)) begin
                tcph_errors <= tcph_errors + 1;
            end
        end
    end

    always @(posedge cs1_n) begin
        if (rst_n && boot_qspi_i && (t_cs1_fall > 0.0)) begin
            t_cs1_rise <= $realtime;
            if (($realtime - t_cs1_fall) > 4000.0) begin
                tcem_errors <= tcem_errors + 1;
            end
        end
    end

    always @(posedge sck) begin
        if (qspi_active) begin
            case (q_state)
                QS_CMD: begin
                    q_cmd <= {q_cmd[6:0], sd0_from_dut};
                    if (q_cnt == 6'd7) begin
                        if (q_is_psram && ({q_cmd[6:0], sd0_from_dut} == 8'h66)) begin
                            psram_rsten_seen <= 1'b1;
                            q_state          <= QS_CMD;
                            q_cnt            <= 6'd0;
                        end else if (q_is_psram && ({q_cmd[6:0], sd0_from_dut} == 8'h99)) begin
                            if (psram_rsten_seen) begin
                                psram_init_done <= 1'b1;
                            end
                            q_state <= QS_CMD;
                            q_cnt   <= 6'd0;
                        end else begin
                            q_state <= QS_ADDR;
                            q_cnt   <= 6'd0;
                        end
                    end else begin
                        q_cnt <= q_cnt + 6'd1;
                    end
                end

                QS_ADDR: begin
                    q_addr <= {q_addr[19:0], quad_from_dut};
                    if (q_cnt == 6'd5) begin
                        if (q_cmd == 8'hEB) begin
                            q_state <= QS_DUMMY;
                            q_cnt   <= 6'd0;
                        end else if (q_cmd == 8'h38 && q_is_psram) begin
                            q_state     <= QS_WRITE;
                            q_cnt       <= 6'd0;
                            q_hi_nibble <= 1'b1;
                        end else begin
                            q_state <= QS_CMD;
                            q_cnt   <= 6'd0;
                        end
                    end else begin
                        q_cnt <= q_cnt + 6'd1;
                    end
                end

                QS_DUMMY: begin
                    // Enforce W25Q128JV 0xEB mode byte M7:M0 = 0xFF driven on clocks 0-1,
                    // and strict Hi-Z on Flash dummy clocks 2-5 and all 6 PSRAM wait clocks.
                    if (!q_is_psram && (q_cnt < 6'd2)) begin
                        if (({uio_oe_i[5], uio_oe_i[4], uio_oe_i[2], uio_oe_i[1]} !== 4'b1111) ||
                            (quad_from_dut !== 4'hF)) begin
                            flash_mode_errors <= flash_mode_errors + 1;
                        end
                    end else begin
                        if ({uio_oe_i[5], uio_oe_i[4], uio_oe_i[2], uio_oe_i[1]} !== 4'b0000) begin
                            dummy_hiz_errors <= dummy_hiz_errors + 1;
                        end
                    end
                    if (q_cnt == 6'd5) begin
                        q_state     <= QS_READ;
                        q_cnt       <= 6'd0;
                        q_hi_nibble <= 1'b1;
                        q_cur_byte  <= q_is_psram ? read_psram_byte(q_addr) : read_flash_byte(q_addr);
                    end else begin
                        q_cnt <= q_cnt + 6'd1;
                    end
                end

                QS_READ: begin
                    // Advance nibble/byte after master samples on posedge sck
                    if (q_hi_nibble) begin
                        q_hi_nibble <= 1'b0;
                    end else begin
                        q_hi_nibble <= 1'b1;
                        q_addr      <= q_addr + 24'd1;
                        q_cur_byte  <= q_is_psram ? read_psram_byte(q_addr + 24'd1) : read_flash_byte(q_addr + 24'd1);
                    end
                end

                QS_WRITE: begin
                    if (q_hi_nibble) begin
                        q_cur_byte[7:4] <= quad_from_dut;
                        q_hi_nibble     <= 1'b0;
                    end else begin
                        psram_mem[q_addr[11:0]] <= {q_cur_byte[7:4], quad_from_dut};
                        q_addr                  <= q_addr + 24'd1;
                        q_hi_nibble             <= 1'b1;
                    end
                end

                default: begin
                    q_state <= QS_CMD;
                end
            endcase
        end
    end

    always @(negedge sck) begin
        if (qspi_active && q_state == QS_READ) begin
            q_drive_en  <= #(T_OUT) 1'b1;
            q_drive_val <= #(T_OUT) (q_hi_nibble ? q_cur_byte[7:4] : q_cur_byte[3:0]);
        end else begin
            q_drive_en  <= #(T_HZ) 1'b0;
            q_drive_val <= #(T_HZ) 4'h0;
        end
    end

    // =========================================================================
    // 2. Single-SPI RP2040 / 23LC512 Emulator (active when boot_qspi_i == 0)
    // =========================================================================
    localparam [1:0] SS_CMD   = 2'd0;
    localparam [1:0] SS_ADDR  = 2'd1;
    localparam [1:0] SS_READ  = 2'd2;
    localparam [1:0] SS_WRITE = 2'd3;

    reg [1:0]  s_state;
    reg [5:0]  s_cnt;
    reg [7:0]  s_cmd;
    reg [23:0] s_addr;
    reg [7:0]  s_shift;
    reg        s_drive_en;
    reg        s_miso_val;

    initial begin
        s_state    = SS_CMD;
        s_cnt      = 6'd0;
        s_cmd      = 8'h00;
        s_addr     = 24'h0;
        s_shift    = 8'h00;
        s_drive_en = 1'b0;
        s_miso_val = 1'b0;
    end

    wire sspi_active = !boot_qspi_i && !cs0_n;

    function [7:0] read_sspi_byte;
        input [23:0] baddr;
        begin
            if (baddr >= 24'h010000) begin
                read_sspi_byte = read_psram_byte(baddr);
            end else begin
                read_sspi_byte = read_flash_byte(baddr);
            end
        end
    endfunction

    always @(negedge cs0_n or posedge cs0_n) begin
        s_state    <= SS_CMD;
        s_cnt      <= 6'd0;
        s_cmd      <= 8'h00;
        s_addr     <= 24'h0;
        s_shift    <= 8'h00;
        s_drive_en <= #(T_HZ) 1'b0;
        s_miso_val <= #(T_HZ) 1'b0;
    end

    always @(posedge sck) begin
        if (sspi_active) begin
            case (s_state)
                SS_CMD: begin
                    s_cmd <= {s_cmd[6:0], sd0_from_dut};
                    if (s_cnt == 6'd7) begin
                        s_state <= SS_ADDR;
                        s_cnt   <= 6'd0;
                    end else begin
                        s_cnt <= s_cnt + 6'd1;
                    end
                end

                SS_ADDR: begin
                    s_addr <= {s_addr[22:0], sd0_from_dut};
                    if (s_cnt == 6'd23) begin
                        if (s_cmd == 8'h03) begin
                            s_state <= SS_READ;
                            s_cnt   <= 6'd0;
                            s_shift <= read_sspi_byte({s_addr[22:0], sd0_from_dut});
                        end else if (s_cmd == 8'h02) begin
                            s_state <= SS_WRITE;
                            s_cnt   <= 6'd0;
                        end else begin
                            s_state <= SS_CMD;
                            s_cnt   <= 6'd0;
                        end
                    end else begin
                        s_cnt <= s_cnt + 6'd1;
                    end
                end

                SS_READ: begin
                    if (s_cnt == 6'd7) begin
                        s_cnt   <= 6'd0;
                        s_addr  <= s_addr + 24'd1;
                        s_shift <= read_sspi_byte(s_addr + 24'd1);
                    end else begin
                        s_cnt   <= s_cnt + 6'd1;
                        s_shift <= {s_shift[6:0], 1'b0};
                    end
                end

                SS_WRITE: begin
                    s_shift <= {s_shift[6:0], sd0_from_dut};
                    if (s_cnt == 6'd7) begin
                        if (s_addr >= 24'h010000) begin
                            psram_mem[s_addr[11:0]] <= {s_shift[6:0], sd0_from_dut};
                        end
                        s_addr <= s_addr + 24'd1;
                        s_cnt  <= 6'd0;
                    end else begin
                        s_cnt <= s_cnt + 6'd1;
                    end
                end
            endcase
        end
    end

    always @(negedge sck) begin
        if (sspi_active && s_state == SS_READ) begin
            s_drive_en <= #(T_OUT) 1'b1;
            s_miso_val <= #(T_OUT) s_shift[7];
        end else begin
            s_drive_en <= #(T_HZ) 1'b0;
            s_miso_val <= #(T_HZ) 1'b0;
        end
    end

    // =========================================================================
    // 3. External SPI Analog IC Stub (AUX_CS_N = uio[7], Mode-0 8-bit)
    // =========================================================================
    reg [7:0] aux_tx_shift;
    reg [7:0] aux_rx_shift;
    reg [2:0] aux_bit_cnt;
    reg [7:0] aux_last_rx;
    integer   aux_byte_count;
    reg       aux_drive_en;
    reg       aux_miso_val;

    initial begin
        aux_last_rx    = 8'h00;
        aux_byte_count = 0;
        aux_drive_en   = 1'b0;
        aux_miso_val   = 1'b0;
    end

    task reset_aux_monitor;
        begin
            aux_last_rx    = 8'h00;
            aux_byte_count = 0;
        end
    endtask

    always @(negedge aux_cs_n or posedge aux_cs_n) begin
        if (!aux_cs_n) begin
            aux_tx_shift <= AUX_REPLY;
            aux_rx_shift <= 8'h00;
            aux_bit_cnt  <= 3'd0;
            aux_drive_en <= 1'b1;
            aux_miso_val <= AUX_REPLY[7];
        end else begin
            aux_drive_en <= 1'b0;
            aux_miso_val <= 1'b0;
        end
    end

    always @(posedge sck) begin
        if (!aux_cs_n) begin
            aux_rx_shift <= {aux_rx_shift[6:0], sd0_from_dut};
            if (aux_bit_cnt == 3'd7) begin
                aux_last_rx    <= {aux_rx_shift[6:0], sd0_from_dut};
                aux_byte_count <= aux_byte_count + 1;
                aux_bit_cnt    <= 3'd0;
            end else begin
                aux_bit_cnt <= aux_bit_cnt + 3'd1;
            end
        end
    end

    always @(negedge sck) begin
        if (!aux_cs_n) begin
            if (aux_bit_cnt == 3'd0) begin
                aux_tx_shift <= AUX_REPLY;
                aux_miso_val <= AUX_REPLY[7];
            end else begin
                aux_tx_shift <= {aux_tx_shift[6:0], 1'b0};
                aux_miso_val <= aux_tx_shift[6];
            end
        end
    end

    // Combine uio_in_o return bus
    wire sd0_to_dut = q_drive_en ? q_drive_val[0] : 1'b0;
    wire sd1_to_dut = q_drive_en ? q_drive_val[1] :
                      s_drive_en ? s_miso_val     :
                      aux_drive_en ? aux_miso_val : 1'b0;
    wire sd2_to_dut = q_drive_en ? q_drive_val[2] : 1'b0;
    wire sd3_to_dut = q_drive_en ? q_drive_val[3] : 1'b0;

    // Monitor bus contention on SD[3:0] (both memory and DUT driving simultaneously)
    always @(negedge clk) begin
        if (rst_n) begin
            if (q_drive_en && (uio_oe_i[1] || uio_oe_i[2] || uio_oe_i[4] || uio_oe_i[5])) begin
                bus_contention_errors <= bus_contention_errors + 1;
            end
            if ((s_drive_en || aux_drive_en) && uio_oe_i[2]) begin
                bus_contention_errors <= bus_contention_errors + 1;
            end
        end
    end

    assign uio_in_o = {
        1'b1,       // uio[7] AUX_CS_N
        1'b1,       // uio[6] CS1_N
        sd3_to_dut, // uio[5] SD3
        sd2_to_dut, // uio[4] SD2
        1'b0,       // uio[3] SCK
        sd1_to_dut, // uio[2] SD1 / MISO
        sd0_to_dut, // uio[1] SD0 / MOSI
        1'b1        // uio[0] CS0_N
    };

    // =========================================================================
    // 4. Closed-Loop 2nd-Order Analog RC Low-Pass Filter + Comparator
    // =========================================================================
    // Matches external 2-stage RC filter (tau = 32 cycles = 0.64 us @ 50 MHz)
    real v_rc1;
    real v_rc2;
    real v_pdm;
    real v_in_real;

    initial begin
        v_rc1 = 0.0;
        v_rc2 = 0.0;
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            v_rc1 <= 0.0;
            v_rc2 <= 0.0;
        end else begin
            v_pdm = (dac_pdm_i === 1'b1) ? 1024.0 : 0.0;
            v_rc1 <= v_rc1 + (v_pdm - v_rc1) / 32.0;
            v_rc2 <= v_rc2 + (v_rc1 - v_rc2) / 32.0;
        end
    end

    always @(*) begin
        v_in_real = v_analog_in_i * 1.0;
    end

    assign comp_out_o = (v_in_real >= v_rc2) ? 1'b1 : 1'b0;

    // =========================================================================
    // 5. 8N1 UART RX Monitor (samples uo_out[0] = uart_tx_i)
    // =========================================================================
    reg [1:0]  urx_state;
    reg [15:0] urx_cnt;
    reg [2:0]  urx_bit;
    reg [7:0]  urx_shift;
    reg [7:0]  uart_buf [0:31];
    integer    uart_rx_count;

    localparam [1:0] URX_IDLE  = 2'd0;
    localparam [1:0] URX_START = 2'd1;
    localparam [1:0] URX_DATA  = 2'd2;
    localparam [1:0] URX_STOP  = 2'd3;

    initial begin
        uart_rx_count = 0;
    end

    task reset_uart_monitor;
        integer u;
        begin
            uart_rx_count = 0;
            for (u = 0; u < 32; u = u + 1) begin
                uart_buf[u] = 8'h00;
            end
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            urx_state <= URX_IDLE;
            urx_cnt   <= 16'd0;
            urx_bit   <= 3'd0;
            urx_shift <= 8'h00;
        end else begin
            case (urx_state)
                URX_IDLE: begin
                    if (uart_tx_i === 1'b0) begin
                        urx_state <= URX_START;
                        urx_cnt   <= (uart_div_i >> 1) - 16'd1;
                    end
                end

                URX_START: begin
                    if (urx_cnt == 16'd0) begin
                        if (uart_tx_i === 1'b0) begin
                            urx_state <= URX_DATA;
                            urx_cnt   <= uart_div_i - 16'd1;
                            urx_bit   <= 3'd0;
                        end else begin
                            urx_state <= URX_IDLE;
                        end
                    end else begin
                        urx_cnt <= urx_cnt - 16'd1;
                    end
                end

                URX_DATA: begin
                    if (urx_cnt == 16'd0) begin
                        urx_shift <= {uart_tx_i, urx_shift[7:1]};
                        urx_cnt   <= uart_div_i - 16'd1;
                        if (urx_bit == 3'd7) begin
                            urx_state <= URX_STOP;
                        end else begin
                            urx_bit <= urx_bit + 3'd1;
                        end
                    end else begin
                        urx_cnt <= urx_cnt - 16'd1;
                    end
                end

                URX_STOP: begin
                    if (urx_cnt == 16'd0) begin
                        if (uart_rx_count < 32) begin
                            uart_buf[uart_rx_count] <= urx_shift;
                            uart_rx_count           <= uart_rx_count + 1;
                        end
                        urx_state <= URX_IDLE;
                    end else begin
                        urx_cnt <= urx_cnt - 16'd1;
                    end
                end
            endcase
        end
    end

endmodule
