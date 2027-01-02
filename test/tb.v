`default_nettype none
`timescale 1ns / 1ps

// Tiny Tapeout cocotb wrapper testbench for tt_um_nusantara_core (RTL + GL_TEST)
module tb ();

    initial begin
        $dumpfile("tb.fst");
        $dumpvars(1, tb);
        #1;
    end

    reg        clk;
    reg        rst_n;
    reg        ena;
    reg  [7:0] ui_in;
    wire [7:0] uio_in;
    wire [7:0] uo_out;
    wire [7:0] uio_out;
    wire [7:0] uio_oe;
    wire       unused_comp;

`ifdef USE_POWER_PINS
    wire VPWR = 1'b1;
    wire VGND = 1'b0;
`endif

    tt_um_nusantara_core user_project (
`ifdef USE_POWER_PINS
        .VPWR   (VPWR),
        .VGND   (VGND),
`endif
        .ui_in  (ui_in),
        .uo_out (uo_out),
        .uio_in (uio_in),
        .uio_out(uio_out),
        .uio_oe (uio_oe),
        .ena    (ena),
        .clk    (clk),
        .rst_n  (rst_n)
    );

    qspi_mem_model #(
        .FLASH_WORDS (1024),
        .PSRAM_BYTES (4096),
        .INIT_FILE   ("tt_firmware.hex"),
        .AUX_REPLY   (8'hA5),
        .T_OUT       (26.0),
        .T_HZ        (7.0)
    ) u_ext (
        .clk           (clk),
        .rst_n         (rst_n),
        .boot_qspi_i   (ui_in[0]),
        .uio_out_i     (uio_out),
        .uio_oe_i      (uio_oe),
        .uio_in_o      (uio_in),
        .dac_pdm_i     (1'b0),
        .v_analog_in_i (10'd0),
        .comp_out_o    (unused_comp),
        .uart_tx_i     (uo_out[4]),
        .uart_div_i    (16'd16)
    );

endmodule
`default_nettype wire
