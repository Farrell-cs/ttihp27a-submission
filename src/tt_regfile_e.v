module tt_regfile_e (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [3:0]  raddr_i,
    output reg  [31:0] rdata_o,
    input  wire        we_i,
    input  wire [3:0]  waddr_i,
    input  wire [31:0] wdata_i
);

    reg [31:0] regs [1:15];
    integer i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 1; i < 16; i = i + 1) begin
                regs[i] <= 32'd0;
            end
        end else if (we_i) begin
            for (i = 1; i < 16; i = i + 1) begin
                if (waddr_i == i[3:0]) begin
                    regs[i] <= wdata_i;
                end
            end
        end
    end

    always @(*) begin
        case (raddr_i)
            4'd1:    rdata_o = regs[1];
            4'd2:    rdata_o = regs[2];
            4'd3:    rdata_o = regs[3];
            4'd4:    rdata_o = regs[4];
            4'd5:    rdata_o = regs[5];
            4'd6:    rdata_o = regs[6];
            4'd7:    rdata_o = regs[7];
            4'd8:    rdata_o = regs[8];
            4'd9:    rdata_o = regs[9];
            4'd10:   rdata_o = regs[10];
            4'd11:   rdata_o = regs[11];
            4'd12:   rdata_o = regs[12];
            4'd13:   rdata_o = regs[13];
            4'd14:   rdata_o = regs[14];
            4'd15:   rdata_o = regs[15];
            default: rdata_o = 32'd0;
        endcase
    end

endmodule
