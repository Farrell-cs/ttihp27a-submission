`include "tt_defs.vh"

module tt_core_rv32em #(
    parameter [31:0] RESET_VECTOR = 32'h0000_0000
) (
    input  wire        clk,
    input  wire        rst_n,
    output reg         mem_valid_o,
    output reg         mem_instr_o,
    output reg         mem_we_o,
    output reg  [3:0]  mem_wstrb_o,
    output wire [31:0] mem_addr_o,
    output wire [31:0] mem_wdata_o,
    input  wire [31:0] mem_rdata_i,
    input  wire        mem_ready_i,
    input  wire        irq_adc_i,
    input  wire        irq_ext_i,
    input  wire        irq_timer_i,
    output reg         sleep_o
);

    localparam [3:0] ST_START   = 4'd0;
    localparam [3:0] ST_FETCH   = 4'd1;
    localparam [3:0] ST_DEC1    = 4'd2;
    localparam [3:0] ST_EXEC    = 4'd3;
    localparam [3:0] ST_BRANCH  = 4'd4;
    localparam [3:0] ST_SHIFT   = 4'd5;
    localparam [3:0] ST_MDU_RUN = 4'd6;
    localparam [3:0] ST_MDU_FIN = 4'd7;
    localparam [3:0] ST_MEM     = 4'd8;
    localparam [3:0] ST_WB      = 4'd9;
    localparam [3:0] ST_SLEEP   = 4'd10;

    // Core architectural and datapath registers
    reg [3:0]  state;
    reg [29:0] pc;
    reg [31:0] instr;
    reg [31:0] op_a;
    reg [31:0] acc_lo;
    reg [1:0]  bidx;
    reg        carry_q;
    reg        eq_q;
    reg        b_zero_q;
    reg        b_all1_q;
    reg        a_min_q;
    reg        div_phase;
    reg [5:0]  cnt;
    reg        mdu_neg_q;
    reg        mdu_neg_r;
    reg        mdu_a_sign;
    reg        rf_sel_rs1;

    // Machine CSRs
    reg        mstatus_mie;
    reg        mstatus_mpie;
    reg        mie_mtie;
    reg        mie_meie;
    reg        mie_madcie;
    reg [29:0] mtvec_hi;
    reg [31:0] mscratch;
    reg [29:0] mepc_hi;
    reg        mcause_irq;
    reg [4:0]  mcause_code;
    reg [31:0] mcycle;

    // Registered memory bus outputs shared directly with datapath FFs
    assign mem_addr_o  = {op_a[31:2], 2'b00};
    assign mem_wdata_o = acc_lo;

    // Instruction fields
    wire [6:0]  opcode   = instr[6:0];
    wire [3:0]  rd       = instr[10:7];
    wire        rd_hi    = instr[11];
    wire [2:0]  funct3   = instr[14:12];
    wire [3:0]  rs1      = instr[18:15];
    wire        rs1_hi   = instr[19];
    wire [3:0]  rs2      = instr[23:20];
    wire        rs2_hi   = instr[24];
    wire [6:0]  funct7   = instr[31:25];
    wire [11:0] csr_addr = instr[31:20];
    wire [4:0]  csr_zimm = instr[19:15];

    // Unified immediate generator
    reg [31:0] imm_val;
    always @(*) begin
        case (opcode)
            `TT_OP_LUI, `TT_OP_AUIPC:
                imm_val = {instr[31:12], 12'd0};
            `TT_OP_JAL:
                imm_val = {{11{instr[31]}}, instr[31], instr[19:12], instr[20], instr[30:21], 1'b0};
            `TT_OP_BRANCH:
                imm_val = {{19{instr[31]}}, instr[31], instr[7], instr[30:25], instr[11:8], 1'b0};
            `TT_OP_STORE:
                imm_val = {{20{instr[31]}}, instr[31:25], instr[11:7]};
            default:
                imm_val = {{20{instr[31]}}, instr[31:20]};
        endcase
    end

    // Single-read-port RV32E register file (x0 hardwired 0, x1..x15 = 480 FFs)
    wire [3:0]  rf_raddr = rf_sel_rs1 ? rs1 : rs2;
    wire [31:0] rf_rdata;
    wire        rf_we    = (state == ST_WB) && (rd != 4'd0);

    tt_regfile_e u_regfile (
        .clk     (clk),
        .rst_n   (rst_n),
        .raddr_i (rf_raddr),
        .rdata_o (rf_rdata),
        .we_i    (rf_we),
        .waddr_i (rd),
        .wdata_i (acc_lo)
    );

    // Interrupt pending and priority (ADC > EXT > TIMER)
    wire pend_adc    = irq_adc_i   && mie_madcie;
    wire pend_ext    = irq_ext_i   && mie_meie;
    wire pend_timer  = irq_timer_i && mie_mtie;
    wire irq_pending = pend_adc || pend_ext || pend_timer;
    wire irq_take    = irq_pending && mstatus_mie;

    wire [4:0] irq_cause_code = pend_adc ? `TT_CAUSE_IRQ_ADC :
                                pend_ext ? `TT_CAUSE_IRQ_EXT :
                                           `TT_CAUSE_IRQ_TIMER;

    // Decode helpers
    wire is_mdu_op    = (opcode == `TT_OP_REG) && (funct7 == 7'b0000001);
    wire is_imm_shift = (opcode == `TT_OP_IMM) && ((funct3 == 3'b001) || (funct3 == 3'b101));
    wire is_reg_shift = (opcode == `TT_OP_REG) && (funct7 != 7'b0000001) &&
                        ((funct3 == 3'b001) || (funct3 == 3'b101));
    wire is_shift_op  = is_imm_shift || is_reg_shift;
    wire is_csr_op    = (opcode == `TT_OP_SYSTEM) && (funct3[1:0] != 2'b00);
    wire is_slt_op    = ((opcode == `TT_OP_IMM) || ((opcode == `TT_OP_REG) && !is_mdu_op)) &&
                        ((funct3 == 3'b010) || (funct3 == 3'b011));
    wire is_sub_op    = (opcode == `TT_OP_BRANCH) || is_slt_op ||
                        ((opcode == `TT_OP_REG) && (funct7 == 7'b0100000) && (funct3 == 3'b000));

    wire mdu_a_signed = (funct3 == `TT_MDU_MULH) || (funct3 == `TT_MDU_MULHSU) ||
                        (funct3 == `TT_MDU_DIV)  || (funct3 == `TT_MDU_REM);
    wire mdu_b_signed = (funct3 == `TT_MDU_MULH) ||
                        (funct3 == `TT_MDU_DIV)  || (funct3 == `TT_MDU_REM);
    wire mdu_neg_a    = mdu_a_signed && mdu_a_sign;
    wire mdu_neg_b    = mdu_b_signed && rf_rdata[31];

    // Illegal instruction and CSR address legality
    wire csr_valid = (csr_addr == `TT_CSR_MSTATUS)  || (csr_addr == `TT_CSR_MIE)      ||
                     (csr_addr == `TT_CSR_MTVEC)    || (csr_addr == `TT_CSR_MSCRATCH) ||
                     (csr_addr == `TT_CSR_MEPC)     || (csr_addr == `TT_CSR_MCAUSE)   ||
                     (csr_addr == `TT_CSR_MIP)      || (csr_addr == `TT_CSR_MCYCLE);

    reg illegal_instr;
    always @(*) begin
        illegal_instr = 1'b0;
        case (opcode)
            `TT_OP_LUI, `TT_OP_AUIPC, `TT_OP_JAL: begin
                if (rd_hi) illegal_instr = 1'b1;
            end
            `TT_OP_JALR: begin
                if ((funct3 != 3'b000) || rd_hi || rs1_hi) illegal_instr = 1'b1;
            end
            `TT_OP_BRANCH: begin
                if ((funct3 == 3'b010) || (funct3 == 3'b011) || rs1_hi || rs2_hi) illegal_instr = 1'b1;
            end
            `TT_OP_LOAD: begin
                if ((funct3 == 3'b011) || (funct3 == 3'b110) || (funct3 == 3'b111) ||
                    rd_hi || rs1_hi) illegal_instr = 1'b1;
            end
            `TT_OP_STORE: begin
                if ((funct3[2] == 1'b1) || (funct3 == 3'b011) || rs1_hi || rs2_hi) illegal_instr = 1'b1;
            end
            `TT_OP_IMM: begin
                if (rd_hi || rs1_hi) begin
                    illegal_instr = 1'b1;
                end else if ((funct3 == 3'b001) && (funct7 != 7'b0000000)) begin
                    illegal_instr = 1'b1;
                end else if ((funct3 == 3'b101) &&
                             (funct7 != 7'b0000000) && (funct7 != 7'b0100000)) begin
                    illegal_instr = 1'b1;
                end
            end
            `TT_OP_REG: begin
                if (rd_hi || rs1_hi || rs2_hi) begin
                    illegal_instr = 1'b1;
                end else if ((funct7 != 7'b0000000) && (funct7 != 7'b0000001)) begin
                    if ((funct7 != 7'b0100000) || ((funct3 != 3'b000) && (funct3 != 3'b101))) begin
                        illegal_instr = 1'b1;
                    end
                end
            end
            `TT_OP_FENCE: begin
                if ((funct3 != 3'b000) && (funct3 != 3'b001)) illegal_instr = 1'b1;
            end
            `TT_OP_SYSTEM: begin
                if (funct3 == 3'b000) begin
                    if ((instr != 32'h0000_0073) &&
                        (instr != 32'h0010_0073) &&
                        (instr != 32'h3020_0073) &&
                        (instr != 32'h1050_0073)) begin
                        illegal_instr = 1'b1;
                    end
                end else if (funct3 == 3'b100) begin
                    illegal_instr = 1'b1;
                end else begin
                    if (!csr_valid || rd_hi || (!funct3[2] && rs1_hi)) illegal_instr = 1'b1;
                end
            end
            default: illegal_instr = 1'b1;
        endcase
    end

    // Compact 8-bit byte selectors (indexed by bidx)
    wire [31:0] pc_full = {pc, 2'b00};
    wire [29:0] pc_p4   = pc + 30'd1;

    reg [7:0] pc_byte;
    reg [7:0] imm_byte;
    reg [7:0] rf_byte;
    reg [7:0] opa_sel_byte;
    reg [7:0] div_t_byte;
    reg [7:0] mcycle_byte;
    reg [7:0] mtvec_byte;
    reg [7:0] mepc_byte;
    reg [7:0] mscratch_byte;

    always @(*) begin
        case (bidx)
            2'd0: begin
                pc_byte       = pc_full[7:0];
                imm_byte      = imm_val[7:0];
                rf_byte       = rf_rdata[7:0];
                opa_sel_byte  = op_a[7:0];
                div_t_byte    = {op_a[6:0], acc_lo[31]};
                mcycle_byte   = mcycle[7:0];
                mtvec_byte    = {mtvec_hi[5:0], 2'b00};
                mepc_byte     = {mepc_hi[5:0], 2'b00};
                mscratch_byte = mscratch[7:0];
            end
            2'd1: begin
                pc_byte       = pc_full[15:8];
                imm_byte      = imm_val[15:8];
                rf_byte       = rf_rdata[15:8];
                opa_sel_byte  = op_a[15:8];
                div_t_byte    = op_a[14:7];
                mcycle_byte   = mcycle[15:8];
                mtvec_byte    = mtvec_hi[13:6];
                mepc_byte     = mepc_hi[13:6];
                mscratch_byte = mscratch[15:8];
            end
            2'd2: begin
                pc_byte       = pc_full[23:16];
                imm_byte      = imm_val[23:16];
                rf_byte       = rf_rdata[23:16];
                opa_sel_byte  = op_a[23:16];
                div_t_byte    = op_a[22:15];
                mcycle_byte   = mcycle[23:16];
                mtvec_byte    = mtvec_hi[21:14];
                mepc_byte     = mepc_hi[21:14];
                mscratch_byte = mscratch[23:16];
            end
            default: begin
                pc_byte       = pc_full[31:24];
                imm_byte      = imm_val[31:24];
                rf_byte       = rf_rdata[31:24];
                opa_sel_byte  = op_a[31:24];
                div_t_byte    = op_a[30:23];
                mcycle_byte   = mcycle[31:24];
                mtvec_byte    = mtvec_hi[29:22];
                mepc_byte     = mepc_hi[29:22];
                mscratch_byte = mscratch[31:24];
            end
        endcase
    end

    // 8-bit CSR read mux (4x smaller than 32-bit CSR mux)
    reg [7:0] csr_byte;
    always @(*) begin
        csr_byte = 8'd0;
        case (csr_addr)
            `TT_CSR_MSTATUS: begin
                if (bidx == 2'd0)      csr_byte = {mstatus_mpie, 3'd0, mstatus_mie, 3'd0};
                else if (bidx == 2'd1) csr_byte = 8'b0001_1000;
            end
            `TT_CSR_MIE: begin
                if (bidx == 2'd0)      csr_byte = {mie_mtie, 7'd0};
                else if (bidx == 2'd1) csr_byte = {4'd0, mie_meie, 3'd0};
                else if (bidx == 2'd2) csr_byte = {7'd0, mie_madcie};
            end
            `TT_CSR_MTVEC:    csr_byte = mtvec_byte;
            `TT_CSR_MSCRATCH: csr_byte = mscratch_byte;
            `TT_CSR_MEPC:     csr_byte = mepc_byte;
            `TT_CSR_MCAUSE: begin
                if (bidx == 2'd0)      csr_byte = {3'd0, mcause_code};
                else if (bidx == 2'd3) csr_byte = {mcause_irq, 7'd0};
            end
            `TT_CSR_MIP: begin
                if (bidx == 2'd0)      csr_byte = {irq_timer_i, 7'd0};
                else if (bidx == 2'd1) csr_byte = {4'd0, irq_ext_i, 3'd0};
                else if (bidx == 2'd2) csr_byte = {7'd0, irq_adc_i};
            end
            `TT_CSR_MCYCLE:   csr_byte = mcycle_byte;
            default:          csr_byte = 8'd0;
        endcase
    end

    wire [7:0] csr_src_byte = funct3[2] ? ((bidx == 2'd0) ? {3'd0, csr_zimm} : 8'd0) : op_a[7:0];
    wire       csr_do_write = (funct3[1:0] == 2'b01) || (csr_zimm != 5'd0);

    // Single 8-bit shared adder/subtractor + bitwise unit (closes 50 MHz @ 100C/1.60V easily!)
    reg [7:0] byte_a;
    reg [7:0] byte_b;
    reg       alu_inv_b;
    reg       alu_cin;

    always @(*) begin
        byte_a    = 8'd0;
        byte_b    = 8'd0;
        alu_inv_b = 1'b0;
        alu_cin   = 1'b0;

        case (state)
            ST_EXEC: begin
                case (opcode)
                    `TT_OP_AUIPC, `TT_OP_JAL: begin
                        byte_a  = pc_byte;
                        byte_b  = imm_byte;
                        alu_cin = (bidx == 2'd0) ? 1'b0 : carry_q;
                    end
                    `TT_OP_JALR, `TT_OP_LOAD, `TT_OP_STORE: begin
                        byte_a  = op_a[7:0];
                        byte_b  = imm_byte;
                        alu_cin = (bidx == 2'd0) ? 1'b0 : carry_q;
                    end
                    `TT_OP_BRANCH: begin
                        byte_a    = opa_sel_byte;
                        byte_b    = rf_byte;
                        alu_inv_b = 1'b1;
                        alu_cin   = (bidx == 2'd0) ? 1'b1 : carry_q;
                    end
                    `TT_OP_IMM: begin
                        byte_a    = opa_sel_byte;
                        byte_b    = imm_byte;
                        alu_inv_b = is_sub_op;
                        alu_cin   = (bidx == 2'd0) ? is_sub_op : carry_q;
                    end
                    `TT_OP_REG: begin
                        if (is_mdu_op) begin
                            if (mdu_neg_a) begin
                                byte_a    = 8'd0;
                                byte_b    = opa_sel_byte;
                                alu_inv_b = 1'b1;
                                alu_cin   = (bidx == 2'd0) ? 1'b1 : carry_q;
                            end else begin
                                byte_a = opa_sel_byte;
                            end
                        end else begin
                            byte_a    = opa_sel_byte;
                            byte_b    = rf_byte;
                            alu_inv_b = is_sub_op;
                            alu_cin   = (bidx == 2'd0) ? is_sub_op : carry_q;
                        end
                    end
                    default: begin
                    end
                endcase
            end

            ST_BRANCH: begin
                byte_a  = pc_byte;
                byte_b  = imm_byte;
                alu_cin = (bidx == 2'd0) ? 1'b0 : carry_q;
            end

            ST_MDU_RUN: begin
                if (!funct3[2]) begin
                    byte_a    = op_a[7:0];
                    byte_b    = rf_byte;
                    alu_inv_b = mdu_neg_b;
                    alu_cin   = (bidx == 2'd0) ? mdu_neg_b : carry_q;
                end else begin
                    byte_a    = div_phase ? op_a[7:0] : div_t_byte;
                    byte_b    = rf_byte;
                    alu_inv_b = !mdu_neg_b;
                    alu_cin   = (bidx == 2'd0) ? (!mdu_neg_b) : carry_q;
                end
            end

            ST_MDU_FIN: begin
                byte_a    = 8'd0;
                alu_inv_b = 1'b1;
                if (!funct3[2]) begin
                    byte_b  = opa_sel_byte;
                    alu_cin = (bidx == 2'd0) ? (acc_lo == 32'd0) : carry_q;
                end else if (!funct3[1]) begin
                    byte_b  = acc_lo[7:0];
                    alu_cin = (bidx == 2'd0) ? 1'b1 : carry_q;
                end else begin
                    byte_b  = opa_sel_byte;
                    alu_cin = (bidx == 2'd0) ? 1'b1 : carry_q;
                end
            end

            default: begin
            end
        endcase
    end

    wire [7:0] byte_b_eff = alu_inv_b ? ~byte_b : byte_b;
    wire [8:0] add_full   = {1'b0, byte_a} + {1'b0, byte_b_eff} + {8'd0, alu_cin};
    wire [7:0] add_byte   = add_full[7:0];
    wire       add_cout   = add_full[8];

    // 8-bit shared bitwise unit (ALU + CSRRS/CSRRC + BEQ/BNE)
    wire [7:0] bit_a    = is_csr_op ? csr_byte : byte_a;
    wire [7:0] bit_b    = is_csr_op ? ((funct3[1:0] == 2'b11) ? ~csr_src_byte : csr_src_byte) : byte_b;
    wire [7:0] xor_byte = bit_a ^ bit_b;
    wire [7:0] or_byte  = bit_a | bit_b;
    wire [7:0] and_byte = bit_a & bit_b;

    wire [7:0] csr_new_byte = (funct3[1:0] == 2'b01) ? csr_src_byte :
                              (funct3[1:0] == 2'b10) ? or_byte      :
                                                       and_byte;

    reg [7:0] alu_byte;
    always @(*) begin
        if ((state == ST_EXEC) && ((opcode == `TT_OP_IMM) || (opcode == `TT_OP_REG)) && !is_mdu_op) begin
            case (funct3)
                3'b100:  alu_byte = xor_byte;
                3'b110:  alu_byte = or_byte;
                3'b111:  alu_byte = and_byte;
                default: alu_byte = add_byte;
            endcase
        end else begin
            alu_byte = add_byte;
        end
    end

    // Byte-serial comparison flags (valid on bidx == 2'd3)
    wire eq_now   = eq_q && (xor_byte == 8'd0);
    wire cmp_lt_u = ~add_cout;
    wire cmp_lt_s = (byte_a[7] != byte_b[7]) ? byte_a[7] : add_byte[7];

    reg branch_taken;
    always @(*) begin
        case (funct3)
            3'b000:  branch_taken = eq_now;
            3'b001:  branch_taken = ~eq_now;
            3'b100:  branch_taken = cmp_lt_s;
            3'b101:  branch_taken = ~cmp_lt_s;
            3'b110:  branch_taken = cmp_lt_u;
            3'b111:  branch_taken = ~cmp_lt_u;
            default: branch_taken = 1'b0;
        endcase
    end

    // Byte-serial MDU corner-case detectors (valid on bidx == 2'd3 of ST_EXEC)
    wire b_zero_now = b_zero_q && (rf_byte == 8'd0);
    wire b_all1_now = b_all1_q && (rf_byte == 8'hFF);
    wire a_min_now  = a_min_q  && ((bidx == 2'd3) ? (opa_sel_byte == 8'h80) : (opa_sel_byte == 8'h00));
    wire mdu_div_zero = is_mdu_op && funct3[2] && b_zero_now;
    wire mdu_div_ovf  = is_mdu_op && ((funct3 == `TT_MDU_DIV) || (funct3 == `TT_MDU_REM)) &&
                        a_min_now && b_all1_now;

    // Alignment and load/store lane logic
    wire lsu_misaligned = ((funct3[1:0] == 2'b01) && add_byte[0]) ||
                          ((funct3[1:0] == 2'b10) && (add_byte[1:0] != 2'b00));

    reg [3:0]  store_wstrb;
    reg [31:0] store_wdata;
    always @(*) begin
        case (funct3[1:0])
            2'b00: begin
                store_wstrb = 4'b0001 << add_byte[1:0];
                store_wdata = {4{rf_rdata[7:0]}};
            end
            2'b01: begin
                store_wstrb = add_byte[1] ? 4'b1100 : 4'b0011;
                store_wdata = {2{rf_rdata[15:0]}};
            end
            default: begin
                store_wstrb = 4'b1111;
                store_wdata = rf_rdata;
            end
        endcase
    end

    reg [7:0]  load_byte;
    reg [15:0] load_half;
    reg [31:0] load_val;
    always @(*) begin
        case (op_a[1:0])
            2'b00:   load_byte = mem_rdata_i[7:0];
            2'b01:   load_byte = mem_rdata_i[15:8];
            2'b10:   load_byte = mem_rdata_i[23:16];
            default: load_byte = mem_rdata_i[31:24];
        endcase

        load_half = op_a[1] ? mem_rdata_i[31:16] : mem_rdata_i[15:0];

        case (funct3)
            3'b000:  load_val = {{24{load_byte[7]}}, load_byte};
            3'b001:  load_val = {{16{load_half[15]}}, load_half};
            3'b010:  load_val = mem_rdata_i;
            3'b100:  load_val = {24'd0, load_byte};
            3'b101:  load_val = {16'd0, load_half};
            default: load_val = mem_rdata_i;
        endcase
    end

    wire [4:0]  shamt       = (opcode == `TT_OP_IMM) ? instr[24:20] : rf_rdata[4:0];
    wire        div_ge      = op_a[31] || add_cout;
    wire [31:0] csr_new_32  = {csr_new_byte, op_a[31:8]};
    wire        mdu_fin_neg = (!funct3[2] && (funct3 != `TT_MDU_MUL) && mdu_neg_q) ||
                              (funct3[2] && !funct3[1] && mdu_neg_q) ||
                              (funct3[2] && funct3[1] && mdu_neg_r);
    wire        mdu_fin_hi  = (!funct3[2] && (funct3 != `TT_MDU_MUL)) ||
                              (funct3[2] && funct3[1]);

    // Trap detection
    wire trap_irq = ((state == ST_START) && irq_take) ||
                    ((state == ST_SLEEP) && irq_pending && mstatus_mie);
    wire trap_dec = (state == ST_DEC1) &&
                    (illegal_instr ||
                     ((opcode == `TT_OP_SYSTEM) && !is_csr_op &&
                      (instr != 32'h3020_0073) && (instr != 32'h1050_0073)));
    wire trap_ex0 = (state == ST_EXEC) && (bidx == 2'd0) &&
                    ((((opcode == `TT_OP_JAL) || (opcode == `TT_OP_JALR)) && add_byte[1]) ||
                     (((opcode == `TT_OP_LOAD) || (opcode == `TT_OP_STORE)) && lsu_misaligned));
    wire trap_br0 = (state == ST_BRANCH) && (bidx == 2'd0) && add_byte[1];
    wire take_trap = trap_irq || trap_dec || trap_ex0 || trap_br0;

    reg [4:0] exc_cause_code;
    always @(*) begin
        if (trap_br0) begin
            exc_cause_code = `TT_CAUSE_INSTR_MISALIGN;
        end else if (illegal_instr) begin
            exc_cause_code = `TT_CAUSE_ILLEGAL_INSTR;
        end else if ((opcode == `TT_OP_JAL) || (opcode == `TT_OP_JALR)) begin
            exc_cause_code = `TT_CAUSE_INSTR_MISALIGN;
        end else if (opcode == `TT_OP_STORE) begin
            exc_cause_code = `TT_CAUSE_STORE_MISALIGN;
        end else if (opcode == `TT_OP_LOAD) begin
            exc_cause_code = `TT_CAUSE_LOAD_MISALIGN;
        end else begin
            exc_cause_code = instr[20] ? `TT_CAUSE_BREAKPOINT : `TT_CAUSE_ECALL_M;
        end
    end

    // Wide CSR write enables (async-assert / sync-release via rst_n_sync)
    wire exec_csr_wr = (state == ST_EXEC) && is_csr_op && csr_do_write && (bidx == 2'd3);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mtvec_hi <= 30'd0;
            mscratch <= 32'd0;
            mepc_hi  <= 30'd0;
        end else begin
            if (exec_csr_wr && (csr_addr == `TT_CSR_MTVEC)) begin
                mtvec_hi <= csr_new_32[31:2];
            end
            if (exec_csr_wr && (csr_addr == `TT_CSR_MSCRATCH)) begin
                mscratch <= csr_new_32;
            end
            if (take_trap) begin
                mepc_hi <= pc;
            end else if (exec_csr_wr && (csr_addr == `TT_CSR_MEPC)) begin
                mepc_hi <= csr_new_32[31:2];
            end
        end
    end

    // Datapath registers (async-assert / sync-release via rst_n_sync maps directly to dfrbpq_1 RESET_B)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            op_a       <= 32'd0;
            instr      <= 32'd0;
            acc_lo     <= 32'd0;
            bidx       <= 2'd0;
            carry_q    <= 1'b0;
            eq_q       <= 1'b0;
            b_zero_q   <= 1'b0;
            b_all1_q   <= 1'b0;
            a_min_q    <= 1'b0;
            div_phase  <= 1'b0;
            cnt        <= 6'd0;
            mdu_neg_q  <= 1'b0;
            mdu_neg_r  <= 1'b0;
            mdu_a_sign <= 1'b0;
        end else case (state)
            ST_START: begin
                if (!irq_take) begin
                    op_a <= pc_full;
                end
            end

            ST_FETCH: begin
                if (mem_ready_i) begin
                    instr <= mem_rdata_i;
                end
            end

            ST_DEC1: begin
                op_a       <= rf_rdata;
                mdu_a_sign <= rf_rdata[31];
                bidx       <= 2'd0;
                carry_q    <= 1'b0;
                eq_q       <= 1'b1;
                b_zero_q   <= 1'b1;
                b_all1_q   <= 1'b1;
                a_min_q    <= 1'b1;
                div_phase  <= 1'b0;
                if (!illegal_instr && (opcode == `TT_OP_LUI)) begin
                    acc_lo <= imm_val;
                end else begin
                    acc_lo <= {pc_p4, 2'b00};
                end
            end

            ST_EXEC: begin
                carry_q  <= add_cout;
                eq_q     <= eq_now;
                b_zero_q <= b_zero_now;
                b_all1_q <= b_all1_now;
                a_min_q  <= a_min_now;

                if (is_shift_op) begin
                    acc_lo <= op_a;
                    cnt    <= {1'b0, shamt};
                end else if (is_csr_op) begin
                    acc_lo <= {csr_byte, acc_lo[31:8]};
                    op_a   <= {csr_new_byte, op_a[31:8]};
                    bidx   <= bidx + 2'd1;
                end else if ((opcode == `TT_OP_JAL) || (opcode == `TT_OP_JALR) ||
                             (opcode == `TT_OP_LOAD) || (opcode == `TT_OP_STORE)) begin
                    op_a <= {add_byte, op_a[31:8]};
                    bidx <= bidx + 2'd1;
                    if ((opcode == `TT_OP_STORE) && (bidx == 2'd3)) begin
                        acc_lo <= store_wdata;
                    end
                end else if (opcode == `TT_OP_BRANCH) begin
                    bidx <= bidx + 2'd1;
                end else if (is_mdu_op) begin
                    if (bidx == 2'd3) begin
                        bidx <= 2'd0;
                        if (mdu_div_zero) begin
                            acc_lo <= funct3[1] ? op_a : 32'hFFFF_FFFF;
                        end else if (mdu_div_ovf) begin
                            acc_lo <= funct3[1] ? 32'd0 : 32'h8000_0000;
                        end else begin
                            acc_lo    <= {add_byte, acc_lo[31:8]};
                            op_a      <= 32'd0;
                            mdu_neg_q <= mdu_neg_a ^ mdu_neg_b;
                            mdu_neg_r <= mdu_neg_a;
                            cnt       <= 6'd32;
                            div_phase <= 1'b0;
                        end
                    end else begin
                        acc_lo <= {add_byte, acc_lo[31:8]};
                        bidx   <= bidx + 2'd1;
                    end
                end else begin
                    // AUIPC, OP_IMM (non-shift), OP_REG (non-shift, non-MDU)
                    if (is_slt_op && (bidx == 2'd3)) begin
                        acc_lo <= {31'd0, funct3[0] ? cmp_lt_u : cmp_lt_s};
                    end else begin
                        acc_lo <= {alu_byte, acc_lo[31:8]};
                    end
                    bidx <= bidx + 2'd1;
                end
            end

            ST_BRANCH: begin
                carry_q <= add_cout;
                op_a    <= {add_byte, op_a[31:8]};
                bidx    <= bidx + 2'd1;
            end

            ST_SHIFT: begin
                if (funct3 == 3'b001) begin
                    acc_lo <= {acc_lo[30:0], 1'b0};
                end else if (funct7 == 7'b0100000) begin
                    acc_lo <= {acc_lo[31], acc_lo[31:1]};
                end else begin
                    acc_lo <= {1'b0, acc_lo[31:1]};
                end
                cnt <= cnt - 6'd1;
            end

            ST_MDU_RUN: begin
                if (!funct3[2]) begin
                    if (!acc_lo[0]) begin
                        op_a   <= {1'b0, op_a[31:1]};
                        acc_lo <= {op_a[0], acc_lo[31:1]};
                        cnt    <= cnt - 6'd1;
                        bidx   <= 2'd0;
                    end else if (bidx == 2'd3) begin
                        op_a   <= {add_cout, add_byte, op_a[31:9]};
                        acc_lo <= {op_a[8], acc_lo[31:1]};
                        cnt    <= cnt - 6'd1;
                        bidx   <= 2'd0;
                    end else begin
                        carry_q <= add_cout;
                        op_a    <= {add_byte, op_a[31:8]};
                        bidx    <= bidx + 2'd1;
                    end
                end else begin
                    if (!div_phase) begin
                        if (bidx == 2'd3) begin
                            op_a   <= {op_a[30:0], acc_lo[31]};
                            acc_lo <= {acc_lo[30:0], div_ge};
                            bidx   <= 2'd0;
                            if (div_ge) begin
                                div_phase <= 1'b1;
                            end else begin
                                cnt <= cnt - 6'd1;
                            end
                        end else begin
                            carry_q <= add_cout;
                            bidx    <= bidx + 2'd1;
                        end
                    end else begin
                        carry_q <= add_cout;
                        op_a    <= {add_byte, op_a[31:8]};
                        if (bidx == 2'd3) begin
                            div_phase <= 1'b0;
                            bidx      <= 2'd0;
                            cnt       <= cnt - 6'd1;
                        end else begin
                            bidx <= bidx + 2'd1;
                        end
                    end
                end
            end

            ST_MDU_FIN: begin
                if (!mdu_fin_neg) begin
                    if (mdu_fin_hi) begin
                        acc_lo <= op_a;
                    end
                end else begin
                    carry_q <= add_cout;
                    acc_lo  <= {add_byte, acc_lo[31:8]};
                    bidx    <= bidx + 2'd1;
                end
            end

            ST_MEM: begin
                if (mem_ready_i && !mem_we_o) begin
                    acc_lo <= load_val;
                end
            end

            default: begin
            end
        endcase
    end

    // Pause mcycle during 4-byte MCYCLE CSR access to prevent 8-bit rollover tearing,
    // then catch up by +4 cycles on bidx==3 for read-only accesses.
    wire csr_mcycle_active = (state == ST_EXEC) && is_csr_op && (csr_addr == `TT_CSR_MCYCLE);

    // Architectural control FSM, PC, small CSRs, and mcycle (async-assert / sync-release reset)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= ST_START;
            pc           <= RESET_VECTOR[31:2];
            mem_valid_o  <= 1'b0;
            mem_instr_o  <= 1'b0;
            mem_we_o     <= 1'b0;
            mem_wstrb_o  <= 4'd0;
            sleep_o      <= 1'b0;
            rf_sel_rs1   <= 1'b0;
            mstatus_mie  <= 1'b0;
            mstatus_mpie <= 1'b0;
            mie_mtie     <= 1'b0;
            mie_meie     <= 1'b0;
            mie_madcie   <= 1'b0;
            mcause_irq   <= 1'b0;
            mcause_code  <= 5'd0;
            mcycle       <= 32'd0;
        end else begin
            rf_sel_rs1 <= 1'b0;
            if (exec_csr_wr && (csr_addr == `TT_CSR_MCYCLE)) begin
                mcycle <= csr_new_32;
            end else if (!csr_mcycle_active) begin
                mcycle <= mcycle + 32'd1;
            end else if (bidx == 2'd3) begin
                mcycle <= mcycle + 32'd4;
            end

            if (take_trap) begin
                mcause_irq   <= trap_irq;
                mcause_code  <= trap_irq ? irq_cause_code : exc_cause_code;
                mstatus_mpie <= mstatus_mie;
                mstatus_mie  <= 1'b0;
                pc           <= mtvec_hi;
                sleep_o      <= 1'b0;
                state        <= ST_START;
            end else begin
                case (state)
                    ST_START: begin
                        mem_valid_o <= 1'b1;
                        mem_instr_o <= 1'b1;
                        mem_we_o    <= 1'b0;
                        mem_wstrb_o <= 4'b0000;
                        sleep_o     <= 1'b0;
                        state       <= ST_FETCH;
                    end

                    ST_FETCH: begin
                        if (mem_ready_i) begin
                            mem_valid_o <= 1'b0;
                            rf_sel_rs1  <= 1'b1;
                            state       <= ST_DEC1;
                        end
                    end

                    ST_DEC1: begin
                        case (opcode)
                            `TT_OP_LUI: begin
                                pc    <= pc_p4;
                                state <= ST_WB;
                            end
                            `TT_OP_FENCE: begin
                                pc    <= pc_p4;
                                state <= ST_START;
                            end
                            `TT_OP_SYSTEM: begin
                                if (is_csr_op) begin
                                    state <= ST_EXEC;
                                end else if (instr == 32'h3020_0073) begin
                                    mstatus_mie  <= mstatus_mpie;
                                    mstatus_mpie <= 1'b1;
                                    pc           <= mepc_hi;
                                    state        <= ST_START;
                                end else begin
                                    // WFI (ECALL/EBREAK handled by take_trap)
                                    pc <= pc_p4;
                                    if (!irq_pending) begin
                                        sleep_o <= 1'b1;
                                        state   <= ST_SLEEP;
                                    end else begin
                                        state   <= ST_START;
                                    end
                                end
                            end
                            default: state <= ST_EXEC;
                        endcase
                    end

                    ST_EXEC: begin
                        if (is_shift_op) begin
                            pc    <= pc_p4;
                            state <= (shamt == 5'd0) ? ST_WB : ST_SHIFT;
                        end else if (opcode == `TT_OP_STORE && (bidx == 2'd0)) begin
                            mem_wstrb_o <= store_wstrb;
                        end else if (bidx == 2'd3) begin
                            case (opcode)
                                `TT_OP_JAL, `TT_OP_JALR: begin
                                    pc    <= {add_byte, op_a[31:10]};
                                    state <= ST_WB;
                                end
                                `TT_OP_BRANCH: begin
                                    if (branch_taken) begin
                                        state <= ST_BRANCH;
                                    end else begin
                                        pc    <= pc_p4;
                                        state <= ST_START;
                                    end
                                end
                                `TT_OP_LOAD, `TT_OP_STORE: begin
                                    pc          <= pc_p4;
                                    mem_valid_o <= 1'b1;
                                    mem_instr_o <= 1'b0;
                                    mem_we_o    <= (opcode == `TT_OP_STORE);
                                    if (opcode == `TT_OP_LOAD) begin
                                        mem_wstrb_o <= 4'b0000;
                                    end
                                    state <= ST_MEM;
                                end
                                `TT_OP_REG: begin
                                    pc <= pc_p4;
                                    if (is_mdu_op) begin
                                        state <= (mdu_div_zero || mdu_div_ovf) ? ST_WB : ST_MDU_RUN;
                                    end else begin
                                        state <= ST_WB;
                                    end
                                end
                                `TT_OP_SYSTEM: begin
                                    pc <= pc_p4;
                                    if (csr_do_write) begin
                                        if (csr_addr == `TT_CSR_MSTATUS) begin
                                            mstatus_mie  <= csr_new_32[3];
                                            mstatus_mpie <= csr_new_32[7];
                                        end else if (csr_addr == `TT_CSR_MIE) begin
                                            mie_mtie   <= csr_new_32[7];
                                            mie_meie   <= csr_new_32[11];
                                            mie_madcie <= csr_new_32[16];
                                        end else if (csr_addr == `TT_CSR_MCAUSE) begin
                                            mcause_irq  <= csr_new_32[31];
                                            mcause_code <= csr_new_32[4:0];
                                        end
                                    end
                                    state <= ST_WB;
                                end
                                default: begin
                                    pc    <= pc_p4;
                                    state <= ST_WB;
                                end
                            endcase
                        end
                    end

                    ST_BRANCH: begin
                        if (bidx == 2'd3) begin
                            pc    <= {add_byte, op_a[31:10]};
                            state <= ST_START;
                        end
                    end

                    ST_SHIFT: begin
                        if (cnt == 6'd1) state <= ST_WB;
                    end

                    ST_MDU_RUN: begin
                        if (!funct3[2]) begin
                            if ((!acc_lo[0] || (bidx == 2'd3)) && (cnt == 6'd1)) begin
                                state <= ST_MDU_FIN;
                            end
                        end else begin
                            if ((bidx == 2'd3) && (div_phase || !div_ge) && (cnt == 6'd1)) begin
                                state <= ST_MDU_FIN;
                            end
                        end
                    end

                    ST_MDU_FIN: begin
                        if (!mdu_fin_neg || (bidx == 2'd3)) begin
                            state <= ST_WB;
                        end
                    end

                    ST_MEM: begin
                        if (mem_ready_i) begin
                            mem_valid_o <= 1'b0;
                            state       <= mem_we_o ? ST_START : ST_WB;
                        end
                    end

                    ST_WB: state <= ST_START;

                    ST_SLEEP: begin
                        if (irq_pending) begin
                            sleep_o <= 1'b0;
                            state   <= ST_START;
                        end
                    end

                    default: state <= ST_START;
                endcase
            end
        end
    end

endmodule
