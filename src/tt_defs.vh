`ifndef TT_DEFS_VH
`define TT_DEFS_VH

// RV32E/M Opcodes
`define TT_OP_LUI               7'b0110111
`define TT_OP_AUIPC             7'b0010111
`define TT_OP_JAL               7'b1101111
`define TT_OP_JALR              7'b1100111
`define TT_OP_BRANCH            7'b1100011
`define TT_OP_LOAD              7'b0000011
`define TT_OP_STORE             7'b0100011
`define TT_OP_IMM               7'b0010011
`define TT_OP_REG               7'b0110011
`define TT_OP_FENCE             7'b0001111
`define TT_OP_SYSTEM            7'b1110011

// RV32M funct3 encodings
`define TT_MDU_MUL              3'b000
`define TT_MDU_MULH             3'b001
`define TT_MDU_MULHSU           3'b010
`define TT_MDU_MULHU            3'b011
`define TT_MDU_DIV              3'b100
`define TT_MDU_DIVU             3'b101
`define TT_MDU_REM              3'b110
`define TT_MDU_REMU             3'b111

// Machine CSR addresses (12-bit)
`define TT_CSR_MSTATUS          12'h300
`define TT_CSR_MIE              12'h304
`define TT_CSR_MTVEC            12'h305
`define TT_CSR_MSCRATCH         12'h340
`define TT_CSR_MEPC             12'h341
`define TT_CSR_MCAUSE           12'h342
`define TT_CSR_MIP              12'h344
`define TT_CSR_MCYCLE           12'hB00

// Exception and interrupt cause codes (5-bit lower field)
`define TT_CAUSE_INSTR_MISALIGN 5'd0
`define TT_CAUSE_ILLEGAL_INSTR  5'd2
`define TT_CAUSE_BREAKPOINT     5'd3
`define TT_CAUSE_LOAD_MISALIGN  5'd4
`define TT_CAUSE_STORE_MISALIGN 5'd6
`define TT_CAUSE_ECALL_M        5'd11

`define TT_CAUSE_IRQ_TIMER      5'd7
`define TT_CAUSE_IRQ_EXT        5'd11
`define TT_CAUSE_IRQ_ADC        5'd16

// Memory map upper nibbles (addr[31:28])
`define TT_MEM_FLASH_NIBBLE     4'h0
`define TT_MEM_PSRAM_NIBBLE     4'h2
`define TT_MEM_MMIO_NIBBLE      4'h4

`endif
