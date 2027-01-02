#!/usr/bin/env python3
"""
NusantaraCORE Lean Tiny Tapeout (tt_um_nusantara_core: RV32EM + QSPI + GPIO/IRQ)
RV32EM + Zicsr Firmware Generator.

Generates tt/test/tt_firmware.hex (32-bit little-endian words) using ONLY RV32E
registers x0..x15, exercising:
  Stage 1: RV32E ALU imm/reg ops, LUI, AUIPC, x0 write protection
  Stage 2: Control flow (BEQ/BNE/BLT/BGE/BLTU/BGEU, JAL, JALR, FENCE)
  Stage 3: QSPI/SPI PSRAM load/store all widths & lanes (SB/SH/SW, LB/LBU/LH/LHU/LW)
  Stage 4: Full RV32M (MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU + div0 & INT_MIN/-1)
  Stage 5: Zicsr (CSRRW/S/C/WI/SI/CI, mcycle, mtvec)
  Stage 6: Lean MMIO GPIO (`0x4000_0000`) readback & output check
  Stage 7: WFI low-noise sleep + all 3 synchronized external IRQs:
           - ADC IRQ (`ui_in[1]`, mcause=0x8000_0010): read gpio_in (`ui_in[7:4]`),
             scale via RV32M MUL/DIV, write result (45 = 7'h2D) to uo_out[6:0], MRET
           - EXT IRQ (`ui_in[2]`, mcause=0x8000_000B): ack via uo_out[6:0]=7'h52, MRET
           - TIMER IRQ (`ui_in[3]`, mcause=0x8000_0007): ack via uo_out[6:0]=7'h53, MRET
  Stage 8: Post-MRET checks + final GPIO=7'h2D + PSRAM PASS signature 0xCAFE_BABE
"""

import os

# Memory Map
MEM_FLASH_BASE = 0x0000_0000
MEM_PSRAM_BASE = 0x2000_0000
MEM_MMIO_BASE  = 0x4000_0000

# PSRAM mailbox offsets from MEM_PSRAM_BASE
OFF_RESULT       = 0x00
OFF_STAGE        = 0x04
OFF_ACTUAL       = 0x08
OFF_EXPECTED     = 0x0C
OFF_ADC_DONE     = 0x20
OFF_ADC_MCAUSE   = 0x24
OFF_ADC_SCALED   = 0x28
OFF_EXT_DONE     = 0x2C
OFF_EXT_MCAUSE   = 0x30
OFF_TMR_DONE     = 0x34
OFF_TMR_MCAUSE   = 0x38
OFF_SCRATCH      = 0x40
OFF_EXC_PTR      = 0x70
OFF_EXC_LOG      = 0x80

# CSR addresses
CSR_MSTATUS  = 0x300
CSR_MIE      = 0x304
CSR_MTVEC    = 0x305
CSR_MSCRATCH = 0x340
CSR_MEPC     = 0x341
CSR_MCAUSE   = 0x342
CSR_MIP      = 0x344
CSR_MCYCLE   = 0xB00

# Testbench handshake constants (must match tt/test/tb_tt_um_nusantara_core.v)
GPIO_IN_STIM   = 0x6            # 6 decimal on ui_in[7:5]
GPIO_SCALED    = (GPIO_IN_STIM * 9) // 2  # 27 = 6'h1B
GPIO_ARM_ADC   = 0x01
GPIO_ARM_EXT   = 0x02
GPIO_ARM_TMR   = 0x03
GPIO_ARM_WFI0  = 0x04
GPIO_ARM_UART  = 0x05
GPIO_ACK_EXT   = 0x32
GPIO_ACK_TMR   = 0x33
GPIO_ACK_WFI0  = 0x34
PASS_SIGNATURE = 0xCAFE_BABE

# MMIO register offsets from MEM_MMIO_BASE (0x4000_0000)
MMIO_GPIO_STATUS = 0x00
MMIO_UART_DATA   = 0x04
MMIO_UART_STATUS = 0x08
MMIO_UART_DIV    = 0x0C


def u32(val):
    return val & 0xFFFF_FFFF


def s32(val):
    val &= 0xFFFF_FFFF
    return val - 0x1_0000_0000 if (val & 0x8000_0000) else val


class RV32EAssembler:
    """Two-pass RV32EM + Zicsr assembler enforcing RV32E register set (x0..x15)."""

    def __init__(self, base_addr=0):
        self.base_addr = base_addr
        self.items = []
        self.labels = {}
        self.pc = base_addr

    @staticmethod
    def _chk_reg(r):
        if not (0 <= r <= 15):
            raise ValueError(f"RV32E register out of range (must be x0..x15): x{r}")
        return r

    def label(self, name):
        if name in self.labels:
            raise ValueError(f"Duplicate label: {name}")
        self.labels[name] = self.pc

    def _emit(self, encoder, text=""):
        pc = self.pc
        self.items.append((pc, encoder, text))
        self.pc += 4

    @classmethod
    def _enc_r(cls, opcode, rd, funct3, rs1, rs2, funct7, chk_rs2=True):
        cls._chk_reg(rd)
        cls._chk_reg(rs1)
        if chk_rs2:
            cls._chk_reg(rs2)
        return ((funct7 & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | \
               ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)

    @classmethod
    def _enc_i(cls, opcode, rd, funct3, rs1, imm):
        cls._chk_reg(rd)
        cls._chk_reg(rs1)
        if imm < -2048 or imm > 2047:
            raise ValueError(f"I-type immediate out of range: {imm}")
        return ((imm & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | \
               ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)

    @classmethod
    def _enc_s(cls, opcode, funct3, rs1, rs2, imm):
        cls._chk_reg(rs1)
        cls._chk_reg(rs2)
        if imm < -2048 or imm > 2047:
            raise ValueError(f"S-type immediate out of range: {imm}")
        imm12 = imm & 0xFFF
        return (((imm12 >> 5) & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | \
               ((funct3 & 0x7) << 12) | ((imm12 & 0x1F) << 7) | (opcode & 0x7F)

    @classmethod
    def _enc_b(cls, opcode, funct3, rs1, rs2, offset):
        cls._chk_reg(rs1)
        cls._chk_reg(rs2)
        if offset % 2 != 0 or offset < -4096 or offset > 4094:
            raise ValueError(f"B-type offset out of range: {offset}")
        imm = offset & 0x1FFF
        b12   = (imm >> 12) & 0x1
        b10_5 = (imm >> 5)  & 0x3F
        b4_1  = (imm >> 1)  & 0xF
        b11   = (imm >> 11) & 0x1
        return (b12 << 31) | (b10_5 << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | \
               ((funct3 & 0x7) << 12) | (b4_1 << 8) | (b11 << 7) | (opcode & 0x7F)

    @classmethod
    def _enc_u(cls, opcode, rd, imm20):
        cls._chk_reg(rd)
        return ((imm20 & 0xFFFFF) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)

    @classmethod
    def _enc_j(cls, opcode, rd, offset):
        cls._chk_reg(rd)
        if offset % 2 != 0 or offset < -1048576 or offset > 1048574:
            raise ValueError(f"J-type offset out of range: {offset}")
        imm = offset & 0x1FFFFF
        b20    = (imm >> 20) & 0x1
        b10_1  = (imm >> 1)  & 0x3FF
        b11    = (imm >> 11) & 0x1
        b19_12 = (imm >> 12) & 0xFF
        return (b20 << 31) | (b10_1 << 21) | (b11 << 20) | (b19_12 << 12) | \
               ((rd & 0x1F) << 7) | (opcode & 0x7F)

    def _resolve(self, target, pc):
        if isinstance(target, str):
            if target not in self.labels:
                raise ValueError(f"Undefined label: {target}")
            return self.labels[target] - pc
        return target

    # U-type
    def lui(self, rd, imm20):
        self._emit(lambda pc: self._enc_u(0x37, rd, imm20), f"lui x{rd}, 0x{imm20 & 0xFFFFF:x}")

    def auipc(self, rd, imm20):
        self._emit(lambda pc: self._enc_u(0x17, rd, imm20), f"auipc x{rd}, 0x{imm20 & 0xFFFFF:x}")

    # Jumps
    def jal(self, rd, target):
        self._emit(lambda pc: self._enc_j(0x6F, rd, self._resolve(target, pc)), f"jal x{rd}, {target}")

    def jalr(self, rd, rs1, imm=0):
        self._emit(lambda pc: self._enc_i(0x67, rd, 0, rs1, imm), f"jalr x{rd}, x{rs1}, {imm}")

    # Branches
    def beq(self, rs1, rs2, target):
        self._emit(lambda pc: self._enc_b(0x63, 0, rs1, rs2, self._resolve(target, pc)), f"beq x{rs1}, x{rs2}, {target}")

    def bne(self, rs1, rs2, target):
        self._emit(lambda pc: self._enc_b(0x63, 1, rs1, rs2, self._resolve(target, pc)), f"bne x{rs1}, x{rs2}, {target}")

    def blt(self, rs1, rs2, target):
        self._emit(lambda pc: self._enc_b(0x63, 4, rs1, rs2, self._resolve(target, pc)), f"blt x{rs1}, x{rs2}, {target}")

    def bge(self, rs1, rs2, target):
        self._emit(lambda pc: self._enc_b(0x63, 5, rs1, rs2, self._resolve(target, pc)), f"bge x{rs1}, x{rs2}, {target}")

    def bltu(self, rs1, rs2, target):
        self._emit(lambda pc: self._enc_b(0x63, 6, rs1, rs2, self._resolve(target, pc)), f"bltu x{rs1}, x{rs2}, {target}")

    def bgeu(self, rs1, rs2, target):
        self._emit(lambda pc: self._enc_b(0x63, 7, rs1, rs2, self._resolve(target, pc)), f"bgeu x{rs1}, x{rs2}, {target}")

    # Loads / Stores
    def lb(self, rd, rs1, imm=0):
        self._emit(lambda pc: self._enc_i(0x03, rd, 0, rs1, imm), f"lb x{rd}, {imm}(x{rs1})")

    def lh(self, rd, rs1, imm=0):
        self._emit(lambda pc: self._enc_i(0x03, rd, 1, rs1, imm), f"lh x{rd}, {imm}(x{rs1})")

    def lw(self, rd, rs1, imm=0):
        self._emit(lambda pc: self._enc_i(0x03, rd, 2, rs1, imm), f"lw x{rd}, {imm}(x{rs1})")

    def lbu(self, rd, rs1, imm=0):
        self._emit(lambda pc: self._enc_i(0x03, rd, 4, rs1, imm), f"lbu x{rd}, {imm}(x{rs1})")

    def lhu(self, rd, rs1, imm=0):
        self._emit(lambda pc: self._enc_i(0x03, rd, 5, rs1, imm), f"lhu x{rd}, {imm}(x{rs1})")

    def sb(self, rs2, rs1, imm=0):
        self._emit(lambda pc: self._enc_s(0x23, 0, rs1, rs2, imm), f"sb x{rs2}, {imm}(x{rs1})")

    def sh(self, rs2, rs1, imm=0):
        self._emit(lambda pc: self._enc_s(0x23, 1, rs1, rs2, imm), f"sh x{rs2}, {imm}(x{rs1})")

    def sw(self, rs2, rs1, imm=0):
        self._emit(lambda pc: self._enc_s(0x23, 2, rs1, rs2, imm), f"sw x{rs2}, {imm}(x{rs1})")

    # ALU Immediate
    def addi(self, rd, rs1, imm):
        self._emit(lambda pc: self._enc_i(0x13, rd, 0, rs1, imm), f"addi x{rd}, x{rs1}, {imm}")

    def slti(self, rd, rs1, imm):
        self._emit(lambda pc: self._enc_i(0x13, rd, 2, rs1, imm), f"slti x{rd}, x{rs1}, {imm}")

    def sltiu(self, rd, rs1, imm):
        self._emit(lambda pc: self._enc_i(0x13, rd, 3, rs1, imm), f"sltiu x{rd}, x{rs1}, {imm}")

    def xori(self, rd, rs1, imm):
        self._emit(lambda pc: self._enc_i(0x13, rd, 4, rs1, imm), f"xori x{rd}, x{rs1}, {imm}")

    def ori(self, rd, rs1, imm):
        self._emit(lambda pc: self._enc_i(0x13, rd, 6, rs1, imm), f"ori x{rd}, x{rs1}, {imm}")

    def andi(self, rd, rs1, imm):
        self._emit(lambda pc: self._enc_i(0x13, rd, 7, rs1, imm), f"andi x{rd}, x{rs1}, {imm}")

    def slli(self, rd, rs1, shamt):
        self._emit(lambda pc: self._enc_r(0x13, rd, 1, rs1, shamt & 0x1F, 0x00, chk_rs2=False), f"slli x{rd}, x{rs1}, {shamt}")

    def srli(self, rd, rs1, shamt):
        self._emit(lambda pc: self._enc_r(0x13, rd, 5, rs1, shamt & 0x1F, 0x00, chk_rs2=False), f"srli x{rd}, x{rs1}, {shamt}")

    def srai(self, rd, rs1, shamt):
        self._emit(lambda pc: self._enc_r(0x13, rd, 5, rs1, shamt & 0x1F, 0x20, chk_rs2=False), f"srai x{rd}, x{rs1}, {shamt}")

    # ALU Register
    def add(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 0, rs1, rs2, 0x00), f"add x{rd}, x{rs1}, x{rs2}")

    def sub(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 0, rs1, rs2, 0x20), f"sub x{rd}, x{rs1}, x{rs2}")

    def sll(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 1, rs1, rs2, 0x00), f"sll x{rd}, x{rs1}, x{rs2}")

    def slt(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 2, rs1, rs2, 0x00), f"slt x{rd}, x{rs1}, x{rs2}")

    def sltu(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 3, rs1, rs2, 0x00), f"sltu x{rd}, x{rs1}, x{rs2}")

    def xor(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 4, rs1, rs2, 0x00), f"xor x{rd}, x{rs1}, x{rs2}")

    def srl(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 5, rs1, rs2, 0x00), f"srl x{rd}, x{rs1}, x{rs2}")

    def sra(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 5, rs1, rs2, 0x20), f"sra x{rd}, x{rs1}, x{rs2}")

    def or_(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 6, rs1, rs2, 0x00), f"or x{rd}, x{rs1}, x{rs2}")

    def and_(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 7, rs1, rs2, 0x00), f"and x{rd}, x{rs1}, x{rs2}")

    # RV32M
    def mul(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 0, rs1, rs2, 0x01), f"mul x{rd}, x{rs1}, x{rs2}")

    def mulh(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 1, rs1, rs2, 0x01), f"mulh x{rd}, x{rs1}, x{rs2}")

    def mulhsu(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 2, rs1, rs2, 0x01), f"mulhsu x{rd}, x{rs1}, x{rs2}")

    def mulhu(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 3, rs1, rs2, 0x01), f"mulhu x{rd}, x{rs1}, x{rs2}")

    def div(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 4, rs1, rs2, 0x01), f"div x{rd}, x{rs1}, x{rs2}")

    def divu(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 5, rs1, rs2, 0x01), f"divu x{rd}, x{rs1}, x{rs2}")

    def rem(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 6, rs1, rs2, 0x01), f"rem x{rd}, x{rs1}, x{rs2}")

    def remu(self, rd, rs1, rs2):
        self._emit(lambda pc: self._enc_r(0x33, rd, 7, rs1, rs2, 0x01), f"remu x{rd}, x{rs1}, x{rs2}")

    # System / Fence / Zicsr
    def raw(self, word, text="raw"):
        w = u32(word)
        self._emit(lambda pc, val=w: val, text)

    def fence(self):
        self._emit(lambda pc: 0x0FF0_000F, "fence")

    def fence_i(self):
        self._emit(lambda pc: 0x0000_100F, "fence.i")

    def ecall(self):
        self._emit(lambda pc: 0x0000_0073, "ecall")

    def ebreak(self):
        self._emit(lambda pc: 0x0010_0073, "ebreak")

    def mret(self):
        self._emit(lambda pc: 0x3020_0073, "mret")

    def wfi(self):
        self._emit(lambda pc: 0x1050_0073, "wfi")

    def _enc_csr(self, rd, funct3, rs1_or_uimm, csr, is_imm=False):
        self._chk_reg(rd)
        if not is_imm:
            self._chk_reg(rs1_or_uimm)
        return ((csr & 0xFFF) << 20) | ((rs1_or_uimm & 0x1F) << 15) | \
               ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | 0x73

    def csrrw(self, rd, csr, rs1):
        self._emit(lambda pc: self._enc_csr(rd, 1, rs1, csr, False), f"csrrw x{rd}, 0x{csr:03x}, x{rs1}")

    def csrrs(self, rd, csr, rs1):
        self._emit(lambda pc: self._enc_csr(rd, 2, rs1, csr, False), f"csrrs x{rd}, 0x{csr:03x}, x{rs1}")

    def csrrc(self, rd, csr, rs1):
        self._emit(lambda pc: self._enc_csr(rd, 3, rs1, csr, False), f"csrrc x{rd}, 0x{csr:03x}, x{rs1}")

    def csrrwi(self, rd, csr, uimm):
        self._emit(lambda pc: self._enc_csr(rd, 5, uimm, csr, True), f"csrrwi x{rd}, 0x{csr:03x}, {uimm}")

    def csrrsi(self, rd, csr, uimm):
        self._emit(lambda pc: self._enc_csr(rd, 6, uimm, csr, True), f"csrrsi x{rd}, 0x{csr:03x}, {uimm}")

    def csrrci(self, rd, csr, uimm):
        self._emit(lambda pc: self._enc_csr(rd, 7, uimm, csr, True), f"csrrci x{rd}, 0x{csr:03x}, {uimm}")

    # Pseudos
    def nop(self):
        self.addi(0, 0, 0)

    def j(self, target):
        self.jal(0, target)

    def li(self, rd, val):
        self._chk_reg(rd)
        val = u32(val)
        sval = s32(val)
        if -2048 <= sval <= 2047:
            self.addi(rd, 0, sval)
        else:
            lo = val & 0xFFF
            if lo >= 0x800:
                lo -= 0x1000
                hi = ((val >> 12) + 1) & 0xFFFFF
            else:
                hi = (val >> 12) & 0xFFFFF
            self.lui(rd, hi)
            if lo != 0:
                self.addi(rd, rd, lo)

    def la(self, rd, label_name):
        self._chk_reg(rd)

        def _enc_auipc(pc):
            delta = self._resolve(label_name, pc)
            lo = delta & 0xFFF
            hi = (((delta >> 12) + 1) & 0xFFFFF) if lo >= 0x800 else ((delta >> 12) & 0xFFFFF)
            return self._enc_u(0x17, rd, hi)

        def _enc_addi(pc):
            delta = self._resolve(label_name, pc - 4)
            lo = delta & 0xFFF
            if lo >= 0x800:
                lo -= 0x1000
            return self._enc_i(0x13, rd, 0, rd, lo)

        self._emit(_enc_auipc, f"auipc x{rd}, %pcrel_hi({label_name})")
        self._emit(_enc_addi, f"addi x{rd}, x{rd}, %pcrel_lo({label_name})")

    def assemble(self):
        words = []
        listing = []
        for pc, encoder, text in self.items:
            word = u32(encoder(pc))
            words.append(word)
            listing.append((pc, word, text))
        return words, listing


def build_tt_firmware():
    asm = RV32EAssembler(MEM_FLASH_BASE)

    # RV32E Global Register Convention (x0..x15 ONLY):
    # x12 = MEM_PSRAM_BASE (0x2000_0000)
    # x13 = MEM_MMIO_BASE  (0x4000_0000)
    # x14 = expected value / scratch
    # x15 = fail check ID  / scratch
    R_RAM  = 12
    R_MMIO = 13
    R_EXP  = 14
    R_CODE = 15

    fail_id = [0]

    def set_stage(n):
        asm.addi(R_EXP, 0, n)
        asm.sw(R_EXP, R_RAM, OFF_STAGE)

    def check_eq(reg, expected):
        assert reg not in (R_EXP, R_CODE)
        fail_id[0] += 1
        fid = fail_id[0]
        asm.li(R_EXP, expected)
        asm.addi(R_CODE, 0, fid)
        lbl_ok = f"ok_{fid}"
        asm.beq(reg, R_EXP, lbl_ok)
        asm.addi(10, reg, 0)
        asm.j("fail_trap")
        asm.label(lbl_ok)

    def check_reg_eq(reg_a, reg_b):
        fail_id[0] += 1
        fid = fail_id[0]
        asm.addi(R_CODE, 0, fid)
        lbl_ok = f"ok_{fid}"
        asm.beq(reg_a, reg_b, lbl_ok)
        asm.addi(10, reg_a, 0)
        asm.addi(R_EXP, reg_b, 0)
        asm.j("fail_trap")
        asm.label(lbl_ok)

    # =========================================================================
    # Reset entry (PC = 0x0000_0000)
    # =========================================================================
    asm.label("_start")
    asm.li(R_RAM, MEM_PSRAM_BASE)
    asm.li(R_MMIO, MEM_MMIO_BASE)
    asm.sw(0, R_RAM, OFF_RESULT)

    # =========================================================================
    # STAGE 1: RV32E ALU imm/reg, LUI, AUIPC, x0 write protection
    # =========================================================================
    set_stage(1)

    asm.addi(0, 0, 77)
    asm.lui(0, 0x12345)
    check_eq(0, 0)

    asm.lui(2, 0xABCDE)
    check_eq(2, 0xABCDE000)
    auipc_pc = asm.pc
    asm.auipc(3, 0x00001)
    check_eq(3, u32(auipc_pc + 0x1000))

    asm.addi(4, 0, -10)
    check_eq(4, u32(-10))
    asm.slti(5, 4, -5)
    check_eq(5, 1)
    asm.sltiu(5, 4, 10)
    check_eq(5, 0)
    asm.sltiu(5, 4, -1)
    check_eq(5, 1)

    asm.li(6, 0x0000_05A5)
    asm.xori(7, 6, 0x0FF)
    check_eq(7, 0x0000_055A)
    asm.ori(7, 6, 0x0F0)
    check_eq(7, 0x0000_05F5)
    asm.andi(7, 6, 0x0F0)
    check_eq(7, 0x0000_00A0)

    asm.li(8, 0x8000_0012)
    asm.slli(9, 8, 4)
    check_eq(9, 0x0000_0120)
    asm.srli(9, 8, 4)
    check_eq(9, 0x0800_0001)
    asm.srai(9, 8, 4)
    check_eq(9, 0xF800_0001)
    # Boundary shift amounts: shamt=0 and shamt=31
    asm.slli(9, 8, 0)
    check_eq(9, 0x8000_0012)
    asm.srai(9, 8, 31)
    check_eq(9, 0xFFFF_FFFF)
    asm.srli(9, 8, 31)
    check_eq(9, 0x0000_0001)

    asm.li(4, 0x8000_0005)
    asm.addi(5, 0, 3)
    asm.add(6, 4, 5)
    check_eq(6, 0x8000_0008)
    asm.sub(6, 4, 5)
    check_eq(6, 0x8000_0002)
    asm.sll(6, 4, 5)
    check_eq(6, 0x0000_0028)
    asm.slt(6, 4, 5)
    check_eq(6, 1)
    asm.sltu(6, 4, 5)
    check_eq(6, 0)
    asm.xor(6, 4, 5)
    check_eq(6, 0x8000_0006)
    asm.srl(6, 4, 5)
    check_eq(6, 0x1000_0000)
    asm.sra(6, 4, 5)
    check_eq(6, 0xF000_0000)
    asm.or_(6, 4, 5)
    check_eq(6, 0x8000_0007)
    asm.and_(6, 4, 5)
    check_eq(6, 0x0000_0001)

    # =========================================================================
    # STAGE 2: Control Flow (All 6 Branches + JAL + JALR + FENCE)
    # =========================================================================
    set_stage(2)

    asm.addi(2, 0, -5)
    asm.addi(3, 0, 5)
    asm.addi(4, 0, -5)

    asm.beq(2, 3, "branch_fail")
    asm.beq(2, 4, "b_beq")
    asm.j("branch_fail")
    asm.label("b_beq")

    asm.bne(2, 4, "branch_fail")
    asm.bne(2, 3, "b_bne")
    asm.j("branch_fail")
    asm.label("b_bne")

    asm.blt(3, 2, "branch_fail")
    asm.blt(2, 3, "b_blt")
    asm.j("branch_fail")
    asm.label("b_blt")

    asm.bge(2, 3, "branch_fail")
    asm.bge(3, 2, "b_bge")
    asm.j("branch_fail")
    asm.label("b_bge")

    asm.bltu(2, 3, "branch_fail")
    asm.bltu(3, 2, "b_bltu")
    asm.j("branch_fail")
    asm.label("b_bltu")

    asm.bgeu(3, 2, "branch_fail")
    asm.bgeu(2, 3, "b_bgeu")
    asm.j("branch_fail")
    asm.label("b_bgeu")

    asm.addi(6, 0, 100)
    jal_pc = asm.pc
    asm.jal(1, "sub_add_23")
    check_eq(6, 123)
    check_eq(1, jal_pc + 4)

    asm.la(5, "jalr_ok")
    asm.ori(5, 5, 1)
    jalr_pc = asm.pc
    asm.jalr(5, 5, 0)
    asm.j("branch_fail")
    asm.label("jalr_ok")
    check_eq(5, jalr_pc + 4)

    asm.fence()
    asm.fence_i()
    asm.j("stage2_done")

    asm.label("sub_add_23")
    asm.addi(6, 6, 23)
    asm.jalr(0, 1, 0)

    asm.label("branch_fail")
    asm.addi(R_CODE, 0, 0x222)
    asm.addi(10, 0, 0)
    asm.addi(R_EXP, 0, 1)
    asm.j("fail_trap")

    asm.label("stage2_done")

    # =========================================================================
    # STAGE 3: QSPI/SPI PSRAM Load/Store All Widths & Byte Lanes
    # =========================================================================
    set_stage(3)

    asm.li(2, 0x1122_3344)
    asm.sw(2, R_RAM, OFF_SCRATCH)
    asm.lw(3, R_RAM, OFF_SCRATCH)
    check_eq(3, 0x1122_3344)

    asm.addi(4, 0, 0x81)
    asm.sb(4, R_RAM, OFF_SCRATCH + 0)
    asm.addi(4, 0, 0x7F)
    asm.sb(4, R_RAM, OFF_SCRATCH + 1)
    asm.addi(4, 0, 0xFE)
    asm.sb(4, R_RAM, OFF_SCRATCH + 2)
    asm.addi(4, 0, 0x05)
    asm.sb(4, R_RAM, OFF_SCRATCH + 3)

    asm.lw(3, R_RAM, OFF_SCRATCH)
    check_eq(3, 0x05FE_7F81)

    asm.lb(5, R_RAM, OFF_SCRATCH + 0)
    check_eq(5, 0xFFFF_FF81)
    asm.lbu(5, R_RAM, OFF_SCRATCH + 0)
    check_eq(5, 0x0000_0081)
    asm.lb(5, R_RAM, OFF_SCRATCH + 2)
    check_eq(5, 0xFFFF_FFFE)
    asm.lbu(5, R_RAM, OFF_SCRATCH + 3)
    check_eq(5, 0x0000_0005)

    asm.li(4, 0x80A5)
    asm.sh(4, R_RAM, OFF_SCRATCH + 4)
    asm.li(4, 0x7BCD)
    asm.sh(4, R_RAM, OFF_SCRATCH + 6)
    asm.lw(3, R_RAM, OFF_SCRATCH + 4)
    check_eq(3, 0x7BCD_80A5)

    asm.lh(5, R_RAM, OFF_SCRATCH + 4)
    check_eq(5, 0xFFFF_80A5)
    asm.lhu(5, R_RAM, OFF_SCRATCH + 4)
    check_eq(5, 0x0000_80A5)
    asm.lh(5, R_RAM, OFF_SCRATCH + 6)
    check_eq(5, 0x0000_7BCD)

    # =========================================================================
    # STAGE 4: Full RV32M (MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU + Edge Cases)
    # =========================================================================
    set_stage(4)

    asm.li(2, 12345)
    asm.li(3, -6789)
    asm.mul(4, 2, 3)
    check_eq(4, u32(12345 * -6789))

    asm.li(2, 0x8000_0000)
    asm.li(3, 0x8000_0000)
    asm.mulh(4, 2, 3)
    check_eq(4, 0x4000_0000)

    asm.addi(2, 0, -2)
    asm.addi(3, 0, 3)
    asm.mulh(4, 2, 3)
    check_eq(4, 0xFFFF_FFFF)

    # Signed MULH with zero operand (must not carry negation error)
    asm.addi(2, 0, -1)
    asm.addi(3, 0, 0)
    asm.mulh(4, 2, 3)
    check_eq(4, 0)

    asm.addi(2, 0, -1)
    asm.li(3, 0xFFFF_FFFF)
    asm.mulhsu(4, 2, 3)
    check_eq(4, 0xFFFF_FFFF)

    asm.li(2, 0x7FFF_FFFF)
    asm.mulhsu(4, 2, 3)
    check_eq(4, u32((0x7FFF_FFFF * 0xFFFF_FFFF) >> 32))

    asm.li(2, 0xFFFF_FFFF)
    asm.li(3, 0xFFFF_FFFF)
    asm.mulhu(4, 2, 3)
    check_eq(4, 0xFFFF_FFFE)

    asm.addi(2, 0, -100)
    asm.addi(3, 0, 7)
    asm.div(4, 2, 3)
    check_eq(4, u32(-14))

    asm.addi(3, 0, 0)
    asm.div(4, 2, 3)
    check_eq(4, 0xFFFF_FFFF)

    asm.li(2, 0x8000_0000)
    asm.addi(3, 0, -1)
    asm.div(4, 2, 3)
    check_eq(4, 0x8000_0000)

    asm.div(4, 2, 2)
    check_eq(4, 1)

    asm.li(2, 0xFFFF_FFFF)
    asm.addi(3, 0, 2)
    asm.divu(4, 2, 3)
    check_eq(4, 0x7FFF_FFFF)

    asm.addi(3, 0, 0)
    asm.divu(4, 2, 3)
    check_eq(4, 0xFFFF_FFFF)

    asm.addi(2, 0, -100)
    asm.addi(3, 0, 7)
    asm.rem(4, 2, 3)
    check_eq(4, u32(-2))

    asm.addi(3, 0, 0)
    asm.rem(4, 2, 3)
    check_eq(4, u32(-100))

    asm.li(2, 0x8000_0000)
    asm.addi(3, 0, -1)
    asm.rem(4, 2, 3)
    check_eq(4, 0)

    asm.li(2, 0xFFFF_FFFF)
    asm.addi(3, 0, 10)
    asm.remu(4, 2, 3)
    check_eq(4, 5)

    asm.addi(3, 0, 0)
    asm.remu(4, 2, 3)
    check_eq(4, 0xFFFF_FFFF)

    # =========================================================================
    # STAGE 5: Zicsr + mcycle + mtvec
    # =========================================================================
    set_stage(5)

    asm.li(2, 0x1234_5678)
    asm.csrrw(0, CSR_MSCRATCH, 2)
    asm.addi(3, 0, 0x0F)
    asm.csrrs(4, CSR_MSCRATCH, 3)
    check_eq(4, 0x1234_5678)
    asm.addi(3, 0, 0xF0)
    asm.csrrc(4, CSR_MSCRATCH, 3)
    check_eq(4, 0x1234_567F)
    asm.csrrwi(4, CSR_MSCRATCH, 0x15)
    check_eq(4, 0x1234_560F)
    asm.csrrsi(4, CSR_MSCRATCH, 0x0A)
    check_eq(4, 0x0000_0015)
    asm.csrrci(4, CSR_MSCRATCH, 0x05)
    check_eq(4, 0x0000_001F)
    # Verify uimm=0 does not modify CSR
    asm.csrrsi(4, CSR_MSCRATCH, 0)
    check_eq(4, 0x0000_001A)
    asm.csrrci(4, CSR_MSCRATCH, 0)
    check_eq(4, 0x0000_001A)
    asm.csrrs(4, CSR_MSCRATCH, 0)
    check_eq(4, 0x0000_001A)

    asm.csrrs(2, CSR_MCYCLE, 0)
    asm.nop()
    asm.csrrs(3, CSR_MCYCLE, 0)
    asm.sltu(4, 2, 3)
    check_eq(4, 1)

    # Verify atomic mcycle read across 0xFF rollover (no +256/-255 byte tearing)
    asm.addi(2, 0, 0xFC)
    asm.csrrw(0, CSR_MCYCLE, 2)
    asm.csrrs(3, CSR_MCYCLE, 0)
    asm.csrrs(4, CSR_MCYCLE, 0)
    asm.sub(5, 4, 3)
    asm.sltiu(6, 5, 220)
    check_eq(6, 1)
    asm.sltu(6, 0, 5)
    check_eq(6, 1)

    asm.la(2, "trap_handler")
    asm.csrrw(0, CSR_MTVEC, 2)
    asm.csrrs(3, CSR_MTVEC, 0)
    check_reg_eq(3, 2)

    # Synchronous exception checks (logged by trap_handler into OFF_EXC_LOG)
    asm.addi(2, 0, OFF_EXC_LOG)
    asm.sw(2, R_RAM, OFF_EXC_PTR)
    asm.ecall()                                               # cause 11
    asm.ebreak()                                              # cause 3
    asm.raw((1 << 20) | (16 << 7) | 0x13, "illegal rd=x16")   # cause 2
    asm.raw((0x3FF << 20) | (2 << 12) | (1 << 7) | 0x73, "illegal csr 0x3FF")  # cause 2
    asm.lw(3, R_RAM, OFF_SCRATCH + 2)                         # cause 4 (load misalign)
    asm.sw(2, R_RAM, OFF_SCRATCH + 2)                         # cause 6 (store misalign)
    asm.li(5, 0x0000_0555)
    asm.addi(6, 0, 2)
    asm.jalr(5, 6, 0)                                         # cause 0 (instr misalign; rd preserved)
    check_eq(5, 0x0000_0555)
    for exc_idx, exc_exp in enumerate((11, 3, 2, 2, 4, 6, 0)):
        asm.lw(3, R_RAM, OFF_EXC_LOG + exc_idx * 4)
        check_eq(3, exc_exp)

    # =========================================================================
    # STAGE 6: MMIO GPIO (`0x4000_0000`) & 8N1 UART TX/RX (`0x4000_0004..0x0C`)
    # GPIO_STATUS read: {16'd0, sleep, gpio_out[5:4], uart_tx, gpio_out[3:0],
    #                    gpio_in[2:0], irq_tmr, uart_rx, irq_ext, irq_adc, boot_qspi}
    # =========================================================================
    set_stage(6)

    asm.addi(2, 0, 0x2A)
    asm.sw(2, R_MMIO, MMIO_GPIO_STATUS)
    asm.lw(3, R_MMIO, MMIO_GPIO_STATUS)
    # Check gpio_in_sync[2:0] (bits [7:5]) == GPIO_IN_STIM (0x6)
    asm.srli(4, 3, 5)
    asm.andi(4, 4, 0x7)
    check_eq(4, GPIO_IN_STIM)
    # Check gpio_out_reg[3:0] (bits [11:8]) == 0xA, uart_tx (bit 12) == 1, gpio_out[5:4] (bits [14:13]) == 0x2
    asm.srli(4, 3, 8)
    asm.andi(4, 4, 0x7F)
    check_eq(4, 0x5A)  # {2'b10, 1'b1 (uart_tx idle), 4'b1010}

    # Check default UART_DIV == 434 (115200 baud @ 50 MHz), then switch to div=16 for sim
    asm.lw(3, R_MMIO, MMIO_UART_DIV)
    check_eq(3, 434)
    asm.addi(2, 0, 16)
    asm.sw(2, R_MMIO, MMIO_UART_DIV)
    asm.lw(3, R_MMIO, MMIO_UART_DIV)
    check_eq(3, 16)

    # Transmit banner 'N' (0x4E), 'C' (0x43) on uo_out[4]
    def uart_putc_imm(ch_val, idx):
        asm.label(f"utx_wait_{idx}")
        asm.lw(4, R_MMIO, MMIO_UART_STATUS)
        asm.andi(4, 4, 0x1)
        asm.bne(4, 0, f"utx_wait_{idx}")
        asm.addi(2, 0, ch_val)
        asm.sw(2, R_MMIO, MMIO_UART_DATA)

    uart_putc_imm(0x4E, 0)  # 'N'
    uart_putc_imm(0x43, 1)  # 'C'

    # Arm testbench to send 'O' (0x4F) and 'K' (0x4B) on ui_in[3] (uart_rx)
    asm.addi(2, 0, GPIO_ARM_UART)
    asm.sw(2, R_MMIO, MMIO_GPIO_STATUS)

    # Receive 2 bytes, check values, and echo both back on uo_out[4]
    for rx_idx, exp_ch in enumerate((0x4F, 0x4B)):
        asm.label(f"urx_wait_{rx_idx}")
        asm.lw(4, R_MMIO, MMIO_UART_STATUS)
        asm.andi(4, 4, 0x2)
        asm.beq(4, 0, f"urx_wait_{rx_idx}")
        asm.lw(5, R_MMIO, MMIO_UART_DATA)
        check_eq(5, exp_ch)
        asm.label(f"uecho_wait_{rx_idx}")
        asm.lw(4, R_MMIO, MMIO_UART_STATUS)
        asm.andi(4, 4, 0x1)
        asm.bne(4, 0, f"uecho_wait_{rx_idx}")
        asm.sw(5, R_MMIO, MMIO_UART_DATA)

    # Wait for final TX stop bit to complete and verify zero RX overrun
    asm.label("utx_drain")
    asm.lw(4, R_MMIO, MMIO_UART_STATUS)
    asm.andi(4, 4, 0x1)
    asm.bne(4, 0, "utx_drain")
    asm.lw(4, R_MMIO, MMIO_UART_STATUS)
    asm.andi(4, 4, 0x4)
    check_eq(4, 0)

    # =========================================================================
    # STAGE 7: WFI Low-Noise Sleep + All 3 External Synchronized IRQs
    # =========================================================================
    set_stage(7)

    # Clear ISR mailbox
    asm.sw(0, R_RAM, OFF_ADC_DONE)
    asm.sw(0, R_RAM, OFF_ADC_MCAUSE)
    asm.sw(0, R_RAM, OFF_ADC_SCALED)
    asm.sw(0, R_RAM, OFF_EXT_DONE)
    asm.sw(0, R_RAM, OFF_EXT_MCAUSE)
    asm.sw(0, R_RAM, OFF_TMR_DONE)
    asm.sw(0, R_RAM, OFF_TMR_MCAUSE)

    # Enable MADCIE (bit 16), MEIE (bit 11), MTIE (bit 7) in mie (keep mstatus.MIE = 0 first)
    asm.li(2, 0x0001_0880)
    asm.csrrs(0, CSR_MIE, 2)

    # 7.0 WFI with mstatus.MIE == 0 must wake on enabled IRQ without trapping
    asm.addi(2, 0, GPIO_ARM_WFI0)
    asm.sw(2, R_MMIO, 0)
    asm.wfi()
    # Verify TIMER ISR did NOT run
    asm.lw(2, R_RAM, OFF_TMR_DONE)
    check_eq(2, 0)
    # Ack wake-up and wait for MIP.MTIP (bit 7) to clear before enabling MIE
    asm.addi(2, 0, GPIO_ACK_WFI0)
    asm.sw(2, R_MMIO, 0)
    asm.label("wait_wfi0_clr")
    asm.csrrs(2, CSR_MIP, 0)
    asm.andi(2, 2, 0x80)
    asm.bne(2, 0, "wait_wfi0_clr")

    # Now enable global MIE (bit 3) in mstatus
    asm.csrrsi(0, CSR_MSTATUS, 0x8)

    # 7a. Arm ADC IRQ via gpio_out=0x01, enter WFI low-noise sleep
    asm.addi(2, 0, GPIO_ARM_ADC)
    asm.sw(2, R_MMIO, 0)
    asm.wfi()

    asm.lw(2, R_RAM, OFF_ADC_DONE)
    check_eq(2, 1)
    asm.lw(2, R_RAM, OFF_ADC_MCAUSE)
    check_eq(2, 0x8000_0010)
    asm.lw(2, R_RAM, OFF_ADC_SCALED)
    check_eq(2, GPIO_SCALED)

    # Verify MRET restored mstatus.MIE == 1
    asm.csrrs(2, CSR_MSTATUS, 0)
    asm.andi(2, 2, 0x8)
    check_eq(2, 0x8)

    # 7b. Arm EXT IRQ via gpio_out=0x02, enter WFI
    asm.addi(2, 0, GPIO_ARM_EXT)
    asm.sw(2, R_MMIO, 0)
    asm.wfi()

    asm.lw(2, R_RAM, OFF_EXT_DONE)
    check_eq(2, 1)
    asm.lw(2, R_RAM, OFF_EXT_MCAUSE)
    check_eq(2, 0x8000_000B)

    # 7c. Arm TIMER IRQ via gpio_out=0x03, enter WFI
    asm.addi(2, 0, GPIO_ARM_TMR)
    asm.sw(2, R_MMIO, 0)
    asm.wfi()

    asm.lw(2, R_RAM, OFF_TMR_DONE)
    check_eq(2, 1)
    asm.lw(2, R_RAM, OFF_TMR_MCAUSE)
    check_eq(2, 0x8000_0007)

    # =========================================================================
    # STAGE 8: Final Output & PASS Signature
    # =========================================================================
    set_stage(8)

    # Drive final scaled result (45 = 7'h2D) on uo_out[6:0]
    asm.addi(2, 0, GPIO_SCALED)
    asm.sw(2, R_MMIO, 0)

    # Write final PASS signature to PSRAM[0]
    asm.li(2, PASS_SIGNATURE)
    asm.sw(2, R_RAM, OFF_RESULT)

    asm.label("pass_loop")
    asm.j("pass_loop")

    # =========================================================================
    # Shared Failure Handler (x10=actual, x14=expected, x15=fail_id)
    # =========================================================================
    asm.label("fail_trap")
    asm.sw(10, R_RAM, OFF_ACTUAL)
    asm.sw(R_EXP, R_RAM, OFF_EXPECTED)
    asm.lui(11, 0xDEAD0)
    asm.or_(11, 11, R_CODE)
    asm.sw(11, R_RAM, OFF_RESULT)
    asm.label("fail_halt")
    asm.j("fail_halt")

    # =========================================================================
    # Trap Handler (synchronous exceptions + ADC/EXT/TIMER IRQs)
    # =========================================================================
    asm.label("trap_handler")
    asm.csrrs(6, CSR_MCAUSE, 0)

    # Synchronous exception (mcause[31] == 0): log cause, advance mepc += 4, mret
    asm.bge(6, 0, "exc_handler")

    # Check ADC IRQ (0x8000_0010)
    asm.li(7, 0x8000_0010)
    asm.beq(6, 7, "isr_adc")

    # Check EXT IRQ (0x8000_000B)
    asm.li(7, 0x8000_000B)
    asm.beq(6, 7, "isr_ext")

    # Check TIMER IRQ (0x8000_0007)
    asm.li(7, 0x8000_0007)
    asm.beq(6, 7, "isr_tmr")

    # Unexpected cause -> fail
    asm.addi(10, 6, 0)
    asm.addi(R_EXP, 7, 0)
    asm.addi(R_CODE, 0, 0x701)
    asm.j("fail_trap")

    # --- Synchronous exception handler ---
    asm.label("exc_handler")
    asm.lw(7, R_RAM, OFF_EXC_PTR)
    asm.add(8, R_RAM, 7)
    asm.sw(6, 8, 0)
    asm.addi(7, 7, 4)
    asm.sw(7, R_RAM, OFF_EXC_PTR)
    asm.csrrs(7, CSR_MEPC, 0)
    asm.addi(7, 7, 4)
    asm.csrrw(0, CSR_MEPC, 7)
    asm.mret()

    # --- ADC IRQ handler ---
    asm.label("isr_adc")
    asm.sw(6, R_RAM, OFF_ADC_MCAUSE)
    # Read synchronized gpio_in (ui_in[7:5]) from MMIO bits [7:5]
    asm.lw(8, R_MMIO, 0)
    asm.srli(8, 8, 5)
    asm.andi(8, 8, 0x7)
    # Scale via RV32M MUL + DIV: (gpio_in * 9) / 2 = 27 (6'h1B)
    asm.addi(9, 0, 9)
    asm.mul(8, 8, 9)
    asm.addi(9, 0, 2)
    asm.div(8, 8, 9)
    asm.sw(8, R_RAM, OFF_ADC_SCALED)
    # Write scaled result to MMIO GPIO (signals TB to deassert irq_adc_i)
    asm.sw(8, R_MMIO, 0)
    # Wait for synchronized irq_adc_sync (MMIO bit 1) to clear before MRET
    asm.label("wait_adc_clr")
    asm.lw(9, R_MMIO, 0)
    asm.andi(9, 9, 0x2)
    asm.bne(9, 0, "wait_adc_clr")
    asm.addi(9, 0, 1)
    asm.sw(9, R_RAM, OFF_ADC_DONE)
    asm.mret()

    # --- EXT IRQ handler ---
    asm.label("isr_ext")
    asm.sw(6, R_RAM, OFF_EXT_MCAUSE)
    asm.addi(8, 0, GPIO_ACK_EXT)
    asm.sw(8, R_MMIO, 0)
    asm.label("wait_ext_clr")
    asm.lw(9, R_MMIO, 0)
    asm.andi(9, 9, 0x4)
    asm.bne(9, 0, "wait_ext_clr")
    asm.addi(9, 0, 1)
    asm.sw(9, R_RAM, OFF_EXT_DONE)
    asm.mret()

    # --- TIMER IRQ handler ---
    asm.label("isr_tmr")
    asm.sw(6, R_RAM, OFF_TMR_MCAUSE)
    asm.addi(8, 0, GPIO_ACK_TMR)
    asm.sw(8, R_MMIO, 0)
    asm.label("wait_tmr_clr")
    asm.lw(9, R_MMIO, 0)
    asm.andi(9, 9, 0x10)
    asm.bne(9, 0, "wait_tmr_clr")
    asm.addi(9, 0, 1)
    asm.sw(9, R_RAM, OFF_TMR_DONE)
    asm.mret()

    return asm.assemble(), asm.labels


def main():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    out_hex = os.path.join(script_dir, "tt_firmware.hex")
    out_lst = os.path.join(script_dir, "tt_firmware.lst")

    (words, listing), labels = build_tt_firmware()

    FLASH_WORDS = 1024
    if len(words) > FLASH_WORDS:
        raise RuntimeError(f"Firmware size {len(words)} words exceeds FLASH_WORDS {FLASH_WORDS}")

    with open(out_hex, "w", encoding="ascii", newline="\n") as f:
        f.writelines(f"{w:08x}\n" for w in words)
        f.writelines("00000013\n" for _ in range(FLASH_WORDS - len(words)))

    addr_to_labels = {}
    for name, addr in labels.items():
        addr_to_labels.setdefault(addr, []).append(name)

    with open(out_lst, "w", encoding="ascii", newline="\n") as f:
        for pc, word, text in listing:
            f.writelines(f"\n{lbl}:\n" for lbl in addr_to_labels.get(pc, []))
            f.write(f"  0x{pc:04x}: {word:08x}    {text}\n")

    print(f"Generated {out_hex}: {len(words)} RV32EM words (padded to {FLASH_WORDS} words)")
    print(f"Generated {out_lst}: disassembly listing")
    print(f"Labels: _start=0x{labels['_start']:04x}, trap_handler=0x{labels['trap_handler']:04x}, "
          f"pass_loop=0x{labels['pass_loop']:04x}, fail_trap=0x{labels['fail_trap']:04x}")


if __name__ == "__main__":
    main()
