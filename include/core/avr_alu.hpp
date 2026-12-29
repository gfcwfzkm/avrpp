#ifndef AVR_ALU_HPP
#define AVR_ALU_HPP
#include "core/avr_config.hpp"

namespace avrpp {

enum class AluOperation : uint8_t {
  // Pass-through instructions where the ALU only forwards a value
  kPassRd = 0,  // No operation, Rd unchanged (Used by loads, stores, jumps, branches, bit-operations and such)
  kPassRr,      // Rd <- Rr           MOV Rd, Rr
  kPassImm,     // Rd <- K            LDI Rd, K  and SER Rd (alias LDI Rd, 0xFF)
  // Addition
  kAdd,   // Rd <- Rd + Rr      ADD Rd, Rr and LSL Rd (alias ADD Rd, Rd)  FLAGS!
  kAdc,   // Rd <- Rd + Rr + C  ADC Rd, Rr and ROL Rd (alias ADC Rd, Rd)  FLAGS!
  kAdiw,  // Rd+1:Rd <- Rd + 1:Rd + K ADIW Rd+1:Rd, K  (adds register pair  with a constant?) FLAGS
  // Subtraction and comparison
  kSub,   // Rd <- Rd - Rr      SUB Rd, Rr and SUBI Rd, K  FLAGS!   (no ADDI - GCC uses SUBI with a negative value)
  kSbc,   // Rd <- Rd - Rr - C  SBC Rd, Rr and SBCI Rd, K  FLAGS!
  kCp,    // FLAGS of Rd - Rr and Rd - K   So it's like Sub but without writing Rd
  kCpc,   // FLAGS of Rd - Rr - C    Like Sbc but without writing Rd
  kSbiw,  // Rd+1:Rd <- Rd+1:Rd - K  SBIW Rd+1:Rd, K  (like ADIW but for substraction?) FLAGS!
  kNeg,   // Rd <- 0 - Rd       NEG Rd   FLAGS!
  // Logic
  kAnd,  // Rd <- Rd & Rr      AND Rd, Rr and ANDI Rd, K and TST Rd (alias AND Rd, Rd) and CBR Rd, K (alias ANDI Rd,
         // 0xFF
         // - K) FLAGS!
  kOr,   // Rd <- Rd | Rr      OR Rd, Rr and ORI Rd, K and SBR Rd, K (alias ORI Rd, K) FLAGS!
  kEor,  // Rd <- Rd ^ Rr      EOR Rd, Rr and CLR Rd (alias EOR Rd, Rd) XOR basically, FLAGS!
  kCom,  // Rd <- 0xFF - Rd    COM Rd  FLAGS!
  // Increment and decrement
  kInc,  // Rd <- Rd + 1       INC Rd   FLAGS!
  kDec,  // Rd <- Rd - 1       DEC Rd   FLAGS!
  // Shifts and nibble swap
  kLsr,   // Logical shift left  LSR Rd   FLAGS!
  kRor,   // Rotate right through carry  ROR Rd   FLAGSè
  kAsr,   // Arithmetic shift right  ASR Rd FLAGS!
  kSwap,  // Swap the nibbles   SWAP Rd
  // Multiplication (but only on cores with MUL/AVR4 and above, not AVR1/2/25/31/rc)
  // Note that all multiplications write the 16-bit result into R1:R0, never to Rd
  kMulU,    // Unsigned x Unsigned        MUL Rd, Rr  FLAGS!
  kMulS,    // Signed x Signed            MULS Rd, Rr  FLAGS!
  kMulSu,   // Signed Rd x Unsigned Rr    MULSU Rd, Rr  FLAGS!
  kFMulU,   // (Unsigned x Unsigned) << 1 FMUL Rd, Rr  FLAGS!
  kFMulS,   // (Signed x Signed) << 1     FMULS Rd, Rr  FLAGS!
  kFMulSu,  // (Signed Rd x Unsigned Rr) << 1  FMULSU Rd, Rr  FLAGS!
  // T Flag weirdness - moving single bits
  kBst,  // T <- Rd(b)  BST Rd, b
  kBld,  // Rd(b) <- T  BLD Rd, b
};

struct AluPorts {
  AluOperation op{AluOperation::kPassRd};
  uint8_t rd_val_i{0};     // Rd
  uint8_t rr_val_i{0};     // Rr
  uint16_t pair_val_i{0};  // Rd+1:Rd
  uint8_t imm6_i{0};       // C
  uint8_t sreg_i{0};

  uint8_t res8_o{0};
  uint16_t res16_o{0};  // Only used by the MUL instructions
  uint8_t sreg_o{0};
};

class Alu {
  // Rebuilds SREG: flags whose bit is set in `updated` take the computed values h/v/n/z/c
  // (S = N ^ V), every other flag - and always I and T - keeps its old value.
  // The mask covers bits 0..5 (C,Z,N,V,S,H); bits 6..7 (T,I) are never touched here.
  static constexpr uint8_t UpdateSreg(uint8_t old_sreg, bool h, bool v, bool n, bool z, bool c,
                                      uint8_t updated = UINT8_C(0x3F)) noexcept {
    const bool s = n ^ v;
    uint8_t res = old_sreg & ~unsigned{updated};  // Keep the flags this operation must not touch

    res |= h ? (1U << sreg_bit::kH) : 0U;
    res |= s ? (1U << sreg_bit::kS) : 0U;
    res |= v ? (1U << sreg_bit::kV) : 0U;
    res |= n ? (1U << sreg_bit::kN) : 0U;
    res |= z ? (1U << sreg_bit::kZ) : 0U;
    res |= c ? (1U << sreg_bit::kC) : 0U;

    return res;
  }

  static constexpr void EvalComb(AluPorts& port) noexcept {
    bool h{false};
    bool v{false};
    bool n{false};
    bool z{false};
    bool c{false};

    port.res8_o = 0;
    port.res16_o = 0;
    port.sreg_o = port.sreg_i;

    switch (port.op) {
      // Pass-Through instructions
      case AluOperation::kPassRd:
        port.res8_o = port.rd_val_i;
        break;
      case AluOperation::kPassRr:
        [[fallthrough]];
      case AluOperation::kPassImm:
        port.res8_o = port.rr_val_i;
        break;
      // Additions
      case AluOperation::kAdd:
        [[fallthrough]];
      case AluOperation::kAdc: {
        // Add the carry flag on ADC but not on ADD - otherwise those two add instructions are identical
        const uint8_t cin = (port.op == AluOperation::kAdc && Bit<sreg_bit::kC>(port.sreg_i)) ? UINT8_C(1) : UINT8_C(0);
        const uint8_t res = port.rd_val_i + port.rr_val_i + cin;

        // Now the weird formulas for the SREG bits update, according to 6.1.2 of the Instrunction Set Manual
        const bool rd3 = Bit<3>(port.rd_val_i);
        const bool rr3 = Bit<3>(port.rr_val_i);
        const bool r3 = Bit<3>(res);
        const bool rd7 = Bit<7>(port.rd_val_i);
        const bool rr7 = Bit<7>(port.rr_val_i);
        const bool r7 = Bit<7>(res);

        h = (rd3 && rr3) || (rr3 && !r3) || (!r3 && rd3);
        v = (rd7 && rr7 && !r7) || (!rd7 && !rr7 && r7);
        n = r7;
        z = (res == 0);
        c = (rd7 && rr7) || (rr7 && !r7) || (!r7 && rd7);

        port.res8_o = res;
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c);
      } break;

      // Subtractions
      case AluOperation::kSub:
        [[fallthrough]];
      case AluOperation::kSbc:
        [[fallthrough]];
      case AluOperation::kCp:
        [[fallthrough]];
      case AluOperation::kCpc: {
        const bool use_carry = (port.op == AluOperation::kSbc || port.op == AluOperation::kCpc);
        const uint8_t cin = use_carry && Bit<sreg_bit::kC>(port.sreg_i) ? UINT8_C(1) : UINT8_C(0);
        const uint8_t res = port.rd_val_i - port.rr_val_i - cin;

        const bool rd3 = Bit<3>(port.rd_val_i);
        const bool rr3 = Bit<3>(port.rr_val_i);
        const bool r3 = Bit<3>(res);
        const bool rd7 = Bit<7>(port.rd_val_i);
        const bool rr7 = Bit<7>(port.rr_val_i);
        const bool r7 = Bit<7>(res);

        h = (!rd3 && rr3) || (rr3 && r3) || (r3 && !rd3);
        v = (rd7 && !rr7 && !r7) || (!rd7 && rr7 && r7);
        n = r7;
        z = (res == 0) && (!use_carry || Bit<sreg_bit::kZ>(port.sreg_i));
        c = (!rd7 && rr7) || (rr7 && r7) || (r7 && !rd7);

        if (port.op == AluOperation::kCp || port.op == AluOperation::kCpc) {
          // CP and CPC do not write the result to Rd, so we need to restore the original value of Rd
          port.res8_o = port.rd_val_i;
        } else {
          port.res8_o = res;
        }
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c);
      } break;

      // Logic operations
      case AluOperation::kAnd:
        [[fallthrough]];
      case AluOperation::kOr:
        [[fallthrough]];
      case AluOperation::kEor: {
        uint8_t res{0};
        if (port.op == AluOperation::kAnd) {
          res = port.rd_val_i & port.rr_val_i;
        } else if (port.op == AluOperation::kOr) {
          res = port.rd_val_i | port.rr_val_i;
        } else {
          res = port.rd_val_i ^ port.rr_val_i;
        }

        v = false;
        n = Bit<7>(res);
        z = (res == 0);

        port.res8_o = res;
        // H and C are unchanged for the logical operations (manual 6.4 - 6.6)
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c, UINT8_C(0x1E));
      } break;

      case AluOperation::kCom: {
        const uint8_t res = ~port.rd_val_i;

        v = false;
        n = Bit<7>(res);
        z = (res == 0);
        c = true;

        port.res8_o = res;
        // H is unchanged for COM (manual 6.12)
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c, UINT8_C(0x1F));
      } break;

      case AluOperation::kNeg: {
        const uint8_t res = UINT8_C(0) - port.rd_val_i;

        h = Bit<3>(res) || Bit<3>(port.rd_val_i);
        v = (port.rd_val_i == 0x80);
        n = Bit<7>(res);
        z = (res == 0);
        c = (port.rd_val_i != 0);

        port.res8_o = res;
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c);
      } break;

      case AluOperation::kInc:
        [[fallthrough]];
      case AluOperation::kDec: {
        const uint8_t res = (port.op == AluOperation::kInc) ? port.rd_val_i + UINT8_C(1) : port.rd_val_i - UINT8_C(1);

        v = (port.op == AluOperation::kInc) ? (port.rd_val_i == 0x7F) : (port.rd_val_i == 0x80);
        n = Bit<7>(res);
        z = (res == 0);

        port.res8_o = res;
        // H and C are unchanged for INC/DEC (manual 6.17, 6.18)
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c, UINT8_C(0x1E));
      } break;

      case AluOperation::kLsr:
        [[fallthrough]];
      case AluOperation::kRor:
        [[fallthrough]];
      case AluOperation::kAsr: {
        // LSR shifts in 0, ASR shifts in bit 7, ROR shifts in the OLD carry flag
        const bool msb = (port.op == AluOperation::kRor && Bit<sreg_bit::kC>(port.sreg_i)) ||
                         (port.op == AluOperation::kAsr && Bit<7>(port.rd_val_i));
        const uint8_t res = (msb ? 0x80U : 0U) | (unsigned{port.rd_val_i} >> 1U);

        c = Bit<0>(port.rd_val_i);
        n = Bit<7>(res);
        v = n ^ c;
        z = (res == 0);

        port.res8_o = res;
        // H is unchanged for all three shifts (manual 6.6, 6.19, 6.20)
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c, UINT8_C(0x1F));
      } break;

      case AluOperation::kSwap: {
        port.res8_o = (unsigned{port.rd_val_i} << 4U) | (unsigned{port.rd_val_i} >> 4U);
      } break;

      case AluOperation::kAdiw:
        [[fallthrough]];
      case AluOperation::kSbiw: {
        const uint16_t p = port.pair_val_i;
        const uint16_t res = (port.op == AluOperation::kAdiw) ? p + port.imm6_i : p - port.imm6_i;

        const bool rdh7 = Bit<15>(p);
        const bool r15 = Bit<15>(res);

        v = (port.op == AluOperation::kAdiw) ? (!rdh7 && r15) : (rdh7 && !r15);
        c = (port.op == AluOperation::kAdiw) ? (rdh7 && !r15) : (!rdh7 && r15);
        n = r15;
        z = (res == 0);

        port.res16_o = res;
        // H is unchanged for ADIW/SBIW (manual 6.3, 6.30)
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c, UINT8_C(0x1F));
      } break;

      case AluOperation::kMulU:
        [[fallthrough]];
      case AluOperation::kMulS:
        [[fallthrough]];
      case AluOperation::kMulSu:
        [[fallthrough]];
      case AluOperation::kFMulU:
        [[fallthrough]];
      case AluOperation::kFMulS:
        [[fallthrough]];
      case AluOperation::kFMulSu: {
        const int16_t op_d = (port.op == AluOperation::kMulU || port.op == AluOperation::kFMulU)
                                 ? static_cast<int16_t>(static_cast<uint16_t>(port.rd_val_i))
                                 : static_cast<int16_t>(static_cast<int8_t>(port.rd_val_i));
        const int16_t op_r = (port.op == AluOperation::kMulS || port.op == AluOperation::kFMulS)
                                 ? static_cast<int16_t>(static_cast<int8_t>(port.rr_val_i))
                                 : static_cast<int16_t>(static_cast<uint16_t>(port.rr_val_i));
        const auto raw_prod = static_cast<uint16_t>(op_d * op_r);
        const bool is_frac =
            (port.op == AluOperation::kFMulU || port.op == AluOperation::kFMulS || port.op == AluOperation::kFMulSu);

        c = Bit<15>(raw_prod);  // Carry is always Bit 15 of unshifted product
        const uint16_t final_prod = is_frac ? static_cast<uint16_t>(unsigned{raw_prod} << 1U) : raw_prod;
        z = (final_prod == 0);
        port.res16_o = final_prod;
        // Only Z and C are updated by the multiply instructions (manual 6.49 - 6.54)
        port.sreg_o = UpdateSreg(port.sreg_i, h, v, n, z, c, UINT8_C(0x03));
      } break;

      case AluOperation::kBst: {
        const bool bval = ((unsigned{port.rd_val_i} >> (port.imm6_i & 7U)) & 1U) != 0;
        port.sreg_o = bval ? static_cast<uint8_t>(port.sreg_i | (1U << sreg_bit::kT))
                           : static_cast<uint8_t>(port.sreg_i & ~(1U << sreg_bit::kT));
        // BST does not modify Rd, so forward it unchanged
        port.res8_o = port.rd_val_i;
      } break;

      case AluOperation::kBld: {
        const unsigned mask = 1U << (port.imm6_i & 7U);
        // Rd(b) <- T; the whole SREG is unchanged (manual 6.8)
        port.res8_o = Bit<sreg_bit::kT>(port.sreg_i) ? static_cast<uint8_t>(port.rd_val_i | mask)
                                                     : static_cast<uint8_t>(port.rd_val_i & ~mask);
      } break;

      default:
        // panic, shouldn't be possible!
        break;
    }
  }
};

}  // namespace avrpp

#endif  // AVR_ALU_HPP