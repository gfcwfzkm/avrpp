#ifndef AVR_DECODER_HPP
#define AVR_DECODER_HPP

#include <array>
#include <format>
#include <string>
#include <string_view>

#include "core/avr_alu.hpp"
#include "core/avr_config.hpp"
#include "core/avr_regfile.hpp"

namespace avrpp {

enum class InstructionClass : uint8_t {
  kNop = 0,
  // ALU and register transfers
  kAluReg,    // ADD, ADC, SUB, SBC, AND, OR, EOR, CP, CPC and one-operand COM, NEG, INC, DEC, LSR, ROR, ASR, SWAP
  kAluImm,    // SUBI, SBCI, ANDI, ORI, CPI (R16..R31)
  kLdi,       // LDI (R16..R31)
  kMov,       // MOV
  kMovw,      // MOVW (register pair)
  kAdiwSbiw,  // ADIW, SBIW (R25:R24, X, Y, Z)
  kMul,       // MUL, MULS, MULSU, FMUL, FMULS, FMULSU
  // Jumps, branches and skips
  kRjmp,        // RJMP
  kIjmp,        // IJMP, EIJMP
  kJmp32,       // JMP (two words)
  kBrxx,        // BRBS, BRBC and their aliases (BREQ, BRNE, BRCS, ...)
  kSkipRegBit,  // SBRC, SBRS
  kSkipIoBit,   // SBIC, SBIS (I/O 0x00..0x1F)
  kCpse,        // CPSE
  // I/O, stack and data memory
  kIn,        // IN  (I/O 0x00..0x3F)
  kOut,       // OUT (I/O 0x00..0x3F)
  kSbiCbi,    // SBI, CBI (I/O 0x00..0x1F)
  kPush,      // PUSH
  kPop,       // POP
  kLdSt,      // LD, LDD, ST, STD via X, Y, Z
  kLdsSts16,  // LDS, STS, one-word form (AVRrc only)
  kLdsSts32,  // LDS, STS, two-word form
  // Program memory read, calls and returns
  kLpm,     // LPM, ELPM
  kRcall,   // RCALL
  kIcall,   // ICALL, EICALL
  kCall32,  // CALL (two words)
  kRet,     // RET, RETI
  // Status/T-flag bits and XMEGA extras
  kBsetBclr,  // BSET, BCLR and their aliases (SEI, CLI, SEC, CLC, ...)
  kBstBld,    // BST, BLD (register bit <-> T flag)
  kRmw,       // XCH, LAS, LAC, LAT (atomic read-modify-write via Z)
  kDes,       // DES (one encryption round) NOTE: (Not implemented atm)
  // System control
  kSleep,    // SLEEP
  kWdr,      // WDR
  kBreak,    // BREAK
  kSpm,      // SPM, SPM Z+
  kIllegal,  // Not an instruction on this core; default until a decode helper sets a class
};

/**
 * @brief Decoded Instruction
 * 
 * This class holds the decoded instruction - its Instruction Class, Alu Operation,
 * the involved registers or immediates as well as any other, additional information
 * needed to execute one AVR instruction.
 */
class DecodedInstruction {
 public:
  InstructionClass iclass{InstructionClass::kIllegal};
  AluOperation alu_op{AluOperation::kPassRd};
  uint8_t rd_addr{0};
  uint8_t rr_addr{0};
  uint8_t pair_addr{0};
  uint8_t imm8{0};
  uint8_t io_addr{0};
  uint8_t bit_idx{0};
  int16_t rel_offset{0};
  PtrReg ptr_sel{PtrReg::kNone};
  int8_t ptr_mod{0};  // 0 = static, +1 = post-inc, -1 = pre-dec
  uint8_t disp_q{0};  // 0..63 for Y+q / Z+q
  bool is_store{false};
  bool is_two_word{false};
  bool is_extended{false};
  bool bit_val{false};
  bool illegal{false};

  /**
   * @brief Convert the decoded instruction to assembly text
   *
   * Relative jumps and branches are printed as a signed word offset, not as a target address.
   * JMP and CALL print the full 22-bit word address.
   *
   * @param raw_inst   16-bit instruction word, only printed for illegal instructions
   * @param next_word  Second instruction word, only used by the two-word JMP, CALL, LDS and STS
   * @return Assembly text, e.g. "LDI R16, 0x2A"
   */
  std::string Disassemble(uint16_t raw_inst, uint16_t next_word) const {
    std::string text = "UNKNOWN";
    switch (illegal ? InstructionClass::kIllegal : iclass) {
      case InstructionClass::kIllegal: text = std::format("ILLEGAL (0x{:04X})", raw_inst); break;
      case InstructionClass::kNop:     text = "NOP"; break;
      case InstructionClass::kLdi:     text = std::format("LDI R{}, 0x{:02X}", rd_addr, imm8); break;
      case InstructionClass::kMov:     text = std::format("MOV R{}, R{}", rd_addr, rr_addr); break;
      case InstructionClass::kMovw:    
        text = std::format("MOVW R{}:R{}, R{}:R{}", (pair_addr * 2) + 1, pair_addr * 2, (rr_addr * 2) + 1, rr_addr * 2);
        break;
      case InstructionClass::kAdiwSbiw:
        text = std::format("{} R{}:R{}, {}", alu_op == AluOperation::kAdiw ? "ADIW" : "SBIW", (pair_addr * 2) + 1,
                           pair_addr * 2, imm8);
        break;
      case InstructionClass::kMul:   text = std::format("MUL* R{}, R{}", rd_addr, rr_addr); break;
      case InstructionClass::kIn:    text = std::format("IN R{}, 0x{:02X}", rd_addr, io_addr); break;
      case InstructionClass::kOut:   text = std::format("OUT 0x{:02X}, R{}", io_addr, rr_addr); break;
      case InstructionClass::kSbiCbi:
        text = std::format("{} 0x{:02X}, {}", bit_val ? "SBI" : "CBI", io_addr, bit_idx);
        break;
      case InstructionClass::kPush:   text = std::format("PUSH R{}", rd_addr); break;
      case InstructionClass::kPop:    text = std::format("POP R{}", rd_addr); break;
      case InstructionClass::kRjmp:   text = std::format("RJMP {:+d}", rel_offset); break;
      case InstructionClass::kIjmp:   text = is_extended ? "EIJMP" : "IJMP"; break;
      case InstructionClass::kJmp32:  text = std::format("JMP 0x{:04X}", TargetAddress(next_word)); break;
      case InstructionClass::kRcall:  text = std::format("RCALL {:+d}", rel_offset); break;
      case InstructionClass::kIcall:  text = is_extended ? "EICALL" : "ICALL"; break;
      case InstructionClass::kCall32: text = std::format("CALL 0x{:04X}", TargetAddress(next_word)); break;
      case InstructionClass::kRet:    text = bit_val ? "RETI" : "RET"; break;
      case InstructionClass::kCpse:   text = std::format("CPSE R{}, R{}", rd_addr, rr_addr); break;
      case InstructionClass::kSkipRegBit:
        text = std::format("{} R{}, {}", bit_val ? "SBRS" : "SBRC", rd_addr, bit_idx);
        break;
      case InstructionClass::kSkipIoBit:
        text = std::format("{} 0x{:02X}, {}", bit_val ? "SBIS" : "SBIC", io_addr, bit_idx);
        break;
      case InstructionClass::kBstBld:
        text = std::format("{} R{}, {}", alu_op == AluOperation::kBst ? "BST" : "BLD", rd_addr, bit_idx);
        break;
      case InstructionClass::kBsetBclr: {
        constexpr std::array<std::string_view, 8> kSetNames = {"SEC", "SEZ", "SEN", "SEV", "SES", "SEH", "SET", "SEI"};
        constexpr std::array<std::string_view, 8> kClrNames = {"CLC", "CLZ", "CLN", "CLV", "CLS", "CLH", "CLT", "CLI"};
        text = (bit_val ? kSetNames : kClrNames)[bit_idx & 7U];
        break;
      }
      case InstructionClass::kSleep:  text = "SLEEP"; break;
      case InstructionClass::kWdr:    text = "WDR"; break;
      case InstructionClass::kBreak:  text = "BREAK"; break;
      case InstructionClass::kSpm:    text = ptr_mod > 0 ? "SPM Z+" : "SPM"; break;
      case InstructionClass::kDes:    text = std::format("DES 0x{:X}", imm8); break;
      case InstructionClass::kRmw: {
        constexpr std::array<std::string_view, 4> kNames = {"XCH", "LAS", "LAC", "LAT"};
        text = std::format("{} Z, R{}", kNames[(imm8 - 4U) & 3U], rd_addr);
        break;
      }
      case InstructionClass::kLpm:
        text = std::format("{} R{}, Z{}", is_extended ? "ELPM" : "LPM", rd_addr, ptr_mod > 0 ? "+" : "");
        break;
      case InstructionClass::kLdsSts16:
        text = std::format("{} R{}, 0x{:02X}", is_store ? "STS16" : "LDS16", rd_addr, imm8);
        break;
      case InstructionClass::kLdsSts32:
        text = is_store ? std::format("STS 0x{:04X}, R{}", next_word, rr_addr)
                        : std::format("LDS R{}, 0x{:04X}", rd_addr, next_word);
        break;
      case InstructionClass::kLdSt: {
        char p = 'Z';
        if (ptr_sel == PtrReg::kX) {
          p = 'X';
        } else if (ptr_sel == PtrReg::kY) {
          p = 'Y';
        }
        const std::string_view pre = (ptr_mod < 0) ? "-" : "";
        const std::string_view post = (ptr_mod > 0) ? "+" : "";
        if (disp_q > 0) {
          text = is_store ? std::format("STD {}+{}, R{}", p, disp_q, rr_addr)
                          : std::format("LDD R{}, {}+{}", rd_addr, p, disp_q);
        } else {
          text = is_store ? std::format("ST {}{}{}, R{}", pre, p, post, rr_addr)
                          : std::format("LD R{}, {}{}{}", rd_addr, pre, p, post);
        }
        break;
      }
      case InstructionClass::kBrxx: {
        // bit_val == true -> BRBS s (branch if flag set), false -> BRBC s
        constexpr std::array<std::string_view, 8> kIfSet = {"BRCS", "BREQ", "BRMI", "BRVS",
                                                            "BRLT", "BRHS", "BRTS", "BRIE",};
        constexpr std::array<std::string_view, 8> kIfClr = {"BRCC", "BRNE", "BRPL", "BRVC",
                                                            "BRGE", "BRHC", "BRTC", "BRID",};
        text = std::format("{} {:+d}", (bit_val ? kIfSet : kIfClr)[bit_idx & 7U], rel_offset);
        break;
      }
      case InstructionClass::kAluImm:  // SUBI, SBCI, ANDI, ORI, CPI
        text = std::format("{}I R{}, 0x{:02X}", AluMnemonic(alu_op), rd_addr, imm8);
        break;
      case InstructionClass::kAluReg:
        text = IsUnary(alu_op) ? std::format("{} R{}", AluMnemonic(alu_op), rd_addr)
                               : std::format("{} R{}, R{}", AluMnemonic(alu_op), rd_addr, rr_addr);
        break;
    }
    return text;
  }

 private:
  /**
   * @brief Get the full target address of the two-word JMP and CALL
   *
   * @param next_word  Second instruction word, holds bits 15..0 of the address
   * @return 22-bit word address, bits 21..16 come from \a imm8
   */
  [[nodiscard]] constexpr uint32_t TargetAddress(uint16_t next_word) const noexcept {
    return (uint32_t{imm8} << 16U) | next_word;
  }

  /**
   * @brief Get the mnemonic of an ALU operation
   *
   * @param op  ALU operation to look up
   * @return Mnemonic without the immediate suffix (SUBI -> "SUB"), or "ALU" if the operation has no entry
   */
  [[nodiscard]] static constexpr std::string_view AluMnemonic(AluOperation op) noexcept {
    std::string_view name = "ALU";
    switch (op) {
      case AluOperation::kAdd:  name = "ADD";  break;
      case AluOperation::kAdc:  name = "ADC";  break;
      case AluOperation::kSub:  name = "SUB";  break;
      case AluOperation::kSbc:  name = "SBC";  break;
      case AluOperation::kAnd:  name = "AND";  break;
      case AluOperation::kOr:   name = "OR";   break;
      case AluOperation::kEor:  name = "EOR";  break;
      case AluOperation::kCp:   name = "CP";   break;
      case AluOperation::kCpc:  name = "CPC";  break;
      case AluOperation::kInc:  name = "INC";  break;
      case AluOperation::kDec:  name = "DEC";  break;
      case AluOperation::kCom:  name = "COM";  break;
      case AluOperation::kNeg:  name = "NEG";  break;
      case AluOperation::kSwap: name = "SWAP"; break;
      case AluOperation::kLsr:  name = "LSR";  break;
      case AluOperation::kRor:  name = "ROR";  break;
      case AluOperation::kAsr:  name = "ASR";  break;
      default:                                 break;
    }
    return name;
  }

  /**
   * @brief Check if an ALU operation only uses Rd
   *
   * @param op  ALU operation to check
   * @return true for one-operand operations (COM, NEG, INC, DEC, LSR, ROR, ASR, SWAP)
   */
  [[nodiscard]] static constexpr bool IsUnary(AluOperation op) noexcept {
    return op == AluOperation::kCom || op == AluOperation::kNeg || op == AluOperation::kInc ||
           op == AluOperation::kDec || op == AluOperation::kLsr || op == AluOperation::kRor ||
           op == AluOperation::kAsr || op == AluOperation::kSwap;
  }
};

/**
 * @brief Instruction Decoder
 * 
 * Decodes the instruction depending on the selected core configuration as 
 * a \a DecodedInstruction class.
 * 
 * @tparam Config  Core configuration, selects which instructions exist
 */
template <CoreConfig Config>
class Decoder {
 public:
  /**
   * @brief Decode the raw instruction
   * 
   * Decodes the raw 16-bit instruction word and returns a \a DecodedInstruction
   * 
   * @param instr  16-bit instruction word
   * @return Decoded instruction, with \a illegal set if it isn't a known instruction on this core
   */
  static constexpr DecodedInstruction DecodeCombinatorial(uint16_t instr) noexcept {
    DecodedInstruction d{};

    // registers and immediates usually are at the same locations, so we can extract them now already
    d.rd_addr = static_cast<uint8_t>(Slice<8, 4>(instr));
    d.rr_addr = static_cast<uint8_t>((uint32_t{Slice<9, 9>(instr)} << 4U) | Slice<3, 0>(instr));
    d.imm8    = static_cast<uint8_t>((uint32_t{Slice<11, 8>(instr)} << 4U) | Slice<3, 0>(instr));

    // And now just decoding it as explained in the notes, right?
    switch (Slice<15, 12>(instr)) {
      case 0x0U:  [[fallthrough]];
      case 0x1U:  [[fallthrough]];
      case 0x2U:  DecodeRegReg(instr, d); break;
      case 0x3U:  DecodeRegImm(instr, d, InstructionClass::kAluImm, AluOperation::kCp);  break;
      case 0x4U:  DecodeRegImm(instr, d, InstructionClass::kAluImm, AluOperation::kSbc); break;
      case 0x5U:  DecodeRegImm(instr, d, InstructionClass::kAluImm, AluOperation::kSub); break;
      case 0x6U:  DecodeRegImm(instr, d, InstructionClass::kAluImm, AluOperation::kOr);  break;
      case 0x7U:  DecodeRegImm(instr, d, InstructionClass::kAluImm, AluOperation::kAnd); break;
      case 0x8U:  [[fallthrough]];
      case 0xAU:  DecodeLdSt(instr, d);       break;
      case 0x9U:  DecodeMixedGroup(instr, d); break;
      case 0xBU:  DecodeInOut(instr, d);      break;
      case 0xCU:  DecodeRelJump(instr, d, InstructionClass::kRjmp);  break;
      case 0xDU:  DecodeRelJump(instr, d, InstructionClass::kRcall); break;
      case 0xEU:  DecodeRegImm(instr, d, InstructionClass::kLdi, AluOperation::kPassImm); break;
      case 0xFU:  DecodeBitBranch(instr, d); break;
      default: break;
    }

    // AVRrc has only R16..R31 — encodings referencing R0..R15 are not
    // instructions on that core (avr-as rejects them; the register file would
    // silently alias them onto R16..R31). 
    if constexpr (Config.is_avrrc) {
      switch (d.iclass) {
        case InstructionClass::kAluReg: {
          // Unary ALU ops (COM/NEG/SWAP/INC/DEC/ASR/LSR/ROR) use only Rd;
          // the generic Rr extraction is meaningless for them.
          const bool kUnary = d.alu_op == AluOperation::kCom || d.alu_op == AluOperation::kNeg ||
                              d.alu_op == AluOperation::kSwap || d.alu_op == AluOperation::kInc ||
                              d.alu_op == AluOperation::kDec || d.alu_op == AluOperation::kAsr ||
                              d.alu_op == AluOperation::kLsr || d.alu_op == AluOperation::kRor;
          if (d.rd_addr < 16 || (!kUnary && d.rr_addr < 16)) {
            d.iclass = InstructionClass::kIllegal;
          }
          break;
        }
        case InstructionClass::kMov:
        case InstructionClass::kCpse:
        case InstructionClass::kIn:    // rd/rr = bits 8:4 (DecodeInOut copies rd to rr)
        case InstructionClass::kOut:
        case InstructionClass::kLdSt:  // direct + indirect LD/ST copy rd to rr
          if (d.rd_addr < 16 || d.rr_addr < 16) {
            d.iclass = InstructionClass::kIllegal;
          }
          break;
        case InstructionClass::kPush:
        case InstructionClass::kPop:
        case InstructionClass::kSkipRegBit:  // SBRC/SBRS carry the register in Rd only
        case InstructionClass::kBstBld:      // BST/BLD carry the register in Rd only
          if (d.rd_addr < 16) {
            d.iclass = InstructionClass::kIllegal;
          }
          break;
        default:
          break;
      }
    }

    d.illegal = (d.iclass == InstructionClass::kIllegal);
    return d;
  }

 private:
  /**
   * @brief Decodes Register-to-Register instructions
   * 
   * Handles the instruction ranges from 0x0000 .. 0x2FFF:
   * NOP, MOVW, multiplies, CPSE, MOV and the two-register ALU operations
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeRegReg(uint16_t instr, DecodedInstruction& d) noexcept {
    switch (Slice<15, 10>(instr)) {
      case 0x00U: { 
        // Covers NOP, MOVW and MULS - the heavy work of this function, as the
        // avr core family needs to be respected here!
        switch (Slice<9, 8>(instr)) {
          case 0U: // NOP
            if (instr == 0x0000U) {
              d.iclass = InstructionClass::kNop;
            }
            break;
          case 1U: // MOVW
            if constexpr (Config.has_movw_lpmx) {
              d.iclass    = InstructionClass::kMovw;
              // Moving a word, so two byte regs are combined to a word reg
              d.pair_addr = static_cast<uint8_t>(Slice<7, 4>(instr));
              d.rr_addr   = static_cast<uint8_t>(Slice<3, 0>(instr));
            }
            break;
          case 2U: // Basic MUL
            if constexpr (Config.has_mul) {
              SetOP(d, InstructionClass::kMul, AluOperation::kMulS);
              // Only work with the upper 16 registers
              d.rd_addr = static_cast<uint8_t>(16U + Slice<7, 4>(instr));
              d.rr_addr = static_cast<uint8_t>(16U + Slice<3, 0>(instr));
            }
            break;
          default: // MULSU, FMULU, FMULS, FMULSU
            if constexpr (Config.has_mul) {
              // valid to be lazy and just lookup-table the 2 bits?
              constexpr std::array<AluOperation, 4> kMulMap = {
                AluOperation::kMulSu, AluOperation::kFMulU,
                AluOperation::kFMulS, AluOperation::kFMulSu,
              };
              SetOP(d, InstructionClass::kMul, kMulMap[(uint32_t{Slice<7,7>(instr)} << 1U) | Slice<3,3>(instr)]);
              // Result always lands in R1:R0, uses registers 16<=r<=23. 
              d.rd_addr = static_cast<uint8_t>(16U + Slice<6, 4>(instr));
              d.rr_addr = static_cast<uint8_t>(16U + Slice<2, 0>(instr));
            }
            break;
        }
        break;
      }
      case 0x01U: SetOP(d, InstructionClass::kAluReg, AluOperation::kCpc); break;
      case 0x02U: SetOP(d, InstructionClass::kAluReg, AluOperation::kSbc); break;
      case 0x03U: SetOP(d, InstructionClass::kAluReg, AluOperation::kAdd); break;
      case 0x04U: d.iclass = InstructionClass::kCpse;                      break;
      case 0x05U: SetOP(d, InstructionClass::kAluReg, AluOperation::kCp);  break;
      case 0x06U: SetOP(d, InstructionClass::kAluReg, AluOperation::kSub); break;
      case 0x07U: SetOP(d, InstructionClass::kAluReg, AluOperation::kAdc); break;
      case 0x08U: SetOP(d, InstructionClass::kAluReg, AluOperation::kAnd); break;
      case 0x09U: SetOP(d, InstructionClass::kAluReg, AluOperation::kEor); break;
      case 0x0AU: SetOP(d, InstructionClass::kAluReg, AluOperation::kOr);  break;
      case 0x0BU: SetOP(d, InstructionClass::kMov, AluOperation::kPassRr); break;
      default: break;
    }
  }

  /**
   * @brief Decodes Register-Immediate instructions
   * 
   * Handles the instruction ranges from 0x3000 .. 0x7FFF and 0xE000 .. 0xEFFF:
   * CPI, SBCI, SUBI, ORI, ANDI and LDI (R16..R31)
   * 
   * Only sets the class, operation and Rd, \a DecodeCombinatorial already extracts the immediate.
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   * @param iclass Instruction Class to set
   * @param op     Alu Operation to set
   */
  static constexpr void DecodeRegImm(uint16_t instr, DecodedInstruction& d,
      InstructionClass iclass, AluOperation op) noexcept {
    SetOP(d, iclass, op);
    d.rd_addr = static_cast<uint8_t>(16U + Slice<7,4>(instr));
  }

  /**
   * @brief Decodes Load/Store instructions
   * 
   * Handles the instruction ranges from 0x8000 .. 0x8FFF and 0xA000 .. 0xAFFF:
   * LD/LDD, ST/STD via Y and Z, with an optional displacement
   * One-word LDS, STS (R16..R31) in 0xA000 .. 0xAFFF, AVRrc only
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeLdSt(uint16_t instr, DecodedInstruction& d) noexcept {
    const uint32_t wide = instr;  // Avoids promotion to signed int when shifting slices

    // Handle things differently if this is a reduced AVR core, as AVRrc has no displacement
    if constexpr (Config.is_avrrc) {
      if (Bit<13>(instr)) {
        const uint b8 = Slice<8, 8>(instr);
        d.iclass = InstructionClass::kLdsSts16;
        d.is_store = Bit<11>(instr);
        d.rd_addr = static_cast<uint8_t>(16U + Slice<7, 4>(instr));
        d.rr_addr = d.rd_addr;
        d.imm8 = static_cast<uint8_t>(((b8 ^ 1U) << 7U) | (b8 << 6U) | (Slice<10, 9>(wide) << 4U) | Slice<3, 0>(wide));
        return;
      }
    }

    const uint displacement = (Slice<13, 13>(wide) << 5U) | (Slice<11, 10>(wide) << 3U) | Slice<2, 0>(wide);
    const bool is_y = Bit<3>(instr);
    // The 3-level stack core (AVR1) only accepts LD Rd, Z
    const bool exists = Config.has_hw_stack ? (displacement == 0U && !is_y)
                                            : (!Config.is_avrrc || displacement == 0U);
    if (exists) {
      d.iclass = InstructionClass::kLdSt;
      d.is_store = Bit<9>(instr);
      d.ptr_sel = is_y ? PtrReg::kY : PtrReg::kZ;
      d.disp_q = static_cast<uint8_t>(displacement);
      d.rr_addr = d.rd_addr;
    }
  }

  /**
   * @brief Decodes the mixed 0x9 opcode group
   * 
   * Handles the instruction ranges from 0x9000 .. 0x9FFF:
   * ADIW, SBIW (R25:R24, X, Y, Z), SBI, CBI, SBIC, SBIS (I/O 0x00..0x1F) and MUL.
   * The rest is passed on to \a DecodeLdStIndirect and \a DecodeUnaryControl.
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeMixedGroup(uint16_t instr, DecodedInstruction& d) noexcept {
    // Decoding the weird mix of various opcodes using bit 11:9
    switch (Slice<11, 9>(instr)) {
      case 0U: [[fallthrough]];
      case 1U: DecodeLdStIndirect(instr, d); break;
      case 2U: DecodeUnaryControl(instr, d); break;
      case 3U: // ADIW, SBIW
        if constexpr (!Config.is_avrrc && !Config.has_hw_stack) {
          SetOP(d, InstructionClass::kAdiwSbiw, Bit<8>(instr) ? AluOperation::kSbiw : AluOperation:: kAdiw);
          d.pair_addr = static_cast<uint8_t>(12U + Slice<5, 4>(instr));
          d.imm8      = static_cast<uint8_t>((uint32_t{Slice<7, 6>(instr)} << 4U) | Slice<3, 0>(instr));
        }
        break;
      case 4U: [[fallthrough]];
      case 5U: // I/O bit access
        d.iclass  = Bit<8>(instr) ? InstructionClass::kSkipIoBit : InstructionClass::kSbiCbi;
        d.io_addr = static_cast<uint8_t>(Slice<7, 3>(instr));
        d.bit_idx = static_cast<uint8_t>(Slice<2, 0>(instr));
        d.bit_val = Bit<9>(instr);
        break;
      default: // 6, 7 - MUL
        if constexpr (Config.has_mul) {
          SetOP(d, InstructionClass::kMul, AluOperation::kMulU);
        }
        break;
    }
  }

  /**
   * @brief Decodes indirect Load/Store, program memory read and stack instructions
   * 
   * Handles the instruction ranges from 0x9000 .. 0x93FF:
   * Two-word LDS, STS, LD/ST via X, Y, Z with post-increment or pre-decrement,
   * LPM, ELPM (Rd forms), XCH, LAS, LAC, LAT, PUSH, POP
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeLdStIndirect(uint16_t instr, DecodedInstruction& d) noexcept {
    d.is_store = Bit<9>(instr);
    d.rr_addr  = d.rd_addr;

    switch (Slice<3, 0>(instr)) {
      case 0x0U:
        if constexpr (!Config.is_avrrc && !Config.has_hw_stack) {
          d.iclass      = InstructionClass::kLdsSts32;
          d.is_two_word = true;
        }
        break;
      case 0x1U: SetLdSt(d, PtrReg::kZ, +1); break;
      case 0x2U: SetLdSt(d, PtrReg::kZ, -1); break;
      case 0x4U: [[fallthrough]];
      case 0x5U: [[fallthrough]];
      case 0x6U: [[fallthrough]];
      case 0x7U:
        if (d.is_store) {
          if constexpr (Config.has_rmw) {
            d.iclass  = InstructionClass::kRmw;
            d.ptr_sel = PtrReg::kZ;
            d.imm8    = static_cast<uint8_t>(Slice<3, 0>(instr));
          }
        } else {
          if constexpr (Config.has_movw_lpmx) {
            const bool is_elpm = Bit<1>(instr);
            if (!is_elpm || Config.has_elpm) {
              d.iclass      = InstructionClass::kLpm;
              d.ptr_sel     = PtrReg::kZ;
              d.is_extended = is_elpm;
              d.ptr_mod     = Bit<0>(instr) ? 1 : 0;
            }
          }
        }
        break;
      case 0x9U: SetLdSt(d, PtrReg::kY, +1); break;
      case 0xAU: SetLdSt(d, PtrReg::kY, -1); break;
      case 0xCU: SetLdSt(d, PtrReg::kX, 0);  break;
      case 0xDU: SetLdSt(d, PtrReg::kX, +1); break;
      case 0xEU: SetLdSt(d, PtrReg::kX, -1); break;
      case 0xFU:
        if constexpr (!Config.has_hw_stack) {
          d.iclass = d.is_store ? InstructionClass::kPush : InstructionClass::kPop;
        }
        break;
      default: break;
    }
  }

  /**
   * @brief Set up an indirect Load/Store
   * 
   * Does nothing on the 3-level stack core (AVR1), which leaves the instruction illegal.
   * 
   * @param d    DecodedInstruction to set
   * @param ptr  Pointer register to use
   * @param mod  Pointer change: 0 = static, +1 = post-increment, -1 = pre-decrement
   */
  static constexpr void SetLdSt(DecodedInstruction& d, PtrReg ptr, int8_t mod) noexcept {
    if constexpr (!Config.has_hw_stack) {
      d.iclass  = InstructionClass::kLdSt;
      d.ptr_sel = ptr;
      d.ptr_mod = mod;
    }
  }

  /**
   * @brief Decodes one-operand ALU and control instructions
   * 
   * Handles the instruction ranges from 0x9400 .. 0x95FF:
   * COM, NEG, SWAP, INC, DEC, ASR, LSR, ROR, BSET, BCLR, RET, RETI, SLEEP, BREAK, WDR,
   * LPM, ELPM (R0 forms), SPM, IJMP, EIJMP, ICALL, EICALL, DES, JMP, CALL
   * 
   * For JMP and CALL, \a imm8 gets bits 21..16 of the target address.
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeUnaryControl(uint16_t instr, DecodedInstruction& d) noexcept {
    switch (Slice<3, 0>(instr)) {
      case 0x0U: SetOP(d, InstructionClass::kAluReg, AluOperation::kCom);  break;
      case 0x1U: SetOP(d, InstructionClass::kAluReg, AluOperation::kNeg);  break;
      case 0x2U: SetOP(d, InstructionClass::kAluReg, AluOperation::kSwap); break;
      case 0x3U: SetOP(d, InstructionClass::kAluReg, AluOperation::kInc);  break;
      case 0x5U: SetOP(d, InstructionClass::kAluReg, AluOperation::kAsr);  break;
      case 0x6U: SetOP(d, InstructionClass::kAluReg, AluOperation::kLsr);  break;
      case 0x7U: SetOP(d, InstructionClass::kAluReg, AluOperation::kRor);  break;
      case 0x8U:
        if (Bit<8>(instr)) {
          // No pretty way of doing this...
          switch (instr) {
            case 0x9508U: d.iclass = InstructionClass::kRet; break;
            case 0x9518U: d.iclass = InstructionClass::kRet; d.bit_val = true; break;
            case 0x9588U: d.iclass = InstructionClass::kSleep; break;
            case 0x9598U:
              if constexpr (Config.has_break) {
                d.iclass = InstructionClass::kBreak;
              }
              break;
            case 0x95A8U: d.iclass = InstructionClass::kWdr; break;
            case 0x95C8U: 
              if constexpr (Config.has_lpm_r0) {
                d.iclass = InstructionClass::kLpm;
                d.rd_addr = 0;
                d.ptr_sel = PtrReg::kZ;
                d.is_extended = false;
              }
              break;
            case 0x95D8U:
              if constexpr (Config.has_elpm) {
                d.iclass = InstructionClass::kLpm;
                d.rd_addr = 0;
                d.ptr_sel = PtrReg::kZ;
                d.is_extended = true;
              }
              break;
            case 0x95E8U:
              if constexpr (Config.has_spm) {
                d.iclass = InstructionClass::kSpm;
                d.ptr_sel = PtrReg::kZ;
                d.ptr_mod = 0;
              }
              break;
            case 0x95F8U:
              if constexpr (Config.has_spm_zp) {
                d.iclass = InstructionClass::kSpm;
                d.ptr_sel = PtrReg::kZ;
                d.ptr_mod = +1;
              }
              break;
            default: break;
          }
        } else {
          d.iclass = InstructionClass::kBsetBclr;
          d.bit_val = !Bit<7>(instr);
          d.bit_idx = static_cast<uint8_t>(Slice<6, 4>(instr));
        }
        break;
      case 0x9U:
        if constexpr (!Config.has_hw_stack) {
          const bool is_ext = Bit<4>(instr);
          if (Slice<7, 5>(instr) == 0U && (!is_ext || Config.has_eind)) {
            d.iclass = Bit<8>(instr) ? InstructionClass::kIcall : InstructionClass::kIjmp;
            d.is_extended = is_ext;
          }
        }
        break;
      case 0xAU: SetOP(d, InstructionClass::kAluReg, AluOperation::kDec); break;
      case 0xBU:
        if constexpr (Config.has_des) {
          if (!Bit<8>(instr)) {
            d.iclass = InstructionClass::kDes;
            d.imm8 = static_cast<uint8_t>(Slice<7, 4>(instr));
          }
        }
        break;
      case 0xCU: [[fallthrough]];
      case 0xDU: [[fallthrough]];
      case 0xEU: [[fallthrough]];
      case 0xFU:
        if constexpr (Config.has_jmp_call) {
          d.iclass = Bit<1>(instr) ? InstructionClass::kCall32 : InstructionClass::kJmp32;
          d.is_two_word = true;
          d.imm8 = static_cast<uint8_t>((Slice<8, 4>(instr) << 1U) | Slice<0, 0>(instr));
        }
        break;
      default: break;
    }
  }

  /**
   * @brief Decodes I/O register access instructions
   * 
   * Handles the instruction ranges from 0xB000 .. 0xBFFF:
   * IN, OUT (R0..R31, I/O 0x00..0x3F)
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeInOut(uint16_t instr, DecodedInstruction& d) noexcept {
    d.iclass  = Bit<11>(instr) ? InstructionClass::kOut : InstructionClass::kIn;
    d.io_addr = static_cast<uint8_t>((uint32_t{Slice<10, 9>(instr)} << 4U) | Slice<3, 0>(instr));
    d.rr_addr = d.rd_addr;
  }

  /**
   * @brief Decodes relative jumps and calls
   * 
   * Handles instructions with a signed 12-bit word offset in bits 11..0: RJMP, RCALL
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   * @param iclass Instruction Class to set
   */
  static constexpr void DecodeRelJump(uint16_t instr, DecodedInstruction& d, 
      InstructionClass iclass) noexcept {
    d.iclass = iclass;
    d.rel_offset = SignExtend<12>(Slice<11, 0>(instr));
  }

  /**
   * @brief Decodes conditional branches and register bit instructions
   * 
   * Handles the instruction ranges from 0xF000 .. 0xFFFF:
   * BRBS, BRBC (signed 7-bit word offset), BLD, BST, SBRC, SBRS (R0..R31)
   * 
   * @param instr  16-bit instruction word
   * @param d      DecodedInstruction to set
   */
  static constexpr void DecodeBitBranch(uint16_t instr, DecodedInstruction& d) noexcept {
    d.bit_idx = static_cast<uint8_t>(Slice<2, 0>(instr));
    switch (Slice<11, 10>(instr)) {
      case 0U: [[fallthrough]];
      case 1U:
        d.iclass     = InstructionClass::kBrxx;
        d.bit_val    = !Bit<10>(instr);
        d.rel_offset = SignExtend<7>(Slice<9, 3>(instr));
        break;
      case 2U:
        if (!Bit<3>(instr)) {  // Bit 3 set is reserved
          SetOP(d, InstructionClass::kBstBld, Bit<9>(instr) ? AluOperation::kBst : AluOperation::kBld);
          d.imm8 = d.bit_idx;
        }
        break;
      default:
        if (!Bit<3>(instr)) {  // Bit 3 set is reserved
          d.iclass  = InstructionClass::kSkipRegBit;
          d.bit_val = Bit<9>(instr);
          d.imm8    = d.bit_idx;
        }
        break;
    }
  }

  /**
   * @brief Set instruction class and Alu Operation
   * 
   * Note: Lets see if this is of any use or redundant..
   * 
   * @param d        DecodedInstruction to set
   * @param iclass   Instruction Class to set
   * @param op       Alu Operation to set
   */
  static constexpr void SetOP(DecodedInstruction& d, InstructionClass iclass, AluOperation op) noexcept {
    d.iclass = iclass;
    d.alu_op = op;
  }

  /**
   * @brief Sign-extend a two's complement value to 16 bits
   * 
   * @tparam Bits  Width of the input value in bits (1..16)
   * @param val    Value to extend, all bits above \a Bits must be zero
   * @return Sign-extended value
   */
  template <unsigned Bits>
  static constexpr int16_t SignExtend(unsigned val) noexcept {
    constexpr int kSign = 1U << (Bits - 1U);
    // NOLINTNEXTLINE(bugprone-signed-bitwise): val and kSign are never negative here
    return static_cast<int16_t>((static_cast<int>(val) ^ kSign) - kSign);
  }
};

}  // namespace avrpp

#endif  // AVR_DECODER_HPP