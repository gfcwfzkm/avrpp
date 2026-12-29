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

class DecodeInstruction {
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
  uint8_t disp_q{0};  // 0..64 for Y+q / Z+q
  bool is_store{false};
  bool is_two_word{false};
  bool is_extended{false};
  bool bit_val{false};
  bool illegal{false};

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
      case InstructionClass::kJmp32:  text = std::format("JMP 0x{:04X}", next_word); break;
      case InstructionClass::kRcall:  text = std::format("RCALL {:+d}", rel_offset); break;
      case InstructionClass::kIcall:  text = is_extended ? "EICALL" : "ICALL"; break;
      case InstructionClass::kCall32: text = std::format("CALL 0x{:04X}", next_word); break;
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
        const char p = (ptr_sel == PtrReg::kX) ? 'X' : (ptr_sel == PtrReg::kY) ? 'Y' : 'Z';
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
                                                            "BRLT", "BRHS", "BRTS", "BRIE"};
        constexpr std::array<std::string_view, 8> kIfClr = {"BRCC", "BRNE", "BRPL", "BRVC",
                                                            "BRGE", "BRHC", "BRTC", "BRID"};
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

  [[nodiscard]] static constexpr bool IsUnary(AluOperation op) noexcept {
    return op == AluOperation::kCom || op == AluOperation::kNeg || op == AluOperation::kInc ||
           op == AluOperation::kDec || op == AluOperation::kLsr || op == AluOperation::kRor ||
           op == AluOperation::kAsr || op == AluOperation::kSwap;
  }
};

}  // namespace avrpp

#endif  // AVR_DECODER_HPP