// Unit tests for the instruction decoder (include/core/avr_decoder.hpp).
//
// Source of truth:
//  * AVR Instruction Set Manual (Microchip DS40002198): the "16-bit Opcode" /
//    "32-bit Opcode" diagrams of section 6 and Appendix A "Device Core Overview"
//    (Table 7-1 and the per-device tables 7-2..7-5).
//  * Device datasheets in datasheets/ (AT90S1200 doc0838, AT90S8515 doc0841,
//    ATmega103 doc0945, ATtiny4/5/9/10 doc8127, ATxmega16D4-128D4 doc8135, ...).
//  * GNU avr-as / avr-objdump (GNU binutils 2.47, shipped with avr-gcc 16.2.0): every golden word below was
//    assembled with avr-as for the matching -mmcu and disassembled back. The
//    encoders in include/utils/avr_asm.hpp (avrpp::as) reproduce exactly those
//    words and carry their own compile-time spot checks.
//
// Decoder quirks asserted below (documented in Disassemble()):
//  * AVRrc LDS/STS address formula (manual 6.71/6.118):
//        ADDR[7:0] = (~INST[8], INST[8], INST[10], INST[9], INST[3], INST[2], INST[1], INST[0])
//    (the negation is easy to lose in PDF text extraction); the address range is
//    0x40..0xBF, registers R16..R31.
//  * JMP/CALL store the 22-bit target as a WORD address (k = byte address >> 1,
//    avr-as rejects odd operands); Disassemble() prints that word address. E.g.
//    avr-as "jmp 0x1234" -> words 0x940C 0x091A, which disassembles as "JMP 0x091A".
//  * RJMP/RCALL/BRxx store the raw signed k field from the opcode diagram (a word
//    offset), not a target address.
//
// Audit findings encoded as test cases (details in the project report):
//  * BREAK on AVRrc is an open question, NOT a proven bug: Appendix A Table 7-1
//    lists BREAK for the AVRrc core, while Table 7-3 lists it as missing on
//    ATtiny10 (and ATtiny4/5/9); the "N/A" clocks in the ATtiny4/5/9/10 datasheet
//    (doc8127, section 20) also appear on chips that DO have BREAK, and avr-as
//    gates BREAK per device (rejects ATmega8/ATmega103/AT90S8515/AT90S1200) yet
//    accepts it for ATtiny10. The test pins the decoder's current behavior.
//  * BUG-2 (fixed): the decoder used to accept register encodings R0..R15 on
//    AVRrc (e.g. add r0,r1 = 0x0C01), although ATtiny10 only has R16..R31 and
//    avr-as rejects every such form; the register file silently aliases
//    R0..R15 onto R16..R31. DecodeCombinatorial now gates those encodings to
//    illegal on AVRrc; the test below verifies all 16 forms.
//  * Open discrepancy (documented, NOT asserted as a bug): DES on ATxmega32D4.
//    Appendix A does not list DES as missing for any AVRxm device, while the
//    ATxmega16D4-128D4 datasheet revision history says "Removed DES instruction".
//    The decoder currently rejects DES on kAVRXMEGA2 (datasheet view); the test
//    below pins that current behavior and cites both sources.
//
// Caveat: avr-as mostly gates instructions by device feature (it rejects break
// for ATmega8/ATmega103/AT90S8515/AT90S1200) but is too permissive in places —
// e.g. it assembles elpm/eijmp for ATxmega32D4 although Appendix A Table 7-5
// lists them as missing there. Assembler acceptance is therefore only used as
// evidence for encodings a core supports, never as sole evidence that an
// instruction exists on a core.
#include <doctest/doctest.h>

#include <array>
#include <cstdint>
#include <format>
#include <string>
#include <string_view>

#include "core/avr_config.hpp"
#include "core/avr_decoder.hpp"
#include "utils/avr_asm.hpp"

namespace {

using avrpp::AluOperation;
using avrpp::CoreConfig;
using avrpp::DecodedInstruction;
using avrpp::Decoder;
using avrpp::InstructionClass;
using avrpp::PtrReg;
using avrpp::SubVariant;
namespace as = avrpp::as;

// The cores under test. kAVR5 (ATmega328P-like) is the "full classic" core and
// the default for encoding tests; the others are used for gating tests.
constexpr CoreConfig kAVR1{SubVariant::kAVR1};
constexpr CoreConfig kAVR2{SubVariant::kAVR2};
constexpr CoreConfig kAVR25{SubVariant::kAVR25};
constexpr CoreConfig kAVR31{SubVariant::kAVR31};
constexpr CoreConfig kAVR4{SubVariant::kAVR4};
constexpr CoreConfig kAVR5{SubVariant::kAVR5};
constexpr CoreConfig kAVR51{SubVariant::kAVR51};
constexpr CoreConfig kAVR6{SubVariant::kAVR6};
constexpr CoreConfig kAVRXMEGA2{SubVariant::kAVRXMEGA2};
constexpr CoreConfig kAVRXMEGA6AU{SubVariant::kAVRXMEGA6AU};
constexpr CoreConfig kAVRXMEGA7{SubVariant::kAVRXMEGA7};
constexpr CoreConfig kAVRXT{SubVariant::kAVRXT};
constexpr CoreConfig kAVRRC{SubVariant::kAVRRC};
constexpr CoreConfig kAVRXT3{SubVariant::kAVRXT3};

template <CoreConfig C>
constexpr DecodedInstruction Dec(uint16_t word) noexcept {
  return Decoder<C>::DecodeCombinatorial(word);
}

// Decode + disassemble in one step. `next` is the second word of two-word
// instructions (JMP, CALL, LDS/STS 32-bit).
template <CoreConfig C>
std::string Dis(uint16_t word, uint16_t next = 0) {
  return Dec<C>(word).Disassemble(word, next);
}

template <CoreConfig C>
void RequireIllegal(uint16_t word) {
  const DecodedInstruction d = Dec<C>(word);
  const std::string msg = std::format("word 0x{:04X}", word);
  INFO(msg);
  CHECK(d.illegal);
  CHECK(d.iclass == InstructionClass::kIllegal);
  CHECK(Dis<C>(word).starts_with("ILLEGAL"));
}

// Encodings missing from avr_asm.hpp. All were read off the manual's opcode
// diagrams (sections 6.66..6.68, 6.114..6.116, 6.53) and cross-checked with
// avr-as (e.g. "st y,r17" -> 0x8318, "ld r16,Y+" -> 0x9109, "elpm" -> 0x95D8).
namespace extra {
// Store Indirect via Y
constexpr as::W st_y(uint8_t r) { return static_cast<as::W>(0x8208U | (uint32_t{r} << 4U)); }
// Store Indirect via Y with Displacement (Y+q)
constexpr as::W std_y(uint8_t r, uint8_t q) { return static_cast<as::W>(0x8208U | as::qbits(q) | (uint32_t{r} << 4U)); }
// Store Indirect via Z with Displacement (Z+q)
constexpr as::W std_z(uint8_t r, uint8_t q) { return static_cast<as::W>(0x8200U | as::qbits(q) | (uint32_t{r} << 4U)); }
// Load Indirect via Y, post-increment (Y+) / pre-decrement (-Y)
constexpr as::W ld_yp(uint8_t d) { return static_cast<as::W>(0x9009U | (uint32_t{d} << 4U)); }
constexpr as::W ld_my(uint8_t d) { return static_cast<as::W>(0x900AU | (uint32_t{d} << 4U)); }
// Store Indirect via Y, post-increment (Y+) / pre-decrement (-Y)
constexpr as::W st_yp(uint8_t r) { return static_cast<as::W>(0x9209U | (uint32_t{r} << 4U)); }
constexpr as::W st_my(uint8_t r) { return static_cast<as::W>(0x920AU | (uint32_t{r} << 4U)); }
// Load Indirect via Z, post-increment (Z+) / pre-decrement (-Z)
constexpr as::W ld_zp(uint8_t d) { return static_cast<as::W>(0x9001U | (uint32_t{d} << 4U)); }
constexpr as::W ld_mz(uint8_t d) { return static_cast<as::W>(0x9002U | (uint32_t{d} << 4U)); }
// Store Indirect via Z, post-increment (Z+) / pre-decrement (-Z)
constexpr as::W st_zp(uint8_t r) { return static_cast<as::W>(0x9201U | (uint32_t{r} << 4U)); }
constexpr as::W st_mz(uint8_t r) { return static_cast<as::W>(0x9202U | (uint32_t{r} << 4U)); }
// Extended Load Program Memory to R0 (manual 6.53: 1001 0101 1101 1000)
constexpr as::W elpm_r0() { return 0x95D8; }
}  // namespace extra

// ---------------------------------------------------------------------------
// Decoding is constexpr — verify a few at compile time as well
// ---------------------------------------------------------------------------
static_assert(Decoder<CoreConfig{SubVariant::kAVR5}>::DecodeCombinatorial(as::nop()).iclass == InstructionClass::kNop);
static_assert(Decoder<CoreConfig{SubVariant::kAVR5}>::DecodeCombinatorial(as::ret()).iclass == InstructionClass::kRet);
static_assert(Decoder<CoreConfig{SubVariant::kAVR1}>::DecodeCombinatorial(as::movw(24, 26)).illegal);
static_assert(Decoder<CoreConfig{SubVariant::kAVR5}>::DecodeCombinatorial(as::movw(24, 26)).illegal == false);
static_assert(Decoder<CoreConfig{SubVariant::kAVR5}>::DecodeCombinatorial(as::adc(25, 26)).alu_op == AluOperation::kAdc);

TEST_CASE("Decoder: compile-time and default-state sanity") {
  // A default-constructed DecodedInstruction is "illegal" and disassembles as such.
  DecodedInstruction d{};
  CHECK(d.iclass == InstructionClass::kIllegal);
  CHECK(d.illegal == false);  // default field; Decode() maintains the invariant below
  CHECK(d.Disassemble(0x1234, 0) == "ILLEGAL (0x1234)");

  // Decode() maintains illegal == (iclass == kIllegal) for every word.
  for (uint32_t w = 0; w <= 0xFFFF; ++w) {
    const DecodedInstruction r = Dec<kAVR5>(static_cast<uint16_t>(w));
    REQUIRE(r.illegal == (r.iclass == InstructionClass::kIllegal));
  }
}

// ---------------------------------------------------------------------------
// NOP and the unassigned 0x00xx words
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: NOP") {
  SUBCASE("0x0000 is NOP") {
    const auto d = Dec<kAVR5>(as::nop());
    CHECK(d.iclass == InstructionClass::kNop);
    CHECK(d.illegal == false);
    CHECK(Dis<kAVR5>(as::nop()) == "NOP");
  }
  SUBCASE("Other 0x00xx words are illegal") {
    // 0x0001..0x00FF have bits 9:8 = 00 but are not NOP: unassigned
    RequireIllegal<kAVR5>(0x0001);
    RequireIllegal<kAVR5>(0x0002);
    RequireIllegal<kAVR5>(0x0003);
    RequireIllegal<kAVR5>(0x0004);
    RequireIllegal<kAVR5>(0x0008);
    RequireIllegal<kAVR5>(0x00FF);
  }
  SUBCASE("NOP exists on every core") {
    CHECK(Dec<kAVR1>(as::nop()).iclass == InstructionClass::kNop);
    CHECK(Dec<kAVRRC>(as::nop()).iclass == InstructionClass::kNop);
  }
}

// ---------------------------------------------------------------------------
// Two-register ALU and register transfers, 0x0000..0x2FFF
// (manual 6.1 ADC ... 6.85 MOV; rd = bits 8:4, rr = bit 9 + bits 3:0, 0<=d,r<=31)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: ALU register-to-register and register transfers") {
  struct Ref {
    uint16_t word;
    AluOperation op;
    uint8_t rd;
    uint8_t rr;
    std::string_view dis;
  };
  // Golden words assembled with avr-as -mmcu=atmega328p (all verified OK).
  static constexpr Ref kRefs[] = {
      {as::adc(25, 26), AluOperation::kAdc, 25, 26, "ADC R25, R26"},   // adc r25,r26 -> 0x1F9A
      {as::add(16, 17), AluOperation::kAdd, 16, 17, "ADD R16, R17"},   // add r16,r17 -> 0x0F01
      {as::sub(20, 21), AluOperation::kSub, 20, 21, "SUB R20, R21"},   // sub r20,r21 -> 0x1B45
      {as::sbc(27, 28), AluOperation::kSbc, 27, 28, "SBC R27, R28"},   // sbc r27,r28 -> 0x0BBC
      {as::and_(16, 17), AluOperation::kAnd, 16, 17, "AND R16, R17"},  // and r16,r17 -> 0x2301
      {as::or_(18, 19), AluOperation::kOr, 18, 19, "OR R18, R19"},     // or r18,r19  -> 0x2B23
      {as::eor(30, 31), AluOperation::kEor, 30, 31, "EOR R30, R31"},   // eor r30,r31 -> 0x27EF
      {as::cp(20, 21), AluOperation::kCp, 20, 21, "CP R20, R21"},      // cp r20,r21  -> 0x1745
      {as::cpc(29, 30), AluOperation::kCpc, 29, 30, "CPC R29, R30"},   // cpc r29,r30 -> 0x07DE
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.word);
    const auto d = Dec<kAVR5>(r.word);
    CHECK(d.iclass == InstructionClass::kAluReg);
    CHECK(d.alu_op == r.op);
    CHECK(d.rd_addr == r.rd);
    CHECK(d.rr_addr == r.rr);
    CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
  }

  SUBCASE("R0..R15 are valid register operands on classic cores (0<=d,r<=31)") {
    // avr-as verified: add r0,r1 -> 0x0C01, mov r0,r1 -> 0x2C01, cpse r0,r1 -> 0x1001
    const auto a = Dec<kAVR5>(as::add(0, 1));
    CHECK(a.iclass == InstructionClass::kAluReg);
    CHECK(a.alu_op == AluOperation::kAdd);
    CHECK(a.rd_addr == 0);
    CHECK(a.rr_addr == 1);
    CHECK(Dis<kAVR5>(as::add(0, 1)) == "ADD R0, R1");
    CHECK(Dec<kAVR5>(as::mov(0, 1)).rd_addr == 0);
    CHECK(Dec<kAVR5>(as::mov(0, 1)).rr_addr == 1);
    const auto c = Dec<kAVR5>(as::cpse(0, 1));
    CHECK(c.iclass == InstructionClass::kCpse);
    CHECK(c.rd_addr == 0);
    CHECK(c.rr_addr == 1);
    CHECK(Dis<kAVR5>(as::cpse(0, 1)) == "CPSE R0, R1");
  }

  SUBCASE("MOV (0x2000 group) keeps kPassRr") {
    const auto d = Dec<kAVR5>(as::mov(16, 17));  // mov r16,r17 -> 0x2F01
    CHECK(d.iclass == InstructionClass::kMov);
    CHECK(d.alu_op == AluOperation::kPassRr);
    CHECK(d.rd_addr == 16);
    CHECK(d.rr_addr == 17);
    CHECK(Dis<kAVR5>(as::mov(16, 17)) == "MOV R16, R17");
  }

  SUBCASE("Assembler aliases decode to their base instruction") {
    // clr r1 == eor r1,r1 -> 0x2411 (avr-as assembles "clr r1" to 0x2411)
    CHECK(Dec<kAVR5>(as::eor(1, 1)).iclass == InstructionClass::kAluReg);
    CHECK(Dec<kAVR5>(as::eor(1, 1)).alu_op == AluOperation::kEor);
    CHECK(Dis<kAVR5>(as::eor(1, 1)) == "EOR R1, R1");
    // ser r31 == ldi r31,0xFF -> 0xEFFF (tested in the LDI case)
  }

  SUBCASE("MOVW (0x01xx, register pairs)") {
    // movw r24,r26 -> 0x01CD: pair R25:R24 from R27:R26
    const auto d = Dec<kAVR5>(as::movw(24, 26));
    CHECK(d.iclass == InstructionClass::kMovw);
    CHECK(d.pair_addr == 12);  // 12*2 = 24
    CHECK(d.rr_addr == 13);    // 13*2 = 26
    CHECK(Dis<kAVR5>(as::movw(24, 26)) == "MOVW R25:R24, R27:R26");
    // movw r30,r16 -> 0x01F8
    const auto e = Dec<kAVR5>(as::movw(30, 16));
    CHECK(e.pair_addr == 15);
    CHECK(e.rr_addr == 8);
    CHECK(Dis<kAVR5>(as::movw(30, 16)) == "MOVW R31:R30, R17:R16");
  }

  SUBCASE("CPSE (0x04xx)") {
    const auto d = Dec<kAVR5>(as::cpse(2, 3));  // cpse r2,r3 -> 0x1023
    CHECK(d.iclass == InstructionClass::kCpse);
    CHECK(d.rd_addr == 2);
    CHECK(d.rr_addr == 3);
    CHECK(Dis<kAVR5>(as::cpse(2, 3)) == "CPSE R2, R3");
    const auto e = Dec<kAVR5>(as::cpse(31, 30));  // cpse r31,r30 -> 0x13FE
    CHECK(e.rd_addr == 31);
    CHECK(e.rr_addr == 30);
  }

  SUBCASE("MULS / MUL / MULSU / FMUL* (0x02xx, 0x03xx, 0x9Fxx)") {
    // muls r21,r20 -> 0x0254: "0000 0010 dddd rrrr", registers are R16+nibble
    const auto a = Dec<kAVR5>(as::muls(21, 20));
    CHECK(a.iclass == InstructionClass::kMul);
    CHECK(a.alu_op == AluOperation::kMulS);
    CHECK(a.rd_addr == 21);
    CHECK(a.rr_addr == 20);
    // All MUL variants disassemble as "MUL*" (the ALU op selects the variant)
    CHECK(Dis<kAVR5>(as::muls(21, 20)) == "MUL* R21, R20");

    // mul r21,r20 -> 0x9F54 ("1001 11rd dddd rrrr") -> unsigned, R0..R31 allowed
    const auto b = Dec<kAVR5>(as::mul(21, 20));
    CHECK(b.iclass == InstructionClass::kMul);
    CHECK(b.alu_op == AluOperation::kMulU);
    CHECK(b.rd_addr == 21);
    CHECK(b.rr_addr == 20);
    // mul r0,r1 -> 0x9C01 (manual 6.77: 0<=d,r<=31; avr-as verified)
    const auto u = Dec<kAVR5>(as::mul(0, 1));
    CHECK(u.iclass == InstructionClass::kMul);
    CHECK(u.alu_op == AluOperation::kMulU);
    CHECK(u.rd_addr == 0);
    CHECK(u.rr_addr == 1);
    CHECK(Dis<kAVR5>(as::mul(0, 1)) == "MUL* R0, R1");

    // Fractional multiplies + MULSU: 0x03xx, variant selected by bits 7 and 3
    // (manual 6.55..6.57, 6.79: "0000 0011 b RRR b RRR", 16<=d,r<=23)
    struct FRef { uint16_t word; AluOperation op; std::string_view dis; };
    static constexpr FRef kF[] = {
        {as::fmul(20, 21), AluOperation::kFMulU, "MUL* R20, R21"},     // fmul r20,r21   -> 0x034D (bit7=0, bit3=1)
        {as::fmuls(20, 21), AluOperation::kFMulS, "MUL* R20, R21"},    // fmuls r20,r21  -> 0x03C5 (bit7=1, bit3=0)
        {as::fmulsu(20, 21), AluOperation::kFMulSu, "MUL* R20, R21"},  // fmulsu r20,r21 -> 0x03CD (bit7=1, bit3=1)
        {as::mulsu(20, 21), AluOperation::kMulSu, "MUL* R20, R21"},    // mulsu r20,r21  -> 0x0345 (bit7=0, bit3=0) — was untested before
    };
    for (const FRef& f : kF) {
      CAPTURE(f.word);
      const auto d = Dec<kAVR5>(f.word);
      CHECK(d.iclass == InstructionClass::kMul);
      CHECK(d.alu_op == f.op);
      CHECK(d.rd_addr == 20);  // 16 + bits 6:4
      CHECK(d.rr_addr == 21);  // 16 + bits 2:0
      CHECK(Dis<kAVR5>(f.word) == std::string(f.dis));
    }
  }

  SUBCASE("MUL is absent on cores without a multiplier") {
    // avr-as verified: muls/mul rejected on AVR1/AVR2/AVR25/AVR31/AVRrc
    RequireIllegal<kAVR1>(as::muls(21, 20));
    RequireIllegal<kAVR2>(as::mul(21, 20));
    RequireIllegal<kAVR25>(as::mul(21, 20));
    RequireIllegal<kAVR31>(as::muls(21, 20));
    RequireIllegal<kAVRRC>(as::mul(21, 20));
    // AVRe+ has it: ATmega88 (AVR4) and ATmega328P (AVR5)
    CHECK(Dec<kAVR4>(as::mul(21, 20)).iclass == InstructionClass::kMul);
    CHECK(Dec<kAVR5>(as::mul(21, 20)).iclass == InstructionClass::kMul);
  }

  SUBCASE("MOVW is absent on AVR1/AVR2/AVR31/AVRrc") {
    // avr-as verified: movw rejected on all of them, accepted on ATtiny85 (AVRe)
    RequireIllegal<kAVR1>(as::movw(24, 26));
    RequireIllegal<kAVR2>(as::movw(24, 26));
    RequireIllegal<kAVR31>(as::movw(24, 26));
    RequireIllegal<kAVRRC>(as::movw(24, 26));
    CHECK(Dec<kAVR25>(as::movw(24, 26)).iclass == InstructionClass::kMovw);  // ATtiny85
  }
}

// ---------------------------------------------------------------------------
// Register-immediate ALU and LDI, 0x3000..0x7FFF and 0xE000..0xEFFF
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: register-immediate ALU (CPI/SBCI/SUBI/ORI/ANDI)") {
  struct Ref { uint16_t word; AluOperation op; uint8_t rd; uint8_t imm; std::string_view dis; };
  // avr-as verified (atmega328p)
  static constexpr Ref kRefs[] = {
      {as::cpi(20, 0x05), AluOperation::kCp, 20, 0x05, "CPI R20, 0x05"},      // cpi r20,5    -> 0x3045
      {as::sbci(24, 0x02), AluOperation::kSbc, 24, 0x02, "SBCI R24, 0x02"},   // sbci r24,2   -> 0x4082
      {as::subi(23, 0x01), AluOperation::kSub, 23, 0x01, "SUBI R23, 0x01"},   // subi r23,1   -> 0x5071
      {as::ori(22, 0x0F), AluOperation::kOr, 22, 0x0F, "ORI R22, 0x0F"},      // ori r22,0x0f -> 0x606F
      {as::andi(21, 0x30), AluOperation::kAnd, 21, 0x30, "ANDI R21, 0x30"},   // andi r21,0x30 -> 0x7350
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.word);
    const auto d = Dec<kAVR5>(r.word);
    CHECK(d.iclass == InstructionClass::kAluImm);
    CHECK(d.alu_op == r.op);
    CHECK(d.rd_addr == r.rd);  // R16..R31 only: 16 + bits 7:4
    CHECK(d.imm8 == r.imm);    // bits 11:8 + bits 3:0
    CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
  }
  SUBCASE("immediate spans the full 8 bits and registers R16..R31") {
    const auto d = Dec<kAVR5>(as::andi(31, 0xFF));  // andi r31,0xFF -> 0x7FFF
    CHECK(d.rd_addr == 31);
    CHECK(d.imm8 == 0xFF);
    CHECK(Dis<kAVR5>(as::andi(31, 0xFF)) == "ANDI R31, 0xFF");
    // low edge: ldi r16,0x00 -> 0xE000 (avr-as verified)
    CHECK(Dec<kAVR5>(as::ldi(16, 0x00)).imm8 == 0x00);
  }
}

TEST_CASE("Decoder: LDI (0xE000 group)") {
  SUBCASE("ldi r16,0x40 -> 0xE400") {
    const auto d = Dec<kAVR5>(as::ldi(16, 0x40));
    CHECK(d.iclass == InstructionClass::kLdi);
    CHECK(d.alu_op == AluOperation::kPassImm);
    CHECK(d.rd_addr == 16);
    CHECK(d.imm8 == 0x40);
    CHECK(Dis<kAVR5>(as::ldi(16, 0x40)) == "LDI R16, 0x40");
  }
  SUBCASE("ldi r31,0xFF (SER alias) and ldi r17,0xAB") {
    CHECK(Dis<kAVR5>(as::ldi(31, 0xFF)) == "LDI R31, 0xFF");  // ser r31 -> 0xEFFF
    CHECK(Dec<kAVR5>(as::ldi(31, 0xFF)).rd_addr == 31);
    const auto d = Dec<kAVR5>(as::ldi(17, 0xAB));  // ldi r17,0xAB -> 0xEA1B
    CHECK(d.rd_addr == 17);
    CHECK(d.imm8 == 0xAB);
    CHECK(Dis<kAVR5>(as::ldi(17, 0xAB)) == "LDI R17, 0xAB");
  }
  SUBCASE("LDI exists on every core (R16..R31 on AVRrc too)") {
    CHECK(Dec<kAVR1>(as::ldi(16, 0x40)).iclass == InstructionClass::kLdi);
    // avr-as: attiny10 accepts ldi r16,0x40 -> 0xE400
    CHECK(Dec<kAVRRC>(as::ldi(16, 0x40)).iclass == InstructionClass::kLdi);
    CHECK(Dec<kAVRRC>(as::ldi(16, 0x40)).rd_addr == 16);
  }
}

// ---------------------------------------------------------------------------
// LD/ST direct via Y and Z with displacement, 0x8000..0x8FFF / 0xA000..0xAFFF
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: LD/ST direct via Y and Z with displacement") {
  SUBCASE("LD/ST Rr, Y and LD/ST Rr, Z (no displacement)") {
    struct Ref { uint16_t word; PtrReg ptr; bool store; uint8_t reg; std::string_view dis; };
    static constexpr Ref kRefs[] = {
        {as::ld_y(16), PtrReg::kY, false, 16, "LD R16, Y"},      // ld r16,Y  -> 0x8108
        {extra::st_y(17), PtrReg::kY, true, 17, "ST Y, R17"},    // st Y,r17  -> 0x8318
        {as::ld_z(16), PtrReg::kZ, false, 16, "LD R16, Z"},      // ld r16,Z  -> 0x8100
        {as::st_z(17), PtrReg::kZ, true, 17, "ST Z, R17"},       // st Z,r17  -> 0x8310
    };
    for (const Ref& r : kRefs) {
      CAPTURE(r.word);
      const auto d = Dec<kAVR5>(r.word);
      CHECK(d.iclass == InstructionClass::kLdSt);
      CHECK(d.ptr_sel == r.ptr);
      CHECK(d.ptr_mod == 0);
      CHECK(d.disp_q == 0);
      CHECK(d.is_store == r.store);
      CHECK(d.rd_addr == r.reg);
      CHECK(d.rr_addr == r.reg);  // stores use the same field
      CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
    }
  }
  SUBCASE("LDD/STD with q = 0..63") {
    // ldd r16,Y+3 -> 0x810B, std Y+3,r17 -> 0x831B, ldd r16,Z+3 -> 0x8103, std Z+3,r17 -> 0x8313
    const auto a = Dec<kAVR5>(as::ldd_y(16, 3));
    CHECK(a.iclass == InstructionClass::kLdSt);
    CHECK(a.ptr_sel == PtrReg::kY);
    CHECK(a.is_store == false);
    CHECK(a.disp_q == 3);
    CHECK(a.rd_addr == 16);
    CHECK(Dis<kAVR5>(as::ldd_y(16, 3)) == "LDD R16, Y+3");

    const auto b = Dec<kAVR5>(extra::std_y(17, 3));
    CHECK(b.is_store == true);
    CHECK(b.disp_q == 3);
    CHECK(b.rr_addr == 17);
    CHECK(Dis<kAVR5>(extra::std_y(17, 3)) == "STD Y+3, R17");

    CHECK(Dis<kAVR5>(as::ldd_z(16, 3)) == "LDD R16, Z+3");
    CHECK(Dec<kAVR5>(as::ldd_z(16, 3)).ptr_sel == PtrReg::kZ);
    CHECK(Dis<kAVR5>(extra::std_z(17, 3)) == "STD Z+3, R17");

    // Maximum displacement: q = 63. "10q0 qq0d dddd 1qqq" (Y) / "...0qqq" (Z)
    // ldd r16,Y+63 -> 0xAD0F, ldd r16,Z+63 -> 0xAD07 (both avr-as verified)
    CHECK(Dis<kAVR5>(as::ldd_y(16, 63)) == "LDD R16, Y+63");
    CHECK(Dec<kAVR5>(as::ldd_y(16, 63)).disp_q == 63);
    CHECK(Dec<kAVR5>(as::ldd_y(16, 63)).ptr_sel == PtrReg::kY);
    CHECK(Dis<kAVR5>(as::ldd_z(16, 63)) == "LDD R16, Z+63");
    CHECK(Dec<kAVR5>(as::ldd_z(16, 63)).ptr_sel == PtrReg::kZ);
    CHECK(Dec<kAVR5>(as::ldd_z(16, 63)).disp_q == 63);
  }
  SUBCASE("AVR1 (3-level HW stack) only knows LD Rd,Z / ST Z,Rr") {
    // AT90S1200 datasheet (doc0838) instruction set summary lists exactly LD Rd,Z and
    // ST Z,Rr; avr-as verified: ld r16,z / st z,r17 accepted; ld r16,z+, ld r16,-z,
    // st z+,r17, st -z,r17, ld r16,y, st y,r17, ldd rejected.
    CHECK(Dec<kAVR1>(as::ld_z(16)).iclass == InstructionClass::kLdSt);       // ld r16,Z -> 0x8100
    CHECK(Dec<kAVR1>(extra::st_y(17)).iclass == InstructionClass::kIllegal);  // st Y,r17 illegal
    RequireIllegal<kAVR1>(as::ld_y(16));        // ld r16,Y   -> 0x8108
    RequireIllegal<kAVR1>(extra::st_y(17));     // st Y,r17   -> 0x8318
    RequireIllegal<kAVR1>(extra::ld_zp(16));    // ld r16,Z+  -> 0x9101
    RequireIllegal<kAVR1>(extra::ld_mz(16));    // ld r16,-Z  -> 0x9102
    RequireIllegal<kAVR1>(extra::st_zp(17));    // st Z+,r17  -> 0x9311
    RequireIllegal<kAVR1>(extra::st_mz(17));    // st -Z,r17  -> 0x9312
    RequireIllegal<kAVR1>(as::ldd_y(16, 3));    // ldd r16,Y+3 -> 0x810B
    RequireIllegal<kAVR1>(as::ldd_z(16, 3));    // ldd r16,Z+3 -> 0x8103
  }
  SUBCASE("AVRrc has no displacement forms (no LDD/STD)") {
    // ATtiny10 datasheet (doc8127) instruction set summary has no LDD/STD; avr-as verified.
    CHECK(Dec<kAVRRC>(as::ld_y(16)).iclass == InstructionClass::kLdSt);      // ld r16,Y -> 0x8108
    CHECK(Dec<kAVRRC>(extra::st_y(17)).iclass == InstructionClass::kLdSt);   // st Y,r17 -> 0x8318
    RequireIllegal<kAVRRC>(as::ldd_y(16, 3));        // ldd r16,Y+3 -> 0x810B
    RequireIllegal<kAVRRC>(extra::std_y(17, 3));     // std Y+3,r17 -> 0x831B
    // 0xAD0F has bit 13 set, so on AVRrc it is the one-word STS16 form, not LDD:
    // sts 0x6F,r16 -> 0xAD0F (avr-as verified); ADDR = (~I8,I8,I10,I9,I3..0) = 0x6F.
    const auto s = Dec<kAVRRC>(as::sts16(16, 0x6F));
    CHECK(s.iclass == InstructionClass::kLdsSts16);
    CHECK(s.is_store);
    CHECK(s.rd_addr == 16);
    CHECK(s.imm8 == 0x6F);
    CHECK(Dis<kAVRRC>(as::sts16(16, 0x6F)) == "STS16 R16, 0x6F");
  }
}

// ---------------------------------------------------------------------------
// Indirect LD/ST via X/Y/Z with post-increment / pre-decrement, 0x9000..0x93FF
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: indirect LD/ST via X, Y, Z") {
  struct Ref { uint16_t word; PtrReg ptr; int8_t mod; bool store; uint8_t reg; std::string_view dis; };
  // All avr-as verified (atmega328p)
  static constexpr Ref kRefs[] = {
      {as::ld_x(16), PtrReg::kX, 0, false, 16, "LD R16, X"},       // ld r16,X  -> 0x910C
      {as::st_x(17), PtrReg::kX, 0, true, 17, "ST X, R17"},        // st X,r17  -> 0x931C
      {as::ld_xp(16), PtrReg::kX, +1, false, 16, "LD R16, X+"},    // ld r16,X+ -> 0x910D
      {as::st_xp(17), PtrReg::kX, +1, true, 17, "ST X+, R17"},     // st X+,r17 -> 0x931D
      {as::ld_mx(16), PtrReg::kX, -1, false, 16, "LD R16, -X"},    // ld r16,-X -> 0x910E
      {as::st_mx(17), PtrReg::kX, -1, true, 17, "ST -X, R17"},     // st -X,r17 -> 0x931E
      {extra::ld_yp(16), PtrReg::kY, +1, false, 16, "LD R16, Y+"},    // ld r16,Y+ -> 0x9109
      {extra::st_yp(17), PtrReg::kY, +1, true, 17, "ST Y+, R17"},    // st Y+,r17 -> 0x9319
      {extra::ld_my(16), PtrReg::kY, -1, false, 16, "LD R16, -Y"},    // ld r16,-Y -> 0x910A
      {extra::st_my(17), PtrReg::kY, -1, true, 17, "ST -Y, R17"},    // st -Y,r17 -> 0x931A
      {extra::ld_zp(16), PtrReg::kZ, +1, false, 16, "LD R16, Z+"},    // ld r16,Z+ -> 0x9101
      {extra::st_zp(17), PtrReg::kZ, +1, true, 17, "ST Z+, R17"},    // st Z+,r17 -> 0x9311
      {extra::ld_mz(16), PtrReg::kZ, -1, false, 16, "LD R16, -Z"},    // ld r16,-Z -> 0x9102
      {extra::st_mz(17), PtrReg::kZ, -1, true, 17, "ST -Z, R17"},    // st -Z,r17 -> 0x9312
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.word);
    const auto d = Dec<kAVR5>(r.word);
    CHECK(d.iclass == InstructionClass::kLdSt);
    CHECK(d.ptr_sel == r.ptr);
    CHECK(d.ptr_mod == r.mod);
    CHECK(d.is_store == r.store);
    CHECK(d.rd_addr == r.reg);
    CHECK(d.rr_addr == r.reg);
    CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
  }
  SUBCASE("R0..R31 are valid operands on classic cores (0<=d,r<=31)") {
    // avr-as verified: ld r0,y -> 0x8008, ld r0,x -> 0x900C, st x,r0 -> 0x920C
    CHECK(Dis<kAVR5>(as::ld_y(0)) == "LD R0, Y");
    CHECK(Dec<kAVR5>(as::ld_x(0)).rd_addr == 0);
    CHECK(Dis<kAVR5>(as::ld_x(0)) == "LD R0, X");
    CHECK(Dis<kAVR5>(as::st_x(0)) == "ST X, R0");
  }
  SUBCASE("AVR1 has no indirect LD/ST at all") {
    RequireIllegal<kAVR1>(as::ld_x(16));         // ld r16,X  -> 0x910C
    RequireIllegal<kAVR1>(extra::ld_zp(16));     // ld r16,Z+ -> 0x9101
    RequireIllegal<kAVR1>(extra::st_mz(17));     // st -Z,r17 -> 0x9312
    RequireIllegal<kAVR1>(extra::ld_yp(16));     // ld r16,Y+ -> 0x9109
  }
  SUBCASE("AVRrc knows all indirect forms (ATtiny10 has X, Y, Z)") {
    // avr-as verified on attiny10: ld r16,x / ld r16,-x / ld r16,Y+ / st -Z,r17 accepted
    CHECK(Dec<kAVRRC>(as::ld_x(16)).iclass == InstructionClass::kLdSt);       // 0x910C
    CHECK(Dec<kAVRRC>(as::ld_mx(16)).iclass == InstructionClass::kLdSt);      // 0x910E
    CHECK(Dec<kAVRRC>(extra::ld_yp(16)).iclass == InstructionClass::kLdSt);   // 0x9109
    CHECK(Dec<kAVRRC>(extra::st_mz(17)).iclass == InstructionClass::kLdSt);   // 0x9312
  }
}

// ---------------------------------------------------------------------------
// LDS / STS — two-word form (0x9000/0x9200) and one-word form (AVRrc only)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: LDS/STS two-word form") {
  // Manual 6.70/6.117: "1001 000d dddd 0000" / "1001 001d dddd 0000" + address
  // word, 0<=d,r<=31 (avr-as verified: lds r0,0x40 -> 0x9000 0x0040,
  // sts 0x40,r0 -> 0x9200 0x0040)
  SUBCASE("lds r16,0x40 = 0x9100 0x0040") {
    const auto d = Dec<kAVR5>(as::lds(16));
    CHECK(d.iclass == InstructionClass::kLdsSts32);
    CHECK(d.is_two_word);
    CHECK(d.is_store == false);
    CHECK(d.rd_addr == 16);
    CHECK(d.Disassemble(as::lds(16), 0x0040) == "LDS R16, 0x0040");
  }
  SUBCASE("lds r17,0xABCD = 0x9110 0xABCD") {
    const auto d = Dec<kAVR5>(as::lds(17));
    CHECK(d.rd_addr == 17);
    CHECK(d.Disassemble(as::lds(17), 0xABCD) == "LDS R17, 0xABCD");
  }
  SUBCASE("sts 0x40,r16 = 0x9300 0x0040") {
    const auto d = Dec<kAVR5>(as::sts(16));
    CHECK(d.iclass == InstructionClass::kLdsSts32);
    CHECK(d.is_two_word);
    CHECK(d.is_store == true);
    CHECK(d.rr_addr == 16);
    CHECK(d.Disassemble(as::sts(16), 0x0040) == "STS 0x0040, R16");
  }
  SUBCASE("sts 0xABCD,r17 = 0x9310 0xABCD") {
    const auto d = Dec<kAVR5>(as::sts(17));
    CHECK(d.is_store == true);
    CHECK(d.rr_addr == 17);
    CHECK(d.Disassemble(as::sts(17), 0xABCD) == "STS 0xABCD, R17");
  }
  SUBCASE("R0..R15 are valid LDS/STS registers on classic cores") {
    const auto l = Dec<kAVR5>(as::lds(0));
    CHECK(l.iclass == InstructionClass::kLdsSts32);
    CHECK(l.rd_addr == 0);
    CHECK(l.Disassemble(as::lds(0), 0x0040) == "LDS R0, 0x0040");
    const auto s = Dec<kAVR5>(as::sts(0));
    CHECK(s.iclass == InstructionClass::kLdsSts32);
    CHECK(s.is_store);
    CHECK(s.rr_addr == 0);
    CHECK(s.Disassemble(as::sts(0), 0x0040) == "STS 0x0040, R0");
  }
  SUBCASE("two-word LDS/STS does not exist on AVRrc or AVR1") {
    // avr-as verified: rejected on attiny10 and at90s1200
    RequireIllegal<kAVRRC>(as::lds(16));
    RequireIllegal<kAVR1>(as::lds(16));
    RequireIllegal<kAVR1>(as::sts(16));
  }
}

TEST_CASE("Decoder: LDS/STS one-word form (AVRrc only)") {
  // Manual 6.71/6.118: "1010 0kkk dddd kkkk" (LDS) / "1010 1kkk dddd kkkk" (STS),
  // 16<=d,r<=31, address 0x40..0xBF via ADDR[7:0] = (~I8, I8, I10, I9, I3..0).
  SUBCASE("lds r16,0x40 = 0xA100 on AVRrc") {
    const auto d = Dec<kAVRRC>(as::lds16(16, 0x40));
    CHECK(d.iclass == InstructionClass::kLdsSts16);
    CHECK(d.is_two_word == false);
    CHECK(d.is_store == false);
    CHECK(d.rd_addr == 16);
    CHECK(d.imm8 == 0x40);
    CHECK(Dis<kAVRRC>(as::lds16(16, 0x40)) == "LDS16 R16, 0x40");
  }
  SUBCASE("sts 0x40,r16 = 0xA900 on AVRrc") {
    const auto d = Dec<kAVRRC>(as::sts16(16, 0x40));
    CHECK(d.iclass == InstructionClass::kLdsSts16);
    CHECK(d.is_store == true);
    CHECK(d.rd_addr == 16);
    CHECK(d.rr_addr == 16);
    CHECK(d.imm8 == 0x40);
    CHECK(Dis<kAVRRC>(as::sts16(16, 0x40)) == "STS16 R16, 0x40");
  }
  SUBCASE("avr-as-verified address formula words") {
    // lds r31,0x41 -> 0xA1F1; lds r16,0xBF -> 0xA60F; sts 0x6F,r16 -> 0xAD0F
    const auto a = Dec<kAVRRC>(as::lds16(31, 0x41));
    CHECK(a.rd_addr == 31);
    CHECK(a.imm8 == 0x41);
    CHECK(Dec<kAVRRC>(as::lds16(16, 0xBF)).imm8 == 0xBF);
    CHECK(Dec<kAVRRC>(as::sts16(16, 0x6F)).imm8 == 0x6F);
    // Every decoded address lies inside the documented 0x40..0xBF window
    for (uint32_t w = 0xA000; w <= 0xAFFF; ++w) {
      const uint8_t a = Dec<kAVRRC>(static_cast<uint16_t>(w)).imm8;
      CHECK(a >= 0x40);
      CHECK(a <= 0xBF);
    }
  }
  SUBCASE("the same word means something else on cores without AVRrc") {
    // 0xA100 is LDD r16,Z+32 on a classic core, not LDS16
    const auto d = Dec<kAVR5>(as::ldd_z(16, 32));
    CHECK(d.iclass == InstructionClass::kLdSt);
    CHECK(d.disp_q == 32);
    CHECK(d.ptr_sel == PtrReg::kZ);
    CHECK(Dis<kAVR5>(as::ldd_z(16, 32)) == "LDD R16, Z+32");
  }
}

// ---------------------------------------------------------------------------
// ADIW / SBIW (0x96xx / 0x97xx) — "1001 011[K] KKdd KKKK", pairs R24/26/28/30
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: ADIW / SBIW") {
  SUBCASE("adiw r24,16 = 0x9640") {
    const auto d = Dec<kAVR5>(as::adiw(24, 16));
    CHECK(d.iclass == InstructionClass::kAdiwSbiw);
    CHECK(d.alu_op == AluOperation::kAdiw);
    CHECK(d.pair_addr == 12);  // R25:R24
    CHECK(d.imm8 == 16);
    CHECK(Dis<kAVR5>(as::adiw(24, 16)) == "ADIW R25:R24, 16");
  }
  SUBCASE("adiw r30,1 = 0x9631") {
    // dd = bits 5:4 = 11 -> R30 (pair 15)
    const auto d = Dec<kAVR5>(as::adiw(30, 1));
    CHECK(d.pair_addr == 15);  // R31:R30
    CHECK(Dis<kAVR5>(as::adiw(30, 1)) == "ADIW R31:R30, 1");
  }
  SUBCASE("sbiw r26,3 = 0x9713 and sbiw r28,63 = 0x97EF") {
    const auto a = Dec<kAVR5>(as::sbiw(26, 3));
    CHECK(a.alu_op == AluOperation::kSbiw);
    CHECK(a.pair_addr == 13);
    CHECK(a.imm8 == 3);
    CHECK(Dis<kAVR5>(as::sbiw(26, 3)) == "SBIW R27:R26, 3");
    const auto b = Dec<kAVR5>(as::sbiw(28, 63));
    CHECK(b.pair_addr == 14);  // R29:R28
    CHECK(b.imm8 == 63);
    CHECK(Dis<kAVR5>(as::sbiw(28, 63)) == "SBIW R29:R28, 63");
  }
  SUBCASE("all four register pairs and the full K range") {
    // avr-as verified: adiw r24,63 -> 0x96CF, adiw r30,63 -> 0x96FF, adiw r28,0 -> 0x9620
    CHECK(Dis<kAVR5>(as::adiw(24, 63)) == "ADIW R25:R24, 63");
    CHECK(Dec<kAVR5>(as::adiw(24, 63)).pair_addr == 12);
    CHECK(Dec<kAVR5>(as::adiw(24, 63)).imm8 == 63);
    CHECK(Dis<kAVR5>(as::adiw(30, 63)) == "ADIW R31:R30, 63");
    CHECK(Dec<kAVR5>(as::adiw(30, 63)).pair_addr == 15);
    CHECK(Dec<kAVR5>(as::adiw(30, 63)).imm8 == 63);
    // K = 0 low edge, pair R29:R28
    CHECK(Dis<kAVR5>(as::adiw(28, 0)) == "ADIW R29:R28, 0");
    CHECK(Dec<kAVR5>(as::adiw(28, 0)).pair_addr == 14);
    CHECK(Dec<kAVR5>(as::adiw(28, 0)).imm8 == 0);
  }
  SUBCASE("ADIW/SBIW absent on AVRrc and AVR1") {
    // avr-as verified: rejected on attiny10 and at90s1200; accepted on at90s8515
    RequireIllegal<kAVRRC>(as::adiw(24, 16));
    RequireIllegal<kAVR1>(as::adiw(24, 16));
    RequireIllegal<kAVR1>(as::sbiw(26, 3));
    CHECK(Dec<kAVR2>(as::adiw(24, 16)).iclass == InstructionClass::kAdiwSbiw);
  }
}

// ---------------------------------------------------------------------------
// I/O bit instructions: SBI/CBI (bits 11:9 = 100/101) and SBIC/SBIS (b8 = 1)
// "1001 10[AB] AAAA Abbb": A = bits 7:3 (0x00..0x1F), b = bits 2:0
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: SBI, CBI, SBIC, SBIS") {
  SUBCASE("sbi 0x1C,0 = 0x9AE0 / cbi 0x1C,0 = 0x98E0") {
    const auto s = Dec<kAVR5>(as::sbi(0x1C, 0));
    CHECK(s.iclass == InstructionClass::kSbiCbi);
    CHECK(s.bit_val == true);
    CHECK(s.io_addr == 0x1C);
    CHECK(s.bit_idx == 0);
    CHECK(Dis<kAVR5>(as::sbi(0x1C, 0)) == "SBI 0x1C, 0");
    const auto c = Dec<kAVR5>(as::cbi(0x1C, 0));
    CHECK(c.iclass == InstructionClass::kSbiCbi);
    CHECK(c.bit_val == false);
    CHECK(Dis<kAVR5>(as::cbi(0x1C, 0)) == "CBI 0x1C, 0");
  }
  SUBCASE("sbic 0x1C,1 = 0x99E1 / sbis 0x1C,1 = 0x9BE1") {
    const auto c = Dec<kAVR5>(as::sbic(0x1C, 1));
    CHECK(c.iclass == InstructionClass::kSkipIoBit);
    CHECK(c.bit_val == false);
    CHECK(c.io_addr == 0x1C);
    CHECK(c.bit_idx == 1);
    CHECK(Dis<kAVR5>(as::sbic(0x1C, 1)) == "SBIC 0x1C, 1");
    const auto s = Dec<kAVR5>(as::sbis(0x1C, 1));
    CHECK(s.iclass == InstructionClass::kSkipIoBit);
    CHECK(s.bit_val == true);
    CHECK(Dis<kAVR5>(as::sbis(0x1C, 1)) == "SBIS 0x1C, 1");
  }
  SUBCASE("address range 0x00..0x1F and bits 0..7") {
    // avr-as verified: sbi 0x00,7 -> 0x9A07, sbi 0x1F,0 -> 0x9AF8, sbis 0x1F,7 -> 0x9BFF
    CHECK(Dis<kAVR5>(as::sbi(0x00, 7)) == "SBI 0x00, 7");
    CHECK(Dis<kAVR5>(as::sbi(0x1F, 0)) == "SBI 0x1F, 0");
    CHECK(Dec<kAVR5>(as::sbi(0x1F, 0)).io_addr == 0x1F);
    CHECK(Dis<kAVR5>(as::sbis(0x1F, 7)) == "SBIS 0x1F, 7");
  }
  SUBCASE("available on every core") {
    // avr-as verified on at90s1200 and attiny10
    CHECK(Dec<kAVR1>(as::sbi(0x1C, 0)).iclass == InstructionClass::kSbiCbi);
    CHECK(Dec<kAVRRC>(as::sbi(0x1C, 0)).iclass == InstructionClass::kSbiCbi);
    CHECK(Dec<kAVRRC>(as::sbic(0x1C, 1)).iclass == InstructionClass::kSkipIoBit);
  }
}

// ---------------------------------------------------------------------------
// One-operand ALU, 0x9400..0x95FF — "1001 010d dddd oooo", rd = bits 8:4 (R0..R31)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: one-operand ALU instructions") {
  struct Ref { uint16_t word; AluOperation op; uint8_t rd; std::string_view dis; };
  // avr-as verified (atmega328p)
  static constexpr Ref kRefs[] = {
      {as::com(16), AluOperation::kCom, 16, "COM R16"},    // com r16 -> 0x9500
      {as::neg(17), AluOperation::kNeg, 17, "NEG R17"},    // neg r17 -> 0x9511
      {as::swap(4), AluOperation::kSwap, 4, "SWAP R4"},    // swap r4  -> 0x9442
      {as::inc(18), AluOperation::kInc, 18, "INC R18"},    // inc r18 -> 0x9523
      {as::dec(5), AluOperation::kDec, 5, "DEC R5"},       // dec r5  -> 0x945A
      {as::asr(19), AluOperation::kAsr, 19, "ASR R19"},    // asr r19 -> 0x9535
      {as::lsr(2), AluOperation::kLsr, 2, "LSR R2"},       // lsr r2  -> 0x9426
      {as::ror(3), AluOperation::kRor, 3, "ROR R3"},       // ror r3  -> 0x9437
      {as::com(17), AluOperation::kCom, 17, "COM R17"},    // com r17 -> 0x9510 (rd field crosses bit 8)
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.word);
    const auto d = Dec<kAVR5>(r.word);
    CHECK(d.iclass == InstructionClass::kAluReg);
    CHECK(d.alu_op == r.op);
    CHECK(d.rd_addr == r.rd);
    CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
  }
  SUBCASE("R0 forms work on every core with 32 registers") {
    // avr-as verified: com r0 -> 0x9400, inc r0 -> 0x9403 accepted on at90s1200
    CHECK(Dis<kAVR1>(as::com(0)) == "COM R0");
    CHECK(Dis<kAVR5>(as::inc(0)) == "INC R0");
    CHECK(Dis<kAVRRC>(as::com(16)) == "COM R16");  // 0x9500 accepted on attiny10
  }
  SUBCASE("unassigned selector 4 and other gaps in the unary group") {
    // Manual: selectors 0,1,2,3,5,6,7,8,9,A,B,C..F are assigned; 4 is not.
    RequireIllegal<kAVR5>(0x9404);
    RequireIllegal<kAVR5>(0x9504);
    // 0x9429: IJMP/EIJMP need bits 7:5 = 000, this word has 001 -> unassigned
    RequireIllegal<kAVR5>(0x9429);
    // 0x9528: special-word group (RET..SPM Z+) only defines 0x9508/18/88/98/A8/C8/D8/E8/F8
    RequireIllegal<kAVR5>(0x9528);
  }
}

// ---------------------------------------------------------------------------
// BSET / BCLR and their SREG aliases, 0x94x8 — "1001 010[set] sss 1000"
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: BSET/BCLR and SREG flag aliases") {
  struct Ref { uint16_t word; uint8_t sreg_bit; bool set; std::string_view dis; };
  // Bits follow sreg_bit: C=0, Z=1, N=2, V=3, S=4, H=5, T=6, I=7
  // avr-as verified (atmega328p), including seh -> 0x9458 / clh -> 0x94D8 (s=5 was
  // skipped by the previous test revision)
  static constexpr Ref kRefs[] = {
      {as::sec(), 0, true, "SEC"},       {as::clc(), 0, false, "CLC"},
      {as::bset(1), 1, true, "SEZ"},     {as::bclr(1), 1, false, "CLZ"},
      {as::bset(2), 2, true, "SEN"},     {as::bclr(2), 2, false, "CLN"},
      {as::bset(3), 3, true, "SEV"},     {as::bclr(3), 3, false, "CLV"},
      {as::bset(4), 4, true, "SES"},     {as::bclr(4), 4, false, "CLS"},
      {as::seh(), 5, true, "SEH"},       {as::bclr(5), 5, false, "CLH"},
      {as::bset(6), 6, true, "SET"},     {as::bclr(6), 6, false, "CLT"},
      {as::sei(), 7, true, "SEI"},       {as::cli(), 7, false, "CLI"},
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.dis);
    const auto d = Dec<kAVR5>(r.word);
    CHECK(d.iclass == InstructionClass::kBsetBclr);
    CHECK(d.bit_val == r.set);
    CHECK(d.bit_idx == r.sreg_bit);
    CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
  }
  SUBCASE("aliases exist on every core") {
    // avr-as verified: sei on at90s1200, cli on attiny10
    CHECK(Dis<kAVR1>(as::sei()) == "SEI");
    CHECK(Dis<kAVRRC>(as::cli()) == "CLI");
  }
}

// ---------------------------------------------------------------------------
// RET, RETI, SLEEP, WDR, BREAK
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: RET/RETI/SLEEP/WDR/BREAK") {
  SUBCASE("ret = 0x9508, reti = 0x9518") {
    const auto r = Dec<kAVR5>(as::ret());
    CHECK(r.iclass == InstructionClass::kRet);
    CHECK(r.bit_val == false);
    CHECK(Dis<kAVR5>(as::ret()) == "RET");
    const auto i = Dec<kAVR5>(as::reti());
    CHECK(i.iclass == InstructionClass::kRet);
    CHECK(i.bit_val == true);
    CHECK(Dis<kAVR5>(as::reti()) == "RETI");
  }
  SUBCASE("sleep = 0x9588, wdr = 0x95A8") {
    CHECK(Dec<kAVR5>(as::sleep()).iclass == InstructionClass::kSleep);
    CHECK(Dis<kAVR5>(as::sleep()) == "SLEEP");
    CHECK(Dec<kAVR5>(as::wdr()).iclass == InstructionClass::kWdr);
    CHECK(Dis<kAVR5>(as::wdr()) == "WDR");
  }
  SUBCASE("break = 0x9598, absent on AVR1/AVR2/AVR31") {
    // avr-as verified: break accepted on atmega328p/atmega88/attiny85, rejected on
    // at90s1200/at90s8515/atmega103 (Appendix A: BREAK is AVRe and later only)
    CHECK(Dec<kAVR5>(as::brk()).iclass == InstructionClass::kBreak);
    CHECK(Dis<kAVR5>(as::brk()) == "BREAK");
    RequireIllegal<kAVR1>(as::brk());
    RequireIllegal<kAVR2>(as::brk());
    RequireIllegal<kAVR31>(as::brk());
  }
  SUBCASE("RET/RETI/SLEEP/WDR on every core") {
    // avr-as verified on at90s1200 and attiny10
    CHECK(Dec<kAVR1>(as::ret()).iclass == InstructionClass::kRet);
    CHECK(Dec<kAVRRC>(as::reti()).iclass == InstructionClass::kRet);
    CHECK(Dec<kAVR1>(as::sleep()).iclass == InstructionClass::kSleep);
    CHECK(Dec<kAVR1>(as::wdr()).iclass == InstructionClass::kWdr);
  }
}

// ---------------------------------------------------------------------------
// BREAK on AVRrc: the sources contradict each other, so this is NOT a proven
// bug — the test pins the decoder's current behavior (BREAK decodes on AVRrc).
//  * Appendix A Table 7-1 (Core Description) lists BREAK for the AVRrc core,
//    while Table 7-3 (tinyAVR devices) lists it as missing on ATtiny10 (and
//    ATtiny4/5/9).
//  * The ATtiny4/5/9/10 datasheet (doc8127, section 20) lists BREAK with
//    #Clocks = "N/A" — but the ATmega328P/ATtiny85/ATmega2560 datasheets show
//    the same "N/A" for chips that DO have BREAK, so that proves nothing.
//  * avr-as gates BREAK per device (rejects it for ATmega8/ATmega103/
//    AT90S8515/AT90S1200) and accepts it for ATtiny10.
// Net: CoreConfig::has_break = true for kAVRRC is defensible; keep as-is.
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: BREAK on AVRrc — sources contradict, current behavior pinned") {
  CHECK(Dec<kAVRRC>(as::brk()).iclass == InstructionClass::kBreak);
  CHECK(Dis<kAVRRC>(as::brk()) == "BREAK");
}

// ---------------------------------------------------------------------------
// LPM / ELPM (all forms)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: LPM and ELPM") {
  SUBCASE("LPM (R0) = 0x95C8") {
    const auto d = Dec<kAVR5>(as::lpm_r0());
    CHECK(d.iclass == InstructionClass::kLpm);
    CHECK(d.rd_addr == 0);
    CHECK(d.ptr_sel == PtrReg::kZ);
    CHECK(d.is_extended == false);
    CHECK(d.ptr_mod == 0);
    CHECK(Dis<kAVR5>(as::lpm_r0()) == "LPM R0, Z");
  }
  SUBCASE("lpm r30,Z+ = 0x91E5 and lpm r0,Z = 0x9004") {
    const auto d = Dec<kAVR5>(as::lpm_p(30));
    CHECK(d.iclass == InstructionClass::kLpm);
    CHECK(d.rd_addr == 30);
    CHECK(d.is_extended == false);
    CHECK(d.ptr_mod == +1);
    CHECK(Dis<kAVR5>(as::lpm_p(30)) == "LPM R30, Z+");
    // Manual 6.72: LPM Rd forms allow 0<=d<=31; avr-as verified lpm r0,z -> 0x9004
    const auto z = Dec<kAVR5>(as::lpm(0));
    CHECK(z.iclass == InstructionClass::kLpm);
    CHECK(z.rd_addr == 0);
    CHECK(z.ptr_mod == 0);
    CHECK(Dis<kAVR5>(as::lpm(0)) == "LPM R0, Z");
  }
  SUBCASE("elpm r31,Z = 0x91F6 and elpm r30,Z+ = 0x91E7") {
    const auto a = Dec<kAVR51>(as::elpm(31));
    CHECK(a.iclass == InstructionClass::kLpm);
    CHECK(a.rd_addr == 31);
    CHECK(a.is_extended == true);
    CHECK(a.ptr_mod == 0);
    CHECK(Dis<kAVR51>(as::elpm(31)) == "ELPM R31, Z");
    const auto b = Dec<kAVR51>(as::elpm_p(30));
    CHECK(b.is_extended == true);
    CHECK(b.ptr_mod == +1);
    CHECK(Dis<kAVR51>(as::elpm_p(30)) == "ELPM R30, Z+");
    CHECK(Dis<kAVR51>(extra::elpm_r0()) == "ELPM R0, Z");  // ELPM (R0) -> 0x95D8
  }
  SUBCASE("Rd forms need LPMX (AVRe and later)") {
    // avr-as verified: lpm r30,z+ accepted on attiny85; rejected on at90s8515,
    // atmega103 and attiny10
    CHECK(Dec<kAVR25>(as::lpm_p(30)).iclass == InstructionClass::kLpm);
    RequireIllegal<kAVR2>(as::lpm_p(30));
    RequireIllegal<kAVR31>(as::lpm_p(30));
    RequireIllegal<kAVRRC>(as::lpm_p(30));
    // LPM (R0): not on AVR1 (no LPM at all, doc0838) and not on AVRrc
    RequireIllegal<kAVR1>(as::lpm_r0());
    RequireIllegal<kAVRRC>(as::lpm_r0());
    // ELPM (R0): AVR31 has it (>64 kB flash), but only the R0 form
    CHECK(Dec<kAVR31>(extra::elpm_r0()).iclass == InstructionClass::kLpm);
    RequireIllegal<kAVR31>(as::elpm(31));
    // ELPM (R0) needs the ELPM feature: absent on AVR5 (<=64 kB)
    RequireIllegal<kAVR5>(extra::elpm_r0());
    CHECK(Dec<kAVR51>(extra::elpm_r0()).iclass == InstructionClass::kLpm);
  }
}

// ---------------------------------------------------------------------------
// SPM / SPM Z+ — SPM = 0x95E8, SPM Z+ = 0x95F8 (manual 6.112/6.113)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: SPM and SPM Z+") {
  SUBCASE("spm = 0x95E8, spm Z+ = 0x95F8") {
    const auto a = Dec<kAVR5>(as::spm());
    CHECK(a.iclass == InstructionClass::kSpm);
    CHECK(a.ptr_sel == PtrReg::kZ);
    CHECK(a.ptr_mod == 0);
    CHECK(Dis<kAVR5>(as::spm()) == "SPM");
    // avr-as verified: spm z+ accepted on atxmega256a3u/32d4/128a1u
    const auto b = Dec<kAVRXMEGA2>(as::spm_zp());
    CHECK(b.iclass == InstructionClass::kSpm);
    CHECK(b.ptr_mod == +1);
    CHECK(Dis<kAVRXMEGA2>(as::spm_zp()) == "SPM Z+");
  }
  SUBCASE("SPM Z+ only on AVRxm and AVRxt (manual Table 5-4: N/A on AVRe/AVRe+)") {
    RequireIllegal<kAVR5>(as::spm_zp());
    RequireIllegal<kAVR25>(as::spm_zp());
    RequireIllegal<kAVR4>(as::spm_zp());   // ATmega88: Table 5-4, no SPM Z+ on AVRe+
    CHECK(Dec<kAVRXT>(as::spm_zp()).iclass == InstructionClass::kSpm);
  }
  SUBCASE("SPM absent on AVRrc and on AVRxt3 (NVM controller instead)") {
    // avr-as verified: spm rejected on attiny10. Appendix A: ATmega4809 (AVRxt)
    // is missing SPM and SPM Z+.
    RequireIllegal<kAVRRC>(as::spm());
    RequireIllegal<kAVRXT3>(as::spm());
    RequireIllegal<kAVRXT3>(as::spm_zp());
    CHECK(Dec<kAVR25>(as::spm()).iclass == InstructionClass::kSpm);
  }
}

// ---------------------------------------------------------------------------
// IJMP/ICALL/EIJMP/EICALL — 0x9409/0x9509/0x9419/0x9519
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: IJMP, ICALL, EIJMP, EICALL") {
  SUBCASE("ijmp = 0x9409, icall = 0x9509") {
    const auto j = Dec<kAVR5>(as::ijmp());
    CHECK(j.iclass == InstructionClass::kIjmp);
    CHECK(j.is_extended == false);
    CHECK(Dis<kAVR5>(as::ijmp()) == "IJMP");
    const auto c = Dec<kAVR5>(as::icall());
    CHECK(c.iclass == InstructionClass::kIcall);
    CHECK(c.is_extended == false);
    CHECK(Dis<kAVR5>(as::icall()) == "ICALL");
  }
  SUBCASE("eijmp = 0x9419, eicall = 0x9519 (need EIND)") {
    const auto j = Dec<kAVR6>(as::eijmp());
    CHECK(j.iclass == InstructionClass::kIjmp);
    CHECK(j.is_extended == true);
    CHECK(Dis<kAVR6>(as::eijmp()) == "EIJMP");
    const auto c = Dec<kAVR6>(as::eicall());
    CHECK(c.iclass == InstructionClass::kIcall);
    CHECK(c.is_extended == true);
    CHECK(Dis<kAVR6>(as::eicall()) == "EICALL");
    // avr-as verified: eijmp/eicall rejected on atmega328p (no EIND, <=64 kB)
    RequireIllegal<kAVR5>(as::eijmp());
    RequireIllegal<kAVR5>(as::eicall());
    RequireIllegal<kAVRRC>(as::eijmp());
    // EIND on ATxmega256A3U (>128 kB); avr-as verified
    CHECK(Dec<kAVRXMEGA6AU>(as::eijmp()).iclass == InstructionClass::kIjmp);
  }
  SUBCASE("IJMP/ICALL absent on AVR1 (hardware stack core)") {
    // avr-as verified: ijmp/icall rejected on at90s1200, accepted on attiny10
    RequireIllegal<kAVR1>(as::ijmp());
    RequireIllegal<kAVR1>(as::icall());
    CHECK(Dec<kAVRRC>(as::ijmp()).iclass == InstructionClass::kIjmp);
    CHECK(Dec<kAVRRC>(as::icall()).iclass == InstructionClass::kIcall);
  }
}

// ---------------------------------------------------------------------------
// DES (XMEGA encryption round) — "1001 0100 KKKK 1011", K in bits 7:4
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: DES") {
  SUBCASE("des 0x5 = 0x945B on AVRxm with DES") {
    // avr-as verified on atxmega256a3u and atxmega128a1u; des 0x0 -> 0x940B
    const auto d = Dec<kAVRXMEGA6AU>(as::des(5));
    CHECK(d.iclass == InstructionClass::kDes);
    CHECK(d.imm8 == 5);
    CHECK(Dis<kAVRXMEGA6AU>(as::des(5)) == "DES 0x5");
    CHECK(Dis<kAVRXMEGA7>(as::des(5)) == "DES 0x5");
    CHECK(Dec<kAVRXMEGA6AU>(as::des(0)).imm8 == 0);
    // 0x955B has bits 11:8 = 0101, DES requires 0100 -> unassigned
    RequireIllegal<kAVRXMEGA6AU>(0x955B);
  }
  SUBCASE("DES absent on classic cores and AVRxt") {
    RequireIllegal<kAVR5>(as::des(5));
    RequireIllegal<kAVR6>(as::des(5));
    RequireIllegal<kAVRXT>(as::des(5));  // AVR128DA datasheet: no DES instruction
  }
  SUBCASE("DES on ATxmega32D4 (kAVRXMEGA2): sources disagree — pinned as-is") {
    // Appendix A does not list DES as missing for any AVRxm device (suggests it
    // exists), while the ATxmega16D4-128D4 datasheet (doc8135) revision history
    // says "Removed DES instruction" (suggests it does not). The decoder follows
    // the datasheet view and rejects DES on kAVRXMEGA2; this test pins that
    // current behavior. avr-as accepts "des" for atxmega32d4 but does not gate
    // by device feature, so it is not evidence either way.
    RequireIllegal<kAVRXMEGA2>(as::des(5));
  }
}

// ---------------------------------------------------------------------------
// JMP / CALL (two words) — "1001 010k kkkk 110k"/"111k" + 16-bit word address;
// imm8 = (bits 8:4)<<1 | bit 0 = bits 21..16 of the stored word address
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: JMP and CALL (two-word)") {
  SUBCASE("jmp 0x1234 = 0x940C 0x091A (avr-as verified)") {
    const auto w = as::jmp(0x091A);  // word address = byte address >> 1
    CHECK(w[0] == 0x940C);
    CHECK(w[1] == 0x091A);
    const auto d = Dec<kAVR5>(w[0]);
    CHECK(d.iclass == InstructionClass::kJmp32);
    CHECK(d.is_two_word);
    CHECK(d.imm8 == 0);
    CHECK(Dis<kAVR5>(w[0], w[1]) == "JMP 0x091A");
  }
  SUBCASE("call 0x5678 = 0x940E 0x2B3C (avr-as verified)") {
    const auto w = as::call(0x2B3C);
    CHECK(w[0] == 0x940E);
    CHECK(w[1] == 0x2B3C);
    const auto d = Dec<kAVR5>(w[0]);
    CHECK(d.iclass == InstructionClass::kCall32);
    CHECK(d.is_two_word);
    CHECK(d.imm8 == 0);
    CHECK(Dis<kAVR5>(w[0], w[1]) == "CALL 0x2B3C");
  }
  SUBCASE("imm8 packs bits 8:4 and bit 0 of the first word") {
    // jmp 0x123456 on AVR6: word address 0x91A2B -> 0x944D 0x1A2B, imm8 = 9
    const auto d = Dec<kAVR6>(as::jmp(0x91A2B)[0]);
    CHECK(d.imm8 == 9);
    CHECK(Dis<kAVR6>(as::jmp(0x91A2B)[0], as::jmp(0x91A2B)[1]) == "JMP 0x91A2B");
    // jmp 0x7FFFFE: word address 0x3FFFFF -> 0x95FD 0xFFFF, imm8 = 0x3F
    const auto e = Dec<kAVR6>(as::jmp(0x3FFFFF)[0]);
    CHECK(e.imm8 == 0x3F);
    CHECK(Dis<kAVR6>(as::jmp(0x3FFFFF)[0], as::jmp(0x3FFFFF)[1]) == "JMP 0x3FFFFF");
    // call 0x7FFFFE -> 0x95FF 0xFFFF
    CHECK(Dis<kAVR6>(as::call(0x3FFFFF)[0], as::call(0x3FFFFF)[1]) == "CALL 0x3FFFFF");
    // low edges: jmp 0 / call 0 -> 0x940C 0x0000 / 0x940E 0x0000
    CHECK(Dis<kAVR6>(as::jmp(0)[0], as::jmp(0)[1]) == "JMP 0x0000");
    CHECK(Dis<kAVR6>(as::call(0)[0], as::call(0)[1]) == "CALL 0x0000");
  }
  SUBCASE("JMP/CALL absent on cores without them") {
    // avr-as verified: rejected on at90s1200, at90s8515, attiny85, atmega88, attiny10;
    // accepted on atmega1280 (jmp 0x1234 -> 0x940C 0x091A) and atmega103 (call -> 0x940E)
    RequireIllegal<kAVR1>(as::jmp(0x91A)[0]);
    RequireIllegal<kAVR2>(as::jmp(0x91A)[0]);
    RequireIllegal<kAVR25>(as::jmp(0x91A)[0]);  // ATtiny85: RJMP/RCALL reach everything
    RequireIllegal<kAVR4>(as::jmp(0x91A)[0]);   // ATmega88
    RequireIllegal<kAVRRC>(as::jmp(0x91A)[0]);
    CHECK(Dec<kAVR5>(as::jmp(0x91A)[0]).iclass == InstructionClass::kJmp32);
    CHECK(Dec<kAVR6>(as::call(0x2B3C)[0]).iclass == InstructionClass::kCall32);
    CHECK(Dec<kAVR51>(as::jmp(0x91A)[0]).iclass == InstructionClass::kJmp32);
    CHECK(Dec<kAVR31>(as::call(0x91A)[0]).iclass == InstructionClass::kCall32);
  }
}

// ---------------------------------------------------------------------------
// IN / OUT (0xB000..0xBFFF) — "1011 0AAd dddd AAAA" / "1011 1AAr rrrr AAAA":
// A = {bits 10:9, bits 3:0} (0x00..0x3F), register = bits 8:4 (R0..R31)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: IN and OUT") {
  SUBCASE("in r16,0x18 = 0xB308 / out 0x18,r16 = 0xBB08") {
    const auto d = Dec<kAVR5>(as::in(16, 0x18));
    CHECK(d.iclass == InstructionClass::kIn);
    CHECK(d.io_addr == 0x18);
    CHECK(d.rd_addr == 16);
    CHECK(Dis<kAVR5>(as::in(16, 0x18)) == "IN R16, 0x18");
    const auto o = Dec<kAVR5>(as::out(0x18, 16));
    CHECK(o.iclass == InstructionClass::kOut);
    CHECK(o.io_addr == 0x18);
    CHECK(o.rr_addr == 16);
    CHECK(Dis<kAVR5>(as::out(0x18, 16)) == "OUT 0x18, R16");
  }
  SUBCASE("I/O addresses 0x00..0x3F and registers R0..R31") {
    // avr-as verified: in r31,0x3f -> 0xB7FF, out 0x3f,r31 -> 0xBFFF,
    // in r0,0x18 -> 0xB208, out 0x18,r0 -> 0xBA08 (manual 6.60/6.84: 0<=d,r<=31)
    CHECK(Dis<kAVR5>(as::in(31, 0x3F)) == "IN R31, 0x3F");
    CHECK(Dis<kAVR5>(as::out(0x3F, 31)) == "OUT 0x3F, R31");
    CHECK(Dis<kAVR5>(as::in(0, 0x18)) == "IN R0, 0x18");
    CHECK(Dis<kAVR5>(as::out(0x18, 0)) == "OUT 0x18, R0");
  }
  SUBCASE("available on every core") {
    // avr-as verified on at90s1200 and attiny10 (R16 operands)
    CHECK(Dec<kAVR1>(as::in(16, 0x18)).iclass == InstructionClass::kIn);
    CHECK(Dec<kAVRRC>(as::out(0x18, 16)).iclass == InstructionClass::kOut);
  }
}

// ---------------------------------------------------------------------------
// PUSH / POP — "1001 001d dddd 1111" / "1001 000d dddd 1111", R0..R31
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: PUSH and POP") {
  SUBCASE("push r16 = 0x930F, pop r17 = 0x911F") {
    const auto p = Dec<kAVR5>(as::push(16));
    CHECK(p.iclass == InstructionClass::kPush);
    CHECK(p.rd_addr == 16);
    CHECK(Dis<kAVR5>(as::push(16)) == "PUSH R16");
    const auto q = Dec<kAVR5>(as::pop(17));
    CHECK(q.iclass == InstructionClass::kPop);
    CHECK(q.rd_addr == 17);
    CHECK(Dis<kAVR5>(as::pop(17)) == "POP R17");
  }
  SUBCASE("R0 forms on classic cores (manual 6.85/6.86: 0<=d,r<=31)") {
    // avr-as verified: push r0 -> 0x920F, pop r0 -> 0x900F
    CHECK(Dis<kAVR5>(as::push(0)) == "PUSH R0");
    CHECK(Dis<kAVR5>(as::pop(0)) == "POP R0");
  }
  SUBCASE("AVR1 uses its 3-level hardware stack instead; AVRrc has PUSH/POP") {
    // avr-as verified: push/pop rejected on at90s1200, accepted on attiny10 (R16)
    RequireIllegal<kAVR1>(as::push(16));
    RequireIllegal<kAVR1>(as::pop(17));
    CHECK(Dec<kAVRRC>(as::push(16)).iclass == InstructionClass::kPush);
  }
}

// ---------------------------------------------------------------------------
// Atomic read-modify-write via Z: XCH/LAS/LAC/LAT (AVRxm only) —
// "1001 001r rrrr 0bbb", bits 3:0 select the variant (4=XCH,5=LAS,6=LAC,7=LAT)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: XCH, LAS, LAC, LAT (RMW via Z)") {
  // NOTE: binutils carries no encodings for these four at all, so the words below
  // are proven by the manual's opcode diagrams (6.63..6.65, 6.124) + Appendix A
  // device tables, not by avr-as. 0<=r<=31 per the manual.
  struct Ref { uint16_t word; uint8_t imm; std::string_view dis; };
  static constexpr Ref kRefs[] = {
      {as::xch(26), 4, "XCH Z, R26"},  // xch r26 -> 0x93A4
      {as::las(27), 5, "LAS Z, R27"},  // las r27 -> 0x93B5
      {as::lac(28), 6, "LAC Z, R28"},  // lac r28 -> 0x93C6
      {as::lat(29), 7, "LAT Z, R29"},  // lat r29 -> 0x93D7
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.word);
    const auto d = Dec<kAVRXMEGA6AU>(r.word);
    CHECK(d.iclass == InstructionClass::kRmw);
    CHECK(d.ptr_sel == PtrReg::kZ);
    CHECK(d.imm8 == r.imm);
    CHECK(d.rd_addr == static_cast<uint8_t>((r.word >> 4) & 0x1F));
    CHECK(Dis<kAVRXMEGA6AU>(r.word) == std::string(r.dis));
    CHECK(Dis<kAVRXMEGA7>(r.word) == std::string(r.dis));
  }
  SUBCASE("RMW absent on classic cores and early AVRxm") {
    // Appendix A: ATxmega32D4/16D4/64D4/128D4 are missing LAC/LAT/LAS/XCH;
    // AVR128DA datasheet (DS40002183) lists no RMW instructions at all.
    RequireIllegal<kAVR5>(as::xch(26));
    RequireIllegal<kAVR6>(as::xch(26));
    RequireIllegal<kAVRXMEGA2>(as::xch(26));
    RequireIllegal<kAVRXT>(as::xch(26));
  }
}

// ---------------------------------------------------------------------------
// BST / BLD (T-flag <-> register bit) — "1111 10[1d] dddd 0bbb", bit 3 reserved
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: BST and BLD") {
  SUBCASE("bst r1,2 = 0xFA12") {
    const auto d = Dec<kAVR5>(as::bst(1, 2));
    CHECK(d.iclass == InstructionClass::kBstBld);
    CHECK(d.alu_op == AluOperation::kBst);
    CHECK(d.rd_addr == 1);
    CHECK(d.bit_idx == 2);
    CHECK(d.imm8 == 2);
    CHECK(Dis<kAVR5>(as::bst(1, 2)) == "BST R1, 2");
  }
  SUBCASE("bld r0,4 = 0xF804 and bst r0,0 = 0xFA00") {
    const auto d = Dec<kAVR5>(as::bld(0, 4));
    CHECK(d.iclass == InstructionClass::kBstBld);
    CHECK(d.alu_op == AluOperation::kBld);
    CHECK(d.rd_addr == 0);
    CHECK(d.bit_idx == 4);
    CHECK(Dis<kAVR5>(as::bld(0, 4)) == "BLD R0, 4");
    // avr-as verified: bst r0,0 -> 0xFA00 (R0..R31 valid on classic cores)
    const auto e = Dec<kAVR5>(as::bst(0, 0));
    CHECK(e.alu_op == AluOperation::kBst);
    CHECK(e.rd_addr == 0);
    CHECK(Dis<kAVR5>(as::bst(0, 0)) == "BST R0, 0");
  }
  SUBCASE("bit 3 set is reserved") {
    // "0bbb" in the opcode diagrams: bit 3 is fixed to 0
    RequireIllegal<kAVR5>(0xF80C);  // BLD with bit 3 set
    RequireIllegal<kAVR5>(0xFA1A);  // BST with bit 3 set
  }
}

// ---------------------------------------------------------------------------
// SBRC / SBRS (register bit skip) — "1111 11[0r] rrrr 0bbb", bit 3 reserved
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: SBRC and SBRS") {
  SUBCASE("sbrc r16,3 = 0xFD03 / sbrs r17,5 = 0xFF15") {
    const auto c = Dec<kAVR5>(as::sbrc(16, 3));
    CHECK(c.iclass == InstructionClass::kSkipRegBit);
    CHECK(c.bit_val == false);
    CHECK(c.rd_addr == 16);
    CHECK(c.bit_idx == 3);
    CHECK(c.imm8 == 3);
    CHECK(Dis<kAVR5>(as::sbrc(16, 3)) == "SBRC R16, 3");
    const auto s = Dec<kAVR5>(as::sbrs(17, 5));
    CHECK(s.iclass == InstructionClass::kSkipRegBit);
    CHECK(s.bit_val == true);
    CHECK(s.rd_addr == 17);
    CHECK(s.bit_idx == 5);
    CHECK(Dis<kAVR5>(as::sbrs(17, 5)) == "SBRS R17, 5");
  }
  SUBCASE("full register range R0..R31 and bits 0..7") {
    // avr-as verified: sbrc r0,0 -> 0xFC00, sbrs r31,7 -> 0xFFF7, sbrs r0,7 -> 0xFE07
    CHECK(Dis<kAVR5>(as::sbrc(0, 0)) == "SBRC R0, 0");
    CHECK(Dis<kAVR5>(as::sbrs(31, 7)) == "SBRS R31, 7");
    CHECK(Dis<kAVR5>(as::sbrs(0, 7)) == "SBRS R0, 7");
  }
  SUBCASE("bit 3 set is reserved") {
    RequireIllegal<kAVR5>(0xFD0B);  // SBRC with bit 3 set
    RequireIllegal<kAVR5>(0xFF1B);  // SBRS with bit 3 set
  }
}

// ---------------------------------------------------------------------------
// Conditional branches BRBS/BRBC and their aliases (0xF000..0xF7FF) —
// "1111 0[0k]kk kkkk ksss" (BRBS) / "1111 0[1k]kk kkkk ksss" (BRBC):
// k = bits 9:3 signed (-64..+63 word offset), s = bits 2:0 (SREG bit)
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: conditional branches and aliases") {
  SUBCASE("all eight BRBS aliases (k = 0)") {
    // Manual Table 5-3: brcs/brlo, breq, brmi, brvs, brlt, brhs, brts, brie
    struct Ref { uint16_t word; std::string_view dis; };
    static constexpr Ref kSet[] = {
        {as::brbs(0, 0), "BRCS +0"},  // brcs . / brlo .  -> 0xF000
        {as::brbs(1, 0), "BREQ +0"},  // breq .           -> 0xF001
        {as::brbs(2, 0), "BRMI +0"},  // brmi .           -> 0xF002
        {as::brbs(3, 0), "BRVS +0"},  // brvs .           -> 0xF003
        {as::brbs(4, 0), "BRLT +0"},  // brlt .           -> 0xF004
        {as::brbs(5, 0), "BRHS +0"},  // brhs .           -> 0xF005
        {as::brbs(6, 0), "BRTS +0"},  // brts .           -> 0xF006
        {as::brbs(7, 0), "BRIE +0"},  // brie .           -> 0xF007
    };
    for (const Ref& r : kSet) {
      CAPTURE(r.word);
      const auto d = Dec<kAVR5>(r.word);
      CHECK(d.iclass == InstructionClass::kBrxx);
      CHECK(d.bit_val == true);  // branch if set
      CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
    }
  }
  SUBCASE("all eight BRBC aliases (k = 0)") {
    // brcc/brsh, brne, brpl, brvc, brge, brhc, brtc, brid
    struct Ref { uint16_t word; std::string_view dis; };
    static constexpr Ref kClr[] = {
        {as::brbc(0, 0), "BRCC +0"},  // brcc . / brsh .  -> 0xF400
        {as::brbc(1, 0), "BRNE +0"},  // brne .           -> 0xF401
        {as::brbc(2, 0), "BRPL +0"},  // brpl .           -> 0xF402
        {as::brbc(3, 0), "BRVC +0"},  // brvc .           -> 0xF403
        {as::brbc(4, 0), "BRGE +0"},  // brge .           -> 0xF404
        {as::brbc(5, 0), "BRHC +0"},  // brhc .           -> 0xF405
        {as::brbc(6, 0), "BRTC +0"},  // brtc .           -> 0xF406
        {as::brbc(7, 0), "BRID +0"},  // brid .           -> 0xF407
    };
    for (const Ref& r : kClr) {
      CAPTURE(r.word);
      const auto d = Dec<kAVR5>(r.word);
      CHECK(d.iclass == InstructionClass::kBrxx);
      CHECK(d.bit_val == false);  // branch if cleared
      CHECK(Dis<kAVR5>(r.word) == std::string(r.dis));
    }
  }
  SUBCASE("BRSH/BRLO are aliases of BRBC 0 / BRBS 0 (avr-as verified)") {
    // avr-as: "brsh ." -> 0xF400 (same word as "brcc ."), "brlo ." -> 0xF000
    // (same word as "brcs ."). The decoder prints the canonical BRCC/BRCS names.
    CHECK(as::brbc(0, 0) == 0xF400);
    CHECK(as::brbs(0, 0) == 0xF000);
    CHECK(as::brcs(0) == 0xF000);
  }
  SUBCASE("SREG bit index s = bits 2:0") {
    CHECK(Dec<kAVR5>(as::brbs(0, 0)).bit_idx == 0);  // C
    CHECK(Dec<kAVR5>(as::brbs(1, 0)).bit_idx == 1);  // Z
    CHECK(Dec<kAVR5>(as::brbc(7, 0)).bit_idx == 7);  // I
  }
  SUBCASE("offset k is a signed 7-bit word offset, bits 9:3") {
    // avr-as verified: brbc 0,-1 -> 0xF7F8; edges k=+63/-64 from the diagrams
    const auto a = Dec<kAVR5>(as::brbc(0, -1));
    CHECK(a.rel_offset == -1);
    CHECK(Dis<kAVR5>(as::brbc(0, -1)) == "BRCC -1");
    CHECK(Dec<kAVR5>(as::brbc(0, 63)).rel_offset == 63);
    CHECK(Dec<kAVR5>(as::brbc(0, -64)).rel_offset == -64);
    CHECK(Dis<kAVR5>(as::brbc(0, 63)) == "BRCC +63");
    CHECK(Dis<kAVR5>(as::brbc(0, -64)) == "BRCC -64");
  }
}

// ---------------------------------------------------------------------------
// RJMP / RCALL (0xC000..0xDFFF) — "1100/1101 kkkk kkkk kkkk", signed 12-bit
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: RJMP and RCALL") {
  SUBCASE("rjmp . = 0xC000, rcall . = 0xD000") {
    CHECK(Dec<kAVR5>(as::rjmp(0)).iclass == InstructionClass::kRjmp);
    CHECK(Dec<kAVR5>(as::rjmp(0)).rel_offset == 0);
    CHECK(Dis<kAVR5>(as::rjmp(0)) == "RJMP +0");
    CHECK(Dec<kAVR5>(as::rcall(0)).iclass == InstructionClass::kRcall);
    CHECK(Dis<kAVR5>(as::rcall(0)) == "RCALL +0");
  }
  SUBCASE("signed 12-bit word offset, bits 11:0") {
    // rjmp .-1 -> 0xCFFF; edges +2047/-2048 from the diagrams
    CHECK(Dis<kAVR5>(as::rjmp(-1)) == "RJMP -1");
    CHECK(Dec<kAVR5>(as::rjmp(-1)).rel_offset == -1);
    CHECK(Dec<kAVR5>(as::rjmp(2047)).rel_offset == 2047);
    CHECK(Dec<kAVR5>(as::rjmp(-2048)).rel_offset == -2048);
    CHECK(Dis<kAVR5>(as::rjmp(2047)) == "RJMP +2047");
    CHECK(Dis<kAVR5>(as::rjmp(-2048)) == "RJMP -2048");
    CHECK(Dec<kAVR5>(as::rcall(-1)).rel_offset == -1);  // rcall .-1 -> 0xDFFF
  }
  SUBCASE("available on every core") {
    // avr-as verified on at90s1200 and attiny10
    CHECK(Dec<kAVR1>(as::rjmp(0)).iclass == InstructionClass::kRjmp);
    CHECK(Dec<kAVRRC>(as::rcall(0)).iclass == InstructionClass::kRcall);
  }
}

// ---------------------------------------------------------------------------
// AVR1 (AT90S1200) gating: the 1995 minimal core with a 3-level HW stack.
// Source: doc0838 instruction set summary (LD Rd,Z / ST Z,Rr only; no PUSH/POP,
// no LPM, no ICALL/IJMP, no ADIW, no LDS/STS, no MOVW, no MUL, no BREAK,
// no JMP/CALL, no SPM) + avr-as verification of every acceptance/rejection.
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: AVR1 feature gating") {
  // Present: NOP, MOV, ALU reg/reg and reg/imm, LDI, LD/ST Z, IN/OUT,
  // SBRC/SBRS, SBIC/SBIS, SBI/CBI, branches, RJMP/RCALL, RET/RETI, SLEEP, WDR
  CHECK(Dec<kAVR1>(as::mov(16, 17)).iclass == InstructionClass::kMov);
  CHECK(Dec<kAVR1>(as::ldi(16, 0x40)).iclass == InstructionClass::kLdi);
  CHECK(Dec<kAVR1>(as::ld_z(16)).iclass == InstructionClass::kLdSt);      // ld r16,Z
  CHECK(Dec<kAVR1>(extra::st_y(17)).iclass == InstructionClass::kIllegal);  // st Y,r17 absent
  CHECK(Dec<kAVR1>(as::sbrc(16, 3)).iclass == InstructionClass::kSkipRegBit);
  CHECK(Dec<kAVR1>(as::add(0, 1)).iclass == InstructionClass::kAluReg);    // 32 registers on AVR1
  // Absent: MOVW, MUL, ADIW/SBIW, PUSH/POP, LDS/STS, LPM, ELPM, SPM,
  // XCH/LAS/LAC/LAT, BREAK, JMP/CALL, IJMP/ICALL, DES, RMW
  RequireIllegal<kAVR1>(as::movw(24, 26));
  RequireIllegal<kAVR1>(as::muls(21, 20));
  RequireIllegal<kAVR1>(as::mul(21, 20));
  RequireIllegal<kAVR1>(as::adiw(24, 16));
  RequireIllegal<kAVR1>(as::push(16));
  RequireIllegal<kAVR1>(as::pop(17));
  RequireIllegal<kAVR1>(as::lds(16));    // lds (two-word)
  RequireIllegal<kAVR1>(as::sts(16));
  RequireIllegal<kAVR1>(as::lds16(16, 0x40));  // one-word form is AVRrc-only
  RequireIllegal<kAVR1>(as::lpm_r0());   // lpm
  RequireIllegal<kAVR1>(extra::elpm_r0());
  RequireIllegal<kAVR1>(as::spm());
  RequireIllegal<kAVR1>(as::xch(26));
  RequireIllegal<kAVR1>(as::brk());
  RequireIllegal<kAVR1>(as::jmp(0x91A)[0]);
  RequireIllegal<kAVR1>(as::ijmp());
  RequireIllegal<kAVR1>(as::icall());
  RequireIllegal<kAVR1>(as::des(5));
}

// ---------------------------------------------------------------------------
// AVRrc (ATtiny10) gating: 16 registers (R16..R31), one-word LDS/STS.
// Source: doc8127 instruction set summary + Appendix A Table 7-3 + avr-as.
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: AVRrc feature gating") {
  // Present: ALU, LDI R16..R31, MOV, LD/ST (no displacement), PUSH/POP,
  // SBI/CBI, SBIC/SBIS, SBRC/SBRS, branches, IN/OUT, one-word LDS/STS
  CHECK(Dec<kAVRRC>(as::mov(16, 17)).iclass == InstructionClass::kMov);
  CHECK(Dec<kAVRRC>(as::lds16(16, 0x40)).iclass == InstructionClass::kLdsSts16);
  CHECK(Dec<kAVRRC>(as::push(16)).iclass == InstructionClass::kPush);
  CHECK(Dec<kAVRRC>(extra::ld_yp(16)).iclass == InstructionClass::kLdSt);  // ld r16,Y+
  // The R0..R15 gate must not over-reject: every valid R16+ form of a gated
  // class still decodes. (Unary ALU, PUSH/POP, SBRC/SBRS, BST/BLD carry the
  // register in the Rd field only — the generic Rr extraction is meaningless
  // for them; these regressions were caught while fixing BUG-2.)
  CHECK(Dis<kAVRRC>(as::com(16)) == "COM R16");
  CHECK(Dec<kAVRRC>(as::pop(16)).iclass == InstructionClass::kPop);
  CHECK(Dec<kAVRRC>(as::sbrc(16, 3)).iclass == InstructionClass::kSkipRegBit);
  CHECK(Dec<kAVRRC>(as::sbrs(16, 7)).iclass == InstructionClass::kSkipRegBit);
  CHECK(Dec<kAVRRC>(as::bst(16, 2)).iclass == InstructionClass::kBstBld);
  CHECK(Dec<kAVRRC>(as::bld(16, 2)).iclass == InstructionClass::kBstBld);
  CHECK(Dec<kAVRRC>(as::add(16, 17)).iclass == InstructionClass::kAluReg);
  CHECK(Dec<kAVRRC>(as::cpse(16, 17)).iclass == InstructionClass::kCpse);
  CHECK(Dec<kAVRRC>(as::in(16, 0x18)).iclass == InstructionClass::kIn);
  CHECK(Dec<kAVRRC>(as::out(0x18, 16)).iclass == InstructionClass::kOut);
  CHECK(Dec<kAVRRC>(as::ld_y(16)).iclass == InstructionClass::kLdSt);
  CHECK(Dec<kAVRRC>(as::st_x(17)).iclass == InstructionClass::kLdSt);
  // Mixed operands (Rd >= 16 but Rr < 16) are rejected for two-operand ops
  RequireIllegal<kAVRRC>(as::add(16, 1));   // add r16,r1 -> 0x0D01
  RequireIllegal<kAVRRC>(as::mov(16, 1));   // mov r16,r1 -> 0x2D01
  // Absent: MOVW, MUL, ADIW/SBIW, LPM/ELPM, SPM, RMW, DES, JMP/CALL,
  // two-word LDS/STS, displacement forms
  RequireIllegal<kAVRRC>(as::movw(24, 26));
  RequireIllegal<kAVRRC>(as::mul(21, 20));
  RequireIllegal<kAVRRC>(as::adiw(24, 16));
  RequireIllegal<kAVRRC>(as::lpm_r0());
  RequireIllegal<kAVRRC>(as::lpm_p(30));
  RequireIllegal<kAVRRC>(as::spm());
  RequireIllegal<kAVRRC>(as::xch(26));
  RequireIllegal<kAVRRC>(as::jmp(0x91A)[0]);
  RequireIllegal<kAVRRC>(as::lds(16));    // lds two-word
  RequireIllegal<kAVRRC>(as::ldd_y(16, 3));  // ldd r16,Y+3
}

// ---------------------------------------------------------------------------
// Remaining core families: availability spot checks.
// Sources: Appendix A device tables (ATtiny85/ATmega103/ATmega88/ATmega1280/
// ATmega328P/ATmega2560/ATxmega32D4/ATxmega256A3U/ATxmega128A1U/AVR128DA/
// ATmega4809), Tables 5-1..5-6, device datasheets, and avr-as verification.
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: AVRe/AVRe+/AVRxm/AVRxt gating") {
  SUBCASE("AVR25 (ATtiny85): MOVW/LPM/SPM, but no JMP/CALL, no MUL, no ELPM, no DES") {
    // avr-as verified on attiny85
    CHECK(Dec<kAVR25>(as::movw(24, 26)).iclass == InstructionClass::kMovw);
    CHECK(Dec<kAVR25>(as::lpm_p(30)).iclass == InstructionClass::kLpm);
    CHECK(Dec<kAVR25>(as::spm()).iclass == InstructionClass::kSpm);
    RequireIllegal<kAVR25>(as::jmp(0x91A)[0]);
    RequireIllegal<kAVR25>(as::mul(21, 20));
    RequireIllegal<kAVR25>(extra::elpm_r0());
    RequireIllegal<kAVR25>(as::des(5));
    RequireIllegal<kAVR25>(as::eicall());
  }
  SUBCASE("AVR31 (ATmega103): +JMP/CALL, ELPM R0 only, no MOVW/MUL/BREAK/SPM/EIND") {
    // avr-as verified on atmega103: jmp/call/elpm/lpm/ijmp/icall/adiw/push/lds/ldd
    // accepted; lpm r30,z+/movw/mul/spm/break/eijmp/eicall rejected
    CHECK(Dec<kAVR31>(extra::elpm_r0()).iclass == InstructionClass::kLpm);
    CHECK(Dec<kAVR31>(as::jmp(0x91A)[0]).iclass == InstructionClass::kJmp32);
    CHECK(Dec<kAVR31>(as::call(0x91A)[0]).iclass == InstructionClass::kCall32);
    RequireIllegal<kAVR31>(as::movw(24, 26));
    RequireIllegal<kAVR31>(as::mul(21, 20));
    RequireIllegal<kAVR31>(as::brk());
    RequireIllegal<kAVR31>(as::spm());
    RequireIllegal<kAVR31>(as::eijmp());
    RequireIllegal<kAVR31>(as::eicall());
    RequireIllegal<kAVR31>(as::lpm_p(30));  // no LPMX -> no ELPM/LPM Rd forms
  }
  SUBCASE("AVR4 (ATmega88): MUL/MOVW/SPM, but no JMP/CALL/ELPM/EIND/SPM Z+") {
    // avr-as verified on atmega88: mul/muls/movw/spm/break accepted;
    // jmp/elpm/eijmp/eicall rejected. SPM Z+: manual Table 5-4 (N/A on AVRe+).
    CHECK(Dec<kAVR4>(as::mul(21, 20)).iclass == InstructionClass::kMul);
    CHECK(Dec<kAVR4>(as::movw(24, 26)).iclass == InstructionClass::kMovw);
    RequireIllegal<kAVR4>(as::jmp(0x91A)[0]);
    RequireIllegal<kAVR4>(as::elpm(31));
    RequireIllegal<kAVR4>(as::eijmp());
    RequireIllegal<kAVR4>(as::eicall());
    RequireIllegal<kAVR4>(as::spm_zp());
  }
  SUBCASE("AVR51 (ATmega1280): ELPM Rd forms + JMP/CALL, no EIND") {
    // avr-as verified on atmega1280: elpm r31,z / elpm r30,z+ / elpm / jmp accepted;
    // eijmp/eicall rejected
    CHECK(Dec<kAVR51>(as::elpm_p(30)).iclass == InstructionClass::kLpm);
    CHECK(Dec<kAVR51>(extra::elpm_r0()).iclass == InstructionClass::kLpm);
    CHECK(Dec<kAVR51>(as::jmp(0x91A)[0]).iclass == InstructionClass::kJmp32);
    RequireIllegal<kAVR51>(as::eijmp());
    RequireIllegal<kAVR51>(as::eicall());
  }
  SUBCASE("AVR6 (ATmega2560): everything classic, plus EIND") {
    // avr-as verified on atmega2560
    CHECK(Dec<kAVR6>(as::jmp(0x91A)[0]).iclass == InstructionClass::kJmp32);
    CHECK(Dec<kAVR6>(as::call(0x2B3C)[0]).iclass == InstructionClass::kCall32);
    CHECK(Dec<kAVR6>(as::eijmp()).iclass == InstructionClass::kIjmp);
    CHECK(Dec<kAVR6>(as::eicall()).iclass == InstructionClass::kIcall);
    CHECK(Dec<kAVR6>(as::elpm_p(30)).iclass == InstructionClass::kLpm);
  }
  SUBCASE("AVRxm2 (ATxmega32D4): MOVW/SPM/SPM Z+, no RMW/EIND; ELPM/EICALL missing per Appendix A") {
    // avr-as accepts elpm/eijmp/eicall/des for atxmega32d4 but is too permissive
    // there, so Appendix A Table 7-5 ("ATxmega32D4: missing LAC, LAT, LAS, XCH,
    // ELPM, EIJMP, EICALL") and doc8135 govern here.
    CHECK(Dec<kAVRXMEGA2>(as::movw(24, 26)).iclass == InstructionClass::kMovw);
    CHECK(Dec<kAVRXMEGA2>(as::spm()).iclass == InstructionClass::kSpm);
    CHECK(Dec<kAVRXMEGA2>(as::spm_zp()).iclass == InstructionClass::kSpm);
    RequireIllegal<kAVRXMEGA2>(as::xch(26));   // no RMW
    RequireIllegal<kAVRXMEGA2>(as::eijmp());   // <=64 kB: no EIND
    RequireIllegal<kAVRXMEGA2>(as::eicall());
    RequireIllegal<kAVRXMEGA2>(as::elpm(31));  // <=64 kB: no ELPM
  }
  SUBCASE("AVRxm6AU/7 (ATxmega256A3U/128A1U): RMW, DES, EIND, SPM Z+") {
    // avr-as verified on atxmega256a3u / atxmega128a1u: des/eijmp/eicall/spm z+/elpm accepted
    CHECK(Dec<kAVRXMEGA6AU>(as::xch(26)).iclass == InstructionClass::kRmw);
    CHECK(Dec<kAVRXMEGA6AU>(as::des(5)).iclass == InstructionClass::kDes);
    CHECK(Dec<kAVRXMEGA6AU>(as::eijmp()).iclass == InstructionClass::kIjmp);
    CHECK(Dec<kAVRXMEGA6AU>(as::eicall()).iclass == InstructionClass::kIcall);
    CHECK(Dec<kAVRXMEGA6AU>(as::spm_zp()).iclass == InstructionClass::kSpm);
    CHECK(Dec<kAVRXMEGA7>(as::lat(29)).iclass == InstructionClass::kRmw);
    CHECK(Dec<kAVRXMEGA7>(as::des(5)).iclass == InstructionClass::kDes);
    CHECK(Dec<kAVRXMEGA7>(as::eicall()).iclass == InstructionClass::kIcall);
  }
  SUBCASE("AVRxt (AVR128DA): ELPM + SPM + SPM Z+, no DES/RMW/EIND") {
    // Appendix A: AVR128DA28/32/48/64 missing only EIJMP/EICALL; DS40002183 lists
    // SPM (16x) and ELPM but no DES/XCH/LAS/LAC/LAT. (avr-as has no avr128da target.)
    CHECK(Dec<kAVRXT>(as::elpm_p(30)).iclass == InstructionClass::kLpm);
    CHECK(Dec<kAVRXT>(as::spm()).iclass == InstructionClass::kSpm);
    CHECK(Dec<kAVRXT>(as::spm_zp()).iclass == InstructionClass::kSpm);
    RequireIllegal<kAVRXT>(as::des(5));
    RequireIllegal<kAVRXT>(as::xch(26));
    RequireIllegal<kAVRXT>(as::eijmp());
    RequireIllegal<kAVRXT>(as::eicall());
  }
  SUBCASE("AVRxt3 (ATmega4809): no SPM at all (NVM controller), no ELPM, no EIND") {
    // Appendix A: "ATmega4809  AVRxt  missing ELPM, SPM, SPM Z+, EIJMP, EICALL".
    // (avr-as has no atmega4809 target; Appendix A governs.)
    CHECK(Dec<kAVRXT3>(as::movw(24, 26)).iclass == InstructionClass::kMovw);
    CHECK(Dec<kAVRXT3>(as::jmp(0x91A)[0]).iclass == InstructionClass::kJmp32);
    RequireIllegal<kAVRXT3>(as::spm());
    RequireIllegal<kAVRXT3>(as::spm_zp());
    RequireIllegal<kAVRXT3>(extra::elpm_r0());
    RequireIllegal<kAVRXT3>(as::eijmp());
    RequireIllegal<kAVRXT3>(as::eicall());
  }
}

// ---------------------------------------------------------------------------
// Reserved / unassigned encodings outside the groups covered above
// ---------------------------------------------------------------------------
TEST_CASE("Decoder: reserved and unassigned words") {
  // 0x0001..0x00FF beyond NOP: bits 9:8 = 00, unassigned (MOVW is 0x01xx, MULS 0x02xx)
  RequireIllegal<kAVR5>(0x0001);
  RequireIllegal<kAVR5>(0x0002);
  RequireIllegal<kAVR5>(0x0003);
  // Unary group selector 4 is unassigned (0x9404/0x9504 tested in the unary case)
  RequireIllegal<kAVR5>(0x9504);
  // IJMP/EIJMP/ICALL/EICALL (selector 9) require bits 7:5 = 000; 0x9429/0x9529
  // have 001, 0x9449/0x9549 have 010 and 0x9489/0x9589 have 100 -> unassigned.
  // The 0x9489-style gap was found by mutation-testing the decoder.
  RequireIllegal<kAVR5>(0x9429);
  RequireIllegal<kAVR5>(0x9529);
  RequireIllegal<kAVR5>(0x9449);
  RequireIllegal<kAVR5>(0x9549);
  RequireIllegal<kAVR5>(0x9489);
  RequireIllegal<kAVR5>(0x9589);
  // Special-word group (0x95x8 with bit 8 set) only defines the nine documented words
  RequireIllegal<kAVR5>(0x9528);
  RequireIllegal<kAVR5>(0x9538);
  RequireIllegal<kAVR5>(0x9568);  // b7:4 = 0110 — not RET/RETI/SLEEP/BREAK/WDR/LPM/ELPM/SPM
  // DES requires bits 11:8 = 0100; 0x955B has 0101 -> unassigned
  RequireIllegal<kAVRXMEGA6AU>(0x955B);
  // BST/BLD/SBRC/SBRS: bit 3 set is reserved ("0bbb" in the diagrams)
  RequireIllegal<kAVR5>(0xF80C);
  RequireIllegal<kAVR5>(0xFA1A);
  RequireIllegal<kAVR5>(0xFD0B);
  RequireIllegal<kAVR5>(0xFF1B);
}

// ============================================================================
// BUG-2 (fixed): the decoder used to accept register encodings R0..R15 on
// AVRrc; DecodeCombinatorial now gates them to illegal. ATtiny10 has 16
// general purpose registers (R16..R31; manual Table 5-1 and the ATtiny4/5/9/10
// datasheet), and avr-as rejects EVERY instruction below for -mmcu=attiny10,
// so those encodings are not valid AVRrc instructions. Without the gate the
// register file silently aliases R0..R15 onto R16..R31 (PhysicalIndex masks
// with 0x0F) and an emulator would execute the wrong registers.
// Note: "lds r0,..." forms are deliberately NOT listed — on AVRrc the two-word
// group (0x9000/0x9200) does not exist at all (the decoder rejects it, see the
// LDS/STS gating test), and the one-word LDS16/STS16 encodings always use
// R16..R31 (e.g. LDS16 R16,0x80 is 0xA000), so no R0..R15 encoding exists
// there either.
// ============================================================================
TEST_CASE("Decoder: AVRrc has no R0..R15 — those encodings are illegal (BUG-2 fixed)") {
  struct Ref { uint16_t word; std::string_view src; };
  // Every word was rejected by avr-as -mmcu=attiny10 (verified).
  static constexpr Ref kRefs[] = {
      {as::add(0, 1), "add r0,r1"},        // 0x0C01
      {as::mov(0, 1), "mov r0,r1"},        // 0x2C01
      {as::cpse(0, 1), "cpse r0,r1"},      // 0x1001
      {as::com(0), "com r0"},              // 0x9400
      {as::inc(0), "inc r0"},              // 0x9403
      {as::push(0), "push r0"},            // 0x920F
      {as::pop(0), "pop r0"},              // 0x900F
      {as::in(0, 0x18), "in r0,0x18"},     // 0xB208
      {as::out(0x18, 0), "out 0x18,r0"},   // 0xBA08
      {as::sbrc(0, 0), "sbrc r0,0"},       // 0xFC00
      {as::sbrs(0, 7), "sbrs r0,7"},       // 0xFE07
      {as::bst(1, 2), "bst r1,2"},         // 0xFA12
      {as::bld(0, 4), "bld r0,4"},         // 0xF804
      {as::ld_y(0), "ld r0,y"},            // 0x8008
      {as::ld_x(0), "ld r0,x"},            // 0x900C
      {as::st_x(0), "st x,r0"},            // 0x920C
  };
  for (const Ref& r : kRefs) {
    CAPTURE(r.word);
    CAPTURE(r.src);
    RequireIllegal<kAVRRC>(r.word);
  }
}

// ---------------------------------------------------------------------------
// Exhaustive sweep: invariants over the whole opcode space
// ---------------------------------------------------------------------------
template <CoreConfig C>
std::string SweepCore() {
  std::string errors;
  for (uint32_t w = 0; w <= 0xFFFF; ++w) {
    const uint16_t word = static_cast<uint16_t>(w);
    const DecodedInstruction d = Dec<C>(word);

    // Invariant 1: illegal flag mirrors the class
    if (d.illegal != (d.iclass == InstructionClass::kIllegal)) {
      errors += "illegal flag mismatch\n";
    }
    // Invariant 2: disassembly always produces text, never "UNKNOWN"
    const std::string text = d.Disassemble(word, 0);
    if (text.empty() || text == "UNKNOWN") {
      errors += "empty/UNKNOWN disassembly\n";
    }
    if (d.illegal && !text.starts_with("ILLEGAL")) {
      errors += "illegal word not printed as ILLEGAL\n";
    }
    // Invariant 3: register fields stay inside the register file
    auto CheckReg = [&](uint8_t r) {
      if (r > 31) errors += "register out of range\n";
    };
    switch (d.iclass) {
      case InstructionClass::kAluReg:
      case InstructionClass::kMov:
      case InstructionClass::kCpse:
        CheckReg(d.rd_addr);
        CheckReg(d.rr_addr);
        break;
      case InstructionClass::kAluImm:
      case InstructionClass::kLdi:
        if (d.rd_addr < 16) errors += "R16..R31 instruction below R16\n";
        break;
      case InstructionClass::kMul:
        CheckReg(d.rd_addr);
        CheckReg(d.rr_addr);
        // MULS: 16 <= d,r <= 31 (manual 6.78); MULSU/FMUL*: 16 <= d,r <= 23
        // (6.79/6.55-6.57); MUL (unsigned): any R0..R31 (6.77).
        if (d.alu_op == AluOperation::kMulS) {
          if (d.rd_addr < 16 || d.rr_addr < 16) errors += "MULS register below R16\n";
        } else if (d.alu_op != AluOperation::kMulU) {
          if (d.rd_addr < 16 || d.rd_addr > 23 || d.rr_addr < 16 || d.rr_addr > 23) {
            errors += "MULSU/FMUL* register outside R16..R23\n";
          }
        }
        break;
      case InstructionClass::kMovw:
        if (d.pair_addr > 15 || d.rr_addr > 15) errors += "MOVW pair out of range\n";
        break;
      case InstructionClass::kAdiwSbiw:
        if (d.pair_addr < 12 || d.pair_addr > 15) errors += "ADIW/SBIW pair out of range\n";
        break;
      case InstructionClass::kLdSt:
        if (d.ptr_sel == PtrReg::kNone) errors += "LD/ST without pointer\n";
        if (d.disp_q > 63) errors += "displacement > 63\n";
        break;
      case InstructionClass::kLdsSts16:
        if (d.rd_addr < 16) errors += "LDS16/STS16 below R16\n";
        break;
      case InstructionClass::kIn:
      case InstructionClass::kOut:
        if (d.io_addr > 63) errors += "I/O address > 0x3F\n";
        break;
      case InstructionClass::kSbiCbi:
      case InstructionClass::kSkipIoBit:
        if (d.io_addr > 31) errors += "I/O bit address > 0x1F\n";
        break;
      case InstructionClass::kSkipRegBit:
        CheckReg(d.rd_addr);
        break;
      case InstructionClass::kBrxx:
        if (d.rel_offset < -64 || d.rel_offset > 63) errors += "branch offset out of range\n";
        break;
      case InstructionClass::kRjmp:
      case InstructionClass::kRcall:
        if (d.rel_offset < -2048 || d.rel_offset > 2047) errors += "relative offset out of range\n";
        break;
      default:
        break;
    }
    // Invariant 4: only the two-word instructions set is_two_word
    const bool two_word = d.iclass == InstructionClass::kJmp32 ||
                          d.iclass == InstructionClass::kCall32 ||
                          d.iclass == InstructionClass::kLdsSts32;
    if (d.is_two_word != two_word) {
      errors += "is_two_word mismatch\n";
    }
  }
  return errors;
}

TEST_CASE("Decoder: exhaustive sweep of all 65536 words") {
  const std::string e5 = SweepCore<CoreConfig{SubVariant::kAVR5}>();
  CAPTURE(e5);
  CHECK(e5.empty());

  const std::string e1 = SweepCore<CoreConfig{SubVariant::kAVR1}>();
  CAPTURE(e1);
  CHECK(e1.empty());

  const std::string errc = SweepCore<CoreConfig{SubVariant::kAVRRC}>();
  CAPTURE(errc);
  CHECK(errc.empty());

  const std::string exm = SweepCore<CoreConfig{SubVariant::kAVRXMEGA6AU}>();
  CAPTURE(exm);
  CHECK(exm.empty());
}

}  // namespace