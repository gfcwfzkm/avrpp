// Unit tests for the ALU (include/core/avr_alu.hpp).
//
// Every expected result and SREG flag formula below is taken from the AVR Instruction
// Set Manual (Microchip DS40002198), section 6.x.2 "Status Register (SREG) and Boolean
// Formula" of the respective instruction. The manual marks each flag as:
//   (⇔)  updated by the operation
//   (–)  left unchanged
// The reference model below therefore copies "unchanged" flags from the old SREG,
// exactly like the manual describes.
//
// The ALU is tested through its ports only, the way the CPU uses it: fill an AluPorts,
// call Alu::EvalComb(), inspect res8_o / res16_o / sreg_o.
//
// Note on the manual's flag tables: the "not" symbol (¬) does not survive PDF text
// extraction, so negated operands below follow the manual's prose ("set if there was a
// borrow ...", "carry from the MSB", etc.) and the standard AVR semantics.
#include <doctest/doctest.h>

#include <cstdint>
#include <string>

// Alu::EvalComb() is private (implicit: the class has no access specifiers) and the
// source must not be modified. The test therefore includes the ALU header with
// `class` replaced by `struct`, which makes the members public. avr_config.hpp is
// included normally beforehand so the standard headers it pulls in are unaffected.
#include "core/avr_config.hpp"
#define class struct
#include "core/avr_alu.hpp"
#undef class

namespace {

using avrpp::Alu;
using avrpp::AluOperation;
using avrpp::AluPorts;

// ---------------------------------------------------------------------------
// ALU port harness
// ---------------------------------------------------------------------------

struct AluOut {
  uint8_t res8;
  uint16_t res16;
  uint8_t sreg;
};

AluOut RunAlu(AluOperation op, uint8_t rd, uint8_t rr, uint16_t pair = 0, uint8_t imm = 0, uint8_t sreg = 0) {
  AluPorts p{};
  p.op = op;
  p.rd_val_i = rd;
  p.rr_val_i = rr;
  p.pair_val_i = pair;
  p.imm6_i = imm;
  p.sreg_i = sreg;
  Alu::EvalComb(p);
  return {p.res8_o, p.res16_o, p.sreg_o};
}

// ---------------------------------------------------------------------------
// Reference model, written from the manual's boolean formulas
// ---------------------------------------------------------------------------

namespace manual {

constexpr bool B(uint8_t x, unsigned i) noexcept { return ((x >> i) & 1U) != 0U; }
constexpr bool B(uint16_t x, unsigned i) noexcept { return ((x >> i) & 1U) != 0U; }

// Single SREG flag bits, for building expected flag sets in the golden vectors.
constexpr uint8_t C(bool set) noexcept { return set ? 1U : 0U; }
constexpr uint8_t Z(bool set) noexcept { return set ? (1U << 1) : 0U; }
constexpr uint8_t N(bool set) noexcept { return set ? (1U << 2) : 0U; }
constexpr uint8_t V(bool set) noexcept { return set ? (1U << 3) : 0U; }
constexpr uint8_t S(bool set) noexcept { return set ? (1U << 4) : 0U; }
constexpr uint8_t H(bool set) noexcept { return set ? (1U << 5) : 0U; }
constexpr uint8_t T(bool set) noexcept { return set ? (1U << 6) : 0U; }
constexpr uint8_t I(bool set) noexcept { return set ? (1U << 7) : 0U; }


// Build the new SREG: the updated flags (H,S,V,N,Z,C) come from the formula results,
// every bit in preserved_mask is copied from the old SREG (I and T always are).
constexpr uint8_t MakeSreg(uint8_t old_sreg, uint8_t preserved_mask, bool h, bool s, bool v, bool n, bool z, bool c) noexcept {
  uint8_t r = old_sreg & preserved_mask;
  r |= h ? (1U << 5) : 0U;  // H
  r |= s ? (1U << 4) : 0U;  // S
  r |= v ? (1U << 3) : 0U;  // V
  r |= n ? (1U << 2) : 0U;  // N
  r |= z ? (1U << 1) : 0U;  // Z
  r |= c ? 1U : 0U;         // C
  return r;
}

struct Ref8 {
  uint8_t res;
  uint8_t sreg;
};
struct Ref16 {
  uint16_t res;
  uint8_t sreg;
};

// ADD (6.2) / ADC (6.1): Rd ← Rd + Rr (+C for ADC).
// H,S,V,N,Z,C updated; I,T unchanged.
constexpr Ref8 Add(uint8_t old_sreg, uint8_t rd, uint8_t rr, bool cin) noexcept {
  const uint8_t r = static_cast<uint8_t>(rd + rr + (cin ? 1U : 0U));
  const bool h = (B(rd, 3) && B(rr, 3)) || (B(rr, 3) && !B(r, 3)) || (!B(r, 3) && B(rd, 3));
  const bool v = (B(rd, 7) && B(rr, 7) && !B(r, 7)) || (!B(rd, 7) && !B(rr, 7) && B(r, 7));
  const bool n = B(r, 7);
  const bool z = (r == 0);
  const bool c = (B(rd, 7) && B(rr, 7)) || (B(rr, 7) && !B(r, 7)) || (!B(r, 7) && B(rd, 7));
  return {r, MakeSreg(old_sreg, 0xC0, h, n ^ v, v, n, z, c)};
}

// SUB / SBC / CP / CPC: Rd ← Rd - Rr - C (CP/CPC do not write Rd).
// H,S,V,N,Z,C updated; I,T unchanged.
// keep_old_z: for SBC/CPC the manual keeps the previous Z when the result is zero
// ("The previous value remains unchanged when the result is zero; cleared otherwise").
constexpr Ref8 Sub(uint8_t old_sreg, uint8_t rd, uint8_t rr, bool cin, bool keep_old_z) noexcept {
  const uint8_t r = static_cast<uint8_t>(rd - rr - (cin ? 1U : 0U));
  const bool h = (!B(rd, 3) && B(rr, 3)) || (B(rr, 3) && B(r, 3)) || (B(r, 3) && !B(rd, 3));
  const bool v = (B(rd, 7) && !B(rr, 7) && !B(r, 7)) || (!B(rd, 7) && B(rr, 7) && B(r, 7));
  const bool n = B(r, 7);
  const bool z = (r == 0) && (!keep_old_z || B(old_sreg, 1));
  const bool c = (!B(rd, 7) && B(rr, 7)) || (B(rr, 7) && B(r, 7)) || (B(r, 7) && !B(rd, 7));
  return {r, MakeSreg(old_sreg, 0xC0, h, n ^ v, v, n, z, c)};
}

// AND (6.4) / OR / EOR: V cleared; N,Z,S updated; H,C,I,T unchanged.
constexpr Ref8 Logic(uint8_t old_sreg, uint8_t res) noexcept {
  const bool n = B(res, 7);
  const bool z = (res == 0);
  return {res, MakeSreg(old_sreg, 0xE1, false, n, false, n, z, false)};
}

// COM: V cleared, C set; N,Z,S updated; H,I,T unchanged.
constexpr Ref8 Com(uint8_t old_sreg, uint8_t res) noexcept {
  const bool n = B(res, 7);
  const bool z = (res == 0);
  return {res, MakeSreg(old_sreg, 0xE0, false, n, false, n, z, true)};
}

// NEG: Rd ← 0 - Rd. H,S,V,N,Z,C updated; I,T unchanged.
// H = R3 ∨ Rd3; V only from 0x80; C = borrow, i.e. set unless Rd == 0.
constexpr Ref8 Neg(uint8_t old_sreg, uint8_t rd) noexcept {
  const uint8_t r = static_cast<uint8_t>(0U - rd);
  const bool h = B(r, 3) || B(rd, 3);
  const bool v = (rd == 0x80);
  const bool n = B(r, 7);
  const bool z = (r == 0);
  const bool c = (rd != 0);
  return {r, MakeSreg(old_sreg, 0xC0, h, n ^ v, v, n, z, c)};
}

// INC / DEC: S,V,N,Z updated; H,C,I,T unchanged.
// V only from 0x7F (INC) resp. 0x80 (DEC).
constexpr Ref8 IncDec(uint8_t old_sreg, uint8_t rd, bool inc) noexcept {
  const uint8_t r = inc ? static_cast<uint8_t>(rd + 1U) : static_cast<uint8_t>(rd - 1U);
  const bool v = inc ? (rd == 0x7F) : (rd == 0x80);
  const bool n = B(r, 7);
  const bool z = (r == 0);
  return {r, MakeSreg(old_sreg, 0xE1, false, n ^ v, v, n, z, false)};
}

// LSR / ROR / ASR: S,V,N,Z,C updated; H,I,T unchanged.
// LSR shifts in 0, ASR shifts in Rd7, ROR shifts in the OLD carry flag.
// C = Rd0 (bit shifted out); V = N ⊕ C after the shift.
enum class ShiftKind { Lsr, Ror, Asr };
constexpr Ref8 Shift(uint8_t old_sreg, uint8_t rd, ShiftKind kind) noexcept {
  const bool msb = kind == ShiftKind::Lsr ? false
                   : kind == ShiftKind::Asr ? B(rd, 7)
                   : B(old_sreg, 0);  // ROR: the old C flag
  const uint8_t r = static_cast<uint8_t>((msb ? 0x80U : 0U) | (rd >> 1));
  const bool c = B(rd, 0);
  const bool n = B(r, 7);
  const bool v = n ^ c;
  const bool z = (r == 0);
  return {r, MakeSreg(old_sreg, 0xE0, false, n ^ v, v, n, z, c)};
}

// ADIW (6.3) / SBIW: 16-bit pair ± K. S,V,N,Z,C updated; H,I,T unchanged.
// ADIW: V = ¬Rdh7 ∧ R15, C = Rdh7 ∧ ¬R15.  SBIW: V = Rdh7 ∧ ¬R15, C = ¬Rdh7 ∧ R15.
constexpr Ref16 Word(uint8_t old_sreg, uint16_t pair, uint8_t k, bool add) noexcept {
  const uint16_t r = add ? static_cast<uint16_t>(pair + k) : static_cast<uint16_t>(pair - k);
  const bool rdh7 = B(pair, 15);
  const bool r15 = B(r, 15);
  const bool v = add ? (!rdh7 && r15) : (rdh7 && !r15);
  const bool c = add ? (rdh7 && !r15) : (!rdh7 && r15);
  const bool n = r15;
  const bool z = (r == 0);
  return {r, MakeSreg(old_sreg, 0xE0, false, n ^ v, v, n, z, c)};
}

// MUL / MULS / MULSU / FMUL / FMULS / FMULSU: only Z and C updated;
// I,T,H,S,V,N unchanged. Result always in R1:R0 (never Rd).
// C = bit 15 of the product BEFORE the FMUL left shift; Z = final result == 0.
constexpr Ref16 Mul(uint8_t old_sreg, AluOperation op, uint8_t rd, uint8_t rr) noexcept {
  const bool rd_signed = op == AluOperation::kMulS || op == AluOperation::kMulSu ||
                         op == AluOperation::kFMulS || op == AluOperation::kFMulSu;
  const bool rr_signed = op == AluOperation::kMulS || op == AluOperation::kFMulS;
  const bool frac = op == AluOperation::kFMulU || op == AluOperation::kFMulS || op == AluOperation::kFMulSu;

  const int16_t a = rd_signed ? static_cast<int16_t>(static_cast<int8_t>(rd))
                              : static_cast<int16_t>(rd);
  const int16_t b = rr_signed ? static_cast<int16_t>(static_cast<int8_t>(rr))
                              : static_cast<int16_t>(rr);
  const uint16_t raw = static_cast<uint16_t>(static_cast<int32_t>(a) * static_cast<int32_t>(b));
  const bool c = B(raw, 15);
  const uint16_t res = frac ? static_cast<uint16_t>(raw << 1) : raw;
  const bool z = (res == 0);
  return {res, MakeSreg(old_sreg, 0xFC, false, false, false, false, z, c)};
}

}  // namespace manual

// ---------------------------------------------------------------------------
// Failure reporting helpers
// ---------------------------------------------------------------------------

std::string Hex(uint8_t v) {
  static const char digits[] = "0123456789ABCDEF";
  std::string s = "0x";
  s += digits[(v >> 4) & 0xF];
  s += digits[v & 0xF];
  return s;
}
std::string Hex(uint16_t v) {
  static const char digits[] = "0123456789ABCDEF";
  std::string s = "0x";
  s += digits[(v >> 12) & 0xF];
  s += digits[(v >> 8) & 0xF];
  s += digits[(v >> 4) & 0xF];
  s += digits[v & 0xF];
  return s;
}

// Collects mismatches so an exhaustive sweep reports one line instead of 65536.
struct MismatchLog {
  int count = 0;
  std::string first;

  void Note(const std::string& what) {
    if (count == 0) first = what;
    ++count;
  }
};

template <typename Fn>
void ForAllPairs(Fn&& fn) {
  for (uint16_t rd = 0; rd < 256; ++rd) {
    for (uint16_t rr = 0; rr < 256; ++rr) {
      fn(static_cast<uint8_t>(rd), static_cast<uint8_t>(rr));
    }
  }
}

// SREG patterns used for the sweeps: clean, all-ones (every flag set), and the
// individual preserved bits I, T, H, C set on their own.
constexpr uint8_t kSregPatterns[] = {0x00, 0xFF, 0x80, 0x40, 0x20, 0x01};

// ---------------------------------------------------------------------------
// Pass-through instructions (MOV, LDI, SER, and everything that only forwards)
// ---------------------------------------------------------------------------

TEST_CASE("ALU: PassRd leaves Rd and the whole SREG untouched") {
  for (uint8_t sreg : kSregPatterns) {
    for (uint8_t rd : {UINT8_C(0x00), UINT8_C(0xA5), UINT8_C(0xFF)}) {
      const auto got = RunAlu(AluOperation::kPassRd, rd, 0x3C, 0, 0, sreg);
      CAPTURE(rd); CAPTURE(sreg);
      CHECK(got.res8 == rd);
      CHECK(got.sreg == sreg);
    }
  }
}

TEST_CASE("ALU: PassRr (MOV) copies Rr and leaves the SREG untouched") {
  for (uint8_t sreg : kSregPatterns) {
    for (uint8_t rr : {UINT8_C(0x00), UINT8_C(0x5A), UINT8_C(0xFF)}) {
      const auto got = RunAlu(AluOperation::kPassRr, 0x11, rr, 0, 0, sreg);
      CAPTURE(rr); CAPTURE(sreg);
      CHECK(got.res8 == rr);
      CHECK(got.sreg == sreg);
    }
  }
}

TEST_CASE("ALU: PassImm (LDI/SER) loads the immediate and leaves the SREG untouched") {
  // Convention: the ALU has no 8-bit immediate input, so the decoder feeds K
  // through the rr_val_i port. This test pins that convention down.
  for (uint8_t sreg : kSregPatterns) {
    for (uint8_t k : {UINT8_C(0x00), UINT8_C(0xFF), UINT8_C(0xC0)}) {
      const auto got = RunAlu(AluOperation::kPassImm, 0x11, k, 0, 0, sreg);
      CAPTURE(k); CAPTURE(sreg);
      CHECK(got.res8 == k);
      CHECK(got.sreg == sreg);
    }
  }
}

// ---------------------------------------------------------------------------
// Addition: ADD / ADC (manual 6.1, 6.2)
// ---------------------------------------------------------------------------

TEST_CASE("ALU: ADD golden vectors from the manual") {
  // 0xFF + 0x01 = 0x00: carry out (C=1), zero (Z=1), half carry from bit 3 (H=1).
  {
    const auto got = RunAlu(AluOperation::kAdd, 0xFF, 0x01, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0x00);
    CHECK((got.sreg & 0xFF) == (manual::H(1) | manual::Z(1) | manual::C(1)));
  }
  // 0x7F + 0x01 = 0x80: signed overflow (V=1), N=1, no carry, H=1 (bit 3 borrow-free carry).
  {
    const auto got = RunAlu(AluOperation::kAdd, 0x7F, 0x01, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0x80);
    CHECK((got.sreg & 0xFF) == (manual::H(1) | manual::V(1) | manual::N(1)));
  }
  // 0x05 + 0x0A = 0x0F with no flags: nothing set.
  {
    const auto got = RunAlu(AluOperation::kAdd, 0x05, 0x0A, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0x0F);
    CHECK(got.sreg == 0x00);
  }
}

TEST_CASE("ALU: ADC adds the old carry flag (manual 6.1)") {
  // 0x05 + 0x0A + C(=1) = 0x10, H=1 (carry from bit 3: 0x0A has bit3 set, result does not).
  const auto got = RunAlu(AluOperation::kAdc, 0x05, 0x0A, 0, 0, 0x01);
  CAPTURE(got.res8); CAPTURE(got.sreg);
  CHECK(got.res8 == 0x10);
  CHECK((got.sreg & 0xFF) == manual::H(1));

  // ADD must NOT use the carry: same operands, C=1 in SREG, result stays 0x0F.
  const auto no_carry = RunAlu(AluOperation::kAdd, 0x05, 0x0A, 0, 0, 0x01);
  CHECK(no_carry.res8 == 0x0F);
}

TEST_CASE("ALU: ADD/ADC match the manual's formulas for all operand pairs") {
  MismatchLog log;
  for (uint8_t sreg : kSregPatterns) {
    ForAllPairs([&](uint8_t rd, uint8_t rr) {
      const auto got = RunAlu(AluOperation::kAdd, rd, rr, 0, 0, sreg);
      const auto want = manual::Add(sreg, rd, rr, false);
      if (got.res8 != want.res || got.sreg != want.sreg) {
        log.Note("ADD rd=" + Hex(rd) + " rr=" + Hex(rr) + " sreg=" + Hex(sreg) +
                 ": got res=" + Hex(got.res8) + " sreg=" + Hex(got.sreg) +
                 ", want res=" + Hex(want.res) + " sreg=" + Hex(want.sreg));
      }
      // ADC with the carry taken from the old SREG.
      const bool cin = manual::B(sreg, 0);
      const auto got_adc = RunAlu(AluOperation::kAdc, rd, rr, 0, 0, sreg);
      const auto want_adc = manual::Add(sreg, rd, rr, cin);
      if (got_adc.res8 != want_adc.res || got_adc.sreg != want_adc.sreg) {
        log.Note("ADC rd=" + Hex(rd) + " rr=" + Hex(rr) + " sreg=" + Hex(sreg) +
                 ": got res=" + Hex(got_adc.res8) + " sreg=" + Hex(got_adc.sreg) +
                 ", want res=" + Hex(want_adc.res) + " sreg=" + Hex(want_adc.sreg));
      }
    });
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// Subtraction and comparison: SUB / SBC / CP / CPC (manual 6.45 - 6.48)
// ---------------------------------------------------------------------------

TEST_CASE("ALU: SUB golden vectors from the manual") {
  // 0x05 - 0x0A: borrow (C=1), N=1, H=1 (borrow from bit 3), S=1.
  {
    const auto got = RunAlu(AluOperation::kSub, 0x05, 0x0A, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0xFB);
    CHECK((got.sreg & 0xFF) == (manual::H(1) | manual::S(1) | manual::N(1) | manual::C(1)));
  }
  // 0x80 - 0x01 = 0x7F: signed overflow (V=1), N=0, S=1, H=1 (borrow from bit 3).
  {
    const auto got = RunAlu(AluOperation::kSub, 0x80, 0x01, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0x7F);
    CHECK((got.sreg & 0xFF) == (manual::H(1) | manual::S(1) | manual::V(1)));
  }
}

TEST_CASE("ALU: CP/CPC do not write Rd, they only update flags") {
  const auto got = RunAlu(AluOperation::kCp, 0x07, 0x07, 0, 0, 0x00);
  CAPTURE(got.res8); CAPTURE(got.sreg);
  CHECK(got.res8 == 0x07);  // Rd unchanged
  CHECK((got.sreg & 0xFF) == manual::Z(1));

  // 0x07 - 0x08 borrows: H=1, S=1, N=1, C=1, Z=0.
  const auto ne = RunAlu(AluOperation::kCp, 0x07, 0x08, 0, 0, 0x00);
  CHECK(ne.res8 == 0x07);
  CHECK((ne.sreg & 0xFF) == (manual::H(1) | manual::S(1) | manual::N(1) | manual::C(1)));
}

TEST_CASE("ALU: the Z quirk of SBC/CPC keeps the old Z when the result is zero") {
  // Manual: "The previous value remains unchanged when the result is zero;
  // cleared otherwise."  0x10 - 0x0F - C(1) = 0, with H=1 (borrow from bit 3).
  // Old Z = 0  ->  Z stays 0.
  {
    const auto got = RunAlu(AluOperation::kSbc, 0x10, 0x0F, 0, 0, 0x01);  // C=1
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x00);
    CHECK(manual::B(got.sreg, 1) == false);  // Z preserved as 0
    CHECK(manual::B(got.sreg, 5) == true);   // H=1 (borrow from bit 3)
  }
  // Old Z = 1  ->  Z stays 1.
  {
    const auto got = RunAlu(AluOperation::kSbc, 0x10, 0x0F, 0, 0, 0x03);  // Z|C
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x00);
    CHECK(manual::B(got.sreg, 1) == true);
  }
  // Result non-zero -> Z cleared even if it was set before.
  {
    const auto got = RunAlu(AluOperation::kSbc, 0x11, 0x0F, 0, 0, 0x03);
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x01);
    CHECK(manual::B(got.sreg, 1) == false);
  }
  // CPC behaves the same but does not write Rd.
  {
    const auto got = RunAlu(AluOperation::kCpc, 0x10, 0x0F, 0, 0, 0x01);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0x10);  // Rd unchanged
    CHECK(manual::B(got.sreg, 1) == false);
  }
  // SUB/CP do NOT have the quirk: equal operands set Z regardless of old Z.
  {
    const auto got = RunAlu(AluOperation::kCp, 0x07, 0x07, 0, 0, 0x00);
    CHECK(manual::B(got.sreg, 1) == true);
    const auto sub = RunAlu(AluOperation::kSub, 0x07, 0x07, 0, 0, 0x00);
    CHECK(sub.res8 == 0x00);
    CHECK(manual::B(sub.sreg, 1) == true);
  }
}

TEST_CASE("ALU: SUB/SBC/CP/CPC match the manual's formulas for all operand pairs") {
  MismatchLog log;
  for (uint8_t sreg : kSregPatterns) {
    const bool cin = manual::B(sreg, 0);
    ForAllPairs([&](uint8_t rd, uint8_t rr) {
      struct Op { AluOperation op; bool use_c; bool keep_z; bool write; };
      const Op ops[] = {
          {AluOperation::kSub, false, false, true},
          {AluOperation::kSbc, cin, true, true},
          {AluOperation::kCp, false, false, false},
          {AluOperation::kCpc, cin, true, false},
      };
      for (const auto& o : ops) {
        const auto got = RunAlu(o.op, rd, rr, 0, 0, sreg);
        const auto want = manual::Sub(sreg, rd, rr, o.use_c, o.keep_z);
        const uint8_t want_res = o.write ? want.res : rd;  // CP/CPC keep Rd
        if (got.res8 != want_res || got.sreg != want.sreg) {
          log.Note(std::to_string(static_cast<int>(o.op)) + " rd=" + Hex(rd) + " rr=" + Hex(rr) +
                   " sreg=" + Hex(sreg) + ": got res=" + Hex(got.res8) + " sreg=" + Hex(got.sreg) +
                   ", want res=" + Hex(want_res) + " sreg=" + Hex(want.sreg));
        }
      }
    });
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// Logic: AND / OR / EOR (manual 6.4 - 6.6, 6.14 - 6.16)
// ---------------------------------------------------------------------------

TEST_CASE("ALU: AND/OR/EOR clear V but leave H and C untouched") {
  // AND 0xF0 & 0x3C = 0x30: V=0, N=0, Z=0; H and C preserved from the old SREG.
  {
    const auto got = RunAlu(AluOperation::kAnd, 0xF0, 0x3C, 0, 0, 0xFF);  // all flags set before
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x30);
    CHECK(manual::B(got.sreg, 3) == false);  // V cleared
    CHECK(manual::B(got.sreg, 5) == true);   // H unchanged
    CHECK(manual::B(got.sreg, 0) == true);   // C unchanged
    CHECK(manual::B(got.sreg, 7) == true);   // I unchanged
    CHECK(manual::B(got.sreg, 6) == true);   // T unchanged
  }
  // EOR 0x55 ^ 0x55 = 0x00: Z=1, V=0, H and C preserved.
  {
    const auto got = RunAlu(AluOperation::kEor, 0x55, 0x55, 0, 0, 0x21);  // H|C set before
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x00);
    CHECK((got.sreg & 0xFF) == (manual::Z(1) | manual::H(1) | manual::C(1)));
  }
  // OR 0xF0 | 0x0F = 0xFF: N=1, Z=0, V=0, S=N⊕V=1; H and C preserved.
  {
    const auto got = RunAlu(AluOperation::kOr, 0xF0, 0x0F, 0, 0, 0x00);
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0xFF);
    CHECK((got.sreg & 0xFF) == (manual::S(1) | manual::N(1)));
  }
}

TEST_CASE("ALU: AND/OR/EOR match the manual for all operand pairs") {
  MismatchLog log;
  for (uint8_t sreg : kSregPatterns) {
    ForAllPairs([&](uint8_t rd, uint8_t rr) {
      struct Op { AluOperation op; uint8_t res; };
      const Op ops[] = {
          {AluOperation::kAnd, static_cast<uint8_t>(rd & rr)},
          {AluOperation::kOr, static_cast<uint8_t>(rd | rr)},
          {AluOperation::kEor, static_cast<uint8_t>(rd ^ rr)},
      };
      for (const auto& o : ops) {
        const auto got = RunAlu(o.op, rd, rr, 0, 0, sreg);
        const auto want = manual::Logic(sreg, o.res);
        if (got.res8 != want.res || got.sreg != want.sreg) {
          log.Note(std::to_string(static_cast<int>(o.op)) + " rd=" + Hex(rd) + " rr=" + Hex(rr) +
                   " sreg=" + Hex(sreg) + ": got res=" + Hex(got.res8) + " sreg=" + Hex(got.sreg) +
                   ", want res=" + Hex(want.res) + " sreg=" + Hex(want.sreg));
        }
      }
    });
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// COM / NEG
// ---------------------------------------------------------------------------

TEST_CASE("ALU: COM inverts Rd, sets C, clears V, keeps H") {
  // COM 0x00 = 0xFF: C=1, N=1, Z=0, V=0; H preserved.
  {
    const auto got = RunAlu(AluOperation::kCom, 0x00, 0, 0, 0, 0x20);  // H set before
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0xFF);
    CHECK((got.sreg & 0xFF) == (manual::H(1) | manual::S(1) | manual::N(1) | manual::C(1)));
  }
  // COM 0xFF = 0x00: Z=1, N=0, C=1.
  {
    const auto got = RunAlu(AluOperation::kCom, 0xFF, 0, 0, 0, 0x00);
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x00);
    CHECK((got.sreg & 0xFF) == (manual::Z(1) | manual::C(1)));
  }
}

TEST_CASE("ALU: NEG golden vectors from the manual") {
  // NEG 0x05 = 0xFB: H=1 (R3|Rd3), N=1, C=1 (borrow), V=0, S=1.
  {
    const auto got = RunAlu(AluOperation::kNeg, 0x05, 0, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0xFB);
    CHECK((got.sreg & 0xFF) == (manual::H(1) | manual::S(1) | manual::N(1) | manual::C(1)));
  }
  // NEG 0x80 = 0x80: the only overflow case (V=1), C=1, N=1, S=0.
  {
    const auto got = RunAlu(AluOperation::kNeg, 0x80, 0, 0, 0, 0x00);
    CAPTURE(got.res8); CAPTURE(got.sreg);
    CHECK(got.res8 == 0x80);
    CHECK((got.sreg & 0xFF) == (manual::V(1) | manual::N(1) | manual::C(1)));
  }
  // NEG 0x00 = 0x00: Z=1, C=0 (no borrow), everything else clear.
  {
    const auto got = RunAlu(AluOperation::kNeg, 0x00, 0, 0, 0, 0x00);
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x00);
    CHECK((got.sreg & 0xFF) == manual::Z(1));
  }
}

TEST_CASE("ALU: NEG matches the manual for all operand values") {
  MismatchLog log;
  for (uint8_t sreg : kSregPatterns) {
    ForAllPairs([&](uint8_t rd, uint8_t) {
      const auto got = RunAlu(AluOperation::kNeg, rd, 0, 0, 0, sreg);
      const auto want = manual::Neg(sreg, rd);
      if (got.res8 != want.res || got.sreg != want.sreg) {
        log.Note("NEG rd=" + Hex(rd) + " sreg=" + Hex(sreg) +
                 ": got res=" + Hex(got.res8) + " sreg=" + Hex(got.sreg) +
                 ", want res=" + Hex(want.res) + " sreg=" + Hex(want.sreg));
      }
    });
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// INC / DEC
// ---------------------------------------------------------------------------

TEST_CASE("ALU: INC/DEC golden vectors and flag preservation") {
  // INC 0x7F = 0x80: V=1, N=1; H and C must keep their old values.
  {
    const auto got = RunAlu(AluOperation::kInc, 0x7F, 0, 0, 0, 0x21);  // H|C set before
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0x80);
    CHECK(manual::B(got.sreg, 3) == true);   // V
    CHECK(manual::B(got.sreg, 2) == true);   // N
    CHECK(manual::B(got.sreg, 5) == true);   // H unchanged
    CHECK(manual::B(got.sreg, 0) == true);   // C unchanged
  }
  // DEC 0x00 = 0xFF: N=1, V=0; H and C unchanged.
  {
    const auto got = RunAlu(AluOperation::kDec, 0x00, 0, 0, 0, 0x21);
    CAPTURE(got.sreg);
    CHECK(got.res8 == 0xFF);
    CHECK(manual::B(got.sreg, 3) == false);  // V
    CHECK(manual::B(got.sreg, 2) == true);   // N
    CHECK(manual::B(got.sreg, 5) == true);   // H unchanged
    CHECK(manual::B(got.sreg, 0) == true);   // C unchanged
  }
  // INC 0xFF = 0x00: Z=1, N=0, V=0.
  {
    const auto got = RunAlu(AluOperation::kInc, 0xFF, 0, 0, 0, 0x00);
    CHECK(got.res8 == 0x00);
    CHECK((got.sreg & 0xFF) == manual::Z(1));
  }
}

TEST_CASE("ALU: INC/DEC match the manual for all operand values") {
  MismatchLog log;
  for (uint8_t sreg : kSregPatterns) {
    ForAllPairs([&](uint8_t rd, uint8_t) {
      for (bool inc : {false, true}) {
        const auto op = inc ? AluOperation::kInc : AluOperation::kDec;
        const auto got = RunAlu(op, rd, 0, 0, 0, sreg);
        const auto want = manual::IncDec(sreg, rd, inc);
        if (got.res8 != want.res || got.sreg != want.sreg) {
          log.Note(std::string(inc ? "INC " : "DEC ") + "rd=" + Hex(rd) + " sreg=" + Hex(sreg) +
                   ": got res=" + Hex(got.res8) + " sreg=" + Hex(got.sreg) +
                   ", want res=" + Hex(want.res) + " sreg=" + Hex(want.sreg));
        }
      }
    });
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// Shifts: LSR / ROR / ASR
// ---------------------------------------------------------------------------

TEST_CASE("ALU: LSR shifts in 0 and moves bit 0 to C") {
  // LSR 0x01 = 0x00: C=1, Z=1, N=0, V=N⊕C=1, S=N⊕V=1, H unchanged.
  const auto got = RunAlu(AluOperation::kLsr, 0x01, 0, 0, 0, 0x00);
  CAPTURE(got.res8); CAPTURE(got.sreg);
  CHECK(got.res8 == 0x00);
  CHECK((got.sreg & 0xFF) == (manual::S(1) | manual::V(1) | manual::Z(1) | manual::C(1)));
}

TEST_CASE("ALU: ROR rotates the old carry flag into bit 7") {
  // ROR 0x01 with C=1: bit 7 ← 1, so result is 0x80; C ← Rd0 = 1; N=1; V=N⊕C=0.
  const auto got = RunAlu(AluOperation::kRor, 0x01, 0, 0, 0, 0x01);
  CAPTURE(got.res8); CAPTURE(got.sreg);
  CHECK(got.res8 == 0x80);
  CHECK((got.sreg & 0xFF) == (manual::S(1) | manual::N(1) | manual::C(1)));

  // ROR 0x02 with C=0: result 0x01, C ← Rd0 = 0.
  const auto no_c = RunAlu(AluOperation::kRor, 0x02, 0, 0, 0, 0x00);
  CHECK(no_c.res8 == 0x01);
  CHECK((no_c.sreg & 0xFF) == 0x00);
}

TEST_CASE("ALU: ASR shifts in bit 7 and keeps the sign") {
  // ASR 0x81 = 0xC0: bit 7 ← 1, C ← Rd0 = 1, N=1, V=0, S=1.
  const auto got = RunAlu(AluOperation::kAsr, 0x81, 0, 0, 0, 0x00);
  CAPTURE(got.res8); CAPTURE(got.sreg);
  CHECK(got.res8 == 0xC0);
  CHECK((got.sreg & 0xFF) == (manual::S(1) | manual::N(1) | manual::C(1)));
}

TEST_CASE("ALU: LSR/ROR/ASR match the manual for all operand values and old carries") {
  MismatchLog log;
  for (uint8_t sreg : kSregPatterns) {
    ForAllPairs([&](uint8_t rd, uint8_t) {
      struct Op { AluOperation op; manual::ShiftKind kind; };
      const Op ops[] = {
          {AluOperation::kLsr, manual::ShiftKind::Lsr},
          {AluOperation::kRor, manual::ShiftKind::Ror},
          {AluOperation::kAsr, manual::ShiftKind::Asr},
      };
      for (const auto& o : ops) {
        const auto got = RunAlu(o.op, rd, 0, 0, 0, sreg);
        const auto want = manual::Shift(sreg, rd, o.kind);
        if (got.res8 != want.res || got.sreg != want.sreg) {
          log.Note(std::to_string(static_cast<int>(o.op)) + " rd=" + Hex(rd) + " sreg=" + Hex(sreg) +
                   ": got res=" + Hex(got.res8) + " sreg=" + Hex(got.sreg) +
                   ", want res=" + Hex(want.res) + " sreg=" + Hex(want.sreg));
        }
      }
    });
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// SWAP
// ---------------------------------------------------------------------------

TEST_CASE("ALU: SWAP exchanges the nibbles and touches no flags") {
  for (uint8_t sreg : kSregPatterns) {
    for (uint8_t rd : {UINT8_C(0x12), UINT8_C(0xF0), UINT8_C(0xA5), UINT8_C(0x00)}) {
      const auto got = RunAlu(AluOperation::kSwap, rd, 0, 0, 0, sreg);
      CAPTURE(rd); CAPTURE(sreg);
      CHECK(got.res8 == static_cast<uint8_t>((rd << 4) | (rd >> 4)));
      CHECK(got.sreg == sreg);
    }
  }
}

// ---------------------------------------------------------------------------
// ADIW / SBIW (manual 6.3, 6.30)
// ---------------------------------------------------------------------------

TEST_CASE("ALU: ADIW golden vectors from the manual") {
  // ADIW 0x7FFF, 1 = 0x8000: signed overflow V=1, N=1, no carry, S=0.
  {
    const auto got = RunAlu(AluOperation::kAdiw, 0, 0, 0x7FFF, 1, 0x00);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x8000);
    CHECK((got.sreg & 0xFF) == (manual::V(1) | manual::N(1)));
  }
  // ADIW 0xFFC1, 63 = 0x10000 -> 0x0000: carry out C=1, Z=1, V=0.
  {
    const auto got = RunAlu(AluOperation::kAdiw, 0, 0, 0xFFC1, 63, 0x00);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x0000);
    CHECK((got.sreg & 0xFF) == (manual::Z(1) | manual::C(1)));
  }
  // ADIW 0x1234, 0x0F = 0x1243: no flags, H preserved.
  {
    const auto got = RunAlu(AluOperation::kAdiw, 0, 0, 0x1234, 0x0F, 0x20);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x1243);
    CHECK((got.sreg & 0xFF) == manual::H(1));  // only H survives, everything else clears
  }
}

TEST_CASE("ALU: SBIW golden vectors from the manual") {
  // SBIW 0x0001, 2 = 0xFFFF: borrow C=1, N=1, S=1, V=0.
  {
    const auto got = RunAlu(AluOperation::kSbiw, 0, 0, 0x0001, 2, 0x00);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0xFFFF);
    CHECK((got.sreg & 0xFF) == (manual::S(1) | manual::N(1) | manual::C(1)));
  }
  // SBIW 0x8000, 1 = 0x7FFF: signed overflow V=1, S=1, no carry.
  {
    const auto got = RunAlu(AluOperation::kSbiw, 0, 0, 0x8000, 1, 0x00);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x7FFF);
    CHECK((got.sreg & 0xFF) == (manual::S(1) | manual::V(1)));
  }
}

TEST_CASE("ALU: ADIW/SBIW match the manual around the 16-bit boundaries") {
  MismatchLog log;
  const uint16_t pairs[] = {0x0000, 0x0001, 0x7FFE, 0x7FFF, 0x8000, 0x8001,
                            0xFFC0, 0xFFC1, 0xFFFE, 0xFFFF, 0x1234, 0xABCD};
  for (uint8_t sreg : kSregPatterns) {
    for (uint16_t pair : pairs) {
      for (uint8_t k = 0; k <= 63; ++k) {
        const auto got_add = RunAlu(AluOperation::kAdiw, 0, 0, pair, k, sreg);
        const auto want_add = manual::Word(sreg, pair, k, true);
        if (got_add.res16 != want_add.res || got_add.sreg != want_add.sreg) {
          log.Note("ADIW pair=" + Hex(pair) + " K=" + std::to_string(k) + " sreg=" + Hex(sreg) +
                   ": got res=" + Hex(got_add.res16) + " sreg=" + Hex(got_add.sreg) +
                   ", want res=" + Hex(want_add.res) + " sreg=" + Hex(want_add.sreg));
        }
        const auto got_sub = RunAlu(AluOperation::kSbiw, 0, 0, pair, k, sreg);
        const auto want_sub = manual::Word(sreg, pair, k, false);
        if (got_sub.res16 != want_sub.res || got_sub.sreg != want_sub.sreg) {
          log.Note("SBIW pair=" + Hex(pair) + " K=" + std::to_string(k) + " sreg=" + Hex(sreg) +
                   ": got res=" + Hex(got_sub.res16) + " sreg=" + Hex(got_sub.sreg) +
                   ", want res=" + Hex(want_sub.res) + " sreg=" + Hex(want_sub.sreg));
        }
      }
    }
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// Multiplication (manual 6.49 - 6.54): result always in R1:R0, only Z and C updated
// ---------------------------------------------------------------------------

TEST_CASE("ALU: MUL writes the 16-bit product to R1:R0 and updates only Z and C") {
  // MUL 0xFF x 0xFF = 0xFE01: C = bit 15 = 1, Z = 0; H,S,V,N must be preserved.
  {
    const auto got = RunAlu(AluOperation::kMulU, 0xFF, 0xFF);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0xFE01);
    CHECK(got.res8 == 0);  // the product never lands in Rd
    CHECK((got.sreg & 0xFF) == manual::C(1));
  }
  // Same, but with every flag set before: only Z and C may change.
  {
    const auto got = RunAlu(AluOperation::kMulU, 0xFF, 0xFF, 0, 0, 0xFF);
    CAPTURE(got.sreg);
    CHECK(got.res16 == 0xFE01);
    CHECK((got.sreg & 0xFF) == (manual::I(1) | manual::T(1) | manual::H(1) | manual::S(1) |
                                manual::V(1) | manual::N(1) | manual::C(1)));
  }
  // MUL 0x00 x 0x33 = 0x0000: Z=1, C=0.
  {
    const auto got = RunAlu(AluOperation::kMulU, 0x00, 0x33);
    CHECK(got.res16 == 0x0000);
    CHECK((got.sreg & 0xFF) == manual::Z(1));
  }
}

TEST_CASE("ALU: signed multiply golden vectors (MULS, MULSU)") {
  // MULS 0x80 x 0x02 = (-128) x 2 = -256 = 0xFF00: C=1, Z=0.
  {
    const auto got = RunAlu(AluOperation::kMulS, 0x80, 0x02);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0xFF00);
    CHECK((got.sreg & 0xFF) == manual::C(1));
  }
  // MULSU 0x80 x 0xFF = (-128) x 255 = -32640 = 0x8080: C=1, Z=0.
  {
    const auto got = RunAlu(AluOperation::kMulSu, 0x80, 0xFF);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x8080);
    CHECK((got.sreg & 0xFF) == manual::C(1));
  }
}

TEST_CASE("ALU: fractional multiply shifts the product left, C comes from bit 15 before the shift") {
  // FMUL 0xC0 x 0xC0 = 36864 = 0x9000; shifted: 0x2000. C = bit 15 of 0x9000 = 1.
  {
    const auto got = RunAlu(AluOperation::kFMulU, 0xC0, 0xC0);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x2000);
    CHECK((got.sreg & 0xFF) == manual::C(1));
  }
  // FMULS 0x40 x 0x40 = (-64) x (-64) = 4096 = 0x1000; shifted: 0x2000. C = 0.
  {
    const auto got = RunAlu(AluOperation::kFMulS, 0x40, 0x40);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0x2000);
    CHECK((got.sreg & 0xFF) == 0x00);
  }
  // FMULSU 0x80 x 0x40 = (-128) x 64 = -8192 = 0xE000; shifted: 0xC000. C = 1.
  {
    const auto got = RunAlu(AluOperation::kFMulSu, 0x80, 0x40);
    CAPTURE(got.res16); CAPTURE(got.sreg);
    CHECK(got.res16 == 0xC000);
    CHECK((got.sreg & 0xFF) == manual::C(1));
  }
}

TEST_CASE("ALU: all MUL variants match the manual for all operand pairs") {
  MismatchLog log;
  const AluOperation ops[] = {AluOperation::kMulU, AluOperation::kMulS, AluOperation::kMulSu,
                              AluOperation::kFMulU, AluOperation::kFMulS, AluOperation::kFMulSu};
  for (uint8_t sreg : {UINT8_C(0x00), UINT8_C(0xFF)}) {  // clean and all-flags-set
    for (AluOperation op : ops) {
      ForAllPairs([&](uint8_t rd, uint8_t rr) {
        const auto got = RunAlu(op, rd, rr, 0, 0, sreg);
        const auto want = manual::Mul(sreg, op, rd, rr);
        if (got.res16 != want.res || got.sreg != want.sreg) {
          log.Note(std::to_string(static_cast<int>(op)) + " rd=" + Hex(rd) + " rr=" + Hex(rr) +
                   " sreg=" + Hex(sreg) + ": got res16=" + Hex(got.res16) + " sreg=" + Hex(got.sreg) +
                   ", want res16=" + Hex(want.res) + " sreg=" + Hex(want.sreg));
        }
      });
    }
  }
  CAPTURE(log.first);
  CHECK(log.count == 0);
}

// ---------------------------------------------------------------------------
// BST / BLD (manual 6.8, 6.31): only the T bit (resp. one bit of Rd) changes
// ---------------------------------------------------------------------------

TEST_CASE("ALU: BST copies bit b of Rd to T and leaves everything else alone") {
  for (uint8_t b = 0; b < 8; ++b) {
    for (uint8_t rd : {UINT8_C(0x00), UINT8_C(0xFF), UINT8_C(0x94), UINT8_C(0x55)}) {
      for (uint8_t sreg : kSregPatterns) {
        const auto got = RunAlu(AluOperation::kBst, rd, 0, 0, b, sreg);
        CAPTURE(b); CAPTURE(rd); CAPTURE(sreg); CAPTURE(got.res8); CAPTURE(got.sreg);
        CHECK(got.res8 == rd);  // BST must not change Rd
        CHECK(manual::B(got.sreg, 6) == manual::B(rd, b));  // T ← Rd(b)
        CHECK((got.sreg & 0xBF) == (sreg & 0xBF));          // every other flag preserved
      }
    }
  }
}

TEST_CASE("ALU: BLD copies T to bit b of Rd and leaves the whole SREG alone") {
  for (uint8_t b = 0; b < 8; ++b) {
    for (uint8_t rd : {UINT8_C(0x00), UINT8_C(0xFF), UINT8_C(0x94), UINT8_C(0x55)}) {
      for (uint8_t t : {UINT8_C(0x00), UINT8_C(0x40)}) {  // T cleared / set
        const auto got = RunAlu(AluOperation::kBld, rd, 0, 0, b, t);
        CAPTURE(b); CAPTURE(rd); CAPTURE(t); CAPTURE(got.res8); CAPTURE(got.sreg);
        const uint8_t mask = static_cast<uint8_t>(1U << b);
        const uint8_t want = (t & 0x40) ? static_cast<uint8_t>(rd | mask)
                                        : static_cast<uint8_t>(rd & ~mask);
        CHECK(got.res8 == want);   // Rd(b) ← T
        CHECK(got.sreg == t);      // SREG completely unchanged
      }
    }
  }
}

}  // namespace
