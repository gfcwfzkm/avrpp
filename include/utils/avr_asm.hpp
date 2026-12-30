#ifndef AVR_ASM_HPP
#define AVR_ASM_HPP

#include <cstdint>
#include <array>

// Opcode encoders for the AVR instruction set
// Used by the tests for the Qwen4-generated test flows to be generated faster,
// without having to analyze the avr-gcc output each time for basic tests cases.
// This has been cross-checked against avr-objdump.
// NOLINTBEGIN(readability-identifier-naming): functions are named after the AVR mnemonics
namespace avrpp::as {

using W = uint16_t;

// --- two-register ALU: oooo oord dddd rrrr -----------------------------------
// Shared encoder: base opcode, Rd and Rr (R0..R31)
constexpr W rr(W base, uint8_t d, uint8_t r) {
  return static_cast<W>(base | ((r & 0x10U) << 5U) | (uint32_t{d} << 4U) | (r & 0x0FU));
}
// Compare with Carry
constexpr W cpc(uint8_t d, uint8_t r)  { return rr(0x0400, d, r); }
// Subtract with Carry
constexpr W sbc(uint8_t d, uint8_t r)  { return rr(0x0800, d, r); }
// Add without Carry
constexpr W add(uint8_t d, uint8_t r)  { return rr(0x0C00, d, r); }
// Compare, skip if equal
constexpr W cpse(uint8_t d, uint8_t r) { return rr(0x1000, d, r); }
// Compare
constexpr W cp(uint8_t d, uint8_t r)   { return rr(0x1400, d, r); }
// Subtract without Carry
constexpr W sub(uint8_t d, uint8_t r)  { return rr(0x1800, d, r); }
// Add with Carry
constexpr W adc(uint8_t d, uint8_t r)  { return rr(0x1C00, d, r); }
// Logical AND
constexpr W and_(uint8_t d, uint8_t r) { return rr(0x2000, d, r); }
// Logical Exclusive OR
constexpr W eor(uint8_t d, uint8_t r)  { return rr(0x2400, d, r); }
// Logical OR
constexpr W or_(uint8_t d, uint8_t r)  { return rr(0x2800, d, r); }
// Copy Register
constexpr W mov(uint8_t d, uint8_t r)  { return rr(0x2C00, d, r); }
// Multiply unsigned
constexpr W mul(uint8_t d, uint8_t r)  { return rr(0x9C00, d, r); }

// --- register + 8-bit immediate (R16..R31): oooo KKKK dddd KKKK --------------
// Shared encoder: base opcode, Rd (R16..R31) and 8-bit immediate
constexpr W ri(W base, uint8_t d, uint8_t k) {
  return static_cast<W>(base | ((k & 0xF0U) << 4U) | ((d - 16U) << 4U) | (k & 0x0FU));
}
// Compare with Immediate
constexpr W cpi(uint8_t d, uint8_t k)  { return ri(0x3000, d, k); }
// Subtract Immediate with Carry
constexpr W sbci(uint8_t d, uint8_t k) { return ri(0x4000, d, k); }
// Subtract Immediate
constexpr W subi(uint8_t d, uint8_t k) { return ri(0x5000, d, k); }
// Logical OR with Immediate
constexpr W ori(uint8_t d, uint8_t k)  { return ri(0x6000, d, k); }
// Logical AND with Immediate
constexpr W andi(uint8_t d, uint8_t k) { return ri(0x7000, d, k); }
// Load Immediate
constexpr W ldi(uint8_t d, uint8_t k)  { return ri(0xE000, d, k); }

// --- one register: 1001 010d dddd oooo ---------------------------------------
// Shared encoder: Rd (R0..R31) and the lowest 4 opcode bits
constexpr W r1(uint8_t d, uint8_t op) {
  return static_cast<W>(0x9400U | (uint32_t{d} << 4U) | op);
}
// One's Complement
constexpr W com(uint8_t d)  { return r1(d, 0x0); }
// Two's complement
constexpr W neg(uint8_t d)  { return r1(d, 0x1); }
// Swap nibbles
constexpr W swap(uint8_t d) { return r1(d, 0x2); }
// Increment
constexpr W inc(uint8_t d)  { return r1(d, 0x3); }
// Arithmetic Shift Right
constexpr W asr(uint8_t d)  { return r1(d, 0x5); }
// Logic Shift Right
constexpr W lsr(uint8_t d)  { return r1(d, 0x6); }
// Rotate right through Carry
constexpr W ror(uint8_t d)  { return r1(d, 0x7); }
// Decrement
constexpr W dec(uint8_t d)  { return r1(d, 0xA); }

// Copy Register Pair 
constexpr W movw(uint8_t d, uint8_t r)   { return static_cast<W>(0x0100U | ((d / 2U) << 4U) | (r / 2U)); }
// Multiply Signed 
constexpr W muls(uint8_t d, uint8_t r)   { return static_cast<W>(0x0200U | ((d - 16U) << 4U) | (r - 16U)); }
// Multiply Signed with Unsigned
constexpr W mulsu(uint8_t d, uint8_t r)  { return static_cast<W>(0x0300U | ((d - 16U) << 4U) | (r - 16U)); }
// Fractional Multiply Unsigned
constexpr W fmul(uint8_t d, uint8_t r)   { return static_cast<W>(0x0308U | ((d - 16U) << 4U) | (r - 16U)); }
// Fractional Multiply Signed
constexpr W fmuls(uint8_t d, uint8_t r)  { return static_cast<W>(0x0380U | ((d - 16U) << 4U) | (r - 16U)); }
// Fractional Multiply Signed with Unsigned
constexpr W fmulsu(uint8_t d, uint8_t r) { return static_cast<W>(0x0388U | ((d - 16U) << 4U) | (r - 16U)); }
// Add Immediate to Word
constexpr W adiw(uint8_t d, uint8_t k)   { return static_cast<W>(0x9600U | ((k & 0x30U) << 2U) | (((d - 24U) / 2U) << 4U) | (k & 0x0FU)); }
// Subtract Immediate from Word
constexpr W sbiw(uint8_t d, uint8_t k)   { return static_cast<W>(0x9700U | ((k & 0x30U) << 2U) | (((d - 24U) / 2U) << 4U) | (k & 0x0FU)); }


// --- bits and flags ----------------------------------------------------------
// Set flag s in SREG
constexpr W bset(uint8_t s) { return static_cast<W>(0x9408U | (uint32_t{s} << 4U)); }
// Clear flag s in SREG
constexpr W bclr(uint8_t s) { return static_cast<W>(0x9488U | (uint32_t{s} << 4U)); }
// Set Carry Flag
constexpr W sec()  { return bset(0); }
// Clear Carry Flag
constexpr W clc()  { return bclr(0); }
// Set Half Carry Flag
constexpr W seh()  { return bset(5); }
// Set Global Interrupt Enable Bit
constexpr W sei()  { return bset(7); }
// Clear Global Interrupt Enable Bit
constexpr W cli()  { return bclr(7); }
// Bit Store from Register to T Flag
constexpr W bst(uint8_t d, uint8_t b)  { return static_cast<W>(0xFA00U | (uint32_t{d} << 4U) | b); }
// Bit Load from T Flag to Register
constexpr W bld(uint8_t d, uint8_t b)  { return static_cast<W>(0xF800U | (uint32_t{d} << 4U) | b); }
// Skip if Bit in Register is Cleared
constexpr W sbrc(uint8_t r, uint8_t b) { return static_cast<W>(0xFC00U | (uint32_t{r} << 4U) | b); }
// Skip if Bit in Register is Set
constexpr W sbrs(uint8_t r, uint8_t b) { return static_cast<W>(0xFE00U | (uint32_t{r} << 4U) | b); }

// --- I/O ---------------------------------------------------------------------
// Load an I/O Location to Register (I/O 0x00..0x3F)
constexpr W in(uint8_t d, uint8_t a)   { return static_cast<W>(0xB000U | ((a & 0x30U) << 5U) | (uint32_t{d} << 4U) | (a & 0x0FU)); }
// Store Register to I/O Location (I/O 0x00..0x3F)
constexpr W out(uint8_t a, uint8_t r)  { return static_cast<W>(0xB800U | ((a & 0x30U) << 5U) | (uint32_t{r} << 4U) | (a & 0x0FU)); }
// Set Bit in I/O Register (I/O 0x00..0x1F)
constexpr W sbi(uint8_t a, uint8_t b)  { return static_cast<W>(0x9A00U | (uint32_t{a} << 3U) | b); }
// Clear Bit in I/O Register (I/O 0x00..0x1F)
constexpr W cbi(uint8_t a, uint8_t b)  { return static_cast<W>(0x9800U | (uint32_t{a} << 3U) | b); }
// Skip if Bit in I/O Register is Cleared (I/O 0x00..0x1F)
constexpr W sbic(uint8_t a, uint8_t b) { return static_cast<W>(0x9900U | (uint32_t{a} << 3U) | b); }
// Skip if Bit in I/O Register is Set (I/O 0x00..0x1F)
constexpr W sbis(uint8_t a, uint8_t b) { return static_cast<W>(0x9B00U | (uint32_t{a} << 3U) | b); }

// --- control flow ------------------------------------------------------------
// Offsets and addresses count in words. Relative offsets start at the following instruction.

// Relative Jump (k = -2048..2047)
constexpr W rjmp(int k)  { return static_cast<W>(0xC000U | (static_cast<unsigned>(k) & 0x0FFFU)); }
// Relative Call to Subroutine (k = -2048..2047)
constexpr W rcall(int k) { return static_cast<W>(0xD000U | (static_cast<unsigned>(k) & 0x0FFFU)); }
// Branch if flag s in SREG is Set (k = -64..63)
constexpr W brbs(uint8_t s, int k) { return static_cast<W>(0xF000U | ((static_cast<unsigned>(k) & 0x7FU) << 3U) | s); }
// Branch if flag s in SREG is Cleared (k = -64..63)
constexpr W brbc(uint8_t s, int k) { return static_cast<W>(0xF400U | ((static_cast<unsigned>(k) & 0x7FU) << 3U) | s); }
// Branch if Carry Set (k = -64..63)
constexpr W brcs(int k) { return brbs(0, k); }
// Jump, two words (k = 22-bit word address)
constexpr std::array<W, 2> jmp(uint32_t k)  { return {static_cast<W>(0x940CU | (((k >> 17U) & 0x1FU) << 4U) | ((k >> 16U) & 1U)), static_cast<W>(k & 0xFFFFU)}; }
// Long Call to Subroutine, two words (k = 22-bit word address)
constexpr std::array<W, 2> call(uint32_t k) { return {static_cast<W>(0x940EU | (((k >> 17U) & 0x1FU) << 4U) | ((k >> 16U) & 1U)), static_cast<W>(k & 0xFFFFU)}; }
// Indirect Jump to Z
constexpr W ijmp()   { return 0x9409; }
// Extended Indirect Jump to EIND:Z
constexpr W eijmp()  { return 0x9419; }
// Indirect Call to Z
constexpr W icall()  { return 0x9509; }
// Extended Indirect Call to EIND:Z
constexpr W eicall() { return 0x9519; }
// Return from Subroutine
constexpr W ret()    { return 0x9508; }
// Return from Interrupt
constexpr W reti()   { return 0x9518; }

// --- data transfer -----------------------------------------------------------
// Load Indirect via X
constexpr W ld_x(uint8_t d)   { return static_cast<W>(0x900CU | (uint32_t{d} << 4U)); }
// Load Indirect via X, post-increment (X+)
constexpr W ld_xp(uint8_t d)  { return static_cast<W>(0x900DU | (uint32_t{d} << 4U)); }
// Load Indirect via X, pre-decrement (-X)
constexpr W ld_mx(uint8_t d)  { return static_cast<W>(0x900EU | (uint32_t{d} << 4U)); }
// Load Indirect via Y
constexpr W ld_y(uint8_t d)   { return static_cast<W>(0x8008U | (uint32_t{d} << 4U)); }
// Load Indirect via Z
constexpr W ld_z(uint8_t d)   { return static_cast<W>(0x8000U | (uint32_t{d} << 4U)); }
// Shared encoder: spreads the displacement q (0..63) over opcode bits 13, 11:10 and 2:0
constexpr W qbits(uint8_t q)  { return static_cast<W>(((q & 0x20U) << 8U) | ((q & 0x18U) << 7U) | (q & 0x07U)); }
// Load Indirect via Y with Displacement (Y+q)
constexpr W ldd_y(uint8_t d, uint8_t q) { return static_cast<W>(0x8008U | qbits(q) | (uint32_t{d} << 4U)); }
// Load Indirect via Z with Displacement (Z+q)
constexpr W ldd_z(uint8_t d, uint8_t q) { return static_cast<W>(0x8000U | qbits(q) | (uint32_t{d} << 4U)); }
// Store Indirect via X
constexpr W st_x(uint8_t r)   { return static_cast<W>(0x920CU | (uint32_t{r} << 4U)); }
// Store Indirect via X, post-increment (X+)
constexpr W st_xp(uint8_t r)  { return static_cast<W>(0x920DU | (uint32_t{r} << 4U)); }
// Store Indirect via X, pre-decrement (-X)
constexpr W st_mx(uint8_t r)  { return static_cast<W>(0x920EU | (uint32_t{r} << 4U)); }
// Store Indirect via Z
constexpr W st_z(uint8_t r)   { return static_cast<W>(0x8200U | (uint32_t{r} << 4U)); }
// Store Indirect via Y with Displacement (Y+q)
constexpr W std_y(uint8_t r, uint8_t q) { return static_cast<W>(0x8208U | qbits(q) | (uint32_t{r} << 4U)); }
// Load Direct from Data Space, first word only
constexpr W lds(uint8_t d)    { return static_cast<W>(0x9000U | (uint32_t{d} << 4U)); }   // + address word
// Store Direct to Data Space, first word only
constexpr W sts(uint8_t r)    { return static_cast<W>(0x9200U | (uint32_t{r} << 4U)); }   // + address word
// Load Direct from Data Space, one-word form (AVRrc, R16..R31, address 0x40..0xBF)
constexpr W lds16(uint8_t d, uint8_t a) { return static_cast<W>(0xA000U | ((a & 0x40U) ? 0x100U : 0U) | ((a & 0x30U) << 5U) | ((d - 16U) << 4U) | (a & 0x0FU)); }
// Store Direct to Data Space, one-word form (AVRrc, R16..R31, address 0x40..0xBF)
constexpr W sts16(uint8_t r, uint8_t a) { return static_cast<W>(lds16(r, a) | 0x0800U); }
// Push Register on Stack
constexpr W push(uint8_t r)   { return static_cast<W>(0x920FU | (uint32_t{r} << 4U)); }
// Pop Register from Stack
constexpr W pop(uint8_t d)    { return static_cast<W>(0x900FU | (uint32_t{d} << 4U)); }
// Load Program Memory to R0
constexpr W lpm_r0()          { return 0x95C8; }
// Load Program Memory via Z
constexpr W lpm(uint8_t d)    { return static_cast<W>(0x9004U | (uint32_t{d} << 4U)); }
// Load Program Memory via Z, post-increment (Z+)
constexpr W lpm_p(uint8_t d)  { return static_cast<W>(0x9005U | (uint32_t{d} << 4U)); }
// Extended Load Program Memory via RAMPZ:Z
constexpr W elpm(uint8_t d)   { return static_cast<W>(0x9006U | (uint32_t{d} << 4U)); }
// Extended Load Program Memory via RAMPZ:Z, post-increment (Z+)
constexpr W elpm_p(uint8_t d) { return static_cast<W>(0x9007U | (uint32_t{d} << 4U)); }
// Exchange Register with Data Space (Z)
constexpr W xch(uint8_t r)    { return static_cast<W>(0x9204U | (uint32_t{r} << 4U)); }
// Load and Set (Z)
constexpr W las(uint8_t r)    { return static_cast<W>(0x9205U | (uint32_t{r} << 4U)); }
// Load and Clear (Z)
constexpr W lac(uint8_t r)    { return static_cast<W>(0x9206U | (uint32_t{r} << 4U)); }
// Load and Toggle (Z)
constexpr W lat(uint8_t r)    { return static_cast<W>(0x9207U | (uint32_t{r} << 4U)); }

// --- MCU control -------------------------------------------------------------
// Store Program Memory
constexpr W spm()    { return 0x95E8; }
// Store Program Memory, post-increment (Z+)
constexpr W spm_zp() { return 0x95F8; }
// No Operation
constexpr W nop()   { return 0x0000; }
// Enter Sleep Mode
constexpr W sleep() { return 0x9588; }
// Break (On-chip Debug)
constexpr W brk()   { return 0x9598; }
// Watchdog Reset
constexpr W wdr()   { return 0x95A8; }
// Data Encryption Standard, round k (0..15)
constexpr W des(uint8_t k) { return static_cast<W>(0x940BU | ((k & 0x0FU) << 4U)); }

// Spot checks against opcodes used and verified elsewhere in the project
static_assert(ldi(16, 0x01) == 0xE001 && out(0x1F, 16) == 0xBB0F && in(17, 0x1F) == 0xB31F && sbic(0x1F, 0) == 0x99F8 &&
              sbis(0x1F, 0) == 0x9BF8 && sbi(0x05, 3) == 0x9A2B && lds(17) == 0x9110 && sts(16) == 0x9300 &&
              out(0x3F, 16) == 0xBF0F && add(16, 17) == 0x0F01 && sub(16, 17) == 0x1B01 && adiw(24, 1) == 0x9601 &&
              ld_xp(16) == 0x910D && ldd_y(20, 1) == 0x8149 && xch(24) == 0x9384 && fmuls(16, 17) == 0x0381 &&
              sts16(17, 0x4D) == 0xA91D && lds16(18, 0x4D) == 0xA12D && brbc(1, -2) == 0xF7F1 && jmp(0x30001)[0] == 0x941D &&
              cpse(16, 16) == 0x1300 && pop(17) == 0x911F && push(16) == 0x930F && elpm(17) == 0x9116);

} // namespace avrpp::as
// NOLINTEND(readability-identifier-naming)

#endif // AVR_ASM_HPP