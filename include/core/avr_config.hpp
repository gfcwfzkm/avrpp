#ifndef AVR_CONFIG_HPP
#define AVR_CONFIG_HPP

#include <cstddef>
#include <cstdint>
#include <string_view>
#include <utility>

namespace avrpp {

/**
 * @brief Extract bit from value
 *
 * Extracts the bitvalue from a value as boolean
 */
template <std::size_t B, typename T>
[[nodiscard]] constexpr bool Bit(T val) noexcept {
  static_assert(B < sizeof(T) * 8, "Bit index out of range");
  return (static_cast<T>(val >> B) & T{1}) != 0;
}

/**
 * @brief Extract a bitslice from value
 */
template <std::size_t MSB, std::size_t LSB, typename T>
[[nodiscard]] constexpr T Slice(T val) noexcept {
  static_assert(MSB >= LSB && MSB < sizeof(T) * 8, "Invalid bit slice range");
  constexpr T kMask = (MSB - LSB + 1 == sizeof(T) * 8)         // Is the slice full width of T?
                          ? ~T(0)                              // Yes: All bits set
                          : (T{1} << (MSB - LSB + 1)) - T{1};  // No: Build a mask of that width
  return (val >> LSB) & kMask;
}

/** All the different AVR variants */
enum class SubVariant : uint8_t {
  kAVR1,         // 1995 Minimal Core (AT90S1200: 3-level HW stack, no SRAM)
  kAVR2,         // 1995 Classic Core (AT90S8515: LPM R0 only, 16-bit PC)
  kAVR25,        // AVRe <= 8kB (ATtiny85: +MOVW, +LPM Rd,Z+, no JMP/CALL)
  kAVR31,        // AVR 128kB (ATmega103: +JMP/CALL, +ELPM R0, no MOVW/MUL)
  kAVR4,         // AVRe+ <=8kB (ATmega88: +MUL/FMUL, no JMP/CALL)
  kAVR5,         // AVRe+ <=64kB (ATmega328P: +JMP/CALL, +MUL/FMUL)
  kAVR51,        // AVRe+ 128kB (ATmega1280: :ELPM Rd,Z+, +RAMPZ)
  kAVR6,         // AVRe+ 256kB (ATmega2560: 22-bit 3-byte PC, +EIND)
  kAVRXMEGA2,    // AVRxm <= 64kB (ATxmega32D4: early silicon, no RMW)
  kAVRXMEGA6AU,  // AVRxm >128kB (ATxmega256A3U: 22-bit PC, +RMW, +DES)
  kAVRXMEGA7,    // AVRxm + EBI (ATxmega128A1U: 22-bit PC, 24-bit RMPX/Y/Z/D)
  kAVRXT,        // AVRxt / avrxmega4 (AVR128DA: 1-cyc STD, +RAMPZ/ELPM)
  kAVRRC,        // AVRrc (ATtiny10: 16 GPRs R16-R31, 16-bit LDS/STS)
  kAVRXT3,       // AVRxt / avrxmega3 (ATmega4809: <=64kB, no RAMPZ/ELPM)
};

struct CoreConfig {
  // NOLINTBEGIN(misc-non-private-member-variables-in-classes): It's okay
  const SubVariant id;
  const bool is_avrrc;
  const bool has_movw_lpmx;
  const bool has_mul;
  const bool has_hw_stack;
  const bool has_rmw;
  const bool has_elpm;
  const bool has_lpm_r0;
  const bool has_spm;
  const bool has_spm_zp;  // SPM Z+
  const bool has_eind;
  const bool has_des;
  const bool has_jmp_call;
  const bool has_break;
  // NOLINTEND(misc-non-private-member-variables-in-classes)

  explicit constexpr CoreConfig(SubVariant id) noexcept
      : id{id},
        is_avrrc{id == SubVariant::kAVRRC},
        has_movw_lpmx{HasMovwLpmx(id)},
        has_mul{HasMovwLpmx(id) && id != SubVariant::kAVR25},
        has_hw_stack{id == SubVariant::kAVR1},
        has_rmw{id == SubVariant::kAVRXMEGA6AU || id == SubVariant::kAVRXMEGA7},
        has_elpm{HasElpm(id)},
        has_lpm_r0{id != SubVariant::kAVR1 && id != SubVariant::kAVRRC},
        has_spm{HasSpm(id)},
        has_spm_zp{HasSpmZp(id)},
        has_eind{id == SubVariant::kAVR6 || id == SubVariant::kAVRXMEGA6AU || id == SubVariant::kAVRXMEGA7},
        has_des{id == SubVariant::kAVRXMEGA6AU || id == SubVariant::kAVRXMEGA7},
        has_jmp_call{HasJmpCall(id)},
        has_break{id != SubVariant::kAVR1 && id != SubVariant::kAVR2 && id != SubVariant::kAVR31} {}

  constexpr std::size_t NumberOfWorkRegs() const noexcept { return is_avrrc ? 16 : 32; }

 private:
  static constexpr bool HasMovwLpmx(SubVariant id) noexcept {
    switch (id) {
      case SubVariant::kAVR1:
        [[fallthrough]];
      case SubVariant::kAVR2:
        [[fallthrough]];
      case SubVariant::kAVR31:
        [[fallthrough]];
      case SubVariant::kAVRRC:
        return false;
      default:
        return true;
    }
  }

  static constexpr bool HasElpm(SubVariant id) noexcept {
    // Cores with more than 64kB of flash
    switch (id) {
      case SubVariant::kAVR31:
        [[fallthrough]];  // Only ELPM R0, the Rd forms also need LPMX
      case SubVariant::kAVR51:
        [[fallthrough]];
      case SubVariant::kAVR6:
        [[fallthrough]];
      case SubVariant::kAVRXMEGA6AU:
        [[fallthrough]];
      case SubVariant::kAVRXMEGA7:
        [[fallthrough]];
      case SubVariant::kAVRXT:
        return true;
      default:
        return false;
    }
  }

  static constexpr bool HasJmpCall(SubVariant id) noexcept {
    // Cores with up to 8kB of flash reach everything with RJMP/RCALL
    switch (id) {
      case SubVariant::kAVR1:
        [[fallthrough]];
      case SubVariant::kAVR2:
        [[fallthrough]];
      case SubVariant::kAVR25:
        [[fallthrough]];
      case SubVariant::kAVR4:
        [[fallthrough]];
      case SubVariant::kAVRRC:
        return false;
      default:
        return true;
    }
  }

  static constexpr bool HasSpm(SubVariant id) noexcept {
    // Came with AVRe, just like MOVW/LPMX. AVRXT3 writes its flash through the NVM controller instead
    return HasMovwLpmx(id) && id != SubVariant::kAVRXT3;
  }

  static constexpr bool HasSpmZp(SubVariant id) noexcept {
    // AVRxm and AVRxt only, except AVRXT3 which has no SPM at all
    return id == SubVariant::kAVRXMEGA2 || id == SubVariant::kAVRXMEGA6AU || id == SubVariant::kAVRXMEGA7 ||
           id == SubVariant::kAVRXT;
  }
};

namespace presets {
inline constexpr CoreConfig kAVR1{SubVariant::kAVR1};
inline constexpr CoreConfig kAVRRC{SubVariant::kAVRRC};
};  // namespace presets

[[nodiscard]] constexpr std::string_view VariantName(SubVariant v) noexcept {
  switch (v) {
    case SubVariant::kAVR1:
      return "AVR1 (AVR, 3-level HW stack, no SRAM)";
    case SubVariant::kAVR2:
      return "AVR2 (AVR, <=8 kB)";
    case SubVariant::kAVR25:
      return "AVR25 (AVRe, <=8 kB, MOVW/LPMX)";
    case SubVariant::kAVR31:
      return "AVR31 (AVR, 128 kB, ELPM R0)";
    case SubVariant::kAVR4:
      return "AVR4 (AVRe+, <=8 kB, MUL)";
    case SubVariant::kAVR5:
      return "AVR5 (AVRe+, <=64 kB)";
    case SubVariant::kAVR51:
      return "AVR51 (AVRe+, 128 kB, ELPM)";
    case SubVariant::kAVR6:
      return "AVR6 (AVRe+, 22-bit PC, EIND)";
    case SubVariant::kAVRXMEGA2:
      return "AVRXMEGA2 (AVRxm, <=64 kB)";
    case SubVariant::kAVRXMEGA6AU:
      return "AVRXMEGA6 (AVRxm, >128 kB, RMW)";
    case SubVariant::kAVRXMEGA7:
      return "AVRXMEGA7 (AVRxm, RAMPX/Y/Z/D)";
    case SubVariant::kAVRXT:
      return "AVRXMEGA4 (AVRxt, RAMPZ/ELPM)";
    case SubVariant::kAVRRC:
      return "AVRTINY (AVRrc, 16 registers)";
    case SubVariant::kAVRXT3:
      return "AVRXMEGA3 (AVRxt, <=64 kB)";
  }
  return "unknown";
}

namespace sreg_bit {
inline constexpr uint8_t kC = 0;  // Carry Flag
inline constexpr uint8_t kZ = 1;  // Zero Flag
inline constexpr uint8_t kN = 2;  // Negative flag
inline constexpr uint8_t kV = 3;  // Two's Complement Overflow Flag
inline constexpr uint8_t kS = 4;  // Sign Flag
inline constexpr uint8_t kH = 5;  // Half Carry Flag
inline constexpr uint8_t kT = 6;  // Transfer Bit
inline constexpr uint8_t kI = 7;  // Global Interrupt Enable Bit
};  // namespace sreg_bit

}  // namespace avrpp
#endif  // AVR_CONFIG_HPP