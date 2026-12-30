// Tests for the opcode encoders (include/utils/avr_asm.hpp).
//
// The GNU AVR assembler is the reference: every test case writes an assembly file, runs it through
// avr-as, avr-ld and avr-objcopy, and compares the machine code with what the encoders return.
// The operands are covered completely, except for the 22-bit JMP/CALL addresses, where every address
// bit is tested on its own.
//
// CMake only adds this file if it finds the AVR binutils, and passes their paths in as AVRPP_AVR_*.
// The generated files stay in <build>/tests/asm_check for debugging.
#include <doctest/doctest.h>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "utils/avr_asm.hpp"

namespace {

namespace as = avrpp::as;
using as::W;

constexpr uint16_t kAddressWord = 0x1234;  // Second word of LDS/STS, not made by the encoders

struct Target {
  std::string_view mcu;        // avr-as -mmcu
  std::string_view emulation;  // avr-ld -m
};

// This device has every instruction except the one-word LDS/STS. Don't use -mall-opcodes instead:
// it makes avr-as pick the one-word form for a normal LDS/STS.
constexpr Target kXmega{.mcu = "atxmega256a3u", .emulation = "avrxmega6"};
constexpr Target kTiny{.mcu = "attiny10", .emulation = "avrtiny"};

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// Collects instructions as assembly text together with the words the encoders made for them.
class Listing {
 public:
  void Add(std::string text, std::vector<W> words) { lines_.push_back({std::move(text), std::move(words)}); }

  // Assembles all the lines and compares the result. The name has to be unique, as ctest runs in parallel.
  void Check(std::string_view name, const Target& target = kXmega) const {
    const std::filesystem::path dir = AVRPP_ASM_CHECK_DIR;
    std::filesystem::create_directories(dir);
    const std::string base = (dir / name).string();
    std::filesystem::remove(base + ".bin");  // Never compare against an old result

    {
      std::ofstream source(base + ".s");
      for (const Line& line : lines_) {
        source << line.text << '\n';
      }
      REQUIRE(source.good());
    }

    // The linker is needed as avr-as leaves the relative jumps to it
    Run(std::format("\"{}\" -mmcu={} -o \"{}.o\" \"{}.s\"", AVRPP_AVR_AS, target.mcu, base, base), base);
    Run(std::format("\"{}\" -m {} -e 0 --defsym=__TEXT_REGION_LENGTH__=8M -o \"{}.elf\" \"{}.o\"", AVRPP_AVR_LD,
                    target.emulation, base, base), base);
    Run(std::format("\"{}\" -O binary -j .text \"{}.elf\" \"{}.bin\"", AVRPP_AVR_OBJCOPY, base, base), base);

    Compare(ReadFile(base + ".bin"));
  }

 private:
  struct Line {
    std::string text;
    std::vector<W> words;
  };

  static void Run(const std::string& command, const std::string& base) {
    const std::string log = base + ".log";
    const int status = std::system(std::format("{} > \"{}\" 2>&1", command, log).c_str());
    INFO(command);
    INFO(ReadFile(log));
    REQUIRE(status == 0);
  }

  void Compare(std::string_view binary) const {
    std::size_t expected_size = 0;
    for (const Line& line : lines_) {
      expected_size += line.words.size() * 2;
    }
    REQUIRE(expected_size > 0);
    REQUIRE(binary.size() == expected_size);

    constexpr std::size_t kMaxReports = 10;  // One wrong encoder would print thousands of lines
    std::size_t mismatches = 0;
    std::size_t pos = 0;
    for (const Line& line : lines_) {
      std::vector<W> reference;
      for (std::size_t i = 0; i < line.words.size(); ++i, pos += 2) {
        const auto low = static_cast<uint8_t>(binary[pos]);
        const auto high = static_cast<uint8_t>(binary[pos + 1]);
        reference.push_back(static_cast<W>((uint32_t{high} << 8U) | low));
      }
      if (reference != line.words && ++mismatches <= kMaxReports) {
        FAIL_CHECK(std::format("{}: encoder {}, avr-as {}", line.text, Hex(line.words), Hex(reference)));
      }
    }
    CHECK(mismatches == 0);
  }

  static std::string Hex(const std::vector<W>& words) {
    std::string text;
    for (const W word : words) {
      text += std::format("{}{:04X}", text.empty() ? "" : " ", word);
    }
    return text;
  }

  std::vector<Line> lines_;
};

using Encode0 = W (*)();
using Encode1 = W (*)(uint8_t);
using Encode2 = W (*)(uint8_t, uint8_t);

// Range of operand values, both ends included
struct Range {
  unsigned first;
  unsigned last;
  unsigned step = 1;
};

constexpr Range kAllRegs{.first = 0, .last = 31};
constexpr Range kHighRegs{.first = 16, .last = 31};
constexpr Range kMulRegs{.first = 16, .last = 23};
constexpr Range kEvenRegs{.first = 0, .last = 30, .step = 2};
constexpr Range kWordRegs{.first = 24, .last = 30, .step = 2};
constexpr Range kBits{.first = 0, .last = 7};
constexpr Range kImm6{.first = 0, .last = 63};
constexpr Range kImm8{.first = 0, .last = 255};
constexpr Range kLowIo{.first = 0, .last = 31};

// The format strings use {0} for the first and {1} for the second argument of the encoder
void AddAll(Listing& list, std::string_view format, Range a, Encode1 encode) {
  for (unsigned i = a.first; i <= a.last; i += a.step) {
    list.Add(std::vformat(format, std::make_format_args(i)), {encode(static_cast<uint8_t>(i))});
  }
}

void AddAll(Listing& list, std::string_view format, Range a, Range b, Encode2 encode) {
  for (unsigned i = a.first; i <= a.last; i += a.step) {
    for (unsigned j = b.first; j <= b.last; j += b.step) {
      list.Add(std::vformat(format, std::make_format_args(i, j)),
               {encode(static_cast<uint8_t>(i), static_cast<uint8_t>(j))});
    }
  }
}

TEST_CASE("Assembler: two-register instructions match avr-as") {
  constexpr std::pair<std::string_view, Encode2> kOps[] = {
      {"cpc", as::cpc}, {"sbc", as::sbc}, {"add", as::add},  {"cpse", as::cpse}, {"cp", as::cp},
      {"sub", as::sub}, {"adc", as::adc}, {"and", as::and_}, {"eor", as::eor},   {"or", as::or_},
      {"mov", as::mov}, {"mul", as::mul},
  };
  Listing list;
  for (const auto& [name, encode] : kOps) {
    AddAll(list, std::string(name) + " r{0}, r{1}", kAllRegs, kAllRegs, encode);
  }
  AddAll(list, "movw r{0}, r{1}", kEvenRegs, kEvenRegs, as::movw);
  AddAll(list, "muls r{0}, r{1}", kHighRegs, kHighRegs, as::muls);
  AddAll(list, "mulsu r{0}, r{1}", kMulRegs, kMulRegs, as::mulsu);
  AddAll(list, "fmul r{0}, r{1}", kMulRegs, kMulRegs, as::fmul);
  AddAll(list, "fmuls r{0}, r{1}", kMulRegs, kMulRegs, as::fmuls);
  AddAll(list, "fmulsu r{0}, r{1}", kMulRegs, kMulRegs, as::fmulsu);
  list.Check("two_register");
}

TEST_CASE("Assembler: immediate instructions match avr-as") {
  constexpr std::pair<std::string_view, Encode2> kOps[] = {
      {"cpi", as::cpi}, {"sbci", as::sbci}, {"subi", as::subi},
      {"ori", as::ori}, {"andi", as::andi}, {"ldi", as::ldi},
  };
  Listing list;
  for (const auto& [name, encode] : kOps) {
    AddAll(list, std::string(name) + " r{0}, {1}", kHighRegs, kImm8, encode);
  }
  AddAll(list, "adiw r{0}, {1}", kWordRegs, kImm6, as::adiw);
  AddAll(list, "sbiw r{0}, {1}", kWordRegs, kImm6, as::sbiw);
  list.Check("immediate");
}

TEST_CASE("Assembler: one-register instructions match avr-as") {
  Listing list;
  AddAll(list, "com r{0}", kAllRegs, as::com);
  AddAll(list, "neg r{0}", kAllRegs, as::neg);
  AddAll(list, "swap r{0}", kAllRegs, as::swap);
  AddAll(list, "inc r{0}", kAllRegs, as::inc);
  AddAll(list, "asr r{0}", kAllRegs, as::asr);
  AddAll(list, "lsr r{0}", kAllRegs, as::lsr);
  AddAll(list, "ror r{0}", kAllRegs, as::ror);
  AddAll(list, "dec r{0}", kAllRegs, as::dec);
  list.Check("one_register");
}

TEST_CASE("Assembler: bit, flag and I/O instructions match avr-as") {
  Listing list;
  AddAll(list, "bset {0}", kBits, as::bset);
  AddAll(list, "bclr {0}", kBits, as::bclr);
  list.Add("sec", {as::sec()});
  list.Add("clc", {as::clc()});
  list.Add("seh", {as::seh()});
  list.Add("sei", {as::sei()});
  list.Add("cli", {as::cli()});
  AddAll(list, "bst r{0}, {1}", kAllRegs, kBits, as::bst);
  AddAll(list, "bld r{0}, {1}", kAllRegs, kBits, as::bld);
  AddAll(list, "sbrc r{0}, {1}", kAllRegs, kBits, as::sbrc);
  AddAll(list, "sbrs r{0}, {1}", kAllRegs, kBits, as::sbrs);
  AddAll(list, "in r{0}, {1}", kAllRegs, kImm6, as::in);
  AddAll(list, "out {0}, r{1}", kImm6, kAllRegs, as::out);
  AddAll(list, "sbi {0}, {1}", kLowIo, kBits, as::sbi);
  AddAll(list, "cbi {0}, {1}", kLowIo, kBits, as::cbi);
  AddAll(list, "sbic {0}, {1}", kLowIo, kBits, as::sbic);
  AddAll(list, "sbis {0}, {1}", kLowIo, kBits, as::sbis);
  list.Check("bit_and_io");
}

TEST_CASE("Assembler: jumps, branches and calls match avr-as") {
  Listing list;
  // The encoders count in words, avr-as in bytes
  for (int k = -2048; k <= 2047; ++k) {
    list.Add(std::format("rjmp .{:+d}", k * 2), {as::rjmp(k)});
    list.Add(std::format("rcall .{:+d}", k * 2), {as::rcall(k)});
  }
  for (int k = -64; k <= 63; ++k) {
    for (unsigned s = 0; s <= 7; ++s) {
      list.Add(std::format("brbs {}, .{:+d}", s, k * 2), {as::brbs(static_cast<uint8_t>(s), k)});
      list.Add(std::format("brbc {}, .{:+d}", s, k * 2), {as::brbc(static_cast<uint8_t>(s), k)});
    }
    list.Add(std::format("brcs .{:+d}", k * 2), {as::brcs(k)});
  }

  std::vector<uint32_t> addresses = {0U, 0x12345U, 0x2AAAAAU, 0x155555U, 0x3FFFFFU};
  for (unsigned bit = 0; bit < 22; ++bit) {
    addresses.push_back(1U << bit);
  }
  for (const uint32_t k : addresses) {
    const auto jmp = as::jmp(k);
    const auto call = as::call(k);
    list.Add(std::format("jmp 0x{:X}", k * 2), {jmp[0], jmp[1]});
    list.Add(std::format("call 0x{:X}", k * 2), {call[0], call[1]});
  }

  list.Add("ijmp", {as::ijmp()});
  list.Add("eijmp", {as::eijmp()});
  list.Add("icall", {as::icall()});
  list.Add("eicall", {as::eicall()});
  list.Add("ret", {as::ret()});
  list.Add("reti", {as::reti()});
  list.Check("control_flow");
}

TEST_CASE("Assembler: load, store and program memory instructions match avr-as") {
  Listing list;
  AddAll(list, "ld r{0}, X", kAllRegs, as::ld_x);
  AddAll(list, "ld r{0}, X+", kAllRegs, as::ld_xp);
  AddAll(list, "ld r{0}, -X", kAllRegs, as::ld_mx);
  AddAll(list, "ld r{0}, Y", kAllRegs, as::ld_y);
  AddAll(list, "ld r{0}, Z", kAllRegs, as::ld_z);
  AddAll(list, "ldd r{0}, Y+{1}", kAllRegs, kImm6, as::ldd_y);
  AddAll(list, "ldd r{0}, Z+{1}", kAllRegs, kImm6, as::ldd_z);
  AddAll(list, "st X, r{0}", kAllRegs, as::st_x);
  AddAll(list, "st X+, r{0}", kAllRegs, as::st_xp);
  AddAll(list, "st -X, r{0}", kAllRegs, as::st_mx);
  AddAll(list, "st Z, r{0}", kAllRegs, as::st_z);
  AddAll(list, "std Y+{1}, r{0}", kAllRegs, kImm6, as::std_y);
  for (unsigned r = kAllRegs.first; r <= kAllRegs.last; ++r) {
    const auto reg = static_cast<uint8_t>(r);
    list.Add(std::format("lds r{}, 0x{:X}", r, kAddressWord), {as::lds(reg), kAddressWord});
    list.Add(std::format("sts 0x{:X}, r{}", kAddressWord, r), {as::sts(reg), kAddressWord});
  }
  AddAll(list, "push r{0}", kAllRegs, as::push);
  AddAll(list, "pop r{0}", kAllRegs, as::pop);
  list.Add("lpm", {as::lpm_r0()});
  AddAll(list, "lpm r{0}, Z", kAllRegs, as::lpm);
  AddAll(list, "lpm r{0}, Z+", kAllRegs, as::lpm_p);
  AddAll(list, "elpm r{0}, Z", kAllRegs, as::elpm);
  AddAll(list, "elpm r{0}, Z+", kAllRegs, as::elpm_p);
  AddAll(list, "xch Z, r{0}", kAllRegs, as::xch);
  AddAll(list, "las Z, r{0}", kAllRegs, as::las);
  AddAll(list, "lac Z, r{0}", kAllRegs, as::lac);
  AddAll(list, "lat Z, r{0}", kAllRegs, as::lat);
  list.Check("data_transfer");
}

TEST_CASE("Assembler: MCU control instructions match avr-as") {
  constexpr std::pair<std::string_view, Encode0> kOps[] = {
      {"spm", as::spm},     {"spm Z+", as::spm_zp}, {"nop", as::nop},
      {"sleep", as::sleep}, {"break", as::brk},     {"wdr", as::wdr},
  };
  Listing list;
  for (const auto& [text, encode] : kOps) {
    list.Add(std::string(text), {encode()});
  }
  AddAll(list, "des {0}", {.first = 0, .last = 15}, as::des);
  list.Check("mcu_control");
}

TEST_CASE("Assembler: one-word LDS and STS match avr-as for AVRrc") {
  constexpr Range kAddresses{.first = 0x40, .last = 0xBF};
  Listing list;
  AddAll(list, "lds r{0}, {1}", kHighRegs, kAddresses, as::lds16);
  AddAll(list, "sts {1}, r{0}", kHighRegs, kAddresses, as::sts16);
  list.Check("avrrc_lds_sts", kTiny);
}

}  // namespace
