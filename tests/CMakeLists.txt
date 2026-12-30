# Figuring out testing...
include(FetchContent)
FetchContent_Declare(doctest
    GIT_REPOSITORY  https://github.com/doctest/doctest.git
    GIT_TAG         v2.4.12
    GIT_SHALLOW     TRUE
    SYSTEM)
FetchContent_MakeAvailable(doctest)
include(${doctest_SOURCE_DIR}/scripts/cmake/doctest.cmake)

add_executable(avrpp_tests
    test_main.cpp
    test_regfile.cpp
    test_alu.cpp
    test_decoder.cpp
)
target_link_libraries(avrpp_tests PRIVATE avrpp_rtl doctest::doctest)

# test_asm.cpp checks utils/avr_asm.hpp against the real AVR assembler, so it needs the AVR binutils
find_program(AVR_AS avr-as)
find_program(AVR_LD avr-ld)
find_program(AVR_OBJCOPY avr-objcopy)
if(AVR_AS AND AVR_LD AND AVR_OBJCOPY)
    target_sources(avrpp_tests PRIVATE test_asm.cpp)
    set_source_files_properties(test_asm.cpp PROPERTIES COMPILE_DEFINITIONS
        "AVRPP_AVR_AS=\"${AVR_AS}\";AVRPP_AVR_LD=\"${AVR_LD}\";AVRPP_AVR_OBJCOPY=\"${AVR_OBJCOPY}\";AVRPP_ASM_CHECK_DIR=\"${CMAKE_CURRENT_BINARY_DIR}/asm_check\"")
else()
    message(WARNING "AVR binutils not found: test_asm.cpp is left out")
endif()

# AddressSanitizer + UBSan: an out-of-bounds register index fails the test instead of passing by luck
target_compile_options(avrpp_tests PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer)
target_link_options(avrpp_tests PRIVATE -fsanitize=address,undefined)

doctest_discover_tests(avrpp_tests)