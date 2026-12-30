# Notes and Logs

This document will serve both as my notes and my session log. I won't be able to work on it every evening, so taking clear notes what I was focused on the last session will be important to quickly get back into the project.

Whatever interesting quirks, conclusions or things I learn and find out, be it AVR or C++ related, will also be dumped here.

## 30.12.2026

Testing isn't as easy as I hoped, even when it is assisted by a local model! This prompted me to create a very basic set of "assembler functions", such that the local model doesn't continously look up the heavy instruction manual PDFs or try to tinker with the avr-gcc toolchain. It did catch a few issues in the decoder, once I gave it a large context window (and enough time on my slow hardware) to fully write a extensive test suite!

## 29.12.2026

The register file and alu are done, and it seems like the easy parts are over. The ALU is easy to implement thanks to the detailed instruction manual, and the status register / bits decoding wasn't an issue either with how well it is described. The instruction decoder doesn't seem to be as straight forward. While most instructions are 16-bit large and thus referred as "words", some instructions are 32-bit large, either to cover the full memory range on some larger ATmegas or to support the large memory of some xmegas. Thus, a full 4M words (8MiB) program memory size is in theory possible!

> JMP, LDS, STS and CALL are those 32-bit wide instructions.

The top nibble provide a first rough decode and let the instructions fall into one of six categories:

| Tob Nibble          | Category                                                      | Instructions                                                                                                        |
| ------------------- | ------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `0`,`1`, `2`  | **Register-Register**                                   | `NOP`,`MOVW`,`MULS`,`MULSU`,`FMUL`,`CPC`,`ADD`,`CPSE`,`CP`,`SUB`,`AND`,`EOR`,`OR`,`MOV` |
| `3`-`7`,`E`   | **Register-immediate** (R16-R31 with an 8-bit constnat) | `CPI`,`SBCI`,`SUBI`,`ORI`,`ANDI`,`LDI`                                                                  |
| `8`,`A`         | **Load/store with displacement**                        | `LD`/`LDD`,`ST`/`STD` via Y or Z, `A` is the 16-bit `LDS`/`STS`                                       |
| `9`               | **Mixed group**                                         | See below                                                                                                           |
| `B`               | **I/O access** (`0x00`-`0x3F`)                      | `IN`, `OUT`                                                                                                     |
| `C`, `D`, `F` | **Relative control flow and register bits**             | `RJUMP`(`C`), `RCALL`(`D`) and for `F`:  `BRBS`/`BRBC`, `BLD`/`BST`, `SBRC`/`SBRS`           |

In `C` and `D` the other 12 bits are all jump offsets. `F` is really two categories: instr[11] = 0 is a conditional branch and instr[11] = 1 is a register bit operation (`BLD`/`BST`) or skip (`SBRC`/`SBRS`). Nibble `9` holds everything that didn't fit elsewhere so the table below tries to split it up further on bits `11:9`:

| Bits 11:9    | Opcode range          | Category                                                                                                                                                                            |
| ------------ | --------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `0`, `1` | `0x9000`-`0x93FF` | Indirect load/store (X, Y, Z with post-increment/pre-increment), 32-bit `LDS`/`STS`, `LPM`/`ELPM Rd`, `PUSH`/`POP`, `XCH`/`LAS`/`LAC`/`LAT`                     |
| `2`        | `0x9400`-`0x95FF` | One-register ALU (`COM`,`NEG`,`INC`...), SREG bits, `JMP`/`CALL`, `IJMP`/`ICALL`,`RET`/`RETI`,`SLEEP`,`WDR`,`BREAK`,`SPM`,`LPM`/`ELPM` to R0, `DES` |
| `3`        | `0x9600`-`0x97FF` | `ADIW`, `SBIW`                                                                                                                                                                  |
| `4`,`5`  | `0x9800`-`0x9BFF` | I/O bits (`0x00`-`0x1F`): `CBI`, `SBIC`, `SBI`, `SBIS`                                                                                                                  |
| `6`,`7`  | `0x9C00`-`0x9FFF` | `MUL`                                                                                                                                                                             |

So it seems the nibble `9` group turned the instruction decoding in a bit of a mess, where everything they couldn't neatly pack in elsewhere just got thrown into there.

As mentioned in the last entry, the AVR family has a dedicated 'I/O memory bus' which it uses to hold special registers inside. For AVR controllers, where accessing 64k through the X/Y/Z registers isn't enough, RAMPD/X/Y/ and EIND register provide 8 additiona bits mapped at the top to create a 24-bit address, allowing to access memory and data space of up to 16 MiB - not bad for a little 8-bit microcontroller! Having to look up the I/O memory bus in more detail, I can already see the hellhole that will be mapping that thing correctly to the regular data bus, so I leave that one out for another day.

And now, some notes regarding ***AI***: I'm tinkering with a locally hosted Qwen4-35B-A3B model, where I perform a few basic tests to catch any major issues, before I let it create masses of tests based on the instruction set manual, as seen for the alu tests. I still review the created output and I have to steer and nudge it towards the right direction, but riting all these test cases can be quite tedious while not being as much fun as writing the thing itself, so I'm happy to off-load it to an local LLM, letting me enjoy the fun parts of the project. Decoding the ALU operations as well as the instructions to decode aren't really "mentally hard" work, it's just tedious copy-paste from the instruction manual to the test cases and hand-calculating the right results I expect, this seems to be the part where even weak local models do quite well.

## 11.11.2026

The AVR family started in a weird, limited way - with a 3-level deep hardware stack on the AT90S1200! It seems it's not even really supported by AVR-GCC, so this 'origin' AVR core will probably not be implemented. It doesn't make sense to test and simulate such a limited architecture. A proper Stack Pointer was introduced later, which starts at the end of SRAM and grows downwards.

The core usually has 32 8-bit work-registers (familiar if you're used to ARM or RISC-V!), but with some quirks where the last 6 registers can be used as 3 16-bit registers for indexing. Stack pointer and program counter are not integrated in the work registers, called **X**, **Y** and **Z** **registers**. There is a special STATUS REG (`SREG`) which contains the `Global Interrupt Enable` flag among other ALU-related flags.

There are three different busses. The I/O Memory bus, Program Memory bus and the Data bus. Being a Harvard Architecture, the seperate Program and Data bus makes sense but the I/O Memory bus is interesting. It only has a 6-bit address space, with the `SREG` register being at the last address `0x3F`. The rest often contains the peripherals, Stack Pointer and I/O Ports on it. In addition, the 32 work registers and the I/O Memory bus is accessible from the Data bus, where the lowest 32 locations access the work registers (0x00 - 0x1F), the next 32 bytes access the I/O Memory bus (0x20 - 0x5F), before SRAM is finally accessed.

The I/O Memory bus can perform direct bit manipulations on the destinations, which isn't possible on the data bus. So I can only assume this weird bus access has been done, such that indexed memory access could read the work registers and peripherals as well?

Regarding the different families, the AVR ISA Manual lists 6 different versions, but if you include the instruction and core variations in between, I come to 14 different variants!

Fundamentally they are quite similar. Usually they differ either by some extra instructions to access larger memory ranges, have or lack EEPROMs, or for the tiniest AVR controllers the lack of the lower 16 work registers.
