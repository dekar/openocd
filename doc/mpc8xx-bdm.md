# OpenOCD for the MPC8xx: how it works

This is a debug server for the Motorola / Freescale / NXP MPC8xx PowerPC family. It is OpenOCD with two additions:

- the transport **`bdm8xx`**, which speaks the serial protocol of the MPC8xx development port (BDM);
- the target **`mpc8xx`**, which turns that protocol into halt, step, registers, memory and breakpoints.

It was developed and tested with an FT2232H adapter and an MPC823E, on the GE Healthcare CU-950 board.

## Overview

```text
 GDB            telnet          Tcl scripts
  | :3333        | :4444         | :6666
  +--------------+---------------+
                 |
      +----------v-----------+
      | OpenOCD core         |  commands, events, GDB protocol, flash drivers
      +----------+-----------+
                 |
      +----------v-----------+
      | target mpc8xx        |  run control, registers, address translation,
      | src/target/mpc8xx.c  |  breakpoints, small programs run by the core
      +----------+-----------+
                 |
      +----------v-----------+
      | transport bdm8xx     |  frames, instruction feeding, queue, recovery
      | src/jtag/bdm8xx.c    |
      +----------+-----------+
                 |
      +----------v-----------+
      | adapter driver ftdi  |  bits on the wires, through the MPSSE
      +----------+-----------+
                 | USB
             FT2232H
                 | DSCK, DSDI, DSDO, HRESET
              MPC8xx
```

Each layer only knows the one below it. The interface between the transport and the adapter has three operations: set the pins to a static level, queue a shift, and run the queue. Another adapter only has to provide these three.

## The main idea

The MPC8xx has no debug commands such as "read memory". Instead, when the core is in debug mode, **it fetches its instructions from the serial port and not from memory**. The debugger sends ordinary PowerPC instructions and the core executes them.

Data is exchanged through one special register, DPDR (SPR 630), which is connected to the port:

- when an instruction writes DPDR, the value comes out of the port during the next frame;
- when an instruction reads DPDR, the core waits for a data frame from the port.

Everything else is built from these two rules.

## Frames

Every exchange is a frame, sent with the most significant bit first. Bits go in both directions at the same time.

| Direction | Bit 1 | Bits 2-3 | Remaining bits |
|---|---|---|---|
| To the target (DSDI) | start, always 1 | type of the frame | 32 bits, or 7 bits for a port command |
| From the target (DSDO) | ready, 0 means ready | status | 32 or 7 bits of data |

The debugger uses three types of frame:

| Type | Contents |
|---|---|
| Instruction | an instruction for the core |
| Data | a value for an instruction that reads DPDR |
| Command | a command for the port itself: no operation, or a request to stop. It also works while the core is running |

The status describes the result of what was sent *before*:

| Status | Meaning |
|---|---|
| `00` | the answer contains data from DPDR |
| `01` | sequencing error: the frame was not the one the core was waiting for |
| `10` | an exception happened in debug mode, for example no memory at that address |
| `11` | nothing to report |

Because the status comes one frame later, every operation ends with a `nop` that collects the result of the last useful instruction.

The answer to a command has no data, but it has a "freeze" bit. It tells whether the core is in debug mode, and this is how the server polls the state of the target.

## Entering debug mode

Debug mode can only be enabled during a reset:

1. The server drives DSCK high and DSDI low, and asserts HRESET.
2. It releases HRESET. The chip samples DSCK: high means "enable debug mode and stop at once".
3. The core stops before it executes the first instruction.
4. The server drives DSCK low and checks that the freeze bit is set.

As a consequence:

- A target that was started without the debugger can't be halted. Use `reset halt` or `reset run` first.
- After `reset run` the program is running, but debug mode stays enabled, so `halt` works later.

If the port didn't answer when OpenOCD was started, the next reset examines the target again. There is no need to restart the server.

## Basic operations

| Operation | Frames |
|---|---|
| Read register rN | `mtspr DPDR,rN`, then `nop`; its answer has the value |
| Write register rN | `mfspr rN,DPDR`, then the value as data, then `nop` |
| Read a special register | save r0, `mfspr r0,SPR`, `nop`, read r0, restore r0 |
| Read memory, for each word | `lwzu r0,4(r1)`, `mtspr DPDR,r0`; the value comes with the next frame |
| Write memory, for each word | `mfspr r0,DPDR`, the value as data, `stwu r0,4(r1)` |

The memory instructions increment the address in r1 by themselves, so no frames are spent on it. r0 and r1 are saved before and restored after. Bytes and half-words use the matching instructions.

## The frame queue

The port must be ready before each frame. Asking for that before every frame costs a USB exchange, which takes much longer than the frame itself.

Most instructions finish within the short pause between two frames. The server therefore queues a whole sequence, with a pause of 1 µs after each frame, and sends it in one go. The check is done afterwards: the first bit of every answer tells whether the port was ready for that frame.

**If a frame was sent too early**, it is not known whether it and the following ones were executed. The server then

1. brings the port back to a known state;
2. sets the address register again, at the first unit that is not confirmed;
3. sends the rest of the block frame by frame, checking the port before each of them.

Some rules keep this safe:

- Memory is accessed in blocks of up to 512 units that don't cross a 4 KiB boundary. The first unit of each block is sent carefully, so missing memory is found before the rest is queued.
- A single memory access is never repeated. This matters for flash commands and for peripheral registers.
- An instruction that may have a side effect is never repeated. Reading the special register ICR, for example, also clears it.
- Units in the middle of a block *can* be written twice after a recovery. That is harmless for RAM.

### Measured speed

FT2232H on a high-speed USB port, MPC823E, flash on a 32-bit bus:

| Adapter speed | Flash read, before the queue | Flash read, with the queue | Flash write, before | Flash write, with the queue |
|---|---|---|---|---|
| 4 MHz | 21.6 KiB/s | 170 KiB/s | 0.42 KiB/s | 1.16 KiB/s |
| 8 MHz | 28 KiB/s | 289 KiB/s | 0.55 KiB/s | 1.41 KiB/s |
| 15 MHz | 29 KiB/s | 445 KiB/s | 0.56 KiB/s | 1.54 KiB/s |

DSCK has to stay below one third of the system clock. No frame was sent too early in the test runs on the board that checked for it, so the recovery has only been tested with a simulated target.

## Run control

**Halt.** The server first sends a maskable request. The core accepts it only when the program can be continued safely afterwards (MSR[RI] is set). If the core doesn't stop within 50 ms, a non-maskable request follows.

**On entry to debug mode** the core stores the program counter and the MSR in SRR0 and SRR1. The server reads them, reads ICR to learn why the core stopped, and saves DAR and DSISR, because a failed memory access by the debugger would change them.

**Resume.** The server writes the breakpoints and watchpoints to the chip, restores DAR and DSISR, invalidates the instruction cache if memory was written, clears ICR, and sends `rfi`. The core leaves debug mode and continues the program.

**Step.** The same, with breakpoints off and the trace bit MSR[SE] set. The core stops again after one instruction. Interrupts are not masked, so a pending one is served first.

If the target resets by itself while it is halted, for example because of a watchdog, the server notices it at the next poll and prints a warning.

## Breakpoints and watchpoints

Both use the comparators of the chip. Nothing is written to the program, so they also work in flash.

- **Breakpoints:** four, hardware only. Software breakpoints are refused.
- **Watchpoints:** either two of 1 byte, or one that is longer (2 aligned bytes, or any number of aligned words). They can match reads, writes or both.

The core stops *after* the access that hit a watchpoint. Only accesses by the core are seen, not the DMA of the peripherals.

## Memory and the MMU

In debug mode the core runs with the MMU off, so its accesses are physical. When the program uses the MMU, the server translates its addresses with the entries of the data TLB, and then with those of the instruction TLB.

The page tables in memory are not used, because their layout belongs to the operating system. An address that is not in a TLB gives an error.

Useful commands:

| Command | Purpose |
|---|---|
| `mdw ADDRESS` | read a word at an address of the program |
| `mdw phys ADDRESS` | read a word at a physical address |
| `virt2phys ADDRESS` | translate one address |
| `mpc8xx tlb` | list the valid TLB entries |

## Programs executed by the core

Some work is much faster on the target than over the wire. `verify_image` and `flash erase_check` load a small program into a work area in RAM, run it at full speed, and read back only the result. The CRC of 8 MiB of flash takes about 2.3 s.

The registers, breakpoints and watchpoints of the debugged program are saved and restored. The contents of the work area are restored only with `-work-area-backup 1`; the CU-950 configuration sets it.

## Flash

Flash is handled by the generic `cfi` driver of OpenOCD, on top of the memory accesses described above. Programming goes word by word: each word needs several single accesses, and those are never queued as a block. This is why writing is much slower than reading. The time to erase depends only on the chips.

The driver was fixed for chips in parallel on the bus. It used to wait for only one of them, so an erase command could be lost if another chip was slower.

## Quick start

The code is in the branch `ft_bdm`; the branch `master` is plain OpenOCD, without the debugger. Install the build tools and libraries (Debian and Ubuntu):

```bash
sudo apt install git build-essential autoconf automake libtool pkg-config texinfo libjim-dev libusb-1.0-0-dev
```

Get the source and build it:

```bash
git clone -b ft_bdm https://github.com/dekar/openocd.git
cd openocd
./bootstrap nosubmodule
./configure
make -j$(nproc)
```

No options are needed: the FTDI driver is built when `configure` finds libusb. Its summary has to show `MPSSE mode of FTDI based devices  yes (auto)`.

Start the server from the same folder:

```bash
src/openocd -s tcl -f interface/ftdi/ft2232h-mpc8xx-bdm.cfg -f board/ge-cu950.cfg -c "init; reset halt"
```

Connect GDB from another terminal:

```bash
gdb-multiarch -ex "set architecture powerpc:MPC8XX" -ex "set endian big" -ex "target extended-remote :3333"
```

The board configuration offers two ways to stop at reset:

| Command | Result |
|---|---|
| `reset halt` | stopped at the reset vector with the watchdog off; the memory controller is untouched. Use it to run the program from the start |
| `reset init` | the same, and then SDRAM and flash are set up, so memory is ready for the debugger |

> **Warning:** on the CU-950, after `reset halt` the SDRAM is still off and the flash answers at every address outside the internal registers. Writes to low addresses then reach the flash chips. Use `reset init` before writing to memory.

## Limitations

- Debug mode needs a reset done by the server.
- There are no software breakpoints and no watchpoints on data values.
- Data that is only in the data cache (copy-back mode) is not visible to the debugger.
- After a reset from GDB (`monitor reset halt`), run `maintenance flush register-cache`, otherwise GDB shows old register values.
- Only the MPC823E has been tested. Other members of the family have the same port, but may differ in details such as the number of TLB entries.

## Source files

| File | Contents |
|---|---|
| `src/jtag/bdm8xx.c`, `bdm8xx.h` | transport: frames, queue, recovery, reset, `bdm8xx` commands |
| `src/jtag/drivers/ftdi.c` | the three pin operations for FTDI adapters |
| `src/target/mpc8xx.c` | target: run control, registers, memory, MMU, breakpoints |
| `contrib/loaders/checksum/mpc8xx_crc.s` | CRC program for `verify_image` |
| `contrib/loaders/erase_check/mpc8xx_erase_check.s` | program for `flash erase_check` |
| `src/flash/nor/cfi.c` | flash driver, with the fix for chips in parallel |
| `tcl/interface/ftdi/ft2232h-mpc8xx-bdm.cfg` | adapter configuration and wiring |
| `tcl/target/nxp/mpc8xx.cfg` | generic target configuration |
| `tcl/board/ge-cu950.cfg` | board configuration: reset, memory controller, work area, flash |

The protocol is documented in the chapter "Development Support" of the [MPC821 user's manual](https://www.nxp.com/docs/en/user-guide/MPC821UM.pdf).
