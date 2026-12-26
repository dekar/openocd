# SPDX-License-Identifier: GPL-2.0-or-later

BIN2C = ../../../src/helper/bin2char.sh

ARM_CROSS_COMPILE ?= arm-none-eabi-
ARM_AS      ?= $(ARM_CROSS_COMPILE)as
ARM_OBJCOPY ?= $(ARM_CROSS_COMPILE)objcopy

ARM_AFLAGS = -EL

PPC_CROSS_COMPILE ?= powerpc-linux-gnu-
PPC_AS      ?= $(PPC_CROSS_COMPILE)as
PPC_OBJCOPY ?= $(PPC_CROSS_COMPILE)objcopy

PPC_AFLAGS = -m821 -mbig

STM8_CROSS_COMPILE ?= stm8-
STM8_AS      ?= $(STM8_CROSS_COMPILE)as
STM8_OBJCOPY ?= $(STM8_CROSS_COMPILE)objcopy

STM8_AFLAGS =

arm: armv4_5_erase_check.inc armv7m_erase_check.inc

armv4_5_%.elf: armv4_5_%.s
	$(ARM_AS) $(ARM_AFLAGS) $< -o $@

armv4_5_%.bin: armv4_5_%.elf
	$(ARM_OBJCOPY) -Obinary $< $@

armv4_5_%.inc: armv4_5_%.bin
	$(BIN2C) < $< > $@

armv7m_%.elf: armv7m_%.s
	$(ARM_AS) $(ARM_AFLAGS) $< -o $@

armv7m_%.bin: armv7m_%.elf
	$(ARM_OBJCOPY) -Obinary $< $@

armv7m_%.inc: armv7m_%.bin
	$(BIN2C) < $< > $@

ppc: mpc8xx_erase_check.inc

mpc8xx_%.elf: mpc8xx_%.s
	$(PPC_AS) $(PPC_AFLAGS) $< -o $@

mpc8xx_%.bin: mpc8xx_%.elf
	$(PPC_OBJCOPY) -Obinary $< $@

mpc8xx_%.inc: mpc8xx_%.bin
	$(BIN2C) < $< > $@

stm8: stm8_erase_check.inc

stm8_%.elf: stm8_%.s
	$(STM8_AS) $(STM8_AFLAGS) $< -o $@

stm8_%.bin: stm8_%.elf
	$(STM8_OBJCOPY) -Obinary $< $@

stm8_%.inc: stm8_%.bin
	$(BIN2C) < $< > $@

clean:
	-rm -f *.elf *.bin *.inc
