/* SPDX-License-Identifier: GPL-2.0-or-later */

/*
 * CRC-32 with the polynomial 0x04c11db7, most significant bit first
 *
 * r3: address, on exit the CRC
 * r4: number of bytes
 * r5: address of a buffer of 1024 bytes for the table
 *
 * Changed: r0, r6 - r11, ctr, cr0
 */

	.text

	/* Make the table */
	lis	%r6, 0x04c1
	ori	%r6, %r6, 0x1db7
	li	%r7, 0
	addi	%r8, %r5, -4
table:
	slwi	%r9, %r7, 24
	li	%r10, 8
	mtctr	%r10
bit:
	srawi	%r11, %r9, 31
	and	%r11, %r11, %r6
	slwi	%r9, %r9, 1
	xor	%r9, %r9, %r11
	bdnz	bit
	stwu	%r9, 4(%r8)
	addi	%r7, %r7, 1
	cmpwi	%r7, 256
	bne	table

	li	%r6, -1

	/* Bytes up to a word boundary, then words, then the last bytes */
next:
	cmpwi	%r4, 0
	beq	done
	andi.	%r0, %r3, 3
	bne	byte
	srwi.	%r0, %r4, 2
	bne	words
byte:
	lbz	%r9, 0(%r3)
	addi	%r3, %r3, 1
	addi	%r4, %r4, -1
	slwi	%r9, %r9, 24
	xor	%r6, %r6, %r9
	rlwinm	%r9, %r6, 10, 22, 29
	lwzx	%r9, %r5, %r9
	slwi	%r6, %r6, 8
	xor	%r6, %r6, %r9
	b	next

words:
	mtctr	%r0
	addi	%r3, %r3, -4
word:
	lwzu	%r9, 4(%r3)
	xor	%r6, %r6, %r9
	rlwinm	%r9, %r6, 10, 22, 29
	lwzx	%r9, %r5, %r9
	slwi	%r6, %r6, 8
	xor	%r6, %r6, %r9
	rlwinm	%r9, %r6, 10, 22, 29
	lwzx	%r9, %r5, %r9
	slwi	%r6, %r6, 8
	xor	%r6, %r6, %r9
	rlwinm	%r9, %r6, 10, 22, 29
	lwzx	%r9, %r5, %r9
	slwi	%r6, %r6, 8
	xor	%r6, %r6, %r9
	rlwinm	%r9, %r6, 10, 22, 29
	lwzx	%r9, %r5, %r9
	slwi	%r6, %r6, 8
	xor	%r6, %r6, %r9
	bdnz	word
	addi	%r3, %r3, 4
	andi.	%r4, %r4, 3
	b	next

done:
	mr	%r3, %r6
exit:
	b	exit
