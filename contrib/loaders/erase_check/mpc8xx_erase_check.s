/* SPDX-License-Identifier: GPL-2.0-or-later */

/*
 * Check if blocks of memory are erased
 *
 * r3: address of a list of blocks, the last one has the size 0:
 *       .long size, a multiple of 4; on exit 1 if the block is erased, else 0
 *       .long address, a multiple of 4
 * r4: value of an erased word
 *
 * Changed: r3, r6 - r9, ctr, cr0
 */

	.text

block:
	lwz	%r6, 0(%r3)
	cmpwi	%r6, 0
	beq	exit
	lwz	%r7, 4(%r3)
	srwi	%r6, %r6, 2
	mtctr	%r6
	addi	%r7, %r7, -4
	li	%r8, 1
word:
	lwzu	%r9, 4(%r7)
	cmpw	%r9, %r4
	bdnzt	2, word		/* 2: cr0 eq */
	beq	erased
	li	%r8, 0
erased:
	stw	%r8, 0(%r3)
	addi	%r3, %r3, 8
	b	block
exit:
	b	exit
