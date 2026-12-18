/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Relocation stub for the Unisoc lk bootloader.
 *
 * lk ignores the load addresses of the boot image and always jumps to
 * 0x80080000, which is not 2 MiB aligned as the arm64 boot protocol requires.
 * Move the kernel image up to the next 2 MiB boundary and enter it there,
 * with the device tree pointer of the bootloader left in x0.
 */

	.text
	.globl	_start
_start:
	b	code
	.long	0
	.quad	0x80000			/* text_offset */
	.quad	0x200000 + IMAGE_SIZE	/* image_size */
	.quad	0x0a			/* little endian, 4K pages, anywhere */
	.quad	0
	.quad	0
	.quad	0
	.ascii	"ARMd"
	.long	0
code:
	adr	x9, payload
	ldr	x10, payload_size
	adr	x11, _start
	mov	x16, #0x1fffff
	add	x11, x11, x16
	and	x11, x11, #~0x1fffff
	/* The destination overlaps the source: copy from the end. */
	add	x12, x9, x10
	add	x13, x11, x10
1:	ldp	x14, x15, [x12, #-16]!
	stp	x14, x15, [x13, #-16]!
	cmp	x12, x9
	b.hi	1b
	dsb	sy
	ic	iallu
	dsb	sy
	isb
	mov	x1, #0
	mov	x2, #0
	mov	x3, #0
	br	x11

	.balign	8
payload_size:
	.quad	payload_end - payload

	.balign	4096
payload:
	.incbin	IMAGE_PATH
	.balign	16
payload_end:
