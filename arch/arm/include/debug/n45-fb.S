/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Low-level debug output on the iPod touch 1G (N45) screen.
 *
 * The N45 has no serial console without a dock breakout cable, so the
 * DEBUG_LL "UART" is the framebuffer that iBoot leaves scanning out and
 * U-Boot hands over: 320x480, 4 bytes per pixel (x8r8g8b8), 1280 bytes per
 * line, at CONFIG_DEBUG_UART_PHYS (0x0fd00000). Text is drawn with an 8x8
 * font in a 40x60 grid; each new line is cleared before use. When the
 * screen is full it pauses for a few seconds (time to photograph it), then
 * clears the screen and continues from the top.
 *
 * Addresses:
 *  - MMU off: the physical address.
 *  - MMU on, before paging_init: head.S maps a 1 MiB section at
 *    CONFIG_DEBUG_UART_VIRT (0xf7d00000) to it.
 *  - After paging_init: debug_ll_io_init() maps the same 1 MiB there as
 *    device memory. The framebuffer is a no-map reserved-memory region,
 *    so it is not also in the cacheable linear mapping. Lines written are
 *    still cleaned out of the data cache (harmless when uncached; needed
 *    in the decompressor, which maps RAM cacheable).
 *
 * The cursor (row, column) is kept in the last pixel of the framebuffer,
 * tagged 0xa5 in its top byte. On first use the screen is cleared.
 */

#define N45FB_SIZE	0x96000		/* 320 * 480 * 4 */
#define N45FB_ROWBYTES	10240		/* 8 pixel lines of 1280 bytes */
#ifndef N45FB_PAUSE
#define N45FB_PAUSE	0x80000000	/* busy-loop count when the screen is full */
#endif

		.macro	addruart, rp, rv, tmp
		ldr	\rp, =CONFIG_DEBUG_UART_PHYS
		ldr	\rv, =CONFIG_DEBUG_UART_VIRT
		.endm

		/* Draw character \rd with the framebuffer at \rx. */
		.macro	senduart, rd, rx
		stmfd	sp!, {r0-r12, lr}
		mov	r0, \rd
		mov	r1, \rx
		bl	n45fb_putc
		ldmfd	sp!, {r0-r12, lr}
		.endm

		.macro	waituarttxrdy, rd, rx
		.endm

		.macro	waituartcts, rd, rx
		.endm

		.macro	busyuart, rd, rx
		.endm

/*
 * n45fb_putc: r0 = character, r1 = framebuffer base (physical or virtual,
 * whichever is current). Clobbers r0-r12; returns with bx lr. Uses only
 * PC-relative addressing, so it runs at any address, MMU on or off.
 */
		.pushsection .text.n45fb, "ax"
		.arm
		.align	2
n45fb_putc:
		add	r7, r1, #N45FB_SIZE
		sub	r7, r7, #4			@ r7 = cursor word
		ldr	r4, [r7]
		lsr	r5, r4, #24
		cmp	r5, #0xa5
		beq	1f

		/* First use: clear the screen, cursor to (0, 0). */
		mov	r5, r1
		add	r6, r1, #N45FB_SIZE
		mov	r8, #0
0:		str	r8, [r5], #4
		cmp	r5, r6
		blo	0b
		mcr	p15, 0, r8, c7, c14, 0		@ clean+invalidate D-cache
		mcr	p15, 0, r8, c7, c10, 4		@ drain write buffer (DSB)
		mov	r4, #0xa5000000

1:		and	r5, r4, #0xff			@ r5 = column (0..39)
		lsr	r6, r4, #8
		and	r6, r6, #0xff			@ r6 = row (0..59)
		cmp	r0, #'\r'
		moveq	r5, #0
		beq	9f
		cmp	r0, #'\n'
		beq	5f

		/* Glyph: printable ASCII only, anything else draws '?'. */
		sub	r0, r0, #32
		cmp	r0, #95
		movhi	r0, #('?' - 32)
		adr	r8, n45fb_font
		add	r8, r8, r0, lsl #3		@ r8 = 8 glyph bytes
		mov	r9, #N45FB_ROWBYTES
		mla	r9, r6, r9, r1
		add	r9, r9, r5, lsl #5		@ r9 = top-left pixel
		mov	r10, #8
2:		ldrb	r11, [r8], #1
		mov	r12, #0x80
3:		tst	r11, r12
		mvnne	r3, #0xff000000			@ white (x8r8g8b8)
		moveq	r3, #0				@ black
		str	r3, [r9], #4
		lsrs	r12, r12, #1
		bne	3b
		sub	r9, r9, #32			@ one 32-byte cache line
		mcr	p15, 0, r9, c7, c14, 1		@ clean+invalidate D line
		add	r9, r9, #1280
		subs	r10, r10, #1
		bne	2b
		add	r5, r5, #1
		cmp	r5, #40
		blo	9f

		/* New line: next row, cleared. */
5:		mov	r5, #0
		add	r6, r6, #1
		cmp	r6, #60
		blo	6f

		/*
		 * Screen full: pause (a busy loop, several seconds on this
		 * 412 MHz CPU), then clear the whole screen and go to the top.
		 */
		mov	r12, #N45FB_PAUSE
7:		subs	r12, r12, #1
		bne	7b
		mov	r6, r1
		add	r9, r1, #N45FB_SIZE
		mov	r8, #0
8:		str	r8, [r6], #4
		cmp	r6, r9
		blo	8b
		mcr	p15, 0, r8, c7, c14, 0		@ clean+invalidate D-cache
		mov	r6, #0
		b	9f

6:		mov	r9, #N45FB_ROWBYTES
		mla	r9, r6, r9, r1
		add	r10, r9, #N45FB_ROWBYTES
		mov	r11, #0
4:		str	r11, [r9], #4
		tst	r9, #31
		subeq	r12, r9, #32
		mcreq	p15, 0, r12, c7, c14, 1		@ clean+invalidate D line
		cmp	r9, r10
		blo	4b

9:		orr	r4, r5, r6, lsl #8
		orr	r4, r4, #0xa5000000
		str	r4, [r7]
		mcr	p15, 0, r7, c7, c14, 1		@ clean+invalidate D line
		mov	r0, #0
		mcr	p15, 0, r0, c7, c10, 4		@ drain write buffer (DSB)
		bx	lr

		.align	2
n45fb_font:
#include "n45-fb-font.h"
		.popsection
