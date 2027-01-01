	.cpu cortex-m4
	.arch armv7e-m
	.fpu softvfp
	.eabi_attribute 20, 1
	.eabi_attribute 21, 1
	.eabi_attribute 23, 3
	.eabi_attribute 24, 1
	.eabi_attribute 25, 1
	.eabi_attribute 26, 1
	.eabi_attribute 30, 2
	.eabi_attribute 34, 1
	.eabi_attribute 18, 4
	.file	"limits.c"
	.text
	.global	__aeabi_ui2f
	.global	__aeabi_fmul
	.global	__aeabi_fsub
	.align	1
	.p2align 2,,3
	.global	LearnProfile
	.syntax unified
	.thumb
	.thumb_func
	.type	LearnProfile, %function
LearnProfile:
	@ args = 0, pretend = 0, frame = 0
	@ frame_needed = 0, uses_anonymous_args = 0
	push	{r3, r4, r5, r6, r7, lr}
	mov	r4, r0
	mov	r0, r1
	mov	r5, r1
	mov	r7, r2
	bl	__aeabi_ui2f
	ldr	r1, .L11
	bl	__aeabi_fmul
	ldr	r3, [r4, #4]
	cmp	r3, r5
	mov	r6, r0
	bhi	.L8
	ldr	r2, [r4, #8]
	add	r2, r2, r3
	cmp	r2, r5
	bhi	.L9
	ldr	r0, [r4, #12]
	cmp	r5, r0
	bcc	.L10
	ldr	r0, [r4]
	bl	__aeabi_ui2f
	movs	r4, #0
	add	r0, r0, #-2147483648
	str	r0, [r7]	@ float
	mov	r0, r4
	pop	{r3, r4, r5, r6, r7, pc}
.L9:
	mov	r0, r3
	bl	__aeabi_ui2f
	ldr	r1, .L11+4
	ldr	r4, [r4, #24]
	bl	__aeabi_fmul
	add	r4, r4, #-2147483648
	mov	r1, r0
	mov	r0, r6
	bl	__aeabi_fsub
	mov	r1, r4
	bl	__aeabi_fmul
	str	r0, [r7]	@ float
	mov	r0, r4
	pop	{r3, r4, r5, r6, r7, pc}
.L8:
	ldr	r0, [r4, #28]	@ float
	mov	r1, #-1090519040
	bl	__aeabi_fmul
	mov	r1, r6
	bl	__aeabi_fmul
	mov	r1, r6
	bl	__aeabi_fmul
	str	r0, [r7]	@ float
	ldr	r0, [r4, #28]
	mov	r1, r6
	add	r0, r0, #-2147483648
	bl	__aeabi_fmul
	mov	r4, r0
	mov	r0, r4
	pop	{r3, r4, r5, r6, r7, pc}
.L10:
	subs	r0, r0, r5
	bl	__aeabi_ui2f
	ldr	r1, .L11
	bl	__aeabi_fmul
	mov	r1, #1056964608
	mov	r5, r0
	ldr	r0, [r4, #28]	@ float
	bl	__aeabi_fmul
	mov	r1, r5
	bl	__aeabi_fmul
	mov	r1, r5
	bl	__aeabi_fmul
	mov	r6, r0
	ldr	r0, [r4]
	bl	__aeabi_ui2f
	mov	r1, r0
	mov	r0, r6
	bl	__aeabi_fsub
	str	r0, [r7]	@ float
	ldr	r0, [r4, #28]
	mov	r1, r5
	add	r0, r0, #-2147483648
	bl	__aeabi_fmul
	mov	r4, r0
	mov	r0, r4
	pop	{r3, r4, r5, r6, r7, pc}
.L12:
	.align	2
.L11:
	.word	981668463
	.word	973279855
	.size	LearnProfile, .-LearnProfile
	.global	__aeabi_fcmplt
	.global	__aeabi_fcmpgt
	.global	__aeabi_fdiv
	.align	1
	.p2align 2,,3
	.global	LearnRotationTrim
	.syntax unified
	.thumb
	.thumb_func
	.type	LearnRotationTrim, %function
LearnRotationTrim:
	@ args = 12, pretend = 0, frame = 0
	@ frame_needed = 0, uses_anonymous_args = 0
	push	{r4, r5, r6, r7, r8, lr}
	ldrd	r5, r4, [r0, #4]
	mov	r6, r3
	ldr	r3, [sp, #32]
	add	r4, r4, r5
	cmp	r4, r3
	bls	.L35
	mov	r7, r1
	mov	r0, r6
	movs	r1, #0
	mov	r8, r2
	bl	__aeabi_fcmplt
	cmp	r0, #0
	beq	.L35
	ldr	r0, [sp, #24]	@ float
	movs	r1, #0
	bl	__aeabi_fcmpgt
	cmp	r0, #0
	beq	.L35
	movs	r1, #0
	mov	r0, r7
	bl	__aeabi_fcmpgt
	cmp	r0, #0
	beq	.L35
	movs	r1, #0
	mov	r0, r8
	bl	__aeabi_fcmpgt
	cmp	r0, #0
	beq	.L35
	ldr	r0, [sp, #28]	@ float
	movs	r1, #0
	bl	__aeabi_fcmpgt
	cmp	r0, #0
	beq	.L35
	ldr	r1, .L37
	mov	r0, r8
	bl	__aeabi_fmul
	ldr	r1, .L37+4
	bl	__aeabi_fdiv
	mov	r1, r0
	ldr	r0, .L37+8
	bl	fminf
	ldr	r3, [sp, #32]
	mov	r8, r0
	subs	r0, r4, r3
	bl	__aeabi_ui2f
	mov	r4, r0
	mov	r0, r5
	bl	__aeabi_ui2f
	mov	r1, r0
	mov	r0, r4
	bl	__aeabi_fdiv
	mov	r1, r0
	mov	r0, #1065353216
	bl	fminf
	ldr	r1, .L37+4
	mov	r5, r0
	ldr	r0, [sp, #28]	@ float
	bl	__aeabi_fdiv
	mov	r1, r0
	add	r0, r6, #-2147483648
	bl	fminf
	mov	r1, r8
	mov	r4, r0
	mov	r0, r7
	bl	__aeabi_fmul
	ldr	r1, .L37+12
	bl	__aeabi_fmul
	ldr	r1, [sp, #24]	@ float
	bl	__aeabi_fmul
	mov	r1, r5
	bl	__aeabi_fmul
	mov	r1, r0
	ldr	r0, .L37+16
	bl	fminf
	mov	r1, r0
	mov	r0, r4
	bl	fminf
	add	r0, r0, #-2147483648
	pop	{r4, r5, r6, r7, r8, pc}
.L35:
	movs	r0, #0
	pop	{r4, r5, r6, r7, r8, pc}
.L38:
	.align	2
.L37:
	.word	1053609165
	.word	1094713344
	.word	1096548352
	.word	1016003125
	.word	1084227584
	.size	LearnRotationTrim, .-LearnRotationTrim
	.global	__aeabi_fcmpeq
	.global	__aeabi_fadd
	.align	1
	.p2align 2,,3
	.global	check
	.syntax unified
	.thumb
	.thumb_func
	.type	check, %function
check:
	@ args = 0, pretend = 0, frame = 8
	@ frame_needed = 0, uses_anonymous_args = 0
	push	{r4, lr}
	sub	sp, sp, #8
	ldr	r3, .L96
	ldr	r0, .L96+4
	str	r3, [sp, #4]	@ float
	movw	r1, #650
	add	r2, sp, #4
	bl	LearnProfile
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L40
	ldr	r1, .L96+8
	ldr	r0, [sp, #4]	@ float
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L40
	movs	r1, #0
	ldr	r0, .L96+12
	add	r2, sp, #4
	bl	LearnProfile
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L46
	ldr	r0, [sp, #4]	@ float
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L46
	mov	r1, #400
	ldr	r0, .L96+12
	add	r2, sp, #4
	bl	LearnProfile
	ldr	r1, .L96+16
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L46
	mov	r1, #450
	ldr	r0, .L96+12
	add	r2, sp, #4
	bl	LearnProfile
	ldr	r1, .L96+16
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L46
	ldr	r1, .L96+20
	ldr	r0, [sp, #4]	@ float
	bl	__aeabi_fadd
	ldr	r1, .L96+24
	bic	r0, r0, #-2147483648
	bl	__aeabi_fcmpgt
	mov	r4, r0
	cmp	r0, #0
	bne	.L46
	mov	r1, #900
	ldr	r0, .L96+12
	add	r2, sp, #4
	bl	LearnProfile
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L46
	ldr	r1, .L96+28
	ldr	r0, [sp, #4]	@ float
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L46
	mov	r1, r4
	ldr	r0, .L96+32
	add	r2, sp, #4
	bl	LearnProfile
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L49
	ldr	r0, [sp, #4]	@ float
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cmp	r0, #0
	beq	.L49
	movs	r1, #160
	ldr	r0, .L96+32
	add	r2, sp, #4
	bl	LearnProfile
	ldr	r1, .L96+36
	bl	__aeabi_fcmpeq
	cbz	r0, .L49
	movw	r1, #1660
	ldr	r0, .L96+32
	add	r2, sp, #4
	bl	LearnProfile
	ldr	r1, .L96+36
	bl	__aeabi_fcmpeq
	cbz	r0, .L49
	ldr	r1, .L96+40
	ldr	r0, [sp, #4]	@ float
	bl	__aeabi_fadd
	ldr	r1, .L96+24
	bic	r0, r0, #-2147483648
	bl	__aeabi_fcmpgt
	mov	r4, r0
	cbnz	r0, .L49
	movw	r1, #3320
	ldr	r0, .L96+32
	add	r2, sp, #4
	bl	LearnProfile
	movs	r1, #0
	bl	__aeabi_fcmpeq
	cbz	r0, .L49
	ldr	r1, .L96+44
	ldr	r0, [sp, #4]	@ float
	bl	__aeabi_fcmpeq
	cbz	r0, .L49
	mov	r0, r4
	b	.L39
.L40:
	movs	r0, #5
.L39:
	add	sp, sp, #8
	@ sp needed
	pop	{r4, pc}
.L46:
	movs	r0, #10
	b	.L39
.L49:
	movs	r0, #25
	b	.L39
.L97:
	.align	2
.L96:
	.word	-1071644671
	.word	.LANCHOR0
	.word	-1063256064
	.word	.LANCHOR0+32
	.word	-1046478848
	.word	1084227584
	.word	981668463
	.word	-1054867456
	.word	.LANCHOR0+64
	.word	-1057150432
	.word	1095237632
	.word	-1043857408
	.size	check, .-check
	.global	learnDrives
	.section	.rodata
	.align	2
	.set	.LANCHOR0,. + 0
	.type	learnDrives, %object
	.size	learnDrives, 96
learnDrives:
	.word	5
	.word	250
	.word	150
	.word	650
	.word	4150
	.word	4
	.word	1095237632
	.word	1112014848
	.word	10
	.word	400
	.word	100
	.word	900
	.word	4400
	.word	4
	.word	1101004800
	.word	1112014848
	.word	25
	.word	160
	.word	3000
	.word	3320
	.word	5000
	.word	6
	.word	1090333216
	.word	1111869674
	.ident	"GCC: (GNU Tools for STM32 10.3-2021.10.20211105-1100) 10.3.1 20210824 (release)"
