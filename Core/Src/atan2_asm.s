.syntax unified
.cpu cortex-m3
.thumb

.global atan2_deg_asm
.type atan2_deg_asm, %function

/* int32_t atan2_deg_asm(int32_t y, int32_t x) -> returns 0..359 deg */
atan2_deg_asm:
    push    {r4, r5, lr}
    mov     r2, r0              /* r2 = y (signed) */
    mov     r3, r1              /* r3 = x (signed) */

    /* if (x == 0 && y == 0) return 0 */
    orrs    r4, r2, r3
    beq     .L_ret_zero

    /* r4 = |y|, r5 = |x| */
    mov     r4, r2
    cmp     r4, #0
    it      lt
    rsblt   r4, r4, #0

    mov     r5, r3
    cmp     r5, #0
    it      lt
    rsblt   r5, r5, #0

    ldr     lr, =atan_lut_256
    movw    r12, #255

    cmp     r5, r4              /* compare |x| vs |y| */
    blo     .L_y_gt_x

    /* |x| >= |y|: idx = (|y| * 255) / |x| */
    mul     r0, r4, r12
    udiv    r0, r0, r5
    ldrb    r0, [lr, r0]        /* r0 = 0..45 deg */
    b       .L_quadrant

.L_y_gt_x:
    /* |y| > |x|: idx = (|x| * 255) / |y| */
    mul     r0, r5, r12
    udiv    r0, r0, r4
    ldrb    r0, [lr, r0]
    rsb     r0, r0, #90         /* r0 = 90 - lut[idx] (45..90 deg) */

.L_quadrant:
    cmp     r3, #0
    bge     .L_x_nonneg
    /* x < 0 */
    cmp     r2, #0
    bge     .L_q2
    /* Q3: 180 + angle */
    add     r0, r0, #180
    b       .L_done
.L_q2:
    /* Q2: 180 - angle */
    rsb     r0, r0, #180
    b       .L_done

.L_x_nonneg:
    cmp     r2, #0
    bge     .L_done             /* Q1: angle */
    /* Q4: 360 - angle */
    movw    r12, #360
    sub     r0, r12, r0
    cmp     r0, r12
    it      eq
    moveq   r0, #0
    b       .L_done

.L_ret_zero:
    movs    r0, #0

.L_done:
    pop     {r4, r5, pc}

.section .rodata
.align 2
atan_lut_256:
    .byte 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3
    .byte 4, 4, 4, 4, 4, 5, 5, 5, 5, 6, 6, 6, 6, 6, 7, 7
    .byte 7, 7, 8, 8, 8, 8, 8, 9, 9, 9, 9, 10, 10, 10, 10, 10
    .byte 11, 11, 11, 11, 12, 12, 12, 12, 12, 13, 13, 13, 13, 13, 14, 14
    .byte 14, 14, 15, 15, 15, 15, 15, 16, 16, 16, 16, 16, 17, 17, 17, 17
    .byte 17, 18, 18, 18, 18, 18, 19, 19, 19, 19, 19, 20, 20, 20, 20, 20
    .byte 21, 21, 21, 21, 21, 22, 22, 22, 22, 22, 23, 23, 23, 23, 23, 24
    .byte 24, 24, 24, 24, 24, 25, 25, 25, 25, 25, 26, 26, 26, 26, 26, 26
    .byte 27, 27, 27, 27, 27, 28, 28, 28, 28, 28, 28, 29, 29, 29, 29, 29
    .byte 29, 30, 30, 30, 30, 30, 30, 31, 31, 31, 31, 31, 31, 32, 32, 32
    .byte 32, 32, 32, 33, 33, 33, 33, 33, 33, 34, 34, 34, 34, 34, 34, 34
    .byte 35, 35, 35, 35, 35, 35, 36, 36, 36, 36, 36, 36, 36, 37, 37, 37
    .byte 37, 37, 37, 37, 38, 38, 38, 38, 38, 38, 38, 39, 39, 39, 39, 39
    .byte 39, 39, 39, 40, 40, 40, 40, 40, 40, 40, 41, 41, 41, 41, 41, 41
    .byte 41, 41, 42, 42, 42, 42, 42, 42, 42, 42, 43, 43, 43, 43, 43, 43
    .byte 43, 43, 44, 44, 44, 44, 44, 44, 44, 44, 44, 45, 45, 45, 45, 45
