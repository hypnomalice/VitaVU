/* SPDX-License-Identifier: MIT */
#include <vitavu/vitavu.h>

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static bool nearf(float a, float b, float eps) {
    return fabsf(a - b) <= eps;
}

static uint32_t enc_u(uint32_t op, uint32_t dest, uint32_t ft, uint32_t fs, uint32_t fd, bool i, bool e) {
    return ((i ? 1u : 0u) << 31) | ((e ? 1u : 0u) << 30) |
           ((dest & 0xFu) << 21) | ((ft & 0x1Fu) << 16) |
           ((fs & 0x1Fu) << 11) | ((fd & 0x1Fu) << 6) | (op & 0x3Fu);
}

static uint32_t enc_us2(uint32_t s2, uint32_t dest, uint32_t ft, uint32_t fs, bool i, bool e) {
    return enc_u(0x3Cu | (s2 & 3u), dest, ft, fs, (s2 >> 2) & 0x1Fu, i, e);
}

static uint32_t l_nop(void) {
    return (0x40u << 25) | (0x0Cu << 6) | 0x3Cu;
}

static size_t g_kick_count = 0;
static uint32_t g_kick_words[16];

static size_t test_gif_cb(const void *qwords, size_t max_qwords, void *user) {
    (void)user;
    g_kick_count++;
    size_t copy_q = max_qwords < 4u ? max_qwords : 4u;
    memcpy(g_kick_words, qwords, copy_q * 16u);
    return copy_q;
}

static void test_vector_alu_and_clip(void) {
    VvuUnit vu;
    vvu_init(&vu, VVU_UNIT_1);

    /* VF0 is hardwired {0,0,0,1} */
    assert(vu.vf[0].x == 0.0f && vu.vf[0].w == 1.0f);

    /* Set VF1 = {1,2,3,4}, VF2 = {10,20,30,40} */
    vu.vf[1] = (VvuVec4){ .f = { 1.0f, 2.0f, 3.0f, 4.0f } };
    vu.vf[2] = (VvuVec4){ .f = { 10.0f, 20.0f, 30.0f, 40.0f } };

    /* Macro-mode ADD.xyzw vf3, vf1, vf2 */
    vvu_macro_exec_upper(&vu, enc_u(0x28u, 0xFu, 2u, 1u, 3u, false, false));
    assert(nearf(vu.vf[3].x, 11.0f, 1e-5f));
    assert(nearf(vu.vf[3].y, 22.0f, 1e-5f));
    assert(nearf(vu.vf[3].z, 33.0f, 1e-5f));
    assert(nearf(vu.vf[3].w, 44.0f, 1e-5f));

    /* Broadcast MULy.xz vf4, vf1, vf2 (only X and Z updated) */
    vu.vf[4] = (VvuVec4){ .f = { -1.0f, -2.0f, -3.0f, -4.0f } };
    vvu_macro_exec_upper(&vu, enc_u(0x19u, 0xAu, 2u, 1u, 4u, false, false));
    assert(nearf(vu.vf[4].x, 20.0f, 1e-5f));
    assert(nearf(vu.vf[4].y, -2.0f, 1e-5f));
    assert(nearf(vu.vf[4].z, 60.0f, 1e-5f));
    assert(nearf(vu.vf[4].w, -4.0f, 1e-5f));

    /* Cross product via OPMULA + OPMSUB: (1,0,0) x (0,1,0) = (0,0,1) */
    vu.vf[5] = (VvuVec4){ .f = { 1.0f, 0.0f, 0.0f, 1.0f } };
    vu.vf[6] = (VvuVec4){ .f = { 0.0f, 1.0f, 0.0f, 1.0f } };
    vvu_macro_exec_upper(&vu, enc_us2(0x2Eu, 0xEu, 6u, 5u, false, false)); /* OPMULA vf5, vf6 */
    vvu_macro_exec_upper(&vu, enc_u(0x2Eu, 0xEu, 5u, 6u, 7u, false, false)); /* OPMSUB vf7, vf6, vf5 */
    assert(nearf(vu.vf[7].x, 0.0f, 1e-5f));
    assert(nearf(vu.vf[7].y, 0.0f, 1e-5f));
    assert(nearf(vu.vf[7].z, 1.0f, 1e-5f));

    /* CLIPw.xyz shift register test */
    vu.vf[8] = (VvuVec4){ .f = { 2.5f, -3.0f, 0.5f, 2.0f } };
    vvu_macro_exec_upper(&vu, enc_us2(0x1Fu, 0xEu, 8u, 8u, false, false));
    /* x > +2 (+X=0x01), y < -2 (-Y=0x08), z in [-2,2] => 0x09 */
    assert((vu.clip_flag & 0x3Fu) == 0x09u);

    /* Second CLIP shifts previous into bits [11:6] */
    vu.vf[9] = (VvuVec4){ .f = { 0.0f, 0.0f, -5.0f, 1.0f } };
    vvu_macro_exec_upper(&vu, enc_us2(0x1Fu, 0xEu, 9u, 9u, false, false));
    assert(vu.clip_flag == ((0x09u << 6) | 0x20u));
}

static void test_loop_delay_slot_and_xgkick(void) {
    VvuUnit vu;
    vvu_init(&vu, VVU_UNIT_1);
    vvu_set_gif_callback(&vu, test_gif_cb, NULL);

    /* Store 4 vectors at VuMem[0..3], program sums them into VF10, stores at VuMem[10], XGKICKs 10 */
    VvuVec4 in[4] = {
        { .f = { 1.0f, 2.0f, 3.0f, 4.0f } },
        { .f = { 5.0f, 6.0f, 7.0f, 8.0f } },
        { .f = { 9.0f, 10.0f, 11.0f, 12.0f } },
        { .f = { 13.0f, 14.0f, 15.0f, 16.0f } },
    };
    vvu_load_data(&vu, 0u, in, sizeof(in));

    uint32_t prog[16];
    int p = 0;
    /* 0: vi1 = 4 (counter), vi2 = 0 (ptr), vf10 = vf0 - vf0 (zero) */
    prog[p * 2 + 0] = (0x08u << 25) | (1u << 16) | (0u << 11) | 4u; /* IADDIU vi1, vi0, 4 */
    prog[p * 2 + 1] = enc_u(0x2Cu, 0xFu, 0u, 0u, 10u, false, false); /* SUB vf10, vf0, vf0 */
    p++;
    /* 1: LOOP: LQI vf11, (vi2++) */
    prog[p * 2 + 0] = (0x40u << 25) | (0xFu << 21) | (11u << 16) | (2u << 11) | ((0x34u >> 2) << 6) | 0x3Cu | (0x34u & 3u);
    prog[p * 2 + 1] = enc_us2(0x2Fu, 0u, 0u, 0u, false, false);
    p++;
    /* 2: IADDI vi1, vi1, -1 | ADD vf10, vf10, vf11 */
    prog[p * 2 + 0] = (0x40u << 25) | (1u << 16) | (1u << 11) | (0x1Fu << 6) | 0x32u;
    prog[p * 2 + 1] = enc_u(0x28u, 0xFu, 11u, 10u, 10u, false, false);
    p++;
    /* 3: IBNE vi1, vi0, -3 (target = 3 + 1 - 3 = 1) */
    prog[p * 2 + 0] = (0x29u << 25) | (1u << 16) | (0u << 11) | ((-3) & 0x7FF);
    prog[p * 2 + 1] = enc_us2(0x2Fu, 0u, 0u, 0u, false, false);
    p++;
    /* 4 (delay slot): IADDIU vi3, vi0, 10 */
    prog[p * 2 + 0] = (0x08u << 25) | (3u << 16) | (0u << 11) | 10u;
    prog[p * 2 + 1] = enc_us2(0x2Fu, 0u, 0u, 0u, false, false);
    p++;
    /* 5: SQ vf10, 0(vi3) */
    prog[p * 2 + 0] = (0x01u << 25) | (0xFu << 21) | (3u << 16) | (10u << 11) | 0u;
    prog[p * 2 + 1] = enc_us2(0x2Fu, 0u, 0u, 0u, false, false);
    p++;
    /* 6: XGKICK vi3 + E-bit */
    prog[p * 2 + 0] = (0x40u << 25) | (3u << 11) | ((0x6Cu >> 2) << 6) | 0x3Cu | (0x6Cu & 3u);
    prog[p * 2 + 1] = enc_us2(0x2Fu, 0u, 0u, 0u, false, true);
    p++;
    /* 7 (E-bit delay slot): NOP */
    prog[p * 2 + 0] = l_nop();
    prog[p * 2 + 1] = enc_us2(0x2Fu, 0u, 0u, 0u, false, false);
    p++;

    vvu_load_micro(&vu, 0u, prog, (size_t)p * 8u);
    uint32_t cycles = vvu_run(&vu, 0u, 1000u);
    assert(cycles > 0u && cycles < 100u);
    assert(nearf(vu.vf[10].x, 28.0f, 1e-5f));
    assert(nearf(vu.vf[10].y, 32.0f, 1e-5f));
    assert(nearf(vu.vf[10].z, 36.0f, 1e-5f));
    assert(nearf(vu.vf[10].w, 40.0f, 1e-5f));
    assert(g_kick_count == 1u);

    VvuVec4 kicked;
    memcpy(&kicked, g_kick_words, 16u);
    assert(nearf(kicked.x, 28.0f, 1e-5f) && nearf(kicked.w, 40.0f, 1e-5f));
}

int main(void) {
    test_vector_alu_and_clip();
    test_loop_delay_slot_and_xgkick();
    printf("[VitaVU] test_vvu_exec PASS\n");
    return 0;
}
