/* SPDX-License-Identifier: MIT */
#include <vitavu/vitavu.h>
#include "test_vu1_aot.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint8_t data[256];
    size_t  qwords;
    uint32_t kicks;
} KickCapture;

static size_t capture_gif(const void *qwords, size_t max_qwords, void *user) {
    KickCapture *cap = (KickCapture *)user;
    cap->kicks++;
    /* 1 GIFtag + 3 verts * 3 qwords = 10 qwords */
    size_t take = (max_qwords < 10u) ? max_qwords : 10u;
    memcpy(cap->data, qwords, take * 16u);
    cap->qwords = take;
    return take;
}

static void setup_scene_vumem(VvuUnit *vu) {
    /* 4x4 perspective-like test matrix */
    VvuVec4 m[4] = {
        { .f = { 1.5f, 0.0f, 0.0f, 0.0f } },
        { .f = { 0.0f, 1.5f, 0.0f, 0.0f } },
        { .f = { 0.0f, 0.0f, 0.5f, 0.5f } },
        { .f = { 0.0f, 0.0f, 1.0f, 2.0f } },
    };
    VvuVec4 scale  = { .f = { 320.0f, -224.0f, 100000.0f, 0.0f } };
    VvuVec4 center = { .f = { 320.0f,  224.0f, 500000.0f, 0.0f } };
    uint32_t hdr[4] = { 3u, 16u, 32u, 0u }; /* 3 verts, in=16, out=32 */

    vvu_load_data(vu, 0u, m, sizeof(m));
    vvu_load_data(vu, 4u, &scale, 16u);
    vvu_load_data(vu, 5u, &center, 16u);
    vvu_load_data(vu, 6u, hdr, 16u);

    /* Dummy GIFtag at qw 32 */
    uint32_t giftag[4] = { 0x00008003u, 0x30000000u, 0x00000412u, 0x00000000u };
    vvu_load_data(vu, 32u, giftag, 16u);

    /* 3 vertices at qw 16..24 (STQ_in, RGBA, POS) */
    VvuVec4 verts[9] = {
        { .f = { 0.0f, 0.0f, 1.0f, 0.0f } }, { .u = { 0x80, 0x20, 0x20, 0x80 } }, { .f = { -1.0f, -1.0f, 1.0f, 1.0f } },
        { .f = { 1.0f, 0.0f, 1.0f, 0.0f } }, { .u = { 0x20, 0x80, 0x20, 0x80 } }, { .f = {  1.0f, -1.0f, 1.0f, 1.0f } },
        { .f = { 0.5f, 1.0f, 1.0f, 0.0f } }, { .u = { 0x20, 0x20, 0x80, 0x80 } }, { .f = {  0.0f,  1.0f, 1.0f, 1.0f } },
    };
    vvu_load_data(vu, 16u, verts, sizeof(verts));
}

int main(void) {
    VvuUnit vu_interp, vu_aot;
    KickCapture cap_interp, cap_aot;
    memset(&cap_interp, 0, sizeof(cap_interp));
    memset(&cap_aot, 0, sizeof(cap_aot));

    vvu_init(&vu_interp, VVU_UNIT_1);
    vvu_set_gif_callback(&vu_interp, capture_gif, &cap_interp);
    vvu_load_micro(&vu_interp, 0u, test_vu1_micro_bytes, sizeof(test_vu1_micro_bytes));
    setup_scene_vumem(&vu_interp);

    vvu_init(&vu_aot, VVU_UNIT_1);
    vvu_set_gif_callback(&vu_aot, capture_gif, &cap_aot);
    vvu_load_micro(&vu_aot, 0u, test_vu1_micro_bytes, sizeof(test_vu1_micro_bytes));
    assert(test_vu1_register_aot(&vu_aot));
    setup_scene_vumem(&vu_aot);

    uint32_t c_interp = vvu_run(&vu_interp, 0u, 10000u);
    uint32_t c_aot    = vvu_run(&vu_aot, 0u, 10000u);

    assert(c_interp == c_aot);
    assert(vu_interp.stats.interp_runs == 1u && vu_interp.stats.aot_hits == 0u);
    assert(vu_aot.stats.aot_hits == 1u && vu_aot.stats.interp_runs == 0u);
    assert(cap_interp.kicks == 1u && cap_aot.kicks == 1u);
    assert(cap_interp.qwords == 10u && cap_aot.qwords == 10u);

    /* Bit-exact parity between VLIW interpreter and AOT-lifted C/NEON function! */
    assert(memcmp(cap_interp.data, cap_aot.data, 10u * 16u) == 0);

    /* Sanity check transformed vertex 0: pos=(-1,-1,1,1) -> clip=(-1.5,-1.5,1.5,2.5) -> q=0.4 */
    /* screen.x = -1.5 * 0.4 * 320 + 320 = 128.0 -> FTOI4 = 2048 */
    /* screen.y = -1.5 * 0.4 * -224 + 224 = 358.4 -> FTOI4 = 5734 */
    int32_t xyz0[4];
    memcpy(xyz0, cap_aot.data + 3u * 16u, 16u);
    assert(xyz0[0] == 2048);
    assert(xyz0[1] == 5734 || xyz0[1] == 5735);
    assert(xyz0[2] == 560000);

    printf("[VitaVU] test_vvu_recomp PASS (cycles=%u, bit-exact AOT vs VLIW parity!)\n", c_aot);
    return 0;
}
