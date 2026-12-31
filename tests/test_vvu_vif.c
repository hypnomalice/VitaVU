/* SPDX-License-Identifier: MIT */
#include <vitavu/vitavu.h>

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t vif_code(uint8_t cmd, uint8_t num, uint16_t imm) {
    return ((uint32_t)cmd << 24) | ((uint32_t)num << 16) | (uint32_t)imm;
}

static size_t g_direct_qws = 0;
static size_t test_direct_cb(const void *qwords, size_t max_qwords, void *user) {
    (void)qwords; (void)user;
    g_direct_qws += max_qwords;
    return max_qwords;
}

static uint16_t g_last_mark = 0;
static void test_mark_cb(uint16_t m, void *user) {
    (void)user;
    g_last_mark = m;
}

int main(void) {
    VvuUnit vu;
    VvuVif vif;
    vvu_init(&vu, VVU_UNIT_1);
    vvu_vif_init(&vif, &vu);
    vvu_vif_set_gif_callback(&vif, test_direct_cb, NULL);
    vvu_vif_set_mark_callback(&vif, test_mark_cb, NULL);

    /* Configure double-buffering BASE=100, OFFSET=200, STCYCL WL=1, CL=2 (skipping write) */
    uint32_t stream1[64];
    size_t n = 0;
    stream1[n++] = vif_code(0x07u, 0u, 0xCAFEu);             /* MARK 0xCAFE */
    stream1[n++] = vif_code(0x03u, 0u, 100u);                /* BASE 100 */
    stream1[n++] = vif_code(0x02u, 0u, 200u);                /* OFFSET 200 -> tops=100 */
    stream1[n++] = vif_code(0x01u, 0u, (1u << 8) | 2u);      /* STCYCL wl=1, cl=2 */

    /* UNPACK V4_32 (cmd=0x6C) 2 qwords to FLG+addr=0 (so addr=100 and 102!) */
    stream1[n++] = vif_code(0x6Cu, 2u, 0x8000u | 0u);
    stream1[n++] = 0x3F800000u; stream1[n++] = 0x40000000u; stream1[n++] = 0x40400000u; stream1[n++] = 0x40800000u;
    stream1[n++] = 0x40A00000u; stream1[n++] = 0x40C00000u; stream1[n++] = 0x40E00000u; stream1[n++] = 0x41000000u;

    /* Reset STCYCL WL=1, CL=1; UNPACK V4_8 unsigned (cmd=0x6E, USN=0x4000) to addr=10 */
    stream1[n++] = vif_code(0x01u, 0u, (1u << 8) | 1u);
    stream1[n++] = vif_code(0x6Eu, 1u, 0x4000u | 10u);
    stream1[n++] = 0x80402010u; /* {0x10, 0x20, 0x40, 0x80} */

    /* UNPACK V4_5 (cmd=0x6F) 2 pixels to addr=12 */
    stream1[n++] = vif_code(0x6Fu, 2u, 12u);
    uint16_t p0 = (uint16_t)(31u | (15u << 5) | (7u << 10) | (1u << 15));
    uint16_t p1 = (uint16_t)(1u  | (2u  << 5) | (3u << 10) | (0u << 15));
    stream1[n++] = (uint32_t)p0 | ((uint32_t)p1 << 16);

    /* DIRECT 2 qwords (GIF Path 2) */
    stream1[n++] = vif_code(0x50u, 0u, 2u);
    for (int i = 0; i < 8; ++i) stream1[n++] = 0x11223344u + (uint32_t)i;

    /* Feed split across odd chunks to verify streaming parser across DMA tags */
    vvu_vif_feed(&vif, stream1, 7u);
    vvu_vif_feed(&vif, stream1 + 7u, n - 7u);

    assert(g_last_mark == 0xCAFEu);
    assert(g_direct_qws == 2u);

    VvuVec4 q0, q2;
    vvu_read_data(&vu, 100u, &q0, 16u);
    vvu_read_data(&vu, 102u, &q2, 16u);
    assert(fabsf(q0.x - 1.0f) < 1e-6f && fabsf(q0.w - 4.0f) < 1e-6f);
    assert(fabsf(q2.x - 5.0f) < 1e-6f && fabsf(q2.w - 8.0f) < 1e-6f);

    uint32_t u8[4];
    vvu_read_data(&vu, 10u, u8, 16u);
    assert(u8[0] == 0x10u && u8[1] == 0x20u && u8[2] == 0x40u && u8[3] == 0x80u);

    uint32_t v45[4];
    vvu_read_data(&vu, 12u, v45, 16u);
    assert(v45[0] == (31u << 3) && v45[1] == (15u << 3) && v45[2] == (7u << 3) && v45[3] == 0x80u);

    vvu_vif_shutdown(&vif);
    printf("[VitaVU] test_vvu_vif PASS\n");
    return 0;
}
