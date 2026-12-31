/* SPDX-License-Identifier: MIT */
#include "vitavu/vvu_exec.h"

#include <math.h>
#include <string.h>

#if defined(__ARM_NEON)
#include <arm_neon.h>
#endif

static inline uint32_t f2u(float f) {
    uint32_t u;
    memcpy(&u, &f, sizeof(u));
    return u;
}

static inline float u2f(uint32_t u) {
    float f;
    memcpy(&f, &u, sizeof(f));
    return f;
}

static inline int16_t sext11(uint32_t v) {
    return (int16_t)((v & 0x400u) ? (v | 0xF800u) : (v & 0x3FFu));
}

static inline int16_t sext5(uint32_t v) {
    return (int16_t)((v & 0x10u) ? (v | 0xFFE0u) : (v & 0x0Fu));
}

/* Dest bit order in PS2 VU encoding: bit3=X(0), bit2=Y(1), bit1=Z(2), bit0=W(3) */
static inline void write_vf_masked(VvuUnit *vu, uint32_t reg, uint32_t dest, const VvuVec4 *val) {
    if (reg == 0u) return; /* VF0 is hardwired {0,0,0,1} */
    VvuVec4 *d = &vu->vf[reg & 31u];
#if defined(__ARM_NEON)
    if (dest == 0xFu) {
        vst1q_f32(d->f, vld1q_f32(val->f));
        return;
    }
#endif
    if (dest & 8u) d->f[0] = val->f[0];
    if (dest & 4u) d->f[1] = val->f[1];
    if (dest & 2u) d->f[2] = val->f[2];
    if (dest & 1u) d->f[3] = val->f[3];
}

static inline void write_acc_masked(VvuUnit *vu, uint32_t dest, const VvuVec4 *val) {
#if defined(__ARM_NEON)
    if (dest == 0xFu) {
        vst1q_f32(vu->acc.f, vld1q_f32(val->f));
        return;
    }
#endif
    if (dest & 8u) vu->acc.f[0] = val->f[0];
    if (dest & 4u) vu->acc.f[1] = val->f[1];
    if (dest & 2u) vu->acc.f[2] = val->f[2];
    if (dest & 1u) vu->acc.f[3] = val->f[3];
}

static inline void write_vi(VvuUnit *vu, uint32_t reg, uint16_t val) {
    if ((reg & 15u) != 0u) {
        vu->vi[reg & 15u] = val;
    }
}

static inline void update_mac_flags(VvuUnit *vu, uint32_t dest, const VvuVec4 *res) {
    uint32_t m = 0u;
    for (int lane = 0; lane < 4; ++lane) {
        if (!(dest & (8u >> lane))) continue;
        float v = res->f[lane];
        uint32_t u = f2u(v);
        if ((u & 0x7FFFFFFFu) == 0u) {
            m |= (8u >> lane); /* Zx..Zw */
        }
        if (u & 0x80000000u) {
            m |= (0x80u >> lane); /* Sx..Sw */
        }
    }
    vu->mac_flag = m;
    if (m & 0x0Fu) vu->status_flag |= 0x01u;
    if (m & 0xF0u) vu->status_flag |= 0x02u;
}

static inline VvuVec4 v_add(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vaddq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = a->f[i] + b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_sub(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vsubq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = a->f[i] - b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_mul(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmulq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = a->f[i] * b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_madd(const VvuVec4 *acc, const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmlaq_f32(vld1q_f32(acc->f), vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = acc->f[i] + a->f[i] * b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_msub(const VvuVec4 *acc, const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmlsq_f32(vld1q_f32(acc->f), vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = acc->f[i] - a->f[i] * b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_dup(float s) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vdupq_n_f32(s));
#else
    r.f[0] = r.f[1] = r.f[2] = r.f[3] = s;
#endif
    return r;
}

static inline VvuVec4 v_max(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmaxq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = (a->f[i] > b->f[i]) ? a->f[i] : b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_min(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vminq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = (a->f[i] < b->f[i]) ? a->f[i] : b->f[i];
#endif
    return r;
}

static inline VvuVec4 v_abs(const VvuVec4 *a) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vabsq_f32(vld1q_f32(a->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = fabsf(a->f[i]);
#endif
    return r;
}

/* =========================================================================
 * Public Helpers
 * ========================================================================= */

uint64_t vvu_hash_micro(const void *data, size_t byte_len) {
    const uint8_t *p = (const uint8_t *)data;
    uint64_t h = 14695981039346656037ull;
    for (size_t i = 0; i < byte_len; ++i) {
        h ^= (uint64_t)p[i];
        h *= 1099511628211ull;
    }
    return h;
}

void vvu_reset_regs(VvuUnit *vu) {
    if (!vu) return;
    memset(vu->vf, 0, sizeof(vu->vf));
    vu->vf[0].x = 0.0f;
    vu->vf[0].y = 0.0f;
    vu->vf[0].z = 0.0f;
    vu->vf[0].w = 1.0f;
    memset(&vu->acc, 0, sizeof(vu->acc));
    memset(vu->vi, 0, sizeof(vu->vi));
    vu->q           = 1.0f;
    vu->p           = 0.0f;
    vu->i_reg       = 0.0f;
    vu->r_reg       = 0x3F800000u; /* 1.0f */
    vu->mac_flag    = 0u;
    vu->status_flag = 0u;
    vu->clip_flag   = 0u;
    vu->tpc         = 0u;
    vu->top         = 0u;
    vu->itop        = 0u;
    vu->running     = false;
}

void vvu_init(VvuUnit *vu, VvuUnitId id) {
    if (!vu) return;
    memset(vu, 0, sizeof(*vu));
    vu->id           = id;
    vu->micro_size   = (id == VVU_UNIT_0) ? VVU_VU0_MICRO_BYTES : VVU_VU1_MICRO_BYTES;
    vu->data_size    = (id == VVU_UNIT_0) ? VVU_VU0_DATA_BYTES  : VVU_VU1_DATA_BYTES;
    vu->data_qw_mask = (vu->data_size / 16u) - 1u;
    vvu_reset_regs(vu);
}

void vvu_set_gif_callback(VvuUnit *vu, VvuGifKickFn cb, void *user_data) {
    if (!vu) return;
    vu->gif_kick = cb;
    vu->gif_user = user_data;
}

void vvu_load_micro(VvuUnit *vu, uint32_t byte_addr, const void *src, size_t byte_len) {
    if (!vu || !src || byte_len == 0u) return;
    const uint8_t *s = (const uint8_t *)src;
    uint32_t mask = vu->micro_size - 1u;
    for (size_t i = 0; i < byte_len; ++i) {
        vu->micro_mem[(byte_addr + (uint32_t)i) & mask] = s[i];
    }
}

void vvu_load_data(VvuUnit *vu, uint32_t qw_addr, const void *src, size_t byte_len) {
    if (!vu || !src || byte_len == 0u) return;
    const uint8_t *s = (const uint8_t *)src;
    uint32_t byte_addr = (qw_addr & vu->data_qw_mask) * 16u;
    uint32_t mask = vu->data_size - 1u;
    for (size_t i = 0; i < byte_len; ++i) {
        vu->data_mem[(byte_addr + (uint32_t)i) & mask] = s[i];
    }
}

void vvu_read_data(const VvuUnit *vu, uint32_t qw_addr, void *dst, size_t byte_len) {
    if (!vu || !dst || byte_len == 0u) return;
    uint8_t *d = (uint8_t *)dst;
    uint32_t byte_addr = (qw_addr & vu->data_qw_mask) * 16u;
    uint32_t mask = vu->data_size - 1u;
    for (size_t i = 0; i < byte_len; ++i) {
        d[i] = vu->data_mem[(byte_addr + (uint32_t)i) & mask];
    }
}

bool vvu_register_aot(VvuUnit *vu, uint32_t start_pc, uint64_t hash, uint32_t byte_len, VvuAotFn fn) {
    if (!vu || !fn || vu->aot_count >= VVU_MAX_AOT_ENTRIES) return false;
    VvuAotEntry *e = &vu->aot_table[vu->aot_count++];
    e->start_pc = start_pc;
    e->hash     = hash;
    e->byte_len = byte_len;
    e->fn       = fn;
    return true;
}

void vvu_set_force_interpreter(VvuUnit *vu, bool force_interp) {
    if (vu) vu->force_interpreter = force_interp;
}

void vvu_clip_w(VvuUnit *vu, const VvuVec4 *fs, float w_val) {
    float w = fabsf(w_val);
    uint32_t c = 0u;
    if (fs->x >  w) c |= 0x01u;
    if (fs->x < -w) c |= 0x02u;
    if (fs->y >  w) c |= 0x04u;
    if (fs->y < -w) c |= 0x08u;
    if (fs->z >  w) c |= 0x10u;
    if (fs->z < -w) c |= 0x20u;
    vu->clip_flag = ((vu->clip_flag << 6) | c) & 0xFFFFFFu;
}

float vvu_rnext(VvuUnit *vu) {
    uint32_t x = (vu->r_reg >> 4) & 1u;
    uint32_t y = (vu->r_reg >> 22) & 1u;
    vu->r_reg = ((vu->r_reg << 1) ^ (x ^ y)) & 0x7FFFFFu;
    vu->r_reg |= 0x3F800000u;
    return u2f(vu->r_reg);
}

void vvu_xgkick(VvuUnit *vu, uint16_t qw_addr) {
    if (!vu) return;
    vu->stats.xgkick_calls++;
    if (!vu->gif_kick) return;
    uint32_t qw = (uint32_t)qw_addr & vu->data_qw_mask;
    uint32_t total_qws = vu->data_size / 16u;
    /* Handle wraparound cleanly if packet starts near end of VuMem */
    size_t avail = total_qws - qw;
    size_t consumed = vu->gif_kick(&vu->data_mem[qw * 16u], avail, vu->gif_user);
    vu->stats.xgkick_qwords += consumed;
}

/* =========================================================================
 * Upper Instruction Execution (Simultaneous Dual-Issue Safe)
 * ========================================================================= */

typedef struct {
    bool     write_vf;
    bool     write_acc;
    bool     update_mac;
    uint32_t reg;
    uint32_t dest;
    VvuVec4  val;
} VvuUpperWrite;

static void decode_exec_upper(VvuUnit *vu, uint32_t upper, VvuUpperWrite *out_wr) {
    out_wr->write_vf   = false;
    out_wr->write_acc  = false;
    out_wr->update_mac = false;

    uint32_t dest = (upper >> 21) & 0xFu;
    uint32_t ft   = (upper >> 16) & 0x1Fu;
    uint32_t fs   = (upper >> 11) & 0x1Fu;
    uint32_t fd   = (upper >>  6) & 0x1Fu;
    uint32_t op   = upper & 0x3Fu;

    const VvuVec4 *vfs = &vu->vf[fs];
    const VvuVec4 *vft = &vu->vf[ft];
    VvuVec4 res;
    memset(&res, 0, sizeof(res));

    if (op <= 0x1Bu) {
        uint32_t bc = op & 3u;
        VvuVec4 bvec = v_dup(vft->f[bc]);
        switch (op >> 2) {
            case 0: res = v_add(vfs, &bvec); break;               /* ADDbc */
            case 1: res = v_sub(vfs, &bvec); break;               /* SUBbc */
            case 2: res = v_madd(&vu->acc, vfs, &bvec); break;    /* MADDbc */
            case 3: res = v_msub(&vu->acc, vfs, &bvec); break;    /* MSUBbc */
            case 4: res = v_max(vfs, &bvec); break;               /* MAXbc */
            case 5: res = v_min(vfs, &bvec); break;               /* MINIbc */
            case 6: res = v_mul(vfs, &bvec); break;               /* MULbc */
            default: break;
        }
        out_wr->write_vf   = true;
        out_wr->update_mac = ((op >> 2) != 4u && (op >> 2) != 5u);
        out_wr->reg        = fd;
        out_wr->dest       = dest;
        out_wr->val        = res;
        return;
    }

    if (op < 0x3Cu) {
        VvuVec4 qvec = v_dup(vu->q);
        VvuVec4 ivec = v_dup(vu->i_reg);
        bool mac = true;
        switch (op) {
            case 0x1C: res = v_mul(vfs, &qvec); break;            /* MULq */
            case 0x1D: res = v_max(vfs, &ivec); mac = false; break; /* MAXi */
            case 0x1E: res = v_mul(vfs, &ivec); break;            /* MULi */
            case 0x1F: res = v_min(vfs, &ivec); mac = false; break; /* MINIi */
            case 0x20: res = v_add(vfs, &qvec); break;            /* ADDq */
            case 0x21: res = v_madd(&vu->acc, vfs, &qvec); break; /* MADDq */
            case 0x22: res = v_add(vfs, &ivec); break;            /* ADDi */
            case 0x23: res = v_madd(&vu->acc, vfs, &ivec); break; /* MADDi */
            case 0x24: res = v_sub(vfs, &qvec); break;            /* SUBq */
            case 0x25: res = v_msub(&vu->acc, vfs, &qvec); break; /* MSUBq */
            case 0x26: res = v_sub(vfs, &ivec); break;            /* SUBi */
            case 0x27: res = v_msub(&vu->acc, vfs, &ivec); break; /* MSUBi */
            case 0x28: res = v_add(vfs, vft); break;              /* ADD */
            case 0x29: res = v_madd(&vu->acc, vfs, vft); break;   /* MADD */
            case 0x2A: res = v_mul(vfs, vft); break;              /* MUL */
            case 0x2B: res = v_max(vfs, vft); mac = false; break; /* MAX */
            case 0x2C: res = v_sub(vfs, vft); break;              /* SUB */
            case 0x2D: res = v_msub(&vu->acc, vfs, vft); break;   /* MSUB */
            case 0x2E: /* OPMSUB */
                res.x = vu->acc.x - vfs->y * vft->z;
                res.y = vu->acc.y - vfs->z * vft->x;
                res.z = vu->acc.z - vfs->x * vft->y;
                res.w = 0.0f;
                dest  = 0xEu; /* xyz */
                break;
            case 0x2F: res = v_min(vfs, vft); mac = false; break; /* MINI */
            default:
                return;
        }
        out_wr->write_vf   = true;
        out_wr->update_mac = mac;
        out_wr->reg        = fd;
        out_wr->dest       = dest;
        out_wr->val        = res;
        return;
    }

    /* SPECIAL2 (op == 0x3C..0x3F) */
    uint32_t s2 = (((upper >> 6) & 0x1Fu) << 2) | (upper & 0x03u);
    if (s2 <= 0x0Fu) {
        uint32_t bc = s2 & 3u;
        VvuVec4 bvec = v_dup(vft->f[bc]);
        switch (s2 >> 2) {
            case 0: res = v_add(vfs, &bvec); break;               /* ADDAx..w */
            case 1: res = v_sub(vfs, &bvec); break;               /* SUBAx..w */
            case 2: res = v_madd(&vu->acc, vfs, &bvec); break;    /* MADDAx..w */
            case 3: res = v_msub(&vu->acc, vfs, &bvec); break;    /* MSUBAx..w */
            default: break;
        }
        out_wr->write_acc  = true;
        out_wr->update_mac = true;
        out_wr->dest       = dest;
        out_wr->val        = res;
        return;
    }

    if (s2 >= 0x10u && s2 <= 0x17u) {
        static const float k_itof[4] = { 1.0f, 1.0f / 16.0f, 1.0f / 4096.0f, 1.0f / 32768.0f };
        static const float k_ftoi[4] = { 1.0f, 16.0f, 4096.0f, 32768.0f };
        if (s2 <= 0x13u) {
            float sc = k_itof[s2 - 0x10u];
            for (int i = 0; i < 4; ++i) res.f[i] = (float)vfs->s[i] * sc;
        } else {
            float sc = k_ftoi[s2 - 0x14u];
            for (int i = 0; i < 4; ++i) res.s[i] = (int32_t)(vfs->f[i] * sc);
        }
        out_wr->write_vf = true;
        out_wr->reg      = ft; /* FTOI/ITOF write to ft! */
        out_wr->dest     = dest;
        out_wr->val      = res;
        return;
    }

    if (s2 >= 0x18u && s2 <= 0x1Bu) {
        VvuVec4 bvec = v_dup(vft->f[s2 & 3u]);
        out_wr->write_acc  = true;
        out_wr->update_mac = true;
        out_wr->dest       = dest;
        out_wr->val        = v_mul(vfs, &bvec);
        return;
    }

    VvuVec4 qvec = v_dup(vu->q);
    VvuVec4 ivec = v_dup(vu->i_reg);
    switch (s2) {
        case 0x1C: /* MULAq */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_mul(vfs, &qvec);
            break;
        case 0x1D: /* ABS */
            out_wr->write_vf = true; out_wr->reg = ft;
            out_wr->dest = dest; out_wr->val = v_abs(vfs);
            break;
        case 0x1E: /* MULAi */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_mul(vfs, &ivec);
            break;
        case 0x1F: /* CLIPw.xyz */
            vvu_clip_w(vu, vfs, vft->w);
            break;
        case 0x20: /* ADDAq */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_add(vfs, &qvec);
            break;
        case 0x21: /* MADDAq */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_madd(&vu->acc, vfs, &qvec);
            break;
        case 0x22: /* ADDAi */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_add(vfs, &ivec);
            break;
        case 0x23: /* MADDAi */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_madd(&vu->acc, vfs, &ivec);
            break;
        case 0x24: /* SUBAq */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_sub(vfs, &qvec);
            break;
        case 0x25: /* MSUBAq */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_msub(&vu->acc, vfs, &qvec);
            break;
        case 0x26: /* SUBAi */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_sub(vfs, &ivec);
            break;
        case 0x27: /* MSUBAi */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_msub(&vu->acc, vfs, &ivec);
            break;
        case 0x28: /* ADDA */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_add(vfs, vft);
            break;
        case 0x29: /* MADDA */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_madd(&vu->acc, vfs, vft);
            break;
        case 0x2A: /* MULA */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_mul(vfs, vft);
            break;
        case 0x2C: /* SUBA */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_sub(vfs, vft);
            break;
        case 0x2D: /* MSUBA */
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = dest; out_wr->val = v_msub(&vu->acc, vfs, vft);
            break;
        case 0x2E: /* OPMULA */
            res.x = vfs->y * vft->z;
            res.y = vfs->z * vft->x;
            res.z = vfs->x * vft->y;
            res.w = 0.0f;
            out_wr->write_acc = true; out_wr->update_mac = true;
            out_wr->dest = 0xEu; out_wr->val = res;
            break;
        case 0x2F: /* NOP */
        default:
            break;
    }
}

static void commit_upper_write(VvuUnit *vu, const VvuUpperWrite *wr) {
    if (wr->write_vf) {
        write_vf_masked(vu, wr->reg, wr->dest, &wr->val);
    } else if (wr->write_acc) {
        write_acc_masked(vu, wr->dest, &wr->val);
    }
    if (wr->update_mac) {
        update_mac_flags(vu, wr->dest, &wr->val);
    }
}

/* =========================================================================
 * Lower Instruction Execution
 * ========================================================================= */

typedef struct {
    bool     take_branch;
    uint16_t target_pc;
} VvuBranchOut;

static void exec_lower(VvuUnit *vu, uint32_t lower, uint16_t cur_pc, VvuBranchOut *br) {
    br->take_branch = false;
    br->target_pc   = 0u;

    uint32_t hi7  = (lower >> 25) & 0x7Fu;
    uint32_t dest = (lower >> 21) & 0xFu;
    uint32_t ft   = (lower >> 16) & 0x1Fu;
    uint32_t fs   = (lower >> 11) & 0x1Fu;
    uint32_t it   = ft & 0xFu;
    uint32_t is   = fs & 0xFu;
    uint32_t id   = (lower >>  6) & 0xFu;
    int16_t  i11  = sext11(lower & 0x7FFu);

    switch (hi7) {
        case 0x00: { /* LQ */
            uint32_t addr = (uint32_t)((int32_t)vu->vi[is] + i11) & vu->data_qw_mask;
            VvuVec4 v;
            memcpy(&v, &vu->data_mem[addr * 16u], 16u);
            write_vf_masked(vu, ft, dest, &v);
            break;
        }
        case 0x01: { /* SQ */
            uint32_t addr = (uint32_t)((int32_t)vu->vi[it] + i11) & vu->data_qw_mask;
            VvuVec4 dst;
            memcpy(&dst, &vu->data_mem[addr * 16u], 16u);
            if (dest & 8u) dst.f[0] = vu->vf[fs].f[0];
            if (dest & 4u) dst.f[1] = vu->vf[fs].f[1];
            if (dest & 2u) dst.f[2] = vu->vf[fs].f[2];
            if (dest & 1u) dst.f[3] = vu->vf[fs].f[3];
            memcpy(&vu->data_mem[addr * 16u], &dst, 16u);
            break;
        }
        case 0x04: { /* ILW */
            uint32_t addr = (uint32_t)((int32_t)vu->vi[is] + i11) & vu->data_qw_mask;
            uint32_t q[4];
            memcpy(q, &vu->data_mem[addr * 16u], 16u);
            uint16_t val = 0u;
            if (dest & 8u)      val = (uint16_t)q[0];
            else if (dest & 4u) val = (uint16_t)q[1];
            else if (dest & 2u) val = (uint16_t)q[2];
            else if (dest & 1u) val = (uint16_t)q[3];
            write_vi(vu, it, val);
            break;
        }
        case 0x05: { /* ISW */
            uint32_t addr = (uint32_t)((int32_t)vu->vi[is] + i11) & vu->data_qw_mask;
            uint32_t q[4];
            memcpy(q, &vu->data_mem[addr * 16u], 16u);
            uint32_t val = (uint32_t)vu->vi[it];
            if (dest & 8u) q[0] = val;
            if (dest & 4u) q[1] = val;
            if (dest & 2u) q[2] = val;
            if (dest & 1u) q[3] = val;
            memcpy(&vu->data_mem[addr * 16u], q, 16u);
            break;
        }
        case 0x08: { /* IADDIU */
            uint16_t imm15 = (uint16_t)((lower & 0x7FFu) | (((lower >> 21) & 0xFu) << 11));
            write_vi(vu, it, (uint16_t)(vu->vi[is] + imm15));
            break;
        }
        case 0x09: { /* ISUBIU */
            uint16_t imm15 = (uint16_t)((lower & 0x7FFu) | (((lower >> 21) & 0xFu) << 11));
            write_vi(vu, it, (uint16_t)(vu->vi[is] - imm15));
            break;
        }
        case 0x10: /* FCEQ */
            write_vi(vu, 1u, (vu->clip_flag == (lower & 0xFFFFFFu)) ? 1u : 0u);
            break;
        case 0x11: /* FCSET */
            vu->clip_flag = lower & 0xFFFFFFu;
            break;
        case 0x12: /* FCAND */
            write_vi(vu, 1u, ((vu->clip_flag & (lower & 0xFFFFFFu)) != 0u) ? 1u : 0u);
            break;
        case 0x13: /* FCOR */
            write_vi(vu, 1u, (((vu->clip_flag | (lower & 0xFFFFFFu)) & 0xFFFFFFu) == 0xFFFFFFu) ? 1u : 0u);
            break;
        case 0x14: /* FSEQ */
            write_vi(vu, it, ((vu->status_flag & 0xFFFu) == (lower & 0xFFFu)) ? 1u : 0u);
            break;
        case 0x15: /* FSSET */
            vu->status_flag = (vu->status_flag & 0x3Fu) | (lower & 0xFC0u);
            break;
        case 0x16: /* FSAND */
            write_vi(vu, it, (uint16_t)(vu->status_flag & (lower & 0xFFFu)));
            break;
        case 0x17: /* FSOR */
            write_vi(vu, it, (uint16_t)((vu->status_flag | (lower & 0xFFFu)) & 0xFFFu));
            break;
        case 0x18: /* FMEQ */
            write_vi(vu, it, (vu->mac_flag == vu->vi[is]) ? 1u : 0u);
            break;
        case 0x1A: /* FMAND */
            write_vi(vu, it, (uint16_t)(vu->mac_flag & vu->vi[is]));
            break;
        case 0x1B: /* FMOR */
            write_vi(vu, it, (uint16_t)(vu->mac_flag | vu->vi[is]));
            break;
        case 0x1C: /* FCGET */
            write_vi(vu, it, (uint16_t)(vu->clip_flag & 0xFFFu));
            break;
        case 0x20: /* B */
            br->take_branch = true;
            br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            break;
        case 0x21: /* BAL */
            write_vi(vu, it, (uint16_t)(cur_pc + 2u));
            br->take_branch = true;
            br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            break;
        case 0x24: /* JR */
            br->take_branch = true;
            br->target_pc   = vu->vi[is];
            break;
        case 0x25: /* JALR */
            write_vi(vu, it, (uint16_t)(cur_pc + 2u));
            br->take_branch = true;
            br->target_pc   = vu->vi[is];
            break;
        case 0x28: /* IBEQ */
            if (vu->vi[it] == vu->vi[is]) {
                br->take_branch = true;
                br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            }
            break;
        case 0x29: /* IBNE */
            if (vu->vi[it] != vu->vi[is]) {
                br->take_branch = true;
                br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            }
            break;
        case 0x2C: /* IBLTZ */
            if ((int16_t)vu->vi[is] < 0) {
                br->take_branch = true;
                br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            }
            break;
        case 0x2D: /* IBGTZ */
            if ((int16_t)vu->vi[is] > 0) {
                br->take_branch = true;
                br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            }
            break;
        case 0x2E: /* IBLEZ */
            if ((int16_t)vu->vi[is] <= 0) {
                br->take_branch = true;
                br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            }
            break;
        case 0x2F: /* IBGEZ */
            if ((int16_t)vu->vi[is] >= 0) {
                br->take_branch = true;
                br->target_pc   = (uint16_t)(cur_pc + 1 + i11);
            }
            break;
        case 0x40: { /* Extended Lower */
            uint32_t op6 = lower & 0x3Fu;
            switch (op6) {
                case 0x30: write_vi(vu, id, (uint16_t)(vu->vi[is] + vu->vi[it])); break; /* IADD */
                case 0x31: write_vi(vu, id, (uint16_t)(vu->vi[is] - vu->vi[it])); break; /* ISUB */
                case 0x32: write_vi(vu, it, (uint16_t)(vu->vi[is] + sext5((lower >> 6) & 0x1Fu))); break; /* IADDI */
                case 0x34: write_vi(vu, id, (uint16_t)(vu->vi[is] & vu->vi[it])); break; /* IAND */
                case 0x35: write_vi(vu, id, (uint16_t)(vu->vi[is] | vu->vi[it])); break; /* IOR */
                case 0x3C:
                case 0x3D:
                case 0x3E:
                case 0x3F: {
                    uint32_t s2  = (((lower >> 6) & 0x1Fu) << 2) | (lower & 0x03u);
                    uint32_t fsf = (lower >> 21) & 3u;
                    uint32_t ftf = (lower >> 23) & 3u;
                    switch (s2) {
                        case 0x30: /* MOVE */
                            write_vf_masked(vu, ft, dest, &vu->vf[fs]);
                            break;
                        case 0x31: { /* MR32 */
                            VvuVec4 rot;
                            rot.x = vu->vf[fs].y;
                            rot.y = vu->vf[fs].z;
                            rot.z = vu->vf[fs].w;
                            rot.w = vu->vf[fs].x;
                            write_vf_masked(vu, ft, dest, &rot);
                            break;
                        }
                        case 0x34: { /* LQI */
                            uint32_t addr = vu->vi[is] & vu->data_qw_mask;
                            VvuVec4 v;
                            memcpy(&v, &vu->data_mem[addr * 16u], 16u);
                            write_vf_masked(vu, ft, dest, &v);
                            write_vi(vu, is, (uint16_t)(vu->vi[is] + 1u));
                            break;
                        }
                        case 0x35: { /* SQI */
                            uint32_t addr = vu->vi[it] & vu->data_qw_mask;
                            VvuVec4 dst;
                            memcpy(&dst, &vu->data_mem[addr * 16u], 16u);
                            if (dest & 8u) dst.f[0] = vu->vf[fs].f[0];
                            if (dest & 4u) dst.f[1] = vu->vf[fs].f[1];
                            if (dest & 2u) dst.f[2] = vu->vf[fs].f[2];
                            if (dest & 1u) dst.f[3] = vu->vf[fs].f[3];
                            memcpy(&vu->data_mem[addr * 16u], &dst, 16u);
                            write_vi(vu, it, (uint16_t)(vu->vi[it] + 1u));
                            break;
                        }
                        case 0x36: { /* LQD */
                            uint16_t next_is = (uint16_t)(vu->vi[is] - 1u);
                            write_vi(vu, is, next_is);
                            uint32_t addr = next_is & vu->data_qw_mask;
                            VvuVec4 v;
                            memcpy(&v, &vu->data_mem[addr * 16u], 16u);
                            write_vf_masked(vu, ft, dest, &v);
                            break;
                        }
                        case 0x37: { /* SQD */
                            uint16_t next_it = (uint16_t)(vu->vi[it] - 1u);
                            write_vi(vu, it, next_it);
                            uint32_t addr = next_it & vu->data_qw_mask;
                            VvuVec4 dst;
                            memcpy(&dst, &vu->data_mem[addr * 16u], 16u);
                            if (dest & 8u) dst.f[0] = vu->vf[fs].f[0];
                            if (dest & 4u) dst.f[1] = vu->vf[fs].f[1];
                            if (dest & 2u) dst.f[2] = vu->vf[fs].f[2];
                            if (dest & 1u) dst.f[3] = vu->vf[fs].f[3];
                            memcpy(&vu->data_mem[addr * 16u], &dst, 16u);
                            break;
                        }
                        case 0x38: { /* DIV */
                            float num = vu->vf[fs].f[fsf];
                            float den = vu->vf[ft].f[ftf];
                            if (den == 0.0f) {
                                vu->status_flag |= 0x10u;
                                vu->q = ((f2u(num) ^ f2u(den)) & 0x80000000u) ? -3.4028234e38f : 3.4028234e38f;
                            } else {
                                vu->q = num / den;
                            }
                            break;
                        }
                        case 0x39: /* SQRT */
                            vu->q = sqrtf(fabsf(vu->vf[ft].f[ftf]));
                            break;
                        case 0x3A: { /* RSQRT */
                            float den = sqrtf(fabsf(vu->vf[ft].f[ftf]));
                            vu->q = (den == 0.0f) ? 3.4028234e38f : (vu->vf[fs].f[fsf] / den);
                            break;
                        }
                        case 0x3B: /* WAITQ */
                            break;
                        case 0x3C: /* MTIR */
                            write_vi(vu, it, (uint16_t)(vu->vf[fs].u[fsf] & 0xFFFFu));
                            break;
                        case 0x3D: { /* MFIR */
                            int32_t sx = (int32_t)(int16_t)vu->vi[is];
                            VvuVec4 v;
                            v.s[0] = v.s[1] = v.s[2] = v.s[3] = sx;
                            write_vf_masked(vu, ft, dest, &v);
                            break;
                        }
                        case 0x3E: { /* ILWR */
                            uint32_t addr = vu->vi[is] & vu->data_qw_mask;
                            uint32_t q[4];
                            memcpy(q, &vu->data_mem[addr * 16u], 16u);
                            uint16_t val = 0u;
                            if (dest & 8u)      val = (uint16_t)q[0];
                            else if (dest & 4u) val = (uint16_t)q[1];
                            else if (dest & 2u) val = (uint16_t)q[2];
                            else if (dest & 1u) val = (uint16_t)q[3];
                            write_vi(vu, it, val);
                            break;
                        }
                        case 0x3F: { /* ISWR */
                            uint32_t addr = vu->vi[is] & vu->data_qw_mask;
                            uint32_t q[4];
                            memcpy(q, &vu->data_mem[addr * 16u], 16u);
                            uint32_t val = (uint32_t)vu->vi[it];
                            if (dest & 8u) q[0] = val;
                            if (dest & 4u) q[1] = val;
                            if (dest & 2u) q[2] = val;
                            if (dest & 1u) q[3] = val;
                            memcpy(&vu->data_mem[addr * 16u], q, 16u);
                            break;
                        }
                        case 0x40: { /* RNEXT */
                            VvuVec4 v = v_dup(vvu_rnext(vu));
                            write_vf_masked(vu, ft, dest, &v);
                            break;
                        }
                        case 0x41: { /* RGET */
                            VvuVec4 v = v_dup(u2f(vu->r_reg));
                            write_vf_masked(vu, ft, dest, &v);
                            break;
                        }
                        case 0x42: /* RINIT */
                            vu->r_reg = 0x3F800000u | (vu->vf[fs].u[fsf] & 0x7FFFFFu);
                            break;
                        case 0x43: /* RXOR */
                            vu->r_reg = 0x3F800000u | ((vu->r_reg ^ vu->vf[fs].u[fsf]) & 0x7FFFFFu);
                            break;
                        case 0x64: { /* MFP */
                            VvuVec4 v = v_dup(vu->p);
                            write_vf_masked(vu, ft, dest, &v);
                            break;
                        }
                        case 0x68: /* XTOP */
                            write_vi(vu, it, vu->top);
                            break;
                        case 0x69: /* XITOP */
                            write_vi(vu, it, vu->itop);
                            break;
                        case 0x6C: /* XGKICK */
                            vvu_xgkick(vu, vu->vi[is]);
                            break;
                        case 0x70: /* ESADD */
                            vu->p = vu->vf[fs].x * vu->vf[fs].x +
                                    vu->vf[fs].y * vu->vf[fs].y +
                                    vu->vf[fs].z * vu->vf[fs].z;
                            break;
                        case 0x71: { /* ERSADD */
                            float s = vu->vf[fs].x * vu->vf[fs].x +
                                      vu->vf[fs].y * vu->vf[fs].y +
                                      vu->vf[fs].z * vu->vf[fs].z;
                            vu->p = (s == 0.0f) ? 3.4028234e38f : (1.0f / s);
                            break;
                        }
                        case 0x72: /* ELENG */
                            vu->p = sqrtf(vu->vf[fs].x * vu->vf[fs].x +
                                          vu->vf[fs].y * vu->vf[fs].y +
                                          vu->vf[fs].z * vu->vf[fs].z);
                            break;
                        case 0x73: { /* ERLENG */
                            float l = sqrtf(vu->vf[fs].x * vu->vf[fs].x +
                                            vu->vf[fs].y * vu->vf[fs].y +
                                            vu->vf[fs].z * vu->vf[fs].z);
                            vu->p = (l == 0.0f) ? 3.4028234e38f : (1.0f / l);
                            break;
                        }
                        case 0x74: /* EATANxy */
                            vu->p = atan2f(vu->vf[fs].y, vu->vf[fs].x);
                            break;
                        case 0x75: /* EATANxz */
                            vu->p = atan2f(vu->vf[fs].z, vu->vf[fs].x);
                            break;
                        case 0x76: /* ESUM */
                            vu->p = vu->vf[fs].x + vu->vf[fs].y + vu->vf[fs].z + vu->vf[fs].w;
                            break;
                        case 0x78: /* ERCPR */
                            vu->p = (vu->vf[fs].f[fsf] == 0.0f) ? 3.4028234e38f : (1.0f / vu->vf[fs].f[fsf]);
                            break;
                        case 0x79: /* ESQRT */
                            vu->p = sqrtf(fabsf(vu->vf[fs].f[fsf]));
                            break;
                        case 0x7A: { /* ERSQRT */
                            float s = sqrtf(fabsf(vu->vf[fs].f[fsf]));
                            vu->p = (s == 0.0f) ? 3.4028234e38f : (1.0f / s);
                            break;
                        }
                        case 0x7B: /* ESIN */
                            vu->p = sinf(vu->vf[fs].f[fsf]);
                            break;
                        case 0x7C: /* EATAN */
                            vu->p = atanf(vu->vf[fs].f[fsf]);
                            break;
                        case 0x7D: /* EEXP */
                            vu->p = expf(-vu->vf[fs].f[fsf]);
                            break;
                        case 0x7F: /* WAITP */
                        default:
                            break;
                    }
                    break;
                }
                default:
                    break;
            }
            break;
        }
        default:
            break;
    }
}

/* =========================================================================
 * Main Execution Loop & Macro Mode Entry Points
 * ========================================================================= */

void vvu_macro_exec_upper(VvuUnit *vu, uint32_t upper) {
    if (!vu) return;
    VvuUpperWrite wr;
    decode_exec_upper(vu, upper, &wr);
    commit_upper_write(vu, &wr);
}

void vvu_macro_exec_lower(VvuUnit *vu, uint32_t lower) {
    if (!vu) return;
    VvuBranchOut br;
    exec_lower(vu, lower, vu->tpc, &br);
}

static uint32_t run_interpreter(VvuUnit *vu, uint32_t max_cycles) {
    uint32_t pc_mask = (vu->micro_size / 8u) - 1u;
    uint32_t cycles  = 0u;
    bool     pending_branch = false;
    uint16_t branch_target  = 0u;
    bool     pending_end    = false;

    vu->running = true;
    vu->stats.interp_runs++;

    while (cycles < max_cycles) {
        uint16_t pc = (uint16_t)(vu->tpc & pc_mask);
        uint32_t pair[2];
        memcpy(pair, &vu->micro_mem[(uint32_t)pc * 8u], 8u);
        uint32_t lower = pair[0];
        uint32_t upper = pair[1];

        bool i_bit = (upper & 0x80000000u) != 0u;
        bool e_bit = (upper & 0x40000000u) != 0u;

        /* Simultaneous dual-issue: decode/evaluate upper from old state first */
        VvuUpperWrite uwr;
        decode_exec_upper(vu, upper, &uwr);

        VvuBranchOut br;
        br.take_branch = false;
        br.target_pc   = 0u;

        if (i_bit) {
            vu->i_reg = u2f(lower);
        } else {
            exec_lower(vu, lower, pc, &br);
        }

        /* Commit upper results after lower has read old registers */
        commit_upper_write(vu, &uwr);
        cycles++;

        if (pending_end) {
            vu->tpc = (uint16_t)((pc + 1u) & pc_mask);
            break;
        }

        if (pending_branch) {
            vu->tpc = (uint16_t)(branch_target & pc_mask);
            pending_branch = false;
        } else {
            vu->tpc = (uint16_t)((pc + 1u) & pc_mask);
        }

        if (br.take_branch) {
            pending_branch = true;
            branch_target  = br.target_pc;
        }
        if (e_bit) {
            pending_end = true;
        }
    }

    vu->running = false;
    vu->stats.interp_cycles += cycles;
    return cycles;
}

uint32_t vvu_run(VvuUnit *vu, uint16_t start_pc, uint32_t max_cycles) {
    if (!vu) return 0u;
    uint32_t pc_mask = (vu->micro_size / 8u) - 1u;
    vu->tpc = (uint16_t)(start_pc & pc_mask);
    vu->stats.mscal_calls++;

    if (!vu->force_interpreter && vu->aot_count > 0u) {
        for (uint32_t i = 0; i < vu->aot_count; ++i) {
            const VvuAotEntry *e = &vu->aot_table[i];
            if (e->start_pc != vu->tpc) continue;
            if (e->hash != 0u) {
                uint32_t off = (uint32_t)vu->tpc * 8u;
                uint32_t len = (e->byte_len > 0u && off + e->byte_len <= vu->micro_size)
                                   ? e->byte_len
                                   : (vu->micro_size - off);
                if (vvu_hash_micro(&vu->micro_mem[off], len) != e->hash) continue;
            }
            vu->stats.aot_hits++;
            return e->fn(vu);
        }
    }

    return run_interpreter(vu, max_cycles ? max_cycles : 65536u);
}

uint32_t vvu_continue(VvuUnit *vu, uint32_t max_cycles) {
    if (!vu) return 0u;
    return vvu_run(vu, vu->tpc, max_cycles);
}
