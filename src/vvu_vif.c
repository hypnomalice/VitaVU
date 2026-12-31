/* SPDX-License-Identifier: MIT */
#include "vitavu/vvu_vif.h"

#include <stdlib.h>
#include <string.h>

static void ensure_buf_cap(VvuVif *vif, uint32_t words) {
    if (words <= vif->buf_cap) return;
    uint32_t new_cap = (vif->buf_cap == 0u) ? 1024u : vif->buf_cap;
    while (new_cap < words) new_cap *= 2u;
    uint32_t *nb = (uint32_t *)realloc(vif->word_buf, (size_t)new_cap * sizeof(uint32_t));
    if (!nb) return;
    vif->word_buf = nb;
    vif->buf_cap  = new_cap;
}

void vvu_vif_init(VvuVif *vif, VvuUnit *vu) {
    if (!vif) return;
    memset(vif, 0, sizeof(*vif));
    vif->vu            = vu;
    vif->id            = vu ? vu->id : VVU_UNIT_1;
    vif->cl            = 1u;
    vif->wl            = 1u;
    vif->max_vu_cycles = 65536u;
}

void vvu_vif_shutdown(VvuVif *vif) {
    if (!vif) return;
    free(vif->word_buf);
    vif->word_buf = NULL;
    vif->buf_cap  = 0u;
}

void vvu_vif_reset(VvuVif *vif) {
    if (!vif) return;
    VvuUnit      *vu   = vif->vu;
    VvuGifKickFn  gd   = vif->gif_direct;
    void         *gdu  = vif->gif_direct_user;
    VvuMarkFn     mc   = vif->mark_cb;
    void         *mu   = vif->mark_user;
    uint32_t     *buf  = vif->word_buf;
    uint32_t      cap  = vif->buf_cap;
    uint32_t      maxc = vif->max_vu_cycles;

    memset(vif, 0, sizeof(*vif));
    vif->vu              = vu;
    vif->id              = vu ? vu->id : VVU_UNIT_1;
    vif->cl              = 1u;
    vif->wl              = 1u;
    vif->gif_direct      = gd;
    vif->gif_direct_user = gdu;
    vif->mark_cb         = mc;
    vif->mark_user       = mu;
    vif->word_buf        = buf;
    vif->buf_cap         = cap;
    vif->max_vu_cycles   = maxc ? maxc : 65536u;
}

void vvu_vif_set_gif_callback(VvuVif *vif, VvuGifKickFn cb, void *user_data) {
    if (!vif) return;
    vif->gif_direct      = cb;
    vif->gif_direct_user = user_data;
}

void vvu_vif_set_mark_callback(VvuVif *vif, VvuMarkFn cb, void *user_data) {
    if (!vif) return;
    vif->mark_cb   = cb;
    vif->mark_user = user_data;
}

static inline uint32_t read_u8_ext(const uint8_t *p, bool usn) {
    return usn ? (uint32_t)(*p) : (uint32_t)(int32_t)(int8_t)(*p);
}

static inline uint32_t read_u16_ext(const uint8_t *p, bool usn) {
    uint16_t v = (uint16_t)p[0] | ((uint16_t)p[1] << 8);
    return usn ? (uint32_t)v : (uint32_t)(int32_t)(int16_t)v;
}

static inline uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Compute exact 32-bit word count consumed by an UNPACK command */
static uint32_t calc_unpack_words(uint8_t cmd, uint32_t num, uint8_t cl, uint8_t wl) {
    uint32_t vn = (cmd >> 2) & 3u;
    uint32_t vl = cmd & 3u;
    uint32_t src_elems = num;
    if (wl > 0u && cl > wl) {
        /* Skipping write: every CL written qwords uses WL input elements */
        uint32_t full_blocks = num / wl;
        uint32_t rem = num % wl;
        src_elems = full_blocks * wl + rem;
        /* Note: PS2 NUM specifies total output qwords for skipping? Actually per EE Manual:
         * NUM = number of data qwords written into VuMem (for CL >= WL, input count == NUM;
         * for CL < WL, filling write uses fewer input elements). */
        (void)src_elems;
        src_elems = num;
    } else if (cl > 0u && cl < wl) {
        /* Filling write: each WL block consumes CL input elements */
        uint32_t full = num / wl;
        uint32_t rem  = num % wl;
        src_elems = full * cl + ((rem < cl) ? rem : cl);
    }

    uint32_t bits_per_elem;
    if (vn == 3u && vl == 3u) {
        bits_per_elem = 16u; /* V4_5 */
    } else {
        uint32_t comps = vn + 1u;
        uint32_t comp_bits = 32u >> vl;
        bits_per_elem = comps * comp_bits;
    }
    return (src_elems * bits_per_elem + 31u) / 32u;
}

static void write_unpack_qword(VvuVif *vif, uint32_t qw_addr, const uint32_t data[4],
                               bool masked, uint32_t cycle_idx, bool filling_extra) {
    if (!vif->vu) return;
    uint32_t addr = qw_addr & vif->vu->data_qw_mask;
    uint32_t dst[4];
    memcpy(dst, &vif->vu->data_mem[addr * 16u], 16u);

    uint32_t col_idx = (cycle_idx < 3u) ? cycle_idx : 3u;
    for (int lane = 0; lane < 4; ++lane) {
        uint32_t m = masked ? ((vif->mask >> (col_idx * 8u + (uint32_t)lane * 2u)) & 3u) : 0u;
        uint32_t out_val;
        if (m == 3u) {
            continue; /* Write masked: preserve existing VuMem lane */
        } else if (m == 1u) {
            out_val = vif->row[lane];
        } else if (m == 2u) {
            out_val = vif->col[col_idx];
        } else {
            if (filling_extra) {
                out_val = vif->row[lane];
            } else {
                uint32_t v = data[lane];
                if (vif->mode == 1u) {
                    v += vif->row[lane];
                } else if (vif->mode == 2u) {
                    v += vif->row[lane];
                    vif->row[lane] = v;
                }
                out_val = v;
            }
        }
        dst[lane] = out_val;
    }
    memcpy(&vif->vu->data_mem[addr * 16u], dst, 16u);
}

static void exec_unpack(VvuVif *vif) {
    uint8_t  cmd     = vif->cmd & 0x7Fu;
    bool     masked  = (cmd & 0x10u) != 0u;
    uint32_t vn      = (cmd >> 2) & 3u;
    uint32_t vl      = cmd & 3u;
    bool     usn     = (vif->cmd_imm & 0x4000u) != 0u;
    bool     flg     = (vif->cmd_imm & 0x8000u) != 0u;
    uint32_t addr    = (uint32_t)(vif->cmd_imm & 0x3FFu);
    if (flg && vif->id == VVU_UNIT_1) {
        addr += vif->tops;
    }
    uint32_t num = (vif->cmd_num == 0u) ? 256u : (uint32_t)vif->cmd_num;
    uint8_t  cl  = vif->cl;
    uint8_t  wl  = vif->wl;

    const uint8_t *src = (const uint8_t *)vif->word_buf;
    size_t byte_off = 0u;

    uint32_t cycle = 0u;
    for (uint32_t i = 0; i < num; ++i) {
        bool filling_extra = (wl > 0u && cl > 0u && cl < wl && cycle >= cl);
        uint32_t q[4] = { 0u, 0u, 0u, 0u };

        if (!filling_extra) {
            if (vn == 3u && vl == 3u) {
                /* V4_5: 16-bit RGBA5551 -> 4 x 32-bit shifted left by 3 (A shifted by 7) */
                uint16_t p = (uint16_t)src[byte_off] | ((uint16_t)src[byte_off + 1u] << 8);
                byte_off += 2u;
                q[0] = (uint32_t)((p & 0x001Fu) << 3);
                q[1] = (uint32_t)(((p >> 5) & 0x001Fu) << 3);
                q[2] = (uint32_t)(((p >> 10) & 0x001Fu) << 3);
                q[3] = (uint32_t)(((p >> 15) & 0x0001u) << 7);
            } else {
                uint32_t comps = vn + 1u;
                for (uint32_t c = 0; c < comps; ++c) {
                    if (vl == 0u) {
                        q[c] = read_u32_le(src + byte_off);
                        byte_off += 4u;
                    } else if (vl == 1u) {
                        q[c] = read_u16_ext(src + byte_off, usn);
                        byte_off += 2u;
                    } else {
                        q[c] = read_u8_ext(src + byte_off, usn);
                        byte_off += 1u;
                    }
                }
                if (vn == 0u) {
                    /* S_32/16/8 duplicates X across all 4 lanes */
                    q[1] = q[2] = q[3] = q[0];
                }
            }
        }

        write_unpack_qword(vif, addr, q, masked, cycle, filling_extra);
        addr++;
        cycle++;

        if (wl > 0u) {
            if (cl >= wl) {
                if (cycle >= wl) {
                    addr += (uint32_t)(cl - wl);
                    cycle = 0u;
                }
            } else {
                if (cycle >= wl) {
                    cycle = 0u;
                }
            }
        }
    }

    if (vif->vu) vif->vu->stats.vif_unpacks++;
}

static void trigger_mscal(VvuVif *vif, uint16_t start_pc, bool is_mscnt) {
    if (!vif->vu) return;
    vif->itop      = vif->itops;
    vif->vu->itop  = vif->itop;

    if (vif->id == VVU_UNIT_1) {
        vif->top      = vif->tops;
        vif->vu->top  = vif->top;
        vif->dbf      = !vif->dbf;
        vif->tops     = (uint16_t)(vif->base + (vif->dbf ? vif->offset : 0u));
    }

    if (is_mscnt) {
        (void)vvu_continue(vif->vu, vif->max_vu_cycles);
    } else {
        (void)vvu_run(vif->vu, start_pc, vif->max_vu_cycles);
    }
}

static void finish_pending_cmd(VvuVif *vif) {
    uint8_t cmd = vif->cmd & 0x7Fu;
    if (cmd == 0x20u) { /* STMASK */
        vif->mask = vif->word_buf[0];
    } else if (cmd == 0x30u) { /* STROW */
        memcpy(vif->row, vif->word_buf, 16u);
    } else if (cmd == 0x31u) { /* STCOL */
        memcpy(vif->col, vif->word_buf, 16u);
    } else if (cmd == 0x4Au) { /* MPG */
        if (vif->vu) {
            uint32_t byte_addr = (uint32_t)vif->cmd_imm * 8u;
            uint32_t byte_len  = vif->words_needed * 4u;
            vvu_load_micro(vif->vu, byte_addr, vif->word_buf, byte_len);
        }
    } else if (cmd == 0x50u || cmd == 0x51u) { /* DIRECT / DIRECTHL */
        VvuGifKickFn cb  = vif->gif_direct ? vif->gif_direct : (vif->vu ? vif->vu->gif_kick : NULL);
        void        *usr = vif->gif_direct ? vif->gif_direct_user : (vif->vu ? vif->vu->gif_user : NULL);
        size_t qws = vif->words_needed / 4u;
        if (cb && qws > 0u) {
            size_t consumed = cb(vif->word_buf, qws, usr);
            if (vif->vu) vif->vu->stats.vif_direct_qwords += consumed;
        }
    } else if ((cmd & 0x60u) == 0x60u) { /* UNPACK */
        exec_unpack(vif);
    }

    vif->words_needed    = 0u;
    vif->words_collected = 0u;
    vif->cmd             = 0u;
}

void vvu_vif_feed(VvuVif *vif, const uint32_t *words, size_t word_count) {
    if (!vif || !words || word_count == 0u) return;
    if (vif->vu) vif->vu->stats.vif_packets++;

    size_t idx = 0u;
    while (idx < word_count) {
        if (vif->words_needed > 0u) {
            uint32_t rem  = vif->words_needed - vif->words_collected;
            uint32_t take = (word_count - idx < rem) ? (uint32_t)(word_count - idx) : rem;
            ensure_buf_cap(vif, vif->words_needed);
            if (vif->word_buf && vif->words_collected + take <= vif->buf_cap) {
                memcpy(&vif->word_buf[vif->words_collected], &words[idx], (size_t)take * 4u);
            }
            vif->words_collected += take;
            idx += take;
            if (vif->words_collected >= vif->words_needed) {
                finish_pending_cmd(vif);
            }
            continue;
        }

        uint32_t code = words[idx++];
        uint8_t  cmd  = (uint8_t)((code >> 24) & 0x7Fu);
        uint8_t  num  = (uint8_t)((code >> 16) & 0xFFu);
        uint16_t imm  = (uint16_t)(code & 0xFFFFu);

        vif->cmd     = cmd;
        vif->cmd_num = num;
        vif->cmd_imm = imm;

        if ((cmd & 0x60u) == 0x60u) {
            uint32_t qn = (num == 0u) ? 256u : (uint32_t)num;
            vif->words_needed    = calc_unpack_words(cmd, qn, vif->cl, vif->wl);
            vif->words_collected = 0u;
            if (vif->words_needed == 0u) {
                finish_pending_cmd(vif);
            }
            continue;
        }

        switch (cmd) {
            case 0x00u: /* NOP */
                break;
            case 0x01u: /* STCYCL */
                vif->cl = (uint8_t)(imm & 0xFFu);
                vif->wl = (uint8_t)((imm >> 8) & 0xFFu);
                break;
            case 0x02u: /* OFFSET (VIF1) */
                vif->offset = (uint16_t)(imm & 0x3FFu);
                vif->dbf    = false;
                vif->tops   = vif->base;
                break;
            case 0x03u: /* BASE (VIF1) */
                vif->base = (uint16_t)(imm & 0x3FFu);
                break;
            case 0x04u: /* ITOP */
                vif->itops = (uint16_t)(imm & 0x3FFu);
                break;
            case 0x05u: /* STMOD */
                vif->mode = (uint8_t)(imm & 3u);
                break;
            case 0x06u: /* MSKPATH3 */
                vif->mskpath3 = ((imm & 0x8000u) != 0u);
                break;
            case 0x07u: /* MARK */
                vif->mark = imm;
                if (vif->mark_cb) vif->mark_cb(imm, vif->mark_user);
                break;
            case 0x10u: /* FLUSHE */
            case 0x11u: /* FLUSH */
            case 0x13u: /* FLUSHA */
                break;
            case 0x14u: /* MSCAL */
            case 0x15u: /* MSCALF */
                trigger_mscal(vif, imm, false);
                break;
            case 0x17u: /* MSCNT */
                trigger_mscal(vif, 0u, true);
                break;
            case 0x20u: /* STMASK */
                vif->words_needed    = 1u;
                vif->words_collected = 0u;
                break;
            case 0x30u: /* STROW */
            case 0x31u: /* STCOL */
                vif->words_needed    = 4u;
                vif->words_collected = 0u;
                break;
            case 0x4Au: { /* MPG */
                uint32_t insns = (num == 0u) ? 256u : (uint32_t)num;
                vif->words_needed    = insns * 2u; /* 64 bits = 2 words per instruction */
                vif->words_collected = 0u;
                break;
            }
            case 0x50u: /* DIRECT */
            case 0x51u: { /* DIRECTHL */
                uint32_t qws = (imm == 0u) ? 65536u : (uint32_t)imm;
                vif->words_needed    = qws * 4u;
                vif->words_collected = 0u;
                break;
            }
            default:
                break;
        }
    }
}
