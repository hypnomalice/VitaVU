/* SPDX-License-Identifier: MIT */
#ifndef VITAVU_VIF_H
#define VITAVU_VIF_H

#include "vvu_exec.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*VvuMarkFn)(uint16_t mark_val, void *user_data);

typedef struct {
    VvuUnit     *vu;
    VvuUnitId    id;

    /* VIF state registers */
    uint8_t      cl;         /* Cycle length (STCYCL) */
    uint8_t      wl;         /* Write length (STCYCL) */
    uint16_t     base;       /* Double-buffer base (VIF1) */
    uint16_t     offset;     /* Double-buffer offset (VIF1) */
    uint16_t     tops;       /* Current unpack double-buffer target (VIF1) */
    uint16_t     top;        /* Current VU XTOP (VIF1) */
    uint16_t     itops;      /* Latched ITOP pending MSCAL/MSCNT */
    uint16_t     itop;       /* Active XITOP */
    uint16_t     mark;       /* MARK register */
    uint8_t      mode;       /* STMOD: 0=normal, 1=offset, 2=diff */
    bool         dbf;        /* Double-buffer flag (0=BASE, 1=BASE+OFFSET) */
    bool         mskpath3;   /* GIF Path 3 mask flag */
    uint32_t     mask;       /* STMASK 32-bit write mask (16 x 2-bit slots) */
    uint32_t     row[4];     /* STROW R0..R3 */
    uint32_t     col[4];     /* STCOL C0..C3 */

    /* Streaming command state (handles split DMA transfers cleanly) */
    uint8_t      cmd;
    uint8_t      cmd_num;
    uint16_t     cmd_imm;
    uint32_t     words_needed;
    uint32_t     words_collected;
    uint32_t     buf_cap;
    uint32_t    *word_buf;   /* Dynamically grown staging buffer for active VIF payload */

    /* Direct GIF Path 2 callback (defaults to vu->gif_kick if NULL) */
    VvuGifKickFn gif_direct;
    void        *gif_direct_user;

    /* Optional MARK callback */
    VvuMarkFn    mark_cb;
    void        *mark_user;

    uint32_t     max_vu_cycles;
} VvuVif;

/** Initialize VIF0 or VIF1 bound to a VvuUnit. */
void vvu_vif_init(VvuVif *vif, VvuUnit *vu);

/** Release internal streaming buffer allocated by `vif`. */
void vvu_vif_shutdown(VvuVif *vif);

/** Reset VIF registers & streaming parser without detaching `vu` or callbacks. */
void vvu_vif_reset(VvuVif *vif);

/** Override GIF Path 2 (DIRECT / DIRECTHL) callback (defaults to `vu->gif_kick`). */
void vvu_vif_set_gif_callback(VvuVif *vif, VvuGifKickFn cb, void *user_data);

/** Set optional callback invoked when a VIF MARK instruction executes. */
void vvu_vif_set_mark_callback(VvuVif *vif, VvuMarkFn cb, void *user_data);

/**
 * Feed `word_count` 32-bit little-endian VIF words (from EE DMAC VIF0/VIF1 channel)
 * into the VIF state machine. Handles split packets across multiple DMA tags.
 */
void vvu_vif_feed(VvuVif *vif, const uint32_t *words, size_t word_count);

#ifdef __cplusplus
}
#endif

#endif /* VITAVU_VIF_H */
