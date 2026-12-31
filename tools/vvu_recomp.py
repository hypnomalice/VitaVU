#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
VitaVU Static Microcode Lifter & Clean-Room VU1 VLIW Assembler (tools/vvu_recomp.py).

Lifts PS2 VU0/VU1 64-bit dual-issue VLIW microprograms (little-endian [lower32, upper32])
into zero-overhead AOT C11/C++17 ARMv7 NEON functions (with portable scalar fallback for
host ASan/UBSan verification).
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

# =============================================================================
# Clean-Room PS2 VU1 64-bit VLIW Assembler Helpers (reusable by tests & demos)
# =============================================================================

DEST_X = 0x8
DEST_Y = 0x4
DEST_Z = 0x2
DEST_W = 0x1
DEST_XY = DEST_X | DEST_Y
DEST_XYZ = DEST_X | DEST_Y | DEST_Z
DEST_XYZW = DEST_X | DEST_Y | DEST_Z | DEST_W


def enc_upper(op: int, dest: int = DEST_XYZW, ft: int = 0, fs: int = 0, fd: int = 0,
              i_bit: bool = False, e_bit: bool = False) -> int:
    w = ((dest & 0xF) << 21) | ((ft & 0x1F) << 16) | ((fs & 0x1F) << 11) | ((fd & 0x1F) << 6) | (op & 0x3F)
    if i_bit:
        w |= 0x80000000
    if e_bit:
        w |= 0x40000000
    return w & 0xFFFFFFFF


def enc_upper_s2(s2: int, dest: int = DEST_XYZW, ft: int = 0, fs: int = 0,
                 i_bit: bool = False, e_bit: bool = False) -> int:
    fd = (s2 >> 2) & 0x1F
    op = 0x3C | (s2 & 0x03)
    return enc_upper(op, dest, ft, fs, fd, i_bit=i_bit, e_bit=e_bit)


def u_nop(i_bit: bool = False, e_bit: bool = False) -> int:
    return enc_upper_s2(0x2F, 0, 0, 0, i_bit=i_bit, e_bit=e_bit)


def u_add(fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x28, dest, ft, fs, fd, **kw)


def u_sub(fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x2C, dest, ft, fs, fd, **kw)


def u_mul(fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x2A, dest, ft, fs, fd, **kw)


def u_mulbc(bc: int, fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x18 | (bc & 3), dest, ft, fs, fd, **kw)


def u_maddbc(bc: int, fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x08 | (bc & 3), dest, ft, fs, fd, **kw)


def u_mulabc(bc: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper_s2(0x18 | (bc & 3), dest, ft, fs, **kw)


def u_maddabc(bc: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper_s2(0x08 | (bc & 3), dest, ft, fs, **kw)


def u_mulq(fd: int, fs: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x1C, dest, 0, fs, fd, **kw)


def u_muli(fd: int, fs: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x1E, dest, 0, fs, fd, **kw)


def u_addi(fd: int, fs: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x22, dest, 0, fs, fd, **kw)


def u_max(fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x2B, dest, ft, fs, fd, **kw)


def u_min(fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x2F, dest, ft, fs, fd, **kw)


def u_maxbc(bc: int, fd: int, fs: int, ft: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper(0x10 | (bc & 3), dest, ft, fs, fd, **kw)


def u_ftoi0(ft: int, fs: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper_s2(0x14, dest, ft, fs, **kw)


def u_ftoi4(ft: int, fs: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper_s2(0x15, dest, ft, fs, **kw)


def u_itof0(ft: int, fs: int, dest: int = DEST_XYZW, **kw) -> int:
    return enc_upper_s2(0x10, dest, ft, fs, **kw)


def u_clipw(fs: int, ft: int, **kw) -> int:
    return enc_upper_s2(0x1F, DEST_XYZ, ft, fs, **kw)


def l_nop() -> int:
    return (0x40 << 25) | 0x3C | (0x0C << 6)  # MOVE.0 vf0, vf0 -> no-op


def l_lq(ft: int, imm11: int, is_r: int, dest: int = DEST_XYZW) -> int:
    return (0x00 << 25) | ((dest & 0xF) << 21) | ((ft & 0x1F) << 16) | ((is_r & 0xF) << 11) | (imm11 & 0x7FF)


def l_sq(fs: int, imm11: int, it_r: int, dest: int = DEST_XYZW) -> int:
    return (0x01 << 25) | ((dest & 0xF) << 21) | ((it_r & 0xF) << 16) | ((fs & 0x1F) << 11) | (imm11 & 0x7FF)


def l_ilw(it_r: int, imm11: int, is_r: int, dest: int = DEST_X) -> int:
    return (0x04 << 25) | ((dest & 0xF) << 21) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | (imm11 & 0x7FF)


def l_isw(it_r: int, imm11: int, is_r: int, dest: int = DEST_X) -> int:
    return (0x05 << 25) | ((dest & 0xF) << 21) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | (imm11 & 0x7FF)


def l_iaddiu(it_r: int, is_r: int, imm15: int) -> int:
    return (0x08 << 25) | (((imm15 >> 11) & 0xF) << 21) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | (imm15 & 0x7FF)


def l_iaddi(it_r: int, is_r: int, imm5: int) -> int:
    return (0x40 << 25) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | ((imm5 & 0x1F) << 6) | 0x32


def l_iadd(id_r: int, is_r: int, it_r: int) -> int:
    return (0x40 << 25) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | ((id_r & 0xF) << 6) | 0x30


def l_ibne(it_r: int, is_r: int, rel11: int) -> int:
    return (0x29 << 25) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | (rel11 & 0x7FF)


def l_ibeq(it_r: int, is_r: int, rel11: int) -> int:
    return (0x28 << 25) | ((it_r & 0xF) << 16) | ((is_r & 0xF) << 11) | (rel11 & 0x7FF)


def l_b(rel11: int) -> int:
    return (0x20 << 25) | (rel11 & 0x7FF)


def _l_s2(s2: int, dest: int, ft: int, fs: int) -> int:
    return (0x40 << 25) | ((dest & 0xF) << 21) | ((ft & 0x1F) << 16) | ((fs & 0x1F) << 11) | (((s2 >> 2) & 0x1F) << 6) | 0x3C | (s2 & 3)


def l_move(ft: int, fs: int, dest: int = DEST_XYZW) -> int:
    return _l_s2(0x30, dest, ft, fs)


def l_lqi(ft: int, is_r: int, dest: int = DEST_XYZW) -> int:
    return _l_s2(0x34, dest, ft, is_r)


def l_sqi(fs: int, it_r: int, dest: int = DEST_XYZW) -> int:
    return _l_s2(0x35, dest, it_r, fs)


def l_div(fs: int, fsf: int, ft: int, ftf: int) -> int:
    dest = ((ftf & 3) << 2) | (fsf & 3)
    return _l_s2(0x38, dest, ft, fs)


def l_xtop(it_r: int) -> int:
    return _l_s2(0x68, 0, it_r, 0)


def l_xitop(it_r: int) -> int:
    return _l_s2(0x69, 0, it_r, 0)


def l_xgkick(is_r: int) -> int:
    return _l_s2(0x6C, 0, 0, is_r)


def l_float(f: float) -> int:
    return struct.unpack("<I", struct.pack("<f", f))[0]


def pack_vu_program(pairs: list[tuple[int, int]]) -> bytes:
    """Pack list of (upper32, lower32) into PS2 MicroMem little-endian bytes [lower, upper]."""
    out = bytearray()
    for upper, lower in pairs:
        out += struct.pack("<II", lower & 0xFFFFFFFF, upper & 0xFFFFFFFF)
    return bytes(out)


def fnv1a_64(data: bytes) -> int:
    h = 14695981039346656037
    for b in data:
        h ^= b
        h = (h * 1099511628211) & 0xFFFFFFFFFFFFFFFF
    return h


# =============================================================================
# VU0/VU1 64-bit VLIW -> ARMv7 NEON C11 Static Lifter
# =============================================================================

def _sext11(v: int) -> int:
    v &= 0x7FF
    return v - 0x800 if (v & 0x400) else v


def _sext5(v: int) -> int:
    v &= 0x1F
    return v - 0x20 if (v & 0x10) else v


def _emit_upper_c(upper: int) -> tuple[list[str], list[str]]:
    """Return (pre_lines computing uval, commit_lines writing vf/acc after lower)."""
    dest = (upper >> 21) & 0xF
    ft = (upper >> 16) & 0x1F
    fs = (upper >> 11) & 0x1F
    fd = (upper >> 6) & 0x1F
    op = upper & 0x3F

    pre: list[str] = []
    commit: list[str] = []

    def commit_vf(reg: int, dmask: int, update_mac: bool = True) -> None:
        if reg != 0 and dmask != 0:
            commit.append(f"        vvu_wr_vf(vu, {reg}u, 0x{dmask:X}u, &uval);")
        if update_mac and dmask != 0:
            commit.append(f"        vvu_upd_mac(vu, 0x{dmask:X}u, &uval);")

    def commit_acc(dmask: int, update_mac: bool = True) -> None:
        if dmask != 0:
            commit.append(f"        vvu_wr_acc(vu, 0x{dmask:X}u, &uval);")
        if update_mac and dmask != 0:
            commit.append(f"        vvu_upd_mac(vu, 0x{dmask:X}u, &uval);")

    if op <= 0x1B:
        bc = op & 3
        grp = op >> 2
        pre.append(f"        VvuVec4 bc_v = vvu_dup(vu->vf[{ft}].f[{bc}]);")
        if grp == 0:
            pre.append(f"        VvuVec4 uval = vvu_add(&vu->vf[{fs}], &bc_v);")
        elif grp == 1:
            pre.append(f"        VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &bc_v);")
        elif grp == 2:
            pre.append(f"        VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &bc_v);")
        elif grp == 3:
            pre.append(f"        VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &bc_v);")
        elif grp == 4:
            pre.append(f"        VvuVec4 uval = vvu_max(&vu->vf[{fs}], &bc_v);")
        elif grp == 5:
            pre.append(f"        VvuVec4 uval = vvu_min(&vu->vf[{fs}], &bc_v);")
        else:
            pre.append(f"        VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &bc_v);")
        commit_vf(fd, dest, grp not in (4, 5))
        return pre, commit

    if op < 0x3C:
        mac = True
        if op == 0x1C:
            pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &qv);")
        elif op == 0x1D:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_max(&vu->vf[{fs}], &iv);"); mac = False
        elif op == 0x1E:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &iv);")
        elif op == 0x1F:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_min(&vu->vf[{fs}], &iv);"); mac = False
        elif op == 0x20:
            pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_add(&vu->vf[{fs}], &qv);")
        elif op == 0x21:
            pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &qv);")
        elif op == 0x22:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_add(&vu->vf[{fs}], &iv);")
        elif op == 0x23:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &iv);")
        elif op == 0x24:
            pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &qv);")
        elif op == 0x25:
            pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &qv);")
        elif op == 0x26:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &iv);")
        elif op == 0x27:
            pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &iv);")
        elif op == 0x28:
            pre.append(f"        VvuVec4 uval = vvu_add(&vu->vf[{fs}], &vu->vf[{ft}]);")
        elif op == 0x29:
            pre.append(f"        VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &vu->vf[{ft}]);")
        elif op == 0x2A:
            pre.append(f"        VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &vu->vf[{ft}]);")
        elif op == 0x2B:
            pre.append(f"        VvuVec4 uval = vvu_max(&vu->vf[{fs}], &vu->vf[{ft}]);"); mac = False
        elif op == 0x2C:
            pre.append(f"        VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &vu->vf[{ft}]);")
        elif op == 0x2D:
            pre.append(f"        VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &vu->vf[{ft}]);")
        elif op == 0x2E:
            pre.append(f"        VvuVec4 uval; uval.x = vu->acc.x - vu->vf[{fs}].y * vu->vf[{ft}].z; "
                       f"uval.y = vu->acc.y - vu->vf[{fs}].z * vu->vf[{ft}].x; "
                       f"uval.z = vu->acc.z - vu->vf[{fs}].x * vu->vf[{ft}].y; uval.w = 0.0f;")
            dest = 0xE
        elif op == 0x2F:
            pre.append(f"        VvuVec4 uval = vvu_min(&vu->vf[{fs}], &vu->vf[{ft}]);"); mac = False
        else:
            return pre, commit
        commit_vf(fd, dest, mac)
        return pre, commit

    # SPECIAL2
    s2 = (((upper >> 6) & 0x1F) << 2) | (upper & 3)
    if s2 <= 0x0F:
        bc = s2 & 3
        grp = s2 >> 2
        pre.append(f"        VvuVec4 bc_v = vvu_dup(vu->vf[{ft}].f[{bc}]);")
        fn = ("vvu_add", "vvu_sub", "vvu_madd", "vvu_msub")[grp]
        if grp < 2:
            pre.append(f"        VvuVec4 uval = {fn}(&vu->vf[{fs}], &bc_v);")
        else:
            pre.append(f"        VvuVec4 uval = {fn}(&vu->acc, &vu->vf[{fs}], &bc_v);")
        commit_acc(dest, True)
        return pre, commit

    if 0x10 <= s2 <= 0x17:
        if s2 <= 0x13:
            sc = ("1.0f", "0.0625f", "0.000244140625f", "0.000030517578125f")[s2 - 0x10]
            pre.append(f"        VvuVec4 uval; for (int _k = 0; _k < 4; ++_k) uval.f[_k] = (float)vu->vf[{fs}].s[_k] * {sc};")
        else:
            sc = ("1.0f", "16.0f", "4096.0f", "32768.0f")[s2 - 0x14]
            pre.append(f"        VvuVec4 uval; for (int _k = 0; _k < 4; ++_k) uval.s[_k] = (int32_t)(vu->vf[{fs}].f[_k] * {sc});")
        commit_vf(ft, dest, False)
        return pre, commit

    if 0x18 <= s2 <= 0x1B:
        bc = s2 & 3
        pre.append(f"        VvuVec4 bc_v = vvu_dup(vu->vf[{ft}].f[{bc}]);")
        pre.append(f"        VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &bc_v);")
        commit_acc(dest, True)
        return pre, commit

    if s2 == 0x1C:
        pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &qv);"); commit_acc(dest, True)
    elif s2 == 0x1D:
        pre.append(f"        VvuVec4 uval = vvu_abs(&vu->vf[{fs}]);"); commit_vf(ft, dest, False)
    elif s2 == 0x1E:
        pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &iv);"); commit_acc(dest, True)
    elif s2 == 0x1F:
        pre.append(f"        vvu_clip_w(vu, &vu->vf[{fs}], vu->vf[{ft}].w);")
    elif s2 == 0x20:
        pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_add(&vu->vf[{fs}], &qv);"); commit_acc(dest, True)
    elif s2 == 0x21:
        pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &qv);"); commit_acc(dest, True)
    elif s2 == 0x22:
        pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_add(&vu->vf[{fs}], &iv);"); commit_acc(dest, True)
    elif s2 == 0x23:
        pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &iv);"); commit_acc(dest, True)
    elif s2 == 0x24:
        pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &qv);"); commit_acc(dest, True)
    elif s2 == 0x25:
        pre.append(f"        VvuVec4 qv = vvu_dup(vu->q); VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &qv);"); commit_acc(dest, True)
    elif s2 == 0x26:
        pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &iv);"); commit_acc(dest, True)
    elif s2 == 0x27:
        pre.append(f"        VvuVec4 iv = vvu_dup(vu->i_reg); VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &iv);"); commit_acc(dest, True)
    elif s2 == 0x28:
        pre.append(f"        VvuVec4 uval = vvu_add(&vu->vf[{fs}], &vu->vf[{ft}]);"); commit_acc(dest, True)
    elif s2 == 0x29:
        pre.append(f"        VvuVec4 uval = vvu_madd(&vu->acc, &vu->vf[{fs}], &vu->vf[{ft}]);"); commit_acc(dest, True)
    elif s2 == 0x2A:
        pre.append(f"        VvuVec4 uval = vvu_mul(&vu->vf[{fs}], &vu->vf[{ft}]);"); commit_acc(dest, True)
    elif s2 == 0x2C:
        pre.append(f"        VvuVec4 uval = vvu_sub(&vu->vf[{fs}], &vu->vf[{ft}]);"); commit_acc(dest, True)
    elif s2 == 0x2D:
        pre.append(f"        VvuVec4 uval = vvu_msub(&vu->acc, &vu->vf[{fs}], &vu->vf[{ft}]);"); commit_acc(dest, True)
    elif s2 == 0x2E:
        pre.append(f"        VvuVec4 uval; uval.x = vu->vf[{fs}].y * vu->vf[{ft}].z; "
                   f"uval.y = vu->vf[{fs}].z * vu->vf[{ft}].x; "
                   f"uval.z = vu->vf[{fs}].x * vu->vf[{ft}].y; uval.w = 0.0f;")
        commit_acc(0xE, True)
    return pre, commit


def _emit_lower_c(lower: int, pc: int) -> list[str]:
    hi7 = (lower >> 25) & 0x7F
    dest = (lower >> 21) & 0xF
    ft = (lower >> 16) & 0x1F
    fs = (lower >> 11) & 0x1F
    it = ft & 0xF
    is_r = fs & 0xF
    id_r = (lower >> 6) & 0xF
    i11 = _sext11(lower & 0x7FF)
    out: list[str] = []

    if hi7 == 0x00:  # LQ
        out.append(f"        vvu_lq(vu, {ft}u, 0x{dest:X}u, (uint32_t)((int32_t)vu->vi[{is_r}] + ({i11})));")
    elif hi7 == 0x01:  # SQ
        out.append(f"        vvu_sq(vu, {fs}u, 0x{dest:X}u, (uint32_t)((int32_t)vu->vi[{it}] + ({i11})));")
    elif hi7 == 0x04:  # ILW
        out.append(f"        vvu_ilw(vu, {it}u, 0x{dest:X}u, (uint32_t)((int32_t)vu->vi[{is_r}] + ({i11})));")
    elif hi7 == 0x05:  # ISW
        out.append(f"        vvu_isw(vu, {it}u, 0x{dest:X}u, (uint32_t)((int32_t)vu->vi[{is_r}] + ({i11})));")
    elif hi7 == 0x08:  # IADDIU
        imm15 = (lower & 0x7FF) | (((lower >> 21) & 0xF) << 11)
        if it != 0:
            out.append(f"        vu->vi[{it}] = (uint16_t)(vu->vi[{is_r}] + {imm15}u);")
    elif hi7 == 0x09:  # ISUBIU
        imm15 = (lower & 0x7FF) | (((lower >> 21) & 0xF) << 11)
        if it != 0:
            out.append(f"        vu->vi[{it}] = (uint16_t)(vu->vi[{is_r}] - {imm15}u);")
    elif hi7 == 0x10:
        out.append(f"        vu->vi[1] = (vu->clip_flag == 0x{lower & 0xFFFFFF:06X}u) ? 1u : 0u;")
    elif hi7 == 0x11:
        out.append(f"        vu->clip_flag = 0x{lower & 0xFFFFFF:06X}u;")
    elif hi7 == 0x12:
        out.append(f"        vu->vi[1] = ((vu->clip_flag & 0x{lower & 0xFFFFFF:06X}u) != 0u) ? 1u : 0u;")
    elif hi7 == 0x13:
        out.append(f"        vu->vi[1] = (((vu->clip_flag | 0x{lower & 0xFFFFFF:06X}u) & 0xFFFFFFu) == 0xFFFFFFu) ? 1u : 0u;")
    elif hi7 == 0x1C and it != 0:
        out.append(f"        vu->vi[{it}] = (uint16_t)(vu->clip_flag & 0xFFFu);")
    elif hi7 == 0x20:  # B
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        next_br = 1; next_target = {tgt}u;")
    elif hi7 == 0x21:  # BAL
        tgt = (pc + 1 + i11) & 0x7FF
        if it != 0:
            out.append(f"        vu->vi[{it}] = {(pc + 2) & 0x7FF}u;")
        out.append(f"        next_br = 1; next_target = {tgt}u;")
    elif hi7 == 0x24:  # JR
        out.append(f"        next_br = 1; next_target = vu->vi[{is_r}];")
    elif hi7 == 0x25:  # JALR
        out.append(f"        next_br = 1; next_target = vu->vi[{is_r}];")
        if it != 0:
            out.append(f"        vu->vi[{it}] = {(pc + 2) & 0x7FF}u;")
    elif hi7 == 0x28:  # IBEQ
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        if (vu->vi[{it}] == vu->vi[{is_r}]) {{ next_br = 1; next_target = {tgt}u; }}")
    elif hi7 == 0x29:  # IBNE
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        if (vu->vi[{it}] != vu->vi[{is_r}]) {{ next_br = 1; next_target = {tgt}u; }}")
    elif hi7 == 0x2C:  # IBLTZ
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        if ((int16_t)vu->vi[{is_r}] < 0) {{ next_br = 1; next_target = {tgt}u; }}")
    elif hi7 == 0x2D:  # IBGTZ
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        if ((int16_t)vu->vi[{is_r}] > 0) {{ next_br = 1; next_target = {tgt}u; }}")
    elif hi7 == 0x2E:  # IBLEZ
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        if ((int16_t)vu->vi[{is_r}] <= 0) {{ next_br = 1; next_target = {tgt}u; }}")
    elif hi7 == 0x2F:  # IBGEZ
        tgt = (pc + 1 + i11) & 0x7FF
        out.append(f"        if ((int16_t)vu->vi[{is_r}] >= 0) {{ next_br = 1; next_target = {tgt}u; }}")
    elif hi7 == 0x40:
        op6 = lower & 0x3F
        if op6 == 0x30 and id_r != 0:
            out.append(f"        vu->vi[{id_r}] = (uint16_t)(vu->vi[{is_r}] + vu->vi[{it}]);")
        elif op6 == 0x31 and id_r != 0:
            out.append(f"        vu->vi[{id_r}] = (uint16_t)(vu->vi[{is_r}] - vu->vi[{it}]);")
        elif op6 == 0x32 and it != 0:
            imm5 = _sext5((lower >> 6) & 0x1F)
            out.append(f"        vu->vi[{it}] = (uint16_t)(vu->vi[{is_r}] + ({imm5}));")
        elif op6 == 0x34 and id_r != 0:
            out.append(f"        vu->vi[{id_r}] = (uint16_t)(vu->vi[{is_r}] & vu->vi[{it}]);")
        elif op6 == 0x35 and id_r != 0:
            out.append(f"        vu->vi[{id_r}] = (uint16_t)(vu->vi[{is_r}] | vu->vi[{it}]);")
        elif op6 in (0x3C, 0x3D, 0x3E, 0x3F):
            s2 = (((lower >> 6) & 0x1F) << 2) | (lower & 3)
            fsf = (lower >> 21) & 3
            ftf = (lower >> 23) & 3
            if s2 == 0x30 and ft != 0 and dest != 0:
                out.append(f"        vvu_wr_vf(vu, {ft}u, 0x{dest:X}u, &vu->vf[{fs}]);")
            elif s2 == 0x31 and ft != 0 and dest != 0:
                out.append(f"        {{ VvuVec4 _r = {{{{ vu->vf[{fs}].y, vu->vf[{fs}].z, vu->vf[{fs}].w, vu->vf[{fs}].x }}}}; vvu_wr_vf(vu, {ft}u, 0x{dest:X}u, &_r); }}")
            elif s2 == 0x34:  # LQI
                out.append(f"        vvu_lq(vu, {ft}u, 0x{dest:X}u, vu->vi[{is_r}]);")
                if is_r != 0:
                    out.append(f"        vu->vi[{is_r}] = (uint16_t)(vu->vi[{is_r}] + 1u);")
            elif s2 == 0x35:  # SQI
                out.append(f"        vvu_sq(vu, {fs}u, 0x{dest:X}u, vu->vi[{it}]);")
                if it != 0:
                    out.append(f"        vu->vi[{it}] = (uint16_t)(vu->vi[{it}] + 1u);")
            elif s2 == 0x36:  # LQD
                if is_r != 0:
                    out.append(f"        vu->vi[{is_r}] = (uint16_t)(vu->vi[{is_r}] - 1u);")
                out.append(f"        vvu_lq(vu, {ft}u, 0x{dest:X}u, vu->vi[{is_r}]);")
            elif s2 == 0x37:  # SQD
                if it != 0:
                    out.append(f"        vu->vi[{it}] = (uint16_t)(vu->vi[{it}] - 1u);")
                out.append(f"        vvu_sq(vu, {fs}u, 0x{dest:X}u, vu->vi[{it}]);")
            elif s2 == 0x38:  # DIV
                out.append(f"        {{ float _d = vu->vf[{ft}].f[{ftf}]; vu->q = (_d == 0.0f) ? 3.4028234e38f : (vu->vf[{fs}].f[{fsf}] / _d); }}")
            elif s2 == 0x39:  # SQRT
                out.append(f"        vu->q = sqrtf(fabsf(vu->vf[{ft}].f[{ftf}]));")
            elif s2 == 0x3A:  # RSQRT
                out.append(f"        {{ float _d = sqrtf(fabsf(vu->vf[{ft}].f[{ftf}])); vu->q = (_d == 0.0f) ? 3.4028234e38f : (vu->vf[{fs}].f[{fsf}] / _d); }}")
            elif s2 == 0x3C and it != 0:  # MTIR
                out.append(f"        vu->vi[{it}] = (uint16_t)(vu->vf[{fs}].u[{fsf}] & 0xFFFFu);")
            elif s2 == 0x3D and ft != 0 and dest != 0:  # MFIR
                out.append(f"        {{ int32_t _sx = (int32_t)(int16_t)vu->vi[{is_r}]; VvuVec4 _v; _v.s[0]=_v.s[1]=_v.s[2]=_v.s[3]=_sx; vvu_wr_vf(vu, {ft}u, 0x{dest:X}u, &_v); }}")
            elif s2 == 0x3E:
                out.append(f"        vvu_ilw(vu, {it}u, 0x{dest:X}u, vu->vi[{is_r}]);")
            elif s2 == 0x3F:
                out.append(f"        vvu_isw(vu, {it}u, 0x{dest:X}u, vu->vi[{is_r}]);")
            elif s2 == 0x40 and ft != 0:
                out.append(f"        {{ VvuVec4 _v = vvu_dup(vvu_rnext(vu)); vvu_wr_vf(vu, {ft}u, 0x{dest:X}u, &_v); }}")
            elif s2 == 0x64 and ft != 0:
                out.append(f"        {{ VvuVec4 _v = vvu_dup(vu->p); vvu_wr_vf(vu, {ft}u, 0x{dest:X}u, &_v); }}")
            elif s2 == 0x68 and it != 0:  # XTOP
                out.append(f"        vu->vi[{it}] = vu->top;")
            elif s2 == 0x69 and it != 0:  # XITOP
                out.append(f"        vu->vi[{it}] = vu->itop;")
            elif s2 == 0x6C:  # XGKICK
                out.append(f"        vvu_xgkick(vu, vu->vi[{is_r}]);")
            elif s2 == 0x76:  # ESUM
                out.append(f"        vu->p = vu->vf[{fs}].x + vu->vf[{fs}].y + vu->vf[{fs}].z + vu->vf[{fs}].w;")
            elif s2 == 0x78:  # ERCPR
                out.append(f"        vu->p = (vu->vf[{fs}].f[{fsf}] == 0.0f) ? 3.4028234e38f : (1.0f / vu->vf[{fs}].f[{fsf}]);")
            elif s2 == 0x79:  # ESQRT
                out.append(f"        vu->p = sqrtf(fabsf(vu->vf[{fs}].f[{fsf}]));")
            elif s2 == 0x7A:  # ERSQRT
                out.append(f"        {{ float _s = sqrtf(fabsf(vu->vf[{fs}].f[{fsf}])); vu->p = (_s == 0.0f) ? 3.4028234e38f : (1.0f / _s); }}")
            elif s2 == 0x7B:  # ESIN
                out.append(f"        vu->p = sinf(vu->vf[{fs}].f[{fsf}]);")
    return out


def lift_vu_binary(prog_bytes: bytes, prefix: str, start_pc: int = 0) -> tuple[str, str]:
    if len(prog_bytes) % 8 != 0:
        raise ValueError("VU microprogram binary size must be a multiple of 8 bytes")
    n_insns = len(prog_bytes) // 8
    prog_hash = fnv1a_64(prog_bytes)

    h_src = f"""/* SPDX-License-Identifier: MIT */
/* Auto-generated by VitaVU tools/vvu_recomp.py — DO NOT EDIT */
#ifndef {prefix.upper()}_AOT_H
#define {prefix.upper()}_AOT_H

#include <vitavu/vitavu.h>

#ifdef __cplusplus
extern "C" {{
#endif

#define {prefix.upper()}_START_PC  {start_pc}u
#define {prefix.upper()}_BYTE_LEN  {len(prog_bytes)}u
#define {prefix.upper()}_HASH      0x{prog_hash:016X}ull

uint32_t {prefix}_aot_run(VvuUnit *vu);
bool     {prefix}_register_aot(VvuUnit *vu);
extern const uint8_t {prefix}_micro_bytes[{len(prog_bytes)}];

#ifdef __cplusplus
}}
#endif
#endif
"""

    c_lines: list[str] = [
        "/* SPDX-License-Identifier: MIT */",
        "/* Auto-generated by VitaVU tools/vvu_recomp.py — ARMv7 NEON AOT VU1 Lifter */",
        f'#include "{prefix}_aot.h"',
        "#include <math.h>",
        "#include <string.h>",
        "#if defined(__ARM_NEON)",
        "#include <arm_neon.h>",
        "#endif",
        "",
        f"const uint8_t {prefix}_micro_bytes[{len(prog_bytes)}] = {{",
    ]
    for i in range(0, len(prog_bytes), 16):
        chunk = ", ".join(f"0x{b:02X}u" for b in prog_bytes[i:i + 16])
        c_lines.append(f"    {chunk},")
    c_lines.append("};")
    c_lines.append("")

    # Static inline NEON helpers
    c_lines.append("""static inline VvuVec4 vvu_dup(float s) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vdupq_n_f32(s));
#else
    r.f[0] = r.f[1] = r.f[2] = r.f[3] = s;
#endif
    return r;
}
static inline VvuVec4 vvu_add(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vaddq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = a->f[i] + b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_sub(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vsubq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = a->f[i] - b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_mul(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmulq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = a->f[i] * b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_madd(const VvuVec4 *acc, const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmlaq_f32(vld1q_f32(acc->f), vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = acc->f[i] + a->f[i] * b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_msub(const VvuVec4 *acc, const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmlsq_f32(vld1q_f32(acc->f), vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = acc->f[i] - a->f[i] * b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_max(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vmaxq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = (a->f[i] > b->f[i]) ? a->f[i] : b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_min(const VvuVec4 *a, const VvuVec4 *b) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vminq_f32(vld1q_f32(a->f), vld1q_f32(b->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = (a->f[i] < b->f[i]) ? a->f[i] : b->f[i];
#endif
    return r;
}
static inline VvuVec4 vvu_abs(const VvuVec4 *a) {
    VvuVec4 r;
#if defined(__ARM_NEON)
    vst1q_f32(r.f, vabsq_f32(vld1q_f32(a->f)));
#else
    for (int i = 0; i < 4; ++i) r.f[i] = fabsf(a->f[i]);
#endif
    return r;
}
static inline void vvu_wr_vf(VvuUnit *vu, uint32_t r, uint32_t d, const VvuVec4 *v) {
    if (r == 0u) return;
    if (d == 0xFu) { vu->vf[r] = *v; return; }
    if (d & 8u) vu->vf[r].f[0] = v->f[0];
    if (d & 4u) vu->vf[r].f[1] = v->f[1];
    if (d & 2u) vu->vf[r].f[2] = v->f[2];
    if (d & 1u) vu->vf[r].f[3] = v->f[3];
}
static inline void vvu_wr_acc(VvuUnit *vu, uint32_t d, const VvuVec4 *v) {
    if (d == 0xFu) { vu->acc = *v; return; }
    if (d & 8u) vu->acc.f[0] = v->f[0];
    if (d & 4u) vu->acc.f[1] = v->f[1];
    if (d & 2u) vu->acc.f[2] = v->f[2];
    if (d & 1u) vu->acc.f[3] = v->f[3];
}
static inline void vvu_upd_mac(VvuUnit *vu, uint32_t d, const VvuVec4 *v) {
    uint32_t m = 0u;
    for (int i = 0; i < 4; ++i) {
        if (!(d & (8u >> i))) continue;
        uint32_t u;
        memcpy(&u, &v->f[i], 4u);
        if ((u & 0x7FFFFFFFu) == 0u) m |= (8u >> i);
        if (u & 0x80000000u) m |= (0x80u >> i);
    }
    vu->mac_flag = m;
}
static inline void vvu_lq(VvuUnit *vu, uint32_t ft, uint32_t d, uint32_t addr) {
    VvuVec4 v;
    memcpy(&v, &vu->data_mem[(addr & vu->data_qw_mask) * 16u], 16u);
    vvu_wr_vf(vu, ft, d, &v);
}
static inline void vvu_sq(VvuUnit *vu, uint32_t fs, uint32_t d, uint32_t addr) {
    uint32_t off = (addr & vu->data_qw_mask) * 16u;
    if (d == 0xFu) { memcpy(&vu->data_mem[off], &vu->vf[fs], 16u); return; }
    VvuVec4 tmp;
    memcpy(&tmp, &vu->data_mem[off], 16u);
    if (d & 8u) tmp.f[0] = vu->vf[fs].f[0];
    if (d & 4u) tmp.f[1] = vu->vf[fs].f[1];
    if (d & 2u) tmp.f[2] = vu->vf[fs].f[2];
    if (d & 1u) tmp.f[3] = vu->vf[fs].f[3];
    memcpy(&vu->data_mem[off], &tmp, 16u);
}
static inline void vvu_ilw(VvuUnit *vu, uint32_t it, uint32_t d, uint32_t addr) {
    if (it == 0u) return;
    uint32_t q[4];
    memcpy(q, &vu->data_mem[(addr & vu->data_qw_mask) * 16u], 16u);
    if (d & 8u) vu->vi[it] = (uint16_t)q[0];
    else if (d & 4u) vu->vi[it] = (uint16_t)q[1];
    else if (d & 2u) vu->vi[it] = (uint16_t)q[2];
    else if (d & 1u) vu->vi[it] = (uint16_t)q[3];
}
static inline void vvu_isw(VvuUnit *vu, uint32_t it, uint32_t d, uint32_t addr) {
    uint32_t off = (addr & vu->data_qw_mask) * 16u;
    uint32_t q[4];
    memcpy(q, &vu->data_mem[off], 16u);
    uint32_t v = (uint32_t)vu->vi[it];
    if (d & 8u) q[0] = v;
    if (d & 4u) q[1] = v;
    if (d & 2u) q[2] = v;
    if (d & 1u) q[3] = v;
    memcpy(&vu->data_mem[off], q, 16u);
}
""")

    c_lines.append(f"uint32_t {prefix}_aot_run(VvuUnit *vu) {{")
    c_lines.append(f"    uint16_t pc = {start_pc}u;")
    c_lines.append("    uint32_t cycles = 0u;")
    c_lines.append("    int pending_br = 0;")
    c_lines.append("    uint16_t br_target = 0u;")
    c_lines.append("    int pending_end = 0;")
    c_lines.append("    while (cycles < 65536u) {")
    c_lines.append("        int next_br = 0;")
    c_lines.append("        uint16_t next_target = 0u;")
    c_lines.append("        int cur_e = 0;")
    c_lines.append("        switch (pc) {")

    for i in range(n_insns):
        pc = start_pc + i
        lower, upper = struct.unpack_from("<II", prog_bytes, i * 8)
        i_bit = (upper & 0x80000000) != 0
        e_bit = (upper & 0x40000000) != 0
        pre, commit = _emit_upper_c(upper)
        c_lines.append(f"        case {pc}u: {{")
        c_lines.extend(pre)
        if i_bit:
            fval = struct.unpack("<f", struct.pack("<I", lower))[0]
            c_lines.append(f"        {{ uint32_t _ib = 0x{lower:08X}u; memcpy(&vu->i_reg, &_ib, 4u); }} /* {fval:.6g} */")
        else:
            c_lines.extend(_emit_lower_c(lower, pc))
        c_lines.extend(commit)
        if e_bit:
            c_lines.append("        cur_e = 1;")
        c_lines.append("        break; }")

    c_lines.append("        default:")
    c_lines.append("            vu->tpc = pc;")
    c_lines.append("            return cycles;")
    c_lines.append("        }")
    c_lines.append("        cycles++;")
    c_lines.append("        if (pending_end) { vu->tpc = (uint16_t)(pc + 1u); return cycles; }")
    c_lines.append("        if (pending_br) { pc = br_target; pending_br = 0; } else { pc = (uint16_t)(pc + 1u); }")
    c_lines.append("        if (next_br) { pending_br = 1; br_target = next_target; }")
    c_lines.append("        if (cur_e) { pending_end = 1; }")
    c_lines.append("    }")
    c_lines.append("    vu->tpc = pc;")
    c_lines.append("    return cycles;")
    c_lines.append("}")
    c_lines.append("")
    c_lines.append(f"bool {prefix}_register_aot(VvuUnit *vu) {{")
    c_lines.append(f"    return vvu_register_aot(vu, {prefix.upper()}_START_PC, {prefix.upper()}_HASH, {prefix.upper()}_BYTE_LEN, {prefix}_aot_run);")
    c_lines.append("}")
    return h_src, "\n".join(c_lines) + "\n"


def build_selftest_vu1_program() -> bytes:
    """
    Assemble a real PS2 VU1 3D vertex transform + perspective divide + screen projection
    + FTOI4 + XGKICK microprogram:
      VuMem[0..3]: 4x4 MVP matrix columns (vf1..vf4)
      VuMem[4]:    Viewport scale/offset {half_w, half_h, z_scale, 0} (vf5)
      VuMem[5]:    Viewport center {cx, cy, z_bias, 0} (vf6)
      VuMem[6]:    Header {vert_count, in_qw, out_qw, 0}
      VuMem[out_qw]: GIFtag (already unpacked at out_qw, vertex output starts at out_qw + 1)
      For each vertex (3 qwords in: ST, RGBA, POS; 3 qwords out: STQ, RGBAQ, XYZ2):
        - Clip = MVP * POS (MULAx + MADDAy + MADDAz + MADDw)
        - Q = 1.0 / Clip.w (DIV vf0.w, vf12.w)
        - STQ = ST * Q (with Q in .z)
        - Screen = Clip * Q * scale + center
        - XYZ2 = FTOI4(Screen.xy), FTOI0(Screen.z)
      XGKICK out_qw
    """
    pairs: list[tuple[int, int]] = [
        # 0..5: load MVP (vf1..vf4), scale (vf5), center (vf6)
        (u_nop(), l_lq(1, 0, 0)),
        (u_nop(), l_lq(2, 1, 0)),
        (u_nop(), l_lq(3, 2, 0)),
        (u_nop(), l_lq(4, 3, 0)),
        (u_nop(), l_lq(5, 4, 0)),
        (u_nop(), l_lq(6, 5, 0)),
        # 6..9: load header: vi1=count, vi2=in_ptr, vi3=out_ptr, vi4=kick_base
        (u_nop(), l_ilw(1, 6, 0, DEST_X)),
        (u_nop(), l_ilw(2, 6, 0, DEST_Y)),
        (u_nop(), l_ilw(3, 6, 0, DEST_Z)),
        (u_nop(), l_iaddiu(4, 3, 0)),
        # 10: advance out_ptr past GIFtag
        (u_nop(), l_iaddiu(3, 3, 1)),
        # 11 (LOOP): load ST(vf10), RGBA(vf11), POS(vf12)
        (u_nop(), l_lqi(10, 2)),
        (u_nop(), l_lqi(11, 2)),
        (u_nop(), l_lqi(12, 2)),
        # 14..17: vf13 = MVP * vf12
        (u_mulabc(0, 1, 12), l_nop()),
        (u_maddabc(1, 2, 12), l_nop()),
        (u_maddabc(2, 3, 12), l_nop()),
        (u_maddbc(3, 13, 4, 12), l_nop()),
        # 18: Q = 1.0 / vf13.w
        (u_nop(), l_div(0, 3, 13, 3)),
        # 19: vf14.xy = ST * Q, vf14.z = 1.0 * Q (from vf0.w? use vf10.z=1.0 -> STQ!)
        (u_mulq(14, 10, DEST_XYZ), l_nop()),
        # 20: vf15 = Clip * Q
        (u_mulq(15, 13, DEST_XYZ), l_sqi(14, 3)),
        # 21: vf15 = vf15 * scale (vf5)  | store RGBA (vf11)
        (u_mul(15, 15, 5, DEST_XYZ), l_sqi(11, 3)),
        # 22: vf15 = vf15 + center (vf6) | decrement count (vi1 -= 1)
        (u_add(15, 15, 6, DEST_XYZ), l_iaddi(1, 1, -1)),
        # 23: vf16.xy = FTOI4(vf15.xy)
        (u_ftoi4(16, 15, DEST_XY), l_nop()),
        # 24: vf16.z = FTOI0(vf15.z) | branch to LOOP (pc=11) if vi1 != vi0
        # rel11 = target - (pc + 1) = 11 - 25 = -14
        (u_ftoi0(16, 15, DEST_Z), l_ibne(1, 0, 11 - 25)),
        # 25 (delay slot): store XYZ2 (vf16) to out_ptr++
        (u_nop(), l_sqi(16, 3)),
        # 26: XGKICK vi4 + E-bit
        (u_nop(e_bit=True), l_xgkick(4)),
        # 27 (E-bit delay slot): NOP
        (u_nop(), l_nop()),
    ]
    return pack_vu_program(pairs)


def main() -> int:
    ap = argparse.ArgumentParser(description="VitaVU 64-bit VU0/VU1 -> ARMv7 NEON C static lifter")
    ap.add_argument("--in", dest="inp", type=Path, help="Input raw 64-bit VU microprogram .bin")
    ap.add_argument("--out", dest="out", type=Path, required=True, help="Output .c file path (companion _aot.h written alongside)")
    ap.add_argument("--prefix", default="vvu_prog", help="C symbol prefix")
    ap.add_argument("--start-pc", type=int, default=0, help="Start PC in 8-byte instructions")
    ap.add_argument("--selftest-emit", type=Path, help="Emit built-in 3D VU1 selftest binary here and lift it")
    args = ap.parse_args()

    if args.selftest_emit:
        prog = build_selftest_vu1_program()
        args.selftest_emit.parent.mkdir(parents=True, exist_ok=True)
        args.selftest_emit.write_bytes(prog)
    elif args.inp:
        prog = args.inp.read_bytes()
    else:
        ap.error("Specify --in <file.bin> or --selftest-emit <file.bin>")

    h_src, c_src = lift_vu_binary(prog, args.prefix, args.start_pc)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    h_path = args.out.parent / f"{args.prefix}_aot.h"
    h_path.write_text(h_src, encoding="utf-8", newline="\n")
    args.out.write_text(c_src, encoding="utf-8", newline="\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
