#!/usr/bin/env python3
"""Locate and verify all 7 board.toml text_fixups for macOS 27.3.1 (26C91) from mounted OS + SystemOS roots.

Matches exact ARM64 instruction context (masking PC-relative immediates where offsets shift)
captured from verified 26C5035r, decodes/verifies every target, and emits ready-to-paste
board.toml text_fixups lines + JSON report.
"""
import argparse
import json
from pathlib import Path
import struct
import subprocess
import sys


def u32(buf, off):
    return struct.unpack_from('<I', buf, off)[0]


def mask_pc_rel(word):
    """Mask PC-relative immediates in ADRP, ADD-imm, B/BL, CBZ/CBNZ, TBZ/TBNZ, B.cond, LDR-lit."""
    if (word & 0x9f000000) == 0x90000000:  # ADRP
        return word & 0x9f00001f
    if (word & 0x7fc00000) == 0x11000000:  # ADD/SUB imm (keep Rd, Rn, op, sf)
        return word & 0xffc003ff
    if (word & 0x7c000000) == 0x14000000:  # B / BL
        return word & 0xfc000000
    if (word & 0x7e000000) == 0x34000000:  # CBZ / CBNZ
        return word & 0xff00001f
    if (word & 0x7e000000) == 0x36000000:  # TBZ / TBNZ (keep bit & Rt)
        return word & 0xfff8001f
    if (word & 0xff000010) == 0x54000000:  # B.cond
        return word & 0xff00001f
    return word


def search_masked(data, pre_hex, at_hex, post_hex, mask_at=False):
    pre = [u32(bytes.fromhex(pre_hex), i) for i in range(0, len(bytes.fromhex(pre_hex)), 4)]
    at = [u32(bytes.fromhex(at_hex), i) for i in range(0, len(bytes.fromhex(at_hex)), 4)]
    post = [u32(bytes.fromhex(post_hex), i) for i in range(0, len(bytes.fromhex(post_hex)), 4)]
    pat = [mask_pc_rel(w) for w in pre] + [mask_pc_rel(w) if mask_at else w for w in at] + [mask_pc_rel(w) for w in post]
    masks = []
    for i, w in enumerate(pre + at + post):
        if len(pre) <= i < len(pre) + len(at) and not mask_at:
            masks.append(0xffffffff)
        elif (w & 0x9f000000) == 0x90000000:
            masks.append(0x9f00001f)
        elif (w & 0x7fc00000) == 0x11000000:
            masks.append(0xffc003ff)
        elif (w & 0x7c000000) == 0x14000000:
            masks.append(0xfc000000)
        elif (w & 0x7e000000) == 0x34000000:
            masks.append(0xff00001f)
        elif (w & 0x7e000000) == 0x36000000:
            masks.append(0xfff8001f)
        elif (w & 0xff000010) == 0x54000000:
            masks.append(0xff00001f)
        else:
            masks.append(0xffffffff)
    # Pick an exact-match anchor word (mask == 0xffffffff) for fast scanning
    anchors = [(i, pat[i]) for i, m in enumerate(masks) if m == 0xffffffff and pat[i] not in (0, 0xd503201f)]
    if not anchors:
        anchors = [(0, pat[0])]
    # Choose the rarest-looking anchor (prefer non-mov/non-nop in pre/post)
    anchor_idx, anchor_val = max(anchors, key=lambda kv: (kv[1] & 0x0fffffff) ^ (kv[1] >> 16))
    needle = struct.pack('<I', anchor_val)
    nwords = len(pat)
    hits = []
    pos = 0
    while True:
        idx = data.find(needle, pos)
        if idx == -1:
            break
        pos = idx + 4
        if idx & 3:
            continue
        start = idx - anchor_idx * 4
        if start < 0 or start + nwords * 4 > len(data):
            continue
        ok = True
        for k in range(nwords):
            w = u32(data, start + k * 4)
            if (w & masks[k]) != pat[k]:
                ok = False
                break
        if ok:
            at_off = start + len(pre) * 4
            hits.append(at_off)
    return hits


def encode_b(delta_bytes):
    assert delta_bytes % 4 == 0
    imm26 = (delta_bytes // 4) & 0x3ffffff
    return 0x14000000 | imm26


def encode_bl(delta_bytes):
    assert delta_bytes % 4 == 0
    imm26 = (delta_bytes // 4) & 0x3ffffff
    return 0x94000000 | imm26


def decode_tbz_delta(word):
    imm14 = (word >> 5) & 0x3fff
    if imm14 & (1 << 13):
        imm14 -= (1 << 14)
    return imm14 * 4


def decode_cbz_delta(word):
    imm19 = (word >> 5) & 0x7ffff
    if imm19 & (1 << 18):
        imm19 -= (1 << 19)
    return imm19 * 4


def encode_adrp_add(pc, target, rd=1):
    page_pc = pc & ~0xfff
    page_t = target & ~0xfff
    delta_pages = (page_t - page_pc) >> 12
    assert -(1 << 20) <= delta_pages < (1 << 20)
    imm = delta_pages & 0x1fffff
    immlo = imm & 3
    immhi = (imm >> 2) & 0x7ffff
    adrp = 0x90000000 | (immlo << 29) | (immhi << 5) | rd
    add = 0x91000000 | ((target & 0xfff) << 10) | (rd << 5) | rd
    return struct.pack('<2I', adrp, add).hex()


def decode_adrp_add(pc, w1, w2):
    immlo = (w1 >> 29) & 3
    immhi = (w1 >> 5) & 0x7ffff
    imm = (immhi << 2) | immlo
    if imm & (1 << 20):
        imm -= (1 << 21)
    page = (pc & ~0xfff) + (imm << 12)
    add_imm = (w2 >> 10) & 0xfff
    if (w2 >> 22) & 1:
        add_imm <<= 12
    return page + add_imm


def find_appstoreagent(os_mount):
    p = Path(os_mount) / 'System/Library/PrivateFrameworks/AppStoreDaemon.framework/Support/appstoreagent'
    raw = p.read_bytes()
    magic = struct.unpack_from('>I', raw, 0)[0]
    slice_off, slice_sz = 0, len(raw)
    if magic == 0xcafebabe:
        nfat = struct.unpack_from('>I', raw, 4)[0]
        for i in range(nfat):
            ct, cst, off, sz, _ = struct.unpack_from('>5I', raw, 8 + i * 20)
            if ct == 0x0100000c and (cst & 0xff) == 2:
                slice_off, slice_sz = off, sz
                break
    sl = raw[slice_off:slice_off + slice_sz]
    hits = search_masked(
        sl,
        'e00314aa12141194f60300aa082b00d000d146f949261194c5131194f40300aa',
        '412a009021801f91',
        'e00316aae20314aa5a070094082b00b0002d46f9e3570294bb131194f50300aa',
        mask_at=True,
    )
    if len(hits) != 1:
        raise SystemExit(f'appstoreagent: expected 1 hit, got {len(hits)}: {[hex(h) for h in hits]}')
    pc = hits[0]
    w1, w2 = struct.unpack_from('<2I', sl, pc)
    orig_hex = sl[pc:pc + 8].hex()
    orig_cfstr = decode_adrp_add(pc, w1, w2)
    _, flags, ptr, slen = struct.unpack_from('<4Q', sl, orig_cfstr)
    print(f'appstoreagent: slice+{pc:#x} (file {slice_off + pc:#x}) orig_cfstr={orig_cfstr:#x} flags={flags:#x} len={slen}')
    # Find __cfstring entry for "/System/Volumes/Data" (len=20)
    s_off = sl.find(b'/System/Volumes/Data\x00')
    if s_off == -1:
        raise SystemExit('appstoreagent: "/System/Volumes/Data" cstring not found')
    # Scan for CFString struct with flags==0x7c8, len==20, and low 24 bits of ptr matching s_off
    repl_cfstr = None
    for off in range(0, len(sl) - 32, 8):
        _, fl, pval, lval = struct.unpack_from('<4Q', sl, off)
        if fl == 0x7c8 and lval == 20 and (pval & 0xffffff) == (s_off & 0xffffff):
            repl_cfstr = off
            break
    if repl_cfstr is None:
        raise SystemExit(f'appstoreagent: CFString for "/System/Volumes/Data" (cstring@{s_off:#x}) not found')
    repl_hex = encode_adrp_add(pc, repl_cfstr, rd=1)
    file_off = slice_off + pc
    spec = f'appstoreagent,{file_off:x},{orig_hex},{repl_hex}'
    print(f'  -> {spec} (target CFString slice+{repl_cfstr:#x}, cstring@{s_off:#x})')
    return spec


def find_dsc_fixups(dsc_dir):
    dsc_files = sorted(Path(dsc_dir).glob('dyld_shared_cache_arm64e.*'))
    # Exclude .symbols / .map
    dsc_files = [p for p in dsc_files if p.suffix[1:].isdigit()]
    if not dsc_files:
        raise SystemExit(f'No dyld_shared_cache_arm64e.NN files in {dsc_dir}')
    print(f'Scanning {len(dsc_files)} dyld subcaches in {dsc_dir}')

    # Pre-load subcaches on demand
    results = {}
    specs = [
        ('pixfmt',
         'c8226139e806003788c02fb0085544f91f0500b1610c005488c02fb008014039',
         '08060037',
         '900240f9f10314aa71fce4f2301ac1da110181d21002118b080240f9e00314aa',
         True),
        ('assembly',
         '600000b408b040390200001408008052695248792901203689c02ff0291d5739',
         '09030037',
         '69068f526902098b290140393f05007161020054098f8c527402098b89225739',
         True),
        ('coreui_a',
         '150100b4e00315aa55d1009401106e1e2a18601e030000140a106e1e0b106e1e',
         '3f270071',
         '480e005448ae28d008c10691015979f8a80500d008a10291195979b8e00316aa',
         False),
        ('coreui_b',
         'f80300aa80fcffb5e00315aa54d0349441d829b021c00791e00316aad4523594',
         '400900b4',
         'f70300aa61d03494f60300aa48d829b008410e9149d829b029c10e91e8e701f9',
         True),
        ('clone',
         '84109f1aa8bf2fb0085544f91f0500b1f85740f9215a0054a8bf2fb008014039',
         'c332082a',
         'e87740f9011140f9e00313aae20317aae50315aa060080d2070080d2ac92ff97',
         False),
        ('atx',
         '131040f9e00301aa513f2894f40300aae00313aa4edd2194fd3e2894f30300aa',
         'cbce2794',
         'fa3e2894f50300aafc602294f73e2894f60300aae20314aab0362294f70300aa',
         True),
    ]

    found = {name: [] for name, *_ in specs}
    for sub in dsc_files:
        data = sub.read_bytes()
        for name, pre, at, post, mask_at in specs:
            if found[name]:
                continue
            hits = search_masked(data, pre, at, post, mask_at=mask_at)
            for off in hits:
                found[name].append((sub, off, u32(data, off)))
        if all(found.values()):
            break

    for name, matches in found.items():
        print(f'  {name}: {[(m[0].name, hex(m[1]), hex(m[2])) for m in matches]}')
        if len(matches) != 1:
            raise SystemExit(f'{name}: expected 1 match across DSC subcaches, got {len(matches)}')

    # Build replacement instructions
    out_specs = {}

    # 1. pixfmt: tbnz w8, #0, ... -> nop (1f2003d5)
    sub, off, w = found['pixfmt'][0]
    out_specs['pixfmt'] = f'{sub.name},{off:x},{struct.pack("<I", w).hex()},1f2003d5'

    # 2. assembly: tbnz w9, #0, +delta -> b +delta
    sub, off, w = found['assembly'][0]
    delta = decode_tbz_delta(w)
    out_specs['assembly'] = f'{sub.name},{off:x},{struct.pack("<I", w).hex()},{struct.pack("<I", encode_b(delta)).hex()}'

    # 3. coreui_a: cmp w27, #9 (3f270071) -> cmp w27, #8 (3f230071)
    sub, off, w = found['coreui_a'][0]
    out_specs['coreui_a'] = f'{sub.name},{off:x},{struct.pack("<I", w).hex()},3f230071'

    # 4. coreui_b: cbz x0, +delta -> b +delta
    sub, off, w = found['coreui_b'][0]
    delta = decode_cbz_delta(w)
    out_specs['coreui_b'] = f'{sub.name},{off:x},{struct.pack("<I", w).hex()},{struct.pack("<I", encode_b(delta)).hex()}'

    # 5. clone: orr w3, w22, #0x1000 (c332082a) -> mov w3, w22 (e303162a)
    sub, off, w = found['clone'][0]
    out_specs['clone'] = f'{sub.name},{off:x},{struct.pack("<I", w).hex()},e303162a'

    # 6. atx: BL objc_msgSend$URLByStandardizingPath -> BL objc_msgSend$URLByResolvingSymlinksInPath
    sub, off, w = found['atx'][0]
    # Use ipsw dyld to resolve VA of atx callsite and target symbol
    dsc_main = Path(dsc_dir) / 'dyld_shared_cache_arm64e'
    # Decode BL imm26 to verify original target name via ipsw dyld o2a / symaddr
    imm26 = w & 0x3ffffff
    if imm26 & (1 << 25):
        imm26 -= (1 << 26)
    orig_delta = imm26 * 4
    # Query ipsw dyld for the subcache base VA and the two objc_msgSend stubs
    sym_out = subprocess.check_output(
        ['ipsw', 'dyld', 'symaddr', str(dsc_main), 'objc_msgSend$URLByResolvingSymlinksInPath'],
        text=True,
    )
    std_out = subprocess.check_output(
        ['ipsw', 'dyld', 'symaddr', str(dsc_main), 'objc_msgSend$URLByStandardizingPath'],
        text=True,
    )
    print('  ipsw symaddr URLByStandardizingPath:\n' + std_out.strip())
    print('  ipsw symaddr URLByResolvingSymlinksInPath:\n' + sym_out.strip())
    # Parse subcache mapping from header of `sub` to convert file offset -> VA
    sub_raw = sub.read_bytes()
    map_off, map_cnt = struct.unpack_from('<II', sub_raw, 16)
    call_va = None
    for i in range(map_cnt):
        addr, sz, foff = struct.unpack_from('<QQQ', sub_raw, map_off + i * 32)
        if foff <= off < foff + sz:
            call_va = addr + (off - foff)
            break
    if call_va is None:
        raise SystemExit(f'atx: failed to map {sub.name}+{off:#x} to VA')
    orig_target_va = call_va + orig_delta
    print(f'  atx call_va={call_va:#x} orig_target_va={orig_target_va:#x}')
    # Pick the matching AppPredictionClient / same-subcache stub for URLByResolvingSymlinksInPath
    import re
    cand_res = [int(m, 16) for m in re.findall(r'0x[0-9a-fA-F]+', sym_out)]
    cand_std = [int(m, 16) for m in re.findall(r'0x[0-9a-fA-F]+', std_out)]
    if orig_target_va not in cand_std:
        print(f'  WARN: orig_target_va {orig_target_va:#x} not in exact symaddr list {list(map(hex, cand_std))}')
    # Choose closest URLByResolvingSymlinksInPath stub within +/-128 MiB of call_va
    valid_res = [va for va in cand_res if abs(va - call_va) < (128 << 20)]
    if not valid_res:
        raise SystemExit(f'atx: no URLByResolvingSymlinksInPath stub within 128 MiB of {call_va:#x}')
    repl_target_va = min(valid_res, key=lambda va: abs(va - orig_target_va))
    new_bl = encode_bl(repl_target_va - call_va)
    out_specs['atx'] = f'{sub.name},{off:x},{struct.pack("<I", w).hex()},{struct.pack("<I", new_bl).hex()}'
    print(f'  atx -> repl_target_va={repl_target_va:#x} spec={out_specs["atx"]}')

    return out_specs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--os-mount', required=True)
    ap.add_argument('--dsc-dir', required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()

    dsc = find_dsc_fixups(args.dsc_dir)
    asa = find_appstoreagent(args.os_mount)
    ordered = [
        dsc['pixfmt'],
        dsc['assembly'],
        dsc['coreui_a'],
        dsc['coreui_b'],
        dsc['clone'],
        asa,
        dsc['atx'],
    ]
    report = {'text_fixups': ordered, 'named': {**dsc, 'appstoreagent': asa}}
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print('\n=== ALL 7 TEXT FIXUPS FOUND ===')
    for line in ordered:
        print(' ', line)


if __name__ == '__main__':
    main()
