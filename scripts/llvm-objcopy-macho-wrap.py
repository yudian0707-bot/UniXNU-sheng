#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause-Patent
# Thin wrapper around LLVM 19 llvm-objcopy adding Mach-O 64-bit --globalize-symbol support
# (upstreamed in LLVM 20) for x86_64 macOS fallback runners where only prebuilt LLVM 19.1.7 exists.
import os
import pathlib
import struct
import subprocess
import sys

REAL = os.environ.get('LLVM_OBJCOPY_REAL') or str(pathlib.Path(__file__).resolve().with_name('llvm-objcopy-real'))


def globalize_macho64(path: pathlib.Path, targets: set[str]) -> None:
    data = bytearray(path.read_bytes())
    if len(data) < 32:
        raise SystemExit(f'llvm-objcopy-wrap: {path}: file too small')
    magic, _, _, _, ncmds, _, _, _ = struct.unpack_from('<8I', data, 0)
    if magic != 0xFEEDFACF:
        raise SystemExit(f'llvm-objcopy-wrap: {path}: expected 64-bit Mach-O, got {hex(magic)}')

    symtab = None
    dysymtab_off = None
    dysymtab = None
    sections = []
    off = 32
    for _ in range(ncmds):
        cmd, cmdsize = struct.unpack_from('<II', data, off)
        if cmd == 0x19:  # LC_SEGMENT_64
            nsects = struct.unpack_from('<I', data, off + 64)[0]
            sec_off = off + 72
            for _ in range(nsects):
                reloff, nreloc = struct.unpack_from('<II', data, sec_off + 56)
                if nreloc:
                    sections.append((reloff, nreloc))
                sec_off += 80
        elif cmd == 0x02:  # LC_SYMTAB
            symtab = struct.unpack_from('<4I', data, off + 8)
        elif cmd == 0x0B:  # LC_DYSYMTAB
            dysymtab_off = off
            dysymtab = list(struct.unpack_from('<18I', data, off + 8))
        off += cmdsize

    if symtab is None:
        raise SystemExit(f'llvm-objcopy-wrap: {path}: missing LC_SYMTAB')
    symoff, nsyms, stroff, strsize = symtab

    syms = []
    changed = 0
    for i in range(nsyms):
        n_strx, n_type, n_sect, n_desc, n_value = struct.unpack_from('<IBBHQ', data, symoff + i * 16)
        name = ''
        if n_strx and n_strx < strsize:
            end = data.find(0, stroff + n_strx, stroff + strsize)
            if end < 0:
                end = stroff + strsize
            name = data[stroff + n_strx:end].decode('utf-8', 'replace')
        if name in targets and (n_type & 0xE0) == 0:
            n_type = (n_type | 0x01) & ~0x10  # set N_EXT, clear N_PEXT
            changed += 1
        syms.append((n_strx, n_type, n_sect, n_desc, n_value))

    if not changed:
        return

    # Partition nlist_64 table in Mach-O canonical order: locals, external defined, undefined.
    locals_idx, extdef_idx, undef_idx = [], [], []
    for i, (_, n_type, _, _, _) in enumerate(syms):
        if (n_type & 0xE0) != 0 or (n_type & 0x01) == 0:
            locals_idx.append(i)
        elif (n_type & 0x0E) == 0:  # N_UNDF
            undef_idx.append(i)
        else:
            extdef_idx.append(i)

    new_order = locals_idx + extdef_idx + undef_idx
    old_to_new = [0] * nsyms
    for new_i, old_i in enumerate(new_order):
        old_to_new[old_i] = new_i

    for new_i, old_i in enumerate(new_order):
        struct.pack_into('<IBBHQ', data, symoff + new_i * 16, *syms[old_i])

    for reloff, nreloc in sections:
        for r in range(nreloc):
            ro = reloff + r * 8
            r_addr, r_info = struct.unpack_from('<iI', data, ro)
            if r_addr < 0:
                continue
            if (r_info >> 27) & 1:  # r_extern
                sym_i = r_info & 0xFFFFFF
                if sym_i < nsyms:
                    r_info = (r_info & ~0xFFFFFF) | old_to_new[sym_i]
                    struct.pack_into('<iI', data, ro, r_addr, r_info)

    if dysymtab is not None and dysymtab_off is not None:
        dysymtab[0] = 0
        dysymtab[1] = len(locals_idx)
        dysymtab[2] = len(locals_idx)
        dysymtab[3] = len(extdef_idx)
        dysymtab[4] = len(locals_idx) + len(extdef_idx)
        dysymtab[5] = len(undef_idx)
        struct.pack_into('<18I', data, dysymtab_off + 8, *dysymtab)
        indirect_off, nindirect = dysymtab[12], dysymtab[13]
        for k in range(nindirect):
            io = indirect_off + k * 4
            val = struct.unpack_from('<I', data, io)[0]
            if val < nsyms:
                struct.pack_into('<I', data, io, old_to_new[val])

    tmp = path.with_name(path.name + '.tmp-glob')
    tmp.write_bytes(data)
    os.replace(tmp, path)


def self_test() -> int:
    import tempfile
    bin_dir = pathlib.Path(__file__).resolve().parent
    with tempfile.TemporaryDirectory() as td:
        d = pathlib.Path(td)
        src = d / 'globtest.cpp'
        src.write_text('struct S { S(); }; S::S() {} static S g_s;\n')
        obj, late, linked = d / 'globtest.o', d / 'globtest.late.o', d / 'globtest.linked.o'
        sdk = subprocess.check_output(['xcrun', '--sdk', 'iphoneos', '--show-sdk-path'], text=True).strip()
        subprocess.run(['xcrun', 'clang++', '-target', 'arm64e-apple-ios17.0', '-isysroot', sdk,
                        '-c', str(src), '-o', str(obj)], check=True)
        subprocess.run([str(pathlib.Path(__file__).resolve()),
                        '--remove-section=__DATA,__mod_init_func',
                        '--globalize-symbol=__GLOBAL__sub_I_globtest.cpp', str(obj), str(late)], check=True)
        syms = subprocess.check_output([str(bin_dir / 'llvm-nm'), '-g', str(late)], text=True)
        if '__GLOBAL__sub_I_globtest.cpp' not in syms:
            raise SystemExit(f'llvm-objcopy-wrap self-test failed: {syms}')
        subprocess.run(['xcrun', 'ld', '-r', '-arch', 'arm64e', str(late), '-o', str(linked)], check=True)
        print('llvm-objcopy Mach-O --globalize-symbol self-test PASSED')
    return 0


def main() -> int:
    args = sys.argv[1:]
    if args == ['--self-test']:
        return self_test()
    targets: set[str] = set()
    rest: list[str] = []
    i = 0
    while i < len(args):
        a = args[i]
        if a.startswith('--globalize-symbol='):
            targets.add(a.split('=', 1)[1])
        elif a == '--globalize-symbol' and i + 1 < len(args):
            i += 1
            targets.add(args[i])
        else:
            rest.append(a)
        i += 1

    if not targets:
        os.execv(REAL, [REAL] + args)

    subprocess.run([REAL] + rest, check=True)
    positionals = [a for a in rest if not a.startswith('-')]
    if not positionals:
        raise SystemExit('llvm-objcopy-wrap: could not determine output file')
    globalize_macho64(pathlib.Path(positionals[-1]), targets)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
