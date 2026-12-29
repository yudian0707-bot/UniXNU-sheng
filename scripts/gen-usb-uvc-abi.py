#!/usr/bin/env python3
"""Generate scripts/usb-uvc-<BUILD>.json from a decompressed arm64e macOS kernelcache,
preserving method signatures, macro roles, and helper bindings from scripts/usb-uvc-26C5035r.json."""
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent


def load_gen_board_abi():
    spec = importlib.util.spec_from_file_location('gen_board_abi', HERE / 'gen-board-abi.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def mangled_suffixes_with_const(cls, methods_by_slot):
    """Return {slot: (is_const, suffix)} using clang++ arm64e mangling."""
    lines = [
        '#include <stdint.h>',
        'typedef int IOReturn; typedef uint32_t IOOptionBits; typedef uint32_t UInt32;',
        'class IOService; class IOMemoryDescriptor; class OSDictionary; class OSObject;',
        'class IOWorkLoop; class IOUSBHostPipe; class AppleUSBIORequest;',
        'namespace StandardUSB { struct EndpointDescriptor; struct ConfigurationDescriptor; struct DeviceDescriptor; }',
        f'struct {cls} {{',
    ]
    for slot, m in sorted(methods_by_slot.items()):
        qual = ' const' if m.get('const') else ''
        lines.append(f' {m["returns"]} Pslot{slot}X({m["parameters"]}){qual};')
    lines.append('};')
    for slot, m in sorted(methods_by_slot.items()):
        qual = ' const' if m.get('const') else ''
        params = m['parameters'].strip()
        if params:
            parts = [p.strip() for p in params.split(',')]
            named = ', '.join(f'{p} a{i}' for i, p in enumerate(parts))
        else:
            named = ''
        ret = m['returns'].strip()
        body = '' if ret == 'void' else ('static int dummy; return *(decltype(&dummy))0;' if '&' in ret else 'return {};')
        if ret == 'uint32_t &':
            body = 'static uint32_t dummy = 0; return dummy;'
        lines.append(f'{ret} {cls}::Pslot{slot}X({named}){qual} {{ {body} }}')
    with tempfile.TemporaryDirectory() as work:
        src, obj = Path(work) / 'probe.cpp', Path(work) / 'probe.o'
        src.write_text('\n'.join(lines) + '\n')
        subprocess.run(
            ['xcrun', '--sdk', 'iphoneos', 'clang++', '-target', 'arm64e-apple-ios27.0',
             '-std=c++17', '-c', str(src), '-o', str(obj)],
            check=True,
        )
        syms = subprocess.check_output(['xcrun', 'nm', '-gj', str(obj)], text=True).split()
    out = {}
    for slot, m in sorted(methods_by_slot.items()):
        tag = f'Pslot{slot}X'
        marker = f'{len(tag)}{tag}'
        hits = [s for s in syms if marker in s]
        if len(hits) != 1:
            raise SystemExit(f'{cls} slot {slot}: mangling failed ({hits})')
        s = hits[0]
        is_const = bool(m.get('const'))
        suffix = s[s.index(marker) + len(marker):]
        out[slot] = (is_const, suffix)
    return out


def build_class(gba, kc, ref_cls, entry='com.apple.iokit.IOUSBHostFamily'):
    cls = ref_cls['class']
    start, slots = kc.vtable(entry, cls)
    base = kc.service_slots()
    pure = kc.pure()
    pure_slots = [i for i, (t, _) in enumerate(slots) if t == pure]
    text_lo, text_hi = kc.kernel_text()

    iosvc_overrides = []
    for i, (t, _) in enumerate(slots[:base]):
        if not (text_lo <= t < text_hi):
            names = kc.names.get(t, [])
            sym = next((n for n in names if f'{len(cls)}{cls}' in n), names[0] if names else '')
            if sym:
                iosvc_overrides.append([i, sym])

    roles = gba.reference_roles(ref_cls, [d for _, d in slots])
    ref_methods = {int(k): v for k, v in ref_cls['methods'].items()}
    reviewed = {}
    for ref_slot, new_slot in roles.items():
        if ref_slot in ref_methods:
            reviewed[new_slot] = ref_methods[ref_slot]

    methods_for_mangle = {}
    for slot in range(base, len(slots)):
        m = reviewed.get(slot, {'returns': 'void', 'parameters': '', 'const': False})
        methods_for_mangle[slot] = m
    suffixes = mangled_suffixes_with_const(cls, methods_for_mangle)

    requests = []
    for slot in range(base, len(slots)):
        is_const, suf = suffixes[slot]
        prefix = f'_ZNK{len(cls)}{cls}' if is_const else f'_ZN{len(cls)}{cls}'
        requests.append((prefix, slot, suf, slots[slot][1]))

    names = gba.opaque_names(requests)
    methods = {}
    for (_, slot, _, _), name in zip(requests, names):
        m = methods_for_mangle[slot]
        methods[str(slot)] = {
            'name': name,
            'returns': m['returns'],
            'parameters': m['parameters'],
            'const': bool(m.get('const', False)),
        }

    macros = {}
    for ref_slot_s, macro in ref_cls.get('macros', {}).items():
        ref_slot = int(ref_slot_s)
        if ref_slot not in roles:
            raise SystemExit(f'{cls}: macro {macro} (ref slot {ref_slot}) not found by diversity')
        macros[str(roles[ref_slot])] = macro

    return {
        'class': cls,
        'vtable': hex(start),
        'base_slots': base,
        'instance_size': hex(kc.instance_size(entry, cls)),
        'pure_slots': pure_slots,
        'ioservice_overrides': iosvc_overrides,
        'slots': [[hex(t), hex(d)] for t, d in slots],
        'methods': methods,
        'macros': macros,
        'bindings': kc.bindings(entry, cls),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--kernelcache', type=Path, required=True)
    ap.add_argument('--reference', type=Path, default=HERE / 'usb-uvc-26C5035r.json')
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()

    gba = load_gen_board_abi()
    kc = gba.Collection(args.kernelcache)
    ref = json.loads(args.reference.read_text())

    # Resolve all helper symbols across IOUSBHostFamily / AppleUSBCommon / kernelcache
    all_syms = {}
    for entry_syms in kc.by_entry.values():
        for name, va in entry_syms.items():
            all_syms.setdefault(name, va)
    helpers = {}
    for name in ref['helpers']:
        va = kc.by_entry.get('com.apple.iokit.IOUSBHostFamily', {}).get(name) or all_syms.get(name)
        if va is None:
            raise SystemExit(f'Missing helper symbol in kernelcache: {name}')
        helpers[name] = hex(va)

    out = {
        'kernelcache_sha256': kc.sha256,
        'collection_slide': hex(gba.NATIVE_LINK_ADDRESS - kc.cache.base),
        'controller': build_class(gba, kc, ref['controller']),
        'port': build_class(gba, kc, ref['port']),
        'helpers': helpers,
    }
    args.output.write_text(json.dumps(out, indent=1) + '\n')
    print(f"wrote {args.output.name}: controller={len(out['controller']['slots'])} port={len(out['port']['slots'])} helpers={len(helpers)}")


if __name__ == '__main__':
    main()
