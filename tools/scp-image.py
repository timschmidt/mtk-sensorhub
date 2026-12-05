#!/usr/bin/env python3
"""MediaTek's image container, as the SCP partition holds it.

    scp-image.py list IMAGE
    scp-image.py extract IMAGE FOLDER
    scp-image.py replace IMAGE NAME FILE OUTPUT

Each part has a 512-byte header (magic 0x58881688, size, name; an extended header,
magic 0x58891689, gives the header size and alignment), then its data, padded to
the alignment. The SCP partition holds tinysys-scp-RV55_A (the SRAM image, whose
first 8 KB are the loader), tinysys-scp-RV55_A_dram, and after each a cert1 and a
cert2. The bootloader reads parts by name; while the phone is unlocked it checks
no certificate. `replace` swaps one part's data and keeps the rest as it was.
"""
import struct
import sys
from pathlib import Path

MAGIC, EXTENDED = 0x58881688, 0x58891689


def parts(data):
    offset = 0
    while offset + 512 <= len(data):
        magic, size, name = struct.unpack_from('<II32s', data, offset)
        if magic != MAGIC:
            break
        extended, header, _, kind, last, align = struct.unpack_from('<6I', data, offset + 0x30)
        if extended != EXTENDED or header < 512 or align == 0:
            raise ValueError(f'unexpected header at {offset:#x}')
        yield dict(offset=offset, name=name.split(b'\0')[0].decode(), size=size, header=header, kind=kind,
                   last=last, align=align)
        if last:
            break
        offset = (offset + header + size + align - 1) // align * align


def main():
    command, image = sys.argv[1], Path(sys.argv[2])
    data = image.read_bytes()
    found = list(parts(data))
    if command == 'list':
        for part in found:
            print(f"{part['offset']:#9x} {part['name']:26} {part['size']:#9x} bytes, type {part['kind']:#x}")
    elif command == 'extract':
        folder = Path(sys.argv[3])
        folder.mkdir(parents=True, exist_ok=True)
        for part in found:
            start = part['offset'] + part['header']
            (folder / f"{part['name']}@{part['offset']:x}.bin").write_bytes(data[start:start + part['size']])
    elif command == 'replace':
        name, replacement, output = sys.argv[3], Path(sys.argv[4]).read_bytes(), Path(sys.argv[5])
        result = bytearray()
        for part in found:
            header = bytearray(data[part['offset']:part['offset'] + part['header']])
            body = data[part['offset'] + part['header']:part['offset'] + part['header'] + part['size']]
            if part['name'] == name:
                body = replacement
                struct.pack_into('<I', header, 4, len(body))
            result += header + body
            result += bytes(-len(result) % part['align'])
        if len(result) > len(data):
            raise SystemExit(f'{len(result):#x} bytes do not fit the {len(data):#x}-byte partition')
        output.write_bytes(bytes(result) + bytes(len(data) - len(result)))
    else:
        raise SystemExit(__doc__)


if __name__ == '__main__':
    main()
