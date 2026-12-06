# Usage: stock-csr-probe.py SRAM_IMAGE OUTPUT CSR_A CSR_B (read the values with
# research/scp/probes/scp-pc-trace: its 'stage' and 'detail' are GPR6 and GPR7).
# After MediaTek's idle wfi, copy two CSRs into core 0's general registers 6
# and 7 (readable from Linux). Code over the exception-dump function (0x21c2c),
# which runs only after a crash.
import struct, sys
src, out, c6, c7 = sys.argv[1], sys.argv[2], int(sys.argv[3], 0), int(sys.argv[4], 0)
d = bytearray(open(src, 'rb').read())
T0, T1 = 5, 6
def csrr(rd, csr): return (csr << 20) | (2 << 12) | (rd << 7) | 0x73
def sw(rs2, base, off): return ((off >> 5) << 25) | (rs2 << 20) | (base << 15) | (2 << 12) | ((off & 31) << 7) | 0x23
def lui(rd, imm20): return (imm20 << 12) | (rd << 7) | 0x37
def jal(rd, pc, target):
    o = target - pc
    return (((o >> 20) & 1) << 31) | (((o >> 1) & 0x3ff) << 21) | (((o >> 11) & 1) << 20) | (((o >> 12) & 0xff) << 12) | (rd << 7) | 0x6f
at = 0x21c2c
code = [lui(T1, 0x70030), csrr(T0, c6), sw(T0, T1, 0x58), csrr(T0, c7), sw(T0, T1, 0x5c)]
code.append(jal(0, at + 4 * len(code), 0x13f46))
for i, w in enumerate(code):
    struct.pack_into('<I', d, at + 4 * i, w)
assert struct.unpack_from('<I', d, 0x4564)[0] == jal(1, 0x4564, 0x13f46)
struct.pack_into('<I', d, 0x4564, jal(1, 0x4564, at))
open(out, 'wb').write(d)
