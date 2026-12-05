# What we know about the SCP, and how

MediaTek documents none of this publicly. Everything below was learned from the
Jelly Star (MT6789) itself, from MediaTek's GPL kernel drivers and public
bootloader source, from ChromiumOS EC's RV55 port (`chip/mt_scp`), and from
disassembling the stock firmware. Each item says how sure it is:

- **tested**: our firmware relies on it and it works on the phone;
- **seen**: observed (on the phone, or in stock code), not yet used by us;
- **guess**: inferred, unconfirmed.

## The core

| What | Status |
| --- | --- |
| RV32IMAFC: our firmware is built for `riscv32imafc-unknown-none-elf` and runs | tested |
| Two hardware threads (`mhartid` 0 and 1) start at 0 together; ours parks thread 1 in `wfi` | tested |
| No D-cache or I-cache enabled at start: `MCTREN` (CSR `0x7c0`) reads `0x40` after we set bit 6 (VIC) | tested |
| `fence.i` is supported (the stock firmware uses it, and so do we) | tested |
| Traps go to `mtvec` in direct mode; an interrupt arrives as `mcause` = machine external (11) | tested |
| `mideleg`/`medeleg` do not exist on the RV55 (EC's start-up skips them) | seen (EC) |

### MediaTek's own CSRs

| CSR | Use | Status |
| --- | --- | --- |
| `0x5c4` VIC_MILMS_G | write the group number to end an interrupt | tested |
| `0x5c5` VIC_MICAUSE | the interrupt group being raised | tested |
| `0x5d8` VIC_MIMASK_G0, `0x5e0` VIC_MIWAKEUP_G0, `0x5e8` VIC_MILSEL_G0 | enable, wake-up and level/edge per group | tested |
| `0x7c0` MCTREN | bit 0 I-cache, 1 D-cache, 2 ITCM, 3 DTCM, 4 BTB, 5 RAS, 6 VIC, 7 clock gating, 8 MPU | bit 6 tested |
| `0x9c0`, `0x9dc`–`0x9df`, `0x9e0`–`0x9ff` | MPU entries | seen (EC) |
| `0x9c7` | core number in bits 4–7 (the stock loader and interrupt code select per-core registers with it) | seen |
| `0xbd0` | the stock loader sets bits 0 and 4 first thing (`csrsi 0xbd0, 0x11`) | seen, purpose unknown |
| `0x7e0`–`0x7e6` | the stock loader writes 3 to `0x7e0` and clears the rest | seen, purpose unknown |
| `0x8f0`–`0x8fb` | the stock loader clears them all | seen, purpose unknown |
| `mstatus` bits 23 and 25 | the stock loader sets them (`0x800000`, `0x2000000`) besides FS; not standard RV32 bits | seen, purpose unknown |
| `0xbc0` PMU control, `0xb00`–`0xb85` counters | performance counters | seen (EC) |

### MediaTek's own instructions

The stock firmware was built with MediaTek's clang (`md32rv`, CPU `MRV55E03`) and
uses instructions LLVM does not know. Counts are from the stock SRAM image; some
"unknown" words are data in code, so only the frequent, regular ones are listed.

| Encoding | Count | What it seems to be | Status |
| --- | --- | --- | --- |
| 16-bit, quadrant 1, funct3 100, bit 12 set, bits 11–10 `00` (e.g. `9105`, `9005`, `9205`) | 3,100+ | Push and pop of saved registers: they open and close functions (before `mv s0, a0` … and just before `ret`). The slot is `c.srli` with shift ≥ 32, reserved on RV32 | guess (strong) |
| 32-bit OP (`0x33`), funct7 `0x10`, funct3 7 (e.g. `20b57633`) | 940 | Conditional move, `rd = rs1 ? rs2 : rd`: with that reading, the stock SRAM-window set-up writes the values the hardware then needs (see below) | guess (strong) |
| OP, funct7 `0x10`, funct3 1 | 344 | unknown | seen |
| OP-IMM (`0x13`), funct3 5, funct7 `0x10` | 217 | unknown shift variant | seen |
| custom-0 (`0x0b`), funct3 4, 1, 7 | 410 | unknown (loads or stores with update, or multiply-accumulate) | seen |
| custom-1 (`0x2b`), funct3 4, 0 | 240 | unknown | seen |
| custom-2 (`0x5b`) | 135 | unknown | seen |
| OP, funct7 `0x04`/`0x03`/`0x07` with funct3 outside Zbkb/Zicond | ~400 | unknown | seen |
| `.word (5 << 15) | 0x400f` with `t0` = address + op | | Cache operation: op 0x18 invalidates the D-cache, 0x19 a line, 0x14/0x15 write back, 0x1c/0x1d flush, 0x8/0x9 I-cache. Lines are 32 bytes | seen (EC) |

Our firmware uses none of these: standard code runs, and nothing so far needs
them. The cache operations will matter once the caches are on.

## Address map, as the SCP sees it

| SCP address | Application processor | What | Status |
| --- | --- | --- | --- |
| `0x0000_0000` | `0x1050_0000` | SRAM (L2TCM), 768 KB | tested |
| `0x2000_0000` | DRAM, 256 MB window | set by the remap register below | tested |
| `0x6xxx_xxxx` | `0x1xxx_xxxx` | the application processor's peripherals | tested (`0x6000_1b14`) |
| `0x7002_1000` | `0x1072_1000` | clock control (gates at +0x30, sleep control at +0x20) | gates tested |
| `0x7002_4000` | `0x1072_4000` | system configuration | seen |
| `0x7003_0000` | `0x1073_0000` | core 0 configuration: reset, watchdog (+0x30), general registers (+0x40..+0x5c), monitors | GPRs tested |
| `0x7003_2000` | | core 0 interrupt controller | tested |
| `0x7003_3000` | | core 0 timers, six | tested |
| `0x700a_5000` | `0x107a_5000` | secure configuration: DRAM remap, mailbox memory, SRAM access control | tested |
| `0x700f_b000` + 0x1000 n | `0x107f_b000` + 0x1000 n | mailbox n (0–3) control registers | tested |

### DRAM remap

`0x700a_5060` maps the SCP's 256 MB windows onto DRAM; the stock loader writes
`(top nibble of the image's DRAM address) << 16 | 0x600`, after which SCP
`0x2xxx_xxxx` reaches that DRAM. `0x700a_5064`–`0x700a_506c` hold the other
windows. **tested** (the loader copies the image through it).

### Interrupt controller

The MT8192 layout, not MT8188's, although both are "RV55": status +0x10, enable
+0x20, polarity +0x40, group n at +0x50 + 0x10 n, group status +0x150 + 0x10 n,
wake-up enable +0x240, three words of 32 interrupts. **tested** (the stock code
uses +0x240 and +0x50 with stride 0x10 as well).

| IRQ | Source | Status |
| --- | --- | --- |
| 15–20 | timers 0–5 | 15, 16 tested |
| 41 | infrastructure ("awake" requests) | tested |
| 60–63 | mailboxes 0–3 | 61 and 63 tested |

### Time

The kernel keeps a clock filter: each data notification carries our time and an
estimate of its counter, from which it works out an offset; `hf_manager` drops
events not later than the moment a client enabled the sensor. We send times
already in its boot-time terms, from its TIMESYNC (every 10 s; our clock's rate,
measured between them, is 1 000 000 ppm), with the time of arrival taken in the
mailbox interrupt. The offset is then steady. **tested**

## The kernel's protocol

- **Ready:** message 9 (mailbox 1), one word: the SRAM size, `0xc0000`; the
  kernel warns if it differs. **tested** (sent)
- **Awake:** before each message, the kernel sets bit 0 (lock), and after it
  bit 1 (unlock), of `INFRA_IRQ_SET` (`0x1000_1b14`; SCP `0x6000_1b14`, IRQ 41),
  ORed with `0xa0`, and waits for the SCP to clear them: write the bits (masked
  with `0x5f`) to `0x6000_1b18`. **tested**
- **Error information** (message 8, ten words: two numbers and 32 bytes of text)
  is printed by the kernel as `[SCP] Error_info: …`. Our firmware uses it as its
  log. **tested**
- **Sleep control** (message 5, two words: command and argument) must be
  answered with one word on the same id; the kernel waits 100 ms. Commands are
  `enum scp_ipi_cmd` in the kernel's `scp_dvfs.h`. At each start the kernel sends
  the low-power oscillator's trim per clock (`SYNC_ULPOSC_CALI`, argument
  `MHz | trim << 16`): 250, 330 and 400 MHz on this phone. **tested** (received)
- **Clock:** message 4 carries the clock wanted, in MHz; the kernel then waits
  for general register 4 to show it (MediaTek's firmware writes general register
  3 with the request too). **tested**
- **After ready**, the kernel sends: sensor notify (31) `0x40001, 0xb4`, the
  sensor driver's "ready"; logger control (17) `"LOG"` + 1, a 1.5 MB log buffer
  in DRAM and its size; and the modem link (3) `0x20000` with its shared memory
  at `0x8e810000`. **seen**

## Quirks on the Linux side

- Linux reads zeros from SCP SRAM (`0x1050_0000`) and its writes there are
  dropped: the secure firmware's DEVAPC.
- Reading the SCP's DRAM regions (`0x8f00_0000`, `0xbf80_0000`) from Linux hangs
  the phone until the watchdog resets it.
- While the kernel thinks the SCP is down, its logger thread retries message 17
  every 2 ms and floods the kernel log with `pre_cb fail`, pushing older lines
  out; read `/proc/kmsg` live, or filter.
