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

### Timers

Six per core at +0x10 n: enable/clock (+0), reset value (+4), current (+8), IRQ
control (+0xc: enable bit 0, status bit 4, clear bit 5). They count **down** from
the reset value, interrupt at zero and reload. The reset value and interrupt
enable can only be changed while the timer is stopped. Clock 0 is the 32 kHz
clock, which runs in sleep. **tested** (Embassy's time driver runs on timers 0
and 1).

## Buses and sensors

The stock firmware's tables (at `0x722c0` and `0x72aa0` in its SRAM image):

| Bus | Base | DMA | Pins on the Jelly Star |
| --- | --- | --- | --- |
| I2C0 | `0x7002_8000` | `0x7003_1100` | GPIO 132/133 in mode 2 (`SCP_SCL0`/`SCP_SDA0`) |
| I2C1 | `0x7002_9000` | `0x7003_1200` | not routed |
| I2C2 | `0x7002_e000` | `0x7003_1300` | not routed |
| SPI0 | `0x7002_a000` | | not routed |
| SPI1 | `0x7002_b000` | | GPIO 38–41 in mode 2 (`SCP_SPI1_CK/CS/MO/MI`) |

Pin functions are in the kernel's `mt6789-pinfunc.h`; the modes in use read from
`/sys/kernel/debug/pinctrl/10005000.pinctrl-pinctrl_mtk_v2/pins`. **tested**
(SPI1).

- The SPI controllers are MediaTek's usual SPI IP (Linux's `spi-mt65xx`): FIFO
  mode, polled, works. **tested**
- **SH5001** (accelerometer and gyroscope) is on SPI1: register `0x1f` reads
  `0xa1` with the read bit (`0x80`) set, in SPI mode 0 or 3. **tested**
- **The SH5001's state.** The chip stays powered through our resets and the
  phone's reboots, so whatever the last firmware set survives. Ours now soft
  resets it at start (`0x2b` = 1, `0x00` = `0x73`, 50 ms), then writes
  Senodia's "normal" power-mode table, as MediaTek's firmware leaves it: the
  variant is read from `0xda` bits 0-2 (all set: "O2", which this phone's
  is); for O2, `0x20` = `0x27`, `0x30` = `0x08`, `0x2b` = 0, `0xbd` = `0x0c`,
  `0xd1` = `0x68`, `0xd4`-`0xd5` = 0, `0xd6` = 1, `0xd7` = `0x50`, `0xd8` = 0,
  `0xd9` = `0x99`, `0x69`/`0x74`/`0x80` = `0x0c`. The accelerometer and
  gyroscope keep the reference's "bypass" bit (`0x02` of `ACC_CONF0` and
  `GYRO_CONF0`) with the filter. Lying flat it then reads as MediaTek's does
  (about 10.7 m/s² on z). The reference's further steps were tried and
  dropped: after its "CVA reset" (`0xde` toggled, `0x12` into `0xcd`-`0xcf`)
  the gyroscope read about 115 °/s lying still. **tested**
- **The SH5001's register pages.** SPI addresses are 7 bits; registers from
  `0x80` up are reached by writing 1 to the page register `0x7f` first, and 0
  after (Senodia's reference, `SH5001_SPI_REG_ACCESS`). The chip stays powered
  through our resets and the phone's reboots, so the page survives them: after
  MediaTek's firmware had run a while (it uses `0xbd`, `0xd8` and others), ours
  read zeros from every register, on either controller, in either mode, at any
  clock, through reboots, until it wrote 0 to `0x7f`. It does so now before
  the first read. Before, our one upper-register write (`0xbd`, from the
  reference's activity set-up) went to `0x3d` instead. **tested**
- Reading 12 bytes from register 0 gives accelerometer then gyroscope, x, y, z,
  16-bit little-endian. Configured as Senodia's reference driver does (125 Hz,
  ±16 g, ±2000 °/s, filters on), the phone lying still reads about 2048 counts
  of gravity (1 g). Without Senodia's analog reset sequence the gyroscope shows
  a bias of several degrees per second. **tested**
- The I2C controllers are MediaTek's I2C/I3C IP, the variant of this phone's
  own I2C controllers (`mt6983-i2c`, register map "v2"). Three surprises:
  - Its registers ignore writes until clock gates `+0x30` bits 21 and 22 are
    set (EC calls them I3C0 and I3C1). **tested**
  - Its clock select (`+0x50` = 3) only switches while the system clock still
    runs: done during the core's move to ULPOSC2, it works; afterwards it never
    does. The same holds for the SPI select. **tested**
  - It takes the device address at **`+0x94`** (`OFFSET_SLAVE_ADDR1`,
    `slave_addr_ver = 1` in MediaTek's kernel driver), not `+0x04`: written only
    to `+0x04`, every address is clocked out as something else and nothing
    answers. **tested**
- I2C1 (`0x7002_9000`) and I2C2 (`0x7002_e000`): the first access stalls the
  core, even with all of MediaTek's clock gates set. Neither has pins on this
  phone. **tested**
- On I2C0 answer `0x0c`, the Senodia ST480 magnetometer, and `0x48`, the
  Sensortek STK3A light and proximity sensor. **tested**
- Two more I2C surprises: clearing the FIFO needs bits 0-2 of `+0x38`, not bit
  0 alone, and the transaction must be programmed in MediaTek's driver's order
  (control, address, status, FIFO clear, lengths, then the bytes): filled before
  `CONTROL` is written, the FIFO keeps sending the first byte it ever held.
  **tested**
- **STK3A** (product ID `0x52` at `0x3e`): see "STK3A as MediaTek's firmware
  drives it" below. An earlier reading of ours took the light from
  `0x15`-`0x16`, which is the clear channel, and scaled it against MediaTek's
  firmware once; the ratio drifted 3-5 times with the light's spectrum.
- **ST480** ("st480ms" in MediaTek's firmware): plain register access, not
  the MLX90393-style commands of Senodia's Android driver. ID `98 ba` at
  `0x0a`; writing `1` to `0x10` starts one measurement, writing `0` to `0x31`
  stops; status at `0x00` (`0x08` while measuring, bit 0 once a result is
  ready, about 10 ms later); data from `0x01`: X, Y, Z as signed 16-bit
  little-endian, then a fourth word (probably temperature). Scale 0.15 uT per
  count on **all three** axes: the ST480M datasheet gives 400 counts per gauss
  on Z, but with the phone turned through every orientation Z only fits the
  same field as X and Y (about 59 uT here) at 0.15. Android's axes are (chip
  y, -chip x, -chip z): the mapping that keeps the angle between field and
  gravity constant (163°, a 73° dip), and MediaTek's driver negates Z too.
  Hard-iron offsets on this phone are small (under 15 uT). **tested**
- MediaTek's driver lives in a code region (`0xb4000`-`0xd3000`, its MPU table's
  fourth entry) that sits **one byte off** in the image: disassemble it from an
  odd address. It reads its board settings (`bus_id`, `slave_addr`,
  `direction`) through calls into DRAM-resident code. **seen**
- **SH5001 FIFO** (registers from Senodia's reference driver): status at `0x1b`
  (bytes waiting, 12 bits, low byte first), data at `0x1d`, configuration at
  `0x35`-`0x39` (`0x35` bit 7 resets it, bits 0-1 the mode, 2 = stream; `0x38`
  the channels, `0x3f` for accelerometer and gyroscope; `0x39` down-sampling,
  0 for none). Frames are 12 bytes, accelerometer then gyroscope, and the FIFO
  holds 1024 bytes. Its count runs at **110 Hz** on this phone, the "125 Hz"
  setting on the chip's slower oscillator; FIFO frames match direct reads. A
  burst of reads from `0x1d` may be split across SPI transfers (ours move 32
  bytes); a transfer cut short leaves the FIFO mid-frame, so we reset it after
  any error. **tested**
- Mailbox 4 belongs to the audio driver (`scp_audio_mbox@107ff000`). **seen**

## Booting

See also the port's `research/scp/README.md`.

- The bootloader copies the image's first 8 KB to SRAM, and refuses to boot the
  phone unless the word at SRAM+0x20 (`struct_size` of the region table at +4)
  is `0x38`. It fills in the table: where the image and the DRAM image are in
  DRAM, and their sizes. **tested**
- The rest of the image must be copied by our own loader, from
  `ap_firmware_start` (the image's byte 0x2000) to SRAM 0x2000. The size the
  bootloader reports is the partition's image size, not rounded. **tested**
- On an unlocked phone nothing is verified. **tested**
- The kernel resets the SCP whenever it is unhappy (no "ready" in time, a message
  without an answer); TF-A then restores SRAM from a copy it took at boot, so the
  firmware starts again from scratch. **tested**

## Mailboxes

This was the least obvious part.

- A mailbox's 256 bytes of shared memory are **SCP SRAM**, wherever the
  firmware writes their address to `0x700a_5020 + 4 n`. Until then the
  application processor's window (`0x107f_b000 + 0x1000 n`) shows the first
  128 bytes of SRAM, twice over. **tested**
- The control registers (SCP side): +0x104 raises pins towards the application
  processor and reads back those not yet taken; +0x108 reads the pins it has
  raised and clears them when written. (Its side: +0x100 raises, +0x10c reads
  and clears.) Found in the stock firmware's mailbox table at `0x724e8`.
  **tested**
- **The application processor cannot write SCP SRAM** until the firmware opens a
  window in the SRAM access control (below). Its writes are dropped silently,
  while its reads work; so our messages reached Linux but Linux's reached us as
  zeros. **tested**
- The stock firmware's mailboxes are at `0xb3100`, `0xb3200`, `0xb3300`,
  `0xb3400`; ours are at the same addresses. **tested**
- **The application processor sees only 128 bytes of each mailbox**, repeated
  over its 256-byte window: word *n* and word *n* + 32 are the same word, and the
  window's base is 128-byte aligned (bit 7 of the init register moves it by 128
  bytes; no other bit changes its size). The kernel lays pins out over 64 words
  all the same, so a pin at word 32 or beyond must be written and read at word
  − 32. Our sensor notification (mailbox 2, words 28–34) had its timestamps
  folded onto the kernel's control message: the kernel's clock filter saw
  garbage, jumped by tens to hundreds of milliseconds and dropped a third of the
  events. Folded explicitly, nothing is lost. **tested**
- Pins are laid out by the kernel from the device tree's `send_table` and
  `recv_table` (`mbox_setup_pin_table`, 64-bit mode: two words per pin index).
  `ipi.rs` computes the same layout at compile time and checks two pins against
  the kernel's own log. **tested**

### SRAM access control

Registers at `0x700a_5090`–`0x700a_50ac`: three region boundaries
(`+0xa0`, `+0xa4`, `+0xa8`), permission words (`+0x90`, `+0x94`, `+0x98`, `+0x9c`)
and an enable mask (`+0xac`). The stock firmware writes boundaries `0xb2000`,
`0xb4000`, `0xb4000`, permissions `0x54550504`, `0x52550500`, `0x52550504`, and
enable 7; read with the conditional-move reading of its custom instruction.
With those, writes from Linux land. **tested**. The meaning of each permission
field (two bits per bus domain, presumably) is a **guess**.

The secure firmware programs these registers itself whenever it restarts the
SCP: we find boundaries `0xb2000`, `0xb4000`, `0xb4000`, enable 7 and
permissions `0x52550502`, `0x52550500`, `0x52550504`, `0x55550502`. Only
permission word 0 differs from what MediaTek's firmware writes (`0x54550504`),
and that change alone opens the mailboxes to the application processor.
**tested**

## The core clock

| What | Status |
| --- | --- |
| `0x7002_1000` selects the clock: 0 the system clock (the application processor's `scp_sel` mux), 1 32 kHz, 2 ULPOSC2, 3 ULPOSC1; bits 8–11 read back which one runs, one-hot (`0x100` system, `0x400` ULPOSC2) | 0 and 2 tested |
| `+0x4` bit 0 asks for the system clock, bit 1 enables the high clock; `+0x8` bits 0/1 acknowledge them | bit 1 tested |
| `+0x5c` bit 1 gates ULPOSC2 to the core; `+0x6c` bit 5 turns ULPOSC2 off (the kernel's `scp_clk_hw` table names both) | tested |
| ULPOSC2's settings are in the application processor's APMIXEDSYS: CON0/1/2 at `0x1000_c2c0`/`c4`/`c8` (SCP `0x6000_c2c0`…), trim in CON0 bits 0–6; the device tree's `ulposc-cali-config` gives CON0 per clock (`0x38a940` 250 MHz, `0x52a940` 330, `0x5ea940` 400), CON1 `0x2900`, CON2 `0x41` | tested |
| The SCP starts on the system clock. Once the kernel has sent the oscillator's trims it **switches that clock off**, expecting the SCP to have moved to ULPOSC2 at its default 250 MHz. If the SCP has not, it stops dead, and the kernel resets it a second later for not answering. | tested |
| For a clock request the kernel turns its mux on, sends message 4, waits for general register 4, then turns the mux off unless the point needs a PLL (624 MHz on UNIVPLL_D4) | seen |
| MediaTek's firmware keeps a reference count on the system clock request (`+0x4` bit 0) and waits for `+0x8` and `+0xc` bit 0 before using it | seen |

### Peripheral clocks

The SCP's peripherals have clock selects of their own in the clock control,
with the same read-back as the core's (bits 8–11, one-hot):

| Register | What | MediaTek's firmware | Status |
| --- | --- | --- | --- |
| `+0x4c` | SPI controllers: 0 system, 2 ULPOSC | 2, then waits for `0x400`; on failure it prints `[SPI-SCP] switch clk to %s Fail!` | tested |
| `+0x50` | I2C controllers | 3, then waits for `0x800`, and sets clock gates `+0x30` bits 3 and 4 | seen |

Left on the system clock, the first access to a peripheral after the kernel has
switched that clock off **stalls the bus, and with it the core, interrupts and
all**, until the kernel turns the clock on again: seconds, during which the
kernel gives up on the SCP and resets it. Asking for the system clock
(`+0x4` bit 0) does not help, since the kernel gates it upstream. **tested**

### Waiting for interrupts

The firmware idles with `wfi` and hardware sleep, as MediaTek's does. Read from
the application processor while MediaTek's firmware runs, the clock control holds
`+0x20` = 3 (sleep on `wfi` enabled, voltage-request count 1), no always-on bits
in `+0x6c`, and values in registers we cannot name yet: `+0x10` = 8, `+0x28` = 4,
`+0x60` = `0x40`, `+0x64` = 1, `+0x70` = `0x80`, `+0xa0` = 1, `+0xf0` and `+0xf4` =
`0x2000_0001`. Written after the move to ULPOSC2, `wfi` holds: three minutes of
sensor reads, no reset. Without them (sleep disabled, always-on bits set), the
SCP on ULPOSC2 sometimes does not come back from `wfi`. Which of these matter,
and what each does, is **open**; that the set works is **tested**.

### Deep sleep

**Solved (2026-12-06).** The hub now spends 97-100 % of idle time on its sleep
clock, as MediaTek's does (99.3 %). The notes below record the way there,
dead ends included. What made it work:

1. **Interrupt groups.** MediaTek's descriptor table puts most interrupts in
   group 4 and only the clock controller's (42) in group 1. Just before deep
   sleep its idle path sets VIC `0x5d8` = 2 and `0x5e0` = 0. With the core's
   clock gated (`MCTREN` bit 7), only group 1 may wake it. The clock
   controller raises 42 once it has brought the clocks and SRAM back, and the
   other interrupts are delivered after that. We had every interrupt in group
   1 and let all of them wake the core, so a timer or mailbox interrupt woke it
   before SRAM was back and its first fetch read garbage: the "fault at
   `0x1000`". Now our interrupts are in group 4, the clock controller's in
   group 1, and `0x5d8`/`0x5e0` are set around each gated `wfi` and restored
   after. **tested**
2. **MediaTek's wake protocol**: clock control `+0xf0` bit 0 armed before
   deep sleep, disarmed by interrupt 42's handler, which also sets `+0xf8`
   bit 0. **tested**
3. **No deep sleep while a message of ours is unread.** The kernel's mailbox
   receive side (`scp_mboxdev`) has no awake lock, unlike its send side: it
   reads our messages from SCP SRAM without waking us. If we raise a pin and
   go straight to deep sleep, it reads zeros. A data notification with zero
   time and counter fed its clock filter an offset of -13.24 s, which over its
   16 samples moved every timestamp by 0.83 s ("timesync transceiver host
   with scp jump too large 829305062"). The IIO driver then dropped samples
   whose timestamps fell before its request (16-25 % of orientation reads
   failed), and the kernel read misaligned ring items ("transceiver invalid
   sensor event"). Now the hub stays out of deep sleep while any outgoing
   mailbox pin is still raised. **tested**
4. Also no deep sleep while the kernel holds an awake lock, or while its sleep
   control forbids it. **tested**
5. **Both MediaTek's firmware and ours read as zeros from Linux while
   asleep.** 49 of 50 reads of MediaTek's vector table at `0x1000` returned
   zeros while it slept; the one that didn't caught it awake. So holding deep
   sleep until our messages are read is necessary, not a workaround. What
   kept us awake long was waiting for the read in a light sleep: the kernel's
   taking a message raises no interrupt for us, so the hub slept lightly until
   its next timer. It now polls for up to 2 ms (the kernel normally takes a
   message within a fraction of a millisecond) and then sleeps deeply.
   **tested**
6. **The SCP-to-SPM signal.** MediaTek's send (`0x3344`, calling `0xda00`)
   sets bit 0 of system configuration `+0x90` before raising the pin; the
   kernel clears it after reading, writing `0xff` to `+0x94`
   (`SCP_TO_SPM_REG`, "patch: clear SPM interrupt"). We do the same now. On its
   own it changed nothing measurable. **tested**
7. **Pins left unread.** Now and then the kernel never takes one of our
   messages: a log message (message 8) and a control reply (message 30, once
   `jellystar-iio` was unloaded). Every later message on that pin waits behind
   it, and the hub could not sleep deeply. A pin still raised after 100 ms is
   raised again, which gets it taken. A control reply holds deep sleep off for
   at most 100 ms, since the kernel stops waiting for it after that.
   **tested**

**The double chop after lying still.** Woken by the activity interrupt, the
hub used to treat its first frame as a fresh start: it realigned the attitude
and waited a second before counting gestures and steps, which threw away the
very chop that woke it (the owner needed three tries with the screen off). Now
the frames after a watch continue from before it: the phone lay still
meanwhile, and the FIFO holds the motion. The chop detector was also loosened
on the owner's advice: peaks from 8 m/s² (was 10), 100 ms to 1.2 s apart (was
150 ms to 1 s). Tried by hand: "works well enough". **tested**

**Suspend.** Around system suspend the kernel masks notifications
(`SENS_COMM_CTRL_MASK_NOTIFY_CMD`, 8, on `PM_SUSPEND_PREPARE`) and unmasks them
afterwards (9, on `PM_POST_SUSPEND`). While masked, the hub keeps writing data
into the ring but notifies only for wake-up sensors (wake gesture, glance,
significant motion), so ordinary data does not wake the phone; on unmask it
announces what accumulated.

Getting the phone to suspend took finding what refused it. Over USB, and
with the screen on, `echo mem > /sys/power/state` fails with "Operation not
permitted" 13 ms after "PM: suspend entry": MediaTek's display driver refuses
in its own `PM_SUSPEND_PREPARE` notifier while a CRTC holds its wake lock
("mtk_drm_pm_notifier PM_SUSPEND_PREPARE but wakelock is held, interrupt the
suspend flow"), and the chain stops before the sensor hub's notifier, so no
mask is sent. With the screen off the display lets go, but nothing asks for
suspend: in four minutes unplugged, no attempt, while the modem's `ttyC0`, a
"USB suspend lock" (with USB unplugged) and I2C device `6-002f` were held
(the port's to settle). Forced with the screen off and an RTC alarm, the
phone suspended (s2idle) and the hub took one mask and one unmask
(`hub::MASKS`, `UNMASKS`). **tested** What woke it after 11 s, before the
alarm, scrolled out of the log.

**Calibration, measured against MediaTek's firmware.** The kernel's sensor hub
protocol has control commands MediaTek's firmware serves and ours did not:
`CALI` (3), `CONFIG` (4) and `SELF_TEST` (5), reached from user space through
`/dev/hf_manager` actions 3 (`ENABLE_CALI`), 4 (`CONFIG_CALI`) and 5
(`SELFTEST`), with `HF_MANAGER_REQUEST_CALI_DATA`/`TEST_DATA` ioctls to receive
the answers (`CALI_ACTION` 3, `TEST_ACTION` 5). What MediaTek's firmware does,
tried on the phone:

- **Accelerometer.** `CONFIG` is bias (3 words, no effect) then calibration
  (3 words, mm/s²), subtracted from the data. `CALI` reports the mean minus
  (0, 0, g), lying flat, and applies it at once (the next readings were
  (-6, 3, 9807)).
- **Gyroscope.** `CONFIG` is bias (3), calibration (3), temperature (6); bias
  and calibration both subtract. `CALI` answers only once the gyroscope runs.
- **Magnetometer.** `CONFIG` (bias 3, calibration 6) has no effect on the
  data; `CALI` gets no answer; `SELF_TEST` answers 0.
- **Light.** `CONFIG` is one word c, and the light becomes lux × 500 / c, c
  being the reading (in counts at gain 256) under 500 lux. `CALI` reports the
  reading and applies it.
- **Proximity.** `CONFIG` is the near and far thresholds; `CALI` reports them
  (2000, 1800).
- `SELF_TEST` answers only for the magnetometer.

Ours does the same (`src/calibration.rs`), in its own units (the data's, ×
1000), and answers `SELF_TEST` for every sensor (0 when its chip answers and
delivers). The calibration applies before everything else, as Android has it
(uncalibrated sensors keep the factory calibration). The kernel stores what
`CONFIG` and `CALI_ACTION` carried and sends it again after a hub restart.
Tried with the same probes: accelerometer `CALI` (-1263, 181, 836) and then
(-6, 4, 9814); gyroscope `CALI` (61, -124, 71) and then zero; light `CALI` and
then 500 lux; configs shift the data as MediaTek's do. **tested**

**STK3A as MediaTek's firmware drives it.** Read from its "stk3abx" driver,
which sits at odd offsets (`0xcfb53`-`0xd2a0f`) where a straight disassembly of
the image falls out of step, and matched:

- **Set-up.** Software reset (`0x80` = 0, 30 ms). Light: `0x02` = `0x55` (gain
  256, 100 ms integration), `0x4e` gain bits `0x70` = `0x50`, `0xdb` &= `~0xcc`,
  `0xe1` |= `0x10`. Proximity: `0x01` = `0x54`, `0x03` (LED) = `0x30`, `0x05`
  (wait) = `0x40`, `0x0f` low nibble 0, `0xa0` |= `0x10`, `0x81` high nibble
  `0xa`. The chip keeps its state through our resets, like the IMU.
- **Light.** The light channel is `0x13`-`0x14` (big-endian), the clear one
  `0x15`-`0x16`. Lux is the light channel × 256 / gain, where at gain 256 a
  count is about a lux; the clear channel only steers the gain, which steps
  through 1, 4, 16, 64, 256: down when either channel passes 30000, up when
  both are at most 499, each change followed by `0x5f` = 1 and 30 ms. Gain 256
  again at each enable. Calibration c is in those gain-256 counts, under 500
  lux. Against MediaTek's firmware two minutes apart, after: 284 lux against
  289. **tested**
- **Proximity.** Data `0x11`-`0x12`. Fast start (`0x47` = `0x33`, `0x46` = 1)
  for three readings. Thresholds start at 14200/13700 and follow the reading
  at rest: once readings have spanned 201 counts the lowest becomes the
  reading at rest, near 2200 above it and far again 1700 above it; while far,
  four steady readings lower than it lower it; while near, a reading 6001
  above it raises the thresholds once (6600, 5100). Its calibration takes three
  readings at rest (failing above 13000 or spread over 40) and puts the
  thresholds 2200 and 1700 above the highest. Lying on the desk it reads 0.
  By hand: covering and uncovering the top of the screen switched near and
  far each time (the reading at rest settled at 2528, so near above 4728);
  "worked well enough". The double chop, tried again after the IMU's new
  set-up, still toggles the flashlight. **tested**

**The sensor lists compared.** Enabling each type from 1 to 79 through
`/dev/hf_manager` (the kernel refuses types the hub did not list): MediaTek's
firmware lists 1-5, 8-11, 14-20, 22, 23, 27 and 35; ours lists all of those and
24 (double tap), 29 (stationary), 30 (motion), 59 (free fall) and 60 (flat).
Type 22, Android's tilt detector, was missing until this comparison: a
wake-up event when gravity's direction, averaged over 2 s (sliding in half
seconds), has turned 35° since enabling or the last event. Computed from the
FIFO like the other event sensors, so the IMU watches while the phone lies
still. No events in 30 s lying still. By hand, flat and upright in turn, held
8 s each (four changes, plus picking the phone up and putting it down): 11
events. A 90° turn gives one or two, since the 2 s average passes 35° on its
way and the next 35° are counted from there, as Android defines it. A first
try gave none: it ran outside the capture. A test build that began from a
sideways reference fired on a phone lying flat, which separated the detector
and its delivery from the motion. **tested**

**Our log woke the suspended phone.** Once the phone suspended on its own
(after the port's sleep chain was fixed), it slept only 22 % of ten minutes,
33 suspends of a few seconds: "Resume caused by misconfigured IRQ 301
scp_mboxdev", our mailbox. The kernel masks sensor notifications while
suspended, but our log lines (the status block every 20 s among them) still
went out, and each woke it. The logger now holds its lines while
notifications are masked and sends them after the kernel unmasks; the pin
watcher no longer re-raises an unread pin meanwhile (the first raise already
woke the kernel once). The next ten minutes: 82-89 % suspended, a stretch of
6½ minutes, the remaining wakes from Wi-Fi/Bluetooth (`CONN2AP`). **tested**

**iio-sensor-proxy's polling.** The proxy reads the accelerometer through
`jellystar-iio`'s raw files about twice a second, each read one enable and
one disable (the driver keeps a sample 75 ms, so x, y and z cost one). With
the wake gesture on, each enable ended the IMU's watch, and the watch's
five-second hold after motion, with stillness measured again, kept the IMU
streaming for good: 97.2 % on the sleep clock, against MediaTek's 99.3 % under
the same polling. A watch ended by a change of sensors rather than by motion
now keeps its stillness and needs no hold, and the FIFO, which then holds
only stillness, is started afresh rather than read and filtered (0.77 s of
frames per poll). Now 99.0-99.3 %. Logging every sensor command cost too
(each log line is a message that holds deep sleep off until read); only the
first 32 are logged now. **tested**

**Power, measured against MediaTek's firmware** (share of 20,000 samples of
the clock select on the sleep clock, three runs each; iio-sensor-proxy and
jellystar-iio unloaded; sensors enabled through `/dev/hf_manager` at 20 ms,
no batching):

| Scenario | MediaTek's | ours |
|---|---|---|
| Idle | 100.0 % | 99.8-100.0 % |
| Accelerometer, 50 Hz | 93.5 % | 94.5 % |
| Accelerometer and gyroscope, 50 Hz | 93.6 % | 94.5 % |
| Magnetometer, 50 Hz | 89.9 % | 92.4 % |
| Light | 98.2 % | 99.1 % |
| Proximity | 94.8 % | 98.9 % |
| All five | 78.8 % | 87.2 % |
| Game rotation vector, 50 Hz | 0.0 % | 94.8 % |
| Gravity, 50 Hz | 0.0 % | 94.7 % |
| Orientation, 50 Hz | 0.0 % | 88.3 % |
| Rotation vector, 50 Hz | 0.0 % | 88.2 % |
| Step counter | 97.3 % | 100.0 % |
| iio-sensor-proxy polling the accelerometer, wake gesture on | 99.3 % | 99.0-99.3 % |
| Tilt detector, phone still | 99.7 % | 100.0 % |
| Double tap, phone still | (none) | 97.3 % |

MediaTek's firmware never reaches its sleep clock while it computes any of
the fused sensors; ours computes them from the FIFO in batches.

What it took beyond deep sleep:
- **Light and proximity on change**, as Android defines them and MediaTek's
  firmware delivers them. In 6 s it sent 60 light events (10 Hz) and one
  proximity event; ours sent every reading. Light is now reported when it
  changes by more than 2 % (or 1 lux), and proximity when near/far changes
  (with 10 % hysteresis); both are read at most ten times a second.
- **The magnetometer pipelined.** Each period reads the measurement started
  the period before and starts the next, on a fixed beat: 50 Hz as asked
  (ours had managed 36), one wake-up per sample.
- **I2C eight times faster.** The first, safe clock (the source divided by
  5 × 2 × 64 × 8) took 6.2 ms on the bus per magnetometer sample; with 8 steps
  per phase instead of 64 it takes 0.9 ms, and both chips on the bus work.

Event rates, MediaTek's against ours: 50/50 a second for the accelerometer,
gyroscope, magnetometer and fused sensors (ours delivered 47 until each
sensor's pace kept a fixed schedule instead of re-basing on each frame's
time), light and proximity on change in both.
Once, during these tests, the kernel's clock filter jumped by +337 s and back
3.6 s later: one notification with a wildly wrong time, cause unknown.
**open** **tested**

**Why the TCM ports were off.** With `MCTREN` bits 2 and 3 (ITCM, DTCM) on, as
MediaTek's firmware has them, adding a single `bool` to the SH5001 driver's
struct made the IMU's SPI reads return zeros (chip ID 0, forty tries), while
the same code with the flag in a static worked, and so did everything with
the ports off. So turning them on makes some data read differently depending
on where the build places it, presumably because the TCM is a separate memory
over part of SRAM. MediaTek's linker layout must account for that; ours does
not. Deep sleep never needed them. **tested**

That reading is now in doubt: the same symptom (chip ID 0 on every try, on
either SPI controller, in either clock mode, at any speed) came back with
the ports off, after MediaTek's firmware had run, and it was the SH5001's
register page (see "Buses and sensors"): the chip stays powered, so a page
left selected survives every reset of ours. The TCM experiments ran between
runs of MediaTek's firmware too. Tried again with the page reset in place, the ports on (`MCTREN`
`0x1fd`, as MediaTek's firmware has them): the IMU, a 20-round stress test
and the power table were as with them off. They are on again; the "layout"
corruption was the page. **tested**


Data notifications now also carry the ring's latest write position, read
when the mailbox takes the message. The kernel reads from its position up to
the one named, wrapping round, so an older position than one it has already
read would make it read the whole ring again. The kernel's own debug build of
`sensorhub` (`tsdbg` lines) showed what it received. **tested**


Measured from Linux by sampling the clock select's status (bits 8-11 of
`0x1072_1000`, every 100 us; `research/scp/probes/scp-sleep-sample.c` in the
port): with MediaTek's firmware the SCP runs on its sleep clock (status `0x200`)
**99.3 %** of the time idle and **95.3 %** while Linux reads the accelerometer
continuously. With ours, 0 %: the core waits in `wfi` (its program counter sits
after the instruction), but the SCP never enters hardware sleep, and ULPOSC2
keeps running.

Since then every register Linux can read in `0x1072_0000`-`0x1072_ffff` has been
set as MediaTek's firmware has it (clock control `+0x20`, `+0x34`, `+0x40`,
`+0x44`, `+0x9c` bit 30, `+0xa0`, `+0xf0`, `+0xf4`; system configuration `+0xf0`,
`+0xf4`; core 0 `+0x1c`; CSR `0xbd0` bits 0 and 4; peripheral clock gates open
only around transfers): still 0 %. What remains is MediaTek's `MCTREN` bit 7,
which its sleep set-up (code at `0x9942`) sets: with it, the first instruction
after waking (the trap vector) raises an illegal-instruction fault, as if the
fetch returned zeros, with the longest settle times too. MediaTek's idle path
also puts a data-cache barrier before `wfi` and an instruction-cache barrier
after (EC's cache operations), arms every wake-enabled interrupt and regroups
them first. With the instruction cache on (`MCTREN` bit 0, after EC's
invalidate operation) and bit 7, the fault moves to the second instruction of
the trap vector (`0xf0`): fetches from SRAM after waking return invalid words,
as if part of SRAM lost power. Which SRAM MediaTek's firmware keeps retained,
and how, is the next thing to find. With the caches and MPU set up as
MediaTek's firmware has them (below) and a vectored trap table, bit 7 instead
sends the core, on waking, to a fixed low address: an illegal instruction at
`0x10`, inside the bootloader's region table. So waking from clock-gated sleep
enters somewhere of the hardware's choosing; MediaTek's image keeps data there
too, so its wake entry is configured elsewhere (CSR `0xbd0`'s other bits are the
first suspect). Initialising the CSRs MediaTek's loader initialises (`0x7e0` = 3,
`0x7e1`-`0x7e6` and `0x8f0`-`0x8fb` = 0, `mstatus` bits 23 and 25) as well makes
the clock switch's busy-wait on the 32 kHz timer never end. **open**

With the vector table 4 KB aligned (MediaTek's is at `0x1000`; the fault at
`0x10` matches a base of `mtvec` with its low 12 bits cleared plus 4 × cause 4)
and the caches on, bit 7 no longer faults at once: the SCP keeps running and
waking on its timer, but still never enters hardware sleep (residency 0 %), the
clock controller's interrupt (42) never fires, and once it faulted at `0x69` and
once re-entered start-up without clearing `.bss`. Entering MediaTek's sleep
needs something not found yet, probably a handshake with the power manager.

**The handshake, found.** MediaTek's idle path (code at `0x4510`) masks
interrupts, calls a pre-sleep routine (`0x918c`, with its helper `0x95ae`),
runs a D-cache barrier, `wfi`, an I-cache barrier, then a post-sleep routine
(`0x967c`). The helper sets clock control `+0x34` bit 0 (a sleep request) and
polls `+0x9c` **bit 30** until it is set, asserting on a timeout; after waking,
`+0x34` bit 0 is cleared again. (Bit 30 of `+0x9c` is therefore a status bit;
writing it, as we used to, does nothing.) The register choices go through a
custom instruction, opcode `0x33` with funct7 `0x10` and funct3 `7` (e.g.
`0x20d67633`), which behaves as a conditional move, `rd = rs1 ? rs2 : rd`; the
flags it tests are bytes at `0x789e4`-`0x789f0`, all set to 1 at start-up
(`0x990c`). Ours now does the same around every `wfi`, and the hardware
acknowledges every request (thousands a minute, no timeouts). Residency stays
0 % without `MCTREN` bit 7. **tested**

With the handshake, clean caches and bit 7 (set where MediaTek's start-up sets
it, `0x9960`), the SCP does reach its sleep clock for a few samples, then takes
an illegal instruction at `0x10` again; adding MediaTek's loader CSR set-up
changes nothing. One such run also hung Linux on the application processor
(USB networking stopped answering) until the phone was restarted by hand, so
experiments with bit 7 need someone at the phone.

Instrumented (interrupts are masked across our `wfi`, so after a normal wake
the core runs the code after it, which counted wakes and compared `mtvec`,
`mstatus`, `mie` and `MCTREN` with their values before the sleep): with bit 7
the core **never** returns to the instruction after `wfi`. Zero wakes are
counted before it faults at `0x10`, wherever the vector table is (`0x100` or
`0x1000`, vectored or not). So waking from clock-gated sleep does not resume
execution; it enters at a fixed low address. That looks like a reset or
non-maskable-interrupt vector, which MediaTek's firmware must point somewhere,
or recover from. Copying MediaTek's trap entry and exit (clearing CSR `0xbd0`
bit 0 on entry, setting it before `mret`) did not change this. MediaTek's code
writes few other unexplained CSRs: `0x7c2` = 0 after a `fence.i` in its idle
path (`0x444e`), `0x7c5` = 0 (`0x16e2`), `0xbc0` = 3 at start-up next to the
counter resets (`0x24412`), and `0xbd3`/`0xbd4`, which look like an indirect
register window (`0x22136`). **open**

**Reconsidered:** the same fault, at `0x10`, was recorded once **without** bit 7,
after the hub had stopped answering for two seconds and the kernel reset it
("SCP GPR in wfi"). So a fault at `0x10` is most likely left by the kernel's
reset of a hung core, not where waking enters. With bit 7, then, the core most
likely sleeps and never wakes: no wake-up reaches it in clock-gated sleep. The
wake sources for that mode, which MediaTek's idle path sets up (it re-arms
every wake-enabled interrupt before sleeping), are the next place to look. (Its
writes of `1 << n` to CSR `0x5c0`, each followed by three `nop`s, at `0x4496`
and `0x44f0`, raise a software interrupt in group n: FreeRTOS's yield, not wake
configuration.) **open**

MediaTek's idle path writes the VIC banks through small accessors (`0x23cf8`:
`0x5e8 + n`; `0x23d52`: reads `0x5d0 + n`; `0x23db0`: `0x5e0 + n`; `0x23e0a`
and `0x23e92`: `0x5d8 + n`). Just before sleeping it sets `0x5d8` = 2 and
`0x5e0` = 0, and on its way back `0x5e0` = `0x3fff`. Running with `0x5d8` = 2
and `0x5e0` = 0 permanently (and bit 7): the timer's interrupts (16) still
arrive, but the mailboxes' and the "awake" one (41) no longer do, though all
are in the same group, so the hub never hears the kernel and is reset. Their
meaning is therefore not simply "group mask" and "group wakes". **open**

**Correction (2026-12-06): the fault is at `0x1000`, not `0x10`.** Our log
lines are cut at 32 characters, and "last run faulted dead0002 at 1000" lost its
last two digits. Read directly from Linux (`scp-pc-trace`), general register 7
holds `0x1000`: an illegal instruction at the first entry of our vector table.
After waking from clock-gated sleep, the core fetched an invalid word there.
Everything above that reasons from "entering at `0x10`" (a vector base of 0,
cause 4, a missing NMI or wake vector) is therefore void. The general registers
also survive reboots, so a record can be read long after it was written; the
firmware now clears them at every start.

Further findings, same day:

- **`0x5e0` around `wfi`.** With `MCTREN` bit 7 set, a `wfi` with `0x5e0` left
  at all ones never wakes. Cleared just before `wfi` (after the sleep request
  is acknowledged) and set back to all ones right after, as MediaTek's idle path
  does, the hub runs normally with bit 7: `MCTREN` = `0x1f1`, all sensors, no
  faults or resets for several minutes. Residency on the sleep clock stayed
  0 %, though, and the phone rebooted once, without a log, during a stress test
  with this build. `0x5e0` = 0 permanently lets only the timer's interrupts
  through, so it is the per-group delivery enable, not a wake mask. **tested**
- **Gated `wfi` without the sleep request.** Skipping the request while the
  kernel holds an awake lock, with bit 7 still on, faulted at `0x1000` within
  the first minute; so did switching bit 7 off for those waits only, and one
  run stopped waking altogether. Why the build that always requested sleep
  survived is not understood. **open**
- **`MCTREN` bits 10 and 12.** MediaTek's platform start-up sets `0x1430`
  (`0x242e6`, called first at `0x22b9e`). With bits 10 and 12 set, no message
  from the kernel reached us, so we leave them clear. **tested**
- **Thread 1.** MediaTek's loader gives both hardware threads a trap vector;
  ours parked thread 1 without one. It now has its own table of `mret`s. This
  did not change the fault. **tested**
- **The kernel's awake locks.** The deep-sleep request is now made only while
  the kernel holds no awake lock and its sleep control allows sleep (`power.rs`).
  A block whose clock stops stalls the bus, and the application processor reads
  our registers under those locks. **tested** (no effect without bit 7)
- **Clock control compared with MediaTek's** (Linux's view of `0x1072_1000`,
  ours awake, MediaTek's mostly asleep): beyond the clock selects, MediaTek's
  has `+0x10` = 8, `+0x28` = 4, `+0x64` = 1, `+0x70` = `0x80` and `+0xf8` = 0,
  where ours reads 0, 1, 0, 0 and 3. Its UARTs' select (`+0x44`) is 0, ours 2.
  `+0x60` reads `0x40` under MediaTek's firmware, `0x5800_0001` under ours; its
  sleep code prints it on an assertion (`0x9ab0`), so it is probably a sleep
  status. These are the next candidates. **open**

Ruled out since (2026-12-06):

- **The UARTs' clock.** With MediaTek's select (`+0x44` = 0) and bit 7, the hub
  still faulted on waking. The record now read "store fault in `trap_rust`":
  the fetch at `0x1000` failing again and again until the nested traps ran out
  of stack. The one build that ran for minutes with bit 7 was therefore lucky;
  the wake fault comes and goes. **tested**
- **`AUTO_DDREN`** (system configuration `+0x0` bit 9, which ChromiumOS EC
  sets): already set under both firmwares. **tested**
- **General register 0.** It reads `0x800` under MediaTek's firmware. Its sleep
  code (`0x91a4`, `0x957a`, `0x96e4`, `0x9b8c`, `0x9be6`) mirrors a bitmask of
  its progress into it through the conditional move: a debug trace, not a
  control. **tested**
- ChromiumOS EC's drivers for these SCPs (MT8192, MT8195) never put the SCP to
  sleep, so there is nothing to copy there.

What remains is the fetch failing after a clock-gated wake: instruction memory
(SRAM or the I-cache) seems to be invalid for a while after the core restarts.
**open**

**The I-cache and the wake fault** (2026-12-06): with bit 7 and the I-cache
off (`MCTREN` = `0x1c0`), the hub ran through clock-gated sleep with no fault
and no reset. Too slow to complete the kernel's sensor set-up, though, and
still 0 % on the sleep clock. With the I-cache on and invalidated just before
every gated `wfi`, it faulted at `0x1000` as before. So stale lines alone do not
explain it. A better fit: right after the wake, SRAM is not ready yet. An
uncached fetch seems to wait it out, while a cache refill takes the invalid
word and keeps it, so the core faults on the cached line again and again.
How MediaTek's firmware, which runs with the caches on, avoids this is still
unknown. **open**

**MediaTek's wake protocol** (sleep set-up `0x990c`-`0x9a1c`, deep-sleep path
`0x94c0`, interrupt handler `0x9bd4`): clock control `+0xf0` bit 0 is clear
while running. It is set just before deep sleep, and cleared by the clock
controller's interrupt after waking (SCP interrupt 42, group 1, descriptor
`0x721d9`). The handler also sets `+0xf8` bit 0, as the set-up does once. The
set-up also clears `+0x40` bits 0-1, writes `+0xa0` = 1, clears `+0x20` bit 8,
waits on a status with a timeout, and pulses `+0x20` bit 0 off and on. Our
earlier copy left `+0xf0` bit 0 set for good, read from a snapshot taken while
MediaTek's firmware slept. The firmware now follows the protocol when
`clock::DEEP_SLEEP` is on. Tried with bit 7: the same fault at `0x1000`, three
resets in a minute, still 0 % on the sleep clock. **open**

**Clock gates.** Writing clock control `+0x30` only opens gates; writing a bit
to `+0x58` closes one (MediaTek's driver writes single bits to both). Ours
used to close a gate by writing `+0x30` without its bit, which closed nothing.
SPI1's and the I3C controllers' clocks then stayed on after their first
transfer (`+0x30` read `0x0060_401b` idle; now `0x1b`). Fixing this did not
change the wake fault with bit 7. **tested**

**Timers, and blocks that match.** Of the SCP blocks Linux can read, the
secure configuration and the interrupt controller match MediaTek's exactly.
The timers did not: MediaTek's leaves all six on the 32 kHz clock, and our
unused ones came up selecting 26 MHz (`0x10`). All six are now on 32 kHz. With
bit 7 the wake fault remains. The other blocks MediaTek's code touches turned
out to be an address remap for core 1 (`0x700a_50b0`/`b4`/`d0`) and the voice
wake-up's PMIC set-up (`0x7002_3000`, "vow pmic idle to p1"). **tested**

**MediaTek's own state, read from its running firmware.** A patched copy of
MediaTek's image (`tools/stock-csr-probe.py`) copies two CSRs into general
registers 6 and 7 right after its idle `wfi`, where Linux can read them. Its
code goes over the exception-dump function (`0x21c2c`), which runs only after
a crash: the zeros at `0x340`-`0x1000` and `0x4d6b9`-`0x4e000` are not usable
for code at run time, and executing there crashed it. Values (14 sensors, no
resets, the core idling just after `wfi`):

| CSR | MediaTek's firmware | ours |
|---|---|---|
| `MCTREN` (`0x7c0`) | `0x15ff`: caches, ITCM, DTCM, BTB, RAS, VIC, clock gating, MPU, bits 10 and 12 | was `0x1f1` |
| `0xbd0` | `0x11` | same |
| `0x7c2`, `0x7c5` | 0, 0 | |
| `mtvec` | `0x1001` | same |
| `mstatus` | `0x0501_4088`: bits 26 and 24 set (the loader sets 25 and 23; tasks start with `0x0500_5880`) | did not set them |
| `mie` | `0xff03_0888`: also causes 16, 17, 24-31 | |
| `0x7e0` | 3 | |
| `0x9c0` | `0x7fdf` (MPU regions enabled) | |
| `0xbc0` | 3 | same |

We turned on ITCM and DTCM for a while (see "Why the TCM ports are off"
below), and `mstatus` bits 23-26 ran stably too, but see below.
With clock gating, the wake fault at `0x1000` remains with these, and with
bits 10 and 12 as well. The D-cache, the MPU layout and the extra `mie` bits
are what remain different. **tested**

Also ruled out for the wake fault, each together with the matched TCM ports
and `mstatus` bits:
- The stack at the top of SRAM, in `0xb2000`-`0xb3000`, which MediaTek's MPU
  keeps read-only (perhaps the "TCM tail" that EC powers down): moved to
  `0x60000`, same fault.
- The longest clock settle times (`+0x14` = `0x3ff`, `+0x18` = `0x1f`).

MediaTek's MPU differs from ours in two ways. It makes `0x0`-`0x1000` and
`0xb2000`-`0xb4000` read-only, and keeps `0x5f000`-`0xb2000` (its buffers
shared with the application processor) uncached, while caching everything
else. **open**

More wake-fault tests, each with the TCM ports on:
- **The D-cache** on, switched on and invalidated at once with no store in
  between (nothing we share with Linux is in the cached region): runs stably
  without bit 7 (`MCTREN` `0x17f`); with bit 7 the same fault at `0x1000`.
- **`mstatus` bits 23-26**: a store fault inside the trap entry, twelve stores
  into the frame, as if they turn on the stack-limit check whose bounds
  MediaTek's tasks keep in CSRs `0x7e1`-`0x7e6` (its context switch saves
  them). Not set any more.
- **`mie` causes 16, 17 and 24-31**, enabled around the gated `wfi`: no change.
**open**

### Caches and the MPU

MediaTek's firmware sets `MCTREN` to `0x3f` (I-cache, D-cache, ITCM, DTCM, BTB,
return stack) and programs the MPU from a table at `0x73d70` (start, end,
attributes R `0x40`, W `0x80`, C `0x100`, B `0x200`): SRAM code and data cached,
registers and shared memory not. Ours does the same for SRAM below `0xb2000`,
the mailboxes, the SCP's and the application processor's registers and the DRAM
window (EC's `cache_init` format: low CSR `0x9e0 + n` = start | attributes, high
`0x9f0 + n` = end, enables in `0x9c0`, MPU on with `MCTREN` bit 8). Two traps:
the caches must be switched on before they are invalidated, and the D-cache then
**flushed** (op `0x1c`), not invalidated (`0x18`): invalidation drops the stores
made since it came on, the stack among them. **tested**

But the D-cache is **left off**: a reset of the SCP by the kernel does not clear
`MCTREN`, so the caches stay on with the last run's lines while the secure
firmware restores SRAM beneath them, and the new run reads stale state (a task
already spawned, register writes that never reach the hardware). Discarding the
caches at the start of the loader did not help either (the run then never got
past the clock switch). The I-cache, BTB and return stack are on: the restored
code is the same code. **tested**

The I-cache, too, keeps its lines across resets and reboots, and an
invalidation (op `0x08`) while it is off does nothing. Switching it on and then
invalidating it from ordinary code ran stale instructions from an earlier
build in between (an illegal instruction at the `fence.i` after the switch, and
runs that failed until MediaTek's firmware had been booted once in between).
Executing from SRAM the MPU marks uncached is not possible either (the core
loops on its own trap vector; every code region in MediaTek's table is
cacheable). So the switch-on and the invalidation run from `_icache_on`, at a
fixed, line-aligned place in the loader whose bytes never change and which no
firmware otherwise runs with the cache on. **tested**

**Neither a reset of the SCP nor a reboot of the phone clears `MCTREN`**: the
caches keep their lines, even from the previously flashed firmware. Our loader
therefore switches the caches off and discards them as its very first action;
its code must stay the same from build to build, since until then the core may
run cached copies of it. After flashing a different firmware (MediaTek's
included), the first boot may still run stale cached code and fail: reboot
once more. **tested**

### MediaTek's SH5001 sensors and its interrupt

MediaTek's firmware lists three SH5001 sensors in a table at SRAM `0xba800`,
as (id, name, vendor) triples: `0x801` "sh5001_acc", `0x802` "sh5001_gyro" and
`0x410` "sh5001_any_motion", all "senodia". Its driver's log strings are
tokenised: no code refers to them directly.

**The chip configuration** is a table in MediaTek's DRAM image (at `0xb000`,
mapped at `0x20_0000`): (property name, value) pairs per chip, starting with
"name". The SH5001 is on bus 1 (SPI1), direction 0, `eint_num` 2. The ST480MS
is on bus 0 at `0x0c`, direction 1. The STK3ABX light and proximity sensor is on
bus 0 at `0x48`, with `eint_num` 11 but polled for both light and proximity,
debounce 200, proximity thresholds high 2000 and low 1800. The table also has
entries for parts this phone does not carry (BMI2xy, SH3001, QMC6308,
UCS146E1). **tested** (read)

**The external interrupt controller** (EINT) is at `0x7002_d000`, and its
interrupt is the SCP's 6 (descriptor `0x721a3`). From MediaTek's driver
(`0x2010`-`0x2318`), per 32 lines: status `+0x000`, acknowledge `+0x040`, mask
set `+0x0c0` and clear `+0x100`, level `+0x180` and edge `+0x1c0`, active high
`+0x340` and low `+0x380`, enable for the SCP's domain `+0x400` (plus `0x20`
per core), debounce from `+0x700`. Its start-up masks and acknowledges every
line. **tested**

**The SH5001's INT0 is EINT 2.** The accelerometer's data-ready interrupt,
routed to INT0, fired line 2 and nothing else. **tested**

**Watching instead of reading.** Senodia's reference driver has the whole
interrupt block: enable `0x40`/`0x41`, configuration `0x42` (bit 7 active low,
6 not latched, 4 cleared by any read, 3/2 INT1 open drain/driven, 1/0 the same
for INT0), pin map `0x66`/`0x67`, status `0x16`-`0x1a`. It also covers activity
and inactivity (`0x4d`, thresholds `0x54`-`0x59`), significant motion,
single and double tap, orientation, flat, high-g, low-g and free fall. When
only event sensors are on (gestures, steps, motion) and the phone has been
still for 2 s, the hub arms the activity interrupt (any axis, 40 counts ≈
80 mg, two samples, latched) and stops reading. The FIFO keeps streaming and
always holds the last 0.77 s. When the phone moves, EINT 2 wakes the hub, which
reads the FIFO, motion onset included, and streams for at least 5 s. Tried by
hand: lying still the hub woke 4-5 times a second instead of 14-27, and a
double chop after lying still toggled the flashlight. Stillness is judged from
the spread of |acceleration| in each batch (under 0.3 m/s²): our motion
detector, which works from linear acceleration, never settled on a desk.
**tested**

### The SH5001's other detectors

Configured from the reference driver's registers (`sh5001.rs`,
`detectors_init`), all latched on INT0, read and cleared through the status
registers. The enable and status registers share one layout: bit n of
(byte 1 << 8 | byte 0). Byte 0 holds orientation, flat, single tap, double
tap, activity, inactivity, high-g and low-g. Byte 1 holds free fall, the two
data-ready bits, FIFO watermark, significant motion and the tap engine
(bit 13), which taps need as well.

- **Flat** (MediaTek's type 60, on change): tested by hand. The detector repeats
  about twice a second while the phone lies flat and says nothing when that
  ends. So after reporting flat the hub masks it and checks every 2 s whether
  the phone is still within about 45° of flat; once it isn't, the hub reports 0
  and arms the detector again. **tested**
- **Free fall** (MediaTek's type 59): the chip's own detector (threshold 75 at
  4 mg, time 50) never fired in short drops onto a cushion. The hub therefore
  detects it from the samples (|a| under 0.3 g for 80 ms), with the hardware
  interrupt kept as an extra trigger. A fall changes the acceleration by 1 g,
  so the activity interrupt wakes a watching hub at its start and the FIFO
  holds the rest. Two or three drops gave five events, the bounces included.
  **tested**
- **Taps**: at 125 Hz behind the 50 Hz filter, finger taps hardly register
  (one single tap in about eight, at thresholds of 1.5, 0.6 and 0.3 g). With
  the accelerometer at 440 Hz while double tap is on (`ACC_CONF1` rate code 1;
  the FIFO keeps 110 Hz with `FIFO_CONF4` = `0x90`: bit 7 enables the
  accelerometer's downsampling, bits 4-6 = 1 a quarter) and the tap engine
  enabled (bit 13), single taps register: 7 interrupts for 10 taps in one
  round, though only 2 in the next.

  With every tap interrupt logged with all four status bytes (`INT_STA0`-`3`,
  `0x16`-`0x19`), by hand on the table: five single taps on the screen and
  five on the edge, ten reports; `INT_STA2` and `INT_STA3` stayed zero, so
  they carry no tap axis or sign. Of five double taps, three gave two
  single-tap reports **489-490 ms apart every time**, and two gave one. No
  finger is that regular: the second report waits on the chip. With the
  double-tap window (`0x53`, in 2 ms) halved to 250 ms, the pair came 293 ms
  apart, so the window sets it, but only one double tap in eight gave a pair.
  The chip's own double-tap bit never fired in either. So the engine sees the
  second tap only sometimes and reports it when its window ends, as a single
  tap. The hub pairs single taps 100-700 ms apart; at the 500 ms window that
  catches about three double taps in five, and single taps 3 s apart never
  pair. Double tap (`GLANCE_GESTURE`, type 24) is listed on that footing;
  while it is on the hub stays 99.7 % on its sleep clock (the IMU watches).
  Why the engine misses second taps is **open**; the pairing is **tested**.

  Later rounds, by hand, taught three more things. (1) The tap engine and
  the activity detector the hub watches with do not get on: with the
  activity interrupt armed throughout, about thirty taps gave one report, and
  with it switched on and off at every watch (a poller made that about once a
  second) some nine. While double tap is on, the hub streams instead of
  watching (97.3 % on the sleep clock, lying still). (2) The chip's state
  matters: taps registered best after MediaTek's firmware had set the chip up,
  and hardly at all from power-up defaults; see "The SH5001's state" below.
  (3) A sweep of the engine's timing, 30 s each over about twenty double taps:
  tap duration and quiet (`0x51`, `0x52`, ms) of 50/20 paired three, 100/80
  and 200/20 none (100/20 got only the first tap). 50/20 is used. Too few
  taps for more than a hint. **tested**
- Orientation, high-g, low-g, inactivity and significant motion are
  configurable the same way and not yet used. **open**

Sensors can be tried without an Android HAL through `/dev/hf_manager`:
writing a 52-byte `struct hf_manager_cmd` (type, action 1 = enable, length
16, then the period and latency in ns as 64-bit integers) enables a sensor,
and its events can be read from the same file in 76-byte records.

### Wake-ups

Counted by the executor and by interrupt (logged every 20 s). With Linux's
sensor proxy holding the accelerometer at 50 Hz and Tarot holding the gesture,
the hub woke 57-67 times a second when it read the IMU once per period, and
35-48 with the SH5001's FIFO read in batches. Most wake-ups were the alarm
timer: sending a message polls every 200 us while the kernel has not yet taken
the previous one, so data sent in bursts (a FIFO batch) must share one
notification (`hub::begin_burst`). While Linux reads sensors, the kernel also
switches the hub's clock between 250 and 330 MHz every 10-50 ms (logged as
`clock N MHz`), each a full oscillator reprogramming. **tested**

### Hangs under load

Reading every sensor over and over from Linux (enable, one sample, disable,
13 sensors) makes the hub stop answering about once in a few minutes, and the
kernel resets it (`scp_reset_type 1`, "SCP GPR in wfi"). The kernel's crash
dump names the hub's program counter: it was in a short busy-wait on timer 0's
32 kHz count during an SPI transfer, and the **count had stopped**. The count
also stalls briefly around clock switches (two or three times while the hub
starts). Busy-waits are therefore bounded by core cycles (`mcycle`, which
counts once CSR `0xbc0` = 3, as MediaTek's start-up sets it), and the number of
such stalls is in the status log. **Correction:** with a looser bound (the
cycle counter runs faster than assumed) no stalls are seen at all, so the
count's stopping is not established; the stalls first counted were the bound
cutting normal waits short. SPI transfers complete within 4 polls and none
time out under the same load, so a failing SPI controller is ruled out too.
MediaTek's firmware passes the same test with no hub resets, so the resets are
ours (**resolved**: repeated clock requests, see "How the kernel resets the
hub"); but **the phone itself rebooted, or hung until restarted, with
MediaTek's firmware as well**, so those are the port's or the kernel's. Polling the SPI controller's status register
back to back, instead of with short waits, makes its transfers never complete.
After the kernel resets the hub, its sensors sometimes do not come back; the
tasks now look for their chips again every second, which helps but not always.
During some of these runs the phone itself rebooted; why is not known. **open**

### How the kernel resets the hub

From the kernel's `scp_awake.c`, `scp_helper.c`, `scp_irq.c` and `scp_dvfs.c`,
and MediaTek's firmware:

- **Awake requests.** Before it touches the SCP, the kernel raises bit 0 of the
  infrastructure block's `IRQ_SET` (with `0xa0`), then polls for up to
  `scp_awake_timeout` × 10 µs (default 1 s) for the SCP to clear it. If the
  SCP doesn't clear it in time, the kernel logs "awake … fail", raises **GIPC 4**
  (`cfg + 0x98`, bit 16) to "force scp enter wfi", and resets the SCP with
  reset type 1 (`RESET_TYPE_AWAKE`). Our resets under load were all of this
  type.
- **Halting.** Before resetting, the kernel waits up to 1 s for the core's halt
  status (`cfg_core0 + 0x70` bit 1, set when the core is in `wfi`). It then
  logs "SCP GPR in wfi c0:…" with general register 5. If the core never halts,
  it logs "reset timeout", sleeps 10 s, and counts the timeout. After 30 of
  them it panics (`BUG_ON`), but only if the device tree enables
  `scp-recovery-wfi-detect`. The count is never cleared, so many unclean resets
  can end in a phone reboot.
- **MediaTek's answer.** GIPC 4 is **SCP interrupt 45**: the descriptor at
  `0x721a0`, handler `scp_halt_isr` at `0x13fbc`. The handler makes system call
  50, whose path ends at `0x221ea` and `0x221f8`. Those stop the watchdog, write
  `0x34` (`CORE_RDY_TO_REBOOT`) to general registers 5 and 6, set the VIC's
  `0x5d8` and `0x5e0` to 0, and loop on `wfi`. The start-up code clears a
  leftover GIPC 4 (`0x7002_409c` = `0x10000`, at `0x1402e`). Interrupt 37
  (descriptor `0x7219d`) is the watchdog's, and its handler goes the same way.
  The descriptors are three bytes each: interrupt, group, and a flag. We now do
  the same on interrupt 45 (`watchdog::take_halts`). **untested**
- **Frequency changes race with the system clock.** The kernel holds 26 MHz,
  infra and the PLL. It sends message 4 and then, every 2 ms for up to 50 tries,
  reads general register 4 and resends the request if it doesn't show the
  clock yet. Once it matches, the kernel releases the system clock unless the
  operating point needs it. Our firmware handles message 4 in a task, so under
  load it could take longer than 2 ms. A **repeated request handled after the
  release** then parked the core on a system clock that was already off, and the
  core stopped dead: it could no longer answer the awake request, and the next
  thing was the reset. This fits the program counters seen in hung hubs,
  which were in ordinary waits. `clock::set` now ignores a request for the clock
  it already runs at (counted as "clock dups" in the status log). It also holds
  its own request for the system clock while parked on it, and refuses to park
  if the clock doesn't come up. **tested**: before the fix the stress test
  below failed most of its reads and reset the hub every few minutes. After
  it, 220 rounds (8580 reads over 11 minutes) all passed with no resets, and
  399 repeated requests were ignored.

### Watchdog

`0x7003_0034` reads `0x0800_0000` at start, not EC's layout (enable in bit 31,
period in the low 20 bits): writing EC's value read back as `0x0800_4210`. Left
alone, it has not fired. **open**

### Trace buffer

The kernel prints 32 entries of a branch trace when it resets the SCP
(`[SCP] C0:H0:nn:from::to`). With our firmware they are garbage: MediaTek's
firmware must switch tracing on. **seen**

## Time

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
- **The modem link (3)** belongs to the kernel's `ccci_fsm_scp` module; ours
  serves it now (`src/ccci.rs`). See "The modem link" below. **tested**

## The modem link

MediaTek's firmware serves the kernel's modem link (CCCI over shared memory,
"CCISM") from its task "CC_I" (`0xb000`-`0xc100`). Read from its code, with
addresses, in the analysis kept with the session notes; the parts that matter:

- **Messages.** Kernel to SCP on IPI 3, `{u16 md_id, u16 op, u32 data}` (two
  words on this phone: the magic words in the kernel's header are not sent,
  and MediaTek's firmware does not check them). Replies on IPI 7,
  `{u16 md_id, u16 op = 0 (SCP_STATE), u32 state}`. MediaTek's firmware
  handles op 1 MD_STATE (on 0, "invalid", it answers STOP = 3; on 2, "ready",
  it reads the ring), op 2 SHM_INIT (lays out the ring, answers RBREADY = 2),
  op 3 SHM_RESET (zeroes the ring positions), op 4 log level, op 7 a test
  packet on channel 5, op 8 an assert test (answers BOOTING = 1). It never
  sends BOOTING by itself: the kernel assumes it when the SCP starts.
- **The handshake.** When the SCP starts and the modem is up, the kernel tells
  the modem (CCISM_SHM_INIT); the modem acknowledges; the kernel clears the
  region (32 KiB at `0x8e810000`) and sends SHM_INIT with its address; the SCP
  answers RBREADY; the kernel tells the modem CCISM_SHM_INIT_DONE; the modem
  confirms, and the kernel forwards that to the SCP as MD_STATE 2. Without an
  answer to MD_STATE 0 the kernel never clears its sync flag, so after a modem
  restart it would not run the handshake again.
- **The ring** is the kernel's `struct ccci_ringbuf`, one for the modem, at the
  start of the region, `0x4428` bytes: two `0xEE0000EE` words; the control block
  {modem-to-SCP read, write, length `0x4000`; SCP-to-modem read, write, length
  `0x400`}; the two buffers; two `0xFF0000FF` words. A packet is `0xAABBAABB`, a
  length, a 16-byte CCCI header (channel in bits 0-11 of its third word,
  sequence number in bits 16-30), the payload padded to 8 bytes, and two
  `0xCCDDEEFF` words. (MediaTek's firmware also reads a key "SCP_SMEM" and an
  address from CCIF2's data registers `0x6023c100`-`0x108`, written by the
  secure firmware, and falls back to the message's address; both agree.)
- **CCIF2.** The SCP plays the application processor's side of CCIF2, seen at
  `0x6023c000` (the modem's side at `0x6023d000`). Its interrupt is SCP IRQ 34.
  To receive: read the channel from `+0x10`, write it back to `+0x14`, empty the
  ring. To send: write the packet, then raise channel 0 (`+0x04` bit 0, then
  write 0 to `+0x0c`).
- **No user.** In MediaTek's image nothing uses the link beyond that: channel
  2 (a modem state notice) goes to a logger, channel 4 is echoed on channel 5,
  and channels 6, 8, 10 and 12 go to a callback table that nothing fills.

Ours does the same minus the logging and the echo test: it lays out the ring,
answers RBREADY, STOP and BOOTING as MediaTek's does, and takes whatever the
modem writes off the ring when CCIF2 interrupts. Tried on the phone after a
hub restart: the kernel ran the whole handshake (the ring header is in place,
read back through `phys-read`; MD_STATE 2 arrived), the modem stayed on LTE
with data working, and idle stayed at 100 % on the sleep clock. The modem has
not sent anything on the ring since (IRQ 34 never fired). The handshake is
**tested**.

A modem restart, asked of the kernel with `CCCI_IOC_MD_RESET` (`0x4300`, an
ioctl any CCCI port passes on; `/dev/ccci_ccb_ctrl` was free): the kernel sent
MD_STATE 0, took our STOP ("MD INVALID, scp send ack to ap"), and once the
modem was back ran the handshake again ("modem ring at 8e810000", MD_STATE 2),
all within 40 s. **tested** Cellular data did not come back by itself
afterwards; with MediaTek's firmware it did not either, minutes later, so
that belongs to the port's cellular service, which recovers on a restart.


## The audio services

Read from MediaTek's image and the vendor kernel's drivers (the analysis, with
addresses, is kept with the session notes). MediaTek's SCP firmware carries two
audio services, not three:

- **Voice wake-up (VOW).** IPI 0 in (9 words), 1 out (acks), 2 out (data). It
  drives a VOW receive FIFO at `0x7002_3000`, the PMIC's VOW registers
  (`0x230a`, `0x232a`, `0x232c`) through the SCP's own PMIC wrapper at
  `0x7002_2000`, DMA between DRAM and SRAM, and, for echo cancellation, AFE IRQ
  15 and the AWB memory agent (the AFE seen at `0x8121_0000`). The keyword
  spotter is MediaTek's closed library ("LIB-R.4.4.P2.H.S" v9.1.5, Nov 2021),
  about 33 KB in SRAM, an HMM speaker-verification spotter that takes models
  in a proprietary format from Android's sound-trigger HAL through
  `/dev/vow`. The echo canceller ("SigAec", v1.6) is the only audio code in
  DRAM. The vendor kernel's modules send VOW messages of 11 words into the
  9-word pin, which the kernel itself refuses, and drop replies without the
  magic byte `0x98`, which this image does not write: VOW cannot work on this
  kernel with MediaTek's firmware either (read from the kernel's source, not
  tried). **seen**
- **Ultrasound proximity.** IPI 26 in, 27 out (acks, magic byte `0x89` in the
  third byte), 28 out. MediaTek's engine here is its demo stub
  (`demo_ultrasound_engine.c`): it logs and copies a canned tone; nothing in
  the image detects anything, and IPI 28 only ever carries PCM-dump notices.
  **seen**
- **Speaker protection** is not on the SCP. IPI 42 is named in the device
  tree but neither the image nor the kernel uses it; the amplifier (Foursemi
  FS1894, on the application processor's I2C 6) is protected by Android
  userspace.

On the port, `mtk-vow` is never loaded (no device-tree node), the ultrasound
PCM driver probes as a dependency of the sound card but has no user, and no
Linux userspace exists for either. Ours answers neither service, and nothing
waits on it: unknown messages are taken and logged, so the kernel never times
out on the mailbox. An ultrasound command would fail cleanly in the kernel
after its wait for an ack. Serving VOW would mean an open keyword spotter, the
PMIC and AFE set-up and new userspace; it is **open**, and a superset of what
works with MediaTek's firmware on this kernel, which is nothing.

## Quirks on the Linux side

- Linux reads zeros from SCP SRAM (`0x1050_0000`) and its writes there are
  dropped: the secure firmware's DEVAPC.
- Reading the SCP's DRAM regions (`0x8f00_0000`, `0xbf80_0000`) from Linux hangs
  the phone until the watchdog resets it.
- While the kernel thinks the SCP is down, its logger thread retries message 17
  every 2 ms and floods the kernel log with `pre_cb fail`, pushing older lines
  out; read `/proc/kmsg` live, or filter.
