# mtk-sensorhub

Open firmware for MediaTek's sensor hub, the SCP ("tinysys"), written in Rust
with [Embassy](https://embassy.dev). It replaces MediaTek's closed FreeRTOS
firmware, first on the Unihertz Jelly Star (Helio G99, MT6789).

The goal is a firmware that does everything MediaTek's does (sensors, their
fusion, voice wake-up, the services the kernel expects), as fast and as
frugally, and more: every feature of the sensors behind the hub, and gestures
recognised on the hub so they work with the phone asleep.

## Where it stands

It boots on the phone, in place of MediaTek's firmware, and the stock vendor
kernel accepts it:

- start-up, the loader layout the bootloader insists on, interrupts, timers and
  Embassy's executor and time driver;
- the mailboxes and the kernel's message layout, the "ready" and "awake"
  handshakes, sleep control, the oscillator calibration and switching to the
  hub's own low-power oscillator;
- a log, through a kernel message that the kernel prints.

Not yet: the sensor buses and drivers, the sensor protocol, power saving (the
hub idles by running), voice wake-up and the other services. With this firmware
the phone's sensors do not work yet.

What we know about the hardware, and how we know it, is in
[docs/HARDWARE.md](docs/HARDWARE.md): none of it is documented by MediaTek.

## Building and installing

Needs Rust with the `riscv32imafc-unknown-none-elf` target, and LLVM's
`llvm-objcopy`.

```sh
tools/image.sh STOCK-scp_a.img scp_a.img
```

builds the firmware and puts it in a copy of a stock `scp_a` partition image (read
from your own phone), in place of MediaTek's SRAM image. Write `scp_a.img` to the
phone's `scp_a` partition and restart. The bootloader checks the image's
signature only on a locked phone. To go back, write the stock image again; a
firmware that does not start leaves the phone usable, without sensors.

`tools/scp-image.py` lists, unpacks and rebuilds MediaTek's image container.

## Licence

MIT or Apache-2.0, at your option.
