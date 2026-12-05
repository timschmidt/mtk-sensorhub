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
kernel works with it:

- start-up, the loader layout the bootloader insists on, interrupts, timers and
  Embassy's executor and time driver;
- the mailboxes and the kernel's message layout, the "ready" and "awake"
  handshakes, sleep control, the oscillator calibration and clock scaling on
  the hub's own low-power oscillator (250 and 330 MHz, as the kernel asks);
- the SPI and I2C controllers; the SH5001 accelerometer and gyroscope on SPI1,
  the STK3A light and proximity sensor on I2C0;
- the kernel's sensor protocol (MediaTek's "sensorhub 2.0"): its rings in shared
  DRAM, the sensor list, enable, disable, flush, time synchronisation and data.
  The accelerometer and gyroscope reach Linux's IIO devices through the vendor
  `hf_manager` driver unchanged;
- virtual sensors computed on the hub: gravity, linear acceleration, the game
  rotation vector (Mahony's filter), the gyroscope's bias learned while still
  (and the uncalibrated sensors), a step detector and counter, device
  orientation, motion, stillness and significant motion;
- a log, through a kernel message that the kernel prints.

Not yet: the ST480 magnetometer (it answers, but not yet with data), and with it
the compass-based rotation vectors; the SH5001's FIFO and interrupts, batching,
gestures; voice wake-up and the other services MediaTek's firmware provides.
Power: the hub sleeps between events with hardware sleep, set up as MediaTek's
firmware does; how its consumption compares is not measured yet.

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
phone's `scp_a` partition and restart; if the sensors do not come up, restart
once more (the hub's caches survive a reboot, see docs/HARDWARE.md). The bootloader checks the image's
signature only on a locked phone. To go back, write the stock image again; a
firmware that does not start leaves the phone usable, without sensors.

`tools/scp-image.py` lists, unpacks and rebuilds MediaTek's image container.

## Licence

MIT or Apache-2.0, at your option.
