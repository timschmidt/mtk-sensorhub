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
  handshakes, the halt the kernel asks for before it resets the hub, sleep control, the oscillator calibration and clock scaling on
  the hub's own low-power oscillator (250 and 330 MHz, as the kernel asks);
- the SPI and I2C controllers; the SH5001 accelerometer and gyroscope on SPI1
  (read in batches from its FIFO),
  the STK3A light and proximity sensor and the ST480 magnetometer on I2C0;
- the kernel's sensor protocol (MediaTek's "sensorhub 2.0"): its rings in shared
  DRAM, the sensor list, enable, disable, flush, time synchronisation and data.
  The accelerometer and gyroscope reach Linux's IIO devices through the vendor
  `hf_manager` driver unchanged;
- virtual sensors computed on the hub: gravity, linear acceleration, the game
  rotation vector (Mahony's filter), the gyroscope's bias learned while still
  (and the uncalibrated sensors), a step detector and counter, device
  orientation, motion, stillness, significant motion and a double-chop
  gesture; with the magnetometer, the rotation vector, the geomagnetic rotation
  vector and the orientation sensor;
- batching: data waits in the ring up to the latency the kernel allows;
- the SCP's external interrupt controller, and the SH5001's activity
  interrupt on it: with only event sensors on and the phone still, the hub
  stops reading the IMU until the IMU itself reports motion; the SH5001's flat
  detector (MediaTek's "flat" sensor) and free fall (MediaTek's "freefall");
- the instruction cache, branch prediction and MPU as MediaTek's firmware
  sets them;
- deep sleep at least as deep as MediaTek's: 100 % of idle time on the sleep
  clock, and more than MediaTek's firmware with any sensor streaming (all five
  at once: 87 % against its 79 %); see docs/HARDWARE.md, "Deep sleep";
- light and proximity reported on change, the magnetometer pipelined at the
  rate asked;
- the modem's link to the hub (CCCI shared-memory ring), served as
  MediaTek's firmware serves it;
- a log, through a kernel message that the kernel prints.

Not yet: voice wake-up, which MediaTek's firmware carries but which cannot
work with this phone's kernel (see docs/HARDWARE.md, "The audio services");
an open replacement is planned in
[docs/VOICE-WAKEUP-PLAN.md](docs/VOICE-WAKEUP-PLAN.md). Double tap is listed
but unreliable (about three in five) and is no longer pursued.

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
