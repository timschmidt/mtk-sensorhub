# Voice wake-up: development plan

**Status: planned, not started.** The owner has gated this work: nothing below
is to be built until they say so (2026-12-06).

The goal: say a wake phrase with the phone asleep and the screen off, and
have the phone wake. The sensor hub (SCP) listens through the codec's
low-power voice path while the application processor sleeps, as MediaTek's
firmware does on Android.

## What MediaTek's firmware does, and why it cannot be reused

Read from MediaTek's SCP image and the vendor kernel (the analysis with
addresses is kept with the session notes; the summary is in
`HARDWARE.md`, "The audio services"):

- **Hardware path.** The MT6366 codec's voice-wake-up ("VOW") stream arrives
  on the `vow_dat_miso`/`vow_clk_miso` pins at an SCP FIFO receiver at
  `0x7002_3000` (enable `+0x00`, data `+0x08`, threshold `+0x0c`, configuration
  `+0x14`/`+0x18`). The codec's VOW block is driven through the SCP's own
  PMIC-wrapper port (`0x7002_2000`): registers `0x230a`, `0x232a`, `0x232c`, and
  phase changes ("idle → p1 → p2"). Echo cancellation during playback takes the
  AFE's echo reference (AWB memif, AFE IRQ 15, under a three-way semaphore).
- **Software.** MediaTek's closed keyword recogniser ("LIB-R.4.4.P2.H.S" v9.1.5,
  an HMM speaker-verification spotter, about 33 KB in SRAM) plus a closed echo
  canceller (about 23 KB in DRAM). Models are made by MediaTek's Android
  enrolment tools and loaded through `/dev/vow` by Android's sound-trigger HAL.
- **On this port** the `mtk-vow` driver has no device-tree node and is never
  loaded. The vendor modules send 11-word messages into a 9-word mailbox
  (refused by the kernel), and they expect a reply format this firmware image
  does not write. Even MediaTek's firmware cannot do voice wake-up here.

So the plan is ours from end to end: our own audio capture on the hub, an open
keyword spotter, and our own small path to Linux.

## Design

```
MT6366 codec (VOW block, ~16 kHz mono, low power)
   │  vow_dat/vow_clk
   ▼
SCP FIFO receiver 0x7002_3000 ──► ring of PCM in SRAM
   ▼
front end: 10 ms frames → 40 log-mel features (fixed point)
   ▼
keyword model (streaming, int8) ──► score; trigger over threshold
   ▼
hub event "voice wake" (a wake-up sensor type) ──► jellystar-iio input key
   ▼                                              (e.g. KEY_ASSISTANT)
Tarot: wake the panel / start the assistant; optionally fetch the last 1-2 s
of audio from a shared buffer to confirm on the application processor
```

- **Keyword engine.** Candidates, all open:
  - *microWakeWord* (Apache-2.0): streaming int8 models of 30-60 KB, built
    for ESP32-class chips with TensorFlow Lite Micro. It ships pre-trained
    phrases and a training recipe. The SCP (RV55 at 250-400 MHz, 768 KB SRAM,
    no vector unit) should run one at 10 ms steps: to be measured.
  - A small DS-CNN from the "Hello Edge" family, trained ourselves: smaller,
    more work.
  - Rust inference: hand-written int8 convolutions (no TFLite runtime), so the
    hub stays `no_std` and its code and memory are known.
- **Two-stage confirmation** (optional): the hub runs a cheap, permissive
  first stage; on a trigger the application processor wakes and checks the
  buffered audio with a larger model. This keeps false wakes rare while the hub
  stays small.
- **Path to Linux.** A new hub sensor type (from the vendor range) reported as
  a wake-up event, so the existing transport works: the kernel's sensor hub
  driver, `jellystar-iio`'s input device (as the double chop does), Tarot. No
  `mtk-vow` driver needed. The audio for the second stage goes through a
  shared DRAM buffer the kernel already gives the hub.
- **Echo during playback.** First version: no echo cancellation, so voice
  wake-up pauses while audio plays (Tarot knows). Later: an open AEC (a simple
  NLMS on the AFE echo reference) if needed.

## Phases

Each ends with something measurable. Each is a separate go-ahead.

1. **Capture.** Bring up the VOW path on the hub without any keyword work:
   - power the codec's VOW block through the PMIC wrapper as MediaTek's does
     (the "p1/p2" phase sequence, read from its code at `0x9c5c`-`0x9f2a`);
   - read the FIFO, and stream raw PCM to Linux through a debug buffer.

   Done when a recording made on the hub sounds right played back on a PC.
   Risk: the codec's VOW block may need set-up from the application
   processor's audio driver (the MT6366 codec driver) that the port does not
   do; then the port's sound card configuration changes too.
2. **Power baseline.** Measure the hub's sleep residency, and the phone's
   current if a way is found, with capture running. MediaTek's VOW cannot run
   on this kernel, so there is no stock figure to match: the target is the
   phone asleep with the screen off for hours with voice wake-up on, and the
   hub awake only to move audio and run the model.
3. **Front end and model on the hub.** Port the feature extraction and a
   pre-trained microWakeWord-style model to fixed-point Rust. Check it against
   the reference implementation on a PC with the same audio files: same scores
   to within rounding. Measure cycles per 10 ms frame at 250/330/400 MHz.
4. **Events to Linux.** The wake-up sensor type, `jellystar-iio` input key,
   Tarot action. Done when "say the phrase, screen comes on" works with the
   phone asleep.
5. **Accuracy.** False accepts per hour (a long recording of everyday sound
   and speech) and false rejects (the owner saying the phrase, at distances).
   Tune thresholds; add the second stage if false accepts are too many.
6. **Choice of phrase and training** (optional): train a custom phrase with
   the open recipe.

## Open questions to answer early

- Does the codec's VOW block need application-processor set-up (MT6366 codec
  driver, `mtk-vow`'s PMIC parts) that the port does not do? Phase 1 answers
  it.
- The VOW stream's format (sample rate, bit depth, framing) on this phone.
- The SCP's integer throughput on a 10 ms model step, and whether the model
  fits next to the sensors (SRAM in use today: see the build's map).
- Where the result should go in Tarot: wake only, or wake and open an
  assistant.
