//! The kernel's sensor protocol (MediaTek's "sensorhub 2.0": `hf_manager` and
//! `drivers/misc/mediatek/sensor/2.0/sensorhub` in the vendor kernel).
//!
//! - Control (message 29, 64 bytes): sequence, sensor type, command, length,
//!   CRC-8 of those four, then data from byte 8. Answered on message 30 with
//!   sequence, type, command, a signed result and their CRC-8.
//! - Notifications (31 from the kernel, 32 to it, 28 bytes): sequence, type,
//!   command, length, CRC-8, then five 32-bit values from byte 8.
//! - Data, the sensor list and the rest travel in rings in shared DRAM, whose
//!   addresses the kernel sends with the SHARE_MEMORY command; a notification
//!   carries the ring's new write position.
//!
//! The CRC is Dallas/Maxim's CRC-8 (reflected 0x31), initial value 0.

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, Ordering};

use critical_section::Mutex;

use crate::dram::Ring;
use crate::ipi::{self, Message};
use crate::log;

pub fn crc8(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    for &b in bytes {
        crc ^= b;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0x8c } else { crc >> 1 };
        }
    }
    crc
}

/// Sensor types (`hf_sensor_type.h`).
pub mod sensor {
    pub const ACCELEROMETER: u8 = 1;
    pub const MAGNETIC_FIELD: u8 = 2;
    pub const ORIENTATION: u8 = 3;
    pub const GYROSCOPE: u8 = 4;
    pub const LIGHT: u8 = 5;
    pub const PROXIMITY: u8 = 8;
    pub const GRAVITY: u8 = 9;
    pub const LINEAR_ACCELERATION: u8 = 10;
    pub const ROTATION_VECTOR: u8 = 11;
    pub const MAGNETIC_FIELD_UNCALIBRATED: u8 = 14;
    pub const GAME_ROTATION_VECTOR: u8 = 15;
    pub const GYROSCOPE_UNCALIBRATED: u8 = 16;
    pub const SIGNIFICANT_MOTION: u8 = 17;
    pub const STEP_DETECTOR: u8 = 18;
    pub const STEP_COUNTER: u8 = 19;
    pub const GEOMAGNETIC_ROTATION_VECTOR: u8 = 20;
    /// Android's tilt detector (a wake-up sensor; MediaTek's firmware lists it).
    pub const TILT_DETECTOR: u8 = 22;
    pub const WAKE_GESTURE: u8 = 23;
    /// Reported for a double tap: two of the SH5001's single taps paired on
    /// the hub (its own double-tap report never fires). About three double
    /// taps in five are caught; see docs/HARDWARE.md, "Taps".
    pub const GLANCE_GESTURE: u8 = 24;
    pub const DEVICE_ORIENTATION: u8 = 27;
    pub const STATIONARY_DETECT: u8 = 29;
    pub const MOTION_DETECT: u8 = 30;
    pub const ACCELEROMETER_UNCALIBRATED: u8 = 35;
    /// MediaTek's own types, detected by the SH5001 itself.
    pub const FREEFALL: u8 = 59;
    pub const FLAT: u8 = 60;
    /// Types we keep state for.
    pub const COUNT: usize = 64;
}

mod ctrl {
    /// While the system suspends: no notifications but for wake-up sensors.
    pub const MASK_NOTIFY: u8 = 8;
    pub const UNMASK_NOTIFY: u8 = 9;
    pub const DISABLE: u8 = 0;
    pub const ENABLE: u8 = 1;
    pub const FLUSH: u8 = 2;
    pub const CALI: u8 = 3;
    pub const CONFIG: u8 = 4;
    pub const SELF_TEST: u8 = 5;
    pub const TIMESYNC: u8 = 10;
    pub const SHARE_MEMORY: u8 = 11;
}

mod notify {
    pub const DATA: u8 = 0;
    pub const READY: u8 = 4;
    pub const LIST: u8 = 5;
}

/// Payload types of the rings (`share_memory.h`).
mod payload {
    pub const DATA: u8 = 0;
    pub const LIST: u8 = 2;
    pub const COUNT: usize = 6;
}

/// Actions of a data item (`hf_sensor_io.h`).
pub mod action {
    pub const DATA: u8 = 0;
    pub const FLUSH: u8 = 1;
    pub const CALI: u8 = 3;
    pub const TEST: u8 = 5;
}

/// Ring addresses, by payload type.
static RINGS: Mutex<RefCell<[u32; payload::COUNT]>> = Mutex::new(RefCell::new([0; payload::COUNT]));
static SEQUENCE: AtomicU8 = AtomicU8::new(0);

/// The kernel's clock against ours: its boot time and counter at our tick.
struct TimeSync {
    our_ns: u64,
    host_ns: u64,
    host_counter: u64,
    /// Kernel nanoseconds per million of ours, from the last two syncs: our
    /// 32 kHz clock is not quite 32768 Hz.
    rate_ppm: u64,
}

/// Until measured. Measured on the Jelly Star: 1 000 000 ± 2.
const DEFAULT_RATE_PPM: u64 = 1_000_000;

/// Our time `ns` as the kernel's boot time, and its counter then; None before
/// the kernel has sent its time. We report all times this way, so the offset
/// the kernel's clock filter works out is about zero.
pub fn host_time(ns: u64) -> Option<(u64, u64)> {
    critical_section::with(|cs| {
        TIMESYNC.borrow_ref(cs).as_ref().map(|t| {
            let elapsed = ns.saturating_sub(t.our_ns) * t.rate_ppm / 1_000_000;
            (t.host_ns + elapsed, t.host_counter + elapsed * 13 / 1000)
        })
    })
}
static TIMESYNC: Mutex<RefCell<Option<TimeSync>>> = Mutex::new(RefCell::new(None));

/// What the kernel wants of each sensor type: sampling period in ns, 0 when
/// off; and whether it asked for a flush.
pub static PERIOD_NS: [AtomicU32; sensor::COUNT] = [const { AtomicU32::new(0) }; sensor::COUNT];
pub static FLUSH: [AtomicBool; sensor::COUNT] = [const { AtomicBool::new(false) }; sensor::COUNT];
/// The longest each sensor's data may wait before the kernel hears of it, in
/// ns (batching): 0 for at once.
pub static LATENCY_NS: [AtomicU32; sensor::COUNT] = [const { AtomicU32::new(0) }; sensor::COUNT];
/// When the oldest unannounced item was written, in our ns, or 0.
static PENDING_SINCE: AtomicU32 = AtomicU32::new(0);
static PENDING_WP: AtomicU32 = AtomicU32::new(u32::MAX);
/// The sensor whose item was last held back, for its notification.
static PENDING_TYPE: AtomicU32 = AtomicU32::new(0);
/// While set, data items go into the ring without a notification each; the
/// burst's end sends one (see `begin_burst`).
static BURST: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

/// Start a burst of data items (a batch read from a FIFO): one notification
/// at the end instead of one per item, each of which would wait for the kernel
/// to take the one before.
pub fn begin_burst() {
    BURST.store(true, Ordering::Relaxed);
}

/// End a burst: announce what it put in the ring.
pub async fn end_burst() {
    BURST.store(false, Ordering::Relaxed);
    // Unless batching may still hold it back.
    let held_by_latency = PENDING_SINCE.load(Ordering::Relaxed) != 0;
    if !held_by_latency {
        announce_pending(PENDING_TYPE.load(Ordering::Relaxed) as u8).await;
    }
}

pub fn period(sensor_type: u8) -> u32 {
    PERIOD_NS[usize::from(sensor_type)].load(Ordering::Relaxed)
}

pub fn take_flush(sensor_type: u8) -> bool {
    FLUSH[usize::from(sensor_type)].swap(false, Ordering::Relaxed)
}
type Changed = embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, ()>;

/// Wakes a sampling task when the kernel changes one of its sensors. One per
/// task: a signal holds a single waiter.
pub mod group {
    pub const IMU: usize = 0;
    pub const LIGHT: usize = 1;
    pub const MAGNETIC: usize = 2;
    pub const COUNT: usize = 3;
}
pub static CHANGED: [Changed; group::COUNT] = [const { Changed::new() }; group::COUNT];

/// Sensors computed from the IMU and the magnetometer together: both tasks
/// hear of their changes.
pub fn needs_magnetometer(sensor_type: u8) -> bool {
    matches!(sensor_type, sensor::ROTATION_VECTOR | sensor::GEOMAGNETIC_ROTATION_VECTOR | sensor::ORIENTATION)
}

fn group_of(sensor_type: u8) -> usize {
    match sensor_type {
        sensor::LIGHT | sensor::PROXIMITY => group::LIGHT,
        sensor::MAGNETIC_FIELD | sensor::MAGNETIC_FIELD_UNCALIBRATED => group::MAGNETIC,
        _ => group::IMU,
    }
}

/// One entry of the sensor list (`struct share_mem_info`).
struct Info {
    sensor_type: u8,
    gain: u32,
    name: &'static [u8],
    vendor: &'static [u8],
}

/// Values reach the kernel multiplied by the gain: m/s² and rad/s times 1000.
pub const GAIN: u32 = 1000;

/// Quaternions reach the kernel times a million.
pub const QUATERNION_GAIN: u32 = 1_000_000;

const fn virt(sensor_type: u8, gain: u32) -> Info {
    Info { sensor_type, gain, name: b"mtk-sensorhub", vendor: b"open" }
}

/// Gestures reported on WAKE_GESTURE.
pub mod gesture {
    pub const DOUBLE_CHOP: i32 = 1;
}

const SENSORS: [Info; 25] = [
    Info { sensor_type: sensor::ACCELEROMETER, gain: GAIN, name: b"sh5001", vendor: b"senodia" },
    Info { sensor_type: sensor::GYROSCOPE, gain: GAIN, name: b"sh5001", vendor: b"senodia" },
    Info { sensor_type: sensor::LIGHT, gain: GAIN, name: b"stk3a5x", vendor: b"sensortek" },
    Info { sensor_type: sensor::PROXIMITY, gain: GAIN, name: b"stk3a5x", vendor: b"sensortek" },
    Info { sensor_type: sensor::MAGNETIC_FIELD, gain: GAIN, name: b"st480ms", vendor: b"senodia" },
    Info { sensor_type: sensor::MAGNETIC_FIELD_UNCALIBRATED, gain: GAIN, name: b"st480ms", vendor: b"senodia" },
    Info { sensor_type: sensor::ACCELEROMETER_UNCALIBRATED, gain: GAIN, name: b"sh5001", vendor: b"senodia" },
    Info { sensor_type: sensor::GYROSCOPE_UNCALIBRATED, gain: GAIN, name: b"sh5001", vendor: b"senodia" },
    virt(sensor::GRAVITY, GAIN),
    virt(sensor::LINEAR_ACCELERATION, GAIN),
    virt(sensor::GAME_ROTATION_VECTOR, QUATERNION_GAIN),
    virt(sensor::ROTATION_VECTOR, QUATERNION_GAIN),
    virt(sensor::GEOMAGNETIC_ROTATION_VECTOR, QUATERNION_GAIN),
    virt(sensor::ORIENTATION, GAIN),
    virt(sensor::SIGNIFICANT_MOTION, 1),
    virt(sensor::STEP_DETECTOR, 1),
    virt(sensor::STEP_COUNTER, 1),
    virt(sensor::DEVICE_ORIENTATION, 1),
    virt(sensor::STATIONARY_DETECT, 1),
    virt(sensor::MOTION_DETECT, 1),
    virt(sensor::WAKE_GESTURE, 1),
    Info { sensor_type: sensor::FREEFALL, gain: 1, name: b"sh5001", vendor: b"senodia" },
    Info { sensor_type: sensor::FLAT, gain: 1, name: b"sh5001", vendor: b"senodia" },
    Info { sensor_type: sensor::GLANCE_GESTURE, gain: 1, name: b"sh5001", vendor: b"senodia" },
    Info { sensor_type: sensor::TILT_DETECTOR, gain: 1, name: b"sh5001", vendor: b"senodia" },
];

pub fn now_ns() -> u64 {
    embassy_time::Instant::now().as_ticks() * 1_000_000_000 / embassy_time::TICK_HZ
}

fn bytes_to_words<const N: usize>(bytes: &[u8]) -> [u32; N] {
    let mut words = [0u32; N];
    for (i, chunk) in bytes.chunks(4).take(N).enumerate() {
        let mut w = [0u8; 4];
        w[..chunk.len()].copy_from_slice(chunk);
        words[i] = u32::from_le_bytes(w);
    }
    words
}

fn header(sequence: u8, sensor_type: u8, command: u8, length: u8) -> [u8; 8] {
    let mut h = [sequence, sensor_type, command, length, 0, 0, 0, 0];
    h[4] = crc8(&h[..4]);
    h
}

/// Notify the kernel: five values.
async fn send_notify(sensor_type: u8, command: u8, values: [u32; 5]) {
    let sequence = SEQUENCE.fetch_add(1, Ordering::Relaxed);
    let h = header(sequence, sensor_type, command, 4);
    let mut words = [0u32; 7];
    words[..2].copy_from_slice(&bytes_to_words::<2>(&h));
    words[2..].copy_from_slice(&values);
    ipi::send(ipi::id::SENSOR_NOTIFY_OUT, &words).await;
}

fn ring(kind: u8) -> Option<Ring> {
    let pa = critical_section::with(|cs| RINGS.borrow_ref(cs)[kind as usize]);
    (pa != 0).then(|| Ring::new(pa))
}

async fn send_list() {
    let Some(mut ring) = ring(payload::LIST) else {
        log!(20, 0, "list: no ring");
        return;
    };
    ring.reset();
    let mut wp = 0;
    for info in SENSORS.iter() {
        let mut bytes = [0u8; 40];
        bytes[0] = info.sensor_type;
        bytes[4..8].copy_from_slice(&info.gain.to_le_bytes());
        bytes[8..8 + info.name.len()].copy_from_slice(info.name);
        bytes[24..24 + info.vendor.len()].copy_from_slice(info.vendor);
        match ring.push(&bytes_to_words::<10>(&bytes)) {
            Some(p) => wp = p,
            None => log!(20, ring.item_size(), "list ring refused {} {}", ring.size(), ring.item_size()),
        }
    }
    send_notify(0, notify::LIST, [wp, 0, 0, 0, 0]).await;
}

/// A data item (`struct share_mem_data`, 36 bytes) into the data ring, and a
/// notification with the write position and the time pair the kernel's
/// clock filter wants.
/// Data items sent, and refused (by cause: no time yet, no ring, ring full).
pub static SENT: AtomicU32 = AtomicU32::new(0);
pub static REFUSED: [AtomicU32; 3] = [const { AtomicU32::new(0) }; 3];

/// A one-line summary for the log.
pub fn status() -> (bool, bool, u32, [u32; 3]) {
    let synced = critical_section::with(|cs| TIMESYNC.borrow_ref(cs).is_some());
    let rings = critical_section::with(|cs| RINGS.borrow_ref(cs)[payload::DATA as usize] != 0);
    (synced, rings, SENT.load(Ordering::Relaxed), REFUSED.each_ref().map(|r| r.load(Ordering::Relaxed)))
}

pub async fn send_data(sensor_type: u8, action: u8, timestamp_ns: u64, values: [i32; 6]) -> bool {
    static REPORTED: AtomicU32 = AtomicU32::new(0);
    let report = |why: u32, a: u32, b: u32| {
        if REPORTED.fetch_or(1 << why, Ordering::Relaxed) & (1 << why) == 0 {
            log!(24, why, "data path {} {:x} {:x}", why, a, b);
        }
    };
    // Times in the kernel's terms; nothing can be timed before it sends its time.
    let Some((timestamp, _)) = host_time(timestamp_ns) else {
        REFUSED[0].fetch_add(1, Ordering::Relaxed);
        report(3, 0, 0);
        return false;
    };
    let Some(mut ring) = ring(payload::DATA) else {
        REFUSED[1].fetch_add(1, Ordering::Relaxed);
        report(0, 0, 0);
        return false;
    };
    let mut words = [0u32; 9];
    words[0] = u32::from(sensor_type) | u32::from(action) << 8 | 3 << 16;
    words[1] = timestamp as u32;
    words[2] = (timestamp >> 32) as u32;
    for (i, v) in values.iter().enumerate() {
        words[3 + i] = *v as u32;
    }
    let Some(wp) = ring.push(&words) else {
        REFUSED[2].fetch_add(1, Ordering::Relaxed);
        report(1, ring.size(), ring.item_size());
        return false;
    };
    SENT.fetch_add(1, Ordering::Relaxed);
    LATEST_WP.store(wp, Ordering::Relaxed);
    if is_wake_up(sensor_type) {
        WAKE_PENDING.store(true, Ordering::Relaxed);
    }
    if BURST.load(Ordering::Relaxed) && action == action::DATA {
        PENDING_WP.store(wp, Ordering::Relaxed);
        PENDING_TYPE.store(u32::from(sensor_type), Ordering::Relaxed);
    }
    // Batching: hold the notification while every item waiting may wait.
    let our_now = now_ns();
    let latency = LATENCY_NS[usize::from(sensor_type)].load(Ordering::Relaxed);
    if latency > 0 && action == action::DATA {
        let since = PENDING_SINCE.load(Ordering::Relaxed);
        let since = if since == 0 {
            PENDING_SINCE.store((our_now / 1000) as u32 | 1, Ordering::Relaxed);
            (our_now / 1000) as u32
        } else {
            since
        };
        let waited_ns = u64::from((our_now / 1000) as u32).wrapping_sub(u64::from(since)) * 1000;
        let full = ring.size() > 0 && fill(&ring, wp) * 5 > ring.size() * 4;
        if waited_ns < u64::from(latency) && !full {
            PENDING_WP.store(wp, Ordering::Relaxed);
            PENDING_TYPE.store(u32::from(sensor_type), Ordering::Relaxed);
            return true;
        }
    }
    if BURST.load(Ordering::Relaxed) && action == action::DATA {
        return true;
    }
    PENDING_SINCE.store(0, Ordering::Relaxed);
    PENDING_WP.store(u32::MAX, Ordering::Relaxed);
    let (now, counter) = host_time(our_now).unwrap_or((0, 0));
    static SHOWN: AtomicU32 = AtomicU32::new(0);
    if SHOWN.fetch_add(1, Ordering::Relaxed) % 50 == 0 {
        log!(26, 0, "N{} {} {}", now / 1000, counter / 13, timestamp / 1000);
    }
    let _ = (now, counter);
    notify_data(sensor_type).await;
    true
}

/// Announce items held back for batching, if any.
async fn announce_pending(sensor_type: u8) {
    let wp = PENDING_WP.swap(u32::MAX, Ordering::Relaxed);
    if wp == u32::MAX {
        return;
    }
    PENDING_SINCE.store(0, Ordering::Relaxed);
    let _ = wp;
    notify_data(sensor_type).await;
}

/// The data ring's write position after our last item, and the last one the
/// kernel was told of.
static LATEST_WP: AtomicU32 = AtomicU32::new(u32::MAX);
static ANNOUNCED_WP: AtomicU32 = AtomicU32::new(u32::MAX);
/// Notifications not sent because a later one had already covered them.
pub static NOTIFY_SKIPPED: AtomicU32 = AtomicU32::new(0);
/// Whether the kernel has masked notifications (system suspend).
static NOTIFY_MASKED: AtomicBool = AtomicBool::new(false);
/// Raised when the kernel unmasks notifications (it has resumed).
pub static UNMASKED: embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, ()> =
    embassy_sync::signal::Signal::new();

/// Whether the kernel has masked notifications: it is suspended, and only
/// wake-up sensors may wake it.
pub fn masked() -> bool {
    NOTIFY_MASKED.load(Ordering::Relaxed)
}
/// A wake-up sensor's item is in the ring, not yet announced.
static WAKE_PENDING: AtomicBool = AtomicBool::new(false);
/// Notifications held back while masked.
pub static MASKED_NOTIFIES: AtomicU32 = AtomicU32::new(0);
/// Mask and unmask commands taken (the kernel's suspend and resume).
pub static MASKS: AtomicU32 = AtomicU32::new(0);
/// Sensor commands (enable, disable, batch, flush) taken.
pub static COMMANDS: AtomicU32 = AtomicU32::new(0);
pub static UNMASKS: AtomicU32 = AtomicU32::new(0);

/// Sensors that wake the system: gestures and significant motion.
fn is_wake_up(sensor_type: u8) -> bool {
    matches!(
        sensor_type,
        sensor::WAKE_GESTURE | sensor::GLANCE_GESTURE | sensor::SIGNIFICANT_MOTION | sensor::TILT_DETECTOR
    )
}

/// Tell the kernel how far the data ring is written. The kernel reads from
/// its position up to the one we name, wrapping round; a position older than
/// one it already read makes it read the whole ring again (thousands of stale
/// items, seen as soon as deep sleep made mailbox sends slow enough for two
/// tasks' notifications to cross). So the position, and the time the kernel's
/// clock filter needs, are taken only when the mailbox takes the message, and
/// a position already announced is not sent again.
async fn notify_data(sensor_type: u8) {
    // While the system suspends (the kernel masks notifications before, and
    // unmasks them after), data waits in the ring and only wake-up sensors
    // wake the application processor, as with MediaTek's firmware.
    if NOTIFY_MASKED.load(Ordering::Relaxed) && !is_wake_up(sensor_type) && !WAKE_PENDING.load(Ordering::Relaxed) {
        MASKED_NOTIFIES.fetch_add(1, Ordering::Relaxed);
        return;
    }
    loop {
        let wp = LATEST_WP.load(Ordering::Relaxed);
        if wp == u32::MAX || wp == ANNOUNCED_WP.load(Ordering::Relaxed) {
            NOTIFY_SKIPPED.fetch_add(1, Ordering::Relaxed);
            return;
        }
        let (now, counter) = host_time(now_ns()).unwrap_or((0, 0));
        let sequence = SEQUENCE.load(Ordering::Relaxed);
        let h = header(sequence, sensor_type, notify::DATA, 4);
        let mut words = [0u32; 7];
        words[..2].copy_from_slice(&bytes_to_words::<2>(&h));
        words[2..].copy_from_slice(&[wp, now as u32, (now >> 32) as u32, counter as u32, (counter >> 32) as u32]);
        if ipi::try_send(ipi::id::SENSOR_NOTIFY_OUT, &words).is_ok() {
            SEQUENCE.fetch_add(1, Ordering::Relaxed);
            ANNOUNCED_WP.store(wp, Ordering::Relaxed);
            WAKE_PENDING.store(false, Ordering::Relaxed);
            return;
        }
        embassy_time::Timer::after_micros(200).await;
    }
}

/// Bytes written but not yet read by the kernel.
fn fill(ring: &Ring, wp: u32) -> u32 {
    let (rp, size) = (ring.read_position(), ring.size());
    (wp + size - rp) % size
}

fn word_at(data: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes([data[offset], data[offset + 1], data[offset + 2], data[offset + 3]])
}

fn i64_at(data: &[u8], offset: usize) -> i64 {
    i64::from(word_at(data, offset)) | i64::from(word_at(data, offset + 4)) << 32
}

async fn control(message: &Message) {
    let mut bytes = [0u8; 64];
    for (i, w) in message.words[..message.len.min(16)].iter().enumerate() {
        bytes[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    let (sequence, sensor_type, command) = (bytes[0], bytes[1], bytes[2]);
    let ok_crc = crc8(&bytes[..4]) == bytes[4];
    let data = &bytes[8..];
    let result: i8 = if !ok_crc {
        log!(20, u32::from(command), "ctrl crc bad");
        -1
    } else {
        match command {
            ctrl::SHARE_MEMORY => {
                // `struct sensor_comm_share_mem` is packed: a count, then 8-byte
                // entries from byte 1, each a type and, at +4, an address.
                let count = usize::from(data[0]).min(4);
                for i in 0..count {
                    let (kind, pa) = (data[1 + 8 * i], word_at(data, 5 + 8 * i));
                    if usize::from(kind) < payload::COUNT {
                        critical_section::with(|cs| RINGS.borrow_ref_mut(cs)[usize::from(kind)] = pa);
                    }
                    log!(21, pa, "ring {} at {:x}", kind, pa);
                }
                0
            }
            ctrl::TIMESYNC => {
                let host_counter = i64_at(data, 8) as u64;
                let host_ns = i64_at(data, 0) as u64;
                let our_ns = message.received_ns;
                let rate_ppm = critical_section::with(|cs| {
                    let mut sync = TIMESYNC.borrow_ref_mut(cs);
                    let rate_ppm = match sync.as_ref() {
                        Some(last) if our_ns > last.our_ns + 100_000_000 && host_ns > last.host_ns => {
                            (host_ns - last.host_ns) * 1_000_000 / (our_ns - last.our_ns)
                        }
                        Some(last) => last.rate_ppm,
                        None => DEFAULT_RATE_PPM,
                    };
                    *sync = Some(TimeSync { our_ns, host_ns, host_counter, rate_ppm });
                    rate_ppm
                });
                log!(25, 0, "Y{} {} {}", host_ns / 1000, host_counter / 13, our_ns / 1000);
                if rate_ppm.abs_diff(DEFAULT_RATE_PPM) > 100 {
                    log!(25, rate_ppm as u32, "clock rate {} ppm", rate_ppm);
                }
                0
            }
            ctrl::ENABLE | ctrl::DISABLE | ctrl::FLUSH => {
                let period = if command == ctrl::ENABLE {
                    (i64_at(data, 0).clamp(1_000_000, 1_000_000_000)) as u32
                } else {
                    0
                };
                let known = SENSORS.iter().any(|s| s.sensor_type == sensor_type);
                let (rate, flush) = match known {
                    true => (&PERIOD_NS[usize::from(sensor_type)], &FLUSH[usize::from(sensor_type)]),
                    false => {
                        log!(22, u32::from(sensor_type), "no sensor {} cmd {}", sensor_type, command);
                        return ack(sequence, sensor_type, command, -1).await;
                    }
                };
                if command == ctrl::FLUSH {
                    flush.store(true, Ordering::Relaxed);
                } else {
                    rate.store(period, Ordering::Relaxed);
                    let latency = if command == ctrl::ENABLE { i64_at(data, 8).clamp(0, 10_000_000_000) } else { 0 };
                    // u32 ns: up to about 4 s of batching.
                    LATENCY_NS[usize::from(sensor_type)].store(latency.min(u32::MAX as i64) as u32, Ordering::Relaxed);
                }
                if command != ctrl::ENABLE {
                    announce_pending(sensor_type).await;
                }
                // Logged only at first: each log line is a message the kernel
                // must take before the hub may deep-sleep, and a poller such
                // as iio-sensor-proxy switches the accelerometer twice a
                // second (that log cost 1.5 % of the hub's sleep).
                if COMMANDS.fetch_add(1, Ordering::Relaxed) < 32 {
                    log!(22, period, "sensor {} cmd {} period {}", sensor_type, command, period);
                }
                CHANGED[group_of(sensor_type)].signal(());
                if needs_magnetometer(sensor_type) {
                    CHANGED[group::MAGNETIC].signal(());
                }
                0
            }
            ctrl::CONFIG => {
                let length = usize::from(bytes[3]).min(data.len());
                if crate::calibration::configure(sensor_type, &data[..length]) {
                    0
                } else {
                    -1
                }
            }
            ctrl::CALI => {
                if crate::calibration::request(sensor_type) {
                    CHANGED[group_of(sensor_type)].signal(());
                    0
                } else {
                    -1
                }
            }
            ctrl::SELF_TEST => {
                let result = self_test(sensor_type);
                send_data(sensor_type, action::TEST, now_ns(), [result, 0, 0, 0, 0, 0]).await;
                0
            }
            ctrl::MASK_NOTIFY => {
                NOTIFY_MASKED.store(true, Ordering::Relaxed);
                MASKS.fetch_add(1, Ordering::Relaxed);
                0
            }
            ctrl::UNMASK_NOTIFY => {
                NOTIFY_MASKED.store(false, Ordering::Relaxed);
                UNMASKED.signal(());
                UNMASKS.fetch_add(1, Ordering::Relaxed);
                0
            }
            _ => {
                log!(22, u32::from(command), "ctrl {} type {}", command, sensor_type);
                0
            }
        }
    };
    ack(sequence, sensor_type, command, result).await;
    if command == ctrl::UNMASK_NOTIFY {
        // What was written while the kernel slept.
        notify_data(0).await;
    }
}

async fn ack(sequence: u8, sensor_type: u8, command: u8, result: i8) {
    let mut h = [sequence, sensor_type, command, result as u8, 0, 0, 0, 0];
    h[4] = crc8(&h[..4]);
    ipi::send(ipi::id::SENSOR_CTRL_OUT, &bytes_to_words::<2>(&h)).await;
}

async fn kernel_notify(message: &Message) {
    let bytes: [u8; 8] = {
        let mut b = [0u8; 8];
        b[..4].copy_from_slice(&message.words[0].to_le_bytes());
        b[4..].copy_from_slice(&message.words[1].to_le_bytes());
        b
    };
    if crc8(&bytes[..4]) != bytes[4] {
        log!(20, message.words[0], "notify crc bad");
        return;
    }
    match bytes[2] {
        notify::READY => send_notify(0, notify::READY, [0; 5]).await,
        notify::LIST => send_list().await,
        command => log!(23, u32::from(command), "notify {}", command),
    }
}

/// Handle a sensor message; false if it is not one.
/// A sensor's self-test: 0 when its chip answers and delivers (MediaTek's
/// firmware answers only for the magnetometer, with 0).
fn self_test(sensor_type: u8) -> i32 {
    use crate::sensors::{imu, light, magnetic};
    let ok = match group_of(sensor_type) {
        group::IMU => imu::TURNS.load(Ordering::Relaxed) > 0,
        group::MAGNETIC => magnetic::MEASUREMENTS.load(Ordering::Relaxed) > 0 || magnetic::ID_FAILURES.load(Ordering::Relaxed) == 0,
        _ => light::WORKING.load(Ordering::Relaxed),
    };
    i32::from(!ok)
}

pub async fn handle(message: &Message) -> bool {
    match message.id {
        ipi::id::SENSOR_CTRL_IN => control(message).await,
        ipi::id::SENSOR_NOTIFY_IN => kernel_notify(message).await,
        _ => return false,
    }
    true
}
