//! Open firmware for MediaTek's sensor hub (SCP), first on the Unihertz Jelly
//! Star (MT6789). See README.md.

#![no_std]
#![no_main]

mod boot;
mod cache;
mod calibration;
mod ccci;
mod clock;
mod debug;
mod dram;
mod eint;
mod executor;
mod fusion;
mod hub;
mod i2c;
mod ipi;
mod irq;
mod power;
mod regs;
mod sensors;
mod spi;
mod system;
mod time;
mod watchdog;

use embassy_executor::Spawner;




/// The SRAM size the kernel expects the firmware to report when it is ready.
const SRAM_SIZE: u32 = 0xc_0000;

struct CriticalSection;
critical_section::set_impl!(CriticalSection);

// SAFETY: one hardware thread runs Rust; masking its interrupts is enough.
unsafe impl critical_section::Impl for CriticalSection {
    unsafe fn acquire() -> bool {
        let mstatus: u32;
        unsafe { core::arch::asm!("csrrci {0}, mstatus, 8", out(reg) mstatus) };
        mstatus & 8 != 0
    }

    unsafe fn release(was_enabled: bool) {
        if was_enabled {
            unsafe { core::arch::asm!("csrsi mstatus, 8") };
        }
    }
}

#[unsafe(no_mangle)]
extern "C" fn trap_rust(mcause: u32, mepc: u32, mtval: u32, ra: u32) {
    if mcause & 0x8000_0000 != 0 && mcause & 0x1f == 11 {
        irq::dispatch();
    } else if mcause & 0x8000_0000 != 0 {
        // Other interrupt causes (waking from deep sleep raises one): count them.
        debug::OTHER_INTERRUPTS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
        debug::LAST_OTHER_CAUSE.store(mcause, core::sync::atomic::Ordering::Relaxed);
    } else if mepc < 0x40 {
        // A fault in the region table (waking from clock-gated sleep lands at
        // 0x10): record the return address instead, marked with bit 15.
        debug::fault(mcause | 0x8000, ra, mtval);
    } else {
        debug::fault(mcause, mepc, mtval);
    }
}

/// `MCTREN` as the loader found it (it survives resets and reboots).
static STARTING_MCTREN: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[unsafe(no_mangle)]
extern "C" fn rust_start() -> ! {
    STARTING_MCTREN.store(csr_read!(0x340), core::sync::atomic::Ordering::Relaxed);
    let previous = debug::previous();
    // The general registers survive resets and reboots (and the kernel's reset
    // may restore them): clear the record so a stale one is never reported again.
    debug::clear();
    let watchdog_found = watchdog::found();
    cache::init();
    debug::stage(1);
    irq::init();
    clock::init();
    time::init();
    ipi::init();
    power::init();
    watchdog::take_halts();
    eint::init();
    ccci::init();
    irq::start();
    debug::stage(2);

    executor::run(|spawner| {
        spawner.spawn(main_task(spawner, previous, watchdog_found).unwrap());
    })
}

#[embassy_executor::task]
async fn main_task(spawner: Spawner, previous: [u32; 2], watchdog_found: u32) {
    spawner.spawn(debug::logger().unwrap());
    debug::stage(3);

    ipi::send(ipi::id::READY, &[SRAM_SIZE]).await;
    debug::stage(4);
    log!(1, watchdog_found, "mtk-sensorhub {} wdt {:x}", env!("CARGO_PKG_VERSION"), watchdog_found);
    log!(1, 0, "MCTREN at start {:x}", STARTING_MCTREN.load(core::sync::atomic::Ordering::Relaxed));
    {
        let c0 = csr_read!(0xb00);
        time::spin_micros(100);
        log!(1, 0, "mcycle in 100 us: {}", csr_read!(0xb00).wrapping_sub(c0));
    }
    if previous[0] >> 16 == 0xdead {
        log!(2, previous[1], "fault {:x} at {:x}", previous[0], previous[1]);
    }

    spawner.spawn(sensors::imu::run().unwrap());
    spawner.spawn(sensors::light::run().unwrap());
    spawner.spawn(sensors::magnetic::run().unwrap());
    spawner.spawn(status().unwrap());
    spawner.spawn(ipi::watch_pins().unwrap());

    loop {
        let message = ipi::INBOX.receive().await;
        if !system::handle(&message).await && !hub::handle(&message).await && !ccci::handle(&message).await {
            log!(3, message.id as u32, "rx{} {:x} {:x} {:x}", message.id, message.words[0], message.words[1], message.words[2]);
        }
    }
}




/// Every 20 seconds, a line of state for the log.
#[embassy_executor::task]
async fn status() {
    let mut sleeps = 0u32;
    loop {
        embassy_time::Timer::after_secs(20).await;
        let now = executor::SLEEPS.load(core::sync::atomic::Ordering::Relaxed);
        log!(9, now.wrapping_sub(sleeps) / 20, "wakes per second {}", now.wrapping_sub(sleeps) / 20);
        sleeps = now;
        // The busiest interrupt sources over the last 20 s.
        static mut SEEN: [u32; 96] = [0; 96];
        let mut top = [(0u32, 0usize); 4];
        for (n, count) in irq::COUNTS.iter().enumerate() {
            let c = count.load(core::sync::atomic::Ordering::Relaxed);
            // SAFETY: only this task touches SEEN.
            let seen = unsafe { &mut (*core::ptr::addr_of_mut!(SEEN))[n] };
            let delta = c.wrapping_sub(*seen) / 20;
            *seen = c;
            if let Some(slot) = top.iter_mut().min_by_key(|t| t.0).filter(|t| delta > t.0) {
                *slot = (delta, n);
            }
        }
        log!(9, 0, "irq/s {:?}", top);
        log!(
            9,
            0,
            "spi polls {} timeouts {}",
            spi::MOST_POLLS.load(core::sync::atomic::Ordering::Relaxed),
            spi::TIMEOUTS.load(core::sync::atomic::Ordering::Relaxed)
        );
        log!(
            9,
            0,
            "drop {} stalls {} at {:x}",
            ipi::DROPPED.load(core::sync::atomic::Ordering::Relaxed),
            time::CLOCK_STALLS.load(core::sync::atomic::Ordering::Relaxed),
            time::STALL_AT.load(core::sync::atomic::Ordering::Relaxed)
        );
        log!(
            9,
            0,
            "st480 id failures {} measured {}",
            sensors::magnetic::ID_FAILURES.load(core::sync::atomic::Ordering::Relaxed),
            sensors::magnetic::MEASUREMENTS.load(core::sync::atomic::Ordering::Relaxed)
        );
        let (synced, rings, sent, refused) = hub::status();
        log!(9, 0, "MCTREN {:x} gated {}", csr_read!(0x7c0), u8::from(clock::CLOCK_GATED.load(core::sync::atomic::Ordering::Relaxed)));
        log!(9, 0, "imu turns {} id {} {:x}", sensors::imu::TURNS.load(core::sync::atomic::Ordering::Relaxed), sensors::imu::ID_TRIES.load(core::sync::atomic::Ordering::Relaxed), sensors::imu::LAST_ID.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "modem st {} irq {} drained {}", ccci::MD_STATE.load(core::sync::atomic::Ordering::Relaxed), ccci::INTERRUPTS.load(core::sync::atomic::Ordering::Relaxed), ccci::DRAINED.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "mag bus {} us", sensors::magnetic::BUS_US.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "reraised {} masked {}", ipi::RERAISED.load(core::sync::atomic::Ordering::Relaxed), hub::MASKED_NOTIFIES.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "mask {} unmask {} cmds {}", hub::MASKS.load(core::sync::atomic::Ordering::Relaxed), hub::UNMASKS.load(core::sync::atomic::Ordering::Relaxed), hub::COMMANDS.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "unread holds {} {:x}", power::UNREAD_HOLDS.load(core::sync::atomic::Ordering::Relaxed), power::UNREAD_PINS.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "held awake {} locks {}", power::HELD_AWAKE.load(core::sync::atomic::Ordering::Relaxed), power::AWAKE.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "eint {} seen {:x}", eint::COUNT.load(core::sync::atomic::Ordering::Relaxed), eint::SEEN.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "clock unstable {}", time::UNSTABLE_READS.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "detected {} fired {:x}", sensors::imu::DETECTED.load(core::sync::atomic::Ordering::Relaxed), sensors::imu::FIRED.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "tilt {} {} {}", fusion::TILT_STEPS.load(core::sync::atomic::Ordering::Relaxed), fusion::TILT_WINDOWS.load(core::sync::atomic::Ordering::Relaxed), fusion::TILT_MIN_COS_X1000.load(core::sync::atomic::Ordering::Relaxed));
        {
            use sensors::imu::{SWEEP_CHIP_DOUBLES as D, SWEEP_PAIRS as P, SWEEP_SINGLES as S};
            let l = |a: &[core::sync::atomic::AtomicU32; 6], k: usize| a[k].load(core::sync::atomic::Ordering::Relaxed);
            log!(9, 0, "sw s {} {} {} {} {} {}", l(&S, 0), l(&S, 1), l(&S, 2), l(&S, 3), l(&S, 4), l(&S, 5));
            log!(9, 0, "sw p {} {} {} {} {} {}", l(&P, 0), l(&P, 1), l(&P, 2), l(&P, 3), l(&P, 4), l(&P, 5));
            log!(9, 0, "sw d {} {} {} {} {} {}", l(&D, 0), l(&D, 1), l(&D, 2), l(&D, 3), l(&D, 4), l(&D, 5));
        }
        log!(9, 0, "imu resets {} o1 {}", sensors::imu::MODULE_RESETS.load(core::sync::atomic::Ordering::Relaxed), u8::from(sensors::imu::OSCILLATOR_O1.load(core::sync::atomic::Ordering::Relaxed)));
        for k in 0..4 {
            let r = |i: usize| sensors::light::REGS_BEFORE[i].load(core::sync::atomic::Ordering::Relaxed);
            log!(9, k as u32, "stk {:x} {:08x}{:08x}", k * 8, r(2 * k), r(2 * k + 1));
        }
        log!(9, 0, "ch {:08x}{:08x}", sensors::light::CHANNELS[0].load(core::sync::atomic::Ordering::Relaxed), sensors::light::CHANNELS[1].load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "cali {} cfg {}", calibration::MEASURED.load(core::sync::atomic::Ordering::Relaxed), calibration::CONFIGURED.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "kept {}", sensors::imu::WATCH_KEPT.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "watched {} woken {} {:x}", sensors::imu::WATCHES.load(core::sync::atomic::Ordering::Relaxed), sensors::imu::WOKEN.load(core::sync::atomic::Ordering::Relaxed), sensors::imu::WATCH_STATE.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "deep wakes {}", power::DEEP_WAKES.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "clock dups {}", clock::DUPLICATES.load(core::sync::atomic::Ordering::Relaxed));
        log!(9, 0, "sleep acks {} timeouts {} status {:x}", power::SLEEP_ACKS.load(core::sync::atomic::Ordering::Relaxed), power::SLEEP_TIMEOUTS.load(core::sync::atomic::Ordering::Relaxed), regs::Reg(regs::clk::BASE + 0x9c).read());
        log!(9, 0, "other irq {} cause {:x}", debug::OTHER_INTERRUPTS.load(core::sync::atomic::Ordering::Relaxed), debug::LAST_OTHER_CAUSE.load(core::sync::atomic::Ordering::Relaxed));
        log!(
            9,
            sent,
            "s{} r{} p{} sent {} no {:?}",
            u8::from(synced),
            u8::from(rings),
            u8::from(clock::PERIPHERALS_ON_OSCILLATOR.load(core::sync::atomic::Ordering::Relaxed)),
            sent,
            refused
        );
    }
}


