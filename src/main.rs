//! Open firmware for MediaTek's sensor hub (SCP), first on the Unihertz Jelly
//! Star (MT6789). See README.md.

#![no_std]
#![no_main]

mod boot;
mod clock;
mod debug;
mod executor;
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
extern "C" fn trap_rust(mcause: u32, mepc: u32, mtval: u32) {
    if mcause & 0x8000_0000 != 0 && mcause & 0x1f == 11 {
        irq::dispatch();
    } else {
        debug::fault(mcause, mepc, mtval);
    }
}

#[unsafe(no_mangle)]
extern "C" fn rust_start() -> ! {
    let previous = debug::previous();
    let watchdog_found = watchdog::found();
    // Waiting for interrupts on the oscillator still loses the core now and
    // then; until sleep is understood, idle by running.
    executor::set_idle(executor::Idle::Spin);
    debug::stage(1);
    irq::init();
    clock::init();
    time::init();
    ipi::init();
    power::init();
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
    if previous[0] >> 16 == 0xdead {
        log!(2, previous[1], "last run faulted {:x} at {:x}", previous[0], previous[1]);
    }

    spawner.spawn(probe_sensors().unwrap());

    loop {
        let message = ipi::INBOX.receive().await;
        if !system::handle(&message).await {
            log!(3, message.id as u32, "rx{} {:x} {:x} {:x}", message.id, message.words[0], message.words[1], message.words[2]);
        }
    }
}


/// Bring-up: read the SH5001 as it stands, then configured.
#[embassy_executor::task]
async fn probe_sensors() {
    use sensors::sh5001::Sh5001;
    embassy_time::Timer::after_secs(3).await;
    clock::spi_from_oscillator();
    let mut imu = Sh5001::new();
    let id = imu.id().unwrap_or(0);
    let conf = imu.config().unwrap_or_default();
    log!(10, u32::from(id), "sh5001 {:x} conf {:x?}", id, conf);
    for round in 0..2 {
        if round == 1 {
            let ok = imu.configure().is_ok();
            embassy_time::Timer::after_millis(100).await;
            let conf = imu.config().unwrap_or_default();
            log!(10, u32::from(ok), "configured {:x?}", conf);
        }
        for _ in 0..3 {
            if let Ok(s) = imu.sample() {
                log!(11, round, "a {} {} {}", s.acc[0], s.acc[1], s.acc[2]);
                log!(11, round, "g {} {} {}", s.gyro[0], s.gyro[1], s.gyro[2]);
            }
            embassy_time::Timer::after_millis(200).await;
        }
    }
}
