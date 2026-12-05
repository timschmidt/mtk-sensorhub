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


/// Bring-up: is the SH5001 on SPI1? Its chip ID (register 0x1f) reads 0xa1.
#[embassy_executor::task]
async fn probe_sensors() {
    embassy_time::Timer::after_secs(3).await;
    let start = time::ticks();
    let selected = clock::spi_from_oscillator();
    let mut spi = spi::Spi::new(1, spi::Mode::Three, 32);
    let mut buf = [0x80 | 0x1f, 0, 0];
    let result = spi.transfer(&mut buf);
    let took = time::ticks().wrapping_sub(start);
    log!(10, u32::from(buf[1]), "spi1 id {:x} {:x} {:?} sel {} {}", buf[1], buf[2], result.is_ok(), selected, took);
}
