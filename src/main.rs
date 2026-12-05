//! Open firmware for MediaTek's sensor hub (SCP), first on the Unihertz Jelly
//! Star (MT6789). See README.md.

#![no_std]
#![no_main]

mod boot;
mod clock;
mod debug;
mod dram;
mod executor;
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

    spawner.spawn(sensors::imu::run().unwrap());
    spawner.spawn(probe_i2c().unwrap());

    loop {
        let message = ipi::INBOX.receive().await;
        if !system::handle(&message).await && !hub::handle(&message).await {
            log!(3, message.id as u32, "rx{} {:x} {:x} {:x}", message.id, message.words[0], message.words[1], message.words[2]);
        }
    }
}



/// Bring-up: who answers on the I2C buses.
#[embassy_executor::task]
async fn probe_i2c() {
    embassy_time::Timer::after_secs(30).await;
    // MediaTek's firmware's gates (timers, I2C, DMA channels), and the I3C ones.
    regs::clk::CG.modify(|v| v | (1 << 21) | (1 << 22));
    for div in [0x0404u32] {
        let mut bus = i2c::I2c::new(0);
        bus.set_clock_div(div);
        let start = time::ticks();
        let (mut nack, mut found) = (0u32, 0u32);
        for addr in 0x08u8..0x78 {
            let mut b = [0u8];
            match bus.read(addr, &mut b) {
                Ok(()) => {
                    found += 1;
                    log!(41, u32::from(addr), "i2c0 {:x} answers {:x}", addr, b[0]);
                }
                Err(_) => nack += 1,
            }
        }
        let took = time::ticks().wrapping_sub(start);
        log!(41, found, "div {:x}: {} found {} nack, {} ticks", div, found, nack, took);
    }
}
