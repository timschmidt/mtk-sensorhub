//! Core 0's watchdog. Something before us (the secure firmware or the
//! kernel's start-up) leaves it running, and on expiry the kernel resets the
//! SCP (`RESET_TYPE_WDT`); so we set our own period and feed it.

use embassy_time::Timer;

use crate::regs::core0;

const ENABLE: u32 = 1 << 31;
/// Watchdog counts per second: 0xfffff is 31 s.
const HZ: u32 = 33_825;
const PERIOD_SECONDS: u32 = 8;
const FEED_SECONDS: u64 = 2;

/// The configuration found at start, for the log.
pub fn found() -> u32 {
    core0::WDT_CFG.read()
}

pub fn init() {
    core0::WDT_CFG.write(0);
    core0::WDT_CFG.write(ENABLE | (HZ * PERIOD_SECONDS));
    feed();
}

pub fn feed() {
    core0::WDT_KICK.write(1);
}

#[embassy_executor::task]
pub async fn feeder() {
    loop {
        Timer::after_secs(FEED_SECONDS).await;
        feed();
    }
}
