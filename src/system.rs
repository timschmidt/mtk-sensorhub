//! The kernel's system messages: sleep control, clock requests, tests.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use crate::ipi::{self, Message};
use crate::log;

/// Sleep control commands (`enum scp_ipi_cmd` in the kernel's `scp_dvfs.h`).
mod sleep {
    pub const OFF: u32 = 0;
    pub const ON: u32 = 1;
    pub const NO_WAKEUP: u32 = 2;
    pub const NO_CONDITION: u32 = 3;
    pub const GET_DBG_FLAG: u32 = 4;
    pub const GET_COUNT: u32 = 5;
    pub const RESET: u32 = 6;
    pub const SYNC_ULPOSC_CALI: u32 = 7;
    pub const IPS_GET: u32 = 19;
}

/// Whether the kernel lets the SCP sleep deeply.
pub static SLEEP_ALLOWED: AtomicBool = AtomicBool::new(true);
/// Deep sleeps since start (or the last reset of the count).
pub static SLEEPS: AtomicU32 = AtomicU32::new(0);

/// Calibration of the low-power oscillator, per clock in MHz: the kernel
/// measures it at boot and sends the trim values.
pub struct Calibration {
    pub mhz: u16,
    pub trim: u16,
}

pub static CALIBRATION: critical_section::Mutex<core::cell::RefCell<heapless::Vec<Calibration, 8>>> =
    critical_section::Mutex::new(core::cell::RefCell::new(heapless::Vec::new()));

async fn sleep_control(message: &Message) {
    let (command, argument) = (message.words[0], message.words[1]);
    let answer = match command {
        sleep::OFF => {
            SLEEP_ALLOWED.store(false, Ordering::Relaxed);
            0
        }
        sleep::ON | sleep::NO_WAKEUP | sleep::NO_CONDITION => {
            SLEEP_ALLOWED.store(true, Ordering::Relaxed);
            0
        }
        sleep::GET_DBG_FLAG => u32::from(SLEEP_ALLOWED.load(Ordering::Relaxed)),
        sleep::GET_COUNT => SLEEPS.load(Ordering::Relaxed),
        sleep::RESET => {
            SLEEPS.store(0, Ordering::Relaxed);
            0
        }
        sleep::SYNC_ULPOSC_CALI => {
            let (mhz, trim) = (argument as u16, (argument >> 16) as u16);
            critical_section::with(|cs| {
                let mut table = CALIBRATION.borrow_ref_mut(cs);
                table.retain(|c| c.mhz != mhz);
                let _ = table.push(Calibration { mhz, trim });
            });
            log!(5, u32::from(mhz), "osc cal {} MHz {:#x}", mhz, trim);
            // The kernel switches the system clock off once it has sent the
            // calibration: move to the oscillator's default point now.
            if u32::from(mhz) == crate::clock::DEFAULT_MHZ {
                crate::clock::set(crate::clock::DEFAULT_MHZ);
            }
            0
        }
        sleep::IPS_GET => 0,
        _ => {
            log!(5, command, "sleep cmd {} arg {:#x}", command, argument);
            0
        }
    };
    ipi::send(ipi::id::SLEEP, &[answer]).await;
}

/// Handle a system message; false if it is not one.
pub async fn handle(message: &Message) -> bool {
    match message.id {
        ipi::id::SLEEP => sleep_control(message).await,
        ipi::id::SET_CLOCK => {
            crate::clock::set(message.words[0]);
        }
        _ => return false,
    }
    true
}
