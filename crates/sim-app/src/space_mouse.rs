//! A 3D mouse (3Dconnexion's SpaceMouse and its kin): its cap moves and turns the machine in the view. Read from Windows
//! itself, which hands on what such a device reports, without its maker's driver or a library. On Linux and macOS the
//! device can be read only as an administrator or through the maker's driver, so there it does nothing.
//!
//! The reports and the directions are those the open drivers (spacenavd) know: X to the right, Y towards the hand, Z down,
//! turns right-handed about them. Not tried on a device.

use crate::orbit::Push;
use bevy::math::vec2;
use std::sync::atomic::{AtomicI16, Ordering::Relaxed};

/// Where the cap is held: three ways and three turns, as the device last told.
static HELD: [AtomicI16; 6] = [const { AtomicI16::new(0) }; 6];

/// A cap pushed as far as it goes reports this.
const FULL: f32 = 350.0;
/// What a hand resting on the cap reports of it is none of its doing.
const RESTS: f32 = 0.05;

/// What the cap asks for now.
pub fn push() -> Push {
    asked(std::array::from_fn(|i| HELD[i].load(Relaxed)))
}

/// The machine goes with the cap: pushed right or down it moves so, drawn to the hand it comes nearer, twisted or tilted it
/// turns with it. The tilt to the side is left out: the view's horizon stays level.
fn asked(held: [i16; 6]) -> Push {
    let [x, y, z, tilt, _, twist] = held.map(|v| {
        let share = (f32::from(v) / FULL).clamp(-1.0, 1.0);
        if share.abs() < RESTS { 0.0 } else { share }
    });
    Push { pan: vec2(x, z), turn: vec2(twist, tilt), near: y }
}

/// Takes in a report: number 1 has the three ways, and with newer devices the three turns behind them; number 2 has the
/// turns of the older ones. Others are the buttons and the battery.
#[cfg(any(windows, test))]
fn take(report: &[u8], held: &[AtomicI16; 6]) {
    let first = match report.first() {
        Some(1) => 0,
        Some(2) => 3,
        _ => return,
    };
    for (value, bytes) in held[first..].iter().zip(report[1..].as_chunks::<2>().0) {
        value.store(i16::from_le_bytes(*bytes), Relaxed);
    }
}

#[cfg(not(windows))]
pub fn listen() {}

/// Starts listening to such devices, for as long as the app runs, on a thread that otherwise sleeps.
#[cfg(windows)]
pub fn listen() {
    let _ = std::thread::Builder::new().name("3D mouse".into()).spawn(system::listen);
}

#[cfg(windows)]
mod system {
    use std::ffi::c_void;

    #[repr(C)]
    struct Device {
        page: u16,
        usage: u16,
        flags: u32,
        target: *mut c_void,
    }

    #[repr(C)]
    struct Header {
        kind: u32,
        size: u32,
        device: *mut c_void,
        wide: usize,
    }

    #[repr(C)]
    struct Message {
        window: *mut c_void,
        number: u32,
        wide: usize,
        long: isize,
        time: u32,
        at: [i32; 2],
    }

    #[link(name = "user32")]
    unsafe extern "system" {
        fn CreateWindowExW(
            style_ex: u32,
            class: *const u16,
            name: *const u16,
            style: u32,
            x: i32,
            y: i32,
            width: i32,
            height: i32,
            parent: *mut c_void,
            menu: *mut c_void,
            instance: *mut c_void,
            param: *mut c_void,
        ) -> *mut c_void;
        fn RegisterRawInputDevices(devices: *const Device, count: u32, size: u32) -> i32;
        fn GetRawInputData(input: isize, command: u32, data: *mut c_void, size: *mut u32, header: u32) -> u32;
        fn GetRawInputDeviceInfoW(device: *mut c_void, command: u32, data: *mut c_void, size: *mut u32) -> u32;
        fn GetMessageW(message: *mut Message, window: *mut c_void, first: u32, last: u32) -> i32;
        fn DispatchMessageW(message: *const Message) -> isize;
    }

    const WM_INPUT: u32 = 0xFF;
    const RID_INPUT: u32 = 0x1000_0003;
    const RIDI_DEVICEINFO: u32 = 0x2000_000b;
    const RIDEV_INPUTSINK: u32 = 0x100;
    const RIM_TYPEHID: u32 = 2;
    /// 3Dconnexion's own number, and Logitech's, whose name the older devices have.
    const MAKERS: [u32; 2] = [0x256f, 0x046d];

    pub fn listen() {
        let class: Vec<u16> = "STATIC\0".encode_utf16().collect();
        let size = |of: usize| of as u32;
        // SAFETY: the window is a message-only one (parent HWND_MESSAGE, -3), never seen, and this thread's own; every
        // pointer is to a value alive for the call, with its size told; the buffer is aligned for the header.
        unsafe {
            let null = std::ptr::null_mut::<c_void>;
            let target =
                CreateWindowExW(0, class.as_ptr(), class.as_ptr(), 0, 0, 0, 0, 0, -3isize as _, null(), null(), null());
            // Usage 8 of page 1 is a "multi-axis controller". Told of it with another window in front too, which the view
            // then leaves alone (`orbit_camera`): a window that is never in front would hear nothing.
            let device = Device { page: 1, usage: 8, flags: RIDEV_INPUTSINK, target };
            if target.is_null() || RegisterRawInputDevices(&device, 1, size(size_of::<Device>())) == 0 {
                return;
            }
            let mut message: Message = std::mem::zeroed();
            while GetMessageW(&mut message, null(), 0, 0) > 0 {
                if message.number == WM_INPUT {
                    let mut buffer = [0u64; 64];
                    let mut room = size(size_of_val(&buffer));
                    let head = size_of::<Header>();
                    let got =
                        GetRawInputData(message.long, RID_INPUT, buffer.as_mut_ptr().cast(), &mut room, size(head));
                    if got != u32::MAX && got as usize >= head + 8 {
                        read(std::slice::from_raw_parts(buffer.as_ptr().cast(), got as usize), head);
                    }
                }
                DispatchMessageW(&message);
            }
        }
    }

    /// The reports in what Windows handed on: a header, the size and count of them, and they themselves.
    fn read(input: &[u8], head: usize) {
        // SAFETY: `input` starts with a header (`listen` checked its length), read without asking for its alignment.
        let header: Header = unsafe { std::ptr::read_unaligned(input.as_ptr().cast()) };
        if header.kind != RIM_TYPEHID || !known(header.device) {
            return;
        }
        let number = |at: usize| u32::from_le_bytes(std::array::from_fn(|i| input[head + at + i])) as usize;
        let (each, count) = (number(0), number(4));
        for report in input[head + 8..].chunks_exact(each.max(1)).take(count) {
            super::take(report, &super::HELD);
        }
    }

    fn known(device: *mut c_void) -> bool {
        // RID_DEVICE_INFO: its size, the kind, and for a HID the maker, the product and more, 32 bytes together.
        let mut info = [32u32, 0, 0, 0, 0, 0, 0, 0];
        let mut size = 32;
        // SAFETY: as long as Windows says the structure is, and as it is told.
        let got = unsafe { GetRawInputDeviceInfoW(device, RIDI_DEVICEINFO, info.as_mut_ptr().cast(), &mut size) };
        got != u32::MAX && MAKERS.contains(&info[2])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// By hand: 350 is 0x015E and -175 is 0xFF51. An older device tells the ways and the turns apart, a newer one all six at
    /// once; what is neither, and a report cut short, changes nothing it does not have.
    #[test]
    fn a_report_becomes_what_the_cap_asks_for() {
        let held: [AtomicI16; 6] = Default::default();
        let now = || asked(std::array::from_fn(|i| held[i].load(Relaxed)));
        take(&[1, 0x5E, 0x01, 0x51, 0xFF, 0, 0], &held);
        assert_eq!(now(), Push { pan: vec2(1.0, 0.0), near: -0.5, ..Default::default() });
        take(&[2, 0, 0, 0, 0, 0x51, 0xFF], &held);
        assert_eq!(now(), Push { pan: vec2(1.0, 0.0), near: -0.5, turn: vec2(-0.5, 0.0) });
        take(&[3, 0xFF, 0xFF], &held);
        take(&[], &held);
        assert_eq!(now().turn, vec2(-0.5, 0.0));
        take(&[1, 0, 0, 0, 0, 0x5E, 0x01, 0x5E, 0x01, 0, 0, 0x10, 0], &held);
        // 16 of 350 is a hand at rest.
        assert_eq!(now(), Push { pan: vec2(0.0, 1.0), near: 0.0, turn: vec2(0.0, 1.0) });
    }
}
