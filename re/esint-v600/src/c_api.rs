//! `epkowa_ip_api.h` C ABI exports (`int_init`, `int_fini`, `int_read`, `int_write`,
//! `function_s_0`, `function_s_1`) so `libesint_v600.so` is a drop-in replacement
//! for `libesintA1.so.2.0.1`.

use std::cell::RefCell;
use std::os::raw::{c_double, c_int, c_uchar, c_void};

use crate::esci::EsciInterpreter;
use crate::usb::UsbTransport;

type IoCallback = unsafe extern "C" fn(*mut c_void, usize) -> isize;

struct CallbackTransport {
    read_cb: IoCallback,
    write_cb: IoCallback,
}

impl UsbTransport for CallbackTransport {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        let mut copy = data.to_vec();
        let n = unsafe { (self.write_cb)(copy.as_mut_ptr() as *mut c_void, copy.len()) };
        if n <= 0 {
            Err(format!("write_cb failed (ret={})", n))
        } else {
            Ok(n as usize)
        }
    }

    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        let n = unsafe { (self.read_cb)(buf.as_mut_ptr() as *mut c_void, buf.len()) };
        if n <= 0 {
            Err(format!("read_cb failed (ret={})", n))
        } else {
            Ok(n as usize)
        }
    }
}

thread_local! {
    static INTERPRETER: RefCell<Option<EsciInterpreter>> = const { RefCell::new(None) };
}

fn debug_err(fn_name: &str, err: &str) {
    if std::env::var_os("ESINT_DEBUG").is_some() {
        eprintln!("[esint-v600] {} error: {}", fn_name, err);
    }
}

#[no_mangle]
pub unsafe extern "C" fn int_init(
    _fd: c_int,
    read_cb: IoCallback,
    write_cb: IoCallback,
) -> bool {
    let transport = Box::new(CallbackTransport { read_cb, write_cb });
    match EsciInterpreter::new(transport) {
        Ok(interp) => {
            INTERPRETER.with(|cell| {
                *cell.borrow_mut() = Some(interp);
            });
            true
        }
        Err(e) => {
            debug_err("int_init", &e);
            false
        }
    }
}

#[no_mangle]
pub unsafe extern "C" fn int_fini() {
    INTERPRETER.with(|cell| {
        cell.borrow_mut().take();
    });
}

#[no_mangle]
pub unsafe extern "C" fn int_write(buf: *mut c_void, len: usize) -> c_int {
    if buf.is_null() {
        return 0;
    }
    let slice = std::slice::from_raw_parts(buf as *const u8, len);
    INTERPRETER.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let Some(interp) = borrow.as_mut() else {
            return 0;
        };
        match interp.write(slice) {
            Ok(()) => 1,
            Err(e) => {
                debug_err("int_write", &e);
                0
            }
        }
    })
}

#[no_mangle]
pub unsafe extern "C" fn int_read(buf: *mut c_void, len: usize) -> c_int {
    if buf.is_null() {
        return 0;
    }
    let slice = std::slice::from_raw_parts_mut(buf as *mut u8, len);
    INTERPRETER.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let Some(interp) = borrow.as_mut() else {
            return 0;
        };
        match interp.read(slice) {
            Ok(()) => 1,
            Err(e) => {
                debug_err("int_read", &e);
                0
            }
        }
    })
}

/// Unused horizontal sharpener capability probe (unconditionally returns 0 on V600).
#[no_mangle]
pub unsafe extern "C" fn function_s_0(
    _p1: c_int,
    _p2: c_int,
    _p3: c_int,
    _p4: c_int,
    _p5: *mut c_double,
) -> c_int {
    0
}

/// Unused horizontal sharpener (`SYMBOL_522`), preserved for C ABI completeness.
#[no_mangle]
pub unsafe extern "C" fn function_s_1(
    src: *mut c_uchar,
    dst: *mut c_uchar,
    width: c_int,
    is_color: c_int,
    weights: *mut c_double,
) {
    if src.is_null() || dst.is_null() || weights.is_null() || width <= 0 {
        return;
    }
    let ch = if is_color == 1 { 3usize } else { 1usize };
    let w = width as usize;
    let s = std::slice::from_raw_parts(src, w * ch);
    let d = std::slice::from_raw_parts_mut(dst, w * ch);
    let wt = std::slice::from_raw_parts(weights, w);

    for x in 0..w {
        let k = wt[x];
        if k == 0.0 {
            d[x * ch..(x + 1) * ch].copy_from_slice(&s[x * ch..(x + 1) * ch]);
        } else {
            let xl = if x == 0 { 0 } else { x - 1 };
            let xr = if x + 1 >= w { w - 1 } else { x + 1 };
            for c in 0..ch {
                let cur = s[x * ch + c] as f64;
                let left = s[xl * ch + c] as f64;
                let right = s[xr * ch + c] as f64;
                let v = cur * (k + k + 1.0) - left * k - right * k + 0.5;
                d[x * ch + c] = if v < 0.0 {
                    0
                } else if v > 255.0 {
                    255
                } else {
                    v as i32 as u8
                };
            }
        }
    }
}
