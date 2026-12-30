//! Dynamic FFI loader (`dlopen(RTLD_LAZY)`) for `libesintA1.so.2.0.1` or any
//! candidate `.so` rewrite exporting the `epkowa_ip_api.h` C ABI:
//!   - `bool int_init(int fd, io_callback *read, io_callback *write)`
//!   - `void int_fini(void)`
//!   - `int  int_read(void *buf, size_t len)`
//!   - `int  int_write(void *buf, size_t len)`

use std::cell::RefCell;
use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int, c_void};
use std::path::{Path, PathBuf};

use crate::types::{EsciDriver, UsbTransport};

const RTLD_LAZY: c_int = 0x0001;
const RTLD_LOCAL: c_int = 0x0000;

extern "C" {
    fn dlopen(filename: *const c_char, flags: c_int) -> *mut c_void;
    fn dlsym(handle: *mut c_void, symbol: *const c_char) -> *mut c_void;
    fn dlclose(handle: *mut c_void) -> c_int;
    fn dlerror() -> *const c_char;
    fn setenv(name: *const c_char, value: *const c_char, overwrite: c_int) -> c_int;
}

type IoCallback = unsafe extern "C" fn(*mut c_void, usize) -> isize;
type FnIntInit = unsafe extern "C" fn(c_int, IoCallback, IoCallback) -> bool;
type FnIntFini = unsafe extern "C" fn();
type FnIntRead = unsafe extern "C" fn(*mut c_void, usize) -> c_int;
type FnIntWrite = unsafe extern "C" fn(*mut c_void, usize) -> c_int;

struct CallbackContext {
    usb: Box<dyn UsbTransport>,
    last_err: Option<String>,
}

thread_local! {
    static ACTIVE_USB: RefCell<Option<CallbackContext>> = const { RefCell::new(None) };
}

unsafe extern "C" fn usb_read_trampoline(buf: *mut c_void, len: usize) -> isize {
    ACTIVE_USB.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let Some(ctx) = borrow.as_mut() else {
            return 0;
        };
        let slice = std::slice::from_raw_parts_mut(buf as *mut u8, len);
        match ctx.usb.read_bulk(slice) {
            Ok(n) => n as isize,
            Err(e) => {
                ctx.last_err = Some(e);
                0
            }
        }
    })
}

unsafe extern "C" fn usb_write_trampoline(buf: *mut c_void, len: usize) -> isize {
    ACTIVE_USB.with(|cell| {
        let mut borrow = cell.borrow_mut();
        let Some(ctx) = borrow.as_mut() else {
            return 0;
        };
        let slice = std::slice::from_raw_parts(buf as *const u8, len);
        match ctx.usb.write_bulk(slice) {
            Ok(n) => n as isize,
            Err(e) => {
                ctx.last_err = Some(e);
                0
            }
        }
    })
}

fn take_last_usb_error() -> Option<String> {
    ACTIVE_USB.with(|cell| cell.borrow_mut().as_mut().and_then(|c| c.last_err.take()))
}

pub struct BlobDriver {
    label: String,
    fw_dir: PathBuf,
    handle: *mut c_void,
    fn_init: FnIntInit,
    fn_fini: FnIntFini,
    fn_read: FnIntRead,
    fn_write: FnIntWrite,
    initialized: bool,
}

impl BlobDriver {
    pub fn load(so_path: &Path, fw_dir: &Path, label: impl Into<String>) -> Result<Self, String> {
        let c_path = CString::new(so_path.to_string_lossy().as_bytes())
            .map_err(|_| "invalid .so path".to_string())?;
        unsafe {
            let handle = dlopen(c_path.as_ptr(), RTLD_LAZY | RTLD_LOCAL);
            if handle.is_null() {
                let err = dlerror();
                let msg = if err.is_null() {
                    "unknown dlopen error".to_string()
                } else {
                    CStr::from_ptr(err).to_string_lossy().into_owned()
                };
                return Err(format!("dlopen({}) failed: {}", so_path.display(), msg));
            }

            let load_sym = |name: &str| -> Result<*mut c_void, String> {
                let c_name = CString::new(name).unwrap();
                let sym = dlsym(handle, c_name.as_ptr());
                if sym.is_null() {
                    Err(format!("missing symbol '{}' in {}", name, so_path.display()))
                } else {
                    Ok(sym)
                }
            };

            let fn_init: FnIntInit = std::mem::transmute(load_sym("int_init")?);
            let fn_fini: FnIntFini = std::mem::transmute(load_sym("int_fini")?);
            let fn_read: FnIntRead = std::mem::transmute(load_sym("int_read")?);
            let fn_write: FnIntWrite = std::mem::transmute(load_sym("int_write")?);

            Ok(Self {
                label: label.into(),
                fw_dir: fw_dir.to_path_buf(),
                handle,
                fn_init,
                fn_fini,
                fn_read,
                fn_write,
                initialized: false,
            })
        }
    }
}

impl Drop for BlobDriver {
    fn drop(&mut self) {
        if self.initialized {
            let _ = self.fini();
        }
        if !self.handle.is_null() {
            unsafe {
                dlclose(self.handle);
            }
            self.handle = std::ptr::null_mut();
        }
    }
}

impl EsciDriver for BlobDriver {
    fn name(&self) -> &str {
        &self.label
    }

    fn init(&mut self, usb: Box<dyn UsbTransport>) -> Result<(), String> {
        let k = CString::new("ISCAN_FW_DIR").unwrap();
        let v = CString::new(self.fw_dir.to_string_lossy().as_bytes())
            .map_err(|_| "invalid ISCAN_FW_DIR".to_string())?;
        unsafe {
            setenv(k.as_ptr(), v.as_ptr(), 1);
        }

        ACTIVE_USB.with(|cell| {
            let mut b = cell.borrow_mut();
            if b.is_some() {
                return Err("another BlobDriver is already active on this thread".to_string());
            }
            *b = Some(CallbackContext { usb, last_err: None });
            Ok(())
        })?;

        let ok = unsafe { (self.fn_init)(1, usb_read_trampoline, usb_write_trampoline) };
        if !ok {
            let usb_err = take_last_usb_error();
            ACTIVE_USB.with(|cell| {
                cell.borrow_mut().take();
            });
            return Err(format!(
                "{}: int_init() returned false (usb_err={:?})",
                self.label, usb_err
            ));
        }
        self.initialized = true;
        Ok(())
    }

    fn write(&mut self, data: &[u8]) -> Result<(), String> {
        // libesintA1 takes a mutable void* even though it doesn't modify input
        let mut copy = data.to_vec();
        let ret = unsafe { (self.fn_write)(copy.as_mut_ptr() as *mut c_void, copy.len()) };
        if ret == 0 {
            let usb_err = take_last_usb_error();
            return Err(format!(
                "{}: int_write({:02X?}, len={}) returned 0 (usb_err={:?})",
                self.label,
                &data[..data.len().min(8)],
                data.len(),
                usb_err
            ));
        }
        Ok(())
    }

    fn read(&mut self, buf: &mut [u8]) -> Result<(), String> {
        let ret = unsafe { (self.fn_read)(buf.as_mut_ptr() as *mut c_void, buf.len()) };
        if ret == 0 {
            let usb_err = take_last_usb_error();
            return Err(format!(
                "{}: int_read(len={}) returned 0 (usb_err={:?})",
                self.label,
                buf.len(),
                usb_err
            ));
        }
        Ok(())
    }

    fn fini(&mut self) -> Result<Box<dyn UsbTransport>, String> {
        if self.initialized {
            unsafe {
                (self.fn_fini)();
            }
            self.initialized = false;
        }
        let ctx = ACTIVE_USB
            .with(|cell| cell.borrow_mut().take())
            .ok_or_else(|| "no active USB transport in BlobDriver::fini".to_string())?;
        Ok(ctx.usb)
    }
}
