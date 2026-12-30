//! Pure-Rust Linux `usbdevfs` (`/dev/bus/usb`) USB Bulk transport for the
//! Epson Perfection V600 Photo (`04b8:013a`) — zero `libusb` or SANE dependency.

use std::ffi::c_void;
use std::fs::{self, File, OpenOptions};
use std::io::Read;
use std::os::fd::AsRawFd;
use std::os::raw::{c_int, c_uint, c_ulong};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use esint_v600::usb::UsbTransport;

pub const EPSON_VID: u16 = 0x04B8;
pub const V600_PID: u16 = 0x013A;

/// Linux `usbdevfs` single `USBDEVFS_BULK` ioctl maximum (`MAX_USBFS_BUFFER_SIZE = 16384`).
/// Exact multiple of USB 2.0 HS `wMaxPacketSize` (512 B) so chunking never inserts short packets.
const USBFS_MAX_BULK_CHUNK: usize = 16_384;

const USBDEVFS_BULK: c_ulong = 0xC018_5502;
const USBDEVFS_CLAIMINTERFACE: c_ulong = 0x8004_550F;
const USBDEVFS_RELEASEINTERFACE: c_ulong = 0x8004_5510;
const USBDEVFS_RESET: c_ulong = 0x0000_5514;
const USBDEVFS_CLEAR_HALT: c_ulong = 0x8004_5515;
const USBDEVFS_DISCONNECT_CLAIM: c_ulong = 0x8108_551B;

#[repr(C)]
struct UsbdevfsBulkTransfer {
    ep: c_uint,
    len: c_uint,
    timeout: c_uint,
    data: *mut c_void,
}

#[repr(C)]
struct UsbdevfsDisconnectClaim {
    interface: c_uint,
    flags: c_uint,
    driver: [u8; 256],
}

extern "C" {
    fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
}

/// Discovered USB device entry for an Epson Perfection V600 (`04b8:013a`).
#[derive(Debug, Clone, serde::Serialize)]
pub struct DiscoveredDevice {
    pub bus: u8,
    pub address: u8,
    pub vid: u16,
    pub pid: u16,
    pub dev_path: String,
    pub sysfs_name: String,
    pub manufacturer: String,
    pub product: String,
    pub serial: String,
    pub speed_mbps: String,
    pub accessible: bool,
}

impl DiscoveredDevice {
    pub fn bus_addr(&self) -> String {
        format!("{:03}:{:03}", self.bus, self.address)
    }
}

fn read_trimmed(path: &Path) -> Option<String> {
    fs::read_to_string(path).ok().map(|s| s.trim().to_string())
}

/// Enumerate all connected Epson Perfection V600 (`04b8:013a`) devices via sysfs.
pub fn discover_v600_devices() -> Result<Vec<DiscoveredDevice>, String> {
    let sys_usb = Path::new("/sys/bus/usb/devices");
    let entries = fs::read_dir(sys_usb)
        .map_err(|e| format!("failed to read {}: {}", sys_usb.display(), e))?;

    let mut found = Vec::new();
    for entry in entries.flatten() {
        let p = entry.path();
        let Some(vid_str) = read_trimmed(&p.join("idVendor")) else {
            continue;
        };
        let Some(pid_str) = read_trimmed(&p.join("idProduct")) else {
            continue;
        };
        let Ok(vid) = u16::from_str_radix(&vid_str, 16) else {
            continue;
        };
        let Ok(pid) = u16::from_str_radix(&pid_str, 16) else {
            continue;
        };
        if vid != EPSON_VID || pid != V600_PID {
            continue;
        }
        let Some(bus) = read_trimmed(&p.join("busnum")).and_then(|s| s.parse::<u8>().ok()) else {
            continue;
        };
        let Some(address) = read_trimmed(&p.join("devnum")).and_then(|s| s.parse::<u8>().ok())
        else {
            continue;
        };

        let dev_path = format!("/dev/bus/usb/{:03}/{:03}", bus, address);
        let accessible = OpenOptions::new()
            .read(true)
            .write(true)
            .open(&dev_path)
            .is_ok();

        found.push(DiscoveredDevice {
            bus,
            address,
            vid,
            pid,
            dev_path,
            sysfs_name: entry.file_name().to_string_lossy().to_string(),
            manufacturer: read_trimmed(&p.join("manufacturer")).unwrap_or_default(),
            product: read_trimmed(&p.join("product"))
                .unwrap_or_else(|| "GT-X820 [Perfection V600 Photo]".to_string()),
            serial: read_trimmed(&p.join("serial")).unwrap_or_default(),
            speed_mbps: read_trimmed(&p.join("speed")).unwrap_or_default(),
            accessible,
        });
    }

    found.sort_by_key(|d| (d.bus, d.address));
    Ok(found)
}

/// Select a V600 device by optional `BUS:ADDR` or `/dev/bus/usb/...` selector.
pub fn select_device(selector: Option<&str>) -> Result<DiscoveredDevice, String> {
    let devices = discover_v600_devices()?;
    if devices.is_empty() {
        return Err(
            "no Epson Perfection V600 (04b8:013a) found on USB; check power and cable".to_string(),
        );
    }
    let Some(sel) = selector else {
        return Ok(devices[0].clone());
    };

    // Match either `/dev/bus/usb/BBB/DDD` or `B:A` / `BBB:DDD`
    if sel.starts_with('/') {
        if let Some(d) = devices.iter().find(|d| d.dev_path == sel) {
            return Ok(d.clone());
        }
        return Err(format!("no V600 device at path '{}'", sel));
    }

    if let Some((b_str, a_str)) = sel.split_once(':') {
        let b: u8 = b_str
            .parse()
            .map_err(|_| format!("invalid bus number in device selector '{}'", sel))?;
        let a: u8 = a_str
            .parse()
            .map_err(|_| format!("invalid address in device selector '{}'", sel))?;
        if let Some(d) = devices.iter().find(|d| d.bus == b && d.address == a) {
            return Ok(d.clone());
        }
        return Err(format!(
            "no V600 device found at {:03}:{:03} (connected: {})",
            b,
            a,
            devices
                .iter()
                .map(|d| d.bus_addr())
                .collect::<Vec<_>>()
                .join(", ")
        ));
    }

    Err(format!(
        "invalid --device '{}'; expected BUS:ADDR (e.g. 001:008) or /dev/bus/usb/...",
        sel
    ))
}

/// Parse USB descriptors read from `/dev/bus/usb/BBB/DDD` to find interface 0's
/// Bulk IN and Bulk OUT endpoint addresses.
fn parse_bulk_endpoints(raw: &[u8]) -> (u8, u8) {
    let mut ep_in = 0x81u8;
    let mut ep_out = 0x02u8;
    let mut found_in = false;
    let mut found_out = false;
    let mut in_iface0 = false;

    let mut pos = 0usize;
    while pos + 2 <= raw.len() {
        let len = raw[pos] as usize;
        let dtype = raw[pos + 1];
        if len < 2 || pos + len > raw.len() {
            break;
        }
        if dtype == 0x04 && len >= 9 {
            // Interface descriptor
            let iface_num = raw[pos + 2];
            let alt = raw[pos + 3];
            in_iface0 = iface_num == 0 && alt == 0;
        } else if dtype == 0x05 && len >= 7 && in_iface0 {
            // Endpoint descriptor
            let addr = raw[pos + 2];
            let attrs = raw[pos + 3];
            if (attrs & 0x03) == 0x02 {
                // Bulk endpoint
                if (addr & 0x80) != 0 && !found_in {
                    ep_in = addr;
                    found_in = true;
                } else if (addr & 0x80) == 0 && !found_out {
                    ep_out = addr;
                    found_out = true;
                }
            }
        }
        pos += len;
    }

    (ep_in, ep_out)
}

/// Active Linux `usbdevfs` bulk transport claiming interface 0 of a GT-X820 / V600.
pub struct UsbfsTransport {
    file: File,
    interface: u32,
    ep_in: u8,
    ep_out: u8,
    timeout_ms: u32,
    claimed: bool,
    cancel_flag: Option<Arc<AtomicBool>>,
}

impl UsbfsTransport {
    pub fn open_device(
        dev: &DiscoveredDevice,
        timeout: Duration,
        cancel_flag: Option<Arc<AtomicBool>>,
    ) -> Result<Self, String> {
        let path = PathBuf::from(&dev.dev_path);
        let mut file = OpenOptions::new().read(true).write(true).open(&path).map_err(|e| {
            format!(
                "failed to open {}: {} (hint: ensure your user is in the 'scanner' or 'plugdev' group, or install a udev rule for 04b8:013a)",
                dev.dev_path, e
            )
        })?;

        // Read raw USB descriptors to confirm Bulk IN / Bulk OUT endpoints on interface 0.
        let mut desc = vec![0u8; 4096];
        let n = file.read(&mut desc).unwrap_or(0);
        let (ep_in, ep_out) = parse_bulk_endpoints(&desc[..n]);

        let fd = file.as_raw_fd();
        let interface: u32 = 0;

        // Atomically detach any kernel driver and claim interface 0 (fallback to CLAIMINTERFACE).
        let mut dc = UsbdevfsDisconnectClaim {
            interface,
            flags: 0,
            driver: [0u8; 256],
        };
        let rc = unsafe { ioctl(fd, USBDEVFS_DISCONNECT_CLAIM, &mut dc) };
        if rc < 0 {
            let rc2 = unsafe { ioctl(fd, USBDEVFS_CLAIMINTERFACE, &interface) };
            if rc2 < 0 {
                let err = std::io::Error::last_os_error();
                return Err(format!(
                    "failed to claim USB interface 0 on {}: {} (is another scanner process running?)",
                    dev.dev_path, err
                ));
            }
        }

        let timeout_ms = timeout.as_millis().clamp(1000, u32::MAX as u128) as u32;

        Ok(Self {
            file,
            interface,
            ep_in,
            ep_out,
            timeout_ms,
            claimed: true,
            cancel_flag,
        })
    }

    /// Issue a USB port reset (`USBDEVFS_RESET`) to recover a wedged device.
    pub fn usb_port_reset(&self) -> Result<(), String> {
        let rc = unsafe { ioctl(self.file.as_raw_fd(), USBDEVFS_RESET) };
        if rc < 0 {
            return Err(format!(
                "USBDEVFS_RESET failed: {}",
                std::io::Error::last_os_error()
            ));
        }
        Ok(())
    }

    /// Clear endpoint STALL/HALT (`USBDEVFS_CLEAR_HALT`).
    pub fn clear_halt(&self, ep: u8) -> Result<(), String> {
        let ep_u32 = ep as c_uint;
        let rc = unsafe { ioctl(self.file.as_raw_fd(), USBDEVFS_CLEAR_HALT, &ep_u32) };
        if rc < 0 {
            return Err(format!(
                "USBDEVFS_CLEAR_HALT(0x{:02X}) failed: {}",
                ep,
                std::io::Error::last_os_error()
            ));
        }
        Ok(())
    }

    fn bulk_transfer(&self, ep: u8, ptr: *mut u8, len: usize) -> Result<usize, String> {
        let chunk_len = len.min(USBFS_MAX_BULK_CHUNK);
        let mut xfer = UsbdevfsBulkTransfer {
            ep: ep as c_uint,
            len: chunk_len as c_uint,
            timeout: self.timeout_ms as c_uint,
            data: ptr as *mut c_void,
        };
        loop {
            let rc = unsafe { ioctl(self.file.as_raw_fd(), USBDEVFS_BULK, &mut xfer) };
            if rc >= 0 {
                return Ok(rc as usize);
            }
            let err = std::io::Error::last_os_error();
            match err.raw_os_error() {
                Some(4) => {
                    // EINTR
                    if self
                        .cancel_flag
                        .as_ref()
                        .is_some_and(|f| f.load(Ordering::Relaxed))
                    {
                        return Err("USB transfer interrupted by user".to_string());
                    }
                    continue;
                }
                Some(110) => {
                    // ETIMEDOUT
                    return Err(format!(
                        "USB bulk {} timed out after {}ms (ep 0x{:02X}, {}B)",
                        if (ep & 0x80) != 0 { "IN" } else { "OUT" },
                        self.timeout_ms,
                        ep,
                        chunk_len
                    ));
                }
                Some(32) => {
                    // EPIPE (stall)
                    let _ = self.clear_halt(ep);
                    return Err(format!(
                        "USB endpoint 0x{:02X} stalled (EPIPE; halt cleared)",
                        ep
                    ));
                }
                _ => {
                    return Err(format!(
                        "USB bulk {} failed on ep 0x{:02X}: {}",
                        if (ep & 0x80) != 0 { "IN" } else { "OUT" },
                        ep,
                        err
                    ));
                }
            }
        }
    }
}

impl UsbTransport for UsbfsTransport {
    fn write_bulk(&mut self, data: &[u8]) -> Result<usize, String> {
        if data.is_empty() {
            return Ok(0);
        }
        self.bulk_transfer(self.ep_out, data.as_ptr() as *mut u8, data.len())
    }

    fn read_bulk(&mut self, buf: &mut [u8]) -> Result<usize, String> {
        if buf.is_empty() {
            return Ok(0);
        }
        self.bulk_transfer(self.ep_in, buf.as_mut_ptr(), buf.len())
    }
}

impl Drop for UsbfsTransport {
    fn drop(&mut self) {
        if self.claimed {
            unsafe {
                let _ = ioctl(self.file.as_raw_fd(), USBDEVFS_RELEASEINTERFACE, &self.interface);
            }
            self.claimed = false;
        }
    }
}
