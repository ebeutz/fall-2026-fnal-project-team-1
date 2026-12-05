//! Bytes to and from the VESC over the USB device file that Android hands the app
//! (UsbDeviceConnection.getFileDescriptor): Linux usbfs ioctls, as libusb does it.
//!
//! The kernel's cdc_acm driver did this on the Pi. An app may not open /dev/ttyACM*, so
//! the line settings are class requests sent with USBDEVFS_CONTROL and the data goes over
//! the bulk endpoints with USBDEVFS_BULK.

use super::usb_desc::{self, CdcPorts};
use robocar_core::platform::VescTransport;
use std::io;
use std::os::raw::{c_uint, c_void};
use std::os::unix::io::RawFd;
use std::time::Duration;

/// struct usbdevfs_ctrltransfer (linux/usbdevice_fs.h). On aarch64 (and x86_64): the six
/// fields take 12 bytes, 4 bytes of padding align the pointer, 24 bytes in all.
#[repr(C)]
struct CtrlTransfer {
    request_type: u8,
    request: u8,
    value: u16,
    index: u16,
    length: u16,
    /// ms; 0 waits forever.
    timeout: u32,
    data: *mut c_void,
}

/// struct usbdevfs_bulktransfer: ep, len, timeout (ms; 0 = forever), 4 bytes of padding,
/// the data pointer; 24 bytes.
#[repr(C)]
struct BulkTransfer {
    ep: c_uint,
    len: c_uint,
    timeout: c_uint,
    data: *mut c_void,
}

/// _IOC(dir, type, nr, size) of the generic Linux ioctl encoding (aarch64 uses it):
/// dir in bits 30-31 (1 = write, 2 = read, from the caller's view), size in 16-29,
/// type in 8-15, number in 0-7.
const fn ioc(dir: u32, ty: u8, nr: u8, size: usize) -> u32 {
    dir << 30 | (size as u32) << 16 | (ty as u32) << 8 | nr as u32
}
const IOC_READ_WRITE: u32 = 3;
/// USBDEVFS_CONTROL = _IOWR('U', 0, struct usbdevfs_ctrltransfer) = 0xC0185500.
const USBDEVFS_CONTROL: u32 = ioc(IOC_READ_WRITE, b'U', 0, std::mem::size_of::<CtrlTransfer>());
/// USBDEVFS_BULK = _IOWR('U', 2, struct usbdevfs_bulktransfer) = 0xC0185502.
const USBDEVFS_BULK: u32 = ioc(IOC_READ_WRITE, b'U', 2, std::mem::size_of::<BulkTransfer>());

/// Timeout for writes and control requests.
const WRITE_TIMEOUT_MS: u32 = 1000;

fn ioctl(fd: RawFd, request: u32, arg: *mut c_void) -> io::Result<usize> {
    // SAFETY: `arg` points to the struct `request` names, whose data pointer and length
    // describe a live buffer of the caller's.
    let r = unsafe { libc::ioctl(fd, request as libc::Ioctl, arg) };
    if r < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(r as usize)
    }
}

/// A control transfer to the device; returns the number of bytes transferred.
fn control(fd: RawFd, request_type: u8, request: u8, value: u16, index: u16, data: &mut [u8]) -> io::Result<usize> {
    let mut t = CtrlTransfer {
        request_type,
        request,
        value,
        index,
        length: data.len() as u16,
        timeout: WRITE_TIMEOUT_MS,
        data: if data.is_empty() { std::ptr::null_mut() } else { data.as_mut_ptr().cast() },
    };
    ioctl(fd, USBDEVFS_CONTROL, (&mut t as *mut CtrlTransfer).cast())
}

/// A bulk transfer on endpoint `ep` (bit 7 set: IN, into `data`; else OUT, from it).
fn bulk(fd: RawFd, ep: u8, data: &mut [u8], timeout_ms: u32) -> io::Result<usize> {
    let mut t = BulkTransfer {
        ep: ep as c_uint,
        len: data.len() as c_uint,
        // 0 would mean "wait forever".
        timeout: timeout_ms.max(1),
        data: data.as_mut_ptr().cast(),
    };
    ioctl(fd, USBDEVFS_BULK, (&mut t as *mut BulkTransfer).cast())
}

/// Whether a failed read only means "nothing arrived in time".
fn is_timeout(e: &io::Error) -> bool {
    matches!(e.raw_os_error(), Some(libc::ETIMEDOUT) | Some(libc::EAGAIN) | Some(libc::EINTR))
}

/// The VESC's serial port on an open usbfs file. The file belongs to the Java
/// UsbDeviceConnection (closed with it), this only borrows it.
pub struct UsbSerial {
    fd: RawFd,
    ports: CdcPorts,
    /// Bytes of the last packet not yet handed out.
    pending: Vec<u8>,
    pos: usize,
}

impl UsbSerial {
    /// Set 115200 8N1 and raise DTR and RTS. The VESC ignores the line settings (it is a
    /// virtual port), but some firmwares only send once DTR is up, as a terminal would set
    /// it; a refused request is logged, not fatal.
    pub fn new(fd: RawFd, ports: CdcPorts) -> UsbSerial {
        if let Some(comm) = ports.comm {
            let mut coding = usb_desc::line_coding_8n1(115_200);
            let index = comm as u16;
            if let Err(e) = control(fd, usb_desc::REQUEST_TYPE_CLASS_INTERFACE, usb_desc::SET_LINE_CODING, 0, index, &mut coding) {
                log::warn!("VESC: SET_LINE_CODING refused: {e}");
            }
            if let Err(e) = control(fd, usb_desc::REQUEST_TYPE_CLASS_INTERFACE, usb_desc::SET_CONTROL_LINE_STATE, usb_desc::DTR_RTS, index, &mut []) {
                log::warn!("VESC: SET_CONTROL_LINE_STATE refused: {e}");
            }
        }
        UsbSerial { fd, ports, pending: Vec::new(), pos: 0 }
    }
}

impl VescTransport for UsbSerial {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        let mut rest = data;
        while !rest.is_empty() {
            // usbfs takes at most 16 KiB per transfer by default; VESC packets are small.
            let n = rest.len().min(4096);
            let mut chunk = rest[..n].to_vec();
            match bulk(self.fd, self.ports.ep_out, &mut chunk, WRITE_TIMEOUT_MS) {
                Ok(0) => return Err(io::Error::new(io::ErrorKind::WriteZero, "VESC took no bytes")),
                Ok(w) => rest = &rest[w.min(n)..],
                Err(e) if e.raw_os_error() == Some(libc::EINTR) => {}
                // A timeout here means the VESC stopped reading: reconnect.
                Err(e) => return Err(e),
            }
        }
        Ok(())
    }

    /// Reads ask for exactly one packet (wMaxPacketSize). A bulk read that times out
    /// throws away what it had received so far, and a one-packet read completes as soon
    /// as a packet arrives, so a timeout never loses bytes; asking for less than a packet
    /// would fail with EOVERFLOW when a full one comes.
    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        if self.pos >= self.pending.len() {
            self.pending.resize(self.ports.in_packet as usize, 0);
            self.pos = 0;
            let ms = timeout.as_millis().clamp(1, u32::MAX as u128) as u32;
            match bulk(self.fd, self.ports.ep_in, &mut self.pending, ms) {
                Ok(n) => self.pending.truncate(n),
                Err(e) if is_timeout(&e) => {
                    self.pending.clear();
                    return Ok(0);
                }
                // ENODEV (unplugged), EPROTO / EILSEQ / ESHUTDOWN (link errors),
                // EPIPE (stalled), ...: the link is gone.
                Err(e) => {
                    self.pending.clear();
                    return Err(e);
                }
            }
        }
        let n = (self.pending.len() - self.pos).min(buf.len());
        buf[..n].copy_from_slice(&self.pending[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ioctl_numbers_and_struct_layouts() {
        // Layouts on 64-bit Linux (aarch64 and x86_64 agree).
        assert_eq!(std::mem::size_of::<CtrlTransfer>(), 24);
        assert_eq!(std::mem::size_of::<BulkTransfer>(), 24);
        assert_eq!(std::mem::offset_of!(CtrlTransfer, timeout), 8);
        assert_eq!(std::mem::offset_of!(CtrlTransfer, data), 16);
        assert_eq!(std::mem::offset_of!(BulkTransfer, data), 16);
        assert_eq!(USBDEVFS_CONTROL, 0xC018_5500);
        assert_eq!(USBDEVFS_BULK, 0xC018_5502);
    }

    #[test]
    fn errors_on_a_file_that_is_not_usb() {
        // /dev/null does not know the ioctl: an error, which read reports as a lost link.
        let f = std::fs::File::open("/dev/null").unwrap();
        use std::os::unix::io::AsRawFd;
        let ports = CdcPorts { comm: Some(0), data: 1, ep_in: 0x81, ep_out: 0x01, in_packet: 64 };
        let mut s = UsbSerial::new(f.as_raw_fd(), ports);
        let mut buf = [0u8; 16];
        assert!(s.read(&mut buf, Duration::from_millis(1)).is_err());
        assert!(s.write_all(b"x").is_err());
        assert_eq!(s.read(&mut [], Duration::ZERO).unwrap(), 0);
    }
}
