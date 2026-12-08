//! Bytes to and from the VESC (and the lidar) over the USB device file that Android hands the app
//! (UsbDeviceConnection.getFileDescriptor): Linux usbfs ioctls, as libusb does it.
//!
//! The kernel's cdc_acm driver did this on the Pi. An app may not open /dev/ttyACM*, so
//! the line settings are class requests sent with USBDEVFS_CONTROL and the data goes over
//! the bulk endpoints with USBDEVFS_BULK.

use super::usb_desc::{self, CdcPorts};
use super::usb_serial::{self, Chip};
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

/// One bulk transfer on endpoint `ep`: the bytes moved, or the error. The usbfs file in the
/// app ([`Fd`]); a scripted device in the tests, so that the chunking, the packet buffer and
/// the error handling are checked without a phone.
trait Bulk {
    fn bulk(&mut self, ep: u8, data: &mut [u8], timeout_ms: u32) -> io::Result<usize>;
}

/// The usbfs file of an open UsbDeviceConnection.
struct Fd(RawFd);

impl Bulk for Fd {
    fn bulk(&mut self, ep: u8, data: &mut [u8], timeout_ms: u32) -> io::Result<usize> {
        bulk(self.0, ep, data, timeout_ms)
    }
}

/// Most bytes per OUT transfer. usbfs takes at most 16 KiB per transfer by default
/// (usbfs_memory_mb permitting); VESC packets are small.
const WRITE_CHUNK: usize = 4096;

/// The serial port on top of bulk transfers.
struct Port<B> {
    dev: B,
    ports: CdcPorts,
    /// Bytes of the last packet not yet handed out.
    pending: Vec<u8>,
    pos: usize,
}

impl<B: Bulk> Port<B> {
    fn new(dev: B, ports: CdcPorts) -> Port<B> {
        Port { dev, ports, pending: Vec::new(), pos: 0 }
    }

    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        let mut rest = data;
        while !rest.is_empty() {
            let n = rest.len().min(WRITE_CHUNK);
            let mut chunk = rest[..n].to_vec();
            match self.dev.bulk(self.ports.ep_out, &mut chunk, WRITE_TIMEOUT_MS) {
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
            match self.dev.bulk(self.ports.ep_in, &mut self.pending, ms) {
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

/// A serial port on an open usbfs file: the VESC's, the lidar's. The file belongs to the
/// Java UsbDeviceConnection (closed with it), this only borrows it.
pub struct UsbSerial {
    port: Port<Fd>,
}

/// Send one request of a chip's set-up ([`usb_serial::ControlRequest`]); what an IN request
/// read.
fn send(fd: RawFd, r: &usb_serial::ControlRequest) -> io::Result<Vec<u8>> {
    let mut data = if r.is_in() { vec![0u8; r.length as usize] } else { r.data.clone() };
    let n = control(fd, r.request_type, r.request, r.value, r.index, &mut data)?;
    data.truncate(n);
    Ok(data)
}

impl UsbSerial {
    /// The VESC: set 115200 8N1 and raise DTR and RTS. The VESC ignores the line settings
    /// (it is a virtual port), but some firmwares only send once DTR is up, as a terminal
    /// would set it; a refused request is logged, not fatal.
    pub fn new(fd: RawFd, ports: CdcPorts) -> UsbSerial {
        cdc_line(fd, ports, 115_200, "VESC");
        UsbSerial { port: Port::new(Fd(fd), ports) }
    }

    /// A port behind `chip` at `baud` 8N1 (the lidar's). A CDC-ACM one is set up as the
    /// VESC's; a CP210x or a CH34x that refuses its set-up is an error (it would send
    /// nothing, or garbage at the wrong rate).
    pub fn for_chip(fd: RawFd, ports: CdcPorts, chip: Chip, baud: u32) -> io::Result<UsbSerial> {
        let requests = match chip {
            Chip::CdcAcm => {
                cdc_line(fd, ports, baud, chip.label());
                Vec::new()
            }
            Chip::Cp210x => usb_serial::cp210x_init(ports.data, baud),
            Chip::Ch34x => {
                let version = send(fd, &usb_serial::ch34x_version_request())?;
                let version = version.first().copied().unwrap_or(0);
                log::info!("CH34x: version {version:#04x}");
                usb_serial::ch34x_init(version, baud)
            }
        };
        for r in &requests {
            send(fd, r).map_err(|e| io::Error::new(e.kind(), format!("{} set-up request {:#04x} refused: {e}", chip.label(), r.request)))?;
        }
        Ok(UsbSerial { port: Port::new(Fd(fd), ports) })
    }
}

/// CDC-ACM: the line coding and DTR / RTS up, a refusal logged.
fn cdc_line(fd: RawFd, ports: CdcPorts, baud: u32, who: &str) {
    if let Some(comm) = ports.comm {
        let mut coding = usb_desc::line_coding_8n1(baud);
        let index = comm as u16;
        if let Err(e) = control(fd, usb_desc::REQUEST_TYPE_CLASS_INTERFACE, usb_desc::SET_LINE_CODING, 0, index, &mut coding) {
            log::warn!("{who}: SET_LINE_CODING refused: {e}");
        }
        if let Err(e) = control(fd, usb_desc::REQUEST_TYPE_CLASS_INTERFACE, usb_desc::SET_CONTROL_LINE_STATE, usb_desc::DTR_RTS, index, &mut []) {
            log::warn!("{who}: SET_CONTROL_LINE_STATE refused: {e}");
        }
    }
}

impl VescTransport for UsbSerial {
    fn write_all(&mut self, data: &[u8]) -> io::Result<()> {
        self.port.write_all(data)
    }

    fn read(&mut self, buf: &mut [u8], timeout: Duration) -> io::Result<usize> {
        self.port.read(buf, timeout)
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
        // The lidar's adapters: their set-up is refused, an error (no port).
        for chip in [Chip::Cp210x, Chip::Ch34x] {
            let ports = CdcPorts { comm: None, ..ports };
            assert!(UsbSerial::for_chip(f.as_raw_fd(), ports, chip, 230_400).is_err(), "{chip:?}");
        }
        // CDC-ACM: refusals logged, as for the VESC.
        assert!(UsbSerial::for_chip(f.as_raw_fd(), ports, Chip::CdcAcm, 230_400).is_ok());
    }

    #[test]
    fn every_field_where_the_kernel_has_it() {
        // linux/usbdevice_fs.h on LP64 (aarch64 Android): __u8 bRequestType, __u8 bRequest,
        // __u16 wValue, __u16 wIndex, __u16 wLength, __u32 timeout, void *data.
        use std::mem::{align_of, offset_of, size_of};
        assert_eq!(offset_of!(CtrlTransfer, request_type), 0);
        assert_eq!(offset_of!(CtrlTransfer, request), 1);
        assert_eq!(offset_of!(CtrlTransfer, value), 2);
        assert_eq!(offset_of!(CtrlTransfer, index), 4);
        assert_eq!(offset_of!(CtrlTransfer, length), 6);
        assert_eq!(align_of::<CtrlTransfer>(), 8);
        // unsigned int ep, len, timeout; void *data.
        assert_eq!(offset_of!(BulkTransfer, ep), 0);
        assert_eq!(offset_of!(BulkTransfer, len), 4);
        assert_eq!(offset_of!(BulkTransfer, timeout), 8);
        assert_eq!(size_of::<c_uint>(), 4);
        // The request numbers from the kernel's own _IOWR arithmetic, written out:
        // _IOC_READ|_IOC_WRITE = 3 << 30, size << 16, 'U' << 8, nr.
        assert_eq!(USBDEVFS_CONTROL, (3u32 << 30) | (24 << 16) | (0x55 << 8));
        assert_eq!(USBDEVFS_BULK, (3u32 << 30) | (24 << 16) | (0x55 << 8) | 2);
    }

    #[test]
    fn timeouts_and_errors_are_told_apart() {
        let e = |n| io::Error::from_raw_os_error(n);
        for n in [libc::ETIMEDOUT, libc::EAGAIN, libc::EINTR] {
            assert!(is_timeout(&e(n)), "{n}");
        }
        for n in [libc::ENODEV, libc::EPROTO, libc::EILSEQ, libc::ESHUTDOWN, libc::EPIPE, libc::EOVERFLOW, libc::ENOENT, libc::EACCES, libc::EBADF] {
            assert!(!is_timeout(&e(n)), "{n}");
        }
        assert!(!is_timeout(&io::Error::other("no errno")));
    }

    #[test]
    fn a_pipe_is_not_a_usb_device() {
        // The ioctl on a file that is not usbfs (ENOTTY) is a lost link, not a timeout.
        let mut fds = [0; 2];
        // SAFETY: pipe writes two descriptors into the array, closed below.
        assert_eq!(unsafe { libc::pipe(fds.as_mut_ptr()) }, 0);
        let ports = CdcPorts { comm: None, data: 0, ep_in: 0x81, ep_out: 0x01, in_packet: 64 };
        let mut s = UsbSerial::new(fds[0], ports);
        let err = s.read(&mut [0u8; 8], Duration::from_millis(5)).unwrap_err();
        assert_eq!(err.raw_os_error(), Some(libc::ENOTTY));
        assert_eq!(s.write_all(b"abc").unwrap_err().raw_os_error(), Some(libc::ENOTTY));
        // SAFETY: closing the pipe's own descriptors once (not used after: another test
        // thread may get the numbers back).
        unsafe {
            libc::close(fds[0]);
            libc::close(fds[1]);
        }
    }

    /// What the scripted device does on one transfer.
    enum Step {
        /// An OUT transfer takes this many bytes.
        Took(usize),
        /// An IN transfer delivers these bytes.
        Gives(Vec<u8>),
        Fails(i32),
    }

    #[derive(Default)]
    struct Device {
        script: std::collections::VecDeque<Step>,
        /// (endpoint, bytes asked for or offered, timeout, the OUT data).
        calls: Vec<(u8, usize, u32, Vec<u8>)>,
    }

    impl Bulk for Device {
        fn bulk(&mut self, ep: u8, data: &mut [u8], timeout_ms: u32) -> io::Result<usize> {
            let out = if ep & 0x80 == 0 { data.to_vec() } else { Vec::new() };
            self.calls.push((ep, data.len(), timeout_ms, out));
            match self.script.pop_front() {
                None => Err(io::Error::from_raw_os_error(libc::ETIMEDOUT)),
                Some(Step::Fails(n)) => Err(io::Error::from_raw_os_error(n)),
                Some(Step::Took(n)) => {
                    assert_eq!(ep & 0x80, 0, "a write where the script has a read");
                    Ok(n.min(data.len()))
                }
                Some(Step::Gives(b)) => {
                    assert_ne!(ep & 0x80, 0, "a read where the script has a write");
                    // usbfs: more than was asked for is EOVERFLOW.
                    if b.len() > data.len() {
                        return Err(io::Error::from_raw_os_error(libc::EOVERFLOW));
                    }
                    data[..b.len()].copy_from_slice(&b);
                    Ok(b.len())
                }
            }
        }
    }

    const PORTS: CdcPorts = CdcPorts { comm: Some(0), data: 1, ep_in: 0x81, ep_out: 0x01, in_packet: 64 };

    fn port(steps: Vec<Step>) -> Port<Device> {
        Port::new(Device { script: steps.into(), calls: Vec::new() }, PORTS)
    }

    #[test]
    fn writes_go_out_in_chunks_and_short_writes_are_resent() {
        let data: Vec<u8> = (0..10_000u32).map(|i| i as u8).collect();
        let mut p = port(vec![Step::Took(4096), Step::Took(4096), Step::Took(1808)]);
        p.write_all(&data).unwrap();
        let sizes: Vec<usize> = p.dev.calls.iter().map(|c| c.1).collect();
        assert_eq!(sizes, vec![4096, 4096, 1808]);
        assert!(p.dev.calls.iter().all(|c| c.0 == 0x01 && c.2 == WRITE_TIMEOUT_MS));
        assert_eq!(p.dev.calls.iter().flat_map(|c| c.3.clone()).collect::<Vec<_>>(), data);
        // The device takes 3 of 5 bytes: the rest goes again.
        let mut p = port(vec![Step::Took(3), Step::Took(2)]);
        p.write_all(b"hello").unwrap();
        assert_eq!(p.dev.calls[1].3, b"lo");
        // EINTR is tried again; nothing at all is no write.
        let mut p = port(vec![Step::Fails(libc::EINTR), Step::Took(5)]);
        p.write_all(b"hello").unwrap();
        assert_eq!(p.dev.calls.len(), 2);
        let mut p = port(vec![]);
        p.write_all(b"").unwrap();
        assert!(p.dev.calls.is_empty());
    }

    #[test]
    fn write_failures_end_the_link() {
        let mut p = port(vec![Step::Took(0)]);
        assert_eq!(p.write_all(b"x").unwrap_err().kind(), io::ErrorKind::WriteZero);
        // The VESC stopped reading (timeout), was unplugged (ENODEV), stalled (EPIPE).
        for errno in [libc::ETIMEDOUT, libc::ENODEV, libc::EPIPE, libc::EPROTO] {
            let mut p = port(vec![Step::Fails(errno)]);
            assert_eq!(p.write_all(b"x").unwrap_err().raw_os_error(), Some(errno));
        }
    }

    #[test]
    fn reads_take_one_packet_and_hand_it_out_in_pieces() {
        let packet: Vec<u8> = (1..=64).collect();
        let mut p = port(vec![Step::Gives(packet.clone()), Step::Gives(vec![99])]);
        let mut got = Vec::new();
        let mut buf = [0u8; 10];
        // 64 bytes in pieces of 10: one transfer, asked for exactly one packet.
        while got.len() < 64 {
            let n = p.read(&mut buf, Duration::from_millis(20)).unwrap();
            got.extend_from_slice(&buf[..n]);
        }
        assert_eq!(got, packet);
        assert_eq!(p.dev.calls.len(), 1);
        assert_eq!((p.dev.calls[0].0, p.dev.calls[0].1, p.dev.calls[0].2), (0x81, 64, 20));
        // A short packet (the usual case: a VESC reply of a few bytes).
        assert_eq!(p.read(&mut buf, Duration::from_millis(20)).unwrap(), 1);
        assert_eq!(buf[0], 99);
        // A zero-length packet reads as nothing.
        let mut p = port(vec![Step::Gives(vec![])]);
        assert_eq!(p.read(&mut buf, Duration::from_millis(20)).unwrap(), 0);
        // An empty buffer asks the device for nothing.
        let mut p = port(vec![]);
        assert_eq!(p.read(&mut [], Duration::from_millis(20)).unwrap(), 0);
        assert!(p.dev.calls.is_empty());
    }

    #[test]
    fn read_timeouts_are_nothing_and_errors_lose_the_link() {
        let mut buf = [0u8; 64];
        for errno in [libc::ETIMEDOUT, libc::EAGAIN, libc::EINTR] {
            let mut p = port(vec![Step::Fails(errno)]);
            assert_eq!(p.read(&mut buf, Duration::from_millis(5)).unwrap(), 0, "{errno}");
        }
        // Unplugged: ENODEV now and on every read after (no stale bytes, no hang).
        let mut p = port(vec![Step::Gives(vec![1, 2, 3]), Step::Fails(libc::ENODEV), Step::Fails(libc::ENODEV)]);
        let mut small = [0u8; 2];
        assert_eq!(p.read(&mut small, Duration::from_millis(5)).unwrap(), 2);
        // The rest of the packet that arrived before the unplug is still handed out.
        assert_eq!(p.read(&mut small, Duration::from_millis(5)).unwrap(), 1);
        assert_eq!(small[0], 3);
        assert_eq!(p.read(&mut buf, Duration::from_millis(5)).unwrap_err().raw_os_error(), Some(libc::ENODEV));
        assert_eq!(p.read(&mut buf, Duration::from_millis(5)).unwrap_err().raw_os_error(), Some(libc::ENODEV));
        for errno in [libc::EPROTO, libc::EILSEQ, libc::ESHUTDOWN, libc::EPIPE, libc::EOVERFLOW] {
            let mut p = port(vec![Step::Fails(errno)]);
            assert!(p.read(&mut buf, Duration::from_millis(5)).is_err(), "{errno}");
        }
    }

    #[test]
    fn read_timeout_in_milliseconds() {
        let ms = |d: Duration| {
            let mut p = port(vec![]);
            let _ = p.read(&mut [0u8; 8], d);
            p.dev.calls[0].2
        };
        // 0 would wait forever in usbfs: at least 1 ms.
        assert_eq!(ms(Duration::ZERO), 1);
        assert_eq!(ms(Duration::from_micros(300)), 1);
        assert_eq!(ms(Duration::from_millis(250)), 250);
        assert_eq!(ms(Duration::MAX), u32::MAX);
    }

    #[test]
    fn replug_with_a_bigger_packet() {
        // After a replug the new connection may report another packet size (a high-speed
        // hub): a new port asks for its own size.
        let mut p = Port::new(Device { script: vec![Step::Gives(vec![7; 512])].into(), calls: Vec::new() }, CdcPorts { in_packet: 512, ..PORTS });
        let mut buf = [0u8; 1024];
        assert_eq!(p.read(&mut buf, Duration::from_millis(5)).unwrap(), 512);
        assert_eq!(p.dev.calls[0].1, 512);
    }
}
