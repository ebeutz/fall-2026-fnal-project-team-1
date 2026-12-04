//! Pseudo-terminals standing in for the car's USB serial ports.
//!
//! Every emulated device gets a pty pair. The simulator keeps the master; the slave
//! (`/dev/pts/N`) is what a node opens in place of `/dev/ttyACM0`, with the very calls it
//! makes on a real port (termios, exclusive lock, poll, read, write), so the node's serial
//! code runs unchanged. (pty(7), posix_openpt(3), tty_ioctl(4).)
//!
//! What a pty does not give, and how it is made up for:
//!
//! * no line speed: bytes pass as fast as they are written, so [`SerialLink`] meters a UART
//!   device's output at its baud rate, which also makes packets straddle the node's reads
//!   as they do on the car;
//! * no USB identity: discovery by vendor and product id cannot find a pty, so the paths
//!   are pinned in the configuration, as stable names (`<dir>/vesc`, ...) that are links
//!   to whichever pty currently plays the device;
//! * no plug: [`SerialLink::unplug`] closes the master (the node's read ends as it does
//!   when the cable is pulled) and removes the name; [`SerialLink::plug`] brings the device
//!   back on a new pty under the same name;
//! * a device nobody has open keeps no data on a real port: nothing is written while the
//!   slave is closed, and what a reader left behind is flushed.

use std::collections::VecDeque;
use std::ffi::{CStr, CString, OsStr};
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::os::unix::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

fn cvt(ret: libc::c_int) -> io::Result<libc::c_int> {
    if ret < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(ret)
    }
}

/// One pseudo-terminal: the master end, and the path of the slave a node opens.
#[derive(Debug)]
pub struct Pty {
    master: OwnedFd,
    slave: PathBuf,
}

impl Pty {
    pub fn open() -> io::Result<Pty> {
        // SAFETY: plain libc calls on a descriptor owned here; the name buffer outlives
        // the calls that fill and read it.
        let pty = unsafe {
            let fd = cvt(libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC))?;
            let master = OwnedFd::from_raw_fd(fd);
            cvt(libc::grantpt(fd))?;
            cvt(libc::unlockpt(fd))?;
            let mut name = [0 as libc::c_char; 128];
            let r = libc::ptsname_r(fd, name.as_mut_ptr(), name.len());
            if r != 0 {
                return Err(io::Error::from_raw_os_error(r));
            }
            let slave = PathBuf::from(OsStr::from_bytes(CStr::from_ptr(name.as_ptr()).to_bytes()));
            Pty { master, slave }
        };
        // Opening and closing the slave once puts it into raw mode before any node sees
        // it, and arms the master's hang-up flag, which from then on tells whether
        // somebody has the slave open.
        pty.reset_slave()?;
        Ok(pty)
    }

    pub fn slave_path(&self) -> &Path {
        &self.slave
    }

    fn fd(&self) -> RawFd {
        self.master.as_raw_fd()
    }

    /// Make the slave a clean raw port again after its user has gone: no exclusive lock
    /// left behind, no echo or translation, nothing queued in either direction.
    ///
    /// A killed node cannot give its lock (TIOCEXCL) back, and on a pty the lock then
    /// stays, because the master keeps the terminal alive. Only a process with
    /// CAP_SYS_ADMIN may open a locked terminal: root on a host and in a `--privileged`
    /// container (the car's), but not in a container with docker's default capabilities.
    /// There this fails with EBUSY, and the caller has to replace the pty.
    pub fn reset_slave(&self) -> io::Result<()> {
        let path = CString::new(self.slave.as_os_str().as_bytes())?;
        // SAFETY: libc calls on a descriptor opened and closed here; `tio` is filled by
        // tcgetattr before it is used.
        unsafe {
            let fd = OwnedFd::from_raw_fd(cvt(libc::open(path.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC))?);
            libc::ioctl(fd.as_raw_fd(), libc::TIOCNXCL);
            let mut tio: libc::termios = std::mem::zeroed();
            cvt(libc::tcgetattr(fd.as_raw_fd(), &mut tio))?;
            libc::cfmakeraw(&mut tio);
            tio.c_cflag |= libc::CLOCAL | libc::CREAD;
            cvt(libc::tcsetattr(fd.as_raw_fd(), libc::TCSANOW, &tio))?;
            libc::tcflush(fd.as_raw_fd(), libc::TCIOFLUSH);
        }
        let mut sink = [0u8; 1024];
        while self.read(&mut sink) > 0 {}
        Ok(())
    }

    /// Whether the slave's exclusive lock (TIOCEXCL) is set. Being refused the open with
    /// EBUSY is itself the answer: that is what the lock does to a process without
    /// CAP_SYS_ADMIN (see `reset_slave`).
    pub fn slave_exclusive(&self) -> io::Result<bool> {
        let path = CString::new(self.slave.as_os_str().as_bytes())?;
        // SAFETY: as in `reset_slave`.
        unsafe {
            let fd = match cvt(libc::open(path.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC)) {
                Ok(fd) => OwnedFd::from_raw_fd(fd),
                Err(e) if e.raw_os_error() == Some(libc::EBUSY) => return Ok(true),
                Err(e) => return Err(e),
            };
            let mut excl: libc::c_int = 0;
            cvt(libc::ioctl(fd.as_raw_fd(), libc::TIOCGEXCL, &mut excl))?;
            Ok(excl != 0)
        }
    }

    /// Whether some process has the slave open.
    pub fn slave_open(&self) -> bool {
        let mut p = libc::pollfd { fd: self.fd(), events: 0, revents: 0 };
        // SAFETY: one valid pollfd.
        let r = unsafe { libc::poll(&mut p, 1, 0) };
        r >= 0 && p.revents & libc::POLLHUP == 0
    }

    /// Bytes the slave's user has written; 0 when there are none.
    pub fn read(&self, buf: &mut [u8]) -> usize {
        // SAFETY: the buffer is valid for its length.
        let n = unsafe { libc::read(self.fd(), buf.as_mut_ptr().cast(), buf.len()) };
        // No data (EAGAIN) and no slave (EIO) both mean nothing was said.
        n.max(0) as usize
    }

    /// Hand bytes to the slave's user. Returns how many the kernel took (it stops taking
    /// them when the reader has left tens of kilobytes unread).
    pub fn write(&self, data: &[u8]) -> usize {
        let mut done = 0;
        while done < data.len() {
            // SAFETY: the slice is valid for its length.
            let n = unsafe { libc::write(self.fd(), data[done..].as_ptr().cast(), data.len() - done) };
            if n <= 0 {
                break;
            }
            done += n as usize;
        }
        done
    }

    /// Wait until the slave's user has written something, or for `timeout`.
    pub fn wait_readable(&self, timeout: Duration) -> bool {
        let start = Instant::now();
        let mut p = libc::pollfd { fd: self.fd(), events: libc::POLLIN, revents: 0 };
        // SAFETY: one valid pollfd.
        let r = unsafe { libc::poll(&mut p, 1, timeout.as_millis().min(i32::MAX as u128) as i32) };
        if r > 0 && p.revents & libc::POLLIN != 0 {
            return true;
        }
        // With the slave closed poll returns at once (hang-up): still wait.
        std::thread::sleep(timeout.saturating_sub(start.elapsed()));
        false
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct LinkStats {
    /// Bytes delivered to the node, and bytes the device sent that nobody received (port
    /// not open, unplugged, or the reader far behind).
    pub sent: u64,
    pub dropped: u64,
    /// Bytes received from the node.
    pub received: u64,
    /// Times a node opened the port.
    pub opens: u64,
}

/// One of the car's serial devices as the nodes find it: a stable name in a directory,
/// pointing at the pty that currently plays the device.
#[derive(Debug)]
pub struct SerialLink {
    pub role: String,
    name: PathBuf,
    pty: Option<Pty>,
    /// Bytes per second on the wire for a UART device (baud / 10: start bit, eight data
    /// bits, stop bit); None for a native USB device, which has no line speed.
    byte_rate: Option<f64>,
    /// Most bytes handed over at once.
    chunk: usize,
    backlog: VecDeque<u8>,
    carry: f64,
    had_reader: bool,
    pub stats: LinkStats,
}

/// A full-speed USB packet: what a CDC device hands over in one piece.
pub const USB_PACKET: usize = 64;

impl SerialLink {
    /// Create the device `dir/role`. `baud`: the UART speed of a device behind a USB
    /// serial adapter (lidar, GNSS), or None for a USB device (the VESC), whose replies
    /// arrive a USB packet at a time.
    pub fn create(dir: &Path, role: &str, baud: Option<u32>) -> io::Result<SerialLink> {
        std::fs::create_dir_all(dir)?;
        let mut link = SerialLink {
            role: role.to_string(),
            name: dir.join(role),
            pty: None,
            byte_rate: baud.map(|b| b as f64 / 10.0),
            chunk: if baud.is_some() { usize::MAX } else { USB_PACKET },
            backlog: VecDeque::new(),
            carry: 0.0,
            had_reader: false,
            stats: LinkStats::default(),
        };
        link.plug()?;
        Ok(link)
    }

    /// The name the node is given (a link to the pty).
    pub fn path(&self) -> &Path {
        &self.name
    }

    /// The pty behind the name, while plugged in.
    pub fn device(&self) -> Option<&Path> {
        self.pty.as_ref().map(|p| p.slave_path())
    }

    pub fn plugged(&self) -> bool {
        self.pty.is_some()
    }

    /// Plug the device in (again): a new pty under the same name.
    pub fn plug(&mut self) -> io::Result<()> {
        let pty = Pty::open()?;
        // Swap the name over in one step so that it never points nowhere.
        let tmp = self.name.with_extension("new");
        let _ = std::fs::remove_file(&tmp);
        std::os::unix::fs::symlink(pty.slave_path(), &tmp)?;
        std::fs::rename(&tmp, &self.name)?;
        self.pty = Some(pty);
        self.had_reader = false;
        self.backlog.clear();
        Ok(())
    }

    /// Pull the cable: the node's port dies and the name disappears.
    pub fn unplug(&mut self) {
        let _ = std::fs::remove_file(&self.name);
        self.pty = None;
        self.had_reader = false;
        self.stats.dropped += self.backlog.len() as u64;
        self.backlog.clear();
    }

    /// Whether a node has the port open.
    pub fn has_reader(&self) -> bool {
        self.pty.as_ref().is_some_and(|p| p.slave_open())
    }

    /// Queue bytes the device sends.
    pub fn send(&mut self, data: &[u8]) {
        self.backlog.extend(data);
    }

    /// Move queued bytes to the node: as many as the line carries in `dt` seconds.
    pub fn pump(&mut self, dt: f64) {
        let Some(pty) = &self.pty else {
            self.stats.dropped += self.backlog.len() as u64;
            self.backlog.clear();
            return;
        };
        if !pty.slave_open() {
            if self.had_reader {
                // The node closed the port (or died). Leave it clean for the next one;
                // if that fails (no right to open a slave still locked), replace it.
                self.had_reader = false;
                if pty.reset_slave().is_err() {
                    let _ = self.plug();
                }
            }
            self.stats.dropped += self.backlog.len() as u64;
            self.backlog.clear();
            self.carry = 0.0;
            return;
        }
        if !self.had_reader {
            self.had_reader = true;
            self.stats.opens += 1;
        }
        let budget = match self.byte_rate {
            Some(rate) => {
                // Idle time is not saved up: only the fraction of a byte is carried.
                let b = rate * dt + self.carry;
                self.carry = b.fract();
                b as usize
            }
            None => usize::MAX,
        };
        let n = budget.min(self.chunk).min(self.backlog.len());
        if n == 0 {
            return;
        }
        let out: Vec<u8> = self.backlog.drain(..n).collect();
        let sent = pty.write(&out);
        self.stats.sent += sent as u64;
        // What the kernel would not take is lost, as in an adapter whose buffer is full.
        self.stats.dropped += (n - sent) as u64;
    }

    /// Bytes the node has written since the last call.
    pub fn receive(&mut self) -> Vec<u8> {
        let mut out = Vec::new();
        if let Some(pty) = &self.pty {
            let mut buf = [0u8; 1024];
            loop {
                let n = pty.read(&mut buf);
                if n == 0 {
                    break;
                }
                out.extend_from_slice(&buf[..n]);
            }
        }
        self.stats.received += out.len() as u64;
        out
    }

    /// Wait for the node to write, or for `timeout`.
    pub fn wait_readable(&self, timeout: Duration) -> bool {
        match &self.pty {
            Some(pty) => pty.wait_readable(timeout),
            None => {
                std::thread::sleep(timeout);
                false
            }
        }
    }
}

impl Drop for SerialLink {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.name);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::v2;
    use crate::ld06::{Ld06, Ld06Config, PACKET_LEN};
    use crate::rng::Rng;
    use crate::vesc::{Vesc, VescConfig};
    use crate::world::{wall, World};
    use robocar_hw::serial;
    use std::io::{Read, Write};

    /// Read what is there, as a node's loop does; a timeout means nothing.
    fn read_some(port: &mut dyn serial::SerialPort, buf: &mut [u8]) -> usize {
        match port.read(buf) {
            Ok(n) => n,
            Err(e) if serial::is_timeout(&e) => 0,
            Err(e) => panic!("read: {e}"),
        }
    }

    /// The repo's VESC driver code talks to the emulator through a pty opened exactly as
    /// `robocar-vesc` opens `/dev/ttyACM0`.
    #[test]
    fn the_vesc_answers_through_a_port_opened_like_the_node_does() {
        let dir = tempfile::tempdir().unwrap();
        let mut link = SerialLink::create(dir.path(), "vesc", None).unwrap();
        assert!(link.path().exists() && !link.has_reader());
        assert!(link.device().unwrap().starts_with("/dev/pts"));
        let mut port = serial::open(link.path(), 115_200, Duration::from_millis(2)).expect("a pty opens like a serial port");
        link.pump(0.001);
        assert!(link.has_reader());
        assert_eq!(link.stats.opens, 1);

        let mut vesc = Vesc::new(VescConfig::default());
        port.write_all(&robocar_hw::vesc::Command::FwVersion.frame()).unwrap();
        port.write_all(&robocar_hw::vesc::Command::GetValues.frame()).unwrap();
        port.write_all(&robocar_hw::vesc::Command::SetRpm(3000.0).frame()).unwrap();
        port.flush().unwrap();
        let said = link.receive();
        assert_eq!(said.len(), 6 + 6 + 10);
        let replies = vesc.feed(0.0, &said);
        link.send(&replies);

        // The replies come a USB packet at a time, so they are split across reads.
        let mut dec = robocar_hw::vesc::Decoder::default();
        let (mut packets, mut reads) = (Vec::new(), Vec::new());
        let mut buf = [0u8; 512];
        for _ in 0..10 {
            link.pump(0.001);
            let n = read_some(port.as_mut(), &mut buf);
            if n > 0 {
                reads.push(n);
                packets.extend(dec.push(&buf[..n]));
            }
        }
        assert_eq!(reads.iter().sum::<usize>(), replies.len());
        assert!(reads.iter().all(|&n| n <= USB_PACKET) && reads.len() >= 2, "{reads:?}");
        assert_eq!(packets.len(), 2);
        let fw = robocar_hw::vesc::FwVersion::parse(&packets[0]).unwrap();
        assert_eq!((fw.major, fw.minor), (6, 5));
        assert!(robocar_hw::vesc::Values::parse(&packets[1]).is_some());
        let log = vesc.take_log();
        assert_eq!(log.iter().map(|r| r.command).collect::<Vec<_>>(), [crate::vesc::Command::FwVersion, crate::vesc::Command::GetValues, crate::vesc::Command::SetRpm(3000.0)]);
        assert_eq!((link.stats.sent, link.stats.received, link.stats.dropped), (replies.len() as u64, 22, 0));
    }

    /// The lidar's bytes arrive at 230400 baud: 23 bytes a millisecond, so its 47-byte
    /// packets never arrive whole, and the repo's framer has to put them together.
    #[test]
    fn a_uart_device_is_paced_and_its_packets_straddle_reads() {
        let dir = tempfile::tempdir().unwrap();
        let mut link = SerialLink::create(dir.path(), "lidar", Some(230_400)).unwrap();
        let mut port = serial::open(link.path(), 230_400, Duration::from_millis(200)).unwrap();
        link.pump(0.001);

        let world = World { walls: vec![wall("w", v2(3.0, -5.0), v2(3.0, 5.0))], ..Default::default() };
        let mut lidar = Ld06::new(Ld06Config { spin_up_s: 0.0, ..Default::default() }, Rng::new(1));
        let mut framer = robocar_hw::ld06::Framer::default();
        let mut buf = [0u8; 2048];
        let (mut produced, mut read_sizes, mut packets) = (0usize, Vec::new(), 0usize);
        // 200 ms of simulated time in 1 ms steps, the node reading after each.
        for k in 0..200 {
            let bytes = lidar.step(&world, k as f64 * 0.001, 0.001, v2(0.0, 0.0), 0.0);
            produced += bytes.len();
            link.send(&bytes);
            link.pump(0.001);
            // Everything written is readable at once on a pty, so one read drains it.
            let n = read_some(port.as_mut(), &mut buf);
            if n > 0 {
                read_sizes.push(n);
                packets += framer.push(&buf[..n]).len();
            }
        }
        // 4500 points a second in packets of 12: 75 packets in 0.2 s.
        assert!((74..=76).contains(&(produced / PACKET_LEN)), "{produced}");
        // The line carries 23.04 bytes a millisecond: no read brings more than that (plus
        // the carried fraction), so every packet is split over three reads.
        assert!(read_sizes.iter().all(|&n| n <= 24), "{:?}", read_sizes.iter().max());
        let delivered: usize = read_sizes.iter().sum();
        assert_eq!(delivered as u64, link.stats.sent);
        assert!(produced - delivered < 2 * PACKET_LEN, "at most a packet or two in transit: {produced} produced, {delivered} delivered");
        assert_eq!(packets, delivered / PACKET_LEN, "every packet delivered in full is decoded");
        assert_eq!(framer.crc_errors, 0);
        assert_eq!(link.stats.dropped, 0);
    }

    #[test]
    fn nothing_piles_up_while_no_node_has_the_port_open() {
        let dir = tempfile::tempdir().unwrap();
        let mut link = SerialLink::create(dir.path(), "gps", Some(460_800)).unwrap();
        for _ in 0..500 {
            link.send(b"$GNRMC,stale*00\r\n");
            link.pump(0.001);
        }
        assert_eq!((link.stats.sent, link.stats.dropped), (0, 500 * 17));
        let mut port = serial::open(link.path(), 460_800, Duration::from_millis(20)).unwrap();
        let mut buf = [0u8; 4096];
        assert_eq!(read_some(port.as_mut(), &mut buf), 0, "old data was kept");
        link.send(b"$GNRMC,fresh*00\r\n");
        link.pump(0.001);
        let n = read_some(port.as_mut(), &mut buf);
        assert_eq!(&buf[..n], b"$GNRMC,fresh*00\r\n");
    }

    #[test]
    fn pulling_the_cable_ends_the_nodes_port_and_plugging_in_brings_a_new_one() {
        let dir = tempfile::tempdir().unwrap();
        let mut link = SerialLink::create(dir.path(), "lidar", Some(230_400)).unwrap();
        let first = link.device().unwrap().to_path_buf();
        let mut port = serial::open(link.path(), 230_400, Duration::from_millis(200)).unwrap();
        link.pump(0.001);
        link.send(&[0x54; 20]);
        link.pump(0.001);
        let mut buf = [0u8; 256];
        assert_eq!(read_some(port.as_mut(), &mut buf), 20);

        link.unplug();
        assert!(!link.path().exists() && !link.plugged() && !link.has_reader());
        // The node's read ends at once (not after its 200 ms timeout) with end-of-file or
        // an error: both make the repo's nodes drop the port and look for the device again.
        let t = Instant::now();
        match port.read(&mut buf) {
            Ok(0) => {}
            Ok(n) => panic!("{n} bytes from an unplugged device"),
            Err(e) => assert!(!serial::is_timeout(&e), "{e:?} reads as 'no data yet'"),
        }
        assert!(t.elapsed() < Duration::from_millis(150));
        // Writing fails as well.
        assert!(port.write_all(&[0u8; 8]).and_then(|_| port.flush()).is_err());
        link.send(&[1, 2, 3]);
        link.pump(0.001);
        assert_eq!(link.stats.dropped, 3);

        // Plugged in again while the node still holds the dead port: the device comes
        // back under another number (as ttyUSB0 comes back as ttyUSB1), which is why the
        // nodes are given the stable name.
        link.plug().unwrap();
        assert!(link.path().exists());
        assert_ne!(link.device().unwrap(), first, "a new pty");
        drop(port);
        let mut port = serial::open(link.path(), 230_400, Duration::from_millis(200)).unwrap();
        link.pump(0.001);
        link.send(&[0x54; 20]);
        link.pump(0.001);
        assert_eq!(read_some(port.as_mut(), &mut buf), 20);
        assert_eq!(link.stats.opens, 2);
    }

    /// `serialport` takes the exclusive lock when it opens a port. On a pty the lock
    /// would stay after the node has gone; the link has to clear it, and what the node
    /// left unread, so that a restarted node finds a clean port under the same name.
    #[test]
    fn a_node_can_close_the_port_and_open_it_again() {
        let dir = tempfile::tempdir().unwrap();
        let mut link = SerialLink::create(dir.path(), "vesc", None).unwrap();
        let device = link.device().unwrap().to_path_buf();
        let mut port = serial::open(link.path(), 115_200, Duration::from_millis(2)).unwrap();
        link.pump(0.001);
        link.send(b"left unread");
        link.pump(0.001);
        port.write_all(b"half a comma").unwrap();
        drop(port);
        assert!(!link.has_reader());
        // `serialport` gives the lock back when a port is dropped; a node that is killed
        // does not get to. Take it and go without a word, as a killed node does:
        {
            let path = CString::new(device.as_os_str().as_bytes()).unwrap();
            // SAFETY: a descriptor opened and closed here.
            unsafe {
                let fd = OwnedFd::from_raw_fd(libc::open(path.as_ptr(), libc::O_RDWR | libc::O_NOCTTY));
                assert_eq!(libc::ioctl(fd.as_raw_fd(), libc::TIOCEXCL), 0);
            }
        }
        assert!(link.pty.as_ref().unwrap().slave_exclusive().unwrap(), "the kernel keeps the lock while the master lives");
        // Whether this process may open a locked terminal (CAP_SYS_ADMIN: root on a host,
        // any process in the car's privileged container) or not (docker's default).
        let path = CString::new(device.as_os_str().as_bytes()).unwrap();
        // SAFETY: a descriptor opened and closed here.
        let may_open_locked = unsafe {
            let fd = libc::open(path.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK);
            fd >= 0 && libc::close(fd) == 0
        };
        link.pump(0.001);
        // With that right: the same pty with the lock taken off. Without it: a new pty
        // under the same name. Either way the next node finds an unlocked port with
        // nothing left from the last session in either direction.
        assert_eq!(link.device().unwrap() == device, may_open_locked);
        assert_eq!(std::fs::read_link(link.path()).unwrap(), link.device().unwrap());
        assert!(!link.pty.as_ref().unwrap().slave_exclusive().unwrap());
        assert!(link.receive().is_empty());
        let mut port = serial::open(link.path(), 115_200, Duration::from_millis(2)).unwrap();
        let mut buf = [0u8; 64];
        assert_eq!(read_some(port.as_mut(), &mut buf), 0);
        link.pump(0.001);
        assert_eq!(link.stats.opens, 2);
        port.write_all(b"nd").unwrap();
        port.flush().unwrap();
        assert_eq!(link.receive(), b"nd");
    }

    #[test]
    fn the_pty_tells_whether_it_is_open_and_waits_for_data() {
        let pty = Pty::open().unwrap();
        assert!(!pty.slave_open());
        let t = Instant::now();
        assert!(!pty.wait_readable(Duration::from_millis(30)));
        assert!(t.elapsed() >= Duration::from_millis(30), "it must not spin while the port is closed");
        let mut port = serial::open(pty.slave_path(), 115_200, Duration::from_millis(2)).unwrap();
        assert!(pty.slave_open());
        assert!(pty.slave_exclusive().unwrap(), "serialport locks the port");
        // Bytes pass unchanged in both directions: no echo, no newline translation.
        let all: Vec<u8> = (0..=255).collect();
        port.write_all(&all).unwrap();
        port.flush().unwrap();
        assert!(pty.wait_readable(Duration::from_millis(500)));
        let mut buf = [0u8; 512];
        let n = pty.read(&mut buf);
        assert_eq!(&buf[..n], &all[..]);
        assert_eq!(pty.write(&all), 256);
        let mut got = Vec::new();
        while got.len() < 256 {
            let n = read_some(port.as_mut(), &mut buf);
            assert!(n > 0, "only {} of 256 bytes arrived", got.len());
            got.extend_from_slice(&buf[..n]);
        }
        assert_eq!(got, all);
        assert_eq!(pty.read(&mut buf), 0, "nothing is echoed back");
        drop(port);
        assert!(!pty.slave_open());
    }
}
