//! Serial port helpers.
//!
//! `serialport` puts the line into raw mode (no echo, no line discipline) as part of
//! opening it and takes an exclusive lock (TIOCEXCL and `flock`), so a second robocar
//! process cannot open a port a driver is using: its `open` fails. Raw mode matters for
//! the LD06: with echo on, the tty sends the lidar's own data back to it and can hang the
//! port (see HARDWARE.md).
//!
//! The lock does not keep every program out. The kernel does not apply TIOCEXCL to a
//! process with CAP_SYS_ADMIN (root in a privileged container, as the nodes run), and
//! `flock` only stops programs that take it too. A driver of another stack that opens the
//! same port succeeds, and so does this one after it; the two then take bytes from each
//! other and both see garbage.

use std::io;
use std::path::Path;
use std::time::Duration;

pub use serialport::SerialPort;

pub fn open(path: &Path, baud: u32, timeout: Duration) -> io::Result<Box<dyn SerialPort>> {
    let path = path.to_string_lossy();
    serialport::new(path.as_ref(), baud)
        .timeout(timeout)
        .data_bits(serialport::DataBits::Eight)
        .parity(serialport::Parity::None)
        .stop_bits(serialport::StopBits::One)
        .flow_control(serialport::FlowControl::None)
        .open()
        .map_err(|e| io::Error::other(format!("{path}: {e}")))
}

/// True for errors that mean "no data yet" rather than "port is gone".
pub fn is_timeout(e: &io::Error) -> bool {
    matches!(e.kind(), io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{Read, Write};

    #[test]
    fn a_port_in_use_cannot_be_opened_again() {
        // `pair` opens the slave side without locking it, as a driver of another stack
        // would: that does not stop `open`.
        let (mut master, slave) = serialport::TTYPort::pair().unwrap();
        let path = std::path::PathBuf::from(slave.name().unwrap());
        let mut first = open(&path, 115_200, Duration::from_millis(500)).unwrap();

        // Without CAP_SYS_ADMIN the kernel refuses (EBUSY); as root the flock fails.
        let Err(error) = open(&path, 115_200, Duration::from_millis(500)) else { panic!("a second open succeeded") };
        let error = error.to_string();
        assert!(error.contains("busy") || error.contains("exclusive lock"), "{error}");

        // The failed attempt did not disturb the port: bytes pass unchanged, including
        // the ones a line discipline would act on (CR, ^C, XON, DEL).
        let sent = [0x02, 0x0d, 0x0a, 0x03, 0x11, 0x7f, 0xff, 0x00];
        master.write_all(&sent).unwrap();
        let mut got = [0u8; 8];
        first.read_exact(&mut got).unwrap();
        assert_eq!(got, sent);

        drop(first);
        open(&path, 115_200, Duration::from_millis(500)).expect("the port is free again after the driver closed it");
    }
}
