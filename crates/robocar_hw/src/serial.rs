//! Serial port helpers.
//!
//! `serialport` puts the line into raw mode (no echo, no line discipline) as part of
//! opening it and takes an exclusive lock (TIOCEXCL), so a second process cannot open a
//! port a driver is using. Raw mode matters for the LD06: with echo on, the tty sends the
//! lidar's own data back to it and can hang the port (see HARDWARE.md).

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
