// robocar: this whole file. tiny_http decoded chunked request bodies with
// `chunked_transfer::Decoder`, which keeps every byte of a chunk-size line until the line
// ends: one client sending a size line without end grew the app's memory until Android
// killed it. This decoder refuses a size line (or a trailer line) over `MAX_LINE` bytes and
// more than `MAX_TRAILERS` trailer lines.

use std::io::{Error as IoError, ErrorKind, Read, Result as IoResult};

/// Longest chunk-size line (hex size and extensions) or trailer line accepted.
const MAX_LINE: usize = 1024;
/// Most trailer lines accepted after the last chunk.
const MAX_TRAILERS: usize = 32;

fn invalid(what: &str) -> IoError {
    IoError::new(ErrorKind::InvalidInput, format!("chunked body: {what}"))
}

/// Reads the body of a `Transfer-Encoding: chunked` request.
pub struct ChunkedReader<R: Read> {
    source: R,
    /// Bytes left in the current chunk.
    remaining: usize,
    /// A chunk's data has ended: its CRLF comes next.
    after_data: bool,
    done: bool,
}

impl<R: Read> ChunkedReader<R> {
    pub fn new(source: R) -> ChunkedReader<R> {
        ChunkedReader { source, remaining: 0, after_data: false, done: false }
    }

    fn byte(&mut self) -> IoResult<u8> {
        let mut b = [0u8];
        loop {
            match self.source.read(&mut b) {
                Ok(0) => return Err(IoError::new(ErrorKind::UnexpectedEof, "chunked body: cut short")),
                Ok(_) => return Ok(b[0]),
                Err(e) if e.kind() == ErrorKind::Interrupted => continue,
                Err(e) => return Err(e),
            }
        }
    }

    /// One line, without its CRLF, of at most `MAX_LINE` bytes.
    fn line(&mut self) -> IoResult<Vec<u8>> {
        let mut line = Vec::new();
        loop {
            match self.byte()? {
                b'\r' => {
                    return match self.byte()? {
                        b'\n' => Ok(line),
                        _ => Err(invalid("CR without LF")),
                    }
                }
                b => {
                    if line.len() >= MAX_LINE {
                        return Err(invalid("line too long"));
                    }
                    line.push(b);
                }
            }
        }
    }
}

impl<R: Read> Read for ChunkedReader<R> {
    fn read(&mut self, buf: &mut [u8]) -> IoResult<usize> {
        if self.done || buf.is_empty() {
            return Ok(0);
        }
        if self.remaining == 0 {
            if self.after_data {
                if !self.line()?.is_empty() {
                    return Err(invalid("data longer than its chunk"));
                }
                self.after_data = false;
            }
            let line = self.line()?;
            let size = line.split(|&b| b == b';').next().unwrap_or_default();
            let size = std::str::from_utf8(size).ok().map(str::trim).filter(|s| !s.is_empty() && s.len() <= 16).and_then(|s| usize::from_str_radix(s, 16).ok()).ok_or_else(|| invalid("bad chunk size"))?;
            if size == 0 {
                for _ in 0..=MAX_TRAILERS {
                    if self.line()?.is_empty() {
                        self.done = true;
                        return Ok(0);
                    }
                }
                return Err(invalid("too many trailers"));
            }
            self.remaining = size;
        }
        let want = buf.len().min(self.remaining);
        let n = self.source.read(&mut buf[..want])?;
        if n == 0 {
            return Err(IoError::new(ErrorKind::UnexpectedEof, "chunked body: cut short"));
        }
        self.remaining -= n;
        self.after_data = self.remaining == 0;
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::ChunkedReader;
    use std::io::{Cursor, Read};

    fn decode(raw: &[u8]) -> std::io::Result<Vec<u8>> {
        let mut out = Vec::new();
        ChunkedReader::new(Cursor::new(raw.to_vec())).read_to_end(&mut out).map(|_| out)
    }

    #[test]
    fn decodes_and_refuses() {
        assert_eq!(decode(b"5\r\nhello\r\n6;x=y\r\n world\r\n0\r\nT: 1\r\n\r\n").unwrap(), b"hello world");
        assert!(decode(b"5\r\nhel").is_err());
        assert!(decode(&[b'f'; 5000]).is_err());
        assert!(decode(b"zz\r\n").is_err());
        assert!(decode(b"5\r\nhelloXX\r\n0\r\n\r\n").is_err());
    }
}
