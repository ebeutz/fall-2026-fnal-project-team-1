# tiny_http 0.12.0, patched for robocar

This is tiny_http 0.12.0 as published on crates.io (checksum
`389915df6413a2e74fb181895f933386023c71110878cd0825588928e64cdc82`, upstream commit
212b1c45852fef2093dc1374875a9393c55eb4b9; licence: MIT or Apache-2.0, see LICENSE-MIT and
LICENSE-APACHE; it keeps that licence). The changes below are, like the rest of the
repository, under the WTFPL (the root `LICENSE`). The root Cargo.toml uses it through
`[patch.crates-io]`.

Why: tiny_http 0.12.0 reads a request's header lines into memory with no limit on their
length or number. On the car's network, one client sending a header without end could grow
the app's memory until Android killed it, and the website and the car with it.

Also: a client could hold a thread and a socket of the app for as long as it liked (a
kept-alive connection left idle, a head sent a byte at a time, a reply never read), with
as many connections as it liked, until the app ran out of threads or file descriptors; and
running out of file descriptors ended the accept thread for good, so the website (its
emergency stop included) never answered again.

Changes, each marked `// robocar:`. The limits on the request head (in `src/client.rs`):

- Request line over 8 KiB (`MAX_REQUEST_LINE`): answered `414 URI Too Long`.
- Header line over 8 KiB (`MAX_HEADER_LINE`), more than 100 headers (`MAX_HEADERS`) or more
  than 64 KiB of headers in all (`MAX_HEAD`): answered `431 Request Header Fields Too Large`.
- In both cases the connection is closed after the answer, and the over-long line is not
  read further. CRLF is not counted in a line's length.
- `read_next_line` takes the limit and returns `ReadError` (it returned `io::Result`) so that
  the limit errors reach the code that answers them.
- `src/util/mod.rs` and `src/lib.rs`: `#[allow]` on an unused import and an unused trait, as
  their warnings (a vendored path crate's lints are not capped) failed `clippy -D warnings`.

Limits on what one client can hold (`Limits`, `Server::http_limited`,
`Server::from_listener_limited`; `Server::http` and `Server::new` keep tiny_http's own
behaviour, `Limits::none()`). The defaults, which the website uses:

- `io_timeout` (20 s): SO_RCVTIMEO and SO_SNDTIMEO on every accepted connection. A
  connection idle for that long before a request is closed quietly; a body that stalls that
  long fails to read; a reply the client does not read fails to write (`src/lib.rs`,
  `src/connection.rs`, `src/client.rs`).
- `head_timeout` (15 s): from the first byte of a request's head to its end, checked on every
  byte; a slower head is answered 408 and the connection closed (`src/client.rs`).
- `per_address` (64): connections open at once from one IP address; more are closed when
  accepted. A connection's slot is given back when it ends (`Slot` in `src/lib.rs`).
- One request at a time per connection: the next request is read once the reply to the
  last has been written or abandoned. A client that pipelined many requests and read no
  reply used to get a thread for each at once (`DoneOnDrop` in `src/client.rs`).

And:

- `src/lib.rs`: an error accepting a connection is logged and the server goes on (after
  50 ms); it used to end the accept thread. `RefinedTcpStream::try_new`
  (`src/util/refined_tcp_stream.rs`) duplicates a plain connection's socket without
  `unwrap()`, which panicked (and so ended the accept thread) with no file descriptor left.
- `src/util/equal_reader.rs`: what is left of a body is read and thrown away in 8 KiB
  pieces, at most 64 MiB of it; it was read into one buffer of the announced size
  (`Content-Length: 1000000000000` aborted the process). Past 64 MiB the rest is not read:
  what follows is read as the next request, which fails and closes the connection.
- `src/util/chunked.rs` (new), used by `src/request.rs`: a decoder for chunked bodies that
  refuses a chunk-size or trailer line over 1 KiB and more than 32 trailers.
  `chunked_transfer::Decoder` kept every byte of a size line until it ended, so one
  client could fill the app's memory. (`chunked_transfer` is still used to encode replies.)

Removed from the published crate: `.cargo-ok`, `Cargo.lock` and `.github/` (not needed for
building). Everything else is as published.

Tested by `crates/robocar_audio/tests/website.rs`
(`oversized_request_heads_are_refused_and_the_server_stays_up`,
`oversized_or_incomplete_bodies_are_refused_not_truncated`), `website_attacks.rs` (idle,
trickled and chunked clients, the per-address limit) and `website_resources.rs` (threads and
sockets left by refused bodies and pipelined requests, running out of file descriptors).
To update tiny_http, re-apply these changes to the new version, or drop those that
upstream has made.
