# tiny_http 0.12.0, patched for robocar

This is tiny_http 0.12.0 as published on crates.io (checksum
`389915df6413a2e74fb181895f933386023c71110878cd0825588928e64cdc82`, upstream commit
212b1c45852fef2093dc1374875a9393c55eb4b9; licence: MIT or Apache-2.0, see LICENSE-MIT and
LICENSE-APACHE). The root Cargo.toml uses it through `[patch.crates-io]`.

Why: tiny_http 0.12.0 reads a request's header lines into memory with no limit on their
length or number. On the car's network, one client sending a header without end could grow
the app's memory until Android killed it, and the website and the car with it.

Changes, each marked `// robocar:` (all in `src/client.rs` but the last):

- Request line over 8 KiB (`MAX_REQUEST_LINE`): answered `414 URI Too Long`.
- Header line over 8 KiB (`MAX_HEADER_LINE`), more than 100 headers (`MAX_HEADERS`) or more
  than 64 KiB of headers in all (`MAX_HEAD`): answered `431 Request Header Fields Too Large`.
- In both cases the connection is closed after the answer, and the over-long line is not
  read further. CRLF is not counted in a line's length.
- `read_next_line` takes the limit and returns `ReadError` (it returned `io::Result`) so that
  the limit errors reach the code that answers them.
- `src/util/mod.rs` and `src/lib.rs`: `#[allow]` on an unused import and an unused trait, as
  their warnings (a vendored path crate's lints are not capped) failed `clippy -D warnings`.

Removed from the published crate: `.cargo-ok`, `Cargo.lock` and `.github/` (not needed for
building). Everything else is as published.

Tested by `crates/robocar_audio/tests/website.rs`
(`oversized_request_heads_are_refused_and_the_server_stays_up`). To update tiny_http,
re-apply these changes to the new version or drop the patch if upstream limits the head.
