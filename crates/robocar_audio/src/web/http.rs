//! Requests and replies: the headers every reply carries, the checks of where a request
//! comes from, and reading bodies (forms, JSON, multipart uploads) within their limits.

use super::*;

pub(crate) type Reply = Response<std::io::Cursor<Vec<u8>>>;

pub(crate) fn header(name: &str, value: &str) -> Header {
    Header::from_bytes(name, value).expect("static header is valid")
}

pub(super) fn text(status: u16, body: &str) -> Reply {
    Response::from_string(body)
        .with_status_code(status)
        .with_header(header("Content-Type", "text/plain; charset=utf-8"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

/// A page of the site: script-free (`PAGE_CSP`), never framed, never cached.
pub(super) fn html_reply(body: String) -> Reply {
    Response::from_string(body)
        .with_header(header("Content-Type", "text/html; charset=utf-8"))
        .with_header(header("Cache-Control", "no-store"))
        .with_header(header("Content-Security-Policy", PAGE_CSP))
        .with_header(header("X-Frame-Options", "DENY"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

pub(crate) fn json_reply(status: u16, body: &Value) -> Reply {
    Response::from_string(body.to_string())
        .with_status_code(status)
        .with_header(header("Content-Type", "application/json"))
        .with_header(header("Cache-Control", "no-store"))
        .with_header(header("X-Content-Type-Options", "nosniff"))
}

pub(super) fn outcome_json(outcome: Outcome) -> Reply {
    match outcome {
        Outcome::Accepted => json_reply(200, &json!({ "ok": true })),
        other => json_reply(other.http_status(), &json!({ "error": other.message() })),
    }
}

pub(super) fn drive_json(outcome: DriveOutcome) -> Reply {
    let status = outcome.http_status();
    if status == 200 {
        json_reply(200, &json!({ "ok": true, "result": outcome.message() }))
    } else {
        json_reply(status, &json!({ "error": outcome.message() }))
    }
}

pub(super) fn redirect(query: &str, anchor: &str) -> Reply {
    Response::from_string("").with_status_code(303).with_header(header("Location", &format!("/?{query}#{anchor}")))
}

pub(super) fn redirect_audio(outcome: Outcome, anchor: &str) -> Reply {
    redirect(&format!("r={}", outcome.code()), anchor)
}

pub(super) fn redirect_drive(outcome: DriveOutcome, anchor: &str) -> Reply {
    redirect(&format!("d={}", outcome.code()), anchor)
}

pub(crate) fn request_header<'a>(request: &'a Request, name: &'static str) -> Option<&'a str> {
    request.headers().iter().find(|h| h.field.equiv(name)).map(|h| h.value.as_str())
}

/// True if the request is a form submission from this server's own page.
pub(super) fn same_origin(request: &Request) -> bool {
    let Some(host) = request_header(request, "Host") else {
        return false;
    };
    let from_this_host = |url: &str| {
        let rest = url.strip_prefix("http://").or_else(|| url.strip_prefix("https://"));
        rest.is_some_and(|rest| rest == host || rest.strip_prefix(host).is_some_and(|p| p.starts_with('/')))
    };
    if let Some(origin) = request_header(request, "Origin") {
        return from_this_host(origin);
    }
    if let Some(site) = request_header(request, "Sec-Fetch-Site") {
        return site == "same-origin";
    }
    request_header(request, "Referer").is_some_and(from_this_host)
}

/// Whether a Host header names the phone in a way no web site elsewhere can: an IP address,
/// `localhost`, a name without a dot or a name under a suffix only the local network
/// resolves. A site whose public DNS name an attacker points at the phone's address (DNS
/// rebinding) is the same origin as the phone to the browser: it could read the status
/// (where the car is) and post with a matching Origin. Its requests name its own domain.
pub(crate) fn local_host(host: &str) -> bool {
    if host.starts_with('[') {
        return true; // An IPv6 literal.
    }
    let name = host.rsplit_once(':').map_or(host, |(name, port)| if port.bytes().all(|b| b.is_ascii_digit()) { name } else { host });
    let name = name.trim_end_matches('.').to_ascii_lowercase();
    const LOCAL_SUFFIXES: [&str; 7] = [".local", ".lan", ".home", ".internal", ".localdomain", ".home.arpa", ".localhost"];
    name.parse::<std::net::Ipv4Addr>().is_ok() || !name.contains('.') || LOCAL_SUFFIXES.iter().any(|s| name.ends_with(s))
}

/// A body that cannot be used whole.
pub(super) enum BodyError {
    /// Longer than the limit. Not cut at the limit: a route or a coordinate cut in the
    /// middle would read as a shorter one.
    TooLarge,
    /// Shorter than announced (the client hung up): half a route is not the route.
    Incomplete,
}

impl BodyError {
    pub(super) fn reply(self) -> Reply {
        match self {
            BodyError::TooLarge => text(413, "Request body too large"),
            BodyError::Incomplete => text(400, "Incomplete request body"),
        }
    }
}

pub(super) fn read_bytes(request: &mut Request, limit: u64) -> Result<Vec<u8>, BodyError> {
    let announced = request.body_length().map(|n| n as u64);
    if announced.is_some_and(|n| n > limit) {
        return Err(BodyError::TooLarge);
    }
    let mut body = Vec::new();
    let read = request.as_reader().take(limit + 1).read_to_end(&mut body);
    if body.len() as u64 > limit {
        return Err(BodyError::TooLarge);
    }
    if read.is_err() || announced.is_some_and(|n| (body.len() as u64) < n) {
        return Err(BodyError::Incomplete);
    }
    Ok(body)
}

/// A form or JSON body as text; not UTF-8 reads as empty (and so as invalid).
pub(super) fn read_body(request: &mut Request) -> Result<String, BodyError> {
    Ok(String::from_utf8(read_bytes(request, MAX_BODY_BYTES)?).unwrap_or_default())
}

pub(super) fn form_field(body: &str, name: &str) -> Option<String> {
    form_urlencoded::parse(body.as_bytes()).find(|(key, _)| key == name).map(|(_, value)| value.into_owned())
}

/// The boundary of a multipart/form-data body, from its Content-Type.
pub(super) fn multipart_boundary(content_type: &str) -> Option<String> {
    content_type.split(';').find_map(|p| p.trim().strip_prefix("boundary=")).map(|b| b.trim_matches('"').to_string())
}

/// One part of a multipart/form-data body.
#[derive(Debug, PartialEq)]
pub(super) struct Part {
    pub name: String,
    pub filename: Option<String>,
    pub data: Vec<u8>,
}

pub(super) fn find(hay: &[u8], needle: &[u8], from: usize) -> Option<usize> {
    if needle.is_empty() || hay.len() < needle.len() {
        return None;
    }
    (from..=hay.len() - needle.len()).find(|&i| &hay[i..i + needle.len()] == needle)
}

/// Split a multipart/form-data body (RFC 7578) into its parts.
pub(super) fn parse_multipart(body: &[u8], boundary: &str) -> Vec<Part> {
    let delim = format!("--{boundary}").into_bytes();
    let mut parts = Vec::new();
    let Some(mut pos) = find(body, &delim, 0) else {
        return parts;
    };
    loop {
        pos += delim.len();
        if body[pos..].starts_with(b"--") {
            break;
        }
        // Skip the CRLF after the delimiter.
        if body[pos..].starts_with(b"\r\n") {
            pos += 2;
        }
        let Some(head_end) = find(body, b"\r\n\r\n", pos) else { break };
        let head = String::from_utf8_lossy(&body[pos..head_end]).into_owned();
        let data_start = head_end + 4;
        let mut next_delim = b"\r\n".to_vec();
        next_delim.extend_from_slice(&delim);
        let Some(data_end) = find(body, &next_delim, data_start) else { break };
        let mut name = String::new();
        let mut filename = None;
        for line in head.split("\r\n") {
            if !line.to_ascii_lowercase().starts_with("content-disposition:") {
                continue;
            }
            for param in line.split(';').skip(1) {
                if let Some((k, v)) = param.trim().split_once('=') {
                    let v = v.trim().trim_matches('"').to_string();
                    match k.trim() {
                        "name" => name = v,
                        "filename" => filename = Some(v),
                        _ => {}
                    }
                }
            }
        }
        parts.push(Part { name, filename, data: body[data_start..data_end].to_vec() });
        pos = data_end + 2;
    }
    parts
}
