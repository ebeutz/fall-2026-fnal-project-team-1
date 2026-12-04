//! depthai-sys links FFmpeg and libusb as shared libraries and the image installs them
//! next to the binary (/opt/robocar/oakd). Its own `-rpath,$ORIGIN` link argument applies
//! only to depthai-sys's targets, not to dependents, so set it for this binary here.
fn main() {
    println!("cargo:rustc-link-arg-bins=-Wl,-rpath,$ORIGIN");
}
