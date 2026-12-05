//! When to show Android's "allow access to the USB device" dialog for the VESC: once per
//! plug-in. The answer is not delivered to the app (no Java code for a BroadcastReceiver),
//! so the app polls `UsbManager.hasPermission` once a second; a refused dialog is shown
//! again only after the VESC is unplugged and plugged in again (it then has a new device
//! name, "/dev/bus/usb/001/005" after ".../004").
//!
//! Plain logic, kept apart from the JNI calls in `usb` so it is tested on any machine.

/// What to do after one look at UsbManager's device list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Next {
    /// No VESC plugged in.
    Absent,
    /// Access is allowed: open it.
    Open,
    /// Show the dialog now (then call [`AccessPrompt::asked`] once it was shown).
    Ask,
    /// The dialog was shown for this plug-in: wait for the answer (or a replug).
    Wait,
}

#[derive(Debug, Default)]
pub struct AccessPrompt {
    /// The device name the dialog was shown for.
    asked: Option<String>,
}

impl AccessPrompt {
    /// One scan: `device` is the VESC's name and whether access is allowed, None when it
    /// is not plugged in.
    pub fn next(&mut self, device: Option<(&str, bool)>) -> Next {
        match device {
            None => {
                self.asked = None;
                Next::Absent
            }
            Some((_, true)) => Next::Open,
            Some((name, false)) if self.asked.as_deref() == Some(name) => Next::Wait,
            Some(_) => Next::Ask,
        }
    }

    /// The dialog was shown for `name`. Only recorded once requestPermission went through,
    /// so a failed request is tried again at the next scan instead of waiting for a replug.
    pub fn asked(&mut self, name: &str) {
        self.asked = Some(name.to_string());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asks_once_per_plug_in() {
        let mut p = AccessPrompt::default();
        assert_eq!(p.next(None), Next::Absent);
        // Plugged in: ask, then wait while the dialog is up (or after "deny").
        assert_eq!(p.next(Some(("/dev/bus/usb/001/004", false))), Next::Ask);
        p.asked("/dev/bus/usb/001/004");
        for _ in 0..5 {
            assert_eq!(p.next(Some(("/dev/bus/usb/001/004", false))), Next::Wait);
        }
        // Allowed: open.
        assert_eq!(p.next(Some(("/dev/bus/usb/001/004", true))), Next::Open);
        // Unplugged and plugged in again: a new name, and Android forgot the grant.
        assert_eq!(p.next(None), Next::Absent);
        assert_eq!(p.next(Some(("/dev/bus/usb/001/005", false))), Next::Ask);
    }

    #[test]
    fn denied_then_replugged_asks_again() {
        let mut p = AccessPrompt::default();
        assert_eq!(p.next(Some(("a", false))), Next::Ask);
        p.asked("a");
        assert_eq!(p.next(Some(("a", false))), Next::Wait, "denied: no dialog loop");
        // Replugged faster than the 1 s scan (never seen absent): the new name asks.
        assert_eq!(p.next(Some(("b", false))), Next::Ask);
        p.asked("b");
        assert_eq!(p.next(Some(("b", false))), Next::Wait);
        // Replugged with a scan in between, getting the same name back (bus reset).
        assert_eq!(p.next(None), Next::Absent);
        assert_eq!(p.next(Some(("b", false))), Next::Ask);
    }

    #[test]
    fn a_failed_request_is_tried_again() {
        let mut p = AccessPrompt::default();
        assert_eq!(p.next(Some(("a", false))), Next::Ask);
        // requestPermission threw (no asked()): the next scan asks again.
        assert_eq!(p.next(Some(("a", false))), Next::Ask);
    }

    #[test]
    fn allowed_from_the_start() {
        // "Always allow for this device" from an earlier run: no dialog at all.
        let mut p = AccessPrompt::default();
        assert_eq!(p.next(Some(("a", true))), Next::Open);
        // The link dropped (VESC reset) but the device stayed: open again.
        assert_eq!(p.next(Some(("a", true))), Next::Open);
    }
}
