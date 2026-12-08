//! When to show Android's "allow access to the USB device" dialog for a device (the VESC,
//! the lidar): once per plug-in. The answer is not delivered to the app (no Java code for a
//! BroadcastReceiver), so the app polls `UsbManager.hasPermission` once a second; a refused
//! dialog is shown again only after the device is unplugged and plugged in again (it then
//! has a new device name, "/dev/bus/usb/001/005" after ".../004"). And what the screen and
//! the website say of a device waiting for access ([`Access::note`]).
//!
//! Plain logic, kept apart from the JNI calls in `usb` so it is tested on any machine.

use super::usb_serial::{DialogGate, GateView, Role};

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

/// Where a device that is plugged in but not allowed stands, as one look saw it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// Its dialog was shown for this plug-in.
    pub asked: bool,
    /// The shared [`DialogGate`] at that look, as this device's role sees it.
    pub gate: GateView,
}

impl Access {
    /// The line for the screen and the website, for `role`'s device `name`. Refusing is
    /// not seen (only `hasPermission`, which stays false): a dialog is taken as answered
    /// "no" once its [`DialogGate::HOLD`] is over.
    pub fn note(self, role: Role, name: &str) -> String {
        let who = role.label();
        match (self.asked, self.gate) {
            (true, GateView::Mine) => format!("!{who} {name}: allow USB access in the dialog (refused: replug to ask again)"),
            (true, _) => {
                format!("!{who} {name}: no USB access (refused, or no answer in {} s): replug to ask again", DialogGate::HOLD.as_secs())
            }
            (false, GateView::Other(other)) => format!("!{who} {name}: waiting for the {}'s USB permission dialog to close", other.label()),
            (false, _) => format!("!{who} {name}: asking for USB access"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, Instant};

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

    /// Both devices on the hub, each through the gate as `UsbHost::find` takes it.
    #[test]
    fn what_each_device_says_about_the_dialogs() {
        let t0 = Instant::now();
        let at = |s: u64| t0 + Duration::from_secs(s);
        let mut gate = DialogGate::default();
        let note = |gate: &DialogGate, role: Role, asked: bool, now: Instant| Access { asked, gate: gate.view(role, now) }.note(role, "/dev/bus/usb/001/004");
        let (vesc, lidar) = (Role::Vesc, Role::Lidar);

        // Neither has a dialog (a failed request: not recorded as asked).
        assert_eq!(note(&gate, vesc, false, at(0)), "!VESC /dev/bus/usb/001/004: asking for USB access");

        // The VESC's dialog is up: it asks for an answer, the lidar waits for it.
        assert!(gate.try_ask(vesc, at(0)));
        assert!(!gate.try_ask(lidar, at(1)));
        assert_eq!(note(&gate, vesc, true, at(1)), "!VESC /dev/bus/usb/001/004: allow USB access in the dialog (refused: replug to ask again)");
        assert_eq!(note(&gate, lidar, false, at(1)), "!lidar /dev/bus/usb/001/004: waiting for the VESC's USB permission dialog to close");

        // Allowed: the lidar's dialog is up, and the VESC (now open) says nothing of it.
        gate.done(vesc);
        assert!(gate.try_ask(lidar, at(5)));
        assert_eq!(note(&gate, lidar, true, at(6)), "!lidar /dev/bus/usb/001/004: allow USB access in the dialog (refused: replug to ask again)");

        // The other way round: the lidar's dialog is up while the VESC, plugged in after it,
        // has not asked. It says so, not "allow USB access" as if its own were showing.
        let vesc_waits = note(&gate, vesc, false, at(6));
        assert_eq!(vesc_waits, "!VESC /dev/bus/usb/001/004: waiting for the lidar's USB permission dialog to close");
        assert!(!vesc_waits.contains("allow"));

        // The lidar's 30 s hold is over (refused, or left unanswered): it is told to replug,
        // and the VESC gets its turn.
        let refused = "!lidar /dev/bus/usb/001/004: no USB access (refused, or no answer in 30 s): replug to ask again";
        assert_eq!(note(&gate, lidar, true, at(35)), refused);
        assert!(gate.try_ask(vesc, at(35)));
        assert_eq!(note(&gate, vesc, true, at(36)), "!VESC /dev/bus/usb/001/004: allow USB access in the dialog (refused: replug to ask again)");
        // The lidar was refused: not waiting for the VESC's dialog, it needs a replug.
        assert_eq!(note(&gate, lidar, true, at(36)), refused);

        // The VESC's own hold over too, nobody else asking: refused, replug.
        assert_eq!(note(&gate, vesc, true, at(70)), "!VESC /dev/bus/usb/001/004: no USB access (refused, or no answer in 30 s): replug to ask again");
        assert_eq!(note(&gate, lidar, true, at(70)), refused);
    }
}
