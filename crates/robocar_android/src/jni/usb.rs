//! The VESC on the phone's USB port (OTG), through Android's USB host API.
//!
//! On the Pi the node found the VESC by its USB identity in sysfs and opened /dev/ttyACM*.
//! An app may not open device files itself: it finds the device (0483:5740) in
//! UsbManager.getDeviceList, asks the user for access once per plug-in
//! (UsbManager.requestPermission shows a dialog), opens it (openDevice) and claims the CDC
//! interfaces, forcing the kernel's cdc_acm driver off them. The bytes then go through the
//! connection's file descriptor ([`super::usbfs`]).

use super::usb_access::{AccessPrompt, Next};
use super::usb_desc::{find_cdc, interfaces_to_claim, CdcPorts};
use super::usbfs::UsbSerial;
use super::{app_context, broadcast_intent, caught, system_service, to_string, with_env, JResult};
use ::jni::objects::{JByteArray, JObject, JObjectArray};
use ::jni::refs::Global;
use ::jni::{jni_sig, jni_str, Env, JValue};

/// The VESC's USB identity (STM32 virtual COM port, as in HARDWARE.md).
pub const VESC_VENDOR: i32 = 0x0483;
pub const VESC_PRODUCT: i32 = 0x5740;

/// What looking for the VESC found.
pub enum Found {
    /// Not plugged in.
    None,
    /// Plugged in, the user has not allowed access (yet). The name ("/dev/bus/usb/001/004")
    /// changes with every plug-in.
    NoPermission {
        name: String,
    },
    Ready {
        name: String,
        device: Global<JObject<'static>>,
    },
}

pub struct UsbHost {
    manager: Global<JObject<'static>>,
    /// When to show the permission dialog (once per plug-in).
    prompt: AccessPrompt,
}

/// An open VESC: the Java connection (kept open while the link is used) and the serial
/// port on its file descriptor.
pub struct VescUsb {
    connection: Global<JObject<'static>>,
    interfaces: Vec<Global<JObject<'static>>>,
    pub serial: UsbSerial,
    pub ports: CdcPorts,
}

impl UsbHost {
    pub fn new() -> Result<UsbHost, String> {
        let ctx = app_context()?;
        with_env(|env| {
            let m = system_service(env, ctx.as_obj(), "usb")?;
            if m.is_null() {
                return Err(crate::jni::fail("no USB host service on this phone"));
            }
            Ok(UsbHost { manager: env.new_global_ref(&m)?, prompt: AccessPrompt::default() })
        })
    }

    /// Look for the VESC; ask for access once per plug-in (see [`AccessPrompt`]).
    pub fn find(&mut self) -> Result<Found, String> {
        let found = with_env(|env| {
            let Some(device) = find_device(env, self.manager.as_obj())? else { return Ok(None) };
            let name = env.call_method(&device, jni_str!("getDeviceName"), jni_sig!("()Ljava/lang/String;"), &[])?.l()?;
            let name = to_string(env, name)?;
            let allowed = env
                .call_method(
                    self.manager.as_obj(),
                    jni_str!("hasPermission"),
                    jni_sig!("(Landroid/hardware/usb/UsbDevice;)Z"),
                    &[JValue::Object(&device)],
                )?
                .z()?;
            Ok(Some((name, allowed, env.new_global_ref(&device)?)))
        })?;
        let next = self.prompt.next(found.as_ref().map(|(name, allowed, _)| (name.as_str(), *allowed)));
        let Some((name, _, device)) = found else { return Ok(Found::None) };
        match next {
            Next::Open => Ok(Found::Ready { name, device }),
            Next::Ask => {
                self.request_permission(&device)?;
                self.prompt.asked(&name);
                log::info!("VESC {name}: asked the user for USB access");
                Ok(Found::NoPermission { name })
            }
            Next::Wait | Next::Absent => Ok(Found::NoPermission { name }),
        }
    }

    /// Show the "allow access to the USB device" dialog. The answer is not received (no
    /// Java code for a BroadcastReceiver): `find` polls hasPermission. The PendingIntent
    /// is immutable since nothing needs the extras the system would add, and explicit
    /// (setPackage), which Android 14 requires of mutable ones anyway.
    fn request_permission(&self, device: &Global<JObject<'static>>) -> Result<(), String> {
        let ctx = app_context()?;
        with_env(|env| {
            let pi = broadcast_intent(env, ctx.as_obj(), "robocar.USB_PERMISSION", 1, false)?;
            env.call_method(
                self.manager.as_obj(),
                jni_str!("requestPermission"),
                jni_sig!("(Landroid/hardware/usb/UsbDevice;Landroid/app/PendingIntent;)V"),
                &[JValue::Object(device.as_obj()), JValue::Object(&pi)],
            )?;
            Ok(())
        })
    }

    /// Open the VESC and claim its interfaces.
    pub fn open(&self, device: &Global<JObject<'static>>) -> Result<VescUsb, String> {
        with_env(|env| {
            let conn = env
                .call_method(
                    self.manager.as_obj(),
                    jni_str!("openDevice"),
                    jni_sig!("(Landroid/hardware/usb/UsbDevice;)Landroid/hardware/usb/UsbDeviceConnection;"),
                    &[JValue::Object(device.as_obj())],
                )?
                .l()?;
            if conn.is_null() {
                return Ok(Err("openDevice failed".to_string()));
            }
            let connection = env.new_global_ref(&conn)?;
            // From here on the connection must be closed on every error.
            match setup(env, device.as_obj(), connection.as_obj()) {
                Ok((fd, ports, interfaces)) => {
                    let serial = UsbSerial::new(fd, ports);
                    Ok(Ok(VescUsb { connection, interfaces, serial, ports }))
                }
                Err(e) => {
                    let e = caught(env, Err::<(), _>(e)).unwrap_err();
                    close_connection(env, connection.as_obj(), &[]);
                    Ok(Err(e))
                }
            }
        })?
    }
}

/// The VESC in UsbManager.getDeviceList(), if plugged in.
fn find_device<'local>(env: &mut Env<'local>, manager: &JObject) -> JResult<Option<JObject<'local>>> {
    let map = env.call_method(manager, jni_str!("getDeviceList"), jni_sig!("()Ljava/util/HashMap;"), &[])?.l()?;
    if map.is_null() {
        return Ok(None);
    }
    let values = env.call_method(&map, jni_str!("values"), jni_sig!("()Ljava/util/Collection;"), &[])?.l()?;
    let array = env.call_method(&values, jni_str!("toArray"), jni_sig!("()[Ljava/lang/Object;"), &[])?.l()?;
    let array: JObjectArray = env.cast_local::<JObjectArray>(array)?;
    let n = array.len(env)?;
    for i in 0..n {
        let dev = array.get_element(env, i)?;
        if dev.is_null() {
            continue;
        }
        let vid = env.call_method(&dev, jni_str!("getVendorId"), jni_sig!("()I"), &[])?.i()?;
        let pid = env.call_method(&dev, jni_str!("getProductId"), jni_sig!("()I"), &[])?.i()?;
        if vid == VESC_VENDOR && pid == VESC_PRODUCT {
            return Ok(Some(dev));
        }
        env.delete_local_ref(dev);
    }
    Ok(None)
}

/// Read the descriptors, claim the CDC interfaces; the file descriptor and what was claimed.
fn setup(env: &mut Env, device: &JObject, conn: &JObject) -> JResult<(i32, CdcPorts, Vec<Global<JObject<'static>>>)> {
    let fd = env.call_method(conn, jni_str!("getFileDescriptor"), jni_sig!("()I"), &[])?.i()?;
    if fd < 0 {
        return Err(crate::jni::fail("UsbDeviceConnection has no file descriptor"));
    }
    let raw = env.call_method(conn, jni_str!("getRawDescriptors"), jni_sig!("()[B"), &[])?.l()?;
    if raw.is_null() {
        return Err(crate::jni::fail("no USB descriptors"));
    }
    let raw: JByteArray = env.cast_local::<JByteArray>(raw)?;
    let raw = env.convert_byte_array(&raw)?;
    let ports = find_cdc(&raw).map_err(|e| {
        log::error!("VESC descriptors: {e}");
        crate::jni::fail("the VESC's USB descriptors show no serial port")
    })?;
    let wanted = interfaces_to_claim(&ports);
    let count = env.call_method(device, jni_str!("getInterfaceCount"), jni_sig!("()I"), &[])?.i()?;
    let mut claimed = Vec::new();
    for i in 0..count {
        let intf = env.call_method(device, jni_str!("getInterface"), jni_sig!("(I)Landroid/hardware/usb/UsbInterface;"), &[JValue::Int(i)])?.l()?;
        if intf.is_null() {
            continue;
        }
        let id = env.call_method(&intf, jni_str!("getId"), jni_sig!("()I"), &[])?.i()?;
        let alt = env.call_method(&intf, jni_str!("getAlternateSetting"), jni_sig!("()I"), &[])?.i()?;
        if alt != 0 || !wanted.contains(&(id as u8)) || claimed.len() == wanted.len() {
            continue;
        }
        // force = true: detach the kernel's cdc_acm driver if it took the interface.
        let ok = env
            .call_method(
                conn,
                jni_str!("claimInterface"),
                jni_sig!("(Landroid/hardware/usb/UsbInterface;Z)Z"),
                &[JValue::Object(&intf), JValue::Bool(true)],
            )?
            .z()?;
        if !ok {
            let global: Vec<_> = std::mem::take(&mut claimed);
            close_interfaces(env, conn, &global);
            log::error!("VESC: claimInterface({id}) refused");
            return Err(crate::jni::fail("claimInterface refused (another app has the VESC?)"));
        }
        claimed.push(env.new_global_ref(&intf)?);
    }
    if claimed.len() != wanted.len() {
        close_interfaces(env, conn, &claimed);
        return Err(crate::jni::fail("the VESC's interfaces are not all there"));
    }
    log::info!("VESC: fd {fd}, {ports:?}");
    Ok((fd, ports, claimed))
}

fn close_interfaces(env: &mut Env, conn: &JObject, interfaces: &[Global<JObject<'static>>]) {
    for intf in interfaces {
        let r =
            env.call_method(conn, jni_str!("releaseInterface"), jni_sig!("(Landroid/hardware/usb/UsbInterface;)Z"), &[JValue::Object(intf.as_obj())]);
        if let Err(e) = caught(env, r) {
            log::warn!("releaseInterface: {e}");
        }
    }
}

fn close_connection(env: &mut Env, conn: &JObject, interfaces: &[Global<JObject<'static>>]) {
    close_interfaces(env, conn, interfaces);
    let r = env.call_method(conn, jni_str!("close"), jni_sig!("()V"), &[]);
    if let Err(e) = caught(env, r) {
        log::warn!("UsbDeviceConnection.close: {e}");
    }
}

impl VescUsb {
    /// Release the interfaces and close the connection (and with it the file descriptor);
    /// the global references go when `self` is dropped.
    pub fn close(self) {
        let r = with_env(|env| {
            close_connection(env, self.connection.as_obj(), &self.interfaces);
            Ok(())
        });
        if let Err(e) = r {
            log::warn!("closing the VESC: {e}");
        }
    }
}
