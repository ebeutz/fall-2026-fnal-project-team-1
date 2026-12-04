//! A VESC motor controller as seen from its USB serial port: the packet protocol, the
//! commands a host sends, and what the firmware then does with the motor.
//!
//! Written from the firmware itself (vedderb/bldc, tag `release_6_05`), NOT from the repo's
//! `robocar_hw::vesc` driver:
//!
//! * framing: <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/comm/packet.c>
//! * CRC: <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/util/crc.c>
//! * commands and replies: <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/comm/commands.c>
//!   with <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/datatypes.h> (COMM_PACKET_ID,
//!   mc_fault_code) and <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/util/buffer.c>
//! * command timeout: <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/timeout.c>,
//!   defaults in <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/applications/appconf_default.h>
//! * motor control: <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/motor/mcpwm_foc.c>,
//!   <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/motor/foc_math.c>
//!   (`foc_run_pid_control_speed`), <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/motor/mc_interface.c>,
//!   defaults in <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/motor/mcconf_default.h>
//! * servo output: <https://raw.githubusercontent.com/vedderb/bldc/release_6_05/driver/pwm_servo.c>
//!
//! What the firmware does with each command (the part a "set speed" abstraction hides):
//!
//! * `COMM_SET_CURRENT` below `cc_min_current` (so: 0) RELEASES the motor: the bridge is
//!   switched off and the car coasts. It is not a brake.
//! * `COMM_SET_RPM` runs the speed PID on a set-point that ramps at `s_pid_ramp_erpms_s`.
//!   While the ramped set-point is below `s_pid_min_erpm` the firmware does not regulate at
//!   all: a running motor is braked with duty 0, and a released motor is not even started
//!   by a command below the minimum.
//! * `COMM_SET_CURRENT_BRAKE` brakes with a current against the rotation; below
//!   `cc_min_current` it releases.
//! * `COMM_SET_DUTY` regulates the duty cycle; duty 0 ramps the duty down with a PI
//!   controller on the braking current and then shorts the windings.
//! * Without a motor command (or `COMM_ALIVE`) for `timeout_msec` (1 s by default) the
//!   firmware applies the timeout brake current, 0 by default: it releases the motor.
//!   `COMM_SET_SERVO_POS` and `COMM_GET_VALUES` do not count as motor commands.
//! * `COMM_SET_SERVO_POS` moves the servo only if servo output is enabled in the app
//!   configuration, which it is NOT by default (`APPCONF_SERVO_OUT_ENABLE false`).

use crate::vehicle::Drive;
use std::collections::VecDeque;

/// COMM_PACKET_ID values (datatypes.h).
pub mod comm {
    pub const FW_VERSION: u8 = 0;
    pub const GET_VALUES: u8 = 4;
    pub const SET_DUTY: u8 = 5;
    pub const SET_CURRENT: u8 = 6;
    pub const SET_CURRENT_BRAKE: u8 = 7;
    pub const SET_RPM: u8 = 8;
    pub const SET_POS: u8 = 9;
    pub const SET_HANDBRAKE: u8 = 10;
    pub const SET_SERVO_POS: u8 = 12;
    pub const REBOOT: u8 = 29;
    pub const ALIVE: u8 = 30;
    pub const GET_VALUES_SELECTIVE: u8 = 50;
}

/// mc_fault_code values (datatypes.h).
pub mod fault {
    pub const NONE: u8 = 0;
    pub const OVER_VOLTAGE: u8 = 1;
    pub const UNDER_VOLTAGE: u8 = 2;
    pub const DRV: u8 = 3;
    pub const ABS_OVER_CURRENT: u8 = 4;
    pub const OVER_TEMP_FET: u8 = 5;
    pub const OVER_TEMP_MOTOR: u8 = 6;
}

/// PACKET_MAX_PL_LEN (packet.h).
pub const MAX_PAYLOAD: usize = 512;

/// The firmware's `crc16` (crc.c): CRC-16/XMODEM, polynomial 0x1021, initial value 0, no
/// reflection. The firmware uses a table; this is the same polynomial bit by bit.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

/// `packet_send_packet`: start byte 2 and a one-byte length for payloads up to 255 bytes,
/// start byte 3 and a two-byte big-endian length above; then the payload, its CRC
/// big-endian, and the stop byte 3. Nothing is sent for an empty or oversized payload.
pub fn frame(payload: &[u8]) -> Vec<u8> {
    let len = payload.len();
    if len == 0 || len > MAX_PAYLOAD {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(len + 6);
    if len <= 255 {
        out.extend_from_slice(&[2, len as u8]);
    } else {
        out.extend_from_slice(&[3, (len >> 8) as u8, len as u8]);
    }
    out.extend_from_slice(payload);
    out.extend_from_slice(&crc16(payload).to_be_bytes());
    out.push(3);
    out
}

/// The receiving side, `packet_process_byte` with `try_decode_packet`: on anything that
/// cannot be a packet the firmware drops one byte and tries again from the next.
#[derive(Debug, Default, Clone)]
pub struct PacketDecoder {
    buf: Vec<u8>,
    /// Bytes skipped because no valid packet started there.
    pub skipped: u64,
}

enum Decoded {
    Packet(usize, usize, usize), // payload start, payload length, bytes consumed
    Invalid,
    NeedMore,
}

fn try_decode(buf: &[u8]) -> Decoded {
    let Some(&start) = buf.first() else { return Decoded::NeedMore };
    // The start byte is also the offset of the payload: 2 or 3 (the 24-bit form, start
    // byte 4, is compiled out because PACKET_MAX_PL_LEN is 512).
    if start != 2 && start != 3 {
        return Decoded::Invalid;
    }
    let data_start = start as usize;
    if buf.len() < data_start {
        return Decoded::NeedMore;
    }
    let len = if start == 2 {
        let len = buf[1] as usize;
        if len < 1 {
            return Decoded::Invalid; // "No support for zero length packets"
        }
        len
    } else {
        let len = (buf[1] as usize) << 8 | buf[2] as usize;
        if len < 255 {
            return Decoded::Invalid; // "A shorter packet should use less length bytes"
        }
        len
    };
    if len > MAX_PAYLOAD {
        return Decoded::Invalid;
    }
    if buf.len() < len + data_start + 3 {
        return Decoded::NeedMore;
    }
    if buf[data_start + len + 2] != 3 {
        return Decoded::Invalid;
    }
    let crc_rx = (buf[data_start + len] as u16) << 8 | buf[data_start + len + 1] as u16;
    if crc16(&buf[data_start..data_start + len]) == crc_rx {
        Decoded::Packet(data_start, len, len + data_start + 3)
    } else {
        Decoded::Invalid
    }
}

impl PacketDecoder {
    /// Feed received bytes; returns the payloads of the packets completed by them.
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Vec<u8>> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        let mut pos = 0;
        loop {
            match try_decode(&self.buf[pos..]) {
                Decoded::Packet(start, len, used) => {
                    out.push(self.buf[pos + start..pos + start + len].to_vec());
                    pos += used;
                }
                Decoded::Invalid => {
                    pos += 1;
                    self.skipped += 1;
                }
                Decoded::NeedMore => break,
            }
        }
        self.buf.drain(..pos);
        out
    }
}

/// A command as the firmware understood it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Command {
    FwVersion,
    GetValues,
    GetValuesSelective(u32),
    /// Duty cycle, -1..1.
    SetDuty(f64),
    /// Motor current, A.
    SetCurrent(f64),
    /// Brake current, A.
    SetCurrentBrake(f64),
    /// Electrical RPM.
    SetRpm(f64),
    /// Position, degrees.
    SetPos(f64),
    /// Handbrake current, A.
    SetHandbrake(f64),
    /// Servo output, 0..1.
    SetServoPos(f64),
    Alive,
    Reboot,
    /// A packet id this emulator does not implement (the payload is ignored).
    Other(u8),
    /// A known packet id with too little data for its argument.
    Malformed(u8),
}

impl Command {
    /// Decode a packet payload the way `commands_process_packet` reads it: the id, then
    /// big-endian integers scaled as buffer.c's `buffer_get_*` do.
    pub fn parse(payload: &[u8]) -> Option<Command> {
        let (&id, data) = payload.split_first()?;
        let i32_at = |d: &[u8]| d.get(..4).map(|b| i32::from_be_bytes([b[0], b[1], b[2], b[3]]));
        let i16_at = |d: &[u8]| d.get(..2).map(|b| i16::from_be_bytes([b[0], b[1]]));
        let scaled = |v: Option<i32>, scale: f64, make: fn(f64) -> Command| v.map(|v| make(v as f64 / scale)).unwrap_or(Command::Malformed(id));
        Some(match id {
            comm::FW_VERSION => Command::FwVersion,
            comm::GET_VALUES => Command::GetValues,
            comm::GET_VALUES_SELECTIVE => match data.get(..4) {
                Some(b) => Command::GetValuesSelective(u32::from_be_bytes([b[0], b[1], b[2], b[3]])),
                None => Command::Malformed(id),
            },
            comm::SET_DUTY => scaled(i32_at(data), 100_000.0, Command::SetDuty),
            comm::SET_CURRENT => scaled(i32_at(data), 1000.0, Command::SetCurrent),
            comm::SET_CURRENT_BRAKE => scaled(i32_at(data), 1000.0, Command::SetCurrentBrake),
            comm::SET_RPM => scaled(i32_at(data), 1.0, Command::SetRpm),
            comm::SET_POS => scaled(i32_at(data), 1_000_000.0, Command::SetPos),
            comm::SET_HANDBRAKE => scaled(i32_at(data), 1000.0, Command::SetHandbrake),
            comm::SET_SERVO_POS => scaled(i16_at(data).map(i32::from), 1000.0, Command::SetServoPos),
            comm::ALIVE => Command::Alive,
            comm::REBOOT => Command::Reboot,
            other => Command::Other(other),
        })
    }

    /// Is this one of the commands that reset the firmware's timeout (`timeout_reset()` in
    /// commands.c)? The servo command and the queries are not.
    pub fn feeds_timeout(&self) -> bool {
        matches!(
            self,
            Command::SetDuty(_) | Command::SetCurrent(_) | Command::SetCurrentBrake(_) | Command::SetRpm(_) | Command::SetPos(_) | Command::SetHandbrake(_) | Command::Alive
        )
    }
}

/// A received command and when it arrived (simulation time, s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommandRecord {
    pub t: f64,
    pub command: Command,
}

/// The firmware settings that shape the car's behaviour. Defaults are the firmware's
/// (mcconf_default.h, appconf_default.h) unless noted.
#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct VescConfig {
    pub fw_major: u8,
    pub fw_minor: u8,
    pub hw_name: String,
    pub uuid: [u8; 12],
    pub controller_id: u8,
    /// APPCONF_TIMEOUT_MSEC and APPCONF_TIMEOUT_BRAKE_CURRENT: without a motor command for
    /// this long the firmware sets this brake current. 0 A releases the motor.
    pub timeout_ms: f64,
    pub timeout_brake_current: f64,
    /// APPCONF_SERVO_OUT_ENABLE. The firmware's default is FALSE, and then
    /// COMM_SET_SERVO_POS does nothing at all. The emulator defaults to true, a VESC that
    /// has been set up for a car; a scenario can set it false to see what a factory-fresh
    /// one does.
    pub servo_out_enable: bool,
    /// Speed PID: MCCONF_S_PID_KP, _KI, _MIN_RPM, _ALLOW_BRAKING, _RAMP_ERPMS_S.
    pub s_pid_kp: f64,
    pub s_pid_ki: f64,
    pub s_pid_min_erpm: f64,
    pub s_pid_allow_braking: bool,
    pub s_pid_ramp_erpms_s: f64,
    /// MCCONF_CC_MIN_CURRENT: current commands below this release the motor.
    pub cc_min_current: f64,
    /// MCCONF_L_CURRENT_MAX / _MIN (motor current limits, A), _L_RPM_MAX / _MIN, _L_MAX_DUTY.
    pub l_current_max: f64,
    pub l_current_min: f64,
    pub l_max_erpm: f64,
    pub l_min_erpm: f64,
    pub l_max_duty: f64,
    /// MCCONF_FOC_DUTY_DOWNRAMP_KP / _KI.
    pub duty_downramp_kp: f64,
    pub duty_downramp_ki: f64,
    /// MCCONF_M_FAULT_STOP_TIME: how long the motor stays off after a fault, ms.
    pub fault_stop_time_ms: f64,
}

impl Default for VescConfig {
    fn default() -> Self {
        VescConfig {
            fw_major: 6,
            fw_minor: 5,
            hw_name: "60_MK6".into(),
            uuid: [0x40, 0x00, 0x2A, 0x00, 0x0F, 0x51, 0x30, 0x30, 0x35, 0x34, 0x37, 0x30],
            controller_id: 0,
            timeout_ms: 1000.0,
            timeout_brake_current: 0.0,
            servo_out_enable: true,
            s_pid_kp: 0.004,
            s_pid_ki: 0.004,
            s_pid_min_erpm: 900.0,
            s_pid_allow_braking: true,
            s_pid_ramp_erpms_s: 25_000.0,
            cc_min_current: 0.05,
            l_current_max: 60.0,
            l_current_min: -60.0,
            l_max_erpm: 100_000.0,
            l_min_erpm: -100_000.0,
            l_max_duty: 0.95,
            duty_downramp_kp: 10.0,
            duty_downramp_ki: 200.0,
            fault_stop_time_ms: 500.0,
        }
    }
}

/// mc_control_mode, as far as it is modelled.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ControlMode {
    None,
    Duty,
    Speed,
    Current,
    CurrentBrake,
    Handbrake,
    /// Position control needs an encoder the car does not have; the motor is left alone.
    Pos,
}

/// What the motor is doing, in the terms that matter for stopping the car.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorAction {
    /// Bridge off because of a zero current command (or nothing commanded yet).
    Released,
    /// Bridge off because the firmware timed out waiting for a command.
    TimedOut,
    /// Bridge off because of a fault.
    Faulted,
    /// Speed PID regulating towards a set-point.
    SpeedControl,
    /// Speed mode with the set-point below `s_pid_min_erpm`: braking with duty 0.
    SpeedBelowMinimum,
    Current,
    CurrentBrake,
    Duty,
    /// Duty mode with duty 0.
    DutyZero,
}

impl MotorAction {
    /// True when this cannot propel the car: it is rolling out or being braked.
    pub fn is_stop(self) -> bool {
        !matches!(self, MotorAction::SpeedControl | MotorAction::Current | MotorAction::Duty)
    }

    pub fn name(self) -> &'static str {
        match self {
            MotorAction::Released => "released",
            MotorAction::TimedOut => "timed_out",
            MotorAction::Faulted => "faulted",
            MotorAction::SpeedControl => "speed_control",
            MotorAction::SpeedBelowMinimum => "speed_below_minimum",
            MotorAction::Current => "current",
            MotorAction::CurrentBrake => "current_brake",
            MotorAction::Duty => "duty",
            MotorAction::DutyZero => "duty_zero",
        }
    }
}

/// What the firmware measures of the motor each control cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MotorFeedback {
    /// Electrical RPM, signed.
    pub erpm: f64,
    /// Motor current, A.
    pub current: f64,
    /// Voltage at the motor as a fraction of the input voltage, signed.
    pub duty: f64,
    /// Input (battery) voltage, V.
    pub v_in: f64,
}

/// The emulated controller.
#[derive(Debug, Clone)]
pub struct Vesc {
    pub cfg: VescConfig,
    decoder: PacketDecoder,
    now: f64,

    mode: ControlMode,
    /// MC_STATE_RUNNING (true) or MC_STATE_OFF.
    running: bool,
    duty_set: f64,
    iq_set: f64,
    speed_command: f64,
    speed_set: f64,
    speed_i_term: f64,
    duty_i_term: f64,
    duty_was_pi: bool,
    duty_pi_duty_last: f64,
    action: MotorAction,

    last_update: f64,
    has_timeout: bool,
    fault: u8,
    ignore_until: f64,
    servo_out: Option<f64>,

    fb: MotorFeedback,
    tachometer: f64,
    tachometer_abs: f64,
    amp_hours: f64,
    amp_hours_charged: f64,
    watt_hours: f64,
    watt_hours_charged: f64,
    avg_current: Average,
    avg_input_current: Average,
    temp_fet: f64,
    temp_motor: f64,

    /// Every command received and not yet taken with [`Vesc::take_log`].
    log: VecDeque<CommandRecord>,
    /// Totals since power-up.
    pub commands_received: u64,
    pub replies_sent: u64,
}

/// `mc_interface_read_reset_avg_*`: the mean since the last read.
#[derive(Debug, Clone, Copy, Default)]
struct Average {
    sum: f64,
    n: u32,
    last: f64,
}

impl Average {
    fn add(&mut self, v: f64) {
        self.sum += v;
        self.n += 1;
        self.last = v;
    }
    fn read_reset(&mut self) -> f64 {
        let v = if self.n > 0 { self.sum / self.n as f64 } else { self.last };
        self.sum = 0.0;
        self.n = 0;
        v
    }
}

/// How many log entries are kept if nobody takes them.
const LOG_LIMIT: usize = 200_000;

impl Vesc {
    pub fn new(cfg: VescConfig) -> Vesc {
        // pwm_servo_init_servo starts the output at the middle of its range.
        let servo_out = cfg.servo_out_enable.then_some(0.5);
        Vesc {
            cfg,
            decoder: PacketDecoder::default(),
            now: 0.0,
            mode: ControlMode::None,
            running: false,
            duty_set: 0.0,
            iq_set: 0.0,
            speed_command: 0.0,
            speed_set: 0.0,
            speed_i_term: 0.0,
            duty_i_term: 0.0,
            duty_was_pi: false,
            duty_pi_duty_last: 0.0,
            action: MotorAction::Released,
            last_update: 0.0,
            has_timeout: false,
            fault: fault::NONE,
            ignore_until: f64::NEG_INFINITY,
            servo_out,
            fb: MotorFeedback { erpm: 0.0, current: 0.0, duty: 0.0, v_in: 14.8 },
            tachometer: 0.0,
            tachometer_abs: 0.0,
            amp_hours: 0.0,
            amp_hours_charged: 0.0,
            watt_hours: 0.0,
            watt_hours_charged: 0.0,
            avg_current: Average::default(),
            avg_input_current: Average::default(),
            temp_fet: 27.5,
            temp_motor: 29.0,
            log: VecDeque::new(),
            commands_received: 0,
            replies_sent: 0,
        }
    }

    /// The servo output, 0..1 (1 ms to 2 ms pulses), or None when the firmware drives no
    /// servo signal at all.
    pub fn servo(&self) -> Option<f64> {
        self.servo_out
    }

    pub fn action(&self) -> MotorAction {
        self.action
    }

    /// What the present command leads to once the firmware's ramp has taken it there.
    /// It differs from [`Vesc::action`] only after a speed command below the minimum
    /// ERPM (COMM_SET_RPM 0 included): the motor is still regulated while the set-point
    /// comes down, but a stop is what has been asked for.
    pub fn commanded(&self) -> MotorAction {
        if self.action == MotorAction::SpeedControl && self.speed_command.abs() < self.cfg.s_pid_min_erpm {
            MotorAction::SpeedBelowMinimum
        } else {
            self.action
        }
    }

    pub fn control_mode(&self) -> ControlMode {
        self.mode
    }

    /// The speed last asked for with COMM_SET_RPM, in ERPM (before the firmware's ramp).
    pub fn speed_command(&self) -> f64 {
        self.speed_command
    }

    pub fn has_timeout(&self) -> bool {
        self.has_timeout
    }

    pub fn fault(&self) -> u8 {
        self.fault
    }

    /// The speed PID's ramped set-point, ERPM.
    pub fn speed_setpoint(&self) -> f64 {
        self.speed_set
    }

    pub fn tachometer(&self) -> (i32, i32) {
        (self.tachometer as i32, self.tachometer_abs as i32)
    }

    /// Take the commands received since the last call.
    pub fn take_log(&mut self) -> Vec<CommandRecord> {
        self.log.drain(..).collect()
    }

    /// Raise a fault, as the firmware does when a protection trips: the motor is switched
    /// off, commands are ignored for `fault_stop_time_ms`, and GET_VALUES reports the code
    /// during that time.
    pub fn inject_fault(&mut self, code: u8) {
        self.fault = code;
        self.ignore_until = self.now + self.cfg.fault_stop_time_ms / 1000.0;
        self.mode = ControlMode::None;
        self.running = false;
    }

    /// COMM_REBOOT, or power cycling: everything volatile is lost.
    pub fn reboot(&mut self) {
        let mut fresh = Vesc::new(self.cfg.clone());
        fresh.now = self.now;
        fresh.last_update = self.now;
        fresh.log = std::mem::take(&mut self.log);
        fresh.commands_received = self.commands_received;
        fresh.replies_sent = self.replies_sent;
        *self = fresh;
    }

    /// Bytes arrived on the serial port at time `now`; returns the bytes sent back.
    pub fn feed(&mut self, now: f64, bytes: &[u8]) -> Vec<u8> {
        self.now = self.now.max(now);
        let mut reply = Vec::new();
        for payload in self.decoder.push(bytes) {
            if let Some(command) = Command::parse(&payload) {
                reply.extend(self.process(command));
            }
        }
        reply
    }

    fn process(&mut self, command: Command) -> Vec<u8> {
        self.commands_received += 1;
        if self.log.len() >= LOG_LIMIT {
            self.log.pop_front();
        }
        self.log.push_back(CommandRecord { t: self.now, command });

        // mc_interface_try_input: the setters do nothing while a fault holds the motor off
        // (commands.c still resets the timeout).
        let accepted = self.now >= self.ignore_until;
        let mut reply = Vec::new();
        match command {
            Command::FwVersion => reply = frame(&self.fw_version_payload()),
            Command::GetValues => reply = frame(&self.values_payload(comm::GET_VALUES, u32::MAX)),
            Command::GetValuesSelective(mask) => reply = frame(&self.values_payload(comm::GET_VALUES_SELECTIVE, mask)),
            Command::SetDuty(duty) if accepted => {
                // mcpwm_foc_set_duty.
                self.mode = ControlMode::Duty;
                self.duty_set = duty.clamp(-self.cfg.l_max_duty, self.cfg.l_max_duty);
                self.running = true;
            }
            Command::SetCurrent(current) if accepted => {
                // mcpwm_foc_set_current: below cc_min_current the state is left as it is,
                // and the control loop then switches the bridge off.
                self.mode = ControlMode::Current;
                self.iq_set = current.clamp(self.cfg.l_current_min, self.cfg.l_current_max);
                if current.abs() >= self.cfg.cc_min_current {
                    self.running = true;
                }
            }
            Command::SetCurrentBrake(current) if accepted => {
                self.mode = ControlMode::CurrentBrake;
                self.iq_set = current.abs().min(self.cfg.l_current_min.abs());
                if current.abs() >= self.cfg.cc_min_current {
                    self.running = true;
                }
            }
            Command::SetHandbrake(current) if accepted => {
                self.mode = ControlMode::Handbrake;
                self.iq_set = current.abs().min(self.cfg.l_current_max);
                if current.abs() >= self.cfg.cc_min_current {
                    self.running = true;
                }
            }
            Command::SetRpm(rpm) if accepted => self.set_pid_speed(rpm),
            Command::SetPos(_) if accepted => {
                self.mode = ControlMode::Pos;
                self.running = false;
            }
            Command::SetServoPos(pos) => {
                // pwm_servo_set_servo_out: returns at once unless the output was started,
                // which app.c only does with servo_out_enable.
                if self.servo_out.is_some() {
                    self.servo_out = Some(pos.clamp(0.0, 1.0));
                }
            }
            Command::Reboot => self.reboot(),
            _ => {}
        }
        if command.feeds_timeout() {
            self.last_update = self.now;
        }
        if !reply.is_empty() {
            self.replies_sent += 1;
        }
        reply
    }

    /// mcpwm_foc_set_pid_speed.
    fn set_pid_speed(&mut self, rpm: f64) {
        if self.cfg.s_pid_ramp_erpms_s > 0.0 {
            // Entering speed control: the set-point starts from the present speed.
            if self.mode != ControlMode::Speed || !self.running {
                self.speed_set = self.fb.erpm;
            }
            self.speed_command = rpm;
        } else {
            self.speed_set = rpm;
            self.speed_command = rpm;
        }
        self.mode = ControlMode::Speed;
        // A command below the minimum does not start a stopped motor.
        if !self.running && rpm.abs() >= self.cfg.s_pid_min_erpm {
            self.running = true;
        }
    }

    /// One control cycle of `dt` seconds ending at time `now`, with what the motor did
    /// during the last one. Returns what the bridge does with the motor next.
    pub fn step(&mut self, now: f64, dt: f64, fb: MotorFeedback) -> Drive {
        self.now = self.now.max(now);
        self.account(dt, fb);
        let VescConfig { timeout_ms, timeout_brake_current, cc_min_current, s_pid_kp, s_pid_ki, s_pid_min_erpm, s_pid_allow_braking, s_pid_ramp_erpms_s, l_current_max, l_min_erpm, l_max_erpm, .. } = self.cfg;

        // A fault that has been held long enough clears.
        if self.fault != fault::NONE && self.now >= self.ignore_until {
            self.fault = fault::NONE;
        }

        // timeout.c: without a command for timeout_msec, set the timeout brake current
        // (again every cycle) and raise the flag; a new command clears it.
        if timeout_ms > 0.0 && self.now - self.last_update > timeout_ms / 1000.0 {
            self.mode = ControlMode::CurrentBrake;
            self.iq_set = timeout_brake_current.abs();
            if self.iq_set >= cc_min_current {
                self.running = true;
            }
            self.has_timeout = true;
        } else {
            self.has_timeout = false;
        }

        // The current modes switch the bridge off for commands below cc_min_current.
        if self.running && matches!(self.mode, ControlMode::Current | ControlMode::CurrentBrake | ControlMode::Handbrake) && self.iq_set.abs() < cc_min_current {
            self.mode = ControlMode::None;
            self.running = false;
        }

        if !self.running {
            self.speed_i_term = 0.0;
            self.duty_i_term = 0.0;
            self.duty_was_pi = false;
            self.action = if self.fault != fault::NONE {
                MotorAction::Faulted
            } else if self.has_timeout {
                MotorAction::TimedOut
            } else {
                MotorAction::Released
            };
            return Drive::Released;
        }

        let (drive, action) = match self.mode {
            ControlMode::Speed => {
                // foc_run_pid_control_speed: ramp the set-point, then regulate.
                if s_pid_ramp_erpms_s > 0.0 {
                    let step = s_pid_ramp_erpms_s * dt;
                    self.speed_set += (self.speed_command - self.speed_set).clamp(-step, step);
                    self.speed_set = self.speed_set.clamp(l_min_erpm, l_max_erpm);
                }
                if self.speed_set.abs() < s_pid_min_erpm {
                    // "Too low RPM set": the PID is reset, and the control loop brakes
                    // ("Brake when set ERPM is below min ERPM": duty control with duty 0).
                    self.speed_i_term = 0.0;
                    (self.duty_control(0.0, l_current_max, dt), MotorAction::SpeedBelowMinimum)
                } else {
                    let error = self.speed_set - fb.erpm;
                    let p_term = error * s_pid_kp / 20.0;
                    let mut output = (p_term + self.speed_i_term).clamp(-1.0, 1.0);
                    self.speed_i_term = if s_pid_ki < 1e-9 { 0.0 } else { (self.speed_i_term + error * s_pid_ki * dt / 20.0).clamp(-1.0, 1.0) };
                    if !s_pid_allow_braking && ((fb.erpm > 20.0 && output < 0.0) || (fb.erpm < -20.0 && output > 0.0)) {
                        output = 0.0;
                    }
                    self.duty_i_term = fb.current / l_current_max;
                    self.duty_was_pi = false;
                    (Drive::Current(output * l_current_max), MotorAction::SpeedControl)
                }
            }
            ControlMode::Duty => {
                let action = if self.duty_set == 0.0 { MotorAction::DutyZero } else { MotorAction::Duty };
                (self.duty_control(self.duty_set, l_current_max, dt), action)
            }
            ControlMode::Current => {
                self.duty_i_term = fb.current / l_current_max;
                self.duty_was_pi = false;
                (Drive::Current(self.iq_set), MotorAction::Current)
            }
            ControlMode::CurrentBrake | ControlMode::Handbrake => (Drive::Brake(self.iq_set), MotorAction::CurrentBrake),
            ControlMode::None | ControlMode::Pos => (Drive::Released, MotorAction::Released),
        };
        self.action = action;
        drive
    }

    /// The duty-cycle branch of the control loop in mcpwm_foc.c. When the duty has to come
    /// down by more than 1 % a PI controller on the current brings it down ("Truncating the
    /// duty cycle here would be dangerous"); otherwise the modulation is simply limited to
    /// the set duty, with the full current available.
    fn duty_control(&mut self, duty_set: f64, current_max: f64, dt: f64) -> Drive {
        let cfg = &self.cfg;
        let duty_now = self.fb.duty;
        let same_sign = |a: f64, b: f64| (a < 0.0) == (b < 0.0);
        if duty_set.abs() < duty_now.abs() - 0.01 && (!self.duty_was_pi || same_sign(self.duty_pi_duty_last, duty_now)) {
            self.duty_pi_duty_last = duty_now;
            self.duty_was_pi = true;
            if self.mode == ControlMode::Duty {
                // The integrator must not push the duty up while it is being brought down.
                if (duty_now > 0.0 && self.duty_i_term > 0.0) || (duty_now <= 0.0 && self.duty_i_term < 0.0) {
                    self.duty_i_term = 0.0;
                }
            }
            let error = duty_set - duty_now;
            let scale = 1.0 / self.fb.v_in.max(1.0);
            let p_term = error * cfg.duty_downramp_kp * scale;
            self.duty_i_term = (self.duty_i_term + error * cfg.duty_downramp_ki * dt * scale).clamp(-1.0, 1.0);
            let output = (p_term + self.duty_i_term).clamp(-1.0, 1.0);
            Drive::Current(output * current_max)
        } else {
            self.duty_i_term = self.fb.current / current_max;
            self.duty_was_pi = false;
            Drive::Duty { duty: duty_set, current_limit: current_max }
        }
    }

    /// Integrate what the telemetry reports.
    fn account(&mut self, dt: f64, fb: MotorFeedback) {
        self.fb = fb;
        // The tachometer counts commutation steps, six per electrical revolution
        // ("revolutions = tachometer / (3 * pole count)"): ERPM / 60 * 6 steps per second.
        let steps = fb.erpm / 10.0 * dt;
        self.tachometer += steps;
        self.tachometer_abs += steps.abs();
        // Power in equals power out (losses in the bridge are not modelled).
        let input_current = fb.current * fb.duty;
        self.avg_current.add(fb.current);
        self.avg_input_current.add(input_current);
        let (ah, wh) = (input_current * dt / 3600.0, input_current * fb.v_in * dt / 3600.0);
        if ah >= 0.0 {
            self.amp_hours += ah;
            self.watt_hours += wh;
        } else {
            self.amp_hours_charged -= ah;
            self.watt_hours_charged -= wh;
        }
        // The FETs warm up a little with current and cool towards ambient.
        self.temp_fet += (27.5 + 0.4 * fb.current.abs() - self.temp_fet) * (dt / 20.0).min(1.0);
        self.temp_motor += (29.0 + 0.9 * fb.current.abs() - self.temp_motor) * (dt / 60.0).min(1.0);
    }

    fn fw_version_payload(&self) -> Vec<u8> {
        let c = &self.cfg;
        let mut b = vec![comm::FW_VERSION, c.fw_major, c.fw_minor];
        b.extend_from_slice(c.hw_name.as_bytes());
        b.push(0);
        b.extend_from_slice(&c.uuid);
        b.push(0); // pairing_done
        b.push(0); // FW_TEST_VERSION_NUMBER
        b.push(0); // HW_TYPE_VESC
        b.push(0); // custom configurations
        b.push(0); // phase filters
        b.push(0); // QML UI in the hardware
        b.push(0); // QML UI in the app
        b.push(0); // NRF flags
        b.push(0); // FW_NAME "" and its terminator
        b.extend_from_slice(&0x5D3A_91C7u32.to_be_bytes()); // hardware configuration CRC
        b
    }

    fn values_payload(&mut self, id: u8, mask: u32) -> Vec<u8> {
        // buffer.c: floats are scaled and cast to integers (truncating towards zero).
        fn put16(b: &mut Vec<u8>, v: f64, scale: f64) {
            b.extend_from_slice(&((v * scale) as i16).to_be_bytes());
        }
        fn put32(b: &mut Vec<u8>, v: f64, scale: f64) {
            b.extend_from_slice(&((v * scale) as i32).to_be_bytes());
        }
        let on = |bit: u32| mask & (1 << bit) != 0;
        let mut b = vec![id];
        if id == comm::GET_VALUES_SELECTIVE {
            b.extend_from_slice(&mask.to_be_bytes());
        }
        if on(0) {
            put16(&mut b, self.temp_fet, 1e1);
        }
        if on(1) {
            put16(&mut b, self.temp_motor, 1e1);
        }
        if on(2) {
            let v = self.avg_current.read_reset();
            put32(&mut b, v, 1e2);
        }
        if on(3) {
            let v = self.avg_input_current.read_reset();
            put32(&mut b, v, 1e2);
        }
        if on(4) {
            put32(&mut b, 0.0, 1e2); // id: no field weakening
        }
        if on(5) {
            put32(&mut b, self.fb.current, 1e2); // iq
        }
        if on(6) {
            put16(&mut b, self.fb.duty, 1e3);
        }
        if on(7) {
            put32(&mut b, self.fb.erpm, 1e0);
        }
        if on(8) {
            put16(&mut b, self.fb.v_in, 1e1);
        }
        if on(9) {
            put32(&mut b, self.amp_hours, 1e4);
        }
        if on(10) {
            put32(&mut b, self.amp_hours_charged, 1e4);
        }
        if on(11) {
            put32(&mut b, self.watt_hours, 1e4);
        }
        if on(12) {
            put32(&mut b, self.watt_hours_charged, 1e4);
        }
        if on(13) {
            b.extend_from_slice(&(self.tachometer as i32).to_be_bytes());
        }
        if on(14) {
            b.extend_from_slice(&(self.tachometer_abs as i32).to_be_bytes());
        }
        if on(15) {
            b.push(self.fault);
        }
        if on(16) {
            put32(&mut b, 0.0, 1e6); // PID position: no encoder
        }
        if on(17) {
            b.push(self.cfg.controller_id);
        }
        if on(18) {
            for offset in [0.0, 0.4, -0.3] {
                put16(&mut b, self.temp_fet + offset, 1e1);
            }
        }
        if on(19) {
            put32(&mut b, 0.0, 1e3); // vd
        }
        if on(20) {
            put32(&mut b, self.fb.duty * self.fb.v_in, 1e3); // vq
        }
        if on(21) {
            b.push(self.has_timeout as u8);
        }
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::v2;
    use crate::vehicle::{Vehicle, VehicleParams};
    use robocar_hw::vesc as repo;

    const DT: f64 = 0.002;

    /// A VESC wired to a car.
    struct Rig {
        vesc: Vesc,
        car: Vehicle,
        t: f64,
    }

    impl Rig {
        fn new() -> Rig {
            Rig { vesc: Vesc::new(VescConfig::default()), car: Vehicle::new(VehicleParams::default(), v2(0.0, 0.0), 0.0), t: 0.0 }
        }

        fn send(&mut self, c: repo::Command) -> Vec<u8> {
            self.vesc.feed(self.t, &c.frame())
        }

        fn step(&mut self) {
            self.t += DT;
            let fb = MotorFeedback { erpm: self.car.erpm(), current: self.car.motor_current, duty: self.car.duty, v_in: self.car.params.battery_v };
            let drive = self.vesc.step(self.t, DT, fb);
            self.car.step(DT, drive, self.vesc.servo());
        }

        /// Run for `secs`, repeating `c` every 20 ms as robocar-vesc repeats cmd_vel.
        fn run(&mut self, secs: f64, c: Option<repo::Command>) {
            let n = (secs / DT).round() as usize;
            for i in 0..n {
                if i % 10 == 0 {
                    if let Some(c) = &c {
                        self.send(*c);
                    }
                }
                self.step();
            }
        }

        /// Distance rolled from now until the car stands still, repeating `c`.
        fn stop_with(&mut self, c: Option<repo::Command>) -> f64 {
            let start = self.car.odometer;
            let mut still = 0;
            for i in 0..10_000 {
                if i % 10 == 0 {
                    if let Some(c) = &c {
                        self.send(*c);
                    }
                }
                self.step();
                still = if self.car.speed == 0.0 { still + 1 } else { 0 };
                if still > 50 {
                    return self.car.odometer - start;
                }
            }
            panic!("still rolling at {} m/s", self.car.speed);
        }

        fn values(&mut self) -> repo::Values {
            let reply = self.send(repo::Command::GetValues);
            let packets = repo::Decoder::default().push(&reply);
            assert_eq!(packets.len(), 1);
            repo::Values::parse(&packets[0]).expect("the repo's driver parses the emulator's COMM_GET_VALUES")
        }
    }

    #[test]
    fn crc_matches_the_published_check_value() {
        // CRC-16/XMODEM of "123456789" (the catalogue's check value).
        assert_eq!(crc16(b"123456789"), 0x31C3);
        assert_eq!(crc16(&[]), 0);
        // The repo's driver computes the same.
        let mut rng = crate::rng::Rng::new(3);
        for len in [1usize, 2, 7, 74, 300] {
            let data: Vec<u8> = (0..len).map(|_| rng.below(256) as u8).collect();
            assert_eq!(crc16(&data), repo::crc16(&data), "len {len}");
        }
    }

    #[test]
    fn framing_follows_packet_c() {
        assert_eq!(frame(&[comm::GET_VALUES]), [2, 1, 4, 0x40, 0x84, 3]);
        assert!(frame(&[]).is_empty());
        let long = vec![0x55u8; 300];
        let f = frame(&long);
        assert_eq!(&f[..3], &[3, 1, 44]);
        assert_eq!(f.len(), 300 + 6);
        assert!(frame(&vec![0; MAX_PAYLOAD + 1]).is_empty());
        // The repo frames the same way.
        assert_eq!(frame(&long), repo::encode(&long));
        assert_eq!(frame(&[1, 2, 3]), repo::encode(&[1, 2, 3]));
    }

    #[test]
    fn decoder_resynchronises_like_the_firmware() {
        let mut d = PacketDecoder::default();
        // Noise, a zero-length packet, a packet with a bad CRC, then two good ones, fed a
        // byte at a time.
        let mut stream = vec![0xFF, 0x00, 0x02];
        stream.extend_from_slice(&[2, 0, 0, 0, 3]);
        let mut bad = frame(&[comm::ALIVE]);
        bad[3] ^= 0x01;
        stream.extend_from_slice(&bad);
        stream.extend_from_slice(&frame(&[comm::SET_RPM, 0, 0, 0x12, 0x34]));
        stream.extend_from_slice(&frame(&vec![9u8; 400]));
        let mut got = Vec::new();
        for b in stream {
            got.extend(d.push(&[b]));
        }
        assert_eq!(got.len(), 2, "{got:?}");
        assert_eq!(got[0], [comm::SET_RPM, 0, 0, 0x12, 0x34]);
        assert_eq!(got[1].len(), 400);
        assert!(d.skipped > 0);
        // A short payload in the long form is refused ("should use less length bytes").
        let mut d = PacketDecoder::default();
        let payload = [comm::ALIVE];
        let crc = crc16(&payload).to_be_bytes();
        assert!(d.push(&[3, 0, 1, comm::ALIVE, crc[0], crc[1], 3]).is_empty());
        // Whole packets in one read, and one split across reads.
        let mut d = PacketDecoder::default();
        let two = [frame(&[comm::ALIVE]), frame(&[comm::GET_VALUES])].concat();
        assert_eq!(d.push(&two[..8]).len(), 1);
        assert_eq!(d.push(&two[8..]), vec![vec![comm::GET_VALUES]]);
    }

    /// packet.c has no inter-byte timeout: a stray byte 3 followed by two bytes that read as
    /// a plausible length makes the firmware wait for that many bytes, and every command
    /// sent meanwhile is held back until they have come in.
    #[test]
    fn a_false_start_holds_commands_back_until_its_length_is_filled() {
        let mut d = PacketDecoder::default();
        assert!(d.push(&[3, 1, 0]).is_empty()); // "a 256-byte packet follows"
        let alive = frame(&[comm::ALIVE]);
        // 256 + 6 bytes are awaited; 3 are there, each command brings 6.
        for n in 1..=43 {
            assert!(d.push(&alive).is_empty(), "command {n} is held");
        }
        assert_eq!(d.push(&alive).len(), 44, "then all of them are processed at once");
    }

    /// Every command the repo's driver can send, as the firmware reads it.
    #[test]
    fn the_repos_commands_mean_what_the_node_intends() {
        let decode = |c: repo::Command| {
            let payloads = PacketDecoder::default().push(&c.frame());
            assert_eq!(payloads.len(), 1, "{c:?}");
            Command::parse(&payloads[0]).unwrap()
        };
        assert_eq!(decode(repo::Command::SetRpm(5537.0)), Command::SetRpm(5537.0));
        assert_eq!(decode(repo::Command::SetRpm(-4614.0)), Command::SetRpm(-4614.0));
        assert_eq!(decode(repo::Command::SetCurrent(0.0)), Command::SetCurrent(0.0));
        assert_eq!(decode(repo::Command::SetCurrent(-12.345)), Command::SetCurrent(-12.345));
        assert_eq!(decode(repo::Command::SetCurrentBrake(10.0)), Command::SetCurrentBrake(10.0));
        assert_eq!(decode(repo::Command::SetDuty(0.25)), Command::SetDuty(0.25));
        assert_eq!(decode(repo::Command::SetPos(90.0)), Command::SetPos(90.0));
        assert_eq!(decode(repo::Command::SetServoPos(0.5304)), Command::SetServoPos(0.53));
        assert_eq!(decode(repo::Command::SetServoPos(0.15)), Command::SetServoPos(0.15));
        assert_eq!(decode(repo::Command::GetValues), Command::GetValues);
        assert_eq!(decode(repo::Command::FwVersion), Command::FwVersion);
        assert_eq!(decode(repo::Command::Alive), Command::Alive);
        // The ids agree.
        assert_eq!(
            [repo::comm::FW_VERSION, repo::comm::GET_VALUES, repo::comm::SET_DUTY, repo::comm::SET_CURRENT, repo::comm::SET_CURRENT_BRAKE, repo::comm::SET_RPM, repo::comm::SET_POS, repo::comm::SET_SERVO_POS, repo::comm::ALIVE],
            [comm::FW_VERSION, comm::GET_VALUES, comm::SET_DUTY, comm::SET_CURRENT, comm::SET_CURRENT_BRAKE, comm::SET_RPM, comm::SET_POS, comm::SET_SERVO_POS, comm::ALIVE]
        );
    }

    #[test]
    fn malformed_and_unknown_commands_are_recorded_and_harmless() {
        let mut v = Vesc::new(VescConfig::default());
        assert!(v.feed(1.0, &frame(&[comm::SET_RPM, 0, 1])).is_empty());
        assert!(v.feed(1.5, &frame(&[14])).is_empty()); // COMM_GET_MCCONF: not emulated
        let log = v.take_log();
        assert_eq!(log, vec![CommandRecord { t: 1.0, command: Command::Malformed(comm::SET_RPM) }, CommandRecord { t: 1.5, command: Command::Other(14) }]);
        assert_eq!(v.control_mode(), ControlMode::None);
        assert!(v.take_log().is_empty());
    }

    #[test]
    fn the_repos_driver_reads_the_firmware_version() {
        let mut rig = Rig::new();
        let reply = rig.send(repo::Command::FwVersion);
        let packets = repo::Decoder::default().push(&reply);
        assert_eq!(packets.len(), 1);
        let fw = repo::FwVersion::parse(&packets[0]).unwrap();
        assert_eq!((fw.major, fw.minor, fw.hw_name.as_str()), (6, 5, "60_MK6"));
        // The layout of commands.c: id, major, minor, name, NUL, 12 bytes of UUID, 8 flag
        // bytes, the empty firmware name's NUL, 4 bytes of CRC.
        assert_eq!(packets[0].len(), 3 + 6 + 1 + 12 + 8 + 1 + 4);
    }

    #[test]
    fn the_repos_driver_reads_get_values() {
        let mut rig = Rig::new();
        rig.run(4.0, Some(repo::Command::SetRpm(5537.0)));
        // The currents are means since the previous read: read once to start a fresh mean.
        rig.values();
        rig.run(0.2, Some(repo::Command::SetRpm(5537.0)));
        let reply = rig.send(repo::Command::GetValues);
        let packets = repo::Decoder::default().push(&reply);
        // 73 bytes of values after the id in firmware 6.05.
        assert_eq!(packets[0].len(), 74);
        let v = repo::Values::parse(&packets[0]).unwrap();
        let car = &rig.car;
        assert!((v.erpm - car.erpm()).abs() <= 1.0, "{} vs {}", v.erpm, car.erpm());
        assert!((v.erpm - 5537.0).abs() < 60.0, "regulated to the set speed: {}", v.erpm);
        assert!((v.duty_cycle - car.duty).abs() <= 0.001);
        assert!((v.voltage_input - 14.8).abs() < 0.05);
        assert!((v.current_motor - car.motor_current).abs() < 0.5, "{} vs {}", v.current_motor, car.motor_current);
        assert!(v.current_input > 0.0 && v.current_input < v.current_motor);
        assert_eq!(v.fault_code, 0);
        assert!((v.temp_fet - 27.5).abs() < 3.0 && v.temp_motor > 28.0);
        // Six tachometer steps per electrical revolution: distance = steps * 10 / ERPM-per-m/s.
        let from_tach = v.tachometer as f64 * 10.0 / car.params.erpm_per_mps;
        assert!((from_tach - car.odometer).abs() < 0.01, "{from_tach} vs {}", car.odometer);
        assert_eq!(v.tachometer, v.tachometer_abs);
        assert!(v.amp_hours > 0.0 && v.watt_hours > v.amp_hours);
        // Driving backwards the tachometer counts down and its absolute twin up.
        rig.stop_with(Some(repo::Command::SetCurrent(0.0)));
        let before = rig.values();
        rig.run(2.0, Some(repo::Command::SetRpm(-3000.0)));
        let after = rig.values();
        assert!(after.erpm < -2900.0);
        assert!(after.tachometer < before.tachometer && after.tachometer_abs > before.tachometer_abs);
        let (up, down) = (after.tachometer_abs - before.tachometer_abs, before.tachometer - after.tachometer);
        assert!((up - down).abs() <= 1, "{up} vs {down}");
    }

    #[test]
    fn selective_values_carry_the_mask_and_only_those_fields() {
        let mut rig = Rig::new();
        rig.run(1.0, Some(repo::Command::SetRpm(3000.0)));
        // RPM (bit 7) and input voltage (bit 8).
        let mask: u32 = (1 << 7) | (1 << 8);
        let mut req = vec![comm::GET_VALUES_SELECTIVE];
        req.extend_from_slice(&mask.to_be_bytes());
        let reply = rig.vesc.feed(rig.t, &frame(&req));
        let p = PacketDecoder::default().push(&reply).remove(0);
        assert_eq!(p.len(), 1 + 4 + 4 + 2);
        assert_eq!(&p[1..5], &mask.to_be_bytes());
        let rpm = i32::from_be_bytes([p[5], p[6], p[7], p[8]]);
        assert!((rpm as f64 - rig.car.erpm()).abs() <= 1.0);
        assert_eq!(i16::from_be_bytes([p[9], p[10]]), 148);
    }

    #[test]
    fn speed_control_reaches_the_commanded_speed() {
        let mut rig = Rig::new();
        // 1.2 m/s, the navigator's cruise speed.
        let erpm = 1.2 * 4614.0;
        let mut peak: f64 = 0.0;
        let mut t_90 = None;
        for i in 0..2000 {
            if i % 10 == 0 {
                rig.send(repo::Command::SetRpm(erpm));
            }
            rig.step();
            peak = peak.max(rig.car.speed);
            if t_90.is_none() && rig.car.speed > 0.9 * 1.2 {
                t_90 = Some(rig.t);
            }
        }
        assert_eq!(rig.vesc.action(), MotorAction::SpeedControl);
        assert!((rig.car.speed - 1.2).abs() < 0.02, "{}", rig.car.speed);
        assert!(peak < 1.2 * 1.15, "overshoot to {peak}");
        let t_90 = t_90.unwrap();
        assert!(t_90 > 0.2 && t_90 < 1.0, "90 % after {t_90} s");
        // The set-point ramps at 25000 ERPM/s: it cannot be there before 0.22 s.
        assert!(t_90 > erpm * 0.9 / 25_000.0);
    }

    /// The heart of the matter: how far the car rolls depends on HOW it is told to stop.
    #[test]
    fn each_way_of_stopping_stops_differently() {
        let stop = |c: Option<repo::Command>| {
            let mut rig = Rig::new();
            rig.run(4.0, Some(repo::Command::SetRpm(1.2 * 4614.0)));
            let v0 = rig.car.speed;
            assert!((v0 - 1.2).abs() < 0.02, "{v0}");
            let d = rig.stop_with(c);
            (d, rig, v0)
        };

        // What robocar-vesc sends for a zero speed: the motor is released and the car
        // coasts as far as drag lets it, about a metre.
        let (coast, rig, v0) = stop(Some(repo::Command::SetCurrent(0.0)));
        assert_eq!(rig.vesc.action(), MotorAction::Released);
        let free = rig.car.params.coast_distance(v0);
        assert!((coast - free).abs() < 0.01, "{coast} vs {free}");
        assert!(coast > 0.95);

        // Speed control to zero: the set-point ramps down (25000 ERPM/s), and below
        // 900 ERPM the firmware brakes with duty 0.
        let (pid, rig, _) = stop(Some(repo::Command::SetRpm(0.0)));
        assert_eq!(rig.vesc.action(), MotorAction::SpeedBelowMinimum);
        assert!(pid < 0.45 && pid > 0.1, "{pid}");

        // A brake current: 20 A while the motor can generate it, fading below 0.67 m/s.
        let (brake, rig, _) = stop(Some(repo::Command::SetCurrentBrake(20.0)));
        assert_eq!(rig.vesc.action(), MotorAction::CurrentBrake);
        assert!((brake - 0.21).abs() < 0.03, "{brake}");
        let (weak, _, _) = stop(Some(repo::Command::SetCurrentBrake(5.0)));
        assert!(weak > brake && weak < coast);

        // Duty 0.
        let (duty, rig, _) = stop(Some(repo::Command::SetDuty(0.0)));
        assert_eq!(rig.vesc.action(), MotorAction::DutyZero);
        assert!(duty < coast / 2.0, "{duty}");

        // Silence: the node died or the cable came off. Until a second after the last
        // command (sent 20 ms before) the speed PID holds the speed, then the firmware times
        // out and releases: 1.2 m, and another metre.
        let (silent, rig, v0) = stop(None);
        assert_eq!(rig.vesc.action(), MotorAction::TimedOut);
        assert!(rig.vesc.has_timeout());
        assert!((silent - (0.98 * v0 + free)).abs() < 0.03, "{silent}");
        println!("stop from 1.2 m/s: SET_CURRENT 0 {coast:.2} m, SET_RPM 0 {pid:.2} m, SET_CURRENT_BRAKE 20 A {brake:.2} m, 5 A {weak:.2} m, SET_DUTY 0 {duty:.2} m, silence {silent:.2} m");
    }

    #[test]
    fn speed_commands_below_the_minimum_do_not_drive_the_car() {
        // From rest, 0.15 m/s (692 ERPM, under the 900 minimum) does not start the motor.
        let mut rig = Rig::new();
        rig.run(2.0, Some(repo::Command::SetRpm(0.15 * 4614.0)));
        assert_eq!(rig.car.speed, 0.0);
        assert_eq!(rig.vesc.action(), MotorAction::Released);
        assert_eq!(rig.vesc.control_mode(), ControlMode::Speed);
        // 0.25 m/s (1154 ERPM) does.
        rig.run(2.0, Some(repo::Command::SetRpm(0.25 * 4614.0)));
        assert!((rig.car.speed - 0.25).abs() < 0.02, "{}", rig.car.speed);
        // Slowing a moving car to 0.15 m/s does not make it creep: it is braked to a halt.
        rig.run(2.0, Some(repo::Command::SetRpm(0.15 * 4614.0)));
        assert_eq!(rig.car.speed, 0.0);
        assert_eq!(rig.vesc.action(), MotorAction::SpeedBelowMinimum);
        // And it starts again from there.
        rig.run(2.0, Some(repo::Command::SetRpm(0.5 * 4614.0)));
        assert!((rig.car.speed - 0.5).abs() < 0.02);
    }

    #[test]
    fn without_braking_allowed_the_speed_pid_only_coasts_down() {
        let down = |allow: bool| {
            let mut rig = Rig::new();
            rig.vesc.cfg.s_pid_allow_braking = allow;
            rig.run(3.0, Some(repo::Command::SetRpm(2.0 * 4614.0)));
            let start = rig.car.odometer;
            // Slow to 0.5 m/s; measure the distance until it gets there.
            for i in 0..5000 {
                if i % 10 == 0 {
                    rig.send(repo::Command::SetRpm(0.5 * 4614.0));
                }
                rig.step();
                if rig.car.speed <= 0.52 {
                    break;
                }
            }
            rig.car.odometer - start
        };
        let (braked, coasted) = (down(true), down(false));
        assert!(braked < 0.8, "{braked}");
        assert!(coasted > 2.0 * braked, "{coasted} vs {braked}");
    }

    #[test]
    fn timeout_is_fed_by_motor_commands_only() {
        let mut rig = Rig::new();
        rig.run(1.0, Some(repo::Command::SetRpm(4614.0)));
        assert!(!rig.vesc.has_timeout());
        // Servo commands and polling keep coming, motor commands stop.
        for i in 0..600 {
            if i % 10 == 0 {
                rig.send(repo::Command::SetServoPos(0.4));
                rig.send(repo::Command::GetValues);
            }
            rig.step();
            let since = rig.t - 1.0;
            if since < 0.95 {
                assert!(!rig.vesc.has_timeout(), "at {since}");
                assert_eq!(rig.vesc.action(), MotorAction::SpeedControl);
            }
            if since > 1.05 {
                assert!(rig.vesc.has_timeout(), "at {since}");
                assert_eq!(rig.vesc.action(), MotorAction::TimedOut);
            }
        }
        // The status byte, the last of COMM_GET_VALUES, reports it.
        let reply = rig.send(repo::Command::GetValues);
        let p = PacketDecoder::default().push(&reply).remove(0);
        assert_eq!(p[73], 1);
        // COMM_ALIVE alone keeps the timeout away but commands nothing.
        rig.run(0.5, Some(repo::Command::Alive));
        assert!(!rig.vesc.has_timeout());
        assert_eq!(rig.vesc.action(), MotorAction::Released);
        // A motor command resumes at once.
        rig.run(1.5, Some(repo::Command::SetRpm(4614.0)));
        assert_eq!(rig.vesc.action(), MotorAction::SpeedControl);
        assert!((rig.car.speed - 1.0).abs() < 0.03, "{}", rig.car.speed);
    }

    #[test]
    fn a_timeout_brake_current_brakes_instead_of_releasing() {
        let mut rig = Rig::new();
        rig.vesc.cfg.timeout_brake_current = 20.0;
        rig.run(3.0, Some(repo::Command::SetRpm(1.2 * 4614.0)));
        let d = rig.stop_with(None);
        assert_eq!(rig.vesc.action(), MotorAction::CurrentBrake);
        assert!(rig.vesc.has_timeout());
        assert!((d - (1.18 + 0.21)).abs() < 0.06, "{d}");
    }

    #[test]
    fn servo_output_needs_enabling() {
        let mut rig = Rig::new();
        assert_eq!(rig.vesc.servo(), Some(0.5), "the output starts in the middle");
        rig.send(repo::Command::SetServoPos(0.15));
        assert_eq!(rig.vesc.servo(), Some(0.15));
        rig.run(0.5, None);
        assert!((rig.car.steer - 0.3135).abs() < 1e-3);
        rig.vesc.feed(rig.t, &frame(&[comm::SET_SERVO_POS, 0x7F, 0xFF])); // 32.767: clamped
        assert_eq!(rig.vesc.servo(), Some(1.0));
        // A VESC with the firmware's default app configuration ignores the command.
        let mut v = Vesc::new(VescConfig { servo_out_enable: false, ..Default::default() });
        v.feed(0.0, &repo::Command::SetServoPos(0.15).frame());
        assert_eq!(v.servo(), None);
        assert_eq!(v.take_log()[0].command, Command::SetServoPos(0.15));
    }

    #[test]
    fn a_fault_switches_the_motor_off_and_ignores_commands_for_a_while() {
        let mut rig = Rig::new();
        rig.run(2.0, Some(repo::Command::SetRpm(1.2 * 4614.0)));
        rig.vesc.inject_fault(fault::ABS_OVER_CURRENT);
        rig.run(0.3, Some(repo::Command::SetRpm(1.2 * 4614.0)));
        assert_eq!(rig.vesc.action(), MotorAction::Faulted);
        assert!(rig.car.speed < 1.1);
        assert_eq!(rig.values().fault_code, fault::ABS_OVER_CURRENT);
        // After the stop time the fault clears and the repeated command takes again.
        rig.run(2.0, Some(repo::Command::SetRpm(1.2 * 4614.0)));
        assert_eq!(rig.values().fault_code, 0);
        assert_eq!(rig.vesc.action(), MotorAction::SpeedControl);
        assert!((rig.car.speed - 1.2).abs() < 0.03);
    }

    #[test]
    fn reboot_forgets_everything() {
        let mut rig = Rig::new();
        rig.run(1.0, Some(repo::Command::SetRpm(4614.0)));
        rig.send(repo::Command::SetServoPos(0.2));
        rig.vesc.feed(rig.t, &frame(&[comm::REBOOT]));
        assert_eq!(rig.vesc.control_mode(), ControlMode::None);
        assert_eq!(rig.vesc.servo(), Some(0.5));
        assert_eq!(rig.vesc.tachometer(), (0, 0));
        rig.step();
        assert_eq!(rig.vesc.action(), MotorAction::Released);
    }

    #[test]
    fn commands_are_logged_with_their_time() {
        let mut rig = Rig::new();
        rig.run(0.1, Some(repo::Command::SetRpm(2000.0)));
        rig.send(repo::Command::SetServoPos(0.3));
        let log = rig.vesc.take_log();
        assert_eq!(log.len(), 6);
        assert_eq!(log[0], CommandRecord { t: 0.0, command: Command::SetRpm(2000.0) });
        assert!((log[1].t - 0.02).abs() < 1e-9);
        assert_eq!(log[5].command, Command::SetServoPos(0.3));
        assert_eq!(rig.vesc.commands_received, 6);
    }

    /// A caution rather than a fact about any particular car. When the speed set-point
    /// drops below `s_pid_min_erpm` the firmware hands over from the speed PID to duty
    /// control with duty 0. If the PID is braking so hard at that moment that the bridge
    /// already applies a reverse voltage (duty below -1 %), the hand-over enters the
    /// duty "down-ramp" PI controller, whose integrator starts at the present braking
    /// current and unwinds slowly: the motor keeps pushing backwards after the car has
    /// stopped and rolls it back. Whether that happens depends on the winding resistance
    /// and on how hard the PID brakes, so it has to be looked at on the real car.
    #[test]
    fn braking_into_the_minimum_speed_window_depends_on_the_motor() {
        let rolled_back = |ohm: f64| {
            let mut rig = Rig::new();
            rig.car.params.winding_ohm = ohm;
            rig.run(4.0, Some(repo::Command::SetRpm(1.2 * 4614.0)));
            let (odometer, net) = (rig.car.odometer, rig.car.net_distance);
            rig.stop_with(Some(repo::Command::SetRpm(0.0)));
            // Forwards and backwards both count on the odometer.
            ((rig.car.odometer - odometer) - (rig.car.net_distance - net)) / 2.0
        };
        assert_eq!(rolled_back(0.022), 0.0);
        let back = rolled_back(0.04);
        assert!(back > 0.1, "{back}");
        println!("with 0.04 ohm the car rolls back {back:.2} m after a SET_RPM 0 stop from 1.2 m/s");
    }
}
