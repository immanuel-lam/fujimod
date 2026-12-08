//! External XP5 controls and GPIO inputs of an opened XP5 session.
pub use crate::keys::Key;
use fujimod_emulator_devices::xp5::pins::SharedPins;
use fujimod_emulator_ip::usb::dwc3::{Dwc3, Reply};
use fujimod_emulator_session::Session;
pub use fujimod_emulator_ip::usb::msc::{DriveSpec, Transport};

/// External XP5 controls retained after device construction, for the session
/// `boot::open` returned with them. Their modeled state is checkpointed by the
/// devices that consume them.
pub struct Inputs {
    pins: SharedPins,
    panel: Option<PanelInputs>,
    gpio_devices: Vec<usize>,
    usb: Option<UsbWiring>,
    /// The HDMI transmitter, which owns the sink's hot-plug line.
    hdmi: Option<usize>,
}

/// The devices one USB cable reaches: the DWC3 core (data lines), the
/// connection-status word (0xff90e300 bit 0 on the X-T5) and the SPI
/// controllers that may carry the power controller (supply detection in
/// register 0x12 bits 5:4).
pub(crate) struct UsbWiring {
    pub controller: usize,
    pub status: Option<usize>,
    pub serial: Vec<usize>,
}

/// Power-controller register 0x12 bits 5:4 read 0x10 while a data host's
/// supply is present (X-T5 4.31 0x13d5914: 0x10 is the host port case; 0x20
/// and 0x30 are charger types; 0 is no supply).
const VBUS_REGISTER: u8 = 0x12;
const VBUS_MASK: u16 = 0x30;
const VBUS_HOST: u16 = 0x10;
/// Power-controller register 0x0e: Type-C attach state (bit 6 sink attached,
/// bits 15:14 orientation), read by X-T5 4.31 0x13d7450.
const TYPE_C_REGISTER: u8 = 0x0e;
/// The power controller's alert output: GIC INTID 121, edge-triggered. X-T5
/// 4.31 (and X-H2 5.30, the same table) registers its handler at 0x13d60c4 from
/// GPIO interrupt descriptor 0xbb (0x18ea918: INTID 0x79, trigger 3 = edge);
/// the handler 0x13d5568 marks the register-cache group 1 stale, which holds
/// register 0x0e (row 0x1c09360), and the power poll 0x13d60f8 re-reads it
/// at 0x13d6190 (0x13d59bc, also the copy at 0x2028994). Without the alert the
/// row keeps the value read at boot (0x0001, nothing attached), whatever is
/// plugged in later.
const POWER_ALERT_LINE: u32 = 121;

/// How key names and dial positions reach a session's switch panel.
pub struct PanelInputs {
    pub options: crate::ladders::Options,
    pub names: crate::panel::Names,
    pub ticks_per_second: u64,
}
impl PanelInputs {
    fn at(&self, at_ns: u64) -> u64 {
        (u128::from(at_ns) * u128::from(self.ticks_per_second) / 1_000_000_000) as u64
    }
    fn control(&self, key: Key) -> Result<&str, String> {
        self.names
            .keys
            .get(&key)
            .map(|(id, _)| id.as_str())
            .ok_or_else(|| format!("{key:?} is not a control of this body"))
    }
    /// The panel input for one key edge; a detent's release has none.
    fn input(&self, key: Key, pressed: bool) -> Result<Option<Scheduled>, String> {
        let rotary = |names: &Option<(String, String)>, steps| {
            names
                .as_ref()
                .map(|(id, _)| Scheduled::Rotate {
                    id: id.clone(),
                    steps,
                })
                .ok_or_else(|| format!("{key:?} is not a control of this body"))
        };
        let shutter = || {
            self.names
                .shutter
                .as_ref()
                .map(|((id, _), _)| id.clone())
                .ok_or_else(|| "this body has no shutter button".to_string())
        };
        Ok(Some(match (key, pressed) {
            (Key::RearPlus | Key::RearMinus | Key::FrontPlus | Key::FrontMinus, false) => {
                return Ok(None);
            }
            (Key::RearPlus, true) => rotary(&self.names.rear_dial, 1)?,
            (Key::RearMinus, true) => rotary(&self.names.rear_dial, -1)?,
            (Key::FrontPlus, true) => rotary(&self.names.front_dial, 1)?,
            (Key::FrontMinus, true) => rotary(&self.names.front_dial, -1)?,
            (Key::ShutterHalf, true) => Scheduled::Press {
                id: shutter()?,
                stage: Some("half".into()),
            },
            (Key::ShutterFull, true) => Scheduled::Press {
                id: shutter()?,
                stage: Some("full".into()),
            },
            (Key::ShutterHalf, false) => Scheduled::Release { id: shutter()? },
            (Key::ShutterFull, false) => Scheduled::Press {
                id: shutter()?,
                stage: Some("half".into()),
            },
            (key, true) => Scheduled::Press {
                id: self.control(key)?.into(),
                stage: None,
            },
            (key, false) => Scheduled::Release {
                id: self.control(key)?.into(),
            },
        }))
    }
    fn position(&self, dial: &str, position: &str) -> Result<Scheduled, String> {
        let wanted = dial.trim();
        if let Some(((id, _), _)) = self.names.eye_sensor.as_ref().filter(|((id, _), _)| {
            wanted.eq_ignore_ascii_case(id) || wanted.eq_ignore_ascii_case("eye")
        }) {
            return Ok(Scheduled::Position {
                id: id.clone(),
                position: position.trim().to_ascii_lowercase(),
            });
        }
        let (model, label) = if let Some(found) = self.options.dials.iter().find(|d| {
            d.name.eq_ignore_ascii_case(wanted)
                || d.aliases.iter().any(|a| a.eq_ignore_ascii_case(wanted))
        }) {
            let label = found
                .positions
                .iter()
                .find(|p| {
                    let name = position.trim();
                    std::iter::once(&p.label).chain(&p.aliases).any(|l| l.eq_ignore_ascii_case(name))
                        || matches!((p.label.parse::<f64>(), name.parse::<f64>()), (Ok(a), Ok(b)) if (a - b).abs() < 1e-9)
                })
                .ok_or_else(|| format!("{} has no position {position}", found.name))?;
            (found.name.clone(), label.label.clone())
        } else if let Some(found) = self
            .options
            .switches
            .iter()
            .find(|s| s.name.eq_ignore_ascii_case(wanted))
        {
            let label = [&found.set, &found.clear]
                .into_iter()
                .find(|l| l.eq_ignore_ascii_case(position.trim()))
                .ok_or_else(|| format!("{} has no position {position}", found.name))?;
            (found.name.clone(), label.clone())
        } else {
            return Err(format!("this body has no dial or switch {dial}"));
        };
        let (id, _) = self
            .names
            .positions
            .get(&model)
            .ok_or_else(|| format!("{model} has no catalog control"))?;
        Ok(Scheduled::Position {
            id: id.clone(),
            position: label,
        })
    }
}
use fujimod_emulator_session::contact_driver::Scheduled;

impl Inputs {
    /// Send key edges and position changes to the session's switch panel.
    pub fn use_panel(&mut self, panel: PanelInputs) {
        self.panel = Some(panel);
    }
    pub(crate) fn new(
        pins: SharedPins,
        gpio_devices: Vec<usize>,
        usb: Option<UsbWiring>,
        hdmi: Option<usize>,
    ) -> Self {
        Self {
            pins,
            panel: None,
            gpio_devices,
            usb,
            hdmi,
        }
    }

    /// Whether the board has an HDMI transmitter.
    pub fn has_hdmi_transmitter(&self) -> bool {
        self.hdmi.is_some()
    }

    /// Plug an HDMI sink into the body's HDMI connector, or unplug it, at the current device
    /// time. Refused on a board without a transmitter or a body without a connector.
    pub fn hdmi_cable(&self, session: &mut Session, connected: bool) -> Result<(), String> {
        use fujimod_emulator_xp5_io::hdmi_transmitter::HdmiTransmitter;
        let id = self
            .hdmi
            .ok_or("this XP5 board declares no HDMI transmitter")?;
        session
            .board
            .with_device_inputs::<HdmiTransmitter, _>(id, |transmitter, now| {
                transmitter.set_connected(now, connected)
            })
    }

    fn panel(&self) -> Result<&PanelInputs, String> {
        self.panel
            .as_ref()
            .ok_or_else(|| "this XP5 body has no physical controls; inputs are refused".into())
    }

    fn usb(&self) -> Result<&UsbWiring, String> {
        self.usb
            .as_ref()
            .ok_or_else(|| "this XP5 board declares no USB device controller".into())
    }

    /// Plug or unplug a USB cable from a data host: the connection-status
    /// word, the power controller's supply bits and the DWC3 data lines change
    /// together, at the current device time.
    pub fn usb_cable(&self, session: &mut Session, connected: bool) -> Result<(), String> {
        use fujimod_emulator_xp5_io::{connection_status::ConnectionStatus, spi::Spi};
        let usb = self.usb()?;
        if let Some(status) = usb.status {
            session
                .board
                .with_device_inputs::<ConnectionStatus, _>(status, |s, _| {
                    s.set_connected(connected);
                    Ok(())
                })?;
        }
        let mut power = None;
        for &id in &usb.serial {
            if session
                .board
                .with_device::<Spi, _>(id, |spi| spi.has_part("power-controller"))?
                && power.replace(id).is_some()
            {
                return Err("more than one XP5 power controller is attached".into());
            }
        }
        let power = power.ok_or("the XP5 board has no power controller for the USB supply")?;
        session
            .board
            .with_device_inputs::<Spi, _>(power, |spi, _| {
                spi.set_part_input(
                    "power-controller",
                    VBUS_REGISTER,
                    VBUS_MASK,
                    if connected { VBUS_HOST } else { 0 },
                )
            })?;
        self.usb_link(session, connected)
    }

    /// Plug (Some) or unplug (None) a USB-C mass-storage drive while the
    /// camera is the USB host: VBUS is the camera's own supply to the drive
    /// (connection-status bit 0), the power controller's Type-C register 0x0e
    /// reports a sink with the plug's orientation (0x4041 for CC1, 0x8041 for
    /// CC2, as an X-T5 read them with an RTL9210B enclosure; 0x0001 with
    /// nothing attached; a change pulses the controller's alert line, so the
    /// firmware re-reads it) and the drive appears on the DWC3 host side's
    /// USB 3 port.
    pub fn usb_drive(
        &self,
        session: &mut Session,
        drive: Option<fujimod_emulator_ip::usb::msc::DriveSpec>,
    ) -> Result<(), String> {
        use fujimod_emulator_xp5_io::{connection_status::ConnectionStatus, spi::Spi};
        let usb = self.usb()?;
        let plugged = drive.is_some();
        let type_c = match &drive {
            Some(spec) if (spec.orientation ^ u8::from(spec.cc_wrong)) == 0 => 0x4041,
            Some(_) => 0x8041,
            None => 0x0001,
        };
        if let Some(status) = usb.status {
            session
                .board
                .with_device_inputs::<ConnectionStatus, _>(status, |s, _| {
                    s.set_connected(plugged);
                    Ok(())
                })?;
        }
        for &id in &usb.serial {
            if session
                .board
                .with_device::<Spi, _>(id, |spi| spi.has_part("power-controller"))?
            {
                session
                    .board
                    .with_device_inputs::<Spi, _>(id, |spi, _| {
                        spi.set_part_input_alerting(
                            "power-controller",
                            TYPE_C_REGISTER,
                            0xffff,
                            type_c,
                            POWER_ALERT_LINE,
                        )
                    })?;
            }
        }
        session
            .board
            .with_device_inputs::<Dwc3, _>(usb.controller, |usb, now| usb.attach_drive(now, drive))
    }

    /// Only the DWC3 data lines, without the supply or status inputs.
    pub fn usb_link(&self, session: &mut Session, connected: bool) -> Result<(), String> {
        session
            .board
            .with_device_inputs::<Dwc3, _>(self.usb()?.controller, |usb, now| {
                usb.link(now, connected)
            })
    }

    pub fn usb_bus_reset(&self, session: &mut Session) -> Result<(), String> {
        session
            .board
            .with_device_inputs::<Dwc3, _>(self.usb()?.controller, |usb, now| usb.bus_reset(now))
    }

    /// Queue one host transaction on a DWC3 physical endpoint; returns its id.
    pub fn usb_transaction(
        &self,
        session: &mut Session,
        endpoint: usize,
        setup: bool,
        out: Option<Vec<u8>>,
    ) -> Result<u64, String> {
        session
            .board
            .with_device_inputs::<Dwc3, _>(self.usb()?.controller, |usb, now| {
                usb.transaction(now, endpoint, setup, out)
            })
    }

    /// True while the camera's xHCI runs with its root port powered: the
    /// camera then sources VBUS, which a bus-powered drive needs.
    pub fn usb_host_sourcing(&self, session: &Session) -> Result<bool, String> {
        session
            .board
            .with_device::<Dwc3, _>(self.usb()?.controller, |usb| usb.host_sourcing_vbus())
    }

    pub fn usb_reply(&self, session: &Session, id: u64) -> Result<Option<Reply>, String> {
        session
            .board
            .with_device::<Dwc3, _>(self.usb()?.controller, |usb| usb.reply(id).cloned())
    }

    pub fn usb_consume(&self, session: &mut Session, id: u64) -> Result<(), String> {
        session
            .board
            .with_device_inputs::<Dwc3, _>(self.usb()?.controller, |usb, _| usb.consume_reply(id))
    }

    /// The DWC3 saved state (registers, endpoints, running) as JSON.
    pub fn usb_state(&self, session: &Session) -> Result<serde_json::Value, String> {
        use fujimod_emulator_devices::Device;
        session
            .board
            .with_device::<Dwc3, _>(self.usb()?.controller, |usb| usb.save())
    }

    /// Queue a physical XP5 key edge at an absolute guest nanosecond.
    pub fn key(
        &self,
        session: &mut Session,
        at_ns: u64,
        key: Key,
        pressed: bool,
    ) -> Result<(), String> {
        let panel = self.panel()?;
        match panel.input(key, pressed)? {
            Some(input) => session.schedule_input(panel.at(at_ns), input),
            None => Ok(()),
        }
    }

    /// Queue a latched dial or switch position change (`iso`, `ss`, `ev`,
    /// `drive`, `focus`, `mode`, `power` on the X-T5) at an absolute guest
    /// nanosecond.
    pub fn set_position(
        &self,
        session: &mut Session,
        at_ns: u64,
        dial: &str,
        position: &str,
    ) -> Result<(), String> {
        let panel = self.panel()?;
        session.schedule_input(panel.at(at_ns), panel.position(dial, position)?)
    }

    /// Drive one external XP5 GPIO input level and wake its registered devices.
    pub fn gpio(
        &self,
        session: &mut Session,
        port: usize,
        pin: usize,
        high: bool,
    ) -> Result<(), String> {
        if port >= 20 || pin >= 16 {
            return Err("XP5 GPIO input is outside the declared pin range".into());
        }
        self.pins
            .lock()
            .map_err(|_| "XP5 GPIO pins poisoned")?
            .set_input(port, pin, high);
        for &device in &self.gpio_devices {
            session.board.inputs_changed(device)?;
        }
        Ok(())
    }

    pub fn gpio_level(&self, port: usize, pin: usize) -> Result<bool, String> {
        if port >= 20 || pin >= 16 {
            return Err("XP5 GPIO input is outside the declared pin range".into());
        }
        Ok(self
            .pins
            .lock()
            .map_err(|_| "XP5 GPIO pins poisoned")?
            .level(port, pin)
            != 0)
    }

    pub fn gpio_input_levels(&self, port: usize) -> Result<u32, String> {
        if port >= 20 {
            return Err("XP5 GPIO port is outside the declared pin range".into());
        }
        Ok(self
            .pins
            .lock()
            .map_err(|_| "XP5 GPIO pins poisoned")?
            .word(port))
    }
}

/// A USB drive schedule from `FUJIMOD_USB_DRIVE`:
/// `image=PATH,plug=A|B,at_ms=N[,unplug_ms=M][,replug_ms=R][,descriptors=rtl9210|bot|uas|vendor|hub]
/// [,speed=10g|5g][,sectors=N][,not_ready=N]`.
/// Plug A is CC1 (orientation 0), plug B CC2 (orientation 1), the two ways an
/// X-T5 owner plugged the same enclosure on 2026-12-07.
pub fn usb_drive_schedule(text: &str) -> Result<Vec<(u64, Option<DriveSpec>)>, String> {
    let mut image = None;
    let mut orientation = None;
    let mut at = None;
    let mut unplug = None;
    let mut replug = None;
    let mut transport = Transport::BotAndUas;
    let mut gen2 = true;
    let mut reported_sectors = 0;
    let mut not_ready = 0;
    let mut cc_wrong = false;
    let mut dead_lanes = false;
    for item in text.split(',').filter(|i| !i.is_empty()) {
        let (key, value) = item
            .split_once('=')
            .ok_or_else(|| format!("FUJIMOD_USB_DRIVE item {item} is not key=value"))?;
        let ms = || value.parse::<u64>().map_err(|e| format!("FUJIMOD_USB_DRIVE {key}: {e}"));
        match key {
            "image" => image = Some(value.to_string()),
            "plug" => {
                orientation = Some(match value {
                    "A" | "a" | "0" => 0,
                    "B" | "b" | "1" => 1,
                    _ => return Err("FUJIMOD_USB_DRIVE plug is A or B".into()),
                })
            }
            "at_ms" => at = Some(ms()?),
            "unplug_ms" => unplug = Some(ms()?),
            "replug_ms" => replug = Some(ms()?),
            "transport" | "descriptors" => {
                transport = match value {
                    "rtl9210" | "bot+uas" => Transport::BotAndUas,
                    "bot" => Transport::Bot,
                    "uas" => Transport::Uas,
                    "vendor" => Transport::Vendor,
                    "hub" => Transport::Hub,
                    _ => return Err("FUJIMOD_USB_DRIVE descriptors is rtl9210, bot, uas, vendor or hub".into()),
                }
            }
            "sectors" => reported_sectors = ms()?,
            "not_ready" => not_ready = ms()? as u32,
            "link" => {
                dead_lanes = match value {
                    "ok" => false,
                    "dead" => true,
                    _ => return Err("FUJIMOD_USB_DRIVE link is ok or dead".into()),
                }
            }
            "cc" => {
                cc_wrong = match value {
                    "right" => false,
                    "wrong" => true,
                    _ => return Err("FUJIMOD_USB_DRIVE cc is right or wrong".into()),
                }
            }
            "speed" => {
                gen2 = match value {
                    "10g" => true,
                    "5g" => false,
                    _ => return Err("FUJIMOD_USB_DRIVE speed is 10g or 5g".into()),
                }
            }
            _ => return Err(format!("FUJIMOD_USB_DRIVE has no key {key}")),
        }
    }
    let spec = DriveSpec {
        image: image.ok_or("FUJIMOD_USB_DRIVE needs image=")?,
        orientation: orientation.ok_or("FUJIMOD_USB_DRIVE needs plug=A|B")?,
        transport,
        gen2,
        reported_sectors,
        not_ready,
        cc_wrong,
        dead_lanes,
    };
    let mut schedule = vec![(at.ok_or("FUJIMOD_USB_DRIVE needs at_ms=")?, Some(spec.clone()))];
    if let Some(unplug) = unplug {
        schedule.push((unplug, None));
    }
    if let Some(replug) = replug {
        schedule.push((replug, Some(spec)));
    }
    schedule.sort_by_key(|item| item.0);
    Ok(schedule)
}
