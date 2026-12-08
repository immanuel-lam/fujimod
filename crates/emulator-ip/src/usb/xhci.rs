//! The host side of a DWC_usb31 dual-role core: its xHCI register file, one
//! root hub with a USB 2.0 port (1) and a USB 3.1 port (2), and an optional
//! mass-storage bridge on port 2 (`msc`).
//!
//! Register and data-structure encodings: eXtensible Host Controller Interface
//! for USB 1.2 (2019), chapters 4-7. The capability values are the ones an
//! X-T5 4.31 reads from its own controller (camera log XT5SSD R2, 2026-12-07):
//! CAPLENGTH 0x20, HCIVERSION 1.10, HCSPARAMS1 0x02000140 (64 slots, one
//! interrupter, two ports), HCCPARAMS1 0x0114ffcd (64-bit, 64-byte contexts,
//! port power control, extended capabilities at 0x450), DBOFF 0x2000, RTSOFF
//! 0x1000, GSNPSID 0x33313130, one Supported Protocol capability for each
//! port.
//!
//! The SuperSpeed link trains only when the Type-C lane mux (the glue block
//! next to the core, see `set_lanes`) selects the plug's orientation and has
//! its lanes on; otherwise the port goes RxDetect -> Polling -> SS.Inactive, as
//! the camera's port 2 did with the plug the other way round.
use super::msc::{Bulk, Drive, DriveSpec};
use fujimod_emulator_devices::Cx;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};

pub const CAPLENGTH: u32 = 0x20;
const HCSPARAMS1: u32 = 0x0200_0140;
/// One scratchpad buffer, ERST max 2^15, IST 1.
const HCSPARAMS2: u32 = 0x0800_00f1;
const HCSPARAMS3: u32 = 0x07ff_000a;
const HCCPARAMS1: u32 = 0x0114_ffcd;
const HCCPARAMS2: u32 = 0x0000_003f;
const DBOFF: u32 = 0x2000;
const RTSOFF: u32 = 0x1000;
const PORTS: usize = 2;
const SS_PORT: usize = 2;

// PORTSC bits.
const PED: u32 = 1 << 1;
const PR: u32 = 1 << 4;
const PP: u32 = 1 << 9;
const LWS: u32 = 1 << 16;
const CHANGES: u32 = 0x7f << 17;
const CSC: u32 = 1 << 17;
const WRC: u32 = 1 << 19;
const PRC: u32 = 1 << 21;
const PLC: u32 = 1 << 22;
const WPR: u32 = 1 << 31;

const PLS_U0: u32 = 0;
const PLS_DISABLED: u32 = 4;
const PLS_RXDETECT: u32 = 5;
const PLS_INACTIVE: u32 = 6;

// Completion codes.
const CC_SUCCESS: u32 = 1;
const CC_TRANSACTION: u32 = 4;
const CC_TRB: u32 = 5;
const CC_STALL: u32 = 6;
const CC_NO_SLOTS: u32 = 9;
const CC_SLOT_NOT_ENABLED: u32 = 11;
const CC_SHORT: u32 = 13;
const CC_PARAMETER: u32 = 17;
const CC_CONTEXT_STATE: u32 = 19;
const CC_RING_STOPPED: u32 = 24;

// TRB types.
const NORMAL: u32 = 1;
const SETUP: u32 = 2;
const DATA: u32 = 3;
const STATUS: u32 = 4;
const LINK: u32 = 6;
const EVENT_DATA: u32 = 7;
const NOOP: u32 = 8;
const TRANSFER_EVENT: u32 = 32;
const COMMAND_EVENT: u32 = 33;
const PORT_EVENT: u32 = 34;

/// Timing of the host side, in board ticks (nanoseconds on XP5).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct HostConfig {
    /// Command and transfer completion latency.
    pub command_ticks: u64,
    /// SuperSpeed link training after port power or a plug.
    pub train_ticks: u64,
    /// Host reset duration.
    pub reset_ticks: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Port {
    pp: bool,
    connected: bool,
    enabled: bool,
    pls: u32,
    speed: u32,
    changes: u32,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
struct Ring {
    deq: u64,
    cycle: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Control {
    setup: Option<[u8; 8]>,
    /// The IN reply prepared at the setup stage (None = stall).
    reply: Option<Option<Vec<u8>>>,
    out: Vec<u8>,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Endpoint {
    /// 1 running, 2 halted, 3 stopped, 4 error.
    state: u32,
    /// MaxPStreams (0 = one ring).
    streams: u32,
    ring: Ring,
    /// Primary stream context array.
    stream_array: u64,
    stream_rings: BTreeMap<u16, Ring>,
    /// Rings (stream ids) whose doorbell rang and that have TDs not yet done.
    waiting: Vec<u16>,
    control: Control,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Slot {
    /// 1 enabled/default, 2 addressed, 3 configured.
    state: u32,
    port: u8,
    endpoints: BTreeMap<u8, Endpoint>,
    /// The plug (`Xhci::plug`) this slot was enabled for: after an unplug its
    /// transfers fail with a transaction error until software disables it.
    #[serde(default)]
    plug: u64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
enum Op {
    ResetDone,
    Commands,
    Kick { slot: u8, dci: u8, stream: u16 },
    Train { port: usize, generation: u64 },
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Counters {
    pub commands: u64,
    pub transfers: u64,
    pub events: u64,
    pub port_events: u64,
    pub trainings: u64,
    pub inactive: u64,
    pub resets: u64,
    pub last: Vec<String>,
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Xhci {
    config: HostConfig,
    usbcmd: u32,
    usbsts: u32,
    dnctrl: u32,
    crcr: Ring,
    command_running: bool,
    dcbaap: u64,
    configured_slots: u32,
    iman: u32,
    imod: u32,
    erstsz: u32,
    erstba: u64,
    erdp: u64,
    /// Event ring producer: segment index, enqueue pointer, TRBs left in the
    /// segment, cycle.
    event_segment: u32,
    event_enqueue: u64,
    event_left: u32,
    event_cycle: bool,
    event_ready: bool,
    pending_events: VecDeque<[u32; 4]>,
    ports: [Port; PORTS],
    slots: BTreeMap<u8, Slot>,
    drive: Option<Drive>,
    /// Bumped whenever a link must retrain; stale Train operations are dropped.
    link_generation: u64,
    /// The glue's lane-select word: bits 3:0 lane enable, bit 4 flip, bit 8
    /// valid.
    lanes: u32,
    globals: BTreeMap<u32, u32>,
    ops: Vec<(u64, u64, Op)>,
    next_order: u64,
    pub counters: Counters,
    /// Event Handler Busy (ERDP bit 3): set with IP, cleared by software.
    #[serde(default)]
    ehb: bool,
    /// Bumped at every plug and unplug.
    #[serde(default)]
    plug: u64,
    #[serde(default)]
    trace: bool,
    #[serde(default)]
    trace_registers: bool,
}

/// DWC3 global registers the host side answers (the device model owns
/// GSBUSCFG0, GCTL, the PHY configuration and the event buffer).
pub fn is_host_global(offset: u32) -> bool {
    matches!(
        offset,
        0xc108
            | 0xc10c
            | 0xc114
            | 0xc118
            | 0xc11c
            | 0xc120
            | 0xc124
            | 0xc128
            | 0xc12c
            | 0xc130
            | 0xc134
            | 0xc138
            | 0xc13c
            | 0xc140..=0xc15c
            | 0xc160
            | 0xc164
            | 0xc168
            | 0xc16c
            | 0xc170
            | 0xc174
            | 0xc178
            | 0xc17c
            | 0xc600
            | 0xc630
            | 0xd024
    )
}

fn global_default(offset: u32) -> u32 {
    match offset {
        0xc118 => 0x7e80_0001,
        0xc120 => 0x3331_3130,
        0xc140 => 0x4020_404a,
        0xc144 => 0x0222_493b,
        0xc148 => 0x1234_5678,
        0xc14c => 0x1883_0000,
        0xc150 => 0x0607_0010,
        0xc154 => 0x4800_0000,
        0xc158 => 0x07ff_0000,
        0xc15c => 0x0000_0000,
        0xc164 => 0x9cc2_0026,
        0xc600 => 0x0000_07ff,
        0xd024 => 0x008b_8080,
        _ => 0,
    }
}

impl Xhci {
    pub fn new(config: HostConfig) -> Self {
        let mut host = Self {
            config,
            usbcmd: 0,
            usbsts: 1,
            dnctrl: 0,
            crcr: Ring::default(),
            command_running: false,
            dcbaap: 0,
            configured_slots: 0,
            iman: 0,
            imod: 0x4000,
            erstsz: 0,
            erstba: 0,
            erdp: 0,
            event_segment: 0,
            event_enqueue: 0,
            event_left: 0,
            event_cycle: true,
            event_ready: false,
            pending_events: VecDeque::new(),
            ports: Default::default(),
            slots: BTreeMap::new(),
            drive: None,
            link_generation: 0,
            lanes: 0,
            globals: BTreeMap::new(),
            ops: vec![],
            next_order: 1,
            counters: Counters::default(),
            ehb: false,
            plug: 0,
            trace: std::env::var_os("FUJIMOD_USB_TRACE").is_some(),
            trace_registers: std::env::var("FUJIMOD_USB_TRACE").is_ok_and(|v| v == "2"),
        };
        host.reset_registers();
        host
    }

    pub fn irq_level(&self) -> bool {
        self.usbcmd & 4 != 0 && self.iman & 3 == 3
    }

    pub fn next_deadline(&self) -> Option<u64> {
        self.ops.iter().map(|op| op.0).min()
    }

    pub fn drive(&self) -> Option<&Drive> {
        self.drive.as_ref()
    }

    /// The controller runs (USBCMD.RS) with the SuperSpeed root port powered:
    /// the camera then sources VBUS on the USB-C port, which is what powers a
    /// bus-powered drive (the X-T5 gives no VBUS before its host open).
    pub fn sourcing_vbus(&self) -> bool {
        self.usbcmd & 1 != 0 && self.ports[SS_PORT - 1].pp
    }

    fn note(&mut self, cx: &mut Cx<'_>, line: String) {
        if self.trace {
            eprintln!("xhci {:.6}: {line}", cx.now() as f64 / 1e9);
        }
        self.counters.last.push(line);
        if self.counters.last.len() > 64 {
            self.counters.last.remove(0);
        }
    }

    fn queue(&mut self, at: u64, op: Op) {
        let order = self.next_order;
        self.next_order += 1;
        self.ops.push((at, order, op));
        self.ops.sort_by_key(|op| (op.0, op.1));
    }

    fn reset_registers(&mut self) {
        self.usbcmd = 0;
        self.usbsts = 1;
        self.dnctrl = 0;
        self.crcr = Ring::default();
        self.command_running = false;
        self.dcbaap = 0;
        self.configured_slots = 0;
        self.iman = 0;
        self.imod = 0x4000;
        self.erstsz = 0;
        self.erstba = 0;
        self.erdp = 0;
        self.event_ready = false;
        self.pending_events.clear();
        // The DWC_usb31 root ports come out of reset powered (PORTSC 0x2a0 on the
        // camera right after its host start, which never sets PP itself; only its
        // stop path 0x14c2a04 clears it), in RxDetect.
        self.ports = Default::default();
        for port in &mut self.ports {
            port.pp = true;
            port.pls = PLS_RXDETECT;
        }
        self.slots.clear();
        self.link_generation += 1;
        if let Some(drive) = &mut self.drive {
            drive.reset();
        }
    }

    /// The Type-C glue's lane mux word, as the board saw it last.
    pub fn set_lanes(&mut self, lanes: u32) {
        self.lanes = lanes;
    }

    /// Plug (Some) or unplug (None) the drive on port 2.
    pub fn attach(&mut self, now: u64, drive: Option<DriveSpec>) -> Result<(), String> {
        let was = self.drive.is_some();
        self.drive = drive.map(Drive::open).transpose()?;
        self.link_generation += 1;
        self.plug += 1;
        let port = &mut self.ports[SS_PORT - 1];
        if was && port.connected {
            port.connected = false;
            port.enabled = false;
            port.speed = 0;
            port.pls = PLS_RXDETECT;
            port.changes |= CSC;
            // The device slot stays enabled until software disables it (Disable Slot).
            self.queue(now, Op::Train { port: SS_PORT, generation: self.link_generation });
        }
        if self.drive.is_some() && self.ports[SS_PORT - 1].pp {
            self.queue(
                now + self.config.train_ticks,
                Op::Train { port: SS_PORT, generation: self.link_generation },
            );
        }
        Ok(())
    }

    fn portsc(&self, n: usize) -> u32 {
        let p = &self.ports[n];
        u32::from(p.connected)
            | if p.enabled { PED } else { 0 }
            | p.pls << 5
            | if p.pp { PP } else { 0 }
            | p.speed << 10
            | p.changes
    }

    pub fn read(&mut self, cx: &mut Cx<'_>, offset: u32) -> Result<u32, String> {
        let value = self.read_inner(cx, offset)?;
        if self.trace_registers && !matches!(offset, 0x1000) {
            eprintln!("xhci {:.6}: read {offset:#06x} -> {value:#010x}", cx.now() as f64 / 1e9);
        }
        Ok(value)
    }

    fn read_inner(&mut self, cx: &mut Cx<'_>, offset: u32) -> Result<u32, String> {
        Ok(match offset {
            0x00 => CAPLENGTH | 0x0110 << 16,
            0x04 => HCSPARAMS1,
            0x08 => HCSPARAMS2,
            0x0c => HCSPARAMS3,
            0x10 => HCCPARAMS1,
            0x14 => DBOFF,
            0x18 => RTSOFF,
            0x1c => HCCPARAMS2,
            0x20 => self.usbcmd,
            0x24 => self.usbsts,
            0x28 => 1,
            0x34 => self.dnctrl,
            0x38 => u32::from(self.command_running) << 3,
            0x3c => 0,
            0x50 => self.dcbaap as u32,
            0x54 => (self.dcbaap >> 32) as u32,
            0x58 => self.configured_slots,
            0x420 | 0x430 => self.portsc(((offset - 0x420) / 0x10) as usize),
            0x424 | 0x428 | 0x42c | 0x434 | 0x438 | 0x43c => 0,
            // USB 2.0: ports 1..1 with the default speed IDs (PSIC 0: the X-T5 driver
            // 0x14c27ac takes protocol speed IDs only from a USB 3 capability).
            0x450 => 0x0200_0402,
            0x454 => 0x2042_5355,
            0x458 => 0x0000_0101,
            0x45c => 0,
            // USB 3.1: ports 2..2, SS 5 Gb/s (PSIV 4) and SSP 10 Gb/s (PSIV 5).
            0x460 => 0x0310_0002,
            0x464 => 0x2042_5355,
            0x468 => 0x2000_0102,
            0x46c => 0,
            0x470 => 0x0005_0134,
            0x474 => 0x000a_4135,
            0x1000 => ((cx.now() / 125_000) & 0x3fff) as u32,
            0x1020 => self.iman,
            0x1024 => self.imod,
            0x1028 => self.erstsz,
            0x1030 => self.erstba as u32,
            0x1034 => (self.erstba >> 32) as u32,
            0x1038 => self.erdp as u32 | u32::from(self.ehb) << 3,
            0x103c => (self.erdp >> 32) as u32,
            0x2000..=0x2100 => 0,
            o if is_host_global(o) => self.globals.get(&o).copied().unwrap_or(global_default(o)),
            _ => return Err(format!("xHCI read of unmodeled register {offset:#x}")),
        })
    }

    pub fn write(&mut self, cx: &mut Cx<'_>, offset: u32, value: u32) -> Result<(), String> {
        let now = cx.now();
        if self.trace_registers {
            eprintln!("xhci {:.6}: write {offset:#06x} = {value:#010x}", now as f64 / 1e9);
        }
        match offset {
            0x20 => {
                if value & 2 != 0 {
                    // HCRST: everything returns to its power-on state.
                    self.counters.resets += 1;
                    self.reset_registers();
                    self.ops.retain(|op| matches!(op.2, Op::ResetDone));
                    self.usbcmd = 2;
                    self.usbsts |= 1 << 11;
                    self.queue(now + self.config.reset_ticks, Op::ResetDone);
                    self.note(cx, "HCRST".into());
                    return Ok(());
                }
                if value & !0x2f0f != 0 {
                    return Err(format!("xHCI USBCMD {value:#x} (unmodeled bits)"));
                }
                let run = value & 1 != 0;
                let started = run && self.usbcmd & 1 == 0;
                self.usbcmd = value;
                if run {
                    self.usbsts &= !1;
                    if started {
                        // Changes latched while halted are reported once running.
                        for n in 0..PORTS {
                            self.port_event(cx, n)?;
                        }
                    }
                } else {
                    self.usbsts |= 1;
                    self.command_running = false;
                }
            }
            0x24 => {
                // HSE, EINT, PCD, SRE are write-1-to-clear.
                self.usbsts &= !(value & 0x41c);
            }
            0x34 => self.dnctrl = value & 0xffff,
            0x38 => {
                if self.command_running {
                    if value & 6 != 0 {
                        // Command stop / abort: the ring stops after the current command.
                        self.command_running = false;
                        self.post(cx, [self.crcr.deq as u32, (self.crcr.deq >> 32) as u32, CC_RING_STOPPED << 24, COMMAND_EVENT << 10])?;
                    }
                } else {
                    self.crcr = Ring {
                        deq: (self.crcr.deq & !0xffff_ffff) | u64::from(value & !0x3f),
                        cycle: value & 1 != 0,
                    };
                }
            }
            0x3c => {
                if !self.command_running {
                    self.crcr.deq = (self.crcr.deq & 0xffff_ffff) | u64::from(value) << 32;
                }
            }
            0x50 => self.dcbaap = (self.dcbaap & !0xffff_ffff) | u64::from(value & !0x3f),
            0x54 => self.dcbaap = (self.dcbaap & 0xffff_ffff) | u64::from(value) << 32,
            0x58 => {
                if value & 0xff > 64 {
                    return Err("xHCI CONFIG MaxSlotsEn above HCSPARAMS1".into());
                }
                self.configured_slots = value & 0x3ff;
            }
            0x420 | 0x430 => self.write_port(cx, ((offset - 0x420) / 0x10) as usize, value)?,
            0x424 | 0x428 | 0x42c | 0x434 | 0x438 | 0x43c => {}
            0x1020 => {
                // IP is write-1-to-clear; IE is read/write.
                let ip = self.iman & 1 & !(value & 1);
                let enabling = value & 2 != 0 && self.iman & 2 == 0;
                self.iman = ip | (value & 2);
                if enabling {
                    // The X-T5 handler (0x14c0594) masks IE and takes one event per
                    // interrupt; its task unmasks with IMAN = 3, which also clears an
                    // IP that a completion set meanwhile. On the camera the completion
                    // lands after the unmask (the CPU is far faster than this
                    // emulator's); here an unmask with undequeued events re-asserts IP,
                    // which keeps the same order of handling.
                    self.ehb = false;
                }
                self.rearm();
            }
            0x1024 => self.imod = value,
            0x1028 => {
                // The X-T5 driver writes ERSTBA first, then ERSTSZ.
                self.erstsz = value & 0xffff;
                self.init_event_ring(cx)?;
            }
            0x1030 => {
                self.erstba = (self.erstba & !0xffff_ffff) | u64::from(value & !0x3f);
                self.init_event_ring(cx)?;
            }
            0x1034 => {
                self.erstba = (self.erstba & 0xffff_ffff) | u64::from(value) << 32;
                self.init_event_ring(cx)?;
            }
            0x1038 => {
                // EHB (bit 3) is write-1-to-clear; the dequeue pointer moves.
                self.erdp = (self.erdp & !0xffff_ffff) | u64::from(value & !0xf);
                if value & 8 != 0 {
                    self.ehb = false;
                }
                self.flush_events(cx)?;
                self.rearm();
            }
            0x103c => {
                self.erdp = (self.erdp & 0xffff_ffff) | u64::from(value) << 32;
                self.flush_events(cx)?;
            }
            0x2000 => {
                if value != 0 {
                    return Err(format!("xHCI host doorbell target {value:#x}"));
                }
                if self.usbcmd & 1 == 0 {
                    return Ok(());
                }
                self.command_running = true;
                self.queue(now + self.config.command_ticks, Op::Commands);
            }
            0x2004..=0x2100 => {
                let slot = ((offset - 0x2000) / 4) as u8;
                let dci = (value & 0xff) as u8;
                let stream = (value >> 16) as u16;
                if !(1..=31).contains(&dci) {
                    return Err(format!("xHCI doorbell {slot} target {dci}"));
                }
                if self.usbcmd & 1 != 0 {
                    self.queue(now + self.config.command_ticks, Op::Kick { slot, dci, stream });
                }
            }
            o if is_host_global(o) => {
                if !matches!(o, 0xc118 | 0xc120 | 0xc140..=0xc15c | 0xc164 | 0xc600) {
                    self.globals.insert(o, value);
                }
            }
            _ => return Err(format!("xHCI write of unmodeled register {offset:#x} = {value:#x}")),
        }
        Ok(())
    }

    fn write_port(&mut self, cx: &mut Cx<'_>, n: usize, value: u32) -> Result<(), String> {
        let now = cx.now();
        let generation = self.link_generation;
        let port = &mut self.ports[n];
        port.changes &= !(value & CHANGES);
        if value & PED != 0 && port.enabled {
            port.enabled = false;
        }
        let power = value & PP != 0;
        let mut train = false;
        if power != port.pp {
            port.pp = power;
            if power {
                port.pls = PLS_RXDETECT;
                train = n + 1 == SS_PORT;
            } else {
                port.pls = PLS_DISABLED;
                if port.connected {
                    port.changes |= CSC;
                }
                port.connected = false;
                port.enabled = false;
                port.speed = 0;
            }
        }
        if value & LWS != 0 {
            let pls = value >> 5 & 15;
            if port.connected && matches!(pls, 0 | 3) {
                port.pls = pls;
                port.changes |= PLC;
            }
        }
        if value & WPR != 0 && n + 1 == SS_PORT {
            // Warm reset: the link retrains from RxDetect.
            port.connected = false;
            port.enabled = false;
            port.pls = PLS_RXDETECT;
            port.changes |= WRC | PRC;
            train = true;
        } else if value & PR != 0 && port.connected {
            port.enabled = true;
            port.pls = PLS_U0;
            port.changes |= PRC;
            if let Some(drive) = &mut self.drive {
                drive.reset();
            }
        }
        if train && self.drive.is_some() {
            self.link_generation += 1;
            self.queue(
                now + self.config.train_ticks,
                Op::Train { port: SS_PORT, generation: generation + 1 },
            );
        }
        let v = self.portsc(n);
        self.note(cx, format!("PORTSC{} write {value:#x} -> {v:#x}", n + 1));
        self.port_event(cx, n)?;
        Ok(())
    }

    fn port_event(&mut self, cx: &mut Cx<'_>, n: usize) -> Result<(), String> {
        if self.ports[n].changes != 0 {
            self.usbsts |= 1 << 4;
            if self.usbcmd & 1 != 0 {
                self.counters.port_events += 1;
                self.post(cx, [((n + 1) as u32) << 24, 0, CC_SUCCESS << 24, PORT_EVENT << 10])?;
            }
        }
        Ok(())
    }

    fn train(&mut self, cx: &mut Cx<'_>, n: usize) -> Result<(), String> {
        let Some(drive) = &self.drive else {
            // Unplugged: report the disconnect (CSC with CCS 0) the attach left.
            if self.ports[n - 1].changes != 0 {
                self.note(cx, format!("port {n}: disconnected"));
            }
            return self.port_event(cx, n - 1);
        };
        let orientation = u32::from(drive.spec.orientation);
        let gen2 = drive.spec.gen2;
        let dead = drive.spec.dead_lanes;
        let lanes = self.lanes;
        let port = &mut self.ports[n - 1];
        if !port.pp || port.connected {
            let (pp, connected) = (port.pp, port.connected);
            self.note(cx, format!("port {n}: no training (powered {pp}, connected {connected})"));
            return Ok(());
        }
        self.counters.trainings += 1;
        let lanes_on = lanes & 0x100 != 0 && lanes & 0xf == 5;
        let flip = lanes >> 4 & 1;
        if lanes_on && flip == orientation && !dead {
            port.connected = true;
            port.enabled = true;
            port.pls = PLS_U0;
            port.speed = if gen2 { 5 } else { 4 };
            port.changes |= CSC;
            if let Some(drive) = &mut self.drive {
                drive.reset();
            }
            self.note(cx, format!("port {n}: link U0 (plug {orientation}, mux flip {flip})"));
        } else if lanes_on {
            // Receiver detected, but the lanes the mux routed carry no
            // training sequence: Polling times out to SS.Inactive.
            if port.pls != PLS_INACTIVE {
                port.pls = PLS_INACTIVE;
                port.changes |= PLC;
                self.counters.inactive += 1;
            }
            self.note(cx, format!("port {n}: SS.Inactive (plug {orientation}, mux flip {flip})"));
        } else {
            self.note(cx, format!("port {n}: lanes off ({lanes:#x}), stays RxDetect"));
            return Ok(());
        }
        self.port_event(cx, n - 1)
    }

    fn init_event_ring(&mut self, cx: &mut Cx<'_>) -> Result<(), String> {
        self.event_ready = false;
        if self.erstsz == 0 || self.erstba == 0 {
            return Ok(());
        }
        self.event_segment = 0;
        self.load_segment(cx, 0)?;
        self.event_cycle = true;
        self.event_ready = true;
        self.flush_events(cx)
    }

    fn load_segment(&mut self, cx: &mut Cx<'_>, index: u32) -> Result<(), String> {
        let mut entry = [0u8; 16];
        cx.ram_read(self.erstba + u64::from(index) * 16, &mut entry)?;
        let base = u64::from_le_bytes(entry[0..8].try_into().unwrap()) & !0x3f;
        let size = u32::from_le_bytes(entry[8..12].try_into().unwrap()) & 0xffff;
        if base == 0 || size < 16 {
            return Err(format!("xHCI event ring segment {index}: base {base:#x} size {size}"));
        }
        self.event_segment = index;
        self.event_enqueue = base;
        self.event_left = size;
        Ok(())
    }

    /// Queue one event TRB (cycle bit filled in when written).
    fn post(&mut self, cx: &mut Cx<'_>, trb: [u32; 4]) -> Result<(), String> {
        self.counters.events += 1;
        self.pending_events.push_back(trb);
        self.flush_events(cx)
    }

    fn flush_events(&mut self, cx: &mut Cx<'_>) -> Result<(), String> {
        if !self.event_ready {
            return Ok(());
        }
        while let Some(&trb) = self.pending_events.front() {
            // Full when the next enqueue would reach the consumer's dequeue
            // (one slot is kept free).
            let (next, _) = self.next_event_slot(cx)?;
            if next == self.erdp & !0xf && self.erdp != 0 {
                break;
            }
            let mut bytes = [0u8; 16];
            for (i, word) in trb.iter().enumerate() {
                let mut word = *word;
                if i == 3 {
                    word = (word & !1) | u32::from(self.event_cycle);
                }
                bytes[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
            }
            cx.ram_write(self.event_enqueue, &bytes)?;
            self.pending_events.pop_front();
            self.event_left -= 1;
            if self.event_left == 0 {
                let next = (self.event_segment + 1) % self.erstsz.max(1);
                if next == 0 {
                    self.event_cycle = !self.event_cycle;
                }
                self.load_segment(cx, next)?;
            } else {
                self.event_enqueue += 16;
            }
            self.iman |= 1;
            self.ehb = true;
            self.usbsts |= 1 << 3;
        }
        Ok(())
    }

    /// Events the consumer has not dequeued keep the interrupter pending once
    /// its handler is no longer busy (xHCI 4.17.5: IP is set again when EHB is
    /// clear and the ring is not empty).
    fn rearm(&mut self) {
        let pending = self.event_ready && self.event_enqueue != self.erdp & !0xf;
        if pending && !self.ehb && self.iman & 1 == 0 {
            self.iman |= 1;
            self.ehb = true;
            self.usbsts |= 1 << 3;
        }
    }

    /// The address the TRB after the current enqueue slot would use.
    fn next_event_slot(&self, cx: &mut Cx<'_>) -> Result<(u64, bool), String> {
        if self.event_left > 1 {
            return Ok((self.event_enqueue + 16, self.event_cycle));
        }
        let next = (self.event_segment + 1) % self.erstsz.max(1);
        let mut entry = [0u8; 8];
        cx.ram_read(self.erstba + u64::from(next) * 16, &mut entry)?;
        Ok((u64::from_le_bytes(entry) & !0x3f, self.event_cycle ^ (next == 0)))
    }

    pub fn advance(&mut self, cx: &mut Cx<'_>) -> Result<(), String> {
        while let Some(index) = self.ops.iter().position(|op| op.0 <= cx.now()) {
            let (_, _, op) = self.ops.remove(index);
            match op {
                Op::ResetDone => {
                    self.usbcmd &= !2;
                    self.usbsts &= !(1 << 11);
                    if self.drive.is_some() {
                        self.queue(
                            cx.now() + self.config.train_ticks,
                            Op::Train { port: SS_PORT, generation: self.link_generation },
                        );
                    }
                }
                Op::Commands => self.run_commands(cx)?,
                Op::Kick { slot, dci, stream } => {
                    let mut restarted = false;
                    if let Some(ep) = self
                        .slots
                        .get_mut(&slot)
                        .and_then(|s| s.endpoints.get_mut(&dci))
                    {
                        // A doorbell restarts a Stopped endpoint (xHCI 1.1 4.6.9); Halted stays halted.
                        if ep.state == 3 {
                            ep.state = 1;
                            restarted = true;
                        }
                        if !ep.waiting.contains(&stream) {
                            ep.waiting.push(stream);
                        }
                    }
                    if restarted {
                        self.sync_endpoint(cx, slot, dci)?;
                    }
                    self.run_transfers(cx)?;
                }
                Op::Train { port, generation } => {
                    if generation == self.link_generation {
                        self.train(cx, port)?;
                    }
                }
            }
        }
        Ok(())
    }

    fn trb(cx: &mut Cx<'_>, address: u64) -> Result<[u32; 4], String> {
        let mut bytes = [0u8; 16];
        cx.ram_read(address, &mut bytes)?;
        Ok(std::array::from_fn(|i| {
            u32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap())
        }))
    }

    fn run_commands(&mut self, cx: &mut Cx<'_>) -> Result<(), String> {
        for _ in 0..256 {
            if !self.command_running || self.usbcmd & 1 == 0 {
                return Ok(());
            }
            let address = self.crcr.deq;
            let trb = Self::trb(cx, address)?;
            if (trb[3] & 1 != 0) != self.crcr.cycle {
                return Ok(());
            }
            let kind = trb[3] >> 10 & 0x3f;
            if kind == LINK {
                self.crcr.deq = (u64::from(trb[0]) | u64::from(trb[1]) << 32) & !0xf;
                if trb[3] & 2 != 0 {
                    self.crcr.cycle = !self.crcr.cycle;
                }
                continue;
            }
            self.crcr.deq += 16;
            self.counters.commands += 1;
            let (code, slot) = self.command(cx, kind, trb)?;
            self.note(cx, format!("command {kind} slot {slot} -> cc {code}"));
            self.post(
                cx,
                [address as u32, (address >> 32) as u32, code << 24, u32::from(slot) << 24 | COMMAND_EVENT << 10],
            )?;
        }
        Ok(())
    }

    fn read_ctx(cx: &mut Cx<'_>, address: u64) -> Result<[u32; 16], String> {
        let mut bytes = [0u8; 64];
        cx.ram_read(address, &mut bytes)?;
        Ok(std::array::from_fn(|i| {
            u32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap())
        }))
    }

    fn write_ctx(cx: &mut Cx<'_>, address: u64, ctx: &[u32; 16]) -> Result<(), String> {
        let mut bytes = [0u8; 64];
        for (i, word) in ctx.iter().enumerate() {
            bytes[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
        }
        cx.ram_write(address, &bytes)
    }

    fn output_context(&self, cx: &mut Cx<'_>, slot: u8) -> Result<u64, String> {
        let mut bytes = [0u8; 8];
        cx.ram_read(self.dcbaap + u64::from(slot) * 8, &mut bytes)?;
        let address = u64::from_le_bytes(bytes) & !0x3f;
        if address == 0 {
            return Err(format!("xHCI slot {slot} has no output device context"));
        }
        Ok(address)
    }

    /// Write one endpoint's state (and dequeue pointer) into the output context.
    fn sync_endpoint(&self, cx: &mut Cx<'_>, slot: u8, dci: u8) -> Result<(), String> {
        let Some(ep) = self.slots.get(&slot).and_then(|s| s.endpoints.get(&dci)) else {
            return Ok(());
        };
        let base = self.output_context(cx, slot)? + u64::from(dci) * 64;
        let mut ctx = Self::read_ctx(cx, base)?;
        ctx[0] = (ctx[0] & !7) | ep.state;
        if ep.streams == 0 {
            ctx[2] = (ep.ring.deq as u32 & !0xf) | u32::from(ep.ring.cycle);
            ctx[3] = (ep.ring.deq >> 32) as u32;
        }
        Self::write_ctx(cx, base, &ctx)
    }

    fn sync_slot_state(&self, cx: &mut Cx<'_>, slot: u8) -> Result<(), String> {
        let Some(s) = self.slots.get(&slot) else {
            return Ok(());
        };
        let base = self.output_context(cx, slot)?;
        let mut ctx = Self::read_ctx(cx, base)?;
        ctx[3] = (ctx[3] & !(0x1f << 27)) | s.state << 27;
        Self::write_ctx(cx, base, &ctx)
    }

    fn endpoint_from_ctx(ctx: &[u32; 16]) -> Endpoint {
        let streams = ctx[0] >> 10 & 0x1f;
        let pointer = (u64::from(ctx[2]) | u64::from(ctx[3]) << 32) & !0xf;
        Endpoint {
            state: 1,
            streams,
            ring: Ring { deq: pointer, cycle: ctx[2] & 1 != 0 },
            stream_array: if streams > 0 { pointer } else { 0 },
            ..Endpoint::default()
        }
    }

    fn command(&mut self, cx: &mut Cx<'_>, kind: u32, trb: [u32; 4]) -> Result<(u32, u8), String> {
        let slot = (trb[3] >> 24) as u8;
        let pointer = (u64::from(trb[0]) | u64::from(trb[1]) << 32) & !0xf;
        let enabled = self.slots.contains_key(&slot);
        Ok(match kind {
            // Enable Slot.
            9 => {
                let max = self.configured_slots & 0xff;
                match (1..=max as u8).find(|s| !self.slots.contains_key(s)) {
                    Some(s) => {
                        self.slots.insert(s, Slot { state: 1, plug: self.plug, ..Slot::default() });
                        (CC_SUCCESS, s)
                    }
                    None => (CC_NO_SLOTS, 0),
                }
            }
            // Disable Slot.
            10 => {
                if self.slots.remove(&slot).is_some() {
                    (CC_SUCCESS, slot)
                } else {
                    (CC_SLOT_NOT_ENABLED, slot)
                }
            }
            // Address Device.
            11 => {
                if !enabled {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                }
                let control = Self::read_ctx(cx, pointer)?;
                if control[1] & 3 != 3 {
                    return Ok((CC_PARAMETER, slot));
                }
                let mut slot_ctx = Self::read_ctx(cx, pointer + 64)?;
                let ep0 = Self::read_ctx(cx, pointer + 128)?;
                let port = (slot_ctx[1] >> 16 & 0xff) as u8;
                let present = usize::from(port) == SS_PORT
                    && self.ports[SS_PORT - 1].connected
                    && self.ports[SS_PORT - 1].enabled
                    && self.drive.is_some();
                if !present {
                    return Ok((CC_TRANSACTION, slot));
                }
                let block = trb[3] & (1 << 9) != 0;
                let state = if block { 1 } else { 2 };
                slot_ctx[3] = (slot_ctx[3] & !(0x1f << 27 | 0xff)) | state << 27 | if block { 0 } else { u32::from(slot) };
                let output = self.output_context(cx, slot)?;
                Self::write_ctx(cx, output, &slot_ctx)?;
                let mut out_ep0 = ep0;
                out_ep0[0] = (out_ep0[0] & !7) | 1;
                Self::write_ctx(cx, output + 64, &out_ep0)?;
                let s = self.slots.get_mut(&slot).unwrap();
                s.state = state;
                s.port = port;
                s.endpoints.clear();
                s.endpoints.insert(1, Self::endpoint_from_ctx(&ep0));
                (CC_SUCCESS, slot)
            }
            // Configure Endpoint.
            12 => {
                if !enabled {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                }
                let output = self.output_context(cx, slot)?;
                if trb[3] & (1 << 9) != 0 {
                    let s = self.slots.get_mut(&slot).unwrap();
                    s.endpoints.retain(|&dci, _| dci == 1);
                    s.state = 2;
                    self.sync_slot_state(cx, slot)?;
                    return Ok((CC_SUCCESS, slot));
                }
                let control = Self::read_ctx(cx, pointer)?;
                let (drop, add) = (control[0], control[1]);
                if self.slots[&slot].state < 2 {
                    return Ok((CC_CONTEXT_STATE, slot));
                }
                for dci in 2..32u8 {
                    if drop & (1 << dci) != 0 {
                        self.slots.get_mut(&slot).unwrap().endpoints.remove(&dci);
                        let mut ctx = Self::read_ctx(cx, output + u64::from(dci) * 64)?;
                        ctx[0] &= !7;
                        Self::write_ctx(cx, output + u64::from(dci) * 64, &ctx)?;
                    }
                    if add & (1 << dci) != 0 {
                        let mut ctx = Self::read_ctx(cx, pointer + 64 + u64::from(dci) * 64)?;
                        let ep = Self::endpoint_from_ctx(&ctx);
                        ctx[0] = (ctx[0] & !7) | 1;
                        Self::write_ctx(cx, output + u64::from(dci) * 64, &ctx)?;
                        self.slots.get_mut(&slot).unwrap().endpoints.insert(dci, ep);
                    }
                }
                if add & 1 != 0 {
                    let input = Self::read_ctx(cx, pointer + 64)?;
                    let mut out = Self::read_ctx(cx, output)?;
                    out[0] = (out[0] & !(0x1f << 27)) | (input[0] & 0x1f << 27);
                    Self::write_ctx(cx, output, &out)?;
                }
                let s = self.slots.get_mut(&slot).unwrap();
                s.state = if s.endpoints.len() > 1 { 3 } else { 2 };
                self.sync_slot_state(cx, slot)?;
                (CC_SUCCESS, slot)
            }
            // Evaluate Context.
            13 => {
                if !enabled {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                }
                let control = Self::read_ctx(cx, pointer)?;
                let output = self.output_context(cx, slot)?;
                if control[1] & 1 != 0 {
                    let input = Self::read_ctx(cx, pointer + 64)?;
                    let mut out = Self::read_ctx(cx, output)?;
                    out[1] = (out[1] & !0xffff) | (input[1] & 0xffff);
                    out[2] = (out[2] & !(0x3ff << 22)) | (input[2] & 0x3ff << 22);
                    Self::write_ctx(cx, output, &out)?;
                }
                if control[1] & 2 != 0 {
                    let input = Self::read_ctx(cx, pointer + 128)?;
                    let mut out = Self::read_ctx(cx, output + 64)?;
                    out[1] = (out[1] & 0xffff) | (input[1] & 0xffff_0000);
                    Self::write_ctx(cx, output + 64, &out)?;
                }
                (CC_SUCCESS, slot)
            }
            // Reset Endpoint.
            14 => {
                let dci = (trb[3] >> 16 & 0x1f) as u8;
                let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci)) else {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                };
                if ep.state != 2 {
                    return Ok((CC_CONTEXT_STATE, slot));
                }
                ep.state = 3;
                ep.control = Control::default();
                self.sync_endpoint(cx, slot, dci)?;
                (CC_SUCCESS, slot)
            }
            // Stop Endpoint.
            15 => {
                let dci = (trb[3] >> 16 & 0x1f) as u8;
                let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci)) else {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                };
                if ep.state != 1 {
                    return Ok((CC_CONTEXT_STATE, slot));
                }
                ep.state = 3;
                ep.waiting.clear();
                self.write_stream_pointers(cx, slot, dci)?;
                self.sync_endpoint(cx, slot, dci)?;
                (CC_SUCCESS, slot)
            }
            // Set TR Dequeue Pointer.
            16 => {
                let dci = (trb[3] >> 16 & 0x1f) as u8;
                let stream = (trb[2] >> 16) as u16;
                let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci)) else {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                };
                if !matches!(ep.state, 2..=4) && ep.state != 3 {
                    return Ok((CC_CONTEXT_STATE, slot));
                }
                let ring = Ring { deq: pointer, cycle: trb[0] & 1 != 0 };
                if ep.streams == 0 {
                    ep.ring = ring;
                } else {
                    ep.stream_rings.insert(stream, ring);
                }
                ep.control = Control::default();
                self.sync_endpoint(cx, slot, dci)?;
                (CC_SUCCESS, slot)
            }
            // Reset Device.
            17 => {
                let Some(s) = self.slots.get_mut(&slot) else {
                    return Ok((CC_SLOT_NOT_ENABLED, slot));
                };
                s.endpoints.retain(|&dci, _| dci == 1);
                s.state = 1;
                if let Some(drive) = &mut self.drive {
                    drive.reset();
                }
                self.sync_slot_state(cx, slot)?;
                (CC_SUCCESS, slot)
            }
            // No Op.
            23 => (CC_SUCCESS, 0),
            _ => (CC_TRB, slot),
        })
    }

    /// Record each stream ring's dequeue pointer in its stream context.
    fn write_stream_pointers(&self, cx: &mut Cx<'_>, slot: u8, dci: u8) -> Result<(), String> {
        let Some(ep) = self.slots.get(&slot).and_then(|s| s.endpoints.get(&dci)) else {
            return Ok(());
        };
        for (&stream, ring) in &ep.stream_rings {
            let address = ep.stream_array + u64::from(stream) * 16;
            let mut ctx = [0u8; 16];
            cx.ram_read(address, &mut ctx)?;
            let sct = u64::from_le_bytes(ctx[0..8].try_into().unwrap()) & 0xe;
            let value = ring.deq | sct | u64::from(ring.cycle);
            cx.ram_write(address, &value.to_le_bytes())?;
        }
        Ok(())
    }

    /// Serve every rung doorbell until nothing more moves.
    fn run_transfers(&mut self, cx: &mut Cx<'_>) -> Result<(), String> {
        for _ in 0..64 {
            let mut progress = false;
            let work: Vec<(u8, u8, u16)> = self
                .slots
                .iter()
                .flat_map(|(&slot, s)| {
                    s.endpoints.iter().flat_map(move |(&dci, ep)| {
                        ep.waiting.iter().map(move |&stream| (slot, dci, stream))
                    })
                })
                .collect();
            for (slot, dci, stream) in work {
                let (moved, done) = self.run_ring(cx, slot, dci, stream)?;
                progress |= moved;
                if done
                    && let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci))
                {
                    ep.waiting.retain(|&s| s != stream);
                }
            }
            if !progress {
                break;
            }
        }
        Ok(())
    }

    fn ring_of(&mut self, cx: &mut Cx<'_>, slot: u8, dci: u8, stream: u16) -> Result<Option<Ring>, String> {
        let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci)) else {
            return Ok(None);
        };
        if ep.streams == 0 {
            return Ok(Some(ep.ring));
        }
        if stream == 0 || u32::from(stream) >= 2u32 << ep.streams {
            return Err(format!("xHCI doorbell stream {stream} outside the endpoint's array"));
        }
        if let Some(ring) = ep.stream_rings.get(&stream) {
            return Ok(Some(*ring));
        }
        let mut ctx = [0u8; 8];
        cx.ram_read(ep.stream_array + u64::from(stream) * 16, &mut ctx)?;
        let value = u64::from_le_bytes(ctx);
        let ring = Ring { deq: value & !0xf, cycle: value & 1 != 0 };
        ep.stream_rings.insert(stream, ring);
        Ok(Some(ring))
    }

    fn set_ring(&mut self, slot: u8, dci: u8, stream: u16, ring: Ring) {
        if let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci)) {
            if ep.streams == 0 {
                ep.ring = ring;
            } else {
                ep.stream_rings.insert(stream, ring);
            }
        }
    }

    /// Process TDs on one ring. Returns (anything moved, ring idle).
    fn run_ring(&mut self, cx: &mut Cx<'_>, slot: u8, dci: u8, stream: u16) -> Result<(bool, bool), String> {
        let mut moved = false;
        for _ in 0..256 {
            let state = self.slots.get(&slot).and_then(|s| s.endpoints.get(&dci)).map(|e| e.state);
            if state != Some(1) {
                return Ok((moved, true));
            }
            let Some(ring) = self.ring_of(cx, slot, dci, stream)? else {
                return Ok((moved, true));
            };
            // Gather one TD.
            let mut cursor = ring;
            let mut td: Vec<(u64, [u32; 4])> = vec![];
            loop {
                let trb = Self::trb(cx, cursor.deq)?;
                if (trb[3] & 1 != 0) != cursor.cycle {
                    if td.is_empty() {
                        return Ok((moved, true));
                    }
                    // A TD still being written: wait for the next doorbell.
                    return Ok((moved, true));
                }
                let kind = trb[3] >> 10 & 0x3f;
                if kind == LINK {
                    cursor.deq = (u64::from(trb[0]) | u64::from(trb[1]) << 32) & !0xf;
                    if trb[3] & 2 != 0 {
                        cursor.cycle = !cursor.cycle;
                    }
                    continue;
                }
                td.push((cursor.deq, trb));
                cursor.deq += 16;
                if trb[3] & (1 << 4) == 0 {
                    break;
                }
                if td.len() > 512 {
                    return Err("xHCI TD longer than 512 TRBs".into());
                }
            }
            if self.drive.is_none() || self.slots.get(&slot).is_some_and(|s| s.plug != self.plug) {
                // The device is gone: no handshake, so the xHC reports a
                // transaction error and halts the endpoint (dequeue stays on the TD).
                let length = td[0].1[2] & 0x1ffff;
                self.transfer_event(cx, slot, dci, td[0].0, CC_TRANSACTION, length, false)?;
                self.halt(cx, slot, dci)?;
                self.sync_endpoint(cx, slot, dci)?;
                return Ok((true, true));
            }
            let done = if dci == 1 {
                self.control_td(cx, slot, &td)?
            } else {
                self.bulk_td(cx, slot, dci, stream, &td)?
            };
            if !done {
                return Ok((moved, false));
            }
            self.counters.transfers += 1;
            moved = true;
            self.set_ring(slot, dci, stream, cursor);
        }
        Ok((moved, false))
    }

    fn transfer_event(
        &mut self,
        cx: &mut Cx<'_>,
        slot: u8,
        dci: u8,
        pointer: u64,
        code: u32,
        length: u32,
        event_data: bool,
    ) -> Result<(), String> {
        self.post(
            cx,
            [
                pointer as u32,
                (pointer >> 32) as u32,
                code << 24 | (length & 0xff_ffff),
                u32::from(slot) << 24 | u32::from(dci) << 16 | TRANSFER_EVENT << 10 | if event_data { 4 } else { 0 },
            ],
        )
    }

    fn halt(&mut self, _cx: &mut Cx<'_>, slot: u8, dci: u8) -> Result<(), String> {
        if let Some(ep) = self.slots.get_mut(&slot).and_then(|s| s.endpoints.get_mut(&dci)) {
            ep.state = 2;
            ep.waiting.clear();
        }
        Ok(())
    }

    /// Complete a TD whose TRBs moved `lengths[i]` of their own lengths;
    /// `code` is success, short or stall.
    fn complete_td(
        &mut self,
        cx: &mut Cx<'_>,
        slot: u8,
        dci: u8,
        td: &[(u64, [u32; 4])],
        moved: &[u32],
        code: u32,
    ) -> Result<(), String> {
        let mut total = 0u32;
        let mut short_seen = false;
        for (i, (address, trb)) in td.iter().enumerate() {
            let kind = trb[3] >> 10 & 0x3f;
            if kind == EVENT_DATA {
                if trb[3] & (1 << 5) != 0 {
                    let pointer = u64::from(trb[0]) | u64::from(trb[1]) << 32;
                    let cc = if code == CC_STALL { CC_STALL } else if short_seen { CC_SHORT } else { CC_SUCCESS };
                    self.transfer_event(cx, slot, dci, pointer, cc, total, true)?;
                }
                continue;
            }
            let length = trb[2] & 0x1ffff;
            let moved_here = moved.get(i).copied().unwrap_or(0);
            total += moved_here;
            let residue = length.saturating_sub(moved_here);
            let last = i == td.len() - 1;
            if code == CC_STALL {
                // The stall is reported on the TRB being served (the first with room).
                if residue > 0 || last {
                    self.transfer_event(cx, slot, dci, *address, CC_STALL, residue, false)?;
                    return Ok(());
                }
                continue;
            }
            let short_here = !short_seen && code == CC_SHORT && residue > 0;
            if short_here {
                short_seen = true;
                if trb[3] & (1 << 2 | 1 << 5) != 0 {
                    self.transfer_event(cx, slot, dci, *address, CC_SHORT, residue, false)?;
                    // The xHC moves to the end of the TD; only Event Data TRBs and
                    // a final IOC still report.
                    for (j, (a, t)) in td.iter().enumerate().skip(i + 1) {
                        let k = t[3] >> 10 & 0x3f;
                        if k == EVENT_DATA && t[3] & (1 << 5) != 0 {
                            let pointer = u64::from(t[0]) | u64::from(t[1]) << 32;
                            self.transfer_event(cx, slot, dci, pointer, CC_SHORT, total, true)?;
                        } else if j == td.len() - 1 && t[3] & (1 << 5) != 0 && k != EVENT_DATA {
                            self.transfer_event(cx, slot, dci, *a, CC_SHORT, t[2] & 0x1ffff, false)?;
                        }
                    }
                    return Ok(());
                }
                continue;
            }
            if trb[3] & (1 << 5) != 0 {
                let cc = if short_seen { CC_SHORT } else { CC_SUCCESS };
                self.transfer_event(cx, slot, dci, *address, cc, residue, false)?;
            }
        }
        Ok(())
    }

    fn gather(cx: &mut Cx<'_>, td: &[(u64, [u32; 4])]) -> Result<Vec<u8>, String> {
        let mut data = vec![];
        for (_, trb) in td {
            let kind = trb[3] >> 10 & 0x3f;
            if !matches!(kind, NORMAL | DATA) {
                continue;
            }
            let length = (trb[2] & 0x1ffff) as usize;
            if trb[3] & (1 << 6) != 0 {
                let immediate = (u64::from(trb[0]) | u64::from(trb[1]) << 32).to_le_bytes();
                data.extend_from_slice(&immediate[..length.min(8)]);
            } else {
                let mut chunk = vec![0u8; length];
                cx.ram_read(u64::from(trb[0]) | u64::from(trb[1]) << 32, &mut chunk)?;
                data.extend(chunk);
            }
        }
        Ok(data)
    }

    /// Spread IN bytes over the TD's buffers; returns per-TRB moved counts.
    fn scatter(cx: &mut Cx<'_>, td: &[(u64, [u32; 4])], data: &[u8]) -> Result<Vec<u32>, String> {
        let mut offset = 0usize;
        let mut moved = vec![];
        for (_, trb) in td {
            let kind = trb[3] >> 10 & 0x3f;
            if !matches!(kind, NORMAL | DATA) {
                moved.push(0);
                continue;
            }
            let length = (trb[2] & 0x1ffff) as usize;
            let n = length.min(data.len() - offset);
            if n > 0 {
                cx.ram_write(u64::from(trb[0]) | u64::from(trb[1]) << 32, &data[offset..offset + n])?;
            }
            offset += n;
            moved.push(n as u32);
        }
        Ok(moved)
    }

    fn td_length(td: &[(u64, [u32; 4])]) -> usize {
        td.iter()
            .filter(|(_, t)| matches!(t[3] >> 10 & 0x3f, NORMAL | DATA))
            .map(|(_, t)| (t[2] & 0x1ffff) as usize)
            .sum()
    }

    fn bulk_td(&mut self, cx: &mut Cx<'_>, slot: u8, dci: u8, stream: u16, td: &[(u64, [u32; 4])]) -> Result<bool, String> {
        let address = (dci / 2) | if dci & 1 != 0 { 0x80 } else { 0 };
        let total = Self::td_length(td);
        if td.iter().all(|(_, t)| matches!(t[3] >> 10 & 0x3f, NOOP | EVENT_DATA)) {
            let moved = vec![0; td.len()];
            self.complete_td(cx, slot, dci, td, &moved, CC_SUCCESS)?;
            return Ok(true);
        }
        let Some(drive) = self.drive.as_mut() else {
            return Ok(false);
        };
        if address & 0x80 != 0 {
            let got = drive.bulk_in(address, stream, total)?;
            if self.trace_registers {
                let what = match &got {
                    Bulk::Data(d) => format!("{} B {:02x?}", d.len(), &d[..d.len().min(16)]),
                    Bulk::Nak => "NAK".into(),
                    Bulk::Taken => "taken".into(),
                    Bulk::Stall => "STALL".into(),
                };
                self.note(cx, format!("bulk IN {address:#x} stream {stream} want {total}: {what}"));
            }
            match got {
                Bulk::Nak | Bulk::Taken => Ok(false),
                Bulk::Stall => {
                    self.note(cx, format!("ep {address:#x} stream {stream}: STALL"));
                    self.halt(cx, slot, dci)?;
                    let moved = vec![0; td.len()];
                    self.complete_td(cx, slot, dci, td, &moved, CC_STALL)?;
                    self.sync_endpoint(cx, slot, dci)?;
                    Ok(true)
                }
                Bulk::Data(data) => {
                    let short = data.len() < total;
                    let moved = Self::scatter(cx, td, &data)?;
                    self.complete_td(cx, slot, dci, td, &moved, if short { CC_SHORT } else { CC_SUCCESS })?;
                    Ok(true)
                }
            }
        } else {
            let data = Self::gather(cx, td)?;
            let got = drive.bulk_out(address, stream, &data)?;
            if self.trace_registers {
                let what = match &got {
                    Bulk::Data(_) | Bulk::Nak => "NAK",
                    Bulk::Taken => "taken",
                    Bulk::Stall => "STALL",
                };
                self.note(cx, format!("bulk OUT {address:#x} stream {stream} {} B {:02x?}: {what}", data.len(),
                                      &data[..data.len().min(32)]));
            }
            match got {
                Bulk::Nak | Bulk::Data(_) => Ok(false),
                Bulk::Stall => {
                    self.note(cx, format!("ep {address:#x} stream {stream}: STALL"));
                    self.halt(cx, slot, dci)?;
                    let moved = vec![0; td.len()];
                    self.complete_td(cx, slot, dci, td, &moved, CC_STALL)?;
                    self.sync_endpoint(cx, slot, dci)?;
                    Ok(true)
                }
                Bulk::Taken => {
                    let moved: Vec<u32> = td
                        .iter()
                        .map(|(_, t)| if matches!(t[3] >> 10 & 0x3f, NORMAL | DATA) { t[2] & 0x1ffff } else { 0 })
                        .collect();
                    self.complete_td(cx, slot, dci, td, &moved, CC_SUCCESS)?;
                    Ok(true)
                }
            }
        }
    }

    fn control_td(&mut self, cx: &mut Cx<'_>, slot: u8, td: &[(u64, [u32; 4])]) -> Result<bool, String> {
        let (address, first) = td[0];
        let kind = first[3] >> 10 & 0x3f;
        let Some(drive) = self.drive.as_mut() else {
            return Ok(false);
        };
        let ep = self
            .slots
            .get_mut(&slot)
            .and_then(|s| s.endpoints.get_mut(&1))
            .ok_or("xHCI control transfer on a slot without EP0")?;
        match kind {
            SETUP => {
                if first[3] & (1 << 6) == 0 || first[2] & 0x1ffff != 8 {
                    return Err("xHCI setup TRB without 8 immediate bytes".into());
                }
                let setup = (u64::from(first[0]) | u64::from(first[1]) << 32).to_le_bytes();
                ep.control = Control { setup: Some(setup), reply: None, out: vec![] };
                let length = u16::from_le_bytes([setup[6], setup[7]]);
                if setup[0] & 0x80 != 0 && length > 0 {
                    let reply = drive.control(setup, &[]);
                    let line = format!("control {:02x?} -> {}", setup, match &reply { Some(r) => format!("{} B", r.len()), None => "STALL".into() });
                    ep.control.reply = Some(reply);
                    self.note(cx, line);
                }
                let moved = vec![8];
                self.complete_td(cx, slot, 1, td, &moved, CC_SUCCESS)?;
                Ok(true)
            }
            DATA => {
                let total = Self::td_length(td);
                let input = first[3] & (1 << 16) != 0;
                if input {
                    match ep.control.reply.clone() {
                        Some(Some(data)) => {
                            let short = data.len() < total;
                            let moved = Self::scatter(cx, td, &data[..data.len().min(total)])?;
                            self.complete_td(cx, slot, 1, td, &moved, if short { CC_SHORT } else { CC_SUCCESS })?;
                        }
                        _ => {
                            self.halt(cx, slot, 1)?;
                            let moved = vec![0; td.len()];
                            self.complete_td(cx, slot, 1, td, &moved, CC_STALL)?;
                            self.sync_endpoint(cx, slot, 1)?;
                        }
                    }
                } else {
                    let data = Self::gather(cx, td)?;
                    ep.control.out = data;
                    let moved: Vec<u32> = td.iter().map(|(_, t)| t[2] & 0x1ffff).collect();
                    self.complete_td(cx, slot, 1, td, &moved, CC_SUCCESS)?;
                }
                Ok(true)
            }
            STATUS => {
                let setup = ep.control.setup.take();
                let mut stall = false;
                if let Some(setup) = setup {
                    let length = u16::from_le_bytes([setup[6], setup[7]]);
                    if setup[0] & 0x80 == 0 || length == 0 {
                        let out = std::mem::take(&mut ep.control.out);
                        let reply = drive.control(setup, &out);
                        stall = reply.is_none();
                        self.note(cx, format!("control {setup:02x?} -> {}", if stall { "STALL" } else { "ok" }));
                    }
                }
                if stall {
                    self.halt(cx, slot, 1)?;
                    self.transfer_event(cx, slot, 1, address, CC_STALL, 0, false)?;
                    self.sync_endpoint(cx, slot, 1)?;
                } else {
                    let moved = vec![0; td.len()];
                    self.complete_td(cx, slot, 1, td, &moved, CC_SUCCESS)?;
                }
                Ok(true)
            }
            NORMAL | NOOP | EVENT_DATA => {
                let moved: Vec<u32> = td.iter().map(|(_, t)| t[2] & 0x1ffff).collect();
                self.complete_td(cx, slot, 1, td, &moved, CC_SUCCESS)?;
                Ok(true)
            }
            _ => Err(format!("xHCI TRB type {kind} on the control ring")),
        }
    }
}

#[cfg(test)]
mod tests;
