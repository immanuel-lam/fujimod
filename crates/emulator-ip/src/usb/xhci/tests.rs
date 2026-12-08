//! A minimal xHCI driver against the model: rings in a flat RAM, one
//! interrupter, the simulated RTL9210B on port 2.
use super::*;
use fujimod_emulator_devices::{Host, Record};
use std::sync::atomic::{AtomicU32, Ordering};

struct Board {
    now: u64,
    ram: Vec<u8>,
}
impl Host for Board {
    fn now(&self) -> u64 {
        self.now
    }
    fn schedule(&mut self, _: usize, _: u64, _: u64) {}
    fn set_irq(&mut self, _: u32, _: bool) {}
    fn raise_irq(&mut self, _: usize, _: u32) -> Result<(), String> {
        Err("not wired".into())
    }
    fn ram_read(&self, address: u64, out: &mut [u8]) -> Result<(), String> {
        let start = address as usize;
        out.copy_from_slice(self.ram.get(start..start + out.len()).ok_or("DMA outside RAM")?);
        Ok(())
    }
    fn ram_write(&mut self, address: u64, bytes: &[u8]) -> Result<(), String> {
        let start = address as usize;
        self.ram
            .get_mut(start..start + bytes.len())
            .ok_or("DMA outside RAM")?
            .copy_from_slice(bytes);
        Ok(())
    }
    fn record(&mut self, _: Record) {}
}

const DCBAA: u64 = 0x1000;
const CMD_RING: u64 = 0x2000;
const EVENT_RING: u64 = 0x3000;
const ERST: u64 = 0x3800;
const INPUT: u64 = 0x4000;
const OUTPUT: u64 = 0x5000;
const EP0_RING: u64 = 0x6000;
const BUFFER: u64 = 0x8000;
const MS: u64 = 1_000_000;

struct Driver {
    x: Xhci,
    b: Board,
    cmd: u64,
    ev: u64,
    ev_cycle: bool,
    ep0: u64,
    image: std::path::PathBuf,
}

impl Drop for Driver {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.image);
    }
}

fn image() -> std::path::PathBuf {
    static N: AtomicU32 = AtomicU32::new(0);
    let path = std::env::temp_dir().join(format!(
        "fujimod-xhci-{}-{}.img",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    std::fs::File::create(&path).unwrap().set_len(1 << 20).unwrap();
    path
}

fn spec(image: &std::path::Path) -> DriveSpec {
    DriveSpec {
        image: image.display().to_string(),
        orientation: 1,
        transport: super::super::msc::Transport::Bot,
        gen2: true,
        reported_sectors: 0,
        not_ready: 0,
        cc_wrong: false,
        dead_lanes: false,
    }
}

impl Driver {
    fn new() -> Self {
        let mut d = Driver {
            x: Xhci::new(HostConfig { command_ticks: 1000, train_ticks: 2 * MS, reset_ticks: MS }),
            b: Board { now: 0, ram: vec![0; 0x10000] },
            cmd: CMD_RING,
            ev: EVENT_RING,
            ev_cycle: true,
            ep0: EP0_RING,
            image: image(),
        };
        d.w(0x20, 2);
        d.run(2 * MS);
        d.w(0x58, 8);
        d.w(0x50, DCBAA as u32);
        d.w(0x38, CMD_RING as u32 | 1);
        d.put(ERST, &[EVENT_RING as u32, 0, 16, 0]);
        d.w(0x1028, 1);
        d.w(0x1030, ERST as u32);
        d.w(0x1038, EVENT_RING as u32);
        d.w(0x1020, 2);
        d.w(0x20, 1 | 4);
        d.x.set_lanes(0x100 | 0x10 | 5);
        d
    }
    fn w(&mut self, offset: u32, value: u32) {
        let mut cx = Cx::new(&mut self.b, 0, 0, 0);
        self.x.write(&mut cx, offset, value).unwrap();
    }
    fn r(&mut self, offset: u32) -> u32 {
        let mut cx = Cx::new(&mut self.b, 0, 0, 0);
        self.x.read(&mut cx, offset).unwrap()
    }
    fn put(&mut self, address: u64, words: &[u32]) {
        for (i, w) in words.iter().enumerate() {
            let at = address as usize + 4 * i;
            self.b.ram[at..at + 4].copy_from_slice(&w.to_le_bytes());
        }
    }
    fn get(&self, address: u64) -> u32 {
        let at = address as usize;
        u32::from_le_bytes(self.b.ram[at..at + 4].try_into().unwrap())
    }
    fn run(&mut self, until: u64) {
        while let Some(at) = self.x.next_deadline().filter(|&t| t <= until) {
            self.b.now = self.b.now.max(at);
            let mut cx = Cx::new(&mut self.b, 0, 0, 0);
            self.x.advance(&mut cx).unwrap();
        }
        self.b.now = until;
    }
    fn later(&mut self, ticks: u64) {
        let until = self.b.now + ticks;
        self.run(until);
    }
    fn attach(&mut self, plug: bool) {
        let now = self.b.now;
        let spec = plug.then(|| spec(&self.image));
        self.x.attach(now, spec).unwrap();
    }
    /// The next event TRB, consumed (ERDP advanced with EHB written back).
    fn event(&mut self) -> Option<[u32; 4]> {
        let trb = [0, 4, 8, 12].map(|o| self.get(self.ev + o));
        if (trb[3] & 1 != 0) != self.ev_cycle {
            return None;
        }
        self.ev += 16;
        if self.ev == EVENT_RING + 16 * 16 {
            self.ev = EVENT_RING;
            self.ev_cycle = !self.ev_cycle;
        }
        self.w(0x1038, self.ev as u32 | 8);
        Some(trb)
    }
    fn events(&mut self) -> Vec<[u32; 4]> {
        std::iter::from_fn(|| self.event()).collect()
    }
    fn command(&mut self, trb: [u32; 4]) -> [u32; 4] {
        self.put(self.cmd, &[trb[0], trb[1], trb[2], trb[3] | 1]);
        self.cmd += 16;
        self.w(0x2000, 0);
        self.later(MS);
        let events = self.events();
        *events.iter().find(|e| e[3] >> 10 & 0x3f == 33).expect("command completion")
    }
    /// Enable Slot + Address Device for the drive on port 2; returns the slot.
    fn address(&mut self) -> u8 {
        let done = self.command([0, 0, 0, 9 << 10]);
        assert_eq!(done[2] >> 24, 1);
        let slot = (done[3] >> 24) as u8;
        self.put(DCBAA + 8 * u64::from(slot), &[OUTPUT as u32, 0]);
        self.put(INPUT, &[0, 3]);
        self.put(INPUT + 64, &[1 << 27 | 5 << 20, 2 << 16, 0, 0]);
        self.put(INPUT + 128, &[0, 3 << 1 | 4 << 3 | 512 << 16, EP0_RING as u32 | 1, 0]);
        let done = self.command([INPUT as u32, 0, 0, u32::from(slot) << 24 | 11 << 10]);
        assert_eq!(done[2] >> 24, 1, "Address Device");
        slot
    }
    /// GET_DESCRIPTOR(device) on EP0; returns the status stage's transfer event.
    fn get_device_descriptor(&mut self, slot: u8) -> Vec<[u32; 4]> {
        let setup: [u8; 8] = [0x80, 6, 0, 1, 0, 0, 18, 0];
        let lo = u32::from_le_bytes(setup[..4].try_into().unwrap());
        let hi = u32::from_le_bytes(setup[4..].try_into().unwrap());
        let at = self.ep0;
        self.put(at, &[lo, hi, 8, 3 << 16 | 2 << 10 | 1 << 6 | 1]);
        self.put(at + 16, &[BUFFER as u32, 0, 18, 1 << 16 | 3 << 10 | 1]);
        self.put(at + 32, &[0, 0, 0, 4 << 10 | 1 << 5 | 1]);
        self.ep0 += 48;
        self.w(0x2000 + 4 * u32::from(slot), 1);
        self.later(MS);
        self.events()
    }
}

fn port_events(events: &[[u32; 4]]) -> usize {
    events.iter().filter(|e| e[3] >> 10 & 0x3f == 34).count()
}

#[test]
fn a_plug_links_at_10g_and_an_unplug_reports_the_disconnect() {
    let mut d = Driver::new();
    d.attach(true);
    d.later(5 * MS);
    let events = d.events();
    assert_eq!(port_events(&events), 1);
    assert_eq!(events[0][0] >> 24, 2, "port 2");
    let portsc = d.r(0x430);
    assert_eq!(portsc & (1 | PED | CSC), 1 | PED | CSC);
    assert_eq!(portsc >> 10 & 0xf, 5, "SuperSpeedPlus");
    d.w(0x430, PP | CSC);
    d.attach(false);
    d.later(MS);
    let events = d.events();
    assert_eq!(port_events(&events), 1, "the unplug posts a port status change");
    let portsc = d.r(0x430);
    assert_eq!(portsc & (1 | PED), 0);
    assert_ne!(portsc & CSC, 0);
}

#[test]
fn transfers_to_an_unplugged_device_fail_and_its_slot_can_still_be_disabled() {
    let mut d = Driver::new();
    d.attach(true);
    d.later(5 * MS);
    d.events();
    let slot = d.address();
    let ok = d.get_device_descriptor(slot);
    assert!(ok.iter().all(|e| e[2] >> 24 == 1), "{ok:x?}");
    assert_eq!(&d.b.ram[BUFFER as usize..BUFFER as usize + 2], &[18, 1]);
    d.attach(false);
    d.later(MS);
    d.events();
    let failed = d.get_device_descriptor(slot);
    let transfer: Vec<_> = failed.iter().filter(|e| e[3] >> 10 & 0x3f == 32).collect();
    assert_eq!(transfer.len(), 1);
    assert_eq!(transfer[0][2] >> 24, CC_TRANSACTION);
    assert_eq!(d.get(OUTPUT + 64) & 7, 2, "EP0 halted");
    let done = d.command([0, 0, 0, u32::from(slot) << 24 | 10 << 10]);
    assert_eq!(done[2] >> 24, CC_SUCCESS, "Disable Slot after the unplug");
}

#[test]
fn a_replugged_drive_does_not_answer_on_the_old_slot() {
    let mut d = Driver::new();
    d.attach(true);
    d.later(5 * MS);
    d.events();
    let slot = d.address();
    d.attach(false);
    d.later(MS);
    d.attach(true);
    d.later(5 * MS);
    d.events();
    let failed = d.get_device_descriptor(slot);
    assert!(failed.iter().any(|e| e[3] >> 10 & 0x3f == 32 && e[2] >> 24 == CC_TRANSACTION));
}

#[test]
fn a_doorbell_restarts_a_stopped_endpoint() {
    let mut d = Driver::new();
    d.attach(true);
    d.later(5 * MS);
    d.events();
    let slot = d.address();
    let done = d.command([0, 0, 0, u32::from(slot) << 24 | 1 << 16 | 15 << 10]);
    assert_eq!(done[2] >> 24, CC_SUCCESS, "Stop Endpoint");
    assert_eq!(d.get(OUTPUT + 64) & 7, 3, "stopped");
    let events = d.get_device_descriptor(slot);
    let transfers: Vec<_> = events.iter().filter(|e| e[3] >> 10 & 0x3f == 32).collect();
    assert!(!transfers.is_empty() && transfers.iter().all(|e| e[2] >> 24 == 1), "{events:x?}");
    assert_eq!(d.get(OUTPUT + 64) & 7, 1, "running again");
}

#[test]
fn the_host_sources_vbus_only_while_it_runs_with_port_power() {
    let mut d = Driver::new();
    assert!(d.x.sourcing_vbus());
    d.w(0x20, 4);
    assert!(!d.x.sourcing_vbus());
}
