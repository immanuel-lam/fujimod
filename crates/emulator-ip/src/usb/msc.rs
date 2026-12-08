//! A USB 3 mass-storage bridge behind an xHCI root port: the Realtek
//! RTL9210B-CG NVMe bridge (0bda:9210) as a Mac reports it, with interface 0
//! alternate 0 Bulk-Only Transport (08/06/50) and alternate 1 USB Attached SCSI
//! (08/06/62, four pipes, 32 streams), backed by a raw disk image of 512-byte
//! sectors.
//!
//! Descriptor layouts: USB 3.2 r1.0 chapter 9; BOT: USB MSC Bulk-Only
//! Transport 1.0; UAS: USB Attached SCSI 1.0 (T10 UAS-2 IUs); SCSI: SPC-4 and
//! SBC-3. Only the commands a camera's mass-storage driver sends are served;
//! every other command answers CHECK CONDITION / ILLEGAL REQUEST, as a bridge
//! does.
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::os::unix::fs::FileExt;
use std::sync::Arc;

/// Which transports the drive offers.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Transport {
    /// Interface 0 alternate 0 BOT, alternate 1 UAS (the RTL9210B-CG).
    BotAndUas,
    /// Only alternate 0, BOT.
    Bot,
    /// Only UAS (08/06/62 as alternate 0).
    Uas,
    /// One vendor interface FF/42/01 with two bulk endpoints: what the camera
    /// parsed on run R2 (not mass storage).
    Vendor,
    /// A USB 3 hub (device class 09, interface 09/00/00, one interrupt
    /// endpoint): no storage behind it is reachable without a hub driver.
    Hub,
}

/// The drive as plugged into the port.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct DriveSpec {
    /// Raw disk image, 512-byte sectors (sparse file is fine).
    pub image: String,
    /// Type-C plug orientation (CC1 = 0, CC2 = 1); the SuperSpeed lanes only
    /// train when the host's lane mux selects the same one.
    pub orientation: u8,
    pub transport: Transport,
    /// SuperSpeedPlus (10 Gb/s, PSIV 5) or SuperSpeed (5 Gb/s, PSIV 4).
    pub gen2: bool,
    /// Capacity reported to READ CAPACITY, in 512-byte sectors (0 = the
    /// image's size). Sectors past the image read as zeros and drop writes.
    #[serde(default)]
    pub reported_sectors: u64,
    /// The first N media commands answer CHECK CONDITION / NOT READY
    /// (02/04/01, becoming ready), as a bridge whose NVMe drive is spinning up.
    #[serde(default)]
    pub not_ready: u32,
    /// The Type-C controller reports the other CC orientation than the one
    /// the lanes train on (a cable or adapter that lies): an orientation
    /// learner then never links.
    #[serde(default)]
    pub cc_wrong: bool,
    /// The SuperSpeed pairs never train (a USB 2.0-only cable, a damaged
    /// lane): the port reaches SS.Inactive whatever the mux selects.
    #[serde(default)]
    pub dead_lanes: bool,
}

/// What a bulk endpoint did with a transfer.
#[derive(Debug, PartialEq, Eq)]
pub enum Bulk {
    /// IN data (possibly empty or shorter than asked).
    Data(Vec<u8>),
    /// OUT data taken.
    Taken,
    /// No data yet / not ready to take: the host retries later.
    Nak,
    Stall,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
struct Task {
    /// Data the device still has to send (IN commands).
    data_in: Vec<u8>,
    /// Bytes the device still expects (OUT commands).
    out_expected: usize,
    out: Vec<u8>,
    cdb: Vec<u8>,
    /// Transfer length the host announced (BOT dCBWDataTransferLength).
    host_length: u32,
    host_in: bool,
    status: u8,
    sense: [u8; 3],
    /// Bytes moved in the data phase.
    moved: u32,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
enum Bot {
    #[default]
    Idle,
    Data {
        tag: u32,
        task: Task,
    },
    Status(Vec<u8>),
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Counters {
    pub control: u64,
    pub commands: u64,
    pub read_sectors: u64,
    pub written_sectors: u64,
    pub last_cdb: Vec<u8>,
    /// Opcode -> count.
    pub opcodes: BTreeMap<u8, u64>,
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Drive {
    pub spec: DriveSpec,
    sectors: u64,
    pub configuration: u8,
    pub alternate: u8,
    /// Halted endpoint addresses.
    halted: Vec<u8>,
    bot: Bot,
    /// UAS tasks by tag.
    uas: BTreeMap<u16, Task>,
    /// UAS tags whose sense IU is ready, in completion order.
    sense: BTreeMap<u16, Vec<u8>>,
    last_sense: [u8; 3],
    #[serde(default)]
    not_ready_left: u32,
    pub counters: Counters,
    #[serde(skip)]
    file: Option<Arc<std::fs::File>>,
}

impl Drive {
    pub fn open(spec: DriveSpec) -> Result<Self, String> {
        if spec.orientation > 1 {
            return Err("a Type-C plug orientation is 0 or 1".into());
        }
        let mut drive = Self {
            spec,
            sectors: 0,
            configuration: 0,
            alternate: 0,
            halted: vec![],
            bot: Bot::Idle,
            uas: BTreeMap::new(),
            sense: BTreeMap::new(),
            last_sense: [0; 3],
            not_ready_left: 0,
            counters: Counters::default(),
            file: None,
        };
        drive.file()?;
        drive.not_ready_left = drive.spec.not_ready;
        Ok(drive)
    }

    fn file(&mut self) -> Result<Arc<std::fs::File>, String> {
        if let Some(file) = &self.file {
            return Ok(file.clone());
        }
        let file = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open(&self.spec.image)
            .map_err(|e| format!("USB drive image {}: {e}", self.spec.image))?;
        let length = file
            .metadata()
            .map_err(|e| format!("USB drive image {}: {e}", self.spec.image))?
            .len();
        if length < 512 * 64 || length % 512 != 0 {
            return Err(format!(
                "USB drive image {} must be a multiple of 512 bytes, at least 32 KiB",
                self.spec.image
            ));
        }
        self.sectors = if self.spec.reported_sectors != 0 {
            self.spec.reported_sectors
        } else {
            length / 512
        };
        let file = Arc::new(file);
        self.file = Some(file.clone());
        Ok(file)
    }

    /// Bus reset / port reset: the device returns to its default state.
    pub fn reset(&mut self) {
        self.configuration = 0;
        self.alternate = 0;
        self.halted.clear();
        self.bot = Bot::Idle;
        self.uas.clear();
        self.sense.clear();
    }

    pub fn uas_selected(&self) -> bool {
        match self.spec.transport {
            Transport::BotAndUas => self.alternate == 1,
            Transport::Uas => true,
            _ => false,
        }
    }

    pub fn device_descriptor(&self) -> Vec<u8> {
        // bcdUSB 3.20, class 0 (per interface), EP0 512 B (2^9), 0bda:9210,
        // bcdDevice 20.01, strings 1/2/3, one configuration.
        let class = if self.spec.transport == Transport::Hub { 9 } else { 0 };
        let protocol = if self.spec.transport == Transport::Hub { 3 } else { 0 };
        vec![
            18, 1, 0x20, 0x03, class, 0, protocol, 9, 0xda, 0x0b, 0x10, 0x92, 0x01, 0x20, 1, 2, 3, 1,
        ]
    }

    /// The RTL9210B-CG configuration at SuperSpeed(+): if0 alt0 BOT (bulk
    /// 0x81 IN, 0x02 OUT), alt1 UAS (0x01 command, 0x82 status, 0x83 data
    /// in, 0x04 data out, 2^5 streams on the last three), every endpoint 1024 B
    /// with its SuperSpeed companion and, under UAS, its pipe-usage
    /// descriptor. 121 bytes with both alternates.
    pub fn configuration_descriptor(&self) -> Vec<u8> {
        fn endpoint(address: u8, burst: u8, streams: u8, pipe: Option<u8>) -> Vec<u8> {
            let mut d = vec![7, 5, address, 2, 0, 4, 0, 6, 0x30, burst, streams, 0, 0];
            if let Some(pipe) = pipe {
                d.extend([4, 0x24, pipe, 0]);
            }
            d
        }
        let uas = |body: &mut Vec<u8>, alternate: u8| {
            body.extend([9, 4, 0, alternate, 4, 8, 6, 0x62, 0]);
            body.extend(endpoint(0x01, 0, 0, Some(1)));
            body.extend(endpoint(0x82, 15, 5, Some(2)));
            body.extend(endpoint(0x83, 15, 5, Some(3)));
            body.extend(endpoint(0x04, 15, 5, Some(4)));
        };
        let mut body = vec![];
        match self.spec.transport {
            Transport::BotAndUas | Transport::Bot => {
                body.extend([9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
                body.extend(endpoint(0x81, 15, 0, None));
                body.extend(endpoint(0x02, 15, 0, None));
                if self.spec.transport == Transport::BotAndUas {
                    uas(&mut body, 1);
                }
            }
            Transport::Uas => uas(&mut body, 0),
            Transport::Vendor => {
                body.extend([9, 4, 0, 0, 2, 0xff, 0x42, 0x01, 0]);
                body.extend(endpoint(0x81, 15, 0, None));
                body.extend(endpoint(0x02, 15, 0, None));
            }
            Transport::Hub => {
                body.extend([9, 4, 0, 0, 1, 9, 0, 0, 0]);
                body.extend([7, 5, 0x81, 3, 2, 0, 8, 6, 0x30, 0, 0, 2, 0]);
            }
        }
        let total = 9 + body.len();
        let attributes = if self.spec.transport == Transport::Hub { 0xe0 } else { 0x80 };
        let mut d = vec![9, 2, total as u8, (total >> 8) as u8, 1, 1, 0, attributes, 0x70];
        d.extend(body);
        d
    }

    fn bos_descriptor(&self) -> Vec<u8> {
        let mut caps = vec![
            // USB 2.0 extension: LPM.
            7, 0x10, 2, 0x02, 0, 0, 0,
            // SuperSpeed device capability: speeds FS/HS/SS, U1 10 us, U2 2047 us.
            10, 0x10, 3, 0, 0x0e, 0, 1, 0x0a, 0xff, 0x07,
        ];
        if self.spec.gen2 {
            // SuperSpeedPlus capability: one sublink speed pair (10 Gb/s, symmetric).
            caps.extend([
                20, 0x10, 0x0a, 0, 1, 0, 0, 0, 0x00, 0x11, 0, 0, 0x30, 0x40, 0x0a, 0, 0xb0,
                0x40, 0x0a, 0,
            ]);
        }
        let total = 5 + caps.len();
        let mut d = vec![
            5,
            0x0f,
            total as u8,
            (total >> 8) as u8,
            if self.spec.gen2 { 3 } else { 2 },
        ];
        d.extend(caps);
        d
    }

    fn string(index: u8) -> Option<Vec<u8>> {
        let text = match index {
            0 => return Some(vec![4, 3, 0x09, 0x04]),
            1 => "Realtek",
            2 => "RTL9210B-CG",
            3 => "012345678909",
            _ => return None,
        };
        let mut d = vec![(2 + 2 * text.len()) as u8, 3];
        for c in text.encode_utf16() {
            d.extend(c.to_le_bytes());
        }
        Some(d)
    }

    /// One control transfer. `None` is a STALL.
    pub fn control(&mut self, setup: [u8; 8], out: &[u8]) -> Option<Vec<u8>> {
        self.counters.control += 1;
        let request_type = setup[0];
        let request = setup[1];
        let value = u16::from_le_bytes([setup[2], setup[3]]);
        let index = u16::from_le_bytes([setup[4], setup[5]]);
        let length = usize::from(u16::from_le_bytes([setup[6], setup[7]]));
        let mut reply = match (request_type, request) {
            (0x80, 6) => match (value >> 8) as u8 {
                1 => self.device_descriptor(),
                2 if value & 0xff == 0 => self.configuration_descriptor(),
                3 => Self::string(value as u8)?,
                0x0f => self.bos_descriptor(),
                _ => return None,
            },
            (0x00, 9) => {
                if value > 1 {
                    return None;
                }
                self.configuration = value as u8;
                self.alternate = 0;
                self.halted.clear();
                self.bot = Bot::Idle;
                vec![]
            }
            (0x80, 8) => vec![self.configuration],
            (0x01, 11) => {
                let limit = u16::from(self.spec.transport == Transport::BotAndUas);
                if index != 0 || value > limit || self.configuration == 0 {
                    return None;
                }
                self.alternate = value as u8;
                self.halted.clear();
                self.bot = Bot::Idle;
                self.uas.clear();
                self.sense.clear();
                vec![]
            }
            (0x81, 10) if index == 0 => vec![self.alternate],
            (0x80, 0) => vec![0, 0],
            (0x81, 0) => vec![0, 0],
            (0x82, 0) => vec![u8::from(self.halted.contains(&(index as u8))), 0],
            // CLEAR_FEATURE(ENDPOINT_HALT).
            (0x02, 1) if value == 0 => {
                self.halted.retain(|&e| e != index as u8);
                vec![]
            }
            (0x02, 3) if value == 0 => {
                self.halted.push(index as u8);
                vec![]
            }
            // Device/interface features (U1/U2 enable, function suspend).
            (0x00, 1) | (0x00, 3) | (0x01, 1) | (0x01, 3) => vec![],
            // SET_SEL (6 bytes) and SET_ISOCH_DELAY.
            (0x00, 0x30) if out.len() == 6 => vec![],
            (0x00, 0x31) => vec![],
            // BOT: Get Max LUN, Bulk-Only Mass Storage Reset.
            (0xa1, 0xfe) if index == 0 => vec![0],
            (0x21, 0xff) if index == 0 => {
                self.bot = Bot::Idle;
                vec![]
            }
            _ => return None,
        };
        reply.truncate(length);
        Some(reply)
    }

    fn halted(&self, address: u8) -> bool {
        self.halted.contains(&address)
    }

    /// A bulk OUT transfer on `address` (stream 0 unless UAS).
    pub fn bulk_out(&mut self, address: u8, stream: u16, data: &[u8]) -> Result<Bulk, String> {
        if self.configuration == 0
            || self.halted(address)
            || matches!(self.spec.transport, Transport::Vendor | Transport::Hub)
        {
            return Ok(Bulk::Stall);
        }
        if self.uas_selected() {
            return match address {
                0x01 => self.uas_command(data),
                0x04 => self.uas_data_out(stream, data),
                _ => Ok(Bulk::Stall),
            };
        }
        if address != 0x02 {
            return Ok(Bulk::Stall);
        }
        match std::mem::take(&mut self.bot) {
            Bot::Idle => {
                if data.len() != 31 || &data[0..4] != b"USBC" {
                    // Invalid CBW: halt both bulk endpoints until reset recovery.
                    self.halted.extend([0x81, 0x02]);
                    return Ok(Bulk::Taken);
                }
                let tag = u32::from_le_bytes(data[4..8].try_into().unwrap());
                let length = u32::from_le_bytes(data[8..12].try_into().unwrap());
                let host_in = data[12] & 0x80 != 0;
                let cdb_length = usize::from(data[14] & 0x1f).clamp(1, 16);
                let cdb = data[15..15 + cdb_length].to_vec();
                let mut task = self.scsi_start(&cdb)?;
                task.host_length = length;
                task.host_in = host_in;
                if task.out_expected > 0 {
                    task.out_expected = task.out_expected.min(length as usize);
                }
                if length == 0 || (task.data_in.is_empty() && task.out_expected == 0 && !host_in) {
                    let csw = self.bot_status(tag, &task, length);
                    self.bot = Bot::Status(csw);
                } else {
                    self.bot = Bot::Data { tag, task };
                }
                Ok(Bulk::Taken)
            }
            Bot::Data { tag, mut task } if !task.host_in => {
                task.out.extend_from_slice(data);
                task.moved += data.len() as u32;
                if task.moved >= task.host_length {
                    self.scsi_finish(&mut task)?;
                    let csw = self.bot_status(tag, &task, task.host_length);
                    self.bot = Bot::Status(csw);
                } else {
                    self.bot = Bot::Data { tag, task };
                }
                Ok(Bulk::Taken)
            }
            other => {
                // Data OUT where the device expects IN or a status read: phase error.
                self.bot = other;
                Ok(Bulk::Stall)
            }
        }
    }

    /// A bulk IN transfer of at most `size` bytes.
    pub fn bulk_in(&mut self, address: u8, stream: u16, size: usize) -> Result<Bulk, String> {
        if self.configuration == 0
            || self.halted(address)
            || matches!(self.spec.transport, Transport::Vendor | Transport::Hub)
        {
            return Ok(if self.spec.transport == Transport::Hub { Bulk::Nak } else { Bulk::Stall });
        }
        if self.uas_selected() {
            return Ok(match address {
                0x82 => match self.sense.remove(&stream) {
                    Some(iu) => Bulk::Data(iu),
                    None => Bulk::Nak,
                },
                0x83 => self.uas_data_in(stream, size),
                _ => Bulk::Stall,
            });
        }
        if address != 0x81 {
            return Ok(Bulk::Stall);
        }
        match std::mem::take(&mut self.bot) {
            Bot::Idle => Ok(Bulk::Nak),
            Bot::Status(csw) => Ok(Bulk::Data(csw)),
            Bot::Data { tag, mut task } if task.host_in => {
                let n = size.min(task.data_in.len());
                let chunk: Vec<u8> = task.data_in.drain(..n).collect();
                task.moved += n as u32;
                if task.data_in.is_empty() || n < size {
                    // Data phase over (short or complete); CSW next.
                    let csw = self.bot_status(tag, &task, task.host_length);
                    self.bot = Bot::Status(csw);
                } else {
                    self.bot = Bot::Data { tag, task };
                }
                Ok(Bulk::Data(chunk))
            }
            other => {
                self.bot = other;
                Ok(Bulk::Nak)
            }
        }
    }

    fn bot_status(&mut self, tag: u32, task: &Task, host_length: u32) -> Vec<u8> {
        let residue = host_length.saturating_sub(task.moved);
        let status = if task.status != 0 { 1 } else { 0 };
        let mut csw = b"USBS".to_vec();
        csw.extend(tag.to_le_bytes());
        csw.extend(residue.to_le_bytes());
        csw.push(status);
        csw
    }

    fn uas_command(&mut self, iu: &[u8]) -> Result<Bulk, String> {
        if iu.len() < 32 {
            return Ok(Bulk::Stall);
        }
        let tag = u16::from_be_bytes([iu[2], iu[3]]);
        match iu[0] {
            // COMMAND IU.
            0x01 => {
                let extra = usize::from(iu[6] & 0xfc);
                let cdb = iu[16..(32 + extra).min(iu.len())].to_vec();
                let mut task = self.scsi_start(&cdb)?;
                task.host_in = !task.data_in.is_empty();
                if task.out_expected == 0 {
                    // No data phase from the device's side: done once the data (if any) is read.
                    if task.data_in.is_empty() {
                        self.uas_complete(tag, &task);
                        return Ok(Bulk::Taken);
                    }
                }
                self.uas.insert(tag, task);
                Ok(Bulk::Taken)
            }
            // TASK MANAGEMENT IU: answer RESPONSE IU "function complete" on the status pipe.
            0x05 => {
                self.uas.clear();
                self.sense.insert(tag, vec![0x04, 0, iu[2], iu[3], 0, 0, 0, 0]);
                Ok(Bulk::Taken)
            }
            _ => Ok(Bulk::Stall),
        }
    }

    fn uas_data_in(&mut self, stream: u16, size: usize) -> Bulk {
        let Some(task) = self.uas.get_mut(&stream) else {
            return Bulk::Nak;
        };
        if task.data_in.is_empty() {
            return Bulk::Nak;
        }
        let n = size.min(task.data_in.len());
        let chunk: Vec<u8> = task.data_in.drain(..n).collect();
        task.moved += n as u32;
        if task.data_in.is_empty() {
            let task = self.uas.remove(&stream).unwrap();
            self.uas_complete(stream, &task);
        }
        Bulk::Data(chunk)
    }

    fn uas_data_out(&mut self, stream: u16, data: &[u8]) -> Result<Bulk, String> {
        let Some(task) = self.uas.get_mut(&stream) else {
            return Ok(Bulk::Nak);
        };
        if task.out_expected == 0 {
            return Ok(Bulk::Stall);
        }
        task.out.extend_from_slice(data);
        task.moved += data.len() as u32;
        if task.out.len() >= task.out_expected {
            let mut task = self.uas.remove(&stream).unwrap();
            self.scsi_finish(&mut task)?;
            self.uas_complete(stream, &task);
        }
        Ok(Bulk::Taken)
    }

    /// The SENSE IU for a finished task.
    fn uas_complete(&mut self, tag: u16, task: &Task) {
        let mut iu = vec![0x03, 0];
        iu.extend(tag.to_be_bytes());
        iu.extend([0, 0, task.status, 0, 0, 0, 0, 0, 0, 0]);
        if task.status != 0 {
            let sense = fixed_sense(task.sense);
            iu.extend((sense.len() as u16).to_be_bytes());
            iu.extend(sense);
        } else {
            iu.extend([0, 0]);
        }
        self.sense.insert(tag, iu);
    }

    fn check(&mut self, task: &mut Task, key: u8, asc: u8, ascq: u8) {
        task.status = 2;
        task.sense = [key, asc, ascq];
        task.data_in.clear();
        task.out_expected = 0;
        self.last_sense = task.sense;
    }

    /// Decode a CDB. IN data is produced now; OUT commands record what they expect.
    fn scsi_start(&mut self, cdb: &[u8]) -> Result<Task, String> {
        self.file()?;
        self.counters.commands += 1;
        self.counters.last_cdb = cdb.to_vec();
        *self.counters.opcodes.entry(cdb[0]).or_default() += 1;
        let mut task = Task {
            cdb: cdb.to_vec(),
            ..Task::default()
        };
        if self.not_ready_left > 0 && !matches!(cdb[0], 0x03 | 0x12) {
            self.not_ready_left -= 1;
            self.check(&mut task, 2, 0x04, 0x01);
            return Ok(task);
        }
        let be16 = |o: usize| usize::from(u16::from_be_bytes([cdb[o], cdb[o + 1]]));
        let be32 = |o: usize| u32::from_be_bytes(cdb[o..o + 4].try_into().unwrap());
        let be64 = |o: usize| u64::from_be_bytes(cdb[o..o + 8].try_into().unwrap());
        let need = |n: usize| cdb.len() >= n;
        let last = self.sectors - 1;
        match cdb[0] {
            0x00 | 0x1b | 0x1e | 0x35 | 0x91 => {}
            0x03 if need(6) => {
                let mut sense = fixed_sense(self.last_sense);
                sense.truncate(usize::from(cdb[4]));
                task.data_in = sense;
                self.last_sense = [0; 3];
            }
            0x12 if need(6) => {
                let allocation = be16(3);
                if cdb[1] & 1 != 0 {
                    task.data_in = match cdb[2] {
                        0x00 => vec![0, 0, 0, 3, 0x00, 0x80, 0x83],
                        0x80 => {
                            let mut page = vec![0, 0x80, 0, 12];
                            page.extend(b"012345678909");
                            page
                        }
                        0x83 => vec![0, 0x83, 0, 0],
                        _ => {
                            self.check(&mut task, 5, 0x24, 0);
                            return Ok(task);
                        }
                    };
                } else {
                    let mut data = vec![0x00, 0x00, 0x06, 0x02, 31, 0, 0, 0];
                    data.extend(b"Realtek ");
                    data.extend(b"RTL9210B-CG     ");
                    data.extend(b"1.00");
                    task.data_in = data;
                }
                task.data_in.truncate(allocation);
            }
            0xa0 if need(12) => {
                // REPORT LUNS: one LUN, 0.
                let mut data = vec![0, 0, 0, 8, 0, 0, 0, 0];
                data.extend([0u8; 8]);
                data.truncate(be32(6) as usize);
                task.data_in = data;
            }
            0x1a if need(6) => {
                let mut data = vec![3, 0, 0, 0];
                data.truncate(usize::from(cdb[4]));
                task.data_in = data;
            }
            0x5a if need(10) => {
                let mut data = vec![0, 6, 0, 0, 0, 0, 0, 0];
                data.truncate(be16(7));
                task.data_in = data;
            }
            0x23 if need(10) => {
                let blocks = u32::try_from(self.sectors).unwrap_or(u32::MAX);
                let mut data = vec![0, 0, 0, 8];
                data.extend(blocks.to_be_bytes());
                data.extend([2, 0, 2, 0]);
                data.truncate(be16(7));
                task.data_in = data;
            }
            0x25 if need(10) => {
                let mut data = u32::try_from(last).unwrap_or(u32::MAX).to_be_bytes().to_vec();
                data.extend(512u32.to_be_bytes());
                task.data_in = data;
            }
            0x9e if need(16) && cdb[1] & 0x1f == 0x10 => {
                let mut data = last.to_be_bytes().to_vec();
                data.extend(512u32.to_be_bytes());
                data.resize(32, 0);
                data.truncate(be32(10) as usize);
                task.data_in = data;
            }
            0x28 | 0x88 | 0x2a | 0x8a => {
                let (lba, count) = match cdb[0] {
                    0x28 | 0x2a if need(10) => (u64::from(be32(2)), be16(7) as u64),
                    0x88 | 0x8a if need(16) => (be64(2), u64::from(be32(10))),
                    _ => {
                        self.check(&mut task, 5, 0x20, 0);
                        return Ok(task);
                    }
                };
                if lba.checked_add(count).is_none_or(|end| end > self.sectors) {
                    self.check(&mut task, 5, 0x21, 0);
                    return Ok(task);
                }
                let bytes = (count * 512) as usize;
                if cdb[0] == 0x28 || cdb[0] == 0x88 {
                    let mut data = vec![0u8; bytes];
                    let file = self.file()?;
                    let length = file.metadata().map(|m| m.len()).unwrap_or(0);
                    let start = lba * 512;
                    if start < length {
                        let n = ((length - start) as usize).min(bytes);
                        file.read_exact_at(&mut data[..n], start)
                            .map_err(|e| format!("USB drive read at LBA {lba}: {e}"))?;
                    }
                    self.counters.read_sectors += count;
                    task.data_in = data;
                } else {
                    task.out_expected = bytes;
                }
            }
            _ => self.check(&mut task, 5, 0x20, 0),
        }
        Ok(task)
    }

    /// Finish an OUT command once its data has arrived.
    fn scsi_finish(&mut self, task: &mut Task) -> Result<(), String> {
        let cdb = task.cdb.clone();
        if matches!(cdb[0], 0x2a | 0x8a) && task.status == 0 {
            let lba = if cdb[0] == 0x2a {
                u64::from(u32::from_be_bytes(cdb[2..6].try_into().unwrap()))
            } else {
                u64::from_be_bytes(cdb[2..10].try_into().unwrap())
            };
            let whole = task.out.len() / 512 * 512;
            let file = self.file()?;
            let length = file.metadata().map(|m| m.len()).unwrap_or(0);
            let start = lba * 512;
            let n = (length.saturating_sub(start) as usize).min(whole);
            if n > 0 {
                file.write_all_at(&task.out[..n], start)
                    .map_err(|e| format!("USB drive write at LBA {lba}: {e}"))?;
            }
            self.counters.written_sectors += (whole / 512) as u64;
        }
        task.out_expected = 0;
        Ok(())
    }
}

fn fixed_sense([key, asc, ascq]: [u8; 3]) -> Vec<u8> {
    let mut sense = vec![0x70, 0, key, 0, 0, 0, 0, 10, 0, 0, 0, 0, asc, ascq, 0, 0, 0, 0];
    if key == 0 {
        sense[0] = 0x70;
    }
    sense
}

#[cfg(test)]
mod tests {
    use super::*;

    fn drive(transport: Transport) -> (Drive, std::path::PathBuf) {
        static NEXT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let path = std::env::temp_dir().join(format!(
            "fujimod-msc-test-{}-{}.img",
            std::process::id(),
            NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
        ));
        let file = std::fs::File::create(&path).unwrap();
        file.set_len(1 << 20).unwrap();
        file.write_all_at(b"BOOT", 0).unwrap();
        let drive = Drive::open(DriveSpec {
            image: path.to_string_lossy().into(),
            orientation: 1,
            transport,
            gen2: true,
            reported_sectors: 0,
            not_ready: 0,
            cc_wrong: false,
            dead_lanes: false,
        })
        .unwrap();
        (drive, path)
    }

    #[test]
    fn the_configuration_is_the_rtl9210b_121_bytes() {
        let (d, path) = drive(Transport::BotAndUas);
        let c = d.configuration_descriptor();
        assert_eq!(c.len(), 121);
        assert_eq!(&c[..4], &[9, 2, 121, 0]);
        assert_eq!(&c[9..18], &[9, 4, 0, 0, 2, 8, 6, 0x50, 0]);
        let (b, bot) = drive(Transport::Bot);
        assert_eq!(b.configuration_descriptor().len(), 9 + 9 + 26);
        let (v, vendor) = drive(Transport::Vendor);
        assert_eq!(&v.configuration_descriptor()[9..18], &[9, 4, 0, 0, 2, 0xff, 0x42, 1, 0]);
        let (h, hub) = drive(Transport::Hub);
        assert_eq!(h.device_descriptor()[4], 9);
        for p in [path, bot, vendor, hub] {
            std::fs::remove_file(p).ok();
        }
    }

    fn cbw(tag: u32, length: u32, input: bool, cdb: &[u8]) -> Vec<u8> {
        let mut c = b"USBC".to_vec();
        c.extend(tag.to_le_bytes());
        c.extend(length.to_le_bytes());
        c.push(if input { 0x80 } else { 0 });
        c.push(0);
        c.push(cdb.len() as u8);
        let mut cdb = cdb.to_vec();
        cdb.resize(16, 0);
        c.extend(cdb);
        c
    }

    #[test]
    fn bot_read_capacity_read_and_write() {
        let (mut d, path) = drive(Transport::Bot);
        d.control([0, 9, 1, 0, 0, 0, 0, 0], &[]).unwrap();
        d.bulk_out(0x02, 0, &cbw(7, 8, true, &[0x25, 0, 0, 0, 0, 0, 0, 0, 0, 0])).unwrap();
        assert_eq!(
            d.bulk_in(0x81, 0, 512).unwrap(),
            Bulk::Data(vec![0, 0, 7, 0xff, 0, 0, 2, 0])
        );
        let Bulk::Data(csw) = d.bulk_in(0x81, 0, 13).unwrap() else { panic!() };
        assert_eq!(&csw[..8], b"USBS\x07\0\0\0");
        assert_eq!(csw[12], 0);
        d.bulk_out(0x02, 0, &cbw(8, 512, false, &[0x2a, 0, 0, 0, 0, 1, 0, 0, 1, 0])).unwrap();
        d.bulk_out(0x02, 0, &[0x5a; 512]).unwrap();
        let Bulk::Data(csw) = d.bulk_in(0x81, 0, 13).unwrap() else { panic!() };
        assert_eq!(csw[12], 0);
        d.bulk_out(0x02, 0, &cbw(9, 1024, true, &[0x28, 0, 0, 0, 0, 0, 0, 0, 2, 0])).unwrap();
        let Bulk::Data(data) = d.bulk_in(0x81, 0, 1024).unwrap() else { panic!() };
        assert_eq!(&data[..4], b"BOOT");
        assert!(data[512..].iter().all(|&b| b == 0x5a));
        let Bulk::Data(csw) = d.bulk_in(0x81, 0, 13).unwrap() else { panic!() };
        assert_eq!(&csw[4..5], &[9]);
        // REPORT LUNS (the X-T5's first UAS command): one LUN, 0.
        d.bulk_out(0x02, 0, &cbw(10, 24, true, &[0xa0, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0, 0])).unwrap();
        assert_eq!(d.bulk_in(0x81, 0, 24).unwrap(), Bulk::Data([&[0, 0, 0, 8][..], &[0; 12]].concat()));
        let Bulk::Data(csw) = d.bulk_in(0x81, 0, 13).unwrap() else { panic!() };
        assert_eq!(csw[12], 0);
        std::fs::remove_file(path).ok();
    }

    #[test]
    fn uas_inquiry_on_streams() {
        let (mut d, path) = drive(Transport::BotAndUas);
        d.control([0, 9, 1, 0, 0, 0, 0, 0], &[]).unwrap();
        d.control([1, 11, 1, 0, 0, 0, 0, 0], &[]).unwrap();
        let mut iu = vec![1, 0, 0, 3, 0, 0, 0, 0];
        iu.extend([0; 8]);
        iu.extend([0x12, 0, 0, 0, 36, 0]);
        iu.resize(32, 0);
        assert_eq!(d.bulk_in(0x82, 3, 64).unwrap(), Bulk::Nak);
        assert_eq!(d.bulk_out(0x01, 0, &iu).unwrap(), Bulk::Taken);
        let Bulk::Data(data) = d.bulk_in(0x83, 3, 1024).unwrap() else { panic!() };
        assert_eq!(&data[8..15], b"Realtek");
        let Bulk::Data(sense) = d.bulk_in(0x82, 3, 64).unwrap() else { panic!() };
        assert_eq!(&sense[..4], &[3, 0, 0, 3]);
        assert_eq!(sense[6], 0);
        std::fs::remove_file(path).ok();
    }
}
