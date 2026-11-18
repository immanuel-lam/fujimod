//! AArch64 (ARMv8-A) general, vector and system registers. Local addition for
//! file snapshots of the X-T5 bring-up board: the system-register list covers
//! what an EL1 RTOS with EL2/EL3 start code programs. A register the engine
//! refuses to read is skipped at capture and so is not restored.
use super::*;

const fn enc(op0: u16, op1: u16, crn: u16, crm: u16, op2: u16) -> u16 {
    (op0 << 14) | (op1 << 11) | (crn << 7) | (crm << 3) | op2
}
const MIDR: u16 = enc(3, 0, 0, 0, 0);
/// System control registers, restored last (EL3, EL2, EL1) so translation
/// turns on only after the table registers are in place.
const CONTROL: [u16; 3] = [enc(3, 6, 1, 0, 0), enc(3, 4, 1, 0, 0), enc(3, 0, 1, 0, 0)];
const STACKS: [u16; 4] = [
    enc(3, 0, 4, 1, 0), // SP_EL0
    enc(3, 4, 4, 1, 0), // SP_EL1
    enc(3, 6, 4, 1, 0), // SP_EL2
    enc(3, 7, 4, 1, 0), // SP_EL3
];
const SYSTEM: &[u16] = &[
    // EL1 / EL0
    enc(3, 0, 1, 0, 1),  // ACTLR_EL1
    enc(3, 0, 1, 0, 2),  // CPACR_EL1
    enc(3, 0, 2, 0, 0),  // TTBR0_EL1
    enc(3, 0, 2, 0, 1),  // TTBR1_EL1
    enc(3, 0, 2, 0, 2),  // TCR_EL1
    enc(3, 0, 4, 0, 0),  // SPSR_EL1
    enc(3, 0, 4, 0, 1),  // ELR_EL1
    enc(3, 0, 5, 1, 0),  // AFSR0_EL1
    enc(3, 0, 5, 1, 1),  // AFSR1_EL1
    enc(3, 0, 5, 2, 0),  // ESR_EL1
    enc(3, 0, 6, 0, 0),  // FAR_EL1
    enc(3, 0, 7, 4, 0),  // PAR_EL1
    enc(3, 0, 10, 2, 0), // MAIR_EL1
    enc(3, 0, 10, 3, 0), // AMAIR_EL1
    enc(3, 0, 12, 0, 0), // VBAR_EL1
    enc(3, 0, 13, 0, 1), // CONTEXTIDR_EL1
    enc(3, 0, 13, 0, 4), // TPIDR_EL1
    enc(3, 0, 14, 1, 0), // CNTKCTL_EL1
    enc(3, 2, 0, 0, 0),  // CSSELR_EL1
    enc(3, 3, 13, 0, 2), // TPIDR_EL0
    enc(3, 3, 13, 0, 3), // TPIDRRO_EL0
    enc(3, 3, 14, 0, 0), // CNTFRQ_EL0
    enc(3, 3, 14, 2, 1), // CNTP_CTL_EL0
    enc(3, 3, 14, 2, 2), // CNTP_CVAL_EL0
    enc(3, 3, 14, 3, 1), // CNTV_CTL_EL0
    enc(3, 3, 14, 3, 2), // CNTV_CVAL_EL0
    enc(2, 0, 0, 2, 2),  // MDSCR_EL1
    // EL2
    enc(3, 4, 0, 0, 0),  // VPIDR_EL2
    enc(3, 4, 0, 0, 5),  // VMPIDR_EL2
    enc(3, 4, 1, 1, 0),  // HCR_EL2
    enc(3, 4, 1, 1, 1),  // MDCR_EL2
    enc(3, 4, 1, 1, 2),  // CPTR_EL2
    enc(3, 4, 1, 1, 3),  // HSTR_EL2
    enc(3, 4, 2, 0, 0),  // TTBR0_EL2
    enc(3, 4, 2, 0, 2),  // TCR_EL2
    enc(3, 4, 2, 1, 0),  // VTTBR_EL2
    enc(3, 4, 2, 1, 2),  // VTCR_EL2
    enc(3, 4, 4, 0, 0),  // SPSR_EL2
    enc(3, 4, 4, 0, 1),  // ELR_EL2
    enc(3, 4, 5, 2, 0),  // ESR_EL2
    enc(3, 4, 6, 0, 0),  // FAR_EL2
    enc(3, 4, 10, 2, 0), // MAIR_EL2
    enc(3, 4, 12, 0, 0), // VBAR_EL2
    enc(3, 4, 13, 0, 2), // TPIDR_EL2
    enc(3, 4, 14, 0, 3), // CNTVOFF_EL2
    enc(3, 4, 14, 1, 0), // CNTHCTL_EL2
    // EL3
    enc(3, 6, 1, 1, 0),  // SCR_EL3
    enc(3, 6, 1, 1, 2),  // CPTR_EL3
    enc(3, 6, 1, 3, 1),  // MDCR_EL3
    enc(3, 6, 2, 0, 0),  // TTBR0_EL3
    enc(3, 6, 2, 0, 2),  // TCR_EL3
    enc(3, 6, 4, 0, 0),  // SPSR_EL3
    enc(3, 6, 4, 0, 1),  // ELR_EL3
    enc(3, 6, 5, 2, 0),  // ESR_EL3
    enc(3, 6, 6, 0, 0),  // FAR_EL3
    enc(3, 6, 10, 2, 0), // MAIR_EL3
    enc(3, 6, 12, 0, 0), // VBAR_EL3
    enc(3, 6, 13, 0, 2), // TPIDR_EL3
];

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct State {
    midr: u64,
    x: [u64; 31],
    sp: u64,
    pc: u64,
    pstate: u64,
    fpcr: u64,
    fpsr: u64,
    v: [[u8; 16]; 32],
    stacks: Vec<(u16, u64)>,
    system: Vec<(u16, u64)>,
    control: Vec<(u16, u64)>,
}

fn sys(encoding: u16) -> Register {
    Register::Arm64System(arm::SystemRegister::from_encoding(encoding))
}
fn get(cpu: &Core, register: Register) -> Result<u64, String> {
    let mut bytes = [0; 8];
    cpu.read_register(register, &mut bytes)?;
    Ok(u64::from_le_bytes(bytes))
}
fn put(cpu: &Core, register: Register, value: u64) -> Result<(), String> {
    cpu.write_register(register, &value.to_le_bytes())
}
fn readable(cpu: &Core, list: &[u16]) -> Vec<(u16, u64)> {
    list.iter()
        .filter_map(|&e| Some((e, get(cpu, sys(e)).ok()?)))
        .collect()
}

impl State {
    pub(super) fn capture(cpu: &Core, _context: &Context) -> Result<Self, String> {
        let mut v = [[0u8; 16]; 32];
        for (index, value) in v.iter_mut().enumerate() {
            cpu.read_register(Register::V(index as u8), value)?;
        }
        Ok(Self {
            midr: get(cpu, sys(MIDR))?,
            x: array((0..31).map(|i| get(cpu, Register::X(i))))?,
            sp: get(cpu, Register::Sp)?,
            pc: get(cpu, Register::Pc)?,
            pstate: get(cpu, Register::Pstate)?,
            fpcr: get(cpu, Register::Fpcr)?,
            fpsr: get(cpu, Register::Fpsr)?,
            v,
            stacks: readable(cpu, &STACKS),
            system: readable(cpu, SYSTEM),
            control: readable(cpu, &CONTROL),
        })
    }
    pub(super) fn validate(&self, cpu: &Core) -> Result<(), String> {
        if cpu.model != Model::ArmV8A || self.midr != get(cpu, sys(MIDR))? {
            return Err("CPU snapshot architectural identity differs".into());
        }
        Ok(())
    }
    pub(super) fn install(&self, cpu: &Core) -> Result<(), String> {
        self.validate(cpu)?;
        let mut refused = Vec::new();
        for &(e, value) in self.system.iter().chain(&self.control) {
            if put(cpu, sys(e), value).is_err() {
                refused.push(e);
            }
        }
        for (index, value) in self.v.iter().enumerate() {
            cpu.write_register(Register::V(index as u8), value)?;
        }
        put(cpu, Register::Fpcr, self.fpcr)?;
        put(cpu, Register::Fpsr, self.fpsr)?;
        for (index, &value) in self.x.iter().enumerate() {
            put(cpu, Register::X(index as u8), value)?;
        }
        // The PSTATE write swaps the selected stack bank. Write the banked
        // stacks after it, and the selected stack pointer last.
        put(cpu, Register::Pstate, self.pstate)?;
        for &(e, value) in &self.stacks {
            if put(cpu, sys(e), value).is_err() {
                refused.push(e);
            }
        }
        put(cpu, Register::Sp, self.sp)?;
        put(cpu, Register::Pc, self.pc)?;
        if !refused.is_empty() {
            eprintln!("AArch64 snapshot: engine refused system registers {refused:x?}");
        }
        cpu.invalidate_code(None)
    }
}
