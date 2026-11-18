//! Cortex-M4 core registers, stack banks, masks and FP registers. Local
//! addition for file snapshots of the X-T5 bring-up board. The system control
//! space (NVIC, SCB, SysTick) is board state and is not part of this record.
use super::*;
use arm::Register as R;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct State {
    registers: [u32; 16],
    xpsr: u32,
    msp: u32,
    psp: u32,
    control: u32,
    masks: [u32; 3],
    fpscr: Option<u32>,
    d: Vec<[u8; 8]>,
}
const MASKS: [R; 3] = [R::Primask, R::Basepri, R::Faultmask];
fn get(cpu: &Core, register: R) -> Result<u32, String> {
    let mut bytes = [0; 4];
    cpu.read_register(Register::Arm32(register), &mut bytes)?;
    Ok(u32::from_le_bytes(bytes))
}
fn put(cpu: &Core, register: R, value: u32) -> Result<(), String> {
    cpu.write_register(Register::Arm32(register), &value.to_le_bytes())
}
impl State {
    pub(super) fn capture(cpu: &Core, _context: &Context) -> Result<Self, String> {
        let mut d = Vec::new();
        for index in 0..16 {
            let mut bytes = [0; 8];
            if cpu
                .read_register(Register::Arm32(R::D(index)), &mut bytes)
                .is_err()
            {
                d.clear();
                break;
            }
            d.push(bytes);
        }
        Ok(Self {
            registers: array((0..16).map(|i| get(cpu, R::R(i))))?,
            xpsr: get(cpu, R::Xpsr)?,
            msp: get(cpu, R::Msp)?,
            psp: get(cpu, R::Psp)?,
            control: get(cpu, R::Control)?,
            masks: array(MASKS.map(|r| get(cpu, r)))?,
            fpscr: get(cpu, R::Fpscr).ok(),
            d,
        })
    }
    pub(super) fn validate(&self, cpu: &Core) -> Result<(), String> {
        if cpu.model != Model::CortexM4 {
            return Err("CPU snapshot requires the Cortex-M4 model".into());
        }
        Ok(())
    }
    pub(super) fn install(&self, cpu: &Core) -> Result<(), String> {
        self.validate(cpu)?;
        put(cpu, R::Control, self.control)?;
        put(cpu, R::Msp, self.msp)?;
        put(cpu, R::Psp, self.psp)?;
        for (index, &value) in self.registers[..15].iter().enumerate() {
            put(cpu, R::R(index as u8), value)?;
        }
        if let Some(fpscr) = self.fpscr {
            put(cpu, R::Fpscr, fpscr)?;
        }
        for (index, value) in self.d.iter().enumerate() {
            cpu.write_register(Register::Arm32(R::D(index as u8)), value)?;
        }
        for (register, &value) in MASKS.into_iter().zip(&self.masks) {
            put(cpu, register, value)?;
        }
        put(cpu, R::Xpsr, self.xpsr)?;
        put(cpu, R::R(15), self.registers[15] | 1)?;
        cpu.invalidate_code(None)
    }
}
