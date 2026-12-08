//! XP5 DMA high-address registers and an explicitly selected OSD transport.
//! The register-level engine is shared in `crate::lz_osd`.
use fujimod_emulator_devices::checkpoint::Checkpoint;
use fujimod_emulator_devices::{Cx, Device};
use fujimod_framebuffer_xp5::emulator_codec as codec;
use fujimod_framebuffer_xp5::native_rle as rle;
use serde_json::Value;
use std::sync::{Arc, Mutex};

pub struct PlaneCodec;
impl fujimod_emulator_devices::lz_osd::OsdCodec for PlaneCodec {
    fn pixel_bytes(&self, width: u32, height: u32) -> Result<usize, String> {
        Ok(codec::Header::new(width, height)?.bytes)
    }
    fn secondary_bytes(&self, _: u32, _: u32) -> usize {
        codec::HEADER_BYTES
    }
    fn encode(
        &self,
        primary: u64,
        width: u32,
        height: u32,
        pixels: &[u8],
    ) -> Result<(Vec<u8>, Vec<u8>), String> {
        Ok((pixels.to_vec(), codec::encode(primary, width, height, pixels)?.to_vec()))
    }
}

/// The XP5 native transport: run-length rows at the primary address and a
/// u16 row-count table at the secondary (`fujimod_framebuffer_xp5::native_rle`).
/// This is the format stock and card OSD painters read and edit.
pub struct NativeRleCodec;
impl fujimod_emulator_devices::lz_osd::OsdCodec for NativeRleCodec {
    fn pixel_bytes(&self, width: u32, height: u32) -> Result<usize, String> {
        Ok(codec::Header::new(width, height)?.bytes)
    }
    fn primary_bytes(&self, width: u32, height: u32) -> Result<usize, String> {
        Ok(rle::extents(width, height)?.0)
    }
    fn secondary_bytes(&self, _: u32, height: u32) -> usize {
        height as usize * 2
    }
    fn encode(
        &self,
        _: u64,
        width: u32,
        height: u32,
        pixels: &[u8],
    ) -> Result<(Vec<u8>, Vec<u8>), String> {
        let (primary, table, _) = rle::encode(width, height, pixels)?;
        Ok((primary, table))
    }
}

/// `FUJIMOD_XP5_OSD_CODEC=private` keeps the emulator-private header
/// transport; the default is the native run-length format.
pub fn selected_codec() -> Box<dyn fujimod_emulator_devices::lz_osd::OsdCodec> {
    match std::env::var("FUJIMOD_XP5_OSD_CODEC").as_deref() {
        Ok("private") => Box::new(PlaneCodec),
        _ => Box::new(NativeRleCodec),
    }
}

pub struct AddressHigh(pub Arc<Mutex<[u32; 2]>>);
impl Device for AddressHigh {
    fn name(&self) -> &'static str {
        "lz-osd-dma-high"
    }
    fn read(&mut self, cx: &mut Cx<'_>, address: u64, n: u8) -> u64 {
        let o = address.wrapping_sub(0xff90e708);
        if n != 4 || !matches!(o, 0 | 4) {
            cx.unmodeled();
            return 0;
        }
        self.0.lock().unwrap()[o as usize / 4] as u64
    }
    fn write(&mut self, cx: &mut Cx<'_>, address: u64, n: u8, v: u64) {
        let o = address.wrapping_sub(0xff90e708);
        if n != 4 || !matches!(o, 0 | 4) {
            cx.unmodeled();
            return;
        }
        if v > 7 {
            cx.fail("DMA high address exceeds 35 bits");
            return;
        }
        self.0.lock().unwrap()[o as usize / 4] = v as u32;
    }
    fn checkpoint(&self) -> Result<Checkpoint, String> {
        Checkpoint::encode(self.name(), &*self.0.lock().unwrap())
    }
    fn validate_checkpoint(&self, saved: &Checkpoint) -> Result<(), String> {
        saved.decode::<[u32; 2]>(self.name()).map(|_| ())
    }
    fn restore_checkpoint(&mut self, saved: &Checkpoint) -> Result<(), String> {
        *self.0.lock().unwrap() = saved.decode(self.name())?;
        Ok(())
    }
    fn save(&self) -> Value {
        serde_json::json!(*self.0.lock().unwrap())
    }
    fn restore(&mut self, s: &Value) -> Result<(), String> {
        let value = serde_json::from_value(s.clone())
            .map_err(|e| format!("invalid OSD DMA address checkpoint: {e}"))?;
        *self.0.lock().unwrap() = value;
        Ok(())
    }
}
