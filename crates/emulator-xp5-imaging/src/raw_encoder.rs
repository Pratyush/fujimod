//! XP5 lossless RAW encoder. Only 14-bit X-Trans, contiguous whole frames
//! are modeled. The image DMA uses left-aligned samples in 16-bit containers.
//! Configuration and addresses latch at START; DMA and the byte count become
//! visible at the declared completion tick, before its interrupt. Reads and
//! snapshots never perform work. The delay is a model input, not measured timing.
//!
//! +00: reset bit 8 / encode bit 0; +04: W1C status; +08: interrupt mask
//! (one masks); +80: lossless bit 8, X-Trans bit 4, depth 1 for 14 bits;
//! +84: stride in samples; +88: height/rounded width; +8c: group/strip last
//! indices; +90: height/width; +94: input offsets (zero only); +98: lossy
//! quality; +9c: output capacity; +a0: unsupported extra mode; +a4: byte count;
//! +100: initialize; +104: DMA modes (0x10001); +140/144: output address;
//! +148/14c: input address (35 bits). Initialization completes with status bit
//! 16, encoding with bit 0. Lossy modes and unknown configurations refuse.
use fujimod_emulator_devices::{Cx, Device};
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;

const INIT_DONE: u32 = 1 << 16;
const ENCODE_DONE: u32 = 1;
const ADDRESS_LIMIT: u64 = 1 << 35;
const CFA: [[u8; 6]; 6] = [
    [1, 1, 0, 1, 1, 2],
    [1, 1, 2, 1, 1, 0],
    [2, 0, 1, 0, 2, 1],
    [1, 1, 2, 1, 1, 0],
    [1, 1, 0, 1, 1, 2],
    [0, 2, 1, 2, 0, 1],
];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Image {
    width: usize,
    height: usize,
    stride: usize,
    source: u64,
    output: u64,
    capacity: usize,
}

impl Image {
    fn check(&self) -> Result<(), String> {
        let valid = self.width >= 768
            && self.width <= 768 * 16
            && self.width.is_multiple_of(6)
            && self.height >= 6
            && self.height <= 0x4002
            && self.height.is_multiple_of(6)
            && self.stride >= self.width
            && self.stride <= 65535
            && self.width * self.height <= 100_000_000
            && self.source & 15 == 0
            && self.output & 15 == 0
            && (self
                .source
                .saturating_add((self.stride * self.height * 2) as u64)
                <= self.output
                || self.output.saturating_add(self.capacity as u64) <= self.source)
            && self.capacity > 0
            && self.capacity <= 256 * 1024 * 1024
            && self
                .source
                .checked_add((self.stride * self.height * 2) as u64)
                .is_some_and(|end| end <= ADDRESS_LIMIT)
            && self
                .output
                .checked_add(self.capacity as u64)
                .is_some_and(|end| end <= ADDRESS_LIMIT);
        if valid {
            Ok(())
        } else {
            Err("RAW encoder geometry or DMA bounds unsupported".into())
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
enum Work {
    Initialize,
    Encode(Image),
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Pending {
    due: u64,
    work: Work,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct State {
    words: BTreeMap<u64, u32>,
    pending: Option<Pending>,
    status: u32,
    bytes: u32,
    initialized: bool,
    line: bool,
}

pub struct RawEncoder {
    base: u64,
    irq: u32,
    completion_ticks: u64,
    state: State,
}

impl RawEncoder {
    pub fn new(base: u64, irq: u32, completion_ticks: u64) -> Result<Self, String> {
        if base.checked_add(0x1000).is_none() || completion_ticks == 0 {
            return Err("invalid RAW encoder window or completion delay".into());
        }
        Ok(Self {
            base,
            irq,
            completion_ticks,
            state: State::default(),
        })
    }
    fn word(&self, offset: u64) -> u32 {
        self.state.words.get(&offset).copied().unwrap_or(0)
    }
    fn writable(offset: u64) -> bool {
        matches!(
            offset,
            0 | 8
                | 0x80
                | 0x84
                | 0x88
                | 0x8c
                | 0x90
                | 0x94
                | 0x98
                | 0x9c
                | 0xa0
                | 0x100
                | 0x104
                | 0x140
                | 0x144
                | 0x148
                | 0x14c
        )
    }
    fn offset(&self, address: u64, size: u8) -> Option<u64> {
        address
            .checked_sub(self.base)
            .filter(|o| size == 4 && o & 3 == 0 && *o < 0x1000)
    }
    fn image(&self) -> Result<Image, String> {
        if self.word(0x80) != 0x111
            || self.word(0x94) != 0
            || self.word(0xa0) != 0
            || self.word(0x104) != 0x10001
            || !self.state.initialized
        {
            return Err(
                "RAW encoder requires initialized 14-bit lossless X-Trans with zero input offsets"
                    .into(),
            );
        }
        let width = (self.word(0x90) & 0xffff) as usize;
        let height = (self.word(0x90) >> 16) as usize;
        let image = Image {
            width,
            height,
            stride: self.word(0x84) as usize,
            source: u64::from(self.word(0x148)) | (u64::from(self.word(0x14c)) << 32),
            output: u64::from(self.word(0x140)) | (u64::from(self.word(0x144)) << 32),
            capacity: self.word(0x9c) as usize,
        };
        image.check()?;
        if self.word(0x88) != (((height as u32) << 16) | (width.div_ceil(768) * 768) as u32)
            || self.word(0x8c)
                != ((((height / 6 - 1) as u32) << 16) | (width.div_ceil(768) - 1) as u32)
        {
            return Err("RAW encoder strip geometry disagrees with the image dimensions".into());
        }
        Ok(image)
    }
    fn update_irq(&mut self, cx: &mut Cx<'_>) {
        let line = self.state.status & !self.word(8) != 0;
        if line != self.state.line {
            self.state.line = line;
            cx.set_irq(self.irq, line);
        }
    }
    fn start(&mut self, cx: &mut Cx<'_>, work: Work) {
        let Some(due) = cx.now().checked_add(self.completion_ticks) else {
            return cx.fail("RAW encoder deadline overflow");
        };
        self.state.pending = Some(Pending { due, work });
    }
    fn encode(cx: &mut Cx<'_>, image: &Image) -> Result<u32, String> {
        let mut plane = Vec::with_capacity(image.width * image.height);
        let mut row = vec![0u8; image.width * 2];
        for y in 0..image.height {
            cx.ram_read(image.source + (y * image.stride * 2) as u64, &mut row)?;
            plane.extend(
                row.as_chunks::<2>()
                    .0
                    .iter()
                    .map(|b| u16::from_le_bytes([b[0], b[1]]) >> 2),
            );
        }
        let stream = fujimod_raw_codec::encode(&plane, image.width, image.height, 768, &CFA, 14)
            .map_err(|e| e.to_string())?;
        if stream.len() > image.capacity {
            return Err(
                "RAW encoder output exceeds programmed capacity; partial output is not modeled"
                    .into(),
            );
        }
        cx.ram_write(image.output, &stream)?;
        Ok(stream.len() as u32)
    }
    fn check(&self, state: &State) -> Result<(), String> {
        if !state.words.keys().all(|&o| Self::writable(o))
            || state.status & !(INIT_DONE | ENCODE_DONE) != 0
            || state.line != (state.status & !state.words.get(&8).copied().unwrap_or(0) != 0)
        {
            return Err("invalid RAW encoder checkpoint".into());
        }
        if let Some(Pending {
            work: Work::Encode(image),
            ..
        }) = &state.pending
        {
            image.check()?;
        }
        Ok(())
    }
}

impl Device for RawEncoder {
    fn name(&self) -> &'static str {
        "xp5-raw-encoder"
    }
    fn read(&mut self, cx: &mut Cx<'_>, address: u64, size: u8) -> u64 {
        let Some(offset) = self.offset(address, size) else {
            cx.unmodeled();
            return 0;
        };
        u64::from(match offset {
            4 => self.state.status,
            0xa4 => self.state.bytes,
            0xc | 0x10 => 0, // No error or partial-progress result is modeled.
            o if Self::writable(o) => self.word(o),
            _ => {
                cx.unmodeled();
                0
            }
        })
    }
    fn write(&mut self, cx: &mut Cx<'_>, address: u64, size: u8, value: u64) {
        let (Some(offset), Ok(value)) = (self.offset(address, size), u32::try_from(value)) else {
            return cx.unmodeled();
        };
        if offset == 4 {
            self.state.status &= !value;
        } else if offset == 0 && value == 0x100 {
            self.state.pending = None;
            self.state.status = 0;
            self.state.bytes = 0;
            self.state.initialized = false;
            self.state.words.insert(0, 0);
            self.state.words.insert(0x100, 0);
        } else if offset == 0 && value == 1 || offset == 0x100 && value == 1 {
            if self.state.pending.is_some() {
                return cx.unsupported("RAW encoder start while busy");
            }
            let work = if offset == 0x100 {
                Work::Initialize
            } else {
                match self.image() {
                    Ok(image) => Work::Encode(image),
                    Err(e) => return cx.unsupported(e),
                }
            };
            self.state.words.insert(offset, value);
            self.state.bytes = 0;
            self.start(cx, work);
        } else if Self::writable(offset) {
            if offset == 0 && value != 0 || offset == 0x100 && value != 0 {
                return cx.unsupported("unsupported RAW encoder control command");
            }
            self.state.words.insert(offset, value);
        } else {
            return cx.unmodeled();
        }
        self.update_irq(cx);
    }
    fn next_deadline(&self, _now: u64) -> Option<u64> {
        self.state.pending.as_ref().map(|p| p.due)
    }
    fn advance(&mut self, cx: &mut Cx<'_>) {
        if !self
            .next_deadline(cx.now())
            .is_some_and(|due| due <= cx.now())
        {
            return;
        }
        let pending = self.state.pending.take().expect("checked deadline");
        match pending.work {
            Work::Initialize => {
                self.state.initialized = true;
                self.state.status |= INIT_DONE;
            }
            Work::Encode(image) => match Self::encode(cx, &image) {
                Ok(bytes) => {
                    self.state.bytes = bytes;
                    self.state.status |= ENCODE_DONE;
                    self.state.words.insert(0, 0);
                }
                Err(e) => {
                    cx.fail(e);
                    return;
                }
            },
        }
        self.update_irq(cx);
    }
    fn save(&self) -> Value {
        serde_json::to_value(&self.state).expect("RAW encoder state")
    }
    fn restore(&mut self, value: &Value) -> Result<(), String> {
        let state = serde_json::from_value(value.clone()).map_err(|e| e.to_string())?;
        self.check(&state)?;
        self.state = state;
        Ok(())
    }
    fujimod_emulator_devices::checkpoint_state!(state: State, Self::check);
}

#[cfg(test)]
#[path = "raw_encoder_tests.rs"]
mod tests;
