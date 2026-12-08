use super::*;
use fujimod_emulator_devices::test_host::recording::RecordingHost;

const BASE: u64 = 0x420000;
const RAM: u64 = 0x1_2340_0000;
const OUTPUT: usize = 65536;
const WIDTH: usize = 774; // One full strip and a partial strip.
const HEIGHT: usize = 12;
const STRIDE: usize = 784;

fn write(
    device: &mut RawEncoder,
    host: &mut RecordingHost,
    offset: u64,
    value: u32,
) -> Option<String> {
    let mut cx = Cx::new(host, 0, 0, 0);
    device.write(&mut cx, BASE + offset, 4, u64::from(value));
    cx.take_refusal()
}
fn set(device: &mut RawEncoder, host: &mut RecordingHost, offset: u64, value: u32) {
    assert_eq!(write(device, host, offset, value), None);
}
fn read(device: &mut RawEncoder, host: &mut RecordingHost, offset: u64) -> u32 {
    let mut cx = Cx::new(host, 0, 0, 0);
    let value = device.read(&mut cx, BASE + offset, 4) as u32;
    assert_eq!(cx.refusal(), None);
    value
}
fn advance(device: &mut RawEncoder, host: &mut RecordingHost, now: u64) -> Option<String> {
    host.now = now;
    let mut cx = Cx::new(host, 0, 0, 0);
    device.advance(&mut cx);
    cx.take_refusal()
}
fn fixture(seed: usize) -> (RawEncoder, RecordingHost, Vec<u16>) {
    let mut device = RawEncoder::new(BASE, 37, 20).unwrap();
    let mut host = RecordingHost {
        ram: vec![0xa5; 200000],
        ram_base: RAM,
        ..Default::default()
    };
    let samples: Vec<_> = (0..WIDTH * HEIGHT)
        .map(|i| ((i * 97 + i / WIDTH * 123 + seed) & 16383) as u16)
        .collect();
    for (i, &sample) in samples.iter().enumerate() {
        let offset = (i / WIDTH * STRIDE + i % WIDTH) * 2;
        host.ram[offset..offset + 2].copy_from_slice(&(sample << 2).to_le_bytes());
    }
    set(&mut device, &mut host, 8, u32::MAX);
    set(&mut device, &mut host, 0x100, 1);
    assert_eq!(advance(&mut device, &mut host, 20), None);
    assert_eq!(read(&mut device, &mut host, 4), INIT_DONE);
    set(&mut device, &mut host, 4, INIT_DONE);
    // Initialization request may be cleared after the completion IRQ.
    set(&mut device, &mut host, 0x100, 0);
    // The per-job soft reset preserves the completed initialization.
    set(&mut device, &mut host, 0, 0x100);
    for (offset, value) in [
        (0x80, 0x111),
        (0x84, STRIDE as u32),
        (0x88, (HEIGHT as u32) << 16 | 1536),
        (0x8c, 1 << 16 | 1),
        (0x90, (HEIGHT as u32) << 16 | WIDTH as u32),
        (0x9c, 100000),
        (0x104, 0x10001),
        (0x140, (RAM + OUTPUT as u64) as u32),
        (0x144, (RAM >> 32) as u32),
        (0x148, RAM as u32),
        (0x14c, (RAM >> 32) as u32),
    ] {
        set(&mut device, &mut host, offset, value);
    }
    (device, host, samples)
}
fn decoded(device: &mut RawEncoder, host: &mut RecordingHost) -> Vec<u16> {
    let size = read(device, host, 0xa4) as usize;
    assert!(size > 16 && size < 100000);
    let mut samples = vec![0; WIDTH * HEIGHT];
    let header =
        fujimod_raw_codec::decode(&host.ram[OUTPUT..OUTPUT + size], &CFA, &mut samples).unwrap();
    assert_eq!(header.width, WIDTH);
    assert_eq!(header.height, HEIGHT);
    assert!(host.ram[OUTPUT + size..].iter().all(|&b| b == 0xa5));
    samples
}

#[test]
fn init_and_encode_have_distinct_deadlines_status_and_masked_irqs() {
    let mut device = RawEncoder::new(BASE, 37, 20).unwrap();
    let mut host = RecordingHost::default();
    set(&mut device, &mut host, 8, !INIT_DONE);
    set(&mut device, &mut host, 0x100, 1);
    assert_eq!(device.next_deadline(0), Some(20));
    assert_eq!(advance(&mut device, &mut host, 19), None);
    assert_eq!(read(&mut device, &mut host, 4), 0);
    assert_eq!(advance(&mut device, &mut host, 20), None);
    assert_eq!(read(&mut device, &mut host, 4), INIT_DONE);
    assert_eq!(read(&mut device, &mut host, 0xa4), 0);
    assert_eq!(host.irqs, [(37, true)]);
    set(&mut device, &mut host, 4, INIT_DONE);
    assert_eq!(host.irqs, [(37, true), (37, false)]);

    let (mut device, mut host, samples) = fixture(71);
    let original = host.ram.clone();
    set(&mut device, &mut host, 0, 1);
    assert_eq!(advance(&mut device, &mut host, 39), None);
    for _ in 0..8 {
        assert_eq!(read(&mut device, &mut host, 0xa4), 0);
        let _ = device.save();
    }
    assert_eq!(host.ram, original);
    assert_eq!(advance(&mut device, &mut host, 40), None);
    assert_eq!(decoded(&mut device, &mut host), samples);
    assert_eq!(host.ram[..OUTPUT], original[..OUTPUT]);
    assert_eq!(read(&mut device, &mut host, 4), ENCODE_DONE);
    assert!(host.irqs.is_empty());
    set(&mut device, &mut host, 8, !ENCODE_DONE);
    assert_eq!(host.irqs, [(37, true)]);
    set(&mut device, &mut host, 4, ENCODE_DONE);
    assert_eq!(host.irqs, [(37, true), (37, false)]);
    let state = device.save();
    assert_eq!(advance(&mut device, &mut host, 100), None);
    assert_eq!(device.save(), state);
}

#[test]
fn pending_checkpoint_and_latched_addresses_produce_same_output() {
    let (mut device, mut host, samples) = fixture(456);
    set(&mut device, &mut host, 0, 1);
    set(&mut device, &mut host, 0x148, 0); // Register changes cannot move the active DMA.
    let state = device.save();
    let mut restored = RawEncoder::new(BASE, 37, 20).unwrap();
    restored.restore(&state).unwrap();
    let mut other_host = RecordingHost {
        ram: host.ram.clone(),
        ram_base: RAM,
        now: host.now,
        ..Default::default()
    };
    assert_eq!(advance(&mut device, &mut host, 40), None);
    assert_eq!(advance(&mut restored, &mut other_host, 40), None);
    assert_eq!(host.ram, other_host.ram);
    assert_eq!(host.irqs, other_host.irqs);
    assert_eq!(device.save(), restored.save());
    assert_eq!(decoded(&mut device, &mut host), samples);
}

#[test]
fn busy_start_refuses_and_reset_cancels_dma_and_irq() {
    let (mut device, mut host, _) = fixture(7);
    set(&mut device, &mut host, 0, 1);
    let before = device.save();
    assert!(
        write(&mut device, &mut host, 0, 1)
            .unwrap()
            .contains("busy")
    );
    assert_eq!(device.save(), before);
    assert!(
        write(&mut device, &mut host, 0x100, 1)
            .unwrap()
            .contains("busy")
    );
    let ram = host.ram.clone();
    set(&mut device, &mut host, 0, 0x100);
    assert_eq!(read(&mut device, &mut host, 0), 0);
    assert_eq!(device.next_deadline(20), None);
    assert_eq!(advance(&mut device, &mut host, 100), None);
    assert_eq!(host.ram, ram);
    assert_eq!(read(&mut device, &mut host, 4), 0);
    assert_eq!(read(&mut device, &mut host, 0xa4), 0);
    // Soft reset aborts this job, but the next job needs no new initialization.
    set(&mut device, &mut host, 0, 1);
    assert_eq!(advance(&mut device, &mut host, 120), None);
    assert_eq!(read(&mut device, &mut host, 4), ENCODE_DONE);
}

#[test]
fn repeated_jobs_write_new_data_without_stale_completion() {
    let (mut device, mut host, first) = fixture(7);
    set(&mut device, &mut host, 0, 1);
    assert_eq!(advance(&mut device, &mut host, 40), None);
    assert_eq!(decoded(&mut device, &mut host), first);
    let (_, second_host, second) = fixture(111);
    host.ram.copy_from_slice(&second_host.ram);
    set(&mut device, &mut host, 4, ENCODE_DONE);
    set(&mut device, &mut host, 0, 1);
    assert_eq!(read(&mut device, &mut host, 4), 0);
    assert_eq!(read(&mut device, &mut host, 0xa4), 0);
    assert_eq!(advance(&mut device, &mut host, 60), None);
    assert_eq!(decoded(&mut device, &mut host), second);
    assert_ne!(first, second);
}

#[test]
fn unsupported_modes_and_invalid_geometry_never_start() {
    for (offset, value) in [
        (0x80, 0x11),
        (0x80, 0x112),
        (0x80, 0x101),
        (0x94, 1),
        (0xa0, 1),
        (0x104, 0),
        (0x84, 10),
        (0x88, 0),
        (0x8c, 0),
        (0x90, 0),
        (0x148, 1),
        (0x14c, 8),
        (0x140, RAM as u32),
    ] {
        let (mut device, mut host, _) = fixture(0);
        set(&mut device, &mut host, offset, value);
        let ram = host.ram.clone();
        assert!(
            write(&mut device, &mut host, 0, 1).is_some(),
            "offset {offset:x}"
        );
        assert_eq!(device.next_deadline(20), None);
        assert_eq!(host.ram, ram);
        assert_eq!(read(&mut device, &mut host, 4), 0);
    }
}

#[test]
fn insufficient_output_and_unmapped_dma_do_not_report_success() {
    for (offset, value) in [
        (0x9c, 16),
        (0x148, (RAM - 16) as u32),
        (0x140, (RAM + 300000) as u32),
    ] {
        let (mut device, mut host, _) = fixture(0);
        set(&mut device, &mut host, offset, value);
        set(&mut device, &mut host, 0, 1);
        let ram = host.ram.clone();
        assert!(advance(&mut device, &mut host, 40).is_some());
        assert_eq!(host.ram, ram);
        assert_eq!(read(&mut device, &mut host, 4), 0);
        assert_eq!(read(&mut device, &mut host, 0xa4), 0);
        assert!(host.irqs.is_empty());
    }
}

#[test]
fn power_on_and_cancelled_initialization_are_not_ready() {
    let mut device = RawEncoder::new(BASE, 37, 20).unwrap();
    let mut host = RecordingHost::default();
    assert!(
        write(&mut device, &mut host, 0, 1)
            .unwrap()
            .contains("initialized")
    );
    set(&mut device, &mut host, 0x100, 1);
    set(&mut device, &mut host, 0, 0x100);
    assert_eq!(advance(&mut device, &mut host, 100), None);
    assert!(!device.state.initialized);
    assert_eq!(read(&mut device, &mut host, 4), 0);
}
