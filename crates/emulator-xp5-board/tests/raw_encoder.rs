use fujimod_catalog_resolution::ResolvedConfiguration;
use fujimod_emulator_xp5_board::boot::{RunMemory, RunRam, device_windows};

#[test]
fn xp5_raw_encoder_replaces_the_completion_only_stub() {
    let resolved = ResolvedConfiguration::bundled("xt50-132").unwrap();
    let memory = RunMemory::new([RunRam {
        base: 0,
        size: 0x6800_0000,
        dram: true,
    }])
    .unwrap();
    let windows = device_windows(&resolved, &memory).unwrap();
    let encoder = windows.iter().find(|w| w.base == 0xffd1_2000).unwrap();
    assert_eq!(encoder.kind, "xp5-raw-encoder");
    assert_eq!(encoder.size, 0x1000);
    assert_eq!(encoder.options["irq"].as_integer(), Some(209));
    assert_eq!(
        encoder.options["completion_ticks"].as_integer(),
        Some(200000)
    );
    // Generic register overrides would hide the encoder's busy/reset readback.
    assert!(!encoder.options.contains_key("registers"));
    assert!(!encoder.options.contains_key("retain_words"));
}
