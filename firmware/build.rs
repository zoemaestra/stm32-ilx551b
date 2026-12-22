use std::time::{SystemTime, UNIX_EPOCH};

fn main() {
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo:rerun-if-changed=memory.x");

    // bcdDevice, varied per build. Windows caches USB descriptors against
    // VID/PID/bcdDevice/serial: with all of them fixed, it serves the cached set and never
    // re-reads after a descriptor change, so fixes appear to do nothing and stale errors
    // persist. macOS re-reads every time, which is why the two hosts disagreed all through
    // the 2026-12-08 bring-up. Bumping this makes Windows treat each build as a new
    // revision and fetch descriptors again.
    // Opt-in (`--features fresh-id`). Windows caches descriptors against
    // VID/PID/bcdDevice/serial, so a fixed identity can serve a stale set after a
    // descriptor change. Varying it defeats that, but spawns a new device node per flash,
    // so it is a debugging tool rather than the default.
    let id = if std::env::var("CARGO_FEATURE_FRESH_ID").is_ok() {
        SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| (d.as_secs() & 0xffff) as u16)
            .unwrap_or(1)
    } else {
        0x0100
    };
    println!("cargo:rustc-env=EZQC_BCD_DEVICE={id:#06x}");
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src");
}
