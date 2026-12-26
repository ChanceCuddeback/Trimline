//! Tells the linker about the memory of the chip.

use std::{env, error::Error, fs, path::Path};

fn main() -> Result<(), Box<dyn Error>> {
    let layout = if env::var_os("CARGO_FEATURE_LARGE").is_some() {
        "memory-256k.x"
    } else {
        "memory-128k.x"
    };
    println!("cargo:rerun-if-changed={layout}");
    if env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("none") {
        let folder = env::var("OUT_DIR")?;
        fs::copy(layout, Path::new(&folder).join("memory.x"))?;
        println!("cargo:rustc-link-search={folder}");
        println!("cargo:rustc-link-arg-bins=-Tlink.x");
    }
    Ok(())
}
