use std::{env, path::PathBuf};

fn main() {
    let manifest = PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").unwrap());
    println!("cargo:rerun-if-env-changed=BOOTLOADER_ECU");
    println!(
        "cargo:rustc-check-cfg=cfg(ecu, values(\"bms\", \"vcu\", \"lightning_gen_one\", \"msb_front\", \"msb_back\"))"
    );
    let name = match env::var("BOOTLOADER_ECU") {
        Ok(name) => name.to_ascii_lowercase(),
        Err(env::VarError::NotPresent) => "bms".into(),
        Err(error) => panic!("Invalid BOOTLOADER_ECU: {error}"),
    };
    // Reject ECUs that ecus.json does not list for this MCU.
    can_bootloader_config::generate("stm32h563zi", &name).unwrap_or_else(|error| panic!("{error}"));
    // Reject ECUs in ecus.json without CAN pins set up here.
    assert!(
        matches!(
            name.as_str(),
            "bms" | "vcu" | "lightning_gen_one" | "msb_front" | "msb_back"
        ),
        "No CAN pins for {name}; select bms, vcu, lightning_gen_one, msb_front, or msb_back"
    );
    println!("cargo:rustc-cfg=ecu=\"{name}\"");

    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");
    println!("cargo:rustc-link-search={}", manifest.display());
    println!("cargo:rerun-if-changed=memory.x");
}
