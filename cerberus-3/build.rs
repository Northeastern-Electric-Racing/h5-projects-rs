use std::process::Command;
use std::{env, fs, path::PathBuf};

fn main() {
    // Copy memory.x into OUT_DIR and add it to the linker search path.
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let memory = env::var_os("DEP_BOOT_CONTROL_MEMORY_X")
        .expect("boot-control must provide the application memory layout");
    fs::copy(memory, out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rustc-link-arg-bins=--nmagic");
    println!("cargo:rustc-link-arg-bins=-Tlink.x");
    println!("cargo:rustc-link-arg-bins=-Tdefmt.x");

    // Command returns git hash
    let git_hash = git(&["rev-parse", "HEAD"]).unwrap_or_else(|| "unknown".to_string());

    // Dirty if there is output
    let dirty = git(&["status", "--porcelain", "--untracked-files=no"])
        .map(|s| !s.is_empty())
        .unwrap_or(false);

    // Expose git hash and dirty values at comile time
    println!("cargo:rustc-env=GIT_HASH={}", git_hash);
    println!("cargo:rustc-env=GIT_DIRTY={}", dirty);

    // Rerun when HEAD moves, the index changes (stage/commit), or this crate's sources change.
    // Paths are relative to the crate dir, so resolve the real .git location (repo root).
    if let Some(git_dir) = git(&["rev-parse", "--absolute-git-dir"]) {
        println!("cargo:rerun-if-changed={git_dir}/HEAD");
        println!("cargo:rerun-if-changed={git_dir}/index");
        println!("cargo:rerun-if-changed={git_dir}/packed-refs");
        if let Some(head_ref) = git(&["symbolic-ref", "-q", "HEAD"]) {
            println!("cargo:rerun-if-changed={git_dir}/{head_ref}");
        }
    }
    println!("cargo:rerun-if-changed=src");
}

// Stdin command for automating git commands
fn git(args: &[&str]) -> Option<String> {
    Command::new("git")
        .args(args)
        .output()
        .ok()
        .filter(|o| o.status.success())
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
}
