//! With the `dlss` feature: puts the NVIDIA library and its licence next to the executable. They come
//! from the SDK the developer downloaded; nothing of it is in this repository.

use std::path::{Path, PathBuf};

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-env-changed=DLSS_SDK");
    if std::env::var_os("CARGO_FEATURE_DLSS").is_none() {
        return;
    }
    let (Some(sdk), Some(out), Ok(profile)) = (std::env::var_os("DLSS_SDK"), std::env::var_os("OUT_DIR"), std::env::var("PROFILE")) else { return };
    // The folder of the executable is the ancestor of OUT_DIR named after the profile.
    let Some(dir) = Path::new(&out).ancestors().find(|p| p.file_name().is_some_and(|n| n == profile.as_str())).map(Path::to_path_buf) else { return };
    let sdk = PathBuf::from(sdk);
    // Ray Reconstruction itself, and the Super Resolution library the SDK checks at start.
    let files = [("lib/Windows_x86_64/rel/nvngx_dlss.dll", "nvngx_dlss.dll"), ("lib/Windows_x86_64/rel/nvngx_dlssd.dll", "nvngx_dlssd.dll"), ("LICENSE.txt", "NVIDIA_DLSS_LICENSE.txt")];
    for (from, to) in files {
        if let Err(e) = std::fs::copy(sdk.join(from), dir.join(to)) {
            println!("cargo:warning={}: {e}", sdk.join(from).display());
        }
    }
}
