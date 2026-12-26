// The translations are compiled in: build again when they change.
fn main() {
    println!("cargo:rerun-if-changed=../../locales");
}
