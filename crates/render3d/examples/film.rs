//! Finishes the images of a film (see `look`), several at a time.
//!
//! `cargo run --release -p render3d --example film -- <folder> <out folder> [width] [height]`: every PNG of the folder.
//! The rendered images stay as they are: the finish can be set again without rendering them again.

mod look;

/// Finish of the sections of the web site.
const SECTIONS: look::Look = look::Look { fringe: 0.0036, halation: 0.30, bloom: 0.07, contrast: 1.20, tints: 0.8, saturation: 1.06, vignette: 0.42, grain: 4.2 };

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [from, to] = [0, 1].map(|i| args.get(i).expect("usage: film <folder> <out folder> [width] [height]").clone());
    let number = |i: usize, or: u32| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(or);
    let size = [number(2, 1440), number(3, 810)];
    std::fs::create_dir_all(&to).expect("folder");
    let mut files: Vec<_> = std::fs::read_dir(&from).expect("folder").filter_map(|f| f.ok()).map(|f| f.path()).filter(|p| p.extension().is_some_and(|e| e == "png")).collect();
    files.sort();
    let next = std::sync::atomic::AtomicUsize::new(0);
    // Half of the threads of the machine: a render may be running.
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get().div_ceil(2));
    std::thread::scope(|s| for _ in 0..threads {
        s.spawn(|| while let Some(file) = files.get(next.fetch_add(1, std::sync::atomic::Ordering::Relaxed)) {
            let name = file.file_name().expect("name");
            let seed = file.file_stem().and_then(|n| n.to_str()).and_then(|n| n.parse().ok()).unwrap_or(0);
            SECTIONS.apply(&image::open(file).expect("png").to_rgb8(), size, seed).save(std::path::Path::new(&to).join(name)).expect("png");
        });
    });
    println!("{} images", files.len());
}
