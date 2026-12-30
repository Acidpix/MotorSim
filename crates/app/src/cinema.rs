//! Cinematic shots: offline rendering of a camera move over a deterministic run of the
//! simulation started from a copy of the live engine (architecture §34.6).
//!
//! Every frame: the copy is stepped to the instants of the shutter interval, one pose is taken at
//! each, the path tracer renders them as motion blur, and the image is written as a PNG. At real
//! time speed the same steps feed the microphone renderer, so the sound track is the sound of
//! exactly the run that is shown. Slow-motion films are silent: slowing the sound down would be
//! pitch-shifting.

use sim_core::{t, tf};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::Instant;

use render3d::beads::{Beads, by_the_section};
use render3d::cinema::Shot;
use render3d::env::EnvMap;
use render3d::gpu::{EnvTexture, Gpu};
use render3d::scene::EngineScene;
use render3d::{PathTracer, RasterRenderer, TraceSettings};
use sim_audio::engine_model::EngineModel;
use sim_audio::model::{AcousticFrame, FrameRenderer, ModelCommand, SimModel};
use sim_core::engine::EngineConfig;

use crate::host::{self, Listener};
use crate::view2d::ColorBy;
use crate::view3d::{AppPalette, View3dPrefs};

/// State of a render shared with the UI.
#[derive(Debug, Clone, Default)]
pub struct Progress {
    /// Frames written.
    pub frame: usize,
    /// Frames to write.
    pub frames: usize,
    /// What is being done.
    pub stage: String,
    /// Final result: the film or folder, or the error.
    pub done: Option<Result<String, String>>,
    /// Start of the render.
    pub started: Option<Instant>,
}

/// A running render.
pub struct RenderTask {
    /// Shared progress.
    pub progress: Arc<Mutex<Progress>>,
    cancel: Arc<AtomicBool>,
    handle: Option<JoinHandle<()>>,
}

impl RenderTask {
    /// Asks the render to stop after the current image.
    pub fn cancel(&self) {
        self.cancel.store(true, Ordering::Relaxed);
    }

    /// A copy of the progress.
    pub fn progress(&self) -> Progress {
        self.progress.lock().map(|p| p.clone()).unwrap_or_default()
    }
}

impl Drop for RenderTask {
    fn drop(&mut self) {
        self.cancel.store(true, Ordering::Relaxed);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

/// Everything a render needs, copied from the application.
pub struct Inputs {
    /// Camera move and output settings.
    pub shot: Shot,
    /// Look of the 3D view.
    pub prefs: View3dPrefs,
    /// Gas colouring.
    pub color_by: ColorBy,
    /// Walls coloured by temperature.
    pub wall_colors: bool,
    /// Configuration (microphone renderer).
    pub cfg: EngineConfig,
    /// Microphone position.
    pub listener: Listener,
    /// Copy of the live engine.
    pub model: EngineModel,
    /// Device.
    pub gpu: Gpu,
    /// Environment map.
    pub env: EnvMap,
}

/// Starts a render on its own thread.
pub fn start(inputs: Inputs) -> RenderTask {
    let progress = Arc::new(Mutex::new(Progress { started: Some(Instant::now()), stage: t!("preparing").into(), ..Default::default() }));
    let cancel = Arc::new(AtomicBool::new(false));
    let (p, c) = (progress.clone(), cancel.clone());
    let handle = std::thread::Builder::new()
        .name("cinema render".into())
        .spawn(move || {
            let r = run(inputs, &p, &c);
            if let Ok(mut g) = p.lock() {
                g.done = Some(r);
            }
        })
        .ok();
    RenderTask { progress, cancel, handle }
}

fn set_stage(p: &Mutex<Progress>, frame: usize, stage: &str) {
    if let Ok(mut g) = p.lock() {
        g.frame = frame;
        g.stage = stage.to_string();
    }
}

/// Steps `model` until the simulated time `target` (s, from the start of the film), feeding the
/// microphone renderer when there is one.
struct Stepper {
    model: EngineModel,
    frame: AcousticFrame,
    t: f64,
    dt: f64,
    mic: Option<Box<dyn FrameRenderer>>,
    out: Vec<f32>,
    sound: Vec<f32>,
}

impl Stepper {
    fn advance_to(&mut self, target: f64) {
        while self.t + 0.5 * self.dt < target {
            self.model.step(&mut self.frame);
            self.t += self.dt;
            if let Some(m) = &mut self.mic {
                if m.push(&self.frame, &mut self.out) {
                    self.sound.push(self.out.iter().sum());
                }
                while m.pull(&mut self.out) {
                    self.sound.push(self.out.iter().sum());
                }
            }
        }
    }
}

fn run(inp: Inputs, progress: &Mutex<Progress>, cancel: &AtomicBool) -> Result<String, String> {
    let Inputs { mut shot, prefs, color_by, wall_colors, cfg, listener, model, gpu, env } = inp;
    shot.sort();
    let job = shot.job.clone();
    if shot.keys.is_empty() {
        return Err(t!("The shot has no keyframe.").into());
    }
    let folder = if job.folder.is_empty() { std::env::temp_dir().join("pistonforge_film") } else { PathBuf::from(&job.folder) };
    std::fs::create_dir_all(&folder).map_err(|e| format!("{}: {e}", folder.display()))?;
    let n = job.frames(shot.duration());
    if let Ok(mut g) = progress.lock() {
        g.frames = n;
    }
    let geom = model.geometry();
    let scene = EngineScene::with_detail(&geom, render3d::parts::Detail(prefs.detail));
    let lux = prefs.lux(&env.meter());
    let settings = prefs.render_settings(lux, render3d::Stage::new(scene.core_bounds()));
    let backdrop = prefs.backdrop()?.map(|m| EnvTexture::new(&gpu, &m));
    let size = [job.width.clamp(16, 8192), job.height.clamp(16, 8192)];
    let traced = job.spp > 0;
    let mut tracer = None;
    let mut raster = None;
    let mut beads = traced.then(|| Beads::new(&gpu, &scene.flow_paths()));
    if traced {
        let mut t = PathTracer::new(&gpu);
        t.set_meshes(&gpu, &scene.meshes);
        t.set_environment(&gpu, &env);
        if let Some(b) = backdrop {
            t.set_backdrop(b);
        }
        tracer = Some(t);
    } else {
        let mut r = RasterRenderer::new(&gpu);
        r.set_meshes(&gpu, &scene.meshes);
        r.set_flow_paths(&gpu, &scene.flow_paths());
        r.set_environment(EnvTexture::new(&gpu, &env));
        if let Some(b) = backdrop {
            r.set_backdrop(b);
        }
        raster = Some(r);
    }
    let mic: Option<Box<dyn FrameRenderer>> = if job.has_sound() { Some(Box::new(host::renderer(&model, &cfg, listener)?)) } else { None };
    let tracks = mic.as_ref().map(|m| m.track_names().len()).unwrap_or(0);
    let dt = model.dt();
    let mut model = model;
    // Two threads: the live simulation keeps the other cores.
    model.engine.set_threads(2);
    let mut st = Stepper { model, frame: AcousticFrame::default(), t: 0.0, dt, mic, out: vec![0.0; tracks.max(1)], sound: Vec::new() };
    let palette = AppPalette(color_by);
    let speed = job.speed.clamp(1e-5, 1.0) as f64;
    let exposure = job.exposure();
    let slices = if traced { job.motion_samples.clamp(1, render3d::pathtrace::MAX_SLICES as u32) } else { 1 };
    let trace = TraceSettings { render: settings, max_bounces: job.bounces.clamp(1, 32) };

    for f in 0..n {
        if cancel.load(Ordering::Relaxed) {
            return Err(tf!("Render cancelled after {f} images ({}).", folder.display()));
        }
        set_stage(progress, f, "simulation");
        let t_film = f as f32 / job.fps.max(1) as f32;
        if let Some(th) = shot.throttle_at(t_film) {
            st.model.command(&ModelCommand::Throttle(th as f64));
        }
        // Camera at mid-shutter (the camera itself is not blurred) [S].
        let cam = shot.camera_at(t_film + 0.5 * exposure).ok_or(t!("empty shot"))?;
        let mut frames = Vec::with_capacity(slices as usize);
        for s in 0..slices {
            let ts = t_film + exposure * (s as f32 + 0.5) / slices as f32;
            st.advance_to(ts as f64 * speed);
            let mut opts = prefs.scene_options(cam.position, lux, wall_colors);
            opts.spark_persistence = render3d::spark::PERSISTENCE * speed;
            if let Some(c) = shot.cut_at(ts) {
                c.apply(&mut opts.cut);
            }
            frames.push(scene.frame(&st.model.engine.snapshot(), &opts, &palette));
        }
        if let (Some(b), Some(last)) = (&mut beads, frames.last()) {
            // The beads draw their way during the shutter interval; they stand the same in every pose of it.
            let mut shown = last.clone();
            let n = shown.instances.len();
            b.advance(&gpu, &shown);
            b.read(&gpu, &shown);
            let cut = shown.particles.cut;
            b.add_to(&mut shown, scene.bead(), Some((exposure as f64 * speed) as f32), by_the_section(cut));
            for f in &mut frames {
                f.instances.extend_from_slice(&shown.instances[n..]);
            }
        }
        set_stage(progress, f, t!("rendering"));
        let out = if let Some(t) = &mut tracer {
            t.set_frames(&gpu, &frames);
            let mut done = 0;
            while done < job.spp {
                if cancel.load(Ordering::Relaxed) {
                    break;
                }
                let k = (job.spp - done).min(8);
                t.render(&gpu, size, &cam, &trace, k);
                done += k;
            }
            t.output().ok_or(t!("no image"))?
        } else {
            raster.as_mut().unwrap().render(&gpu, size, &cam, &frames[0], &settings)
        };
        out.save_png(&gpu, &folder.join(format!("frame_{f:05}.png")))?;
        st.advance_to((t_film + 1.0 / job.fps.max(1) as f32) as f64 * speed);
        set_stage(progress, f + 1, t!("rendering"));
    }

    let mut audio = None;
    if !st.sound.is_empty() {
        set_stage(progress, n, t!("sound"));
        // One uniform gain to −1 dBFS peak; no other processing.
        let peak = st.sound.iter().fold(0.0f32, |m, &x| m.max(x.abs()));
        let g = if peak > 0.0 { 0.891 / peak } else { 1.0 };
        let samples: Vec<f32> = st.sound.iter().map(|x| x * g).collect();
        let wav = folder.join("sound.wav");
        sim_audio::wav::write_mono_f32(&wav, &samples).map_err(|e| e.to_string())?;
        audio = Some(wav);
    }
    set_stage(progress, n, t!("editing"));
    match mux(&folder, job.fps, audio.as_deref()) {
        Ok(film) => Ok(tf!("Film: {}", film.display())),
        Err(why) => Ok(tf!("PNG images{} in {} ({why}).", if audio.is_some() { t!(" and WAV sound") } else { "" }, folder.display())),
    }
}

/// The ffmpeg command. A macOS application started from the Finder does not get the shell's `PATH`, so
/// the folders of Homebrew (Apple silicon, Intel) and MacPorts are looked at first.
fn ffmpeg_program() -> &'static str {
    let known: &[&'static str] = if cfg!(target_os = "macos") { &["/opt/homebrew/bin/ffmpeg", "/usr/local/bin/ffmpeg", "/opt/local/bin/ffmpeg"] } else { &[] };
    known.iter().copied().find(|p| Path::new(p).is_file()).unwrap_or("ffmpeg")
}

/// Assembles the PNG sequence (and the sound) into an H.264 MP4 with ffmpeg, if it is installed.
fn mux(folder: &Path, fps: u32, audio: Option<&Path>) -> Result<PathBuf, String> {
    let ffmpeg = ffmpeg_program();
    let mut probe = std::process::Command::new(ffmpeg);
    probe.arg("-version");
    no_window(&mut probe);
    if !probe.output().map(|o| o.status.success()).unwrap_or(false) {
        return Err(t!("ffmpeg not found: no MP4").into());
    }
    let film = folder.join("film.mp4");
    let mut cmd = std::process::Command::new(ffmpeg);
    cmd.args(["-y", "-loglevel", "error", "-framerate", &fps.max(1).to_string(), "-i"]).arg(folder.join("frame_%05d.png"));
    if let Some(a) = audio {
        cmd.arg("-i").arg(a).args(["-c:a", "aac", "-b:a", "192k", "-shortest"]);
    }
    cmd.args(["-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18"]).arg(&film);
    no_window(&mut cmd);
    let o = cmd.output().map_err(|e| e.to_string())?;
    if o.status.success() { Ok(film) } else { Err(tf!("ffmpeg: {}", String::from_utf8_lossy(&o.stderr).lines().last().unwrap_or(t!("failure")))) }
}

#[cfg(windows)]
fn no_window(c: &mut std::process::Command) {
    use std::os::windows::process::CommandExt;
    // CREATE_NO_WINDOW: no console flashing up from the GUI.
    c.creation_flags(0x0800_0000);
}

#[cfg(not(windows))]
fn no_window(_: &mut std::process::Command) {}

#[cfg(test)]
mod tests {
    use super::*;
    use render3d::camera::Camera;
    use render3d::cinema::{Key, RenderJob};

    /// A short raster film of the default preset: frames are written, the simulation advances by
    /// exactly the film duration, the sound has 48 kHz × duration samples.
    #[test]
    fn short_film_renders_frames_and_sound() {
        let Ok(gpu) = Gpu::headless() else {
            eprintln!("no GPU adapter, test skipped");
            return;
        };
        let cfg = host::load_config(&host::default_preset()).unwrap();
        let model = host::build_model(&cfg).unwrap();
        let dir = std::env::temp_dir().join(format!("pistonforge_film_test_{}", std::process::id()));
        let cam = Camera::default();
        let shot = Shot {
            keys: vec![Key { t: 0.0, camera: cam, throttle: 0.2, cut: None }, Key { t: 0.1, camera: Camera { position: cam.position * 1.2, ..cam }, throttle: 0.2, cut: None }],
            job: RenderJob { width: 64, height: 36, fps: 30, spp: 0, folder: dir.to_string_lossy().into_owned(), ..RenderJob::default() }, ..Shot::default()
        };
        let inputs = Inputs {
            shot,
            prefs: View3dPrefs::default(),
            color_by: ColorBy::Temperature,
            wall_colors: false,
            cfg,
            listener: Listener::Rider,
            model,
            gpu,
            env: EnvMap::preset(render3d::env::EnvPreset::Studio, 64),
        };
        let p = Mutex::new(Progress::default());
        let r = run(inputs, &p, &AtomicBool::new(false));
        assert!(r.is_ok(), "{r:?}");
        let pngs = std::fs::read_dir(&dir).unwrap().filter(|e| e.as_ref().unwrap().path().extension().is_some_and(|x| x == "png")).count();
        assert_eq!(pngs, 3);
        let wav = hound::WavReader::open(dir.join("sound.wav")).unwrap();
        // 0.1 s of film at 48 kHz, less the renderer's streaming latency.
        let n = wav.len() as i64;
        assert!((n - 4800).abs() < 600, "{n}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn shots_of_older_files_keep_their_even_motion() {
        let old: Shot = serde_json::from_str(r#"{"keys":[],"job":{"fps":25}}"#).unwrap();
        assert!(old.ease == 0.0 && !old.round_ends && old.job.fps == 25);
    }

    /// The lights of the Magic button give nearly the image of the environment they replace.
    /// `MAGIC_LOOK=<prefix>` keeps larger images, and those of the fast view.
    #[test]
    fn magic_lights_stay_close_to_the_film_environment() {
        let Ok(gpu) = Gpu::headless() else {
            eprintln!("no GPU adapter, test skipped");
            return;
        };
        let cfg = host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_carb.toml")).unwrap();
        let model = host::build_model(&cfg).unwrap();
        let scene = EngineScene::new(&model.geometry());
        let snap = model.engine.snapshot();
        let stage = render3d::Stage::new(scene.core_bounds());
        let keep = std::env::var("MAGIC_LOOK").ok();
        let (size, spp) = if keep.is_some() { ([960, 600], 256) } else { ([240, 150], 64) };
        let (mut film, mut magic) = (View3dPrefs::default(), View3dPrefs::default());
        film.film_look();
        magic.magic();
        let mut raster = RasterRenderer::new(&gpu);
        raster.set_meshes(&gpu, &scene.meshes);
        let mut pt = PathTracer::new(&gpu);
        pt.set_meshes(&gpu, &scene.meshes);
        let mut all = Vec::new();
        for (k, yaw) in [0.5f32, 2.1, -0.9].into_iter().enumerate() {
            let mut orbit = render3d::Orbit { yaw, ..Default::default() };
            let (lo, hi) = scene.core_bounds();
            orbit.frame(lo, hi);
            let cam = orbit.camera();
            let mut seen = Vec::new();
            for (name, p) in [("film", &film), ("magic", &magic)] {
                let env = p.environment().0;
                let lux = p.lux(&env.meter());
                let set = p.render_settings(lux, stage);
                let frame = scene.frame(&snap, &p.scene_options(cam.position, lux, false), &AppPalette(ColorBy::Temperature));
                pt.set_environment(&gpu, &env);
                pt.set_frames(&gpu, std::slice::from_ref(&frame));
                let out = pt.render(&gpu, size, &cam, &TraceSettings { render: set, max_bounces: 5 }, spp);
                let px = out.read(&gpu).unwrap();
                if let Some(f) = &keep {
                    out.save_png(&gpu, Path::new(&format!("{f}_{k}_{name}.png"))).unwrap();
                    raster.set_environment(EnvTexture::new(&gpu, &env));
                    raster.render(&gpu, size, &cam, &frame, &set).save_png(&gpu, Path::new(&format!("{f}_{k}_{name}_fast.png"))).unwrap();
                }
                seen.push([0, 1, 2].map(|c| px.iter().skip(c).step_by(4).map(|&v| v as f32).sum::<f32>() / (size[0] * size[1]) as f32));
            }
            println!("view {k}: {seen:?}");
            all.push(seen);
        }
        for seen in all {
            for c in 0..3 {
                assert!((seen[1][c] / seen[0][c] - 1.0).abs() < 0.2, "{seen:?}");
            }
        }
    }

    /// The ready-made film look, path-traced: blue beads of fresh gas on a black background.
    #[test]
    fn traced_film_shows_the_beads() {
        let Ok(gpu) = Gpu::headless() else {
            eprintln!("no GPU adapter, test skipped");
            return;
        };
        let cfg = host::load_config(concat!(env!("CARGO_MANIFEST_DIR"), "/../../presets/single_cylinder_4t_si_carb.toml")).unwrap();
        let mut model = host::build_model(&cfg).unwrap();
        let mut frame = AcousticFrame::default();
        while model.engine.time() < 0.05 {
            model.step(&mut frame);
        }
        let keep = std::env::var("FILM_LOOK").ok();
        let dir = keep.clone().map_or_else(|| std::env::temp_dir().join(format!("pistonforge_look_test_{}", std::process::id())), PathBuf::from);
        let mut prefs = View3dPrefs::default();
        prefs.film_look();
        let env = prefs.environment().0;
        let at = render3d::glam::Vec3::new(0.0, -0.08, 0.22);
        let cam = Camera { position: at + render3d::glam::Vec3::new(1.0, 0.0, 0.1), target: at, focal_mm: 60.0, ..Camera::default() };
        let (width, height, spp) = if keep.is_some() { (1280, 720, 64) } else { (320, 180, 4) };
        let shot = Shot {
            keys: vec![Key { t: 0.0, camera: cam, throttle: 0.7, cut: None }, Key { t: 0.2, camera: cam, throttle: 0.7, cut: None }],
            job: RenderJob { width, height, fps: 30, spp, speed: 0.01, motion_samples: 2, folder: dir.to_string_lossy().into_owned(), ..RenderJob::default() }, ..Shot::default()
        };
        let inputs = Inputs { shot, prefs, color_by: ColorBy::Temperature, wall_colors: false, cfg, listener: Listener::Rider, model, gpu, env };
        let r = run(inputs, &Mutex::new(Progress::default()), &AtomicBool::new(false));
        assert!(r.is_ok(), "{r:?}");
        let last = image::open(dir.join("frame_00005.png")).unwrap().to_rgb8();
        let share = |f: &dyn Fn([u8; 3]) -> bool| last.pixels().filter(|p| f(p.0)).count() as f32 / last.pixels().len() as f32;
        let (blue, black) = (share(&|p| p[2] > 120 && p[2] as i32 > p[0] as i32 + 60), share(&|p| p.iter().all(|&c| c < 12)));
        assert!(blue > 0.02 && black > 0.1, "blue {blue}, black {black}");
        if keep.is_none() {
            let _ = std::fs::remove_dir_all(&dir);
        }
    }
}
