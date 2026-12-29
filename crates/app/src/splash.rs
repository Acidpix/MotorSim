//! Start-up screen (architecture §34.17): the film of `render3d/examples/intro.rs` over black while
//! the 3D model is built, a loading bar, then a fade to the home page. The film always plays whole.

use eframe::egui::{self, Rect, Sense, pos2, vec2};
use std::sync::mpsc::{Receiver, sync_channel};

use crate::theme;

/// Frame count, the byte length of each frame, then the JPEG images.
static FILM: &[u8] = include_bytes!("../assets/intro/intro.bin");
const FPS: f32 = 30.0;
/// Room kept above and below the film, the lower one for the bar and the name, points.
const MARGIN: f32 = 56.0;
/// Fade to the interface, s.
const FADE: f32 = 0.6;
/// A load that has not ended this long after the film is given up: the views finish it themselves.
const PATIENCE: f32 = 20.0;

/// The JPEG images of a film file.
fn images(film: &[u8]) -> Vec<&[u8]> {
    let word = |at: usize| film.get(at..at + 4).map_or(0, |b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
    let n = word(0);
    let mut at = 4 + 4 * n;
    (0..n)
        .map_while(|i| {
            let len = word(4 + 4 * i);
            let image = film.get(at..at + len);
            at += len;
            image
        })
        .collect()
}

/// Where the screen is in its course.
#[derive(Debug, Default)]
struct Timeline {
    frames: usize,
    shown: usize,
    /// Time waiting for the next image, s.
    due: f32,
    /// Time since the film ended, s.
    waited: f32,
    /// Fill of the bar, 0..1.
    bar: f32,
    /// Time since the fade began, s.
    fading: Option<f32>,
}

impl Timeline {
    /// Is it time for the next image? Never two at once: a hitch delays the film, it does not cut it.
    fn wants_image(&mut self, dt: f32) -> bool {
        self.due = (self.due + dt).min(1.5 / FPS);
        self.shown < self.frames && self.due >= 1.0 / FPS
    }

    fn image_shown(&mut self) {
        self.due -= 1.0 / FPS;
        self.shown += 1;
    }

    /// Advances with the share of the loading done. Returns whether the screen is over.
    fn step(&mut self, dt: f32, loaded: f32) -> bool {
        let film = if self.frames == 0 { 1.0 } else { self.shown as f32 / self.frames as f32 };
        if self.shown >= self.frames {
            self.waited += dt;
        }
        let loaded = if self.waited > PATIENCE { 1.0 } else { loaded };
        // The bar follows whichever of the two is behind, and never goes back.
        self.bar = self.bar.max(film.min(loaded));
        match &mut self.fading {
            Some(t) => *t += dt,
            None if self.shown >= self.frames && loaded >= 1.0 => self.fading = Some(0.0),
            None => {}
        }
        self.fading.is_some_and(|t| t >= FADE)
    }

    fn opacity(&self) -> f32 {
        1.0 - (self.fading.unwrap_or(0.0) / FADE).clamp(0.0, 1.0)
    }
}

/// The start-up screen, while it lasts.
pub struct Splash {
    decoded: Receiver<egui::ColorImage>,
    texture: Option<egui::TextureHandle>,
    timeline: Timeline,
}

impl Splash {
    pub fn new() -> Splash {
        let film = images(FILM);
        let frames = film.len();
        // Decoded a few images ahead: the whole film would take a gigabyte.
        let (tx, decoded) = sync_channel(6);
        let _ = std::thread::Builder::new().name("intro".into()).spawn(move || {
            let mut last = egui::ColorImage::filled([1, 1], crate::theme::data::BLACK);
            for jpeg in film {
                if let Ok(i) = image::load_from_memory_with_format(jpeg, image::ImageFormat::Jpeg) {
                    let i = i.into_rgb8();
                    last = egui::ColorImage::from_rgb([i.width() as usize, i.height() as usize], i.as_raw());
                }
                // A damaged image repeats the previous one, so that the count holds.
                if tx.send(last.clone()).is_err() {
                    return;
                }
            }
        });
        Splash { decoded, texture: None, timeline: Timeline { frames, ..Timeline::default() } }
    }

    /// The interface below is coming into view and answers again.
    pub fn leaving(&self) -> bool {
        self.timeline.fading.is_some()
    }

    /// Draws the screen over everything, `loaded` being the share of the loading done. Returns
    /// whether it is over.
    pub fn show(&mut self, ctx: &egui::Context, loaded: f32) -> bool {
        let dt = ctx.input(|i| i.unstable_dt).min(0.1);
        if self.timeline.wants_image(dt) {
            match self.decoded.try_recv() {
                Ok(image) => {
                    match &mut self.texture {
                        Some(t) => t.set(image, egui::TextureOptions::LINEAR),
                        None => self.texture = Some(ctx.load_texture("intro", image, egui::TextureOptions::LINEAR)),
                    }
                    self.timeline.image_shown();
                }
                // The decoder is gone: end the film where it is.
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.timeline.frames = self.timeline.shown,
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }
        let over = self.timeline.step(dt, loaded);
        let opacity = self.timeline.opacity();
        let screen = ctx.content_rect();
        egui::Area::new(egui::Id::unique("splash")).order(egui::Order::Foreground).fixed_pos(screen.min).show(ctx, |ui| {
            // Takes the pointer from the interface below while the screen is opaque.
            if opacity >= 1.0 {
                ui.allocate_rect(screen, Sense::click_and_drag());
            }
            let p = ui.painter().with_clip_rect(screen);
            p.rect_filled(screen, 0.0, crate::theme::data::BLACK.gamma_multiply(opacity));
            if let Some(t) = &self.texture {
                // Centred, clear of the bar: the film fades to black on every side, and a narrow
                // window crops its empty sides.
                let size = t.resolution_vec2() * ((screen.height() - 2.0 * MARGIN) / t.resolution_vec2().y);
                p.image(t.id(), Rect::from_center_size(screen.center(), size), Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), crate::theme::data::UNTINTED.gamma_multiply(opacity));
            }
            let width = (0.3 * screen.width()).max(200.0);
            let track = Rect::from_min_size(pos2(screen.center().x - 0.5 * width, screen.max.y - 40.0), vec2(width, 3.0));
            p.rect_filled(track, 1.5, theme::edge().gamma_multiply(opacity));
            p.rect_filled(Rect::from_min_size(track.min, vec2(width * self.timeline.bar, track.height())), 1.5, theme::accent().gamma_multiply(opacity));
            // Mark and wordmark as at the head of the web site. The version is that of the package: it follows each
            // release by itself.
            let name = p.layout_job(theme::kicker("PistonForge", 13.0, theme::data::MARK.gamma_multiply(opacity)));
            let version = p.layout_no_wrap(concat!("v", env!("CARGO_PKG_VERSION")).into(), theme::font(theme::SMALL), theme::data::VIEW_WAITING.gamma_multiply(opacity));
            const MARK_H: f32 = 17.0;
            let mark_w = MARK_H * 240.0 / 147.0;
            let line = mark_w + 12.0 + name.size().x + 10.0 + version.size().x;
            let (x, y) = (screen.center().x - 0.5 * line, track.max.y + 20.0);
            crate::ui_kit::logo(&p, pos2(x, y), MARK_H, theme::data::MARK.gamma_multiply(opacity));
            let mut x = x + mark_w + 12.0;
            for g in [name, version] {
                let w = g.size().x;
                p.galley(pos2(x, y - 0.5 * g.size().y), g, theme::data::MARK);
                x += w + 10.0;
            }
        });
        ctx.request_repaint();
        over
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Plays at 60 interface images a second with a loading done after `load` seconds. Returns the
    /// time the screen lasted.
    fn run(frames: usize, load: f32) -> (f32, Timeline) {
        let mut line = Timeline { frames, ..Default::default() };
        let dt = 1.0 / 60.0;
        for k in 1..10_000 {
            let t = k as f32 * dt;
            if line.wants_image(dt) {
                line.image_shown();
            }
            let bar = line.bar;
            let over = line.step(dt, if t >= load { 1.0 } else { 0.5 * t / load });
            assert!(line.bar >= bar);
            assert!(line.fading.is_none() || (line.shown == line.frames && line.bar >= 1.0));
            if over {
                return (t, line);
            }
        }
        panic!("never over");
    }

    #[test]
    fn the_film_plays_whole_and_waits_for_the_loading() {
        // Loading done at once: the five seconds of the film, then the fade.
        let (t, line) = run(150, 0.1);
        assert!((t - 5.0 - FADE).abs() < 0.1 && line.shown == 150, "{t}");
        // Slow loading: the last image stays.
        let (t, _) = run(150, 8.0);
        assert!((t - 8.0 - FADE).abs() < 0.1, "{t}");
        // A loading that never ends does not hold the screen for ever.
        let (t, _) = run(30, f32::INFINITY);
        assert!(t > PATIENCE && t < PATIENCE + 2.0, "{t}");
    }

    #[test]
    fn a_hitch_does_not_skip_images() {
        let mut line = Timeline { frames: 10, ..Default::default() };
        assert!(line.wants_image(3.0));
        line.image_shown();
        assert!(!line.wants_image(0.0));
        assert_eq!(line.shown, 1);
    }

    #[test]
    fn the_film_is_read() {
        let film = images(FILM);
        assert_eq!(film.len(), 210);
        assert!(film.iter().all(|j| j.starts_with(&[0xff, 0xd8]) && j.ends_with(&[0xff, 0xd9])));
    }
}
