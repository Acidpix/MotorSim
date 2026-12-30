//! Timeline of the camera shot (architecture §34.6): transport, ruler, keyframes to drag.

use eframe::egui::{self, Align2, Pos2, Rect, Sense, Shape, Stroke, Vec2, pos2};
use egui_phosphor::regular as ic;
use render3d::cinema::{CutKey, EASE, Key, Move, Shot};
use sim_core::{t, tf};
use std::time::Instant;

use crate::App;
use crate::panes::ViewKind;
use crate::theme::{accent, bg, edge, font, line, muted, raised, soft, text};
use crate::ui_kit::{icon_button, num_field};

/// What the mouse holds.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Held {
    Cursor,
    Key(usize),
    /// End of the gentle start, start of the gentle stop.
    EaseIn,
    EaseOut,
}

/// State of the timeline.
#[derive(Debug, Default)]
pub struct Timeline {
    held: Option<Held>,
    /// Seconds shown, kept while something is dragged.
    span: f32,
    /// Plays again from the start.
    pub looped: bool,
}

/// Seconds shown for a shot of `d` seconds: some room to add keys after it.
fn span(d: f32) -> f32 {
    (1.15 * d).max(d + 1.0).max(6.0)
}

/// Seconds between two labels, for `px` points per second.
fn step(px: f32) -> f32 {
    [0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 30.0, 60.0, 300.0].into_iter().find(|s| s * px >= 55.0).unwrap_or(600.0)
}

/// Moves key `i` to the film time `t`, between its neighbours, one image apart at least.
fn move_key(shot: &mut Shot, i: usize, t: f32) {
    let gap = 1.0 / shot.job.fps.max(1) as f32;
    let n = shot.keys.len();
    // The ends set the pace of the whole shot; the others follow it.
    let t = if i == 0 || i + 1 == n { t } else { shot.key_time(t) };
    let lo = if i > 0 { shot.keys[i - 1].t + gap } else { 0.0 };
    let hi = if i + 1 < n { shot.keys[i + 1].t - gap } else { f32::MAX };
    shot.keys[i].t = t.min(hi).max(lo);
}

impl App {
    /// Puts the cursor at `t` and shows that moment in the view.
    pub(crate) fn cinema_goto(&mut self, t: f32) {
        self.cinema_t = t;
        self.cinema_play = None;
        if let (Some(cam), Some(v)) = (self.prefs.shot.camera_at(t), &mut self.view3d) {
            v.set_film_camera(cam, &mut self.prefs.view3d);
        }
        if let Some(c) = self.prefs.shot.cut_at(t) {
            c.apply(&mut self.prefs.view3d.cut);
        }
    }

    /// Key under the cursor.
    pub(crate) fn key_at_cursor(&self) -> Option<usize> {
        let s = &self.prefs.shot;
        let half = 0.5 / s.job.fps.max(1) as f32;
        s.keys.iter().position(|k| (s.film_time(k.t) - self.cinema_t).abs() <= half)
    }

    fn cinema_select(&mut self, i: usize) {
        let s = &self.prefs.shot;
        let at = s.film_time(s.keys[i].t);
        self.cinema_goto(at);
        self.cinema_key = Some(i);
    }

    /// Key of the film camera at the cursor: a new one, or the one already there changed.
    pub(crate) fn key_the_view(&mut self) {
        let Some(camera) = self.view3d.as_ref().map(|v| v.film_camera(&self.prefs.view3d)) else { return };
        let v = &self.prefs.view3d;
        let cut = v.section.is_cut().then(|| CutKey::of(&v.cut));
        if let Some(i) = self.key_at_cursor() {
            let k = &mut self.prefs.shot.keys[i];
            (k.camera, k.cut) = (camera, cut);
            self.cinema_key = Some(i);
            return;
        }
        let t = self.cinema_t;
        let shot = &mut self.prefs.shot;
        if shot.keys.is_empty() {
            (shot.ease, shot.round_ends) = (EASE, false);
        }
        // Inside the shot the throttle keeps its course.
        let inside = shot.keys.len() > 1 && t < shot.duration();
        let throttle = if inside { shot.throttle_at(t) } else { None }.unwrap_or(self.throttle as f32);
        let key = Key { t: shot.key_time(t), camera, throttle, cut };
        let i = shot.keys.partition_point(|k| k.t <= key.t);
        shot.keys.insert(i, key);
        self.cinema_key = Some(i);
    }

    /// The film camera was moved away from where the shot has it at the cursor.
    pub(crate) fn camera_moved(&self) -> bool {
        let (Some(v), Some(s)) = (&self.view3d, self.prefs.shot.camera_at(self.cinema_t)) else { return false };
        let c = v.film_camera(&self.prefs.view3d);
        let far = 1e-3 * s.position.distance(s.target).max(0.01);
        self.cinema_play.is_none() && (c.position.distance(s.position) > far || c.target.distance(s.target) > far || (c.focal_mm - s.focal_mm).abs() > 0.05)
    }

    pub(crate) fn delete_key(&mut self, i: usize) {
        if i < self.prefs.shot.keys.len() {
            self.prefs.shot.keys.remove(i);
        }
        self.cinema_key = None;
    }

    pub(crate) fn pane_timeline(&mut self, ui: &mut egui::Ui) {
        let before = self.prefs.shot.clone();
        if self.cinema_key.is_some_and(|i| i >= before.keys.len()) {
            self.cinema_key = None;
        }
        self.transport(ui);
        ui.add_space(4.0);
        self.tracks(ui);
        if self.prefs.shot != before {
            self.prefs_dragged = true;
        }
        if !ui.input(|i| i.pointer.primary_down()) && std::mem::take(&mut self.prefs_dragged) {
            let _ = self.prefs.save();
        }
    }

    /// Playback, keys, ready-made moves.
    fn transport(&mut self, ui: &mut egui::Ui) {
        let ready = self.view3d.is_some();
        let dur = self.prefs.shot.duration();
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing = egui::vec2(4.0, 2.0);
            if icon_button(ui, ic::SKIP_BACK, t!("Back to the start"), false).clicked() {
                self.cinema_goto(0.0);
            }
            let playing = self.cinema_play.is_some();
            let can = self.prefs.shot.keys.len() >= 2 && ready;
            ui.add_enabled_ui(can, |ui| {
                if icon_button(ui, if playing { ic::PAUSE } else { ic::PLAY }, if playing { t!("Pause") } else { t!("Play the shot in the 3D view") }, playing).clicked() {
                    if playing {
                        self.cinema_goto(self.cinema_t);
                    } else {
                        let t0 = if self.cinema_t >= dur { 0.0 } else { self.cinema_t };
                        self.cinema_play = Some((Instant::now(), t0));
                        self.view_kind = ViewKind::Scene3d;
                    }
                }
            });
            if icon_button(ui, ic::REPEAT, t!("Loop"), self.timeline.looped).clicked() {
                self.timeline.looped = !self.timeline.looped;
            }
            ui.label(egui::RichText::new(format!("{:.2} / {dur:.2} s", self.cinema_t)).font(crate::theme::mono(13.0)));
            ui.add_space(8.0);
            let on = self.key_at_cursor().is_some();
            let label = if on { tf!("{} Update the keyframe", ic::DIAMOND) } else { tf!("{} Add a keyframe", ic::DIAMOND) };
            let hint = if on { t!("Puts the current view in the keyframe under the cursor") } else { t!("Records the current view at the cursor") };
            if ui.add_enabled(ready && !playing, egui::Button::new(egui::RichText::new(label).color(bg())).fill(text())).on_hover_text(hint).clicked() {
                self.key_the_view();
            }
            if let Some(i) = self.cinema_key
                && icon_button(ui, ic::TRASH, t!("Delete the selected keyframe"), false).clicked()
            {
                self.delete_key(i);
            }
            ui.add_space(8.0);
            let cam = self.view3d.as_ref().map(|v| v.film_camera(&self.prefs.view3d));
            for (m, icon, label, tip) in [
                (Move::Orbit, ic::ARROWS_CLOCKWISE, t!("Orbit"), t!("One turn around the engine from the current view")),
                (Move::PushIn, ic::ARROWS_IN, t!("Push in"), t!("From the current view towards the target")),
                (Move::Slide, ic::ARROWS_HORIZONTAL, t!("Sideways travel"), t!("Along the engine, across the current view")),
            ] {
                if ui.add_enabled(cam.is_some(), egui::Button::new(format!("{icon} {label}"))).on_hover_text(tip).clicked()
                    && let Some(camera) = cam
                {
                    let v = &self.prefs.view3d;
                    let start = Key { t: 0.0, camera, throttle: self.throttle as f32, cut: v.section.is_cut().then(|| CutKey::of(&v.cut)) };
                    let shot = &mut self.prefs.shot;
                    self.cinema_undo = Some(shot.clone());
                    shot.set_move(m, start, if dur > 0.0 { dur } else { 6.0 });
                    (self.cinema_t, self.cinema_key) = (0.0, None);
                    self.cinema_play = Some((Instant::now(), 0.0));
                    self.view_kind = ViewKind::Scene3d;
                }
            }
            if self.cinema_undo.is_some() && icon_button(ui, ic::ARROW_COUNTER_CLOCKWISE, t!("Back to the shot before the ready-made move"), false).clicked()
                && let Some(s) = self.cinema_undo.take()
            {
                self.prefs.shot = s;
                (self.cinema_play, self.cinema_key) = (None, None);
            }
            if dur > 0.0 {
                ui.add_space(8.0);
                ui.label(egui::RichText::new(t!("Duration")).color(muted()));
                let mut d = dur;
                if ui.add(num_field(&mut d).range(0.2..=3600.0).speed(0.05).max_decimals(2).suffix(" s")).on_hover_text(t!("Of the whole shot: the keyframes keep their proportions")).changed() {
                    self.prefs.shot.set_duration(d);
                    self.cinema_t *= d / dur;
                }
            }
        });
    }

    /// Ruler, bar of the shot, keyframes and cursor.
    fn tracks(&mut self, ui: &mut egui::Ui) {
        let size = Vec2::new(ui.available_width(), ui.available_height().max(56.0));
        let (area, resp) = ui.allocate_exact_size(size, Sense::click_and_drag());
        let dur = self.prefs.shot.duration();
        if self.timeline.held.is_none() {
            self.timeline.span = span(dur);
        }
        let seconds = self.timeline.span.max(0.1);
        let (x0, x1) = (area.min.x + 10.0, area.max.x - 10.0);
        let px = (x1 - x0) / seconds;
        let x = |t: f32| x0 + t * px;
        let ruler = area.min.y + 18.0;
        let bar = Rect::from_min_max(pos2(x0, ruler + 6.0), pos2(x1, (ruler + 50.0).min(area.max.y - 2.0)));
        let mid = bar.center().y;
        let fps = self.prefs.shot.job.fps.max(1) as f32;
        let at = |p: Pos2| ((((p.x - x0) / px).clamp(0.0, seconds)) * fps).round() / fps;
        let places: Vec<f32> = self.prefs.shot.keys.iter().map(|k| self.prefs.shot.film_time(k.t)).collect();
        let (first, last) = (places.first().copied().unwrap_or(0.0), dur);
        let ease = self.prefs.shot.ease.clamp(0.0, 0.5) * (last - first);
        let grips = (places.len() > 1).then(|| [pos2(x(first + ease), bar.min.y), pos2(x(last - ease), bar.min.y)]);

        // What is under the mouse: a key, an end of the gentle parts, or the time.
        let hit = |p: Pos2| {
            let key = places.iter().enumerate().map(|(i, &t)| (i, (x(t) - p.x).abs())).filter(|k| k.1 < 9.0).min_by(|a, b| a.1.total_cmp(&b.1));
            let grip = |k: usize| grips.is_some_and(|g| g[k].distance(p) < 8.0);
            match key {
                Some((i, _)) if p.y > bar.min.y + 7.0 => Held::Key(i),
                _ if grip(0) => Held::EaseIn,
                _ if grip(1) => Held::EaseOut,
                Some((i, _)) if p.y > ruler => Held::Key(i),
                _ => Held::Cursor,
            }
        };
        let (down, pos) = ui.input(|i| (i.pointer.primary_down(), i.pointer.interact_pos()));
        let over = resp.hover_pos().map(hit);
        if !down {
            self.timeline.held = None;
        } else if self.timeline.held.is_none() && resp.is_pointer_button_down_on() && let Some(p) = pos {
            let h = hit(p);
            self.timeline.held = Some(h);
            match h {
                Held::Key(i) => self.cinema_select(i),
                Held::Cursor => self.cinema_key = None,
                _ => {}
            }
        }
        if let (Some(h), Some(p)) = (self.timeline.held, pos) {
            match h {
                Held::Cursor => {
                    self.cinema_goto(at(p));
                    self.cinema_key = self.key_at_cursor();
                }
                // A plain click only selects.
                Held::Key(i) if resp.dragged() => {
                    move_key(&mut self.prefs.shot, i, at(p));
                    self.cinema_t = self.prefs.shot.film_time(self.prefs.shot.keys[i].t);
                }
                Held::Key(_) => {}
                Held::EaseIn | Held::EaseOut => {
                    let away = if h == Held::EaseIn { p.x - x(first) } else { x(last) - p.x };
                    self.prefs.shot.ease = (away / ((last - first) * px).max(1.0)).clamp(0.0, 0.5);
                }
            }
        }
        match self.timeline.held.or(over) {
            Some(Held::Key(_)) => ui.ctx().set_cursor_icon(egui::CursorIcon::Grab),
            Some(Held::EaseIn | Held::EaseOut) => ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal),
            _ => {}
        }
        if resp.secondary_clicked()
            && let Some(Held::Key(i)) = over
        {
            self.cinema_select(i);
        }
        if resp.hovered() && !ui.ctx().egui_wants_keyboard_input() && ui.input(|i| i.key_pressed(egui::Key::Delete))
            && let Some(i) = self.cinema_key
        {
            self.delete_key(i);
        }
        if self.cinema_key.is_some() {
            resp.context_menu(|ui| {
                let Some(i) = self.cinema_key else { return };
                if ui.button(tf!("{} Replace by the current view", ic::CAMERA_ROTATE)).clicked() {
                    self.key_the_view();
                    ui.close();
                }
                if ui.button(tf!("{} Delete", ic::TRASH)).clicked() {
                    self.delete_key(i);
                    ui.close();
                }
            });
        }
        if let Some(h @ (Held::EaseIn | Held::EaseOut)) = over
            && self.timeline.held.is_none()
        {
            resp.clone().on_hover_text(if h == Held::EaseIn { t!("Gentle start: drag to lengthen it") } else { t!("Gentle stop: drag to lengthen it") });
        }

        // Drawing, with the changes made above.
        let shot = &self.prefs.shot;
        let p = ui.painter_at(area.expand(2.0));
        p.rect_filled(bar, 6.0, raised());
        let s = step(px);
        for k in 0..=(seconds / s) as usize {
            let t = k as f32 * s;
            p.line_segment([pos2(x(t), ruler - 4.0), pos2(x(t), bar.max.y)], Stroke::new(1.0_f32, line()));
            let align = if k == 0 { Align2::LEFT_CENTER } else { Align2::CENTER_CENTER };
            p.text(pos2(if k == 0 { x0 - 4.0 } else { x(t) }, area.min.y + 7.0), align, if s < 1.0 { format!("{t:.1} s") } else { format!("{t:.0} s") }, font(10.5), muted());
        }
        let places: Vec<f32> = shot.keys.iter().map(|k| shot.film_time(k.t)).collect();
        if let (Some(&a), Some(&b)) = (places.first(), places.last())
            && places.len() > 1
        {
            // The bar rises with the speed of the camera, and falls with it.
            let e = shot.ease.clamp(0.0, 0.5) * (b - a);
            let low = bar.max.y - 3.0;
            let top = bar.min.y;
            p.add(Shape::convex_polygon(vec![pos2(x(a), low), pos2(x(a + e), top), pos2(x(b - e), top), pos2(x(b), low)], edge(), Stroke::NONE));
            for q in [pos2(x(a + e), top), pos2(x(b - e), top)] {
                p.circle(q, 4.0, bg(), Stroke::new(1.5_f32, soft()));
            }
        }
        if places.is_empty() {
            p.text(bar.center(), Align2::CENTER_CENTER, t!("Frame the engine in the view and add a keyframe. Move the cursor, change the view, add another."), font(12.0), muted());
        }
        for (i, &t) in places.iter().enumerate() {
            let (c, r) = (pos2(x(t), mid), if over == Some(Held::Key(i)) { 8.5 } else { 7.0 });
            let on = self.cinema_key == Some(i);
            let fill = if on { accent() } else { text() };
            p.add(Shape::convex_polygon(vec![c - Vec2::Y * r, c + Vec2::X * r, c + Vec2::Y * r, c - Vec2::X * r], fill, Stroke::new(1.5_f32, bg())));
        }
        let c = x(self.cinema_t.min(seconds));
        p.line_segment([pos2(c, area.min.y + 12.0), pos2(c, bar.max.y)], Stroke::new(1.5_f32, accent()));
        p.add(Shape::convex_polygon(vec![pos2(c - 5.0, area.min.y + 11.0), pos2(c + 5.0, area.min.y + 11.0), pos2(c, ruler + 1.0)], accent(), Stroke::NONE));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn shot(times: &[f32]) -> Shot {
        let k = Key { t: 0.0, camera: Default::default(), throttle: 0.0, cut: None };
        Shot { keys: times.iter().map(|&t| Key { t, ..k }).collect(), ease: 0.3, ..Default::default() }
    }

    /// A key dragged to a film time is reached at that time, gentle start included, and never passes another.
    #[test]
    fn a_dragged_key_goes_where_the_mouse_is() {
        let mut s = shot(&[0.0, 2.0, 4.0, 6.0]);
        move_key(&mut s, 1, 1.0);
        assert!((s.film_time(s.keys[1].t) - 1.0).abs() < 1e-4);
        move_key(&mut s, 1, 5.9);
        assert!(s.keys[1].t < s.keys[2].t);
        move_key(&mut s, 3, 9.0);
        assert_eq!(s.duration(), 9.0);
        move_key(&mut s, 3, 0.0);
        assert!(s.keys.windows(2).all(|w| w[0].t < w[1].t));
        move_key(&mut s, 0, -3.0);
        assert_eq!(s.keys[0].t, 0.0);
    }

    /// With the mouse: a key selected then dragged, the cursor dragged, the gentle start lengthened.
    #[test]
    fn the_mouse_sets_the_shot() {
        let mut app = App::new(crate::host::load_config(&crate::host::default_preset()).unwrap(), false);
        app.prefs.shot = shot(&[0.0, 3.0, 6.0]);
        app.prefs.shot.job.fps = 30;
        let ctx = egui::Context::default();
        let size = egui::vec2(720.0, 100.0);
        let mut time = 0.0;
        // Only the tracks: the whole pane saves the preferences of the user running the tests.
        let mut frame = |app: &mut App, events: Vec<egui::Event>| {
            time += 0.05;
            let input = egui::RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, size)), time: Some(time), events, ..Default::default() };
            let mut area = Rect::NOTHING;
            let mut out = ctx.run_ui(input, |ui| {
                area = ui.available_rect_before_wrap();
                app.tracks(ui);
            });
            out.textures_delta.clear();
            area
        };
        let area = frame(&mut app, vec![]);
        frame(&mut app, vec![]);
        let x = |t: f32| area.min.x + 10.0 + t / span(6.0) * (area.width() - 20.0);
        let press = |pos, pressed| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        let mut drag = |app: &mut App, a: Pos2, b: Pos2| {
            frame(app, vec![egui::Event::PointerMoved(a)]);
            frame(app, vec![press(a, true)]);
            for k in 1..=4 {
                frame(app, vec![egui::Event::PointerMoved(a + (b - a) * (k as f32 / 4.0))]);
            }
            frame(app, vec![press(b, false)]);
            frame(app, vec![]);
        };
        let y = area.min.y + 45.0;
        let film = |app: &App, i: usize| app.prefs.shot.film_time(app.prefs.shot.keys[i].t);
        // A click selects without moving.
        drag(&mut app, pos2(x(3.0), y), pos2(x(3.0), y));
        assert_eq!(app.cinema_key, Some(1));
        assert!((film(&app, 1) - 3.0).abs() < 1e-3 && (app.cinema_t - 3.0).abs() < 1e-3);
        drag(&mut app, pos2(x(3.0), y), pos2(x(2.0), y));
        assert!((film(&app, 1) - 2.0).abs() < 0.05, "{}", film(&app, 1));
        assert_eq!((app.prefs.shot.keys.len(), app.prefs.shot.duration()), (3, 6.0));
        // The cursor, on the ruler: no key moves.
        let keys = app.prefs.shot.keys.clone();
        drag(&mut app, pos2(x(1.0), area.min.y + 5.0), pos2(x(4.0), area.min.y + 5.0));
        assert!((app.cinema_t - 4.0).abs() < 0.05 && app.prefs.shot.keys == keys && app.cinema_key.is_none());
        let top = area.min.y + 24.0;
        drag(&mut app, pos2(x(0.3 * 6.0), top), pos2(x(0.1 * 6.0), top));
        assert!((app.prefs.shot.ease - 0.1).abs() < 0.01 && app.prefs.shot.keys == keys, "{}", app.prefs.shot.ease);
    }

    #[test]
    fn the_ruler_stays_readable_and_leaves_room() {
        for d in [0.0, 2.0, 30.0, 600.0] {
            let w = span(d);
            assert!(w > d && step(900.0 / w) * 900.0 / w >= 55.0);
        }
    }
}
