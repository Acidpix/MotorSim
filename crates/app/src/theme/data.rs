//! Colours that carry values or draw parts: they do not change with the colours of the interface. The drawings of
//! the engine keep their dark ground under every set of colours.

use eframe::egui::Color32;

const fn c(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

/// Colour of a stored sRGB triplet.
pub const fn rgb(v: [u8; 3]) -> Color32 {
    c(v[0], v[1], v[2])
}

// Plain tones.
/// Marks and writing over pictures and colour maps.
pub const MARK: Color32 = Color32::WHITE;
/// Outlines and empty pictures.
pub const BLACK: Color32 = Color32::BLACK;
/// A picture shown as it is.
pub const UNTINTED: Color32 = Color32::WHITE;
pub const UNKNOWN: Color32 = Color32::GRAY;
pub const CHART_WRITING: Color32 = Color32::from_gray(225);
pub const SHADE_LIGHT: Color32 = Color32::from_black_alpha(90);
pub const SHADE: Color32 = Color32::from_black_alpha(160);
pub const SHADE_STRONG: Color32 = Color32::from_black_alpha(190);

// The meanings of the web site: cold, hot, fuel.
/// Intake and fresh side.
pub const INTAKE: Color32 = c(63, 140, 255);
/// Exhaust and hot side.
pub const EXHAUST: Color32 = c(255, 74, 34);
/// Petrol and its spray.
pub const PETROL: Color32 = c(255, 207, 46);

// Curves, told apart by their colour alone.
pub const SERIES_BLUE: Color32 = c(63, 140, 255);
pub const SERIES_RED: Color32 = c(255, 74, 34);
pub const SERIES_GREEN: Color32 = c(92, 190, 122);
pub const SERIES_ORANGE: Color32 = c(255, 138, 61);
pub const SERIES_PURPLE: Color32 = c(170, 120, 220);
pub const SERIES_VIOLET: Color32 = c(190, 120, 255);

/// Energy balance: brake work, friction, walls, exhaust.
pub const ENERGY: [Color32; 4] = [SERIES_GREEN, PETROL, SERIES_RED, SERIES_BLUE];

/// Cylinder strip: burning, and not.
pub const BURNING: Color32 = c(255, 140, 30);
pub const CHARGE: Color32 = c(110, 170, 230);

// Engine drawings.
pub const CANVAS: Color32 = c(11, 11, 12);
pub const CASTING: Color32 = c(120, 124, 136);
pub const CASTING_EDGE: Color32 = c(172, 176, 190);
pub const HOLLOW: Color32 = c(38, 40, 46);
pub const BRASS: Color32 = c(214, 168, 80);
pub const CHROME: Color32 = c(196, 198, 208);
pub const RUBBER: Color32 = c(34, 34, 38);
pub const DARK_PART: Color32 = c(30, 30, 34);
pub const PLUG_BODY: Color32 = c(20, 20, 22);
pub const VALVE_RIM: Color32 = c(20, 20, 24);
pub const PLUG_PORCELAIN: Color32 = c(235, 235, 225);
pub const ELECTRODE: Color32 = c(230, 230, 230);
pub const PLUG_MARK: Color32 = c(220, 220, 210);
pub const SPARK: Color32 = c(255, 240, 90);
pub const LINER: Color32 = c(110, 112, 122);
pub const HEAD_METAL: Color32 = c(95, 98, 108);
pub const HEAD_FACE: Color32 = c(130, 133, 145);
pub const PISTON: Color32 = c(170, 172, 182);
pub const PISTON_EDGE: Color32 = c(205, 207, 216);
pub const PISTON_GROOVE: Color32 = c(40, 40, 46);
pub const CRANK: Color32 = c(112, 116, 128);
pub const CRANK_EDGE: Color32 = c(160, 164, 176);
pub const CRANK_PATH: Color32 = c(60, 62, 70);
pub const CRANK_BOSS: Color32 = c(150, 154, 166);
pub const ROD: Color32 = c(186, 188, 198);
pub const ROD_EDGE: Color32 = c(90, 92, 102);
pub const ROD_WEB: Color32 = c(150, 152, 162);
pub const ROD_LINE: Color32 = c(70, 72, 80);
pub const BOLT: Color32 = c(120, 122, 132);
pub const PIN: Color32 = c(220, 200, 90);
pub const PIN_EDGE: Color32 = c(120, 105, 40);
pub const WRIST_PIN: Color32 = c(225, 225, 232);
pub const WRIST_EDGE: Color32 = c(110, 110, 118);
pub const SPRING: Color32 = c(150, 154, 165);
pub const INTAKE_PORT: Color32 = c(40, 65, 100);
pub const EXHAUST_PORT: Color32 = c(95, 50, 45);
pub const PORT_WALL: Color32 = c(128, 132, 142);
pub const INTAKE_VALVE: Color32 = c(70, 120, 220);
pub const INTAKE_VALVE_OPEN: Color32 = c(140, 190, 255);
pub const EXHAUST_VALVE: Color32 = c(210, 70, 60);
pub const EXHAUST_VALVE_OPEN: Color32 = c(255, 150, 120);
pub const INTAKE_SEAT: Color32 = c(36, 60, 130);
pub const EXHAUST_SEAT: Color32 = c(120, 40, 36);
pub const BORE: Color32 = c(58, 60, 68);
pub const FLAME_EDGE: Color32 = c(255, 230, 150);
pub const FLAME_RIM: Color32 = c(255, 235, 160);
pub const INJECTION: Color32 = c(255, 190, 60);

// Timing wheel.
pub const WHEEL_RIM: Color32 = c(90, 90, 100);
pub const WHEEL_INTAKE: Color32 = INTAKE;
pub const WHEEL_EXHAUST: Color32 = EXHAUST;
pub const OVERLAP: Color32 = c(250, 210, 60);
pub const WHEEL_LABEL: Color32 = c(170, 170, 180);
pub const WHEEL_TITLE: Color32 = c(240, 240, 240);
pub const WHEEL_ANGLE: Color32 = c(190, 190, 200);

// Duct drawing.
pub const DUCT_EDGE: Color32 = c(128, 132, 142);
pub const DUCT_NAME: Color32 = c(165, 168, 178);
pub const DUCT_EMPTY: Color32 = c(70, 70, 76);
pub const DUCT_SHELL: Color32 = c(60, 62, 68);
pub const DUCT_PART: Color32 = c(48, 51, 58);
pub const DUCT_ROD: Color32 = c(200, 200, 210);
pub const FILTER_PLEAT: Color32 = c(220, 205, 160);
pub const DUCT_CYLINDER: Color32 = c(58, 61, 70);
pub const DUCT_PISTON: Color32 = c(180, 182, 192);
pub const PRESSURE_TRACE: Color32 = c(240, 240, 120);

// Writing over the engine views.
pub const VIEW_WRITING: Color32 = c(235, 235, 235);
pub const VIEW_FIGURES: Color32 = c(165, 172, 188);
pub const VIEW_WAITING: Color32 = Color32::from_gray(170);
/// Handle of the section plane in the 3D view, under the pointer and not.
pub const HANDLE: Color32 = c(255, 190, 70);
pub const HANDLE_IDLE: Color32 = Color32::from_rgba_unmultiplied_const(255, 190, 70, 170);

// Scales of values: (value, colour) stops.
/// Gas temperature, K.
pub const TEMPERATURE: [(f64, [u8; 3]); 6] = [(250.0, [30, 50, 200]), (500.0, [30, 170, 220]), (900.0, [60, 200, 90]), (1400.0, [240, 210, 40]), (2000.0, [240, 100, 30]), (2800.0, [255, 250, 190])];
/// Pressure, on a log scale from 0 to 1.
pub const PRESSURE: [(f64, [u8; 3]); 5] = [(0.0, [40, 30, 110]), (0.25, [40, 130, 200]), (0.5, [70, 200, 120]), (0.75, [250, 220, 60]), (1.0, [230, 50, 40])];
/// Pressure about one atmosphere, from −1 to 1.
pub const PRESSURE_DIVERGING: [(f64, [u8; 3]); 5] = [(-1.0, [20, 50, 220]), (-0.4, [90, 150, 240]), (0.0, [225, 225, 225]), (0.4, [245, 140, 90]), (1.0, [200, 20, 20])];
/// Wall temperature, K, ends included.
pub const WALLS: [(f64, [u8; 3]); 5] = [(293.15, [50, 80, 200]), (450.0, [60, 170, 170]), (600.0, [100, 200, 90]), (850.0, [240, 200, 50]), (1173.15, [230, 50, 40])];
/// Gas composition: fresh air, fuel vapour, burned gas.
pub const FRESH_GAS: Color32 = c(140, 195, 235);
pub const FUEL_VAPOUR: Color32 = c(240, 200, 60);
pub const BURNED_GAS: Color32 = c(200, 60, 45);
