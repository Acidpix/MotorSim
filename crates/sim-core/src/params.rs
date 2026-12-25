//! Parameter registry (architecture §9).
//!
//! Each adjustable parameter declares its unit, bounds, tooltip, group and how a change is applied.
//! The UI is generated from this registry. Values are SI; `display_scale` converts to the displayed
//! unit (`display = si · scale + offset`).
//!
//! - [`registry`] lists the parameters of an engine configuration (fixed ones plus one entry per pipe
//!   and volume of its duct system);
//! - [`get`] / [`set`] read and write a parameter in an [`EngineConfig`] (`set` re-derives what depends
//!   on it, e.g. the slider-crank for the bore, the head layout for valve counts);
//! - [`apply_hot`] applies a [`ApplyKind::Hot`] parameter to a running engine without rebuilding it.

use crate::{t, tf};
use crate::engine::config::{Arrangement, EngineConfig};
use crate::engine::{conversion, firing};
use crate::engine::Engine;
use crate::kinematics::SliderCrank;
use crate::units::{Angle, Length};
use std::f64::consts::TAU;

/// How a parameter change takes effect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApplyKind {
    /// At the next time step, on the running engine ([`apply_hot`]).
    Hot,
    /// Requires rebuilding the engine from the modified configuration (audio cross-fade).
    Rebuild,
}

/// Metadata of one adjustable parameter.
#[derive(Debug, Clone, PartialEq)]
pub struct ParamSpec {
    /// Identifier (dotted path, same as the preset key where one exists).
    pub id: String,
    /// Group of the UI: a stable key, shown through [`group_label`].
    pub group: &'static str,
    /// Short label, in the current language.
    pub label: String,
    /// Display unit.
    pub unit: &'static str,
    /// Display value = SI value × `display_scale` + `display_offset`.
    pub display_scale: f64,
    /// See `display_scale`.
    pub display_offset: f64,
    /// Minimum, SI.
    pub min: f64,
    /// Maximum, SI.
    pub max: f64,
    /// Integer-valued parameter (counts).
    pub integer: bool,
    /// Names of the values of a choice, in the current language: value `min + i` for the i-th (empty: a number).
    pub choices: Vec<&'static str>,
    /// Tooltip, in the current language.
    pub tooltip: String,
    /// How a change is applied.
    pub apply: ApplyKind,
}

impl ParamSpec {
    /// Clamps a value to the bounds (and rounds integer parameters).
    pub fn clamp(&self, v: f64) -> f64 {
        let v = v.clamp(self.min, self.max);
        if self.integer { v.round() } else { v }
    }

    /// SI → display.
    pub fn to_display(&self, si: f64) -> f64 {
        si * self.display_scale + self.display_offset
    }

    /// Display → SI.
    pub fn from_display(&self, d: f64) -> f64 {
        (d - self.display_offset) / self.display_scale
    }
}

/// Text shown for a group.
pub fn group_label(group: &str) -> &str {
    if crate::lang::Lang::current() == crate::lang::Lang::Fr {
        return group;
    }
    match group {
        "Architecture" => "Layout",
        "Carburant" => "Fuel",
        "Allumage" => "Ignition",
        "Démarreur" => "Starter",
        "Géométrie" => "Geometry",
        "Distribution" => "Valve gear",
        "Inertie" => "Inertia",
        "Thermique" => "Thermal",
        "Conduits" => "Ducts",
        "Deux temps" => "Two-stroke",
        "Calculateur" => "Control unit",
        // Simulation, Turbo, Diesel.
        other => other,
    }
}

const RPM: f64 = 60.0 / TAU;
const DEG: f64 = 180.0 / std::f64::consts::PI;

#[allow(clippy::too_many_arguments)]
fn p(id: &str, group: &'static str, label: &str, unit: &'static str, scale: f64, min: f64, max: f64, apply: ApplyKind, tooltip: &str) -> ParamSpec {
    ParamSpec {
        id: id.into(),
        group,
        label: label.into(),
        unit,
        display_scale: scale,
        display_offset: 0.0,
        min,
        max,
        integer: false,
        choices: Vec::new(),
        tooltip: tooltip.into(),
        apply,
    }
}

fn count(id: &str, group: &'static str, label: &str, min: f64, max: f64, tooltip: &str) -> ParamSpec {
    ParamSpec { integer: true, ..p(id, group, label, "", 1.0, min, max, ApplyKind::Rebuild, tooltip) }
}

/// One of several named values.
fn choice(id: &str, group: &'static str, label: &str, choices: &[&'static str], tooltip: &str) -> ParamSpec {
    ParamSpec { choices: choices.to_vec(), ..count(id, group, label, 0.0, (choices.len() - 1) as f64, tooltip) }
}

/// Fuel names in the order of [`crate::thermo::mixture::FuelSpec::KEYS`], in the current language.
fn fuel_names() -> [&'static str; 6] {
    [t!("iso-octane", "iso-octane"), t!("éthanol", "ethanol"), t!("méthanol", "methanol"), t!("propane (GPL)", "propane (LPG)"), t!("gazole", "diesel"), t!("essence", "gasoline")]
}

/// Name of a fuel in the current language.
pub fn fuel_name(f: &crate::thermo::mixture::FuelSpec) -> &'static str {
    fuel_names()[f.index()]
}

/// Architecture, fuel and fuel system (architecture §37).
fn architecture(cfg: &EngineConfig) -> Vec<ParamSpec> {
    const G: &str = "Architecture";
    let most = (cfg.cylinders.len() as f64).max(24.0);
    let mut r = vec![
        count("engine.cylinders", G, t!("Nombre de cylindres", "Number of cylinders"), 1.0, most, t!("Chaque cylindre ajouté reçoit une copie des conduits d'un cylindre. Papillon, plénum, collecteur, silencieux, turbo, volant et démarreur sont redimensionnés. Allumages remis à intervalles réguliers. Nombre impair : en ligne. Le calcul est d'autant plus lourd qu'il y a de cylindres.", "Each added cylinder gets a copy of the ducts of one cylinder. Throttle, plenum, collector, silencer, turbo, flywheel and starter are resized. Firing goes back to even intervals. Odd number: inline. The more cylinders, the heavier the computation.")),
        choice("engine.arrangement", G, t!("Disposition", "Arrangement"), &[t!("en ligne", "inline"), t!("en V", "V"), t!("à plat", "flat")], t!("Place des cylindres autour du vilebrequin : elle change l'ordre d'allumage, le partage des collecteurs et le dessin. Deux rangées demandent un nombre pair de cylindres.", "Place of the cylinders around the crankshaft: it changes the firing order, the sharing of the manifolds and the drawing. Two banks need an even number of cylinders.")),
    ];
    if matches!(cfg.arrangement, crate::engine::Arrangement::V { .. }) {
        r.push(p("engine.bank_angle", G, t!("Angle du V", "Bank angle"), "°", DEG, 15f64.to_radians(), 170f64.to_radians(), ApplyKind::Rebuild, t!("Angle entre les deux rangées. Avec des manetons communs, les intervalles d'allumage suivent l'angle ; sinon les manetons se décalent et les allumages restent en place.", "Angle between the two banks. With common crank pins, the firing intervals follow the angle; otherwise the pins shift and the firings stay in place.")));
    }
    let n = cfg.cylinders.len();
    if n > 1 {
        let mut names: Vec<&'static str> = firing::usual_cranks(cfg).iter().map(|c| c.0).collect();
        names.push(t!("personnalisé", "custom"));
        r.push(choice("engine.crank", G, t!("Vilebrequin", "Crankshaft"), &names, t!("Vilebrequins usuels de cette architecture. Un calage différent change l'écart entre les allumages, donc le couple, les ondes et le son. « Personnalisé » : réglez le calage ou l'allumage de chaque cylindre.", "Usual crankshafts of this architecture. Another phasing changes the intervals between firings, hence the torque, the waves and the sound. “Custom”: set the phase or the firing of each cylinder.")));
        for k in 2..=n {
            r.push(p(&format!("crank.{k}"), G, &tf!("Cylindre {k} : calage du maneton", "Cylinder {k}: crank pin phase"), "°", DEG, 0.0, TAU, ApplyKind::Rebuild, t!("Angle du maneton derrière celui du cylindre 1. Bicylindre : 360, 180, 270… Deux cylindres d'un V sur le même maneton ont le même calage.", "Angle of the crank pin behind that of cylinder 1. Twin: 360, 180, 270… Two cylinders of a V on the same pin have the same phase.")));
        }
        for k in 2..=n {
            r.push(p(&format!("firing.{k}"), G, &tf!("Cylindre {k} : allumage après le 1", "Cylinder {k}: firing after no. 1"), "°", DEG, 0.0, cfg.cycle_angle(), ApplyKind::Rebuild, t!("Angle de vilebrequin entre l'allumage du cylindre 1 et celui-ci. En quatre temps, 360° de plus gardent le même calage et changent la séquence.", "Crank angle between the firing of cylinder 1 and this one. On a four-stroke, 360° more keeps the same pin phase and changes the sequence.")));
        }
    }
    const F: &str = "Carburant";
    r.push(choice("mixture.fuel", F, t!("Carburant", "Fuel"), &fuel_names(), t!("Change le pouvoir calorifique, le dosage stœchiométrique, la vaporisation, la vitesse de flamme et l'indice d'octane ; injecteurs et gicleurs sont redimensionnés à richesse égale. Gazole : le moteur devient un diesel (rapport 18, piston à bol, injection directe, sans bougie). Retour à un autre carburant : allumage commandé, rapport 10,5.", "Changes the heating value, stoichiometric ratio, vaporisation, flame speed and octane number; injectors and jets are resized for the same equivalence ratio. Diesel: the engine becomes a compression-ignition one (ratio 18, bowl piston, direct injection, no plug). Back to another fuel: spark ignition, ratio 10.5.")));
    r.push(choice("fuel_system.type", F, t!("Alimentation", "Fuel system"), &[t!("mélange préparé", "premixed charge"), t!("injection indirecte", "port injection"), t!("injection directe", "direct injection"), t!("carburateur", "carburettor")], t!("Mélange préparé : richesse idéale dès l'entrée d'air. Injection indirecte : un injecteur par conduit d'admission. Directe : dans le cylindre, à 100 bar pendant l'admission. Carburateur : venturi et gicleurs devant le papillon (un seul papillon, sans turbo). Les pièces sont dimensionnées pour ce moteur.", "Premixed charge: ideal mixture from the air inlet on. Port injection: one injector per intake port. Direct: in the cylinder, at 100 bar during the intake stroke. Carburettor: venturi and jets ahead of the throttle (a single throttle, no turbo). The parts are sized for this engine.")));
    r
}

/// Parameters of an engine configuration.
pub fn registry(cfg: &EngineConfig) -> Vec<ParamSpec> {
    use ApplyKind::{Hot, Rebuild};
    let mut r = architecture(cfg);
    r.extend([
        p("controls.throttle", "Carburant", t!("Papillon", "Throttle"), "%", 100.0, 0.0, 1.0, Hot, t!("Ouverture commandée du papillon.", "Commanded throttle opening.")),
        p("controls.idle_throttle", "Carburant", t!("Butée de ralenti", "Idle stop"), "%", 100.0, 0.0, 0.3, Hot, t!("Ouverture laissée par la vis de butée quand le papillon est relâché.", "Opening left by the stop screw when the throttle is released.")),
        p("ignition.advance", "Allumage", t!("Avance", "Advance"), t!("° av. PMH", "° BTDC"), DEG, (-10f64).to_radians(), 60f64.to_radians(), Hot, t!("Avance à l'allumage au-dessus du régime d'avance complète.", "Ignition advance above the speed of full advance.")),
        p("ignition.cranking_advance", "Allumage", t!("Avance au démarrage", "Cranking advance"), t!("° av. PMH", "° BTDC"), DEG, (-10f64).to_radians(), 30f64.to_radians(), Hot, t!("Avance pendant le lancement et à bas régime.", "Advance while cranking and at low speed.")),
        p("ignition.rev_limit", "Allumage", t!("Limiteur de régime", "Rev limiter"), t!("tr/min", "rpm"), RPM, 1000.0 / RPM, 20_000.0 / RPM, Hot, t!("L'allumage est coupé au-dessus de ce régime.", "Ignition is cut above this speed.")),
        count("ignition.n_plugs", "Allumage", t!("Bougies par cylindre", "Plugs per cylinder"), 1.0, 4.0, t!("Plus de bougies : plus de fronts de flamme, combustion plus rapide, moins de cliquetis.", "More plugs: more flame fronts, faster combustion, less knock.")),
        p("ignition.cyclic_variability", "Allumage", t!("Dispersion cycle à cycle", "Cycle-to-cycle scatter"), "σ ln u′", 1.0, 0.0, 0.5, Hot, t!("Variation aléatoire de la turbulence d'un cycle à l'autre [SE].", "Random variation of the turbulence from one cycle to the next [SE].")),
        p("mixture.octane", "Carburant", t!("Indice d'octane", "Octane number"), "", 1.0, 70.0, 115.0, Hot, t!("Résistance au cliquetis (délai de Douaud-Eyzat).", "Knock resistance (Douaud-Eyzat delay).")),
        p("mixture.phi", "Carburant", t!("Richesse", "Equivalence ratio"), "", 1.0, 0.6, 1.6, Rebuild, t!("Rapport carburant/air divisé par la stœchiométrie (1 = stœchiométrique, > 1 riche). Mélange préparé : richesse de la charge. Injection : cible du calculateur. Carburateur : sans effet (les gicleurs fixent le mélange).", "Fuel/air ratio divided by stoichiometry (1 = stoichiometric, > 1 rich). Premixed: ratio of the charge. Injection: target of the control unit. Carburettor: no effect (the jets set the mixture).")),
        ParamSpec { apply: Hot, ..count("mixture.misfire", "Carburant", t!("Ratés hors limites d'inflammabilité (0/1)", "Misfires outside the flammability limits (0/1)"), 0.0, 1.0, t!("Une charge hors des limites d'inflammabilité (iso-octane : 1,1 à 6,0 % en volume, soit une richesse de 0,66 à 3,8 ; fiche ICSC 0496) n'est pas allumée par l'étincelle : raté, la charge part imbrûlée à l'échappement [SE].", "A charge outside the flammability limits (iso-octane: 1.1 to 6.0 % by volume, that is an equivalence ratio of 0.66 to 3.8; ICSC card 0496) is not ignited by the spark: misfire, the charge leaves unburned through the exhaust [SE].")) },
        ParamSpec { apply: Hot, ..count("mixture.duct_combustion", "Carburant", t!("Combustion dans les conduits (0/1)", "Combustion in the ducts (0/1)"), 0.0, 1.0, t!("Retours de flamme à l'admission et pétarades à l'échappement : auto-inflammation (délai ajusté sur les mesures de tube à choc de Stanford) et fronts de flamme qui suivent un mélange inflammable dans les conduits [SE].", "Intake backfires and exhaust pops: auto-ignition (delay fitted to the Stanford shock-tube measurements) and flame fronts that follow a flammable mixture in the ducts [SE].")) },
        p("starter.free_speed", "Démarreur", t!("Vitesse du démarreur (à vide)", "Starter speed (no load)"), t!("tr/min", "rpm"), RPM, 50.0 / RPM, 1500.0 / RPM, Hot, t!("Vitesse de lancement à vide, ramenée au vilebrequin.", "No-load cranking speed, referred to the crankshaft.")),
        p("starter.stall_torque", "Démarreur", t!("Couple au calage", "Stall torque"), "N·m", 1.0, 5.0, 400.0, Hot, t!("Couple du démarreur au vilebrequin à l'arrêt.", "Torque of the starter at the crankshaft at standstill.")),
        p("starter.battery_voltage", "Démarreur", t!("Tension batterie", "Battery voltage"), "V", 1.0, 6.0, 14.5, Hot, t!("Tension à vide : une batterie faible lance moins vite.", "No-load voltage: a weak battery cranks more slowly.")),
        p("starter.decompressor_lift", "Démarreur", t!("Levée du décompresseur", "Decompressor lift"), "mm", 1e3, 0.0, 3e-3, Hot, t!("Levée de soupape d'échappement pendant la compression à bas régime (0 = sans décompresseur).", "Exhaust valve lift during compression at low speed (0 = no decompressor).")),
        p("geometry.bore", "Géométrie", t!("Alésage", "Bore"), "mm", 1e3, 40e-3, 140e-3, Rebuild, t!("Diamètre du cylindre.", "Diameter of the cylinder.")),
        p("geometry.stroke", "Géométrie", t!("Course", "Stroke"), "mm", 1e3, 30e-3, 140e-3, Rebuild, t!("Course du piston.", "Stroke of the piston.")),
        p("geometry.rod_length", "Géométrie", t!("Longueur de bielle", "Rod length"), "mm", 1e3, 60e-3, 300e-3, Rebuild, t!("Entraxe de la bielle.", "Centre distance of the connecting rod.")),
        p("geometry.compression_ratio", "Géométrie", t!("Taux de compression", "Compression ratio"), "", 1.0, 6.0, if cfg.combustion == crate::engine::config::CombustionKind::Diesel { 24.0 } else { 16.0 }, Rebuild, "(V_d + V_c)/V_c."),
        count("valves.n_intake", "Distribution", t!("Soupapes d'admission", "Intake valves"), 1.0, 5.0, t!("Soupapes d'admission par cylindre.", "Intake valves per cylinder.")),
        count("valves.n_exhaust", "Distribution", t!("Soupapes d'échappement", "Exhaust valves"), 1.0, 4.0, t!("Soupapes d'échappement par cylindre.", "Exhaust valves per cylinder.")),
        p("valves.intake_diameter", "Distribution", t!("Diamètre soupape adm.", "Intake valve diameter"), "mm", 1e3, 10e-3, 70e-3, Rebuild, t!("Diamètre de tête des soupapes d'admission. Les soupapes et les bougies restent en place tant que les ponts minimaux tiennent, sinon la culasse est réagencée. La masse des soupapes ne change pas.", "Head diameter of the intake valves. Valves and plugs stay in place as long as the minimum bridges hold, otherwise the head is laid out again. The mass of the valves does not change.")),
        p("valves.exhaust_diameter", "Distribution", t!("Diamètre soupape éch.", "Exhaust valve diameter"), "mm", 1e3, 10e-3, 70e-3, Rebuild, t!("Diamètre de tête des soupapes d'échappement. Les soupapes et les bougies restent en place tant que les ponts minimaux tiennent, sinon la culasse est réagencée. La masse des soupapes ne change pas.", "Head diameter of the exhaust valves. Valves and plugs stay in place as long as the minimum bridges hold, otherwise the head is laid out again. The mass of the valves does not change.")),
        p("valves.intake_opening", "Distribution", t!("Début came admission", "Intake cam opening"), "°", DEG, 0.0, 720f64.to_radians(), Hot, t!("Angle (0 = PMH combustion) où commence la came d'admission, rampes comprises.", "Angle (0 = firing TDC) at which the intake cam starts, ramps included.")),
        p("valves.intake_duration", "Distribution", t!("Durée admission", "Intake duration"), "°", DEG, 120f64.to_radians(), 360f64.to_radians(), Hot, t!("Durée de la came d'admission, rampes comprises.", "Duration of the intake cam, ramps included.")),
        p("valves.intake_max_lift", "Distribution", t!("Levée admission", "Intake lift"), "mm", 1e3, 2e-3, 16e-3, Hot, t!("Levée maximale des soupapes d'admission.", "Maximum lift of the intake valves.")),
        p("valves.exhaust_opening", "Distribution", t!("Début came échappement", "Exhaust cam opening"), "°", DEG, 0.0, 720f64.to_radians(), Hot, t!("Angle (0 = PMH combustion) où commence la came d'échappement.", "Angle (0 = firing TDC) at which the exhaust cam starts.")),
        p("valves.exhaust_duration", "Distribution", t!("Durée échappement", "Exhaust duration"), "°", DEG, 120f64.to_radians(), 360f64.to_radians(), Hot, t!("Durée de la came d'échappement, rampes comprises.", "Duration of the exhaust cam, ramps included.")),
        p("valves.exhaust_max_lift", "Distribution", t!("Levée échappement", "Exhaust lift"), "mm", 1e3, 2e-3, 16e-3, Hot, t!("Levée maximale des soupapes d'échappement.", "Maximum lift of the exhaust valves.")),
        p("inertia.flywheel", "Inertie", t!("Inertie du volant", "Flywheel inertia"), "kg·cm²", 1e4, 0.005, 1.0, Hot, t!("Moment d'inertie vilebrequin + volant.", "Moment of inertia of crankshaft + flywheel.")),
        p("friction.constant", "Inertie", t!("Frottement : constante", "Friction: constant"), "bar", 1e-5, 0.0, 2e5, Hot, t!("Loi de Chen et Flynn : pression moyenne de frottement = constante + coefficient × pression maximale + deux termes de vitesse moyenne du piston. Les valeurs par défaut sont celles d'un moteur des années 1980-1990 ; un moteur moderne frotte environ deux fois moins.", "Chen and Flynn law: friction mean effective pressure = constant + coefficient × peak pressure + two terms in mean piston speed. The defaults suit an engine of the 1980s-1990s; a modern engine has about half the friction.")),
        p("friction.peak_pressure", "Inertie", t!("Frottement : part de la pression max.", "Friction: peak pressure share"), "‰", 1e3, 0.0, 0.02, Hot, t!("Frottement ajouté par la pression maximale du cylindre (segments, paliers) : 4 à 6 ‰ dans les publications.", "Friction added by the peak cylinder pressure (rings, bearings): 4 to 6 ‰ in the literature.")),
        p("friction.speed", "Inertie", t!("Frottement : terme de vitesse", "Friction: speed term"), "bar·s/m", 1e-5, 0.0, 3e4, Hot, t!("Frottement proportionnel à la vitesse moyenne du piston : 0,08 à 0,1 bar·s/m dans les publications.", "Friction proportional to the mean piston speed: 0.08 to 0.1 bar·s/m in the literature.")),
        p("friction.speed_squared", "Inertie", t!("Frottement : terme de vitesse²", "Friction: speed² term"), "mbar·s²/m²", 1e-2, 0.0, 2e3, Hot, t!("Frottement proportionnel au carré de la vitesse moyenne du piston (accessoires, brassage de l'huile) : 0,6 à 1,2 mbar·s²/m² dans les publications.", "Friction proportional to the square of the mean piston speed (accessories, oil churning): 0.6 to 1.2 mbar·s²/m² in the literature.")),
        ParamSpec { display_offset: -273.15, ..p("thermal.ambient_temperature", "Thermique", t!("Température ambiante", "Ambient temperature"), "°C", 1.0, 233.15, 323.15, Rebuild, t!("Température de l'air (admission, refroidissement).", "Temperature of the air (intake, cooling).")) },
        count("heat.surface_split", "Thermique", t!("Répartition publiée culasse/piston/chemise (0/1)", "Published head/piston/liner split (0/1)"), 0.0, 1.0, t!("Ajuste à chaque cycle un multiplicateur de Woschni par paroi pour que la chaleur des gaz se répartisse comme dans la littérature (culasse 38,7 %, piston 34,1 %, chemise 27,2 % ; Broatch et al., SAE 2019-24-0091, repris par Mills et al., SAE 2021-01-1142), au même total. 0 : Woschni d'origine, même coefficient sur toutes les parois.", "Adjusts one Woschni multiplier per wall at every cycle so that the gas heat splits as in the literature (head 38.7 %, piston 34.1 %, liner 27.2 %; Broatch et al., SAE 2019-24-0091, used by Mills et al., SAE 2021-01-1142), with the same total. 0: original Woschni, same coefficient on all walls.")),
        p("thermal.acceleration", "Thermique", t!("Accélération thermique", "Thermal acceleration"), "×", 1.0, 1.0, 1000.0, Hot, t!("Divise les capacités thermiques pour chauffer plus vite (transitoire non physique si > 1).", "Divides the heat capacities to warm up faster (not a physical transient if > 1).")),
        count("simulation.precision", "Simulation", t!("Mode précision (0 = temps réel, 1 = précision)", "Precision mode (0 = real time, 1 = precision)"), 0.0, 1.0, t!("Profil numérique pour la précision physique au détriment du temps réel (usage scientifique) : 192 kHz, mailles × 0,5 (aucun sous-pas dans les conduits, toutes les faces résolues à chaque pas), parois toutes les 0,1 ms, tables de flamme deux fois plus fines. Environ 16 fois plus coûteux. Le choix règle les paramètres ci-dessous, qui restent ajustables. L'erreur de discrétisation restante se mesure par l'étude de convergence de l'onglet Banc.", "Numerical profile for physical accuracy at the expense of real time (scientific use): 192 kHz, cells × 0.5 (no substep in the ducts, every face solved at every step), walls every 0.1 ms, flame tables twice as fine. About 16 times more expensive. The choice sets the parameters below, which stay adjustable. The remaining discretisation error is measured by the convergence study of the Dyno tab.")),
        count("simulation.double_precision", "Simulation", t!("Flux des conduits en double précision (0/1)", "Duct fluxes in double precision (0/1)"), 0.0, 1.0, t!("Calcule les flux entre mailles des conduits en double précision au lieu de simple précision. L'état du gaz et sa mise à jour sont toujours en double précision : masse et énergie sont conservées exactement dans les deux cas. L'écart mesuré (architecture §35.4) est environ 10 000 fois plus petit que l'erreur de maillage. Activé par le mode précision.", "Computes the fluxes between duct cells in double instead of single precision. The gas state and its update are always in double precision: mass and energy are conserved exactly in both cases. The measured difference (architecture §35.4) is about 10,000 times smaller than the mesh error. Enabled by precision mode.")),
        count("simulation.multirate", "Simulation", t!("Conduits lents un pas sur deux (0/1)", "Slow ducts every second step (0/1)"), 0.0, 1.0, t!("Avance d'un pas double, un pas sur deux, les conduits où une onde met plus de deux pas à traverser une maille. Masse et énergie restent conservées exactement. Gain mesuré : environ 11 % sur le 4 cylindres turbo, 6 % sur le V24, 2 à 3 % ailleurs, aucun sur un monocylindre. Écart ajouté : 5 à 10 fois plus petit que l'erreur de maillage (architecture §35.6). Sans effet en mode précision, qui le désactive.", "Advances by a double step, every second step, the ducts where a wave takes more than two steps to cross a cell. Mass and energy are still conserved exactly. Measured gain: about 11 % on the turbocharged inline four, 6 % on the V24, 2 to 3 % elsewhere, none on a single cylinder. Added difference: 5 to 10 times smaller than the mesh error (architecture §35.6). Precision mode turns it off.")),
        count("simulation.valve_substeps", "Simulation", t!("Soupapes recalculées à chaque sous-pas (0/1)", "Valves solved again at every substep (0/1)"), 0.0, 1.0, t!("Résout les faces de soupape à chaque sous-pas CFL du conduit de culasse (exact en conservation). Sans effet quand les conduits n'ont pas de sous-pas (48 kHz et plus). À 20 kHz : écart de PMI ramené de -6 % à -0,3 % sur le monocylindre.", "Solves the valve faces at every CFL substep of the head port (exactly conservative). No effect when the ducts have no substep (48 kHz and above). At 20 kHz: IMEP difference reduced from -6 % to -0.3 % on the single cylinder.")),
        ParamSpec { display_offset: 0.0, ..p("simulation.thermal_step", "Simulation", t!("Pas de la thermique des parois", "Wall temperature step"), "ms", 1e3, 1e-5, 1e-2, Rebuild, t!("Intervalle de calcul du réseau thermique (culasse, chemise, piston, soupapes, liquide, huile, parois des conduits). 1 ms en temps réel, 0,1 ms en mode précision.", "Computation interval of the thermal network (head, liner, piston, valves, coolant, oil, duct walls). 1 ms in real time, 0.1 ms in precision mode.")) },
        p("simulation.cell_scale", "Simulation", t!("Taille des mailles des conduits", "Duct cell size"), "×", 1.0, crate::engine::config::MIN_CELL_SCALE, crate::engine::config::MAX_CELL_SCALE, Rebuild, t!("Facteur sur la longueur des mailles de tous les conduits. Le coût des conduits varie comme 1/facteur² : × 1,5 le divise par environ 2,2 (gros moteurs en temps réel), mais les ondes ne sont bien résolues que jusqu'à une fréquence divisée par le facteur (environ 1,2 kHz à l'admission et 1,6 kHz à l'échappement pour les presets à × 1).", "Factor on the cell length of all ducts. The cost of the ducts varies as 1/factor²: × 1.5 divides it by about 2.2 (large engines in real time), but the waves are well resolved only up to a frequency divided by the factor (about 1.2 kHz in the intake and 1.6 kHz in the exhaust for the presets at × 1).")),
        p("simulation.rate_multiplier", "Simulation", t!("Fréquence interne", "Internal rate"), "kHz", 48.0, crate::engine::config::MIN_RATE_MULTIPLIER, crate::engine::config::MAX_RATE_MULTIPLIER, Rebuild, t!("Fréquence du calcul physique, de 20 à 192 kHz. Plus basse : calcul moins coûteux (gros moteurs en temps réel), son limité à 0,45 × la fréquence, précision moindre (PMI à 20 kHz : -0,3 % sur le monocylindre, -3 % sur le 4 cylindres, par rapport à 48 kHz ; 48 kHz lui-même est à environ -1,7 % de la valeur extrapolée sur le 4 cylindres, voir l'étude de convergence). 48 kHz : défaut. Plus haute : plus fin, plus lent (hors ligne). 24, 48, 96 et 192 kHz utilisent des filtres exacts.", "Rate of the physical computation, from 20 to 192 kHz. Lower: cheaper computation (large engines in real time), sound limited to 0.45 × the rate, less accurate (IMEP at 20 kHz: -0.3 % on the single cylinder, -3 % on the four-cylinder, compared with 48 kHz; 48 kHz itself is about -1.7 % from the extrapolated value on the four-cylinder, see the convergence study). 48 kHz: default. Higher: finer, slower (offline). 24, 48, 96 and 192 kHz use exact filters.")),
        ParamSpec { apply: Hot, ..count("simulation.threads", "Simulation", t!("Fils de calcul (0 = automatique)", "Computing threads (0 = automatic)"), 0.0, 16.0, t!("Nombre de fils qui calculent les conduits et les cylindres en parallèle. Résultats identiques au bit près quel que soit ce nombre ; seule la vitesse change. Automatique : un fil pour 40 cellules, de 3 à 6, en laissant deux fils logiques à l'audio et à l'interface (4 cylindres : 6). Moins de fils libère des cœurs pour l'interface et les autres programmes, mais chaque pas est plus long : surveiller la charge et le facteur temps réel dans la barre d'état.", "Number of threads that compute the ducts and cylinders in parallel. Results are identical to the bit whatever this number; only the speed changes. Automatic: one thread per 40 cells, from 3 to 6, leaving two logical threads to the audio and the interface (4 cylinders: 6). Fewer threads free cores for the interface and other programs, but every step takes longer: watch the load and the real-time factor in the status bar.")) },
    ]);
    if crate::ecu::has_ignition(cfg) {
        const G: &str = "Calculateur";
        r.push(ParamSpec { apply: Hot, ..count("ecu.enabled", G, t!("Cartes actives (0/1)", "Maps enabled (0/1)"), 0.0, 1.0, t!("Le moteur suit les cartes du calculateur. 0 : commande idéale (injection d'après l'air exact du cycle précédent, avance selon le régime seul).", "The engine follows the maps of the control unit. 0: ideal control (injection from the exact air of the previous cycle, advance from the speed alone).")) });
        if crate::ecu::has_injection(cfg) {
            r.push(ParamSpec { apply: Hot, ..count("ecu.closed_loop", G, t!("Correction lambda (0/1)", "Lambda correction (0/1)"), 0.0, 1.0, t!("La sonde corrige le temps d'injection en continu.", "The sensor corrects the injection time continuously.")) });
            r.push(ParamSpec { apply: Hot, ..count("ecu.learning", G, t!("Apprentissage (0/1)", "Learning (0/1)"), 0.0, 1.0, t!("À régime stable, la correction passe peu à peu dans la carte apprise.", "At a steady point, the correction slowly moves into the learned map.")) });
            r.push(p("ecu.gain", G, t!("Vivacité de la correction", "Loop speed"), "×", 1.0, 0.1, 5.0, Hot, t!("1 : normale. Plus haut : plus rapide, puis la richesse oscille (le gaz met du temps à atteindre la sonde).", "1: normal. Higher: faster, then the mixture oscillates (the gas takes time to reach the sensor).")));
            r.push(p("ecu.limit", G, t!("Correction maximale", "Largest correction"), "%", 100.0, 0.05, 0.5, Hot, t!("Limite de la correction, et de ce qui est appris.", "Limit of the correction, and of what is learned.")));
            r.push(p("ecu.learning_rate", G, t!("Vitesse d'apprentissage", "Learning speed"), "×", 1.0, 0.1, 5.0, Hot, t!("1 : la carte apprise rejoint la correction en une dizaine de fois le retard de la sonde.", "1: the learned map catches up with the correction in about ten times the delay of the sensor.")));
            r.push(ParamSpec { apply: Hot, ..count("ecu.switching", G, t!("Sonde étroite (0/1)", "Switching sensor (0/1)"), 0.0, 1.0, t!("0 : large bande, mesure λ. 1 : étroite (zircone), distingue seulement riche et pauvre autour de λ = 1 ; la richesse oscille et une cible riche n'est pas corrigée.", "0: wideband, measures λ. 1: switching (zirconia), only tells rich from lean around λ = 1; the mixture swings and a rich target is not corrected.")) });
            r.push(p("ecu.sensor_time", G, t!("Temps de réponse de la sonde", "Sensor response time"), "ms", 1e3, 5e-3, 1.0, Hot, t!("Constante de temps propre de la sonde [SE] (60 ms : valeur indicative, sans fiche technique vérifiée). Le trajet du gaz jusqu'à elle s'y ajoute : il vient du calcul des conduits.", "Time constant of the sensor itself [SE] (60 ms: indicative, no data sheet checked). The travel of the gas adds to it and comes from the duct computation.")));
            r.push(p("ecu.sensor_heating", G, t!("Chauffe de la sonde", "Sensor heating"), "s", 1.0, 0.0, 60.0, Hot, t!("Temps avant que la sonde fonctionne, moteur froid [SE]. Divisé par l'accélération thermique.", "Time before the sensor works, engine cold [SE]. Divided by the thermal acceleration.")));
            r.push(p("ecu.injector_error", G, t!("Débit réel / débit déclaré", "Real / declared flow"), "%", 100.0, 0.7, 1.3, Hot, t!("Erreur sur le débit des injecteurs, que la sonde doit rattraper (100 % : exact).", "Error on the injector flow, for the sensor to make up (100 %: exact).")));
        }
    }
    // Spark plug positions (head plane), moved by dragging them on the ignition sheet.
    if cfg.combustion != crate::engine::config::CombustionKind::Diesel {
        let rb = 0.5 * cfg.kin.bore.si();
        let n = cfg.layout.plugs.len();
        let at = r.iter().position(|q| q.id == "ignition.n_plugs").map_or(r.len(), |i| i + 1);
        let mut plugs = Vec::new();
        for k in 1..=n {
            let name = if n == 1 { t!("Bougie", "Plug").to_string() } else { tf!("Bougie {k}", "Plug {k}") };
            plugs.push(p(&format!("plug.{k}.x"), "Allumage", &tf!("{name} : position x", "{name}: x position"), "mm", 1e3, -rb, rb, Rebuild, t!("Position de l'axe de la bougie dans le plan de culasse, vers l'échappement (0 = axe du cylindre). Se règle aussi en faisant glisser la bougie sur la planche. Les soupapes et le bord de l'alésage gardent leur pont minimal.", "Position of the plug axis in the head plane, towards the exhaust (0 = cylinder axis). Also set by dragging the plug on the sheet. The valves and the edge of the bore keep their minimum bridge.")));
            plugs.push(p(&format!("plug.{k}.y"), "Allumage", &tf!("{name} : position y", "{name}: y position"), "mm", 1e3, -rb, rb, Rebuild, t!("Position de l'axe de la bougie dans le plan de culasse, le long de l'axe du vilebrequin (0 = axe du cylindre).", "Position of the plug axis in the head plane, along the crankshaft axis (0 = cylinder axis).")));
        }
        plugs.push(p("ignition.plug_hole_diameter", "Allumage", t!("Diamètre du trou de bougie", "Plug hole diameter"), "mm", 1e3, 6e-3, 20e-3, Rebuild, t!("Encombrement de la bougie dans la culasse (filetage courant : 10, 12 ou 14 mm). Plus petit : plus de place pour les soupapes.", "Room taken by the plug in the head (usual threads: 10, 12 or 14 mm). Smaller: more room for the valves.")));
        r.splice(at..at, plugs);
    }
    // Valve angles: those of the faces of a pent roof.
    if cfg.chamber.pent().is_some() {
        let at = r.iter().position(|q| q.id == "valves.exhaust_diameter").map_or(r.len(), |i| i + 1);
        let (lo, hi) = (2f64.to_radians(), 35f64.to_radians());
        r.splice(at..at, [
            p("valves.intake_angle", "Distribution", t!("Angle soupapes adm.", "Intake valve angle"), "°", DEG, lo, hi, Rebuild, t!("Inclinaison des soupapes d'admission par rapport à l'axe du cylindre. L'angle inclus est la somme des angles d'admission et d'échappement. Le toit de la chambre est perpendiculaire aux soupapes : plus d'angle donne une chambre plus haute, avec plus de volume et de surface. À taux de compression élevé, il faut alors un dôme de piston. Sans effet sur les coefficients de débit et de tumble [S].", "Inclination of the intake valves to the cylinder axis. The included angle is the sum of the intake and exhaust angles. The chamber roof is square to the valves: a larger angle makes a taller chamber, with more volume and surface. High compression ratios then need a piston dome. No effect on the flow and tumble coefficients [S].")),
            p("valves.exhaust_angle", "Distribution", t!("Angle soupapes éch.", "Exhaust valve angle"), "°", DEG, lo, hi, Rebuild, t!("Inclinaison des soupapes d'échappement par rapport à l'axe du cylindre. Si elle diffère de celle de l'admission, l'arête du toit se décale vers le côté le plus incliné.", "Inclination of the exhaust valves to the cylinder axis. If it differs from the intake side, the ridge of the roof moves towards the steeper side.")),
        ]);
    }
    // Piston dome: offered when the roof leaves room for one and the crown has no bowl.
    let roof_h = cfg.chamber.max_roof_height();
    if roof_h > 0.0 && !matches!(cfg.chamber.crown, crate::head::chamber::PistonCrown::Bowl { .. }) {
        let at = r.iter().position(|q| q.id == "geometry.compression_ratio").map_or(r.len(), |i| i + 1);
        r.insert(at, p("chamber.dome_height", "Géométrie", t!("Hauteur du dôme de piston", "Piston dome height"), "mm", 1e3, 0.0, roof_h, Rebuild, t!("Hauteur du sommet du dôme au-dessus du plan du piston (0 = piston plat). Le dôme suit la forme du toit de culasse, décalé vers le bas : il remplit le toit pour atteindre les taux de compression élevés des culasses à 4 soupapes [S] (sans encoches de soupapes). Maximum : hauteur du toit.", "Height of the top of the dome above the piston plane (0 = flat piston). The dome follows the shape of the chamber roof, shifted down: it fills the roof to reach the high compression ratios of 4-valve heads [S] (without valve pockets). Maximum: height of the roof.")));
    }
    let at = r.iter().position(|q| q.id == "geometry.compression_ratio").map_or(r.len(), |i| i + 1);
    use crate::engine::config::CombustionKind::{Flame, Wiebe};
    if matches!(cfg.combustion, Flame | Wiebe) {
        r.push(count("mixture.dissociation", "Carburant", t!("Dissociation des gaz brûlés (0/1)", "Dissociation of the burned gas (0/1)"), 0.0, 1.0, t!("1 : les gaz brûlés sont à l'équilibre chimique (CO, H₂, OH, O, H et NO en plus de CO₂ et H₂O) jusqu'à leur figeage vers 1740 K. La flamme est moins chaude et la pression maximale plus basse d'environ 10 %. 0 : combustion complète.", "1: the burned gas is in chemical equilibrium (CO, H₂, OH, O, H and NO besides CO₂ and H₂O) until it freezes near 1740 K. The flame is cooler and the peak pressure about 10 % lower. 0: complete combustion.")));
    }
    if cfg.combustion == Flame {
        r.push(p("ignition.flame_speed_constant", "Allumage", t!("Constante de vitesse de flamme", "Flame speed constant"), "", 1.0, 0.1, 2.0, Hot, t!("Constante A de la vitesse de flamme turbulente (Zimont). Valeurs publiées : 0,52 en bombe, 0,6 à 0,7 en injection directe, 0,84 en injection indirecte. 0,70 donne le plus petit écart sur le moteur mesuré par l'EPA.", "Constant A of the turbulent flame speed (Zimont). Published values: 0.52 in a bomb, 0.6 to 0.7 with direct injection, 0.84 with port injection. 0.70 gives the smallest error on the engine measured by the EPA.")));
        r.push(p("ignition.unburned_fuel", "Allumage", t!("Carburant imbrûlé", "Unburned fuel"), "%", 100.0, 0.0, 0.2, Hot, t!("Part du carburant que la flamme n'atteint pas (interstices, film d'huile, parois) : 1,5 à 2 % moteur chaud.", "Share of the fuel that the flame does not reach (crevices, oil film, walls): 1.5 to 2 % on a warm engine.")));
    }
    let mut motion = vec![choice("charge_motion.model", "Géométrie", t!("Turbulence", "Turbulence"), &[t!("corrélation", "correlation"), t!("swirl et tumble", "swirl and tumble")], t!("Swirl et tumble : mouvement créé par les jets d'admission et d'injection directe, qui se dégrade en turbulence. Corrélation : turbulence proportionnelle à la vitesse du piston, sans effet des conduits.", "Swirl and tumble: motion made by the intake and direct-injection jets, which breaks down into turbulence. Correlation: turbulence proportional to the piston speed, blind to the ports."))];
    if cfg.charge_motion.enabled {
        motion.push(p("charge_motion.tumble", "Géométrie", t!("Coefficient de tumble", "Tumble coefficient"), "", 1.0, 0.0, 0.6, Hot, t!("Part de la quantité de mouvement du jet d'admission qui fait rouler la charge (rouleau transversal), à une levée de 0,25 diamètre. Se mesure au banc de soufflage : 2T/(ṁ v B). Plus fort : combustion plus rapide.", "Share of the momentum of the intake jet that rolls the charge over (transverse vortex), at a lift of 0.25 diameter. Measured on a flow bench: 2T/(ṁ v B). Higher: faster combustion.")));
        motion.push(p("charge_motion.swirl", "Géométrie", t!("Coefficient de swirl", "Swirl coefficient"), "", 1.0, -0.6, 0.6, Hot, t!("Part de la quantité de mouvement du jet d'admission qui fait tourner la charge autour de l'axe du cylindre (conduit hélicoïdal), en plus du swirl dû à des soupapes d'admission inégales.", "Share of the momentum of the intake jet that turns the charge about the cylinder axis (helical port), in addition to the swirl made by unequal intake valves.")));
    }
    r.splice(at..at, motion);
    if let Some(ts) = &cfg.two_stroke {
        use crate::twostroke::PortKind;
        r.retain(|p| !p.id.starts_with("valves."));
        r.push(p("two_stroke.crankcase_compression_ratio", "Deux temps", t!("Taux de compression du carter", "Crankcase compression ratio"), "", 1.0, 1.1, 2.5, Rebuild, t!("(V_carter,min + V_d) / V_carter,min. Plus élevé : carter plus « pompant », débit livré plus fort à bas régime.", "(V_crankcase,min + V_d) / V_crankcase,min. Higher: the crankcase “pumps” more, stronger delivery at low speed.")));
        for (kind, name, label) in [(PortKind::Exhaust, "exhaust", t!("Ouverture échappement", "Exhaust opening")), (PortKind::Transfer, "transfer", t!("Ouverture transferts", "Transfer opening")), (PortKind::Intake, "intake", t!("Ouverture admission (jupe)", "Intake opening (skirt)"))] {
            if ts.ports.iter().any(|q| q.kind == kind) {
                let (lo, hi) = if kind == PortKind::Intake { (190f64, 350f64) } else { (60f64, 170f64) };
                r.push(p(&format!("port.{name}.opens"), "Deux temps", label, t!("° ap. PMH", "° ATDC"), DEG, lo.to_radians(), hi.to_radians(), Rebuild, t!("Angle d'ouverture de la lumière par le piston (pleine ouverture au PMB, ou au PMH pour l'admission par la jupe).", "Angle at which the piston opens the port (fully open at BDC, or at TDC for the skirt-controlled intake).")));
            }
        }
    }
    if cfg.combustion == crate::engine::config::CombustionKind::Diesel {
        r.retain(|p| !matches!(p.id.as_str(), "ignition.advance" | "ignition.cranking_advance" | "ignition.rev_limit" | "ignition.n_plugs" | "mixture.octane"));
        r.push(p("diesel.cetane", "Diesel", t!("Indice de cétane", "Cetane number"), "", 1.0, 30.0, 80.0, Hot, t!("Délai d'auto-inflammation de Hardenberg et Hase : un indice plus élevé raccourcit le délai (EN 590 : au moins 51).", "Hardenberg and Hase auto-ignition delay: a higher number shortens the delay (EN 590: at least 51).")));
        r.push(p("diesel.premixed_duration", "Diesel", t!("Durée de la combustion prémélangée", "Premixed combustion duration"), "°", DEG, 2f64.to_radians(), 40f64.to_radians(), Hot, t!("Durée de la loi de Wiebe du carburant injecté pendant le délai [SE] (valeur illustrative, sans source vérifiée).", "Duration of the Wiebe law of the fuel injected during the delay [SE] (illustrative value, no verified source).")));
        r.push(p("diesel.mixing_constant", "Diesel", t!("Constante de mélange", "Mixing constant"), "", 1.0, 0.5, 20.0, Hot, t!("Constante A du modèle de dissipation des tourbillons (Magnussen et Hjertager 1977 : 4) [SE].", "Constant A of the eddy dissipation model (Magnussen and Hjertager 1977: 4) [SE].")));
        if cfg.fuel_system.quantity.is_some() {
            r.push(p("fuel_system.full_load_quantity", "Diesel", t!("Débit de pleine charge", "Full-load quantity"), "mg/cycle", 1e6, 1e-6, 200e-6, Hot, t!("Quantité injectée par cylindre et par cycle pédale à fond, avant la limite de fumée.", "Quantity injected per cylinder and per cycle at full pedal, before the smoke limit.")));
            r.push(p("fuel_system.smoke_lambda", "Diesel", t!("Limite de fumée (λ)", "Smoke limit (λ)"), "", 1.0, 1.0, 3.0, Hot, t!("Excès d'air minimal, sur l'air du cycle précédent [SE].", "Minimum excess air, on the air of the previous cycle [SE].")));
        }
    }
    use crate::fuel::FuelSystemKind as K;
    let fs = &cfg.fuel_system;
    if let K::Carburettor(_) = fs.kind {
        r.push(p("fuel_system.main_jet", "Carburant", t!("Gicleur principal", "Main jet"), "mm", 1e3, 0.3e-3, 8e-3, Hot, t!("Diamètre du gicleur principal (débouche au col du venturi). Plus gros : plus riche à charge moyenne et forte.", "Diameter of the main jet (opens at the venturi throat). Larger: richer at medium and high load.")));
        r.push(p("fuel_system.idle_jet", "Carburant", t!("Gicleur de ralenti", "Idle jet"), "mm", 1e3, 0.0, 3e-3, Hot, t!("Alimente le circuit de ralenti et les trous de progression (0 = pas de circuit de ralenti).", "Feeds the idle circuit and the progression holes (0 = no idle circuit).")));
        r.push(p("fuel_system.idle_screw", "Carburant", t!("Vis de richesse (diamètre effectif)", "Mixture screw (effective diameter)"), "mm", 1e3, 0.0, 1.5e-3, Hot, t!("Section effective de l'orifice de ralenti réglée par la vis de richesse.", "Effective area of the idle orifice set by the mixture screw.")));
        r.push(p("fuel_system.float_head", "Carburant", t!("Hauteur au-dessus de la cuve", "Height above the float bowl"), "mm", 1e3, 0.0, 20e-3, Hot, t!("Hauteur de la sortie des gicleurs au-dessus du niveau de cuve : dépression d'amorçage ρ g h.", "Height of the jet outlet above the fuel level of the bowl: priming depression ρ g h.")));
        r.push(p("fuel_system.pump_volume", "Carburant", t!("Pompe de reprise", "Accelerator pump"), "cm³", 1e6, 0.0, 20e-6, Hot, t!("Volume injecté pour une ouverture complète du papillon (proportionnel à l'ouverture).", "Volume injected for a full opening of the throttle (proportional to the opening).")));
    }
    if matches!(fs.kind, K::PortInjection | K::DirectInjection) {
        let direct = matches!(fs.kind, K::DirectInjection);
        r.push(p("fuel_system.start_of_injection", "Carburant", t!("Début d'injection", "Start of injection"), t!("° ap. PMH", "° ATDC"), DEG, 0.0, 720f64.to_radians(), Hot, t!("Angle de début d'injection après le PMH combustion du cylindre.", "Angle of the start of injection after the firing TDC of the cylinder.")));
        r.push(p("fuel_system.rail_pressure", "Carburant", t!("Pression d'injection", "Injection pressure"), "bar", 1e-5, if direct { 20e5 } else { 1e5 }, if cfg.combustion == crate::engine::config::CombustionKind::Diesel { 2500e5 } else if direct { 350e5 } else { 10e5 }, Hot, if direct { t!("Pression de la rampe ; la différence avec la pression du cylindre fixe le débit (loi d'orifice).", "Rail pressure; the difference with the cylinder pressure sets the flow (orifice law).") } else { t!("Différence de pression aux bornes de l'injecteur (régulateur référencé au collecteur).", "Pressure difference across the injector (regulator referenced to the manifold).") }));
        r.push(p("fuel_system.injector_flow", "Carburant", t!("Débit des injecteurs", "Injector flow"), "cm³/min", 6e7, 30.0 / 6e7, if direct { 10_000.0 } else { 3000.0 } / 6e7, Hot, t!("Débit d'un injecteur ouvert en permanence, à sa pression nominale. Trop petit : il reste ouvert tout le cycle et le mélange s'appauvrit à haut régime.", "Flow of an injector held open, at its rated pressure. Too small: it stays open all the cycle and the mixture goes lean at high speed.")));
        r.push(p("fuel_system.dead_time", "Carburant", t!("Temps mort injecteur", "Injector dead time"), "ms", 1e3, 0.0, 3e-3, Hot, t!("Retard d'ouverture de l'injecteur, compensé par le calculateur.", "Opening delay of the injector, compensated by the control unit.")));
    }
    if matches!(fs.kind, K::PortInjection | K::Carburettor(_)) {
        r.push(p("fuel_system.film_fraction", "Carburant", t!("Film pariétal : fraction déposée", "Wall film: deposited fraction"), "", 1.0, 0.0, 0.95, Hot, t!("Modèle X-τ d'Aquino (SAE 810494) [SE] : fraction du carburant qui mouille les parois. 0 = sans film (aucune valeur publiée vérifiée).", "Aquino X-τ model (SAE 810494) [SE]: fraction of the fuel that wets the walls. 0 = no film (no verified published value).")));
        r.push(p("fuel_system.film_time_constant", "Carburant", t!("Film pariétal : constante de temps", "Wall film: time constant"), "s", 1.0, 0.005, 5.0, Hot, t!("Constante de temps d'évaporation du film.", "Evaporation time constant of the film.")));
    }
    if fs.delivers() {
        r.push(ParamSpec { apply: Hot, ..count("fuel_system.fuel_cut", "Carburant", t!("Coupure en décélération (0/1)", "Overrun fuel cut (0/1)"), 0.0, 1.0, t!("Pas d'injection papillon relâché au-dessus du régime de coupure (supprime les imbrûlés, donc les pétarades).", "No injection with the throttle released above the cut-off speed (removes the unburned fuel, hence the pops).")) });
        r.push(p("fuel_system.fuel_cut_speed", "Carburant", t!("Régime de coupure", "Cut-off speed"), t!("tr/min", "rpm"), RPM, 500.0 / RPM, 6000.0 / RPM, Hot, t!("Régime au-dessus duquel la coupure en décélération agit.", "Speed above which the overrun fuel cut acts.")));
    }
    if let Some(d) = &cfg.ducts {
        for pp in &d.pipes {
            r.push(p(&format!("pipe.{}.length", pp.name), "Conduits", &tf!("{} : longueur", "{}: length", pp.name), "mm", 1e3, 10e-3, 3.0, Rebuild, t!("Longueur du conduit.", "Length of the duct.")));
            r.push(p(&format!("pipe.{}.diameter", pp.name), "Conduits", &tf!("{} : diamètre", "{}: diameter", pp.name), "mm", 1e3, 5e-3, 200e-3, Rebuild, t!("Diamètre moyen (les cônes gardent leur rapport).", "Mean diameter (cones keep their ratio).")));
        }
        for v in &d.volumes {
            r.push(p(&format!("volume.{}.volume", v.name), "Conduits", &tf!("{} : volume", "{}: volume", v.name), "L", 1e3, 0.05e-3, 100e-3, Rebuild, t!("Volume de la chambre.", "Volume of the chamber.")));
        }
        for f in &d.perforates {
            let n = &d.pipes[f.pipe].name;
            r.push(p(&format!("silencer.{n}.porosity"), "Conduits", &tf!("{n} : perforation du silencieux", "{n}: silencer perforation"), "%", 100.0, 0.02, 0.30, Rebuild, t!("Surface des trous du tube perforé sur sa surface totale (2 à 30 % ; Munjal 2014). Plus élevée : les gaz communiquent mieux avec l'enveloppe, le silencieux agit plus tôt en fréquence.", "Area of the holes of the perforated tube over its total area (2 to 30 %; Munjal 2014). Higher: the gas communicates better with the shell, the silencer acts from a lower frequency.")));
            r.push(count(&format!("silencer.{n}.fibre"), "Conduits", &tf!("{n} : laine absorbante (0/1)", "{n}: absorbing wool (0/1)"), 0.0, 1.0, t!("Enveloppe garnie de laine de basalte ou de verre (absorption). Sans : simple chambre autour du tube perforé.", "Shell packed with basalt or glass wool (absorption). Without: plain chamber around the perforated tube.")));
            if f.perforate.absorbent.is_some() {
                r.push(p(&format!("silencer.{n}.resistivity"), "Conduits", &tf!("{n} : densité de la laine", "{n}: wool density"), "kPa·s/m²", 1e-3, 1e3, 60e3, Rebuild, t!("Résistivité au passage de l'air de la laine (Delany et Bazley 1970) : plus elle est tassée, plus elle est élevée.", "Air flow resistivity of the wool (Delany and Bazley 1970): the more it is packed, the higher it is.")));
                r.push(p(&format!("silencer.{n}.thickness"), "Conduits", &tf!("{n} : épaisseur de laine", "{n}: wool thickness"), "mm", 1e3, 5e-3, 100e-3, Rebuild, t!("Épaisseur de laine autour du tube perforé.", "Thickness of the wool around the perforated tube.")));
            }
        }
        for (li, l) in d.links.iter().enumerate() {
            if let crate::engine::ducts::DuctLink::Valve { a, .. } = l {
                let name = &d.pipes[a.pipe].name;
                r.push(p(&format!("valve.{name}.threshold"), "Turbo", &tf!("Seuil d'ouverture ({name})", "Opening threshold ({name})"), "bar", 1e-5, 0.0, 3e5, Rebuild, t!("Différence de pression à laquelle la vanne commence à s'ouvrir (wastegate : pression de suralimentation visée ; décharge : écart suralimentation − collecteur).", "Pressure difference at which the valve starts to open (wastegate: target boost; blow-off: boost − manifold difference).")));
                if d.vent_mouth(li).is_some() {
                    let kinds = [t!("à l'air libre", "to the atmosphere"), t!("recyclée", "recirculated"), t!("sans vanne", "no valve")];
                    r.push(ParamSpec { apply: Hot, ..choice(&format!("valve.{name}.discharge"), "Turbo", &tf!("Type de décharge ({name})", "Discharge type ({name})"), &kinds, t!("Au lâcher des gaz. À l'air libre : « pschhh ». Recyclée : souffle étouffé, renvoyé vers l'admission (seul le son change, le gaz simulé sort toujours à l'air libre). Sans vanne : elle reste fermée et le compresseur pompe, « stu-tu-tu ».", "When the throttle closes. To the atmosphere: “pschhh”. Recirculated: muffled rush, sent back to the intake (only the sound changes, the simulated gas still leaves to the atmosphere). No valve: it stays closed and the compressor surges, “stu-tu-tu”.")) });
                }
            }
            if let crate::engine::ducts::DuctLink::Orifice { a, .. } = l {
                let name = &d.pipes[a.pipe].name;
                r.push(p(&format!("orifice.{name}.diameter"), "Conduits", &tf!("Restriction après {name}", "Restriction after {name}"), "mm", 1e3, 2e-3, 200e-3, Rebuild, t!("Diamètre de la restriction fixe (silencieux, chicane).", "Diameter of the fixed restriction (silencer, baffle).")));
            }
        }
    }
    r
}

/// Splits `kind.name.field` (pipe, volume and orifice parameters).
fn pipe_name(id: &str) -> Option<(&str, &str, &str)> {
    let (kind, rest) = id.split_once('.')?;
    let (name, field) = rest.rsplit_once('.')?;
    Some((kind, name, field))
}

/// Reads a parameter (SI) from a configuration.
pub fn get(cfg: &EngineConfig, id: &str) -> Option<f64> {
    Some(match id {
        "controls.throttle" => cfg.throttle,
        "controls.idle_throttle" => cfg.idle_throttle,
        "engine.cylinders" => cfg.cylinders.len() as f64,
        "engine.arrangement" => match cfg.arrangement {
            Arrangement::Inline => 0.0,
            Arrangement::V { .. } => 1.0,
            Arrangement::Flat => 2.0,
        },
        "engine.bank_angle" => if let Arrangement::V { bank_angle } = cfg.arrangement { bank_angle } else { return None },
        "engine.crank" => firing::crank_index(cfg) as f64,
        id if id.starts_with("crank.") || id.starts_with("firing.") => {
            let c = crank_cylinder(cfg, id)?;
            if id.starts_with("crank.") { firing::crank_phase(cfg, c) } else { cfg.cylinders[c].firing_angle }
        }
        "mixture.fuel" => cfg.fuel.index() as f64,
        "fuel_system.type" => conversion::fuel_system_index(&cfg.fuel_system.kind) as f64,
        "ignition.advance" => cfg.advance,
        "ignition.cranking_advance" => cfg.cranking_advance,
        "ignition.rev_limit" => cfg.rev_limit.min(20_000.0 / RPM),
        "ignition.n_plugs" => cfg.layout.plugs.len() as f64,
        id if id.starts_with("plug.") => {
            let (k, axis) = plug_id(id)?;
            let pl = cfg.layout.plugs.get(k)?;
            if axis { pl.y.si() } else { pl.x.si() }
        }
        "ignition.cyclic_variability" => cfg.cyclic_variability,
        "charge_motion.model" => f64::from(cfg.charge_motion.enabled),
        "mixture.dissociation" => f64::from(cfg.dissociation),
        "ignition.flame_speed_constant" => cfg.flame_constant,
        "ignition.unburned_fuel" => cfg.unburned_fuel,
        "friction.constant" => cfg.friction.a,
        "friction.peak_pressure" => cfg.friction.b,
        "friction.speed" => cfg.friction.c,
        "friction.speed_squared" => cfg.friction.d,
        "charge_motion.tumble" => cfg.charge_motion.tumble,
        "charge_motion.swirl" => cfg.charge_motion.swirl,
        id if id.starts_with("ecu.") => {
            let e = &cfg.ecu;
            let on = |b: bool| f64::from(u8::from(b));
            match id {
                "ecu.enabled" => on(e.enabled),
                "ecu.closed_loop" => on(e.closed_loop),
                "ecu.learning" => on(e.learning),
                "ecu.gain" => e.gain,
                "ecu.limit" => e.limit,
                "ecu.learning_rate" => e.learning_rate,
                "ecu.switching" => on(e.sensor == crate::ecu::LambdaSensor::Switching),
                "ecu.sensor_time" => e.sensor_time,
                "ecu.sensor_heating" => e.sensor_heating,
                "ecu.injector_error" => e.injector_error,
                _ => return None,
            }
        }
        "mixture.octane" => cfg.octane,
        "mixture.phi" => cfg.phi,
        "starter.free_speed" => cfg.starter.free_speed,
        "starter.stall_torque" => cfg.starter.stall_torque,
        "starter.battery_voltage" => cfg.starter.battery_voltage,
        "starter.decompressor_lift" => if cfg.decompressor.enabled { cfg.decompressor.lift } else { 0.0 },
        "geometry.bore" => cfg.kin.bore.si(),
        "geometry.stroke" => cfg.kin.stroke.si(),
        "geometry.rod_length" => cfg.kin.rod_length.si(),
        "geometry.compression_ratio" => cfg.kin.compression_ratio,
        "chamber.dome_height" => cfg.chamber.dome_top(),
        "valves.n_intake" => cfg.layout.intake_valves().count() as f64,
        "valves.n_exhaust" => cfg.layout.exhaust_valves().count() as f64,
        "valves.intake_diameter" => cfg.layout.intake_valves().next()?.head_diameter.si(),
        "valves.exhaust_diameter" => cfg.layout.exhaust_valves().next()?.head_diameter.si(),
        "ignition.plug_hole_diameter" => cfg.layout.plug_hole_diameter.si(),
        "valves.intake_angle" | "valves.exhaust_angle" => match cfg.chamber.roof {
            crate::head::chamber::RoofShape::PentRoof { intake_angle, exhaust_angle } if cfg.two_stroke.is_none() => {
                if id == "valves.intake_angle" { intake_angle.si() } else { exhaust_angle.si() }
            }
            _ => return None,
        },
        "valves.intake_opening" => cfg.intake_law.opening.si(),
        "valves.intake_duration" => cfg.intake_law.duration.si(),
        "valves.intake_max_lift" => cfg.intake_law.max_lift.si(),
        "valves.exhaust_opening" => cfg.exhaust_law.opening.si(),
        "valves.exhaust_duration" => cfg.exhaust_law.duration.si(),
        "valves.exhaust_max_lift" => cfg.exhaust_law.max_lift.si(),
        "inertia.flywheel" => cfg.crank.j0,
        "thermal.ambient_temperature" => cfg.ambient_temperature,
        "thermal.acceleration" => cfg.thermal_acceleration,
        "simulation.rate_multiplier" => cfg.rate_multiplier,
        "simulation.cell_scale" => cfg.cell_scale,
        "simulation.precision" => f64::from(u8::from(cfg.precision)),
        "heat.surface_split" => f64::from(u8::from(cfg.surface_split.is_some())),
        "simulation.double_precision" => f64::from(u8::from(cfg.double_precision)),
        "simulation.multirate" => f64::from(u8::from(cfg.multirate)),
        "simulation.valve_substeps" => f64::from(u8::from(cfg.valve_substeps)),
        "simulation.threads" => cfg.threads as f64,
        "simulation.thermal_step" => cfg.thermal_step,
        "mixture.misfire" => f64::from(u8::from(cfg.misfire)),
        "diesel.cetane" => cfg.diesel.cetane,
        "diesel.premixed_duration" => cfg.diesel.premixed_duration,
        "diesel.mixing_constant" => cfg.diesel.ebu_constant,
        "mixture.duct_combustion" => f64::from(u8::from(cfg.duct_combustion)),
        id if id.starts_with("fuel_system.") => fuel_get(cfg, id)?,
        "two_stroke.crankcase_compression_ratio" => {
            let ts = cfg.two_stroke.as_ref()?;
            (ts.crankcase.v_min + cfg.kin.displacement()) / ts.crankcase.v_min
        }
        id if id.starts_with("port.") && id.ends_with(".opens") => {
            let kind = port_kind(id)?;
            let ts = cfg.two_stroke.as_ref()?;
            let q = ts.ports.iter().find(|q| q.kind == kind)?;
            let a = crate::twostroke::angle_at_distance(&cfg.kin, q.open_at);
            if kind == crate::twostroke::PortKind::Intake { std::f64::consts::TAU - a } else { a }
        }
        _ => {
            let (kind, name, field) = pipe_name(id)?;
            let d = cfg.ducts.as_ref()?;
            match (kind, field) {
                ("pipe", "length") => d.pipes.iter().find(|p| p.name == name)?.length,
                ("pipe", "diameter") => {
                    let p = d.pipes.iter().find(|p| p.name == name)?;
                    0.5 * (p.d_left + p.d_right)
                }
                ("volume", "volume") => d.volumes.iter().find(|v| v.name == name)?.volume,
                ("silencer", _) => {
                    let f = &d.perforates.iter().find(|f| d.pipes[f.pipe].name == name)?.perforate;
                    match field {
                        "porosity" => f.porosity,
                        "fibre" => f64::from(u8::from(f.absorbent.is_some())),
                        "resistivity" => f.absorbent?.resistivity,
                        "thickness" => f.absorbent?.thickness,
                        _ => return None,
                    }
                }
                ("orifice", "diameter") => {
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        crate::engine::ducts::DuctLink::Orifice { a, diameter, .. } if a.pipe == i => Some(*diameter),
                        _ => None,
                    })?
                }
                ("valve", "threshold") => {
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        crate::engine::ducts::DuctLink::Valve { a, threshold, .. } if a.pipe == i => Some(*threshold),
                        _ => None,
                    })?
                }
                ("valve", "discharge") => {
                    let i = d.pipes.iter().position(|p| p.name == name)?;
                    d.links.iter().find_map(|l| match l {
                        crate::engine::ducts::DuctLink::Valve { a, discharge, .. } if a.pipe == i => Some(*discharge as usize as f64),
                        _ => None,
                    })?
                }
                _ => return None,
            }
        }
    })
}

/// Cylinder (0-based, not the first) of a `crank.<k>` or `firing.<k>` id.
fn crank_cylinder(cfg: &EngineConfig, id: &str) -> Option<usize> {
    let k: usize = id.split_once('.')?.1.parse().ok()?;
    (2..=cfg.cylinders.len()).contains(&k).then(|| k - 1)
}

/// Plug index (0-based) and axis (false: x, true: y) of a `plug.<k>.<x|y>` id (k 1-based).
fn plug_id(id: &str) -> Option<(usize, bool)> {
    let mut it = id.split('.');
    let (_, k, axis) = (it.next()?, it.next()?.parse::<usize>().ok()?, it.next()?);
    if k == 0 || it.next().is_some() {
        return None;
    }
    match axis {
        "x" => Some((k - 1, false)),
        "y" => Some((k - 1, true)),
        _ => None,
    }
}

/// Port kind of a `port.<kind>.opens` id.
fn port_kind(id: &str) -> Option<crate::twostroke::PortKind> {
    use crate::twostroke::PortKind;
    Some(match id.split('.').nth(1)? {
        "exhaust" => PortKind::Exhaust,
        "transfer" => PortKind::Transfer,
        "intake" => PortKind::Intake,
        _ => return None,
    })
}

/// Fuel-system parameter (SI), if it applies to the configuration's fuel system.
fn fuel_get(cfg: &EngineConfig, id: &str) -> Option<f64> {
    use crate::fuel::FuelSystemKind as K;
    let fs = &cfg.fuel_system;
    let carb = if let K::Carburettor(k) = &fs.kind { Some(k) } else { None };
    Some(match id {
        "fuel_system.main_jet" => carb?.main_jet,
        "fuel_system.idle_jet" => carb?.idle_jet,
        "fuel_system.idle_screw" => carb?.idle_screw,
        "fuel_system.float_head" => carb?.float_head,
        "fuel_system.pump_volume" => carb?.pump_volume,
        "fuel_system.start_of_injection" => fs.start_of_injection,
        "fuel_system.rail_pressure" => fs.rail_pressure,
        "fuel_system.dead_time" => fs.injector.dead_time,
        "fuel_system.injector_flow" => fs.injector.static_flow / cfg.fuel.rho_liquid,
        "fuel_system.film_fraction" => fs.film.x,
        "fuel_system.film_time_constant" => fs.film.tau,
        "fuel_system.fuel_cut" => f64::from(u8::from(fs.fuel_cut)),
        "fuel_system.fuel_cut_speed" => fs.fuel_cut_speed,
        "fuel_system.full_load_quantity" => fs.quantity.as_ref()?.full_load,
        "fuel_system.smoke_lambda" => fs.quantity.as_ref()?.smoke_lambda,
        _ => return None,
    })
}

/// Writes a fuel-system parameter (SI).
fn fuel_set(cfg: &mut EngineConfig, id: &str, v: f64) -> Result<(), String> {
    use crate::fuel::FuelSystemKind as K;
    let rho = cfg.fuel.rho_liquid;
    let fs = &mut cfg.fuel_system;
    let mut carb = |f: &mut dyn FnMut(&mut crate::fuel::Carburettor)| match &mut fs.kind {
        K::Carburettor(k) => {
            f(k);
            Ok(())
        }
        _ => Err(format!("'{id}' needs a carburettor")),
    };
    match id {
        "fuel_system.main_jet" => carb(&mut |k| k.main_jet = v.max(0.0))?,
        "fuel_system.idle_jet" => carb(&mut |k| k.idle_jet = v.max(0.0))?,
        "fuel_system.idle_screw" => carb(&mut |k| k.idle_screw = v.max(0.0))?,
        "fuel_system.float_head" => carb(&mut |k| k.float_head = v.max(0.0))?,
        "fuel_system.pump_volume" => carb(&mut |k| k.pump_volume = v.max(0.0))?,
        "fuel_system.start_of_injection" => fs.start_of_injection = v.rem_euclid(4.0 * std::f64::consts::PI),
        "fuel_system.rail_pressure" => fs.rail_pressure = v.max(0.0),
        "fuel_system.dead_time" => fs.injector.dead_time = v.max(0.0),
        "fuel_system.injector_flow" => fs.injector.static_flow = v.max(0.0) * rho,
        "fuel_system.film_fraction" => fs.film.x = v.clamp(0.0, 0.95),
        "fuel_system.film_time_constant" => fs.film.tau = v.max(1e-4),
        "fuel_system.fuel_cut" => fs.fuel_cut = v >= 0.5,
        "fuel_system.fuel_cut_speed" => fs.fuel_cut_speed = v.max(0.0),
        "fuel_system.full_load_quantity" => fs.quantity.as_mut().ok_or("no quantity control")?.full_load = v.max(0.0),
        "fuel_system.smoke_lambda" => fs.quantity.as_mut().ok_or("no quantity control")?.smoke_lambda = v.max(1.0),
        _ => return Err(format!("unknown parameter '{id}'")),
    }
    Ok(())
}

/// Checks that the clearance volume fits the chamber and that a piston dome clears the plugs at TDC.
fn check_chamber(c: &EngineConfig) -> Result<(), String> {
    let vc = c.kin.clearance_volume();
    let gap = c.chamber.gap_for_volume(vc).ok_or_else(|| crate::engine::config::clearance_message(&c.chamber, vc))?;
    for p in &c.layout.plugs {
        if !c.chamber.contains(c.chamber.plug_point(p.x.si(), p.y.si(), p.protrusion.si()), gap) {
            return Err("the piston dome hits the spark plug at TDC: lower the dome or the compression ratio".into());
        }
    }
    Ok(())
}

/// Writes a parameter (SI) into a configuration and re-derives what depends on it.
pub fn set(cfg: &mut EngineConfig, id: &str, v: f64) -> Result<(), String> {
    let kin = |cfg: &EngineConfig, bore: f64, stroke: f64, rod: f64, cr: f64| {
        SliderCrank::new(Length::new(bore), Length::new(stroke), Length::new(rod), cfg.kin.pin_offset, cr).map_err(|e| e.to_string())
    };
    match id {
        "controls.throttle" => cfg.throttle = v.clamp(0.0, 1.0),
        "controls.idle_throttle" => cfg.idle_throttle = v.clamp(0.0, 1.0),
        "engine.cylinders" => conversion::set_cylinders(cfg, v.round().max(0.0) as usize, cfg.arrangement)?,
        "engine.arrangement" => {
            let a = match v.round() as i64 {
                1 if matches!(cfg.arrangement, Arrangement::V { .. }) => cfg.arrangement,
                1 => Arrangement::V { bank_angle: std::f64::consts::FRAC_PI_2 },
                2 => Arrangement::Flat,
                _ => Arrangement::Inline,
            };
            conversion::set_cylinders(cfg, cfg.cylinders.len(), a)?;
        }
        "engine.bank_angle" => firing::set_bank_angle(cfg, v)?,
        "engine.crank" => firing::set_crank(cfg, v.round().max(0.0) as usize),
        id if id.starts_with("crank.") || id.starts_with("firing.") => {
            let c = crank_cylinder(cfg, id).ok_or_else(|| format!("unknown parameter '{id}'"))?;
            if id.starts_with("crank.") { firing::set_crank_phase(cfg, c, v) } else { firing::set_firing_angle(cfg, c, v) }
        }
        "mixture.fuel" => conversion::set_fuel(cfg, v.round().max(0.0) as usize)?,
        "fuel_system.type" => conversion::set_fuel_system(cfg, v.round().max(0.0) as usize)?,
        "mixture.misfire" => cfg.misfire = v >= 0.5,
        id if id.starts_with("plug.") => {
            let (k, axis) = plug_id(id).ok_or_else(|| format!("unknown parameter '{id}'"))?;
            let mut c = cfg.clone();
            let pl = c.layout.plugs.get_mut(k).ok_or("no such spark plug")?;
            if axis { pl.y = Length::new(v) } else { pl.x = Length::new(v) }
            c.layout.validate(c.min_bridge).map_err(|e| e.to_string())?;
            check_chamber(&c)?;
            *cfg = c;
        }
        "diesel.cetane" => cfg.diesel.cetane = v,
        "diesel.premixed_duration" => cfg.diesel.premixed_duration = v.max(1e-3),
        "diesel.mixing_constant" => cfg.diesel.ebu_constant = v.max(0.0),
        "mixture.duct_combustion" => cfg.duct_combustion = v >= 0.5,
        id if id.starts_with("fuel_system.") => fuel_set(cfg, id, v)?,
        "two_stroke.crankcase_compression_ratio" => {
            let kin = cfg.kin;
            let ts = cfg.two_stroke.as_mut().ok_or("not a two-stroke engine")?;
            ts.crankcase = crate::twostroke::Crankcase::from_ratio(&kin, v);
        }
        id if id.starts_with("port.") && id.ends_with(".opens") => {
            let kind = port_kind(id).ok_or("unknown port")?;
            let kin = cfg.kin;
            let ts = cfg.two_stroke.as_mut().ok_or("not a two-stroke engine")?;
            for q in ts.ports.iter_mut().filter(|q| q.kind == kind) {
                // Same width and corners; fully open at BDC (inlet: at TDC) again.
                *q = crate::twostroke::Port::from_timing(&kin, kind, q.count, q.width, v, None, q.r_lead, q.r_trail, q.cd);
            }
        }
        "ignition.advance" => cfg.advance = v,
        "ignition.cranking_advance" => cfg.cranking_advance = v,
        "ignition.rev_limit" => cfg.rev_limit = v,
        "ignition.cyclic_variability" => cfg.cyclic_variability = v.max(0.0),
        "charge_motion.model" => cfg.charge_motion.enabled = v > 0.5,
        "mixture.dissociation" => cfg.dissociation = v > 0.5,
        "ignition.flame_speed_constant" => cfg.flame_constant = v,
        "ignition.unburned_fuel" => cfg.unburned_fuel = v,
        "friction.constant" => cfg.friction.a = v,
        "friction.peak_pressure" => cfg.friction.b = v,
        "friction.speed" => cfg.friction.c = v,
        "friction.speed_squared" => cfg.friction.d = v,
        "charge_motion.tumble" => cfg.charge_motion.tumble = v,
        "charge_motion.swirl" => cfg.charge_motion.swirl = v,
        "mixture.octane" => cfg.octane = v,
        "mixture.phi" => cfg.phi = v,
        "starter.free_speed" => cfg.starter.free_speed = v,
        "starter.stall_torque" => cfg.starter.stall_torque = v,
        "starter.battery_voltage" => cfg.starter.battery_voltage = v,
        "starter.decompressor_lift" => {
            cfg.decompressor.enabled = v > 0.0;
            if v > 0.0 {
                cfg.decompressor.lift = v;
            }
        }
        "geometry.bore" | "geometry.stroke" | "geometry.rod_length" | "geometry.compression_ratio" => {
            let (mut b, mut s, mut r, mut cr) = (cfg.kin.bore.si(), cfg.kin.stroke.si(), cfg.kin.rod_length.si(), cfg.kin.compression_ratio);
            match id {
                "geometry.bore" => b = v,
                "geometry.stroke" => s = v,
                "geometry.rod_length" => r = v,
                _ => cr = v,
            }
            let k = kin(cfg, b, s, r, cr)?;
            let mut c = cfg.clone();
            c.kin = k;
            c.chamber.bore = c.kin.bore;
            check_chamber(&c)?;
            if id == "geometry.bore" {
                c.layout.bore = c.kin.bore;
                let (ni, ne, np) = (c.layout.intake_valves().count(), c.layout.exhaust_valves().count(), c.layout.plugs.len());
                c = c.with_counts(ni, ne, np).map_err(|e| e.to_string())?;
            }
            *cfg = c;
        }
        "chamber.dome_height" => {
            use crate::head::chamber::PistonCrown;
            if matches!(cfg.chamber.crown, PistonCrown::Bowl { .. }) {
                return Err("the piston has a bowl, not a dome".into());
            }
            let mut c = cfg.clone();
            c.chamber.crown = if v > 0.0 {
                PistonCrown::Dome { height: Length::new(v.min(c.chamber.max_roof_height())) }
            } else {
                PistonCrown::Flat
            };
            check_chamber(&c)?;
            *cfg = c;
        }
        "ignition.n_plugs" if cfg.two_stroke.is_some() => {
            // No valves: plugs on a circle of a quarter bore around the axis (one plug: central).
            let n = (v.round().max(1.0) as usize).min(4);
            let template = cfg.layout.plugs[0];
            let r = if n == 1 { 0.0 } else { 0.25 * cfg.kin.bore.si() };
            cfg.layout.plugs = (0..n)
                .map(|k| {
                    let a = std::f64::consts::TAU * k as f64 / n as f64;
                    crate::head::layout::SparkPlug { x: Length::new(r * a.cos()), y: Length::new(r * a.sin()), ..template }
                })
                .collect();
        }
        "valves.n_intake" | "valves.n_exhaust" | "ignition.n_plugs" => {
            let (mut ni, mut ne, mut np) = (cfg.layout.intake_valves().count(), cfg.layout.exhaust_valves().count(), cfg.layout.plugs.len());
            let n = v.round().max(0.0) as usize;
            match id {
                "valves.n_intake" => ni = n,
                "valves.n_exhaust" => ne = n,
                _ => np = n,
            }
            *cfg = cfg.with_counts(ni, ne, np).map_err(|e| e.to_string())?;
        }
        "valves.intake_diameter" | "valves.exhaust_diameter" | "ignition.plug_hole_diameter" => {
            use crate::flow::valve::ValveKind;
            let mut c = cfg.clone();
            let d = Length::new(v);
            if id == "ignition.plug_hole_diameter" {
                c.layout.plug_hole_diameter = d;
            } else {
                let kind = if id == "valves.intake_diameter" { ValveKind::Intake } else { ValveKind::Exhaust };
                for valve in c.layout.valves.iter_mut().filter(|x| x.kind == kind) {
                    // The stem follows the head in the same proportion.
                    valve.stem_diameter = valve.stem_diameter * (v / valve.head_diameter.si());
                    valve.head_diameter = d;
                }
            }
            // In place if every bridge holds, otherwise the head is laid out again.
            if c.layout.validate(c.min_bridge).is_err() {
                let (ni, ne, np) = (c.layout.intake_valves().count(), c.layout.exhaust_valves().count(), c.layout.plugs.len());
                c = c.with_counts(ni, ne, np).map_err(|e| e.to_string())?;
            }
            check_chamber(&c)?;
            *cfg = c;
        }
        "valves.intake_angle" | "valves.exhaust_angle" => {
            use crate::head::chamber::{PistonCrown, RoofShape};
            if !(1f64.to_radians()..=60f64.to_radians()).contains(&v) {
                return Err("the valve angle must be between 1 and 60°".into());
            }
            let mut c = cfg.clone();
            match &mut c.chamber.roof {
                RoofShape::PentRoof { intake_angle, exhaust_angle } if c.two_stroke.is_none() => {
                    *(if id == "valves.intake_angle" { intake_angle } else { exhaust_angle }) = Angle::new(v);
                }
                _ => return Err("the valve angles need a pent roof".into()),
            }
            // The dome stays under the new roof.
            let top = c.chamber.max_roof_height();
            if let PistonCrown::Dome { height } = &mut c.chamber.crown {
                *height = Length::new(height.si().min(top));
            }
            crate::engine::config::check_ridge(&c.chamber, &c.layout).map_err(|e| e.to_string())?;
            check_chamber(&c)?;
            *cfg = c;
        }
        "valves.intake_opening" => cfg.intake_law.opening = Angle::new(v),
        "valves.intake_duration" => cfg.intake_law.duration = Angle::new(v),
        "valves.intake_max_lift" => cfg.intake_law.max_lift = Length::new(v),
        "valves.exhaust_opening" => cfg.exhaust_law.opening = Angle::new(v),
        "valves.exhaust_duration" => cfg.exhaust_law.duration = Angle::new(v),
        "valves.exhaust_max_lift" => cfg.exhaust_law.max_lift = Length::new(v),
        "inertia.flywheel" => cfg.crank.j0 = v,
        "ecu.enabled" => cfg.ecu.enabled = v >= 0.5,
        "ecu.closed_loop" => cfg.ecu.closed_loop = v >= 0.5,
        "ecu.learning" => cfg.ecu.learning = v >= 0.5,
        "ecu.gain" => cfg.ecu.gain = v,
        "ecu.limit" => cfg.ecu.limit = v,
        "ecu.learning_rate" => cfg.ecu.learning_rate = v,
        "ecu.switching" => cfg.ecu.sensor = if v >= 0.5 { crate::ecu::LambdaSensor::Switching } else { crate::ecu::LambdaSensor::Wideband },
        "ecu.sensor_time" => cfg.ecu.sensor_time = v.max(1e-3),
        "ecu.sensor_heating" => cfg.ecu.sensor_heating = v,
        "ecu.injector_error" => cfg.ecu.injector_error = v,
        "thermal.ambient_temperature" => cfg.ambient_temperature = v,
        "thermal.acceleration" => cfg.thermal_acceleration = v.max(1.0),
        "simulation.rate_multiplier" => cfg.rate_multiplier = crate::engine::config::snap_rate(v),
        "simulation.cell_scale" => cfg.cell_scale = v.clamp(crate::engine::config::MIN_CELL_SCALE, crate::engine::config::MAX_CELL_SCALE),
        "simulation.precision" => cfg.apply_precision(v >= 0.5),
        "heat.surface_split" => cfg.surface_split = (v >= 0.5).then_some(crate::engine::config::SURFACE_SPLIT_LITERATURE),
        "simulation.double_precision" => cfg.double_precision = v >= 0.5,
        "simulation.multirate" => cfg.multirate = v >= 0.5,
        "simulation.valve_substeps" => cfg.valve_substeps = v >= 0.5,
        "simulation.threads" => cfg.threads = v.round().clamp(0.0, 16.0) as usize,
        "simulation.thermal_step" => cfg.thermal_step = v.clamp(1e-5, 1e-2),
        _ => {
            let (kind, name, field) = pipe_name(id).ok_or_else(|| format!("unknown parameter '{id}'"))?;
            let d = cfg.ducts.as_mut().ok_or("no ducts")?;
            match (kind, field) {
                ("pipe", "length") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or("unknown pipe")?;
                    // A silencer keeps its perforated share of the pipe.
                    let k = v / d.pipes[i].length;
                    for f in d.perforates.iter_mut().filter(|f| f.pipe == i) {
                        f.range = (f.range.0 * k, f.range.1 * k);
                    }
                    d.pipes[i].length = v;
                }
                ("silencer", _) => {
                    let pipes = &d.pipes;
                    let f = &mut d.perforates.iter_mut().find(|f| pipes[f.pipe].name == name).ok_or("unknown silencer")?.perforate;
                    match (field, &mut f.absorbent) {
                        ("porosity", _) => f.porosity = v,
                        ("fibre", a) => *a = (v >= 0.5).then(|| a.unwrap_or(crate::engine::ducts::SILENCER_FIBRE)),
                        ("resistivity", Some(a)) => a.resistivity = v,
                        ("thickness", Some(a)) => a.thickness = v,
                        _ => return Err(format!("'{id}' needs a silencer with fibre")),
                    }
                }
                ("pipe", "diameter") => {
                    let p = d.pipes.iter_mut().find(|p| p.name == name).ok_or("unknown pipe")?;
                    let k = v / (0.5 * (p.d_left + p.d_right));
                    p.d_left *= k;
                    p.d_right *= k;
                }
                ("volume", "volume") => d.volumes.iter_mut().find(|x| x.name == name).ok_or("unknown volume")?.volume = v,
                ("orifice", "diameter") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or("unknown pipe")?;
                    for l in &mut d.links {
                        if let crate::engine::ducts::DuctLink::Orifice { a, diameter, .. } = l {
                            if a.pipe == i {
                                *diameter = v;
                            }
                        }
                    }
                }
                ("valve", "threshold") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or("unknown pipe")?;
                    for l in &mut d.links {
                        if let crate::engine::ducts::DuctLink::Valve { a, threshold, .. } = l {
                            if a.pipe == i {
                                *threshold = v.max(0.0);
                            }
                        }
                    }
                }
                ("valve", "discharge") => {
                    let i = d.pipes.iter().position(|p| p.name == name).ok_or("unknown pipe")?;
                    d.set_discharge(i, crate::engine::ducts::Discharge::from_index(v.max(0.0).round() as usize));
                }
                _ => return Err(format!("unknown parameter '{id}'")),
            }
        }
    }
    Ok(())
}

/// Applies a [`ApplyKind::Hot`] parameter to a running engine (its configuration copy and the live
/// state that mirrors it). Returns false if the parameter needs a rebuild or is unknown.
pub fn apply_hot(e: &mut Engine, id: &str, v: f64) -> bool {
    let hot = registry(&e.cfg).iter().any(|s| s.id == id && s.apply == ApplyKind::Hot);
    if !hot || set(&mut e.cfg, id, v).is_err() {
        return false;
    }
    match id {
        "controls.throttle" => {
            if let Some(d) = &mut e.ducts {
                d.throttle = e.cfg.throttle;
            }
        }
        "controls.idle_throttle" => {
            if let Some(d) = &mut e.ducts {
                d.idle = e.cfg.idle_throttle;
            }
        }
        "mixture.duct_combustion" => {
            let lim = e.cfg.duct_combustion.then(|| crate::combustion::flammability::phi_limits(&e.gas));
            if let Some(d) = &mut e.ducts {
                d.flame_limits = lim;
            }
        }
        "starter.free_speed" => e.starter.free_speed = e.cfg.starter.free_speed,
        "starter.stall_torque" => e.starter.stall_torque = e.cfg.starter.stall_torque,
        "starter.battery_voltage" => e.starter.battery_voltage = e.cfg.starter.battery_voltage,
        "simulation.threads" => e.set_threads(e.cfg.threads),
        "thermal.acceleration" => {
            e.walls.net.set_capacity_scale(e.cfg.thermal_acceleration);
            if let Some(d) = &mut e.ducts {
                d.set_capacity_scale(e.cfg.thermal_acceleration);
            }
        }
        _ => {
            // Type of discharge of a blow-off valve: the running ducts have their own copy.
            if let (Some(("valve", name, "discharge")), Some(d)) = (pipe_name(id), &mut e.ducts) {
                if let Some(i) = d.sys.pipes.iter().position(|p| p.name == name) {
                    d.sys.set_discharge(i, crate::engine::ducts::Discharge::from_index(v.max(0.0).round() as usize));
                }
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> EngineConfig {
        EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_si_ducts.toml")).unwrap()
    }

    #[test]
    fn valve_size_keeps_the_plug_in_place_or_is_refused() {
        let mut c = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si.toml")).unwrap();
        let (plug, valve) = (c.layout.plugs[0], c.layout.valves[0]);
        // Smaller valves: nothing else moves, the plug gains room.
        set(&mut c, "valves.intake_diameter", 28e-3).unwrap();
        assert!((get(&c, "valves.intake_diameter").unwrap() - 28e-3).abs() < 1e-12);
        assert_eq!(c.layout.plugs[0], plug);
        assert_eq!((c.layout.valves[0].x, c.layout.valves[0].y), (valve.x, valve.y));
        assert!(c.layout.valves[0].stem_diameter.si() < valve.stem_diameter.si());
        assert!((get(&c, "valves.exhaust_diameter").unwrap() - 27e-3).abs() < 1e-12, "the other side is unchanged");
        // Far too large for the bore: refused, configuration untouched.
        let before = c.layout.clone();
        assert!(set(&mut c, "valves.intake_diameter", 60e-3).is_err());
        assert_eq!(c.layout, before);
        c.layout.validate(c.min_bridge).unwrap();
    }

    #[test]
    fn registry_is_consistent_and_readable() {
        let c = cfg();
        let r = registry(&c);
        let mut ids: Vec<_> = r.iter().map(|p| p.id.clone()).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), r.len(), "duplicate ids");
        for p in &r {
            assert!(p.min < p.max, "{}", p.id);
            let v = get(&c, &p.id).unwrap_or_else(|| panic!("get {}", p.id));
            assert!(v.is_finite(), "{}", p.id);
        }
        assert!(r.iter().any(|p| p.id == "pipe.header.length"));
        // Fuel parameters follow the fuel system.
        assert!(!r.iter().any(|p| p.id == "fuel_system.main_jet"));
        let carb = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_si_carb.toml")).unwrap();
        let rc = registry(&carb);
        for p in rc.iter().filter(|p| p.id.starts_with("fuel_system.")) {
            assert!(get(&carb, &p.id).unwrap().is_finite(), "{}", p.id);
        }
        let mut c2 = carb.clone();
        set(&mut c2, "fuel_system.main_jet", 1.3e-3).unwrap();
        assert!((get(&c2, "fuel_system.main_jet").unwrap() - 1.3e-3).abs() < 1e-15);
        assert!(set(&mut c.clone(), "fuel_system.main_jet", 1e-3).is_err());
        let pfi = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si.toml")).unwrap();
        assert!(registry(&pfi).iter().any(|p| p.id == "fuel_system.start_of_injection"));
        // Turbo: valve thresholds.
        let tb = EngineConfig::from_toml(include_str!("../../../presets/inline4_4t_si_turbo.toml")).unwrap();
        let rt = registry(&tb);
        assert!((get(&tb, "valve.wg_pipe.threshold").unwrap() - 0.7e5).abs() < 1e-6);
        for p in &rt {
            assert!(get(&tb, &p.id).unwrap_or_else(|| panic!("get {}", p.id)).is_finite(), "{}", p.id);
        }
        // Diesel: no spark parameters, combustion and quantity parameters instead.
        let dsl = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_4t_diesel.toml")).unwrap();
        let rd = registry(&dsl);
        assert!(!rd.iter().any(|p| p.id == "ignition.advance"));
        for p in &rd {
            assert!(get(&dsl, &p.id).unwrap_or_else(|| panic!("get {}", p.id)).is_finite(), "{}", p.id);
        }
        // Two-stroke: no valve parameters, port timings instead.
        let ts = EngineConfig::from_toml(include_str!("../../../presets/single_cylinder_2t_125_gp.toml")).unwrap();
        let rt = registry(&ts);
        assert!(!rt.iter().any(|p| p.id.starts_with("valves.")));
        for p in &rt {
            assert!(get(&ts, &p.id).unwrap_or_else(|| panic!("get {}", p.id)).is_finite(), "{}", p.id);
        }
        assert!((get(&ts, "port.exhaust.opens").unwrap().to_degrees() - 81.0).abs() < 1e-6);
        assert!((get(&ts, "port.intake.opens").unwrap().to_degrees() - 262.0).abs() < 1e-6);
        assert!((get(&ts, "two_stroke.crankcase_compression_ratio").unwrap() - 1.5).abs() < 1e-12);
        let mut ts2 = ts.clone();
        set(&mut ts2, "port.exhaust.opens", 85f64.to_radians()).unwrap();
        assert!((get(&ts2, "port.exhaust.opens").unwrap().to_degrees() - 85.0).abs() < 1e-6);
    }

    #[test]
    fn set_rederives_dependent_data() {
        let mut c = cfg();
        set(&mut c, "geometry.stroke", 0.09).unwrap();
        assert!((c.kin.displacement() - std::f64::consts::PI / 4.0 * 0.086 * 0.086 * 0.09).abs() < 1e-9);
        set(&mut c, "ignition.n_plugs", 2.0).unwrap();
        assert_eq!(c.layout.plugs.len(), 2);
        set(&mut c, "pipe.header.diameter", 0.05).unwrap();
        assert!((get(&c, "pipe.header.diameter").unwrap() - 0.05).abs() < 1e-12);
        assert!(set(&mut c, "geometry.compression_ratio", 40.0).is_err());
        assert!(set(&mut c, "nope", 1.0).is_err());
    }

    #[test]
    fn spark_plug_moves_are_validated() {
        let mut c = cfg();
        let n = c.layout.plugs.len();
        assert!(n >= 1);
        let x0 = get(&c, "plug.1.x").unwrap();
        // A small move keeps every bridge.
        let y0 = get(&c, "plug.1.y").unwrap();
        set(&mut c, "plug.1.y", y0 + 0.5e-3).unwrap();
        assert!((get(&c, "plug.1.x").unwrap() - x0).abs() < 1e-15);
        // Onto a valve centre: rejected, configuration unchanged.
        let v = c.layout.valves[0];
        let before = c.clone();
        let mut trial = c.clone();
        let rx = set(&mut trial, "plug.1.x", v.x.si());
        let ry = set(&mut trial, "plug.1.y", v.y.si());
        assert!(rx.is_err() || ry.is_err(), "a plug on a valve centre must be rejected");
        let outside = 0.6 * c.kin.bore.si();
        assert!(set(&mut c, "plug.1.x", outside).is_err(), "outside the bore");
        assert_eq!(c.layout, before.layout);
        assert!(registry(&c).iter().any(|p| p.id == "plug.1.x"));
        assert!(get(&c, &format!("plug.{}.y", n + 1)).is_none());
    }

    #[test]
    fn piston_dome_allows_high_compression() {
        // 450 cc single: bore 97, stroke 60, CR 13.1 in the 18° pent-roof head of the preset.
        let mut c = cfg();
        let err = set(&mut c.clone(), "geometry.bore", 0.097).unwrap_err();
        assert!(err.contains("needs a piston dome of at least"), "{err}");
        set(&mut c, "chamber.dome_height", 11.5e-3).unwrap();
        set(&mut c, "geometry.bore", 0.097).unwrap();
        set(&mut c, "geometry.stroke", 0.060).unwrap();
        set(&mut c, "geometry.compression_ratio", 13.1).unwrap();
        assert!((get(&c, "chamber.dome_height").unwrap() - 11.5e-3).abs() < 1e-15);
        // A dome filling the roof leaves the clearance as a uniform gap (about 5 mm): the plug
        // (2 mm protrusion) clears it; at CR 40 the gap is 1.5 mm and the plug hits the piston.
        let mut full = c.clone();
        set(&mut full, "chamber.dome_height", c.chamber.max_roof_height()).unwrap();
        let err = set(&mut full, "geometry.compression_ratio", 40.0).unwrap_err();
        assert!(err.contains("spark plug"), "{err}");
        // Back to a flat crown: refused at CR 13.1, accepted at CR 7 (clearance 74 cc > roof 67 cc).
        assert!(set(&mut c.clone(), "chamber.dome_height", 0.0).is_err());
        set(&mut c, "geometry.compression_ratio", 7.0).unwrap();
        set(&mut c, "chamber.dome_height", 0.0).unwrap();
        assert_eq!(c.chamber.crown, crate::head::chamber::PistonCrown::Flat);
        assert!(registry(&c).iter().any(|p| p.id == "chamber.dome_height"));
    }

    #[test]
    fn valve_angles_shape_the_roof() {
        let deg = |x: f64| x.to_radians();
        let mut c = cfg();
        let (v0, gap0) = (c.chamber.roof_volume(), c.chamber.gap_for_volume(c.kin.clearance_volume()).unwrap());
        assert!((get(&c, "valves.intake_angle").unwrap() - deg(18.0)).abs() < 1e-12);
        set(&mut c, "valves.intake_angle", deg(12.0)).unwrap();
        assert!((get(&c, "valves.intake_angle").unwrap() - deg(12.0)).abs() < 1e-12);
        assert!((get(&c, "valves.exhaust_angle").unwrap() - deg(18.0)).abs() < 1e-12, "the other side is unchanged");
        // Flatter roof at the same compression ratio: the piston stops lower.
        assert!(c.chamber.roof_volume() < v0);
        assert!(c.chamber.gap_for_volume(c.kin.clearance_volume()).unwrap() > gap0);
        // Roof larger than the clearance volume: refused with the dome that would do, nothing changes.
        let before = c.clone();
        set(&mut c, "valves.exhaust_angle", deg(18.0)).unwrap();
        let mut tall = cfg();
        set(&mut tall, "valves.intake_angle", deg(19.0)).unwrap();
        let err = set(&mut tall, "valves.exhaust_angle", deg(30.0)).unwrap_err();
        assert!(err.contains("piston dome"), "{err}");
        assert_eq!(c.chamber, before.chamber);
        // Ridge over a valve centre: refused.
        let err = set(&mut c, "valves.intake_angle", deg(3.0)).unwrap_err();
        assert!(err.contains("ridge"), "{err}");
        assert_eq!(c.chamber, before.chamber);
        // A dome follows the roof down.
        set(&mut c, "geometry.compression_ratio", 9.0).unwrap();
        let top = c.chamber.max_roof_height();
        set(&mut c, "chamber.dome_height", top).unwrap();
        set(&mut c, "valves.exhaust_angle", deg(12.0)).unwrap();
        assert!(c.chamber.max_roof_height() < top);
        assert!((get(&c, "chamber.dome_height").unwrap() - c.chamber.max_roof_height()).abs() < 1e-12);
        // Flat heads and ported engines have no such setting.
        for text in [include_str!("../../../presets/single_cylinder_4t_diesel.toml"), include_str!("../../../presets/single_cylinder_2t_125_gp.toml")] {
            let mut c = EngineConfig::from_toml(text).unwrap();
            assert!(!registry(&c).iter().any(|p| p.id == "valves.intake_angle"));
            assert!(get(&c, "valves.intake_angle").is_none() && set(&mut c, "valves.intake_angle", deg(10.0)).is_err());
        }
        // Preset keys: one per side over the common one.
        let text = include_str!("../../../presets/single_cylinder_4t_si.toml").replace("roof_angle =", "exhaust_valve_angle = \"14 deg\"\nroof_angle =");
        let c = EngineConfig::from_toml(&text).unwrap();
        assert!((get(&c, "valves.intake_angle").unwrap() - deg(18.0)).abs() < 1e-12);
        assert!((get(&c, "valves.exhaust_angle").unwrap() - deg(14.0)).abs() < 1e-12);
    }

    /// The thread count changes live (no rebuild): results do not depend on it.
    #[test]
    fn thread_count_is_hot() {
        let mut e = Engine::new(cfg(), 2000.0 * std::f64::consts::TAU / 60.0).unwrap();
        assert!(apply_hot(&mut e, "simulation.threads", 2.0));
        assert_eq!(e.ducts.as_ref().unwrap().threads(), 2);
        assert_eq!(get(&e.cfg, "simulation.threads").unwrap(), 2.0);
        for _ in 0..50 {
            e.step().unwrap();
        }
        assert!(apply_hot(&mut e, "simulation.threads", 1.0));
        assert_eq!(e.ducts.as_ref().unwrap().threads(), 1);
        e.step().unwrap();
    }
}
