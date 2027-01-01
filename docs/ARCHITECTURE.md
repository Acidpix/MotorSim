# PistonForge — Document d'architecture (révision 2, à valider avant tout code)

## 0. Contexte

Le dossier `f:\Dev\MotorSim` est vide (Rust 1.100 installé, `gh` connecté au compte **Acidpix**).
Objectif : un simulateur de moteurs thermiques (4T essence, 2T, diesel, atmo/turbo) en Rust, animé en 2D,
dont **tout le son découle des grandeurs simulées**. La règle du projet impose un document d'architecture
avec équations et sources couvrant les 8 jalons, validé avant de coder.

**Ce plan est ce document.** Son approbation vaut validation de l'architecture. Ensuite :
1. copie mot pour mot dans `docs/ARCHITECTURE.md` ;
2. `git init`, `LICENSE` (GPL-3.0, texte officiel via `gh api licenses/gpl-3.0`), `.gitignore`, `README.md` ;
3. `gh repo create Acidpix/MotorSim --private --source . --push` ;
4. réalisation du **jalon 1**, commit, push, arrêt et présentation des résultats.
Un commit + push par jalon, arrêt après chacun.

Décisions prises : identifiants, commentaires et rustdoc **en anglais** ; ce document en français ;
dépôt privé ; licence GPL-3.0.

**Révision 2 (vos remarques) :**
- **vitesse de simulation réglable** pour observer le cycle complet : temps réel, ralenti jusqu'à 10⁻⁵,
  pause, pas à pas, retour au début d'un cycle (§8.2) ;
- **nombre de soupapes par cylindre** réglable, admission et échappement séparément (§4.4, §4.6) ;
- **nombre et position des bougies** réglables, avec un effet physique réel grâce à un modèle de front de
  flamme (§5.2) ;
- **thermique complète** : culasse, chemise, piston, soupapes, conduits d'admission et d'échappement,
  liquide de refroidissement, huile, échanges avec l'ambiance (§6).

Légende : **[S]** = simplification physique signalée ; **[SE]** = modèle semi-empirique (documenté, désactivable).
Les coefficients marqués « à vérifier » seront recopiés de la source primaire au moment du codage,
avec la référence en commentaire ; aucun coefficient n'entrera dans le code sans référence.

---

## 1. Conventions

- **Unités SI partout en interne** (Pa, K, kg, m, s, rad, J, W).
- **Types explicites** : module `sim_core::units` avec newtypes `#[repr(transparent)]` (`Pressure`, `Temperature`,
  `Mass`, `MassFlow`, `Length`, `Area`, `Volume`, `Angle`, `AngularVelocity`, `Energy`, `Power`, `Torque`,
  `HeatTransferCoeff`, `ThermalConductance`…), opérations dimensionnellement cohérentes seulement. Dans les
  boucles chaudes (solveur 1D), `f64` bruts documentés « SI » ; les newtypes protègent les API publiques et presets.
- **Presets TOML avec unités obligatoires** : `bore = "86 mm"`, `boost_target = "1.4 bar"`, `ivo = "-10 deg"`.
  Un nombre nu pour une grandeur dimensionnée est refusé.
- **Angles** : θ = 0 au PMH combustion du cylindre 1 ; cycle 4T = 720°, 2T = 360°.
- **Déterminisme** : mêmes preset + paramètres ⇒ sortie bit à bit identique, quel que soit le mode de vitesse.
- `f64` pour la physique (tests de conservation), `f32` pour l'audio en sortie.

## 2. Organisation du workspace

```
MotorSim/
├─ Cargo.toml                 (workspace, profil release lto="thin", codegen-units=1)
├─ crates/
│  ├─ sim-core/               physique pure : aucune dépendance UI, audio, 2D
│  │  ├─ src/ units, thermo/, kinematics, head/ (implantation soupapes et bougies, géométrie de
│  │  │  chambre), cylinder/, combustion/, thermal/, friction/, flow/, pipe/, network/,
│  │  │  twostroke/, diesel/, turbo/, crank, load, engine/, params/, preset/, telemetry/, sources/
│  │  ├─ tests/               validation (§15)
│  │  └─ benches/             criterion
│  ├─ sim-audio/              runtime (thread de simulation, modes de vitesse, points de reprise),
│  │                          rayonnement, modes de bloc, décimation, mixage, cpal, rtrb, WAV (hound)
│  └─ app/                    eframe/egui, egui_plot, vue 2D, réglages, banc, spectres
├─ presets/                   *.toml (un preset de référence par type de moteur)
└─ docs/ARCHITECTURE.md
```

Dépendances : `serde`, `toml`, `thiserror` (sim-core) ; `cpal`, `rtrb`, `hound`, `rubato` (sim-audio) ;
`eframe`, `egui_plot`, `realfft`, `rfd` (app) ; `criterion`. CI GitHub Actions : build + tests sur
**Linux et Windows** (je développe sous Windows, la CI garantit la priorité Linux). **macOS** :
`.github/workflows/macos.yml`, à la demande ou sur une étiquette `v*` (les minutes macOS coûtent dix fois celles
de Linux) ; mêmes contrôles, puis `tools/package_macos.sh` assemble `PistonForge.app` (Apple silicon et Intel), et
l'application est lancée depuis son paquet pour une capture d'écran.

**Indépendance 2D** : `sim-core` expose un `EngineSnapshot` (angle, position piston, levée de chaque soupape,
ouvertures de lumières, rayon et centres des fronts de flamme, températures des zones et des parois, cellules
de conduits, régime turbo…) et une géométrie abstraite en 3D (implantation des soupapes et bougies dans le
plan de culasse, positions des bouches pour le micro). Le dessin 2D est entièrement dans `app`.

## 3. Architecture logicielle

### 3.1 Composants combinables (traits)

| Axe | Trait | Variantes |
|---|---|---|
| Cycle | `CycleKind` | `FourStroke`, `TwoStroke` |
| Combustion | `CombustionModel` | `SparkFlame` (front de flamme, N bougies, défaut), `SparkWiebe`, `DieselDoubleWiebe`, `Motoring` |
| Distribution | `GasExchangeDevice` | `PoppetValve` (N par cylindre), `PistonPort`, `ReedValve`, `RotaryDiscValve` |
| Balayage (2T) | `ScavengingModel` | `BensonBrandham`, `PerfectMixing`, `PerfectDisplacement` |
| Suralimentation | nœuds du réseau | `Turbocharger`, `RootsBlower`, aucun |
| Thermique | `ThermalNetwork` | réseau de nœuds générique, construit depuis la géométrie (§6) |
| Charge | `Load` | `Dyno` (régime imposé ou couple PID), `Vehicle` |

Les composants appelés une fois par pas et par cylindre utilisent `Box<dyn Trait>` (coût négligeable) :
ajouter une variante = un nouveau type qui implémente le trait, sans toucher au cœur. Le solveur 1D est un
type concret (boucle chaude, sans dispatch dynamique).

### 3.2 Réseau de gaz

Graphe : **nœuds 0D à volume** (cylindre, plénum, carter-pompe, volute, intercooler, chambre de silencieux ;
même code d'état), **arêtes 1D** (conduits), **frontières** (orifice quasi-stationnaire : soupape, lumière,
clapet, papillon, wastegate, dump valve ; jonction ; extrémité ouverte ; compresseur/turbine).
Chaque flux de frontière (masse, énergie, espèces) est calculé **une seule fois** et appliqué avec des signes
opposés des deux côtés : conservation exacte à la précision machine.

### 3.3 Intégration multi-rythme

- **Gaz** : pas fixe Δt = 1/(N·48 000) s, N ∈ {1, 2, 4}. Défaut visé N = 2 (Δt = 10,4 µs, 0,44 °V à
  7 000 tr/min) ; N = 1 si le budget temps réel l'exige. Ordre d'un pas : cinématique → flux de frontière
  (état au début du pas) → conduits (MUSCL-Hancock + HLLC) → nœuds 0D (Heun, flux figés sur le pas **[S]**,
  couplage explicite standard des codes moteur) → arbre, turbo, régulateurs → sources acoustiques, télémétrie.
- **CFL** : Δt ≤ C·Δx / max(|u| + a), C = 0,8 ; Δx choisi par conduit à la construction (≈ 1,2 cm gaz frais,
  ≈ 2,3 cm échappement chaud à 48 kHz) ; sous-cyclage automatique d'un conduit s'il dépasse la CFL, compté.
- **Thermique des parois** : toutes les ≈ 1 ms (paramétrable), avec l'énergie réellement échangée avec les gaz
  cumulée pas à pas (conservation exacte, §6.1).
- **UI** : instantanés à 60 Hz ; trace d'historique à 0,5 °V.

---

## 4. Base physique commune

### 4.1 Bielle-manivelle exacte (Heywood 1988, §2.2)

r = course/2, bielle l, désaxage e, alésage B, A_p = πB²/4 :
- s(θ) = r cos θ + √(l² − (r sin θ − e)²) ; V(θ) = V_c + A_p (s_max − s(θ)), V_c = V_d/(ε − 1)
- ds/dθ, d²s/dθ² analytiques ; couple de gaz T_gas = (p_cyl − p_carter) · A_p · (−ds/dθ).

### 4.2 Dynamique du vilebrequin

Bielle à deux masses ponctuelles **[S]**. m_alt = m_piston + m_bielle,pied.
- J(θ) = J_0 + Σ m_alt (ds/dθ_i)² ; J(θ) θ̈ + ½ J′(θ) θ̇² = Σ T_gas,i − T_frott − T_charge
- Vilebrequin rigide **[S]** ; ordre d'allumage par décalages de phase φ_i.

### 4.3 Volumes 0D : masse, énergie, composition

- **Trois composantes** transportées partout : air (O₂ + N₂, argon assimilé à N₂ **[S]**), carburant vapeur,
  gaz brûlés stœchiométriques (CO₂ + H₂O + N₂ du carburant CₓHᵧOᵤ du preset). Mélange riche : l'excédent de
  carburant ressort imbrûlé, CO/H₂ non représentés **[S]**. Dissociation négligée **[S]** (surestime la
  température de pointe d'environ 100 à 200 K, Heywood §4.9).
- **Propriétés** : polynômes NASA à 7 coefficients (McBride, Zehe, Gordon 2002, NASA TP-2002-211556),
  **enthalpies absolues, enthalpie de formation incluse** ; c_p(T), γ(T, Y). Substituts : iso-octane, n-dodécane.
- **État intégré** : masses m_k, énergie interne U. dm_k/dt = Σ ṁ_j Y_k,j + ω̇_k ;
  dU/dt = −p dV/dt − Q̇_parois + Σ ṁ_j h_j ; T par Newton sur U ; p = m R T / V.
  La combustion est une conversion d'espèces : pas de terme Q̇ ajouté, énergie totale conservée exactement.

### 4.4 Culasse : implantation des soupapes et des bougies

- **Nombre de soupapes réglable** : admission n_A ∈ [1, 5], échappement n_E ∈ [1, 4] (2, 3, 4, 5 soupapes
  classiques et configurations libres). Chaque soupape : diamètre, largeur de siège, position (x, y) dans le
  plan de culasse, groupe, masse (pour les chocs et la thermique).
- **Nombre de bougies réglable** : n_B ∈ [1, 4] (moteurs à allumage commandé ; masqué en diesel). Chaque bougie :
  position (x, y), dépassement dans la chambre, décalage d'avance par rapport à l'avance commune.
- Implantations par défaut calculées pour chaque combinaison ; positions modifiables.
- **Contrôle de faisabilité géométrique** : têtes de soupapes et bougies dans l'alésage, pontets minimaux entre
  elles (paramètre, défaut 3 mm). Une configuration impossible est refusée avec un message explicite.
- **Angle des soupapes** (`valves.intake_angle`, `valves.exhaust_angle`, 2 à 35°) : angle entre la soupape et l'axe
  du cylindre, réglé par côté ; l'angle inclus est leur somme. Les soupapes sont perpendiculaires à leur face du
  toit, donc l'angle d'une face avec le plan de joint est celui de ses soupapes. Les deux faces partent du bord de
  l'alésage (x = ±R) : h(x) = min(t_A (R + x), t_E (R − x)), t = tan θ. L'arête est à x_r = R (t_E − t_A)/(t_E + t_A),
  vers le côté le plus incliné, à la hauteur 2R·t_A·t_E/(t_A + t_E). Volume, dôme et surfaces : intégrales exactes par
  face. Refus si l'arête atteint le centre d'une soupape. Préréglages : `chamber.roof_angle` pour les deux faces,
  ou `chamber.intake_valve_angle` et `chamber.exhaust_valve_angle`. **[S]** : sans effet sur les coefficients de débit
  ni sur le tumble (pas de loi sourcée) ; implantation calculée en projection sur le plan de joint.
- **Géométrie de chambre** : culasse plate, toit à deux pentes (pent-roof) ou hémisphérique ; piston plat,
  à bol ou bombé. Le dôme suit le toit, décalé vers le vilebrequin [S] (sans encoches de soupapes) : dôme en toit
  de mêmes angles sous un pent-roof, calotte de la sphère de culasse sous un toit hémisphérique ; volume et surfaces
  exacts. Le volume de la forme et le taux de compression fixent la garde piston-culasse (refus si négative, avec
  la hauteur de dôme qui suffirait ; refus aussi si le dôme touche une bougie au PMH).
  Cette géométrie sert au front de flamme (§5.2) et aux surfaces d'échange thermique (§6.2).

### 4.5 Écoulement compressible à travers un orifice (Heywood, annexe C)

Amont (p₀, T₀) choisi selon le signe de Δp (**reflux inclus**, composition de l'amont réel transportée) :
- subsonique : ṁ = C_D A_R p₀/√(R T₀) · (p_T/p₀)^(1/γ) · {2γ/(γ−1) [1 − (p_T/p₀)^((γ−1)/γ)]}^½
- sonique si p_T/p₀ ≤ (2/(γ+1))^(γ/(γ−1)) : ṁ = C_D A_R p₀/√(R T₀) · γ^½ · (2/(γ+1))^((γ+1)/(2(γ−1)))
- Régularisation près de Δp = 0 (pente finie) **[S]**.

### 4.6 Soupapes (Heywood §6.3)

- Loi de levée par groupe (rampes + polynôme à accélération continue : durée, levée, calage, jeu) ou table CSV ;
  **par soupape** : facteur de levée et décalage de phase (désactivation de soupape, dissymétrie de swirl).
- Section efficace = C_F(L/d_v) · π d_v²/4, coefficient de débit de banc de soufflage [SE] (courbes de Ferguson et
  Kirkpatrick, §39.2). Accélération de came courte puis longue décélération, comme les cames réelles (§39.2).
- Chaque soupape est un orifice distinct (§4.5) ; les soupapes d'un groupe débouchent sur le même conduit de
  culasse (siamois, défaut, répartition de débit entre soupapes due au conduit négligée **[S]**) ou sur des
  branches séparées reliées par une jonction.
- Vitesse de pose dL/dt de chaque soupape → choc acoustique (§13.3) et contact thermique de siège (§6.2).

### 4.7 Pertes thermiques gaz → parois du cylindre — Woschni 1967 (SAE 670931 ; Heywood éq. 12.19–12.20) [SE]

Soupapes fermées, l'allumage commandé emploie par défaut la loi de Bargende (§39.7, `heat.law`).

- h = 3,26 · B^−0,2 · p^0,8 · T^−0,55 · w^0,8 (B en m, p en kPa, T en K, w en m/s)
- w = C₁ S̄_p + C₂ (V_d T_r/(p_r V_r)) (p − p_mot) ; C₁ = 6,18 (échange de gaz), 2,28 (compression, combustion,
  détente) ; C₂ = 0 (échange de gaz, compression), 3,24·10⁻³ m/(s·K) (combustion, détente).
- Q̇_i = h A_i (T_gaz − T_paroi,i) sur chaque surface : face feu, chaque soupape, calotte de piston, segments de
  chemise exposés selon la position du piston. **Les températures de paroi sont simulées (§6)**.
- Désactivation : coefficient constant saisi, ou adiabatique.

### 4.8 Frottements — Chen et Flynn 1965 (SAE 650733) [SE]

FMEP = A + B · p_max + C · S̄_p + D · S̄_p². Défaut : 0,35 bar, 0,005, 0,09 bar·s/m, 0,0009 bar·s²/m², dans la plage des
jeux publiés, qui diffèrent entre eux ; un moteur moderne frotte environ deux fois moins (§39.4). Clés `[friction]`. Couple moyen réparti sur le cycle **[S]**.
**Le travail de frottement devient chaleur** dans l'huile, le liquide et la structure (§6.3). Désactivation : FMEP = 0.

### 4.9 Charge

`Dyno` (régime imposé ou couple de frein PID) ; `Vehicle` : J_eq = J_moteur + m_v r_roue²/(i_boîte i_pont)²,
F = m g C_rr + ½ ρ C_x S v² + m g sin α. La vitesse véhicule alimente aussi le débit d'air de refroidissement.

Réalisation (`load.rs`) : le véhicule (`Drive`) a sa propre vitesse. Il est relié au vilebrequin par un ressort
et un amortisseur (essieu moteur, vus à travers le rapport : k/i², c/i²) en série avec un frottement sec
(l'embrayage). J_eq en résulte quand l'embrayage est collé (testé). Le couple transmis est borné par ce que
l'embrayage peut passer ; au-delà il glisse à ce couple.
- Embrayage automatique : il mord à 20 % du régime limite et est fermé à 40 % **[S]** ; capacité 1,4 × le
  couple d'un moteur de cette cylindrée à 20 bar de PME (12 bar en deux-temps) **[S]**.
- Rapports passés sans coupure de couple, comme une boîte à double embrayage **[S]**.
- Roues sans glissement, transmission sans perte **[S]** ; à l'arrêt, le véhicule ne recule pas (le conducteur le
  retient) **[S]**. Freins : 0,8 m g au plus.
- Raideur d'essieu d'une berline : deux arbres d'environ 10 kN·m/rad (Ford Falcon, UTS 10453/7130, sans la
  souplesse des pneus) ; amortissement et autres catégories : ordres de grandeur, à vérifier.
- Le frein à couple constant s'oppose à la rotation et s'annule à l'arrêt : il ne lance pas le moteur à l'envers.

---

## 5. Combustion à allumage commandé (jalon 1)

### 5.1 Thermodynamique à deux zones (Ferguson et Kirkpatrick 2015, ch. 4 ; Heywood §14.4)

Entre l'étincelle et la fin de combustion : zone imbrûlée (u) et zone brûlée (b) à même pression p.
Inconnues p, T_u, T_b, résolues par Newton à chaque pas sous trois contraintes :
- énergie totale intégrée : m_u u_u(T_u) + m_b u_b(T_b) = U ;
- entropie de la zone imbrûlée intégrée (compression isentropique corrigée des pertes : ds_u = −δQ_u/(m_u T_u)) ;
- volume : (m_u R_u T_u + m_b R_b T_b)/p = V.
La masse qui brûle passe de u à b avec son enthalpie. Hors combustion : une seule zone. T_u alimente le
cliquetis (§5.4), T_b et T_u les pertes thermiques par zone.

### 5.2 Front de flamme multi-bougies (défaut) — modèle d'entraînement turbulent [SE]

Blizard et Keck 1974 (SAE 740191) ; Tabaczynski, Ferguson, Radhakrishnan 1977 (SAE 770647) ; Heywood §14.4.3.
- Entraînement : dm_e/dt = ρ_u A_f (U_t + S_L), U_t vitesse de flamme turbulente (§39.3) ; combustion : dm_b/dt = (m_e − m_b)/τ_b, τ_b = λ/S_L.
- **Géométrie** : depuis chaque bougie, un front sphérique de rayon r_f (noyau initial r₀ = 1 mm **[S]**,
  allumage décalé par bougie). Le volume entraîné est le volume de l'**union des sphères** intersectée avec la
  chambre ; A_f est l'aire de cette union à l'intérieur de la chambre (parties contre les parois et parties
  recouvertes par une autre sphère exclues). Tables A_f(r_f, h), V_e(r_f, h) et surfaces de parois mouillées
  par les gaz brûlés, h = hauteur instantanée de chambre, calculées numériquement (points quasi aléatoires
  déterministes de Halton pour les volumes, réseau de Fibonacci pour les aires) pour la géométrie de §4.4.
  À l'exécution : r_f obtenu par inversion de V_e(r_f, h), puis A_f.
- **Effet physique du nombre de bougies** : deux bougies ⇒ deux fronts, aire de flamme plus grande au début,
  distance de propagation plus courte ⇒ combustion plus rapide, avance optimale plus faible, moins de cliquetis.
- Recalcul des tables (changement d'alésage, de chambre, de bougies) sur un thread de travail, bascule au début
  du cycle suivant.
- Vitesse laminaire — Metghalchi et Keck 1982 (Combust. Flame 48) [SE] :
  S_L = S_L0(φ) (T_u/T₀)^α (p/p₀)^β · D, D = effet des gaz brûlés (quatre lois au choix, §39.3),
  S_L0 = B_m + B_φ (φ − φ_m)², α = 2,18 − 0,8(φ − 1), β = −0,16 + 0,22(φ − 1) ; pour l'iso-octane
  B_m = 26,32 cm/s, B_φ = −84,72 cm/s, φ_m = 1,13 (vérifiés). Essence : loi propre (§39.3).
- Turbulence (algébrique) [SE] : u′ = C_u S̄_p (ρ_u/ρ_FA)^⅓ (distorsion rapide), C_u réglé pour u′(PMH) ≈ 0,5 S̄_p
  (0,45 à 0,6 mesuré sans swirl, SAE 860023) ; l_T ∝ hauteur de chambre ; λ = l_T (15/Re_T)^½ (turbulence isotrope, Tennekes et
  Lumley 1972). Convection du front par swirl/tumble négligée **[S]**. Remplacée par défaut par le modèle k–ε du §38.
- Désactivation : `SparkWiebe`.

### 5.3 Loi de Wiebe (option) [SE]

Wiebe 1970 ; Heywood §9.2.4 : x_b(θ) = 1 − exp[−a((θ − θ₀)/Δθ)^(m+1)], a = 5, m = 2. Utilisée avec la
thermodynamique à deux zones. Le nombre de bougies agit via Δθ_N = Δθ_réf · L_N/L_réf, L = distance maximale de
propagation (plus grande distance d'un point de la chambre à la bougie la plus proche) [SE].
Désactivation : `Motoring` (entraînement sans combustion).

### 5.4 Richesse et cliquetis

- Richesse φ : masse de carburant admise ; carburant déjà vaporisé (pas de film pariétal ni de refroidissement
  par évaporation) **[S]**.
- **Livengood et Wu 1955** [SE] : ∫ dt/τ(p, T_u) = 1 ; **Douaud et Eyzat 1978** (SAE 780080) :
  τ[ms] = 17,68 · (IO/100)^3,402 · p[atm]^−1,7 · exp(3800/T_u), T_u de la zone imbrûlée (§5.1), valeur moyenne de
  zone sans point chaud **[S]**. Si l'intégrale atteint 1 avant la fin : la masse imbrûlée restante brûle sur un
  intervalle court [SE], et l'oscillation de cavité est excitée dans le bruit de structure aux fréquences de
  Draper (1938) f_mn = a α_mn/(πB), α₁₀ = 1,841, α₂₀ = 3,054, α₀₁ = 3,832. Désactivable.
- Pré-allumage par point chaud non modélisé **[S]**.

---

## 6. Thermique : moteur, admission, échappement (jalons 1, 2, 5, 6, 8)

### 6.1 Principe

Réseau à constantes localisées : C_i dT_i/dt = Σ_j G_ij (T_j − T_i) + Q̇_gaz→i + Q̇_ext,i, C = m c, G = kA/e
(conduction), hA (convection), conductances de contact. Intégration par **Euler implicite linéarisé**
(inconditionnellement stable) toutes les ≈ 1 ms ; Q̇_gaz→i est l'énergie réellement échangée par les pas gaz
pendant l'intervalle, d'où une conservation exacte. Matériaux (ρ, c, k, émissivité) : fonte, alliage
d'aluminium, acier, inox, d'après Incropera et al. 2011 (annexe A).
Oscillation cyclique de la température de surface (quelques kelvins sur ~1 mm) négligée **[S]**.

### 6.2 Moteur (par cylindre)

Nœuds : face feu de culasse, masse de culasse, chemise (K segments axiaux, défaut 3), calotte de piston,
**chaque soupape**, parois des conduits de culasse, bloc.
- Gaz → paroi : Woschni (§4.7), surfaces exposées selon la position du piston ; en combustion, répartition
  entre zones brûlée et imbrûlée selon les surfaces mouillées (tables §5.2).
- Soupapes : apport par la face et par l'écoulement dans le conduit ; évacuation par le siège **uniquement
  soupape fermée** (conductance de contact [SE]) et par le guide en permanence. La soupape d'échappement chauffe
  donc fortement, comme en réalité.
- Piston : vers la chemise par segments et jupe (contact [SE]), vers l'huile (jet de refroidissement [SE]).
- Bloc et culasse : vers le liquide (ou les ailettes), et vers l'ambiance (convection + rayonnement).

### 6.3 Refroidissement et lubrification

- Liquide : masse localisée, pompe à débit ∝ régime, échange côté chemises Dittus-Boelter
  Nu = 0,023 Re^0,8 Pr^0,4 [SE] ; ébullition non modélisée **[S]** (alerte au-delà de la température
  d'ébullition sous la pression du bouchon).
- Thermostat : ouverture linéaire entre T_ouv et T_ouv + ΔT, retard du 1er ordre [SE].
- Radiateur : ε-NTU, courants croisés non brassés (Incropera §11.4), UA paramètre, air = vitesse véhicule
  + ventilateur à thermocontact. Au jalon 1 : radiateur UA simple ; complet au jalon 5.
- Huile : masse localisée ; reçoit une fraction du frottement (répartition paramétrable **[S]**) et la chaleur
  du piston ; échangeur huile/eau optionnel.
- Refroidissement par air (2T, jalon 6) : ailettes, η = tanh(mL)/(mL), m = √(hP/(kA_c)) (Incropera §3.6),
  h par Churchill et Bernstein 1977 selon la vitesse d'air.

### 6.4 Admission et échappement (jalon 2)

- Chaque conduit 1D porte des nœuds de paroi (un par groupe de cellules, ≈ 5 cm) : matériau, épaisseur,
  isolant éventuel (résistance en série), émissivité ; conduction axiale entre nœuds.
- Gaz → paroi : analogie de Colburn (§7.1) ; `heat = "engine"` : lois mesurées sur moteur, selon la place du conduit
  (admission, conduit d'échappement de la culasse, tuyau d'échappement ; §39.7). Prévu au départ : Caton et Heywood 1981
  (Int. J. Heat Mass Transfer 24) [SE], constantes à vérifier.
- Paroi → ambiance : convection naturelle (Churchill et Chu 1975, cylindre horizontal) ou forcée (Churchill et
  Bernstein 1977) + rayonnement ε σ (T⁴ − T_amb⁴), σ = 5,670374419·10⁻⁸ W/(m²·K⁴) (CODATA 2018).
  Rayonnement propre des gaz (CO₂, H₂O, suies) négligé **[S]**.
- Température sous capot réglable (admission) ; boîte à air = plénum.
- Effets attendus, **émergents et non imposés** : réchauffage de la charge et baisse du rendement
  volumétrique ; échappement qui monte en température, ce qui déplace ses résonances (le son change à chaud) ;
  accord du pot de détente 2T dépendant de la température ; inertie thermique du turbo (jalon 8).

### 6.5 Échelles de temps

- Démarrage **à froid** (tout à T_amb) ou **à chaud** (régime établi calculé par point fixe : cycles moteur →
  flux moyens → réseau stationnaire, 3 à 6 itérations).
- Facteur d'accélération thermique k ≥ 1 (capacités divisées par k) pour chauffer plus vite : transitoire non
  physique **[S si k > 1]**, régime établi exact ; défaut k = 1.
- Banc de puissance : toujours en régime thermique établi.

---

## 7. Jalon 2 — Conduits 1D, soupapes couplées, export WAV

### 7.1 Équations (quasi-1D ; Winterbone et Pearson 2000, ch. 2–3)

- ∂(ρA)/∂t + ∂(ρuA)/∂x = 0
- ∂(ρuA)/∂t + ∂((ρu² + p)A)/∂x = p dA/dx − (4f/D) · ½ρu|u| · A
- ∂(ρEA)/∂t + ∂(u(ρE + p)A)/∂x = q̇_paroi · A, avec q̇_paroi = h (T_paroi − T) · 4/D, T_paroi simulée (§6.4)
- ∂(ρY_k A)/∂t + ∂(ρuY_k A)/∂x = 0 (carburant, brûlés)

Fanning : Blasius f = 0,0791 Re^−0,25 ou Haaland 1983 avec rugosité [SE]. Colburn (1933) :
h = (f/2) ρ |u| c_p Pr^−⅔ [SE]. γ figé par cellule sur le pas **[S]**.

### 7.2 Schéma (Toro 2009, 3e éd.)

MUSCL-Hancock (ch. 14) sur variables primitives, limiteur van Leer (minmod en option), demi-pas prédicteur avec
termes sources ; flux HLLC (ch. 10), vitesses d'onde PVRS/Einfeldt (contacts exacts, transport propre des
espèces). Terme p dA/dx discrétisé p_i (A_{i+½} − A_{i−½}) : conservatif en masse et énergie, pas exactement
« well-balanced » **[S]** ; les changements brusques de section sont donc des jonctions. Disposition SoA.

### 7.3 Conditions aux limites (Winterbone et Pearson 2000 ; Benson 1982)

- Soupape/lumière ↔ conduit : cellule fantôme obtenue en combinant l'invariant de Riemann sortant
  (u ± 2a/(γ−1), correction d'entropie) et l'équation d'orifice, résolus par Newton ; orifice quasi-stationnaire **[S]**.
- Extrémité ouverte : sortie subsonique p = p_amb ; entrée depuis réservoir d'arrêt ; correction de longueur
  0,6 r (Levine et Schwinger 1948) en option **[S]**.
- Jonctions à pression constante (Benson 1982), ou avec pertes directionnelles [SE] ; plénum = nœud 0D ;
  papillon A = (πD²/4)(1 − cos ψ/cos ψ₀) (Heywood éq. 7.x, terme d'axe inclus), C_D(ψ) [SE].

### 7.4 Limites de validité signalées

Ondes planes sous f_c = 1,841 a/(πD) (≈ 5 kHz pour D = 40 mm à froid). Environ 10 cellules par longueur d'onde :
à Δx = 2 cm et a = 500 m/s, propagation correcte jusqu'à ≈ 2,5 kHz **[S]** ; au-delà, le contenu vient des
discontinuités, des chocs et du bruit de structure. Le mode hors-ligne affine Δx.

### 7.5 Son au jalon 2 (hors-ligne)

Monopôle à chaque bouche (Kinsler et al., *Fundamentals of Acoustics*) : p′(r, t) = (1/(4πr)) dṁ/dt (t − r/a₀).
Champ libre **[S]** (ni sol, ni directivité, ni bruit de jet turbulent). Export WAV 48 kHz (`hound`), multipiste.

---

## 8. Jalon 3 — Runtime temps réel et vitesse de simulation

### 8.1 Threads et échanges sans verrou

- Threads : simulation (priorité haute), callback cpal, UI.
- Sim → audio : `rtrb` (une trame = un échantillon de chaque piste). Le callback dépile, applique gains/solo
  (atomiques contenant des f32) et somme : **aucune allocation, aucun verrou**.
- UI → sim : file `rtrb` de commandes ; sim → UI : instantanés via `rtrb`.
- **Facteur temps réel** affiché (atteint / demandé). Sous-alimentation : fondu vers zéro, événement compté.
- Décimation N·48 kHz → 48 kHz : FIR demi-bande polyphase, fenêtre de Kaiser (1974), bande passante 20 kHz,
  réjection ≥ 90 dB. Chocs rendus en impulsions à bande limitée (sinc fenêtré à position fractionnaire).
- Carte son ≠ 48 kHz : ré-échantillonnage `rubato` dans le thread de simulation, jamais dans le callback.
- Reset sans claquement : fondu de sortie 20 ms → reconstruction → fondu d'entrée ; paramètres audio lissés.

### 8.2 Vitesse de simulation et observation du cycle

| Mode | Simulation | Son |
|---|---|---|
| Temps réel (1×) | cadencée sur l'horloge | rendu |
| Ralenti visuel | 1× | rendu ; la vue rejoue la trace du dernier cycle à la vitesse choisie |
| Simulation ralentie, k ∈ [10⁻⁵ ; 1[ | cadencée à k × temps réel | fondu vers le silence |
| Pause / pas à pas | 1 pas, 1 °V, jusqu'au prochain événement (OA, FA, OE, FE, étincelle, injection), 1 cycle | silence |
| Maximum | aussi vite que le processeur | silence (chauffe, convergence) |

- Même Δt dans tous les modes, seule la cadence murale change : ce qu'on observe au ralenti est exactement la
  physique entendue en temps réel. Exemple : à 6 000 tr/min et k = 10⁻³, un cycle 4T dure 20 s à l'écran,
  et les ondes de pression parcourent les conduits à quelques dizaines de cm/s.
- Au ralenti, le son est coupé par fondu : un moteur ralenti n'a pas de son physique, et rejouer l'audio
  ralenti reviendrait à du pitch-shifting, interdit. Pour garder le son en observant, le mode « ralenti visuel »
  rejoue le dernier cycle pendant que la simulation continue à 1×.
- **Points de reprise** : état complet sauvegardé au début de chaque cycle (quelques dizaines de ko), anneau des
  20 derniers. « Revenir au début du cycle » restaure l'état ; la simulation étant déterministe, le cycle rejoué
  est identique, sauf paramètre modifié entre-temps (on peut ainsi comparer un même cycle avec 1 ou 2 bougies).
- Trace d'historique à 0,5 °V des derniers cycles pour le curseur temporel de l'UI.
- Retour au temps réel : tampon audio vidé, fondu d'entrée.

## 9. Jalon 4 — UI, animation 2D, réglages, banc

- **Registre de paramètres** (`sim_core::params`) : `ParamSpec { id, label, unit, min, max, default, tooltip,
  applicable: fn(&EngineConfig) -> bool, apply: Hot | Deferred | Remesh | Rebuild }`. L'UI est générée depuis ce
  registre ; les options sans objet sont masquées (bougies en diesel, soupapes sur un 2T à lumières sauf
  échappement uniflux, clapets sur un 4T…). Les bornes dépendantes (diamètre de soupape selon l'alésage et le
  nombre de soupapes) sont recalculées.
  - `Hot` : au pas suivant (avance, richesse, papillon, calages, levées, températures d'ambiance…).
  - `Deferred` : au cycle suivant, après calcul en tâche de fond (bougies, chambre → tables de flamme).
  - `Remesh` : longueur ou section de conduit → remaillage conservatif.
  - `Rebuild` : nombre de cylindres ou de soupapes, type de moteur → reconstruction + fondu audio.
- **Coupe 2D** depuis `EngineSnapshot` : piston, bielle, manivelle, soupapes ou lumières ; gaz colorés selon la
  température (zones brûlée/imbrûlée, fronts de flamme) ou la pression ; **parois colorées selon leur
  température** ; conduits colorés par pression ou température (ondes visibles) ; turbo.
  - Ressorts et cames tournant selon les lois de levée simulées ; injecteur direct ou dans le conduit, avec son jet
    pendant l'ouverture.
  - Carburateur à boisseau (`fuel_parts.rs`), aux cotes de celui de la vue 3D : boisseau sur la commande des gaz,
    aiguille, gicleurs, cuve, gouttes selon le débit simulé. Aussi sur la vue des conduits (à la place du papillon,
    avec les injecteurs) et sur la planche « Carburant ».
  - Diagramme de distribution : arcs des dernières injections.
- **Vue de dessus de la culasse** : toutes les soupapes et bougies, fronts de flamme qui s'étendent depuis
  chaque bougie pendant la combustion.
- **Observation du cycle** : barre de contrôle du temps (curseur logarithmique de k, pause, pas à pas, retour
  au début du cycle, curseur dans l'historique), diagramme de distribution circulaire avec aiguille de l'angle
  courant, phase de chaque cylindre (admission, compression, combustion-détente, échappement), point courant sur
  P-V et P-θ, inspecteur au survol (p, T, u, composition d'une cellule ; température d'une paroi).
- **Thermique** : jauges liquide, huile, gaz d'échappement, soupapes, piston ; **bilan énergétique** du
  carburant (travail effectif, liquide, huile, échappement, pertes externes, imbrûlés).
- **Banc par points stabilisés** (thread dédié, `engine::dyno::Bench`) : par régime, régime imposé et **pleine charge quelle que
  soit la pédale**, régime thermique établi, cycles sans variabilité, arbre de turbo allégé (même équilibre, atteint en
  quelques cycles), convergence de la PMI, de l'air et du turbo (< 0,4 %). Un point qui ne se stabilise pas est signalé et
  n'est pas tracé. Plage proposée : sous le rupteur ou la coupure du régulateur. Couple, puissance, PMI/PME, rendement
  volumétrique, CSE, températures. La séquence automatique est dans la charge du moteur.
- **Graphes** (`egui_plot`) : couple/puissance, P-V, P-θ, débits par soupape, rendement volumétrique, CSE,
  suralimentation, point sur la carte compresseur, températures, spectre (`realfft`, Hann), spectrogramme.
- Comparaison de configurations superposées ; export CSV.

## 10. Jalon 5 — Multicylindre, collecteurs, silencieux

- N cylindres sur un vilebrequin, décalages et ordre d'allumage (ligne, V avec angle de banc, à plat).
- Collecteurs 4-1, 4-2-1, admission avec plénum, assemblés par le graphe.
- Silencieux (Munjal 2014) : chambres d'expansion, tubes perforés (orifices distribués **[S]**), résonateurs de
  Helmholtz ; absorbant = dissipation équivalente [SE] ; enveloppes avec nœuds thermiques.
- Thermique multicylindre : bloc et liquide partagés, radiateur ε-NTU complet, ventilateur, air véhicule.
- Validation : perte par transmission d'une chambre d'expansion vs formule analytique (Munjal).

## 11. Jalon 6 — 2 temps

- Lumières rectangulaires à coins arrondis (Blair 1996, ch. 1–2), section découverte depuis la position exacte
  du piston, C_D par type [SE] ; admission, transferts multiples, échappement principal et auxiliaires.
- Carter-pompe : nœud 0D, V_cc(θ) = V_cc,min + A_p (s(θ) − s_min), taux de compression carter réglable.
- Clapets [SE] : 1er mode de poutre encastrée, m_eq ÿ + c ẏ + k y = C_p Δp A_lame, butée, section = périmètre × y
  (Blair 1996). Distributeur rotatif : section fonction de θ. Désactivable : section géométrique.
- Valve à l'échappement : hauteur effective de lumière commandée par le régime ou manuellement.
- Balayage — Benson et Brandham 1969 (Int. J. Mech. Sci. 11) [SE] : fraction σ court-circuitée vers
  l'échappement, puis déplacement parfait d'une zone de fraction x, puis mélange parfait. La composition sortant
  par la lumière suit ce modèle (les gaz frais court-circuités partent dans le pot, ce qui dégrade la CSE).
  Avec DR′ = (1 − σ)DR : SE = DR′ si DR′ ≤ x, sinon SE = 1 − (1 − x) exp[−(DR′ − x)/(1 − x)].
  Désactivation : mélange parfait.
- Pot de détente section par section (collecteur, cônes, ventre, contre-cône, stinger), 1D, parois thermiques.
- Refroidissement par air (§6.3) ou liquide.
- 2T diesel uniflux : lumières d'admission, soupapes d'échappement (nombre réglable), compresseur Roots
  ṁ = η_v ρ V_tour N [SE], turbo possible au jalon 8.

## 12. Jalon 7 — Diesel

- Injection : événements multiples (pilote, principale, post) — calage, quantité ou durée, pression de rampe ;
  ṁ_inj = C_d A_n n_trous √(2 ρ_f (p_rampe − p_cyl)). Carburant liquide : h_liq = h_vap − h_fg, pas de spray **[S]**.
- Délai — Hardenberg et Hase 1979 (SAE 790493 ; Heywood éq. 10.37) [SE] :
  τ_id[°V] = (0,36 + 0,22 S̄_p) · exp[E_A (1/(R̃T) − 1/17 190) · (21,2/(p − 12,4))^0,63], E_A = 618 840/(IC + 25)
  J/mol, p en bar, T en K, R̃ = 8,3143 J/(mol·K), p > 12,4 bar. Sous conditions variables : ∫ dθ/τ_id = 1 **[S]**.
  Désactivation : délai fixe.
- Double Wiebe — Miyamoto et al. 1985 (SAE 850107) [SE], par événement :
  x(θ) = β[1 − exp(−a(Δθ/θ_p)^(m_p+1))] + (1 − β)[1 − exp(−a(Δθ/θ_d)^(m_d+1))] ;
  β — Watson, Pilley, Marzouk 1980 (SAE 800029) [SE] : β = 1 − a′φ^b′/τ_id^c′ (a′ ≈ 0,926, b′ ≈ 0,37, c′ ≈ 0,26,
  τ_id en ms, à vérifier), bornée par la masse injectée pendant le délai. Fort dp/dt du prémélange → claquement.
- Régulation par la quantité injectée ; régulateur PI toutes vitesses avec statisme ; limite de fumée
  λ ≥ λ_fumée (≈ 1,3 à 1,4, Heywood §10, à vérifier) sur la masse d'air piégée au cycle précédent.
- Taux de compression 14 à 22 ; ralenti ≈ 700, coupure ≈ 4 500 tr/min. Chambre à bol dans le piston (§4.4).

## 13. Jalon 8 — Turbo et son complet

### 13.1 Turbocompresseur

- Compresseur : carte (ṁ_corr, N_corr) → (Π, η) ; paramétrique par défaut (Casey et Robinson 2013, ASME
  J. Turbomach. 135) [SE] ; import CSV, interpolation par lignes β. P_c = ṁ c_p T₀₁ (Π^((γ−1)/γ) − 1)/η_c.
- Turbine : tuyère équivalente (Watson et Janota 1982), section effective × position VGT, rendement parabolique
  en U/c_s [SE], c_s = √(2 c_p T₀₃ (1 − Π_t^−(γ−1)/γ)) ; P_t = ṁ c_p T₀₃ η_t (1 − Π_t^−(γ−1)/γ). Import CSV.
- **Filtrage des ondes** : volute = nœud 0D (compliance) entre le conduit amont et la turbine quasi-stationnaire
  **[S]** : les pulsations transmises sont atténuées par la simulation elle-même, sans filtre ajouté.
- Arbre : J_tc ω̇ = (P_t − P_c)/ω − T_paliers(ω) [SE] ; temps de réponse issu de J_tc.
- Wastegate (orifice parallèle, actionneur à membrane ou PID), VGT, dump valve (vers l'atmosphère, donc audible,
  ou en recirculation).
- Intercooler : ε-NTU avec UA et débit d'air véhicule [SE], masse thermique du faisceau, perte Δp = Kρu²/2.
- Thermique : carters de turbine et de compresseur (nœuds), conduction turbine → compresseur [SE].
- Pompage — Greitzer 1976 ; Moore et Greitzer 1986 [SE] : dṁ_c/dt = (A_c/L_c)(p₀₁ Π_ss(ṁ_c, N) − p₂), p₂ pression
  du volume aval simulé ; prolongement de chaque ligne de vitesse par la cubique
  Ψ_c(Φ) = ψ_c0 + H[1 + 3/2 (Φ/W − 1) − 1/2 (Φ/W − 1)³], raccordée en valeur et en pente. Décrochage tournant omis
  **[S]**. Le débit oscillant rayonne à la bouche d'admission.

### 13.2 Sources acoustiques

`sim-core` produit des grandeurs physiques (débits aux bouches, pression cylindre, chocs avec instant et vitesse,
régime et débit turbo) ; `sim-audio` les transforme en pression au micro. Pistes : échappement, admission,
structure, chocs, sifflement turbo, décharge/pompage ; volume et solo par piste.

### 13.3 Bruit de structure

- Excitation : force de gaz p_cyl A_p de chaque cylindre.
- Résonances de bloc [SE] : modes (f_k, ζ_k, gain_k), résonateurs du 2nd ordre (bilinéaire avec
  pré-distorsion) ; atténuation structurelle d'Austen et Priede 1959 (SAE 590070) ; rayonnement = gain [SE].
- Chocs [SE], impulsions à bande limitée vers les modes : **chaque soupape** à la pose (∝ m_soupape · v_pose,
  plus de soupapes ⇒ plus de chocs) ; piston (Ungar et Ross 1965, J. Sound Vib. 2 : changement de signe de
  F_lat = (p A_p − m_alt s̈) tan β) ; injecteurs (aiguille) ; cavité du cliquetis (§5.4).

### 13.4 Turbo

Pompage et décharge issus des débits simulés. Sifflement [SE, désactivable] : raies à N/60 et Z·N/60 (aubes
principales, intercalaires, turbine) et harmoniques, phase intégrée depuis ω simulé, amplitudes fonctions du débit
et du Mach de bout d'aube ; raies « scie » quand le Mach relatif en bout d'aube dépasse 1.

### 13.5 Micro et mixage

Positions 3D des sources depuis `sim-core` ; micro réglable : retard r/a₀ (Lagrange d'ordre 3) et 1/r, champ libre
**[S]**. Calibration en Pa, gain maître, étage de sortie non physique (voir « Son » au jalon 4) signalé comme tel.

---

## 14. Performance (temps réel : 4 cylindres turbo à 48 kHz)

- Budget 20,8 µs par échantillon à N = 1. Conduits : ≈ 300 à 450 cellules, ~250 flops par cellule et par pas
  → 3 à 5 GFLOP/s. Cylindres : résolution deux zones (Newton amorcé au pas précédent) + lecture des tables de
  flamme, ≈ 0,5 à 1 µs par cylindre. Thermique à 1 kHz : négligeable. **Risque réel** sur un seul cœur.
- Leviers : SoA + vectorisation ; Δx au plus juste par conduit ; N = 1 en temps réel ; conduits répartis sur
  2 à 4 threads avec barrière par attente active (indépendants dans un pas, seules les frontières se synchronisent).
- `criterion` : pas de cylindre, pas de conduit par cellule, pas complet du preset 4 cylindres turbo.

## 15. Validation (tests automatiques)

| Test | Critère | Jalon |
|---|---|---|
| Compression adiabatique, γ constant | p V^γ constant à 1e-6 près | 1 |
| Compression adiabatique, γ(T) | égal à l'intégration isentropique ∫c_v dT/T = −R dV/V | 1 |
| Conservation masse/énergie (gaz + parois + liquide + huile + réservoirs) | bilan fermé à 1e-9 relatif | 1 |
| Deux zones | sans combustion, identique au modèle une zone | 1 |
| Front de flamme, bougie centrale, chambre plate | V = π(r²h − h³/3), A_f = 2πrh (h ≤ r ≤ B/2) | 1 |
| Deux bougies | aire vs Monte-Carlo haute résolution ; durée 10-90 % réduite | 1 |
| Wiebe | x_b(θ₀ + Δθ) = 1 − e^−a ; énergie libérée = m_f PCI | 1 |
| Soupapes multiples | n soupapes identiques ⇒ n × débit unitaire ; implantation impossible refusée | 1 |
| Orifice | continuité subsonique/sonique, débit sonique analytique | 1 |
| Cinématique | dérivées analytiques = différences finies | 1 |
| Capacité thermique | refroidissement exponentiel analytique ; conduction série stationnaire | 1 |
| Preset 4T monocylindre | PME, CSE, rendement volumétrique, répartition énergétique dans les plages sources | 1 |
| Tube à choc de Sod (Toro ch. 4) | erreur L1 bornée, ordre ≈ 2 hors discontinuités | 2 |
| Résonances (fermé-ouvert (2n−1)a/4L′, fermé-fermé na/2L) | fréquences à 1 % (FFT) | 2 |
| Conduit à paroi isotherme | T_s = T_p − (T_p − T_e) exp(−hPL/(ṁc_p)) (Incropera §8.3) | 2 |
| Conservation réseau complet | précision machine hors échanges d'ambiance | 2 |
| Modes de vitesse | trace à k = 10⁻³ et reprise de cycle identiques bit à bit au temps réel | 3 |
| Chambre d'expansion | perte par transmission vs Munjal | 5 |
| Benson-Brandham isotherme | SE(DR) = formule analytique | 6 |
| Hardenberg-Hase | valeurs de Heywood à conditions fixées | 7 |
| Arbre turbo | réponse à un échelon cohérente avec J_tc | 8 |

**Presets de référence** (génériques, sans marque ; plages larges ; sources Heywood 1988 tableau 1.x, §12.1
et §15, Blair 1996, valeurs exactes recopiées et citées dans les tests) :

| Type | PME max | CSE mini | Rendement volumétrique |
|---|---|---|---|
| 4T essence atmo | 9 à 12 bar | 240 à 290 g/kWh | 0,8 à 1,0 |
| 4T essence turbo | 14 à 22 bar | 230 à 280 g/kWh | — |
| 2T essence à pot de détente | 7 à 11 bar | 350 à 500 g/kWh | — |
| Diesel atmo (injection directe) | 7 à 9 bar | 200 à 240 g/kWh | 0,85 à 0,95 |
| Diesel turbo | 15 à 22 bar | 195 à 230 g/kWh | — |

Répartition de l'énergie du carburant à pleine charge (ordres de grandeur à vérifier, Heywood §12.1) : travail
effectif 25 à 35 %, liquide 15 à 30 %, échappement 30 à 45 %.

## 16. Modèles semi-empiriques (tous désactivables)

| Modèle | Remplacement quand désactivé |
|---|---|
| Entraînement turbulent, u′/l_T, Metghalchi-Keck | Wiebe |
| Wiebe / double Wiebe + Watson | entraînement sans combustion |
| Woschni, Bargende, Colburn, lois des conduits de culasse, Dittus-Boelter, Churchill-Chu/Bernstein | coefficient d'échange constant saisi |
| Conductances de contact (siège, segments, jet d'huile) | conductance constante saisie |
| Thermostat, radiateur et intercooler UA | température de liquide imposée / efficacité saisie |
| Chen-Flynn | sans frottement |
| Douaud-Eyzat + combustion brutale | pas de cliquetis |
| Hardenberg-Hase | délai fixe |
| Benson-Brandham | mélange parfait |
| Tables de C_D | C_D = 1 |
| Clapets dynamiques | section géométrique quasi statique |
| Blasius/Haaland | conduit non visqueux |
| Cartes turbo paramétriques | carte CSV importée |
| Prolongement Moore-Greitzer | coupure à la ligne de pompage |
| Modes de bloc, chocs, sifflement turbo, limiteur | piste muette / contournée |

## 17. Répartition par jalon

| Jalon | Contenu |
|---|---|
| 1 | cinématique, vilebrequin, 0D multi-composantes, deux zones, front de flamme multi-bougies + Wiebe, cliquetis, soupapes multiples vers réservoirs, Woschni, Chen-Flynn, thermique moteur (culasse, chemise, piston, soupapes, liquide avec thermostat et radiateur UA, huile), charge, presets TOML, tests, bench |
| 2 | conduits 1D avec parois thermiques, conduits de culasse, jonctions, plénum, papillon, conditions aux limites, monopôle, export WAV |
| 3 | runtime temps réel, modes de vitesse (ralenti, pause, pas à pas, maximum, points de reprise), décimation, mixage |
| 4 | UI, coupe 2D et vue de culasse, cartes thermiques, contrôle du temps, bilan énergétique, banc, graphes, CSV |
| 5 | multicylindre, collecteurs, silencieux, refroidissement complet |
| 6 | 2 temps, refroidissement par air |
| 7 | diesel |
| 8 | turbo, intercooler, thermique du turbo, son complet |

## 18. Sources principales

- J.B. Heywood, *Internal Combustion Engine Fundamentals*, McGraw-Hill, 1988 (2e éd. 2018).
- C.R. Ferguson, A.T. Kirkpatrick, *Internal Combustion Engines: Applied Thermosciences*, 3e éd., Wiley, 2015.
- E.F. Toro, *Riemann Solvers and Numerical Methods for Fluid Dynamics*, 3e éd., Springer, 2009.
- D.E. Winterbone, R.J. Pearson, *Theory of Engine Manifold Design*, PEP, 2000.
- R.S. Benson, *The Thermodynamics and Gas Dynamics of Internal Combustion Engines*, vol. 1–2, 1982.
- G.P. Blair, *Design and Simulation of Two-Stroke Engines*, SAE, 1996 ; *… Four-Stroke Engines*, SAE, 1999.
- F.P. Incropera, D.P. DeWitt, T.L. Bergman, A.S. Lavine, *Fundamentals of Heat and Mass Transfer*, 7e éd., Wiley, 2011.
- G. Woschni, SAE 670931, 1967 · S.K. Chen, P.F. Flynn, SAE 650733, 1965 · I.I. Wiebe (Vibe), 1970.
- N.C. Blizard, J.C. Keck, SAE 740191, 1974 · R.J. Tabaczynski, C.R. Ferguson, K. Radhakrishnan, SAE 770647, 1977.
- M. Metghalchi, J.C. Keck, Combust. Flame 48, 1982 · D.B. Rhodes, J.C. Keck, SAE 850047, 1985.
- H. Tennekes, J.L. Lumley, *A First Course in Turbulence*, MIT Press, 1972.
- J.C. Livengood, P.C. Wu, 5th Symp. (Int.) on Combustion, 1955 · A.M. Douaud, P. Eyzat, SAE 780080, 1978 ·
  C.S. Draper, J. Aeronaut. Sci., 1938.
- H.O. Hardenberg, F.W. Hase, SAE 790493, 1979 · N. Watson, A.D. Pilley, M. Marzouk, SAE 800029, 1980 ·
  N. Miyamoto et al., SAE 850107, 1985.
- R.S. Benson, P.T. Brandham, Int. J. Mech. Sci. 11, 1969.
- N. Watson, M.S. Janota, *Turbocharging the Internal Combustion Engine*, Macmillan, 1982 ·
  M.V. Casey, C.J. Robinson, ASME J. Turbomach. 135, 2013.
- E.M. Greitzer, J. Eng. Power 98, 1976 · F.K. Moore, E.M. Greitzer, J. Eng. Gas Turbines Power 108, 1986.
- J.A. Caton, J.B. Heywood, Int. J. Heat Mass Transfer 24, 1981 · S.W. Churchill, H.H.S. Chu, Int. J. Heat Mass
  Transfer 18, 1975 · S.W. Churchill, M. Bernstein, J. Heat Transfer 99, 1977 · F.W. Dittus, L.M.K. Boelter, 1930 ·
  A.P. Colburn, Trans. AIChE 29, 1933 · S.E. Haaland, J. Fluids Eng. 105, 1983.
- B.J. McBride, M.J. Zehe, S. Gordon, NASA TP-2002-211556, 2002 · CODATA 2018 (constante de Stefan-Boltzmann).
- M.L. Munjal, *Acoustics of Ducts and Mufflers*, 2e éd., Wiley, 2014 · H. Levine, J. Schwinger, Phys. Rev. 73,
  1948 · L.E. Kinsler et al., *Fundamentals of Acoustics*.
- A.E.W. Austen, T. Priede, SAE 590070, 1959 · E.E. Ungar, D. Ross, J. Sound Vib. 2, 1965 ·
  J.F. Kaiser, « Nonrecursive digital filter design using the I₀-sinh window function », 1974.

---

## 19. Exécution du jalon 1 (après validation)

**Fichiers** : `Cargo.toml` (workspace) ; `crates/sim-core/src/` : `units.rs`, `thermo/` (NASA, mélanges),
`kinematics.rs`, `head/` (implantation soupapes et bougies, géométrie de chambre, faisabilité),
`cylinder/` (une et deux zones), `combustion/` (`flame_geometry.rs`, `entrainment.rs`, `laminar_speed.rs`,
`wiebe.rs`, `knock.rs`), `thermal/` (réseau, matériaux, parois moteur, liquide, huile), `heat/woschni.rs`,
`friction/chen_flynn.rs`, `flow/` (`orifice.rs`, `valve.rs`), `crank.rs`, `load.rs`, `preset.rs`, `params/` ;
`crates/sim-core/tests/*.rs` ; `crates/sim-core/benches/cylinder.rs` ;
`crates/sim-core/examples/single_cylinder.rs` ; `validation/reference/single_cylinder_4t_si.toml` ; squelettes compilables de
`sim-audio` et `app` ; `.github/workflows/ci.yml`.

**Résultat montré** : sortie de `cargo run --release -p sim-core --example single_cylinder` :
- balayage de régime (PMI, PME, couple, puissance, rendement volumétrique, CSE, p_max, cliquetis) en régime
  thermique établi ;
- comparaisons 1 vs 2 bougies (durée de combustion 10-90 %, avance optimale) et 2 vs 4 soupapes (rendement
  volumétrique à haut régime) ;
- températures de paroi (face feu, soupape d'échappement, piston, chemise, liquide, huile), montée en
  température depuis un démarrage à froid, bilan énergétique ;
- CSV P-θ, P-V et températures dans le dossier de travail ; résultats de `cargo test` et `cargo bench`.

## 20. Vérification

- `cargo build --workspace`, `cargo clippy --workspace -- -D warnings` sans avertissement.
- `cargo test --workspace` : tests du §15 applicables au jalon, verts en local (Windows) et en CI (Linux + Windows).
  En CI, à chaque push (`ci.yml`) : Clippy, tests unitaires et de documentation. Les suites sur moteur complet
  (`crates/sim-core/tests/`, `physics.yml`) seulement si `sim-core`, les préréglages, les mesures de validation ou la
  compilation changent. En local de même : `cargo test --profile ci --workspace --lib --bins`, et
  `cargo test --profile ci -p sim-core` après un changement de physique. Le profil `ci` est `release` sans
  optimisation à l'édition des liens (tests environ 20 % plus lents, recompilation 2,5 fois plus rapide).
- `cargo bench -p sim-core` : temps par pas de cylindre.
- Exemple CLI : valeurs du preset dans les plages du §15, pic de pression 10 à 20° après PMH, la seconde bougie
  raccourcit la combustion, la soupape d'échappement est la paroi la plus chaude.
- Commit « Milestone 1 », push sur `Acidpix/MotorSim` (privé), arrêt et rapport.

---

## 21. Notes d'implémentation — jalon 1

Écarts et précisions constatés pendant la réalisation (à reprendre aux jalons indiqués) :

- **Bougies multiples** : toutes les bougies d'un cylindre partagent un même rayon de front ; le décalage
  d'avance par bougie (`advance_offset`) est stocké mais pas encore appliqué **[S]**.
- **Soupape d'échappement** : sans conduits, l'échange gaz → soupape par l'écoulement d'échappement n'existe
  pas encore ; la soupape reste la paroi la plus chaude mais sa température (≈ 230 °C) est sous-estimée par
  rapport à la réalité (600–750 °C). Corrigé au jalon 2 avec les conduits de culasse (§6.4).
- **Réservoirs** : le gaz refoulé vers l'admission est perdu ; il reviendra par le conduit au jalon 2 **[S]**.
- **Banc** : le radiateur reçoit au minimum `fan_air_factor` = 50 % du débit d'air routier (ventilateur ou air
  de cellule d'essai) **[S]**.
- **CSE** : au jalon 1, sans dissociation, sans inefficacité de combustion (ajoutées au §39) et sans pertes de pompage
  dans les conduits, le rendement était surestimé de quelques pour cent. Le test du preset accepte donc une CSE à partir de 215 g/kWh
  (au lieu de 240) ; avec l'avance optimale limitée par le cliquetis, le preset donne 236 g/kWh au minimum.
- **Coefficients « à vérifier »** marqués dans le code : revus au §39.6 ; il reste surtout les conductances de contact.
- **Performance** : 1,6 µs par pas pour le monocylindre complet (critère : `cargo bench -p sim-core`),
  soit un facteur temps réel ≈ 6,5 à 96 kHz.

---

## 22. Notes d'implémentation — jalon 2

**Réalisé**
- Solveur quasi-1D MUSCL-Hancock + HLLC (`sim_core::pipe`) :
  - énergie absolue, une itération de Newton par pas sur `GasModel::u`, γ figé par cellule ;
  - frottement Blasius ou Haaland, échange gaz → paroi par Colburn ;
  - parois de conduit thermiques : nœuds de 5 cm, conduction axiale, convection naturelle ou forcée et
    rayonnement vers l'ambiance, pas implicite toutes les 1 ms.
- Conditions aux limites et volumes (`sim_core::network`) :
  - soupape ↔ conduit : orifice quasi stationnaire couplé à la caractéristique sortante, résolution bracketée
    d'Illinois ;
  - extrémité ouverte avec correction de longueur 0,6 r ; jonction à pression constante ; volume 0D ;
    papillon ; orifice entre deux conduits.
- Description des conduits dans le preset (`[[pipe]]`, `[[volume]]`, `[[link]]`) et graphe vérifié : chaque
  bout de conduit est utilisé une fois et une seule.
- `presets/single_cylinder_4t_si_2v.toml` : le même moteur à deux soupapes et poussoirs, avec injection au conduit, celui des
  films de carburant du site. `valves.intake_x`, `valves.exhaust_x`, `ignition.plug_x` (et `_y`) placent une soupape ou une
  bougie seule de son espèce, au lieu de la recherche d'implantation : tous les axes sont ici dans un plan de coupe.
- Preset de référence `presets/single_cylinder_4t_si_ducts.toml` :
  - admission : bouche, snorkel, boîte à air 6 L, boîtier et papillon, pipe, conduit de culasse ;
  - échappement : conduit de culasse, collecteur, tube de sortie ouvert.
- Les conduits de culasse cèdent leur chaleur aux nœuds de culasse du modèle moteur. Une part, au prorata
  des surfaces mouillées, va aux tulipes des soupapes **[S]**.
- Acoustique hors ligne (`sim-audio`) :
  - monopôle par bouche, dérivée centrée d'ordre 4, retard fractionnaire de Lagrange d'ordre 3 ;
  - décimation demi-bande avec fenêtre de Kaiser : ondulation inférieure à 10⁻³ dB jusqu'à 20 kHz,
    réjection d'au moins 99 dB ;
  - export WAV en flottant 32 bits, une piste par source plus le mixage.
  - Exemple : `cargo run --release -p sim-audio --example engine_wav -- 2000 7000 6`.
- Validation :
  - tube à choc de Sod (ordre 0,91, erreur L1 relative de 0,8 %) ;
  - résonance fermé-fermé (0,007 %) et fermé-ouvert avec correction de longueur (moins de 1 %) ;
  - conduit à paroi isotherme (0,6 %) ;
  - conservation du système complet (cylindre, conduits, structure, parois de conduits, ambiance) à 10⁻¹³ ;
  - débit d'un conduit court vers un orifice égal à la formule d'orifice à 2 % près.

**Écarts et points à reprendre**
- **Rendement volumétrique à haut régime** : avec conduits, il chute au-delà de 5000 tr/min (0,56 à 6000 tr/min
  au lieu de 0,80 avec les réservoirs du jalon 1). Causes identifiées :
  - Les réservoirs du jalon 1 surestimaient le remplissage : les gaz brûlés refoulés à l'admission y
    étaient perdus et remplacés par du mélange frais. Avec les conduits, ils sont réaspirés.
  - Les longueurs de conduits produisent des effets d'accord marqués (bosse à 4000 tr/min, creux vers
    6000 tr/min). Ils se déplacent avec les longueurs, comme attendu.
  - La distribution modérée du preset ferme l'échappement tôt : recompression des résiduels jusqu'à 4 bar au
    PMH à 6000 tr/min.
  - À valider sur des mesures de référence : l'ampleur exacte des pertes du couplage quasi stationnaire
    soupape ↔ conduit.
- **Papillon et orifices** : la loi d'orifice pousse le débit de la pression d'arrêt amont vers la pression
  statique aval. Pour ne pas perdre toute la pression dynamique du jet, la section est remplacée par une
  section équivalente à la perte de Borda-Carnot `K = (A_p/A_c − 1)²` **[S]**. Le couplage du côté aval de
  `orifice_between` passe seulement par son état d'arrêt **[S]**.
- **Loi de section du papillon** : projection exacte du disque et de l'axe (§39.6).
- **Extrémité ouverte** :
  - l'air entrant est résolu comme une soupape de la section du tube alimentée par l'ambiance, ce qui reste
    valable quand les entropies diffèrent (pot chaud qui aspire de l'air froid) ;
  - en sortie sonique, état sonique pris sur la caractéristique (Benson 1982).
- (Depuis le §39.7, des lois mesurées sur moteur remplacent la suite.) **Corrélation de Caton et Heywood** : remplacée provisoirement par Dittus-Boelter (constantes de Caton et
  Heywood non vérifiées).
- **Frottement de conduit** : n'échauffe pas le gaz (terme absent de l'équation d'énergie) **[S]**.
- **Sous-cyclage CFL** : le flux de frontière reste figé pendant les sous-pas. Avec des cellules très petites
  (moins de 5 mm à 96 kHz) la condition de bout devient instable. Les presets utilisent des cellules de 12 à
  20 mm.
- **Mélange** : il est fait à la bouche d'admission (carburant déjà vaporisé partout dans l'admission) **[S]**,
  jusqu'au jalon d'alimentation (§23.3).
- **Performance** : environ 360 ns par cellule et par pas. Le monocylindre avec ses 7 conduits (≈ 110 cellules)
  tourne à 0,3 × temps réel. Il faut gagner un facteur 4 au moins au jalon 3 (SoA vectorisée, moins
  d'appels à `GasModel`, Δx au plus juste, parallélisme par conduit).

---

## 23. Révision 3 (proposition du 23/12/2026, à valider) — admission, silencieux, alimentation, retours de flamme, refroidissement

Demandes : ne pas négliger le bruit d'admission (tubes, boîte à air) ; silencieux d'échappement présent ou
non, plus ou moins restrictif ; retours de flamme ; refroidissement par eau **ou** par air ; alimentation par
**carburateur ou injection**, toutes deux réglables.

### 23.1 Bruit d'admission (déjà en place au jalon 2)

La bouche d'admission (entrée du snorkel) est une source monopôle sur sa propre piste « intake ». Le bruit
traverse réellement la chaîne bouche → snorkel → boîte à air (volume 0D) → boîtier papillon → papillon →
pipe → conduit de culasse → soupapes. La boîte à air filtre les pulsations et le papillon les atténue
lorsqu'il se ferme. À compléter au jalon 5 :
- résonateur de Helmholtz sur la boîte à air (col = conduit 1D, cavité = volume 0D) ;
- perte de charge du filtre à air [SE] : Δp = K₁ μ u + K₂ ρ u² (loi de Darcy-Forchheimer, coefficients
  issus de la perméabilité du média, à vérifier), désactivable.

### 23.2 Échappement : silencieux présent ou non, restriction réglable

- **Dès le jalon 2** : lien `orifice` (orifice calibré, C_D ≈ 0,61 pour un orifice mince à arête vive,
  ISO 5167-2) placé entre deux conduits. Son diamètre règle la restriction. La contre-pression, la perte de
  puissance et l'atténuation sonore en découlent ; elles ne sont pas imposées.
- **Jalon 5** (inchangé, détaillé) : silencieux assemblés depuis des briques réglables.
  - Chambres d'expansion (volumes 0D ou conduits 1D de grand diamètre).
  - Tubes perforés : rangées d'orifices répartis **[S]**, porosité réglable.
  - Absorbant (laine de roche) : dissipation équivalente de Delany et Bazley 1970 (Appl. Acoust. 3) [SE].
  - Résonateurs, chicanes.
  - Option « sans silencieux », c'est-à-dire tube droit.
  - Validation : perte par transmission comparée à Munjal 2014.

### 23.3 Alimentation en carburant (nouveau, réglable)

Choix par moteur : `[fuel_system] type = "carburettor" | "port_injection" | "direct_injection"`.
Au jalon 2, le mélange est supposé fait à la bouche d'admission **[S]** ; cette simplification disparaît.

**Carburateur** (Heywood 1988 §7.3) [SE] :
- **Venturi** : orifice compressible entre deux conduits. Dépression au col Δp_v = p₀ − p_col, calculée par
  l'écoulement isentropique.
- **Gicleur principal** : ṁ_f = C_D,j A_j √(2 ρ_f (Δp_v − ρ_f g Δh_cuve)), où Δh_cuve est le niveau de cuve
  sous le gicleur (Heywood éq. 7.x, à vérifier). Le débit s'annule sous la dépression d'amorçage.
- **Circuit de ralenti** : orifices après le papillon, débit selon la dépression collecteur, vis de
  richesse.
- **Carburateur à boisseau ou à dépression (CV)** : la levée du boisseau suit la dépression (équilibre ressort
  / membrane). Le profil de l'aiguille fixe la section effective du gicleur selon la levée.
- **Réglages** : diamètre du venturi, gicleurs principal et de ralenti, position de l'aiguille (cran), hauteur
  de cuve, starter (enrichissement), pompe de reprise (carburant ∝ vitesse d'ouverture du papillon).

**Injection** :
- Injection indirecte (dans le conduit) ou directe (dans le cylindre).
- ṁ_inj = C_d A_n √(2 ρ_f Δp_rail), avec débit statique, temps mort, pression de rampe et nombre d'injecteurs.
- **Commande** : temps d'injection direct, ou boucle « calculateur » visant un λ à partir de l'air estimé au
  cycle précédent (cartographie λ(régime, charge) réglable). Phase d'injection (début ou fin, en °V).
- **Coupure en décélération** activable : elle supprime l'essence imbrûlée, donc les pétarades.

**Carburant liquide et film pariétal** — Aquino 1981 (SAE 810494) [SE] :
- une fraction X du carburant se dépose en film sur les parois du conduit ;
- le film s'évapore avec une constante de temps τ (X et τ réglables, valeurs indicatives à vérifier) ;
- les transitoires pauvres ou riches à l'ouverture ou à la fermeture du papillon en découlent ;
- l'évaporation refroidit la charge (h_liq = h_vap − h_fg).

**Mécanique** :
- Le carburant est un terme source d'espèce (et d'énergie) dans la cellule du conduit où il est introduit, ou
  dans le cylindre en injection directe.
- Le mélange devient non uniforme et varie d'un cycle à l'autre, de façon émergente.
- Hors des limites d'inflammabilité (φ < 0,6 environ ou φ > 1,7 environ, Heywood §9.4, à vérifier) [SE], la
  charge ne s'allume pas : c'est un **raté**, et la charge part imbrûlée à l'échappement.

### 23.4 Combustions anormales dans les conduits (nouveau) [SE, désactivables]

**Modèle de réaction par cellule de conduit.**
- Une cellule qui contient un mélange inflammable s'enflamme dans deux cas :
  - **auto-inflammation** : intégrale de Livengood-Wu ∫ dt/τ(p, T, φ) = 1 suivie cellule par cellule, avec un
    délai d'Arrhenius, valeurs de l'iso-octane à vérifier ;
  - **propagation** : contact avec une cellule voisine en combustion ou avec des gaz brûlés chauds.
- Le front avance à S_T = S_L(φ, T, p)·(1 + C·u′/S_L), avec u′ tiré de la vitesse et de la turbulence de
  conduit [SE]. Une cellule brûle en Δx/S_T.
- La combustion est une conversion d'espèces à énergie constante, comme dans le cylindre, donc conservative.

**Phénomènes attendus.** Ils doivent émerger du modèle, pas être programmés.
- **Retour de flamme à l'admission** : la soupape d'admission s'ouvre alors que la combustion n'est pas finie
  (mélange très pauvre, combustion lente, grand croisement, raté partiel). Le front entre dans le conduit de
  culasse et remonte un mélange inflammable (carburateur : tout le conduit ; injection indirecte : seulement
  près de l'injecteur ; injection directe : rien). On entend une détonation à la bouche d'admission.
- **Retour de flamme et pétarades à l'échappement** : des imbrûlés arrivent à l'échappement (raté, mélange
  riche, avance très retardée, décélération papillon fermé sur carburateur). Ils s'enflamment au contact des
  gaz chauds ou par auto-inflammation, ce qui crée un pic de pression dans la ligne et une détonation
  rayonnée par la sortie.
- Un refroidissement de la ligne ou une coupure d'injection en décélération les fait disparaître, là encore de
  façon émergente.

### 23.5 Refroidissement par eau ou par air, pour tous les moteurs

`[cooling] type = "liquid" | "air"`, indépendant du type de moteur.
- **Air** :
  - ailettes sur le cylindre et la culasse : nombre, hauteur, épaisseur, pas ; rendement η = tanh(mL)/(mL)
    (Incropera §3.6) ;
  - convection forcée selon la vitesse d'air (véhicule, ventilateur ou turbine de refroidissement), corrélation
    de Churchill-Bernstein ; convection naturelle au ralenti (Churchill-Chu) ; rayonnement ;
  - pas de liquide : l'huile porte une part plus grande de la chaleur, avec un radiateur d'huile optionnel.
- **Eau** : modèle actuel (pompe, thermostat, radiateur, ventilateur).
- Avec l'air, le moteur chauffe à l'arrêt et le jeu des températures change ; le cliquetis augmente quand la
  culasse est chaude, ce qui découle de T_u et des parois.

### 23.6 Démarrage réaliste, vitesse du démarreur réglable

- **Démarreur électrique** [SE] :
  - moteur à courant continu à caractéristique linéaire, T_d(ω_d) = T_calage·(1 − ω_d/ω_0) ;
  - réduction i jusqu'à la couronne du volant, roue libre : le démarreur se désaccouple dès que le moteur
    le dépasse ;
  - batterie de tension à vide U₀ et de résistance interne R_i : la tension s'effondre au calage ;
  - réglables : vitesse de lancement à vide (via ω_0/i), couple au calage, tension et état de charge de la
    batterie, durée d'appui.
- **Kick** (option moto) : impulsion de couple sur une fraction de tour, énergie réglable.
- **Phases émergentes**, rien n'est scripté :
  - lancement à 150–300 tr/min environ, avec des oscillations de vitesse à chaque compression, issues de
    J(θ), du couple de gaz et de la chute de tension ;
  - premières combustions, emballement, désaccouplement ;
  - stabilisation au ralenti par la butée de papillon ou l'air additionnel.
  - Un moteur noyé, trop pauvre, sans étincelle ou décompressé ne démarre pas, ou démarre mal.
- **Frottement à froid** [SE] : terme de Chen-Flynn pondéré par la viscosité de l'huile selon sa température
  (loi de Vogel, coefficients à vérifier). Le démarreur peine donc à froid.
- **Calendrier** : démarreur, kick, vilebrequin libre et butée de ralenti au jalon 3, pour entendre le démarrage
  en temps réel ; starter, enrichissement à froid et ratés de démarrage au jalon 6, avec l'alimentation.

### 23.7 Répartition par jalon proposée (remplace §17 si validée)

| Jalon | Contenu |
|---|---|
| 1 | fait |
| 2 | conduits 1D, boîte à air, papillon, **orifice de restriction**, bouches admission et échappement, WAV (en cours) |
| 3 | temps réel (avec l'optimisation du solveur 1D, aujourd'hui 0,3 × temps réel), **démarreur électrique ou kick réglable, phase de démarrage et ralenti** |
| 4 | UI, vue 2D, réglages, banc |
| 5 | multicylindre, collecteurs, **silencieux d'échappement et d'admission réglables**, filtre à air, **refroidissement par air ou eau pour tous les moteurs** |
| 6 | **nouveau : alimentation (carburateur réglable, injection indirecte ou directe réglable, film pariétal, ratés) et combustions anormales dans les conduits (retours de flamme admission, pétarades échappement)** |
| 7 | 2 temps (réutilise carburateur et refroidissement par air) |
| 8 | diesel (réutilise l'injection) |
| 9 | turbo et son complet |

---

## 24. Notes d'implémentation — jalon 3

**Réalisé**
- **Moteur d'exécution temps réel** (`sim_audio::runtime`) :
  - fil de simulation, files `rtrb` (commandes, télémétrie à 60 Hz, audio multipiste en Pa) ;
  - sortie `cpal` sur un fil propriétaire, rappel audio sans allocation ni verrou ;
  - ré-échantillonnage `rubato` dans le fil de simulation si la carte n'est pas à 48 kHz.
- **Modes de vitesse** : temps réel, simulation ralentie k ∈ [10⁻⁵ ; 1[ (son coupé par fondu), pause, pas à
  pas (pas, degrés, cycles), maximum. Points de reprise à chaque début de cycle (20 derniers) et retour au
  début d'un cycle. Mêmes trames bit à bit quel que soit le mode.
- **Rendu acoustique physique** (`sim_audio::physical`) :
  - monopôles des bouches, avec réflexion sur le sol (source image, R constant **[S]**) ;
  - absorption atmosphérique ISO 9613-1 (filtre du premier ordre ajusté à 4 kHz **[S]**) ;
  - **bruit de jet** turbulent [SE] : loi de Lighthill W = K ρ_j U⁸ D²/a₀⁵ (K = 5·10⁻⁵, à vérifier), spectre
    centré sur St = f D/U = 0,25, bruit pseudo-aléatoire déterministe ;
  - **bruit de structure** [SE] : force de gaz → 5 modes de bloc de 800 à 5000 Hz. Gains recalés pour
    environ 80 dB SPL à 1,5 m, à vérifier (Austen et Priede).
  - **chocs** [SE] : pose de chaque soupape (m·v de pose) et claquement de piston (inversion de l'effort
    latéral, vitesse √(2F·c/m), jeu c = 30 µm) ; gain à vérifier.
- **Dispersion cycle à cycle** [SE] : σ(ln u′) = 0,10 tiré à chaque cycle (SplitMix64 + Box-Muller, graine du
  preset), ce qui donne un COV de PMI de 1 à 5 % (testé) et casse la périodicité parfaite du son.
- **Démarrage** :
  - démarreur à courant continu (droite couple-vitesse, chute de tension de batterie, roue libre),
    réglable : vitesse de lancement à vide, couple au calage, tension de batterie ;
  - décompresseur automatique réglable (levée, fenêtre, régime de coupure) ;
  - courbe d'avance (10° au lancement, avance nominale à partir de `advance_full_speed`, 1800 tr/min par défaut) ;
  - butée de ralenti, contact d'allumage, limiteur de régime par coupure d'allumage.
  - Le moteur se lance entre 230 et 310 tr/min, démarre en moins de 0,3 s et tient un ralenti vers
    1350 tr/min (testé). Sans le décompresseur, un démarreur de 60 N·m cale sur la compression, comme sur un
    vrai gros monocylindre.
- **Performance** :
  - conduits environ 2× plus rapides et `valve_flux` environ 2,5× plus rapide ;
  - preset de référence à N = 1 (48 kHz interne) avec des cellules de 16 mm à l'admission et 30 mm à
    l'échappement : 1,35 × temps réel. Résultats moteur inchangés à 0,2 % près (PMI 12,45 contre 12,47 bar).
- **Exemples** : `realtime` (son en direct, commandes au clavier) ; `engine_wav` (scénario démarrage, ralenti,
  coups de gaz, montée en régime, rendu en WAV).

**Écarts et points à reprendre**
- La marge temps réel est faible (1,35 × pour un monocylindre). Le multicylindre du jalon 5 demandera un
  parallélisme par conduit, ou le pas de conduit à sa CFL avec flux de soupape moyennés.
- L'état du moteur de rendu n'est pas sauvegardé dans les points de reprise : quelques millisecondes de
  transitoire de filtre après un retour arrière.
- Les commandes envoyées en temps réel s'appliquent à un pas qui dépend de la cadence : le déterminisme est
  exact seulement pour des commandes mises en file en pause ou en pas à pas.
- Quelques sous-alimentations audio au lancement, pendant le remplissage initial du tampon.
- Les chocs sont datés à la fin du pas (fraction 0,5) **[S]**.
- Le frottement à froid (viscosité de l'huile) n'est pas encore modélisé (§23.6, jalon 6).

---

## 25. Notes d'implémentation — jalon 4

**Réalisé** (`cargo run --release -p app`)
- **Interfaces côté `sim-core`** (aucune dépendance graphique) :
  - `EngineGeometry` et `EngineSnapshot` (`engine::snapshot`) : cinématique, levées, zones et rayon de flamme,
    parois, cellules de chaque conduit, volumes, démarreur, dernier cycle ;
  - registre de paramètres `params::registry/get/set/apply_hot`, avec des libellés pour l'interface (français et anglais, §33.4) :
    environ 30 réglages fixes, plus la longueur et le diamètre de chaque conduit, les volumes et les
    restrictions ;
  - les réglages « à chaud » s'appliquent au pas suivant, les autres reconstruisent le moteur à froid.
- **Application egui** (rendu wgpu ; le rendu OpenGL par défaut laissait la fenêtre blanche sur ce poste) :
  - **barre de temps** : temps réel, pause, maximum, ralenti logarithmique de 10⁻⁵ à 1, pas à pas (1 pas, 1°,
    10°, 1 cycle), retour au début du cycle ou au cycle précédent, facteur temps réel et sous-alimentations ;
  - **conduite** : papillon, démarreur à maintenir ou bouton « Démarrer », contact, tenue de régime (banc) ;
  - **réglages** générés depuis le registre, avec bornes, unités, infobulles et reconstruction signalée ;
  - **vue « Moteur »** :
    - coupe animée : vilebrequin, bielle, piston, soupapes inclinées sur le toit, gaz coloré par
      température, pression ou composition, zone brûlée autour des bougies, parois en température ;
    - vue de dessus de la culasse avec les fronts de flamme ;
    - diagramme de distribution circulaire ;
    - conduits colorés cellule par cellule : en pression relative, les ondes sont visibles ;
  - **vue « Cycle »** : P-V (option log-log) avec le point courant ; P-θ et fraction brûlée ; levées et
    débits ;
  - **vue « Banc »** : balayage en régime thermique établi, avance optimale limitée par le cliquetis en option,
    8 courbes, export CSV ;
  - **vue « Son »** : mixage par piste (gain, sourdine, solo), spectre en dB SPL avec maintien des crêtes,
    spectrogramme d'environ 10 s ;
  - **instruments** : régime, pression, températures (liquide, huile, soupape d'échappement, piston, culasse,
    chemise, conduit), thermostat, batterie, avance utilisée, bilan énergétique du dernier cycle, PMI, PME,
    couple, puissance, rendement volumétrique, CSE, cliquetis.

**Écarts et points à reprendre**
- Coupe 2D simplifiée :
  - la zone brûlée est un disque de rayon r_f (pas une vraie coupe de la sphère) **[S, affichage]** ;
  - le désaxage d'axe de piston n'est pas dessiné ;
  - les conduits de culasse sont schématiques.
- Le nom du temps moteur affiché vient du quadrant d'angle, pas des événements de distribution.
- Le moniteur de spectre ne reçoit des échantillons qu'en temps réel (silence par construction dans les
  autres modes).
- Changer de preset rouvre la sortie audio. Une reconstruction qui changerait le nombre de bouches
  demanderait de recréer le moteur de rendu (aucun réglage actuel ne le fait).
- Le « ralenti visuel » (rejouer le dernier cycle pendant que la simulation reste en temps réel, §8.2) n'est
  pas encore fait : seule la simulation ralentie l'est.

### 25.1 Refonte de l'interface (demande du 23/12/2026, réalisée : voir §33)

L'interface du jalon 4 est fonctionnelle mais brute. Une refonte est demandée :
- **Disposition personnalisable** en widgets ancrables, redimensionnables, détachables et empilables en onglets
  (par exemple `egui_tiles` ou `egui_dock`). Chaque vue devient un widget indépendant : coupe, culasse,
  distribution, conduits, P-V, P-θ, banc, spectre, jauges, réglages. Dispositions sauvegardées et nommées.
- **Esthétique travaillée** :
  - thème sombre cohérent, typographie et palette soignées ;
  - jauges analogiques (compte-tours, manomètres) ;
  - coupe moteur plus réaliste (dégradés, ombrage, pièces texturées), animations fluides ;
  - icônes.
- **Commande au clavier et à la manette, touches entièrement paramétrables** (demande du 23/12/2026) :
  - actions : papillon (progressif), démarreur, contact, embrayage et rapports quand le véhicule existera,
    pause, ralenti, pas à pas, retour au début du cycle, coupure des pistes ;
  - **clavier** : papillon progressif avec montée et descente réglables ;
  - **manette** (crate `gilrs`) : gâchette analogique pour le papillon, avec zone morte et courbe de réponse
    réglables ; boutons pour le reste ;
  - écran d'assignation « appuyez sur une touche » ; profils sauvegardés en TOML.
- **Ergonomie** : réglages avec recherche, presets favoris, comparaison de configurations.
- **Maquette de référence** (fournie le 23/12/2026) : [`design/Designer.png`](../design/Designer.png).
  C'est une **inspiration, pas une spécification** : l'interface n'a pas à la reproduire exactement.
  Ce qu'on en retient :
  - **barre de navigation supérieure** à onglets (Accueil, Configuration, Simulation, Analyse,
    Comparaison, Bibliothèque) et **barre d'état** en bas (état de la simulation, moteur, conditions
    ambiantes, temps simulé) ;
  - **grille de cartes** sur fond sombre bleu nuit : titre de carte avec liseré d'accent bleu, coins
    arrondis, icône d'agrandissement, séparateurs fins ;
  - **carte « Moteur »** : fiche technique (architecture, cylindrée, alésage, course, rapport
    volumétrique, distribution, régime maxi) ; **carte « Configuration »** : menu par sous-système
    (architecture, distribution, admission, alimentation, échappement, électronique) qui ouvre les
    réglages correspondants ;
  - **grande vue centrale du moteur** avec sélecteur de vue (ici un rendu 3D ; chez nous la coupe 2D,
    la culasse, les conduits, la distribution) ;
  - **rangée d'instruments** : grandes valeurs numériques avec icône et barre de niveau (régime,
    puissance, couple, températures d'huile et de liquide, pression d'huile, consommation) ;
  - **carte « Conditions »** (température et pression ambiantes, humidité, température initiale du
    liquide) ;
  - **graphes intégrés** : courbes couple/puissance à double axe, données temps réel défilantes avec
    légende à cases à cocher, CSE en fonction du régime, **carte de rendement** (régime × charge,
    échelle de couleurs) ;
  - **contrôle de simulation** compact : lecture/pause/arrêt, régime cible, papillon, durée.
  Adaptations à PistonForge : les valeurs affichées sont des **résultats de simulation** (jamais des
  données constructeur), les cartes deviennent des widgets ancrables (point 1), et on ajoute ce que la
  maquette n'a pas : contrôle du temps (ralenti, pas à pas), pistes audio, spectre, ondes dans les conduits.
  Les grandeurs absentes du modèle (pression d'huile, humidité) n'apparaissent que lorsqu'elles seront
  simulées. La carte de rendement demande un balayage régime × charge du banc (extension du §9).
- **Calendrier** à décider avec l'utilisateur. Le cœur reste découplé de l'affichage (`EngineSnapshot`,
  registre de paramètres), donc la refonte ne touche que la crate `app`.

## 26. Notes d'implémentation — jalon 5

**Réalisé**
- **Multicylindre** (`engine::sim::Engine`, ex-`SingleCylinderEngine`) :
  - N cylindres identiques sur un vilebrequin rigide **[S]** ; le cylindre c voit l'angle local
    θ − φ_c ; J(θ) somme les masses alternatives de tous les cylindres (§4.2) ;
  - `[engine]` : `cylinders`, `arrangement` (`inline`, `v` avec `bank_angle`, `flat`), `firing_order`
    (allumage régulier 720°/N) ou `firing_angles` (irrégulier), `cylinder_pitch` ;
  - résultats par cylindre (`CycleResult::cylinders`) et du moteur entier ; frottement Chen-Flynn sur la
    cylindrée totale ;
  - chaque cylindre a ses conduits de culasse : liens `valves` et conduits `head_port` portent un
    `cylinder = n`.
- **Collecteurs** : assemblés par le graphe. Les réunions à 3 branches et plus du preset sont de petits
  volumes 0D (0,15 L) : la jonction à pression constante (§7.3) utilise, pour une branche qui *reçoit*
  le gaz, l'isentrope du gaz déjà présent dans le conduit. Avec un reflux chaud dans un primaire froid,
  elle diverge (Mach 4, 54 K observés) **[S, limite connue]**. Une jonction « plénum de volume nul » avec
  l'entropie du mélange entrant est à faire.
- **Silencieux et filtre** (§23.2, travail d'un sous-agent, intégré) :
  - section perforée `[[perforate]]` couplée à un volume (chambre, résonateur concentrique) ou à un
    conduit concentrique ; trous = orifices quasi stationnaires répartis **[S]**, sans inertance de trou
    **[S]** : le résonateur concentrique est purement résistif (pas de pic accordé) ;
  - garnissage absorbant : résistance de Darcy σ·t en série, σ dans la gamme de Delany et Bazley
    **[SE]** ;
  - filtre à air `type = "filter"` : Darcy-Forchheimer paramétré par un point nominal (2,5 kPa à
    0,1 kg/s) **[SE]** ;
  - validation : perte par transmission d'une chambre d'expansion (m = 4, L = 0,3 m) contre Munjal,
    écart maximal 0,32 dB de 150 à 1100 Hz, première annulation à 570 Hz contre 573 Hz attendus ;
  - résonateur de Helmholtz 1,9 % sous la formule de Rayleigh (tolérance 3 %), après la reprise du
    couplage volume↔conduit ci-dessous (4,4 % avant).
- **Refroidissement** (§23.5, sous-agent) :
  - réseau thermique multicylindre : nœuds par cylindre, liquide et huile communs, conduction entre
    cylindres voisins ;
  - `[cooling] type = "air"` : ailettes de culasse et de cylindre (rendement d'ailette, Churchill-
    Bernstein / Churchill-Chu, rayonnement), soufflante entraînée, radiateur d'huile ;
  - `type = "liquid"` avec ventilateur électrique à thermocontact (hystérésis).
- **Preset de référence** `presets/inline4_4t_si.toml` : 4 cylindres en ligne 2,0 L 16 soupapes
  (le cylindre du monocylindre × 4), allumage 1-3-4-2, boîte à air 8 L + filtre, papillon 60 mm,
  plénum 3 L, pipes de 300 mm, collecteur 4-2-1 (1+4, 2+3), silencieux absorbant à tube perforé,
  refroidissement liquide avec ventilateur.
- **Temps réel** (§14) :
  - pool de threads persistants (`parallel::StepPool`) en attente active, qui se met en sommeil après
    quelques centaines de microsecondes sans travail ;
  - par pas : étage 1 des cylindres + flux de tous les liens + sources des perforés en une passe
    parallèle ; étage 2 des cylindres ; avance des conduits + nouveaux états d'extrémité + état
    thermodynamique des cylindres en une passe ;
  - les tâches se prennent par compteur atomique, chacune écrit ses propres sorties, les sommes
    (volumes, bilans) se font dans un ordre fixe : **résultat identique bit à bit quel que soit le nombre
    de threads** (test) ;
  - maillage du preset : 30 mm à l'admission, 40 mm à l'échappement (environ 10 cellules par longueur
    d'onde jusqu'à 1,2 kHz et 1,6 kHz).
- **Son** :
  - **sortie** (non physique, sur le mixage final seul ; les pistes, le moniteur et le spectre restent en Pa) :
    - **niveau égalisé** (par défaut, désactivable) : coupe-bas du second ordre à 20 Hz, adoucissement des aigus
      (plateau de −4 dB autour de 5 kHz), un **gain fixe par moteur et par point d'écoute**, puis un **compresseur**
      qui suit le signal. L'ancienne normalisation (suiveur de crête, retour en 2 s) faisait pomper le son de
      10 à 13 dB pendant une montée et montait jusqu'à +40 dB dans les silences ;
    - compresseur (`runtime/stage.rs`) : sous le niveau de normalisation, les deux tiers de l'écart sont rendus par défaut (rapport 3, 24 dB
      au plus), rien sous −75 LUFS ; niveau pondéré K moyenné sur 100 ms, gain descendu en 30 ms, remonté en
      800 ms. Sans lui le ralenti est 20 à 40 dB sous la pleine charge. Des claquements isolés (ratés au ralenti
      du V12) le font encore descendre puis remonter ;
    - le gain vient du niveau perçu à pleine charge (pondération K, UIT-R BS.1770, `sim_audio::loudness`), à
      mi-régime et à 90 % du régime maximal, le plus fort des deux ramené au niveau de normalisation (−14 LUFS par défaut). Moteurs livrés :
      `crates/app/src/levels.toml`, à réécrire après un changement du son ou d'un moteur
      (`cargo test --release -p app write_shipped_levels -- --ignored`). Autres moteurs : calcul en arrière-plan
      à l'ouverture ou à l'enregistrement, gardé dans le dossier des réglages. Pendant la modification d'un
      moteur, ce gain ne bouge pas ;
    - **niveau calibré** (case décochée) : 200 Pa = pleine échelle, sans filtre ni compresseur ;
    - réglages de l'onglet son, gardés dans les préférences : niveau de normalisation (−24 à −8 LUFS), compression
      (0 à 100 %) et gain de sortie (−18 à +12 dB, après le compresseur). Les monocylindres à échappement ouvert,
      très impulsionnels, n'atteignent pas le niveau demandé : le limiteur les retient à plein régime ;
    - dans les deux cas, **limiteur de sécurité** à anticipation (3 ms, −1 dBFS, retour 150 ms), qui baisse le
      gain sans déformer l'onde ;
    - la sortie attend 20 ms de réserve avant de commencer, ou de reprendre après un trou ;
    - contrôle hors ligne de tous les moteurs :
      `cargo run --release -p sim-audio --example sound_check -- out/son` ;
  - **point d'écoute** au choix : pilote (au-dessus du moteur, près de l'admission, par défaut), bord de
    piste à 4 m, derrière l'échappement, près de l'admission. Le son est recalculé pour ce point
    (distances, retards, réflexion au sol) : c'est la façon physique de rendre l'admission plus présente ;
  - une source de structure par cylindre, chocs attribués à leur cylindre.
- **Interface** : sélecteur du cylindre affiché (coupe, culasse, cycle), bandeau de tous les cylindres
  (pression, temps moteur, combustion), refroidissement par air affiché, preset en argument
  (`cargo run --release -p app -- presets/inline4_4t_si.toml`).

**Corrections de fond trouvées pendant le jalon**
- `volume_pipe_flux` (conduit débouchant dans un volume) entièrement couplé par caractéristiques :
  - un conduit au repos plus haut en pression que le volume restait figé (la face gardait la pression du
    conduit, comme un mur ; la boîte à air du 4 cylindres se vidait sans être réalimentée) ;
  - l'entrée vers le conduit passait par une tuyère qui ignorait ce que le conduit pouvait accepter :
    instabilité pas à pas sur un petit volume raide ;
  - désormais : entrée par le couplage de `valve_flux` (aire A/√(1+ζ)), sortie à la pression du volume
    sur la caractéristique sortante du conduit (Benson 1982, comme la jonction).
- `valve_flux` (soupapes, papillon, orifices) : avec une aire effective proche de celle du conduit et un
  vide à l'aval (reprise pleins gaz après une décélération), aucune racine subsonique n'existe et la
  résolution aboutissait à un mur (132 MPa dans le boîtier papillon). L'extrémité du conduit s'amorce
  désormais à l'état sonique de sa caractéristique (Benson 1982), comme pour les bouches ouvertes.
- `orifice_between` : vitesse transportée à l'aval limitée à la vitesse du son **[S]**.

**Résultats (4 cylindres, régime thermique établi, pleine charge ; valeurs actuelles au §39.5)**

| tr/min | PME (bar) | couple (N·m) | puissance (kW) | rendement volumétrique | CSE (g/kWh) |
|---|---|---|---|---|---|
| 1500 | 11,5 | 183 | 29 | 0,92 | 222 |
| 2500 | 11,2 | 178 | 47 | 0,91 | 225 |
| 3500 | 11,0 | 176 | 64 | 0,92 | 232 |
| 4500 | 10,2 | 163 | 77 | 0,92 | 250 |
| 5500 | 7,3 | 117 | 67 | 0,76 | 289 |
| 6500 | 4,4 | 70 | 48 | 0,61 | 384 |

(Preset de référence, maillage de 30/40 mm ; les PMI des quatre cylindres diffèrent de moins de 2 %.
Scénario au démarreur : lancement à 0,2 s, ralenti vers 1200 tr/min, coups de gaz, montée pleins gaz
jusqu'au limiteur de 6800 tr/min.)

**Écarts et points à reprendre**
- **Rendement volumétrique à haut régime trop faible** (0,61 à 6500 tr/min), comme au jalon 2 :
  coefficients de débit des soupapes, cames modérées, à valider. La puissance maximale (environ 77 kW à
  4500 tr/min) est basse pour un 2,0 L 16 soupapes.
- **CSE minimale trop basse** (222 g/kWh contre 240 à 290) : dissociation négligée (§4.3) et frottement
  à revoir.
- **Refroidissement par air : niveau de température à calibrer.** Les tendances sont justes (plus d'air,
  culasse plus froide ; pas de liquide), mais à 4000 tr/min pleine charge avec soufflante à 30 m/s la
  culasse reste vers 640 K et l'huile vers 630 K. Deux causes : le coefficient d'échange sur les ailettes
  (corrélation de cylindre en écoulement transverse sur le diamètre d'enveloppe, environ 55 W/m²K à
  20 m/s) et le chemin thermique de l'huile (la moitié du frottement, aucune sortie sans radiateur
  d'huile). Même en refroidissement liquide, l'huile est trop chaude (environ 460 K).
- **Temps réel du 4 cylindres pas encore atteint sur ce poste** (6 cœurs, 12 threads) : 22 à 25 µs par
  pas sur 4 threads (budget 20,8 µs), soit 0,85 à 0,9 × le temps réel ; le rendu audio ne coûte que
  0,4 µs par pas. Au-delà de 4 threads le gain est faible : la part séquentielle (bilans, événements,
  intégration de Heun) et les synchronisations dominent. Le monocylindre tourne à 15,7 µs par pas
  (1,3 × le temps réel). Le noyau du solveur 1D a été optimisé (environ 1,4 × plus rapide par cellule,
  résultats identiques à 1e-12 près, sous-agent) ; les leviers restants sont un pas d'échappement plus
  grossier, la parallélisation des événements par cylindre, ou un poste plus rapide.
- Une reconstruction qui change le nombre de bouches ou de cylindres recrée la sortie audio (le rendu
  physique dépend de la disposition des sources).

## 27. Après le jalon 5 — temps réel multicylindre et fréquence interne réglable

### 27.1 Accélérations (sans changement de résultat à 48 kHz)

- Thermique des parois : gradient conjugué préconditionné (Jacobi) sans matrice, au lieu de l'élimination
  de Gauss dense en O(n³) ; le réseau du V24 compte plusieurs centaines de nœuds.
- Événements par cylindre (étincelle, fin de combustion, chocs, poses de soupapes) calculés en parallèle,
  avec un générateur aléatoire et des tampons de sortie par cylindre (déterministe, identique au calcul
  séquentiel bit à bit) ; parois des conduits en parallèle.
- Presets V8, V12 et V24 générés par `tools/gen_multicyl.py`.

### 27.2 Fréquence interne continue de 20 à 192 kHz

Jusqu'ici la fréquence du calcul physique valait 24, 48, 96 ou 192 kHz. Elle est désormais réglable en
continu de 20 à 192 kHz (`simulation.rate_multiplier` × 48 kHz ; reconstruction du moteur).

- **Sortie audio à 48 kHz quelle que soit la fréquence interne.** 48, 96 et 192 kHz : décimation exacte
  par demi-bandes (§8.1). 24 kHz : interpolation demi-bande. Toute autre fréquence : rééchantillonneur à
  rapport quelconque par interpolation à bande limitée (Smith et Gossett, ICASSP 1984 ; Smith, « Digital
  Audio Resampling », CCRMA 2002) : sinc fenêtré de Kaiser, 24 passages par zéro de chaque côté, coupure à
  0,45 × min(f_in, 48 kHz), 90 dB de réjection, noyau tabulé à 512 points par échantillon, latence de
  24/(2·0,45) échantillons d'entrée. Une valeur à moins de 0,25 kHz de 24, 48, 96 ou 192 kHz est
  ramenée sur elle pour profiter des filtres exacts. Sous 48 kHz le son n'a pas de contenu au-dessus de
  0,45 × la fréquence interne **[S]**.
- **Limiteur de positivité des débits de soupape [S]** : le flux d'une face de soupape est calculé une
  fois par pas et maintenu pendant les sous-pas CFL du conduit de culasse. À grand pas et forte
  aspiration (7900 tr/min papillon fermé à 20 kHz), il vidait la cellule d'extrémité. Le débit sortant
  du conduit est limité à 25 % de la masse de la cellule par pas ; le même flux limité est appliqué des
  deux côtés (conservation exacte). Inactif à 48 kHz (résultats identiques bit à bit).
- **Limite basse 20 kHz.** À 16 kHz le monocylindre à conduits diverge au ralenti à l'ouverture de la
  soupape d'admission : la force de pression de la face, maintenue sur 4 sous-pas du conduit, fait osciller
  la cellule d'extrémité d'un pas à l'autre. Recalculer les faces de soupape à chaque sous-pas du conduit
  lèverait cette limite et la perte de précision ci-dessous (à faire).

Précision par rapport à 48 kHz (cycles convergés, PMI) :

| Moteur | Régime | 30 kHz | 24 kHz | 20 kHz |
|---|---|---|---|---|
| Monocylindre à conduits | 4000 tr/min | 0 % | −2,4 % | −6 % |
| Monocylindre à conduits | 7000 tr/min | −6 % | −16 % | −24 % |
| 4 cylindres | 4000 tr/min | — | −2 % | −3 % |
| Monocylindre sans conduits | 1500 à 7000 tr/min | < 1 % jusqu'à 12 kHz | | |

Vitesse (poste à 6 cœurs, 4000 tr/min, facteur temps réel) :

| Moteur | Cellules | 48 kHz | 24 kHz | 20 kHz |
|---|---|---|---|---|
| 4 cylindres | 203 | 1,05 | 1,84 | 1,98 |
| V8 | 362 | 0,62 à 0,67 | 1,06 | 1,19 |
| V12 | 490 | 0,43 à 0,54 | 0,84 | 0,92 |
| V24 | 834 | 0,27 à 0,32 | 0,48 | 0,53 |

Passer de 24 à 20 kHz ne rapporte qu'environ 10 % : le coût des conduits est fixé par la condition CFL
(par seconde simulée, il ne dépend pas de la fréquence interne ; les sous-pas passent de 18 à 60 par pas
sur le V24), seuls les cylindres et les frais fixes par pas diminuent. Le V12 et le V24 en temps réel
demandent donc de réduire le coût des conduits (mailles plus longues à l'échappement) ou les frais fixes
par pas, ou un poste plus rapide.

### 27.3 Taille des mailles réglable, profil par phase, plus de threads

- **`simulation.cell_scale`** (0,5 à 3, défaut 1 ; reconstruction) multiplie le Δx de tous les conduits.
  Le coût du solveur 1D varie comme 1/Δx² (cellules × sous-pas CFL). Un conduit qui avait au moins trois
  cellules en garde au moins trois (conduits de culasse, sections de silencieux). Effet sur le cycle du
  4 cylindres à ×2 : moins de 1,3 % de PMI jusqu'à 6000 tr/min. Ce qui se dégrade, c'est la résolution
  des ondes : la fréquence bien résolue dans les conduits est divisée par le facteur **[S]**.
- **Profil par phase** de `Engine::step` (`Engine::profile`, une lecture d'horloge par phase) et exemple
  `realtime` (`-- <preset> [threads] [kHz] [mailles]`). V24 à 24 kHz, un thread, par pas : conduits
  123 µs, liaisons et perforations environ 60 µs (69 liaisons de volume à 0,5 µs, 52 jonctions à 0,4 µs),
  cylindres 2 × 24 µs, reste 15 µs. Le calcul par cellule coûte 85 à 100 ns quelle que soit la longueur
  du conduit (primitives 20 à 34, HLLC 26, prédicteur 17, pentes 13, mise à jour 10 ns) : pas de gain
  facile, le noyau est déjà vectorisé.
- Un démarrage à chaud des racines (jonctions, liaisons de volume) a été essayé puis retiré : 4,2
  itérations de Newton par jonction avec ou sans, gain sous le bruit de mesure.
- Comptage des cellules perforées calculé une fois (il était refait à chaque cellule, en O(n²)).
- **Threads automatiques : jusqu'à 8** (une par 50 cellules, deux threads logiques laissés à l'audio et
  à l'interface). Sur ce poste (6 cœurs, 12 threads), 8 est le meilleur réglage pour le V24 ; 10 n'apporte
  rien et 12 s'effondre (les threads de calcul en attente active concurrencent les autres).

Meilleurs réglages mesurés pour le temps réel (machine non dédiée : ±20 % d'une mesure à l'autre) :

| Moteur | Réglage | Facteur temps réel |
|---|---|---|
| 4 cylindres | 48 kHz | 1,05 |
| V8 | 24 kHz | 1,0 à 1,4 |
| V12 | 24 kHz, mailles × 1,5 | 1,28 |
| V24 | 20 kHz, mailles × 2 | 0,92 à 0,99 (scénario complet avec démarrage : 0,83) |

Le V24 est à la limite du temps réel sur ce poste. Pour aller plus loin : recalculer les faces de soupape à
chaque sous-pas des conduits (descendre sous 20 kHz sans perte de précision), regrouper les petits
conduits (le V24 en compte 115, 7 cellules en moyenne), ou un poste plus rapide.

### 27.4 Faces de soupape recalculées à chaque sous-pas, mode précision, étude de convergence

**Faces de soupape par sous-pas (prédiction-correction) [S].** Le cylindre est intégré par Heun avec le
débit de soupape de ses deux étages, comme avant. Le conduit de culasse, à chacun de ses sous-pas CFL,
résout la face à partir de l'état courant de sa cellule d'extrémité et de l'état du cylindre et de la
section de soupape interpolés linéairement entre le début du pas (étage 1) et sa fin prédite (étage 2).
Le cylindre reçoit ensuite l'écart entre la moyenne temporelle de ces flux et le flux maintenu : la
conservation reste exacte, et l'état du cylindre est recalculé. Sans sous-pas, le résultat est identique
bit à bit à l'ancien (`simulation.valve_substeps`, activé par défaut).

Effet (PMI, cycles convergés, par rapport à 48 kHz) : monocylindre à conduits à 20 kHz, −0,3 % à
4000 tr/min et −0,2 % à 7000 tr/min, contre −6 % et −24 % auparavant. Le 4 cylindres reste à −2 % à
24 kHz et −3 % à 20 kHz : ses conduits d'admission n'ont presque pas de sous-pas, l'écart vient du
couplage explicite au premier ordre des cylindres et des petits volumes de collecteur avec l'état figé
des extrémités de conduits. À 16 kHz le monocylindre diverge encore (faces de jonction et de volume
maintenues sur les sous-pas) : la limite basse reste 20 kHz. Coût en temps réel non mesurable.

**Mode précision** (`simulation.precision`, case dans les réglages et dans le banc) : 192 kHz, mailles
× 0,5, parois toutes les 0,1 ms, tables de flamme deux fois plus fines. Les conduits n'ont alors plus de
sous-pas : toutes les faces (soupapes, jonctions, volumes, papillon, filtre) sont résolues à chaque pas.
Environ 16 fois le coût du temps réel ; destiné au banc et aux études, pas au son en direct. Les
réglages restent ajustables un par un ; le pas de la thermique des parois est devenu un paramètre
(`simulation.thermal_step`).

**Diagnostics numériques** (`Engine::numerics`) : pas où le limiteur de combustion ou le limiteur de
débit sortant a agi, sous-pas CFL. Constat : le limiteur de combustion agit à 48 kHz (environ 0,5 % des
pas en fin de combustion sur le 4 cylindres) et jamais à 96 kHz ou plus ; l'ancien commentaire qui le
disait inactif à 48 kHz était faux.

**Étude de convergence** (`engine::convergence`, exemple `convergence`, onglet Banc) : le même point
(pleine charge, régime thermique établi, cycles convergés à 1e-3) à trois niveaux, pas de temps et
mailles divisés par 2 à chaque niveau (nombre de CFL constant), le plus fin étant le profil précision.
Ordre observé, extrapolation de Richardson et indice GCI (Roache 1994 ; Celik et al., J. Fluids Eng. 130,
2008, coefficient de sécurité 1,25). Limites signalées : les conduits qui gardent leur minimum de trois
cellules ne sont pas raffinés en espace, la thermique des parois et les tables de flamme gardent leur
réglage sur les trois niveaux **[S]**.

Résultats à 4000 tr/min :

| Grandeur | Monocylindre : fin / extrapolé / GCI | 4 cylindres : fin / extrapolé / GCI (ordre) |
|---|---|---|
| PMI (bar) | 11,828 / 11,828 / 0,002 % | 13,083 / 13,088 / 0,05 % (2,4) |
| Remplissage | 0,9173 / 0,9173 / 0,003 % | 0,9656 / 0,9662 / 0,08 % (2,0) |
| p max (bar) | 45,93 / 45,93 / 0,005 % | 79,11 / 79,13 / 0,04 % (3,4) |

Sur le 4 cylindres l'ordre observé est proche de 2 (domaine asymptotique) ; sur le monocylindre il
vaut 3,7 à 4,5, ce qui rend l'indice seulement indicatif. Le réglage temps réel du 4 cylindres (48 kHz,
mailles × 1 : PMI 12,87 bar) est à environ −1,7 % de la valeur extrapolée : c'est l'ordre de grandeur de
l'erreur de discrétisation du mode temps réel.

### 27.5 Thermique : régime établi et soupapes

- **`warm_up` avec rétroaction de la paroi.** Le point fixe thermique figeait la puissance moyenne reçue
  par chaque paroi pendant deux cycles, puis intégrait la thermique seule pendant 2 h : une paroi plus
  chaude recevait autant de chaleur qu'une paroi froide, d'où des itérations oscillantes quand la chaleur
  s'évacue mal (refroidissement par air). Désormais la chaleur des gaz du cylindre suit la température
  de paroi : `G (T_eff − T_paroi)` avec la conductance moyenne `G = <h A>` et la température de gaz
  effective pondérée par h, `T_eff = <h A T_gaz> / <h A>` (Heywood 1988 §12.4). Les autres apports
  (chaleur des conduits de culasse, frottement) restent à leur puissance moyenne. Le contact de siège est
  pondéré par la fraction du temps où la soupape est posée (il restait figé dans l'état du dernier pas).
  Convergence monotone : moins de 2 K d'écart sur la culasse entre 2 et 4 itérations. Le pas de cette
  intégration garde `G dt / C ≤ 0,2` sur chaque nœud (terme explicite).
- **Conduction interne des soupapes [S].** Le nœud de soupape (température moyenne) était relié à la
  culasse par le seul contact du siège et du guide : les soupapes restaient à quelques kelvins de la
  culasse (toutes vers 430 K). En série avec ces contacts : le disque de tête vers le siège, flux
  quasi uniforme sur la face, écart moyen–périphérie `Q / (8 π k t)` (conduction radiale avec génération
  uniforme, Incropera 2011 §3.5.2), épaisseur effective 0,1 × diamètre ; la tige libre vers le guide,
  `L / (k π d² / 4)`, L = 30 mm. Monocylindre à 4000 tr/min pleine charge : admission environ 520 K,
  échappement environ 730 K (la littérature donne 900 à 1000 K au centre d'une tête d'échappement, la
  moyenne du nœud est plus basse).

**Refroidissement par air : écart restant, non corrigé faute de référence.** Avec la soufflante par
défaut (30 m/s à 3000 tr/min), la culasse refroidie par air est plus froide (371 K) que la culasse
refroidie par liquide (394 K), et à 15 m/s la culasse (407 K) reste plus froide que le cylindre (480 K)
et l'huile (470 K). Sur un moteur réel la culasse est la partie la plus chaude. Le bilan des flux montre
que c'est la répartition qui pèche, pas le total (10,9 kW au refroidissement en liquide, 19 % de
l'énergie du carburant, dans la plage 15 à 30 % de Heywood) : la face de culasse ne reçoit des gaz
qu'environ 1,4 kW contre 2,5 kW pour la chemise, car Woschni applique le même coefficient à toutes les
surfaces **[SE]** et la chemise est la plus exposée pendant la détente ; le cylindre reçoit en plus
1 kW du piston par les segments et 2,1 kW de l'huile. Corriger demande une répartition de référence
(mesures de flux par surface ou bilan thermique publié d'un moteur refroidi par air) : à décider.

### 27.6 Répartition publiée de la chaleur des gaz entre culasse, piston et chemise [SE]

Woschni (SAE 670931) applique le même coefficient à toutes les parois ; la chemise, exposée le plus
longtemps pendant la détente, prend alors trop de chaleur (monocylindre : 34 à 40 % au lieu d'environ
27 %). Modèle ajouté, désactivable (`heat.surface_split`, défaut activé) : un multiplicateur de Woschni
par groupe (culasse avec soupapes, piston, chemise), ajusté à chaque cycle allumé pour que la répartition
moyenne suive la littérature, au même total que Woschni.

- **Source** : A. Broatch, X. Margot, J. García-Tiscar, J. Escalona, « Validation and Analysis of Heat
  Losses Prediction Using Conjugate Heat Transfer Simulation for an Internal Combustion Engine », SAE
  2019-24-0091 (moteur à allumage commandé, transferts conjugués validés par des mesures) : culasse
  37,6 à 39,8 %, piston 33,5 à 34,7 %, chemise 26,7 à 27,7 % de la chaleur des gaz vers les parois ;
  valeurs reprises dans Z. Mills et al., « Impact of Materials Properties on Higher-Temperature Engine
  Operation », SAE Int. J. Adv. & Curr. Prac. in Mobility 4(2), 2021, doi:10.4271/2021-01-1142,
  tableau 2, qui cale de la même façon des multiplicateurs par paroi d'un moteur essence à injection
  directe. Valeurs retenues : milieux des plages, 38,7 / 34,1 / 27,2 %. Soupapes comptées avec la culasse
  **[S]**.
- **Ajustement** : chaleurs non multipliées `R_g = Q_g / m_g` moyennées exponentiellement sur les cycles
  allumés (poids 0,2 : la chaleur nette de la chemise varie d'environ ±10 % d'un cycle à l'autre, surtout
  pendant l'admission où la chemise réchauffe la charge), puis `m_g = cible_g Σ R̄ / R̄_g`. Le point fixe
  donne exactement la répartition cible. Moyennes remises à zéro après chaque saut thermique de
  `warm_up`.
- **Multiplicateurs obtenus** : 4 cylindres à 2000 tr/min 1,12 / 0,96 / 0,91 (Woschni seul y était déjà
  proche) ; monocylindre à 4000 tr/min 1,26 / 1,06 / 0,73.

**Comparaison aux températures de surface publiées** (Mills et al. 2021, tableau 3, moteur essence léger
à 2000 tr/min, d'après les références [5–8] de cet article) avec le 4 cylindres 2,0 L à 2000 tr/min,
11,5 bar de PME, refroidissement liquide :

| Paroi | Simulation | Littérature |
|---|---|---|
| Face de culasse | 143 °C | 110 à 180 °C (forte charge) |
| Soupape d'échappement (moyenne) | 406 à 417 °C | 350 à 410 °C (face, forte charge) |
| Soupape d'admission (moyenne) | 240 à 245 °C | 210 à 310 °C (face, forte charge) |
| Chemise | 132 à 140 °C | 90 à 130 °C (faible charge) |
| Piston | 140 °C | 170 à 190 °C (faible charge) |

Culasse et soupapes dans les plages ; chemise un peu chaude et piston un peu froid, mais les plages
publiées pour ces deux parois sont à faible charge.

**Refroidissement par air** (monocylindre, 4000 tr/min, soufflante par défaut) : face de culasse 128 °C
(+14 K), cylindre 137 à 147 °C (−11 K). La culasse reste plus froide que le cylindre : l'écart restant
vient du côté air et de la structure. En particulier l'huile cède environ 2 kW au nœud « bloc », qui en
refroidissement par air représente le cylindre ailetté, alors que sur un moteur réel cette chaleur part
surtout par le carter. Prochaine étape possible : séparer carter et cylindre, et caler les ailettes de
culasse et de cylindre sur les corrélations séparées de Pinkel et Ellerbrock (NACA Report 683, 1940).

### 27.7 Refroidissement par air : carter séparé du cylindre

- **Nœud carter** (refroidissement par air seulement, partagé) : sur un moteur refroidi par air, le
  cylindre ailetté est une pièce boulonnée sur le carter, et l'huile éclabousse le carter, pas le
  cylindre. L'échange huile–paroi (100 W/K par cylindre) va donc au carter ; le carter échange avec
  l'air par sa surface extérieure (0,08 m² par cylindre [typique, à vérifier], même loi de convection
  que le puisard) et avec chaque cylindre par l'embase : conduction sur 30 mm d'aluminium à travers un
  anneau de diamètre extérieur 1,6 alésage [typique], en série avec la résistance de contact d'un joint
  boulonné aluminium–aluminium, 2,75·10⁻⁴ m²·K/W (Incropera 2011, tableau 3.2, interface remplie d'air).
  Masse 3 kg par cylindre [typique, à vérifier]. Le refroidissement liquide est inchangé.
- **Effet** (monocylindre pleine charge, soufflante 30 m/s) : à 4000 tr/min, masse de culasse 110 °C
  contre cylindre 105 °C (avant : 110 °C contre 115 °C) ; à 2500 tr/min, 106 °C contre 93 °C ; huile
  146 °C et 120 °C. À 15 m/s les deux sont à égalité (152 °C et 153 °C) : sur un moteur réel la culasse
  devrait rester nettement plus chaude.
- **Largeur des ailettes de culasse** : paramètre optionnel `cooling.head_fin_width_ratio` (multiple de
  l'alésage), par défaut l'ancienne géométrie (alésage + 2 parois). Essayé à 2 alésages : la culasse se
  refroidit (82 °C), ce qui confirme que l'écart restant vient de la chaleur reçue par la culasse et le
  cylindre, pas de la surface d'ailettes.
- **Piste non retenue faute de source fiable** : la part du frottement envoyée au cylindre (50 % en
  refroidissement par air, répartition **[S]**). La chaleur de frottement des segments se répartit à
  47 % dans les segments, 21 % dans le film d'huile et 32 % dans la chemise (diesel 6110, Int. J.
  Automotive Technology 2020, doi:10.1007/s12239-020-0147-z), mais la part du frottement total due à
  l'ensemble piston-segments varie selon les sources trouvées de 40 % à environ 75 % (cette dernière
  valeur attribuée à Taylor par un résumé de SAE J2904, citation de seconde main), ce qui donne de 32 %
  à 59 % pour le cylindre, de part et d'autre de la valeur actuelle. Non modifié.

## 28. Notes d'implémentation — jalon 6 (alimentation, ratés, combustion dans les conduits)

### 28.1 Carburant liquide et pouvoir calorifique

- Le lot « carburant » reste une vapeur, mais il entre maintenant dans les gaz à l'enthalpie absolue du
  **liquide** (`GasModel::fuel_h_liquid`) : il s'évapore à l'instant **[S]** et refroidit les gaz de sa
  chaleur de vaporisation. L'enthalpie de formation de la vapeur est ancrée sur PCI(liquide) + h_fg,
  de sorte que 1 kg de liquide injecté, évaporé puis brûlé libère exactement le PCI.
- Iso-octane, données vérifiées sur le NIST Chemistry WebBook : PCI 44,3 MJ/kg (Heywood, recoupé par
  ΔcH°(liquide) = −5461,3 kJ/mol de Prosen et Rossini 1945, moins la condensation de 9 mol d'eau,
  soit 44,34 MJ/kg) ; h_fg = 35,1 kJ/mol = 307 kJ/kg (moyenne NIST) ; c_p liquide 238,6 J/(mol·K)
  (Osborne et Ginnings 1947) ; densité relative 0,69 (fiche ICSC 0496).
- Le mode « prémélangé » (par défaut, jalons 1 à 5) garde un mélange vapeur à la bouche d'admission ;
  il porte maintenant h_fg de plus qu'avant (+0,7 % d'énergie), ce qui a demandé de réenregistrer la
  valeur de référence du test de non-régression des conduits.

### 28.2 Systèmes d'alimentation (`[fuel_system]`)

- `type = "premixed" | "port_injection" | "direct_injection" | "carburettor"`. Avec un système
  d'alimentation, l'admission aspire de l'air pur.
- **Injecteur** : loi d'orifice ṁ = débit statique × √(Δp/Δp_nominal), débit statique en cc/min
  converti en masse par la densité du liquide ; temps mort qui regroupe les rampes d'ouverture et de
  fermeture de l'aiguille **[S]**. Injection indirecte : Δp constant (régulateur référencé au
  collecteur), injecteur à `injector_distance` des soupapes dans le conduit de culasse. Injection
  directe : Δp = pression de rampe − pression cylindre, carburant ajouté à la zone imbrûlée.
- **Calculateur** : au début d'injection, largeur d'impulsion pour viser la richesse `mixture.phi` à
  partir de l'air admis par ce cylindre au cycle précédent (estimation d'air idéale **[S]** ; premier
  cycle : 80 % de la cylindrée à la densité d'admission). Option d'impulsion fixe. Coupure en
  décélération (papillon relâché au-dessus d'un régime). Sur le 4 cylindres en injection indirecte à
  4000 tr/min, la richesse admise vaut 1,000 et le rendement volumétrique dépasse celui du mélange
  prémélangé, grâce au refroidissement par évaporation.
- **Film pariétal** (Aquino 1981, SAE 810494, modèle X-τ) [SE] : une fraction X du carburant mouille la
  paroi et s'évapore avec la constante τ, au même endroit **[S]**. Aucune valeur publiée de X et τ n'a
  pu être vérifiée : X = 0 par défaut (film désactivé). Avec X = 0,3 et τ = 0,2 s, une ouverture
  brusque du papillon donne le trou à l'accélération classique (richesse 0,56, ratés pendant trois
  cycles), par le retard d'un cycle du calculateur et le remplissage du film.
- **Carburateur à venturi fixe** (Heywood 1988, §7.2, carburateur élémentaire complété) :
  - le venturi fait partie des conduits 1D (cône convergent puis divergent) : la dépression au col
    est celle que calcule le solveur, pulsations comprises ;
  - cuve à niveau constant ventilée à la pression d'arrêt de l'entrée du carburateur **[S]** ;
  - gicleur principal au col : ṁ = C_D A √(2 ρ_f (Δp − ρ_f g h)) en régime établi ; la colonne de
    carburant a son inertie, (L/A) dṁ/dt = Δp − ρ_f g h − ṁ|ṁ| / (2 ρ_f (C_D A)²), sans retour vers la
    cuve **[S]**. Sans cette inertie, le modèle quasi statique redressait les oscillations de pression
    du conduit et débitait au ralenti, papillon fermé ;
  - circuit de ralenti : gicleur de ralenti en série (1/A² = 1/A₁² + 1/A₂²) avec l'orifice réglé par
    la vis de richesse, en parallèle avec les trous de progression que le bord du papillon découvre un
    à un ; ils débouchent dans la cellule juste après le papillon **[S]** ;
  - pompe de reprise (volume par ouverture complète, proportionnel à l'ouverture) ;
  - non modélisés **[S]** : ajutages d'air et tube d'émulsion, enrichisseur de puissance, starter ;
  - C_D des gicleurs : 0,61 par défaut, valeur d'un orifice mince (ISO 5167-2) [SE], faute d'une
    source vérifiée pour un gicleur réel.
  - Preset `single_cylinder_4t_si_carb.toml` (venturi 34 mm, gicleur principal 1,52 mm, ralenti
    0,40 mm, vis 0,11 mm, 4 trous de progression de 0,22 mm). Richesse admise :

    | Régime | Papillon | Richesse |
    |---|---|---|
    | 1500 tr/min | ralenti | 1,13 |
    | 3000 tr/min | 10 % | 0,91 |
    | 3000 tr/min | 30 % | 0,82 |
    | 3000 tr/min | 50 % | 0,94 |
    | 4000 tr/min | 100 % | 1,10 |

    C'est le comportement d'un carburateur élémentaire ; les ajutages d'air d'un carburateur réel
    aplatissent cette courbe. Fermeture du papillon à 5000 tr/min : le circuit de ralenti, sous forte
    dépression, enrichit le mélange jusqu'à une richesse de 7, avec des ratés et des combustions à
    l'échappement pendant une dizaine de cycles : les pétarades de décélération.

### 28.3 Ratés

- Limites d'inflammabilité de l'iso-octane dans l'air : 1,1 à 6,0 % en volume (fiche ICSC 0496), soit
  une richesse de 0,66 à 3,8. À l'étincelle, une charge hors de ces limites n'est pas allumée : raté,
  la charge part imbrûlée à l'échappement. Les limites sont fixes **[S]** (ni élargissement avec la
  température, ni effet de la dilution sur l'allumage).
- La fin de combustion se juge maintenant sur la masse brûlable au moment de l'étincelle (avant : sur
  la richesse du réservoir d'admission, qui n'a plus de sens avec une admission d'air pur).

### 28.4 Combustion dans les conduits (retours de flamme, pétarades) [SE]

- **Délai d'auto-inflammation à basse pression** : aucune corrélation publiée n'a été trouvée pour
  l'iso-octane vers 1 atm. J'ai ajusté par moindres carrés une loi τ = A p^a φ^b X_O2^c exp(T_a/T) sur
  les 160 mesures de tube à choc au-dessus de 1000 K de la base de Stanford (Davidson, Hanson et al. :
  Davidson et al. 2002 et Oehlschlaeger et al. 2004 sous argon, 1,1 à 8 atm ; Davidson et al. 2005 et
  Vasu et al. 2005 dans l'air, 15 à 59 atm ; Li et al. 2014, 1,4 à 3 atm). Résultat : A = 9,292·10⁻¹⁰ s,
  a = −0,853, b = 0,247, c = −0,523, T_a = 17 361 K. Écart-type du résidu sur ln τ : 0,47, soit un
  facteur 1,6 ; maximum 1,42. Données et script dans `docs/data/isooctane_ignition_fit.py`. En dessous
  de 1000 K la loi est extrapolée (zone à coefficient de température négatif non représentée).
- **Auto-inflammation par cellule** : intégrale de Livengood-Wu transportée avec le gaz (amont du
  premier ordre **[S]**), avancée seulement au-dessus de 700 K. À 1, la cellule brûle tout son
  mélange dans le pas (temps de dégagement de chaleur non résolu **[S]**) et lance deux fronts.
- **Fronts de flamme** : points qui avancent à u ± S_T. S_T = S_L + u′ (Damköhler 1940, grande
  échelle) avec S_L de Metghalchi et Keck, terme de dilution de Rhodes et Keck, extrapolé au-dessus de
  700 K **[S]**. u′ = vitesse de frottement |u|·√(f/2) (Blasius), l'intensité turbulente au cœur d'un
  écoulement en conduite étant de cet ordre (Pope 2000, §7.3) [SE]. Un front consomme le mélange qu'il
  balaie et meurt dans une cellule non inflammable. Dans la cellule du front, la dilution et la
  richesse sont celles du gaz devant le front, sans les produits qu'il vient de former **[S]**.
  L'extinction par dilution n'est pas représentée dans les conduits **[S]** : la diffusion numérique
  mêle aux cellules en avant du front ses propres produits, et un tel critère éteignait le front à
  tort. Les fronts traversent jonctions, papillons, orifices et filtres ; ils allument un volume 0D
  inflammable (combustion à ρ S_L V^{2/3} **[S]**) ; ils meurent aux bouches et aux soupapes **[S]**.
- **Fronts issus du cylindre** :
  - si une soupape s'ouvre pendant la combustion et que la charge imbrûlée est encore inflammable, un
    front entre dans le conduit de ce côté ;
  - si c'était l'échappement, la flamme reste « vivante » dans le cylindre. À l'ouverture de
    l'admission, elle allume le conduit d'admission si le gaz du cylindre, mélange de brûlé et
    d'imbrûlé, reste inflammable et peut propager une flamme malgré sa dilution (vitesse de flamme
    diluée de Rhodes et Keck positive, fraction brûlée < 0,39, extrapolé). Sans ce critère de
    dilution, chaque lancement provoquait un retour de flamme dans l'admission prémélangée, et le
    moteur calait.
- Combustion = conversion des lots à énergie constante ; température re-résolue par Newton complet.
  Le bilan masse-énergie du système complet est vérifié à 10⁻¹² près avec pétarades et injection
  directe (tests `tests/fuel.rs`).
- **Ce qui émerge** (aucun déclenchement programmé) :
  - étincelle très retardée (30° après le PMH) : la flamme passe à l'échappement et y brûle 1 à 6 mg
    de carburant par cycle, avec de petits retours à l'admission ;
  - pétarades à la décélération du carburateur ;
  - quelques combustions à l'échappement pendant le lancement, où la combustion est lente.
- **Coût** : non mesurable à la précision des mesures (29,2 µs par pas contre 28,5 µs avant, sur le
  4 cylindres, machine chargée) ; une conduite sans mélange chaud ni front est sautée.

### 28.5 Limites connues relevées pendant ce jalon

- **Interfaces de composition dans les conduits** : corrigé après le jalon, voir §29.
- Le monocylindre à conduits (prémélangé, inchangé) n'a qu'un rendement volumétrique de 0,46 à
  7000 tr/min. Examiné après le jalon (§29) : baisse progressive avec le régime, 0,71 sans conduits
  (limite des soupapes), aucun effet d'une prise d'air plus grosse, +7 % avec un collecteur de 48 mm
  au lieu de 40 mm. C'est l'accord et le dimensionnement de l'échappement de ce preset, pas un défaut
  du solveur.

## 29. Correction des interfaces de composition dans les conduits

- **Défaut** : l'équation d'état figée par cellule n'avait qu'une constante d'énergie, celle de la
  composition moyenne de la cellule. La reconstruction MUSCL et le prédicteur donnent aux bords une
  composition différente, mais leur énergie restait calculée avec cette constante. Les enthalpies de
  formation des lots (air, carburant, gaz brûlés) diffèrent de plusieurs MJ/kg, donc l'énergie
  transportée ne correspondait plus aux espèces transportées, d'où des pressions et des vitesses
  parasites aux interfaces.
- **Mesure** : interface transportée à 20 m/s à pression uniforme dans un conduit de 1 m (mailles de
  1 cm), écart maximal sur 1500 pas (test `pipe::tests::contact_interfaces_keep_pressure`) :

  | Interface | Avant | Après |
  |---|---|---|
  | Témoin uniforme | 2·10⁻¹⁵ | 1·10⁻¹⁵ |
  | Frais / brûlé, 300 K | 3,7 % ; 12,5 m/s | 2·10⁻⁷ ; 0 m/s |
  | Air / mélange riche, 300 K | 3,8 % ; 11,6 m/s | 1,5·10⁻⁴ ; 0,03 m/s |
  | Frais / brûlé, 300 / 1000 K | 1,6 % ; 7,8 m/s | 0,25 % ; 0,7 m/s |
  | Air / air, 300 / 1000 K | 0,6 % ; 1,6 m/s | 0,6 % ; 1,6 m/s |

- **Correction** : équation d'état figée linéaire *par lot*, à la température de la cellule :
  e_k(T) ≈ a_k + c_v,k T avec a_k = h_k(T_c) − c_p,k(T_c) T_c. Un état de composition Y a alors
  ρe = ρ Σ Y_k a_k + p Σ Y_k c_v,k / Σ Y_k R_k. Le prédicteur (états conservatifs et retour aux
  variables primitives) et le solveur HLLC (constante d'énergie, γ et vitesse du son de chaque état
  de bord) l'utilisent ; elle coïncide avec l'ancienne au centre de la cellule. Le schéma reste
  exactement conservatif.
- **Reste** : aux interfaces de température, le mélange numérique de gaz dont c_v dépend de T change
  la pression (le mélange réel à volume fixe le ferait aussi, mais la diffusion numérique mélange bien
  plus). Un schéma qui conserve exactement l'énergie ne peut pas l'annuler. La méthode « double flux »
  (Abgrall et Karni 2001, J. Comput. Phys. 169) le fait, au prix de la conservation exacte de
  l'énergie : non retenue.
- **Effet sur le moteur** : 4 cylindres à 4000 tr/min, PMI +0,15 % et rendement volumétrique +0,2 % ;
  monocylindre à conduits à 4000 tr/min pleine charge, rendement volumétrique −1,3 % ; à 2500 tr/min
  et 15 % de papillon, +0,5 %.
- **Fronts de flamme** : avec le nouveau schéma, l'écoulement peut repousser un front dans le gaz
  qu'il vient de brûler ; il est alors replacé dans la cellule suivante au lieu de s'éteindre.

## 30. Notes d'implémentation — jalon 7 (moteur deux temps)

Source principale : G.P. Blair, *The Basic Design of Two-Stroke Engines*, SAE, 1990 (« Blair 1990 »).

### 30.1 Cycle et organisation

- `[engine] cycle = "two_stroke"` : cycle de 360°, une combustion par tour. La durée de cycle n'est plus
  une constante : allumage, injection, événements, fin de cycle (au PMB en deux temps, au PMH
  d'échappement en quatre temps), couple moyen et frottement (tours par cycle) la suivent. Angles
  affichés dans (−180°, 180°].
- Pas de soupapes : la culasse ne porte que les bougies (centrale pour une bougie). Les liens de
  conduits `type = "ports"` (alias de `valves`) relient l'admission au carter et l'échappement au
  cylindre.

### 30.2 Lumières

- Rectangles à coins arrondis (Blair 1990, §5.1.1, fig. 5.1) : section découverte calculée en forme
  close à partir de la position exacte du piston, avec les rayons du bord découvert en premier (haut
  pour l'échappement et les transferts, bas pour l'admission par la jupe). La largeur effective des
  transferts inclut l'angle de remontée, comme chez Blair.
- Calage donné par l'angle d'ouverture ; hauteur par défaut jusqu'à la pleine ouverture au PMB (au
  PMH pour l'admission par la jupe), comme dans les données de Blair (fig. 5.3).
- C_D = 0,75 pour toutes les lumières : valeurs du modèle moteur de Blair (ProgList 5.1, sous-programmes
  d'échappement, de transfert et d'admission) [SE].
- Valve à l'échappement : abaisse le bord supérieur de la lumière à bas régime et se retire
  linéairement entre deux régimes **[S]** (loi de commande, sans dynamique de la valve).

### 30.3 Carter-pompe

- Volume 0D de volume variable V_cc = V_cc,min + A_p (course − x_p), V_cc,min = V_d/(TCC − 1).
  Masses et énergie intégrées avec le cylindre (même schéma de Heun) ; adiabatique **[S]**.
- Transferts : orifice entre carter et cylindre ; conduits de transfert regroupés dans le carter
  **[S]** (Blair les modélise en conduits de 60 mm).
- La pression du carter agit sous le piston (couple, choc de piston). Le travail de pompage ∮ p_cc dV
  est retranché du travail indiqué : PME = PMI − PMEP − PMF (Blair 1990, §5.1.6).

### 30.4 Clapets [SE]

- Chaque lame est une poutre encastrée uniforme réduite à la levée de sa pointe : raideur sous charge
  répartie k = 8EI/L³ (flèche P W L⁴/(8EI), Blair 1990 éq. 6.3.10), première fréquence propre
  f₁ = (1,758/π)√(EI/(m′L⁴)) (éq. 6.3.7, d'après Fleck et al., SAE 871654), qui fixe la masse modale.
  Butées au siège et à la plaque d'arrêt (0,3 L, éq. 6.3.12), chocs inélastiques **[S]**. Section de
  passage y (W + L) par lame en série avec la section des fenêtres **[S]**. Matériaux mesurés par Fleck
  et al. (acier 207 GPa, fibre de verre 21,5 GPa, carbone 20,8 GPa). Amortissement modal 0,05,
  illustratif (pas de source vérifiée).
- Vérification : les fréquences propres retrouvent à 2 Hz près les trois exemples de Blair (261, 144
  et 185 Hz, fig. 6.18). Sur le 125 avec les lames carbone de Blair, la levée maximale atteint 0,214 L,
  dans la plage de 0,15 à 0,25 que rapportent Fleck et al.

### 30.5 Balayage [SE]

- Blair montre que les modèles à deux phases (Benson-Brandham) ne corrèlent pas avec ses mesures au
  banc de balayage monocycle : ln(1 − SE) est linéaire en SR, de pente comprise entre −1 et −2
  (Blair 1990, §3.3.1). Modèle retenu : sa caractéristique mesurée SE = 1 − exp(M·SR + C)
  (éq. 3.3.4), avec M et C des six cylindres de sa fig. 3.14 :

  | Cylindre | Type | Qualité | M | C |
  |---|---|---|---|---|
  | UNIFLOW | lumières, uniflux | très bon | −1,7827 | 0,2094 |
  | SCRE | 3 lumières, en boucle | bon | −1,6709 | 0,1899 |
  | YAM1 | 5 lumières, en boucle | assez bon | −1,6993 | 0,3053 |
  | YAM6 | 5 lumières, en boucle | mauvais | −1,3516 | 0,1435 |
  | CD | croisé classique | moyen | −1,0104 | −0,117 |
  | QUBCR | croisé QUB | bon | −1,6325 | 0,1397 |

  On peut aussi donner des valeurs propres, ou choisir le mélange parfait.
- En simulation, le taux de balayage volumique avance pendant l'écoulement des transferts : volume
  livré à la densité du carter, dilaté du rapport p_carter / p_cylindre, sur le volume instantané du
  cylindre (éq. 5.1.10 à 5.1.12, EXPAND = Ptl/PCl comme dans tous les exemples de Blair). Le décompte
  attend que le reflux vers les transferts soit rendu (§5.1.5).
- Les gaz qui sortent par l'échappement ont la pureté Π = 1 − dSE/dSR = 1 + M(1 − SE), bornée à
  [0, 1]. Leur composition mêle charge fraîche et gaz résiduels, ces derniers pris à l'ouverture des
  transferts. Si le cylindre ne contient pas de quoi fournir ce mélange, il sort son mélange moyen
  **[S]**. L'enthalpie est prise à la température du cylindre **[S]**. Ce sont les flux réels qui
  font évoluer la composition du cylindre : le modèle ne fixe que ce qui sort.

### 30.6 Preset de référence et comparaison

- `single_cylinder_2t_125_gp.toml` : le « 125 Grand Prix » de Blair, avec ses données (fig. 5.3) :
  - alésage × course 54 × 54 mm, bielle 105 mm ;
  - taux de compression piégé 7,2, soit 13,8 géométrique ; taux de compression du carter 1,5 ;
  - échappement de 41 mm ouvert à 81° ; quatre transferts de 15 mm à 114° ; admission par la jupe de
    35 mm ouverte 98° avant le PMH ;
  - pot de détente de sa fig. 5.4(b) ;
  - balayage YAM1 ; rapport air/carburant 12, soit une richesse de 1,26.
  L'avance (30° depuis le §39, 26° avant) est calée pour placer la mi-combustion près du pic de pression de sa simulation
  (14° après le PMH) [calé].
- **Comparaison à 11 500 tr/min** avec la simulation de Blair du même moteur (fig. 5.21 à 5.23) :

  | Cas | PMI | Taux de livraison | SE | TE |
  |---|---|---|---|---|
  | Blair, cycle 3 | 8,07 bar | 0,83 | 0,866 | 0,585 |
  | Blair, cycle 6 | 9,88 bar | 0,91 | 0,916 | 0,717 |
  | Blair, cycle 8, pot en résonance | 12,39 bar | 1,095 | 0,972 | 0,865 |
  | PistonForge, 96 kHz, mailles 15 mm | 8,5 à 8,9 bar | 1,01 | 0,876 | 0,64 |

  PistonForge reste au niveau des cycles de Blair d'avant la résonance du pot (« uptune »), qu'il décrit
  comme fragile et liée à la montée en température des gaz du pot, peut-être à une post-combustion.
  Elle n'apparaît pas en 30 cycles. L'écart porte sur le piégeage.
- **Admission du preset** : carburateur (le même objet que sur les quatre temps : venturi simulé, papillon,
  gicleurs, pompe), boîte à clapets (lames carbone de Blair), puis lumière commandée par la jupe et ses
  fenêtres (calage long, illustratif) ; clapets et lumière sont traversés l'un après l'autre [S]. Le col du
  venturi vaut 0,85 de l'alésage du conduit et les réglages de ralenti sont propres au deux-temps [S]. Au
  banc, la PMI reste vers 5,5 bar contre 6 à 7 avec un mélange préparé, et le moteur est irrégulier vers
  11 500 tr/min (du carburant ressort par la bouche). La comparaison avec Blair garde sa configuration
  (mélange préparé, jupe seule). Non validé avec clapets ni carburateur.
- **Réglage** : un deux-temps met une trentaine de cycles à se stabiliser ; le réglage du gicleur en tient
  compte et garde la résolution du preset (à 48 kHz un bicylindre ne converge pas).
- **Démarrage** : le moteur démarre au démarreur et tourne seul.
- **Coût** : à 96 kHz avec des mailles de 15 mm, 0,45 fois le temps réel sur une machine chargée
  (le monocylindre quatre temps y était à 0,35). À 48 kHz avec des mailles d'échappement de 25 mm :
  1,13 fois le temps réel, mais PMI et taux de livraison −6 %. Le preset garde le réglage fin par
  défaut.
- La correction des interfaces (§29) coûte environ 12 % sur le noyau des conduits (mesures
  alternées : 205 contre 230 ns par cellule sur une machine chargée). Une seule division par
  évaluation de l'équation d'état.

### 30.7 Non représenté

- Conduits de transfert 1D, et chaleur du carter.
- Dynamique de la valve à l'échappement ; distributeur rotatif ; deux temps diesel uniflux et
  compresseur Roots (repris avec le diesel).
- Flamme qui survit jusqu'à l'ouverture des transferts (retour de flamme dans le carter).
- Lumières sur la vue 2D : le cycle et les phases s'affichent, mais pas les lumières (elles sont en 3D, §34.21).

## 31. Notes d'implémentation — jalon 8 (diesel)

### 31.1 Carburant n-dodécane

- `mixture.fuel = "ndodecane"`, substitut du gazole. Données NIST WebBook :
  - PCI du liquide 44,11 MJ/kg : ΔcH°(liquide) = −8086,0 kJ/mol (Prosen et Rossini 1945), moins la
    condensation de 13 mol d'eau ;
  - chaleur de vaporisation 61 kJ/mol, soit 358 kJ/kg ;
  - c_p du liquide 375,3 J/(mol·K).
  - Autres sources : densité 0,749 à 20 °C et limite inférieure d'inflammabilité 0,6 % en volume
    (fiches de données de sécurité) ; limite supérieure non vérifiée, donc pas de limite riche.
- c_p de la vapeur : ajustement par moindres carrés de la forme de Heywood sur les polynômes NASA de
  la base Goos-Burcat-Ruscic (Burcat et Ruscic, ANL-05/20 ; entrée « N-C12H26 », données TRC) entre
  300 et 1500 K. Écart maximal 1,3 %.
- Les limites d'inflammabilité dépendent maintenant du carburant (iso-octane : ICSC 0496).

### 31.2 Combustion par compression (`ignition.model = "diesel"`) [SE]

- **Délai** — Hardenberg et Hase (1979, SAE 790493), recopié du guide théorique ANSYS CFX
  (version 2025 R2, §7.16.3, éq. 7-108) :

  τ = (0,36 + 0,22 S̄p)/(6 N) · exp[E_A (1/(R̃T) − 1/17 190) + (21,2/(p − 12,4))^0,63] s,
  avec E_A = 618 840/(IC + 25) J/mol.

  Les deux termes de l'exposant **s'additionnent** : la §12 de ce document les multipliait, ce qui
  divisait le délai par environ deux. Le délai court depuis le début d'injection (intégrale ∫ dt/τ = 1
  **[S]**). Pas d'allumage sous 12,4 bar. Indice de cétane 51 par défaut, minimum de la norme EN 590.
  Au point de la §31.4 : délai de 9,5° vilebrequin (0,8 ms) à 2000 tr/min.
- **Combustion prémélangée** : le carburant injecté pendant le délai brûle en prémélange. C'est la
  borne physique de la fraction de prémélange. Elle remplace la corrélation de Watson, Pilley et
  Marzouk, dont les constantes n'ont pas pu être vérifiées (article payant, jamais reproduit dans une
  source lisible). Loi de Wiebe (a = 5, m = 2) depuis le début de combustion ; sa durée (10° par
  défaut) n'a pas de source vérifiée.
- **Combustion de diffusion** : vitesse de mélange dans toute la chambre, Chmela et Orthaber (SAE 1999-01-0186), forme
  donnée par Li et al. (Energies 12, 2019, 2000, éq. 25) : ṁ_f = C (√k/∛V) min(m_carburant, m_air/AFR_st). k réunit la
  turbulence du §38, créée surtout par les jets d'injection, et l'énergie du swirl. C = 2,5 **[identifié]** sur le diesel
  mesuré du §39 : la moitié du dégagement de chaleur tombe à 0,6° près (écart quadratique, dix points de 1250 à
  4400 tr/min). La loi précédente (Magnussen et Hjertager, u′/l_T, A = 4) brûlait dix fois trop vite : 195 bar au lieu
  de 148 à 2000 tr/min, pleine charge.
- **Cylindre** : une seule zone pendant la combustion **[S]**, comme l'analyse diesel classique
  (Heywood §14.4). Le modèle à deux zones suppose une zone imbrûlée comprimée de façon isentropique,
  ce que l'injection pendant la combustion fausserait. Le carburant brûle avec son air
  stœchiométrique, en conversion de lots à énergie constante. Raté si le délai n'est pas atteint
  avant la fin du cycle.

### 31.3 Injection et régulation

- Injection directe à rampe commune (loi d'orifice et temps mort du jalon 6). Injection pilote
  optionnelle (masse, avance sur la principale).
- **Commande par quantité** (`fuel_system.control = "quantity"`) :
  - la pédale fixe la fraction de la quantité de pleine charge ;
  - le régulateur coupe linéairement entre le régime nominal et le ralenti haut ;
  - un régulateur de ralenti proportionnel **[S]** remonte la quantité sous le régime de ralenti ;
  - la limite de fumée (λ ≥ 1,4 par défaut, illustratif) s'applique sur l'air du cycle précédent.

### 31.4 Preset et résultats

- `single_cylinder_4t_diesel.toml` : monocylindre générique atmosphérique de 0,5 L à injection
  directe, taux de compression 18, piston à bol (45 × 15 mm), rampe à 800 bar.
  - Valeurs illustratives : soupapes, injecteur, inerties, démarreur.
  - Début d'injection 3° avant le PMH, au maximum de PMI à 2000 tr/min en pleine charge [calé] :
    mi-combustion à 10° après le PMH, pression maximale 98 bar.
- **Résultats** (pleine charge à la limite de fumée, richesse 0,71 ; valeurs actuelles au §39.5) :

  | Régime | PME | CSE | Rendement volumétrique | Mi-combustion | p_max |
  |---|---|---|---|---|---|
  | 1200 tr/min | 7,64 bar | 225 g/kWh | 0,86 | 6,5° | 112 bar |
  | 2000 tr/min | 7,75 bar | 211 g/kWh | 0,81 | 10° | 98 bar |
  | 3000 tr/min | 7,16 bar | 224 g/kWh | 0,79 | 15° | 71 bar |
  | 3600 tr/min | 5,99 bar | 250 g/kWh | 0,74 | 18° | 60 bar |

  À 2000 tr/min la PME et la CSE tombent dans les plages de la §15 pour un diesel atmosphérique à
  injection directe (7 à 9 bar, 200 à 240 g/kWh). À haut régime la combustion devient tardive : le
  début d'injection est fixe, sans courbe d'avance **[S]**.
- **Autres essais** :
  - un indice de cétane plus faible retarde la combustion (à 3° avant le PMH, la pression maximale
    baisse alors) ;
  - pédale relâchée, le régulateur tient le moteur vers 980 tr/min pour une consigne de 850 (écart
    d'un régulateur proportionnel) ;
  - le moteur démarre au démarreur avec un couple de calage de 300 N·m (illustratif) ; avec 150 N·m,
    le démarreur calait sur la première compression, partie du PMB sans élan ;
  - masse et énergie conservées à 10⁻¹² près.
- **Coût** : 0,45 fois le temps réel à 96 kHz sur une machine chargée, comme les autres
  monocylindres.

### 31.5 Non représenté

- Spray : pénétration, évaporation, mur du bol.
- Combustion à deux zones ; NOx et suies.
- Courbe d'avance à l'injection.
- Régulateur avec intégrale.
- Deux temps diesel uniflux et compresseur Roots, reportés au jalon turbo.

## 32. Notes d'implémentation — jalon 9 (turbo et son complet)

### 32.1 Turbocompresseur [SE]

- Liens de conduits `type = "compressor"` et `type = "turbine"` reliés à un `[[turbo]]`.
- **Compresseur** : débit d'état avec l'inertie du système de compression (Greitzer 1976, modèle B),
  dṁ/dt = (A_c/L_c)(Π p₀₁ − p₂), intégré de façon semi-implicite. Caractéristique construite depuis
  la roue (Dixon et Hall 2014, ch. 7), en coefficient de débit φ = ṁ/(ρ₀₁U₂D₂²) et de hauteur
  isentropique ψ = Δh_is/U₂² :
  - travail d'Euler σ − (c_m2/U₂) tan β₂b, glissement de Wiesner (1967) σ = 1 − √cos β₂b / Z^0,7 ;
  - rendement parabolique en φ, illustratif ;
  - sous le pic, cubique de Moore et Greitzer (1986), raccordée en valeur et en pente. Hauteur à
    débit nul : rotation solide entre inducteur et sortie, ψ₀ = ½(1 − D₁²/D₂²). Une première version
    avec ψ₀ = ½ dépassait le pic et supprimait le pompage ;
  - le gaz reçoit Δh = ψU₂²/η ; le reflux passe sans échange de travail **[S]**.
- **Turbine** : tuyère équivalente (Watson et Janota 1982) et rendement total-statique parabolique en
  U/c_s, d'optimum 0,7 (Dixon et Hall, ch. 8). Couple fini à l'arrêt.
- **Arbre** : J ω̇ = τ_t − τ_c − c_b ω. L'énergie cédée par le gaz moins la variation d'énergie
  cinétique du rotor est comptée en pertes d'arbre : le bilan ferme exactement.
- **Vannes à commande pneumatique** (`type = "valve"`) : orifice dont l'ouverture vaut
  (p_mesurée − p_référence − seuil)/plage, bornée à [0, 1] **[S]**, membrane quasi statique.
  - Wastegate : pression de suralimentation contre l'ambiante.
  - Vanne de décharge : suralimentation contre collecteur, débouchant par une bouche, donc audible.
- **Intercooler** : volume 0D avec une conductance UA vers l'air ambiant **[S]**, pertes de charge par
  les coefficients de liaison.

### 32.2 Corrections numériques révélées par les fortes charges

À 19 bar de PME, la bouffée d'échappement des cylindres suralimentés faisait diverger les conduits
d'échappement. Trois défauts, corrigés à la source :

1. **Jet de soupape supersonique** : la vitesse de face issue de la caractéristique dépassait le son
   à faible pression de face. Elle est plafonnée à la vitesse du son, le reste de la quantité de
   mouvement étant perdu par mélange (Borda-Carnot) **[S]**, comme pour les liens orifice et papillon.
2. **Jonction face à un écoulement supersonique** : la loi de branche le long de la caractéristique
   suppose une compression isentropique. En subsonique, une compression réduit le débit massique
   (d(ρu)/(ρu) = dp/(ρa²)·(1 − a/u)). En supersonique elle l'augmente, alors que l'écoulement réel
   forme un choc. Le débit sortant comprimé est donc borné au débit de la cellule ; la borne n'agit
   jamais en subsonique.
3. **Température après un grand changement** : l'inversion de T se faisait en un seul pas de Newton
   amorcé. Elle itère maintenant jusqu'à convergence quand la première correction dépasse 5 K, par
   exemple quand une charge fraîche froide traverse une cellule chaude.

Effet sur les moteurs existants : aucun au troisième chiffre (4 cylindres 13,54 bar, monocylindre
11,92 bar, deux temps 8,55 bar).

Les conduits d'échappement du preset turbo ont 4 cellules : avec 2 cellules, la face de soupape et
la jonction agissent sur les mêmes cellules et se renforcent. Le preset tourne à 96 kHz : à 48 kHz,
ces conduits feraient des sous-pas avec des faces de jonction figées.

### 32.3 Preset `inline4_4t_si_turbo.toml`

- Le 4 cylindres de 2,0 L, avec :
  - taux de compression 9,5, octane 98 ;
  - compresseur Ø 60 mm, 12 aubes, recul de 30° ; turbine Ø 54 mm, tuyère de 7 cm² ;
  - intercooler de 4 L, UA 180 W/K ;
  - wastegate de 25 mm (seuil 0,7 bar) ; vanne de décharge de 28 mm.
  Dimensions de la classe de taille, illustratives.
- **À 4000 tr/min pleine charge** : turbo à 119 000 tr/min, rapport de pression 1,94, wastegate
  ouverte à 20 %, rendement volumétrique 1,66, PME 16 à 19 bar.
  - Le preset tourne en limite de cliquetis : Douaud-Eyzat prédit un cliquetis tardif (25 à 45°
    après le PMH) même avec 10° d'avance. Faute de données, cette corrélation n'a pas pu être jugée
    sous suralimentation.
- **Au lâcher du papillon** :
  - la vanne de décharge de 28 mm s'ouvre en grand et le débit du compresseur reste positif ;
  - sans elle, il s'inverse : le pompage émerge ;
  - avec une vanne de 20 mm, le compresseur pompait encore.
- Masse et énergie conservées à 10⁻¹² près, énergie du rotor et chaleur de l'intercooler comprises.
- Coût : 0,36 fois le temps réel à 96 kHz sur une machine chargée.

### 32.4 Son (refait le 25/12/2026)

La wastegate reste entendue par l'échappement, sans modèle ajouté. Le sifflement et la décharge sont une
**synthèse procédurale [SE]** (`turbo_voice.rs`, `discharge_voice.rs`) pilotée par l'état simulé, sans échantillon
enregistré. Leurs fréquences viennent de la simulation. Leurs **niveaux et leur timbre ne sont pas physiques** : ils
sont choisis par rapport aux autres pistes, sans mesure de référence.

**Défauts de la première version**
- Sifflement : une seule raie à 12 aubes × régime, soit 23,8 kHz à 119 000 tr/min, inaudible. Son niveau suivait la
  puissance du compresseur et se coupait net au lâcher.
- Décharge : la vanne simulée n'a pas de masse. Elle oscille avec ses petits conduits vers 2 kHz pendant les 50
  premières millisecondes : 128 dB au point d'écoute du pilote, contre 101 pour le moteur. Ce pic faisait aussi baisser
  le volume automatique pendant plusieurs secondes.

**Sifflement** (piste « turbo »)
- Une phase d'arbre intégrée depuis la vitesse simulée, quatre raies : ordres 1 et 2 de l'arbre (balourd, 0,5 à 2 kHz),
  aubes principales, toutes les aubes. À partir de dix aubes, en nombre pair, la moitié est comptée comme
  intercalaire **[S]**. Fondu vers 17 kHz et vers la limite de la fréquence interne.
- Souffle large bande lié au débit, plus fort près du pompage. Niveaux lissés sur 30 ms, légère errance aléatoire.

**Décharge** (piste « blowoff »), réglage à chaud `valve.<conduit>.discharge`, clé de preset `discharge`

| Type | Son | Effet sur le moteur |
|---|---|---|
| `atmosphere` (défaut) | trois bandes de bruit (fente, corps, quart d'onde du tuyau) ; niveau et hauteur suivent la vitesse du jet, donc la pression | aucun |
| `recirculated` | la même source, étouffée, à la bouche d'admission | aucun : le gaz simulé sort toujours à l'air libre **[S]** |
| `none` | une bouffée par inversion du débit du compresseur | la vanne reste fermée, le compresseur pompe |

- La levée passe par un clapet **acoustique** (45 Hz, amorti, rebond sur le siège), pour le son seulement. Du débit
  simulé de la bouche, seul le contenu sous 250 Hz est gardé (coup de pression).
- Le rythme du « stu-tu-tu » est celui des cycles de pompage simulés : 8 à 16 Hz au lâcher à 4000 tr/min.

**Niveaux** (preset turbo, 4000 tr/min, point d'écoute du pilote, dB SPL efficaces)

| | Pleine charge | 30 à 100 ms après le lâcher | 0,5 à 0,8 s après |
|---|---|---|---|
| Moteur et turbo, total | 101 | – | – |
| Sifflement et souffle | 88 | – | 65 (0,6 à 0,8 s) |
| Décharge à l'air libre | – | 107 (128 avant, sur 50 ms) | 86 |
| Décharge recyclée | – | 94 | 77 |
| Sans vanne | – | 100, crêtes à 109 | 99 |

**Coût** : environ 0,13 µs par pas (0,12 à 0,20 selon la charge du poste), sur un budget de 10,4 µs à 96 kHz. Par défaut, le moteur simulé est inchangé.

Rendu de comparaison : `cargo run --release -p sim-audio --example engine_wav -- 9 presets/inline4_4t_si_turbo.toml
- - lift none`.

Non représentés : raies de la turbine, bruit de « scie » au-delà de Mach 1 en bout d'aube.

### 32.5 Non représenté

- Cartes de compresseur et de turbine mesurées (import CSV).
- Turbine à géométrie variable.
- Masses thermiques des carters de turbo et du faisceau d'intercooler.
- Décrochage tournant.

## 33. Notes d'implémentation — refonte de l'interface (§25.1)

### 33.1 Structure

- **Espaces de travail** (barre supérieure) : Accueil, Configuration, Simulation, Analyse, Son, Rendu, Bibliothèque, Paramètres.
  Chacun est une disposition `egui_dock` (0.17, compatible egui 0.32) de **panneaux ancrables** :
  redimensionnables, empilables en onglets, déplaçables, fermables ; le bouton « + » d'un groupe ajoute
  n'importe quel panneau. La disposition de chaque espace est sauvegardée à la fermeture (ou par le menu)
  dans `layouts.ron` du dossier de configuration de l'utilisateur ; « Disposition par défaut » la
  réinitialise. Format RON et non JSON : `egui_dock` stocke des rectangles non initialisés à l'infini, que
  JSON ne sait pas représenter.
- **Panneaux** (24) : fiche moteur, menu de configuration, réglages (recherche plein texte et filtre par
  groupe), vue moteur (coupe, culasse, distribution, conduits, ou tout), cadrans analogiques (compte-tours,
  pression collecteur, liquide, turbo), instruments numériques, conditions ambiantes, conduite, contrôle du
  temps, cylindres, thermique et bilan, courbes principales (couple et puissance sur deux axes),
  consommation spécifique, performances du banc, données en temps réel (60 s glissantes), P-V, P-θ, débits,
  banc, convergence, mixage, spectre, bibliothèque de préréglages (favoris), commandes.
- **Barre d'état** : état de la simulation, moteur, manette détectée, liquide, air, pression, facteur temps
  réel atteint, temps simulé.
- **Thème** : palette sombre unique (`theme.rs`), widgets communs (`ui_kit.rs` : sections, couples
  clé-valeur, grandes valeurs, cadrans à 270° avec zone rouge, barres de niveau).

### 33.1 bis Esthétique (rapprochée de la maquette `design/Designer.png`)

- **Typographie** : Inter (licence SIL OFL, `crates/app/assets/fonts/`), en graisses normale et semi-grasse
  (titres, grandes valeurs). La zone Unicode privée (U+E000–F8FF) est retirée des fichiers d'Inter
  (sous-ensemble fontTools, noté dans la licence jointe), car Inter y place des variantes qui masquaient
  les icônes.
- **Icônes au trait** : Phosphor (licence MIT, crate `egui-phosphor` 0.10), partout : onglets de la barre
  supérieure, titres des volets, lignes des tableaux (performances, conditions), instruments, boutons de
  commande (lecture, pause, arrêt), barre d'outils de la vue, onglets des réglages, barre d'état.
- **Volets en cartes** : la barre d'onglets d'un volet sert de ligne de titre (icône d'accent + titre
  semi-gras), sans croix de fermeture (clic droit sur l'onglet : fermer, détacher).
- **Réglages en onglets** : un onglet par catégorie, les paramètres en colonnes sur toute la largeur, avec
  une recherche transversale. Dans l'Accueil, ce volet « Configuration » occupe toute la largeur du bas.
- **Compte-tours** : numérique ou à aiguille (clic sur le bloc « Régime » des instruments), mémorisé dans
  les préférences.
- Les dispositions enregistrées portent un numéro de version : après un changement des dispositions par
  défaut, une ancienne disposition est ignorée.

### 33.1 ter Planches techniques (espace Configuration)

- Un grand dessin par catégorie de réglages, en style « blueprint / rayons X » (fond bleu, grille, traits
  clairs translucides, cotes), **tracé à partir de la configuration** : coupe cylindre-piston-bielle-
  vilebrequin aux cotes réelles (alésage, course, bielle, volume mort et rapport volumétrique), culasse vue
  de dessus avec l'implantation réelle des soupapes et des bougies, courbes de levée réelles sur le cycle
  avec ouvertures, durées et levées, disque d'avance, réseau de conduits disposé depuis les sorties de
  culasse (longueurs et diamètres réels, volumes, restrictions).
- Les autres catégories (carburateur ou injecteur, démarreur, volant, refroidissement, maillage et pas de
  temps, papillon, diesel, carter-pompe) sont des **schémas explicatifs** : leurs proportions ne viennent
  pas de la configuration, seules les valeurs affichées en viennent.
- **Surbrillance** : la zone que change le paramètre survolé ou en cours de modification s'allume en
  orange pulsé, puis s'éteint en 1,5 s.

### 33.1 quater Deuxième passe (revue du 24/12/2026)

- **Bandeau de commande** en bas de chaque espace de travail, au-dessus de la barre d'état : démarrer,
  pause, arrêt, régime, papillon, démarreur, contact, régime imposé, puis temps réel, maximum, ralenti
  (facteur k), pas (1 pas, 1°, 10°, 1 cycle) et retours (début de cycle, cycle précédent). Les volets
  « Contrôle de simulation » et « Contrôle du temps » disparaissent.
- **Accueil** : vue moteur au centre avec, dessous, trois volets rendus indépendants (culasse vue de
  dessus, diagramme de distribution, conduits et ondes de pression) ; fiche moteur (plus étroite, avec les
  conditions en onglet) et instrumentation à gauche ; configuration verticale à droite (catégories en
  liste, celle qui est ouverte déroule ses réglages sur une colonne) ; courbes principales, performances,
  données en temps réel et consommation spécifique côte à côte en bas. Le volet « Rendu 3D » quitte
  l'Accueil.
- **Configuration** : seulement la planche technique en grand et le tableau des réglages.
- **Paramètres** (nouvel onglet) : réglages du logiciel. On y trouve la catégorie « Simulation »
  (retirée de la Configuration, avec sa planche), le rendu 3D, les préférences générales (compte-tours,
  son, dispositions) et les commandes clavier et manette.
- **Vue moteur** : boutons « 2D » (coupe du cylindre, vue par défaut, placée en premier) et « 3D ». La
  coupe 2D dessine un vilebrequin (tourillon, bras, contrepoids, maneton) et une bielle (tête avec
  chapeau et boulons, corps en I, pied et axe de piston). Le **dôme de piston** est dessiné en 2D et en
  3D (`EngineGeometry::dome_height`) : surface du toit abaissée de `hauteur du toit − dôme` et coupée au
  plan du piston, comme dans `Chamber::dome_height`.
- **Catégories** : « Commandes » et « Mélange » fusionnent en « Commande et mélange ». La planche suit le
  chemin de l'air : boîtier papillon avec levier solidaire de l'axe et vis de butée de ralenti (le papillon
  s'ouvre au moins de la butée ; le levier repose sur la vis tant que la commande est sous la butée),
  injecteur dessiné (ou gicleur au col du venturi pour carburateur et mélange préparé), soupapes et piston
  sur une même horloge, cliquetis, combustion dans l'échappement, échelle de richesse.
- **Allumage** : disque du PMH avec PMB, sens de rotation, avance et avance au démarrage repérées par des
  lignes de rappel, bras de manivelle, étincelle et fronts de flamme sur la même horloge (une étincelle
  tous les deux tours en quatre temps), jauge du limiteur sous le disque. Les **bougies se déplacent à la
  souris** sur la vue de dessus ; un fantôme vert ou rouge indique si la position respecte les ponts
  minimaux avec les soupapes et l'alésage (`HeadLayout::validate`) et le dôme au PMH. Paramètres
  `plug.<k>.x` et `plug.<k>.y` (à reconstruction). Même principe pour l'injecteur direct (§34.18).
- **Démarreur** : couronne et pignon engrenés au rapport des dentures, moteur (nez, carcasse et inducteurs,
  induit, flasque), solénoïde avec bornes et fourchette, batterie avec ses éléments et son câble.
- **Conduits** : sous-onglets « Tous les cylindres », « Cyl. 1… N » et « Commun ». Chaque élément est
  rattaché à un cylindre par `DuctSystem::ownership` : parcours en largeur depuis les soupapes de tous les
  cylindres à la fois. Un élément atteint par un seul cylindre lui appartient, avec un rôle (côté, distance
  aux soupapes, rang). Un élément atteint par plusieurs cylindres est commun, et tout ce qui est au-delà
  aussi. « Tous les cylindres » affiche une ligne par rôle et donne la même valeur à l'élément
  correspondant de chaque cylindre (« ≠ » quand les cylindres diffèrent).
- **Captures pour la vérification** : `PISTONFORGE_SHOT=<fichier.png>` enregistre la fenêtre puis quitte
  (`PISTONFORGE_SHOT_WS`, `PISTONFORGE_SHOT_GROUP`, `PISTONFORGE_SHOT_VIEW=3d`, `PISTONFORGE_SHOT_SET=id=valeur;…`,
  `PISTONFORGE_SHOT_FRAMES`, `PISTONFORGE_SHOT_LOAD=Frein|Banc|Véhicule`). Dans ce mode, les dispositions ne sont pas enregistrées.

### 33.1 quinquies Troisième passe (revue du 24/12/2026, remplace les points contraires ci-dessus)

- **Disposition fixe** : `layout.rs` remplace `egui_dock`. Chaque espace est un arbre constant de lignes et
  de colonnes de cartes arrondies ; une carte porte un volet ou plusieurs onglets. Plus de déplacement ni de
  `layouts.ron`. La liste des volets et leur aiguillage restent, pour des volets mobiles plus tard.
- **Chiffres stables** : les chiffres d'Inter ont des largeurs différentes et egui n'applique pas la variante
  `tnum` ; `tools/tabular_digits.py` l'inscrit dans la table de caractères des deux fichiers (et donne à
  l'espace U+2007 la largeur d'un chiffre). `ui_kit::fig` complète les nombres avec cet espace. Les axes
  verticaux des graphiques ont une largeur réservée.
- **Accueil** : culasse et distribution (carrées) empilées à droite de la vue ; en bas, conduits et ondes (en
  long), « Banc » (puissance, couple et consommation sur un même axe de régime, avec les chiffres clés) et
  données en temps réel. Instruments : **pression turbo** au-dessus de l'ambiante, lue dans la maille du
  conduit à la sortie du compresseur, lissée à 0,15 s pour l'affichage.
- **Configuration** : réglages à gauche, planche à droite. « Commande et mélange » et « Alimentation »
  deviennent « Carburant ».
- **Planches éditables** (`blueprint.rs`) : toute valeur imprimée avec `Sheet::val` se glisse, se tape ou se
  bascule ; les formes qui portent une valeur ont une poignée (`Sheet::handle` : position → valeur). Une
  poignée calcule toujours depuis la configuration du début du geste, vue figée, pour qu'un geste ne se
  réinjecte pas dans lui-même. Les paramètres sans dessin sont listés en bas à gauche ; un test vérifie que
  chaque paramètre de chaque catégorie de chaque préréglage est accessible. Conduits : réseau entier jusqu'à
  4 cylindres, sinon le trajet d'un cylindre ; avec « Tous les cylindres », une modification vaut pour tous.
- **Soupapes** : `valves.intake_diameter`, `valves.exhaust_diameter` et `ignition.plug_hole_diameter`. Tout
  reste en place si les ponts minimaux tiennent, sinon la culasse est réagencée, sinon le réglage est refusé.
  La masse des soupapes ne change pas (pas de loi sourcée).
- **Silencieux** : `DuctSystem::{silencer_sites, insert_silencer, silence_pipe, remove_silencer}` et
  paramètres `silencer.<conduit>.{porosity, fibre, resistivity, thickness}` (sous-onglet « Silencieux » des
  conduits). Valeurs de départ : le silencieux du préréglage 4 cylindres. Le diamètre des trous n'est pas
  proposé : le modèle quasi stationnaire ne dépend que de la surface ouverte. L'enveloppe est dessinée en 2D
  et en 3D ; en 3D, sa forme (boîte ronde du volume simulé) est inventée **[S]**.
- **Conduits et ondes** : colonnes selon la distance aux soupapes, une ligne par cylindre, éléments communs
  centrés sur les lignes qu'ils servent ; « Tous » ou « Cylindre affiché » (par défaut au-delà de 8).
- **Vue 3D « Métal »** : aucune couleur de données, métaux nus et incandescence des parois chaudes.
- **Paramètres** : une page à menu latéral (Simulation, Rendu 3D, Général, Commandes, Couleurs). Les couleurs
  de l'interface sont une palette modifiable (`theme::Colors`, `prefs.json`) avec cinq thèmes ; les échelles de
  température, de pression et de composition gardent leurs couleurs, car elles portent des valeurs.

- **Charge du moteur** (`load_pane.rs`, Accueil et Simulation) : libre, banc ou véhicule (cinq catégories illustratives,
  masse, S·Cx, roulement et pente réglables, boîte manuelle ou automatique). La boîte automatique est dans
  l'interface : elle lit la télémétrie et envoie le rapport. Page ↑ / Page ↓ ou gâchettes hautes de la manette :
  rapport supérieur / inférieur. Après une reconstruction, le véhicule reste, au point mort ; le banc relâche le moteur.
- **Banc** (même carte) : courbe automatique, régime tenu ou couple tenu. La **séquence** (`engine::dyno::DynoRun`,
  `dyno_pane.rs`) remplace le moteur affiché par le même, neuf, chaud, turbo stabilisé, préparé sur un fil à part
  (moteur affiché en pause). Plein gaz, un frein qui ne fait qu'absorber (`Load::SpeedPi`) laisse monter le régime en 40 s
  simulées, du cinquième du régime maximal (au moins 1000 tr/min ; la moitié pour un deux-temps) au rupteur ou au
  régime de coupure du régulateur diesel. Un point tous les 1 % de la plage environ, moyenne d'au moins quatre cycles
  complets. Elle avance avec le temps simulé, dans le modèle : ni l'affichage ni la machine n'y changent rien, et
  deux séquences identiques donnent les mêmes valeurs. Fins : plage terminée, rupteur, plus de couple, calage,
  interruption. Le couple vient du travail des cycles, sans l'inertie : bilan frein + accélération fermé à moins de 1 %
  (`tests/dyno.rs`). Écart aux points stabilisés : 0 à 2 % en général, jusqu'à 5 % aux bas régimes d'un monocylindre
  (irrégularité cyclique). Rien n'est borné à zéro : un couple négatif est un moteur entraîné.
- **Regroupements** (25/12/2026) : dans l'Accueil, « Moteur », « Charge du moteur » et « Conditions » partagent une
  carte, « Données en temps réel » (ouvert par défaut) et « Banc » une autre ; « Configuration » prend toute la
  hauteur à droite. L'espace Configuration montre, à droite de la planche, la vue moteur et la fiche « Moteur » :
  la fiche suit chaque réglage aussitôt, la vue après « Appliquer » pour les réglages à reconstruction. Dans une
  carte étroite, seul l'onglet ouvert garde son nom et la barre de la vue passe sur deux lignes.
- **Simulation** : cadrans, thermique et cylindres empilés à droite ; données en temps réel sous la vue et la
  charge, avec la vitesse du véhicule quand il y en a un.
- **Barre de commande** : boutons colorés avec leur nom, démarreur allumé tant qu'il entraîne le moteur ; le
  ralenti s'exprime en « N × plus lent ». « Temps réel » et « Maximum » sont retirés : sans ralenti ni pause, la
  simulation est en temps réel.

### 33.1 sexies Quatrième passe (demande du 29/12/2026, remplace les points contraires ci-dessus)

- **Navigation** : l'onglet « Simulation » disparaît. L'Accueil a deux préconfigurations, choisies en haut et
  mémorisées (`home` dans `prefs.json`) : **Visualisation** (vue d'ensemble, sans les cartes « Charge du moteur »
  et « Banc ») et **Simulation** (les cartes de l'ancien onglet : vue moteur, charge, données en temps réel,
  cadrans, thermique et bilan, cylindres). Elles ne changent que l'affichage.
- **Direction artistique** : celle du site officiel. Fond noir, encre chaude `#f5f3f0`, filets de 1 px, orange
  `#ff8a3d` rare, boutons en pastilles à bord fin remplies en clair quand elles sont choisies, petits titres en
  capitales espacées, cartes jointives, barre du bas sans teintes (sur deux rangées si la fenêtre est étroite).
- **Thème** : `theme/mod.rs` (couleurs de l'interface, polices, tailles, rayons) et `theme/data.rs` (couleurs des
  valeurs et des pièces dessinées) sont le seul endroit où écrire une couleur ou une police ; un test le vérifie.
  Le jeu « PistonForge » est celui par défaut ; des préférences antérieures le prennent une fois
  (`theme_version`), le fichier d'origine étant gardé dans `prefs.backup.json`.
- **Typographie** : Figtree en 300, 400, 500 et 600 (`tools/figtree.py`), Inter en secours pour le grec.
- **Logo** : celui du site (`assets/logo/`), en haut de la fenêtre, à l'écran de démarrage et en icône de fenêtre.
- **Captures** : `PISTONFORGE_SHOT_HOME=<Visualisation|Simulation>` choisit la préconfiguration.

### 33.2 Commandes clavier et manette

- Actions : papillon (monter, descendre, plein gaz), démarreur (maintenu), contact, pause, ralenti, pas de 1°,
  pas d'un cycle, retour au début du cycle, coupure du son.
- Touches par défaut : ↑/↓ papillon progressif, W plein gaz, S démarreur, I contact, Espace pause, L ralenti,
  « . » pas de 1°, N un cycle, Origine début de cycle, M coupure. Montée et descente du papillon en %/s,
  retour automatique optionnel au relâchement.
- Manette (`gilrs`) : gâchette droite analogique pour le papillon, avec zone morte et courbe de réponse
  (exposant) ; boutons assignables (A démarreur, Y contact, Start pause, B un cycle par défaut). Axe au choix :
  gâchettes, ou sticks poussés vers le haut. Le papillon suit l'axe et se referme au relâchement ; au repos, le
  curseur et le clavier gardent la main. Avec plusieurs manettes, la dernière utilisée commande.
- Panneau « Commandes » : assignation « appuyez sur une touche » ; profil sauvegardé dans `controls.toml`.
- Les touches sont ignorées pendant la saisie dans un champ de texte.

### 33.3 Limites

- La coupe 2D garde le dessin du jalon 4 (pas encore de dégradés ni de textures) ; elle sera complétée par
  la vue 3D.
- La comparaison de configurations superposées et la carte de rendement (balayage régime × charge) ne sont
  pas encore faites.

### 33.4 Langue de l'interface

- **Neuf langues** au choix dans Paramètres › Général : français, anglais, allemand, espagnol, italien, portugais
  (du Portugal), roumain, néerlandais et polonais. Effet immédiat, choix enregistré (`language` dans `prefs.json`).
  Un nouvel utilisateur commence dans la langue du système (anglais si elle n'en fait pas partie) ; un fichier de
  préférences antérieur à ce réglage reste en français.
- **Le code ne contient que la clé, en anglais** : `t!("Speed")` pour un texte, `tf!("{n} parts")` pour un motif,
  `tl!` pour une table constante lue avec `lang::pick`.
- **Les neuf langues sont dans `locales/<code>.toml`**, français et anglais compris. Ces macros sont procédurales
  (`crates/i18n`) : un texte absent d'un des catalogues **empêche la compilation**, et les arguments de chaque
  motif traduit sont vérifiés par `format!`. Les traductions sont compilées dans le programme.
- **Un mot anglais à deux sens** : deux clés, dont une le précise (`"Stop (cancel)"`), et `en.toml` donne le mot
  affiché.
- `cargo test -p i18n` signale les entrées manquantes, inutilisées ou aux arguments différents.
- Ajouter une langue : une variante dans `sim_core::lang`, une ligne dans `CATALOGS` (`crates/i18n`) et son
  catalogue. Figtree couvre l'alphabet latin, Inter le grec ; le cyrillique est à vérifier.
- Les **groupes de paramètres** (`ParamSpec::group`) sont des clés stables, en français ; `group_label` donne le texte
  affiché. Fichiers, identifiants, CSV et résultats ne dépendent pas de la langue.
- **Test** : toutes les pages, tous les groupes et toutes les vues sont dessinés en anglais sur chaque préréglage ;
  aucun texte français ne doit y rester, infobulles des paramètres comprises. Les autres infobulles n'y passent pas.
- Un message d'erreur déjà affiché garde sa langue jusqu'à la prochaine action.
- Non traduits : noms des préréglages (anglais), messages des bibliothèques externes (système, carte graphique),
  sorties des exemples en ligne de commande, ce document (français). Les traductions autres que le français et
  l'anglais n'ont pas été relues par un locuteur natif.

### 33.5 Bibliothèque (demande du 25/12/2026)

- **Quatre affichages**, mémorisés avec le tri : grandes tuiles, petites tuiles, liste, tableau comparatif (clic sur un
  en-tête : tri, second clic : ordre inverse). Le nom usuel (« Bicylindre en V 90° ») est déduit de la configuration ; le
  nom du préréglage donne le détail.
- **Un clic sélectionne** : dessin, fiche et bouton d'ouverture à droite. Un double-clic ou Entrée charge le moteur. Les
  flèches déplacent la sélection ; tant que la page a le clavier, elles ne commandent pas le moteur.
- **Filtres** cumulables, dans une colonne à gauche des moteurs (demande du 31/12/2026) : favoris, puis une section
  repliable par critère (architecture, cylindres, cylindrée, cycle, allumage, suralimentation, alimentation,
  refroidissement). Plusieurs valeurs d'un même critère s'ajoutent, les critères se combinent ; chaque valeur annonce le
  nombre de moteurs qu'elle donnerait. Le bouton « Filtres » ferme la colonne ; sur une page étroite, elle est fermée
  d'office et ce bouton l'ouvre.
- **Dessins isométriques** (`iso.rs`) : modèle 3D de la simulation en projection isométrique vraie, en plan « rayons X »
  (carters transparents, pièces mobiles ombrées). Tracés sur le processeur, sans carte graphique, à quatre tailles qui
  ont chacune leurs traits. Seule la densité d'encre est gardée : les couleurs suivent le thème. Moteur sans ses conduits
  **[S]** : il serait minuscule, et leur tracé prend l'essentiel du temps (V24 : 32 s, contre 3 s). Un turbo est signalé
  par une volute.
- Calcul en tâche de fond à basse priorité (environ 1 s par moteur), puis gardé dans le dossier `library` de la
  configuration ; un préréglage modifié est redessiné.
- **Moteur sélectionné ou survolé** (demandes des 26 et 29/12/2026) : il brille, tourne sur lui-même et son vilebrequin entraîne bielles, pistons
  et soupapes (levées de la configuration). Rendu en direct par la carte graphique (`live.rs`, `render3d::xray`) avec la
  même recette que le dessin fixe : la première image est ce dessin, un test compare les deux. La géométrie est préparée en
  arrière-plan une fois les dessins affichés, le moteur survolé d'abord, et gardée dans la limite de 400 Mo. Sans carte
  graphique, il reste la lueur.
- **Deux onglets** : « Mes moteurs », ouvert par défaut, et les moteurs fournis. Ces derniers sont les fichiers de
  `presets/` intégrés à l'exécutable (`host.rs`, chemins `builtin:/…`). Le moteur en cours s'enregistre avec tous ses
  réglages (conduits, silencieux, cartes et corrections apprises compris) dans le dossier `presets` de la configuration,
  et reçoit sa miniature comme les autres. Un nom déjà pris est signalé, une suppression est confirmée, un moteur fourni
  ne peut pas être effacé.
- **Échange de moteurs** : un moteur par fichier `.engine`, du TOML. « Exporter » écrit le moteur sélectionné (celui en
  cours avec ses réglages du moment) ; « Importer » vérifie les fichiers et les copie dans « Mes moteurs » sans en
  remplacer aucun. Les `.toml` enregistrés par les versions précédentes restent lus.
- **Format enregistré** (`EngineConfig::to_saved`) : tous les champs en unités SI sous `[saved_engine]`, relus au bit près ;
  le carburant est désigné par sa clé, avec son pouvoir calorifique et son hydrogène. **Un champ ajouté plus tard à la
  configuration doit recevoir `#[serde(default)]`** : `tests/saved.rs` relit un moteur enregistré par la version 0.1.0.
- **Préréglages ajoutés** : 2, 3 et 6 en ligne, V2 à 90°, V6 à 60°, flat-twin et flat-4, produits par
  `tools/gen_multicyl.py` avec le cylindre du 4 en ligne. Volant, démarreur, papillon et tubes communs : tailles typiques,
  à vérifier. Le script n'écrit que les moteurs nommés : le V8, le V12 et le V24 livrés sont antérieurs à l'injection du
  4 en ligne, et les régénérer les changerait.
- Vilebrequin usuel « boxer » (§37.6) : les pistons d'une paire en vis-à-vis passent au PMH ensemble et allument à un tour
  d'écart (flat-4 : 1-3-2-4).

## 34. Rendu 3D, photoréaliste et cinématique

Trois jalons, un commit chacun : **R1** vue 3D temps réel, **R2** path tracer GPU avec HDRI, **R3** mode
cinématique et rendu hors ligne. Nouveau crate `render3d` (wgpu 25, le même GPU et le même périphérique
que l'interface eframe), sans dépendance à egui ; l'intégration est dans `app/src/view3d.rs`.

### 34.1 Principe : la scène découle de la simulation

- `EngineScene::new(&EngineGeometry)` construit une fois les maillages ; `frame(&EngineSnapshot)` pose chaque
  objet à chaque image. Repère monde : mètres, x le long du vilebrequin, z vers le haut (celui des positions
  des sources acoustiques).
- **Dessiné à la cote simulée** : alésage, course, bielle, désaxage, garde au PMH, forme du toit, position,
  diamètre et levée de chaque soupape, bougies, rayon de flamme, angle de chaque cylindre et calage des
  bancs, longueurs et diamètres des conduits, volumes, papillon, régime turbo.
- **Cinématique exacte** : maneton (r sin φ, r cos φ), axe de piston (e, r cos φ + √(l² − (r sin φ − e)²)),
  la formule du §4.1 ; un test vérifie la rigidité de la bielle et l'égalité avec `SliderCrank`.
- **Illustratif [S]** : ce que la simulation ne connaît pas (carters, tourillons, flasques et contrepoids,
  segments, ressorts, volant, bougie M14) a des proportions rapportées à l'alésage, les mêmes que la
  coupe 2D (axe de piston → couronne 0,30 B, hauteur 0,55 B).
- **Conduits** : la simulation est 1D (longueur, diamètres, connexions, pas de forme). Le placement garde les
  longueurs, diamètres et volumes vrais et invente les coudes [S] : voir §34.7.
- **Températures** : l'instantané porte les parois du cylindre suivi ; les autres cylindres sont dessinés
  avec les mêmes valeurs [S].

### 34.2 Unités photométriques et incandescence

- Toutes les couleurs sont en sRGB linéaire, en **unités absolues** : la composante Y d'une couleur est une
  luminance en cd/m².
- Émission des parois chaudes : loi de Planck intégrée sur les fonctions colorimétriques CIE 1931
  (approximation analytique de Wyman, Sloan et Shirley, JCGT 2(2), 2013), K_m = 683 lm/W, passage XYZ →
  sRGB (CEI 61966-2-1). Corps gris [S] d'émissivité égale à celle de la thermique (matériaux du §6.1,
  émissivité propre à chaque conduit) : la paroi rayonne ce que le bilan thermique lui fait perdre.
- Contrôle : un corps noir à 2045 K donne 6,0·10⁵ cd/m², la définition de la candela avant 1979, à 6 % près.
  Les composantes hors gamut (rouge profond) sont écrêtées [S].
- Exposition : EV100 = log2(E·100/250) (posemètre en lumière incidente, ISO 2720, C = 250), E étant
  l'éclairement de la face la plus éclairée. La luminance moyenne, utilisée auparavant, surexposait les
  studios à fond noir. Correction réglable, correction propre à chaque environnement [S], ou mode manuel ;
  L_max = 1,2·2^EV100 (Lagarde et de Rousiers, SIGGRAPH 2014).
- Courbe : ACES RRT+ODT, fit de S. Hill (BakingLab, 2016).
- Conséquence voulue : un collecteur à 900 K se voit à peine en studio et rougeoie dans la cellule
  sombre, comme en vrai. Le bouton « Pénombre » de la vue moteur divise la lumière d'ambiance par 100 et
  l'exposition automatique suit. Températures simulées à pleine charge et à chaud : pistons 450 à 475 K,
  soupapes d'admission 580 à 620 K, d'échappement 770 à 875 K, tubes d'échappement jusqu'à 1070 K. Les pistons
  ne rougissent donc jamais ; pour eux, la couleur « Température des pièces » (20 à 900 °C, avec échelle).

### 34.3 Environnements

- Cartes équirectangulaires en cd/m² :
  - **Studio** : trois panneaux de 0,9 à 3·10³ cd/m² [S] dans une pièce grise éclairée par eux, L = ρE/π.
  - **Cellule d'essai sombre** : une rampe de 300 cd/m² et des murs à environ 3 cd/m².
  - **Ciel couvert CIE** : L(γ) = L_z (1 + 2 sin γ)/3 (Moon et Spencer 1942 ; CIE S 011), L_z = 4·10³ cd/m² [S],
    sol d'albédo 0,2. Un test vérifie E_h = 7π L_z/9.
  - **Pièces noires** : boîtes à lumière, contre-jour, néons, projecteur, bicolore. Lumières de 10³ à
    6·10⁴ cd/m² et débouchage de quelques pour cent [S]. **Noir total** : aucune lumière, seul le
    rayonnement des parois chaudes éclaire.
  - **Photographies** : huit HDRI de Poly Haven (CC0, `crates/render3d/assets/hdri`), dont quatre studios
    sombres. Une valeur de 1 vaut 10³ cd/m² [S].
- **Fond indépendant de la lumière** (`raster::Background`) : environnement (avec flou), noir, couleur ou
  dégradé. Seuls les rayons venant directement de la caméra, ou à travers du verre, le voient ; reflets et
  éclairage viennent toujours de l'environnement. Un test vérifie que le noir vaut exactement 0 et que le
  moteur garde la même couleur, dans les deux moteurs de rendu.
- **HDRI personnelle** `.hdr` ou `.exr` (crate `image`) : une HDRI n'est en général pas calibrée, donc un
  facteur réglable fixe la luminance d'un pixel de valeur 1.

### 34.3 bis Lumières 3D

- **`render3d::lights`** : jusqu'à 16 faces lumineuses, rectangles ou ellipses, qui éclairent d'un seul côté (émetteur
  lambertien). `Light` est rangé **par rapport au moteur** (`Stage` : centre et demi-diagonale du bloc), donc un même
  ensemble convient à tous les moteurs. Le flux est rangé par rayon carré : l'éclairement ne dépend pas de la taille du
  moteur. L'interface affiche des cm et des lm réels pour le moteur à l'écran.
- **Flux constant** : L = Φ / (π A m), m étant la moyenne de l'estompage des bords. Agrandir une lumière adoucit les ombres
  sans changer l'éclairement.
- **Path tracers** (photo, RTX, films) : une lumière tirée par rebond, au poids L A / (d² + A), un point uniforme sur sa face,
  MIS avec le BSDF. Forme et taille se voient dans les reflets et dans la pénombre. Les lumières n'arrêtent aucun rayon.
- **Vue rapide** : irradiance vectorielle du polygone (Lambert ; horizon de Hill et Heitz 2016) et lobe gaussien projeté sur
  le plan de la lumière. **Sans ombres.**
- **Exposition** : `Meter` mesure l'environnement et les lumières ensemble.
- **Poignées** (`app/src/lights.rs`), dans l'espace Rendu seulement : centre, flèches des axes, bout du rayon, coin.
- **Validation** : éclairement au sol à 1,3 % de la quadrature pour quatre faces ; même résultat en matériel et en logiciel ;
  la pénombre s'élargit avec la taille.

- **Magic button** (barre de la vue 3D, groupe « Studio ») : le style des films, dont l'environnement (`EnvPreset::Film`,
  bicolore tourné de 92°, aussi dans la liste) est remplacé par les cinq lumières de `lights::film`. L'exposition est fixée,
  pour qu'une lumière changée ne modifie pas les autres. `undo_magic` ne reprend que les réglages touchés. Un test compare
  les deux images (couleur moyenne à 20 % près) ; `MAGIC_LOOK=<préfixe>` les enregistre.

### 34.4 R1 — vue temps réel (réalisée)

- Pixellisation MSAA ×4 vers une cible linéaire `Rgba16Float`, puis tone mapping vers `Rgba8UnormSrgb`.
- egui 0.32 échantillonne en espace gamma : il reçoit une vue `Rgba8Unorm` de la même texture.
- Matériaux métal-rugosité ; valeurs F0 mesurées des métaux d'après Hoffman (SIGGRAPH 2013).
- Éclairage par l'environnement préfiltré par niveaux de mip, avec le BRDF d'environnement analytique de
  Karis (2014).
- **Coupe** longitudinale ou transversale : la moitié tournée vers la caméra est retirée. Les faces arrière
  des solides coupés sont dessinées comme faces de coupe hachurées, à la manière des coupes de CAO.
- **Rayons X** : carters fantômes.
- Gaz des cylindres et des conduits coloré avec la palette des vues 2D. Fronts de flamme : sphères autour
  des bougies limitées à l'alésage (illustratif).
- Commandes : glisser pour tourner, clic droit pour déplacer, molette pour zoomer, double clic pour recadrer.
- Volet « Rendu 3D » : environnement, HDRI, exposition, coupe, incandescence, focale.

### 34.5 R2 — path tracer (réalisé)

- Compute shader WGSL, un échantillon par pixel et par passe, accumulé dans un tampon `f32`.
- **BVH à deux niveaux**, construites sur le CPU par heuristique de surface (SAH) en 12 cases (Wald 2007) :
  - BLAS par maillage, construites une fois par géométrie ;
  - TLAS sur les boîtes des instances, reconstruite à chaque pose (quelques centaines d'instances).
- **Transport** : chemins unidirectionnels.
  - Estimation directe de l'environnement par échantillonnage d'importance (CDF marginale et
    conditionnelles sur luminance × sin θ, PBRT 3ᵉ éd. §14.2.4), combinée à l'échantillonnage du BSDF par MIS
    (heuristique de puissance, Veach 1997).
  - Les parois incandescentes sont trouvées par l'échantillonnage du BSDF.
  - Roulette russe après trois rebonds.
- **BSDF** :
  - Lambert + GGX (Walter et al. 2007) avec ombrage de Smith séparable, tiré par les normales visibles
    (Heitz 2018) ;
  - verre lisse, Fresnel exact, n = 1,5 pour les carters en rayons X ;
  - surfaces de données lumineuses traversées (fronts de flamme).
- **Coupe** : les impacts du côté retiré sont ignorés. Un rayon qui touche la face arrière d'un solide coupé
  est entré par la coupe : l'impact est placé sur le plan, avec un hachurage tous les 7 mm.
  Une pièce en métal y montre les stries du disque, un peu courbes et inégales (`cut_detail`, réglées avec le grain).
- **Caméra** : lentille mince de pupille f/2N, mise au point au centre de l'orbite.
- **Flou de mouvement** : jusqu'à 16 poses de la scène dans l'obturateur ; chaque chemin en tire une (utilisé
  par le rendu hors ligne de R3).
- **Validation (tests du four blanc)**, dans un environnement uniforme de luminance L :
  - un miroir blanc renvoie L à 10⁻⁴ près ;
  - une sphère lambertienne blanche renvoie 0,97 L (couche spéculaire F0 = 0,04 comprise) ;
  - un métal blanc de rugosité 0,5 renvoie 0,915 L, l'albédo théorique du GGX à simple diffusion à
    incidence normale (0,916, calculé par quadrature dans le test). L'énergie des diffusions multiples entre
    microfacettes est perdue [S].
- **Performance** : 960 × 600 à 256 éch./pixel en 1,6 s sur RTX 3080.
- **Dans l'interface** :
  - rendu photoréaliste (espace « Rendu » seulement) et bouton « figer l'instant » : la pose est gardée et
    l'image s'affine pendant que la simulation continue ;
  - plafond d'échantillons, rebonds, profondeur de champ ;
  - export PNG de l'image affichée.

### 34.6 R3 — cinématique et rendu hors ligne (réalisé)

- **Plans** (`render3d::cinema`) : images clés (temps, position, cible, focale, ouverture, mise au point,
  papillon).
  - Positions et cibles sur des splines de Catmull-Rom centripètes (Barry et Goldman 1988 ; Yuksel et al.
    2011 : ni rebroussement ni boucle dans un segment).
  - Focale interpolée géométriquement, papillon linéairement.
- **Départ et arrivée doux** (`Shot::ease`) : vitesse en trapèze sur tout le plan ; caméra, coupe et papillon suivent
  ensemble. 0 pour les plans des anciens fichiers.
- **Mouvements tout prêts** (`Shot::set_move`) : orbite (13 clés, refermée sur elle-même, rayon à 0,2 %
  près), travelling avant, travelling latéral. Ce sont des clés ordinaires, à modifier ensuite.
- **Timeline** (`app/src/timeline.rs`, sous la vue 3D de l'espace **Rendu**) : lecture, boucle, durée, mouvements tout prêts ;
  curseur, clés et départ/arrivée doux à la souris. Une clé s'ajoute au curseur avec la vue courante ; sur une clé
  existante, elle la met à jour. Une clé est dessinée à l'instant où le film l'atteint (`Shot::film_time`, inverse de
  `Shot::key_time`), donc sous le curseur même avec un départ doux.
- **Caméra ou vue libre** (boutons en haut à gauche de la vue, espace Rendu) : `View3d::look_from`. À travers la caméra, la
  souris la déplace et les bords du film sont marqués. De l'extérieur, `camera_rig` dessine la caméra, son champ et sa
  trajectoire, avec des poignées : centre et flèches (translation), anneaux (rotation), cible, bord du champ (focale).
  La caméra n'a pas de roulis. Une caméra déplacée ne change le plan qu'une fois enregistrée dans une clé.
- **Volet « Cinématique »** : réglages de la clé sélectionnée (focale, ouverture, position, cible, papillon), plans
  enregistrés en JSON et conservés dans les préférences, rendu du film.
- **Rendu hors ligne** (`app/src/cinema.rs`, fil dédié) :
  - Le runtime fournit une **copie du modèle en cours** (`Runtime::clone_model`, message traité entre deux
    pas) : le film part de l'état réel du moteur (régime, températures).
  - Pour chaque image, la copie avance jusqu'aux K instants de l'obturateur (angle réglable, 180° par défaut).
    Une pose est prise à chaque instant et le path tracer rend ces poses en flou de mouvement.
  - La caméra est prise au milieu de l'obturateur ; son propre flou n'est pas rendu [S].
  - La simulation avance ensuite jusqu'à l'image suivante, au pas de temps habituel : le film est
    déterministe.
  - Papillon commandé selon le plan à chaque image.
  - **Son** : à vitesse temps réel, les mêmes pas alimentent le rendu du micro. La piste est le son exact
    de la course filmée, normalisée par un gain unique à −1 dBFS crête (WAV 32 bits flottant, 48 kHz).
  - **Ralenti** (vitesse < 1) : film muet. Ralentir le son serait du pitch-shifting, interdit par le
    cahier des charges.
  - Sortie en séquence PNG, puis MP4 H.264 et AAC si `ffmpeg` est trouvé. Sinon, PNG et WAV avec un
    message.
  - Qualité « temps réel » possible : vue pixellisée au lieu du path tracer, pour un brouillon rapide.
  - Annulation entre deux images ; barre de progression avec temps restant estimé.
- **Validation** : un film de 0,1 s à 30 i/s donne 3 images et environ 4 800 échantillons de son. Un essai
  réel de 60 images en 640 × 360 à 128 éch./pixel et 8 poses a pris environ 35 s sur RTX 3080.

### 34.7 F1 — conduits, collecteurs et turbo réalistes (réalisé)

- **Données ajoutées à `EngineGeometry`**, sans effet sur le calcul : conduit pris dans la culasse, matériau et
  épaisseur de paroi, silencieux perforés, échangeurs, roues de turbo, refroidissement par air.
- **Placement** (`route.rs`) :
  - Le graphe est réduit à des nœuds (brides, volumes, embranchements, turbos, bouches) reliés par des chaînes
    de conduits. Papillon, filtre, orifices et silencieux sont sur les chaînes.
  - Les nœuds sont placés depuis la culasse vers l'extérieur, échappement d'abord. Chacun prend la moins
    coûteuse de nombreuses poses : pas de collision, compacité, longueur restante suffisante pour rejoindre ce
    qui est déjà placé, puis affinage par recherche directe.
  - Les chaînes sont ensuite relâchées ensemble comme des tiges élastiques inextensibles (dynamique par
    positions, Müller et al. 2007) : énergie de flexion, contacts, extrémités encastrées.
- **Formes** (`sdf.rs`, `parts.rs`) :
  - Tubes creux à l'épaisseur simulée. Collecteurs, plénums et volutes sont des unions lissées de champs de
    distance, maillées par *surface nets* (Gibson 1998) et projetées sur la surface exacte.
  - Turbo : volutes à section croissante, roues à pales courbes (diamètres, nombre de pales, angle et largeur de
    sortie simulés pour le compresseur ; diamètre seul connu pour la turbine), carter central.
  - Brides, vis, soudures, colliers, durites, filtre plissé, ailettes d'échangeur : illustratifs [S].
- **Aspect** : matériau de la simulation ; teinte d'oxyde de l'acier selon la température de paroi (couleurs de
  revenu, nuances ajustées à l'œil [S]). Un maillage par conduit ; couleur et émission interpolées entre
  mailles. Les couleurs du gaz n'apparaissent qu'à l'intérieur, en coupe transversale ou en rayons X.
- **Validation**, sur les dix presets : longueur de chaque conduit à ±2 %, volumes à ±1 %, chevauchement entre
  conduits inférieur à 15 % de la somme des rayons hors de leurs extrémités communes. Un collecteur d'échappement
  très petit est dessiné plus grand que son volume : il est au moins aussi long que ses tubes sont larges.
- **Coût** : scène construite hors du fil d'interface, l'ancien moteur restant affiché : 0,05 à 0,6 s, environ
  1 s pour le V24. Vue temps réel en 1280 × 800 sur RTX 3080 : 0,8 à 2 ms par image. Path tracer : environ
  35 ms par échantillon ; le parcours logiciel souffre du nombre de triangles (0,8 à 1,9 million), que les cœurs
  RT traiteront.
- **Réglages** : page Paramètres, « Rendu 3D » (`render3d_settings.rs`) : préréglages de qualité, galerie
  d'environnements, fond, exposition, pièces visibles, finesse, caméra, path tracing ; retour à la valeur par
  défaut sur chaque ligne.

### 34.8 F2 — bloc, culasse, distribution, équipage mobile (réalisé)

- **Pièces moulées** (`engine_parts.rs`) : bloc avec carter-moteur, culasses, couvre-culasses, carter d'huile. Chacune
  est un seul solide fermé avec ses cavités (alésages, chambres, conduits, puits de ressort et de bougie) : une
  coupe montre donc la vraie matière. Parois de fonderie, nervures, vis et couvercles sont illustratifs [S].
- **Cotes simulées** : alésage, chambre, sièges, tiges, bougies, conduits de culasse sur leur tracé, vilebrequin,
  bielle, piston et dôme.
- **Arbres à cames** : le profil est la loi de levée simulée (`EngineGeometry::lift_curves`), enroulée autour du
  cercle de base. Le galet touche donc toujours son poussoir ; un test le vérifie à 0,3 mm près.
- **Refroidissement par air** : fûts et culasse à ailettes. Moteur à lumières : §34.21.
- **Coupe en vue temps réel** : le tampon stencil repère les pixels où la première surface d'un solide coupé est
  une face arrière ; leur profondeur est ramenée au plan de coupe, comme dans le path tracer. Auparavant la face
  de coupe gardait la profondeur du fond de la pièce.
- **Correction** : une bougie sur l'arête d'un toit à deux pentes était dessinée inclinée ; elle suit l'axe de
  l'alésage.

### 34.9 F3 — coupe libre, apparence, gaz et particules (réalisé)

- **Apparence** (`scene::Look`), une seule parmi deux :
  - *Réel* : ce qu'une caméra verrait. Matériaux nus, lumière de Planck des corps chauds à la température
    simulée (parois, et gaz brûlé à travers une petite émissivité), front de flamme bleu, gouttelettes de
    carburant blanches. L'air et les gaz brûlés n'ont pas de couleur. Un test vérifie qu'un moteur froid n'émet
    rien et ne prend aucune couleur de la palette.
  - *Données* : palette des vues 2D, avec son échelle ; les particules prennent la couleur du gaz qui les porte.
  - Les anciens réglages « Réaliste » et « Corps noir » se lisent comme *Réel*.
- **Barre d'outils de la vue moteur** (`app/src/view_toolbar.rs`) : une seule, en bas, en groupes titrés (vue,
  coupe, affichage, couleurs, moteur de rendu, cylindre).
- **Coupe** (`scene::SectionCut`) : longitudinale, transversale par un cylindre choisi, horizontale ou libre (deux
  angles) ; décalage, côté retiré, pièces coupées, hachures. Une poignée orange la déplace dans la vue. Les images
  clés de la cinématique enregistrent le plan, qui est interpolé pendant le film.
- **Conduits transparents** : verre clair, pour voir le gaz circuler.
- **Gaz** (`shaders/gas.wgsl`, commun aux deux moteurs de rendu) :
  - Cylindres : marche de rayon entre couronne et toit. Masse volumique, richesse, fraction brûlée, températures
    et rayon de flamme sont simulés. Plissement du front et lueur bleue sont illustratifs [S].
  - Diesel : panaches depuis l'injecteur, élargis selon la fraction brûlée [S].
  - Conduits : corde d'un tube droit devant la paroi intérieure, état de la maille.
  - Coupe : le gaz d'un cylindre suit son piston, entier, coupé (« pièces mobiles ») ou absent avec lui (test).
- **Carburateur** (`carburettor.rs`) : à boisseau, aiguille, gicleur et cuve, autour du venturi simulé. Alésage, col et
  gicleur ont les cotes simulées, le reste des proportions courantes **[S]**. Le boisseau suit la commande des gaz : aucun
  papillon n'est dessiné à côté. Il reste de niveau ; sur un monocylindre il se place droit devant la culasse.
- **Arbres à cames** (`engine_parts.rs`) : piste rectifiée au profil simulé, flancs évidés, arbre creux brut de fonderie et
  portées rectifiées à la place des paliers **[S]**.
- **Particules** (`particles.rs`) : jusqu'à 500 000, déplacées par un compute shader.
  - **Visualisation, pas simulation** : `sim-core` ne dépend pas de `render3d`, donc le calcul ne lit jamais les particules, et aucun résultat n'en dépend. Viennent du calcul : le débit, la vitesse moyenne entre deux images, le swirl, le tumble, la température et les fentes des soupapes. Sont dessinés pour l'œil : le trajet exact de chaque particule, sa forme, sa durée de vie et le relais entre conduit et cylindre [S].
  - Conduits : profil turbulent en puissance 1/7, position le long de l'axe (courbe lisse par 64 points). La vitesse est la
    moyenne simulée entre deux images : la simulation cumule ∫u dt par maille (`CellSample::way`), sans jamais le relire.
  - Bout fermé (soupape au repos, paroi) : la vitesse y tombe à zéro, rien ne traverse (test). Le va-et-vient qui reste est
    celui des ondes.
  - Au bout d'un conduit : passage au suivant, à la même place dans la section (jonction de deux bouts, papillon, filtre,
    turbo). Aux autres bouts la particule sort, et revient avec le gaz qui entre, là où il entre (test).
  - Cylindres : mouvement simulé, voir §34.18.
  - Billes éclairées (`ParticleOptions.beads`, par défaut) : opaques, bleues à froid, rouges à chaud, dorées pour le
    carburant, couleurs réglables **[S]** ; elles naissent, changent de couleur et s'effacent en quelques images. Sans elles :
    traînées fines, air invisible.
  - Forme : étirée de 15 % du chemin d'une image, deux fois plus longue que large au plus **[S]**. Jamais plus fine qu'un pixel
    et demi : elle en couvre alors une part. En temps réel leur couche a quatre échantillons et ne suit pas le décalage des
    rayons : une image en pause ne change plus d'un pixel (test).
  - Vie : comptée en tours du moteur, donc sans fin quand il est arrêté (test).
  - Vue photoréaliste et films : `beads.rs` relit les particules et les ajoute aux instances, que les rayons rencontrent.
  - L'horloge est le temps simulé : arrêt en pause, retour en cas de reflux (tests).
  - Au-delà de 5 cm ou d'un demi-radian par image, seule une part du temps est montrée **[S]** : les billes vont dans le bon
    sens, plus lentement que le gaz. Passer au ralenti pour le suivre.
  - Transparence sans tri : les traînées sont faibles et l'ordre se voit peu [S].
  - Coût mesuré : environ 0,1 à 0,2 ms pour 100 000 particules (RTX 3080, 1280 × 800). Vue temps réel seulement
    à ce stade.
- **Correction du path tracer** : une face de coupe apparaissait quand un impact arrière lointain était testé avant
  l'impact avant proche ; les tubes ouverts semblaient pleins. La première surface du côté conservé décide
  maintenant, quel que soit l'ordre de parcours (test).

### 34.10 RT1 — egui 0.38, wgpu 30, Vulkan (réalisé)

- eframe 0.32 → 0.38, wgpu 25 → 30, egui_plot 0.39, egui-phosphor 0.15 ; Rust 1.95 au minimum. Raison : le ray
  tracing matériel et DLSS ne sont accessibles que par Vulkan, et DLSS demande wgpu ≥ 26.
- `gpu::GpuSetup` crée un seul périphérique pour l'interface et la vue 3D : Vulkan avec *ray query* si la machine
  l'offre, sinon le périphérique habituel de la plateforme. `PISTONFORGE_NO_RT` désactive le ray tracing matériel,
  `WGPU_BACKEND` choisit l'API.

### 34.11 RT2 — cœurs RT (réalisé)

- Le path tracer a deux traversées pour un même transport : `trace_hw.wgsl` (*ray query*, une structure par
  maillage et une par pose) et `trace_sw.wgsl` (BVH d'origine, sans matériel RTX ou sur demande).
- **Coupe sans *any-hit*** : les solides coupés ont leur propre masque, et leur rayon est réduit au demi-espace
  conservé. Une première surface quittée de l'intérieur signifie une entrée par la coupe. Tout reste opaque.
- **Flou de mouvement** : une structure par pose ; chaque passe voit une pose, à tour de rôle.
- **Validation** : four blanc sur les deux traversées, et images identiques (moteur en ligne et en V, fermé, coupé,
  rayons X) : écart moyen inférieur à 5·10⁻⁵ de la plage affichée.
- **Performance**, RTX 3080, 1280 × 800, 6 rebonds : 5,4 à 5,6 ms par échantillon en coupe, contre 34 à 50 ms par
  le calcul logiciel. Structures d'un 4 cylindres turbo (1,3 million de triangles) : 45 ms ; V24 : 117 ms.

### 34.12 RT3 — path tracing temps réel, DLSS Ray Reconstruction (réalisé)

- **Trois rendus** au choix : *Rapide* (pixellisation), *RTX temps réel*, *Photoréaliste* (accumulation, sans IA :
  la référence), ce dernier dans l'espace « Rendu » seulement, où « Figer l'instant » passe du temps réel à
  l'accumulation.
- **`realtime.rs`** : un échantillon par pixel à résolution réduite, avec décalage sous-pixel. Guides lus sur la
  première surface opaque : albédos diffus et spéculaire, normale et rugosité, profondeur, vecteurs de mouvement,
  distance vue dans le miroir. DLSS débruite et agrandit, puis vient le tone mapping habituel.
  - Mouvement : pose précédente de chaque instance (n-ième usage de chaque maillage). Une face de coupe reste où
    est le plan.
  - Particules : couche à part, agrandie sans débruitage.
  - Luminance d'un échantillon bornée à 24 fois le blanc : moins de scintillement, un peu d'énergie perdue [S].
    Sténopé ; la profondeur de champ est réservée à l'accumulation.
- **Licence**, à la manière de Blender (Cycles 5.3, PR 153077) : aucun fichier NVIDIA dans le dépôt ni dans le
  programme, à la compilation comme à la distribution. `ngx.rs` ouvre au démarrage le composant NGX du pilote
  (`_nvngx.dll`, dossier donné par le registre), qui contient DLSS Ray Reconstruction depuis la version 620. Avec
  un pilote plus ancien, l'utilisateur peut poser lui-même `nvngx_dlssd.dll` à côté de l'exécutable.
  - Déclarations écrites pour ce projet, limitées aux appels utilisés. Le chargeur officiel sans bibliothèque
    n'existe que pour CUDA ; ici tout passe par Vulkan.
  - Windows x86-64 seulement : la table des fonctions virtuelles suit l'ordre du compilateur de Microsoft.
  - Le pilote 621 répond « non implémenté » pour les extensions d'instance : elles sont facultatives.
  - Sans DLSS, `Gpu::dlss` porte la raison (`dlss::Missing`), l'interface l'affiche et montre la vue rapide.
- **Validation** (pilote 621.47, RTX 3080, aucun fichier NVIDIA à côté du test) : vecteurs égaux à la projection géométrique à 0,12 pixel près sur tous
  les pixels testés ; image fixe à 1,3/255 (écart quadratique moyen, blocs de 4 × 4) de la référence à 512
  échantillons.
- **Performance**, RTX 3080, vue en coupe, 2560 × 1440, processeur compris :

  | Moteur | Qualité (1707 × 960) | Performance (1280 × 720) |
  |---|---|---|
  | 4 cylindres turbo | 17,6 ms | 11,4 ms |
  | V8 | 16,8 ms | 10,1 ms |
  | V24 | 16,1 ms | 11,3 ms |

- **Limite** : au régime réel, le vilebrequin fait plus d'un tour par image. Aucune image passée ne sert alors à
  reconstruire ces pièces, qui restent plus floues qu'au ralenti.
- Ce que DLSS partage avec MetalFX (images, qualités, décalages, raisons d'absence) est dans `reconstruct.rs`,
  et `Gpu::dlss` est devenu `Gpu::reconstruction`. Sur Mac : §34.19.

### 34.13 F4 — contacts, sièges, huile, matières (réalisé)

- **Aucune pièce n'en traverse une autre.** Un test mesure, à plusieurs instants du cycle, la profondeur à laquelle
  les sommets de chaque pièce entrent dans les autres (nombre d'enroulement par lancer de rayons, distance au
  triangle le plus proche). Seuils : 0,5 mm pour une pièce mobile (§34.20), 7,5 mm pour un conduit (brides et
  raccords). Les préréglages livrés sont vérifiés ; `AUDIT=<preset> cargo test -p render3d audit -- --ignored --nocapture` liste tout.
- **Placement des conduits** (`route.rs`) : la pose gloutonne est suivie de `refine`. Chaque volume et le turbo y
  sont repris tour à tour, en connaissant leurs voisins (longueurs, contacts, ports d'équerre). Trois variantes
  d'entrée de plénum sont calculées en parallèle, la meilleure est gardée ; les lignes libres sont retracées à la fin.
  Un conduit court reste droit. Filtres et papillons se raccourcissent si la place manque.
- **Distribution** : poussoirs à tête bombée [S]. Le profil de chaque came est l'enveloppe de son poussoir (loi de
  levée simulée, décalage latéral compris) : contact à 0,6 mm près sur tout le cycle. Un rayon égal à la levée
  mordrait sur les flancs, et la loi simulée est trop vive pour un poussoir plat (came creuse).
- **Sièges et guides de soupapes** : bague frittée à portée de 45° sur laquelle repose la soupape fermée, guide en
  bronze qui s'arrête au ras du plafond du conduit (hauteur calculée sur la forme du conduit) ; bague au ras de la paroi du conduit,
  qui s'y raccorde par un arrondi (`sdf::Throat`) ; logements usinés
  dans la culasse. Diamètre de soupape simulé, reste [S].
- **Culasse** [S] : chambres d'eau sous le plancher des cames, creusées en laissant une paroi d'épaisseur constante
  autour des conduits, puits, guides et chambres (`sdf::Jacket`) ; aucune sur un moteur à air. Les poussoirs coulissent
  dans des blocs massifs reliés aux parois, avec une galerie d'huile (`tappet_blocks`), sous la came à sa levée
  maximale. Sous des linguets, les logements des butées d'une rangée forment une rampe continue, percée en long par la
  galerie d'huile à hauteur de leur gorge (omise si elle entrait dans un puits), reliée à la paroi, ou à l'autre rampe
  par une vallée plus basse ; un rebord entoure le siège de chaque ressort (`adjuster_rails`). Le moteur thermique de la
  simulation n'en dépend pas.
- Plans de joint dressés (les congés des champs de distance les faisaient gonfler), piston évidé sous la calotte,
  bouts de vilebrequin qui ne traversent plus les bielles, manetons plus étroits quand deux bielles se côtoient (V).
- **Huile** au fond du carter jusque sous les contrepoids [S], sauf en deux-temps. Niveau immobile.
- **Coupe** : le côté retiré est fixe par défaut, choisi face à la caméra au moment du clic. En option il suit la
  caméra : passé 10° derrière le plan, celui-ci sort du moteur puis rentre par l'autre côté, sans saut. Hors coupe
  longitudinale, les pièces mobiles entièrement du côté retiré disparaissent. Les particules ne sont plus coupées
  (réglable, comme le gaz des cylindres).
- **Matières** (`surfaces.rs`) : couleur, rugosité et caractère métallique de neuf familles ; opacité, contour,
  indice et teinte du verre ; hachures ; opacité des couleurs de données dans les conduits transparents et les
  cylindres (en rayons tracés, film traversé au hasard à cette proportion). Les cousines d'une matière suivent en
  proportion ; les valeurs par défaut redonnent les matériaux de référence.
- **États de surface** (`surface.wgsl`) : textures calculées dans le shader à partir de la position sur la pièce, sans
  image ni UV, en vue rapide comme en rayons tracés : grain de fonderie (alu, fonte), tournage (pistons, volant),
  bielles fraisées, rodage croisé à 50° dans les chemises, grain des plastiques et caoutchoucs, peinture givrée, grenaillage, taches
  des tubes, zinc, papier du filtre. Le fini est porté par `Material::flags` (`scene::finish`). Chaque détail
  s'efface sous la taille d'un pixel. Tailles et contrastes à l'œil [S], rayures plus grosses que les vraies ;
  réglage d'intensité, absent en vue « données ».

### 34.14 F5 — culasse refaite, arêtes vives (réalisé)

- **Mailleur** (`sdf.rs`) : « dual contouring » (Ju et al., SIGGRAPH 2002) au lieu des filets de surface. Le sommet
  d'une maille se place où se coupent les plans tangents : les arêtes usinées (jupe de piston, alésages, plans de
  joint) sont droites et nettes, avec une normale par face.
- **Hauteur de culasse** : `fit_head` la calcule pour que l'assise des ressorts reste au-dessus de la vraie cavité
  des conduits, avec une paroi entre les deux. Les ressorts débouchaient auparavant dans les conduits.
- **Conduits** : une branche par soupape, raccordée au tronc commun par des congés. Si un puits de bougie gêne, les
  branches passent de chaque côté [S].
- **Chambre et conduits sont la surface même de la pièce moulée**, triée après maillage pour garder leurs
  températures et leurs gaz. Il n'y a plus de plafond de chambre dessiné par-dessus, sans trous de soupapes.
- **Bougie** : pointe à la place simulée ; sous un toit à deux pentes, elle penche pour sortir entre les arbres à
  cames [S], dans un tube d'acier qui traverse le cache. Filetage réduit si un siège est trop proche.
- **Distribution** : ressorts à spires séparées, coupelles, poussoirs à galet (le galet remplace la tête bombée du
  §34.13, même contact avec la came), paliers d'arbre à cames avec chapeaux.
- **Pièces emboîtées** : un jeu de 0,2 mm partout. Deux solides qui se recouvrent se masquent mutuellement la face
  de coupe.
- **Conduits extérieurs** (`route.rs`) : si une longueur est manquée de plus de 1,5 %, le placement est repris avec
  un peu plus de place autour du moteur (jusqu'à 30 mm).

### 34.15 F6 — ressorts de soupapes, fond indépendant (réalisé)

- **Ressorts** (`engine_parts::Spring`) : fil rond, une spire morte jointive à chaque bout, extrémités meulées plates sur
  trois quarts de tour. Le nombre de spires laisse un jeu entre elles à la levée maximale [S]. Seules les spires
  actives se resserrent : 12 formes calculées entre fermé et levée maximale, la plus proche étant ajustée à la hauteur
  exacte. Étirer un seul maillage aplatissait le fil. `Frame::pose_sets` les fait suivre comme une seule pièce par le DLSS.
- **Sous chaque ressort** : coupelle d'appui en acier et joint de queue de soupape avec son ressort annulaire [S].
- **Fond** (`Background`) : environnement d'éclairage, autre décor (intégré ou HDRI), image (PNG, JPEG, WebP, BMP), couleur,
  dégradé ou noir. Lumières et reflets viennent toujours de l'environnement d'éclairage, et changer celui-ci ne change
  plus un fond choisi à part.
- **Couleurs exactes** : un décor est exposé pour lui-même ; image, couleur et dégradé passent par l'inverse de la courbe
  de tons (`env::exposed_value`), pour ressortir comme choisis quelle que soit l'exposition (blancs limités à 251/255).
- `shaders/backdrop.wgsl` est commun à la vue rapide, à la vue RTX, à la photo et aux films.

### 34.16 F7 — jonctions des conduits (réalisé)

- **Collecteurs** (`parts::vessel`, `sdf::Branch`) : chaque branche part de l'axe exact de son tube, à sa section, puis se
  courbe vers l'axe commun. Les branches partaient auparavant en ligne droite vers le centre : leur bout était de travers
  et laissait des jours. Les congés s'annulent aux embouchures (`Solid::mouths`), qui gardent donc le diamètre du tube.
- **Bouts de tubes** (`end_directions`) : coupés d'équerre dans la direction de ce qu'ils rencontrent (jusqu'à 4° d'écart
  avant).
- **Changements de diamètre** : le saut de section simulé reste à l'intérieur. À l'extérieur, un cône soudé côté chaud
  (`reducer`), un manchon conique côté froid (`coupler`), chaque collier au diamètre de son tube.
- **Soudures** : cordon bas et large, à fines vagues. **Filtre** : papier plissé annulaire et embouts serrés sur les
  tubes (le papier traversait le conduit).
- Contrôle visuel : `gallery <moteur> <préfixe> joints,jointscut`, une vignette par raccord, fermé et en coupe.

### 34.17 Écran de chargement (réalisé)

- Au lancement, un film sur fond noir couvre l'interface pendant que le modèle 3D du moteur chargé se construit
  (`View3d::preload` : éclairage et scène sur des threads, puis shaders des lancers de rayons si la vue en
  utilise). Barre en bas, fondu de 0,6 s vers l'accueil. Le film joue toujours en entier ; si le chargement
  dure plus, la dernière image reste (abandon 20 s après la fin du film).
- Le film (210 images JPEG 1920 × 1080, `crates/app/assets/intro/intro.bin`) est pré-calculé au path tracer par
  `cargo run --release -p render3d --example intro` : piston, bielle, soupapes, ressorts et arbres à cames vus
  en contre-plongée, de la fermeture de l'admission à la détente, 122° après le PMH (quatre poses par image, à 2 échantillons par pixel, débruitées par DLSS en 2880 × 1620 ; obturateur de 90°, sténopé ; flou de profondeur d'un 85 mm à f/6 ajouté d'après les distances, module `look/defocus.rs` ; images brutes gardées dans `target/site-media/intro`, `-- finish [ouverture]` refait la finition sans recalculer ; rendu film du module `look` partagé avec les coupes du site : franges, halo, courbe, grain ; caméra à hauteur fixe, qui avance, ralentit très progressivement quand le piston arrive en haut, puis continue doucement jusqu'à se poser). Le mouvement est celui de la simulation
  (`validation/reference/single_cylinder_4t_si`) ; l'éclairage de la combustion est une mise en scène (lampes hors champ, flamme et
  suie atténuées). `-- stills <préfixe>` rend quelques images fixes pour le réglage.
- Absent des captures `PISTONFORGE_SHOT`, sauf avec `PISTONFORGE_SHOT_SPLASH`.

### 34.18 F8 — mouvement de la charge, soupapes, bol, injecteurs et gouttes (réalisé)

La simulation ne change pas : `CylinderSample` et `EngineGeometry` montrent des grandeurs qu'elle calculait déjà.

- **Swirl et tumble** (`particles_step.wgsl`) : vitesse angulaire et amplitude de la cellule du §38.
  - Swirl : rotation en bloc, exacte quel que soit le pas d'image.
  - Tumble : champ de ψ = A sin(πx/B) sin(πz/H), ramené à la corde du cylindre ; vers l'échappement sous la culasse.
  - Turbulence : chaque particule garde un tourbillon d'intensité u′ et de durée ν_t/u′² (Uhlenbeck et Ornstein, Phys. Rev. 36,
    1930, solution exacte) : trajectoire lisse au ralenti, diffusion ν_t aux temps longs, quel que soit le pas d'image (test).
    Conduits : u/20 pendant 0,8 r/u **[S]**.
  - Modèle du §38 coupé : pas de tourbillons, turbulence de la corrélation.
- **Soupapes** : une particule passe par une soupape ouverte, tirée selon son débit. Elle contourne la tête dans la fente
  que laisse la levée, à la vitesse simulée (débit / aire effective, au plus sonique), dans les deux sens.
  - Forme du trajet, décroissance du jet et rebond sur le piston : illustratifs [S].
  - Aspiration vers une soupape qui laisse sortir le gaz : puits, r³ = r₀³ − 3Qt/2π.
  - Le gaz sorti n'est plus montré ; il revient avec celui qui entre.
  - Entre conduit et cylindre, les particules de l'un relaient celles de l'autre, une par une, autour de la soupape ; la
    température passe de l'un à l'autre le long de ce trajet **[S]**.
  - Deux temps : passage par le carter et les transferts, §34.21.
- **Bol** : piston creusé aux dimensions simulées, couronne relevée pour laisser tourner le pied de bielle [S]. Le rayon des
  particules est placé par fraction de volume : elles y entrent quand le piston monte (chasse).
- **Injecteurs** (`engine_parts::InjectorSite`) : corps, logement dans la culasse et rampe par banc, formes [S].
  - Dans le conduit, à `injector_distance` des soupapes.
  - Direct, à `HeadLayout::injector` : couché sous le conduit près du bord de l'alésage (bride relevée), sinon dans un puits
    entre les arbres à cames, incliné pour passer à côté des lobes. Le diesel mesuré à six cylindres (§39) garde un
    contact avec ses cames : la disposition trouvée pour ses quatre soupapes ne laisse pas de passage.
- **Position de l'injecteur direct** : paramètres `injector.x` et `injector.y`, à la souris sur les fiches Allumage et
  Carburant, avec les ponts minimaux des bougies. Clés de préréglage facultatives `fuel_system.injector_x` et `injector_y`.
  Par défaut, l'endroit libre le plus proche du bord d'admission (essence) ou de l'axe (diesel). Sans effet sur les
  résultats : le cylindre est 0D. `injector_distance` est réglable aussi, et choisit la maille qui reçoit le carburant.
- **Gouttes** : un cinquième de particules en plus. Elles naissent pendant les ouvertures simulées, transmises par
  intervalles : une injection plus courte qu'une image compte aussi.
  - Pénétration ∝ t, puis ∝ √t après la rupture du jet (forme de Hiroyasu et Arai, SAE 900475). Coefficients 0,39 et 2,95
    **non vérifiés sur l'article [S]**.
  - Taille (100 µm conduit, 15 µm direct essence, 10 µm diesel), nombre et angle des trous, évaporation en d² : [S].
  - Affichage seulement : la simulation évapore toujours le carburant d'un coup (§23.3).
- **Coût mesuré** : 0,2 à 0,3 ms pour 100 000 particules et 20 000 gouttes (RTX 3080, 1280 × 800).
- **Tests** : `gpu_tests.rs` (swirl sur les deux bancs d'un V, tumble, soupapes, gouttes), `tests/display.rs` (carburant montré
  = carburant délivré), collisions de tous les préréglages et de trois moteurs mesurés à injection directe.

### 34.19 RT4 — path tracing temps réel sur Mac, MetalFX (réalisé)

- **`metalfx.rs`** : `MTLFXTemporalDenoisedScaler` débruite et agrandit en une passe, à la place de DLSS (§34.12).
  Apple silicon et macOS 26 au minimum. Le framework est ouvert au démarrage et ses classes cherchées par leur nom :
  rien n'est lié, l'application démarre toujours sur macOS 11. `PISTONFORGE_NO_METALFX=1` le laisse de côté.
  `objc2-metal-fx` est écarté, car il lie le framework sans condition.
- **Conventions**, établies par l'en-tête d'Apple ou par essai :

  | Entrée | Convention |
  |---|---|
  | Mouvement | pixels, vers l'image précédente, échelle 1 |
  | Décalage | opposé de celui des rayons, comme pour DLSS (essai : les autres signes augmentent l'écart) |
  | Profondeur | celle de la projection, 1 au plan proche et 0 au loin (`metalfx_guides.wgsl`) |
  | Rugosité | perceptuelle, dans une image à part |
  | Particules | prémultipliées (test `the_overlay_is_premultiplied`) |
  | Matrices de caméra | sans effet mesurable, non transmises |

- **Création en arrière-plan** : le système compile ses programmes pour chaque nouvelle taille, de 0,1 à 4,5 s. Un
  autre fil s'en charge ; `Realtime::ready` répond « pas encore » et l'interface montre la vue rapide.
- **Structures d'accélération** : la structure d'une pose désigne celles des maillages par identifiant. Metal ne voit
  pas cette dépendance et la construisait trop tôt : des pièces manquaient, aussi dans le rendu photoréaliste.
  `build_hw_meshes` attend donc la fin des maillages (Apple seulement).
- **Temps GPU** : les puces Apple n'horodatent qu'aux bords des passes, et la lecture n'attend pas l'écriture. Une
  image à la fois est mesurée, puis lue une fois finie. Le temps de MetalFX comprend le tone mapping.
- **Validation** (M5, macOS 27.2) : tracés matériel et logiciel égaux, aussi sur douze poses successives ; vecteurs
  exacts à 0,12 pixel près ; écart quadratique moyen à la référence (blocs de 4 × 4) de 5,7/255 image fixe
  (DLSS : 1,3) et 4,1/255 caméra et moteur en mouvement. L'écart restant est surtout sur les métaux.
- **Performance**, M5 (10 cœurs GPU), vue en coupe, 2560 × 1440, processeur compris :

  | Moteur | Qualité (1707 × 960) | Performance (1280 × 720) |
  |---|---|---|
  | 4 cylindres turbo | 42 ms | 30 ms |
  | V8 | 51 ms | 29 ms |
  | V24 | 59 ms | 31 ms |

  MetalFX en prend 13 à 15 ms en Qualité et 9 à 11 ms en Performance ; le reste est surtout le tracé.

### 34.20 F9 — pièces affinées, étincelle, niveau de détail (réalisé)

- **Contacts** : 72 instants, tous les 10° sur 720°, 0,5 mm entre deux pièces dont l'une bouge. Les emboîtements
  voulus sont listés un par un dans le test. Corrigés à leur cause : puits de bougie plus étroits que l'écart entre
  ressorts et cames, place des vis de bielle dans le bloc, injecteurs, rampe d'injection évitée par les conduits.
- **Pièces** : toutes les cotes dérivent de `Dims` et de `EngineGeometry` ; les formes ajoutées sont **[S]**. Chapeaux et
  vis d'arbres à cames, chambre et calotte brunies ; soupapes d'échappement d'une autre nuance, clavettes ; segments
  coupés, axe creux et circlips, revêtement de jupe ; bague et coussinets de bielle ; vilebrequin forgé (congés, trous
  d'huile et d'équilibrage) ; bougie complète (filets, joint, isolant nervuré, électrode de masse). Le maillage des
  champs de distance est réparti sur plusieurs fils. `lathe_soft` arrondit les arêtes des pièces tournées.
- **Étincelle simulée** : `CylinderSample::sparks` garde les quatre dernières (numéro, instant interpolé dans le pas,
  angle, allumage ou raté). Affichage seulement. Un raté de richesse donne une étincelle sans flamme ; contact coupé,
  rupteur ou diesel : aucune.
- **Arc** (`spark.rs`) : seize lignes brisées entre les électrodes (déplacement du point milieu), choisies, tournées et
  étirées selon le numéro de l'étincelle : chaque allumage diffère, une image rejouée est identique. Durée de 1,2 ms
  simulée **[S]** : éclair, puis décharge qui faiblit en se courbant (phases : Heywood 1988, §9.5.1).
- **Haut régime** : l'étincelle reste 60 ms réelles dans l'œil **[S]**, converties en temps simulé par la vitesse de la
  vue. La somme des dernières est normalisée : éclairs séparés au ralenti moteur, lueur presque constante à 7000 tr/min
  (moins de 8 % d'écart entre deux images). À l'arrêt, seule la décharge elle-même est montrée.
- **Lumière** : `Cyl::spark` porte l'éclat, la teinte, le rayon du halo et la part de flamme. Halo analytique, jamais
  plus petit que quelques pixels. Vue rapide : lumière sans ombre, limitée à l'intérieur du cylindre. Rayons tracés :
  un arc tiré selon sa contribution, avec rayon d'ombre ; l'arc n'est compté comme surface émissive que vu directement
  ou par reflet. La flamme naît au même point et prend le relais pendant la décharge.
- **Niveau de détail** (`lod.rs`) : les maillages de plus de 4000 triangles ont jusqu'à trois versions allégées, sommets
  regroupés par cellules de 1, 2 et 5 mm (Rossignac et Borrel 1993). La position ne dépend que de la cellule : un solide
  fermé le reste, ce qu'exigent les coupes. La vue rapide prend la plus légère dont la cellule couvre moins de deux
  pixels. Quatre cylindres, 640 × 480 : 2,47 M de triangles de près, 1,07 M moteur cadré, 0,49 M trois fois plus loin
  (1,7 → 0,9 ms par image). Les rayons tracés gardent les pièces complètes.
- **Outils** : `examples/parts.rs` (pièces seules, cadrage fixe) et `examples/spark.rs` (âges de l'arc, deux avances).

**Commande des soupapes** (`finger.rs`, réglage `valves.drive`, enregistré avec le moteur ; il ne change que le
dessin, la levée reste la loi simulée).
- **Linguet à galet** (défaut, moteurs de voiture actuels) : butée hydraulique fixe, linguet qui appuie son patin
  sur la queue, galet attaqué par la came. Le basculement du linguet est résolu pour la levée simulée, et la came est
  l'enveloppe du galet. Les butées se logent entre les arbres à cames, sinon à l'extérieur quand un puits, un
  ressort ou un arbre gêne.
- **Poussoir** (motos) : godet à dessus bombé qui coiffe le ressort et coulisse dans la culasse. Le bombé est le
  plus grand qui laisse la came sans creux ni repli, calculé sur la levée. Deux arbres à cames trop proches (soupapes
  droites rapprochées, comme sur le monocylindre diesel) gardent les linguets.
- La largeur de la culasse et le tracé des conduits de culasse ne dépendent pas de la commande. Le §34.13 et les
  « poussoirs à galet » ci-dessus décrivent les versions précédentes.

### 34.21 Deux temps en 3D (réalisé)

Modèle visuel : 125 de compétition à clapets, refroidi par eau (`two_stroke.rs`). La 3D montre le calcul du §30 sans le modifier.

- **Lumières** : hauteur, largeur, position et rayons sont ceux des `Port` simulés. Le piston les découvre donc aux angles du
  calcul ; un test compare les aires découvertes tous les 3°, à 3 % près. Leur place autour de l'alésage est **[S]** :
  échappement en face de l'admission, transferts par paires, symétriques, à l'écart de l'échappement. Si elles ne tiennent
  pas sur la circonférence, elles sont rétrécies ensemble.
- **Transferts** : conduits creusés dans le fût, du carter à la lumière, ouverts au pied du cylindre **[S]**.
- **Admission et échappement** : la boîte à clapets est inclinée de 0,36 rad et son conduit passe du rectangle des lames à la
  lumière sans marche ; l'échappement descend de 0,30 rad **[S]**.
- **Bloc à clapets** (`reed.rs`) : lames qui se courbent sous la levée simulée, posées sur leur siège.
- **Carburateur du 125** : boisseau, aiguille et cuve comme au §34.9, avec le venturi et le ralenti du préréglage.
- **Eau** : chambre autour de la chemise au-dessus des transferts, passages au plan de joint, chambre de culasse, raccords
  d'entrée et de sortie. Un test vérifie qu'elle ne touche ni les gaz, ni l'alésage, ni le carter. L'eau en mouvement n'est
  pas montrée. Refroidi par air : ailettes, sans chambre.
- **Bas moteur** : deux demi-carters, une chambre étanche par cylindre, masses pleines, roulements et joints, bielle à
  aiguilles, piston à deux segments dont la jupe couvre l'échappement au PMH. Les cylindres sont écartés pour loger tout cela.
- **Particules** (`particles_ported.wgsl`) : conduit d'admission → clapets → carter → transferts → cylindre → échappement, et
  retour quand le débit s'inverse.
  - Les débits viennent de `CrankcaseSample::passed`, masses cumulées aux trois passages : la différence entre deux images est
    le débit moyen, retours compris. Le calcul ne relit pas ces compteurs.
  - Le gaz qui sort a la composition du modèle de balayage de Blair (`leaving`) : brûlé d'abord, puis de plus en plus frais.
  - Retour du pot : les particules fraîches ne reviennent que si l'onde simulée inverse le débit à la lumière.
  - La trajectoire dans le cylindre (jets à l'opposé de l'échappement, montée, retournement sous la culasse), l'entraînement
    par les masses et les températures séparées du frais et du brûlé sont **[S]** : le cylindre simulé est 0D.
- **Limites** : les transferts restent un orifice sans inertie (§30.3) ; boîte de vitesses et allumage ne sont pas dessinés ; le
  volume dessiné du carter n'est pas ajusté au volume simulé ; les particules sont moins denses dans le tube d'échappement que
  dans la lumière, car leur nombre par volume y est réglé à part.
- Images de contrôle : exemple `two_stroke` (`shapes` ou `flow`). Références : photos de cylindres et de vilebrequins de
  Wikimedia Commons (« 2 stroke cylinder », « Cilindro Cagiva SXT 350 », « 80erwelle »).

### 34.22 Distribution par courroie ou par chaîne (réalisé)

Réglage `valves.timing` (`belt` ou `chain`), enregistré avec le moteur. Sans choix (`EngineConfig::cam_drive`) : chaîne
jusqu'à deux cylindres, courroie au-delà. Un moteur à lumières garde son avant. Dessin seulement : la simulation ne connaît que les
arbres à cames et leur demi-vitesse, tout le reste est **[S]**.

- **Tracé** (`timing.rs`) : plan (y, z) vu de l'avant, courroie dans le sens horaire. Tangentes et arcs exacts entre
  cercles. Pas de 8 mm (réduit sous 70 mm d'alésage), 14 à 22 dents au vilebrequin, le double sur les cames.
- **Galets** : places cherchées sur une grille, avec au moins 6 dents en prise sur chaque pignon et 4 mm visés autour de la
  courroie. Un moteur en ligne n'a que le tendeur, sur le brin mou ; V et plat ont deux galets fixes au plus. Le tendeur
  est ensuite avancé jusqu'à une longueur d'un nombre entier de dents.
- **Arbres trop proches** (diesels à soupapes droites) : l'arbre d'admission porte la grande poulie et entraîne l'autre par
  une petite courroie, dans un second plan.
- **Mouvement** : 16 maillages couvrent un pas de dent. Le déplacement suit `EngineSnapshot::theta` : les marquages ne
  reviennent devant les mêmes dents qu'après de nombreux tours, comme sur une vraie courroie.
- **Marquages** (`timing_parts::print`) : nom, nombre de dents, largeur et pas de la courroie dessinée, flèches, traits de
  calage. Ce sont des pièces minces, sans texture : même rendu en vue rapide et en rayons tracés. C'est le marquage d'une
  pièce, pas un texte d'interface : il n'est pas traduit. Les traits sont face aux repères au PMH d'allumage du cylindre 1.
- **Pièces** : proportions d'après des photos de Wikimedia Commons (catégorie *Timing belts (camshaft)*) : poulies
  frittées à quatre bras évasés, tendeur à excentrique, index et ressort, joint de roulement bleu.
- **Carter** (`casing.rs`) : pas de boîte rapportée. Le bloc, les culasses et leurs couvercles prolongent leurs propres
  sections devant les cylindres, autour d'un puits creusé au contour du tracé ; les plans de joint continuent jusqu'à
  l'avant. Là où le tracé dépasse, une paroi de 4 mm s'y raccorde par congé. Dans un V, les deux culasses se rejoignent au
  plan médian.
  - Courroie : couvercle d'une pièce, au ras des côtés, vissé dans l'épaisseur des parois ; joints d'arbres au fond du puits.
  - Chaîne : paroi avant dans la continuité de chaque pièce, puits ouvert sur la boîte à cames, seul un couvercle rond
    autour du vilebrequin est vissé.
  - `Visible::timing_cover` enlève la face avant.
- **Chaîne** (`chain.rs`) : une par rangée, dans des plans successifs. Pas de 6,35 mm (réduit sous 70 mm d'alésage),
  12 à 20 dents au vilebrequin, nombre pair de maillons ; le pas absorbe l'écart de longueur (moins de 6 %). Guide fixe sur
  le brin tendu, patin du tendeur sur le brin mou : des arcs de grand rayon dans le même calcul de tracé que la courroie.
  Chaque maillon est une pièce rigide placée d'axe en axe ; les maillons cuivrés marquent le calage. Arbres trop proches :
  petite chaîne entre eux.
- **Conduits** : ils évitent une boîte par rangée de cylindres si le V dépasse 75°, une seule sinon.
- **Limites** : pas de pompe à eau ni d'accessoires ; le tendeur est fixe ; ni la courroie ni la chaîne ne vibrent.

## 35. Passe d'optimisation de la simulation

Mesures sur Ryzen 5 5600X (6 cœurs, 12 fils) : µs par pas interne, meilleur de trois, exemple `realtime`.
Le facteur temps réel vaut 20,8 µs (48 kHz) ou 10,4 µs (96 kHz) divisé par le coût d'un pas.

| Preset (cadence) | Avant, série* | Après, 1 fil | Après, fils automatiques | Temps réel après |
|---|---|---|---|---|
| Monocylindre à conduits (48 kHz) | 16,5 | 11,6 | 6,8 | ×3,1 |
| 2T 125 GP (96 kHz) | 17,9 | 13,0 | 8,0 | ×1,3 |
| Diesel monocylindre (96 kHz) | 14,7 | 10,0 | 6,4 | ×1,6 |
| 4 cylindres en ligne (48 kHz) | 57,7 | 42,7 | 17,4 | ×1,2 |
| 4 cylindres turbo (96 kHz) | 74,7 | 54,9 | 21,1 | ×0,49 |
| V8 (48 kHz) | 110,8 | 82,7 | 27,7 | ×0,75 |
| V12 (48 kHz) | 148,2 | 110,6 | 35,1 | ×0,59 |

\* L'application faisait tourner une **copie** du moteur (runtime, points de reprise), et une copie repartait
en série : avant cette passe, la simulation de l'interface était donc toujours monofil, quel que soit le
réglage. La colonne « avant » est le coût réel dans l'application.

### 35.1 Ce qui a été fait

1. **Les copies gardent leurs fils.**
   - Le nombre de participants est conservé par le clonage, et la réserve de fils démarre à la première
     utilisation : un point de reprise jamais restauré ne coûte aucun fil.
   - Le rendu de film limite sa copie à 2 fils pour laisser les autres cœurs à la simulation en direct.
   - Test : une copie à 3 fils et une copie à 1 fil restent identiques au bit près à l'original.
2. **Nombre de fils automatique revu** : un pour 30 cellules, au moins 3 et au plus 8, jamais plus que de
   tâches (conduits + cylindres), et deux fils logiques laissés à l'audio et à l'interface. L'ancienne règle
   (un pour 50 cellules, souvent 1) datait de noyaux plus lents ; mesures dans la doc de `pipe_threads`.
3. **Noyaux de cellules vectorisés sur 4 cellules** (`pipe/simd.rs`, crate `wide`, AVX2) : primitives et
   polynômes NASA, prédicteur MUSCL-Hancock, flux HLLC, mise à jour conservative et inversion de la
   température.
   - Chaque voie fait exactement les opérations du code scalaire, dans le même ordre : les résultats sont
     **identiques au bit près**. Deux tests le vérifient : HLLC sur 20 000 états aléatoires, et le solveur
     complet sur 400 pas contre le chemin scalaire forcé (cellules à cheval sur la limite des polynômes à
     1000 K, avec et sans carburant, conduit conique, frottement, transfert thermique).
   - Les groupes de quatre cellules qui ne partagent pas la même plage de polynôme, et les rares voies
     demandant le Newton complet, repassent par le code scalaire.
   - Les pentes de van Leer sont écrites sans branche (vectorisées par le compilateur).
   - Résultat : 96 → 44 ns par cellule et par pas.
4. **Démarrage à chaud des résolutions de faces.** Une face est résolue à chaque pas, environ 20 µs plus
   tard, et sa pression a peu bougé.
   - `valve_flux` repart de la pression et de la pente précédentes par un pas quasi-Newton puis des
     sécantes : environ 3,9 évaluations au lieu de 8,7.
   - Sans indication, en cas de non-convergence, ou si la racine tombe sous la pression sonique d'une
     sortie bloquée, retour à la résolution encadrée : c'est la même racine (résidu monotone).
   - Les jonctions démarrent leur Newton de la pression précédente.
   - Les indications voyagent dans l'état des cylindres, dans le couplage des sous-pas et dans les sorties
     des liaisons : déterministes, et copiées avec les points de reprise.
5. **Fausse position d'Anderson-Björck** à la place d'Illinois pour toutes les résolutions encadrées (un peu
   moins d'itérations).
6. **Cible x86-64-v3** (AVX2, FMA) dans `.cargo/config.toml`, pour tous les processeurs x86 depuis 2013-2015.
   Rust ne forme jamais de FMA de lui-même, donc les résultats sont inchangés.

### 35.2 Ce qui reste

(État à la fin de la première passe ; presque tout a été traité depuis, voir §35.4.)

- **Gros moteurs** : environ 7 cellules par conduit en moyenne. Le reste qui ne remplit pas un groupe de
  quatre passe en scalaire.
- **Étage 1** : faces des liaisons (volumes environ 300 ns, jonctions environ 340 ns, perforés) et dérivées
  des cylindres (environ 0,8 µs).
- **Synchronisation** : quatre barrières par pas.
- **Passage à l'échelle** : il plafonne vers 8 fils sur 6 cœurs physiques.
- **Noyaux scalaires** : les corrélations de frottement et d'échange thermique restent scalaires
  (environ 8 ns par cellule).

### 35.3 Changement de fréquence et réactivité en temps réel (24/12/2026)

Deux défauts signalés sur le 4 cylindres : le son devenait plus grave ou plus aigu après un changement de
fréquence interne, et toute l'interface ramait.

**Hauteur du son faussée par un changement de fréquence (bug).**
- Cause : la reconstruction du moteur remplaçait le modèle sans remplacer le rendu acoustique, resté
  construit pour l'ancienne fréquence.
  - À 96 kHz avec un rendu prévu pour 48 kHz, chaque pas donnait une trame de sortie. La cadence suit le
    remplissage du tampon audio : la simulation tournait donc à 0,5 × et le moteur sonnait une octave plus
    bas. À 24 kHz il sonnait plus haut. Les retards de propagation et les filtres étaient faux aussi.
  - Même effet avec la case « mode précision » (192 kHz).
- Correction :
  - le rendu déclare sa fréquence (`FrameRenderer::internal_rate_hz`) ;
  - `Runtime::reset_with` remplace le modèle et le rendu ensemble, dans un seul fondu ;
  - `reset`, `set_renderer` et le démarrage refusent un couple incohérent (`RuntimeError::RateMismatch`) ;
  - l'application reconstruit le rendu avec le modèle. Si les pistes changent (bouches ou turbo ajoutés ou
    retirés), elle recrée le runtime : c'est l'écart noté au §25 et au §26, désormais traité.
  - Le changement de point d'écoute construit son rendu pour le modèle en cours, et non pour des réglages
    en attente.
  - Le fil de simulation prend aussi le pas du nouveau modèle pour le facteur temps réel et le temps
    simulé, qu'il gardait de l'ancien.
- Tests :
  - après `reset_with` à une autre fréquence, la sortie reste à 48 000 trames/s et le temps simulé avance à
    1 s par seconde ;
  - le test de l'application change la fréquence (×2, ×0,5, ×1) et vérifie que le rendu suit.

**Interface figée quand la simulation passe sous le temps réel (cause principale du « tout rame »).**
- Mesures sur ce poste (Ryzen 5 5600X) :
  - une image de l'interface coûte au plus environ 1 ms de calcul, dans tous les espaces et tous les volets.
    Le dessin n'était donc pas en cause ;
  - le 4 cylindres à 48 kHz tourne à ×0,99 dans l'application, avec 93 % de charge du fil de simulation
    (×0,88 quand un autre programme charge la machine) : il est à la limite du temps réel.
- Cause : en temps réel, le fil de simulation enchaînait les pas tant que le tampon audio n'avait pas
  atteint sa cible, jusqu'à 200 000 pas (environ 4 s) avant de relire les commandes et de publier la
  télémétrie. Sous le temps réel, la cible n'est jamais atteinte : l'interface voyait le moteur figé et
  appliquait le papillon ou le démarreur avec plusieurs secondes de retard. Un test le reproduit : modèle
  à ×0,67, aucune télémétrie en une seconde.
- Correction :
  - rafales bornées à 4 ms de temps réel (`MAX_BURST`), y compris au ralenti ;
  - le tampon plein, repos d'un tiers de la cible (au plus 8 ms) au lieu de siestes de 1 ms. Les repos sont
    plus longs et plus rares, et les fils de calcul peuvent s'y mettre en veille ;
  - même modèle à ×0,67 : plus de 30 télémétries par seconde, et la pause s'applique en moins de 50 ms.

**Fils de calcul.**
- L'attente active des fils du pool avant leur mise en veille est limitée en temps (300 µs) au lieu de
  200 000 itérations. Ces itérations duraient 2,8 ms, plus que les siestes de 1 ms de l'ancienne boucle :
  les fils ne se mettaient jamais en veille.
- La charge CPU de l'application passe de 6,0 à 5,8 cœurs. Le gain est faible parce que le 4 cylindres
  occupe déjà son fil de simulation 93 % du temps.
- Le coût par pas est inchangé (16,8 à 23 µs selon la charge de la machine, 6 fils).
- Le nombre de fils devient un réglage à chaud, `simulation.threads` (0 = automatique, sans reconstruction,
  résultats identiques au bit près).
- Mesures :
  - un point de reprise (clone du moteur à chaque cycle) coûte environ 210 µs, et un instantané de
    télémétrie 7 µs (tables de flamme et tracé du cycle partagés depuis : §41.3) ;
  - l'exemple `realtime` affiche désormais ces deux coûts ;
  - le test ignoré `ui_frame_cost` de l'application mesure le coût d'une image par espace et par volet.

**Interface.**
- Elle se redessine au plus à environ 60 Hz (`request_repaint_after`), le rythme de la télémétrie. Les
  saisies et le path tracer demandent toujours leurs propres images.
- La barre d'état affiche la **charge du fil de simulation** (part du temps hors sommeil, `sim_load`).
  - Au-delà de 97 % en temps réel, elle passe en orange, avec une infobulle qui explique que le son va se
    hacher et comment alléger le calcul.
  - La même infobulle donne le temps de calcul d'une image de l'interface.

**Ce qui reste.** Le 4 cylindres à 48 kHz n'a pas de marge sur ce poste : quand la machine est chargée, le
son se hache, mais l'interface reste réactive. Pour gagner de la marge sans perdre en fidélité, il faut
réduire le coût par pas (étage 1 et barrières, §35.2).

### 35.4 Deuxième passe : coût d'un pas divisé par deux (24/12/2026)

Demande : le 4 cylindres atteignait vite 100 % de charge. Mesures sur Ryzen 5 5600X, µs par pas, meilleur de
trois mesures alternées ancien / nouveau, exemple `realtime` :

| Preset (cadence) | 1 fil, avant | 1 fil, après | Fils auto, avant | Fils auto, après | Temps réel après |
|---|---|---|---|---|---|
| 4 cylindres en ligne (48 kHz) | 42,4 | 19,7 | 16,8 (6 fils) | 10,1 (4 fils) | ×2,1 |
| Monocylindre à conduits (48 kHz) | 11,5 | 6,4 | 7,0 | 4,9 | ×4,3 |
| 2T 125 GP (96 kHz) | 12,8 | 6,8 | 7,5 | 5,4 | ×1,9 |
| Diesel monocylindre (96 kHz) | 10,0 | 5,5 | 6,3 | 4,3 | ×2,4 |
| 4 cylindres turbo (96 kHz) | 56,8 | 30,1 | 20,7 | 14,5 | ×0,72 |
| V8 (48 kHz) | 83,8 | 38,6 | 27,3 | 15,3 | ×1,4 |
| V12 (48 kHz) | 110,9 | 53,4 | 33,8 | 21,1 | ×0,99 |
| V24 (48 kHz) | 192,3 | 93,1 | 55,6 | 32,3 | ×0,64 |

Dans la chaîne temps réel complète (simulation et rendu audio, sans interface), la charge du fil de
simulation du 4 cylindres passe de 98-100 % à environ 62 %. Dans l'application, à 4000 tr/min pleins gaz, elle
affiche 58 % ; le V8 y tient tout juste le temps réel (97 %). L'écart avec les 48 % du seul pas vient du rendu
acoustique et des réveils.

**Ce qui a été fait.** Le profil fin (`--features fine-profile`, module `prof`) mesure chaque partie du pas.

1. **Liaisons résolues par quatre** (`network/batch.rs`) : jonctions de deux conduits, ouvertures dans un volume
   et cellules perforées. Mêmes équations que les modèles scalaires, Newton avec dérivée exacte, départ
   extrapolé des deux pas précédents. Les cas rares (orifice presque sonique, non-convergence) repassent par le
   modèle scalaire. De 14,4 à environ 2,8 µs avec le filtre à air (Newton à deux inconnues), le papillon et les
   bouches.
2. **Soupapes** : Newton avec dérivée exacte de l'équation de face (2 à 3 évaluations au lieu d'environ 4) ; le
   flux d'une soupape fermée est repris du premier étage.
3. **Cylindres** : une seule évaluation de la cinématique et des levées par étage ; rayon de flamme par inversion
   exacte de la table au lieu de 60 bissections ; angles de came calculés une fois ; `wrap` au lieu du `fmod` de
   la bibliothèque C.
4. **Conduits** : colonnes complétées à un multiple de quatre cellules, donc plus aucun reste scalaire (47
   cellules sur 203 dans le 4 cylindres). Frottement, échange thermique et sources latérales sont vectorisés.
   Les états d'extrémité sont lus dans les colonnes du pas suivant, déjà calculées.
5. **Flux entre mailles** (`pipe/faces.rs`) : les conduits d'un groupe sont mis bout à bout. L'énergie de
   formation, linéaire dans les masses partielles, est sortie des noyaux et transportée par les flux d'espèces
   en double précision. Les noyaux existent en `f64` et en `f32` (8 cellules par instruction).
6. **Combustion dans les conduits** : intégrale d'auto-allumage par quatre cellules.
7. **Parallélisme** : chaque tâche a son fil attitré, donc ses données restent dans le cache du même cœur, et les
   fils libres prennent les tâches que personne n'a commencées. Les volumes avancent dans la phase parallèle. Un
   fil pour 60 cellules, de 2 à 8 (au lieu de 30 cellules, 3 à 8).

**Exactitude.** L'exemple `trace` enregistre les pressions des cylindres et les débits aux bouches, et compare deux
trajectoires.

- **Défaut trouvé et corrigé.** Quand le gaz d'un conduit arrivait vite dans un volume à une pression à peine
  supérieure, la résolution encadrée pouvait finir sur la discontinuité de son résidu et rendre un débit presque
  nul : un mur devant un gaz à 300 m/s, d'un pas à l'autre. Il en naissait une oscillation parasite à l'admission,
  très sensible aux arrondis. Le sens de l'écoulement se décide maintenant à la pression du volume. Test :
  `fast_gas_enters_a_volume_at_nearly_the_same_pressure`.
- **Équivalence.** L'ancien code avec cette seule correction redonne le nouveau (en `f64`) sur 6 cycles à
  4000 tr/min : écart maximal de 2·10⁻¹⁰ sur les pressions des cylindres et de 10⁻⁷ aux bouches, relativement à la
  variation efficace du signal (monocylindre, diesel, 4 cylindres atmosphérique et turbo).
- **Simple précision des flux.** Masse, quantité de mouvement, énergie, espèces et température restent en `f64`, et
  le même flux sort d'une maille et entre dans la suivante : la conservation est exacte et l'arrondi ne
  s'accumule pas. Écart efficace `f32` / `f64` sur 6 cycles : environ 10⁻⁸ sur les pressions des cylindres et 10⁻⁶
  aux bouches. Diviser par deux le pas ou les mailles change les mêmes signaux de 2·10⁻³ à 9·10⁻³ et de
  2·10⁻² à 6·10⁻² : l'arrondi est environ 10 000 fois plus petit que l'erreur de discrétisation.
- **Deux-temps** : un front de flamme discret à l'échappement rend ses cycles sensibles à toute perturbation. Un
  régime décalé de 10⁻⁶ tr/min l'écarte plus que le passage en `f32`.
- `simulation.double_precision` rétablit les flux en `f64`. Le mode précision et l'étude de convergence l'utilisent
  toujours.
- Les résultats restent identiques au bit près quel que soit le nombre de fils : les groupes de conduits et de
  liaisons sont fixés à la construction, et chaque voie est indépendante de ses voisines
  (`unused_lanes_never_reach_the_cells`, `grouped_pipes_match_pipes_stepped_alone`).

**Écarté : le calcul sur GPU.** Un moteur n'a que quelques centaines de cellules et 48 000 pas par seconde, chacun
dépendant du précédent. Un aller-retour entre processeur et carte graphique dure plus longtemps que le budget
d'un pas (20,8 µs), et les shaders `wgpu` n'ont pas de `f64` en standard. Il conviendrait pour simuler des
centaines de moteurs à la fois.

**Ce qui restait** : le passage à l'échelle (de 19,7 à 10,1 µs avec 4 fils), traité au §35.5.

### 35.5 Troisième passe : partage entre les cœurs (24/12/2026)

Même poste, exemple `realtime`, µs par pas, nombre de fils automatique, meilleur cycle moteur parmi les mesures
alternées ancien / nouveau. L'exemple chronomètre maintenant chaque cycle : le meilleur est le moins perturbé par
les autres programmes. Les valeurs ne se comparent donc pas à celles du §35.4, qui sont des moyennes.

| Preset (cadence) | Avant | Après | Temps réel après |
|---|---|---|---|
| Monocylindre à conduits (48 kHz) | 4,7 | 3,5 | ×6,0 |
| 2T 125 GP (96 kHz) | 5,1 | 3,7 | ×2,8 |
| Diesel monocylindre (96 kHz) | 4,2 | 3,2 | ×3,3 |
| 4 cylindres en ligne (48 kHz) | 9,2 | 6,4 | ×3,3 |
| 4 cylindres turbo (96 kHz) | 14,5 | 10,9 | ×0,95 |
| V8 (48 kHz) | 13,9 | 10,8 | ×1,9 |
| V12 (48 kHz) | 18,5 | 14,6 | ×1,4 |
| V24 (48 kHz) | 30,3 | 23,7 | ×0,88 |

Dans la chaîne temps réel muette (simulation et rendu audio, 4000 tr/min, poste occupé par d'autres programmes), la
charge médiane passe de 70-74 % à 54 % sur le 4 cylindres. Le V8 tournait à 100 % avec des coupures ; il est à 87 %,
sans coupure.

**Ce qui a été fait.**

1. **Priorité des fils** (`threads`). Les fils d'un pas s'attendent plusieurs fois en dix microsecondes, alors que
   Windows donne le processeur à un programme pour dix millisecondes ou plus : un seul fil mis de côté arrête les
   autres. Le fil de simulation et ses fils de calcul passent au-dessus des programmes ordinaires, sous le rappel
   audio. Avec dix programmes qui saturent le poste, le pas médian du 4 cylindres passe de 160 à 16 µs. Au repos,
   rien ne change.
2. **Un seul départ des fils par pas** (`StepPool::run_stages`) au lieu de trois. Les tâches sont rangées en étages
   qui s'attendent seulement quand l'un a besoin de l'autre : les conduits sans soupape avancent pendant que les
   cylindres font leur deuxième étage. Un cylindre reste sur le même cœur avec les conduits de ses soupapes, ses
   événements et sa comptabilité.
3. **Moins de travail série.** La chaleur reçue par les parois est accumulée par le fil de chaque cylindre et
   déposée au pas thermique (toutes les 1 ms) : la température des parois ne change pas entre deux, donc rien n'est
   perdu. Les parois des conduits avancent avec leur conduit.
4. **Nombre de fils automatique** : un pour 40 cellules, de 3 à 6. Au-delà des 6 cœurs physiques, plus aucun gain.

**Exactitude.** Les points 1, 2 et 4 donnent des résultats identiques au bit près à l'ancien code : tous les
presets, à 1 et 5 fils, avec sous-pas CFL (24 kHz), à régime imposé et en régime libre. Le point 3 change l'ordre de
sommes, donc l'arrondi : l'écart efficace sur 3 cycles est de l'ordre de 10⁻⁹ sur les pressions des cylindres
(4 cylindres, V8). Décaler le régime de 10⁻¹⁴ en valeur relative dans l'ancien code change bien plus les mêmes
signaux (10⁻⁴ à 10⁻²), par le pas où tombe l'étincelle. Les résultats restent identiques quel que soit le nombre
de fils.

**Essayé et écarté.**
- **Fixer le cœur de chaque fil** (processeur idéal, ensembles de processeurs, masque d'affinité) : aucun gain au
  repos, et nettement pire quand un autre programme occupe le cœur choisi.
- **Compilation guidée par un profil (PGO)** : 2 à 3 %. Elle demande une compilation en deux passes et un profil à
  refaire à chaque version du compilateur.
- **Frottement et échange thermique en `f32`**, par groupe de conduits : écart négligeable sur les résultats, mais
  aucun gain mesurable. Les copies de colonnes annulent celui du calcul.

**Ce qui reste.** Le rendu acoustique ne coûte que 0,35 µs par pas (4 cylindres). Le turbo à 96 kHz et le V24 à
48 kHz restent juste sous le temps réel sur ce poste (turbo : voir §35.6). Avec 6 fils, le 4 cylindres va trois fois plus vite qu'avec un
seul : le reste tient à la baisse de fréquence du processeur, aux cœurs partagés avec les autres programmes et aux
échanges de données.

### 35.6 Quatrième passe : compresseur du turbo et conduits à deux cadences (24/12/2026)

**Compresseur (résultats identiques au bit près).** Le sommet de la caractéristique ne dépend que de la géométrie,
mais il était cherché sur 400 points deux fois par pas : environ 5 µs dans une seule tâche, que les autres cœurs
attendaient. Il est calculé une fois, à la construction (`Characteristic`). La turbine garde aussi le départ à chaud
de sa face d'un pas à l'autre (mêmes racines, à la tolérance du solveur). Le 4 cylindres turbo à 96 kHz passe de 9,7
à 8,2 µs par pas : **il tourne en temps réel (×1,27)**.

**Conduits à deux cadences** (`simulation.multirate`, désactivé par défaut). Là où une onde met plus de deux pas à
traverser une maille (admission froide, échappement du turbo à 96 kHz), le conduit peut avancer d'un pas double, un pas
sur deux.
- Restent à chaque pas : les conduits des soupapes, ceux qui portent une bouche ouverte et ceux reliés à un autre
  conduit par une perforation. Le choix est fixé à la construction, à partir des vitesses maximales attendues
  (480 m/s à l'admission, 1000 m/s à l'échappement). Un conduit lent qui dépasse la CFL prend des sous-pas.
- Les liaisons sont résolues à chaque pas avec le dernier état connu du conduit lent, qui reçoit ensuite la moyenne des
  deux flux. Masse et énergie sont exactes après chaque pas, flux en attente compris.
- Les jonctions entre deux conduits lents sont résolues un pas sur deux.

Gain et écart à 4000 tr/min. L'écart est efficace, relatif au signal, sur 3 ou 4 cycles ; « mailles / 2 » donne la
même mesure quand on divise les mailles par deux :

| Preset | Gain, 1 fil | Gain, fils auto | Écart, cylindres | mailles / 2 | Écart, bouches | mailles / 2 |
|---|---|---|---|---|---|---|
| 4 cylindres | 6 % | 3 % | 4·10⁻⁴ | 6·10⁻³ | 4·10⁻³ | 5·10⁻² |
| 4 cylindres turbo | 14 % | 11 % | 4·10⁻⁴ | 9·10⁻³ | 6·10⁻³ | 6·10⁻² |
| Diesel monocylindre | 12 % | aucun | 1,5·10⁻⁴ | 1,5·10⁻³ | 5·10⁻³ | 8·10⁻² |
| V8 | 4 % | 2 % | – | – | – | – |
| V24 | – | 6 % | – | – | – | – |

- **Son** (débit aux bouches, sous 5 kHz) : rien ne change à l'échappement. À l'admission, moins de 0,8 dB par bande,
  sauf 2,3 dB entre 1 et 2,5 kHz sur le V8. Diviser les mailles par deux déplace les mêmes bandes de 1 à 13 dB.
- **Décision** : l'option devait être active par défaut si son écart était au moins 10 fois plus petit que l'erreur de
  maillage sur tous les signaux. Il l'est 5 à 10 fois selon le signal (5 fois au débit d'admission du diesel) : elle
  reste désactivée, pour les gros moteurs. Le mode précision et l'étude de convergence ne l'utilisent jamais.

**Essayé et écarté** : sauter la recherche d'auto-allumage dans les conduits où rien n'est chaud et inflammable. Aucun
gain mesurable.

**Ce qui reste.** Le V24 à 48 kHz est encore juste sous le temps réel (×0,88, ×0,93 avec les deux cadences). Son coût
est celui de six 4 cylindres : il ne contient pas de travail inutile connu.

## 36. Calculateur moteur : cartes et boucle lambda

Demande du 24/12/2026 : cartes d'injection et d'allumage, avec une correction par sonde lambda.

### 36.1 C1 — calculateur, sonde, correction, apprentissage (réalisé)

- **Module `sim-core/src/ecu/`** : `map.rs` (carte bilinéaire, constante hors des axes), `sensor.rs` (capteurs et leur
  place), `mod.rs` (calcul, boucles). Désactivé par défaut : commande idéale d'avant, **résultats identiques au bit
  près** à la version précédente sur les dix préréglages (état complet du gaz après 9000 pas).
- **Le calculateur ne connaît que ses capteurs** : régime, pression et température d'admission, papillon, λ. Masse
  d'essence par cylindre et par cycle :
  `VE(N, charge) · p V_d / (R_air T) / (λ_cible AFR_st) · (1 + appris) · (1 + correction)`.
  VE est le remplissage rapporté au collecteur. Axe de charge : pression ou papillon.
- **Capteurs d'admission** : volume le plus proche des soupapes derrière le papillon (plénum), sinon milieu des
  conduits d'admission ; moyenne sur un intervalle d'allumage.
- **Sonde** : une par ligne d'échappement, dans le premier conduit que tout le gaz traverse, derrière la turbine s'il y
  en a une ; `sensor_pipes` impose un autre conduit. La place est trouvée dans le graphe des liaisons.
  - λ est exact d'après la composition de la cellule, brûlée ou non. Le trajet du gaz vient du calcul 1D.
  - Réponse propre du premier ordre, 60 ms, et 15 s de chauffe à froid [SE] : aucune fiche technique vérifiée.
  - Large bande, ou étroite : courbe de tension en marche autour de λ = 1 [S], dont la boucle n'utilise que le signe.
  - Limites : une sonde réelle lit un peu pauvre après un raté [S]. En deux-temps, l'air de balayage la fausse aussi,
    et cela apparaît tout seul.
- **Correction** : proportionnelle-intégrale, une par sonde, bornée à ±25 %. Constante d'intégration : trois fois le
  retard estimé (deux cycles, volume jusqu'à la sonde, réponse). Suspendue, correction gardée : sonde froide,
  lancement, coupure en décélération, étincelle coupée, ratés, puis le temps que ce gaz passe la sonde.
- **Apprentissage** : à régime et charge stables, la correction passe dans la carte apprise (nœuds voisins, au prorata),
  à essence constante. La carte de remplissage n'est pas touchée.
- **Allumage** : avance lue une fois par cycle, 120° avant le PMH. Sans cela, un changement de carte au mauvais moment
  ferait sauter une étincelle. Sous `advance_start_speed`, avance au lancement.
- Moteurs sans injecteurs : seule la carte d'allumage agit. Diesel : rien.

**Validation** (`tests/ecu.rs`, 4 cylindres) :

| Essai | Résultat |
|---|---|
| Remplissage constant à 0,85 (faux de 8 à 10 %), 1500 à 6000 tr/min | λ admis à 0,3 % de la cible |
| Injecteur 10 % plus petit que déclaré, apprentissage | +22 % appris en tout, correction nulle, λ juste boucle coupée |
| Échelon de cible à 3000 tr/min | 85 ms jusqu'à la sonde, dont 26 ms de trajet |
| Sonde étroite | λ oscille de 0,998 à 1,002, moyenne 1,000 |
| Avance changée toutes les 14 ms | aucun cycle perdu |

Coût : 0,033 µs par pas, moins de 0,3 % d'un pas du 4 cylindres.

### 36.2 C2 — espace Calculateur (réalisé)

- **Éditeur** (`ecu_pane.rs`), onglets Remplissage, λ cible, Avance et Appris (lecture seule) : point de
  fonctionnement en direct et sa trace, placés entre les centres des cases.
  - Sélection à la souris ou aux flèches (Maj pour étendre), nombre tapé puis Entrée, + et −, interpolation depuis
    les coins, lissage, annuler et rétablir. Double clic sur un en-tête : changer l'axe ; clic droit : ajouter ou
    retirer. Les cartes sont alors rééchantillonnées. Vue en relief.
  - Tant que la carte a le clavier, les touches ne pilotent pas le moteur (testé).
- **Sonde lambda** : λ, cible, correction et appris sur 30 s. **Calculateur** : interrupteurs, type de sonde, état de
  la boucle avec la raison d'une attente, temps d'injection et part du cycle, « Intégrer à la carte ». Alertes :
  correction en butée, injecteurs trop petits.
- Une modification part au moteur sans le reconstruire (`ModelCommand::Ecu`). La carte apprise vit dans le moteur ;
  elle est reprise lors d'une reconstruction.
- **Colonnes de régime** : tous les 500 tr/min par défaut, de 500 tr/min au premier multiple qui couvre le limiteur
  (64 au plus). Pas réglable (« Pas de régime », `ecu.speed_step_rpm`) ; les cartes sont alors interpolées. Quand le
  limiteur monte, ou à l'ouverture d'un fichier dont les cartes s'arrêtent avant lui, des colonnes sont ajoutées au
  bout, sans changer les surfaces ; quand il redescend, celles qui ne font que répéter la dernière valeur sont retirées
  (`EcuConfig::fit_speeds`). Une carte plus large que la place garde des cases lisibles et défile.
- **Lignes de charge** : une ligne tous les 5 % de la pleine charge (papillon : ouverture ; pression : 5 % de la pression
  maximale), la plus basse à 20 kPa ou au ralenti. Pas réglable (« Pas de charge », `ecu.load_step_percent`), comme le
  pas de régime. Un calage dure à peu près deux fois plus qu'avec 9 à 12 lignes.
- Changer d'axe de charge repart d'une carte estimée : pression et papillon ne se déduisent pas l'un de l'autre.

### 36.3 C3 — calage automatique, injecteurs, fichiers (réalisé)

- **Calage** (`ecu/calibrate.rs`, tâche `app/src/calibration.rs`, exemple `ecu_calibrate`) : une copie du moteur, chaude
  et sans dispersion cyclique, est tenue à chaque régime des cartes. Un fil par régime, sur tous les cœurs sauf un.
  - Remplissage : chaque charge est cherchée au papillon par encadrement (4 essais au plus, à 3 % près). La valeur
    mesurée remplit la carte, puis la mesure est refaite : le mélange est alors celui visé, quelle que soit la carte de
    départ. Valeurs linéaires entre les points mesurés.
  - Avance : montée par pas de 4° depuis l'optimum de la charge du dessus, puis parabole aux moindres carrés autour du
    sommet. Est retenue la plus petite avance à 0,2 % du meilleur couple [S]. La limite de cliquetis est cherchée à 1°
    près, puis une marge est retirée (2° par défaut). Sous le régime de lancement, l'avance de la première colonne calée.
  - Chaque essai est la moyenne de 2 cycles une fois stable, de 16 s'il ne se stabilise pas : à faible charge, un deux
    temps alterne cycles forts et faibles.
  - **Moteur éteint** : un deux temps qui s'éteint (trop peu d'avance, papillon presque fermé) ne se rallume pas seul,
    car son pot n'est plus accordé. Chaque essai repart du dernier état qui tournait.
  - **Lissage** : chaque case garde la plage d'avance qui perd moins de 0,5 % de couple [S] sans cliquetis, d'après
    les essais faits. Chaque valeur se rapproche de ses voisines dans cette plage (`calibrate::finish`).
  - Une charge hors d'atteinte prend la valeur de la plus proche, et elle est comptée. Limiteur de régime levé.
  - Annuler garde les colonnes finies ; tout le calage est une seule étape d'annulation.
- **Lambda cible** (case « Cible λ ») : à chaque point mesuré, sept mélanges de 0,80 à 1,10, puis une parabole au sommet :
  le meilleur couple sans cliquetis [S] (si tous les mélanges cognent, le meilleur couple tout court). Un mélange riche refroidit la charge, d'où le choix du couple plutôt que de la
  consommation. Les cases prennent l'interpolation entre points, comme l'avance. Sous le régime de lancement, le λ de la première
  colonne calée. La courbe de couple est plate (±1 % entre λ 0,90 et 1,00) : la valeur retenue est peu précise, et la
  température d'échappement n'est pas prise en compte (un turbo réel tourne plus riche à pleine charge).
- **Axe de charge par défaut** : pression s'il y a un plénum, papillon sinon. Sans plénum, le conduit se remplit entre
  deux aspirations et sa pression moyenne ne dit plus ce que le cylindre prend : avec l'axe pression, un monocylindre
  calé tombait à λ = 0,80 entre deux charges.
- **Injecteurs** (`convert_to_injection`) : remplace le mélange préparé d'un moteur essence à conduits, deux-temps
  compris (injection avant l'admission du carter). Débit pour 80 % du cycle au limiteur, cylindres pleins [S], réglable
  (`fuel_system.injector_flow`). Refusé, avec la raison : diesel, carburateur, moteur sans conduits.
- **Fichiers** : cartes et réglages en TOML (la section `[ecu]` d'un préréglage), avec le nom du moteur et un
  avertissement s'il diffère ; carte affichée en CSV, point-virgule et virgule décimale acceptés.
- **Défaut corrigé au passage** : le solveur à deux zones échouait quand les gaz frais passaient exactement 1000 K, à la
  jonction des polynômes NASA, dont le saut de quelques 10⁻⁴ K ne contient pas de solution. La simulation s'arrêtait. La
  température est maintenant fixée à la jonction et celle des gaz brûlés déduite de l'énergie.

- **Simulation coupée** : balayage au banc, calage et étude de convergence mettent la simulation en pause, commandes du
  temps bloquées, et la rendent telle qu'elle était (`App::cut_simulation`). Pas de séquence au banc pendant un calcul,
  ni l'inverse.
- **Banc** : une vitesse par fil, sur tous les cœurs sauf un ; l'avance optimale est cherchée comme au calage, et agit
  aussi quand les cartes sont actives. L'avance affichée est celle de l'étincelle.
- **Montée en régime** (`dyno::run_up`) : un moteur qui ne tourne pas quand il est lancé à un régime (PMI sous 1,5 bar
  pédale au plancher [S]) y arrive depuis un régime plus bas où il tourne. Sur la 125 deux temps à 10 500 tr/min : 7,3 bar
  au lieu de 0,1.
- Arbres de turbo allégés 15 fois pendant le calage : même équilibre (1 % d'écart sur l'air à pleine charge, 0,02 % à
  charge partielle), en 45 cycles au lieu de 250.

**Validation**, boucle coupée après calage : λ à 2 % de la cible sur les points mesurés, à 5 % entre deux points sur des
cartes très grossières. Les deux 4 cylindres sont livrés avec leurs cartes calées, inactives : λ à 0,8 % de la cible et
pas de cliquetis aux cinq points essayés.

| Moteur (Ryzen 5 5600X, 10 fils) | Points | Durée | Cases hors d'atteinte | Limitées par le cliquetis |
|---|---|---|---|---|
| 4 cylindres | 256 | 2 min 8 s | 20 sur 108 | 48 |
| 4 cylindres turbo | 284 | 9 min 46 s | 41 sur 144 | 88 |

Refaits le 31/12/2026, tous les 500 tr/min, sur 6 fils et une machine occupée par ailleurs : 296 points en 2 min 30 s
(4 cylindres), 337 en 14 min 37 s (turbo).

## 37. Changer l'architecture : cylindres, carburant, alimentation

Demande du 25/12/2026. Trois choix dans la Configuration, appliqués à n'importe quel préréglage
(`engine/conversion.rs`, `engine/ducts/resize.rs`). Un changement impossible est refusé avec sa raison et ne modifie
rien. Le nom du moteur garde la trace du changement (« … → V6 · ethanol »).

### 37.1 Nombre et disposition des cylindres

- `engine.cylinders` (1 à 24, ou plus si le préréglage en a plus), `engine.arrangement` (en ligne, V, à plat) et
  `engine.bank_angle`. Allumages réguliers ; nombre impair : en ligne. Ordres usuels en ligne (1-3-4-2, 1-5-3-6-2-4…),
  ordre des numéros sur deux rangées comme dans les préréglages V8 et V12.
- **Conduits** : chaque cylindre reçoit une copie des conduits propres à un cylindre (`DuctSystem::ownership`).
  Les cylindres d'une même branche d'échappement restent régulièrement espacés dans l'ordre d'allumage : 1-4 et 2-3
  sur un 4 cylindres, 1-2-3 et 4-5-6 sur un 6 en ligne. Une branche qui ne sert plus aucun cylindre est retirée.
- **Monocylindre quatre temps** : ses conduits sont coupés en une partie propre et une partie commune, reliées par un
  plénum (1,5 fois la cylindrée) et un collecteur (0,0375 L par cylindre) [S]. **Deux temps** : tout est copié, chaque
  cylindre garde son pot accordé.
- **Parties communes** [S] : sections en proportion du nombre de cylindres qui débitent en même temps,
  `max(1, n · durée d'ouverture / cycle)` ; plénum et boîte à air en proportion du nombre de cylindres ; turbo semblable
  à vitesse périphérique égale (diamètres en `s`, inertie en `s⁵`). Volant en proportion ; couple de démarreur jamais
  réduit.
- Refusé : turbo dont les cylindres disparaissent, plusieurs carburateurs.

### 37.2 Carburants

Essence (iso-octane), éthanol, méthanol, propane (GPL, injecté liquide) et gazole (n-dodécane). Données : NIST
WebBook (enthalpies, chaleurs massiques, ajustées à 0,25 % près) et fiches ICSC (limites, densité).

- **Vitesse de flamme** : Metghalchi et Keck pour l'essence, le méthanol et le propane ; corrélation de Hinton, Stone,
  Cracknell et Olm (Oxford) pour l'éthanol. Dilution de Rhodes et Keck pour tous [S]. À 650 K et 15 bar, l'éthanol sort
  11 % plus lent que l'essence : les deux corrélations n'ont pas le même exposant de pression.
- **Vaporisation des alcools** : tout prendre à l'air le refroidirait de 180 K avec le méthanol, ce que sa pression de
  vapeur interdit (PMI de 23 bar au premier essai, au lieu de 12). L'air ne se refroidit que jusqu'à la saturation du
  mélange stœchiométrique ; le reste de la chaleur vient des parois chaudes, sans leur être retiré [S]. Au
  carburateur, l'alcool passe le col liquide et s'évapore derrière le papillon.
- **Cliquetis** : indice d'octane du carburant dans la corrélation de Douaud et Eyzat, extrapolée au-delà de 100 [S].
  Les indices des alcools et du propane (109, 112, 110) varient selon les sources (§39.6). Auto-inflammation dans
  les conduits : loi de l'iso-octane pour tous [S].
- Injecteurs et gicleurs redimensionnés à richesse égale.
- **Gazole** : le moteur devient un diesel aux proportions du préréglage (rapport 18, culasse plate, bol, injection à
  800 bar). Le papillon reste grand ouvert, la pédale règle la quantité. Retour : rapport 10,5, toit à 18°, bougie,
  injection indirecte, papillon remis s'il n'y en avait pas. Refusé sur un deux temps.

### 37.3 Alimentation

- Mélange préparé, injection indirecte (dimensionnement du §36.3), injection directe (100 bar, début à 420°, cylindre
  plein en un demi-tour au limiteur [S]), carburateur.
- **Carburateurs** : un devant chaque papillon (§40.3), deux cônes et un venturi pour 100 m/s au limiteur [S], selon les
  cylindres qu'il alimente. Les gicleurs sont réglés sur trois essais courts au plus, papillon ouvert à mi-régime, chacun
  sur l'air et le carburant de ses cylindres : la dépression au col, quelques centaines de pascals, dépend trop des
  pulsations et du maillage pour une formule. Le changement prend environ une seconde. La richesse dérive aux autres
  régimes, comme sur le préréglage à carburateur (1,14 à 3000 tr/min et 1,29 à 4000).
- Refusé : carburateur avec un turbo ; injection directe sur un deux temps, car la quantité suivrait l'air aspiré, dont
  une bonne part repart au balayage.

### 37.4 Interface

- `ParamSpec::choices` : réglage à valeurs nommées, en liste ; sur une planche, un clic passe au choix suivant accepté.
- Planche « Architecture » : vue de face, vue de dessus avec les cylindres qui s'allument, ordre d'allumage.
- Planche « Calculateur » : boîtier ouvert avec sa carte, les cartes de remplissage et d'avance du moteur dans la
  mémoire, connecteur, capteurs à gauche, injecteur et bobine à droite. Les signaux circulent si les cartes sont actives.

### 37.5 Validation (`tests/conversion.rs`)

Neuf préréglages de 1 à 16 cylindres : réseau complet, allumages réguliers. 4 → 8 → 6 → 4 cylindres redonne les
conduits de départ. Pleine charge à 3000 tr/min :

| Moteur | Richesse | PMI (bar) |
|---|---|---|
| 4 cylindres essence (départ) | 1,00 | 13,0 |
| Le même en 1, 3 et 6 cylindres | 1,00 à 1,01 | 12,1 / 12,8 / 13,6 |
| Monocylindre passé à 4 cylindres | 1,00 | 13,0 (mono : 12,7) |
| Éthanol / méthanol / propane | 1,00 | 12,0 / 12,1 / 12,8 |
| Gazole | 0,68 | 9,7 |
| Injection directe essence | 1,00 | 13,2 |
| Carburateur, essence / éthanol, à 3400 tr/min | 0,95 / 0,97 | 13,1 / 12,4 |

### 37.6 Calage du vilebrequin et séquence d'allumage

Demande du 25/12/2026 (`engine/firing.rs`). L'angle d'allumage de chaque cylindre après le premier porte les deux :
modulo 360°, c'est le calage du maneton ; le tour choisi donne la séquence.

- **Vilebrequin** (`engine.crank`) : bicylindre en ligne 360°, 180° ou 270° ; trois cylindres 120° ou en T ; quatre en
  ligne plan ou croisé (1-3-2-4, tous les 270-180-90-180°) ; V à allumages réguliers ou à manetons communs ; V8 à 90°
  croisé ; à plat : réguliers, manetons communs ou boxer. Sinon « personnalisé ».
- **Calage** (`crank.k`, 0 à 360°) : retard du maneton sur celui du cylindre 1, angle des rangées déduit. Le cylindre
  s'allume au tour le plus proche de l'actuel. **Allumage** (`firing.k`) : l'angle lui-même.
- **Ordre d'allumage** : texte « 1-3-4-2 », à intervalles inchangés.
- Avec des manetons communs, les intervalles suivent l'angle du V : 450-270° à 90°, 405-315° à 45°.
- Changer le nombre de cylindres remet des allumages réguliers. Les collecteurs gardent leur groupement quand
  l'ordre change. Vilebrequin rigide, sans équilibrage ni vibration de torsion [S].
- Le V8 livré a un vilebrequin croisé (1-2-7-5-6-3-4-8), image miroir de 1-8-4-3-6-5-7-2 : ici, le vilebrequin passe de
  la rangée impaire à la rangée paire. Chaque rangée s'allume à intervalles inégaux, d'où le grondement grave. Le plan
  reste au choix sous « réguliers » : ses deux rangées alternent, et leurs graves s'annulent à égale distance des deux
  sorties. À la place du pilote, vers 4500 tr/min pleins gaz, la bande 60-120 Hz passe de 75 dB (plan) à 107 dB (croisé).
- Planche « Architecture » : manetons vus de face et repères d'allumage, tous à glisser.

### 37.7 Nouveau moteur (bibliothèque, « Nouveau moteur… »)

L'utilisateur choisit le cycle (essence 4 temps, diesel, 2 temps), le nombre de cylindres, la disposition,
l'alésage, la course, le refroidissement et le turbo ; le moteur est enregistré dans « Mes moteurs » et démarré
(`engine::create`). Il n'est pas calculé à partir de rien : un moteur livré de même type (de même architecture
s'il y en a un) est mis aux cotes demandées, puis reçoit ses cylindres.

Mise à l'échelle par similitude à vitesse moyenne de piston constante **[S]** : sections et soupapes suivent
l'alésage, longueurs des conduits (bornées à ×0,6…×1,6) et régimes la course, volumes, masses et inerties la
cylindrée. Un toit de chambre trop haut pour une course courte est aplati ; un ou deux cylindres de plus de 0,6 L
reçoivent un décompresseur. `tests/create.rs` vérifie que des moteurs de tous types se construisent,
s'enregistrent et démarrent ; leurs performances ne sont pas validées.

## 38. Swirl, tumble et turbulence de la charge

Module `cylinder/charge_motion.rs`, zéro dimension, réglable par `charge_motion.*` (groupe Géométrie). Il remplace
par défaut la corrélation algébrique du §5.2, qui reste disponible (`model = "algebraic"`). Une CFD 3D du cylindre
fera l'objet d'un modèle à part, plus tard.

### 38.1 Modèle

Jets d'admission et d'injection → swirl, tumble et turbulence → chaleur. Quatre grandeurs par kilogramme de charge (swirl,
tumble, énergie turbulente k, dissipation ε), avancées à chaque pas après les bilans du cylindre.

- **Jet** : vitesse du débit dans la section efficace des soupapes, au plus sonique. Son énergie cinétique va d'abord aux deux
  tourbillons ; 18 % du reste devient de la turbulence (C_in), le surplus se perd dans le cisaillement du jet.
- **Swirl** : rotation en bloc, moment cinétique conservé à la compression, accélération dans le bol, frottement
  de plaque plane turbulente (0,074 Re^−0,2, Schlichting).
- **Tumble** : une cellule de Taylor-Green B × H, H = V/(πB²/4) **[S]** (forme des modèles 0D de la lignée de Fogla
  et al. 2017). Circulation conservée (Kelvin), donc accélération à la compression ; décroissance exacte de la cellule
  sous une viscosité turbulente : dE/dt = −2π² ν_t (1/B² + 1/H²) E. L'effondrement près du PMH vient du 1/H², sans
  fonction de décroissance ajustée. Les intégrales sont vérifiées numériquement.
- **k et ε** : modèle k–ε d'un gaz homogène, termes et constantes de Fogla et al. 2017 (SAE 2017-01-0542), relevés dans la
  thèse de M. Guarnieri (Politecnico di Torino, 2018, §3.2). Production par les jets et par le cisaillement des
  tourbillons, amplification par la compression (k : 2/3 d ln ρ/dt ; ε : 2 d ln ρ/dt), dissipation −1,92 ε²/k. Échelle
  injectée L_g = 0,19 min(H, B/2), H comptant la profondeur du bol ; ν_t = 0,09 k²/ε ; l_T = u′³/ε. Plancher
  u′ ≥ 0,2 S̄_p **[S]** (premier cycle après un démarrage).
- La source garde une part 1 − α_in des jets dans un mouvement moyen, sans donner α_in. Ici α_in = 1 **[identifié]** sur les
  courbes de CFD de deux moteurs de la même thèse (fig. 5.3, 5.4 et 5.31), test `turbulence_follows_the_published_cfd`.
- Ce modèle remplace la cascade K → k de Poulos et Heywood : elle gardait u′ ≈ 1,2 S̄_p à 50° avant le PMH, pour 0,3 à 0,6
  mesuré, donc une flamme trop rapide dès l'étincelle.
- **Gaz imbrûlés** pendant la combustion : u′ (ρ_u/ρ̄)^⅓ (distorsion rapide).
- **Conduits** : coefficients de banc de soufflage C = 2T/(ṁ v B) à L/D = 0,25, proportionnels à L/D en dessous
  **[S]** (tumble faible à petite levée : El-Adawy et al. 2017). La quantité de mouvement du tumble passe à côté de
  l'axe selon la position de chaque soupape : une soupape d'admission fermée crée du swirl **[SE]**.
- **Injection directe** : jet à √(2Δp/ρ_liq), même part de 18 % que les jets d'admission **[S]**, sans swirl ni tumble. Échelle
  de sa turbulence : 0,19 ∛V, la longueur de la loi de mélange du diesel (§31.2).
- **Deux temps** : les jets de transfert font rouler la charge comme des conduits à tumble (boucle) **[S]**.
- **Parois** : terme de swirl de Woschni, C₁ + 0,417 (échange) ou 0,308 (soupapes fermées) v_s/S̄_p, v_s = Bω_s/2
  (Heywood §12.4.3, vérifié).

Non représentés **[S]** : production par la chasse (squish), déplacement de la flamme par l'écoulement, énergie
prise au gaz pour accélérer les tourbillons (de l'ordre de 10 J/kg).

### 38.2 Valeurs

- Tumble 0,15 (essence et deux temps), swirl 0,12 (diesel) **[S]** : choisis pour un rapport de tumble de 1 à 1,5 et
  un rapport de swirl voisin de 2 à la fermeture. À remplacer par les mesures du conduit réel.
- **Vitesse d'entraînement de la flamme** : le facteur calibré 1,95 u′ a été remplacé par une loi publiée, qui dépend
  aussi du mélange (§39.3).

### 38.3 Conséquences

- Les cartes livrées des deux 4 cylindres ont été recalées (`ecu_calibrate`) : à charge partielle, leur avance réglée
  au degré près faisait cliqueter le moteur avec la nouvelle turbulence. Le cliquetis à pleine charge, sans
  calculateur, est le même qu'avant.
- L'étude de convergence coupe la dispersion cycle à cycle : elle comparait des cycles tirés au hasard, dont l'écart
  cachait l'erreur de maillage. Sans elle, la PMI du monocylindre tient à 0,2 % de ×1 à ×4 en fréquence.
- **Deux défauts anciens des conduits corrigés**, qui faisaient diverger la simulation dans des cas rares que le nouveau
  modèle atteint plus souvent. Sans effet en marche normale (PMI et durées identiques).
  - Retour de flamme : le mélange restant du conduit explose à 2500 K contre le papillon ouvert ; le débit tenu pendant
    le pas vidait la maille d'extrémité (un retour sur dix environ). `limit_exchange` le borne à un quart de la maille,
    comme aux soupapes, des deux côtés à la fois (conservation exacte) : papillon, orifices, clapets. 256 essais,
    88 retours, aucune divergence.
  - Bouffée d'échappement à Mach 1,2 et plus à la sortie de la culasse : à débit constant, d(ṁu + pA)/dp = A(1 − M²)
    est négatif, donc la contre-pression du collecteur accélérait la dernière maille jusqu'à épuiser son énergie.
    `supersonic_outflow` garde au moins la poussée du gaz qui arrive (jonctions et volumes).
- Vue : Analyse, onglet « Swirl et tumble » (rapports et u′ sur le cycle) ; particules de la vue 3D (§34.18). Réglages : Configuration, Géométrie.

### 38.4 Résultats de la première version (`tests/charge_motion.rs`, exemple `charge_motion`)

Cascade K → k d'origine ; le modèle k–ε du §38.1 l'a remplacée depuis.

Valeurs d'avant le §39. Depuis, l'échelle de turbulence doublée donne u′(PMH) ≈ 0,64 S̄_p, et le tumble se dissipe plus
tôt : de 0 à 0,4, u′ gagne 17 % à 30° avant le PMH, 7 % au PMH, et la combustion raccourcit de 7 %. L'effet du tumble est
donc sous-estimé (jusqu'au double de turbulence à 30° avant le PMH dans certaines mesures) : la viscosité turbulente du
modèle k–ε détruit trop vite les tourbillons bien organisés.

| Moteur, pleine charge | tr/min | PMI corrélation → cascade (bar) | 10–90 % (°) | u′(PMH)/S̄_p |
|---|---|---|---|---|
| 4 cylindres | 1500 | 13,90 → 13,84 | 26,3 → 27,0 | 0,51 |
| 4 cylindres | 3000 | 12,96 → 13,03 | 32,6 → 31,5 (calage) | 0,53 |
| V8 | 3000 | 13,17 → 13,19 | 29,6 → 29,6 | 0,52 |
| 125 deux temps | 12000 | 8,26 → 8,28 | 25,5 → 25,5 | 0,52 |
| Diesel | 3000 | 8,71 → 8,49 | 6,2 → 6,0 | 0,57 |

- Sans tumble, u′(PMH) = 0,49 S̄_p, non calé. Repères : au plus la moitié de S̄_p en chambre plate (Hayder, Varna et
  Bracco 1985), 0,3 à 0,5 mesuré (cités par Hansen 1991).
- Tumble 0 → 0,4 (monocylindre) : u′(PMH) +19 %, durée 37° → 29°. Des mesures PIV donnent jusqu'au double de
  turbulence avec tumble : l'effet est donc plutôt sous-estimé.
- Une soupape d'admission fermée : rapport de swirl 0,1 → 1,9.
- Injection directe à 200 bar : à l'admission, effet oublié à l'allumage ; à 100° av. PMH, u′ +55 % à 20° av. PMH.
- Diesel : swirl 2,3 à la fermeture, 4,5 dans le bol au PMH ; u′ maximal après PMH doublé de 200 à 800 bar.

## 39. Comparaison avec des moteurs réels, dissociation, coefficients vérifiés

### 39.1 Quatre moteurs mesurés

Essais au banc de l'EPA (États-Unis), publics : couple, carburant, air, pressions, températures, avance ou injection, calage
des cames. Données, sources et origine de chaque valeur : dossier `validation/`.

| Moteur | Architecture | Points | Rôle |
|---|---|---|---|
| Mazda SKYACTIV-G 2.0, 2014 | 4 cylindres, 13:1, injection directe | 106 | référence : quelques valeurs identifiées dessus |
| Chevrolet 4.3 LV3, 2014 | V6 à 90°, 2 soupapes, 11:1, injection directe | 80 | autre architecture, d'abord comparée en aveugle |
| Honda 1.5 L15B7, 2016 | 4 cylindres turbo, 10,6:1 | 140 | fortes charges, cliquetis |
| BMW 3.0 N57TU, 2015 | 6 cylindres diesel turbo, 16,5:1 | 201 | combustion diesel, avec et sans gaz recyclés |

- **Méthode** (`examples/validation.rs`, option `engine=`) : régime, avance, richesse, calage des cames, air de la cellule et
  température du collecteur sont ceux de la mesure ; le papillon est réglé à chaque cycle pour la pression mesurée au
  collecteur. Débit d'air, couple, consommation et température d'échappement sont des résultats.
- **Moteurs turbo** : le turbocompresseur n'est pas simulé. Les pressions mesurées au collecteur et derrière la turbine sont
  imposées aux extrémités du circuit (`pressure`, `temperature`, `burned_fraction` d'un lien `open`), et une restriction réglée
  sur la pression mesurée devant la turbine en tient lieu.
- **Air de référence** : carburant × richesse mesurée. Le débitmètre des essais lit 3 à 11 % de moins sous 5 g/s ; l'outil
  affiche les deux. Diesel : débitmètre.
- **Température d'échappement** : le thermocouple simulé reçoit la convection du gaz (Churchill et Bernstein) et rayonne vers la
  paroi du conduit. Il lit quelques dizaines de degrés de moins que le gaz.

**Mazda** (écart moyen / écart quadratique) :

| | Débit d'air | PME | CSE | T échappement |
|---|---|---|---|---|
| *Tous, avant* | +0,4 / 7,7 % | −3,9 / 14,6 % | +6,5 / 12,9 % | +117 / 131 K |
| *PME sous 3 bar, avant* | −2,7 / 11,3 % | −18 / 26 % | +19 / 26 % | +158 K |
| *3 à 5 bar, avant* | −0,9 / 7,2 % | −9,2 / 13,6 % | +9,5 / 11,1 % | +100 K |
| *5 bar et plus, avant* | +2,0 / 6,3 % | +2,8 / 8,5 % | +1,1 / 2,8 % | +109 K |
| Tous (106) | −1,1 / 5,2 % | −1,4 / 8,5 % | +0,7 / 5,1 % | −68 / 82 K |
| PME sous 3 bar (21) | −4,1 / 6,2 % | −5,8 / 12,0 % | +2,7 / 8,6 % | −75 / 99 K |
| 3 à 5 bar (23) | −3,4 / 5,5 % | −3,9 / 8,6 % | +0,8 / 4,6 % | −73 / 86 K |
| 5 bar et plus (62) | +0,8 / 4,7 % | +1,0 / 6,9 % | −0,0 / 3,4 % | −64 / 73 K |

**V6 Chevrolet**. Première comparaison en aveugle, modèle encore incomplet (27 points) : air −2,6 / 9,6 %, PME −2,0 / 15,8 %,
CSE +0,9 / 11,2 %, dont 16,8 % sous 3 bar. Modèle final, moteur toujours en aveugle, puis avec le calage de l'arbre à cames
identifié sur cinq points (4° d'avance de plus) :

| | Débit d'air | PME | CSE | T échappement |
|---|---|---|---|---|
| *Tous, en aveugle* | −3,3 / 10,7 % | −3,5 / 21,5 % | — | +60 / 72 K |
| *PME sous 3 bar, en aveugle* | −16,0 / 18,1 % | −26,1 / 36,9 % | — | |
| *5 bar et plus, en aveugle* | +4,3 / 6,4 % | +7,8 / 12,7 % | −2,7 / 6,5 % | |
| Tous (80) | +3,4 / 9,4 % | +6,8 / 19,6 % | −0,2 / 20,0 % | +66 / 78 K |
| PME sous 3 bar (20) | −4,7 / 10,7 % | −5,0 / 26,0 % | +9,4 / 37,6 % | +39 / 44 K |
| 3 à 5 bar (24) | +5,1 / 9,3 % | +10,9 / 19,5 % | −4,0 / 9,5 % | +72 / 77 K |
| 5 bar et plus (36) | +6,8 / 8,6 % | +10,7 / 15,0 % | −3,0 / 6,5 % | +78 / 92 K |

**Honda turbo** :

| | Débit d'air | PME | CSE | T échappement |
|---|---|---|---|---|
| Tous (140) | +4,3 / 14,8 % | +2,2 / 18,2 % | +2,7 / 5,5 % | +52 / 64 K |
| PME sous 3 bar (20) | +1,3 / 9,2 % | +1,2 / 13,3 % | +0,6 / 4,7 % | +63 / 70 K |
| 3 à 5 bar (19) | +0,5 / 12,3 % | −2,2 / 17,3 % | +3,6 / 7,4 % | +46 / 62 K |
| 5 bar et plus (101) | +5,7 / 16,0 % | +3,3 / 19,2 % | +3,0 / 5,3 % | +50 / 64 K |

**BMW diesel**. Avec des gaz recyclés, l'air frais est imposé (§39.8) : les écarts de débit d'air ne portent que sur les points
sans recyclage.

| | Débit d'air | PME | CSE | T échappement |
|---|---|---|---|---|
| Sans gaz recyclés (55) | −4,6 / 8,7 % | −8,1 / 11,6 % | +6,6 / 10,5 % | +4 / 26 K |
| Avec gaz recyclés (146) | imposé | −1,6 / 6,3 % | +1,3 / 5,4 % | −0 / 17 K |
| Tous (201) | −4,6 / 8,7 % | −3,4 / 8,1 % | +2,7 / 7,2 % | +1 / 20 K |
| PME sous 3 bar (15) | +0,3 / 0,3 % | −3,9 / 12,6 % | +3,8 / 13,3 % | −8 / 17 K |
| 3 à 5 bar (21) | −0,4 / 0,4 % | +1,1 / 8,2 % | −0,6 / 7,2 % | −3 / 19 K |
| 5 bar et plus (165) | −4,8 / 8,8 % | −3,9 / 7,6 % | +3,0 / 6,3 % | +2 / 20 K |

**Ce que montre la comparaison**

- **Faible charge** : l'ancienne explication (pertes aux parois) était fausse. Quatre causes : la dilution ralentissait trop la
  flamme (§39.3), la turbulence restait trop forte loin du PMH (§38.1), les conduits de culasse échangeaient trop peu (§39.7),
  et l'outil laissait dériver la pression du collecteur jusqu'à 3 kPa.
- **Bas régime** (1000 tr/min et moins) : les deux moteurs atmosphériques consomment 8 % (Mazda, sous 3 bar) et 10 % (V6) de
  moins que la mesure. Il manque des pertes ; ni Bargende, ni Woschni, ni Hohenberg ne les donnent à la fois à bas et à haut
  régime.
- **Haut régime à faible charge** : l'écart s'inverse. Sous 3 bar, consommation 8 à 16 % trop forte au-dessus de 2500 tr/min sur le
  Mazda, 20 à 30 % au-dessus de 4000 tr/min sur le BMW : la loi de frottement, commune à toutes les charges, y pèse le plus.
- **Honda** : le débit d'air dépend des ondes dans des conduits dont les cotes ne sont pas publiées. Il est 9 à 14 % trop faible
  jusqu'à 1250 tr/min et en moyenne 25 % trop fort entre 3300 et 4300 tr/min (37 % au plus). L'essai juge donc surtout la consommation,
  qui ne dépend pas de l'air.
- **BMW à 1000 tr/min au-dessus de 12 bar** : trois points presque sans excès d'air (λ 0,95). Le débit d'air calculé est 30 % trop
  faible, le mélange devient trop riche et le résultat n'a plus de sens.
- **V6 à 4000 tr/min** sous 3 bar : il manque encore 24 % d'air, et le couple calculé y est presque nul ; un écart relatif de
  consommation n'y a plus de sens.
- À titre de comparaison, l'EPA obtient 1 à 5 % à pleine charge avec son modèle GT-Power du Mazda (SAE 2016-01-0565).

`tests/validation.rs` surveille quelques points de chaque moteur.

### 39.2 Soupapes et cames

La première comparaison donnait 80 % d'air en trop à charge partielle et un remplissage qui s'effondrait à haut régime.
Deux causes :

- **Loi de levée** : l'ancienne était trop creuse (levée moyenne trop faible). La nouvelle suit les règles de Blair,
  McCartan et Hermann (« The Right Lift », Race Engine Technology 009, 2005) : accélération courte et forte, décélération
  longue limitée par le ressort, levée moyenne égale à 0,54 fois la levée maximale. C² partout.
- **Coefficients de débit** : l'ancienne table était 2 à 3 fois trop faible à petite levée et 18 % trop forte à pleine
  levée. La nouvelle est un coefficient C_F(L/D) rapporté à la section du siège, relevé sur les courbes d'essai de
  Ferguson et Kirkpatrick (fig. 5.13).

`valves.timing_lift` donne la levée à laquelle les angles du préréglage sont définis (fiches techniques : souvent 1 mm) ;
la came complète en est déduite. Conséquence : la carte de remplissage du 2.0 atmosphérique livré donnait 52 % à
7000 tr/min, elle donne 96 %, avec un maximum de 111 % à 5000 tr/min. Le décompresseur du monocylindre est passé de 0,8 à 0,3 mm de levée : avec le
bon débit à petite levée, il vidait le cylindre.

**Rampe de levée** : elle sert à rattraper le jeu et la souplesse de la distribution ; la soupape ne décolle qu'à sa fin. Avec un jeu
mécanique, `lash` vaut donc à peu près `ramp_height`. Une rampe qui soulève la soupape pendant 15° coûte 17 % d'air au
Honda à 1000 tr/min. Avec des poussoirs hydrauliques (Mazda, V6, BMW), la soupape suit la rampe : jeu nul.

### 39.3 Flamme et gaz brûlés

- **Échelle de turbulence** l_T = 0,2 min(H, B/2), au lieu de 0,1 H : mesures à deux points de Fraser, Felton et Bracco
  (1986, SAE 860021).
- **Vitesse de flamme turbulente** de Zimont et Lipatnikov : U_t = A u′^¾ S_L^½ a^−¼ l_t^¼, au lieu de 1,95 u′
  **[calibré]**. Elle dépend du mélange : à faible charge et avec beaucoup de gaz résiduels, la flamme ralentit. Publiés :
  A = 0,52 en bombe, 0,6 à 0,7 en injection directe, 0,84 en injection indirecte (Schulz, thèse ETH 17477, 2007).
  A = 0,84 **[identifié]** sur douze points du Mazda.
- **Départ de la flamme** : juste après l'étincelle, le noyau est trop petit pour que toute la turbulence le plisse. Facteur
  [1 − (1 − e^−s)/s]^½, s = t/τ_L, τ_L = 0,09 · 2,25/Pr_t · l_T/u′ (Lipatnikov et Chomiak ; thèse de C. Huang, Chalmers, éq. 4.22
  à 4.24). Pr_t = 0,3 **[identifié]**, publié entre 0,3 et 1.
- **Effet des gaz brûlés** (`ignition.dilution_law`), relevé dans Smith et al. 2019 (éq. 21 à 24) :

  | Loi | Vitesse restante avec f de gaz brûlés | f = 25 % |
  |---|---|---|
  | Bhattacharya et al. 2015, essence (défaut) | 1 − 1,68 f^0,84 | 0,48 |
  | Metghalchi et Keck 1982 | 1 − 2,1 f | 0,48 |
  | Smith et al. 2019, déduite d'un moteur | 1 − 0,835 f^0,687 | 0,68 |
  | Rhodes et Keck 1985 (ancien défaut, gardé dans les conduits) | 1 − 2,06 x^0,773 | 0,29 |

  Rhodes et Keck ont mesuré près de 1 bar et à froid ; aux conditions du cylindre, leur loi éteint presque la flamme.
- **Dissociation** (`thermo/equilibrium.rs`) : gaz brûlés à l'équilibre de dix espèces (CO₂, H₂O, N₂, O₂, CO, H₂, OH, O, H,
  NO ; méthode d'Olikara et Borman, polynômes de GRI-Mech 3.0), en table (φ, ln p, T) calculée par carburant et mise en
  mémoire. Sous 1740 K la composition est figée. Flamme moins chaude, pression maximale plus basse d'environ 10 %.
  L'énergie chimique qui reste dans les gaz figés est comptée (`chemical_loss`) : les bilans restent exacts. Moteurs
  à allumage commandé seulement.
- **Carburant imbrûlé** : 1,75 % n'est pas atteint par la flamme (interstices, film d'huile ; 1,5 à 2 % moteur chaud,
  SAE 932708).
- **Essence** : sixième carburant (C₈,₂₆H₁₅,₅), vitesse de flamme propre (Rhodes et Keck 1985). Le pouvoir calorifique et
  le rapport H/C se règlent (`mixture.lower_heating_value`, `mixture.hydrogen_to_carbon`).

### 39.4 Frottement

L'essai sans combustion de l'EPA, moins le travail de pompage simulé, donne le frottement du moteur :

| tr/min | 1600 | 2000 | 2400 | 2800 | 3200 | 3600 | 4000 | 4400 |
|---|---|---|---|---|---|---|---|---|
| PMF (bar) | 0,44 | 0,53 | 0,56 | 0,57 | 0,68 | 0,75 | 0,95 | 1,03 |

Le résultat dépend peu du débit d'air supposé. Loi ajustée : 0,36 bar + 0,005 p_max + 0,0037 S̄_p² (écart maximal
0,05 bar). V6, 8 points sans combustion : 0,27 bar + 0,005 p_max + 0,0049 S̄_p². Honda, 11 points : 0,45 + 0,005 p_max +
0,0028 S̄_p². BMW, faute d'essai sans combustion : débit de carburant en fonction de la charge à chaque régime (droites de Willans), pompage
déduit : 0,25 + 0,005 p_max + 0,0083 S̄_p². Le jeu par défaut de Chen et Flynn donne environ le double à 4000 tr/min : il convient à un moteur des années
1980-1990 et reste le défaut des moteurs livrés.

### 39.5 Moteurs livrés

Avances, cartes du calculateur et quelques réglages ont été refaits avec la nouvelle physique. Ces valeurs remplacent celles
des chapitres précédents (pleine charge, régime thermique établi).

| Moteur | tr/min | PME (bar) | CSE (g/kWh) | Rendement volumétrique |
|---|---|---|---|---|
| 4 cylindres | 1500 | 9,9 | 227 | 0,79 |
| | 2500 | 11,5 | 224 | 0,91 |
| | 3500 | 12,1 | 224 | 0,96 |
| | 4500 | 12,0 | 232 | 0,98 |
| | 5500 | 11,6 | 245 | 1,01 |
| | 6500 | 9,7 | 272 | 0,93 |
| 4 cylindres turbo | 2000 | 10,7 | 247 | 0,94 |
| | 4000 | 19,1 | 245 | 1,65 |
| Monocylindre à conduits | 5000 | 10,9 | 243 | 0,95 |
| V8 | 5000 | 10,9 | 246 | 0,96 |
| Diesel | 2000 | 8,4 | 216 | 0,93 |
| 125 deux temps | 11 500 | 4,6 | 755 | 0,99 |

- Avance fixe des moteurs à essence : 26° à partir de 4000 tr/min, 10° au lancement. La combustion est plus lente depuis §39.3 et
  §38.1. Cette valeur est à la limite du cliquetis : il apparaît en fin de combustion à pleine charge, plus tard et plus faible
  qu'avec l'ancien réglage ; 23° le supprime à 2500 et 4500 tr/min et coûte 1,5 % de couple. Turbo : 10°. Deux temps : 30°.
- Diesel : injection à 6° avant le PMH, limite de fumée λ = 1,45, quantité de pleine charge 26 mg.
- Turbo : ressort de la vanne de décharge 0,5 → 0,3 bar. Le turbo souffle davantage ; avec 0,5 bar, le compresseur
  pompait avant l'ouverture.
- Butée de ralenti : monocylindre à conduits 4 → 4,5 %, V12 6 → 8 %, V24 6 → 12 %. Le V12 retombait près du calage après le
  démarrage, le V24 calait ; tous tiennent maintenant un ralenti de 950 à 1400 tr/min. Le monocylindre à carburateur, lui, ne démarre
  toujours pas papillon fermé (mélange trop pauvre au démarreur, comme avant) : il faut ouvrir les gaz de 10 % environ.
- **Calage automatique du calculateur corrigé** (`ecu/calibrate.rs`) : les parois gardaient les températures de la pleine charge
  quand il passait aux charges plus faibles. Le remplissage calé était 7 à 12 % trop faible vers 0,4 bar à 5000 tr/min. Elles
  prennent maintenant la température de chaque point. Les cartes des deux 4 cylindres ont été refaites.
- Réglages ajoutés : dissociation (Carburant), constante de flamme, effet des gaz brûlés et carburant imbrûlé (Allumage), quatre
  termes de frottement (Inertie), loi des pertes aux parois (Thermique).

### 39.6 Coefficients vérifiés

| Coefficient | Résultat |
|---|---|
| Viscosité de l'eau glycolée à 50 % | **fausse, 2 fois trop faible** ; table refaite (Melinder 2010, CoolProp) |
| Conductivité de l'air | loi remplacée (Sutherland, White) ; écart inférieur à 1 % de 300 à 600 K |
| Eau liquide | juste à 1 % près (IAPWS) |
| Coefficients de débit des soupapes | **faux**, remplacés (§39.2) |
| Section du papillon | forme approchée remplacée par la projection exacte du disque et de l'axe |
| Metghalchi et Keck (iso-octane, méthanol, propane) | confirmés |
| Dilution de Rhodes et Keck, 1 − 2,06 x^0,77 | formule confirmée, mais mesurée près de 1 bar : remplacée (§39.3) |
| Woschni, termes de swirl 0,417 et 0,308 | confirmés |
| Poulos et Heywood, 0,3307 c_β | confirmé, puis remplacé par un modèle k–ε (§38.1) |
| Correction d'extrémité 0,6 r | confirmée (0,6133 sans bride, Levine et Schwinger 1948) |
| u′ au PMH | 0,45 à 0,6 S̄_p mesuré sans swirl (SAE 860023) ; le modèle donne 0,64 |
| Octane du méthanol | 112 (SAE 892038), au lieu de 109 ; l'essai normalisé ne convient pas aux alcools purs |
| Chen et Flynn | article d'origine introuvable ; les jeux publiés diffèrent, défaut dans la plage |

Encore sans source vérifiée : conductances de contact des sièges et des segments, coefficient de décharge du papillon (sans effet à pression de collecteur donnée), équation de
l'essence de Heywood (tableaux D.4 et 9.3, recoupée partiellement), et les valeurs de conception « typiques » (volumes,
masses, filtres), qui ne sont pas des constantes physiques.

### 39.7 Pertes aux parois : cylindre et conduits

- **Cylindre, soupapes fermées** (`heat.law`, `heat/bargende.rs`) : loi de Bargende par défaut en allumage commandé,
  h = 253,5 V^−0,073 p^0,78 T_m^−0,477 w^0,78 Δ, w = ½ (8k/3 + c²)^½ avec k du §38 et c la vitesse instantanée du piston. Face aux
  flux mesurés par Emmrich (thèse, Stuttgart, 2010, §7.4) en combustion homogène, elle se trompe de 3 % sur la chaleur
  totale, Hohenberg de 8 %, Woschni de 12 %. Woschni reste le défaut du diesel, et sert partout quand une soupape est ouverte.
- **Deux zones** : Woschni est écrit pour la température moyenne ; l'appliquer à chaque zone gonflait les pertes jusqu'à
  1,4 fois pendant la combustion. Il est maintenant divisé par ce facteur. Bargende le compte dans Δ.
- **Conduits** (`heat = "engine"`), lois mesurées sur moteur, relevées dans le code source d'OpenWAM :
  - admission : Nu = 0,0694 Re^0,75 (Depcik et Assanis, SAE 2002-01-0372) ;
  - conduit d'échappement de la culasse : Nu = 0,1 Re^0,8 Pr (μ/μ_paroi)^0,14 (Caton et Heywood, repris par Reyes) ;
  - tuyau d'échappement : Nu = 1,6 Re^0,4 (1 + 3 e^(−x/4D)) (Reyes, débit moyenné).

  L'ancienne loi (Dittus-Boelter, écoulement établi) donnait deux à quatre fois moins et des échappements 120 °C trop chauds.

### 39.8 Diesel

- **Mélange** : loi de Chmela et Orthaber (§31.2). Avec C = 2,5, la moitié du dégagement de chaleur tombe à 0,6° près sans gaz
  recyclés ; il est 1 à 7° trop tôt avec, car l'effet de la baisse d'oxygène sur le mélange n'est pas compté.
- **Une seule injection** simulée, au début mesuré de la principale : les injections pilotes ne sont pas publiées.
- **Pression maximale** 5 à 12 % au-dessus de la mesure à pleine charge. La mesure est elle-même trop basse : la PMI enregistrée
  est inférieure à la PME.
- **Gaz recyclés** : la vanne est mesurée, pas le débit. Leur part est déduite, point par point, de l'air mesuré et imposée à
  l'entrée. L'air n'est donc plus un résultat pour ces points ; la consommation et l'échappement le restent.
- **Angles de combustion** du diesel : ils étaient rapportés au carburant déjà injecté, ils le sont maintenant au total du cycle.

## 40. Réseau d'admission et d'échappement, édition sur la planche

Demande du 29/12/2026. Le réseau (`DuctSystem`) était déjà un graphe lu tel quel par la simulation : tubes et volumes,
réunis par des liaisons (bouche, bouchon, raccord, papillon, filtre, restriction, soupapes, compresseur, turbine, soupape
de décharge). Il est complété, sans second format.

### 40.1 Validation (`engine/ducts.rs`)

- `check_structure` : ce que le calcul exige (chaque extrémité de tube reliée une fois, soupapes de chaque cylindre).
- `check_circuit` : cotes positives, aucun volume ni élément à l'écart, de l'air à chaque admission, une sortie à chaque
  échappement. Chaque message nomme l'élément ou le cylindre et dit quoi faire.
- Un préréglage et une modification passent les deux. Un moteur enregistré s'ouvre dès que la structure tient ; le reste
  est signalé à l'écran.

### 40.2 Opérations d'ensemble (`engine/ducts/edit.rs`)

Entre deux extrémités de tubes se tient un joint : simple, papillon, filtre, restriction ou chambre. `set_joint` change
l'élément, `insert_tube` pose un tube droit de 100 mm (au moins quatre mailles : deux sont instables sous pression). Ces
opérations servent aux montages tout prêts ; chacune travaille sur une copie, gardée si le réseau reste valide. À la main,
le réseau se modifie dans l'éditeur (§40.8).

### 40.3 Papillons et carburateurs

- Un papillon par cylindre (juste avant la culasse) ou un seul avant le plénum. La butée de ralenti garde la même section
  d'air (`Cd · aire`). Sans plénum derrière le papillon, la charge des cartes est le papillon : elles sont réestimées.
- Un carburateur par papillon, qui suit les papillons quand leur disposition change. `FuelSystemKind::Carburettor` porte
  une liste ; un moteur enregistré avec un seul carburateur se relit. Un préréglage en décrit plusieurs avec des
  `[[fuel_system.carburettor]]`, qui reprennent de `[fuel_system]` les clés qu'ils n'ont pas.

### 40.4 Turbos (`engine/ducts/turbo.rs`)

- Pièces du préréglage turbo (compresseur, échangeur, décharge, turbine, wastegate), à l'échelle de la cylindrée que
  chaque turbo dessert : sections en `k`, diamètres en `√k`, inertie en `√k⁵`.
- La turbine se pose où les gaz de ses cylindres sont réunis, le compresseur sur le passage de tout l'air, avant les
  papillons. Deux turbos : un par rangée, en parallèle. Des échappements séparés par rangée en demandent deux.
- Le rapport volumétrique ne change pas (risque de cliquetis, signalé). Injecteurs en proportion de la suralimentation,
  cartes réestimées. Retirer un turbo rend le réseau d'avant.
- Ajouté à un 4 cylindres et à un V8 à 4000 tr/min : rapport de pression 1,85 à 1,88, PMI de 13,8 à 23,8 bar et de 12,9 à
  22,6 (cliquetis coupé, `tests/ducts_edit.rs`).

### 40.5 Moteurs sans conduits, annulation, planche

- Un moteur à réservoirs reste tel quel ; « Créer le réseau » lui donne les conduits d'un monocylindre de son cycle, à ses
  cotes et à son nombre de cylindres.
- **Annuler / rétablir** (`app/src/history.rs`) : toute la configuration, 100 étapes, un geste par étape (Ctrl+Z, Ctrl+Y).
  Le papillon reste où il est ; les cartes du calculateur aussi, sauf si l'étape les avait faites. Elles gardent leur
  propre annulation dans l'espace Calculateur.
- **Planche « Conduits »** (`app/src/duct_sheet.rs`) : un clic sur un élément ouvre ses réglages et ce qu'on peut en
  faire ; un choix impossible est grisé avec sa raison. En haut : dispositions de papillons, turbos, annuler, rétablir,
  appliquer. Les diamètres des deux bouts, le papillon et le filtre se règlent dans ce panneau.

### 40.6 Limites

Tous les papillons suivent la même commande. Pas de carburateur sur un moteur turbo, ni de turbos étagés. Retirer le turbo
enlève tous les turbos. Les places des pièces ajoutées en 3D sont inventées, comme les autres **[S]**.


### 40.7 Assistant de plan de conduits (`engine/plan.rs`, `duct_wizard.rs`)

Quatre étapes : ce qu'on renouvelle, architecture de l'admission, dimensions principales, aperçu. Un échappement seul n'a
pas d'architecture à choisir : trois étapes. Le moteur ne change qu'à la validation, qui compte pour une étape de
l'annulation. La fenêtre garde la même taille d'une étape à l'autre ; les choix sont de grandes cartes dessinées.

- **Réseau neuf** : celui de « Créer le réseau » (§40.5), tiré d'un monocylindre à conduits, mis à l'alésage et à la
  course du moteur puis à son nombre de cylindres (§37.1). **Tout nouveau** : ce réseau entier. **Admission seule** ou
  **échappement seul** : ce côté seul, greffé sur les conduits aux soupapes (`ducts/graft.rs`) ; l'autre reste, avec pour
  l'échappement neuf les papillons, les carburateurs et le calculateur inchangés.
- **Architectures** : un papillon avant un plénum, un par cylindre derrière une boîte à air, ou le plan vide (un tube de
  100 mm ouvert par cylindre). Un réseau sans papillon (deux temps) en reçoit un.
- **Moteur turbo** : le compresseur et sa ligne restent, seuls les papillons changent. **Carburateur** : retiré puis
  remonté devant chaque papillon, gicleurs réglés à nouveau.
- **Valeurs proposées** : celles du réseau neuf. Quand un seul côté est refait, les longueurs et diamètres actuels sont gardés ;
  l'alésage du papillon et le volume du plénum seulement si le nombre de papillons ne change pas **[S]**.
- **Refus** : tout nouveau, échappement seul ou plan vide sur un turbo ; tout nouveau et échappement seul sur un deux
  temps qui a son échappement accordé ;
  papillons sur un diesel ; plan vide avec un carburateur.
- **Ralenti et calculateur** : la butée laisse la même section d'air qu'avant ; les cartes sont réestimées si le lieu de
  mesure de la pression change (axe pression sans papillon).

### 40.8 Éditeur nodal (`engine/ducts/draft.rs`, `app/src/duct_graph/`)

- **Brouillon** (`DuctDraft`) : le `DuctSystem` lui-même, dont les liaisons peuvent avoir des prises libres (`FREE`). Un
  réseau non modifié ressort identique. Rien n'est refusé parce qu'il manque autre chose ; `problems` dit tout ce qui
  manque, et `validate` a le dernier mot. `padded` met un tube fictif sur chaque prise libre : tout ce qui lit un réseau
  (réglages, propriété des cylindres) lit ainsi un brouillon.
- **Nœuds** : tubes, volumes, éléments, cylindres. Leurs clés survivent aux modifications. Deux tubes bout à bout sont un
  fil ; leur jonction devient un nœud si elle a une place. Une enveloppe de silencieux fait partie de son tube.
- **Branchements** : un second fil sur une prise y crée une jonction ; deux éléments sans tube entre eux en reçoivent un
  de 100 mm, que le calcul exige. Refusés, avec la raison : admission sur échappement, élément du mauvais côté, soupapes,
  pièces d'un carburateur. Un tube neuf prend la paroi et les lois du côté où il est branché.
- **Carburant** : un carburateur est un seul nœud (son papillon et les deux cônes de son venturi) ; un injecteur indirect
  est un nœud par cylindre, posé sur un tube d'admission qui mène à son cylindre. `FuelSystem::injector_pipes` garde ce
  tube et la simulation y injecte, à la distance réglée depuis l'extrémité côté soupapes. Le système d'alimentation du
  moteur suit les nœuds : pièces neuves dimensionnées, gicleurs réglés sur un essai, ceux d'avant gardés. Signalés :
  carburateurs et injecteurs ensemble, papillon en trop derrière un carburateur, cylindre sans carburant. La vue 2D des conduits les montre à leur place ; la vue 3D et la coupe laissent ceux des cylindres sur le conduit de culasse, mais dessinent l'injecteur unique une seule fois, sur son tube (sans rampe).
- **Injecteur unique** : un seul nœud, posé sur un tube commun à tous les cylindres (avant ou après le papillon). Les
  impulsions de chaque cylindre y injectent à tour de rôle. Il remplace les injecteurs par cylindre, qui restent possibles.
- **Pose sur un fil** : un nœud encore libre, lâché sur un fil, s'insère entre les deux nœuds reliés. Avec « Tous les
  cylindres », un carburateur est posé sur le même fil de chaque cylindre.
- **Assistant** : ses architectures suivent l'alimentation (un carburateur ou un par cylindre ; injecteur par cylindre
  ou injection monopoint).
- **Moteur** : il prend le réseau dès qu'il est complet (`conversion::adopt_ducts` : ralenti à même section d'air,
  injecteurs et cartes si la suralimentation ou la prise de pression change), puis « Appliquer ». Un réseau peut être
  complet et hors de portée du solveur (tube large sur un tube très étroit) : `try_ducts` fait tourner 5000 pas avant
  d'appliquer, et refuse avec un message.
- **Enregistrement** : `duct_draft` (réseau en cours, absent s'il est complet) et `duct_places` (places des nœuds) avec le
  moteur ; la simulation ne les lit pas.
- **Vue** : rangement selon la distance aux cylindres, le tronc commun replié au-dessus (admission) et au-dessous
  (échappement). Un nœud ajouté se pose sous le pointeur ; les autres ne bougent jamais.

## 41. Passe d'optimisation de l'application entière

Mesures sur Ryzen 5 5600X, RTX 3080, écran à 144 Hz, version release, son coupé, versions alternées, machine calme.
Physique, son et image : identiques au bit près.

### 41.1 Mesurer

- `PISTONFORGE_PERF=<fichier.json>` (`app/src/perf.rs`) met l'interface en place avec les variables de
  `PISTONFORGE_SHOT`, attend la fin de l'écran de démarrage, mesure, écrit le fichier et quitte.
  `…_WARM` et `…_TIME` : durées (s). `…_FREE` : cadence libre. `…_STALL=<ms>` : bloque l'interface une fois par seconde.
- `longest_gap_ms` est la plus longue attente d'une image depuis l'écran de démarrage. À regarder toujours : le nombre
  d'images par seconde, lui, ne dit rien de ce qui précède la mesure.
- L'exemple `dyno_curve` (`sim-core`) écrit la courbe de pleine charge en pleine précision, pour comparer deux versions.

### 41.2 Résultats

Avant → après, 3 répétitions (V12 : 8).

| | Monocylindre, 2D | V12, 3D | 4 cylindres, cinéma |
|---|---|---|---|
| Images/s | 58,4 → 60,0 | 53,6 → 60,0 | 53,5 → 60,0 |
| Intervalle, 99e centile (ms) | 17,9 → 17,6 | 20,3 → 18,2 | 20,4 → 18,1 |
| Calcul d'une image (ms) | 0,69 → 0,68 | 2,25 → 2,18 | 2,17 → 2,17 |
| Charge de la simulation | 25 → 25 % | 100 → 100 % | 49 → 49 % |
| Facteur temps réel | 1 → 1 | 0,93 → 0,92 (± 0,02) | 1 → 1 |
| Coupures du son en 8 s | 0 → 0 | 151 → 168 (± 32) | 0 → 0 |
| Mémoire (Mo) | 655 → 622 | 1344 → 1239 | 2071 → 1994 |
| Mémoire, pic (Mo) | 770 → 764 | 1569 → 1633 | 2270 → 2183 |
| Première image (s) | 2,7 → 2,7 | 2,8 → 2,8 | 2,7 → 2,8 |
| 3D prête (s) | 3,2 → 3,0 | 11,0 → 8,4 | 8,3 → 6,7 |

L'écran de démarrage dure autant qu'avant : son film est joué en entier.

### 41.3 Ce qui a été corrigé

1. **Cadence de l'interface** : la pause était comptée après le dessin, dont la durée s'ajoutait. L'échéance se compte
   depuis la précédente (`next_due`). Une image dessinée en avance (souris, film de démarrage) ne la repousse pas : sans
   cette borne, l'interface restait figée plusieurs secondes après le film.
2. **Mailleur** (`render3d/src/sdf.rs`) : tranches réparties sur la moitié des fils, et primitives d'un bloc gardées pour
   ses cellules. Mêmes maillages au bit près sur les 15 préréglages.
3. **Maillages** : la copie en mémoire centrale est libérée une fois sur la carte graphique.
4. **Points de reprise** : tables de flamme et tracé du dernier cycle partagés (`Arc`). Monocylindre : 107 → 70 µs par
   copie ; sans effet visible sur les autres.
5. **Swirl** : forme de la chambre calculée une fois par pas, 160 → 143 ns par pas et par cylindre. Il pèse 2 à 4 % du
   calcul.

### 41.4 Simulation et son indépendants de l'affichage

Interface bloquée 500 ms par seconde : même facteur temps réel et mêmes coupures que sans blocage, sur les 3 cas. Le test
`a_frozen_interface_holds_neither_the_simulation_nor_the_sound` le vérifie.

### 41.5 Essayé et écarté

- **Swirl en `x·√x`** au lieu d'une puissance (−26 % sur le swirl) : l'écart d'arrondi grandit de cycle en cycle, et 61
  références sur 99 changent, dont 2 courbes du banc.
- **Carte graphique et moteur préparés en parallèle au démarrage** : aucun gain.
- **7 ou 8 fils pour le V12** : +2 %, sous le seuil de 3 %.
- **Réécrire le plus ancien point de reprise** au lieu d'en allouer un : +0,7 %, dans la dispersion. Les points de
  reprise coûtent environ 5 % au V12, surtout parce que la copie chasse du cache les données du calcul.
- **Rythme réduit de l'interface quand la simulation est en retard** : aucun effet mesurable sur le V12.

### 41.6 Ce qui reste

Le V12 reste un peu sous le temps réel : le calcul occupe tout son temps, l'affichage n'y est pour rien. La piste mesurée
est une copie plus petite aux points de reprise (5 % au mieux).

## 42. Passe d'optimisation pour les gros moteurs (30/12/2026)

Ryzen 5 5600X (6 cœurs, 12 fils), versions alternées. D'autres programmes tournaient : seules les comparaisons d'une même
série valent, pas les valeurs absolues. Résultats identiques au bit près (`trace`, 5 préréglages, régime imposé et libre, 1 et 6 fils).

### 42.1 Ce qui a été fait

1. **Vilebrequin.** L'inertie variable était recalculée en série, deux fois par pas, pour chaque cylindre. Chaque cylindre la
   donne maintenant avec sa cinématique. V12 : 25,7 → 25,1 µs par pas (14 essais). Invisible à régime imposé, où ce calcul
   n'a pas lieu : `realtime … free` mesure le vilebrequin libre.
2. **Points de reprise.** Les colonnes fixes et la description des conduits sont partagées (`Arc`) ; les colonnes et noyaux
   recalculés à chaque pas ne sont plus copiés, une copie les refait à son premier pas. V12 : 549 → 283 µs, V8 : 459 → 173 µs.
3. **7 fils au plus au lieu de 6.** Dans l'application, à 4000 tr/min, pleins gaz, 4 essais de 4 s :

| | Facteur temps réel, 6 → 7 fils | Coupures du son, 6 → 7 fils |
|---|---|---|
| 6 cylindres | 1,00 → 1,00 | 0 → 0 |
| V8 | 0,91 à 0,97 → 1,00 | 34 à 106 → 0 |
| V12 | 0,71 à 0,80 → 0,78 à 0,81 | 197 à 256 → 192 à 211 |

   Le §41.5 l'avait écarté (+2 % sur le V12, sur une machine calme) : le gain vient surtout quand d'autres programmes prennent
   des cœurs. Avec 8 fils, le V12 gagne encore, mais l'interface tombe jusqu'à 1 image/s.

Les points 1 et 2 seuls ne changent presque rien dans l'application (V12 : +1 %, V8 : +2 à 3 %).

### 42.2 Mesuré et laissé

- **Réseau thermique** : 0,3 µs par pas sur le V12, moins de 1 % à gagner.
- **`multirate` sur le V12** : aucun gain mesuré avec 6 ou 8 fils.
- **Rendu du son** : 1,05 µs par pas sur le V12 (5 %), en série (exemple `step_cost`). Le faire pendant le pas suivant est la
  prochaine piste, sans effet sur le résultat.

### 42.3 Ce qui reste

Le V12 reste sous le temps réel dans l'application. Son pas demande environ 70 µs de calcul sur un fil, et il en faut 20,8 : le
partage entre 6 cœurs, l'interface et le son ne laisse pas de marge sur ce processeur.
