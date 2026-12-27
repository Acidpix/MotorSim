# Plan : path tracing temps réel sur Mac avec MetalFX

État : **en attente**, à faire sur un Mac M5. Rien n'est codé. Recherche du 27 décembre 2026.

## But

« RTX temps réel » dépend de DLSS Ray Reconstruction, donc de Windows et d'une carte RTX. Sur Mac, l'équivalent est
`MTLFXTemporalDenoisedScaler` (MetalFX, macOS 26) : débruitage et agrandissement en une passe, avec presque les
mêmes guides que ceux de `realtime.rs`. Il est fourni par le système : rien à distribuer.

## Étapes

1. **Valider le ray tracing Metal** (rien à coder, tout le reste en dépend).
   - `cargo test -p render3d --release -- --nocapture` : le tracé matériel doit égaler le tracé logiciel. Vérifier
     que les tests ne sont pas sautés faute de *ray query* (wgpu 30 l'expose à partir de macOS 15).
   - Puis l'application (`--mute`), rendu photoréaliste, « rays traced by the RTX hardware » coché puis décoché.
   - **À surveiller sur M5** : un fil du forum Apple signale, sur un MacBook Pro M5, des intersections instables
     quand une structure d'instances est réutilisée (piste évoquée : structures non résidentes à chaque passe).
     Tester une scène animée, pas seulement fixe. `PISTONFORGE_NO_RT=1` force le tracé logiciel.
2. **Rendre la reconstruction interchangeable.** `Reconstruction` (`prepare`, `jitter`, `encode`) a deux
   implémentations : DLSS et MetalFX. Sortir `Inputs`, la qualité et la suite de Halton de `dlss.rs`.
   `Gpu::dlss` devient l'état de la reconstruction du système. Windows ne change pas.
3. **`metalfx.rs`**, avec `objc2-metal-fx` 0.3.2 (`objc2-metal` 0.3.2 est déjà dans `Cargo.lock`).
   - Demander `supportsDevice` et les échelles minimale et maximale : ne pas se fier à une liste de puces.
   - Charger de façon facultative : l'application vise macOS 11, où MetalFX n'existe pas. Liaison faible ou
     `dlopen`, et recherche de la classe avant tout appel.
   - Commandes dans un tampon à part, soumis juste après celui de wgpu : `realtime.rs` procède déjà ainsi.
   - Rugosité : texture à part (aujourd'hui dans l'alpha des normales).
   - Distance spéculaire et couche transparente (particules) : à brancher.
   - Éviter la variante Metal 4 (`MTL4FX…`) : plantage signalé à sa création sur iPhone 15 Pro.
4. **Interface**, neuf langues : « Temps réel » sur Mac, nom MetalFX, qualités permises par l'échelle maximale,
   raison de l'absence (macOS trop ancien, puce non prise en charge). Textes NVIDIA masqués sur Mac.
5. **Mesurer et documenter** : `realtime_follows_the_scene_and_converges` sur MetalFX (vecteurs, écart à la
   référence), temps par image, §34.12 de `ARCHITECTURE.md`, README, `releases.json`. Vérifier que les
   horodatages GPU sont justes sous Metal.
6. **Facultatif** : débruiteur WGSL (type A-SVGF) pour AMD, Intel et Linux.

## Conventions à vérifier

Relevées par essais dans `metalfx_denoiser`, pas dans la documentation d'Apple :

| Entrée | Convention |
|---|---|
| Vecteurs de mouvement, décalage | mêmes signes que pour DLSS-RR ; échelle selon la résolution tracée |
| Normales | repère du monde |
| Profondeur | Z inversé dans son cas ; la nôtre est une distance linéaire, à essayer ou à convertir |
| Rugosité | linéaire ou perceptuelle : inconnu |
| Matrices de caméra | sans effet mesurable dans sa scène |

Repère de vitesse, M2 Pro, sans les rayons : 8,6 ms de 720p à 1080p, 17 ms en 1080p natif.

## Sources

- https://github.com/mate-h/metalfx_wgpu (wgpu 30, MIT ou Apache-2.0)
- https://github.com/archonic/metalfx_denoiser (MIT ou Apache-2.0)
- https://developer.apple.com/documentation/metalfx/mtlfxtemporaldenoisedscalerdescriptor
- https://developer.apple.com/forums/thread/819276 (plantage de la variante Metal 4)
- https://www.developer.apple.com/forums/thread/807488 (intersections instables, M5)

NVIDIA NRD est écarté : sa licence interdit un usage qui le soumettrait à une licence libre, et le projet est en GPL-3.0.
