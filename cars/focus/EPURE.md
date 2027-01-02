# Ford Focus WRC 2000 · Épure des suspensions

Le profil représente une Ford Focus WRC 2000 (M-Sport / Colin McRae #5, livrée Martini / Telefónica MoviStar / Valvoline, moteur Ford Cosworth Duratec / Zetec-E 2,0 L 16v turbo bride FIA 34 mm, boîte séquentielle M-Sport / Xtrac 6 rapports à commande électro-hydraulique et 3 différentiels actifs) en configuration terre et kit asphalte. Les modèles 3D, les variantes de roues (`foca1L` / `foca1S`), le cockpit conduite à gauche (LHD) et les feux/échappement proviennent de l’installation PC de Colin McRae Rally 2.0 (`foca1N.c3d`, `foca1.bfl`, `foca5.c3d`, `foca5.bfl`, `foc.cin`, `Sounds/Car/focus.bfl`).

## Architecture et cotes

- **Architecture authentique 4× MacPherson (M-Sport / Reiger).** Jambes **MacPherson** avec triangles inférieurs et barres antiroulis à l’avant comme à l’arrière, biellette de direction à l’avant et tirant de pince à l’arrière. Les ancrages dans `suspension.json` sont des estimations calibrées (non des relevés d’usine) : le tirant de pince arrière `link_inboard_mm = [-483, -24.5, -124]` a été calé sur la géométrie exacte du solveur (`solve_link`) pour abaisser la variation de pince en débattement à `0,05°`.
- **Nœuds C3D et ouvrants.** Roues **`[1, 2, 4, 3]`** (AVG, AVD, ARG, ARD — les nœuds arrière `3` et `4` de `foca1N.c3d`, `foca1L.c3d` et `foca1S.c3d` sont inversés), variantes `foca1L` (asphalte) et `foca1S` (neige étroite `133 mm`) dans `foca1.bfl`. Le nœud **`13`** (`affligbr`, 36 triangles d’overlays lumineux) est masqué. L’aileron bi-plan arrière (`node 12`, `affglodf`) est rendu proprement grâce à ses texels opaques dans `affglodf.dds`.
- **Fond plat et échappement.** Les 6 faces pleines du plancher sur le nœud `8` (`affdbodf`, faces `128..134`) sont remplacées dans `src/car/quirks.rs` (`trim_focus_undertray`) par un fond plat à 17 sections resserrées sous les boucliers arrondis (arrière `-1,9980 m / 0,58 m`, avant `1,62 m / 0,79 m`, `1,90 m / 0,71 m`, `2,00 m / 0,52 m`, `2,04 m / 0,24 m`) avec découpes de passage de roue arrière (`0,54 m`) et avant (`0,50 m`), UV strictement dans la bande 100 % opaque sombre de `affdbodf.dds` (`u ∈ [0,02 ; 0,39]`, `raw_v ∈ [0,625 ; 0,715]`). La face `73` du nœud `5` (`[101, 100, 99]`, `affdbodf`, `solid_share = 0,417` par texel) utilise la découpe alpha pour la sortie d’échappement arrière **droite** (`exhaust_m = [-0,515, -0,450, -2,056]`, alignée sur `foc.cin` type `9`).
- **Cockpit LHD (`foca5.c3d`).** Volant auto-détecté sur le nœud `8` (`origin = [+0,414, +0,128, +0,273]`, mains sur les enfants `9` et `10` supprimées), `skip_nodes = [5, 2, 3]` (`digit` sur le nœud `5`, essuie-glaces sur `2` et `3`), `skip_textures = ["bltmir"]`, découpe `node_clip_rules` sur `node 1` (`max_z = 1,05`) et `node 4` (`abs_x_and_max_y = [0,58, 0,40]`, `min_y = 0,45`). Pare-brise `affglodf` à bandeau `"www.fordracing.net"` lisible de gauche à droite.
- **Dimensions au neutre.** Empattement `2 663 mm`, voies AV/AR `1 520 mm`, rayons de roue `327 mm` (`0,6538 / 2`), largeur visuelle terre/asphalte `242 mm`, masse `1 230 kg` (`54 %` AV / `46 %` AR grâce à la boîte longitudinale M-Sport recentrée), hauteur du centre de gravité suspendu `440 mm`, inerties `[1 760, 2 080, 575] kg·m²`, appui aéro `235 / 365 N` @ 150 km/h (`SCx = 0,74 m²`), `body_offset_m = 0,06`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie` au cran suspension `5`, `Kenya` au cran `3`), neige (`Suède`, cran `5`) et boue (`Royaume-Uni`, cran `5`). Direction de référence au cran `−1` (`steering_compliance_scale = 0,78`, `linear_input_share = 0,66`, `response_per_s = 16,5`).

| Réglage | Avant (MacPherson) | Arrière (MacPherson) |
|---|---:|---:|
| Course compression / détente (mm) | 145 / 125 | 150 / 120 |
| Ressort au combiné (N/mm) | 38,5 | 35,0 |
| Compression (N·s/m) | 4 150 | 3 600 |
| Détente (N·s/m) | 5 500 | 4 900 |
| Diamètre de barre (mm) | 15,4 | 14,2 |
| Carrossage statique (°) | −1,60 | −1,30 |
| Pince statique par roue (°) | 0,00 | +0,15 |

Fenêtre hydraulique terre : `84 mm` (`31 000 N·s/m`, genou `3,5 m/s`), genoux amortisseur `0,90 / 1,75 m/s`, butée compression `25 mm` (`3,0 N/mm²`), butée détente `20 mm` (`4,0 N/mm²`).

## Kit asphalte (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, direction `−1`).

| Réglage (base) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 114 / 56 | 116 / 56 |
| Ressort au combiné (N/mm) | 47,5 | 45,0 |
| Compression (N·s/m) | 4 650 | 4 400 |
| Détente (N·s/m) | 6 750 | 6 950 |
| Diamètre de barre (mm) | 16,0 | 15,0 |
| Cale carrossage asphalte `camber_offset_deg` (°) | +0,18 | −0,40 |
| Carrossage statique total à `−24 mm` (°) | −2,15 | −2,35 |
| Cale pince `toe_in_offset_deg` (°) | +0,15 | 0,00 |

Fenêtre hydraulique asphalte : `32 mm` (`22 500 N·s/m`) AV et `28 mm` (`28 000 N·s/m`) AR (genou `2,5 m/s`), genoux amortisseur `0,28 / 0,68 m/s` AV et `0,42 / 0,85 m/s` AR, butée compression `18 mm` (`4,0` AV) / `16 mm` (`3,0` AR N/mm²), butée détente `14 mm` (`4,0` AV) / `16 mm` (`3,4` AR N/mm²).

## Moteur, audio et transmission

- **Moteur.** Ford Cosworth Duratec / Zetec-E 2,0 L 16v turbo bride FIA 34 mm, gestion Pectel (ralenti `1 100 tr/min`, rupteur `7 500 tr/min`, inertie `0,21 kg·m²`, couple maximal `550 N·m` à `4 000 tr/min`, `332 ch` affichés au banc Pitwall, `turbo_spool_s = 0,15`, `turbo_decay_s = 0,21`, anti-lag `throttle_kick` : déclenchement `3 400`, coupure `2 200`, `impulse_gain = 0,70`, `max_boost = 0,82`, `decay_scale = 1,45`, `engine_brake_reduction = 0,18`, `shift_pop_gain = 0,62`).
- **Banque sonore.** `Sounds/Car/focus.bfl` (`"installed_sound": "focus"`) avec offsets de boucle turbo lus dans `CMR2.exe` (`0x32a8 / 2` sur `ft-focus.wav`, `0x486a / 2` sur `rt-focus.wav`, table `0x11f2a0` / `0x11f2d8`). Profil `FOCUS_WRC_*` dans `calibration.rs` et `bank/mod.rs` : `ContinuousBed` (nappe continue avec fondus enchaînés aux vallées d’énergie égalisées en RMS, comme la Mitsubishi Lancer Evo VI), lever de pied `133,0 dB SPL`, passages de rapport `126,0–138,0 dB SPL`, jitter de pitch actif, `overrun_flame_scale = 0,90` (sans impact sur Escort/Puma atmosphériques qui partagent `focus.bfl`).
- **Transmission terre.** Intégrale permanente (`awd`, **50 % AV / 50 % AR**, différentiel central actif électro-hydraulique `max_lock_nm: 200`, `base_pressure: 0,12`, `throttle_gain: 0,72`, `brake_release: 0,86`, débrayage au frein à main). Boîte séquentielle électro-hydraulique `paddle_semi_auto` 6 rapports M-Sport / Xtrac `3,077 / 2,235 / 1,750 / 1,429 / 1,200 / 1,022`, rapport final `5,55`, différentiels AV `[22, 0.24, 0.05]` / AR `[38, 0.28, 0.09]`, embrayage `820 N·m`.
- **Transmission asphalte.** Intégrale permanente (`max_lock_nm: 185`, `base_pressure: 0,14`, `throttle_gain: 0,66`, `brake_release: 0,88`). Boîte courte 6 rapports `2,923 / 2,133 / 1,700 / 1,409 / 1,192 / 1,022`, rapport final `6,25`, différentiels AV `[20, 0.28, 0.04]` / AR `[42, 0.32, 0.08]`.
- **Freinage.** `brake_torque_nm = 3 300`, répartition AV `61 %` (terre) / `65 %` (asphalte), frein à main `1 550 N·m`.

## Résultats de la cinématique

Mesures issues de `focus_closes_both_trains_with_symmetry_and_ackermann` (course terre complète, assiette asphalte France stock `−24 mm` et assiette basse `−44 mm`) :

| Mesure | Avant | Arrière |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,60 | −1,30 |
| Carrossage en compression max terre (°) | −4,28 | −3,53 |
| Plage de carrossage terre (°) | −4,29 à +3,81 | −3,57 à +3,28 |
| Rapport de mouvement terre | 0,957 | 0,966 |
| Pince terre [min ; max] (plage) (°) | 0,00 [−0,06 ; +0,13] (0,19) | +0,15 [+0,12 ; +0,17] (0,05) |
| Centre de roulis terre (mm) | +101,5 | +91,7 |
| Course statique asphalte `−24 mm` (mm) | 23,0 | 23,1 |
| Carrossage statique asphalte `−24 mm` (°) | −2,15 | −2,35 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | +0,19 [+0,09 ; +0,28] | +0,16 [+0,13 ; +0,17] |
| Rapport de mouvement asphalte `−24 mm` | 0,927 | 0,940 |
| Centre de roulis asphalte `−24 mm` (mm) | +133,3 | +116,1 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 1 120 | 684 |
| Course statique asphalte `−44 mm` (mm) | 42,2 | 42,5 |
| Centre de roulis asphalte `−44 mm` (mm) | +85,5 | +72,0 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 640 | 224 |

Braquage en butée : **34,93° / 32,95°** (Ackermann **19,4 %**).

## Résultats dynamiques (`tarmac_focus_controls_bumps_braking_and_liftoff`)

| Essai | Unloaded (ticks) | Pitch rate (°/s) | Slip / Roulis |
|---|---|---:|---|
| France stock `−24 mm` double bosse 35 mm @ 90 km/h | `[8, 8, 11, 11]` | 9,3 | zéro talonnement |
| France stock `−24 mm` freinage dégressif | — | — | slip `0,63°`, SA F `2,21°` / R `2,50°`, norm_slip F `0,49` / R `0,50` |
| France stock `−24 mm` slalom + lever de pied | — | — | roulis `2,79°`, slip `3,19°`, yaw résiduel `0,000 rad/s` |
| France stock `−24 mm` sortie en charge (AWD `0,80`) | — | — | slip `1,48°` |
| France bas `−44 mm` double bosse 35 mm @ 90 km/h | `[8, 8, 11, 11]` | 10,4 | zéro talonnement |
| France bas `−44 mm` freinage dégressif | — | — | slip `0,41°`, SA F `2,07°` / R `2,14°`, norm_slip F `0,48` / R `0,46` |
| France bas `−44 mm` slalom + lever de pied | — | — | roulis `2,35°`, slip `2,82°`, yaw résiduel `0,000 rad/s` |
| France bas `−44 mm` sortie en charge (AWD `0,80`) | — | — | slip `1,38°` |
| Terre neutre slalom + lever de pied | — | — | slip `5,21°`, yaw résiduel `0,145 rad/s` |

## Vérification

```powershell
target\release\cmr2-import.exe --check-car focus
.\tools\Sync-Build.ps1 test --bin cmr2-import '--' focus_closes_both_trains tarmac_focus_controls focus_selects_gravel --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland installed_cockpits_load_with_textures_and_steering_wheel focus_sound_bank_loads_with_turbo_and_als escort_sound_bank_loads_without_turbo_boost puma_sound_bank_loads_without_turbo_boost player_cars_have_a_short_limiter_crack_and_a_full_shift_pop --ignored --nocapture
target\release\cmr2-import.exe --drive --stage finland-1 --car focus
target\release\cmr2-import.exe --drive --stage france-1 --car focus
```
