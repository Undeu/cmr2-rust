# Mitsubishi Lancer Evolution VI · Épure des suspensions

Le profil représente une Mitsubishi Lancer Evolution VI (châssis CP9A, Groupe A / WRC 2000 spécification Tommi Mäkinen) en configuration terre et kit asphalte. Les modèles 3D, les variantes de roues, le cockpit, les feux/échappement et la banque sonore proviennent de l’installation PC de Colin McRae Rally 2.0 (`mita1N.c3d`, `mita1L.c3d`, `mita1S.c3d`, `mita5.c3d`, `mit.cin`, `Sounds/Car/lancer.bfl`).

## Architecture et cotes

- **Architecture mixte authentique CP9A.** Jambe **MacPherson** avec bras inférieur, biellette de direction et barre antiroulis à l’avant ; **multibras** (`upper_arm`) avec bras inférieur, bras supérieur de contrôle (`damper_on_upper_arm: false`), biellette de pince et barre antiroulis à l’arrière. Les ancrages dans `suspension.json` sont des estimations, pas des relevés d’usine.
- **Nœuds C3D et ouvrants.** Roues `[1, 2, 3, 4]` (AVG, AVD, ARG, ARD). Le nœud 13 (`amlligbr`, 18 triangles d’overlays lumineux) est masqué.
- **Fond plat et échappement.** Les 6 faces pleines du plancher sur le nœud 8 (`amldbodf`, faces 110..116) sont remplacées dans `src/car/quirks.rs` (`trim_lancer_undertray`) par un fond plat à 14 sections avec découpes de passage de roue avant (`0,50 m`) et arrière (`0,54 m`) et UV strictement dans la bande opaque sombre de `amldbodf.dds` (`u ∈ [0,51 ; 0,59]`, `raw_v ∈ [0,42 ; 0,80]`). La face 61 du nœud 5 (`[99, 98, 97]`, `amldbodf`) utilise la découpe alpha pour la sortie d’échappement gauche (`exhaust_m = [0,477, -0,399, -2,072]`).
- **Dimensions au neutre.** Empattement 2 510 mm, voies AV 1 510 mm / AR 1 505 mm, rayons de roue 327 mm, masse 1 230 kg (58 % AV / 42 % AR — 4G63T transversal avant), hauteur du centre de gravité suspendu 460 mm, appui aérodynamique `230 / 380 N` à 150 km/h (`SCx = 0,75 m²`), `body_offset_m = 0,06`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie`, `Kenya` au cran suspension `3`), neige (`Suède`) et boue (`Royaume-Uni`). Direction de référence au cran `-1` (`steering_compliance_scale = 0,78`, `response_per_s = 16,6`).

| Réglage | Avant (MacPherson) | Arrière (Multibras) |
|---|---:|---:|
| Course compression / détente (mm) | 145 / 125 | 150 / 120 |
| Ressort au combiné (N/mm) | 39,5 | 43,0 |
| Compression (N·s/m) | 4 250 | 4 400 |
| Détente (N·s/m) | 5 600 | 5 800 |
| Diamètre de barre (mm) | 15,6 | 11,8 |
| Carrossage statique (°) | −1,65 | −1,40 |
| Pince statique par roue (°) | 0,00 | +0,20 |

Fenêtre hydraulique terre : `84 mm` (`30 000 N·s/m`, genou `3,4 m/s`), genoux amortisseur `0,90 / 1,70 m/s`, butée compression `24 mm` (`3,0 N/mm²`), butée détente `20 mm` (`3,8 N/mm²`).

## Kit asphalte (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, direction `−1`).

| Réglage (base) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 114 / 56 | 116 / 56 |
| Ressort au combiné (N/mm) | 48,5 | 54,0 |
| Compression (N·s/m) | 4 750 | 5 400 |
| Détente (N·s/m) | 6 850 | 7 600 |
| Diamètre de barre (mm) | 16,4 | 14,0 |
| Cale carrossage asphalte `camber_offset_deg` (°) | +0,23 | −0,46 |
| Carrossage statique total à `−24 mm` (°) | −2,15 | −2,45 |
| Cale pince `toe_in_offset_deg` (°) | +0,10 | +0,05 |

Fenêtre hydraulique asphalte : `32 mm` (`23 000 N·s/m`) AV et `30 mm` (`26 000 N·s/m`) AR (genou `2,5 m/s`), genoux amortisseur `0,30 / 0,70 m/s` AV et `0,45 / 0,90 m/s` AR, butée compression `18 mm` (`3,8` AV / `3,0` AR N/mm²), butée détente `14 mm` (`3,8` AV) / `16 mm` (`3,4` AR N/mm²).

## Moteur, audio et transmission

- **Moteur.** 4G63T 4 cylindres en ligne 2,0 L DOHC 16v turbo bride FIA 34 mm (ralenti 1 100 tr/min, rupteur 7 500 tr/min, inertie `0,22 kg·m²`, couple maximal 515 N·m à 3 500 tr/min, `turbo_spool_s = 0,16`, `turbo_decay_s = 0,22`, anti-lag `fresh_air` Ralliart : déclenchement `3 500`, coupure `2 300`, `impulse_gain = 0,74`, `max_boost = 0,84`, `decay_scale = 1,30`, `engine_brake_reduction = 0,14`, `shift_pop_gain = 0,62`).
- **Banque sonore.** `Sounds/Car/lancer.bfl` avec offsets de boucle turbo lus dans `CMR2.exe` (`0x42d6 / 2` sur `ft-lancer.wav`, `0x4ec0 / 2` sur `rt-lancer.wav`, table `0x11f2a4` / `0x11f2dc`). Profil de détonation *Fresh Air* ALS : `ContinuousBed` (nappe continue double-platine avec égalisation RMS `det1..4.wav`, fondus croisés à puissance constante centrés sur les creux inter-détonations et pitch continu lié au régime), lever de pied `138,0 dB SPL`, passages de rapport `134,0–143,0 dB SPL`, jitter de pitch actif, `overrun_flame_scale = 1,0`.
- **Transmission terre.** Intégrale permanente (`awd`, **50 % AV / 50 % AR**, différentiel central actif électro-hydraulique `max_lock_nm: 195`, `base_pressure: 0,12`, `throttle_gain: 0,72`, `brake_release: 0,85`, débrayage au frein à main). Boîte séquentielle à crabots 6 rapports Xtrac/Ralliart `3,083 / 2,235 / 1,750 / 1,429 / 1,192 / 1,000`, rapport final `5,50`, `shift_time_s = 0,082`, `reengage_time_s = 0,028`, différentiels AV `[22, 0.24, 0.05]` / AR `[40, 0.30, 0.09]`, embrayage `780 N·m`.
- **Transmission asphalte.** Intégrale permanente (`max_lock_nm: 180`, `base_pressure: 0,14`, `throttle_gain: 0,65`, `brake_release: 0,88`). Boîte courte 6 rapports `2,917 / 2,125 / 1,700 / 1,409 / 1,192 / 1,000`, rapport final `6,20`, différentiels AV `[20, 0.28, 0.04]` / AR `[44, 0.34, 0.08]`.
- **Freinage.** `brake_torque_nm = 3 250`, répartition AV `63 %` (terre) / `67 %` (asphalte), frein à main `1 550 N·m`.

## Résultats de la cinématique

Mesures issues de `lancer_closes_both_trains_with_symmetry_and_ackermann` (course terre complète, assiette asphalte France stock `−24 mm` et assiette basse `−44 mm`) :

| Mesure | Avant | Arrière |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,65 | −1,40 |
| Carrossage en compression max terre (°) | −4,33 | −6,88 |
| Plage de carrossage terre (°) | −4,34 à +3,76 | −6,88 à +0,59 |
| Rapport de mouvement terre | 0,957 | 0,748 |
| Pince terre [min ; max] (plage) (°) | 0,00 [−0,06 ; +0,13] (0,19) | +0,20 [+0,16 ; +0,22] (0,05) |
| Centre de roulis terre (mm) | +100,9 | +109,5 |
| Course statique asphalte `−24 mm` (mm) | 23,0 | 23,2 |
| Carrossage statique asphalte `−24 mm` (°) | −2,15 | −2,45 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | +0,14 [+0,04 ; +0,23] | +0,24 [+0,21 ; +0,27] |
| Rapport de mouvement asphalte `−24 mm` | 0,927 | 0,752 |
| Centre de roulis asphalte `−24 mm` (mm) | +132,1 | +69,4 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 1 328 | 851 |
| Centre de roulis asphalte `−44 mm` (mm) | +84,7 | +36,6 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 837 | 511 |

Braquage en butée : **34,93° / 32,95°** (Ackermann **18,4 %**).

## Résultats dynamiques (`tarmac_lancer_controls_bumps_braking_and_liftoff`)

| Essai | Unloaded (ticks) | Pitch rate (°/s) | Slip / Roulis |
|---|---|---:|---|
| France stock `−24 mm` double bosse 35 mm @ 90 km/h | `[7, 7, 12, 12]` | 8,3 | zéro talonnement |
| France stock `−24 mm` freinage dégressif | — | — | slip `0,79°`, SA F `2,46°` / R `2,84°`, norm_slip F `0,51` / R `0,58` |
| France stock `−24 mm` slalom + lever de pied | — | — | roulis `3,81°`, slip `3,32°`, yaw résiduel `0,000 rad/s` |
| France stock `−24 mm` sortie en charge | — | — | slip `1,78°` |
| France bas `−44 mm` double bosse 35 mm @ 90 km/h | `[7, 7, 12, 12]` | 8,7 | zéro talonnement |
| France bas `−44 mm` freinage dégressif | — | — | slip `0,43°`, SA F `2,22°` / R `2,31°`, norm_slip F `0,48` / R `0,51` |
| France bas `−44 mm` slalom + lever de pied | — | — | roulis `3,17°`, slip `2,46°`, yaw résiduel `0,000 rad/s` |
| France bas `−44 mm` sortie en charge | — | — | slip `1,19°` |
| Terre neutre slalom + lever de pied | — | — | slip `3,60°`, yaw résiduel `0,000 rad/s` |

## Vérification

```powershell
target/release/cmr2-import.exe --check-car lancer
.\tools\Sync-Build.ps1 test --bin cmr2-import '--' lancer_closes_both_trains tarmac_lancer_controls --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland lancer_sound_bank_loads --ignored --nocapture
target/release/cmr2-import.exe --drive --stage france-1 --car lancer
target/release/cmr2-import.exe --drive --stage finland-1 --car lancer
```
