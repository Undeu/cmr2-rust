# Ford Sierra RS Cosworth · Épure des suspensions

Le profil représente une Ford Sierra RS Cosworth (Groupe A 1987–1990, propulsion moteur avant FR, 2,0 L DOHC 16v Cosworth YB turbo) en configuration terre et kit asphalte. Les modèles 3D, les variantes de roues, le cockpit conduite à droite (RHD), les feux/échappement et la banque sonore proviennent de l’installation PC de Colin McRae Rally 2.0 (`siea1N.c3d`, `siea1L.c3d`, `siea1S.c3d`, `siea5.c3d`, `sie.cin`, `Sounds/Car/cosworth.bfl`).

## Architecture et cotes

- **Architecture authentique FR / bras semi-tirés.** Jambe **MacPherson** avec bras inférieur, biellette de direction et barre antiroulis à l’avant ; **bras semi-tirés** (`trailing_arm`, traverse Motorsport 909 à angle de flèche réduit) avec combiné ressort-amortisseur et barre antiroulis montée devant le pont (`Y = 0`, `Z = +170 mm`) à l’arrière. Les ancrages dans `suspension.json` sont des estimations, pas des relevés d’usine.
- **Nœuds C3D et ouvrants.** Roues `[1, 2, 4, 3]` (AVG, AVD, ARG, ARD — les nœuds arrière `3` et `4` de `siea1N/L/S.c3d` sont inversés). Le nœud 13 (`afsligbr`, 18 triangles d’overlays lumineux) est masqué.
- **Fond plat et échappement.** Les 6 faces pleines du plancher sur le nœud 8 (`afsdbodf`, faces `114..120`) sont remplacées dans `src/car/quirks.rs` (`trim_sierra_undertray`) par un fond plat à 14 sections avec découpes de passage de roue arrière (`0,53 m`) et avant (`0,50 m`) et UV strictement dans la bande opaque sombre de `afsdbodf.dds` (`u ∈ [0,78 ; 0,90]`, `raw_v ∈ [0,68 ; 0,75]`). La face 72 du nœud 5 (`[100, 99, 98]`, `afsdbodf`) utilise la découpe alpha pour la sortie d’échappement arrière droite (`exhaust_m = [-0,265, -0,400, -2,345]`).
- **Cockpit RHD (`siea5.c3d`).** Volant auto-détecté sur le nœud `7` (`X ≈ -0,409 m`, enfants `8` et `9` supprimés), `skip_nodes = [5, 2, 3]`, `skip_textures = ["bltmir"]`, découpes `node_clip_rules` sur les nœuds `1` (capot basse-def) et `4` (coque de rétro droit). Le nœud `10` (`afsint06`) correspond à l’aiguille de jauge et est conservé ; la vignette fiscale britannique d’origine en bas à droite du pare-brise est également conservée.
- **Dimensions au neutre.** Empattement 2 620 mm, voies AV 1 480 mm / AR 1 480 mm, rayons de roue 321 mm, masse 1 130 kg (54 % AV / 46 % AR), hauteur du centre de gravité suspendu 450 mm, appui aérodynamique `95 / 220 N` à 150 km/h (aileron *whale tail*, `SCx = 0,70 m²`), `body_offset_m = 0,06`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie` au cran suspension `5`, `Kenya` au cran `3`), neige (`Suède`, cran `4`) et boue (`Royaume-Uni`, cran `5`). Direction de référence au cran `-1` (`steering_compliance_scale = 0,84`, `response_per_s = 16,5`).

| Réglage | Avant (MacPherson) | Arrière (Bras semi-tirés) |
|---|---:|---:|
| Course compression / détente (mm) | 145 / 120 | 145 / 120 |
| Ressort au combiné (N/mm) | 36,5 | 40,0 |
| Compression (N·s/m) | 3 900 | 4 050 |
| Détente (N·s/m) | 5 200 | 5 350 |
| Diamètre de barre (mm) | 15,2 | 12,2 |
| Carrossage statique (°) | −1,50 | −1,30 |
| Pince statique par roue (°) | 0,00 | +0,25 |

Fenêtre hydraulique terre : `82 mm` (`28 000 N·s/m`, genou `3,3 m/s`), genoux amortisseur `0,85 / 1,65 m/s`, butée compression `24 mm` (`3,0 N/mm²`), butée détente `20 mm` (`3,6 N/mm²`).

## Kit asphalte (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, direction `−1`).

| Réglage (base) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 116 / 58 | 118 / 58 |
| Ressort au combiné (N/mm) | 44,0 | 47,0 |
| Compression (N·s/m) | 4 400 | 4 600 |
| Détente (N·s/m) | 6 400 | 6 600 |
| Diamètre de barre (mm) | 16,0 | 12,8 |
| Cale carrossage asphalte `camber_offset_deg` (°) | +0,05 | −0,25 |
| Carrossage statique total à `−24 mm` (°) | −2,17 | −2,29 |
| Cale pince `toe_in_offset_deg` (°) | +0,08 | +0,05 |

Fenêtre hydraulique asphalte : `32 mm` (`21 000 N·s/m` AV / `22 000 N·s/m` AR, genou `2,5 m/s`), genoux amortisseur `0,32 / 0,72 m/s` AV et `0,42 / 0,85 m/s` AR, butée compression `18 mm` (`3,5` AV / `3,0` AR N/mm²), butée détente `14 mm` (`3,5` AV) / `16 mm` (`3,2` AR N/mm²).

## Moteur, audio et transmission

- **Moteur.** Ford Cosworth YB 4 cylindres en ligne 2,0 L DOHC 16v turbo Garrett T3/T4 (ralenti 1 100 tr/min, rupteur 7 800 tr/min, inertie `0,21 kg·m²`, couple maximal 445 N·m à 5 200 tr/min, lag turbo marqué : `turbo_spool_s = 0,34`, `turbo_decay_s = 0,28`, soupape de recirculation `recirc_bypass` avec `engine_brake_reduction = 0,18`, `shift_pop_gain = 0,55`).
- **Banque sonore.** `Sounds/Car/cosworth.bfl` (préfixe WAV `cos`) avec offsets de boucle turbo lus dans `CMR2.exe` (`0x880 / 2` = 1 088 smp sur `ft-cos.wav`, `0x5126 / 2` = 10 387 smp sur `rt-cos.wav`, tables `0x11f2bc` / `0x11f2f4`). Profil de détonation : `OrganicSubtleBursts`, lever de pied `130,0 dB SPL`, passages de rapport `124,0–136,0 dB SPL`, jitter de pitch actif, `overrun_flame_scale = 0,65`.
- **Transmission terre.** Propulsion (`rwd`), boîte 5 rapports à crabots en H (`2,95 / 1,98 / 1,48 / 1,18 / 0,96`), rapport final `4,44`, `shift_time_s = 0,145`, `reengage_time_s = 0,055`, autobloquant arrière `[45, 0.28, 0.16]`, embrayage `620 N·m`.
- **Transmission asphalte.** Propulsion (`rwd`), boîte courte 5 rapports (`2,72 / 1,90 / 1,45 / 1,17 / 0,97`), rapport final `4,63`, autobloquant arrière `[55, 0.34, 0.18]`.
- **Freinage.** `brake_torque_nm = 2 650`, répartition AV `60 %` (terre) / `65 %` (asphalte), frein à main `1 650 N·m`.

## Résultats de la cinématique

Mesures issues de `sierra_closes_both_trains_with_symmetry_and_ackermann` (course terre complète, assiette asphalte France stock `−24 mm` et assiette basse `−44 mm`) :

| Mesure | Avant (MacPherson) | Arrière (Bras semi-tirés) |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,50 | −1,30 |
| Carrossage en compression max terre (°) | −4,05 | −5,66 |
| Plage de carrossage terre (°) | −4,07 à +3,64 | −5,66 à +2,59 |
| Rapport de mouvement terre | 0,959 | 0,843 |
| Pince terre [min ; max] (plage) (°) | 0,00 [−0,05 ; +0,10] (0,15) | +0,25 [−0,69 ; +0,30] (0,99) |
| Centre de roulis terre (mm) | +95,7 | +148,8 |
| Course statique asphalte `−24 mm` (mm) | 23,0 | 24,0 |
| Carrossage statique asphalte `−24 mm` (°) | −2,17 | −2,29 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | +0,12 [+0,03 ; +0,18] | +0,35 [+0,01 ; +0,35] |
| Rapport de mouvement asphalte `−24 mm` | 0,929 | 0,843 |
| Centre de roulis asphalte `−24 mm` (mm) | +123,9 | +137,1 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 998 | 736 |
| Centre de roulis asphalte `−44 mm` (mm) | +76,8 | +127,6 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 551 | 369 |

Braquage en butée : **34,81° / 32,77°** (Ackermann **20,3 %**).

## Résultats dynamiques (`tarmac_sierra_controls_bumps_braking_and_liftoff`)

| Essai | Unloaded (ticks) | Pitch rate (°/s) | Slip / Roulis |
|---|---|---:|---|
| France stock `−24 mm` double bosse 35 mm @ 90 km/h | `[7, 7, 11, 11]` | 7,4 | zéro talonnement |
| France stock `−24 mm` freinage dégressif | — | — | slip `0,35°`, SA F `2,01°` / R `2,25°`, norm_slip F `0,42` / R `0,53` |
| France stock `−24 mm` slalom + lever de pied | — | — | roulis `3,04°`, slip `3,62°`, yaw résiduel `0,000 rad/s` |
| France stock `−24 mm` sortie en charge (RWD `0,65`) | — | — | slip `9,43°` |
| France bas `−44 mm` double bosse 35 mm @ 90 km/h | `[7, 7, 11, 11]` | 7,8 | zéro talonnement |
| France bas `−44 mm` freinage dégressif | — | — | slip `0,32°`, SA F `1,86°` / R `1,89°`, norm_slip F `0,41` / R `0,51` |
| France bas `−44 mm` slalom + lever de pied | — | — | roulis `2,53°`, slip `3,30°`, yaw résiduel `0,000 rad/s` |
| France bas `−44 mm` sortie en charge (RWD `0,65`) | — | — | slip `9,69°` |
| Terre neutre slalom + lever de pied | — | — | slip `5,34°`, yaw résiduel `0,000 rad/s` |

## Vérification

```powershell
target\release\cmr2-import.exe --check-car sierra
.\tools\Sync-Build.ps1 test --bin cmr2-import '--' sierra_closes_both_trains tarmac_sierra_controls sierra_selects_gravel --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland sierra_sound_bank_loads --ignored --nocapture
target\release\cmr2-import.exe --drive --stage finland-1 --car sierra
target\release\cmr2-import.exe --drive --stage france-1 --car sierra
```
