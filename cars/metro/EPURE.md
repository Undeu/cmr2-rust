# MG Metro 6R4 · Épure des suspensions

Le profil représente une MG Metro 6R4 (Groupe B, spécification Works International 1986, transmission intégrale permanente moteur central-arrière V6 3,0 L 24v atmosphérique V64V) en configuration terre et kit asphalte. Les modèles 3D, les variantes de roues (`6r4a1L` / `6r4a1S`), le cockpit conduite à droite (RHD) et les feux/échappement proviennent de l’installation PC de Colin McRae Rally 2.0 (`6r4a1N.c3d`, `6r4a1.bfl`, `6r4a5.c3d`, `6r4a5.bfl`, `6r4.cin`). La banque sonore V6 3 couches (`rpm_3layer`) est reprise de la Stratos dans `cars/metro/sound/`.

## Architecture et cotes

- **Architecture authentique Groupe B / MacPherson AV et AR (développement Williams).** Jambes **MacPherson** avec triangles inférieurs articulés aux quatre coins (pas de triangle supérieur `upper_arm` ni de bras tiré `trailing_arm`), biellette de direction à l’avant, tirant de pince à l’arrière (`link_inboard_mm = [-481.0, -26.0, -136.0]`) générant un pincement progressif en compression (sous-virage de roulis stabilisateur), et barres antiroulis AV et AR.
- **Évaluation technique et équilibrage.** Une première passe avec les cotes Impreza et une raideur ressort MacPherson trop élevée (`36–43 N/mm`, rapport de mouvement `0,94` contre `0,73` sur la double triangulation de la 205 T16) combinée à des cales de carrossage asphalte négatives (`−0,20 / −0,45°`) maintenait un léger survirage au lever de pied en slalom (`settled_yaw = 0,596–0,697 rad/s`). Le recalage aux raideurs roue authentiques (`27,0 / 31,0 N/mm` terre, `34,5 / 32,5 N/mm` asphalte), la répartition Works `45/55`, les cales de carrossage asphalte positives à l’avant (`+1,30°` AV / `−0,25°` AR), l’appui aéro fidèle à l’aileron de toit (`75 / 210 N` @ 150 km/h) et la baisse du verrouillage arrière en décélération (`0,22 → 0,12`) ont stabilisé l’auto (`settled_yaw = 0,001 rad/s` France stock, `0,034 rad/s` France bas `−44 mm`).
- **Nœuds C3D et ouvrants.** Roues `[1, 2, 3, 4]` dans l’ordre canonique AVG, AVD, ARG, ARD (non inversé), variantes `6r4a1L` (asphalte) et `6r4a1S` dans `6r4a1.bfl`. Le nœud **`13`** (`a6rligbr`, 18 triangles d’overlays lumineux) est masqué. Les nœuds `10` et `11` étant des éléments latéraux asymétriques (`+Y` et `−Y`), le manifeste déclare explicitement `"panels": { "nodes": [carrosserie_09 -> hood, carrosserie_12 -> rear_wing] }`.
- **Fond plat et double échappement.** Les 6 faces pleines du plancher sur le nœud `8` (`a6rglodf`, faces `170..176`) sont remplacées dans `src/car/quirks.rs` (`trim_metro_undertray`) par un fond plat à 14 sections avec découpes de passage de roue arrière (`0,56 m`) et avant (`0,48 m`), UV strictement dans la bande 100 % opaque sombre de `a6rglodf.dds` (`u ∈ [0,55 ; 0,66]`, `raw_v ∈ [0,66 ; 0,72]`). Les faces `114` (`[164, 163, 162]`) et `115` (`[167, 166, 165]`) du nœud `5` (`a6rdbodf`, `solid_share = 0,550`) assurent la découpe alpha des deux sorties d’échappement arrière ; `6r4.cin` place les émetteurs `typ=9` en `(±0,556, −0,485, −1,860)` (`exhaust_m = [0,556, -0,485, -1,860]`).
- **Cockpit RHD (`6r4a5.c3d`).** Volant MG auto-détecté sur le nœud `7` (`origin = [−0,361, +0,086, +0,240]`, mains sur les enfants `8` et `9` supprimées), `skip_nodes = [5, 2, 3]` (`digit` sur le nœud `5`, essuie-glaces sur `2` et `3`), `skip_textures = ["bltmir"]`, découpe `node_clip_rules` sur `node 1` (`max_z = 1,05`) et `node 4` (`abs_x_and_max_y = [0,58, 0,40]`, `min_y = 0,45`). Le levier (nœud `6`) et l’aiguille (`a6rint05`, nœud `10`) sont conservés.
- **Dimensions au neutre.** Empattement `2 463 mm`, voies AV `1 384 mm` / AR `1 545 mm`, rayons de roue `317 mm`, masse `980 kg` (`45 %` AV / `55 %` AR), hauteur du centre de gravité suspendu `420 mm`, inerties `[1 060, 1 240, 395] kg·m²`, appui aéro `75 / 210 N` @ 150 km/h (`SCx = 0,84 m²`), `body_offset_m = 0,09`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie` au cran suspension `5`, `Kenya` au cran `3`), neige (`Suède`, cran `4`) et boue (`Royaume-Uni`, cran `5`). Direction de référence au cran `−1` (`steering_compliance_scale = 0,86`, `response_per_s = 16,5`).

| Réglage | Avant (MacPherson) | Arrière (MacPherson) |
|---|---:|---:|
| Course compression / détente (mm) | 145 / 120 | 150 / 120 |
| Ressort au combiné (N/mm) | 27,0 | 31,0 |
| Compression (N·s/m) | 3 100 | 3 500 |
| Détente (N·s/m) | 4 100 | 4 600 |
| Diamètre de barre (mm) | 16,8 (`×1,15`) | 9,0 (`×1,00`) |
| Carrossage statique (°) | −1,35 | −1,65 |
| Pince statique par roue (°) | 0,00 | +0,40 |

Fenêtre hydraulique terre : `80 mm` (`25 000 N·s/m`, genou `3,2 m/s`), genoux amortisseur `0,85 / 1,65 m/s`, butée compression `24 mm` (`2,8 N/mm²`), butée détente `20 mm` (`3,4 N/mm²`).

## Kit asphalte (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, direction `−1`).

| Réglage (base) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 116 / 58 | 118 / 58 |
| Ressort au combiné (N/mm) | 34,5 | 32,5 |
| Compression (N·s/m) | 3 400 | 3 700 |
| Détente (N·s/m) | 5 000 | 5 600 |
| Diamètre de barre (mm) | 23,0 | 7,0 |
| Cale carrossage asphalte `camber_offset_deg` (°) | +1,30 | −0,25 |
| Carrossage statique total à `−24 mm` (°) | −0,80 | −2,55 |
| Cale pince `toe_in_offset_deg` (°) | −0,05 | +0,25 |

Fenêtre hydraulique asphalte : `34 mm` (`18 000 N·s/m` AV / `20 000 N·s/m` AR, genou `2,5 m/s`), genoux amortisseur `0,36 / 0,85 m/s` AV et `0,40 / 0,90 m/s` AR, butée compression `20 mm` (`2,8` AV / `2,6` AR N/mm²), butée détente `16 mm` (`3,0` N/mm²).

## Moteur, audio et transmission

- **Moteur.** Rover/Austin V64V V6 3,0 L 24v atmosphérique (spécification Works International ~410 ch, ralenti `1 300 tr/min`, rupteur `9 200 tr/min`, inertie `0,155 kg·m²`, `turbo: false`, couple maximal `365 N·m` à `7 000 tr/min`). Aucun souffle turbo, aucun flutter, aucun ALS.
- **Banque sonore.** Banque sonore V6 atmosphérique 3 couches copiée de la Stratos dans `cars/metro/sound/` (`mode: "rpm_3layer"`, `prelooped: true`, `slow_rpm: 2800.0`, `mid_rpm: 4600.0`, `top_rpm: 6500.0`, `installed_whine: "stratos"`), qui remplace la banque native `Sounds/Car/metro.bfl` suite au retour d’écoute utilisateur. `"installed_sound": "stratos"` est conservé comme repli si `sound/` était absent. Les offsets de boucle de `metro.bfl` (`index 9`, `ft = 0x21c0 / 2`, `rt = 0xb42 / 2`) restent enregistrés dans `src/drive/engine_audio/bank/mod.rs` par cohérence avec `metro_sound_bank_loads_without_turbo_boost`.
- **Transmission terre.** Intégrale permanente (`awd`), boîte 5 rapports à crabots en H (`2,88 / 2,04 / 1,54 / 1,21 / 0,98`), rapport final `5,30`, `shift_time_s = 0,145`, `reengage_time_s = 0,048`, embrayage `560 N·m`, différentiels AV `[18, 0.22, 0.04]` / AR `[44, 0.32, 0.12]`, central **`35 %` AV / `65 %` AR** (`max_lock_nm = 200`, `base_pressure = 0,24`, `throttle_gain = 0,46`, `brake_release = 0,30`).
- **Transmission asphalte.** Intégrale permanente (`awd`), boîte 5 rapports (`2,65 / 1,92 / 1,48 / 1,19 / 0,98`), rapport final `5,50`, différentiels AV `[16, 0.26, 0.03]` / AR `[44, 0.34, 0.12]`, central **`40 %` AV / `60 %` AR** (`max_lock_nm = 175`, `base_pressure = 0,26`, `throttle_gain = 0,40`, `brake_release = 0,30`).
- **Freinage.** `brake_torque_nm = 2 450`, répartition AV `58 %` (terre) / `69 %` (asphalte), frein à main `1 650 N·m`.

## Résultats de la cinématique

Mesures issues de `metro_closes_both_trains_with_symmetry_and_ackermann` :

| Mesure | Avant (MacPherson) | Arrière (MacPherson) |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,35 | −1,65 |
| Carrossage en compression max terre (°) | −3,93 | −3,32 |
| Plage de carrossage terre (°) (amplitude) | −3,97 à +4,03 (8,01) | −3,59 à +3,23 (6,82) |
| Rapport de mouvement terre | 0,958 | 0,962 |
| Pince terre [min ; max] (plage) (°) | −0,00 [−0,08 ; +0,15] (0,23) | +0,40 [+0,33 ; +0,56] (0,23) |
| Centre de roulis terre (mm) | +92,7 | +75,9 |
| Course statique asphalte `−24 mm` (mm) | 23,0 | 23,1 |
| Carrossage statique asphalte `−24 mm` (°) | −0,80 | −2,55 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | −0,01 [−0,10 ; +0,05] | +0,70 [+0,58 ; +0,81] |
| Rapport de mouvement asphalte `−24 mm` | 0,928 | 0,940 |
| Centre de roulis asphalte `−24 mm` (mm) | +119,3 | +91,6 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 553 | 1 047 |
| Course statique asphalte `−44 mm` (mm) | 42,3 | 42,5 |
| Centre de roulis asphalte `−44 mm` (mm) | +73,7 | +38,9 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 203 | 702 |

Braquage en butée : **34,99° / 32,91°** (Ackermann **20,8 %**).

## Résultats dynamiques (`tarmac_metro_controls_bumps_braking_and_liftoff`)

| Essai | Unloaded (ticks) | Pitch rate (°/s) | Slip / Roulis |
|---|---|---:|---|
| France stock `−24 mm` double bosse 35 mm @ 90 km/h | `[10, 10, 12, 12]` | 12,0 | zéro talonnement |
| France stock `−24 mm` freinage dégressif | — | — | slip `1,09°`, SA F `2,37°` / R `2,58°`, norm_slip F `0,67` / R `0,63` |
| France stock `−24 mm` slalom + lever de pied | — | — | roulis `2,67°`, slip `4,74°`, yaw résiduel `0,001 rad/s` |
| France stock `−24 mm` sortie en charge (AWD `0,80`) | — | — | slip `2,88°` |
| France bas `−44 mm` double bosse 35 mm @ 90 km/h | `[9, 9, 11, 11]` | 12,3 | zéro talonnement |
| France bas `−44 mm` freinage dégressif | — | — | slip `1,12°`, SA F `2,34°` / R `2,64°`, norm_slip F `0,58` / R `0,67` |
| France bas `−44 mm` slalom + lever de pied | — | — | roulis `2,08°`, slip `5,72°`, yaw résiduel `0,034 rad/s` |
| France bas `−44 mm` sortie en charge (AWD `0,80`) | — | — | slip `3,04°` |
| Terre neutre slalom + lever de pied | — | — | slip `15,89°`, yaw résiduel `0,390 rad/s` |

## Vérification

```powershell
target\release\cmr2-import.exe --check-car metro
.\tools\Sync-Build.ps1 test --bin cmr2-import '--' metro_closes_both_trains tarmac_metro_controls metro_selects_gravel --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland metro_sound_bank_loads installed_cockpits_load_with_textures_and_steering_wheel player_cars_have_a_short_limiter_crack_and_a_full_shift_pop --ignored --nocapture
target\release\cmr2-import.exe --drive --stage finland-1 --car metro
target\release\cmr2-import.exe --drive --stage france-1 --car metro
```
