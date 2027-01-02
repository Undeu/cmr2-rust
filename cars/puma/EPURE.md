# Ford Puma Super 1600 · Épure des suspensions

Le profil représente une Ford Puma Super 1600 (JWRC / S1600, traction avant `fwd`, 4 cylindres en ligne Ford Zetec-SE 1,6 L 16v atmosphérique à haut régime `9 000 tr/min`) en configuration terre et kit asphalte. Les modèles 3D, les variantes de roues (`puma1L` / `puma1S`), le cockpit conduite à gauche (LHD) et les feux/échappement proviennent de l’installation PC de Colin McRae Rally 2.0 (`puma1N.c3d`, `puma1.bfl`, `puma5.c3d`, `puma5.bfl`, `pum.cin`). La banque sonore est reprise de `Sounds/Car/focus.bfl` (mappage natif `CMR2.exe` index `12`, sans turbo).

## Architecture et cotes

- **Architecture authentique FWD / MacPherson + essieu déformable (twist-beam).** Jambe **MacPherson** avec triangle inférieur, biellette de direction et barre antiroulis à l’avant ; **essieu déformable arrière** modélisé via `trailing_arm` à axe transversal pur (`arm_pivots_mm` alignés sur `X` à `Y = −15 mm`, `Z = +430 mm`) avec `live_axle_rc_y_mm = -140.0` (couplage de roulis des deux roues arrière via `φ = atan2(y_L − y_R, track)`) et barre de torsion arrière (`outer_diameter_mm = 14,0 mm` terre / `13,5 mm` asphalte).
- **Nœuds C3D, vitres et ouvrants.** Roues **`[1, 2, 4, 3]`** (AVG, AVD, ARG, ARD — les nœuds arrière `3` et `4` de `puma1N.c3d`, `puma1L.c3d` et `puma1S.c3d` sont inversés), variantes `puma1L` (asphalte) et `puma1S` dans `puma1.bfl`. Le nœud **`13`** (`afpligbr`, 34 triangles d’overlays lumineux) est masqué. La texture vitre externe étant nommée **`afpgladf`** (au lieu de `*glodf`), le suffixe `gladf` est pris en charge dans `src/drive/scene/car_mesh.rs` (`alpha_for_material`) et `src/drive/scene/cockpit.rs` (`build_cockpit_glass_parts`) : en vue cockpit, le pare-brise `afpgladf` utilise une vitre teintée unie (`color_u8!(48, 72, 70, 26)`) légèrement reculée derrière les montants A/pavillon (`p.z += 0.08` au total) pour éviter la fente de ciel bleu et le rendu déformé du bandeau gris/blanc tourné à 90° dans `afpgladf.dds`.
- **Fond plat et échappement.** Les 6 faces pleines du plancher sur le nœud `8` (`afpdbodf`, faces `151..157`) sont remplacées dans `src/car/quirks.rs` (`trim_puma_undertray`) par un fond plat à 15 sections resserrées sous les boucliers arrondis (arrière `-1,7846 m / 0,56 m`, avant `1,62 m / 0,76 m`, `1,78 m / 0,60 m`, `1,94 m / 0,25 m`) avec découpes de passage de roue arrière (`0,51 m`) et avant (`0,48 m`), UV strictement dans la bande 100 % opaque sombre de `afpdbodf.dds` (`u ∈ [0,05 ; 0,45]`, `raw_v ∈ [0,315 ; 0,405]`). La face `44` du nœud `5` (`[52, 51, 50]`, `afpdbodf`, `solid_share = 0,547`) utilise la découpe alpha pour la sortie d’échappement arrière **droite** (`exhaust_m = [-0,365, -0,529, -1,800]`).
- **Cockpit LHD (`puma5.c3d`).** Volant auto-détecté sur le nœud `10` (`origin = [+0,371, +0,193, +0,268]`, mains sur les enfants `11` et `12` supprimées), `skip_nodes = [5, 2, 3]` (`digit` sur le nœud `5`, essuie-glaces sur `2` et `3`), `skip_textures = ["bltmir"]`, découpe `node_clip_rules` sur `node 1` (`max_z = 1,05`) et `node 4` (`abs_x_and_max_y = [0,58, 0,40]`, `min_y = 0,45`).
- **Dimensions au neutre.** Empattement `2 447 mm`, voies AV `1 482 mm` / AR `1 436 mm`, rayons de roue `311 mm`, masse `960 kg` (`61 %` AV / `39 %` AR), hauteur du centre de gravité suspendu `430 mm`, inerties `[1 120, 1 300, 385] kg·m²`, appui aéro `45 / 95 N` @ 150 km/h (`SCx = 0,72 m²`), `body_offset_m = 0,06`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie` au cran suspension `5`, `Kenya` au cran `3`), neige (`Suède`, cran `4`) et boue (`Royaume-Uni`, cran `5`). Direction de référence au cran `−1` (`steering_compliance_scale = 0,82`, `response_per_s = 17,5`).

| Réglage | Avant (MacPherson) | Arrière (Essieu déformable) |
|---|---:|---:|
| Course compression / détente (mm) | 145 / 115 | 145 / 115 |
| Ressort au combiné (N/mm) | 28,0 | 23,0 |
| Compression (N·s/m) | 3 100 | 2 450 |
| Détente (N·s/m) | 4 100 | 3 300 |
| Diamètre de barre (mm) | 15,0 | 14,0 |
| Centre de roulis déformable `live_axle_rc_y_mm` (mm) | — | −140,0 |
| Carrossage statique (°) | −1,50 | −1,20 |
| Pince statique par roue (°) | −0,05 | +0,25 |

Fenêtre hydraulique terre : `76 mm` (`22 000 N·s/m`, genou `3,1 m/s`), genoux amortisseur `0,80 / 1,60 m/s`, butée compression `24 mm` (`2,6 N/mm²`), butée détente `20 mm` (`3,0 N/mm²`).

## Kit asphalte (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, direction `−1`).

| Réglage (base) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 114 / 58 | 116 / 58 |
| Ressort au combiné (N/mm) | 39,0 | 24,5 |
| Compression (N·s/m) | 3 800 | 2 650 |
| Détente (N·s/m) | 5 400 | 3 750 |
| Diamètre de barre (mm) | 17,5 | 13,5 |
| Cale carrossage asphalte `camber_offset_deg` (°) | +0,45 | −0,35 |
| Carrossage statique total à `−24 mm` (°) | −1,80 | −1,53 |
| Cale pince `toe_in_offset_deg` (°) | −0,05 | +0,15 |

Le ressort arrière asphalte a été ramené de `30,0` à `24,5 N/mm` (avec amortisseurs `2 650 / 3 750 N·s/m` et barre `13,5 mm`) afin de maintenir la précontrainte en détente sur la caisse légère (`39 %` AR) à l’assiette basse `−44 mm` (`41 N → 323 N` à `0 mm`).

Fenêtre hydraulique asphalte : `32 mm` (`16 500 N·s/m` AV / `15 000 N·s/m` AR, genou `2,4 m/s`), genoux amortisseur `0,32 / 0,72 m/s` AV et `0,40 / 0,82 m/s` AR, butée compression `18 mm` (`2,8` AV / `2,4` AR N/mm²), butée détente `14 mm` (`2,8` AV) / `16 mm` (`2,6` AR N/mm²).

## Moteur, audio et transmission

- **Moteur.** Ford 1,6 L Zetec-SE 16v Super 1600 atmosphérique (ralenti `1 300 tr/min`, rupteur `9 000 tr/min`, inertie `0,115 kg·m²`, `turbo: false`, couple maximal `195 N·m` à `7 000 tr/min`, ~213 ch à `8 500 tr/min`). Aucun souffle turbo, aucun flutter, aucun ALS.
- **Banque sonore.** `Sounds/Car/focus.bfl` (`"installed_sound": "focus"`), correspondant au mappage natif de la Puma dans `CMR2.exe` (index `12`), exploitée sans suralimentation (`turbo: false`).
- **Transmission terre.** Traction avant (`fwd`), boîte séquentielle 6 rapports à crabots (`2,92 / 2,20 / 1,73 / 1,41 / 1,18 / 1,00`), rapport final `5,75`, `shift_time_s = 0,075`, `reengage_time_s = 0,025`, embrayage `340 N·m`, autobloquant avant `[32, 0.28, 0.08]`.
- **Transmission asphalte.** Traction avant (`fwd`), boîte séquentielle 6 rapports (`2,75 / 2,10 / 1,68 / 1,38 / 1,16 / 1,00`), rapport final `5,55`, autobloquant avant `[42, 0.32, 0.10]`.
- **Freinage.** `brake_torque_nm = 1 950`, répartition AV `70 %` (terre) / `76 %` (asphalte), frein à main `1 550 N·m`.

## Résultats de la cinématique

Mesures issues de `puma_closes_both_trains_with_symmetry_and_ackermann` :

| Mesure | Avant (MacPherson) | Arrière (Essieu déformable) |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,50 | −1,20 |
| Carrossage en compression max terre (°) | −4,08 | −1,04 |
| Plage de carrossage terre (°) (amplitude) | −4,12 à +3,61 (7,73) | −1,23 à −1,04 (0,18) |
| Rapport de mouvement terre | 0,958 | 0,965 |
| Pince terre [min ; max] (plage) (°) | −0,05 [−0,13 ; +0,07] (0,19) | +0,25 [+0,25 ; +0,27] (0,02) |
| Centre de roulis terre (mm) | +99,4 | +164,3 |
| Course statique asphalte `−24 mm` (mm) | 23,0 | 24,0 |
| Carrossage statique asphalte `−24 mm` (°) | −1,80 | −1,53 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | −0,06 [−0,15 ; 0,00] | +0,40 [+0,40 ; +0,42] |
| Rapport de mouvement asphalte `−24 mm` | 0,928 | 0,966 |
| Centre de roulis asphalte `−24 mm` (mm) | +124,9 | +140,3 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 1 113 | 575 |
| Course statique asphalte `−44 mm` (mm) | 42,3 | 44,0 |
| Centre de roulis asphalte `−44 mm` (mm) | +76,2 | +120,3 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 714 | 323 |

Braquage en butée : **35,04° / 32,86°** (Ackermann **20,2 %**). Couplage d’essieu déformable vérifié : pour `[0, 0, +40, −40] mm`, les deux roues arrière s’inclinent conjointement de `atan2(0,08, 1,436) ≈ +3,19°`.

## Résultats dynamiques (`tarmac_puma_controls_bumps_braking_and_liftoff`)

| Essai | Unloaded (ticks) | Pitch rate (°/s) | Slip / Roulis |
|---|---|---:|---|
| France stock `−24 mm` double bosse 35 mm @ 90 km/h | `[7, 7, 14, 14]` | 9,2 | zéro talonnement |
| France stock `−24 mm` freinage dégressif | — | — | slip `0,37°`, SA F `1,97°` / R `1,29°`, norm_slip F `0,43` / R `0,34` |
| France stock `−24 mm` slalom + lever de pied | — | — | roulis `2,94°`, slip `1,16°`, yaw résiduel `0,000 rad/s` |
| France stock `−24 mm` sortie en charge (FWD `0,80`) | — | — | slip `0,79°` |
| France bas `−44 mm` double bosse 35 mm @ 90 km/h | `[5, 5, 14, 14]` | 9,6 | zéro talonnement |
| France bas `−44 mm` freinage dégressif | — | — | slip `0,41°`, SA F `1,91°` / R `1,19°`, norm_slip F `0,43` / R `0,34` |
| France bas `−44 mm` slalom + lever de pied | — | — | roulis `2,39°`, slip `1,15°`, yaw résiduel `0,000 rad/s` |
| France bas `−44 mm` sortie en charge (FWD `0,80`) | — | — | slip `0,82°` |
| Terre neutre slalom + lever de pied | — | — | slip `1,14°`, yaw résiduel `0,000 rad/s` |

## Vérification

```powershell
target\release\cmr2-import.exe --check-car puma
.\tools\Sync-Build.ps1 test --bin cmr2-import '--' puma_closes_both_trains tarmac_puma_controls puma_selects_gravel --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland installed_sdk_exhaust_masks_remove_the_transparent_corners installed_cockpits_load_with_textures_and_steering_wheel puma_sound_bank_loads_without_turbo_boost player_cars_have_a_short_limiter_crack_and_a_full_shift_pop --ignored --nocapture
target\release\cmr2-import.exe --drive --stage finland-1 --car puma
target\release\cmr2-import.exe --drive --stage france-1 --car puma
```
