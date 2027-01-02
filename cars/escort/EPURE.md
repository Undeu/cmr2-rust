# Ford Escort Mk1 RS1600 · Épure des suspensions

Le profil représente une Ford Escort Mk1 RS1600 (Groupe 4, années 1970, propulsion moteur avant FR, 4 cylindres en ligne Cosworth BDA 16v atmosphérique) en configuration terre et kit asphalte. Les modèles 3D, le cockpit conduite à droite (RHD), les feux/échappement et la banque sonore proviennent de l’installation PC de Colin McRae Rally 2.0 (`esca1N.c3d`, `esca1.bfl`, `esca5.c3d`, `esca5.bfl`, `esc.cin`, `Sounds/Car/focus.bfl`).

## Architecture et cotes

- **Architecture authentique FR / MacPherson + pont rigide Atlas (4-link + parallélogramme de Watt).** Jambe **MacPherson** avec bras inférieur, biellette de direction et barre antiroulis à l’avant ; **pont rigide** modélisé via `trailing_arm` à axe transversal pur (`arm_pivots_mm` strictement alignés sur `X` à `Y = 15 mm`, `Z = +520 mm`) enrichi du champ optionnel **`live_axle_rc_y_mm = -135.0`** (pivot du parallélogramme de Watt Boreham sous le nez de pont) et d’une barre antiroulis arrière calibrée.
- **Évaluation technique (`trailing_arm` pur vs enrichissement `live_axle_rc_y_mm`).** Un premier essai avec deux bras tirés transversaux indépendants (`live_axle_rc_y_mm = None`) a montré ses limites sur asphalte au slalom avec lever de pied (`max_roll = 3,53°`, `max_slip = 33,28°`, `settled_yaw = 1,094 rad/s`) : en roulis, les deux roues arrière s’inclinaient avec la caisse (carrossage positif `> +3°` sur le pneu extérieur en appui) et le centre de roulis retombait à `−2,3 mm`. L’ajout minimal et optionnel `live_axle_rc_y_mm` dans `cars/schemas/suspension.schema.json`, `src/drive/suspension_profile.rs`, `src/drive/suspension.rs` et `src/drive/physics/chassis.rs` (~45 lignes, `None` sur les 7 autres véhicules → impact nul sur l’existant) couple l’inclinaison des deux roues arrière à l’essieu rigide (`φ = atan2(y_L − y_R, track)`) et place le centre de roulis à la hauteur exacte du pivot de Watt.
- **Nœuds C3D et ouvrants.** Pas de variantes de roues `L/S`. Roues `[1, 2, 4, 3]` (AVG, AVD, ARG, ARD — les nœuds arrière `3` et `4` de `esca1N.c3d` sont inversés). Le nœud **`12`** (`aesligbr`, 12 triangles d’overlays lumineux) est masqué ; le nœud `13` (`aesdbodf`, 15 triangles de carrosserie) est conservé.
- **Fond plat et échappement.** Les 6 faces pleines du plancher sur le nœud `8` (`aesdbodf`, faces `136..142`) sont remplacées dans `src/car/quirks.rs` (`trim_escort_undertray`) par un fond plat à 14 sections avec découpes de passage de roue arrière (`0,50 m`) et avant (`0,48 m`) et UV strictement dans la bande 100 % opaque sombre de `aesdbodf.dds` (`u ∈ [0,01 ; 0,09]`, `raw_v ∈ [0,59 ; 0,70]`). La face `157` du nœud `5` (`[151, 150, 149]`, `aesdbodf`, `solid_share = 0,604`) utilise la découpe alpha pour la sortie d’échappement arrière **gauche** (`exhaust_m = [0,349, -0,394, -1,982]`, cohérent avec `esc.cin` qui donne `pos_raw[2] = +0,350`).
- **Cockpit RHD (`esca5.c3d`).** Volant auto-détecté sur le nœud `6` (`X ≈ -0,359 m`, mains sur les enfants `7` et `8` supprimées), `skip_nodes = [4, 2, 3]` (`digit` sur le nœud `4`, essuie-glaces sur `2` et `3`), découpe `node_clip_rules` sur le nœud `1` (`max_z = 1,05`, retire le capot basse-def tout en gardant le plafonnier). Le levier de vitesses (nœud `5`) et l’aiguille de jauge (`aesint04`, nœud `9`) sont conservés. Pas de texture `bltmir` sur ce modèle.
- **Dimensions au neutre.** Empattement `2 482 mm`, voies AV `1 430 mm` / AR `1 430 mm`, rayons de roue `308 mm`, masse `845 kg` (`52,5 %` AV / `47,5 %` AR), hauteur du centre de gravité suspendu `440 mm`, zéro appui aérodynamique (`0 / 0 N`, `SCx = 0,78 m²`), `body_offset_m = 0,035`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie` au cran suspension `5`, `Kenya` au cran `3`), neige (`Suède`, cran `4`) et boue (`Royaume-Uni`, cran `5`). Direction de référence au cran `−1` (`steering_compliance_scale = 0,85`, `response_per_s = 16,5`).

| Réglage | Avant (MacPherson) | Arrière (Pont rigide + Watt) |
|---|---:|---:|
| Course compression / détente (mm) | 140 / 115 | 140 / 115 |
| Ressort au combiné (N/mm) | 26,0 | 22,5 |
| Compression (N·s/m) | 2 800 | 2 350 |
| Détente (N·s/m) | 3 700 | 3 100 |
| Diamètre de barre (mm) | 14,2 | 9,8 |
| Pivot Watt `live_axle_rc_y_mm` (mm) | — | −135,0 |
| Carrossage statique (°) | −1,40 | −0,20 |
| Pince statique par roue (°) | 0,00 | +0,15 |

Fenêtre hydraulique terre : `76 mm` (`22 000 N·s/m`, genou `3,1 m/s`), genoux amortisseur `0,80 / 1,60 m/s`, butée compression `24 mm` (`2,6 N/mm²`), butée détente `20 mm` (`3,0 N/mm²`).

## Kit asphalte (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, direction `−1`).

| Réglage (base) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 114 / 58 | 116 / 58 |
| Ressort au combiné (N/mm) | 34,0 | 25,0 |
| Compression (N·s/m) | 3 150 | 2 650 |
| Détente (N·s/m) | 4 550 | 3 800 |
| Diamètre de barre (mm) | 16,8 | 8,4 |
| Cale carrossage asphalte `camber_offset_deg` (°) | +0,35 | −0,25 |
| Carrossage statique total à `−24 mm` (°) | −1,80 | −0,43 |
| Cale pince `toe_in_offset_deg` (°) | +0,06 | +0,20 |

Fenêtre hydraulique asphalte : `32 mm` (`15 500 N·s/m` AV / `14 500 N·s/m` AR, genou `2,4 m/s`), genoux amortisseur `0,32 / 0,72 m/s` AV et `0,40 / 0,82 m/s` AR, butée compression `18 mm` (`2,6` AV / `2,2` AR N/mm²), butée détente `14 mm` (`2,6` AV) / `16 mm` (`2,4` AR N/mm²).

## Moteur, audio et transmission

- **Moteur.** Ford Cosworth BDA 4 cylindres en ligne 16v atmosphérique (ralenti `1 200 tr/min`, rupteur `8 800 tr/min`, inertie `0,135 kg·m²`, `turbo: false`, couple maximal `216 N·m` à `6 800 tr/min`, ~236 ch à `8 200 tr/min`). Aucun souffle turbo, aucun flutter, aucun ALS.
- **Banque sonore.** Il n’existe pas de `Sounds/Car/escort.bfl` dans l’installation PC : l’inspection de `CMR2.exe` (`0x11f044..0x11f260`) confirme que le jeu d’origine mappe l’Escort (index `13`) sur **`Sounds/Car/focus.bfl`** (`"installed_sound": "focus"`). Les offsets de boucle turbo Focus lus dans `CMR2.exe` (`0x32a8 / 2` et `0x486a / 2`, tables `0x11f2a0` / `0x11f2d8`) sont enregistrés dans `src/drive/engine_audio/bank/mod.rs` par cohérence, mais `ft-focus.wav`, `rt-focus.wav`, `chatter.wav` et `det1..4.wav` ne sont jamais joués (`turbo: false`).
- **Transmission terre.** Propulsion (`rwd`), boîte 5 rapports à crabots en H (`2,75 / 1,94 / 1,48 / 1,18 / 1,00`), rapport final `4,44`, `shift_time_s = 0,155`, `reengage_time_s = 0,055`, autobloquant arrière `[30, 0.22, 0.10]`, embrayage `340 N·m`.
- **Transmission asphalte.** Propulsion (`rwd`), boîte ZF close-ratio 5 rapports (`2,68 / 1,72 / 1,32 / 1,09 / 0,96`), rapport final `4,44`, autobloquant arrière `[42, 0.28, 0.16]`.
- **Freinage.** `brake_torque_nm = 1 650`, répartition AV `64 %` (terre) / `76 %` (asphalte), frein à main `1 350 N·m`.

## Résultats de la cinématique

Mesures issues de `escort_closes_both_trains_with_symmetry_and_ackermann` (course terre complète, couplage de roulis pont rigide, assiette asphalte France stock `−24 mm` et assiette basse `−44 mm`) :

| Mesure | Avant (MacPherson) | Arrière (Pont rigide + Watt) |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,40 | −0,20 |
| Carrossage en compression max terre (°) | −4,01 | −0,15 |
| Plage de carrossage terre (°) (amplitude) | −4,02 à +3,71 (7,73) | −0,23 à −0,15 (0,08) |
| Rapport de mouvement terre | 0,958 | 0,966 |
| Pince terre [min ; max] (plage) (°) | −0,00 [−0,05 ; +0,12] (0,17) | +0,15 [+0,15 ; +0,16] (0,01) |
| Centre de roulis terre (mm) | +95,9 | +164,9 |
| Course statique asphalte `−24 mm` (mm) | 23,0 | 24,0 |
| Carrossage statique asphalte `−24 mm` (°) | −1,80 | −0,43 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | +0,10 [+0,01 ; +0,16] | +0,35 [+0,35 ; +0,36] |
| Rapport de mouvement asphalte `−24 mm` | 0,928 | 0,967 |
| Centre de roulis asphalte `−24 mm` (mm) | +120,0 | +140,9 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 616 | 587 |
| Course statique asphalte `−44 mm` (mm) | 42,3 | 44,0 |
| Centre de roulis asphalte `−44 mm` (mm) | +73,1 | +120,9 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 271 | 330 |

Braquage en butée : **34,99° / 32,91°** (Ackermann **20,3 %**). Couplage de pont rigide vérifié : pour `[0, 0, +40, −40] mm`, les deux roues arrière s’inclinent conjointement de `atan2(0,08, 1,430) ≈ +3,20°`.

## Résultats dynamiques (`tarmac_escort_controls_bumps_braking_and_liftoff`)

| Essai | Unloaded (ticks) | Pitch rate (°/s) | Slip / Roulis |
|---|---|---:|---|
| France stock `−24 mm` double bosse 35 mm @ 90 km/h | `[9, 9, 14, 14]` | 9,7 | zéro talonnement |
| France stock `−24 mm` freinage dégressif | — | — | slip `0,80°`, SA F `2,37°` / R `2,66°`, norm_slip F `0,46` / R `0,56` |
| France stock `−24 mm` slalom + lever de pied | — | — | roulis `3,45°`, slip `5,46°`, yaw résiduel `0,211 rad/s` |
| France stock `−24 mm` sortie en charge (RWD `0,65`) | — | — | slip `7,51°` |
| France bas `−44 mm` double bosse 35 mm @ 90 km/h | `[7, 7, 14, 14]` | 10,0 | zéro talonnement |
| France bas `−44 mm` freinage dégressif | — | — | slip `0,71°`, SA F `2,28°` / R `2,52°`, norm_slip F `0,46` / R `0,54` |
| France bas `−44 mm` slalom + lever de pied | — | — | roulis `2,78°`, slip `4,82°`, yaw résiduel `0,002 rad/s` |
| France bas `−44 mm` sortie en charge (RWD `0,65`) | — | — | slip `10,75°` |
| Terre neutre slalom + lever de pied | — | — | slip `18,95°`, yaw résiduel `0,448 rad/s` |

## Vérification

```powershell
target\release\cmr2-import.exe --check-car escort
.\tools\Sync-Build.ps1 test --bin cmr2-import '--' escort_closes_both_trains tarmac_escort_controls escort_selects_gravel --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland escort_sound_bank_loads --ignored --nocapture
target\release\cmr2-import.exe --drive --stage finland-1 --car escort
target\release\cmr2-import.exe --drive --stage france-1 --car escort
```
