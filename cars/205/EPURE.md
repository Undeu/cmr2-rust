# Peugeot 205 Turbo 16 Evo 1 · Épure des suspensions

Le profil représente une Peugeot 205 Turbo 16 Évolution 1 (Groupe B, homologation FIA B-262, spécification 1985, livrée Shell n° 2 `716 EXC 75` du châssis C11 au Monte-Carlo 1985) en configuration terre et kit asphalte. Le modèle 3D, le cockpit, les feux/échappement et la banque sonore proviennent de l’installation PC de Colin McRae Rally 2.0 (`205a1N.c3d`, `205a5.c3d`, `205.cin`, `Sounds/Car/205.bfl`).

## Architecture et cotes

- **Double triangulation avant et arrière.** Contrairement aux WRC MacPherson, la 205 T16 utilise une double triangulation (`upper_arm`) aux quatre coins avec combinés ressort-amortisseur repris sur le triangle inférieur (`damper_on_upper_arm: false`), barres antiroulis AV/AR, biellettes de direction à l’avant et biellette de pince fixe à l’arrière. Les ancrages dans `suspension.json` sont des estimations, pas des relevés d’usine.
- **Nœuds C3D et ouvrants.** Roues `[1, 2, 3, 4]` (AVG, AVD, ARG, ARD). Le nœud 13 (`ap5ligbr`, 18 triangles d’overlays lumineux) est masqué. Mapping explicite dans `car.json` (`panels.nodes`) : `carrosserie_09` → `hood`, `carrosserie_12` → `rear_wing` (évite de classer à tort les petits éléments `carrosserie_10` et `carrosserie_11` en pare-chocs arrière et hayon).
- **Fond plat et échappement.** Les 8 faces `ap5glodf` du plancher sur le nœud 8 sont remplacées dans `src/car/quirks.rs` (`trim_205_undertray`) par un fond plat à 14 sections avec échancrures de roues et UV dans la bande opaque sombre (`u ∈ [0,43 ; 0,57]`, `raw_v ∈ [0,32 ; 0,68]`). La face 98 du nœud 5 (`ap5dbodf`) utilise la découpe alpha pour la sortie d’échappement centrale.
- **Dimensions au neutre.** Empattement 2 540 mm, voies AV 1 440 mm / AR 1 450 mm, rayons de roue 315 mm, masse 940 kg (45 % AV / 55 % AR — moteur central arrière), hauteur du centre de gravité suspendu 420 mm, appui aérodynamique `35 / 95 N` à 150 km/h (`SCx = 0,68 m²`), `body_offset_m = 0,09`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie`, `Kenya`), neige (`Suède`, assiette `+10 mm`) et boue (`Royaume-Uni`). Direction de référence au cran `-1` (`119 ms`, `steering_compliance_scale = 0,88`, `response_per_s = 16,0`), répartition centrale **36 % AV / 64 % AR** (`max_lock_nm: 210`, `base_pressure: 0,24`, `brake_release: 0,30`). Pivots inférieurs arrière abaissés à `−88 / −80 mm` (`link_inboard_mm: [−414, −39,5, −136]`) pour conserver `RC_AV > RC_AR` avec un bump-steer minimal.

| Réglage | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 150 / 120 | 155 / 120 |
| Ressort au combiné (N/mm) | 37,0 | 39,0 |
| Compression (N·s/m) | 3 800 | 4 100 |
| Détente (N·s/m) | 4 600 | 5 000 |
| Diamètre de barre (mm) | 16,5 | 9,6 |
| Carrossage statique (°) | −1,20 | −1,80 |
| Pince statique par roue (°) | +0,05 | +0,42 |

Fenêtre hydraulique terre : `86 mm` (`24 000 N·s/m`, genou `3,2 m/s`), genoux amortisseur `0,90 / 1,55 m/s`, butée compression `24 mm` (`2,8 N/mm²`), butée détente `20 mm` (`3,6 N/mm²`).

## Kit asphalte · Tour de Corse / Sanremo (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 10`, assiette `−24 mm`, `spring_scale = 1,167`, `damping_scale = 1,080`, direction `−1` = `119 ms`, boîte courte `gearing = −20` en France / `−25` en Italie). Les ancrages de triangles sont partagés avec `suspension.json` et le tarage ci-dessous est exprimé au combiné (avant et après facteur de cran).

| Réglage (base / effectif à `−24 mm`) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 120 / 62 | 122 / 64 |
| Ressort au combiné (N/mm) | 40,0 / 46,7 | 44,0 / 51,3 |
| Compression (N·s/m) | 4 600 / 4 968 | 4 800 / 5 184 |
| Détente (N·s/m) | 5 500 / 5 940 | 5 800 / 6 264 |
| Diamètre de barre (mm) | 19,2 | 11,2 |
| Cale carrossage asphalte `camber_offset_deg` (°) | −0,20 | −0,20 |
| Carrossage statique total à `−24 mm` (°) | −2,07 | −2,63 |
| Pince statique totale à `−24 mm` (°) | +0,09 | +0,49 |

Fenêtre hydraulique asphalte : `34 mm` (`18 000 N·s/m`) AV et `36 mm` (`20 000 N·s/m`) AR (genou `2,5 m/s`), genoux amortisseur `0,70 / 1,10 m/s` AV et `0,75 / 1,15 m/s` AR, butée compression `20 mm` (`2,8` AV / `2,6` AR N/mm²), butée détente `16 mm` (`3,0 N/mm²`).

Note de signe : dans `src/drive/suspension.rs`, `s.camber` stocke le carrossage négatif en positif et `apply_tarmac_setup` soustrait `camber_offset_deg` ; une valeur négative (`−0,20°` / `−0,20°`) ajoute donc du carrossage négatif. Cale pince arrière `toe_in_offset_deg = +0,08°` pour conserver `+0,49°` total sur asphalte.

## Moteur et transmission

- **Moteur.** XU8T 4 cylindres en ligne 1,8 L DOHC 16v turbo KKK K26 + DPV Groupe B Évo 1 (~366 ch à 7 600 tr/min, couple maximal 450 N·m à 5 300 tr/min, ralenti 1 250 tr/min, rupteur 8 200 tr/min, `turbo_spool_s = 0,30`, `turbo_decay_s = 0,28`, anti-lag `recirc_bypass` avec `engine_brake_reduction = 0,32`).
- **Transmission terre.** Intégrale permanente centrale-arrière (`awd`, **36 % AV / 64 % AR**, `max_lock_nm: 210`, `base_pressure: 0,24`, `throttle_gain: 0,48`, `brake_release: 0,30`, sans débrayage au frein à main). Boîte 5 rapports `2,85 / 2,02 / 1,54 / 1,22 / 0,98`, rapport final `5,10` (~195 km/h à 8 200 tr/min au neutre), différentiels AV `[20, 0.22, 0.04]` / AR `[48, 0.32, 0.22]`, embrayage `680 N·m`.
- **Transmission asphalte.** Intégrale permanente (**40 % AV / 60 % AR** via `tarmac_centre_differential`, `max_lock_nm: 175`, `base_pressure: 0,26`, `throttle_gain: 0,40`, `brake_release: 0,30`). Boîte courte 5 rapports `2,62 / 1,92 / 1,50 / 1,21 / 0,99`, rapport final `5,35` (~174 km/h en France à `gearing = −20`, ~166 km/h en Italie à `gearing = −25`), différentiels AV `[16, 0.26, 0.03]` / AR `[50, 0.34, 0.24]`.
- **Freinage.** `brake_torque_nm = 2 400`, répartition AV `58 %` (terre) / `64 %` (asphalte via `tarmac_front_brake_share`), frein à main `1 650 N·m`.

## Résultats de la cinématique

Mesures issues de `peugeot_205_closes_both_trains_with_symmetry_and_ackermann` (course terre complète, assiette asphalte France stock `−24 mm` et assiette basse `−44 mm`) :

| Mesure | Avant | Arrière |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,20 | −1,60 |
| Carrossage en compression max terre (°) | −7,63 | −7,95 |
| Plage de carrossage terre (°) | −7,63 à +1,03 | −7,95 à +0,45 |
| Rapport de mouvement terre | 0,730 | 0,734 |
| Pince terre [min ; max] (plage) (°) | +0,05 [+0,02 ; +0,07] (0,05) | +0,35 [+0,33 ; +0,40] (0,07) |
| Centre de roulis terre (mm) | +112,4 | +107,6 |
| Course statique asphalte `−24 mm` (mm) | 23,1 | 23,2 |
| Carrossage statique asphalte `−24 mm` (°) | −2,07 | −2,63 |
| Pince statique asphalte `−24 mm` [min ; max] (°) | +0,09 [+0,07 ; +0,12] | +0,49 [+0,48 ; +0,51] |
| Rapport de mouvement asphalte `−24 mm` | 0,734 | 0,738 |
| Centre de roulis asphalte `−24 mm` (mm) | +71,7 | +66,7 |
| Force ressort en détente `−20 mm` (`−24 mm`) (N) | 840 | 1 171 |
| Centre de roulis asphalte `−44 mm` (mm) | +38,7 | +33,3 |
| Force ressort à `0 mm` (`−44 mm`) (N) | 600 | 904 |

Braquage en butée : **31,3° / 29,9°** (Ackermann **17,5 %**).

## Vérification

```powershell
target/release/cmr2-import.exe --check-car 205
.\tools\Sync-Build.ps1 test --release --locked '--' peugeot_205_closes --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland --ignored --nocapture
target/release/cmr2-import.exe --drive --stage france-1 --car 205
target/release/cmr2-import.exe --drive --stage finland-1 --car 205
```
