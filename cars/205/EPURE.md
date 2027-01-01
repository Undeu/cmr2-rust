# Peugeot 205 Turbo 16 Evo 1 · Épure des suspensions

Le profil représente une Peugeot 205 Turbo 16 Évolution 1 (Groupe B, homologation FIA B-262, spécification 1985, livrée Shell n° 2 `716 EXC 75` du châssis C11 au Monte-Carlo 1985) en configuration terre et kit asphalte. Le modèle 3D, le cockpit, les feux/échappement et la banque sonore proviennent de l’installation PC de Colin McRae Rally 2.0 (`205a1N.c3d`, `205a5.c3d`, `205.cin`, `Sounds/Car/205.bfl`).

## Architecture et cotes

- **Double triangulation avant et arrière.** Contrairement aux WRC MacPherson, la 205 T16 utilise une double triangulation (`upper_arm`) aux quatre coins avec combinés ressort-amortisseur repris sur le triangle inférieur (`damper_on_upper_arm: false`), barres antiroulis AV/AR, biellettes de direction à l’avant et biellette de pince fixe à l’arrière. Les ancrages dans `suspension.json` sont des estimations, pas des relevés d’usine.
- **Nœuds C3D et ouvrants.** Roues `[1, 2, 3, 4]` (AVG, AVD, ARG, ARD). Le nœud 13 (`ap5ligbr`, 18 triangles d’overlays lumineux) est masqué. Mapping explicite dans `car.json` (`panels.nodes`) : `carrosserie_09` → `hood`, `carrosserie_12` → `rear_wing` (évite de classer à tort les petits éléments `carrosserie_10` et `carrosserie_11` en pare-chocs arrière et hayon).
- **Fond plat et échappement.** Les 8 faces `ap5glodf` du plancher sur le nœud 8 sont remplacées dans `src/car/quirks.rs` (`trim_205_undertray`) par un fond plat à 14 sections avec échancrures de roues et UV dans la bande opaque sombre (`u ∈ [0,43 ; 0,57]`, `raw_v ∈ [0,32 ; 0,68]`). La face 98 du nœud 5 (`ap5dbodf`) utilise la découpe alpha pour la sortie d’échappement centrale.
- **Dimensions au neutre.** Empattement 2 540 mm, voies AV 1 440 mm / AR 1 450 mm, rayons de roue 315 mm, masse 940 kg (45 % AV / 55 % AR — moteur central arrière), hauteur du centre de gravité suspendu 420 mm, appui aérodynamique `35 / 95 N` à 150 km/h (`SCx = 0,68 m²`), `body_offset_m = 0,09`.

## Réglage terre · cran central

Réglage par défaut sur gravier (`Finlande`, `Grèce`, `Australie`, `Kenya`), neige (`Suède`, assiette `+10 mm`) et boue (`Royaume-Uni`). Direction de référence au cran `-1` (`119 ms`), répartition centrale **34 % AV / 66 % AR** (`max_lock_nm: 210`).

| Réglage | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 150 / 120 | 155 / 120 |
| Ressort au combiné (N/mm) | 42,0 | 55,0 |
| Compression (N·s/m) | 4 000 | 5 000 |
| Détente (N·s/m) | 5 600 | 7 000 |
| Diamètre de barre (mm) | 14,0 | 13,0 |
| Carrossage statique (°) | −1,40 | −1,50 |
| Pince statique par roue (°) | 0,00 | +0,25 |

Fenêtre hydraulique terre : `86 mm` (`28 000 N·s/m`, genou `3,2 m/s`), genoux amortisseur `0,75 / 1,55 m/s`, butée compression `24 mm` (`3,2 N/mm²`), butée détente `20 mm` (`3,8 N/mm²`).

## Kit asphalte · Tour de Corse / Sanremo (`France`, `Italie`, cartes SDK asphalte)

Activé automatiquement par `Stage::default_car_setup` (`tarmac_suspension: true`, pneus `DryTarmac`, cran `suspension = 15`, assiette `−44 mm`, `spring_scale = 1,25`, `damping_scale = 1,118`, direction `−1` = `119 ms`, boîte courte `gearing = −20` en France / `−25` en Italie). Les ancrages de triangles sont partagés avec `suspension.json` et le tarage ci-dessous est exprimé au combiné (avant facteur de cran).

| Réglage (base / effectif à `−44 mm`) | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 116 / 42 | 118 / 44 |
| Ressort au combiné (N/mm) | 64,0 / 80,0 | 88,0 / 110,0 |
| Compression (N·s/m) | 5 400 / 6 037 | 6 800 / 7 602 |
| Détente (N·s/m) | 7 600 / 8 497 | 9 600 / 10 733 |
| Diamètre de barre (mm) | 17,0 | 14,2 |
| Cale carrossage asphalte `camber_offset_deg` (°) | −0,35 | −0,15 |
| Carrossage statique total à `−44 mm` (°) | −3,05 | −2,98 |
| Pince statique totale à `−44 mm` (°) | −0,09 | +0,26 |

Fenêtre hydraulique asphalte : `26 mm` (`22 000` AV / `26 000` AR N·s/m, genou `2,5 m/s`), genoux amortisseur `0,24 / 0,60 m/s` AV et `0,28 / 0,70 m/s` AR, butée compression `16 mm` (`3,6 / 3,4 N/mm²`), butée détente `14 mm` (`3,6 N/mm²`).

Note de signe : dans `src/drive/suspension.rs`, `s.camber` stocke le carrossage négatif en positif et `apply_tarmac_setup` soustrait `camber_offset_deg` ; une valeur négative (`−0,35°` / `−0,15°`) ajoute donc du carrossage négatif.

## Moteur et transmission

- **Moteur.** XU8T 4 cylindres en ligne 1,8 L DOHC 16v turbo KKK K26 + DPV Groupe B Évo 1 (~366 ch à 7 600 tr/min, couple maximal 450 N·m à 5 300 tr/min, ralenti 1 250 tr/min, rupteur 8 200 tr/min, `turbo_spool_s = 0,30`, `turbo_decay_s = 0,28`, anti-lag `recirc_bypass`).
- **Transmission terre.** Intégrale permanente centrale-arrière (`awd`, **34 % AV / 66 % AR**, `max_lock_nm: 210`, `base_pressure: 0,18`, `throttle_gain: 0,52`, `brake_release: 0,45`, sans débrayage au frein à main). Boîte 5 rapports `2,85 / 2,02 / 1,54 / 1,22 / 0,98`, rapport final `5,10` (~195 km/h à 8 200 tr/min au neutre), différentiels AV `[20, 0.22, 0.04]` / AR `[42, 0.32, 0.09]`, embrayage `680 N·m`.
- **Transmission asphalte.** Intégrale permanente (**36 % AV / 64 % AR** via `tarmac_centre_differential`, `max_lock_nm: 145`, `base_pressure: 0,10`, `throttle_gain: 0,38`, `brake_release: 0,70`). Boîte courte 5 rapports `2,62 / 1,92 / 1,50 / 1,21 / 0,99`, rapport final `5,35` (~174 km/h en France à `gearing = −20`, ~166 km/h en Italie à `gearing = −25`), différentiels AV `[16, 0.26, 0.03]` / AR `[44, 0.36, 0.12]`.
- **Freinage.** `brake_torque_nm = 2 500`, répartition AV `55 %` (terre) / `61 %` (asphalte via `tarmac_front_brake_share`), frein à main `1 650 N·m`.

## Résultats de la cinématique

Mesures issues de `peugeot_205_closes_both_trains_with_symmetry_and_ackermann` (course terre complète et assiette asphalte France `−44 mm`) :

| Mesure | Avant | Arrière |
|---|---:|---:|
| Carrossage terre neutre (°) | −1,40 | −1,50 |
| Carrossage en compression max terre (°) | −7,83 | −8,25 |
| Plage de carrossage terre (°) | −7,83 à +0,83 | −8,25 à +0,94 |
| Rapport de mouvement terre | 0,730 | 0,729 |
| Variation max \|pince\| terre (°) | 0,03 | 0,32 (dont +0,25 statique) |
| Centre de roulis terre (mm) | +112,6 | +122,1 |
| Course statique asphalte `−44 mm` (mm) | 42,3 | 42,3 |
| Carrossage statique asphalte (°) | −3,05 | −2,98 |
| Pince statique asphalte [min, max] (°) | −0,09 [−0,11 ; −0,07] | +0,26 [+0,23 ; +0,34] |
| Rapport de mouvement asphalte | 0,739 | 0,738 |
| Centre de roulis asphalte `−44 mm` (mm) | +39,0 | +48,2 |

Braquage en butée : **31,4° / 29,8°** (Ackermann **18,7 %**).

## Vérification

```powershell
target/release/cmr2-import.exe --check-car 205
.\tools\Sync-Build.ps1 test --release --locked '--' peugeot_205_closes --nocapture
.\tools\Sync-Build.ps1 test --release --locked '--' drives_installed_sdk_cars_on_finland --ignored --nocapture
target/release/cmr2-import.exe --drive --stage france-1 --car 205
target/release/cmr2-import.exe --drive --stage finland-1 --car 205
```
