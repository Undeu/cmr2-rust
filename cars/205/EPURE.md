# Peugeot 205 Turbo 16 Evo 2 · Épure des suspensions

Le profil représente une Peugeot 205 Turbo 16 Évolution 2 (Groupe B, homologation FIA B-262) en configuration terre et kit asphalte. Le modèle 3D, le cockpit, les feux/échappement et la banque sonore proviennent de l’installation PC de Colin McRae Rally 2.0 (`205a1N.c3d`, `205a5.c3d`, `205.cin`, `Sounds/Car/205.bfl`).

## Architecture et cotes

- **Double triangulation avant et arrière.** Contrairement aux WRC MacPherson, la 205 T16 utilise une double triangulation (`upper_arm`) aux quatre coins avec combinés ressort-amortisseur repris sur le triangle inférieur (`damper_on_upper_arm: false`), barres antiroulis AV/AR, biellettes de direction à l’avant et biellette de pince fixe à l’arrière. Les ancrages dans `suspension.json` sont des estimations, pas des relevés d’usine.
- **Nœuds C3D et ouvrants.** Roues `[1, 2, 3, 4]` (AVG, AVD, ARG, ARD). Le nœud 13 (`ap5ligbr`, 18 triangles d’overlays lumineux) est masqué. Mapping explicite dans `car.json` (`panels.nodes`) : `carrosserie_09` → `hood`, `carrosserie_12` → `rear_wing` (évite de classer à tort les petits éléments `carrosserie_10` et `carrosserie_11` en pare-chocs arrière et hayon).
- **Fond plat et échappement.** Les 8 faces `ap5glodf` du plancher sur le nœud 8 sont remplacées dans `src/car/quirks.rs` (`trim_205_undertray`) par un fond plat à 14 sections avec échancrures de roues et UV dans la bande opaque sombre (`u ∈ [0,43 ; 0,57]`, `raw_v ∈ [0,32 ; 0,68]`). La face 98 du nœud 5 (`ap5dbodf`) utilise la découpe alpha pour la sortie d’échappement centrale.
- **Dimensions au neutre.** Empattement 2 540 mm, voies AV 1 440 mm / AR 1 450 mm, rayons de roue 315 mm, masse 910 kg (43 % AV / 57 % AR — moteur central arrière), hauteur du centre de gravité suspendu 410 mm, `body_offset_m = 0,09`.

## Réglage terre · cran central

| Réglage | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 150 / 120 | 155 / 120 |
| Ressort au combiné (N/mm) | 42,0 | 52,0 |
| Compression (N·s/m) | 2 800 | 3 400 |
| Détente (N·s/m) | 3 900 | 4 700 |
| Diamètre de barre (mm) | 14,5 | 14,0 |
| Carrossage statique (°) | −1,50 | −1,70 |
| Pince statique par roue (°) | 0,00 | +0,20 |

## Kit asphalte · cran central

| Réglage | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 112 / 60 | 115 / 60 |
| Ressort au combiné (N/mm) | 60,0 | 72,0 |
| Compression (N·s/m) | 3 700 | 4 300 |
| Détente (N·s/m) | 5 400 | 6 200 |
| Diamètre de barre (mm) | 16,0 | 15,2 |
| Carrossage statique total (°) | −2,70 | −2,70 |
| Pince statique par roue (°) | −0,05 | +0,30 |

## Moteur et transmission

- **Moteur.** XU8T 4 cylindres en ligne 1,8 L DOHC 16v turbo Groupe B Évo 2 (~495 ch à 7 600 tr/min, couple maximal 510 N·m à 5 700 tr/min, ralenti 1 300 tr/min, rupteur 8 500 tr/min, `turbo_spool_s = 0,34`, `turbo_decay_s = 0,30`, anti-lag `recirc_bypass`).
- **Transmission.** Intégrale permanente centrale-arrière (`awd`, répartition de base **34 % AV / 66 % AR** via `centre_differential.front_torque_share: 0.34`, couplage visqueux `max_lock_nm: 195`, sans débrayage au frein à main). Boîte 5 rapports `2,92 / 2,06 / 1,56 / 1,24 / 1,00`, rapport final `4,65` (terre) / `4,30` (asphalte), différentiels AV `[24, 0.24, 0.05]` / `[22, 0.28, 0.04]`, AR `[46, 0.34, 0.10]` / `[50, 0.38, 0.10]`.
- **Freinage.** `brake_torque_nm = 2 900`, répartition AV `58 %`, frein à main `1 650 N·m`.

## Résultats de la cinématique

Mesures issues de `peugeot_205_closes_both_trains_with_symmetry_and_ackermann` (course terre complète) :

| Mesure | Avant | Arrière |
|---|---:|---:|
| Carrossage neutre (°) | −1,50 | −1,70 |
| Carrossage en compression max (°) | −6,67 | −6,71 |
| Plage de carrossage (°) | −6,67 à −0,62 | −6,71 à −1,00 |
| Rapport de mouvement au neutre | 0,749 | 0,754 |
| Variation max \|pince\| (°) | 0,36 | 0,40 |

Braquage en butée : **31,1° / 29,4°** (Ackermann **20,5 %**).

## Vérification

```powershell
target/release/cmr2-import.exe --check-car 205
.\tools\Sync-Build.ps1 test --release --locked -- peugeot_205_closes --nocapture
.\tools\Sync-Build.ps1 test --release --locked -- drives_installed_sdk_cars_on_finland --ignored --nocapture
target/release/cmr2-import.exe --drive --car 205
```
