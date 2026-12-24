# Subaru Impreza WRC 2000 · Épure des suspensions

Le profil représente une Subaru Impreza S6 WRC 2000 (GC8, homologation FIA A-5584) en configuration terre et kit asphalte. Les modèles 3D, les variantes de roues, le cockpit et la banque sonore Boxer proviennent de l’installation PC de Colin McRae Rally 2.0 (`suba1N.c3d`, `suba1L.c3d`, `suba1S.c3d`, `suba5.c3d`, `sub.cin`, `Sounds/Car/subaru.bfl`).

## Architecture et cotes

- **Avant et arrière.** Jambe MacPherson avec bras inférieur, barre antiroulis et biellette de direction à l’avant / tirant de pince à l’arrière. Les ancrages dans `suspension.json` sont dérivés de l’architecture WRC 2000 et restent des estimations, pas des relevés d’usine.
- **Ordre des nœuds roues.** Comme la Mini, les roues arrière sont inversées dans `suba1N`/`L`/`S` (`wheels: [1, 2, 4, 3]` pour AVG, AVD, ARG, ARD).
- **Overlays lumineux masqués.** Le nœud 13 (`asiligbr`, 38 triangles) est masqué ; le nœud 14 (`asidbodf`/`asiunddf`) est conservé.
- **Dimensions au neutre.** Empattement 2 520 mm (modèle PC brut : 2 505 mm), voies AV/AR 1 478 mm (pneus 290 mm terre/asphalte, 174 mm neige ; ailes ±885 mm), masse 1 230 kg (56 % AV / 44 % AR), hauteur du centre de gravité suspendu 430 mm (moteur Boxer bas).

## Réglage terre · cran central

| Réglage | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 145 / 125 | 150 / 120 |
| Ressort au combiné (N/mm) | 38,0 | 33,5 |
| Compression (N·s/m) | 4 100 | 3 400 |
| Détente (N·s/m) | 5 450 | 4 700 |
| Diamètre de barre (mm) | 15,2 | 14,4 |
| Carrossage statique (°) | −1,60 | −1,25 |
| Pince statique par roue (°) | 0,00 | +0,10 |

## Kit asphalte · cran central

| Réglage | Avant | Arrière |
|---|---:|---:|
| Course compression / détente (mm) | 114 / 56 | 116 / 56 |
| Ressort au combiné (N/mm) | 47,0 | 44,0 |
| Compression (N·s/m) | 4 550 | 4 300 |
| Détente (N·s/m) | 6 650 | 6 950 |
| Diamètre de barre (mm) | 15,8 | 15,2 |
| Carrossage statique (°) | −2,15 | −2,35 |
| Pince statique par roue (°) | +0,15 | +0,10 |

## Moteur et transmission

- **Moteur.** Boxer 4 cylindres 2,0 L turbo WRC 2000 (ralenti 1 100 tr/min, rupteur 7 500 tr/min, couple maximal estimé à 490 N·m à 3 500 tr/min).
- **Banque sonore.** `Sounds/Car/subaru.bfl` utilise le préfixe interne `sub` (`fs-sub.wav`..`rt-sub.wav`), résolu automatiquement dans `AudioSource::Installed`.
- **Transmission.** Intégrale permanente (`awd`), boîte séquentielle 6 rapports Prodrive S6 P2000 avec deux presets calibrés sur la plage de vitesses CMR2. **Terre** : `3,077 / 2,188 / 1,737 / 1,450 / 1,227 / 1,043` (1re–2e courtes `40/13`, `35/16` ; 3e–6e homologuées), rapport final `5,65`, différentiels AV `[20, 0.22, 0.06]`, AR `[38, 0.28, 0.10]`. **Asphalte** : rapports homologués Prodrive `2,923 / 2,125 / 1,737 / 1,450 / 1,227 / 1,043` (`38/13`, `34/16`, `33/19`, `29/20`, `27/22`, `24/23`), rapport final `6,55`, différentiels AV `[18, 0.26, 0.03]`, AR `[42, 0.32, 0.08]`.

## Vérification

```powershell
target/release/cmr2-import.exe --check-car impreza
cargo test --release --locked --features acoustics impreza_closes -- --nocapture
cargo test --release --locked --features acoustics drives_installed_sdk_cars_on_finland -- --ignored
target/release/cmr2-import.exe --drive --car impreza
```
