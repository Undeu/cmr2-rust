# Colin McRae Rally 2.0 — Moteur & Remaster en Rust

Réimplémentation native en **Rust (édition 2024)** du moteur de *Colin McRae Rally 2.0*, lisant en lecture seule les archives de l'édition PC (`CMPR`, `BFL`, `C3D`, `HPC`, `CAT`, `MS-ADPCM`).

## Avertissement légal & licence

- **Aucun asset du jeu original n'est inclus dans ce dépôt** (ni modèles 3D, ni textures, ni pistes, ni sons, ni cinématiques). Une installation PC légale de *Colin McRae Rally 2.0* est indispensable pour exécuter le jeu et la plupart des modes de roulage.
- **Aucune licence open-source n'est accordée (tous droits réservés).** Ce dépôt est public uniquement pour le suivi de développement technique ; aucune autorisation de redistribution, réutilisation ou exploitation commerciale n'est concédée.
- *Colin McRae Rally 2.0* appartient à Codemasters / Electronic Arts. Projet indépendant et non affilié.
- **Assets célestes externes :** aucun fichier audio ni image n'est versionné dans ce dépôt. Les textures célestes optionnelles (`data/moon_albedo.jpg`, `data/milky_way_gal.jpg`, NASA SVS, domaine public) se génèrent localement via `tools/prepare_celestial_assets.py`. Le catalogue `data/stars_bsc5.bin` dérive du *Yale Bright Star Catalog* (BSC5, domaine public).

---

## Architecture et fonctionnalités

### Rendu GPU (`src/gfx/`, `wgpu 31` + `winit 0.30`)
- **Backend DirectX 12** (`FXC` SM 5.0, zéro DLL DXC externe) avec repli Vulkan et filtrage des adaptateurs logiciels (WARP).
- **Pipeline HDR linéaire `Rgba16Float`** (MSAA 4× scène 3D, 1× rétroviseurs temps réel) et tonemapping Khronos PBR Neutral.
- **Sortie dual-mode SDR / HDR scRGB natif** (`Rgba16Float` + `ExtendedSrgbLinear`, détection matérielle automatique, réglages live dans `Page::Hdr` et variables `CMR2_HDR*`).
- **Reflets Ray Tracing matériels optionnels** (`scene3d_rt.wgsl`), ombres en cascade CSM 2×2048² et rendu de route mouillée.
- **Chaîne optique HDR & cinéma** : adaptation oculaire, bloom 6 mips, *lens flare*, profondeur de champ, flou de mouvement reprojeté, gouttes sur lentille et *heat haze* d'échappement — réglables en direct avec `Home` (`Documents\My Games\Colin McRae Rally 2 Remaster\Config\lens-tuning.json`).
- **Atmosphère physique 24 h & astronomie WRC 2000** : diffusion Rayleigh + Mie + Ozone (`sky_lut.wgsl`, `sky.wgsl`), calendrier WRC 2000 (`data/championship_2000.json`), catalogue BSC5, Soleil/Lune/planètes à taille angulaire exacte, Voie lactée et bascule Soleil → Lune pour les ombres nocturnes.
- **Particules & fumées volumétriques** : gravier, terre, boue, projections d'eau (6 cm / 22 cm), neige, pluie, échappement et dégâts.

### Physique, suspensions et dégâts (`src/drive/`)
- **Boucle physique fixe 120 Hz** interpolée (châssis, roues, caméra, ombres, télémétrie) et replay automatique en fin de spéciale.
- **Pneus & transmission** : loi combinée SCTM commune aux deux essieux sur le maillage HPC, AWD/RWD/FWD, boîtes jusqu'à 6 rapports et différentiels réglables.
- **Épures de suspension réalistes** : solveur cinématique MacPherson, double triangle (`upper_arm`) et triangle inversé (`inverted_arm`) configurés en millimètres (`cars/*/suspension.json`), avec butées hydrauliques. Profils : `206` (terre & asphalte), `impreza` ([épure](cars/impreza/EPURE.md)), `lancer` ([épure](cars/lancer/EPURE.md)), `stratos` ([épure](cars/stratos/EPURE.md)), `mini` ([épure](cars/mini/EPURE.md)).
- **Collisions, dégâts & tissu** : déformation de coque énergétique (modèle Campbell), dégâts mécaniques réparables à l'assistance, bris de vitres, ouvrants articulés/arrachables et simulation de tissu pour les banderoles (`src/drive/cloth/`).

### Audio spatialisé (`src/drive/engine_audio/`) & manettes
- **Steam Audio intégré par défaut** (`audionimbus`) : occlusion et jusqu'à 12 rebonds sur le terrain HPC et le décor solide (moteur, échappement, 4 pneus, impacts) + réverbération diffuse.
- **Sortie Windows WASAPI pure** (sans `cpal`, `WAVEFORMATEXTENSIBLE` 5.1 / 7.1 + repli stéréo).
- **Manettes et volants** via `sdl3` compilé statiquement.

### Formats PC, interface & SDK
- **Crate `crates/cmr2-formats`** : lecture autonome `CMPR`, `BFL` et décodage `MS-ADPCM`.
- **Frontend complet** (`src/frontend/`) : menus, aire de service (**Info. → Réglage → Réparation → Exécuter → Fin**), fin de spéciale avec intermédiaires et replay ; spéciales PC data-driven (`data/stages_meta.json`, `data/stage_surfaces.json`), jouables via `--drive` (Finlande 1, France 1 asphalte, Suède 1 neige) et dans les menus du jeu.
- **SDK Map & Voitures** : création, validation et roulage via Blender ou spécification déclarative JSON/GPX, génération auto des notes copilote et boucle de test-drive `F9`.

---

## Organisation du dépôt

| Chemin | Rôle |
|---|---|
| `src/` | Sources du moteur : `drive/` (physique, `race_loop.rs`, `engine_audio/`, `scene/vehicle_lights/`, dégâts, ciel, effets), `gfx/` (`wgpu`, HDR, RT, shaders WGSL), `frontend/` (menus, service, course), `storage.rs` (chemins `My Games`) |
| `crates/cmr2-formats/` | Crate autonome de parsing des formats PC (`CMPR`, `BFL`, `MS-ADPCM` et `wrap_pcm_wav`) |
| `cars/` | Profils véhicules (`205`, `206`, `impreza`, `lancer`, `stratos`, `mini`), schémas JSON et dossiers `EPURE.md` |
| `maps/schemas/` | Schéma JSON du format de spéciale SDK (`stage.schema.json`) |
| `data/` | Calendrier WRC 2000, métadonnées et surfaces des spéciales (`stages_meta.json`, `stage_surfaces.json`), catalogue d'étoiles `stars_bsc5.bin` |
| `tools/` | Validation (`Check-Repo.ps1`), synchro build (`Sync-Build.ps1`), revue (`Run-Review.ps1`), build démo (`Build-Demo.ps1`), SDK Python (`map_sdk.py`, `car_sdk.py`), assets célestes et tests Python |

---

## Prérequis et compilation (Windows x64)

- **Windows 10 / 11 x64** avec pilote DirectX 12 ou Vulkan compatible.
- **Installation PC originale** de *Colin McRae Rally 2.0* (lecture seule, hors dépôt).
- **Rust (MSVC, édition 2024)** + outils C++ Visual Studio, **CMake** dans le `PATH` (pour `sdl3`), **LLVM (`libclang.dll`)** pour Steam Audio (`LIBCLANG_PATH` si hors chemin standard).
- **Python 3** (textures célestes + outils SDK) et **Blender** (optionnel, édition 3D SDK).

```powershell
# 1. Générer localement les textures célestes NASA (ignorées par Git)
python tools/prepare_celestial_assets.py

# 2. (Optionnel) Si libclang.dll n'est pas détecté automatiquement
$env:LIBCLANG_PATH = "$PWD\target\acoustics-tools\clang\native"

# 3. Compiler en release (Steam Audio est intégré par défaut)
.\tools\Sync-Build.ps1 build --release --locked

# 4. Lancer les menus + courses, ou le roulage libre
target\release\cmr2-import.exe --play
target\release\cmr2-import.exe --drive --manual
```

> **Distribution Windows autonome** : l'exécutable résout `cars/` et `ffmpeg.exe` (optionnel, pour les cinématiques `.bik`) relativement à son propre dossier (`exe_dir()`), avec repli dev en local. Placer `phonon.dll` et `cars/` à côté de `cmr2-import.exe` pour un lancement hors dépôt. Les préférences, réglages optiques (`lens-tuning.json`) et fantômes Time Trial sont stockés dans `Documents\My Games\Colin McRae Rally 2 Remaster` (surchargeable via `CMR2_USER_DATA_DIR`).

### Contrôle qualité

```powershell
./tools/Check-Repo.ps1
./tools/Check-Repo.ps1 -BuildRelease
```

---

## Commandes CLI et raccourcis

| Commande (`cmr2-import.exe`) | Action |
|---|---|
| `--play [--skip-intro]` | Menus complets, aire de service et courses |
| `--drive [--manual] [--stage finland-1\|france-1\|sweden-1] [--car 205\|206\|impreza\|lancer\|stratos\|mini]` | Roulage libre avec HUD et menu pause |
| `--sdk` | Sélecteur de voitures SDK sur Finlande 1 |
| `--cars` / `--check-car <id>` | Liste ou valide les profils sous `cars/` (ou `CMR2_CARS`) |
| `--check-map <dir> [--json]` | Audite une spéciale SDK (format, textures, marches chaussée, gabarit obstacles, pentes/dévers) |
| `--drive-map <dir> [--timed \| --at <n> \| --at-m <m>] [--car <id>]` | Lance une spéciale SDK (grille, chrono, passage `n` ou chaînage exact en mètres) |
| `--export-map-example <dir>` | Génère l'exemple minimal jouable du SDK Map |
| `--inventory-pc-stage <pays> <n>` | Inventorie les archives d'une spéciale PC en lecture seule |
| `--export-206-sdk-profile <dir>` | Exporte le profil de référence 206 WRC pour le SDK |
| `--check-ui` / `--export-ui` | Vérifie ou exporte les ressources d'interface |

**Raccourcis :** `Home` (panneau optique HDR) · `Retour arrière` / `Backspace` (remise en piste avec pénalité) · `F7` (caméra bord de piste) · `F8` (épures & télémétrie) · `F9` (marqueur CSV + snap `t` / `t − 1 s`) · `F10` en pause (rechargement à chaud de `suspension.json`) · `Espace`/`R` en fin de spéciale (masquer résultats / rembobiner replay).

**Variables d'environnement :** `CMR2_USER_DATA_DIR`, `CMR2_CARS`, `CMR2_FFMPEG`, `CMR2_HDR=auto|1|0`, `CMR2_HDR_PEAK`, `CMR2_HDR_PAPER_WHITE`, `CMR2_HDR_UI_NITS`, `CMR2_LENS_EFFECTS=0|1`, `CMR2_PRESENT_MODE=fifo|mailbox|immediate`, `CMR2_TIME_OF_DAY`, `CMR2_DATETIME`, `CMR2_TIME_SCALE`, `CMR2_WEATHER`, `CMR2_EFFECTS_PREVIEW=water|terrain|mud|rain|snow|damage|fireworks`, et les modes de revue automatisée (`CMR2_SERVICE_REVIEW`, `CMR2_FINISH_REVIEW`, `CMR2_GRAPHICS_REVIEW`, `CMR2_COCKPIT_REVIEW`, `CMR2_SKY_REVIEW`, `CMR2_SMOKE_REVIEW`, `CMR2_MARKS_REVIEW`, `CMR2_LENS_REVIEW`, `CMR2_CLOTH_REVIEW`, `CMR2_LIGHTS_REVIEW`, `CMR2_MAP_REVIEW`, `CMR2_RETRO_REVIEW`).

---

## SDK Map (`tools/map_sdk.py`)

```powershell
$jeu = 'target/release/cmr2-import.exe'
$exports = 'target/exports/map-sdk'

# Chaîne Blender : gabarit, exemple minimal, export, audit et roulage
blender --factory-startup -b --python-exit-code 1 --python tools/map_sdk.py -- template "$exports/gabarit.blend"
& $jeu --export-map-example "$exports/exemple-sdk"
blender --factory-startup -b --python-exit-code 1 --python tools/map_sdk.py -- open "$exports/exemple-sdk" "$exports/exemple-sdk.blend"
blender --factory-startup -b "$exports/exemple-sdk.blend" --python-exit-code 1 --python tools/map_sdk.py -- export "$exports/exemple-sdk-blender"
& $jeu --check-map "$exports/exemple-sdk-blender" --json
& $jeu --drive-map "$exports/exemple-sdk-blender" --timed

# Chaîne déclarative Python (sans Blender) + notes copilote + revue F9
python tools/map_sdk.py sample-spec "$exports/col-aveyron-spec.json"
python tools/map_sdk.py build "$exports/col-aveyron-spec.json" "$exports/col-aveyron-demo" --overwrite
python tools/map_sdk.py generate-calls "$exports/col-aveyron-demo" --apply
python tools/map_sdk.py review-f9 target/drive-logs/f9-snaps target/references/f9-review.html
```

- **Repères :** Blender en mètres (`+Z` haut, `−Y` départ) ; `stage.json` en `Y` haut, `+Z` avant, UV haut-gauche.
- **Surfaces `Terrain` (`surface`) :** `256` asphalte, `13` gravier, `26` terre, `21` herbe, `257` neige tassée, `258` glace, `259` congères, `260–262` neige hors-piste/broussailles/rocher, `263` neige granuleuse, `264` eau 6 cm, `265` boue, `266` eau 22 cm.
- **Collections Blender :** `Terrain`, `Décor` (`utility_pole` pour poteaux cassables), `Collision`, `Tracé SDK` (`Grille`, `order`, `split`, `call`).

---

## SDK Voitures (`tools/car_sdk.py`)

```powershell
blender --factory-startup -b --python-exit-code 1 --python tools/car_sdk.py -- template target/exports/car-sdk/template.blend
blender --factory-startup -b ma-voiture.blend --python-exit-code 1 --python tools/car_sdk.py -- export ma-voiture "Ma voiture" --base stratos
target/release/cmr2-import.exe --check-car ma-voiture
target/release/cmr2-import.exe --drive --car ma-voiture
```

- **Conventions :** Blender en mètres (`+Y` avant, `+Z` haut), roues `roue_1` à `roue_4` (**AVG, AVD, ARG, ARD**), `echappement` optionnel, matériau `sdk_glass` pour vitrages.
- **Fichiers :** `model.obj`/`.mtl`, `car.json` (`awd`/`rwd`/`fwd`, jusqu'à 6 rapports, couple en 10 points, `body_offset_m`, `body_visual_offset_m`), `suspension.json` (ancrages en mm depuis le moyeu gauche, repère moteur `+X` gauche, `+Y` haut, `+Z` avant). Un dossier `sound/` local (WAV PCM mono 16 bits) peut remplacer la banque PC de l'installation.

---

## Build démo Windows

Pour compiler un exécutable autonome local à partir de l'installation PC (PowerShell 7 + FFmpeg avec encodeur Vorbis, sortie sous `release-demo/`, préférences dans `%LOCALAPPDATA%\CMR2-Rust-Demo`, sans cinématiques) :

```powershell
./tools/Build-Demo.ps1
```