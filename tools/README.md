# Outils & scripts SDK (`tools/`)

Ce dossier regroupe les scripts Python, Blender et PowerShell utilisés pour générer les assets, créer ou valider des paquets SDK (voitures & spéciales) et empaqueter la démo Windows.

## Prérequis

| Outil | Version minimale | Requis par |
|---|---|---|
| **Python** | 3.10+ (stdlib seule par défaut) | `map_sdk.py` (hors commandes Blender), `prepare_celestial_assets.py --verify-only`, suite `unittest` |
| **Pillow** (`pip install Pillow`) | 10+ | `prepare_celestial_assets.py` (téléchargement et génération des textures Lune / Voie lactée) |
| **Blender** | 4.0+ (CLI `--factory-startup -b --python`) | `car_sdk.py`, `map_sdk.py` (`template`/`open`/`export`), `build_206_interior.py`, `build_206_engine_and_panels.py` |
| **Rust + MSVC + CMake + LLVM** | Rust stable, VS 2022 Build Tools | `Build-Demo.ps1` (`LIBCLANG_PATH` requis pour `acoustics`) |

## Inventaire des scripts

| Script | Rôle | Exemple d'utilisation |
|---|---|---|
| `map_sdk.py` | Création de gabarit Blender, import/export `stage.json`, générateur déclaratif (`build`), génération d'annonces copilote (`generate-calls`), page HTML de revue F9 (`review-f9`). Valide `stage.json` contre `maps/schemas/stage.schema.json`. | `python tools/map_sdk.py sample-spec spec.json` / `python tools/map_sdk.py build spec.json out/stage` |
| `car_sdk.py` | Gabarit véhicule Blender, préparation de la 206 SDK et export de paquets voitures (`cars/<id>/`). | `blender --factory-startup -b --python tools/car_sdk.py -- template car.blend` |
| `build_206_interior.py` | Construction procédurale de l'habitacle, de l'arceau Matter et du volant dans `peugeot-206-sdk.blend`. | `blender --factory-startup -b peugeot-206-sdk.blend --python tools/build_206_interior.py` |
| `build_206_engine_and_panels.py` | Construction du compartiment moteur XU9J4, vérins et découpe des ouvrants/panneaux détachables dans `peugeot-206-sdk.blend`. | `blender --factory-startup -b peugeot-206-sdk.blend --python tools/build_206_engine_and_panels.py` |
| `_atlas_common.py` | Utilitaires partagés d'atlas procéduraux 512×512 (UV, bruit, écriture PNG RGBA, matériaux packés et primitives `bmesh`) importés par `build_206_interior.py` et `build_206_engine_and_panels.py`. | Module interne (non exécuté directement) |
| `prepare_celestial_assets.py` | Téléchargement, vérification SHA-256 et cuisson des assets astronomiques dans `data/` (`stars_bsc5.bin`, `moon_albedo.jpg`, `milky_way_gal.jpg`). | `python tools/prepare_celestial_assets.py --verify-only` |
| `Sync-Build.ps1` | Wrapper obligatoire autour de `cargo` (`check`, `test`, `clippy`, `build --release --locked`) avec commit `[BUILD OK]` / `[BUILD FAIL]` et push asynchrone sur `wip/live`. | `.\tools\Sync-Build.ps1 build --release --locked` |
| `Check-Repo.ps1` | Validation qualité complète du dépôt : tests Rust, suite Python, vérifications d'hygiène et compilation release optionnelle (`-BuildRelease`). | `.\tools\Check-Repo.ps1 -BuildRelease` |
| `Run-Review.ps1` | Lanceur de modes de revue automatisée (`CMR2_*_REVIEW`) et collecte des captures sous `target/references/`. | `.\tools\Run-Review.ps1` |
| `Build-Demo.ps1` | Compilation release autonome Windows (`+crt-static`, `no-sdl-libc`, `acoustics`) et assemblage dans `release-demo/`. | `powershell -File tools/Build-Demo.ps1` |
| `sync_notebook_doc.py` | Synchronisation des notes/documentation de référence. | `python tools/sync_notebook_doc.py` |

## Schémas JSON partagés

- **Spéciales SDK** : `maps/schemas/stage.schema.json` (partagé entre `src/drive/map_sdk/schema.rs` et `tools/map_sdk.py`).
- **Voitures SDK** : `cars/schemas/car.schema.json` et `cars/schemas/suspension.schema.json` (validés en Rust dans `src/drive/vehicle.rs` et `src/car/mod.rs`, et en Python dans `tools/tests/test_tools_common.py`).

## Tests unitaires Python (stdlib)

Aucune dépendance externe ni Blender requis :

```powershell
python -m unittest discover -s tools/tests -p "test_*.py" -v
```
