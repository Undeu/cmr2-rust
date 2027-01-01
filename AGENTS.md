# Instructions du projet (`cmr2-rust`)

## Méthode de travail et vérification

- L’agent est libre de lancer le jeu (ou un mode de capture automatisée) pour vérifier visuellement ses modifications graphiques, de caméra ou de rendu et inspecter les captures avant de déclarer un chantier visuel prêt. Si aucune vérification visuelle n’a été faite, l’indiquer explicitement.
- Sur les chantiers visuels complexes, traiter un sujet à la fois en inspectant les vraies données (textures, UV, géométrie/winding) avant de coder ; éviter les rustines destructrices (masquer un élément au lieu de corriger sa cause) sans accord explicite.
- Si le jeu ouvert bloque le remplacement de `target/release/cmr2-import.exe`, demander à l’utilisateur de le fermer puis reconstruire l’exécutable principal. Ne pas produire d’exécutable alternatif pour contourner ce verrou.
- Pour la mise au point physique/conduite, s’appuyer sur les roulages naturels et CSV (`target/drive-logs/*suspension-*.csv`, marqueurs `F9`, colonne `run`, `drive-*.csv` pour les images lentes) sans demander au pilote de trajectoire artificielle.
- Pour reprendre un setup utilisateur comme réglage d’origine, recouper `Documents\My Games\Colin McRae Rally 2 Remaster\Config\settings.json` avec les colonnes `setup_*` du dernier CSV réellement roulé, puis archiver les journaux des essais hors de `target/drive-logs/`.

## Compilation, exécution et organisation des fichiers

- **Build de développement** : recompiler avec `.\tools\Sync-Build.ps1 build --release --locked`. Steam Audio (`audionimbus`) est intégré par défaut sans feature optionnelle ni mixage de repli. Si `libclang.dll` manque sous Windows, définir `LIBCLANG_PATH` vers LLVM ou `target/acoustics-tools/clang/native`. Vérifier `phonon.dll` à côté de l’exécutable. La première compilation SDL3 statique exige CMake dans le PATH.
- **Commandes clés** : `--play [--skip-intro]`, `--drive [--manual] [--stage finland-1|france-1|sweden-1] [--car 205|206|impreza|stratos|mini]`, `--sdk`, `--cars`, `--check-car <id>`, `--check-map <dir> [--json]`, `--drive-map <dir> [--timed | --at <passage> | --at-m <mètres>]`. Hors racine du dépôt, ajouter `--manifest-path C:\Code\Rust\cmr2-rust\Cargo.toml` avant `--`.
- **Revues et outils en jeu** : modes automatisés `CMR2_*_REVIEW` (sans modifier `settings.json` ni créer de CSV, liste canonique dans `src/storage.rs`). En roulage : `F2` adhérence textures (`src/drive/grip_overlay.rs`), `F3` profiler camembert GPU/CPU (`src/gfx/perf_ui.rs`, coût nul fermé), `F6` Atelier Pitwall WRC, `F9` marque CSV + snapshot `target/drive-logs/f9-snaps/`, `Home` réglages lentille (`lens-tuning.json`).
- **Contrôles qualité** : `.\tools\Check-Repo.ps1` (ou `-BuildRelease`) enchaîne tests Rust, Clippy, tests Python, assets célestes et `--check-car`. À l’ajout d’un fichier sous `src/drive/`, le router dans `tools/sync_notebook_doc.py` et vérifier `python tools/sync_notebook_doc.py --dry-run`.
- **Démo distribuable et portabilité** : `tools/Build-Demo.ps1` (CRT statique + `no-sdl-libc`, données dans `%LOCALAPPDATA%\CMR2-Rust-Demo`, `CMR2_DEMO_LOGS=1` pour CSV). Hors démo, `src/storage.rs` résout vers `Documents\My Games\Colin McRae Rally 2 Remaster` (surcharge `CMR2_USER_DATA_DIR`) ; `cars/` et `ffmpeg.exe` sont résolus via `exe_dir()`. Vérifier avec `dumpbin /DEPENDENTS` et un profil local vierge.
- **Rangement et données PC** : installations PC (CMR2 `Game/`, MagiPacks, Assetto Corsa) strictement en **lecture seule** hors dépôt. Garder le binaire dev dans `target/release/`, uniquement le dernier livrable dans `release-demo/`, les exports dans `target/exports/`, les références dans `target/references/`, et les archives dans `../cmr2-rust-archives/` (avec trace).

## Invariants d’architecture et pièges techniques

- **Formats PC et repères** : BFL et C3D sont gzippés avec une enveloppe `CMPR` de 8 octets (offsets BFL après l’enveloppe) ; `Sounds/surface.bfl` est un BFL brut. Repère moteur : `Y` vertical, `+Z` avant, `+X` gauche. `CollisionMesh` stocke en `Y`-up natif (conversion `Z`-up uniquement dans `CollisionMesh::obj()`). Sur les spéciales PC, inverser `X` ensemble dans terrain C3D, OBJ/SHT + normales, collision HPC, pose BSP, tracé CAT et `X` local des billboards. Les spéciales sont data-driven (`Stage`, `data/stages_meta.json`, `data/stage_surfaces.json`).
- **Architecture modulaire** : boucle de course dans `src/drive/race_loop.rs`, audio dans `src/drive/engine_audio/` (`acoustics/`, `bank/`, `wasapi.rs`, `spatial.rs`, `tires.rs`, `impact.rs`, `wav.rs`), feux dans `src/drive/scene/vehicle_lights/`, formats binaires partagés (`CMPR`, `BFL`, `MS-ADPCM` + `wrap_pcm_wav`) dans `crates/cmr2-formats/`.
- **Rendu `wgpu 31` + `winit 0.30` (`src/gfx/`)** :
  - Backend DX12 (`Dx12Compiler::Fxc`, HLSL SM 5.0, zéro DLL DXC externe pour la démo `+crt-static`) avec repli Vulkan et filtrage de `DeviceType::Cpu` (WARP) ; `sdl3` reste dédié aux manettes.
  - Scène linéaire 1× (`Rg11b10Ufloat`, repli `Rgba16Float`, sans `STORAGE_BINDING` pour DCC) + `Depth32Float`, TAA fragment ping-pong (`CMR2_TAA=0|1`, `F3`), chaîne optique HDR (`CMR2_LENS_EFFECTS=0|1`, `Home`), tonemap Khronos PBR Neutral + RCAS, sortie SDR ou HDR scRGB `Rgba16Float` (double gate `high_dynamic_range` + `EXTENDED_SRGB_LINEAR`, aucun sondage DXGI par frame/`Moved`/`Focused`). Détails de passes, shaders et astronomie 24h dans `src/gfx/` et `README.md`.
  - Présentation `PresentMode::Fifo` + `desired_maximum_frame_latency: 1` (surcharge `CMR2_PRESENT_MODE`).
  - Tous les uploads de buffers par frame doivent passer par `FrameStaging::belt` (`wgpu::util::StagingBelt`) dans `flush_passes`, jamais `queue.write_buffer` (évite les stalls Vulkan BAR1 `Heap 2`).
  - Ne jamais tenir d’emprunt `RefCell` sur l’état `src/gfx/` pendant le `poll` de la coroutine, `camera.matrix()` ou un appel `winit` synchrone (`request_inner_size` / `set_fullscreen`).
  - Au bris de vitre, ne pas supprimer les triangles `ap2glodf`/`ap2glidf` (montants, joints, rétros, fond plat) : les basculer en `Alpha::BrokenGlass` en passe solide, et garder les faces sous-caisse (`center.y < beltline_y`) dans cette passe. Conserver `depth_write: true` sur `MirrorRig`/`Alpha::Glass`, et `depth_write: false` + `LessEqual` sur `effects`, flammes/halo additifs et fumée.
- **Pile release (`0xc00000fd`)** : si le jeu se ferme avant les CSV, relever stderr et événements Windows ; conserver `#[inline(never)] fn window_task(...) -> Pin<Box<dyn Future<Output = ()>>>` construit sur le tas avant d’entrer dans `winit` (`CMR2_FINISH_REVIEW` reproduit cette phase).
- **Boucle physique 120 Hz et interpolation** : interpoler position, cap et roues entre les deux derniers pas physiques ; caméra, ombre et `F8` suivent la même pose interpolée. Avant le départ (chargement, `reset_stage`, récupération, `map_review`), stabiliser via `Car::settle_at_spawn`, puis simuler le pré-départ/`3-2-1` avec `Car::step_staged` (`StagingAnchor`). Réinitialiser poses, effets, déformations, ouvrants (`scene.panels_mut().reset()` dans `reset_replay_effects`) et délais audio au départ, au redémarrage et à chaque boucle de replay.
- **Carrosserie, roues et SDK** : appliquer `body_offset_m` avant l’extraction de collision (physique + rendu) et `body_visual_offset_m` après (visuel seul) ; préserver CG et pivots. Ordre canonique des roues/télémétrie : **AVG, AVD, ARG, ARD** (les nœuds arrière de `mina1N.c3d` sont inversés par rapport à `stra1N.c3d`). Les réglages SDK partagent leur sauvegarde par identifiant de dossier entre Rallye, `--sdk` et `--drive --car` ; vérifier aussi le départ depuis le menu Rallye (erreurs dans `target/drive-logs/launch-*.txt`).
- **Physique pneus, direction et transmission** : loi combinée SCTM commune aux deux essieux sans multiplicateur par essieu, pression répartie sur HPC, constantes fixes `29 psi` / `85 °C` sans usure, même résolution dans transmission et réaction finale. Garder l’axe gauche linéaire après la zone morte SDL, éviter les aides dépendant du dérapage, et amortir la correction d’alignement indépendamment du lissage de consigne.
- **Collisions et dégâts** : dissocier `Impact::strength` (audio/tests) de `Impact::energy_j` (Joules absorbés pour déformation Campbell, dégâts mécaniques, vitres) ; ne jamais injecter la vitesse brute de la voiture pour un panneau léger. Filtrer l’accélération (~55 ms) dans `panels.rs` pour ne pas décrocher les rétros intacts sur les bosses. Classer les props par **matériau réel** (`src/drive/stage_model/classify.rs` : texture DDS + UV + géométrie, jamais au seul nom de fichier) ; simuler props mobiles et pièces détachées via `DynamicBody` (`src/drive/dynamic_body.rs`, canal `car.impacts.soft` sans étincelle).
- **Audio (`src/drive/engine_audio/` + WASAPI)** : Steam Audio utilise le maillage HPC et les faces fixes du décor (plafond 12 rebonds) ; réinitialiser délais/réflexions aux coupures caméra, retours départ et reprises après pause. Sortie WASAPI pure (sans `cpal`) en `WAVEFORMATEXTENSIBLE` (5.1/7.1 + repli stéréo), LFE silencieux et repisse 25 % sur les enceintes principales.
- **Interface** : partager la géométrie logique entre rendu et zones cliquables (`Camera3D` en pixels physiques origine haut-gauche ; 2D `src/gfx/` en coordonnées logiques). Entourer chaque glyphe PCF/TGA d’un texel transparent avant filtrage linéaire.

## Suivi Obsidian et documentation

- Partir de `Colin McRae Rally 2/Résumé.md` : jeu et regroupement `SDK` au premier niveau, `SDK voitures` et `SDK Map` sous `SDK`. Utiliser `Fonctionnalités/` à l’entrée de chaque projet avec un `Résumé.md` par dossier imbriqué.
- Pour les résultats : calcul dans `Course`, affichage/navigation dans `Interface et navigation`, lecture dans `Caméras et replay`. Garder les validations ouvertes dans la fiche concernée. Dans un bilan, dater les archives, distinguer contrôle automatisé, rejeu de télémétrie et roulage manuel.
- **Discipline `AGENTS.md`** : cotes d’épure, calibrations, identifiants de surfaces et détails d’implémentation vont dans le code, `README.md`, `cars/*/EPURE.md` ou Obsidian — garder `AGENTS.md` < 12 Ko.

## Live GitHub Sync Rule (Mandatory)

- **Always work on the `wip/live` branch** for ongoing development. Never auto-push directly to `master`.
- **Never invoke `cargo` directly** for builds, checks, tests, or clippy (`cargo check`, `cargo build`, `cargo test`, `cargo clippy`, etc.).
- **Always run Cargo through the sync wrapper instead:**
  - `.\tools\Sync-Build.ps1 check`
  - `.\tools\Sync-Build.ps1 build --release`
  - `.\tools\Sync-Build.ps1 test`
  - `.\tools\Sync-Build.ps1 clippy`
- `tools\Sync-Build.ps1` forwards all arguments to `cargo`, preserves its exact exit code, commits local changes with a `[BUILD OK]` / `[BUILD FAIL]` prefix on `wip/live`, and pushes asynchronously to `origin/wip/live`.
- Do **not** run `git push` manually after `Sync-Build.ps1`; synchronization runs automatically in the background.
