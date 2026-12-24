# Colin McRae Rally 2.0 en Rust

Le moteur utilise les ressources de l’édition PC. La démo embarque celles de la Peugeot 206 WRC et de Finlande 1, jouables en simple étape et en contre-la-montre. Elle ouvre directement le menu en français et propose le clavier, la manette, la boîte manuelle ou automatique et les réglages de la 206.

## Démo Windows

Le dossier `release-demo/` contient l’exécutable à transmettre. Il cible Windows 10 et 11 x64 avec un pilote DirectX 12 ou Vulkan compatible (`wgpu 31`, avec prise en charge HDR scRGB native sur écran compatible et reflets Ray Tracing matériels optionnels). Les données sont extraites au lancement et les préférences sont sauvegardées dans `%LOCALAPPDATA%\CMR2-Rust-Demo`. Les cinématiques sont omises dans cette édition.

Pour reconstruire la démo depuis PowerShell 7, utiliser l’installation PC, Rust MSVC, les outils C++ de Visual Studio, CMake et un FFmpeg avec l’encodeur Vorbis. `-Game` et `-FFmpeg` permettent de préciser les chemins locaux.

```powershell
./tools/Build-Demo.ps1
```

## Développement

```powershell
$env:LIBCLANG_PATH = 'C:\Code\Rust\cmr2-rust\target\acoustics-tools\clang\native'
cargo build --release --locked --features acoustics
cargo run --release --locked --features acoustics -- --play
cargo run --release --locked --features acoustics -- --drive
./tools/Check-Repo.ps1
```

- **Rendu `wgpu 31` (DX12 / Vulkan), HDR & atmosphère 24 h** : scène 3D linéaire `Rgba16Float`, HDR scRGB natif (`CMR2_HDR=auto|1|0`, `Page::Hdr`), reflets Ray Tracing matériels optionnels, atmosphère physique Rayleigh+Mie+Ozone + astronomie WRC 2000 (`CMR2_TIME_OF_DAY`, `CMR2_DATETIME`, `CMR2_WEATHER`), fumées volumétriques et chaîne optique HDR / cinéma réglable en direct via `Home` (`CMR2_LENS_EFFECTS=0|1`, sauvegarde `target/lens-tuning.json`).
- **Modes de revue automatisée** (sans modifier `target/frontend-settings.json` ni créer de CSV dans `target/drive-logs/`) : `CMR2_SERVICE_REVIEW`, `CMR2_FINISH_REVIEW`, `CMR2_COCKPIT_REVIEW`, `CMR2_SKY_REVIEW`, `CMR2_SMOKE_REVIEW`, `CMR2_LENS_REVIEW` et `CMR2_MAP_REVIEW` (tous vers un dossier sous `target/references/`).
- **Contrôle qualité complet** : `./tools/Check-Repo.ps1` (option `-BuildRelease`) enchaîne `cargo test --workspace --features acoustics`, `cargo clippy --workspace --features acoustics`, la suite Python `python -m unittest discover -s tools/tests -p "test_*.py" -v`, la vérification SHA-256 des assets célestes (`tools/prepare_celestial_assets.py --verify-only`) et `--check-car` (`206`, `mini`, `stratos`). Le workspace Cargo sépare le binaire `cmr2-import` et la crate pure `crates/cmr2-formats` (CMPR, BFL, MS-ADPCM).
- L’aire de service reprend les ressources PC : onglets **Info. → Réglage → Réparation → Exécuter → Fin**, cartes et prévisions, illustrations et listes à traits fins. **Entrée** ou un clic sur la carte zoome dans Info. ; **Fin** demande confirmation avec **Non** présélectionné. En développement, **F5** depuis Exécuter conserve l’accès au film du rallye. Le portrait conserve une disposition empilée.
- Pour contrôler le rendu sans modifier les préférences, définir `CMR2_SERVICE_REVIEW` vers un dossier sous `target/references/`, puis lancer la build de développement avec `--play --skip-intro`. Elle capture les phases claire et sombre du clignotement pour Info. dézoomé/zoomé, Réglage, Réparation, Exécuter et Fin en 1920 × 1080, 1024 × 768, 480 × 800 et 800 × 480, puis se ferme. Les dégâts mécaniques, la déformation de coque, le bris de vitres et les ouvrants sont simulés en spéciale et réparables dans l’onglet **Réparation**.
- `src/` contient les sources Rust et `tools/` les outils du projet.
- `--drive` ouvre Finlande 1 en roulage libre avec le même HUD, les mêmes commandes et le même menu pause qu’une course. `F8` affiche la géométrie de suspension et la télémétrie des quatre roues, `F9` marque le journal. Le stick droit fait pivoter la caméra extérieure.
- Dans la build de développement, **Rallye → Simple étape** ou **Course contre la montre**, puis **France → 01 France 1**, ouvre la première spéciale française du jeu PC à partir de `fra01hi.bfl` et `frahit.bfl`. Le terrain, les textures, le décor, les collisions, le départ, les huit passages chronométrés et les annonces viennent des fichiers installés. Les menus utilisent les cartes originales ; les records France PC utilisent la révision dédiée. Pour le roulage libre, lancer `target\release\cmr2-import.exe --drive --manual --stage france-1`.
- La 206 charge en France son setup asphalte, chaussé par défaut en gommes asphalte sec. Au cran médian, la caisse descend de 32 mm par rapport au profil terre médian. Le curseur couvre −12 à −52 mm par pas de 4 mm, avec une raideur de ressort de 75 à 125 % du tarage asphalte. Les combinés avant et arrière ont chacun une loi dégressive de compression et de détente, une butée hydraulique de compression et des tampons de fin de course. La course de la liaison est de 160 mm par essieu, contre 270 mm pour le profil terre. Les ressorts sont tarés à 57 et 49 N/mm et les barres pleines font 17,5 et 16,4 mm, dans l’ordre avant/arrière. Ces valeurs sont des estimations pour le simulateur. Les réglages France sont enregistrés par spéciale et les pneus choisis ne changent pas le type de suspension.
- En développement, choisir **Simple étape** ou **Course contre la montre** dans **Rallye**, puis **Suède → 01 Suède 1**. La spéciale se charge depuis l’installation PC. La 206 part en pneus neige, avec la suspension terre et une sauvegarde de réglages propre à la spéciale. La piste alterne entre neige tassée et neige granuleuse. Le réglage de la neige granuleuse prend la neige de bordure comme référence et reste à confirmer à la manette. Pour rouler librement, lancer `target\release\cmr2-import.exe --drive --manual --stage sweden-1`.
- `target/release/cmr2-import.exe` est l’exécutable de développement. Cargo stocke ses intermédiaires sous `target/`.
- `target/exports/` regroupe les exports 3D, audio et interface. `target/references/` regroupe les fichiers de comparaison.
- `target/frontend-settings.json` contient les préférences de développement. La télémétrie courante est dans `target/drive-logs/`.
- Les anciens essais et les anciens exécutables sont archivés à côté du projet dans `cmr2-rust-archives/`. Chaque déplacement est enregistré dans `deplacements.csv`.

## Acoustique Steam Audio

La build de développement avec la fonctionnalité `acoustics` active AudioNimbus en spéciale. La caméra active sert d’auditeur. Sa position commande l’atténuation, la direction et le Doppler du moteur, de l’échappement et des quatre pneus. Steam Audio calcule l’occlusion et jusqu’à douze rebonds sur le sol et le décor solide pour ces six sources. Les sons d’impact partent du point de contact sur le circuit et empruntent les réflexions de la roue la plus proche.

Le moteur, l’échappement et les impacts alimentent aussi une réverbération diffuse. Sa traîne prend plus de place à distance et ses aigus s’éteignent plus vite que ses graves. Les premiers retours d’un impact restent orientés vers le point de contact, puis la traîne se répartit sur les enceintes principales.

```powershell
cargo run --release --locked --features acoustics -- --drive
```

- `F6` bascule entre Steam Audio et le mixage historique. `F7` place la caméra au bord de la piste près du départ, puis revient à la caméra active. Les deux touches fonctionnent aussi en spéciale.
- La compilation exige LLVM avec `libclang`. Si LLVM est installé hors du chemin standard, définir `LIBCLANG_PATH` sur le dossier qui contient `libclang.dll`. AudioNimbus télécharge le SDK Steam Audio au premier build. Pour lancer l’exécutable directement hors de Cargo, placer `phonon.dll` à côté de lui.
- La build distribuable à exécutable unique utilise le mixage historique.

## SDK Map

Une spéciale originale tient dans un dossier avec `stage.json` et ses textures PNG ou DDS. Le même dossier passe dans Blender, le validateur et le jeu. La validation et l’édition fonctionnent sans lire l’installation PC. Le roulage utilise l’installation pour la voiture, le HUD et l’audio.

Depuis la racine du dépôt, avec l’exécutable de développement compilé et Blender disponible dans le PATH (ou appelé par son chemin complet) :

```powershell
$jeu = 'target/release/cmr2-import.exe'
$exports = 'target/exports/map-sdk'

# Créer un gabarit à modifier dans Blender.
blender --factory-startup -b --python-exit-code 1 --python tools/map_sdk.py -- template "$exports/gabarit.blend"

# Générer l’exemple minimal du SDK et l’ouvrir dans Blender.
& $jeu --export-map-example "$exports/exemple-sdk"
blender --factory-startup -b --python-exit-code 1 --python tools/map_sdk.py -- open "$exports/exemple-sdk" "$exports/exemple-sdk.blend"

# Réexporter après édition. L’outil valide avant de publier le dossier.
blender --factory-startup -b "$exports/exemple-sdk.blend" --python-exit-code 1 --python tools/map_sdk.py -- export "$exports/exemple-sdk-blender"
& $jeu --check-map "$exports/exemple-sdk-blender"
& $jeu --check-map "$exports/exemple-sdk-blender" --json
& $jeu --drive-map "$exports/exemple-sdk-blender" --timed
& $jeu --drive-map "$exports/exemple-sdk-blender" --at 2
& $jeu --drive-map "$exports/exemple-sdk-blender" --at-m 65
```

L’export peut recevoir `--engine <exécutable>`. Les sorties sont créées dans de nouveaux dossiers. Le dossier du jeu est autodétecté, ou se précise en dernier argument de `--drive-map`. Le lancement est en boîte manuelle et accepte `--car <id>` après le mode. Sans option, le roulage libre part de la grille. Avec `--at 1`, `--at 2`, etc., il commence juste avant le passage correspondant, l’arrivée ayant le dernier numéro. Avec `--at-m <mètres>`, il place la voiture directement à un chaînage précis le long du tracé (pratique pour retester un point signalé par `F9` ou `--check-map`). `--timed` active le départ chronométré, les annonces du copilote et l’arrivée.

### Chaîne déclarative, audit et boucle `F9` (`tools/map_sdk.py`)

`tools/map_sdk.py` fonctionne aussi directement avec Python 3 seul (sans lancer Blender) pour construire une spéciale depuis une spécification déclarative (`stage-spec.json` ou trace GPX), calculer les annonces copilote et inspecter les captures `F9` :

```powershell
# Générer une spécification d’exemple (~580 m, courbes, épingle, murs, chevrons, poteaux) puis compiler et auditer.
python tools/map_sdk.py sample-spec "$exports/col-aveyron-spec.json"
python tools/map_sdk.py build "$exports/col-aveyron-spec.json" "$exports/col-aveyron-demo" --overwrite

# Calculer ou réappliquer automatiquement les annonces copilote (.cod) depuis la géométrie du tracé.
python tools/map_sdk.py generate-calls "$exports/col-aveyron-demo" --apply

# Passe visuelle automatisée (vues route + vue de dessus tous les 25 m + planche-contact index.html).
$env:CMR2_MAP_REVIEW = 'target/references/col-aveyron-review'
$env:CMR2_MAP_REVIEW_STEP_M = '25'
& $jeu --drive-map "$exports/col-aveyron-demo"
Remove-Item Env:CMR2_MAP_REVIEW, Env:CMR2_MAP_REVIEW_STEP_M
```

- **Audit `--check-map [--json]`** : en plus du format, des textures et du tracé, vérifie tous les mètres les marches longitudinales et transversales sur chaussée, les nappes de terrain superposées, le gabarit de dégagement (`±1,05 m`, `0,28–1,85 m`) contre les obstacles/mâts en collision, ainsi que la largeur de route, la pente max et le dévers max.
- **Boucle de test-drive `F9`** : en roulage, appuyer sur `F9` marque le CSV et enregistre en arrière-plan dans `target/drive-logs/f9-snaps/` la capture écran courante (`now.png`) et un JSON contenant la pose à `t` **et** la pose à `t − 1 s` (chaînage exact en mètres, déport latéral gauche/droite, vitesse, surface, caméra). Définir `CMR2_MAP_REVIEW_F9=<dossier f9-snaps>` avec `CMR2_MAP_REVIEW` re-rend les vues `−1 s` et de dessus pour chaque marqueur ; `python tools/map_sdk.py review-f9 <dossier> <sortie.html>` génère une page HTML interactive permettant d’annoter chaque capture et d’exporter les retours en JSON.

En chronométré, le replay démarre à l’arrivée et tourne derrière les résultats. Le moteur choisit ses positions de caméra à partir du roulage enregistré, du terrain et des obstacles. Les cartes SDK déjà exportées utilisent ce comportement dès leur prochain lancement sans réglage dans Blender. Espace ou le bouton ouest masque les résultats. R ou le bouton nord recommence le replay.

### Modifier une spéciale dans Blender

- Les propriétés de scène `map_id` et `map_name` définissent l’identifiant (minuscules ASCII, chiffres et tirets) et le nom affiché. Le repère Blender est en mètres, Z vertical et −Y dans la direction de départ du gabarit.
- Dans `Terrain`, chaque matériau possède une texture et une propriété entière `surface`. Le même triangle sert au rendu et au contact de la voiture. Exemples de surfaces existantes : `256` pour l’asphalte, `13` pour le gravier, `26` pour la terre et `21` pour l’herbe. La propriété booléenne `repeat` répète la texture de sol. Les faces du terrain doivent pointer vers le haut.
- Pour une spéciale hivernale, utiliser `257` pour la neige tassée, `258` pour la glace, `259` pour les congères, `260` pour la neige hors piste, `261` pour la neige mêlée de broussailles, `262` pour le rocher et `263` pour la neige granuleuse. Les deux neiges de piste et la glace acceptent les points de tracé. Une 206 lancée depuis une grille sur l’une de ces trois surfaces reçoit les pneus neige par défaut.
- Pour les projections, utiliser `264` pour une eau de 6 cm, `265` pour la boue et `266` pour une eau de 22 cm. La profondeur règle la gerbe. Le maillage et la texture de la surface restent du ressort de la carte.
- Dans `Décor`, chaque matériau a une image avec UV. Dans `Collision`, placer les maillages fixes dédiés aux contacts, comme les murs. Le maillage de collision est masqué à l’ouverture du fichier d’exemple et peut être réaffiché depuis l’Outliner.
- Pour un poteau électrique dans `Décor`, attribuer à chaque mât une propriété d’objet texte `utility_pole` unique. Réutiliser le même identifiant pour les différentes pièces du même mât et laisser son maillage dans cette collection. Le moteur dérive les collisions du décor et gère sa flexion et sa rupture.
- Dans `Tracé SDK`, l’objet `Grille` définit la position et la direction de départ. Les autres objets vides ont un `order` entier consécutif à partir de zéro. Cocher `split` sur les intermédiaires et le dernier point, qui fait office d’arrivée. La propriété optionnelle `call` encode une annonce, par exemple `0x12` pour gauche 5 et `0x22` pour droite 5. Modifier les repères pour modifier le tracé. La courbe affichée à l’ouverture sert uniquement de guide.
- Ajouter des points dans les courbes pour que l’axe reste sur la route. Le contrôle échantillonne les segments tous les mètres environ, vérifie la hauteur au sol et simule le passage des portes dans le sens de la course. Il signale aussi les textures absentes et les faces invalides.

Le format version 1 stocke les sommets sous la forme `[x, y, z, u, v]`, en triangles consécutifs dans chaque couche. Dans le manifeste, Y est vertical, +Z est l’avant à cap zéro, et les UV partent du coin supérieur gauche. Les normales par face sont calculées au chargement. Les maillages de décor portant `utility_pole` utilisent un seul corps par identifiant dans `stage.json`, y compris quand Blender exporte une couche par matériau.

### Inventorier une spéciale PC

```powershell
& $jeu --inventory-pc-stage finland 1 > "$exports/inventaire-finlande-1.txt"
& $jeu --inventory-pc-stage france 1 > "$exports/inventaire-france-1.txt"
& $jeu --inventory-pc-stage sweden 1 > "$exports/inventaire-suede-1.txt"
```

L’inventaire liste les entrées et tailles des archives de géométrie et de textures, en haute et basse définition. Il compte les triangles HPC par identifiant physique et vérifie la présence des textures principales référencées par le terrain et le décor dans la banque correspondante. Il lit les archives en place sans exporter de fichiers du jeu. `exemple-sdk` (généré par `--export-map-example`) et le gabarit Blender servent d’exemples jouables du SDK.

Pour reproduire le test complet, renseigner `CMR2_MAP_TEST` avec le chemin du dossier réexporté depuis Blender, puis exécuter `cargo test --release --locked --features acoustics drives_the_206_on_the_blender_sdk_round_trip -- --ignored --nocapture`. L’essai utilise la 206 installée et traverse les passages chronométrés jusqu’à l’arrivée.

### Essayer les particules

Dans PowerShell, depuis la racine du projet, choisir un scénario et lancer le roulage.

```powershell
$env:CMR2_EFFECTS_PREVIEW = 'water'
.\target\release\cmr2-import.exe --drive --stage france-1 --manual
Remove-Item Env:CMR2_EFFECTS_PREVIEW
```

Pour `water`, la roue avant gauche simule l’eau à 6 cm et l’avant droite à 22 cm. Accélérer pour comparer les deux gerbes. `terrain` donne aux quatre roues du gravier, de la terre, de l’herbe et une congère. `mud` simule la boue sur toutes les roues. `rain`, `snow`, `damage` et `fireworks` déclenchent respectivement la pluie, la neige, un choc de vitre et un feu d’artifice avec ses sons d’origine. Le redémarrage recrée le scénario et efface les traces et les dégâts.

## SDK voitures

Le sélecteur SDK ouvre le roulage libre sur Finlande 1. La 206 WRC sert de
référence intégrale, la Stratos HF Groupe 4 de référence propulsion, et la
Mini Cooper S 1275 de référence traction.
La Stratos et la Mini sont également jouables sur Finlande 1 depuis le menu
Rallye, en simple étape ou en contre-la-montre.
Le menu **Réglage** est disponible à l’assistance et après la sélection d’une voiture
dans le SDK. Confirmer un changement pour l’enregistrer. Le menu Rallye, le SDK
et `--drive --car` chargent les mêmes réglages pour un identifiant donné.

```powershell
target/release/cmr2-import.exe --sdk
target/release/cmr2-import.exe --drive --car stratos
target/release/cmr2-import.exe --drive --car mini
target/release/cmr2-import.exe --check-car mini
target/release/cmr2-import.exe --cars
```

Le jeu détecte les dossiers sous `cars/` au lancement du sélecteur.
La variable `CMR2_CARS` permet de pointer vers un autre répertoire.
Utiliser un identifiant en minuscules avec chiffres, tirets ou soulignements.
Les exemples Stratos et Mini lisent leurs maillages, textures et sons dans
l’installation PC. Le moteur charge directement `Sounds/Car/stratos.bfl` et
`Sounds/Car/mini.bfl`. Leurs courbes moteur restent des estimations.
La Stratos reprend les dimensions nominales de la Groupe 4 de 980 kg,
avec un double triangle à l’avant et un MacPherson à triangle inversé à
l’arrière. Le [dossier d’épure](cars/stratos/EPURE.md) détaille les sources,
les ancrages estimés et la cinématique du profil terre.
La Mini reprend la Cooper S 1275 à cônes secs de la fiche FIA 1300, avec deux bras
à l’avant et des bras tirés à l’arrière. Son [épure](cars/mini/EPURE.md) détaille
les ancrages reconstruits, le réglage terre et les rejeux de Finlande 1.

### Créer une voiture dans Blender

```powershell
blender --factory-startup -b --python-exit-code 1 --python tools/car_sdk.py -- template target/exports/car-sdk/template.blend
blender --factory-startup -b ma-voiture.blend --python-exit-code 1 --python tools/car_sdk.py -- export ma-voiture "Ma voiture" --base stratos
target/release/cmr2-import.exe --check-car ma-voiture
```

1. Dans le gabarit, remplacer la carrosserie et les quatre roues. Travailler
   en mètres, avec Blender **+Y vers l’avant** et **+Z vers le haut**.
2. Nommer les roues `roue_1` à `roue_4` dans l’ordre avant gauche, avant
   droite, arrière gauche et arrière droite. Placer l’origine de chaque objet
   sur son axe de rotation. Un objet nommé `echappement` indique le point
   d’émission si le profil utilise un moteur turbo.
3. Donner des UV et des normales à chaque maillage. Les textures de couleur du
   MTL accompagnent le modèle. Le nom de matériau `sdk_glass` active le rendu
   translucide avec le canal alpha de sa texture.
4. Exporter vers un nouveau dossier. `--base stratos` fournit un point de
   départ propulsion, `--base mini` un point de départ traction. Adapter
   ensuite les fichiers de physique au véhicule.

Le dossier produit contient `model.obj`, `model.mtl`, `car.json`,
`suspension.json` et les textures. Le fichier `car.json` accepte
`awd`, `rwd` ou `fwd`, jusqu’à six rapports avant, une courbe de couple
en dix paires `[tr/min, N·m]`, la masse, les inerties, les pneus et les
freins. Les tableaux par essieu suivent l’ordre avant puis arrière. Dans
`car.json`, `chassis.center_height_m` accepte une hauteur commune ou deux
hauteurs `[AV, AR]` de masse suspendue au-dessus du plan de roulement du
maillage d’origine. Le centre de gravité du châssis est pondéré par les masses
suspendues de chaque train. Dans
`suspension.json`, les ancrages sont en millimètres depuis le moyeu gauche,
dans le repère du moteur **+X gauche, +Y haut, +Z avant**.
Sur un modèle installé, `wheel_centers_m` déplace les maillages des roues
avec les moyeux et corrige leur implantation. Sur un modèle OBJ, il définit
les pivots des maillages déjà positionnés.
Le champ facultatif `body_offset_m` applique un décalage vertical commun à
la carrosserie rendue, à son collider, aux appuis sous caisse et à la sortie
d’échappement. Le décalage est en mètres selon +Y.
Le champ facultatif `body_visual_offset_m` décale verticalement la carrosserie
affichée en course et dans le réglage, en mètres selon +Y. Les roues, le maillage
de collision, les appuis sous caisse et le centre de gravité gardent leur position.
`underbody_points_z_m` fixe les trois positions longitudinales des appuis sous
caisse dans l’ordre arrière, milieu, avant. Dans `suspension.json`, une barre
antiroulis peut définir `stiffness_scale` pour ajuster sa raideur à cotes égales.

Pour fournir un son, ajouter un dossier `sound/` avec des WAV PCM mono
16 bits. Le mixeur lit `fs-engine.wav`, `rs-engine.wav`, `fm-engine.wav`,
`rm-engine.wav`, `ft-engine.wav`, `rt-engine.wav`, `detidle.wav`,
`whine.wav`, `chatter.wav` et `det1.wav` à `det4.wav`. Le son est facultatif.
Le validateur contrôle la géométrie, les textures, la fermeture des liaisons
de suspension et les WAV présents.

En jeu, **F8** affiche les liaisons. **F10** pendant la pause recharge
`suspension.json` et repart du départ si le profil est valide. Les CSV des
essais SDK se trouvent dans `target/drive-logs/`, avec l’identifiant de la
voiture dans leur nom. Le SDK accepte les jambes de force, le double triangle
avant (`upper_arm`) et le triangle inversé arrière (`inverted_arm`). Le
modèle de pneu est partagé entre les voitures. Les fichiers JSON définissent
le réglage central, et les préférences
enregistrent les ajustements du pilote par voiture. Le réglage de répartition du
couple est disponible sur les intégrales. Les colonnes `setup_*_pct` des CSV SDK
indiquent les multiplicateurs par rapport au profil du dossier (100 % au cran
central) pour la démultiplication, les ressorts, la puissance des freins et la
direction. Les pourcentages de répartition indiquent la part réelle de l’avant.

### Peugeot 206 WRC en dossier SDK

Le jeu charge `target/exports/car-sdk/206` depuis Rallye, le sélecteur SDK et
`--drive`. Le dossier fournit le modèle Blender, les réglages de terre et
d’asphalte, ainsi que les références aux jantes asphalte et neige et aux sons
de l’installation PC. Les préférences et records existants gardent leur identifiant.

```powershell
$jeu = 'target/release/cmr2-import.exe'
$exports = 'target/exports/car-sdk'
$profil = 'target/car-sdk-profile-206'
& $jeu --export-206-sdk-profile $profil
blender --factory-startup -b target/exports/peugeot-206.blend --python-exit-code 1 --python tools/car_sdk.py -- prepare-206 "$exports/peugeot-206-sdk.blend"
blender --factory-startup -b "$exports/peugeot-206-sdk.blend" --python-exit-code 1 --python tools/car_sdk.py -- export 206 'Peugeot 206 WRC' --profile $profil --cars $exports
& $jeu --check-car 206
& $jeu --drive --manual
```

La préparation remet l’export source dans le repère du SDK et place les pivots
de roue et le repère d’échappement. `--profile` prend un dossier avec `car.json`
et `suspension.json` et garde les décalages de caisse et la référence audio
explicitement configurés. Utiliser des chemins de sortie libres, puis remplacer
l’export après validation. Le test `drives_exported_206_sdk_on_finland` compare
le départ à la 206 historique. `CMR2_CARS` peut fournir un autre dossier `206`.

## Fin de spéciale

En mode Rallye → Simple étape, Finlande 1 avec la Peugeot 206 propose un
plan d’arrivée avec chrono figé, un replay automatique, huit durées de section
(dernière comprise), le total mesuré, un nouveau record personnel éventuel,
le résultat et les options. Le replay continue derrière les pages. Entrée et
le bouton sud de la manette avancent ; Échap et le bouton est reviennent.
Haut/bas choisissent une option ; les trois lignes sont aussi cliquables.
R (bouton nord) rembobine le replay hors options et Espace (bouton ouest)
revient à sa vue sans tableau.

Recommencer conserve la spéciale, la voiture, les réglages, la météo et la
transmission. Le résultat est traité une fois avant la relance. Le retour au
service ouvre Info. avec la carte dézoomée ; quitter rejoint le menu principal.
Les données et règles des concurrents ne sont pas encore établies : le résultat
affiche seulement le joueur et son temps, sans lui inventer une place.
La référence PC de nouveau record et les confirmations éventuelles restent à
relever. Les nouveaux écrans utilisent une présentation Rust propre au projet.

Pour contrôler le rendu dans le moteur sans modifier les préférences :

```powershell
$env:CMR2_FINISH_REVIEW = 'C:\Code\Rust\cmr2-rust\target\references\finish-review'
& 'C:\Code\Rust\cmr2-rust\target\release\cmr2-import.exe' --play --skip-intro
Remove-Item Env:CMR2_FINISH_REVIEW
```

Ce mode de développement construit une trace courte à partir des portes CAT
installées, contrôle les trois sorties et capture les pages en paysage,
portrait et ultra-large. Il ne remplace pas un roulage manuel depuis le menu,
ni la vérification physique du clavier et de la manette. Les contrôles du
27 novembre sont détaillés dans
`target/references/finish-milestone-20261127/VALIDATION.md`.
