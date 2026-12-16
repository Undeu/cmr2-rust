# SDK Voitures — Conventions & Manifeste (`car.json`)

Les manifestes `cars/<id>/car.json` et `cars/<id>/suspension.json` sont validés par les schémas JSON de `cars/schemas/` (`--check-car <id>`).

## Convention de nommage des ouvrants et éléments détachables (`model.obj`)

La détection par nom de nœud (`o <nom>` dans `model.obj`) est **insensible à la casse** et accepte les noms français historiques, les noms C3D et les alias anglais standards :

| `PanelId` (`car.json`) | Préfixes / noms français & C3D | Alias anglais acceptés |
|---|---|---|
| `hood` | `capot*`, `carrosserie_09` | `hood*`, `bonnet*` |
| `tailgate` | `hayon*`, `carrosserie_11` | `tailgate*`, `trunk*`, `boot*`, `hatch*` |
| `rear_wing` | `aileron*`, `carrosserie_12` | `rear_wing*`, `wing*`, `spoiler*` |
| `front_bumper` | `pare_chocs_av*` | `front_bumper*`, `bumper_front*`, `bumper_f*` |
| `rear_bumper` | `pare_chocs_ar*`, `carrosserie_10` | `rear_bumper*`, `bumper_rear*`, `bumper_r*` |
| `door_l` | `porte_g*` | `door_l*`, `left_door*`, `door_fl*` |
| `door_r` | `porte_d*` | `door_r*`, `right_door*`, `door_fr*` |
| `mirror_l` | `retroviseur_g*` | `mirror_l*`, `left_mirror*`, `wing_mirror_l*` |
| `mirror_r` | `retroviseur_d*` | `mirror_r*`, `right_mirror*`, `wing_mirror_r*` |

## Convention de nommage des vérins de capot / hayon

| Rôle | Nom français | Alias anglais acceptés |
|---|---|---|
| Vérin capot gauche (corps / tige) | `verin_capot_g_corps`, `verin_capot_g_tige` | `strut_hood_l_body`/`hood_strut_l_body`, `strut_hood_l_rod`/`hood_strut_l_rod` |
| Vérin capot droit (corps / tige) | `verin_capot_d_corps`, `verin_capot_d_tige` | `strut_hood_r_body`/`hood_strut_r_body`, `strut_hood_r_rod`/`hood_strut_r_rod` |
| Vérin hayon gauche (corps / tige) | `verin_hayon_g_corps`, `verin_hayon_g_tige` | `strut_tailgate_l_body`/`tailgate_strut_l_body`/`trunk_strut_l_body`, `*_rod` |
| Vérin hayon droit (corps / tige) | `verin_hayon_d_corps`, `verin_hayon_d_tige` | `strut_tailgate_r_body`/`tailgate_strut_r_body`/`trunk_strut_r_body`, `*_rod` |

## Surcharges optionnelles dans `car.json`

- **`panels`** : permet de mapper explicitement des noms de nœuds arbitraires (`nodes: [{ "node": "...", "panel": "hood" }]`) et de surcharger le matériau (`composite`, `polymer`, `sheet_steel`), le pivot/axe de charnière, l’angle d’ouverture (`open_angle_deg`) ou les points d’ancrage (`mount_left`, `mount_right`, `latch_local`).
- **`damage`** : permet de surcharger ou remplacer les `virtual_modules` anatomiques (`box`, `capsule`, `cylinder_x`) ainsi que les seuils (`shell_yield_j`, `mechanical_energy_scale`, `survival_cell_stiffness`).
