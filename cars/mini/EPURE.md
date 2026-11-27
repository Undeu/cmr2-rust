# Mini Cooper S 1275 · Épure des suspensions

Le profil terre représente la Cooper S 1275 à cônes secs de la fiche FIA 1300 Groupe T. L’extension 1/ET documente le montage Hydrolastic de novembre 1964. Les ancrages de la simulation sont reconstruits d’après les photos et l’architecture. Le tarage reste une estimation adaptée à Finlande 1. [Fiche FIA 1300, p. 2 et 5–7](https://historicdb.fia.com/sites/default/files/car_attachment/1601034601/homologation_form_number_1300_group_t.pdf)

## Architecture et dimensions

- **Avant.** Bras supérieur sur axe longitudinal, bras inférieur transversal et tirant de réaction vers l’avant. Les deux rotules fixent l’axe de pivot du porte-moyeu. La crémaillère ferme la biellette de direction. Le bras supérieur comprime le cône par sa trompette et entraîne l’amortisseur télescopique indépendant. [Manuel d’atelier Mini, suspension avant](https://manuzoid.com/manuals/6qKq1-MINI%20Cooper%20S%201959%201969%20Workshop%20Manual)
- **Arrière.** Un bras tiré par roue tourne sur deux paliers d’un axe transversal situé en avant du moyeu. Le moyeu, la trompette longitudinale et le pied d’amortisseur suivent ce même bras. La pince et le carrossage résultent de la rotation du bras et du montage statique du moyeu. La version sèche FIA passe par des cônes indépendants aux quatre roues, sans barre antiroulis. [Fiche FIA 1300, p. 2 et 6](https://historicdb.fia.com/sites/default/files/car_attachment/1601034601/homologation_form_number_1300_group_t.pdf)

| Dimension | Modèle PC brut | Profil terre |
|---|---:|---:|
| Empattement | 2 024 mm | 2 035 mm |
| Voie avant | 1 265 mm | 1 242 mm |
| Voie arrière | 1 191 mm | 1 203 mm |

Le profil adopte les deux voies élargies de la fiche p. 6. Le maillage et le collider suivent les moyeux, dont la hauteur moyenne d’origine est conservée. La masse simulée de 690 kg comprend une estimation de 70 kg pour le pilote et le carburant, en plus des 620 kg de la fiche avec fluides et roue de secours. La distribution des masses, les inerties et la courbe du moteur sont des estimations. La boîte reprend les quatre rapports de série (3,200 / 1,916 / 1,357 / 1,000), la marche arrière à 3,200 et le couple final court de 4,133 de la liste FIA. [Fiche FIA 1300, p. 3 et 5–6](https://historicdb.fia.com/sites/default/files/car_attachment/1601034601/homologation_form_number_1300_group_t.pdf)

## Cinématique calculée

Les coordonnées du demi-train gauche dans `suspension.json` sont en millimètres depuis le moyeu au neutre. X pointe vers l’extérieur, Y vers le haut et Z vers l’avant. Le solveur reflète X à droite. Les limites de −75 / +105 mm s’appliquent à la rotule inférieure avant et directement au moyeu arrière. Les angles ci-dessous sont lus à crémaillère centrée.

| Mesure | Avant détente | Avant neutre | Avant compression | Arrière détente | Arrière neutre | Arrière compression |
|---|---:|---:|---:|---:|---:|---:|
| Course verticale du moyeu (mm) | −76,57 | 0 | +108,88 | −75,00 | 0 | +105,00 |
| Carrossage (°) | +0,35 | −1,25 | −5,69 | −0,54 | −0,50 | −0,40 |
| Pince par roue (°) | +0,01 | 0,00 | +0,27 | +0,23 | +0,22 | +0,23 |
| Rapport de mouvement de l’amortisseur | 0,885 | 0,857 | 0,741 | 0,903 | 0,895 | 0,889 |
| Rapport de mouvement du cône | 0,365 | 0,344 | 0,285 | 0,231 | 0,250 | 0,292 |
| Course du cône (mm) | −26,58 | 0 | +33,76 | −18,00 | 0 | +28,29 |

La butée de crémaillère est à ±54 mm. Elle donne 34,3° de braquage intérieur et 27,9° extérieur au neutre, soit environ 69 % d’Ackermann et un diamètre cinématique de 8,7 m au centre du pneu extérieur. Les 9,45 m approximatifs de la FIA ne précisent pas le point de mesure. Les ancrages de direction ont été ajustés pour limiter la variation de pince à crémaillère centrée, tout en vérifiant la fermeture jusqu’en butée de braquage.

## Réglage terre au cran central

| Réglage | Avant | Arrière |
|---|---:|---:|
| Raideur du cône au neutre (N/mm au cône) | 235 | 190 |
| Compression d’amortisseur (N·s/m) | 2 550 | 1 100 |
| Détente d’amortisseur (N·s/m) | 3 400 | 1 725 |
| Coefficient d’adhérence de la monte terre | 0,93 | 0,95 |

Les cônes prennent une composante quadratique en compression au-delà du neutre. La précharge équilibre la masse suspendue à chacun des 11 crans. Les butées hydrauliques travaillent sur les 68 derniers millimètres de compression, avec un coefficient de 19 500 N·s/m et un genou de 2,65 m/s. Le genou plus bas limite la montée de l’effort à la réception par rapport à la variante à 21 000 N·s/m et 3,1 m/s. Le frein de service applique 76 % du couple à l’avant. L’autobloquant avant utilise 15 N·m de précharge, 0,12 sous couple et 0,045 en retenue.

## Rejeux sur Finlande 1

Les deux roulages `1795289707083` et `1795289902468` cumulent 9,77 km au cran central. Sur les 29 réceptions sélectionnées parce que la caisse touchait, le masque seul fait passer l’impulsion cumulée de 25,28 à 22,74 kN·s. Avec la caisse alignée et le tarage final, elle tombe à 6,14 kN·s, soit −76 % face au profil roulé. Il reste un contact dans quatre fenêtres. Le pic moyen de charge au pneu augmente de 11 % sur ces réceptions.

Sur 16 virages et 16 passages de bosse réservés à la vérification, les pas-roues arrière sous 50 N diminuent respectivement de 11 % et de 5 % face au réglage précédent avec l’embout déjà masqué. La vitesse moyenne de sortie varie de moins de 0,1 km/h dans ces deux séries et dans les accélérations rejouées. Au freinage à 50 % dans les 16 virages réservés, les pas-roues arrière bloqués passent de 22 à 9, avec zéro à l’avant. À 100 %, ils passent de 327 à 265 à l’arrière et de 329 à 369 à l’avant. Ces freinages appliquent une commande fixe aux états du journal. Les rejeux restaurent la pose, les états de roue et les valeurs journalisées de la transmission. Les températures par parcelle et les temporisations de boîte restent approximées. Le ressenti à la manette reste à vérifier.

L’itération initiale, évaluée sur le roulage `1795288054769`, avait réduit de 13,2 % l’impulsion cumulée sur six réceptions, avec davantage de dérive dans les virages naturels. Elle avait retenu 220 N/mm, 1 250 N·s/m et 1 950 N·s/m à l’arrière, avec 74 % de frein à l’avant.

## Carrosserie et validation

Le relèvement de 65 mm s’applique à la carrosserie affichée, à son collider et aux appuis sous caisse. Le dessus des deux ailes arrière reçoit une correction visuelle supplémentaire jusqu’à 27 mm, avec un raccord progressif vers les panneaux voisins. L’embout central utilise l’alpha de `amcdbodf.dds` sur sa seule face d’extrémité, pour le rendu et le contact. Le balayage de l’enveloppe supérieure du pneu sous la carrosserie affichée couvre les quatre roues, la compression par pas de 1 mm et 41 positions de crémaillère à l’avant. Sur une grille affinée à 0,25 mm, la marge minimale en pleine compression est de 30,1 mm à l’avant et 7,6 mm à l’arrière.

Le mode F8 montre les bras, les cônes, les amortisseurs et leurs rapports de mouvement. Le lancement de la Mini au départ de Finlande 1 a été vérifié depuis la feuille de départ du menu Rallye. Le PDF d’épure et les 362 échantillons de cinématique sont dans `target/exports/mini-suspension/`.

```powershell
cargo test --release --locked --features acoustics mini_closes -- --nocapture
cargo test --release --locked --features acoustics drives_installed_sdk_cars_on_finland -- --ignored
target/release/cmr2-import.exe --check-car mini
target/release/cmr2-import.exe --drive --car mini
```
