# Lancia Stratos HF Groupe 4 · Épure des suspensions

Le profil représente une Stratos HF 12 soupapes en configuration terre, sur la base de l’homologation FIA 640. Les trois dimensions au neutre viennent de la fiche Lancia-Bertone. Les ancrages dans le repère du moyeu sont une reconstruction d’après les pièces photographiées, les descriptions Lancia et les contraintes de fermeture du modèle.

## Réglage terre · Finlande 1

Le réglage de référence se roule au cran central, en gravier sec. Les premiers retours en jeu confirment une amélioration au niveau du différentiel. La carrosserie visible est abaissée de 25 mm supplémentaires pour retrouver l'apparence recherchée au cran bas. Le dessus des ailes arrière est retouché localement pour dégager le pneu sur toute sa course. La silhouette et le dégagement en vue oblique restent à confirmer en jeu. Les comparaisons à entrées identiques sont effectuées dans le simulateur à partir des CSV.

| Réglage au centre | Avant | Arrière |
|---|---:|---:|
| Ressort au combiné (N/mm) | 34 | 43 |
| Compression (N·s/m) | 2 350 | 2 900 |
| Détente (N·s/m) | 3 300 | 3 500 |
| Diamètre de barre (mm) | 14,3 | 13,0 |
| Pince statique par roue (°) | 0,00 | 0,35 |

La fenêtre des butées hydrauliques est de 102 mm sur la course de l'articulation, avec un coefficient de 18 000 N·s/m et un genou de 3,2 m/s. Le différentiel arrière terre utilise 36 N·m de précharge et des coefficients de verrouillage de 0,06 sous couple et 0,14 en retenue. La souplesse de crémaillère (`steering_compliance_scale`) est alignée sur la 206 à 0,80.

## Kit asphalte · France 1 et cartes SDK asphalte

Le kit asphalte (`tarmac_suspension` dans `cars/stratos/car.json`, activé par défaut en France et sur les spéciales SDK asphalte au cran central `suspension: 10`, hauteur `−24 mm`, direction à `60 ms`) partage les ancrages de `suspension.json` et réduit la course utile à 170 mm. Les largeurs de pneus virtuels, l'empreinte au sol et les traces de gomme reprennent directement les largeurs visuelles mesurées sur `stra1N.c3d` : **240 mm à l'avant** et **325 mm à l'arrière** (contre 242 mm aux quatre roues sur la 206 WRC de référence).

| Kit asphalte (cran central) | Avant | Arrière |
|---|---:|---:|
| Largeur de pneu visuel / virtuel (mm) | 240 | 325 |
| Course compression / détente (mm) | 118 / 68 | 120 / 66 |
| Ressort au combiné (N/mm) | 51 | 48 |
| Compression (N·s/m) | 4 000 | 3 700 |
| Détente (N·s/m) | 5 900 | 5 700 |
| Diamètre de barre (mm) | 15,0 | 13,6 |
| Carrossage statique total (°) | −2,70 | −2,20 |
| Pince statique par roue (°) | −0,05 | +0,35 |

Le différentiel arrière asphalte (`tarmac_rear_differential`) utilise 40 N·m de précharge et des coefficients de verrouillage de 0,20 sous couple et 0,14 en retenue. Le tarage reste volontairement souple et progressif (~2,04 Hz AV / ~2,09 Hz AR) dans l'esprit Groupe 4 années 70, avec une fenêtre hydraulique portée à 36 mm (`18 000 / 21 000 N·s/m`) pour absorber les plus grosses compressions sans fin de course mécanique.

### Réglage après les roulages naturels

Les deux dernières passes (`1795229606288` et `1795229818224`) fournissent 141 fenêtres indépendantes dans le temps, dont 22 départs en dérive sous les gaz, 20 à peu de gaz, 39 réceptions avec contact de caisse et 20 accélérations en ligne. Les deux passes précédentes fournissent 142 fenêtres supplémentaires issues du même réglage. Les comparaisons reprennent la pose, le débattement, les vitesses et les commandes des CSV. La reconstruction des températures par parcelle et des temporisations de boîte reste approximative.

Le réglage combine moins de verrouillage sous les gaz (0,20 → 0,06), un peu plus en retenue (0,08 → 0,14), un coefficient de grip arrière de 1,04 → 1,08 et une entrée en action hydraulique avancée de 15 mm (87 → 102 mm). La hauteur statique, les barres, les ressorts et le décalage visuel sont conservés.

Dans les deux dernières passes, le pic moyen de dérive baisse de 5,9° sous les gaz et de 3,4° à peu de gaz. L'impulsion cumulée de carrosserie sur les réceptions baisse de 12,6 %. Une fenêtre avec contact disparaît sur 39, avec des pics de butée au 95e percentile en hausse de 9,6 % à l'avant et 6,1 % à l'arrière. Les deux passes précédentes donnent respectivement −5,1°, −3,0° et −12,6 % pour la dérive et les impulsions. La vitesse de sortie médiane en accélération reste à moins de 0,2 km/h de la référence. Sur 40 freinages simulés à 70 % depuis les états roulés, vingt en ligne et vingt en courbe, aucun blocage n'est relevé et les écarts médians de vitesse de sortie restent sous 0,04 km/h. Le comportement avec le nouveau profil reste à confirmer en jeu.

### Validation après la remontée visuelle

Les CSV `1795228283068` et `1795228527542`, enregistrés le 21 novembre 2026 avec le même réglage central après la mise à jour, couvrent 233,2 s et 203,3 s de simulation. Les deux sont continus à 120 Hz et sans marque F9. Sur le gravier au-dessus de 25 km/h et hors contact de caisse ou de décor, la dérive absolue dépasse 32° pendant 6,5 % et 11,3 % du temps, contre 10,3 % et 10,2 % dans les deux fichiers précédents. Les vitesses et les trajectoires varient selon les passes. Le résultat justifie de conserver le réglage comme référence de comparaison sans lui attribuer un gain reproductible.

À 2 min 24 s dans le dernier fichier, vers X 486 / Z 1198, la dérive dépasse 28° avec les quatre roues en appui, sans intervention des butées et avec 30 à 42 % de glissement longitudinal aux roues arrière sous plein gaz. Une dérive d'environ 42° apparaît aussi sans gaz ni frein dans la passe précédente, vers X 752 / Z 358, après un braquage appuyé autour de 106 km/h.

Les deux passes ne déclenchent aucune fin de course mécanique ni les trois appuis sous châssis. Le maillage de collision touche néanmoins le sol. Après le saut vers X 782 / Z 742, les deux passes enregistrent environ 0,6 s sans appui des quatre pneus, puis un contact de carrosserie. La dernière passe présente aussi deux impulsions fortes après le saut vers X 1318 / Z 1218, à 191,90 et 191,98 s. Ces événements donnent des fenêtres distinctes pour examiner la réception et le contact du maillage avec le relief. Le dégagement visuel de l'aile en jeu reste à confirmer sur image.

### Roulages de suivi précédents

Les CSV `1795225475899` et `1795225978880` ont été enregistrés au centre. Les passages proches de 105 km/h sur la première bosse (vers X 936 / Z 264) ne présentent pas de contact de caisse dans la fenêtre immédiate de réception. Sur 574 s de gravier au-dessus de 25 km/h hors chocs, la dérive absolue de caisse dépasse 32° pendant environ un dixième du temps. Plusieurs départs en dérive se produisent avec les quatre roues en appui et sans butée marquée.

Le réglage arrière abaisse le diamètre de barre de 14,1 à 13 mm (environ −28 % en torsion), réduit la détente de 3 800 à 3 500 N·s/m et porte la pince par roue de 0,15° à 0,60°. Sur 134 fenêtres rejouées de 0,6 à 0,67 s, les 29 départs en dérive sous gaz et les 23 à peu de gaz donnent respectivement environ −1,0° et −0,6° au pic moyen de dérive. Le cumul des pas-roues arrière sous 50 N baisse de 2,6 %. Le second fichier donne la même direction de résultat. Les deux variantes reproduisent cinq fenêtres avec contact de caisse ou de sous-caisse et zéro fin de course mécanique importante en compression. Ralentir la direction a accru la dérive sur les corrections enregistrées. Le rejeu restaure les températures et pressions initiales et approxime les états thermiques par parcelle et les temporisations de boîte.

### Dégagement vertical des ailes et assiette visuelle

Le décalage de la carrosserie visible est de +96,5 mm, soit 25 mm de moins que le réglage précédent à +121,5 mm et 28,5 mm de moins que le réglage initial à +125 mm. Le relèvement local de l'épaulement des ailes arrière atteint 30 mm et s'estompe vers les panneaux voisins. Il est appliqué après la construction du maillage de collision. Le pilote accepte un chevauchement limité à la lèvre latérale et privilégie l'absence de traversée du dessus de l'aile.

Le contrôle compare les enveloppes supérieures du pneu et de la carrosserie masquée en projection verticale, là où leurs empreintes au sol se recouvrent. Le balayage des quatre roues couvre la course sur un pas de 1 mm en compression et 41 positions de crémaillère à l'avant. Les minima sont affinés sur une grille locale de 0,25 mm. Le pire cas à l'avant reste à pleine compression et pleine crémaillère.

| Compression de l'articulation | Marge avant initiale (mm) | Marge arrière initiale (mm) | Marge avant actuelle (mm) | Marge arrière actuelle (mm) |
|---|---:|---:|---:|---:|
| 120 mm | 50,3 | 26,2 | 21,8 | 27,7 |
| 140 mm | 45,8 | 10,9 | 17,3 | 12,4 |
| Compression maximale (145 mm avant, 150 mm arrière) | 45,1 | 3,5 | 16,6 | 5,0 |

À +125 mm, les deux passes `1795231346387` et `1795231553729` donnaient une marge estimée d'au moins 49 mm à l'avant et 26 mm à l'arrière aux positions effectivement roulées. Un premier abaissement uniforme de 3,5 mm amenait la marge arrière près de zéro à pleine compression. L'étude d'une assiette plongeante à partir de +125 mm montrait que l'abaissement de 20 mm à l'avant, autour de l'essieu arrière, laissait 25,0 mm devant et 3,7 mm derrière. À 30 mm, les marges étaient de 15,0 et 3,9 mm. Le test `stratos_body_lift_only_moves_visible_body_vertices` contrôle l'isolation du décalage et de la retouche actuels.

### Première mise au point

Les CSV `1795223805166`, `1795224144917` et `1795224373958` comparaient le centre et les deux extrêmes. La fréquence de dépassement de 1 kN de butée à l'arrière allait d'environ 0,6–0,7 % en haut à 1,9–2,1 % en bas, avec 0,9 % au milieu. Le cran haut approchait la limite de détente avant. Sur 169 courts rejeux, le réglage hydraulique et la barre avant retenus réduisaient d'environ 10 % le 95e percentile des pics hydrauliques sur les bosses et réceptions. Dans les 92 fenêtres de vérification, les pas-roues avant sous 50 N baissaient de 6,9 %. Les sauvegardes des profils antérieurs sont dans `target/stratos-suspension-before-finland-v1.json` et `target/stratos-suspension-before-finland-v2.json`.

| Dimension au neutre | Référence | Profil |
|---|---|---:|
| Empattement | FIA 640 p. 2, manuel Lancia p. 28 | 2 180 mm |
| Voie avant | Idem | 1 430 mm |
| Voie arrière | Idem | 1 460 mm |
| Masse en ordre de marche | FIA 640 p. 2, manuel Lancia p. 28 | 980 kg |

Les pivots bruts du modèle PC donnaient un empattement de 2 193 mm et des voies d’environ 1 354 et 1 437 mm. Le manifeste replace les moyeux à la cote homologuée, conserve la hauteur moyenne d’origine et recentre les voies. Le maillage et le collider de chaque roue suivent leur moyeu. Ce choix fixe la monte nominale du profil. Les variantes de jantes de rallye pouvaient changer la voie.

## Architecture documentée

- **Avant.** Quadrilatère transversal avec bras supérieur, bras inférieur et tirant de réaction vers l’avant. Le tirant et le bras inférieur forment dans le solveur un triangle équivalent à deux ancrages châssis. Les deux rotules du porte-moyeu fixent l’axe de pivot. Le ressort et l’amortisseur coaxiaux s’appuient sur le bras inférieur. La crémaillère déplace les biellettes de direction. La barre antiroulis agit sur le bras inférieur. [Manuel Lancia, p. 26 et 24–25](https://www.schede-tecniche.it/automobili/manuale-uso-e-manutenzione-automobile-Lancia-HF-STRATOS.pdf) · [FIA 640, photo D et extension 8/5V](https://historicdb.fia.com/sites/default/files/car_attachment/1662976801/homologation_form_number_640_group_4.pdf)
- **Arrière.** Jambe MacPherson avec ressort coaxial, triangle transversal inférieur inversé et tirant de réaction vers l’avant. Le triangle a un sommet intérieur et deux points autour du pied du porte-moyeu. Le modèle ferme les deux branches du triangle au même sommet, avec le tirant repris au point extérieur avant. Le pied de jambe est déporté de cette articulation. La variation de pince résulte des longueurs de ces éléments. La barre antiroulis suit le mouvement du triangle inversé. [Manuel Lancia, p. 26](https://www.schede-tecniche.it/automobili/manuale-uso-e-manutenzione-automobile-Lancia-HF-STRATOS.pdf) · [FIA 640, photo E et bras renforcé 82324072](https://historicdb.fia.com/sites/default/files/car_attachment/1662976801/homologation_form_number_640_group_4.pdf) · [Témoignage de l’ingénieur Pierugo Gobbato, AISA, p. 4](https://www.aisastoryauto.it/wp-content/uploads/2015/02/AISA-Monografia45-Stratos.pdf)
- **Variantes.** Les extensions FIA montrent notamment la fixation Safari des amortisseurs avant et des bras renforcés. Les photos de l’essai 1976 documentent le montage Stradale et celles de la voiture d’Erik Comas illustrent une préparation historique ultérieure. Elles renseignent l’implantation générale. Le manuel de route décrit trois positions de réglage antiroulis et une plage de réglage de hauteur de 35 mm. Le profil terre conserve la plage du SDK et fixe un tarage par essieu. [FIA 640, extensions 4/3V et 8/5V](https://historicdb.fia.com/sites/default/files/car_attachment/1662976801/homologation_form_number_640_group_4.pdf) · [Essai Motor Sport, juillet 1976](https://www.motorsportmagazine.com/archive/article/july-1976/79/the-lancia-stratos-v6/) · [Essai Échappement, avril 2016](https://www.kunoschaer.ch/images/upload/Lancia_Stratos_Echappement_April_2016.pdf)

## Cotes et conventions

`suspension.json` contient les coordonnées du demi-train gauche en millimètres depuis son moyeu neutre. X positif vers l’extérieur, Y vers le haut, Z vers l’avant. Le solveur reflète X pour la roue droite. Carrossage négatif avec le sommet du pneu vers la caisse. Pince positive vers l’intérieur. Les champs historiques prennent le sens suivant pour ce profil.

| Champ | Avant | Arrière |
|---|---|---|
| `ball_mm` | Rotule inférieure | Articulation extérieure avant du triangle |
| `arm_pivots_mm` | Ancrage du bras inférieur, puis du tirant avant | Sommet intérieur du triangle, puis ancrage du tirant avant |
| `link_upright_mm` | Rotule de biellette de direction | Articulation extérieure arrière du triangle |
| `link_inboard_mm` | Rotule de crémaillère au neutre | Sommet intérieur commun avec le premier ancrage |
| `top_mount_mm` | Fixation châssis du combiné | Tête de jambe |
| `upper_arm` | Deux ancrages supérieurs, rotule et pied de combiné sur le bras inférieur | — |
| `inverted_arm` | — | Pied de jambe solidaire du porte-moyeu |

Les photos FIA sont en perspective et dépourvues d’échelle exploitable aux ancrages. Les coordonnées XYZ ont été ajustées dans l’enveloppe du véhicule en tenant compte de l’orientation visible des pièces, d’un gain de carrossage avant en compression et d’une variation de pince arrière modérée près de l’assiette. Les chiffres au millimètre identifient les entrées du calcul. Les angles statiques, bras de levier, diamètres de barres, longueurs de course, monte terre et lois d’amortissement restent estimés. Les ressorts sont réglés à 34 et 43 N/mm au combiné. Avec le rapport de mouvement statique calculé (0,75 et 0,95), cela correspond à environ 19 et 39 N/mm à la roue, avant l’effet de géométrie sous précharge et de la barre.

## Résultats de la cinématique

Balayage à crémaillère centrée, châssis fixe, angles géométriques au moyeu gauche. La course ci-dessous est la verticale réelle du moyeu. Le fichier JSON définit les limites sur la verticale de l’articulation inférieure.

| Mesure | Avant détente | Avant neutre | Avant compression | Arrière détente | Arrière neutre | Arrière compression |
|---|---:|---:|---:|---:|---:|---:|
| Course verticale du moyeu (mm) | −125,6 | 0 | +150,6 | −129,8 | 0 | +151,2 |
| Carrossage (°) | −0,72 | −1,20 | −5,96 | +3,25 | −1,50 | −3,24 |
| Pince par roue (°) | −0,92 | 0,00 | +0,23 | +2,73 | +0,35 | +2,42 |
| Course du combiné (mm) | −93,7 | 0 | +115,3 | −119,4 | 0 | +152,0 |

À l’assiette, les centres de roulis cinématiques sont à environ 19 mm et 77 mm au-dessus des contacts théoriques au sol. Le braquage en butée est de 32,8° côté intérieur et 30,6° côté extérieur (`rack_half_stroke_mm = 76`), avec un bump steer avant ramené à +0,23° à pleine compression (et < 0,21° sur toute la plage asphalte). Sur la plage utile asphalte (−42 mm à +46 mm), la pince arrière varie entre +0,34° et +0,68°. L’écart de braquage intérieur/extérieur et les courbes avec le débattement restent à mesurer sur une vraie Groupe 4.

## Vérification

Les deux faces d’extrémité des échappements utilisent l’alpha de `alsdbodf.dds`. Le rendu et le maillage de collision suivent ce contour. Le contrôle automatisé vérifie les deux faces dans les ressources PC. L’apparence en caméra extérieure et l’effet sur les réceptions de la Stratos restent à vérifier en roulage.

```powershell
cargo test --release --locked stratos_closes -- --nocapture
cargo test --release --locked drives_installed_sdk_cars_on_finland -- --ignored
target/release/cmr2-import.exe --check-car stratos
target/release/cmr2-import.exe --drive --car stratos
```

Le premier test échantillonne les deux essieux et émet les séries `STRATOS` de l’épure. Les lignes contiennent l’essieu (0 avant, 1 arrière), le débattement du moyeu, le carrossage, la pince, le rapport de mouvement, la compression du combiné et le déplacement transversal du moyeu. Il vérifie les contraintes mécaniques, la symétrie, le braquage et la torsion nulle des barres en débattement symétrique. Le second charge le modèle installé et vérifie les voies, l’empattement, la tenue au départ et l’accélération sur Finlande 1. En jeu, F8 montre la géométrie et les mesures de roue. Un relevé 3D d’une Groupe 4 identifiée, avec hauteur et monte connues, permettrait de remplacer les ancrages estimés et de valider les courbes.
