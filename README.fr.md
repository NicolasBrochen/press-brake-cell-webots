# Cellule de pliage robotisée (Webots R2025a)

*[English version](README.md)*

Un robot UR20 équipé d'un préhenseur à ventouses OnRobot VGP20 alimente une presse plieuse Amada 100 t / 3 m. Il
prend des flans d'acier de 2 mm sur une pile, les présente contre la butée arrière, **accompagne la tôle pendant chaque
pli** et dépose les profilés finis sur une palette Euro. La cellule produit deux pièces : un U et un Z.

> **CAO de tiers.** La cellule repose sur des modèles CAO de fabricants et de la communauté qui ne sont couverts par
> *aucune* licence accordée ici. Lire
> [Crédits et licences](#crédits-et-licences) avant toute réutilisation ou redistribution.

## Vidéos

**Animation 3D interactive (sans installation) :** <https://nicolasbrochen.github.io/press-brake-cell-webots/>
(profilé U et profilé Z, construite par `tools/build_site.sh`).

| Profilé en U | Profilé en Z |
|---|---|
| [![Un cycle U](docs/cycle_U.jpg)](docs/cycle_U.mp4) | [![Un cycle Z](docs/cycle_Z.jpg)](docs/cycle_Z.mp4) |

## Les deux pièces

Toutes deux ont deux plis à 90°, des ailes de 60 mm et un flan de 400 mm de long.

| | `U` | `Z` |
|---|---|---|
| Flan | 400 x 300 x 2 mm, 1,9 kg | 400 x 395 x 2 mm, 2,5 kg |
| Ailes | du même côté | de part et d'autre |
| Section extérieure (fond x hauteur) | 184 x 62 mm | 279 x 122 mm |
| Monde | `worlds/bending_cell.wbt` | `worlds/bending_cell_Z.wbt` |
| Temps de cycle simulé (moyenne sur 6 pièces) | 78,5 s (46 pièces/h) | 85,3 s (42 pièces/h) |
| Plan de palettisation | 3 colonnes x 2 rangées x 3 couches = 18 | 2 colonnes x 2 rangées x 3 couches = 12 |

Les deux productions de 6 flans ont tourné avec des plis à 89,99°, sans défaut ni contact du robot.

Le fond du Z est large (275 mm entre lignes de pli) pour que le préhenseur, et le poignet sous lui, puissent tenir le
fond par dessous au second pli, entre la matrice, la table de la presse et la première aile qui pend.

Le catalogue des pièces est `PARTS` dans `controllers/common/layout.py`, la largeur du flan de chacune `PART_BLANK_W`.
Les outils et les tests choisissent la pièce avec la variable d'environnement `BENDING_PART` (`U` par défaut). Le monde
Z porte sa pièce (`controllerArgs "--part=Z"`), lue par le robot et l'automate ; l'automate s'arrête en défaut si les
flans du monde ne correspondent pas.

## Cycle

**Profilé en U**

1. Prise du flan sur la pile, par-dessus (canaux de vide ABCD).
2. Pose sur le poste de centrage ajouré (4 patins) ; l'automate recale le flan.
3. Reprise par dessous (BCD), mise en butée arrière, **pli 1** avec suivi de tôle.
4. Retour au poste de centrage, le préhenseur change de côté (CD).
5. Présentation après un demi-tour, **pli 2** avec suivi de tôle.
6. La pièce est retournée (fond en haut) et posée sur la palette.

**Profilé en Z**

1. Comme le U jusqu'à la fin du **pli 1**.
2. Pose au poste de centrage, aile en l'air, puis prise du fond **par dessus** (ABCD).
3. Retournement en allant à la presse : la même prise se retrouve dessous. **Pli 2** avec suivi de tôle.
4. Nouveau retournement et dépose sur la palette.

La colonne lumineuse indique : vert = production ; orange = attente, pile vide, palette pleine ou défaut acquitté ;
rouge = défaut.

### Défaut et redémarrage

Défauts surveillés : erreur du robot ou de la presse, délai dépassé, flan absent ou mal placé sur la pile, flans d'une
autre pièce, contact du bras ou du préhenseur avec la cellule. Le robot est alors arrêté sur place et le message
s'affiche dans la console et la vue 3D. La presse n'a pas de commande d'arrêt : une course commencée se termine.

Cliquer dans la vue 3D, corriger la cause, puis **A** (acquitter) et **R** (redémarrer). R est refusé avant A. La
pièce en cours est retirée de la cellule (sauf si elle est intacte sur la pile ou déjà sur la palette), le robot
revient au repos et la production reprend avec le flan suivant. Défauts et redémarrage n'ont été essayés que sur le U.

## Prérequis

- Webots R2025a et Python 3 (les contrôleurs n'utilisent que la bibliothèque standard).
- [`uv`](https://docs.astral.sh/uv/) pour les tests, les vérifications hors ligne et les conversions de CAO.
- Les deux fichiers STEP ci-dessous, pour régénérer les maillages absents de git.
- Sous WSL, pour `tools/run_windows.sh` : Webots et Python installés côté Windows.

### Régénérer les maillages (facultatif)

Les maillages Amada et OnRobot sont dans le dépôt. Pour les régénérer, les STEP sont à obtenir soi-même, selon leurs
conditions :

- `cad/amada/Amada 100-3 Bending Machine.stp` : modèle communautaire d'une presse Amada 100-3 ;
- `cad/onrobot/315_vgp20_tool.step` : modèle VGP20 d'OnRobot.

```bash
uv run --no-project --python 3.12 --with cadquery-ocp python -I tools/amada_to_meshes.py \
    "cad/amada/Amada 100-3 Bending Machine.stp" protos/meshes/amada --proto protos/PressBrake.proto

uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
    python -I tools/onrobot_vgp20_to_meshes.py cad/onrobot/315_vgp20_tool.step
```

## Lancer la cellule

```bash
webots worlds/bending_cell.wbt                 # U, Linux, avec fenêtre
webots worlds/bending_cell_Z.wbt               # Z
CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt
```

`CELL_PLC_QUIT=1` ferme Webots à la fin de la production ou au premier défaut (code 0 sans défaut, 1 sinon).

Depuis WSL avec Webots pour Windows :

```bash
tools/run_windows.sh                           # fenêtre, temps réel
tools/run_windows.sh --batch                   # sans rendu ; échoue sur tout défaut ou contact
BENDING_PART=Z tools/run_windows.sh            # profilé en Z
```

Le script recopie le projet dans `%LOCALAPPDATA%\Temp\plieuse-build` (`plieuse-build-Z` pour le Z) avant chaque
lancement : ce qui est modifié dans cette copie est perdu.

## Générer

```bash
python3 tools/gen_world.py                     # worlds/bending_cell.wbt (--no-plc : sans automate)
BENDING_PART=Z python3 tools/gen_world.py      # worlds/bending_cell_Z.wbt : régénérer les deux

# PROTO de la presse seul, à partir des maillages existants, après un changement de cotes
python3 tools/amada_to_meshes.py - protos/meshes/amada --proto protos/PressBrake.proto --from-json
```

Les fichiers générés (`bending_cell*.wbt`, `PressBrake.proto`, `SheetVacuumGripper.proto`) ne se modifient pas à la
main.

## Vérifier

```bash
uv run --no-project --with pytest pytest tests/test_bending.py -q       # géométrie du pliage, deux pièces
python3 controllers/robot/ur20_kin.py                                   # cinématique UR20
python3 controllers/press_brake/check_clearance.py                      # tôle contre outillage
uv run --no-project --with numpy --with scipy tools/check_reach.py      # trajectoires, dégagements
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_sheet.wbt   # ou test_press, test_robot
```

Préfixer `check_clearance.py` et `check_reach.py` par `BENDING_PART=Z` pour le Z. Après tout changement de
`layout.py`, de la presse ou des postes : régénérer les mondes, puis relancer `check_reach.py` et les deux productions.

## Fichiers

| Chemin | Rôle |
|---|---|
| `controllers/common/layout.py` | **toutes les cotes de la cellule** (source unique) et le catalogue des pièces |
| `controllers/common/bending.py` | pliage en l'air, flan développé, suivi de tôle |
| `controllers/cell_plc/` | automate de production (superviseur, colonne lumineuse, défauts) |
| `controllers/robot/` | cinématique, trajectoires, postes et jobs (`cell_poses.py`), canaux de vide |
| `controllers/press_brake/` | cycle de la presse, butée arrière, cotes de l'outillage |
| `controllers/test_*/`, `controllers/video_recorder/` | superviseurs de test, enregistrement vidéo |
| `protos/` | presse, robot, préhenseur, tôle pliable (`BentSheet`), équipements d'atelier |
| `worlds/` | `bending_cell*.wbt` (générés) et `test_*.wbt` |
| `tools/` | générateur du monde, conversions de CAO, vérification des trajectoires, lancement Windows, vidéo |
| `tests/` | tests de la géométrie du pliage |
| `docs/` | vidéos, missions, rapports et demandes du développement (originaux français en `*.fr.md`) |

Interfaces entre contrôleurs (canaux radio, messages, DEF, conventions d'angle) : [`CLAUDE.md`](CLAUDE.md), original
français dans [`CLAUDE.fr.md`](CLAUDE.fr.md).

## Procédé et limites de la simulation

- Pliage en l'air, matrice V16 à 88°, poinçon R0,8 ; rayon formé 2,56 mm, facteur K 0,33, retour élastique 0,99.
  Ordres de grandeur d'atelier, **non mesurés** sur une machine : des cotes réelles demanderaient un pli d'essai.
- Le vide n'est pas simulé : la tôle est attachée au préhenseur par le superviseur quand les ventouses sont sur une
  face plane. La tenue n'a été qu'estimée hors ligne.
- La tôle n'a pas de physique (ni gravité ni empilage réel) : ses poses sur la pile et la palette sont exactes par
  construction.
- Le scrutateur laser est décoratif. Rien ici n'est une analyse de sécurité.

## Crédits et licences

Aucune licence n'est encore choisie pour le code propre au projet. Les éléments de tiers ci-dessous gardent les
conditions de leurs propriétaires.

| Élément | Origine | Conditions |
|---|---|---|
| Presse Amada 100-3 (`PressBrake.proto`, `meshes/amada`) | modèle CAO communautaire (Autodesk Inventor, 2013) ; poinçon et matrice ajoutés | **aucune licence connue** ; maillages inclus, convertis par ce projet |
| Préhenseur OnRobot VGP20 (`SheetVacuumGripper.proto`, `meshes/onrobot_vgp20`) | CAO du fabricant | conditions du fabricant ; maillages inclus, convertis par ce projet |
| Robot UR20 (`UR20Cad.proto`, `meshes/ur20`) | STEP officiel © Universal Robots A/S ; paramètres DH officiels | conditions d'Universal Robots sur la documentation graphique (copie avec les maillages) |
| Scrutateur SICK microScan3 | CAO du fabricant (SICK AG) | pas de redistribution sans accord du propriétaire |
| Colonne Werma KombiSIGN 71 | export TraceParts / RS Components | pas de redistribution sans accord du propriétaire |
| Armoire Rittal TS 8 | CADENAS PARTcommunity (en-tête STEP : CC BY-ND 4.0) | conditions CADENAS (copie avec les maillages) |
| Textures et fond d'atelier | projets Webots R2025a (Cyberbotics), chargés par URL | conditions de Webots |

Les marques et logos appartiennent à leurs propriétaires. Les vidéos montrent ces modèles CAO.
