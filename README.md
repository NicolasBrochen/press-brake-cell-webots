# Cellule de pliage robotisée (Webots R2025a)

Un robot UR20 équipé d'un préhenseur à ventouses OnRobot VGP20 alimente une presse plieuse Amada 100 t / 3 m : il
prend des flans d'acier de 400 x 300 x 2 mm (1,9 kg) sur une pile, accompagne la tôle pendant chaque pli et dépose
sur une palette des profilés en U (extérieur : fond 184 mm, ailes 62 mm).

> **Projet privé.** Il contient des CAO de fabricants et un modèle communautaire sans licence connue : rien n'est
> publiable sans accord. Voir [Crédits et licences](#crédits-et-licences).

## Cycle d'une pièce

1. Prise du flan sur la pile, par-dessus (canaux ABCD).
2. Pose sur le poste de centrage ajouré (4 patins) ; l'automate recale le flan.
3. Reprise par dessous (canaux BCD), mise en butée arrière, **pli 1** avec suivi de tôle.
4. Retour au poste de centrage, le préhenseur change de côté (canaux CD).
5. Mise en butée après retournement de 180°, **pli 2** avec suivi de tôle.
6. La pièce est retournée (fond en haut) et posée sur la palette (3 colonnes x 2 rangées x 3 couches).

Production simulée des 6 flans de la pile : **78,5 s par pièce** en moyenne (46 pièces/h), plis à 89,99°, aucun
défaut, aucun contact du robot.

La colonne lumineuse indique : vert = production ; orange = attente, pile vide, palette pleine ou défaut acquitté ;
rouge = défaut.

### Défaut et redémarrage

Défauts surveillés : erreur du robot ou de la presse, délai dépassé, flan absent ou mal placé sur la pile, contact du
bras ou du préhenseur. Le robot est alors arrêté sur place et le message s'affiche dans la console et la vue 3D. La
presse n'a pas de commande d'arrêt : une course commencée se termine.

Cliquer dans la vue 3D, corriger la cause, puis **A** (acquitter) et **R** (redémarrer). R est refusé avant A. Le flan
en cours est retiré de la cellule (sauf s'il est intact sur la pile ou déjà posé sur la palette), le robot revient en
position de repos et la production reprend avec le flan suivant.

## Prérequis

- Webots R2025a et Python 3 (les contrôleurs n'utilisent que la bibliothèque standard).
- [`uv`](https://docs.astral.sh/uv/) pour les tests, les vérifications hors ligne et les conversions de CAO.
- Les maillages Amada et OnRobot **ne sont pas dans git**. Sans eux le monde ne se charge pas : placer les STEP dans
  `cad/amada/` et `cad/onrobot/`, puis lancer les conversions ci-dessous.
- Sous WSL, pour `tools/run_windows.sh` : Webots et Python installés côté Windows.

## Lancer la cellule

```bash
webots worlds/bending_cell.wbt                 # Linux, avec fenêtre
tools/run_windows.sh                           # depuis WSL : Webots Windows, temps réel
tools/run_windows.sh --batch                   # idem sans rendu ; échoue sur tout défaut ou contact
CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt
```

`CELL_PLC_QUIT=1` ferme Webots à la fin de la production ou au premier défaut (code 0 sans défaut, 1 sinon).

`tools/run_windows.sh` recopie le projet dans `%LOCALAPPDATA%\Temp\plieuse-build` avant chaque lancement : ce qui est
modifié dans cette copie est perdu.

## Générer

```bash
python3 tools/gen_world.py                     # worlds/bending_cell.wbt (--no-plc : sans automate)

# presse : conversion complète depuis le STEP, puis PROTO seul après un changement de cotes
uv run --no-project --python 3.12 --with cadquery-ocp python -I tools/amada_to_meshes.py \
    "cad/amada/Amada 100-3 Bending Machine.stp" protos/meshes/amada --proto protos/PressBrake.proto
python3 tools/amada_to_meshes.py - protos/meshes/amada --proto protos/PressBrake.proto --from-json

# préhenseur
uv run --no-project --python 3.12 --with cadquery-ocp --with numpy --with fast-simplification \
    python -I tools/onrobot_vgp20_to_meshes.py cad/onrobot/315_vgp20_tool.step
```

Les fichiers générés (`bending_cell.wbt`, `PressBrake.proto`, `SheetVacuumGripper.proto`) ne se modifient pas à la
main.

## Vérifier

```bash
uv run --no-project --with pytest pytest tests/test_bending.py -q       # géométrie du pliage
python3 controllers/robot/ur20_kin.py                                   # cinématique UR20
python3 controllers/press_brake/check_clearance.py                      # tôle contre outillage
uv run --no-project --with numpy --with scipy tools/check_reach.py      # trajectoires, dégagements
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_sheet.wbt   # ou test_press, test_robot
```

Après tout changement de `layout.py`, de la presse ou des postes : régénérer, puis relancer `check_reach.py` et la
production sans rendu.

## Fichiers

| Chemin | Rôle |
|---|---|
| `controllers/common/layout.py` | **toutes les cotes de la cellule** (source unique) |
| `controllers/common/bending.py` | pliage en l'air, flan développé, suivi de tôle |
| `controllers/cell_plc/` | automate de production (superviseur, colonne lumineuse) |
| `controllers/robot/` | cinématique, trajectoires, postes et jobs (`cell_poses.py`), ventouses |
| `controllers/press_brake/` | cycle de la presse, butée arrière, cotes de l'outillage |
| `controllers/test_press/`, `controllers/test_sheet/` | superviseurs de test |
| `protos/` | presse, robot, préhenseur, tôle pliable (`BentSheet`), équipements d'atelier |
| `worlds/bending_cell.wbt` | cellule complète (généré) ; `worlds/test_*.wbt` : essais |
| `tools/` | générateur du monde, conversions de CAO, vérification des trajectoires, lancement Windows |
| `tests/` | tests de la géométrie du pliage |
| `docs/` | missions (`brief_*`), rapports (`report_*`), demandes entre agents (`requests_*`) |

Interfaces entre contrôleurs (canaux radio, messages, DEF, conventions d'angle) : `CLAUDE.md`.

## Procédé et limites de la simulation

- Pliage en l'air, matrice V16 à 88°, poinçon R0,8 ; rayon formé 2,56 mm, facteur K 0,33, retour élastique 0,99.
  Ces valeurs sont des ordres de grandeur d'atelier, **non mesurées** sur une machine : un pli d'essai serait
  nécessaire pour des cotes réelles.
- Le vide n'est pas simulé : la tôle est attachée au préhenseur par le superviseur quand les ventouses sont sur une
  face plane. La tôle n'a pas de physique (ni gravité ni empilage réel).
- Les poses sur la pile et la palette sont donc exactes par construction.
- Le scrutateur laser est décoratif ; l'ensemble n'est pas une analyse de sécurité.

## Crédits et licences

| Élément | Origine | Conditions |
|---|---|---|
| Presse Amada 100-3 (`PressBrake.proto`, `meshes/amada`) | modèle CAO communautaire (Autodesk Inventor, 2013) ; poinçon et matrice ajoutés | **aucune licence connue** : usage privé seulement |
| Préhenseur OnRobot VGP20 (`SheetVacuumGripper.proto`, `meshes/onrobot_vgp20`) | CAO du fabricant | ne publier ni le STEP, ni les maillages, ni le PROTO |
| Robot UR20 (`UR20Cad.proto`, `meshes/ur20`) | STEP officiel © Universal Robots A/S ; paramètres DH officiels | conditions UR sur la documentation graphique (copie dans le dossier des maillages) |
| Scrutateur SICK microScan3 | CAO du fabricant (SICK AG) | pas de redistribution sans accord |
| Colonne Werma KombiSIGN 71 | export TraceParts / RS Components | pas de redistribution sans accord |
| Armoire Rittal TS 8 | CADENAS PARTcommunity (en-tête STEP : CC BY-ND 4.0) | conditions CADENAS (copie dans le dossier des maillages) |
| Textures et fond d'atelier | projets Webots R2025a (Cyberbotics), chargés par URL | conditions de Webots |

Les marques et logos appartiennent à leurs propriétaires. `.gitignore` n'exclut aujourd'hui que `cad/` et les
maillages Amada et OnRobot : **avant toute publication ou tout partage du dépôt**, retirer aussi les autres CAO de
fabricants et les PROTO dérivés, ou obtenir les accords.
