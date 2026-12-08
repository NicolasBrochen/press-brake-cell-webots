# Rapport agent C, tour 5 — Z à âme élargie, prise par dessous

## Conclusion
**Mise à jour : confirmé sur le projet (voir « Tour 5 bis » en fin de rapport). Le Z est produit sur le monde officiel,
6 pièces, 0 défaut, 0 contact ; l'agent A peut faire la vidéo du Z.** Le texte ci-dessous date d'avant ce changement.

**Une âme de 235 mm ne suffit pas : sur le monde Z officiel, aucune pièce n'est produite.** Au pli 2, le poignet 2
heurte la table de la presse (contact dans Webots à la présentation, `present1`).

**Avec une âme de 275 mm (flan de 395 mm) tout passe, mais ce résultat est validé sur une COPIE du projet, pas sur le
projet** : 6 pièces, 0 défaut, 0 contact, 85,3 s par pièce, et la tenue au pli 2 passe d'un coefficient de 1,16 à
**6,5 au moins**.

**À faire par le maître** : `PART_BLANK_W = {"U": 0.300, "Z": 0.395}` dans `layout.py`, puis régénérer
`bending_cell_Z.wbt` (demande 21). Aucun code à changer.

**Puis un essai de confirmation sur le projet**, que je peux lancer sur demande (sinon le maître) :
```
BENDING_PART=Z uv run --no-project --with numpy --with scipy tools/check_reach.py
BENDING_PART=Z python3 controllers/robot/test_plc.py --write-world
webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_robot_Z.wbt
CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell_Z.wbt
```
**L'agent A doit attendre que cet essai passe pour la vidéo du Z.**

## Pourquoi 235 mm ne suffit pas
Le côté court du VGP20 (184 mm) tient bien entre le porte-matrice et l'aile pendante. Mais le préhenseur est droit :
le poignet pend **juste sous la prise**, et la table avance à 108 mm devant la ligne de pli.

| Centre du champ à la ligne de pli | Marge du poignet 2 | Âme nécessaire |
|---|---|---|
| 139 mm (âme 235) | **-29 mm** | 235 mm |
| 165 mm | -3 mm | 261 mm |
| 170 mm | +2 mm | 266 mm |
| 177 mm (âme 275, retenu) | environ +9 mm | 275 mm |

Minimum environ 267 mm ; je propose 275 mm pour garder environ 9 mm côté presse et 6 mm côté aile. Résultat identique
dans les deux sens du préhenseur. L'estimation de l'agent B (prise possible dès 235 mm) portait sur le préhenseur seul.

## Faits vérifiés
**Monde officiel (âme 235)** — `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr
worlds/bending_cell_Z.wbt` : `FAULT: contact of the arm / gripper with the cell at (-0.075, 0.942, 0.853) during
present1`, 0 pièce. `check_reach.py` : bras / presse -30,7 mm.

**Âme 275** — sur une copie de travail temporaire (elle peut disparaître ; le projet n'est pas modifié). Pour la
refaire : copier `controllers/`, `protos/` et `tools/` dans un dossier vide avec un sous-dossier `worlds/`, y remplacer
`"Z": 0.355` par `"Z": 0.395` dans `controllers/common/layout.py`, lancer `BENDING_PART=Z python3 tools/gen_world.py`,
puis les quatre commandes ci-dessus dans ce dossier. Résultats :
- `check_reach.py` : `ALL CHECKS PASSED` ; canaux ABCD au pli 2.
- `test_robot_Z.wbt` : 30 vérifications, 0 échec ; suivi 1,02 mm / 0,45°.
- Production : 6 pièces, 84,9 / 85,3 / 85,7 s, `faults: none ; arm contacts: 0`.
- Tenue au pli 2 (méthode de `report_C4` étendue aux 16 ventouses : 60 % de vide, 450 mm² par ventouse, accélérations
  des trajets réels ; calcul hors ligne) : demande / capacité 0,15 au pire, glissement 0,12.

**U (non-régression)** : liste des jobs identique à celle d'avant ; `check_reach.py` passe ; production 6 pièces,
78,5 s, `faults: none ; arm contacts: 0`.

Code : `cell_poses.py` `03a63e2f`, `robot.py` `75feb511`, `cell_plc.py` `24bdc0a0`, `check_reach.py` `80154668` ;
`layout.py` officiel `18b70883`, presse `e7bfb016`, mondes U `7ac89c65`, Z `0e27bdd5`.

## Séquence du Z (même liste de jobs que le U)
Pli 1 comme le U → pose au centrage, aile en l'air → sortie par dessous → prise de l'âme **par dessus** (4 canaux,
grand côté le long du pli) → retournement en allant à la presse : la même prise se retrouve **par dessous** → pli 2
avec suivi → nouveau retournement et dépose sur la palette.

**Palette du Z** : 2 colonnes (calculées d'après la largeur de la pièce) x 2 rangées x 3 couches = 12 pièces. Âme
légèrement inclinée, aile 1 en haut ; les couches s'emboîtent. Les pièces 5 et 6 de l'essai sont sur la couche 2.

## Fichiers modifiés
- `controllers/robot/cell_poses.py` : branche Z réécrite (la prise sur l'aile et le job `unload` sont supprimés).
- `tools/check_reach.py` : nouveau contrôle du préhenseur contre les **autres faces de la pièce tenue** (l'aile est à
  6 mm).

## Limites
- Tant que `layout.py` n'est pas changé, le monde Z du projet reste en défaut.
- La table de pile (400 mm) ne laisse que 2,5 mm de chaque côté au flan de 395 mm (sans effet en simulation).
- J'ai supprimé `worlds/test_robot_Z.wbt` (tour 4, périmé : flan de 300 mm et prise sur l'aile) ; la commande
  ci-dessus le régénère.
- Marges serrées au pli 2 : 6 mm vers l'aile, environ 9 mm vers la table, calculées sur des enveloppes.
- Défauts et redémarrage jamais essayés sur le Z ; non rejoués sur le U (automate et robot inchangés).
- Aucun rendu regardé.

## Tour 5 bis : fait
`layout.py` à `"Z": 0.395` et table de pile à 0,45 m (demande 22, appliquée par l'agent B, mondes régénérés). Cote de
table reportée dans `check_reach.py` et dans le banc robot (`test_plc.py`). Aucun autre changement de code.

| Sur le projet | U (non-régression) | Z |
|---|---|---|
| `check_reach.py` | `ALL CHECKS PASSED` | `ALL CHECKS PASSED` |
| Production, 6 pièces | 78,2 / 78,5 / 78,9 s | 84,9 / 85,3 / 85,7 s |
| Plis | 89,99° | 89,99° |
| Défauts / contacts | aucun / 0 | aucun / 0 |
| Banc robot | non rejoué (état du tour 4) | 30 vérifications, 0 échec ; suivi 1,02 mm / 0,45° |

Commandes : `BENDING_PART=U|Z uv run --no-project --with numpy --with scipy tools/check_reach.py` ;
`CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt` (et
`bending_cell_Z.wbt`) ; `worlds/test_robot_Z.wbt`.

Versions : `cell_poses.py` `03a63e2f`, `robot.py` `75feb511`, `cell_plc.py` `24bdc0a0`, `check_reach.py` `8e64d413`,
`layout.py` `1a827359`, presse `e7bfb016`, mondes U `4f8495cf`, Z `d4abf345`.

Restent vraies : la tenue au pli 2 est un calcul hors ligne ; les défauts et le redémarrage n'ont jamais été essayés
sur le Z ; aucun rendu regardé.
