# Rapport B2 : générateur de la cellule complète

## Fichiers
- `tools/gen_world.py` (stdlib + `wbtgen.py`) : écrit `worlds/bending_cell.wbt`. Option `--no-plc`.
- `worlds/bending_cell.wbt` : généré avec `controller "cell_plc"` (`cell_plc.py` de C est présent).

## Faits vérifiés
Monde construit par `gen_world.build("<extern>")` dans un `worlds/test_cell_B.wbt` temporaire (supprimé ensuite),
Webots batch sans rendu, un contrôleur externe jetable à la place de l'automate :
- **PASS**, code 0, **aucun WARNING ni ERROR** dans la console.
- DEF `PRESS`, `ROBOT`, `PLC`, `TOWER`, `SHEET_0..5` présents ; canaux de l'automate 1, 2, 3, 4 ; pas de 8 ms.
- Flans aux poses `cell_poses.stack_sheet(n)` (écart max 3,5e-7), champs conformes à `layout.py`, `collision TRUE`.
- Une pièce complète (jobs `cell_poses.cycle(0, 5, "SHEET_5")`, presse réelle) en 79,0 s simulées : pliée à 89,99°
  aux deux plis, sur l'emplacement 0 de la palette (conforme par construction, la tôle suit le TCP), **aucun contact
  physique du robot**, les 5 autres flans inchangés.
- Enveloppe calculée du bras, du préhenseur et de la tôle (6 niveaux de pile, 18 emplacements) : x -1,34 à 1,50,
  y -0,90 à 1,11, z jusqu'à 1,79 m. Les carters (x = ±2,45, y = -2,10) laissent environ 1 m de marge.

## Contenu et choix
- DEF : `PRESS`, `ROBOT` (bloc de C), `PLC` (`robot_cmd`, `robot_evt`, `press_cmd`, `press_evt`), `TOWER`, `SCANNER`,
  `CABINET`, `SHEET_0..5` (`SHEET_5` en haut de la pile).
- Accès opérateur dans le carter gauche (x = -2,45, y de -0,95 à 0,25) devant la pile, avec scrutateur et marquage ;
  colonne lumineuse et armoire à gauche, hors carters ; carters refermés sur les flancs de la presse à y = 1,40.
- Les cotes du procédé viennent de `layout.py`, `cell_poses.py` et `bending.py` ; celles de l'atelier (bâtiment,
  carters, table 500 x 400, planches de palette) sont des constantes du générateur.

## Non vérifié / points ouverts
- **Le fichier final avec `cell_plc` n'a pas été chargé** : la production complète avec l'automate de C reste à faire.
- **Aucun rendu regardé** : point de vue, éclairage, textures, placement des carters contre la CAO de la presse.
- Le scrutateur est décoratif (aucun capteur côté automate).
- `tools/webots_env.sh` ne recopie que `worlds/tournage.wbt` dans le dossier Windows : à adapter pour
  `bending_cell.wbt` (fichier du maître).
- Les maillages Amada et OnRobot sont exclus de git : le monde ne se charge que sur un poste qui les a.
