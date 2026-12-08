# Rapport agent C, tour 3 — chemins de défaut et redémarrage opérateur

Chaque défaut de l'automate a été provoqué : robot bloqué, colonne rouge, production arrêtée, message clair. Après
**A** puis **R**, la cellule produit de nouveau une pièce complète sans contact. La production normale reste à 6 pièces
sans défaut.

## Faits vérifiés
**Défauts** — `python3 controllers/test_fault/test_fault.py --write-worlds`, puis
`webots --batch --mode=fast --no-rendering --stdout --stderr worlds/test_fault_<cas>.wbt` : 10 cas, 116 vérifications,
0 échec.

| Cas | Provocation | Message de l'automate |
|---|---|---|
| `robot_error` | flan soulevé du centrage avant la reprise | `robot error during load, step 14: … channel(s) BCD not sealing` |
| `press_error` | second `bend` pendant le pli 1 | `press brake refused 'bend' during present0: bend already running` |
| `late_bend` | idem pendant le pli 2, bras en suivi | `press brake refused 'bend' during present1: …` |
| `job_timeout` | `hold` parasite envoyé au robot | `timeout (120 s) waiting for the robot in job 'present0'` |
| `start_timeout` | presse sans contrôleur | `timeout (20 s) waiting for 'ready' from the press brake` |
| `misplaced` | flan du dessus décalé de 20 mm | `SHEET_5 is badly placed on the stack: 20.0 mm …` |
| `missing` | flan du dessus à côté de la pile | `SHEET_5 is not on the stack … put it back` |
| `contact` | obstacle sur la prise à la pile | `contact of the arm / gripper … during load` |
| `late_contact` | obstacle au-dessus de la palette | `contact of the arm / gripper … during deposit` |
| `counted` | obstacle une fois la pièce lâchée | `contact of the arm / gripper … during deposit` |

Vérifié dans chaque cas : `hold` envoyé, TCP immobile pendant 5 s, colonne rouge, aucun nouveau job, **R refusé avant
A**, colonne orange après A, robot revenu à l'origine après R, pièce suivante pliée et posée au bon emplacement (le 1
pour `counted`, où la pièce finie est comptée et laissée en place ; le 0 sinon), aucun contact pendant le retour ni la
production. Dans `late_bend`, `late_contact` et `counted` le robot retrace presque tout le cycle (53 à 66 s).

Un échec en cours de route venait du banc : dans `counted`, l'obstacle apparaissait à l'intérieur du poignet et la
physique repoussait le bras (2,8 mm). Obstacle remonté, cas rejoué. Les 9 autres cas ont tourné avec le banc
`ba8042d9`, `counted` avec `fe588bc6` (seule différence : la hauteur de cet obstacle).

**Non-régression** (presse `e7bfb016`, `cell_plc.py` `5011c900`, `robot.py` `4699c930`, monde `7ac89c65`)
- `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt` : 6 pièces,
  cycle moyen 78,5 s, plis 89,99°, `faults: none ; arm contacts: 0`.
- `worlds/test_robot.wbt` : 30 vérifications, 0 échec. `tools/check_reach.py` : `ALL CHECKS PASSED`.

## Ce qui a changé
- **Redémarrage opérateur** : A (acquitter) puis R, vue 3D active ; les mêmes lettres sont acceptées dans `customData`
  de `DEF PLC` (utilisé par les essais). Le flan en cours est retiré de la cellule, sauf s'il est intact sur la pile ou
  fini à sa place sur la palette.
- **Robot** : commande `reset` → il rejoue à l'envers le trajet effectué depuis l'origine, puis `reset_done`.
- **Deux faiblesses trouvées à la relecture, corrigées avant les essais** : une erreur de la presse reçue pendant un job
  robot remontait en retard ; un flan à plus de 15 cm de la pile était ignoré et le robot prenait le suivant.

## Fichiers
`controllers/cell_plc/cell_plc.py` (dossier du maître, modifié à la demande du brief), `controllers/robot/robot.py`,
`controllers/test_fault/test_fault.py` (nouveau), `worlds/test_fault_*.wbt` (générés).

## Suppositions et limites
- **Les touches A et R au clavier n'ont pas été essayées** (pas de vue 3D en batch) : seules les commandes via
  `customData` l'ont été. À essayer dans la fenêtre.
- Branches non provoquées : `bend` refusé sans course en cours, second défaut pendant le retour du robot.
- **Le retour à l'envers repasse par l'outillage** : après un défaut tardif, le bras vide retourne dans la presse
  (positions du pli 2 puis du pli 1, coulisseau ouvert), sous le poste de centrage puis à la pile avant de rentrer. Il
  reste dans le volume déjà balayé, mais c'est inhabituel pour un opérateur et cela prend jusqu'à environ 70 s.
- Le retour à l'envers suppose que rien n'a été ajouté sur le trajet. Sinon le contact est signalé (après 2 s de
  grâce) comme un nouveau défaut.
- La presse n'a pas de commande d'arrêt : une course commencée se termine (demande 16 de `requests_C.md`).
- La surveillance de contact porte sur le bras et le préhenseur, pas sur la tôle.
- Aucun contrôle avec rendu : message à l'écran et colonne jamais vus.
