# Rapport agent C, tour 4 — profilé en Z

## Conclusion
**Oui, le Z est produit de bout en bout dans Webots : 6 pièces, plis à 89,99°, 0 défaut, 0 contact**, 102,7 s par
pièce. Aucune étape n'est impossible en simulation. La non-régression du U passe avec le même code (6 pièces, 78,5 s,
0 défaut, 0 contact).

**Mais le pli 2 du Z ne serait pas viable dans une cellule réelle** : la seule prise possible n'engage que 4 ventouses,
avec un coefficient de tenue d'environ 1,16. La simulation ne le montre pas (le vide n'est pas simulé).
**À trancher avant de présenter le Z (vidéo comprise) comme réalisable.**

## Le pli 2 : ce qui ne passe pas, et la seule prise qui passe
Au pli 2 la pièce est retournée sur la matrice et la première aile (62 mm) pend sous l'âme, côté robot.

| Prise avec le VGP20 | Résultat | Mesure |
|---|---|---|
| Âme par dessus | impossible : le poignet rencontre la presse pendant le suivi | 96 combinaisons prise / branche IK, au mieux **-51 mm** |
| Âme par dessous | impossible : l'aile pendante et la presse | 96 combinaisons, au mieux **-31 mm** |
| Face extérieure de l'aile | **passe** (plus de 100 mm de marge au suivi) | un seul canal tient sur l'aile : 4 ventouses |

Tenue sur l'aile, avec la fiche OnRobot (60 % de vide, 450 mm² par ventouse, 108 N) : moment de décollement 1,81 Nm pour
2,16 Nm disponibles. Le long des trajets, **demande / capacité = 0,86 au pire** (coefficient 1,16) ; le glissement est à
0,35. J'ai ralenti ces mouvements (0,95 auparavant) : le reste est statique, ralentir davantage ne change rien.

## Options (aucune n'est vérifiée, sauf mention)
1. **Élargir l'âme du Z à environ 235 mm** (flan d'environ 355 mm) : le VGP20 repasserait par dessous, comme pour le U,
   avec plusieurs canaux à plat. Estimation géométrique ; c'est l'option que je recommande d'étudier, sans matériel neuf.
2. **Aile du Z d'environ 120 mm** : deux canaux sur l'aile au lieu d'un. Estimation géométrique.
3. **Outil dédié au Z** : un préhenseur de moins d'environ 130 mm de large passerait sous l'âme (ordre de grandeur,
   entre le porte-matrice et l'aile).
4. **Pli 2 sans suivi** : poser, laisser la presse pincer, lâcher, reprendre après le pli. Demande une commande
   « pincer et attendre » à la presse et un appui pour la tôle.
- Un **poste de retournement ne règle rien** : c'est la forme de la pièce sur la matrice qui bloque, pas la façon de la
  retourner.

## Faits vérifiés
Code final : `cell_poses.py` `7214ecf1`, `cell_plc.py` `24bdc0a0`, `robot.py` `75feb511`, `check_reach.py` `fd9ae2ec` ;
presse `e7bfb016`, `bending.py` `5c9753c5` ; mondes U `7ac89c65`, Z `0c54c8f1`.

- `CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell_Z.wbt` : 6 pièces,
  cycle 102,2 / 102,7 / 103,2 s, `faults: none ; arm contacts: 0`.
- Même commande sur `bending_cell.wbt` (U) : 6 pièces, 78,2 / 78,5 / 78,9 s, `faults: none ; arm contacts: 0`.
- `BENDING_PART=U|Z uv run --no-project --with numpy --with scipy tools/check_reach.py` : `ALL CHECKS PASSED` pour les
  deux pièces (18 emplacements avec les pièces précédentes).
- La liste des jobs du U est identique à celle d'avant le tour.
- `test_robot.wbt` : U 30 vérifications, Z 31 vérifications, 0 échec ; suivi du Z 0,64 mm / 0,45°.
- Défauts et redémarrage (U) : 11 cas, 127 vérifications, 0 échec, dont le nouveau `wrong_part` (flan d'une autre pièce
  → défaut `wrong part: …`).
- Le banc robot Z a tourné juste avant la correction d'empilement ci-dessous, qui ne touche que les couches 2 et 3 du Z
  (elle a aussi été faite pendant les cas de défaut du U, non concernés).

## Séquence du Z
Pile → centrage → prise par dessous → pli 1 (comme le U) → pose au centrage, aile en l'air → prise de l'aile par le
côté (canal A) → demi-tour du poignet, la pièce se retourne → pli 2 avec suivi → retour au centrage, pièce retournée →
prise de l'âme par dessus (canaux C et D) → palette.

**Dépose** : âme inclinée de 18°, sur le bord de l'aile du bas et l'angle de l'aile du haut ; les couches 2 et 3
s'emboîtent âme sur âme (décalage d'une épaisseur en hauteur et le long de l'âme).

## Fichiers modifiés
`controllers/robot/cell_poses.py` (branche Z), `robot.py` (`--part`, champ `speed`), `test_plc.py` (jobs de la pièce,
`worlds/test_robot_Z.wbt`), `controllers/cell_plc/cell_plc.py` (`--part`, contrôle des flans),
`tools/check_reach.py`, `controllers/test_fault/test_fault.py` (`wrong_part`).

## Limites
- **Aucun défaut ni redémarrage n'a été essayé sur le Z** (retour à l'envers avec la pièce tenue par l'aile compris).
- Empilement du Z (couches 2 et 3) vérifié hors ligne seulement ; sa stabilité n'est pas simulée.
- Les 6 pièces produites restent sur la première couche.
- Aucun rendu regardé : la séquence du Z n'a jamais été vue à l'écran.
