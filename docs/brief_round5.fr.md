# Tour 5 (maître) — Z à âme élargie (option 1 de report_C4, choisie par l'utilisateur)

`layout.py` : la largeur du flan dépend maintenant de la pièce, `PART_BLANK_W = {"U": 0.300, "Z": 0.355}` et
`SHEET_W = PART_BLANK_W[PART]` (fond du Z : 235 mm). Le U ne change pas.

## Agent B
Vérifier que `bending.py`, `BentSheet` (valeurs par défaut : celles du U) et les tests suivent ; régénérer
`worlds/bending_cell_Z.wbt` (flans de 355 mm) et vérifier que `bending_cell.wbt` (U) est identique. Rapport :
docs/report_B5.md. Puis prévenir le maître (fin du rapport) ; C attend ton monde Z.

## Agent C
Refaire la séquence du Z avec prise du fond PAR DESSOUS au pli 2 (plusieurs canaux, comme le U) ; `check_reach.py`
sur U et Z ; coefficient de tenue au pli 2 (même méthode que report_C4) ; palette avec la pièce plus large ;
production complète des deux mondes (6 pièces, 0 défaut, 0 contact) avec le code final. Si l'âme de 235 mm ne suffit
pas, dire de combien l'élargir. Rapport : docs/report_C5.md.

## Agent A
Attendre report_C5 (production Z validée), puis faire `docs/cycle_Z.mp4` comme `cycle_U.mp4`. Rapport :
docs/report_A5.md.
