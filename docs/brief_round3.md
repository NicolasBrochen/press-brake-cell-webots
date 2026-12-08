# Tour 3 (maître) — finitions. Production validée par le maître sur worlds/bending_cell.wbt final :
# 6 pièces, cycle moyen 78,5 s, plis 89,99°, aucun défaut, 0 contact.

## Agent A
Les marqueurs SWEEP_RAM_TOP et SWEEP_CHECK de docs/report_A2.md ne sont toujours pas remplis. Lance les deux
balayages, remplace les marqueurs par les résultats chiffrés (ouverture propre max du coulisseau en mm, paires en
collision) et ajoute une ligne « Tour 3 : fait ». Puis ajoute des boundingObject simples (boîtes) au coulisseau, au
poinçon et à la butée arrière dans le convertisseur (régénérer, rejouer test_press.wbt et la production
`CELL_PLC_QUIT=1 webots --batch --mode=fast --no-rendering --stdout --stderr worlds/bending_cell.wbt`, exigence : 0
contact, 0 défaut). Rapport : docs/report_A3.md.

## Agent B
1. `tools/run_windows.sh` : copie le projet (controllers, protos, worlds/bending_cell.wbt, liens cad résolus) dans
   %LOCALAPPDATA%\Temp\plieuse-build et lance Webots Windows en temps réel (même principe que
   /home/nico/projets/tournage-webots/tools/webots_env.sh, sans le modifier : écrire le tien) ; option `--batch` pour
   un essai sans rendu. Ne lance PAS la fenêtre avec rendu toi-même : le maître s'en charge.
2. `README.md` du projet (français) : présentation, cycle, fichiers, commandes, crédits et licences (Amada
   communautaire sans licence connue, OnRobot fabricant, UR, SICK, Werma, Rittal : rien de publiable sans accord).
Rapport : docs/report_B3.md.

## Agent C
Provoquer chaque chemin de défaut de cell_plc.py dans des mondes de test (erreur robot, erreur presse, délai dépassé,
flan mal placé, contact) et vérifier : hold du robot, colonne rouge, production arrêtée, message clair. Corriger ce
qui ne marche pas. Ajouter aussi un redémarrage opérateur (touche R dans la vue 3D, comme la cellule de tournage)
après acquittement. Rapport : docs/report_C3.md.
