# Mission C2 (maître) — automate de production + revalidation
Décisions : section « Décisions du maître » de CLAUDE.md ; `layout.py` à jour (`CENTERING` x = -1.00 : retirer ta
surcharge `STATION_X`, `DIE_TOP_Z = 1.0925`, `RAM_OPEN = 0.105` ; l'agent A raccourcit le poinçon et régénère
`PressBrake.proto` en parallèle — attendre `docs/report_A2.md` pour revalider).
1. `controllers/cell_plc/cell_plc.py` à partir de `test_plc.py` : boucle de production sur 6 flans DEF
   `SHEET_0..SHEET_5` (pile), dépôt sur la palette (`pallet_slot(i)`), statistiques (temps de cycle par pièce), colonne
   Werma DEF TOWER (champs SFColor greenLight / orangeLight / redLight : vert = production, orange = pile vide ou
   attente, rouge = erreur), journal sur la console. Le robot doit savoir quelle tôle il tient : étendre `vac_on` avec
   un champ `sheet` (DEF) dans `robot.py` et le documenter.
2. Le monde complet `worlds/bending_cell.wbt` est écrit par l'agent B (`tools/gen_world.py`) : se coordonner par les
   noms de DEF ci-dessus ; une fois les deux disponibles, faire tourner la production complète en batch sans rendu.
3. Après report_A2 : rejouer `check_reach.py` et `test_robot.wbt` avec la nouvelle presse.
Rapport `docs/report_C2.md`.
