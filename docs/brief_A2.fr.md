# Mission A2 (maître) — presse : décisions appliquées
Décisions dans la section « Décisions du maître » de CLAUDE.md ; `layout.py` est à jour (`DIE_TOP_Z = 1.0925`,
`RAM_OPEN = 0.105`).
1. Option (c) de ta demande 0 : raccourcir le poinçon pour que le coulisseau s'ouvre proprement jusqu'à `RAM_OPEN`
   (+ marge 5 mm), conversion complète depuis le STEP ; vérifier avec `--ram-top` et `--check`.
2. Machine à sa hauteur naturelle (`DIE_TOP_Z = 1.0925`) : plus de pieds sous le sol.
3. Rejouer `worlds/test_press.wbt` et `check_clearance.py`.
4. Rapport `docs/report_A2.md` (même format). Prévenir l'agent C n'est pas ton rôle : le maître s'en charge.
