# Procédure de test pas à pas — TSDZ8 (angle de Park, lead angle, protections)

*Mise à jour du 24 novembre 2026. Valable pour le firmware actuel (motor.c v5 et systick.c v4 ; la v6 à table de phases se comporte de la même façon). Batterie 36 V, home-trainer de faible puissance.*

## 0. À lire d'abord

**Principes**

- Un seul changement à la fois. On passe à l'étape suivante seulement si les critères de l'étape sont atteints.
- Faites un commit git avant de commencer et gardez le binaire de l'ancienne version prêt à être reflashé.
- En TESTING\_MODE, le moteur peut démarrer tout seul : roue libre, rien à portée de main.

**Ce qui est établi**

- Dans l'ancien code (et dans celui de « printf »), l'angle de Park était constant : la variable `ui16_angle_for_id_prev_q8_8` n'était jamais assignée. Les corrections de lead de ses essais (0, +2, +5…) ne prouvent donc pas un optimum.
- Idc : 0,04 A par compte ADC 12 bits (25 comptes/A), vérifié au multimètre. Pour les trois phases, le ratio est inconnu : étape 4.
- La table de lead suit la formule 0,464 × arctan(0,000297 × rpm), ajustée sur ses mesures. Elle n'est pas validée comme optimum.
- Le terme de courant du lead utilise l'Idc, donc il dépend de la tension batterie. Le commentaire de la constante 17 est incohérent (3° annoncé, ≈ 4,2° réels).

**Ce qui reste à vérifier**

| Hypothèse | Étape |
| --- | --- |
| Ratio comptes/A des phases (≈ 25, ≈ 10 à 12, ou autre) | 4 |
| Lead optimal réel comparé à la table | 5 |
| `cordic_offset` et retard éventuel de l'angle de Park | 5 |
| La phase à CR maximal est la moins fiable à fort duty | 6 |

## 1. Variables à surveiller dans ucProbe

| Variable | Unité / lecture | Rôle |
| --- | --- | --- |
| `ui8_motor_enabled`, `fault_phase_current_peak`, `fault_idc_fast` | 0/1 | état du moteur et défauts (mémorisés jusqu'à la remise sous tension) |
| `ADC_Bias_Iu`, `ADC_Bias_Iv`, `ADC_Bias_Iw` | comptes ADC 12 bits | biais des phases, proche de 2048 |
| `debug_Iu`, `debug_Iv`, `debug_Iw`, `debug_Iuvw` | unités 15 bits : ÷ 8 = comptes | courants de phase (moins le biais) et leur somme |
| `ui32_Imag2_filt` | comptes² ; | I |
| `ui8_adc_phase_excluded` | 1 = U, 2 = V, 3 = W | phase non utilisée par Clarke |
| `ui8_adc_exclude_rank` | 0 = CR le plus haut (défaut), 1 = le plus bas, 2 = médian | choix de la phase exclue |
| `debug_raw_id`, `debug_raw_iq` | unités 15 bits : ÷ 8 = comptes | Id et Iq instantanés |
| `debug_id`, `debug_iq` | unités 15 bits, filtrés à 200 Hz | Id et Iq moyens, base de l'optimiseur de lead |
| `debug_id_var_q7`, `debug_iq_var_q7` | ÷ 128 = comptes² | bruit de Id et de Iq |
| `debug_angle` | Q8.8 | angle de Park (hors `cordic_offset`) |
| `cordic_offset` | 256 = 360° (1 unité = 1,41°) | décalage du repère de Park |
| `i16_park_comp_x16` | 1/16 de pas PWM | compensation de l'angle de Park (défaut 0) |
| `ui8_lead_corr_enable` | 0/1 | active la correction automatique de lead |
| `i16_lead_manual_offset_x10` | 0,1° | décalage manuel du lead (balayages) |
| `ui16_lead_base_total_q8_8`, `ui16_lead_corr_q8_8`, `ui16_lead_total_q8_8` | Q8.8 : ÷ 182,04 = degrés ; la correction est signée (lire en int16) | décomposition du lead |
| `ui16_motor_speed_erps` | rpm = erps × 15 | vitesse |
| `ui16_g_duty_cycle` | ÷ 65536 = rapport cyclique | duty |
| `ui8_adc_battery_current_filtered` | × 0,16 = ampères | courant batterie |
| `irq0_max`, `irq1_max` | durée des ISR | leur somme doit rester nettement sous la période PWM de 52,5 µs |
| `ui8_test_mode_flag`, `ui8_battery_current_target_testing` (A), `ui8_duty_cycle_target_testing` (0 à 255), `ui8_pwm_duty_cycle_max` |  | pilotage en TESTING\_MODE |

## 2. Réglages à faire avant de compiler

| Fichier | Paramètre | Valeur de départ | Pourquoi |
| --- | --- | --- | --- |
| `main.h:46` | `DEFAULT_TEST_MODE_FLAG` | `TESTING_MODE` | duty et courant imposés |
| `main.h:49` | `DEFAULT_BATTERY_CURRENT_TARGET_TESTING_A` | 0 | le moteur reste arrêté tant que vous ne l'armez pas avec ucProbe |
| `main.h:50` | `DEFAULT_DUTY_CYCLE_TARTGET_TESTING` | 60 | vitesse faible au premier essai |
| `main.h:283` | `ADC_10_BIT_BATTERY_CURRENT_MAX` | 62 (≈ 10 A) | plafond absolu ; à remettre à 143 à la fin |
| `main.h:379` | `IDC_NOMINAL_AMPERE` | 6 | déclenchement rapide à 18 A, alerte lente à 12 A ; à remettre à 13 à la fin |
| `systick.c` | valeur initiale de `ui8_lead_corr_enable` | 0 | correction automatique coupée au démarrage |
| `motor.c` | `DEBUG_PHASE_CURRENTS`, `DEBUG_IRQ1_TIME`, `DEBUG_IRQO_TIME` | 1 | mesures actives pendant les essais |

À laisser pour l'instant : `CURRENT_PEAK_TRIP_COUNTS` = 1800 (à fixer à l'étape 4), `MAX_LEAD_CORR_DEGREE` = 7, `i16_park_comp_x16` = 0, `ui8_adc_exclude_rank` = 0, les macros `DISABLE_*` en commentaire.

## 3. Sécurité

- Vélo sur béquille, roue arrière libre, chaîne en place, personne ni objet près de la roue ou de la chaîne.
- En TESTING\_MODE, le moteur démarre dès que la consigne de courant est supérieure à 0 et que le frein n'est pas actionné. Il n'est pas nécessaire de pédaler.
- Arrêt : frein (testez l'entrée frein avant la première mise en route), ou `ui8_battery_current_target_testing` = 0 (le duty redescend en environ 0,6 s).
- Erreur E04 (moteur bloqué) : plus de 3 A avec moins de 10 erps pendant 1 s coupe le moteur.
- `IDC_FAST` et `CURRENT_PEAK` coupent le moteur jusqu'à la remise sous tension.
- Ne dépassez pas environ 5000 rpm. À 36 V, la vitesse maximale à vide est plus basse qu'à 52 V (environ 0,7 à 0,8 fois, pour un même duty).

## Étape 1 — À l'arrêt, moteur désactivé

**Réglage :** `ui8_battery_current_target_testing` = 0.

1. Démarrage : après quelques secondes, `fault_phase_current_peak` et `fault_idc_fast` restent à `false`. `ui8_motor_enabled` doit passer à 0 (sinon le biais ADC n'est jamais appris).
2. Biais : attendez au moins 10 s (constante de temps ≈ 1,4 s). `ADC_Bias_Iu/Iv/Iw` doivent être proches de 2048 (± 100) et stables à ± 2 comptes. Sinon, problème matériel.
3. Bruit et somme : `debug_Iu/Iv/Iw` ÷ 8 valent environ 0 ± quelques comptes. La moyenne de `debug_Iuvw` ÷ 8 doit être inférieure à 3 comptes, avec un bruit inférieur à 6 comptes.
4. Idc au repos : `ui8_adc_battery_current_filtered` vaut 0 ou 1.
5. Durée des ISR : notez `irq0_max` et `irq1_max` ; leur somme reste nettement sous 52,5 µs.
6. Entrée frein : vérifiez que `ui8_brake_state` change quand vous actionnez le frein.

**Si la somme moyenne dépasse 5 comptes** après convergence : notez les valeurs par phase (offsets différentiels), cela expliquera du bruit sur Id et Iq plus tard.

## Étape 2 — Première rotation à vide, correction automatique coupée

**Réglages ucProbe :** `ui8_lead_corr_enable` = 0, `i16_lead_manual_offset_x10` = 0, `ui8_adc_exclude_rank` = 0, `i16_park_comp_x16` = 0, `ui8_pwm_duty_cycle_max` = 100 au début.

1. Armer : `ui8_duty_cycle_target_testing` = 60, puis `ui8_battery_current_target_testing` = 2.
2. Observer : démarrage sans à-coup, `ui16_motor_speed_erps` qui monte et se stabilise, `ui16_g_duty_cycle` ≈ 60 × 256, Idc à vide de quelques dixièmes d'ampère à 1 ou 2 A, pas de bruit ni de vibration anormaux, aucun défaut.
3. Paliers de duty : 60, 100, 140, 180, 210 (10 à 20 s chacun ; relevez `ui8_pwm_duty_cycle_max` en conséquence). Pour chaque palier, notez l'erps (rpm = erps × 15), l'Idc, `irq0_max` et `irq1_max`. Notez la courbe duty vers vitesse : elle servira à choisir les points des étapes suivantes. Arrêtez-vous si le comportement devient anormal ou si la vitesse approche 5000 rpm.
4. Arrêt : courant cible à 0. Vérifiez que `ui16_motor_speed_erps` retombe à 0 et que `ui8_motor_enabled` repasse à 0. Redémarrez une fois pour vérifier.

**Critères :** démarrage et arrêt propres, vitesse proportionnelle au duty, Idc à vide comparable à votre ancienne version. En cas d'anomalie, comparez avec l'ancien binaire avant d'aller plus loin.

## Étape 3 — Cohérence de l'angle de Park (sans calibration)

À vitesse stable, duty 120 à 150, sans charge particulière (le courant de phase doit dépasser environ 50 comptes).

1. `debug_angle` n'est plus égal à 0 et évolue avec la vitesse.
2. `debug_raw_id` et `debug_raw_iq` ne tournent plus à la fréquence électrique : `debug_id_var_q7` ÷ 128 doit rester très inférieur à `ui32_Imag2_filt` (par exemple moins de 5 %). Un Id qui oscille à fréquence électrique donnerait une variance de l'ordre de la moitié de |I|².
3. Cohérence d'échelle : (`debug_id` ÷ 8)² + (`debug_iq` ÷ 8)² doit valoir `ui32_Imag2_filt` à environ 10 % près. Un grand écart indique un défaut de mise à l'échelle.
4. Signes : Iq positif en traction. Avec le `cordic_offset` actuel, Id et Iq peuvent être décalés : c'est normal, c'est l'objet de l'étape 5.

## Étape 4 — Mise en charge et ratio comptes/A des phases

**Mise en charge :** roue arrière sur le home-trainer, résistance maximale, courant cible testing 5 à 6 A (le plafond de 10 A reste en place). Réglez le duty pour obtenir 3 ou 4 points stables (par exemple duty 80, 120, 160, 190).

Pour chaque point, relevez :

- Idc en ampères = `ui8_adc_battery_current_filtered` × 0,16 (il faut au moins 3 A) ;
- D = `ui16_g_duty_cycle` ÷ 65536 ;
- |I| en comptes = racine carrée de `ui32_Imag2_filt`.

Calcul : **r (comptes/A) ≈ |I| × 0,825 × D ÷ Idc**. Si le lead dépasse environ 10°, multipliez le résultat par cos(lead). Précision attendue : 10 à 15 %.

**Lecture :** r ≈ 25 signifie un gain identique à celui de l'Idc (saturation vers ± 82 A). r ≈ 10 à 12 correspond à l'hypothèse « saturation simultanée ». Une autre valeur est possible : notez-la.

**Utilisation :**

- `CURRENT_PEAK_TRIP_COUNTS` = courant crête maximal admissible (en A) × r, avec une marge, et toujours inférieur à 2000.
- `PHASE_PEAK_ADC_NOMINAL` (et donc `CURRENT_RMS_WARN2`) : à exprimer en ampères avec r.
- À duty faible, le courant de phase est bien plus grand que le courant batterie : I\_crête ≈ Idc ÷ (0,825 × D × cosφ).

Relevez aussi le maximum de |I| observé pendant ces essais.

## Étape 5 — Lead optimal, `cordic_offset`, compensation de Park

**Pré-requis :** étapes 3 et 4 faites, `ui8_lead_corr_enable` = 0, `i16_lead_manual_offset_x10` = 0.

**5.1 Point de test.** Choisissez une vitesse atteignable à duty inférieur à 200 (à 36 V, la vitesse maximale est réduite), par exemple 1500 puis 2500 rpm. Charge constante, Idc de 4 à 6 A. Maintenez la vitesse constante en ajustant le duty.

**5.2 Balayage.** Faites varier `i16_lead_manual_offset_x10` de −150 à +150 par pas de 30 (3°), 5 s à chaque pas. Relevez l'erps (qui doit rester constant à ± 1 %), le lead total, √`ui32_Imag2_filt` et l'Idc. Si le lead total arrive à 0 ou à 45°, réduisez l'étendue.

**5.3 Analyse.** Ajustez une parabole sur |I| (ou l'Idc) en fonction du décalage. Son sommet est le décalage optimal. Lead optimal = lead total sans décalage + décalage optimal. Comparez à la table. Répétez à au moins trois vitesses et deux niveaux de courant. Avec un courant faible, élargissez le balayage : la précision est de l'ordre de 2°.

**5.4 `cordic_offset`.** Au lead optimal, lisez les moyennes `debug_id` et `debug_iq` et calculez δ = atan2(Id, Iq). Si δ n'est pas proche de 0, modifiez `cordic_offset` de δ × 256 ÷ 360 unités (essayez ± 8 pour trouver le sens), jusqu'à |Id| < 2 % de Iq. Iq doit rester positif ; s'il est négatif, ajoutez 128.

**5.5 Dépendance en vitesse.** Refaites 5.4 à une seconde vitesse (écart d'au moins 1,5 fois). Si le meilleur `cordic_offset` change avec la vitesse, ajustez `i16_park_comp_x16` (essayez 8 puis 16) : la bonne valeur est celle pour laquelle il ne dépend plus de la vitesse. Un pas PWM vaut 360 × erps ÷ 19047 degrés (3,78° à 200 erps).

## Étape 6 — Fenêtre d'échantillonnage et phase exclue (fort duty)

Le problème dépend du duty, pas de la puissance : on peut le tester à vide. À 36 V, un fort duty est atteint à vitesse plus basse.

1. Courant cible 4 à 5 A. Montez le duty par paliers : 100, 150, 190, 210, 230 (surveillez l'erps, restez sous 5000 rpm). À chaque palier stable (10 s), notez `debug_Iuvw` ÷ 8 (moyenne et amplitude), `debug_id_var_q7` ÷ 128, `debug_iq_var_q7` ÷ 128, l'erps, l'Idc et `ui8_adc_phase_excluded`.
2. Critère : la somme reste proche de 0 jusqu'à environ duty 190. Une croissance au-delà indique un problème de fenêtre d'échantillonnage.
3. Au palier le plus haut (≈ 230), faites varier `ui8_adc_exclude_rank` : 0, puis 1, puis 2, puis retour à 0. Attendez 10 s à chaque fois et relevez les deux variances. Le rang qui donne le bruit le plus faible est le bon. La somme `debug_Iuvw` ne dépend pas du rang (c'est la somme des mesures brutes).
4. Si un autre rang que 0 est meilleur, changez la valeur par défaut (`ADC_EXCLUDE_RANK_DEFAULT`). S'il n'y a aucune différence mesurable, gardez 0. Une mesure à l'oscilloscope sur un shunt est un complément utile.

## Étape 7 — Correction automatique du lead

**Pré-requis :** étapes 3 à 5 validées (angle de Park correct, `cordic_offset` réglé).

1. `ui8_lead_corr_enable` = 1, `MAX_LEAD_CORR_DEGREE` = 7. Charge modérée, vitesses variées.
2. Relevez `ui16_lead_corr_q8_8` (signé, ÷ 182,04). Elle doit converger en quelques secondes et rester stable, sans se coller à ± 7°.
3. Comparez avec le balayage de l'étape 5 : la correction convergée doit être proche du décalage optimal trouvé. Un grand écart signale une erreur de `cordic_offset`.
4. Comparaison de consommation : à vitesse et charge identiques, mesurez |I| et l'Idc avec la correction active puis coupée. Ils doivent baisser ou rester égaux.
5. Si la correction tend vers −5° aux hautes vitesses, la table est probablement trop haute. C'est attendu : les +5° des anciens essais étaient en partie un artefact. Recalez alors la table (annexe A).
6. Rappel : ces mesures sont à 36 V. Le terme de courant du lead dépend de l'Idc, donc de la tension.

## Étape 8 — Protections

1. **Crête phase.** Abaissez temporairement `CURRENT_PEAK_TRIP_COUNTS` (environ 1,5 fois le |I| observé en charge) : le défaut doit se lever, le PWM s'arrêter et le moteur rester coupé jusqu'à la remise sous tension. Remettez ensuite la valeur définitive (étape 4).
2. **RMS.** Abaissez temporairement `PHASE_PEAK_ADC_NOMINAL` : le duty doit baisser sans oscillation, la montée est bloquée un moment (`RAMP_UP_DELAY`), puis tout revient à la normale.
3. **Idc.** Abaissez temporairement `IDC_NOMINAL_AMPERE` (par exemple 2 A : alerte lente à 4 A, rapide à 6 A) et vérifiez les deux réactions (l'alerte lente est corrigée dans cette version).
4. Testez aussi l'arrêt par le frein et par courant cible à 0, et, si possible, un blocage (E04).
5. Restaurez toutes les valeurs temporaires.

## Étape 9 — Retour à la configuration normale, puis route

1. Restaurez : `DEFAULT_TEST_MODE_FLAG` = `NORMAL_RUNNING_MODE`, `ADC_10_BIT_BATTERY_CURRENT_MAX` = 143, `IDC_NOMINAL_AMPERE` = 13, valeurs de duty et de courant de test par défaut, `DEBUG_PHASE_CURRENTS` = 0, seuils définitifs de l'étape 4.
2. Essais au banc en mode normal : couple, cadence, assistance faible.
3. Route, progressivement : plat, assistance faible, courte distance, puis côtes, puis vitesses élevées. Journalisez avec RTT : `ui16_lead_corr_q8_8`, Idc, |I|.
4. Avant de figer les réglages, refaites quelques points à 48 ou 52 V. Ce qui dépend de la tension : le terme de courant du lead (basé sur l'Idc), les vitesses élevées et l'affaiblissement de champ.

## Annexe A — Formules

- |I| (comptes) = √`ui32_Imag2_filt` ; Idc (A) = `ui8_adc_battery_current_filtered` × 0,16 ; D = `ui16_g_duty_cycle` ÷ 65536.
- Degrés = valeur Q8.8 ÷ 182,04 ; `i16_lead_manual_offset_x10` : 10 = 1° ; rpm = erps × 15.
- `cordic_offset` : Δ(unités) = Δ(degrés) × 256 ÷ 360.
- Ratio des phases : r = |I| × 0,825 × D × cosφ ÷ Idc.
- Recalage de la table de lead : angle(rpm) = SCALE × arctan(K × rpm), avec SCALE = 0,464 et K = 0,000297 (voir `lead_angle_curve.md`). Si la correction se stabilise toujours au-dessus de 0, augmentez SCALE ; si l'écart dépend de la vitesse, ajustez K.

## Annexe B — Ce qui n'est plus valable

- `debug_permutation` (permutation 0 figée dans ISR1).
- `ADC_PHASE_RECONSTRUCTION` et ses constantes de fenêtre : remplacés par l'exclusion d'une phase et le Clarke sur deux phases.
- La compensation de +½ pas pour l'angle de Park : le défaut est maintenant 0.
- Le balayage de `cordic_offset` par pas de 8 pour chercher Iq maximal : remplacé par la méthode du lead optimal (étape 5).
- Les anciens noms `ui32_Iu_rms_2_filt`, `PHASE_PEAK_TRIP2`, etc., et les fichiers `motor_claude.c` / `systick_claude.c`.

## Annexe C — Suites possibles après les tests

- Version v6 (table de phases dans ISR0) si le gain mesuré est d'au moins 1 µs.
- Remplacer le terme de courant du lead basé sur l'Idc par un terme basé sur |I| (indépendant de la tension), une fois r connu.
- Corriger les commentaires périmés de `systick.c` (3° contre ≈ 4,2° réels pour la constante 17, plages ± 10° / ± 4° de la correction).
- Mettre à jour `lead_angle_curve.md` avec les nouveaux points mesurés.
- Retirer les variables d'aide aux tests (`i16_lead_manual_offset_x10`, `ui8_adc_exclude_rank`, `i16_park_comp_x16`) quand les réglages sont figés.
