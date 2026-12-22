Explication du cruise avec VLCD5

# 1 Activation. 
Le mode se choisit par le menu (niveau SPORT, entrée 3, éclairage maintenu).
Le menu exige que set_parameter soit activé.
Rien n'impose de faire cela à l'arrêt, mais en pratique on le fait à l'arrêt car la manipulation n'est pas simple.
Le mode reste actif, et il est restauré au démarrage si tu as sauvegardé la config.
Seuil de vitesse. Il vaut 8 km/h en mode street, mais hors street c'est le seuil configuré (cruise_threshold_speed).
Sous ce seuil, on est bien en assistance cadence.


# 2 Engagement.
Il faut vitesse ≥ seuil (au moins 8 km/h en street) et pédalage.
Avec capteur de frein et cruise_mode_walk_enabled, le bouton de marche maintenu remplace le pédalage.
En street, le cruise exige aussi street_mode_cruise_enabled.


Pédalage ou touche: La touche walk remplace le pédalage si cruise_mode_walk_enabled et le capteur de frein sont activés. Ce n'est pas l'option « assistance sans pédalage » (assist_without_pedal_rotation), qui est indépendante.


# 3 Cible.
C'est la vitesse du niveau d'assistance (CRUISE_TARGET_SPEED_LEVEL_1..4).
Elle n'est plus figée à l'engagement dans la version TSDZ8. Dans TSDZ2, changer de niveau ensuite ne modifie rien avant le prochain engagement.

# 4 Arrêt temporaire.
Si le pédalage cesse ou si la vitesse tombe sous le seuil, on passe en assistance cadence et le PID est réinitialisé. Le frein et le niveau OFF coupent le moteur sans réinitialiser la cible (même comportement qu'avant).


Chute sous le seuil puis remontée. On revient en cadence, puis le cruise se réengage automatiquement. Il faut en plus un niveau > 0, pas de frein, et du pédalage ou la touche walk. La cible est alors relue depuis le niveau courant.


# 5 Arrêt définitif.
Il se fait par le menu, en choisissant un autre mode.

