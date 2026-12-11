# Corrections de l'audit AU516 — 10 décembre 2026

## Braquages maximaux mesurés le 11 décembre

Sur l'essai supervisé `au516-arc60.ejed2z` (branche `e88a18e`), le servo a reçu
2000 µs pendant 0,606 m mesurés par les encodeurs. La variation de cap estimée
est de −55,4° en SLAM et −52,6° dans le modèle odométrique précédent.
Avec l'empattement de 0,172 m, la mesure SLAM donne un rayon équivalent de
0,627 m et un braquage équivalent de −0,2678 rad (−15,35°).
Le point à 2000 µs et la limite droite partagent désormais cette valeur dans
`physical.yaml`. Elle décrit cet essai à basse vitesse ; elle ne mesure pas
directement l'angle des roues ni sa répétabilité. Les points intermédiaires
de la table restent ceux de la calibration précédente.

Sur l'essai gauche `au516-arc60.jcGJqM` (branche `7ada962`), le servo a reçu
1000 µs sur 0,605 m mesuré par les encodeurs. Le cap a tourné de +71,5° selon
le SLAM et de +67,9° dans le modèle odométrique précédent. Cela donne un rayon
équivalent de 0,485 m et un braquage équivalent de +0,3409 rad (+19,53°).
Le point à 1000 µs et la limite gauche utilisent désormais cette valeur.

## Extension après les essais du 11 décembre : recul de dégagement

`nav.reverse_recovery_enabled` est désactivé par défaut. Une activation explicite
permet au navigateur de se dégager devant un mur si une ouverture latérale est
visible et que l'arc avant vers cette ouverture est trop court. Le robot marque
un arrêt, puis recule à 0,06 m/s par étapes de 8 cm mesurées par l'odométrie.
Il recalcule plusieurs arcs avant vers l'ouverture à chaque pause. Il cherche
46 cm de dégagement tant qu'un recul vérifié reste possible. Si le recul atteint
sa limite, ou si l'arrière n'est plus confirmé, la reprise reste possible à
l'arrêt à partir de 32 cm de dégagement. La marche arrière est bornée à 20 cm
et 5 secondes avant une dernière vérification immobile. Un nouveau recul exige
au moins 35 cm de progression après la reprise. Une brève perte de pose suspend
le mouvement et conserve la distance de recul déjà comptabilisée.

Le superviseur d'essai utilise un seuil frontal de 7 cm jusqu'à 0,07 m/s. Une
réserve augmente le seuil quand le robot avance plus vite. En dessous du seuil,
le superviseur bloque l'avance et attend une demande de recul vérifiée. Le
dégagement devant n'entre pas dans la décision d'autoriser ce recul.

Un recul exige une carte récente et au moins 8 cm de dégagement confirmé. Dans
l'ombre arrière du châssis, le contrôle peut utiliser les seules cellules déjà
observées libres dans cette carte. Un impact actuel, une cellule inconnue ou
occupée, une carte périmée, l'absence de progression et un saut d'odométrie
commandent l'arrêt. Entre 8 et 12 cm, la consigne est limitée à 0,03 m/s. La carte
ne voit pas une personne qui entre dans l'angle mort : surveiller l'arrière lors
des essais sur piste.

Les trois rosbag d'approche montrent un groupe d'échos fixe vers `x=0,15 m`
dans `base_link`, environ 7 cm derrière le LiDAR et dans l'empreinte du châssis.
La projection retire déjà ces impacts propres au robot ; elle ne déclare pas
libre la zone dans leur ombre. Charger un masque plus large pourrait supprimer
un véritable obstacle et n'a pas été nécessaire pour cet écho.

Branche : `audit/au516-real-validation`, base `b243d07f1498da448d4b51fa42586d3751343e70`.
Le code initial correspond exactement à la référence du PDF. Aucun déploiement,
essai physique, rejeu de bag ni fusion dans main n'a été effectué.

## Architecture retenue et compatibilité

Les modes manuel (`slam_launch.py`) et autonome (`bringup.launch.py`) utilisent
désormais `robot.launch.py` : **un seul pico_bridge**, un seul producteur de
`odom -> base_link`, une seule table PWM et la même configuration SLAM.
Le manuel n'instancie aucun navigateur. Utiliser `tools/teleop_kb.py` sur
`/cmd_vel`. L'ancien outil `move` sur `/cmd_drive`, `serial_bridge` et
`odometry_node` sont conservés comme outils historiques, hors de ces lanceurs.
Ne pas lancer les deux chaînes ni la téléopération pendant la navigation.
Le port du pont commun est ouvert avec verrou exclusif POSIX.

`config/physical.yaml` est la référence physique chargée au lancement et dans les
nœuds installés, y compris en simulation. Le fichier est validé avant ouverture
du port. La navigation projette le scan avec **TF au temps du scan** ; un TF
manquant interdit la commande. Le simulateur partage position et yaw LiDAR avec TF.

| Valeur | Source retenue et statut |
|---|---|
| LiDAR x = 0,22 m | Mesure confirmée par l'utilisateur pendant cette intervention ; remplace 0,18 m. |
| LiDAR yaw = π | Montage inversé documenté dans le dépôt. |
| LiDAR z = 0,10 m, y = 0 | Valeurs existantes, à vérifier physiquement. |
| D = 0,068 m, L = 0,172 m | Mesures documentées. |
| 1375 ticks/tour | Calibration du 10/12, 6808 ticks / 1,058 m ; répétabilité à confirmer avec référence indépendante. |
| Neutre = 1451 µs | Table mesurée du 03/12 ; 1500 µs correspond à −0,0297 rad. |
| Gauche/droite de référence = +0,3246 / −0,2548 rad | Table avant les essais roulants du 11/12. Les deux limites ont été recalées à +0,3409 et −0,2678 rad. |

La compensation historique de jeu de 60 µs n'est **pas transférée** : elle
changerait la signification de la table. Les deux modes utilisent maintenant la
même convention sans compensation. Mesurer l'hystérésis dans les deux sens avant
de proposer une table par sens. L'odométrie reste un modèle Ackermann fondé sur
le PWM effectivement envoyé (arrondi et saturé), pas une mesure d'angle réel.
Les deux moteurs gardent leur consigne commune ; aucun lacet différentiel n'est
activé sans mesure indépendante.

## Sécurité LiDAR et diagnostics

- Scan vide, NaN, zéro, −inf, hors plage, géométrie incohérente : arrêt immédiat
  dans le callback. Un +inf est une absence de retour observée jusqu'à range_max
  seulement si `scan_inf_is_free=true`, conformément au contrat à vérifier du pilote.
- Respect de range_min et range_max du message ; pas d'acceptation arbitraire
  sous le minimum déclaré par le pilote. Vérifier la spécification effective C1
  si les distances de 5 à 15 cm doivent être exploitées.
- Couverture avant ±60° ≥ 90 % sur une grille fixe (un scan partiel ne peut pas
  se déclarer complet), tolérance aux pertes isolées limitée à 1,5 pas / 2°.
  Les seuils restent à confronter à des acquisitions réelles.
- Les directions et le périmètre des arcs sont bornés par les zones observées,
  avec leur portée et les impacts. L'arrière masqué n'est pas déclaré libre.
- Horodatage source positif, strictement croissant, âgé de ≤0,5 s et pas plus
  de 50 ms dans le futur ; TF LiDAR et pose disponibles. Sans pose récente dans
  map **ou** odom : arrêt. La pose est demandée au temps du scan.
- Watchdog à 20 Hz : arrêt au premier tick après 0,5 s sans scan valide, y compris
  avant la première réception. Le délai jusqu'au moteur reste à mesurer : il
  comprend transport, exécution, watchdog du pont (0,3 s) et Pico (0,5 s).
- Reprise après 3 scans valides consécutifs lorsque `/nav/enable=true` ; contrôle,
  sélection et phases de manœuvre réinitialisés, rampe de reprise réinitialisée.
  Démarrage matériel et lancement navigation autonome désactivés par défaut.
- `/nav/state` porte `SAFE_STOP: SCAN_INVALID`, `SCAN_STALE`, `SCAN_RECOVERING`,
  `SCAN_TF_UNAVAILABLE` ou `POSE_STALE`. `/nav/diagnostics` publie JSON avec raison,
  dégagements, arc, marges demandées/effectives, point limitant la marge,
  largeur/profondeur retenues et pose. Le point limitant la marge n'est pas
  nécessairement l'obstacle d'arrêt le long d'un arc.
  `/steering_pwm` publie le PWM réellement envoyé par le pont.

Les géométries basées uniquement sur un nuage d'impacts non vide restent
compatibles avec les anciens tests. Un nuage vide sans information d'observation
renvoie désormais zéro espace libre. Le nœud réel utilise toujours les rayons
et leur observation ; les anciens scénarios ne prouvent pas cette sécurité.

## Marges, vitesse et recul

Marges récentes conservées : `safety_margin=0.02`, `maneuver_margin=0.02`,
`stop_distance=0.08`, `emergency_distance=0.04`. Aucun réglage SLAM n'est modifié
pour masquer une erreur d'échelle. La réduction locale de marge de l'ancien
test d'arc est conservée ; les diagnostics distinguent marge demandée et effective.
L'espacement des vérifications d'arc reste 3 cm : ce n'est pas une preuve
géométrique continue, ni une garantie contre les obstacles hors plan LiDAR.

Le plancher v_min ne relève plus une vitesse limitée par obstacle, courbure ou
passage étroit. Une consigne inférieure à la zone morte moteur reste possible :
mesurer la réponse, puis décider d'un arrêt/contrôle de vitesse adapté.
Une ancienne trace parcourue n'annule plus une case inconnue ou occupée dans
la carte courante. L'ancien test qui autorisait ce comportement est remplacé
par une régression exigeant l'arrêt devant cet obstacle.

Le recul dans un secteur LiDAR inconnu reste interdit même si une vieille carte
dit libre. La carte n'est pas encore une source indépendante horodatée permettant
de libérer ce secteur : certaines manœuvres seront refusées. Ce choix est sûr
mais peut réduire les performances ; il nécessite des essais dédiés.

P2 conditionnel non engagé : pas de Hybrid A*, de nouvel arbitre, d'IMU imposée
ou d'asservissement moteur ajouté. Les distances/phases de manœuvre restent
intégrées depuis la commande, avec leurs temporisations existantes. Un robot
qui patine peut encore surestimer son mouvement ; comparer odom continu et
référence indépendante avant d'engager cette évolution. Ne pas considérer les
essais de navigation complets comme validés.

## Tests et résultats

Environnement : Python 3.11 / NumPy 2.4.6 / pytest 9.2.0 sous Windows ; ROS 2
Jazzy, port série et matériel absents. Tests de callbacks via méthodes réelles
extraites par AST et doubles d'horloge/TF/publications ; ils ne prouvent pas le
fonctionnement des transports ROS, QoS ou lifecycle.

Commandes depuis `Raspberry/au516_nav` :

```bash
python3 -m pytest test/test_scan_safety.py test/test_node_scan_safety.py test/test_calibration_safety.py test/test_map_memory.py -q
python3 -m pytest test/test_scenarios.py -q
```

Résultats de référence avant modification : 16 réussites / 1 échec sur les
17 tests historiques (carte + scénarios). L'anneau fait 1,993786 tour en 120 s,
pour un seuil de 2 tours. Aucune collision dans ce scénario. Ce seuil est conservé.

Régression P0 reproduite avant/après sur le même nuage vide : arc libre 1 m → 0,
dégagement avant 10 m → 0, profondeur des bandes 5 m → 0.
Dernier passage complet sur le code du commit `5906d92` : **59 réussites / 1 échec**,
en 78,11 s. Les 50 tests sécurité/calibration/carte passent. Neuf des dix tests de
scénarios historiques passent ; l'anneau fait 1,984368 tour au lieu de 2 en 120 s,
sans collision (avant : 1,993786). Le seuil n'est ni baissé ni marqué xfail.
Ce léger recul de progression reste à analyser lors des essais de performance,
après validation sécurité. La syntaxe des 41 fichiers Python du paquet, des
lanceurs, des outils et des tests a été vérifiée ; `git diff --check` est propre.
Les tests couvrent aussi cinq couloirs rectilignes de 0,40 à 0,60 m pendant 2 s,
avec paramètres YAML réels, arrière masqué et recul soumis à carte. Ces courts
essais ne valident ni virage en L, ni SLAM, ni parcours réel.
Les tests ament de style exigent ROS et ne sont pas exécutés ici.

## Rejeu SLAM reproductible, sans moteur

`tools/prepare_replay.py` crée un nouveau bag avec /scan, /odom, seulement le TF
odom->base_link et le TF statique base_link->laser. Il retire /map, les commandes
et les anciens TF map->odom : ceux-ci fausseraient la comparaison avec un SLAM
recalculé. Les noms de repères du filtre sont ceux du robot actuel ; adapter
explicitement si le bag en utilise d'autres. Le script refuse une destination
existante et signale les topics indispensables absents.

Dans un environnement ROS isolé (domaine non utilisé par le robot) :

```bash
export ROS_DOMAIN_ID=116
python3 tools/prepare_replay.py /chemin/bag_source /chemin/bag_perception
ros2 launch au516_nav replay.launch.py slam_params:=/chemin/slam_reference.yaml
# autre terminal, même domaine ; ne lancer ni bringup ni pont série
ros2 bag play /chemin/bag_perception --clock
```

Le lanceur replay ne démarre que SLAM et navigation, utilise l'horloge simulée
et remappe la commande vers `/replay/cmd_vel`. Redémarrer les nœuds entre rejeux
(l'horloge et la mémoire ne doivent pas revenir en arrière en cours de session).
Le script et le lanceur sont préparés, mais **non exécutés sous ROS ici**.

Acquisition : immobilité 10 s, ligne mesurée ≥1 m avant/arrière, arcs gauche/droite,
petit circuit fermé. Sauver les paramètres (`ros2 param dump`) et le SHA avec le
bag et une référence au sol/vidéo indépendante. Garder la même acquisition,
vitesse de rejeu et machine pour chaque variante ; changer une seule valeur.

| Comparaison | Valeurs à essayer après calibration | Mesures |
|---|---|---|
| Résolution | 0,025 / 0,05 m | largeur/doublement des murs, CPU |
| Admission des poses | minimum_travel_distance 0,20 / 0,05 m | erreur trajectoire et cap, CPU |
| Confiance angulaire | référence puis une variante documentée | arcs G/D, fermeture de boucle |

Comparer séparément odom->base_link brut et map->base_link corrigé à la référence
indépendante. Relever erreur d'échelle, cap, fermeture (objectif proposé 10 cm / 5°),
temps CPU et faux arrêts. Le commentaire 0,44/0,80 m reste un indice non reproduit.

## Déploiement d'essai et retour arrière (à exécuter par l'équipe)

Ne pas fusionner dans main avant essais réels et accord explicite. Aucun de ces
commandes de déploiement ou mouvement n'a été exécuté pendant cette intervention.
Sauvegarder le SHA actuellement déployé, les paramètres et le firmware Pico.
Préparer un checkout séparé de la branche et construire depuis la source
`Raspberry/au516_nav` ; ne pas réutiliser les anciens `build/install` versionnés.

```bash
git fetch origin
git switch audit/au516-real-validation
git rev-parse HEAD
# Dans un workspace ROS de test neuf avec au516_nav et rplidar_ros sous src/
colcon build --packages-select au516_nav rplidar_ros --symlink-install
source install/setup.bash
ros2 launch au516_nav bringup.launch.py autostart:=false
ros2 run tf2_ros tf2_echo base_link laser
ros2 topic info /cmd_vel -v
ros2 topic info /odom -v
ros2 param dump /pico_bridge
ros2 param dump /local_navigator
ros2 param dump /slam_toolbox
```

E0 roues soulevées : arrêt accessible, opérateur présent ; pertes de commande,
flux interrompu et scans invalides dans un domaine isolé. Mesurer le délai réel
jusqu'à vitesse nulle. E1 manuel lent : trois lignes ≥1 m avant/arrière, neutre,
arcs gauche/droite, table par sens et hystérésis (erreur distance proposée ≤3 %,
cap ≤5° sur 90°). E2 couloir droit : trois répétitions sans contact/faux arrêt.
E3 couloirs 0,40–0,60 m et virages en L des deux côtés, carte et recul masqué.
E4 objectif trois tours sans contact ni intervention avant toute hausse de vitesse.
Enregistrer `/scan /odom /tf /tf_static /map /cmd_vel /encoders /wheel_speeds
/steering_pwm /nav/state /nav/diagnostics /nav/theta_target /nav/path /nav/markers`.

Pour revenir en arrière : arrêter tous les nœuds et la propulsion, réactiver le
checkout/workspace du SHA précédemment sauvegardé, reconstruire et sourcer ce
workspace dans un terminal neuf. Aucun reset forcé, suppression d'acquisition ou
push sur main nécessaire. Une PR pourra être revue après les preuves réelles.
