# Erreurs de carte de l'essai du 2026-10-10 (12:50) : analyse et correction

Essai réel, 240 s de navigation autonome. La voiture a fait 7,75 tours en sens horaire,
d'environ 30,5 s chacun. Ce n'est pas 6,8 tours : ce chiffre venait d'un SLAM qui dérivait.
Sur la carte de slam_toolbox, le rectangle de la piste tourne d'environ 30° par tour et finit
en cercle.

Image de synthèse : `synthese/avant_apres.png`. Les détails sont dans `synthese.json` (causes,
chiffres, listes de changements) et dans `enquetes.json` (les 5 enquêtes et leurs contre-vérifications).

## Causes, par ordre d'importance

1. **Retard du servo de direction (environ 0,17 s), absent de l'odométrie.**
   - Ce qui se passe : en PRESTEER, le navigateur inverse le braquage d'une butée à l'autre
     pendant que la voiture roule encore sur 3 à 7 cm. L'odométrie appliquait la nouvelle
     consigne tout de suite, donc elle comptait ces rotations à l'envers.
   - Effet : +37°/tour d'erreur de cap sur +48°/tour au total. slam_toolbox en garde 98 %.
2. **Table de braquage fausse du côté droit.**
   - Le braquage réel vaut −15,8° à 2000 µs, et non −14,6°.
   - Effet : +13°/tour dans l'odométrie. slam_toolbox corrige presque tout en ligne droite.
3. **slam_toolbox ne rattrape qu'un tiers de l'erreur de son odométrie.** Le mécanisme exact
   n'est pas identifié.
4. **Fermeture de boucle impossible.**
   - `loop_search_maximum_distance` vaut 3,0 m, plus que l'étendue de la trajectoire (2,3 m).
   - L'erreur dépasse déjà 35° au premier repassage.
   - Effet : 100 % de la dérive s'accumule.
5. **Causes mineures** :
   - distorsion du balayage pendant le mouvement : moins de 2°/tour ;
   - décalage temporel scan/odométrie : 50 à 77 ms, sans effet cumulatif ;
   - pas angulaire du pilote.
6. **Environnement** (sans effet sur la dérive) :
   - le plan du LiDAR rase le sommet de l'île centrale, ce qui crée des murs fantômes et des
     trous dans la carte ;
   - l'île a bougé au dernier tour.

Pistes écartées, car elles seraient nuisibles :
- un gain de lacet global ;
- le lacet par différentiel des encodeurs (−357°/tour) ;
- un recalage de laser_x ou laser_yaw.

## Vérification indépendante (`verif_moi/`, code écrit séparément de celui des agents)

- **Rotation pendant les 49 PRESTEER**, en comptant aussi les 0,6 s de roulage qui suivent :
  - rotation réelle (ICP scan contre scan) : −474° ;
  - odométrie enregistrée : −230° ;
  - odométrie rejouée avec un retard de 0,17 s : −449°.
- **Braquage effectif à 2000 µs** (ICP sur 28,6 m) : −15,4°, contre −14,6° dans la table.

## Correction appliquée dans le dépôt (non déployée, non commitée)

Le changement ne touche que l'odométrie : **les impulsions envoyées au servo ne changent pas.**

- `au516_nav/nav_core/steer_odom.py` (nouveau) : braquage effectif par impulsion, plus le retard
  du servo.
- `au516_nav/pico_bridge.py` : le modèle bicyclette de l'odométrie utilise ce braquage effectif.
  Les nouveaux paramètres valent vide ou 0 par défaut, ce qui redonne l'ancien comportement.
- `config/pico_bridge.yaml` :
  - `odom_steer_cal_us` : `[1000, 1226, 1451, 1717, 2000]` ;
  - `odom_steer_cal_rad` : `[0.3371, 0.2127, 0.0084, -0.1373, -0.2754]` ;
  - `steer_delay: 0.17`.
- `test/test_steer_odom.py` : 5 tests. Le test du PRESTEER vérifie que l'ancienne odométrie
  compte la rotation à l'envers et que la nouvelle la compte dans le bon sens.
- `run_recorder.py` / `runlog.py` : nouvelle série `scanstamp`. Elle enregistre l'horodatage
  d'en-tête de /scan, le `scan_time` du pilote et l'âge de la correction map->odom, pour
  mesurer le décalage au prochain essai.

Rejeu de l'essai à travers le code du dépôt (`verif_moi/rejeu_code_repo.py`), comparé au SLAM
LiDAR de référence :

| Odométrie | Tours | Dérive (°/tour) | Moitiés de l'essai | Erreur max |
|---|---|---|---|---|
| Actuelle | −6,70 | +48,9 | +48,0 / +50,4 | 380° |
| Table seule | −7,13 | +28,7 | | 225° |
| Retard seul (0,17 s) | −7,28 | +21,9 | | 171° |
| Table + retard 0,15 s | −7,71 | +2,1 | | 21° |
| **Table + retard 0,17 s** | **−7,74** | **+0,1** | **−0,4 / +0,0** | **14°** |
| Table + retard 0,19 s | −7,80 | −2,5 | | 32° |

Référence : −7,75 tours.

**Limite** : la table et le retard sont ajustés sur ce seul essai (sens horaire, une seule charge
de batterie). Le côté gauche en marche avant est très peu mesuré. Le prochain essai réel sert
donc aussi de validation.

## Reste à faire

- **Sur la voiture** (Pi partagé, avec l'accord de l'équipe) :
  - déployer dans `~/au516_essai_ws` ;
  - faire un essai de 4 tours ou plus.
  - Critères : dérive de /odom inférieure à 5°/tour, slam_toolbox inférieure à 10°/tour, et
    rectangle stable d'un tour à l'autre.
- **Rejeu slam_toolbox** (`tools/replay_slam.py`, dans un ROS_DOMAIN_ID isolé), avec les
  fichiers `synthese/rejeu_R0..R3*.npz` :
  - R0 doit reproduire la dérive de +30°/tour ;
  - R1, avec l'odométrie corrigée, doit descendre sous 5°/tour (prévision non vérifiée).
  - Évaluation : `python synthese/eval_rejeu.py "<ligne imprimée>"`.
- **Pour le tour rapide** : carte du tour 1 construite par notre code, puis localisation au tour 2
  en numpy seul.
  - Le code de départ est dans `carte_maison/`.
  - Hors ligne : 0,9° d'erreur de cap, 3 cm d'erreur de position, 1 à 5 ms par scan sur PC.
  - Le temps de calcul sur le Pi n'est pas mesuré.
- **Côté piste** :
  - fixer l'île au sol ;
  - si le règlement le permet, la rehausser ;
  - vérifier que le LiDAR est de niveau.
