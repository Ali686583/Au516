"""Paramètres de la navigation AU516 (valeurs par défaut à recalibrer sur la vraie voiture).

Toutes les distances sont en mètres, les angles en radians, les vitesses en m/s.
Repère `base_link` : origine au centre de l'essieu ARRIÈRE, x vers l'avant, y vers la gauche.
"""

from dataclasses import dataclass, fields
import math


@dataclass
class VehicleParams:
    wheelbase: float = 0.172  # L : essieu avant <-> essieu arrière (mesuré : 17,2 cm)
    track: float = 0.18  # voie arrière (uniquement pour le diagnostic V_G / V_D)
    width: float = 0.20  # largeur hors-tout
    rear_overhang: float = 0.06  # distance essieu arrière -> pare-choc arrière
    front_overhang: float = 0.30  # distance essieu arrière -> pare-choc avant
    max_steer: float = 0.34907  # braquage max à GAUCHE (rad) ; aussi à droite si max_steer_right = 0
    max_steer_right: float = 0.0  # braquage max à DROITE (rad, > 0) si la direction est asymétrique
    laser_x: float = 0.22  # position du LiDAR dans base_link
    laser_y: float = 0.0
    laser_yaw: float = math.pi  # LiDAR monté à l'envers sur la voiture (vérifié) ; 0.0 s'il est à l'endroit

    @property
    def length(self):
        return self.rear_overhang + self.front_overhang

    @property
    def steer_left(self):
        return self.max_steer

    @property
    def steer_right(self):
        return self.max_steer_right if self.max_steer_right > 0.0 else self.max_steer

    def steer_limit(self, side):
        """Braquage max (> 0) du côté `side` (> 0 gauche, < 0 droite)."""
        return self.steer_left if side >= 0 else self.steer_right

    def curvature_limit(self, side):
        return math.tan(self.steer_limit(side)) / self.wheelbase

    @property
    def max_curvature(self):  # côté le plus faible (bornes symétriques)
        return math.tan(min(self.steer_left, self.steer_right)) / self.wheelbase


@dataclass
class NavParams:
    # --- encombrement et sécurité -------------------------------------------
    safety_margin: float = 0.07  # marge de chaque côté du robot (configurable)
    # --- analyse des directions ---------------------------------------------
    heading_span: float = math.radians(100)  # on évalue θ dans [-span, +span]
    heading_step: float = math.radians(2)
    lookahead_cap: float = 2.5  # au-delà, une direction est considérée "très libre"
    min_passage_depth: float = 0.75  # profondeur libre mini pour qu'un passage soit traversable
    side_window: tuple = (0.15, 1.6)  # fenêtre de profondeur pour estimer les parois
    # --- score ---------------------------------------------------------------
    w_depth: float = 1.0
    w_side: float = 0.6
    w_forward: float = 0.35  # préférence pour continuer tout droit
    w_stability: float = 0.6  # pénalité de changement par rapport à θ précédent
    w_unknown: float = 0.4  # pénalité zones inconnues de la carte SLAM
    w_deadend: float = 1.5  # pénalité directions menant à une impasse connue
    side_cap: float = 0.35
    switch_margin: float = 0.08  # hystérésis entre passages
    # --- centrage et lissage -------------------------------------------------
    centering_gain: float = 0.8  # gain sur l'écart latéral (rad par m relatif)
    centering_deadband: float = 0.04  # m : pas de correction sous ce décalage
    theta_alpha: float = 0.35  # filtre passe-bas sur θ_cible
    theta_rate: float = math.radians(120)  # variation max de θ_cible (rad/s)
    # --- vitesses -------------------------------------------------------------
    v_max: float = 0.60
    v_min: float = 0.12
    v_narrow: float = 0.22  # vitesse max dans un passage étroit
    narrow_width: float = 0.55  # passage "étroit" si largeur dispo < cette valeur
    a_max: float = 0.8  # accélération max (m/s²)
    d_max: float = 1.6  # décélération max (m/s²)
    a_lat_max: float = 0.9  # accélération latérale max dans les virages
    turn_slowdown: float = 0.5  # réduction de vitesse proportionnelle à |θ_cible|
    stop_distance: float = 0.30  # distance d'arrêt devant un obstacle
    slow_distance: float = 1.4  # début du ralentissement
    emergency_distance: float = 0.18  # arrêt immédiat
    lookahead_min: float = 0.45  # pure pursuit L_d = lookahead_min + k*v
    lookahead_gain: float = 0.6
    # --- vérification de l'arc suivi (empreinte de la voiture le long de la trajectoire) --------
    arc_horizon: float = 0.8  # m parcourus vérifiés devant ; en dessous, on cherche un meilleur arc
    arc_w_dev: float = 0.08  # m de dégagement échangés contre 1 m⁻¹ d'écart à la courbure voulue
    wall_turn_dist: float = 0.6  # m : mur devant plus près que ça en virage -> braquage max vers le plus profond
    wall_turn_min_dir: float = math.radians(40)  # la voie la plus profonde doit être sur le côté
    escape_min_free: float = 0.2  # m libres mini le long de l'arc à braquage max pour l'accepter
    resume_min_free: float = 0.4  # m d'arc libre suffisants pour reprendre la route après une manœuvre (0.8 avant : jamais atteint en couloir étroit)
    reverse_retrace_min: float = 0.15  # m : en dessous, la manœuvre recule sur le braquage le plus dégagé
    # --- impasse / demi-tour --------------------------------------------------
    stop_before_turnaround: float = 0.6  # s
    reverse_speed: float = 0.15
    turnaround_max_cycles: int = 4
    rear_clearance_min: float = 0.18
    maneuver_margin: float = 0.06  # m autour de l'empreinte pendant les manœuvres
    maneuver_clearance: float = 0.08  # m de trajet libre mini avant d'inverser le sens de manœuvre
    corner_margin: float = 0.10  # m : coin de la voiture trop près d'un obstacle -> fin de phase
    straight_reverse_dist: float = 0.15  # m reculés roues droites pour se dégager d'un coincement
    reverse_needs_map: bool = True  # recul seulement sur des cases déjà vues libres (arrière aveugle)
    reverse_max_dist: float = 0.20  # m reculés au plus par phase de marche arrière
    reverse_map_margin: float = 0.03  # m autour de l'arrière vérifiés sur la carte
    deadend_memory_radius: float = 0.8
    # --- planificateur de manœuvres (nav_core/planner.py) -----------------------------------
    use_planner: bool = False  # true : recherche à court horizon à la place des phases de demi-tour
    plan_cell: float = 0.02  # m : pas de la grille locale de distance aux obstacles
    plan_step_fwd: float = 0.15  # m : longueur d'un mouvement élémentaire en marche avant
    plan_step_rev: float = 0.09  # m : idem en marche arrière
    plan_substep: float = 0.03  # m : pas de contrôle de collision le long d'un mouvement
    plan_depth: int = 5  # mouvements enchaînés (horizon ≈ plan_depth x plan_step_fwd)
    plan_beam: int = 30  # trajectoires gardées à chaque niveau
    plan_margin: float = 0.03  # m gardés entre la carrosserie et tout obstacle
    plan_clear_soft: float = 0.08  # m : en dessous, la proximité d'un mur est pénalisée
    plan_min_first: float = 0.06  # m libres mini pour engager un mouvement
    plan_w_dist: float = 1.0  # poids de la distance au but (par m)
    plan_w_heading: float = 0.8  # poids de l'écart entre le cap et la direction du chemin (par rad)
    plan_w_clear: float = 2.0  # poids de la proximité des murs
    plan_w_rev: float = 0.5  # coût d'un mètre de marche arrière
    plan_w_gear: float = 0.08  # coût d'un changement de sens de marche
    plan_w_steer: float = 0.02  # coût d'un changement de braquage (butée à butée)
    plan_w_trap: float = 0.3  # coût d'une trajectoire qui finit le nez au mur
    plan_w_switch: float = 0.05  # coût d'inverser le sens de marche tout de suite
    plan_goal_dist: float = 1.2  # m de chemin libre jusqu'au but visé
    plan_guide_clear: float = 0.09  # m : dégagement mini des cases où passe le chemin de guidage
    plan_v_cruise: float = 0.20  # m/s commandés quand la voie est dégagée
    plan_v_crawl: float = 0.16  # m/s commandés à l'approche d'un arrêt ou d'un mur
    plan_presteer: float = 0.3  # s : braquage à l'arrêt avant de changer de sens
    plan_blind_half: float = math.radians(28)  # demi-angle du secteur arrière invisible au LiDAR
    plan_blind_radius: float = 0.7  # m : au-delà, l'arrière n'intéresse pas la manœuvre
    plan_barrier_back: float = 0.6  # m : mur virtuel sur la trace, derrière la voiture (pas de demi-tour)
    plan_gear_commit: float = 0.05  # m parcourus avant de pouvoir inverser le sens de marche
    plan_corner_search: bool = False  # true : virages serrés par recherche de manœuvre complète (en cours de mise au point)
    plan_stuck_time: float = 1.2  # s de commande sans déplacement mesuré -> obstacle invisible
    # piétinement (manœuvres sans avancer) : recherche de manœuvre complète (nav_core/corner.py)
    plan_stall_enable: bool = False  # 2026-12-11 : en cours de mise au point (contacts au banc), désactivé
    plan_stall_time: float = 20.0  # s passées dans un disque de 25 cm avant la recherche
    plan_stall_gain: float = 0.35  # m de chemin restant à gagner (virage franchi)
    plan_stall_gear_cost: float = 0.25  # m équivalents par changement de sens
    plan_stall_margin: float = 0.015  # m de marge carrosserie dans la recherche
    plan_visited_grow: float = 0.0  # m ajoutés autour de la carrosserie pour les cases parcourues (< plan_margin)
    plan_start_rear_free: float = 0.0  # m libres déclarés derrière la voiture au départ (piste en boucle)
    # --- épreuve en deux tours (nav_core/race.py) -------------------------------------------
    # tour 1 : découverte (navigateur local, carte SLAM) ; tour 2 : trajectoire optimisée sur la carte
    race_enable: bool = False  # true : tour de découverte puis tour rapide (nav_core/race.py)
    race_laps: int = 1  # tours rapides après la découverte ; ensuite la voiture s'arrête
    race_margin: float = 0.02  # m entre la carrosserie et les murs de la CARTE (déjà épaissis par le SLAM) au tour rapide
    race_v_max: float = 0.50  # m/s commandés en ligne droite
    race_v_min: float = 0.16  # m/s commandés mini en marche avant
    race_clear_ramp: float = 0.03  # m : au-delà de race_margin + race_clear_ramp des murs, pleine vitesse permise
    race_arc_check_lat: float = 0.0  # m : sous cet écart à la trajectoire, la sécurité scan ne vérifie que la trajectoire (0 = aussi l'arc commandé)
    race_steer_use: float = 0.9  # part du braquage max utilisée par la trajectoire (le reste sert à corriger les écarts)
    race_key_xy: float = 0.03  # m : deux états du A* plus proches que ça (et même cap) sont confondus
    race_key_yaw: float = 5.0  # °
    race_max_head_err: float = 35.0  # ° d'écart de cap avant de rendre la main au navigateur local
    race_rejoin_lat: float = 0.06  # m : écart max pour reprendre la trajectoire
    race_rejoin_head: float = 20.0  # ° : écart de cap max pour reprendre la trajectoire
    # trajectoire à courbure minimale entre les murs (navigation/au516_nav_integre/raceline_opt.py)
    race_mincurv: bool = False
    race_opt_spacing: float = 0.05  # m
    race_opt_max_shift: float = 0.15  # m de part et d'autre du chemin lissé
    race_opt_mus: tuple = (1.0, 4.0, 16.0, 64.0)
    race_opt_iters: int = 400
    race_clear_window: float = 0.0  # m : la limite de vitesse près des murs est le minimum sur ± cette longueur
    race_curv_iters: int = 0  # passes de lissage de la courbure après la tension (0 = aucune)
    race_a_lat: float = 0.6  # m/s² d'accélération latérale admise en virage
    race_a_acc: float = 0.5  # m/s² d'accélération
    race_a_dec: float = 0.8  # m/s² de freinage
    race_v_rev: float = 0.15  # m/s en marche arrière (manœuvres)
    race_gear_time: float = 1.2  # s perdues par changement de sens (arrêt, braquage, redémarrage)
    race_max_lat_err: float = 0.07  # m d'écart à la trajectoire avant de rendre la main au navigateur local
    race_plan_timeout: float = 30.0  # s de calcul maxi pour la trajectoire du tour rapide
    race_wait_frozen: bool = True  # calcul du tour rapide seulement sur la carte figée (lidar_mapper : /lidar_map/frozen)
    race_plan_after: float = 0.25  # m parcourus après la ligne avant de calculer (zone devant déjà balayée au tour 1)
    race_latency: float = 0.05  # s : retard compensé par le suivi (pose prédite)
    race_ld_base: float = 0.10  # m : point visé par la poursuite, à l'arrêt
    race_ld_gain: float = 0.35  # s : + race_ld_gain x vitesse
    race_ld_max: float = 0.35  # m : plafond du point visé
    race_steer_tau: float = 0.0  # s : constante du filtre sur le braquage (0 = sans filtre)
    race_reuse_plan: bool = True  # tours rapides suivants : trajectoire du premier réutilisée (pas de recalcul)
    # Servo de direction (identifié au LiDAR le 2026-12-14) : retard pur, vitesse, constante de temps.
    # Le suivi prédit la pose à l'instant où la nouvelle consigne agira, avec le braquage RÉEL d'ici là.
    race_servo_model: bool = True
    race_servo_delay: float = 0.10  # s
    race_servo_rate: float = 3.0  # rad/s
    race_servo_tau: float = 0.05  # s
    race_kdot_max: float = 0.0  # 1/(m·s) : variation de courbure max (profil de vitesse) ; 0 = pas de limite
    race_clear_pref: float = 0.03  # m : en dessous, la recherche pénalise la proximité des bords (temps x jusqu'à 2)
    race_sim_node_s: float = 0.0005  # jumeau : durée de calcul simulée par noeud A* (estimation Pi 5, PC ~0,00016)
    race_sim_base_s: float = 0.6  # jumeau : durée fixe simulée (carte, chemin restant, lissage)
    # --- sécurité capteurs -----------------------------------------------------
    lidar_min_range: float = 0.05  # m : le RPLIDAR C1 mesure dès 5 cm (le driver annonce 0,15)
    scan_timeout: float = 0.5  # s sans /scan -> arrêt
    pose_timeout: float = 1.0  # s sans pose SLAM -> mode local, vitesse réduite
    degraded_speed_factor: float = 0.6


def update_dataclass(obj, values):
    """Copie dans `obj` les clés de `values` qui correspondent à un champ."""
    names = {f.name for f in fields(obj)}
    for k, v in values.items():
        if k in names:
            cur = getattr(obj, k)
            setattr(obj, k, type(cur)(v) if not isinstance(cur, tuple) else tuple(v))
    return obj
