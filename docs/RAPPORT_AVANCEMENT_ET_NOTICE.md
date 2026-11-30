# Projet 3A — Application Robotique Guidée par la Vision (UR3e)

> [!WARNING]
> **Environnement :** Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco (Python 3.12) — les scripts `.sh` et l'IHM Robot Studio sont exclus de ce dépôt GitHub.

# Rapport d'Audit de PLAN.md, Bilan Réel d'Avancement et Notice de Lancement

**English version:** [`RAPPORT_AVANCEMENT_ET_NOTICE_EN.md`](RAPPORT_AVANCEMENT_ET_NOTICE_EN.md)  
**Membres du groupe :** Kamil BENMADI, Kevin PALAIO CORREIA, Mohamed Taher GUERBEJ, Mohamed Ali JOMAA GHOUIL, Dina MOUTIH  
**Module :** Application of Intelligent Robotics (AIR 3A) — Enseignant responsable : Dr. Mohammad ALKHATIB  
**Plateforme :** Robot Universal Robots UR3e (e-Series) sous **ROS 2 Jazzy Jalisco** (Ubuntu 24.04 LTS)  
**Vision :** Caméra Intel RealSense D435 configurée en **Eye-in-Hand** (embarquée sur la bride mécanique `tool0`)  
**Fichier source analysé (non modifié) :** [`PLAN.md`](PLAN.md)  
**Date de soutenance et démo :** **09/02/2027 (après-midi)** *(version mise à jour de `Project-3A.pdf` du 06/10/2026, envoyée par Dr. Alkhatib le 10/11 ; cf. `docs/PLAN.md`)*

---

## 1. Audit Critique du Fichier `PLAN.md`

### 1.1. Ce qui était explicitement validé *dans le fichier lui-même*
Dans le fichier rédigé par votre collègue :
- **Un seul élément était marqué comme validé (`[x]`)** dans la checklist de départ (lignes 163–171) :
  - `[x] Repo created and pushed`
- **Toutes les autres actions étaient non validées (`[ ]`)** :
  - `[ ] Answer the open questions with the professors`
  - `[ ] ROS2 workspace builds on every laptop`
  - `[ ] Robot moving in Gazebo with MoveIt (TP1 ported to ROS2)`
  - `[ ] Camera calibration images taken, first K computed`
  - `[ ] ArUco detected live with a pose printed`
- **Attribution des rôles (R1 à R5, lignes 118–124)** : Les colonnes « Member » étaient laissées vierges.

---

### 1.2. Réponses Validées aux 5 Questions Ouvertes de `PLAN.md` (Lignes 17–24)

| Question posée dans `PLAN.md` | Réponse Factuelle & Preuve dans le Projet | Statut |
| :--- | :--- | :---: |
| **1. Date de soutenance** | **09/02/2027 (après-midi)**, confirmée par la version mise à jour de `Project-3A.pdf` (06/10/2026). | **Résolu** |
| **2. Distribution ROS 2 en salle de TP** | **ROS 2 Jazzy Jalisco** sous Ubuntu 24.04 LTS (migré depuis Humble / Ubuntu 22.04).<br>Prouvé par le script maître `ros2 launch ur3e_bringup cellule_ur3e.launch.py`, les packages `Universal_Robots_ROS2_Driver` et l'installation `/opt/ros/jazzy`. | **Validé & Migré** |
| **3. Montage de la caméra (Eye-in-hand ou Eye-to-hand ?)** | **Configuration Eye-in-Hand** (RealSense D435 fixée sur la bride `tool0` de l'effecteur).<br>Prouvé par `config/ur3e_d435.calib` (`calibration_type: eye_in_hand`) et l'URDF `ur3e_realsense.urdf.xacro`. | **Validé & Fait** |
| **4. Créneaux robot en salle de TP** | Organisation hebdomadaire sur le planning AIR. Pour éviter la dépendance à la machine physique, le projet a été outillé d'un mode simulation Gazebo miroir (`ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=sim`). | **Opérationnel** |
| **5. Objets à saisir et préhenseur disponible** | Deux modèles existent dans `ur_sim` (OnRobot 2FG7 et Robotiq 2F-85). Le séquençage logique d'ouverture/fermeture est implémenté dans `pick_and_place_grasp.py`. L'objet et le câblage physique (E/S numériques ou RS-485) sont à figer avec l'enseignant pour le test réel. | **À Confirmer** |

---

## 2. État Réel d'Avancement : Ce qui est Fait, À Faire, ou Abandonné

```
Blocs de Travail (PLAN.md)                 État Réel & Qualification
────────────────────────────────────────────────────────────────────────────────
[B0] Infrastructure           ────────►    FAIT & VALIDÉ (Dual-IP, ROS 2 Jazzy, 74/74 tests)
[B1] Camera calibration       ────────►    OUTILLÉ : EEPROM K+D live + calibrate_camera_intrinsics.py (damier réel à capturer)
[B2] Velocity control         ────────►    FAIT : speedj 100 Hz, Jacobien calibré & contrôleur Gazebo/réel prêts
[B3] Hand-eye calibration     ────────►    FAIT & OUTILLÉ : T_tool0_cam publié en TF2 + calibrate_hand_eye.py (5 solveurs)
[B4a] Object detection        ────────►    FAIT (OpenCV) / PRÊT (YOLO RGB-only) : dataset objet final à annoter
[B4b] Pose estimation         ────────►    ARUCO IPPE+LM & RAY-PLANE FAITS / SfM HORS-LIGNE CODÉ (sfm_pose_estimator.py)
[B5a] Open-loop grasp         ────────►    FAIT (CODE) : MoveIt 2 + IK DLS anti-collision + Look-Mark-Latch (test réel requis)
[B5b] Visual servoing         ────────►    FAIT (CODE & SIM) : IBVS 4 coins / PBVS / Hybride 2.5D + benchmark (test réel requis)
[B6] Scenario & Demo          ────────►    INTEGRÉ (Studio + Gemma 4) & 5 mini-rapports LaTeX compilés ; démo réelle à valider
```

### Détail Bloc par Bloc :

### Ce qui est FAIT (Validé à 100%)
1. **Bloc B0 — Infrastructure & Démarrage :**
   - Environnement ROS 2 Jazzy (Ubuntu 24.04 LTS) opérationnel avec configuration réseau **Dual-IP** sur le PC (`192.168.1.101` et `192.168.50.101`), résolvant le problème de communication avec le Teach Pendant Polyscope.
   - Scripts d'orchestration unifiée : `ros2 launch ur3e_bringup cellule_ur3e.launch.py` (lanceur multi-terminaux intelligent avec gestion X11) et ROS 2 launch Ctrl+C shutdown (nettoyage complet des processus).
   - Wrapper de planification MoveIt 2 (`pymoveit2`) et visualisations RViz 2.
   - Suite logicielle avec interface graphique complète :
     - `ROS 2 modular nodes (`servoing`, `perception`)` : Contrôle des 6 axes articulaires, téléopération cartésienne, presets, HUD vidéo augmenté, arrêt d'urgence.
     - ``perception/ur3e_vision_pipeline.py`` : Diagnostic flux vidéo (RealSense RGB, Infrarouge IR1, webcam, flux de test).
   - Rapport TP1 rédigé et compilé en PDF (`TP1_UR3e_Report.pdf`).
   - Banc de tests automatisé : **74/74 tests unitaires réussis** (`ros2_ws/src/servoing/test/test_ur3e_vision.py`). Architecture refactorisée en modules dédiés (`ur3e_kinematics.py`, `ur3e_ros_bridge.py`, `ur3e_hand_servo.py`).

2. **Bloc B3 — Calibration Hand-Eye (Bride $\rightarrow$ Caméra) :**
   - Matrice rigide ${}^{tool0}T_{c}$ calibrée expérimentalement sur la cellule avec `easy_handeye2` et validée dans `config/ur3e_d435.calib` :
     - Translation : $X = +0.07036\text{ m}, Y = -0.03786\text{ m}, Z = +0.03092\text{ m}$
     - Quaternion : $[q_x = -0.00624, q_y = -0.00065, q_z = 0.69415, q_w = 0.71981]$
     - Angles RPY : $[-0.00988\text{ rad}, +0.00773\text{ rad}, +1.53447\text{ rad}]$

3. **Bloc B4a & B4b (ArUco 6D & Détection) :**
   - **Mire ArUco #582 :** Détection continue et calcul de pose 6D via `cv2.solvePnP` (`SOLVEPNP_IPPE_SQUARE`) dans `ur3e_vision_pipeline.py`.
   - **Vision classique OpenCV :** Segmentation couleur HSV, détection de contours et classification géométrique (cercles, rectangles, polygones), projection métrique sur la table.
   - **Suivi gestuel :** Pipeline MediaPipe Hands (21 points 3D, normale paume, détection posture STOP).

4. **Bloc B5a — Prise en Boucle Ouverte (MoveIt 2) :**
   - Planificateur cartésien interactif (`ur3e_cartesian_moveit.py`).
   - Machine d'états séquentielle de Pick-and-Place autonome (`ur_sim/scripts/pick_and_place_grasp.py`).

---

### Ce qui est DÉJÀ CODÉ mais Reste à Finaliser / Intégrer
1. **Bloc B2 & B5b — Asservissement Visuel en Boucle Fermée (IBVS 4 coins / PBVS / Hybride 2.5D) :**
   - *État réel :* Le moteur d'asservissement visuel complet est isolé dans [`ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py`](../ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py) (100 Hz sur `/forward_velocity_controller/commands`) avec IBVS 4 coins ($L_s \in \mathbb{R}^{8\times 6}$), PBVS, Hybride 2.5D et enregistreur CSV (`benchmark_step4_servo.py`).
   - *Ce qu'il reste à faire :* Exécuter et enregistrer la convergence sur le robot UR3e réel (et sous Gazebo).
2. **Bloc B1 (Volet expérimental du rapport Step 1) :**
   - Les paramètres d'usine d'EEPROM observés (`fx=603.84, fy=603.90, cx=333.57, cy=240.0`) ainsi que les coefficients de distorsion `D` sont lus en direct depuis `CameraInfo`. Il reste à capturer 20 à 30 clichés réels d'échiquier physique avec `ros2_ws/src/calibration/calibration/calibrate_camera_intrinsics.py` pour compléter le tableau du Step 1.
3. **Bloc B3 (Volet comparatif Step 2) :**
   - Le script [`ros2_ws/src/calibration/calibration/calibrate_hand_eye.py`](../ros2_ws/src/calibration/calibration/calibrate_hand_eye.py) compare déjà les 5 solveurs OpenCV (`Tsai`, `Park`, `Horaud`, `Andreff`, `Daniilidis`) ; il reste à l'exécuter sur un jeu de 15–25 poses réelles enregistrées sur la cellule et effectuer le test physique de pointage.
4. **Harmonisation YOLO & RGB-only (`grasp_detector.py`) :**
   - Le nœud ROS 2 `grasp_detector.py` fonctionne désormais en **mode RGB-only par défaut** (`use_depth:=false`, projection rayon-plan via Hand-Eye & TF2) conformément à `Project-3A.pdf`, et cherche le modèle dans `models/best_kaagle_10mars.pt`. Il reste à entraîner/placer le fichier de poids adapté à l'objet réel choisi pour la démo.

---

### Ce qui a été ABANDONNÉ ou RÉORIENTÉ
1. **Structure-from-Motion (SfM) en ligne :**
   - **HORS-LIGNE UNIQUEMENT** : Trop lent pour la boucle fermée 30–100 Hz (`379 ms` en `--self-test`). Implémenté dans [`ros2_ws/src/perception/perception/sfm_pose_estimator.py`](../ros2_ws/src/perception/perception/sfm_pose_estimator.py) pour le comparatif expérimental Step 3 (`SIFT`/`ORB` + Matrice Essentielle + DLT + *Bundle Adjustment*).
2. **Contrainte RGB-only stricte (`Project-3A.pdf`) :**
   - **RESPECTÉE PAR DÉFAUT** : Toute l'estimation 3D nominale (`VisionEngine` et `grasp_detector.py`) utilise uniquement la caméra RGB (`pixel_to_table_3d` par intersection rayon optique $\cap$ plan $Z_{\text{table}}$ + `solvePnP` IPPE+LM). L'usage de la profondeur (`use_depth:=true`) reste une option désactivée par défaut.

---

## 3. Plan Explicatif : Feuille de Route vers la Soutenance (09/02/2027)

```text
  ┌────────────────────────────────────────────────────────────────────────┐
  │                           ACQUIS ACTUELS                               │
  │  • Driver UR3e & MoveIt 2 validés en réel et simulation                │
  │  • Calibration Hand-Eye D435 validée (../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib)          │
  │  • Détection ArUco 6D PnP & Formes OpenCV 100% opérationnelles         │
  │  • Moteur Jacobien d'image Ls & boucle vitesse 100 Hz déjà codés       │
  │  • Séquenceur Pick-and-Place MoveIt validé                             │
  └───────────────────────────────────┬────────────────────────────────────┘
                                      │
                                      ▼
  ┌────────────────────────────────────────────────────────────────────────┐
  │         PHASE 1 : Script Autonome d'Asservissement Visuel ArUco (IBVS) │
  │  • Connecter le calcul Ls existant aux 4 coins du marqueur ArUco       │
  │  • Régulation vitesse : dq = J_img+ * (s* - s) à 100 Hz                │
  │  • Test et validation d'abord sous Gazebo (--sim), puis sur robot réel │
  └───────────────────────────────────┬────────────────────────────────────┘
                                      │
                                      ▼
  ┌────────────────────────────────────────────────────────────────────────┐
  │         PHASE 2 : Intégration du Scénario Industriel Complet           │
  │  1. Posture Home -> Observation au-dessus de la zone de travail        │
  │  2. Détection de l'objet / mire ArUco                                  │
  │  3. Centrage fin en boucle fermée (IBVS)                               │
  │  4. Descente cartésienne MoveIt & Fermeture préhenseur                 │
  │  5. Dégagement, dépose dans le bac récepteur et retour Home            │
  └───────────────────────────────────┬────────────────────────────────────┘
                                      │
                                      ▼
  ┌────────────────────────────────────────────────────────────────────────┐
  │         PHASE 3 : Livrables Académiques & Répétition Démo              │
  │  • Compléter les rapports Step 1–5 avec captures & essais réels        │
  │  • Enregistrer les vidéos de secours (backup démo)                     │
  │  • Soutenance (15 min) + Démo réelle (5 min) — 09/02/2027             │
  └────────────────────────────────────────────────────────────────────────┘
```

---

## 4. Notice Simple de Lancement Opérationnel

Voici les instructions claires et directes pour démarrer la cellule sans se perdre.

---

### Méthode 1 : Démarrage Tout-en-Un (Recommandé)

Ouvrez un terminal à la racine du projet (`/home/milka/3A_SIGMA/UR3e Project`) :

- **Sur le Robot Réel :**
  ```bash
  ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=real
  ```
  *(Lance automatiquement le pilote UR3e, MoveIt 2, la caméra RealSense, RViz 2, la console cartésienne et l'interface graphique Studio).*

- **En Simulation Gazebo (depuis chez vous) :**
  ```bash
  ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=sim
  ```

- **Pour Lancer Uniquement le Studio de Vision (sans le bras) :**
  ```bash
  ros2 run perception grasp_detector --ros-args -p use_depth:=false
  ```

- **Arrêt Propre et Sécurisé de Tous les Composants :**
  ```bash
  Ctrl+C (in ros2 launch terminal)
  ```

---

### Méthode 2 : Lancement Pas-à-Pas (Pour Débogage Terminal par Terminal)

Si vous devez isoler un nœud ou tester un composant spécifique, ouvrez les terminaux dans cet ordre :

#### Terminal 1 — Pilote UR3e (Robot Réel)
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_robot_driver ur_control.launch.py \
    ur_type:=ur3e \
    robot_ip:=192.168.1.102 \
    reverse_ip:=192.168.1.101 \
    kinematics_params_file:=$(pwd)/config/my_ur3e_calibration.yaml \
    launch_rviz:=false
```
*Action sur le Teach Pendant :* Charger le programme contenant l'URCap **External Control** (`192.168.1.101`, port `50002`), puis appuyer sur **Play (▶)**.

#### Terminal 2 — Planificateur MoveIt 2
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=ur3e launch_rviz:=false
```

#### Terminal 3 — Caméra Intel RealSense D435
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch realsense2_camera rs_launch.py \
    initial_reset:=false \
    enable_color:=true \
    enable_depth:=false \
    rgb_camera.color_profile:=640x480x30
```
*(Si le câble USB bride la bande passante, activez l'infrarouge IR1 `enable_infra1:=true` pour garantir 30 FPS constants).*

#### Terminal 4 — Publication de la Calibration Hand-Eye (TF statique)
```bash
source /opt/ros/jazzy/setup.bash
ros2 run tf2_ros static_transform_publisher \
    --x 0.070359 --y -0.037861 --z 0.030916 \
    --qx -0.006238 --qy -0.000647 --qz 0.694147 --qw 0.719806 \
    --frame-id tool0 --child-frame-id camera_color_optical_frame
```

#### Terminal 5 — Détection ArUco ou Studio de Vision
```bash
source /opt/ros/jazzy/setup.bash
ros2 run perception grasp_detector --ros-args -p use_depth:=false
```
*Ou détection directe du marqueur ArUco #582 :*
```bash
ros2 run aruco_ros single --ros-args \
    -p marker_size:=0.100 \
    -p marker_id:=582 \
    -p reference_frame:=camera_color_optical_frame \
    -p camera_frame:=camera_color_optical_frame \
    -p marker_frame:=aruco_marker_frame \
    -r /image:=/camera/camera/color/image_raw \
    -r /camera_info:=/camera/camera/color/camera_info
```

#### Terminal 6 — Commande Cartésienne Interactive
```bash
source /opt/ros/jazzy/setup.bash
python3 "ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py" --interactive
```

---

## 5. Synthèse des Fichiers Clés du Projet

| Fichier | Emplacement | Rôle Principal |
| :--- | :--- | :--- |
| [`ros2 launch ur3e_bringup cellule_ur3e.launch.py`](../ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py) | `ros2_ws/src/` | Lanceur tout-en-un (robot réel, simulation Gazebo, détection IP automatique) |
| `Ctrl+C` (`ros2 launch` shutdown) | `ros2_ws/src/` | Fermeture et nettoyage propre de tous les processus ROS 2 |
| [`ROS 2 modular nodes (`servoing`, `perception`)`](../ros2_ws/src/ROS 2 modular nodes (`servoing`, `perception`)) | `ros2_ws/src/` | IHM PyQt5 complète (axes, presets, HUD, commande `speedj` 100 Hz, Gemma 4, arrêt d'urgence) |
| [``perception/ur3e_vision_pipeline.py``](../ros2_ws/src/`perception/ur3e_vision_pipeline.py`) | `ros2_ws/src/` | IHM de diagnostic vision, classification de formes et détection ArUco |
| [`ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py) | `ros2_ws/src/` | Cœur algorithmique de perception (OpenCV HSV, Auto-ArUco solvePnP IPPE, MediaPipe) |
| [`ur3e_cartesian_moveit.py`](../ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py) | `ros2_ws/src/` | Contrôleur MoveIt 2 en boucle ouverte pour déplacements cartésiens |
| [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib) | `config/` | Fichier YAML officiel de la matrice Hand-Eye ${}^{tool0}T_{c}$ calibrée |
| [`pick_and_place_grasp.py`](ros2_ws/src/ur_sim/scripts/pick_and_place_grasp.py) | `ros2_ws/src/ur_sim/scripts/` | Machine d'états automatisant l'approche, la saisie et la dépose |
| [`TP1_UR3e_Report.pdf`](reports/tp1/TP1_UR3e_Report.pdf) | `reports/tp1/` | Rapport TP1 compilé (sources LaTeX dans `reports/tp1/latex/`) |
