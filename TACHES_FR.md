# Suivi des Tâches & Assignations — Projet UR3e Guidé par la Vision (`B0`–`B6`)

**English version :** [`TASKS.md`](TASKS.md)  
**Plan de groupe :** [`docs/PLAN_FR.md`](docs/PLAN_FR.md) | **Installation :** [`docs/SETUP.md`](docs/SETUP.md) | **Énoncé :** [`docs/Project-3A.pdf`](docs/Project-3A.pdf)  
**Soutenance cible :** **09/02/2027 (après-midi)** — présentation 15 min + démo live 5 min

> [!WARNING]
> **Système & Distribution ROS 2 obligatoires — Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco :**  
> L'ensemble des paquets (`ur3e_bringup`, `ur3e_velocity`, `calibration`, `perception`, `servoing`, `pymoveit2`, `ur_moveit`, `ur_sim`), scripts Python 3.12 et simulations Gazebo Harmonic de ce dépôt est conçu et testé sous **Ubuntu 24.04.5 LTS** avec **ROS 2 Jazzy Jalisco** (compatibilité OpenCV 4.6+).

> **Répartition des rôles (d'après [`docs/PLAN_FR.md`](docs/PLAN_FR.md) & [`README.md`](README.md)) :**  
> - **R1 — Kamil BENMADI** *(Responsable technique)* : `B0` Infra/ROS 2, `B2` Contrôle vitesse 100 Hz, `B5b` Asservissement visuel *(épaule `B3`)*  
> - **R2 — Mohamed Ali JOMAA GHOUIL** : `B1` Calibration caméra, `B3` Calibration Hand-Eye *(épaule `B4b`)*  
> - **R3 — Kevin PALAIO CORREIA** : `B4` ArUco / OpenCV / PnP, `B5a` MoveIt 2 Pick-and-Place *(épaule `B3`)*  
> - **R4 — Mohamed Taher GUERBEJ** *(Coordinateur)* : `B4` Dataset + Détecteur YOLOv8 & Pose DL, Planning & Dashboard *(épaule `B4a`)*  
> - **R5 — Dina MOUTIH** : `B4b` SfM RGB-only, `B6` Scénario applicatif & FSM Gemma 4, Template LaTeX & fusion Step 1–5 *(épaule `B5a`)*

---

## Synthèse par Membre & Avancement

| Membre | Rôle | Livrables terminés | Priorités assignées restantes |
| :--- | :--- | :--- | :--- |
| **Kamil BENMADI (R1)** | Tech Lead — `B0`, `B2`, `B5b` | Architecture modulaire `ros2_ws`, `ur3e_kinematics.py`, pont `ur3e_ros_bridge.py` 100 Hz, `cellule_ur3e.launch.py`, pince `ur3e_gripper_2fg7.py`, lois `IBVS`/`PBVS`/`2.5D` (`ur3e_object_servo_controller.py`), `benchmark_step4_servo.py`, **74/74 tests OK** | Vérifier compilation sur PC du groupe, comparer `IBVS` vs `PBVS` vs `2.5D` à 100 Hz sur robot réel/Gazebo, épauler collecte `B3` |
| **Mohamed Ali JOMAA GHOUIL (R2)** | `B1`, `B3` | Lecture `CameraInfo` RealSense (`fx=603.84`, `fy=603.90`, `K+D`), `calibrate_camera_intrinsics.py` (`--self-test` 0.081 px), calibration initiale `ur3e_d435.calib` + `J6 (+87.92°)`, `calibrate_hand_eye.py` (5 solveurs) | Capturer 20–30 images mire physique, collecter 15–25 poses Hand-Eye variées (avec R1 + R3), benchmark réel 5 solveurs & pointage mécanique 2FG7 |
| **Kevin PALAIO CORREIA (R3)** | `B4` OpenCV/ArUco, `B5a` MoveIt | Auto-Detect ArUco multi-dictionnaires + `IPPE+LM` (`ur3e_vision_pipeline.py`), détection HSV/contours/OBB, `ur3e_cartesian_moveit.py`, `ur_sim/pick_and_place_grasp.py` | Mesurer précision PnP réelle sur table, benchmark détection OpenCV sur l'objet final, valider cycle complet Pick-and-Place MoveIt 2 sans E-Stop |
| **Mohamed Taher GUERBEJ (R4)** | Coordinateur — `B4` DL | Nœud ROS 2 YOLOv8 RGB-only (`perception/grasp_detector.py`, `use_depth:=false`), `dl/README.md`, tableau de bord GitHub Pages (`Taher`) | Constituer/annoter dataset objet final (Drive/`data/`), entraîner YOLOv8 (`.pt` sur Drive), comparer OpenCV vs YOLOv8 & ajouter pose 6D DL |
| **Dina MOUTIH (R5)** | `B4b` SfM, `B6`, Rapports | Pipeline SfM (`perception/sfm_pose_estimator.py` : `405` inliers, `0.045 px`, `|\Delta Z|=0.66 mm`), Look-Mark-Latch + FSM Gemma 4 (`ur3e_gem4_assistant.py`), template LaTeX & brouillons anglais Step 1–5 | Quantifier SfM vs OpenCV vs DL sur l'objet réel, piloter démo finale `B6`, insérer figures/vidéos labo dans `reports/step1..5`, coordonner slides 15 min & démo 5 min |

---

## 0. Bloc `B0` — Infrastructure & Socle ROS 2 Jazzy *(Pilote : R1 — Kamil BENMADI)*

- [x] **[R1 — Kamil BENMADI]** Migration complète sous **Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco / Python 3.12** (compatibilité OpenCV 4.6, Gazebo Harmonic, `pymoveit2`).
- [x] **[R1 — Kamil BENMADI]** Réseau Dual-IP (`192.168.1.101/24`, `192.168.50.101/24`), règles UFW (`50001:50003/tcp`) et connexion live au UR3e réel (`ur_robot_driver` + Dashboard `:29999` + RTDE).
- [x] **[R1 — Kamil BENMADI]** Pilote Python XML-RPC (`:41414`) de la pince **OnRobot 2FG7** (`ur3e_bringup/ur3e_gripper_2fg7.py`) avec offset TCP exact Polyscope `(-2.41, +2.77, +146.95) mm`.
- [x] **[R1 — Kamil BENMADI]** Architecture modulaire `ros2_ws/src/` (`ur3e_bringup`, `ur3e_velocity`, `calibration`, `perception`, `servoing`) + `cellule_ur3e.launch.py` (`mock` / `sim` / `real`).
- [x] **[R1 — Kamil BENMADI + R5 — Dina MOUTIH]** Suite de tests automatisée **74/74 validée** (`servoing/test/test_ur3e_vision.py`, dont expansion Xacro) + modèle LaTeX partagé (`reports/template/`).
- [ ] **[TOUS — Coord : R4 Mohamed Taher GUERBEJ]** Vérifier `colcon build` et `test_ur3e_vision.py` sur chaque PC portable du groupe sous Ubuntu 24.04.5 LTS / ROS 2 Jazzy.
- [ ] **[R4 — Mohamed Taher GUERBEJ]** Lever les dernières questions avec les enseignants (OS/distro des PC de salle, créneaux labo hebdomadaires, liste finale des objets autorisés).

---

## 1. Step 1 — Materials Utilization (`B1` Caméra & `B2` Contrôle Vitesse)

### Bloc `B1` — Acquisition RealSense D435 & Calibration Caméra *(Pilote : R2 — Mohamed Ali JOMAA GHOUIL)*
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL + R1 — Kamil BENMADI]** Acquisition RGB RealSense D435 (`640x480 @ 30 FPS`) et lecture des intrinsèques d'usine (`K`, `D`) sur `/camera/camera/color/camera_info`.
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL]** Script `calibration/calibrate_camera_intrinsics.py` (`cv2.calibrateCamera` / ChArUco + comparaison EEPROM ; `--self-test` RMSE `0.081 px`).
- [ ] **[R2 — Mohamed Ali JOMAA GHOUIL]** Capturer 20–30 images réelles d'une mire échiquier / ChArUco (dimensions mesurées au mm, inclinaisons jusqu'à 45°).
- [ ] **[R2 — Mohamed Ali JOMAA GHOUIL]** Comparer quantitativement $(K, D)$ OpenCV vs intrinsèques d'usine RealSense et insérer les résultats dans [`reports/step1/`](reports/step1/Step1_UR3e_Report.pdf).

### Bloc `B2` — Contrôle en Vitesse Articulaire & Cartésienne *(Pilote : R1 — Kamil BENMADI)*
- [x] **[R1 — Kamil BENMADI]** Validation de `scaled_joint_trajectory_controller` et commutation dynamique vers `forward_velocity_controller` (`speedj` 100 Hz) dans `ur3e_velocity/ur3e_ros_bridge.py`.
- [x] **[R1 — Kamil BENMADI]** Modèle cinématique calibré dans `base_link` et Jacobienne DLS dans `ur3e_velocity/ur3e_kinematics.py`.
- [x] **[R5 — Dina MOUTIH + R1 + R2]** Rédaction/compilation TP1 ([`reports/tp1/`](reports/tp1/TP1_UR3e_Report.pdf)) et premier jet du rapport **Step 1** ([`reports/step1/`](reports/step1/Step1_UR3e_Report.pdf)).

---

## 2. Step 2 — System Setup : Calibration Hand-Eye (`B3`) *(Pilote : R2 — Mohamed Ali, Épaule : R1 — Kamil, R3 — Kevin)*

- [x] **[R1 — Kamil BENMADI + R2 — Mohamed Ali JOMAA GHOUIL]** Description Eye-in-Hand dans `ur3e_bringup/urdf/ur3e_realsense.urdf.xacro` et publication automatique TF2 dans `cellule_ur3e.launch.py`.
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL + R1 — Kamil BENMADI]** Transformation calibrée sauvegardée dans `ur3e_bringup/config/ur3e_d435.calib`, compensation `J6 (+87.92°)` et chaîne `base_link_inertia Rz(pi)` dans `ur3e_kinematics.py`.
- [x] **[R2 — Mohamed Ali JOMAA GHOUIL]** Script comparatif des **5 solveurs** (`TSAI`, `PARK`, `HORAUD`, `ANDREFF`, `DANIILIDIS`) dans `calibration/calibrate_hand_eye.py` (`--self-test` OK).
- [ ] **[R2 — Mohamed Ali + R1 — Kamil + R3 — Kevin]** Acquérir 15–25 poses robot variées devant une mire ChArUco fixe (`tf2 base_link -> tool0` synchronisé avec `solvePnP`).
- [ ] **[R2 — Mohamed Ali + R3 — Kevin]** Mesurer la dispersion de ${}^{b}T_{t} = {}^{b}T_{g}\,X\,{}^{c}T_{t}$ sur les 5 solveurs et réaliser le test physique de pointage d'un coin avec la pince 2FG7.
- [x] **[R5 — Dina MOUTIH + R2]** Premier jet compilé du rapport **Step 2** en anglais ([`reports/step2/`](reports/step2/Step2_UR3e_Report.pdf)) *(captures RViz/pointage à insérer après validation)*.

---

## 3. Step 3 — Perception : Détection & Pose 6D (`B4a`, `B4b`)

### ArUco & Vision Classique OpenCV (`B4a` / `B4b` — *Pilote : R3 — Kevin PALAIO CORREIA*)
- [x] **[R3 — Kevin PALAIO CORREIA]** Détection **Auto-Detect ArUco** multi-dictionnaires + `SOLVEPNP_IPPE_SQUARE` + `solvePnPRefineLM` et calcul des points de saisie contour (`perception/ur3e_vision_pipeline.py`).
- [x] **[R3 — Kevin PALAIO CORREIA]** Pipeline OpenCV classique (segmentation HSV, contours, angle OBB $\theta$, projection rayon-plan RGB-only `pixel_to_table_3d`).
- [ ] **[R3 — Kevin PALAIO CORREIA + R4 — Mohamed Taher GUERBEJ]** Benchmark chiffré sur cellule réelle **OpenCV vs YOLOv8** (taux détection, latence, occlusions/éclairage).

### Détection & Pose Deep Learning (`B4a` / `B4b` — *Pilote : R4 — Mohamed Taher GUERBEJ*)
- [x] **[R4 — Mohamed Taher GUERBEJ]** Nœud ROS 2 YOLOv8 RGB-only (`perception/grasp_detector.py`, `use_depth:=false`) et documentation [`dl/README.md`](dl/README.md).
- [ ] **[R4 — Mohamed Taher GUERBEJ]** Annoter le jeu de données de l'objet cible final et entraîner YOLOv8 (données & poids `.pt` hébergés sur Drive/`data/`).
- [ ] **[R4 — Mohamed Taher GUERBEJ]** Implémenter et comparer la pose 6D par **Deep Learning** face à OpenCV PnP et SfM.

### Pose 6D Structure-from-Motion (`B4b` — *Pilote : R5 — Dina MOUTIH, Épaule : R2 — Mohamed Ali*)
- [x] **[R5 — Dina MOUTIH]** Pipeline **SfM RGB-only deux vues** (`SIFT`/`ORB`, Matrice Essentielle, DLT, *Bundle Adjustment* à échelle contrainte) dans `perception/sfm_pose_estimator.py` (`405` inliers, `0.045 px`, `|\Delta Z|=0.66 mm`, `379 ms`).
- [ ] **[R5 — Dina MOUTIH + R3 — Kevin + R4 — Mohamed Taher + R2 — Mohamed Ali]** Renseigner le tableau comparatif complet **OpenCV vs DL vs SfM** dans [`reports/step3/`](reports/step3/Step3_UR3e_Report.pdf).
- [x] **[R5 — Dina MOUTIH]** Premier jet compilé du rapport **Step 3** en anglais ([`reports/step3/`](reports/step3/Step3_UR3e_Report.pdf)).

---

## 4. Step 4 — Control : Boucle Ouverte & Asservissement Visuel (`B5a`, `B5b`)

### Bloc `B5a` — MoveIt 2 & Pick-and-Place Anti-Collision *(Pilote : R3 — Kevin PALAIO CORREIA, Épaule : R5 — Dina)*
- [x] **[R3 — Kevin PALAIO CORREIA]** Contrôleur cartésien `pymoveit2` (`servoing/ur3e_cartesian_moveit.py`) & séquence `ur_sim/scripts/pick_and_place_grasp.py` avec compensation TCP 2FG7.
- [x] **[R5 — Dina MOUTIH + R1 — Kamil BENMADI]** Mode **Look-Mark-Latch**, IK DLS multi-graines respectant la branche cellule ($J_3 < 0, J_5 = +90^\circ$) et carte d'obstacles 3D (`servoing/ur3e_gem4_assistant.py`).
- [ ] **[R3 — Kevin PALAIO CORREIA + R1 — Kamil]** Test physique bout-en-bout **Marquage $\rightarrow$ Approche $\rightarrow$ Saisie 2FG7 $\rightarrow$ Déplacement $\rightarrow$ Dépose** sans arrêt d'urgence.

### Bloc `B5b` — Asservissement Visuel : IBVS vs PBVS vs Hybride 2.5D *(Pilote : R1 — Kamil BENMADI)*
- [x] **[R1 — Kamil BENMADI]** Implémentation unifiée 100 Hz **IBVS 4 coins ($L_s \in \mathbb{R}^{8\times 6}$)**, **PBVS** et **Hybride 2.5D** + `ServoBenchmarkLogger` (`servoing/ur3e_object_servo_controller.py`).
- [x] **[R1 — Kamil BENMADI]** Simulation comparative `servoing/benchmark_step4_servo.py` et figure générée (`reports/step4/images/step4_servo_convergence.png`).
- [ ] **[R1 — Kamil BENMADI]** Validation et comparaison expérimentale **IBVS vs PBVS vs Hybride 2.5D** sous Gazebo Harmonic puis sur le UR3e réel (`forward_velocity_controller`), avec ajout des courbes dans [`reports/step4/`](reports/step4/Step4_UR3e_Report.pdf).
- [x] **[R5 — Dina MOUTIH + R1]** Premier jet compilé du rapport **Step 4** en anglais ([`reports/step4/`](reports/step4/Step4_UR3e_Report.pdf)).

---

## 5. Step 5 — Scénario Applicatif, Intégration & Soutenance (`B6`) *(Pilote : R5 — Dina MOUTIH, Coord : R4 — Mohamed Taher GUERBEJ, Tous)*

- [x] **[R5 — Dina MOUTIH + R1 — Kamil]** Intégration de l'assistant **Gemma 4** et de la machine d'états Pick-and-Move sécurisée (`servoing/ur3e_gem4_assistant.py`).
- [x] **[R5 — Dina MOUTIH]** Premier jet compilé du rapport **Step 5** en anglais ([`reports/step5/`](reports/step5/Step5_UR3e_Report.pdf)).
- [ ] **[R5 — Dina MOUTIH + TOUS]** Valider le **scénario applicatif complet** enchaînant Steps 1 à 4 sur la cellule UR3e réelle.
- [ ] **[TOUS — Coord : R4 Mohamed Taher GUERBEJ]** Enregistrer vidéos `.mp4`, rosbags et courbes brutes sur Drive pour chaque expérience validée (ne pas pousser `.mp4`/`.pt`/`.bag` sur Git).
- [ ] **[R5 — Dina MOUTIH + TOUS]** Relire et finaliser les 5 rapports LaTeX anglais (`reports/step1`..`reports/step5`) avec les figures expérimentales réelles.
- [ ] **[TOUS]** Préparer le diaporama (**15 minutes**) et effectuer des répétitions chronométrées de la **démonstration live (5 minutes) le 09/02/2027**.
