# Projet UR3e Guidé par la Vision — Plan de Groupe (Version Française)

**English version :** [`PLAN.md`](PLAN.md) | **Suivi des tâches & assignations :** [`../TACHES_FR.md`](../TACHES_FR.md)  
Démarré le 10/11/2026. Modifier ce fichier via une pull request comme tout autre fichier.

> [!WARNING]
> **Environnement cible :** L'ensemble des paquets ROS 2, calibrations, scripts Python 3.12 et simulations Gazebo Harmonic de ce dépôt fonctionne sous **Ubuntu 24.04.5 LTS (Noble Numbat)** avec **ROS 2 Jazzy Jalisco**.

## Le projet en un paragraphe

Nous concevons un système de *pick-and-place* guidé par la vision sur un robot UR3e (**ROS 2 Jazzy**) équipé d'une caméra Intel RealSense D435 utilisée en mode RGB uniquement (*RGB-only*) et d'une pince OnRobot 2FG7 : détecter un objet, estimer sa pose, puis le saisir par asservissement visuel ou planification sécurisée. Le travail suit les 5 étapes de [`Project-3A.pdf`](Project-3A.pdf) (Mezouar, Ozgur, Alkhatib) ; chaque étape fait l'objet d'un mini-rapport LaTeX (`reports/step1` à `reports/step5`). L'évaluation finale comprend une présentation de 15 minutes suivie d'une démonstration en direct de 5 minutes le **09/02/2027 (après-midi)**, d'après le `Project-3A.pdf` mis à jour (version du 06/10/2026).

| Étape (*Step*) | Exigences du sujet |
| :--- | :--- |
| 1. Matériel (*Materials*) | Acquisition et traitement d'images (OpenCV, Deep Learning), calibration caméra comparée aux données d'usine RealSense ; commande du robot avec contrôleurs de vitesse articulaire et cartésienne (ROS 2 Jazzy) |
| 2. Configuration système (*System setup*) | Calibration Hand-Eye ($AX = XB$, bride `tool0` vers caméra RealSense) |
| 3. Perception | Détection et estimation de pose des marqueurs ArUco et de l'objet saisissable ; détection : OpenCV vs Deep Learning ; pose : OpenCV vs Deep Learning vs *Structure-from-Motion* |
| 4. Commande (*Control*) | Boucle ouverte avec MoveIt 2 ; boucle fermée : IBVS vs PBVS vs asservissement visuel hybride |
| 5. Scénario | Cas d'usage réel (médical, industriel, domestique, service, extérieur) intégrant les étapes 1 à 4 |

**Questions ouvertes pour les enseignants**

- [x] Date de la démo : **09/02/2027 (après-midi)**, confirmée par le `Project-3A.pdf` mis à jour
- [ ] Le TP1 cite des paquets ROS 1 (`Universal_Robots_ROS_Driver`, `cambel/ur3`) alors que notre workspace cible **Ubuntu 24.04.5 LTS / ROS 2 Jazzy** : confirmer la distribution ROS 2 installée sur les PC de salle de TP
- [x] Configuration caméra : montée sur le poignet (**Eye-in-Hand**, URDF/Xacro + Hand-Eye calibrée)
- [ ] Combien de créneaux hebdomadaires sur le robot réel avons-nous, et pouvons-nous en réserver davantage ?
- [x] Préhenseur disponible : pince parallèle **OnRobot 2FG7** pilotée en XML-RPC (`:41414`), décalage TCP Polyscope `(-2.41, +2.77, +146.95) mm` ; confirmer la liste finale des objets autorisés en démonstration

## Calibration caméra et estimation de pose ArUco

Tout ce qui suit dépend d'intrinsèques exacts ; la calibration caméra vient donc en premier, puis la pose ArUco devient un problème PnP direct.

**Calibration caméra (Step 1)**

1. Imprimer un damier ou une mire ChArUco, mesurer la taille des cases en mm.
2. Capturer 20 à 30 images couvrant tout le champ image, avec des inclinaisons jusqu'à environ 45°.
3. Exécuter `cv2.calibrateCamera` (ou `cv2.aruco.calibrateCameraCharuco` via `ros2 run calibration calibrate_camera_intrinsics`) pour obtenir $K$ et les coefficients de distorsion.
4. Comparer aux intrinsèques d'usine publiés sur le topic RealSense `/camera/camera/color/camera_info` : $f_x, f_y, c_x, c_y$ et l'erreur de reprojection en pixels figurent dans [`reports/step1/`](../reports/step1/Step1_UR3e_Report.pdf).

**Pose ArUco (début du Step 3)**

1. Détecter les coins avec le détecteur compatible OpenCV 4.6+ dans `perception/ur3e_vision_pipeline.py` (Auto-Detect `4x4`, `5x5`, `6x6`, `7x7`).
2. Estimer la pose du marqueur dans le repère caméra avec `cv2.solvePnPGeneric(..., SOLVEPNP_IPPE_SQUARE)` suivi de `solvePnPRefineLM`.
3. Sortie : vecteur de rotation et translation, c'est-à-dire la transformation caméra $\to$ marqueur ${}^{c}T_{m}$.

Le mode *RGB-only* implique que la seule profondeur disponible provient de la taille connue du marqueur, du plan de travail ($Z = Z_{\text{table}}$) ou d'un reconstruction multi-vues SfM.

## Calibration Hand-Eye

La calibration Hand-Eye détermine la transformation fixe $X = {}^{tool0}T_{c}$ entre la bride du robot et la caméra ; sans elle, aucune mesure caméra ne peut devenir une cible robot fiable.

**Équation (cas eye-in-hand)**

Pour deux poses robot $i$ et $j$ observant la même mire fixe :

$$A = ({}^{b}T_{g_j})^{-1}\,{}^{b}T_{g_i}, \qquad B = {}^{c}T_{t_j}\,({}^{c}T_{t_i})^{-1}, \qquad A\,X = X\,B, \qquad X = {}^{g}T_{c}$$

**Procédure (`calibration/calibrate_hand_eye.py`)**

1. Fixer une mire ChArUco dans l'espace de travail ; elle ne doit pas bouger pendant la collecte.
2. Déplacer le robot à travers 15 à 25 poses présentant des rotations amples et variées autour des 3 axes.
3. À chaque pose, enregistrer `base_link -> tool0` depuis `tf2` et `camera -> cible` depuis `solvePnP`.
4. Exécuter les **5 solveurs OpenCV** (`TSAI`, `PARK`, `HORAUD`, `ANDREFF`, `DANIILIDIS`) et les comparer dans [`reports/step2/`](../reports/step2/Step2_UR3e_Report.pdf).
5. Vérifier la dispersion de ${}^{b}T_{t} = {}^{b}T_{g}\,X\,{}^{c}T_{t}$ puis effectuer un test mécanique de pointage d'un coin avec le bout de la pince OnRobot 2FG7.

## Blocs de tâches (`B0`–`B6`)

```mermaid
flowchart TD
    B0["B0 Infrastructure<br/>ROS 2 Jazzy, pilote UR3e, MoveIt 2,<br/>RealSense RGB-only, Dépôt Git, LaTeX"]
    B1["B1 Calibration caméra<br/>K et distorsion vs données usine"]
    B2["B2 Contrôle en vitesse<br/>vitesse articulaire 100 Hz + cartésienne"]
    B4a["B4a Détection d'objets<br/>OpenCV vs Deep Learning YOLOv8"]
    B3["B3 Calibration Hand-Eye<br/>bride-caméra X, 5 solveurs"]
    B4b["B4b Estimation de pose<br/>OpenCV PnP vs DL vs SfM"]
    B5a["B5a Saisie boucle ouverte<br/>MoveIt 2 & Look-Mark-Latch"]
    B5b["B5b Asservissement visuel<br/>IBVS vs PBVS vs Hybride 2.5D"]
    B6["B6 Scénario et démo<br/>intégration, Gemma 4, vidéos, démo live"]

    B0 --> B1
    B0 --> B2
    B1 --> B4a
    B1 --> B3
    B2 --> B3
    B4a --> B4b
    B3 --> B4b
    B4b --> B5a
    B4b --> B5b
    B2 -->|commandes vitesse 100 Hz| B5b
    B5a --> B6
    B5b --> B6
```

## Répartition des rôles

| Rôle | Membre | Pilote | Épaule | Livrables principaux |
| :--- | --- | :--- | :--- | :--- |
| **R1 Robot & ROS 2** | **Kamil BENMADI** *(Responsable technique)* | `B0` infra ROS 2 Jazzy, `B2` contrôleurs vitesse 100 Hz, `B5b` asservissement visuel | `B3` collecte poses | `ur3e_bringup`, `ur3e_velocity`, `servoing` (IBVS/PBVS/2.5D), `ur_sim`, `ur_moveit`, `pymoveit2` |
| **R2 Calibration** | **Mohamed Ali JOMAA GHOUIL** | `B1` calibration caméra vs EEPROM, `B3` calibration Hand-Eye (5 solveurs) | `B4b` pose | `calibration/`, `ur3e_bringup/config/ur3e_d435.calib` |
| **R3 Vision classique** | **Kevin PALAIO CORREIA** | `B4` ArUco `IPPE+LM`, contours/OBB OpenCV & PnP, `B5a` MoveIt 2 Pick-and-Place | `B3` calibration | `perception/ur3e_vision_pipeline.py`, `servoing/ur3e_cartesian_moveit.py`, `ur_sim/pick_and_place_grasp.py` |
| **R4 Deep learning** | **Mohamed Taher GUERBEJ** *(Coordinateur)* | `B4` dataset annoté, détecteur YOLOv8 (`dl/`), comparaison pose DL | `B4a` benchmark OpenCV | `dl/`, `perception/grasp_detector.py`, tableau de bord GitHub |
| **R5 SfM & Intégration** | **Dina MOUTIH** | `B4b` pose SfM multi-vues, `B6` scénario applicatif & Gemma 4 FSM, template & rapports LaTeX | `B5a` MoveIt | `perception/sfm_pose_estimator.py`, `servoing/ur3e_gem4_assistant.py`, `reports/` |

## Calendrier vers la soutenance (09/02/2027)

- **B0–B2 Fondations :** 10/11/2026 → 24/11/2026
- **B3 Calibration Hand-Eye (chemin critique) :** 17/11/2026 → 07/12/2026
- **B4 Perception & Pose :** 24/11/2026 → 21/12/2026
- **B5a MoveIt 2 & B5b Asservissement visuel (simu puis réel) :** 07/12/2026 → 19/01/2027
- **B6 Scénario, intégration finale, rapports & répétition :** 05/01/2027 → 09/02/2027 (**Jour J : 09/02/2027**)
