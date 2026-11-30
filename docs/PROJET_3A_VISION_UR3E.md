# Guide et Architecture : Projet 3A — Vision-Based Robotic Application (UR3e)

> [!WARNING]
> **Environnement :** Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco (Python 3.12) — les scripts `.sh` et l'IHM Robot Studio sont exclus de ce dépôt GitHub.


**English version:** [`PROJET_3A_VISION_UR3E_EN.md`](PROJET_3A_VISION_UR3E_EN.md)  
**Projet :** Application Robotique Guidée par la Vision  
**Robot :** Universal Robots UR3e (ROS 2 Jazzy Jalisco — Ubuntu 24.04 LTS)  
**Capteur :** Caméra Intel RealSense D435 (Mode RGB / Eye-in-Hand)  
**Date :** Année Académique 2026–2027  

---

## 1. Vue d'Ensemble du Projet

L'objectif de ce projet est de concevoir et implanter un système robotique intelligent capable de :
1. Percevoir son environnement via une caméra embarquée sur le poignet (*eye-in-hand*).
2. Détecter et estimer la pose 6D d'objets manipulables et de mires visuelles (ArUco).
3. Asservir les mouvements du robot en boucle fermée (*Visual Servoing*) et planifier des trajectoires sans collision avec MoveIt 2.
4. Exécuter une tâche industrielle de prise et dépose autonome (*Pick-and-Place*).

Le travail réalisé lors du TP 1 et l'adaptation de la cellule UR5e vers l'UR3e fournissent l'intégralité du socle logiciel nécessaire.

---

## 2. Feuille de Route par Étape (Methodology Breakdown)

### Étape 1 : Exploitation du Matériel & Calibration Caméra (Materials Utilization)
* **Acquisition d'images :**
  - Pilote ROS 2 : `ros2 launch realsense2_camera rs_launch.py enable_color:=true enable_depth:=false rgb_camera.color_profile:=640x480x30`
  - Visualisation directe et vérification dans `ROS 2 modular nodes (`servoing`, `perception`)` (30 FPS).
* **Calibration intrinsèque :**
  - Modèle sténopé (*pinhole*) avec matrice intrinsèque $K$ et coefficients de distorsion radiale/tangentielle $D$ :
    $$K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}, \quad D = [k_1, k_2, p_1, p_2, k_3]$$
  - Validation expérimentale des paramètres calculés via OpenCV contre les paramètres d'usine lus sur le topic `/camera/camera/color/camera_info`.
* **Contrôle en vitesse cartésienne et articulaire :**
  - Contrôleurs `joint_trajectory_controller` et `forward_velocity_controller`.

---

### Étape 2 : Configuration Système & Calibration Hand-Eye (System Setup)
* **Problématique :** Déterminer la transformation rigide $T_{\text{tool0}}^{\text{camera}}$ liant la bride mécanique de l'effecteur (`tool0`) au repère optique de la caméra (`camera_color_optical_frame`).
* **Méthode :** Équation de calibration classique $A X = X B$ (formulation de Tsai-Lenz ou Daniilidis).
* **Intégration validée :**
  - Le fichier de calibrage issu de la cellule (`config/ur3e_d435.calib`) donne :
    - Translation : $[+0.07036\text{ m}, -0.03786\text{ m}, +0.03092\text{ m}]$
    - Quaternion : $[q_x=-0.00624, q_y=-0.00065, q_z=0.69415, q_w=0.71981]$
  - Publié dans l'arbre TF par [`ur3e_realsense.urdf.xacro`](../ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro) ou par le publisher statique TF :
    ```bash
    ros2 run tf2_ros static_transform_publisher --x 0.070359 --y -0.037861 --z 0.030916 --qx -0.006238 --qy -0.000647 --qz 0.694147 --qw 0.719806 --frame-id tool0 --child-frame-id camera_color_optical_frame
    ```

---

### Étape 3 : Perception & Estimation de Pose 6D (Perception)
* **Détection d'objets (Comparaison OpenCV vs Deep Learning) :**
  1. *OpenCV classique :* Segmentation couleur HSV, seuillage Otsu, détection de contours et ajustement d'ellipses / boîtes englobantes orientées (*OBB*).
  2. *Deep Learning :* Modèle YOLO (ex: `best_kaagle_10mars.pt` ou YOLOv8-nano) entraîné sur les pièces/chaussures/objets cibles avec sortie bounding boxes et scores de confiance.
* **Estimation de pose 6D :**
  1. *Mires ArUco :* Algorithme PnP (*Perspective-n-Point*) via `cv2.solvePnP` sur les 4 coins du marqueur (ID #582).
  2. *Objets texturés / non-texturés :* Structure from Motion (SfM) et recalage par ICP (*Iterative Closest Point*) ou réseau direct d'estimation de pose 6D (ex: PoseCNN, PVNet).

---

### Étape 4 : Commande & Asservissement Visuel (Control)
* **Commande en Boucle Ouverte :**
  - Planification cartésienne par MoveIt 2 via [`ur3e_cartesian_moveit.py`](../ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py).
* **Commande en Boucle Fermée (Visual Servoing) :**
  1. *IBVS (Image-Based Visual Servoing) :*
     - Espace de travail : pixels de l'image $s = [u, v]^T$.
     - Matrice d'interaction $L_s$ (Jacobien d'image) reliant la vitesse des caractéristiques dans l'image au torseur cinématique de la caméra $v_c = [v, \omega]^T$ :
       $$\dot{s} = L_s \cdot v_c, \quad v_c = -\lambda L_s^+ (s - s^*)$$
  2. *PBVS (Position-Based Visual Servoing) :*
     - Espace de travail : coordonnées 3D estimées dans l'espace cartésien.
  3. *Hybrid Visual Servoing (2.5D) :*
     - Découplage de la translation (espace image) et de la rotation (espace cartésien) pour garantir la convergence tout en évitant la perte de l'objet dans le champ de vue.

---

### Étape 5 : Scénario Applicatif & Démonstration Finale
* Scénario industriel proposé : **Tri & Palettisation Automatisée avec Contrôle Qualité Optique**.
* Cycle opérationnel automatisé :
  1. Départ posture `Home`.
  2. Descente en posture `Observation_Table` (altitude $Z = 350\text{ mm}$).
  3. Détection et centrage visuel (IBVS) sur l'objet cible.
  4. Descente contrôlée `Pre_Grasp_Pose` $\rightarrow$ `Pick_Approach`.
  5. Saisie de la pièce.
  6. Évacuation et dépose dans le bac récepteur `Place_Bin`.
  7. Retour sécurisé en position `Home`.

---

## 3. Commandes Rapides pour le Projet

```bash
# Lancement de l'environnement complet UR3e + Studio
ros2 launch ur3e_bringup cellule_ur3e.launch.py mode:=real

# Déplacement cartésien MoveIt 2
python3 "ros2_ws/src/servoing/servoing/ur3e_cartesian_moveit.py" --interactive

# Test de la détection de marqueur ArUco
ros2 run aruco_ros single --ros-args -p marker_size:=0.100 -p marker_id:=582 -p reference_frame:=camera_color_optical_frame -p camera_frame:=camera_color_optical_frame -p marker_frame:=aruco_marker_frame -r /image:=/camera/camera/color/image_raw -r /camera_info:=/camera/camera/color/camera_info
```
