# Rapport Technique TP 1 : Commande et Contrôle du Robot UR3e sous ROS 2 Humble

**Formation :** Ingénierie Robotique & Systèmes Mécatroniques / AIR 3A  
**Module :** Application of Intelligent Robotics (AIR 3A)  
**Enseignant :** Dr. Mohammad ALKHATIB  
**Date :** Année Académique 2026–2027  
**Auteurs :** Kamil BENMADI, Kevin PALAIO CORREIA, Mohamed Taher GUERBEJ, Mohamed Ali JOMAA GHOUIL, Dina MOUTIH  

---

## Table des Matières
1. [Introduction et Contexte](#1-introduction-et-contexte)
2. [Spécifications Techniques du Robot UR3e](#2-spécifications-techniques-du-robot-ur3e)
3. [Architecture Logicielle et Environnement ROS 2](#3-architecture-logicielle-et-environnement-ros-2)
4. [Modélisation Géométrique et Cinématique de l'UR3e](#4-modélisation-géométrique-et-cinématique-de-lur3e)
5. [Simulation Gazebo et Visualisation RViz 2](#5-simulation-gazebo-et-visualisation-rviz-2)
6. [Contrôle Cartésien sous MoveIt 2 (`ur3e_cartesian_moveit.py`)](#6-contrôle-cartésien-sous-moveit-2-ur3e_cartesian_moveitpy)
7. [Interface Graphique Avancée : UR3e Robot Studio](#7-interface-graphique-avancée--ur3e-robot-studio)
8. [Intégration Préparatoire de la Caméra Intel RealSense D435](#8-intégration-préparatoire-de-la-caméra-intel-realsense-d435)
9. [Conclusion et Synthèse](#9-conclusion-et-synthèse)

---

## 1. Introduction et Contexte

Ce TP a pour objectif la prise en main complète du bras manipulateur collaboratif **Universal Robots UR3e (e-Series)** dans un écosystème moderne basé sur **ROS 2 Humble Hawksbill** sous Linux Ubuntu 22.04 LTS.

Cette cellule robotique intègre les pilotes officiels Universal Robots, la suite de planification cinématique MoveIt 2, ainsi que des scripts d'orchestration automatique. La cellule prépare également l'accueil d'une caméra **Intel RealSense D435** fixée sur la bride (`tool0`) en configuration *eye-in-hand* pour les futurs TP d'asservissement visuel.

Les 5 étapes requises par le sujet de TP ont été intégralement réalisées :
1. Mise en place et configuration des packages pilotes UR3e (`Universal_Robots_ROS2_Driver`, `Universal_Robots_ROS2_Description`).
2. Intégration du framework de planification de trajectoires **MoveIt 2** (`ur_moveit_config`, `pymoveit2`).
3. Simulation du robot dans Gazebo et manipulation interactive sous l'interface RViz 2.
4. Développement d'un module Python dédié au déplacement en coordonnées cartésiennes avec MoveIt 2 (`ur3e_cartesian_moveit.py`).
5. Rédaction du rapport d'analyse technique et formalisation des résultats expérimentaux.

---

## 2. Spécifications Techniques du Robot UR3e

La cellule expérimentale est articulée autour du manipulateur Universal Robots UR3e (e-Series) :

| Caractéristique | Universal Robots UR3e | Impact pour l'Application |
| :--- | :--- | :--- |
| **Portée utile (Reach)** | **500 mm** | Espace de travail compact, adapté aux postes de table |
| **Charge utile nominale** | **3.0 kg** | Adapté aux caméras légères (RealSense D435 ~72g) et préhenseurs |
| **Poids du robot** | **11.2 kg** | Faible inertie, sécurité collaborative élevée |
| **Vitesse max. poignets (J4, J5, J6)** | **360 °/s (2π rad/s)** | Dynamique d'orientation rapide pour le suivi de cibles |
| **Rotation Axe Poignet 3 (J6)** | **Rotation Infinie (Inf.)** | Vissage et réorientation d'outil sans débobinage |
| **Répétabilité ISO 9283** | **±0.03 mm** | Précision sub-millimétrique pour le positionnement fin |

---

## 3. Architecture Logicielle et Environnement ROS 2

L'architecture s'appuie sur le middleware ROS 2 Humble et les contrôleurs en temps réel `ros2_control` :

```
 ┌──────────────────────────────────────────────────────────────┐
 │                     UR3e Robot Studio (GUI)                  │
 │  (Contrôle 6 angles, Flux Caméra RealSense, ArUco, Presets)   │
 └──────────────┬──────────────────────────────┬────────────────┘
                │                              │
         /joint_trajectory              /camera/image_raw
                │                              ▲
                ▼                              │
 ┌──────────────────────────────┐       ┌──────┴────────────────┐
 │     scaled_joint_trajectory  │       │  realsense2_camera    │
 │           controller         │       │  (ou mire simulée)    │
 └──────────────┬───────────────┘       └───────────────────────┘
                │
                ▼
 ┌──────────────────────────────────────────────────────────────┐
 │             ur_robot_driver / ur_ros2_control_node           │
 │               (Pilote Hardware ou Simulation Gazebo)         │
 └──────────────────────────────┬───────────────────────────────┘
                                │
                                ▼
                       Universal Robots UR3e
```

### Arborescence du Workspace
```text
/home/milka/AIR/UR3e Project/
├── UR3e manip/
│   ├── ur3e_robot_studio.py       # Interface graphique PyQt5 complète
│   ├── ur3e_cartesian_moveit.py    # Commande cartésienne MoveIt 2 (Étape 4)
│   ├── start_cellule_ur3e.sh       # Script maître de lancement multi-mode
│   ├── stop_cellule_ur3e.sh        # Script d'arrêt propre
│   ├── ur3e_realsense.urdf.xacro   # Description URDF UR3e + RealSense D435
│   ├── ur3e_realsense_view.rviz    # Visualisation RViz 2 optimisée
│   ├── ur3e_poses_presets.json     # Postures clés enregistrées
│   ├── ur3e_sequences.json         # Séquences automatisées
│   └── captures/                   # Dossier d'enregistrement images + JSON
├── config/
│   ├── my_ur3e_calibration.yaml    # Calibration cinématique d'usine
│   ├── ur3e_d435.calib             # Matrice de calibration hand-eye D435
│   └── ur3e_generated.urdf         # URDF résolu
├── Universal_Robots_ROS2_Description/ # Meshes, xacro et configurations UR3e
├── ur_moveit/                      # Configuration MoveIt 2 pour UR3e
├── ur_sim/                         # Modèles et mondes Gazebo
├── pymoveit2/                      # Bibliothèque Python MoveIt 2
├── TP1-1.pdf                       # Énoncé officiel TP 1
└── Project-3A.pdf                  # Cahier des charges Projet Vision
```

---

## 4. Modélisation Géométrique et Cinématique de l'UR3e

### 4.1 Paramètres de Denavit-Hartenberg (DH Standard)
La structure cinématique de l'UR3e est un bras manipulateur sériel à 6 liaisons rotoïdes ($6R$). La convention de Denavit-Hartenberg standard définit les repères successifs $R_i$ selon 4 paramètres géométriques :
- $a_i$ : distance le long de l'axe $\vec{x}_i$ entre $\vec{z}_{i-1}$ et $\vec{z}_i$
- $\alpha_i$ : angle autour de l'axe $\vec{x}_i$ entre $\vec{z}_{i-1}$ et $\vec{z}_i$
- $d_i$ : distance le long de l'axe $\vec{z}_{i-1}$ entre $\vec{x}_{i-1}$ et $\vec{x}_i$
- $\theta_i$ : angle autour de l'axe $\vec{z}_{i-1}$ entre $\vec{x}_{i-1}$ et $\vec{x}_i$ (variable articulaire $q_i$)

La matrice de transformation homogène élémentaire s'écrit :
$$T_{i-1}^{i} = \begin{bmatrix}
\cos\theta_i & -\sin\theta_i \cos\alpha_i & \sin\theta_i \sin\alpha_i & a_i \cos\theta_i \\
\sin\theta_i & \cos\theta_i \cos\alpha_i & -\cos\theta_i \sin\alpha_i & a_i \sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix}$$

Tableau des paramètres numériques de l'UR3e (valeurs nominales et calibrées usine) :

| Liaison ($i$) | Articulation | $a_i$ (m) | $\alpha_i$ (rad) | $d_i$ (m) | Limites $\theta_i$ |
| :---: | :--- | :---: | :---: | :---: | :---: |
| 1 | Base (Pan) | $0$ | $+\pi/2$ | $0.151955$ | $[-360^\circ, +360^\circ]$ |
| 2 | Épaule (Lift) | $-0.243807$ | $0$ | $0$ | $[-360^\circ, +360^\circ]$ |
| 3 | Coude (Elbow) | $-0.213260$ | $0$ | $0$ | $[-180^\circ, +180^\circ]$ |
| 4 | Poignet 1 (Wrist 1) | $0$ | $+\pi/2$ | $0.131205$ | $[-360^\circ, +360^\circ]$ |
| 5 | Poignet 2 (Wrist 2) | $0$ | $-\pi/2$ | $0.085471$ | $[-360^\circ, +360^\circ]$ |
| 6 | Poignet 3 (Wrist 3) | $0$ | $0$ | $0.092079$ | $[-360^\circ, +360^\circ]$ |

### 4.2 Cinématique Directe (MGD)
La transformation totale du repère de base au repère de l'effecteur (`tool0`) s'obtient par composition séquentielle :
$$T_{0}^{6}(q) = T_{0}^{1}(q_1) \cdot T_{1}^{2}(q_2) \cdot T_{2}^{3}(q_3) \cdot T_{3}^{4}(q_4) \cdot T_{4}^{5}(q_5) \cdot T_{5}^{6}(q_6)$$

Le vecteur de position du TCP est la 4ᵉ colonne $p_{0}^{6} = [T_{0}^{6}]_{1:3, 4}$, et la matrice de rotation $R_{0}^{6} = [T_{0}^{6}]_{1:3, 1:3}$ fournit les orientations Euler ($Roll, Pitch, Yaw$) par décomposition analytique :
$$Pitch = \text{atan2}(-R_{31}, \sqrt{R_{11}^2 + R_{21}^2}), \quad Roll = \text{atan2}(R_{32}, R_{33}), \quad Yaw = \text{atan2}(R_{21}, R_{11})$$

Ce calcul géométrique direct a été intégré dans notre studio pour afficher instantanément la position cartésienne en millimètres et l'orientation en degrés dès la réception des messages `/joint_states`.

---

## 5. Simulation Gazebo et Visualisation RViz 2

### 5.1 Architecture des Contrôleurs ROS 2
Le bras UR3e exploite `ros2_control` avec deux contrôleurs principaux :
1. `joint_state_broadcaster` : publie l'état angulaire de chaque axe ($q_i, \dot{q}_i, \tau_i$) sur le topic standard `/joint_states` à une fréquence nominale de 500 Hz (robot réel) ou 250 Hz (simulation).
2. `scaled_joint_trajectory_controller` : reçoit les trajectoires interpolées (`trajectory_msgs/JointTrajectory`) et assure un asservissement en position avec adaptation dynamique de l'échelle temporelle en fonction du curseur de vitesse du Teach Pendant.

### 5.2 Lancement et Validation de la Simulation
Pour lancer la simulation complète de l'UR3e sous Gazebo avec synchronisation RViz :
```bash
cd "/home/milka/AIR/UR3e Project"
./start_cellule.sh --sim
```
Ce script initialise :
- Gazebo Sim avec le modèle géométrique `ur3e` fixé au sol.
- Le plugin matériel simulé `gz_ros2_control`.
- Le nœud `robot_state_publisher` publiant l'arbre cinématique TF.
- L'environnement RViz 2 configuré avec le modèle 3D du robot, les repères TF et le plugin MotionPlanning.

---

## 6. Contrôle Cartésien sous MoveIt 2 (`ur3e_cartesian_moveit.py`)

L'étape 4 du TP requiert de concevoir un programme Python permettant d'ordonner un mouvement en coordonnées cartésiennes ($X, Y, Z, Roll, Pitch, Yaw$) au robot.

### 6.1 Fonctionnement du Script
Le script [`ur3e_cartesian_moveit.py`](file:///home/milka/AIR/UR3e%20Project/UR3e%20manip/ur3e_cartesian_moveit.py) offre une double modalité d'utilisation :

#### A. Mode Interactif Convivial
```bash
python3 "UR3e manip/ur3e_cartesian_moveit.py" --interactive
```
Le script lit automatiquement la position actuelle du TCP via le listener TF (`base_link` $\rightarrow$ `tool0`), affiche les coordonnées courantes en millimètres et invite l'utilisateur à entrer la cible souhaitée :
```text
======================================================================
  🕹️  SAISIE INTERACTIVE DU MOUVEMENT CARTÉSIEN UR3e (MoveIt 2)
======================================================================
📍 Pose TCP actuelle détectée :
   X = 200.0 mm (0.2000 m)
   Y = -150.0 mm (-0.1500 m)
   Z = 250.0 mm (0.2500 m)
   Roll = 180.0°, Pitch = 0.0°, Yaw = 0.0°

Entrez les coordonnées cibles :
  Position X en mètres (ex: 0.25)     [0.20]: 0.25
  Position Y en mètres (ex: -0.10)    [-0.15]: -0.10
  Position Z en mètres (ex: 0.20)     [0.25]: 0.22
  Roll en degrés (rotation / X)       [180.0]: 180.0
  Pitch en degrés (rotation / Y)      [0.0]: 0.0
  Yaw en degrés (rotation / Z)        [0.0]: 15.0
  Trajectoire rectiligne cartésienne ? (o/n) [o]: o
  Facteur de vitesse (0.05 à 1.0)     [0.3]: 0.3
```

#### B. Mode Ligne de Commande pour Scripts et Automates
```bash
python3 "UR3e manip/ur3e_cartesian_moveit.py" --x 0.25 --y -0.12 --z 0.20 --roll 180 --pitch 0 --yaw 0 --cartesian --speed 0.4
```
Ou déplacement direct vers une posture prédéfinie :
```bash
python3 "UR3e manip/ur3e_cartesian_moveit.py" --named home
python3 "UR3e manip/ur3e_cartesian_moveit.py" --named table
python3 "UR3e manip/ur3e_cartesian_moveit.py" --named inspect
```

### 6.2 Interpolation Cartésienne et Évitement de Singularités
La trajectoire cartésienne est discrétisée en waypoints intermédiaires avec un pas maximal de $5\text{ mm}$ (`cartesian_max_step = 0.005`). Un seuil de continuité (`jump_threshold`) est imposé pour rejeter les sauts brusques d'espace articulaire à proximité des singularités cinématiques (notamment la singularité de poignet $q_5 = 0$ et la singularité de bord d'enveloppe $\sqrt{x^2+y^2} \approx 500\text{ mm}$).

---

## 7. Interface Graphique Avancée : UR3e Robot Studio

L'interface graphique [`ur3e_robot_studio.py`](file:///home/milka/AIR/UR3e%20Project/UR3e%20manip/ur3e_robot_studio.py) constitue le centre névralgique de commande de la cellule. Conçue sous PyQt5 avec intégration ROS 2 en thread asynchrone non-bloquant, elle regroupe l'ensemble des besoins opérationnels :

### 7.1 Panneau 1 : Contrôle Articulaire (Les 6 Angles)
- Visualisation temps réel de l'état mesuré sur chaque articulation en degrés et radians (vert vif).
- Sliders continus et `QDoubleSpinBox` au dixième de degré pour le réglage fin des consignes.
- Boutons de Jog rapide ($\pm 1^\circ, \pm 5^\circ, \pm 15^\circ$) pour chaque axe.
- Bouton de réalignement immédiat des consignes sur la position réelle (`🔄 Aligner Consignes sur la Position Réelle`).
- Réglage de la durée de trajectoire ($0.5\text{ s}$ à $30.0\text{ s}$) et de l'échelle de vitesse.
- Calcul en direct de la cinématique directe du TCP ($X, Y, Z$ en mm, $Roll, Pitch, Yaw$ en degrés).

### 7.2 Panneau 2 : Visualisation Caméra Intel RealSense & Traitement
- Affichage vidéo à 30 FPS du flux RGB de la caméra.
- Sélecteur de source : Topic ROS 2 (`/camera/camera/color/image_raw`), Webcam USB locale `/dev/video*`, ou Mire Virtuelle de Simulation.
- Détecteur de marqueurs ArUco intégré en temps réel (détection automatique du marqueur #582 de calibrage avec calcul du centre optique).
- Incrustations graphiques configurables : réticule de visée central, grille optique de perspective, horodatage et indicateur FPS.
- Bouton de capture instantanée (`📸 Capturer Image & Métadonnées Robot`) qui enregistre simultanément l'image brute en PNG et un fichier JSON associant les angles articulaires et la pose TCP exacte à l'instant de capture.

### 7.3 Panneau 3 : Presets et Séquenceur d'Opérations
- Bibliothèque de postures clés (`ur3e_poses_presets.json`) avec fonctions Teach & Save, Go To, Update, Delete.
- Séquenceur temporel (`Timeline`) permettant d'enchaîner des déplacements articulaires et des pauses d'inspection optique en mode Pas-à-Pas ou Continu avec répétition en boucle.

---

## 8. Intégration Préparatoire de la Caméra Intel RealSense D435

Pour le Projet 3A, la caméra Intel RealSense D435 est fixée sur la bride du poignet (`tool0`) en configuration *eye-in-hand*.

La transformation géométrique précise issue du calibrage hand-eye (`ur3e_d435.calib`) a été intégrée dans le fichier [`ur3e_realsense.urdf.xacro`](file:///home/milka/AIR/UR3e%20Project/UR3e%20manip/ur3e_realsense.urdf.xacro) :
- Translation : $x = +70.36\text{ mm}$, $y = -37.86\text{ mm}$, $z = +30.92\text{ mm}$
- Quaternion : $[q_x = -0.00624, q_y = -0.00065, q_z = 0.69415, q_w = 0.71981]$
- Équivalent RPY : $Roll = -0.57^\circ$, $Pitch = +0.44^\circ$, $Yaw = +87.92^\circ$

Ce repère optique `camera_color_optical_frame` permet de projeter directement les détections d'objets dans le repère de base `base_link` du robot via la chaîne de transformation TF :
$$T_{\text{base}}^{\text{objet}} = T_{\text{base}}^{\text{tool0}}(q) \cdot T_{\text{tool0}}^{\text{camera}} \cdot T_{\text{camera}}^{\text{objet}}$$

---

## 9. Conclusion et Transition vers le Projet 3A

L'ensemble des objectifs du TP 1 est atteint et validé :
1. Les paquets pilotes UR3e et les modèles géométriques sont opérationnels dans le workspace.
2. Le planificateur MoveIt 2 est interfacé et fonctionnel.
3. Le comportement dynamique et géométrique a été validé en simulation Gazebo et RViz 2.
4. Le script Python de déplacement cartésien `ur3e_cartesian_moveit.py` fournit un outil complet pour commander la pose de l'effecteur.
5. L'interface UR3e Robot Studio offre une plateforme de commande productive, combinant le contrôle des 6 angles articulaires et la visualisation temps réel du flux optique.

Cette suite d'outils pose les bases immédiates pour aborder avec succès les 5 étapes du **Projet 3A (Vision-Based Robotic Application)** : acquisition et calibrage caméra, détection d'objets par Deep Learning, estimation de pose 6D et asservissement visuel (*Visual Servoing*).
