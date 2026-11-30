# Données Techniques, Métriques de Calibration, Vélocité et Lois d'Asservissement Visuel — Projet UR3e (ROS 2 Jazzy)

**English version:** [`DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E_EN.md`](DONNEES_TECHNIQUES_ET_ASSERVISSEMENT_UR3E_EN.md)  
**Plateforme :** Bras collaboratif Universal Robots UR3e (e-Series, 6 DDL)  
**Système d'exploitation & Middleware :** Ubuntu 24.04.5 LTS (Noble Numbat) — **ROS 2 Jazzy Jalisco** (Python 3.12)  
**Capteur de Vision :** Caméra Intel RealSense D435 montée en configuration **Eye-in-Hand** sur la bride `tool0`  
**Références du dépôt :** [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib), [`ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_kinematics.py`](../ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_kinematics.py), [`ros2_ws/src/perception/perception/ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py), [`ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py`](../ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py), `ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_ros_bridge.py`

---

## 1. Précision de la Calibration (Intrinsèque & Hand-Eye)

### 1.1. Calibration Intrinsèque de la Caméra Intel RealSense D435 (Step 1)

La caméra Intel RealSense D435 est exploitée à une résolution nominale de **$640 \times 480\text{ pixels}$ à $30\text{ FPS}$** sur le topic `/camera/camera/color/image_raw`. Le modèle géométrique sténopé (*pinhole*) projette un point 3D $P_c = [X_c, Y_c, Z_c]^T$ exprimé dans le repère optique `camera_color_optical_frame` vers le plan image $(u, v)$ selon :

$$\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} = \frac{1}{Z_c} K \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} \quad \text{avec} \quad K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$$

et les coefficients de distorsion radiale et tangentielle de Brown-Conrady $D = [k_1, k_2, p_1, p_2, k_3]$.

| Paramètre Intrinsèque | Valeur d'Usine EEPROM observée (`/camera_info`) | Auto-test Synthétique (`calibrate_camera_intrinsics.py --self-test`, 10 vues) | Calibration Physique (20–30 vues labo) |
| :--- | :---: | :---: | :---: |
| **Résolution $(W \times H)$** | $640 \times 480\text{ px}$ | $640 \times 480\text{ px}$ | $640 \times 480\text{ px}$ |
| **Focale horizontale $f_x$** | $603.84\text{ px}$ | $603.02\text{ px}$ | *[À mesurer]* |
| **Focale verticale $f_y$** | $603.90\text{ px}$ | $603.17\text{ px}$ | *[À mesurer]* |
| **Centre optique $c_x$** | $333.57\text{ px}$ | $334.19\text{ px}$ | *[À mesurer]* |
| **Centre optique $c_y$** | $240.00\text{ px}$ | $240.44\text{ px}$ | *[À mesurer]* |
| **Distorsion $D = [k_1, k_2, p_1, p_2, k_3]$** | Lue dynamiquement via `CameraInfo.d` | Rectifiée | *[À mesurer]* |
| **Erreur de reprojection RMSE** | — | **$0.081\text{ px}$** | *[À mesurer]* |

- **Résolution spatiale métrique induite :** À une distance de travail typique de $Z_c = 350\text{ mm}$, $1\text{ pixel}$ correspond à $\Delta X = \frac{Z_c}{f_x} = \frac{350}{603.84} \approx \mathbf{0.58\text{ mm/px}}$. Une erreur de reprojection synthétique de $0.081\text{ px}$ correspond donc à $\approx \pm 0.05\text{ mm}$ (hors bruit capteur réel).

---

### 1.2. Calibration Extrinsèque Hand-Eye (${}^{\text{tool0}}T_{\text{cam}}$, Step 2)

En configuration **Eye-in-Hand**, la caméra est solidaire de l'effecteur (`tool0`). Pour chaque paire de poses $(i, j)$ du robot observant une mire fixe dans la cellule, l'équation homogène de calibration s'écrit :

$$A_{ij} X = X B_{ij} \quad \text{où} \quad \begin{cases} A_{ij} = \left({}^{\text{base}}T_{\text{tool0}}^{(j)}\right)^{-1} {}^{\text{base}}T_{\text{tool0}}^{(i)} & \text{(mouvement relatif de la bride via TF / cinématique directe)} \\ B_{ij} = {}^{\text{cam}}T_{\text{mire}}^{(j)} \left({}^{\text{cam}}T_{\text{mire}}^{(i)}\right)^{-1} & \text{(mouvement relatif de la caméra via solvePnP)} \\ X = {}^{\text{tool0}}T_{\text{cam}} & \text{(transformation rigide inconnue Bride } \to \text{ Caméra)} \end{cases}$$

#### Résultat expérimental validé sur la cellule (`config/ur3e_d435.calib`)

La transformation rigide ${}^{\text{tool0}}T_{\text{cam}}$ calibrée et intégrée dans [`config/ur3e_d435.calib`](../ros2_ws/src/ur3e_bringup/config/ur3e_d435.calib) ainsi que dans [`ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro`](../ros2_ws/src/ur3e_bringup/urdf/ur3e_realsense.urdf.xacro) est :

- **Vecteur de translation ${}^{\text{tool0}}t_{\text{cam}}$ :**
  $${}^{\text{tool0}}t_{\text{cam}} = \begin{bmatrix} +0.070359\text{ m} \\ -0.037861\text{ m} \\ +0.030916\text{ m} \end{bmatrix} = \begin{bmatrix} +70.36\text{ mm} \\ -37.86\text{ mm} \\ +30.92\text{ mm} \end{bmatrix} \quad \left(\|t\| = 85.70\text{ mm}\right)$$

- **Quaternion unitaire $q = [q_x, q_y, q_z, q_w]$ :**
  $$q = [-0.006238, \; -0.000647, \; +0.694147, \; +0.719806]$$

- **Angles d'Euler RPY (Roll, Pitch, Yaw) :**
  $$\text{RPY} = [-0.00988\text{ rad}, \; +0.00773\text{ rad}, \; +1.53447\text{ rad}] = [-0.57^\circ, \; +0.44^\circ, \; +87.92^\circ]$$
  *(Le lacet de $+87.92^\circ \approx +90^\circ$ correspond au montage physique du boîtier RealSense perpendiculaire à l'axe $X$ de la bride `tool0`, avec un biais mécanique réel de $2.08^\circ$ compensé par la calibration).*

- **Matrice de rotation $3 \times 3$ (${}^{\text{tool0}}R_{\text{cam}}$) utilisée dans le contrôleur :**
  $${}^{\text{tool0}}R_{\text{cam}} = \begin{bmatrix} +0.0363 & -0.9993 & +0.0085 \\ +0.9993 & +0.0363 & +0.0095 \\ -0.0098 & +0.0081 & +0.9999 \end{bmatrix}$$

---

### 1.3. Benchmark Quantitatif des 5 Méthodes OpenCV `cv2.calibrateHandEye`

La cohérence de la calibration est évaluée en projetant la pose de la mire fixe dans le repère de base du robot pour l'ensemble des $N$ postures d'acquisition :

$${}^{\text{base}}T_{\text{mire}}^{(k)} = {}^{\text{base}}T_{\text{tool0}}^{(k)} \cdot X \cdot {}^{\text{cam}}T_{\text{mire}}^{(k)}$$

La mire étant immobile sur la table, la dispersion (écart-type / RMSE) de ${}^{\text{base}}T_{\text{mire}}^{(k)}$ mesure directement la précision de $X$ :

| Solveur OpenCV (`cv2.calibrateHandEye`) | Principe Mathématique | Auto-test Synthétique (18 poses, $\sigma_{\text{PnP}}=0.8\text{ mm}, 0.15^\circ$) $\sigma_t$ / $\sigma_R$ | Écart vs `.calib` (Auto-test) | Données Cellule Réelle |
| :--- | :--- | :---: | :---: | :--- |
| **`CALIB_HAND_EYE_PARK`** | Park-Martin (algèbre de Lie $\mathfrak{so}(3)$ + moindres carrés $t$) | **$0.935\text{ mm}$ / $0.149^\circ$** | **$0.532\text{ mm}$ / $0.126^\circ$** | *[À exécuter sur 15–25 poses réelles]* |
| **`CALIB_HAND_EYE_HORAUD`** | Horaud-Dornaika (optimisation non-linéaire quaternions unitaires) | $0.936\text{ mm}$ / $0.149^\circ$ | $0.533\text{ mm}$ / $0.127^\circ$ | *[À exécuter sur 15–25 poses réelles]* |
| **`CALIB_HAND_EYE_TSAI`** | Tsai-Lenz (résolution découplée axe/angle + système linéaire) | $0.938\text{ mm}$ / $0.149^\circ$ | $0.623\text{ mm}$ / $0.141^\circ$ | *[À exécuter sur 15–25 poses réelles]* |
| **`CALIB_HAND_EYE_DANIILIDIS`** | Quaternions duaux (couplage simultané $R, t$ par SVD) | $0.946\text{ mm}$ / $0.149^\circ$ | $0.629\text{ mm}$ / $0.142^\circ$ | *[À exécuter sur 15–25 poses réelles]* |
| **`CALIB_HAND_EYE_ANDREFF`** | Formulation linéaire par produit de Kronecker | $1.196\text{ mm}$ / $0.149^\circ$ | $2.812\text{ mm}$ / $0.126^\circ$ | *[À exécuter sur 15–25 poses réelles]* |

---

## 2. Estimation de Pose des Repères (ArUco 6D) et de l'Objet (Step 3)

### 2.1. Estimation de Pose 6D de la Mire ArUco #582 (`ArucoCalibrationDetector`)

Dans [`ros2_ws/src/perception/perception/ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py), la détection utilise :
- **Dictionnaire :** `cv2.aruco.DICT_5X5_1000` (Marqueur ID **#582**, taille physique $L = 0.100\text{ m} = 100\text{ mm}$).
- **Raffinement sub-pixellique :** `cv2.aruco.CORNER_REFINE_SUBPIX` sur les 4 coins 2D détectés.
- **Solveur géométrique 6D :** `cv2.solvePnPGeneric(..., flags=cv2.SOLVEPNP_IPPE_SQUARE)` suivi de `cv2.solvePnPRefineLM` (*Infinitesimal Plane-Based Pose Estimation* + raffinement Levenberg-Marquardt).

| Métrique de Performance (Mire ArUco #582 à $Z \in [300, 450]\text{ mm}$) | État de Mesure |
| :--- | :---: |
| **Précision planimétrique latérale $(X_c, Y_c)$** | *[À mesurer sur cellule réelle]* |
| **Précision longitudinale en profondeur $(Z_c)$** | *[À mesurer sur cellule réelle]* |
| **Précision angulaire $(\text{Roll}, \text{Pitch}, \text{Yaw})$** | *[À mesurer sur cellule réelle]* |
| **Temps de calcul moyen par image ($640 \times 480$, CPU)** | *[À benchmarker sur cible réelle]* |

---

### 2.2. Comparatif des 3 Approches de Détection et d'Estimation de Pose d'Objet

Conformément au cahier des charges (`Project-3A.pdf`, Step 3), trois familles algorithmiques ont été évaluées :

| Critère | 1. OpenCV Classique (`GeometricShapeDetector`) | 2. Deep Learning (`grasp_detector.py` — YOLOv8) | 3. Structure-from-Motion (`sfm_pose_estimator.py`) |
| :--- | :--- | :--- | :--- |
| **Algorithme implémenté** | Masquage HSV circulaire + Canny + Moments + PCA / `minAreaRect` + Projection rayon optique $\cap$ plan $Z_{\text{table}}$ (`pixel_to_table_3d`) | Inférence YOLOv8 (`models/best_kaagle_10mars.pt`) + Projection rayon-plan RGB-only par défaut (`use_depth:=false`) + TF `base_link` | Extraction `SIFT`/`ORB` multi-vues + Matrice Essentielle (RANSAC) + Triangulation DLT + recalage métrique $q_{1,2}$ + *Bundle Adjustment* |
| **Temps d'exécution / Latence** | **$3.47\text{ ms}$** (CPU mesuré à $640\times 480$, 8 formes) ; ArUco : **$0.71\text{ ms}$** | Dépend du GPU/CPU cible (*[benchmark exact à relever avec poids objet final]*) | **$379.0\text{ ms}$** en `--self-test` ($453$ appariements, $405$ inliers, $60$ pts BA) |
| **Précision de localisation 3D** | Projection sous-pixellique `center_f_px` ; *[précision mm réelle à mesurer]* | Dépend du modèle entraîné sur l'objet réel ; *[à mesurer]* | Auto-test synthétique : reproj. **$0.0445\text{ px}$**, $|\Delta Z_{\text{base}}| = \mathbf{0.66\text{ mm}}$ ; *[essai physique à mener]* |
| **Précision d'orientation $\theta$** | Axe propre PCA / `minAreaRect` (+ transformation `J6` via Hand-Eye) | Boîte englobante 2D + Heuristique `grasp_upper_center` | Reconstruction 6D multi-vues |
| **Robustesse à l'éclairage / texture** | Moyenne (sensible aux ombres portées et reflets spéculaires) | **Élevée** (après entraînement sur dataset représentatif) | Faible sur objets uniformes non-texturés |
| **Compatibilité Temps Réel ($30\text{–}100\text{ Hz}$)** | **OUI** | **OUI** (avec accélération GPU / ONNX) | **NON (Hors-ligne uniquement)** — Étude comparative Step 3 |

---

## 3. Vélocité, Cadencement Temps Réel et Sécurité (Steps 1 & 4)

### 3.1. Limites Constructeurs UR3e vs Consignes Sécurisées en Salle de TP

Le robot **Universal Robots UR3e** possède des capacités dynamiques élevées qu'il est indispensable de brider lors d'un asservissement visuel en laboratoire :

| Articulation / Axe | Nom ROS 2 (`ur_description`) | Course Physique | Vitesse Max Constructeur UR3e | Vitesse Max Bridée Logicielle (`ROS 2 modular nodes (`servoing`, `perception`)`) | Butées Logicielles Anti-Collision (`DEFAULT_SAFE_LIMITS_DEG`) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **J1 — Base (Pan)** | `shoulder_pan_joint` | $\pm 360^\circ$ | $\pm 180^\circ/\text{s}$ ($\pi\text{ rad/s}$) | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$) | $[-350.0^\circ, \; +350.0^\circ]$ |
| **J2 — Épaule (Lift)** | `shoulder_lift_joint` | $\pm 360^\circ$ | $\pm 180^\circ/\text{s}$ ($\pi\text{ rad/s}$) | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$) | $[-170.0^\circ, \; -10.0^\circ]$ (`ur3e_hand_servo.py`) / $[-170.0^\circ, \; +5.0^\circ]$ (`OBJECT_SERVO_SAFE_LIMITS_DEG`) |
| **J3 — Coude (Elbow)** | `elbow_joint` | $\pm 360^\circ$ | $\pm 180^\circ/\text{s}$ ($\pi\text{ rad/s}$) | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$) | $[-150.0^\circ, \; +150.0^\circ]$ |
| **J4 — Poignet 1** | `wrist_1_joint` | $\pm 360^\circ$ | $\pm 360^\circ/\text{s}$ ($2\pi\text{ rad/s}$) | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$) | $[-350.0^\circ, \; +350.0^\circ]$ |
| **J5 — Poignet 2** | `wrist_2_joint` | $\pm 360^\circ$ | $\pm 360^\circ/\text{s}$ ($2\pi\text{ rad/s}$) | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$) | $[-350.0^\circ, \; +350.0^\circ]$ |
| **J6 — Poignet 3 (Roll)** | `wrist_3_joint` | $\pm 360^\circ$ ($\infty$) | $\pm 360^\circ/\text{s}$ ($2\pi\text{ rad/s}$) | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$) | $[-350.0^\circ, \; +350.0^\circ]$ |
| **Effecteur TCP (`tool0`)** | Cartésien MoveIt 2 | Portée $500\text{ mm}$ | $1000\text{ mm/s}$ | **$30\text{ à } 300\text{ mm/s}$** (`velocity_scaling` $0.03\text{–}0.30$) | $Z_{\min} \ge 0.10\text{ m}$ au-dessus de la table |

---

### 3.2. Architecture Multi-Cadence et Paramètres du Contrôleur (`UR3eHandVisualServoController`)

Pour éliminer les saccades (*chattering*) liées à la préemption de splines dans `scaled_joint_trajectory_controller`, l'architecture implémentée dans `ros2_ws/src/ur3e_velocity/ur3e_velocity/ur3e_ros_bridge.py` commute dynamiquement `ros2_control` vers **`forward_velocity_controller`** via le service `/controller_manager/switch_controller` :

1. **Boucle interne RTDE Universal Robots ($500\text{ Hz}$, $T = 2\text{ ms}$) :** Le driver `ur_robot_driver` traduit les consignes de `forward_velocity_controller` en instructions URScript natives `speedj(qd, a, t)` à $500\text{ Hz}$.
2. **Boucle d'asservissement ROS 2 (`_servo_control_loop_100hz`, $100\text{ Hz}$, $T = 10\text{ ms}$) :** Publie en continu des vecteurs `std_msgs/msg/Float64MultiArray` de 6 vitesses articulaires $\dot{q} \in \mathbb{R}^6$ sur `/forward_velocity_controller/commands`.
3. **Boucle de perception caméra RealSense D435 ($30\text{ FPS}$, $T = 33.3\text{ ms}$) :** Extrait les primitives visuelles et rafraîchit la cible de manière *thread-safe*.

| Paramètre du Contrôleur Temps Réel | Symbole | Valeur Configurée | Rôle Physique & Sécurité |
| :--- | :---: | :---: | :--- |
| **Gain proportionnel d'asservissement** | $\lambda$ (`gain`) | **$1.15$** (plage $0.2\text{–}3.0$) | Réactivité exponentielle de convergence sans dépassement |
| **Vitesse articulaire maximale** | $\dot{q}_{\max}$ | **$18.0^\circ/\text{s}$** ($0.314\text{ rad/s}$, borné $[5, 25]^\circ/\text{s}$) | Écrêtage strict (`np.clip`) à $10\%$ de la vitesse max UR3e |
| **Accélération articulaire maximale** | $\ddot{q}_{\max}$ | **$35.0^\circ/\text{s}^2$** ($0.611\text{ rad/s}^2$, borné $[10, 60]^\circ/\text{s}^2$) | Rampe trapézoïdale $|\Delta \dot{q}| \le \ddot{q}_{\max} \cdot \Delta t$ supprimant les à-coups de couple |
| **Zone morte continue ($C^0$ soft-deadband)** | $\delta_{\text{db}}$ | **$\pm 3.5^\circ$** | Loi $e_{\text{eff}} = \text{sign}(e)\max(0, |e| - \delta_{\text{db}})$ évitant toute discontinuité au seuil |
| **Lissage exponentiel adaptatif (EMA)** | $\alpha_{\text{slow}} / \alpha_{\text{fast}}$ | **$0.35 / 0.85$** | Filtre le bruit haute fréquence tout en suivant les mouvements rapides sans retard |
| **Facteur d'amortissement DLS** | $\mu$ (`damping`) | **$0.045$** | Régularisation de Tikhonov de la pseudo-inverse au voisinage des singularités |
| **Chien de garde (Watchdog perte cible)** | $\tau_{\text{wd}}$ | **$0.25\text{ s}$** ($250\text{ ms}$) | Décélération contrôlée (`WATCHDOG_DECEL`) puis arrêt complet $\dot{q} = 0$ (`WATCHDOG_HOLD`) |

---

## 4. Comparatif Théorique et Chiffré : IBVS vs PBVS vs Hybride (2.5D) (Step 4)

### 4.1. Formulation Mathématique de l'Asservissement Visuel (Implémentée dans `compute_ur3e_image_jacobian`)

Soit $s = [x, y]^T = \left[\frac{u - c_x}{f_x}, \; \frac{v - c_y}{f_y}\right]^T$ le vecteur des coordonnées métriques normalisées d'un point caractéristique dans le plan image, situé à la profondeur $Z$ dans le repère caméra, et $s^* = [0, 0]^T$ la consigne de centrage optique.

1. **Matrice d'interaction optique (Jacobien d'image élémentaire $L_s \in \mathbb{R}^{2 \times 6}$) :**
   Elle relie la dérivée temporelle $\dot{s} = [\dot{x}, \dot{y}]^T$ au torseur cinématique de la caméra $\mathcal{V}_c = [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T$ exprimé dans le repère optique :

   $$\dot{s} = L_s(x, y, Z) \, \mathcal{V}_c \quad \text{avec} \quad L_s(x, y, Z) = \begin{bmatrix} -\frac{1}{Z} & 0 & \frac{x}{Z} & x y & -(1 + x^2) & y \\ 0 & -\frac{1}{Z} & \frac{y}{Z} & 1 + y^2 & -x y & -x \end{bmatrix}$$

   *(Pour une mire ArUco à 4 coins $s = [x_1, y_1, x_2, y_2, x_3, y_3, x_4, y_4]^T \in \mathbb{R}^8$, on empile les 4 matrices $L_{s_i}$ pour obtenir $L_s \in \mathbb{R}^{8 \times 6}$).*

2. **Changement de repère du torseur cinématique (Base $\to$ Caméra via Hand-Eye) :**
   En notant $R_{\text{cam}} = {}^{\text{base}}R_{\text{tool0}}(q) \cdot {}^{\text{tool0}}R_{\text{cam}}$ et $p_{\text{cam}}$ la position de l'origine optique dans `base_link`, le Jacobien géométrique complet reliant les vitesses articulaires $\dot{q} \in \mathbb{R}^6$ au mouvement dans l'image est :

   $$J_{\text{img}}(q, x, y, Z) = L_s(x, y, Z) \cdot \begin{bmatrix} R_{\text{cam}}^T & 0_{3\times 3} \\ 0_{3\times 3} & R_{\text{cam}}^T \end{bmatrix} \cdot J_{\text{cam}}^{\text{base}}(q) \in \mathbb{R}^{2 \times 6}$$

3. **Loi de commande par Pseudo-Inverse Amortie (Damped Least Squares — DLS) :**
   Pour garantir une décroissance exponentielle de l'erreur visuelle $e(t) = s(t) - s^*$ ($\dot{e} = -\lambda e$) tout en évitant l'explosion des vitesses articulaires près des singularités du bras UR3e (coude tendu ou alignement poignet) :

   $$\dot{q} = -\lambda \, J_{\text{img}}^+ \, (s - s^*) \quad \text{où} \quad J_{\text{img}}^+ = J_{\text{img}}^T \left( J_{\text{img}} J_{\text{img}}^T + \mu^2 I \right)^{-1}$$

---

### 4.2. Analyse Critique : IBVS vs PBVS vs Hybride (2.5D)

#### A. IBVS (*Image-Based Visual Servoing* — Asservissement Visuel 2D)
- **Principe :** L'erreur $e = s - s^*$ est formulée **exclusivement en pixels / coordonnées normalisées 2D** dans l'image, sans nécessiter la reconstruction 3D explicite de la pose complète à chaque pas (seule une estimation de $Z$ intervient dans $L_s$).
- **Avantages :**
  - **Maintien garanti de la cible dans le champ de vue (FOV)** de la caméra RealSense D435.
  - **Forte robustesse aux erreurs de calibration intrinsèque ($K$) et Hand-Eye ($X$)** : la convergence $s \to s^*$ dépend de la positivité de $J_{\text{img}} \hat{J}_{\text{img}}^+ > 0$, si bien que l'erreur finale en pixels s'annule même avec un biais de calibration de quelques degrés.
- **Inconvénients :**
  - La trajectoire 3D cartésienne du TCP n'est pas nécessairement rectiligne (phénomène de *camera retreat* lors de fortes rotations autour de l'axe optique $Z_c$).
  - Risque de minima locaux ou de singularités de la matrice d'interaction $L_s$.

#### B. PBVS (*Position-Based Visual Servoing* — Asservissement Visuel 3D)
- **Principe :** La pose 6D complète de l'objet ${}^{c}T_{o}$ est estimée à chaque trame (via `cv2.solvePnP` ou profondeur RGB-D), et l'erreur est formulée dans **l'espace cartésien 3D** : $e_{3D} = [\Delta t, \; \theta u]^T$.
- **Avantages :**
  - **Trajectoire 3D parfaitement rectiligne et prévisible** dans l'espace opérationnel du robot (idéal pour l'approche finale de préhension sans collision).
  - Découplage naturel entre translation et rotation 3D.
- **Inconvénients :**
  - **Aucun contrôle direct dans le plan image** : lors d'une rotation d'alignement, l'objet peut sortir du champ de vue de la caméra Eye-in-Hand, provoquant l'échec immédiat de la tâche.
  - **Très sensible aux erreurs de calibration** intrinsèque ($K$) et Hand-Eye (${}^{\text{tool0}}T_{\text{cam}}$) : tout biais de calibration se traduit directement par un offset statique final sur la prise.

#### C. Asservissement Visuel Hybride / 2.5D (*Malis, Chaumette, Boudet*)
- **Principe :** Combine le meilleur des deux mondes en découplant le vecteur d'erreur :
  - **2D dans l'image** pour contrôler la position du point central $(u, v)$ et maintenir impérativement la cible au centre du capteur optique.
  - **3D cartésien (homographie / $\theta u$)** pour contrôler l'orientation relative $R$ et la profondeur d'approche $Z$.
- **Avantages :**
  - Garantit **à la fois** que l'objet reste centré dans le champ de vue (avantage IBVS) **et** que la trajectoire 3D de l'effecteur reste saine, sans recul parasite de caméra ni minimum local (avantage PBVS).

---

### 4.3. Tableau Comparatif Chiffré : Benchmark Simulation Cinématique 100 Hz (`benchmark_step4_servo.py`)

> *Note d'honnêteté expérimentale :* Les grandeurs ci-dessous proviennent de la simulation cinématique reproductible à $100\text{ Hz}$ (`ros2_ws/src/servoing/servoing/benchmark_step4_servo.py`, figure `reports/step 4/images/step4_servo_convergence.png`, $\Delta t = 0.01\text{ s}$, seuil d'arrêt $2.0\text{ px}$). Les essais correspondants sur le robot UR3e réel restent à enregistrer en salle de TP.

| Métrique / Critère d'Évaluation | IBVS (4 coins $L_s \in \mathbb{R}^{8\times 6}$) | PBVS (Pose 3D + Régul. Attitude) | Hybride 2.5D (Centrage 2D + $Z$ + Attitude) |
| :--- | :---: | :---: | :---: |
| **Espace de définition de l'erreur $e$** | Plan image 2D (4 coins) | Espace cartésien 3D $(X, Y, Z, R_x, R_y, \text{yaw})$ | Mixte : 2D $(u, v) + \Delta Z + (R_x, R_y, \text{yaw})$ |
| **Convergence (`benchmark_step4_servo.py`)** | **Oui** ($452$ pas / **$4.51\text{ s}$**) | **Oui** ($450$ pas / **$4.49\text{ s}$**) | **Oui** ($442$ pas / **$4.41\text{ s}$**) |
| **Erreur finale de centrage image** | **$1.591\text{ px}$** | **$1.988\text{ px}$** | **$1.985\text{ px}$** |
| **Erreur finale en profondeur $\Delta Z$** | **$+0.80\text{ mm}$** | $+1.07\text{ mm}$ | $+0.90\text{ mm}$ |
| **Erreur finale de lacet (yaw)** | **$-0.25^\circ$** | $-0.29^\circ$ | $-0.31^\circ$ |
| **Erreur résiduelle d'inclinaison verticale** | $1.23^\circ$ | $0.70^\circ$ | **$0.64^\circ$** |
| **Ratio de rectitude 3D ($L_{\text{traj}} / \|\Delta p\|$)** | **$1.025$** | $1.040$ | $1.069$ |
| **Mesures sur UR3e réel** | *[À enregistrer via `ServoBenchmarkLogger`]* | *[À enregistrer via `ServoBenchmarkLogger`]* | *[À enregistrer via `ServoBenchmarkLogger`]* |

---

## 5. Journal de Migration : Ubuntu 22.04 LTS (ROS 2 Humble) $\rightarrow$ Ubuntu 24.04 LTS (ROS 2 Jazzy)

L'ensemble des scripts et codes du projet a été mis à jour et vérifié pour fonctionner nativement sous **Ubuntu 24.04.5 LTS (Noble)** et **ROS 2 Jazzy Jalisco** (Python 3.12) :

1. **Correction d'un crash critique SIGSEGV (Code 139) d'OpenCV 4.6 sous Ubuntu 24.04 (`ur3e_vision_pipeline.py` & `ROS 2 modular nodes (`servoing`, `perception`)`) :**
   - Sous Ubuntu 24.04, le paquet système `python3-opencv` utilisé par `cv_bridge` de ROS 2 Jazzy est compilé en version **4.6.0** pour Python 3.12 (`cv2.cpython-312-x86_64-linux-gnu.so`).
   - Dans OpenCV 4.6.0, l'appel direct `cv2.aruco.DetectorParameters()` retourne un pointeur C++ non alloué qui provoque une **erreur de segmentation (SIGSEGV)** dès l'accès à `cornerRefinementMethod`, et les méthodes `ArucoDetector` / `generateImageMarker` n'existent pas (introduites dans OpenCV 4.7).
   - **Correctif implémenté :** Ajout d'une couche de compatibilité transparente `create_aruco_detector_parameters()` (utilisant `DetectorParameters_create()` sous OpenCV 4.6 et `DetectorParameters()` sous OpenCV $\ge 4.7$) ainsi que des adaptateurs automatiques pour `ArucoDetector` et `generateImageMarker` (`drawMarker`). **Les 74 tests unitaires (`ros2_ws/src/servoing/test/test_ur3e_vision.py`) passent à 100%.**
2. **Mise à jour des lanceurs Shell et IHM vers `/opt/ros/jazzy/setup.bash` :**
   - [`ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py`](../ros2_ws/src/ur3e_bringup/launch/cellule_ur3e.launch.py), [`config/commandes_calibration`](../ros2_ws/src/ur3e_bringup/config/commandes_calibration) détectent et sourcent désormais `/opt/ros/jazzy/setup.bash` en priorité.
   - Correction dans [`ros2_ws/src/perception/perception/ur3e_vision_pipeline.py`](../ros2_ws/src/perception/perception/ur3e_vision_pipeline.py) (bouton *Start ROS 2 Driver*) où `source /opt/ros/humble/setup.bash && ros2 launch ...` bloquait le lancement de la caméra RealSense sous Jazzy.
   - Mise à jour du mode simulation sans matériel dans `ros2 launch ur3e_bringup cellule_ur3e.launch.py` : remplacement de `ur_bringup ... use_fake_hardware:=true` (supprimé dans Jazzy) par `ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur3e use_mock_hardware:=true`.
3. **Migration des packages de simulation Gazebo vers Gazebo Harmonic (`ros_gz` / `gz_ros2_control`) & Xacro autonomes :**
   - Dans [`ros2_ws/src/ur_sim/launch/`](ros2_ws/src/ur_sim/launch/) : migration du pont d'horloge `ros_gz_bridge` de `ignition.msgs.Clock` vers `gz.msgs.Clock`.
   - Dans [`ros2_ws/src/ur_sim/urdf/`](ros2_ws/src/ur_sim/urdf/), [`ros2_ws/src/ur_moveit/config/ur.urdf.xacro`](ros2_ws/src/ur_moveit/config/ur.urdf.xacro) et [`ros2_ws/src/Universal_Robots_ROS2_Description/urdf/`](ros2_ws/src/Universal_Robots_ROS2_Description/urdf/) : migration des plugins matériels `ign_ros2_control/IgnitionSystem` et `libign_ros2_control-system.so` vers `gz_ros2_control/GazeboSimSystem` et `gz_ros2_control-system` (`gz_ros2_control::GazeboSimROS2ControlPlugin`), et utilisation de `$(dirname)` pour que les 6 fichiers `.xacro` du dépôt se compilent directement sous ROS 2 Jazzy et passent `check_urdf`.
4. **Résolution `pymoveit2` et noeuds Pick-and-Place (`ur3e_cartesian_moveit.py`, `ros2_ws/src/ur_sim/scripts/*.py`, `grasp_detector.py`) :**
   - Résolution des chemins vers `ros2_ws/src/pymoveit2` et éviction des *namespace packages* implicites Python 3.12 pour garantir `PYMOVEIT2_AVAILABLE = True` aussi bien depuis `ros2_ws/src/` que depuis `ros2_ws/src/ur_sim/scripts/`.
   - Mise à jour de [`ros2_ws/src/ur_sim/scripts/grasp_detector.py`](ros2_ws/src/ur_sim/scripts/grasp_detector.py) pour déclarer les paramètres ROS 2 (`model_path`, `target_class`, `conf_threshold`) et publier les coordonnées 3D sur `/shoe_detector/grasp_point_base` consommées par [`ros2_ws/src/ur_sim/scripts/pick_and_place_grasp.py`](ros2_ws/src/ur_sim/scripts/pick_and_place_grasp.py).
