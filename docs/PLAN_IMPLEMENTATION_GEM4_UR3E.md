# Plan d'Implémentation : Adaptation du Projet GEM-4 (*Gemma Embodied 4 Physical Assistance*) sur la Cellule UR3e + RealSense D435 (ROS 2 Jazzy)

> [!WARNING]
> **Environnement :** Ubuntu 24.04.5 LTS / ROS 2 Jazzy Jalisco (Python 3.12) — les scripts `.sh` et l'IHM Robot Studio sont exclus de ce dépôt GitHub.


**English version:** [`PLAN_IMPLEMENTATION_GEM4_UR3E_EN.md`](PLAN_IMPLEMENTATION_GEM4_UR3E_EN.md)  
**Référence Vidéo Cible :** [GEM-4: Gemma Embodied 4 Physical Assistance (`https://youtu.be/OhaIA3bYwmg`)](https://youtu.be/OhaIA3bYwmg)  
**Plateforme Cible :** Bras collaboratif Universal Robots UR3e + Caméra Intel RealSense D435 (Eye-in-Hand) sous Ubuntu 24.04 LTS / ROS 2 Jazzy  
**Objectif :** Remplacer le télé-pilotage par inclinaison de la main (peu utile pour l'objectif final) par un **Assistant Physique Incarné Guidé par la Vision et l'Intention (Architecture VLA / GEM-4)** tout en validant à 100 % les 5 étapes académiques exigées par `Project-3A.pdf`.

---

## 1. Analyse de la Vidéo `https://youtu.be/OhaIA3bYwmg` (GEM-4)

La vidéo présente **GEM-4 (*Gemma Embodied 4 Physical Assistance*)**, un prototype de robotique d'assistance physique incarnée (*Embodied AI*) développé lors du *Gemma 4 Good Hackathon*. Son architecture repose sur **4 piliers techniques** :

1. **Architecture VLA (*Vision-Language-Action*) Locale :**
   - L'utilisateur exprime une **intention haut niveau** (commande vocale ou textuelle, ex. : *« Donne-moi l'objet rouge »*, *« Range la pièce dans la boîte »*, *« Approche-toi de la cible #582 »*) combinée à un **geste naturel d'intention** (pointer un objet du doigt ou tendre la paume ouverte pour recevoir un objet — *Handover*).
   - Le modèle cognitif (**Gemma** en local via Ollama/Transformers, ou un parseur sémantique rapide hors-ligne en secours) fusionne la requête de l'opérateur avec la liste des objets détectés dans le champ de vue de la caméra pour sélectionner la cible et la séquence de sous-tâches.
2. **Perception Égocentrique Embarquée (Caméra Poignet Eye-in-Hand) :**
   - Exactement comme la caméra de poignet de GEM-4, votre **Intel RealSense D435 montée en Eye-in-Hand sur `tool0`** observe la scène de travail, détecte les objets (formes colorées OpenCV HSV, modèle YOLOv8 `grasp_detector`, mires ArUco) et la main de l'utilisateur (non plus comme un joystick d'inclinaison, mais comme **cible de coopération humaine** : pointage d'objet `INDEX` ou zone de remise en main propre `OPEN PALM`).
3. **Exécution Physique Hybride (Asservissement Visuel Temps Réel + Planification Cartésienne) :**
   - **Approche & Alignement en boucle fermée (IBVS / Hybride 2.5D à 100 Hz via `speedj`) :** Le bras centre automatiquement l'axe optique de sa caméra sur l'objet cible demandé ($e = s - s^* \to 0$).
   - **Action physique (MoveIt 2 Cartésien) :** Descente linéaire sécurisée (`Pre-Grasp` $\to$ `Grasp`), prise de l'objet, puis soit dépose dans une zone cible (`Place`), soit **remise directe dans la main de l'opérateur (*Assistive Handover*)**.
4. **Outils d'Apprentissage Continu (*MimicRec* & *MimicAnno*) :**
   - **MimicRec :** Enregistrement synchronisé des épisodes d'exécution ou de démonstration (flux vidéo caméra, trajectoires articulaires $q(t)$, vitesses $\dot{q}(t)$, poses TCP et états pince) pour constituer un dataset propre.
   - **MimicAnno :** Segmentation et annotation automatique d'un épisode en sous-tâches élémentaires (`IDLE`, `SEARCH`, `VISUAL_SERVO_ALIGN`, `DESCEND_GRASP`, `LIFT`, `HANDOVER_OR_PLACE`, `RETURN_HOME`) à partir des signaux cinématiques et visuels.

---

## 2. Pourquoi abandonner le « Pilotage par Inclinaison de la Main » et quelles pistes explorer ?

Vous avez tout à fait raison : piloter J2/J3 par l'inclinaison de la main a permis de **prouver expérimentalement que votre chaîne temps réel 100 Hz (`forward_velocity_controller` / `speedj` + Jacobienne d'image) fonctionne parfaitement sur le vrai UR3e**, mais ce mode « joystick gestuel » ne répond pas directement au scénario de *Pick-and-Place* autonome guidé par la vision du projet 3A.

Voici les **3 pistes concrètes** directement exploitables à partir de votre code existant pour reproduire **GEM-4** tout en cochant toutes les cases du barème `Project-3A.pdf` :

| Piste Exploratoire | Ce que l'on remplace / réutilise dans votre code | Apport pour la reproduction de GEM-4 & le barème Projet 3A |
| :--- | :--- | :--- |
| **Piste 1 : Asservissement Visuel Cible-Objet (IBVS / PBVS / Hybride 2.5D)** | On débranche l'inclinaison de la main de `UR3eHandVisualServoController` et on branche directement l'erreur $(u - c_x, v - c_y, Z, \theta)$ de **l'objet cible (ArUco #582, Forme OpenCV ou boîte YOLO)** sur le moteur Jacobien 100 Hz `speedj`. | Valide formellement le **Step 4 (IBVS vs PBVS vs Hybride en boucle fermée)** sur de vrais objets à saisir au lieu de suivre une main en l'air. |
| **Piste 2 : Désignation Multimodale VLA (Prompt / Voix / Pointage Index $\to$ Action)** | Au lieu d'incliner la main pour bouger les axes, l'utilisateur :<ul><li>soit tape/dicte une commande (*« Prends le cube rouge et donne-le moi »* via Gemma local ou sélecteur d'intention),</li><li>soit **pointe du doigt (`POINTING Index`)** un objet sur la table : l'intersection de la demi-droite 3D Poignet $\to$ Index (`landmarks[5]->landmarks[8]`) avec le plan de la table désigne l'objet à saisir !</li></ul> | Reproduit fidèlement l'**interaction Humain-Robot incarnée de GEM-4** (Step 5 — Scénario d'assistance physique médicale / industrielle / service). |
| **Piste 3 : Remise Assistée à l'Opérateur (*Assistive Handover*) + *MimicRec/Anno*** | Une fois l'objet saisi sur la table, si l'opérateur présente sa paume ouverte (`STOP / Open Palm`), le robot utilise la position 3D métrique de la paume dans `base_link` comme **point de dépose sécurisé (*Handover*)** et journalise toute la séquence avec un enregistreur inspiré de **MimicRec / MimicAnno**. | Crée une **démonstration finale spectaculaire de 5 minutes** le 09/02/2027 et génère automatiquement toutes les courbes et métriques pour les rapports LaTeX Steps 3, 4 et 5. |

---

## 3. Plan d'Implémentation Modulaire (en 4 Phases Validables)

```text
┌───────────────────────────────────────────────────────────────────────────────────┐
│  ENTRÉE UTILISATEUR (Intention GEM-4)                                             │
│  • Commande Naturelle (Gemma / Texte / Bouton : "Prends le carré jaune")          │
│  • OU Désignation Gestuelle (Pointage de l'index vers un objet sur la table)      │
└─────────────────────────────────────────┬─────────────────────────────────────────┘
                                          ▼
┌───────────────────────────────────────────────────────────────────────────────────┐
│  MODULE 1 : PERCEPTION & GROUNDING SÉMANTIQUE (ur3e_vision_pipeline.py)           │
│  • Détection multi-modale : OpenCV HSV + YOLOv8 + ArUco #582 (solvePnP IPPE)      │
│  • Association Intention <-> Objet (sélection de la cible active TargetObject)    │
│  • Détection Zone de Handover (Paume ouverte 3D) ou Zone de Dépose (ArUco/Bac)    │
└─────────────────────────────────────────┬─────────────────────────────────────────┘
                                          ▼
┌───────────────────────────────────────────────────────────────────────────────────┐
│  MODULE 2 : ASSERVISSEMENT VISUEL D'OBJET 100 Hz (IBVS / PBVS / HYBRIDE 2.5D)     │
│  • Remplacement du contrôle par inclinaison de main par UR3eObjectVisualServo     │
│  • Centrage optique caméra Eye-in-Hand au-dessus de la cible (e_uv < 1.5 px)      │
│  • Alignement angulaire du poignet J6 (wrist_3) sur l'orientation θ de l'objet    │
└─────────────────────────────────────────┬─────────────────────────────────────────┘
                                          ▼
┌───────────────────────────────────────────────────────────────────────────────────┐
│  MODULE 3 : EXÉCUTION D'ASSISTANCE PHYSIQUE (FSM MoveIt 2 + Préhenseur)           │
│  1. OBSERVE  -> 2. VISUAL_SERVO_ALIGN (100 Hz speedj) -> 3. PRE_GRASP & DESCEND   │
│  4. GRASP    -> 5. LIFT -> 6. PLACE_BIN ou ASSISTIVE_HANDOVER (vers main humaine) │
└─────────────────────────────────────────┬─────────────────────────────────────────┘
                                          ▼
┌───────────────────────────────────────────────────────────────────────────────────┐
│  MODULE 4 : TÉLÉMÉTRIE & CONTINUOUS LEARNING (MimicRec & MimicAnno pour UR3e)     │
│  • Enregistrement synchrone (Images + Angles q + Vitesse dq + Erreur e_px + Pose) │
│  • Annotation automatique des sous-tâches & export CSV/JSON/Plots pour le rapport │
└───────────────────────────────────────────────────────────────────────────────────┘
```

### Détail des Fichiers à Créer / Mettre à Jour après votre Validation :

#### Phase 1 — Remplacement du Servoing Main par le Contrôleur d'Asservissement sur Objet (`IBVS` / `PBVS` / `Hybride 2.5D`)
- **Fichier :** `ros2_ws/src/servoing/servoing/ur3e_object_servo_controller.py` (et intégration dans `ROS 2 modular nodes (`servoing`, `perception`)`)
- **Action :**
  - Conserver la boucle haute fréquence 100 Hz (`forward_velocity_controller` / `speedj`), les sécurités ($\dot{q}_{\max} = 18^\circ/\text{s}$, $\ddot{q}_{\max} = 35^\circ/\text{s}^2$, butées, watchdog), et la Jacobienne $J_{\text{img}}$.
  - Remplacer l'entrée « inclinaison de la main » par un sélecteur de cible visuelle :
    1. **Cible Mire ArUco** (ex. `#582` ou marqueur collé sur un objet/boîte)
    2. **Cible Objet Géométrique / Couleur OpenCV** (ex. `Cercle Bleu`, `Carré Jaune`, `Triangle Rouge`, `Rectangle Vert`)
    3. **Cible Deep Learning YOLO** (`grasp_detector`)
  - Permettre de basculer en un clic entre les **3 lois exigées au Step 4** :
    - `Mode IBVS` (erreur 2D $(u - c_x, v - c_y)$ dans l'image + alignement J6 sur l'angle $\theta$ de l'objet),
    - `Mode PBVS` (erreur 3D cartésienne dans le repère caméra/base issue de `solvePnP`),
    - `Mode Hybride 2.5D` (centrage 2D image + régulation 3D de profondeur et d'orientation).

#### Phase 2 — Agent d'Intention GEM-4 (Langage Naturel + Pointage 3D + Handover)
- **Fichier :** `ros2_ws/src/servoing/servoing/ur3e_gem4_assistant.py`
- **Action :**
  - **Mode Commande Naturelle (VLA) :** Barre de requête dans l'interface (et support LLM local Ollama `gemma2:2b` / `gemma3` si installé, avec fallback déterministe instantané sans GPU) traduisant une instruction en français ou anglais (*« Donne-moi le cercle bleu »*, *« Range le carré jaune sur le marqueur 582 »*) en plan d'action structuré : `{"action": "handover", "target_shape": "Circle", "target_color": "Blue"}`.
  - **Mode Pointage Humain (`Index Pointing`) :** Quand l'opérateur pointe un objet du doigt devant la caméra, le système calcule le vecteur directeur de l'index et sélectionne automatiquement l'objet posé sur la table le plus proche de la ligne de visée.
  - **Mode Remise à la Main (`Assistive Handover`) :** Après la saisie de l'objet, le robot se place en posture d'attente sécurisée et, lorsque l'opérateur présente sa paume ouverte (`STOP / Open Palm`), s'approche doucement à hauteur de sécurité de la paume et ouvre le préhenseur.

#### Phase 3 — Enregistreur `MimicRec` & Annotateur `MimicAnno` intégrés
- **Fichier :** `ros2_ws/src/servoing/servoing/benchmark_step4_servo.py` (CSV logger)
- **Action :**
  - Enregistre automatiquement chaque exécution (en mode IBVS, PBVS ou Hybride) dans un dossier horodaté `episodes/episode_YYYYMMDD_HHMMSS/` :
    - Courbes temporelles CSV/JSON : erreur visuelle en pixels $\|e_{uv}(t)\|$, erreur 3D $\|e_{XYZ}(t)\|$, vitesses articulaires $\dot{q}(t)$, pose TCP.
    - **MimicAnno :** Découpage automatique de l'épisode en sous-tâches horodatées (`SEARCH`, `SERVO_ALIGN`, `PRE_GRASP`, `GRASP`, `HANDOVER`) et génération automatique des graphiques comparatifs (PNG/PDF) prêts à être insérés dans vos rapports LaTeX !

#### Phase 4 — Nouvel Onglet « 🤖 GEM-4 Embodied Assistant » dans `ROS 2 modular nodes (`servoing`, `perception`)`
- Remplace le panneau de pilotage par inclinaison de la main par un tableau de bord clair :
  - Sélecteur de mission : **Pick-and-Place Autonome** vs **Assistance Physique (Handover)** vs **Benchmark IBVS / PBVS / Hybride**.
  - Barre de commande naturelle GEM-4 + sélection rapide de l'objet cible détecté en direct.
  - Bouton **Record Episode (MimicRec)** & **Export Benchmark Plots (MimicAnno)**.

---

## 4. Validation Attendue avant Codage

Dites-moi si ce plan d'implémentation vous convient (ou si vous souhaitez ajuster l'une des 4 phases, par exemple prioriser d'abord la Phase 1 + Phase 2 en simulation ou sur le robot réel), et **dès votre validation, on code l'ensemble !**
