# Odométrie Visuelle Monoculaire sous MATLAB (Sujet 23)

Implémentation complète d'une pipeline d'**odométrie visuelle monoculaire (VO)** et d'optimisation de trajectoire sous **MATLAB**, évaluée sur le jeu de données **TUM RGB-D** (séquence principale `fr2/large_with_loop` et séquences complémentaires).

## Objectifs du projet

- Estimer la trajectoire 3D d'une caméra monoculaire en mouvement par extraction et appariement de points d'intérêt (**ORB**) et géométrie épipolaire (**matrice essentielle E**, `estrelpose` avec filtrage robuste **RANSAC**).
- Gérer les pièges inhérents à la vision monoculaire : **non-observabilité de l'échelle métrique** (fixée via la vérité terrain pour l'évaluation) et **faible mouvement de translation / rotation pure**.
- Quantifier la dérive à l'aide des métriques standards : **ATE** (*Absolute Trajectory Error*), **RPE** (*Relative Pose Error*) et **dérive relative en %** de la distance parcourue.
- **Extension (« Aller plus loin ») :** réduire la dérive cumulée par **fermeture de boucle** et optimisation globale de graphe de poses (`poseGraph3D` / `optimizePoseGraph`), et comparer quantitativement les trajectoires **avec boucle** vs **sans boucle**.

## Prérequis logiciels

- **MATLAB** (R2022b ou plus récent recommandé)
- **Computer Vision Toolbox** *(obligatoire)* : `cameraIntrinsics`, `undistortImage`, `detectORBFeatures`, `extractFeatures`, `matchFeatures`, `estrelpose`, `triangulate`, `estworldpose`, `compareTrajectories` (et `monovslam` selon version).
- **Navigation Toolbox** *(ou Robotics System Toolbox)* : `poseGraph3D`, `addRelativePose`, `optimizePoseGraph`, `rigidtform3d`, `quat2rotm`.

## Structure du dépôt

```text
Odom-trie-visuelle-monoculaire-Matlab/
├── README.md
├── .gitignore
├── docs/
├── src/
├── outputs/
└── report/