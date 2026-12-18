# 🍎 AgriBot : un robot qui va vers une image, un objet ou une phrase

Simulation **Gazebo + ROS 2 Humble** sur **Ubuntu 22.04**. On dit au robot « va au tracteur » : il reconnaît où il est,
trouve le tracteur sur sa carte et y va. **Aucun modèle n'est entraîné ici** : on utilise et on compare des modèles existants
(DINOv2, CLIP, OWL-ViT). **Pas besoin de carte graphique.**

| Le verger simulé | Le robot |
|---|---|
| ![Verger](docs/images/site.jpg) | ![Robot](docs/images/robot.jpg) |

| Photo prise à l'arrivée au tracteur | Carte construite par le robot (noir = obstacle, orange = photos) |
|---|---|
| ![Arrivée](docs/images/arrivee.png) | ![Carte](docs/images/carte.png) |

**Sommaire :** [1. Machine virtuelle](#1-machine-virtuelle-ubuntu-2204) · [2. ROS 2](#2-installer-ros-2-humble) ·
[3. Gazebo](#3-installer-gazebo-et-les-outils) · [4. Projet](#4-installer-le-projet) · [5. Lancer](#5-lancer) ·
[6. Problèmes](#6-problèmes-fréquents) · [7. Fonctionnement](#7-comment-ça-marche) · [8. Résultats](#8-résultats) ·
[9. Dix articles à lire](#9-dix-articles-à-lire)

---

## 1. Machine virtuelle Ubuntu 22.04

> ⚠️ Prenez bien **Ubuntu 22.04**. ROS 2 Humble n'a pas de paquets pour Ubuntu 25. Si Ubuntu 22.04 est déjà installé, passez à l'étape 2.

1. Installez [VirtualBox](https://www.virtualbox.org/wiki/Downloads).
2. Téléchargez l'image **Desktop** d'Ubuntu 22.04 : <https://releases.ubuntu.com/22.04/>.
3. Créez une machine (*Nouvelle*) avec ces réglages :

| Réglage | Valeur conseillée |
|---|---|
| Mémoire | 8 Go |
| Processeurs | 4 |
| Disque | 40 Go |
| Affichage | 128 Mo de mémoire vidéo |

4. Démarrez-la, installez Ubuntu, redémarrez, puis ouvrez un terminal (`Ctrl+Alt+T`).

## 2. Installer ROS 2 Humble

Copiez ces blocs un par un dans le terminal ([guide officiel](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)).

```bash
sudo apt update && sudo apt install -y software-properties-common curl git
sudo add-apt-repository -y universe
```

```bash
export V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | cut -d'"' -f4)
curl -L -o /tmp/ros2.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.jammy_all.deb"
sudo dpkg -i /tmp/ros2.deb
```

```bash
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-humble-desktop
```

Vérification (doit afficher `Publishing: 'Hello World: 1'` ; arrêtez avec `Ctrl+C`) :

```bash
source /opt/ros/humble/setup.bash
ros2 run demo_nodes_cpp talker
```

## 3. Installer Gazebo et les outils

```bash
sudo apt install -y ros-humble-gazebo-ros-pkgs python3-colcon-common-extensions python3-venv python3-pip
```

## 4. Installer le projet

Le dépôt est privé : le propriétaire doit d'abord vous inviter (*Settings > Collaborators*).

```bash
cd ~
git clone https://github.com/yoraoui/agribot-navigation.git
cd agribot-navigation
./installer.sh
```

Le script crée l'environnement Python `hourya`, installe les bibliothèques (version CPU s'il n'y a pas de carte NVIDIA)
et compile le paquet ROS 2 `agribot_nav`.

## 5. Lancer

**Dans chaque nouveau terminal**, commencez par :

```bash
cd ~/agribot-navigation && source env.sh
```

### Le plus simple : une seule commande

```bash
ros2 launch agribot_nav mission.launch.py but:="va au tracteur"
```

Gazebo s'ouvre, le robot fait sa mission, puis tout se ferme. La photo d'arrivée est dans `results/arrivee.png`.
Au tout premier lancement, un modèle est téléchargé (environ 85 Mo).

### En deux terminaux

Terminal 1, la simulation (elle reste ouverte) :

```bash
ros2 launch agribot_nav simulation.launch.py
```

Terminal 2, autant de missions que l'on veut, à la suite :

```bash
ros2 run agribot_nav aller "va au tracteur"
ros2 run agribot_nav aller "va au pommier près de la citerne"
ros2 run agribot_nav aller "banc"
ros2 run agribot_nav aller docs/images/photo_objectif.png     # objectif = une photo
```

Objets du site simple : `tracteur`, `citerne`, `banc`, `cone`, `pommier`.

### Les autres commandes

| Commande | Effet |
|---|---|
| `ros2 run agribot_nav carte` | refait la carte (après avoir modifié le site ; télécharge CLIP et OWL-ViT, environ 1,2 Go) |
| `ros2 run agribot_nav evaluer objets` | mesure les réussites (`objets`, `textes`, `images`, `navigation`, `lieux`) |
| `ros2 run agribot_nav figures` | résume les mesures dans `results/resume.png` |

| Option de `ros2 launch` | Valeurs |
|---|---|
| `lumiere:=` | `jour`, `soir`, `brume` |
| `gui:=` | `true`, `false` (sans fenêtre, plus rapide) |
| `vitesse:=` | `1` (temps réel), `3` (3 fois plus vite si le PC suit) |
| `site:=` | `simple`, `complet` (bâtiment et 20 pommiers ; il faut d'abord lancer `carte`) |

### Observer ROS 2 pendant la simulation

```bash
ros2 topic list                       # tous les messages disponibles
ros2 topic echo /odom --once          # position du robot
ros2 topic hz /camera/image_raw       # images par seconde
ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"   # faire avancer le robot (Ctrl+C pour arrêter d'envoyer)
```

Après avoir déplacé le robot à la main, relancez la simulation avant une nouvelle mission : sinon il croit être encore à son ancienne place.

## 6. Problèmes fréquents

| Message ou symptôme | Solution |
|---|---|
| `Unable to locate package ros-humble-desktop` | Mauvaise version d'Ubuntu (vérifiez avec `lsb_release -a`) ou étape 2 incomplète |
| `Package 'agribot_nav' not found` | `source env.sh` oublié dans ce terminal |
| `Gazebo ne répond pas` | La simulation n'est pas lancée, ou encore en démarrage : attendez 10 s et recommencez |
| Fenêtre Gazebo noire ou qui plante dans la machine virtuelle | Avant de lancer : `export LIBGL_ALWAYS_SOFTWARE=1` |
| Très lent | `gui:=false`, plus de processeurs pour la machine virtuelle |
| Gazebo resté ouvert après un plantage | `killall gzserver gzclient` |

## 7. Comment ça marche

```mermaid
flowchart LR
  A[Image de la caméra] --> B[DINOv2 + VLAD<br/>à quel lieu ça ressemble ?]
  B --> C[Position précise<br/>points communs + profondeur]
  D[Objectif : phrase ou objet] --> E[Catalogue d'objets<br/>CLIP + OWL-ViT]
  F[Objectif : photo] --> B
  C --> G[Plus court chemin]
  E --> G
  G --> H[Roues /cmd_vel]
```

1. **Carte** : le robot fait une visite guidée et garde des photos avec leur position. Elle est déjà fournie pour le site simple.
2. **Reconnaître le lieu** : DINOv2 transforme une photo en une liste de nombres (*descripteur*).
   Deux photos du même endroit ont des listes proches. C'est la méthode d'AnyLoc (article 4).
3. **Position précise** : on retrouve les mêmes points dans les deux photos, puis on vérifie avec la profondeur.
4. **Objectif** : un mot est cherché dans le catalogue d'objets ; une photo est comparée aux lieux connus.
5. **Trajet** : plus court chemin loin des obstacles, correction de la position tous les 2 m, arrêt d'urgence par ultrason.

| Fichier de `src/agribot_nav/` | Rôle |
|---|---|
| `launch/simulation.launch.py`, `launch/mission.launch.py` | lancement avec `ros2 launch` |
| `agribot_nav/monde.py` | verger, objets et robot |
| `agribot_nav/robot.py` | messages ROS 2 : caméra, odométrie, ultrason, vitesse |
| `agribot_nav/vision.py` | DINOv2, CLIP, OWL-ViT, calcul de position |
| `agribot_nav/carte.py` | construction de la carte |
| `agribot_nav/naviguer.py` | localisation, objectif, chemin, conduite |
| `agribot_nav/evaluer.py`, `figures.py` | mesures et figure |

## 8. Résultats

![Résultats](docs/images/resume.png)

*Rappel@1 : la photo de la carte jugée la plus ressemblante est-elle la bonne ? (30 essais par éclairage.)*

- **Objets : 4/4. Phrases : 2/3** (l'échec s'arrête à 1,61 m pour une limite de 1,60 m). **Photos : 6/12.**
- DINOv2 + VLAD est le meilleur sous les trois éclairages. Le soir et la brume font baisser tous les modèles.
- Les photos échouent souvent parce que **les rangées d'arbres se ressemblent** : une vraie question de recherche.

**Limites.** Peu d'essais, objets simples, un seul verger simulé : cela ne prouve rien sur un vrai verger. La carte utilise la position
exacte du simulateur (comme un GPS RTK) : pas encore de SLAM ni de fermeture de boucle. Le robot part d'une position connue ;
`DEPART=inconnu` active un test plus difficile, nettement moins réussi. Le français passe par un petit dictionnaire (`MOTS` dans `naviguer.py`).

**Lien avec le PFE.** Repris : deux roues motrices, ultrason, verger de pommiers. Modifié : robot agrandi (50 × 36 cm) et caméra RGB-D.
Non repris : diagnostic des maladies, capteurs d'humidité et de température, plateforme web.

### Exercices pour débuter

1. Ajouter un mot au dictionnaire `MOTS`, puis tester la phrase.
2. Déplacer un objet (`OBJETS` dans `monde.py`), refaire la carte, relancer une mission.
3. Lancer `evaluer lieux` pour `jour`, `soir` et `brume`, et expliquer les différences.
4. Prendre une mission ratée et dire quelle étape a échoué : localisation, objet ou trajet.

## 9. Dix articles à lire

Dans cet ordre. Pour chacun, une fiche d'une page : *problème, idée, données, résultat, limite*. Les formules peuvent être sautées à la première lecture.

| # | Article | Pourquoi le lire | Dans le projet |
|---|---|---|---|
| 1 | [Visual Place Recognition: A Tutorial](https://arxiv.org/abs/2303.03281) | Le meilleur point de départ, avec du code Python | `evaluer lieux` |
| 2 | [Where Is Your Place, Visual Place Recognition?](https://arxiv.org/abs/2103.06443) | Définit ce qu'est un « lieu » et les difficultés | vocabulaire |
| 3 | [DINOv2](https://arxiv.org/abs/2304.07193) | Le modèle visuel utilisé ici (sauter l'entraînement) | `vision.py` |
| 4 | [AnyLoc](https://arxiv.org/abs/2308.00688) | Reconnaître un lieu sans entraînement spécifique | fonction `vlad` |
| 5 | [MegaLoc](https://arxiv.org/abs/2502.17237) | Un modèle récent à comparer aux nôtres | à ajouter |
| 6 | [RTAB-Map](https://arxiv.org/abs/2403.06341) | SLAM et fermeture de boucle open source | prochaine étape |
| 7 | [LM-Nav](https://arxiv.org/abs/2207.04429) | Suivre une phrase avec trois modèles pré-entraînés | idée générale |
| 8 | [VLMaps](https://arxiv.org/abs/2210.05714) | Chercher un objet dans une carte avec des mots | catalogue d'objets |
| 9 | [GOAT: GO to Any Thing](https://arxiv.org/abs/2311.06430) | Image, objet et phrase dans un seul système | le plus proche du sujet |
| 10 | [AgriVLN](https://arxiv.org/abs/2508.07406) | Navigation par le langage dans des fermes | application agricole |

**Premier mois :** articles 1 à 4, puis relire la partie 7 de cette page.
