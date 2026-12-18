#!/usr/bin/env bash
# Installe les bibliothèques Python et compile le paquet ROS 2. À lancer une seule fois (voir README.md).
set -e
cd "$(dirname "$(readlink -f "$0")")"
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble manque : voir README.md, étape 2"; exit 1; }
[ -f /opt/ros/humble/lib/libgazebo_ros_camera.so ] && command -v gzserver >/dev/null && command -v colcon >/dev/null || { echo "Gazebo ou colcon manque : voir README.md, étape 3"; exit 1; }
if [ ! -d hourya ]; then
  python3 -m venv --system-site-packages hourya
  echo 'export PYTHONNOUSERSITE=1' >> hourya/bin/activate
  touch hourya/COLCON_IGNORE
  source hourya/bin/activate
  # Version légère (CPU) s'il n'y a pas de carte graphique NVIDIA
  R=requirements-cpu.txt; nvidia-smi >/dev/null 2>&1 && R=requirements.txt
  echo "Installation avec $R"; pip install -q -U pip; pip install -r $R
fi
source /opt/ros/humble/setup.bash; source hourya/bin/activate
python -m colcon build --base-paths src --symlink-install
echo; echo 'Terminé. Maintenant :'; echo '  source env.sh'; echo '  ros2 launch agribot_nav mission.launch.py but:="va au tracteur"'
