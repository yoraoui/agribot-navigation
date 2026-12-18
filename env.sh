# À lancer dans CHAQUE nouveau terminal :  source env.sh
export AGRIBOT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
source "$AGRIBOT_ROOT/hourya/bin/activate"
[ -f "$AGRIBOT_ROOT/install/setup.bash" ] && source "$AGRIBOT_ROOT/install/setup.bash"
# Réseau ROS limité à ce PC, sans mélange avec d'autres robots
export ROS_DOMAIN_ID="${AGRI_DOMAIN:-57}" ROS_LOCALHOST_ONLY=1
export GAZEBO_MASTER_URI="http://localhost:${AGRI_PORT:-11457}" GAZEBO_MODEL_DATABASE_URI=""
unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
export PYTHONWARNINGS=ignore
# Modèles déjà téléchargés : pas besoin d'Internet. Sinon, ils sont téléchargés au premier lancement.
[ -d ~/.cache/huggingface/hub/models--google--owlvit-base-patch32 ] && export HF_HUB_OFFLINE=1
true
