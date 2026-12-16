# 가상 로봇 확인용 환경 (이 터미널에서만 적용). 실제 로봇 망과 안 섞이게 이 PC 안에서만(LOCALHOST), 도메인 97
# 사용: source ~/Desktop/프로젝트_랩퍼_파일/작업파일/R_D2/docs/2026-12-16-handover/env_virtual.sh
source /opt/ros/jazzy/setup.bash
source ~/ws_cobot_pjt/ws_dsr/install/setup.bash
source ~/Desktop/프로젝트_랩퍼_파일/작업파일/R_D2/labper/install/setup.bash
export PYTHONPATH=$PYTHONPATH:~/ws_cobot_pjt/ws_dsr/install/dsr_common2/lib/dsr_common2/imp
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=97
cd ~/Desktop/프로젝트_랩퍼_파일/작업파일/R_D2/docs/2026-12-16-handover
echo "가상 확인 환경: 도메인 $ROS_DOMAIN_ID, LOCALHOST"
