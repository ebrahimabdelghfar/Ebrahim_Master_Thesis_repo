green= \033[0;32m
red= \033[0;31m
yellow= \033[0;33m
nc= \033[0m
reset= \033[0m
# Usage: make [command]
SHELL:=/bin/bash
WORKSPACE=$(shell pwd)
RACELINE_CSV?=$(WORKSPACE)/traj_race_cl.csv
WAYPOINT_TOPIC?=/raceline_waypoints
FRAME_ID?=map
PUBLISH_INITIAL_POSE?=true
# traj_race_cl.csv is raw global_racetrajectory_optimization output: its psi_rad
# column is zero along +y, while the whole stack assumes the ROS convention
# psi = atan2(dy, dx), zero along +x. Without this +pi/2 the manager's
# heading_error sits pinned at ~1.571 rad and the theta_max arming gate never
# passes, so MPC is never handed the identified tire params.
# Set PSI_OFFSET_RAD=0 when pointing RACELINE_CSV at an f1tenth_racetracks/* CSV,
# which is already in the ROS convention.
PSI_OFFSET_RAD?=1.5707963268
ENV_NAME?=identification_env
# The installed node entrypoints carry a /usr/bin/python3 shebang, which has no
# torch/pyro. identification method "bayesian_svi" needs both, so append the
# conda env's site-packages instead of rebuilding under conda python. Appended
# (not prepended) so the ROS overlay paths keep priority.
ENV_SITE_PACKAGES?=$(HOME)/anaconda3/envs/$(ENV_NAME)/lib/python3.10/site-packages
# sim_manager_msgs/TireForces (/sim/feedback/tire_forces) lives in the CARLA
# bridge workspace and must be sourced AFTER this workspace's overlay.
CARLA_BRIDGE_SETUP?=/home/ebrahim/Carla_ASU_Bridge/install/ros_apps/setup.bash
setup_conda_env:
	@echo -e "${green}Setting up conda environment: $(ENV_NAME)${reset}"
	@conda env create -f environment.yml -n $(ENV_NAME) || conda env update -f environment.yml -n $(ENV_NAME)
activate_conda_env:
	@echo -e "${yellow}conda can't activate parent shell from make. Run:${reset}"
	@echo -e "${green}conda activate $(ENV_NAME)${reset}"
build_docker:
	@docker build -t eth_sys:ros2 -f ./docker/dockerfile .
up_container:
	@docker compose -f ./docker/docker_compose.yml up -d
down_container:
	docker compose -f ./docker/docker_compose.yml down
exec_container:
	@docker compose -f ./docker/docker_compose.yml exec ros2_eth /bin/bash
launch_f1_simulator:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	ros2 launch f1tenth_simulator simulator.launch.py
launch_raceline_publisher:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	ros2 launch raceline_publisher raceline_publisher.launch.py \
	raceline_csv:=$(RACELINE_CSV) \
	waypoint_topic:=$(WAYPOINT_TOPIC) \
	frame_id:=$(FRAME_ID) \
	publish_initial_pose:=$(PUBLISH_INITIAL_POSE) \
	psi_offset_rad:=$(PSI_OFFSET_RAD)
launch_on_track_sys_id:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	ros2 launch on_track_sys_id sys_id.launch.py
launch_on_track_sys_id_with_graph:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	source $(CARLA_BRIDGE_SETUP) && \
	ros2 launch on_track_sys_id sys_id.launch.py  \
	enable_tire_force_benchmark:=true \
	benchmark_update_params_enable:=true \
	tire_force_benchmark_plot_output_dir:=/home/ebrahim/Ebrahim_Master_Thesis_repo/graphs/identification/identification_with_friction_warm_start_base_line
launch_adaptive_control:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	ros2 launch adaptive_controller_manager adaptive_stack.launch.py
launch_adaptive_control_with_graph:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	ros2 launch adaptive_controller_manager adaptive_stack.launch.py  \
	enable_controller_benchmark:=true \
	controller_benchmark_plot_output_dir:=/home/ebrahim/Ebrahim_Master_Thesis_repo/graphs/control/control_with_friction_warm_start_base_line
launch_pacejka_identification:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	source $(CARLA_BRIDGE_SETUP) && \
	PYTHONPATH=$$PYTHONPATH:$(ENV_SITE_PACKAGES) \
	ros2 launch pacejka_identification pacejka_identification.launch.py
SCENARIOS?=$(WORKSPACE)/benchmark_runner/scenarios.yaml
# Sweeps every scenario in $(SCENARIOS): identification + control for N laps each,
# one output directory per scenario. The CARLA server and bridge must ALREADY be
# running (cd /home/ebrahim/Carla_ASU_Bridge && make launch_carla_sim AUTO_START=false);
# this only drives the bridge's lifecycle. Pass ONLY=<name> to run one scenario.
run_benchmark_scenarios:
	@source $(HOME)/anaconda3/etc/profile.d/conda.sh && conda activate $(ENV_NAME) && \
	source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	source $(CARLA_BRIDGE_SETUP) && \
	MPLBACKEND=Agg python3 $(WORKSPACE)/benchmark_runner/run_benchmark.py \
	--config $(SCENARIOS) $(if $(ONLY),--only $(ONLY))
# Pass ONLY="<name> <name> ..." to compare a subset instead of every scenario, and
# OUT=<dirname> to write it somewhere other than graphs/comparison.
compare_benchmark_scenarios:
	@source /opt/ros/humble/setup.bash && source ${WORKSPACE}/install/setup.bash && \
	MPLBACKEND=Agg python3 $(WORKSPACE)/benchmark_runner/compare_scenarios.py \
	--config $(SCENARIOS) $(foreach s,$(ONLY),--only $(s)) $(if $(OUT),--out $(OUT))
setup_ros2_workspace:
	@source /opt/ros/humble/setup.bash && \
	bash ${WORKSPACE}/scripts/colcon_build.sh