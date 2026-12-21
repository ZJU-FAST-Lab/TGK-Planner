# TGK-Planner (Ye, Zhou, Pan, Gao, "TGK-Planner: An Efficient Topology Guided Kinodynamic Planner for
# Autonomous Quadrotors", RA-L 2021) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless (no RViz).
#
# Build:   docker build -t osrr/zju-fast-lab__tgk-planner:demo .
#
# Demo:    starts the bundled UAV simulator (random-forest map, SO(3) quadrotor model and controller) and the
#          planner (state_machine_node + traj_server_node) with the upstream planning.launch parameters, then
#          docker/goal_benchmark.py sends N random goals 10-15 m away from the hovering drone (Table I setting:
#          150 obstacles in a 40 x 40 m map, velocity/acceleration limits 5 m/s and 6 m/s^2), lets the drone fly
#          to each goal, and reads the planner's own "[KRRT]: [front-end first path]" statistics from /rosout.
#          It prints front-end success rate, computing time, segment number, control cost (acceleration
#          integral), duration and length of the first trajectory, next to the paper's Table I,
#          and ends with "[demo] RESULT: PASS|FAIL".
#          docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/zju-fast-lab__tgk-planner:demo
#          docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <out>:/out -e TGK_OUT=/out \
#              osrr/zju-fast-lab__tgk-planner:demo
#          env: N_GOALS (default 30), OBS_NUM (cylinders, default 150), CIRCLE_NUM (rings, default 0),
#               VEL_LIMIT (5.0), ACC_LIMIT (6.0), REPLAN_TIME (front-end time budget in s, upstream 0.02),
#               SEED (goal sampling seed, default 1), TGK_OUT (results dir, default a fresh temporary dir),
#               (ROS 1 ignores ROS_DOMAIN_ID; each container runs its own roscore on its own network).
#
# Notes:   the upstream rviz.launch starts RViz; docker/tgk_headless.launch has the same simulator and planner
#          nodes and parameters without RViz and without the (unused with the global map) depth renderer.
#          Packages not needed by the simulation are ignored inside the image only (CATKIN_IGNORE):
#          cascade_control (needs the DJI SDK), rviz_plugins (needs RViz), waypoint_generator (-march=native),
#          and the duplicate quadrotor_msgs copy under Utils/multi_map_server. The CMakeLists hard-code
#          -std=c++11, which PCL 1.10 (Noetic) rejects; the image's copy is switched to -std=c++14,
#          and so3_control's PLUGINLIB_DECLARE_CLASS (removed in Noetic) becomes PLUGINLIB_EXPORT_CLASS.
#          TrajOptimizer::n_ (number of fixed waypoints; fixed_pos_ is never filled) is never initialised, so
#          tryQPCloseForm() sized its matrices with garbage and the planner aborted on an Eigen assertion after the
#          first plan; the image's copy initialises it to 0.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403 Forbidden: switch to packages.ros.org with the
# current ROS signing key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        libarmadillo-dev ros-noetic-nodelet ros-noetic-tf ros-noetic-laser-geometry python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/TGK-Planner
RUN cd /catkin_ws/src/TGK-Planner \
    && touch uav_simulator/cascade_control/CATKIN_IGNORE \
             uav_simulator/Utils/rviz_plugins/CATKIN_IGNORE \
             uav_simulator/Utils/waypoint_generator/CATKIN_IGNORE \
             uav_simulator/Utils/multi_map_server/quadrotor_msgs/CATKIN_IGNORE \
    && grep -rl -e '-std=c++11' -e '-std=c++0x' --include=CMakeLists.txt . \
       | xargs sed -i -e 's/-std=c++11/-std=c++14/g' -e 's/-std=c++0x/-std=c++14/g' \
    && sed -i -e '/^PLUGINLIB_DECLARE_CLASS/{N;s/.*/PLUGINLIB_EXPORT_CLASS(SO3ControlNodelet, nodelet::Nodelet);/}' \
       uav_simulator/so3_control/src/so3_control_nodelet.cpp \
    && sed -i 's|^  int n_; //fixed_pos number|  int n_ = 0; //fixed_pos number|' planning/poly_opt/include/poly_opt/traj_optimizer.h \
    && grep -q 'int n_ = 0;' planning/poly_opt/include/poly_opt/traj_optimizer.h \
    && chmod +x docker/*.py docker/*.sh \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

RUN useradd -m -u 1000 tgk
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER tgk
CMD ["/catkin_ws/src/TGK-Planner/docker/run_demo.sh"]
