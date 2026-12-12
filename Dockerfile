# Degenerate-Detection (ICRA 2024, point-to-distribution degeneracy factor) - ROS 1 Noetic image.
#
# Build:   docker build --progress=plain -t osrr/jisehua__degenerate-detection:demo .
#
# Headless demo (CPU only): a synthetic VLP-16 is ray-cast in a feature-rich hall and in an
# endless corridor, published on /velodyne_points, and the upstream `align` node writes the
# degeneracy factor of every NDT registration to save_path. The demo passes if the factor's
# magnitude collapses in the corridor (degenerate) compared to the hall.
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void \
#              osrr/jisehua__degenerate-detection:demo
#          (options: append /catkin_ws/src/degeneracy_detection/docker/run_demo.sh step:=0.1 scans_per_env:=12 resolution:=1.0)
#
# Real data: any bag with a PointCloud2 topic (e.g. hdl_graph_slam's hdl_400.bag), prints a summary
# and "[bag] RESULT: PASS|FAIL"; args: <bag> [topic] [playback rate] [duration s] [NDT resolution]
#          docker run --rm -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro \
#              osrr/jisehua__degenerate-detection:demo \
#              /catkin_ws/src/degeneracy_detection/docker/run_bag.sh /data/hdl_400.bag /velodyne_points 0.5 40
#
# The upstream start.launch also opens RViz and uses a hard-coded save_path; it is not used here.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential python3-numpy ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/degeneracy_detection
WORKDIR /catkin_ws
RUN . /opt/ros/noetic/setup.sh && catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

CMD ["/catkin_ws/src/degeneracy_detection/docker/run_demo.sh"]
