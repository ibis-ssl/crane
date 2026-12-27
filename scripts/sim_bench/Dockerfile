# 走行試験をシミュレータで行うための実行環境。ワークスペースはホストのものをマウントして使う。
FROM ghcr.io/ibis-ssl/crane:scenario-develop
RUN apt-get update && apt-get install -y --no-install-recommends \
        iproute2 procps curl python3-numpy python3-yaml \
        ros-jazzy-ros2bag ros-jazzy-rosbag2 ros-jazzy-rosbag2-py \
        ros-jazzy-rosbag2-storage-mcap ros-jazzy-rosbag2-compression-zstd \
    && rm -rf /var/lib/apt/lists/*
