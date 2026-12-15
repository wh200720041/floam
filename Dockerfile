# F-LOAM (Wang et al., "F-LOAM: Fast LiDAR Odometry and Mapping", IROS 2021) on ROS 1 Noetic, CPU only.
#
# Build:   docker build -t floam .
#
# Demo (headless): fetches KITTI odometry seq 04 (Velodyne scans only, ~0.5 GB, extracted with HTTP range
# requests from the public KITTI raw-data mirror) into /data, runs F-LOAM on every scan and evaluates the
# trajectory with the KITTI odometry metric; ends with "[demo] RESULT: PASS|FAIL".
#          docker run --rm -v "$PWD/kitti:/data" floam
#          docker run --rm -v "$PWD/kitti:/data" -e SEQ=05 -e MAX_FRAMES=600 floam   # first 600 scans of seq 05
#          docker run --rm -v "$PWD/kitti:/data" -v "$PWD/out:/out" -e FLOAM_OUT=/out floam   # keep poses/logs
#
# The upstream launch files (launch/*.launch) also need rviz and hector_trajectory_server, which this
# headless image does not install; docker/floam_kitti.launch uses the same F-LOAM parameters.
#
# The upstream rosbag (2011_09_30_0018.zip on Google Drive) is 11.2 GB and is not used.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres-dev python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY . /catkin_ws/src/floam
RUN chmod +x /catkin_ws/src/floam/docker/*.py /catkin_ws/src/floam/docker/*.sh \
    && . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

RUN useradd -m -u 1000 floam && mkdir -p /data && chown floam /data
ENV FLOAM_DATA=/data
USER floam
CMD ["/catkin_ws/src/floam/docker/run_demo.sh"]
