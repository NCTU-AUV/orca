# orca-base：ROS 2 Humble + mavros + OpenCV + orca workspace。
# bridge、cam_bridge、recorder、tools、kill_switch 共用；Jetson 的相機（realsense2_camera）、foxglove_bridge 也在這裡。
# build context 是 repo 根目錄（見 .dockerignore）。
FROM ros:humble

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-mavros \
        ros-humble-vision-msgs \
        ros-humble-rqt-image-view \
        ros-humble-compressed-image-transport \
        ros-humble-rosbag2-storage-mcap \
        ros-humble-realsense2-camera \
        ros-humble-foxglove-bridge \
        python3-opencv \
        python3-pygame \
        wget \
 && rm -rf /var/lib/apt/lists/*

# mavros 啟動時需要 GeographicLib 的大地水準面資料，沒有會直接報錯退出
RUN source /opt/ros/humble/setup.bash && ros2 run mavros install_geographiclib_datasets.sh

# kill_switch 讀 GPIO（libgpiod v1 的 Python 綁定）。另一層：加進最上面那層的話，那層和地理資料都要重新下載
RUN apt-get update && apt-get install -y --no-install-recommends python3-libgpiod \
 && rm -rf /var/lib/apt/lists/*

# pymavlink：拉飛控的 .BIN（tools/fc_logs/fc_logs.py，MAVFTP；Jetson 在 fc_adapter 裡開飛控 USB 的 if02）、
# 把 .BIN 轉成 CSV（tools/fc_logs/bin_time.py）。版本同 orca-sim。PyPI 有 x86_64、aarch64 的 wheel。
# --no-deps：執行時不需要 lxml（產生 dialect 才用）、fastcrc（沒有就用純 Python 的 CRC）；序列埠要 pyserial。
# 獨立一層、放在上面的 apt 之後：加這層不會讓大的 apt 層重跑
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-serial \
 && rm -rf /var/lib/apt/lists/* \
 && pip3 install --no-cache-dir --no-deps pymavlink==2.4.50

# 底部相機（Jetson 的 bottom_camera 服務，一般的 USB UVC 相機）。獨立一層，理由同上
RUN apt-get update && apt-get install -y --no-install-recommends ros-humble-usb-cam \
 && rm -rf /var/lib/apt/lists/*

# --symlink-install：Python 檔以符號連結裝進 install/，compose 把 repo 的 src/ 掛到
# /opt/orca_ws/src 之後，改 .py 重開容器就生效。改了 msg、package.xml、setup.py 才要重 build
COPY src /opt/orca_ws/src
RUN source /opt/ros/humble/setup.bash && cd /opt/orca_ws && colcon build --symlink-install && rm -rf log

COPY docker/entrypoint.sh /entrypoint.sh
RUN echo 'source /opt/ros/humble/setup.bash && source /opt/orca_ws/install/setup.bash' >> /root/.bashrc
ENTRYPOINT ["/entrypoint.sh"]
