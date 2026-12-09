# Bob's robot-side ROS 2 image for the Raspberry Pi 5 (arm64, built on the Pi).
#
# Raspberry Pi OS (Debian trixie) has no ROS 2 packages, so ROS runs here, in Ubuntu 22.04 + Humble,
# matching the sim container. The Pi 5 camera needs Raspberry Pi's own libcamera fork (PiSP
# pipeline) with its Python bindings, so it's built from source, then Picamera2 goes on top.
# Run it with --privileged --net=host and /dev + /run/udev mounted (scripts/pi_run.sh does that).
FROM ros:humble-ros-base

ARG LIBCAMERA_REF=v0.7.2+rpt20260817
ARG LIBPISP_REF=v1.7.0

RUN apt-get update && apt-get install -y --no-install-recommends \
        git ninja-build pkg-config cmake g++ \
        python3-pip python3-dev python3-yaml python3-ply python3-jinja2 pybind11-dev \
        libyaml-dev libgnutls28-dev openssl libdrm-dev libudev-dev libboost-dev \
        nlohmann-json3-dev libcap-dev libjpeg-dev \
        python3-colcon-common-extensions i2c-tools \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir "meson>=1.4"

# libpisp + libcamera (Raspberry Pi fork) with the Python bindings Picamera2 imports
RUN git clone --depth 1 -b ${LIBPISP_REF} https://github.com/raspberrypi/libpisp.git /tmp/libpisp \
    && cd /tmp/libpisp && meson setup build -Dlogging=disabled && ninja -C build install \
    && git clone --depth 1 -b ${LIBCAMERA_REF} https://github.com/raspberrypi/libcamera.git /tmp/libcamera \
    && cd /tmp/libcamera && meson setup build --buildtype=release \
        -Dpipelines=rpi/pisp,rpi/vc4 -Dipas=rpi/pisp,rpi/vc4 -Dpycamera=enabled \
        -Dv4l2=false -Dgstreamer=disabled -Dtest=false -Dlc-compliance=disabled \
        -Dcam=disabled -Dqcam=disabled -Ddocumentation=disabled \
    && ninja -C build install && ldconfig && rm -rf /tmp/libpisp /tmp/libcamera

# Picamera2 (without its GUI/encoder extras) and OpenCV >= 4.7 for cv2.aruco.ArucoDetector.
# numpy stays below 2 for ROS Humble's Python packages.
RUN pip3 install --no-cache-dir "numpy>=1.24,<2" "opencv-contrib-python-headless==4.8.1.78" \
        pillow simplejpeg piexif pidng videodev2 av openexr python-prctl jsonschema libarchive-c tqdm \
    && pip3 install --no-cache-dir --no-deps picamera2

# Servo 2040 over USB serial (rl/servo2040_bridge.py) and the BNO085 IMU on I2C (rl/imu_node.py).
# adafruit-extended-bus opens /dev/i2c-N directly, so Blinka needs no Pi GPIO library for it.
RUN pip3 install --no-cache-dir pyserial adafruit-blinka adafruit-extended-bus adafruit-circuitpython-bno08x

# Bob runs headless: Picamera2 imports its DRM screen preview at startup, which needs pykms (kms++).
# This stand-in only satisfies that import; the preview itself is never used.
RUN printf "class _Names:\n    def __getattr__(self, name):\n        return name\n\n\nPixelFormat = _Names()\n" \
    > /usr/local/lib/python3.10/dist-packages/pykms.py

# RPLIDAR C1 driver -> /scan
RUN mkdir -p /opt/bob_ws/src && cd /opt/bob_ws/src \
    && git clone --depth 1 https://github.com/Slamtec/sllidar_ros2.git \
    && cd /opt/bob_ws && . /opt/ros/humble/setup.sh && colcon build --merge-install \
    && rm -rf build log

ENV PYTHONPATH=/usr/local/lib/aarch64-linux-gnu/python3.10/site-packages:/usr/local/lib/python3/dist-packages
RUN sed -i 's|source "/opt/ros/$ROS_DISTRO/setup.bash" --|source "/opt/ros/$ROS_DISTRO/setup.bash" --; source /opt/bob_ws/install/setup.bash --|' /ros_entrypoint.sh
WORKDIR /bob
