# Ground-Fusion (ICRA 2024): headless RGB-D + IMU + wheel odometry demo on ROS Noetic, CPU only.
#
# Build:  docker build --progress=plain -t ground-fusion:demo .
# Data (about 4.8 GB, no account needed):
#         mkdir -p gf_data && docker run --rm -u "$(id -u)" -e ROS_HOME=/tmp -v "$PWD/gf_data:/data" \
#           ground-fusion:demo /catkin_ws/src/Ground-Fusion/docker/fetch_data.sh /data
# Run:    docker run --rm -v "$PWD/gf_data:/data:ro" ground-fusion:demo
#         (see docker/run_demo.sh for the sequences, variants, number of runs and playback rate)
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403: use packages.ros.org with the current (binary) key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get -o Acquire::Retries=5 update \
    && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list

RUN apt-get -o Acquire::Retries=5 update \
    && apt-get install -y --no-install-recommends \
        libceres-dev libfmt-dev libgoogle-glog-dev libgflags-dev libsuitesparse-dev libx11-dev libxt-dev libxext-dev \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get -o Acquire::Retries=5 update \
    && apt-get install -y --no-install-recommends \
        ros-noetic-octomap liboctomap-dev ros-noetic-actionlib ros-noetic-nodelet ros-noetic-tf \
        ros-noetic-image-transport python3-numpy python3-scipy python3-matplotlib python3-pip \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --retries 10 evo==1.13.5 "numpy<1.24"

# The code includes both Sophus generations: sophus/se3.h + libSophus.so (non-template, a621ff) and
# sophus/se3.hpp (template, 1.22.10); see issue #2. Both install side by side in /usr/local/include/sophus.
# The two edits of a621ff only make so2.cpp compile with current Eigen (assignment to real()).
RUN mkdir -p /tmp/s && cd /tmp/s \
    && curl -fsSL --retry 5 https://codeload.github.com/strasdat/Sophus/tar.gz/a621ff2e56c56c839a6c40418d42c3c254424b5c | tar xz \
    && curl -fsSL --retry 5 https://codeload.github.com/strasdat/Sophus/tar.gz/refs/tags/1.22.10 | tar xz \
    && cd Sophus-a621ff* \
    && sed -i 's/unit_complex_.real() = 1.;/unit_complex_.real(1.);/; s/unit_complex_.imag() = 0.;/unit_complex_.imag(0.);/' sophus/so2.cpp \
    && sed -i 's/-Wall -Werror/-Wall/' CMakeLists.txt \
    && cmake -B build -DCMAKE_BUILD_TYPE=Release . && make -C build -j2 Sophus \
    && install -D -m644 -t /usr/local/include/sophus sophus/*.h \
    && install -m755 $(find . -name libSophus.so) /usr/local/lib/ \
    && install -m644 -t /usr/local/include/sophus /tmp/s/Sophus-1.22.10/sophus/*.hpp \
    && ldconfig && rm -rf /tmp/s

RUN mkdir -p /catkin_ws/src/gnss_comm \
    && curl -fsSL --retry 5 https://codeload.github.com/HKUST-Aerial-Robotics/gnss_comm/tar.gz/a2035fec1cc427bba184d25ff1fde8dcf23c9ce1 \
       | tar xz --strip-components=1 -C /catkin_ws/src/gnss_comm

# X server for the tracking window (show_track: 1 in the released configs opens it with cv::imshow).
RUN apt-get -o Acquire::Retries=5 update \
    && apt-get install -y --no-install-recommends xvfb \
    && rm -rf /var/lib/apt/lists/*

COPY camera_models /catkin_ws/src/Ground-Fusion/camera_models
COPY config /catkin_ws/src/Ground-Fusion/config
COPY darknet /catkin_ws/src/Ground-Fusion/darknet
COPY darknet_ros_msgs /catkin_ws/src/Ground-Fusion/darknet_ros_msgs
COPY dense_map /catkin_ws/src/Ground-Fusion/dense_map
COPY support_files /catkin_ws/src/Ground-Fusion/support_files
COPY vins_estimator /catkin_ws/src/Ground-Fusion/vins_estimator

# - Sophus 1.22 needs C++14, the vins package asks for C++11.
# - the shipped liblinedesc.so is linked with OpenCV 3.3 (issue #11): rebuild it from the shipped sources.
# global_fusion (VINS-Fusion's loosely coupled GPS node) is not used by Ground-Fusion and is left out.
RUN cd /catkin_ws/src/Ground-Fusion \
    && sed -i 's/-std=c++11/-std=c++14/' vins_estimator/CMakeLists.txt \
    && cd vins_estimator/src/linefeatureTracker/line_descriptor \
    && g++ -O2 -std=c++14 -shared -fPIC -Iinclude $(pkg-config --cflags opencv4) src/*_custom.cpp \
       src/binary_descriptor_matcher.cpp -o lib/liblinedesc.so -lopencv_core -lopencv_imgproc

RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCUDA_FOUND=FALSE -j2

COPY docker /catkin_ws/src/Ground-Fusion/docker
RUN useradd -m -u 1000 gf && chmod +x /catkin_ws/src/Ground-Fusion/docker/*.sh
USER gf
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
CMD ["/catkin_ws/src/Ground-Fusion/docker/run_demo.sh"]
