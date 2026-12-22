FROM ros:jazzy-perception
USER root

ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy

RUN sed -i 's|http://archive.ubuntu.com/ubuntu/|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g; \
            s|http://security.ubuntu.com/ubuntu/|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g' \
    /etc/apt/sources.list.d/ubuntu.sources

RUN sed -i 's|http://packages.ros.org/ros2/ubuntu|https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu|g' \
    /etc/apt/sources.list.d/ros2-latest.list

RUN apt-get update && apt-get install -y --no-install-recommends gnupg \
    && curl -fsSL https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB \
        | gpg --dearmor -o /usr/share/keyrings/intel-openvino.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/intel-openvino.gpg] https://apt.repos.intel.com/openvino ubuntu24 main" \
        > /etc/apt/sources.list.d/intel-openvino.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
    zsh \
    build-essential \
    ca-certificates \
    cmake \
    curl \
    git \
    pkg-config \
    python3-colcon-common-extensions \
    libapr1-dev \
    libaprutil1-dev \
    libasio-dev \
    libeigen3-dev \
    libopencv-dev \
    libpcl-dev \
    libusb-1.0-0 \
    libusb-1.0-0-dev \
    ros-jazzy-ament-cmake-vendor-package \
    ros-jazzy-asio-cmake-module \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-rosbag2-storage-mcap \
    ros-jazzy-rviz2 \
    ros-jazzy-serial-driver \
    openvino \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth=1 https://github.com/ohmyzsh/ohmyzsh.git /root/.oh-my-zsh \
    && cp /root/.oh-my-zsh/templates/zshrc.zsh-template /root/.zshrc \
    && sed -i 's/^ZSH_THEME=.*/ZSH_THEME="robbyrussell"/' /root/.zshrc

RUN sed -i 's/^plugins=.*/plugins=(git zsh-autosuggestions zsh-syntax-highlighting)/' /root/.zshrc \
    && git clone --depth=1 https://github.com/zsh-users/zsh-autosuggestions /root/.oh-my-zsh/custom/plugins/zsh-autosuggestions \
    && git clone --depth=1 https://github.com/zsh-users/zsh-syntax-highlighting /root/.oh-my-zsh/custom/plugins/zsh-syntax-highlighting

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-onnxruntime-vendor \
    && rm -rf /var/lib/apt/lists/*

RUN chsh -s /bin/zsh root

WORKDIR /ros_ws
