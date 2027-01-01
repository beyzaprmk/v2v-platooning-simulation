FROM ubuntu:24.04
ARG UID=1000
ARG GID=1000
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y \
    make diffutils pkg-config ccache clang lld gdb lldb bison flex perl sed gawk \
    python3 python3-pip python3-venv python3-dev libxml2-dev zlib1g-dev doxygen graphviz \
    xdg-utils libdw-dev qt6-base-dev qt6-base-dev-tools qmake6 libqt6svg6 qt6-wayland \
    libwebkit2gtk-4.1-0 r-base git wget unzip sudo nano \
    libgl1 libglu1-mesa libxcursor1 libxft2 libxinerama1 libxrandr2 libxi6 fonts-dejavu \
 && rm -rf /var/lib/apt/lists/*
RUN (userdel -r ubuntu || true) && groupadd -g $GID dev && useradd -m -u $UID -g $GID -s /bin/bash dev \
 && echo "dev ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/dev
USER dev
WORKDIR /home/dev
