# Stage with only the package manifests: its content changes only when a package.xml
# changes, so the rosdep layer below stays cached when only code changes.
FROM ros:humble-ros-base AS manifests
COPY src /src
RUN find /src -type f ! -name package.xml -delete && find /src -type d -empty -delete

FROM ros:humble-ros-base

# Prevent prompts during installation
ENV DEBIAN_FRONTEND=noninteractive
# Mirrors time out now and then in CI: apt retries every download instead of failing the build
RUN echo 'Acquire::Retries "5";' > /etc/apt/apt.conf.d/80-retries

# Install essential system dependencies
RUN apt-get update && apt-get install -y \
    python3-pip \
    libgpiod2 \
    curl \
    portaudio19-dev \
    libusb-1.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Python packages, pinned per architecture (requirements.txt lists the direct dependencies,
# scripts/update-requirements-lock.sh regenerates the locks). TARGETARCH is set by buildx.
# setuptools<80: colcon-core (ROS 2 Humble) requires it; a newer one is a broken dependency.
# --no-deps would be equivalent: the lock already lists every dependency.
ARG TARGETARCH
# gpiozero 2.x, lgpio, rpi-lgpio and gpiod come from the lock (the apt gpiozero 1.6 of
# Ubuntu 22.04 does not support the Raspberry Pi 5). lgpio keeps its notification pipes
# in LG_WD; the working directory may be read-only.
ENV LG_WD=/tmp
COPY requirements-*.lock ./
RUN pip3 install --no-cache-dir pip==26.3 wheel==0.48.0 setuptools==79.0.1 && \
    pip3 install --no-cache-dir -r requirements-${TARGETARCH:-amd64}.lock

# MediaPipe hand landmark model for gesture_control_node (Tasks API), checked by SHA-256.
ARG HAND_LANDMARKER_URL=https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
RUN mkdir -p /opt/xpi/models && \
    curl -fsSL -o /opt/xpi/models/hand_landmarker.task "$HAND_LANDMARKER_URL" && \
    echo "fbc2a30080c3c557093b5ddfc334698132eb341044ccee322ccf8bcf3607cde1  /opt/xpi/models/hand_landmarker.task" | sha256sum -c -

# Setup workspace
WORKDIR /xpi_ws

# Install ROS2 dependencies using rosdep (from the package manifests only, see above)
COPY --from=manifests /src ./src
# Retried: under QEMU (the arm64 build in CI) dpkg's libc-bin trigger sometimes segfaults
# (exit 139) and leaves packages half-configured; dpkg --configure -a finishes them first.
# A retry that "succeeds" can still leave a package half-installed, so dpkg --audit must
# come back empty: a broken package fails here, not later as a puzzling CMake error.
RUN apt-get update && \
    for attempt in 1 2 3; do rosdep update && break; sleep 10; done && \
    for attempt in 1 2 3; do \
        rosdep install --from-paths src --ignore-src -r -y && ok=1 && break; \
        echo "rosdep install failed (attempt $attempt of 3), retrying" >&2; \
        dpkg --configure -a || true; sleep 5; \
    done && \
    [ "$ok" = 1 ] && \
    dpkg --configure -a && \
    broken="$(dpkg --audit)" && \
    if [ -n "$broken" ]; then echo "$broken" >&2; exit 1; fi && \
    rm -rf /var/lib/apt/lists/*

# Copy the entire project
COPY . .

# Build the workspace.
# CMAKE_LIBRARY_ARCHITECTURE is given, not detected: under QEMU (arm64 in CI) CMake's compiler
# check sometimes comes back without it, and find_library then misses /usr/lib/<arch>
# ("Could NOT find OpenSSL (missing: OPENSSL_CRYPTO_LIBRARY)", "rcutils exports library 'dl'
# which couldn't be found"). One clean retry covers the rarer QEMU crashes; a real compile
# error fails twice.
RUN /bin/bash -c 'source /opt/ros/humble/setup.bash && \
    build() { rm -rf build install log && colcon build --merge-install --event-handlers console_direct+ \
        --cmake-args -DCMAKE_LIBRARY_ARCHITECTURE="$(gcc -print-multiarch)"; } && \
    { build || { echo "colcon build failed, retrying once (QEMU)" >&2; build; }; }'

# The nodes run as the unprivileged user "xpi" (UID 1000, usually the same as the first user
# on the Pi, so files in mounted folders keep their owner). The entrypoint gives it the groups
# of the devices passed to the container and drops to it; see docker/entrypoint.sh.
ARG XPI_UID=1000
RUN useradd --create-home --shell /bin/bash --uid ${XPI_UID} xpi && \
    for f in /root/.bashrc /home/xpi/.bashrc; do \
        echo "source /opt/ros/humble/setup.bash" >> $f && \
        echo "source /xpi_ws/install/setup.bash" >> $f; \
    done

# DDS discovery on this machine only: other hosts on the LAN cannot see or publish to the
# robot's topics (motors, relays, the LLM agent's commands). ROS 2 has no authentication
# without SROS2, so opening it to the network is an explicit choice: ROS_LOCALHOST_ONLY=0.
ENV ROS_LOCALHOST_ONLY=1

# Sources ROS, then drops from root to "xpi" (XPI_RUN_AS_ROOT=1 keeps root).
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod 755 /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
