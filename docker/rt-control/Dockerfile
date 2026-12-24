FROM ros:humble-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

ARG IGH_VERSION
ARG IGH_COMMIT
ARG PYTHON3_JSONSCHEMA_VERSION

LABEL org.opencontainers.image.version="${IGH_VERSION}" \
      io.rt-control.igh.commit="${IGH_COMMIT}" \
      io.rt-control.igh.preserve-pdo-config="true" \
      org.sevenova.rt-control.deps.python3-jsonschema="${PYTHON3_JSONSCHEMA_VERSION}"

RUN unset HTTP_PROXY HTTPS_PROXY http_proxy https_proxy ALL_PROXY all_proxy \
    && test -n "${IGH_VERSION}" \
    && [[ "${IGH_COMMIT}" =~ ^[0-9a-f]{40}$ ]] \
    && sed -i \
      -e 's|http://archive.ubuntu.com/ubuntu/|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g' \
      -e 's|http://security.ubuntu.com/ubuntu/|https://mirrors.tuna.tsinghua.edu.cn/ubuntu/|g' \
      /etc/apt/sources.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
      autoconf \
      automake \
      build-essential \
      ca-certificates \
      git \
      libtool \
      pkg-config \
      python3-colcon-common-extensions \
      python3-pip \
      python3-rosdep \
      python3-jsonschema \
      python3-vcstool \
      ros-humble-diagnostic-updater \
      ros-humble-rmw-fastrtps-cpp \
      ros-humble-robot-state-publisher \
      ros-humble-ros2-control \
      ros-humble-ros2-controllers \
      ros-humble-xacro \
      util-linux \
    && installed_jsonschema="$(dpkg-query -W -f='${Version}' python3-jsonschema)" \
    && [[ "${installed_jsonschema}" == 3.2.* ]] \
    && test "${installed_jsonschema}" = "${PYTHON3_JSONSCHEMA_VERSION}" \
    && test -x /opt/ros/humble/lib/robot_state_publisher/robot_state_publisher \
    && rm -rf /var/lib/apt/lists/*

# The UID1000 production override uses /home/user for ROS launch logs.
# Create it in the image rather than relying on a host bind mount.
RUN install -d -m 0750 -o 1000 -g 1000 /home/user

WORKDIR /tmp
COPY patches/igh/0001-preserve-verified-pdo-config.patch \
  /tmp/0001-preserve-verified-pdo-config.patch
COPY patches/igh/0002-dc-offset-use-sent-application-time.patch \
  /tmp/0002-dc-offset-use-sent-application-time.patch
COPY patches/igh/0003-op-sdo-read.patch /tmp/0003-op-sdo-read.patch
COPY patches/igh/0004-dc-offset-trigger-100us.patch /tmp/0004-dc-offset-trigger-100us.patch
RUN unset HTTP_PROXY HTTPS_PROXY http_proxy https_proxy ALL_PROXY all_proxy \
    && git init ethercat \
    && cd ethercat \
    && git remote add origin https://gitlab.com/etherlab.org/ethercat.git \
    && git fetch --depth 1 origin "${IGH_COMMIT}" \
    && git checkout --detach FETCH_HEAD \
    && test "$(git rev-parse HEAD)" = "${IGH_COMMIT}" \
    && git apply --check /tmp/0001-preserve-verified-pdo-config.patch \
    && git apply /tmp/0001-preserve-verified-pdo-config.patch \
    && git apply --check /tmp/0002-dc-offset-use-sent-application-time.patch \
    && git apply /tmp/0002-dc-offset-use-sent-application-time.patch \
    && git apply --check /tmp/0003-op-sdo-read.patch \
    && git apply /tmp/0003-op-sdo-read.patch \
    && git apply --check /tmp/0004-dc-offset-trigger-100us.patch \
    && git apply /tmp/0004-dc-offset-trigger-100us.patch \
    && ./bootstrap \
    && ./configure --prefix=/usr/local/etherlab --disable-kernel \
    && make -j"$(nproc)" \
    && make install \
    && install -d /usr/local/share/rt-control \
    && printf 'IGH_VERSION=%s\nIGH_COMMIT=%s\nIGH_PATCHES=%s\n' \
      "${IGH_VERSION}" "${IGH_COMMIT}" "0001-preserve-verified-pdo-config.patch 0002-dc-offset-use-sent-application-time.patch 0003-op-sdo-read.patch 0004-dc-offset-trigger-100us.patch" \
      > /usr/local/share/rt-control/dependency-versions.env \
    && ldconfig \
    && rm -rf /tmp/ethercat \
    && rm -f /tmp/0001-preserve-verified-pdo-config.patch /tmp/0002-dc-offset-use-sent-application-time.patch \
      /tmp/0003-op-sdo-read.patch /tmp/0004-dc-offset-trigger-100us.patch

ENV PATH="/usr/local/etherlab/bin:${PATH}"
ENV LD_LIBRARY_PATH="/usr/local/etherlab/lib"

WORKDIR /opt/rt_control_ws
COPY . src/robot

RUN python3 -m pip install --no-cache-dir \
      -r src/robot/requirements-runtime.txt \
      -r src/robot/src/rt_control/integ_operator_web/requirements-target.txt \
    && mkdir -p /opt/operator-web-runtime/src \
    && vcs import /opt/operator-web-runtime/src < src/robot/runtime.repos \
    && python3 src/robot/tools/build_yomk.py \
      --source /opt/operator-web-runtime/src/yomk_server_py \
      --build /opt/operator-web-runtime/build \
      --prefix /opt/operator-yomk

ENV CMAKE_PREFIX_PATH="/opt/operator-yomk:${CMAKE_PREFIX_PATH}" \
    PYTHONPATH="/opt/operator-yomk/lib/python3.10/site-packages:${PYTHONPATH}"

RUN git config --global http.version HTTP/1.1 \
    && vcs import --shallow --retry 5 --workers 1 /opt/rt_control_ws < src/robot/deps.repos \
    && test -d src/vendor/ecat_icube \
    && test -d src/vendor/ros2_canopen \
    && test -d src/vendor/ros2_control \
    && test -d src/vendor/ros2_controllers \
    && test -d src/vendor/robot_interfaces/robot_rt_control_interfaces \
    && test -d src/vendor/robot_interfaces/robot_system_interfaces \
    && test -d src/vendor/robot_interfaces/qos \
    && test -f src/vendor/robot_interfaces/contract/views/rt_control.md \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0001-rt-control-preload-and-diagnostics.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0001-rt-control-preload-and-diagnostics.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0002-wait-for-complete-bus-before-preload.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0002-wait-for-complete-bus-before-preload.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0003-orderly-master-deactivation.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0003-orderly-master-deactivation.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0004-preserve-fixed-pdo-config.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0004-preserve-fixed-pdo-config.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0005-use-component-parameters-for-ec-modules.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0005-use-component-parameters-for-ec-modules.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0006-validate-component-module-parameters.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0006-validate-component-module-parameters.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0007-configure-etherlab-prefix.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0007-configure-etherlab-prefix.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0008-use-monotonic-application-time.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0008-use-monotonic-application-time.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0009-scope-startup-realtime-scheduling.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0009-scope-startup-realtime-scheduling.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0010-maintain-cyclic-handoff.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0010-maintain-cyclic-handoff.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0011-dc-rate-diagnostics.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0011-dc-rate-diagnostics.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0012-fix-timing-source-lint.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0012-fix-timing-source-lint.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0013-coherent-pdo-cycle-hooks.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0013-coherent-pdo-cycle-hooks.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0014-mirror-rpdo-commands.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0014-mirror-rpdo-commands.patch \
    && git -C src/vendor/ecat_icube apply --check \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0015-invalidate-position-at-new-enable.patch \
    && git -C src/vendor/ecat_icube apply \
      /opt/rt_control_ws/src/robot/patches/ecat_icube/0015-invalidate-position-at-new-enable.patch \
    && git -C src/vendor/ros2_canopen apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0001-shared-canopen-lifecycle.patch \
    && git -C src/vendor/ros2_canopen apply \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0001-shared-canopen-lifecycle.patch \
    && git -C src/vendor/ros2_canopen apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0002-lely-preconfigured-txqlen.patch \
    && git -C src/vendor/ros2_canopen apply \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0002-lely-preconfigured-txqlen.patch \
    && git -C src/vendor/ros2_canopen apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0006-expose-rpdo-receive-hook.patch \
    && git -C src/vendor/ros2_canopen apply \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0006-expose-rpdo-receive-hook.patch \
    && git -C src/vendor/ros2_canopen apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0007-expose-nmt-state-hook.patch \
    && git -C src/vendor/ros2_canopen apply \
      /opt/rt_control_ws/src/robot/patches/ros2_canopen/0007-expose-nmt-state-hook.patch \
    && git -C src/vendor/ros2_control apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_control/0001-cached-lifecycle-id.patch \
    && git -C src/vendor/ros2_control apply \
      /opt/rt_control_ws/src/robot/patches/ros2_control/0001-cached-lifecycle-id.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0001-jtc-start-consistency.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0001-jtc-start-consistency.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0002-use-contract-qos-profiles.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0002-use-contract-qos-profiles.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0003-opt-in-pp-gripper-commands.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0003-opt-in-pp-gripper-commands.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0004-limit-trajectory-points.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0004-limit-trajectory-points.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0005-public-action-name.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0005-public-action-name.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0006-stream-topic-velocity-admission.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0006-stream-topic-velocity-admission.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0007-position-limit-admission.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0007-position-limit-admission.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0008-cached-lifecycle-id.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0008-cached-lifecycle-id.patch \
    && git -C src/vendor/ros2_controllers apply --check \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0009-rt-path-brake-on-cancel.patch \
    && git -C src/vendor/ros2_controllers apply \
      /opt/rt_control_ws/src/robot/patches/ros2_controllers/0009-rt-path-brake-on-cancel.patch

ENV ROSDISTRO_INDEX_URL="https://mirrors.tuna.tsinghua.edu.cn/rosdistro/index-v4.yaml"
ENV RT_CONTROL_ECAT_CONTINUOUS_HANDOFF="1"
ENV RT_CONTROL_ECAT_SYNC0_SHIFT_NS="0"
ENV RT_CONTROL_ECAT_EXPLICIT_SEND_INTERVAL="1"

RUN unset HTTP_PROXY HTTPS_PROXY http_proxy https_proxy ALL_PROXY all_proxy \
    && source /opt/ros/humble/setup.bash \
    && if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then rosdep init; fi \
    && sed -i \
      -e 's|https://raw.githubusercontent.com/|https://mirrors.tuna.tsinghua.edu.cn/github-raw/|g' \
      -e '\|/releases/fuerte.yaml|d' \
      /etc/ros/rosdep/sources.list.d/20-default.list
RUN unset HTTP_PROXY HTTPS_PROXY http_proxy https_proxy ALL_PROXY all_proxy \
    && source /opt/ros/humble/setup.bash \
    && rosdep update --rosdistro humble \
    && apt-get update \
    && rt_control_packages=( \
      robot_rt_control_interfaces \
      robot_system_interfaces \
      robot_interfaces_qos \
      periph_bms \
      periph_imu_lpms \
      periph_led_ultrasonic \
      canopen_master_driver \
      canopen_ros2_control \
      integ_diagnostics \
      integ_operator_web \
      integ_head_move \
      ethercat_driver \
      ethercat_generic_cia402_drive \
      joint_trajectory_controller \
      gripper_controllers \
      periph_plc_io \
      robot_description \
      rt_control_interfaces \
      hw_ethercat \
      hw_canopen \
      hw_can_damiao \
      ctrl_enable_manager \
      hw_semantic_components \
      ctrl_rolling_trajectory \
      ctrl_force_torque_broadcaster \
      ctrl_swerve \
      ctrl_wheel_observation_broadcaster \
      integ_composer \
      hwcfg_machines \
      integ_bringup \
    ) \
    && mapfile -t rt_control_dependency_paths < <( \
      colcon list --base-paths src --paths-only \
        --packages-up-to "${rt_control_packages[@]}" \
    ) \
    && (( ${#rt_control_dependency_paths[@]} > 0 )) \
    && rosdep install \
      --from-paths "${rt_control_dependency_paths[@]}" \
      --ignore-src \
      --rosdistro humble \
      --skip-keys ethercat_driver \
      --dependency-types build \
      --dependency-types buildtool \
      --dependency-types build_export \
      --dependency-types buildtool_export \
      --dependency-types exec \
      -r -y \
    && colcon --log-base /opt/rt_control_ws/log build \
      --base-paths src \
      --install-base /opt/rt_control_ws/install \
      --build-base /opt/rt_control_ws/build \
      --merge-install \
      --packages-up-to "${rt_control_packages[@]}" \
      --cmake-args -DBUILD_TESTING=OFF \
    && rm -rf /var/lib/apt/lists/* /root/.ros/rosdep

COPY docker/rt-control/entrypoint.sh /rt-control-entrypoint.sh
ENTRYPOINT ["/rt-control-entrypoint.sh"]
CMD ["/opt/rt_control_ws/install/lib/integ_bringup/rt_control_start"]
