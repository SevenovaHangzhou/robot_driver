#!/usr/bin/env bash
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repository_root="$(cd -- "${script_dir}/.." && pwd)"
workspace_root="${RT_CONTROL_NATIVE_WS:-$(cd -- "${repository_root}/.." && pwd)}"
dependency_manifest="${repository_root}/deps.repos"
build_base="${workspace_root}/build"
install_base="${workspace_root}/install"
log_base="${workspace_root}/log"
vendor_root="${workspace_root}/src/vendor"
etherlab_prefix="${RT_CONTROL_ETHERLAB_PREFIX:-/usr/local/etherlab}"

shared_interfaces="${RT_CONTROL_SHARED_INTERFACES:-}"
shared_description="${RT_CONTROL_SHARED_DESCRIPTION:-}"

readonly repository_root workspace_root dependency_manifest etherlab_prefix
readonly shared_interfaces shared_description
readonly build_base install_base log_base vendor_root
readonly -a runtime_packages=(
  robot_rt_control_interfaces
  robot_system_interfaces
  robot_interfaces_qos
  periph_bms
  periph_imu_lpms
  periph_led_ultrasonic
  canopen_master_driver
  canopen_ros2_control
  integ_diagnostics
  integ_head_move
  ethercat_driver
  ethercat_generic_cia402_drive
  joint_trajectory_controller
  gripper_controllers
  periph_plc_io
  robot_description
  rt_control_interfaces
  hw_ethercat
  hw_canopen
  hw_can_damiao
  ctrl_enable_manager
  hw_semantic_components
  ctrl_rolling_trajectory
  ctrl_force_torque_broadcaster
  ctrl_swerve
  ctrl_wheel_observation_broadcaster
  integ_composer
  hwcfg_machines
  integ_bringup
)

info()
{
  printf '[rt-control-native-bootstrap] %s\n' "$*"
}

fail()
{
  printf '[rt-control-native-bootstrap] FAIL: %s\n' "$*" >&2
  exit 1
}

usage()
{
  cat <<'EOF'
Usage:
  tools/bootstrap_native_dev.sh doctor
  tools/bootstrap_native_dev.sh prepare
  tools/bootstrap_native_dev.sh install-deps
  tools/bootstrap_native_dev.sh build [colcon package-selection arguments]
  tools/bootstrap_native_dev.sh release-build <verified-main-sha>
  tools/bootstrap_native_dev.sh all
  tools/bootstrap_native_dev.sh env
  tools/bootstrap_native_dev.sh paths

RT_CONTROL_NATIVE_WS defaults to the parent of this repository. The supported
daily-development layout is /home/user/rt-control-dev/robot with workspace
outputs and vendor repositories under /home/user/rt-control-dev. Versioned
validation releases use /home/user/rt-control-main/releases/<short-main-sha>/
with the repository in its robot_driver/ child directory.

RT_CONTROL_ETHERLAB_PREFIX defaults to /usr/local/etherlab and controls the
EtherLab userspace include/library lookup for this process.

RT_CONTROL_SHARED_INTERFACES and RT_CONTROL_SHARED_DESCRIPTION optionally name
shared robot_interfaces / robot_description working trees to build instead of
the pinned copies. For field integration only; never set them for CI or releases.

prepare never resets, checks out, or cleans an existing vendor repository.
install-deps is the only command that may invoke apt through rosdep/sudo.
EOF
}

verify_workspace_layout()
{
  [[ -f "${dependency_manifest}" ]] || fail "missing ${dependency_manifest}"
  if [[ "${workspace_root}" == "${repository_root}" ||
    "${workspace_root}" == "${repository_root}/"* ]]; then
    fail "RT_CONTROL_NATIVE_WS must be outside the repository: ${workspace_root}"
  fi
}

require_commands()
{
  local command
  for command in "$@"; do
    command -v "${command}" >/dev/null 2>&1 || fail "missing command: ${command}"
  done
}

manifest_rows()
{
  python3 - "${dependency_manifest}" <<'PY'
import sys
from pathlib import Path

import yaml

document = yaml.safe_load(Path(sys.argv[1]).read_text(encoding="utf-8")) or {}
repositories = document.get("repositories") or {}
for relative_path, spec in repositories.items():
    version = str(spec.get("version", ""))
    if not version:
        raise SystemExit(f"missing pinned version for {relative_path}")
    print(f"{relative_path}\t{version}")
PY
}

refuse_partial_vendor_tree()
{
  local existing=0
  local expected=0
  local relative_path
  local version
  while IFS=$'\t' read -r relative_path version; do
    ((expected += 1))
    if [[ -e "${workspace_root}/${relative_path}" ]]; then
      ((existing += 1))
    fi
  done < <(manifest_rows)

  if (( existing != 0 && existing != expected )); then
    fail "partial vendor tree (${existing}/${expected}); preserve it and resolve manually"
  fi
}

verify_vendor_heads()
{
  local actual
  local relative_path
  local repository
  local version
  while IFS=$'\t' read -r relative_path version; do
    repository="${workspace_root}/${relative_path}"
    [[ -d "${repository}/.git" ]] || fail "missing vendor repository: ${repository}"
    actual="$(git -C "${repository}" rev-parse HEAD)"
    [[ "${actual}" == "${version}" ]] ||
      fail "${relative_path} is at ${actual}, expected frozen ${version}; no checkout was attempted"
  done < <(manifest_rows)

  [[ -d "${workspace_root}/src/vendor/robot_interfaces/robot_rt_control_interfaces" ]] ||
    fail "robot_interfaces vendor is missing robot_rt_control_interfaces"
  [[ -d "${workspace_root}/src/vendor/robot_interfaces/robot_system_interfaces" ]] ||
    fail "robot_interfaces vendor is missing robot_system_interfaces"
  [[ -d "${workspace_root}/src/vendor/robot_interfaces/qos" ]] ||
    fail "robot_interfaces vendor is missing robot_interfaces_qos"
}

apply_patch_once()
{
  local patch_file="${repository_root}/$1"
  local vendor_repository="${workspace_root}/$2"
  [[ -f "${patch_file}" ]] || fail "missing patch: ${patch_file}"

  if git -C "${vendor_repository}" apply --reverse --check "${patch_file}" >/dev/null 2>&1; then
    info "already applied: ${patch_file#${repository_root}/}"
    return
  fi
  git -C "${vendor_repository}" apply --check "${patch_file}" ||
    fail "patch does not apply cleanly and is not already applied: ${patch_file}"
  git -C "${vendor_repository}" apply "${patch_file}"
  info "applied: ${patch_file#${repository_root}/}"
}

apply_frozen_patches()
{
  apply_patch_once \
    patches/ecat_icube/0001-rt-control-preload-and-diagnostics.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0002-wait-for-complete-bus-before-preload.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0003-orderly-master-deactivation.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0004-preserve-fixed-pdo-config.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0005-use-component-parameters-for-ec-modules.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0006-validate-component-module-parameters.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0007-configure-etherlab-prefix.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0008-use-monotonic-application-time.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0009-scope-startup-realtime-scheduling.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0010-maintain-cyclic-handoff.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0011-dc-rate-diagnostics.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0012-fix-timing-source-lint.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0013-coherent-pdo-cycle-hooks.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0014-mirror-rpdo-commands.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ecat_icube/0015-invalidate-position-at-new-enable.patch \
    src/vendor/ecat_icube
  apply_patch_once \
    patches/ros2_canopen/0001-shared-canopen-lifecycle.patch \
    src/vendor/ros2_canopen
  apply_patch_once \
    patches/ros2_canopen/0002-lely-preconfigured-txqlen.patch \
    src/vendor/ros2_canopen
  apply_patch_once \
    patches/ros2_canopen/0006-expose-rpdo-receive-hook.patch \
    src/vendor/ros2_canopen
  apply_patch_once \
    patches/ros2_canopen/0007-expose-nmt-state-hook.patch \
    src/vendor/ros2_canopen
  apply_patch_once \
    patches/ros2_control/0001-cached-lifecycle-id.patch \
    src/vendor/ros2_control
  apply_patch_once \
    patches/ros2_controllers/0001-jtc-start-consistency.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0002-use-contract-qos-profiles.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0003-opt-in-pp-gripper-commands.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0004-limit-trajectory-points.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0005-public-action-name.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0006-stream-topic-velocity-admission.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0007-position-limit-admission.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0008-cached-lifecycle-id.patch \
    src/vendor/ros2_controllers
  apply_patch_once \
    patches/ros2_controllers/0009-rt-path-brake-on-cancel.patch \
    src/vendor/ros2_controllers
}

verify_patched_vendor_tree()
{
  local vendor_repository="${workspace_root}/$1"
  shift
  local actual_index
  local actual_tree
  local expected_index
  local expected_tree
  local patch_path
  local temporary_directory

  temporary_directory="$(mktemp -d)"
  expected_index="${temporary_directory}/expected.index"
  actual_index="${temporary_directory}/actual.index"

  if ! GIT_INDEX_FILE="${expected_index}" git -C "${vendor_repository}" read-tree HEAD; then
    rmdir -- "${temporary_directory}"
    fail "cannot initialize expected tree for ${vendor_repository}"
  fi
  for patch_path in "$@"; do
    if ! GIT_INDEX_FILE="${expected_index}" git -C "${vendor_repository}" \
      apply --cached "${repository_root}/${patch_path}"; then
      rm -f -- "${expected_index}"
      rmdir -- "${temporary_directory}"
      fail "cannot construct frozen patched tree for ${vendor_repository}"
    fi
  done
  expected_tree="$(
    GIT_INDEX_FILE="${expected_index}" git -C "${vendor_repository}" write-tree
  )"

  if ! GIT_INDEX_FILE="${actual_index}" git -C "${vendor_repository}" read-tree HEAD ||
    ! GIT_INDEX_FILE="${actual_index}" git -C "${vendor_repository}" add -A -- .; then
    rm -f -- "${expected_index}" "${actual_index}"
    rmdir -- "${temporary_directory}"
    fail "cannot inspect working tree for ${vendor_repository}"
  fi
  actual_tree="$(
    GIT_INDEX_FILE="${actual_index}" git -C "${vendor_repository}" write-tree
  )"

  rm -f -- "${expected_index}" "${actual_index}"
  rmdir -- "${temporary_directory}"
  [[ "${actual_tree}" == "${expected_tree}" ]] ||
    fail "${vendor_repository} contains changes outside the frozen patch set"
}

verify_frozen_vendor_trees()
{
  verify_patched_vendor_tree src/vendor/ecat_icube \
    patches/ecat_icube/0001-rt-control-preload-and-diagnostics.patch \
    patches/ecat_icube/0002-wait-for-complete-bus-before-preload.patch \
    patches/ecat_icube/0003-orderly-master-deactivation.patch \
    patches/ecat_icube/0004-preserve-fixed-pdo-config.patch \
    patches/ecat_icube/0005-use-component-parameters-for-ec-modules.patch \
    patches/ecat_icube/0006-validate-component-module-parameters.patch \
    patches/ecat_icube/0007-configure-etherlab-prefix.patch \
    patches/ecat_icube/0008-use-monotonic-application-time.patch \
    patches/ecat_icube/0009-scope-startup-realtime-scheduling.patch \
    patches/ecat_icube/0010-maintain-cyclic-handoff.patch \
    patches/ecat_icube/0011-dc-rate-diagnostics.patch \
    patches/ecat_icube/0012-fix-timing-source-lint.patch \
    patches/ecat_icube/0013-coherent-pdo-cycle-hooks.patch \
    patches/ecat_icube/0014-mirror-rpdo-commands.patch \
    patches/ecat_icube/0015-invalidate-position-at-new-enable.patch
  verify_patched_vendor_tree src/vendor/ros2_canopen \
    patches/ros2_canopen/0001-shared-canopen-lifecycle.patch \
    patches/ros2_canopen/0002-lely-preconfigured-txqlen.patch \
    patches/ros2_canopen/0006-expose-rpdo-receive-hook.patch \
    patches/ros2_canopen/0007-expose-nmt-state-hook.patch
  verify_patched_vendor_tree src/vendor/ros2_control \
    patches/ros2_control/0001-cached-lifecycle-id.patch
  verify_patched_vendor_tree src/vendor/ros2_controllers \
    patches/ros2_controllers/0001-jtc-start-consistency.patch \
    patches/ros2_controllers/0002-use-contract-qos-profiles.patch \
    patches/ros2_controllers/0003-opt-in-pp-gripper-commands.patch \
    patches/ros2_controllers/0004-limit-trajectory-points.patch \
    patches/ros2_controllers/0005-public-action-name.patch \
    patches/ros2_controllers/0006-stream-topic-velocity-admission.patch \
    patches/ros2_controllers/0007-position-limit-admission.patch \
    patches/ros2_controllers/0008-cached-lifecycle-id.patch \
    patches/ros2_controllers/0009-rt-path-brake-on-cancel.patch
}

prepare_sources()
{
  local first_repository="${vendor_root}/ecat_icube"
  verify_workspace_layout
  require_commands git python3 vcs
  python3 -c 'import yaml' >/dev/null 2>&1 || fail "missing Python yaml module"
  refuse_partial_vendor_tree

  if [[ ! -e "${first_repository}" ]]; then
    mkdir -p "${workspace_root}"
    info "importing frozen vendor repositories into ${workspace_root}"
    vcs import --shallow --retry 5 --workers 1 "${workspace_root}" < "${dependency_manifest}"
  else
    info "preserving existing complete vendor tree"
  fi

  verify_vendor_heads
  if (verify_frozen_vendor_trees) >/dev/null 2>&1; then
    info "frozen patch set is already applied exactly"
  else
    apply_frozen_patches
  fi
  verify_vendor_heads
  verify_frozen_vendor_trees
}

source_build_environment()
{
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  if [[ -f "${install_base}/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "${install_base}/setup.bash"
  fi
  set -u
  export RT_CONTROL_ETHERLAB_PREFIX="${etherlab_prefix}"
  export PATH="${etherlab_prefix}/bin:${PATH}"
  export LD_LIBRARY_PATH="${etherlab_prefix}/lib:${LD_LIBRARY_PATH:-}"
}

# Source roots given to colcon. A shared tree replaces the pinned copy of the same packages, so no
# package is discovered twice.
workspace_base_paths()
{
  local entry
  if [[ -z "${shared_interfaces}" && -z "${shared_description}" ]]; then
    printf '%s\n' "${repository_root}/src" "${vendor_root}"
    return
  fi
  [[ -z "${shared_interfaces}" ||
    -f "${shared_interfaces}/robot_rt_control_interfaces/package.xml" ]] ||
    fail "not a robot_interfaces tree: ${shared_interfaces}"
  [[ -z "${shared_description}" || -f "${shared_description}/package.xml" ]] ||
    fail "not a robot_description tree: ${shared_description}"
  for entry in "${repository_root}"/src/*/; do
    entry="${entry%/}"
    [[ -n "${shared_description}" && "${entry}" == "${repository_root}/src/description" ]] ||
      printf '%s\n' "${entry}"
  done
  for entry in "${vendor_root}"/*/; do
    entry="${entry%/}"
    [[ -n "${shared_interfaces}" && "${entry}" == "${vendor_root}/robot_interfaces" ]] ||
      printf '%s\n' "${entry}"
  done
  [[ -z "${shared_interfaces}" ]] || printf '%s\n' "${shared_interfaces}"
  [[ -z "${shared_description}" ]] || printf '%s\n' "${shared_description}"
}

report_shared_sources()
{
  local tree
  for tree in "${shared_interfaces}" "${shared_description}"; do
    [[ -n "${tree}" ]] || continue
    info "NOTICE shared source ${tree} commit=$(git -C "${tree}" rev-parse HEAD)" \
      "uncommitted_files=$(git -C "${tree}" status --porcelain | wc -l); not a release build"
  done
}

dependency_paths()
{
  local -a base_paths
  local listing
  listing="$(workspace_base_paths)" || return 1
  mapfile -t base_paths <<< "${listing}"
  colcon list \
    --base-paths "${base_paths[@]}" \
    --paths-only \
    --packages-up-to "${runtime_packages[@]}"
}

install_dependencies()
{
  local -a paths
  verify_workspace_layout
  require_commands colcon rosdep sudo
  verify_vendor_heads
  verify_frozen_vendor_trees
  source_build_environment
  mapfile -t paths < <(dependency_paths)
  (( ${#paths[@]} > 0 )) || fail "no dependency paths resolved"
  info "rosdep may install host packages through sudo; this is the explicit mutating step"
  rosdep install \
    --from-paths "${paths[@]}" \
    --ignore-src \
    --rosdistro humble \
    --skip-keys ethercat_driver \
    --dependency-types build \
    --dependency-types buildtool \
    --dependency-types build_export \
    --dependency-types buildtool_export \
    --dependency-types exec \
    -r -y
}

runtime_qos_profile_smoke()
{
  python3 - <<'PY'
from robot_interfaces_qos import control, diagnostic, fast_state, latched, state

for name, factory in (
    ("control", control),
    ("fast_state", fast_state),
    ("state", state),
    ("latched", latched),
    ("diagnostic", diagnostic),
):
    if factory() is None:
        raise RuntimeError(f"QoS profile factory returned None: {name}")
PY
}

verify_runtime_install()
{
  local package
  source_build_environment
  for package in "${runtime_packages[@]}"; do
    ros2 pkg prefix "${package}" >/dev/null 2>&1 ||
      fail "full native build did not install runtime package: ${package}"
  done
  runtime_qos_profile_smoke ||
    fail "full native build did not install the robot_interfaces_qos Python API"
  info "PASS: full native runtime package and QoS Python closure is installed"
}

build_workspace()
{
  local mode="$1"
  shift
  local -a selection base_paths layout=(--symlink-install)
  local listing
  local verify_full_runtime=0
  if [[ "${mode}" == release ]]; then
    layout=()
  fi
  verify_workspace_layout
  require_commands colcon git
  verify_vendor_heads
  verify_frozen_vendor_trees
  source_build_environment
  mkdir -p "${build_base}" "${install_base}" "${log_base}"
  listing="$(workspace_base_paths)" || exit 1
  mapfile -t base_paths <<< "${listing}"
  report_shared_sources

  if (( $# > 0 )); then
    selection=("$@")
  else
    selection=(--packages-up-to "${runtime_packages[@]}" --cmake-clean-cache)
    verify_full_runtime=1
  fi

  colcon --log-base "${log_base}" build \
    --base-paths "${base_paths[@]}" \
    --build-base "${build_base}" \
    --install-base "${install_base}" \
    --merge-install \
    "${layout[@]}" \
    "${selection[@]}"

  if (( verify_full_runtime == 1 )); then
    verify_runtime_install
  fi
}

doctor()
{
  local metadata="/usr/local/share/rt-control/dependency-versions.env"
  local patch="${repository_root}/patches/igh/0001-preserve-verified-pdo-config.patch"
  verify_workspace_layout
  require_commands bash git python3 vcs colcon rosdep
  python3 -c 'import yaml' >/dev/null 2>&1 || fail "missing Python yaml module"
  [[ -f /opt/ros/humble/setup.bash ]] || fail "ROS 2 Humble is not installed"
  [[ -d "${etherlab_prefix}/lib" ]] ||
    fail "missing IgH userspace library: ${etherlab_prefix}/lib"
  [[ -f "${metadata}" ]] || fail "missing IgH dependency identity: ${metadata}"
  [[ -r "${patch}" ]] || fail "missing IgH PDO-preservation patch: ${patch}"
  # shellcheck disable=SC1091
  source "${repository_root}/versions.env"
  grep -Fxq "IGH_VERSION=${IGH_VERSION}" "${metadata}" || fail "installed IgH version mismatch"
  grep -Fxq "IGH_COMMIT=${IGH_COMMIT}" "${metadata}" || fail "installed IgH commit mismatch"
  grep -Fxq "IGH_PATCHES=0001-preserve-verified-pdo-config.patch 0002-dc-offset-use-sent-application-time.patch 0003-op-sdo-read.patch 0004-dc-offset-trigger-100us.patch" "${metadata}" ||
    fail "installed IgH patch set does not match the required OP SDO read policy"
  refuse_partial_vendor_tree
  if [[ -d "${vendor_root}" ]]; then
    verify_vendor_heads
    verify_frozen_vendor_trees
  fi
  info "repository=${repository_root}"
  info "workspace=${workspace_root}"
  info "build=${build_base}"
  info "install=${install_base}"
  info "PASS: native development prerequisites are present"
}

release_build()
{
  local sha="${1:-}"
  [[ -z "${shared_interfaces}" && -z "${shared_description}" ]] ||
    fail 'release-build forbids RT_CONTROL_SHARED_INTERFACES and RT_CONTROL_SHARED_DESCRIPTION'
  [[ $# == 1 && "${sha}" =~ ^[0-9a-f]{40}$ ]] || fail 'supply the selected main commit SHA'
  [[ "${RT_CONTROL_NATIVE_WS:-}" == /* ]] || fail 'set an absolute RT_CONTROL_NATIVE_WS for release'
  [[ "$(realpath -m "${workspace_root}")" == "${workspace_root}" ]] || fail 'use a canonical release path'
  [[ "$(git -C "${repository_root}" rev-parse HEAD)" == "${sha}" ]] || fail 'wrong source SHA'
  git -C "${repository_root}" merge-base --is-ancestor "${sha}" origin/main ||
    fail 'selected commit is not on verified origin/main'
  [[ -z "$(git -C "${repository_root}" status --porcelain)" ]] || fail 'dirty source tree'
  [[ ! -e "${build_base}" && ! -e "${install_base}" ]] || fail 'use a fresh release workspace'
  doctor
  prepare_sources
  [[ -z "$(git -C "${vendor_root}/robot_interfaces" status --porcelain)" ]] ||
    fail 'public interfaces differ from the frozen checkout'
  build_workspace release
  verify_vendor_heads
  verify_frozen_vendor_trees
  [[ "$(git -C "${repository_root}" rev-parse HEAD)" == "${sha}" &&
    -z "$(git -C "${repository_root}" status --porcelain)" ]] || fail 'source changed during build'
  printf '%s\n' "${sha}" > "${install_base}/share/integ_bringup/native-source.sha"
}

print_environment()
{
  printf 'source /opt/ros/humble/setup.bash\n'
  printf 'source %q\n' "${install_base}/setup.bash"
  printf 'export RT_CONTROL_ETHERLAB_PREFIX=%q\n' "${etherlab_prefix}"
  printf 'export PATH=%q\n' "${etherlab_prefix}/bin:${PATH}"
  printf 'export LD_LIBRARY_PATH=%q\n' "${etherlab_prefix}/lib:${LD_LIBRARY_PATH:-}"
}

case "${1:-}" in
  doctor)
    doctor
    ;;
  prepare)
    prepare_sources
    ;;
  install-deps)
    install_dependencies
    ;;
  build)
    shift
    build_workspace dev "$@"
    ;;
  release-build)
    shift
    release_build "$@"
    ;;
  all)
    prepare_sources
    build_workspace dev
    ;;
  env)
    print_environment
    ;;
  paths)
    workspace_base_paths
    ;;
  -h|--help|help|"")
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
