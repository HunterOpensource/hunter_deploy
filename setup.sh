#!/usr/bin/env bash
set -eo pipefail

usage() {
    cat <<'EOF'
用法
  ./setup.sh --ros-source ustc                     安装依赖并编译
  ./setup.sh --ros-source official                 使用 ROS 官方源安装并编译
  ./setup.sh --check [--ros-source ustc|official]   离线预检
  ./setup.sh --build-only                          仅编译

  --installer-dir DIR   安装器目录，默认是仓库旁的 hunter-ubuntu24.04-installer
EOF
}

die() {
    printf '错误：%s\n' "$1" >&2
    exit 1
}

workspace=$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")
installer_dir="$workspace/../hunter-ubuntu24.04-installer"
ros_source=
check_only=false
build_only=false

while (( $# )); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --check) check_only=true ;;
        --build-only) build_only=true ;;
        --ros-source)
            case "${2:-}" in
                ustc|official) ros_source=$2 ;;
                *) die '--ros-source 必须为 ustc 或 official。' ;;
            esac
            shift ;;
        --installer-dir)
            [[ -n "${2:-}" && "$2" != --* ]] || die '--installer-dir 需要安装器目录。'
            installer_dir=$2
            shift ;;
        *) die "未知选项 $1。运行 ./setup.sh --help 查看用法。" ;;
    esac
    shift
done

if "$build_only"; then
    [[ "$check_only" == false && -z "$ros_source" ]] ||
        die '--build-only 请单独使用。'
elif [[ "$check_only" == false && -z "$ros_source" ]]; then
    die '首次安装请指定 --ros-source ustc 或 --ros-source official。'
fi

if [[ "$check_only" == false && $EUID -eq 0 ]]; then
    die '请用普通用户运行，安装器会在安装依赖时调用 sudo。'
fi

source /etc/os-release
[[ "${ID:-}" == ubuntu && "${VERSION_ID:-}" == 24.04 ]] ||
    die '需要 Ubuntu 24.04。'
arch=$(dpkg --print-architecture)
case "$arch" in
    amd64) elf_machine='3e 00' ;;
    arm64) elf_machine='b7 00' ;;
    *) die "不支持的架构 $arch。" ;;
esac

runtime_dir="$workspace/src/ec_controller/thirdparty/onnxruntime/lib"
for library in libonnxruntime.so libonnxruntime.so.1.28.1 libonnxruntime_providers_shared.so; do
    path="$runtime_dir/$library"
    [[ -r "$path" ]] || die "找不到 $path。请放入 $arch 版 ONNX Runtime 1.28.1。"
    elf_header=$(od -An -v -t x1 -N 6 -- "$path")
    machine=$(od -An -v -t x1 -j 18 -N 2 -- "$path")
    [[ "$elf_header" == ' 7f 45 4c 46 02 01' && "$machine" == " $elf_machine" ]] ||
        die "$library 与 $arch 不兼容。请将 $runtime_dir 中的库换为 $arch 版 ONNX Runtime 1.28.1。"
done
printf 'ONNX Runtime 1.28.1 架构检查通过（%s）。\n' "$arch"

if [[ "$build_only" == false ]]; then
    installer="$installer_dir/install.sh"
    [[ -r "$installer" ]] || die "找不到 $installer。可用 --installer-dir 指定安装器目录。"
    installer_args=()
    if [[ -n "$ros_source" ]]; then installer_args+=(--ros-source "$ros_source"); fi
    if "$check_only"; then
        exec bash -- "$installer" --check "${installer_args[@]}"
    fi
    bash -- "$installer" "${installer_args[@]}"
fi

[[ -r /opt/ros/jazzy/setup.bash ]] || die '找不到 ROS 2 Jazzy。请先运行依赖安装。'
source /opt/ros/jazzy/setup.bash
command -v colcon >/dev/null || die '找不到 colcon。请先运行依赖安装。'
cd -- "$workspace"
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
printf '编译完成。进入仓库后运行 source install/setup.bash 加载部署环境。\n'
