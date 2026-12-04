#!/usr/bin/env bash
# Invoke from any directory; Compose mounts this checkout, not the shell's cwd.
set -euo pipefail
ROOT=$(cd -P "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export UAL_UID=${UAL_UID:-$(id -u)} UAL_GID=${UAL_GID:-$(id -g)}
PROJECT=${UAL_DOCKER_PROJECT:-ual-planner-$(uname -m)}
export UAL_DOCKER_STATE=${UAL_DOCKER_STATE:-$ROOT/.docker-data/$PROJECT}
mkdir -p "$ROOT/.docker-data" "$UAL_DOCKER_STATE"/{build,install,log,sim,yolo,home}
touch "$ROOT/.docker-data/COLCON_IGNORE" "$UAL_DOCKER_STATE/COLCON_IGNORE"
COMPOSE=(docker compose --project-directory "$ROOT" -p "$PROJECT" -f "$ROOT/compose.yaml")
case "${1:-help}" in
    build)
        shift
        "${COMPOSE[@]}" build "${@:-dev}"
        ;;
    up)
        "${COMPOSE[@]}" up -d --build dev
        ;;
    shell)
        exec "${COMPOSE[@]}" exec --user "$UAL_UID:$UAL_GID" dev /usr/local/bin/ual-entrypoint bash
        ;;
    rebuild)
        shift
        exec "${COMPOSE[@]}" run --rm --no-deps dev ./scripts/build_jazzy.sh --executor sequential "$@"
        ;;
    setup-sim)
        "${COMPOSE[@]}" build sim
        exec "${COMPOSE[@]}" run --rm --no-deps sim ./scripts/setup_px4_sim.sh
        ;;
    sim)
        exec "${COMPOSE[@]}" up -d --build sim
        ;;
    web)
        exec "${COMPOSE[@]}" up -d --build web
        ;;
    compose)
        shift
        exec "${COMPOSE[@]}" "$@"
        ;;
    *)
        cat <<'HELP'
用法：./scripts/docker.sh <命令>
  up                  构建并启动 ROS 开发容器，首次自动编译工作区
  shell               进入开发容器，自动载入 ROS 与当前构建环境
  rebuild [参数]       增量编译；例如 --packages-select pointcloud_voxels
  build [服务]         仅构建镜像（默认 dev；也可 web / sim）
  setup-sim           首次下载并编译独立容器卷内的 PX4 仿真依赖
  sim                 启动无窗口仿真与网页（须先 setup-sim）
  web                 仅启动地面网页网关，连接另一设备上的机载端
  compose <参数...>    其他 Compose 命令，如 ps / logs -f sim / stop sim

工作区文件实时挂载；前端修改后刷新浏览器。
Python 后端修改需重启对应服务，C++ 需 rebuild；飞行结束后再重启。
详见 docs/DOCKER.md。
HELP
        ;;
esac
