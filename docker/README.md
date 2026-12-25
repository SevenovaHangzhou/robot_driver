# 仅用于 CI 的容器

本目录只维护 [`rt-control-ci/Dockerfile`](rt-control-ci/Dockerfile)，由
[`rt-control-ci-base.yml`](../.github/workflows/rt-control-ci-base.yml) 构建 CI 基础镜像。
`rt-control-ci` 仍使用固定基础镜像或 ROS Humble 回退环境做离线验证。
`.dockerignore` 继续排除本地构建产物。CI 镜像不可作为生产制品。

D-004 退役了生产镜像、Compose 和宿主 Docker 安装入口，生产改走[原生制品门禁](../domains/rt_control/testing/native-release.md)。
既有现场容器的停机、迁移和回滚仍须按其原版本规程及单独授权处理；本次不卸载或清理现场资产。
