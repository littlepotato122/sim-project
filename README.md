# Micro-Scenario Engagement-Level C-UAS Simulation Platform (`sim-project`)

跨平台（Linux / Windows MSVC）纯 **C++20** 可扩展微场景交战级反无人机效能评估平台，采用前后端分离架构：

- **底层仿真内核（`engine/sim_core/`）**：业务无关纯 C++20，`ENU` 内部坐标与 `BODY(FLU)` 单位四元数、整数微秒时钟、6 相确定性屏障、固定 `10 ms` 基准步 + `150 m` 内自动 `1 ms` RK4 子步与连续线段 CPA 引信、DEM + 城市 3D 建筑 BVH 与背景射线查询、多核确定性蒙特卡洛引擎。
- **反无业务插件（`engine/plugins/cuas/`）**：伴随车队/固定站/海上航渡运动模型、多旋翼突防模型、RK4+PN 微型拦截导弹、雷达方程（含连续多普勒凹口与 EKF）、光电/红外（山区/建筑复杂背景抖动退化）、高能激光与射频干扰、5 部件易损性故障树、基于传感器观测 BDA 的多目标 ROE 决策分配。
- **存储、桥接与无头接口**：SQLite 3 WAL（`IRepository` 抽象）、IEEE 1278.1 DIS 二进制编解码与对齐 `contracts/external_bridge.proto` 的 JSON 桥接协议、`contracts/openapi.yaml` REST + WebSocket 服务、C++ `SimFacade` 与 Python SDK。
- **三维交互工作台（`web/`）**：Vue 3 + TypeScript + Pinia + 原生 CesiumJS + ECharts，支持 `.glb` 外部资产库挂载、模型编辑、多目标想定编辑、精细/快速 LOD 切换、实时 WebSocket 推演与蒙特卡洛一键 CZML 复盘。

## 快速开始

### Linux 本地构建与启动

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j4
ctest --test-dir build --output-on-failure

cd web && npm install && cd ..
./start.sh
```

### Windows (MSVC) 构建

```powershell
cmake -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release -j 8
ctest --test-dir build -C Release --output-on-failure
```

### 无头 API 与 SDK 示例

```bash
./build/headless_example data
python3 sdk/python/cuas_client.py
```
