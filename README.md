# TurtleWorldModel

一个轻量级"游戏引擎式"世界模型，使用 C++17 实现，支持骨骼动画生成与渲染。

## 架构概览

```
主模型(Agent/决策层)
        │  输出：稀疏路径点 + 动作意图(走/跑/转身/跳跃等)
        ▼
Root轨迹模型（位置 + 朝向，逐帧）
        │
        ▼
动作库 / 状态机（按意图检索基础动作片段，相对root的局部骨骼姿态）
        │
        ▼
过渡模型（小型GRU网络，平滑动作片段切换；无模型时回退线性插值）
        │
        ▼
IK校正（Two-Bone IK / FABRIK，修正脚部地面接触等约束）
        │
        ▼
物体/场景外观生成模型 → 渲染合成（sokol线框调试渲染）
```

## 技术选型

| 组件 | 库 |
|------|-----|
| 数学 | GLM (header-only, 通过 FetchContent) |
| 神经网络推理 | 手写 GRU (无外部依赖) / GGML (可选) |
| 渲染 | sokol (header-only, 通过 FetchContent) |
| BVH解析 | 自写，支持全通道类型 |
| IK | 自写 Two-Bone IK + FABRIK |
| 旋转表示 | 自写 6D 旋转工具 |

## 目录结构

```
TurtleWorldModel/
├── CMakeLists.txt              # 根构建配置
├── cmake/
│   └── FetchDependencies.cmake # GLM / sokol / GGML 的 FetchContent
├── include/
│   ├── math/
│   │   └── rotation.h          # 6D旋转、BoneTransform
│   ├── bvh/
│   │   └── bvh_loader.h        # BVH解析器接口
│   ├── trajectory/
│   │   └── root_trajectory.h   # Catmull-Rom 轨迹插值
│   ├── motion/
│   │   ├── motion_clip.h       # MotionClip、ActionIntent
│   │   └── motion_library.h    # 动作库 + 状态机
│   ├── ik/
│   │   ├── two_bone_ik.h       # 解析式两骨骼IK
│   │   └── fabrik.h            # FABRIK多关节链IK
│   ├── transition/
│   │   ├── gru_model.h         # 手写GRU推理 + 线性插值兜底
│   │   └── motion_transition.h # 过渡协调器 + 异常检测
│   ├── pipeline/
│   │   └── world_model_pipeline.h  # 整条pipeline协调器
│   └── render/
│       └── sokol_renderer.h    # sokol线框渲染器
├── src/                        # 对应实现文件
├── apps/
│   └── main_demo.cpp           # 主演示程序
├── tools/
│   ├── bvh_inspector.cpp       # BVH文件检查工具
│   └── clip_extractor.cpp      # 从BVH提取动作片段
├── tests/
│   ├── test_bvh_loader.cpp     # BVH解析单元测试
│   ├── test_ik.cpp             # IK算法单元测试
│   └── test_trajectory.cpp     # 轨迹插值单元测试
└── docs/
    └── architecture.md         # 详细架构文档
```

## 构建方式

### 依赖
- CMake >= 3.18
- C++17 编译器 (GCC 9+, Clang 10+, MSVC 2019+)
- 网络连接（构建时自动下载 GLM、sokol、GGML）

### Linux / macOS

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
cmake --build . -j$(nproc)
```

### Windows (Visual Studio)

```bat
mkdir build && cd build
cmake .. -G "Visual Studio 17 2022"
cmake --build . --config Release
```

### 运行测试

```bash
cd build
ctest --output-on-failure
```

### 运行演示

```bash
./build/bin/main_demo
```

渲染器控制：
- `SPACE`：播放/暂停
- `←` / `→`：逐帧步进
- 鼠标拖拽：轨道摄像机
- 鼠标滚轮：缩放
- `ESC`：退出

## 模块说明

### math/rotation.h
提供 6D 旋转表示工具（适合神经网络训练）：
- `Rot6D`：旋转矩阵前两列
- `quatToRot6D` / `rot6DToQuat`：四元数↔6D互转
- `rot6DToMat`：带 Gram-Schmidt 正交化
- `BoneTransform`：包含位置、旋转、缩放的骨骼变换，支持层级合成

### bvh/bvh_loader.h + src/bvh/bvh_loader.cpp
完整 BVH 文件解析器：
- 支持所有通道类型：XYZ position、XYZ/ZXY/ZYX rotation 等
- 自动推断旋转顺序
- 输出统一四元数格式
- End Site 作为哑关节处理

### trajectory/root_trajectory.h + src/...
Root 轨迹模型：
- Catmull-Rom 样条位置插值（C1 连续）
- Smoothstep 速度曲线（ease-in/out）
- 最短路径 slerp 朝向插值

### motion/motion_clip.h + motion_library.h
- `MotionClip`：名称、ActionIntent、帧数、逐帧局部四元数
- `MotionLibrary`：按意图索引，支持多片段，自动 IDLE 兜底
- `MotionStateMachine`：即时切换，配合 MotionTransition 做平滑

### ik/two_bone_ik.h
解析式两骨骼 IK（余弦定理）：
- 极向量控制膝盖/肘部朝向
- 超出范围时夹紧
- 输出相对于父关节的局部旋转

### ik/fabrik.h
FABRIK 多关节 IK：
- 正向 + 反向两趟传播
- 可选锥形角度约束
- 自动检测收敛

### transition/gru_model.h
手写 GRU 推理（无外部依赖）：
- `GRUCell`：update/reset/new gate，sigmoid/tanh 激活
- `GRUModel`：权重从自定义二进制格式加载
- `SimpleInterpolationFallback`：无模型时的 smoothstep 线性插值兜底

### transition/motion_transition.h
过渡协调器：
- 优先 GRU，失败时自动退回插值
- 6D 旋转编码/解码
- 异常检测：关节角度限制、单帧位移突变

### pipeline/world_model_pipeline.h
整条 pipeline 协调器：
- 输入：稀疏路径点 + 逐时间步意图
- 输出：逐帧骨骼全局变换矩阵
- 串联所有模块：轨迹→动作库→过渡→IK→FK

### render/sokol_renderer.h
基于 sokol_app + sokol_gfx + sokol_gl 的骨骼线框渲染器：
- 轨道摄像机（鼠标拖拽）
- 骨骼连线 + 关节点
- 轨迹路径可视化
- 播放控制（空格/方向键）

## 数据格式

### GRU 权重文件 (.gruw)
```
"GRUW" (4字节魔术字)
uint32  version = 1
int32   inputSize
int32   hiddenSize
int32   outputSize
float[] Wz [hiddenSize × (inputSize+hiddenSize)]
float[] Wr [...]
float[] Wn [...]
float[] bz [hiddenSize]
float[] br, bn
float[] outputW [outputSize × hiddenSize]
float[] outputB [outputSize]
```

### MotionClip 文件 (.clip)
```
"CLIP" (4字节)
uint32  version = 1
uint32  numJoints
uint32  numFrames
float   fps
uint8   intent
per joint: uint16 nameLen + chars
per frame: float[4] * numJoints (w,x,y,z)
           float[3] rootVelocity
           float    rootAngularVel
```

## 许可证

MIT License

Copyright (c) 2026 TurtleAI

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.
