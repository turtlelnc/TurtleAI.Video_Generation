# TurtleWorldModel 架构文档

## 总体数据流

```
用户输入
  │
  ├─ 稀疏路径点 (Waypoint[])       → RootTrajectory
  │    position, yawDeg, time
  │
  └─ 动作意图序列 (PipelineIntent[]) → MotionStateMachine
       time, ActionIntent

         ┌──────────────────┐
         │   RootTrajectory │  Catmull-Rom 样条 + Smoothstep 速度
         └────────┬─────────┘
                  │ TrajectoryFrame[] (position, orientation, speed, time)
                  ▼
         ┌──────────────────┐
         │  MotionLibrary   │  按 ActionIntent 检索 MotionClip
         │  + StateMachine  │  管理当前/待切换状态
         └────────┬─────────┘
                  │ PoseFrame (localRotations[], rootVelocity)
                  ▼
         ┌──────────────────┐
         │ MotionTransition │  检测意图切换 → 生成过渡帧
         │  (GRU / Lerp)    │  6D旋转编解码 + 异常检测
         └────────┬─────────┘
                  │ PoseFrame (blended)
                  ▼
         ┌──────────────────┐
         │   IK Correction  │  Two-Bone IK (脚部)
         │   (TwoBoneIK /   │  FABRIK (脊柱/长链)
         │    FABRIK)        │
         └────────┬─────────┘
                  │ localRotations[] (corrected)
                  ▼
         ┌──────────────────┐
         │ ForwardKinematics│  局部旋转 + 骨骼偏移 → 全局变换矩阵
         └────────┬─────────┘
                  │ SkeletonFrame[] (globalTransforms[])
                  ▼
         ┌──────────────────┐
         │  sokol Renderer  │  线框骨骼 + 轨迹路径可视化
         └──────────────────┘
```

---

## 模块接口详述

### 1. math/rotation.h

#### 数据结构

```cpp
struct Rot6D {
    glm::vec3 col0;  // 旋转矩阵第一列
    glm::vec3 col1;  // 旋转矩阵第二列
    // 第三列 = cross(col0, col1)，推理时不存储
};

struct BoneTransform {
    glm::vec3 position;
    glm::quat rotation;
    glm::vec3 scale;

    glm::mat4 toMatrix() const;
    BoneTransform compose(const BoneTransform& child) const;
    static BoneTransform lerp(const BoneTransform& a, const BoneTransform& b, float t);
};
```

#### 关键函数

| 函数 | 说明 |
|------|------|
| `matToRot6D(mat3)` | 旋转矩阵 → 6D（取前两列） |
| `rot6DToMat(Rot6D)` | 6D → 旋转矩阵（Gram-Schmidt 正交化） |
| `quatToRot6D(quat)` | 四元数 → 6D |
| `rot6DToQuat(Rot6D)` | 6D → 四元数 |
| `eulerZXYToQuat(x,y,z)` | ZXY欧拉角（BVH常用） → 四元数 |
| `rot6DToArray(Rot6D)` | 6D → `float[6]`（神经网络I/O） |

#### 设计选择
使用 6D 旋转表示而非四元数，原因：
1. 对神经网络友好：连续且无极点（四元数有 ±q 等价问题）
2. 任意 6 个浮点数均可通过 Gram-Schmidt 投影为合法旋转矩阵
3. 适合用于 GRU 输入/输出的监督学习

---

### 2. bvh/bvh_loader.h

#### 数据结构

```cpp
struct BVHJoint {
    string name;
    int    parentIndex;       // -1 = 根关节
    vec3   offset;            // 绑定姿势偏移
    vector<ChannelType> channels;
    RotationOrder rotOrder;   // 自动推断
    bool   isEndSite;
    vector<int> childIndices;
    int    channelOffset;     // 在帧数据数组中的起始位置
};

struct BVHFrame {
    vec3 rootPosition;
    vector<quat> jointRotations;  // 每关节一个四元数
};

struct BVHData {
    vector<BVHJoint> joints;
    vector<BVHFrame> frames;
    double frameTime;
    int    totalChannels;
};
```

#### 解析流程

```
文件字符串
  │
  ├─ parseHierarchy()
  │    递归 parseJoint()
  │    ├─ 读取 OFFSET
  │    ├─ 读取 CHANNELS（推断 RotationOrder）
  │    ├─ 递归子关节
  │    └─ 处理 End Site（创建哑关节）
  │
  └─ parseMotion()
       读取帧数、帧时间
       逐帧按 channelOffset 映射到对应关节
       通道值 → applyRotation(x,y,z,rotOrder) → 四元数
```

#### 支持的通道组合与旋转顺序

| 通道顺序 | RotationOrder |
|---------|--------------|
| X Y Z   | XYZ |
| Z X Y   | ZXY（BVH 最常见） |
| Z Y X   | ZYX |
| Y X Z   | YXZ |
| X Z Y   | XZY |
| Y Z X   | YZX |

---

### 3. trajectory/root_trajectory.h

#### 接口

```cpp
class RootTrajectory {
public:
    void setFPS(float fps);
    void setWaypoints(vector<Waypoint> wps);
    vector<TrajectoryFrame> generate(float startTime=0, float endTime=-1);
    TrajectoryFrame sampleAt(float t);
    int frameCount(float start, float end);
};
```

#### Catmull-Rom 插值

对于第 i 段，局部参数 u ∈ [0,1)：

```
p(u) = 0.5 * [
    2*p1
    + (-p0 + p2)*u
    + (2*p0 - 5*p1 + 4*p2 - p3)*u²
    + (-p0 + 3*p1 - 3*p2 + p3)*u³
]
```

其中 p0,p1,p2,p3 为相邻4个路径点，端点用镜像幻点补齐。

#### Smoothstep 速度曲线

```
u_smooth = u² × (3 - 2u)
```

在段首/段尾速度为0，中间平滑加减速。

#### 朝向插值

在段内，yaw 角度线性插值（最短路径，差值限制在 [-180°, 180°]），然后 `glm::angleAxis` 转为四元数。

---

### 4. motion/motion_clip.h + motion_library.h

#### MotionClip 结构

```cpp
struct PoseFrame {
    vector<quat> localRotations;  // 每关节相对父关节的局部旋转
    vec3 rootVelocity;            // 根关节当帧位移（局部空间）
    float rootAngularVel;         // 偏航角速度（度/帧）
};

struct MotionClip {
    string name;
    ActionIntent intent;
    float fps;
    vector<PoseFrame> frames;
    vector<string> jointNames;
};
```

#### ActionIntent 枚举

| 值 | 说明 |
|----|------|
| IDLE | 静止/呼吸 |
| WALK | 步行 |
| RUN | 奔跑 |
| TURN_LEFT | 左转（原地） |
| TURN_RIGHT | 右转（原地） |
| JUMP | 跳跃 |
| DANCE | 舞蹈 |
| FIGHT | 战斗动作 |

#### MotionLibrary

- 内部用 `unordered_map<uint8_t, vector<int>>` 索引
- 每种 intent 支持多个 clip（扩展性）
- `getFallback()`：IDLE → 任意第一个 clip → nullptr

#### MotionStateMachine

- 调用 `requestIntent()` 触发状态切换
- `update(dt)` 返回当前 clip + 归一化时间
- 切换是即时的（平滑由 MotionTransition 负责）
- 自动循环播放（clipTime mod duration）

---

### 5. ik/two_bone_ik.h

#### 数学原理（余弦定理）

已知：
- `a` = boneALen（根→中骨骼长度）
- `b` = boneBLen（中→末端骨骼长度）
- `c` = distance(rootPos, targetPos)

余弦定理求角度：
```
cos(A) = (a² + c² - b²) / (2ac)   // 根关节角
cos(C) = (a² + b² - c²) / (2ab)   // 中关节角（屈曲量）
```

极向量用于确定"膝盖"朝向的平面。

#### 输出

- `rootRotation`：根关节旋转（相对父关节局部空间）
- `midRotation`：中关节旋转（相对根关节局部空间）
- `solved`：false 表示目标超出范围（已夹紧）

---

### 6. ik/fabrik.h

#### FABRIK 算法

**正向传播**（tip → root）：
```
positions[N-1] = target
for i = N-2 downto 0:
    dir = normalize(positions[i] - positions[i+1])
    positions[i] = positions[i+1] + dir * lengths[i]
```

**反向传播**（root → tip）：
```
positions[0] = origin  (if pinRoot)
for i = 0 to N-2:
    dir = normalize(positions[i+1] - positions[i])
    [apply cone constraint if enabled]
    positions[i+1] = positions[i] + dir * lengths[i]
```

重复直到 `|positions[N-1] - target| < tolerance`。

#### 锥形约束

在反向传播时，对每个 `dir` 向量应用锥形约束：
1. 将 `restDir` 变换到世界空间
2. 计算 dir 相对 restDir 的夹角
3. 若超过 `coneAngleDeg`，将 dir 投影回锥面

---

### 7. transition/gru_model.h

#### GRU 单元计算

```
输入: x ∈ ℝ^d, 隐状态 h ∈ ℝ^n

concat = [h; x]   // (n+d) 维

z = sigmoid(Wz · concat + bz)     // 更新门
r = sigmoid(Wr · concat + br)     // 重置门
n = tanh(Wn · [r⊙h; x] + bn)     // 候选新状态
h' = (1-z)⊙n + z⊙h               // 新隐状态
```

#### 权重矩阵

- `Wz, Wr, Wn`: 形状 `[hiddenSize, inputSize+hiddenSize]`
- 偏置向量：`bz, br, bn` ∈ ℝ^hiddenSize
- 输出投影：`outputW` ∈ ℝ^[outputSize×hiddenSize]，`outputB` ∈ ℝ^outputSize

#### 用法流程

```
输入: pose_from (6D×J), pose_to (6D×J)
  → 拼接 conditioning = [pose_from; pose_to]  (12J 维)
  → GRU.resetHidden()
  → for i in transitionFrames:
       out = GRU.step(conditioning)  // 每步产生一帧 6D 旋转
  → 解码为 PoseFrame[]
```

#### 线性插值兜底

当 GRU 未加载或输出异常时：
```
for i in 0..N-1:
    t = smoothstep(i / (N-1))
    pose[i] = lerp(pose_from, pose_to, t)
```

---

### 8. transition/motion_transition.h

#### 异常检测

| 检测项 | 条件 | 默认阈值 |
|--------|------|---------|
| 关节角度 | `angle = 2*acos(|q.w|) > maxJointAngleDeg` | 170° |
| 根位移突变 | `|rootVelocity| > maxRootDisplacementPerFrame` | 1.0m |

检测失败时中止 GRU 推理，退回插值。

---

### 9. pipeline/world_model_pipeline.h

#### 主循环（伪代码）

```python
for frame_i, traj_frame in enumerate(trajectory_frames):
    intent = intentAt(traj_frame.time, intents)

    if intent != prev_intent:
        stateMachine.requestIntent(intent)
        transitionBuffer = motionTransition.generate(
            fromClip=prevClip, toClip=newClip, N=transitionFrames)

    if transitionBuffer:
        pose = transitionBuffer.pop()
    else:
        pose = stateMachine.update(dt).samplePose()

    applyIK(pose, ikTargets)  # 可选

    globalTransforms = forwardKinematics(
        pose.localRotations,
        traj_frame.position,
        traj_frame.orientation)

    output.append(SkeletonFrame(...))
```

#### 正向运动学

```
for i = 0 to N-1:
    local = translate(offset[i]) * mat4_cast(localRot[i])
    if parent[i] < 0:
        global[i] = rootMat * local
    else:
        global[i] = global[parent[i]] * local
```

---

### 10. render/sokol_renderer.h

#### 渲染内容

| 内容 | 颜色 |
|------|------|
| 地面网格 | 灰色 |
| 坐标轴 | RGB |
| 轨迹路径 | 绿色 |
| 骨骼连线 | 蓝→青渐变 |
| 关节十字 | 黄色 |

#### 摄像机

球坐标系（yaw, pitch, distance），跟随 root 位置。

| 操作 | 控制 |
|------|------|
| 轨道旋转 | 鼠标左键拖拽 |
| 缩放 | 鼠标滚轮 |
| 播放/暂停 | Space |
| 逐帧 | ← / → |
| 退出 | ESC |

---

## 扩展建议

1. **训练 GRU 模型**：使用 CMU MoCap 数据集，训练目标为两端边界帧→中间帧序列。
2. **添加地形适应**：在 IKTarget 中加入地面高度采样，让脚部自动贴合地面。
3. **增加 GGML 推理**：将训练好的 GRU 转换为 GGML 格式，利用 GGML 的量化和加速。
4. **BVH 批量导入**：扩展 MotionLibrary，支持从目录批量导入 BVH 并自动分类。
5. **物理层**：在 IK 校正后加入简单的刚体碰撞约束（角色不穿地面）。
