# 实现文档 · C 型臂 CT 手眼标定

> 文档版本：v1.2
> 基线日期：2026-12-07
> 对应需求：[REQUIREMENTS.md](REQUIREMENTS.md)
> 对应代码：
> - Python：[handeye_tcp.py](../handeye_tcp.py)
> - C++：[src_cpp](../src_cpp)（`CMakeLists.txt`、`handeye_calib.h`、`handeye_calib.cpp`、`main.cpp`）

---

## 0. 文档目的

记录当前实现的设计、数据流、算法细节、输出契约与验证结果。需求变化时先改需求文档，再据此更新本文档，并在末尾“变更记录”登记。

---

## 1. 总体架构

```
                 build/out/<group>/
        ┌────────────────────────────────┐
        │ geometry.json  (K, P, gantry)  │
        │ robotPos.csv   (X,Y,Z,A,B,C)   │
        └───────────────┬────────────────┘
                        │
              ┌─────────▼─────────┐
              │  数据加载与校验    │  Python: load()
              │                   │  C++: loadGroup()
              └─────────┬─────────┘
                        │ 每帧 G_k, D_k, n_k, C_k
              ┌─────────▼─────────┐
              │ 1. 单组点位求解    │  9 参数 (Zrot, Zt, xd)
              └─────────┬─────────┘
                        │ 每组解作为初值
              ┌─────────▼─────────┐
              │ 2. 全局多起点点位  │  9 参数 + 随机初值
              └─────────┬─────────┘
                        │ 最优初值
              ┌─────────▼─────────┐
              │ 3. 点位+方向联合   │  12 参数 (+ nf)
              └─────────┬─────────┘
                        │ Z, xd, nf
              ┌─────────▼─────────┐
              │ 4. 残差 / 工具系   │
              │    等中心 / 轴     │
              └─────────┬─────────┘
                        ▼
          控制台摘要 / 日志 / 结果 JSON
```

两个实现共享同一套模型与字段：

| 角色 | Python | C++ |
|---|---|---|
| 参考实现、快速试验 | `handeye_tcp.py` | - |
| 生产/可集成实现 | - | `src_cpp/handeye_calib` |
| 求解器 | `scipy.optimize.least_squares` (trf) | 自研 LM + 数值雅可比 |
| 参数配置 | 源码常量 | 命令行 |
| 错误处理 | 异常中断 | 状态码 + 结果 JSON |
| 控制台语言 | 中文 | 英文 |

---

## 2. 文件与职责

### 2.1 Python

| 位置 | 职责 |
|---|---|
| `handeye_tcp.py` 顶部常量 | `OUT` 数据目录、`RESULT` 输出路径 |
| `R_abc()` | KUKA ZYX 欧拉角 → 旋转矩阵 |
| `beam_from_P()` | 由 `P` 反推 `C/D/n` |
| `load()` | 遍历组、解析 CSV/JSON、构造 `G/D/N/C` |
| `vecT()` | 旋转向量 + 平移 → 4×4 |
| `main()` | 三阶段求解、残差、工具系、等中心/轴、输出 JSON |

### 2.2 C++

| 文件 | 职责 |
|---|---|
| `CMakeLists.txt` | PCL 1.12（提供 Eigen 路径）、C++17、Threads、可执行文件 |
| `handeye_calib.h` | `Code`、`InputParams`、`GroupInfo`、`Output`、`Process`、`WriteResultJson` |
| `handeye_calib.cpp` | JSON 解析器、数学工具、加载校验、LM、`Process`、JSON 序列化 |
| `main.cpp` | 命令行解析、超时、控制台摘要、可选日志、写结果 JSON |

`handeye_calib.cpp` 内部层次（自上而下）：

1. 匿名命名空间
   - `JValue` / `JParser`：轻量 JSON 解析；
   - `readText` / `loadRobotCsv` / `loadGroup`：数据加载与校验；
   - `median` / `percentile` / `eulerZYX` / `expmap` / `vecT` / `clampd`；
   - `Frame` / `Group` / `FlatFrame`；
   - `beamFromP` / `orbitSpanDeg`；
   - `lmSolve` / `makeEps` / `pointResidualMedian` / `toXyzAbc` / `fmt`；
2. `Process()`：完整业务流程；
3. `WriteResultJson()`、`CodeName()`、`CodeMessage()`。

---

## 3. 数据结构（C++）

```cpp
struct InputParams {
    int sample_step = 3;
    double normal_weight = 600.0;
    int random_starts = 12;
    unsigned int seed = 1;
    int lm_max_iter = 200;

    int min_total_frames = 30;
    int min_group_frames = 10;
    double min_orbit_span_deg = 20.0;
    double min_axis_spread_deg = 10.0;
    double min_robot_rotation_deg = 5.0;

    double max_median_point_residual_mm = 10.0;
    double max_median_normal_residual_deg = 3.0;

    double timeout_seconds = 120.0;
};

struct GroupInfo {
    std::string name;
    int frames;
    double f_px, pixel_mm, sid_mm, sad_mm;
    Eigen::Vector3d axis, isocenter;          // 模体系
    Eigen::Vector3d axis_base, isocenter_base;// 机器人基座系（新增）
    double orbit_span_deg;
    double median_point_residual_mm, median_normal_residual_deg;
    bool source_accept_ok;
};

struct Output {
    std::string status, message;              // 中文：日志/JSON
    std::string message_en;                   // 英文：控制台
    std::vector<std::string> warnings, warnings_en;
    std::vector<std::string> hints, hints_en;
    std::string log;                          // 中文日志

    Eigen::Matrix4d Z, X_det, X_iso;
    XyzAbc Z_xyzabc, X_det_xyzabc, X_iso_xyzabc;
    Eigen::Vector3d xd_flange, nf_flange;
    double resid_point_med, resid_point_p95;
    double resid_normal_med, resid_normal_p95;
    Eigen::Vector3d isocenter_base, axis_base;
    Eigen::Vector3d isocenter_flange, axis_flange;
    std::vector<GroupInfo> groups;
    double process_time_sec;
};
```

内部加载结构：

```cpp
struct Frame { Eigen::Matrix4d G; Eigen::Vector3d D, n, C; };
struct Group {
    std::string name;
    double f, u0, v0, pix, sid, sad;
    Eigen::Vector3d iso, axis;
    bool accept_ok;
    double orbit_span;
    std::vector<Frame> frames;
};
struct FlatFrame { const Group* group; size_t index; };
```

---

## 4. 核心算法

### 4.1 KUKA XYZABC → 旋转矩阵

```
R = Rz(A) · Ry(B) · Rx(C)
```

Python：`Rot.from_euler("ZYX", [A,B,C], degrees=True)`；
C++：`eulerZYX(A,B,C)` 手工构造三个基本旋转后相乘。

反算 XYZABC（`toXyzAbc`）：

```
A = atan2(R10, R00)
B = asin(clamp(-R20, -1, 1))
C = atan2(R21, R22)
```

### 4.2 由 P 重建源点 / 探测器 / 光束

输入：3×4 投影矩阵 `P=[M|p4]`、内参 `f,u0,v0`、`pixel_mm`、模体等中心 `iso`。

```
C = -M⁻¹ p4
K⁻¹ = [[1/f, 0, -u0/f], [0, 1/f, -v0/f], [0, 0, 1]]
A = K⁻¹ M
s = cbrt(|det(A)|)
R = SVD_orthonormalize(A / s)
n = R 的第三行（列向量化）
if n · (iso - C) < 0: n = -n      # 源 → 等中心 → 板
D = C + f · pixel_mm · n
```

防护：`|det(M)| < 1e-12`、`s < 1e-12`、`|n| < 1e-12` 均报数据错误。

### 4.3 手眼模型与残差

每帧满足：

```
Z · D_k = G_k · X_det        （点位）
Z · n_k = G_k · nf           （方向）
```

残差（用于优化）：

```
r_point(k) = R_Z·D_k + t_Z − (R_Gk·xd + t_Gk)          （3 维，mm）
r_normal(k) = W · (R_Z·n_k − R_Gk·nf)                  （3 维，W=600）
nf 在残差内部归一化
```

参数向量：

- 点位阶段（9）：`[rotvec(Z), t(Z), xd]`
- 联合阶段（12）：`[rotvec(Z), t(Z), xd, nf]`

### 4.4 优化器

**Python**：`scipy.optimize.least_squares(method="trf", x_scale="jac")`
- 单组：`max_nfev=200`；
- 全局/联合：`max_nfev=400`。

**C++**：自研 Levenberg–Marquardt（`lmSolve`）：

1. 目标函数返回残差向量，代价 `c = ||r||²`；
2. 数值雅可比：前向差分，步长
   - 旋转 / 单位方向：`1e-7 · (1+|x|)`
   - 平移 / 探测器中心：`1e-5 · (1+|x|)`
3. 正规方程：`(JᵀJ + λ·diag(JᵀJ)) δ = −Jᵀr`，`λ₀=1e-3`；
4. 每次迭代最多尝试 10 个 `λ`；成功则 `λ←λ/3`，失败则 `λ←10λ`；
5. 收敛：代价相对下降 `<1e-14` 或 `||δ|| < 1e-11·(1+||x||)`；
6. 最大迭代 `lm_max_iter`（默认 200）；
7. 任一步出现 NaN/Inf 返回失败。

### 4.5 多起点策略

1. 初值集合：
   - 每组单组点位解（6 个）；
   - `random_starts` 个随机解（默认 12）：
     - 随机旋转：随机单位轴 × `U(0,2π)`；
     - `t_Z ~ N(0, 1500 mm)`；
     - `xd ~ N(0, 1000 mm)`；
     - 种子 `seed=1`，保证可复现。
2. 每个初值跑一次全局点位求解（9 参数，采样帧）；
3. 在**全部帧**上计算点位残差中位，取最小者；
4. 用该最优解 `[Z,xd]` + `nf=(0,0,1)` 作为联合求解初值。

### 4.6 工具坐标系

```
对每帧：
  u_f = R_Gᵀ · (R_Z · u)，v_f = R_Gᵀ · (R_Z · v)
  候选 = {±u_f, ±v_f}，投影到平面 ⟂ nf 并归一化
  对每个候选计算 δ = angle(candidate, −Y_F)，取最小 δ 的候选
选 δ ≤ zero_roll_tol_deg（默认 5°）的帧作为随动 0° 参考
x = normalize(mean(参考帧候选))，再投影到 ⟂ nf
若无参考帧：x = normalize(proj_{⟂nf}(−Y_F))，并给 warning
若 x·(−Y_F) < 0：x = −x
y = nf × x
z = nf
X_det = [x, y, z | xd]
```

约定目的：

- 工具 X/Y 的**细角度来自实际平板边缘 u/v**，不再使用名义法兰方向；
- 法兰只负责在 `±u/±v` 四个 90° 象限中选择 +X 靠近法兰 −Y 的方向；
- 随动关闭（roll=0）时，X/Y 与实际矩形平板边缘基本重合；
- 参考帧按“平板边缘最贴近法兰轴”自动识别，阈值 `zero_roll_tol_deg` 可配置；
- 找不到随动 0° 参考帧时回退到法兰 −Y 投影，并记录 warning；
- 结果只依赖零滚转参考帧的 u/v 平均，不随所选组子集明显变化。

工具 x/y 只是绕光束轴的约定，不改变平移、光束方向与残差。

### 4.7 等中心 / 旋转轴

```
iso_base_g = R_Z · iso_g + t_Z
axis_base_g = normalize(R_Z · axis_g)      # 每组
iso_flange = mean_k( R_Gkᵀ · (iso_base − t_Gk) )   # 全帧平均
axis_flange = normalize(mean_k(R_Gkᵀ · axis_base))
X_iso = X_det，仅把平移替换为 iso_flange
```

顶层 `isocenter_base_mm` / `axis_base` 取排序第一组的代表值；每组值写入结果数组。

### 4.8 轨道跨度

对每组：

1. 取与 `axis` 正交的基 `e1,e2`；
2. 对每帧 `v = C_k − iso`，`θ_k = atan2(v·e2, v·e1)`；
3. 按顺序解卷绕（unwrap）；
4. 跨度 = `(max θ − min θ) · 180/π`。

### 4.9 分位数

与 NumPy 默认 linear 插值一致：

```
pos = (n−1)·p/100
result = v[⌊pos⌋]·(1−w) + v[⌈pos⌉]·w
```

---

## 5. C++ 实现细节

### 5.1 加载与校验顺序

`loadGroup()`：

1. 读取 `geometry.json` 文本（失败→`data_error`）；
2. `JParser` 解析（语法错误→`data_error`）；
3. 校验 `K.f/u0/v0`、`pixel_mm`、`diagnostics.gantry.{isocenter,axis}`、`frames`；
4. 读取 `robotPos.csv`（BOM、可选表头、6 列）；
5. 校验行数 == `frames` 数；
6. 逐帧解析 `P`（3×4、数值有限）；
7. 构造 `G`（A/B/C）与 `D/n/C`；
8. 计算轨道跨度。

`Process()` 前置校验：目录存在、`sample_step>0`、`normal_weight≥0`、`random_starts≥0`。

### 5.2 JSON 解析器

- 递归下降，支持 object/array/string/number/true/false/null；
- 字符串支持 `\" \\ \/ \b \f \n \r \t \uXXXX`（`\u` 转 UTF-8）；
- 数字用 `strtod`；
- 错误：`std::runtime_error`，中文信息写入日志；英文控制台给通用提示（避免中英混杂）。

选择自研的原因：目标容器只保证 PCL/Eigen，不引入 nlohmann 等额外依赖。

### 5.3 CSV 解析

- 二进制读取，去除 `\r`；
- 首行识别 UTF-8 BOM；
- 以 `,` 分割，至少 6 列；
- 首行非数字视为表头跳过；
- 所有数值必须 `isfinite`。

### 5.4 采样

- 仅用于求解；残差评估始终用全部帧；
- `idx = 0, sample_step, 2·sample_step, ...`；
- 单组求解采样同样按 `sample_step`。

### 5.5 数值稳定性

- 投影矩阵/尺度/方向退化检测；
- LM 中 H 对角加 `λ·max(H_ii,1e-9)+1e-12`，避免奇异；
- `delta` / 残差 `allFinite()` 检查；
- 参数 NaN/Inf 统一报 `process_error`。

### 5.6 超时

`main.cpp` 用 `std::async` 运行 `Process`，`wait_for(timeout)`：

- 超时：打印英文错误，`std::quick_exit(-1)`；
- 后台线程无法安全终止，因此不做 join，也不保证写日志/JSON；
- `timeout<=0` 时同步执行，不限制。

### 5.7 输出分层

| 通道 | 语言 | 内容 |
|---|---|---|
| 控制台 | 英文 | 状态、残差、XYZABC、每组统计（含 base 等中心/轴）、warning/hint |
| 日志文件（可选） | 中文 | 加载、检查、各阶段求解、每组结果、错误与建议 |
| 结果 JSON | 中文 message + 数值 | 完整结果与 `_meta` |

### 5.8 失败时的输出行为

- 除 `timeout` 外，所有失败都会写结果 JSON；
- 矩阵为默认单位阵、残差为 0、`groups` 仅含已读取组的基础信息（未求解，base 字段为 0）；
- `_meta` 中 `code`、`code_name`、`status=failed`、`message`、`hints` 用于上层提示。

### 5.9 状态码映射

`Code` ↔ `CodeName` ↔ `CodeMessage` 一一对应；`main` 返回 0 或 −1（Windows 下 255）。

---

## 6. Python 实现细节（对照）

| 环节 | Python 行为 | 与 C++ 差异 |
|---|---|---|
| 遍历组 | `sorted(os.listdir)`，仅当两文件都存在时加载 | 缺一个文件时静默跳过（C++ 给 warning） |
| 校验 | 依赖 `float()/json` 抛异常 | 无统一错误码，异常即中断 |
| 采样间隔 | 写死 3 | 可配置 |
| 单组迭代 | `max_nfev=200` | `lm_max_iter=200`（同） |
| 全局/联合迭代 | `max_nfev=400` | 默认 200，可调 |
| 随机初值 | `Rot.random`，`N(0,1500)`/`N(0,1000)`，seed=1 | 等价实现，seed 可配置 |
| 质量门限 | 无 | 有（帧数/轨道/轴/姿态） |
| 超时 | 无 | 有 |
| 日志文件 | 无 | 可选 |
| 失败 JSON | 不写 | 写 |
| 控制台 | 中文 | 英文 |
| 每组 base 等中心/轴 | 顶层 `groups` 数组 | `_meta.groups[]` |

Python 仍作为“参考实现”：算法改动应先改 Python 并记录，再同步 C++，用一致性用例校验。

---

## 7. 输出契约

### 7.1 顶层字段（两版共有的数值字段）

```json
{
 "Z_base_phantom": [[...4x4...]],
 "Z_base_phantom_xyzabc": {"x":..,"y":..,"z":..,"A":..,"B":..,"C":..},
 "X_flange_beam": [[...]],
 "X_flange_beam_xyzabc": {...},
 "X_flange_detector": [[...]],
 "X_flange_detector_xyzabc": {...},
 "X_flange_isocenter": [[...]],
 "X_flange_isocenter_xyzabc": {...},
 "xd_flange": [x,y,z],
 "nf_flange": [x,y,z],
 "residual_point_mm": {"median":..,"p95":..},
 "residual_normal_deg": {"median":..,"p95":..},
 "isocenter_base_mm": [...],
 "axis_base": [...],
 "isocenter_flange_mm": [...],
 "axis_flange": [...]
}
```

### 7.2 每组结果

Python（顶层）：

```json
"groups": [
  {
    "name": "1.CRA46toCAU29",
    "frames": 269,
    "isocenter_base_mm": [...],
    "axis_base": [...],
    "residual_point_mm": {"median": 2.3033},
    "residual_normal_deg": {"median": 0.1571}
  }
]
```

C++（`_meta.groups[]`，字段更多）：

```json
{
  "name": "...", "frames": 269,
  "f_px": 4359.93, "pixel_mm": 0.3, "sid_mm": 1307.98, "sad_mm": 774.93,
  "orbit_span_deg": 75.89,
  "axis": [...], "isocenter": [...],           // 模体系
  "isocenter_base_mm": [...], "axis_base": [...], // 机器人基座系
  "median_point_residual_mm": 2.3033,
  "median_normal_residual_deg": 0.1571,
  "source_accept_ok": true
}
```

### 7.3 C++ `_meta`

```json
"_meta": {
  "source": "handeye_calib_cpp",
  "code": 0, "code_name": "success", "status": "success",
  "message": "手眼标定完成：...",
  "data_dir": "...", "process_time_sec": 0.13,
  "params": { ...全部输入参数... },
  "groups": [ ... ],
  "warnings": [...], "hints": [...]
}
```

注意：Python 的 `groups` 在顶层，C++ 的在 `_meta.groups`；下游若需通用解析需兼容两种位置。

---

## 8. 一致性与性能验证

对 `build/out`（6 组 1390 帧）实测：

| 指标 | Python | C++ | 差异 |
|---|---|---|---|
| 点位残差中位 | 2.3309234 mm | 2.3309241 mm | ~7e-7 mm |
| 方向残差中位 | 0.1807082° | 0.1807029° | ~5e-6° |
| `Z` 矩阵最大差 | - | - | 3.5e-7 |
| `X_det` 矩阵最大差 | - | - | 5.3e-6 |
| 每组 `isocenter_base_mm` 最大差 | - | - | 3.7e-7 mm |
| 每组 `axis_base` 最大差 | - | - | ~1e-10 |
| 运行时间 | ≈ 30 s | ≈ 0.13 s | - |

差异来源：优化器与数值雅可比实现不同，属收敛容差级别。

---

## 9. 构建与运行

### 9.1 C++（PCL_S 容器）

```bash
cd src_cpp
mkdir -p build && cd build
cmake ..
make -j
./handeye_calib /path/to/build/out --timeout 300 --log he.log --result handeye_result.json
```

### 9.2 Python

```powershell
python -m pip install numpy scipy
python handeye_tcp.py
```

路径由脚本顶部 `OUT` / `RESULT` 常量控制。

---

## 10. 测试方法

### 10.1 正常路径

```bash
./handeye_calib /work/build/out --result /tmp/he.json --log /tmp/he.log
```

检查：`status=success`、残差 ≈ 2.33 mm / 0.18°、每组 base 等中心/轴齐全。

### 10.2 错误路径（已验证）

| 用例 | 构造方式 | 期望 |
|---|---|---|
| 目录不存在 | 传 `/tmp/no_such_dir` | `invalid_input` |
| 单组缺 robotPos | 删除一组 `robotPos.csv` | warning + 成功（其余组） |
| 行数不匹配 | 删除一行 | `data_error`，报行数/帧数 |
| 帧数不足 | `--min-total-frames 5000` | `insufficient_data` |
| 轨道跨度不足 | `--min-orbit-span-deg 300` | `pose_diversity` |
| 轴夹角不足 | `--min-axis-spread-deg 89.999` | `pose_diversity` |
| 机器人姿态不足 | `--min-robot-rotation-deg 200` | `pose_diversity` |
| 残差超限 | `--max-median-point-mm 0.1` | `result_out_of_range` |
| 超时 | `--timeout 0.001` | 打印超时并以 255 退出 |

### 10.3 回归对比

改动算法后：分别跑 Python 与 C++，比较 `Z`、`X_det`、残差、每组 `isocenter_base_mm` / `axis_base`，要求差异 ≤ 1e-5（矩阵）与 ≤ 1e-6 mm（组级等中心）。

---

## 11. 已知限制与后续可扩展点

**限制：**

1. 共享一个 `Z`：模体/基座移动后数据不能混用；
2. 最小二乘对离群帧敏感，未实现鲁棒核（Huber/Cauchy）；
3. 每组轴方向存在 ± 符号二义性，比较轴夹角应使用 `|dot|`；
4. C++ 失败 JSON 中矩阵/残差为默认值，仅用于反馈错误；
5. 超时路径不写 JSON/日志；
6. Python 版无参数化、超时、质量门限与失败 JSON；
7. 顶层 `isocenter_base_mm`/`axis_base` 只是第一组代表值，不是全局平均。

**可扩展：**

- 增加鲁棒损失或按组加权；
- 将顶层代表值改为全组平均（需兼容旧字段）；
- 为 Python 增加 argparse/超时/错误码；
- 统一两版 `groups` 放置位置与字段集合；
- 增加 CSV/Markdown 报表输出；
- 增加自动选择“最佳扫描子集”的诊断。

---

## 12. 维护指南

需求或设计变更时按以下顺序操作：

1. **需求变更**：更新 `REQUIREMENTS.md` 对应 FR/NFR、参数表、验收标准，并在变更记录追加版本；
2. **接口变更**：
   - 新增参数：`InputParams` 默认值、`main.cpp` 参数解析、`--help`、`README_CALIB.md`、需求参数表；
   - 新增状态码：`Code`、`CodeName`、`CodeMessage`、`main` 输出、文档错误码表；
   - 新增输出字段：Python `json.dump`、C++ `WriteResultJson`、`README_CALIB.md` 字段表，必要时同步 `scan_pose_3d_export.py`；
3. **算法变更**：先改 Python 参考实现并记录数值，再同步 C++；跑 §10.3 回归对比；
4. **文档同步**：更新本文档“实现要点/输出契约/验证数据”，并在两份文档末尾登记变更；
5. **提交**：代码、文档、验证结果一并提交，提交信息注明影响的 FR 编号。

---

## 13. 变更记录

| 版本 | 日期 | 变更 |
|---|---|---|
| v1.2 | 2026-12-07 | 4.6 工具 XY 改为由随动 0° 实际平板边缘 u/v 确定；法兰仅做 90/180/270 象限约束；新增 `zero_roll_tol_deg` 与回退 warning |
| v1.1 | 2026-12-07 | 4.6 工具坐标系改为“法兰 −Y 在光束法平面的投影”构造，移除 a_f 组间平均；稳定性测试中 A/B/C 最大变化约 0.46° |
| v1.0 | 2026-12-05 | 实现文档基线：记录数据流、算法、C++/Python 差异、输出契约、验证与维护流程 |
| 历史 | - | 新增 C++ 实现与命令行/超时/日志/错误码 |
| 历史 | - | 控制台英文、`InputParams` 重命名、日志/JSON 保持中文 |
| 历史 | - | 新增每组机器人系等中心/旋转轴字段 |
