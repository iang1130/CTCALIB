# C 型臂手眼标定 · 使用说明

本说明覆盖两个等价实现：

- Python：[handeye\_tcp.py](handeye_tcp.py)
- C++：[src\_cpp](src_cpp/)（`handeye_calib`，可在 PCL\_S 容器中 `cmake + make` 构建）

二者输入、模型和结果字段一致，对现有 `build/out` 数据的差异在 1e-6 量级以内。

需求与设计文档：

- [需求文档](docs/REQUIREMENTS.md)
- [实现文档](docs/IMPLEMENTATION.md)

***

## 1. 输入数据

### 1.1 目录结构

数据目录通常为 `build/out`，每个子目录是一组扫描：

```
build/out/
├─ 1.CRA46toCAU29/
│  ├─ geometry.json     必需：C 臂几何标定结果（每帧 P、K、pixel_mm、gantry 等中心/轴）
│  ├─ robotPos.csv      必需：每帧机器人法兰 TCP（X,Y,Z,A,B,C,...）
│  ├─ angles.csv        可选
│  ├─ detections.csv    可选
│  ├─ pairs.csv         可选
│  ├─ poses.csv         可选
│  ├─ phantom.csv       可选
│  └─ step3.json        可选
├─ 2.Head-LAO90toRAO90/
└─ ...
```

- `robotPos.csv` 行数必须等于 `geometry.json` 的 `frames` 数，按行一一对应；
- `X,Y,Z` 单位 mm，基座系；`A,B,C` 单位度，约定 `R = Rz(A)·Ry(B)·Rx(C)`；
- 只含 `geometry.json` 或只含 `robotPos.csv` 的目录会被跳过并给出 warning；两个都没有的目录（如 `frames/`）直接忽略。

### 1.2 子目录名称有影响吗？

**没有语义影响。** 程序不解析目录名，只用它来：

1. 作为结果中的组名显示；
2. 排序（字典序）决定组的处理顺序，以及顶层 `isocenter_base_mm` / `axis_base` 取哪一组作为代表（排序后的第一组）。

因此可以随意命名（中英文、空格均可），只要每组目录自身完整。唯一需要注意的是：名称排序会影响“第一组”是哪一个。

### 1.3 组数有限制吗？

没有硬性上限，但有以下约束：

| 约束         | 默认值   | 说明                                      |
| ---------- | ----- | --------------------------------------- |
| 最少组数       | 2     | 只有 1 组时，沿旋转轴方向不可观，程序返回 `pose_diversity` |
| 各组旋转轴最大夹角  | ≥ 10° | 所有组轴方向几乎相同时不可观                          |
| 总帧数        | ≥ 30  | `--min-total-frames`                    |
| 每组帧数       | ≥ 10  | `--min-group-frames`                    |
| 每组 C 臂轨道跨度 | ≥ 20° | `--min-orbit-span-deg`                  |
| 机器人法兰姿态变化  | ≥ 5°  | `--min-robot-rotation-deg`              |

额外前提：**所有组必须共用同一模体位姿**（模体相对机器人基座不动），手眼模型才共享一个 `Z = T_base←phantom`。若中途挪动模体或底座，应分组分别标定。

性能上求解量随总帧数线性增长、与组数无关（多起点次数固定）；现有 6 组 1390 帧在 C++ 版约 0.1 秒。

***

## 2. Python 版

### 2.1 依赖

```powershell
python -m pip install numpy scipy
```

### 2.2 运行

脚本内路径为常量，按需修改：

```python
OUT = r"C:\CODE\NEWCALIB\build\out"
RESULT = r"C:\CODE\NEWCALIB\handeye_result.json"
```

然后：

```powershell
cd C:\CODE\NEWCALIB
python handeye_tcp.py
```

### 2.3 流程

1. 读取每组 `geometry.json` + `robotPos.csv`；
2. 由每帧投影矩阵 `P` 反推源点 `C`、探测器中心 `D`、光束方向 `n`；
3. 单组点位求解（诊断 + 初值）；
4. 6 组联合 + 多起点全局点位求解；
5. 点位 + 方向联合最小二乘；
6. 输出 `handeye_result.json`，并在控制台打印每组残差与机器人系下的等中心/轴。

### 2.4 可调参数

Python 版没有命令行参数，直接在源码中修改：

| 变量                 | 位置       | 含义        |
| ------------------ | -------- | --------- |
| `W = 600.0`        | `main()` | 方向残差权重    |
| `range(12)`        | `main()` | 随机初值个数    |
| `max_nfev=200/400` | `main()` | 各阶段最大迭代次数 |
| `range(0, n, 3)`   | `main()` | 求解采样间隔    |

需要完整参数、超时、日志、错误码时请使用 C++ 版。

***

## 3. C++ 版（src\_cpp）

### 3.1 文件

```
src_cpp/
├─ CMakeLists.txt
├─ handeye_calib.h      // Code / InputParams / GroupInfo / Output / Process
├─ handeye_calib.cpp    // JSON 解析、数据加载、LM 求解、结果组装
└─ main.cpp             // 命令行、超时、日志与结果 JSON
```

### 3.2 构建（PCL\_S 容器）

```bash
cd /mnt/code/NEWCALIB/src_cpp
mkdir -p build && cd build
cmake ..
make -j
```

`CMakeLists.txt` 使用 `find_package(PCL 1.12)` 获得头文件与 Eigen 路径，实际代码只依赖 Eigen 与标准库。

### 3.3 运行

```bash
./handeye_calib /mnt/code/NEWCALIB/build/out \
    --timeout 300 \
    --log he.log \
    --result handeye_result.json
```

只传数据目录也可以，其余使用默认值。

### 3.4 命令行参数

| 参数                             | 默认                    | 说明                      |
| ------------------------------ | --------------------- | ----------------------- |
| `<data_dir>`                   | 必填                    | 数据目录（如 `build/out`）     |
| `--help`                       | -                     | 显示帮助                    |
| `--timeout <秒>`                | 120                   | 超时；`<=0` 不限。超时后强制退出     |
| `--log <文件>`                   | 不写                    | 可选：中文过程日志               |
| `--result <文件>`                | `handeye_result.json` | 结果 JSON                 |
| `--sample-step <N>`            | 3                     | 每 N 帧取一帧参与求解（残差仍按全部帧评估） |
| `--normal-weight <W>`          | 600                   | 光束方向残差权重                |
| `--random-starts <N>`          | 12                    | 额外随机初值个数                |
| `--seed <N>`                   | 1                     | 随机种子                    |
| `--lm-max-iter <N>`            | 200                   | 单次 LM 最大迭代              |
| `--min-total-frames <N>`       | 30                    | 总帧数下限                   |
| `--min-group-frames <N>`       | 10                    | 每组帧数下限                  |
| `--min-orbit-span-deg <D>`     | 20                    | 每组 C 臂轨道跨度下限            |
| `--min-axis-spread-deg <D>`    | 10                    | 各组旋转轴最大夹角下限             |
| `--min-robot-rotation-deg <D>` | 5                     | 法兰姿态变化下限                |
| `--zero-roll-tol-deg <D>`      | 5                     | 随动 0° 平板参考帧判定阈值         |
| `--max-median-point-mm <D>`    | 10                    | 点位残差中位上限                |
| `--max-median-normal-deg <D>`  | 3                     | 方向残差中位上限                |

### 3.5 控制台 / 日志 / JSON

- 控制台：英文；
- 日志文件（可选）：中文；
- 结果 JSON：中文说明 + 与 Python 版一致的字段，失败时也会写出。

### 3.6 状态码与退出码

| 状态码                   | 含义      | 典型原因 / 采集建议                          |
| --------------------- | ------- | ------------------------------------ |
| `success`             | 成功      | 退出码 0                                |
| `invalid_input`       | 输入无效    | 目录不存在、参数非法                           |
| `data_error`          | 数据错误    | 文件缺失、JSON 损坏、`robotPos.csv` 行数与帧数不一致 |
| `insufficient_data`   | 数据不足    | 总帧数/每组帧数低于门限，请增加扫描帧数                 |
| `pose_diversity`      | 姿态分散度不足 | 轨道跨度太小、各组轴夹角太小、机器人姿态变化太小             |
| `process_error`       | 求解失败    | 数值异常、退化方向                            |
| `result_out_of_range` | 残差超限    | 检查 TCP 精度/几何验收，或放宽阈值                 |
| `timeout`             | 超时      | 增大 `--timeout` 或减少帧数                 |

非成功状态退出码为 255。失败时 JSON 的 `_meta` 中会带 `message`、`hints` 和已读取的各组信息，便于反馈给采集人员。

***

## 4. 结果 JSON

### 4.1 顶层字段（两个版本一致）

| 字段                                    | 含义                             |
| ------------------------------------- | ------------------------------ |
| `Z_base_phantom` / `_xyzabc`          | `T_base←phantom`               |
| `X_flange_detector` / `_xyzabc`       | `T_flange←探测器`（原点=探测器中心）       |
| `X_flange_isocenter` / `_xyzabc`      | `T_flange←等中心`（旋转同上，原点=等中心）    |
| `X_flange_beam` / `_xyzabc`           | `T_flange←光束系`（与 detector 相同）  |
| `xd_flange`                           | 探测器中心在法兰系（mm）                  |
| `nf_flange`                           | 光束方向在法兰系（单位向量）                 |
| `residual_point_mm`                   | 点位残差中位 / p95（mm）               |
| `residual_normal_deg`                 | 方向残差中位 / p95（deg）              |
| `isocenter_base_mm` / `axis_base`     | **排序第一组**在机器人系下的等中心 / 轴（兼容旧字段） |
| `isocenter_flange_mm` / `axis_flange` | 等中心 / 轴在法兰系                    |
| `groups`                              | 每组结果（见下）                       |

### 4.2 每组结果 `groups[]`

| 字段                           | 含义                     |
| ---------------------------- | ---------------------- |
| `name`                       | 组名（子目录名）               |
| `frames`                     | 帧数                     |
| `isocenter_base_mm`          | 该组等中心在**机器人基座系**（mm）   |
| `axis_base`                  | 该组旋转轴在**机器人基座系**（单位向量） |
| `residual_point_mm.median`   | 该组点位残差中位               |
| `residual_normal_deg.median` | 该组方向残差中位               |

C++ 版的 `_meta.groups[]` 还额外包含 `f_px`、`pixel_mm`、`sid_mm`、`sad_mm`、`orbit_span_deg`、模体系下的 `axis`/`isocenter`、`source_accept_ok`。

说明：

- **等中心**：各组接近；6 组间 6–9 mm 的差异可能来自各组 C 臂几何标定误差；
- **旋转轴**：不同摆位对应不同物理轴（CRA/CAU 与 LAO/RAO 两轴近似正交），因此各组 `axis_base` 会有约 90° 的差异，属正常现象。

***

## 5. 常见问题

**Q：可以随意增加/删除组吗？**
可以。删除到只剩 1 组会报 `pose_diversity`；增加组只要轴方向有足够差异即可。

**Q：文件夹改名会影响结果吗？**
不影响数值，只影响显示顺序和“第一组”是谁。

**Q：为什么点位残差约 2.3 mm？**
主要来自 `robotPos.csv` 中法兰 TCP 的绝对位姿误差（普通机器人 1–3 mm 量级），不是 C 臂几何标定（重投影 0.28–0.38 px ≈ 0.1 mm）。更高精度需要 ABS 标定或用激光跟踪仪直接测量工具坐标系。

**Q：Python 和 C++ 结果为什么有 1e-6 的差异？**
两者优化器/数值雅可比实现不同，属于收敛容差级别，不影响结论。
