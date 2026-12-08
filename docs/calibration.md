# 多相机内外参标定（棋盘格内参 + LED 世界系外参）

> 2026-12-01 起世界系外参主流程改为 **LED 三点板**，见 6.7。旧的固定棋盘外参
> **采集/求解/验证入口已从网页和 HTTP API 删除**；下文固定板章节仅作历史说明，
> 旧结果文件仍可载入兼容。

本文件说明 `computer_code/api/calibration/` 怎么用、约定是什么、能声称什么、不能声称什么。

求解全部交给 OpenCV：`findChessboardCornersSB` / `findChessboardCorners` + `cornerSubPix`
（回退）、`calibrateCamera`、`solvePnP`（`SOLVEPNP_IPPE` 多候选取解 + `solvePnPRefineLM`）、
`undistortPoints`、`projectPoints`、`triangulatePoints`。**没有手写标定/优化算法，没有引入
`cv2.sfm`，没有依赖 `pseyepy`，也不需要 `opencv-contrib-python`。**

**内参**沿用固定棋盘格。**世界系外参**主流程改为 LED：单 LED 多位置恢复相对位姿，
三点板 90/90/150 恢复米制尺度并联合 BA，地面基准摆位定义世界系（见 6.7）。
旧的固定棋盘格 solvePnP 每相机独立求位姿方案保留用于读取历史文件和交叉检查；
`cv2.stereoCalibrate` 仍仅作交叉校验。

---

## 1. 现场配置（已确认）

| 项 | 值 |
|---|---|
| 相机 | **2～4 台**（当前实机四台）固定在不同位置，朝房间中心区域；逻辑编号 ↔ USB 设备实例固定绑定 |
| 标定板 | **12×9 个方格 → 11×8 内角点**，单格 **30 mm**，总尺寸 360×270 mm |
| 板面高 | 图案表面高于地面，**默认 3 mm**，按实际修改 |
| 图像 | 每台相机独立配置，当前四台均为 1280×720，NV12@30（MJPG 同样可用）；代码支持不同分辨率 |
| 环境 | conda `lowcost_mocap`：Python 3.10.22 / OpenCV 4.10.0 / NumPy 1.26.4；环境文件见 `docs/environment.yml` |

> 注意：**内角点数 = 方格数 − 1**。填 12×9 就错了，必须填 **11 × 8**。

### 世界坐标系

```
原点 O = 棋盘格图案中心（内角点阵列的几何中心，不是某个角点）
X 轴   = 沿 12 格长边（cols 方向）
Y 轴   = 沿 9 格短边（rows 方向）
Z 轴   = 板面法向，指向图案正面外侧；板正面朝上平放时 = 垂直地面向上
右手系  Z = X × Y
```

- 88 个角点，编号 `index = row * 11 + col`，行优先；`x = (col-5)*0.03` m，
  `y = (row-3.5)*0.03` m，即 **x ∈ [−0.150, 0.150] m，y ∈ [−0.105, 0.105] m**。
- 板面高于地面时填「板面高」`surface_height_m`。世界原点在板面上，所以
  **地面平面是 Z = −surface_height_m**；要地面基准坐标就把 Z 加上该值。
  结果文件里两者都写明（`world_frame.surface_height_m` / `floor_z_m`）。

---

## 2. 快速开始

```bat
:: 仓库根目录首次创建环境
conda env create -f docs\environment.yml
conda activate lowcost_mocap
cd Low-Cost-Mocap-main\computer_code
python api\preview_server.py            :: 默认启动 camera_config 里的全部相机
:: 浏览器打开 http://127.0.0.1:3002/preview（标定面板默认展开）

:: 手机同一 WiFi 操作：加 --lan，按启动日志里的局域网地址打开
python api\preview_server.py --lan
```

手机打开 `/preview` 时页面自动切到精简布局：顶部“手机”栏切换原始/棋盘格/LED 三种预览
（棋盘格与 LED 为 10 Hz 上限），显示实测采集/画面/定位帧率；LED 模式每路面板标题显示
“候选 N · 匹配 N”，叠加图请求带 `marker=12`，避免 704×396 图缩到约 190 px 后面板里
标记只剩约 1 px；可调曝光增益、载入内参、
完成完整外参流程（含逐台 180° 与人工方向确认）和二维 LED 检测。相机身份绑定、内参采集/
计算、三维场景、ROI、高级参数与同步诊断在手机端隐藏且不启动轮询。服务无认证，只用于可信网络。

面板默认展开，页面初始化会自动检查会话：已有有效会话直接复用，没有才按
内角点 `11 × 8`、方格 `30` mm、板面高 `3` mm 创建；多标签页/刷新不会重复创建，
也不会清空已载入的内外参。原「新建 / 打开会话」「收起」「标定面板」按钮已移除。

面板 5 步：

1. **会话**：页面加载时自动完成（见上）。
2. **内参**：让板在**各台相机前移动**，每台各采 30–40 张（角度/距离/位置都要变，尽量铺到画面四角）
   → 「内参标定」。成功后**自动保存**：
   - 会话：`captures/calibration/<session>/result_intrinsic.json`
   - 跨会话最新：`captures/calibration/intrinsics.json`
   页面会直接显示每台相机的 K、D、RMS、fx/fy/cx/cy、有效样本数、区域覆盖率和保存路径。
   内参按相机分别保存，**不要求各相机分辨率相同**。
   重启程序或新建会话后，可点「载入内参」直接恢复 K/D，**不需要重新采集**。
   可视化模式默认是**红外 LED 检测可视化**；二维检测未启动时不请求叠加图，点
   「开始二维检测」后自动出图。需要调角点/确认方向时再切到棋盘格角点或世界坐标轴，
   页面只在选中对应模式时请求实况检测。
3. **外参（旧固定棋盘格，仅历史兼容）**：把板**固定在中心地面** → 「采集多相机图片」按一次同时取一组同步帧，分别存入
   各相机的 `extrinsic` 阶段。**每台 1 张有效图即可 solvePnP**；可重复按 3–5 次观察位姿
   抖动（单张时不会输出无意义的标准差）→「解外参 solvePnP」。成功后**自动保存**：
   - 会话：`captures/calibration/<session>/result_extrinsic.json`
   - 跨会话最新：`captures/calibration/world_extrinsics.json`
   重启后可点「载入世界坐标系外参」恢复三维位置、朝向、基线和三维视图。
4. **确认 180°（旧固定板）**：把「可视化模式」切到**世界坐标轴可视化**，图上会画出世界原点、
   X（红）/Y（绿）/Z（蓝）轴和角点编号，0 号角点有红圈。**看 X 轴是否沿实物 12 格长边**；
   如果反了，勾对应相机的「反向 180°」再看一次。确认后勾「已确认世界坐标轴方向」，再点一次
   「解外参 solvePnP」把确认状态写入结果。**修改任一相机的 180° 会立即作废旧外参**，
   必须重新解外参；这一步只能人眼判断，原因见第 6 节。
5. **三维定位精度验证**：把板挪到**其它位置和高度**（建议至少 3 处），每处点
   「采集并验证三维精度」——自动取同步帧对、入库、三角化并更新历史统计；
   「重新计算」复用已保存的验证帧对，不再采集图像。

6. **红外 LED 检测与三维定位**（标定完成后的第二阶段）：确认双相机 streaming、内外参
   已载入且方向已确认。先在页面顶部各相机预览面板的 **曝光/增益** 行把三个 LED 分开
   （避免完全饱和成一块；曝光值越小曝光越短）→ 在世界坐标系外参上方的“红外LED检测”
   区点 **开始二维检测**（可视化模式默认已是 **红外 LED 检测可视化**），先用 **原始灰度**
   看真实光斑，再切 **二值化/最终检测叠加** 调整阈值/面积/峰值间距/光斑分离/形状过滤；
   用 2×/4× **局部放大** 检查粘连 → 两台相机各稳定出现 3 个黄色候选后，在世界坐标系外参
   模块的“三维定位”行点 **开始三维定位** → 在三维视图中查看三点、三角形、几何中心与轨迹 →
   匹配异常时点“红外LED检测”区的 **保存调试帧**，把原始图/二值图/检测/诊断 JSON 存到
   `captures/led_debug/<时间戳>/`；需要分析灯板移动过程中的连续丢失/恢复时，点世界外参
   下方“连续调试录制”的 **开始录制**，结束再点 **停止录制**（输出见 6.4）→ 结束时点
   **停止三维定位 / 停止二维检测**。参数表仍在页面靠下位置，保存在
   `captures/calibration/led_params.json`。

下方的三维世界视图用真实外参画出两台相机的位置、朝向与视锥体，并显示基线、世界轴、
LED 三角形和相机编号/位置/离地高度/重投影误差。左键拖动旋转、滚轮缩放、右键拖动平移；
另有「重置视角」「俯视图」。标定结果变化后视图自动更新。

手动「查看结果」「保存 calibration.json」按钮已删除。两台内参与世界系外参分别自动保存到
`captures/calibration/intrinsics.json` 和 `world_extrinsics.json`；完整合并结果只写当前会话
目录的 `calibration.json`。旧版全局兼容文件 `api/calibration/calibration.json` 及其自动写入
逻辑已移除，未确认方向的外参只保存为待确认结果。

命令行等价流程见第 5 节。

---

## 3. 图像坐标约定（重点）

- 来源：`camera_manager` 的 `frame.gray`（NV12 的 Y 平面 / MJPG 解码），**8bit 单通道 1280×720**。
- **不**做 `np.rot90`、**不**做 `make_square`、**不**裁剪、**不**缩放、**不**预去畸变、**不**滤波增强。
  角点坐标就是这张原始图的像素坐标。
- 显示层（`draw_overlay` / `draw_world_overlay`）的缩放只作用于输出图，不回流到计算。
- 改分辨率/裁剪后，K 必须按 `fx*sx, fy*sy, cx*sx, cy*sy` 换算
  （`service.stereo_matrices(data, scaled_size=...)` 已实现）。
- **已去畸变的点不得再次去畸变**：内部只在三角化前对**原始像素点**调一次 `undistortPoints`。

---

## 4. 求解与指标

### 4.1 内参

`cv2.calibrateCamera`（针孔 + `[k1,k2,p1,p2,k3]`），输出 K、D、整体 RMS、逐张 RMS、
建议剔除样本、角点半径覆盖。另给出**区域覆盖率**（`board.coverage_map` 的 6×6 网格，
`coverage.covered_ratio`），只统计该相机 `phase="intrinsic"` 的有效样本，不会混入外参图
或验证图。

**为什么强调半径覆盖**：角点只集中在画面中心时，`k2/k3` 会互相补偿，重投影 RMS 仍可低到
0.07px，但把模型用到画面四角会出现明显偏差（合成实验里 20px → 补采四角后 1.6px）。
`radius_coverage.ratio < 0.75` 时会显式告警。

**自动保存与载入**：计算成功的相机会合并写入 `captures/calibration/intrinsics.json`
（包含 K、D、RMS、图像尺寸、有效样本数、覆盖比例、相机标识、计算时间）。失败的相机不会
覆盖文件里已有的有效结果。载入时校验 schema、相机编号、K/D、图像尺寸；不兼容的相机不会
清空当前内存结果，并在界面日志里明确报告“文件不存在 / 参数不兼容”。载入结果带
`source="loaded"` 和 `loaded_from`，不会被误认为本会话重新计算。

### 4.2 外参（solvePnP）

对每台相机：`solvePnPGeneric(SOLVEPNP_IPPE)` 得到两个候选，用
`cv2.solvePnPRefineLM` 精化，输出 `X_cam = R @ X_world + t`。

固定板 + 固定相机时，**每台相机最少 1 张有效图**（`extrinsic.MIN_FRAMES = 1`）即可求解。
重复采集多张只用于观察位姿稳定性；只有 1 张时 `stability.*.centre_std_m` 为 `null`，
并带说明文字，不会输出“标准差 0”这种误导性数字。

外参图同样有两台相机各自的质量门限（`MIN_SHARPNESS`、覆盖率）。覆盖率分两档：

- **内参**：`MIN_COVERAGE = 0.8%`，低于此直接拒绝。
- **固定板外参 / 验证**：`MIN_COVERAGE_EXTRINSIC = 0.1%`（现场要求，仅要求能检出 88 个
  角点并做 PnP）。板放在地面、离相机较远时通常只有 0.3%–0.6%，现在允许入库；但低于
  0.8% 时会在按钮旁和结果 `warnings` 里写入“覆盖率偏低”，提示位姿/深度精度会下降。
  条件允许时仍建议把板移近到画面约 **100 px 宽以上**，或让板面更正对两台相机。

强行把内参阶段也降到 0.1% 是不合适的：畸变参数需要画面边缘的角点覆盖。

**自动保存与载入**：`solvePnP` 成功后自动写会话 `result_extrinsic.json` 和跨会话
`captures/calibration/world_extrinsics.json`，包含两台相机的 R/t、三维位置、离地高度、
`R_10/T_10`、基线、重投影、棋盘格/世界系定义、内参快照和 `orientation_confirmed`。
未确认方向的结果会保存为**待确认**；无论是否确认，都不会再写全局兼容文件。
载入时校验棋盘格规格、世界系定义、相机编号、位姿字段完整性，以及文件内参快照与当前
已载入 K/D 的一致性；不兼容则明确报错且**不覆盖当前有效外参**。载入后三维视图和数值
自动刷新，并恢复 flip 与方向确认状态。修改 180° 会作废旧外参与确认，必须重新求解。

**候选解怎么选**：平面的两解互为"穿过板面的镜像"，重投影误差几乎相同，**不能按误差选**。
用物理先验——图案正面朝上，相机只能在其上方，所以取相机世界 Z 最大的解。

**坐标约定**（务必别转置/取反）：

```
世界 → 相机：X_cam   = R_wc @ X_world + t_wc
相机 → 世界：X_world = R_cw @ X_cam   + t_cw      (R_cw = R_wc^T, t_cw = -R_cw t_wc)
相机 1 相对相机 0：X_cam1 = R_10 @ X_cam0 + T_10
基线 = ||C1 - C0||，T 单位为米
```

### 4.3 独立验证

`validate_rig` 只用 **validation 阶段**的同步帧对（板在别的位置/高度），对每处：
三角化 88 个角点 → 重投影误差、极线误差、**已知网格间距误差**（30 mm）、重建平面度、
板心世界坐标；跨位置可给出实测距离与卷尺值对比。

网页上的「采集并验证三维精度」把“取一对同步帧 → 入库 → 验证”合成一次操作，只有内外参
已求解且本次采集通过质检时才自动计算；失败样本以 `invalid` 落盘、原图保留，但不计入有效
结果。「重新计算」只复用已保存的 validation 数据。

**单位**：`aggregate.spacing_abs_error_mm` 的 `mean/p95/max` 与逐位置字段一样都是**毫米**
（修复了早期汇总把米当毫米、数值小 1000 倍的问题），结果里另有 `unit: "mm"`。
读回旧版 `result_validation.json` / `calibration.json` 时，若缺少 `unit` 标记，会按
米→毫米**迁移一次**（幂等，不会重复放大）；逐位置字段本来就是毫米，不做转换。

**重投影误差小不等于三维精度高**。以间距误差与平面度为准，而且必须是独立数据。这些指标
是**三维几何一致性检查**：没有外部真实坐标时，不能称为绝对定位精度。

---

## 5. 命令行

**采集走 HTTP**：相机线程只存在于跑着 `preview_server` 的那个进程里，所以
`new / capture-single / capture-stereo` 默认请求 `http://127.0.0.1:3002`
（可用 `--api` 改地址）。CLI 会先 `POST /api/calib/session/load` 把会话挂到服务上，
再调用采集接口——不会重复打开相机，也不改 Media Foundation 驱动。
`--local` 只用于"相机确实由本进程打开"的特殊场景。

```bat
:: 先起服务（另一个窗口）
python api\preview_server.py --indices 0 1

:: 在线采集（HTTP）
python api\calib_cli.py new --cols 11 --rows 8 --square-mm 30 --surface-height-mm 3
python api\calib_cli.py capture-single --session captures\calibration\<会话> --camera 0 --count 30
python api\calib_cli.py capture-single --session captures\calibration\<会话> --camera 1 --count 30
:: 板固定到中心地面后（CLI 仍是逐相机采集；网页用「采集双相机图片」一次采一对）
python api\calib_cli.py capture-single --session <会话> --camera 0 --count 1 --phase extrinsic
python api\calib_cli.py capture-single --session <会话> --camera 1 --count 1 --phase extrinsic
:: 板挪到别处后采集验证帧对（等价于网页「采集并验证三维精度」的采集步骤）：
python api\calib_cli.py capture-stereo --session <会话> --count 3

:: 离线求解（不需要相机）
python api\calib_cli.py intrinsic    --session <会话>
python api\calib_cli.py extrinsic    --session <会话> [--flip180 | --flip-cam0 | --flip-cam1] [--orientation-confirmed]
python api\calib_cli.py validate-rig --session <会话>
python api\calib_cli.py save         --session <会话> --validate --orientation-confirmed
python api\calib_cli.py info         --result <会话>\calibration.json
```

`stereo` 子命令保留为 `stereoCalibrate` 交叉校验（不是主路线）。

`intrinsic / extrinsic / validate-rig / save` 会优先复用会话目录里已保存的
`result_intrinsic.json`，不会每次重算覆盖内参；`validate-rig` 只读已解出的外参，
**不会改写**它。

CLI 的 `intrinsic` / `extrinsic` 同样会自动保存 `captures/calibration/intrinsics.json`
和 `world_extrinsics.json`，并打印最新路径。`save` 子命令把完整结果写入当前会话目录的
`calibration.json`，可用 `--out` 额外导出；`info --result <文件>` 必须显式指定要查看的结果。
跨会话载入目前通过网页“载入内参 / 载入世界坐标系外参”按钮完成；对应的服务方法为
`service.load_intrinsics()` / `service.load_extrinsics()`。

---

## 6. 角点对应关系：D2 四重对称（必须知道）

矩形角点阵列的对称群是 **D2**，有 4 个元素：恒等、绕板法向 180°、沿行镜像、沿列镜像。
这 4 种对应在**纯几何上完全不可区分**——任何一种重排都能被某个合法位姿精确解释，
重投影误差逐位相同（实测 0.085100 px 对 0.085100 px）。

因此：

1. 两台相机从不同方向拍同一块板时，检测到的**0 号角点不一定是同一个物理角点**，
   不能默认对应。
2. 本模块只用「相机必须在图案正面一侧（世界 Z > 0）」筛掉两个镜像解，剩下一对相差 180°，
   并且**刻意不按重投影误差挑选**（两种解误差逐位相同，按误差选等于瞎猜）；结果里的
   `orientation_ambiguous` 会标出还有另一种解。
3. 剩下的 180° 只能**人工确认**：把「可视化模式」切到「世界坐标轴可视化」，逐台看
   X 轴是否沿 12 格长边。界面里 cam0 / cam1 各有独立的 180° 开关；确认后勾
   「已确认世界坐标轴方向」，再点一次「解外参 solvePnP」，状态才会写进结果文件
   （`orientation_confirmed`）。改任一相机的 180° 或重新采集外参图片会自动作废旧确认，
   必须重新求解。
4. **三角化一致性残差查不出 180° 错误**。实测：cam1 反向时基线从 **2032 mm 变成 1635 mm**，
   而自洽残差两种情况都只有 **0.6–0.8 mm**。也就是说，基线错了 20%，指标却看不出来。
   → 这就是为什么必须人眼看轴，也是为什么单翻一台相机的开关要单独给出。
5. 两台相机的 X 轴必须指向**同一物理方向**。如果一台对、一台反，说明两路检测顺序确实
   相差 180°，此时单翻那一台是对的；如果两台都反，两台一起翻即可。

更严谨的做法是在板上加非对称标记（ArUco / 缺角标记），本次未做。

### 6.4 红外 LED 检测与三维定位（第二阶段）

标定完成后，网页标定面板中的“红外LED检测”（世界坐标系外参上方）和“三维定位”
（世界坐标系外参内）使用同一组同步帧和已载入标定参数。代码在 `api/led/`：

| 文件 | 作用 |
|---|---|
| `detector.py` | 灰度阈值、连通域、距离变换峰值、光斑分离、亚像素中心、过曝/不可分状态 |
| `geometry.py` | 极线候选、世界系三角化、重投影筛选、90/90/150 mm 等腰三角形、L0/L1/L2 编号 |
| `tracker.py` | 9 状态（位置/速度/加速度）卡尔曼跟踪，按真实同步时间戳传播 |
| `service.py` | 后台线程、同步帧去重、参数持久化、二维叠加图、状态缓存 |
| `routes.py` | `/api/led/*` HTTP 接口 |
| `selftest.py` | 合成光斑/三角化/跟踪/服务去重测试（`python -m led.selftest`） |
| `../camera_controls.py` | DirectShow UVC 曝光/自动曝光/增益读取与设置（不另开流） |

**检测**：可选高斯模糊 → 灰度阈值 → 连通域 → 面积/形状（solidity、外接矩形填充率、
最小外接矩形长宽比）过滤。对每个亮区做距离变换，取局部峰值；多个峰值时用最近峰值
分配（watershed 的简化等价）拆分，并要求每个子块至少占父亮区 `split_min_area_ratio`
（默认 15%），防止单个 LED 的亮核/光晕被拆碎。距离峰值不够时用灰度局部极大值兜底。
完全饱和、无法分开的大亮区标记为 `unresolved / overexposed`，**不会伪造三个点**。
检测结果同时返回 `raw_components`（全部原始连通域）和 `leds`（通过筛选的候选），
网页据此区分原始点/筛选点/匹配点。

**参数**：默认灰度阈值 200、最小/最大面积 3/800 px²、最小峰值间距 6 px、光斑分离开启、
拆分最小面积比 0.15、最小 solidity 0.35、最小填充率 0.20、最大长宽比 5、最大候选数 24、
模糊核 3×3；另有极线 5 px、重投影 4 px、三角形边长容差 20 mm（实机质心噪声下给 20 mm，诊断会输出实际三边与误差）。两台相机共用默认值，
可对阈值/最小面积/最大面积/最小峰值间距/光斑分离做相机 0/1 覆盖（留空=共用）。
参数保存到 `captures/calibration/led_params.json`，支持恢复默认；修改后对最新同步帧
重算一次。**注意**：`max_area=10` 这类过小值会把真实 LED 亮区当成“面积过大”拒绝，
只留下噪声点；默认 800 是 1–2.5 m 的初始值，应按实机调整。

**匹配与三角化**：原始像素只去畸变一次，得到理想像素；用标定的 `R/t` 构造
`P = K [R|t]`，由 `R_10/T_10` 计算基础矩阵做极线筛选；`cv2.triangulatePoints` 直接得到
**世界系**米制坐标（不再重复施加世界变换）；检查两个相机前方、重投影误差；最后枚举
3 点组合，把实际三边排序后与 90/90/150 mm 比较，要求各边绝对误差都在容差内；
评分使用各边对期望边长的残差（不再惩罚三条边长度不同），并叠加两相机三点绕向一致性。
输出排序后的三边长度/误差、期望边长、各 LED 重投影误差、极线误差和三角形评分。
候选对先按极线/重投影过滤，再做三组合枚举（最多 64 个候选对），不会对 24 个候选
做无约束的笛卡尔积三角化。

**相机映射（关键）**：两台 LRCP G720P 名称完全相同，USB 枚举顺序可能在重启/换口后
互换。若把实时 cam0 的图配到标定 cam1 的 K/D/R/t，极线距离会达到几十~几百像素，
三角化落到相机后方，表现就是“各有 3 个候选但 0 个匹配”。LED 服务现在同时构造
`live0→calib0/live1→calib1` 和反向映射，对两种映射分别做完整极线/三角化，按
“正深度 + 重投影通过 + 90/90/150 mm 三边”选择并锁定；状态、`/api/led/diagnose` 和调试 JSON
都会显示当前映射。映射是设备枚举顺序问题，不改标定文件本身。

**90/90/150 mm 等腰三角形**：只有 150 mm 底边是唯一可辨边（两条 90 mm 腰等长），
L0 是底边的对顶点（即两腰公共顶点），可由几何唯一确定；判据是「唯一最长边」，
实现上必须取 `argmax`/`max`，取最短边会随机挑到某条腰而使 L0 失效。
L1/L2 是底边两个端点，物理身份不唯一，只结合时间连续性保持显示顺序稳定。
指向 L0 的方向（底边中点 → L0）作为灯板方向箭头显示，**不等于机器人航向角**；本版本
仍不输出完整 6DoF、四元数或额外姿态滤波。

**跟踪**：三维中心进入卡尔曼滤波；使用 `rec.created_mono`，不假定固定帧率。正常测量为
`tracking`；短时漏检/几何临时不一致为 `predicted`（明确标记“无当前测量”）；超过
0.6 s / 8 帧为 `lost` 并清除当前点，不把旧位置当作有效测量。

**二维可视化**：复用标定面板已有的两路图像。可视化模式新增“红外 LED 检测可视化”，
显示方式可选最终检测叠加/二值化/原始灰度/去畸变+候选极线诊断；原始连通域为小蓝色十字、
通过筛选的候选为黄色空心圆、成功匹配为绿色实心点并只给这 3 个点写 L0/L1/L2、
被拒绝亮区为细红框。这样不会再用 12 个黄色文字圆圈互相遮挡。支持 1×/2×/4× 局部放大
（以匹配点为中心）；相机编号/原始候选数/筛选候选数/匹配数/状态/帧对/Δt
固定显示在**右下角**，按实际输出尺寸和文字宽度动态右对齐，并带半透明深色背景；左下角
保留颜色图例，两者不会重叠。原始灰度、二值化、最终检测和极线视图布局一致，放大后也
按输出尺寸重新计算。只有该模式
请求 `/api/led/overlay_pair`（一次返回同一 `pair_seq` 的两台相机图）或单路 `/api/led/overlay`，
不会同时执行棋盘格检测；这样不会再出现 cam0 显示 pair 9464、cam1 显示 9466 的显示错位。

**极线视图不依赖 matches**：只要两台相机有候选点且内外参有效，就把另一台相机每个候选点
对应的极线画到当前去畸变图像上；每条极线/来源候选点使用同一种颜色，当前候选点按自身颜色
标记。左上角距离表列出每个候选点到所有极线的**最小距离**，绿色 `OK` 表示 ≤ 当前极线阈值，
橙色 `FAIL` 表示超阈值；`matched=0` 时也能直接看到候选关系为什么没配上。直线裁剪同时处理
水平、倾斜和接近竖直的极线，不会因为 `b≈0` 缺失。该视图只用可视化数据，不改变极线/三角化/
重投影/90/90/150 mm 的筛选条件。
定位运行时可点页面底部“匹配诊断”查看原始/去畸变像素、3×3 极线距离、各阶段通过数和最佳三边；
点“保存调试帧”把两台相机的原始 PNG、二值 PNG、检测叠加 JPG、`detections.json`、
`diagnosis.json`、`state.json` 写到 `captures/led_debug/<时间戳>/`，用于离线复现。

**连续调试录制**：点“开始录制”后，录制模块用独立采集线程轮询
`sync_service().recent_pairs()`，按 `pair_seq` 去重，把同步帧对交给一个有界队列；
写盘线程保存两台相机**原始灰度 PNG**（压缩等级 1），并在对应诊断可用后逐行追加
`frames.jsonl`。它不重新检测/匹配/三角化，也不新开相机。LED 服务处理完一帧时
`note_result(pair_seq, state, diagnostics)` 只登记该帧已有状态和完整匹配诊断
（极线距离矩阵、候选对、重投影、三边），图像与诊断按 `pair_seq` 对齐。
未被 LED 处理的同步帧对仍保存图像，JSON 中 `led_processed=false`、
`led_status="not_processed"`，不会借用上一帧结果。

目录结构：

```text
captures/led_recordings/YYYYMMDD_HHMMSS/
├── session.json   开始时间、相机信息、参数、相机映射、标定摘要、结束统计
├── frames.jsonl   每行一个同步帧对；含图像路径、pair 时间戳、led 诊断/未处理标记
└── frames/
    ├── 000001_cam0.png
    ├── 000001_cam1.png
    └── ...
```

网页显示已录制时长、已保存帧组、丢帧数、同步/LED/保存帧率和目录；状态来自
`/api/led/state` 的 `recording` 字段，刷新页面后可恢复。队列满时增加 `dropped`，
不阻塞定位线程。停止、Ctrl+C 退出或写盘失败时停止线程并更新 `session.json`；
写盘失败只结束录制并保留 `error` 原因，不影响实时定位。`captures/` 已被 Git 忽略。

**三维可视化**：复用现有 Z 向上 Canvas 场景，增加三个 LED 点、90/90/150 连线、几何中心、
中心 X/Y/Z 标签、历史轨迹和有效性状态；有效跟踪时从中心沿“底边中点 → L0”画橙色灯板方向箭头，
预测/丢失状态不画。相机模型和视锥体绘制尺寸为原来的 50%，但相机世界坐标、基线、光轴和
标定参数完全不变。鼠标视角状态不会被定位刷新重置。

**启动条件**：相机 0/1 必须 `streaming`；二维检测需先启动；三维定位还要求两台内参、
世界系外参存在、`orientation_confirmed=true`，且当前分辨率与内参图像尺寸一致。标定在
运行中变化时，服务会重置跟踪并重新加载；不满足条件则停止三维定位并显示具体原因。

**接口**（返回 JSON，叠加图为 JPEG）：

```text
GET  /api/led/state          当前检测/定位状态、LED、三边、中心、速度、轨迹、相机映射
GET  /api/led/params         默认值/共用值/相机覆盖/有效参数/保存路径
POST /api/led/params         保存参数（body: {params, overrides, camera_map}）
POST /api/led/params/reset   恢复默认
POST /api/led/detect/start|stop
POST /api/led/locate/start|stop
GET  /api/led/overlay?camera=0&view=detect|binary|raw|epipolar&zoom=1|2|4
GET  /api/led/overlay_pair   同一 pair_seq 的双相机叠加图（JSON + base64 JPEG）
GET  /api/led/diagnose       分阶段匹配诊断（两种相机映射）
POST /api/led/debug/save     保存原始图/二值图/检测/诊断 JSON
GET  /api/led/record/status  连续录制状态/统计/输出目录
POST /api/led/record/start|stop  开始/停止连续录制
```

**曝光/增益**：本机 LRCP G720P 是标准 UVC 设备，DirectShow 的 `IAMCameraControl` /
`IAMVideoProcAmp` 实测可读可写，而且**不需要启动第二路取流**：创建 filter、
QueryInterface 后直接 GetRange/Get/Set，Media Foundation 的 SourceReader 继续推流
（已验证设置后 `streaming` 不中断）。控件位于页面顶部各相机预览面板的“曝光/增益”行内，两台相机独立：
曝光范围 **-13..-1**（log2 秒，约 0.12–500 ms，步长 1，支持自动曝光），
增益 **0..63**（设备只支持手动）。每次设置都读回设备值，失败会显示错误，不会假装
成功。`GET/POST /api/cameras/controls` 返回范围、当前值、自动/手动能力和读回结果；成功设置
按 USB 设备实例路径保存到 `captures/calibration/camera_controls.json`，相机重新打开或服务
重启时自动恢复并读回验证（暂停/自动模式也会恢复），不再每 5 秒轮询设备属性。
原作者的 `helpers.py` / pseyepy 通路已从运行代码删除，源码保留在 `upstream/`。

### 6.6 多相机（2～4 台）统一采集、同步与定位

**相机身份**：`captures/calibration/camera_config.json` 保存逻辑编号 ↔ USB 设备实例
key（`camera_controls.device_key` 归一化）和每台相机的采集格式。采集、DirectShow 曝光/增益、
内参/外参、LED 参数和录制都按逻辑编号索引，因此始终指向同一物理相机。枚举顺序、设备名或
VID/PID 都不作为身份。相机离线时保留原编号和网页位置，其他相机不补位；重新连接后恢复原编号。
`confirmed` 只是网页上的绑定状态标记，可以采集和预览；**载入历史标定不校验设备
归属或 `confirmed`**（2026-12-07 起，旧标定文件没有设备信息时也不拦），相机与
标定的对应关系由用户手动保证。绑定操作直接放在网页顶部各相机面板内（面板底部“设备绑定”行：
设备名、状态、改绑下拉框、确认按钮）；未绑定设备在面板区末尾以带实时预览的卡片出现，
选中编号后卡片消失。可手动指定逻辑编号、互换两台设备的编号或解除绑定；绑定 key 找不到时
**不会自动接管**其它设备，必须人工指定。

**同步帧组**：`sync.py` 不再只维护一对指针，而是每台相机一个已消费指针，按主机单调时间戳
选“参与相机最多、组内跨度最小”的一组；组内跨度 = 最大−最小交付时刻，必须 ≤ `max_dt`
（默认 20 ms）。优先 4 相机，其次 3 相机、2 相机；某台断联/丢帧时自动降级，不固定等待
某台相机。四台相机各自 30 Hz、相位不同，只有相位差 ≤ 20 ms 时才会组成 4 相机帧组；
这是软件同步的物理限制。网页同步条显示组内跨度均值/P95/最大、分组率和帧组构成。

**外参**：`solve_rig_multi` 对每台相机独立 `solvePnP`（同一块固定板世界系），再对所有相机
联合 DLT 三角化 88 个角点做多视角一致性检查；`camera_pair` 仍记录第一对相机的相对位姿供
旧工具读取。验证 `validate_rig_multi` 对每个位置用当时有效的相机联合重建，分别给出各相机
重投影、间距、平面度和参与相机列表。

**LED 多视角定位**：任意相机对做极线筛选和双视角 DLT，再把其它相机中重投影一致的观测加入
同一 3D 假设并联合精化；每个 LED 可以使用不同的相机组合，不要求每台相机都看到三个 LED。
组合数量有上限（3D 候选最多 24，三角形搜索最多 12 个点），并强制同一相机的候选点不得
重复分配给不同 LED。输出中每个 LED 带 `observations`（相机、候选索引、重投影），状态里
`cameras_used` 给出实际参与定位的相机。

**去畸变视图**：`/api/led/overlay_pair?view=undistort` 与网页“显示 → 去畸变图像”按每台
相机自己的 K/D 输出，保持原始宽高比；没有内参时明确报错。该视图只用于观察，LED/棋盘格
检测仍使用原始灰度图，三角化时像素只去畸变一次。

**预览缓存**：MJPEG/snapshot 共用 `CameraWorker` 的最近 4 帧 JPEG 缓存，同一帧并发请求
只编码一次；无客户端时不编码。`/api/calib/live` 与 `/api/calib/live/info` 共用同一帧的
预览检测缓存（键按帧序号/板规格/精度区分），正式标定检测不走该缓存；LED 叠加图按
帧组、显示参数、参数版本和标定签名复用绘制/编码结果。

**性能**：取消了 `MAX_PROCESS_FPS=25` 的固定限频和固定 5 ms 休眠，LED 处理由新同步帧组
驱动，并统计 `groups_seen` / `groups_skipped`。检测器对单灯跳过不必要的粘连分离与灰度
峰值兜底，峰值质心改用 `bincount`；匹配的极线矩阵向量化，三角形组合有上限。实测：
单相机全图检测 4–11 ms、四相机匹配约 7 ms，四相机整体约 20–30 ms，处理频率约
20–35 组/s，会明确统计跳过的帧组（ROI 跟踪曾把单相机检测压到 1–2 ms，该机制已于
2026-11-26 移除，现在始终全图检测）。
录制写盘改为 4 线程并行 PNG 编码，四相机实测 30.4 组/s、100 s、0 丢帧。

### 6.7 LED 世界系外参（新主流程）

**从 2026-12-01 起，世界系外参主流程改为 LED 三点板**；旧的固定棋盘格 solvePnP
只在载入历史文件时保留兼容，网页外参区不再提供旧采集入口。

内参仍用固定棋盘格。LED 板为 **90/90/150 mm 等腰三角形**（钝角构型：底边 150、两腰 90，
顶角 112.9°、板面高 49.75 mm）：L0 是两条 90 mm 腰的公共顶点（150 mm 底边对顶点），
L1/L2 是底边端点（物理身份不可区分）。世界系取地面基准摆位：L0 为原点，
X 沿 L1→L2，Z 为板面法向朝相机/向上，Y = Z×X，单位米。统一约定
`X_cam = R @ X_world + t`。

**现场操作（2～4 台相机）**

1. 完成棋盘格内参并载入；确认所有相机 streaming、软同步分组率正常。
2. **单 LED 采集**：用不透明胶带/纸片遮住灯板另外两个 LED，只留一个可见。点
   「采集单 LED」，把灯板在相机前**三维空间**移动 10～20 次（左右/前后/高低都要变，
   不要只在地面同一平面移动；全部相机要能同时看到同一个亮点）。每次点一次采集。
   至少 5 个、建议 10～20 个有效摆位；**每个相机对至少 5 个共同观测**（世界外参行的
   共位表会显示每对 `N/5` 和还缺几个，缺的相机对优先补采）。
3. **三点板采集**：揭掉遮挡，恢复三个 LED。点「采集三点板」，把板放到不同位置/高度/
   倾斜角度，采集 6～10 次；每次至少 2 台相机能看到完整 3 个 LED。点阵不必人工排序。
   共位表的三点板一栏按每对 2 个显示覆盖缺口，它只是采集提示；求解硬门槛是至少 2 个
   有效板摆位且基准摆位有效。
4. **地面基准**：把板平放在地面世界原点处，点「采集地面基准」。这一次同时采集三点板并
   把它设为世界系基准；L0 即世界原点，X 沿 150 mm 底边。
5. **解 LED 外参**：点「解 LED 外参」。算法先用单 LED 求相机相对旋转/平移方向，再用
   三点板极线+三角化对应、三维底边识别 L0、90/90/150 恢复米制尺度，最后固定参考相机和
   板尺寸做联合 BA。首次解算方向未确认，只写会话结果，不覆盖跨会话最新外参。
6. **确认方向**：把可视化模式切到「世界坐标轴」，看 X 轴是否沿 150 mm 底边、Z 是否朝上；
   需要时勾「全局 180°」再解一次。确认后勾「已确认世界坐标轴方向」，会立即更新会话结果；
   若质量门槛通过，同时写入最新 `world_extrinsics.json`。
7. **独立验证**：把板挪到**未参与求解**的位置/高度，点「采集独立验证」若干次，再点
   「验证 LED 外参」。该步骤用已解相机位姿重新三角化，检查 90/90/150 三边和重投影；
   不通过不会覆盖已保存的最新外参。

**质量门槛与保存**：只有 `RMS <= 1.0 px`、最大三边误差 `<= 8 mm`、至少 3 个板摆位且
方向已确认时，才写入跨会话 `world_extrinsics.json`；否则只保存当前会话
`result_extrinsic.json` 并在返回中说明原因。LED 定位仍要求
`orientation_confirmed=true`，并校验内参/设备身份。

**接口**：

```text
POST /api/calib/led/single/capture      单 LED 摆位
POST /api/calib/led/board/capture       三点板摆位
POST /api/calib/led/base/capture        三点板并设为地面基准
POST /api/calib/led/validation/capture  独立验证摆位
POST /api/calib/solve/led               解 LED 外参（flip180 / orientation_confirmed）
POST /api/calib/led/confirm             写入/撤销方向确认
POST /api/calib/led/validate            独立几何验证
GET  /api/calib/extrinsic/overlay       世界坐标轴可视化（LED 结果时走 LED 投影）
```

**算法与测试**：`calibration/led_extrinsic.py`；分阶段合成测试
`python -m calibration.led_extrinsic_selftest`（T1–T8，24/24）。当前合成结果：无噪声
RMS ~0；0.05–0.4 px 噪声、随机点序、2–4 相机、10–20% 缺失时 RMS 0.04–0.49 px，
旋转 0.03–1.36°、相机中心 3–62 mm、基线 2.5–46 mm、尺度误差 ≤0.65%。这些是合成
数据，**不代表实机精度**。

### 6.5 网页版本与刷新

- `GET /api/version` 返回当前进程的 Git 短 SHA、分支、dirty 状态、启动时间和 PID；
  页面顶部 `#build` 显示该版本，不再写死字符串。
- 页面每 2 s 检查一次版本；若 `git_sha` 或 `started_at` 变化（服务重启/更新），显示
  “服务已更新，请刷新页面”与刷新按钮，**不会自动刷新**。
- API 始终同源，网页只由 3002 提供；不再保留旧 3001 后端或端口回退。
- `/preview`、`/api/version`、`/api/led/state`、`/api/led/overlay_pair` 使用 `no-store`；
  标定面板默认展开、页面初始化自动复用/创建会话；LED 状态 4 Hz，后台标签页降频；
  同步帧/参数变化才重新处理，避免重复三角化。

LED 专项自检：`python -m led.selftest`，**73/73 通过**（合成光斑、粘连分离、过曝拒绝、
细长反光过滤、极线匹配、90/90/150 mm 三角化、缺失/几何不一致、绕向一致性、
自动相机映射、卡尔曼预测/丢失、服务帧去重、同 pair 叠加图、matched=0 极线、水平/垂直
极线裁剪、局部放大、调试帧保存、连续录制 PNG/JSON 对齐与线程收尾、参数/单相机覆盖）。
标定自检：**169/169 通过**（包含多相机外参、身份绑定、LED UI/参数接口与版本接口检查）。
LED 外参分阶段自检：`python -m calibration.led_extrinsic_selftest`，**24/24 通过**。

---

## 7. 输出

### 7.1 会话目录

```
captures/calibration/
  intrinsics.json             最新有效内参（跨会话，两台相机合并保存）
  world_extrinsics.json       最新有效世界系外参（跨会话，含方向确认状态）
  led_params.json             红外 LED 检测参数（共用 + 相机覆盖 + 相机映射）
  camera_controls.json        每台 USB 设备上次成功设置的曝光/自动曝光/增益
  <会话>/
    session.json              板规格（含 world_frame）、相机、分辨率、坐标约定
    samples.json              每条样本：phase、角点、质量、有效性、失败原因、Δt
    img/<id>_cam0.png         原始灰度（未旋转未缩放未去畸变）
    overlay/<id>_cam0.png     角点叠加图
    result_intrinsic.json     内参中间结果（含 loaded_from 时可区分历史载入）
    result_extrinsic.json     solvePnP 外参中间结果（含逐帧抖动）
    result_validation.json    独立验证结果
    calibration.json          完整结果副本（save / CLI save 按需写入）

captures/led_debug/<时间戳>/   “保存调试帧”输出
  cam0_raw.png / cam1_raw.png          原始灰度
  cam0_binary.png / cam1_binary.png    当前参数下的二值图
  cam0_detect.jpg / cam1_detect.jpg    检测叠加图
  detections.json                      检测候选/拒绝原因/参数/帧对
  diagnosis.json                       两种相机映射的原始/理想像素、极线矩阵、阶段计数
  state.json                           服务完整状态（跟踪、三边、轨迹）

captures/led_recordings/<时间戳>/        连续录制输出
  session.json                         开始/结束时间、相机、参数、映射、标定摘要、统计
  frames.jsonl                         每个同步帧对一行（PNG 路径、时间戳、LED 诊断）
  frames/000001_cam0.png               原始灰度；同一帧号对应 cam1 和 JSON 行
  frames/000001_cam1.png
```

`intrinsics.json` 按相机分别保存 K、D、RMS、图像尺寸、有效样本数、覆盖比例、相机标识、
计算时间；计算失败的相机不会覆盖其中已有的有效条目。`world_extrinsics.json` 保存两台相机
的 R/t、三维位置、离地高度、`R_10/T_10`、基线、重投影、棋盘格/世界系定义、内参快照和
`orientation_confirmed`；未确认方向的结果也会保存，但不会被当作已确认配置。

`samples.json` 里 `phase` 取值：`intrinsic`（板移动）/ `extrinsic`（板固定）/ `validation`（板换位置）。

**路径约定**：数据基准目录是 `computer_code/`。默认会话根目录 `captures/calibration/`；
完整合并结果写在该会话目录的 `calibration.json`。界面与结果文件里的 `session.root` 使用项目
相对路径；内部读写时再解析成绝对路径，因此不依赖启动进程时的当前工作目录。旧会话里保存
的绝对路径仍可直接读取，历史采集目录不会被覆盖。

### 7.2 会话目录 `calibration.json`（schema v2）

顶层：`schema` / `version` / `created` / `session` / `cameras` / `board` / `world_frame` /
`image_convention` / `intrinsics` / `extrinsics` / `validation` / `data` / `caveats`。

`extrinsics` 里：

| 字段 | 含义 |
|---|---|
| `method` | `solvePnP (IPPE candidates + LM refine) per camera against one fixed board` |
| `world_frame` | 世界系定义（原点、三轴、手性、板面高、地面 Z） |
| `flip_cam` | 每台相机的 180° 开关 `{"0":bool,"1":bool}` |
| `orientation_confirmed` | 是否已人工用世界坐标轴可视化确认方向（几何无法自动判定） |
| `cameras.{0,1}.R_world_to_cam` / `t_world_to_cam_m` | 世界 → 相机 |
| `cameras.{0,1}.R_cam_to_world` / `t_cam_to_world_m` | 相机 → 世界 |
| `cameras.{0,1}.camera_centre_world_m` | 相机光心世界坐标 |
| `cameras.{0,1}.height_above_floor_m` | 离地高度（已加板面高） |
| `cameras.{0,1}.optical_axis_world` | 光轴方向 |
| `cameras.{0,1}.correspondence` | 自动选定的格点对应类别 |
| `R_10` / `T_10` / `T_unit` / `baseline_m` | 相机 0 → 1 相对位姿（兼容字段） |
| `consistency` | 三角化角点与已知世界点的三维偏差 |
| `stability` | 同一静止板多帧之间的位姿抖动 |

`calibration.json` 是**当前会话的完整结果副本**，由 `/api/calib/save` 或 CLI `save`
按需写入；标定流程本身不再自动生成任何全局兼容文件。旧版
`api/calibration/calibration.json` 的写入逻辑和默认回退读取均已移除。

下游取参数：

```python
from calibration.service import load_calibration, stereo_matrices
data = load_calibration("captures/calibration/<会话>/calibration.json")
K0, D0, K1, D1, R, T = stereo_matrices(data)    # 或 scaled_size=(640, 360)
```

`load_calibration(path)` 必须显式给路径；或调用
`GET /api/calib/matrices?size=640x360`（默认读取当前会话已保存的结果，也可用
`?path=` 指定文件）。

旧的 `camera-params.json`（320×320 占位参数）**保持原样未改**，新模块不读它。

---

## 8. 接口

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/calib/status` | 会话、样本计数（按 phase）、内外参状态、相机位姿摘要 |
| POST | `/api/calib/session` | 新建/打开会话（`cols/rows/square_mm/surface_height_mm`） |
| POST | `/api/calib/session/ensure` | 页面初始化幂等会话：已有复用，没有才创建（多标签页串行化） |
| POST | `/api/calib/capture/single` | 采一张单相机图（默认 intrinsic，判重 + 质量门限） |
| POST | `/api/calib/capture/extrinsic` | 采一张外参图（单相机兼容接口，固定板不判重） |
| POST | `/api/calib/capture/extrinsic-pair` | **采集双相机图片**：一对同步帧分别写入两台相机的 `extrinsic` 阶段 |
| POST | `/api/calib/capture/stereo` | 采一对同步帧（validation 用） |
| GET | `/api/calib/live?camera=0` | 角点检测可视化（JPEG） |
| GET | `/api/calib/extrinsic/overlay?camera=0&flip180=0` | **世界坐标轴可视化**（确认角点对应） |
| POST | `/api/calib/intrinsic` | 内参标定（含每相机区域覆盖率，成功后自动保存最新内参） |
| POST | `/api/calib/intrinsic/load` | **载入内参**：从 `intrinsics.json` 恢复 K/D，不重采/重算 |
| POST | `/api/calib/solve/extrinsic` | **外参标定（solvePnP）**，成功后自动保存最新外参 |
| POST | `/api/calib/extrinsic/load` | **载入世界坐标系外参**：校验后恢复三维位姿/基线 |
| POST | `/api/calib/extrinsic/invalidate` | 修改 180° 后作废旧外参与方向确认 |
| POST | `/api/calib/validate/rig` | 重新计算验证（复用已保存数据） |
| POST | `/api/calib/validate/capture` | **采集并验证三维精度**（采一对新帧 + 自动验证） |
| POST | `/api/calib/stereo` | stereoCalibrate 交叉校验（保留，网页不再入口） |
| POST | `/api/calib/save` | 写 `calibration.json` |
| GET | `/api/calib/result` · `/api/calib/matrices` | 查看结果 / 取矩阵 |
| GET | `/api/version` | 真实 Git 短 SHA、分支、dirty、启动时间 |
| GET/POST | `/api/cameras/controls` | 读/写 UVC 曝光、自动曝光、增益；按设备路径保存/恢复（见 6.4） |
| POST | `/api/cameras/controls/restore` | 手动恢复每台设备上次保存的曝光/增益 |
| GET | `/api/led/overlay_pair` · `/api/led/diagnose` | 同一帧对双相机叠加图 / 分阶段匹配诊断 |
| * | `/api/led/*` | 红外检测/定位状态、参数、启停、叠加图、调试保存（见 6.4） |

---

## 9. 自检（无相机也能跑）

```bat
cd Low-Cost-Mocap-main\computer_code\api
python -m calibration.selftest            :: 完整
python -m calibration.selftest --quick    :: 快速
python -m calibration.selftest --keep     :: 保留渲染图
```

用已知 `K/D/R/T` 按**真实畸变模型**逐像素反向渲染虚拟棋盘格（11×8 / 30 mm），再走正式代码
检测与求解，最后与真值比对。

最近一次标定自检：**156/156 通过**（`--quick` 与完整模式均通过）；LED 专项自检
`python -m led.selftest`：**73/73 通过**。合成数据（两台相机距板心
~1.8 m、基线 2032.78 mm）的代表性量级：

| 项目 | 结果 |
|---|---|
| 内参 fx 相对误差 | ~0.13% |
| 内参 RMS | ~0.07 px |
| solvePnP 重投影 | ~0.09 px |
| 三角化自洽（对已知世界点） | rms ~0.23 mm，max ~0.62 mm |
| 验证集网格间距误差（已修正为 mm） | mean ~0.17 mm，max ~1.1 mm |
| 验证集重投影 / 平面度 | ~0.06 px / ~0.18 mm |

除求解精度外，还覆盖了这些**流程**用例（全部用合成数据/假相机，不接硬件）：

- 代表位姿取重投影最好的那一帧，且一致性检查用**同一帧**的角点（防错配）
- IPPE 候选带物理合理性标记；选中解满足"相机在板面上方 + 角点全在前方"
- 自动格点对应不按误差挑选，仍报 `orientation_ambiguous`
- CLI `save` 端到端跑通（防重复定义/参数缺失）
- 重载会话能恢复 `result_intrinsic/extrinsic`；新增采集后旧外参被作废
- HTTP 采集（`/api/calib/capture/*`）用假相机验证；同一帧、同一同步帧对会被拒绝
- 内参区域覆盖率只统计本相机 `intrinsic` 样本，外参图不会混入；两台相机独立
- 一次同步采集把两张图分别写入相机 0/1 的 `extrinsic`，各 1 张即可 solvePnP；
  单帧时 `centre_std_m` 为 `None`
- 固定板外参/验证使用 0.1% 覆盖率下限，0.15% 的图被接受并带告警；内参仍要求 0.8%
- 「采集并验证三维精度」自动入库并计算，验证计数与外参/内参计数互不混算
- 汇总间距误差与逐位置结果单位一致（mm）；旧结果的米→毫米迁移幂等
- 网页包含三种可视化模式、三维视图/重置/俯视入口，旧的双目标定/覆盖检查/分散采集
  入口已移除
- 内参计算后自动写 `intrinsics.json`；新会话零样本执行 `load_intrinsics()` 可恢复两台 K/D，
  并标记 `source="loaded"` / `loaded_from`
- 无论是否确认方向都不再写全局兼容文件；确认后自动写 `world_extrinsics.json`，
  会话 `calibration.json` 可由 `save_result` / CLI `save` 生成，下游
  `load_calibration(path)`/`stereo_matrices`/`GET /api/calib/matrices` 正常
- 新会话载入内外参后基线/方向确认状态恢复；不兼容棋盘格、不兼容内参或缺失文件会被拒绝，
  且不清除当前有效结果
- 最新内参/外参文件写入失败时仍返回计算结果，并报告 `latest_error`/`save_errors`
- 修改 180° 后旧外参与方向确认被作废
- 网页已移除“查看结果 / 保存 calibration.json”，新增“载入内参 / 载入世界坐标系外参”
- LED 专项：分离三点、粘连两点/三点拆分、完全饱和不伪造、亚像素中心
- LED 专项：细长反光过滤、原始连通域保留
- LED 专项：极线匹配、世界系三角化、90/90/150 mm 三边、L0 识别、缺失检测、几何不一致、绕向一致
- LED 专项：卡尔曼匀速速度/位置、短时预测、超时丢失
- LED 服务：同一 `pair_seq` 不重复处理、新帧处理、二维叠加图、局部放大、调试帧保存
- LED 连续录制：开始/停止、PNG 与 JSON 帧号对应、tracking/lost/not_processed、线程和文件关闭
- LED 参数：共用参数/单相机分离覆盖可保存并恢复默认
- 版本接口返回 Git 版本；页面含版本横幅/刷新按钮；前后端同源且无旧 3001 回退

**这不是实机精度**：合成图没有镜头杂散光、板面不平、运动模糊、滚动快门和 USB 传输抖动。
实机必须自己采数据重跑。

---

## 10. 局限（必须如实转述）

1. **软件级同步**：帧对来自主机单调时钟最近邻配对，时间戳是帧交付时刻而非曝光中心。
   对静止标定板无影响，但**不能**声称硬件同步，也不能用于高速运动目标的亚毫秒三角化。
2. **画面四角的畸变是外推**：11×8、30 mm 的板在 1280×720 里相对较大，很难铺满四角。
   内参 RMS 好看不代表边缘可信，请看 `radius_coverage` 告警。若需要边缘精度，
   建议内参单独用一块更小格距的板。
3. **D2 对称**：整体 180° 只能人工确认（第 6 节）。
4. **常规针孔模型**：鱼眼镜头需换 `cv2.fisheye`，本模块不自动切换。
5. **世界系锚在板的那一次摆放上**：板挪走后世界系不变（这正是本意），所以板所在平面
   必须与你声明的 `surface_height_m` 一致，否则所有高度会整体偏移。
6. **三角化精度依赖基线/距离**：基线越短、目标越远，深度误差越大。验证请覆盖实际工作距离。
7. **三维视图是检查工具，不是测量结果**：网页里的三维场景由 Canvas 2D 透视投影绘制
   （不依赖联网或额外前端工程），相机位置/朝向/视锥体来自已求解的外参和内参，用于检查
   方向与几何关系；数值精度仍以 `calibration.json` 和验证指标为准。
8. **板面高是声明值**：默认 3 mm 只描述图案表面高于地面的高度，世界原点仍在图案表面；
   如果实际板面高与填写值不符，基于地面的高度会整体偏移。
9. **最新文件是“最近一次成功求解”**：`world_extrinsics.json` 会被下一次 solvePnP 覆盖
   （包括待确认结果）；`intrinsics.json` 按相机合并，某台失败不会覆盖该相机旧值。
   完整 `calibration.json` 只存在于会话目录，按需保存，不再维护全局兼容副本。
10. **载入外参需要匹配当前内参与板规格**：文件里保存了内参快照和棋盘格/世界系定义；
    重新计算内参、改板面高或换会话规格后，旧外参文件会被判为不兼容，必须重新 solvePnP。
11. **LED 等腰三角形底边端点不唯一**：L0 可由唯一的 150 mm 底边（最长边）确定，
    两条 90 mm 腰不可区分，L1/L2 是底边端点、物理身份不唯一；方向箭头表示
    “底边中点 → L0”，不是机器人航向。
    本版本不输出完整 6DoF，也不使用原作者的 droneIndex 规则。
12. **LED 检测参数需要按现场调整**：阈值、面积、峰值间距、模糊核与 LED 亮度/距离相关；
    光斑完全饱和或粘连到无法分出峰值时只会提示，不会伪造三点。1–2.5 m 是设计工作段，
    更远距离的质心噪声和误匹配风险会显著增加。
13. **曝光/增益的边界**：当前通过 DirectShow UVC 控制（而非 Media Foundation 属性）
    可以实时设置曝光/自动曝光/增益，已实测不打断 MF 取流；但不同 UVC 固件的范围、
    自动曝光行为和读回延迟可能不同。页面显示的 range 来自设备 `GetRange`，不是硬编码；
    若某台相机没有 `IAMCameraControl/IAMVideoProcAmp`，会明确显示“不支持”，不会出现
    无效滑块。增益在本机只支持手动，自动增益不可用。
14. **运动目标仍受软件同步限制**：LED 定位使用同步帧对，但两机曝光时刻仍有半帧级
    不确定度；静止或低速目标可用，高速运动必须另行评估或做硬件同步。
15. **相机枚举顺序不是身份**：两台相机同名，重启/换 USB 口后实时 0/1 可能与标定
    0/1 互换。LED 服务会自动判别并锁定映射；如果两路都没有足够正深度/重投影候选，
    会保留上一映射并报 `lost/insufficient_detections`，不会在两个错误编号间跳变。
16. **同步统计分“累计”和“最近 300 事件”**：启动/相机重开、DirectShow 控制刚设置后
    可能有短暂丢帧，累计值会保留历史；实时状态请看 `recent` 和每路帧间隔。
    本机帧间隔均值约 33.3 ms、P95 可到 ~48 ms（USB 调度抖动），20 ms 配对阈值下
    偶发丢帧属于流式配对行为，不代表曝光设置失败；不要靠清零统计或放宽阈值掩盖。
17. **自动会话不会清空结果**：页面初始化调用 `/api/calib/session/ensure`，已有会话
    直接复用；没有才创建。服务重启后内存里的会话/结果会重新建立，最新内外参仍在
    `intrinsics.json` / `world_extrinsics.json`，需要点“载入内参 / 载入世界坐标系外参”
    恢复；载入外参只更新内存与最新外参文件，不再生成全局兼容文件。

---

## 11. 与原作者旧动捕代码的差异（历史记录）

原作者基于 pseyepy / PS3 Eye、Flask-SocketIO 3001 和 ESP32 的链路已从本仓库运行代码中删除，
完整源码见 `upstream/`。下表路径均指 upstream 原项目，只用于解释为什么新标定结果不能直接
套进旧图像流水线：

| upstream 位置 | 问题 |
|---|---|
| `helpers.py:79` | `np.rot90(frames[i], k=rotation)` 旋转图像，新 K 不适用 |
| `helpers.py:80` | `make_square()` 补边成方图，**主点被平移但 K 没改** |
| `helpers.py:81` | `cv.undistort()` 用旧 320×320 占位参数，对 1280×720 无效 |
| `helpers.py:82` | 去畸变后 `GaussianBlur`，会改变角点几何（标定链路没这一步） |
| `helpers.py:238-244` | `projectPoints(..., np.array([]))` 忽略畸变，仅在输入图已去畸变时自洽 |
| `helpers.py:314` / `361` | `P = intrinsic_matrix @ RT` 用旧 K，与当前分辨率不匹配 |
| `index.py:274` | `cv.sfm.essentialFromFundamental` 需 opencv-contrib，当前环境 `has sfm: False` |
| `index.py:266-297` | 旧外参对每对相机都取 `get_camera_params(0/1)`，四相机会用错内参 |

结论：下游请以当前会话 `calibration.json` 为唯一来源，并遵守“原始 1280×720 未旋转、未补边、
未去畸变”的约定；不要复用 upstream 旧流水线。
