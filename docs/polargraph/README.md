# Polargraph 运动学与网格标定

`Polargraph` 是给双绳悬挂绘图机（polargraph / 墙面绘图机）用的运动学，带固件内标定。它和老的 `WallPlotter` 是两个独立的类，互不影响。

和 `WallPlotter` 相比，`Polargraph` 多了这些：

- 每根绳单独建模：`L = c + a·m + b·1e-6·m²`。两根绳的 mm/圈可以不一样，多层绕线时还可以加二次项。
- 画布相对出线点可以有旋转角 θ，所以两个出线点**不需要等高**，画布也不需要水平。
- 3×3（或任意 N×M）网格标定，Levenberg–Marquardt 最小二乘求解在固件里完成，带自动验收和诊断。
- 开机先进入"未定位"状态，点动到参考点后发一条 `$Cal/Ref` 就能恢复定位。
- 工作区限位：直线、圆弧和点动都会被限制在网格范围内（加上 `work_margin_mm`）。

---

## 1. 坐标约定

```
 左出线点 (0,0) ●───────────── D ─────────────● 右出线点 (D,0)      ← 出线点坐标系，Y 朝上
               \                             /
                \                           /
         #1 ●────────── #2 ●─────────── #3 ●        ← 网格点编号：蛇形，从左上角开始
            │              │               │
         #6 ●────────── #5 ●─────────── #4 ●
            │              │               │
         #7 ●────────── #8 ●─────────── #9 ●
            ↑
   G-code 原点 (0,0)：网格左下角，X 向右，Y 向上
```

- **G-code 坐标（MPos）就是画布坐标**：原点在网格左下角，X 向右，Y 向上。
- `origin_x_mm` / `origin_y_mm` 是网格左下角相对**左出线点**的位置，Y 向上为正，所以 `origin_y_mm` 是负数。
  例：左下角在左出线点右边 150 mm、下面 1000 mm，就写 `origin_x_mm: 150`、`origin_y_mm: -1000`。
- 标定拟合出来的参数是一组整体自洽的数，单个值（比如 `anchor_distance_mm`）**不代表真实物理尺寸**。

---

## 2. 上机前准备

1. **电机方向**：两个电机都必须是**正方向 = 放线**（绳变长）。方向不对时，在对应的 `direction_pin` 后加 `:low`。
   检查方法：点动 `$J=G91 Y-20 F500`（向下），两根绳都应该放长。如果有一根绳反而收紧，就把那个电机的方向反过来。
2. **steps_per_mm**：按名义卷径填，例如 `200 步 × 16 细分 ÷ (π × 25 mm) = 40.74`。不需要很准，标定会给两根绳分别拟合比例 a。
3. **保持电机上电**：设置 `stepping: idle_ms: 255`。电机一旦释放，笔就会掉下来，位置随之丢失。
4. **粗测初值**（卷尺量到 ±5% 以内就够）：`anchor_distance_mm`、`origin_x_mm`、`origin_y_mm`。
5. **网格**：设置 `grid_cols`、`grid_rows`、`grid_pitch_x_mm`、`grid_pitch_y_mm`，让网格覆盖整个绘图区。网格尺寸必须准确，因为它是唯一的长度基准。
6. **参考点**：`ref_x_mm` / `ref_y_mm`，默认是左上角网格点。也可以设成画布上一个固定标记。

完整示例见 [`example_configs/polargraph_esp32.yaml`](../../example_configs/polargraph_esp32.yaml)。

---

## 3. 首次标定

开机时固件假定笔在参考点。所以开机前最好把笔放在参考点附近，这样 `$Cal/Goto` 的预测位置会比较接近。

```
$Cal/Start                 开始标定，清空已记录的点
$Cal/Goto                  点动到下一个未记录的网格点（按当前粗略模型预测）
$J=G91 X0.1 F100 ...       用小步长点动，把笔尖精确对准网格点（可以轻落笔，或者换针尖）
$Cal/Record                记录两电机当前位置，自动跳到下一个点
...                        对 9 个点重复 Goto → 对准 → Record
$Cal/Solve                 求解（auto：先 8 参数；RMS > cal_rms_limit_mm 时启用 b，改用 10 参数）
$Cal/Apply                 应用参数。当前位置随即视为已定位，可以直接画图
$Cal/Save                  把参数写回配置文件（原文件另存为 config.yaml.bak）
```

`$Cal/Solve` 的输出示例：

```
Point     dx       dy      error (mm)
#1  0.047  0.089  0.101
#2  -0.139  -0.005  0.139
...
#9  -0.140  -0.136  0.195
Fitted parameters:
  anchor_distance_mm: 1202.3476  origin_x_mm: 153.9258  origin_y_mm: -1014.1224  rotation_deg: 0.91959
  left_c_mm: -40.0555  left_a: 1.012411  left_b: 0.0000
  right_c_mm: -53.6069  right_a: 0.991662  right_b: 0.0000
[MSG:INFO: 8-parameter fit, 9 iterations: RMS 0.193 mm, max 0.319 mm at point #4]
[MSG:INFO: ACCEPTED. Send $Cal/Apply to use it, then $Cal/Save to store it]
```

### 验收与诊断

| 结果 | 含义 / 处理 |
|---|---|
| `ACCEPTED`，RMS ≈ 对点误差（0.2–0.4 mm） | 正常，`$Cal/Apply`、`$Cal/Save` |
| `8-parameter RMS ... enabled the quadratic term` | 8 参数超限，已自动改用 10 参数（多层绕线） |
| `NOT ACCEPTED: Point #k does not fit the others` | 去掉第 k 点后其余点能通过：重新对准该点，再发 `$Cal/Goto=k`、`$Cal/Record=k`、`$Cal/Solve` |
| `NOT ACCEPTED: Errors are large at most points` | 普遍超差：检查丢步、绳在卷筒上打滑、出线点松动 |
| 警告 `fitted a differ by more than 10%` | 两根绳的比例差太多：检查卷径和 steps_per_mm |
| 警告 `poorly conditioned` | 网格太小或太偏，应覆盖整个绘图区 |

确实要用一个没通过验收的结果时，可以发 `$Cal/Apply=force`。

也可以强制指定模型：`$Cal/Solve=8` 或 `$Cal/Solve=10`。

---

## 4. 开机快速复位

前提：两次上电之间**没有手动倒线或重新绕线**。

```
（开机后显示 "position not referenced"，此时画图指令会触发报警）
$J=...                     点动，把笔尖对准参考点
$Cal/Ref                   声明笔在参考点：按模型重设两电机位置，允许画图
```

- 开机前就把笔停在参考点的话，开机后直接发 `$Cal/Ref` 即可。
- 用别的已知点复位：`$Cal/Ref=x,y`（画布坐标）。
- 如果确定每次开机笔都在参考点，可以设 `referenced_at_boot: true` 跳过这一步。这和 WallPlotter 的行为一样，但不推荐。
- 未定位时，只动 Z 的指令（抬笔、落笔）可以执行；动到 X/Y 的 G0/G1/G2/G3 会触发 Soft Limit 报警，复位（Ctrl-X）后才能继续。

复位只改电机位置的编号，不改任何标定参数，所以用不用二次项 b 都一样。

---

## 5. 何时重新标定

- 更换或移动画布、出线点或电机支架。
- 手动倒线、重绕线、换线。
- 快速复位后画出的图有系统性偏差。

---

## 6. 命令参考

点号从 1 开始，按蛇形顺序，从左上角起。

| 命令 | 作用 |
|---|---|
| `$Cal/Start` | 进入标定模式，清空已记录的点 |
| `$Cal/Goto[=n]` | 按当前模型点动到第 n 点（默认：下一个未记录的点），速度为 `cal_feed_mm_per_min` |
| `$Cal/Record[=n]` | 记录当前电机位置为第 n 点（默认：下一个未记录的点） |
| `$Cal/Record=n,左,右` | 直接填入电机位置（手工录入、调试用） |
| `$Cal/Delete=n` | 删除第 n 点 |
| `$Cal/Points` | 列出网格点、已记录数据，求解后还会显示每点误差 |
| `$Cal/Solve[=auto\|8\|10]` | 求解并输出报告（不会自动应用） |
| `$Cal/Apply[=force]` | 应用求解结果 |
| `$Cal/Abort` | 退出标定模式，模型保持不变 |
| `$Cal/Save` | 把当前配置写回配置文件，原文件另存为 `.bak` |
| `$Cal/Export[=文件]` | 打印已记录的点，并写成 CSV（默认 `polargraph_cal.csv`） |
| `$Cal/Import[=文件]` | 从 CSV 读回记录点，进入标定模式；应用后需要再做一次 `$Cal/Ref` |
| `$Cal/Ref[=x,y]` | 声明笔在参考点（或 x,y），设定位置，允许画图 |
| `$Cal/Show` | 显示状态（是否已定位、是否在标定中）、电机位置和模型参数 |

标定模式下，或者还没定位时，点动不受工作区限制，只检查目标是否在模型可达范围内。已定位之后，点动会被钳制在工作区内。

---

## 7. 配置项

全部位于 `kinematics: Polargraph:` 下。

| 配置项 | 默认值 | 说明 |
|---|---|---|
| `left_axis` / `right_axis` | 0 / 1 | 驱动左/右绳的轴（只能是 0=X 或 1=Y） |
| `segment_length_mm` | 1.0 | 直线分段长度 |
| `anchor_distance_mm` | 1000 | D，出线点间距（初值用卷尺量，之后由拟合给出） |
| `origin_x_mm` / `origin_y_mm` | 100 / -1000 | 网格左下角相对左出线点的位置，Y 向上 |
| `rotation_deg` | 0 | 画布旋转角 θ（拟合） |
| `left_c_mm` `left_a` `left_b` | 0 / 1 / 0 | 左绳模型 `L = c + a·m + b·1e-6·m²`，b 的单位是 mm/(m 电机行程)² |
| `right_c_mm` `right_a` `right_b` | 0 / 1 / 0 | 右绳模型 |
| `grid_cols` / `grid_rows` | 3 / 3 | 网格列数 / 行数（2–20） |
| `grid_pitch_x_mm` / `grid_pitch_y_mm` | 300 / 300 | 网格间距 |
| `work_margin_mm` | 0 | 允许画到网格外的距离（模型只在网格内验证过，不宜设大） |
| `ref_x_mm` / `ref_y_mm` | 左上角网格点 | 参考点 |
| `referenced_at_boot` | false | 开机时直接视为已定位 |
| `cal_feed_mm_per_min` | 1000 | `$Cal/Goto` 的速度 |
| `cal_rms_limit_mm` | 1.0 | 验收阈值 |

---

## 8. 离线工具

- `tools/polargraph_calib.py`：模型和求解器的 Python 参考实现（依赖 numpy），可以对 `$Cal/Export` 导出的 CSV 离线求解，和固件结果对照：
  ```bash
  python3 tools/polargraph_calib.py solve polargraph_cal.csv --grid 3x3 --pitch 400 300 --anchor-distance 1200 --origin 150 -1000
  ```
- `tools/polargraph_sim_test.py`：在 Linux 模拟器上跑完整的端到端流程。脚本模拟一台参数未知的"真实机器"和操作员，覆盖标定、验收、保存、断电重启、`$Cal/Ref`、离群点诊断，并检查画图精度：
  ```bash
  pio run -e linux_x86_64
  python3 tools/polargraph_sim_test.py               # 3×3，线性模型
  python3 tools/polargraph_sim_test.py --quadratic   # 多层绕线（10 参数）
  python3 tools/polargraph_sim_test.py --grid 5x4
  ```
- 单元测试：`pio test -e tests`（`FluidNC/tests/test_unit/PolargraphTest.cpp`）。

---

## 9. 已知局限

- 模型**只在网格覆盖范围内有效**，不能外推。所以工作区默认就是网格范围。
- 拟合不了的误差源：绳的弹性伸长、卷筒偏心（每圈一次的周期误差）、丢步。
- 没有归零开关。如果运动中途急停或复位，步数可能丢失，这时要重新 `$Cal/Ref`。
- 想再提高精度，可以把网格加密到 5×5，或者在对点上下功夫，这比往模型里加参数更有效。

---

## 10. 本 fork 裁掉的功能

为了给 4 MB Flash 的 ESP32 留出空间，固件编译时排除了绘图仪用不到的功能。wifi 固件因此从 99.7% 降到 94.5%，约多出 100 KB 可用空间。源码仍然保留在仓库里，方便以后合并上游更新。如果需要哪项功能，删掉 `platformio.ini` 里 `[polargraph_trim]` 对应的那一行即可。

| 排除的功能 | 说明 |
|---|---|
| VFD（Modbus 变频器）、0-10V、BESC、DAC、H 桥、等离子主轴 | CNC 主轴驱动。保留了 `NoSpindle`、PWM、Laser、OnOff、Relay，足够驱动抬笔继电器或激光头 |
| CoreXY、Midtbot、ParallelDelta、WallPlotter 运动学 | 保留默认的 Cartesian；WallPlotter 已被 Polargraph 取代 |
| Dynamixel2 舵机 | 总线型智能舵机。普通舵机抬笔用 `rc_servo` |
| ESP-NOW 无线手柄 | `$ESPNow/...` 命令 |
| `$HTTP/Command` | 从 G-code 里发 HTTP 请求 |

`FluidNC/docs/config_items.yaml` 等配置文档仍然列出了这些配置项。配置文件里如果用到它们，开机时会报配置错误 `Ignored key ...`，这一段配置会被忽略。
