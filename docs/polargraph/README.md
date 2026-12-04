# Polargraph 运动学与网格标定

`Polargraph` 是给双绳悬挂绘图机（polargraph / 墙面绘图机）用的运动学，带固件内标定。它和老的 `WallPlotter` 是两个独立的类，互不影响。

和 `WallPlotter` 相比，`Polargraph` 多了这些：

- 每根绳单独建模：`L = c + a·m + b·1e-6·m²`。两根绳的 mm/圈可以不一样，多层绕线时还可以加二次项。
- 画布相对出线点可以有旋转角 θ，所以两个出线点**不需要等高**，画布也不需要水平。
- 3×3（或任意 N×M）网格标定，Levenberg–Marquardt 最小二乘求解在固件里完成，带自动验收和诊断。
- 开机先进入"未定位"状态，点动到参考点后发一条 `$Cal/Ref` 就能恢复定位。
- 工作区限位：直线、圆弧和点动都会被限制在网格范围内（加上 `work_margin_mm`）。
- 固件内置专用网页 `http://<控制器地址>/polargraph`：标定向导、点动、上传并运行 G-code（见第 3 节）。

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
   工作区（网格加上 `work_margin_mm`）必须整个落在两个出线点之间、出线点连线下方。超出两个出线点的位置，有一根绳会松弛，笔不再停在模型算出的位置。这样的配置开机时会给出警告，`$Cal/Setup` 会拒绝，求解结果也不会通过验收。
6. **参考点**：`ref_x_mm` / `ref_y_mm`，默认是左上角网格点。也可以设成画布上一个固定标记。

完整示例见 [`example_configs/polargraph_esp32.yaml`](../../example_configs/polargraph_esp32.yaml)（通用 ESP32 板）和 [`example_configs/polargraph_yboard.yaml`](../../example_configs/polargraph_yboard.yaml)（Yboard：X/Y 驱动槽接左/右绳电机，GPIO4 接抬笔舵机，带 SD 卡）。

---

## 3. 网页操作（/polargraph）

固件里内置了一个 Polargraph 专用页面。浏览器打开 `http://<控制器地址>/polargraph`，地址和端口与原有 WebUI 相同。页面编进了固件，不需要另外上传文件；它和原有 WebUI 互不影响，可以同时打开。手机上也能用。

页面通过 WebSocket 连接控制器。下面列出页面各部分：

- **顶栏**：连接状态、机器状态、是否已定位、当前坐标，以及暂停 / 继续 / 停止 / 解锁按钮。
- **左侧画布**：
  - 显示网格点（已记录的为绿色）、工作区（虚线）、参考点（菱形），以及笔的位置和两根绳。
  - "全貌"视图会把出线点一起显示出来。
  - 勾选"点击画布移动到该处"后，在画布上点一下，笔就会先抬起再移过去。
- **右侧四个标签页**：

| 标签 | 内容 |
|---|---|
| 控制 | 点动（步长 0.1–100 mm，键盘方向键也可以）、抬笔 / 落笔、移动到指定坐标、前往参考点 / 原点、当前模型参数 |
| 标定 | 标定向导，见下 |
| 绘图 | 选择 G-code 文件后预览轨迹，并检查是否超出工作区；上传到 SD 卡或内部 Flash 并开始；显示进度，可以暂停、继续、停止；列出卡上的文件，可以预览或直接运行 |
| 终端 | 命令行和日志；页面设置（抬笔 / 落笔命令、点动速度、画十字速度），保存在浏览器里 |

标定向导分四步，和第 4 节的命令流程一一对应：

1. **设置**：填写下面这些量，点"应用"发送 `$Cal/Setup`，只改运行中的参数，不改配置文件。
   - 网格：列数、行数、间距。
   - 出线点间距 D。
   - 左上角网格点相对左出线点的水平 / 垂直距离。
   - 工作区边距。

   勾选"清除已有标定"会把两根绳的模型恢复为名义值，并把旋转归零。
2. **采点**：
   1. 点"开始标定"。
   2. 对每个目标点：点"前往"（`$Cal/Goto`），用点动把笔尖对准网格标记，再点"记录"（`$Cal/Record`）。记录后自动跳到下一点。

   点画布上的网格点可以切换目标，也可以删除某个点重采。"导入上次导出的数据"会读回 `$Cal/Export` 存下的数据，直接进入求解。
3. **求解**：
   - 可选自动、8 参数或 10 参数。
   - 结果显示是否通过验收、RMS、最大误差，以及各点误差表。点表里一行，就跳回该点重新采集。
   - 画布上用放大的箭头画出每点的残差。
   - "应用新参数"相当于 `$Cal/Apply`。没通过验收时，按钮变成"仍然应用（不推荐）"。
4. **保存**：
   - "保存到配置文件"即 `$Cal/Save`。
   - "导出采点数据"即 `$Cal/Export`。
   - "画十字"在每个网格点上画一个小十字，最后回到参考点，用来目测检查标定结果。

还没定位时，页面顶部会给出提示和"设为参考点"按钮（`$Cal/Ref`）。

**停止**的顺序是：先暂停（feed hold）；等机器停稳，再复位；最后抬笔。停下前步数不会丢，所以停止后仍然保持定位。

**绘图任务运行时**：
- 点动、抬落笔和上传按钮会被锁住。
- 终端里输入的命令会排队，等任务结束后才执行，因为控制器在任务结束前不接受同一连接上的新命令。

页面源码在 `tools/polargraph_ui/polargraph.html`。改完后运行 `python3 tools/polargraph_ui/embed.py`，重新生成 `FluidNC/src/WebUI/PolargraphPage.h`（gzip 压缩后约 21 KB），然后重新编译固件。CI 会检查这两个文件是否一致。

本 fork 的 CI 不会自动运行，需要到 GitHub 的 Actions 页面手动触发（Run workflow）：

- **FluidNC Continuous Integration**：检查和测试。
- **FluidNC Release Builder**：输入版本号后编译全部固件，结果放在一个**草稿 release** 里，不会发布，也不会推送到上游的 fluidnc-releases。确认没问题后，可以在 Releases 页面手动发布。

---

## 4. 首次标定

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

## 5. 开机快速复位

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

## 6. 何时重新标定

- 更换或移动画布、出线点或电机支架。
- 手动倒线、重绕线、换线。
- 快速复位后画出的图有系统性偏差。

---

## 7. 命令参考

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
| `$Cal/Setup=键=值,...` | 修改网格和几何初值（只改运行中的参数，`$Cal/Save` 后才写入文件），见下 |
| `$Cal/Json` | 用一行 JSON 输出状态、网格、模型、已记录的点和上次求解结果（供网页使用） |

`$Cal/Setup` 的键：

- 网格与工作区：`cols` `rows` `pitch_x` `pitch_y` `margin`。
- 几何：`D` `ox` `oy` `rotation`（度），对应 `origin_x_mm` / `origin_y_mm` / `rotation_deg`。
- 其他：`ref_x` `ref_y` `feed`。
- `reset=1`：绳模型恢复名义值。

例如：`$Cal/Setup=cols=4,rows=3,pitch_x=250,pitch_y=250`。

修改规则：

- 只在空闲或报警状态下可用。
- 新的工作区和参考点必须在模型可达范围内，否则整条命令被拒绝，什么都不改。
- 改了网格，已记录的点会清空。
- 改了模型（D、原点、旋转或 `reset`），会回到未定位状态。
- 参考点原来在左上角网格点，又没有给出 `ref_x` / `ref_y` 时，参考点跟着新网格的左上角走。

标定模式下，或者还没定位时，点动不受工作区限制，只检查目标是否在模型可达范围内。已定位之后，点动会被钳制在工作区内。

---

## 8. 配置项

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

## 9. 离线工具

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
- `tools/polargraph_ui/ui_sim_test.js`：用无头浏览器在模拟器上操作网页，走一遍完整流程：设置、定位、逐点采集、求解、应用、保存、画十字，以及上传 G-code 并运行、暂停、继续、停止。需要 Node 和 playwright：
  ```bash
  pio run -e linux_x86_64
  node tools/polargraph_ui/ui_sim_test.js               # 加 --quadratic 测 10 参数，--shots 目录 保存截图
  ```
- 单元测试：`pio test -e tests`（`FluidNC/tests/test_unit/PolargraphTest.cpp`）。

---

## 10. 已知局限

- 模型**只在网格覆盖范围内有效**，不能外推。所以工作区默认就是网格范围。
- 拟合不了的误差源：绳的弹性伸长、卷筒偏心（每圈一次的周期误差）、丢步。
- 没有归零开关。如果运动中途急停或复位，步数可能丢失，这时要重新 `$Cal/Ref`。
- 想再提高精度，可以把网格加密到 5×5，或者在对点上下功夫，这比往模型里加参数更有效。

---

## 11. 本 fork 裁掉的功能

为了给 4 MB Flash 的 ESP32 留出空间，固件编译时排除了绘图仪用不到的功能。wifi 固件因此从 99.7% 降到 94.5%，约多出 100 KB 可用空间；加入 `/polargraph` 网页后为 96.4%。源码仍然保留在仓库里，方便以后合并上游更新。如果需要哪项功能，删掉 `platformio.ini` 里 `[polargraph_trim]` 对应的那一行即可。

| 排除的功能 | 说明 |
|---|---|
| VFD（Modbus 变频器）、0-10V、BESC、DAC、H 桥、等离子主轴 | CNC 主轴驱动。保留了 `NoSpindle`、PWM、Laser、OnOff、Relay，足够驱动抬笔继电器或激光头 |
| CoreXY、Midtbot、ParallelDelta、WallPlotter 运动学 | 保留默认的 Cartesian；WallPlotter 已被 Polargraph 取代 |
| Dynamixel2 舵机 | 总线型智能舵机。普通舵机抬笔用 `rc_servo` |
| ESP-NOW 无线手柄 | `$ESPNow/...` 命令 |
| `$HTTP/Command` | 从 G-code 里发 HTTP 请求 |

`FluidNC/docs/config_items.yaml` 等配置文档仍然列出了这些配置项。配置文件里如果用到它们，开机时会报 `Ignored key ...`，机器进入配置报警（ConfigAlarm）状态，不能运动，要先把配置文件里的这些项删掉。
