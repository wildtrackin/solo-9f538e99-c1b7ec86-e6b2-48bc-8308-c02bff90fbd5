# 滑动轴承供油槽角度选型系统

给定滑动轴承展开域上的 Reynolds 方程与供油槽/空化边界，自动扫描供油槽中心角
**θg**，求出“至多 6 个工况全部满足载荷平衡且最小膜厚不低于下限”的 **θg 可行角度集合
（可能为若干段圆弧）**；网页可任选 θg 查看每个工况的偏心率 ε、姿态角 β、峰值压力与
破裂区范围，并保存选定槽位、在工况修改后自动标记失效槽位及致因工况，重启后保留状态。

- 求解核心：**C++17 共享库 `libbearing.so`**（C/JSON ABI，无第三方依赖），附 CLI。
- 选型页：Python 标准库 HTTP 服务 + 原生 HTML/JS/CSS（无构建步骤、无外部 CDN）。
- 启动方式：**`docker compose up --build`** 后打开 <http://localhost:8080>。
- 数值校验：26 项端到端检查全部通过；独立 numpy/红黑 SOR 参考求解器与 C++ 结果一致到
  ~1e-9；网格加密一倍后端点变化 ≤ 0.5°；6 工况分析在 2 CPU 配额下约 22 s（多核约 11 s）。

---

## 1. 物理模型与约定

轴承展开坐标 θ∈[0, 2π)、z∈[−0.5, 0.5]。**θ=0 为正上方，沿转动方向增大**（θ=π 为正下方）。

膜厚：

```
h(θ) = 1 − ε·cos(θ − β)
```

稳态 Reynolds 方程（与题面完全一致，无量纲）：

```
∂θ( h³ ∂θp ) + ∂z( h³ ∂zp ) = 6 U ∂θh
```

边界与约束：

- 两端 z=±0.5：`p = 0`；
- 供油槽：中心角 θg，周向角距 ≤ 0.1 rad（周期环绕）且 |z| ≤ 0.3 的矩形区域内
  `p = 0.05`（Dirichlet）；
- 全场无负压；破裂（空化）区 `p = 0`，且破裂边界上压力梯度连续——按 Swift–Stieber
  条件处理为非负障碍互补问题，用**主动集 + Jacobi 预条件共轭梯度（CSR）**求解，
  主动集含“负压力加入空化集 / KKT 乘子释放”的迭代；
- 力的方向约定：压力对**轴颈**的合力为 `F = −∫∫ p (sinθ, cosθ) dθ dz`
  （θ=0 在正上方，径向基 `e_r=(sinθ, cosθ)`；压力对轴颈为向内作用）。
  竖直向下载荷 W 的平衡条件为 `F_x = 0, F_y = W`，即原始径向积分满足
  `I_x = ∫p sinθ = 0`、`I_y = ∫p cosθ = −W`。
- 可行性：存在 ε≤ε_cap = min(0.95, 1−h_min) 与 β 使相对残差
  `‖(I_x, I_y+W)‖ / W ≤ 1e-6`（交付求解器内部目标更严，实际残差常为 1e-12 量级）。

> 说明：题面未显式给出力积分的符号；本交付采用“油膜力作用于轴颈、与向下载荷反向”的
> 物理约定，因此竖直承载解的最小膜厚角 β 位于下方附近（默认工况约 219°，含姿态偏角）。

## 2. 算法与性能

对每个工况独立处理，C++ 内部用有界线程池并行（线程数默认取 cgroup CPU 配额与
`hardware_concurrency` 的较小值，本机容器 `cpu.max=200000/100000` 时自动用 2）：

1. **粗网格续算扫描**（默认 180×31，θ 步长 1°）：在 θg=0 用廉价 β 扫描 + 有种子
   Newton 得到稳健初值；随后沿 θg 连续跟踪 (ε,β)，使用持久化热压力/空化场与复用
   Jacobian 的阻尼 Newton，每点通常 2–4 次压力求解。
2. **候选窗口**：由粗网格 margin `ε−ε_cap` 的符号跨越与近界带（0.02）确定需要细查的
   圆周窗口（自动合并跨 0° 的环）。
3. **中网格窗口筛查**（默认 240×41，步长 3–5°）：细跟踪 margin 曲线，定位符号变号括号。
4. **生产细网格二分端点**（默认 480×81，二分至 0.05°）：每个探针用粗轨道种子 +
   单次阻尼 Newton + 共享热状态的细网格 margin 求值。
5. **弧交集**：逐工况得到圆周可行弧（start + length，支持跨 0°），所有工况弧取交集
   得到并集可行段；段中点再在细网格复核可行性。
6. **任选 θg 详情**（`/api/inspect`）：在 480×81 上做高精度 (ε,β) Newton（目标
   1e-9），返回 ε、β、F、峰值压力、连通破裂区（圆弧 + z 范围）与可选降采样压力场。

计时（本机 2 CPU 配额、6 个工况、默认网格）：`/api/analyze` 端到端约 **22–24 s**；
带轨道种子的 2 工况 inspect 约 **0.8 s**（无种子全局启动约 6 s）。Docker 在多核宿主机
上 6 工况并行，analyze 约等于最慢单工况（约 11–17 s），满足 30 s 要求。

## 3. 目录结构

```
/workspace
├── Dockerfile	            # 多阶段：gcc:12 构建 C++ 库 → python:3.11-slim 运行
├── docker-compose.yml      # 一键启动选型页（端口 8080，./data 持久化）
├── .dockerignore
├── README.md
├── cpp/
│   ├── CMakeLists.txt      # 可选的 CMake 构建（库 + 静态库 + CLI）
│   ├── include/bearing/bearing.h   # 公共 C/JSON ABI
│   └── src/
│       ├── bearing_core.hpp/.cpp    # 数值核：Reynolds/空化/Newton/扫描/弧交集
│       ├── bearing_api.cpp          # JSON 请求/响应 ABI
│       ├── json_min.hpp             # 自包含 JSON 解析/序列化
│       └── cli.cpp                  # bearing_cli：请求文件 → JSON 响应
├── server/
│   ├── app.py              # stdlib HTTP 服务 + 路由 + 校验 + 槽位状态
│   ├── bearing_client.py   # ctypes 加载 libbearing.so
│   ├── store.py            # state.json 原子持久化（工况/膜厚/槽位）
│   └── static/
│       ├── index.html      # 选型页
│       ├── styles.css
│       └── app.js          # 环图/条形图/表格/压力云图/槽位管理
├── scripts/
│   ├── build_cpp.sh        # g++ 直接构建（无需 CMake/网络）
│   ├── run_e2e.sh          # 构建+起服务+E2E+重启持久化（可选 mesh/ref）
│   ├── e2e_check.py        # 26 项 HTTP 端到端断言
│   ├── verify_mesh.py      # 网格加密一倍端点 ≤0.5° 校验
│   ├── ref_reference.py   # 独立 numpy 红黑 SOR 参考求解器交叉验证
│   └── requirements-ref.txt
├── data/.gitkeep           # 运行时 state.json 落在这里（Compose 挂载）
└── verification/evidence/  # 校验证据 JSON/日志
```

## 4. 快速开始

### 4.1 Docker Compose（推荐，对应题目交付方式）

```bash
cd /workspace
docker compose up --build
# 浏览器打开 http://localhost:8080
```

- 首次启动会用内置示例工况（W=2,U=1 与 W=4,U=0.5，h_min=0.1）自动计算；
- 工况、膜厚下限与已保存槽位写入宿主机 `./data/state.json`（容器内 `/app/data`），
  `docker compose restart` / 重建容器后保留；
- 健康检查：`GET /api/health`。

如需改端口：`PORT=8081 docker compose up --build`（或修改 compose 的端口映射）。

### 4.2 本地直接运行（无需 Docker）

```bash
cd /workspace
./scripts/build_cpp.sh                 # 生成 cpp/build/libbearing.so 与 bearing_cli
BEARING_LIB=$PWD/cpp/build/libbearing.so \
BEARING_DATA=$PWD/data/state.json \
python3 server/app.py                  # http://127.0.0.1:8080
```

仅需 Python 3.11 标准库与 g++（C++17）。独立参考校验额外需要 `numpy`
（`pip install -r scripts/requirements-ref.txt`）。

### 4.3 C++ 库 / CLI

库导出唯一入口（见 `cpp/include/bearing/bearing.h`）：

```c
char* bearing_request_json(const char* request_json); // 返回 malloc/strdup 的 JSON
void  bearing_free_string(char* p);
const char* bearing_version(void);
```

CLI 读取请求 JSON 文件（或 `-` 读 stdin、`--demo` 内置示例），输出响应 JSON：

```bash
cpp/build/bearing_cli request.json > response.json
```

`mode` 支持：

- `"analyze"`：入参 `conditions:[{W,U}…]`（1–6 个）、`h_min`、可选 `config`；
  返回 `segments:[{start_deg,length_deg,end_deg,wraps}]`、每个工况的 `arcs` 与
  粗扫描 `track`（供网页做分支一致的 inspect 种子）、`elapsed_ms`。
- `"inspect"`：额外 `theta_g_deg`、`seeds`/`seed_eps`/`seed_beta_deg`、
  `want_field/field_ntheta/field_nz/field_condition`；返回每工况 ε/β/残差/
  pmax/破裂区与降采样压力场。
- `"solve"`：给定显式 `theta_g_deg,eps,beta_deg,U` 做单次压力求解（校验用），
  `want_full_field=true` 返回求解网格全量 p/cav。

## 5. HTTP API 摘要

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/api/health` | 求解库版本与路径 |
| GET | `/api/state` | 持久化的工况、h_min、槽位 |
| POST | `/api/analyze` | `{conditions,h_min}` → 可行段、各工况弧/track、`slot_status` |
| POST | `/api/inspect` | `{conditions,h_min,theta_g_deg,seeds?,field_*}` → 详情与压力场 |
| POST | `/api/slots` | `{theta_g_deg,label?}` 保存槽位 |
| DELETE | `/api/slots/<id>` | 删除槽位 |

`/api/analyze` 响应中的 `slot_status` 对每个已保存槽位给出 `valid` 与
`causes`（致因工况的 0-based 下标）及 `cause_details`（含该工况 W/U）。网页在
工况修改并重新计算后据此把落出集合的槽位标红并显示“由工况 #k(W=…,U=…) 造成”。

示例：

```bash
curl -s localhost:8080/api/analyze -H 'Content-Type: application/json' -d '{
  "h_min": 0.1,
  "conditions": [{"W":2.0,"U":1.0},{"W":4.0,"U":0.5}]
}' | python3 -m json.tool
```

## 6. 网页功能

- 左侧：最多 6 个工况的 W/U 录入与增删、膜厚下限、计算按钮、已保存槽位列表
  （有效/失效徽标、致因工况、点击定位、删除）。
- 右侧：
  - **角度环图**：绿色弧为可行集合；橙色弧为当前选中工况的破裂区；蓝色扇区为当前
    供油槽（含 ±0.1 rad 槽宽）；绿/红圆点为已保存槽位；可直接点击环选角。
  - **线性 0–360° 条**与分段列表（跨 0° 段自动拆成两段显示），点击选角。
  - **详情表**：每工况 ε、β（°）、pmax、平衡残差、ε≤上限判定、破裂区角度/z 范围；
    点击行切换工况并刷新云图。
  - **压力云图**：θ–z 平面伪彩 + 破裂区遮罩 + 供油槽蓝框 + 色标。
- 首屏自动用持久化（或内置）工况计算；所有状态经服务端 `data/state.json` 持久化，
  重启后工况与槽位保留。

## 7. 验证证据（`verification/evidence/`）

- `e2e_report.json`：`scripts/e2e_check.py` 对运行中的服务执行 26 项断言，全部 PASS，
  覆盖静态资源、analyze 时限与段结果、槽位增删、300° 有效/180° 由工况 #2(W=4,U=0.5)
  致因失效、带种子 inspect（0.8 s，残差 ~1e-12，Fy=W）、状态持久化、删除、
  极端重载工况下空集与剩余槽位失效联动。
- `reference_report.json`：独立 numpy 红黑 PSOR 参考求解器与 C++ 在 3 组参数、
  120×31 同网格上逐点对比，压力最大相对差 ≤ 7.4e-9、力分量差 ≤ 5.4e-9、空化掩码
  IoU=1.0；并在相同 180×31 网格上用独立 PSOR 复算 C++ 平衡根，平衡残差 2.7e-10。
- `mesh_report.json`：`scripts/verify_mesh.py` 将生产网格（粗 180×31 / 筛查 240×41 /
  细 480×81，扫描 1°、二分 0.05°）整体加密一倍（360×61 / 480×81 / 960×161，
  扫描 0.5°、二分 0.025°）后比较并集段端点：最大漂移 **0.173° ≤ 0.5°**
  （两个端点分别由 146.504°→146.331°、211.230°→211.239°；`mesh_doubling_console.log`
  含完整输出）。早期 360×61 生产网格在该重载工况下漂移为 0.487°，因此默认细网格
  已提高到 480×81 以获得裕量。
- 复现全部校验：`RUN_REF=1 RUN_MESH=1 ./scripts/run_e2e.sh`
  （网格加密较慢；也可单独运行 `python3 scripts/verify_mesh.py`）。

## 8. 已知边界与说明

- 所有输入/输出按题面无量纲方程约定；W、U、h_min 的物理单位换算（半径、间隙、
  黏度、转速等）未在题面给出，故直接以方程中的无量纲量交付。
- 空化采用经典 Swift–Stieber/Reynolds 边界（障碍互补 + 梯度连续），未引入
  Elrod–Adams 含气率输运；对本题要求的“破裂区 p=0 且边界梯度连续”是标准且收敛的
  离散实现，并经独立算法与网格加密验证。
- 角度集合基于离散网格与二分；端点精度由 `endpoint_tol_deg`（默认 0.05°）与网格
  收敛共同保证，网格加密一倍端点变化 ≤0.5°。
