# 36 区域分布式区域 DT

本项目部署 R1–R36 的区域 DT 和一个跨区推演协调器。区域服务维护本地路网和飞行器状态，负责寻路、逐步推演、统计和航路调整。协调器同步推进各区域并转发跨区移交。 [服务编排](compose.yaml) · [区域工作流](region_service/workflow.py) · [协调器](coordinator_service/app.py)

## 1. 构建镜像并启动 Docker

在 PowerShell 中进入仓库根目录。需要 Docker Desktop 的 Linux 容器引擎，以及本机 Python。区域服务共用一个镜像，协调器以该镜像为基础，因此先构建区域镜像，再构建协调器。

```powershell
docker compose -p sim_docker build region-dt-01
docker compose -p sim_docker build simulation-coordinator
docker compose -p sim_docker up -d --force-recreate --wait
docker compose -p sim_docker ps
Invoke-RestMethod http://127.0.0.1:18080/health
Invoke-RestMethod http://127.0.0.1:18101/health
```

沿用已有容器的 Compose 项目名。本示例使用 `sim_docker`。区域 HTTP 服务使用宿主机端口 `18101–18136`，协调器使用 `18080`，区域 PostgreSQL 使用 `15431–15466`。首次使用空数据库卷时执行初始化 SQL，随后导入各区域的种子 CSV。重建容器会继续使用已有数据库卷和挂载的 `output`。 [区域镜像](region_image/Dockerfile) · [协调器镜像](coordinator_image/Dockerfile) · [数据库入口](region_image/entrypoint.sh) · [初始化 SQL](region_data/01_schema.sql) · [种子导入](region_image/import_region_data.sh)

## 2. 启动前端

在仓库根目录打开两个终端，各运行一条命令并保持进程运行。

```powershell
python -m http.server 8767 --bind 127.0.0.1 --directory dt-web-demo/web-demo
```

```powershell
python demos/round-comparison/serve.py
```

- [区域 DT 页面](http://127.0.0.1:8767/) 通过区域服务读取路网和回放。选择区域后进入「区域 DT」，选择运行轮次并加载回放。 [区域前端](dt-web-demo/web-demo/regional.js)
- [双轮对比页](http://127.0.0.1:8768/) 直接读取已落盘的 `output`，用于对比飞行器数量和均速。 [对比服务](demos/round-comparison/serve.py) · [回放说明](demos/round-comparison/README.md)

## 3. 启动 36 区单轮推演

启动中心数据库 `central-db`、全部 36 个区域服务和协调器后，在仓库根目录执行以下命令。首次运行时，安装 NumPy 和 PostgreSQL 客户端依赖。

```powershell
python -m pip install "numpy>=2,<3" "psycopg[binary]>=3.2,<4"
$runId = "r36-" + (Get-Date -Format "yyyyMMdd-HHmmss")
python -u test/run_random_35_complete_mode.py --run-id $runId --uavs 1000 --duration 600 --departure-span 30 --submit-workers 8 --timeout 7200
```

脚本默认使用全部 36 区、均匀导引和 1 秒步长。这条命令为 1000 架飞行器分配任务，计划推进 600 步。单轮测试配置允许飞行安全校验提前终止推演，航路调整轮数为 0。测试目录 `test/runs/<run_id>/` 保存 `initial_snapshot.csv` 和 `request_manifest.json`，成功结束后还会写入 `timing_report.json`。 [36 区推演入口](test/run_random_35_complete_mode.py)

### 飞行器如何生成

脚本用固定随机种子在 36 区近似均分起飞任务。每条开放管道最多分配一个起飞位置，测试规模受开放管道数和各区分配额度限制。`--departure-span 30` 将计划起飞时刻分配在 0–29 秒，实际准入由安全控制决定。目的地取另一区域的开放管道末端。 [任务生成](test/run_random_35_complete_mode.py#L75)

### 导引如何接入

1. 提交脚本从中心 PostgreSQL 的 `airspace` 库读取同一时刻的 36 区路网版本和设施状态，直接使用数据库中的匝道终点区域，并按区组织数据构建全局寻路图。宿主机默认连接 `127.0.0.1:15430`，可用 `CENTRAL_DB_DSN` 指定连接参数。各区域服务继续从自己的数据库读取推演快照。 [中心路网读取](scripts/central_routing_snapshot.py) · [全局建图](simulation_engine/routing_planning_input_adapter.py)
2. `build_uniform_guidance()` 为每个有导引选择的源区域层生成比例，在本区域本层及可达目标层之间均分。要接入自定义导引，可在构造请求前传入自己的比例列表。每项含 `source_region_id`、`source_layer`、`target_region_id`、`target_layer` 和 `proportion`，同一源区域层的比例之和为 1。 [导引构造](test/run_random_35_complete_mode.py#L56) · [比例校验](region_service/models.py)
3. `build_requests()` 按起飞区域分组任务。每区请求携带相同的 `global_routing_graph` 和 `global_guidance_transfers`，并携带本区的 `transfers` 与 `simulation_uavs`。`submit_requests()` 并行 POST 到各区域的 `/api/v1/guidance`。区域登记任务后初始化仿真并向协调器注册，协调器等注册集合与预期区域集合一致后启动。寻路时导引比例转换为边的附加代价，实际移交量由规划结果和仿真决定。 [请求与提交](test/run_random_35_complete_mode.py#L178) · [区域接收](region_service/app.py#L294) · [协调器注册](coordinator_service/app.py#L337) · [导引代价](simulation_engine/routing_planning_input_adapter.py)

## 4. 接入航路调整并自动再推演

下例从中心库读取全局路网并提交 36 区任务。提交前将 `max_adjustment_rounds` 设为 1，并用 `congestion_policy={}` 启用默认在线评估。

```powershell
@'
from datetime import datetime, timezone
from pathlib import Path
import sys

root = Path.cwd()
sys.path.insert(0, str(root / "test"))
import run_random_35_complete_mode as workload
from scripts.central_routing_snapshot import load_central_networks

run_id = datetime.now().strftime("r36-adjust-%Y%m%d-%H%M%S")
workload.REGION_IDS = tuple(range(1, 37))
snapshot_time = datetime.now(timezone.utc)
networks = load_central_networks(workload.REGION_IDS, snapshot_time)
graph = workload.build_global_partition_graph(
    networks, max(int(n.get("_topology_version", 1)) for n in networks.values())
)
missions = workload.generate_missions(networks, 1000, 30, 20261118)
transfers = workload.build_uniform_guidance(graph)
requests = workload.build_requests(
    run_id, 600, missions, networks, graph, transfers, snapshot_time=snapshot_time)
for request in requests.values():
    request.update(max_adjustment_rounds=1, congestion_policy={})

print(run_id, flush=True)
workload.submit_requests(requests, 8)
for attempt_id in range(2):
    result = workload.wait_for_run(run_id, 7200, 600, attempt_id=attempt_id)
    if result["status"] == "failed":
        raise RuntimeError(result.get("error"))
    print(attempt_id, result["completed_steps"], result.get("collective_decision"), flush=True)
    if result.get("collective_decision") != "rerun_required":
        break
'@ | python -u -
```

- **在线评估**。区域引擎每步从内存采样，每 5 秒输出最近 60 秒的滚动统计。完整窗口内，同一路段容量利用率至少 80%、窗口均速不超过限速的 50%，连续累计 15 秒时触发。协调器等各区写完同一帧，再结束当轮并收齐决策。 [统计窗口](simulation_engine/statistics.py) · [在线评估入口](region_service/distributed_runtime.py#L147) · [拥堵阈值](region_service/integration_ports.py#L25) · [协调器停轮](coordinator_service/app.py#L257)
- **算法输入与输出**。需要调整的区域将当轮有效拓扑、累计调整、拥堵评估和滚动统计 CSV 传给适配器。适配器选取触发时刻对应的完整统计窗口，将管道流出量和瞬时占用量映射为容量控制算法的观测。控制器输出设施级增量，包括管道限速和设施开闭变化。 [调整调用](region_service/workflow.py#L240) · [控制算法适配](region_service/network_adjustment_adapter.py) · [容量控制器](航道容量项目代码/airway/control.py)
- **再次推演**。协调器判定 `rerun_required` 且有调整额度时，各区自动应用本区累计调整，复用原始飞行器任务和导引，在新的有效快照上重新规划，从 0 秒启动下一轮。同一 `run_id` 下轮次依次为 `attempt_000`、`attempt_001`。如果首轮没有触发拥堵，流程只运行一轮。推演通过后的运行系统导引下发仍是预留接口，区域可能显示 `waiting_guidance_dispatch`。 [轮次与快照](region_service/workflow.py#L112) · [拓扑增量](region_service/topology_adjustments.py) · [导引下发接口](region_service/integration_ports.py#L99)

## 5. 查询进度与结果

将 `$runId` 设为实际运行 ID。区域接口查询工作流，协调器接口查询对应推演轮次。

```powershell
Invoke-RestMethod "http://127.0.0.1:18101/api/v1/simulations/$runId/attempts/0"
Invoke-RestMethod "http://127.0.0.1:18080/api/v1/runs/$runId/attempts/0"
```

各区输出目录为 `output/region_XX/<run_id>/attempt_NNN/`，包含 `topology.json`、`frame_times.csv`、`uav_states.csv`、`edge_statistics.csv` 和 `edge_statistics_fixed_60s.csv`。事件接口路径为 `/api/v1/simulations/<run_id>/attempts/0/events`，可查看 `evaluated`、`network_adjustment_proposed` 等事件。 [区域状态接口](region_service/app.py) · [协调器状态接口](coordinator_service/app.py) · [CSV 输出](simulation_engine/csv_output.py) · [拓扑归档](region_service/workflow.py#L145)

更多资料见 [双轮演示说明](docs/35区域双轮推演演示与修改说明_2026-11-26.md) 和 [数据库字段及区域 1 示例](docs/Docker数据库初始化表结构与区域1示例.md)。
