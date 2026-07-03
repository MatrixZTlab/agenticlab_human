# AgenticLab Planner / Action 解耦设计

## 1. 目标

将「规划」和「动作执行」拆成两个独立模块，去掉每步依赖 LLM 的闭环 verify，让上层架构变成单向数据流：

```
User / Task Input
    ↓
Planner (LLM / VLM / PDDL)
    ↓
ActionSequence  (标准化中间产物，文件可持久化)
    ↓
ActionExecutor.prepare()  (bbox / grasp / scene cache)
    ↓
ActionExecutor.execute_sequence()  (机器人无关的执行循环)
    ↓
Robot Controller (Flexiv / UR / X5 / 小拓 / 人形 …)
```

中间状态检查（可选）只在必要节点触发，**不再每一步调用 LLM**。

## 2. 旧 vs 新流程

**旧流程**：在 `stacking_pipeline_flexiv.py` 里规划、感知、执行、ActionChecker 全部缠在一个 `while` 循环里：

```python
while task_not_done:
    observe()
    call_llm()           # task_parser
    execute_one_action() # action_wrapper.pick / place
    verify()             # action_checker (precondition / effect / completion)
```

**新流程**：两段，明确解耦：

```python
plan = planner.generate_plan(task_input, scene_image)     # 一次性产出
executor.prepare(plan.action_sequence)                    # 同步预计算 bbox / grasp cache
executor.execute_sequence(plan.action_sequence)           # 逐条执行，不调 LLM
```

## 3. 标准 ActionSequence 格式

直接复用 `output/task_parser/<ts>/action_sequence.txt` 中的 PDDL-style 字符串，**外加 JSON schema** 作为 action 的输入契约：

```json
{
  "task": "stack_numbered_blocks_on_yellow_bin",
  "task_description": "Place the three blocks on the yellow bin ...",
  "actions": [
    { "id": 1, "name": "pick",             "args": { "object": "numbered-block-1", "from":   "gray-cloth-1" } },
    { "id": 2, "name": "place",  "args": { "object": "numbered-block-1", "target": "yellow-bin-1" } },
    { "id": 3, "name": "pick",             "args": { "object": "numbered-block-2", "from":   "gray-cloth-1" } },
    { "id": 4, "name": "place",  "args": { "object": "numbered-block-2", "target": "numbered-block-1" } }
  ]
}
```

- 来源：`TaskParser.parse_task()` 已经输出 `task_plan.json`（含 `action_sequence`、`action_details`、`goal_conditions`），只需新增一个 `to_action_sequence_json()` 适配器。
- 持久化：与 `action_sequence.txt`、`domain.pddl`、`problem.pddl` 同目录，action 可直接从磁盘加载，**Planner 和 action 之间没有内存耦合**。

## 4. 模块边界


| 模块                   | 输入                                                      | 输出                          | 是否依赖 LLM               |
| -------------------- | ------------------------------------------------------- | --------------------------- | ---------------------- |
| **Planner**          | `task_description` + `scene_image`                      | `ActionSequence` (json/txt) | 是（VLM + Fast Downward） |
| **ActionSequence**   | —                                                       | dataclass / json            | 否                      |
| **ExecutionContext** | `ActionSequence` + RGB-D + detector/grasp backend       | `SceneCache` / `GraspCache` | 否                      |
| **ActionExecutor**   | `ActionSequence` + `ExecutionContext` + `ActionBackend` | `ExecutionReport`           | 否（默认；可选状态检查）           |


> 注意：`action_checker` **不进 action 主循环**。它只作为可选的离线/事后评估器，或仅在 action 失败重试时触发，避免每步 LLM 调用。

## 5. Execution preparation / affordance cache

ActionSequence 进入 executor 后，第一版推荐先做同步 precompute，而不是立刻做多线程异步：

```text
ActionSequence
    ↓
ExecutionContext.prepare_for_sequence()
    ↓
extract interested objects / pick objects
    ↓
SceneProvider.capture_rgbd()
    ↓
PerceptionBackend.detect(rgb, object_names)
    ↓
GraspBackend.plan_scene(rgb, depth)
    ↓
assign_grasps_to_objects(all_grasps, bboxes)
    ↓
ActionExecutor.execute_sequence()
```

这样可以把 YOLO / GroundingDINO 和 AnyGrasp 放在 executor 前置准备阶段：

- detector 一次检测所有 interested objects。
- AnyGrasp 一次跑 full-scene RGB-D / point cloud，得到全场景 grasp candidates。
- 通过 bbox / mask / 3D region 把 grasp candidates 分配到各个 object。
- execution loop 中 `pick` 直接读取 cached grasp candidates，减少重复推理。

需要保留 cache invalidation，因为 world state 会随执行变化：

- `pick(object)` 后，该 object 原始 pose / bbox / grasp cache 应标记为 stale。
- `place(object, target)` 后，该 object 的新位置依赖真实执行结果，后续若还要 pick 它，需要 refresh。
- target 如果是刚被移动过的 object，place pose 不能只依赖 prepare 阶段的旧 bbox。
- 第一版可用简单策略：缓存缺失或 `context.is_stale(name)` 时，返回结构化错误或同步 refresh 单个 object；不引入 LLM verify。

## 6. Backend APIs（机器人/感知/抓取解耦）

action 写成 AgenticLab 的执行后端，而不是「能动的 demo」。底层接口统一：

```python
class ActionBackend(Protocol):
    def initialize(self) -> None: ...
    def pick(self, object_name: str, grasp_candidates=None, object_bbox=None, object_pose=None, **kwargs) -> ActionResult: ...
    def place(self, object_name: str, target_name: str, target_pose=None, target_bbox=None, **kwargs) -> ActionResult: ...
    def move_home(self) -> ActionResult: ...
    def get_eef_pose(self): ...
    def shutdown(self, move_home: bool = False) -> None: ...
```

感知和抓取也单独抽象，不写死在 `action.py`：

```python
class PerceptionBackend(Protocol):
    def detect(self, rgb, object_names: list[str]) -> dict[str, list[BBox]]: ...

class GraspBackend(Protocol):
    def plan_scene(self, rgb, depth) -> list[GraspCandidate]: ...
    def plan_for_object(self, rgb, depth, bbox: BBox) -> list[GraspCandidate]: ...
```

具体平台各自实现：

- `FlexivActionBackend`  ← 包装现有 `action_wrapper_flexiv.ActionWrapper`
- `UR5eActionBackend`    ← 包装现有 `action_wrapper.ActionWrapper`
- `X5ActionBackend` / `TopstarActionBackend` / `HumanoidActionBackend` … 后续按需添加
- `YOLODETECTOR` / `GroundingDinoDetector` / `MockDetector`
- `AnyGraspBackend` / `MockGraspBackend`

上层 action 调度逻辑保持平台无关：

```python
class ActionExecutor:
    def __init__(self, backend: ActionBackend, context: ExecutionContext):
        self.backend = backend
        self.context = context

    def prepare(self, action_sequence: ActionSequence) -> None:
        self.context.prepare_for_sequence(action_sequence)

    def execute_sequence(self, action_sequence: ActionSequence) -> ExecutionReport:
        for action in action_sequence.actions:
            result = self.execute(action)
            if not result.success:
                self.handle_failure(action, result)
                break
        return ExecutionReport(...)

    def execute(self, action) -> ActionResult:
        match action.name:
            case "pick":            return self._do_pick(action.args)
            case "place": return self._do_place(action.args)
            case _: raise NotImplementedError(action.name)
```

`_do_pick` / `_do_place` 内部只读 `ExecutionContext` 的 bbox / grasp / pose cache，并显式传给 `backend.pick(...)` / `backend.place_* (...)`。`ActionExecutor` 不 import YOLO、AnyGrasp、Flexiv SDK、UR SDK，也 **不再调用 ActionChecker**。

## 7. Robot backend layer / Flexiv 单动作测试

当前 execution 的机器人实现层放在：

```text
src/agenticlab_human/execution/robot/
    flexiv/
        flexiv_controller.py
        flexiv_gripper_controller.py
        action_backend.py
```

感知 / 抓取 backend 抽象已移动到：

```text
src/agenticlab_human/perception/backend/
    perception_backend.py
    grasp_backend.py
```

Flexiv 当前测试目标不是跑完整 perception pipeline，而是验证：

```text
ActionSequence.load(...)
    ↓
ActionExecutor
    ↓
FlexivActionBackend.pick(...)
    ↓
camera-frame grasp pose
    ↓ FemtoBolt hand-eye from configs/perception/camera_config.yaml
base-frame Flexiv TCP grasp / approach pose
    ↓
execute=False: structured report only
execute=True: FlexivController + FlexivGripperController
```

测试 action 文件：

```bash
data/data_for_test/task_parser/execution/action_sequence.json
```

测试 grasp pose 目前由 CLI 注入，不经过 YOLO / AnyGrasp：

```text
translation = [0.04381273, -0.07053141, 0.536]
rotation =
[[-0.15578863,  0.90573424,  0.39417678],
 [-0.33291125, -0.423846,    0.84233284],
 [ 0.93,        0.0,         0.3675595 ]]
width = 0.08437179774045944
```

测试 place pose, 直接规定 6D pose， 不经过其他

```text
Pose: [ 0.13080995  1.04807103 -0.43973777 -2.41776079  1.96632273  0.10142964]
> j
rad: [ 1.23634565  0.44019684  0.13010663  1.413481    0.46857399  1.00741005
 -0.53807032]
deg: [ 70.83738769  25.2214212    7.45456067  80.98649555  26.84731187
  57.72034407 -30.82915848]
```

默认命令只验证 data flow，不连接、不执行机器人：

```bash
PYTHONPATH=src /home/agenticlab/miniforge3/envs/xiaotuo_audio/bin/python -m agenticlab_human.execution.action \
  --plan data/data_for_test/task_parser/execution/action_sequence.json \
  --backend flexiv \
  --test-grasp-camera-pose
```

真实执行必须显式加 `--execute`：

```bash
PYTHONPATH=src /usr/bin/python3 -m agenticlab_human.execution.action \
  --plan data/data_for_test/task_parser/execution/action_sequence.json \
  --backend flexiv \
  --test-grasp-camera-pose \
  --execute
```

安全约束：

- `--execute` 默认为 false。
- `FlexivActionBackend` 在 `execute=False` 时不 import `flexivrdk`，不连接 controller/gripper。
- `action.py` 只负责 ActionSequence dispatch 和 context 注入，不直接 import Flexiv SDK、YOLO、AnyGrasp、ActionChecker。
- `FlexivActionBackend.pick()` 第一版只覆盖 one-action pick 测试；place 类动作先返回结构化 not implemented error。

## 11. Voice 触发 Planning 的建议集成流

第一版目标不是“语音直接执行机器人”，而是：**语音输入一句自然语言任务，Planner 生成并持久化 ActionSequence。**

```
SpeechInputService.listen()
    ↓ text
VoiceTriggeredPlanner
    ↓ captures / loads scene image
TaskParser.generate_plan(task_text, scene_image)
    ↓ session_dir
ActionSequence.load(session_dir)
    ↓
action_sequence.json / task_plan.json ready for executor
    ↓
ActionExecutor.prepare(action_sequence)
    ↓
ActionExecutor.execute_sequence(action_sequence)
```

