# Construction Simulation Workflow

施工过程模拟（APP → 分析 → 施工过程模拟）按施工顺序逐步安装、拆除构件，张拉索杆、提升支座、调整荷载，逐步求平衡。用户用自然语言描述施工步骤时（“先装柱子，再装网架，然后张拉环索”），用本流程的工具把描述写成施工方案。

施工窗口与主窗口同时存在：窗口打开时工具直接更新窗口，关闭时写入工程。AI 只编辑方案，不运行施工计算；写好后由用户在施工窗口检查并点“开始模拟”。

## 基本概念

- 施工方案 = 初始状态 + 若干施工阶段。初始状态固定为第一步，阶段编号 `stage` 从 1 开始（不含初始状态；施工窗口列表中阶段 k 显示为第 k+1 步）。
- 新方案的初始状态默认**全部构件未安装**。用户说“一开始已有基础/柱子”时，用 `set_initial` 设置初始已安装构件。
- 构件键：`element:<单元编号>`（索、杆、膜）和 `beam:<梁编号>`。刚体随连接构件自动出现，不需要单独安装。
- 每个阶段开始时的安装状态由初始状态和前面各阶段依次推演得到。已安装的不能再安装，未安装或已拆除的不能拆除，拆除后可在后续阶段重新安装。
- 方案一改，旧计算结果作废。

## 推荐步骤

1. `construction.query_plan` 读取现有方案、分组（`groups`）、荷载组（`loadGroups`），以及 `idsMatchModellingModel`。
2. 把用户说的构件名称对应到构件：
   - 先看分组：分组名与用户说法一致（“柱”“网架”“膜”“环索”）时直接用 `groups:["柱"]`。
   - 没有对应分组时用 `query.find_items` 在服务端筛选：竖直构件（柱）`direction:[0,0,1]`；按高度 `zMin/zMax`；按截面 `sectionNameContains`；索/杆 `role`；按分组 `groupNames`。
   - 用户同意时可用 `group.create` 把筛出的构件建成命名分组（如“柱”），之后按名称引用更清楚；注意建组会清除已有设计/分析结果，先告知用户。分组名称不合适时用 `group.rename` 改名（不清除结果）。
   - 分组按当前建模模型的名称查找（施工窗口打开后新建或改名的分组也能用）；`idsMatchModellingModel=false` 时施工基准与建模模型构件编号不一致，只能用施工基准里原有的分组，或提醒用户在施工窗口“以当前模型重建基准”。
   - 对应关系不确定时（“网架”可能包括哪些杆件），先用 `view.highlight_items` 高亮命中构件并报出数量，再用 `agent.ask_user` 请用户确认。
3. 一次调用 `construction.update_plan`，把各阶段按顺序写成 operations。
4. 读返回的 `notes`（被自动跳过的构件）和 `summary`，用分组名和数量向用户复述每个阶段；`uninstalledAtEnd` 非零时说明还有构件始终未安装。
5. 提示用户在施工窗口检查后点“开始模拟”。

## 构件选择器

```json
{"groups": ["柱"]}
{"lineElementIds": [12, 13], "beamIds": [3]}
{"keys": ["element:12", "beam:3"]}
{"groups": ["网架"], "exclude": {"lineElementIds": [40]}}
"remaining"
```

- 字段：`keys`、`elementIds`、`lineElementIds`、`membraneElementIds`、`beamIds`、`groups`（单元组和梁组都找）、`elementGroups`、`beamGroups`、`all:true`、`remaining:true`、`exclude`。多个字段取并集，`exclude` 再减去。
- `remaining`：在 `install` 中表示此刻尚未安装的全部构件（“装其余构件”），在 `remove` 中表示此刻已安装的全部构件。
- 安装时已安装的构件、拆除时未安装的构件会自动跳过，并在 `notes` 中说明。

## 操作

```json
{
  "tool": "construction.update_plan",
  "parameters": {
    "operations": [
      {"op": "set_initial", "installed": {"groups": ["基础"]}},
      {"op": "add_stage", "name": "安装柱", "install": {"groups": ["柱"]}},
      {"op": "add_stage", "name": "安装网架", "install": {"groups": ["网架"]}, "installMode": "stress_free"},
      {"op": "add_stage", "name": "张拉环索", "tension": [{"groups": ["环索"], "mode": "length_delta", "value": -0.05}], "substeps": 10},
      {"op": "add_stage", "name": "拆除临时支撑", "remove": {"groups": ["临时支撑"]}},
      {"op": "add_stage", "name": "安装其余构件", "install": "remaining",
       "loads": {"groupFactors": [{"group": "屋面恒载", "factor": 1.0}], "considerSelfWeight": true}}
    ]
  }
}
```

- `set_initial {installed, mode}`：`mode` 为 `replace`（默认，替换初始已安装集合）、`add`、`remove`。
- `set_initial_loads {loads}`：初始荷载。
- `add_stage {name, position?, install?, remove?, installMode?, installLengthDelta?, tension?, lift?, loads?, substeps?}`：省略 `position` 追加到末尾；`position` 是插入后的阶段编号。
- `update_stage {stage, ...}`：`stage` 为阶段编号或名称；给出 `install` / `remove` / `tension` / `lift` 即替换该阶段的这一类操作，其余保留；只给 `installMode` 时改写本阶段已有安装操作的安装方式。
- `delete_stage {stage}`、`move_stage {stage, to}`、`clear_stages`、`set_name {name}`。
- operations 全部成功且整个方案按顺序合法才生效；否则什么都不改，返回第一处问题（阶段编号、名称和构件）。按提示修正后重新提交整批操作。

字段含义：

- `installMode`：`preserve`（默认，保留原长/参考态）、`stress_free`（在上一阶段平衡构形下无应力安装，用户说“无应力安装”“按实际长度安装”时用）、`custom_length`（仅弹性索杆，需 `installLengthDelta`，相对无应力安装长度的增量，m，负值缩短）。
- `tension`：`[{members|lineElementIds|groups…, mode, value}]`，只能作用于本阶段安装/拆除生效后仍已安装的弹性索杆（analysisType=1）。`mode`：`rest_length`（目标原长 m）、`length_delta`（原长增量 m，负值缩短，即张拉收紧）、`initial_strain`（目标初应变）。“张拉 2%”可写成 `initial_strain` 0.02，“收紧 5 cm”写成 `length_delta` -0.05。
- `lift`：`[{constraintIds:[…], dx, dy, dz}]` 支座位移增量（m），只能沿该支座已约束的方向。支座编号用 `query.model_items` 查约束获得。
- `substeps`：只有张拉或提升的阶段分子步（默认 10）；纯安装、拆除、荷载变化的阶段只求一次平衡。
- `loads`：该阶段结束时的目标荷载。`groupFactors` 的 `group` 写荷载组名或编号；自重只用 `considerSelfWeight`，不能当荷载组；`"inherit"` 表示沿用上一阶段（不写 `loads` 也是沿用）。

## 其他

- `construction.open`：打开或切到施工窗口。`update_plan` 默认 `openApp:true`，完成后打开窗口并定位到最后改动的阶段。
- 施工窗口正在计算时只能查询，不能修改方案，也不能运行主窗口的分析。
- 不要用静力分析或驱动模拟代替施工过程模拟。
