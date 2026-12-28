# Result Reading Workflow

读取结果流程：

1. 刚运行完的任务，`analysis.run_task` 返回的 `resultSummary` 已有控制值，够用时直接引用。读取之前已有的结果时，先调用 `post.query_results` 确认 `taskId` 和可用结果。
2. 动力任务的关节结果用 `post.read_drive_results`，先按 `taskId` 读各轴摘要，再给 `jointId` 和 `axis` 读保存帧，按 `nextOffset` 翻页。节点时程和线单元峰值用 `post.read_dynamic_results`。静力、分步驱动和单元内力表用 `post.read_result_steps`。
   - 连续索摩擦结果用 `post.read_cable_friction {"taskId":3}` 查询末帧。指定 `frame` 可查任意保存帧。传 `{"taskId":3,"elementId":2,"contactIndex":1}` 可查第 2 根原索第 1 个导向点的时程。帧号、接触序号和索段序号均从 1 起算，分页按 `nextOffset`。
   - 两侧索段力为 N，滑移量为 m，包角为 rad。每个接触点的 `dissipatedEnergy` 是截至该帧累计耗能（J），历史样本之间不能累加。按帧查询时 `sumDissipatedEnergy` 包含筛选范围内全部接触点，独立于分页。旧工程缺少耗能时返回 null。
3. 读取梁内力时传 `beamElementIds` 或留空，并设置 `includeBeamForces=true`、`includeBeamMoments=true`。
4. 读取线内力时传 `lineElementIds` 或留空，并设置 `includeLineForces=true`。
5. 读取节点位移时传 `subnodeIds` 或留空，并设置 `includeNodes=true`。
6. 用户问“应力 / 构件应力 / 最大应力 / 应力明细 / 梁最大组合应力”时，调用 `post.read_result_steps` 并设置 `includeElementStress=true`。
7. 需要高亮时复用返回的单元或节点 ID。
8. 向用户展示结果数值时，在图上标注：`post.annotate_result(taskId, quantity, mode, topN/ids/threshold, sign)` 由程序直接取值、按数值着色并高亮，返回的 `items` 就是标出的数值，回复里直接引用（写成“索 #12：85.3 kN”）。例如最大拉力索 `quantity="lineForce", sign="max", topN=5`，最大压力 `sign="min"`，位移超过 20 mm 的节点 `quantity="displacement", mode="threshold", threshold=20`。要在变形图上看先 `post.show_result`，再 `view.focus_items` 聚焦被标对象。

应力字段口径（`stressMpa`、`segmentStressResults`、`signedMaxStressMpa`、`maxAbsStressMpa` 及 `...Truncated` 分批读取规则）见 `tool_contracts/analysis_post.md`。

如果用户问“刚才的满应力优化结果”，优先根据最近一次工具结果总结；只有用户明确要求核对模型当前截面时，才重新查询截面分配。

## 荷载–位移

通过 post.read_result_steps 传 taskId 和 forceDisplacement=catalog，读取 nodes、forces、defaults。按用户要求区分施加外力、支座反力、驱动力、单元内力或接触力。沿用返回的 key 和对应 components，传 forceDisplacement=curve 和 selection 取 rows。横轴 nodeId、可选 referenceId、component 取位移或相对位移，纵轴 forceKey、forceComponent 取力或力矩。xSign、ySign 分别允许 1 或 -1。按 nextOffset 续取，保留循环加载原顺序，不合并同位移数据。检查 columns、warnings、frameCount，缺少历史时不要捏造曲线。只有一帧的静力结果需设分步加载后重算才能得到路径。

在 post.read_result_steps 的 forceDisplacement=catalog 中查看 springs 和 forces。选择弹簧横轴时，用 selection.springId 和 springMeasure（extension、length、compression）替代节点分量。轴力 element:编号 拉正压负，springElastic、springEnergy、springLength、springExtension、springCompression 也按同样格式拼接编号。动力结果可有 springSpeed、springViscous、springDissipation。取压缩为正的压簧图时可传 {"springId":2,"springMeasure":"compression","forceKey":"element:2","ySign":-1}。
