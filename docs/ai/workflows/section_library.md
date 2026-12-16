# Section Library Workflow

截面库操作流程：

1. 查询目标单元 ID。梁使用 `beamElementIds`，线单元使用 `lineElementIds`。
2. 查询对应截面库。
3. 选择截面名称。
4. 调用应用截面工具写回建模模型。
5. 如果用户要求验证，再运行静力分析或读取当前截面分配。

规则：

- 梁截面替换使用 `section.apply_tube_to_beams`。
- 杆类线单元使用 `section.apply_tube_to_line_elements`，`role` 传 `"Strut"`。
- 索类线单元使用 `section.apply_cable_to_line_elements`，`role` 传 `"Cable"`。
- 截面替换不是找形、找力或设计工作流。
- 预应力优化使用 `structure.optimize`；截面选择/替换使用 `section.optimize_full_stress`，不要互相代替。
- 查询当前模型截面分配时优先用 `query.section_assignments`，不要为了查截面拉取全模型。
- 只核对少量构件截面时，用 `query.model_items` 传 `itemTypes:["beamElements","elements"]` 和具体 `beamElementIds` / `lineElementIds`。
