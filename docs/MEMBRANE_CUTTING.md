# 膜结构裁剪与回代校核

[English](#english) · [算例操作指南](QUICKSTART.md) · [源码导览](SOURCE.md)

在含膜单元的设计模型中打开 **制造 → 膜结构裁剪**。首次尝试可打开随附的 [伞状膜工程](../examples/03-Membrane.cgcs)，另存副本后操作。

## 生成和编辑裁剪线

1. 若膜网格与索或已启用的梁有共边，勾选 **按索和梁边界分区裁剪**，生成沿共边的裁剪线。此模式会替换按布幅生成的自动线，保留手绘线。
2. 在视图中依次点击两点补线。按住 Ctrl 单击选中一条线，按 Delete 删除。点击 **更新裁剪线** 检查路径，保存工程后可重新打开继续编辑。
3. 划分并展平裁片。在预览中核对分区和相邻裁片的共缝长度。需要修改时点 **返回编辑裁剪线**。导出 DXF 前分别核对净尺寸、裁剪余量和对位标记。

## 检查裁片拼回后的平衡

1. 点击 **回代与平衡校核**。回代采用裁片净尺寸，不计焊缝外侧的裁剪余量。
2. 选择与设计状态一致的荷载组和自重选项，点击 **开始平衡校核**。程序在同一工况下分别求解原设计和回代模型。若未选择任何荷载或自重，只考虑预应力和约束。
3. 检查形状偏差、膜力、线单元轴力、支座反力和共缝。可用 **导出对比 CSV** 保存结果。
4. **返回裁剪** 保留当前建模模型。选择 **应用回代模型** 并确认后，当前模型会被回代平衡模型替换。

## English

Open **Manufacturing → Membrane patterning** (膜结构裁剪) in a design containing membrane elements. For a first run, save a copy of the [umbrella membrane example](../examples/03-Membrane.cgcs).

1. To cut along structural boundaries, use **按索和梁边界分区裁剪**. A cable or enabled beam must share an edge with the membrane mesh. The generated lines replace width-based automatic lines. Hand-drawn lines remain editable.
2. Pick two points to add a line. Ctrl-click a line and press Delete to remove it. Update the paths and save the project to resume editing later.
3. Partition and flatten the panels. Compare the lengths of shared seams. Check the net dimensions, allowances and alignment marks before exporting DXF.
4. Select **回代与平衡校核** to reconstruct the model using net dimensions, excluding seam allowances. Select the design load groups and self-weight option. Both models are solved under the same conditions. With all loads and self-weight off, only prestress and constraints remain.
5. Compare shape deviations, membrane forces, axial forces, support reactions and seams. Export the comparison to CSV. Return to patterning to keep the current model, or choose **应用回代模型** and confirm to replace it with the equilibrated model.
