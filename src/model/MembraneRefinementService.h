#pragma once

#include <QStringList>

#include <array>
#include <vector>

#include "model/GuiModel.h"

namespace gt::model {

struct MembraneRefinementResult {
    GuiModel model;
    bool changed = false;
    int passes = 0;
    // 参与细分的原膜单元数（整块膜面扩展后）与细分后的膜单元数。
    int sourceMembraneCount = 0;
    int membraneCount = 0;
    int createdNodeCount = 0;
    // 膜边上的两节点线单元（索/杆）拆成两段的个数。
    int splitLineElementCount = 0;
    // 膜边上的连续索插入经过点的个数（单元数不变，仍可滑移）。
    int extendedContinuousCableCount = 0;
    int splitBeamElementCount = 0;
    // 两端都有固定支座、又没有索/梁的自由膜边，在中点补的支座数。
    int addedSupportCount = 0;
    double meanEdgeLengthBefore = 0.0;
    double meanEdgeLengthAfter = 0.0;
    std::vector<int> refinedMembraneElementIds;
    QStringList notes;
};

class MembraneRefinementService {
public:
    // 与种子膜单元共边相连的整块膜面（只细分整块，避免交界处出现悬挂节点）。
    static std::vector<int> connectedMembraneRegion(const GuiModel& model,
                                                    const std::vector<int>& seedElementIds);

    // 膜单元的平均边长（m）。
    static double meanEdgeLength(const GuiModel& model, const std::vector<int>& elementIds);

    // 把种子所在的整块膜面按边中点"一分四"细分 passes 次：
    //  · 新节点取在原三角形平面上（边中点），原节点编号与位置不变；
    //  · 子单元参考度量由母单元精确仿射细分，应变/应力与母单元相同（type-0 继承
    //    张力，type-1 继承无应力参考形状）；有显式主方向的材料保持物理方向不变；
    //  · 膜边上的两节点索/杆、梁在中点拆成两段，连续索插入经过点；两端都有固定
    //    支座的自由膜边在中点补支座；
    //  · 单元分组、梁分组、节点分组、充气荷载、面荷载、线荷载、温度荷载随之更新。
    static MembraneRefinementResult refine(const GuiModel& model,
                                           const std::vector<int>& seedElementIds,
                                           int passes = 1);

    // 一分四的子单元 k（0..3）相对母单元的参考度量与材料角（母单元 (a,b,c)，
    // 子单元 0=(a,ab,ca) 1=(ab,b,bc) 2=(ca,bc,c) 3=(ab,bc,ca)）。
    static std::array<double, 3> childReferenceMetric(const std::array<double, 3>& parentMetric, int child);
    static double childMaterialAngle(const std::array<double, 3>& parentMetric, double parentAngle, int child);
};

} // namespace gt::model
