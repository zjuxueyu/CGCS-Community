#pragma once

#include <QString>
#include <QVector3D>
#include <array>
#include <vector>

namespace gt::model {
class GuiModel;
}

namespace gt::modelling {

// 绘图区放置节点时的自动捕捉类型。枚举值顺序即屏幕位置重合时的优先级（小者优先）。
enum class SnapKind : int {
    None = 0,
    CircleCenter,
    Corner,
    EdgeMidpoint,
    MemberMidpoint,
    Node,
    FaceCenter,
    // 以下两类只出现在自定义候选（如刚体子节点编辑），模型捕捉候选不含。
    MeshVertex,
    SurfacePoint
};

struct SnapFilter {
    bool node = true;
    bool corner = true;
    bool edgeMidpoint = true;
    bool circleCenter = true;
    bool memberMidpoint = true;
    bool faceCenter = false;
    bool meshVertex = false;
    bool surfacePoint = false;

    bool accepts(SnapKind kind) const noexcept;
    bool anyEnabled() const noexcept;
};

struct SnapCandidate {
    QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
    SnapKind kind = SnapKind::None;
};

// 三角网格的几何特征。featureEdges 为棱边（边界或二面角 >35°），用于角点/边中点/圆心；
// displayEdges 另含较缓的折边（>10°，去掉共面三角化对角线），用于实体预览线框。
// 顶点下标均指向输入 vertices（重合顶点已焊接到首次出现者）。
struct SolidFeatures {
    std::vector<std::array<int, 2>> featureEdges;
    std::vector<std::array<int, 2>> displayEdges;
    std::vector<QVector3D> corners;
    std::vector<QVector3D> edgeMidpoints;
    std::vector<QVector3D> circleCenters;
    std::vector<QVector3D> faceCenters;
};

QString snapKindLabel(SnapKind kind);

SolidFeatures analyzeSolidFeatures(const std::vector<QVector3D>& vertices,
                                   const std::vector<std::array<int, 3>>& faces);

// 收集模型全部捕捉候选（不按开关过滤，查询时用 SnapFilter 过滤）：
// 可交互子节点、刚体网格的角点/棱边中点/圆心/面心、线单元与梁单元各段中点。
std::vector<SnapCandidate> collectModelSnapCandidates(const gt::model::GuiModel& model);

} // namespace gt::modelling
