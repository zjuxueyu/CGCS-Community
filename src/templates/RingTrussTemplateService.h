#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

// 环梁（环桁架）截面与材料配置。可独立生成，也可挂到其他模板（索网/索穹顶/索桁架）
// 的一圈边界节点上，把这些节点当作环梁内弦，在其外侧生成外弦、横隔框与斜腹杆。
struct RingBeamProfile {
    QString name = QStringLiteral("Ring Beam");
    QString sectionShape = QStringLiteral("triangle"); // triangle: 内1外2 | rhombus: 内外+上下
    double width = 3.0;         // 截面径向宽度（内弦到外侧距离；菱形为水平对角线长）
    double height = 3.0;        // 截面竖向高度（外侧两主梁间距；菱形为竖直对角线长）
    // 横隔框（截面）目标间距：>0 时在相邻内弦节点之间按 round(弦长/间距) 等分插入
    // 额外截面（纯环梁节点），使每个内弦节点仍落在截面上、截面更密且间距≈目标值；
    // <=0（默认）则每个内弦节点一道截面，即由节点位置决定间距。
    double sectionSpacing = 0.0;
    bool includeFrames = true;    // 横隔框（菱形横隔框自带一根对角斜撑，避免四边形失稳）
    bool includeDiagonals = true; // 相邻横隔框之间的 Warren 交替斜腹杆
    double elasticModulus = 2.06e11;
    double area = 1.0e-2;
    double inertiaY = 1.0e-5;
    double inertiaZ = 1.0e-5;
    double torsionConstant = 2.0e-5;
    double density = 7850.0;
    double poissonRatio = 0.3;
    QString sectionLibraryKind;
    QString sectionName;
    QJsonObject sectionParameters;
    bool includeSupports = false;
    QString supportMode = QStringLiteral("bottom_chord"); // bottom_chord|outer_chord|inner_chord|none
};

struct RingBeamAttachResult {
    bool ok = false;
    QString message;
    std::vector<int> nodeIds;          // 仅新建的外弦/上下弦节点（内弦沿用传入的一圈节点）
    std::vector<int> subnodeIds;
    std::vector<int> chordBeamElementIds;
    std::vector<int> frameBeamElementIds;
    std::vector<int> webBeamElementIds;
    std::vector<int> supportConstraintIds;
};

// 沿一圈已有子节点（内弦，需大致构成凸闭环，可为空间曲线）生成环梁桁架。
// 传入子节点会按水平投影极角自动排序成闭环；外弦方向按边界切线求水平外法向。
RingBeamAttachResult attachRingBeam(gt::model::GuiModel& model,
                                    const std::vector<int>& innerLoopSubnodeIds,
                                    const RingBeamProfile& profile);

// 从 JSON 读取环梁配置（供索网/索穹顶/索桁架等模板复用），未提供的字段沿用 defaults。
// 读取键：ringBeamShape/ringBeamWidth/ringBeamHeight/ringBeamFrames/ringBeamDiagonals、
// ringBeamE/ringBeamA/ringBeamIy/ringBeamIz/ringBeamJ/ringBeamDensity/ringBeamPoisson、
// ringBeamSectionLibraryKind/ringBeamSectionName/ringBeamSectionParameters、
// ringBeamSupportMode；也支持嵌套 "ringBeam" 对象内的同名去前缀键。
RingBeamProfile ringBeamProfileFromJson(const QJsonObject& parameters,
                                        const RingBeamProfile& defaults = RingBeamProfile());

struct RingTrussTemplateOptions {
    QString name = QStringLiteral("Ring Truss");
    QString sectionShape = QStringLiteral("triangle"); // triangle: 内1外2 | rhombus: 内外+上下
    double semiAxisX = 50.0;  // 内弦椭圆长半轴
    double semiAxisY = 50.0;  // 内弦椭圆短半轴
    int segmentCount = 48;    // 环向分段数
    double width = 3.0;       // 截面径向宽度（内点到外侧距离；菱形为水平对角线长）
    double height = 3.0;      // 截面竖向高度（三角形为外侧两主梁间距；菱形为竖直对角线长）
    double centerHeight = 0.0; // 内弦基准标高
    double saddleHeight = 0.0; // 马鞍形起伏幅值：z += A*cos(2θ)
    bool includeFrames = true;    // 横隔框
    bool includeDiagonals = true; // Warren 斜腹杆
    double elasticModulus = 2.06e11;
    double area = 1.0e-2;
    double inertiaY = 1.0e-5;
    double inertiaZ = 1.0e-5;
    double torsionConstant = 2.0e-5;
    double density = 7850.0;
    double poissonRatio = 0.3;
    QString sectionLibraryKind;
    QString sectionName;
    QJsonObject sectionParameters;
    bool includeSupports = false;
    QString supportMode = QStringLiteral("bottom_chord"); // bottom_chord|inner_chord|none
};

struct RingTrussTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> chordBeamElementIds;
    std::vector<int> frameBeamElementIds;
    std::vector<int> webBeamElementIds;
    std::vector<int> supportConstraintIds;
};

RingTrussTemplateOptions ringTrussTemplateOptionsFromJson(const QJsonObject& parameters);

RingTrussTemplateResult createRingTruss(gt::model::GuiModel& model,
                                        const RingTrussTemplateOptions& options);

} // namespace gt::templates
