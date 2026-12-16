#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

// 索结构模板的初始平衡态。type0 索只是给定力的占位，模板生成后按所选方式求平衡，
// 再按平衡索力反算初始长度 L0 = EA·L/(EA+N)，把模板杆件全部换成 type1：
//  FormFinding  找形：给定各类索的索力，求平衡形状；
//  ForceFinding 找力：给定形状，求自应力模态并确定索力分布，按最大索力缩放。
// None 只生成几何（对话框预览、批量建模测试用），索保持 type0。
enum class CableEquilibriumMode {
    None,
    FormFinding,
    ForceFinding
};

QString cableEquilibriumModeKey(CableEquilibriumMode mode);
// form_finding|force_finding|none（也认 form、force、找形、找力），无法识别时取 fallback。
CableEquilibriumMode cableEquilibriumModeFromKey(const QString& key, CableEquilibriumMode fallback);
// 读取 equilibriumMode（别名 equilibrium），缺省或无法识别时取 fallback。
CableEquilibriumMode cableEquilibriumModeFromJson(const QJsonObject& parameters, CableEquilibriumMode fallback);

// 找力时同一对称轨道上的杆件取相同内力。模板节点经 float 坐标生成，几何只在 1e-7 量级上对称，
// 不分组时会混入非对称模态（葵花型索穹顶不分组有 43 个自应力模态）。
enum class CableTemplateSymmetry {
    MirrorXY,
    Rotational
};

struct CableTemplateMemberFamily {
    QString key;
    std::vector<int> elementIds;
};

struct CableTemplateEquilibriumRequest {
    CableEquilibriumMode mode = CableEquilibriumMode::None;
    // 模板的全部索与撑杆；只有这些杆件及其节点参与求解，模型里的其它结构、环梁不参与。
    std::vector<CableTemplateMemberFamily> families;
    // 求平衡时固定的锚固节点（模板支座或环梁内弦节点），按刚性边界处理。
    std::vector<int> anchorSubnodeIds;
    // 找形：只与竖向撑杆相连的径向索（由内向外的单元链）。各段水平分力相同（实际索在撑杆处
    // 只受竖向力），首段索力取输入值；若各段等力，撑杆处的索只能对称折，透镜形索桁架无解。
    std::vector<std::vector<int>> horizontalForceChains;
    CableTemplateSymmetry symmetry = CableTemplateSymmetry::MirrorXY;
    double maxCableForce = 0.0;
};

struct CableTemplateEquilibriumResult {
    CableEquilibriumMode mode = CableEquilibriumMode::None;
    bool ok = false;
    QString message;
    int iterations = 0;
    int selfStressModeCount = 0;
    double residualNorm = 0.0;
    double maxNodeMove = 0.0;
    int convertedElementCount = 0;
    double minCableForce = 0.0;
    double maxCableForce = 0.0;
    double minStrutForce = 0.0;
    double maxStrutForce = 0.0;

    bool attempted() const noexcept { return mode != CableEquilibriumMode::None; }
    QJsonObject toJson() const;
};

// 失败时模型不变（模板杆件保持 type0），结果给出原因。
CableTemplateEquilibriumResult solveCableTemplateEquilibrium(gt::model::GuiModel& model,
                                                              const CableTemplateEquilibriumRequest& request);

// 求平衡失败、模型按原参数建立时给用户的一句提示；未求平衡或已平衡时为空。
QString cableEquilibriumFallbackNotice(const CableTemplateEquilibriumResult& result);

} // namespace gt::templates
