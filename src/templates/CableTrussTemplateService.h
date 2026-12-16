#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"
#include "templates/CableTemplateEquilibrium.h"
#include "templates/RingTrussTemplateService.h"

namespace gt::templates {

struct CableTrussTemplateOptions {
    QString name = QStringLiteral("Spoke Cable Truss");
    double outerSemiAxisX = 60.0;
    double outerSemiAxisY = 40.0;
    double innerSemiAxisX = 0.0; // <=0 时按外环 0.4 倍取值
    double innerSemiAxisY = 0.0;
    int sectorCount = 32;        // 径向榀数（环向等分数）
    int radialDivisions = 4;     // 每榀径向分段数（>=1）
    double innerRingDepth = 8.0; // 内环上下环竖向间距
    double outerRingHeight = 0.0; // 外环节点基准标高
    double innerRingHeight = 0.0; // 内环中面基准标高
    double saddleHeight = 0.0;    // 马鞍形起伏幅值：z += A*cos(2θ)
    double upperSag = 0.0;        // 上径向索抛物线拱高（向上为正）
    double lowerSag = 0.0;        // 下径向索抛物线垂度（向下为正）
    double initialForce = 100000.0;
    double upperRadialForce = 0.0;
    double lowerRadialForce = 0.0;
    double ringCableForce = 0.0;
    double cableElasticModulus = 1.95e11;
    double cableArea = 1.0e-4;
    double cableDensity = 7850.0;
    QString cableSectionLibraryKind;
    QString cableSectionName;
    QJsonObject cableSectionParameters;
    double strutElasticModulus = 2.06e11;
    double strutArea = 2.0e-4;
    double strutDensity = 7850.0;
    QString strutSectionLibraryKind;
    QString strutSectionName;
    QJsonObject strutSectionParameters;
    bool includeSupports = true;
    QString supportMode = QStringLiteral("outer_ring");
    // 外环环梁：选中后外环节点成为环梁内弦，支座移到环梁下弦。
    bool includeRingBeam = false;
    RingBeamProfile ringBeam;
    // 找力（默认）：按给定形状求自应力，最大索力取 maxCableForce；
    // 找形：径向索与内环索按给定索力求平衡形状，径向索各段水平分力相同、内环端索段取给定值。
    // 内环平衡要求环索力约为径向索水平分力的 1/(2·sin(π/榀数)) 倍，默认各索同力时找形不收敛。
    CableEquilibriumMode equilibriumMode = CableEquilibriumMode::ForceFinding;
    double maxCableForce = 100000.0;
};

struct CableTrussTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> upperRadialCableElementIds;
    std::vector<int> lowerRadialCableElementIds;
    std::vector<int> ringCableElementIds;
    std::vector<int> strutElementIds;
    std::vector<int> supportConstraintIds;
    std::vector<int> ringBeamNodeIds;
    std::vector<int> ringBeamBeamElementIds;
    CableTemplateEquilibriumResult equilibrium;
};

CableTrussTemplateOptions cableTrussTemplateOptionsFromJson(const QJsonObject& parameters);

CableTrussTemplateResult createCableTruss(gt::model::GuiModel& model,
                                          const CableTrussTemplateOptions& options);

} // namespace gt::templates
