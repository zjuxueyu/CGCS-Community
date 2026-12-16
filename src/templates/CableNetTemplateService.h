#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"
#include "templates/CableTemplateEquilibrium.h"
#include "templates/RingTrussTemplateService.h"

namespace gt::templates {

struct CableNetTemplateOptions {
    QString type = QStringLiteral("saddle");
    QString name = QStringLiteral("Cable Net");
    QString boundaryShape = QStringLiteral("ellipse");
    double spanX = 20.0;
    double spanY = 20.0;
    int divisionsX = 10;
    int divisionsY = 10;
    double riseX = 2.0;
    double sagY = 2.0;
    double initialForce = 10000.0;
    double carryingForce = 0.0;
    double stabilizingForce = 0.0;
    double carryingElasticModulus = 1.95e11;
    double carryingArea = 1.0e-4;
    double carryingDensity = 7850.0;
    QString carryingSectionLibraryKind;
    QString carryingSectionName;
    QJsonObject carryingSectionParameters;
    double stabilizingElasticModulus = 1.95e11;
    double stabilizingArea = 1.0e-4;
    double stabilizingDensity = 7850.0;
    QString stabilizingSectionLibraryKind;
    QString stabilizingSectionName;
    QJsonObject stabilizingSectionParameters;
    bool includeSupports = true;
    QString supportMode = QStringLiteral("boundary");
    // 边界环梁（仅椭圆边界支持；矩形边界忽略）：选中后边界节点成为环梁内弦，
    // 支座移到环梁下弦。鞍形索网的边界为空间曲线，环梁随之呈曲面。
    bool includeRingBeam = false;
    RingBeamProfile ringBeam;
    // 找形：承重索/稳定索按给定索力求平衡形状（椭圆边界网格一般不存在自应力，默认找形）；
    // 找力：按给定形状求自应力，最大索力取 maxCableForce。
    CableEquilibriumMode equilibriumMode = CableEquilibriumMode::FormFinding;
    double maxCableForce = 10000.0;
};

struct CableNetTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> carryingCableElementIds;
    std::vector<int> stabilizingCableElementIds;
    std::vector<int> supportConstraintIds;
    std::vector<int> ringBeamNodeIds;
    std::vector<int> ringBeamBeamElementIds;
    CableTemplateEquilibriumResult equilibrium;
};

CableNetTemplateOptions cableNetTemplateOptionsFromJson(const QJsonObject& parameters);

CableNetTemplateResult createCableNet(gt::model::GuiModel& model,
                                      const CableNetTemplateOptions& options);

} // namespace gt::templates
