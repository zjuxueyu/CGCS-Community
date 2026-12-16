#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"
#include "templates/CableTemplateEquilibrium.h"
#include "templates/RingTrussTemplateService.h"

namespace gt::templates {

struct CableDomeTemplateOptions {
    QString type = QStringLiteral("rib_ring");
    QString name = QStringLiteral("Cable Dome");
    double span = 30.0;
    double rise = 0.0;
    int ringCount = 4;
    int sectorCount = 24;
    double strutDrop = 0.0;
    double centerStrutDrop = 0.0;
    std::vector<double> ringStrutDrops;
    std::vector<double> strutDrops;
    double initialForce = 10000.0;
    double ridgeCableForce = 0.0;
    double hoopCableForce = 0.0;
    double diagonalCableForce = 0.0;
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
    QString supportMode = QStringLiteral("boundary");
    // 边界环梁：选中后边界环节点成为环梁内弦，支座移到环梁下弦。
    bool includeRingBeam = false;
    RingBeamProfile ringBeam;
    // 找力：按给定形状求对称自应力模态，最大索力取 maxCableForce（默认）；
    // 找形：脊索/环索/斜索按给定索力求平衡形状。
    CableEquilibriumMode equilibriumMode = CableEquilibriumMode::ForceFinding;
    double maxCableForce = 10000.0;
};

struct CableDomeTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> ridgeCableElementIds;
    std::vector<int> hoopCableElementIds;
    std::vector<int> diagonalCableElementIds;
    std::vector<int> strutElementIds;
    std::vector<int> supportConstraintIds;
    std::vector<int> ringBeamNodeIds;
    std::vector<int> ringBeamBeamElementIds;
    CableTemplateEquilibriumResult equilibrium;
};

CableDomeTemplateOptions cableDomeTemplateOptionsFromJson(const QJsonObject& parameters);

CableDomeTemplateResult createCableDome(gt::model::GuiModel& model,
                                        const CableDomeTemplateOptions& options);

} // namespace gt::templates
