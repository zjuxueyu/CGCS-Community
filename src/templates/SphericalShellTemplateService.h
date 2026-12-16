#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

struct SphericalShellTemplateOptions {
    QString type = QStringLiteral("kiewitt");
    QString name = QStringLiteral("Spherical Shell");
    double span = 30.0;
    double rise = 5.0;
    int radialDivisions = 6;
    int circumferentialDivisions = 24;
    int frequency = 0;
    bool includeSupports = false;
    QString supportMode = QStringLiteral("boundary");
    double elasticModulus = 2.06e11;
    double area = 1.0e-4;
    double inertiaY = 1.0e-8;
    double inertiaZ = 1.0e-8;
    double torsionConstant = 1.0e-8;
    double density = 7850.0;
    double poissonRatio = 0.3;
    QString sectionLibraryKind;
    QString sectionName;
    QJsonObject sectionParameters;
};

struct SphericalShellTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> beamElementIds;
    std::vector<int> supportConstraintIds;
};

SphericalShellTemplateOptions sphericalShellTemplateOptionsFromJson(const QJsonObject& parameters);

SphericalShellTemplateResult createSphericalShell(gt::model::GuiModel& model,
                                                  const SphericalShellTemplateOptions& options);

} // namespace gt::templates
