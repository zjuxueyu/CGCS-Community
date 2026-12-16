#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

struct SpaceFrameTemplateOptions {
    QString kind = QStringLiteral("flat");
    QString topology = QStringLiteral("upright_square_pyramid");
    QString denseGridLayer = QStringLiteral("upper");
    QString name = QStringLiteral("Space Frame");
    double spanX = 10.0;
    double spanY = 10.0;
    int divisionsX = 10;
    int divisionsY = 10;
    double depth = 0.8;
    double rise = 2.0;
    double radius = 5.0;
    bool doubleLayer = true;
    bool includeDiagonals = true;
    bool includeSupports = false;
    QString supportMode = QStringLiteral("corners");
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

struct SpaceFrameTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> beamElementIds;
    std::vector<int> supportConstraintIds;
};

SpaceFrameTemplateOptions spaceFrameTemplateOptionsFromJson(const QJsonObject& parameters);

SpaceFrameTemplateResult createSpaceFrame(gt::model::GuiModel& model,
                                          const SpaceFrameTemplateOptions& options);

} // namespace gt::templates
