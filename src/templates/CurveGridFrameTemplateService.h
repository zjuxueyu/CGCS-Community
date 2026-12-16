#pragma once

#include <QJsonObject>
#include <QString>
#include <QVector3D>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

struct CurveGridFrameTemplateOptions {
    QString name = QStringLiteral("Curve Grid Frame");
    std::vector<QVector3D> curvePoints;
    double width = 10.0;
    int widthDivisions = 5;
    int curveDivisions = 0;
    double targetCurveGridLength = 0.0;
    double depth = 0.8;
    QVector3D widthDirection = QVector3D(0.0f, 1.0f, 0.0f);
    QVector3D layerOffsetDirection = QVector3D(0.0f, 0.0f, -1.0f);
    bool centerWidth = true;
    bool includeSupports = false;
    QString supportMode = QStringLiteral("curve_ends");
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

struct CurveGridFrameTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> beamElementIds;
    std::vector<int> supportConstraintIds;
};

CurveGridFrameTemplateOptions curveGridFrameTemplateOptionsFromJson(const QJsonObject& parameters);

CurveGridFrameTemplateResult createCurveGridFrame(gt::model::GuiModel& model,
                                                  const CurveGridFrameTemplateOptions& options);

} // namespace gt::templates
