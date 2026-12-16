#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

struct InflatableCapsuleTemplateOptions {
    QString name = QStringLiteral("半胶囊型充气膜");
    bool halfCapsule = true;
    double length = 20.0;
    double radius = 3.0;
    double cylinderLength = 0.0;
    QString meshDensity = QStringLiteral("fine");
    double targetMeshLength = 0.0;
    double targetMeridianMeshLength = 0.0;
    double targetCircumferentialMeshLength = 0.0;
    int targetMembraneElementCount = 10000;
    int axialDivisions = 24;
    int capDivisions = 10;
    int circumferentialDivisions = 28;
    bool explicitAxialDivisions = false;
    bool explicitCapDivisions = false;
    bool explicitCircumferentialDivisions = false;
    bool cutAwareCapMesh = true;
    int capSectorCount = 12;
    double membraneE = 5.0e8;
    double membraneThickness = 1.0e-3;
    double membranePoissonRatio = 0.30;
    double membraneDensity = 1200.0;
    bool createInflationLoad = true;
    QString pressureMode = QStringLiteral("constant_pressure");
    double initialGaugePressure = 300.0;
    double externalPressure = 101325.0;
    double gasTemperature = 293.15;
    double volumeRegularization = 0.0;
    bool reversePressureDirection = false;
    bool includeSupports = true;
    QString supportMode = QStringLiteral("boundary");
    bool includeHoopCables = true;
    bool includeLongitudinalCables = false;
    bool includeHelicalCables = false;
    bool continuousCables = true;
    bool geodesicCables = true;
    bool alignMeshToCables = true;
    int hoopCableEvery = 5;
    int longitudinalCableCount = 8;
    int helicalCableCount = 8;
    int helicalPitchRings = 8;
    double cableForce = 5000.0;
    double hoopCableForce = 0.0;
    double longitudinalCableForce = 0.0;
    double helicalCableForce = 0.0;
    double cableE = 1.60e11;
    double cableA = 8.0e-5;
    double cableDensity = 7850.0;
    QString cableSectionLibraryKind;
    QString cableSectionName;
    QJsonObject cableSectionParameters;
};

struct InflatableCapsuleTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> membraneElementIds;
    std::vector<int> hoopCableElementIds;
    std::vector<int> longitudinalCableElementIds;
    std::vector<int> helicalCableElementIds;
    std::vector<int> supportConstraintIds;
    int loadGroupId = 0;
    int inflationLoadId = 0;
};

InflatableCapsuleTemplateOptions inflatableCapsuleTemplateOptionsFromJson(const QJsonObject& parameters);

// Resolves mesh-density presets, target lengths and cable alignment into the
// divisions createInflatableCapsule() actually meshes with.
InflatableCapsuleTemplateOptions resolvedInflatableCapsuleOptions(const InflatableCapsuleTemplateOptions& options);

// Node count of the mesh createInflatableCapsule() would build, without building it.
int estimatedInflatableCapsuleNodeCount(const InflatableCapsuleTemplateOptions& options);

InflatableCapsuleTemplateResult createInflatableCapsule(gt::model::GuiModel& model,
                                                        const InflatableCapsuleTemplateOptions& options);

} // namespace gt::templates
