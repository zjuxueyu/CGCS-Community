#pragma once

#include "model/GuiModel.h"

#include <QJsonArray>
#include <QString>

#include <vector>

namespace gt::model {

struct RealJointOptions {
    QString jointType = QStringLiteral("ear_plate");
    double stubLength = 0.06;
    double earPlateLength = 0.0;
    double earPlateWidth = 0.08;
    double earPlateThickness = 0.012;
    double holeDiameter = 0.03;
    bool useFixedEarPlateDimensions = false;
    double earPlateWidthDiameterRatio = 4.0;
    double earPlateThicknessDiameterRatio = 1.5;
    double holeClearanceDiameterRatio = 5.0;
    double holeDiameterRatio = 1.25;
    double cableHeadPinDiameterRatio = 0.95;
    double cableHeadPinLengthThicknessRatio = 1.25;
    double cableHeadSocketDiameterRatio = 1.8;
    double cableHeadSocketLengthDiameterRatio = 3.0;
    double clampClearanceDiameterRatio = 0.1;
    double clampLengthDiameterRatio = 6.0;
    double clampWidthDiameterRatio = 4.0;
    double clampThicknessDiameterRatio = 3.0;
    bool clampSwapLayers = false;
    QString cableConnection = QStringLiteral("fixed"); // fixed / sliding / friction
    QString beamConnection = QStringLiteral("rigid"); // rigid / spherical / revolute
    double bodyDiameter = 0.16;
    double bodyWallThickness = 0.0; // zero = solid
    double plateThickness = 0.012;
    double connectionLength = 0.08;
    double forkClearance = 0.002;
    double minimumClearance = 0.001;
    gt::math::Vector3 localAxis = gt::math::Vector3(0.0, 0.0, 1.0);
    int boltCount = 6;
    double boltDiameter = 0.012;
    double boltCircleDiameter = 0.12;
    double flangeGap = 0.002;
    QString supportMode = QStringLiteral("none"); // none / pinned / fixed / roller
    double saddleRadius = 0.08;
    int saddleSegments = 12;
    double beamElasticModulus = 2.06e11;
    double beamArea = 1.0e-4;
    double beamInertiaY = 1.0e-8;
    double beamInertiaZ = 1.0e-8;
    double beamTorsionConstant = 1.0e-8;
    double beamDensity = 0.0;
    double beamPoissonRatio = 0.3;
    // Bolt-ball joint (JGJ 7-2010 5.3): ball diameter from the code formulas unless
    // fixed by bodyDiameter; bolts sized for ratio x member area x steel strength.
    bool boltBallAutoDiameter = true;
    double boltBallMemberStrength = 215.0; // MPa, design strength f of the tube steel
    double boltBallForceRatio = 1.0;       // design axial force / (A f)
    bool lightweightPreview = false;
};

struct RealJointBuildResult {
    bool success = false;
    QString message;
    std::vector<int> createdNodeIds;
    std::vector<int> createdSubnodeIds;
    std::vector<int> updatedCableElementIds;
    std::vector<int> convertedStrutElementIds;
    std::vector<int> createdBeamElementIds;
    std::vector<int> updatedBeamElementIds;
    std::vector<int> migratedLoadIds;
    std::vector<int> migratedConstraintIds;
    std::vector<int> updatedNodeIds;
    std::vector<int> createdElementIds;
    std::vector<int> createdConstraintIds;
    QStringList warnings;
};

RealJointBuildResult createBasicRealJoints(GuiModel* model,
                                           const std::vector<int>& nodeIds,
                                           const std::vector<int>& subnodeIds,
                                           const RealJointOptions& options);

QJsonArray idsToJsonArray(const std::vector<int>& ids);
QJsonArray warningsToJsonArray(const QStringList& warnings);
QStringList realJointTypes();
QString realJointTypeName(const QString& type);
QJsonObject realJointOptionsToJson(const RealJointOptions& options);
RealJointOptions realJointOptionsFromJson(const QJsonObject& object);
bool isEditableRealJoint(const GeneralizedNode& node);

} // namespace gt::model
