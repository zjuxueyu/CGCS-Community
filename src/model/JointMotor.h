#pragma once
#include <QStringList>
#include <QJsonArray>
#include <array>
#include <vector>

namespace gt::model {
// SI units. The coordinate is relative to the reference configuration.
// Each row contains t, position, speed and feed-forward effort.
struct JointMotor {
    QString axis = "rotation"; // rotation, translation, x/y/z (spherical)
    QString mode = "position"; // position, velocity, effort, power, ideal
    bool enabled = true;
    double kp=40., kd=3., limit=12., power=0., speed=0.;
    std::vector<std::array<double,4>> points{{0.,0.,0.,0.}};
    bool limitsEnabled = false;
    double lowerLimit = 0., upperLimit = 0., limitStiffness = 1000., limitDamping = 10.;
    bool idealVelocity = false; // In ideal mode, integrate the speed column from the reference pose.
    bool operator==(const JointMotor&) const = default;
};
using JointMotors = std::vector<JointMotor>;
QStringList jointMotorAxes(const QString& jointType);
bool validateJointMotors(const QString& jointType, const JointMotors&, QString* error=nullptr);
QJsonArray jointMotorsToJson(const JointMotors&);
JointMotors jointMotorsFromJson(const QJsonArray&, const QString& jointType);

struct MotorChannel {
    int jointId = 0;
    QString name;
    std::vector<int> solverIds;
    JointMotor motor;
};
struct MotorHistory {
    int jointId = 0;
    QString name;
    QString axis;
    // t, target position, position, target speed, speed, effort, power.
    std::vector<std::array<double,7>> samples;
    // Snapshot the active task settings, independent of later edits to the model.
    QString mode;
    double effortLimit = 0., powerLimit = 0., speedLimit = 0.;
};
}
