#pragma once
#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonObject>
#include <stdexcept>
#include <vector>

namespace gt::analysis::robot {
using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using Vec = Eigen::VectorXd;
using Mat = Eigen::MatrixXd;
using Obj = QJsonObject;
using Arr = QJsonArray;
inline void check(bool ok, QString reason) {
    if (!ok)
        throw std::invalid_argument(reason.toStdString());
}

enum Kind { Fixed, Hinge, Slide };
enum Shape { Sphere = 2, Capsule = 3, Cylinder = 5, Box = 6 };
struct Link {
    int parent = 0, dof = -1;
    Kind kind = Fixed;
    QString name, joint;
    V3 offset = V3::Zero(), axis = V3::UnitZ(), com = V3::Zero();
    M3 frame = M3::Identity(), I = M3::Zero();
    double mass = 0, damping = 0, loss = 0, rotor = 0, spring = 0, lo = -1e10, hi = 1e10, limit = 1e10;
};
struct Geometry {
    int link = 0, type = Sphere;
    V3 center = V3::Zero(), size = V3::Zero();
    M3 axes = M3::Identity();
    double friction = 0.55;
};
struct Model {
    std::vector<Link> links{Link{}};
    std::vector<Geometry> shapes;
    bool floating = false;
    int n = 0;
    int add(Link b) {
        if (b.kind != Fixed)
            b.dof = n++;
        links.push_back(b);
        return int(links.size()) - 1;
    }
    const Link &byJoint(QString name) const {
        for (const auto &b : links)
            if (b.dof >= 0 && b.joint == name)
                return b;
        throw std::invalid_argument(("Missing joint " + name).toStdString());
    }
};
Model loadModel(const Obj &spec);
} // namespace gt::analysis::robot
