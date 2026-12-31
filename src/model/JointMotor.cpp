#include "model/GuiModel.h"

#include <QSet>
#include <cmath>
#include <stdexcept>

namespace gt::model {
QStringList jointMotorAxes(const QString &type) {
    const auto key = type.trimmed().toLower();
    if (key == "revolute")
        return {"rotation"};
    if (key == "prismatic")
        return {"translation"};
    if (key == "cylindrical")
        return {"rotation", "translation"};
    if (key == "spherical")
        return {"x", "y", "z"};
    return {};
}

bool validateJointMotors(const QString &type, const JointMotors &list, QString *error) {
    auto fail = [&](const QString &message) {
        if (error)
            *error = message;
        return false;
    };
    QSet<QString> seen;
    for (const auto &m : list) {
        if (!jointMotorAxes(type).contains(m.axis) || seen.contains(m.axis))
            return fail("Invalid or repeated joint motor axis.");
        seen.insert(m.axis);
        const bool ideal = m.mode == "ideal";
        if (!ideal && m.mode != "position" && m.mode != "velocity" && m.mode != "effort" && m.mode != "power")
            return fail("Unknown joint control mode.");
        for (double v : {m.kp, m.kd, m.power, m.speed, m.limit})
            if (!std::isfinite(v) || v < 0)
                return fail("Motor limits and feedback gains must be finite and nonnegative.");
        if (m.idealVelocity && (!ideal || m.limitsEnabled))
            return fail("A prescribed speed requires an ideal drive without joint stops.");
        if (ideal && !m.idealVelocity && (m.points.empty() || m.points.front()[0] != 0. || m.points.front()[1] != 0.))
            return fail("Ideal drive must start at zero time and zero relative position.");
        if ((!ideal && m.limit <= 0) || m.points.empty())
            return fail("Set a positive effort limit and a trajectory.");
        if ((m.mode == "position" && m.kp <= 0) || (m.mode == "velocity" && m.kd <= 0))
            return fail("Position control needs Kp > 0. Velocity control needs Kd > 0.");
        if (!std::isfinite(m.lowerLimit) || !std::isfinite(m.upperLimit)
            || !std::isfinite(m.limitStiffness) || !std::isfinite(m.limitDamping))
            return fail("Joint limits must be finite.");
        if (m.limitsEnabled) {
            if (m.lowerLimit >= m.upperLimit || m.limitStiffness <= 0 || m.limitDamping < 0)
                return fail("Joint stops require lower < upper, positive stiffness and nonnegative damping.");
            if (m.axis != "translation"
                && (m.lowerLimit <= -std::acos(-1.) || m.upperLimit >= std::acos(-1.)))
                return fail("Angular joint limits must lie strictly between -180 and 180 degrees.");
        }
        double previous = -1.;
        for (const auto &row : m.points) {
            for (double v : row)
                if (!std::isfinite(v))
                    return fail("Invalid trajectory value.");
            if (row[0] < 0 || row[0] <= previous)
                return fail("Motor times must be nonnegative and strictly increasing.");
            if (ideal && m.limitsEnabled && (row[1] < m.lowerLimit || row[1] > m.upperLimit))
                return fail("Ideal position conflicts with joint travel limits.");
            previous = row[0];
        }
    }
    return true;
}
QJsonArray jointMotorsToJson(const JointMotors &list) {
    QJsonArray a;
    for (auto &m : list) {
        QJsonArray pts;
        for (auto &p : m.points)
            pts.append(QJsonArray{p[0], p[1], p[2], p[3]});
        QJsonObject spec = {{"axis", m.axis},
                             {"mode", m.mode},
                             {"enabled", m.enabled},
                             {"kp", m.kp},
                             {"kd", m.kd},
                             {"limit", m.limit},
                             {"power", m.power},
                             {"speed", m.speed},
                             {"limitsEnabled", m.limitsEnabled},
                             {"lowerLimit", m.lowerLimit},
                             {"upperLimit", m.upperLimit},
                             {"limitStiffness", m.limitStiffness},
                             {"limitDamping", m.limitDamping},
                             {"points", pts}};
        if (m.idealVelocity)
            spec.insert("idealVelocity", true);
        a.append(spec);
    }
    return a;
}
JointMotors jointMotorsFromJson(const QJsonArray &a, const QString &type) {
    JointMotors list;
    for (auto item : a) {
        const auto o = item.toObject();
        JointMotor m;
        m.axis = o["axis"].toString();
        m.mode = o["mode"].toString();
        m.enabled = o["enabled"].toBool(true);
        const double fallback = m.mode == "ideal" ? 0. : -1.;
        m.kp = o["kp"].toDouble(fallback);
        m.kd = o["kd"].toDouble(fallback);
        m.limit = o["limit"].toDouble(fallback);
        m.power = o["power"].toDouble(0);
        m.speed = o["speed"].toDouble(0);
        for (const auto key : {"enabled", "limitsEnabled", "idealVelocity"})
            if (o.contains(key) && !o[key].isBool())
                throw std::invalid_argument("Invalid joint motor switch.");
        for (const auto key : {"power", "speed", "lowerLimit", "upperLimit", "limitStiffness", "limitDamping"})
            if (o.contains(key) && !o[key].isDouble())
                throw std::invalid_argument("Invalid joint motor setting.");
        m.limitsEnabled = o["limitsEnabled"].toBool(false);
        m.idealVelocity = o["idealVelocity"].toBool(false);
        m.lowerLimit = o["lowerLimit"].toDouble(m.lowerLimit);
        m.upperLimit = o["upperLimit"].toDouble(m.upperLimit);
        m.limitStiffness = o["limitStiffness"].toDouble(m.limitStiffness);
        m.limitDamping = o["limitDamping"].toDouble(m.limitDamping);
        m.points.clear();
        for (auto p : o["points"].toArray()) {
            auto row = p.toArray();
            if (row.size() != 4 || !row[0].isDouble() || !row[1].isDouble() || !row[2].isDouble() ||
                !row[3].isDouble())
                throw std::invalid_argument("Invalid joint motor point.");
            m.points.push_back({row[0].toDouble(), row[1].toDouble(), row[2].toDouble(), row[3].toDouble()});
        }
        list.push_back(m);
    }
    QString error;
    if (!validateJointMotors(type, list, &error))
        throw std::invalid_argument(error.toStdString());
    return list;
}
bool GuiModel::setConstraintMotors(int id, const JointMotors &motors, QString *error) {
    for (auto &c : constraints_)
        if (c.id == id) {
            if (!validateJointMotors(c.type, motors, error))
                return false;
            c.motors = motors;
            clearSolutionGuess();
            return true;
        }
    if (error)
        *error = "Joint not found.";
    return false;
}
bool GuiModel::hasActiveJointMotors() const {
    for (auto &c : constraints_)
        for (auto &m : c.motors)
            if (m.enabled)
                return true;
    return false;
}
} // namespace gt::model
