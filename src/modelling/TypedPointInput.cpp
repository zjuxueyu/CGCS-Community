#include <QCoreApplication>
#include "modelling/TypedPointInput.h"

#include <QRegularExpression>
#include <QStringList>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace gt::modelling {

namespace {

// 工作平面内两轴，按 X、Y、Z 的自然顺序。
std::array<int, 2> planeAxes(int normalAxis) {
    switch (normalAxis) {
    case 0:
        return {1, 2};
    case 1:
        return {0, 2};
    default:
        return {0, 1};
    }
}

bool parseNumber(const QString& token, double* value) {
    bool ok = false;
    const double parsed = token.trimmed().toDouble(&ok);
    if (!ok || !std::isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

bool finishPoint(const std::array<double, 3>& coordinates, QVector3D* point, QString* error) {
    for (double value : coordinates) {
        if (!std::isfinite(value) || std::abs(value) > 1.0e9) {
            *error = QStringLiteral("坐标超出有效范围");
            return false;
        }
    }
    *point = QVector3D(static_cast<float>(coordinates[0]),
                       static_cast<float>(coordinates[1]),
                       static_cast<float>(coordinates[2]));
    return true;
}

std::array<double, 3> toArray(const QVector3D& point) {
    return {static_cast<double>(point.x()), static_cast<double>(point.y()), static_cast<double>(point.z())};
}

} // namespace

bool parseTypedPoint(const QString& text, const TypedPointContext& context, QVector3D* point, QString* error) {
    QString ignoredError;
    if (error == nullptr) {
        error = &ignoredError;
    }
    QVector3D ignoredPoint;
    if (point == nullptr) {
        point = &ignoredPoint;
    }
    QString body = text.trimmed();
    bool relative = false;
    if (body.startsWith(QLatin1Char('@'))) {
        relative = true;
        body = body.mid(1).trimmed();
    } else if (body.startsWith(QLatin1Char('#'))) {
        body = body.mid(1).trimmed();
    }
    if (body.isEmpty()) {
        *error = QStringLiteral("请输入坐标：x,y,z、@dx,dy,dz 或距离");
        return false;
    }

    const int normalAxis = std::clamp(context.planeAxis, 0, 2);
    const std::array<int, 2> inPlane = planeAxes(normalAxis);
    const std::array<double, 3> base = context.hasBasePoint ? toArray(context.basePoint)
                                                            : std::array<double, 3>{0.0, 0.0, 0.0};

    const int angleMark = body.indexOf(QLatin1Char('<'));
    if (angleMark >= 0) {
        double distance = 0.0;
        double angleDeg = 0.0;
        if (!parseNumber(body.left(angleMark), &distance) || !parseNumber(body.mid(angleMark + 1), &angleDeg)) {
            *error = QStringLiteral("极坐标格式为 距离<角度，如 @2<45");
            return false;
        }
        std::array<double, 3> result = base;
        if (!relative) {
            result = {0.0, 0.0, 0.0};
            result[static_cast<std::size_t>(normalAxis)] = context.planeOffset;
        }
        const double angle = angleDeg * std::numbers::pi / 180.0;
        result[static_cast<std::size_t>(inPlane[0])] += distance * std::cos(angle);
        result[static_cast<std::size_t>(inPlane[1])] += distance * std::sin(angle);
        return finishPoint(result, point, error);
    }

    static const QRegularExpression separators(QStringLiteral("[,，;；\\s]+"));
    const QStringList parts = body.split(separators, Qt::SkipEmptyParts);
    if (parts.isEmpty() || parts.size() > 3) {
        *error = QStringLiteral("坐标格式为 x,y,z、x,y、@dx,dy,dz 或距离");
        return false;
    }
    std::array<double, 3> numbers = {0.0, 0.0, 0.0};
    for (int index = 0; index < parts.size(); ++index) {
        if (!parseNumber(parts[index], &numbers[static_cast<std::size_t>(index)])) {
            *error = QCoreApplication::translate("CGCS", "无法识别的数值“%1”").arg(parts[index]);
            return false;
        }
    }

    if (parts.size() == 1) {
        if (relative) {
            *error = QStringLiteral("相对坐标格式为 @dx,dy,dz 或 @dx,dy");
            return false;
        }
        if (!context.hasBasePoint) {
            *error = QStringLiteral("直接距离需要上一点，请先放置一个点或输入 x,y,z");
            return false;
        }
        const QVector3D direction = context.cursorPoint - context.basePoint;
        if (!context.hasCursorPoint || direction.lengthSquared() < 1.0e-18f) {
            *error = QStringLiteral("直接距离：先把鼠标移向目标方向，再输入距离");
            return false;
        }
        const QVector3D unit = direction.normalized();
        std::array<double, 3> result = base;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            result[axis] += numbers[0] * static_cast<double>(unit[static_cast<int>(axis)]);
        }
        return finishPoint(result, point, error);
    }

    if (parts.size() == 2) {
        std::array<double, 3> result = base;
        if (relative) {
            result[static_cast<std::size_t>(inPlane[0])] += numbers[0];
            result[static_cast<std::size_t>(inPlane[1])] += numbers[1];
        } else {
            result[static_cast<std::size_t>(normalAxis)] = context.planeOffset;
            result[static_cast<std::size_t>(inPlane[0])] = numbers[0];
            result[static_cast<std::size_t>(inPlane[1])] = numbers[1];
        }
        return finishPoint(result, point, error);
    }

    std::array<double, 3> result = numbers;
    if (relative) {
        for (std::size_t axis = 0; axis < 3; ++axis) {
            result[axis] += base[axis];
        }
    }
    return finishPoint(result, point, error);
}

bool isTypedPointCharacter(QChar character) {
    if (character >= QLatin1Char('0') && character <= QLatin1Char('9')) {
        return true;
    }
    static const QString symbols = QStringLiteral(".-+,@#<eE ，;；");
    return symbols.contains(character);
}

} // namespace gt::modelling
