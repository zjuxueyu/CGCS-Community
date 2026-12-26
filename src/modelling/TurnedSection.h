#pragma once

#include "modelling/SolidModelingKernel.h"
#include <QJsonArray>
#include <QJsonObject>
#include <QPointF>

namespace gt::modelling::solid {

// 保留生成旋转体的母线，避免从重新剖分的三角网格反推尺寸。起点单位 m，截面位置与直径单位 mm。
struct TurnedSection {
    QVector3D origin;
    QVector3D axis;
    std::vector<QPointF> points;

    QJsonValue toJson() const {
        if (points.empty()) return QJsonValue(QJsonValue::Undefined);
        QJsonArray rows;
        for (auto p : points) rows.append(QJsonArray{p.x(), p.y()});
        return QJsonObject{{"origin", QJsonArray{origin.x(), origin.y(), origin.z()}},
                           {"axis", QJsonArray{axis.x(), axis.y(), axis.z()}}, {"profileMm", rows}};
    }

    static TurnedSection fromJson(const QJsonObject& json) {
        const auto vector = [](const QJsonArray& values) {
            return QVector3D(float(values.at(0).toDouble()), float(values.at(1).toDouble()), float(values.at(2).toDouble()));
        };
        TurnedSection out;
        out.origin = vector(json["origin"].toArray());
        out.axis = vector(json["axis"].toArray()).normalized();
        if (out.axis.isNull()) return {};
        const auto rows = json["profileMm"].toArray();
        if (rows.size() < 3) return {};
        for (const auto& row : rows) {
            const auto pair = row.toArray();
            if (pair.size() != 2 || !pair[0].isDouble() || !pair[1].isDouble() || pair[1].toDouble() < 0.) return {};
            out.points.emplace_back(pair[0].toDouble(), pair[1].toDouble());
        }
        return out;
    }
};

TurnedSection turnedSection(const Shape& shape);
Shape withTurnedSection(const Shape& shape, const TurnedSection& section);

} // namespace gt::modelling::solid
