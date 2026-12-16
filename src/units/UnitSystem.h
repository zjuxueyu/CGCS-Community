#pragma once

#include <QString>
#include <QVector>

namespace gt::units {

enum class Quantity {
    Length,
    Force,
    Mass,
    Density,
    ElasticModulus,
    Area,
    Inertia,
    AxialRigidity,
    LineStiffness,
    DistributedLineLoad,
    SurfaceLoad,
    Angle,
    RotationalStiffness
};

struct UnitDef {
    QString id;
    QString label;
    double toSiFactor = 1.0;
};

const QVector<UnitDef>& unitsFor(Quantity quantity);
QString defaultUnitId(Quantity quantity);
double toSi(Quantity quantity, double value, const QString& unitId);
double fromSi(Quantity quantity, double siValue, const QString& unitId);
QString normalizedUnitId(Quantity quantity, const QString& unitId);

} // namespace gt::units
