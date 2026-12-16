#include "units/UnitSystem.h"

#include <cmath>

namespace gt::units {
namespace {

const QVector<UnitDef> kLengthUnits = {
    {QStringLiteral("m"), QStringLiteral("m"), 1.0},
    {QStringLiteral("cm"), QStringLiteral("cm"), 1.0e-2},
    {QStringLiteral("mm"), QStringLiteral("mm"), 1.0e-3},
};

const QVector<UnitDef> kForceUnits = {
    {QStringLiteral("N"), QStringLiteral("N"), 1.0},
    {QStringLiteral("kN"), QStringLiteral("kN"), 1.0e3},
};

const QVector<UnitDef> kMassUnits = {
    {QStringLiteral("kg"), QStringLiteral("kg"), 1.0},
    {QStringLiteral("t"), QStringLiteral("t"), 1.0e3},
};

const QVector<UnitDef> kDensityUnits = {
    {QStringLiteral("kg/m3"), QStringLiteral("kg/m3"), 1.0},
    {QStringLiteral("t/m3"), QStringLiteral("t/m3"), 1.0e3},
};

const QVector<UnitDef> kElasticModulusUnits = {
    {QStringLiteral("Pa"), QStringLiteral("Pa"), 1.0},
    {QStringLiteral("MPa"), QStringLiteral("MPa"), 1.0e6},
    {QStringLiteral("GPa"), QStringLiteral("GPa"), 1.0e9},
};

const QVector<UnitDef> kAreaUnits = {
    {QStringLiteral("m2"), QStringLiteral("m2"), 1.0},
    {QStringLiteral("mm2"), QStringLiteral("mm2"), 1.0e-6},
};

const QVector<UnitDef> kInertiaUnits = {
    {QStringLiteral("m4"), QStringLiteral("m4"), 1.0},
    {QStringLiteral("mm4"), QStringLiteral("mm4"), 1.0e-12},
};

const QVector<UnitDef> kAxialRigidityUnits = {
    {QStringLiteral("N"), QStringLiteral("N"), 1.0},
    {QStringLiteral("kN"), QStringLiteral("kN"), 1.0e3},
};

const QVector<UnitDef> kLineStiffnessUnits = {
    {QStringLiteral("N/m"), QStringLiteral("N/m"), 1.0},
    {QStringLiteral("kN/m"), QStringLiteral("kN/m"), 1.0e3},
};

const QVector<UnitDef> kRotationalStiffnessUnits = {
    {QStringLiteral("Nm/rad"), QStringLiteral("N·m/rad"), 1.0},
    {QStringLiteral("kNm/rad"), QStringLiteral("kN·m/rad"), 1.0e3},
};

const QVector<UnitDef> kDistributedLineLoadUnits = {
    {QStringLiteral("N/m"), QStringLiteral("N/m"), 1.0},
    {QStringLiteral("kN/m"), QStringLiteral("kN/m"), 1.0e3},
};

const QVector<UnitDef> kSurfaceLoadUnits = {
    {QStringLiteral("N/m2"), QStringLiteral("N/m2"), 1.0},
    {QStringLiteral("kN/m2"), QStringLiteral("kN/m2"), 1.0e3},
    {QStringLiteral("kPa"), QStringLiteral("kPa"), 1.0e3},
};

const QVector<UnitDef> kAngleUnits = {
    {QStringLiteral("rad"), QStringLiteral("rad"), 1.0},
    {QStringLiteral("deg"), QStringLiteral("deg"), 3.141592653589793238462643383279502884 / 180.0},
};

const QVector<UnitDef>& fallbackUnits() {
    return kLengthUnits;
}

double factorFor(Quantity quantity, const QString& unitId) {
    const QString normalized = normalizedUnitId(quantity, unitId);
    for (const UnitDef& unit : unitsFor(quantity)) {
        if (unit.id == normalized) {
            return unit.toSiFactor;
        }
    }
    return 1.0;
}

} // namespace

const QVector<UnitDef>& unitsFor(Quantity quantity) {
    switch (quantity) {
    case Quantity::Length:
        return kLengthUnits;
    case Quantity::Force:
        return kForceUnits;
    case Quantity::Mass:
        return kMassUnits;
    case Quantity::Density:
        return kDensityUnits;
    case Quantity::ElasticModulus:
        return kElasticModulusUnits;
    case Quantity::Area:
        return kAreaUnits;
    case Quantity::Inertia:
        return kInertiaUnits;
    case Quantity::AxialRigidity:
        return kAxialRigidityUnits;
    case Quantity::LineStiffness:
        return kLineStiffnessUnits;
    case Quantity::RotationalStiffness:
        return kRotationalStiffnessUnits;
    case Quantity::DistributedLineLoad:
        return kDistributedLineLoadUnits;
    case Quantity::SurfaceLoad:
        return kSurfaceLoadUnits;
    case Quantity::Angle:
        return kAngleUnits;
    }
    return fallbackUnits();
}

QString defaultUnitId(Quantity quantity) {
    const QVector<UnitDef>& units = unitsFor(quantity);
    return units.isEmpty() ? QString() : units.front().id;
}

double toSi(Quantity quantity, double value, const QString& unitId) {
    return value * factorFor(quantity, unitId);
}

double fromSi(Quantity quantity, double siValue, const QString& unitId) {
    const double factor = factorFor(quantity, unitId);
    return factor != 0.0 ? siValue / factor : siValue;
}

QString normalizedUnitId(Quantity quantity, const QString& unitId) {
    const QString trimmed = unitId.trimmed();
    for (const UnitDef& unit : unitsFor(quantity)) {
        if (unit.id.compare(trimmed, Qt::CaseInsensitive) == 0
            || unit.label.compare(trimmed, Qt::CaseInsensitive) == 0) {
            return unit.id;
        }
    }
    return defaultUnitId(quantity);
}

} // namespace gt::units
