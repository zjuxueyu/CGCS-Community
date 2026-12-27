#pragma once

#include <QJsonArray>
#include <QString>
#include <QVector3D>
#include <array>
#include <vector>

namespace gt::analysis::sliding {

// Dimensions from 1010加工_上部, in metres. IGES XY measured from
// the lower corner of the raw part. Each shaft is supported on both sides.
namespace upper1010 {
inline constexpr double shaftX=.053, shaftY=.075, halfThickness=.014;
inline constexpr double dx=(.144-.006)/2., dy=shaftX-.006;
inline constexpr double pocketHalfWidth=.012;
}

// SI units. The cable pulley is at center in the XY plane. Each roller axis
// is displaced by (±dx,-dy) from the pulley. points is the lower envelope
// BEFORE applying the two translations to the fixed contact tracks.
struct SlidingAssemblySpec {
    double halfSpan=.135, dx=upper1010::dx, dy=upper1010::dy, pulley=.012, roller=.0065, springLength=.055;
    QVector3D center;
    QJsonArray points;
    QString cadDirectory; // Optional offline mesh directory for batch tests.
    QString upperFile, lowerFile; // Native IGES input in mm.
    double springLengthB=0.;
};

struct SlidingPart {
    QString name, color;
    bool moving=false;
    std::vector<QVector3D> vertices;
    std::vector<std::array<int,3>> triangles;
    QString key; // "base" and "carriage" identify the two primary solids.
};

std::vector<SlidingPart> slidingAssemblyGeometry(const SlidingAssemblySpec& spec);

} // namespace gt::analysis::sliding
