#pragma once

#include <QJsonArray>
#include <QString>
#include <QVector3D>
#include <array>
#include <vector>

namespace gt::analysis::sliding {

// SI units. The cable pulley is at center in the XY plane. Each roller axis
// is displaced by (±dx,-dy) from the pulley. points is the lower envelope
// BEFORE applying the two translations to the fixed contact tracks.
struct SlidingAssemblySpec {
    double halfSpan=.135, dx=.070, dy=.045, pulley=.012, roller=.0065, springLength=.055;
    QVector3D center;
    QJsonArray points;
    QString cadDirectory; // top.json and bottom.json. Raw source coordinates in mm.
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
