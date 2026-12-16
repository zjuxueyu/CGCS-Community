#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

namespace gt::sections {

// Section-plane coordinates follow the beam convention shared by the solver,
// the viewport and stress recovery: y runs along the section width (local y),
// z along the section height (local z). Iy = integral of z^2 dA (bending about
// local y), Iz = integral of y^2 dA. Products of inertia are not modelled, so
// angle sections keep using their geometric (not principal) axes.

// Axis-aligned rectangular piece used to display a plate-assembled section.
struct SectionPlate {
    double centerY = 0.0;
    double centerZ = 0.0;
    double width = 0.0;   // extent along y
    double height = 0.0;  // extent along z
};

struct SectionGeometry {
    QString shape;
    bool valid = false;
    // Round outline (solid bar or tube); outerDiameter/innerDiameter describe it
    // and `plates` stays empty.
    bool round = false;
    double outerDiameter = 0.0;
    double innerDiameter = 0.0;
    // Display pieces with the centroid at the origin. Rolled fillets, toe
    // rounding and flange taper are included in the properties but not here.
    std::vector<SectionPlate> plates;
    double area = 0.0;
    double inertiaY = 0.0;
    double inertiaZ = 0.0;
    double torsionConstant = 0.0;
    // Largest fibre distance from the centroid along y / z.
    double extremeY = 0.0;
    double extremeZ = 0.0;
    // Bounding box of the outline.
    double width = 0.0;
    double height = 0.0;
};

struct SectionShapeInfo {
    QString key;
    QString label;
};

// Parametric shapes offered by the section dialog, in display order. Cable
// sections are a library kind of their own and are not listed here.
const std::vector<SectionShapeInfo>& parametricSectionShapes();

// Human readable label for a section library kind or shape key; empty when
// the kind is unknown.
QString sectionShapeLabel(const QString& kind);

// Computes properties and display pieces from `sectionParameters` (lengths in
// metres, keyed as written by SectionSelectionDialog). Optional rolled-profile
// keys: rootRadius, toeRadius, flangeSlope (h/channel), cornerRadius (box).
SectionGeometry computeSectionGeometry(const QJsonObject& sectionParameters);

} // namespace gt::sections
