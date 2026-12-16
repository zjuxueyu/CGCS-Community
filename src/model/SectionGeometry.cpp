#include "model/SectionGeometry.h"

#include "model/SectionTorsion.h"

#include <QJsonValue>

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <numbers>

namespace gt::sections {

namespace {

constexpr double kPi = std::numbers::pi;

struct Point {
    double y = 0.0;
    double z = 0.0;
};

using Polygon = std::vector<Point>;

struct AreaMoments {
    double area = 0.0;
    double firstY = 0.0;   // integral of y dA
    double firstZ = 0.0;   // integral of z dA
    double secondY = 0.0;  // integral of y^2 dA
    double secondZ = 0.0;  // integral of z^2 dA
};

// Geometry of one shape in its own construction frame, before it is moved to
// the centroid.
struct ShapeBuild {
    AreaMoments moments;
    std::vector<Point> outlinePoints;
    std::vector<SectionPlate> plates;
    double torsionConstant = 0.0;
};

double numberValue(const QJsonValue& value) {
    if (value.isDouble()) {
        return value.toDouble();
    }
    if (value.isString()) {
        bool ok = false;
        const double parsed = value.toString().toDouble(&ok);
        if (ok) {
            return parsed;
        }
    }
    return std::numeric_limits<double>::quiet_NaN();
}

// Positive length in metres; accepts each key and its "_m" spelling.
double lengthParameter(const QJsonObject& parameters, std::initializer_list<const char*> keys) {
    for (const char* key : keys) {
        const QString name = QString::fromLatin1(key);
        for (const QString& candidate : {name, name + QStringLiteral("_m")}) {
            const double value = numberValue(parameters.value(candidate));
            if (std::isfinite(value) && value > 0.0) {
                return value;
            }
        }
    }
    return 0.0;
}

double ratioParameter(const QJsonObject& parameters, const char* key) {
    const double value = numberValue(parameters.value(QString::fromLatin1(key)));
    return std::isfinite(value) && value > 0.0 ? value : 0.0;
}

Point direction(double y, double z) {
    const double length = std::hypot(y, z);
    return length > 0.0 ? Point{y / length, z / length} : Point{};
}

Polygon rectangle(double y0, double z0, double y1, double z1) {
    return {{y0, z0}, {y1, z0}, {y1, z1}, {y0, z1}};
}

// Region between a corner and the arc of radius `radius` tangent to both of its
// edges. `u` and `v` are unit vectors along the edges, pointing away from the
// corner. It is added at re-entrant corners (root fillets) and removed at
// convex ones (toe and tube corner rounding).
Polygon cornerRegion(const Point& corner, const Point& u, const Point& v, double radius) {
    const double theta = std::acos(std::clamp(u.y * v.y + u.z * v.z, -1.0, 1.0));
    if (!(radius > 0.0) || theta < 1.0e-6 || theta > kPi - 1.0e-6) {
        return {};
    }
    const double tangentLength = radius / std::tan(0.5 * theta);
    const Point start{corner.y + tangentLength * u.y, corner.z + tangentLength * u.z};
    const Point end{corner.y + tangentLength * v.y, corner.z + tangentLength * v.z};
    const Point bisector = direction(u.y + v.y, u.z + v.z);
    const double centerDistance = radius / std::sin(0.5 * theta);
    const Point center{corner.y + centerDistance * bisector.y, corner.z + centerDistance * bisector.z};
    const double startAngle = std::atan2(start.z - center.z, start.y - center.y);
    double sweep = std::atan2(end.z - center.z, end.y - center.y) - startAngle;
    if (sweep > kPi) {
        sweep -= 2.0 * kPi;
    } else if (sweep < -kPi) {
        sweep += 2.0 * kPi;
    }
    constexpr int kArcSegments = 12;
    Polygon region;
    region.reserve(kArcSegments + 2);
    region.push_back(corner);
    for (int index = 0; index <= kArcSegments; ++index) {
        const double angle = startAngle + sweep * static_cast<double>(index) / kArcSegments;
        region.push_back({center.y + radius * std::cos(angle), center.z + radius * std::sin(angle)});
    }
    return region;
}

// Adds (sign > 0) or removes (sign < 0) a simple polygon of either orientation.
void addPolygon(ShapeBuild* build, const Polygon& polygon, double sign) {
    const std::size_t count = polygon.size();
    if (count < 3) {
        return;
    }
    AreaMoments local;
    for (std::size_t index = 0; index < count; ++index) {
        const Point& a = polygon[index];
        const Point& b = polygon[(index + 1) % count];
        const double cross = a.y * b.z - b.y * a.z;
        local.area += cross / 2.0;
        local.firstY += (a.y + b.y) * cross / 6.0;
        local.firstZ += (a.z + b.z) * cross / 6.0;
        local.secondY += (a.y * a.y + a.y * b.y + b.y * b.y) * cross / 12.0;
        local.secondZ += (a.z * a.z + a.z * b.z + b.z * b.z) * cross / 12.0;
    }
    const double scale = local.area < 0.0 ? -sign : sign;
    build->moments.area += scale * local.area;
    build->moments.firstY += scale * local.firstY;
    build->moments.firstZ += scale * local.firstZ;
    build->moments.secondY += scale * local.secondY;
    build->moments.secondZ += scale * local.secondZ;
    if (sign > 0.0) {
        build->outlinePoints.insert(build->outlinePoints.end(), polygon.begin(), polygon.end());
    }
}

void addPlate(ShapeBuild* build, double y0, double z0, double y1, double z1) {
    const double minY = std::min(y0, y1);
    const double maxY = std::max(y0, y1);
    const double minZ = std::min(z0, z1);
    const double maxZ = std::max(z0, z1);
    if (maxY - minY > 0.0 && maxZ - minZ > 0.0) {
        build->plates.push_back({0.5 * (minY + maxY), 0.5 * (minZ + maxZ), maxY - minY, maxZ - minZ});
    }
}

// Welded plate: material and display piece at once.
void addSolidPlate(ShapeBuild* build, double y0, double z0, double y1, double z1) {
    if (std::abs(y1 - y0) > 0.0 && std::abs(z1 - z0) > 0.0) {
        addPolygon(build, rectangle(y0, z0, y1, z1), 1.0);
        addPlate(build, y0, z0, y1, z1);
    }
}

bool buildRectangular(const QJsonObject& parameters, ShapeBuild* build) {
    const double width = lengthParameter(parameters, {"outerWidth", "width"});
    const double height = lengthParameter(parameters, {"outerHeight", "height"});
    if (!(width > 0.0) || !(height > 0.0)) {
        return false;
    }
    const double innerWidth = std::min(lengthParameter(parameters, {"innerWidth"}), width);
    const double innerHeight = std::min(lengthParameter(parameters, {"innerHeight"}), height);
    const bool hollow = innerWidth > 0.0 && innerHeight > 0.0;
    const double hw = 0.5 * width;
    const double hh = 0.5 * height;
    addPolygon(build, rectangle(-hw, -hh, hw, hh), 1.0);
    if (hollow) {
        const double ihw = 0.5 * innerWidth;
        const double ihh = 0.5 * innerHeight;
        addPolygon(build, rectangle(-ihw, -ihh, ihw, ihh), -1.0);
        addPlate(build, -hw, ihh, hw, hh);
        addPlate(build, -hw, -hh, hw, -ihh);
        addPlate(build, -hw, -ihh, -ihw, ihh);
        addPlate(build, ihw, -ihh, hw, ihh);
    } else {
        addPlate(build, -hw, -hh, hw, hh);
    }
    build->torsionConstant = gt::model::rectangularSectionTorsion(width,
                                                                  height,
                                                                  hollow ? innerWidth : 0.0,
                                                                  hollow ? innerHeight : 0.0);
    return true;
}

bool buildBox(const QJsonObject& parameters, ShapeBuild* build) {
    const double width = lengthParameter(parameters, {"outerWidth", "width"});
    const double height = lengthParameter(parameters, {"outerHeight", "height"});
    double web = lengthParameter(parameters, {"webThickness", "thickness"});
    double flange = lengthParameter(parameters, {"flangeThickness", "thickness"});
    if (!(web > 0.0)) {
        web = 0.5 * (width - lengthParameter(parameters, {"innerWidth"}));
    }
    if (!(flange > 0.0)) {
        flange = 0.5 * (height - lengthParameter(parameters, {"innerHeight"}));
    }
    if (!(width > 0.0) || !(height > 0.0) || !(web > 0.0) || !(flange > 0.0)
        || !(2.0 * web < width) || !(2.0 * flange < height)) {
        return false;
    }
    const double hw = 0.5 * width;
    const double hh = 0.5 * height;
    const double ihw = hw - web;
    const double ihh = hh - flange;
    addPolygon(build, rectangle(-hw, -hh, hw, hh), 1.0);
    addPolygon(build, rectangle(-ihw, -ihh, ihw, ihh), -1.0);

    // Cold-formed tubes: outer corner radius R, inner radius R - t.
    const double outerRadius = std::min(lengthParameter(parameters, {"cornerRadius"}), std::min(hw, hh));
    const double innerRadius = std::clamp(outerRadius - std::max(web, flange), 0.0, std::min(ihw, ihh));
    for (const double sy : {-1.0, 1.0}) {
        for (const double sz : {-1.0, 1.0}) {
            addPolygon(build, cornerRegion({sy * hw, sz * hh}, {-sy, 0.0}, {0.0, -sz}, outerRadius), -1.0);
            addPolygon(build, cornerRegion({sy * ihw, sz * ihh}, {-sy, 0.0}, {0.0, -sz}, innerRadius), 1.0);
        }
    }

    addPlate(build, -hw, ihh, hw, hh);
    addPlate(build, -hw, -hh, hw, -ihh);
    addPlate(build, -hw, -ihh, -ihw, ihh);
    addPlate(build, ihw, -ihh, hw, ihh);
    build->torsionConstant = gt::model::rectangularSectionTorsion(width, height, 2.0 * ihw, 2.0 * ihh);
    return true;
}

struct FlangedDimensions {
    double height = 0.0;
    double width = 0.0;
    double web = 0.0;
    double flange = 0.0;
    double slope = 0.0;
    double rootRadius = 0.0;
    double toeRadius = 0.0;
};

bool readFlangedDimensions(const QJsonObject& parameters, FlangedDimensions* dimensions) {
    dimensions->height = lengthParameter(parameters, {"height"});
    dimensions->width = lengthParameter(parameters, {"flangeWidth", "width"});
    dimensions->web = std::min(lengthParameter(parameters, {"webThickness"}), dimensions->width);
    dimensions->flange = std::min(lengthParameter(parameters, {"flangeThickness"}), 0.5 * dimensions->height);
    dimensions->slope = std::min(ratioParameter(parameters, "flangeSlope"), 0.5);
    dimensions->rootRadius = lengthParameter(parameters, {"rootRadius"});
    dimensions->toeRadius = lengthParameter(parameters, {"toeRadius"});
    return dimensions->height > 0.0 && dimensions->width > 0.0 && dimensions->web > 0.0 && dimensions->flange > 0.0;
}

// Inner flange face heights at the web face and at the toe. The mean flange
// thickness is measured midway along the outstand, as in GB/T 706.
void flangeInnerFace(const FlangedDimensions& d, double outstand, double* slope, double* zRoot, double* zTip) {
    const double halfHeight = 0.5 * d.height;
    *slope = d.slope;
    if (outstand > 0.0) {
        *slope = std::min(*slope, 1.8 * d.flange / outstand);  // keep a positive toe thickness
    }
    if (halfHeight - d.flange - *slope * 0.5 * outstand < 0.0) {
        *slope = 0.0;
    }
    *zRoot = halfHeight - d.flange - *slope * 0.5 * outstand;
    *zTip = halfHeight - d.flange + *slope * 0.5 * outstand;
}

bool buildIShape(const QJsonObject& parameters, ShapeBuild* build) {
    FlangedDimensions d;
    if (!readFlangedDimensions(parameters, &d)) {
        return false;
    }
    const double hh = 0.5 * d.height;
    const double hb = 0.5 * d.width;
    const double hw = 0.5 * d.web;
    const double outstand = hb - hw;
    double slope = 0.0;
    double zRoot = 0.0;
    double zTip = 0.0;
    flangeInnerFace(d, outstand, &slope, &zRoot, &zTip);

    addPolygon(build,
               {{-hb, -hh}, {hb, -hh}, {hb, -zTip}, {hw, -zRoot}, {hw, zRoot}, {hb, zTip},
                {hb, hh}, {-hb, hh}, {-hb, zTip}, {-hw, zRoot}, {-hw, -zRoot}, {-hb, -zTip}},
               1.0);
    if (outstand > 0.0) {
        const double rootRadius = std::min(d.rootRadius, 0.5 * std::min(outstand, zRoot));
        const double toeRadius = std::min(d.toeRadius, 0.5 * (hh - zTip));
        for (const double sy : {-1.0, 1.0}) {
            for (const double sz : {-1.0, 1.0}) {
                addPolygon(build,
                           cornerRegion({sy * hw, sz * zRoot}, {0.0, -sz}, direction(sy, sz * slope), rootRadius),
                           1.0);
                addPolygon(build,
                           cornerRegion({sy * hb, sz * zTip}, {0.0, sz}, direction(-sy, -sz * slope), toeRadius),
                           -1.0);
            }
        }
    }

    addPlate(build, -hb, hh - d.flange, hb, hh);
    addPlate(build, -hb, -hh, hb, -hh + d.flange);
    addPlate(build, -hw, -hh + d.flange, hw, hh - d.flange);
    build->torsionConstant =
        (2.0 * d.width * std::pow(d.flange, 3.0) + (d.height - 2.0 * d.flange) * std::pow(d.web, 3.0)) / 3.0;
    return true;
}

// Web along y = 0..tw, flanges pointing towards +y.
bool buildChannel(const QJsonObject& parameters, ShapeBuild* build) {
    FlangedDimensions d;
    if (!readFlangedDimensions(parameters, &d)) {
        return false;
    }
    const double hh = 0.5 * d.height;
    const double outstand = d.width - d.web;
    double slope = 0.0;
    double zRoot = 0.0;
    double zTip = 0.0;
    flangeInnerFace(d, outstand, &slope, &zRoot, &zTip);

    addPolygon(build,
               {{0.0, -hh}, {d.width, -hh}, {d.width, -zTip}, {d.web, -zRoot},
                {d.web, zRoot}, {d.width, zTip}, {d.width, hh}, {0.0, hh}},
               1.0);
    if (outstand > 0.0) {
        const double rootRadius = std::min(d.rootRadius, 0.5 * std::min(outstand, zRoot));
        const double toeRadius = std::min(d.toeRadius, 0.5 * (hh - zTip));
        for (const double sz : {-1.0, 1.0}) {
            addPolygon(build, cornerRegion({d.web, sz * zRoot}, {0.0, -sz}, direction(1.0, sz * slope), rootRadius), 1.0);
            addPolygon(build, cornerRegion({d.width, sz * zTip}, {0.0, sz}, direction(-1.0, -sz * slope), toeRadius), -1.0);
        }
    }

    addPlate(build, 0.0, -hh, d.web, hh);
    addPlate(build, d.web, hh - d.flange, d.width, hh);
    addPlate(build, d.web, -hh, d.width, -hh + d.flange);
    build->torsionConstant =
        (2.0 * d.width * std::pow(d.flange, 3.0) + (d.height - 2.0 * d.flange) * std::pow(d.web, 3.0)) / 3.0;
    return true;
}

// Flange on top (z = H - tf..H), web below it.
bool buildTee(const QJsonObject& parameters, ShapeBuild* build) {
    const double height = lengthParameter(parameters, {"height"});
    const double width = lengthParameter(parameters, {"flangeWidth", "width"});
    const double web = std::min(lengthParameter(parameters, {"webThickness"}), width);
    const double flange = std::min(lengthParameter(parameters, {"flangeThickness"}), height);
    if (!(height > 0.0) || !(width > 0.0) || !(web > 0.0) || !(flange > 0.0)) {
        return false;
    }
    const double hb = 0.5 * width;
    const double hw = 0.5 * web;
    const double zf = height - flange;
    addPolygon(build,
               {{-hw, 0.0}, {hw, 0.0}, {hw, zf}, {hb, zf}, {hb, height}, {-hb, height}, {-hb, zf}, {-hw, zf}},
               1.0);
    const double rootRadius = std::min(lengthParameter(parameters, {"rootRadius"}), 0.5 * std::min(hb - hw, zf));
    for (const double sy : {-1.0, 1.0}) {
        addPolygon(build, cornerRegion({sy * hw, zf}, {0.0, -1.0}, {sy, 0.0}, rootRadius), 1.0);
    }
    addPlate(build, -hb, zf, hb, height);
    addPlate(build, -hw, 0.0, hw, zf);
    build->torsionConstant = (width * std::pow(flange, 3.0) + zf * std::pow(web, 3.0)) / 3.0;
    return true;
}

bool buildMonoSymmetricI(const QJsonObject& parameters, ShapeBuild* build) {
    const double height = lengthParameter(parameters, {"height"});
    const double topWidth = lengthParameter(parameters, {"topFlangeWidth"});
    const double topThickness = lengthParameter(parameters, {"topFlangeThickness"});
    const double bottomWidth = lengthParameter(parameters, {"bottomFlangeWidth"});
    const double bottomThickness = lengthParameter(parameters, {"bottomFlangeThickness"});
    const double web = lengthParameter(parameters, {"webThickness"});
    if (!(height > 0.0) || !(topWidth > 0.0) || !(topThickness > 0.0) || !(bottomWidth > 0.0)
        || !(bottomThickness > 0.0) || !(web > 0.0) || !(topThickness + bottomThickness < height)
        || web > std::min(topWidth, bottomWidth)) {
        return false;
    }
    addSolidPlate(build, -0.5 * bottomWidth, 0.0, 0.5 * bottomWidth, bottomThickness);
    addSolidPlate(build, -0.5 * web, bottomThickness, 0.5 * web, height - topThickness);
    addSolidPlate(build, -0.5 * topWidth, height - topThickness, 0.5 * topWidth, height);
    build->torsionConstant = (topWidth * std::pow(topThickness, 3.0) + bottomWidth * std::pow(bottomThickness, 3.0)
                              + (height - topThickness - bottomThickness) * std::pow(web, 3.0))
                             / 3.0;
    return true;
}

// Cold-formed lipped channel; web along y = 0..t, lips turned inwards.
bool buildLippedChannel(const QJsonObject& parameters, ShapeBuild* build) {
    const double height = lengthParameter(parameters, {"height"});
    const double width = lengthParameter(parameters, {"flangeWidth", "width"});
    const double lip = lengthParameter(parameters, {"lipLength"});
    const double t = lengthParameter(parameters, {"thickness"});
    const bool hasLips = lip > t;
    if (!(height > 0.0) || !(width > 0.0) || !(t > 0.0) || !(2.0 * t < height) || !(t < width)
        || lip > 0.5 * height || (hasLips && !(2.0 * t <= width))) {
        return false;
    }
    const double hh = 0.5 * height;
    addSolidPlate(build, 0.0, -hh, t, hh);
    addSolidPlate(build, t, hh - t, width, hh);
    addSolidPlate(build, t, -hh, width, -hh + t);
    if (hasLips) {
        addSolidPlate(build, width - t, hh - lip, width, hh - t);
        addSolidPlate(build, width - t, -hh + t, width, -hh + lip);
    }
    build->torsionConstant =
        std::pow(t, 3.0) / 3.0 * (height + 2.0 * (width - t) + 2.0 * std::max(0.0, lip - t));
    return true;
}

bool buildCross(const QJsonObject& parameters, ShapeBuild* build) {
    const double height = lengthParameter(parameters, {"height"});
    const double width = lengthParameter(parameters, {"width", "flangeWidth"});
    const double web = lengthParameter(parameters, {"webThickness"});
    const double flange = lengthParameter(parameters, {"flangeThickness"});
    if (!(height > 0.0) || !(width > 0.0) || !(web > 0.0) || !(flange > 0.0) || web > width || flange > height) {
        return false;
    }
    const double hw = 0.5 * web;
    const double hf = 0.5 * flange;
    addSolidPlate(build, -hw, -0.5 * height, hw, 0.5 * height);
    addSolidPlate(build, -0.5 * width, -hf, -hw, hf);
    addSolidPlate(build, hw, -hf, 0.5 * width, hf);
    build->torsionConstant = (height * std::pow(web, 3.0) + (width - web) * std::pow(flange, 3.0)) / 3.0;
    return true;
}

// Horizontal leg along y = 0..b at the bottom, vertical leg along z = 0..h.
bool buildAngle(const QJsonObject& parameters, ShapeBuild* build) {
    const double width = lengthParameter(parameters, {"width"});
    const double height = lengthParameter(parameters, {"height"});
    const double t = std::min(lengthParameter(parameters, {"thickness"}), std::min(width, height));
    if (!(width > 0.0) || !(height > 0.0) || !(t > 0.0)) {
        return false;
    }
    addPolygon(build, {{0.0, 0.0}, {width, 0.0}, {width, t}, {t, t}, {t, height}, {0.0, height}}, 1.0);
    const double rootRadius =
        std::min(lengthParameter(parameters, {"rootRadius"}), 0.5 * std::min(width - t, height - t));
    const double toeRadius = std::min(lengthParameter(parameters, {"toeRadius"}), 0.5 * t);
    addPolygon(build, cornerRegion({t, t}, {1.0, 0.0}, {0.0, 1.0}, rootRadius), 1.0);
    addPolygon(build, cornerRegion({width, t}, {0.0, -1.0}, {-1.0, 0.0}, toeRadius), -1.0);
    addPolygon(build, cornerRegion({t, height}, {-1.0, 0.0}, {0.0, -1.0}, toeRadius), -1.0);
    addPlate(build, 0.0, 0.0, width, t);
    addPlate(build, 0.0, t, t, height);
    build->torsionConstant = (width + height - t) * std::pow(t, 3.0) / 3.0;
    return true;
}

// Two angles back to back across a gusset gap: vertical legs face each other,
// horizontal legs point outwards at the top.
bool buildDoubleAngle(const QJsonObject& parameters, ShapeBuild* build) {
    const double width = lengthParameter(parameters, {"width"});
    const double height = lengthParameter(parameters, {"height"});
    const double t = std::min(lengthParameter(parameters, {"thickness"}), std::min(width, height));
    const double gap = lengthParameter(parameters, {"gap"});
    if (!(width > 0.0) || !(height > 0.0) || !(t > 0.0)) {
        return false;
    }
    const double rootRadius =
        std::min(lengthParameter(parameters, {"rootRadius"}), 0.5 * std::min(width - t, height - t));
    const double toeRadius = std::min(lengthParameter(parameters, {"toeRadius"}), 0.5 * t);
    const double y0 = 0.5 * gap;
    for (const double side : {-1.0, 1.0}) {
        const auto at = [side](double y, double z) { return Point{side * y, z}; };
        addPolygon(build,
                   {at(y0, 0.0), at(y0 + t, 0.0), at(y0 + t, height - t), at(y0 + width, height - t),
                    at(y0 + width, height), at(y0, height)},
                   1.0);
        addPolygon(build, cornerRegion(at(y0 + t, height - t), {0.0, -1.0}, {side, 0.0}, rootRadius), 1.0);
        addPolygon(build, cornerRegion(at(y0 + width, height - t), {0.0, 1.0}, {-side, 0.0}, toeRadius), -1.0);
        addPolygon(build, cornerRegion(at(y0 + t, 0.0), {-side, 0.0}, {0.0, 1.0}, toeRadius), -1.0);
        addPlate(build, side * y0, height - t, side * (y0 + width), height);
        addPlate(build, side * y0, 0.0, side * (y0 + t), height - t);
    }
    build->torsionConstant = 2.0 * (width + height - t) * std::pow(t, 3.0) / 3.0;
    return true;
}

SectionGeometry finalizeGeometry(const QString& shape, ShapeBuild&& build) {
    SectionGeometry geometry;
    geometry.shape = shape;
    const AreaMoments& m = build.moments;
    if (!(m.area > 0.0) || !std::isfinite(m.area) || build.outlinePoints.empty()) {
        return geometry;
    }
    const double yc = m.firstY / m.area;
    const double zc = m.firstZ / m.area;
    geometry.area = m.area;
    geometry.inertiaY = std::max(0.0, m.secondZ - m.area * zc * zc);
    geometry.inertiaZ = std::max(0.0, m.secondY - m.area * yc * yc);
    geometry.torsionConstant = std::max(0.0, build.torsionConstant);

    double minY = std::numeric_limits<double>::infinity();
    double maxY = -minY;
    double minZ = minY;
    double maxZ = -minY;
    for (const Point& point : build.outlinePoints) {
        minY = std::min(minY, point.y);
        maxY = std::max(maxY, point.y);
        minZ = std::min(minZ, point.z);
        maxZ = std::max(maxZ, point.z);
    }
    geometry.width = maxY - minY;
    geometry.height = maxZ - minZ;
    geometry.extremeY = std::max(maxY - yc, yc - minY);
    geometry.extremeZ = std::max(maxZ - zc, zc - minZ);

    geometry.plates = std::move(build.plates);
    for (SectionPlate& plate : geometry.plates) {
        plate.centerY -= yc;
        plate.centerZ -= zc;
    }
    geometry.valid = geometry.inertiaY > 0.0 && geometry.inertiaZ > 0.0 && std::isfinite(geometry.inertiaY)
                     && std::isfinite(geometry.inertiaZ) && std::isfinite(geometry.torsionConstant);
    return geometry;
}

QString canonicalShape(const QString& shape) {
    const QString normalized = shape.trimmed().toLower();
    if (normalized == QStringLiteral("pipe") || normalized == QStringLiteral("tube")
        || normalized == QStringLiteral("circle")) {
        return QStringLiteral("circular");
    }
    if (normalized == QStringLiteral("rectangle")) {
        return QStringLiteral("rectangular");
    }
    if (normalized == QStringLiteral("i")) {
        return QStringLiteral("h");
    }
    if (normalized == QStringLiteral("angle")) {
        return QStringLiteral("l");
    }
    return normalized;
}

} // namespace

const std::vector<SectionShapeInfo>& parametricSectionShapes() {
    static const std::vector<SectionShapeInfo> shapes = {
        {QStringLiteral("circular"), QStringLiteral("圆形/圆管")},
        {QStringLiteral("rectangular"), QStringLiteral("矩形/矩形管")},
        {QStringLiteral("box"), QStringLiteral("箱形/方矩管")},
        {QStringLiteral("h"), QStringLiteral("H型钢/工字钢")},
        {QStringLiteral("mono_i"), QStringLiteral("不等翼缘工字形")},
        {QStringLiteral("channel"), QStringLiteral("槽钢/槽形")},
        {QStringLiteral("lipped_channel"), QStringLiteral("卷边槽钢(C型)")},
        {QStringLiteral("t"), QStringLiteral("T型截面")},
        {QStringLiteral("l"), QStringLiteral("L型/角钢")},
        {QStringLiteral("double_angle"), QStringLiteral("双角钢(2L)")},
        {QStringLiteral("cross"), QStringLiteral("十字形截面")},
    };
    return shapes;
}

QString sectionShapeLabel(const QString& kind) {
    const QString normalized = kind.trimmed().toLower();
    if (normalized == QStringLiteral("cable")) {
        return QStringLiteral("索截面");
    }
    if (normalized == QStringLiteral("tube") || normalized == QStringLiteral("circular_tube")) {
        return QStringLiteral("圆管截面");
    }
    if (normalized == QStringLiteral("section")) {
        return QStringLiteral("截面");
    }
    for (const SectionShapeInfo& shape : parametricSectionShapes()) {
        if (shape.key == normalized) {
            return shape.label;
        }
    }
    return QString();
}

SectionGeometry computeSectionGeometry(const QJsonObject& sectionParameters) {
    const QString shape = canonicalShape(sectionParameters.value(QStringLiteral("shape")).toString());
    if (shape == QStringLiteral("circular")) {
        SectionGeometry geometry;
        geometry.shape = shape;
        geometry.round = true;
        const double outer = lengthParameter(sectionParameters, {"outerDiameter", "diameter", "equivalentDiameter"});
        const double inner = std::min(lengthParameter(sectionParameters, {"innerDiameter"}), outer);
        if (!(outer > 0.0)) {
            return geometry;
        }
        geometry.outerDiameter = outer;
        geometry.innerDiameter = inner;
        geometry.area = kPi / 4.0 * (outer * outer - inner * inner);
        geometry.inertiaY = kPi / 64.0 * (std::pow(outer, 4.0) - std::pow(inner, 4.0));
        geometry.inertiaZ = geometry.inertiaY;
        geometry.torsionConstant = 2.0 * geometry.inertiaY;
        geometry.extremeY = 0.5 * outer;
        geometry.extremeZ = 0.5 * outer;
        geometry.width = outer;
        geometry.height = outer;
        geometry.valid = geometry.area > 0.0;
        return geometry;
    }

    ShapeBuild build;
    bool built = false;
    if (shape == QStringLiteral("rectangular")) {
        built = buildRectangular(sectionParameters, &build);
    } else if (shape == QStringLiteral("box")) {
        built = buildBox(sectionParameters, &build);
    } else if (shape == QStringLiteral("h")) {
        built = buildIShape(sectionParameters, &build);
    } else if (shape == QStringLiteral("mono_i")) {
        built = buildMonoSymmetricI(sectionParameters, &build);
    } else if (shape == QStringLiteral("channel")) {
        built = buildChannel(sectionParameters, &build);
    } else if (shape == QStringLiteral("lipped_channel")) {
        built = buildLippedChannel(sectionParameters, &build);
    } else if (shape == QStringLiteral("t")) {
        built = buildTee(sectionParameters, &build);
    } else if (shape == QStringLiteral("l")) {
        built = buildAngle(sectionParameters, &build);
    } else if (shape == QStringLiteral("double_angle")) {
        built = buildDoubleAngle(sectionParameters, &build);
    } else if (shape == QStringLiteral("cross")) {
        built = buildCross(sectionParameters, &build);
    }
    if (!built) {
        SectionGeometry geometry;
        geometry.shape = shape;
        return geometry;
    }
    return finalizeGeometry(shape, std::move(build));
}

} // namespace gt::sections
