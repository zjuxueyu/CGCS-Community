#include "dialogs/MembranePatternPreviewLayout.h"
#include "model/MembraneCuttingPatternService.h"

#include <QPolygonF>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace gt::ui {
namespace {

double cross(QPointF a, QPointF b) { return a.x() * b.y() - a.y() * b.x(); }
double dot(QPointF a, QPointF b) { return QPointF::dotProduct(a, b); }

// A rotated triangle often occupies less than half its bounding rectangle.
// Use the convex outline for separation, including when the polygon bends inward.
QPolygonF convexHull(QPolygonF points) {
    std::sort(points.begin(), points.end(), [](QPointF a, QPointF b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    if (points.size() < 3) return points;
    QPolygonF hull;
    for (int pass = 0; pass < 2; ++pass) {
        const auto start = hull.size();
        for (auto p : points) {
            while (hull.size() >= start + 2 &&
                   cross(hull.back() - hull[hull.size() - 2], p - hull.back()) <= 0.)
                hull.pop_back();
            hull.push_back(p);
        }
        hull.pop_back();
        std::reverse(points.begin(), points.end());
    }
    return hull;
}

struct Piece {
    QPointF flatCenter, target, center;
    QTransform orientation;
    QPolygonF hull; // Rotated, relative to center
    QRectF box;
    double area = 0.;
};

Piece fitPiece(const model::MembranePatternPanel& panel, const model::MembraneCuttingPatternResult& result) {
    Piece piece;
    const auto& vertices = panel.vertices;
    if (vertices.empty()) return piece;
    const auto flat = [&](int i) { return QPointF(vertices[i].x, vertices[i].y); };
    const auto plan = [&](int i) {
        const auto d = vertices[i].xyz - result.origin;
        return QPointF(d.dot(result.axisU), d.dot(result.axisV));
    };

    // Integrate over the triangles so a locally denser mesh cannot pull a
    // panel away from its structural position.
    std::vector<double> weights(vertices.size());
    double projectedArea = 0.;
    for (const auto& t : panel.triangles) {
        const auto& v = t.vertexIndices;
        const double signedArea = .5 * cross(flat(v[1]) - flat(v[0]), flat(v[2]) - flat(v[0]));
        const double area = std::abs(signedArea);
        if (area > 0.) {
            const double projected = .5 * cross(plan(v[1]) - plan(v[0]), plan(v[2]) - plan(v[0]));
            projectedArea += signedArea < 0. ? -projected : projected;
        }
        piece.area += area;
        for (int i : v) weights[i] += area / 3.;
    }
    if (!(piece.area > 0.)) std::fill(weights.begin(), weights.end(), 1.);
    const double total = piece.area > 0. ? piece.area : double(vertices.size());
    for (int i = 0; i < int(vertices.size()); ++i) {
        piece.flatCenter += flat(i) * (weights[i] / total);
        piece.target += plan(i) * (weights[i] / total);
    }
    piece.center = piece.target;

    // Independent patches may use opposite local normals. View each one from
    // the common side, then fit a rotation without rescaling the net sheet.
    const double side = projectedArea < -1.e-9 * piece.area ? -1. : 1.;
    double c = 0., s = 0.;
    for (int i = 0; i < int(vertices.size()); ++i) {
        auto p = flat(i) - piece.flatCenter;
        p.setY(side * p.y());
        const auto q = plan(i) - piece.target;
        c += weights[i] * dot(p, q);
        s += weights[i] * cross(p, q);
    }
    const double length = std::hypot(c, s);
    if (length > 0.) { c /= length; s /= length; }
    else { c = 1.; s = 0.; }
    piece.orientation = QTransform(c, s, -side * s, side * c, 0., 0.);
    QPolygonF points;
    for (int i = 0; i < int(vertices.size()); ++i)
        points << piece.orientation.map(flat(i) - piece.flatCenter);
    piece.hull = convexHull(std::move(points));
    piece.box = piece.hull.boundingRect();
    return piece;
}

// The minimum separating translation must respect the order of the original
// centers. Re-evaluate after neighboring pieces move, never exchange sides.
QPointF separation(const Piece& a, const Piece& b, double gap) {
    if (!a.box.translated(a.center).adjusted(-gap, -gap, gap, gap).intersects(b.box.translated(b.center)))
        return {};
    double best = std::numeric_limits<double>::max();
    QPointF shift;
    const auto test = [&](const Piece& p, const Piece& q, double sign) {
        for (qsizetype k = 0; k < p.hull.size(); ++k) {
            const auto edge = p.hull[(k+1) % p.hull.size()] - p.hull[k];
            const double len = std::hypot(edge.x(), edge.y());
            if (!(len > 0.)) continue;
            const QPointF normal(edge.y()/len, -edge.x()/len);
            double nearest = std::numeric_limits<double>::max();
            for (auto v : q.hull) nearest = std::min(nearest, dot(v, normal));
            const double push = gap + dot(p.hull[k] + p.center - q.center, normal) - nearest;
            if (push <= 0.) return false;
            if (push < best && dot(q.target - p.target, normal) >= 0.) {
                best = push;
                shift = (sign * push) * normal;
            }
        }
        return true;
    };
    if (!test(a, b, 1.) || !test(b, a, -1.)) return {};
    return shift;
}

QPointF labelPosition(const model::MembranePatternPanel& panel, QPointF centroid) {
    const auto contains = [&](const auto& ring) {
        QPolygonF polygon;
        for (const auto& v : ring) polygon << QPointF(v.x, v.y);
        return polygon.containsPoint(centroid, Qt::OddEvenFill);
    };
    if (panel.outline.empty() || (contains(panel.outline) &&
        std::none_of(panel.holes.begin(), panel.holes.end(), contains))) return centroid;
    // For an L-shape or an opening the area centroid may lie in empty space.
    QPointF label = centroid;
    double best = -1.;
    for (const auto& tri : panel.triangles) {
        const auto& t = tri.vertexIndices;
        const auto point = [&](int i) { const auto& v = panel.vertices[t[i]]; return QPointF(v.x, v.y); };
        const auto a = point(0), b = point(1), c = point(2);
        const double area = std::abs(cross(b-a,c-a));
        if (area > best) { best = area; label = (a+b+c)/3.; }
    }
    return label;
}

} // namespace

MembranePatternPreviewLayout layoutMembranePatterns(const model::MembraneCuttingPatternResult& result) {
    MembranePatternPreviewLayout layout;
    std::vector<Piece> pieces;
    std::vector<double> sizes;
    pieces.reserve(result.panels.size());
    for (const auto& panel : result.panels) {
        pieces.push_back(fitPiece(panel, result));
        if (pieces.back().area > 0.) sizes.push_back(std::sqrt(pieces.back().area));
    }
    std::sort(sizes.begin(), sizes.end());
    layout.typicalSize = sizes.empty() ? 0. : sizes[sizes.size()/2];
    const double gap = layout.typicalSize * .105;
    std::vector<std::size_t> order(pieces.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](auto i, auto j) {
        const auto a = pieces[i].target, b = pieces[j].target;
        if (a.x() != b.x()) return a.x() < b.x();
        if (a.y() != b.y()) return a.y() < b.y();
        return result.panels[i].index < result.panels[j].index;
    });
    for (int iteration = 0; iteration < 120 && gap > 0.; ++iteration) {
        double maximum = 0.;
        for (std::size_t i = 0; i < order.size(); ++i) {
            auto& a = pieces[order[i]];
            for (std::size_t j = i+1; j < order.size(); ++j) {
                auto& b = pieces[order[j]];
                const auto push = separation(a, b, gap);
                a.center -= .6 * push;
                b.center += .6 * push;
                maximum = std::max(maximum, dot(push, push));
            }
        }
        if (maximum < gap*gap*1.e-6) break;
    }
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        const auto& p = pieces[i];
        const auto offset = p.center - p.orientation.map(p.flatCenter);
        const QTransform transform = p.orientation * QTransform::fromTranslate(offset.x(), offset.y());
        layout.placements.push_back({transform, transform.map(labelPosition(result.panels[i], p.flatCenter))});
        layout.bounds |= p.box.translated(p.center);
    }
    return layout;
}

} // namespace gt::ui
