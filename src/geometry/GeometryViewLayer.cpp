#include "geometry/GeometryViewLayer.h"

#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <algorithm>
#include <cmath>

#include "ui/UiScale.h"

namespace gt::geometry {

namespace {

double cross2(const QPointF& a, const QPointF& b, const QPointF& c) {
    return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
}

bool pointInTriangle(const QPointF& p, const QPointF& a, const QPointF& b, const QPointF& c) {
    const double d1 = cross2(a, b, p);
    const double d2 = cross2(b, c, p);
    const double d3 = cross2(c, a, p);
    const bool negative = d1 < 0.0 || d2 < 0.0 || d3 < 0.0;
    const bool positive = d1 > 0.0 || d2 > 0.0 || d3 > 0.0;
    return !(negative && positive);
}

double segmentParameter(const QPointF& p, const QPointF& a, const QPointF& b) {
    const QPointF ab = b - a;
    const double lengthSquared = ab.x() * ab.x() + ab.y() * ab.y();
    return lengthSquared > 1.0e-12 ? std::clamp(((p.x() - a.x()) * ab.x() + (p.y() - a.y()) * ab.y()) / lengthSquared, 0.0, 1.0)
                                   : 0.0;
}

double distanceToSegment(const QPointF& p, const QPointF& a, const QPointF& b) {
    const QPointF closest = a + segmentParameter(p, a, b) * (b - a);
    return std::hypot(p.x() - closest.x(), p.y() - closest.y());
}

bool segmentsIntersect(const QPointF& a, const QPointF& b, const QPointF& c, const QPointF& d) {
    const double d1 = cross2(c, d, a);
    const double d2 = cross2(c, d, b);
    const double d3 = cross2(a, b, c);
    const double d4 = cross2(a, b, d);
    return ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0));
}

bool segmentTouchesRect(const QPointF& a, const QPointF& b, const QRectF& rect) {
    if (rect.contains(a) || rect.contains(b)) {
        return true;
    }
    const QPointF corners[4] = {rect.topLeft(), rect.topRight(), rect.bottomRight(), rect.bottomLeft()};
    for (int edge = 0; edge < 4; ++edge) {
        if (segmentsIntersect(a, b, corners[edge], corners[(edge + 1) % 4])) {
            return true;
        }
    }
    return false;
}

bool validFace(const std::array<int, 3>& face, int vertexCount) {
    return face[0] >= 0 && face[1] >= 0 && face[2] >= 0 && face[0] < vertexCount && face[1] < vertexCount
           && face[2] < vertexCount;
}

QColor shaded(const QColor& base, double intensity, int alpha) {
    const double k = std::clamp(intensity, 0.0, 1.25);
    return QColor(std::clamp(static_cast<int>(base.red() * k), 0, 255), std::clamp(static_cast<int>(base.green() * k), 0, 255),
                  std::clamp(static_cast<int>(base.blue() * k), 0, 255), alpha);
}

void accumulate(const QVector3D& point, QVector3D* minPoint, QVector3D* maxPoint, bool* valid) {
    if (!*valid) {
        *minPoint = point;
        *maxPoint = point;
        *valid = true;
        return;
    }
    for (int axis = 0; axis < 3; ++axis) {
        (*minPoint)[axis] = std::min((*minPoint)[axis], point[axis]);
        (*maxPoint)[axis] = std::max((*maxPoint)[axis], point[axis]);
    }
}

// 选中：图元不变色，只让棱线/路径发光（半透明光晕 + 浅色芯线），与结构模块的刚体一致。
const QColor kSelectedCoreColor(255, 252, 219);
const QColor kSelectedGlowColor(255, 240, 148, 61);

} // namespace

GeometryViewLayer::GeometryViewLayer(QObject* parent)
    : QObject(parent) {
}

void GeometryViewLayer::setHost(Host* host) {
    host_ = host;
    projectedValid_ = false;
}

void GeometryViewLayer::setActive(bool active) {
    if (active_ == active) {
        return;
    }
    active_ = active;
    if (!active_) {
        cursorInside_ = false;
    }
    emit activeChanged(active_);
    repaint();
}

void GeometryViewLayer::repaint() {
    if (host_ != nullptr && active_) {
        host_->layerRepaint();
    }
}

void GeometryViewLayer::setItems(std::vector<Item> items) {
    // CAD 命令会频繁刷新预览。原网格只随结构模型更新，沿用已有的顶点和三角形。
    for (auto& item : items_) {
        if (item.kind == ItemKind::RetainedMesh) items.push_back(std::move(item));
    }
    items_ = std::move(items);
    itemsChanged();
}

void GeometryViewLayer::setRetainedMeshes(std::vector<Item> meshes) {
    const auto first = std::find_if(items_.begin(), items_.end(), [](const Item& item) {
        return item.kind == ItemKind::RetainedMesh;
    });
    if (first == items_.end() && meshes.empty()) return;
    items_.erase(first, items_.end());
    for (auto& item : meshes) items_.push_back(std::move(item));
    itemsChanged();
}

void GeometryViewLayer::itemsChanged() {
    ++itemsRevision_;
    ++displayRevision_;
    projectedValid_ = false;
    updateBounds();
    repaint();
}

void GeometryViewLayer::setSelectedIds(const QSet<int>& ids) {
    if (selectedIds_ == ids) {
        return;
    }
    selectedIds_ = ids;
    ++displayRevision_;
    repaint();
}

void GeometryViewLayer::setOverlay(const Overlay& overlay) {
    overlay_ = overlay;
    repaint();
}

void GeometryViewLayer::clearOverlay() {
    overlay_ = Overlay{};
    repaint();
}

void GeometryViewLayer::setWorkPlane(const QVector3D& origin, const QVector3D& u, const QVector3D& v) {
    planeOrigin_ = origin;
    planeU_ = u.normalized();
    planeV_ = v.normalized();
    repaint();
}

void GeometryViewLayer::updateBounds() {
    boundsValid_ = false;
    for (const Item& item : items_) {
        for (const QVector3D& vertex : item.vertices) {
            accumulate(vertex, &boundsMin_, &boundsMax_, &boundsValid_);
        }
        for (const auto& polyline : item.edges) {
            for (const QVector3D& point : polyline) {
                accumulate(point, &boundsMin_, &boundsMax_, &boundsValid_);
            }
        }
    }
}

void GeometryViewLayer::bounds(QVector3D* minPoint, QVector3D* maxPoint, bool* valid) const {
    *valid = boundsValid_;
    if (boundsValid_) {
        *minPoint = boundsMin_;
        *maxPoint = boundsMax_;
    }
}

// —— 视图 ——

void GeometryViewLayer::fitAll() {
    if (host_ != nullptr) {
        host_->layerFitAll();
    }
}

void GeometryViewLayer::ensureVisible(const QVector3D& minPoint, const QVector3D& maxPoint) {
    if (host_ == nullptr) {
        return;
    }
    const QSize size = host_->layerViewSize();
    const QRectF view = QRectF(QPointF(0.0, 0.0), QSizeF(size)).adjusted(4.0, 4.0, -4.0, -4.0);
    for (int corner = 0; corner < 8; ++corner) {
        const QVector3D point((corner & 1) ? maxPoint.x() : minPoint.x(), (corner & 2) ? maxPoint.y() : minPoint.y(),
                              (corner & 4) ? maxPoint.z() : minPoint.z());
        if (!view.contains(host_->layerProjectToScreen(point))) {
            host_->layerFitAll();
            return;
        }
    }
}

void GeometryViewLayer::setViewPreset(ViewPreset preset) {
    if (host_ == nullptr) {
        return;
    }
    switch (preset) {
    case ViewPreset::Top:
        host_->layerSetViewAngles(0.0, 90.0);
        break;
    case ViewPreset::Front:
        host_->layerSetViewAngles(0.0, 0.0);
        break;
    case ViewPreset::Right:
        host_->layerSetViewAngles(-90.0, 0.0);
        break;
    case ViewPreset::Isometric:
        host_->layerSetViewAngles(-45.0, 35.264);
        break;
    }
}

bool GeometryViewLayer::viewRay(const QPointF& position, QVector3D* origin, QVector3D* direction) const {
    if (host_ == nullptr || origin == nullptr || direction == nullptr || !(host_->layerPixelsPerUnit() > 0.0)) {
        return false;
    }
    *origin = host_->layerUnproject(position, 0.0);
    *direction = (host_->layerUnproject(position, 1.0) - *origin).normalized();
    return direction->lengthSquared() > 0.0f;
}

QVector3D GeometryViewLayer::viewDirection() const {
    if (host_ == nullptr) {
        return QVector3D(0.0f, 0.0f, -1.0f);
    }
    const QPointF center(0.5 * host_->layerViewSize().width(), 0.5 * host_->layerViewSize().height());
    return (host_->layerUnproject(center, 1.0) - host_->layerUnproject(center, 0.0)).normalized();
}

QPointF GeometryViewLayer::worldToScreen(const QVector3D& point) const {
    return host_ != nullptr ? host_->layerProjectToScreen(point) : QPointF();
}

double GeometryViewLayer::pixelsPerUnit() const {
    return host_ != nullptr ? host_->layerPixelsPerUnit() : 0.0;
}

double GeometryViewLayer::gridStep() const {
    QVector3D minPoint;
    QVector3D maxPoint;
    bool valid = false;
    if (boundsValid_) {
        accumulate(boundsMin_, &minPoint, &maxPoint, &valid);
        accumulate(boundsMax_, &minPoint, &maxPoint, &valid);
    }
    QVector3D sceneMin;
    QVector3D sceneMax;
    if (host_ != nullptr && host_->layerSceneBounds(&sceneMin, &sceneMax)) {
        accumulate(sceneMin, &minPoint, &maxPoint, &valid);
        accumulate(sceneMax, &minPoint, &maxPoint, &valid);
    }
    const double extent = valid ? std::max(1.0, static_cast<double>((maxPoint - minPoint).length())) : 10.0;
    const double rawStep = extent / 8.0;
    const double base = std::pow(10.0, std::floor(std::log10(rawStep)));
    return (rawStep / base >= 5.0 ? 5.0 : (rawStep / base >= 2.0 ? 2.0 : 1.0)) * base;
}

std::vector<GeometryViewLayer::GridLine> GeometryViewLayer::workPlaneGrid() const {
    std::vector<GridLine> lines;
    // 对象与结构模型的包围盒在平面坐标 (a, b) 中的范围，始终含原点。
    double a0 = -5.0;
    double a1 = 5.0;
    double b0 = -5.0;
    double b1 = 5.0;
    QVector3D minPoint;
    QVector3D maxPoint;
    bool valid = false;
    if (boundsValid_) {
        accumulate(boundsMin_, &minPoint, &maxPoint, &valid);
        accumulate(boundsMax_, &minPoint, &maxPoint, &valid);
    }
    QVector3D sceneMin;
    QVector3D sceneMax;
    if (host_ != nullptr && host_->layerSceneBounds(&sceneMin, &sceneMax)) {
        accumulate(sceneMin, &minPoint, &maxPoint, &valid);
        accumulate(sceneMax, &minPoint, &maxPoint, &valid);
    }
    if (valid) {
        a0 = b0 = 1.0e300;
        a1 = b1 = -1.0e300;
        for (int corner = 0; corner < 8; ++corner) {
            const QVector3D point((corner & 1) ? maxPoint.x() : minPoint.x(), (corner & 2) ? maxPoint.y() : minPoint.y(),
                                  (corner & 4) ? maxPoint.z() : minPoint.z());
            const double a = QVector3D::dotProduct(point - planeOrigin_, planeU_);
            const double b = QVector3D::dotProduct(point - planeOrigin_, planeV_);
            a0 = std::min(a0, a);
            a1 = std::max(a1, a);
            b0 = std::min(b0, b);
            b1 = std::max(b1, b);
        }
        a0 = std::min(a0, 0.0);
        b0 = std::min(b0, 0.0);
        a1 = std::max(a1, 0.0);
        b1 = std::max(b1, 0.0);
    }
    const double step = gridStep();
    const double margin = std::max({a1 - a0, b1 - b0, 4.0 * step}) * 0.25;
    a0 = std::floor((a0 - margin) / step) * step;
    a1 = std::ceil((a1 + margin) / step) * step;
    b0 = std::floor((b0 - margin) / step) * step;
    b1 = std::ceil((b1 + margin) / step) * step;
    const auto axisColor = [](const QVector3D& direction) {
        const QVector3D d(std::abs(direction.x()), std::abs(direction.y()), std::abs(direction.z()));
        if (d.x() >= d.y() && d.x() >= d.z()) {
            return QColor(232, 96, 96, 150);
        }
        return d.y() >= d.z() ? QColor(112, 204, 112, 150) : QColor(96, 152, 240, 150);
    };
    const auto planePoint = [this](double a, double b) {
        return planeOrigin_ + planeU_ * static_cast<float>(a) + planeV_ * static_cast<float>(b);
    };
    const QColor minor(120, 136, 152, 46);
    // 线数过多（缩得很小）时只画主轴，免得铺满屏幕。
    if ((a1 - a0) / step > 400.0 || (b1 - b0) / step > 400.0) {
        lines.push_back({planePoint(0.0, b0), planePoint(0.0, b1), axisColor(planeV_), 1.4f});
        lines.push_back({planePoint(a0, 0.0), planePoint(a1, 0.0), axisColor(planeU_), 1.4f});
        return lines;
    }
    for (double a = a0; a <= a1 + 0.5 * step; a += step) {
        const bool axis = std::abs(a) < 0.5 * step;
        lines.push_back({planePoint(a, b0), planePoint(a, b1), axis ? axisColor(planeV_) : minor, axis ? 1.4f : 1.0f});
    }
    for (double b = b0; b <= b1 + 0.5 * step; b += step) {
        const bool axis = std::abs(b) < 0.5 * step;
        lines.push_back({planePoint(a0, b), planePoint(a1, b), axis ? axisColor(planeU_) : minor, axis ? 1.4f : 1.0f});
    }
    return lines;
}

QColor GeometryViewLayer::itemFaceColor(const Item& item) const {
    // 选中时不变色，只让棱线发光（见 paintItemsSoftware）。
    QColor color = item.color;
    color.setAlpha(item.ghost ? 44 : (item.kind == ItemKind::Solid ? 255 : 150));
    return color;
}

QColor GeometryViewLayer::itemEdgeColor(const Item& item) const {
    return item.ghost                     ? QColor(176, 196, 214, 110)
           : selectedIds_.contains(item.id) ? kSelectedCoreColor
           : item.kind == ItemKind::Path ? item.color.lighter(130)
                                         : QColor(22, 28, 34);
}

float GeometryViewLayer::itemEdgeWidth(const Item& item) const {
    return static_cast<float>((item.kind == ItemKind::Path ? 2.2 : 1.3) * gt::ui::UiScale::instance().scale());
}

std::vector<std::array<QVector3D, 2>> GeometryViewLayer::selectionOutline(const Item& item) const {
    std::vector<std::array<QVector3D, 2>> segments;
    if (item.ghost || item.kind != ItemKind::Solid || item.smoothing == nullptr || !selectedIds_.contains(item.id)) {
        return segments;
    }
    const int vertexCount = static_cast<int>(item.vertices.size());
    for (const auto& edge : gt::rendering::silhouetteEdges(*item.smoothing, item.vertices, item.faces, viewDirection())) {
        if (edge[0] < 0 || edge[1] < 0 || edge[0] >= vertexCount || edge[1] >= vertexCount) {
            continue;
        }
        segments.push_back({item.vertices[static_cast<std::size_t>(edge[0])], item.vertices[static_cast<std::size_t>(edge[1])]});
    }
    return segments;
}

// —— 拾取 ——

const std::vector<GeometryViewLayer::ProjectedItem>& GeometryViewLayer::projection() const {
    const quint64 viewRevision = host_ != nullptr ? host_->layerViewRevision() : 0;
    if (projectedValid_ && projectedViewRevision_ == viewRevision && projectedItemsRevision_ == itemsRevision_) {
        return projected_;
    }
    projected_.assign(items_.size(), ProjectedItem{});
    if (host_ == nullptr) {
        return projected_;
    }
    for (std::size_t itemIndex = 0; itemIndex < items_.size(); ++itemIndex) {
        const Item& item = items_[itemIndex];
        ProjectedItem& out = projected_[itemIndex];
        double minX = 1.0e300;
        double minY = 1.0e300;
        double maxX = -1.0e300;
        double maxY = -1.0e300;
        const auto add = [&](const QVector3D& world, std::vector<QPointF>& points, std::vector<float>& depths) {
            double depth = 0.0;
            const QPointF screen = host_->layerProjectToScreen(world, &depth);
            points.push_back(screen);
            depths.push_back(static_cast<float>(depth));
            minX = std::min(minX, screen.x());
            maxX = std::max(maxX, screen.x());
            minY = std::min(minY, screen.y());
            maxY = std::max(maxY, screen.y());
        };
        out.points.reserve(item.vertices.size());
        out.depths.reserve(item.vertices.size());
        for (const QVector3D& vertex : item.vertices) {
            add(vertex, out.points, out.depths);
        }
        const int vertexCount = static_cast<int>(item.vertices.size());
        const bool closedSolid = item.kind == ItemKind::Solid;
        out.pickableFaces.assign(item.faces.size(), 0);
        for (std::size_t faceIndex = 0; faceIndex < item.faces.size(); ++faceIndex) {
            const auto& face = item.faces[faceIndex];
            if (!validFace(face, vertexCount)) {
                continue;
            }
            const QPointF& a = out.points[static_cast<std::size_t>(face[0])];
            const QPointF& b = out.points[static_cast<std::size_t>(face[1])];
            const QPointF& c = out.points[static_cast<std::size_t>(face[2])];
            // 屏幕 y 向下：朝向观察者（逆时针）的三角形在屏幕上为顺时针，叉积为负。
            const double area = cross2(a, b, c);
            if (std::abs(area) < 1.0e-12 || (closedSolid && area > 1.0e-9)) {
                continue;
            }
            out.pickableFaces[faceIndex] = 1;
        }
        out.edgePoints.resize(item.edges.size());
        out.edgeDepths.resize(item.edges.size());
        for (std::size_t edgeIndex = 0; edgeIndex < item.edges.size(); ++edgeIndex) {
            for (const QVector3D& point : item.edges[edgeIndex]) {
                add(point, out.edgePoints[edgeIndex], out.edgeDepths[edgeIndex]);
            }
        }
        out.bounds = minX <= maxX ? QRectF(QPointF(minX, minY), QPointF(maxX, maxY)) : QRectF();
    }
    projectedViewRevision_ = viewRevision;
    projectedItemsRevision_ = itemsRevision_;
    projectedValid_ = true;
    return projected_;
}

bool GeometryViewLayer::hitAt(const QPointF& position, bool trianglesOnly, double* hitDepth, int* hitItem, int* hitTriangle) const {
    const double tolerance = 6.0 * gt::ui::UiScale::instance().scale();
    // 棱线略向视点偏移：与所在面片同深度时算棱线在前。
    const double edgeBias = 1.0e-3 * std::max(1.0, 40.0 / std::max(pixelsPerUnit(), 1.0e-9));
    const std::vector<ProjectedItem>& projected = projection();
    bool found[2] = {false, false};  // [0] 实体 [1] 虚影
    double bestDepth[2] = {0.0, 0.0};
    int bestItem[2] = {-1, -1};
    int bestTriangle[2] = {-1, -1};
    for (std::size_t itemIndex = 0; itemIndex < items_.size() && itemIndex < projected.size(); ++itemIndex) {
        const Item& item = items_[itemIndex];
        const ProjectedItem& projectedItem = projected[itemIndex];
        if ((projectedItem.points.empty() && projectedItem.edgePoints.empty())
            || !projectedItem.bounds.adjusted(-tolerance, -tolerance, tolerance, tolerance).contains(position)) {
            continue;
        }
        const int slot = item.ghost ? 1 : 0;
        const auto consider = [&](double depth, int triangle) {
            if (!found[slot] || depth < bestDepth[slot]) {
                found[slot] = true;
                bestDepth[slot] = depth;
                bestItem[slot] = static_cast<int>(itemIndex);
                bestTriangle[slot] = triangle;
            }
        };
        for (std::size_t faceIndex = 0; faceIndex < item.faces.size(); ++faceIndex) {
            if (!projectedItem.pickableFaces[faceIndex]) {
                continue;
            }
            const auto& face = item.faces[faceIndex];
            const QPointF& a = projectedItem.points[static_cast<std::size_t>(face[0])];
            const QPointF& b = projectedItem.points[static_cast<std::size_t>(face[1])];
            const QPointF& c = projectedItem.points[static_cast<std::size_t>(face[2])];
            if (!pointInTriangle(position, a, b, c)) {
                continue;
            }
            const double area = cross2(a, b, c);
            const double wa = cross2(b, c, position) / area;
            const double wb = cross2(c, a, position) / area;
            consider(wa * projectedItem.depths[static_cast<std::size_t>(face[0])] + wb * projectedItem.depths[static_cast<std::size_t>(face[1])]
                         + (1.0 - wa - wb) * projectedItem.depths[static_cast<std::size_t>(face[2])],
                     static_cast<int>(faceIndex));
        }
        if (trianglesOnly) {
            continue;
        }
        for (std::size_t edgeIndex = 0; edgeIndex < projectedItem.edgePoints.size(); ++edgeIndex) {
            const auto& points = projectedItem.edgePoints[edgeIndex];
            const auto& depths = projectedItem.edgeDepths[edgeIndex];
            for (std::size_t idx = 1; idx < points.size(); ++idx) {
                if (distanceToSegment(position, points[idx - 1], points[idx]) > tolerance) {
                    continue;
                }
                const double t = segmentParameter(position, points[idx - 1], points[idx]);
                consider((1.0 - t) * depths[idx - 1] + t * depths[idx] - edgeBias, -1);
            }
        }
    }
    const int slot = found[0] ? 0 : (found[1] ? 1 : -1);
    if (slot < 0) {
        return false;
    }
    if (hitDepth != nullptr) {
        *hitDepth = bestDepth[slot];
    }
    if (hitItem != nullptr) {
        *hitItem = bestItem[slot];
    }
    if (hitTriangle != nullptr) {
        *hitTriangle = bestTriangle[slot];
    }
    return true;
}

int GeometryViewLayer::pickAt(const QPointF& position) const {
    int itemIndex = -1;
    if (!hitAt(position, false, nullptr, &itemIndex) || itemIndex < 0 || itemIndex >= static_cast<int>(items_.size())) {
        return 0;
    }
    return items_[static_cast<std::size_t>(itemIndex)].id;
}

bool GeometryViewLayer::surfacePointAt(const QPointF& position, QVector3D* point) const {
    double depth = 0.0;
    if (host_ == nullptr || point == nullptr || !hitAt(position, true, &depth, nullptr)) {
        return false;
    }
    *point = host_->layerUnproject(position, depth);
    return true;
}

bool GeometryViewLayer::faceAt(const QPointF& position, int* itemId, int* triangle, QVector3D* point) const {
    double depth = 0.0;
    int itemIndex = -1;
    int hitTriangle = -1;
    if (host_ == nullptr || !hitAt(position, true, &depth, &itemIndex, &hitTriangle) || itemIndex < 0
        || itemIndex >= static_cast<int>(items_.size()) || hitTriangle < 0) {
        return false;
    }
    const Item& item = items_[static_cast<std::size_t>(itemIndex)];
    if (item.ghost || item.id <= 0) {
        return false;
    }
    *itemId = item.id;
    *triangle = hitTriangle;
    *point = host_->layerUnproject(position, depth);
    return true;
}

bool GeometryViewLayer::orbitAnchorAt(const QPointF& position, QVector3D* point) const {
    double depth = 0.0;
    if (host_ == nullptr || point == nullptr || !hitAt(position, false, &depth, nullptr)) {
        return false;
    }
    *point = host_->layerUnproject(position, depth);
    return true;
}

QList<int> GeometryViewLayer::itemsInRect(const QRectF& rect, bool crossing) const {
    QList<int> ids;
    const std::vector<ProjectedItem>& projected = projection();
    for (std::size_t itemIndex = 0; itemIndex < items_.size() && itemIndex < projected.size(); ++itemIndex) {
        const Item& item = items_[itemIndex];
        const ProjectedItem& projectedItem = projected[itemIndex];
        bool hit = false;
        if (crossing) {
            // 包围框放宽 1 像素：水平/竖直的路径包围框没有面积，intersects 恒为假。
            if (!projectedItem.points.empty() || !projectedItem.edgePoints.empty()) {
                if (!projectedItem.bounds.adjusted(-1.0, -1.0, 1.0, 1.0).intersects(rect)) {
                    continue;
                }
                for (std::size_t faceIndex = 0; faceIndex < item.faces.size() && !hit; ++faceIndex) {
                    if (!projectedItem.pickableFaces[faceIndex]) {
                        continue;
                    }
                    const auto& face = item.faces[faceIndex];
                    const QPointF& a = projectedItem.points[static_cast<std::size_t>(face[0])];
                    const QPointF& b = projectedItem.points[static_cast<std::size_t>(face[1])];
                    const QPointF& c = projectedItem.points[static_cast<std::size_t>(face[2])];
                    hit = pointInTriangle(rect.center(), a, b, c) || segmentTouchesRect(a, b, rect) || segmentTouchesRect(b, c, rect)
                          || segmentTouchesRect(c, a, rect);
                }
                for (std::size_t edgeIndex = 0; edgeIndex < projectedItem.edgePoints.size() && !hit; ++edgeIndex) {
                    const auto& points = projectedItem.edgePoints[edgeIndex];
                    for (std::size_t idx = 1; idx < points.size() && !hit; ++idx) {
                        hit = segmentTouchesRect(points[idx - 1], points[idx], rect);
                    }
                }
            }
        } else {
            // 窗选：网格顶点与棱线点全部落在框内。
            bool any = !projectedItem.points.empty();
            bool allInside = std::all_of(projectedItem.points.begin(), projectedItem.points.end(),
                                         [&rect](const QPointF& point) { return rect.contains(point); });
            for (const auto& points : projectedItem.edgePoints) {
                any = any || !points.empty();
                allInside = allInside
                            && std::all_of(points.begin(), points.end(), [&rect](const QPointF& point) { return rect.contains(point); });
            }
            hit = any && allInside;
        }
        if (hit) {
            // 每个图元一项（剖切预览中同一实体的两半各算一项，虚影的 id 为 0），由调用方筛选。
            ids.push_back(item.id);
        }
    }
    return ids;
}

// —— 绘制 ——

void GeometryViewLayer::paintItemsSoftware(QPainter& painter) const {
    if (host_ == nullptr) {
        return;
    }
    struct Primitive {
        float depth = 0.0f;
        int itemIndex = 0;
        bool line = false;
        std::array<QPointF, 3> points;
        QColor color;
    };
    const double ui = gt::ui::UiScale::instance().scale();
    const QVector3D viewDir = viewDirection();
    std::vector<Primitive> primitives;
    for (int itemIndex = 0; itemIndex < static_cast<int>(items_.size()); ++itemIndex) {
        const Item& item = items_[static_cast<std::size_t>(itemIndex)];
        if (item.kind == ItemKind::RetainedMesh) continue;
        const QColor faceColor = itemFaceColor(item);
        std::vector<QPointF> screen;
        std::vector<float> depth;
        screen.reserve(item.vertices.size());
        depth.reserve(item.vertices.size());
        for (const QVector3D& vertex : item.vertices) {
            double d = 0.0;
            screen.push_back(host_->layerProjectToScreen(vertex, &d));
            depth.push_back(static_cast<float>(d));
        }
        const bool closedSolid = item.kind == ItemKind::Solid;
        for (const auto& face : item.faces) {
            if (!validFace(face, static_cast<int>(screen.size()))) {
                continue;
            }
            const QVector3D& a = item.vertices[static_cast<std::size_t>(face[0])];
            const QVector3D& b = item.vertices[static_cast<std::size_t>(face[1])];
            const QVector3D& c = item.vertices[static_cast<std::size_t>(face[2])];
            QVector3D normal = QVector3D::crossProduct(b - a, c - a);
            if (normal.lengthSquared() <= 0.0f) {
                continue;
            }
            normal.normalize();
            double facing = -static_cast<double>(QVector3D::dotProduct(normal, viewDir));
            if (closedSolid && facing < -1.0e-4) {
                continue;  // 背面剔除
            }
            facing = std::abs(facing);
            const double intensity = 0.32 + 0.5 * facing + 0.22 * std::max(0.0, static_cast<double>(normal.z()));
            const std::size_t i0 = static_cast<std::size_t>(face[0]);
            const std::size_t i1 = static_cast<std::size_t>(face[1]);
            const std::size_t i2 = static_cast<std::size_t>(face[2]);
            primitives.push_back(Primitive{(depth[i0] + depth[i1] + depth[i2]) / 3.0f, itemIndex, false,
                                           {screen[i0], screen[i1], screen[i2]}, shaded(faceColor, intensity, faceColor.alpha())});
        }
        const QColor edgeColor = itemEdgeColor(item);
        const float edgeBias = 1.0e-3f * static_cast<float>(std::max(1.0, 40.0 / std::max(pixelsPerUnit(), 1.0e-9)));
        const auto addLine = [&](const QVector3D& from, const QVector3D& to) {
            double da = 0.0;
            double db = 0.0;
            const QPointF a = host_->layerProjectToScreen(from, &da);
            const QPointF b = host_->layerProjectToScreen(to, &db);
            primitives.push_back(Primitive{static_cast<float>(0.5 * (da + db)) - edgeBias, itemIndex, true, {a, b, QPointF()}, edgeColor});
        };
        for (const auto& polyline : item.edges) {
            for (std::size_t idx = 1; idx < polyline.size(); ++idx) {
                addLine(polyline[idx - 1], polyline[idx]);
            }
        }
        for (const auto& segment : selectionOutline(item)) {
            addLine(segment[0], segment[1]);
        }
    }
    std::sort(primitives.begin(), primitives.end(), [this](const Primitive& a, const Primitive& b) {
        const bool ghostA = items_[static_cast<std::size_t>(a.itemIndex)].ghost;
        const bool ghostB = items_[static_cast<std::size_t>(b.itemIndex)].ghost;
        if (ghostA != ghostB) {
            return ghostA;
        }
        return a.depth > b.depth;
    });
    painter.save();
    for (const Primitive& primitive : primitives) {
        if (!primitive.line) {
            painter.setRenderHint(QPainter::Antialiasing, false);
            painter.setPen(QPen(primitive.color, 1.0));
            painter.setBrush(primitive.color);
            painter.drawPolygon(primitive.points.data(), 3);
        } else {
            const Item& item = items_[static_cast<std::size_t>(primitive.itemIndex)];
            painter.setRenderHint(QPainter::Antialiasing, true);
            const bool glowing = !item.ghost && selectedIds_.contains(item.id);
            if (glowing) {
                painter.setPen(QPen(kSelectedGlowColor, 6.2 * ui, Qt::SolidLine, Qt::RoundCap));
                painter.drawLine(primitive.points[0], primitive.points[1]);
            }
            painter.setPen(QPen(primitive.color, (glowing ? 1.8 : item.kind == ItemKind::Path ? 2.2 : 1.3) * ui,
                                Qt::SolidLine, Qt::RoundCap));
            painter.drawLine(primitive.points[0], primitive.points[1]);
        }
    }
    painter.restore();
}

void GeometryViewLayer::paintOverlay(QPainter& painter, const QRectF& viewRect) const {
    if (host_ == nullptr) {
        return;
    }
    const double ui = gt::ui::UiScale::instance().scale();
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    const QColor rubber(110, 224, 255);
    // 剖切面：半透明填充（不抗锯齿，相邻小面之间不留缝）+ 虚线边界。
    if (!overlay_.fills.empty()) {
        painter.setRenderHint(QPainter::Antialiasing, false);
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(rubber.red(), rubber.green(), rubber.blue(), 40));
        for (const auto& polygon : overlay_.fills) {
            QPolygonF screen;
            for (const QVector3D& point : polygon) {
                screen << worldToScreen(point);
            }
            painter.drawPolygon(screen);
        }
        painter.setBrush(Qt::NoBrush);
        painter.setRenderHint(QPainter::Antialiasing, true);
    }
    // 动态工作平面所在的面：三角形并成一条路径整体填充（相邻三角形不叠色、不露缝），再描边界。
    if (!overlay_.faceTriangles.empty()) {
        QPainterPath path;
        path.setFillRule(Qt::WindingFill);
        for (const auto& triangle : overlay_.faceTriangles) {
            path.addPolygon(QPolygonF{worldToScreen(triangle[0]), worldToScreen(triangle[1]), worldToScreen(triangle[2])});
            path.closeSubpath();
        }
        painter.fillPath(path, QColor(rubber.red(), rubber.green(), rubber.blue(), 58));
        painter.setPen(QPen(QColor(rubber.red(), rubber.green(), rubber.blue(), 230), 2.0 * ui, Qt::SolidLine, Qt::RoundCap));
        for (const auto& segment : overlay_.faceBoundary) {
            painter.drawLine(worldToScreen(segment[0]), worldToScreen(segment[1]));
        }
    }
    painter.setBrush(Qt::NoBrush);
    const auto drawPolylines = [&](const std::vector<std::vector<QVector3D>>& polylines) {
        for (const auto& polyline : polylines) {
            QPolygonF screen;
            for (const QVector3D& point : polyline) {
                screen << worldToScreen(point);
            }
            painter.drawPolyline(screen);
        }
    };
    painter.setPen(QPen(QColor(rubber.red(), rubber.green(), rubber.blue(), 190), 1.2 * ui, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
    drawPolylines(overlay_.outlines);
    painter.setPen(QPen(rubber, 1.6 * ui, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    drawPolylines(overlay_.previewLines);
    // 修剪预览：将被剪掉的一段画成粗红虚线，盖在原线上。
    painter.setPen(QPen(QColor(255, 104, 88), 3.0 * ui, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
    drawPolylines(overlay_.removedLines);
    for (const auto& guide : overlay_.guideLines) {
        paintGuideLine(painter, worldToScreen(guide[0]), worldToScreen(guide[1]));
    }
    for (const AxisLine& line : overlay_.axisLines) {
        const QPointF from = worldToScreen(line.from);
        const QPointF to = worldToScreen(line.to);
        QColor color = line.color;
        if (!line.highlighted) {
            color.setAlpha(215);
        }
        painter.setPen(QPen(color, (line.highlighted ? 3.4 : 2.0) * ui, line.dashed ? Qt::DashLine : Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(from, to);
        if (!line.label.isEmpty()) {
            painter.setPen(Qt::NoPen);
            painter.setBrush(color);
            painter.drawEllipse(to, (line.highlighted ? 3.6 : 2.6) * ui, (line.highlighted ? 3.6 : 2.6) * ui);
            painter.setBrush(Qt::NoBrush);
            QFont font = painter.font();
            font.setBold(line.highlighted);
            painter.setFont(font);
            painter.setPen(color);
            const QPointF direction = to - from;
            const double length = std::hypot(direction.x(), direction.y());
            const QPointF offset = length > 1.0e-6 ? direction / length * (9.0 * ui) : QPointF(6.0 * ui, -6.0 * ui);
            const QRectF box(to + offset - QPointF(12.0 * ui, 8.0 * ui), QSizeF(24.0 * ui, 16.0 * ui));
            painter.drawText(box, Qt::AlignCenter, line.label);
        }
    }
    painter.setPen(QPen(QColor(16, 22, 28), 1.0));
    painter.setBrush(QColor(255, 214, 90));
    const double markerSize = 3.0 * ui;
    for (const QVector3D& marker : overlay_.markers) {
        const QPointF center = worldToScreen(marker);
        painter.drawRect(QRectF(center.x() - markerSize, center.y() - markerSize, 2.0 * markerSize, 2.0 * markerSize));
    }
    if (overlay_.hasCursorPoint) {
        paintCursorMarker(painter, worldToScreen(overlay_.cursorPoint), overlay_.snapped);
    }
    QStringList lines = overlay_.cursorText;
    if (overlay_.snapped && !overlay_.snapLabel.isEmpty()) {
        lines.push_back(overlay_.snapLabel);
    }
    if (cursorInside_) {
        paintCursorBox(painter, cursorPosition_, lines, viewRect);
    }
    painter.restore();
}

void GeometryViewLayer::paintCursorMarker(QPainter& painter, const QPointF& point, bool snapped) {
    const double ui = gt::ui::UiScale::instance().scale();
    const double r = 6.0 * ui;
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    if (snapped) {
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(80, 220, 255), 2.0 * ui));
        painter.drawRect(QRectF(point.x() - r, point.y() - r, 2.0 * r, 2.0 * r));
    } else {
        painter.setPen(QPen(QColor(236, 244, 250, 235), 1.2 * ui));
        painter.drawLine(point + QPointF(-r * 1.6, 0.0), point + QPointF(r * 1.6, 0.0));
        painter.drawLine(point + QPointF(0.0, -r * 1.6), point + QPointF(0.0, r * 1.6));
    }
    painter.restore();
}

void GeometryViewLayer::paintGuideLine(QPainter& painter, const QPointF& from, const QPointF& to) {
    const double ui = gt::ui::UiScale::instance().scale();
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(QPen(QColor(220, 230, 240, 200), 1.0 * ui, Qt::DashLine));
    painter.drawLine(from, to);
    painter.restore();
}

void GeometryViewLayer::paintCursorBox(QPainter& painter, const QPointF& cursor, const QStringList& lines, const QRectF& viewRect) {
    if (lines.isEmpty()) {
        return;
    }
    const double ui = gt::ui::UiScale::instance().scale();
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    QFont font = painter.font();
    font.setBold(false);
    if (font.pointSizeF() <= 0.0) {
        font.setPointSizeF(9.0);
    }
    painter.setFont(font);
    const QFontMetricsF metrics(font);
    double textWidth = 0.0;
    for (const QString& line : lines) {
        textWidth = std::max(textWidth, metrics.horizontalAdvance(line));
    }
    const double lineHeight = metrics.height();
    QRectF box(cursor + QPointF(16.0 * ui, 14.0 * ui), QSizeF(textWidth + 14.0 * ui, lineHeight * lines.size() + 8.0 * ui));
    if (box.right() > viewRect.right()) {
        box.moveRight(cursor.x() - 16.0 * ui);
    }
    if (box.bottom() > viewRect.bottom()) {
        box.moveBottom(cursor.y() - 14.0 * ui);
    }
    painter.setPen(QPen(QColor(110, 140, 170, 200), 1.0));
    painter.setBrush(QColor(18, 24, 30, 230));
    painter.drawRoundedRect(box, 4.0 * ui, 4.0 * ui);
    for (int index = 0; index < lines.size(); ++index) {
        painter.setPen(index == 0 ? QColor(226, 236, 244) : QColor(255, 214, 90));
        painter.drawText(QRectF(box.left() + 7.0 * ui, box.top() + 4.0 * ui + lineHeight * index, textWidth + 2.0, lineHeight),
                         Qt::AlignLeft | Qt::AlignVCenter, lines[index]);
    }
    painter.restore();
}

// —— 宿主转发的鼠标事件 ——

void GeometryViewLayer::handleClick(const QPointF& position, Qt::KeyboardModifiers modifiers) {
    cursorPosition_ = position;
    cursorInside_ = true;
    emit clicked(position, pickAt(position), modifiers);
}

void GeometryViewLayer::handleBoxSelection(const QRectF& rect, bool crossing, Qt::KeyboardModifiers modifiers) {
    emit boxSelected(itemsInRect(rect, crossing), modifiers);
    emit boxDragged(rect, crossing, modifiers);
}

void GeometryViewLayer::handleRightClick() {
    emit rightClicked();
}

void GeometryViewLayer::handleCursorMoved(const QPointF& position) {
    cursorPosition_ = position;
    cursorInside_ = true;
    emit cursorMoved(position);
    repaint();
}

void GeometryViewLayer::handleCursorLeft() {
    if (!cursorInside_) {
        return;
    }
    cursorInside_ = false;
    emit cursorLeft();
    repaint();
}

} // namespace gt::geometry
