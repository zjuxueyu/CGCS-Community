#include "dialogs/ContactFaceView.h"

#include "model/ContactFaceGeometry.h"
#include "model/GuiModel.h"
#include "rendering/CompoundMesh.h"
#include "rendering/AxialSpringGeometry.h"

#include <QApplication>
#include <QMouseEvent>
#include <QPainter>
#include <QQuaternion>
#include <QSet>
#include <QWheelEvent>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace {
using Vec = QVector3D;

QQuaternion orientation(const QString& plane) {
    const Vec x(1,0,0), y(0,1,0), z(0,0,1);
    // Axes in camera coordinates. Looking along -X keeps +Y right and +Z up.
    const auto zy = QQuaternion::fromAxes(z, x, y);
    if (plane == "ZY" || plane == "YZ") return zy;
    if (plane == "XZ" || plane == "ZX") return QQuaternion::fromAxes(x, -z, y);
    if (plane == "XY" || plane == "YX") return {};
    return QQuaternion::fromEulerAngles(18.f, -31.f, 0.f) * zy;
}

QRgb shade(QRgb rgb, float brightness) {
    const auto channel = [brightness](int c) { return std::min(255, int(c * brightness + 9)); };
    return qRgb(channel(qRed(rgb)), channel(qGreen(rgb)), channel(qBlue(rgb)));
}

struct Face {
    int body, index;
    std::array<int,3> vertex;
    Vec normal;
    QRgb color;
    int selected = 0;
};

void drawAxes(QPainter& p, QQuaternion rotation, int height) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    p.translate(46, height - 46);
    const QColor colors[] = {QColor("#ff8678"), QColor("#52dca8"), QColor("#71bcff")};
    for (int i = 0; i < 3; ++i) {
        Vec a;
        a[i] = 1;
        const auto v = rotation.rotatedVector(a);
        const QPointF d(v.x(), -v.y());
        if (d.manhattanLength() < .12) continue;
        p.setPen(QPen(colors[i], 2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(), 24 * d);
        p.save();
        p.translate(33 * d);
        p.setPen(QPen(colors[i], 1.5, Qt::SolidLine, Qt::RoundCap));
        if (i == 0) {
            p.drawLine(-3,-4,3,4);
            p.drawLine(3,-4,-3,4);
        } else if (i == 1) {
            p.drawLine(-3,-4,0,0);
            p.drawLine(3,-4,0,0);
            p.drawLine(0,0,0,4);
        } else {
            p.drawLine(-3,-4,3,-4);
            p.drawLine(3,-4,-3,4);
            p.drawLine(-3,4,3,4);
        }
        p.restore();
    }
    p.restore();
}
} // namespace

struct ContactFaceView::Scene {
    std::vector<Vec> vertices, projected;
    std::vector<Face> faces;
    std::vector<int> visible, patch;
    std::unordered_map<int,int> offsets;
    std::unordered_map<int,std::vector<int>> faceIds;
    QQuaternion camera = orientation({});
    Vec origin;
    double extent = 1., zoom = 1.;
    QPointF pan, pressed, last;
    Qt::MouseButton button = Qt::NoButton;
    bool dragging = false;
    int hover = -1;

    // A single z/ID buffer drives drawing and picking. Hovering only recolors
    // the image and never searches through the mesh or repeats projection.
    QImage image;
    std::vector<int> ids;
    std::vector<float> depth;
    std::vector<QRgb> colors;
    bool geometryDirty = true, colorsDirty = true;
    double ratio = 1.;

    explicit Scene(const gt::model::GuiModel& model,bool showMembers) {
        for (const auto& body : model.generalizedNodes()) {
            const auto mesh = gt::model::contactMesh(body);
            const auto v = mesh["vertices"].toArray(), triangles = mesh["triangles"].toArray();
            if (triangles.isEmpty()) continue;
            std::vector<QColor> paint(v.size(), body.appearance.color.isValid() ?
                                       body.appearance.color : QColor("#859eb8"));
            gt::rendering::compound::paint(body, paint);
            const int first = int(vertices.size());
            auto& lookup = faceIds[body.id];
            lookup.assign(triangles.size(), -1);
            for (auto raw : v) {
                const auto a = raw.toArray();
                vertices.emplace_back(float(a.at(0).toDouble()), float(a.at(1).toDouble()),
                                      float(a.at(2).toDouble()));
            }
            for (int i = 0; i < triangles.size(); ++i) {
                const auto f = triangles.at(i).toArray();
                if (f.size() != 3) continue;
                std::array<int,3> vi;
                for (int j = 0; j < 3; ++j) vi[j] = f.at(j).toInt(-1);
                if (std::any_of(vi.begin(), vi.end(), [&](int j){ return j < 0 || j >= v.size(); })) continue;
                const QRgb rgb = paint[vi[0]].rgb();
                for (int& j : vi) j += first;
                auto normal = Vec::crossProduct(vertices[vi[1]] - vertices[vi[0]],
                                                vertices[vi[2]] - vertices[vi[0]]);
                if (body.kind == "Cuboid") normal = -normal;
                // Sub-mm facets often have areas below QVector3D's fuzzy zero.
                const auto length = normal.length();
                if (!(length > 0) || !std::isfinite(length)) continue;
                lookup[i] = int(faces.size());
                faces.push_back({body.id, i, vi, normal / length, rgb});
            }
            offsets.emplace(body.id, first);
        }
        if(showMembers) appendMembers(model);
        projected.resize(vertices.size());
        colors.resize(faces.size());
        groupFacets();
        // Named working faces can span a curved rail or a complete roller.
        // Use the same membership on hover that the dialog uses on click.
        int named = int(faces.size());
        for (const auto& body : model.generalizedNodes()) {
            if (!faceIds.contains(body.id)) continue;
            const auto& lookup = faceIds.at(body.id);
            for (const auto& part : body.meshParts) {
                for (const auto& surface : part.toObject()["contactFaces"].toArray()) {
                    for (const auto& t : surface.toObject()["triangles"].toArray()) {
                        const int j = t.toInt(-1);
                        if (j >= 0 && j < int(lookup.size()) && lookup[j] >= 0)
                            patch[lookup[j]] = named;
                    }
                    ++named;
                }
            }
        }
        filter(0, -1, -1);
    }

    // Non-pickable line geometry for assembly previews. Keep the original
    // body triangle IDs untouched and reuse the viewport's actual routes.
    void appendMembers(const gt::model::GuiModel& model) {
        auto locate=[&](int id,Vec* point) {
            auto* site=model.findSubnode(id);
            if(!site) return false;
            *point=site->localCoord;
            return true;
        };
        for(const auto& e:model.elements()) {
            auto face=[&](int a,int b,int c) {
                const auto normal=Vec::crossProduct(vertices[b]-vertices[a],vertices[c]-vertices[a]);
                const float norm=normal.length();
                if(norm>0.) faces.push_back({0,-1,{a,b,c},normal/norm,e.appearance.color.rgb()});
            };
            if(gt::model::isAxialSpring(e)) {
                Vec a,b;
                if(e.subnodeIds.size()!=2 || !locate(e.subnodeIds[0],&a) || !locate(e.subnodeIds[1],&b)) continue;
                const auto coil=gt::rendering::springGeometry(e,a,b,true);
                const int base=int(vertices.size());
                for(const auto& v:coil.vertices) vertices.push_back(v.centre+v.offset);
                const auto& ix=coil.indices;
                for(size_t i=0;i+2<ix.size();i+=3) face(base+ix[i],base+ix[i+1],base+ix[i+2]);
            } else {
                const auto path=gt::rendering::compound::route(model,e,locate);
                const float r=float(e.appearance.diameter*.5);
                if(!(r>0.f)) continue;
                for(size_t j=1;j<path.size();++j) {
                    const int base=int(vertices.size());
                    const auto orient=QQuaternion::rotationTo({0,0,1},(path[j]-path[j-1]).normalized());
                    constexpr int n=10;
                    for(int k=0;k<n;++k) {
                        const float t=6.2831853f*k/n;
                        auto v=orient.rotatedVector({r*std::cos(t),r*std::sin(t),0});
                        vertices.push_back(path[j-1]+v);
                        vertices.push_back(path[j]+v);
                    }
                    for(int k=0;k<n;++k) {
                        int a=base+2*k,b=base+2*((k+1)%n);
                        face(a,b,b+1);face(a,b+1,a+1);
                    }
                }
            }
        }
    }

    // Join adjacent, nearly coplanar triangles for inexpensive hover feedback.
    // A click still reports the exact triangle to the full surface recognizer.
    void groupFacets() {
        std::unordered_map<std::uint64_t,int> edges;
        edges.reserve(2 * faces.size());
        auto root = [&](int i) {
            while (patch[i] != i) {
                patch[i] = patch[patch[i]];
                i = patch[i];
            }
            return i;
        };
        for (int i = 0; i < int(faces.size()); ++i) {
            patch.push_back(i);
            const auto& f = faces[i];
            for (int j = 0; j < 3; ++j) {
                int a = f.vertex[j], b = f.vertex[(j+1)%3];
                if (a > b) std::swap(a,b);
                const auto key = (std::uint64_t(a) << 32) | std::uint32_t(b);
                const auto [it, fresh] = edges.emplace(key, i);
                if (!fresh && Vec::dotProduct(f.normal, faces[it->second].normal) > .99998f)
                    patch[root(i)] = root(it->second);
            }
        }
        for (int& p : patch) p = root(p);
    }

    void filter(int body, int first, int count) {
        visible.clear();
        const int offset = offsets.contains(body) ? offsets.at(body) : 0;
        for (int i = 0; i < int(faces.size()); ++i) {
            const auto& f = faces[i];
            if (body && body != f.body) continue;
            if (body && first >= 0 && count >= 0 &&
                std::any_of(f.vertex.begin(), f.vertex.end(), [&](int v) {
                    const int local = v - offset - first;
                    return local < 0 || local >= count;
                })) continue;
            visible.push_back(i);
        }
        fit();
    }

    void fit() {
        Vec lo, hi;
        if (!visible.empty()) lo = hi = vertices[faces[visible.front()].vertex[0]];
        for (int i : visible) for (int j : faces[i].vertex) {
            for (int a = 0; a < 3; ++a) {
                lo[a] = std::min(lo[a], vertices[j][a]);
                hi[a] = std::max(hi[a], vertices[j][a]);
            }
        }
        origin = (hi + lo) * .5f;
        extent = std::max(1.e-12, double((hi - lo).length()));
        zoom = 1.;
        pan = {};
        hover = -1;
        geometryDirty = true;
    }

    // Increment barycentric coordinates along scanlines. Evaluate both windings
    // so that open surfaces and inner bore walls can be picked from either side.
    void rasterize(int id) {
        const auto& vi = faces[id].vertex;
        const auto &a = projected[vi[0]], &b = projected[vi[1]], &c = projected[vi[2]];
        const int w = image.width(), h = image.height();
        const int x0 = std::max(0, int(std::floor(std::min({a.x(), b.x(), c.x()}))));
        const int x1 = std::min(w - 1, int(std::ceil(std::max({a.x(), b.x(), c.x()}))));
        const int y0 = std::max(0, int(std::floor(std::min({a.y(), b.y(), c.y()}))));
        const int y1 = std::min(h - 1, int(std::ceil(std::max({a.y(), b.y(), c.y()}))));
        if (x1 < x0 || y1 < y0) return;
        const auto ab = b - a, ac = c - a;
        const double det = double(ab.x()) * ac.y() - double(ab.y()) * ac.x();
        if (std::abs(det) < 1.e-9) return;
        const double du = ac.y() / det, dv = -ab.y() / det;
        for (int y = y0; y <= y1; ++y) {
            const double dy = y + .5 - a.y();
            double u = (x0 + .5 - a.x()) * du - dy * ac.x() / det;
            double v = (x0 + .5 - a.x()) * dv + dy * ab.x() / det;
            int k = y * w + x0;
            for (int x = x0; x <= x1; ++x, ++k, u += du, v += dv) {
                if (u < -1.e-9 || v < -1.e-9 || u + v > 1.000000001) continue;
                const auto z = float(a.z() + u * ab.z() + v * ac.z());
                if (z > depth[k]) {
                    depth[k] = z;
                    ids[k] = id;
                }
            }
        }
    }

    void render(QSize size, double dpr) {
        // Supersample small previews at rest, retaining a native-resolution
        // buffer during interactive rotation and on high-density displays.
        if (!dragging && size.width() * double(size.height()) < 650000.) dpr = std::max(2., dpr);
        const QSize pixels = size * dpr;
        if (pixels.isEmpty()) return;
        if (image.size() != pixels || ratio != dpr) {
            ratio = dpr;
            image = QImage(pixels, QImage::Format_RGB32);
            geometryDirty = true;
        }
        const int w = image.width(), h = image.height();
        if (geometryDirty) {
            const double scale = .93 * std::min(w, h) * zoom / extent;
            const Vec center(float(w * .5 + pan.x() * ratio), float(h * .5 + pan.y() * ratio), 0);
            const auto matrix = camera.toRotationMatrix();
            const Vec x(matrix(0,0), matrix(0,1), matrix(0,2));
            const Vec y(matrix(1,0), matrix(1,1), matrix(1,2));
            const Vec z(matrix(2,0), matrix(2,1), matrix(2,2));
            for (int i = 0; i < int(vertices.size()); ++i) {
                const Vec a = vertices[i] - origin;
                projected[i] = center + Vec(Vec::dotProduct(a,x), -Vec::dotProduct(a,y),
                                             Vec::dotProduct(a,z)) * float(scale);
            }
            ids.assign(size_t(w) * h, -1);
            depth.assign(ids.size(), -std::numeric_limits<float>::infinity());
            for (int id : visible) rasterize(id);
            geometryDirty = false;
            colorsDirty = true;
        }
        if (!colorsDirty) return;
        const Vec light = camera.conjugated().rotatedVector(Vec(-.35f, .55f, .76f));
        for (int id : visible) {
            const auto& f = faces[id];
            const bool underCursor = patch[id] == hover;
            const QRgb base = (f.selected & 1) ? qRgb(19,221,202) :
                              (f.selected & 2) ? qRgb(255,144,46) :
                              underCursor ? qRgb(255,221,107) : f.color;
            const float luminance = std::max(0.f, Vec::dotProduct(f.normal, light));
            colors[id] = shade(base, (underCursor ? 1.f : f.selected ? .83f : .61f) + .48f * luminance);
        }
        // Only draw silhouettes and sharp creases, never tessellation diagonals.
        auto edge = [&](int i, int j) {
            if (ids[i] == ids[j]) return false;
            return ids[j] < 0 || depth[i] > depth[j] + 4 ||
                   Vec::dotProduct(faces[ids[i]].normal, faces[ids[j]].normal) < .65f;
        };
        for (int y = 0; y < h; ++y) {
            auto* row = reinterpret_cast<QRgb*>(image.scanLine(y));
            for (int x = 0, i = y*w; x < w; ++x, ++i) {
                int id = ids[i];
                if (id < 0) row[x] = qRgb(24,34,46);
                else if ((x && edge(i,i-1)) || (y && edge(i,i-w)))
                    row[x] = shade(colors[id], .65f);
                else row[x] = colors[id];
            }
        }
        colorsDirty = false;
    }

    int hit(QPointF p) const {
        const int x = int(std::floor(p.x()*ratio)), y = int(std::floor(p.y()*ratio));
        if (x < 0 || y < 0 || x >= image.width() || y >= image.height()) return -1;
        const int hit=ids[y*image.width()+x];
        return hit>=0 && faces[hit].body>0 ? hit : -1;
    }
};

ContactFaceView::ContactFaceView(const gt::model::GuiModel& model, QWidget* parent,bool showMembers)
    : QWidget(parent), scene_(std::make_unique<Scene>(model,showMembers)) {
    setObjectName(QStringLiteral("contactFaceView"));
    setAttribute(Qt::WA_OpaquePaintEvent);
    setMouseTracking(true);
    setCursor(Qt::CrossCursor);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    setMinimumSize(260, 220);
}

ContactFaceView::~ContactFaceView() = default;

void ContactFaceView::setHighlight(int slot, int bodyId, const QJsonArray& triangles) {
    if (slot < 0 || slot > 1) return;
    auto& s = *scene_;
    const int mask = 1 << slot;
    QSet<int> selected;
    for (const auto& tri : triangles) selected.insert(tri.toInt(-1));
    for (auto& f : s.faces) {
        f.selected &= ~mask;
        if (bodyId == f.body && selected.contains(f.index)) f.selected |= mask;
    }
    s.colorsDirty = true;
    update();
}

void ContactFaceView::isolateSelected() {
    auto& s=*scene_;
    s.visible.clear();
    for(int i=0;i<int(s.faces.size());++i) if(s.faces[i].selected) s.visible.push_back(i);
    s.fit();
    update();
}

void ContactFaceView::setFilter(int bodyId, int firstVertex, int count) {
    scene_->filter(bodyId, firstVertex, count);
    update();
}

void ContactFaceView::setPlane(const QString& plane) {
    scene_->camera = orientation(plane.toUpper());
    scene_->fit();
    update();
}

QPointF ContactFaceView::trianglePosition(int bodyId, int triangle) const {
    auto& s = *scene_;
    auto it = s.faceIds.find(bodyId);
    if (it == s.faceIds.end() || triangle < 0 || triangle >= int(it->second.size())) return {-1,-1};
    const int id = it->second[triangle];
    if (id < 0 || !std::binary_search(s.visible.begin(), s.visible.end(), id)) return {-1,-1};
    s.render(size(), devicePixelRatioF());
    const auto& a = s.faces[id].vertex;
    const auto center = (s.projected[a[0]] + s.projected[a[1]] + s.projected[a[2]]) / 3;
    return center.toPointF() / s.ratio;
}

void ContactFaceView::paintEvent(QPaintEvent*) {
    auto& s = *scene_;
    s.render(size(), devicePixelRatioF());
    QPainter painter(this);
    painter.setRenderHint(QPainter::SmoothPixmapTransform);
    painter.drawImage(rect(), s.image);
    drawAxes(painter, s.camera, height());
}

void ContactFaceView::mousePressEvent(QMouseEvent* event) {
    auto& s = *scene_;
    if (s.button != Qt::NoButton) return;
    s.button = event->button();
    s.pressed = s.last = event->position();
    s.dragging = false;
}

void ContactFaceView::mouseMoveEvent(QMouseEvent* event) {
    auto& s = *scene_;
    const QPointF p = event->position();
    if (s.button == Qt::NoButton) {
        s.render(size(), devicePixelRatioF());
        const int hit = s.hit(p);
        const int id = hit < 0 ? -1 : s.patch[hit];
        if (s.hover == id) return;
        s.hover = id;
        s.colorsDirty = true;
    } else {
        if (!s.dragging && (p - s.pressed).manhattanLength() < QApplication::startDragDistance()) return;
        s.dragging = true;
        setCursor(Qt::ClosedHandCursor);
        const auto delta = p - s.last;
        s.last = p;
        if (s.button == Qt::MiddleButton || event->modifiers().testFlag(Qt::ShiftModifier)) {
            s.pan += delta;
        } else {
            auto turn = QQuaternion::fromEulerAngles(float(.45 * delta.y()), float(.45 * delta.x()), 0);
            s.camera = (turn * s.camera).normalized();
        }
        s.hover = -1;
        s.geometryDirty = true;
    }
    update();
}

void ContactFaceView::mouseReleaseEvent(QMouseEvent* event) {
    auto& s = *scene_;
    if (event->button() != s.button) return;
    s.button = Qt::NoButton;
    setCursor(Qt::CrossCursor);
    if (s.dragging) {
        s.dragging = false;
        update();
        return;
    }
    if (event->button() != Qt::LeftButton || !onFacePicked ||
        (event->position() - s.pressed).manhattanLength() >= QApplication::startDragDistance()) return;
    s.render(size(), devicePixelRatioF());
    const int hit = s.hit(event->position());
    if (hit < 0) return;
    const auto& f = s.faces[hit];
    onFacePicked(f.body, f.index);
}

void ContactFaceView::mouseDoubleClickEvent(QMouseEvent*) {
    scene_->button = Qt::NoButton;
    scene_->dragging = false;
    setCursor(Qt::CrossCursor);
    setPlane({});
}

void ContactFaceView::leaveEvent(QEvent*) {
    scene_->hover = -1;
    scene_->colorsDirty = true;
    update();
}

void ContactFaceView::wheelEvent(QWheelEvent* event) {
    auto& s = *scene_;
    const double ticks = event->angleDelta().isNull() ? event->pixelDelta().y() : event->angleDelta().y();
    const double zoom = std::clamp(s.zoom * std::pow(1.18, ticks / 120.), .05, 300.);
    const auto cursor = event->position() - QPointF(width()*.5, height()*.5);
    s.pan = cursor + (s.pan - cursor) * (zoom / s.zoom);
    s.zoom = zoom;
    s.hover = -1;
    s.geometryDirty = true;
    update();
    event->accept();
}
