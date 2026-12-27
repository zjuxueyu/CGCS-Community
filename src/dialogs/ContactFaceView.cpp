#include "dialogs/ContactFaceView.h"

#include "model/ContactFaceGeometry.h"
#include "analysis/MechanismPlane.h"
#include "analysis/RigidContactGeometry.h"
#include "model/FaceSelection.h"
#include "model/GuiModel.h"
#include "rendering/CompoundMesh.h"
#include "rendering/AxialSpringGeometry.h"

#include <QApplication>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QQuaternion>
#include <QSet>
#include <QVariantAnimation>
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
Vec displayPoint(const gt::analysis::Vec3& v) {
    return {float(v.x()),float(v.y()),float(v.z())};
}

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

struct ViewPose {
    Vec origin;
    QQuaternion orientation;
    double span = 1.;
    QPointF pan;
};

struct Focus {
    std::array<int,2> seeds{-1,-1};
    std::vector<Vec> track, rim;
    Vec centre, foot;
    float radius = 0;
    QQuaternion rotation;
};

Vec closestOnLine(Vec a, Vec b, Vec p) {
    const Vec ab = b-a;
    const float d = ab.lengthSquared();
    return d > 0 ? a + ab*std::clamp(Vec::dotProduct(ab,p-a)/d,0.f,1.f) : a;
}

// Keep the current horizon when turning towards a face. An oblique angle
// separates two opposing surfaces, which otherwise project onto one another.
QQuaternion faceOrientation(QQuaternion camera, Vec normal) {
    auto n = camera.rotatedVector(normal);
    if (n.z() < 0) n = -n;
    const Vec target = Vec(.42f,.26f,1.f).normalized();
    return (QQuaternion::rotationTo(n,target)*camera).normalized();
}

QRgb blend(QRgb a, QRgb b, int weight) {
    const int k = 256-weight;
    return qRgb((qRed(a)*k+qRed(b)*weight)>>8,(qGreen(a)*k+qGreen(b)*weight)>>8,
                (qBlue(a)*k+qBlue(b)*weight)>>8);
}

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
    Focus focus;
    bool focusing = false;
    int collisionBody = -1;
    QSet<int> enabledBodies;
    std::shared_ptr<const gt::analysis::RigidContactShape> collisionShape;
    QVariantAnimation flight;
    ViewPose overview, from, to;
    std::vector<unsigned char> mask;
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
        for (int i=0; i<int(faces.size()); ++i) patch.push_back(i);
        // Named working faces can span a curved rail or a complete roller.
        // Use the same membership on hover that the dialog uses on click.
        int named = int(faces.size());
        for (const auto& body : model.generalizedNodes()) {
            if (!faceIds.contains(body.id)) continue;
            const auto& lookup = faceIds.at(body.id);
            const auto groups = gt::model::contactSurfaceGroups(body);
            for (int j=0; j<int(groups.size()); ++j)
                if (groups[j]>=0 && lookup[j]>=0 && lookup[groups[j]]>=0)
                    patch[lookup[j]]=lookup[groups[j]];
            QString hash;
            for (const auto& part : body.meshParts) {
                if (!part.toObject().contains("contactFaces")) continue;
                if (hash.isEmpty()) hash=gt::model::faceGeometryKey(body);
                if (part.toObject()["referenceMesh"]!=hash) continue;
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
        overview = {origin,camera,extent,{}};
        flight.setStartValue(0.);
        flight.setEndValue(1.);
        flight.setDuration(360);
        flight.setEasingCurve(QEasingCurve::InOutCubic);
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

    int faceId(int body, int triangle) const {
        const auto it = faceIds.find(body);
        return it == faceIds.end() || triangle < 0 || triangle >= int(it->second.size())
            ? -1 : it->second[triangle];
    }

    // A stored surface need not carry pick IDs. Locate the corresponding
    // actual mesh by point-to-triangle distance, also on long facets.
    int nearestFace(int body, Vec point) const {
        const auto it = faceIds.find(body);
        if (it == faceIds.end()) return -1;
        int best = -1;
        float distance = std::numeric_limits<float>::max();
        for (int id : it->second) {
            if (id < 0) continue;
            const auto& f = faces[id];
            const auto &a = vertices[f.vertex[0]], &b = vertices[f.vertex[1]], &c = vertices[f.vertex[2]];
            const float h = Vec::dotProduct(point-a,f.normal);
            if (h*h > distance) continue;
            const auto side = [&](Vec u,Vec v) {
                return Vec::dotProduct(Vec::crossProduct(v-u,point-u),f.normal);
            };
            const float x = side(a,b), y = side(b,c), z = side(c,a);
            float d = h*h;
            if (std::min({x,y,z}) < 0 && std::max({x,y,z}) > 0)
                d = std::min({(point-closestOnLine(a,b,point)).lengthSquared(),
                              (point-closestOnLine(b,c,point)).lengthSquared(),
                              (point-closestOnLine(c,a,point)).lengthSquared()});
            if (d < distance) { best = id; distance = d; }
        }
        return best;
    }

    Focus identify(const QJsonObject& row) const {
        Focus result;
        const auto pick = row.value("pick").toObject(), pair = row.value("facePair").toObject();
        const auto surface = row.value("surfacePair").toObject();
        const auto master = surface.value("master").toObject(), slave = surface.value("slave").toObject();
        const int masterId = row.value("masterBody").toInt(), slaveId = row.value("slaveBody").toInt();
        std::array<int,3> axes{};
        bool section = false;
        if (master["kind"]=="extrusion" && slave["kind"]=="cylinder") {
            try {
                axes = gt::analysis::mechanismAxes(master.value("plane"));
                section = std::abs(slave["axis"].toArray().at(axes[2]).toDouble()) >= .99999;
            } catch (const std::invalid_argument&) { /* use the stored triangles */ }
        }
        auto vec = [](const QJsonArray& a) {
            return Vec(float(a.at(0).toDouble()),float(a.at(1).toDouble()),float(a.at(2).toDouble()));
        };
        for (int i : {0,1}) {
            const int body = i ? slaveId : masterId;
            const auto key = i ? "slave" : "master";
            int& seed = result.seeds[i];
            seed = faceId(body,pick.value(i ? "second" : "first").toInt(-1));
            if (seed < 0) seed = faceId(body,pick.value(key).toInt(-1));
            const auto corners = surface.isEmpty() ? pair.value(key).toArray()
                : surface.value(key).toObject().value("triangles").toArray();
            if (seed < 0 && corners.size() >= 3)
                seed = nearestFace(body,(vec(corners[0].toArray())+vec(corners[1].toArray())+
                                         vec(corners[2].toArray()))/3.f);
            if (seed >= 0 || section) continue;
            // Analytic imports need not carry triangles. Sample the working
            // surface, avoiding end caps and internal parts of a rigid body.
            const auto face = surface.value(key).toObject();
            const auto center = face["center"].toArray(), range = face["range"].toArray();
            const float r = float(face["radius"].toDouble());
            if (face["kind"]=="sphere" && center.size()==3 && r>0)
                seed = nearestFace(body,vec(center)+Vec(r,0,0));
            if (range.size()!=2) continue;
            const float mid = float(.5*(range.at(0).toDouble()+range.at(1).toDouble()));
            if (face["kind"]=="cylinder" && center.size()==3 && r>0) {
                const Vec axis = vec(face["axis"].toArray()).normalized();
                if (axis.isNull()) continue;
                const Vec c = vec(center);
                const Vec side = Vec::normal(axis, std::abs(axis.x())<.9f ? Vec(1,0,0) : Vec(0,1,0));
                seed = nearestFace(body,c+axis*(mid-Vec::dotProduct(c,axis))+side*r);
            } else if (face["kind"]=="extrusion") {
                const auto path = face["points"].toArray();
                if (path.size()<2) continue;
                const auto a = path.at(path.size()/2-1).toArray(), b = path.at(path.size()/2).toArray();
                if (a.size()!=2 || b.size()!=2) continue;
                try {
                    const auto [u,v,w] = gt::analysis::mechanismAxes(face.value("plane"));
                    Vec p;
                    p[u] = float(.5*(a.at(0).toDouble()+b.at(0).toDouble()));
                    p[v] = float(.5*(a.at(1).toDouble()+b.at(1).toDouble()));
                    p[w] = mid;
                    seed = nearestFace(body,p);
                } catch (const std::invalid_argument&) { continue; }
            }
        }
        const auto seed = result.seeds[0] >= 0 ? result.seeds[0] : result.seeds[1];
        result.rotation = seed < 0 ? camera : faceOrientation(camera,faces[seed].normal);
        // Show the common cross section of a finite extrusion and cylinder.
        if (!section) return result;
        const auto centre = slave.value("center").toArray();
        if (centre.size()!=3) return result;
        result.centre = vec(centre);
        result.radius = float(slave.value("radius").toDouble());
        if (!(result.radius > 0.) || !std::isfinite(result.radius)) return result;
        const auto [u,v,w] = axes;
        for (const auto& raw : master.value("points").toArray()) {
            const auto xy = raw.toArray();
            if (xy.size()!=2 || !xy[0].isDouble() || !xy[1].isDouble()) continue;
            Vec p = result.centre;
            p[u] = float(xy[0].toDouble());
            p[v] = float(xy[1].toDouble());
            result.track.push_back(p);
        }
        if (result.track.size() < 2) { result.track.clear(); return result; }
        result.foot = result.track.front();
        for (size_t j=1; j<result.track.size(); ++j) {
            const Vec p = closestOnLine(result.track[j-1],result.track[j],result.centre);
            if ((p-result.centre).lengthSquared() < (result.foot-result.centre).lengthSquared()) result.foot = p;
        }
        for (int j=0; j<=80; ++j) {
            Vec p = result.centre;
            const double t = 6.283185307179586*j/80;
            p[u] += result.radius*float(std::cos(t));
            p[v] += result.radius*float(std::sin(t));
            result.rim.push_back(p);
        }
        if (result.seeds[0] < 0) result.seeds[0] = nearestFace(masterId,result.foot);
        if (result.seeds[1] < 0) result.seeds[1] = nearestFace(slaveId,
            result.centre + (result.foot-result.centre).normalized()*result.radius);
        const auto plane = master.value("plane").toString("XY").toUpper();
        const auto base = orientation(plane);
        Vec offset;
        offset[w] = result.centre[w]-overview.origin[w];
        const bool back = base.rotatedVector(offset).z() < -result.radius*.5f;
        result.rotation = QQuaternion::fromEulerAngles(9.f,back ? 164.f : -16.f,0)*base;
        return result;
    }

    void showFocus(Focus region, QSize size) {
        focus = std::move(region);
        focusing = true;
        visible.clear();
        Vec lo, hi;
        bool started = false;
        auto include = [&](Vec p) {
            const Vec q = focus.rotation.rotatedVector(p);
            if (!started) { lo = hi = q; started = true; }
            for (int j : {0,1,2}) { lo[j]=std::min(lo[j],q[j]); hi[j]=std::max(hi[j],q[j]); }
        };
        for (int id=0; id<int(faces.size()); ++id) {
            auto& f = faces[id];
            visible.push_back(id);
            f.selected = 0;
            for (int i : {0,1})
                if (focus.seeds[i] >= 0 && patch[id] == patch[focus.seeds[i]]) f.selected |= 1<<i;
            if (f.selected && focus.track.empty()) for (int v : f.vertex) include(vertices[v]);
        }
        for (Vec p : focus.track) include(p);
        for (Vec p : focus.rim) include(p);
        if (!started) { focusing = false; to = overview; return; }
        const int width = std::max(1,size.width()), height = std::max(1,size.height());
        const auto span = hi-lo;
        const double fitted = std::max(double(span.x())/width,double(span.y())/height)*std::min(width,height);
        to = {focus.rotation.conjugated().rotatedVector((lo+hi)*.5f), focus.rotation,
              std::max(overview.span/300.,1.32*fitted), {}};
    }

    void advance(double t) {
        const float f = float(t);
        camera = QQuaternion::slerp(from.orientation,to.orientation,f);
        origin = from.origin*(1-f)+to.origin*f;
        pan = from.pan*(1-t) + to.pan*t;
        zoom = 1.;
        extent = std::exp(std::lerp(std::log(from.span),std::log(to.span),t));
        // Two small, distant parts stay in context during the transfer.
        extent += 4*t*(1-t)*std::max(0.,(to.origin-from.origin).length()*.8-std::max(from.span,to.span));
        geometryDirty = true;
    }

    void moveToTarget(bool animate) {
        flight.stop();
        from = {origin,camera,extent/zoom,pan};
        hover = -1;
        if (animate) { advance(0.); flight.start(); }
        else advance(1.);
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
                if (focusing && faces[id].selected) mask[k] |= static_cast<unsigned char>(faces[id].selected);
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
        if (flight.state() == QAbstractAnimation::Running) dpr = 1.;
        else if (!dragging && size.width() * double(size.height()) < 650000.) dpr = std::max(2., dpr);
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
            if (focusing) mask.assign(ids.size(), 0);
            depth.assign(ids.size(), -std::numeric_limits<float>::infinity());
            for (int id : visible) rasterize(id);
            geometryDirty = false;
            colorsDirty = true;
        }
        if (!colorsDirty) return;
        const Vec light = camera.conjugated().rotatedVector(Vec(-.35f, .55f, .76f));
        for (int id : visible) {
            const auto& f = faces[id];
            const bool bodies = collisionBody>=0;
            const bool underCursor = bodies ? (f.body>0 && f.body==hover) : patch[id]==hover;
            const bool current = bodies && f.body==collisionBody;
            QRgb base = (f.selected & 1) ? qRgb(19,221,202) :
                              (f.selected & 2) ? qRgb(255,144,46) :
                              underCursor ? qRgb(255,221,107) : f.color;
            if (bodies && f.body>0) {
                base = enabledBodies.contains(f.body) ? qRgb(37,188,172) : qRgb(109,128,151);
                if (underCursor) base = blend(base,qRgb(184,225,255),100);
            }
            const float luminance = std::max(0.f, Vec::dotProduct(f.normal, light));
            colors[id] = shade(base, (underCursor ? 1.f : (current || f.selected) ? .83f : .61f) + .48f * luminance);
            if (bodies && !current && !underCursor && !enabledBodies.contains(f.body))
                colors[id] = blend(colors[id],qRgb(24,34,46),90);
            if (focusing && !underCursor && !f.selected) colors[id] = blend(colors[id],qRgb(24,34,46),108);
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
                if (focusing && mask[i]) {
                    const bool border = (x && mask[i]!=mask[i-1]) || (y && mask[i]!=mask[i-w]) ||
                                        (x+1<w && mask[i]!=mask[i+1]) || (y+1<h && mask[i]!=mask[i+w]);
                    const bool orange = mask[i]==2 || (mask[i]==3 && (border || (x+y)%int(12*ratio)<3*ratio));
                    const auto tint = orange ? qRgb(255,151,54) : qRgb(19,221,202);
                    if (border) row[x] = shade(tint,1.18f);
                    else if (id<0 || !faces[id].selected || mask[i]==3) row[x] = blend(row[x],tint,175);
                }
            }
        }
        colorsDirty = false;
    }

    QPointF project(Vec p) const {
        const Vec q = camera.rotatedVector(p-origin);
        const auto c = QPointF(image.width(),image.height())/(2*ratio)+pan;
        return c + QPointF(q.x(),-q.y())*(.93*std::min(image.width(),image.height())*zoom/(extent*ratio));
    }

    void drawCollision(QPainter& painter) const {
        if (!collisionShape) return;
        const auto& shape=*collisionShape;
        QPainterPath fill, outline, front, back;
        fill.setFillRule(Qt::WindingFill);
        if (shape.sphereRadius>0.) {
            const auto c=displayPoint(shape.sphereCenter);
            const double radius=shape.sphereRadius*.93*std::min(image.width(),image.height())*zoom/(extent*ratio);
            outline.addEllipse(project(c),radius,radius);
            fill=outline;
            // Great circles keep the size and orientation legible from any view.
            for (int axis=0;axis<3;++axis) {
                QPointF previous;
                for (int i=0;i<=72;++i) {
                    const double angle=i*6.283185307179586/72;
                    Vec offset;
                    offset[axis]=float(shape.sphereRadius*std::cos(angle));
                    offset[(axis+1)%3]=float(shape.sphereRadius*std::sin(angle));
                    const auto pt=project(c+offset);
                    if (i) {
                        auto& lines=camera.rotatedVector(offset).z()>=0 ? front : back;
                        lines.moveTo(previous);
                        lines.lineTo(pt);
                    }
                    previous=pt;
                }
            }
        } else {
            // Use the merged hull edges from the solver, without CAD triangulation seams.
            std::vector<QPointF> points;
            points.reserve(shape.vertices.size());
            for (const auto& v:shape.vertices) points.push_back(project(displayPoint(v)));
            std::vector<bool> facing;
            facing.reserve(shape.faces.size());
            for (const auto& face:shape.faces) {
                facing.push_back(camera.rotatedVector(displayPoint(face.normal)).z()>0);
                if (!facing.back() || face.vertices.empty()) continue;
                fill.moveTo(points[face.vertices.front()]);
                for (size_t i=1;i<face.vertices.size();++i) fill.lineTo(points[face.vertices[i]]);
                fill.closeSubpath();
            }
            for (const auto& e:shape.edges) {
                const bool silhouette=facing[e.faceA]!=facing[e.faceB];
                if (!silhouette && shape.faces[e.faceA].normal.dot(shape.faces[e.faceB].normal)>.99) continue;
                auto& lines=silhouette ? outline : facing[e.faceA] ? front : back;
                lines.moveTo(points[e.a]);
                lines.lineTo(points[e.b]);
            }
        }
        painter.save();
        painter.setRenderHint(QPainter::Antialiasing);
        painter.fillPath(fill,QColor(255,182,65,26));
        painter.strokePath(back,QPen(QColor(255,196,102,126),1.,Qt::DashLine));
        painter.strokePath(front,QPen(QColor(255,201,115,208),1.35));
        painter.strokePath(outline,QPen(QColor(27,25,24,170),3.8,Qt::SolidLine,Qt::RoundCap));
        painter.strokePath(outline,QPen(QColor("#ffb64d"),2.,Qt::SolidLine,Qt::RoundCap));
        painter.restore();
    }

    void drawFocus(QPainter& p) const {
        if (!focusing || focus.track.empty()) return;
        p.save();
        p.setRenderHint(QPainter::Antialiasing);
        const QColor teal("#19ebd0"), amber("#ff9d39"), outline(9,21,32,210);
        auto curve = [&](const std::vector<Vec>& points, QColor color, bool closed) {
            QPainterPath path(project(points.front()));
            for (size_t j=1; j<points.size(); ++j) path.lineTo(project(points[j]));
            if (closed) { path.closeSubpath(); p.fillPath(path,QColor(255,147,41,88)); }
            p.strokePath(path,QPen(outline,6.,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
            p.strokePath(path,QPen(color,3.2,Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
        };
        if ((focus.centre-focus.foot).length()>focus.radius*2.5f) {
            p.setPen(QPen(QColor(204,223,238,145),1.2,Qt::DashLine));
            p.drawLine(project(focus.foot),project(focus.centre));
        }
        curve(focus.track,teal,false);
        curve(focus.rim,amber,true);
        p.setPen(QPen(outline,1.5));
        p.setBrush(amber);
        p.drawEllipse(project(focus.centre),3.3,3.3);
        p.restore();
    }

    int hit(QPointF p) const {
        const int x = int(std::floor(p.x()*ratio)), y = int(std::floor(p.y()*ratio));
        if (x < 0 || y < 0 || x >= image.width() || y >= image.height()) return -1;
        const int k = y*image.width()+x;
        const int hit=ids[k];
        if (focusing && mask[k] && (hit < 0 || !faces[hit].selected))
            return focus.seeds[mask[k]==2 ? 1 : 0];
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
    connect(&scene_->flight,&QVariantAnimation::valueChanged,this,[this](const QVariant& value) {
        scene_->advance(value.toDouble());
        update();
    });
    connect(&scene_->flight,&QVariantAnimation::finished,this,[this] { update(); });
}

ContactFaceView::~ContactFaceView() = default;

void ContactFaceView::setCollisionShape(int bodyId,std::shared_ptr<const gt::analysis::RigidContactShape> shape) {
    auto& s=*scene_;
    s.collisionBody=bodyId;
    s.collisionShape=std::move(shape);
    s.colorsDirty=true;
    update();
}

void ContactFaceView::setCollisionBodies(const QSet<int>& enabled) {
    auto& s=*scene_;
    s.enabledBodies=enabled;
    s.colorsDirty=true;
    update();
}

void ContactFaceView::frameCollisionBody(bool isolate,bool animate) {
    auto& s=*scene_;
    const auto found=s.faceIds.find(s.collisionBody);
    if (found==s.faceIds.end()) return;
    s.visible.clear();
    Vec lo,hi;
    bool started=false;
    auto include=[&](Vec p) {
        if (!started) { lo=hi=p; started=true; }
        for (int j:{0,1,2}) { lo[j]=std::min(lo[j],p[j]); hi[j]=std::max(hi[j],p[j]); }
    };
    for (int id=0;id<int(s.faces.size());++id) {
        const auto& face=s.faces[id];
        if (!isolate || face.body==s.collisionBody) s.visible.push_back(id);
        if (face.body==s.collisionBody)
            for (int v:face.vertex) include(s.camera.rotatedVector(s.vertices[v]));
    }
    if (s.collisionShape) {
        const auto& shape=*s.collisionShape;
        if (shape.sphereRadius>0.) {
            const auto c=s.camera.rotatedVector(displayPoint(shape.sphereCenter));
            const float r=float(shape.sphereRadius);
            include(c-Vec(r,r,r));
            include(c+Vec(r,r,r));
        } else for (const auto& v:shape.vertices) include(s.camera.rotatedVector(displayPoint(v)));
    }
    if (!started) return resetOverview(false);
    const auto span=hi-lo;
    const int w=std::max(width(),1),h=std::max(height(),1);
    const double fit=std::max(double(span.x())/w,double(span.y())/h)*std::min(w,h);
    s.to={s.camera.conjugated().rotatedVector((lo+hi)*.5f),s.camera,std::max(1.e-10,fit*1.24),{}};
    s.moveToTarget(animate && isVisible());
    update();
}

void ContactFaceView::focusContact(const QJsonObject& row, bool animate) {
    if (row.isEmpty()) return resetOverview(animate);
    auto& s = *scene_;
    s.showFocus(s.identify(row),size());
    s.moveToTarget(animate && isVisible());
    update();
}

void ContactFaceView::focusFace(int body, int triangle, bool animate) {
    auto& s = *scene_;
    const int id = s.faceId(body,triangle);
    if (id < 0) return;
    Focus focus;
    focus.seeds[0] = id;
    focus.rotation = faceOrientation(s.camera,s.faces[id].normal);
    s.showFocus(std::move(focus),size());
    s.moveToTarget(animate && isVisible());
    update();
}

void ContactFaceView::resetOverview(bool animate) {
    auto& s = *scene_;
    s.focus = {};
    s.focusing = false;
    s.visible.clear();
    for (int i=0; i<int(s.faces.size()); ++i) {
        s.faces[i].selected = 0;
        s.visible.push_back(i);
    }
    s.to = s.overview;
    s.moveToTarget(animate && isVisible());
    update();
}

bool ContactFaceView::contactContains(const QJsonObject& row, int body, int triangle) const {
    const auto& s = *scene_;
    const int id = s.faceId(body,triangle);
    const int slot = row.value("masterBody").toInt()==body ? 0 : row.value("slaveBody").toInt()==body ? 1 : -1;
    if (id < 0 || slot < 0) return false;
    const auto pick = row.value("pick").toObject();
    if (pick.value(slot?"slave":"master").toInt(-1)==triangle) return true;
    const auto focus = s.identify(row);
    const int seed = focus.seeds[slot];
    if (seed >= 0 && s.patch[id] == s.patch[seed]) return true;
    if (slot==1 && !focus.track.empty()) {
        // End caps are often the only exposed part of a picked roller.
        const auto& v = s.faces[id].vertex;
        const auto p = (s.vertices[v[0]] + s.vertices[v[1]] + s.vertices[v[2]])/3.f;
        return (p-focus.centre).length() < focus.radius*1.5f;
    }
    return false;
}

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
    if (s.focusing) s.geometryDirty = true;
    s.colorsDirty = true;
    update();
}

void ContactFaceView::isolateSelected() {
    auto& s=*scene_;
    // Imported contacts can lack a corresponding display mesh. In that
    // case keep the overview or the analytical section instead of fitting
    // an empty selection.
    if (std::none_of(s.faces.begin(),s.faces.end(),[](const Face& f){ return f.selected; })) return;
    s.visible.clear();
    for (int i=0; i<int(s.faces.size()); ++i) if (s.faces[i].selected) s.visible.push_back(i);
    if (s.focusing) {
        // focusContact already framed the selected patches. Preserve the
        // target orientation and any camera flight still in progress.
        s.hover = -1;
        s.geometryDirty = true;
    } else {
        s.flight.stop();
        s.fit();
    }
    update();
}

void ContactFaceView::setFilter(int bodyId, int firstVertex, int count) {
    scene_->flight.stop();
    scene_->filter(bodyId, firstVertex, count);
    update();
}

void ContactFaceView::setPlane(const QString& plane) {
    scene_->flight.stop();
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
    s.drawFocus(painter);
    s.drawCollision(painter);
    drawAxes(painter, s.camera, height());
}

void ContactFaceView::mousePressEvent(QMouseEvent* event) {
    auto& s = *scene_;
    if (s.button != Qt::NoButton) return;
    s.flight.stop();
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
        const int id = hit < 0 ? -1 : s.collisionBody>=0 ? s.faces[hit].body : s.patch[hit];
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
    if (onOverviewRequested) {
        onOverviewRequested();
        return;
    }
    if (scene_->focusing) resetOverview();
    else setPlane({});
}

void ContactFaceView::leaveEvent(QEvent*) {
    scene_->hover = -1;
    scene_->colorsDirty = true;
    update();
}

void ContactFaceView::wheelEvent(QWheelEvent* event) {
    auto& s = *scene_;
    s.flight.stop();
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
