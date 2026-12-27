// tests/run_solid_modeling_integration_tests.py --source tests/ContactFaceGeometryTests.cpp
// Optionally set CGCS_CONTACT_GUIDE to an existing two-part Z guide project.
#include "model/ContactFaceGeometry.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::model;
using V = QVector3D;
void check(bool yes, const char* message) {
    if (!yes) throw std::runtime_error(message);
}
void primitives() {
    GuiModel m;
    const int rail = m.addCuboidNode("Rail", {.25f,0.f,0.f}, .4,.1,.08);
    const int wheel = m.addCylinderNode("Roller", {.25f,.08f,-.02f}, .03,.04,32);
    const auto& box = *m.findGeneralizedNode(rail);
    const auto mesh = contactMesh(box);
    check(mesh["vertices"].toArray().size() == 8 && mesh["triangles"].toArray().size() == 12,
          "box mesh indices");
    auto face = contactFace(box, 8, "xy");
    auto path = face["points"].toArray();
    check(face["triangles"].toArray().size() == 2 && face["kind"] == "plane" &&
          face["side"] == 1 && face["normal"].toArray()[1].toDouble() > .999,
          "outward normal of cuboid");
    check(path.size() == 2 && std::abs(path.first().toArray()[0].toDouble()-.05)<1.e-7 &&
          std::abs(path.last().toArray()[0].toDouble()-.45)<1.e-7, "initial world section");
    check(contactFace(box,8,"YX")["side"] == -1, "axis permutation");
    check(contactFace(box,0,"XY")["points"].toArray().isEmpty(), "cap is not a rail");
    const auto top = contactPlanarFace(box,2);
    check(top["triangles"] == contactPlanarFace(box,3)["triangles"] &&
          top["reversed"].toBool() && top["normal"].toArray()[2].toDouble()>.999,
          "canonical planar patch, outward normal");
    const auto& body = *m.findGeneralizedNode(wheel);
    check(contactPlanarFace(body,12)["triangles"].toArray().size()==32 &&
          contactPlanarFace(body,64)["triangles"].toArray().size()==2,
          "planar mode picks cap or facet without fitting a circle");
    for (int i : {0,32,64,127}) {
        const auto band = contactFace(body,i,"XY");
        const auto center = band["center"].toArray();
        check(band["kind"] == "cylinder" && center.size() == 3 &&
              band["triangles"].toArray().size() == 64, "cap and rim select one wheel");
        check(std::abs(center[0].toDouble()-.25)<1.e-7 &&
              std::abs(center[1].toDouble()-.08)<1.e-7 &&
              std::abs(center[2].toDouble())<1.e-7 &&
              std::abs(band["radius"].toDouble()-.03)<1.e-7, "radius and axle center");
    }
    check(!contactFace(body,64,"ZY").contains("radius"), "wrong plane refused");
    QString error;
    check(contactFace(body,-1,"XY",&error).isEmpty() && !error.isEmpty(), "bad triangle");
    check(contactFace(body,0,"XX",&error).isEmpty() && !error.isEmpty(), "bad plane");
    auto broken = box;
    broken.meshFaces[0][1] = 100;
    check(contactMesh(broken).isEmpty() && contactFace(broken,0,"ZX").isEmpty(), "bad buffer");
}

void extrusions() {
    // STL-style split vertices. Vary all six ordered sections and retain
    // every sampled knot, without a copy at each tessellation diagonal.
    for (const QString& plane : {"XY","YX","YZ","ZY","XZ","ZX"}) {
        const int u = int(QString("XYZ").indexOf(plane[0])), v = int(QString("XYZ").indexOf(plane[1]));
        GeneralizedNode b;
        auto p = [&](int i, int k) {
            V q;
            q[u] = .001f*i;
            q[v] = .025f + .008f*std::sin(.008f*i);
            q[3-u-v] = .004f*k;
            return q;
        };
        for (int i=0; i<1000; ++i) {
            int j = int(b.meshVertices.size());
            b.meshVertices.insert(b.meshVertices.end(),{p(i,0),p(i,1),p(i+1,1),p(i,0),p(i+1,1),p(i+1,0)});
            b.meshFaces.push_back({j,j+1,j+2});
            b.meshFaces.push_back({j+3,j+4,j+5});
        }
        auto patch = contactFace(b,913,plane);
        const auto points = patch["points"].toArray();
        check(patch["kind"]=="extrusion" && points.size() == 1001, "1001-point STL section");
        for (int i=0; i<=1000; ++i) {
            const auto xy = points[i].toArray();
            check(std::abs(xy[0].toDouble()-p(i,0)[u]) < 1.e-8 &&
                  std::abs(xy[1].toDouble()-p(i,0)[v]) < 1.e-8, "ordered section");
        }
        b.meshFaceGroups.resize(2000);
        std::fill(b.meshFaceGroups.begin()+1000,b.meshFaceGroups.end(),1);
        check(contactFace(b,913,plane)["points"].toArray().size()==501, "respect B-rep seam");
    }
}

void project(const QString& file) {
    GuiModel m;
    QString error;
    if (!gt::io::ProjectFileService::loadGuiModel(file,m,&error)) throw std::runtime_error(error.toStdString());
    int wheels=0, guides=0;
    for (const auto& body : m.generalizedNodes()) for (auto raw : body.meshParts) {
        const auto part = raw.toObject();
        const auto name = part["key"].toString();
        const int start = part["first"].toInt(), end = start+part["count"].toInt();
        const bool wheel = name=="rollerL" || name=="rollerR";
        if (!wheel && name!="plateTop" && name!="plateBottom") continue;
        for (int side : {-1,1}) {
            int cap=-1,wall=-1;
            for (int i=0; i<int(body.meshFaces.size()); ++i) {
                const auto& f = body.meshFaces[i];
                if (f[0]<start || f[0]>=end) continue;
                const auto p=body.meshVertices[f[0]], q=body.meshVertices[f[1]], r=body.meshVertices[f[2]];
                const auto mid = (p+q+r)/3.f;
                auto n=V::crossProduct(q-p,r-p);
                if (n.lengthSquared() < 1.e-24f) continue;
                n /= n.length();
                if (wheel) {
                    if (mid.x()*side<0) continue;
                    if (std::abs(n.x())>.99 && cap<0) cap=i;
                    if (std::abs(n.x())<1.e-4 && wall<0) wall=i;
                } else if (std::abs(mid.z()-side*.069)<.01 && mid.y()>.059 &&
                           n.y()>.9 && std::abs(n.x())<1.e-5 && wall<0) wall=i;
            }
            if (wheel) {
                for (int i : {cap,wall}) {
                    const auto face = contactFace(body,i,"ZY");
                    const auto c = face["center"].toArray();
                    std::cout << name.toStdString() << " side " << side << " seed " << i << " "
                              << face["kind"].toString().toStdString() << " radius "
                              << face["radius"].toDouble() << " group "
                              << face["triangles"].toArray().size() << std::endl;
                    check(c.size() == 3 && std::abs(face["radius"].toDouble()-.0065)<5.e-7,
                          "fitted turned wheel radius");
                    check(c[0].toDouble()*side>.015 && std::abs(c[0].toDouble())<.021, "correct axial wheel");
                }
                ++wheels;
            } else {
                const auto face = contactFace(body,wall,"ZY");
                const auto points = face["points"].toArray();
                check(face["kind"]=="extrusion" && points.size()>10 && face["side"]==1,
                      "connected contact edge on profiled plate");
                check(points.last().toArray()[0].toDouble()-points.first().toArray()[0].toDouble()>.1,
                      "working profile span");
                std::cout << name.toStdString() << " side " << side << ": " << points.size()
                          << " sampled points" << std::endl;
                ++guides;
            }
        }
    }
    check(wheels==4 && guides==4, "all guide faces and rolling bands");
}
} // namespace

int main(int argc, char* argv[]) {
    QCoreApplication app(argc,argv);
    try {
        primitives();
        extrusions();
        const auto path = qEnvironmentVariable("CGCS_CONTACT_GUIDE");
        if (!path.isEmpty()) project(path);
        std::cout << "contact face geometry passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
