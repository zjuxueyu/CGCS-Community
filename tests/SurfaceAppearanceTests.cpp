#include "rendering/SurfaceAppearance.h"
#include <iostream>
#include <stdexcept>

using namespace gt::rendering;
namespace {
int checks = 0;
void check(bool condition, const char* message) {
    ++checks; if (!condition) throw std::runtime_error(message);
}
QVector3D face(const SurfaceTriangle& t) {
    return QVector3D::crossProduct(t.points[1]-t.points[0], t.points[2]-t.points[0]).normalized();
}
bool close(const QVector3D& a, const QVector3D& b) { return (a-b).length() < 1e-5f; }
}
int main() {
    try {
        SurfaceTriangle a{{1,2,3}, {QVector3D(0,0,0),QVector3D(1,0,0),QVector3D(0,1,0)},1};
        SurfaceTriangle b{{2,4,3}, {QVector3D(1,0,0),QVector3D(1,1,.2f),QVector3D(0,1,0)},1};
        auto n = smoothSurfaceNormals({a,b}, {});
        check(close(n[0][1],n[1][0]) && close(n[0][2],n[1][2]), "shared edge should be smooth");
        check(!close(n[0][1],face(a)), "interior shading should change");
        check(close(n[0][0],face(a)) && close(n[1][1],face(b)), "unshared corners stay local");
        n = smoothSurfaceNormals({a,b}, {surfaceEdgeKey(2,3)});
        check(close(n[0][1],face(a)) && close(n[1][0],face(b)), "cable boundary must stay sharp");
        b.material=2; n = smoothSurfaceNormals({a,b}, {});
        check(close(n[0][1],face(a)) && close(n[1][0],face(b)), "different material boundary");
        b.material=1;
        std::swap(b.nodes[0],b.nodes[2]); std::swap(b.points[0],b.points[2]);
        n = smoothSurfaceNormals({a,b}, {});
        check(close(n[0][1],-n[1][2]), "mixed triangle winding must not cancel normals");
        SurfaceTriangle sharp{{2,1,5}, {QVector3D(1,0,0),QVector3D(0,0,0),QVector3D(0,0,1)},1};
        n=smoothSurfaceNormals({a,sharp},{});
        check(close(n[0][0],face(a)) && close(n[1][1],face(sharp)), "90 degree fold must remain");
        SurfaceTriangle pointOnly{{1,6,7},{QVector3D(0,0,0),QVector3D(-1,0,0),QVector3D(0,-1,.2f)},1};
        n=smoothSurfaceNormals({a,pointOnly},{});
        check(close(n[0][0],face(a)), "single shared node must not connect surfaces");
        SurfaceTriangle third=b; third.nodes[1]=8; third.points[1]=QVector3D(1,1,.4f);
        n=smoothSurfaceNormals({a,b,third},{});
        check(close(n[0][1],face(a)), "non-manifold edge must not blend");
        SurfaceTriangle degenerate{{10,11,12},{QVector3D(),QVector3D(),QVector3D()},1};
        n=smoothSurfaceNormals({degenerate},{});
        check(std::isfinite(n[0][0].z()) && n[0][0].lengthSquared()>0, "degenerate normal fallback");
        // Millimetre triangles: the cross product is below QVector3D::normalized()'s 1e-5 cut-off.
        SurfaceTriangle tiny{{20,21,22},{QVector3D(0,0,0),QVector3D(1e-3f,0,0),QVector3D(0,1e-3f,0)},1};
        n=smoothSurfaceNormals({tiny},{});
        check(close(n[0][0],QVector3D(0,0,1)) && close(n[0][2],QVector3D(0,0,1)), "tiny triangle keeps a unit normal");

        // Element order and endpoint order deliberately differ from cable order.
        std::vector<CableSurfaceSegment> cable={
            {3,2,{2,0,0},{.75f,0,0},1,1},
            {1,2,{0,0,0},{.75f,0,0},1,1},
            {3,4,{2,0,0},{3,0,.1f},1,1}};
        auto frames=continuousCableFrames(cable);
        check(frames[1].forward && !frames[0].forward && frames[2].forward, "chain traversal orientation");
        check(std::abs(frames[1].phase)<1e-10 && std::abs(frames[0].phase-.75)<1e-10
              && std::abs(frames[2].phase)<1e-10, "accumulated phase across reversed segments");
        for(size_t i=0;i<cable.size();++i) {
            check(std::abs(QVector3D::dotProduct(frames[i].localY,(cable[i].b-cable[i].a).normalized()))<1e-5,
                  "transported frame must be perpendicular");
            check(std::abs(frames[i].localY.length()-1)<1e-5, "unit frame");
        }
        cable[0].section=2; frames=continuousCableFrames(cable);
        for(const auto& f:frames) check(std::abs(f.phase)<1e-10,"section changes break chains");
        cable[0].section=1;
        cable.push_back({2,5,{.75f,0,0},{.75f,1,0},1,1});
        frames=continuousCableFrames(cable);
        check(std::abs(frames[1].phase)<1e-10 && std::abs(frames[3].phase)<1e-10, "branches restart independently");
        cable={{1,2,{0,0,0},{1,0,0},1,1},{2,3,{1,0,0},{1,1,0},1,1}};
        frames=continuousCableFrames(cable);
        check(std::abs(frames[0].phase)<1e-10 && std::abs(frames[1].phase)<1e-10,"sharp anchor breaks chain");
        check(smoothSurfaceNormals({},{}).empty() && continuousCableFrames({}).empty(),"empty geometry");

        // Strand construction follows the diameter: 1x7 up to 18 mm, then one more layer per 12 mm.
        check(strandLayForDiameter(0.0152).outerWires==6 && strandLayForDiameter(0.028).outerWires==12
              && strandLayForDiameter(0.040).outerWires==18 && strandLayForDiameter(0.052).outerWires==24
              && strandLayForDiameter(0.30).outerWires==36, "outer wire count by diameter");
        check(std::abs(strandLayForDiameter(0.015).layLength-0.21)<1e-12
              && std::abs(strandLayForDiameter(0.040).layLength-0.40)<1e-12
              && strandLayForDiameter(0.0).outerWires==12 && strandLayForDiameter(0.0).layLength>0, "lay length");

        // Pieces of one cable are cut on the bisector plane of the joint; free ends stay square.
        cable={{1,2,{0,0,0},{1,0,0},1,1},{3,2,{2,0,1},{1,0,0},1,1},{3,4,{2,0,1},{3,0,1},1,1}};
        frames=continuousCableFrames(cable);
        const QVector3D firstJoint=(QVector3D(1,0,0)+QVector3D(1,0,1).normalized()).normalized();
        check(frames[0].startMiter.isNull() && frames[2].endMiter.isNull(), "free ends have no miter");
        check(close(frames[0].endMiter,firstJoint) && close(frames[1].startMiter,firstJoint)
              && close(frames[1].endMiter,frames[2].startMiter) && close(frames[1].endMiter,firstJoint),
              "joint miter is the bisector along the walk, shared by both pieces");
        cable={{1,2,{0,0,0},{1,0,0},1,1},{2,3,{1,0,0},{1,1,0},1,1}};
        frames=continuousCableFrames(cable);
        check(frames[0].endMiter.isNull() && frames[1].startMiter.isNull(), "sharp anchor is not mitered");
        cable.clear();
        for(int k=0;k<8;++k) {
            const float a0=float(k)*0.78539816f, a1=float(k+1)*0.78539816f;
            cable.push_back({k,(k+1)%8,{std::cos(a0),std::sin(a0),0},{std::cos(a1),std::sin(a1),0},1,1});
        }
        frames=continuousCableFrames(cable);
        for(size_t i=0;i<cable.size();++i) {
            const auto& next=frames[(i+1)%cable.size()];
            check(!frames[i].endMiter.isNull() && close(frames[i].endMiter,next.startMiter),
                  "closed loop is mitered at every joint, including the closing one");
        }
        std::cout << "PASS " << checks << " appearance checks\n";
        return 0;
    } catch(const std::exception& ex) { std::cerr << "FAIL " << ex.what() << '\n'; return 1; }
}
