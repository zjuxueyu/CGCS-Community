#include "MembraneMesher.h"
#include <QCoreApplication>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QTemporaryDir>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <unordered_map>

namespace gt::model {
namespace {
using Point = MembraneMesherPoint2;
using Input = MembraneMesherInput;
using Output = MembraneMesherOutput;

// All current callers mesh a planar UV chart. Emit only finite numbers, never
// user-supplied expressions or commands. The GEO is usable in Gmsh on its own.
std::string geoFile(const Input& in) {
    std::ostringstream geo;
    geo.imbue(std::locale::classic());
    const double h = std::max(1.e-6, in.targetSpacing);
    geo << std::setprecision(17)
        << "Mesh.MshFileVersion = 2.2;\nMesh.Binary = 0;\nMesh.SaveAll = 1;\n"
        << "Mesh.ElementOrder = 1;\nMesh.RecombineAll = 0;\nMesh.Smoothing = 10;\n"
        << "Mesh.MeshSizeMin = " << std::max(1.e-6, 0.35*h) << ";\n"
        << "Mesh.MeshSizeMax = " << 1.65*h << ";\n";
    int tag = 0;
    auto point = [&](Point p) {
        geo << "Point(" << ++tag << ") = {" << p.x << ',' << p.y << ",0," << h << "};\n";
    };
    for (auto p : in.boundary) point(p);
    const int n = tag;
    for (auto p : in.interiorHints) point(p);
    for (int i = 1; i <= n; ++i)
        geo << "Line(" << i << ") = {" << i << ',' << i % n + 1 << "};\n";
    geo << "Curve Loop(1) = {1:" << n << "};\nPlane Surface(1) = {1};\n"
        << "Transfinite Curve {1:" << n << "} = 2;\n";
    if (tag > n)
        geo << "Point {" << n+1 << ":" << tag << "} In Surface {1};\n";
    return geo.str();
}

uint64_t edgeKey(int x, int y) {
    return (uint64_t(std::min(x,y)) << 32) | uint32_t(std::max(x,y));
}

// MSH 2.2 ASCII. Match entity tags, not nearest points: two adjacent seam
// anchors can be arbitrarily close in UV. Require the complete seam and all
// embedded points, including after meshing a clockwise or concave polygon.
bool readMesh(const QByteArray &data, const Input &in, Output &out) {
    std::istringstream f(data.toStdString());
    f.imbue(std::locale::classic());
    auto expect = [&](const char *s) { std::string x; return (f >> x) && x == s; };
    if (!expect("$MeshFormat") || !expect("2.2") || !expect("0") || !expect("8")
        || !expect("$EndMeshFormat") || !expect("$Nodes")) return false;
    int count = 0;
    if (!(f >> count) || count < 3 || count > 5000000 || count > data.size()/6) return false;
    std::unordered_map<int,int> indices;
    out.vertices.reserve(count);
    out.boundaryVertexMask.assign(count, false);
    std::vector<bool> used(count, false);
    for (int i = 0; i < count; ++i) {
        int node;
        double x, y, z;
        if (!(f >> node >> x >> y >> z) || !std::isfinite(x) || !std::isfinite(y)
            || z != 0 || node <= 0 || !indices.emplace(node, i).second) return false;
        out.vertices.push_back({x,y});
    }
    int elements;
    if (!expect("$EndNodes") || !expect("$Elements") || !(f >> elements)
        || elements < 1 || elements > 5*count) return false;
    const int n = static_cast<int>(in.boundary.size());
    std::vector<int> points(n + in.interiorHints.size(), -1);
    std::unordered_map<uint64_t,int> incidence;
    for (int e=0; e<elements; ++e) {
        int id, type, tags, entity = -1;
        if (!(f >> id >> type >> tags) || tags < 2 || tags > 32) return false;
        for (int j=0; j<tags; ++j) {
            int x;
            if (!(f >> x)) return false;
            if (j==1) entity=x;
        }
        const int size = type==15 ? 1 : type==1 ? 2 : type==2 ? 3 : 0;
        if (!size) return false;
        std::array<int,3> v{};
        for (int i=0; i<size; ++i) {
            int t;
            if (!(f >> t) || !indices.contains(t)) return false;
            v[i]=indices.at(t);
        }
        if (type==15) {
            if (entity < 1 || entity > int(points.size()) || points[entity-1]!=-1) return false;
            points[entity-1] = v[0];
        } else if (type==2) {
            for (int i=0; i<3; ++i) {
                int a=v[i], b=v[(i+1)%3];
                if (a==b || ++incidence[edgeKey(a,b)] > 2) return false;
                used[a]=true;
            }
            out.triangles.push_back(v);
        }
    }
    if (!expect("$EndElements") || out.triangles.empty() ||
        std::find(used.begin(),used.end(),false)!=used.end()) return false;
    std::fill(used.begin(),used.end(),false);
    for (int i=0; i<int(points.size()); ++i) {
        int v=points[i];
        if (v<0 || used[v]) return false;
        used[v]=true;
        const auto &p=i<n ? in.boundary[i] : in.interiorHints[i-n];
        const auto &q=out.vertices[v];
        if (std::hypot(p.x-q.x,p.y-q.y)>1.e-11*std::max({1.,std::abs(p.x),std::abs(p.y)})) return false;
        out.vertices[v]=p;
    }
    if (std::count_if(incidence.begin(),incidence.end(),[](auto &p){return p.second==1;}) != n) return false;
    for (int i=0; i<n; ++i) {
        int a=points[i], b=points[(i+1)%n];
        if (incidence[edgeKey(a,b)]!=1) return false;
        out.boundaryVertexMask[a]=true;
        out.boundaryEdges.push_back({a,b});
        out.boundaryPointVertexIndices.push_back(a);
    }
    out.mesherName=QStringLiteral("gmsh");
    return true;
}

bool standalone(const Input &in, Output &out, QString &why) {
    const QString path=QDir(QCoreApplication::applicationDirPath()).filePath("tools/gmsh/gmsh.exe");
    if (!QFileInfo(path).isFile()) { why="Gmsh CLI is not installed"; return false; }
    QTemporaryDir dir;
    if (!dir.isValid()) { why="Temporary mesh directory unavailable"; return false; }
    QFile geo(dir.filePath("panel.geo"));
    const auto text=geoFile(in);
    if (!geo.open(QIODevice::WriteOnly) || geo.write(text.data(),text.size())!=qint64(text.size()) || !geo.flush()) {
        why="Could not write panel.geo"; return false;
    }
    geo.close();
    QProcess gmsh;
    gmsh.setWorkingDirectory(dir.path());
    auto env=QProcessEnvironment::systemEnvironment();
    for (const auto &name : {"GMSH_HOME","HOME","USERPROFILE","APPDATA"}) env.insert(name,dir.path());
    gmsh.setProcessEnvironment(env);
    gmsh.setProcessChannelMode(QProcess::MergedChannels);
    gmsh.start(path, {"panel.geo","-2","-format","msh2","-o","panel.msh","-nopopup","-v","2","-nt","1"});
    if (!gmsh.waitForStarted(10000)) { why=gmsh.errorString(); return false; }
    if (!gmsh.waitForFinished(120000)) {
        gmsh.kill(); gmsh.waitForFinished(5000); why="Gmsh CLI timeout"; return false;
    }
    if (gmsh.exitStatus()!=QProcess::NormalExit || gmsh.exitCode()!=0) {
        why="Gmsh CLI failure: "+QString::fromUtf8(gmsh.readAll().left(300)); return false;
    }
    QFile mesh(dir.filePath("panel.msh"));
    if (!mesh.open(QIODevice::ReadOnly) || mesh.size()>256*1024*1024 || !readMesh(mesh.readAll(),in,out)) {
        why="Gmsh mesh or seam validation failed"; return false;
    }
    return true;
}

class CommandMesher final : public IMembraneMesher {
public:
    bool build(const Input& source, Output* out, QString* error) override {
        if (!out) return false;
        *out=Output{};
        if (error) error->clear();
        Input in=source;
        auto &b=in.boundary;
        if (b.size()>1 && std::hypot(b.front().x-b.back().x,b.front().y-b.back().y)<1.e-12) b.pop_back();
        const auto finite=[](Point p){return std::isfinite(p.x) && std::isfinite(p.y);};
        if (b.size()<3 || !std::isfinite(in.targetSpacing) || in.targetSpacing<=0 ||
            !std::all_of(b.begin(),b.end(),finite) || !std::all_of(in.interiorHints.begin(),in.interiorHints.end(),finite)) {
            if (error) *error="Invalid membrane coordinates or spacing";
            return false;
        }
        if (!in.parametricSurfaceExpressions.empty() &&
            in.parametricSurfaceExpressions!=std::vector<std::string>{"u","v","0"}) {
            if (error) *error="Only planar UV charts are supported";
            return false;
        }
        Output result;
        QString why;
        if (standalone(in,result,why)) {
            *out=std::move(result);
            return true;
        }
        qWarning().noquote() << why << "- using TQMesh";
        return createTQMeshMembraneMesher()->build(in,out,error);
    }
};
} // namespace

std::unique_ptr<IMembraneMesher> createDefaultMembraneMesher() {
#ifdef CGCS_ENABLE_GMSH
    return createGmshMembraneMesher();
#else
    return std::make_unique<CommandMesher>();
#endif
}
} // namespace gt::model
