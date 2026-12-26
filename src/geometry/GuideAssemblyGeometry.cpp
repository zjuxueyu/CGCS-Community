#include "GuideAssemblyGeometry.h"
#include "io/CadGeometryImportService.h"

#include <QDir>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>

#include <algorithm>
#include <cmath>
#include <map>
#include <numbers>
#include <stdexcept>

namespace gt::analysis::sliding {
namespace {

using V = QVector3D;
using Outline = std::vector<std::array<double, 2>>;
constexpr double pi = std::numbers::pi;


V v(double x,double y,double z) { return {float(x),float(y),float(z)}; }
const V zAxis(0,0,1);

int push(SlidingPart& p,V a) {
    p.vertices.push_back(a);
    return int(p.vertices.size())-1;
}

void tri(SlidingPart& p,int a,int b,int c) {
    if(a!=b && a!=c && b!=c) p.triangles.push_back({a,b,c});
}

void quad(SlidingPart& p,int a,int b,int c,int d) {
    tri(p,a,b,c); tri(p,a,c,d);
}

// Closed turned solid. Profile points are (radius,axial station), traversed
// CCW. Points on the axis are single vertices shared by the whole fan.
void turn(SlidingPart& p,V origin,V axis,const Outline& profile,int count=32) {
    const V u=std::abs(axis.z())<.9 ? zAxis : V(1,0,0);
    const V w=V::crossProduct(axis,u);
    std::vector<std::vector<int>> rings;
    for(auto [r,h]:profile) {
        auto& ring=rings.emplace_back();
        for(int i=0;i<count;++i) {
            const double a=i*2*pi/count;
            ring.push_back(!r && i ? ring.front() :
                push(p,origin+axis*float(h)+u*float(r*std::cos(a))+w*float(r*std::sin(a))));
        }
    }
    for(size_t k=0;k<rings.size();++k) {
        const auto& a=rings[k];
        const auto& b=rings[(k+1)%rings.size()];
        for(int i=0;i<count;++i) {
            int j=(i+1)%count;
            quad(p,a[i],a[j],b[j],b[i]);
        }
    }
}

void cylinder(SlidingPart& p,V o,V axis,double radius,double h0,double h1,int count=24) {
    turn(p,o,axis,{{0,h0},{radius,h0},{radius,h1},{0,h1}},count);
}

// CAD origins are far from the structure. Normalize while coordinates are
// double precision, then rotate and translate each mesh in metres.
// Both linear maps have determinant +1, preserving outward winding.
void cad(SlidingPart& part,const SlidingAssemblySpec& s,bool moving) {
    QJsonArray vertices,faces;
    if(s.cadDirectory.isEmpty()) {
        model::GuiModel imported;
        QString error;
        if(!io::CadGeometryImportService::loadGuiModel(moving?s.upperFile:s.lowerFile,imported,&error))
            throw std::runtime_error(error.toStdString());
        for(const auto& node:imported.generalizedNodes()) {
            const int base=int(vertices.size());
            for(auto p:node.meshVertices)
                vertices.append(QJsonArray{p.x()*1000.,p.y()*1000.,p.z()*1000.});
            for(auto f:node.meshFaces) faces.append(QJsonArray{base+f[0],base+f[1],base+f[2]});
        }
    } else {
        QFile file(QDir(s.cadDirectory).filePath(moving?"top.json":"bottom.json"));
        if(!file.open(QFile::ReadOnly)) throw std::runtime_error("Cannot open the IGES tessellation.");
        const auto source=QJsonDocument::fromJson(file.readAll()).object();
        vertices=source["vertices"].toArray();faces=source["triangles"].toArray();
    }
    if(vertices.empty() || faces.empty()) throw std::runtime_error("Missing CAD mesh.");
    std::array<double,3> lo{1.e30,1.e30,1.e30},hi{-1.e30,-1.e30,-1.e30};
    for(auto row:vertices) {
        const auto pt=row.toArray();
        if(pt.size()!=3) throw std::invalid_argument("Invalid IGES point.");
        for(int j=0;j<3;++j) {
            if(!pt.at(j).isDouble()) throw std::invalid_argument("Invalid IGES point coordinate.");
            lo[j]=std::min(lo[j],pt.at(j).toDouble());
            hi[j]=std::max(hi[j],pt.at(j).toDouble());
        }
    }
    const double thickness=moving?2000.*upper1010::halfThickness:30.;
    if(std::abs(hi[0]-lo[0]-75.)>1.e-3 || std::abs(hi[1]-lo[1]-300.)>1.e-3 ||
       std::abs(hi[2]-lo[2]-thickness)>1.e-3)
        throw std::invalid_argument("请核实图纸，移动件应为 75 × 300 × 28 mm，固定件为 75 × 300 × 30 mm。");
    part.vertices.reserve(vertices.size());
    for(auto row:vertices) {
        const auto pt=row.toArray();
        const double x=(pt[0].toDouble()-lo[0])*.001;
        const double y=(pt[1].toDouble()-lo[1])*.001;
        const double z=(pt[2].toDouble()-lo[2])*.001;
        // Register on the pulley rather than the bounding-box centre.
        // The open side faces the guide, the end bore faces +Z after assembly.
        part.vertices.push_back(moving ? s.center+v(y-upper1010::shaftY,x-upper1010::shaftX,
                                                   upper1010::halfThickness-z) :
                                        v(y-.150,x-.015,.015-z));
    }
    part.triangles.reserve(faces.size());
    for(auto row:faces) {
        const auto face=row.toArray();
        if(face.size()!=3) throw std::invalid_argument("Invalid IGES face.");
        std::array<int,3> f;
        for(int j=0;j<3;++j) {
            f[j]=face.at(j).toInt(-1);
            if(f[j]<0 || f[j]>=int(vertices.size())) throw std::invalid_argument("Invalid IGES face index.");
        }
        part.triangles.push_back(f);
    }
}

// Top and bottom surfaces are built simultaneously. Only unpaired edges
// receive sidewalls, including the profiled slot and four bolt bores.
struct Plate {
    SlidingPart& mesh;
    double y0,y1,z;
    std::map<std::pair<int,int>,bool> boundary;
    std::vector<int> previous;
    int point(double x,double y) {
        int i=push(mesh,v(x,y,z+.0025));
        push(mesh,v(x,y,z-.0025));
        return i;
    }
    void face(int a,int b,int c) {
        if(a==b || b==c || c==a) return;
        tri(mesh,a,b,c); tri(mesh,a+1,c+1,b+1);
        auto edge=[&](int i,int j){
            if(!boundary.erase({j,i})) boundary.emplace(std::make_pair(i,j),true);
        };
        edge(a,b); edge(b,c); edge(c,a);
    }
    void strip(double x,std::initializer_list<double> cut={},bool through=false,double chamfer=0.) {
        std::vector<int> cur{point(x,y0+chamfer)};
        for(double y:cut)
            cur.push_back(float(y)==mesh.vertices[cur.back()].y() ? cur.back() : point(x,y));
        cur.push_back(point(x,y1-chamfer));
        if(!previous.empty()) {
            if(through) {
                // Open bands alternate with solid bands at each X station.
                for(size_t j=0;j+1<cur.size();j+=2) {
                    face(previous[j],cur[j],cur[j+1]);
                    face(previous[j],cur[j+1],previous[j+1]);
                }
            } else {
                // Transition from a plain edge to a slotted cross-section.
                size_t i=0,j=0;
                while(i+1<previous.size() || j+1<cur.size()) {
                    if(i+1==previous.size() ||
                       (j+1<cur.size() && mesh.vertices[cur[j+1]].y()<mesh.vertices[previous[i+1]].y())) {
                        face(previous[i],cur[j],cur[j+1]); ++j;
                    } else {
                        face(previous[i],cur[j],previous[i+1]); ++i;
                    }
                }
            }
        }
        previous=std::move(cur);
    }
    void finish() {
        for(const auto& [ab,_]:boundary) {
            const auto [a,b]=ab;
            quad(mesh,a,a+1,b+1,b);
        }
    }
};

struct Sample { double x,lo,hi; };

// A mesh is only the visual copy of the track. Preserve both edges to
// 3 micrometres at all supplied stations. The solver uses every input point.
std::vector<Sample> reduce(const std::vector<Sample>& points) {
    std::vector<std::pair<int,int>> todo{{0,int(points.size())-1}};
    std::vector<bool> keep(points.size(),false);
    keep.front()=keep.back()=true;
    while(!todo.empty()) {
        const auto [first,last]=todo.back();
        todo.pop_back();
        const Sample a=points[first],b=points[last];
        int pick=-1;
        double error=.000003;
        for(int i=first+1;i<last;++i) {
            const Sample q=points[i];
            const double t=(q.x-a.x)/(b.x-a.x);
            double delta=std::max(std::abs(q.lo-std::lerp(a.lo,b.lo,t)),
                                  std::abs(q.hi-std::lerp(a.hi,b.hi,t)));
            if(delta>error) {error=delta;pick=i;}
        }
        if(pick<0) continue;
        keep[pick]=true;
        todo.emplace_back(first,pick);
        todo.emplace_back(pick,last);
    }
    std::vector<Sample> out;
    for(size_t i=0;i<points.size();++i) if(keep[i]) out.push_back(points[i]);
    return out;
}

// Sweep both rollers over their translated tracks. Two 140 mm strokes
// and a 138 mm pitch share the central end relief in a 300 mm plate.
// A single cut at the crossover avoids a thin web crossing the roller.
// The solver uses the input profiles, not this tessellated clearance.
std::vector<Sample> slot(const SlidingAssemblySpec& s) {
    Outline path,centres;
    for(const auto& point:s.points) {
        const auto a=point.toArray();
        if(a.size()!=2 || !a[0].isDouble() || !a[1].isDouble() ||
           (!path.empty() && a[0].toDouble()<=path.back()[0]))
            throw std::invalid_argument("Sliding plate requires an ordered working surface.");
        path.push_back({a[0].toDouble(),a[1].toDouble()-s.dy});
    }
    if(path.size()<3) throw std::invalid_argument("Missing sliding module curve.");
    const int last=int(path.size())-1;
    for(int sign:{-1,1}) for(int i=0;i<=last;++i) {
        const auto a=path[std::max(0,i-1)],b=path[std::min(last,i+1)];
        const double dx=b[0]-a[0],dy=b[1]-a[1],l=std::hypot(dx,dy);
        centres.push_back({path[i][0]+sign*s.dx-s.roller*dy/l,path[i][1]+s.roller*dx/l});
    }
    std::sort(centres.begin(),centres.end());
    const double guard=s.roller+.00065;
    const double left=centres.front()[0]-guard,right=centres.back()[0]+guard;
    if(left<-.148 || right>.148) throw std::invalid_argument("Roller travel exceeds the 300 mm guide.");
    const int count=int(std::ceil((right-left)/.00005));
    std::vector<Sample> stations;
    for(int i=0;i<=count;++i) {
        const double x=std::lerp(left,right,double(i)/count);
        double lower=1.e9,upper=-1.e9;
        for(auto it=std::lower_bound(centres.begin(),centres.end(),x-guard-1.e-10,
                       [](const auto& pt,double value){return pt[0]<value;});
            it!=centres.end() && (*it)[0]<=x+guard+1.e-10;++it) {
            const double delta=std::abs((*it)[0]-x);
            const double r=std::lerp(s.roller+.000010,guard,
                std::clamp((delta/s.roller-.7)/.3,0.,1.));
            const double y=(*it)[1];
            lower=std::min(lower,y-std::sqrt(std::max(0.,r*r-delta*delta)));
            upper=std::max(upper,y+std::sqrt(std::max(0.,guard*guard-delta*delta)));
        }
        if(lower>upper || lower<.059 || upper>.120) throw std::invalid_argument("Check roller offsets.");
        if(i==0 || i==count) {
            const double mid=.5*(upper+lower);
            lower=mid-.0002;upper=mid+.0002;
        }
        stations.push_back({x,lower,upper});
    }
    return reduce(stations);
}

// Drill four M5 clearance bores at the exact housing positions. Use the
// same X stations on both sides of a bore even where the slot runs past it.
void mill(Plate& panel,const std::vector<Sample>& cut) {
    static constexpr double radius=.00265;
    std::vector<double> stations;
    for(auto pt:cut) stations.push_back(pt.x);
    for(int sign:{-1,1}) for(int j=0;j<=24;++j)
        stations.push_back(sign*.138+radius*std::cos(j*pi/24.));
    std::sort(stations.begin(),stations.end());
    stations.erase(std::unique(stations.begin(),stations.end(),
        [](double a,double b){return std::abs(a-b)<1.e-7;}),stations.end());
    panel.strip(-.150);
    size_t j=1;
    for(double x:stations) {
        while(j+1<cut.size() && cut[j].x<x) ++j;
        const auto a=cut[j-1],b=cut[j];
        const double t=(x-a.x)/(b.x-a.x);
        const double lo=std::lerp(a.lo,b.lo,t),hi=std::lerp(a.hi,b.hi,t);
        const double delta=std::abs(std::abs(x)-.138);
        const double d=delta>=radius-1.e-8?0.:std::sqrt(radius*radius-delta*delta);
        panel.strip(x,{.045-d,.045+d,.055-d,.055+d,lo,hi},x>stations.front());
    }
    panel.strip(.150);
    panel.finish();
}

// Rectangular wire, 35 mm outside diameter. The shape is drawn at the
// current assembly length. Its axial compliance lives in the series cable.
void spring(SlidingPart& p,V seat,V axis,double length) {
    constexpr double halfWire=.00135, inner=.0133,outer=.0175;
    constexpr int turns=6, steps=turns*32;
    const V rim=V::crossProduct(axis,zAxis);
    for(int i=0;i<=steps;++i) {
        const double f=double(i)/steps;
        const double a=2.*pi*turns*f;
        const V radial=zAxis*float(std::cos(a))+rim*float(std::sin(a));
        const double z=halfWire+(length-2.*halfWire)*f;
        const int b=int(p.vertices.size());
        for(auto [r,h]:std::array<std::array<double,2>,4>{{
            {inner,z-halfWire},{outer,z-halfWire},{outer,z+halfWire},{inner,z+halfWire}}})
            push(p,seat+axis*float(h)+radial*float(r));
        if(!i) quad(p,b,b+1,b+2,b+3);
        else for(int j=0;j<4;++j) {
            int k=(j+1)%4;
            quad(p,b-4+j,b+j,b+k,b-4+k);
        }
        if(i==steps) quad(p,b+3,b+2,b+1,b);
    }
}

// Recessed heads use a six-sided inner socket and a round outer barrel.
void socketHead(SlidingPart& p,V origin,V axis,double radius,double height) {
    constexpr int count=24;
    const int base=int(p.vertices.size());
    for(int i=0;i<count;++i) {
        const double theta=2.*pi*i/count;
        const double across=.39*radius/std::cos(std::fmod(theta,pi/3.)-pi/6.);
        V ray=v(std::cos(theta),std::sin(theta),0);
        auto point=[&](double r,double z){push(p,origin+axis*float(z)+ray*float(r));};
        point(radius,0.);point(radius,height-.00035);point(radius-.00035,height);
        point(across,height);point(across,.56*height);
    }
    int bottom=push(p,origin),inside=push(p,origin+axis*float(.56*height));
    for(int i=0;i<count;++i) {
        int a=base+i*5,b=base+((i+1)%count)*5;
        if(axis.z()<0) std::swap(a,b);
        tri(p,bottom,b,a);
        for(int j=0;j<4;++j) quad(p,a+j,b+j,b+j+1,a+j+1);
        tri(p,a+4,b+4,inside);
    }
}

} // namespace

std::vector<SlidingPart> slidingAssemblyGeometry(const SlidingAssemblySpec& s) {
    if(!(s.halfSpan>0. && s.dx>0. && s.dy>0. && s.pulley>.004 && s.roller>.0033 &&
         s.springLength>.018 && s.springLength<=.055001))
        throw std::invalid_argument("请检查装配尺寸及弹簧压缩量。");
    if(std::abs(s.dx-upper1010::dx)>1.e-9 || std::abs(s.dy-upper1010::dy)>1.e-9)
        throw std::invalid_argument("Roller axes must match the 1010 carriage bores.");
    const auto cut=slot(s);
    const double cx=s.center.x(),cy=s.center.y(),h=s.halfSpan;
    const double rollerY=cy-s.dy;
    constexpr double bolt=.138,low=.045,high=.055;
    const double outerY=std::max_element(cut.begin(),cut.end(),
        [](Sample a,Sample b){return a.hi<b.hi;})->hi+.004;
    std::vector<SlidingPart> parts;
    parts.reserve(20);
    auto add=[&](QString name,QString color,bool moving,QString key=QString())->SlidingPart& {
        auto& p=parts.emplace_back();
        p.name=name; p.color=color; p.moving=moving; p.key=key;
        return p;
    };

    cad(add("刚体 I · 1215下半部分结构","#4B515A",false,"base"),s,false);
    cad(add("刚体 II · 1010加工_上部","#595E66",true,"carriage"),s,true);
    for(int side:{-1,1}) {
        auto& part=add(side>0?"上滑动模块 · 双工作面":"下滑动模块 · 双工作面",
                       "#2868BA",false,side>0?"plateTop":"plateBottom");
        Plate panel{part,.0375,outerY,.0175*side,{},{}};
        mill(panel,cut);
    }

    auto& fasteners=add("滑板安装螺栓 · M5","#222B35",false,"plateBolts");
    for(int side:{-1,1}) for(int z:{-1,1}) for(double y:{low,high}) {
        V pos=v(side*bolt,y,z*.020),axis=v(0,0,z);
        cylinder(fasteners,pos,axis,.0024,-.010,0.,24);
        socketHead(fasteners,pos,axis,.00425,.003);
    }

    // The two rollers at each end sit on coaxial stub shafts, above and
    // below the open cable passage. They share the translating rigid body.
    for(int side:{-1,1}) {
        V position=v(cx+side*s.dx,rollerY,0);
        auto& wheel=add(side<0?"滚轮组 A · 上下滚轮":"滚轮组 B · 上下滚轮",
                        "#D3DAE1",true,side<0?"rollerL":"rollerR");
        auto& pin=add(side<0?"滚轮轴 A · 安装座":"滚轮轴 B · 安装座",
                      "#323B44",true,side<0?"axleL":"axleR");
        for(int z:{-1,1}) {
            const V axis=v(0,0,z);
            // Ø5.9 shank in each Ø6 bore, spanning the 4 mm skin.
            turn(pin,position,axis,{{0,.010},{.00295,.010},{.00295,.014},{.0055,.014},
                                    {.0055,.0153},{.00295,.0153},
                                    {.00295,.0217},{0,.0217}},24);
            turn(wheel,position,axis,{{.0031,.0154},{s.roller-.00025,.0154},{s.roller,.01565},
                                     {s.roller,.02035},{s.roller-.00025,.0206},{.0031,.0206}},40);
            socketHead(pin,position+axis*.0217f,axis,.0042,.0026);
        }
    }
    auto& pulley=add("U 型过索滑轮","#B4BDC8",true,"pulley");
    V center=v(cx,cy,0);
    const double r=s.pulley;
    // r is the centreline radius of a Ø2 cable. Keep the flange inside
    // the 24 mm opening and the 7 mm wheel inside its 8 mm axial pocket.
    constexpr double flange=upper1010::pocketHalfWidth-.0001;
    if(r-.0005>=flange) throw std::invalid_argument("Pulley exceeds the 1010 carriage opening.");
    turn(pulley,center,zAxis,{{.0032,-.0035},{flange-.0003,-.0035},{flange,-.0030},
         {flange,-.0019},{r-.0005,-.001},{r-.001,0},{r-.0005,.001},
         {flange,.0019},{flange,.0030},{flange-.0003,.0035},{.0032,.0035}},48);
    auto& axle=add("滑轮轴与端盖","#2D3541",true,"sheaveAxle");
    cylinder(axle,center,zAxis,.00295,-upper1010::halfThickness,upper1010::halfThickness);
    for(int z:{-1,1}) {
        const V axis=v(0,0,z);
        turn(axle,center,axis,{{.0031,.0037},{.005,.0037},{.005,.004},{.0031,.004}},24);
        socketHead(axle,center+axis*float(upper1010::halfThickness),axis,.0055,.0038);
    }
    auto& seats=add("锚板 · 弹簧支座","#303844",false,"seats");
    for(int sign:{-1,1}) {
        const V anchor=v(sign*h,0,0),axis=v(sign,-1,0).normalized();
        // The anchor hole centre is at (15,15) mm, the machined diagonal
        // at x+y=20 mm. Put the 4 mm seat outside this face, not inside.
        constexpr double offset=.010/std::numbers::sqrt2;
        const V back=anchor+axis*float(offset);
        const V seat=back+axis*.004f,end=seat+axis*float(s.springLength);
        turn(seats,back,axis,{{.0045,0},{.019,0},{.019,.0033},{.0183,.004},{.0045,.004}},32);
        for(int z:{-1,1}) {
            const V direction=v(0,0,z);
            // Stay inside the 7.071 mm distance to the bevel seat.
            turn(seats,anchor,direction,{{0,.005},{.00635,.005},{.00635,.012},
                 {.00695,.012},{.00695,.015},{0,.015}},32);
            socketHead(seats,anchor+direction*.015f,direction,.005,.003);
        }
        auto& coil=add(sign<0?"左压簧 · Ø35":"右压簧 · Ø35","#F5CF26",
                       false,sign<0?"springL":"springR");
        spring(coil,seat,axis,s.springLength);
        auto& screw=add(sign<0?"左张紧螺杆与压盘":"右张紧螺杆与压盘","#B06A43",
                        false,sign<0?"screwL":"screwR");
        turn(screw,end,axis,{{0,-s.springLength-.004-offset},{.0039,-s.springLength-.004-offset},
             {.0039,0},{.0184,0},{.0184,.0028},{.0179,.0033},
             {.0039,.0033},{.0039,.020},{.0033,.0206},{0,.0206}},32);
        turn(screw,end,axis,{{.0041,.0033},{.0082,.0033},{.0082,.0107},
                             {.0073,.0114},{.0041,.0114}},6);
    }
    return parts;
}

} // namespace gt::analysis::sliding
