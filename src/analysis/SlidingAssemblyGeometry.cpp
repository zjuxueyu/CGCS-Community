#include "analysis/SlidingAssemblyGeometry.h"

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

// Convex aluminium skins or webs, CCW in the XY plane.
void slab(SlidingPart& p,const Outline& boundary,double lo,double hi) {
    const int start=int(p.vertices.size()),n=int(boundary.size());
    for(auto [x,y]:boundary) {
        push(p,v(x,y,lo)); push(p,v(x,y,hi));
    }
    for(int j=1;j<n-1;++j) {
        tri(p,start,start+2*j+2,start+2*j);
        tri(p,start+1,start+2*j+1,start+2*j+3);
    }
    for(int j=0;j<n;++j) {
        const int a=start+2*j,b=start+2*((j+1)%n);
        quad(p,a,b,b+1,a+1);
    }
}

void box(SlidingPart& p,double x0,double y0,double x1,double y1,double z0,double z1) {
    slab(p,{{x0,y0},{x1,y0},{x1,y1},{x0,y1}},z0,z1);
}

// Top and bottom surfaces are built simultaneously. Only unpaired edges
// receive sidewalls, including the two slots and four real bolt bores.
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
    void holes(double x,double low,double high) {
        for(int i=0;i<=14;++i) {
            const double w=pi*i/14., d=(i==0 || i==14 ? 0. : .00335*std::sin(w));
            strip(x-.00335*std::cos(w),{low-d,low+d,high-d,high+d},i!=0);
        }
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

// The work surface is the prescribed lower edge. Reconstruct the centres
// from its normal and sweep a slightly larger disc on the unloaded side.
// Taking an envelope rather than an offset polyline avoids local foldbacks.
std::vector<Sample> slot(const SlidingAssemblySpec& s) {
    Outline path,centres;
    for(const auto& point:s.points) {
        const auto a=point.toArray();
        if(a.size()!=2 || !a[0].isDouble() || !a[1].isDouble() ||
           (!path.empty() && a[0].toDouble()<=path.back()[0]))
            throw std::invalid_argument("Sliding plate requires an ordered working surface.");
        path.push_back({a[0].toDouble(),a[1].toDouble()-s.dy});
    }
    if(path.size()<3) throw std::invalid_argument("Sliding plate requires at least three points.");
    const int last=int(path.size())-1;
    double minX=1.e9,maxX=-1.e9;
    for(int i=0;i<=last;++i) {
        const auto a=path[std::max(0,i-1)],b=path[std::min(last,i+1)];
        const double dx=b[0]-a[0],dy=b[1]-a[1],l=std::hypot(dx,dy);
        const double x=path[i][0]-s.roller*dy/l, y=path[i][1]+s.roller*dx/l;
        centres.push_back({x,y});
        minX=std::min(x,minX);maxX=std::max(x,maxX);
    }
    const double guard=s.roller+.0008;
    const double left=std::min(minX-guard,path.front()[0]-.00015);
    const double right=std::max(maxX+guard,path.back()[0]+.00015);
    if(right-left>=2*s.dx-.001)
        throw std::invalid_argument("两轮的槽口间距不足。请增加轮距或缩短行程。");
    std::vector<Sample> stations;
    auto pushBand=[&](double x,double y) {
        double upper=y+2*s.roller+.0005;
        for(const auto& c:centres) {
            const double d=c[0]-x;
            if(std::abs(d)<=guard)
                upper=std::max(upper,c[1]+std::sqrt(std::max(0.,guard*guard-d*d)));
        }
        stations.push_back({x,y,upper});
    };
    auto extend=[&](int i,int j,double x) {
        const double slope=(path[j][1]-path[i][1])/(path[j][0]-path[i][0]);
        return path[i][1]+std::min(0.,slope*(x-path[i][0]));
    };
    for(int i=0;i<12;++i) {
        const double x=std::lerp(left,path.front()[0],i/12.);
        pushBand(x,extend(0,1,x));
    }
    for(auto [x,y]:path) pushBand(x,y);
    for(int i=1;i<=12;++i) {
        const double x=std::lerp(path.back()[0],right,i/12.);
        pushBand(x,extend(last,last-1,x));
    }
    return reduce(stations);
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
    const auto cut=slot(s);
    const double cx=s.center.x(),cy=s.center.y(),h=s.halfSpan;
    const double rollerY=cy-s.dy;
    const double slotOuter=s.dx+std::max(std::abs(cut.front().x),std::abs(cut.back().x));
    const double edge=std::max(h+.041,slotOuter+.016);
    const double bolt=edge-.008;
    const double low=.037,high=.049;
    const double outerY=std::max_element(cut.begin(),cut.end(),[](Sample a,Sample b){return a.hi<b.hi;})->hi+.0065;
    if(outerY<high+.007 || std::min_element(cut.begin(),cut.end(),[](Sample a,Sample b){return a.lo<b.lo;})->lo<.033)
        throw std::invalid_argument("滑板工作面与安装孔区干涉，请检查滚轮偏距。");
    std::vector<SlidingPart> parts;
    parts.reserve(20);
    auto add=[&](QString name,QString color,bool moving,QString key=QString())->SlidingPart& {
        auto& p=parts.emplace_back();
        p.name=name; p.color=color; p.moving=moving; p.key=key;
        return p;
    };

    // Fig. 1b and Supplementary Fig. 7. Dimensions of the aluminium
    // housings, edge margins, counterbores and screw heads are illustrative.
    // Leave the middle layer empty for the cable and the pulley.
    auto& base=add("刚体 I · 固定锚板","#4B515A",false,"base");
    const double shoulder=std::min(edge-.002,h+.050);
    const Outline fixed{{-h+.022,-.022},{h-.022,-.022},{shoulder,shoulder-h},
                        {shoulder,.055},{-shoulder,.055},{-shoulder,shoulder-h}};
    auto& carriage=add("刚体 II · 活动滑座","#595E66",true,"carriage");
    const double half=s.dx+.024;
    const double left=cx-half,right=cx+half;
    const double front=rollerY-.013,back=cy+.033;
    const Outline movable{{left,front+.002},{left+.002,front},{right-.002,front},
                          {right,front+.002},{right,back-.003},{right-.003,back},
                          {left+.003,back},{left,back-.003}};
    for(int sign:{-1,1}) {
        double zLo=sign<0?-.0155:.008,zHi=sign<0?-.008:.0155;
        slab(base,fixed,zLo,zHi);
        slab(carriage,movable,sign<0?-.014:.008,sign<0?-.008:.014);
    }
    box(base,-h+.023,-.021,h-.023,-.015,-.008,.008);
    box(carriage,left+.003,back-.008,right-.003,back,-.008,.008);
    for(int side:{-1,1}) {
        auto& part=add(side>0?"上滑动模块 · 双槽 304":"下滑动模块 · 双槽 304",
                       "#2868BA",false,side>0?"plateTop":"plateBottom");
        Plate panel{part,.024,outerY,.018*side,{},{}};
        panel.strip(-edge,{},false,.002);
        panel.strip(-edge+.002);
        panel.holes(-bolt,low,high);
        for(int k:{-1,1}) {
            bool through=false;
            for(const Sample& pt:cut) {
                panel.strip(pt.x+k*s.dx,{pt.lo,pt.hi},through);
                through=true;
            }
        }
        panel.holes(bolt,low,high);
        panel.strip(edge-.002);
        panel.strip(edge,{},false,.002);
        panel.finish();
    }

    auto& fasteners=add("滑板安装螺栓 · M6","#222B35",false,"plateBolts");
    for(int side:{-1,1}) for(int z:{-1,1}) for(double y:{low,high}) {
        V pos=v(side*bolt,y,z*.0205),axis=v(0,0,z);
        cylinder(fasteners,pos,axis,.003,-.005,0.,16);
        socketHead(fasteners,pos,axis,.005,.0038);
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
            turn(pin,position,axis,{{0,.014},{.0055,.014},{.0055,.0153},{.00295,.0153},
                                    {.00295,.0217},{0,.0217}},24);
            turn(wheel,position,axis,{{.0031,.0154},{s.roller-.00025,.0154},{s.roller,.01565},
                                     {s.roller,.02035},{s.roller-.00025,.0206},{.0031,.0206}},40);
            socketHead(pin,position+axis*.0217f,axis,.0042,.0026);
        }
    }
    auto& pulley=add("U 型过索滑轮","#B4BDC8",true,"pulley");
    V center=v(cx,cy,0);
    const double r=s.pulley;
    turn(pulley,center,zAxis,{{.0032,-.0035},{r+.0015,-.0035},{r+.002,-.0030},
         {r+.002,-.0019},{r-.0005,-.001},{r-.001,0},{r-.0005,.001},
         {r+.002,.0019},{r+.002,.0030},{r+.0015,.0035},{.0032,.0035}},48);
    auto& axle=add("滑轮轴与端盖","#2D3541",true,"sheaveAxle");
    cylinder(axle,center,zAxis,.003,-.008,.008);
    for(int z:{-1,1}) {
        const V axis=v(0,0,z);
        turn(axle,center,axis,{{.0031,.0037},{.005,.0037},{.005,.008},{.0031,.008}},24);
        socketHead(axle,center+axis*.014f,axis,.0055,.0038);
    }
    auto& seats=add("锚板 · 弹簧支座","#303844",false,"seats");
    for(int sign:{-1,1}) {
        const V anchor=v(sign*h,0,0),axis=v(sign,-1,0).normalized();
        const V seat=anchor+axis*.004f,end=seat+axis*float(s.springLength);
        turn(seats,anchor,axis,{{.0045,0},{.019,0},{.019,.0033},{.0183,.004},{.0045,.004}},32);
        auto& coil=add(sign<0?"左压簧 · ISO 10243":"右压簧 · ISO 10243","#F5CF26",
                       false,sign<0?"springL":"springR");
        spring(coil,seat,axis,s.springLength);
        auto& screw=add(sign<0?"左张紧螺杆与压盘":"右张紧螺杆与压盘","#B06A43",
                        false,sign<0?"screwL":"screwR");
        turn(screw,end,axis,{{0,-s.springLength-.004},{.0039,-s.springLength-.004},
             {.0039,0},{.0184,0},{.0184,.0028},{.0179,.0033},
             {.0039,.0033},{.0039,.020},{.0033,.0206},{0,.0206}},32);
        turn(screw,end,axis,{{.0041,.0033},{.0082,.0033},{.0082,.0107},
                             {.0073,.0114},{.0041,.0114}},6);
    }
    return parts;
}

} // namespace gt::analysis::sliding
