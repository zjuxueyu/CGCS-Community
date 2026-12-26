#pragma once
// Standalone preprocessing example. Only standard CGCS elements, rigid solids,
// support constraints and a driven task are written to the project.
#include "GuideAssemblyGeometry.h"
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/PulleyCable.h"
#include <cmath>
#include <stdexcept>
#include <algorithm>

namespace gt::examples {
namespace {
using Arr=QJsonArray;
using Obj=QJsonObject;
using Vec=std::vector<double>;
using gt::analysis::pulleyCableLength;
void require(bool ok, const char* message) {
    if (!ok) throw std::invalid_argument(message);
}
double finiteValue(const QJsonValue& v) {
    require(v.isDouble() && std::isfinite(v.toDouble()), "需要有限数值。");
    return v.toDouble();
}
double positive(const Obj& p, const char* key) {
    double value=finiteValue(p[key]);
    if (value<=0.) throw std::invalid_argument(QString("%1 必须为正数。").arg(key).toStdString());
    return value;
}

// Piecewise Hermite with shape-preserving slopes, or MATLAB not-a-knot
// splines. The latter solve for second derivatives on interior knots.
struct Curve {
    Vec x,y,d;
    bool linear;
    Curve(const Arr& rows, const QString& type) : linear(type=="linear") {
        require(linear || type=="pchip" || type=="spline","未知插值方法。");
        require(rows.size()>=2 && rows.size()<=100001,"轮廓需要 2 至 100001 个点。");
        for(const auto& row:rows) {
            auto pair=row.toArray();
            require(pair.size()==2,"每行需要两个数值。");
            double u=finiteValue(pair[0]);
            require(x.empty() ? u==0. : u-x.back()>1.e-8,"首个行程须为 0，后续行程须严格递增。");
            x.push_back(u); y.push_back(finiteValue(pair[1]));
        }
        int n=int(x.size())-1;
        if(linear || n==1) { linear=true; return; }
        Vec h(n),m(n);
        for(int i=0;i<n;++i) { h[i]=x[i+1]-x[i]; m[i]=(y[i+1]-y[i])/h[i]; }
        d.resize(n+1);
        if(type=="pchip") {
            auto end=[](double a,double b,double v,double w) {
                double s=((2*a+b)*v-a*w)/(a+b);
                return s*v<=0 ? 0. : std::copysign(std::min(std::abs(s),3*std::abs(v)),v);
            };
            d[0]=end(h[0],h[1],m[0],m[1]);
            d[n]=end(h[n-1],h[n-2],m[n-1],m[n-2]);
            for(int i=1;i<n;++i) if(m[i-1]*m[i]>0.) {
                double a=2*h[i]+h[i-1],b=h[i]+2*h[i-1];
                d[i]=(a+b)/(a/m[i-1]+b/m[i]);
            }
            return;
        }
        Vec z(n+1,2*(m[1]-m[0])/(h[0]+h[1])),upper(n);
        if(n>2) {
            for(int i=1;i<n;++i) {
                double a=h[i-1],b=h[i],c=2*(a+b),rhs=6*(m[i]-m[i-1]);
                if(i==1) { c+=a*(1+a/b); b-=a*a/b; a=0.; }
                if(i==n-1) { c+=b*(1+b/a); a-=b*b/a; b=0.; }
                double diag=c-a*upper[i-1];
                z[i]=(rhs-a*z[i-1])/diag; upper[i]=b/diag;
            }
            for(int i=n-2;i>0;--i) z[i]-=upper[i]*z[i+1];
            z[0]=z[1]+(z[1]-z[2])*h[0]/h[1];
            z[n]=z[n-1]+(z[n-1]-z[n-2])*h[n-1]/h[n-2];
        }
        for(int i=0;i<n;++i) d[i]=m[i]-h[i]*(2*z[i]+z[i+1])/6;
        d[n]=m[n-1]+h[n-1]*(z[n-1]+2*z[n])/6;
    }
    double operator()(double u) const {
        int i=std::clamp(int(std::upper_bound(x.begin(),x.end(),u)-x.begin())-1,0,int(x.size())-2);
        double h=x[i+1]-x[i],t=(u-x[i])/h;
        if(linear) return std::lerp(y[i],y[i+1],t);
        return y[i]+(y[i+1]-y[i])*t*t*(3-2*t)+h*t*(1-t)*((1-t)*d[i]-t*d[i+1]);
    }
};

struct Track {
    double h,R,r,k,span,l0,du;
    Vec y,energy;
    Arr centers,surface,target,points,wells,barriers;
    double length(double x,double y0) const {
        return pulleyCableLength<double>({-h,0,0},{x,y0,0},{h,0,0},R);
    }
    double height(double x) const {
        double u=std::clamp((x+span/2)/du,0.,double(y.size()-1));
        int i=std::min(int(u),int(y.size())-2);
        return std::lerp(y[i],y[i+1],u-i);
    }
    explicit Track(const Obj& p) {
        h=.001*positive(p,"halfSpanMm"); R=.001*positive(p,"pulleyMm");
        r=.001*positive(p,"rollerMm"); k=positive(p,"stiffness");
        double ref=.001*positive(p,"referenceMm"),T=positive(p,"tension");
        const int samples=p["samples"].toInt();
        require(samples>=3 && samples<=10001,"采样数须在 3 到 10001 之间。");
        const int n=samples-1;
        Curve f(p["points"].toArray(),p["interpolation"].toString());
        span=.001*f.x.back(); du=span/n;
        require(h>span/2+R && ref>R && span>1.e-6,"锚点净空不足或基准尺寸不合理。");
        QString type=p["input"].toString();
        require(type=="force" || type=="energy" || type=="center","输入应为目标力、能量或轮心轨迹。");
        energy.resize(n+1); y.resize(n+1);
        auto integrate=[&](double a,double b) {
            return (b-a)*(f(1000*a)+4*f(500*(a+b))+f(1000*b))/6;
        };
        for(int i=0;i<=n;++i) {
            double u=du*i;
            if(type=="force") energy[i]=i ? energy[i-1]+integrate(u-du,u) : 0.;
            if(type=="energy") energy[i]=f(u*1000);
            if(type=="center") {
                y[i]=.001*f(u*1000);
                require(y[i]>0.,"轮心轨迹须位于锚点上方。");
            }
        }
        const double mid=span*.5;
        if(type=="force") {
            double d=positive(p,"designTension");
            double shift=d*d/(2*k)-energy[n/2]-integrate(du*(n/2),mid);
            for(auto& e:energy) e+=shift;
        }
        if(type!="center") {
            const double e0=type=="force" ? std::pow(p["designTension"].toDouble(),2)/(2*k) : f(1000*mid);
            require(e0>0.,"基准能量必须为正。");
            const double designL=length(0.,ref)-std::sqrt(2*e0/k);
            for(int i=0;i<=n;++i) {
                require(energy[i]>0.,"设计能量非正，请检查预拉力、插值与输入。");
                double x=i*du-mid, L=designL+std::sqrt(2*energy[i]/k);
                double lo=0.,hi=std::max(L,ref);
                require(length(x,lo)<L,"目标索长不足以跨过两锚点。");
                for(int it=0;it<52;++it) {
                    double y0=(lo+hi)*.5;
                    (length(x,y0)<L ? lo : hi)=y0;
                }
                y[i]=.5*(lo+hi);
            }
        }
        auto derivative=[&](const Vec& v,int i) {
            if(i==0) return (-3*v[0]+4*v[1]-v[2])/(2*du);
            if(i==n) return (3*v[n]-4*v[n-1]+v[n-2])/(2*du);
            return (v[i+1]-v[i-1])/(2*du);
        };
        Vec design=energy, lengths(n+1);
        for(int i=0;i<=n;++i) lengths[i]=length(i*du-mid,y[i]);
        double anchor=length(0.,height(0.));
        l0=anchor-T/k;
        require(l0>0.,"预拉力过高，索原长非正。");
        double last=-1.e99;
        for(int i=0;i<=n;++i) {
            double u=i*du,q=derivative(y,i),dy=r/std::hypot(q,1.);
            double sx=u+dy*q,sy=y[i]-dy;
            require(sx>last && sy>0.,"滚轮偏置后轮廓回折或越界，请减小半径或平滑轨迹。");
            last=sx;
            surface.append(Arr{1000*sx,1000*sy});
            points.append(Arr{sx-mid,sy});
            centers.append(Arr{1000*u,1000*y[i]});
            energy[i]=.5*k*std::pow(std::max(0.,lengths[i]-l0),2);
        }
        for(int i=0;i<=n;++i) {
            double u=i*du*1000;
            target.append(Arr{u,type=="force" ? f(u) : derivative(type=="center"?energy:design,i)});
            if(i==0 || i==n) continue;
            if(energy[i]<energy[i-1] && energy[i]<=energy[i+1]) wells.append(Arr{u,energy[i]});
            if(energy[i]>energy[i-1] && energy[i]>=energy[i+1]) barriers.append(Arr{u,energy[i]});
        }
    }
};
} // namespace


inline gt::analysis::AnalysisTask buildGuide(gt::model::GuiModel& model, const QString& cadDirectory,
                                            bool bistable, int count, int trackSamples=1001) {
    using namespace gt::model;
    using V=QVector3D;
    Obj target{{"halfSpanMm",135},{"referenceMm",133.5},{"pulleyMm",12},{"rollerMm",6.5},
               {"stiffness",19931},{"designTension",400},{"tension",bistable?500:400},{"samples",trackSamples},
               {"interpolation",bistable?"spline":"linear"},{"input",bistable?"energy":"force"}};
    target["points"]=bistable ? Arr{Arr{0,4*5./6},Arr{35,2.5},Arr{70,6.25},Arr{105,7*5./6},Arr{140,6.25}}
                              : Arr{Arr{0,0},Arr{50,66.67},Arr{90,66.67},Arr{140,133.33}};
    const Track a(target);
    constexpr double dx=gt::analysis::sliding::upper1010::dx,dy=gt::analysis::sliding::upper1010::dy;
    constexpr double seat=.011071067811865476;
    const double x0=-a.span*.5,y0=a.height(x0);
    V init(float(x0),float(y0),0);
    GuiModel m;
    // Ordered ZY plane: positive stroke along +Z. This proper rotation
    // preserves the CAD triangle orientation and the sign of the cable wrap.
    const auto rotate=[](const V& p){return V(-p.z(),p.y(),p.x());};
    const double compression=.5*std::max(0.,a.length(x0,y0)-a.l0);
    const double springLength=.055-compression;
    const auto meshes=gt::analysis::sliding::slidingAssemblyGeometry(
        {a.h,dx,dy,a.R,a.r,springLength,init,a.points,cadDirectory});
    auto compound=[&](bool moving,QString label,const std::vector<V>& pins) {
        std::vector<V> xyz;
        std::vector<std::array<int,3>> triangles;
        Arr ranges;
        QString bodyColor;
        for(const auto& part:meshes) {
            if(part.moving!=moving) continue;
            const int first=int(xyz.size());
            for(auto point:part.vertices) xyz.push_back(rotate(point));
            for(const auto& f:part.triangles) triangles.push_back({first+f[0],first+f[1],first+f[2]});
            const bool primary=part.key=="base" || part.key=="carriage";
            if(primary) bodyColor=part.color;
            ranges.append(Obj{{"name",part.name},{"key",part.key},{"color",primary?QString():part.color},
                              {"first",first},{"count",int(part.vertices.size())}});
        }
        std::vector<Subnode> sites;
        for(auto q:pins) {
            Subnode s;
            s.name=QString("P%1").arg(int(sites.size())+1);
            s.active=true; s.localCoord=rotate(q);
            const auto& pt=s.localCoord;
            s.preciseLocalCoord=math::Vector3(pt.x(),pt.y(),pt.z());
            sites.push_back(s);
        }
        // Nominal mass of bare aluminium CAD part. Weight and inertia are
        // inactive for the quasi-static support task.
        int body=m.addMeshSolidNode(label,"Solid body",xyz,triangles,sites,moving?.639728:.690958);
        require(body>0,"实体生成失败。");
        auto* n=m.findGeneralizedNodeMutable(body);
        n->appearance.color=QColor(bodyColor);
        n->appearance.metalness=.5;n->appearance.roughness=.34;
        n->meshParts=ranges;n->collision.shape=CollisionProxy::Shape::Disabled;
        return body;
    };
    const int rail=compound(false,"下半部 · 固定导板",{{0,.035f,0},{float(-a.h),0,0},
                                     {float(a.h),0,0},{0,.035f,.012f}});
    std::vector<V> pins{init,init+V(.015f,0,0),init+V(0,0,.01f),init+V(0,.014f,0)};
    for(int side:{-1,1}) for(int w:{1,-1}) pins.push_back(init+V(float(side*dx),float(-dy),w*.0175f));
    const int carriage=compound(true,"上半部 · Z 向滑座",pins);
    auto* fixed=m.findGeneralizedNodeMutable(rail);
    fixed->subnodes[0].name="底座";
    fixed->subnodes[1].name="张紧端 A";fixed->subnodes[2].name="张紧端 B";
    auto* moving=m.findGeneralizedNodeMutable(carriage);
    moving->subnodes[0].name="滑轮中心 C";
    for(int i=0;i<4;++i) moving->subnodes[i+4].name=QString("滚轮 %1 · %2").arg(i/2+1).arg(i%2?"+X":"−X");
    auto site=[&](int body,int i){return m.findGeneralizedNode(body)->subnodes.at(i).id;};
    require(m.addSupportConstraint("固定支座",site(rail,0),{true,true,true},{},{true,true,true})>0,"固定支座失败");
    const int drive=m.addSupportConstraint("Z 向加载 · Y 自由",site(carriage,0),
                                            {true,false,true},{},{true,true,true});
    require(drive>0,"加载支座失败");
    QString error;
    int cable=m.addElement("张紧索 A–C–B",{site(rail,1),site(carriage,0),site(rail,2)},1,
                           "Cable",a.k*a.l0,a.l0,0.,0.,&error);
    if(cable<=0) throw std::invalid_argument(error.toStdString());
    rendering::AssetAppearance wire;
    wire.diameter=.002; wire.color=QColor("#D65326"); wire.metalness=.35;
    m.setElementAppearance(cable,wire);
    m.setLineElementSection(cable,"cable","钢丝绳 Ø2",Obj{{"shape","circular"},{"outerDiameter",.002},
                        {"pulleyRadius",a.R},{"pulleyPlane","ZY"},{"pulleySide",1}});
    m.findGeneralizedNodeMutable(rail)->meshParts.append(Obj{{"key","pulleyRoute"},{"element",cable},
        {"radius",a.R},{"plane","ZY"},{"springLength",springLength},{"springSeatOffset",seat},
        {"springFreeLength",.055}});
    auto task=analysis::makeDrivenSimulationTask(1,bistable?"双稳态 · Z 向支座位移":"三折线 · Z 向支座位移");
    auto& o=task.drivenOptions;
    o.driverMode="support";o.returnToStart=true;o.stepCount=count;
    o.solverAlgorithm="damped_newton";o.autoResidualTolerance=false;
    o.maxIterations=100;o.residualTolerance=1.e-5;o.stepTolerance=1.e-13;
    o.startLength=0.;o.endLength=a.span;
    o.drivenSupportRanges.push_back({drive,math::Vector3(0.,0.,a.span),1,count});
    Arr contacts;
    for(int i=0;i<4;++i) {
        Arr points;
        for(const auto& row:a.points) {
            const auto point=row.toArray();
            points.append(Arr{point[0].toDouble()+(i<2?-dx:dx),point[1].toDouble()-dy});
        }
        contacts.append(Obj{{"roller",carriage},{"rail",rail},{"rollerSite",site(carriage,4+i)},
             {"plane","ZY"},{"points",points},{"side",1},{"stiffness",1.e7},{"radius",a.r},{"mu",2*.00903}});
    }
    o.contactOptions={{"profileContacts",contacts},{"pulleys",Arr{Obj{{"elementId",cable},{"radius",a.R},
                                                                  {"side",1},{"plane","ZY"}}}}};
    model=std::move(m);
    return task;
}
} // namespace gt::examples
