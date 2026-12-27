#include "RollerGuide.h"
#include "model/ModelContact.h"
#include "model/FaceSelection.h"
#include "model/AxialSpring.h"
#include "GuideAssemblyGeometry.h"
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/PulleyCable.h"
#include <cmath>
#include <stdexcept>
#include <algorithm>

namespace gt::geometry {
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


QJsonObject guideDefaults(bool bistable) {
    const int trackSamples=1001;
    Obj target{{"halfSpanMm",135},{"referenceMm",133.5},{"pulleyMm",12},{"rollerMm",6.5},
               {"stiffness",19931},{"designTension",400},{"tension",bistable?500:400},{"samples",trackSamples},
               {"interpolation",bistable?"spline":"linear"},{"input",bistable?"energy":"force"}};
    target["points"]=bistable ? Arr{Arr{0,4*5./6},Arr{35,2.5},Arr{70,6.25},Arr{105,7*5./6},Arr{140,6.25}}
                              : Arr{Arr{0,0},Arr{50,66.67},Arr{90,66.67},Arr{140,133.33}};
    target["contactK"]=1.e7;target["mu"]=.01806;
    target["cableEA"]=1.e8;
    target["springKA"]=0.;target["springKB"]=0.; // auto, from measured series compliance
    target["endMass"]=.03;target["springMass"]=.052;
    target["upperMass"]=.639728;target["lowerMass"]=.690958;
    target["initialTravelMm"]=0.;target["autoContacts"]=true;target["contactMode"]="surface";
    target["downward"]=true;target["stepCount"]=1001;
    target["fixedDofs"]=Arr{true,true,true,true,true,true};
    target["driveDofs"]=Arr{true,false,true,true,true,true};
    return target;
}

analysis::AnalysisTask buildGuide(model::GuiModel& model,const Obj& target) {
    using namespace gt::model;
    using V=QVector3D;
    const int count=target["stepCount"].toInt();
    require(count>=2 && count<=10001,"单程步数应在 2 到 10001 之间。");
    const double sign=target["downward"].toBool(true)?-1.:1.;
    const double contactK=positive(target,"contactK"),mu=finiteValue(target["mu"]);
    require(mu>=0.,"摩擦系数不能为负。");
    const Track a(target);
    Arr track;
    // Reverse both potential and contact geometry. Keep world Z increasing
    // in the profile array so the working normal and pulley wrap stay +Y.
    for(int k=0;k<int(a.points.size());++k) {
        const auto point=a.points.at(sign>0?k:a.points.size()-1-k).toArray();
        track.append(Arr{sign*point[0].toDouble(),point[1]});
    }
    constexpr double dx=gt::analysis::sliding::upper1010::dx,dy=gt::analysis::sliding::upper1010::dy;
    constexpr double seat=.011071067811865476;
    const double start=target.contains("initialTravelMm")?finiteValue(target["initialTravelMm"])*.001:0.;
    require(start>=0. && start<a.span,"起始行程应在轮廓范围内，且小于终点。");
    const double x0=sign*(start-a.span*.5),y0=a.height(start-a.span*.5);
    V init(float(x0),float(y0),0);
    GuiModel m;
    // Ordered ZY plane: drive direction is independent of CAD orientation. This proper rotation
    // preserves the CAD triangle orientation and the sign of the cable wrap.
    const auto rotate=[](const V& p){return V(-p.z(),p.y(),p.x());};
    // Sizing only. In analysis both compression plates are free prismatic
    // bodies, independent of the actual displacement/tension of the cable.
    constexpr double free=.055;
    const double EA=positive(target,"cableEA"), T=positive(target,"tension");
    const double springMass=finiteValue(target["springMass"]);
    require(springMass>=0.,"压簧质量不能为负。");
    const double midLength=a.length(0.,a.height(0.))+2.*(seat+free);
    const double autoCompliance=1./a.k-(midLength-T/a.k)/EA;
    double k[2]={finiteValue(target["springKA"]),finiteValue(target["springKB"])};
    require(k[0]>=0. && k[1]>=0.,"压簧刚度不能为负。");
    if(k[0]==0. || k[1]==0.) {
        require(autoCompliance>0.,"钢索柔度超过组件实测柔度，请提高 EA 或指定两端刚度。");
        for(int i=0;i<2;++i) if(!k[i]) k[i]=2./autoCompliance;
    }
    const double compliance=1./k[0]+1./k[1];
    const double ropeL=(midLength-T*compliance)/(1.+T/EA);
    require(ropeL>0.,"预拉力过高，钢索原长非正。");
    const double initForce=(a.length(x0,y0)+2.*(seat+free)-ropeL)/(compliance+ropeL/EA);
    require(initForce>0.,"初始状态钢索松弛，请提高预拉力。");
    const double lengths[2]={free-initForce/k[0],free-initForce/k[1]};
    require(std::min(lengths[0],lengths[1])>.018,"初始压缩超出张紧螺杆的几何行程。");
    const auto meshes=gt::analysis::sliding::slidingAssemblyGeometry(
        {a.h,dx,dy,a.R,a.r,lengths[0],init,track,target["cadDirectory"].toString(),target["upperFile"].toString(),target["lowerFile"].toString(),lengths[1]});
    auto compound=[&](bool moving,QString label,const std::vector<V>& pins,QString screw=QString(),
                      const std::vector<math::Vector3>& precise={}) {
        std::vector<V> xyz;
        std::vector<std::array<int,3>> triangles;
        Arr ranges;
        QString bodyColor;
        for(const auto& part:meshes) {
            if(screw.isEmpty() ? (part.moving!=moving || part.key.startsWith("screw")) : part.key!=screw) continue;
            const int first=int(xyz.size());
            for(auto point:part.vertices) xyz.push_back(rotate(point));
            for(const auto& f:part.triangles) triangles.push_back({first+f[0],first+f[1],first+f[2]});
            const bool primary=!screw.isEmpty() || part.key=="base" || part.key=="carriage";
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
            if(!precise.empty()) s.preciseLocalCoord=precise.at(sites.size());
            sites.push_back(s);
        }
        // Nominal mass of bare aluminium CAD part. Weight and inertia are
        // inactive for the quasi-static support task.
        int body=m.addMeshSolidNode(label,"Solid body",xyz,triangles,sites,positive(target,!screw.isEmpty()?"endMass":moving?"upperMass":"lowerMass"));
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
    fixed->subnodes[1].name="导索孔 A";fixed->subnodes[2].name="导索孔 B";
    fixed->subnodes[1].preciseLocalCoord.z()=-a.h;
    fixed->subnodes[2].preciseLocalCoord.z()=a.h;
    auto* moving=m.findGeneralizedNodeMutable(carriage);
    // Do not quantize the pulley centre to the display mesh precision.
    // With EA=1e8 N a few nanometres already shift the initial preload.
    moving->subnodes[0].preciseLocalCoord=math::Vector3(0.,y0,x0);
    moving->subnodes[0].name="滑轮中心 C";
    for(int i=0;i<4;++i) moving->subnodes[i+4].name=QString("滚轮 %1 · %2").arg(i/2+1).arg(i%2?"+X":"−X");
    auto site=[&](int body,int i){return m.findGeneralizedNode(body)->subnodes.at(i).id;};
    auto support=[&](int body,QString name,const char* key) {
        const auto flags=target[key].toArray();
        require(flags.size()==6 && std::all_of(flags.begin(),flags.end(),[](auto x){return x.isBool();}),
                "每个支座需要六项自由度设置。");
        auto axes=[&](int i){return std::array<bool,3>{flags[i].toBool(),flags[i+1].toBool(),flags[i+2].toBool()};};
        return m.addSupportConstraint(name,site(body,0),axes(0),{},axes(3));
    };
    require(target["driveDofs"].toArray().at(2).toBool(),"驱动支座需要约束 Z 向位移。");
    require(support(rail,"底座支座","fixedDofs")>0,"固定支座失败");
    const int drive=support(carriage,"Z 向加载","driveDofs");
    require(drive>0,"加载支座失败");
    QString error;
    int seats[2],ends[2];
    for (int i : {0,1}) {
        const float side=i?1.f:-1.f;
        const QString suffix=i?" B":" A";
        // Mesh vertices are single precision. Construct both frames directly
        // in double precision to avoid incompatibility in the parallel guides.
        using P=math::Vector3;
        const P origin(0.,0.,side*a.h),axis=P(0.,-1.,side).normalized();
        const P plate=origin+axis*seat,tip=plate+axis*lengths[i];
        const P along=axis*.015,across(-.012,0.,0.);
        auto addFixed=[&](QString name,const P& p) {
            const int id=m.addSubnodeToGeneralizedNode(rail,name+suffix,p,&error);
            if(id<=0) throw std::invalid_argument(error.toStdString());
            return id;
        };
        seats[i]=addFixed("压簧座",plate);
        const int guide=addFixed("导向参考",origin+across);
        std::vector<P> refs{tip,tip+along,tip+across,tip+across+along};
        std::vector<V> sites;
        for(const auto& p:refs) sites.emplace_back(float(p.z()),float(p.y()),float(-p.x()));
        const int body=compound(false,"张紧螺杆与压盘"+suffix,sites,i?"screwR":"screwL",refs);
        ends[i]=site(body,0);
        m.findGeneralizedNodeMutable(body)->subnodes[0].name=i?"索端 E":"索端 D";
        require(m.addPrismaticConstraint("压盘导向"+suffix,{site(rail,1+i),seats[i],ends[i],site(body,1),
                                                   guide,site(body,2),site(body,3)})>0,"压盘导向创建失败。");
    }
    // Reacquire both pointers after appending the two sliding bodies.
    fixed=m.findGeneralizedNodeMutable(rail);
    moving=m.findGeneralizedNodeMutable(carriage);
    int cable=m.addElement("张紧索 D–A–C–B–E",{ends[0],site(rail,1),site(carriage,0),site(rail,2),ends[1]},1,
                           "Cable",EA,ropeL,0.,0.,&error);
    if(cable<=0) throw std::invalid_argument(error.toStdString());
    rendering::AssetAppearance wire;
    wire.diameter=.002; wire.color=QColor("#D65326"); wire.metalness=.35;
    m.setElementAppearance(cable,wire);
    m.setLineElementSection(cable,"cable","钢丝绳 Ø2",Obj{{"shape","circular"},{"outerDiameter",.002},
                        {"pulleyRadius",a.R},{"pulleyPlane","ZY"},{"pulleySide",1}});
    for(int i:{0,1}) {
        const int id=setAxialSpring(m,0,i?"压簧 B":"压簧 A",seats[i],ends[i],
            Obj{{"mode","compression"},{"freeLength",free},{"stiffness",k[i]},{"mass",springMass},
                {"coilDiameter",.035},{"wireDiameter",.0027},{"wireWidth",.0042},{"turns",6}},&error);
        if(id<=0) throw std::invalid_argument(error.toStdString());
        auto style=m.findElement(id)->appearance;
        style.color=QColor("#F5CF26");
        m.setElementAppearance(id,style);
    }
    auto task=analysis::makeDrivenSimulationTask(1,target["input"]=="energy"?"能量曲线 · Z 向支座位移":"滚轮导轨 · Z 向支座位移");
    auto& o=task.drivenOptions;
    o.driverMode="support";o.returnToStart=true;o.stepCount=count;
    o.solverAlgorithm="damped_newton";o.autoResidualTolerance=false;
    o.maxIterations=100;o.residualTolerance=1.e-5;o.stepTolerance=1.e-13;
    o.startLength=0.;o.endLength=a.span-start;
    o.drivenSupportRanges.push_back({drive,math::Vector3(0.,0.,sign*(a.span-start)),1,count});
    Arr contacts;
    // Tag each active strip, including its exact section before the common
    // end relief. Face selection can then reconstruct the full curve even
    // when the displayed mesh is coarser than the design samples.
    for(int i=0;i<4;++i) {
        const double offset=i<2?-dx:dx;
        Arr points;
        for(const auto& row:track) {
            const auto point=row.toArray();
            points.append(Arr{point[0].toDouble()+offset,point[1].toDouble()-dy});
        }
        auto tag=[&](GeneralizedNode* body,const QString& name,bool wheel) {
            for(int j=0;j<body->meshParts.size();++j) {
                auto part=body->meshParts.at(j).toObject();
                if(part["key"]!=name) continue;
                const int begin=part["first"].toInt(),end=begin+part["count"].toInt();
                Arr faces;
                float edge=-1.f;
                for(int v=begin;v<end;++v) edge=std::max(edge,body->meshVertices[v].y());
                const auto center=moving->subnodes[4+i].localCoord;
                for(int t=0;t<int(body->meshFaces.size());++t) {
                    const auto f=body->meshFaces[t];
                    if(f[0]<begin || f[0]>=end) continue;
                    const auto p=body->meshVertices[f[0]],q=body->meshVertices[f[1]],r=body->meshVertices[f[2]];
                    const auto mid=(p+q+r)/3.f;
                    if(wheel) {
                        if(std::abs(mid.x()-center.x())>.004) continue;
                        auto radial=[&](V u){return std::hypot(u.y()-center.y(),u.z()-center.z());};
                        if(std::min({radial(p),radial(q),radial(r)})<a.r-1.e-6) continue;
                    } else {
                        auto n=V::crossProduct(q-p,r-p);
                        if(n.y()<=0 || std::abs(n.x())>1.e-5*n.length() || mid.y()<.059 ||
                           mid.y()>edge-.0001f || mid.z()*offset<0 ||
                           mid.z()<points.first().toArray()[0].toDouble()-.0002 ||
                           mid.z()>points.last().toArray()[0].toDouble()+.0002) continue;
                    }
                    faces.append(t);
                }
                require(!faces.empty(),"无法确定滚轮或导板工作面。");
                Obj meta{{"plane","ZY"},{"triangles",faces},{"name",QString("工作面 %1").arg(i+1)}};
                if(wheel) {
                    meta["center"]=Arr{center.x(),center.y(),center.z()};meta["radius"]=a.r;
                    meta["kind"]="cylinder";
                } else {
                    meta["points"]=points;meta["side"]=1;meta["kind"]="profile";
                }
                auto surfaces=part["contactFaces"].toArray();
                surfaces.append(meta);part["contactFaces"]=surfaces;
                part["referenceMesh"]=faceGeometryKey(*body);body->meshParts[j]=part;
                return faces.at(faces.size()/2).toInt();
            }
            throw std::invalid_argument("装配缺少工作面。");
        };
        const int master=tag(fixed,i%2?"plateBottom":"plateTop",false);
        const int slave=tag(moving,i<2?"rollerL":"rollerR",true);
        const auto mode=target["contactMode"].toString("surface");
        if(mode=="surface") contacts.append(surfaceFromFaces(m,rail,master,carriage,slave,contactK,mu));
        else if(mode=="analytic") contacts.append(contactFromFaces(m,rail,master,carriage,slave,"ZY",false,contactK,mu));
        else throw std::invalid_argument("contactMode must be surface or analytic.");
    }
    Obj contact={{"profileContacts",target["autoContacts"].toBool(true)?contacts:Arr()},{"pulleys",Arr{Obj{{"elementId",cable},{"radius",a.R},
                                                                  {"side",1},{"plane","ZY"}}}}};
    if (!setModelContactOptions(m,contact,&error,false))
        throw std::invalid_argument(error.toStdString());
    model=std::move(m);
    return task;
}
} // namespace gt::geometry
