#include "analysis/SlidingInterface.h"
#include "analysis/SlidingAssemblyGeometry.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/ProfileContactGeometry.h"
#include "analysis/PulleyCable.h"
#include "analysis/JointDriveTasks.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace gt::analysis::sliding {
namespace {
using Arr = QJsonArray;
using Obj = QJsonObject;
using Vec = std::vector<double>;
using V2 = Eigen::Vector2d;
using gt::math::Vector;
constexpr double g = 9.80665;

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
        if(p["preset"]=="drop_bistable" || p["preset"]=="multistable") {
            for(int i=1;i<n;++i) if(lengths[i]<lengths[i-1] && lengths[i]<=lengths[i+1]) {
                anchor=lengths[i]; break;
            }
        }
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

Obj defaults(const QString& preset) {
    require(QStringList{"trilinear","bistable","drop_bistable","multistable","custom"}.contains(preset),
            "未知滑动界面模板。");
    const bool drop=preset=="drop_bistable" || preset=="multistable";
    Obj p{{"preset",preset},{"mode",drop ? "drop":"cycle"},{"input","force"},{"interpolation","linear"},
          {"points",Arr{Arr{0,0},Arr{50,66.67},Arr{90,66.67},Arr{140,133.33}}},
          {"assembly",preset=="custom"?"simple":"paper"},{"offsetXMm",82},{"offsetYMm",45},
          {"halfSpanMm",135},{"referenceMm",133.5},{"pulleyMm",12},{"rollerMm",6.5},
          {"stiffness",19931},{"designTension",400},{"tension",400},{"mu",.00903},
          {"contactStiffness",4.e7},{"contactDamping",.5},{"samples",501},{"duration",drop?.8:1.},
          {"timeStep",.00005},{"carriageMass",.12},{"hammerMass",1.5},{"heightMm",510},{"speed",0},
          {"impactStiffness",5.e5},{"impactDamping",.3},{"startMm",0}};
    if(preset=="bistable") {
        p["input"]="energy"; p["interpolation"]="spline";
        p["points"]=Arr{Arr{0,4*5./6},Arr{35,2.5},Arr{70,6.25},Arr{105,7*5./6},Arr{140,6.25}};
        p["designTension"]=std::sqrt(2*19931*6.25); p["tension"]=p.value("designTension");
    }
    if(drop) {
        p["input"]="energy"; p["interpolation"]="pchip";
        p["tension"]=200; p["startMm"]=35;
        if(preset=="drop_bistable") {
            // Trial effective plate mass. This is not a measured property.
            p["carriageMass"]=.75; p["duration"]=2.6;
            p["samples"]=251; p["timeStep"]=.0001;
        }
        p["points"]=Arr{Arr{0,3},Arr{35,1},Arr{70,5.8},Arr{105,5.3},Arr{140,20}};
        if(preset=="multistable") {
            Arr points;
            for(int i=0;i<=560;++i) {
                const double u=i*.25;
                points.append(Arr{u,5+.1*u+.30*std::sin(std::numbers::pi*u/5)});
            }
            p["points"]=points; p["samples"]=1401; p["interpolation"]="spline";
            p["tension"]=300; p["startMm"]=16.61;
        }
        double e=Curve(p["points"].toArray(),p["interpolation"].toString())(70);
        p["designTension"]=std::sqrt(2*19931*e);
    }
    return p;
}

// The SI defines spring capacity at half the 55 mm free length. Preserve
// the requested trajectory, and report excursions instead of clipping it.
static void springReport(Obj& data, double peak, bool slack) {
    data["maxSpringCompressionMm"]=peak;
    data["springLimitMm"]=27.5;
    data["cableSlack"]=slack;
    if (peak>27.5 || slack) data["warning"]=QString("%1%2")
        .arg(slack?"行程内出现松索。":"")
        .arg(peak>27.5?QString("单侧弹簧压缩 %1 mm，超过论文上限 27.5 mm。").arg(peak,0,'f',2):QString());
}

Obj profile(const Obj& p) {
    Track a(p);
    Obj data{{"centerMm",a.centers},{"surfaceMm",a.surface},{"target",a.target},
             {"wells",a.wells},{"barriers",a.barriers},{"restLengthM",a.l0}};
    if (p["assembly"]=="paper") {
        double peak=0.;
        bool slack=false;
        for (int i=0;i<int(a.y.size());++i) {
            const double extra=a.length(a.du*i-a.span*.5,a.y[i])-a.l0;
            peak=std::max(peak,500.*extra);
            slack|=extra<=0.;
        }
        springReport(data,peak,slack);
    }
    return data;
}

AnalysisTask build(const Obj& p, model::GuiModel& model) {
    using namespace gt::model;
    using V=QVector3D;
    Track a(p);
    GuiModel m;
    const bool full=p["assembly"]=="paper";
    const double dx=full?.001*positive(p,"offsetXMm"):0.,dy=full?.001*positive(p,"offsetYMm"):0.;
    require(!p.contains("assembly") || full || p["assembly"]=="simple","未知机构模型。");
    const bool drop=p["mode"]=="drop", quasi=p["mode"]=="cycle";
    require(drop || quasi || p["mode"]=="drive","未知加载方式。");
    double mass=positive(p,"carriageMass"),duration=positive(p,"duration"),dt=positive(p,"timeStep");
    const double mu=finiteValue(p["mu"]),damping=finiteValue(p["contactDamping"]);
    require(mu>=0 && mu<1 && damping>=0 && damping<=5,"请检查摩擦系数和阻尼比。");
    require(quasi || (duration>=dt && duration/dt<=2.e6),"请将时间步数设置为 1 至 2000000。");
    const double x0=(drop?.001*finiteValue(p["startMm"]):0.)-a.span/2,y0=a.height(x0);
    require(std::abs(x0)<=a.span/2,"初始行程超出轮廓。");
    V init(float(x0),float(y0),0);
    std::vector<V> v;
    std::vector<std::array<int,3>> t;
    auto solid=[&](QString name,const std::vector<V>& pts,double kg,QString color) {
        std::vector<Subnode> pins;
        for(V q:pts) {
            Subnode s;
            s.name=QString("P%1").arg(int(pins.size())+1);
            s.active=true; s.localCoord=q; s.preciseLocalCoord=math::Vector3(q.x(),q.y(),q.z());
            pins.push_back(s);
        }
        int body=m.addMeshSolidNode(name,"Solid body",v,t,pins,kg);
        require(body>0,"实体生成失败。");
        auto* n=m.findGeneralizedNodeMutable(body);
        n->appearance.color=QColor(color);
        n->collision.shape=CollisionProxy::Shape::Disabled;
        v.clear();t.clear();
        return body;
    };
    auto id=[&](int body,int i){return m.findGeneralizedNode(body)->subnodes.at(i).id;};
    auto quad=[&](int i,int j,int k,int l){t.push_back({i,j,k});t.push_back({i,k,l});};
    auto cylinder=[&](V o,double r,double bottom,double top) {
        int base=int(v.size());
        constexpr int n=48;
        for(int j=0;j<n;++j) {
            double angle=j*2*std::numbers::pi/n;
            v.push_back(o+V(r*cos(angle),r*sin(angle),bottom));
            v.push_back(o+V(r*cos(angle),r*sin(angle),top));
            int k=base+2*j,l=base+(2*j+2)%(2*n);
            quad(k,l,l+1,k+1);
        }
        for(int j=1;j<n-1;++j) {
            t.push_back({base,base+2*j+2,base+2*j});
            t.push_back({base+1,base+2*j+1,base+2*j+3});
        }
    };
    int rail=0,c=0;
    if(full) {
        // SI Fig. 3. Rigid I carries two removable plates. Two *offset*
        // axes on rigid II carry a follower on each side of the assembly.
        const double preload=std::max(0.,a.length(x0,y0)-a.l0);
        const double springLength=.055-preload*.5;
        require(springLength>0. && dx>a.span/2+a.r && dy>a.r+a.R,
                "张紧行程或滚轮间距不足，请检查预拉力和滚轮偏距。");
        const auto parts=slidingAssemblyGeometry({a.h,dx,dy,a.R,a.r,springLength,init,a.points});
        auto compound=[&](bool moving,QString label,const std::vector<V>& pins,double kg) {
            Arr ranges;
            QString bodyColor;
            for(const auto& part:parts) {
                if(part.moving!=moving) continue;
                const int first=int(v.size());
                v.insert(v.end(),part.vertices.begin(),part.vertices.end());
                for(const auto& f:part.triangles) t.push_back({first+f[0],first+f[1],first+f[2]});
                bool primary=part.key=="base" || part.key=="carriage";
                if(primary) bodyColor=part.color;
                ranges.append(Obj{{"name",part.name},{"key",part.key},{"color",primary?QString():part.color},
                                  {"first",first},{"count",int(part.vertices.size())}});
            }
            require(!bodyColor.isEmpty(),"装配体缺少主板。");
            int body=solid(label,pins,kg,bodyColor);
            auto* owner=m.findGeneralizedNodeMutable(body);
            owner->meshParts=ranges;
            owner->appearance.metalness=.5;
            owner->appearance.roughness=.34;
            return body;
        };
        rail=compound(false,"刚体 I · 双滑板与张紧组件",{{0,.035f,0},{float(-a.h),0,0},
                                  {float(a.h),0,0},{0,.035f,.012f}},1.);
        require(m.addSupportConstraint("固定锚板",id(rail,0),{true,true,true},{},{true,true,true})>0,"固定导板失败。");
        std::vector<V> pins{init,init+V(.012,0,0),init+V(0,0,.01),init+V(.012,0,.01)};
        for(int side:{-1,1}) for(int z:{1,-1}) pins.push_back(init+V(float(side*dx),float(-dy),z*.018f));
        c=compound(true,"刚体 II · 双轴滚轮与中心滑轮",pins,mass);
        auto* fixed=m.findGeneralizedNodeMutable(rail);
        fixed->subnodes[0].name="基座";
        fixed->subnodes[1].name="张紧端 A";
        fixed->subnodes[2].name="张紧端 B";
        auto* moving=m.findGeneralizedNodeMutable(c);
        moving->subnodes[0].name="滑轮中心 C";
        for(int i=0;i<4;++i)
            moving->subnodes[i+4].name=QString("滚轮 %1 · %2").arg(i/2+1).arg(i%2?"下":"上");
    } else {
        double base=*std::min_element(a.y.begin(),a.y.end())-a.r-.022;
        for(const auto& pt:a.points) {
            auto xy=pt.toArray();
            int j=int(v.size());
            double x=xy[0].toDouble(),y=xy[1].toDouble();
            v.emplace_back(x,y,-.0025);v.emplace_back(x,y,.0025);
            v.emplace_back(x,base,.0025);v.emplace_back(x,base,-.0025);
            if(j) for(int u=0;u<4;u++) quad(j-4+u,j-4+(u+1)%4,j+(u+1)%4,j+u);
        }
        int last=int(v.size())-1;
        quad(3,2,1,0);quad(last-3,last-2,last-1,last);
        rail=solid("工作轮廓 · 固定锚点",{{0,float(base),0},{float(-a.h),0,.011f},
                              {float(a.h),0,.011f},{0,float(base),.002f}},1,"#396BA3");
        require(m.addSupportConstraint("固定导板",id(rail,0),{true,true,true},{},{true,true,true})>0,"固定导板失败。");
        cylinder(init,a.r,-.004,.004);
        cylinder(init,a.R,.008,.014);
        c=solid("随动滚轮与滑轮",{init,init+V(.012,0,0),init+V(0,0,.01),
                          init+V(.012,0,.01),init+V(0,0,.011)},mass,"#FF9D35");
    }
    int guide=0,joint=0;
    if(drop) {
        // Free planar carriage. X is not prescribed during impact, so its
        // two translation coordinates need no extra motor guide or axis.
        require(m.addSupportConstraint("平面导向",id(c,0),{false,false,true},{},{true,true,true})>0,
                "平面导向失败。");
    } else {
        V first=init+V(-.03,0,0);
        guide=m.addTriangleNode("横向导向座",first,first+V(.015,0,0),first+V(0,0,.01),float(mass));
        require(guide>0,"导向座生成失败。");
        m.findGeneralizedNodeMutable(guide)->collision.shape=CollisionProxy::Shape::Disabled;
        require(m.addSupportConstraint("横向导向",id(guide,0),{true,false,true},{},{true,true,true})>0,"导向约束失败。");
        joint=m.addPrismaticConstraint("轴向行程",{id(guide,0),id(guide,1),id(c,0),id(c,1),
                                                   id(guide,2),id(c,2),id(c,3)});
        require(joint>0,"移动副生成失败。");
    }
    QString error;
    int cable=m.addElement("索簧 · 有限半径滑轮",{id(rail,1),id(c,full?0:4),id(rail,2)},1,
                           "Cable",a.k*a.l0,a.l0,0.,0.,&error);
    if(cable<=0) throw std::invalid_argument(error.toStdString());
    if(full) {
        rendering::AssetAppearance wire;
        wire.diameter=.002;
        wire.color=QColor("#D65326");
        wire.metalness=.35;
        m.setElementAppearance(cable,wire);
        m.setLineElementSection(cable,"cable","钢丝绳 Ø2",Obj{{"shape","circular"},{"outerDiameter",.002},{"pulleyRadius",a.R}});
        auto& parts=m.findGeneralizedNodeMutable(rail)->meshParts;
        parts.append(Obj{{"key","pulleyRoute"},{"element",cable},{"radius",a.R},
                         {"springLength",.055-.5*std::max(0.,a.length(x0,y0)-a.l0)}});
    }
    auto task=makeDynamicTask(1,drop?"滑动界面 · 落锤冲击":quasi?"滑动界面 · 准静态循环":"滑动界面 · 位移时程");
    if(full) task.name.replace("滑动界面","双滑板");
    task.options.considerLoads=false;
    task.options.considerSelfWeight=false;
    task.options.includeJointMotors=!drop;
    auto& o=task.dynamicOptions;
    o=DynamicAnalysisOptions{};
    o.analysisType=drop?"impact":"driven";
    o.startFromCurrentState=true; o.useJointMotors=!drop;
    o.rigidBodyContact=true; o.contactStiffness=positive(p,"contactStiffness");
    o.contactDampingRatio=damping; o.autoContactTimeStep=false;
    o.linearSolver="lu"; o.frictionMu=mu;
    o.timeStep=quasi ? duration/(2*a.y.size()-1) : dt;
    o.totalTime=duration;
    o.outputEveryNSteps=quasi ? 1 : std::max(1,int(std::ceil(std::max(duration/1600.,drop?.0002:.001)/dt)));
    Obj cfg=p;
    cfg["rollerSite"]=id(c,0); cfg["rollerBody"]=c; cfg["guideBody"]=guide; cfg["cableId"]=cable;
    cfg["jointId"]=joint; cfg["initialX"]=init.x(); cfg["initialY"]=init.y();
    auto contact=[&](int surface,int wheel,V center,double radius,Arr points,double friction,double K,double ratio) {
        return Obj{{"rail",surface},{"roller",wheel},{"radius",radius},{"points",points},{"side",1},
                   {"center",Arr{center.x(),center.y(),center.z()}},{"mu",friction},{"stiffness",K},{"dampingRatio",ratio}};
    };
    // The identified coefficient is given per interface. Use a single
    // equivalent tangential resistance for the two dissipative interfaces.
    Arr pairs;
    if(full) {
        // k is the measured/selected total guide stiffness. Equal parallel
        // patches share it, and share the resultant dashpot coefficient.
        Arr sites;
        for(int i=0;i<4;++i) {
            int site=id(c,i+4);
            const V center=m.findSubnode(site)->localCoord;
            const V offset=center-init;
            Arr points;
            for(auto row:a.points) {
                auto xy=row.toArray();
                points.append(Arr{xy[0].toDouble()+offset.x(),xy[1].toDouble()+offset.y()});
            }
            pairs.append(contact(rail,c,center,a.r,points,2*mu,.25*o.contactStiffness,.5*damping));
            sites.append(site);
        }
        cfg["rollerSites"]=sites;
    } else {
        pairs.append(contact(rail,c,init,a.r,a.points,2*mu,o.contactStiffness,damping));
    }
    o.robotDynamics={{"pulleys",Arr{Obj{{"elementId",cable},{"radius",a.R},{"side",1}}}},
                     {"tensionOnly",Arr{cable}}};
    if(!drop) {
        Arr points{Arr{0,0,0,0},Arr{duration*.5,a.span,0,0},Arr{duration,0,0,0}};
        o.robotDynamics["jointDrives"]=Arr{Obj{{"jointId",joint},{"mode","ideal"},{"axis","translation"},
                                                {"enabled",true},{"points",points}}};
    } else {
        const double kg=positive(p,"hammerMass"),v0=finiteValue(p["speed"]);
        double speed=v0>0 ? v0 : std::sqrt(2*g*positive(p,"heightMm")*.001);
        double dampingH=finiteValue(p["impactDamping"]);
        require(v0>=0. && dampingH>=0 && dampingH<=5,"请检查落锤速度和冲击阻尼比。");
        double hr=.015;
        V hc=init-V(float((full?dx+.024:a.R)+hr),0,0);
        cylinder(hc,hr,full?-.01:.006,full?.01:.016);
        int hammer=solid("导向落锤 · +X",{hc,hc+V(.01,0,0),hc+V(0,.01,0),hc+V(0,0,.01)},kg,"#C85036");
        require(m.addSupportConstraint("落锤导向",id(hammer,0),{false,true,true},{},{true,true,true})>0,"落锤导向失败。");
        cfg["hammerSite"]=id(hammer,0);cfg["hammerX"]=hc.x();cfg["incidentSpeed"]=speed;
        double hitX=hc.x()+hr;
        pairs.append(contact(c,hammer,hc,hr,Arr{Arr{hitX,y0-.1},Arr{hitX,y0+.1}},0.,
                             positive(p,"impactStiffness"),dampingH));
        for(int sign:{-1,1}) {
            double stop=sign*(a.span/2+a.r);
            pairs.append(contact(rail,c,init,a.r,Arr{Arr{stop,y0-sign*.2},Arr{stop,y0+sign*.2}},
                                 0.,o.contactStiffness,damping));
        }
        o.velocityImpacts.push_back({DynamicVelocityTargetKind::Node,hammer,{1.,0.,0.},speed,0.});
        DynamicLoadCase weight;
        weight.name="落锤重力 · +X";
        weight.duration=duration;
        weight.nodalForces.push_back({double(id(hammer,0)),kg*g,0.,0.});
        o.loadCases.push_back(weight);
    }
    o.robotDynamics["profileContacts"]=pairs;
    o.robotDynamics["slidingInterface"]=cfg;
    model=std::move(m);
    return task;
}


namespace {
ProfileContactGeometry contactSurface(const Track& a) {
    std::vector<V2> points;
    for(const auto& pt:a.points) {
        auto q=pt.toArray();
        points.emplace_back(q[0].toDouble(),q[1].toDouble());
    }
    return ProfileContactGeometry(points,1);
}
}

DynamicAnalysisResult cycle(const SolverTables& tables, const DynamicAnalysisOptions& o) {
    const auto p=o.robotDynamics["slidingInterface"].toObject();
    Track a(p);
    auto surface=contactSurface(a);
    require(tables.bodyRecords.size()==3 && tables.lineElementIds.size()==1 && tables.pulleys.size()==1 &&
            tables.jointMotors.size()==1 && o.analysisType=="driven" &&
            (!o.considerStaticLoads || (tables.loadTable.isZero() && tables.momentLoadTable.isZero())) &&
            !o.considerGroundContact && o.rigidBodyContact && o.loadCases.empty() &&
            o.cableDrives.empty() && !o.considerCableFriction && o.totalTime>0.,
            "准静态循环需要原始的单自由度滑动机构。更改机构或载荷后请使用动力时程。");
    int roller=-1,guide=-1;
    DynamicAnalysisResult out;
    for(const auto& body:tables.bodyRecords) {
        if(body.nodeId==p["rollerBody"].toInt()) roller=body.baseIndex;
        if(body.nodeId==p["guideBody"].toInt()) guide=body.baseIndex;
        for(int i:body.ownedSubnodeIds) out.subnodeToDofBase[i]=body.baseIndex;
    }
    require(roller>=0 && guide>=0 && roller!=guide,"找不到滑动体或导向座。");
    // Project the common CasADi residual and tangent onto the two remaining
    // translations. The prismatic guide enforces y_guide=y_roller+constant.
    const auto sys=CasadiEquilibriumSystemBuilder::build(tables,{p["cableId"].toInt()});
    out.dofNumber=sys.dofNumber; out.unknownNumber=sys.unknownNumber;
    out.constraintNumber=sys.constraintNumber;
    out.equilibriumState=sys.initialGuess;
    out.integratorUsed="quasistatic";
    out.totalSteps=int(a.y.size())*2-1;
    out.requestedTimeStep=out.timeStepUsed=o.totalTime/out.totalSteps;
    out.motorHistory.push_back({p["jointId"].toInt(),"准静态循环","translation",{},"ideal"});
    const double K=positive(p,"contactStiffness"),mu=finiteValue(p["mu"]);
    const auto profiles=o.robotDynamics["profileContacts"].toArray();
    const int patches=p["assembly"]=="paper"?4:1;
    require(profiles.size()==patches,"准静态工况的轨道数量不匹配。");
    const double x0=p["initialX"].toDouble(), y0=p["initialY"].toDouble();
    require(mu>=0. && mu<1. && std::abs(x0+a.span/2)<1.e-6 && std::abs(y0-a.y.front())<1.e-6,
            "无效的准静态初始条件。");
    for(int j=0;j<=out.totalSteps;++j) {
        bool forward=j<int(a.y.size());
        int index=forward ? j : out.totalSteps-j;
        const double friction=forward?mu:-mu;
        double x=a.du*index-a.span/2,y=a.y[index];
        Vector q=sys.initialGuess;
        DynamicStepState state;
        state.index=j;state.time=j*out.timeStepUsed;
        double force=0.;
        for(int it=1;it<=30;++it) {
            q[roller]=sys.initialGuess[roller]+x-x0;
            q[roller+1]=sys.initialGuess[roller+1]+y-y0;
            q[guide+1]=sys.initialGuess[guide+1]+y-y0;
            auto hit=surface.closest(V2(x,y),a.r);
            V2 n=hit.normal,t(n.y(),-n.x());
            require(hit.front && n.y()>.01,"轮廓失去有效法向，请检查滚轮半径与工作面。");
            const Vector r=sys.residualFunction(q);
            V2 grad(r[roller],r[roller+1]+r[guide+1]);
            // Two sliding interfaces: mu times the normal reaction at
            // the guide plus mu times the normal component of cable force.
            double N=K*std::max(0.,-hit.gap);
            double drag=friction*(N+std::max(0.,grad.dot(n)));
            V2 applied=grad-N*n+drag*t;
            force=applied.x();
            state.residualNorm=std::abs(applied.y());state.newtonIterations=it;
            if(state.residualNorm<1.e-6) {
                // In pure translation all four congruent tracks have the same
                // gap and normal. The reduced equilibrium is their exact sum.
                const V2 reaction=(N*n-drag*t)/patches;
                for(int i=0;i<patches;++i) {
                    const auto patch=profiles.at(i).toObject();
                    state.frameForces.push_back({FrameForce::Kind::Surface,patch["roller"].toInt(),
                        patch["rail"].toInt(),i,math::Vector3(reaction.x(),reaction.y(),0.),N/patches});
                }
                state.converged=true;
                break;
            }
            auto J=sys.jacobianFunction(q);
            auto dy=[&](int row){return J(row,roller+1)+J(row,guide+1);};
            V2 dg(dy(roller),dy(roller+1)+dy(guide+1));
            V2 dn=hit.normalDerivative(a.r)*t.y()*t;
            double dN=-K*n.y(); // active-side derivative at first contact
            double dDrag=friction*(dN+(grad.dot(n)>0?dg.dot(n)+grad.dot(dn):0.));
            double tangent=dg.y()-dN*n.y()-N*dn.y()+dDrag*t.y()-drag*dn.x();
            require(std::isfinite(tangent) && tangent>0.,"准静态法向切线失稳。");
            y-=std::clamp(applied.y()/tangent,-.2*a.r,.2*a.r);
        }
        require(state.converged,"准静态接触未收敛，请检查轮廓、预拉力与接触刚度。");
        state.displacement=q.head(sys.dofNumber);
        state.velocity=Vector::Zero(sys.dofNumber); state.acceleration=state.velocity;
        if(o.storeDeformedNodeTables) {
            state.nodeTable=tables.nodeTable;
            state.nodeTable.middleCols(1,3)=sys.coordinateFunction(state.displacement);
        }
        double u=index*a.du;
        out.motorHistory[0].samples.push_back({state.time,u,u,0.,0.,force,0.});
        out.steps.push_back(std::move(state));out.completedSteps=j;
        if(o.progressCallback) {
            DynamicAnalysisProgress evt;
            evt.stageKey="timestep";evt.step=j;evt.totalSteps=out.totalSteps;
            evt.time=j*out.timeStepUsed;evt.progress=double(j)/out.totalSteps;
            if(!o.progressCallback(evt)) return out;
        }
    }
    out.completed=true;
    return out;
}


Obj results(const AnalysisTask& task) {
    const auto p=task.dynamicOptions.robotDynamics["slidingInterface"].toObject();
    if(!task.hasResult || p.isEmpty()) return {};
    Track a(p);
    auto surface=contactSurface(a);
    const auto& steps=task.staticResult.steps;
    require(!steps.empty(),"没有可用的结构帧。");
    int count=int(steps.size());
    const bool drop=p["mode"]=="drop",quasi=p["mode"]=="cycle";
    const auto& motors=task.dynamicResult.motorHistory;
    require(drop || (!motors.empty() && motors.front().samples.size()==steps.size()),"反力历史与变形帧不匹配。");
    Obj data{{"wells",a.wells},{"barriers",a.barriers},{"mode",p["mode"]},
             {"completed",task.dynamicResult.completed},{"restLengthM",a.l0}};
    Arr rows;
    Arr cols=drop ? Arr{"时间 (s)","落锤位移 (mm)","滑座位移 (mm)","行程 (mm)","索力 (N)","弹性能 (J)",
                        "法向弹力 (N)","摩擦功估计 (J)","压入量 (mm)","轮心高度 (mm)"}
                  : Arr{"行程 (mm)","轴向反力 (N)","索力 (N)","弹性能 (J)","法向弹力 (N)",
                        "压入量 (mm)","轮心高度 (mm)","目标力 (N)",quasi?"伪时间 (s)":"时间 (s)","外力功 (J)"};
    double maxGap=0.,work=0.,previousForce=0.,previousN=0.,friction=0.,previousU=0.;
    Vec hammer,travel,frictionWork,stored,times;
    V2 prev=V2::Zero();
    for(int j=0;j<count;++j) {
        const auto& s=steps[j];
        const auto& sites=s.formFindingResult.solvedSubnodeCoords;
        auto q=sites.at(p["rollerSite"].toInt());
        V2 center=q.head<2>();
        auto hit=surface.closest(center,a.r);
        double gap=std::max(0.,-hit.gap),normal=gap*p["contactStiffness"].toDouble();
        maxGap=std::max(maxGap,gap);
        double u=q.x()+a.span/2;
        double tension=a.k*std::max(0.,a.length(q.x(),q.y())-a.l0),E=.5*tension*tension/a.k;
        if(drop) {
            double h=sites.at(p["hammerSite"].toInt()).x()-p["hammerX"].toDouble();
            if(j) {
                V2 t(hit.normal.y(),-hit.normal.x());
                friction+=p["mu"].toDouble()*(normal+previousN)*std::abs((center-prev).dot(t));
            }
            previousN=normal;prev=center;
            hammer.push_back(h); travel.push_back(q.x()-p["initialX"].toDouble());
            stored.push_back(E); frictionWork.push_back(friction);times.push_back(s.loadFactor);
            rows.append(Arr{s.loadFactor,h*1000,travel.back()*1000,u*1000,tension,E,normal,friction,
                            1000*gap,q.y()*1000});
        } else {
            double force=motors[0].samples[j][5];
            if(j) work+=.5*(force+previousForce)*(u-previousU);
            previousForce=force;previousU=u;
            int i=std::clamp(int(std::round(u/a.du)),0,int(a.y.size())-1);
            rows.append(Arr{u*1000,force,tension,E,normal,gap*1000,q.y()*1000,
                            a.target[i].toArray()[1],s.loadFactor,work});
        }
    }
    if(p["assembly"]=="paper") {
        double peak=0.;
        bool slack=false;
        cols.append("单侧弹簧压缩量 (mm)");
        cols.append("单侧弹簧长度 (mm)");
        for(int i=0;i<rows.size();++i) {
            Arr row=rows.at(i).toArray();
            const double delta=row.at(drop?4:2).toDouble()*500./a.k;
            row.append(delta);row.append(55.-delta);rows[i]=row;
            peak=std::max(peak,delta);
            slack|=delta<=0.;
        }
        springReport(data,peak,slack);
    }
    data["peakIndentationMm"]=maxGap*1000;
    data["columns"]=cols;
    data["rows"]=rows;
    if(!drop) {
        data["workJ"]=work;
        data["summary"]=QString("%1  ·  %2 个势阱  ·  外力功 %3 J  ·  最大压入 %4 mm")
            .arg(quasi?"准静态循环":"动力时程").arg(a.wells.size()).arg(work,0,'f',4).arg(maxGap*1000,0,'f',4);
        if(data.contains("warning")) data["summary"]=data["summary"].toString()+"\n"+data["warning"].toString();
        return data;
    }

    // Match the high-speed footage definition: first rebound apex above the
    // median resting position. Only accept a reversal that survives chatter.
    int peak=int(std::max_element(hammer.begin(),hammer.end())-hammer.begin());
    int apex=peak;
    for(int i=1;i<count;++i) {
        if(hammer[i]>hammer[peak] || i==1) peak=i;
        if(hammer[peak]-hammer[i]>.00015) { apex=i; break; }
        apex=peak;
    }
    bool turned=apex>peak,observed=false;
    if(turned) for(int i=apex;i<count;++i) {
        if(hammer[i]<hammer[apex]) apex=i;
        if(hammer[i]-hammer[apex]>.00015) {observed=true;break;}
    }
    auto medianTail=[&](const Vec& values) {
        int i=int(std::lower_bound(times.begin(),times.end(),times.back()-20./239.76)-times.begin());
        Vec v(values.begin()+i,values.end());
        std::sort(v.begin(),v.end());
        return (v[(v.size()-1)/2]+v[v.size()/2])*.5;
    };
    double finalPlate=medianTail(travel),rest=medianTail(hammer);
    double peakPlate=*std::max_element(travel.begin(),travel.begin()+apex+1);
    double speed=p["incidentSpeed"].toDouble(),mass=p["hammerMass"].toDouble();
    double input=mass*(.5*speed*speed+g*rest);
    double height=turned ? std::max(0.,rest-hammer[apex]):0.;
    double rebound=mass*g*height,elastic=stored[apex]-stored[0];
    auto nearest=[&](double x) {
        int best=-1;
        double dist=1.e99;
        for(int i=0;i<a.wells.size();++i) {
            double d=std::abs(a.wells[i].toArray()[0].toDouble()-x);
            if(d<dist){dist=d;best=i;}
        }
        return best;
    };
    double start=p["startMm"].toDouble();
    int crossed=nearest(start+1000*finalPlate)-nearest(start);
    int tail=int(std::lower_bound(times.begin(),times.end(),times.back()-.05)-times.begin());
    auto range=std::minmax_element(hammer.begin()+tail,hammer.end());
    bool settled=times.back()>.05 && *range.second-*range.first<.001;
    data["statesCrossed"]=crossed;
    data["finalTravelMm"]=1000*finalPlate;
    data["compressionMm"]=peakPlate*1000;
    data["reboundMm"]=1000*height;data["apexObserved"]=observed;
    data["settled"]=settled;data["apexTime"]=times[apex];
    data["incidentSpeed"]=speed;data["inputEnergyJ"]=input;
    data["elasticStorageJ"]=elastic;data["reboundEnergyJ"]=rebound;
    data["frictionWorkEstimateJ"]=frictionWork[apex];
    data["residualJ"]=input-rebound-elastic-frictionWork[apex];
    data["summary"]=QString("压缩 %1 mm  ·  回弹 %2 mm  ·  跨越 %3 个势阱  ·  储能 %4 J%5")
        .arg(peakPlate*1000,0,'f',2).arg(1000*height,0,'f',2).arg(crossed).arg(elastic,0,'f',3)
        .arg(!settled ? "  ·  末段未稳定，请延长时程" : !observed ? "  ·  未辨识完整回弹" : "");
    data["summary"]=data["summary"].toString()+
        QString("\n输入 %1 J  ·  摩擦功估计 %2 J  ·  回弹能 %3 J  ·  余项 %4 J")
            .arg(input,0,'f',3).arg(frictionWork[apex],0,'f',3).arg(rebound,0,'f',3)
            .arg(input-rebound-elastic-frictionWork[apex],0,'f',3);
    if(data.contains("warning")) data["summary"]=data["summary"].toString()+"\n"+data["warning"].toString();
    return data;
}

} // namespace gt::analysis::sliding