#include "model/AxialSpring.h"
#include "model/AxialSpringPotential.h"
#include <algorithm>
#include <cmath>

namespace gt::model {
using Obj=QJsonObject;
Obj defaultSpringSettings(double length) {
    return {{"mode","bilateral"},{"stiffness",1000.},{"freeLength",length},{"damping",0.},
            {"mass",0.},{"solidLength",0.},{"stopStiffness",0.},{"coilDiameter",.2*length},
            {"wireDiameter",.02*length},{"turns",6},{"curve",QJsonArray{}}};
}
Obj springSettings(const Element& e) {
    if(!isAxialSpring(e)) return {};
    auto settings=e.sectionParameters;
    settings["freeLength"]=e.restLength;
    return settings;
}

QString validateSpringSettings(const Obj& s) {
    const QString mode=s.value("mode").toString("bilateral");
    if((s.contains("mode") && !s["mode"].isString()) || !QStringList{"bilateral","tension","compression","damper"}.contains(mode))
        return "弹簧模式无效。";
    for(auto it=s.begin();it!=s.end();++it) {
        if(it.key()=="mode" || it.key()=="curve") continue;
        if(!QStringList{"stiffness","freeLength","damping","mass","solidLength","stopStiffness",
                        "coilDiameter","wireDiameter","wireWidth","turns"}.contains(it.key()))
            return "未知弹簧参数 "+it.key();
        if(!it.value().isDouble() || !std::isfinite(it.value().toDouble()) || it.value().toDouble()<0.)
            return it.key()+" 需要非负有限数值。";
    }
    const double L=s["freeLength"].toDouble(),solid=s["solidLength"].toDouble();
    if(!(L>1.e-10)) return "自由长度必须为正。";
    if(solid>=L || (solid>0. && !(s["stopStiffness"].toDouble()>0.)))
        return "压并长度应小于自由长度，启用压并限位时限位刚度须为正。";
    const double coil=s.value("coilDiameter").toDouble(.2*L);
    const double wire=s.value("wireDiameter").toDouble(.02*L);
    if(!(coil>wire && wire>0.) || (s.value("wireWidth").toDouble()>=coil))
        return "请检查线圈外径和簧丝尺寸。";
    if(s.contains("turns") && (s["turns"].toInt()<1 || s["turns"].toInt()>500))
        return "圈数应为 1 至 500 的整数。";
    if(s.contains("curve") && !s["curve"].isArray()) return "弹簧曲线必须是两列数值。";
    const auto curve=s["curve"].toArray();
    if(mode=="damper") {
        if(!(s["damping"].toDouble()>0.) || solid>0. || !curve.isEmpty())
            return "纯阻尼器的阻尼系数应大于零，不能设置弹性曲线或压并限位。";
    } else if(curve.isEmpty()) {
        if(!(s["stiffness"].toDouble()>0.)) return "请设置正刚度或输入非线性曲线。";
    } else {
        if(curve.size()<2 || curve.size()>10001) return "力–伸长曲线需要 2 至 10001 个点。";
        bool zero=false;
        double previous=-std::numeric_limits<double>::infinity();
        for(auto raw:curve) {
            const auto p=raw.toArray();
            if(p.size()!=2 || !p[0].isDouble() || !p[1].isDouble() ||
               !std::isfinite(p[0].toDouble()) || !std::isfinite(p[1].toDouble()))
                return "力–伸长曲线的每行应包含两个有限数值。";
            const double x=p[0].toDouble(),y=p[1].toDouble();
            if(!(x>previous)) return "曲线横坐标应严格递增。";
            if(x==0. && y==0.) zero=true;
            if((mode=="tension" && (x<0. || y<0.)) || (mode=="compression" && (x>0. || y>0.)))
                return "拉簧曲线取正伸长和正力，压簧曲线取负伸长和负力。";
            previous=x;
        }
        if(!zero) return "力–伸长曲线需要包含原点 (0, 0)。";
        if((mode=="compression" && curve[0].toArray()[1].toDouble()>curve[1].toArray()[1].toDouble()) ||
           (mode=="tension" && curve.last().toArray()[1].toDouble()<curve[curve.size()-2].toArray()[1].toDouble()))
            return "单向弹簧向外延伸的末段斜率应非负，避免外推后反向受力。";
    }
    return {};
}

int setAxialSpring(GuiModel& model,int id,const QString& name,int a,int b,const Obj& input,QString* error) {
    if(error) error->clear();
    auto fail=[&](const QString& message){if(error)*error=message;return 0;};
    const auto* p=model.findSubnode(a);const auto* q=model.findSubnode(b);
    if(!p || !q || a==b) return fail("请选择两个不同的有效节点。");
    const double L=(p->preciseLocalCoord-q->preciseLocalCoord).norm();
    if(!(L>1.e-10) || !std::isfinite(L)) return fail("弹簧端点不能重合。");
    auto* existing=id?model.findElementMutable(id):nullptr;
    if(id && (!existing || !isAxialSpring(*existing))) return fail("找不到指定的弹簧单元。");
    const double free=input.value("freeLength").toDouble(existing?existing->restLength:L);
    Obj s=existing?springSettings(*existing):defaultSpringSettings(free);
    for(auto it=input.begin();it!=input.end();++it) s[it.key()]=it.value();
    auto message=validateSpringSettings(s);
    if(!message.isEmpty()) return fail(message);
    if(s["mode"]=="damper") s["stiffness"]=0.;
    // Preserve the line table layout and IDs. The actual constitutive law
    // always comes from this spring, never from a fictitious section area.
    double k=s["stiffness"].toDouble();
    if(!s["curve"].toArray().empty()) {
        k=0.;
        for(auto r:s["curve"].toArray()) {
            auto point=r.toArray();double x=point[0].toDouble();
            if(x!=0.) k=std::max(k,std::abs(point[1].toDouble()/x));
        }
    }
    if(!std::isfinite(k*free)) return fail("弹簧参数溢出。");
    if(!existing) {
        id=model.addElement(name,{a,b},1,"Spring",k*free,free,0.,0.,error);
        if(id<=0) return 0;
        existing=model.findElementMutable(id);
        existing->appearance.color=QColor("#E9AD39");
        existing->appearance.metalness=.42;
    }
    existing->name=name.trimmed().isEmpty() ? QString("弹簧 %1").arg(id) : name;
    existing->subnodeIds={a,b};
    existing->analysisType=1;
    existing->forceValue=0.;
    existing->restLength=free;
    existing->stiffness=k*free;
    existing->density=existing->area=existing->rhoOverE=0.;
    existing->sectionLibraryKind="spring";
    existing->sectionName="轴向弹簧";
    existing->sectionParameters=s;
    model.activateReferencedSubnodes({a,b});
    model.clearSolutionGuess();
    model.syncSelfWeightLoads();
    return id;
}

double springEnergy(const Obj& s,double length) {
    return axialSpringPotential(s,length,s["freeLength"].toDouble());
}
double springForce(const Obj& s,double length) {
    const auto mode=s["mode"].toString();
    if(mode=="damper") return 0.;
    const double x=length-s["freeLength"].toDouble();
    double f=0.;
    if(!((mode=="tension" && x<=0.) || (mode=="compression" && x>=0.))) {
        auto curve=s["curve"].toArray();
        if(curve.isEmpty()) f=s["stiffness"].toDouble()*x;
        else {
            int j=1;
            while(j+1<curve.size() && x>curve.at(j).toArray().at(0).toDouble()) ++j;
            auto a=curve.at(j-1).toArray(),b=curve.at(j).toArray();
            f=a[1].toDouble()+(x-a[0].toDouble())*(b[1].toDouble()-a[1].toDouble())/(b[0].toDouble()-a[0].toDouble());
        }
    }
    return f-s["stopStiffness"].toDouble()*std::max(0.,s["solidLength"].toDouble()-length);
}
double springViscousForce(const Obj& s,double length,double rate) {
    const auto mode=s["mode"].toString();
    const double L=s["freeLength"].toDouble();
    if((mode=="tension" && length<=L) || (mode=="compression" && length>=L)) return 0.;
    return s["damping"].toDouble()*rate;
}
}
