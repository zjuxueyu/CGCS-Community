#include "analysis/ForceDisplacement.h"
#include "analysis/DynamicLoadScale.h"
#include "analysis/FrameReactions.h"
#include "model/AxialSpring.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <stdexcept>
#include <tuple>

namespace gt::analysis::fd {
namespace {

using V = math::Vector3;
using Obj = QJsonObject;
using Arr = QJsonArray;
using Model = model::GuiModel;
using Kind = FrameForce::Kind;
const Arr vectorComponents{"x","y","z","norm"};
const Arr scalarComponents{"scalar"};
const char* torque = "N·m";

[[noreturn]] void fail(const QString& message) {
    throw std::invalid_argument(message.toStdString());
}

struct Sample {
    const FormFindingResult* frame;
    int index;
    double parameter;
    int ordinal;
    V position(int id) const {
        const auto pos=frame->solvedSubnodeCoords.find(id);
        if(pos==frame->solvedSubnodeCoords.end() || !pos->second.allFinite())
            fail(QString("帧 %1 缺少子节点 #%2 的坐标。").arg(index).arg(id));
        return pos->second;
    }
};

// Line rows follow the rigid-body rows. Compact archives can omit the
// element table, in which case the task's saved reference is authoritative.
struct SpringState {
    Obj settings;
    double length;
    double extension() const { return length-settings["freeLength"].toDouble(); }
};
SpringState springState(const model::Element& e,const Sample& s) {
    auto settings=model::springSettings(e);
    const auto& t=s.frame->tables;
    const auto& ids=t.lineElementIds;
    auto pos=std::find(ids.begin(),ids.end(),e.id);
    if(pos!=ids.end()) {
        const auto row=t.elementTable.rows()-(ids.end()-pos);
        if(row>=0 && t.elementTable.cols()>4 && t.elementTable(row,4)>0.)
            settings["freeLength"]=t.elementTable(row,4);
        else if(auto it=t.axialSprings.constFind(int(pos-ids.begin()));it!=t.axialSprings.cend())
            settings["freeLength"]=it.value()["freeLength"].toDouble(e.restLength);
    }
    return {settings,(s.position(e.subnodeIds[0])-s.position(e.subnodeIds[1])).norm()};
}

using Evaluate=std::function<V(const Sample&)>;
struct Source {
    Obj info;
    Evaluate evaluate;
};

double component(const V& value, const QString& key) {
    if(key=="scalar" || key=="x") return value.x();
    if(key=="y") return value.y();
    if(key=="z") return value.z();
    if(key=="norm") return value.norm();
    fail("分量应为 x、y、z、norm 或 scalar。");
}

V scalar(double x) { return V(x,0.,0.); }

// Gradient of 1/2 k [(a+sqrt(a²+w²))/2]², the same regularized
// unilateral penalty used by CasadiEquilibriumSystemBuilder.
double elasticNormal(double a,double width,double k) {
    const double r=std::hypot(a,std::max(width,1.e-12));
    return .25*k*(a+r)*(1.+a/r);
}
bool contains(const std::vector<int>& ids,int id) {
    return std::find(ids.begin(),ids.end(),id)!=ids.end();
}
QString keyFor(const char* type,int id) {
    return QString::fromLatin1(type)+":"+QString::number(id);
}

const Model& reference(const AnalysisTask& task,const Model& baseline) {
    const auto& saved=task.typeKey=="drivensimulation" ? task.drivenResult.baseModel : task.staticResult.referenceModel;
    return saved.generalizedNodes().empty() ? baseline : saved;
}

int subnodeFor(const SolverTables& t,int row) {
    return row>0 && row<=int(t.solverNodeToSubnodeId.size()) ? t.solverNodeToSubnodeId[row-1] : 0;
}

V tableSum(const Sample& sample,int id,bool moment=false) {
    const auto& t=sample.frame->tables;
    const auto& rows=moment?t.momentLoadTable:t.loadTable;
    V sum=V::Zero();
    if(rows.rows() && rows.cols()<4) fail("荷载表不完整。");
    for(int i=0;i<rows.rows();++i) {
        if(id) {
            const int node=subnodeFor(t,int(rows(i,0)));
            if(node<=0) fail("旧结果没有该节点的荷载映射，请重新运行分析。");
            if(node!=id) continue;
        }
        sum+=rows.block<1,3>(i,1).transpose();
    }
    return sum;
}

// Spatial patterns are superposed before taking a magnitude. For an impact
// driven by saved group ids, match the solver's point-load-only expansion.
struct Pattern {
    const DynamicLoadCase* load;
    int node;
    int group;
    V force;
};
struct StaticLoad {
    QString key,kind,label,labelEn;
    int group;
    int node;
    V force;
};

// Preserve the result's order, including coincident x values and reversals.
struct History {
    const AnalysisTask& task;
    const Model& model;
    bool driven, dynamic, quasi, timed=false;
    std::vector<Sample> samples;
    std::vector<Pattern> patterns;
    std::vector<StaticLoad> loads;
    std::vector<Source> sources;
    Arr nodes,springs,warnings,warningsEn;
    Obj defaults;
    std::set<int> nodeIds;
    int defaultNode=0;
    QString defaultComponent="x";
    QString impactKey;

    void note(const QString& text,const QString& en) {
        warnings.append(text); warningsEn.append(en);
    }

    History(const AnalysisTask& t,const Model& base)
        : task(t),model(reference(t,base)),driven(t.typeKey=="drivensimulation"),
          dynamic(t.typeKey=="dynamic"),quasi(t.dynamicResult.integratorUsed=="quasistatic") {
        if(!t.hasResult || (!driven && !dynamic && t.typeKey!="static")) {
            note("请先求解静力、驱动或动力任务。","Solve a static, driven or dynamic task first.");
            return;
        }
        if(driven) {
            int i=0;
            for(const auto& s:t.drivenResult.steps) {
                if(s.success) {
                    if(samples.empty()) timed=s.time>=0.;
                    if(timed!=(s.time>=0.)) fail("驱动结果的时间戳不完整，请重新求解。");
                    samples.push_back({&s.formFindingResult,s.index,timed?s.time:double(s.index),i});
                }
                ++i;
            }
        } else {
            int i=0;
            for(const auto& s:t.staticResult.steps) {
                if(s.success) samples.push_back({&s.formFindingResult,s.index,s.loadFactor,i});
                ++i;
            }
        }
        if(samples.empty() && !dynamic && !driven && !t.result.solvedSubnodeCoords.empty())
            samples.push_back({&t.result,1,1.,0});
        if(samples.empty()) {
            note("没有可读取的成功帧。","No successful frames are available.");
            return;
        }
        if(samples.size()==1)
            note("仅有一个结果点。绘制加载路径请启用分步加载。","Only one point is available. Use load stepping to obtain a path.");
        const auto& first=*samples.front().frame;
        for(const auto& body:model.generalizedNodes()) {
            for(const auto& n:body.subnodes) {
                if(!first.solvedSubnodeCoords.contains(n.id)) continue;
                const auto label=QString("#%1  %2 / %3").arg(n.id).arg(n.name,body.name);
                nodes.append(Obj{{"id",n.id},{"label",label},{"labelEn",label},{"bodyId",body.id}});
                nodeIds.insert(n.id);
            }
        }
        if (driven && t.drivenOptions.driverMode=="support" && !t.drivenOptions.drivenSupportRanges.empty()) {
            const auto& drive=t.drivenOptions.drivenSupportRanges.front();
            const auto* support=model.findConstraint(drive.constraintId);
            if(support && !support->subnodeIds.empty()) {
                defaultNode=support->subnodeIds.front();
                impactKey=keyFor("support",defaultNode);
                int axis=0;
                for(int i=1;i<3;++i)
                    if(support->fixedTranslations[i] && (!support->fixedTranslations[axis] ||
                       std::abs(drive.displacement[i])>std::abs(drive.displacement[axis]))) axis=i;
                defaultComponent=QString("xyz").mid(axis,1);
            }
        } else if (dynamic) {
            // Historical dynamic archives can still be inspected without the old editor.
            defaultNode=t.dynamicOptions.robotDynamics["slidingInterface"].toObject()["rollerSite"].toInt();
        }
        if(dynamic) {
            for(const auto& motor:t.dynamicResult.motorHistory) {
                if(motor.samples.size()!=t.staticResult.steps.size()) {
                    note("驱动记录与变形帧数量不一致，已跳过该轴。","A drive axis has a different number of samples and frames.");
                    continue;
                }
                const bool linear=motor.axis=="translation";
                const auto key=keyFor("motor",motor.jointId)+":"+motor.axis;
                const auto name=QString("#%1  %2 · %3").arg(motor.jointId).arg(motor.name,motor.axis);
                add(key,"motor","驱动力 / 力矩","Drive effort",name,name,[m=&motor](const Sample& s) {
                    const auto& row=m->samples.at(s.ordinal);
                    if(std::abs(row[0]-s.parameter)>1.e-7*(1.+std::abs(s.parameter)))
                        fail("驱动时程和位移帧时间不一致。");
                    return scalar(row[5]);
                },true,linear?"N":torque);
            }
        }
        collectLoads();
        applied();
        reactions();
        elasticContact();
        internal();
        if(sources.empty()) note("当前结果无可用的力记录。","No force history is available.");
        if(!sources.empty() && !nodes.empty()) {
            if(!nodeIds.contains(defaultNode)) defaultNode=nodes.first().toObject()["id"].toInt();
            const auto impact=std::find_if(sources.begin(),sources.end(),[&](const Source& s){
                return s.info.value("key")==impactKey;
            });
            auto item=(impact==sources.end()?sources.front():*impact).info;
            defaults={{"nodeId",defaultNode},{"component",defaultComponent},{"referenceId",0},
                      {"forceKey",item["key"]},{"forceComponent",item["components"].toArray().contains("scalar")
                       ? QString("scalar"):defaultComponent},{"xSign",1},{"ySign",1}};
        }
    }

    void add(const QString& key,const QString& kind,const QString& title,const QString& titleEn,
             const QString& label,const QString& en,Evaluate function,bool single=false,const QString& unit="N") {
        const bool summable=!key.endsWith(":all") && !key.endsWith(":carriage") &&
                            kind!="case" && kind!="bodyContact";
        sources.push_back({{{"key",key},{"kind",kind},{"kindLabel",title},{"kindLabelEn",titleEn},
                           {"summable",summable},
                           {"label",label},{"labelEn",en},{"unit",unit},
                           {"components",single?scalarComponents:vectorComponents}},std::move(function)});
    }

    double scale(const StaticLoad& row,const Sample& sample) const {
        double factor=1.;
        if(!driven) for(const auto& item:task.options.loadGroupFactors) {
            if(item.loadGroupId==row.group && std::isfinite(item.factor)) {
                factor=item.factor;
                break;
            }
        }
        const auto& sr=task.staticResult;
        if(!dynamic && !driven && sr.loadSteppingEnabled &&
           (contains(sr.steppedLoadGroupIds,row.group) ||
            (sr.steppedLoadGroupIds.empty() && sr.steppedLoadGroupId==row.group)))
            factor*=sample.parameter;
        return factor;
    }

    void collectLoads() {
        const auto& dofs=task.dynamicResult.subnodeToDofBase;
        bool unmapped=false;
        auto pattern=[&](const DynamicLoadCase* source,int id,int group,const V& force) {
            // The dynamics solver ignores loads with no mapped translation.
            if(!dofs.empty() ? dofs.contains(id) : nodeIds.contains(id))
                patterns.push_back({source,id,group,force});
            else unmapped=true;
        };
        if(dynamic) for(const auto& load:task.dynamicOptions.loadCases) {
            for(const auto& v:load.nodalForces)
                pattern(&load,int(std::llround(v[0])),0,V(v[1],v[2],v[3]));
            if(task.dynamicOptions.analysisType=="impact")
                for(int group:load.sourceLoadGroupIds)
                    for(const auto& f:model.loads()) if(f.groupId==group)
                        pattern(&load,f.targetSubnodeId,group,f.preciseForce);
        }
        if(unmapped) note("无法映射到求解自由度的动力荷载未计入。","Unmapped dynamic loads are excluded.");
        auto enabled=[&](int group){
            if(dynamic && !task.dynamicOptions.startFromCurrentState) return false;
            if(driven) return contains(task.drivenOptions.activeLoadGroupIds,group) ||
                        (task.drivenOptions.considerSelfWeight && group==model.selfWeightGroupId());
            return ((dynamic || task.options.considerLoads) && contains(task.options.activeLoadGroupIds,group)) ||
                   (task.options.considerSelfWeight && group==model.selfWeightGroupId());
        };
        for(const auto& l:model.loads()) if(enabled(l.groupId)) {
            auto title=QString("#%1  %2 → #%3").arg(l.id).arg(l.name).arg(l.targetSubnodeId);
            loads.push_back({keyFor("point",l.id),"point",title,title,l.groupId,l.targetSubnodeId,l.preciseForce});
        }
        for(const auto& l:model.lineLoads()) if(enabled(l.groupId)) {
            double length=l.referenceLength;
            if(l.targetKind==model::LineLoadTargetKind::BeamElement) {
                auto* e=model.findBeamElement(l.targetElementId);
                if(!e || !e->enabled) continue;
                if(length<=0.) length=(e->referenceEnd-e->referenceStart).norm();
            } else {
                auto* e=model.findElement(l.targetElementId);
                if(!e || !model::isLineElement(*e)) continue;
                if(length<=0.) length=model.lineElementLengthPrecise(*e);
            }
            auto title=QString("#%1  %2").arg(l.id).arg(l.name);
            if(length>0.) loads.push_back({keyFor("line",l.id),"line",title,title,l.groupId,0,length*l.preciseLoad});
        }
        for(const auto& l:model.surfaceLoads()) if(enabled(l.groupId) && l.referenceArea>0.) {
            auto title=QString("#%1  %2").arg(l.id).arg(l.name);
            loads.push_back({keyFor("area",l.id),"area",title,title,l.groupId,0,l.referenceArea*l.preciseLoad});
        }
    }

    V loadSum(const Sample& sample,int id=0) const {
        V sum=V::Zero();
        if(sample.frame->tables.loadTable.rows()) sum=tableSum(sample,id);
        else for(const auto& row:loads) if(!id || row.node==id)
            sum+=scale(row,sample)*row.force;
        for(const auto& pat:patterns) if(!id || pat.node==id)
            sum+=dynamicLoadScale(*pat.load,sample.parameter)*pat.force;
        return sum;
    }


    void applied() {
        std::set<int> sites,groups,moments;
        bool missingMap=false,hasLoads=false;
        for(const auto& s:samples) {
            const auto& table=s.frame->tables;
            hasLoads|=table.loadTable.rows()>0;
            auto scan=[&](const math::Matrix& rows, std::set<int>& ids){
                if(!rows.cols()) return;
                for(int j=0;j<rows.rows();++j) {
                    int id=subnodeFor(table,int(rows(j,0)));
                    if(id>0) ids.insert(id);
                    else missingMap=true;
                }
            };
            scan(table.loadTable,sites);
            scan(table.momentLoadTable,moments);
        }
        for(const auto& l:loads) {
            if(l.group>0) groups.insert(l.group);
            if(l.node>0) sites.insert(l.node);
        }
        for(const auto& p:patterns) {
            if(p.node>0) sites.insert(p.node);
            if(p.group>0) groups.insert(p.group);
        }
        if(hasLoads || !loads.empty() || !patterns.empty()) {
            add("external:all","external","施加外力","Applied force",
                "全部节点外力之和","Sum over loaded nodes",[this](const Sample& s){return loadSum(s);});
            if(!defaultNode) {
                defaultNode=sites.empty()?0:*sites.begin();
                V guess=loadSum(samples.back());
                if(guess.isZero() && !patterns.empty()) guess=patterns.front().force;
                if(guess.isZero() && !loads.empty()) guess=loads.front().force;
                Eigen::Index peak=0;guess.cwiseAbs().maxCoeff(&peak);
                defaultComponent=vectorComponents[int(peak)].toString();
            }
        }
        if(dynamic && hasLoads && !task.dynamicOptions.startFromCurrentState)
            note("继承的静力恒载已计入节点外力，无法按原静力工况拆分。",
                 "Inherited static loads are included in nodal forces without a group breakdown.");
        if(missingMap) {
            note("旧帧缺少荷载节点映射，无法拆分节点合力。重新求解可恢复映射。",
                 "The saved load table lacks a node map. Re-run to obtain nodal resultants.");
        } else {
            for(int id:sites) add(keyFor("external",id),"external","施加外力","Applied force",
                QString("子节点 #%1").arg(id),QString("Subnode #%1").arg(id),
                [this,id](const Sample& s){return loadSum(s,id);});
            for(int id:moments) add(keyFor("moment",id),"moment","施加力矩","Applied moment",
                QString("子节点 #%1").arg(id),QString("Subnode #%1").arg(id),
                [id](const Sample& s){return tableSum(s,id,true);},false,torque);
        }
        for(int id:groups) {
            auto* g=model.findLoadGroup(id);
            auto text=QString("#%1  %2").arg(id).arg(g?g->name:QString());
            add(keyFor("group",id),"group","荷载组合力","Load group resultant",text,text,[this,id](const Sample& s){
                V sum=V::Zero();
                for(const auto& l:loads) if(l.group==id) sum+=scale(l,s)*l.force;
                for(const auto& p:patterns) if(p.group==id) sum+=dynamicLoadScale(*p.load,s.parameter)*p.force;
                return sum;
            });
        }
        for(const auto& l:loads) {
            const bool point=l.kind=="point",line=l.kind=="line";
            add(l.key,l.kind,point?"集中力":line?"线荷载合力":"面荷载合力",
                point?"Point load":line?"Line load resultant":"Surface load resultant",l.label,l.labelEn,
                [this,r=&l](const Sample& s)->V{return scale(*r,s)*r->force;});
        }
        if(dynamic) {
            const auto& cases=task.dynamicOptions.loadCases;
            for(int i=0;i<int(cases.size());++i) {
                auto* c=&cases[i];
                std::map<int,V> vectors;
                V sum=V::Zero();
                for(const auto& p:patterns) if(p.load==c) {
                    auto [it,inserted]=vectors.try_emplace(p.node,V::Zero());
                    it->second+=p.force;sum+=p.force;
                }
                if(vectors.empty()) continue;
                const auto name=QString("#%1  %2").arg(i+1).arg(c->name);
                const auto key=keyFor("case",i+1);
                add(key,"case","动力荷载","Dynamic load",name,name,
                    [c,sum](const Sample& s)->V{return dynamicLoadScale(*c,s.parameter)*sum;});
                for(const auto& [id,vec]:vectors) {
                    auto label=name+QString(" → #%1").arg(id);
                    add(key+":"+QString::number(id),"case","动力荷载","Dynamic load",label,label,
                        [c,force=vec](const Sample& s)->V{return dynamicLoadScale(*c,s.parameter)*force;});
                }
            }
        }
        if(driven) {
            bool pressure=false;
            for(const auto& s:samples) {
                const auto& rows=s.frame->frameForces;
                if(std::any_of(rows.begin(),rows.end(),[](const auto& f){return f.kind==Kind::Pressure;})) {
                    pressure=true;
                    break;
                }
            }
            if(!pressure && (task.drivenOptions.driverMode=="air" ||
                std::any_of(model.inflationLoads().begin(),model.inflationLoads().end(),[&](const auto& l){
                    return contains(task.drivenOptions.activeLoadGroupIds,l.groupId);
                })))
                note("当前结果缺少气压节点力，请重新求解驱动任务。","Re-run this drive to record pressure forces.");
        } else if(!model.inflationLoads().empty() || (dynamic && !task.dynamicOptions.groundMotions.empty()))
            note("外力只汇总等效节点荷载及动力集中荷载，不含随动气压和地震惯性项。",
                 "Applied forces include nodal loads and time histories, excluding pressure and seismic inertia.");
    }

    static bool hasReactionRecords(const FormFindingResult& frame) {
        return std::any_of(frame.frameForces.begin(),frame.frameForces.end(),
                           [](const auto& f){return f.kind!=Kind::Spring;});
    }

    void reactions() {
        using Tag=std::tuple<Kind,int,int,int>;
        auto tag=[](const FrameForce& f){return Tag(f.kind,f.a,f.b,f.pairIndex);};
        std::set<Tag> all;
        for(const auto& s:samples) for(const auto& f:s.frame->frameForces)
            if(f.kind!=Kind::Spring) all.insert(tag(f));
        if(all.empty() && !dynamic && !samples.empty()) {
            auto* fr=samples.front().frame;
            for(const auto& f:frameReactions(fr->tables,fr->solution,fr->dofNumber)) all.insert(tag(f));
        }
        const auto rig=task.dynamicOptions.robotDynamics["slidingInterface"].toObject();
        const int hammer=rig["mode"]=="drop"?model.ownerNodeIdForSubnode(rig["hammerSite"].toInt()):0;
        const int carriage=rig["rollerBody"].toInt();
        bool supports=false;
        std::set<int> bodies;
        for(const auto& t:all) {
            auto [kind,a,b,pairIndex]=t;
            auto value=[tag,t](const Sample& s) {
                const auto& fr=*s.frame;
                for(const auto& f:fr.frameForces) if(tag(f)==t) return f;
                if(std::get<0>(t)==Kind::Surface) return FrameForce{};
                if(!hasReactionRecords(fr)) {
                    for(const auto& f:frameReactions(fr.tables,fr.solution,fr.dofNumber))
                        if(tag(f)==t) return f;
                }
                fail(QString("帧 %1 没有选定的反力记录。").arg(s.index));
            };
            auto vector=[value](const Sample& s){return value(s).value;};
            if(kind==Kind::Pressure) {
                const QString key=QString("pressure:%1:%2").arg(b).arg(a);
                const int number=b>=1000000 ? b-1000000+1 : b;
                add(key,"pressure","气压等效节点力","Pressure force at site",
                    QString("气室 #%1 · 子节点 #%2").arg(number).arg(a),
                    QString("Chamber #%1 · site #%2").arg(number).arg(a),vector);
            } else if(kind==Kind::Surface) {
                const auto key=QString("contact:%1:%2:%3").arg(a).arg(b).arg(pairIndex);
                QString label=QString("#%1 ← %2").arg(a).arg(b>0?"#"+QString::number(b):QString("地面"));
                QString en=label;
                en.replace("地面","Ground");
                if(pairIndex>=0) {
                    label+=QString(" · 接触对 %1").arg(pairIndex+1);
                    en+=QString(" · Pair %1").arg(pairIndex+1);
                }
                if(hammer>0 && a==hammer && b==carriage && pairIndex>=0) {
                    // The kernel stores the force on the hammer. Expose the
                    // opposite force on the carriage as its own channel so
                    // switching to another source preserves the +Y sign.
                    impactKey=key+":carriage";
                    add(impactKey,"contact","接触力","Contact force",
                        "落锤 → 滑座","Hammer → carriage",
                        [vector](const Sample& s)->V {return -vector(s);});
                }
                add(key,"contact","接触力","Contact force",label,en,vector);
                add(key+":normal","normal","法向力之和","Normal load",label,en,
                    [value](const Sample& s){return scalar(value(s).normal);},true);
                bodies.insert(a);
                if(b>0) bodies.insert(b);
            } else if(kind==Kind::Support || kind==Kind::SupportMoment) {
                const bool moment=kind==Kind::SupportMoment;
                supports|=!moment;
                auto k=moment?"supportMoment":"support";
                QStringList labels;
                for (const auto& c:model.constraints()) {
                    if(c.type.compare("Support",Qt::CaseInsensitive)!=0 || c.subnodeIds.empty() ||
                       c.subnodeIds.front()!=a) continue;
                    const auto& mask=moment?c.fixedRotations:c.fixedTranslations;
                    if(std::any_of(mask.begin(),mask.end(),[](bool locked){return locked;})) {
                        labels.append(QString("S%1").arg(c.id)+(c.name.isEmpty()?"":" "+c.name));
                    }
                }
                const auto prefix=labels.empty()?QString():labels.join(" + ")+" · ";
                add(keyFor(k,a),k,moment?"支座广义反力矩":"支座反力",moment?"Generalized support moment":"Support reaction",
                    prefix+QString("子节点 #%1").arg(a),prefix+QString("Subnode #%1").arg(a),vector,false,moment?torque:"N");
            } else {
                const bool rotation=kind==Kind::JointTorque;
                add(keyFor("joint",b),"joint","关节驱动","Prescribed joint",
                    QString("驱动行 #%1 · 子节点 #%2").arg(b).arg(a),
                    QString("Drive row #%1 · site #%2").arg(b).arg(a),vector,true,rotation?torque:"N");
            }
        }
        for(int id:bodies) add(keyFor("bodyContact",id),"bodyContact","接触合力","Net contact force",
            QString("节点或刚体 #%1").arg(id),QString("Node or body #%1").arg(id),[id](const Sample& s){
                V sum=V::Zero();
                for(const auto& f:s.frame->frameForces) if(f.kind==Kind::Surface) {
                    if(f.a==id) sum+=f.value;
                    if(f.b==id) sum-=f.value;
                }
                return sum;
            });
        if(supports) add("support:all","support","支座反力","Support reaction","所有支座合力","All supports",
            [](const Sample& s){
                const auto& f=*s.frame;
                V sum=V::Zero();
                auto sumRows=[&](const auto& rows){for(const auto& q:rows) if(q.kind==Kind::Support) sum+=q.value;};
                if(!hasReactionRecords(f)) sumRows(frameReactions(f.tables,f.solution,f.dofNumber));
                else sumRows(f.frameForces);
                return sum;
            });
        if(dynamic && task.dynamicOptions.rigidBodyContact && bodies.empty() && !quasi)
            note("没有保存的实体接触力。旧工程可重新求解后查看。","No saved surface contact forces. Re-run legacy projects to record them.");
    }


    void internal() {
        const auto& first=*samples.front().frame;
        const auto& ids=first.tables.modelElementIds;
        for(int id:ids) {
            const auto* e=model.findElement(id);
            if(!e || !model::isLineElement(*e) || first.elementForces.size()!=ids.size()) continue;
            auto label=QString("#%1  %2").arg(id).arg(e->name);
            add(keyFor("element",id),"element","单元轴力","Element axial force",label,label,
                [id](const Sample& s){
                    const auto& f=*s.frame;
                    const auto& list=f.tables.modelElementIds;
                    auto pos=std::find(list.begin(),list.end(),id);
                    if(pos==list.end() || list.size()!=f.elementForces.size()) fail("缺少单元轴力记录。");
                    return scalar(f.elementForces.at(pos-list.begin()));
                },true);
        }
        for(const auto& e:model.elements()) {
            if(!model::isAxialSpring(e) || e.subnodeIds.size()!=2 ||
               !nodeIds.contains(e.subnodeIds[0]) || !nodeIds.contains(e.subnodeIds[1])) continue;
            const int id=e.id;
            const auto label=QString("#%1  %2").arg(id).arg(e.name);
            springs.append(Obj{{"id",id},{"label",label},{"labelEn",label}});
            auto measure=[&](const char* key,const QString& cn,const QString& en,const char* unit,auto value) {
                add(keyFor(key,id),key,cn,en,label,label,[p=&e,value](const Sample& s){
                    return scalar(value(springState(*p,s)));
                },true,unit);
            };
            measure("springLength","弹簧长度","Spring length","m",[](const SpringState& r){return r.length;});
            measure("springExtension","弹簧伸长量","Spring extension","m",[](const SpringState& r){return r.extension();});
            measure("springCompression","弹簧压缩量","Spring compression","m",[](const SpringState& r){return -r.extension();});
            measure("springElastic","弹簧弹性力","Spring elastic force","N",[](const SpringState& r){
                return model::springForce(r.settings,r.length);
            });
            measure("springEnergy","弹簧变形能","Spring strain energy","J",[](const SpringState& r){
                return model::springEnergy(r.settings,r.length);
            });
            auto matches=[id](const FrameForce& f){return f.kind==Kind::Spring && f.a==id;};
            if(std::none_of(first.frameForces.begin(),first.frameForces.end(),matches)) continue;
            auto record=[matches](const Sample& s) {
                const auto& forces=s.frame->frameForces;
                const auto it=std::find_if(forces.begin(),forces.end(),matches);
                if(it==forces.end()) fail(QString("帧 %1 没有弹簧动力记录。").arg(s.index));
                return it->value;
            };
            add(keyFor("springViscous",id),"springViscous","弹簧阻尼力","Spring damping force",label,label,
                [record](const Sample& s){return scalar(record(s).x());},true);
            add(keyFor("springSpeed",id),"springSpeed","弹簧伸长速度","Spring extension rate",label,label,
                [record](const Sample& s){return scalar(record(s).y());},true,"m/s");
            add(keyFor("springDissipation",id),"springDissipation","弹簧累计耗散","Spring dissipated energy",label,label,
                [record](const Sample& s){return scalar(record(s).z());},true,"J");
        }
        for(const auto& [id,segments]:first.elementSegmentForces) {
            if(segments.size()<2) continue;
            for(int i=0;i<int(segments.size());++i) {
                add(keyFor("segment",id)+":"+QString::number(i+1),"segment","索段轴力","Segment tension",
                    QString("#%1 · 段 %2").arg(id).arg(i+1),QString("#%1 · Segment %2").arg(id).arg(i+1),
                    [id,i](const Sample& s){
                        const auto& table=s.frame->elementSegmentForces;
                        auto pos=table.find(id);
                        if(pos==table.end() || int(pos->second.size())<=i) fail("缺少索段轴力记录。");
                        return scalar(pos->second.at(i));
                    },true);
            }
        }
        if(first.tables.beamElementRecords.size()==first.beamElementForces.size())
            for(const auto& beam:first.tables.beamElementRecords) {
                auto label="#"+QString::number(beam.id);
                add(keyFor("beam",beam.id),"beam","梁轴力","Beam axial force",label,label,
                    [id=beam.id](const Sample& s){
                        const auto& f=*s.frame;
                        const auto& beams=f.tables.beamElementRecords;
                        for(size_t i=0;i<beams.size() && i<f.beamElementForces.size();++i)
                            if(beams[i].id==id) return scalar(f.beamElementForces[i]);
                        fail("缺少梁轴力记录。");
                    },true);
            }
        for(const auto& b:first.beamEndMoments) {
            using M=BeamEndMomentRecord;
            auto end=[&](const QString& axis,double M::*field) {
                auto name="#"+QString::number(b.id)+" · "+axis;
                add(keyFor("beamMoment",b.id)+":"+axis,"beamMoment","梁端弯矩","Beam end moment",name,name,
                    [id=b.id,field](const Sample& s){
                        for(const auto& r:s.frame->beamEndMoments) if(r.id==id) return scalar(r.*field);
                        fail("缺少梁端弯矩记录。");
                    },true,torque);
            };
            end("i-My",&M::startMy); end("j-My",&M::endMy);
            end("i-Mz",&M::startMz); end("j-Mz",&M::endMz);
        }
    }

    void elasticContact() {
        const auto& ground=model.groundContactOptions();
        const bool useGround=dynamic ? task.dynamicOptions.considerGroundContact :
            driven ? task.drivenOptions.considerGroundContact : task.options.considerGroundContact;
        if(useGround && ground.enabled && ground.stiffness>0.) {
            std::vector<int> groundNodes;
            auto elastic=[g=ground](const Sample& s,int id) {
                return elasticNormal(g.groundZ+g.activationDistance-s.position(id).z(),g.smoothWidth,g.stiffness);
            };
            for(const auto& body:model.generalizedNodes()) {
                // With shape contact the solver explicitly removes the solid's
                // anchor points from the ground penalty table.
                if(dynamic && task.dynamicOptions.rigidBodyContact &&
                   !body.meshVertices.empty() && !body.meshFaces.empty() &&
                   body.kind.trimmed().compare("Single node",Qt::CaseInsensitive)!=0) continue;
                for(const auto& n:body.subnodes) if(nodeIds.contains(n.id) && model.isInteractiveSubnode(n.id)) {
                    groundNodes.push_back(n.id);
                    add(keyFor("ground",n.id),"ground","地面弹性法向力","Elastic ground reaction",
                        QString("子节点 #%1").arg(n.id),QString("Subnode #%1").arg(n.id),
                        [elastic,id=n.id](const Sample& s){return scalar(elastic(s,id));},true);
                }
            }
            if(!groundNodes.empty())
                add("ground:all","ground","地面弹性法向力","Elastic ground reaction",
                    "全部点接地法向力","All point contacts",
                    [elastic,ids=std::move(groundNodes)](const Sample& s){
                        double sum=0.;
                        for(int id:ids) sum+=elastic(s,id);
                        return scalar(sum);
                    },true);
        }
        for(const auto& e:model.elements()) {
            if(!model::isContactElement(e) || e.subnodeIds.size()!=2 ||
               !nodeIds.contains(e.subnodeIds[0]) || !nodeIds.contains(e.subnodeIds[1])) continue;
            auto name=QString("#%1  %2").arg(e.id).arg(e.name);
            add(keyFor("pair",e.id),"pair","点接触弹性力","Elastic point contact",
                name+QString(" → #%1").arg(e.subnodeIds[0]),name+QString(" → #%1").arg(e.subnodeIds[0]),
                [p=&e](const Sample& s)->V {
                    const double eps=1.e-6*std::max(p->contactDistance,.001);
                    const V delta=s.position(p->subnodeIds[0])-s.position(p->subnodeIds[1]);
                    const double d=std::sqrt(delta.squaredNorm()+eps*eps);
                    const double a=p->contactDistance+p->contactActivationDistance-d;
                    const double value=elasticNormal(a,p->contactSmoothWidth,p->stiffness);
                    return (model::isAdhesiveContactElement(*p)?-value:value)*delta/d;
                });
        }
    }
};
} // namespace

QJsonObject catalog(const AnalysisTask& task,const model::GuiModel& baseline) {
    History h(task,baseline);
    Arr forces;
    for(const auto& source:h.sources) forces.append(source.info);
    return {{"nodes",h.nodes},{"springs",h.springs},{"forces",forces},{"defaults",h.defaults},{"frameCount",int(h.samples.size())},
            {"warnings",h.warnings},{"warningsEn",h.warningsEn}};
}

QJsonObject curve(const AnalysisTask& task,const model::GuiModel& baseline,const QJsonObject& selection) {
    History h(task,baseline);
    if(h.samples.empty() || h.sources.empty() || h.nodes.empty())
        fail(h.warnings.empty()?QString("没有可用的结果。"):h.warnings.last().toString());
    Obj params=h.defaults;
    const model::Element* spring=nullptr;
    QString measure, xTitle="位移", xTitleEn="Displacement";
    if(selection.contains("springId")) {
        const int id=selection["springId"].toInt(-1);
        spring=h.model.findElement(id);
        if(!spring || !model::isAxialSpring(*spring) || spring->subnodeIds.size()!=2 ||
           !h.nodeIds.contains(spring->subnodeIds[0]) || !h.nodeIds.contains(spring->subnodeIds[1]))
            fail("所选弹簧无可用的位移数据。");
        measure=selection.contains("springMeasure")?selection.value("springMeasure").toString():QString("extension");
        if(measure=="extension") { xTitle="弹簧伸长量"; xTitleEn="Spring extension"; }
        else if(measure=="compression") { xTitle="弹簧压缩量"; xTitleEn="Spring compression"; }
        else if(measure=="length") { xTitle="弹簧长度"; xTitleEn="Spring length"; }
        else fail("弹簧横轴应为 extension、compression 或 length。");
        // Match the dialog when a caller selects just a spring.
        params["forceKey"]=keyFor("element",id);
        params["springId"]=id;
        params["springMeasure"]=measure;
        params.remove("nodeId");
        params.remove("referenceId");
        params.remove("component");
    }
    if(selection.contains("forceKeys")) {
        if(selection.contains("forceKey") || selection.value("forceKeys").toArray().empty())
            fail("请给出单一力源或非空的求和列表。");
        params.remove("forceKey");
        params["forceKeys"]=Arr{};
    }
    for(auto it=selection.begin();it!=selection.end();++it) {
        if(!params.contains(it.key())) fail("未知曲线参数 "+it.key());
        params[it.key()]=it.value();
    }
    const auto node=spring?h.defaultNode:params.value("nodeId").toInt(-1);
    const auto ref=spring?0:params.value("referenceId").toInt(-1);
    if(!h.nodeIds.contains(node) || (ref && !h.nodeIds.contains(ref))) fail("位移节点不存在。");
    const auto comp=spring?h.defaultComponent:params.value("component").toString();
    if(!vectorComponents.contains(comp)) fail("位移分量应为 x、y、z 或 norm。");
    const Arr keys=params.contains("forceKeys")?params.value("forceKeys").toArray():Arr{params.value("forceKey")};
    std::map<QString,const Source*> byKey;
    for(const auto& s:h.sources) byKey.emplace(s.info.value("key").toString(),&s);
    std::vector<const Source*> selected;
    std::set<QString> seen;
    for(const auto& raw:keys) {
        const auto key=raw.toString();
        const auto it=byKey.find(key);
        if(it==byKey.end()) fail("没有对应力记录 "+key);
        if(!seen.insert(key).second) fail("求和列表含有重复的力源。");
        const auto& item=it->second->info;
        if(keys.size()>1 && !item.value("summable").toBool())
            fail("合力或已汇总的数据不能参与二次求和。");
        if(!selected.empty()) {
            const auto& first=selected.front()->info;
            if(first["kind"]!=item["kind"] || first["unit"]!=item["unit"] ||
               first["components"]!=item["components"]) fail("求和需要相同类别、单位和分量的力源。");
        }
        selected.push_back(it->second);
    }
    const auto* source=selected.front();
    const auto allowed=source->info.value("components").toArray();
    if(!selection.contains("forceComponent")) params["forceComponent"]=allowed.contains(comp)?comp:allowed.first().toString();
    const auto forceComp=params["forceComponent"].toString();
    if(!allowed.contains(forceComp)) fail("所选力不支持对应分量。");
    const int xs=params["xSign"].toInt(),ys=params["ySign"].toInt();
    if((xs!=1 && xs!=-1) || (ys!=1 && ys!=-1)) fail("方向应为 1 或 -1。");
    const V start=h.model.findSubnode(node)->preciseLocalCoord;
    const auto* other=ref?h.model.findSubnode(ref):nullptr;
    Arr rows;
    for(const auto& sample:h.samples) {
        double displacement;
        if(spring) {
            const auto state=springState(*spring,sample);
            displacement=measure=="length"?state.length:measure=="compression"?-state.extension():state.extension();
        } else {
            V u=sample.position(node)-start;
            if(other) u-=sample.position(ref)-other->preciseLocalCoord;
            displacement=component(u,comp);
        }
        V resultant=V::Zero();
        for(const auto* entry:selected) resultant+=entry->evaluate(sample);
        const double x=xs*displacement,y=ys*component(resultant,forceComp);
        if(!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(sample.parameter))
            fail(QString("帧 %1 数据无效。").arg(sample.index));
        rows.append(Arr{x,y,sample.parameter,sample.index});
    }
    const auto unit=source->info.value("unit").toString();
    const bool springValue=source->info["kind"].toString().startsWith("spring");
    const QString yTitle=springValue?source->info["kindLabel"].toString():unit==torque?"力矩":"力";
    const QString yTitleEn=springValue?source->info["kindLabelEn"].toString():unit==torque?"Moment":"Force";
    const QString step=h.timed?"时间 (s)":h.driven?"驱动步":h.quasi?"伪时间 (s)":h.dynamic?"时间 (s)":"荷载系数";
    const QString stepEn=h.timed?"Time (s)":h.driven?"Drive step":h.quasi?"Pseudo-time (s)":h.dynamic?"Time (s)":"Load factor";
    return {{"columns",Arr{xTitle+" (m)",yTitle+" ("+unit+")",step,"帧"}},
            {"columnsEn",Arr{xTitleEn+" (m)",yTitleEn+" ("+unit+")",stepEn,"Frame"}},
            {"rows",rows},{"xUnit","m"},{"yUnit",unit},{"selection",params},
            {"warnings",h.warnings},{"warningsEn",h.warningsEn}};
}
} // namespace gt::analysis::fd
