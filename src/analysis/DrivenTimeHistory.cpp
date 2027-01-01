#include "analysis/SlidingCableLaw.h"
#include "analysis/DrivenTimeHistory.h"
#include "analysis/DriveTimePath.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/SealedGasSystem.h"
#include "analysis/DrivenContact.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/PressureFrameForces.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gt::analysis {
namespace {
using math::Vector;
using Series=std::vector<std::vector<double>>;
struct Span {
    double begin, end;
    double at(double time,int order,bool smooth) const {
        const double h=end-begin;
        if(time<begin) return 0.;
        if(time>=end) return order?0.:1.;
        const double u=(time-begin)/h;
        if(!smooth) return order==0?u:order==1?1./h:0.;
        if(order==1) return 30.*u*u*(1.-u)*(1.-u)/h;
        if(order==2) return 60.*u*(1.-u)*(1.-2.*u)/(h*h);
        return u*u*u*(10.+u*(-15.+6.*u));
    }
};
struct Row {
    int index;
    size_t channel;
    double scale;
};
} // namespace

DrivenSimulationResult runDrivenTimeHistory(DrivenSimulationResult result,
        const DrivenSimulationOptions& opt,const FormFindingResult& initial,
        const Series& targets,const Series& deltas,
        const std::vector<math::Vector3>& supportDirections, std::shared_ptr<SlidingCableLaw> sliding) {
    if(initial.exitFlag<=0 || initial.solution.size()==0)
        throw std::runtime_error("动力驱动初始平衡未收敛，请检查第一个驱动位置或基准构形。");
    const auto& config=opt.dynamicDrive;
    const double duration=config.value("duration").toDouble(1.);
    const double dt=config.value("timeStep").toDouble(.001);
    const double damping=config.value("massDamping").toDouble(0.);
    const double contactMu=config.contains("frictionMu") ? config.value("frictionMu").toDouble(-1.) : 0.;
    if (!(contactMu>=0. && contactMu<=10.))
        throw std::invalid_argument("动力驱动的接触摩擦系数应在 0 到 10 之间。");
    const int stride=config.value("outputEveryNSteps").toInt(1);
    const bool smooth=config.value("smooth").toBool(true);
    const int passes=opt.returnToStart?2:1;
    if(!(duration>=dt && dt>0. && damping>=0.) || !std::isfinite(duration*passes) ||
       !std::isfinite(damping) || stride<1 || duration/dt>1000000.)
        throw std::invalid_argument("动力驱动时长、步长、输出间隔或质量阻尼无效，单程最多一百万步。");
    const int count=std::max(1,int(std::ceil(duration/dt-1.e-10)));
    const int frames=1+(count*passes-1)/stride+1+(opt.returnToStart && count%stride!=0?1:0);
    if(frames>100000) throw std::invalid_argument("动力驱动输出超过十万帧，请增大输出间隔。");
    const bool support=opt.driverMode=="support", joint=opt.driverMode=="joint";
    const bool air=opt.driverMode=="air", pressure=air && opt.airDriveMode=="pressure";
    const int endIndex=opt.stepCount-1;
    std::vector<Span> spans;
    const auto addSpans=[&](const auto& ranges){
        for(const auto& r:ranges) {
            int a=std::clamp(r.startStep,1,opt.stepCount)-1;
            int b=std::clamp(r.endStep<=0?opt.stepCount:r.endStep,1,opt.stepCount)-1;
            if(a>=b) throw std::invalid_argument("动力驱动要求每一段的起始步小于结束步。");
            spans.push_back({duration*(double(a)/endIndex),duration*(double(b)/endIndex)});
        }
    };
    if(support) addSpans(opt.drivenSupportRanges);
    else if(joint) addSpans(opt.drivenJointRanges);
    else if(air) addSpans(opt.drivenInflationRanges);
    else addSpans(opt.drivenElementRanges);
    if(spans.empty() || targets.empty() || deltas.empty()) throw std::invalid_argument("缺少动力驱动目标。");
    const auto value=[&](const Series& series,size_t i,double time,int order=0) {
        const auto& v=series.at(i<series.size()?i:0);
        const bool backward=opt.returnToStart && time>duration;
        const double t=backward?2.*duration-time:time;
        const double fraction=spans.at(i).at(t,order,smooth);
        const double diff=v.at(endIndex)-v.front();
        return (order?0.:v.front())+(backward && order==1?-1.:1.)*fraction*diff;
    };
    DriveTimePath path;
    if(opt.returnToStart) path.turnaround=duration;
    SolverTables tables=initial.tables;
    // Profiles are referenced to the last accepted position. The quasistatic
    // direction at a reversal is never imposed on a dynamic history.
    if(!tables.surfaceContacts.empty()) {
        auto ref=opt.contactOptions;
        setDrivenContactReference(ref,tables,initial.solution);
        tables.surfaceContacts=ref.value("surfaceContacts").toArray();
    }
    std::vector<Row> rows;
    if(support || joint) {
        const auto& c=tables.constraintTable;
        int offset=0;
        size_t axis=0;
        constexpr int width[]={0,1,6,3,5,7,1,1};
        for(int j=0;j<c.rows();++j) {
            const int type=int(c(j,1));
            if(type<1 || type>7) throw std::runtime_error("未知的动力约束类型。");
            if(support && type==1 && c(j,3)>=1 && c(j,3)<=3) {
                const int site=tables.solverNodeToSubnodeId.at(int(c(j,2))-1);
                for(size_t i=0;i<spans.size();++i) {
                    const auto* s=result.baseModel.findConstraint(opt.drivenSupportRanges[i].constraintId);
                    if(s && !s->subnodeIds.empty() && site==s->subnodeIds.front()) {
                        const double scale=supportDirections.at(i)[int(c(j,3))-1];
                        if(scale!=0.) rows.push_back({offset,i,scale});
                    }
                }
            }
            if(joint && (type==6 || type==7)) rows.push_back({offset,axis++,1.});
            offset+=width[type];
        }
        if(offset!=initial.constraintNumber || rows.empty() || (joint && axis!=spans.size()))
            throw std::invalid_argument("驱动对象与动力约束行不匹配，请检查支座方向或运动副。");
        path.constraintOffset=[&,offset](double t,int derivative) {
            Vector out=Vector::Zero(offset);
            for(const auto& r:rows) {
                double delta=value(targets,r.channel,t,derivative);
                if(!derivative) delta-=value(targets,r.channel,0.);
                out[r.index]=r.scale*delta;
            }
            return out;
        };
    } else if(air) {
        path.inflationOnly=true;
        const auto n=tables.inflationLoadRecords.size();
        if(n<spans.size()) throw std::invalid_argument("缺少充气驱动的气室三角面。");
        path.updatePotential=[&,n](SolverTables& table,double time) {
            for(size_t i=0;i<spans.size();++i) {
                auto& chamber=table.inflationLoadRecords.at(n-spans.size()+i);
                const double target=value(targets,i,time);
                if(pressure) chamber.initialGaugePressure=target;
                else chamber.referenceVolume=target;
            }
        };
    } else {
        for(const auto& r:opt.drivenElementRanges) {
            const auto it=std::find(tables.lineElementIds.begin(),tables.lineElementIds.end(),r.elementId);
            if(it==tables.lineElementIds.end()) throw std::invalid_argument("动力驱动单元缺失。");
            path.restLengthRows.push_back(int(tables.elementTable.rows()-(tables.lineElementIds.end()-it)));
        }
        path.updatePotential=[&](SolverTables& table,double time) {
            for(size_t i=0;i<spans.size();++i){
                const auto& r=opt.drivenElementRanges[i];
                if(sliding && sliding->contains(r.elementId)) {
                    sliding->prescribe(r.elementId,r.segmentIndex,value(deltas,i,time));
                    continue;
                }
                table.elementTable(path.restLengthRows[i],4)=value(targets,i,time);
            }
        };
    }
    DynamicAnalysisOptions dyn;
    dyn.analysisType="driven";
    dyn.slidingLaw=sliding;
    dyn.considerCableFriction=bool(sliding);
    dyn.cableFrictionMu=opt.globalFrictionMu;
    dyn.useJointMotors=false;
    dyn.considerStaticLoads=true;
    dyn.considerGroundContact=opt.considerGroundContact;
    dyn.frictionMu=contactMu;
    dyn.frictionRegularizationVelocity=config.value("frictionRegularizationVelocity").toDouble(dyn.frictionRegularizationVelocity);
    dyn.contactStiffness=config.value("contactStiffness").toDouble(dyn.contactStiffness);
    dyn.contactDampingRatio=config.value("contactDampingRatio").toDouble(dyn.contactDampingRatio);
    // The displacement-drive timeline has no integrator override. Suppress
    // the alternating high-frequency mode after a contact projection or a
    // change in substep size (notably for stiff cable and pulley systems).
    // Stick/slip switches can excite the same high-frequency mode even
    // without any rigid contact. Use the dissipative Newmark pair here too.
    if (sliding || (tables.modelContactOptions.value("unifiedContact").toBool() &&
        (!tables.surfaceContacts.isEmpty() || !tables.contactMeshes.empty() ||
         tables.groundContactTable.rows()>0))) {
        dyn.newmarkGamma=.55;
        dyn.newmarkBeta=.25*std::pow(.5+dyn.newmarkGamma,2);
    }
    dyn.timeStep=duration/count;
    dyn.autoContactTimeStep=config.value("autoContactTimeStep").toBool(true);
    dyn.totalTime=passes*duration;
    dyn.outputEveryNSteps=stride;
    dyn.rayleighAlphaM=damping;
    dyn.residualTolerance=opt.residualTolerance;
    dyn.autoResidualTolerance=opt.autoResidualTolerance;
    dyn.maxNewtonIterations=opt.maxIterations;
    dyn.stepTolerance=opt.stepTolerance;
    bool cancelled=false;
    dyn.progressCallback=[&](const DynamicAnalysisProgress& p) {
        if(!opt.statusCallback) return true;
        DrivenSimulationStatus info;
        info.stage="dynamic_drive";
        info.currentStep=p.step;
        info.totalSteps=p.totalSteps;
        info.targetLength=value(targets,0,p.time);
        info.targetDelta=value(deltas,0,p.time)/(pressure?1000.:1.);
        info.message=QString("动力驱动 %1 / %2 · %3 s").arg(p.step).arg(p.totalSteps).arg(p.time,0,'g',7);
        cancelled=opt.statusCallback(info);
        return !cancelled;
    };
    const auto history=DynamicAnalysisService::analyze(tables,initial.solution,dyn,path);
    if(!history.completed && !cancelled) {
        QStringList details;
        for(const auto& warning:history.warnings) details.append(warning);
        throw std::runtime_error(QString("动力驱动在第 %1 步未收敛。%2").arg(history.completedSteps+1)
            .arg(details.join("\n")).toStdString());
    }
    // Postprocessing needs only the coordinate map.
    std::shared_ptr<SealedGas> gas;
    auto system=buildSplitSystem(tables, gas);
    result.stepCount=frames;
    result.stoppedByUser=cancelled;
    result.lengthValues.clear();result.deltaValues.clear();result.targetLengthValues.clear();
    result.stepResiduals.clear();result.steps.reserve(history.steps.size());
    for(const auto& state:history.steps) {
        if(path.updatePotential) path.updatePotential(tables,state.time);
        auto full=buildResultFrame(tables,system.coordinateFunction,state.displacement,history.dofNumber);
        full.frameForces=state.frameForces;
        appendPressureFrameForces(full,full.frameForces);
        full.exitFlag=state.converged?1:0;
        full.convergenceResidualNorm=state.residualNorm;
        full.derivativeBackend=system.derivativeBackend;
        auto& step=result.steps.emplace_back();
        step.index=int(result.steps.size());
        step.time=state.time;step.kineticEnergy=state.kineticEnergy;
        step.success=state.converged;step.residualNorm=state.residualNorm;step.exitFlag=full.exitFlag;
        step.frictionContacts=state.frictionContacts;
        for(const auto& contact:step.frictionContacts) {
            auto& force=full.elementSegmentForces[contact.elementId];
            if(contact.contactIndex==1){
                force.clear();
                force.push_back(contact.leftForce);
                auto it=std::find(tables.modelElementIds.begin(),tables.modelElementIds.end(),contact.elementId);
                if(it!=tables.modelElementIds.end())full.elementForces.at(it-tables.modelElementIds.begin())=contact.leftForce;
            }
            force.push_back(contact.rightForce);
        }
        step.formFindingResult=makeRuntimeResultFrame(full);
        for(size_t i=0;i<spans.size();++i) {
            step.targetLengths.push_back(value(targets,i,state.time));
            step.targetDeltas.push_back(value(deltas,i,state.time)/(pressure?1000.:1.));
        }
        step.targetLength=step.targetLengths.front();step.targetDelta=step.targetDeltas.front();
        step.targetInflationLoadIds=result.targetInflationLoadIds;
        step.message=QString("t = %1 s · Ek = %2 J").arg(step.time,0,'g',7).arg(step.kineticEnergy,0,'g',7);
        result.lengthValues.push_back(step.targetLength);
        result.targetLengthValues.push_back(step.targetLength);
        result.deltaValues.push_back(step.targetDelta);
        result.stepResiduals.push_back(step.residualNorm);
        if(step.success) ++result.completedStepCount;
        if(opt.stepResultCallback) opt.stepResultCallback(step);
    }
    return result;
}
} // namespace gt::analysis
