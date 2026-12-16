#include "analysis/FormFindingService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include <QCoreApplication>
#include <QTextStream>
#include <stdexcept>

namespace {
void require(bool ok, const QString& message) {
    if (!ok) throw std::runtime_error(message.toStdString());
}
gt::model::GuiModel thinFixedMembrane(double targetHeight=.003, double tension=10) {
    gt::model::GuiModel model;
    const std::array<gt::math::Vector3,3> points={gt::math::Vector3(0,0,0),{1,0,0},{0,.003,0}};
    std::vector<int> ids;
    for(const auto& point:points) {
        const int owner=model.addSingleNodePrecise("fixed",point);
        const auto& node=model.findGeneralizedNode(owner)->subnodes.front();
        ids.push_back(node.id);
        auto target=node.localCoord;
        if(ids.size()==3) {
            target.setY(static_cast<float>(targetHeight));
            // GuiModel treats an all-zero support target as "current position".
            if(targetHeight==0) target.setX(.5f);
        }
        model.addSupportConstraint("support",node.id,{true,true,true},target);
    }
    require(model.addMembraneElement("thin but valid",ids,0,1e6,tension)>0,"Cannot create thin membrane");
    return model;
}
}
int main(int argc,char** argv) {
    QCoreApplication app(argc,argv); QTextStream out(stdout);
    try {
        auto model=thinFixedMembrane();
        gt::analysis::FormFindingOptions options;
        options.solverAlgorithm="lm_membrane";
        options.remeshMembranesBetweenHomotopyStages=true;
        options.membraneHomotopyFactors={1,0};
        options.autoResidualTolerance=false; options.residualTolerance=1e-6; options.maxIterations=100;
        int solves=0;
        options.stageCallback=[&](const QString& stage,double) {
            if(stage=="build_casadi_system") ++solves;
            out<<stage<<Qt::endl;
        };
        const auto result=gt::analysis::FormFindingService::run(model,options);
        out<<"thin result="<<result.exitFlag<<" solves="<<solves<<Qt::endl;
        require(result.exitFlag>0,"Quality-only rejection: valid thin membrane must complete homotopy");
        require(solves>=2 && solves<=5,"Final repair must have a bounded number of equilibrium solves");
        require(gt::analysis::residualRmsNorm(result.residual)<=options.residualTolerance,"Final repaired mesh is not equilibrated");
        const auto system=gt::analysis::CasadiEquilibriumSystemBuilder::build(result.tables);
        const auto verifiedResidual=system.residualFunction(result.solution);
        require(gt::analysis::residualRmsNorm(verifiedResidual)<=options.residualTolerance,
                "Fresh residual on final topology does not satisfy equilibrium");
        require(!result.output.history.empty() && result.output.history.back().lmxGradientShift==0,
                "Final result still includes homotopy supports");
        QString error;
        require(gt::model::FormFindingResultApplier::apply(model,result,&error),error);
        require(gt::model::DesignBaselineService::applyType1Baseline(model,nullptr,&error),error);
        out<<"PASS thin fixed-boundary membrane / bounded final repair / zero-factor equilibrium / baseline"<<Qt::endl;

        solves=0;
        options.iterationCallback=[&](const auto&) {return solves>=3;};
        const auto cancelled=gt::analysis::FormFindingService::run(thinFixedMembrane(),options);
        require(cancelled.exitFlag==-2 && solves==3,"Cancellation during final repair was ignored");
        out<<"PASS cancellation during final repair"<<Qt::endl;

        options.iterationCallback={}; solves=0;
        const auto tooSmall=gt::analysis::FormFindingService::run(thinFixedMembrane(.00003),options);
        require(solves>=3 && solves<=5,"Small valid intermediate triangle must reach final repair");
        require(tooSmall.exitFlag==-3,"Unrepairable invalid output metric was reported as success");
        out<<"PASS intermediate metric relaxation / invalid final baseline blocked"<<Qt::endl;

        // Zero prestress makes the geometric support constraints alone drive
        // the triangle flat. Numerical convergence must not publish that mesh.
        options.membraneHomotopyFactors={0}; options.residualTolerance=1e-12; solves=0;
        const auto collapsed=gt::analysis::FormFindingService::run(thinFixedMembrane(0,0),options);
        require(collapsed.exitFlag==-3 && solves==1,"Numerically collapsed membrane was not rejected immediately");
        out<<"PASS collapsed geometry cannot succeed"<<Qt::endl;
        return 0;
    } catch(const std::exception& ex) {out<<"FAIL "<<ex.what()<<Qt::endl; return 1;}
}
