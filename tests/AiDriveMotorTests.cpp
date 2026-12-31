// python tests/run_solid_modeling_integration_tests.py --source tests/AiDriveMotorTests.cpp
#include "ai/tools/AiDrives.h"
#include "analysis/JointDriveTasks.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <utility>

namespace {
namespace drives = gt::ai::drives;
using Object = QJsonObject;
using Array = QJsonArray;
constexpr double pi = std::numbers::pi;

void check(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

bool near(const QJsonValue& value, double expected) {
    return value.isDouble() && std::abs(value.toDouble()-expected) < 1.e-11;
}

struct Fixture {
    gt::model::GuiModel model;
    gt::analysis::AnalysisTaskState state;
    gt::analysis::AnalysisTask task = gt::analysis::makeDynamicTask(7);
    int joint;

    Fixture() {
        std::vector<gt::model::GeneralizedNode> bodies(2);
        int next = 0;
        for (auto& b : bodies) {
            b.id = next == 0 ? 1 : 2;
            b.kind = "Rigid body";
            b.mass = 1.f;
            for (auto p : {QVector3D(0,0,0),QVector3D(0,0,1),QVector3D(b.id==1 ? -1.f : 1.f,0,0)}) {
                gt::model::Subnode pin;
                pin.id = ++next;
                pin.localCoord = p;
                pin.preciseLocalCoord = gt::math::Vector3(p.x(),p.y(),p.z());
                b.subnodes.push_back(pin);
            }
        }
        model.replaceData(bodies,{},{},{},{},{},{});
        model.addSupportConstraint("Base",1,{true,true,true},QVector3D(),{true,true,true});
        joint = model.addCylindricalConstraint("Slide and rotate",{1,2,4,5});
        check(joint>0,"fixture joint");
    }
    Object axis(const QString& name, Object values) const {
        values["jointId"]=joint;
        values["axis"]=name;
        return values;
    }
    void create(const Array& axes) {
        Object request{{"analysisType","driven"},{"startFromCurrentState",true},
                       {"totalTime",2.},{"timeStep",.01},{"jointDrives",axes}};
        const auto error = drives::configure(request,model,state,task,false);
        if (!error.isEmpty()) throw std::runtime_error(error.toStdString());
    }
    void edit(const QString& name, const Object& values, bool valid=true) {
        // The registry validates a draft before replacing the original task.
        auto draft=task;
        Object patch{{"taskId",task.id},{"jointDrives",Array{axis(name,values)}}};
        const auto error=drives::configure(patch,model,state,draft,true);
        if (!valid) {
            check(!error.isEmpty(),"invalid motor patch accepted");
            return;
        }
        if (!error.isEmpty()) throw std::runtime_error(error.toStdString());
        task=std::move(draft);
    }
    Object read(const QString& name, double at=.5) const {
        const auto result=drives::read({{"taskId",task.id},{"jointId",joint},{"axis",name},{"atTime",at}},
                                       model,&task);
        if (!result.ok) throw std::runtime_error(result.message.toStdString());
        const auto rows=result.data["jointDrives"].toArray();
        check(rows.size()==1,"axis filter");
        return rows.at(0).toObject();
    }
};

void checkMotion() {
    Fixture f;
    const Array speed{Array{0,0},Array{1,180}};
    const Array travel{Array{0,0},Array{1,.04},Array{2,.02}};
    f.create({f.axis("rotation",{{"controlMode","velocity"},{"angleUnit","deg"},{"points",speed}}),
              f.axis("translation",{{"controlMode","position"},{"points",travel}})});
    auto rotation=f.read("rotation");
    const auto slide=f.read("translation",1.);
    check(rotation["mode"]=="ideal" && rotation["controlMode"]=="velocity" && rotation["idealVelocity"]==true
          && rotation["motorLimitsEnabled"]==false && rotation["curveActive"]==true,"default ideal speed");
    const auto points=rotation["points"].toArray();
    check(near(points.at(1).toArray().at(2),pi) && near(rotation["command"].toArray().at(1),pi/8.)
          && near(rotation["referenceVelocity"],pi/2.) && near(f.read("rotation",1.5)["referencePosition"],pi),
          "angular speed integration and constant-speed tail");
    check(slide["controlMode"]=="position" && slide["mode"]=="ideal" && slide["idealVelocity"]==false
          && near(slide["referenceVelocity"],-.02) && near(f.read("translation",2.)["referenceVelocity"],0.),
          "piecewise-linear position and outgoing knot slope");
    f.edit("rotation",{{"mode","ideal"}});
    check(f.read("rotation")==rotation,"repeating legacy ideal mode lost the speed instruction");

    f.edit("rotation",{{"motorLimitsEnabled",true},{"angleUnit","deg"},{"limit",20.},{"speed",360.},
                       {"power",60.},{"kp",30.},{"kd",5.},{"limitsEnabled",true},
                       {"lowerLimit",-45.},{"upperLimit",45.},{"limitStiffness",500.},{"limitDamping",2.}});
    rotation=f.read("rotation");
    check(rotation["mode"]=="velocity" && rotation["motorLimitsEnabled"]==true && rotation["idealVelocity"]==false
          && rotation["points"].toArray()==points && near(rotation["speed"],2.*pi) && near(rotation["upperLimit"],pi/4.)
          && near(rotation["lowerLimit"],-pi/4.) && rotation["limitsEnabled"]==true && rotation["limit"]==20
          && rotation["limitStiffness"]==500 && rotation["limitDamping"]==2 && rotation["power"]==60
          && rotation["kp"]==30 && rotation["kd"]==5, "motor toggle must preserve trajectory and units");
    check(near(rotation["referencePosition"],pi/8.) && near(rotation["command"].toArray().at(1),0.),
          "derived position must not overwrite a velocity servo's raw command");
    f.edit("rotation",{{"controlMode","velocity"},{"kd",8.}});
    check(f.read("rotation")["kd"]==8 && f.read("rotation")["motorLimitsEnabled"]==true
          && f.read("rotation")["points"].toArray()==points,"partial edit changed existing motor settings");
    f.edit("rotation",{{"limit",0}},false);
    f.edit("rotation",{{"lowerLimit",1.}},false);
    f.edit("rotation",{{"idealVelocity",true},{"motorLimitsEnabled",true}},false);
    f.edit("rotation",{{"motorLimitsEnabled",false}});
    rotation=f.read("rotation");
    check(rotation["mode"]=="ideal" && rotation["idealVelocity"]==true && !rotation.contains("limit")
          && rotation["points"].toArray()==points && f.read("translation",1.)==slide,
          "disabling motor limits changed an axis or its companion");

    f.edit("rotation",{{"idealVelocity",true},{"points",Array{Array{0,0,1,0},Array{1,0,3,0}}}});
    check(near(f.read("rotation")["referencePosition"],.75),"legacy speed flag with four columns");
    f.edit("rotation",{{"controlMode","position"}},false);
    f.edit("rotation",{{"controlMode","position"},{"idealVelocity",true},{"points",travel}},false);
    f.edit("rotation",{{"controlMode","effort"},{"points",travel}},false);
    f.edit("rotation",{{"mode","velocity"},{"motorLimitsEnabled",false},{"points",speed}},false);
    f.edit("rotation",{{"points",Array{QJsonValue(Array{0,1,1,0})}}},false);
    f.edit("rotation",{{"points",Array{QJsonValue(Array{0,0,1,5})}}},false);
    f.edit("rotation",{{"speed",2.}},false);
    f.edit("translation",{{"angleUnit","deg"}},false);
    f.edit("translation",{{"mode","position"},{"limit",15.}});
    check(f.read("translation")["motorLimitsEnabled"]==true && f.read("translation")["limit"]==15,
          "legacy position mode should enable the motor");
    f.edit("translation",{{"mode","ideal"}});
    check(f.read("translation",1.)==slide,"legacy ideal position round trip");
    for (const char* control : {"effort","power"}) {
        f.edit("translation",{{"controlMode",control},{"motorLimitsEnabled",true},
                              {"kp",0.},{"kd",0.},
                              {"points",Array{Array{0,0},Array{1,10}}}});
        const auto command=f.read("translation");
        check(command["controlMode"]==control && near(command["command"].toArray().at(3),5.),
              "force or power command");
    }
    f.edit("translation",{{"controlMode","position"},{"points",travel},{"kp",0.}},false);
    f.edit("translation",{{"controlMode","position"},{"points",travel}});
    check(f.read("translation")["kp"]==400,"missing position gain when leaving direct power control");
    f.edit("translation",{{"controlMode","velocity"},{"points",Array{QJsonValue(Array{0,.1})}}});
    check(f.read("translation")["kd"]==20,"missing velocity gain when leaving position control");
}

void checkPassiveMotor() {
    Fixture f;
    f.create({f.axis("rotation",{{"mode","velocity"},{"kd",2.},{"points",Array{QJsonValue(Array{0,0})}}}),
              f.axis("translation",{{"idealVelocity",true},{"points",Array{QJsonValue(Array{0,.1})}}})});
    const auto standby=f.read("rotation");
    check(standby["passiveDamping"]==true && standby["curveActive"]==false && standby["active"]==true,
          "passive damping must not count as a plotted command");
    f.edit("rotation",{{"controlMode","velocity"},{"kd",3.}});
    check(f.read("rotation")["curveActive"]==false,"editing damping activated a curve");
    f.edit("rotation",{{"enabled",true}});
    auto blank=f.read("rotation");
    check(blank["idealVelocity"]==true && blank["curveActive"]==true && blank["pointCount"]==2
          && near(blank["points"].toArray().last().toArray().at(0),2.),"first activation of an idle damper");
    f.edit("rotation",{{"enabled",false}});
    f.edit("rotation",{{"controlMode","velocity"},{"points",Array{QJsonValue(Array{0,1})}}});
    const auto active=f.read("rotation");
    check(active["curveActive"]==true && active["motorLimitsEnabled"]==false
          && active["passiveMotor"].toObject()["kd"]==3,
          "replacing the passive servo lost the hand's fallback damping");
    f.edit("rotation",{{"enabled",false}});
    const auto restored=f.read("rotation");
    const auto draft=restored["inactiveCurve"].toObject();
    check(restored["active"]==true && restored["curveActive"]==false && restored["passiveDamping"]==true
          && restored["kd"]==3 && !restored.contains("passiveMotor")
          && draft["enabled"]==false && draft["idealVelocity"]==true
          && draft["points"].toArray()==active["points"].toArray(),"deactivation lost damping or dormant motion");
    const auto solver=gt::analysis::jointDriveModel(f.model,f.task.dynamicOptions);
    const auto& motors=solver.findConstraint(f.joint)->motors;
    check(!motors.empty() && motors.front().axis=="rotation" && motors.front().mode=="velocity"
          && motors.front().enabled && motors.front().kd==3. && motors.front().points.front()[2]==0.,
          "solver did not receive the restored damper");
    f.edit("rotation",{{"enabled",false}});
    check(f.read("rotation")==restored,"repeated cancellation removed the passive damper or motion draft");
    f.edit("rotation",{{"enabled",true}});
    check(f.read("rotation")==active,"reopening the dormant ideal motion lost settings");
    f.edit("rotation",{{"controlMode","velocity"},{"motorLimitsEnabled",true},{"points",Array{QJsonValue(Array{0,0})}}});
    check(f.read("rotation")["curveActive"]==true && f.read("rotation")["showZeroSpeed"]==true,
          "an explicitly activated zero-speed command should stay visible");
    const auto finite=f.read("rotation");
    f.edit("rotation",{{"enabled",false}});
    f.edit("rotation",{{"enabled",true}});
    check(f.read("rotation")==finite,"reopening an explicit finite zero-speed curve changed it to a damper");
}

void checkFirstActivation() {
    for (const char* mode : {"position","velocity"}) {
        Fixture f;
        const Array blank{QJsonValue(Array{0,0})};
        const Array movement{Array{0,0},Array{1,.2}};
        f.create({f.axis("rotation",{{"mode",mode},{"enabled",false},{"points",blank},{"limit",8.}}),
                  f.axis("translation",{{"points",blank}})});
        f.edit("rotation",{{"enabled",true}});
        auto active=f.read("rotation");
        check(active["controlMode"]==mode && active["curveActive"]==true && active["mode"]=="ideal"
              && active["pointCount"]==2,"activating an unused servo enabled limits");
        f.edit("rotation",{{"mode",mode},{"enabled",false},{"points",blank},{"limit",8.}});
        f.edit("rotation",{{"controlMode",mode},{"points",movement}});
        active=f.read("rotation");
        check(active["controlMode"]==mode && active["curveActive"]==true && active["mode"]=="ideal",
              "a new motion on an unused servo must be active and unlimited");
        f.edit("rotation",{{"mode",mode},{"enabled",false},{"points",blank},{"limit",8.}});
        f.edit("rotation",{{"controlMode",mode},{"points",movement},{"motorLimitsEnabled",true}});
        active=f.read("rotation");
        check(active["curveActive"]==true && active["mode"]==mode && active["limit"]==8,
              "explicit activation with limits lost the saved settings");
        f.edit("rotation",{{"enabled",false}});
        check(f.read("rotation")["active"]==false,"an axis without a damper remained active");
        f.edit("rotation",{{"enabled",true}});
        check(f.read("rotation")==active,"restoring a nonempty saved motion lost its controller");
    }
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc,argv);
    try {
        checkMotion();
        checkPassiveMotor();
        checkFirstActivation();
        std::cout << "AI joint drive mode tests passed\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
