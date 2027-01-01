// python tests/run_solid_modeling_integration_tests.py --source tests/AiMixedDriveTests.cpp
// Set CGCS_MIXED_PREPARE=1 and CGCS_MIXED_MODEL to export an unsolved fixture.
// A second run can read that model and take the complete dynamic creation
// arguments from CGCS_MIXED_REQUEST. CGCS_MIXED_TRACE records actual calls.
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QSaveFile>
#include <QSettings>
#include <QTemporaryDir>
#include <QTimer>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
using A = QJsonArray;
using O = QJsonObject;
using gt::model::GeneralizedNode;
using gt::model::GuiModel;
using gt::analysis::AnalysisTask;

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
ACCESS(Model, GuiModel MainWindow::*, MainWindow::guiModel_)
ACCESS(Tasks, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
#undef ACCESS

void check(bool ok, const QString& message) {
    if (!ok) throw std::runtime_error(message.toStdString());
}

void near(double value, double target, double tol, const QString& name) {
    check(std::abs(value - target) <= tol,
          QString("%1 expected %2, received %3").arg(name).arg(target,0,'g',12).arg(value,0,'g',12));
}

struct Session {
    QString trace = qEnvironmentVariable("CGCS_MIXED_TRACE");
    QString stage = "discover";
    A calls;
    A results;

    void write() const {
        if (trace.isEmpty()) return;
        QSaveFile out(trace);
        check(out.open(QIODevice::WriteOnly), "Cannot open " + trace);
        const auto data = QJsonDocument(O{{"calls",calls},{"verifiedResults",results}}).toJson(QJsonDocument::Indented);
        check(out.write(data) == data.size() && out.commit(), "Cannot write " + trace);
    }

    O call(MainWindow& window, const QString& name, const O& args = {}) {
        const auto result = (window.*member(Registry{})).execute({name, args});
        std::cout << stage.toStdString() << "  " << name.toStdString() << "  " << result.message.toStdString() << '\n';
        calls.append(O{{"stage",stage},{"tool",name},{"arguments",args},{"ok",result.ok},
                       {"message",result.message},{"data",result.data}});
        write();
        check(result.ok, name + " " + result.message + " " +
              QString::fromUtf8(QJsonDocument(result.data).toJson(QJsonDocument::Compact)));
        return result.data;
    }
};

// Triangulated rail, crossheads and carriage. The shapes move with the two
// rigid-body frames. The solver uses their assigned masses and joint anchors.
void box(GeneralizedNode& body, QVector3D lo, QVector3D hi) {
    const int base = int(body.meshVertices.size());
    for (int i = 0; i < 8; ++i)
        body.meshVertices.emplace_back(i & 1 ? hi.x() : lo.x(), i & 2 ? hi.y() : lo.y(), i & 4 ? hi.z() : lo.z());
    constexpr int sides[][4] = {{0,2,3,1},{4,5,7,6},{0,1,5,4},{2,6,7,3},{0,4,6,2},{1,3,7,5}};
    for (const auto& side : sides)
        for (int j : {1,2}) body.meshFaces.push_back({base + side[0], base + side[j], base + side[j+1]});
}

void fixture(GuiModel& model) {
    std::vector<GeneralizedNode> bodies(2);
    auto& base = bodies.front();
    auto& carriage = bodies.back();
    int site = 0;
    const auto makeBody = [&](GeneralizedNode& b, int id, const QString& name, const QColor& color,
                              std::initializer_list<gt::math::Vector3> points) {
        b.id = id;
        b.name = name;
        b.kind = "Rigid body";
        b.mass = 2.f;
        b.appearance.color = color;
        for (auto p : points) {
            auto& n = b.subnodes.emplace_back();
            n.id = ++site;
            n.name = name + QString(" · %1").arg(site);
            n.preciseLocalCoord = p;
            n.localCoord = QVector3D(float(p.x()), float(p.y()), float(p.z()));
        }
    };
    makeBody(base, 1, "横移底座与导轨", QColor("#607D99"),
             {{0,0,0},{0,0,.125},{.5,0,.0625},{.15,-.18,.04},{.15,.18,.04}});
    makeBody(carriage, 2, "升降滑台与压板", QColor("#E6A03A"),
             {{0,0,.25},{0,0,.375},{.5,0,.3125},{.5,0,.375},{.15,-.18,.3125},{.15,.18,.3125}});
    box(base, {-.095f,-.085f,-.025f}, {.18f,.085f,.012f});
    box(base, {-.065f,-.03f,.012f}, {-.015f,.03f,.555f});
    box(base, {.12f,-.195f,.012f}, {.18f,.195f,.04f});
    box(carriage, {-.015f,-.06f,.25f}, {.035f,.06f,.375f});
    box(carriage, {.035f,-.035f,.3125f}, {.53f,.035f,.375f});
    box(carriage, {.13f,-.2f,.3125f}, {.17f,.2f,.3575f});

    model.replaceData(bodies, {}, {}, {}, {}, {}, {});
    check(model.addSupportConstraint("横移底座", 1, {true,true,true}, {}, {true,true,true}) > 0, "moving support");
    check(model.addPrismaticConstraint("竖直升降", {1,2,6,7,3,8,9}, {200.,0.}) > 0, "prismatic joint");
    for (auto p : {QVector3D(.5,0,-.6875), QVector3D(1.5,0,-.6875), QVector3D(.5,1,-.6875),
                   QVector3D(-.25,-.5,-.6875), QVector3D(-.25,.5,-.6875)}) {
        const QString name = site < 14 ? QString("气室底角 %1").arg(site-10) : (site == 14 ? "左卷扬锚点" : "右卷扬锚点");
        check(model.addSingleNode(name, p, 1.f) > 0, "ground node");
        check(model.addSupportConstraint(name, ++site, {true,true,true}, p) > 0, "fixed anchor");
    }

    // The tetrahedron has a fixed 1/2 m² base and an apex at site 8.
    // Its initial height is 1 m. The pressure force on the apex is p/6 N.
    std::vector<int> faces;
    gt::rendering::AssetAppearance skin;
    skin.color = QColor("#36ACAA");
    for (const auto& face : std::vector<std::vector<int>>{{12,14,13},{12,13,8},{12,8,14},{13,14,8}}) {
        const int id = model.addMembraneElement(QString("气室膜面 %1").arg(int(faces.size())+1),
                                               face, 1, 1000., 0., .3, {}, 0., 1000., 1., 0.);
        check(id > 0, "chamber face");
        model.setElementAppearance(id,skin);
        faces.push_back(id);
    }
    const int group = model.addLoadGroup("气室初压");
    const int load = model.addInflationLoad("升降气室", faces, group, gt::model::InflationPressureMode::ConstantPressure,
                                            36., 101325., 1./6., 293.15, 1.e-9,
                                            gt::model::InflationClosureMode::ClosedSurface, false);
    check(load > 0, "chamber load");
    gt::rendering::AssetAppearance tendon;
    tendon.color = QColor("#DF5D42");
    tendon.diameter = .009;
    // Each cable goes from a winch through a separate guide to the carriage.
    // Shortening the initial material length by 2 mm gives a small pretension.
    const double length = std::hypot(.4,.32,.7275) + .2725 - .002;
    for (int i : {0,1}) {
        const int id = model.addElement(i ? "右侧连续索" : "左侧连续索", {15+i,4+i,10+i}, 1, "Cable", 500., length);
        check(id > 0, "continuous tendon");
        model.setElementAppearance(id,tendon);
    }
}

struct Targets {
    int joint = 0, support = 0, load = 0, group = 0;
    std::vector<int> cables;
};

void checkToolDefinitions(MainWindow& w) {
    const auto& tools = w.*member(Registry{});
    for (const auto name : {"analysis.create_dynamic_task", "analysis.update_drives"}) {
        const auto* spec = tools.find(name);
        check(spec, "unregistered drive tool");
        for (bool responses : {false, true}) {
            const auto defs = gt::ai::nativeToolDefinitions({*spec}, responses);
            check(defs.size() == 1, "missing native AI tool");
            auto tool = defs.first().toObject();
            if (!responses) tool = tool.value("function").toObject();
            const auto fields = tool.value("parameters").toObject().value("properties").toObject();
            for (auto key : {"includeDynamics", "driveStepCount", "jointDrives", "cableDrives",
                             "supportDrives", "inflationDrives", "considerCableFriction", "contactStickSlip",
                             "maxNewtonIterations", "massModel", "considerSelfWeight"})
                check(fields.contains(key), QString("Native drive schema omitted %1").arg(key));
            const auto axis = fields["jointDrives"].toObject()["items"].toObject()["properties"].toObject();
            check(axis.contains("controlMode") && axis.contains("motorLimitsEnabled"), "native motor schema");
        }
    }
}

Targets discover(MainWindow& w, Session& session) {
    checkToolDefinitions(w);
    session.call(w, "query.model_summary");
    const auto items = session.call(w, "query.model_items",
        {{"itemTypes", A{"subnodes","constraints","elements","inflationLoads"}}, {"includeSections",false}});
    const auto axes = session.call(w, "analysis.read_drives").value("jointDrives").toArray();
    Targets t;
    for (const auto& value : axes) {
        const auto axis = value.toObject();
        if (axis["axis"] == "translation") t.joint = axis["jointId"].toInt();
    }
    for (const auto& value : items.value("constraints").toArray()) {
        const auto row = value.toObject();
        if (row["subnodeIds"].toArray() == A{1} && row["fixX"].toBool()) t.support = row["id"].toInt();
    }
    for (const auto& value : items.value("elements").toArray()) {
        const auto row = value.toObject();
        if (gt::model::isCableRole(row["role"].toString()) && row["subnodeIds"].toArray().size() == 3)
            t.cables.push_back(row["id"].toInt());
    }
    const auto loads = items.value("inflationLoads").toArray();
    check(loads.size() == 1, "expected one chamber load");
    t.load = loads.first().toObject().value("id").toInt();
    t.group = loads.first().toObject().value("groupId").toInt();
    check(t.joint > 0 && t.support > 0 && t.load > 0 && t.group > 0 && t.cables.size() == 2,
          "query returned an incomplete mixed-drive fixture");
    return t;
}

O request(const Targets& t, bool dynamic) {
    const A position{A{0.,0.},A{.1,0.},A{.9,.08},A{1.,.08}};
    const A velocity{A{0.,0.},A{.2,.10},A{.8,.10},A{1.,0.}};
    const O axis{{"jointId",t.joint},{"axis","translation"},{"controlMode",dynamic ? "velocity" : "position"},
                 {"motorLimitsEnabled",false},{"points",dynamic ? velocity : position}};
    A cables;
    for (int id : t.cables)
        cables.append(O{{"elementId",id},{"segmentIndex",0},{"groupId",1},
                        {"timeDeltaTable",A{A{0.,0.},A{.2,0.},A{.8,-.018},A{1.,-.018}}}});
    const O chamber{{"loadId",t.load},{"points",A{A{0.,0.},A{.5,240.},A{1.,120.}}}};
    const O support{{"constraintId",t.support},{"axis","X"},{"points",A{A{0.,0.},A{.85,.06},A{1.,.06}}}};
    return {{"analysisType","driven"},{"name",dynamic ? "动力 · 速度控制与双索同步收紧" : "静力 · 逐步抬升与气室加压"},
            {"includeDynamics",dynamic},{"totalTime",1.},{"timeStep",.01},{"driveStepCount",40},
            {"outputEveryNSteps",1},{"startFromCurrentState",true},{"considerSelfWeight",false},
            {"activeLoadGroupIds",A{t.group}},{"considerCableFriction",true},{"cableFrictionMu",.12},
            {"linearSolver","lu"},{"dampingRatio",0.},{"maxNewtonIterations",100},
            {"jointDrives",A{axis}},{"cableDrives",cables},{"inflationDrives",A{chamber}},{"supportDrives",A{support}}};
}

O readRequest(const QString& path) {
    QFile f(path);
    check(f.open(QIODevice::ReadOnly), "Cannot open " + path);
    QJsonParseError parse;
    const auto json = QJsonDocument::fromJson(f.readAll(), &parse);
    check(json.isObject(), "Expected a JSON object with analysis.create_dynamic_task arguments. " + parse.errorString());
    return json.object();
}

const AnalysisTask& task(MainWindow& w, int id) {
    const auto& tasks = (w.*member(Tasks{})).tasks;
    const auto it = std::find_if(tasks.begin(),tasks.end(),[id](const auto& t){ return t.id == id; });
    check(it != tasks.end(), "task missing from analysis tree");
    return *it;
}

O only(const O& obj, const QString& key) {
    auto list = obj.value(key).toArray();
    check(list.size() == 1, "expected exactly one " + key);
    return list.first().toObject();
}

// Interpolate the requested knots independently of the drive implementation.
// Velocity commands use the exact integral of their piecewise linear profile.
double target(const A& points, double time, bool integrate = false) {
    check(!points.isEmpty(), "empty requested curve");
    double value = points.first().toArray().at(1).toDouble();
    double prev = 0., sum = 0.;
    for (auto row : points) {
        auto pair = row.toArray();
        check(pair.size() == 2, "provide two-column SI commands");
        const double t = pair[0].toDouble(), end = pair[1].toDouble();
        if (t > prev) {
            const double dt = std::min(t,time) - prev;
            const double y = std::lerp(value, end, dt / (t-prev));
            sum += .5*(value+y)*dt;
            if (time <= t) return integrate ? sum : y;
        }
        value = end;
        prev = t;
    }
    return integrate ? sum + (time-prev)*value : value;
}

void readBack(MainWindow& w, Session& session, int id, const O& input) {
    const double time = input["totalTime"].toDouble() * .5;
    const auto data = session.call(w, "analysis.read_drives", {{"taskId",id},{"atTime",time},{"pointLimit",100}});
    check(data["activeCurveCount"] == 4 && data["cableCurveCount"] == 1, "curve count differs from the editor");
    const auto axis = only(data,"jointDrives");
    const auto cmd = only(input,"jointDrives");
    const bool speed = cmd["controlMode"] == "velocity";
    check(data["includeDynamics"] == input["includeDynamics"] && data["analysisType"] == "driven",
          "analysis method changed");
    if (!input["includeDynamics"].toBool())
        check(data["driveStepCount"] == input["driveStepCount"], "static step count changed");
    check(axis["active"].toBool() && axis["mode"] == "ideal" && axis["controlMode"] == cmd["controlMode"]
          && !axis["motorLimitsEnabled"].toBool(true), "joint selector or ideal mode lost");
    const auto sample = axis["command"].toArray();
    check(sample.size() >= 3,"missing joint command");
    near(sample[1].toDouble(), target(cmd["points"].toArray(), time, speed), 1.e-9, "sampled joint position");
    if (speed) near(sample[2].toDouble(), target(cmd["points"].toArray(),time), 1.e-9, "sampled velocity");
    const auto lines = data["cableDrives"].toArray();
    check(lines.size() == 2 && lines.first().toObject()["groupId"].toInt() > 0
          && lines.first().toObject()["groupId"] == lines.last().toObject()["groupId"], "synchronous cable group");
    const auto curve = input["cableDrives"].toArray().first().toObject()["timeDeltaTable"].toArray();
    for (const auto& value : lines) {
        const auto line = value.toObject();
        check(line["timeDeltaTable"].toArray() == curve, "synchronous cable sequence");
        near(line["commandDeltaLength"].toDouble(),target(curve,time),1.e-10,"sampled cable delta");
    }
    for (const auto key : {"inflationDrives","supportDrives"}) {
        const auto actual = only(data,key)["points"].toArray();
        const auto expected = only(input,key)["points"].toArray();
        check(actual.size() == expected.size(), QString("readback changed %1").arg(key));
        for (int i = 0; i < expected.size(); ++i) {
            const auto a = actual.at(i).toArray(), b = expected.at(i).toArray();
            check(a.size() == 2 && a.last() == b.last(), QString("readback changed %1 command").arg(key));
            near(a.first().toDouble(), b.first().toDouble(), 1.e-13, "step to seconds round trip");
        }
    }
}

void verify(MainWindow& w, Session& session, int id, const O& input, const Targets& ids) {
    readBack(w,session,id,input);
    const auto response = session.call(w, "post.read_drive_results", {{"taskId",id}});
    check(response["completed"].toBool() && response["axisCount"] == 1, "no solved joint response");
    const auto& t = task(w,id);
    const auto& frames = t.staticResult.steps;
    const auto& history = t.dynamicResult.motorHistory;
    check(t.hasResult && t.dynamicResult.completed && frames.size() > 1 && history.size() == 1
          && history.front().samples.size() == frames.size(), "missing replay frames");
    const auto& samples = history.front().samples;
    const auto axis = only(input,"jointDrives");
    const auto air = only(input,"inflationDrives").value("points").toArray();
    const auto support = only(input,"supportDrives").value("points").toArray();
    const auto reel = input["cableDrives"].toArray().first().toObject().value("timeDeltaTable").toArray();
    const bool speed = axis["controlMode"] == "velocity";
    const bool dynamic = input["includeDynamics"].toBool();
    const bool friction = input["considerCableFriction"].toBool();
    const auto& model = w.*member(Model{});
    check(t.dynamicOptions.considerCableFriction == friction, "friction setting changed");
    if (friction) {
        const auto reports = session.call(w,"post.read_cable_friction", {{"taskId",id}});
        check(reports["total"] == 2 && reports["frameCount"].toInt() == int(frames.size()),
              "missing friction histories for paired guides");
    }
    if (!dynamic) check(t.dynamicResult.completedSteps == input["driveStepCount"].toInt(), "static interval count");
    near(frames.back().loadFactor, input["totalTime"].toDouble(), 1.e-9, "last frame time");
    double pressurePeak = 0., positionError = 0., lift = 0., travel = 0.;
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& step = frames[i];
        const auto& frame = step.formFindingResult;
        const auto& sample = samples[i];
        const double time = step.loadFactor;
        const double dx = target(support,time);
        const double dz = target(axis["points"].toArray(),time,speed);
        const double pressure = 36. + target(air,time);
        near(time,sample[0],1.e-9,"frame/sensor time");
        near(sample[2],dz,2.e-6,"joint command tracking");
        near(frame.solvedSubnodeCoords.at(1).x(),dx,2.e-6,"support displacement");
        near(frame.solvedSubnodeCoords.at(8).x(),.5+dx,2.e-6,"apex follows moving rail");
        near(frame.solvedSubnodeCoords.at(8).z(),.3125+dz,2.e-6,"apex lift");
        const auto force = std::find_if(frame.frameForces.begin(),frame.frameForces.end(),[&](const auto& f){
            return f.kind == gt::analysis::FrameForce::Kind::Pressure && f.a == 8 && f.b == ids.load;
        });
        check(force != frame.frameForces.end(), "no pressure response at the chamber apex");
        near(force->value.z(),pressure/6.,2.e-5,"chamber force");
        // Verify material balance, including accepted sliding at the two
        // guides. The raw effective rest lengths are present before saving.
        if (friction && i < t.dynamicResult.steps.size()) {
            const auto& contacts = t.dynamicResult.steps[i].frictionContacts;
            check(contacts.size() == 2,"one accepted contact per cable");
            for (const auto& c : contacts) {
                const auto* line = model.findElement(c.elementId);
                check(line != nullptr, "original sliding cable missing");
                near(c.leftRestLength+c.rightRestLength,line->restLength+target(reel,time),1.e-6,"cable material");
            }
        }
        pressurePeak = std::max(pressurePeak,force->value.z());
        lift = std::max(lift,std::abs(sample[2]));
        travel = std::max(travel,std::abs(frame.solvedSubnodeCoords.at(1).x()));
        positionError = std::max(positionError,std::abs(sample[2]-dz));
    }
    session.results.append(O{{"stage",session.stage},{"taskId",id},{"name",t.name},{"includeDynamics",dynamic},
                             {"savedFrames",int(frames.size())},{"peakApexPressureForceN",pressurePeak},
                             {"maxAbsSupportXm",travel},{"maxAbsSliderTravelM",lift},{"maxAbsTrackingErrorM",positionError}});
    session.write();
    std::cout << "Verified " << t.name.toStdString() << ", " << frames.size()
              << " replay frames, peak pressure force " << pressurePeak << " N\n";
}

int run(MainWindow& w, Session& session, const Targets& ids, const O& args, bool dynamic) {
    session.stage = dynamic ? "dynamic" : "quasiStatic";
    check(args["includeDynamics"] == dynamic, "expected explicit includeDynamics in creation request");
    auto create = args;
    if (!dynamic) {
        // Start with lower pressure, then replace only that command. The
        // other three channels must remain active and retain their grouping.
        auto air = only(create,"inflationDrives");
        air["points"] = A{A{0.,0.},A{1.,60.}};
        create["inflationDrives"] = A{air};
    }
    auto params = create;
    if (!dynamic) {
        // The static editor takes drive steps, without a hidden time-step requirement.
        params.remove("totalTime");
        params.remove("timeStep");
        params.remove("outputEveryNSteps");
        params["curveAbscissa"] = "step";
        for (auto key : {"jointDrives", "cableDrives", "inflationDrives", "supportDrives"}) {
            auto commands = params.value(key).toArray();
            for (int i = 0; i < commands.size(); ++i) {
                auto row = commands.at(i).toObject();
                const auto field = row.contains("points") ? "points" : "timeDeltaTable";
                auto curve = row.value(field).toArray();
                for (int k = 0; k < curve.size(); ++k) {
                    auto point = curve.at(k).toArray();
                    point[0] = point.first().toDouble() * params["driveStepCount"].toInt();
                    curve[k] = point;
                }
                row[field] = curve;
                commands[i] = row;
            }
            params[key] = commands;
        }
    }
    const int id = session.call(w,"analysis.create_dynamic_task",params).value("taskId").toInt();
    check(id > 0, "missing created task ID");
    if (!dynamic) {
        readBack(w,session,id,create);
        const auto updated = session.call(w,"analysis.update_drives",{{"taskId",id},{"inflationDrives",args["inflationDrives"]}});
        check(updated["needsSolve"].toBool(), "changed chamber profile did not request a solve");
    }
    readBack(w,session,id,args);
    const auto done = session.call(w, "analysis.run_task",{{"taskId",id}});
    check(done["status"] == "completed" && done["hasResult"].toBool(), "mixed task did not complete");
    verify(w,session,id,args,ids);
    // Inconsistent group commands and an invalid support must fail atomically.
    auto lines = args.value("cableDrives").toArray();
    auto second = lines.last().toObject();
    second["timeDeltaTable"] = A{A{0.,0.}, A{1.,.37}};
    lines[1] = second;
    auto support = only(args,"supportDrives");
    support["constraintId"] = ids.joint;
    for (O bad : {O{{"cableDrives",lines}}, O{{"supportDrives",A{support}}},
                  O{{"driveStepCount",0}}, O{{"inflationDrives",A{O{{"loadId",999},{"points",A{A{0,0},A{1,0}}}}}}}}) {
        bad["taskId"] = id;
        bad["name"] = "must roll back";
        const auto result = (w.*member(Registry{})).execute({"analysis.update_drives",bad});
        check(!result.ok && task(w,id).name == args["name"].toString() && task(w,id).hasResult, "non-atomic edit");
    }
    return id;
}

std::unique_ptr<MainWindow> load(const QString& path) {
    auto w = std::make_unique<MainWindow>();
    QString error;
    if (!w->loadProjectFromPath(path,&error)) throw std::runtime_error(error.toStdString());
    return w;
}

void checkCableSpans(MainWindow& w, Session& session, int cable) {
    session.stage = "cableSpans";
    const O first{{"elementId",cable},{"segmentIndex",1},{"duration",1.},{"deltaLength",-.01}};
    auto second = first;
    second["segmentIndex"] = 2;
    const auto created = session.call(w, "analysis.create_dynamic_task",
        {{"analysisType","driven"},{"totalTime",1.},{"timeStep",.01},{"considerCableFriction",false},
         {"cableDrives",A{second}}});
    const int id = created["taskId"].toInt();
    const auto spans = [&] { return task(w,id).dynamicOptions.robotDynamics["cableDriveSegments"].toArray(); };
    check(spans() == A{2}, "frictionless drive lost its selected span");
    const auto& tools = w.*member(Registry{});
    auto invalid = first;
    invalid["segmentIndex"] = 3;
    auto tooShort = first;
    tooShort["deltaLength"] = -10.;
    for (const auto& lines : {A{first,second}, A{invalid}, A{tooShort}})
        check(!tools.execute({"analysis.update_drives",{{"taskId",id},{"cableDrives",lines}}}).ok
              && spans() == A{2}, "invalid frictionless span edit was accepted or changed the task");

    session.call(w, "analysis.update_drives",
                 {{"taskId",id},{"considerCableFriction",true},{"cableDrives",A{second,first}}});
    const O disable{{"taskId",id},{"considerCableFriction",false}};
    for (const auto* tool : {"analysis.update_drives", "analysis.update_contact_settings"}) {
        const auto result = tools.execute({tool,disable});
        check(!result.ok && result.message.contains("保留一段") && task(w,id).dynamicOptions.considerCableFriction
              && spans() == A{2,1}, "disabled friction while two spans of one cable were driven");
    }
    session.call(w, "analysis.update_drives",
                 {{"taskId",id},{"considerCableFriction",false},{"cableDrives",A{second}}});
    session.call(w, "analysis.update_contact_settings", {{"taskId",id},{"considerCableFriction",true}});
    session.call(w, "analysis.update_drives", disable);
    const auto read = session.call(w, "analysis.read_drives", {{"taskId",id}});
    check(!task(w,id).dynamicOptions.considerCableFriction && only(read,"cableDrives")["segmentIndex"] == 2,
          "toggling friction changed the selected span");
}

void exercise(const QTemporaryDir& dir) {
    const QString base = qEnvironmentVariable("CGCS_MIXED_MODEL",dir.filePath("mixed-base.cgcs"));
    const bool prepare = qEnvironmentVariableIntValue("CGCS_MIXED_PREPARE") != 0;
    Session session;
    if (prepare || !QFile::exists(base)) {
        auto source = std::make_unique<MainWindow>();
        fixture((*source).*member(Model{}));
        check(((*source).*member(Save{}))(base), "cannot save starter model " + base);
    }
    auto w = load(base);
    const auto ids = discover(*w,session);
    check(((*w).*member(Tasks{})).tasks.isEmpty(),"the starter model must not contain previous analyses");
    if (prepare) return;

    const auto path = qEnvironmentVariable("CGCS_MIXED_REQUEST");
    const auto dynamic = path.isEmpty() ? request(ids,true) : readRequest(path);
    const auto equilibrium = request(ids,false);
    const int moving = run(*w,session,ids,dynamic,true);
    const int stepped = run(*w,session,ids,equilibrium,false);
    const auto output = qEnvironmentVariable("CGCS_MIXED_OUTPUT",dir.filePath("mixed-results.cgcs"));
    check(QFileInfo(base).absoluteFilePath() != QFileInfo(output).absoluteFilePath(),
          "keep the starter model and solved project separate");
    check(((*w).*member(Save{}))(output), "cannot save solved project " + output);
    auto reopened = load(output);
    session.stage = "reopen";
    check(((*reopened).*member(Tasks{})).tasks.size() == 2,"unexpected task count on disk");
    verify(*reopened,session,moving,dynamic,ids);
    verify(*reopened,session,stepped,equilibrium,ids);
    checkCableSpans(*reopened, session, ids.cables.front());
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settings;
    QCoreApplication::setOrganizationName("CGCS-AiMixedDrive");
    QCoreApplication::setApplicationName("AiMixedDrive");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,settings.path());
    gt::ui::UiScale::instance().initialize();
    QTimer guard;
    QObject::connect(&guard,&QTimer::timeout,[] {
        for (auto* w : QApplication::topLevelWidgets())
            if (auto* msg = qobject_cast<QMessageBox*>(w); msg && msg->isVisible()) {
                std::cerr << "Unexpected dialog " << msg->text().toStdString() << std::endl;
                std::_Exit(2);
            }
    });
    guard.start(100);
    try {
        check(settings.isValid(),"cannot create temporary settings");
        exercise(settings);
        std::cout << "AI mixed-drive test passed\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "AI mixed-drive test failed " << e.what() << std::endl;
        return 1;
    }
}
