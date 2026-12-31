// Set CGCS_DOME_PROJECT to 带地面索穹顶.cgcs. All edits use a temporary copy.
// python tests/run_solid_modeling_integration_tests.py --source tests/AiLegacyDriveTests.cpp
#include "MainWindow.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMessageBox>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>

namespace {
using gt::analysis::AnalysisTask;
using gt::analysis::DrivenSimulationOptions;
using A = QJsonArray;
using O = QJsonObject;

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Registry, gt::ai::ToolRegistry MainWindow::*, MainWindow::aiToolRegistry_)
ACCESS(State, gt::analysis::AnalysisTaskState MainWindow::*, MainWindow::analysisTaskState_)
ACCESS(Save, bool (MainWindow::*)(const QString&), MainWindow::saveProjectToPath)
#undef ACCESS

void check(bool ok, const QString& why) {
    if (!ok) throw std::runtime_error(why.toStdString());
}

const AnalysisTask& task(MainWindow& w) {
    const auto& tasks = (w.*member(State{})).tasks;
    check(tasks.size() == 3, "unexpected number of tasks");
    const auto it = std::find_if(tasks.begin(), tasks.end(), [](const auto& t) { return t.id == 3; });
    check(it != tasks.end() && it->typeKey == "drivensimulation", "legacy solver or task ID changed");
    return *it;
}

O call(MainWindow& w, const QString& name, const O& args, bool expectSuccess = true) {
    const auto reply = (w.*member(Registry{})).execute({name,args});
    check(reply.ok == expectSuccess, name + " " + reply.message + " " +
          QString::fromUtf8(QJsonDocument(reply.data).toJson(QJsonDocument::Compact)));
    if (!expectSuccess) check(!reply.message.isEmpty(), "failed edit had no diagnostic");
    return reply.data;
}

void checkOptions(const AnalysisTask& t, const DrivenSimulationOptions& old, const QString& name, int steps) {
    const auto& s = t.drivenOptions;
    check(t.name == name && s.stepCount == steps, "name or step count was not applied");
    check(s.driverMode == "line" && s.considerGroundContact && !s.considerSelfWeight
          && s.activeLoadGroupIds == std::vector<int>{1} && s.baseTaskSourceKey == old.baseTaskSourceKey
          && s.baseTaskId == old.baseTaskId && s.baseTaskName == old.baseTaskName
          && s.targetElementId == old.targetElementId && s.targetElementIds == old.targetElementIds
          && s.startLength == old.startLength && s.endLength == old.endLength
          && s.frictionMode == old.frictionMode && s.globalFrictionMu == old.globalFrictionMu
          && s.returnToStart == old.returnToStart && s.contactOptions == old.contactOptions
          && !s.dynamicDrive.value("enabled").toBool(), "loading, base task, contact or targets changed");
    check(s.maxIterations == old.maxIterations && s.solverAlgorithm == old.solverAlgorithm
          && s.autoResidualTolerance == old.autoResidualTolerance && s.residualTolerance == old.residualTolerance
          && s.stepTolerance == old.stepTolerance && s.useCasadi == old.useCasadi
          && s.initialLambda == old.initialLambda && s.lambdaFactor == old.lambdaFactor
          && s.minLambda == old.minLambda && s.maxLambda == old.maxLambda
          && s.finiteDifferenceStep == old.finiteDifferenceStep, "legacy solver settings changed");
    check(s.drivenElementRanges.size() == 36 && old.drivenElementRanges.size() == 36,
          "expected all three twelve-member cable groups");
    for (std::size_t i = 0; i < old.drivenElementRanges.size(); ++i) {
        const auto& expected = old.drivenElementRanges.at(i);
        const auto& row = s.drivenElementRanges.at(i);
        check(row.elementId == expected.elementId && row.segmentIndex == expected.segmentIndex
              && row.startDelta == expected.startDelta && row.endDelta == expected.endDelta
              && row.startStep * old.stepCount == expected.startStep * steps
              && row.endStep * old.stepCount == expected.endStep * steps,
              QString("changed cable range or order at #%1").arg(expected.elementId));
    }
}

void checkSolved(const AnalysisTask& t) {
    check(t.hasResult && t.runtimeStatus == "completed" && t.drivenResult.completedStepCount == 60
          && t.drivenResult.steps.size() == 60, "read, invalid update or rename deleted the original result");
}

// Use 13 rows per page so both page boundaries split a synchronous group.
// Numeric group IDs must remain stable during pagination and after reopening.
using Groups = std::map<int,std::set<int>>;
Groups readGroups(MainWindow& w, const QString& name, int steps, bool solved) {
    constexpr double time = .5;
    Groups members;
    std::set<int> seen;
    std::map<int,int> groupByStart;
    int offset = 0;
    const auto& s = task(w).drivenOptions;
    for (;;) {
        const auto data = call(w,"analysis.read_drives",{{"taskId",3},{"atTime",time},{"offset",offset},{"limit",13}});
        check(data["name"] == name && data["taskId"] == 3 && data["driveStepCount"] == steps
              && data["storageType"] == "drivensimulation" && data["curveAbscissa"] == "seconds"
              && !data["includeDynamics"].toBool(true) && data["hasResult"].toBool(!solved) == solved
              && data["considerGroundContact"].toBool() && data["activeLoadGroupIds"].toArray() == A{1}
              && data["total"] == 36 && data["offset"] == offset, "incomplete legacy drive readback");
        const double duration = data["totalTime"].toDouble();
        check(duration > 0., "missing duration");
        const auto page = data["cableDrives"].toArray();
        check(page.size() == std::min(13,36-offset), "wrong cable page size");
        for (const auto& item : page) {
            const auto row = item.toObject();
            const int id = row["elementId"].toInt();
            const int group = row["groupId"].toInt();
            const auto& r = s.drivenElementRanges.at(offset++);
            check(seen.insert(id).second && id == r.elementId && row["segmentIndex"].toInt(-1) == 0 && group > 0,
                  "duplicate, reordered or ungrouped cable");
            const auto [it, inserted] = groupByStart.emplace(r.startStep,group);
            check(inserted || it->second == group, "group ID changed at page boundary");
            members[group].insert(id);
            const auto points = row["timeDeltaTable"].toArray();
            const double a = duration * r.startStep / steps, b = duration * r.endStep / steps;
            check(points.size() == 2 && points.first().toArray().size() == 2 && points.last().toArray().size() == 2,
                  "legacy knots missing");
            const double expected = std::lerp(r.startDelta,r.endDelta,std::clamp((time-a)/(b-a),0.,1.));
            check(std::abs(points.first().toArray().at(0).toDouble()-a) < 1.e-12
                  && std::abs(points.last().toArray().at(0).toDouble()-b) < 1.e-12
                  && points.first().toArray().at(1).toDouble() == r.startDelta
                  && points.last().toArray().at(1).toDouble() == r.endDelta
                  && std::abs(row["commandDeltaLength"].toDouble(-1.)-expected) < 1.e-10,
                  QString("incorrect time or length command for #%1").arg(id));
        }
        if (data["nextOffset"].isNull()) break;
        check(data["nextOffset"].toInt() == offset && offset < 36, "invalid cursor");
    }
    check(offset == 36 && members.size() == 3 && groupByStart.size() == 3, "legacy schedule incomplete");
    for (const auto& group : members) check(group.second.size() == 12, "expected 12 cables per group");
    return members;
}

void exercise(MainWindow& w, const QTemporaryDir& dir) {
    const auto path = dir.filePath("original-copy.cgcs");
    check(QFile::copy(qEnvironmentVariable("CGCS_DOME_PROJECT"), path), "cannot copy the dome project");
    QString error;
    if (!w.loadProjectFromPath(path,&error)) throw std::runtime_error(error.toStdString());
    const auto initial = task(w).drivenOptions;
    const auto name = task(w).name;
    const auto response = task(w).drivenResult.responseCurveConfig;
    checkOptions(task(w),initial,name,60);
    checkSolved(task(w));
    const auto originalGroups = readGroups(w,name,60,true);
    checkSolved(task(w));

    // A rejected update includes valid edits, so a partial commit is observable.
    call(w,"analysis.update_drives",{{"taskId",3},{"name","错误请求"},{"driveStepCount",0}},false);
    const A conflict{
        O{{"elementId",initial.targetElementIds.at(0)},{"groupId",7},{"timeDeltaTable",A{A{0.,0.},A{1.,1.}}}},
        O{{"elementId",initial.targetElementIds.at(1)},{"groupId",7},{"timeDeltaTable",A{A{0.,0.},A{1.,2.}}}}
    };
    call(w,"analysis.update_drives",{{"taskId",3},{"name","错误分组"},{"driveStepCount",120},
                                    {"cableDrives",conflict}},false);
    checkOptions(task(w),initial,name,60);
    checkSolved(task(w));
    check(readGroups(w,name,60,true) == originalGroups, "rejected updates changed original membership");

    const QString revised = "索穹顶 · 三组同步放索";
    const auto rename = call(w,"analysis.update_drives",{{"taskId",3},{"name",revised}});
    check(rename["storageType"] == "drivensimulation" && !rename["needsSolve"].toBool(true)
          && rename["completed"].toBool() && rename["frameCount"] == 60, "incorrect rename response");
    checkOptions(task(w),initial,revised,60);
    checkSolved(task(w));
    check(readGroups(w,revised,60,true) == originalGroups,"rename changed group IDs");

    // Double the grid so all old knots remain exactly representable.
    const auto resampled = call(w,"analysis.update_drives",{{"taskId",3},{"driveStepCount",120}});
    check(resampled["storageType"] == "drivensimulation" && resampled["needsSolve"].toBool(),
          "resampling returned wrong storage type or stale result status");
    checkOptions(task(w),initial,revised,120);
    check(!task(w).hasResult && task(w).runtimeStatus == "pending" && task(w).drivenResult.steps.empty(),
          "resampling retained stale frames");
    const auto& curve = task(w).drivenResult.responseCurveConfig;
    check(curve.targetId == response.targetId && curve.component == response.component
          && curve.responseType == response.responseType, "lost original response selection");
    check(readGroups(w,revised,120,false) == originalGroups, "resampling changed group IDs");

    const auto out = dir.filePath("edited.cgcs");
    check((w.*member(Save{}))(out), "cannot save edited copy");
    if (!w.loadProjectFromPath(out,&error)) throw std::runtime_error(error.toStdString());
    checkOptions(task(w),initial,revised,120);
    check(!task(w).hasResult && readGroups(w,revised,120,false) == originalGroups, "saved drives failed round trip");
}
} // namespace

int main(int argc, char** argv) {
    if (qEnvironmentVariableIsEmpty("CGCS_DOME_PROJECT")) {
        std::cout << "Skipped legacy drive test (set CGCS_DOME_PROJECT)\n";
        return 0;
    }
    QStandardPaths::setTestModeEnabled(true);
    QApplication app(argc,argv);
    QTemporaryDir dir;
    if (!dir.isValid()) return 1;
    QCoreApplication::setOrganizationName("CGCS-AiLegacyDrive");
    QCoreApplication::setApplicationName("AiLegacyDrive");
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,dir.path());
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
        MainWindow w;
        exercise(w,dir);
        std::cout << "Passed AI dome read, rollback, rename, 60 to 120 steps and reopen\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "FAILED " << e.what() << std::endl;
        return 1;
    }
}
