#include "dialogs/RobotWorkbench.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiLanguage.h"

#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QJsonDocument>
#include <QJsonArray>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QSaveFile>
#include <QScreen>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QTabWidget>
#include <QTemporaryDir>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gt::ui {
namespace {
using Obj = QJsonObject;
QString t(const char *zh, const char *en) { return QString::fromUtf8(isEnglish() ? en : zh); }
void require(bool ok, const QString &msg) {
    if (!ok)
        throw std::runtime_error(msg.toStdString());
}
QByteArray contents(const QString &path, qint64 limit = 8000000) {
    QFile f(path);
    require(f.open(QIODevice::ReadOnly) && f.size() > 0 && f.size() <= limit,
            t("文件无法读取、为空或过大", "Unreadable, empty or oversized file") + " · " +
                QFileInfo(path).fileName());
    return f.readAll();
}
Obj parse(const QByteArray &bytes) {
    QJsonParseError err;
    auto doc = QJsonDocument::fromJson(bytes, &err);
    require(doc.isObject(), QString("JSON · %1 (%2)").arg(err.errorString()).arg(err.offset));
    return doc.object();
}
void write(const QString &path, const QByteArray &bytes) {
    QSaveFile f(path);
    require(f.open(QIODevice::WriteOnly) && f.write(bytes) == bytes.size() && f.commit(),
            t("文件保存失败", "Cannot save file") + " · " + path);
}
QDir roboticsAssets() {
    return QDir(QCoreApplication::applicationDirPath() + "/tools/robotics");
}
bool fourLegProfile(const QString &key) {
    return key == "go2" || key == "flip" || key == "quad" || key == "quadFlip";
}
bool internalModel(const QString &key) { return key == "hopper" || key == "pendulum"; }
QString scenarioProfile(const QString &key) {
    return key == "quadFlip" ? "flip"
           : key == "quad"   ? "go2"
                             : (internalModel(key) || fourLegProfile(key) ? key : QString("passive"));
}
Obj scenarioRecord(const Obj &cfg, const QString &file, const QByteArray &source, const Obj &result = {}) {
    Obj record{{"config", cfg}, {"file", file}, {"source", QString::fromLatin1(source.toBase64())}};
    if (!result.isEmpty())
        record["result"] = result;
    return record;
}
Obj controlDefaults(const QString &active, Obj cfg) {
    cfg.remove("model");
    cfg["iterations"] = cfg.value("iterations").toInt();
    if (active == "cables") {
        cfg["targetTime"] = cfg.value("targetTime").toDouble(.355);
        return cfg;
    }
    cfg.remove("targetTime");
    cfg["profile"] = scenarioProfile(active);
    cfg["en"] = isEnglish();
    cfg["floating"] = cfg.value("floating").toBool(active == "quad" || active == "biped");
    cfg["floor"] = cfg.value("floor").toBool(active != "pendulum");
    cfg["closedLoop"] = cfg.value("closedLoop").toBool();
    cfg["selfCollision"] = cfg.value("selfCollision").toBool();
    cfg["duration"] = cfg.value("duration").toDouble(2.2);
    cfg["dt"] = cfg.value("dt").toDouble(.001);
    cfg["groundStiffness"] = cfg.value("groundStiffness").toDouble(400000);
    cfg["groundDamping"] = cfg.value("groundDamping").toDouble(500);
    cfg["footTangentialCompliance"] = cfg.value("footTangentialCompliance").toDouble();
    cfg["contactIterations"] = cfg.value("contactIterations").toInt(24);
    cfg["impulseTolerance"] = cfg.value("impulseTolerance").toDouble(1.e-8);
    cfg["maxInternalStep"] = cfg.value("maxInternalStep").toDouble();
    cfg["gravity"] = cfg.value("gravity").toDouble(9.81);
    cfg["friction"] = cfg.value("friction").toDouble(-1);
    return cfg;
}
void presetInputs(const QDir &assets, const QString &active, Obj &cfg, QString &sourceName, QByteArray &xml) {
    if (active == "biped" || active == "humanoid" || active == "quad" || active == "quadFlip") {
        auto stem = active == "biped"      ? QString("Biped")
                    : active == "humanoid" ? QString("Humanoid")
                                           : QString("Quadruped");
        cfg = parse(
            contents(assets.filePath(active == "quadFlip" ? "QuadrupedFlip.json" : stem + ".json")));
        sourceName = stem + ".urdf";
        xml = contents(assets.filePath(sourceName));
    } else if (active == "go2" || active == "flip") {
        cfg["closedLoop"] = true;
        cfg["selfCollision"] = true;
    } else if (active == "cables") {
        sourceName = "Jump.cgcs";
        xml = contents(assets.filePath(sourceName), 100000000);
    } else if (active == "passive") {
        sourceName = "lever.urdf";
        xml = contents(assets.filePath(sourceName));
        cfg = parse(
            R"({"duration":1.8,"servos":{"hinge":{"kp":42,"kd":2,"limit":6,"power":20,"speed":9,"points":[[0,0,0,0],[0.3,-0.5,0,0],[1,0.65,0,0],[1.65,0,0,0]]}}})");
    }
}

class Workbench final : public QDialog {
    const QDir assets = roboticsAssets();
    QTemporaryDir temp;
    SaveRobotState store;
    Obj library, currentResult;
    QString active, sourceName, lastDir;
    QByteArray xml;
    bool loading = true, dirty = false, cancelled = false;
    QProcess *process = new QProcess(this);
    QComboBox *mode = new QComboBox;
    QWidget *settings = new QWidget;
    QVBoxLayout *right = new QVBoxLayout;
    QWidget *view = nullptr;
    QLabel *intro = new QLabel, *modelName = new QLabel, *summary = new QLabel, *status = new QLabel;
    QCheckBox *floating = new QCheckBox(t("浮动基座 (URDF)", "Floating base (URDF)")),
              *floor = new QCheckBox(t("水平地面", "Ground")),
              *closed = new QCheckBox(t("闭环姿态与触地反馈", "Attitude / contact feedback")),
              *self = new QCheckBox(t("自碰撞", "Self collision"));
    QDoubleSpinBox *duration, *step, *friction, *stiffness, *damping, *gravity, *target, *maxStep, *tangent,
        *tolerance;
    QSpinBox *sweeps = new QSpinBox;
    QSpinBox *iters = new QSpinBox;
    QPlainTextEdit *input = new QPlainTextEdit, *log = new QPlainTextEdit;
    QPushButton *browse, *geometry, *motors, *solve, *stop, *save, *folder, *apply, *restore, *inspect;
    QTabWidget *pages = new QTabWidget;
    QGroupBox *events = new QGroupBox(t("最长腾空段 · 回放定位", "Longest flight · Replay"));
    QLabel *landingInfo = new QLabel;
    QPushButton *takeoff = nullptr, *apex = nullptr, *touchdown = nullptr;
    bool cable() const { return active == "cables"; }
    bool go() const { return fourLegProfile(active); }
    bool builtin() const { return internalModel(active); }
    void message(const QString &msg, bool bad = false) {
        status->setStyleSheet(bad ? "color:#c44736;font-weight:600" : "");
        status->setText(msg);
    }
    template <typename F> void attempt(F fn) {
        try {
            fn();
        } catch (const std::exception &e) {
            message(QString::fromUtf8(e.what()), true);
        }
    }
    void display(const Obj &obj) {
        if (view) {
            right->removeWidget(view);
            delete view;
        }
        view = robots::resultsView(obj, this);
        right->insertWidget(1, view, 1);
        const auto m = obj["summary"].toObject()["metrics"].toObject();
        events->setVisible(m["flight"].toDouble() > .01);
        if (!events->isHidden()) {
            touchdown->setEnabled(m["touchdown"].isDouble());
            auto mm = [&](const char *field) { return QString::number(m[field].toDouble() * 1000, 'f', 2); };
            QStringList lines;
            lines << t("最大足端净空 %1 mm　滑移 %2 mm", "Foot clearance %1 mm · Slip %2 mm")
                         .arg(mm("peakFootClearance"), mm("maxFootSlip"));
            lines << t("峰值地反力 %1 N　压入 %2 mm", "Peak load %1 N · Depth %2 mm")
                         .arg(QString::number(m["peakGroundForce"].toDouble(), 'f', 1), mm("maxPenetration"));
            lines << t("非足部触地 %1 ms　末段稳定支撑 %2 ms", "Other contacts %1 ms · Stable support %2 ms")
                         .arg(mm("nonFootContactTime"), mm("stableSupportTime"));
            landingInfo->setText(lines.join("\n"));
        }
    }
    void goToEvent(int which) {
        auto *slider = view->findChild<QSlider *>("robotSeek");
        if (!slider)
            return;
        auto *play = view->findChild<QPushButton *>("robotPlay");
        if (play && play->property("playing").toBool())
            play->click();
        const auto m = currentResult["summary"].toObject()["metrics"].toObject();
        const auto frames = currentResult["playback"].toObject()["frames"].toArray();
        const auto start = m["takeoff"].toDouble();
        const auto end = m["touchdown"].toDouble(start + m["flight"].toDouble());
        int best = 0;
        double cost = 1.e50;
        for (int i = 0; i < frames.size(); ++i) {
            auto frame = frames.at(i).toArray();
            const double time = frame.at(0).toDouble();
            if (which == 1 && (time < start || time > end))
                continue;
            const double diff = which == 1 ? -frame.at(4).toArray().at(2).toDouble()
                                           : std::abs(time - (which == 0 ? start : end));
            if (diff < cost) {
                best = i;
                cost = diff;
            }
        }
        slider->setValue(best);
    }
    void stale() {
        if (loading)
            return;
        dirty = true;
        if (!currentResult.isEmpty()) {
            currentResult = {};
            apply->setEnabled(false);
            restore->setEnabled(false);
            summary->setText(t("输入已变更，请重新计算", "Inputs changed. Run again."));
            display({});
        }
    }
    Obj config() const {
        Obj cfg = parse(input->toPlainText().toUtf8());
        cfg.remove("model");
        if (cable()) {
            cfg["targetTime"] = target->value();
            cfg["iterations"] = iters->value();
            return cfg;
        }
        cfg["profile"] = scenarioProfile(active);
        cfg["floating"] = floating->isChecked();
        cfg["floor"] = floor->isChecked();
        cfg["closedLoop"] = closed->isChecked();
        cfg["selfCollision"] = self->isChecked();
        cfg["duration"] = duration->value();
        cfg["dt"] = step->value() * .001;
        cfg["groundStiffness"] = stiffness->value();
        cfg["groundDamping"] = damping->value();
        cfg["contactIterations"] = sweeps->value();
        cfg["footTangentialCompliance"] = tangent->value();
        cfg["impulseTolerance"] = tolerance->value();
        cfg["maxInternalStep"] = maxStep->value() * .001;
        cfg["friction"] = friction->value() == friction->minimum() ? -1. : friction->value();
        cfg["gravity"] = gravity->value();
        cfg["iterations"] = iters->value();
        cfg["en"] = isEnglish();
        return cfg;
    }
    void advanced(Obj cfg) {
        for (auto name :
             {"profile", "model", "floating", "floor", "closedLoop", "selfCollision", "duration", "dt",
              "groundStiffness", "groundDamping", "friction", "gravity", "iterations", "en", "targetTime",
              "footTangentialCompliance", "contactIterations", "impulseTolerance", "maxInternalStep"})
            cfg.remove(name);
        input->setPlainText(QString::fromUtf8(QJsonDocument(cfg).toJson()));
    }
    Obj materialize(const QString &dir) const {
        auto cfg = config();
        if (builtin()) {
            cfg["model"] = active;
            return cfg;
        }
        require(!xml.isEmpty(), t("请先选择模型文件。", "Select a model first."));
        auto path = QDir(dir).filePath(cable()                  ? "source.cgcs"
                                       : xml.contains("<robot") ? "model.urdf"
                                                                : "model.xml");
        write(path, xml);
        cfg["model"] = path;
        return cfg;
    }
    Obj record() const { return scenarioRecord(config(), sourceName, xml, currentResult); }
    bool commitState() {
        if (!store)
            return true;
        try {
            library[active] = record();
            store({{"version", 1}, {"active", active}, {"scenarios", library}});
            dirty = false;
            message(t("已写入当前工程。关闭此窗口后请保存 .cgcs。",
                      "Attached to this project. Close this window and save the .cgcs file."));
            return true;
        } catch (const std::exception &e) {
            message(QString::fromUtf8(e.what()), true);
            return false;
        }
    }
    void showResults() {
        if (currentResult.isEmpty())
            return;
        auto summaryObj = currentResult["summary"].toObject();
        summary->setText(t("计算结果", "Simulation results") +
                         QString("    ·    %1 DOF    ·    %2 ms")
                             .arg(summaryObj["dof"].toInt())
                             .arg(summaryObj["dt"].toDouble() * 1000, 0, 'g', 6));
        if (summaryObj["substeps"].toInt() > 1)
            summary->setText(
                summary->text() +
                t("    ·    每步 %1 个子步", "    ·    %1 substeps").arg(summaryObj["substeps"].toInt()));
        display(currentResult);
        apply->setEnabled(summaryObj["iterations"].toArray().size() > 1);
        restore->setEnabled(true);
    }
    void preview() {
        require(temp.isValid(), t("临时目录不可用。", "Temporary folder unavailable."));
        if (cable()) {
            summary->setText(t("索驱动优化结果保存在独立的 CGCS 工程中。",
                               "Cable optimization results are saved to a separate CGCS project."));
            display({});
            return;
        }
        auto data = robots::preview(materialize(temp.path()));
        summary->setText(t("初始构形 · %1 连杆 · %2 速度自由度 · %3 kg · %4 碰撞体",
                           "Initial pose · %1 links · %2 DOF · %3 kg · %4 shapes")
                             .arg(data["linkCount"].toInt())
                             .arg(data["dof"].toInt())
                             .arg(data["mass"].toDouble(), 0, 'g', 7)
                             .arg(data["shapes"].toInt()));
        display(data);
    }
    void defaults(Obj &cfg) {
        presetInputs(assets, active, cfg, sourceName, xml);
        // Only the interactive workbench probes for the optional external Go2 model.
        if (active == "go2" || active == "flip") {
            const auto file = assets.absoluteFilePath("../../../robot-models/go2.xml");
            if (QFileInfo::exists(file)) {
                sourceName = "go2.xml";
                xml = contents(file);
            }
        }
    }
    void select(const QString &key, bool reset = false) {
        if (!active.isEmpty() && !reset) {
            try {
                library[active] = record();
            } catch (const std::exception &e) {
                QSignalBlocker block(mode);
                mode->setCurrentIndex(mode->findData(active));
                message(QString::fromUtf8(e.what()), true);
                return;
            }
        }
        loading = true;
        active = key;
        xml.clear();
        sourceName.clear();
        lastDir.clear();
        summary->clear();
        restore->setText(cable() ? t("打开结果工程", "Open project") : t("显示结果", "Results"));
        folder->setEnabled(false);
        restore->setEnabled(false);
        apply->setEnabled(false);
        log->clear();
        const auto saved = reset ? Obj{} : library.value(active).toObject();
        Obj cfg = saved["config"].toObject();
        currentResult = saved["result"].toObject();
        display({});
        message("");
        if (saved.isEmpty())
            attempt([&] { defaults(cfg); });
        else {
            sourceName = saved["file"].toString();
            xml = QByteArray::fromBase64(saved["source"].toString().toLatin1());
        }
        cfg = controlDefaults(active, cfg);
        bool custom = !go() && !builtin() && !cable();
        modelName->setText(builtin()              ? mode->currentText()
                           : sourceName.isEmpty() ? t("未选择模型", "No model")
                                                  : sourceName);
        browse->setEnabled(!builtin());
        geometry->setEnabled(!cable() && !builtin() && !xml.isEmpty());
        motors->setEnabled(!cable() && (builtin() || !xml.isEmpty()));
        inspect->setEnabled(!cable());
        floating->setEnabled(custom || go());
        floating->setChecked(cfg["floating"].toBool());
        floor->setChecked(cfg["floor"].toBool());
        closed->setEnabled(go() || custom);
        closed->setChecked(cfg["closedLoop"].toBool());
        self->setChecked(cfg["selfCollision"].toBool());
        duration->setValue(cfg["duration"].toDouble());
        step->setValue(cfg["dt"].toDouble() * 1000);
        stiffness->setValue(cfg["groundStiffness"].toDouble());
        damping->setValue(cfg["groundDamping"].toDouble());
        tangent->setValue(cfg["footTangentialCompliance"].toDouble());
        sweeps->setValue(cfg["contactIterations"].toInt());
        tolerance->setValue(cfg["impulseTolerance"].toDouble());
        maxStep->setValue(cfg["maxInternalStep"].toDouble() * 1000);
        gravity->setValue(cfg["gravity"].toDouble());
        friction->setValue(cfg["friction"].toDouble());
        iters->setMaximum(cable() ? 12 : 32);
        iters->setValue(cfg["iterations"].toInt());
        iters->setEnabled(active != "pendulum");
        target->setValue(cfg["targetTime"].toDouble());
        target->setEnabled(cable());
        duration->setEnabled(!cable());
        step->setEnabled(!cable());
        maxStep->setEnabled(!cable());
        if (auto *form = qobject_cast<QFormLayout *>(pages->widget(0)->layout())) {
            form->setRowVisible(target, cable());
            for (auto *x : {duration, step, maxStep})
                form->setRowVisible(x, !cable());
        }
        closed->setVisible(!builtin() && !cable());
        pages->setTabEnabled(1, !cable());
        pages->setCurrentIndex(0);
        intro->setText(
            cable()
                ? t("按原工程时间网格复算，优化索原长时程幅值。目标为指定时刻的刚体参考点质量加权平均高度。",
                    "Use project steps. Optimize cable drive amplitude for weighted height at the target "
                    "time.")
            : go() ? t("浮动四足 · 动作由腿部关节驱动。可调整相位、前馈、反馈与接触条件。",
                       "Floating quadruped. Adjust timing, feedforward, feedback and contact.")
            : active == "humanoid"
                ? t("人形样机 · 髋侧摆、髋膝踝和肩肘共 12 个驱动轴。姿态反馈在落地后介入。",
                    "Humanoid with 12 axes including hip roll, shoulders and elbows. Attitude feedback after "
                    "touchdown.")
            : active == "biped"  ? t("七连杆双足 · 六轴髋膝踝伺服。可编辑初始姿态与每个关节的控制时程。",
                                     "Seven-link biped with six hip, knee and ankle servos. Edit the pose and "
                                      "joint trajectories.")
            : active == "hopper" ? t("单腿 · 联合优化伸展行程、时间和弹簧刚度。",
                                     "Spring leg. Optimize stroke, extension time and stiffness.")
            : active == "pendulum"
                ? t("双摆 · 无阻尼自由运动，检查能量漂移。", "Undamped pendulum. Inspect energy drift.")
                : t("从单臂模板建模，或导入独立 URDF / MJCF。模型以副本嵌入工程。",
                    "Start from a lever or import a standalone URDF / MJCF. A copy is embedded in the "
                    "project."));
        advanced(cfg);
        loading = false;
        if (!currentResult.isEmpty())
            showResults();
        else if (!xml.isEmpty() || builtin())
            attempt([&] { preview(); });
        else
            summary->setText(t("请选择本机的独立模型文件。", "Choose a local standalone model."));
        if (reset)
            dirty = true;
    }

    void importFile() {
        auto path = QFileDialog::getOpenFileName(this, t("选择模型", "Select model"), {},
                                                 cable() ? "CGCS (*.cgcs)" : "Robot (*.urdf *.xml *.mjcf)");
        if (path.isEmpty())
            return;
        auto bytes = contents(path, cable() ? 100000000 : 8000000);
        Obj cfg = config();
        if (!cable()) {
            require(temp.isValid(), "No temporary folder");
            const auto test = temp.filePath("import.xml");
            write(test, bytes);
            cfg["model"] = test;
            if (!go())
                cfg["floating"] = false;
            for (auto k : {"servos", "qpos", "qvel", "parameters", "footLinks"})
                cfg.remove(k);
            robots::preview(cfg);
        }
        stale();
        xml = bytes;
        sourceName = QFileInfo(path).fileName();
        modelName->setText(sourceName);
        if (!go()) {
            const QSignalBlocker guard(floating);
            floating->setChecked(false);
        }
        advanced(cfg);
        closed->setChecked(false);
        motors->setEnabled(!cable());
        geometry->setEnabled(!cable());
        preview();
        message(t("已导入模型副本，请检查初始状态与驱动。",
                  "Imported a copy. Check the initial pose and controls."));
    }
    void run() {
        require(process->state() == QProcess::NotRunning, "Already running");
        if (!cable()) {
            auto cfg = materialize(temp.path());
            robots::preview(cfg);
            require(
                friction->value() == friction->minimum() || friction->value() >= 0,
                t("摩擦系数应为非负数，或选用模型值。", "Use model friction or a non-negative coefficient."));
        }
        auto dest = (QStandardPaths::isTestModeEnabled()
                         ? temp.path()
                         : QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)) +
                    "/CGCS/Robots/" + QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz");
        require(!QFileInfo::exists(dest) && QDir().mkpath(dest),
                t("无法新建结果目录", "Cannot create results folder"));
        auto cfg = materialize(dest);
        write(dest + "/config.json", QJsonDocument(cfg).toJson());
        lastDir = dest;
        log->clear();
        cancelled = false;
        log->appendPlainText(dest);
        settings->setEnabled(false);
        stop->setEnabled(true);
        solve->setEnabled(false);
        folder->setEnabled(false);
        apply->setEnabled(false);
        save->setEnabled(false);
        restore->setEnabled(false);
        message(t("正在求解…", "Solving…"));
        process->start(QCoreApplication::applicationFilePath(),
                       cable() ? QStringList{"--cable-jump", cfg["model"].toString(), dest + "/Robot.cgcs",
                                             QString::number(target->value(), 'g', 12),
                                             QString::number(iters->value())}
                               : QStringList{"--robot-dynamics", dest + "/config.json", dest + "/run"});
    }
    void finished(bool success) {
        settings->setEnabled(true);
        stop->setEnabled(false);
        solve->setEnabled(true);
        folder->setEnabled(!lastDir.isEmpty());
        save->setEnabled(bool(store));
        restore->setEnabled(!currentResult.isEmpty());
        apply->setEnabled(currentResult.value("summary").toObject()["iterations"].toArray().size() > 1);
        if (!success) {
            message(cancelled ? t("已停止，本次结果未写入。", "Stopped. No new result saved.")
                              : t("求解未完成，请查看日志。", "Run incomplete. Review the log."),
                    !cancelled);
            return;
        }
        attempt([&] {
            if (cable()) {
                require(QFileInfo::exists(lastDir + "/Robot.cgcs"), "No cable result");
                restore->setEnabled(true);
            } else {
                const auto dir = lastDir + "/run/";
                auto metrics = parse(contents(dir + "result.json"));
                auto frames = parse(contents(dir + "frames.json", 256000000));
                auto csv = contents(dir + "history.csv", 64000000);
                require(!frames["frames"].toArray().isEmpty(), "Missing replay frames");
                currentResult = {{"summary", metrics}, {"playback", frames}, {"csv", QString::fromUtf8(csv)}};
                showResults();
            }
            dirty = true;
            if (store && !commitState())
                return;
            message(cable() ? t("完成，点击“打开结果工程”查看索力和动画。",
                                "Open the new project for cable forces and animation.")
                    : store ? t("计算完成，已写入当前工程。请保存 .cgcs。",
                                "Done. Save the .cgcs file to keep these results.")
                            : t("计算完成", "Completed"));
        });
    }
    void optimize() {
        auto cfg = config();
        auto summaryObj = currentResult["summary"].toObject();
        auto values = summaryObj["parameters"].toArray();
        if (values.isEmpty())
            return;
        cfg["parameters"] = values;
        stale();
        advanced(cfg);
        iters->setValue(0);
        preview();
        message(
            t("已采用优化后的参数。再次计算可核对结果。", "Optimized parameters applied. Run to verify."));
    }
    bool confirmClose() {
        if (process->state() != QProcess::NotRunning) {
            if (QMessageBox::question(
                    this, "CGCS", t("计算尚未完成，确定停止并关闭？", "Stop the current solve and close?")) !=
                QMessageBox::Yes)
                return false;
            cancelled = true;
            process->kill();
            process->waitForFinished(3000);
        }
        if (!store || !dirty)
            return true;
        if (commitState())
            return true;
        return QMessageBox::question(this, "CGCS",
                                     t("输入未保存，放弃修改并关闭？", "Discard invalid edits and close?")) ==
               QMessageBox::Yes;
    }
    void reject() override {
        if (confirmClose())
            QDialog::reject();
    }
    void closeEvent(QCloseEvent *e) override {
        if (confirmClose()) {
            QDialog::reject();
            e->accept();
        } else
            e->ignore();
    }

  public:
    Workbench(QWidget *parent, const Obj &state, SaveRobotState sink)
        : QDialog(parent), store(std::move(sink)), library(state["scenarios"].toObject()) {
        setWindowTitle(t("机器人动力学", "Robot dynamics") + " · CGCS");
        setAttribute(Qt::WA_DeleteOnClose);
        setWindowModality(Qt::WindowModal);
        setObjectName("robotWorkbench");
        auto *outer = new QVBoxLayout(this);
        outer->setContentsMargins(14, 12, 14, 12);
        auto *split = new QSplitter(Qt::Horizontal);
        outer->addWidget(split, 1);
        auto *left = new QVBoxLayout(settings);
        left->setContentsMargins(0, 0, 6, 0);
        auto *scroll = new QScrollArea;
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidgetResizable(true);
        scroll->setWidget(settings);
        scroll->setMinimumWidth(320);
        split->addWidget(scroll);
        auto *canvas = new QWidget;
        canvas->setLayout(right);
        right->setContentsMargins(7, 0, 0, 0);
        summary->setWordWrap(true);
        summary->setTextFormat(Qt::PlainText);
        summary->setStyleSheet("font-weight:600;padding:4px");
        right->addWidget(summary);
        split->addWidget(canvas);
        split->setStretchFactor(1, 1);
        split->setSizes({365, 800});
        auto *header = new QLabel(t("机器人模型与动作", "Robot model and motion"));
        header->setStyleSheet("font-weight:600; font-size:15px");
        left->addWidget(header);
        mode->setObjectName("robotMode");
        mode->addItem(t("双足 · 下蹲起跳", "Biped · squat jump"), "biped");
        mode->addItem(t("人形 · 摆臂跳跃", "Humanoid · arm-swing jump"), "humanoid");
        mode->addItem(t("四足 · 主动跳跃", "Quadruped · jump"), "quad");
        if (QFileInfo::exists(assets.filePath("QuadrupedFlip.json")))
            mode->addItem(t("四足 · 后空翻", "Quadruped · backflip"), "quadFlip");
        mode->addItem(t("机械臂 / 导入 URDF 或 MJCF", "Arm / import URDF or MJCF"), "passive");
        mode->addItem(t("弹簧单腿 · 起跳与落地", "Spring leg · jump and land"), "hopper");
        mode->addItem(t("双摆 · 无阻尼", "Undamped double pendulum"), "pendulum");
        mode->addItem(t("Go2 · 跳跃（外部模型）", "Go2 · jump (external model)"), "go2");
        mode->addItem(t("Go2 · 后空翻（外部模型）", "Go2 · backflip (external model)"), "flip");
        mode->addItem(t("张拉整体 · 索驱动与梯度优化", "Tensegrity · cable optimization"), "cables");
        left->addWidget(mode);
        auto *modelRow = new QHBoxLayout;
        modelName->setWordWrap(true);
        modelName->setTextFormat(Qt::PlainText);
        modelRow->addWidget(modelName, 1);
        auto button = [](QString text, const char *name) {
            auto *b = new QPushButton(text);
            b->setAutoDefault(false);
            b->setObjectName(name);
            return b;
        };
        browse = button(t("导入…", "Import…"), "robotImport");
        auto *reset = button(t("重置此项", "Reset preset"), "robotReset");
        modelRow->addWidget(browse);
        modelRow->addWidget(reset);
        left->addLayout(modelRow);
        auto *edit = new QHBoxLayout;
        geometry = button(t("连杆与关节…", "Links…"), "robotModelEdit");
        motors = button(t("姿态与驱动…", "Drives…"), "robotDrives");
        inspect = button(t("预览", "Preview"), "robotInspect");
        for (auto *b : {geometry, motors, inspect})
            edit->addWidget(b);
        left->addLayout(edit);
        intro->setWordWrap(true);
        left->addWidget(intro);
        left->addWidget(pages);
        auto tab = [&](QString name) {
            auto *w = new QWidget;
            pages->addTab(w, name);
            auto *form = new QFormLayout(w);
            form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            form->setRowWrapPolicy(QFormLayout::WrapLongRows);
            return form;
        };
        auto spin = [](double a, double b, int decimals, double inc, QString suffix, const char *name) {
            auto *w = new QDoubleSpinBox;
            w->setObjectName(name);
            w->setDecimals(decimals);
            w->setRange(a, b);
            w->setSingleStep(inc);
            w->setSuffix(suffix);
            w->setKeyboardTracking(false);
            return w;
        };
        auto *task = tab(t("分析与优化", "Analysis"));
        duration = spin(.01, 30, 3, .1, " s", "robotDuration");
        step = spin(.01, 5, 3, .1, " ms", "robotStep");
        target = spin(.0001, 300, 4, .01, " s", "robotObjective");
        task->addRow(t("仿真时长", "Duration"), duration);
        task->addRow(t("时间步长", "Time step"), step);
        maxStep = spin(0, 5, 3, .05, " ms", "maxInternalStep");
        maxStep->setSpecialValueText(t("不细分", "No split"));
        maxStep->setToolTip(t("大步长或高增益导致抖动时，可设置更小的内部步长。",
                              "Limit internal step size for stiff drives and contact."));
        task->addRow(t("最大内部步长", "Max internal step"), maxStep);
        iters->setObjectName("robotIterations");
        iters->setSpecialValueText(t("仅仿真", "Simulation only"));
        task->addRow(t("优化轮数", "Iterations"), iters);
        task->addRow(t("索驱动目标时刻", "Cable target time"), target);
        closed->setObjectName("robotFeedback");
        self->setObjectName("robotSelfContact");
        task->addRow(closed);
        auto *coupled = button(t("打开运动副电机与弹性索算例", "Open joint motor and cable example"),
                               "robotCableExample");
        task->addRow(coupled);
        auto *flexible = button(t("新建刚柔四足 · 原生动力时程", "New flexible quadruped · CGCS dynamics"),
                                "robotNativeQuadruped");
        task->addRow(flexible);
        connect(flexible, &QPushButton::clicked, this, [this] {
            attempt([&] {
                const auto folder = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)
                                    + "/CGCS/Robots";
                const auto path = folder + "/FlexibleDog-" +
                                  QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz") + ".cgcs";
                require(QDir().mkpath(folder) && !QFileInfo::exists(path),
                        t("无法新建四足工程。", "Cannot create quadruped project."));
                QString error;
                if (!gt::io::ProjectFileService::saveProjectWorkspace(
                        path, gt::templates::makeIdealQuadruped(), &error))
                    throw std::runtime_error(error.toStdString());
                require(QProcess::startDetached(QCoreApplication::applicationFilePath(), {path}),
                        t("无法打开算例。", "Cannot open example."));
                message(path);
            });
        });
        connect(coupled, &QPushButton::clicked, this, [this] {
            attempt([&] {
                auto folder =
                    QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + "/CGCS/Robots";
                const auto path = folder + "/Motor-cable-" +
                                  QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz") + ".cgcs";
                require(QDir().mkpath(folder) && QFile::copy(assets.filePath("Motor-cable.cgcs"), path),
                        t("无法复制电机与索算例。", "Cannot copy motor example."));
                require(QProcess::startDetached(QCoreApplication::applicationFilePath(), {path}),
                        t("无法打开算例。", "Cannot open example."));
                message(path);
            });
        });
        closed->setToolTip(t("基于机身姿态、速度和足部触地调节关节指令。仅适用支持的四足和双足机构。",
                             "Adjusts joint commands using orientation, velocity and foot contact. Supported "
                             "bipeds and quadrupeds only."));
        auto *env = tab(t("环境与接触", "Contact"));
        auto *checks = new QHBoxLayout;
        checks->addWidget(floor);
        checks->addWidget(floating);
        env->addRow(checks);
        env->addRow(self);
        gravity = spin(0, 1000, 4, .1, " m/s²", "robotGravity");
        friction = spin(-.05, 10, 3, .05, "", "robotFriction");
        friction->setSpecialValueText(t("采用模型值", "From model"));
        stiffness = spin(.1, 1.e9, 1, 10000, " N/m", "robotStiffness");
        damping = spin(0, 1.e7, 2, 10, " N·s/m", "robotDamping");
        env->addRow(t("重力", "Gravity"), gravity);
        env->addRow(t("摩擦系数", "Friction"), friction);
        env->addRow(t("地面刚度", "Stiffness"), stiffness);
        env->addRow(t("地面阻尼", "Damping"), damping);
        sweeps->setRange(1, 512);
        sweeps->setObjectName("robotContactIterations");
        tolerance = spin(1.e-12, .001, 12, .000001, " N·s", "robotTolerance");
        tangent = spin(0., 10., 5, .01, " /kg", "robotCompliance");
        tangent->setToolTip(
            t("多点足底的切向柔度。非零值可改善接触迭代，但会引入滑移。",
              "Tangential compliance helps multi-point sole convergence at the cost of some slip."));
        env->addRow(t("接触迭代上限", "Contact iterations"), sweeps);
        env->addRow(t("冲量容差", "Impulse tolerance"), tolerance);
        env->addRow(t("足底切向柔度", "Foot compliance"), tangent);
        input->setObjectName("robotAdvanced");
        input->setMinimumHeight(125);
        pages->addTab(input, t("高级参数", "Advanced"));
        auto *eventBox = new QVBoxLayout(events);
        auto *eventBar = new QHBoxLayout;
        takeoff = button(t("离地", "Takeoff"), "robotTakeoff");
        apex = button(t("最高点", "Apex"), "robotApex");
        touchdown = button(t("落地", "Touchdown"), "robotTouchdown");
        for (auto *jump : {takeoff, apex, touchdown}) {
            const int which = eventBar->count();
            eventBar->addWidget(jump);
            connect(jump, &QPushButton::clicked, this, [this, which] { goToEvent(which); });
        }
        landingInfo->setWordWrap(true);
        eventBox->addWidget(landingInfo);
        eventBox->addLayout(eventBar);
        left->addWidget(events);
        events->hide();
        log->setReadOnly(true);
        log->setPlaceholderText(
            t("在此显示本次计算的求解日志。", "The log for the current run will appear here."));
        log->setObjectName("robotLog");
        log->setMaximumBlockCount(500);
        log->setMaximumHeight(105);
        log->setMinimumHeight(55);
        left->addWidget(log, 1);
        auto *bottom = new QHBoxLayout;
        solve = button(t("开始计算", "Run"), "robotSolve");
        solve->setStyleSheet(
            "QPushButton:enabled{background:#2669cd;border:1px solid #4083e4;color:white;font-weight:600} "
            "QPushButton:hover:enabled{background:#377ddd}");
        stop = button(t("停止", "Stop"), "robotStop");
        apply = button(t("采用优化参数", "Apply optimum"), "robotApply");
        restore = button(t("显示结果", "Results"), "robotRestore");
        folder = button(t("结果目录", "Folder"), "robotFolder");
        save = button(t("写入当前工程", "Attach to project"), "robotAttach");
        stop->setEnabled(false);
        save->setEnabled(bool(store));
        for (auto *b : {solve, stop, apply, restore, folder, save})
            bottom->addWidget(b);
        outer->addLayout(bottom);
        status->setWordWrap(true);
        status->setTextFormat(Qt::PlainText);
        status->setObjectName("robotStatus");
        outer->addWidget(status);
        setMinimumSize(775, 535);
        resize(QSize(1180, 800).boundedTo(screen()->availableGeometry().size() - QSize(36, 70)));

        for (auto *spinBox :
             {duration, step, friction, stiffness, damping, gravity, target, maxStep, tolerance, tangent})
            connect(spinBox, &QDoubleSpinBox::valueChanged, this, [this] { stale(); });
        connect(sweeps, &QSpinBox::valueChanged, this, [this] { stale(); });
        connect(iters, &QSpinBox::valueChanged, this, [this] { stale(); });
        for (auto *box : {floating, floor, closed, self})
            connect(box, &QCheckBox::toggled, this, [this] { stale(); });
        connect(floating, &QCheckBox::toggled, this, [this](bool enabled) {
            if (loading || builtin() || cable() || xml.isEmpty())
                return;
            attempt([&] {
                auto cfg = config();
                cfg.remove("qpos");
                cfg.remove("qvel");
                if (!enabled)
                    closed->setChecked(false);
                advanced(cfg);
                preview();
                message(t("基座已更改。请检查重置后的初始构形与速度。",
                          "Base changed. Review the reset pose and velocities."));
            });
        });
        connect(input, &QPlainTextEdit::textChanged, this, [this] { stale(); });
        connect(mode, &QComboBox::currentIndexChanged, this,
                [this] { select(mode->currentData().toString()); });
        connect(reset, &QPushButton::clicked, this, [this] {
            if (QMessageBox::question(this, "CGCS",
                                      t("重置当前场景的模型、参数和计算结果？",
                                        "Reset this scene's model, settings and results?")) ==
                QMessageBox::Yes)
                select(active, true);
        });
        connect(browse, &QPushButton::clicked, this, [this] { attempt([&] { importFile(); }); });
        connect(geometry, &QPushButton::clicked, this, [this] {
            attempt([&] {
                auto cfg = config();
                if (!robots::editModel(this, xml, floating->isChecked()))
                    return;
                stale();
                auto updated = materialize(temp.path());
                bool topologyChange = false;
                try {
                    robots::preview(updated);
                } catch (const std::exception &) {
                    topologyChange = true;
                }
                if (topologyChange) {
                    cfg.remove("qpos");
                    cfg.remove("qvel");
                    advanced(cfg);
                }
                preview();
                message(topologyChange ? t("自由度已更改，已重置起始状态。请检查驱动。",
                                           "DOF changed. Initial state reset. Check drives.")
                                       : t("模型已更新，请核对关节名称与起始状态。",
                                           "Model updated. Check joint names and initial state."));
            });
        });
        connect(motors, &QPushButton::clicked, this, [this] {
            attempt([&] {
                auto cfg = materialize(temp.path());
                if (robots::editDrives(this, cfg, go() || builtin())) {
                    advanced(cfg);
                    preview();
                    message(t("已更新控制和初始状态。", "Drives and initial pose updated."));
                }
            });
        });
        connect(inspect, &QPushButton::clicked, this, [this] { attempt([&] { preview(); }); });
        connect(solve, &QPushButton::clicked, this, [this] { attempt([&] { run(); }); });
        connect(stop, &QPushButton::clicked, this, [this] {
            cancelled = true;
            process->kill();
        });
        connect(save, &QPushButton::clicked, this, [this] { commitState(); });
        connect(apply, &QPushButton::clicked, this, [this] { attempt([&] { optimize(); }); });
        connect(restore, &QPushButton::clicked, this, [this] {
            if (cable())
                QProcess::startDetached(QCoreApplication::applicationFilePath(), {lastDir + "/Robot.cgcs"});
            else
                showResults();
        });
        connect(folder, &QPushButton::clicked, this,
                [this] { QDesktopServices::openUrl(QUrl::fromLocalFile(lastDir)); });
        process->setProcessChannelMode(QProcess::MergedChannels);
        connect(process, &QProcess::readyReadStandardOutput, this, [this] {
            log->appendPlainText(QString::fromUtf8(process->readAllStandardOutput()).trimmed());
        });
        connect(process, &QProcess::finished, this, [this](int code, QProcess::ExitStatus result) {
            finished(code == 0 && result == QProcess::NormalExit && !cancelled);
        });
        connect(process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError code) {
            if (code == QProcess::FailedToStart) {
                log->appendPlainText(process->errorString());
                finished(false);
            }
        });
        int first = mode->findData(state["active"].toString());
        if (first > 0)
            mode->setCurrentIndex(first);
        else
            select(mode->currentData().toString());
    }
};
} // namespace

QStringList robots::driveScenarios() {
    return {"biped", "humanoid", "quad", "quadFlip", "passive", "hopper", "pendulum", "go2", "flip", "cables"};
}

QJsonObject robots::driveRecord(const QJsonObject &state, const QString &scenario) {
    require(driveScenarios().contains(scenario), t("未知机器人场景。", "Unknown robot scenario."));
    require(!state.contains("scenarios") || state["scenarios"].isObject(),
            t("场景库格式无效。", "Invalid scenario library."));
    const auto scenarios = state["scenarios"].toObject();
    if (scenarios.contains(scenario)) {
        const auto saved = scenarios[scenario].toObject();
        const auto cfg = saved["config"].toObject();
        const auto error = t("场景记录或内嵌模型无效。", "Invalid scenario record or embedded model.");
        require(!cfg.isEmpty() && !cfg.contains("model") && saved["file"].isString() && saved["source"].isString()
                    && (!saved.contains("result") || saved["result"].isObject()), error);
        if (scenario == "cables")
            require(cfg["targetTime"].toDouble() > 0., error);
        else
            require(cfg["profile"] == scenarioProfile(scenario) && cfg["duration"].toDouble() > 0.
                        && cfg["dt"].toDouble() > 0., error);
        if (internalModel(scenario)) {
            require(saved["source"].toString().isEmpty(), error);
        } else {
            const auto encoded = saved["source"].toString();
            const qsizetype limit = scenario == "cables" ? 100000000 : 8000000;
            require(!encoded.isEmpty() && encoded.size() <= ((limit + 2) / 3) * 4, error);
            const auto data = QByteArray::fromBase64(encoded.toLatin1(), QByteArray::AbortOnBase64DecodingErrors);
            require(!data.isEmpty() && data.size() <= limit, error);
        }
        return saved;
    }
    require(scenario != "go2" && scenario != "flip",
            t("请先在工作台中导入并保存外部模型。", "Import and save the external model in the workbench first."));
    Obj cfg;
    QString file;
    QByteArray source;
    presetInputs(roboticsAssets(), scenario, cfg, file, source);
    return scenarioRecord(controlDefaults(scenario, cfg), file, source);
}

void showRobotWorkbench(QWidget *parent, const QJsonObject &state, SaveRobotState save) {
    if (parent)
        if (auto *existing = parent->findChild<QDialog *>("robotWorkbench")) {
            existing->showNormal();
            existing->raise();
            existing->activateWindow();
            return;
        }
    auto *dlg = new Workbench(parent, state, std::move(save));
    dlg->show();
}
} // namespace gt::ui
