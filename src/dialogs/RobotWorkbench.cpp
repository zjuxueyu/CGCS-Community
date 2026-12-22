#include "dialogs/RobotWorkbench.h"
#include "ui/UiLanguage.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QSaveFile>
#include <QSpinBox>
#include <QStandardPaths>
#include <QUrl>
#include <QVBoxLayout>

namespace gt::ui {
void showRobotWorkbench(QWidget *parent) {
    auto *dlg = new QDialog(parent);
    const bool en = isEnglish();
    dlg->setAttribute(Qt::WA_DeleteOnClose);
    dlg->setWindowTitle(en ? "Robot dynamics" : "机器人动力学");
    dlg->resize(720, 620);
    auto *layout = new QVBoxLayout(dlg);
    const auto tr = [en](const char *a, const char *b) { return QString::fromUtf8(en ? b : a); };
    auto *hint = new QLabel;
    hint->setWordWrap(true);
    layout->addWidget(hint);
    auto *controls = new QWidget;
    auto *form = new QFormLayout(controls);
    form->setContentsMargins(0, 0, 0, 0);
    layout->addWidget(controls);
    auto *mode = new QComboBox;
    mode->addItem(tr("CGCS · 索驱动跳跃与梯度优化", "CGCS · cable jump and gradient optimization"), "cables");
    mode->addItem(tr("弹簧单腿 · 起跳与落地", "Spring leg · jump and land"), "hopper");
    mode->addItem(tr("双摆 · 无阻尼", "Undamped double pendulum"), "pendulum");
    mode->addItem(tr("Go2 · 四足主动跳跃", "Go2 · quadruped jump"), "go2");
    mode->addItem(tr("Go2 · 后空翻仿真", "Go2 · simulated backflip"), "flip");
    mode->addItem(tr("导入 URDF / MJCF · 自定义控制", "Import URDF / MJCF · custom control"), "passive");
    form->addRow(tr("仿真任务", "Simulation"), mode);
    const QDir app(QCoreApplication::applicationDirPath());
    const auto tools = app.absoluteFilePath("tools/robotics");
    auto *file = new QLineEdit;
    auto *browse = new QPushButton(tr("选择文件…", "Browse…"));
    auto *fileRow = new QHBoxLayout;
    fileRow->addWidget(file);
    fileRow->addWidget(browse);
    form->addRow(tr("模型", "Model"), fileRow);
    QObject::connect(browse, &QPushButton::clicked, dlg, [=] {
        const QString path = QFileDialog::getOpenFileName(
            dlg, tr("选择独立模型", "Select standalone model"), file->text(),
            mode->currentData() == "cables" ? "CGCS (*.cgcs)" : "Robot models (*.xml *.mjcf *.urdf)");
        if (!path.isEmpty())
            file->setText(path);
    });
    auto *floating = new QCheckBox(tr("URDF 浮动基座", "Floating URDF root"));
    auto *floor = new QCheckBox(tr("添加水平地面", "Add ground plane"));
    floor->setChecked(true);
    auto *env = new QHBoxLayout;
    env->addWidget(floor);
    env->addWidget(floating);
    form->addRow(tr("环境", "Environment"), env);
    auto *duration = new QDoubleSpinBox;
    duration->setRange(.1, 30);
    duration->setValue(2.2);
    duration->setSuffix(" s");
    auto *step = new QDoubleSpinBox;
    step->setRange(.1, 5.0);
    step->setDecimals(2);
    step->setValue(1.);
    step->setSuffix(" ms");
    step->setSingleStep(.1);
    auto *steps = new QSpinBox;
    steps->setRange(0, 32);
    steps->setSpecialValueText(tr("仅仿真", "Simulate only"));
    auto *row = new QHBoxLayout;
    row->addWidget(duration);
    row->addWidget(step);
    row->addWidget(steps);
    form->addRow(tr("时长 / 步长 / 优化轮数", "Time / step / iterations"), row);
    auto *notes = new QLabel;
    notes->setWordWrap(true);
    auto *input = new QPlainTextEdit;
    input->setMinimumHeight(100);
    layout->addWidget(notes);
    layout->addWidget(input, 2);
    auto *log = new QPlainTextEdit;
    log->setReadOnly(true);
    layout->addWidget(log, 1);
    auto *buttons = new QHBoxLayout;
    layout->addLayout(buttons);
    auto *solve = new QPushButton(tr("开始计算", "Run"));
    auto *stop = new QPushButton(tr("停止", "Stop"));
    auto *replay = new QPushButton(tr("三维回放", "3D replay"));
    auto *folder = new QPushButton(tr("打开结果目录", "Results folder"));
    for (auto *b : {solve, stop, replay, folder})
        buttons->addWidget(b);
    for (auto *b : {stop, replay, folder})
        b->setEnabled(false);
    const auto update = [=] {
        const auto key = mode->currentData().toString();
        bool flip = key == "flip", go = key == "go2" || flip, custom = key == "passive",
             leg = key == "hopper";
        const bool native = key == "cables";
        file->setEnabled(go || custom || native);
        duration->setEnabled(!native);
        step->setEnabled(!native);
        steps->setMaximum(native ? 12 : 32);
        hint->setText(
            native ? tr("使用 CGCS 原生能量方程求解。按所选工程的时间步与总时长复算，结果另存至新工程。",
                        "CGCS energy solver. Uses the project time grid and saves a new copy.")
                   : tr("独立 MuJoCo 仿真，模型和结果保存在本机。",
                        "Standalone MuJoCo simulation. Inputs and results stay on this computer."));
        browse->setEnabled(go || custom || native);
        floating->setEnabled(custom);
        floor->setEnabled(custom);
        floor->setChecked(true);
        floating->setChecked(false);
        steps->setEnabled(native || leg || (go && !flip));
        steps->setValue(0);
        if (native) {
            const auto local = app.absoluteFilePath("tools/robotics/Jump.cgcs");
            file->setText(QFileInfo::exists(local) ? local : QString());
            notes->setText(tr("使用首个从当前构形起步的驱动任务。优化各索驱动幅值（±20%"
                              "），提高指定时刻的刚体质量加权平均高度。targetTime 单位为秒，0 轮仅复算。",
                              "Select a current-state driven task. Optimize cable amplitudes (±20%) for "
                              "mass-weighted rigid reference height at targetTime in seconds. Zero "
                              "iterations runs the original commands."));
            input->setPlainText(R"({"targetTime":0.355})");
            return;
        }
        if (go) {
            const auto local = app.absoluteFilePath("../robot-models/go2.xml");
            file->setText(QFileInfo::exists(local) ? local : QString());
        } else
            file->clear();
        notes->setText(
            flip     ? tr("模型需为官方 Go2 单文件 XML，使用 1 ms 步长。默认参数只用于仿真。",
                          "Use the official standalone Go2 XML at 1 ms. Simulation only.")
            : go     ? tr("Go2 单文件 XML。参数依次为膝关节前馈力矩、伸腿时间、前后腿分配系数。",
                          "Standalone Go2 XML. Knee torque, extension time and front/rear bias.")
            : leg    ? tr("协同优化参数依次为行程 (m)、伸展时间 (s)、弹簧刚度 (N/m)。",
                          "Co-design variables are stroke (m), extension time (s) and spring stiffness (N/m).")
            : custom ? tr("可填写初始 qpos、qvel 和 servos。铰关节时程行依次为秒、弧度、角速度、前馈力矩。",
                          "Optional qpos, qvel and servos. Hinge knots use seconds, radians, angular rate "
                          "and feedforward torque.")
                     : tr("双摆自由释放，记录机械能漂移。",
                          "Double pendulum released from rest. Records energy drift."));
        input->setPlainText(flip     ? "{}"
                            : go     ? R"({"parameters":[12,0.14,0.9]})"
                            : leg    ? R"({"parameters":[0.08,0.065,360]})"
                            : custom ? R"({"servos":{}})"
                                     : "{}");
    };
    QObject::connect(mode, &QComboBox::currentIndexChanged, dlg, update);
    update();
    auto *process = new QProcess(dlg);
    QObject::connect(process, &QProcess::stateChanged, dlg, [=](QProcess::ProcessState state) {
        const bool idle = state == QProcess::NotRunning;
        controls->setEnabled(idle);
        input->setReadOnly(!idle);
    });
    process->setProcessChannelMode(QProcess::MergedChannels);
    QObject::connect(process, &QProcess::readyReadStandardOutput, dlg, [=] {
        log->appendPlainText(QString::fromUtf8(process->readAllStandardOutput()).trimmed());
    });
    QObject::connect(process, &QProcess::finished, dlg, [=](int code, QProcess::ExitStatus state) {
        const bool ok = code == 0 && state == QProcess::NormalExit &&
                        QFileInfo::exists(replay->property("path").toString());
        solve->setEnabled(true);
        stop->setEnabled(false);
        replay->setEnabled(ok);
        folder->setEnabled(true);
        log->appendPlainText(ok ? tr("完成，可打开三维回放。", "Done. Open 3D replay.")
                                : tr("未完成，请查看上面的信息。", "Run incomplete. See above."));
    });
    QObject::connect(process, &QProcess::errorOccurred, dlg, [=](QProcess::ProcessError error) {
        if (error == QProcess::FailedToStart) {
            log->appendPlainText(process->errorString());
            solve->setEnabled(true);
            stop->setEnabled(false);
        }
    });
    QObject::connect(stop, &QPushButton::clicked, process, &QProcess::kill);
    QObject::connect(dlg, &QDialog::finished, process, [=] {
        if (process->state() != QProcess::NotRunning)
            process->kill();
    });
    for (auto *b : {replay, folder})
        QObject::connect(b, &QPushButton::clicked, dlg, [b] {
            const QString path = b->property("path").toString();
            if (path.endsWith(".cgcs", Qt::CaseInsensitive))
                QProcess::startDetached(QCoreApplication::applicationFilePath(), {path});
            else
                QDesktopServices::openUrl(QUrl::fromLocalFile(path));
        });
    QObject::connect(solve, &QPushButton::clicked, dlg, [=] {
        log->clear();
        QString python = qEnvironmentVariable("CGCS_ROBOT_PYTHON");
        if (python.isEmpty())
            python = app.absoluteFilePath("../robot-env/Scripts/python.exe");
        if (!QFileInfo::exists(python))
            python = QDir(qEnvironmentVariable("LOCALAPPDATA")).filePath("CGCS/robot-env/Scripts/python.exe");
        const bool native = mode->currentData() == "cables";
        if (!native && (!QFileInfo::exists(python) || !QFileInfo::exists(tools + "/robot.py"))) {
            log->setPlainText(tr("需先运行机器人环境安装脚本　", "Run the environment setup first   ") +
                              tools + "/setup.cmd");
            return;
        }
        const auto key = mode->currentData().toString();
        bool builtin = key == "hopper" || key == "pendulum";
        if (!builtin && !QFileInfo(file->text()).isFile()) {
            log->setPlainText(tr("请选择本机的模型文件。", "Select a local model file."));
            return;
        }
        QJsonParseError error;
        auto doc = QJsonDocument::fromJson(input->toPlainText().toUtf8(), &error);
        if (!doc.isObject()) {
            log->setPlainText("JSON · " + error.errorString());
            return;
        }
        QJsonObject cfg = doc.object();
        cfg["model"] = builtin ? key : QFileInfo(file->text()).absoluteFilePath();
        cfg["profile"] = key;
        cfg["floor"] = floor->isChecked();
        cfg["floating"] = floating->isChecked();
        cfg["duration"] = duration->value();
        cfg["dt"] = step->value() * .001;
        cfg["iterations"] = steps->value();
        cfg["en"] = en;
        const auto base = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) +
                          "/CGCS/Robots/" + QDateTime::currentDateTime().toString("yyyyMMdd-HHmmss-zzz");
        QSaveFile src(base + "/config.json");
        if (!QDir().mkpath(base) || !src.open(QIODevice::WriteOnly) ||
            src.write(QJsonDocument(cfg).toJson()) < 0 || !src.commit()) {
            log->setPlainText(tr("结果目录不可写", "Cannot write results folder"));
            return;
        }
        folder->setProperty("path", base);
        replay->setProperty("path", base + (native ? "/Robot.cgcs" : "/run/index.html"));
        log->setPlainText(tr("计算中…　", "Running…   ") + base);
        solve->setEnabled(false);
        stop->setEnabled(true);
        replay->setEnabled(false);
        folder->setEnabled(false);
        if (native) {
            process->start(QCoreApplication::applicationFilePath(),
                           {"--cable-jump", cfg["model"].toString(), base + "/Robot.cgcs",
                            QString::number(cfg["targetTime"].toDouble(), 'g', 12),
                            QString::number(steps->value())});
            return;
        }
        process->start(python,
                       {"-I", "-X", "utf8", "-B", tools + "/robot.py", base + "/config.json", base + "/run"});
    });
    dlg->show();
}
} // namespace gt::ui
