#include "MainWindow.h"
#include "templates/MotorQuadruped.h"
#include "ui/UiLanguage.h"

#include <QCoreApplication>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QMessageBox>
#include <QProcess>
#include <QProgressDialog>
#include <QPushButton>
#include <QSpinBox>
#include <QStandardPaths>

namespace {
QString textForUi(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

QString examplePath(const QString& file) {
    return QDir(QCoreApplication::applicationDirPath()).filePath("tools/robotics/" + file);
}

void openNewWindow(QWidget* owner, QStringList args) {
    args.prepend(gt::ui::isEnglish() ? "--lang=en" : "--lang=zh");
    if (!QProcess::startDetached(QCoreApplication::applicationFilePath(), args))
        QMessageBox::warning(owner, "CGCS", textForUi("无法打开新窗口。", "Could not open a new window."));
}
}

bool MainWindow::loadDriveExample(const QString& example, QString* errorMessage) {
    gt::io::ProjectWorkspace workspace;
    if (example == "quadruped") {
        workspace = gt::templates::makeIdealQuadruped();
    } else {
        QString file;
        if (example == "backflip") file = "Backflip.cgcs";
        else if (example == "motor-cable") file = "Motor-cable.cgcs";
        else {
            if (errorMessage) *errorMessage = textForUi("未知驱动算例 %1", "Unknown drive example %1").arg(example);
            return false;
        }
        if (!gt::io::ProjectFileService::loadProjectWorkspace(examplePath(file), workspace, errorMessage))
            return false;
    }
    // Examples are editable, untitled copies. Save must never target a bundled asset.
    if (!installProjectWorkspace(workspace, {}, errorMessage)) return false;
    handleWorkspaceTabChanged(AnalysisTab);
    projectDirty_ = true;
    updateProjectFileLabel();
    return true;
}

void MainWindow::launchDriveExample(const QString& example) {
    openNewWindow(this, {"--robots", example});
}

void MainWindow::openCableJumpTool() {
    QDialog dialog(this);
    dialog.setWindowTitle(textForUi("索驱动优化", "Cable drive optimization"));
    auto* form = new QFormLayout(&dialog);
    auto* input = new QLineEdit(examplePath("Jump.cgcs"), &dialog);
    auto* browse = new QPushButton(textForUi("选择…", "Browse…"), &dialog);
    auto* source = new QHBoxLayout;
    source->addWidget(input);
    source->addWidget(browse);
    form->addRow(textForUi("源工程", "Source project"), source);
    connect(browse, &QPushButton::clicked, &dialog, [&] {
        const auto file = QFileDialog::getOpenFileName(&dialog, textForUi("选择源工程", "Select source project"), input->text(), "CGCS (*.cgcs)");
        if (!file.isEmpty()) input->setText(file);
    });
    auto* target = new QDoubleSpinBox(&dialog);
    target->setDecimals(6);
    target->setRange(0.000001, 1e6);
    target->setSingleStep(0.001);
    target->setValue(0.355);
    form->addRow(textForUi("目标时刻 (s)", "Target time (s)"), target);
    auto* iterations = new QSpinBox(&dialog);
    iterations->setRange(0, 12);
    iterations->setSpecialValueText(textForUi("仅求解", "Solve only"));
    form->addRow(textForUi("优化轮数", "Iterations"), iterations);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    form->addRow(buttons);
    dialog.resize(620, dialog.sizeHint().height());
    if (dialog.exec() != QDialog::Accepted) return;

    auto result = QFileDialog::getSaveFileName(this, textForUi("保存为新工程", "Save as new project"),
        QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation) + "/Jump-result.cgcs",
        "CGCS (*.cgcs)", nullptr, QFileDialog::DontConfirmOverwrite);
    if (result.isEmpty()) return;
    if (!result.endsWith(".cgcs", Qt::CaseInsensitive)) result += ".cgcs";
    if (QFileInfo::exists(result)) {
        QMessageBox::warning(this, textForUi("索驱动优化", "Cable drive optimization"), textForUi("结果文件已存在，请选择新的文件名。", "The file exists. Choose a new result file."));
        return;
    }

    QProcess worker;
    worker.setProcessChannelMode(QProcess::MergedChannels);
    QProgressDialog progress(textForUi("正在求解…", "Solving…"), textForUi("取消", "Cancel"), 0, 0, this);
    progress.setWindowTitle(dialog.windowTitle());
    progress.setMinimumDuration(0);
    connect(&worker, &QProcess::finished, &progress, &QDialog::accept);
    connect(&progress, &QProgressDialog::canceled, &worker, &QProcess::kill);
    worker.start(QCoreApplication::applicationFilePath(), {"--cable-jump", input->text().trimmed(),
                 result, QString::number(target->value(), 'g', 17), QString::number(iterations->value())});
    if (!worker.waitForStarted()) {
        QMessageBox::warning(this, dialog.windowTitle(), worker.errorString());
        return;
    }
    if (worker.state() != QProcess::NotRunning && progress.exec() != QDialog::Accepted) {
        worker.kill();
        worker.waitForFinished();
        return;
    }
    if (progress.wasCanceled()) return;
    if (worker.exitStatus() != QProcess::NormalExit || worker.exitCode() != 0 || !QFileInfo::exists(result)) {
        QMessageBox::warning(this, dialog.windowTitle(), textForUi("求解失败。\n%1", "Solve failed.\n%1").arg(QString::fromUtf8(worker.readAll()).right(1800)));
        return;
    }
    openNewWindow(this, {result});
}
