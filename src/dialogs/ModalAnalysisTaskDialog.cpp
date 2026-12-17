#include <QCoreApplication>
#include "dialogs/ModalAnalysisTaskDialog.h"

#include <algorithm>

#include <QAbstractItemView>
#include <QAbstractSpinBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QSpinBox>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"

ModalAnalysisTaskDialog::ModalAnalysisTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "模态分析"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(12, 12, 12, 12);
    rootLayout->setSpacing(8);

    auto* title = new QLabel(QCoreApplication::translate("CGCS", "模态分析任务"), this);
    QFont titleFont = title->font();
    titleFont.setBold(true);
    title->setFont(titleFont);
    rootLayout->addWidget(title);

    auto* form = new QFormLayout();
    form->setHorizontalSpacing(16);
    form->setVerticalSpacing(6);

    nameEdit_ = new QLineEdit(this);
    nameEdit_->setMinimumWidth(180);
    form->addRow(QCoreApplication::translate("CGCS", "任务名称"), nameEdit_);

    modeCountSpin_ = new QSpinBox(this);
    modeCountSpin_->setRange(1, 200);
    modeCountSpin_->setValue(10);
    form->addRow(QCoreApplication::translate("CGCS", "模态阶数"), modeCountSpin_);

    massModelCombo_ = new QComboBox(this);
    massModelCombo_->addItem(QCoreApplication::translate("CGCS", "一致质量"), QStringLiteral("consistent"));
    massModelCombo_->addItem(QCoreApplication::translate("CGCS", "集中质量"), QStringLiteral("lumped"));
    form->addRow(QCoreApplication::translate("CGCS", "质量模型"), massModelCombo_);

    eigenSolverCombo_ = new QComboBox(this);
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "自动（推荐）"), QStringLiteral("auto"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "稀疏移位求逆 Lanczos"), QStringLiteral("sparse"));
    eigenSolverCombo_->addItem(QCoreApplication::translate("CGCS", "稠密广义特征值"), QStringLiteral("dense"));
    eigenSolverCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "自动：投影自由度 ≤ %1 时用稠密全谱分解，否则用稀疏 Lanczos 只求所需阶数。\n"
                       "稠密分解的耗时随自由度三次方增长，超过 %2 自由度时会自动改用稀疏求解。")
            .arg(gt::analysis::kModalAutoDenseDofLimit)
            .arg(gt::analysis::kModalDenseDofHardLimit));
    form->addRow(QCoreApplication::translate("CGCS", "特征求解器"), eigenSolverCombo_);

    eigenToleranceSpin_ = new QDoubleSpinBox(this);
    eigenToleranceSpin_->setRange(1.0e-14, 1.0);
    eigenToleranceSpin_->setDecimals(14);
    eigenToleranceSpin_->setSingleStep(1.0e-8);
    eigenToleranceSpin_->setValue(1.0e-8);
    eigenToleranceSpin_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    form->addRow(QCoreApplication::translate("CGCS", "特征值容差"), eigenToleranceSpin_);

    maxIterationsSpin_ = new QSpinBox(this);
    maxIterationsSpin_->setRange(1, 100000);
    maxIterationsSpin_->setValue(300);
    form->addRow(QCoreApplication::translate("CGCS", "最大迭代次数"), maxIterationsSpin_);

    rootLayout->addLayout(form);

    auto* loadLabel = new QLabel(QCoreApplication::translate("CGCS", "平衡态荷载组"), this);
    rootLayout->addWidget(loadLabel);
    loadGroupList_ = new QListWidget(this);
    loadGroupList_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupList_->setMinimumHeight(100);
    rootLayout->addWidget(loadGroupList_);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(360, 420), 18, false);
}

void ModalAnalysisTaskDialog::setTask(const gt::analysis::AnalysisTask& task) {
    task_ = task.typeKey == QStringLiteral("modal")
                ? task
                : gt::analysis::makeModalTask(task.id, task.name);
    if (nameEdit_ != nullptr) {
        nameEdit_->setText(task_.name);
    }
    if (modeCountSpin_ != nullptr) {
        modeCountSpin_->setValue(std::max(1, task_.modalOptions.modeCount));
    }
    if (massModelCombo_ != nullptr) {
        const int idx = massModelCombo_->findData(task_.modalOptions.massModel.trimmed().toLower());
        massModelCombo_->setCurrentIndex(idx >= 0 ? idx : 0);
    }
    if (eigenSolverCombo_ != nullptr) {
        const int idx = eigenSolverCombo_->findData(task_.modalOptions.eigenSolver.trimmed().toLower());
        eigenSolverCombo_->setCurrentIndex(idx >= 0 ? idx : 0);
    }
    if (eigenToleranceSpin_ != nullptr) {
        eigenToleranceSpin_->setValue(task_.modalOptions.eigenvalueTolerance > 0.0
                                          ? task_.modalOptions.eigenvalueTolerance
                                          : 1.0e-8);
    }
    if (maxIterationsSpin_ != nullptr) {
        maxIterationsSpin_->setValue(std::max(1, task_.modalOptions.maxEigenIterations));
    }
    rebuildLoadGroupList();
}

void ModalAnalysisTaskDialog::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    rebuildLoadGroupList();
}

std::vector<int> ModalAnalysisTaskDialog::checkedLoadGroupIds() const {
    std::vector<int> ids;
    if (loadGroupList_ == nullptr) {
        return ids;
    }
    for (int row = 0; row < loadGroupList_->count(); ++row) {
        const QListWidgetItem* item = loadGroupList_->item(row);
        if (item != nullptr && item->checkState() == Qt::Checked) {
            ids.push_back(item->data(Qt::UserRole).toInt());
        }
    }
    return ids;
}

void ModalAnalysisTaskDialog::rebuildLoadGroupList() {
    if (loadGroupList_ == nullptr) {
        return;
    }
    loadGroupList_->clear();
    for (const LoadGroupOption& group : loadGroups_) {
        const bool selfWeight =
            group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
        auto* item = new QListWidgetItem(
            selfWeight
                ? QCoreApplication::translate("CGCS", "自重（自动）")
                : (group.autoGenerated ? QCoreApplication::translate("CGCS", "%1（自动）").arg(group.name) : group.name),
            loadGroupList_);
        item->setData(Qt::UserRole, group.id);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        const bool checked =
            std::find(task_.options.activeLoadGroupIds.begin(),
                      task_.options.activeLoadGroupIds.end(),
                      group.id) != task_.options.activeLoadGroupIds.end();
        item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    }
}

gt::analysis::AnalysisTask ModalAnalysisTaskDialog::resultTask() const {
    gt::analysis::AnalysisTask result = task_;
    result.typeKey = QStringLiteral("modal");
    result.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty()
                      ? nameEdit_->text().trimmed()
                      : QCoreApplication::translate("CGCS", "模态分析");
    result.modalOptions.modeCount = modeCountSpin_ != nullptr ? modeCountSpin_->value() : 10;
    result.modalOptions.massModel = massModelCombo_ != nullptr
                                        ? massModelCombo_->currentData().toString()
                                        : QStringLiteral("consistent");
    result.modalOptions.eigenSolver = eigenSolverCombo_ != nullptr
                                          ? eigenSolverCombo_->currentData().toString()
                                          : QStringLiteral("auto");
    result.modalOptions.eigenvalueTolerance =
        eigenToleranceSpin_ != nullptr ? eigenToleranceSpin_->value() : 1.0e-8;
    result.modalOptions.maxEigenIterations =
        maxIterationsSpin_ != nullptr ? maxIterationsSpin_->value() : 300;
    result.options = task_.options;
    if (result.options.solverAlgorithm.trimmed().isEmpty()) {
        result.options.solverAlgorithm = gt::analysis::defaultStaticOptions().solverAlgorithm;
    }
    if (result.options.residualTolerance <= 0.0) {
        result.options.residualTolerance = gt::analysis::defaultStaticOptions().residualTolerance;
    }
    if (result.options.stepTolerance <= 0.0) {
        result.options.stepTolerance = gt::analysis::defaultStaticOptions().stepTolerance;
    }
    result.options.activeLoadGroupIds = checkedLoadGroupIds();
    result.options.considerLoads = !result.options.activeLoadGroupIds.empty();
    result.options.considerSelfWeight = task_.options.considerSelfWeight;
    result.runtimeStatus = QStringLiteral("pending");
    result.runtimeMessage.clear();
    result.hasResult = false;
    result.modalResult = gt::analysis::ModalAnalysisResult();
    result.result = gt::analysis::FormFindingResult();
    result.resultModel.clear();
    return result;
}
