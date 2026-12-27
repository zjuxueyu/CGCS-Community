#include <QCoreApplication>
#include "MainWindow.h"

#include <unordered_set>

#include "postprocessing/MainWindowPostProcessingHelpers.h"
#include "tasks/TopologyHistoryPresentation.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/StaticFrictionAnalysisService.h"
#include "dialogs/DrivenResponseCurveDialog.h"
#include "dialogs/ForceDisplacementDialog.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "dialogs/ViewportExportDialog.h"
#include "postprocessing/ViewportMovie.h"
#include "postprocessing/PlaybackCurve.h"
#include <QTemporaryDir>
#include <QSaveFile>
#include <QDir>
#include <QScopeGuard>
#include "export/ViewportVideoExporter.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QHeaderView>
#include <QImageWriter>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QProgressDialog>
#include <QEventLoop>
#include <memory>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

using namespace gt::mainwindow_post;

namespace {

constexpr int kTaskItemKindRole = Qt::UserRole + 1;
constexpr int kTaskIdRole = Qt::UserRole + 2;
constexpr int kTaskPreviewKindRole = Qt::UserRole + 3;

// 动力任务的地面开关在 dynamicOptions（task.options 是静力载体，恒为默认 false）。
bool taskConsidersGroundContact(const gt::analysis::AnalysisTask& task) {
    return task.typeKey == QStringLiteral("dynamic") ? task.dynamicOptions.considerGroundContact
                                                     : task.options.considerGroundContact;
}

void considerScalarDisplayValue(double value, double* minValue, double* maxValue, bool* hasValue) {
    if (minValue == nullptr || maxValue == nullptr || hasValue == nullptr || !std::isfinite(value)) {
        return;
    }
    if (!*hasValue) {
        *minValue = value;
        *maxValue = value;
        *hasValue = true;
        return;
    }
    *minValue = std::min(*minValue, value);
    *maxValue = std::max(*maxValue, value);
}

template <typename Style>
void refreshScalarDisplayRange(Style* style) {
    if (style == nullptr) {
        return;
    }
    double minValue = 0.0;
    double maxValue = 0.0;
    bool hasValue = false;
    for (const auto& entry : style->valuesByElementId) {
        considerScalarDisplayValue(entry.second, &minValue, &maxValue, &hasValue);
    }
    for (const auto& entry : style->valuesByElementSegmentKey) {
        considerScalarDisplayValue(entry.second, &minValue, &maxValue, &hasValue);
    }
    if (hasValue) {
        style->displayMinValue = minValue;
        style->displayMaxValue = maxValue;
    } else {
        style->displayMinValue = -style->maxAbsValue;
        style->displayMaxValue = style->maxAbsValue;
    }
}

template <typename Style>
void refreshNodalDisplayRange(Style* style) {
    if (style == nullptr) {
        return;
    }
    double minValue = 0.0;
    double maxValue = 0.0;
    bool hasValue = false;
    for (const auto& entry : style->valuesBySubnodeId) {
        considerScalarDisplayValue(entry.second, &minValue, &maxValue, &hasValue);
    }
    if (hasValue) {
        style->displayMinValue = minValue;
        style->displayMaxValue = maxValue;
    } else if (style->signedValues) {
        style->displayMinValue = -style->maxValue;
        style->displayMaxValue = style->maxValue;
    } else {
        style->displayMinValue = 0.0;
        style->displayMaxValue = style->maxValue;
    }
}

template <typename Config>
Config finalizePreviewConfig(Config config) {
    refreshScalarDisplayRange(&config.scalarStyle);
    refreshNodalDisplayRange(&config.nodalScalarStyle);
    return config;
}

bool isDisplayableDrivenStep(const gt::analysis::DrivenSimulationStepResult& step) {
    return step.success || step.exitFlag > 0;
}

// Only successful frames have slider positions. A quasi-static result has
// no physical time axis, so use the original per-frame controls in that case.
QList<double> drivenSeconds(const gt::analysis::AnalysisTask& task,int expected) {
    QList<double> times;
    if (task.typeKey != "drivensimulation" || expected < 2) return times;
    times.reserve(expected);
    for (const auto& step : task.drivenResult.steps) {
        if (!isDisplayableDrivenStep(step)) continue;
        if (!std::isfinite(step.time) || step.time < 0. ||
            (!times.isEmpty() && step.time < times.back())) return {};
        times.append(step.time);
    }
    if (times.size() != expected || times.back() <= times.front()) return {};
    return times;
}

double playbackSpan(const gt::analysis::AnalysisTask& task, int expected) {
    const auto& steps=task.staticResult.steps;
    if (task.typeKey=="dynamic" && steps.size()>1) return steps.back().loadFactor-steps.front().loadFactor;
    const auto times=drivenSeconds(task,expected);
    return times.isEmpty() ? 0. : times.last()-times.first();
}

int drivenIndexAt(const QList<double>& times,double t) {
    if (t <= times.first()) return 0;
    return int(std::upper_bound(times.cbegin(),times.cend(),t)-times.cbegin())-1;
}

int displayableDrivenStepCount(const gt::analysis::DrivenSimulationResult& result) {
    return static_cast<int>(std::count_if(result.steps.begin(),
                                          result.steps.end(),
                                          isDisplayableDrivenStep));
}

int drivenStepVectorIndexForDisplayIndex(const gt::analysis::DrivenSimulationResult& result,
                                         int displayIndex) {
    if (displayIndex < 0) {
        return -1;
    }
    int currentDisplayIndex = 0;
    for (int vectorIndex = 0; vectorIndex < static_cast<int>(result.steps.size()); ++vectorIndex) {
        if (!isDisplayableDrivenStep(result.steps[static_cast<std::size_t>(vectorIndex)])) {
            continue;
        }
        if (currentDisplayIndex == displayIndex) {
            return vectorIndex;
        }
        ++currentDisplayIndex;
    }
    return -1;
}

int drivenDisplayIndexForVectorIndex(const gt::analysis::DrivenSimulationResult& result,
                                     int vectorIndex) {
    if (vectorIndex < 0 || vectorIndex >= static_cast<int>(result.steps.size())) {
        return -1;
    }
    int displayIndex = 0;
    for (int idx = 0; idx < static_cast<int>(result.steps.size()); ++idx) {
        if (!isDisplayableDrivenStep(result.steps[static_cast<std::size_t>(idx)])) {
            continue;
        }
        if (idx == vectorIndex) {
            return displayIndex;
        }
        ++displayIndex;
    }
    return -1;
}

int drivenStepVectorIndexForStepNumber(const gt::analysis::DrivenSimulationResult& result,
                                       int stepNumber) {
    for (int vectorIndex = 0; vectorIndex < static_cast<int>(result.steps.size()); ++vectorIndex) {
        const auto& step = result.steps[static_cast<std::size_t>(vectorIndex)];
        if (step.index == stepNumber && isDisplayableDrivenStep(step)) {
            return vectorIndex;
        }
    }
    return -1;
}

} // namespace

bool MainWindow::openDrivenResponseCurveDialog(gt::analysis::AnalysisTask& task) {
    if (!task.hasResult
        || (task.typeKey != QStringLiteral("drivensimulation")
            && !gt::analysis::taskUsesStaticPostProcessing(task.typeKey))) {
        return false;
    }

    // The chart borrows result pointers. Keep them scoped to this task even
    // when a subsequent solve or an edit replaces the task in the project.
    if (drivenResponseCurveDialog_) return false;
    drivenResponseCurveDialog_ = std::make_unique<DrivenResponseCurveDialog>(this);
    const auto clearChart = qScopeGuard([this] { drivenResponseCurveDialog_.reset(); });
    connect(drivenResponseCurveDialog_.get(), &DrivenResponseCurveDialog::forceDisplacementRequested,
            this, [this, id = task.id] {
        const auto* current = findAnalysisTask(id);
        if (!current || !current->hasResult) return;
        const auto* baseline = analysisBaselineModel();
        auto curve = gt::ui::showForceDisplacementDialog(drivenResponseCurveDialog_.get(), *current,
                                                         baseline ? *baseline : guiModel_);
        if (!curve.points.empty()) {
            drivenResponseCurveDialog_->reject();
            gt::ui::pinPlaybackCurve(viewportAnimationPanel_,taskTree_,id,std::move(curve));
        }
    });

    if (task.typeKey == QStringLiteral("drivensimulation")) {
        gt::analysis::DrivenResponseCurveConfig config = task.drivenResult.responseCurveConfig;
        if (!gt::analysis::isValidDrivenResponseCurveConfig(config)) {
            config = gt::analysis::defaultDrivenResponseCurveConfig();
            config.responseType = QStringLiteral("element_force");
            const std::vector<int> drivenTargetIds = normalizedDrivenTargetElementIds(task.drivenResult);
            config.targetId = drivenTargetIds.empty() ? 0 : drivenTargetIds.front();
            config.component = QStringLiteral("force");
        }

        drivenResponseCurveDialog_->setTaskName(task.name);
        drivenResponseCurveDialog_->setDrivenResult(task.drivenResult);
        drivenResponseCurveDialog_->setBaseModel(&task.drivenResult.baseModel);
        drivenResponseCurveDialog_->setConfig(config);
        const gt::analysis::DrivenResponseCurveConfig oldConfig = config;
        if (drivenResponseCurveDialog_->exec()==QDialog::Accepted)
            gt::ui::pinPlaybackCurve(viewportAnimationPanel_,taskTree_,task.id,drivenResponseCurveDialog_->playbackCurve());
        task.drivenResult.responseCurveConfig = drivenResponseCurveDialog_->config();
        if (task.drivenResult.responseCurveConfig.responseType != oldConfig.responseType
            || task.drivenResult.responseCurveConfig.targetId != oldConfig.targetId
            || task.drivenResult.responseCurveConfig.component != oldConfig.component) {
            markProjectDirty();
        }
        return true;
    }

    gt::analysis::DrivenResponseCurveConfig config = task.staticResult.responseCurveConfig;
    if (!isStaticResponseCurveConfigValid(config)) {
        config = defaultStaticResponseCurveConfig();
        const gt::model::GuiModel* referenceModel =
            !task.staticResult.referenceModel.generalizedNodes().empty()
                ? &task.staticResult.referenceModel
                : analysisBaselineModel();
        if (referenceModel != nullptr) {
            for (const auto& node : referenceModel->generalizedNodes()) {
                if (!node.subnodes.empty()) {
                    config.targetId = node.subnodes.front().id;
                    break;
                }
            }
        }
    }

    drivenResponseCurveDialog_->setTaskName(task.name);
    drivenResponseCurveDialog_->setStaticResult(task.staticResult);
    drivenResponseCurveDialog_->setBaseModel(&task.staticResult.referenceModel);
    drivenResponseCurveDialog_->setConfig(config);
    const gt::analysis::DrivenResponseCurveConfig oldConfig = config;
    if (drivenResponseCurveDialog_->exec()==QDialog::Accepted)
        gt::ui::pinPlaybackCurve(viewportAnimationPanel_,taskTree_,task.id,drivenResponseCurveDialog_->playbackCurve());
    task.staticResult.responseCurveConfig = drivenResponseCurveDialog_->config();
    if (task.staticResult.responseCurveConfig.responseType != oldConfig.responseType
        || task.staticResult.responseCurveConfig.targetId != oldConfig.targetId
        || task.staticResult.responseCurveConfig.component != oldConfig.component) {
        markProjectDirty();
    }
    return true;
}

bool MainWindow::openDynamicResponseCurveDialog(gt::analysis::AnalysisTask& task) {
    if (!task.hasResult || task.typeKey != QStringLiteral("dynamic")
        || (task.dynamicResult.steps.empty() && task.dynamicResult.motorHistory.empty())) {
        return false;
    }
    if (dynamicResponseCurveDialog_ == nullptr) {
        dynamicResponseCurveDialog_ = std::make_unique<DynamicResponseCurveDialog>(this);
    }
    const gt::model::GuiModel* referenceModel =
        !task.staticResult.referenceModel.generalizedNodes().empty()
            ? &task.staticResult.referenceModel
            : analysisBaselineModel();
    dynamicResponseCurveDialog_->setResult(nullptr);
    dynamicResponseCurveDialog_->setTaskName(task.name);
    dynamicResponseCurveDialog_->setReferenceModel(referenceModel);
    dynamicResponseCurveDialog_->setResult(&task.dynamicResult);
    if (dynamicResponseCurveDialog_->exec()==QDialog::Accepted)
        gt::ui::pinPlaybackCurve(viewportAnimationPanel_,taskTree_,task.id,dynamicResponseCurveDialog_->playbackCurve());
    dynamicResponseCurveDialog_->setResult(nullptr);
    dynamicResponseCurveDialog_->setReferenceModel(nullptr);
    return true;
}

bool MainWindow::openStaticFrictionTableDialog(gt::analysis::AnalysisTask& task) {
    if (task.typeKey != QStringLiteral("static")
        || task.staticResult.frictionSteps.empty()) {
        return false;
    }

    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(QCoreApplication::translate("CGCS", "摩擦状态表"));
    dialog->resize(gt::ui::dp(980), gt::ui::dp(620));

    auto* rootLayout = new QVBoxLayout(dialog);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* topRow = new QHBoxLayout();
    auto* stepLabel = new QLabel(QCoreApplication::translate("CGCS", "步"), dialog);
    auto* stepCombo = new QComboBox(dialog);
    auto* summaryLabel = new QLabel(dialog);
    summaryLabel->setWordWrap(true);
    topRow->addWidget(stepLabel);
    topRow->addWidget(stepCombo, 0);
    topRow->addSpacing(gt::ui::dp(8));
    topRow->addWidget(summaryLabel, 1);
    rootLayout->addLayout(topRow);

    auto* table = new QTableWidget(dialog);
    table->setColumnCount(10);
    table->setHorizontalHeaderLabels({
        QCoreApplication::translate("CGCS", "索单元"),
        QCoreApplication::translate("CGCS", "接触点子节点"),
        QCoreApplication::translate("CGCS", "序号"),
        QCoreApplication::translate("CGCS", "利用率"),
        QCoreApplication::translate("CGCS", "状态"),
        QCoreApplication::translate("CGCS", "左侧索力"),
        QCoreApplication::translate("CGCS", "右侧索力"),
        QStringLiteral("ln(T2/T1)"),
        QCoreApplication::translate("CGCS", "利用率"),
        QCoreApplication::translate("CGCS", "滑移量")
    });
    if (table->horizontalHeaderItem(9) != nullptr) {
        table->horizontalHeaderItem(9)->setText(QCoreApplication::translate("CGCS", "\u603B\u6ED1\u52A8\u91CF"));
    }
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setAlternatingRowColors(true);
    table->verticalHeader()->setVisible(false);
    table->horizontalHeader()->setStretchLastSection(false);
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    rootLayout->addWidget(table, 1);

    auto* buttonRow = new QHBoxLayout();
    buttonRow->addStretch(1);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "鍏抽棴"), dialog);
    buttonRow->addWidget(closeButton);
    rootLayout->addLayout(buttonRow);
    connect(closeButton, &QPushButton::clicked, dialog, &QDialog::accept);

    for (std::size_t idx = 0; idx < task.staticResult.frictionSteps.size(); ++idx) {
        const auto& step = task.staticResult.frictionSteps[idx];
        stepCombo->addItem(QCoreApplication::translate("CGCS", "步 %1 | %2 -> %3")
                               .arg(static_cast<int>(idx) + 1)
                               .arg(step.stepStartFactor, 0, 'g', 6)
                               .arg(step.stepEndFactor, 0, 'g', 6),
                           static_cast<int>(idx));
    }

    const auto fillTableForIndex =
        [this, &task, table, summaryLabel](int comboIndex) {
            if (comboIndex < 0
                || comboIndex >= static_cast<int>(task.staticResult.frictionSteps.size())) {
                table->setRowCount(0);
                summaryLabel->clear();
                return;
            }

            const auto& step = task.staticResult.frictionSteps[static_cast<std::size_t>(comboIndex)];
            summaryLabel->setText(
                    QStringLiteral("%1 | |lambda|=%2")
                    .arg(step.parentStepIndex)
                    .arg(step.acceptedSubstepIndex)
                    .arg(step.stepStartFactor, 0, 'g', 6)
                    .arg(step.stepEndFactor, 0, 'g', 6)
                    .arg(step.autoSubdivided ? QCoreApplication::translate("CGCS", "自动细分") : QCoreApplication::translate("CGCS", "原始步")));

            table->setRowCount(static_cast<int>(step.contacts.size()));
            for (int row = 0; row < static_cast<int>(step.contacts.size()); ++row) {
                const auto& contact = step.contacts[static_cast<std::size_t>(row)];
                QString elementName = QString::number(contact.elementId);
                if (const gt::model::Element* element =
                        task.staticResult.referenceModel.findElement(contact.elementId);
                    element != nullptr && !element->name.trimmed().isEmpty()) {
                    elementName = QStringLiteral("%1 (%2)").arg(contact.elementId).arg(element->name);
                }
                const QStringList values = {
                    elementName,
                    QString::number(contact.subnodeId),
                    QString::number(contact.contactIndex),
                    QString::number(contact.wrapAngle, 'g', 8),
                    contact.state,
                    QString::number(contact.leftForce, 'g', 8),
                    QString::number(contact.rightForce, 'g', 8),
                    QString::number(contact.logForceRatio, 'g', 8),
                    QString::number(contact.utilization, 'g', 8),
                    QString::number(contact.slip, 'g', 8)
                };
                for (int col = 0; col < values.size(); ++col) {
                    auto* item = new QTableWidgetItem(values[col]);
                    item->setTextAlignment(col >= 2 ? Qt::AlignCenter : Qt::AlignVCenter | Qt::AlignLeft);
                    if (contact.state == QStringLiteral("slip_forward")
                        || contact.state == QStringLiteral("slip_backward")) {
                        item->setBackground(QColor(255, 230, 255));
                    }
                    table->setItem(row, col, item);
                }
            }
        };

    connect(stepCombo,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            dialog,
            fillTableForIndex);
    const int defaultStepIndex = static_cast<int>(task.staticResult.frictionSteps.size()) - 1;
    if (defaultStepIndex > 0) {
        stepCombo->setCurrentIndex(defaultStepIndex);
    }
    fillTableForIndex(std::max(0, defaultStepIndex));

    gt::ui::localizeWidgetTree(dialog);
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
    return true;
}

MainWindow::AnalysisNodalScalarStyle MainWindow::buildDisplacementScalarStyle(
    const gt::model::GuiModel& deformedModel,
    const gt::model::GuiModel* referenceModel,
    const QString& component,
    double maxOverride) const {
    AnalysisNodalScalarStyle style;
    const QString normalizedComponent = component.trimmed().toLower();
    style.label =
        normalizedComponent == QStringLiteral("x") ? QCoreApplication::translate("CGCS", "X位移")
        : normalizedComponent == QStringLiteral("y") ? QCoreApplication::translate("CGCS", "Y位移")
        : normalizedComponent == QStringLiteral("z") ? QCoreApplication::translate("CGCS", "Z位移")
                                                     : QCoreApplication::translate("CGCS", "位移");
    style.signedValues = normalizedComponent == QStringLiteral("x")
                         || normalizedComponent == QStringLiteral("y")
                         || normalizedComponent == QStringLiteral("z");
    if (referenceModel == nullptr) {
        return style;
    }

    const ReferenceSubnodeLookup referenceLookup(referenceModel);
    for (const auto& node : deformedModel.generalizedNodes()) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            const auto& subnode = node.subnodes[idx];
            const gt::model::Subnode* refSubnode =
                referenceLookup.find(node.id, subnode.id, idx);
            if (refSubnode == nullptr) {
                continue;
            }
            const gt::math::Vector3 displacement =
                subnode.preciseLocalCoord - refSubnode->preciseLocalCoord;
            const double value =
            normalizedComponent == QStringLiteral("x") ? displacement(0)
            : normalizedComponent == QStringLiteral("y") ? displacement(1)
            : normalizedComponent == QStringLiteral("z") ? displacement(2)
                                                             : displacement.norm();
            if (!std::isfinite(value)) {
                continue;
            }
            style.valuesBySubnodeId[subnode.id] = value;
            style.maxValue = std::max(style.maxValue, std::abs(value));
        }
    }

    if (maxOverride > style.maxValue && std::isfinite(maxOverride)) {
        style.maxValue = maxOverride;
    }
    style.enabled = !style.valuesBySubnodeId.empty();
    return style;
}

void MainWindow::appendLineElementForcePreview(const gt::model::GuiModel& sceneModel,
                                               const gt::model::Element& element,
                                               const gt::analysis::FormFindingResult& result,
                                               std::size_t fallbackIndex,
                                               AnalysisPreviewConfig* config) const {
    if (config == nullptr) {
        return;
    }

    const auto segmentIt = result.elementSegmentForces.find(element.id);
    if (segmentIt != result.elementSegmentForces.end()
        && element.subnodeIds.size() >= 2
        && segmentIt->second.size() == element.subnodeIds.size() - 1) {
        for (std::size_t segIdx = 0; segIdx < segmentIt->second.size(); ++segIdx) {
            const double value = segmentIt->second[segIdx];
            config->scalarStyle.valuesByElementSegmentKey[elementSegmentScalarKey(element.id, segIdx)] = value;
            config->scalarStyle.maxAbsValue = std::max(config->scalarStyle.maxAbsValue, std::abs(value));
            config->previewTexts.push_back(AnalysisPreviewText{
                0.5f * (subnodeCenter(sceneModel, element.subnodeIds[segIdx])
                        + subnodeCenter(sceneModel, element.subnodeIds[segIdx + 1])),
                QString::number(value, 'g', 4),
                QColor(255, 244, 166),
                element.id
            });
        }
        return;
    }

    const double value = elementForceForPreview(element, sceneModel, result, fallbackIndex);
    double contourValue = value;
    if (gt::model::isMembraneElement(element)) {
        membraneContourForcePerLength(element,
                                      sceneModel,
                                      value,
                                      membraneContourComponentFromKey(viewportMembraneContourComponentKey_),
                                      &contourValue);
    }
    config->scalarStyle.valuesByElementId[element.id] = contourValue;
    config->scalarStyle.maxAbsValue = std::max(config->scalarStyle.maxAbsValue, std::abs(contourValue));
    config->previewTexts.push_back(AnalysisPreviewText{
        elementCenter(sceneModel, element.id),
        QString::number(contourValue, 'g', 4),
        QColor(255, 244, 166),
        element.id
    });
}

void MainWindow::appendStressPreview(const gt::model::GuiModel& sceneModel,
                                     const gt::analysis::FormFindingResult& result,
                                     AnalysisPreviewConfig* config,
                                     double maxOverride) const {
    if (config == nullptr) {
        return;
    }
    const MembraneContourComponent membraneComponent =
        membraneContourComponentFromKey(viewportMembraneContourComponentKey_);
    config->scalarStyle.enabled = true;
    config->scalarStyle.label = QCoreApplication::translate("CGCS", "应力 MPa");
    config->scalarStyle.valuesByElementId.clear();
    config->scalarStyle.valuesByElementSegmentKey.clear();
    config->scalarStyle.beamStressById.clear();
    config->scalarStyle.maxAbsValue = 0.0;

    for (std::size_t idx = 0; idx < sceneModel.elements().size(); ++idx) {
        const gt::model::Element& element = sceneModel.elements()[idx];
        if (gt::model::isMembraneElement(element)) {
            double stress = 0.0;
            if (!signedMembraneContourStressMpa(element,
                                                sceneModel,
                                                elementForceForPreview(element, sceneModel, result, idx),
                                                membraneComponent,
                                                &stress)) {
                continue;
            }
            config->scalarStyle.valuesByElementId[element.id] = stress;
            config->scalarStyle.maxAbsValue =
                std::max(config->scalarStyle.maxAbsValue, std::abs(stress));
            config->previewTexts.push_back(AnalysisPreviewText{
                elementCenter(sceneModel, element.id),
                QString::number(stress, 'g', 4),
                QColor(255, 244, 166),
                element.id
            });
            continue;
        }
        if (!gt::model::isLineElement(element)) {
            continue;
        }

        const auto segmentIt = result.elementSegmentForces.find(element.id);
        if (segmentIt != result.elementSegmentForces.end()
            && element.subnodeIds.size() >= 2
            && segmentIt->second.size() == element.subnodeIds.size() - 1) {
            for (std::size_t segIdx = 0; segIdx < segmentIt->second.size(); ++segIdx) {
                double stress = 0.0;
                if (!signedLineStressMpa(element, segmentIt->second[segIdx], &stress)) {
                    continue;
                }
                config->scalarStyle.valuesByElementSegmentKey[elementSegmentScalarKey(element.id, segIdx)] = stress;
                config->scalarStyle.maxAbsValue =
                    std::max(config->scalarStyle.maxAbsValue, std::abs(stress));
                config->previewTexts.push_back(AnalysisPreviewText{
                    0.5f * (subnodeCenter(sceneModel, element.subnodeIds[segIdx])
                            + subnodeCenter(sceneModel, element.subnodeIds[segIdx + 1])),
                    QString::number(stress, 'g', 4),
                    QColor(255, 244, 166),
                    element.id
                });
            }
            continue;
        }

        const double axialForce = elementForceForPreview(element, sceneModel, result, idx);
        double stress = 0.0;
        if (!signedLineStressMpa(element, axialForce, &stress)) {
            continue;
        }
        config->scalarStyle.valuesByElementId[element.id] = stress;
        config->scalarStyle.maxAbsValue =
            std::max(config->scalarStyle.maxAbsValue, std::abs(stress));
        config->previewTexts.push_back(AnalysisPreviewText{
            elementCenter(sceneModel, element.id),
            QString::number(stress, 'g', 4),
            QColor(255, 244, 166),
            element.id
        });
    }

    for (const gt::model::BeamElement& beamElement : sceneModel.beamElements()) {
        double axialForce = 0.0;
        if (!tryResultBeamForceById(result, &sceneModel, beamElement.id, &axialForce)) {
            continue;
        }
        double startMy = 0.0;
        double endMy = 0.0;
        double startMz = 0.0;
        double endMz = 0.0;
        if (!tryBeamEndMomentsById(result, beamElement.id, &startMy, &endMy, &startMz, &endMz)) {
            startMy = 0.0;
            endMy = 0.0;
            startMz = 0.0;
            endMz = 0.0;
        }
        double stress = 0.0;
        if (!signedBeamMaxStressMpa(beamElement,
                                    axialForce,
                                    startMy,
                                    endMy,
                                    startMz,
                                    endMz,
                                    &stress)) {
            continue;
        }
        config->scalarStyle.valuesByElementId[-beamElement.id] = stress;
        config->scalarStyle.beamStressById[beamElement.id] =
            AnalysisScalarStyle::BeamStressState{
                axialForce,
                startMy,
                endMy,
                startMz,
                endMz,
                beamElement.area,
                beamElement.inertiaY,
                beamElement.inertiaZ
            };
        config->scalarStyle.maxAbsValue =
            std::max(config->scalarStyle.maxAbsValue, std::abs(stress));
        config->previewTexts.push_back(AnalysisPreviewText{
            0.5f * (subnodeCenter(sceneModel, beamElement.startSubnodeId)
                    + subnodeCenter(sceneModel, beamElement.endSubnodeId)),
            QString::number(stress, 'g', 4),
            QColor(255, 244, 166),
            -beamElement.id
        });
    }

    if (maxOverride > config->scalarStyle.maxAbsValue && std::isfinite(maxOverride)) {
        config->scalarStyle.maxAbsValue = maxOverride;
    }
    config->scalarStyle.enabled =
        !config->scalarStyle.valuesByElementId.empty()
        || !config->scalarStyle.valuesByElementSegmentKey.empty();
}

void MainWindow::appendDisplacementPreviewTexts(const gt::model::GuiModel& deformedModel,
                                                const gt::model::GuiModel* referenceModel,
                                                const QString& component,
                                                QVector<AnalysisPreviewText>* previewTexts) const {
    if (referenceModel == nullptr || previewTexts == nullptr) {
        return;
    }
    const QString normalizedComponent = component.trimmed().toLower();
    const ReferenceSubnodeLookup referenceLookup(referenceModel);
    for (const auto& node : deformedModel.generalizedNodes()) {
        gt::math::Vector3 sum = gt::math::Vector3::Zero();
        QVector3D center(0.0f, 0.0f, 0.0f);
        int count = 0;
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            const auto& subnode = node.subnodes[idx];
            const gt::model::Subnode* refSubnode =
                referenceLookup.find(node.id, subnode.id, idx);
            if (refSubnode == nullptr) {
                continue;
            }
            sum += subnode.preciseLocalCoord - refSubnode->preciseLocalCoord;
            center += subnode.localCoord;
            ++count;
        }
        if (count <= 0) {
            continue;
        }
        const gt::math::Vector3 displacement = sum / static_cast<double>(count);
        const double disp =
            normalizedComponent == QStringLiteral("x") ? displacement(0)
            : normalizedComponent == QStringLiteral("y") ? displacement(1)
            : normalizedComponent == QStringLiteral("z") ? displacement(2)
                                                         : displacement.norm();
        previewTexts->push_back(AnalysisPreviewText{
            center / static_cast<float>(count),
            QString::number(disp, 'g', 4),
            QColor(255, 244, 166)
        });
    }
}

void MainWindow::appendNodalScalarPreviewTexts(
    const gt::model::GuiModel& sceneModel,
    const std::unordered_map<int, double>& valuesBySubnodeId,
    QVector<AnalysisPreviewText>* previewTexts) const {
    if (previewTexts == nullptr || valuesBySubnodeId.empty()) {
        return;
    }
    // 一个广义节点只放一个标签，避免刚体网格的每个表面顶点都生成数值而遮满视图。
    // 单节点结构仍与节点一一对应；多子节点刚体显示其有效子节点标量平均值。
    for (const auto& node : sceneModel.generalizedNodes()) {
        QVector3D center(0.0f, 0.0f, 0.0f);
        double sum = 0.0;
        int count = 0;
        for (const auto& subnode : node.subnodes) {
            const auto valueIt = valuesBySubnodeId.find(subnode.id);
            if (valueIt == valuesBySubnodeId.end() || !std::isfinite(valueIt->second)) {
                continue;
            }
            center += subnodeCenter(sceneModel, subnode.id);
            sum += valueIt->second;
            ++count;
        }
        if (count <= 0) {
            continue;
        }
        previewTexts->push_back(AnalysisPreviewText{
            center / static_cast<float>(count),
            QString::number(sum / static_cast<double>(count), 'g', 4),
            QColor(255, 244, 166)
        });
    }
}

void MainWindow::appendElementScalarPreviewTexts(
    const gt::model::GuiModel& sceneModel,
    const std::unordered_map<int, double>& valuesByElementId,
    QVector<AnalysisPreviewText>* previewTexts) const {
    if (previewTexts == nullptr || valuesByElementId.empty()) {
        return;
    }
    for (const auto& entry : valuesByElementId) {
        const int signedElementId = entry.first;
        if (!std::isfinite(entry.second)) {
            continue;
        }
        QVector3D center;
        if (signedElementId > 0) {
            if (sceneModel.findElement(signedElementId) == nullptr) {
                continue;
            }
            center = elementCenter(sceneModel, signedElementId);
        } else {
            const gt::model::BeamElement* beam = sceneModel.findBeamElement(-signedElementId);
            if (beam == nullptr) {
                continue;
            }
            center = 0.5f * (subnodeCenter(sceneModel, beam->startSubnodeId)
                             + subnodeCenter(sceneModel, beam->endSubnodeId));
        }
        previewTexts->push_back(AnalysisPreviewText{
            center,
            QString::number(entry.second, 'g', 4),
            QColor(255, 244, 166),
            signedElementId
        });
    }
}

QVector<MainWindow::AnalysisGroundReaction> MainWindow::groundReactionsForResult(
    const gt::model::GuiModel& model,
    const gt::analysis::FormFindingResult& result,
    bool groundContactConsidered) const {
    QVector<AnalysisGroundReaction> reactions;
    if (!groundContactConsidered) {
        return reactions;
    }
    const gt::model::GroundContactOptions& ground = model.groundContactOptions();
    if (!ground.enabled || !(ground.stiffness > 0.0)) {
        return reactions;
    }
    for (const auto& entry : result.solvedSubnodeCoords) {
        const int subnodeId = entry.first;
        const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        const double gap = entry.second(2) - ground.groundZ;
        const double smooth = ground.smoothWidth;
        if (gap > ground.activationDistance + 10.0 * smooth) {
            continue;
        }
        const double a = ground.activationDistance - gap;
        const double root = std::sqrt(a * a + smooth * smooth);
        const double penetration = 0.5 * (a + root);
        const double force = ground.stiffness * penetration * 0.5 * (1.0 + a / root);
        if (!(force > 1.0e-6) || !std::isfinite(force)) {
            continue;
        }
        reactions.push_back(AnalysisGroundReaction{
            subnodeId,
            QVector3D(static_cast<float>(entry.second(0)),
                      static_cast<float>(entry.second(1)),
                      static_cast<float>(entry.second(2))),
            force
        });
    }
    return reactions;
}

bool MainWindow::selectedAnalysisTaskHasSlidingResults() const {
    const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
    if (task == nullptr || !task->hasResult) {
        return false;
    }
    if (task->typeKey == QStringLiteral("static")
        || task->typeKey == QStringLiteral("dynamic")) {
        for (const auto& step : task->staticResult.frictionSteps) {
            for (const auto& contact : step.contacts) {
                if (contact.state == QStringLiteral("slip_forward")
                    || contact.state == QStringLiteral("slip_backward")) {
                    return true;
                }
            }
        }
        return false;
    }
    if (task->typeKey == QStringLiteral("drivensimulation")) {
        for (const auto& step : task->drivenResult.steps) {
            for (const auto& contact : step.frictionContacts) {
                if (contact.state == QStringLiteral("slip_forward")
                    || contact.state == QStringLiteral("slip_backward")) {
                    return true;
                }
            }
        }
    }
    return false;
}

void MainWindow::appendSlidingDirectionPreview(const gt::analysis::AnalysisTask& task,
                                               const gt::model::GuiModel& sceneModel,
                                               int stepIndex,
                                               AnalysisPreviewConfig* config) const {
    if (config == nullptr
        || viewportLoadDisplayButton_ == nullptr
        || !viewportLoadDisplayButton_->property("showSliding").toBool()) {
        return;
    }

    struct SlidingContactView {
        int elementId = 0;
        int subnodeId = 0;
        int leftSegmentElementId = 0;
        int rightSegmentElementId = 0;
        QString state;
    };
    std::vector<SlidingContactView> contacts;
    if (task.typeKey == QStringLiteral("static")
        || task.typeKey == QStringLiteral("dynamic")) {
        if (stepIndex < 0 || stepIndex >= static_cast<int>(task.staticResult.frictionSteps.size())) {
            return;
        }
        const auto& frictionStep = task.staticResult.frictionSteps[static_cast<std::size_t>(stepIndex)];
        contacts.reserve(frictionStep.contacts.size());
        for (const auto& contact : frictionStep.contacts) {
            contacts.push_back(SlidingContactView{contact.elementId,
                                                  contact.subnodeId,
                                                  contact.leftSegmentElementId,
                                                  contact.rightSegmentElementId,
                                                  contact.state});
        }
    } else if (task.typeKey == QStringLiteral("drivensimulation")) {
        if (stepIndex < 0 || stepIndex >= static_cast<int>(task.drivenResult.steps.size())) {
            return;
        }
        const auto& drivenStep = task.drivenResult.steps[static_cast<std::size_t>(stepIndex)];
        contacts.reserve(drivenStep.frictionContacts.size());
        for (const auto& contact : drivenStep.frictionContacts) {
            contacts.push_back(SlidingContactView{contact.elementId,
                                                  contact.subnodeId,
                                                  contact.leftSegmentElementId,
                                                  contact.rightSegmentElementId,
                                                  contact.state});
        }
    } else {
        return;
    }

    const QColor magenta(255, 0, 255);
    for (const SlidingContactView& contact : contacts) {
        if (contact.state != QStringLiteral("slip_forward")
            && contact.state != QStringLiteral("slip_backward")) {
            continue;
        }
        const gt::model::Subnode* contactSubnode = sceneModel.findSubnode(contact.subnodeId);
        if (contactSubnode == nullptr) {
            continue;
        }
        const gt::model::Subnode* prevSubnode = nullptr;
        const gt::model::Subnode* nextSubnode = nullptr;
        int previewElementId = contact.elementId;
        const gt::model::Element* element = sceneModel.findElement(contact.elementId);
        if (element != nullptr && element->subnodeIds.size() >= 3) {
            const auto nodeIt =
                std::find(element->subnodeIds.begin(), element->subnodeIds.end(), contact.subnodeId);
            if (nodeIt != element->subnodeIds.end()) {
                const int localIndex =
                    static_cast<int>(std::distance(element->subnodeIds.begin(), nodeIt));
                if (localIndex > 0
                    && localIndex + 1 < static_cast<int>(element->subnodeIds.size())) {
                    prevSubnode = sceneModel.findSubnode(
                        element->subnodeIds[static_cast<std::size_t>(localIndex - 1)]);
                    nextSubnode = sceneModel.findSubnode(
                        element->subnodeIds[static_cast<std::size_t>(localIndex + 1)]);
                }
            }
        }
        // 动力摩擦显示模型已经拆成两节点索段，原连续索不再存在；使用逐帧结果里
        // 保存的左右索段恢复过索点切线方向。
        if ((prevSubnode == nullptr || nextSubnode == nullptr)
            && contact.leftSegmentElementId > 0
            && contact.rightSegmentElementId > 0) {
            const gt::model::Element* left =
                sceneModel.findElement(contact.leftSegmentElementId);
            const gt::model::Element* right =
                sceneModel.findElement(contact.rightSegmentElementId);
            const auto otherSubnode = [&sceneModel, &contact](const gt::model::Element* segment)
                -> const gt::model::Subnode* {
                if (segment == nullptr || segment->subnodeIds.size() != 2) {
                    return nullptr;
                }
                if (segment->subnodeIds[0] == contact.subnodeId) {
                    return sceneModel.findSubnode(segment->subnodeIds[1]);
                }
                if (segment->subnodeIds[1] == contact.subnodeId) {
                    return sceneModel.findSubnode(segment->subnodeIds[0]);
                }
                return nullptr;
            };
            prevSubnode = otherSubnode(left);
            nextSubnode = otherSubnode(right);
            previewElementId = contact.leftSegmentElementId;
        }
        if (prevSubnode == nullptr || nextSubnode == nullptr) {
            continue;
        }
        QVector3D direction = subnodeCenter(sceneModel, nextSubnode->id)
                              - subnodeCenter(sceneModel, prevSubnode->id);
        if (direction.lengthSquared() <= 1.0e-12f) {
            continue;
        }
        direction.normalize();
        if (contact.state == QStringLiteral("slip_backward")) {
            direction = -direction;
        }
        config->previewTexts.push_back(AnalysisPreviewText{
            subnodeCenter(sceneModel, contactSubnode->id),
            QString(),
            magenta,
            previewElementId,
            false,
            true,
            direction,
            magenta
        });
    }
}

void MainWindow::applyBeamMomentPreview(const gt::model::GuiModel& model,
                                        const gt::analysis::FormFindingResult& result,
                                        const QString& component,
                                        AnalysisPreviewConfig* config,
                                        double maxOverride) const {
    if (config == nullptr) {
        return;
    }
    config->nodalScalarStyle.enabled = false;
    config->nodalScalarStyle.valuesBySubnodeId.clear();
    config->nodalScalarStyle.maxValue = 0.0;
    config->nodalScalarStyle.label =
        component == QStringLiteral("moment_y") ? QStringLiteral("My") : QStringLiteral("Mz");

    for (const auto& beamElement : model.beamElements()) {
        double startMy = 0.0;
        double endMy = 0.0;
        double startMz = 0.0;
        double endMz = 0.0;
        if (!tryBeamEndMomentsById(result,
                                   beamElement.id,
                                   &startMy,
                                   &endMy,
                                   &startMz,
                                   &endMz)) {
            continue;
        }
        const double startValue = component == QStringLiteral("moment_y") ? startMy : startMz;
        const double endValue = component == QStringLiteral("moment_y") ? endMy : endMz;
        const double startAbs = std::abs(startValue);
        const double endAbs = std::abs(endValue);
        if (std::isfinite(startAbs)) {
            config->nodalScalarStyle.valuesBySubnodeId[beamElement.startSubnodeId] =
                std::max(config->nodalScalarStyle.valuesBySubnodeId[beamElement.startSubnodeId], startAbs);
            config->nodalScalarStyle.maxValue = std::max(config->nodalScalarStyle.maxValue, startAbs);
            config->previewTexts.push_back(AnalysisPreviewText{
                subnodeCenter(model, beamElement.startSubnodeId),
                QString::number(startValue, 'g', 4),
                QColor(255, 244, 166),
                -beamElement.id
            });
        }
        if (std::isfinite(endAbs)) {
            config->nodalScalarStyle.valuesBySubnodeId[beamElement.endSubnodeId] =
                std::max(config->nodalScalarStyle.valuesBySubnodeId[beamElement.endSubnodeId], endAbs);
            config->nodalScalarStyle.maxValue = std::max(config->nodalScalarStyle.maxValue, endAbs);
            config->previewTexts.push_back(AnalysisPreviewText{
                subnodeCenter(model, beamElement.endSubnodeId),
                QString::number(endValue, 'g', 4),
                QColor(255, 244, 166),
                -beamElement.id
            });
        }
    }

    if (maxOverride > config->nodalScalarStyle.maxValue && std::isfinite(maxOverride)) {
        config->nodalScalarStyle.maxValue = maxOverride;
    }
    config->nodalScalarStyle.enabled =
        !config->nodalScalarStyle.valuesBySubnodeId.empty();
}

MainWindow::AnalysisPreviewConfig MainWindow::buildAnalysisPreviewConfig() const {
    AnalysisPreviewConfig config;
    if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::model::GuiModel* baseline = analysisBaselineModel();
        config.sceneModel = baseline != nullptr ? baseline : &guiModel_;
    } else {
        config.sceneModel = hasAvailableDesignedModel() ? designedModel() : &guiModel_;
    }
    config.treeModel = config.sceneModel;

    if (currentWorkspaceTab_ == DesignTab
        && (currentDesignMode_ == ParameterMode
            || currentDesignMode_ == ShapeMode
            || currentDesignMode_ == TopologyMode)) {
        const gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        if (task == nullptr) {
            return finalizePreviewConfig(std::move(config));
        }

        if (hasAvailableDesignedModel()) {
            config.sceneModel = designedModel();
            config.treeModel = designedModel();
        }

        const QString previewKind =
            taskTree_ != nullptr && taskTree_->currentItem() != nullptr
                ? taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString()
                : QString();

        if (previewKind.startsWith(QStringLiteral("topology_stage_"))
            && task->hasTopologyFindingResult
            && config.sceneModel != nullptr) {
            bool ok = false;
            const int stageNumber = previewKind.mid(QStringLiteral("topology_stage_").size()).toInt(&ok);
            if (ok && stageNumber >= static_cast<int>(gt::mainwindow_tasks::TopologyGalleryStage::GroundStructure)
                && stageNumber <= static_cast<int>(gt::mainwindow_tasks::TopologyGalleryStage::Milp)) {
                const auto& topology = task->topologyFindingResult;
                // The panels draw each layout on the bodies alone: the members this search
                // generated leave the designed model.
                if (config.sceneModel == designedModel()) {
                    const gt::model::GuiModel& designed = *config.sceneModel;
                    const QString key = QStringLiteral("%1|%2|%3|%4|%5|%6")
                                            .arg(task->id)
                                            .arg(reinterpret_cast<quintptr>(&designed))
                                            .arg(designed.elements().size())
                                            .arg(designed.generalizedNodes().size())
                                            .arg(topology.elapsedSeconds, 0, 'g', 17)
                                            .arg(modellingModelVersion_);
                    if (cachedTopologyGalleryKey_ != key) {
                        QVector<int> generated;
                        for (const auto& candidate : topology.candidateEdgeTable) {
                            if (candidate.selected && candidate.elementId > 0) {
                                generated.push_back(candidate.elementId);
                            }
                        }
                        cachedTopologyGalleryModel_ = designed;
                        cachedTopologyGalleryModel_.removeElements(generated);
                        cachedTopologyGalleryKey_ = key;
                    }
                    config.sceneModel = &cachedTopologyGalleryModel_;
                }

                std::unordered_map<int, const gt::analysis::TopologyCandidateEdge*> edgeOf;
                for (const auto& candidate : topology.candidateEdgeTable) {
                    edgeOf.emplace(candidate.candidateIndex, &candidate);
                }
                const QColor cableColor(112, 214, 126);
                const QColor strutColor(255, 160, 76);
                const QColor candidateColor(153, 171, 184, 150);
                const QColor removedColor(226, 102, 102);
                const auto section = gt::mainwindow_tasks::topologyGallerySection(
                    topology, static_cast<gt::mainwindow_tasks::TopologyGalleryStage>(stageNumber));
                for (const auto& panel : section.panels) {
                    SceneViewportWidget::GalleryPanel viewPanel;
                    viewPanel.title = panel.title;
                    viewPanel.badge = panel.badge;
                    viewPanel.emphasized = panel.adopted;
                    viewPanel.dimmed = panel.dimmed;
                    const auto addSegment = [&](int candidateIndex, const QColor& color, Qt::PenStyle style) {
                        const auto found = edgeOf.find(candidateIndex);
                        if (found != edgeOf.end()) {
                            viewPanel.segments.push_back(SceneViewportWidget::PreviewSegment{
                                found->second->subnodeIds[0], found->second->subnodeIds[1], color, style});
                        }
                    };
                    for (int candidateIndex : panel.removedCandidateIndices) {
                        addSegment(candidateIndex, removedColor, Qt::DashLine);
                    }
                    for (int candidateIndex : panel.memberCandidateIndices) {
                        const bool strut = std::binary_search(panel.compressedCandidateIndices.begin(),
                                                              panel.compressedCandidateIndices.end(),
                                                              candidateIndex);
                        addSegment(candidateIndex,
                                   panel.groundStructure ? candidateColor : (strut ? strutColor : cableColor),
                                   Qt::SolidLine);
                    }
                    config.galleryPanels.push_back(std::move(viewPanel));
                }
            }
        } else if (previewKind.startsWith(QStringLiteral("forcefinding_mode_"))
            && task->hasForceFindingResult
            && task->forceFindingResult.forceModes.cols() > 0) {
            bool ok = false;
            const int modeIndex = previewKind.mid(QStringLiteral("forcefinding_mode_").size()).toInt(&ok);
            if (ok && modeIndex >= 1 && modeIndex <= task->forceFindingResult.forceModes.cols()) {
                config.scalarStyle.enabled = true;
                config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力模态");
                const auto& result = task->forceFindingResult;
                const int columnIndex = modeIndex - 1;
                for (std::size_t idx = 0; idx < result.memberElementIds.size(); ++idx) {
                    const int elementId = result.memberElementIds[idx];
                    if (elementId <= 0 || idx >= static_cast<std::size_t>(result.forceModes.rows())) {
                        continue;
                    }
                    const double value = result.forceModes(static_cast<int>(idx), columnIndex);
                    config.scalarStyle.valuesByElementId[elementId] = value;
                    config.scalarStyle.maxAbsValue = std::max(config.scalarStyle.maxAbsValue, std::abs(value));

                    const gt::model::Element* element = config.sceneModel != nullptr
                                                            ? config.sceneModel->findElement(elementId)
                                                            : nullptr;
                    if (element == nullptr) {
                        continue;
                    }
                    QVector3D center(0.0f, 0.0f, 0.0f);
                    int count = 0;
                    for (int subnodeId : element->subnodeIds) {
                        const gt::model::Subnode* subnode =
                            config.sceneModel != nullptr ? config.sceneModel->findSubnode(subnodeId) : nullptr;
                        if (subnode == nullptr) {
                            continue;
                        }
                        center += subnode->localCoord;
                        ++count;
                    }
                    if (count <= 0) {
                        continue;
                    }
                    center /= static_cast<float>(count);
                    config.previewTexts.push_back(AnalysisPreviewText{
                        center,
                        QString::number(value, 'g', 4),
                        QColor(255, 244, 166),
                        elementId
                    });
                }
            }
        } else if (previewKind == QStringLiteral("applyprestress_force")
                   && task->hasSelfStressOptimizationResult) {
            config.scalarStyle.enabled = true;
            config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
            const auto& result = task->selfStressOptimizationResult;
            for (int idx = 0; idx < result.memberForceVector.size()
                              && idx < static_cast<int>(result.memberElementIds.size()); ++idx) {
                const int elementId = result.memberElementIds[static_cast<std::size_t>(idx)];
                const double value = result.memberForceVector(idx);
                config.scalarStyle.valuesByElementId[elementId] = value;
                config.scalarStyle.maxAbsValue = std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                config.previewTexts.push_back(AnalysisPreviewText{
                    elementCenter(*config.sceneModel, elementId),
                    QString::number(value, 'g', 4),
                    QColor(255, 244, 166),
                    elementId
                });
            }
        } else if (previewKind == QStringLiteral("applyprestress_constraint")
                   && task->hasSelfStressOptimizationResult
                   && config.sceneModel != nullptr) {
            const std::vector<int> equationCounts = constraintEquationCounts(*config.sceneModel);
            int lambdaCursor = 0;
            for (std::size_t idx = 0; idx < config.sceneModel->constraints().size(); ++idx) {
                const auto& constraint = config.sceneModel->constraints()[idx];
                const int equationCount = idx < equationCounts.size() ? equationCounts[idx] : 0;
                if (equationCount <= 0) {
                    continue;
                }
                double lambdaNorm = 0.0;
                for (int eqIdx = 0; eqIdx < equationCount
                                  && lambdaCursor + eqIdx < task->selfStressOptimizationResult.lambdaVector.size();
                     ++eqIdx) {
                    lambdaNorm += std::pow(task->selfStressOptimizationResult.lambdaVector(lambdaCursor + eqIdx), 2.0);
                }
                lambdaCursor += equationCount;
                lambdaNorm = std::sqrt(lambdaNorm);

                const QVector3D center = constraintCenter(*config.sceneModel, constraint);
                config.previewTexts.push_back(AnalysisPreviewText{
                    center,
                    QStringLiteral("%1 | |lambda|=%2")
                        .arg(constraint.name.isEmpty() ? constraint.type : constraint.name)
                        .arg(lambdaNorm, 0, 'g', 3),
                    QColor(255, 208, 168)
                });
                for (std::size_t subIdx = 1; subIdx < constraint.subnodeIds.size(); ++subIdx) {
                    config.previewSegments.push_back(AnalysisPreviewSegment{
                        constraint.subnodeIds[subIdx - 1],
                        constraint.subnodeIds[subIdx],
                        QColor(255, 120, 170),
                        Qt::DashLine
                    });
                }
                for (int subnodeId : constraint.subnodeIds) {
                    config.previewMarkers.push_back(AnalysisPreviewMarker{
                        subnodeId,
                        QString(),
                        QColor(255, 120, 170)
                    });
                }
            }
        } else if (previewKindMatches(previewKind, QStringLiteral("finalshape"))
                   && task->hasFormFindingResult) {
            config.referenceModel = &guiModel_;
            config.sceneModel = designedModel();
            config.treeModel = designedModel();
        } else if (previewKindMatches(previewKind, QStringLiteral("internalforce"))
                   && task->hasFormFindingResult
                   && config.sceneModel != nullptr) {
            const QString forceComponent = previewComponent(previewKind, QStringLiteral("axial"));
            if (forceComponent == QStringLiteral("stress")) {
                appendStressPreview(*config.sceneModel,
                                    task->formFindingResult,
                                    &config);
            } else if (forceComponent == QStringLiteral("moment_y")
                || forceComponent == QStringLiteral("moment_z")) {
                applyBeamMomentPreview(*config.sceneModel,
                                       task->formFindingResult,
                                       forceComponent,
                                       &config);
            } else {
            config.scalarStyle.enabled = true;
            const bool useOptimizedForces =
                task->hasSelfStressOptimizationResult
                && task->selfStressOptimizationResult.memberForceVector.size() > 0
                && task->selfStressOptimizationResult.memberElementIds.size()
                       == static_cast<std::size_t>(task->selfStressOptimizationResult.memberForceVector.size());
            if (useOptimizedForces) {
                config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                const auto& optimized = task->selfStressOptimizationResult;
                for (int idx = 0; idx < optimized.memberForceVector.size()
                                  && idx < static_cast<int>(optimized.memberElementIds.size());
                     ++idx) {
                    const int elementId = optimized.memberElementIds[static_cast<std::size_t>(idx)];
                    const double value = optimized.memberForceVector(idx);
                    config.scalarStyle.valuesByElementId[elementId] = value;
                    config.scalarStyle.maxAbsValue = std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                    config.previewTexts.push_back(AnalysisPreviewText{
                        elementCenter(*config.sceneModel, elementId),
                        QString::number(value, 'g', 4),
                        QColor(255, 244, 166),
                        elementId
                    });
                }
            } else {
                config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                for (std::size_t idx = 0; idx < config.sceneModel->elements().size(); ++idx) {
                    const auto& element = config.sceneModel->elements()[idx];
                    appendLineElementForcePreview(*config.sceneModel,
                                                  element,
                                                  task->formFindingResult,
                                                  idx,
                                                  &config);
                }
                for (const auto& beamElement : config.sceneModel->beamElements()) {
                    double value = 0.0;
                    if (!tryResultBeamForceById(task->formFindingResult,
                                                config.sceneModel,
                                                beamElement.id,
                                                &value)) {
                        continue;
                    }
                    config.scalarStyle.valuesByElementId[-beamElement.id] = value;
                    config.scalarStyle.maxAbsValue = std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                    config.previewTexts.push_back(AnalysisPreviewText{
                        0.5f * (subnodeCenter(*config.sceneModel, beamElement.startSubnodeId)
                                + subnodeCenter(*config.sceneModel, beamElement.endSubnodeId)),
                        QString::number(value, 'g', 4),
                        QColor(255, 244, 166),
                        -beamElement.id
                    });
                }
            }
            }
        } else if (previewKind.startsWith(QStringLiteral("stability_mode_"))
                   && task->hasStabilityResult) {
            bool ok = false;
            const int modeIndex = previewKind.mid(QStringLiteral("stability_mode_").size()).toInt(&ok);
            if (ok && modeIndex >= 1
                && modeIndex <= static_cast<int>(task->stabilityResult.deformedNodeTables.size())
                && config.sceneModel != nullptr) {
                transientPreviewModel_ = std::make_unique<gt::model::GuiModel>();
                const gt::math::Matrix& nodeTable =
                    task->stabilityResult.deformedNodeTables[static_cast<std::size_t>(modeIndex - 1)];
                if (buildStabilityPreviewModel(*config.sceneModel, nodeTable, transientPreviewModel_.get())) {
                    config.referenceModel = config.sceneModel;
                    config.sceneModel = transientPreviewModel_.get();
                    config.treeModel = transientPreviewModel_.get();
                    config.nodalScalarStyle =
                        buildDisplacementScalarStyle(*transientPreviewModel_,
                                                     config.referenceModel,
                                                     QStringLiteral("total"));
                    appendDisplacementPreviewTexts(*transientPreviewModel_,
                                                   config.referenceModel,
                                                   QStringLiteral("total"),
                                                   &config.previewTexts);
                }
            }
        }
        return finalizePreviewConfig(std::move(config));
    }

    if (currentWorkspaceTab_ != AnalysisTab) {
        return finalizePreviewConfig(std::move(config));
    }

    const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
    if (task == nullptr || !task->hasResult || task->typeKey == QStringLiteral("globalstability")) {
        return finalizePreviewConfig(std::move(config));
    }

    const QString previewKind =
        taskTree_ != nullptr && taskTree_->currentItem() != nullptr
            ? taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString()
            : QString();
    const gt::model::GuiModel* baselineModel = analysisBaselineModel();
    auto savedOrCurrentDesignedBaseline = [baselineModel](const gt::model::GuiModel& savedModel) -> const gt::model::GuiModel* {
        return !savedModel.generalizedNodes().empty() ? &savedModel : baselineModel;
    };

    if (task->typeKey == QStringLiteral("modal")) {
        config.sceneModel = !task->resultModel.generalizedNodes().empty()
                                ? &task->resultModel
                                : baselineModel;
        config.treeModel = config.sceneModel;
        if (previewKind.startsWith(QStringLiteral("modal_mode_"))
            && config.sceneModel != nullptr) {
            bool ok = false;
            const int modeIndex = previewKind.mid(QStringLiteral("modal_mode_").size()).toInt(&ok);
            if (ok && modeIndex >= 1
                && modeIndex <= static_cast<int>(task->modalResult.deformedNodeTables.size())) {
                transientPreviewModel_ = std::make_unique<gt::model::GuiModel>();
                const gt::math::Matrix& nodeTable =
                    task->modalResult.deformedNodeTables[static_cast<std::size_t>(modeIndex - 1)];
                if (buildStabilityPreviewModel(*config.sceneModel, nodeTable, transientPreviewModel_.get())) {
                    config.referenceModel = config.sceneModel;
                    config.sceneModel = transientPreviewModel_.get();
                    config.treeModel = transientPreviewModel_.get();
                    config.nodalScalarStyle =
                        buildDisplacementScalarStyle(*transientPreviewModel_,
                                                     config.referenceModel,
                                                     QStringLiteral("total"));
                    appendDisplacementPreviewTexts(*transientPreviewModel_,
                                                   config.referenceModel,
                                                   QStringLiteral("total"),
                                                   &config.previewTexts);
                }
            }
        }
        return finalizePreviewConfig(std::move(config));
    }

    if (task->typeKey == QStringLiteral("drivensimulation")) {
        const int animationStepIndex =
            previewKind == QStringLiteral("driven_animation") ? drivenAnimationStepIndex_ : -1;
        const gt::model::GuiModel* drivenProjectionAnchor =
            !task->drivenResult.baseModel.generalizedNodes().empty()
                ? &task->drivenResult.baseModel
                : baselineModel;
        const gt::analysis::DrivenSimulationStepResult* step = nullptr;
        const int animationVectorIndex =
            animationStepIndex >= 0
                ? drivenStepVectorIndexForDisplayIndex(task->drivenResult, animationStepIndex)
                : -1;
        if (animationVectorIndex >= 0
            && animationVectorIndex < static_cast<int>(task->drivenResult.steps.size())) {
            step = &task->drivenResult.steps[static_cast<std::size_t>(animationVectorIndex)];
        } else {
            step = selectedDrivenPreviewStep(*task);
        }
        if (step != nullptr) {
            const gt::model::GuiModel* stepModel = previewModelForDrivenStep(*task, *step);
            if (stepModel == nullptr) {
                return finalizePreviewConfig(std::move(config));
            }
            config.sceneModel = stepModel;
            config.treeModel = stepModel;
            config.projectionAnchorModel = drivenProjectionAnchor;
            if (previewKind == QStringLiteral("driven_animation")) {
                config.referenceModel = savedOrCurrentDesignedBaseline(task->drivenResult.baseModel);
                config.scalarStyle.enabled = true;
                config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                config.scalarStyle.maxAbsValue =
                    cachedMaxAbsElementForceForDrivenSteps(*task);
                for (std::size_t idx = 0; idx < stepModel->elements().size(); ++idx) {
                    appendLineElementForcePreview(*stepModel,
                                                  stepModel->elements()[idx],
                                                  step->formFindingResult,
                                                  idx,
                                                  &config);
                }
                for (const auto& beamElement : stepModel->beamElements()) {
                    double value = 0.0;
                    if (!tryResultBeamForceById(step->formFindingResult,
                                                stepModel,
                                                beamElement.id,
                                                &value)) {
                        continue;
                    }
                    config.scalarStyle.valuesByElementId[-beamElement.id] = value;
                    config.scalarStyle.maxAbsValue =
                        std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                    config.previewTexts.push_back(AnalysisPreviewText{
                        0.5f * (subnodeCenter(*stepModel, beamElement.startSubnodeId)
                                + subnodeCenter(*stepModel, beamElement.endSubnodeId)),
                        QString::number(value, 'g', 4),
                        QColor(255, 244, 166),
                        -beamElement.id
                    });
                }
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, task->drivenOptions.considerGroundContact);
            } else if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_shape_"))) {
                config.referenceModel = savedOrCurrentDesignedBaseline(task->drivenResult.baseModel);
                const double maxDisplacement =
                    cachedMaxDisplacementForDrivenSteps(*task, config.referenceModel);
                config.nodalScalarStyle =
                    buildDisplacementScalarStyle(*stepModel,
                                                 config.referenceModel,
                                                 previewComponent(previewKind),
                                                 maxDisplacement);
                appendDisplacementPreviewTexts(*stepModel,
                                               config.referenceModel,
                                               previewComponent(previewKind),
                                               &config.previewTexts);
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, task->drivenOptions.considerGroundContact);
            } else if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_group_"))) {
                config.referenceModel = savedOrCurrentDesignedBaseline(task->drivenResult.baseModel);
                const double maxDisplacement =
                    cachedMaxDisplacementForDrivenSteps(*task, config.referenceModel);
                config.nodalScalarStyle =
                    buildDisplacementScalarStyle(*stepModel,
                                                 config.referenceModel,
                                                 QStringLiteral("total"),
                                                 maxDisplacement);
                appendDisplacementPreviewTexts(*stepModel,
                                               config.referenceModel,
                                               QStringLiteral("total"),
                                               &config.previewTexts);
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, task->drivenOptions.considerGroundContact);
            } else if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_force_"))) {
                const QString forceComponent = previewComponent(previewKind, QStringLiteral("axial"));
                if (forceComponent == QStringLiteral("stress")) {
                    appendStressPreview(*stepModel,
                                        step->formFindingResult,
                                        &config,
                                        cachedMaxAbsStressForDrivenSteps(*task));
                } else if (forceComponent == QStringLiteral("moment_y")
                    || forceComponent == QStringLiteral("moment_z")) {
                    applyBeamMomentPreview(*stepModel,
                                           step->formFindingResult,
                                           forceComponent,
                                           &config,
                                           cachedMaxAbsBeamMomentForDrivenSteps(*task, forceComponent));
                } else {
                config.scalarStyle.enabled = true;
                config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                for (std::size_t idx = 0; idx < stepModel->elements().size(); ++idx) {
                    appendLineElementForcePreview(*stepModel,
                                                  stepModel->elements()[idx],
                                                  step->formFindingResult,
                                                  idx,
                                                  &config);
                }
                for (const auto& beamElement : stepModel->beamElements()) {
                    double value = 0.0;
                    if (!tryResultBeamForceById(step->formFindingResult,
                                                stepModel,
                                                beamElement.id,
                                                &value)) {
                        continue;
                    }
                    config.scalarStyle.valuesByElementId[-beamElement.id] = value;
                    config.scalarStyle.maxAbsValue =
                        std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                    config.previewTexts.push_back(AnalysisPreviewText{
                        0.5f * (subnodeCenter(*stepModel, beamElement.startSubnodeId)
                                + subnodeCenter(*stepModel, beamElement.endSubnodeId)),
                        QString::number(value, 'g', 4),
                        QColor(255, 244, 166),
                        -beamElement.id
                    });
                }
                }
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, task->drivenOptions.considerGroundContact);
            }
            const int currentDrivenStepIndex =
                step != nullptr && !task->drivenResult.steps.empty()
                    ? static_cast<int>(step - task->drivenResult.steps.data())
                    : -1;
            appendSlidingDirectionPreview(*task, *stepModel, currentDrivenStepIndex, &config);
        } else {
            config.sceneModel = !task->resultModel.generalizedNodes().empty() ? &task->resultModel : baselineModel;
            config.treeModel = config.sceneModel;
            config.projectionAnchorModel = drivenProjectionAnchor;
        }
        return finalizePreviewConfig(std::move(config));
    }

    if (gt::analysis::taskUsesStaticPostProcessing(task->typeKey)) {
        const int animationStepIndex =
            previewKind == QStringLiteral("static_animation") ? staticAnimationStepIndex_ : -1;
        const gt::analysis::AnalysisTask::StaticStepResult* step = nullptr;
        if (animationStepIndex >= 0
            && animationStepIndex < static_cast<int>(task->staticResult.steps.size())) {
            step = &task->staticResult.steps[static_cast<std::size_t>(animationStepIndex)];
        } else {
            step = selectedStaticPreviewStep(*task);
        }
        if (step != nullptr) {
            const gt::model::GuiModel* stepModel = previewModelForStaticStep(*task, *step);
            if (stepModel == nullptr) {
                return finalizePreviewConfig(std::move(config));
            }
            config.sceneModel = stepModel;
            config.treeModel = stepModel;
            if (previewKind == QStringLiteral("static_animation")) {
                config.referenceModel = savedOrCurrentDesignedBaseline(task->staticResult.referenceModel);
                // 用未变形的参考模型作投影基准，保证逐帧视图（中心/缩放）稳定，
                // 否则每帧用变形后的模型重算包围盒→整体被重新 fit、支座看起来也在动。
                config.projectionAnchorModel = config.referenceModel;
                if (task->typeKey == QStringLiteral("dynamic") && viewportAnimationResultCombo_
                    && viewportAnimationResultCombo_->currentData().toString() == QStringLiteral("appearance")) {
                    config.referenceModel = nullptr; // Keep a stable projection anchor, hide the undeformed copy.
                } else if (task->typeKey == QStringLiteral("dynamic")) {
                    const bool showInternalForce =
                        viewportAnimationResultCombo_ != nullptr
                        && viewportAnimationResultCombo_->currentData().toString()
                               == QStringLiteral("force");
                    if (showInternalForce) {
                        config.scalarStyle.enabled = true;
                        config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                        config.scalarStyle.maxAbsValue =
                            maxAbsElementForceForStaticSteps(task->staticResult);
                        for (std::size_t idx = 0; idx < stepModel->elements().size(); ++idx) {
                            appendLineElementForcePreview(*stepModel,
                                                          stepModel->elements()[idx],
                                                          step->formFindingResult,
                                                          idx,
                                                          &config);
                        }
                        for (const auto& beamElement : stepModel->beamElements()) {
                            double value = 0.0;
                            if (!tryResultBeamForceById(step->formFindingResult,
                                                        stepModel,
                                                        beamElement.id,
                                                        &value)) {
                                continue;
                            }
                            config.scalarStyle.valuesByElementId[-beamElement.id] = value;
                            config.scalarStyle.maxAbsValue =
                                std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                            config.previewTexts.push_back(AnalysisPreviewText{
                                0.5f * (subnodeCenter(*stepModel, beamElement.startSubnodeId)
                                        + subnodeCenter(*stepModel, beamElement.endSubnodeId)),
                                QString::number(value, 'g', 4),
                                QColor(255, 244, 166),
                                -beamElement.id
                            });
                        }
                    } else {
                        // 位移标量始终按真实结果帧计算，位移放大只作用于显示几何。
                        const gt::model::GuiModel* refModel = config.referenceModel;
                        config.nodalScalarStyle.enabled = true;
                        config.nodalScalarStyle.signedValues = false;
                        config.nodalScalarStyle.label = QCoreApplication::translate("CGCS", "位移 (m)");
                        const double maxDisp =
                            maxDisplacementForStaticSteps(task->staticResult, refModel);
                        config.nodalScalarStyle.maxValue = maxDisp;
                        config.nodalScalarStyle.displayMinValue = 0.0;
                        config.nodalScalarStyle.displayMaxValue = maxDisp;
                        if (refModel != nullptr) {
                            for (const auto& entry : step->formFindingResult.solvedSubnodeCoords) {
                                const QVector3D refq = subnodeCenter(*refModel, entry.first);
                                const gt::math::Vector3 ref(refq.x(), refq.y(), refq.z());
                                config.nodalScalarStyle.valuesBySubnodeId[entry.first] =
                                    (entry.second - ref).norm();
                            }
                            appendNodalScalarPreviewTexts(
                                *stepModel,
                                config.nodalScalarStyle.valuesBySubnodeId,
                                &config.previewTexts);
                        }
                    }
                } else {
                    config.scalarStyle.enabled = true;
                    config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                    config.scalarStyle.maxAbsValue =
                        maxAbsElementForceForStaticSteps(task->staticResult);
                    for (std::size_t idx = 0; idx < stepModel->elements().size(); ++idx) {
                        appendLineElementForcePreview(*stepModel,
                                                      stepModel->elements()[idx],
                                                      step->formFindingResult,
                                                      idx,
                                                      &config);
                    }
                    for (const auto& beamElement : stepModel->beamElements()) {
                        double value = 0.0;
                        if (!tryResultBeamForceById(step->formFindingResult,
                                                    stepModel,
                                                    beamElement.id,
                                                    &value)) {
                            continue;
                        }
                        config.scalarStyle.valuesByElementId[-beamElement.id] = value;
                        config.scalarStyle.maxAbsValue =
                            std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                    }
                }
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, taskConsidersGroundContact(*task));
            } else if (previewKindStartsWith(previewKind, QStringLiteral("static_step_displacement_"))
                       || previewKindStartsWith(previewKind, QStringLiteral("static_step_group_"))) {
                config.referenceModel = savedOrCurrentDesignedBaseline(task->staticResult.referenceModel);
                const gt::model::GuiModel* referenceModel = config.referenceModel;
                const double maxDisplacement =
                    maxDisplacementForStaticSteps(task->staticResult, referenceModel);
                config.nodalScalarStyle =
                    buildDisplacementScalarStyle(*stepModel,
                                                 referenceModel,
                                                 previewComponent(previewKind),
                                                 maxDisplacement);
                appendDisplacementPreviewTexts(*stepModel,
                                               referenceModel,
                                               previewComponent(previewKind),
                                               &config.previewTexts);
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, taskConsidersGroundContact(*task));
            } else if (previewKindStartsWith(previewKind, QStringLiteral("static_step_force_"))) {
                const QString forceComponent = previewComponent(previewKind, QStringLiteral("axial"));
                if (forceComponent == QStringLiteral("stress")) {
                    appendStressPreview(*stepModel,
                                        step->formFindingResult,
                                        &config,
                                        maxAbsStressForStaticSteps(task->staticResult,
                                                                   savedOrCurrentDesignedBaseline(task->staticResult.referenceModel)));
                } else if (forceComponent == QStringLiteral("moment_y")
                    || forceComponent == QStringLiteral("moment_z")) {
                    applyBeamMomentPreview(*stepModel,
                                           step->formFindingResult,
                                           forceComponent,
                                           &config,
                                           maxAbsBeamMomentForStaticSteps(task->staticResult, forceComponent));
                } else {
                config.scalarStyle.enabled = true;
                config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
                for (std::size_t idx = 0; idx < stepModel->elements().size(); ++idx) {
                    appendLineElementForcePreview(*stepModel,
                                                  stepModel->elements()[idx],
                                                  step->formFindingResult,
                                                  idx,
                                                  &config);
                }
                for (const auto& beamElement : stepModel->beamElements()) {
                    double value = 0.0;
                    if (!tryResultBeamForceById(step->formFindingResult,
                                                stepModel,
                                                beamElement.id,
                                                &value)) {
                        continue;
                    }
                    config.scalarStyle.valuesByElementId[-beamElement.id] = value;
                    config.scalarStyle.maxAbsValue =
                        std::max(config.scalarStyle.maxAbsValue, std::abs(value));
                    config.previewTexts.push_back(AnalysisPreviewText{
                        0.5f * (subnodeCenter(*stepModel, beamElement.startSubnodeId)
                                + subnodeCenter(*stepModel, beamElement.endSubnodeId)),
                        QString::number(value, 'g', 4),
                        QColor(255, 244, 166),
                        -beamElement.id
                    });
                }
                }
                config.groundReactions =
                    groundReactionsForResult(*stepModel, step->formFindingResult, taskConsidersGroundContact(*task));
            }
            const int currentStaticStepIndex =
                step != nullptr && !task->staticResult.steps.empty()
                    ? static_cast<int>(step - task->staticResult.steps.data())
                    : -1;
            appendSlidingDirectionPreview(*task, *stepModel, currentStaticStepIndex, &config);
            return finalizePreviewConfig(std::move(config));
        }
    }

    config.sceneModel = &task->resultModel;
    config.treeModel = &task->resultModel;

    // 动力时程包络云图：全时程逐帧取最值（位移幅值 / 内力绝对值）。
    // 注意：必须放在 displacement/internalforce 匹配之前，否则会被子串匹配截获。
    if (previewKindMatches(previewKind, QStringLiteral("dynamic_envelope_displacement"))) {
        const QString component = previewComponent(previewKind, QStringLiteral("total"));
        const bool signedComponent = component == QStringLiteral("x")
                                     || component == QStringLiteral("y")
                                     || component == QStringLiteral("z");
        config.nodalScalarStyle.enabled = true;
        config.nodalScalarStyle.signedValues = signedComponent;
        config.nodalScalarStyle.label =
            component == QStringLiteral("x") ? QCoreApplication::translate("CGCS", "X 位移包络 (m)")
            : component == QStringLiteral("y") ? QCoreApplication::translate("CGCS", "Y 位移包络 (m)")
            : component == QStringLiteral("z") ? QCoreApplication::translate("CGCS", "Z 位移包络 (m)")
                                                : QCoreApplication::translate("CGCS", "位移包络 (m)");
        if (!task->staticResult.steps.empty()) {
            // 以首帧(t=0)为参考；分量取全程绝对值最大值并保留该时刻正负号。
            const auto& refCoords =
                task->staticResult.steps.front().formFindingResult.solvedSubnodeCoords;
            std::unordered_map<int, double> envelopeValues;
            for (const auto& step : task->staticResult.steps) {
                for (const auto& kv : step.formFindingResult.solvedSubnodeCoords) {
                    const auto rit = refCoords.find(kv.first);
                    if (rit == refCoords.end()) {
                        continue;
                    }
                    const gt::math::Vector3 displacement = kv.second - rit->second;
                    const double value =
                        component == QStringLiteral("x") ? displacement(0)
                        : component == QStringLiteral("y") ? displacement(1)
                        : component == QStringLiteral("z") ? displacement(2)
                                                            : displacement.norm();
                    auto it = envelopeValues.find(kv.first);
                    if (it == envelopeValues.end()
                        || std::abs(value) > std::abs(it->second)) {
                        envelopeValues[kv.first] = value;
                    }
                }
            }
            for (const auto& kv : envelopeValues) {
                config.nodalScalarStyle.valuesBySubnodeId[kv.first] = kv.second;
                config.nodalScalarStyle.maxValue =
                    std::max(config.nodalScalarStyle.maxValue, std::abs(kv.second));
            }
            appendNodalScalarPreviewTexts(*config.sceneModel,
                                          config.nodalScalarStyle.valuesBySubnodeId,
                                          &config.previewTexts);
        }
        return finalizePreviewConfig(std::move(config));
    }
    if (previewKind == QStringLiteral("dynamic_envelope_force")) {
        config.scalarStyle.enabled = true;
        config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力包络");
        // 断索动力：内力包络跳过已断索——其断索后的"内力"是 buildResultFrame 用完整 EA 在已分离
        // 的两端算出的巨大假张力，会撑爆色标、把正常索全挤成 0。已断索不画、不计入包络。
        std::unordered_set<int> cutCableIds;
        for (const gt::analysis::CableRuptureEvent& ev : task->dynamicOptions.cableRuptures) {
            if (ev.elementId > 0) {
                cutCableIds.insert(ev.elementId);
            }
        }
        std::unordered_map<int, double> maxAbs;
        for (const auto& step : task->staticResult.steps) {
            const auto& fr = step.formFindingResult;
            for (std::size_t i = 0;
                 i < fr.elementForces.size() && i < fr.tables.modelElementIds.size(); ++i) {
                const int eid = fr.tables.modelElementIds[i];
                if (cutCableIds.count(eid) > 0) {
                    continue;
                }
                const double v = std::abs(fr.elementForces[i]);
                auto it = maxAbs.find(eid);
                if (it == maxAbs.end() || v > it->second) {
                    maxAbs[eid] = v;
                }
            }
            for (std::size_t i = 0;
                 i < fr.beamElementForces.size() && i < fr.tables.beamElementRecords.size(); ++i) {
                const int eid = -fr.tables.beamElementRecords[i].id;
                const double v = std::abs(fr.beamElementForces[i]);
                auto it = maxAbs.find(eid);
                if (it == maxAbs.end() || v > it->second) {
                    maxAbs[eid] = v;
                }
            }
        }
        for (const auto& kv : maxAbs) {
            config.scalarStyle.valuesByElementId[kv.first] = kv.second;
            config.scalarStyle.maxAbsValue = std::max(config.scalarStyle.maxAbsValue, kv.second);
        }
        appendElementScalarPreviewTexts(*config.sceneModel,
                                        config.scalarStyle.valuesByElementId,
                                        &config.previewTexts);
        return finalizePreviewConfig(std::move(config));
    }

    // 动力时程最终态云图：取末帧（t=末）的变形幅值 / 内力（区别于包络的全程最值）。
    // 同样须放在 displacement/internalforce 子串匹配之前。
    if (previewKindMatches(previewKind, QStringLiteral("dynamic_final_displacement"))) {
        const QString component = previewComponent(previewKind, QStringLiteral("total"));
        const bool signedComponent = component == QStringLiteral("x")
                                     || component == QStringLiteral("y")
                                     || component == QStringLiteral("z");
        config.nodalScalarStyle.enabled = true;
        config.nodalScalarStyle.signedValues = signedComponent;
        config.nodalScalarStyle.label =
            component == QStringLiteral("x") ? QCoreApplication::translate("CGCS", "最终 X 位移 (m)")
            : component == QStringLiteral("y") ? QCoreApplication::translate("CGCS", "最终 Y 位移 (m)")
            : component == QStringLiteral("z") ? QCoreApplication::translate("CGCS", "最终 Z 位移 (m)")
                                                : QCoreApplication::translate("CGCS", "最终变形 (m)");
        if (task->staticResult.steps.size() >= 2) {
            // 以首帧(t=0)为参考，显示末帧位移或有符号分量。
            const auto& refCoords =
                task->staticResult.steps.front().formFindingResult.solvedSubnodeCoords;
            const auto& finalCoords =
                task->staticResult.steps.back().formFindingResult.solvedSubnodeCoords;
            for (const auto& kv : finalCoords) {
                const auto rit = refCoords.find(kv.first);
                if (rit == refCoords.end()) {
                    continue;
                }
                const gt::math::Vector3 displacement = kv.second - rit->second;
                const double value =
                    component == QStringLiteral("x") ? displacement(0)
                    : component == QStringLiteral("y") ? displacement(1)
                    : component == QStringLiteral("z") ? displacement(2)
                                                        : displacement.norm();
                config.nodalScalarStyle.valuesBySubnodeId[kv.first] = value;
                config.nodalScalarStyle.maxValue =
                    std::max(config.nodalScalarStyle.maxValue, std::abs(value));
            }
            appendNodalScalarPreviewTexts(*config.sceneModel,
                                          config.nodalScalarStyle.valuesBySubnodeId,
                                          &config.previewTexts);
        }
        return finalizePreviewConfig(std::move(config));
    }
    if (previewKind == QStringLiteral("dynamic_final_force")) {
        config.scalarStyle.enabled = true;
        config.scalarStyle.label = QCoreApplication::translate("CGCS", "最终内力");
        // 断索动力：已断索末帧的"内力"是假张力，跳过（同内力包络）。
        std::unordered_set<int> cutCableIds;
        for (const gt::analysis::CableRuptureEvent& ev : task->dynamicOptions.cableRuptures) {
            if (ev.elementId > 0) {
                cutCableIds.insert(ev.elementId);
            }
        }
        if (!task->staticResult.steps.empty()) {
            const auto& fr = task->staticResult.steps.back().formFindingResult;
            for (std::size_t i = 0;
                 i < fr.elementForces.size() && i < fr.tables.modelElementIds.size(); ++i) {
                const int eid = fr.tables.modelElementIds[i];
                if (cutCableIds.count(eid) > 0) {
                    continue;
                }
                const double v = fr.elementForces[i]; // 有符号（拉+/压-）
                config.scalarStyle.valuesByElementId[eid] = v;
                config.scalarStyle.maxAbsValue =
                    std::max(config.scalarStyle.maxAbsValue, std::abs(v));
            }
            for (std::size_t i = 0;
                 i < fr.beamElementForces.size() && i < fr.tables.beamElementRecords.size(); ++i) {
                const int eid = -fr.tables.beamElementRecords[i].id;
                const double v = fr.beamElementForces[i];
                config.scalarStyle.valuesByElementId[eid] = v;
                config.scalarStyle.maxAbsValue =
                    std::max(config.scalarStyle.maxAbsValue, std::abs(v));
            }
        }
        appendElementScalarPreviewTexts(*config.sceneModel,
                                        config.scalarStyle.valuesByElementId,
                                        &config.previewTexts);
        return finalizePreviewConfig(std::move(config));
    }

    if (previewKindMatches(previewKind, QStringLiteral("displacement"))) {
        config.referenceModel =
            gt::analysis::taskUsesStaticPostProcessing(task->typeKey)
                ? savedOrCurrentDesignedBaseline(task->staticResult.referenceModel)
                : baselineModel;
        config.nodalScalarStyle =
            buildDisplacementScalarStyle(task->resultModel,
                                         config.referenceModel,
                                         previewComponent(previewKind));
        appendDisplacementPreviewTexts(task->resultModel,
                                       config.referenceModel,
                                       previewComponent(previewKind),
                                       &config.previewTexts);
    } else if (previewKindMatches(previewKind, QStringLiteral("internalforce"))) {
        const QString forceComponent = previewComponent(previewKind, QStringLiteral("axial"));
        if (forceComponent == QStringLiteral("stress")) {
            appendStressPreview(task->resultModel,
                                task->result,
                                &config);
        } else if (forceComponent == QStringLiteral("moment_y")
            || forceComponent == QStringLiteral("moment_z")) {
            applyBeamMomentPreview(task->resultModel,
                                   task->result,
                                   forceComponent,
                                   &config);
        } else {
        config.scalarStyle.enabled = true;
        config.scalarStyle.label = QCoreApplication::translate("CGCS", "内力");
        for (std::size_t idx = 0; idx < task->resultModel.elements().size(); ++idx) {
            appendLineElementForcePreview(task->resultModel,
                                          task->resultModel.elements()[idx],
                                          task->result,
                                          idx,
                                          &config);
        }
        for (const auto& beamElement : task->resultModel.beamElements()) {
            double value = 0.0;
            if (!tryResultBeamForceById(task->result, &task->resultModel, beamElement.id, &value)) {
                continue;
            }
            config.scalarStyle.valuesByElementId[-beamElement.id] = value;
            config.scalarStyle.maxAbsValue = std::max(config.scalarStyle.maxAbsValue, std::abs(value));
            config.previewTexts.push_back(AnalysisPreviewText{
                0.5f * (subnodeCenter(task->resultModel, beamElement.startSubnodeId)
                        + subnodeCenter(task->resultModel, beamElement.endSubnodeId)),
                QString::number(value, 'g', 4),
                QColor(255, 244, 166),
                -beamElement.id
            });
        }
        }
    } else if (previewKindMatches(previewKind, QStringLiteral("finalshape"))) {
        config.referenceModel = baselineModel;
        if (gt::analysis::taskUsesStaticPostProcessing(task->typeKey)) {
            config.referenceModel = savedOrCurrentDesignedBaseline(task->staticResult.referenceModel);
            config.nodalScalarStyle =
                buildDisplacementScalarStyle(task->resultModel,
                                             config.referenceModel,
                                             QStringLiteral("total"));
            appendDisplacementPreviewTexts(task->resultModel,
                                           config.referenceModel,
                                           QStringLiteral("total"),
                                           &config.previewTexts);
            config.groundReactions =
                groundReactionsForResult(task->resultModel, task->result, taskConsidersGroundContact(*task));
        }
    }

    if (task->typeKey == QStringLiteral("static")) {
        appendSlidingDirectionPreview(*task,
                                      task->resultModel,
                                      static_cast<int>(task->staticResult.steps.size()) - 1,
                                      &config);
    } else if (task->typeKey == QStringLiteral("drivensimulation")) {
        appendSlidingDirectionPreview(*task,
                                      task->resultModel,
                                      static_cast<int>(task->drivenResult.steps.size()) - 1,
                                      &config);
    }

    return finalizePreviewConfig(std::move(config));
}

void MainWindow::applySelectedElementScalarRange(AnalysisPreviewConfig* config) const {
    if (config == nullptr
        || (!config->scalarStyle.enabled && !config->nodalScalarStyle.enabled)
        || config->sceneModel == nullptr
        || viewport_ == nullptr
        || !viewport_->displayOptions().showOnlySelection) {
        return;
    }

    const QVector<int> elementIds = viewport_->scalarRangeElementIds();
    const QVector<int> beamElementIds = viewport_->scalarRangeBeamElementIds();
    if (elementIds.isEmpty() && beamElementIds.isEmpty()) {
        return;
    }

    double localMaxAbs = 0.0;
    double localMinValue = 0.0;
    double localMaxValue = 0.0;
    bool hasLocalValue = false;
    const auto considerValue = [&](double value) {
        if (!std::isfinite(value)) {
            return;
        }
        if (!hasLocalValue) {
            localMinValue = value;
            localMaxValue = value;
        } else {
            localMinValue = std::min(localMinValue, value);
            localMaxValue = std::max(localMaxValue, value);
        }
        localMaxAbs = std::max(localMaxAbs, std::abs(value));
        hasLocalValue = true;
    };

    QSet<int> seenElementIds;
    seenElementIds.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (elementId <= 0 || seenElementIds.contains(elementId)) {
            continue;
        }
        seenElementIds.insert(elementId);

        if (const auto valueIt = config->scalarStyle.valuesByElementId.find(elementId);
            valueIt != config->scalarStyle.valuesByElementId.end()) {
            considerValue(valueIt->second);
        }

        const gt::model::Element* element = config->sceneModel->findElement(elementId);
        if (element == nullptr || element->subnodeIds.size() < 2) {
            continue;
        }
        for (std::size_t segIdx = 0; segIdx + 1 < element->subnodeIds.size(); ++segIdx) {
            if (const auto segmentIt = config->scalarStyle.valuesByElementSegmentKey.find(
                    elementSegmentScalarKey(elementId, segIdx));
                segmentIt != config->scalarStyle.valuesByElementSegmentKey.end()) {
                considerValue(segmentIt->second);
            }
        }
    }

    QSet<int> seenBeamElementIds;
    seenBeamElementIds.reserve(beamElementIds.size());
    for (int beamElementId : beamElementIds) {
        if (beamElementId <= 0 || seenBeamElementIds.contains(beamElementId)) {
            continue;
        }
        seenBeamElementIds.insert(beamElementId);

        if (const auto valueIt = config->scalarStyle.valuesByElementId.find(-beamElementId);
            valueIt != config->scalarStyle.valuesByElementId.end()) {
            considerValue(valueIt->second);
        }
    }

    if (hasLocalValue) {
        config->scalarStyle.maxAbsValue = localMaxAbs;
        config->scalarStyle.displayMinValue = localMinValue;
        config->scalarStyle.displayMaxValue = localMaxValue;
    }

    // The legend and membrane/displacement/beam-moment fills prefer the nodal scalar
    // style (drawn via per-subnode colors). Restrict its range too, otherwise the
    // color scale keeps spanning the whole model while only a subset is displayed.
    if (config->nodalScalarStyle.enabled
        && !config->nodalScalarStyle.valuesBySubnodeId.empty()) {
        double nodalMaxAbs = 0.0;
        double nodalMinValue = 0.0;
        double nodalMaxValue = 0.0;
        bool hasNodalValue = false;
        const auto considerNodal = [&](int subnodeId) {
            const auto nodalIt = config->nodalScalarStyle.valuesBySubnodeId.find(subnodeId);
            if (nodalIt == config->nodalScalarStyle.valuesBySubnodeId.end()
                || !std::isfinite(nodalIt->second)) {
                return;
            }
            const double value = nodalIt->second;
            if (!hasNodalValue) {
                nodalMinValue = value;
                nodalMaxValue = value;
            } else {
                nodalMinValue = std::min(nodalMinValue, value);
                nodalMaxValue = std::max(nodalMaxValue, value);
            }
            nodalMaxAbs = std::max(nodalMaxAbs, std::abs(value));
            hasNodalValue = true;
        };
        for (int elementId : seenElementIds) {
            const gt::model::Element* element = config->sceneModel->findElement(elementId);
            if (element == nullptr) {
                continue;
            }
            for (int subnodeId : element->subnodeIds) {
                considerNodal(subnodeId);
            }
        }
        for (int beamElementId : seenBeamElementIds) {
            const gt::model::BeamElement* beamElement =
                config->sceneModel->findBeamElement(beamElementId);
            if (beamElement == nullptr) {
                continue;
            }
            considerNodal(beamElement->startSubnodeId);
            considerNodal(beamElement->endSubnodeId);
        }
        if (hasNodalValue) {
            config->nodalScalarStyle.maxValue = nodalMaxAbs;
            config->nodalScalarStyle.displayMinValue = nodalMinValue;
            config->nodalScalarStyle.displayMaxValue = nodalMaxValue;
        }
    }
}

void MainWindow::refreshPreviewForSelectionScalarRange() {
    if (currentWorkspaceTab_ != AnalysisTab && currentWorkspaceTab_ != DesignTab) {
        return;
    }
    refreshViewportPreviewOnly();
}

const gt::analysis::DrivenSimulationStepResult* MainWindow::selectedDrivenPreviewStep(
    const gt::analysis::AnalysisTask& task) const {
    if (task.typeKey != QStringLiteral("drivensimulation")) {
        return nullptr;
    }
    const int index = selectedDrivenPreviewStepIndex(task);
    if (index < 0 || index >= static_cast<int>(task.drivenResult.steps.size())) {
        return nullptr;
    }
    return &task.drivenResult.steps[static_cast<std::size_t>(index)];
}

const gt::model::GuiModel* MainWindow::previewModelForDrivenStep(
    const gt::analysis::AnalysisTask& task,
    const gt::analysis::DrivenSimulationStepResult& step) const {
    if (step.index <= 0) {
        return nullptr;
    }
    if (cachedDrivenPreviewTaskId_ == task.id
        && cachedDrivenPreviewStepIndex_ == step.index
        && !cachedDrivenPreviewModel_.generalizedNodes().empty()) {
        return &cachedDrivenPreviewModel_;
    }

    const gt::model::GuiModel* referenceModel =
        !task.drivenResult.baseModel.generalizedNodes().empty()
            ? &task.drivenResult.baseModel
            : analysisBaselineModel();
    if (referenceModel == nullptr || referenceModel->generalizedNodes().empty()) {
        if (!step.previewModel.generalizedNodes().empty()) {
            return &step.previewModel;
        }
        return nullptr;
    }

    gt::model::GuiModel frameModel =
        task.drivenResult.driverMode == QStringLiteral("air")
            && !step.previewModel.generalizedNodes().empty()
            ? step.previewModel
            : *referenceModel;
    if (task.drivenResult.driverMode != QStringLiteral("air") && !step.targetLengths.empty()) {
        for (std::size_t targetIndex = 0;
             targetIndex < task.drivenResult.targetElementIds.size()
             && targetIndex < step.targetLengths.size();
             ++targetIndex) {
            const int elementId = task.drivenResult.targetElementIds[targetIndex];
            const gt::model::Element* element = frameModel.findElement(elementId);
            if (element == nullptr) {
                continue;
            }
            frameModel.updateElement(element->id,
                                     element->analysisType,
                                     element->role,
                                     element->stiffness,
                                     step.targetLengths[targetIndex],
                                     element->forceValue,
                                     element->rhoOverE);
        }
    }

    QString errorMessage;
    if (!gt::analysis::buildPreviewModelFromResultFrame(frameModel,
                                                        step.formFindingResult,
                                                        &cachedDrivenPreviewModel_,
                                                        &errorMessage)) {
        if (!step.previewModel.generalizedNodes().empty()) {
            return &step.previewModel;
        }
        return nullptr;
    }
    cachedDrivenPreviewTaskId_ = task.id;
    cachedDrivenPreviewStepIndex_ = step.index;
    return &cachedDrivenPreviewModel_;
}

void MainWindow::resetDrivenPreviewRangeCache() const {
    cachedDrivenRangeTaskId_ = 0;
    cachedDrivenRangeStepCount_ = -1;
    cachedDrivenRangeForceMax_ = -1.0;
    cachedDrivenRangeStressMax_ = -1.0;
    cachedDrivenRangeMomentYMax_ = -1.0;
    cachedDrivenRangeMomentZMax_ = -1.0;
    cachedDrivenRangeDisplacementMax_ = -1.0;
}

double MainWindow::cachedMaxAbsElementForceForDrivenSteps(
    const gt::analysis::AnalysisTask& task) const {
    const int stepCount = static_cast<int>(task.drivenResult.steps.size());
    if (cachedDrivenRangeTaskId_ != task.id || cachedDrivenRangeStepCount_ != stepCount) {
        resetDrivenPreviewRangeCache();
        cachedDrivenRangeTaskId_ = task.id;
        cachedDrivenRangeStepCount_ = stepCount;
    }
    if (cachedDrivenRangeForceMax_ < 0.0) {
        cachedDrivenRangeForceMax_ = maxAbsElementForceForDrivenSteps(task.drivenResult);
    }
    return cachedDrivenRangeForceMax_;
}

double MainWindow::cachedMaxAbsStressForDrivenSteps(
    const gt::analysis::AnalysisTask& task) const {
    const int stepCount = static_cast<int>(task.drivenResult.steps.size());
    if (cachedDrivenRangeTaskId_ != task.id || cachedDrivenRangeStepCount_ != stepCount) {
        resetDrivenPreviewRangeCache();
        cachedDrivenRangeTaskId_ = task.id;
        cachedDrivenRangeStepCount_ = stepCount;
    }
    if (cachedDrivenRangeStressMax_ < 0.0) {
        const gt::model::GuiModel* referenceModel =
            !task.drivenResult.baseModel.generalizedNodes().empty()
                ? &task.drivenResult.baseModel
                : analysisBaselineModel();
        cachedDrivenRangeStressMax_ =
            maxAbsStressForDrivenSteps(task.drivenResult, referenceModel);
    }
    return cachedDrivenRangeStressMax_;
}

double MainWindow::cachedMaxAbsBeamMomentForDrivenSteps(
    const gt::analysis::AnalysisTask& task,
    const QString& component) const {
    const int stepCount = static_cast<int>(task.drivenResult.steps.size());
    if (cachedDrivenRangeTaskId_ != task.id || cachedDrivenRangeStepCount_ != stepCount) {
        resetDrivenPreviewRangeCache();
        cachedDrivenRangeTaskId_ = task.id;
        cachedDrivenRangeStepCount_ = stepCount;
    }
    if (component == QStringLiteral("moment_y")) {
        if (cachedDrivenRangeMomentYMax_ < 0.0) {
            cachedDrivenRangeMomentYMax_ =
                maxAbsBeamMomentForDrivenSteps(task.drivenResult, component);
        }
        return cachedDrivenRangeMomentYMax_;
    }
    if (cachedDrivenRangeMomentZMax_ < 0.0) {
        cachedDrivenRangeMomentZMax_ =
            maxAbsBeamMomentForDrivenSteps(task.drivenResult, component);
    }
    return cachedDrivenRangeMomentZMax_;
}

double MainWindow::cachedMaxDisplacementForDrivenSteps(
    const gt::analysis::AnalysisTask& task,
    const gt::model::GuiModel* referenceModel) const {
    const int stepCount = static_cast<int>(task.drivenResult.steps.size());
    if (cachedDrivenRangeTaskId_ != task.id || cachedDrivenRangeStepCount_ != stepCount) {
        resetDrivenPreviewRangeCache();
        cachedDrivenRangeTaskId_ = task.id;
        cachedDrivenRangeStepCount_ = stepCount;
    }
    if (cachedDrivenRangeDisplacementMax_ < 0.0) {
        cachedDrivenRangeDisplacementMax_ =
            maxDisplacementForDrivenSteps(task.drivenResult, referenceModel);
    }
    return cachedDrivenRangeDisplacementMax_;
}

int MainWindow::selectedDrivenPreviewStepIndex(const gt::analysis::AnalysisTask& task,
                                               bool preferSliderOverride) const {
    if (task.typeKey != QStringLiteral("drivensimulation")
        || taskTree_ == nullptr
        || taskTree_->currentItem() == nullptr) {
        return -1;
    }
    const QString previewKind = taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString();
    const int displayableStepCount = displayableDrivenStepCount(task.drivenResult);
    if (preferSliderOverride
        && previewKind != QStringLiteral("driven_animation")
        && (previewKindStartsWith(previewKind, QStringLiteral("driven_step_shape_"))
            || previewKindStartsWith(previewKind, QStringLiteral("driven_step_force_"))
            || previewKindStartsWith(previewKind, QStringLiteral("driven_step_group_")))
        && drivenAnimationStepIndex_ >= 0
        && drivenAnimationStepIndex_ < displayableStepCount) {
        return drivenStepVectorIndexForDisplayIndex(task.drivenResult, drivenAnimationStepIndex_);
    }
    if (previewKind == QStringLiteral("driven_animation")) {
        if (drivenAnimationStepIndex_ >= 0
            && drivenAnimationStepIndex_ < displayableStepCount) {
            return drivenStepVectorIndexForDisplayIndex(task.drivenResult, drivenAnimationStepIndex_);
        }
        return drivenStepVectorIndexForDisplayIndex(task.drivenResult, 0);
    }
    const QStringList prefixes = {
        QStringLiteral("driven_step_shape_"),
        QStringLiteral("driven_step_force_"),
        QStringLiteral("driven_step_group_")
    };
    for (const QString& prefix : prefixes) {
        if (previewKindStartsWith(previewKind, prefix)) {
            bool ok = false;
            const int stepIndex = previewStepIndexAfterPrefix(previewKind, prefix, &ok);
            if (ok && stepIndex >= 1) {
                return drivenStepVectorIndexForStepNumber(task.drivenResult, stepIndex);
            }
        }
    }
    return -1;
}

const gt::analysis::AnalysisTask::StaticStepResult* MainWindow::selectedStaticPreviewStep(
    const gt::analysis::AnalysisTask& task) const {
    if (!gt::analysis::taskUsesStaticPostProcessing(task.typeKey)) {
        return nullptr;
    }
    const int index = selectedStaticPreviewStepIndex(task);
    if (index < 0 || index >= static_cast<int>(task.staticResult.steps.size())) {
        return nullptr;
    }
    return &task.staticResult.steps[static_cast<std::size_t>(index)];
}

const gt::model::GuiModel* MainWindow::previewModelForStaticStep(
    const gt::analysis::AnalysisTask& task,
    const gt::analysis::AnalysisTask::StaticStepResult& step) const {
    if (step.index <= 0) {
        return nullptr;
    }
    // 动力时程动画：位移放大倍数（仅对动力任务生效），让微小振动可见。
    const double displayScale =
        task.typeKey == QStringLiteral("dynamic") ? dynamicAnimationScale_ : 1.0;
    const auto& steps = task.staticResult.steps;
    const double fraction = task.typeKey == QStringLiteral("dynamic")
                                && staticAnimationStepIndex_ + 1 == step.index
                                && step.index < int(steps.size())
                             ? dynamicFrameFraction_ : 0.;
    if (cachedStaticPreviewTaskId_ == task.id
        && cachedStaticPreviewFraction_ == fraction
        && cachedStaticPreviewStepIndex_ == step.index
        && cachedStaticPreviewScale_ == displayScale
        && !cachedStaticPreviewModel_.generalizedNodes().empty()) {
        return &cachedStaticPreviewModel_;
    }

    const gt::model::GuiModel* referenceModel =
        !task.staticResult.referenceModel.generalizedNodes().empty()
            ? &task.staticResult.referenceModel
            : analysisBaselineModel();
    if (referenceModel == nullptr || referenceModel->generalizedNodes().empty()) {
        if (!step.previewModel.generalizedNodes().empty()) {
            return &step.previewModel;
        }
        return nullptr;
    }

    // 仅静力分级加载（会逐帧改模型荷载）时才整体拷贝参考模型；动力/普通逐帧直接用参考模型，
    // 省掉每帧一次不必要的整模型深拷贝（buildPreviewModelFromResultFrame 内部还会再拷一次）。
    gt::model::GuiModel steppedModel;
    const gt::model::GuiModel* sourceModel = referenceModel;
    if (task.staticResult.loadSteppingEnabled) {
        steppedModel = *referenceModel;
        applyStaticLoadStepping(steppedModel,
                                step.loadFactor,
                                task.options.activeLoadGroupIds,
                                task.staticResult.steppedLoadGroupIds);
        sourceModel = &steppedModel;
    }

    // 位移放大：amplified = 参考 + scale*(求解 - 参考)。放大只改坐标、不改内力/表格，
    // 故快路径用复用的坐标 scratch 承接放大坐标，避免每帧深拷贝整个结果帧（动画瓶颈之一）。
    const gt::analysis::FormFindingResult& baseFrame = step.formFindingResult;
    const bool amplify = displayScale != 1.0 && !baseFrame.solvedSubnodeCoords.empty();
    const std::unordered_map<int, gt::math::Vector3>* coordsPtr = &baseFrame.solvedSubnodeCoords;
    if (fraction > 0.) {
        gt::movie::interpolate(sourceModel->generalizedNodes(), *coordsPtr,
                               steps[step.index].formFindingResult.solvedSubnodeCoords,
                               fraction, amplifiedPreviewCoordsScratch_);
        coordsPtr = &amplifiedPreviewCoordsScratch_;
    }
    if (amplify) {
        if (fraction == 0.) amplifiedPreviewCoordsScratch_ = *coordsPtr;
        for (auto& [id, point] : amplifiedPreviewCoordsScratch_) {
            const QVector3D refq = subnodeCenter(*sourceModel, id);
            const gt::math::Vector3 ref(refq.x(), refq.y(), refq.z());
            point = ref + displayScale * (point - ref);
        }
        coordsPtr = &amplifiedPreviewCoordsScratch_;
    }

    // 快路径：同一任务、同一放大倍数、非分级加载、无断索（拓扑不变）、缓存已有同拓扑模型时，
    // 只更新坐标与内力，跳过每帧整模型深拷贝（动画播放主要瓶颈）。前后向播放均适用。
    if (cachedStaticPreviewTaskId_ == task.id
        && cachedStaticPreviewScale_ == displayScale
        && !task.staticResult.loadSteppingEnabled
        && task.dynamicOptions.cableRuptures.empty()
        && !cachedStaticPreviewModel_.generalizedNodes().empty()
        && !coordsPtr->empty()) {
        if (cachedStaticPreviewModel_.applySolvedSubnodeCoords(*coordsPtr)) {
            cachedStaticPreviewModel_.applyElementForceValues(baseFrame.tables.modelElementIds,
                                                              baseFrame.elementForces);
            cachedStaticPreviewFraction_ = fraction;
            cachedStaticPreviewStepIndex_ = step.index;
            return &cachedStaticPreviewModel_;
        }
        cachedStaticPreviewModel_.clear(); // 更新失败则落到下面整体重建
    }

    // 慢路径（缓存未命中/断索/分级加载）：需要完整放大结果帧，此时才做一次拷贝。
    gt::analysis::FormFindingResult amplifiedFrame;
    const gt::analysis::FormFindingResult* framePtr = &baseFrame;
    if (amplify || fraction > 0.) {
        amplifiedFrame = baseFrame;
        amplifiedFrame.solvedSubnodeCoords = amplifiedPreviewCoordsScratch_;
        framePtr = &amplifiedFrame;
    }

    QString errorMessage;
    if (!gt::analysis::buildPreviewModelFromResultFrame(*sourceModel,
                                                        *framePtr,
                                                        &cachedStaticPreviewModel_,
                                                        &errorMessage)) {
        if (!step.previewModel.generalizedNodes().empty()) {
            return &step.previewModel;
        }
        return nullptr;
    }
    // 断索动力：动画里隐藏已断的索（断裂时刻 ≤ 当前帧时间），避免画出已失效、被两端
    // 自由拉开的直线。判据与求解器切断时机一致（tNext ≥ ruptureTime − 0.5dt）。
    if (task.typeKey == QStringLiteral("dynamic")
        && !task.dynamicOptions.cableRuptures.empty()) {
        const double frameTime = gt::movie::timeAt(steps, step.index - 1, fraction);
        const double ruptureTimeStep = task.dynamicResult.timeStepUsed > 0.0
                                           ? task.dynamicResult.timeStepUsed
                                           : task.dynamicOptions.timeStep;
        const double halfDt = 0.5 * std::max(0.0, ruptureTimeStep);
        for (const gt::analysis::CableRuptureEvent& ev : task.dynamicOptions.cableRuptures) {
            if (ev.elementId > 0 && ev.ruptureTime <= frameTime + halfDt) {
                cachedStaticPreviewModel_.removeElement(ev.elementId);
            }
        }
    }
    cachedStaticPreviewTaskId_ = task.id;
    cachedStaticPreviewStepIndex_ = step.index;
    cachedStaticPreviewFraction_ = fraction;
    cachedStaticPreviewScale_ = displayScale;
    return &cachedStaticPreviewModel_;
}

void MainWindow::clearAnalysisPreviewCache() const {
    cachedDrivenPreviewTaskId_ = 0;
    cachedDrivenPreviewStepIndex_ = -1;
    cachedDrivenPreviewModel_.clear();
    cachedStaticPreviewTaskId_ = 0;
    cachedStaticPreviewStepIndex_ = -1;
    cachedStaticPreviewModel_.clear();
    resetDrivenPreviewRangeCache();
}

int MainWindow::selectedStaticPreviewStepIndex(const gt::analysis::AnalysisTask& task,
                                               bool preferSliderOverride) const {
    if (!gt::analysis::taskUsesStaticPostProcessing(task.typeKey)
        || taskTree_ == nullptr
        || taskTree_->currentItem() == nullptr) {
        return -1;
    }
    const QString previewKind = taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString();
    if (preferSliderOverride
        && previewKind != QStringLiteral("static_animation")
        && (previewKindStartsWith(previewKind, QStringLiteral("static_step_displacement_"))
            || previewKindStartsWith(previewKind, QStringLiteral("static_step_force_"))
            || previewKindStartsWith(previewKind, QStringLiteral("static_step_group_")))
        && staticAnimationStepIndex_ >= 0
        && staticAnimationStepIndex_ < static_cast<int>(task.staticResult.steps.size())) {
        return staticAnimationStepIndex_;
    }
    if (previewKind == QStringLiteral("static_animation")) {
        if (staticAnimationStepIndex_ >= 0
            && staticAnimationStepIndex_ < static_cast<int>(task.staticResult.steps.size())) {
            return staticAnimationStepIndex_;
        }
        return task.staticResult.steps.empty() ? -1 : 0;
    }
    const QStringList prefixes = {
        QStringLiteral("static_step_displacement_"),
        QStringLiteral("static_step_force_"),
        QStringLiteral("static_step_group_")
    };
    for (const QString& prefix : prefixes) {
        if (previewKindStartsWith(previewKind, prefix)) {
            bool ok = false;
            const int stepIndex = previewStepIndexAfterPrefix(previewKind, prefix, &ok);
            if (ok && stepIndex >= 1 && stepIndex <= static_cast<int>(task.staticResult.steps.size())) {
                return stepIndex - 1;
            }
        }
    }
    return -1;
}

void MainWindow::updateDrivenAnimationUi() {
    if (viewportAnimationPanel_ == nullptr
        || viewportAnimationSlider_ == nullptr
        || viewportAnimationPlayButton_ == nullptr
        || viewportAnimationLabel_ == nullptr) {
        return;
    }

    const gt::analysis::AnalysisTask* task = currentWorkspaceTab_ == AnalysisTab ? selectedAnalysisTask() : nullptr;
    const QString previewKind =
        taskTree_ != nullptr && taskTree_->currentItem() != nullptr
            ? taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString()
            : QString();
    const int drivenDisplayStepCount =
        task != nullptr && task->typeKey == QStringLiteral("drivensimulation")
            ? displayableDrivenStepCount(task->drivenResult)
            : 0;
    const bool isDrivenTask = task != nullptr
                              && task->typeKey == QStringLiteral("drivensimulation")
                              && task->hasResult
                              && drivenDisplayStepCount > 0;
    // 动力时程任务的逐帧结果也装在 staticResult.steps 里，复用同一套动画面板。
    const bool isStaticTask = task != nullptr
                              && gt::analysis::taskUsesStaticPostProcessing(task->typeKey)
                              && task->hasResult
                              && !task->staticResult.steps.empty();
    int stepIndex = -1;
    int stepCount = 0;
    int sliderValue = 0;
    QString labelText;
    if (isDrivenTask) {
        if (previewKind == QStringLiteral("driven_animation")) {
            if (drivenAnimationStepIndex_ < 0
                || drivenAnimationStepIndex_ >= drivenDisplayStepCount) {
                drivenAnimationStepIndex_ = 0;
            }
            stepIndex = drivenStepVectorIndexForDisplayIndex(task->drivenResult, drivenAnimationStepIndex_);
        } else {
            stepIndex = selectedDrivenPreviewStepIndex(*task);
        }
        stepCount = drivenDisplayStepCount;
        const int displayIndex = drivenDisplayIndexForVectorIndex(task->drivenResult, stepIndex);
        sliderValue = displayIndex >= 0 ? displayIndex + 1 : 0;
        if (stepIndex >= 0 && stepIndex < static_cast<int>(task->drivenResult.steps.size())) {
            const auto& step = task->drivenResult.steps[static_cast<std::size_t>(stepIndex)];
            const bool airMode = task->drivenResult.driverMode == QStringLiteral("air");
            const bool pressureAirMode =
                airMode && task->drivenResult.airDriveMode.trimmed().toLower() == QStringLiteral("pressure");
            if (step.time >= 0.) {
                labelText = QStringLiteral("t = %1 s / %2 s")
                                .arg(step.time, 0, 'g', 8)
                                .arg(task->drivenResult.steps.back().time, 0, 'g', 8);
            } else {
                labelText = QStringLiteral("Step %1/%2 | %3 %4")
                            .arg(step.index)
                            .arg(task->drivenResult.stepCount > 0 ? task->drivenResult.stepCount : stepCount)
                            .arg(airMode
                                     ? (pressureAirMode ? QStringLiteral("Δp(kPa)") : QStringLiteral("ΔV"))
                                     : (task->drivenResult.driverMode == "support" ? QStringLiteral("Δu")
                                                                                 : QStringLiteral("dL")))
                            .arg(step.targetDelta, 0, 'g', 6);
            }
        }
    } else if (isStaticTask) {
        if (previewKind == QStringLiteral("static_animation")) {
            if (staticAnimationStepIndex_ < 0
                || staticAnimationStepIndex_ >= static_cast<int>(task->staticResult.steps.size())) {
                staticAnimationStepIndex_ = 0;
            }
            stepIndex = staticAnimationStepIndex_;
        } else {
            stepIndex = selectedStaticPreviewStepIndex(*task);
        }
        stepCount = static_cast<int>(task->staticResult.steps.size());
        sliderValue = stepIndex + 1;
        if (stepIndex >= 0 && stepIndex < stepCount) {
            const auto& step = task->staticResult.steps[static_cast<std::size_t>(stepIndex)];
            if (task->typeKey == QStringLiteral("dynamic")) {
                // 动力时程动画用时间标注（帧数意义不大）；step.loadFactor 存的是该帧时间。
                labelText = QStringLiteral("t = %1 s / %2 s")
                                .arg(gt::movie::timeAt(task->staticResult.steps, stepIndex,
                                                      dynamicFrameFraction_), 0, 'f', 3)
                                .arg(task->staticResult.steps.back().loadFactor, 0, 'f', 3);
            } else {
                labelText = QStringLiteral("Step %1/%2 | Load %3")
                                .arg(step.index)
                                .arg(stepCount)
                                .arg(step.loadFactor, 0, 'g', 6);
            }
        }
    }
    const bool showPanel =
        (isDrivenTask && (previewKind == QStringLiteral("driven_animation") || stepIndex >= 0))
        || (isStaticTask && (previewKind == QStringLiteral("static_animation") || stepIndex >= 0));
    viewportAnimationPanel_->setVisible(showPanel);
    // Driven playback holds the solved pose until the next timestamp. Dynamic
    // playback, on the other hand, also interpolates the displayed geometry.
    const double curveFraction = showPanel && task->typeKey=="dynamic"
        && staticAnimationStepIndex_==stepIndex ? dynamicFrameFraction_ : 0.;
    gt::ui::syncPlaybackCurve(viewportAnimationPanel_,showPanel ? task : nullptr,stepIndex,curveFraction,
        [this](gt::ui::CurveSelection selection) {
            auto* current = selectedAnalysisTask();
            if (!current || !current->hasResult || currentWorkspaceTab_!=AnalysisTab) return;
            const int id = current->id;
            if (selection==gt::ui::CurveSelection::Overview) {
                auto curve = gt::ui::overviewCurve(*current);
                if (std::any_of(curve.points.cbegin(), curve.points.cend(), gt::ui::PlaybackCurve::valid)) {
                    gt::ui::pinPlaybackCurve(viewportAnimationPanel_,nullptr,id,std::move(curve));
                    return;
                }
            }
            const bool playing = viewportAnimationTimer_ && viewportAnimationTimer_->isActive();
            if (playing) stopDrivenAnimation();
            const auto resume = qScopeGuard([this,playing,id] {
                const auto* task = selectedAnalysisTask();
                if (playing && task && task->id==id && !viewportAnimationPanel_->isHidden())
                    handleDrivenAnimationPlayPause();
            });
            if (selection==gt::ui::CurveSelection::ForceDisplacement) {
                const auto* baseline = analysisBaselineModel();
                auto curve = gt::ui::showForceDisplacementDialog(this,*current,baseline ? *baseline : guiModel_);
                gt::ui::pinPlaybackCurve(viewportAnimationPanel_,taskTree_,id,std::move(curve));
            } else if (selection==gt::ui::CurveSelection::Internal || current->typeKey!="dynamic" || !openDynamicResponseCurveDialog(*current)) {
                openDrivenResponseCurveDialog(*current);
            }
        });
    // 位移放大倍数仅对动力时程动画有意义。
    if (viewportAnimationScaleCombo_ != nullptr) {
        const bool isDynamic = task != nullptr && task->typeKey == QStringLiteral("dynamic");
        viewportAnimationScaleCombo_->setVisible(isDynamic);
    }
    if (viewportAnimationResultCombo_ != nullptr) {
        const bool isDynamicAnimation = task != nullptr
                                        && task->typeKey == QStringLiteral("dynamic")
                                        && previewKind == QStringLiteral("static_animation");
        viewportAnimationResultCombo_->setVisible(isDynamicAnimation);
    }
    updateViewportExportButtonsUi();
    updateViewportOverlayLayout();
    if (!showPanel) {
        stopDrivenAnimation();
        return;
    }

    viewportAnimationSlider_->blockSignals(true);
    viewportAnimationSlider_->setRange(1, std::max(1, stepCount));
    viewportAnimationSlider_->setValue(sliderValue > 0 ? sliderValue : 1);
    viewportAnimationSlider_->blockSignals(false);

    viewportAnimationLabel_->setText(labelText);
    viewportAnimationPlayButton_->setEnabled(stepCount > 1);
    viewportAnimationPlayButton_->setText(
        viewportAnimationTimer_ != nullptr && viewportAnimationTimer_->isActive()
            ? QStringLiteral("Pause")
            : QStringLiteral("Play"));
}

void MainWindow::updateViewportExportButtonsUi() {
    if (viewportExportPanel_ == nullptr
        || viewportExportImageButton_ == nullptr
        || viewportExportMp4Button_ == nullptr) {
        return;
    }

    bool hasPreview = false;
    if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        hasPreview = task != nullptr && task->hasResult;
    } else if (currentWorkspaceTab_ == DesignTab) {
        const gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        hasPreview = task != nullptr && designTaskHasRuntimeData(*task);
    }
    if (!hasPreview && viewport_ && viewport_->renderSettings().studio() && viewport_->displayedModel()) {
        hasPreview = !viewport_->displayedModel()->generalizedNodes().empty();
    }
    const bool hasAnimationContext =
        viewportAnimationPanel_ != nullptr
        && viewportAnimationPanel_->isVisible()
        && viewportAnimationSlider_ != nullptr
        && viewportAnimationSlider_->maximum() > viewportAnimationSlider_->minimum();

    viewportExportPanel_->setVisible(viewport_ != nullptr && hasPreview);
    viewportExportImageButton_->setEnabled(viewport_ != nullptr && hasPreview);
    viewportExportMp4Button_->setEnabled(viewport_ != nullptr && hasAnimationContext);
    updateViewportOverlayLayout();
}

QImage MainWindow::captureViewportImageForExport(const SceneViewportWidget::DisplayStyle& style,
                                                 const QSize& outputSize,
                                                 const ViewportExportSettings* settings) {
    if (!viewport_) return {};
    const auto previousStyle = viewport_->displayStyle();
    const auto previousRender = viewport_->renderSettings();
    const auto previousCamera = viewport_->cameraState();
    auto restore = qScopeGuard([&] {
        viewport_->setCameraState(previousCamera);
        viewport_->setDisplayStyle(previousStyle);
        viewport_->setRenderSettings(previousRender);
    });
    viewport_->setDisplayStyle(style);
    const QSize target = (outputSize.isEmpty() ? viewport_->size() : outputSize)
                             .boundedTo(QSize(7680, 4320));
    if (target.isEmpty()) return {};
    const bool quality = settings && settings->highQuality && previousRender.studio();
    if (settings && previousRender.studio()) {
        auto render = previousRender;
        render.gradient = style.backgroundMode == SceneViewportWidget::BackgroundMode::DefaultGradient;
        render.background = style.backgroundColor;
        render.highQuality = quality;
        render.transparentBackground = settings->transparent;
        if (quality) render.shadowSize = 4096;
        viewport_->setRenderSettings(render);
    }
    QPointF trackingOffset;
    if (settings && settings->follow != 0 && viewport_->displayedModel()) {
        QVector3D center;
        int count = 0;
        for (const auto& node : viewport_->displayedModel()->generalizedNodes()) {
            if (settings->follow > 0 && node.id != settings->follow) continue;
            for (const auto& sub : node.subnodes) {
                if (!sub.active) continue;
                center += sub.localCoord;
                ++count;
            }
        }
        if (count) {
            const auto point = viewport_->layerProjectToScreen(center / float(count));
            trackingOffset = QRectF(viewport_->rect()).center() + previousCamera.panOffset - point;
        }
    }
    const auto renderAt = [&](const QSize& canvas) -> QImage {
        if (!trackingOffset.isNull()) {
            // Projection uses the shorter side of safeRectForCanvas (24 px inset);
            // scaledPanOffsetForCanvas instead scales X and Y independently. Undo
            // that mapping only for tracking, retaining the user's framing offset.
            const auto safeSpan = [](const QSize& s) {
                return double(std::max(1, std::min(s.width(), s.height()) - 2 * 24));
            };
            const double projectionRatio = safeSpan(canvas) / safeSpan(viewport_->size());
            auto camera = previousCamera;
            camera.panOffset += QPointF(trackingOffset.x() * projectionRatio * viewport_->width() / canvas.width(),
                                        trackingOffset.y() * projectionRatio * viewport_->height() / canvas.height());
            viewport_->setCameraState(camera);
        }
        auto image = viewport_->renderToImage(canvas);
        // Do not silently return a different background/material pass after
        // a failed high-resolution studio allocation. Retry at native size.
        if (settings && (settings->transparent || quality) && !viewport_->studioRendered()) return {};
        return image;
    };
    // UHD already uses multisampling and the high quality studio pass.
    if (quality && target.width() <= 1920 && target.height() <= 1080) {
        const auto large = renderAt(target * 2);
        if (!large.isNull()) {
            auto image = large.scaled(target, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
            if (!settings || !settings->motionBlur) gt::ui::paintPlaybackCurve(viewportAnimationPanel_,image);
            return image;
        }
    }
    auto image = renderAt(target);
    if (image.isNull() && !settings) { // preserve the legacy viewport capture fallback
        viewport_->repaint();
        image = viewport_->grabFramebuffer().scaled(target, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    }
    if (!settings || !settings->motionBlur) gt::ui::paintPlaybackCurve(viewportAnimationPanel_,image);
    return image;
}

namespace {
void seekMovie(const gt::analysis::AnalysisTask& task, QSlider* slider, double simulation, auto dynamicPose) {
    const auto& steps = task.staticResult.steps;
    if (task.typeKey == QStringLiteral("dynamic") && steps.size() > 1
        && steps.back().loadFactor > steps.front().loadFactor) {
        const auto frame = gt::movie::frameAt(steps, std::lerp(steps.front().loadFactor,
                                                              steps.back().loadFactor, simulation));
        dynamicPose(frame.index + 1, frame.fraction);
    } else if (const auto times=drivenSeconds(task,slider->maximum()); !times.isEmpty()) {
        slider->setValue(1+drivenIndexAt(times,std::lerp(times.first(),times.last(),simulation)));
    } else {
        slider->setValue(qRound(std::lerp(double(slider->minimum()),
                                                            double(slider->maximum()), simulation)));
    }
}
} // namespace

QImage MainWindow::renderMovieFrame(const ViewportExportSettings& settings, const QSize& size,
                                    double progress) {
    const auto* task = selectedAnalysisTask();
    if (!task || !viewport_ || !viewportAnimationSlider_) return {};
    const double simulation = viewportAnimationReverseEnabled() ? 1. - progress : progress;
    seekMovie(*task,viewportAnimationSlider_,simulation,[this](int value,double fraction) {
        displayDynamicFrame(value,fraction);
    });
    viewport_->setCameraState(settings.cameraAt(progress));
    return captureViewportImageForExport(settings.displayStyle, size, &settings);
}

bool MainWindow::exportViewportAnimationMp4(const QString& filePath,
                                           const ViewportExportSettings& settings,
                                           QString* errorMessage, bool showProgress) {
    if (!viewport_ || !viewportAnimationSlider_) return false;
    const int minimum = viewportAnimationSlider_->minimum();
    const int maximum = viewportAnimationSlider_->maximum();
    if (maximum <= minimum) return false;
    const auto* task = selectedAnalysisTask();
    if (!task) return false;
    int count = maximum - minimum + 1;
    if (const double duration = playbackSpan(*task,count)/viewportAnimationSpeedMultiplier(); duration>0.) {
        const double frames = duration * settings.fps;
        if (!std::isfinite(frames) || frames > std::numeric_limits<int>::max() - 1.) {
            if (errorMessage) *errorMessage = tr("动画过长，请提高播放速度或降低帧率。");
            return false;
        }
        if (duration > 0.) count = std::max(2, qRound(frames));
    }

    // Keep the previous file intact until the encoder has finalized all frames.
    // Media Foundation requires an exclusive native handle. QTemporaryFile
    // keeps its handle after close(), so use a fresh file in a private directory.
    QTemporaryDir encoded(QFileInfo(filePath).absoluteDir().filePath(QStringLiteral(".cgcs-XXXXXX")));
    if (!encoded.isValid()) {
        if (errorMessage) *errorMessage = encoded.errorString();
        return false;
    }
    const auto temporaryPath = encoded.filePath(QStringLiteral("render.mp4"));
    std::unique_ptr<QProgressDialog> progress;
    if (showProgress) {
        progress = std::make_unique<QProgressDialog>(tr("正在导出 MP4…"), tr("取消"), 0, count, this);
        progress->setWindowModality(Qt::ApplicationModal);
        progress->setAutoClose(false);
        progress->setAutoReset(false);
        progress->setMinimumDuration(0);
        progress->show();
    }
    // Without the modal progress dialog, avoid input changing the active task mid-export.
    const auto pump = [showProgress] {
        QCoreApplication::processEvents(showProgress ? QEventLoop::AllEvents : QEventLoop::ExcludeUserInputEvents);
    };
    const auto stopped = [&] { return progress ? progress->wasCanceled() : aiStopRequested_; };
    const auto provider = [&](int i) -> QImage {
        if (progress) progress->setValue(i);
        const int taps = settings.motionBlur ? 4 : 1;
        QImage result;
        for (int sample = 0; sample < taps; ++sample) {
            pump();
            if (stopped()) return {};
            // A centered 180-degree shutter. Endpoints hold their boundary pose.
            const double offset = ((sample + .5) / taps - .5) * .5;
            const double t = std::clamp((i + offset) / (count - 1), 0., 1.);
            auto image = renderMovieFrame(settings, settings.outputSize, t);
            if (image.isNull()) return {};
            if (sample == 0) {
                result = std::move(image).convertToFormat(QImage::Format_RGB32);
            } else {
                QPainter painter(&result);
                painter.setOpacity(1. / (sample + 1));
                painter.drawImage(0, 0, image);
            }
        }
        if (settings.motionBlur && gt::ui::playbackCurveState(viewportAnimationPanel_).value("visible").toBool()) {
            // Blend only the scene. Composite one sharp trace, value and marker
            // at the shutter midpoint, using the exact same playback mapping.
            const double t = double(i)/(count-1);
            seekMovie(*task,viewportAnimationSlider_,viewportAnimationReverseEnabled()?1.-t:t,
                      [this](int value,double fraction) { displayDynamicFrame(value,fraction); });
            gt::ui::paintPlaybackCurve(viewportAnimationPanel_,result);
        }
        return result;
    };
    const bool ok = gt::exporting::writeStreamToMp4(temporaryPath, count, settings.fps, provider, errorMessage);
    if (stopped()) {
        if (errorMessage) errorMessage->clear();
        return false;
    }
    if (!ok) return false;
    if (progress) progress->setLabelText(tr("正在保存视频…"));
    QFile source(temporaryPath);
    QSaveFile output(filePath);
    if (!source.open(QIODevice::ReadOnly) || !output.open(QIODevice::WriteOnly)) {
        if (errorMessage) *errorMessage = source.isOpen() ? output.errorString() : source.errorString();
        return false;
    }
    while (!source.atEnd()) {
        pump();
        if (stopped()) {
            if (errorMessage) errorMessage->clear();
            return false;
        }
        const auto chunk = source.read(4 * 1024 * 1024);
        if (chunk.isEmpty() || output.write(chunk) != chunk.size()) {
            if (errorMessage) *errorMessage = chunk.isEmpty() ? source.errorString() : output.errorString();
            return false;
        }
    }
    if (!output.commit()) {
        if (errorMessage) *errorMessage = output.errorString();
        return false;
    }
    if (progress) progress->setValue(count);
    return true;
}

void MainWindow::handleExportContourImage() {
    if (!viewport_) return;
    const bool playing = viewportAnimationTimer_ && viewportAnimationTimer_->isActive();
    stopDrivenAnimation();
    auto restore = qScopeGuard([&] { if (playing) handleDrivenAnimationPlayPause(); });
    ViewportExportDialog dialog(*viewport_, false, [this](const auto& s, const QSize& size, double) {
        return captureViewportImageForExport(s.displayStyle, size, &s);
    }, this);
    if (dialog.exec() != QDialog::Accepted) return;
    const auto settings = dialog.settings();
    const auto filter = settings.transparent ? QStringLiteral("PNG Image (*.png)")
                                            : QStringLiteral("PNG Image (*.png);;JPEG Image (*.jpg *.jpeg)");
    QString path = QFileDialog::getSaveFileName(this, tr("导出图片"), QStringLiteral("CGCS.png"), filter);
    if (path.trimmed().isEmpty()) return;
    const bool jpeg = !settings.transparent && (path.endsWith(".jpg", Qt::CaseInsensitive)
                                               || path.endsWith(".jpeg", Qt::CaseInsensitive));
    if (!jpeg && !path.endsWith(".png", Qt::CaseInsensitive)) path += QStringLiteral(".png");
    const auto image = captureViewportImageForExport(settings.displayStyle, settings.outputSize, &settings);
    QSaveFile output(path);
    if (image.isNull() || !output.open(QIODevice::WriteOnly)
        || !image.save(&output, jpeg ? "JPEG" : "PNG", jpeg ? 96 : -1) || !output.commit()) {
        QMessageBox::warning(this, tr("导出图片"), image.isNull() && settings.transparent
            ? tr("当前视图无法生成透明背景。请检查显卡支持或降低分辨率。") : tr("图片导出失败。"));
        return;
    }
    setStatusOverrideText(tr("已导出图片 %1").arg(QFileInfo(path).fileName()));
}

void MainWindow::handleExportContourMp4() {
    if (!viewport_ || !viewportAnimationSlider_
        || viewportAnimationSlider_->maximum() <= viewportAnimationSlider_->minimum()) return;
    const auto* task = selectedAnalysisTask();
    if (!task) return;
    const bool dynamic = task->typeKey == QStringLiteral("dynamic");
    const bool playing = viewportAnimationTimer_ && viewportAnimationTimer_->isActive();
    const int previous = viewportAnimationSlider_->value();
    const double fraction = dynamicFrameFraction_;
    const double drivenFraction=drivenPlaybackFraction_;
    const auto camera = viewport_->cameraState();
    stopDrivenAnimation();
    auto restore = qScopeGuard([&] {
        if (dynamic) displayDynamicFrame(previous, fraction);
        else { viewportAnimationSlider_->setValue(previous); drivenPlaybackFraction_=drivenFraction; }
        viewport_->setCameraState(camera);
        if (playing) handleDrivenAnimationPlayPause();
    });
    const double duration = playbackSpan(*task,viewportAnimationSlider_->maximum())/viewportAnimationSpeedMultiplier();
    ViewportExportDialog dialog(*viewport_, true, [this](const auto& s, const QSize& size, double t) {
        auto preview = s;
        preview.motionBlur = false; // Preview is one exposure at the selected time.
        return renderMovieFrame(preview, size, t);
    }, this, duration, viewportAnimationSlider_->maximum() - viewportAnimationSlider_->minimum() + 1);
    if (dialog.exec() != QDialog::Accepted) return;
    const auto settings = dialog.settings();
    QString path = QFileDialog::getSaveFileName(this, tr("导出 MP4 动画"), QStringLiteral("CGCS.mp4"),
                                                QStringLiteral("MP4 Video (*.mp4)"));
    if (path.trimmed().isEmpty()) return;
    if (!path.endsWith(".mp4", Qt::CaseInsensitive)) path += QStringLiteral(".mp4");
    QString error;
    if (!exportViewportAnimationMp4(path, settings, &error)) {
        if (!error.isEmpty()) QMessageBox::warning(this, tr("导出 MP4 动画"), error);
        return;
    }
    setStatusOverrideText(tr("已导出 MP4 动画 %1").arg(QFileInfo(path).fileName()));
}

void MainWindow::stopDrivenAnimation() {
    if (viewportAnimationTimer_ != nullptr && viewportAnimationTimer_->isActive()) {
        viewportAnimationTimer_->stop();
    }
    if (viewportAnimationPlayButton_ != nullptr) {
        viewportAnimationPlayButton_->setText(QStringLiteral("Play"));
    }
    if (viewport_ != nullptr) {
        viewport_->setAnimationPlaybackActive(false); // 恢复高质量线条抗锯齿
    }
}

void MainWindow::setPlaybackSpeed(double speed) {
    auto* box = viewportAnimationSpeedCombo_;
    if (!box) return;
    if (!(speed >= .05 && speed <= 20.)) speed = viewportAnimationSpeedMultiplier();
    // Keep a single custom entry, so a partially typed number never changes playback.
    int i = box->findData(speed);
    if (i < 0) {
        QSignalBlocker guard(box);
        if (box->count() > 10) box->removeItem(10);
        box->addItem(QString::number(speed, 'g', 10) + "x", speed);
        i = box->count()-1;
    }
    box->setCurrentIndex(i);
    box->setEditText(box->itemText(i));
}

double MainWindow::viewportAnimationSpeedMultiplier() const {
    if (viewportAnimationSpeedCombo_ == nullptr) {
        return 1.0;
    }
    bool ok = false;
    const double speed = viewportAnimationSpeedCombo_->currentData().toDouble(&ok);
    if (!ok || !std::isfinite(speed) || speed <= 0.0) {
        return 1.0;
    }
    return std::clamp(speed, 0.05, 20.0);
}

bool MainWindow::viewportAnimationReverseEnabled() const {
    return viewportAnimationReverseButton_ != nullptr && viewportAnimationReverseButton_->isChecked();
}

void MainWindow::updateViewportAnimationTimerInterval() {
    if (viewportAnimationTimer_ == nullptr) {
        return;
    }
    const auto* task = currentWorkspaceTab_ == AnalysisTab ? selectedAnalysisTask() : nullptr;
    const bool dynamic = task && (task->typeKey == QStringLiteral("dynamic")
        || (task->typeKey == "drivensimulation" && drivenPlaybackTimes_.size() > 1));
    viewportAnimationTimer_->setTimerType(dynamic ? Qt::PreciseTimer : Qt::CoarseTimer);
    viewportAnimationTimer_->setInterval(dynamic ? 16 : std::clamp(
        int(std::lround(350. / viewportAnimationSpeedMultiplier())), 5, 7000));
}

void MainWindow::displayDynamicFrame(int sliderValue, double fraction) {
    if (!viewportAnimationSlider_) return;
    {
        QSignalBlocker blocker(viewportAnimationSlider_);
        viewportAnimationSlider_->setValue(sliderValue);
        staticAnimationStepIndex_ = viewportAnimationSlider_->value() - 1;
    }
    dynamicFrameFraction_ = fraction;
    refreshViewportPreviewOnly();
    updateDrivenAnimationUi();
}

void MainWindow::handleDrivenAnimationStepChanged(int value) {
    if (currentWorkspaceTab_ != AnalysisTab || taskTree_ == nullptr || value <= 0) {
        return;
    }
    QTreeWidgetItem* current = taskTree_->currentItem();
    if (current == nullptr) {
        return;
    }
    QString previewKind = current->data(0, kTaskPreviewKindRole).toString();
    const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
    if (task == nullptr) {
        return;
    }

    if (task->typeKey == QStringLiteral("drivensimulation")) {
        drivenAnimationStepIndex_ = value - 1;
        drivenPlaybackFraction_ = 0.;
        if (dynamicPlaybackClock_.isValid()) dynamicPlaybackClock_.restart();
    } else if (gt::analysis::taskUsesStaticPostProcessing(task->typeKey)) {
        // 含 dynamic：动力时程逐帧也走静力动画载体，滑块/定时器须更新此索引才会换帧。
        dynamicFrameFraction_ = 0.;
        staticAnimationStepIndex_ = value - 1;
        if (dynamicPlaybackClock_.isValid()) dynamicPlaybackClock_.restart();
    }

    if (previewKind == QStringLiteral("driven_animation")
        || previewKind == QStringLiteral("static_animation")) {
        refreshViewportPreviewOnly();
        updateDrivenAnimationUi();
        return;
    }

    if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_shape_"))
        || previewKindStartsWith(previewKind, QStringLiteral("driven_step_force_"))
        || previewKindStartsWith(previewKind, QStringLiteral("driven_step_group_"))
        || previewKindStartsWith(previewKind, QStringLiteral("static_step_displacement_"))
        || previewKindStartsWith(previewKind, QStringLiteral("static_step_force_"))
        || previewKindStartsWith(previewKind, QStringLiteral("static_step_group_"))) {
        refreshViewportPreviewOnly();
        updateDrivenAnimationUi();
        return;
    }

    QString prefix;
    const QString componentSuffix =
        previewBaseKind(previewKind) == previewKind
            ? QString()
            : QStringLiteral(":%1").arg(previewComponent(previewKind));
    if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_shape_"))) {
        prefix = QStringLiteral("driven_step_shape_");
    } else if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_force_"))) {
        prefix = QStringLiteral("driven_step_force_");
    } else if (previewKindStartsWith(previewKind, QStringLiteral("driven_step_group_"))) {
        prefix = QStringLiteral("driven_step_group_");
    } else if (previewKindStartsWith(previewKind, QStringLiteral("static_step_displacement_"))) {
        prefix = QStringLiteral("static_step_displacement_");
    } else if (previewKindStartsWith(previewKind, QStringLiteral("static_step_force_"))) {
        prefix = QStringLiteral("static_step_force_");
    } else if (previewKindStartsWith(previewKind, QStringLiteral("static_step_group_"))) {
        prefix = QStringLiteral("static_step_group_");
    } else {
        refreshSceneModelBindings();
        updateDrivenAnimationUi();
        return;
    }

    int targetStepNumber = value;
    if (task->typeKey == QStringLiteral("drivensimulation")) {
        const int vectorIndex = drivenStepVectorIndexForDisplayIndex(task->drivenResult, value - 1);
        if (vectorIndex >= 0 && vectorIndex < static_cast<int>(task->drivenResult.steps.size())) {
            targetStepNumber = task->drivenResult.steps[static_cast<std::size_t>(vectorIndex)].index;
        }
    }

    const int taskId = current->data(0, kTaskIdRole).toInt();
    QTreeWidgetItemIterator iterator(taskTree_);
    while (*iterator != nullptr) {
        QTreeWidgetItem* item = *iterator;
        if (item->data(0, kTaskItemKindRole).toString() == QStringLiteral("analysis_preview")
            && item->data(0, kTaskIdRole).toInt() == taskId
            && item->data(0, kTaskPreviewKindRole).toString()
                   == prefix + QString::number(targetStepNumber) + componentSuffix) {
            taskTree_->setCurrentItem(item);
            return;
        }
        ++iterator;
    }
    refreshSceneModelBindings();
    updateDrivenAnimationUi();
}

void MainWindow::handleDrivenAnimationPlayPause() {
    if (viewportAnimationTimer_ == nullptr || viewportAnimationSlider_ == nullptr) {
        return;
    }
    if (viewportAnimationTimer_->isActive()) {
        stopDrivenAnimation();
        return;
    }
    const int minimum = viewportAnimationSlider_->minimum();
    const int maximum = viewportAnimationSlider_->maximum();
    if (maximum <= minimum) {
        return;
    }
    const auto* task = currentWorkspaceTab_ == AnalysisTab ? selectedAnalysisTask() : nullptr;
    drivenPlaybackTimes_ = task ? drivenSeconds(*task,maximum) : QList<double>{};
    if (viewportAnimationReverseEnabled()) {
        const double fraction = drivenPlaybackTimes_.isEmpty() ? dynamicFrameFraction_ : drivenPlaybackFraction_;
        if (viewportAnimationSlider_->value() <= minimum && fraction == 0.) {
            viewportAnimationSlider_->setValue(maximum);
        }
    } else if (viewportAnimationSlider_->value() >= maximum) {
        viewportAnimationSlider_->setValue(minimum);
    }
    updateViewportAnimationTimerInterval();
    dynamicPlaybackClock_.restart();      // 墙钟驱动起点
    viewportAnimationTimer_->start();
    if (viewport_ != nullptr) {
        viewport_->setAnimationPlaybackActive(true); // 播放期关闭线条抗锯齿提速
    }
    viewportAnimationPlayButton_->setText(QStringLiteral("Pause"));
}

void MainWindow::advanceDrivenAnimationFrame() {
    if (viewportAnimationSlider_ == nullptr) {
        return;
    }
    const int minimum = viewportAnimationSlider_->minimum();
    const int maximum = viewportAnimationSlider_->maximum();
    if (maximum <= minimum) {
        stopDrivenAnimation();
        return;
    }
    const bool reverse = viewportAnimationReverseEnabled();
    const int currentValue = viewportAnimationSlider_->value();
    const auto* task = currentWorkspaceTab_ == AnalysisTab ? selectedAnalysisTask() : nullptr;
    if (task && task->typeKey == "drivensimulation" && dynamicPlaybackClock_.isValid()
        && drivenPlaybackTimes_.size() == maximum) {
        const auto& times = std::as_const(drivenPlaybackTimes_);
        const double elapsed = dynamicPlaybackClock_.nsecsElapsed() * 1.e-9 * viewportAnimationSpeedMultiplier();
        dynamicPlaybackClock_.restart();
        const double now = std::lerp(times[currentValue-1], times[std::min(currentValue, maximum-1)], drivenPlaybackFraction_);
        const double next = std::clamp(now + (reverse ? -elapsed : elapsed), times.first(), times.last());
        const int ix = drivenIndexAt(times,next);
        // Hold the actual solved pose between timestamps. Never invent intermediate contact forces.
        drivenPlaybackFraction_ = ix+1 < maximum && times[ix+1] > times[ix]
            ? (next-times[ix])/(times[ix+1]-times[ix]) : 0.;
        if (ix+1 != currentValue) {
            QSignalBlocker guard(viewportAnimationSlider_);
            viewportAnimationSlider_->setValue(ix+1);
            drivenAnimationStepIndex_ = ix;
            refreshViewportPreviewOnly();
            updateDrivenAnimationUi();
        }
        if (reverse ? next <= times.first() : next >= times.last()) stopDrivenAnimation();
        return;
    }
    if (task && task->typeKey == QStringLiteral("dynamic") && dynamicPlaybackClock_.isValid()
        && maximum == int(task->staticResult.steps.size())) {
        const auto& steps = task->staticResult.steps;
        const double start = steps.front().loadFactor;
        const double end = steps.back().loadFactor;
        if (end > start) {
            const double dt = dynamicPlaybackClock_.nsecsElapsed() * 1.e-9 * viewportAnimationSpeedMultiplier();
            dynamicPlaybackClock_.restart();
            const double now = gt::movie::timeAt(steps, currentValue - 1, dynamicFrameFraction_);
            const double next = std::clamp(now + (reverse ? -dt : dt), start, end);
            const auto frame = gt::movie::frameAt(steps, next);
            displayDynamicFrame(frame.index + 1, frame.fraction);
            if (reverse ? next <= start : next >= end) stopDrivenAnimation();
            return;
        }
    }
    const int nextValue = std::clamp(currentValue + (reverse ? -1 : 1), minimum, maximum);
    viewportAnimationSlider_->setValue(nextValue);
    if (reverse ? nextValue <= minimum : nextValue >= maximum) stopDrivenAnimation();
}
