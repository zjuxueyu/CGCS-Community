#include "optimization/StructuralOptimizationWindow.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QButtonGroup>
#include <QCloseEvent>
#include <QComboBox>
#include <QCoreApplication>
#include <QEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QHash>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QSet>
#include <QShowEvent>
#include <QSignalBlocker>
#include <QSplitter>
#include <QStackedWidget>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <cmath>
#include <limits>
#include <thread>
#include <unordered_map>

#include "SceneViewportWidget.h"
#include "analysis/OptimizationObjectiveUtils.h"
#include "optimization/StructuralOptimizationMonitorPanel.h"
#include "optimization/StructuralOptimizationSettingsPanel.h"
#include "optimization/StructuralOptimizationStorage.h"
#include "ui/UiScale.h"

namespace {

using Service = gt::analysis::StructuralOptimizationService;
using gt::model::GuiModel;
using gt::optimization::StructuralOptimizationStorage;
using PickTarget = StructuralOptimizationSettingsPanel::PickTarget;

// Colours of the optimization's members and of its nodes in the structure view, apart from the selection's yellow.
const QColor kFocusColor(255, 72, 186);
const QColor kFocusNodeColor(255, 136, 0);

// Result kinds of the comparison, as item data: a displacement component 0..2 (X/Y/Z), the
// total displacement, or the axial force.
constexpr int kTotalDisplacement = -1;
constexpr int kAxialForce = 3;

QString number(double value, int precision = 5) {
    return QString::number(std::isfinite(value) ? value : 0.0, 'g', precision);
}

bool isSingleNode(const gt::model::GeneralizedNode& node) {
    return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

// Reports resizes of the watched view and mouse presses or wheel turns on it.
class ViewWatcher : public QObject {
public:
    ViewWatcher(QObject* parent, std::function<void()> onResize, std::function<void()> onUserInput)
        : QObject(parent),
          onResize_(std::move(onResize)),
          onUserInput_(std::move(onUserInput)) {}

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (event->type() == QEvent::Resize) {
            onResize_();
        } else if (event->type() == QEvent::MouseButtonPress || event->type() == QEvent::Wheel) {
            onUserInput_();
        }
        return QObject::eventFilter(watched, event);
    }

private:
    std::function<void()> onResize_;
    std::function<void()> onUserInput_;
};

// Shape values in m, prestress in kN.
double displayValue(const Service::VariableValue& variable, double value) {
    return variable.prestress ? value / 1000.0 : value;
}

// The starting design and the optimum of a result, solved for the before/after views.
struct CompareStates {
    bool ok = false;
    QString error;
    Service::StateSolution before;
    Service::StateSolution after;
};

CompareStates solveCompareStates(const GuiModel& baseline,
                                 Service::Options options,
                                 const Service::Result& result,
                                 const std::shared_ptr<std::atomic_bool>& abandon) {
    options.monitorCallback = nullptr;
    options.stopRequestedCallback = [abandon]() { return abandon->load(); };
    std::vector<double> start;
    std::vector<double> best;
    for (const Service::VariableValue& variable : result.variables) {
        start.push_back(variable.start);
        best.push_back(variable.value);
    }
    CompareStates states;
    states.ok = Service::solveState(baseline, options, start, &states.before, &states.error)
                && Service::solveState(baseline, options, best, &states.after, &states.error);
    return states;
}

// Nodal displacements of `model` from `design`, by subnode: the length, or the signed
// global component 0..2.
std::unordered_map<int, double> displacementsFrom(const GuiModel& model, const GuiModel& design, int component) {
    std::unordered_map<int, double> values;
    for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            const gt::model::Subnode* origin = design.findSubnode(subnode.id);
            if (origin == nullptr) {
                continue;
            }
            const gt::math::Vector3 delta = subnode.preciseLocalCoord - origin->preciseLocalCoord;
            const double value = component >= 0 && component < 3 ? delta(component) : delta.norm();
            if (std::isfinite(value)) {
                values.emplace(subnode.id, value);
            }
        }
    }
    return values;
}

// Axial forces (N) of line elements and beams; beams are keyed by -id as the viewport expects.
std::unordered_map<int, double> axialForces(const gt::analysis::FormFindingResult& result) {
    std::unordered_map<int, double> values;
    const gt::analysis::optimization::MemberForces forces(result);
    for (const auto& [id, force] : forces.lineAxial) {
        if (std::isfinite(force)) {
            values.emplace(id, force);
        }
    }
    for (const auto& [id, force] : forces.beamAxial) {
        if (std::isfinite(force)) {
            values.emplace(-id, force);
        }
    }
    return values;
}

std::pair<double, double> valueRange(const std::unordered_map<int, double>& values) {
    if (values.empty()) {
        return {0.0, 0.0};
    }
    double low = std::numeric_limits<double>::infinity();
    double high = -low;
    for (const auto& [id, value] : values) {
        Q_UNUSED(id);
        low = std::min(low, value);
        high = std::max(high, value);
    }
    return {low, high};
}

} // namespace

struct StructuralOptimizationWindow::Impl {
    enum class Pick {
        None,
        Nodes,
        GroupElements,
        UniformityElements
    };

    explicit Impl(StructuralOptimizationWindow* owner)
        : q(owner) {}

    StructuralOptimizationWindow* q;
    GuiModel baseline;
    QString baselineName;
    bool hasResult = false;
    Service::Result result;
    Options resultOptions;
    GuiModel optimizedModel;
    bool hasOptimizedModel = false;
    bool applied = false;

    QSplitter* mainSplit = nullptr;
    StructuralOptimizationSettingsPanel* settings = nullptr;
    // Page 0: the baseline for settings and picking; page 1: before/after result contours side by side.
    QStackedWidget* viewStack = nullptr;
    SceneViewportWidget* viewport = nullptr;
    std::array<SceneViewportWidget*, 2> compareViews{};
    std::array<QLabel*, 2> compareTitles{};
    QToolButton* structureModeButton = nullptr;
    QToolButton* compareModeButton = nullptr;
    QComboBox* caseCombo = nullptr;
    QComboBox* resultKindCombo = nullptr;
    // Solved starting design and optimum of the current result.
    bool hasCompare = false;
    bool compareComputing = false;
    int compareGeneration = 0;
    std::array<Service::StateSolution, 2> compareStates;
    std::shared_ptr<std::atomic_bool> abandon = std::make_shared<std::atomic_bool>(false);
    QWidget* resultPanel = nullptr;
    QLabel* objectiveSummary = nullptr;
    QTableWidget* resultTable = nullptr;
    QDialog* monitorDialog = nullptr;
    StructuralOptimizationMonitorPanel* monitor = nullptr;
    QPushButton* monitorStopButton = nullptr;
    QLabel* baselineLabel = nullptr;
    QPushButton* rebuildButton = nullptr;
    QPushButton* runButton = nullptr;
    QPushButton* stopButton = nullptr;
    QPushButton* monitorButton = nullptr;
    QPushButton* applyButton = nullptr;

    Pick pick = Pick::None;
    QVector<int> lineElementIds;
    QVector<int> type1ElementIds;
    QSet<int> lineElementSet;
    QSet<int> type1ElementSet;

    bool running = false;
    // The current run was started through startRun (AI): its failure is reported to the caller.
    bool external = false;
    bool closing = false;
    bool sizedAfterShow = false;
    // The view is refitted whenever it is resized until the user moves the camera.
    bool keepFitted = true;
    bool fitQueued = false;
    std::shared_ptr<std::atomic_bool> cancel;
    std::function<QString()> runBlocker;
    std::function<bool(GuiModel*, QString*)> baselineProvider;
    SolverSettingsProvider solverSettings;
    ApplyHandler applyHandler;

    void build();
    void buildMonitorDialog();
    void loadBaseline();
    void restore(const QJsonObject& saved);
    void showStructure();
    void setViewMode(bool compare);
    bool comparing() const {
        return viewStack->currentIndex() == 1;
    }
    SceneViewportWidget* activeView() const {
        return comparing() ? compareViews[0] : viewport;
    }
    void watchView(SceneViewportWidget* view);
    void setCompareStates(CompareStates states);
    void solveCompareInBackground();
    void clearCompare();
    void refreshCompare();
    void refreshPreview();
    void beginPick(Pick kind);
    void endPick();
    void addPickedNodes(const QVector<int>& subnodeIds);
    void addPickedOwners(const QVector<int>& ownerIds);
    void addPickedElements(const QVector<int>& elementIds);
    void startRun();
    void launch(Options options);
    void requestStop();
    void showMonitor();
    void finishRun(const Service::Result& runResult, const GuiModel& optimized, const Options& options, CompareStates states);
    void refreshResultView();
    bool applyResult(QString* message);
    void resetBaseline(GuiModel model, QString name, const Options& options);
    void rebuildBaseline();
    void updateButtons();
    void fitView() {
        keepFitted = true;
        // In the comparison the right view follows the left one's camera.
        activeView()->fitView();
    }
    void inform(const QString& text) {
        QMessageBox::information(q, QCoreApplication::translate("CGCS", "工程结构优化"), text);
    }
    QJsonObject state() const;
    void publish() {
        emit q->stateChanged(state());
    }
};

void StructuralOptimizationWindow::Impl::build() {
    auto* root = new QVBoxLayout(q);
    root->setContentsMargins(gt::ui::dp(6), gt::ui::dp(6), gt::ui::dp(6), gt::ui::dp(6));
    root->setSpacing(gt::ui::dp(6));

    mainSplit = new QSplitter(Qt::Horizontal, q);
    mainSplit->setChildrenCollapsible(false);
    auto* settingsScroll = new QScrollArea(mainSplit);
    settingsScroll->setWidgetResizable(true);
    settingsScroll->setFrameShape(QFrame::NoFrame);
    settingsScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    settings = new StructuralOptimizationSettingsPanel(settingsScroll);
    settingsScroll->setWidget(settings);
    settingsScroll->setMinimumWidth(gt::ui::dp(310));
    mainSplit->addWidget(settingsScroll);

    auto* viewArea = new QWidget(mainSplit);
    auto* viewLayout = new QVBoxLayout(viewArea);
    viewLayout->setContentsMargins(0, 0, 0, 0);
    viewLayout->setSpacing(gt::ui::dp(4));
    auto* viewTools = new QHBoxLayout();
    viewTools->setSpacing(gt::ui::dp(4));
    structureModeButton = new QToolButton(viewArea);
    structureModeButton->setText(QCoreApplication::translate("CGCS", "结构"));
    compareModeButton = new QToolButton(viewArea);
    compareModeButton->setText(QCoreApplication::translate("CGCS", "优化前后对比"));
    auto* modeGroup = new QButtonGroup(viewArea);
    for (QToolButton* button : {structureModeButton, compareModeButton}) {
        button->setCheckable(true);
        modeGroup->addButton(button);
        viewTools->addWidget(button);
    }
    structureModeButton->setChecked(true);
    viewTools->addSpacing(gt::ui::dp(8));
    caseCombo = new QComboBox(viewArea);
    caseCombo->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    resultKindCombo = new QComboBox(viewArea);
    resultKindCombo->addItem(QCoreApplication::translate("CGCS", "总位移"), kTotalDisplacement);
    resultKindCombo->addItem(QCoreApplication::translate("CGCS", "X 向位移"), 0);
    resultKindCombo->addItem(QCoreApplication::translate("CGCS", "Y 向位移"), 1);
    resultKindCombo->addItem(QCoreApplication::translate("CGCS", "Z 向位移"), 2);
    resultKindCombo->addItem(QCoreApplication::translate("CGCS", "轴力"), kAxialForce);
    viewTools->addWidget(caseCombo);
    viewTools->addWidget(resultKindCombo);
    viewTools->addStretch(1);
    const std::pair<QString, SceneViewportWidget::ViewPreset> presets[] = {
        {QStringLiteral("轴测"), SceneViewportWidget::ViewPreset::Isometric},
        {QStringLiteral("俯视"), SceneViewportWidget::ViewPreset::Top},
        {QStringLiteral("正视"), SceneViewportWidget::ViewPreset::Front}};
    for (const auto& [label, preset] : presets) {
        auto* button = new QToolButton(viewArea);
        button->setText(label);
        viewTools->addWidget(button);
        QObject::connect(button, &QToolButton::clicked, q, [this, preset]() {
            activeView()->setViewPreset(preset);
            fitView();
        });
    }
    auto* fitButton = new QToolButton(viewArea);
    fitButton->setText(QCoreApplication::translate("CGCS", "全部显示"));
    viewTools->addWidget(fitButton);
    viewLayout->addLayout(viewTools);

    viewStack = new QStackedWidget(viewArea);
    viewport = new SceneViewportWidget(viewStack);
    viewport->setMinimumSize(gt::ui::dps(420, 300));
    viewport->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    // Members outside the optimization are drawn as thin gray lines.
    viewport->setSpotlightThinGhosts(true);
    watchView(viewport);
    viewStack->addWidget(viewport);
    auto* comparePage = new QWidget(viewStack);
    auto* compareLayout = new QHBoxLayout(comparePage);
    compareLayout->setContentsMargins(0, 0, 0, 0);
    compareLayout->setSpacing(gt::ui::dp(4));
    for (int side = 0; side < 2; ++side) {
        auto* column = new QVBoxLayout();
        column->setSpacing(gt::ui::dp(2));
        compareTitles[static_cast<std::size_t>(side)] = new QLabel(comparePage);
        compareTitles[static_cast<std::size_t>(side)]->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        auto* view = new SceneViewportWidget(comparePage);
        view->setMinimumSize(gt::ui::dps(200, 240));
        view->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
        watchView(view);
        compareViews[static_cast<std::size_t>(side)] = view;
        column->addWidget(compareTitles[static_cast<std::size_t>(side)]);
        column->addWidget(view, 1);
        compareLayout->addLayout(column, 1);
    }
    // One camera for both halves.
    for (int side = 0; side < 2; ++side) {
        SceneViewportWidget* source = compareViews[static_cast<std::size_t>(side)];
        SceneViewportWidget* target = compareViews[static_cast<std::size_t>(1 - side)];
        QObject::connect(source, &SceneViewportWidget::cameraChanged, target, [source, target]() {
            target->setCameraState(source->cameraState());
        });
    }
    viewStack->addWidget(comparePage);
    viewLayout->addWidget(viewStack, 1);

    // Shown once there is a result, as tall as its rows; the view keeps the rest.
    resultPanel = new QWidget(viewArea);
    auto* resultLayout = new QVBoxLayout(resultPanel);
    resultLayout->setContentsMargins(0, 0, 0, 0);
    resultLayout->setSpacing(gt::ui::dp(4));
    // One line, so the strip's height is known in a single layout pass and the view can be fitted at once.
    objectiveSummary = new QLabel(resultPanel);
    objectiveSummary->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    resultLayout->addWidget(objectiveSummary);
    resultTable = new QTableWidget(resultPanel);
    resultTable->setColumnCount(7);
    resultTable->setHorizontalHeaderLabels({QStringLiteral("变量"),
                                            QStringLiteral("单位"),
                                            QStringLiteral("初始"),
                                            QStringLiteral("优化"),
                                            QStringLiteral("下限"),
                                            QStringLiteral("上限"),
                                            QStringLiteral("状态")});
    resultTable->verticalHeader()->setVisible(false);
    resultTable->verticalHeader()->setDefaultSectionSize(gt::ui::dp(24));
    resultTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    resultTable->setSelectionMode(QAbstractItemView::NoSelection);
    resultTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    resultTable->horizontalHeader()->setStretchLastSection(true);
    resultLayout->addWidget(resultTable);
    resultPanel->hide();
    viewLayout->addWidget(resultPanel);
    mainSplit->addWidget(viewArea);
    mainSplit->setStretchFactor(0, 0);
    mainSplit->setStretchFactor(1, 1);
    root->addWidget(mainSplit, 1);

    auto* bottom = new QHBoxLayout();
    bottom->setSpacing(gt::ui::dp(6));
    baselineLabel = new QLabel(q);
    baselineLabel->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    rebuildButton = new QPushButton(QCoreApplication::translate("CGCS", "重建基准"), q);
    rebuildButton->setToolTip(QCoreApplication::translate("CGCS", "以当前模型重建基准"));
    runButton = new QPushButton(QCoreApplication::translate("CGCS", "运行"), q);
    stopButton = new QPushButton(QCoreApplication::translate("CGCS", "停止"), q);
    monitorButton = new QPushButton(QCoreApplication::translate("CGCS", "迭代过程"), q);
    applyButton = new QPushButton(QCoreApplication::translate("CGCS", "应用到模型"), q);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), q);
    bottom->addWidget(baselineLabel, 1);
    bottom->addWidget(rebuildButton);
    bottom->addSpacing(gt::ui::dp(16));
    for (QPushButton* button : {runButton, stopButton, monitorButton, applyButton, closeButton}) {
        bottom->addWidget(button);
    }
    root->addLayout(bottom);

    buildMonitorDialog();

    QObject::connect(rebuildButton, &QPushButton::clicked, q, [this]() { rebuildBaseline(); });
    QObject::connect(fitButton, &QToolButton::clicked, q, [this]() { fitView(); });
    QObject::connect(structureModeButton, &QToolButton::clicked, q, [this]() { setViewMode(false); });
    QObject::connect(compareModeButton, &QToolButton::clicked, q, [this]() { setViewMode(true); });
    QObject::connect(caseCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), q, [this](int) { refreshCompare(); });
    QObject::connect(resultKindCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), q, [this](int) {
        refreshCompare();
    });
    QObject::connect(runButton, &QPushButton::clicked, q, [this]() { startRun(); });
    QObject::connect(stopButton, &QPushButton::clicked, q, [this]() { requestStop(); });
    QObject::connect(monitorButton, &QPushButton::clicked, q, [this]() { showMonitor(); });
    QObject::connect(applyButton, &QPushButton::clicked, q, [this]() {
        QString message;
        if (!applyResult(&message) && !message.isEmpty()) {
            QMessageBox::warning(q, QCoreApplication::translate("CGCS", "工程结构优化"), message);
        }
    });
    QObject::connect(closeButton, &QPushButton::clicked, q, &QWidget::close);

    QObject::connect(settings, &StructuralOptimizationSettingsPanel::pickVariableNodesRequested, q,
                     [this](int) { beginPick(Pick::Nodes); });
    QObject::connect(settings, &StructuralOptimizationSettingsPanel::pickGroupElementsRequested, q,
                     [this](int) { beginPick(Pick::GroupElements); });
    QObject::connect(settings, &StructuralOptimizationSettingsPanel::pickUniformityElementsRequested, q,
                     [this]() { beginPick(Pick::UniformityElements); });
    QObject::connect(settings, &StructuralOptimizationSettingsPanel::stopPickRequested, q, [this]() { endPick(); });
    QObject::connect(settings, &StructuralOptimizationSettingsPanel::selectionsChanged, q, [this]() { refreshPreview(); });

    QObject::connect(viewport, &SceneViewportWidget::pickModeEnded, q, [this]() { endPick(); });
    QObject::connect(viewport, &SceneViewportWidget::subnodePicked, q, [this](int subnodeId) {
        if (pick == Pick::Nodes && viewport->pickMode() == SceneViewportWidget::PickMode::Subnode) {
            addPickedNodes({subnodeId});
        }
    });
    QObject::connect(viewport, &SceneViewportWidget::ownerPicked, q, [this](int ownerId) {
        if (pick == Pick::Nodes && viewport->pickMode() == SceneViewportWidget::PickMode::Subnode) {
            addPickedOwners({ownerId});
        }
    });
    QObject::connect(viewport, &SceneViewportWidget::elementPicked, q, [this](int elementId) {
        if ((pick == Pick::GroupElements || pick == Pick::UniformityElements)
            && viewport->pickMode() == SceneViewportWidget::PickMode::Element) {
            addPickedElements({elementId});
        }
    });
    QObject::connect(viewport,
                     &SceneViewportWidget::boxSelectionRequested,
                     q,
                     [this](const QVector<int>& subnodeIds,
                            const QVector<int>& elementIds,
                            const QVector<int>&,
                            const QVector<int>&,
                            const QVector<int>&,
                            const QVector<int>&,
                            Qt::KeyboardModifiers,
                            bool) {
                         if (pick == Pick::Nodes && viewport->pickMode() == SceneViewportWidget::PickMode::Subnode) {
                             addPickedNodes(subnodeIds);
                         } else if (pick != Pick::None && pick != Pick::Nodes
                                    && viewport->pickMode() == SceneViewportWidget::PickMode::Element) {
                             addPickedElements(elementIds);
                         }
                     });
}

void StructuralOptimizationWindow::Impl::buildMonitorDialog() {
    monitorDialog = new QDialog(q);
    monitorDialog->setWindowTitle(QCoreApplication::translate("CGCS", "迭代过程"));
    monitorDialog->setWindowFlag(Qt::WindowMinMaxButtonsHint, true);
    monitorDialog->setModal(false);
    auto* layout = new QVBoxLayout(monitorDialog);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8));
    layout->setSpacing(gt::ui::dp(6));
    monitor = new StructuralOptimizationMonitorPanel(monitorDialog);
    layout->addWidget(monitor, 1);
    auto* buttons = new QHBoxLayout();
    buttons->addStretch(1);
    monitorStopButton = new QPushButton(QCoreApplication::translate("CGCS", "停止"), monitorDialog);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), monitorDialog);
    buttons->addWidget(monitorStopButton);
    buttons->addWidget(closeButton);
    layout->addLayout(buttons);
    monitorDialog->resize(gt::ui::dps(860, 560));
    QObject::connect(monitorStopButton, &QPushButton::clicked, q, [this]() { requestStop(); });
    QObject::connect(closeButton, &QPushButton::clicked, monitorDialog, &QDialog::hide);
}

void StructuralOptimizationWindow::Impl::loadBaseline() {
    baselineLabel->setText(QCoreApplication::translate("CGCS", "基准：%1").arg(baselineName));
    baselineLabel->setToolTip(baselineName);
    lineElementIds.clear();
    type1ElementIds.clear();
    std::vector<StructuralOptimizationSettingsPanel::LineElementOption> lineOptions;
    for (const gt::model::Element& element : baseline.elements()) {
        if (!gt::model::isLineElement(element)) {
            continue;
        }
        lineElementIds.push_back(element.id);
        double prestress = 0.0;
        const bool type1 = element.analysisType == 1 && element.stiffness > 0.0;
        if (type1) {
            const double strain = gt::model::initialStrainFromRestLength(baseline.sequenceLengthPrecise(element.subnodeIds),
                                                                         element.restLength);
            prestress = std::isfinite(strain) ? element.stiffness * strain : 0.0;
            type1ElementIds.push_back(element.id);
        }
        lineOptions.push_back({element.id, element.name, element.role, type1, prestress, element.stiffness});
    }
    lineElementSet = QSet<int>(lineElementIds.begin(), lineElementIds.end());
    type1ElementSet = QSet<int>(type1ElementIds.begin(), type1ElementIds.end());

    QHash<int, int> loadCounts;
    const auto addLoadReference = [&loadCounts](int groupId) {
        if (groupId > 0) {
            loadCounts.insert(groupId, loadCounts.value(groupId, 0) + 1);
        }
    };
    for (const auto& load : baseline.loads()) {
        addLoadReference(load.groupId);
    }
    for (const auto& load : baseline.lineLoads()) {
        addLoadReference(load.groupId);
    }
    for (const auto& load : baseline.surfaceLoads()) {
        addLoadReference(load.groupId);
    }
    for (const auto& load : baseline.temperatureLoads()) {
        addLoadReference(load.groupId);
    }
    for (const auto& load : baseline.inflationLoads()) {
        addLoadReference(load.groupId);
    }
    std::vector<StructuralOptimizationSettingsPanel::LoadGroupOption> groups;
    for (const gt::model::LoadGroup& group : baseline.loadGroups()) {
        groups.push_back({group.id, group.name, loadCounts.value(group.id, 0)});
    }

    gt::math::Vector3 extentMin = gt::math::Vector3::Constant(std::numeric_limits<double>::infinity());
    gt::math::Vector3 extentMax = -extentMin;
    for (const gt::model::GeneralizedNode& node : baseline.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            extentMin = extentMin.cwiseMin(subnode.preciseLocalCoord);
            extentMax = extentMax.cwiseMax(subnode.preciseLocalCoord);
        }
    }
    settings->setLoadGroupOptions(groups);
    settings->setLineElementOptions(lineOptions);
    settings->setModelSize(extentMin.allFinite() && extentMax.allFinite() ? (extentMax - extentMin).maxCoeff() : 0.0);
}

void StructuralOptimizationWindow::Impl::restore(const QJsonObject& saved) {
    gt::optimization::StructuralOptimizationState stored;
    QString error;
    if (!saved.isEmpty() && !StructuralOptimizationStorage::decode(saved, stored, &error)) {
        QTimer::singleShot(0, q, [this, error]() {
            inform(QCoreApplication::translate("CGCS", "工程里保存的优化存档无法读取（%1），已按当前模型重新建立。").arg(error));
        });
    }
    if (stored.hasBaseline) {
        baseline = std::move(stored.baseline);
        baselineName = stored.baselineName;
    }
    loadBaseline();
    if (!stored.settings.isEmpty()) {
        settings->setOptions(StructuralOptimizationStorage::optionsFromJson(stored.settings));
    }
    if (stored.hasResult) {
        hasResult = true;
        result = std::move(stored.result);
        resultOptions = StructuralOptimizationStorage::optionsFromJson(stored.resultSettings);
        applied = stored.applied;
        std::vector<double> values;
        for (const Service::VariableValue& variable : result.variables) {
            values.push_back(variable.value);
        }
        hasOptimizedModel = result.ok && Service::designModel(baseline, resultOptions, values, &optimizedModel, &error);
        monitor->showIterations(result.iterations);
        refreshResultView();
    }
    showStructure();
    // The before/after solves are not saved; they run again once the window is shown.
    setViewMode(hasOptimizedModel);
    updateButtons();
}

QJsonObject StructuralOptimizationWindow::Impl::state() const {
    gt::optimization::StructuralOptimizationState saved;
    saved.hasBaseline = true;
    saved.baseline = baseline;
    saved.baselineName = baselineName;
    saved.settings = StructuralOptimizationStorage::optionsToJson(settings->options());
    saved.hasResult = hasResult;
    saved.result = result;
    saved.resultSettings = hasResult ? StructuralOptimizationStorage::optionsToJson(resultOptions) : QJsonObject();
    saved.applied = applied;
    return StructuralOptimizationStorage::encode(saved);
}

void StructuralOptimizationWindow::Impl::showStructure() {
    viewport->setGuiModel(&baseline);
    viewport->setReferenceModel(nullptr);
    refreshPreview();
}

void StructuralOptimizationWindow::Impl::setViewMode(bool compare) {
    compare = compare && hasResult && hasOptimizedModel;
    if (compare) {
        endPick();
    }
    viewStack->setCurrentIndex(compare ? 1 : 0);
    structureModeButton->setChecked(!compare);
    compareModeButton->setChecked(compare);
    caseCombo->setVisible(compare);
    resultKindCombo->setVisible(compare);
    if (compare) {
        refreshCompare();
    }
    fitView();
}

void StructuralOptimizationWindow::Impl::watchView(SceneViewportWidget* view) {
    // The window's views show the structure and its response, not the load arrows.
    auto options = view->displayOptions();
    options.showLoads = false;
    options.showSelfWeightLoads = false;
    view->setDisplayOptions(options);
    view->installEventFilter(new ViewWatcher(
        view,
        [this]() {
            // The result strip and window resizes change the view's size, sometimes over several layout passes.
            if (keepFitted && !fitQueued) {
                fitQueued = true;
                QTimer::singleShot(0, q, [this]() {
                    fitQueued = false;
                    if (keepFitted) {
                        activeView()->fitView();
                    }
                });
            }
        },
        [this]() {
            // Clicks while picking leave the camera alone.
            if (pick == Pick::None) {
                keepFitted = false;
            }
        }));
}

void StructuralOptimizationWindow::Impl::clearCompare() {
    ++compareGeneration;
    hasCompare = false;
    compareComputing = false;
    for (SceneViewportWidget* view : compareViews) {
        view->setGuiModel(nullptr);
        view->setReferenceModel(nullptr);
        view->setProjectionAnchorModel(nullptr);
    }
    compareStates = {};
    caseCombo->clear();
}

void StructuralOptimizationWindow::Impl::setCompareStates(CompareStates states) {
    clearCompare();
    if (!states.ok) {
        refreshCompare();
        return;
    }
    compareStates[0] = std::move(states.before);
    compareStates[1] = std::move(states.after);
    hasCompare = true;
    const QSignalBlocker blocker(caseCombo);
    const QSignalBlocker kindBlocker(resultKindCombo);
    caseCombo->addItem(QCoreApplication::translate("CGCS", "无荷载平衡"));
    for (const Service::StateCase& stateCase : compareStates[0].cases) {
        caseCombo->addItem(stateCase.name);
    }
    // Start on what the run optimized: the first load case's deformation, or the no-load forces for uniformity alone.
    const auto used = [](const Service::ObjectiveConfig& config) { return config.weight > 0.0 || config.hasLimit; };
    const bool displacement = used(resultOptions.displacementNorm) || used(resultOptions.maxDisplacement);
    caseCombo->setCurrentIndex(displacement && caseCombo->count() > 1 ? 1 : 0);
    resultKindCombo->setCurrentIndex(resultKindCombo->findData(displacement ? kTotalDisplacement : kAxialForce));
    refreshCompare();
}

void StructuralOptimizationWindow::Impl::solveCompareInBackground() {
    if (!hasResult || !result.ok || hasCompare || compareComputing) {
        return;
    }
    Options options = resultOptions;
    if (solverSettings) {
        solverSettings(&options.formFindingOptions, &options.initialSolutionGuess);
    }
    options.staticOptions = options.formFindingOptions;
    options.staticOptions.considerLoads = true;
    compareComputing = true;
    const int generation = compareGeneration;
    QPointer<StructuralOptimizationWindow> window(q);
    std::thread([window, generation, model = baseline, options, runResult = result, flag = abandon]() {
        auto states = std::make_shared<CompareStates>(solveCompareStates(model, options, runResult, flag));
        QMetaObject::invokeMethod(
            qApp,
            [window, generation, states]() {
                if (window != nullptr && window->d->compareGeneration == generation) {
                    window->d->setCompareStates(std::move(*states));
                }
            },
            Qt::QueuedConnection);
    }).detach();
}

void StructuralOptimizationWindow::Impl::refreshCompare() {
    const int kind = resultKindCombo->currentData().toInt();
    const bool displacement = kind != kAxialForce;
    const bool component = kind >= 0 && kind < 3;
    // Item 0 is the no-load equilibrium (-1), then the load cases.
    const int caseIndex = std::max(-1, caseCombo->currentIndex() - 1);
    if (!hasCompare || caseIndex >= static_cast<int>(compareStates[0].cases.size())
        || caseIndex >= static_cast<int>(compareStates[1].cases.size())) {
        // Until the solves are back, the two designs are shown without results.
        const std::array<const GuiModel*, 2> designs = {&baseline, hasOptimizedModel ? &optimizedModel : &baseline};
        for (int side = 0; side < 2; ++side) {
            SceneViewportWidget* view = compareViews[static_cast<std::size_t>(side)];
            view->setProjectionAnchorModel(&baseline);
            view->setGuiModel(designs[static_cast<std::size_t>(side)]);
            view->setReferenceModel(nullptr);
            view->setNodalScalarStyle({});
            view->setElementScalarStyle({});
            compareTitles[static_cast<std::size_t>(side)]->setText(side == 0 ? QCoreApplication::translate("CGCS", "优化前")
                                                                             : QCoreApplication::translate("CGCS", "优化后"));
        }
        return;
    }
    std::array<std::unordered_map<int, double>, 2> values;
    std::array<const GuiModel*, 2> shown{};
    for (int side = 0; side < 2; ++side) {
        const Service::StateSolution& state = compareStates[static_cast<std::size_t>(side)];
        const GuiModel& model = caseIndex < 0 ? state.equilibriumModel
                                              : state.cases[static_cast<std::size_t>(caseIndex)].resultModel;
        const gt::analysis::FormFindingResult& solve =
            caseIndex < 0 ? state.formResult : state.cases[static_cast<std::size_t>(caseIndex)].result;
        shown[static_cast<std::size_t>(side)] = &model;
        values[static_cast<std::size_t>(side)] =
            displacement ? displacementsFrom(model, state.designModel, kind) : axialForces(solve);
    }
    for (int side = 0; side < 2; ++side) {
        SceneViewportWidget* view = compareViews[static_cast<std::size_t>(side)];
        const Service::StateSolution& state = compareStates[static_cast<std::size_t>(side)];
        // Each half is coloured over its own range.
        const auto range = valueRange(values[static_cast<std::size_t>(side)]);
        const double scale = std::max(std::abs(range.first), std::abs(range.second));
        // Both halves are projected from the starting design, so one camera frames both alike.
        view->setProjectionAnchorModel(nullptr);
        view->setProjectionAnchorModel(&compareStates[0].designModel);
        view->setGuiModel(shown[static_cast<std::size_t>(side)]);
        view->setReferenceModel(&state.designModel);
        auto options = view->displayOptions();
        options.showReference = true;
        view->setDisplayOptions(options);
        const QString sideName = side == 0 ? QStringLiteral("优化前") : QStringLiteral("优化后");
        if (displacement) {
            // Components are signed and coloured symmetrically about zero, as in the main window.
            SceneViewportWidget::NodalScalarStyle style;
            style.enabled = !values[static_cast<std::size_t>(side)].empty();
            style.signedValues = component;
            style.maxValue = scale;
            style.displayMinValue = range.first;
            style.displayMaxValue = range.second;
            style.valuesBySubnodeId = std::move(values[static_cast<std::size_t>(side)]);
            style.label = component ? resultKindCombo->currentText() : QStringLiteral("位移");
            view->setElementScalarStyle({});
            view->setNodalScalarStyle(style);
            compareTitles[static_cast<std::size_t>(side)]->setText(
                component ? QStringLiteral("%1　%2 %3 ~ %4 m")
                                .arg(sideName, resultKindCombo->currentText(), number(range.first, 4),
                                     number(range.second, 4))
                          : QCoreApplication::translate("CGCS", "%1　最大位移 %2 m").arg(sideName, number(range.second)));
        } else {
            SceneViewportWidget::ElementScalarStyle style;
            style.enabled = !values[static_cast<std::size_t>(side)].empty();
            style.maxAbsValue = scale;
            style.displayMinValue = range.first;
            style.displayMaxValue = range.second;
            style.valuesByElementId = std::move(values[static_cast<std::size_t>(side)]);
            style.label = QStringLiteral("轴力");
            view->setNodalScalarStyle({});
            view->setElementScalarStyle(style);
            compareTitles[static_cast<std::size_t>(side)]->setText(QCoreApplication::translate("CGCS", "%1　轴力 %2 ~ %3 kN")
                                                                       .arg(sideName)
                                                                       .arg(number(range.first / 1000.0, 4))
                                                                       .arg(number(range.second / 1000.0, 4)));
        }
    }
}

void StructuralOptimizationWindow::Impl::refreshPreview() {
    const QVector<int> elementIds = settings->previewLineElementIds();
    const QVector<int> subnodeIds = settings->previewSubnodeIds();
    const QVector<int> bodyIds = settings->previewBodyIds();
    // The optimization's nodes and members stand out in their own colours (not the selection's yellow)
    // and the rest turns to thin gray lines and dark dots; while picking everything keeps its own look
    // so any member can be found, and the picked ones show as the selection.
    if (pick == Pick::None && !(elementIds.isEmpty() && subnodeIds.isEmpty() && bodyIds.isEmpty())) {
        // A moved rigid body shows every subnode in the node colour.
        QVector<int> focusSubnodeIds = subnodeIds;
        for (int bodyId : bodyIds) {
            if (const gt::model::GeneralizedNode* body = baseline.findGeneralizedNode(bodyId)) {
                for (const gt::model::Subnode& subnode : body->subnodes) {
                    focusSubnodeIds.push_back(subnode.id);
                }
            }
        }
        viewport->flashHighlightedElementIds({});
        viewport->flashHighlightedOwnerIds({});
        viewport->setDisplaySelection({}, {});
        viewport->setSpotlightFocus(elementIds, {}, focusSubnodeIds, kFocusColor, kFocusNodeColor);
    } else {
        viewport->setAiSpotlight(false);
        viewport->setDisplaySelection(bodyIds, elementIds, subnodeIds, {});
    }
}

void StructuralOptimizationWindow::Impl::beginPick(Pick kind) {
    if (running) {
        settings->setPickTarget(PickTarget::None);
        return;
    }
    if (comparing()) {
        setViewMode(false);
    }
    endPick();
    // Starting a pick may first end another mode and emit pickModeEnded, so the kind is set afterwards.
    if (kind == Pick::Nodes) {
        viewport->beginSubnodePick();
        // A click on a rigid body's surface picks the body.
        viewport->setSubnodePickOwnerFallback(true);
    } else {
        viewport->beginElementPick();
        viewport->setElementPickFilter(kind == Pick::GroupElements ? type1ElementIds : lineElementIds);
    }
    pick = kind;
    settings->setPickTarget(kind == Pick::Nodes           ? PickTarget::VariableNodes
                            : kind == Pick::GroupElements ? PickTarget::GroupElements
                                                          : PickTarget::UniformityElements);
    refreshPreview();
}

void StructuralOptimizationWindow::Impl::endPick() {
    settings->setPickTarget(PickTarget::None);
    if (pick == Pick::None) {
        return;
    }
    pick = Pick::None;
    if (viewport->pickMode() == SceneViewportWidget::PickMode::Subnode
        || viewport->pickMode() == SceneViewportWidget::PickMode::Element) {
        viewport->endPickMode();
    }
    viewport->clearElementPickFilter();
    refreshPreview();
}

// Support nodes may move too: their supports go along. A subnode of a rigid
// body picks the whole body, which moves only as a rigid translation.
void StructuralOptimizationWindow::Impl::addPickedNodes(const QVector<int>& subnodeIds) {
    QVector<int> ownerIds;
    for (int subnodeId : subnodeIds) {
        if (baseline.findSubnode(subnodeId) != nullptr) {
            ownerIds.push_back(baseline.ownerNodeIdForSubnode(subnodeId));
        }
    }
    addPickedOwners(ownerIds);
}

// A single node joins with its subnode, a rigid body as a whole.
void StructuralOptimizationWindow::Impl::addPickedOwners(const QVector<int>& ownerIds) {
    QVector<int> singles;
    QVector<int> bodies;
    QVector<int> owners;
    for (int ownerId : ownerIds) {
        const gt::model::GeneralizedNode* node = baseline.findGeneralizedNode(ownerId);
        if (node == nullptr || node->subnodes.empty() || owners.contains(ownerId)) {
            continue;
        }
        owners.push_back(ownerId);
        if (isSingleNode(*node)) {
            singles.push_back(node->subnodes.front().id);
        } else {
            bodies.push_back(ownerId);
        }
    }
    if (owners.isEmpty()) {
        return;
    }
    settings->addPickedSubnodesToActiveVariable(singles, bodies);
    refreshPreview();
    viewport->flashHighlightedOwnerIds(owners);
}

void StructuralOptimizationWindow::Impl::addPickedElements(const QVector<int>& elementIds) {
    const bool group = pick == Pick::GroupElements;
    const QSet<int>& allowed = group ? type1ElementSet : lineElementSet;
    QVector<int> accepted;
    for (int elementId : elementIds) {
        if (allowed.contains(elementId)) {
            accepted.push_back(elementId);
        }
    }
    if (accepted.isEmpty()) {
        return;
    }
    if (group) {
        settings->addPickedElementsToActiveGroup(accepted);
    } else {
        settings->addPickedUniformityElements(accepted);
    }
    refreshPreview();
    viewport->flashHighlightedElementIds(accepted);
}

void StructuralOptimizationWindow::Impl::startRun() {
    if (running) {
        return;
    }
    if (runBlocker) {
        const QString reason = runBlocker();
        if (!reason.isEmpty()) {
            inform(reason);
            return;
        }
    }
    endPick();
    Options options = settings->options();
    if (options.shapeVariables.empty() && options.prestressGroups.empty()) {
        inform(QStringLiteral("请先拾取形状变量的节点或预应力分组的单元。"));
        return;
    }
    const auto active = [](const Service::ObjectiveConfig& config) { return config.weight > 0.0 || config.hasLimit; };
    const bool displacement = active(options.displacementNorm) || active(options.maxDisplacement);
    if (!displacement && !active(options.forceUniformity) && !options.keepCableTension) {
        inform(QStringLiteral("请至少选择一个优化目标或限值。"));
        return;
    }
    if ((displacement || options.keepCableTension) && options.loadCases.empty()) {
        Service::LoadCase loadCase;
        loadCase.name = QStringLiteral("全部荷载");
        for (const gt::model::LoadGroup& group : baseline.loadGroups()) {
            loadCase.loadFactors.push_back({group.id, 1.0});
        }
        if (loadCase.loadFactors.empty()) {
            inform(QStringLiteral("整体变形、最大位移和索单元保持受拉需要至少一个荷载工况。"));
            return;
        }
        options.loadCases.push_back(std::move(loadCase));
    }
    if (solverSettings) {
        solverSettings(&options.formFindingOptions, &options.initialSolutionGuess);
    }
    options.staticOptions = options.formFindingOptions;
    options.staticOptions.considerLoads = true;
    launch(std::move(options));
}

void StructuralOptimizationWindow::Impl::launch(Options options) {
    running = true;
    cancel = std::make_shared<std::atomic_bool>(false);
    monitor->resetMonitor();
    showMonitor();
    updateButtons();
    emit q->runningChanged(true);

    QPointer<StructuralOptimizationWindow> window(q);
    auto lastEmitMs = std::make_shared<std::atomic_llong>(0);
    options.monitorCallback = [window, lastEmitMs](const Service::MonitorSnapshot& snapshot) {
        const bool urgent = snapshot.phase != QStringLiteral("solve_iteration");
        const long long now = std::chrono::duration_cast<std::chrono::milliseconds>(
                                  std::chrono::steady_clock::now().time_since_epoch())
                                  .count();
        if (!urgent && now - lastEmitMs->load() < 80) {
            return;
        }
        lastEmitMs->store(now);
        QMetaObject::invokeMethod(
            qApp,
            [window, snapshot]() {
                if (window != nullptr) {
                    window->d->monitor->applySnapshot(snapshot);
                }
            },
            Qt::QueuedConnection);
    };
    const std::shared_ptr<std::atomic_bool> stopFlag = cancel;
    options.stopRequestedCallback = [stopFlag]() { return stopFlag->load(); };
    std::thread([window, model = baseline, options, flag = abandon]() {
        struct Payload {
            Service::Result result;
            GuiModel optimized;
            CompareStates states;
        };
        auto payload = std::make_shared<Payload>();
        try {
            payload->result = Service::run(model, options, &payload->optimized);
            // The starting design and the optimum, solved again for the before/after views.
            if (payload->result.ok) {
                payload->states = solveCompareStates(model, options, payload->result, flag);
            }
        } catch (const std::exception& error) {
            payload->result.ok = false;
            payload->result.message = QString::fromUtf8(error.what());
        }
        QMetaObject::invokeMethod(
            qApp,
            [window, payload, options]() {
                if (window != nullptr) {
                    window->d->finishRun(payload->result, payload->optimized, options, std::move(payload->states));
                }
            },
            Qt::QueuedConnection);
    }).detach();
}

void StructuralOptimizationWindow::Impl::requestStop() {
    if (cancel != nullptr) {
        cancel->store(true);
    }
    stopButton->setEnabled(false);
    monitorStopButton->setEnabled(false);
}

void StructuralOptimizationWindow::Impl::showMonitor() {
    monitorDialog->show();
    monitorDialog->raise();
    monitorDialog->activateWindow();
}

void StructuralOptimizationWindow::Impl::finishRun(const Service::Result& runResult,
                                                    const GuiModel& optimized,
                                                    const Options& options,
                                                    CompareStates states) {
    running = false;
    const bool reportFailure = !external;
    external = false;
    const bool stopped = runResult.stopped || (cancel != nullptr && cancel->load());
    if (runResult.ok) {
        hasResult = true;
        result = runResult;
        resultOptions = options;
        resultOptions.monitorCallback = nullptr;
        resultOptions.stopRequestedCallback = nullptr;
        optimizedModel = optimized;
        hasOptimizedModel = true;
        applied = false;
        refreshResultView();
        setCompareStates(std::move(states));
        setViewMode(true);
    }
    updateButtons();
    publish();
    emit q->runningChanged(false);
    emit q->runFinished(runResult, stopped);
    if (closing) {
        q->close();
    } else if (!runResult.ok && reportFailure) {
        QMessageBox::warning(q, QCoreApplication::translate("CGCS", "工程结构优化"), QCoreApplication::translate("CGCS", "优化未完成：%1").arg(runResult.message));
    }
}

void StructuralOptimizationWindow::Impl::refreshResultView() {
    resultTable->setRowCount(0);
    if (!hasResult) {
        objectiveSummary->clear();
        resultPanel->hide();
        return;
    }
    resultPanel->show();
    const Service::ObjectiveValues start =
        result.iterations.empty() ? Service::ObjectiveValues{} : result.iterations.front().objectives;
    const Service::ObjectiveValues& best = result.objectives;
    // Only the objectives the run used were evaluated.
    const auto used = [](const Service::ObjectiveConfig& config) { return config.weight > 0.0 || config.hasLimit; };
    QStringList parts;
    if (used(resultOptions.displacementNorm)) {
        parts << QCoreApplication::translate("CGCS", "整体变形 %1 → %2 m").arg(number(start.displacementNorm), number(best.displacementNorm));
    }
    if (used(resultOptions.maxDisplacement)) {
        parts << QCoreApplication::translate("CGCS", "最大位移 %1 → %2 m").arg(number(start.maxDisplacement), number(best.maxDisplacement));
    }
    if (used(resultOptions.forceUniformity)) {
        parts << QCoreApplication::translate("CGCS", "索力均匀性 %1 → %2 %")
                     .arg(number(100.0 * start.forceUniformity), number(100.0 * best.forceUniformity));
    }
    parts << QCoreApplication::translate("CGCS", "迭代 %1 轮").arg(result.iterationCount);
    if (result.stopped) {
        parts << QStringLiteral("已停止");
    }
    if (!result.feasible) {
        parts << QStringLiteral("超出限值");
    }
    if (applied) {
        parts << QStringLiteral("已应用到模型");
    }
    objectiveSummary->setText(parts.join(QStringLiteral("，")));
    objectiveSummary->setToolTip(objectiveSummary->text());
    resultTable->setRowCount(static_cast<int>(result.variables.size()));
    for (int row = 0; row < static_cast<int>(result.variables.size()); ++row) {
        const Service::VariableValue& variable = result.variables[static_cast<std::size_t>(row)];
        QString state;
        if (variable.activeBound == QStringLiteral("lower")) {
            state = QStringLiteral("停在下限");
        } else if (variable.activeBound == QStringLiteral("upper")) {
            state = QStringLiteral("停在上限");
        }
        const QStringList cells = {variable.name,
                                   variable.prestress ? QStringLiteral("kN") : QStringLiteral("m"),
                                   number(displayValue(variable, variable.start)),
                                   number(displayValue(variable, variable.value)),
                                   number(displayValue(variable, variable.lowerBound)),
                                   number(displayValue(variable, variable.upperBound)),
                                   state};
        for (int column = 0; column < cells.size(); ++column) {
            auto* item = new QTableWidgetItem(cells[column]);
            item->setTextAlignment(column == 0 || column == 6 ? Qt::AlignLeft | Qt::AlignVCenter : Qt::AlignCenter);
            resultTable->setItem(row, column, item);
        }
        if (!state.isEmpty()) {
            // dScore per unit of the variable: what relaxing the bound would still gain.
            resultTable->item(row, 6)->setToolTip(
                QCoreApplication::translate("CGCS", "目标对该变量的梯度 %1 /%2")
                    .arg(number(variable.prestress ? variable.boundGradient * 1000.0 : variable.boundGradient))
                    .arg(variable.prestress ? QStringLiteral("kN") : QStringLiteral("m")));
        }
    }
    // Up to six rows without scrolling.
    const int rows = std::clamp(resultTable->rowCount(), 1, 6);
    resultTable->setFixedHeight(resultTable->horizontalHeader()->sizeHint().height()
                                + rows * resultTable->verticalHeader()->defaultSectionSize() + 2 * resultTable->frameWidth());
}

bool StructuralOptimizationWindow::Impl::applyResult(QString* message) {
    if (!hasResult || !hasOptimizedModel || running || !applyHandler) {
        *message = QStringLiteral("没有可应用的优化结果。");
        return false;
    }
    const bool ok = applyHandler(baseline, optimizedModel, resultOptions, message);
    if (ok) {
        applied = true;
        refreshResultView();
        publish();
    }
    updateButtons();
    return ok;
}

// A new baseline with `options` as its settings; the result and the comparison go.
void StructuralOptimizationWindow::Impl::resetBaseline(GuiModel model, QString name, const Options& options) {
    endPick();
    baseline = std::move(model);
    baselineName = std::move(name);
    loadBaseline();
    settings->setOptions(options);
    hasResult = false;
    result = {};
    hasOptimizedModel = false;
    optimizedModel = GuiModel();
    applied = false;
    monitor->resetMonitor();
    clearCompare();
    refreshResultView();
    showStructure();
    setViewMode(false);
}

void StructuralOptimizationWindow::Impl::rebuildBaseline() {
    if (running || !baselineProvider) {
        return;
    }
    GuiModel model;
    QString name;
    if (!baselineProvider(&model, &name)) {
        inform(QStringLiteral("当前没有可用的模型。"));
        return;
    }
    if (hasResult
        && QMessageBox::question(q,
                                 QCoreApplication::translate("CGCS", "工程结构优化"),
                                 QCoreApplication::translate("CGCS", "以当前模型重建基准会清除现有优化结果。是否继续？"),
                                 QMessageBox::Yes | QMessageBox::No,
                                 QMessageBox::No)
               != QMessageBox::Yes) {
        return;
    }
    endPick();
    resetBaseline(std::move(model), name, settings->options());
    updateButtons();
    publish();
}

void StructuralOptimizationWindow::Impl::updateButtons() {
    runButton->setEnabled(!running);
    stopButton->setEnabled(running);
    monitorStopButton->setEnabled(running);
    applyButton->setEnabled(!running && hasResult && hasOptimizedModel && result.ok && !applied);
    applyButton->setText(applied ? QCoreApplication::translate("CGCS", "已应用") : QCoreApplication::translate("CGCS", "应用到模型"));
    settings->setEnabled(!running);
    rebuildButton->setEnabled(!running);
    compareModeButton->setEnabled(hasResult && hasOptimizedModel);
}

StructuralOptimizationWindow::StructuralOptimizationWindow(const GuiModel& baseline,
                                                           QString baselineName,
                                                           QJsonObject savedState,
                                                           QWidget* parent)
    : QDialog(parent),
      d(std::make_unique<Impl>(this)) {
    setWindowTitle(QCoreApplication::translate("CGCS", "工程结构优化"));
    setWindowFlag(Qt::WindowMinMaxButtonsHint, true);
    d->baseline = baseline;
    d->baselineName = std::move(baselineName);
    d->build();
    d->restore(savedState);

    const QScreen* screen = parent != nullptr && parent->screen() != nullptr ? parent->screen() : QApplication::primaryScreen();
    const QSize available = screen != nullptr ? screen->availableGeometry().size() : gt::ui::dps(1440, 900);
    resize(std::min(gt::ui::dp(1440), available.width() - gt::ui::dp(60)),
           std::min(gt::ui::dp(900), available.height() - gt::ui::dp(60)));
}

StructuralOptimizationWindow::~StructuralOptimizationWindow() {
    if (d->cancel != nullptr) {
        d->cancel->store(true);
    }
    d->abandon->store(true);
}

QJsonObject StructuralOptimizationWindow::state() const {
    return d->state();
}

bool StructuralOptimizationWindow::isRunning() const {
    return d->running;
}

void StructuralOptimizationWindow::setDisplayAppearance(const SceneViewportWidget& source) {
    for (SceneViewportWidget* view : {d->viewport, d->compareViews[0], d->compareViews[1]}) {
        view->setDisplayStyle(source.displayStyle());
        auto options = view->displayOptions();
        options.showActualSections = source.displayOptions().showActualSections;
        options.showSolidEdges = source.displayOptions().showSolidEdges;
        view->setDisplayOptions(options);
    }
}

void StructuralOptimizationWindow::setRunBlocker(std::function<QString()> blocker) {
    d->runBlocker = std::move(blocker);
}

void StructuralOptimizationWindow::setBaselineProvider(std::function<bool(GuiModel*, QString*)> provider) {
    d->baselineProvider = std::move(provider);
}

void StructuralOptimizationWindow::setSolverSettingsProvider(SolverSettingsProvider provider) {
    d->solverSettings = std::move(provider);
}

void StructuralOptimizationWindow::setApplyHandler(ApplyHandler handler) {
    d->applyHandler = std::move(handler);
}

bool StructuralOptimizationWindow::startRun(const GuiModel& baseline,
                                            const QString& baselineName,
                                            const Options& options,
                                            QString* error) {
    if (d->running) {
        *error = QStringLiteral("工程结构优化正在计算，请等待其结束。");
        return false;
    }
    if (d->runBlocker) {
        *error = d->runBlocker();
        if (!error->isEmpty()) {
            return false;
        }
    }
    d->resetBaseline(baseline, baselineName, options);
    d->updateButtons();
    d->publish();
    d->external = true;
    d->launch(options);
    return true;
}

bool StructuralOptimizationWindow::applyResult(QString* message) {
    return d->applyResult(message);
}

void StructuralOptimizationWindow::closeEvent(QCloseEvent* event) {
    if (d->running) {
        // Closes itself once the worker has stopped; the before/after solves are skipped.
        d->closing = true;
        d->abandon->store(true);
        d->requestStop();
        event->ignore();
        return;
    }
    d->endPick();
    d->monitorDialog->hide();
    d->publish();
    event->accept();
}

void StructuralOptimizationWindow::showEvent(QShowEvent* event) {
    QDialog::showEvent(event);
    if (!d->sizedAfterShow) {
        d->sizedAfterShow = true;
        // Splitter sizes and the first fit wait until the layout and OpenGL dimensions settle.
        QTimer::singleShot(0, this, [this]() {
            const int width = d->mainSplit->width();
            const int settingsWidth = gt::ui::dp(320);
            if (width > settingsWidth) {
                d->mainSplit->setSizes({settingsWidth, width - settingsWidth});
            }
            d->fitView();
            // A saved result: solve its starting design and optimum for the comparison.
            d->solveCompareInBackground();
        });
    }
}

void StructuralOptimizationWindow::reject() {
    close();
}
