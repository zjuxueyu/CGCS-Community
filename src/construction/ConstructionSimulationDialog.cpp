#include <QCoreApplication>
#include "construction/ConstructionSimulationDialog.h"

#include "construction/ConstructionPlanEditor.h"
#include "construction/ConstructionSimulationService.h"
#include "construction/ConstructionSimulationStorage.h"
#include "construction/ConstructionMemberCurveDialog.h"
#include "construction/ConstructionLoadsDialog.h"
#include "construction/ConstructionStageLoads.h"
#include "SceneViewportWidget.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"
#include "ui/CgcsIcon.h"

#include <QApplication>
#include <QAction>
#include <QActionGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QGridLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QSet>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QMap>
#include <QMessageBox>
#include <QPalette>
#include <QProgressBar>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QShowEvent>
#include <QSlider>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardItemModel>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimer>
#include <QUuid>
#include <QVBoxLayout>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <set>
#include <thread>

namespace {
using gt::model::GuiModel;
using namespace gt::construction;
QString number(double value) { return QString::number(value, 'g', 9); }
QTableWidgetItem* cell(const QString& text) {
    auto* item = new QTableWidgetItem(text);
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    return item;
}
QTableWidget* table(const QStringList& columns, QWidget* parent) {
    auto* view = new QTableWidget(0, columns.size(), parent);
    view->setHorizontalHeaderLabels(columns);
    view->verticalHeader()->hide();
    view->setAlternatingRowColors(true);
    view->setSelectionBehavior(QAbstractItemView::SelectRows);
    view->setSelectionMode(QAbstractItemView::ExtendedSelection);
    view->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    view->horizontalHeader()->setStretchLastSection(true);
    // Style this APP's native headers directly: the application-wide dialog
    // descendant selector does not consistently paint their Windows background.
    view->horizontalHeader()->setStyleSheet(QStringLiteral(
        "QHeaderView { background: #232a32; color: #8a97a4; }"
        "QHeaderView::section { background: #232a32; color: #8a97a4; border: none;"
        " border-right: 1px solid #2c333b; border-bottom: 1px solid #2c333b; padding: %1px %2px; }")
        .arg(gt::ui::dp(4)).arg(gt::ui::dp(7)));
    view->setMinimumHeight(gt::ui::dp(100));
    return view;
}
QDoubleSpinBox* realSpin(double value, QWidget* parent, double minimum = -1e9) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setDecimals(9);
    spin->setRange(minimum, 1e9);
    spin->setValue(value);
    spin->setSingleStep(0.001);
    spin->setKeyboardTracking(false);
    return spin;
}
QJsonObject defaultStage(int count) {
    return {{QStringLiteral("id"), QUuid::createUuid().toString(QUuid::WithoutBraces)},
            {QStringLiteral("name"), QCoreApplication::translate("CGCS", "阶段 %1").arg(count)},
            {QStringLiteral("substeps"), 10},
            {QStringLiteral("activation"), QJsonArray()},
            {QStringLiteral("lineChanges"), QJsonArray()},
            {QStringLiteral("supportChanges"), QJsonArray()}};
}
QString stageListText(int index, const QJsonObject& stage) {
    QString text = QStringLiteral("%1  %2").arg(index + 2).arg(stage.value(QStringLiteral("name")).toString());
    if (!stage.value(QStringLiteral("lineChanges")).toArray().isEmpty()
        || !stage.value(QStringLiteral("supportChanges")).toArray().isEmpty())
        text += QCoreApplication::translate("CGCS", "\n    张拉 / 提升 · %1 子步").arg(ConstructionSimulationService::stageSubstepCount(stage));
    return text;
}
QJsonObject defaults(const GuiModel& baseline) {
    return ConstructionPlanEditor::defaultSettings(baseline);
}
struct Choice { QString key; QString label; };
struct GroupChoice { QString label; QStringList members; };
struct MemberOperationEdit {
    bool active = true;
    bool accepted = false;
    QJsonArray operations;
    QSet<QString> selected;
};
class MemberChooserDialog final : public QDialog {
public:
    MemberChooserDialog(QWidget* parent, bool graphical) : QDialog(parent) {
        // Establish this window before constructing OpenGL children. Otherwise
        // Qt can recreate the already modal parent, prematurely ending its
        // exec() and leaving a stale modal window on Windows. Use create()
        // rather than winId(), which also makes the parent's other widgets native.
        if (graphical) create();
    }
};
QVector<QString> chooseItems(QWidget* parent, const QString& title, const QVector<Choice>& options,
                             const QVector<GroupChoice>& groups = {}, const GuiModel* pickModel = nullptr,
                             bool numericElementKeys = false,
                             const SceneViewportWidget::GroupPreviewStyle& pickStyle = {},
                             const SceneViewportWidget* appearance = nullptr,
                             MemberOperationEdit* operationEdit = nullptr) {
    // The preview outlives the dialog and its OpenGL widget. All selection is
    // local until this chooser and the surrounding settings dialog are accepted.
    GuiModel pickScene;
    if (pickModel) pickScene = *pickModel;
    MemberChooserDialog dialog(parent, pickModel != nullptr);
    dialog.setObjectName(QStringLiteral("constructionMemberChooser"));
    dialog.setWindowTitle(title);
    dialog.resize(gt::ui::dp(pickModel ? 1080 : 560), gt::ui::dp(pickModel ? 660 : 520));
    auto* layout = new QVBoxLayout(&dialog);
    auto* search = new QLineEdit(&dialog);
    search->setObjectName(QStringLiteral("constructionMemberSearch"));
    search->setPlaceholderText(QCoreApplication::translate("CGCS", "类型、编号或名称"));
    layout->addWidget(search);
    auto* tabs = new QTabWidget(&dialog);
    auto* list = new QListWidget(tabs);
    list->setObjectName(QStringLiteral("constructionMemberChoices"));
    list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    for (const auto& option : options) {
        auto* item = new QListWidgetItem(option.label, list);
        item->setData(Qt::UserRole, option.key);
    }
    tabs->addTab(list, QCoreApplication::translate("CGCS", "构件"));
    auto* groupList = new QListWidget(tabs);
    groupList->setObjectName(QStringLiteral("constructionGroupChoices"));
    groupList->setSelectionMode(QAbstractItemView::ExtendedSelection);
    for (const auto& group : groups) {
        auto* item = new QListWidgetItem(group.label, groupList);
        item->setData(Qt::UserRole, group.members);
    }
    tabs->addTab(groupList, QCoreApplication::translate("CGCS", "模型分组"));
    auto* split = new QSplitter(Qt::Horizontal, &dialog);
    SceneViewportWidget* pickViewport = nullptr;
    if (pickModel) {
        auto* graph = new QWidget(split);
        auto* graphLayout = new QVBoxLayout(graph);
        graphLayout->setContentsMargins(0, 0, 0, 0);
        auto* viewActions = new QHBoxLayout;
        pickViewport = new SceneViewportWidget(graph);
        pickViewport->setObjectName(QStringLiteral("constructionMemberPickViewport"));
        pickViewport->setToolTip(QCoreApplication::translate("CGCS", "左键拖动框选；Ctrl / Shift 追加选择；右键旋转；中键平移"));
        pickViewport->setMinimumSize(gt::ui::dp(340), gt::ui::dp(280));
        for (const auto& beam : pickModel->beamElements()) if (!beam.enabled)
            pickScene.updateBeamElement(beam.id, beam.name, beam.startSubnodeId, beam.endSubnodeId,
                beam.elasticModulus, beam.area, beam.inertiaY, beam.inertiaZ, beam.torsionConstant,
                beam.density, beam.poissonRatio, true, beam.localYHint);
        pickViewport->setGuiModel(&pickScene);
        auto display = pickViewport->displayOptions();
        if (appearance) {
            pickViewport->setDisplayStyle(appearance->displayStyle());
            display.showActualSections = appearance->displayOptions().showActualSections;
            display.showSolidEdges = appearance->displayOptions().showSolidEdges;
        }
        display.showNodes = false;
        display.showLoads = false;
        display.showConstraints = false;
        pickViewport->setDisplayOptions(display);
        pickViewport->setGroupPreviewStyle(pickStyle);
        pickViewport->beginElementPick();
        if (numericElementKeys) {
            QVector<int> candidates;
            for (const auto& option : options) candidates.push_back(option.key.toInt());
            pickViewport->setElementPickFilter(candidates);
        }
        auto* fit = new QPushButton(QCoreApplication::translate("CGCS", "适配"), graph);
        fit->setAutoDefault(false);
        QObject::connect(fit, &QPushButton::clicked, pickViewport, &SceneViewportWidget::fitView);
        viewActions->addWidget(fit);
        const QStringList labels{QStringLiteral("轴测"), QStringLiteral("俯视"), QStringLiteral("正视")};
        const SceneViewportWidget::ViewPreset presets[]{SceneViewportWidget::ViewPreset::Isometric,
            SceneViewportWidget::ViewPreset::Top, SceneViewportWidget::ViewPreset::Front};
        for (int index = 0; index < 3; ++index) {
            auto* button = new QPushButton(labels[index], graph);
            button->setAutoDefault(false);
            QObject::connect(button, &QPushButton::clicked, &dialog, [pickViewport, preset = presets[index]] { pickViewport->setViewPreset(preset); });
            viewActions->addWidget(button);
        }
        auto* ids = new QCheckBox(QCoreApplication::translate("CGCS", "编号"), graph);
        QObject::connect(ids, &QCheckBox::toggled, &dialog, [pickViewport](bool enabled) {
            auto display = pickViewport->displayOptions(); display.showIds = enabled; pickViewport->setDisplayOptions(display);
        });
        viewActions->addWidget(ids); viewActions->addStretch();
        graphLayout->addLayout(viewActions);
        graphLayout->addWidget(pickViewport, 1);
        split->addWidget(graph);
        QTimer::singleShot(0, &dialog, [pickViewport] { pickViewport->fitView(); });
    }
    auto* selectionPanel = new QWidget(split);
    auto* selectionLayout = new QVBoxLayout(selectionPanel);
    selectionLayout->setContentsMargins(0, 0, 0, 0);
    selectionLayout->addWidget(tabs, 1);
    QTableWidget* installationSettings = nullptr;
    QMap<QString, QJsonObject> operationDrafts;
    QSet<QString> parameterKeys;
    if (operationEdit) {
        for (const auto& value : operationEdit->operations) {
            const auto operation = value.toObject();
            operationDrafts.insert(operation.value(QStringLiteral("key")).toString(), operation);
        }
        if (operationEdit->active) {
            installationSettings = table({QStringLiteral("构件"), QStringLiteral("安装方式"), QStringLiteral("长度增量 (m)")}, selectionPanel);
            installationSettings->setObjectName(QStringLiteral("constructionInstallationSettings"));
            installationSettings->setMinimumHeight(gt::ui::dp(150));
            installationSettings->setMaximumHeight(gt::ui::dp(240));
            installationSettings->horizontalHeader()->setStretchLastSection(false);
            installationSettings->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Fixed);
            installationSettings->horizontalHeader()->resizeSection(0, gt::ui::dp(65));
            installationSettings->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
            installationSettings->horizontalHeader()->setSectionResizeMode(2, QHeaderView::Fixed);
            installationSettings->horizontalHeader()->resizeSection(2, gt::ui::dp(145));
            installationSettings->setColumnHidden(2, true);
            installationSettings->hide();
            selectionLayout->addWidget(installationSettings);
        }
    }
    split->addWidget(selectionPanel);
    if (pickModel) {
        split->setStretchFactor(0, 1); split->setStretchFactor(1, 0);
        split->setSizes({gt::ui::dp(installationSettings ? 640 : 730), gt::ui::dp(installationSettings ? 400 : 290)});
    }
    layout->addWidget(split, 1);
    QObject::connect(search, &QLineEdit::textChanged, &dialog, [list, groupList](const QString& text) {
        for (int i = 0; i < list->count(); ++i) list->item(i)->setHidden(!list->item(i)->text().contains(text, Qt::CaseInsensitive));
        for (int i = 0; i < groupList->count(); ++i) groupList->item(i)->setHidden(!groupList->item(i)->text().contains(text, Qt::CaseInsensitive));
    });
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(operationEdit ? QCoreApplication::translate("CGCS", "确定") : QCoreApplication::translate("CGCS", "添加所选"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    auto* selectionRow = new QHBoxLayout;
    auto* summary = new QLabel(&dialog);
    summary->setObjectName(QStringLiteral("constructionGraphSelection"));
    auto* clear = new QPushButton(QCoreApplication::translate("CGCS", "清空选择"), &dialog);
    clear->setObjectName(QStringLiteral("constructionGraphClear"));
    clear->setAutoDefault(false);
    selectionRow->addWidget(summary, 1); selectionRow->addWidget(clear);
    layout->addLayout(selectionRow);
    layout->addWidget(buttons);
    auto selectedKeys = [&]() {
        QSet<QString> available, keys;
        for (const auto& option : options) available.insert(option.key);
        for (auto* item : list->selectedItems()) if (operationEdit || !item->isHidden()) keys.insert(item->data(Qt::UserRole).toString());
        for (auto* item : groupList->selectedItems()) if (operationEdit || !item->isHidden())
            for (const auto& key : item->data(Qt::UserRole).toStringList()) if (available.contains(key)) keys.insert(key);
        return keys;
    };
    auto updateLengthColumn = [&]() {
        if (!installationSettings) return;
        bool custom = false;
        for (const auto& key : parameterKeys)
            custom |= operationDrafts.value(key).value(QStringLiteral("installation")) == QStringLiteral("custom_length");
        installationSettings->setColumnHidden(2, !custom);
    };
    auto refresh = [&]() {
        const auto keys = selectedKeys();
        summary->setText(QCoreApplication::translate("CGCS", "已选 %1 个构件").arg(keys.size()));
        buttons->button(QDialogButtonBox::Ok)->setEnabled(operationEdit || !keys.isEmpty());
        if (installationSettings && keys != parameterKeys) {
            parameterKeys = keys;
            installationSettings->setVisible(!keys.isEmpty());
            auto ordered = keys.values(); std::sort(ordered.begin(), ordered.end());
            installationSettings->setRowCount(0);
            installationSettings->setRowCount(ordered.size());
            for (int row = 0; row < ordered.size(); ++row) {
                const auto key = ordered[row];
                if (!operationDrafts.contains(key)) operationDrafts[key] = QJsonObject{
                    {QStringLiteral("key"), key}, {QStringLiteral("active"), true}, {QStringLiteral("installation"), QStringLiteral("preserve")}};
                const auto operation = operationDrafts.value(key);
                const auto* element = pickModel && key.startsWith(QStringLiteral("element:")) ? pickModel->findElement(key.section(':', 1).toInt()) : nullptr;
                const QString kind = key.startsWith(QStringLiteral("beam:")) ? QStringLiteral("梁")
                    : element && gt::model::isLineElement(*element)
                        ? (element->role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0 ? QStringLiteral("杆") : QStringLiteral("索"))
                        : QStringLiteral("膜");
                auto* identity = cell(QStringLiteral("%1 %2").arg(kind, key.section(':', 1)));
                identity->setData(Qt::UserRole, key);
                for (const auto& choice : options) if (choice.key == key) identity->setToolTip(choice.label);
                installationSettings->setItem(row, 0, identity);
                auto* mode = new QComboBox(installationSettings);
                mode->addItem(QCoreApplication::translate("CGCS", "保留原长 / 参考态"), QStringLiteral("preserve"));
                mode->addItem(QCoreApplication::translate("CGCS", "无应力安装"), QStringLiteral("stress_free"));

                if (element && gt::model::isLineElement(*element) && element->analysisType == 1)
                    mode->addItem(QCoreApplication::translate("CGCS", "自定义长度"), QStringLiteral("custom_length"));
                mode->setCurrentIndex(std::max(0, mode->findData(operation.value(QStringLiteral("installation")).toString(QStringLiteral("preserve")))));
                mode->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
                installationSettings->setCellWidget(row, 1, mode);
                auto* delta = realSpin(operation.value(QStringLiteral("installationLengthDelta")).toDouble(), installationSettings);
                delta->setObjectName(QStringLiteral("constructionInstallationLengthDelta"));
                delta->setMinimumWidth(gt::ui::dp(110));
                delta->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
                delta->setToolTip(QCoreApplication::translate("CGCS", "相对无应力安装长度，单位 m：负值缩短，正值加长"));
                delta->setEnabled(mode->currentData() == QStringLiteral("custom_length"));
                installationSettings->setCellWidget(row, 2, delta);
                QObject::connect(mode, &QComboBox::currentIndexChanged, &dialog, [&, key, mode, delta]() {
                    operationDrafts[key][QStringLiteral("installation")] = mode->currentData().toString();
                    if (mode->currentData() == QStringLiteral("custom_length"))
                        operationDrafts[key][QStringLiteral("installationLengthDelta")] = delta->value();
                    delta->setEnabled(mode->currentData() == QStringLiteral("custom_length"));
                    updateLengthColumn();
                });
                QObject::connect(delta, &QDoubleSpinBox::valueChanged, &dialog, [&, key](double value) {
                    operationDrafts[key][QStringLiteral("installationLengthDelta")] = value;
                });
            }
            updateLengthColumn();
        }
        if (!pickViewport) return;
        QVector<int> elements, beams;
        for (const auto& key : keys) {
            if (numericElementKeys) elements.push_back(key.toInt());
            else if (key.startsWith(QStringLiteral("beam:"))) beams.push_back(key.section(':', 1).toInt());
            else elements.push_back(key.section(':', 1).toInt());
        }
        pickViewport->setDisplaySelection({}, elements, {}, {}, {}, beams);
    };
    QObject::connect(list, &QListWidget::itemSelectionChanged, &dialog, refresh);
    QObject::connect(groupList, &QListWidget::itemSelectionChanged, &dialog, refresh);
    QObject::connect(search, &QLineEdit::textChanged, &dialog, refresh);
    QObject::connect(clear, &QPushButton::clicked, &dialog, [=] { list->clearSelection(); groupList->clearSelection(); });
    if (pickViewport) {
        auto applyKeys = [&](const QSet<QString>& keys) {
            {
                const QSignalBlocker listBlock(list), groupBlock(groupList);
                groupList->clearSelection();
                for (int row = 0; row < list->count(); ++row)
                    list->item(row)->setSelected(keys.contains(list->item(row)->data(Qt::UserRole).toString()));
            }
            tabs->setCurrentWidget(list);
            refresh();
        };
        auto pick = [&, applyKeys](const QString& key) {
            search->clear();
            QListWidgetItem* target = nullptr;
            for (int row = 0; row < list->count(); ++row)
                if (list->item(row)->data(Qt::UserRole).toString() == key) { target = list->item(row); break; }
            if (!target) { summary->setText(QCoreApplication::translate("CGCS", "该构件不适用于本操作，或已在本阶段设置。")); return; }
            auto keys = selectedKeys();
            if (keys.contains(key)) keys.remove(key); else keys.insert(key);
            applyKeys(keys);
            list->scrollToItem(target);
        };
        QObject::connect(pickViewport, &SceneViewportWidget::elementPicked, &dialog, [pick, numericElementKeys](int id) {
            pick(numericElementKeys ? QString::number(id) : QStringLiteral("element:%1").arg(id));
        });
        QObject::connect(pickViewport, &SceneViewportWidget::beamElementPicked, &dialog, [pick, numericElementKeys](int id) {
            if (!numericElementKeys) pick(QStringLiteral("beam:%1").arg(id));
        });
        QObject::connect(pickViewport, &SceneViewportWidget::boxSelectionRequested, &dialog,
            [&, applyKeys](const QVector<int>&, const QVector<int>& elements, const QVector<int>&,
                           const QVector<int>&, const QVector<int>&, const QVector<int>& beams,
                           Qt::KeyboardModifiers modifiers, bool) {
                search->clear();
                auto keys = modifiers & (Qt::ControlModifier | Qt::ShiftModifier) ? selectedKeys() : QSet<QString>{};
                for (int id : elements)
                    keys.insert(numericElementKeys ? QString::number(id) : QStringLiteral("element:%1").arg(id));
                if (!numericElementKeys) for (int id : beams) keys.insert(QStringLiteral("beam:%1").arg(id));
                // The list is the eligibility filter: unsupported or already
                // configured members never become accepted construction targets.
                applyKeys(keys);
            });
    }
    if (operationEdit) {
        const QSignalBlocker blocker(list);
        for (int row = 0; row < list->count(); ++row)
            list->item(row)->setSelected(operationEdit->selected.contains(list->item(row)->data(Qt::UserRole).toString()));
    }
    refresh();
    QVector<QString> selected;
    if (dialog.exec() == QDialog::Accepted) {
        selected = selectedKeys().values();
        std::sort(selected.begin(), selected.end());
        if (operationEdit) {
            operationEdit->accepted = true;
            operationEdit->operations = {};
            for (const auto& key : selected) {
                auto operation = operationDrafts.value(key, QJsonObject{
                    {QStringLiteral("key"), key}, {QStringLiteral("installation"), QStringLiteral("preserve")}});
                operation[QStringLiteral("active")] = operationEdit->active;
                operationEdit->operations.append(operation);
            }
        }
    }
    return selected;
}
void filterRows(QTableWidget* view, const QString& query) {
    for (int row = 0; row < view->rowCount(); ++row) {
        bool match = query.isEmpty();
        for (int column = 0; column < view->columnCount(); ++column)
            if (view->item(row, column) && view->item(row, column)->text().contains(query, Qt::CaseInsensitive)) match = true;
        view->setRowHidden(row, !match);
    }
}
void setLoadVisibility(SceneViewportWidget* viewport, const GuiModel& model, bool selfWeight) {
    QSet<int> visible;
    auto addGroup = [&](int id) {
        const auto* group = model.findLoadGroup(id);
        const bool generated = group && (group->autoGenerated
            || group->name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0);
        if (!generated || selfWeight) visible.insert(id);
    };
    auto collect = [&](const auto& loads) { for (const auto& load : loads) addGroup(load.groupId); };
    collect(model.loads()); collect(model.lineLoads()); collect(model.surfaceLoads());
    collect(model.temperatureLoads()); collect(model.inflationLoads());
    if (visible.isEmpty()) visible.insert(-1); // An empty set would show all groups.
    auto display = viewport->displayOptions();
    display.visibleLoadGroupIds = visible;
    display.showSelfWeightLoads = selfWeight;
    viewport->setDisplayOptions(display);
}
}

struct ConstructionSimulationDialog::Impl {
    ConstructionSimulationDialog* q;
    GuiModel baseline;
    GuiModel currentBaseline;
    GuiModel displayedModel;
    GuiModel contourReference;
    // An invisible model containing only trajectory bounds. Keeping this anchor
    // unchanged while scrubbing prevents the projection center/scale from moving.
    GuiModel projectionBounds;
    QVector<QVector3D> projectionCorners;
    QString baselineName;
    QString currentBaselineName;
    QJsonObject settings;
    ConstructionRunResult result;
    bool loading = false;
    bool running = false;
    bool closing = false;
    bool restored = false;
    bool fittedAfterShow = false;
    bool editingDialog = false;
    QSet<QString> selectedMembers;
    QString queriedMember;
    QJsonObject unreadableState;
    int stageIndex = -1;
    std::atomic_bool cancel{false};
    std::thread worker;
    std::function<QString()> runBlocker;
    std::function<bool(GuiModel*, QString*)> baselineProvider;

    QWidget* editor = nullptr;
    QLabel* sourceLabel = nullptr;
    QLabel* status = nullptr;
    QLabel* frameLabel = nullptr;
    QLabel* queryLabel = nullptr;


    QLabel* selectionSummary = nullptr;
    QLabel* initialMembersSummary = nullptr;
    QLabel* initialLoadsSummary = nullptr;
    QLabel* installSummary = nullptr;
    QLabel* removeSummary = nullptr;
    QLabel* tensionSummary = nullptr;
    QLabel* loadSummary = nullptr;
    QWidget* initialPage = nullptr;
    QWidget* playbackControls = nullptr;
    QVector<QAction*> resultViewActions;
    QPushButton* installButton = nullptr;
    QPushButton* removeButton = nullptr;
    QPushButton* tensionButton = nullptr;
    QPushButton* loadsButton = nullptr;
    QPushButton* solverButton = nullptr;
    QLineEdit* name = nullptr;
    QLineEdit* stageName = nullptr;
    QLineEdit* initialSearch = nullptr;
    QLineEdit* resultSearch = nullptr;
    QCheckBox* multiSelect = nullptr;
    QCheckBox* autoTolerance = nullptr;
    QSpinBox* maxIterations = nullptr;
    QDoubleSpinBox* tolerance = nullptr;
    QSpinBox* substeps = nullptr;
    QListWidget* stages = nullptr;
    QTableWidget* initial = nullptr;
    QTableWidget* activation = nullptr;
    QTableWidget* lengths = nullptr;
    QTableWidget* supports = nullptr;
    QTableWidget* displacements = nullptr;
    QTableWidget* forces = nullptr;
    QTabWidget* operationTabs = nullptr;
    QWidget* stageEditor = nullptr;
    QPushButton* run = nullptr;
    QPushButton* stop = nullptr;
    QPushButton* reset = nullptr;
    QPushButton* play = nullptr;
    QProgressBar* progress = nullptr;
    QSlider* frameSlider = nullptr;
    QComboBox* speed = nullptr;
    QComboBox* viewMode = nullptr;
    QComboBox* workspaceMode = nullptr;
    QWidget* selectionControls = nullptr;
    QPushButton* pickMembers = nullptr;
    QPushButton* resultDetails = nullptr;
    QPushButton* resultCurves = nullptr;

    QDialog* tensionDialog = nullptr;
    QDialog* solverDialog = nullptr;
    QDialog* resultsDialog = nullptr;
    QTimer* timer = nullptr;
    SceneViewportWidget* viewport = nullptr;
    SceneViewportWidget::GroupPreviewStyle editingMemberStyle;

    Impl(ConstructionSimulationDialog* owner, const GuiModel& model, QString label)
        : q(owner), baseline(model), currentBaseline(model), baselineName(label), currentBaselineName(std::move(label)), settings(defaults(model)) {}
    ~Impl() { cancel.store(true); if (worker.joinable()) worker.join(); }
    void buildUi();
    void loadWidgets();
    void loadStage(int index);
    void captureStage();
    void changed();
    void publish();
    QJsonObject state() const;
    void initialPreview();
    void focusStage(int index, const QSet<QString>& inactive = {});
    void rebuildProjectionBounds();
    void fitAllFrames();
    void previewFrame(int index);
    void updateResultControls();
    void setPlaying(bool playing);
    void startRun();
    void endRun(ConstructionRunResult output);
    void addRows(int kind);
    void removeRows(int kind);
    QSet<QString> inactiveBeforeStage(bool includeCurrent = false) const;
    QVector<Choice> choices(int kind, int installation = -1) const;
    QVector<GroupChoice> groupChoices(int kind, int installation = -1) const;
    void updateSummaries();
    void editDialog(QDialog* dialog, const std::function<void()>& prepare = {});
    void editMemberOperation(bool active, bool useSelected = false);
    void editLoads(bool initialState);
    void editFoundationMembers();
    void applyInitialMembers(const QStringList& keys, bool active);
    void addSelectedMembers(int kind);
    void updateSelection();
    void selectMember(const QString& key);
    QString memberLabel(const QString& key) const;
    void highlightSelection(QTableWidget* source);
    void queryMember(const QString& key);
    void resetBaseline();
};

QString ConstructionSimulationDialog::Impl::memberLabel(const QString& key) const {
    const int id = key.section(':', 1).toInt();
    if (key.startsWith(QStringLiteral("node:"))) return QCoreApplication::translate("CGCS", "节点 %1").arg(id);
    if (key.startsWith(QStringLiteral("beam:"))) {
        const auto* element = baseline.findBeamElement(id);
        return QCoreApplication::translate("CGCS", "beam:%1 · 梁 · %2").arg(id).arg(element ? element->name : QStringLiteral("缺失"));
    }
    const auto* element = baseline.findElement(id);
    const QString kind = !element ? QStringLiteral("缺失") : gt::model::isLineElement(*element)
        ? (element->role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0 ? QStringLiteral("杆") : QStringLiteral("索")) : element->family;
    return QStringLiteral("element:%1 · %2 · %3").arg(id).arg(kind, element ? element->name : QString());
}
QSet<QString> ConstructionSimulationDialog::Impl::inactiveBeforeStage(bool includeCurrent) const {
    QSet<QString> inactive;
    if (!settings.contains(QStringLiteral("initialInactive")))
        for (const auto& beam : baseline.beamElements()) if (!beam.enabled)
            inactive.insert(QStringLiteral("beam:%1").arg(beam.id));
    for (const auto& key : settings.value(QStringLiteral("initialInactive")).toArray()) inactive.insert(key.toString());
    const auto values = settings.value(QStringLiteral("stages")).toArray();
    const int end = stageIndex + (includeCurrent ? 1 : 0);
    for (int index = 0; index < end && index < values.size(); ++index)
        for (const auto& entry : values[index].toObject().value(QStringLiteral("activation")).toArray()) {
            const auto operation = entry.toObject();
            const auto key = operation.value(QStringLiteral("key")).toString();
            if (operation.value(QStringLiteral("active")).toBool()) inactive.remove(key); else inactive.insert(key);
        }
    return inactive;
}

QVector<Choice> ConstructionSimulationDialog::Impl::choices(int kind, int installation) const {
    QVector<Choice> options;
    const auto inactive = inactiveBeforeStage(kind == 1);
    const auto eligible = [&](const QString& key) {
        return kind == 1 ? !inactive.contains(key)
            : installation < 0 || inactive.contains(key) == (installation == 1);
    };
    if (kind == 2) {
        for (const auto& support : baseline.constraints())
            if (support.type.compare(QStringLiteral("support"), Qt::CaseInsensitive) == 0)
                options.push_back({QString::number(support.id), QCoreApplication::translate("CGCS", "支座 %1 · %2 · 固定 %3%4%5")
                    .arg(support.id).arg(support.name,
                      support.fixedTranslations[0] ? QStringLiteral("X ") : QString(),
                      support.fixedTranslations[1] ? QStringLiteral("Y ") : QString(),
                      support.fixedTranslations[2] ? QStringLiteral("Z") : QString())});
    } else {
        for (const auto& element : baseline.elements()) {
            if (kind == 1 && (!gt::model::isLineElement(element) || element.analysisType != 1)) continue;
            const QString key = QStringLiteral("element:%1").arg(element.id);
            if (!eligible(key)) continue;
            options.push_back({kind == 1 ? QString::number(element.id) : key, memberLabel(key)});
        }
        if (kind == 0) for (const auto& beam : baseline.beamElements()) {
            const QString key = QStringLiteral("beam:%1").arg(beam.id);
            if (!eligible(key)) continue;
            options.push_back({key, memberLabel(key)});
        }
    }
    return options;
}

QVector<GroupChoice> ConstructionSimulationDialog::Impl::groupChoices(int kind, int installation) const {
    QVector<GroupChoice> groups;
    if (kind == 2) return groups;
    QSet<QString> available;
    for (const auto& choice : choices(kind, installation)) available.insert(choice.key);
    for (const auto& group : baseline.elementGroups()) {
        const bool beam = group.objectType.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
            || group.objectType.compare(QStringLiteral("beamElement"), Qt::CaseInsensitive) == 0;
        if (beam && kind == 1) continue;
        QSet<QString> members;
        for (int id : group.memberIds) {
            const QString key = kind == 1 ? QString::number(id)
                : (beam ? QStringLiteral("beam:%1") : QStringLiteral("element:%1")).arg(id);
            if (available.contains(key)) members.insert(key);
        }
        if (members.isEmpty()) continue;
        auto keys = members.values();
        std::sort(keys.begin(), keys.end());
        groups.push_back({QCoreApplication::translate("CGCS", "%1组 #%2 · %3（%4 个构件）")
            .arg(beam ? QStringLiteral("梁") : QStringLiteral("单元")).arg(group.id).arg(group.name).arg(keys.size()), keys});
    }
    return groups;
}

void ConstructionSimulationDialog::Impl::updateSummaries() {
    if (!initialMembersSummary || !installSummary) return;
    try {
    const int inactive = settings.value(QStringLiteral("initialInactive")).toArray().size();
    const int total = static_cast<int>(baseline.elements().size() + baseline.beamElements().size());
    const auto loadsSummary = [](const QJsonObject& loads) {
        return QCoreApplication::translate("CGCS", "%1 个荷载组 · %2 项新荷载 · 自重%3")
            .arg(loads.value(QStringLiteral("groupFactors")).toArray().size())
            .arg(loads.value(QStringLiteral("customLoads")).toArray().size())
            .arg(loads.value(QStringLiteral("considerSelfWeight")).toBool() ? QStringLiteral("开") : QStringLiteral("关"));
    };
    const auto initialLoads = ConstructionStageLoads::initialState(baseline, settings);

    initialMembersSummary->setText(QCoreApplication::translate("CGCS", "已安装 %1 / %2 个构件").arg(std::max(0, total - inactive)).arg(total));
    initialLoadsSummary->setText(loadsSummary(initialLoads));
    const auto values = settings.value(QStringLiteral("stages")).toArray();
    const bool hasStage = stageIndex >= 0 && stageIndex < values.size();
    stageEditor->setVisible(hasStage);
    initialPage->setVisible(!hasStage);

    if (!hasStage) return;
    const auto stage = values[stageIndex].toObject();
    int activate = 0, deactivate = 0;
    bool customInstallation = false;
    for (const auto& value : stage.value(QStringLiteral("activation")).toArray())
        if (value.toObject().value(QStringLiteral("active")).toBool()) {
            ++activate;
            customInstallation |= value.toObject().value(QStringLiteral("installation")) == QStringLiteral("custom_length");
        } else ++deactivate;
    activation->setColumnHidden(3, !customInstallation);
    const bool canInstall = !choices(0, 1).isEmpty();
    const bool canRemove = !choices(0, 0).isEmpty();
    installButton->setEnabled(canInstall || activate > 0);
    removeButton->setEnabled(canRemove || deactivate > 0);
    const auto loads = stage.value(QStringLiteral("loads")).isObject() ? stage.value(QStringLiteral("loads")).toObject()
        : ConstructionStageLoads::stateBeforeStage(baseline, settings, stageIndex);

    installSummary->setText(QCoreApplication::translate("CGCS", "%1 个构件").arg(activate));
    removeSummary->setText(QCoreApplication::translate("CGCS", "%1 个构件").arg(deactivate));
    const int lineCount = stage.value(QStringLiteral("lineChanges")).toArray().size();
    const int supportCount = stage.value(QStringLiteral("supportChanges")).toArray().size();
    substeps->setEnabled(lineCount || supportCount);
    tensionSummary->setText(QCoreApplication::translate("CGCS", "张拉 %1 · 提升 %2").arg(lineCount).arg(supportCount));
    loadSummary->setText(stage.contains(QStringLiteral("loads")) ? loadsSummary(loads) : QCoreApplication::translate("CGCS", "沿用"));
    } catch (const std::exception& error) {
        initialLoadsSummary->setText(QCoreApplication::translate("CGCS", "荷载设置需要修正"));
        initialLoadsSummary->setToolTip(QString::fromUtf8(error.what()));
        loadSummary->setText(QCoreApplication::translate("CGCS", "荷载设置需要修正"));
        loadSummary->setToolTip(QString::fromUtf8(error.what()));
    }
}

void ConstructionSimulationDialog::Impl::editDialog(QDialog* dialog, const std::function<void()>& prepare) {
    if (running || editingDialog) return;
    captureStage();
    setPlaying(false);
    const auto before = settings;
    const int previousMode = workspaceMode->currentIndex();
    editingDialog = true;
    workspaceMode->setCurrentIndex(0);
    if (prepare) prepare();
    const int answer = dialog->exec();
    if (answer == QDialog::Accepted) captureStage();
    editingDialog = false;
    if (answer != QDialog::Accepted) {
        settings = before;
        loadWidgets();
        workspaceMode->setCurrentIndex(previousMode);
        if (previousMode == 1 && !result.frames.empty()) previewFrame(frameSlider->value()); else initialPreview();
        updateSelection();
    } else if (settings != before) changed();
    else {
        workspaceMode->setCurrentIndex(previousMode);
        if (previousMode == 1 && !result.frames.empty()) previewFrame(frameSlider->value()); else initialPreview();
        updateSelection();
    }
}

void ConstructionSimulationDialog::Impl::editMemberOperation(bool active, bool useSelected) {
    if (running || editingDialog) return;
    captureStage();
    auto values = settings.value(QStringLiteral("stages")).toArray();
    if (stageIndex < 0 || stageIndex >= values.size()) return;
    auto stage = values[stageIndex].toObject();
    const auto original = stage.value(QStringLiteral("activation")).toArray();
    MemberOperationEdit edit;
    edit.active = active;
    for (const auto& value : original) {
        const auto operation = value.toObject();
        if (operation.value(QStringLiteral("active")).toBool() == active) {
            edit.operations.append(operation);
            edit.selected.insert(operation.value(QStringLiteral("key")).toString());
        }
    }
    if (useSelected) edit.selected.unite(selectedMembers);
    setPlaying(false);
    editingDialog = true;
    chooseItems(q, active ? QStringLiteral("安装构件") : QStringLiteral("拆除构件"),
                choices(0, active ? 1 : 0), groupChoices(0, active ? 1 : 0),
                &baseline, false, editingMemberStyle, viewport, &edit);
    editingDialog = false;
    if (!edit.accepted) return;
    QMap<QString, QJsonObject> pending;
    for (const auto& value : edit.operations) {
        const auto operation = value.toObject();
        pending.insert(operation.value(QStringLiteral("key")).toString(), operation);
    }
    QJsonArray operations;
    // Retain row order and the other operation category so accepting an
    // unchanged selection does not unnecessarily invalidate solved results.
    for (const auto& value : original) {
        const auto operation = value.toObject();
        const auto key = operation.value(QStringLiteral("key")).toString();
        if (pending.contains(key)) { operations.append(pending.take(key)); }
        else if (operation.value(QStringLiteral("active")).toBool() != active) operations.append(value);
    }
    for (auto it = pending.cbegin(); it != pending.cend(); ++it) operations.append(it.value());
    if (operations == original) return;
    stage[QStringLiteral("activation")] = operations;
    values[stageIndex] = stage;
    settings[QStringLiteral("stages")] = values;
    loadStage(stageIndex);
    changed();
}

void ConstructionSimulationDialog::Impl::editFoundationMembers() {
    if (running || editingDialog) return;
    setPlaying(false);
    MemberOperationEdit edit;
    edit.active = false; // Foundation membership only; no installation parameters.
    QSet<QString> inactive;
    for (const auto& value : settings.value(QStringLiteral("initialInactive")).toArray()) inactive.insert(value.toString());
    const auto options = choices(0);
    for (const auto& option : options) if (!inactive.contains(option.key)) edit.selected.insert(option.key);
    editingDialog = true;
    const auto selected = chooseItems(q, QStringLiteral("基础单元 · 施工开始前已安装"), options, groupChoices(0),
        &baseline, false, editingMemberStyle, viewport, &edit);
    editingDialog = false;
    if (!edit.accepted) return;
    const QSet<QString> installed(selected.begin(), selected.end());
    QJsonArray next;
    for (const auto& option : options) if (!installed.contains(option.key)) next.append(option.key);
    // A different ordering of the same keys is not a construction change.
    const QSet<QString> nextInactive = [&]() {
        QSet<QString> keys;
        for (const auto& value : next) keys.insert(value.toString());
        return keys;
    }();
    if (nextInactive == inactive) return;
    settings[QStringLiteral("initialInactive")] = next;
    loadWidgets();
    changed();
}

void ConstructionSimulationDialog::Impl::editLoads(bool initialState) {
    if (running || editingDialog) return;
    try {
    captureStage();
    auto stagesValue = settings.value(QStringLiteral("stages")).toArray();
    if (!initialState && (stageIndex < 0 || stageIndex >= stagesValue.size())) return;
    const auto stage = initialState ? QJsonObject() : stagesValue[stageIndex].toObject();
    const QJsonObject prior = initialState ? ConstructionStageLoads::initialState(baseline, settings)
        : stage.value(QStringLiteral("loads")).isObject() ? stage.value(QStringLiteral("loads")).toObject()
        : ConstructionStageLoads::stateBeforeStage(baseline, settings, stageIndex);
    setPlaying(false);
    ConstructionLoadsDialog dialog(baseline, prior, selectedMembers.values(), q);
    dialog.setWindowTitle(initialState ? QCoreApplication::translate("CGCS", "初始荷载") : QCoreApplication::translate("CGCS", "%1 · 阶段荷载").arg(stageName->text()));
    if (dialog.exec() != QDialog::Accepted) return;
    const auto next = dialog.loadState();
    if (initialState) {
        if (settings.value(QStringLiteral("initialLoads")).toObject() == next && settings.contains(QStringLiteral("initialLoads"))) return;
        settings[QStringLiteral("initialLoads")] = next;
    } else {
        auto updated = stage;
        if (updated.value(QStringLiteral("loads")).toObject() == next && updated.contains(QStringLiteral("loads"))) return;
        updated[QStringLiteral("loads")] = next;
        stagesValue[stageIndex] = updated;
        settings[QStringLiteral("stages")] = stagesValue;
    }
    changed();
    } catch (const std::exception& error) {
        status->setText(QCoreApplication::translate("CGCS", "无法编辑荷载：%1").arg(QString::fromUtf8(error.what())));
    }
}

void ConstructionSimulationDialog::Impl::applyInitialMembers(const QStringList& keys, bool active) {
    if (keys.isEmpty()) return;
    QSet<QString> targets(keys.begin(), keys.end());
    const bool wasLoading = loading;
    loading = true;
    for (int row = 0; row < initial->rowCount(); ++row)
        if (targets.contains(initial->item(row, 0)->data(Qt::UserRole).toString()))
            initial->item(row, 0)->setCheckState(active ? Qt::Checked : Qt::Unchecked);
    loading = wasLoading;
    QJsonArray inactive;
    for (int row = 0; row < initial->rowCount(); ++row)
        if (initial->item(row, 0)->checkState() != Qt::Checked) inactive.append(initial->item(row, 0)->data(Qt::UserRole).toString());
    if (settings.value(QStringLiteral("initialInactive")).toArray() == inactive) return;
    settings[QStringLiteral("initialInactive")] = inactive;
    changed();
}

void ConstructionSimulationDialog::Impl::addSelectedMembers(int kind) {
    if (running || selectedMembers.isEmpty() || stageIndex < 0) {
        status->setText(QCoreApplication::translate("CGCS", "先在施工编辑视图选择构件，再加入当前阶段。"));
        return;
    }
    if (kind != 2) { editMemberOperation(kind == 0, true); return; }
    editDialog(tensionDialog, [this, kind]() {
        auto values = settings.value(QStringLiteral("stages")).toArray();
        auto stage = values[stageIndex].toObject();
        const QString field = kind == 2 ? QStringLiteral("lineChanges") : QStringLiteral("activation");
        auto operations = stage.value(field).toArray();
        auto keys = selectedMembers.values(); std::sort(keys.begin(), keys.end());
        const auto inactive = inactiveBeforeStage(kind == 2);
        for (const auto& key : keys) {
            if (kind == 2 ? inactive.contains(key) : inactive.contains(key) != (kind == 0)) continue;
            const int id = key.section(':', 1).toInt();
            if (kind == 2) {
                const auto* line = key.startsWith(QStringLiteral("element:")) ? baseline.findElement(id) : nullptr;
                if (!line || !gt::model::isLineElement(*line) || line->analysisType != 1) continue;
            }
            bool found = false;
            for (int i = 0; i < operations.size(); ++i) {
                auto operation = operations[i].toObject();
                if (kind == 2 ? operation.value(QStringLiteral("elementId")).toInt() != id : operation.value(QStringLiteral("key")).toString() != key) continue;
                if (kind != 2) { operation[QStringLiteral("active")] = kind == 0; operations[i] = operation; }
                found = true; break;
            }
            if (!found) operations.append(kind == 2
                ? QJsonObject{{QStringLiteral("elementId"), id}, {QStringLiteral("mode"), QStringLiteral("length_delta")}, {QStringLiteral("value"), 0.0}}
                : QJsonObject{{QStringLiteral("key"), key}, {QStringLiteral("active"), kind == 0}, {QStringLiteral("installation"), QStringLiteral("preserve")}});
        }
        stage[field] = operations; values[stageIndex] = stage; settings[QStringLiteral("stages")] = values;
        loadStage(stageIndex); updateSummaries(); initialPreview();
        if (kind == 2) operationTabs->setCurrentIndex(0);
    });
}

void ConstructionSimulationDialog::Impl::selectMember(const QString& key) {
    if (running) return;
    if (workspaceMode->currentIndex() == 1) { queryMember(key); return; }
    queriedMember.clear();
    const int id = key.section(':', 1).toInt();
    if (key.startsWith(QStringLiteral("beam:")) ? !baseline.findBeamElement(id) : !baseline.findElement(id)) return;
    if (!multiSelect->isChecked() && !(QApplication::keyboardModifiers() & Qt::ControlModifier)) selectedMembers.clear();
    if (selectedMembers.contains(key)) selectedMembers.remove(key); else selectedMembers.insert(key);
    updateSelection();
}

void ConstructionSimulationDialog::Impl::updateSelection() {
    if (!viewport || !workspaceMode) return;
    selectionSummary->setText(QCoreApplication::translate("CGCS", "已选 %1").arg(selectedMembers.size()));
    selectionControls->setEnabled(!running && workspaceMode->currentIndex() == 0);
    selectionControls->setVisible(!selectedMembers.isEmpty() && workspaceMode->currentIndex() == 0 && stageIndex >= 0);
    const auto inactive = inactiveBeforeStage();
    const auto tensionInactive = inactiveBeforeStage(true);
    bool canInstall = false, canRemove = false, canTension = false;
    for (const auto& key : selectedMembers) {
        if (inactive.contains(key)) canInstall = true; else canRemove = true;
        const auto* line = key.startsWith(QStringLiteral("element:")) ? baseline.findElement(key.section(':', 1).toInt()) : nullptr;
        canTension |= line && gt::model::isLineElement(*line) && line->analysisType == 1 && !tensionInactive.contains(key);
    }
    for (const auto& entry : {std::pair<const char*, bool>{"constructionSelectedActivate", canInstall},
                             {"constructionSelectedDeactivate", canRemove}, {"constructionSelectedTension", canTension}})
        if (auto* button = q->findChild<QPushButton*>(QLatin1String(entry.first))) button->setEnabled(entry.second);
    if (pickMembers->isChecked() && !running) {
        if (!result.frames.empty()) viewport->beginBoundaryPick();
        else viewport->beginElementPick();
    }
    else viewport->endPickMode();
    if (workspaceMode->currentIndex() != 0) {
        if (queriedMember.isEmpty()) { viewport->clearSelection(); queryLabel->clear(); }
        else queryMember(queriedMember);
        queryLabel->setVisible(!queryLabel->text().isEmpty());
        return;
    }
    if (!result.frames.empty() && selectedMembers.isEmpty() && queriedMember.startsWith(QStringLiteral("node:"))) {
        queryMember(queriedMember);
        return;
    }
    QVector<int> elements, beams;
    for (const auto& key : selectedMembers) {
        const int id = key.section(':', 1).toInt();
        if (key.startsWith(QStringLiteral("beam:"))) beams.push_back(id); else elements.push_back(id);
    }
    viewport->setDisplaySelection({}, elements, {}, {}, {}, beams);
    queryLabel->setText(selectedMembers.isEmpty() ? QString()
        : QCoreApplication::translate("CGCS", "所选构件：%1").arg(selectedMembers.values().join(QStringLiteral("、"))));
    // The compact selection bar already reports the count; keep full IDs on hover.
    selectionSummary->setToolTip(queryLabel->text());
    queryLabel->setVisible(false);
}

void ConstructionSimulationDialog::Impl::buildUi() {
    q->setObjectName(QStringLiteral("constructionSimulationDialog"));
    q->setStyleSheet(QStringLiteral(R"(
        QDialog#constructionSimulationDialog { background: #171d24; }
        QFrame[constructionCard="true"] { background: #1f252d; border: 1px solid #2c3540; border-radius: %1px; }
        QLabel[constructionMuted="true"] { color: #8e9daa; }
        QLabel[constructionSection="true"] { color: #dce5ee; font-weight: 600; }
        QPushButton[constructionStageIcon="true"] { background: transparent; border: 1px solid transparent; border-radius: %1px; padding: 0; min-width: 0; min-height: 0; }
        QPushButton[constructionStageIcon="true"]:hover { background: #2c3540; border-color: #3c4b5d; }
        QPushButton[constructionStageIcon="true"]:pressed { background: #24364e; }
        QPushButton[constructionStageIcon="true"]:disabled { background: transparent; border-color: transparent; }
        QListWidget#constructionStageList { background: #1b222a; border: 1px solid #2c3540; border-radius: %1px; outline: none; }
        QListWidget#constructionStageList::item { padding: %2px; border-bottom: 1px solid #252e38; }
        QListWidget#constructionStageList::item:selected { background: #24364e; color: #e8f0fa; }
        QPushButton[constructionPrimary="true"] { background: #2f6fed; color: white; border-color: #2f6fed; min-height: %4px; }
        QPushButton[constructionPrimary="true"]:hover { background: #3d7bf1; }
        QPushButton[constructionPrimary="true"]:disabled { background: #253343; color: #697d91; border-color: #2c3540; }
    )").arg(gt::ui::dp(7)).arg(gt::ui::dp(9)).arg(gt::ui::dp(20)).arg(gt::ui::dp(32)));
    auto* root = new QVBoxLayout(q);
    root->setContentsMargins(gt::ui::dp(18), gt::ui::dp(14), gt::ui::dp(18), gt::ui::dp(12));
    root->setSpacing(gt::ui::dp(12));
    auto* heading = new QHBoxLayout;
    auto* title = new QLabel(QCoreApplication::translate("CGCS", "施工过程模拟"), q);
    title->setFont(gt::ui::scaledFont(16, true));
    heading->addWidget(title);
    heading->addStretch();
    name = new QLineEdit(q);
    name->setObjectName(QStringLiteral("constructionName"));
    name->setMaximumWidth(gt::ui::dp(240));
    name->setToolTip(QCoreApplication::translate("CGCS", "施工方案名称"));
    heading->addWidget(name);
    reset = new QPushButton(QCoreApplication::translate("CGCS", "重建基准"), q);
    reset->setToolTip(QCoreApplication::translate("CGCS", "清空阶段与结果"));
    reset->hide();
    auto* settingsButton = new QPushButton(QCoreApplication::translate("CGCS", "设置"), q);
    settingsButton->setObjectName(QStringLiteral("constructionSettingsMenu"));
    auto* settingsMenu = new QMenu(settingsButton);
    settingsButton->setMenu(settingsMenu);
    heading->addWidget(settingsButton);
    root->addLayout(heading);
    sourceLabel = new QLabel(q);
    sourceLabel->setWordWrap(true);
    sourceLabel->setProperty("constructionMuted", true);

    auto makeDialog = [this](const QString& title, const QString& objectName) {
        auto* dialog = new QDialog(q);
        dialog->setWindowTitle(title);
        dialog->setObjectName(objectName);
        dialog->resize(gt::ui::dp(800), gt::ui::dp(560));
        new QVBoxLayout(dialog);
        return dialog;
    };
    auto finishDialog = [](QDialog* dialog, bool readOnly = false) {
        auto* buttons = new QDialogButtonBox(readOnly ? QDialogButtonBox::Close : QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dialog);
        buttons->setObjectName(QStringLiteral("constructionDialogButtons"));
        if (!readOnly) {
            buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "确定"));
            buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
        }
        QObject::connect(buttons, &QDialogButtonBox::accepted, dialog, &QDialog::accept);
        QObject::connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
        dialog->layout()->addWidget(buttons);
    };
    initialSearch = new QLineEdit(q);
    initialSearch->hide();
    initial = table({QStringLiteral("已安装"), QStringLiteral("构件标识与名称")}, q);
    initial->hide();

    // Keep the stage data editor hidden; installation/removal are edited
    // directly in the graphical chooser, without an intermediate window.
    activation = table({QStringLiteral("构件"), QStringLiteral("操作"), QStringLiteral("安装方式"), QStringLiteral("长度增量 (m)")}, q);
    activation->setColumnHidden(3, true);
    activation->hide();

    tensionDialog = makeDialog(QStringLiteral("阶段张拉与提升"), QStringLiteral("constructionTensionDialog"));
    auto* tensionLayout = qobject_cast<QVBoxLayout*>(tensionDialog->layout());
    auto* tensionSteps = new QFormLayout;
    substeps = new QSpinBox(tensionDialog);
    substeps->setRange(1, 10000); substeps->setValue(10); substeps->setKeyboardTracking(false);
    substeps->setToolTip(QCoreApplication::translate("CGCS", "张拉与支座提升的计算子步"));
    tensionSteps->addRow(QCoreApplication::translate("CGCS", "张拉 / 提升子步"), substeps);
    tensionLayout->addLayout(tensionSteps);
    operationTabs = new QTabWidget(tensionDialog);
    for (int kind = 1; kind <= 2; ++kind) {
        auto* page = new QWidget(operationTabs);
        auto* layout = new QVBoxLayout(page);
        auto* view = kind == 1 ? (lengths = table({QStringLiteral("索 / 杆"), QStringLiteral("控制方式"), QStringLiteral("目标值 / 增量")}, page))
                               : (supports = table({QStringLiteral("支座"), QStringLiteral("ΔX (m)"), QStringLiteral("ΔY (m)"), QStringLiteral("ΔZ (m)")}, page));
        layout->addWidget(view, 1);
        auto* actions = new QHBoxLayout;
        auto* add = new QPushButton(kind == 1 ? QCoreApplication::translate("CGCS", "点选索杆 / 分组…") : QCoreApplication::translate("CGCS", "添加…"), page);
        auto* remove = new QPushButton(QCoreApplication::translate("CGCS", "删除所选"), page);
        add->setObjectName(kind == 1 ? QStringLiteral("constructionAddLineChange") : QStringLiteral("constructionAddSupportChange"));
        remove->setObjectName(kind == 1 ? QStringLiteral("constructionRemoveLineChange") : QStringLiteral("constructionRemoveSupportChange"));
        actions->addWidget(add); actions->addWidget(remove); actions->addStretch();
        layout->addLayout(actions);
        QObject::connect(add, &QPushButton::clicked, q, [this, kind]() { addRows(kind); });
        QObject::connect(remove, &QPushButton::clicked, q, [this, kind]() { removeRows(kind); });
        operationTabs->addTab(page, kind == 1 ? QCoreApplication::translate("CGCS", "索杆张拉") : QCoreApplication::translate("CGCS", "支座提升"));
    }
    tensionLayout->addWidget(operationTabs, 1);
    finishDialog(tensionDialog);

    solverDialog = makeDialog(QStringLiteral("高级求解设置"), QStringLiteral("constructionSolverDialog"));
    solverDialog->resize(gt::ui::dp(440), gt::ui::dp(250));
    auto* solverForm = new QFormLayout;
    maxIterations = new QSpinBox(solverDialog);
    maxIterations->setRange(1, 1000000); maxIterations->setKeyboardTracking(false);
    autoTolerance = new QCheckBox(QCoreApplication::translate("CGCS", "自动残差容差"), solverDialog);
    tolerance = realSpin(1e-6, solverDialog, 1e-12); tolerance->setDecimals(12); tolerance->setMinimum(1e-12);
    solverForm->addRow(QCoreApplication::translate("CGCS", "最大迭代次数"), maxIterations);
    solverForm->addRow(autoTolerance);
    solverForm->addRow(QCoreApplication::translate("CGCS", "残差容差"), tolerance);
    qobject_cast<QVBoxLayout*>(solverDialog->layout())->addLayout(solverForm);
    finishDialog(solverDialog);

    resultsDialog = makeDialog(QStringLiteral("当前帧结果明细"), QStringLiteral("constructionResultsDialog"));
    auto* resultsLayout = qobject_cast<QVBoxLayout*>(resultsDialog->layout());
    resultSearch = new QLineEdit(resultsDialog);
    resultSearch->setPlaceholderText(QCoreApplication::translate("CGCS", "搜索节点编号、element:编号 或 beam:编号"));
    resultsLayout->addWidget(resultSearch);
    auto* resultsTabs = new QTabWidget(resultsDialog);
    displacements = table({QStringLiteral("节点"), QStringLiteral("Ux (m)"), QStringLiteral("Uy (m)"), QStringLiteral("Uz (m)"), QStringLiteral("|u| (m)")}, resultsTabs);
    forces = table({QStringLiteral("构件"), QStringLiteral("分量"), QStringLiteral("结果"), QStringLiteral("单位")}, resultsTabs);
    resultsTabs->addTab(displacements, QCoreApplication::translate("CGCS", "节点位移（相对施工基准）"));
    resultsTabs->addTab(forces, QCoreApplication::translate("CGCS", "构件内力"));
    resultsLayout->addWidget(resultsTabs, 1);
    finishDialog(resultsDialog, true);

    auto addSettingRow = [](QWidget* parent, QVBoxLayout* layout, const QString& title,
                            const QString& objectName, QLabel*& summary) {
        auto* card = new QFrame(parent);
        card->setProperty("constructionCard", true);
        auto* row = new QHBoxLayout(card);
        row->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
        row->setSpacing(gt::ui::dp(10));
        auto* text = new QVBoxLayout;
        text->setSpacing(gt::ui::dp(4));
        auto* label = new QLabel(title, card);
        label->setProperty("constructionSection", true);
        text->addWidget(label);
        summary = new QLabel(card);
        summary->setProperty("constructionMuted", true);
        summary->setWordWrap(true);
        text->addWidget(summary);
        row->addLayout(text, 1);
        auto* button = new QPushButton(QCoreApplication::translate("CGCS", "设置"), card);
        button->setObjectName(objectName);
        button->setToolTip(title);
        row->addWidget(button);
        layout->addWidget(card);
        return button;
    };
    auto sectionTitle = [](const QString& text, QWidget* parent) {
        auto* label = new QLabel(text, parent);
        label->setFont(gt::ui::scaledFont(13, true));
        label->setProperty("constructionSection", true);
        return label;
    };
    auto hint = [](const QString& text, QWidget* parent) {
        auto* label = new QLabel(text, parent);
        label->setProperty("constructionMuted", true);
        label->setWordWrap(true);
        return label;
    };
    auto* split = new QSplitter(Qt::Horizontal, q);
    split->setChildrenCollapsible(false);
    root->addWidget(split, 1);
    editor = new QWidget(split);
    editor->setObjectName(QStringLiteral("constructionEditor"));
    editor->setMaximumWidth(gt::ui::dp(360));
    editor->setMinimumWidth(gt::ui::dp(285));
    auto* left = new QVBoxLayout(editor);
    left->setContentsMargins(0, gt::ui::dp(4), gt::ui::dp(12), 0);
    left->setSpacing(gt::ui::dp(10));
    sourceLabel->hide();
    auto* stageHeading = new QHBoxLayout;
    stageHeading->setSpacing(gt::ui::dp(4));
    stageHeading->addWidget(sectionTitle(QStringLiteral("施工顺序"), editor), 1);
    auto* stageTools = new QWidget(editor);
    stageTools->setObjectName(QStringLiteral("constructionStageToolbar"));
    auto* stageIcons = new QHBoxLayout(stageTools);
    stageIcons->setContentsMargins(0, 0, 0, 0);
    stageIcons->setSpacing(gt::ui::dp(2));
    stageHeading->addWidget(stageTools);
    left->addLayout(stageHeading);

    stages = new QListWidget(editor);
    stages->setObjectName(QStringLiteral("constructionStageList"));
    stages->setMinimumHeight(gt::ui::dp(100));
    stages->setMaximumHeight(gt::ui::dp(210));
    stages->setWordWrap(true);
    left->addWidget(stages, 1);
    const QStringList stageLabels{QStringLiteral("新增阶段"), QStringLiteral("复制阶段"), QStringLiteral("删除阶段"), QStringLiteral("上移阶段"), QStringLiteral("下移阶段")};
    const QStringList stageIconKeys{QStringLiteral("plus"), QStringLiteral("copy"), QStringLiteral("delete"), QStringLiteral("move_up"), QStringLiteral("move_down")};
    for (int action : {3, 4, 0, 2}) {
        auto* button = new QPushButton(stageLabels[action], editor);
        stageIcons->addWidget(button);
        button->setObjectName(QStringList{QStringLiteral("constructionAddStage"), QStringLiteral("constructionCopyStage"), QStringLiteral("constructionDeleteStage"), QStringLiteral("constructionMoveStageUp"), QStringLiteral("constructionMoveStageDown")}[action]);
        button->setIcon(gt::ui::cgcsIcon(stageIconKeys[action]));
        button->setToolTip(stageLabels[action]);
        button->setAccessibleName(stageLabels[action]);
        button->setText(QString());
        button->setProperty("constructionStageIcon", true);
        button->setFixedSize(gt::ui::dp(26), gt::ui::dp(26));
        button->setIconSize(QSize(gt::ui::dp(18), gt::ui::dp(18)));
        button->setCursor(Qt::PointingHandCursor);
        QObject::connect(button, &QPushButton::clicked, q, [this, action]() {
            captureStage();
            auto values = settings.value(QStringLiteral("stages")).toArray();
            int index = stageIndex;
            if (action == 0) { values.append(defaultStage(values.size() + 1)); index = values.size() - 1; }
            else if (index >= 0 && index < values.size()) {
                if (action == 2) { values.removeAt(index); index = std::min(index, static_cast<int>(values.size()) - 1); }
                else { const int other = index + (action == 3 ? -1 : 1); if (other < 0 || other >= values.size()) return; const auto copy = values.at(index); values[index] = values.at(other); values[other] = copy; index = other; }
            } else return;
            settings[QStringLiteral("stages")] = values; stageIndex = index; loadWidgets(); changed();
        });
    }
    initialPage = new QWidget(editor);
    auto* initialPageLayout = new QVBoxLayout(initialPage);
    initialPageLayout->setContentsMargins(0, gt::ui::dp(4), 0, 0);
    initialPageLayout->setSpacing(gt::ui::dp(12));
    auto* initialButton = addSettingRow(initialPage, initialPageLayout, QStringLiteral("基础单元"),
        QStringLiteral("constructionEditInitial"), initialMembersSummary);
    auto* initialLoads = addSettingRow(initialPage, initialPageLayout, QStringLiteral("初始荷载"),
        QStringLiteral("constructionEditInitialLoads"), initialLoadsSummary);
    left->addWidget(initialPage);
    stageEditor = new QWidget(editor);
    auto* stageLayout = new QVBoxLayout(stageEditor);
    stageLayout->setContentsMargins(0, gt::ui::dp(4), 0, 0);
    stageLayout->setSpacing(gt::ui::dp(10));
    auto* stageForm = new QFormLayout;
    stageForm->setVerticalSpacing(gt::ui::dp(8));
    stageName = new QLineEdit(stageEditor);

    stageForm->addRow(QCoreApplication::translate("CGCS", "阶段名称"), stageName);

    stageLayout->addLayout(stageForm);
    auto* operations = new QWidget(stageEditor);
    operations->setObjectName(QStringLiteral("constructionStageOperations"));
    auto* operationsLayout = new QVBoxLayout(operations);
    operationsLayout->setContentsMargins(0, 0, 0, 0);
    operationsLayout->setSpacing(gt::ui::dp(10));
    installButton = addSettingRow(operations, operationsLayout, QStringLiteral("安装"),
        QStringLiteral("constructionEditInstall"), installSummary);
    removeButton = addSettingRow(operations, operationsLayout, QStringLiteral("拆除"),
        QStringLiteral("constructionEditRemove"), removeSummary);
    tensionButton = addSettingRow(operations, operationsLayout, QStringLiteral("张拉与提升"),
        QStringLiteral("constructionEditTension"), tensionSummary);
    stageLayout->addWidget(operations);
    stageLayout->addSpacing(gt::ui::dp(8));
    auto* loadConditions = new QWidget(stageEditor);
    loadConditions->setObjectName(QStringLiteral("constructionStageLoadConditions"));
    auto* loadLayout = new QVBoxLayout(loadConditions);
    loadLayout->setContentsMargins(0, 0, 0, 0);
    loadLayout->setSpacing(gt::ui::dp(8));
    auto* separator = new QFrame(loadConditions);
    separator->setFrameShape(QFrame::HLine);
    loadLayout->addWidget(separator);
    auto* loadHeading = new QHBoxLayout;
    loadHeading->addWidget(sectionTitle(QStringLiteral("阶段荷载"), loadConditions), 1);
    loadsButton = new QPushButton(QCoreApplication::translate("CGCS", "设置"), loadConditions);
    loadsButton->setObjectName(QStringLiteral("constructionEditStageLoads"));
    loadHeading->addWidget(loadsButton);
    loadLayout->addLayout(loadHeading);
    loadSummary = hint(QString(), loadConditions);
    loadLayout->addWidget(loadSummary);
    stageLayout->addWidget(loadConditions);

    left->addWidget(stageEditor);

    left->addStretch();
    solverButton = new QPushButton(QCoreApplication::translate("CGCS", "高级求解设置"), q);
    solverButton->setObjectName(QStringLiteral("constructionEditSolver"));
    solverButton->hide();
    auto* solverAction = settingsMenu->addAction(QCoreApplication::translate("CGCS", "高级求解设置…"));
    QObject::connect(solverAction, &QAction::triggered, solverButton, &QPushButton::click);
    settingsMenu->addSeparator();
    auto* resetAction = settingsMenu->addAction(QCoreApplication::translate("CGCS", "以当前模型重建基准"));
    QObject::connect(resetAction, &QAction::triggered, reset, &QPushButton::click);
    QObject::connect(settingsMenu, &QMenu::aboutToShow, q, [this, solverAction, resetAction]() {
        solverAction->setEnabled(solverButton->isEnabled());
        resetAction->setEnabled(reset->isEnabled());
    });
    QObject::connect(initialButton, &QPushButton::clicked, q, [this]() { editFoundationMembers(); });
    QObject::connect(initialLoads, &QPushButton::clicked, q, [this]() { editLoads(true); });
    QObject::connect(installButton, &QPushButton::clicked, q, [this]() { editMemberOperation(true); });
    QObject::connect(removeButton, &QPushButton::clicked, q, [this]() { editMemberOperation(false); });
    QObject::connect(tensionButton, &QPushButton::clicked, q, [this]() { editDialog(tensionDialog); });
    QObject::connect(loadsButton, &QPushButton::clicked, q, [this]() { editLoads(false); });
    QObject::connect(solverButton, &QPushButton::clicked, q, [this]() { editDialog(solverDialog); });

    auto* right = new QWidget(split);
    auto* rightLayout = new QVBoxLayout(right);
    rightLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(4), 0, 0);
    rightLayout->setSpacing(gt::ui::dp(9));
    workspaceMode = new QComboBox(right);
    workspaceMode->setObjectName(QStringLiteral("constructionWorkspaceMode"));
    workspaceMode->addItems({QStringLiteral("阶段示意"), QStringLiteral("计算结果")});
    workspaceMode->hide();
    viewMode = new QComboBox(right);
    viewMode->addItems({QStringLiteral("施工构形"), QStringLiteral("位移 |u| (m)"), QStringLiteral("构件轴力 (N)")});
    viewMode->hide();
    auto* viewPreset = new QComboBox(right);
    viewPreset->setObjectName(QStringLiteral("constructionViewPreset"));
    viewPreset->addItems({QStringLiteral("轴测"), QStringLiteral("俯视"), QStringLiteral("正视")});
    viewPreset->hide();
    QObject::connect(viewPreset, &QComboBox::activated, q, [this](int id) {
        viewport->setViewPreset(static_cast<SceneViewportWidget::ViewPreset>(id)); fitAllFrames();
    });
    auto* fit = new QPushButton(right);
    fit->setObjectName(QStringLiteral("constructionFitView"));
    QObject::connect(fit, &QPushButton::clicked, q, [this]() { fitAllFrames(); });
    auto* presetButton = new QPushButton(right);
    presetButton->setObjectName(QStringLiteral("constructionViewPresetButton"));
    auto* presetMenu = new QMenu(presetButton);
    auto* presets = new QActionGroup(presetMenu);
    presets->setExclusive(true);
    presetButton->setMenu(presetMenu);
    for (int preset = 0; preset < viewPreset->count(); ++preset) {
        auto* action = presetMenu->addAction(viewPreset->itemText(preset));
        action->setCheckable(true);
        action->setChecked(preset == 0);
        presets->addAction(action);
        QObject::connect(action, &QAction::triggered, q, [viewPreset, preset]() {
            viewPreset->setCurrentIndex(preset);
            emit viewPreset->activated(preset);
        });
    }
    auto* displayButton = new QPushButton(right);
    displayButton->setObjectName(QStringLiteral("constructionDisplaySettings"));
    auto* displayMenu = new QMenu(displayButton);
    displayButton->setMenu(displayMenu);
    auto* resultViews = new QActionGroup(displayMenu);
    resultViews->setExclusive(true);
    for (int view = 0; view < 4; ++view) {
        auto* action = displayMenu->addAction(view == 0 ? QCoreApplication::translate("CGCS", "阶段示意") : viewMode->itemText(view - 1));
        action->setObjectName(QStringLiteral("constructionResultView%1").arg(view));
        action->setCheckable(true);
        resultViews->addAction(action);
        resultViewActions.push_back(action);
        QObject::connect(action, &QAction::triggered, q, [this, view]() {
            if (view > 0) viewMode->setCurrentIndex(view - 1);
            workspaceMode->setCurrentIndex(view == 0 ? 0 : 1);
            updateResultControls();
            previewFrame(frameSlider->value());
        });
    }
    displayMenu->addSeparator();
    auto* showIds = displayMenu->addAction(QCoreApplication::translate("CGCS", "显示编号"));
    showIds->setCheckable(true);
    auto* showLoads = displayMenu->addAction(QCoreApplication::translate("CGCS", "显示荷载"));
    showLoads->setObjectName(QStringLiteral("constructionShowLoads"));
    showLoads->setCheckable(true);
    showLoads->setChecked(true);
    selectionControls = new QWidget(right);
    selectionControls->setObjectName(QStringLiteral("constructionSelectionBar"));
    auto* selectionRow = new QHBoxLayout(selectionControls); selectionRow->setContentsMargins(0, 0, 0, 0);
    pickMembers = new QPushButton(QCoreApplication::translate("CGCS", "点选构件"), right);
    pickMembers->setObjectName(QStringLiteral("constructionPickResult")); pickMembers->setCheckable(true); pickMembers->setChecked(true);
    pickMembers->hide();
    auto* picking = displayMenu->addAction(QCoreApplication::translate("CGCS", "点选构件"));
    picking->setCheckable(true); picking->setChecked(true);
    QObject::connect(picking, &QAction::toggled, pickMembers, &QPushButton::setChecked);
    multiSelect = new QCheckBox(QCoreApplication::translate("CGCS", "多选"), right); multiSelect->setChecked(true);
    multiSelect->setObjectName(QStringLiteral("constructionMultiSelect")); multiSelect->hide();
    auto* multiple = displayMenu->addAction(QCoreApplication::translate("CGCS", "连续多选"));
    multiple->setCheckable(true); multiple->setChecked(true);
    QObject::connect(multiple, &QAction::toggled, multiSelect, &QCheckBox::setChecked);
    selectionSummary = new QLabel(selectionControls); selectionRow->addWidget(selectionSummary);
    auto* clear = new QPushButton(QCoreApplication::translate("CGCS", "清空选择"), selectionControls); clear->setObjectName(QStringLiteral("constructionClearSelection"));
    selectionRow->addWidget(clear);
    selectionRow->addStretch();
    for (int kind = 0; kind < 3; ++kind) {
        auto* button = new QPushButton(QStringList{QStringLiteral("安装"), QStringLiteral("拆除"), QStringLiteral("张拉")}[kind], selectionControls);
        button->setObjectName(QStringList{QStringLiteral("constructionSelectedActivate"), QStringLiteral("constructionSelectedDeactivate"), QStringLiteral("constructionSelectedTension")}[kind]);
        selectionRow->addWidget(button);
        QObject::connect(button, &QPushButton::clicked, q, [this, kind]() { addSelectedMembers(kind); });
    }
    rightLayout->addWidget(selectionControls);
    viewport = new SceneViewportWidget(right);
    viewport->setMinimumSize(gt::ui::dp(350), gt::ui::dp(300));
    viewport->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    rightLayout->addWidget(viewport, 1);
    auto* viewportTools = new QFrame(viewport);
    viewportTools->setObjectName(QStringLiteral("constructionViewportToolbar"));
    viewportTools->setStyleSheet(QStringLiteral(
        "QFrame#constructionViewportToolbar { background: #202730; border: 1px solid #35414e; border-radius: 6px; }"
        "QPushButton { background: transparent; border: none; border-radius: 4px; padding: 0; min-width: 0; min-height: 0; }"
        "QPushButton:hover { background: #35414e; } QPushButton:pressed { background: #24364e; }"
        "QPushButton::menu-indicator { image: none; width: 0; }"));
    auto* toolLayout = new QHBoxLayout(viewportTools);
    toolLayout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(4), gt::ui::dp(4), gt::ui::dp(4));
    toolLayout->setSpacing(gt::ui::dp(2));
    resultCurves = new QPushButton(viewportTools);
    resultCurves->setObjectName(QStringLiteral("constructionResultCurves"));
    QObject::connect(resultCurves, &QPushButton::clicked, q, [this]() {
        if (running || result.frames.empty()) return;
        setPlaying(false);
        const QString member = workspaceMode->currentIndex() == 0 && selectedMembers.size() == 1
            ? *selectedMembers.cbegin() : queriedMember;
        ConstructionMemberCurveDialog curves(baseline, result, member, frameSlider->value(), [this](int frame) {
            workspaceMode->setCurrentIndex(1);
            frameSlider->setValue(frame);
            previewFrame(frame);
        }, q);
        curves.exec();
    });
    for (const auto& entry : {std::pair<QPushButton*, QString>{presetButton, QStringLiteral("view_cube")},
                            {fit, QStringLiteral("fit_view")}, {displayButton, QStringLiteral("display_eye")},
                            {resultCurves, QStringLiteral("construction_curve")}}) {
        auto* button = entry.first;
        button->setParent(viewportTools);
        button->setFixedSize(gt::ui::dp(28), gt::ui::dp(28));
        button->setIconSize(QSize(gt::ui::dp(20), gt::ui::dp(20)));
        button->setIcon(gt::ui::cgcsIcon(entry.second));
        button->setToolTip(button == presetButton ? QCoreApplication::translate("CGCS", "视角") : button == fit ? QCoreApplication::translate("CGCS", "适配视图")
            : button == resultCurves ? QCoreApplication::translate("CGCS", "响应曲线 · 单元内力 / 节点位移") : QCoreApplication::translate("CGCS", "显示设置 / 结果云图"));
        button->setAccessibleName(button->toolTip());
        toolLayout->addWidget(button);
    }
    auto* overlay = new QGridLayout(viewport);
    overlay->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12));
    overlay->addWidget(viewportTools, 0, 0, Qt::AlignTop | Qt::AlignLeft);
    overlay->setRowStretch(0, 1);
    overlay->setColumnStretch(0, 1);

    playbackControls = new QWidget(right);
    playbackControls->setObjectName(QStringLiteral("constructionPlayback"));
    auto* playbackLayout = new QVBoxLayout(playbackControls);
    playbackLayout->setContentsMargins(0, 0, 0, 0);
    playbackLayout->setSpacing(gt::ui::dp(6));
    frameLabel = new QLabel(playbackControls);
    frameLabel->setWordWrap(true);
    playbackLayout->addWidget(frameLabel);
    auto* playback = new QHBoxLayout;
    play = new QPushButton(QCoreApplication::translate("CGCS", "播放"), playbackControls);
    auto* previous = new QPushButton(QStringLiteral("◀"), playbackControls);
    auto* next = new QPushButton(QStringLiteral("▶"), playbackControls);
    previous->setMaximumWidth(gt::ui::dp(34)); next->setMaximumWidth(gt::ui::dp(34));
    previous->setToolTip(QCoreApplication::translate("CGCS", "上一帧")); next->setToolTip(QCoreApplication::translate("CGCS", "下一帧"));
    frameSlider = new QSlider(Qt::Horizontal, playbackControls); frameSlider->setRange(0, 0);
    frameSlider->setToolTip(QCoreApplication::translate("CGCS", "拖动查看施工过程"));
    speed = new QComboBox(playbackControls);
    for (double rate : {0.25, 0.5, 1.0, 2.0, 4.0}) speed->addItem(QStringLiteral("%1×").arg(rate), rate);
    speed->setCurrentIndex(2); speed->setToolTip(QCoreApplication::translate("CGCS", "播放速度"));
    resultDetails = new QPushButton(playbackControls);
    resultDetails->setObjectName(QStringLiteral("constructionResultDetails"));
    resultDetails->setIcon(gt::ui::cgcsIcon(QStringLiteral("result_table")));
    resultDetails->setToolTip(QCoreApplication::translate("CGCS", "查看结果明细"));
    resultDetails->setAccessibleName(resultDetails->toolTip());
    resultDetails->setMaximumWidth(gt::ui::dp(34));
    playback->addWidget(resultDetails);
    playback->addWidget(play); playback->addWidget(previous); playback->addWidget(frameSlider, 1); playback->addWidget(next); playback->addWidget(speed);
    playbackLayout->addLayout(playback);
    rightLayout->addWidget(playbackControls);
    queryLabel = new QLabel(right); queryLabel->setObjectName(QStringLiteral("constructionQuerySummary")); queryLabel->setWordWrap(true); rightLayout->addWidget(queryLabel);
    split->setStretchFactor(0, 0); split->setStretchFactor(1, 1); split->setSizes({gt::ui::dp(330), gt::ui::dp(900)});
    auto* bottom = new QHBoxLayout;
    status = new QLabel(q);
    status->setProperty("constructionMuted", true);
    status->setWordWrap(true); bottom->addWidget(status, 1);
    progress = new QProgressBar(q); progress->setMaximumWidth(gt::ui::dp(150)); progress->setValue(0); bottom->addWidget(progress);
    run = new QPushButton(QCoreApplication::translate("CGCS", "开始模拟"), q);
    run->setProperty("constructionPrimary", true);
    stop = new QPushButton(QCoreApplication::translate("CGCS", "停止计算"), q); stop->setEnabled(false);
    bottom->addWidget(run); bottom->addWidget(stop);
    root->addLayout(bottom);
    timer = new QTimer(q);
    QObject::connect(timer, &QTimer::timeout, q, [this]() { if (frameSlider->value() >= frameSlider->maximum()) { setPlaying(false); return; } frameSlider->setValue(frameSlider->value() + 1); });
    QObject::connect(run, &QPushButton::clicked, q, [this]() { startRun(); });
    QObject::connect(stop, &QPushButton::clicked, q, [this]() { cancel.store(true); stop->setEnabled(false); status->setText(QCoreApplication::translate("CGCS", "正在取消，等待当前求解安全结束…")); });
    QObject::connect(reset, &QPushButton::clicked, q, [this]() { resetBaseline(); });
    QObject::connect(play, &QPushButton::clicked, q, [this]() { setPlaying(!timer->isActive()); });
    QObject::connect(previous, &QPushButton::clicked, q, [this]() { if (result.frames.empty()) return; setPlaying(false); workspaceMode->setCurrentIndex(1); frameSlider->setValue(frameSlider->value() - 1); });
    QObject::connect(next, &QPushButton::clicked, q, [this]() { if (result.frames.empty()) return; setPlaying(false); workspaceMode->setCurrentIndex(1); frameSlider->setValue(frameSlider->value() + 1); });
    QObject::connect(frameSlider, &QSlider::valueChanged, q, [this](int value) { if (!loading) previewFrame(value); });
    QObject::connect(speed, &QComboBox::currentIndexChanged, q, [this]() { if (timer->isActive()) timer->setInterval(std::max(20, static_cast<int>(200.0 / speed->currentData().toDouble()))); });
    QObject::connect(viewMode, &QComboBox::currentIndexChanged, q, [this]() { if (!loading) previewFrame(frameSlider->value()); });
    QObject::connect(workspaceMode, &QComboBox::currentIndexChanged, q, [this](int mode) {
        if (loading) return;
        if (mode == 1 && result.frames.empty()) {
            const QSignalBlocker blocker(workspaceMode);
            workspaceMode->setCurrentIndex(0);
        }
        setPlaying(false); updateResultControls();
        if (workspaceMode->currentIndex() == 0 || result.frames.empty()) initialPreview(); else previewFrame(frameSlider->value());
        updateSelection();
    });
    QObject::connect(pickMembers, &QPushButton::toggled, q, [this]() { updateSelection(); });
    QObject::connect(clear, &QPushButton::clicked, q, [this]() { selectedMembers.clear(); updateSelection(); });
    QObject::connect(resultDetails, &QPushButton::clicked, q, [this]() { if (result.frames.empty()) return; setPlaying(false); workspaceMode->setCurrentIndex(1); previewFrame(frameSlider->value()); resultsDialog->exec(); });
    QObject::connect(showIds, &QAction::toggled, q, [this](bool checked) { auto options = viewport->displayOptions(); options.showIds = checked; viewport->setDisplayOptions(options); });
    QObject::connect(showLoads, &QAction::toggled, q, [this](bool checked) { auto options = viewport->displayOptions(); options.showLoads = checked; viewport->setDisplayOptions(options); });
    QObject::connect(initialSearch, &QLineEdit::textChanged, q, [this](const QString& query) { filterRows(initial, query); });
    QObject::connect(resultSearch, &QLineEdit::textChanged, q, [this](const QString& query) { filterRows(displacements, query); filterRows(forces, query); });
    QObject::connect(initial, &QTableWidget::itemChanged, q, [this]() {
        if (loading) return;
        QJsonArray inactive;
        for (int row = 0; row < initial->rowCount(); ++row) if (initial->item(row, 0)->checkState() != Qt::Checked) inactive.append(initial->item(row, 0)->data(Qt::UserRole).toString());
        settings[QStringLiteral("initialInactive")] = inactive; changed();
    });
    QObject::connect(stages, &QListWidget::currentRowChanged, q, [this](int index) {
        if (loading) return;
        captureStage();
        selectedMembers.clear();
        setPlaying(false);
        loadStage(index - 1);
        updateSummaries(); updateResultControls();
        if (workspaceMode->currentIndex() == 1) {
            int lastFrame = -1;
            for (int frame = 0; frame < static_cast<int>(result.frames.size()); ++frame)
                if (result.frames[frame].stageIndex == stageIndex) lastFrame = frame;
            if (lastFrame >= 0) {
                queriedMember.clear();
                frameSlider->setValue(lastFrame);
                previewFrame(lastFrame);
                return;
            }
            // Uncomputed stages still remain selectable and editable.
            const QSignalBlocker blocker(workspaceMode);
            workspaceMode->setCurrentIndex(0);
            updateResultControls();
        }
        initialPreview();
    });
    QObject::connect(stageName, &QLineEdit::textEdited, q, [this]() { if (!loading) { captureStage(); changed(); } });
    QObject::connect(substeps, &QSpinBox::valueChanged, q, [this]() { if (!loading) { captureStage(); changed(); } });
    QObject::connect(name, &QLineEdit::textEdited, q, [this]() { if (!loading) { settings[QStringLiteral("name")] = name->text(); changed(); } });
    auto updateSolver = [this]() {
        if (loading) return;
        settings[QStringLiteral("solver")] = QJsonObject{{QStringLiteral("maxIterations"), maxIterations->value()}, {QStringLiteral("residualTolerance"), tolerance->value()}, {QStringLiteral("autoResidualTolerance"), autoTolerance->isChecked()}};
        tolerance->setEnabled(!autoTolerance->isChecked()); changed();
    };
    QObject::connect(autoTolerance, &QCheckBox::toggled, q, updateSolver);
    QObject::connect(maxIterations, &QSpinBox::valueChanged, q, updateSolver);
    QObject::connect(tolerance, &QDoubleSpinBox::valueChanged, q, updateSolver);
    for (auto* view : {initial, activation, lengths, supports, forces})
        QObject::connect(view, &QTableWidget::itemSelectionChanged, q, [this, view]() { highlightSelection(view); });
    QObject::connect(displacements, &QTableWidget::itemSelectionChanged, q, [this]() {
        if (loading) return;
        QVector<int> ids;
        for (const auto& row : displacements->selectionModel()->selectedRows()) if (displacements->item(row.row(), 0)) ids.push_back(displacements->item(row.row(), 0)->text().toInt());
        if (!ids.isEmpty()) queryMember(QStringLiteral("node:%1").arg(ids.front()));
        else viewport->setDisplaySelection({}, {}, {});
    });
    QObject::connect(viewport, &SceneViewportWidget::subnodePicked, q, [this](int id) {
        if (!running && !result.frames.empty() && baseline.findSubnode(id)) {
            selectedMembers.clear();
            queryMember(QStringLiteral("node:%1").arg(id));
            updateSelection();
        }
    });
    QObject::connect(viewport, &SceneViewportWidget::elementPicked, q, [this](int id) { selectMember(QStringLiteral("element:%1").arg(id)); });
    QObject::connect(viewport, &SceneViewportWidget::beamElementPicked, q, [this](int id) { selectMember(QStringLiteral("beam:%1").arg(id)); });
    QObject::connect(viewport, &SceneViewportWidget::boxSelectionRequested, q,
        [this](const QVector<int>&, const QVector<int>& elements, const QVector<int>&, const QVector<int>&, const QVector<int>&, const QVector<int>& beams, Qt::KeyboardModifiers modifiers, bool) {
            if (running || workspaceMode->currentIndex() != 0) return;
            queriedMember.clear();
            if (!(modifiers & (Qt::ControlModifier | Qt::ShiftModifier))) selectedMembers.clear();
            for (int id : elements) if (baseline.findElement(id)) selectedMembers.insert(QStringLiteral("element:%1").arg(id));
            for (int id : beams) if (baseline.findBeamElement(id)) selectedMembers.insert(QStringLiteral("beam:%1").arg(id));
            updateSelection();
        });
    // Enter in a numeric field commits the edit; it must not invoke a nearby reset/action button.
    for (auto* button : q->findChildren<QPushButton*>()) { button->setAutoDefault(false); button->setDefault(false); }
    updateResultControls();
    updateSelection();
}

void ConstructionSimulationDialog::Impl::loadWidgets() {
    loading = true;
    sourceLabel->setText(QCoreApplication::translate("CGCS", "基准：%1%2  ·  %3 个单元 / %4 根梁")
        .arg(baselineName.isEmpty() ? QCoreApplication::translate("CGCS", "当前工程模型") : baselineName,
             restored ? QCoreApplication::translate("CGCS", "（已保存）") : QCoreApplication::translate("CGCS", "（新建）"))
        .arg(baseline.elements().size()).arg(baseline.beamElements().size()));
    name->setText(settings.value(QStringLiteral("name")).toString(QCoreApplication::translate("CGCS", "施工过程")));
    const auto solver = settings.value(QStringLiteral("solver")).toObject();
    maxIterations->setValue(solver.value(QStringLiteral("maxIterations")).toInt(1000));
    tolerance->setValue(solver.value(QStringLiteral("residualTolerance")).toDouble(1e-6));
    autoTolerance->setChecked(solver.value(QStringLiteral("autoResidualTolerance")).toBool(true));
    tolerance->setEnabled(!autoTolerance->isChecked());
    QSet<QString> inactive;
    for (const auto& key : settings.value(QStringLiteral("initialInactive")).toArray()) inactive.insert(key.toString());
    const auto options = choices(0);
    initial->setRowCount(options.size());
    for (int row = 0; row < options.size(); ++row) {
        auto* checked = cell(QString());
        checked->setFlags(checked->flags() | Qt::ItemIsUserCheckable);
        checked->setData(Qt::UserRole, options[row].key);
        checked->setCheckState(inactive.contains(options[row].key) ? Qt::Unchecked : Qt::Checked);
        initial->setItem(row, 0, checked);
        initial->setItem(row, 1, cell(options[row].label));
    }
    filterRows(initial, initialSearch->text());
    const auto values = settings.value(QStringLiteral("stages")).toArray();
    stages->clear();
    stages->addItem(QCoreApplication::translate("CGCS", "1  初始状态"));
    stages->item(0)->setToolTip(QCoreApplication::translate("CGCS", "固定第一步：设置已安装的基础单元及初始荷载"));
    for (int index = 0; index < values.size(); ++index) stages->addItem(stageListText(index, values[index].toObject()));
    stageIndex = values.isEmpty() ? -1 : std::clamp(stageIndex, -1, static_cast<int>(values.size()) - 1);
    stages->setCurrentRow(stageIndex + 1);
    loadStage(stageIndex);
    loading = false;
    updateSummaries();
}

void ConstructionSimulationDialog::Impl::loadStage(int index) {
    const bool wasLoading = loading;
    loading = true;
    stageIndex = index;
    const auto values = settings.value(QStringLiteral("stages")).toArray();
    stageEditor->setEnabled(index >= 0 && index < values.size());
    activation->setRowCount(0); lengths->setRowCount(0); supports->setRowCount(0);
    if (index < 0 || index >= values.size()) {
        stageName->clear();
        loading = wasLoading;
        return;
    }
    const auto stage = values[index].toObject();
    stageName->setText(stage.value(QStringLiteral("name")).toString());
    substeps->setValue(stage.value(QStringLiteral("substeps")).toInt(1));
    const auto acts = stage.value(QStringLiteral("activation")).toArray();
    const auto inactive = inactiveBeforeStage();
    activation->setRowCount(acts.size());
    for (int row = 0; row < acts.size(); ++row) {
        const auto operation = acts[row].toObject();
        const auto key = operation.value(QStringLiteral("key")).toString();
        auto* identity = cell(key);
        identity->setData(Qt::UserRole, key);
        identity->setToolTip(memberLabel(key));
        activation->setItem(row, 0, identity);
        auto* active = new QComboBox(activation);
        active->addItem(QCoreApplication::translate("CGCS", "安装"), true);
        active->addItem(QCoreApplication::translate("CGCS", "拆除"), false);
        const bool canInstall = inactive.contains(key);
        auto* actionModel = qobject_cast<QStandardItemModel*>(active->model());
        actionModel->item(canInstall ? 1 : 0)->setEnabled(false);
        active->setCurrentIndex(operation.value(QStringLiteral("active")).toBool(true) ? 0 : 1);
        if (operation.value(QStringLiteral("active")).toBool(true) != canInstall) {
            identity->setForeground(QColor(QStringLiteral("#ff737d")));
            active->setToolTip(canInstall ? QCoreApplication::translate("CGCS", "本步开始时尚未安装，请改为安装或删除本行。")
                                          : QCoreApplication::translate("CGCS", "本步开始时已安装，请改为拆除或删除本行。"));
        }
        activation->setCellWidget(row, 1, active);
        auto* installation = new QComboBox(activation);
        installation->addItem(QCoreApplication::translate("CGCS", "保留原长 / 参考态"), QStringLiteral("preserve"));
        installation->addItem(QCoreApplication::translate("CGCS", "当前构形无应力安装"), QStringLiteral("stress_free"));
        const auto* element = key.startsWith(QStringLiteral("element:")) ? baseline.findElement(key.section(':', 1).toInt()) : nullptr;
        if (element && gt::model::isLineElement(*element) && element->analysisType == 1)
            installation->addItem(QCoreApplication::translate("CGCS", "自定义长度"), QStringLiteral("custom_length"));
        installation->setCurrentIndex(std::max(0, installation->findData(operation.value(QStringLiteral("installation")).toString(QStringLiteral("preserve")))));
        installation->setEnabled(active->currentData().toBool());
        activation->setCellWidget(row, 2, installation);
        auto* lengthDelta = realSpin(operation.value(QStringLiteral("installationLengthDelta")).toDouble(), activation);
        lengthDelta->setObjectName(QStringLiteral("constructionInstallationLengthDelta"));
        lengthDelta->setToolTip(QCoreApplication::translate("CGCS", "相对安装时的实际长度：负值缩短，正值加长；多段索按整根总长度计算"));
        lengthDelta->setEnabled(active->currentData().toBool() && installation->currentData() == QStringLiteral("custom_length"));
        activation->setCellWidget(row, 3, lengthDelta);
        QObject::connect(active, &QComboBox::currentIndexChanged, q, [this, active, installation, lengthDelta]() {
            installation->setEnabled(active->currentData().toBool());
            lengthDelta->setEnabled(active->currentData().toBool() && installation->currentData() == QStringLiteral("custom_length"));
            if (!loading) { captureStage(); changed(); }
        });
        QObject::connect(installation, &QComboBox::currentIndexChanged, q, [this, active, installation, lengthDelta]() {
            lengthDelta->setEnabled(active->currentData().toBool() && installation->currentData() == QStringLiteral("custom_length"));
            if (!loading) { captureStage(); changed(); }
        });
        QObject::connect(lengthDelta, &QDoubleSpinBox::valueChanged, q, [this]() { if (!loading) { captureStage(); changed(); } });
    }
    const auto changes = stage.value(QStringLiteral("lineChanges")).toArray();
    lengths->setRowCount(changes.size());
    for (int row = 0; row < changes.size(); ++row) {
        const auto change = changes[row].toObject();
        const int id = change.value(QStringLiteral("elementId")).toInt();
        auto* identity = cell(QStringLiteral("element:%1").arg(id));
        identity->setData(Qt::UserRole, id);
        identity->setToolTip(memberLabel(identity->text()));
        lengths->setItem(row, 0, identity);
        auto* mode = new QComboBox(lengths);
        mode->addItem(QCoreApplication::translate("CGCS", "目标原长 (m)"), QStringLiteral("rest_length"));
        mode->addItem(QCoreApplication::translate("CGCS", "原长增量 (m)"), QStringLiteral("length_delta"));
        mode->addItem(QCoreApplication::translate("CGCS", "初应变（无量纲）"), QStringLiteral("initial_strain"));
        mode->setCurrentIndex(std::max(0, mode->findData(change.value(QStringLiteral("mode")).toString())));
        lengths->setCellWidget(row, 1, mode);
        auto* value = realSpin(change.value(QStringLiteral("value")).toDouble(), lengths);
        value->setToolTip(QCoreApplication::translate("CGCS", "长度：m；初应变 > −1"));
        lengths->setCellWidget(row, 2, value);
        QObject::connect(mode, &QComboBox::currentIndexChanged, q, [this]() { if (!loading) { captureStage(); changed(); } });
        QObject::connect(value, &QDoubleSpinBox::valueChanged, q, [this]() { if (!loading) { captureStage(); changed(); } });
    }
    const auto lifts = stage.value(QStringLiteral("supportChanges")).toArray();
    supports->setRowCount(lifts.size());
    for (int row = 0; row < lifts.size(); ++row) {
        const auto lift = lifts[row].toObject();
        const int id = lift.value(QStringLiteral("constraintId")).toInt();
        auto* identity = cell(QCoreApplication::translate("CGCS", "支座 %1").arg(id));
        identity->setData(Qt::UserRole, id);
        if (const auto* constraint = baseline.findConstraint(id)) identity->setToolTip(constraint->name);
        supports->setItem(row, 0, identity);
        for (int axis = 0; axis < 3; ++axis) {
            auto* value = realSpin(lift.value(QStringList{QStringLiteral("dx"), QStringLiteral("dy"), QStringLiteral("dz")}[axis]).toDouble(), supports);
            const auto* constraint = baseline.findConstraint(id);
            const bool fixed = constraint && constraint->fixedTranslations[static_cast<size_t>(axis)];
            value->setEnabled(fixed || value->value() != 0.0);
            value->setToolTip(fixed ? QCoreApplication::translate("CGCS", "阶段位移增量 (m)")
                                   : QCoreApplication::translate("CGCS", "自由方向：0"));
            supports->setCellWidget(row, axis + 1, value);
            QObject::connect(value, &QDoubleSpinBox::valueChanged, q, [this]() { if (!loading) { captureStage(); changed(); } });
        }
    }
    loading = wasLoading;
}

void ConstructionSimulationDialog::Impl::captureStage() {
    if (loading) return;
    auto values = settings.value(QStringLiteral("stages")).toArray();
    if (stageIndex < 0 || stageIndex >= values.size()) return;
    auto stage = values[stageIndex].toObject();
    stage[QStringLiteral("name")] = stageName->text();
    stage[QStringLiteral("substeps")] = substeps->value();
    QJsonArray acts;
    for (int row = 0; row < activation->rowCount(); ++row) {
        auto* active = qobject_cast<QComboBox*>(activation->cellWidget(row, 1));
        auto* install = qobject_cast<QComboBox*>(activation->cellWidget(row, 2));
        QJsonObject operation{{QStringLiteral("key"), activation->item(row, 0)->data(Qt::UserRole).toString()},
            {QStringLiteral("active"), active->currentData().toBool()},
            {QStringLiteral("installation"), install->currentData().toString()}};
        const double delta = qobject_cast<QDoubleSpinBox*>(activation->cellWidget(row, 3))->value();
        if (install->currentData() == QStringLiteral("custom_length") || delta != 0.0)
            operation[QStringLiteral("installationLengthDelta")] = delta;
        acts.append(operation);
    }
    QJsonArray changes;
    for (int row = 0; row < lengths->rowCount(); ++row) {
        auto* mode = qobject_cast<QComboBox*>(lengths->cellWidget(row, 1));
        auto* value = qobject_cast<QDoubleSpinBox*>(lengths->cellWidget(row, 2));
        changes.append(QJsonObject{{QStringLiteral("elementId"), lengths->item(row, 0)->data(Qt::UserRole).toInt()},
            {QStringLiteral("mode"), mode->currentData().toString()}, {QStringLiteral("value"), value->value()}});
    }
    QJsonArray lifts;
    for (int row = 0; row < supports->rowCount(); ++row) {
        QJsonObject lift{{QStringLiteral("constraintId"), supports->item(row, 0)->data(Qt::UserRole).toInt()}};
        for (int axis = 0; axis < 3; ++axis)
            lift[QStringList{QStringLiteral("dx"), QStringLiteral("dy"), QStringLiteral("dz")}[axis]] =
                qobject_cast<QDoubleSpinBox*>(supports->cellWidget(row, axis + 1))->value();
        lifts.append(lift);
    }
    stage[QStringLiteral("activation")] = acts;
    stage[QStringLiteral("lineChanges")] = changes;
    stage[QStringLiteral("supportChanges")] = lifts;
    values[stageIndex] = stage;
    settings[QStringLiteral("stages")] = values;
    if (stages->item(stageIndex + 1)) stages->item(stageIndex + 1)->setText(stageListText(stageIndex, stage));
}

void ConstructionSimulationDialog::Impl::addRows(int kind) {
    captureStage();
    auto values = settings.value(QStringLiteral("stages")).toArray();
    if (stageIndex < 0 || stageIndex >= values.size()) return;
    auto stage = values[stageIndex].toObject();
    const QString field = QStringList{QStringLiteral("activation"), QStringLiteral("lineChanges"), QStringLiteral("supportChanges")}[kind];
    auto operations = stage.value(field).toArray();
    const QString idField = QStringList{QStringLiteral("key"), QStringLiteral("elementId"), QStringLiteral("constraintId")}[kind];
    auto options = choices(kind);
    options.erase(std::remove_if(options.begin(), options.end(), [&](const Choice& choice) {
        for (const auto& operation : operations) {
            const auto id = operation.toObject().value(idField);
            if ((kind == 0 ? id.toString() : QString::number(id.toInt())) == choice.key) return true;
        }
        return false;
    }), options.end());
    auto* popupParent = qobject_cast<QWidget*>(QApplication::activeModalWidget());
    const auto selected = chooseItems(popupParent ? popupParent : q,
        QStringList{QString(), QStringLiteral("点选索杆张拉构件"), QStringLiteral("添加支座提升")}[kind], options, groupChoices(kind),
        kind < 2 ? &displayedModel : nullptr, kind == 1, editingMemberStyle, viewport);
    if (selected.isEmpty()) return;
    for (const auto& key : selected) {
        QJsonObject operation;
        if (kind == 1) operation = {{QStringLiteral("elementId"), key.toInt()}, {QStringLiteral("mode"), QStringLiteral("length_delta")}, {QStringLiteral("value"), 0.0}};
        if (kind == 2) operation = {{QStringLiteral("constraintId"), key.toInt()}, {QStringLiteral("dx"), 0.0}, {QStringLiteral("dy"), 0.0}, {QStringLiteral("dz"), 0.0}};
        operations.append(operation);
    }
    stage[field] = operations;
    values[stageIndex] = stage;
    settings[QStringLiteral("stages")] = values;
    loadStage(stageIndex);
    changed();
}

void ConstructionSimulationDialog::Impl::removeRows(int kind) {
    auto* view = kind == 0 ? activation : kind == 1 ? lengths : supports;
    std::set<int, std::greater<int>> rows;
    for (const auto& row : view->selectionModel()->selectedRows()) rows.insert(row.row());
    if (rows.empty()) return;
    loading = true;
    for (int row : rows) view->removeRow(row);
    loading = false;
    captureStage();
    changed();
}

void ConstructionSimulationDialog::Impl::changed() {
    if (loading || running) return;
    updateSummaries();
    if (editingDialog) {
        if (workspaceMode->currentIndex() == 0) initialPreview();
        return;
    }
    setPlaying(false);
    result = {};
    workspaceMode->setCurrentIndex(0);
    rebuildProjectionBounds();
    updateResultControls();
    initialPreview();
    displacements->setRowCount(0); forces->setRowCount(0);
    status->setText(unreadableState.isEmpty()
        ? QCoreApplication::translate("CGCS", "待计算")
        : QCoreApplication::translate("CGCS", "设置已更新；无法读取的原施工存档仍保留。重新模拟或重建基准后才会替换原存档。"));
    progress->setValue(0);
    publish();
}

QJsonObject ConstructionSimulationDialog::Impl::state() const {
    if (!unreadableState.isEmpty()) return unreadableState;
    ConstructionSimulationState saved;
    saved.hasBaseline = true;
    saved.baseline = baseline;
    saved.baselineName = baselineName;
    saved.settings = settings;
    saved.result = result;
    saved.ui = {{QStringLiteral("frameIndex"), frameSlider ? frameSlider->value() : 0},
        {QStringLiteral("playbackSpeed"), speed ? speed->currentData().toDouble() : 1.0},
        {QStringLiteral("workspaceMode"), workspaceMode ? workspaceMode->currentIndex() : 0},
        {QStringLiteral("selectedStage"), stageIndex},
        {QStringLiteral("visualMode"), viewMode ? viewMode->currentIndex() : 0}};
    return ConstructionSimulationStorage::encode(saved);
}
void ConstructionSimulationDialog::Impl::publish() { emit q->stateChanged(state()); }

void ConstructionSimulationDialog::Impl::rebuildProjectionBounds() {
    bool hasPoint = false;
    gt::math::Vector3 minimum = gt::math::Vector3::Zero();
    gt::math::Vector3 maximum = gt::math::Vector3::Zero();
    auto includePoint = [&](const gt::math::Vector3& point) {
        if (!point.allFinite()) return;
        if (!hasPoint) { minimum = maximum = point; hasPoint = true; }
        else { minimum = minimum.cwiseMin(point); maximum = maximum.cwiseMax(point); }
    };
    auto includeModel = [&](const GuiModel& model) {
        for (const auto& node : model.generalizedNodes()) {
            for (const auto& subnode : node.subnodes) includePoint(subnode.preciseLocalCoord);
            for (const auto& vertex : node.meshVertices)
                includePoint(gt::math::Vector3(vertex.x(), vertex.y(), vertex.z()));
        }
    };
    includeModel(baseline);
    // Use the same geometry reconstruction as playback, including rigid meshes;
    // using only the last frame or only solved anchor nodes can crop other frames.
    for (const auto& frame : result.frames) includeModel(ConstructionSimulationService::preview(frame));
    viewport->setProjectionAnchorModel(nullptr);
    projectionBounds.clear();
    projectionCorners.clear();
    if (hasPoint) {
        for (int corner = 0; corner < 8; ++corner) {
            const gt::math::Vector3 point((corner & 1) ? maximum.x() : minimum.x(),
                                         (corner & 2) ? maximum.y() : minimum.y(),
                                         (corner & 4) ? maximum.z() : minimum.z());
            projectionBounds.addSingleNodePrecise(QStringLiteral("trajectory_bound"), point);
            projectionCorners.push_back(QVector3D(static_cast<float>(point.x()), static_cast<float>(point.y()), static_cast<float>(point.z())));
        }
    }
    viewport->setProjectionAnchorModel(&projectionBounds);
}

void ConstructionSimulationDialog::Impl::fitAllFrames() {
    if (projectionCorners.isEmpty()) viewport->fitView();
    else viewport->focusOnModelPoints(projectionCorners, 0.86, 0);
}

void ConstructionSimulationDialog::Impl::focusStage(int index, const QSet<QString>& inactive) {
    const auto values = settings.value(QStringLiteral("stages")).toArray();
    if (index < 0 || index >= values.size()) return;
    const auto stage = values[index].toObject();
    const QColor installed(QStringLiteral("#53d69b"));
    const QColor removed(QStringLiteral("#ff737d"));
    const QColor tensioned(QStringLiteral("#ffbf58"));
    const QColor lifted(QStringLiteral("#bf9aff"));
    const QColor reference(120, 134, 148, 140);
    const QColor uninstalled(88, 100, 114, 65);
    SceneViewportWidget::GroupPreviewStyle style;
    for (const auto& element : baseline.elements())
        style.elementColors[element.id] = inactive.contains(QStringLiteral("element:%1").arg(element.id)) ? uninstalled : reference;
    for (const auto& beam : baseline.beamElements())
        style.beamColors[beam.id] = inactive.contains(QStringLiteral("beam:%1").arg(beam.id)) ? uninstalled : reference;
    for (const auto& node : baseline.generalizedNodes()) {
        style.ownerColors[node.id] = reference;
        for (const auto& subnode : node.subnodes) style.subnodeColors[subnode.id] = reference;
    }
    const auto presentBodies = ConstructionSimulationService::connectedRigidNodeIds(baseline, inactive);
    for (const auto& node : baseline.generalizedNodes())
        if (node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0
            && !presentBodies.contains(node.id)) style.ownerColors[node.id] = QColor(0, 0, 0, 0);
    QSet<QString> additions, removals, tensions;
    auto validMember = [this](const QString& key) {
        const int id = key.section(':', 1).toInt();
        return key.startsWith(QStringLiteral("beam:")) ? baseline.findBeamElement(id) != nullptr
            : key.startsWith(QStringLiteral("element:")) && baseline.findElement(id) != nullptr;
    };
    for (const auto& entry : stage.value(QStringLiteral("activation")).toArray()) {
        const auto operation = entry.toObject();
        const QString key = operation.value(QStringLiteral("key")).toString();
        if (!validMember(key)) continue;
        if (operation.value(QStringLiteral("active")).toBool()) { additions.insert(key); removals.remove(key); }
        else { removals.insert(key); additions.remove(key); }
    }
    for (const auto& entry : stage.value(QStringLiteral("lineChanges")).toArray()) {
        const QString key = QStringLiteral("element:%1").arg(entry.toObject().value(QStringLiteral("elementId")).toInt());
        if (validMember(key) && !removals.contains(key)) tensions.insert(key);
    }
    QVector<SceneViewportWidget::PreviewSegment> segments;
    auto highlight = [&](const QString& key, const QColor& color, Qt::PenStyle pen, const QColor& bodyColor) {
        const int id = key.section(':', 1).toInt();
        std::vector<int> nodes;
        bool membrane = false;
        if (key.startsWith(QStringLiteral("beam:"))) {
            const auto* beam = baseline.findBeamElement(id);
            nodes = {beam->startSubnodeId, beam->endSubnodeId};
            style.beamColors[id] = bodyColor;
        } else {
            const auto* element = baseline.findElement(id);
            nodes = element->subnodeIds;
            membrane = gt::model::isMembraneElement(*element);
            style.elementColors[id] = bodyColor;
        }
        // Overlay the complete polyline / membrane boundary so a current action
        // stays legible inside a dense model. Missing result members (removals)
        // are only dashed contours; they never enter the solved model or tables.
        for (size_t n = 1; n < nodes.size(); ++n) segments.push_back({nodes[n - 1], nodes[n], color, pen});
        if (membrane && nodes.size() > 2) segments.push_back({nodes.back(), nodes.front(), color, pen});
        for (int node : nodes) style.subnodeColors[node] = color;
    };
    for (const auto& key : additions) highlight(key, installed, Qt::SolidLine, installed);
    QColor faintRemoved = removed; faintRemoved.setAlpha(42);
    for (const auto& key : removals) highlight(key, removed, Qt::DashLine, faintRemoved);
    QColor faintTensioned = tensioned; faintTensioned.setAlpha(100);
    for (const auto& key : tensions)
        highlight(key, tensioned, Qt::DashDotLine, additions.contains(key) ? installed : faintTensioned);

    QVector<SceneViewportWidget::PreviewMarker> markers;
    QSet<int> drivenSupports, drivenNodes;
    for (const auto& entry : stage.value(QStringLiteral("supportChanges")).toArray()) {
        const int id = entry.toObject().value(QStringLiteral("constraintId")).toInt();
        const auto* support = baseline.findConstraint(id);
        if (!support) continue;
        drivenSupports.insert(id);
        for (int node : support->subnodeIds) {
            const auto* owner = baseline.findGeneralizedNode(baseline.ownerNodeIdForSubnode(node));
            if (!displayedModel.findSubnode(node) || (owner
                && owner->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0
                && !presentBodies.contains(owner->id))) continue;
            style.subnodeColors[node] = lifted;
            if (!drivenNodes.contains(node)) { markers.push_back({node, QString(), lifted}); drivenNodes.insert(node); }
        }
    }
    viewport->setGroupPreviewStyle(style);
    viewport->setReferenceModel(nullptr);
    QSet<int> missing;
    for (const auto& segment : segments)
        for (int node : {segment.startSubnodeId, segment.endSubnodeId})
            if (!displayedModel.findSubnode(node)) missing.insert(node);
    if (!missing.isEmpty()) {
        auto nodes = baseline.generalizedNodes();
        std::erase_if(nodes, [&](const gt::model::GeneralizedNode& node) {
            return std::none_of(node.subnodes.begin(), node.subnodes.end(), [&](const auto& subnode) { return missing.contains(subnode.id); });
        });
        // Only reference anchors are retained here. They draw the removed
        // member's contour and never reintroduce a rigid body into the result.
        contourReference.replaceData(nodes, {}, {}, {}, {}, {}, {});
        std::unordered_map<int, gt::math::Vector3> coordinates;
        for (int frame = std::min(frameSlider->value(), static_cast<int>(result.frames.size()) - 1);
             frame >= 0 && !missing.isEmpty(); --frame) {
            for (auto node = missing.begin(); node != missing.end();) {
                const auto point = result.frames[frame].result.solvedSubnodeCoords.find(*node);
                if (point == result.frames[frame].result.solvedSubnodeCoords.end()) { ++node; continue; }
                coordinates[*node] = point->second;
                node = missing.erase(node);
            }
        }
        contourReference.applySolvedSubnodeCoords(coordinates, false);
        viewport->setReferenceModel(&contourReference);
    }
    viewport->setConstraintPreview(markers, segments);
    QVector<SceneViewportWidget::AiLegendEntry> legend;
    auto addLegend = [&](const QColor& color, const QString& symbol, const QString& label, int count) {
        if (count) legend.push_back({QStringLiteral("%1 %2 %3").arg(symbol, label).arg(count), color});
    };
    addLegend(installed, QStringLiteral("＋"), QStringLiteral("安装"), additions.size());
    addLegend(removed, QStringLiteral("−"), QStringLiteral("拆除 · 虚线"), removals.size());
    addLegend(tensioned, QStringLiteral("↔"), QStringLiteral("张拉 · 点划线"), tensions.size());
    addLegend(lifted, QStringLiteral("●"), QStringLiteral("提升支座"), drivenSupports.size());
    legend.push_back({QStringLiteral("参考结构"), QColor(QStringLiteral("#81909e"))});
    viewport->setAiLegend(legend);
}

void ConstructionSimulationDialog::Impl::initialPreview() {
    const int previewStage = stageIndex;
    QJsonObject loadState;
    try {
        loadState = ConstructionStageLoads::initialState(baseline, settings);
        const auto values = settings.value(QStringLiteral("stages")).toArray();
        for (int index = 0; index <= previewStage && index < values.size(); ++index)
            if (values[index].toObject().value(QStringLiteral("loads")).isObject())
                loadState = ConstructionStageLoads::normalizedState(baseline, values[index].toObject().value(QStringLiteral("loads")).toObject());
        displayedModel = ConstructionStageLoads::modelWithLoads(baseline, loadState);
    } catch (const std::exception&) {
        displayedModel = baseline;
    }
    for (const auto& beam : baseline.beamElements()) {
        if (!beam.enabled) displayedModel.updateBeamElement(beam.id, beam.name, beam.startSubnodeId, beam.endSubnodeId,
            beam.elasticModulus, beam.area, beam.inertiaY, beam.inertiaZ, beam.torsionConstant, beam.density,
            beam.poissonRatio, true, beam.localYHint);
    }
    const auto inactive = inactiveBeforeStage(true);
    displayedModel = ConstructionSimulationService::schematic(displayedModel, inactive);
    SceneViewportWidget::GroupPreviewStyle style;
    const auto presentBodies = ConstructionSimulationService::connectedRigidNodeIds(baseline, inactive);
    for (const auto& node : baseline.generalizedNodes())
        if (node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0
            && !presentBodies.contains(node.id)) style.ownerColors[node.id] = QColor(0, 0, 0, 0);
    for (const auto& key : inactive) {
        const int id = key.section(':', 1).toInt();
        if (key.startsWith(QStringLiteral("beam:"))) style.beamColors[id] = QColor(QStringLiteral("#505c68"));
        else style.elementColors[id] = QColor(QStringLiteral("#505c68"));
    }
    viewport->setGuiModel(&displayedModel);
    setLoadVisibility(viewport, displayedModel, loadState.value(QStringLiteral("considerSelfWeight")).toBool());
    auto options = viewport->displayOptions();
    // Dense node glyphs and constraint symbols obscure the stage's members.
    // Driven supports still get the explicit purple preview markers above.
    options.showNodes = false;
    options.showConstraints = previewStage < 0;
    viewport->setDisplayOptions(options);
    if (projectionCorners.isEmpty()) rebuildProjectionBounds();
    viewport->setProjectionAnchorModel(&projectionBounds);
    viewport->setReferenceModel(nullptr);
    viewport->setElementScalarStyle({});
    viewport->setNodalScalarStyle({});
    viewport->setGroupPreviewStyle(style);
    editingMemberStyle = style;
    viewport->setConstraintPreview({}, {});
    viewport->clearAiLegend();
    if (previewStage < 0) {
        QVector<SceneViewportWidget::AiLegendEntry> legend;
        const int installed = baseline.elements().size() + baseline.beamElements().size() - inactive.size();
        if (installed > 0) legend.push_back({QCoreApplication::translate("CGCS", "基础单元 %1").arg(installed), QColor(QStringLiteral("#dce5ee"))});
        if (!inactive.isEmpty()) legend.push_back({QCoreApplication::translate("CGCS", "未安装 %1").arg(inactive.size()), QColor(QStringLiteral("#505c68"))});
        viewport->setAiLegend(legend);
    }
    if (previewStage >= 0) focusStage(previewStage, inactive);
    frameLabel->setText(result.frames.empty() ? QCoreApplication::translate("CGCS", "暂无结果")
        : QCoreApplication::translate("CGCS", "结果帧 %1 / %2").arg(frameSlider->value() + 1).arg(result.frames.size()));
    updateSelection();
}

void ConstructionSimulationDialog::Impl::updateResultControls() {
    const bool hasFrames = !result.frames.empty();
    const bool canEdit = !running;
    editor->setEnabled(canEdit);
    const int stageCount = stages->count() - 1;
    const bool hasStage = stageIndex >= 0 && stageIndex < stageCount;
    for (const auto& command : {
            std::pair<const char*, bool>{"constructionAddStage", canEdit},
            {"constructionDeleteStage", canEdit && hasStage},
            {"constructionMoveStageUp", canEdit && hasStage && stageIndex > 0},
            {"constructionMoveStageDown", canEdit && hasStage && stageIndex + 1 < stageCount}})
        if (auto* button = q->findChild<QPushButton*>(QLatin1String(command.first))) button->setEnabled(command.second);
    substeps->setEnabled(canEdit && (lengths->rowCount() > 0 || supports->rowCount() > 0));
    name->setEnabled(canEdit);
    reset->setEnabled(canEdit);
    solverButton->setEnabled(canEdit);
    run->setEnabled(!running);
    stop->setVisible(running);
    progress->setVisible(running);
    playbackControls->setVisible(hasFrames && workspaceMode->currentIndex() == 1);
    const QSignalBlocker blocker(frameSlider);
    frameSlider->setRange(0, hasFrames ? static_cast<int>(result.frames.size()) - 1 : 0);
    frameSlider->setEnabled(hasFrames && workspaceMode->currentIndex() == 1);
    play->setEnabled(hasFrames && result.frames.size() > 1 && !running);
    speed->setEnabled(hasFrames);
    viewMode->setEnabled(hasFrames && workspaceMode->currentIndex() == 1);
    resultDetails->setEnabled(hasFrames && !running);
    resultCurves->setVisible(hasFrames);
    resultCurves->setEnabled(hasFrames && !running);
    workspaceMode->setEnabled(!running);
    for (int view = 0; view < resultViewActions.size(); ++view) {
        auto* action = resultViewActions[view];
        action->setEnabled(!running && (view == 0 || hasFrames));
        const QSignalBlocker blocker(action);
        action->setChecked(view == (workspaceMode->currentIndex() == 0 ? 0 : viewMode->currentIndex() + 1));
    }
    const auto stageValues = settings.value(QStringLiteral("stages")).toArray();
    for (int stage = -1; stage < stageValues.size(); ++stage) {
        auto* item = stages->item(stage + 1);
        if (!item) continue;
        QString text = stage < 0 ? QStringLiteral("1  初始状态") : stageListText(stage, stageValues[stage].toObject());
        int lastFrame = -1;
        for (int frame = 0; frame < static_cast<int>(result.frames.size()); ++frame)
            if (result.frames[frame].stageIndex == stage) lastFrame = frame;
        if (hasFrames) {
            if (lastFrame < 0) text += QStringLiteral("  · 未完成");
            else if (stage >= 0 && result.frames[lastFrame].substepIndex < result.frames[lastFrame].substepCount)
                text += QStringLiteral("  · %1/%2").arg(result.frames[lastFrame].substepIndex).arg(result.frames[lastFrame].substepCount);
            else text += QStringLiteral("  ✓");
        }
        item->setText(text);
    }
}

void ConstructionSimulationDialog::Impl::setPlaying(bool playing) {
    if (playing && !running && result.frames.size() > 1) {
        workspaceMode->setCurrentIndex(1);
        if (frameSlider->value() == frameSlider->maximum()) frameSlider->setValue(0);
        timer->start(std::max(20, static_cast<int>(200.0 / speed->currentData().toDouble())));
        play->setText(QCoreApplication::translate("CGCS", "暂停"));
        viewport->setAnimationPlaybackActive(true);
    } else {
        timer->stop();
        play->setText(QCoreApplication::translate("CGCS", "播放"));
        viewport->setAnimationPlaybackActive(false);
    }
}

void ConstructionSimulationDialog::Impl::previewFrame(int index) {
    if (workspaceMode->currentIndex() == 0) { initialPreview(); return; }
    if (index < 0 || index >= static_cast<int>(result.frames.size())) { initialPreview(); return; }
    const auto& frame = result.frames[static_cast<size_t>(index)];
    displayedModel = ConstructionSimulationService::preview(frame);
    viewport->setGuiModel(&displayedModel);
    setLoadVisibility(viewport, displayedModel, frame.loadState.value(QStringLiteral("considerSelfWeight"))
        .toBool(settings.value(QStringLiteral("considerSelfWeight")).toBool(false)));
    auto options = viewport->displayOptions();
    options.showNodes = false;
    options.showConstraints = frame.stageIndex < 0 || viewMode->currentIndex() != 0;
    viewport->setDisplayOptions(options);
    viewport->setProjectionAnchorModel(&projectionBounds);
    viewport->setElementScalarStyle({});
    viewport->setNodalScalarStyle({});
    viewport->setGroupPreviewStyle({});
    viewport->setReferenceModel(nullptr);
    viewport->setConstraintPreview({}, {});
    viewport->clearAiLegend();
    frameLabel->setText(frame.substepCount > 1
        ? QCoreApplication::translate("CGCS", "%3 · 子步 %4 / %5 · 帧 %1 / %2").arg(index + 1).arg(result.frames.size())
            .arg(frame.stageName).arg(frame.substepIndex).arg(frame.substepCount)
        : QCoreApplication::translate("CGCS", "%3 · 帧 %1 / %2").arg(index + 1).arg(result.frames.size()).arg(frame.stageName));
    frameLabel->setToolTip(QCoreApplication::translate("CGCS", "残差 %1 · 迭代 %2").arg(number(frame.residualNorm)).arg(frame.result.output.iterations));
    if (stageIndex != frame.stageIndex) {
        // Playback and stage selection share the same list. Block navigation
        // signals so updating a frame cannot capture or invalidate the plan.
        const QSignalBlocker blocker(stages);
        stages->setCurrentRow(frame.stageIndex + 1);
        loadStage(frame.stageIndex);
        updateSummaries();
        updateResultControls();
    }
    const QSignalBlocker nodeBlocker(displacements);
    const QSignalBlocker forceBlocker(forces);
    displacements->setRowCount(0);
    SceneViewportWidget::NodalScalarStyle nodal;
    nodal.enabled = viewMode->currentIndex() == 1;
    nodal.label = QStringLiteral("位移 |u| (m)");
    std::vector<int> ids;
    ids.reserve(frame.result.solvedSubnodeCoords.size());
    for (const auto& entry : frame.result.solvedSubnodeCoords) ids.push_back(entry.first);
    std::sort(ids.begin(), ids.end());
    for (int id : ids) {
        const auto* reference = baseline.findSubnode(id);
        if (!reference) continue;
        const gt::math::Vector3 delta = frame.result.solvedSubnodeCoords.at(id) - reference->preciseLocalCoord;
        const int row = displacements->rowCount();
        displacements->insertRow(row);
        displacements->setItem(row, 0, cell(QString::number(id)));
        for (int axis = 0; axis < 3; ++axis) displacements->setItem(row, axis + 1, cell(number(delta[axis])));
        displacements->setItem(row, 4, cell(number(delta.norm())));
        nodal.valuesBySubnodeId[id] = delta.norm();
        nodal.maxValue = std::max(nodal.maxValue, delta.norm());
    }
    nodal.displayMaxValue = nodal.maxValue;
    if (nodal.enabled) viewport->setNodalScalarStyle(nodal);
    forces->setRowCount(0);
    std::vector<std::pair<QString, double>> axialForces;
    auto forceRow = [this](const QString& key, const QString& component, double value, const QString& unit) {
        const int row = forces->rowCount();
        forces->insertRow(row);
        auto* identity = cell(key);
        identity->setData(Qt::UserRole, key);
        forces->setItem(row, 0, identity);
        forces->setItem(row, 1, cell(component));
        forces->setItem(row, 2, cell(number(value)));
        forces->setItem(row, 3, cell(unit));
    };
    for (size_t i = 0; i < frame.result.tables.modelElementIds.size() && i < frame.result.elementForces.size(); ++i) {
        const int id = frame.result.tables.modelElementIds[i];
        const auto* element = displayedModel.findElement(id);
        if (!element || !gt::model::isLineElement(*element)) continue;
        const QString key = QStringLiteral("element:%1").arg(id);
        const double value = frame.result.elementForces[i];
        axialForces.emplace_back(key, value);
        forceRow(key, QStringLiteral("轴力 N"), value, QStringLiteral("N"));
        const auto segments = frame.result.elementSegmentForces.find(id);
        if (segments != frame.result.elementSegmentForces.end() && segments->second.size() > 1)
            for (size_t segment = 0; segment < segments->second.size(); ++segment)
                forceRow(key, QCoreApplication::translate("CGCS", "分段 %1 轴力").arg(segment + 1), segments->second[segment], QStringLiteral("N"));
    }
    for (size_t i = 0; i < frame.result.tables.beamElementRecords.size() && i < frame.result.beamElementForces.size(); ++i) {
        const QString key = QStringLiteral("beam:%1").arg(frame.result.tables.beamElementRecords[i].id);
        const double value = frame.result.beamElementForces[i];
        axialForces.emplace_back(key, value);
        forceRow(key, QStringLiteral("轴力 N"), value, QStringLiteral("N"));
    }
    for (const auto& moment : frame.result.beamEndMoments) {
        const QString key = QStringLiteral("beam:%1").arg(moment.id);
        forceRow(key, QStringLiteral("起点 My"), moment.startMy, QStringLiteral("N·m"));
        forceRow(key, QStringLiteral("终点 My"), moment.endMy, QStringLiteral("N·m"));
        forceRow(key, QStringLiteral("起点 Mz"), moment.startMz, QStringLiteral("N·m"));
        forceRow(key, QStringLiteral("终点 Mz"), moment.endMz, QStringLiteral("N·m"));
    }
    if (viewMode->currentIndex() == 2) {
        double maxForce = 0.0;
        for (const auto& entry : axialForces) maxForce = std::max(maxForce, std::abs(entry.second));
        SceneViewportWidget::GroupPreviewStyle style;
        for (const auto& entry : axialForces) {
            const double strength = maxForce > 0.0 ? std::abs(entry.second) / maxForce : 0.0;
            const QColor color = entry.second >= 0.0
                ? QColor::fromRgbF(0.55 + 0.45 * strength, 0.65 - 0.40 * strength, 0.72 - 0.48 * strength)
                : QColor::fromRgbF(0.55 - 0.36 * strength, 0.65 - 0.17 * strength, 0.72 + 0.28 * strength);
            const int id = entry.first.section(':', 1).toInt();
            if (entry.first.startsWith(QStringLiteral("beam:"))) style.beamColors[id] = color;
            else style.elementColors[id] = color;
        }
        viewport->setGroupPreviewStyle(style);
        viewport->setAiLegend({{QStringLiteral("轴力 · 受拉 (+)"), QColor(QStringLiteral("#f65a4e"))},
            {QStringLiteral("轴力 · 受压 (−)"), QColor(QStringLiteral("#307cfa"))},
            {QCoreApplication::translate("CGCS", "最大 |N| %1 N").arg(number(maxForce)), QColor(QStringLiteral("#81909e"))}});
    } else if (viewMode->currentIndex() == 0 && frame.stageIndex >= 0) focusStage(frame.stageIndex);
    filterRows(displacements, resultSearch->text());
    filterRows(forces, resultSearch->text());
    if (!queriedMember.isEmpty()) queryMember(queriedMember);
    else queryLabel->clear();
    queryLabel->setVisible(!queryLabel->text().isEmpty());
}

void ConstructionSimulationDialog::Impl::highlightSelection(QTableWidget* source) {
    if (loading) return;
    QVector<int> elements, beams, constraints;
    QString first;
    for (const auto& row : source->selectionModel()->selectedRows()) {
        const auto* item = source->item(row.row(), 0);
        if (!item) continue;
        QString key;
        if (source == supports) { constraints.push_back(item->data(Qt::UserRole).toInt()); continue; }
        if (source == lengths) key = QStringLiteral("element:%1").arg(item->data(Qt::UserRole).toInt());
        else key = item->data(Qt::UserRole).toString();
        if (first.isEmpty()) first = key;
        const int id = key.section(':', 1).toInt();
        if (key.startsWith(QStringLiteral("beam:"))) beams.push_back(id); else elements.push_back(id);
    }
    viewport->setDisplaySelection({}, elements, {}, constraints, {}, beams);
    if (source == forces) {
        queriedMember = first;
        if (!first.isEmpty()) { const QSignalBlocker blocker(displacements); displacements->clearSelection(); }
        else queryLabel->clear();
    }
    if (!first.isEmpty()) queryLabel->setText(memberLabel(first));
    queryLabel->setVisible(!queryLabel->text().isEmpty());
}
void ConstructionSimulationDialog::Impl::queryMember(const QString& key) {
    queriedMember = key;
    const QSignalBlocker forceBlocker(forces), nodeBlocker(displacements);
    const int id = key.section(':', 1).toInt();
    if (key.startsWith(QStringLiteral("node:"))) {
        forces->clearSelection();
        viewport->setDisplaySelection({}, {}, {id});
        queryLabel->setText(QCoreApplication::translate("CGCS", "节点 %1 · 本帧无位移结果").arg(id));
        for (int row = 0; row < displacements->rowCount(); ++row) {
            if (displacements->item(row, 0)->text().toInt() != id) continue;
            displacements->selectRow(row);
            displacements->scrollToItem(displacements->item(row, 0));
            queryLabel->setText(QCoreApplication::translate("CGCS", "节点 %1 · |u| = %2 m").arg(id).arg(displacements->item(row, 4)->text()));
            break;
        }
        queryLabel->setVisible(true);
        return;
    }
    displacements->clearSelection();
    viewport->setDisplaySelection({}, key.startsWith(QStringLiteral("beam:")) ? QVector<int>{} : QVector<int>{id},
        {}, {}, {}, key.startsWith(QStringLiteral("beam:")) ? QVector<int>{id} : QVector<int>{});
    queryLabel->setText(QCoreApplication::translate("CGCS", "%1 · 本帧无该构件内力结果").arg(memberLabel(key)));
    for (int row = 0; row < forces->rowCount(); ++row) {
        if (forces->item(row, 0)->text() == key) {
            forces->selectRow(row);
            forces->scrollToItem(forces->item(row, 0));
            queryLabel->setText(QStringLiteral("%1 · %2 = %3 %4").arg(memberLabel(key), forces->item(row, 1)->text(), forces->item(row, 2)->text(), forces->item(row, 3)->text()));
            break;
        }
    }
    queryLabel->setVisible(true);
}

void ConstructionSimulationDialog::Impl::startRun() {
    if (running) return;
    // 与主窗口同时存在：主窗口正在求解时不能同时计算。
    if (runBlocker) {
        const QString reason = runBlocker();
        if (!reason.isEmpty()) {
            status->setText(reason);
            return;
        }
    }
    captureStage();
    if (worker.joinable()) worker.join();
    unreadableState = {};
    setPlaying(false);
    result = {};
    running = true;
    cancel.store(false);
    editor->setEnabled(false); name->setEnabled(false); reset->setEnabled(false); run->setEnabled(false); stop->setEnabled(true);
    workspaceMode->setCurrentIndex(0);
    rebuildProjectionBounds();
    progress->setRange(0, 100); progress->setValue(0);
    status->setText(QCoreApplication::translate("CGCS", "正在建立初始状态并求解平衡…"));
    updateResultControls();
    initialPreview();
    displacements->setRowCount(0); forces->setRowCount(0);
    publish();
    emit q->runningChanged(true);
    const GuiModel model = baseline;
    const QJsonObject config = settings;
    worker = std::thread([this, model, config]() {
        ConstructionRunResult output;
        try {
            auto lastUpdate = std::chrono::steady_clock::now() - std::chrono::seconds(1);
            int lastStage = -2;
            int lastSubstep = -1;
            output = ConstructionSimulationService::run(model, config,
                [this, &lastUpdate, &lastStage, &lastSubstep](const ConstructionProgress& step) {
                    if (cancel.load()) return true;
                    const auto now = std::chrono::steady_clock::now();
                    if (step.stageIndex == lastStage && step.substepIndex == lastSubstep
                        && now - lastUpdate < std::chrono::milliseconds(80)) return false;
                    lastUpdate = now;
                    lastStage = step.stageIndex;
                    lastSubstep = step.substepIndex;
                    QMetaObject::invokeMethod(q, [this, step]() {
                        if (!running || closing) return;
                        progress->setRange(0, std::max(1, step.totalSteps));
                        progress->setValue(step.completedSteps);
                        const QString stepName = step.substepCount > 1
                            ? QCoreApplication::translate("CGCS", "%1 · 子步 %2/%3").arg(step.stageName).arg(step.substepIndex).arg(step.substepCount)
                            : step.stageName;
                        status->setText(QCoreApplication::translate("CGCS", "%1 · 迭代 %2 · 残差 %3")
                            .arg(stepName).arg(step.iteration).arg(number(step.residualNorm)));
                    }, Qt::QueuedConnection);
                    return cancel.load();
                });
        } catch (const std::exception& error) {
            output.message = QCoreApplication::translate("CGCS", "施工模拟异常：%1").arg(QString::fromUtf8(error.what()));
        } catch (...) {
            output.message = QStringLiteral("施工模拟发生未知异常。");
        }
        QMetaObject::invokeMethod(q, [this, output = std::move(output)]() mutable { endRun(std::move(output)); }, Qt::QueuedConnection);
    });
}

void ConstructionSimulationDialog::Impl::endRun(ConstructionRunResult output) {
    if (worker.joinable()) worker.join();
    running = false;
    emit q->runningChanged(false);
    result = std::move(output);
    rebuildProjectionBounds();
    editor->setEnabled(true); name->setEnabled(true); reset->setEnabled(true); run->setEnabled(true); stop->setEnabled(false);
    workspaceMode->setCurrentIndex(result.frames.empty() ? 0 : 1);
    updateResultControls();
    if (!result.frames.empty()) {
        frameSlider->setValue(frameSlider->maximum());
        previewFrame(frameSlider->value());
    } else initialPreview();
    if (result.success) { progress->setRange(0, 100); progress->setValue(100); }
    const QString summary = result.success ? QStringLiteral("模拟完成") : result.cancelled ? QStringLiteral("模拟已取消") : QStringLiteral("模拟未完成");
    status->setText(result.success ? QCoreApplication::translate("CGCS", "模拟完成 · %1 帧").arg(result.frames.size())
                                  : QCoreApplication::translate("CGCS", "%1 · 已保存 %2 帧。%3").arg(summary).arg(result.frames.size()).arg(result.message));
    publish();
    QTimer::singleShot(0, q, [this]() { if (!closing) fitAllFrames(); });
    if (closing) q->close();
}

void ConstructionSimulationDialog::Impl::resetBaseline() {
    if (running) return;
    // 窗口与主窗口同时存在，打开后主模型可能已改：重建时取主窗口当下的基准。
    if (baselineProvider) {
        GuiModel latest;
        QString latestName;
        if (baselineProvider(&latest, &latestName)) {
            currentBaseline = std::move(latest);
            currentBaselineName = latestName;
        }
    }
    setPlaying(false);
    selectedMembers.clear();
    unreadableState = {};
    baseline = currentBaseline;
    baselineName = currentBaselineName;
    restored = false;
    settings = defaults(baseline);
    result = {};
    stageIndex = -1;
    loadWidgets();
    changed();
    fitAllFrames();
    status->setText(QCoreApplication::translate("CGCS", "基准已重建"));
}

ConstructionSimulationDialog::ConstructionSimulationDialog(const GuiModel& baseline, QString baselineName,
                                                           QJsonObject savedState, QWidget* parent)
    : QDialog(parent), d(std::make_unique<Impl>(this, baseline, std::move(baselineName))) {
    setObjectName(QStringLiteral("constructionSimulationDialog"));
    setWindowTitle(QCoreApplication::translate("CGCS", "施工过程模拟"));
    setWindowFlags(windowFlags() | Qt::WindowMinMaxButtonsHint);
    // 非模态：与主窗口同时存在，可在主窗口 AI 对话里编辑施工方案。
    setWindowModality(Qt::NonModal);
    ConstructionSimulationState stored;
    QString error;
    const bool loaded = ConstructionSimulationStorage::decode(savedState, stored, &error);
    if (!loaded) d->unreadableState = savedState;
    if (loaded && stored.hasBaseline) {
        d->baseline = std::move(stored.baseline);
        d->baselineName = stored.baselineName;
        if (!stored.settings.isEmpty()) d->settings = stored.settings;
        d->result = std::move(stored.result);
        d->restored = true;
    }
    d->stageIndex = stored.ui.value(QStringLiteral("selectedStage")).toInt(
        stored.ui.value(QStringLiteral("setupStep")).toInt(d->restored ? 1 : 0) == 0 ? -1 : 0);
    d->buildUi();
    d->run->setObjectName(QStringLiteral("constructionRun"));
    d->stop->setObjectName(QStringLiteral("constructionStop"));
    d->stages->setObjectName(QStringLiteral("constructionStageList"));
    d->substeps->setObjectName(QStringLiteral("constructionSubsteps"));
    d->stageName->setObjectName(QStringLiteral("constructionStageName"));
    d->frameSlider->setObjectName(QStringLiteral("constructionFrameSlider"));
    d->initial->setObjectName(QStringLiteral("constructionInitialMembers"));
    d->activation->setObjectName(QStringLiteral("constructionActivation"));
    d->lengths->setObjectName(QStringLiteral("constructionLineChanges"));
    d->supports->setObjectName(QStringLiteral("constructionSupportChanges"));
    d->viewport->setObjectName(QStringLiteral("constructionViewport"));
    d->status->setObjectName(QStringLiteral("constructionStatus"));
    d->play->setObjectName(QStringLiteral("constructionPlay"));
    d->speed->setObjectName(QStringLiteral("constructionSpeed"));
    d->displacements->setObjectName(QStringLiteral("constructionDisplacements"));
    d->forces->setObjectName(QStringLiteral("constructionForces"));
    d->viewMode->setObjectName(QStringLiteral("constructionViewMode"));
    d->reset->setObjectName(QStringLiteral("constructionResetBaseline"));
    d->loadWidgets();
    d->rebuildProjectionBounds();
    d->updateResultControls();
    d->loading = true;
    d->workspaceMode->setCurrentIndex(d->result.frames.empty() ? 0
        : std::clamp(stored.ui.value(QStringLiteral("workspaceMode")).toInt(1), 0, 1));
    d->viewMode->setCurrentIndex(std::clamp(stored.ui.value(QStringLiteral("visualMode")).toInt(), 0, 2));
    const int speedIndex = d->speed->findData(stored.ui.value(QStringLiteral("playbackSpeed")).toDouble(1.0));
    if (speedIndex >= 0) d->speed->setCurrentIndex(speedIndex);
    d->loading = false;
    d->updateResultControls();
    d->updateSelection();
    if (!d->result.frames.empty()) {
        d->frameSlider->setValue(std::clamp(stored.ui.value(QStringLiteral("frameIndex")).toInt(), 0, d->frameSlider->maximum()));
        d->previewFrame(d->frameSlider->value());
        d->status->setText(d->result.frames.empty() ? QString()
            : QCoreApplication::translate("CGCS", "已恢复 · %1 帧").arg(d->result.frames.size()));
    } else d->initialPreview();
    if (!loaded) d->status->setText(QCoreApplication::translate("CGCS", "已保存的施工状态无法读取：%1。当前显示新建基准；重新计算后会保存新状态。").arg(error));
    const QScreen* screen = parent && parent->screen() ? parent->screen() : QApplication::primaryScreen();
    const QSize available = screen ? screen->availableGeometry().size() : QSize(1400, 900);
    resize(std::min(gt::ui::dp(1320), available.width() - 40), std::min(gt::ui::dp(900), available.height() - 60));
    setMinimumSize(gt::ui::dp(900), gt::ui::dp(620));
}

ConstructionSimulationDialog::~ConstructionSimulationDialog() = default;
QJsonObject ConstructionSimulationDialog::state() const { return d->state(); }
bool ConstructionSimulationDialog::isRunning() const { return d->running; }
void ConstructionSimulationDialog::setCurrentBaseline(const GuiModel& model, const QString& name) {
    d->currentBaseline = model;
    d->currentBaselineName = name;
    d->reset->setToolTip(QCoreApplication::translate("CGCS", "基准：%1；清空阶段与结果").arg(name));
}
const GuiModel& ConstructionSimulationDialog::baselineModel() const { return d->baseline; }
QString ConstructionSimulationDialog::baselineLabel() const { return d->baselineName; }
QJsonObject ConstructionSimulationDialog::planSettings() {
    if (!d->running) d->captureStage();
    return d->settings;
}
int ConstructionSimulationDialog::resultFrameCount() const { return static_cast<int>(d->result.frames.size()); }
bool ConstructionSimulationDialog::applyPlanSettings(const QJsonObject& settings, int focusStage, QString* error) {
    const auto refuse = [error](const QString& message) {
        if (error) *error = message;
        return false;
    };
    if (d->running) return refuse(QStringLiteral("施工过程正在计算，请等待计算结束或停止后再修改方案。"));
    if (d->editingDialog) return refuse(QStringLiteral("施工窗口有设置弹窗正在编辑，请先关闭该弹窗。"));
    if (!d->unreadableState.isEmpty())
        return refuse(QStringLiteral("已保存的施工存档无法读取；请先在施工窗口重新计算或重建基准。"));
    d->setPlaying(false);
    d->selectedMembers.clear();
    d->settings = settings;
    const int stageCount = static_cast<int>(settings.value(QStringLiteral("stages")).toArray().size());
    d->stageIndex = std::clamp(focusStage, -1, stageCount - 1);
    d->loadWidgets();
    // changed() 清除旧结果、刷新示意并发布新状态。
    d->changed();
    d->updateSelection();
    return true;
}
void ConstructionSimulationDialog::setRunBlocker(std::function<QString()> blocker) { d->runBlocker = std::move(blocker); }
void ConstructionSimulationDialog::setBaselineProvider(std::function<bool(GuiModel*, QString*)> provider) {
    d->baselineProvider = std::move(provider);
}
void ConstructionSimulationDialog::setDisplayAppearance(const SceneViewportWidget& source) {
    d->viewport->setDisplayStyle(source.displayStyle());
    auto options = d->viewport->displayOptions();
    options.showActualSections = source.displayOptions().showActualSections;
    options.showSolidEdges = source.displayOptions().showSolidEdges;
    d->viewport->setDisplayOptions(options);
}
void ConstructionSimulationDialog::closeEvent(QCloseEvent* event) {
    d->setPlaying(false);
    if (d->running) {
        d->closing = true;
        d->cancel.store(true);
        d->stop->setEnabled(false);
        d->status->setText(QCoreApplication::translate("CGCS", "正在停止计算，安全结束后自动关闭…"));
        event->ignore();
        return;
    }
    d->captureStage();
    d->publish();
    event->accept();
}
void ConstructionSimulationDialog::showEvent(QShowEvent* event) {
    QDialog::showEvent(event);
    if (!d->fittedAfterShow) {
        d->fittedAfterShow = true;
        // A constructor-time fit can run before splitter/OpenGL dimensions settle.
        QTimer::singleShot(0, this, [this]() { d->fitAllFrames(); });
    }
}
void ConstructionSimulationDialog::reject() { close(); }

