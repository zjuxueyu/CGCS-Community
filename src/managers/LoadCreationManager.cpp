#include <QCoreApplication>
#include "managers/LoadCreationManager.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QVBoxLayout>

#include <Eigen/Eigenvalues>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

QString targetLabelText(const LoadCreationManager::TargetInfo& targetInfo) {
    if (!targetInfo.isValid()) {
        return QCoreApplication::translate("CGCS", "未选择");
    }
    return QStringLiteral("%1 / %2").arg(targetInfo.ownerLabel, targetInfo.subnodeLabel);
}

QString targetSummaryText(const QVector<LoadCreationManager::TargetInfo>& targets) {
    if (targets.isEmpty()) {
        return QCoreApplication::translate("CGCS", "未选择");
    }
    if (targets.size() == 1) {
        return targetLabelText(targets.front());
    }
    return QCoreApplication::translate("CGCS", "已选择 %1 个目标").arg(targets.size());
}

QString lineTargetSummaryText(const QVector<LoadCreationManager::LineTargetInfo>& targets) {
    if (targets.isEmpty()) {
        return QCoreApplication::translate("CGCS", "未选择");
    }
    if (targets.size() == 1) {
        return targets.front().label;
    }
    return QCoreApplication::translate("CGCS", "已选择 %1 个索/杆/梁单元").arg(targets.size());
}

QString membraneTargetSummaryText(const QVector<LoadCreationManager::MembraneTargetInfo>& targets) {
    if (targets.isEmpty()) {
        return QCoreApplication::translate("CGCS", "未选择");
    }
    if (targets.size() == 1) {
        return targets.front().label;
    }
    return QCoreApplication::translate("CGCS", "已选择 %1 个膜单元").arg(targets.size());
}

QString chamberTargetSummaryText(const QVector<LoadCreationManager::MembraneTargetInfo>& targets) {
    if (targets.isEmpty()) {
        return QCoreApplication::translate("CGCS", "未选择");
    }
    return QCoreApplication::translate("CGCS", "气室 1 / 包含 %1 个膜单元").arg(targets.size());
}

std::vector<int> connectedType1MembraneRegion(const gt::model::GuiModel& model,
                                              const QVector<int>& seedElementIds) {
    std::unordered_set<int> seedSet;
    for (int id : seedElementIds) {
        if (id > 0) {
            seedSet.insert(id);
        }
    }
    if (seedSet.empty()) {
        return {};
    }

    std::unordered_map<int, const gt::model::Element*> membranes;
    std::map<std::pair<int, int>, std::vector<int>> edgeToElements;
    for (const gt::model::Element& element : model.elements()) {
        if (!gt::model::isMembraneElement(element) || element.analysisType != 1 || element.subnodeIds.size() != 3) {
            continue;
        }
        membranes.emplace(element.id, &element);
        for (int idx = 0; idx < 3; ++idx) {
            int a = element.subnodeIds[static_cast<std::size_t>(idx)];
            int b = element.subnodeIds[static_cast<std::size_t>((idx + 1) % 3)];
            if (a <= 0 || b <= 0 || a == b) {
                continue;
            }
            if (a > b) {
                std::swap(a, b);
            }
            edgeToElements[{a, b}].push_back(element.id);
        }
    }

    std::vector<int> stack;
    for (int id : seedSet) {
        if (membranes.find(id) != membranes.end()) {
            stack.push_back(id);
        }
    }
    std::unordered_set<int> visited;
    while (!stack.empty()) {
        const int id = stack.back();
        stack.pop_back();
        if (!visited.insert(id).second) {
            continue;
        }
        const gt::model::Element* element = membranes[id];
        for (int idx = 0; idx < 3; ++idx) {
            int a = element->subnodeIds[static_cast<std::size_t>(idx)];
            int b = element->subnodeIds[static_cast<std::size_t>((idx + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            const auto edgeIt = edgeToElements.find({a, b});
            if (edgeIt == edgeToElements.end()) {
                continue;
            }
            for (int neighborId : edgeIt->second) {
                if (visited.find(neighborId) == visited.end()) {
                    stack.push_back(neighborId);
                }
            }
        }
    }

    std::vector<int> result(visited.begin(), visited.end());
    std::sort(result.begin(), result.end());
    return result;
}

struct SurfaceInfo {
    int selectedCount = 0;
    int hullCount = 0;
    double area = 0.0;
    double rms = 0.0;
    bool valid = false;
};

SurfaceInfo computeSurfaceInfo(const gt::model::GuiModel& model,
                               const QVector<LoadCreationManager::TargetInfo>& targets) {
    SurfaceInfo info;
    info.selectedCount = targets.size();
    if (targets.size() < 3) {
        return info;
    }

    std::vector<gt::math::Vector3> points;
    points.reserve(targets.size());
    for (const auto& target : targets) {
        const gt::model::Subnode* subnode = model.findSubnode(target.subnodeId);
        if (subnode != nullptr) {
            points.push_back(subnode->preciseLocalCoord);
        }
    }
    if (points.size() < 3) {
        return info;
    }

    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    for (const auto& point : points) {
        origin += point;
    }
    origin /= static_cast<double>(points.size());

    gt::math::Matrix covariance = gt::math::Matrix::Zero(3, 3);
    for (const auto& point : points) {
        const gt::math::Vector3 centered = point - origin;
        covariance += centered * centered.transpose();
    }
    Eigen::SelfAdjointEigenSolver<gt::math::Matrix> solver(covariance);
    if (solver.info() != Eigen::Success) {
        return info;
    }
    gt::math::Vector3 normal = solver.eigenvectors().col(0);
    gt::math::Vector3 axisU = solver.eigenvectors().col(2);
    if (normal.norm() <= 1.0e-12 || axisU.norm() <= 1.0e-12) {
        return info;
    }
    normal.normalize();
    axisU -= normal * axisU.dot(normal);
    if (axisU.norm() <= 1.0e-12) {
        return info;
    }
    axisU.normalize();
    const gt::math::Vector3 axisV = normal.cross(axisU).normalized();

    struct P {
        double u = 0.0;
        double v = 0.0;
    };
    std::vector<P> projected;
    projected.reserve(points.size());
    double squaredDistanceSum = 0.0;
    for (const auto& point : points) {
        const gt::math::Vector3 relative = point - origin;
        squaredDistanceSum += std::pow(relative.dot(normal), 2.0);
        projected.push_back(P{relative.dot(axisU), relative.dot(axisV)});
    }
    std::sort(projected.begin(), projected.end(), [](const P& a, const P& b) {
        return std::abs(a.u - b.u) > 1.0e-12 ? a.u < b.u : a.v < b.v;
    });
    auto cross = [](const P& o, const P& a, const P& b) {
        return (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u);
    };
    std::vector<P> hull;
    for (const P& p : projected) {
        while (hull.size() >= 2 && cross(hull[hull.size() - 2], hull[hull.size() - 1], p) <= 1.0e-12) {
            hull.pop_back();
        }
        hull.push_back(p);
    }
    const std::size_t lowerSize = hull.size();
    for (auto it = projected.rbegin(); it != projected.rend(); ++it) {
        while (hull.size() > lowerSize && cross(hull[hull.size() - 2], hull[hull.size() - 1], *it) <= 1.0e-12) {
            hull.pop_back();
        }
        hull.push_back(*it);
    }
    if (!hull.empty()) {
        hull.pop_back();
    }
    if (hull.size() < 3) {
        return info;
    }
    double area2 = 0.0;
    for (std::size_t i = 0; i < hull.size(); ++i) {
        const P& a = hull[i];
        const P& b = hull[(i + 1) % hull.size()];
        area2 += a.u * b.v - b.u * a.v;
    }
    info.hullCount = static_cast<int>(hull.size());
    info.area = 0.5 * std::abs(area2);
    info.rms = std::sqrt(squaredDistanceSum / static_cast<double>(points.size()));
    info.valid = info.area > 1.0e-12;
    return info;
}

}

LoadCreationManager::LoadCreationManager(gt::model::GuiModel& guiModel,
                                         SceneViewportWidget* viewport,
                                         QWidget* ownerWidget,
                                         Callbacks callbacks)
    : QObject(ownerWidget)
    , guiModel_(guiModel)
    , viewport_(viewport)
    , ownerWidget_(ownerWidget)
    , callbacks_(std::move(callbacks)) {
    if (viewport_ != nullptr) {
        connect(viewport_, &SceneViewportWidget::subnodePicked,
                this, &LoadCreationManager::handleSubnodePicked);
        connect(viewport_, &SceneViewportWidget::elementPicked,
                this, &LoadCreationManager::handleElementPicked);
        connect(viewport_, &SceneViewportWidget::beamElementPicked,
                this, &LoadCreationManager::handleBeamElementPicked);
    }
}

LoadCreationManager::~LoadCreationManager() {
    close();
}

void LoadCreationManager::open() {
    ensureDialog();
    if (dialog_ == nullptr) {
        return;
    }
    gt::ui::placeDialogTopRight(dialog_, ownerWidget_);
    dialog_->show();
    dialog_->raise();
    dialog_->activateWindow();
    resetState();
    startPick();
}

void LoadCreationManager::openWithInitialSelection(const QVector<int>& subnodeIds) {
    open();
    if (!isOpen() || subnodeIds.isEmpty()) {
        return;
    }
    setTargetsFromSubnodeIds(subnodeIds);
    if (!currentTargets_.isEmpty()) {
        pickingTarget_ = false;
        if (viewport_ != nullptr) {
            viewport_->endPickMode();
        }
        setHint(QCoreApplication::translate("CGCS", "已选择 %1 个节点荷载目标，输入荷载分量后创建。")
                    .arg(currentTargets_.size()));
    }
}

void LoadCreationManager::openWithInitialElementSelection(const QVector<int>& elementIds,
                                                          const QVector<int>& beamElementIds,
                                                          LoadMode preferredMode) {
    open();
    if (!isOpen()) {
        return;
    }
    if (modeCombo_ != nullptr) {
        const int index = modeCombo_->findData(static_cast<int>(preferredMode));
        if (index >= 0) {
            modeCombo_->setCurrentIndex(index);
        }
    }
    setLineTargetsFromIds(elementIds, beamElementIds);
    if (!currentLineTargets_.isEmpty()) {
        pickingTarget_ = false;
        if (viewport_ != nullptr) {
            viewport_->endPickMode();
        }
        setHint(QCoreApplication::translate("CGCS", "已选择 %1 个温度荷载目标，输入 dT 和 alpha 后创建。")
                    .arg(currentLineTargets_.size()));
    }
}

void LoadCreationManager::setTargetsFromBoxSelection(const QVector<int>& subnodeIds) {
    if (!isOpen() || subnodeIds.isEmpty()) {
        return;
    }
    setTargetsFromSubnodeIds(subnodeIds);
    pickingTarget_ = false;
    if (viewport_ != nullptr) {
        viewport_->endPickMode();
    }
    setHint(QCoreApplication::translate("CGCS", "已框选 %1 个节点荷载目标，输入荷载分量后创建。")
                .arg(currentTargets_.size()));
}

void LoadCreationManager::setLineTargetsFromBoxSelection(const QVector<int>& elementIds,
                                                         const QVector<int>& beamElementIds) {
    if (!isOpen()) {
        return;
    }
    setLineTargetsFromIds(elementIds, beamElementIds);
    pickingTarget_ = false;
    if (viewport_ != nullptr) {
        viewport_->endPickMode();
    }
    setHint(QCoreApplication::translate("CGCS", "已框选 %1 个索/杆/梁荷载目标，输入荷载分量后创建。")
                .arg(currentLineTargets_.size()));
}

void LoadCreationManager::close() {
    clearViewportGuidance();
    if (callbacks_.clearStatusText) {
        callbacks_.clearStatusText();
    }
    QPointer<QDialog> dialogHandle = dialog_;
    dialog_ = nullptr;
    if (dialogHandle != nullptr) {
        dialogHandle->close();
        dialogHandle->deleteLater();
    }
}

bool LoadCreationManager::isOpen() const noexcept {
    return dialog_ != nullptr && dialog_->isVisible();
}

bool LoadCreationManager::isLineMode() const noexcept {
    return isElementTargetMode();
}

bool LoadCreationManager::isInflationMode() const noexcept {
    return mode_ == LoadMode::Inflation;
}

bool LoadCreationManager::isElementTargetMode() const noexcept {
    return mode_ == LoadMode::Line || mode_ == LoadMode::Temperature || mode_ == LoadMode::Inflation;
}

void LoadCreationManager::ensureDialog() {
    if (dialog_ != nullptr) {
        return;
    }
    buildDialog();
}

void LoadCreationManager::buildDialog() {
    dialog_ = new QDialog(ownerWidget_);
    dialog_->setWindowTitle(QCoreApplication::translate("CGCS", "创建荷载"));
    dialog_->setModal(false);
    dialog_->setWindowModality(Qt::NonModal);
    dialog_->setWindowFlag(Qt::WindowStaysOnTopHint, true);
    dialog_->resize(gt::ui::dps(400, 380));

    auto* rootLayout = new QVBoxLayout(dialog_);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "创建荷载"), dialog_);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* typeGroup = new QGroupBox(QCoreApplication::translate("CGCS", "荷载类型"), dialog_);
    auto* typeLayout = new QFormLayout(typeGroup);
    modeCombo_ = new QComboBox(typeGroup);
    modeCombo_->addItem(QCoreApplication::translate("CGCS", "节点荷载"), static_cast<int>(LoadMode::Point));
    modeCombo_->addItem(QCoreApplication::translate("CGCS", "线荷载"), static_cast<int>(LoadMode::Line));
    modeCombo_->addItem(QCoreApplication::translate("CGCS", "拟合面荷载"), static_cast<int>(LoadMode::FittedSurface));
    typeLayout->addRow(QCoreApplication::translate("CGCS", "荷载类型"), modeCombo_);
    modeCombo_->addItem(QCoreApplication::translate("CGCS", "温度荷载"), static_cast<int>(LoadMode::Temperature));
    modeCombo_->addItem(QCoreApplication::translate("CGCS", "充气压力荷载"), static_cast<int>(LoadMode::Inflation));
    rootLayout->addWidget(typeGroup);

    auto* targetGroup = new QGroupBox(QCoreApplication::translate("CGCS", "目标"), dialog_);
    auto* targetLayout = new QVBoxLayout(targetGroup);
    targetLabel_ = new QLabel(QCoreApplication::translate("CGCS", "目标：未选择"), targetGroup);
    targetLayout->addWidget(targetLabel_);
    fittedSurfaceInfoLabel_ = new QLabel(QCoreApplication::translate("CGCS", "拟合面：至少选择 3 个非共线节点。"), targetGroup);
    fittedSurfaceInfoLabel_->setWordWrap(true);
    targetLayout->addWidget(fittedSurfaceInfoLabel_);
    pickButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择目标"), targetGroup);
    targetLayout->addWidget(pickButton_, 0, Qt::AlignLeft);
    rootLayout->addWidget(targetGroup);

    auto* groupBox = new QGroupBox(QCoreApplication::translate("CGCS", "荷载组"), dialog_);
    auto* groupLayout = new QFormLayout(groupBox);
    groupCombo_ = new QComboBox(groupBox);
    newGroupNameEdit_ = new QLineEdit(groupBox);
    newGroupNameEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "荷载组 1"));
    groupLayout->addRow(QCoreApplication::translate("CGCS", "荷载组"), groupCombo_);
    groupLayout->addRow(QCoreApplication::translate("CGCS", "新组名称"), newGroupNameEdit_);
    rootLayout->addWidget(groupBox);

    auto* forceGroup = new QGroupBox(QCoreApplication::translate("CGCS", "荷载分量"), dialog_);
    auto* forceLayout = new QFormLayout(forceGroup);
    fxSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    fySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    fzSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, forceGroup);
    for (gt::ui::UnitValueWidget* spin : {fxSpin_, fySpin_, fzSpin_}) {
        spin->setRange(-1.0e12, 1.0e12);
        spin->setDecimals(6);
        spin->setSiValue(0.0);
    }
    forceLayout->addRow(QStringLiteral("X"), fxSpin_);
    forceLayout->addRow(QStringLiteral("Y"), fySpin_);
    forceLayout->addRow(QStringLiteral("Z"), fzSpin_);
    rootLayout->addWidget(forceGroup);
    forceGroup_ = forceGroup;

    temperatureGroup_ = new QGroupBox(QCoreApplication::translate("CGCS", "温度参数"), dialog_);
    auto* temperatureLayout = new QFormLayout(temperatureGroup_);
    deltaTemperatureSpin_ = new QDoubleSpinBox(temperatureGroup_);
    deltaTemperatureSpin_->setRange(-1.0e9, 1.0e9);
    deltaTemperatureSpin_->setDecimals(6);
    deltaTemperatureSpin_->setValue(0.0);
    thermalExpansionSpin_ = new QDoubleSpinBox(temperatureGroup_);
    thermalExpansionSpin_->setRange(-1.0, 1.0);
    thermalExpansionSpin_->setDecimals(12);
    thermalExpansionSpin_->setSingleStep(1.0e-6);
    thermalExpansionSpin_->setValue(1.2e-5);
    temperatureLayout->addRow(QStringLiteral("dT"), deltaTemperatureSpin_);
    temperatureLayout->addRow(QStringLiteral("alpha"), thermalExpansionSpin_);
    rootLayout->addWidget(temperatureGroup_);

    inflationGroup_ = new QGroupBox(QCoreApplication::translate("CGCS", "充气参数"), dialog_);
    auto* inflationLayout = new QFormLayout(inflationGroup_);
    inflationPressureModeCombo_ = new QComboBox(inflationGroup_);
    inflationPressureModeCombo_->addItem(QCoreApplication::translate("CGCS", "恒定压差"), static_cast<int>(gt::model::InflationPressureMode::ConstantPressure));
    inflationPressureModeCombo_->addItem(QCoreApplication::translate("CGCS", "封闭气体"), static_cast<int>(gt::model::InflationPressureMode::SealedGas));
    inflationPressureSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::SurfaceLoad, inflationGroup_);
    inflationPressureSpin_->setRange(-1.0e9, 1.0e9);
    inflationPressureSpin_->setDecimals(6);
    inflationPressureSpin_->setUnitId(QStringLiteral("kPa"));
    inflationPressureSpin_->setSiValue(0.0);
    inflationExternalPressureSpin_ = new QDoubleSpinBox(inflationGroup_);
    inflationExternalPressureSpin_->setRange(0.0, 1.0e9);
    inflationExternalPressureSpin_->setDecimals(6);
    inflationExternalPressureSpin_->setValue(101325.0);
    inflationReferenceVolumeDeltaSpin_ = new QDoubleSpinBox(inflationGroup_);
    inflationReferenceVolumeDeltaSpin_->setRange(-1.0e12, 1.0e12);
    inflationReferenceVolumeDeltaSpin_->setDecimals(9);
    inflationReferenceVolumeDeltaSpin_->setValue(0.0);
    inflationGasTemperatureSpin_ = new QDoubleSpinBox(inflationGroup_);
    inflationGasTemperatureSpin_->setRange(1.0, 1.0e5);
    inflationGasTemperatureSpin_->setDecimals(3);
    inflationGasTemperatureSpin_->setValue(293.15);
    inflationVolumeRegularizationSpin_ = new QDoubleSpinBox(inflationGroup_);
    inflationVolumeRegularizationSpin_->setRange(0.0, 1.0e12);
    inflationVolumeRegularizationSpin_->setDecimals(12);
    inflationVolumeRegularizationSpin_->setValue(0.0);
    inflationClosureModeCombo_ = new QComboBox(inflationGroup_);
    inflationClosureModeCombo_->addItem(QCoreApplication::translate("CGCS", "闭合膜壳"), static_cast<int>(gt::model::InflationClosureMode::ClosedSurface));
    inflationClosureModeCombo_->addItem(QCoreApplication::translate("CGCS", "自动平面封底"), static_cast<int>(gt::model::InflationClosureMode::AutoPlanarCap));
    inflationReverseDirectionCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "反向"), inflationGroup_);
    inflationInfoLabel_ = new QLabel(QCoreApplication::translate("CGCS", "充气：请选择气室（点选或框选气室膜面）。"), inflationGroup_);
    inflationInfoLabel_->setWordWrap(true);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "模式"), inflationPressureModeCombo_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "初始压差"), inflationPressureSpin_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "外界压力 Pa"), inflationExternalPressureSpin_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "体积差 ΔV m3"), inflationReferenceVolumeDeltaSpin_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "温度 K"), inflationGasTemperatureSpin_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "体积正则 m3"), inflationVolumeRegularizationSpin_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "封闭方式"), inflationClosureModeCombo_);
    inflationLayout->addRow(QCoreApplication::translate("CGCS", "方向"), inflationReverseDirectionCheck_);
    inflationLayout->addRow(inflationInfoLabel_);
    rootLayout->addWidget(inflationGroup_);

    auto* buttonRow = new QHBoxLayout();
    applyButton_ = new QPushButton(QCoreApplication::translate("CGCS", "创建荷载"), dialog_);
    buttonRow->addWidget(applyButton_);
    buttonRow->addStretch(1);
    rootLayout->addLayout(buttonRow);

    auto* closeBox = new QDialogButtonBox(QDialogButtonBox::Close, dialog_);
    connect(closeBox, &QDialogButtonBox::rejected, this, [this]() { close(); });
    rootLayout->addWidget(closeBox);

    connect(pickButton_, &QPushButton::clicked, this, [this]() { startPick(); });
    connect(modeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateModeState(); });
    connect(inflationPressureModeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateModeState(); });
    connect(inflationClosureModeCombo_, &QComboBox::currentIndexChanged, this, [this]() {
        refreshInflationInfo();
        refreshPreview();
    });
    connect(inflationReferenceVolumeDeltaSpin_,
            qOverload<double>(&QDoubleSpinBox::valueChanged),
            this,
            [this]() { refreshInflationInfo(); });
    connect(groupCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateGroupState(); });
    connect(applyButton_, &QPushButton::clicked, this, &LoadCreationManager::applyLoad);
    connect(dialog_, &QDialog::finished, this, [this](int) {
        clearViewportGuidance();
        if (callbacks_.clearStatusText) {
            callbacks_.clearStatusText();
        }
        if (dialog_ != nullptr) {
            dialog_->deleteLater();
            dialog_ = nullptr;
        }
    });

    gt::ui::finalizeDialogWindow(dialog_, ownerWidget_, QSize(400, 380));
    updateModeState();
}

void LoadCreationManager::resetState() {
    currentTargets_.clear();
    currentLineTargets_.clear();
    currentMembraneTargets_.clear();
    pickingTarget_ = false;
    updateModeState();
    if (groupCombo_ != nullptr) {
        groupCombo_->clear();
        for (const auto& group : guiModel_.loadGroups()) {
            if (group.autoGenerated) {
                continue;
            }
            groupCombo_->addItem(group.name, group.id);
        }
        groupCombo_->addItem(QCoreApplication::translate("CGCS", "新建荷载组..."), -1);
        if (groupCombo_->count() > 1) {
            groupCombo_->setCurrentIndex(0);
        }
    }
    if (newGroupNameEdit_ != nullptr) {
        newGroupNameEdit_->clear();
    }
    refreshLabels();
    refreshPreview();
    updateGroupState();
}

void LoadCreationManager::refreshLabels() {
    if (targetLabel_ != nullptr) {
        const QString targetText =
            mode_ == LoadMode::Inflation
                ? chamberTargetSummaryText(currentMembraneTargets_)
                : (isElementTargetMode()
                       ? lineTargetSummaryText(currentLineTargets_)
                       : targetSummaryText(currentTargets_));
        targetLabel_->setText(QCoreApplication::translate("CGCS", "目标：%1").arg(targetText));
    }
    refreshFittedSurfaceInfo();
    refreshInflationInfo();
}

void LoadCreationManager::refreshPreview() {
    if (viewport_ == nullptr) {
        return;
    }
    QVector<SceneViewportWidget::PreviewMarker> markers;
    QVector<SceneViewportWidget::PreviewSegment> segments;
    QVector<int> highlightedOwners;
    if (mode_ == LoadMode::Inflation) {
        viewport_->setConstraintPreview({}, {});
        viewport_->setHighlightedOwnerIds({});
        QVector<SceneViewportWidget::InflationChamberPreview> chambers;
        std::vector<int> elementIds;
        elementIds.reserve(currentMembraneTargets_.size());
        for (const MembraneTargetInfo& target : currentMembraneTargets_) {
            if (target.isValid()) {
                elementIds.push_back(target.elementId);
            }
        }
        if (!elementIds.empty()) {
            SceneViewportWidget::InflationChamberPreview chamber;
            chamber.id = 1;
            chamber.targetMembraneElementIds = elementIds;
            chamber.closureMode = inflationClosureModeCombo_ != nullptr
                                      ? static_cast<gt::model::InflationClosureMode>(
                                            inflationClosureModeCombo_->currentData().toInt())
                                      : gt::model::InflationClosureMode::ClosedSurface;
            chamber.label = QStringLiteral("气室");
            chambers.push_back(chamber);
        }
        viewport_->setInflationChamberPreview(chambers);
        return;
    }
    viewport_->setInflationChamberPreview({});
    if (isElementTargetMode()) {
        for (const LineTargetInfo& target : currentLineTargets_) {
            if (!target.isValid()) {
                continue;
            }
            if (target.kind == gt::model::LineLoadTargetKind::BeamElement) {
                const gt::model::BeamElement* beam = guiModel_.findBeamElement(target.elementId);
                if (beam == nullptr || !beam->enabled) {
                    continue;
                }
                SceneViewportWidget::PreviewSegment segment;
                segment.startSubnodeId = beam->startSubnodeId;
                segment.endSubnodeId = beam->endSubnodeId;
                segment.color = QColor(255, 210, 86);
                segment.style = Qt::SolidLine;
                segments.push_back(segment);
                continue;
            }

            const gt::model::Element* element = guiModel_.findElement(target.elementId);
            if (element == nullptr || !gt::model::isLineElement(*element) || element->subnodeIds.size() < 2) {
                continue;
            }
            for (std::size_t idx = 0; idx + 1 < element->subnodeIds.size(); ++idx) {
                SceneViewportWidget::PreviewSegment segment;
                segment.startSubnodeId = element->subnodeIds[idx];
                segment.endSubnodeId = element->subnodeIds[idx + 1];
                segment.color = QColor(255, 210, 86);
                segment.style = Qt::SolidLine;
                segments.push_back(segment);
            }
        }
        viewport_->setConstraintPreview({}, segments);
        viewport_->setHighlightedOwnerIds({});
        return;
    }
    for (const TargetInfo& target : currentTargets_) {
        if (!target.isValid()) {
            continue;
        }
        SceneViewportWidget::PreviewMarker marker;
        marker.subnodeId = target.subnodeId;
        marker.label = QStringLiteral("L");
        marker.color = QColor(255, 210, 86);
        markers.push_back(marker);
        if (!highlightedOwners.contains(target.ownerId)) {
            highlightedOwners.push_back(target.ownerId);
        }
    }
    viewport_->setConstraintPreview(markers, {});
    viewport_->setHighlightedOwnerIds(highlightedOwners);
}

void LoadCreationManager::clearViewportGuidance() {
    if (viewport_ == nullptr) {
        return;
    }
    viewport_->endPickMode();
    viewport_->setConstraintPreview({}, {});
    viewport_->setInflationChamberPreview({});
    viewport_->setHighlightedOwnerIds({});
    viewport_->setOperationHint(QString());
}

void LoadCreationManager::setHint(const QString& text) {
    if (viewport_ != nullptr) {
        viewport_->setOperationHint(text);
    }
    if (callbacks_.setStatusText) {
        callbacks_.setStatusText(text);
    }
}

void LoadCreationManager::showInflationError(const QString& text) {
    const QString message = text.trimmed().isEmpty()
                                ? QCoreApplication::translate("CGCS", "充气荷载创建失败。")
                                : text.trimmed();
    setHint(message);
    QWidget* parent = dialog_ != nullptr ? dialog_.data() : ownerWidget_.data();
    QMessageBox::warning(parent, QCoreApplication::translate("CGCS", "充气荷载"), message);
}

void LoadCreationManager::startPick() {
    pickingTarget_ = true;
    refreshPreview();
    if (viewport_ != nullptr) {
        if (isElementTargetMode()) {
            viewport_->beginElementPick(mode_ == LoadMode::Inflation
                                            ? QCoreApplication::translate("CGCS", "充气荷载：点选或框选气室。")
                                            : QCoreApplication::translate("CGCS", "线荷载：框选或点选索/杆/梁单元。"));
        } else {
            viewport_->beginSubnodePick(QCoreApplication::translate("CGCS", "荷载：点选或框选目标节点。"));
        }
    }
    setHint(isElementTargetMode()
                ? (mode_ == LoadMode::Inflation
                       ? QCoreApplication::translate("CGCS", "充气荷载：点选或框选气室。")
                       : QCoreApplication::translate("CGCS", "线荷载：框选或点选索/杆/梁单元。"))
                : QCoreApplication::translate("CGCS", "荷载：点选或框选目标节点。"));
}

LoadCreationManager::TargetInfo LoadCreationManager::resolveTarget(int subnodeId) const {
    TargetInfo target;
    const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
    if (subnode == nullptr || !guiModel_.isInteractiveSubnode(subnodeId)) {
        return target;
    }
    target.subnodeId = subnode->id;
    target.ownerId = guiModel_.ownerNodeIdForSubnode(subnodeId);
    target.subnodeLabel = subnode->name;
    const gt::model::GeneralizedNode* owner = guiModel_.findGeneralizedNode(target.ownerId);
    target.ownerLabel = owner == nullptr ? QCoreApplication::translate("CGCS", "未知节点") : owner->name;
    return target;
}

void LoadCreationManager::setTargetsFromSubnodeIds(const QVector<int>& subnodeIds) {
    currentTargets_.clear();
    currentTargets_.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        const TargetInfo target = resolveTarget(subnodeId);
        if (!target.isValid()) {
            continue;
        }
        bool duplicate = false;
        for (const TargetInfo& existing : currentTargets_) {
            if (existing.subnodeId == target.subnodeId) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            currentTargets_.push_back(target);
        }
    }
    refreshLabels();
    refreshPreview();
}

void LoadCreationManager::setLineTargetsFromIds(const QVector<int>& elementIds,
                                                const QVector<int>& beamElementIds) {
    currentLineTargets_.clear();
    QSet<QString> seen;
    for (int elementId : elementIds) {
        const gt::model::Element* element = guiModel_.findElement(elementId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            continue;
        }
        if (mode_ == LoadMode::Temperature && element->analysisType != 1) {
            continue;
        }
        const QString key = QStringLiteral("L%1").arg(elementId);
        if (seen.contains(key)) {
            continue;
        }
        seen.insert(key);
        currentLineTargets_.push_back(LineTargetInfo{
            gt::model::LineLoadTargetKind::LineElement,
            elementId,
            QCoreApplication::translate("CGCS", "索/杆单元 %1").arg(elementId)
        });
    }
    for (int beamElementId : beamElementIds) {
        const gt::model::BeamElement* beam = guiModel_.findBeamElement(beamElementId);
        if (beam == nullptr || !beam->enabled) {
            continue;
        }
        const QString key = QStringLiteral("B%1").arg(beamElementId);
        if (seen.contains(key)) {
            continue;
        }
        seen.insert(key);
        currentLineTargets_.push_back(LineTargetInfo{
            gt::model::LineLoadTargetKind::BeamElement,
            beamElementId,
            QCoreApplication::translate("CGCS", "梁 %1").arg(beamElementId)
        });
    }
    refreshLabels();
    refreshPreview();
}

void LoadCreationManager::setMembraneTargetsFromBoxSelection(const QVector<int>& elementIds) {
    currentMembraneTargets_.clear();
    const std::vector<int> expandedRegion = connectedType1MembraneRegion(guiModel_, elementIds);
    QSet<int> seen;
    for (int elementId : expandedRegion) {
        const gt::model::Element* element = guiModel_.findElement(elementId);
        if (element == nullptr || !gt::model::isMembraneElement(*element) || element->analysisType != 1
            || element->subnodeIds.size() != 3 || seen.contains(elementId)) {
            continue;
        }
        seen.insert(elementId);
        currentMembraneTargets_.push_back(MembraneTargetInfo{
            elementId,
            QCoreApplication::translate("CGCS", "气室膜单元 %1").arg(elementId)
        });
    }
    refreshLabels();
    refreshPreview();
    if (!currentMembraneTargets_.isEmpty()) {
        setHint(QCoreApplication::translate("CGCS", "气室已选择，包含 %1 个膜单元。").arg(currentMembraneTargets_.size()));
    }
}

void LoadCreationManager::updateGroupState() {
    if (groupCombo_ == nullptr || newGroupNameEdit_ == nullptr) {
        return;
    }
    newGroupNameEdit_->setEnabled(groupCombo_->currentData().toInt() < 0);
}

void LoadCreationManager::updateModeState() {
    const LoadMode previousMode = mode_;
    mode_ = modeCombo_ != nullptr
                ? static_cast<LoadMode>(modeCombo_->currentData().toInt())
                : LoadMode::Point;
    const gt::units::Quantity quantity =
        mode_ == LoadMode::FittedSurface
            ? gt::units::Quantity::SurfaceLoad
            : (mode_ == LoadMode::Line ? gt::units::Quantity::DistributedLineLoad : gt::units::Quantity::Force);
    for (gt::ui::UnitValueWidget* spin : {fxSpin_, fySpin_, fzSpin_}) {
        if (spin == nullptr) {
            continue;
        }
        const double value = spin->siValue();
        spin->setQuantity(quantity, value);
    }
    if (forceGroup_ != nullptr) {
        forceGroup_->setVisible(mode_ != LoadMode::Temperature && mode_ != LoadMode::Inflation);
    }
    if (temperatureGroup_ != nullptr) {
        temperatureGroup_->setVisible(mode_ == LoadMode::Temperature);
    }
    if (inflationGroup_ != nullptr) {
        inflationGroup_->setVisible(mode_ == LoadMode::Inflation);
    }
    const bool sealedGas =
        mode_ == LoadMode::Inflation
        && inflationPressureModeCombo_ != nullptr
        && static_cast<gt::model::InflationPressureMode>(inflationPressureModeCombo_->currentData().toInt())
               == gt::model::InflationPressureMode::SealedGas;
    for (QWidget* widget : {static_cast<QWidget*>(inflationExternalPressureSpin_),
                            static_cast<QWidget*>(inflationReferenceVolumeDeltaSpin_),
                            static_cast<QWidget*>(inflationGasTemperatureSpin_),
                            static_cast<QWidget*>(inflationVolumeRegularizationSpin_)}) {
        if (widget != nullptr) {
            widget->setVisible(sealedGas);
            if (auto* form = qobject_cast<QFormLayout*>(inflationGroup_->layout());
                form != nullptr && form->labelForField(widget) != nullptr) {
                form->labelForField(widget)->setVisible(sealedGas);
            }
        }
    }
    if (previousMode != mode_) {
        currentTargets_.clear();
        currentLineTargets_.clear();
        currentMembraneTargets_.clear();
        refreshPreview();
    }
    refreshLabels();
    refreshFittedSurfaceInfo();
    if (pickingTarget_ && previousMode != mode_ && viewport_ != nullptr) {
        if (isElementTargetMode()) {
            viewport_->beginElementPick(mode_ == LoadMode::Inflation
                                             ? QCoreApplication::translate("CGCS", "充气荷载：点选或框选气室。")
                                             : QCoreApplication::translate("CGCS", "请选择一个或多个索/杆/梁单元。"));
        } else {
            viewport_->beginSubnodePick(QCoreApplication::translate("CGCS", "请选择一个或多个目标节点。"));
        }
    }
}

void LoadCreationManager::refreshFittedSurfaceInfo() {
    if (fittedSurfaceInfoLabel_ == nullptr) {
        return;
    }
    fittedSurfaceInfoLabel_->setVisible(mode_ == LoadMode::FittedSurface);
    if (mode_ != LoadMode::FittedSurface) {
        return;
    }
    const SurfaceInfo info = computeSurfaceInfo(guiModel_, currentTargets_);
    if (!info.valid) {
        fittedSurfaceInfoLabel_->setText(QCoreApplication::translate("CGCS", "拟合面：至少选择 3 个非共线节点。当前选择 %1 个。")
                                             .arg(info.selectedCount));
        return;
    }
    fittedSurfaceInfoLabel_->setText(QCoreApplication::translate("CGCS", "拟合面：选择 %1 个点，凸包 %2 个点，面积 %3 m2，RMS 偏差 %4 m。")
                                         .arg(info.selectedCount)
                                         .arg(info.hullCount)
                                         .arg(info.area, 0, 'g', 6)
                                         .arg(info.rms, 0, 'g', 6));
}

void LoadCreationManager::refreshInflationInfo() {
    if (inflationInfoLabel_ == nullptr) {
        return;
    }
    inflationInfoLabel_->setVisible(mode_ == LoadMode::Inflation);
    if (mode_ != LoadMode::Inflation) {
        return;
    }
    int validCount = 0;
    for (const MembraneTargetInfo& target : currentMembraneTargets_) {
        const gt::model::Element* element = guiModel_.findElement(target.elementId);
        if (element != nullptr && gt::model::isMembraneElement(*element) && element->analysisType == 1) {
            ++validCount;
        }
    }
    if (validCount <= 0) {
        inflationInfoLabel_->setText(QCoreApplication::translate("CGCS", "充气：请选择气室（点选或框选气室膜面）。"));
        return;
    }
    const auto closureMode =
        inflationClosureModeCombo_ != nullptr
            ? static_cast<gt::model::InflationClosureMode>(inflationClosureModeCombo_->currentData().toInt())
            : gt::model::InflationClosureMode::ClosedSurface;
    std::vector<int> elementIds;
    elementIds.reserve(currentMembraneTargets_.size());
    for (const MembraneTargetInfo& target : currentMembraneTargets_) {
        if (target.isValid()) {
            elementIds.push_back(target.elementId);
        }
    }
    double currentVolume = 0.0;
    QString errorMessage;
    if (!guiModel_.inflationCavityVolume(elementIds, closureMode, &currentVolume, &errorMessage)) {
        inflationInfoLabel_->setText(
            QCoreApplication::translate("CGCS", "气室：包含 %1 个 type1 膜单元。\n当前体积：无法计算（%2）")
                .arg(validCount)
                .arg(errorMessage));
        return;
    }
    const auto pressureMode =
        inflationPressureModeCombo_ != nullptr
            ? static_cast<gt::model::InflationPressureMode>(inflationPressureModeCombo_->currentData().toInt())
            : gt::model::InflationPressureMode::ConstantPressure;
    if (pressureMode == gt::model::InflationPressureMode::ConstantPressure) {
        inflationInfoLabel_->setText(
            QCoreApplication::translate("CGCS", "气室：包含 %1 个 type1 膜单元。\n当前体积：%2 m3")
                .arg(validCount)
                .arg(currentVolume, 0, 'g', 9));
        return;
    }
    const double volumeDelta =
        inflationReferenceVolumeDeltaSpin_ != nullptr ? inflationReferenceVolumeDeltaSpin_->value() : 0.0;
    inflationInfoLabel_->setText(
        QCoreApplication::translate("CGCS", "气室：包含 %1 个 type1 膜单元。\n当前体积：%2 m3\n体积差 ΔV：%3 m3\n参考体积：%4 m3")
            .arg(validCount)
            .arg(currentVolume, 0, 'g', 9)
            .arg(volumeDelta, 0, 'g', 9)
            .arg(currentVolume + volumeDelta, 0, 'g', 9));
}

void LoadCreationManager::handleSubnodePicked(int subnodeId) {
    if (!isOpen() || !pickingTarget_) {
        return;
    }

    const TargetInfo target = resolveTarget(subnodeId);
    if (!target.isValid()) {
        setHint(QCoreApplication::translate("CGCS", "请选择有效节点。"));
        return;
    }

    currentTargets_ = {target};
    pickingTarget_ = false;
    refreshLabels();
    refreshPreview();
    if (viewport_ != nullptr) {
        viewport_->endPickMode();
    }
    setHint(QCoreApplication::translate("CGCS", "目标已选择，输入荷载分量后创建。"));
}

void LoadCreationManager::handleElementPicked(int elementId) {
    if (!isOpen() || !pickingTarget_ || !isElementTargetMode()) {
        return;
    }
    if (mode_ == LoadMode::Inflation) {
        setMembraneTargetsFromBoxSelection(QVector<int>{elementId});
        if (currentMembraneTargets_.isEmpty()) {
            setHint(QCoreApplication::translate("CGCS", "请选择有效气室。"));
            return;
        }
        pickingTarget_ = false;
        if (viewport_ != nullptr) {
            viewport_->endPickMode();
        }
        setHint(QCoreApplication::translate("CGCS", "气室已选择，输入压力后创建。"));
        return;
    }
    setLineTargetsFromIds(QVector<int>{elementId}, {});
    if (currentLineTargets_.isEmpty()) {
        setHint(QCoreApplication::translate("CGCS", "请选择有效索/杆单元，梁单元请用框选。"));
        return;
    }
    pickingTarget_ = false;
    if (viewport_ != nullptr) {
        viewport_->endPickMode();
    }
    setHint(QCoreApplication::translate("CGCS", "线荷载目标已选择，输入线荷载分量后创建。"));
}

void LoadCreationManager::handleBeamElementPicked(int beamElementId) {
    if (!isOpen() || !pickingTarget_ || !isElementTargetMode()) {
        return;
    }
    if (mode_ == LoadMode::Inflation) {
        setHint(QCoreApplication::translate("CGCS", "充气荷载请选择气室，不支持梁单元。"));
        return;
    }
    setLineTargetsFromIds({}, QVector<int>{beamElementId});
    if (currentLineTargets_.isEmpty()) {
        setHint(QCoreApplication::translate("CGCS", "请选择有效梁单元。"));
        return;
    }
    pickingTarget_ = false;
    if (viewport_ != nullptr) {
        viewport_->endPickMode();
    }
    setHint(QCoreApplication::translate("CGCS", "线荷载目标已选择，输入线荷载分量后创建。"));
}

void LoadCreationManager::applyLoad() {
    if (mode_ == LoadMode::Inflation && currentMembraneTargets_.isEmpty()) {
        showInflationError(QCoreApplication::translate("CGCS", "请先选择一个气室。"));
        return;
    }
    if (isElementTargetMode() && mode_ != LoadMode::Inflation && currentLineTargets_.isEmpty()) {
        setHint(QCoreApplication::translate("CGCS", "请先选择一个或多个索/杆/梁单元。"));
        return;
    }
    if (!isElementTargetMode() && currentTargets_.isEmpty()) {
        setHint(QCoreApplication::translate("CGCS", "请先选择一个或多个目标节点。"));
        return;
    }
    if (mode_ == LoadMode::FittedSurface && currentTargets_.size() < 3) {
        setHint(QCoreApplication::translate("CGCS", "拟合面荷载至少需要 3 个目标节点。"));
        return;
    }

    int groupId = groupCombo_ != nullptr ? groupCombo_->currentData().toInt() : 0;
    if (groupId <= 0) {
        QString groupName = newGroupNameEdit_ != nullptr ? newGroupNameEdit_->text().trimmed() : QString();
        if (groupName.isEmpty()) {
            groupName = QCoreApplication::translate("CGCS", "荷载组 %1").arg(static_cast<int>(guiModel_.loadGroups().size()) + 1);
        }
        if (callbacks_.captureUndoSnapshot) {
            if (!callbacks_.captureUndoSnapshot()) {
                return;
            }
        }
        groupId = guiModel_.addLoadGroup(groupName, false);
    } else if (callbacks_.captureUndoSnapshot) {
        if (!callbacks_.captureUndoSnapshot()) {
            return;
        }
    }

    const QVector3D force(static_cast<float>(fxSpin_ != nullptr ? fxSpin_->siValue() : 0.0),
                          static_cast<float>(fySpin_ != nullptr ? fySpin_->siValue() : 0.0),
                          static_cast<float>(fzSpin_ != nullptr ? fzSpin_->siValue() : 0.0));
    int createdCount = 0;
    if (mode_ == LoadMode::Line) {
        const int firstLoadIndex = static_cast<int>(guiModel_.lineLoads().size()) + 1;
        for (const LineTargetInfo& target : currentLineTargets_) {
            if (!target.isValid()) {
                continue;
            }
            QString errorMessage;
            const int loadId = guiModel_.addLineLoad(QCoreApplication::translate("CGCS", "线荷载 %1").arg(firstLoadIndex + createdCount),
                                                     target.kind,
                                                     target.elementId,
                                                     groupId,
                                                     force,
                                                     &errorMessage);
            if (loadId > 0) {
                ++createdCount;
            } else if (!errorMessage.isEmpty()) {
                setHint(errorMessage);
            }
        }
    } else if (mode_ == LoadMode::Temperature) {
        const double dT = deltaTemperatureSpin_ != nullptr ? deltaTemperatureSpin_->value() : 0.0;
        const double alpha = thermalExpansionSpin_ != nullptr ? thermalExpansionSpin_->value() : 1.2e-5;
        if (!(1.0 + dT * alpha > 1.0e-12)) {
            if (callbacks_.discardUndoSnapshot) {
                callbacks_.discardUndoSnapshot();
            }
            setHint(QCoreApplication::translate("CGCS", "温度荷载参数无效：需要 1 + alpha*dT > 0。"));
            return;
        }
        std::vector<gt::model::TemperatureLoadTarget> targets;
        targets.reserve(currentLineTargets_.size());
        for (const LineTargetInfo& target : currentLineTargets_) {
            if (!target.isValid()) {
                continue;
            }
            gt::model::TemperatureLoadTarget tempTarget;
            tempTarget.kind = target.kind == gt::model::LineLoadTargetKind::BeamElement
                                  ? gt::model::TemperatureLoadTargetKind::BeamElement
                                  : gt::model::TemperatureLoadTargetKind::LineElement;
            tempTarget.elementId = target.elementId;
            targets.push_back(tempTarget);
        }
        QString errorMessage;
        const int loadId = guiModel_.addTemperatureLoad(
            QCoreApplication::translate("CGCS", "温度荷载 %1").arg(static_cast<int>(guiModel_.temperatureLoads().size()) + 1),
            targets,
            groupId,
            dT,
            alpha,
            &errorMessage);
        if (loadId > 0) {
            createdCount = 1;
        } else {
            if (callbacks_.discardUndoSnapshot) {
                callbacks_.discardUndoSnapshot();
            }
            setHint(errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "温度荷载创建失败。") : errorMessage);
            return;
        }
    } else if (mode_ == LoadMode::Inflation) {
        std::vector<int> elementIds;
        elementIds.reserve(currentMembraneTargets_.size());
        for (const MembraneTargetInfo& target : currentMembraneTargets_) {
            if (target.isValid()) {
                elementIds.push_back(target.elementId);
            }
        }
        const auto pressureMode =
            inflationPressureModeCombo_ != nullptr
                ? static_cast<gt::model::InflationPressureMode>(inflationPressureModeCombo_->currentData().toInt())
                : gt::model::InflationPressureMode::ConstantPressure;
        const auto closureMode =
            inflationClosureModeCombo_ != nullptr
                ? static_cast<gt::model::InflationClosureMode>(inflationClosureModeCombo_->currentData().toInt())
                : gt::model::InflationClosureMode::ClosedSurface;
        const double pressure = inflationPressureSpin_ != nullptr ? inflationPressureSpin_->siValue() : 0.0;
        const double externalPressure =
            inflationExternalPressureSpin_ != nullptr ? inflationExternalPressureSpin_->value() : 101325.0;
        const double volumeDelta =
            inflationReferenceVolumeDeltaSpin_ != nullptr ? inflationReferenceVolumeDeltaSpin_->value() : 0.0;
        double referenceVolume = 0.0;
        if (pressureMode == gt::model::InflationPressureMode::SealedGas) {
            double currentVolume = 0.0;
            QString volumeError;
            if (!guiModel_.inflationCavityVolume(elementIds, closureMode, &currentVolume, &volumeError)) {
                if (callbacks_.discardUndoSnapshot) {
                    callbacks_.discardUndoSnapshot();
                }
                showInflationError(volumeError.isEmpty() ? QCoreApplication::translate("CGCS", "无法计算当前气室体积。") : volumeError);
                return;
            }
            referenceVolume = currentVolume + volumeDelta;
            if (!(referenceVolume > 1.0e-8)) {
                if (callbacks_.discardUndoSnapshot) {
                    callbacks_.discardUndoSnapshot();
                }
                showInflationError(QCoreApplication::translate("CGCS", "封闭气体荷载要求 当前体积 + 体积差 > 0。"));
                return;
            }
        }
        const double gasTemperature =
            inflationGasTemperatureSpin_ != nullptr ? inflationGasTemperatureSpin_->value() : 293.15;
        const double regularization =
            inflationVolumeRegularizationSpin_ != nullptr ? inflationVolumeRegularizationSpin_->value() : 0.0;
        const bool reverse =
            inflationReverseDirectionCheck_ != nullptr && inflationReverseDirectionCheck_->isChecked();
        QString errorMessage;
        const int loadId = guiModel_.addInflationLoad(
            QCoreApplication::translate("CGCS", "充气荷载 %1").arg(static_cast<int>(guiModel_.inflationLoads().size()) + 1),
            elementIds,
            groupId,
            pressureMode,
            pressure,
            externalPressure,
            referenceVolume,
            gasTemperature,
            regularization,
            closureMode,
            reverse,
            &errorMessage);
        if (loadId > 0) {
            createdCount = 1;
        } else {
            if (callbacks_.discardUndoSnapshot) {
                callbacks_.discardUndoSnapshot();
            }
            showInflationError(errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "充气荷载创建失败。") : errorMessage);
            return;
        }
    } else if (mode_ == LoadMode::FittedSurface) {
        std::vector<int> subnodeIds;
        subnodeIds.reserve(currentTargets_.size());
        for (const TargetInfo& target : currentTargets_) {
            if (target.isValid()) {
                subnodeIds.push_back(target.subnodeId);
            }
        }
        QString errorMessage;
        const int loadId = guiModel_.addFittedSurfaceLoad(
            QCoreApplication::translate("CGCS", "拟合面荷载 %1").arg(static_cast<int>(guiModel_.surfaceLoads().size()) + 1),
            subnodeIds,
            groupId,
            force,
            &errorMessage);
        if (loadId > 0) {
            ++createdCount;
        } else {
            if (callbacks_.discardUndoSnapshot) {
                callbacks_.discardUndoSnapshot();
            }
            setHint(errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "拟合面荷载创建失败。") : errorMessage);
            return;
        }
    } else {
        const int firstLoadIndex = static_cast<int>(guiModel_.loads().size()) + 1;
        for (const TargetInfo& target : currentTargets_) {
            if (!target.isValid()) {
                continue;
            }
            const int loadId = guiModel_.addPointLoad(QCoreApplication::translate("CGCS", "节点荷载 %1").arg(firstLoadIndex + createdCount),
                                                      target.subnodeId,
                                                      groupId,
                                                      force);
            if (loadId > 0) {
                ++createdCount;
            }
        }
    }

    if (callbacks_.refreshModelView) {
        callbacks_.refreshModelView();
    }
    setHint(QCoreApplication::translate("CGCS", "已创建 %1 个荷载。").arg(createdCount));
    resetState();
    startPick();
}
