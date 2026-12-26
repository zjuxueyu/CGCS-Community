#include "managers/ConstraintCreationManager.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStackedWidget>
#include <QVBoxLayout>

#include "model/ConstraintAlignmentService.h"
#include "model/ConstraintCandidateService.h"
#include "model/ConstraintValidationService.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/JointStiffnessWidget.h"
#include "ui/UnitValueWidget.h"

namespace {

QString ownerLabelText(const ConstraintCreationManager::OwnerInfo& ownerInfo) {
    return ownerInfo.ownerId > 0 ? ownerInfo.ownerLabel : QStringLiteral("not selected");
}

QString targetLabelText(const ConstraintCreationManager::TargetInfo& targetInfo) {
    if (!targetInfo.isValid()) {
        return QStringLiteral("not selected");
    }
    return QStringLiteral("%1 / %2").arg(targetInfo.ownerLabel, targetInfo.subnodeLabel);
}

QString supportTargetSummaryText(const ConstraintCreationManager::TargetInfo& primaryTarget,
                                 const QVector<ConstraintCreationManager::TargetInfo>& batchTargets) {
    if (batchTargets.size() > 1) {
        return QStringLiteral("%1 targets selected").arg(batchTargets.size());
    }
    return targetLabelText(primaryTarget);
}

double unitValueOrZero(const gt::ui::UnitValueWidget* widget) {
    return widget != nullptr ? widget->siValue() : 0.0;
}

} // namespace

ConstraintCreationManager::ConstraintCreationManager(gt::model::GuiModel& guiModel,
                                                     SceneViewportWidget* viewport,
                                                     QWidget* ownerWidget,
                                                     Callbacks callbacks)
    : QObject(ownerWidget)
    , guiModel_(guiModel)
    , viewport_(viewport)
    , ownerWidget_(ownerWidget)
    , callbacks_(std::move(callbacks)) {
    if (viewport_ != nullptr) {
        connect(viewport_, &SceneViewportWidget::ownerPicked,
                this, &ConstraintCreationManager::handleOwnerPicked);
        connect(viewport_, &SceneViewportWidget::subnodePicked,
                this, &ConstraintCreationManager::handleSubnodePicked);
    }
}

ConstraintCreationManager::~ConstraintCreationManager() {
    close();
}

void ConstraintCreationManager::open() {
    ensureDialog();
    if (dialog_ == nullptr) {
        return;
    }
    gt::ui::placeDialogTopRight(dialog_, ownerWidget_);
    dialog_->show();
    dialog_->raise();
    dialog_->activateWindow();
    resetState();
    setActiveType(activeType_, true);
}

void ConstraintCreationManager::openWithInitialSelection(const QVector<int>& subnodeIds) {
    open();
    if (!isOpen() || subnodeIds.isEmpty()) {
        return;
    }
    setSupportTargetsFromSubnodeIds(subnodeIds);
    if (!batchSupportTargets_.isEmpty()) {
        activeType_ = ConstraintType::Support;
        if (typeCombo_ != nullptr) {
            const int supportIndex = typeCombo_->findData(static_cast<int>(ConstraintType::Support));
            if (supportIndex >= 0) {
                QSignalBlocker blocker(typeCombo_);
                typeCombo_->setCurrentIndex(supportIndex);
            }
        }
        updateUiForType();
        ownerPickSlot_ = 0;
        targetPickSlot_ = 0;
        if (viewport_ != nullptr) {
            viewport_->endPickMode();
        }
        setHint(QStringLiteral("%1 support target(s) selected. Set fixed DOF and apply.")
                    .arg(batchSupportTargets_.size()));
    }
}

void ConstraintCreationManager::setSupportTargetsFromBoxSelection(const QVector<int>& subnodeIds) {
    if (!isOpen() || subnodeIds.isEmpty()) {
        return;
    }
    if (activeType_ != ConstraintType::Support) {
        return;
    }
    setSupportTargetsFromSubnodeIds(subnodeIds);
    ownerPickSlot_ = 0;
    targetPickSlot_ = 0;
    if (viewport_ != nullptr) {
        viewport_->endPickMode();
    }
    setHint(QStringLiteral("Box selected %1 support target(s). Set fixed DOF and apply.")
                .arg(batchSupportTargets_.size()));
}

void ConstraintCreationManager::close() {
    suppressCandidateReject_ = true;
    closeCandidateDialog();
    suppressCandidateReject_ = false;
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

bool ConstraintCreationManager::isOpen() const noexcept {
    return dialog_ != nullptr && dialog_->isVisible();
}

void ConstraintCreationManager::ensureDialog() {
    if (dialog_ != nullptr) {
        return;
    }
    buildDialog();
}

void ConstraintCreationManager::buildDialog() {
    dialog_ = new QDialog(ownerWidget_);
    dialog_->setWindowTitle(QStringLiteral("Create Constraint"));
    dialog_->setModal(false);
    dialog_->setWindowModality(Qt::NonModal);
    dialog_->setWindowFlag(Qt::WindowStaysOnTopHint, true);
    dialog_->resize(gt::ui::dps(460, 520));

    auto* rootLayout = new QVBoxLayout(dialog_);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QStringLiteral("Create Constraint"), dialog_);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* typeForm = new QFormLayout();
    typeForm->setHorizontalSpacing(gt::ui::dp(12));
    typeForm->setVerticalSpacing(gt::ui::dp(8));
    typeCombo_ = new QComboBox(dialog_);
    typeCombo_->addItem(QStringLiteral("Support"), static_cast<int>(ConstraintType::Support));
    typeCombo_->addItem(QStringLiteral("Spherical Joint"), static_cast<int>(ConstraintType::Spherical));
    typeCombo_->addItem(QStringLiteral("Revolute Joint"), static_cast<int>(ConstraintType::Revolute));
    typeCombo_->addItem(QStringLiteral("Cylindrical Joint"), static_cast<int>(ConstraintType::Cylindrical));
    typeCombo_->addItem(QStringLiteral("Prismatic Joint"), static_cast<int>(ConstraintType::Prismatic));
    typeForm->addRow(QStringLiteral("Constraint Type"), typeCombo_);
    rootLayout->addLayout(typeForm);

    pageStack_ = new QStackedWidget(dialog_);
    buildSupportPage();
    buildJointPage();
    rootLayout->addWidget(pageStack_, 1);

    auto* closeBox = new QDialogButtonBox(QDialogButtonBox::Close, dialog_);
    connect(closeBox, &QDialogButtonBox::clicked, this, [this]() { close(); });
    rootLayout->addWidget(closeBox);

    connect(typeCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &ConstraintCreationManager::handleTypeChanged);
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

    gt::ui::finalizeDialogWindow(dialog_, ownerWidget_, QSize(460, 520));
}

void ConstraintCreationManager::buildSupportPage() {
    auto* page = new QWidget(pageStack_);
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(10);

    auto* infoGroup = new QGroupBox(QStringLiteral("Target"), page);
    auto* infoLayout = new QVBoxLayout(infoGroup);
    supportOwnerLabel_ = new QLabel(QStringLiteral("Node: not selected"), infoGroup);
    supportSubnodeLabel_ = new QLabel(QStringLiteral("Subnode: not selected"), infoGroup);
    infoLayout->addWidget(supportOwnerLabel_);
    infoLayout->addWidget(supportSubnodeLabel_);

    auto* pickButton = new QPushButton(QStringLiteral("Pick Target"), infoGroup);
    connect(pickButton, &QPushButton::clicked, this, &ConstraintCreationManager::startSupportTargetSelection);
    infoLayout->addWidget(pickButton, 0, Qt::AlignLeft);
    layout->addWidget(infoGroup);

    auto* valueGroup = new QGroupBox(QStringLiteral("Support Position"), page);
    auto* valueLayout = new QFormLayout(valueGroup);
    valueLayout->setHorizontalSpacing(12);
    valueLayout->setVerticalSpacing(8);

    auto* dofRow = new QWidget(valueGroup);
    auto* dofLayout = new QHBoxLayout(dofRow);
    dofLayout->setContentsMargins(0, 0, 0, 0);
    supportFixX_ = new QCheckBox(QStringLiteral("X"), dofRow);
    supportFixY_ = new QCheckBox(QStringLiteral("Y"), dofRow);
    supportFixZ_ = new QCheckBox(QStringLiteral("Z"), dofRow);
    supportFixX_->setChecked(true);
    supportFixY_->setChecked(true);
    supportFixZ_->setChecked(true);
    dofLayout->addWidget(supportFixX_);
    dofLayout->addWidget(supportFixY_);
    dofLayout->addWidget(supportFixZ_);
    dofLayout->addStretch(1);
    valueLayout->addRow(QStringLiteral("Fixed Translation"), dofRow);

    auto* rotationDofRow = new QWidget(valueGroup);
    auto* rotationDofLayout = new QHBoxLayout(rotationDofRow);
    rotationDofLayout->setContentsMargins(0, 0, 0, 0);
    supportFixRx_ = new QCheckBox(QStringLiteral("Rx"), rotationDofRow);
    supportFixRy_ = new QCheckBox(QStringLiteral("Ry"), rotationDofRow);
    supportFixRz_ = new QCheckBox(QStringLiteral("Rz"), rotationDofRow);
    rotationDofLayout->addWidget(supportFixRx_);
    rotationDofLayout->addWidget(supportFixRy_);
    rotationDofLayout->addWidget(supportFixRz_);
    rotationDofLayout->addStretch(1);
    valueLayout->addRow(QStringLiteral("Fixed Rotation"), rotationDofRow);

    supportValueX_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, valueGroup);
    supportValueY_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, valueGroup);
    supportValueZ_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, valueGroup);
    for (gt::ui::UnitValueWidget* spin : {supportValueX_, supportValueY_, supportValueZ_}) {
        spin->setRange(-1.0e9, 1.0e9);
        spin->setDecimals(6);
        spin->setSiValue(0.0);
    }
    valueLayout->addRow(QStringLiteral("X Position"), supportValueX_);
    valueLayout->addRow(QStringLiteral("Y Position"), supportValueY_);
    valueLayout->addRow(QStringLiteral("Z Position"), supportValueZ_);
    layout->addWidget(valueGroup);

    supportApplyButton_ = new QPushButton(QStringLiteral("Apply Support"), page);
    connect(supportApplyButton_, &QPushButton::clicked, this, &ConstraintCreationManager::applySupport);
    layout->addWidget(supportApplyButton_, 0, Qt::AlignLeft);
    layout->addStretch(1);

    pageStack_->addWidget(page);
}

void ConstraintCreationManager::buildJointPage() {
    auto* page = new QWidget(pageStack_);
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(10);

    stiffnessWidget_ = new gt::ui::JointStiffnessWidget(page);
    layout->addWidget(stiffnessWidget_);

    auto* bodyGroup = new QGroupBox(QStringLiteral("Bodies"), page);
    auto* bodyLayout = new QVBoxLayout(bodyGroup);
    jointBodyLabels_[0] = new QLabel(QStringLiteral("Base body: not selected"), bodyGroup);
    jointBodyLabels_[1] = new QLabel(QStringLiteral("Connected body: not selected"), bodyGroup);
    bodyLayout->addWidget(jointBodyLabels_[0]);
    bodyLayout->addWidget(jointBodyLabels_[1]);
    layout->addWidget(bodyGroup);

    auto* anchorGroup = new QGroupBox(QStringLiteral("Anchors"), page);
    auto* anchorLayout = new QVBoxLayout(anchorGroup);
    for (std::size_t idx = 0; idx < jointAnchorLabels_.size(); ++idx) {
        jointAnchorLabels_[idx] = new QLabel(anchorGroup);
        anchorLayout->addWidget(jointAnchorLabels_[idx]);
    }
    layout->addWidget(anchorGroup);

    jointRestartButton_ = new QPushButton(QStringLiteral("Restart Selection"), page);
    connect(jointRestartButton_, &QPushButton::clicked, this, [this]() { restartFlow(); });
    layout->addWidget(jointRestartButton_, 0, Qt::AlignLeft);
    layout->addStretch(1);

    pageStack_->addWidget(page);
}

void ConstraintCreationManager::resetState() {
    currentOwners_ = {};
    currentTargets_ = {};
    batchSupportTargets_.clear();
    candidateItems_.clear();
    ownerPickSlot_ = 0;
    targetPickSlot_ = 0;
    suppressCandidateReject_ = true;
    closeCandidateDialog();
    suppressCandidateReject_ = false;
    refreshLabels();
    refreshPreview();
}

void ConstraintCreationManager::setActiveType(ConstraintType type, bool shouldStartPick) {
    activeType_ = type;
    stiffnessWidget_->setValue({});
    updateUiForType();
    resetState();
    if (shouldStartPick) {
        restartFlow();
    } else {
        clearViewportGuidance();
    }
}

void ConstraintCreationManager::restartFlow() {
    currentOwners_ = {};
    currentTargets_ = {};
    batchSupportTargets_.clear();
    candidateItems_.clear();
    ownerPickSlot_ = 0;
    targetPickSlot_ = 0;
    suppressCandidateReject_ = true;
    closeCandidateDialog();
    suppressCandidateReject_ = false;
    refreshLabels();
    refreshPreview();

    if (activeType_ == ConstraintType::Support) {
        startSupportTargetSelection();
    } else {
        startOwnerSelection(1);
    }
}

void ConstraintCreationManager::updateUiForType() {
    const bool supportMode = activeType_ == ConstraintType::Support;
    stiffnessWidget_->setJointType(activeTypeKey());
    if (pageStack_ != nullptr) {
        pageStack_->setCurrentIndex(supportMode ? 0 : 1);
    }

    const QStringList prefixes = activeAnchorPrefixes();
    for (std::size_t idx = 0; idx < jointAnchorLabels_.size(); ++idx) {
        if (jointAnchorLabels_[idx] != nullptr) {
            jointAnchorLabels_[idx]->setVisible(idx < static_cast<std::size_t>(prefixes.size()));
        }
    }
    refreshLabels();
}

void ConstraintCreationManager::refreshLabels() {
    if (supportOwnerLabel_ != nullptr) {
        supportOwnerLabel_->setText(batchSupportTargets_.size() > 1
                                        ? QStringLiteral("Node: %1 targets").arg(batchSupportTargets_.size())
                                        : QStringLiteral("Node: %1").arg(ownerLabelText(currentOwners_[0])));
    }
    if (supportSubnodeLabel_ != nullptr) {
        supportSubnodeLabel_->setText(QStringLiteral("Subnode: %1")
                                          .arg(supportTargetSummaryText(currentTargets_[0], batchSupportTargets_)));
    }

    if (jointBodyLabels_[0] != nullptr) {
        jointBodyLabels_[0]->setText(QStringLiteral("Base body: %1").arg(ownerLabelText(currentOwners_[0])));
    }
    if (jointBodyLabels_[1] != nullptr) {
        jointBodyLabels_[1]->setText(QStringLiteral("Connected body: %1").arg(ownerLabelText(currentOwners_[1])));
    }

    const QStringList prefixes = activeAnchorPrefixes();
    for (int idx = 0; idx < prefixes.size() && idx < static_cast<int>(jointAnchorLabels_.size()); ++idx) {
        if (jointAnchorLabels_[static_cast<std::size_t>(idx)] != nullptr) {
            jointAnchorLabels_[static_cast<std::size_t>(idx)]->setText(
                QStringLiteral("%1: %2").arg(prefixes[idx], targetLabelText(currentTargets_[static_cast<std::size_t>(idx)])));
        }
    }
}

void ConstraintCreationManager::refreshPreview() {
    if (viewport_ == nullptr) {
        return;
    }

    QVector<SceneViewportWidget::PreviewMarker> markers;
    QVector<SceneViewportWidget::PreviewSegment> segments;
    if (activeType_ == ConstraintType::Support && batchSupportTargets_.size() > 1) {
        for (const TargetInfo& target : batchSupportTargets_) {
            if (!target.isValid()) {
                continue;
            }
            SceneViewportWidget::PreviewMarker marker;
            marker.subnodeId = target.subnodeId;
            marker.label = QStringLiteral("S");
            marker.color = QColor(255, 96, 96);
            markers.push_back(marker);
        }
        viewport_->setConstraintPreview(markers, {});

        QVector<int> highlightedOwners;
        for (const TargetInfo& target : batchSupportTargets_) {
            if (target.ownerId > 0 && !highlightedOwners.contains(target.ownerId)) {
                highlightedOwners.push_back(target.ownerId);
            }
        }
        viewport_->setHighlightedOwnerIds(highlightedOwners);
        return;
    }

    const QStringList prefixes = activeAnchorPrefixes();
    for (int idx = 0; idx < prefixes.size() && idx < static_cast<int>(currentTargets_.size()); ++idx) {
        const TargetInfo& target = currentTargets_[static_cast<std::size_t>(idx)];
        if (!target.isValid()) {
            continue;
        }
        SceneViewportWidget::PreviewMarker marker;
        marker.subnodeId = target.subnodeId;
        marker.label = prefixes[idx];
        marker.color = QColor(244, 126, 255);
        markers.push_back(marker);
    }

    auto addSegment = [&segments](int startSubnodeId, int endSubnodeId, Qt::PenStyle style = Qt::SolidLine) {
        SceneViewportWidget::PreviewSegment segment;
        segment.startSubnodeId = startSubnodeId;
        segment.endSubnodeId = endSubnodeId;
        segment.color = QColor(244, 126, 255);
        segment.style = style;
        segments.push_back(segment);
    };

    if (activeType_ == ConstraintType::Revolute || activeType_ == ConstraintType::Cylindrical) {
        if (currentTargets_[0].isValid() && currentTargets_[1].isValid()) {
            addSegment(currentTargets_[0].subnodeId, currentTargets_[1].subnodeId);
        }
        if (currentTargets_[2].isValid() && currentTargets_[3].isValid()) {
            addSegment(currentTargets_[2].subnodeId, currentTargets_[3].subnodeId);
        }
    } else if (activeType_ == ConstraintType::Prismatic) {
        if (currentTargets_[0].isValid() && currentTargets_[1].isValid()) {
            addSegment(currentTargets_[0].subnodeId, currentTargets_[1].subnodeId);
        }
        if (currentTargets_[2].isValid() && currentTargets_[3].isValid()) {
            addSegment(currentTargets_[2].subnodeId, currentTargets_[3].subnodeId);
        }
        if (currentTargets_[5].isValid() && currentTargets_[6].isValid()) {
            addSegment(currentTargets_[5].subnodeId, currentTargets_[6].subnodeId, Qt::DashLine);
        }
    }

    viewport_->setConstraintPreview(markers, segments);

    QVector<int> highlightedOwners;
    if (targetPickSlot_ > 0) {
        const OwnerInfo expectedOwner = expectedOwnerForTargetSlot(targetPickSlot_);
        if (expectedOwner.ownerId > 0) {
            highlightedOwners.push_back(expectedOwner.ownerId);
        }
    } else if (ownerPickSlot_ == 2 && currentOwners_[0].ownerId > 0) {
        highlightedOwners.push_back(currentOwners_[0].ownerId);
    } else {
        for (const OwnerInfo& ownerInfo : currentOwners_) {
            if (ownerInfo.ownerId > 0 && !highlightedOwners.contains(ownerInfo.ownerId)) {
                highlightedOwners.push_back(ownerInfo.ownerId);
            }
        }
    }
    viewport_->setHighlightedOwnerIds(highlightedOwners);
}

void ConstraintCreationManager::clearViewportGuidance() {
    if (viewport_ == nullptr) {
        return;
    }
    viewport_->endPickMode();
    viewport_->setConstraintPreview({}, {});
    viewport_->setHighlightedOwnerIds({});
    viewport_->setOperationHint(QString());
}

void ConstraintCreationManager::setHint(const QString& text) {
    if (viewport_ != nullptr) {
        viewport_->setOperationHint(text);
    }
    if (callbacks_.setStatusText) {
        callbacks_.setStatusText(text);
    }
}

void ConstraintCreationManager::startSupportTargetSelection() {
    ownerPickSlot_ = 0;
    targetPickSlot_ = 1;
    refreshPreview();
    if (viewport_ != nullptr) {
        viewport_->beginSubnodePick(subnodePrompt(1));
    }
    setHint(subnodePrompt(1));
}

void ConstraintCreationManager::startOwnerSelection(int slotIdx) {
    ownerPickSlot_ = std::clamp(slotIdx, 1, 2);
    targetPickSlot_ = 0;
    refreshPreview();
    if (viewport_ != nullptr) {
        viewport_->beginOwnerPick(bodyPrompt(ownerPickSlot_));
    }
    setHint(bodyPrompt(ownerPickSlot_));
}

void ConstraintCreationManager::startTargetSelection(int slotIdx) {
    targetPickSlot_ = std::clamp(slotIdx, 1, activeTargetCount());
    ownerPickSlot_ = 0;
    refreshPreview();
    if (viewport_ != nullptr) {
        viewport_->beginSubnodePick(subnodePrompt(targetPickSlot_));
    }
    setHint(subnodePrompt(targetPickSlot_));
}

bool ConstraintCreationManager::tryUseDetectedCandidate() {
    if (currentOwners_[0].ownerId <= 0 || currentOwners_[1].ownerId <= 0) {
        return false;
    }

    std::vector<CandidateItem> candidates;
    QString title;
    if (activeType_ == ConstraintType::Spherical) {
        title = QStringLiteral("Detected Spherical Candidates");
        for (const auto& item : gt::model::ConstraintCandidateService::findSphericalCandidates(
                 guiModel_, currentOwners_[0].ownerId, currentOwners_[1].ownerId)) {
            candidates.push_back(CandidateItem{
                item.summary,
                {item.baseSubnodeId, item.connectedSubnodeId},
                false
            });
        }
    } else if (activeType_ == ConstraintType::Revolute) {
        title = QStringLiteral("Detected Revolute Candidates");
        for (const auto& item : gt::model::ConstraintCandidateService::findRevoluteCandidates(
                 guiModel_, currentOwners_[0].ownerId, currentOwners_[1].ownerId)) {
            candidates.push_back(CandidateItem{
                item.summary,
                {item.baseSubnodeIds[0], item.baseSubnodeIds[1], item.connectedSubnodeIds[0], item.connectedSubnodeIds[1]},
                false
            });
        }
    } else if (activeType_ == ConstraintType::Cylindrical) {
        title = QStringLiteral("Detected Cylindrical Candidates");
        for (const auto& item : gt::model::ConstraintCandidateService::findCylindricalCandidates(
                 guiModel_, currentOwners_[0].ownerId, currentOwners_[1].ownerId)) {
            candidates.push_back(CandidateItem{
                item.summary,
                {item.baseSubnodeIds[0], item.baseSubnodeIds[1], item.connectedSubnodeIds[0], item.connectedSubnodeIds[1]},
                true
            });
        }
    } else if (activeType_ == ConstraintType::Prismatic) {
        title = QStringLiteral("Detected Prismatic Candidates");
        for (const auto& item : gt::model::ConstraintCandidateService::findPrismaticCandidates(
                 guiModel_, currentOwners_[0].ownerId, currentOwners_[1].ownerId)) {
            candidates.push_back(CandidateItem{
                item.summary,
                {item.baseSubnodeIds[0], item.baseSubnodeIds[1],
                 item.connectedSubnodeIds[0], item.connectedSubnodeIds[1],
                 item.baseSubnodeIds[2], item.connectedSubnodeIds[2], item.connectedSubnodeIds[3]},
                true
            });
        }
    }

    if (candidates.empty()) {
        return false;
    }

    openCandidateDialog(title, candidates);
    return true;
}

void ConstraintCreationManager::openCandidateDialog(const QString& title, const std::vector<CandidateItem>& candidateItems) {
    suppressCandidateReject_ = true;
    closeCandidateDialog();
    suppressCandidateReject_ = false;
    candidateItems_ = candidateItems;

    candidateDialog_ = new QDialog(ownerWidget_);
    candidateDialog_->setWindowTitle(title);
    candidateDialog_->setModal(false);
    candidateDialog_->setWindowModality(Qt::NonModal);
    candidateDialog_->setWindowFlag(Qt::WindowStaysOnTopHint, true);
    candidateDialog_->resize(gt::ui::dps(360, 320));

    auto* layout = new QVBoxLayout(candidateDialog_);
    layout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    layout->setSpacing(gt::ui::dp(10));

    candidateTitleLabel_ = new QLabel(title, candidateDialog_);
    QFont titleFont = candidateTitleLabel_->font();
    titleFont.setPointSizeF(12.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    candidateTitleLabel_->setFont(titleFont);
    layout->addWidget(candidateTitleLabel_);

    candidateList_ = new QListWidget(candidateDialog_);
    for (const CandidateItem& item : candidateItems_) {
        candidateList_->addItem(item.summary);
    }
    layout->addWidget(candidateList_, 1);

    auto* row = new QHBoxLayout();
    auto* confirmButton = new QPushButton(QStringLiteral("Confirm"), candidateDialog_);
    auto* manualButton = new QPushButton(QStringLiteral("Manual"), candidateDialog_);
    auto* closeButton = new QPushButton(QStringLiteral("Close"), candidateDialog_);
    row->addWidget(confirmButton);
    row->addWidget(manualButton);
    row->addWidget(closeButton);
    layout->addLayout(row);

    connect(candidateList_, &QListWidget::currentRowChanged,
            this, &ConstraintCreationManager::handleCandidateRowChanged);
    connect(confirmButton, &QPushButton::clicked,
            this, &ConstraintCreationManager::confirmCandidateSelection);
    connect(manualButton, &QPushButton::clicked,
            this, &ConstraintCreationManager::startManualSelectionForCurrentType);
    connect(closeButton, &QPushButton::clicked,
            this, &ConstraintCreationManager::startManualSelectionForCurrentType);
    connect(candidateDialog_, &QDialog::rejected, this, [this]() {
        if (!suppressCandidateReject_) {
            startManualSelectionForCurrentType();
        }
    });

    candidateList_->setCurrentRow(0);
    gt::ui::finalizeDialogWindow(candidateDialog_, ownerWidget_, QSize(360, 320));
    candidateDialog_->show();
    candidateDialog_->raise();
    candidateDialog_->activateWindow();
}

void ConstraintCreationManager::closeCandidateDialog() {
    if (candidateDialog_ != nullptr) {
        candidateDialog_->close();
        candidateDialog_->deleteLater();
        candidateDialog_ = nullptr;
    }
    candidateTitleLabel_ = nullptr;
    candidateList_ = nullptr;
    candidateItems_.clear();
}

bool ConstraintCreationManager::applyCurrentConstraint(bool skipAlignment) {
    return createConstraint(currentTargetIds(),
                            {supportFixX_ != nullptr && supportFixX_->isChecked(),
                             supportFixY_ != nullptr && supportFixY_->isChecked(),
                             supportFixZ_ != nullptr && supportFixZ_->isChecked()},
                            QVector3D(static_cast<float>(unitValueOrZero(supportValueX_)),
                                      static_cast<float>(unitValueOrZero(supportValueY_)),
                                      static_cast<float>(unitValueOrZero(supportValueZ_))),
                            {supportFixRx_ != nullptr && supportFixRx_->isChecked(),
                             supportFixRy_ != nullptr && supportFixRy_->isChecked(),
                             supportFixRz_ != nullptr && supportFixRz_->isChecked()},
                            QVector3D(0.0f, 0.0f, 0.0f),
                            skipAlignment);
}

bool ConstraintCreationManager::applyBatchSupportConstraints() {
    if (activeType_ != ConstraintType::Support || batchSupportTargets_.size() <= 1) {
        return false;
    }

    const std::array<bool, 3> fixedTranslations = {
        supportFixX_ != nullptr && supportFixX_->isChecked(),
        supportFixY_ != nullptr && supportFixY_->isChecked(),
        supportFixZ_ != nullptr && supportFixZ_->isChecked()
    };
    const std::array<bool, 3> fixedRotations = {
        supportFixRx_ != nullptr && supportFixRx_->isChecked(),
        supportFixRy_ != nullptr && supportFixRy_->isChecked(),
        supportFixRz_ != nullptr && supportFixRz_->isChecked()
    };
    if (!fixedTranslations[0] && !fixedTranslations[1] && !fixedTranslations[2]
        && !fixedRotations[0] && !fixedRotations[1] && !fixedRotations[2]) {
        const QString message = QStringLiteral("Please select at least one fixed support direction.");
        QMessageBox::information(dialog_, QStringLiteral("Support"), message);
        setHint(message);
        return false;
    }

    const gt::model::GuiModel snapshot = guiModel_;
    if (callbacks_.captureUndoSnapshot) {
        if (!callbacks_.captureUndoSnapshot()) {
            return false;
        }
    }

    const int firstConstraintIndex = static_cast<int>(guiModel_.constraints().size()) + 1;
    int createdCount = 0;
    QString lastMessage;
    for (const TargetInfo& target : batchSupportTargets_) {
        if (!target.isValid()) {
            continue;
        }
        const gt::model::Subnode* subnode = guiModel_.findSubnode(target.subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        int constraintId = 0;
        QString message;
        const bool ok = createSingleConstraint({target.subnodeId},
                                               fixedTranslations,
                                               subnode->localCoord,
                                               fixedRotations,
                                               QVector3D(0.0f, 0.0f, 0.0f),
                                               false,
                                               firstConstraintIndex + createdCount,
                                               &constraintId,
                                               &message);
        if (!ok || constraintId <= 0) {
            guiModel_ = snapshot;
            if (callbacks_.discardUndoSnapshot) {
                callbacks_.discardUndoSnapshot();
            }
            if (message.isEmpty()) {
                message = QStringLiteral("Batch support creation failed.");
            }
            QMessageBox::warning(dialog_, QStringLiteral("Support"), message);
            setHint(message);
            if (callbacks_.refreshModelView) {
                callbacks_.refreshModelView();
            }
            return false;
        }
        ++createdCount;
        lastMessage = message;
    }

    if (createdCount <= 0) {
        guiModel_ = snapshot;
        if (callbacks_.discardUndoSnapshot) {
            callbacks_.discardUndoSnapshot();
        }
        const QString message = QStringLiteral("No support constraint was created.");
        QMessageBox::warning(dialog_, QStringLiteral("Support"), message);
        setHint(message);
        return false;
    }

    if (callbacks_.refreshModelView) {
        callbacks_.refreshModelView();
    }
    Q_UNUSED(lastMessage);
    setHint(QStringLiteral("Created %1 support constraint(s).").arg(createdCount));
    return true;
}

bool ConstraintCreationManager::createConstraint(const std::vector<int>& subnodeIds,
                                                 const std::array<bool, 3>& fixedTranslations,
                                                 const QVector3D& prescribedTranslation,
                                                 const std::array<bool, 3>& fixedRotations,
                                                 const QVector3D& prescribedRotation,
                                                 bool skipAlignment) {
    const gt::model::ConstraintValidationResult validation =
        gt::model::ConstraintValidationService::validate(guiModel_,
                                                         activeTypeKey(),
                                                         subnodeIds,
                                                         fixedTranslations,
                                                         fixedRotations,
                                                         stiffnessWidget_->value());
    if (!validation.success) {
        QMessageBox::warning(dialog_, activeTypeTitle(), validation.message);
        setHint(validation.message);
        return false;
    }

    const gt::model::GuiModel snapshot = guiModel_;
    if (callbacks_.captureUndoSnapshot) {
        if (!callbacks_.captureUndoSnapshot()) {
            return false;
        }
    }
    const int constraintIndex = static_cast<int>(guiModel_.constraints().size()) + 1;
    int constraintId = 0;
    QString message;
    const bool created = createSingleConstraint(subnodeIds,
                                                fixedTranslations,
                                                prescribedTranslation,
                                                fixedRotations,
                                                prescribedRotation,
                                                skipAlignment,
                                                constraintIndex,
                                                &constraintId,
                                                &message);
    if (!created || constraintId <= 0) {
        guiModel_ = snapshot;
        if (callbacks_.discardUndoSnapshot) {
            callbacks_.discardUndoSnapshot();
        }
        if (message.isEmpty()) {
            message = QStringLiteral("Constraint creation failed.");
        }
        QMessageBox::warning(dialog_, activeTypeTitle(), message);
        setHint(message);
        if (callbacks_.refreshModelView) {
            callbacks_.refreshModelView();
        }
        return false;
    }

    if (callbacks_.refreshModelView) {
        callbacks_.refreshModelView();
    }
    setHint(message);
    return true;
}

bool ConstraintCreationManager::createSingleConstraint(const std::vector<int>& subnodeIds,
                                                       const std::array<bool, 3>& fixedTranslations,
                                                       const QVector3D& prescribedTranslation,
                                                       const std::array<bool, 3>& fixedRotations,
                                                       const QVector3D& prescribedRotation,
                                                       bool skipAlignment,
                                                       int constraintIndex,
                                                       int* constraintIdOut,
                                                       QString* messageOut) {
    if (constraintIdOut != nullptr) {
        *constraintIdOut = 0;
    }
    if (messageOut != nullptr) {
        messageOut->clear();
    }

    const QString typeKey = activeTypeKey();
    int constraintId = 0;
    if (typeKey == QStringLiteral("support")) {
        constraintId = guiModel_.addSupportConstraint(QStringLiteral("Support %1").arg(constraintIndex),
                                                      subnodeIds.front(),
                                                      fixedTranslations,
                                                      prescribedTranslation,
                                                      fixedRotations,
                                                      prescribedRotation);
    } else if (typeKey == QStringLiteral("spherical")) {
        constraintId = guiModel_.addSphericalConstraint(QStringLiteral("Spherical Joint %1").arg(constraintIndex),
                                                        subnodeIds[0], subnodeIds[1], stiffnessWidget_->value());
    } else if (typeKey == QStringLiteral("revolute")) {
        constraintId = guiModel_.addRevoluteConstraint(QStringLiteral("Revolute Joint %1").arg(constraintIndex),
                                                       subnodeIds, stiffnessWidget_->value());
    } else if (typeKey == QStringLiteral("cylindrical")) {
        constraintId = guiModel_.addCylindricalConstraint(QStringLiteral("Cylindrical Joint %1").arg(constraintIndex),
                                                          subnodeIds, stiffnessWidget_->value());
    } else if (typeKey == QStringLiteral("prismatic")) {
        constraintId = guiModel_.addPrismaticConstraint(QStringLiteral("Prismatic Joint %1").arg(constraintIndex),
                                                        subnodeIds, stiffnessWidget_->value());
    }

    if (constraintId <= 0) {
        if (messageOut != nullptr) {
            *messageOut = QStringLiteral("Constraint creation failed.");
        }
        return false;
    }

    if (!guiModel_.setConstraintMotors(constraintId, stiffnessWidget_->motors(), messageOut)) {
        guiModel_.removeConstraint(constraintId);
        return false;
    }
    QString message = QStringLiteral("%1 added.").arg(gt::model::ConstraintValidationService::constraintDisplayName(typeKey));
    const bool needsAlignment = typeKey != QStringLiteral("support")
                                && !(skipAlignment && (typeKey == QStringLiteral("cylindrical")
                                                       || typeKey == QStringLiteral("prismatic")));
    if (needsAlignment) {
        const gt::model::ConstraintAlignmentResult alignResult =
            gt::model::ConstraintAlignmentService::alignConstraint(guiModel_, constraintId);
        if (!alignResult.success) {
            if (messageOut != nullptr) {
                *messageOut = alignResult.message;
            }
            return false;
        }
        if (!alignResult.message.isEmpty()) {
            message = alignResult.message;
        }
    } else if (skipAlignment) {
        message = QStringLiteral("%1 added. Natural geometry preserved.")
                      .arg(gt::model::ConstraintValidationService::constraintDisplayName(typeKey));
    }

    if (constraintIdOut != nullptr) {
        *constraintIdOut = constraintId;
    }
    if (messageOut != nullptr) {
        *messageOut = message;
    }
    return true;
}

QString ConstraintCreationManager::activeTypeKey() const {
    switch (activeType_) {
    case ConstraintType::Support:
        return QStringLiteral("support");
    case ConstraintType::Spherical:
        return QStringLiteral("spherical");
    case ConstraintType::Revolute:
        return QStringLiteral("revolute");
    case ConstraintType::Cylindrical:
        return QStringLiteral("cylindrical");
    case ConstraintType::Prismatic:
        return QStringLiteral("prismatic");
    }
    return QStringLiteral("support");
}

QString ConstraintCreationManager::activeTypeTitle() const {
    return gt::model::ConstraintValidationService::constraintDisplayName(activeTypeKey());
}

int ConstraintCreationManager::activeTargetCount() const {
    return gt::model::ConstraintValidationService::expectedTargetCount(activeTypeKey());
}

QStringList ConstraintCreationManager::activeAnchorPrefixes() const {
    if (activeType_ == ConstraintType::Support) {
        return {QStringLiteral("Target")};
    }
    if (activeType_ == ConstraintType::Spherical) {
        return {QStringLiteral("Anchor A"), QStringLiteral("Anchor B")};
    }
    if (activeType_ == ConstraintType::Revolute || activeType_ == ConstraintType::Cylindrical) {
        return {QStringLiteral("A1"), QStringLiteral("A2"), QStringLiteral("B1"), QStringLiteral("B2")};
    }
    return {QStringLiteral("A1"), QStringLiteral("A2"), QStringLiteral("B1"), QStringLiteral("B2"),
            QStringLiteral("A3"), QStringLiteral("B3"), QStringLiteral("B4")};
}

QString ConstraintCreationManager::bodyPrompt(int slotIdx) const {
    if (activeType_ == ConstraintType::Spherical) {
        return slotIdx <= 1
                   ? QStringLiteral("Spherical joint | Step 1/4: select the base rigid body.")
                   : QStringLiteral("Spherical joint | Step 2/4: select the connected rigid body.");
    }
    if (activeType_ == ConstraintType::Revolute) {
        return slotIdx <= 1
                   ? QStringLiteral("Revolute joint | Step 1/6: select the base rigid body.")
                   : QStringLiteral("Revolute joint | Step 2/6: select the connected rigid body.");
    }
    if (activeType_ == ConstraintType::Cylindrical) {
        return slotIdx <= 1
                   ? QStringLiteral("Cylindrical joint | Step 1/6: select the base rigid body.")
                   : QStringLiteral("Cylindrical joint | Step 2/6: select the connected rigid body.");
    }
    return slotIdx <= 1
               ? QStringLiteral("Prismatic joint | Step 1/9: select the base rigid body.")
               : QStringLiteral("Prismatic joint | Step 2/9: select the connected rigid body.");
}

QString ConstraintCreationManager::subnodePrompt(int slotIdx) const {
    if (activeType_ == ConstraintType::Support) {
        return QStringLiteral("Support mode: click one subnode in the 3D view.");
    }
    if (activeType_ == ConstraintType::Spherical) {
        return slotIdx <= 1
                   ? QStringLiteral("Spherical joint | Step 3/4: select the anchor point on the base rigid body (%1).")
                         .arg(ownerLabelText(currentOwners_[0]))
                   : QStringLiteral("Spherical joint | Step 4/4: select the anchor point on the connected rigid body (%1).")
                         .arg(ownerLabelText(currentOwners_[1]));
    }
    if (activeType_ == ConstraintType::Revolute) {
        const QStringList prompts = {
            QStringLiteral("Revolute joint | Step 3/6: select point A1 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
            QStringLiteral("Revolute joint | Step 4/6: select point A2 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
            QStringLiteral("Revolute joint | Step 5/6: select point B1 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1])),
            QStringLiteral("Revolute joint | Step 6/6: select point B2 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1]))
        };
        return prompts[std::clamp(slotIdx - 1, 0, static_cast<int>(prompts.size()) - 1)];
    }
    if (activeType_ == ConstraintType::Cylindrical) {
        const QStringList prompts = {
            QStringLiteral("Cylindrical joint | Step 3/6: select point A1 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
            QStringLiteral("Cylindrical joint | Step 4/6: select point A2 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
            QStringLiteral("Cylindrical joint | Step 5/6: select point B1 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1])),
            QStringLiteral("Cylindrical joint | Step 6/6: select point B2 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1]))
        };
        return prompts[std::clamp(slotIdx - 1, 0, static_cast<int>(prompts.size()) - 1)];
    }

    const QStringList prompts = {
        QStringLiteral("Prismatic joint | Step 3/9: select point A1 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
        QStringLiteral("Prismatic joint | Step 4/9: select point A2 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
        QStringLiteral("Prismatic joint | Step 5/9: select point B1 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1])),
        QStringLiteral("Prismatic joint | Step 6/9: select point B2 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1])),
        QStringLiteral("Prismatic joint | Step 7/9: select point A3 on the base rigid body (%1).").arg(ownerLabelText(currentOwners_[0])),
        QStringLiteral("Prismatic joint | Step 8/9: select point B3 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1])),
        QStringLiteral("Prismatic joint | Step 9/9: select point B4 on the connected rigid body (%1).").arg(ownerLabelText(currentOwners_[1]))
    };
    return prompts[std::clamp(slotIdx - 1, 0, static_cast<int>(prompts.size()) - 1)];
}

ConstraintCreationManager::OwnerInfo ConstraintCreationManager::expectedOwnerForTargetSlot(int slotIdx) const {
    if (activeType_ == ConstraintType::Support) {
        return currentOwners_[0];
    }
    if (activeType_ == ConstraintType::Spherical) {
        return slotIdx <= 1 ? currentOwners_[0] : currentOwners_[1];
    }
    if (activeType_ == ConstraintType::Revolute || activeType_ == ConstraintType::Cylindrical) {
        return slotIdx <= 2 ? currentOwners_[0] : currentOwners_[1];
    }
    return (slotIdx == 1 || slotIdx == 2 || slotIdx == 5) ? currentOwners_[0] : currentOwners_[1];
}

QString ConstraintCreationManager::wrongOwnerMessage(int slotIdx) const {
    if (activeType_ == ConstraintType::Support) {
        return QStringLiteral("Please select a valid support subnode.");
    }
    if (activeType_ == ConstraintType::Spherical) {
        return slotIdx <= 1
                   ? QStringLiteral("Anchor A must be selected on the base rigid body.")
                   : QStringLiteral("Anchor B must be selected on the connected rigid body.");
    }
    if (activeType_ == ConstraintType::Revolute || activeType_ == ConstraintType::Cylindrical) {
        return slotIdx <= 2
                   ? QStringLiteral("Points A1 and A2 must be selected on the base rigid body.")
                   : QStringLiteral("Points B1 and B2 must be selected on the connected rigid body.");
    }
    return (slotIdx == 1 || slotIdx == 2 || slotIdx == 5)
               ? QStringLiteral("Points A1, A2, and A3 must be selected on the base rigid body.")
               : QStringLiteral("Points B1, B2, B3, and B4 must be selected on the connected rigid body.");
}

ConstraintCreationManager::TargetInfo ConstraintCreationManager::resolveTarget(int subnodeId) const {
    TargetInfo target;
    const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
    if (subnode == nullptr || !guiModel_.isInteractiveSubnode(subnodeId)) {
        return target;
    }
    target.subnodeId = subnode->id;
    target.ownerId = guiModel_.ownerNodeIdForSubnode(subnodeId);
    target.subnodeLabel = subnode->name;
    const gt::model::GeneralizedNode* owner = guiModel_.findGeneralizedNode(target.ownerId);
    target.ownerLabel = owner == nullptr ? QStringLiteral("Unknown node") : owner->name;
    return target;
}

void ConstraintCreationManager::setSupportTargetsFromSubnodeIds(const QVector<int>& subnodeIds) {
    batchSupportTargets_.clear();
    batchSupportTargets_.reserve(subnodeIds.size());
    currentTargets_ = {};
    currentOwners_ = {};

    for (int subnodeId : subnodeIds) {
        const TargetInfo target = resolveTarget(subnodeId);
        if (!target.isValid()) {
            continue;
        }
        bool duplicate = false;
        for (const TargetInfo& existing : batchSupportTargets_) {
            if (existing.subnodeId == target.subnodeId) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            batchSupportTargets_.push_back(target);
        }
    }

    if (!batchSupportTargets_.isEmpty()) {
        currentTargets_[0] = batchSupportTargets_.front();
        currentOwners_[0] = resolveOwner(currentTargets_[0].ownerId);
        if (batchSupportTargets_.size() == 1) {
            const gt::model::Subnode* subnode = guiModel_.findSubnode(currentTargets_[0].subnodeId);
            if (subnode != nullptr) {
                if (supportValueX_ != nullptr) supportValueX_->setSiValue(subnode->localCoord.x());
                if (supportValueY_ != nullptr) supportValueY_->setSiValue(subnode->localCoord.y());
                if (supportValueZ_ != nullptr) supportValueZ_->setSiValue(subnode->localCoord.z());
            }
        }
    }

    refreshLabels();
    refreshPreview();
}

ConstraintCreationManager::OwnerInfo ConstraintCreationManager::resolveOwner(int ownerId) const {
    OwnerInfo ownerInfo;
    const gt::model::GeneralizedNode* owner = guiModel_.findGeneralizedNode(ownerId);
    if (owner == nullptr) {
        return ownerInfo;
    }
    ownerInfo.ownerId = owner->id;
    ownerInfo.ownerLabel = owner->name;
    return ownerInfo;
}

std::vector<int> ConstraintCreationManager::currentTargetIds() const {
    std::vector<int> ids;
    const int count = activeTargetCount();
    ids.reserve(count);
    for (int idx = 0; idx < count; ++idx) {
        if (currentTargets_[static_cast<std::size_t>(idx)].isValid()) {
            ids.push_back(currentTargets_[static_cast<std::size_t>(idx)].subnodeId);
        }
    }
    return ids;
}

bool ConstraintCreationManager::currentTargetsComplete() const {
    for (int idx = 0; idx < activeTargetCount(); ++idx) {
        if (!currentTargets_[static_cast<std::size_t>(idx)].isValid()) {
            return false;
        }
    }
    return true;
}

void ConstraintCreationManager::handleTypeChanged(int index) {
    Q_UNUSED(index);
    if (typeCombo_ == nullptr) {
        return;
    }
    const auto type = static_cast<ConstraintType>(typeCombo_->currentData().toInt());
    setActiveType(type, true);
}

void ConstraintCreationManager::handleOwnerPicked(int ownerId) {
    if (!isOpen() || ownerPickSlot_ <= 0) {
        return;
    }

    const OwnerInfo ownerInfo = resolveOwner(ownerId);
    if (ownerInfo.ownerId <= 0) {
        setHint(QStringLiteral("Please select a rigid body."));
        return;
    }
    if (ownerPickSlot_ == 2 && currentOwners_[0].ownerId == ownerInfo.ownerId) {
        setHint(QStringLiteral("Please select a different connected rigid body."));
        return;
    }

    currentOwners_[static_cast<std::size_t>(ownerPickSlot_ - 1)] = ownerInfo;
    refreshLabels();
    refreshPreview();

    if (ownerPickSlot_ == 1 && currentOwners_[1].ownerId <= 0) {
        startOwnerSelection(2);
        return;
    }

    if (!tryUseDetectedCandidate()) {
        currentTargets_ = {};
        refreshLabels();
        refreshPreview();
        startTargetSelection(1);
    }
}

void ConstraintCreationManager::handleSubnodePicked(int subnodeId) {
    if (!isOpen() || targetPickSlot_ <= 0) {
        return;
    }

    const TargetInfo targetInfo = resolveTarget(subnodeId);
    if (!targetInfo.isValid()) {
        setHint(QStringLiteral("Please click a valid subnode."));
        return;
    }

    if (activeType_ != ConstraintType::Support) {
        const OwnerInfo expectedOwner = expectedOwnerForTargetSlot(targetPickSlot_);
        if (expectedOwner.ownerId <= 0 || targetInfo.ownerId != expectedOwner.ownerId) {
            setHint(wrongOwnerMessage(targetPickSlot_));
            return;
        }
    } else {
        batchSupportTargets_.clear();
        currentOwners_[0] = resolveOwner(targetInfo.ownerId);
        if (const gt::model::Subnode* subnode = guiModel_.findSubnode(targetInfo.subnodeId)) {
            if (supportValueX_ != nullptr) supportValueX_->setSiValue(subnode->localCoord.x());
            if (supportValueY_ != nullptr) supportValueY_->setSiValue(subnode->localCoord.y());
            if (supportValueZ_ != nullptr) supportValueZ_->setSiValue(subnode->localCoord.z());
        }
    }

    currentTargets_[static_cast<std::size_t>(targetPickSlot_ - 1)] = targetInfo;
    refreshLabels();
    refreshPreview();

    if (activeType_ == ConstraintType::Support) {
        setHint(QStringLiteral("Selected %1 / %2.").arg(targetInfo.ownerLabel, targetInfo.subnodeLabel));
        return;
    }

    if (targetPickSlot_ < activeTargetCount()) {
        startTargetSelection(targetPickSlot_ + 1);
        return;
    }

    const bool ok = applyCurrentConstraint(false);
    if (ok) {
        restartFlow();
    }
}

void ConstraintCreationManager::applySupport() {
    if (batchSupportTargets_.size() > 1) {
        if (applyBatchSupportConstraints()) {
            restartFlow();
        }
        return;
    }

    if (!currentTargets_[0].isValid()) {
        QMessageBox::information(dialog_, QStringLiteral("Support"), QStringLiteral("Please select a target subnode first."));
        return;
    }
    if (!applyCurrentConstraint(false)) {
        return;
    }
    restartFlow();
}

void ConstraintCreationManager::handleCandidateRowChanged(int row) {
    if (row < 0 || row >= static_cast<int>(candidateItems_.size())) {
        return;
    }

    currentTargets_ = {};
    const CandidateItem& candidate = candidateItems_[static_cast<std::size_t>(row)];
    for (std::size_t idx = 0; idx < candidate.orderedSubnodeIds.size() && idx < currentTargets_.size(); ++idx) {
        currentTargets_[idx] = resolveTarget(candidate.orderedSubnodeIds[idx]);
    }
    refreshLabels();
    refreshPreview();
    setHint(QStringLiteral("Previewing candidate %1/%2: %3.")
                .arg(row + 1)
                .arg(candidateItems_.size())
                .arg(candidate.summary));
}

void ConstraintCreationManager::confirmCandidateSelection() {
    if (candidateList_ == nullptr) {
        return;
    }
    const int row = candidateList_->currentRow();
    if (row < 0 || row >= static_cast<int>(candidateItems_.size())) {
        return;
    }

    const CandidateItem selectedItem = candidateItems_[static_cast<std::size_t>(row)];
    suppressCandidateReject_ = true;
    closeCandidateDialog();
    suppressCandidateReject_ = false;
    const bool ok = applyCurrentConstraint(selectedItem.skipAlignment);
    if (ok) {
        restartFlow();
    }
}

void ConstraintCreationManager::startManualSelectionForCurrentType() {
    suppressCandidateReject_ = true;
    closeCandidateDialog();
    suppressCandidateReject_ = false;
    currentTargets_ = {};
    refreshLabels();
    refreshPreview();
    startTargetSelection(1);
}
