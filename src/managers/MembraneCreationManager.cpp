#include "managers/MembraneCreationManager.h"

#include <QAbstractItemView>
#include <QCoreApplication>
#include <QDialogButtonBox>
#include <QFont>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollArea>
#include <QScopeGuard>
#include <QSignalBlocker>
#include <QStringList>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <functional>
#include <set>
#include <thread>
#include <unordered_map>
#include <unordered_set>

#include "model/MembraneBoundaryLoopService.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

namespace {

QString targetDisplayText(const MembraneCreationManager::BoundaryTarget& target) {
    if (!target.isValid()) {
        return QStringLiteral("not selected");
    }
    return target.label.trimmed().isEmpty()
               ? QStringLiteral("boundary segment")
               : target.label;
}

QString elementLabel(const gt::model::GuiModel& guiModel, int elementId) {
    const gt::model::Element* element = guiModel.findElement(elementId);
    if (element == nullptr) {
        return QStringLiteral("Element %1").arg(elementId);
    }
    return element->name.trimmed().isEmpty()
               ? QStringLiteral("Element %1").arg(elementId)
               : element->name;
}

QString beamElementLabel(const gt::model::GuiModel& guiModel, int beamElementId) {
    const gt::model::BeamElement* beam = guiModel.findBeamElement(beamElementId);
    if (beam == nullptr) {
        return QStringLiteral("Beam %1").arg(beamElementId);
    }
    return beam->name.trimmed().isEmpty()
               ? QStringLiteral("Beam %1").arg(beamElementId)
               : beam->name;
}

QString subnodeLabel(const gt::model::GuiModel& guiModel, int subnodeId) {
    const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
    if (subnode == nullptr) {
        return QStringLiteral("Subnode %1").arg(subnodeId);
    }
    const int ownerId = guiModel.ownerNodeIdForSubnode(subnodeId);
    const gt::model::GeneralizedNode* owner = guiModel.findGeneralizedNode(ownerId);
    const QString ownerName = owner == nullptr ? QStringLiteral("Node %1").arg(ownerId) : owner->name;
    return QStringLiteral("%1 / %2").arg(ownerName, subnode->name);
}

std::vector<int> reversedCopy(const std::vector<int>& values) {
    std::vector<int> copy = values;
    std::reverse(copy.begin(), copy.end());
    return copy;
}

struct BoundaryLoopCandidate {
    std::vector<MembraneCreationManager::BoundaryTarget> targets;
    QVector<int> sourceElementIds;
    QVector<int> sourceBeamElementIds;
    bool truncatedSearch = false;
};

std::vector<int> boundaryLoopFromTargets(
    const std::vector<MembraneCreationManager::BoundaryTarget>& targets) {
    std::vector<int> loop;
    for (std::size_t idx = 0; idx < targets.size(); ++idx) {
        const auto& target = targets[idx];
        if (!target.isValid()) {
            continue;
        }
        if (loop.empty()) {
            loop = target.chainSubnodeIds;
            continue;
        }
        for (std::size_t subIdx = 1; subIdx < target.chainSubnodeIds.size(); ++subIdx) {
            loop.push_back(target.chainSubnodeIds[subIdx]);
        }
    }
    return loop;
}

bool canMergeBoundaryTargets(const MembraneCreationManager::BoundaryTarget& lhs,
                             const MembraneCreationManager::BoundaryTarget& rhs) {
    if (!lhs.isValid() || !rhs.isValid()
        || lhs.chainSubnodeIds.back() != rhs.chainSubnodeIds.front()) {
        return false;
    }
    if (lhs.sourceElementId > 0 || rhs.sourceElementId > 0) {
        return lhs.sourceElementId > 0 && lhs.sourceElementId == rhs.sourceElementId;
    }
    if (lhs.sourceBeamElementId > 0 || rhs.sourceBeamElementId > 0) {
        return lhs.sourceBeamElementId > 0 && lhs.sourceBeamElementId == rhs.sourceBeamElementId;
    }
    return lhs.kind == rhs.kind && lhs.id > 0 && lhs.id == rhs.id;
}

std::vector<MembraneCreationManager::BoundaryTarget> mergeConsecutiveBoundaryTargets(
    std::vector<MembraneCreationManager::BoundaryTarget> targets) {
    if (targets.size() < 2) {
        return targets;
    }

    std::vector<MembraneCreationManager::BoundaryTarget> merged;
    merged.reserve(targets.size());
    for (auto& target : targets) {
        if (!merged.empty() && canMergeBoundaryTargets(merged.back(), target)) {
            merged.back().chainSubnodeIds.insert(merged.back().chainSubnodeIds.end(),
                                                 target.chainSubnodeIds.begin() + 1,
                                                 target.chainSubnodeIds.end());
        } else {
            merged.push_back(std::move(target));
        }
    }

    while (merged.size() > 1 && canMergeBoundaryTargets(merged.back(), merged.front())) {
        merged.back().chainSubnodeIds.insert(merged.back().chainSubnodeIds.end(),
                                             merged.front().chainSubnodeIds.begin() + 1,
                                             merged.front().chainSubnodeIds.end());
        merged.erase(merged.begin());
    }

    return merged;
}

std::vector<BoundaryLoopCandidate> findBoundaryLoopCandidates(
    const gt::model::GuiModel& guiModel,
    const std::vector<MembraneCreationManager::BoundaryTarget>& targets,
    bool* searchTruncated) {
    Q_UNUSED(guiModel);
    const gt::model::MembraneBoundaryLoopOptions options;
    if (searchTruncated != nullptr) *searchTruncated = false;
    if (targets.size() < 3) return {};
    if (targets.size() > options.maximumEdges) {
        if (searchTruncated != nullptr) *searchTruncated = true;
        return {};
    }

    std::vector<gt::model::MembraneBoundaryGraphEdge> edges;
    std::vector<MembraneCreationManager::BoundaryTarget> segments;
    std::set<std::pair<int, int>> seenPairs;
    bool truncated = false;
    for (const auto& target : targets) {
        if (!target.isValid()) continue;
        for (std::size_t i = 1; i < target.chainSubnodeIds.size(); ++i) {
            const int a = target.chainSubnodeIds[i - 1], b = target.chainSubnodeIds[i];
            if (a <= 0 || b <= 0 || a == b || !seenPairs.insert(std::minmax(a, b)).second) continue;
            if (edges.size() >= options.maximumEdges) { truncated = true; break; }
            edges.push_back({a, b});
            auto segment = target;
            segment.chainSubnodeIds = {a, b};
            segments.push_back(std::move(segment));
        }
        if (truncated) break;
    }
    const auto found = gt::model::MembraneBoundaryLoopService::find(edges, options);
    std::vector<BoundaryLoopCandidate> candidates;
    candidates.reserve(found.loops.size());
    for (const auto& loop : found.loops) {
        BoundaryLoopCandidate candidate;
        for (std::size_t i = 0; i < loop.edgeIndices.size(); ++i) {
            auto target = segments[static_cast<std::size_t>(loop.edgeIndices[i])];
            target.chainSubnodeIds = {loop.subnodeIds[i], loop.subnodeIds[(i + 1) % loop.subnodeIds.size()]};
            candidate.targets.push_back(std::move(target));
        }
        candidate.targets = mergeConsecutiveBoundaryTargets(std::move(candidate.targets));
        for (const auto& target : candidate.targets) {
            if (target.sourceElementId > 0 && !candidate.sourceElementIds.contains(target.sourceElementId)) {
                candidate.sourceElementIds.push_back(target.sourceElementId);
            } else if (target.sourceBeamElementId > 0
                       && !candidate.sourceBeamElementIds.contains(target.sourceBeamElementId)) {
                candidate.sourceBeamElementIds.push_back(target.sourceBeamElementId);
            }
        }
        candidates.push_back(std::move(candidate));
    }
    std::stable_sort(candidates.begin(), candidates.end(), [](const auto& lhs, const auto& rhs) {
        if (lhs.targets.size() != rhs.targets.size()) return lhs.targets.size() < rhs.targets.size();
        const int lhsFirst = !lhs.sourceElementIds.isEmpty()
                                 ? lhs.sourceElementIds.front()
                                 : (lhs.sourceBeamElementIds.isEmpty() ? 0 : lhs.sourceBeamElementIds.front());
        const int rhsFirst = !rhs.sourceElementIds.isEmpty()
                                 ? rhs.sourceElementIds.front()
                                 : (rhs.sourceBeamElementIds.isEmpty() ? 0 : rhs.sourceBeamElementIds.front());
        return lhsFirst < rhsFirst;
    });
    if (searchTruncated != nullptr) *searchTruncated = truncated || found.truncated;
    return candidates;
}

} // namespace

MembraneCreationManager::MembraneCreationManager(gt::model::GuiModel& guiModel,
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
                this, &MembraneCreationManager::handleSubnodePicked);
        connect(viewport_, &SceneViewportWidget::elementPicked,
                this, &MembraneCreationManager::handleElementPicked);
        connect(viewport_, &SceneViewportWidget::beamElementPicked,
                this, &MembraneCreationManager::handleBeamElementPicked);
    }
}

MembraneCreationManager::~MembraneCreationManager() {
    close();
}

void MembraneCreationManager::open() {
    ensureDialog();
    if (dialog_ == nullptr) {
        return;
    }
    gt::ui::placeDialogTopRight(dialog_, ownerWidget_);
    dialog_->show();
    dialog_->raise();
    dialog_->activateWindow();
    restartFlow();
}

void MembraneCreationManager::openWithInitialSelection(const QVector<int>& subnodeIds) {
    open();
    if (!isOpen() || subnodeIds.isEmpty()) {
        return;
    }
    clearSelection();
    for (int subnodeId : subnodeIds) {
        if (subnodeId > 0
            && guiModel_.findSubnode(subnodeId) != nullptr
            && guiModel_.isInteractiveSubnode(subnodeId)) {
            commitSubnodeSelection(subnodeId);
        }
    }
}

void MembraneCreationManager::close() {
    // Retire the session before signals/callbacks can re-enter the manager.
    const QPointer<MembraneCreationManager> managerGuard(this);
    const auto clearStatusText = callbacks_.clearStatusText;
    QPointer<QDialog> dialogHandle = dialog_;
    dialog_ = nullptr;
    clearDialogPointers();
    selectedBoundaryTargets_.clear();
    selectedBoundaryLoops_.clear();
    pendingStartSubnodeId_ = 0;
    pendingStartLabel_.clear();
    clearViewportGuidance();
    if (managerGuard != nullptr && dialog_ == nullptr && clearStatusText) {
        clearStatusText();
    }
    if (dialogHandle != nullptr) {
        dialogHandle->close();
        if (dialogHandle != nullptr) dialogHandle->deleteLater();
    }
}

bool MembraneCreationManager::isOpen() const noexcept {
    return dialog_ != nullptr && dialog_->isVisible();
}

bool MembraneCreationManager::trySetBoundaryFromElements(const QVector<int>& elementIds,
                                                         QString* errorMessage) {
    return trySetBoundaryFromElements(elementIds, QVector<int>{}, errorMessage);
}
bool MembraneCreationManager::trySetBoundaryFromElements(const QVector<int>& elementIds,
                                                         const QVector<int>& beamElementIds,
                                                         QString* errorMessage) {
    if (!isOpen()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Membrane creation is not active.");
        }
        return false;
    }

    const QPointer<MembraneCreationManager> managerGuard(this);
    const QPointer<QDialog> creationSession = dialog_;
    const auto sessionActive = [this, managerGuard, creationSession]() {
        return managerGuard != nullptr && creationSession != nullptr
               && dialog_ == creationSession && isOpen();
    };

    std::vector<BoundaryTarget> targets;
    targets.reserve(static_cast<std::size_t>(elementIds.size() + beamElementIds.size()));

    std::unordered_set<int> seenElementIds;
    for (int elementId : elementIds) {
        if (elementId <= 0 || seenElementIds.count(elementId) > 0) {
            continue;
        }
        seenElementIds.insert(elementId);
        BoundaryTarget target = makeElementTarget(elementId);
        if (target.isValid()) {
            targets.push_back(std::move(target));
        }
    }

    std::unordered_set<int> seenBeamElementIds;
    for (int beamElementId : beamElementIds) {
        if (beamElementId <= 0 || seenBeamElementIds.count(beamElementId) > 0) {
            continue;
        }
        seenBeamElementIds.insert(beamElementId);
        BoundaryTarget target = makeBeamElementTarget(beamElementId);
        if (target.isValid()) {
            targets.push_back(std::move(target));
        }
    }

    if (targets.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QCoreApplication::translate("CGCS", "框选至少需要三个有效线/梁单元才能形成膜边界。");
        }
        return false;
    }

    bool searchTruncated = false;
    std::vector<BoundaryLoopCandidate> candidates = findBoundaryLoopCandidates(guiModel_, targets, &searchTruncated);
    if (candidates.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = searchTruncated
                                ? QCoreApplication::translate("CGCS", "闭合边界搜索达到数量或计算上限，暂未找到候选。请框选更小的区域。")
                                : QCoreApplication::translate("CGCS", "选中的线/梁单元中没有找到闭合边界环。");
        }
        return false;
    }

    const std::vector<BoundaryTarget> previousTargets = selectedBoundaryTargets_;
    const std::vector<std::vector<BoundaryTarget>> previousLoops = selectedBoundaryLoops_;
    const int previousPendingStartSubnodeId = pendingStartSubnodeId_;
    const QString previousPendingStartLabel = pendingStartLabel_;
    const bool previousPicking = isPicking_;

    std::vector<int> selectedCandidateIndexes;
    if (candidates.size() > 1) {
        // The parent may close inside exec(). A parent-owned stack dialog
        // would then be deleted twice; QDialog::exec supports a guarded heap dialog.
        const QPointer<QDialog> chooser = new QDialog(creationSession);
        const auto deleteChooser = qScopeGuard([chooser]() {
            if (chooser != nullptr) chooser->deleteLater();
        });
        bool previewActive = true;
        QObject previewContext;
        connect(chooser, &QDialog::finished, &previewContext, [&previewActive](int) { previewActive = false; });
        connect(chooser, &QObject::destroyed, &previewContext, [&previewActive]() { previewActive = false; });
        connect(creationSession, &QObject::destroyed, &previewContext, [&previewActive]() { previewActive = false; });
        connect(creationSession, &QDialog::finished, &previewContext, [chooser, &previewActive](int) {
            previewActive = false;
            if (chooser != nullptr) chooser->reject();
        });
        chooser->setWindowTitle(QCoreApplication::translate("CGCS", "选择膜闭合框"));
        chooser->setModal(true);
        auto* layout = new QVBoxLayout(chooser);
        if (searchTruncated) {
            auto* limitLabel = new QLabel(QCoreApplication::translate("CGCS", "搜索达到上限，列表可能不完整；可缩小框选范围。"), chooser);
            limitLabel->setWordWrap(true);
            layout->addWidget(limitLabel);
        }
        auto* selectAllButton = new QPushButton(QCoreApplication::translate("CGCS", "全选"), chooser);
        layout->addWidget(selectAllButton);

        const QPointer<QListWidget> listWidget = new QListWidget(chooser);
        listWidget->setSelectionMode(QAbstractItemView::ExtendedSelection);
        for (int index = 0; index < static_cast<int>(candidates.size()); ++index) {
            const auto& candidate = candidates[static_cast<std::size_t>(index)];
            QStringList sourceIds;
            for (int id : candidate.sourceElementIds) {
                sourceIds.push_back(QStringLiteral("L%1").arg(id));
            }
            for (int id : candidate.sourceBeamElementIds) {
                sourceIds.push_back(QStringLiteral("B%1").arg(id));
            }
            QStringList previewIds;
            const int previewCount = std::min<int>(sourceIds.size(), 8);
            for (int idIndex = 0; idIndex < previewCount; ++idIndex) {
                previewIds.push_back(sourceIds[idIndex]);
            }
            if (sourceIds.size() > previewCount) {
                previewIds.push_back(QStringLiteral("..."));
            }
            listWidget->addItem(QCoreApplication::translate("CGCS", "闭合框 %1 | %2 段边界 | %3")
                                    .arg(index + 1)
                                    .arg(candidate.targets.size())
                                    .arg(previewIds.join(QStringLiteral(", "))));
        }
        layout->addWidget(listWidget);

        const auto updateSelectionPreview = [this, sessionActive, &previewActive, &candidates, listWidget]() {
            if (!previewActive || !sessionActive() || listWidget == nullptr) return;
            selectedBoundaryTargets_.clear();
            selectedBoundaryLoops_.clear();
            QVector<int> highlightedElementIds;
            const auto selectedItems = listWidget->selectedItems();
            for (QListWidgetItem* item : selectedItems) {
                const int row = listWidget->row(item);
                if (row < 0 || row >= static_cast<int>(candidates.size())) {
                    continue;
                }
                const auto& candidate = candidates[static_cast<std::size_t>(row)];
                selectedBoundaryLoops_.push_back(candidate.targets);
                for (int id : candidate.sourceElementIds) {
                    highlightedElementIds.push_back(id);
                }
            }
            pendingStartSubnodeId_ = 0;
            pendingStartLabel_.clear();
            isPicking_ = true;
            refreshUiState();
            // Updating the status may synchronously close or replace this session.
            if (!previewActive || !sessionActive()) return;
            refreshPreview();
            if (viewport_ != nullptr && !highlightedElementIds.isEmpty()) {
                viewport_->flashHighlightedElementIds(highlightedElementIds, 260);
            }
        };

        auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, chooser);
        layout->addWidget(buttonBox);
        connect(buttonBox, &QDialogButtonBox::accepted, chooser, &QDialog::accept);
        connect(buttonBox, &QDialogButtonBox::rejected, chooser, &QDialog::reject);
        {
            const QSignalBlocker blocker(listWidget);
            listWidget->setCurrentRow(0);
            if (listWidget->item(0) != nullptr) {
                listWidget->item(0)->setSelected(true);
            }
        }
        gt::ui::finalizeDialogWindow(chooser,
                                     dialog_ != nullptr ? dialog_.data() : ownerWidget_.data(),
                                     QSize(560, 420));
        connect(selectAllButton, &QPushButton::clicked, &previewContext, [listWidget, updateSelectionPreview]() {
            if (listWidget != nullptr) listWidget->selectAll();
            updateSelectionPreview();
        });
        connect(listWidget, &QListWidget::itemSelectionChanged, &previewContext, updateSelectionPreview);
        QTimer::singleShot(0, &previewContext, updateSelectionPreview);

        const int choice = chooser->exec();
        previewActive = false;
        if (!sessionActive()) {
            if (errorMessage != nullptr) *errorMessage = QCoreApplication::translate("CGCS", "膜片创建已关闭，已取消边界选择。");
            return false;
        }
        if (choice != QDialog::Accepted || listWidget == nullptr || listWidget->selectedItems().isEmpty()) {
            selectedBoundaryTargets_ = previousTargets;
            selectedBoundaryLoops_ = previousLoops;
            pendingStartSubnodeId_ = previousPendingStartSubnodeId;
            pendingStartLabel_ = previousPendingStartLabel;
            isPicking_ = previousPicking;
            refreshUiState();
            if (sessionActive()) refreshPreview();
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "已取消膜闭合框选择。");
            }
            return false;
        }
        const auto selectedItems = listWidget->selectedItems();
        for (QListWidgetItem* item : selectedItems) {
            const int row = listWidget->row(item);
            if (row >= 0 && row < static_cast<int>(candidates.size())) {
                selectedCandidateIndexes.push_back(row);
            }
        }
    } else {
        selectedCandidateIndexes.push_back(0);
    }

    selectedBoundaryTargets_.clear();
    selectedBoundaryLoops_.clear();
    QVector<int> highlightedElementIds;
    for (int selectedCandidateIndex : selectedCandidateIndexes) {
        const auto& candidate = candidates[static_cast<std::size_t>(selectedCandidateIndex)];
        selectedBoundaryLoops_.push_back(candidate.targets);
        for (int id : candidate.sourceElementIds) {
            highlightedElementIds.push_back(id);
        }
    }
    pendingStartSubnodeId_ = 0;
    pendingStartLabel_.clear();
    isPicking_ = true;
    refreshUiState();
    if (!sessionActive()) {
        if (errorMessage != nullptr) *errorMessage = QCoreApplication::translate("CGCS", "膜片创建已关闭，已取消边界选择。");
        return false;
    }
    refreshPreview();

    if (viewport_ != nullptr && !highlightedElementIds.isEmpty()) {
        viewport_->flashHighlightedElementIds(highlightedElementIds, 260);
    }
    const QString truncatedSuffix = searchTruncated
                                        ? QCoreApplication::translate("CGCS", " 候选搜索达到数量或计算上限，列表可能不完整，请框选更小的区域。")
                                        : QString();
    setHint(QCoreApplication::translate("CGCS", "已识别并选择 %1 个最小闭合框。请设置膜参数并创建。%2")
                .arg(static_cast<int>(selectedBoundaryLoops_.size()))
                .arg(truncatedSuffix));
    return true;
}
void MembraneCreationManager::ensureDialog() {
    if (dialog_ != nullptr) {
        return;
    }
    buildDialog();
}

void MembraneCreationManager::buildDialog() {
    dialog_ = new QDialog(ownerWidget_);
    dialog_->setWindowTitle(QCoreApplication::translate("CGCS", "创建膜片"));
    dialog_->setModal(false);
    dialog_->setWindowModality(Qt::NonModal);
    dialog_->setWindowFlag(Qt::WindowStaysOnTopHint, true);
    dialog_->resize(gt::ui::dps(480, 560));

    auto* rootLayout = new QVBoxLayout(dialog_);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "创建膜片"), dialog_);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* targetGroup = new QGroupBox(QCoreApplication::translate("CGCS", "边界环"), dialog_);
    auto* targetLayout = new QVBoxLayout(targetGroup);

    auto* sequenceScrollArea = new QScrollArea(targetGroup);
    sequenceScrollArea->setWidgetResizable(true);
    sequenceScrollArea->setFixedHeight(gt::ui::dp(72));
    sequenceScrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    sequenceScrollArea->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    sequenceScrollArea->setFrameShape(QFrame::StyledPanel);

    sequenceLabel_ = new QLabel(QCoreApplication::translate("CGCS", "无"), sequenceScrollArea);
    sequenceLabel_->setWordWrap(true);
    sequenceLabel_->setAlignment(Qt::AlignLeft | Qt::AlignTop);
    sequenceLabel_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    sequenceLabel_->setStyleSheet(QStringLiteral("color:#dde5ec; padding:%1px;")
                                      .arg(gt::ui::dp(6)));
    sequenceScrollArea->setWidget(sequenceLabel_);
    targetLayout->addWidget(sequenceScrollArea);

    summaryLabel_ = new QLabel(targetGroup);
    summaryLabel_->setWordWrap(true);
    summaryLabel_->setStyleSheet(QStringLiteral("color:#96a3af;"));
    targetLayout->addWidget(summaryLabel_);

    auto* targetButtonRow = new QHBoxLayout();
    startPickButton_ = new QPushButton(QCoreApplication::translate("CGCS", "开始拾取"), targetGroup);
    undoButton_ = new QPushButton(QCoreApplication::translate("CGCS", "撤销"), targetGroup);
    clearButton_ = new QPushButton(QCoreApplication::translate("CGCS", "清空"), targetGroup);
    targetButtonRow->addWidget(startPickButton_);
    targetButtonRow->addWidget(undoButton_);
    targetButtonRow->addWidget(clearButton_);
    targetButtonRow->addStretch(1);
    targetLayout->addLayout(targetButtonRow);
    rootLayout->addWidget(targetGroup);

    membraneDialog_ = new MembraneElementDialog(dialog_);
    membraneDialog_->setDialogTitles(QCoreApplication::translate("CGCS", "创建膜片"),
                                     QCoreApplication::translate("CGCS", "创建膜片"));
    membraneDialog_->setEmbeddedMode(true);
    membraneDialog_->setModal(false);
    if (auto* membraneLayout = qobject_cast<QVBoxLayout*>(membraneDialog_->layout())) {
        membraneLayout->setContentsMargins(0, 0, 0, 0);
    }
    rootLayout->addWidget(membraneDialog_);

    auto* buttonRow = new QHBoxLayout();
    applyButton_ = new QPushButton(QCoreApplication::translate("CGCS", "创建膜片"), dialog_);
    buttonRow->addWidget(applyButton_);
    buttonRow->addStretch(1);
    rootLayout->addLayout(buttonRow);

    auto* closeBox = new QDialogButtonBox(QDialogButtonBox::Close, dialog_);
    connect(closeBox, &QDialogButtonBox::rejected, this, [this]() { close(); });
    rootLayout->addWidget(closeBox);

    connect(startPickButton_, &QPushButton::clicked, this, &MembraneCreationManager::startPicking);
    connect(undoButton_, &QPushButton::clicked, this, &MembraneCreationManager::undoLastSelection);
    connect(clearButton_, &QPushButton::clicked, this, &MembraneCreationManager::clearSelection);
    connect(applyButton_, &QPushButton::clicked, this, &MembraneCreationManager::applyMembrane);
    const QPointer<QDialog> createdDialog = dialog_;
    connect(dialog_, &QDialog::finished, this, [this, createdDialog](int) {
        // A late finished signal from an old window must not clear a new session.
        if (createdDialog == nullptr || dialog_ != createdDialog) return;
        const QPointer<MembraneCreationManager> managerGuard(this);
        const auto clearStatusText = callbacks_.clearStatusText;
        dialog_ = nullptr;
        clearDialogPointers();
        selectedBoundaryTargets_.clear();
        selectedBoundaryLoops_.clear();
        pendingStartSubnodeId_ = 0;
        pendingStartLabel_.clear();
        clearViewportGuidance();
        if (managerGuard != nullptr && dialog_ == nullptr && clearStatusText) {
            clearStatusText();
        }
        if (createdDialog != nullptr) {
            createdDialog->deleteLater();
        }
    });

    refreshUiState();
    gt::ui::finalizeDialogWindow(dialog_, ownerWidget_, QSize(480, 560));
}

void MembraneCreationManager::clearDialogPointers() {
    sequenceLabel_ = nullptr;
    summaryLabel_ = nullptr;
    startPickButton_ = nullptr;
    undoButton_ = nullptr;
    clearButton_ = nullptr;
    applyButton_ = nullptr;
    membraneDialog_ = nullptr;
}

void MembraneCreationManager::resetState() {
    selectedBoundaryTargets_.clear();
    selectedBoundaryLoops_.clear();
    pendingStartSubnodeId_ = 0;
    pendingStartLabel_.clear();
    isPicking_ = false;
    refreshUiState();
    refreshPreview();
}

void MembraneCreationManager::refreshUiState() {
    if (sequenceLabel_ != nullptr) {
        sequenceLabel_->setText(formatSelectionSequence());
    }
    if (summaryLabel_ != nullptr) {
        summaryLabel_->setText(boundarySummaryText());
    }
    if (applyButton_ != nullptr) {
        applyButton_->setEnabled(canApplyMembrane());
    }
    if (undoButton_ != nullptr) {
        undoButton_->setEnabled(!selectedBoundaryTargets_.empty());
    }
    if (clearButton_ != nullptr) {
        clearButton_->setEnabled(!selectedBoundaryTargets_.empty() || pendingStartSubnodeId_ > 0);
    }
    if (isPicking_) {
        setHint(pickPrompt());
    }
}

void MembraneCreationManager::refreshPreview() {
    if (viewport_ == nullptr) {
        return;
    }

    QVector<SceneViewportWidget::PreviewMarker> markers;
    QVector<SceneViewportWidget::PreviewSegment> segments;
    const auto appendLoopPreview = [&](const std::vector<int>& loopValues, int loopIndex) {
        QVector<int> loop;
        loop.reserve(static_cast<qsizetype>(loopValues.size()));
        for (int value : loopValues) {
            loop.push_back(value);
        }
        for (int idx = 0; idx < loop.size(); ++idx) {
            SceneViewportWidget::PreviewMarker marker;
            marker.subnodeId = loop[idx];
            marker.label = loopIndex > 0
                               ? QStringLiteral("%1.%2").arg(loopIndex).arg(idx + 1)
                               : QString::number(idx + 1);
            marker.color = QColor(95, 184, 255);
            markers.push_back(marker);
            if (idx > 0) {
                SceneViewportWidget::PreviewSegment segment;
                segment.startSubnodeId = loop[idx - 1];
                segment.endSubnodeId = loop[idx];
                segment.color = QColor(95, 184, 255);
                segments.push_back(segment);
            }
        }
    };

    if (!selectedBoundaryLoops_.empty()) {
        for (int loopIndex = 0; loopIndex < static_cast<int>(selectedBoundaryLoops_.size()); ++loopIndex) {
            appendLoopPreview(boundaryLoopFromTargets(
                                  selectedBoundaryLoops_[static_cast<std::size_t>(loopIndex)]),
                              loopIndex + 1);
        }
    } else {
        appendLoopPreview(currentBoundaryLoop(), 0);
    }
    if (markers.isEmpty() && pendingStartSubnodeId_ > 0) {
        SceneViewportWidget::PreviewMarker marker;
        marker.subnodeId = pendingStartSubnodeId_;
        marker.label = QStringLiteral("1");
        marker.color = QColor(255, 214, 96);
        markers.push_back(marker);
    }
    viewport_->setConstraintPreview(markers, segments);
    viewport_->setHighlightedOwnerIds({});
}

void MembraneCreationManager::clearViewportGuidance() {
    isPicking_ = false;
    if (viewport_ == nullptr) {
        return;
    }
    viewport_->setConstraintPreview({}, {});
    viewport_->setHighlightedOwnerIds({});
    viewport_->setOperationHint(QString());
    // Keep the synchronous pickModeEnded notification last: a listener may
    // immediately open another modelling session and install its own guidance.
    viewport_->endPickMode();
}

void MembraneCreationManager::setHint(const QString& text) {
    if (viewport_ != nullptr) {
        viewport_->setOperationHint(text);
    }
    if (callbacks_.setStatusText) {
        callbacks_.setStatusText(text);
    }
}

void MembraneCreationManager::startPicking() {
    isPicking_ = true;
    refreshPreview();
    if (viewport_ != nullptr) {
        viewport_->beginBoundaryPick(pickPrompt());
    }
    setHint(pickPrompt());
}

void MembraneCreationManager::undoLastSelection() {
    if (!selectedBoundaryLoops_.empty()) {
        selectedBoundaryLoops_.clear();
        refreshUiState();
        refreshPreview();
        setHint(QCoreApplication::translate("CGCS", "已撤销多闭合框选择。"));
        return;
    }
    if (selectedBoundaryTargets_.empty() && pendingStartSubnodeId_ > 0) {
        pendingStartSubnodeId_ = 0;
        pendingStartLabel_.clear();
        refreshUiState();
        refreshPreview();
        setHint(QStringLiteral("Removed the pending boundary start point."));
        return;
    }

    if (selectedBoundaryTargets_.empty()) {
        return;
    }
    selectedBoundaryTargets_.pop_back();
    const std::vector<int> loop = currentBoundaryLoop();
    if (!isBoundaryClosed() && !loop.empty()) {
        pendingStartSubnodeId_ = loop.back();
        pendingStartLabel_ = subnodeLabel(guiModel_, pendingStartSubnodeId_);
    } else if (loop.empty()) {
        pendingStartSubnodeId_ = 0;
        pendingStartLabel_.clear();
    }
    refreshUiState();
    refreshPreview();
    setHint(QCoreApplication::translate("CGCS", "已撤销最后一段边界。"));
}

void MembraneCreationManager::clearSelection() {
    if (selectedBoundaryTargets_.empty() && selectedBoundaryLoops_.empty() && pendingStartSubnodeId_ <= 0) {
        return;
    }
    selectedBoundaryTargets_.clear();
    selectedBoundaryLoops_.clear();
    pendingStartSubnodeId_ = 0;
    pendingStartLabel_.clear();
    refreshUiState();
    refreshPreview();
    setHint(QCoreApplication::translate("CGCS", "已清空膜边界选择。"));
}

void MembraneCreationManager::restartFlow() {
    resetState();
    startPicking();
}

void MembraneCreationManager::commitSubnodeSelection(int subnodeId) {
    selectedBoundaryLoops_.clear();
    const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
    if (subnode == nullptr || !guiModel_.isInteractiveSubnode(subnodeId)) {
        setHint(QCoreApplication::translate("CGCS", "请点击有效的子节点。"));
        return;
    }

    if (isBoundaryClosed()) {
        setHint(QCoreApplication::translate("CGCS", "边界环已经闭合，请创建、撤销或清空。"));
        return;
    }

    const QString currentLabel = subnodeLabel(guiModel_, subnodeId);
    if (pendingStartSubnodeId_ <= 0) {
        pendingStartSubnodeId_ = subnodeId;
        pendingStartLabel_ = currentLabel;
        refreshUiState();
        refreshPreview();
        if (viewport_ != nullptr) {
            viewport_->flashHighlightedOwnerIds({guiModel_.ownerNodeIdForSubnode(subnodeId)});
        }
        setHint(QCoreApplication::translate("CGCS", "边界起点已设为 %1。继续拾取另一个子节点或相连线单元。")
                    .arg(currentLabel));
        return;
    }

    if (pendingStartSubnodeId_ == subnodeId) {
        setHint(selectedBoundaryTargets_.empty()
                    ? QCoreApplication::translate("CGCS", "请选择不同的子节点来创建第一段边界。")
                    : QCoreApplication::translate("CGCS", "请选择不同的子节点或相连线单元来继续边界。"));
        return;
    }

    QString errorMessage;
    if (!appendBoundaryChain({pendingStartSubnodeId_, subnodeId}, 0, 0, currentLabel, &errorMessage)) {
        setHint(errorMessage);
        return;
    }

    pendingStartSubnodeId_ = isBoundaryClosed() ? 0 : subnodeId;
    pendingStartLabel_ = isBoundaryClosed() ? QString() : currentLabel;
    if (viewport_ != nullptr) {
        viewport_->flashHighlightedOwnerIds({guiModel_.ownerNodeIdForSubnode(subnodeId)});
    }
    setHint(isBoundaryClosed()
                ? QCoreApplication::translate("CGCS", "边界环已在 %1 闭合。").arg(currentLabel)
                : QCoreApplication::translate("CGCS", "已添加边界点 %1。继续拾取下一个子节点或线单元。")
                      .arg(currentLabel));
}

void MembraneCreationManager::commitElementSelection(int elementId) {
    BoundaryTarget target = makeElementTarget(elementId);
    if (!target.isValid()) {
        setHint(QCoreApplication::translate("CGCS", "请点击有效的边界线单元。"));
        return;
    }
    QString errorMessage;
    if (!appendBoundaryChain(target.chainSubnodeIds,
                             target.sourceElementId,
                             target.sourceBeamElementId,
                             target.label,
                             &errorMessage)) {
        setHint(errorMessage);
        return;
    }
    const std::vector<int> loop = currentBoundaryLoop();
    pendingStartSubnodeId_ = isBoundaryClosed() || loop.empty() ? 0 : loop.back();
    pendingStartLabel_ = pendingStartSubnodeId_ > 0 ? subnodeLabel(guiModel_, pendingStartSubnodeId_) : QString();
    if (viewport_ != nullptr) {
        viewport_->flashHighlightedElementIds({elementId});
    }
    setHint(isBoundaryClosed()
                ? QCoreApplication::translate("CGCS", "边界环已通过边界单元 %1 闭合。").arg(target.label)
                : QCoreApplication::translate("CGCS", "已添加边界单元 %1。继续拾取下一个子节点或线单元。")
                      .arg(target.label));
}

void MembraneCreationManager::commitBeamElementSelection(int beamElementId) {
    BoundaryTarget target = makeBeamElementTarget(beamElementId);
    if (!target.isValid()) {
        setHint(QCoreApplication::translate("CGCS", "请点击有效的边界梁单元。"));
        return;
    }
    QString errorMessage;
    if (!appendBoundaryChain(target.chainSubnodeIds,
                             target.sourceElementId,
                             target.sourceBeamElementId,
                             target.label,
                             &errorMessage)) {
        setHint(errorMessage);
        return;
    }
    const std::vector<int> loop = currentBoundaryLoop();
    pendingStartSubnodeId_ = isBoundaryClosed() || loop.empty() ? 0 : loop.back();
    pendingStartLabel_ = pendingStartSubnodeId_ > 0 ? subnodeLabel(guiModel_, pendingStartSubnodeId_) : QString();
    setHint(isBoundaryClosed()
                ? QCoreApplication::translate("CGCS", "边界环已通过边界梁 %1 闭合。").arg(target.label)
                : QCoreApplication::translate("CGCS", "已添加边界梁 %1。继续拾取下一个子节点、线单元或梁单元。")
                      .arg(target.label));
}

bool MembraneCreationManager::appendBoundaryChain(const std::vector<int>& chainSubnodeIds,
                                                  int sourceElementId,
                                                  int sourceBeamElementId,
                                                  const QString& label,
                                                  QString* errorMessage) {
    selectedBoundaryLoops_.clear();
    if (chainSubnodeIds.size() < 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QCoreApplication::translate("CGCS", "边界段太短。");
        }
        return false;
    }

    std::vector<int> orientedChain = chainSubnodeIds;
    if (!selectedBoundaryTargets_.empty()) {
        const std::vector<int> loop = currentBoundaryLoop();
        if (loop.empty()) {
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "当前边界环无效。");
            }
            return false;
        }
        const int tailId = loop.back();
        if (orientedChain.front() == tailId) {
            // keep orientation
        } else if (orientedChain.back() == tailId) {
            orientedChain = reversedCopy(orientedChain);
        } else {
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "拾取的边界段没有连接到当前边界末端。");
            }
            return false;
        }
        if (isBoundaryClosed()) {
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "边界环已经闭合，请创建、撤销或清空。");
            }
            return false;
        }
    } else if (pendingStartSubnodeId_ > 0) {
        if (orientedChain.front() == pendingStartSubnodeId_) {
            // keep orientation
        } else if (orientedChain.back() == pendingStartSubnodeId_) {
            orientedChain = reversedCopy(orientedChain);
        } else {
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "拾取的边界段没有连接到当前边界起点。");
            }
            return false;
        }
    }

    BoundaryTarget target;
    target.kind = sourceElementId > 0
                      ? BoundaryTarget::Kind::Element
                      : (sourceBeamElementId > 0 ? BoundaryTarget::Kind::BeamElement : BoundaryTarget::Kind::Subnode);
    target.id = sourceElementId > 0
                    ? sourceElementId
                    : (sourceBeamElementId > 0 ? sourceBeamElementId : orientedChain.front());
    target.label = label;
    target.chainSubnodeIds = orientedChain;
    target.sourceElementId = sourceElementId;
    target.sourceBeamElementId = sourceBeamElementId;
    selectedBoundaryTargets_.push_back(target);
    refreshUiState();
    refreshPreview();
    return true;
}

std::vector<int> MembraneCreationManager::currentBoundaryLoop() const {
    std::vector<int> loop;
    for (std::size_t idx = 0; idx < selectedBoundaryTargets_.size(); ++idx) {
        const BoundaryTarget& target = selectedBoundaryTargets_[idx];
        if (!target.isValid()) {
            continue;
        }
        if (loop.empty()) {
            loop = target.chainSubnodeIds;
            continue;
        }
        for (std::size_t subIdx = 1; subIdx < target.chainSubnodeIds.size(); ++subIdx) {
            loop.push_back(target.chainSubnodeIds[subIdx]);
        }
    }
    return loop;
}

bool MembraneCreationManager::isBoundaryClosed() const {
    const std::vector<int> loop = currentBoundaryLoop();
    return loop.size() >= 3 && loop.front() == loop.back();
}

bool MembraneCreationManager::hasSelectedBoundaryLoops() const {
    return !selectedBoundaryLoops_.empty();
}

bool MembraneCreationManager::canApplyMembrane() const {
    if (backgroundRunning_) {
        return false;
    }
    if (hasSelectedBoundaryLoops()) {
        return membraneDialog_ != nullptr;
    }
    const std::vector<int> loop = currentBoundaryLoop();
    return membraneDialog_ != nullptr && loop.size() >= 4 && loop.front() == loop.back();
}

QString MembraneCreationManager::pickPrompt() const {
    return QCoreApplication::translate("CGCS", "膜片 | 拾取边界子节点或线单元，也可以框选一个闭合线单元环。");
}

QString MembraneCreationManager::formatSelectionSequence() const {
    if (!selectedBoundaryLoops_.empty()) {
        return QCoreApplication::translate("CGCS", "已选择 %1 个闭合框").arg(static_cast<int>(selectedBoundaryLoops_.size()));
    }
    if (selectedBoundaryTargets_.empty() && pendingStartSubnodeId_ <= 0) {
        return QCoreApplication::translate("CGCS", "无");
    }
    QStringList parts;
    parts.reserve(static_cast<qsizetype>(selectedBoundaryTargets_.size()) + 1);
    if (pendingStartSubnodeId_ > 0 && selectedBoundaryTargets_.empty()) {
        parts.push_back(QStringLiteral("[%1]").arg(pendingStartLabel_.isEmpty()
                                                       ? subnodeLabel(guiModel_, pendingStartSubnodeId_)
                                                       : pendingStartLabel_));
    }
    for (const BoundaryTarget& target : selectedBoundaryTargets_) {
        parts.push_back(targetDisplayText(target));
    }
    return parts.join(QStringLiteral(" -> "));
}

QString MembraneCreationManager::boundarySummaryText() const {
    if (!selectedBoundaryLoops_.empty()) {
        int edgeCount = 0;
        for (const auto& loopTargets : selectedBoundaryLoops_) {
            edgeCount += static_cast<int>(loopTargets.size());
        }
        return QCoreApplication::translate("CGCS", "已闭合 | %1 个框 | %2 段边界")
            .arg(static_cast<int>(selectedBoundaryLoops_.size()))
            .arg(edgeCount);
    }
    const std::vector<int> loop = currentBoundaryLoop();
    const int pointCount = isBoundaryClosed() ? static_cast<int>(loop.size()) - 1 : static_cast<int>(loop.size());
    const QString closureText = isBoundaryClosed() ? QCoreApplication::translate("CGCS", "已闭合") : QCoreApplication::translate("CGCS", "未闭合");
    if (pendingStartSubnodeId_ > 0 && selectedBoundaryTargets_.empty()) {
        return QCoreApplication::translate("CGCS", "已选择起点 | 1 个点");
    }
    return QCoreApplication::translate("CGCS", "%1 | %2 个点")
        .arg(closureText)
        .arg(pointCount + ((pendingStartSubnodeId_ > 0 && selectedBoundaryTargets_.empty()) ? 1 : 0));
}

MembraneCreationManager::BoundaryTarget MembraneCreationManager::makeElementTarget(int elementId) const {
    return elementTarget(guiModel_, elementId);
}

MembraneCreationManager::BoundaryTarget MembraneCreationManager::makeBeamElementTarget(int beamElementId) const {
    return beamElementTarget(guiModel_, beamElementId);
}

MembraneCreationManager::BoundaryTarget MembraneCreationManager::elementTarget(const gt::model::GuiModel& model,
                                                                               int elementId) {
    BoundaryTarget target;
    const gt::model::Element* element = model.findElement(elementId);
    if (element == nullptr || gt::model::isMembraneElement(*element) || element->subnodeIds.size() < 2) {
        return target;
    }
    target.kind = BoundaryTarget::Kind::Element;
    target.id = elementId;
    target.label = elementLabel(model, elementId);
    target.chainSubnodeIds = element->subnodeIds;
    target.sourceElementId = elementId;
    return target;
}

MembraneCreationManager::BoundaryTarget MembraneCreationManager::beamElementTarget(const gt::model::GuiModel& model,
                                                                                   int beamElementId) {
    BoundaryTarget target;
    const gt::model::BeamElement* beam = model.findBeamElement(beamElementId);
    if (beam == nullptr
        || beam->startSubnodeId <= 0
        || beam->endSubnodeId <= 0
        || beam->startSubnodeId == beam->endSubnodeId) {
        return target;
    }
    target.kind = BoundaryTarget::Kind::BeamElement;
    target.id = beamElementId;
    target.label = beamElementLabel(model, beamElementId);
    target.chainSubnodeIds = {beam->startSubnodeId, beam->endSubnodeId};
    target.sourceBeamElementId = beamElementId;
    return target;
}

void MembraneCreationManager::handleSubnodePicked(int subnodeId) {
    if (!isOpen() || !isPicking_) {
        return;
    }
    commitSubnodeSelection(subnodeId);
}

void MembraneCreationManager::handleElementPicked(int elementId) {
    if (!isOpen() || !isPicking_) {
        return;
    }
    const gt::model::Element* element = guiModel_.findElement(elementId);
    if (element != nullptr && !gt::model::isMembraneElement(*element) && element->subnodeIds.size() >= 2) {
        commitElementSelection(elementId);
        return;
    }

    if (element != nullptr && gt::model::isMembraneElement(*element)) {
        setHint(QCoreApplication::translate("CGCS", "请选择边界线单元，不要选择膜单元。"));
        return;
    }

    const gt::model::Subnode* subnode = guiModel_.findSubnode(elementId);
    if (subnode != nullptr) {
        commitSubnodeSelection(elementId);
    }
}

void MembraneCreationManager::handleBeamElementPicked(int beamElementId) {
    if (!isOpen() || !isPicking_) {
        return;
    }
    const gt::model::BeamElement* beam = guiModel_.findBeamElement(beamElementId);
    if (beam != nullptr && beam->startSubnodeId > 0 && beam->endSubnodeId > 0) {
        commitBeamElementSelection(beamElementId);
        return;
    }
    setHint(QCoreApplication::translate("CGCS", "请选择有效的边界梁单元。"));
}

namespace {

using MembraneBatchOutcome = MembraneCreationManager::BatchOutcome;

QString membraneBatchSummary(const MembraneBatchOutcome& outcome) {
    return QCoreApplication::translate("CGCS", "膜片已创建：%1 个闭合框，%2 个膜三角形，%3 个生成节点，%4 段边界线。")
        .arg(outcome.loopCount)
        .arg(static_cast<int>(outcome.created.createdMembraneElementIds.size()))
        .arg(static_cast<int>(outcome.created.createdNodeIds.size()))
        .arg(static_cast<int>(outcome.created.createdBoundaryElementIds.size()
                              + outcome.created.createdBoundaryBeamElementIds.size()));
}

// One membrane patch per loop. Reads and writes nothing but `model`, so a background run can
// work on a copy in a worker thread; loopsDone counts finished loops and stopRequested is
// checked between loops.
MembraneBatchOutcome createMembranePatches(gt::model::GuiModel& model,
                                           const std::vector<std::vector<MembraneCreationManager::BoundaryTarget>>& loops,
                                           const MembraneElementDialog::Result& settings,
                                           std::atomic_int* loopsDone,
                                           const std::atomic_bool* stopRequested) {
    using BoundaryTarget = MembraneCreationManager::BoundaryTarget;
    MembraneBatchOutcome outcome;
    outcome.loopCount = static_cast<int>(loops.size());

    // Boundary segments by the cable they replaced, in model order and kept current as patches
    // add segments: a loop next to an earlier patch looks its split edges up here instead of
    // scanning every element.
    std::unordered_map<int, std::vector<int>> segmentIdsBySource;
    const auto indexBoundarySegment = [&segmentIdsBySource](const gt::model::Element& element) {
        if (!gt::model::isMembraneElement(element) && element.membraneBoundarySegment
            && element.membraneBoundarySourceElementId > 0) {
            segmentIdsBySource[element.membraneBoundarySourceElementId].push_back(element.id);
        }
    };
    for (const gt::model::Element& element : model.elements()) {
        indexBoundarySegment(element);
    }
    // Cables and beams split by an earlier patch; the patch batch removes them only at the end.
    std::unordered_set<int> replacedElementIds;
    std::unordered_set<int> replacedBeamElementIds;

    const auto appendCurrentBoundaryTargets = [&model, &segmentIdsBySource, &replacedElementIds, &replacedBeamElementIds](
                                                  const BoundaryTarget& target,
                                                  std::vector<BoundaryTarget>* currentTargets) {
        if (currentTargets == nullptr || !target.isValid()) {
            return false;
        }
        if (target.sourceElementId > 0) {
            if (model.findElement(target.sourceElementId) != nullptr
                && !replacedElementIds.contains(target.sourceElementId)) {
                currentTargets->push_back(target);
                return true;
            }

            std::vector<BoundaryTarget> replacementTargets;
            const auto segments = segmentIdsBySource.find(target.sourceElementId);
            const std::vector<int> noSegments;
            for (int segmentId : segments != segmentIdsBySource.end() ? segments->second : noSegments) {
                const gt::model::Element* segment = model.findElement(segmentId);
                if (segment == nullptr) {
                    continue;
                }
                const gt::model::Element& element = *segment;
                if (gt::model::isMembraneElement(element)
                    || !element.membraneBoundarySegment
                    || element.membraneBoundarySourceElementId != target.sourceElementId
                    || element.subnodeIds.size() < 2) {
                    continue;
                }
                const int sourceA = element.membraneBoundarySourceStartSubnodeId;
                const int sourceB = element.membraneBoundarySourceEndSubnodeId;
                if (sourceA > 0 && sourceB > 0) {
                    const int targetA = target.chainSubnodeIds.front();
                    const int targetB = target.chainSubnodeIds.back();
                    if (!((sourceA == targetA && sourceB == targetB)
                          || (sourceA == targetB && sourceB == targetA))) {
                        continue;
                    }
                }
                BoundaryTarget replacement;
                replacement.kind = BoundaryTarget::Kind::Element;
                replacement.id = element.id;
                replacement.label = elementLabel(model, element.id);
                replacement.chainSubnodeIds = element.subnodeIds;
                replacement.sourceElementId = element.id;
                replacementTargets.push_back(std::move(replacement));
            }

            if (!replacementTargets.empty()) {
                const int startSubnodeId = target.chainSubnodeIds.front();
                const int endSubnodeId = target.chainSubnodeIds.back();
                std::vector<char> used(replacementTargets.size(), 0);
                int currentSubnodeId = startSubnodeId;
                while (currentSubnodeId != endSubnodeId) {
                    bool advanced = false;
                    for (int idx = 0; idx < static_cast<int>(replacementTargets.size()); ++idx) {
                        if (used[static_cast<std::size_t>(idx)] != 0) {
                            continue;
                        }
                        BoundaryTarget candidate = replacementTargets[static_cast<std::size_t>(idx)];
                        if (candidate.chainSubnodeIds.front() == currentSubnodeId) {
                            currentSubnodeId = candidate.chainSubnodeIds.back();
                        } else if (candidate.chainSubnodeIds.back() == currentSubnodeId) {
                            candidate.chainSubnodeIds = reversedCopy(candidate.chainSubnodeIds);
                            currentSubnodeId = candidate.chainSubnodeIds.back();
                        } else {
                            continue;
                        }
                        used[static_cast<std::size_t>(idx)] = 1;
                        currentTargets->push_back(std::move(candidate));
                        advanced = true;
                        break;
                    }
                    if (!advanced) {
                        break;
                    }
                }
                if (currentSubnodeId == endSubnodeId) {
                    return true;
                }
            }
        }

        if (target.sourceBeamElementId > 0 && model.findBeamElement(target.sourceBeamElementId) != nullptr
            && !replacedBeamElementIds.contains(target.sourceBeamElementId)) {
            currentTargets->push_back(target);
            return true;
        }

        BoundaryTarget endpointTarget = target;
        endpointTarget.sourceElementId = 0;
        endpointTarget.sourceBeamElementId = 0;
        currentTargets->push_back(std::move(endpointTarget));
        return true;
    };

    const auto makeBoundaryEdges = [&model, &appendCurrentBoundaryTargets](const std::vector<BoundaryTarget>& loopTargets,
                                                                         std::vector<gt::model::MembraneBoundaryEdgeInput>* boundaryEdges,
                                                                         QString* errorMessage) {
        if (boundaryEdges == nullptr) {
            return false;
        }
        boundaryEdges->clear();
        for (const BoundaryTarget& target : loopTargets) {
            std::vector<BoundaryTarget> currentTargets;
            if (!appendCurrentBoundaryTargets(target, &currentTargets)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QCoreApplication::translate("CGCS", "无法解析当前膜边界段。");
                }
                return false;
            }
            for (const BoundaryTarget& currentTarget : currentTargets) {
                if (!currentTarget.isValid()) {
                    continue;
                }
                gt::model::MembraneBoundaryEdgeInput input;
                input.startSubnodeId = currentTarget.chainSubnodeIds.front();
                input.endSubnodeId = currentTarget.chainSubnodeIds.back();
                input.sourceElementId = currentTarget.sourceElementId;
                input.sourceBeamElementId = currentTarget.sourceBeamElementId;
                input.chainSubnodeIds = currentTarget.chainSubnodeIds;
                if (currentTarget.sourceElementId > 0) {
                    const gt::model::Element* sourceElement = model.findElement(currentTarget.sourceElementId);
                    if (sourceElement != nullptr && !gt::model::isMembraneElement(*sourceElement)) {
                        std::vector<int> reversedSource = sourceElement->subnodeIds;
                        std::reverse(reversedSource.begin(), reversedSource.end());
                        input.preserveSourceElement =
                            currentTarget.chainSubnodeIds != sourceElement->subnodeIds
                            && currentTarget.chainSubnodeIds != reversedSource;
                    }
                }
                boundaryEdges->push_back(input);
            }
        }
        if (boundaryEdges->size() < 3) {
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "膜边界至少需要三段边界。");
            }
            return false;
        }
        return true;
    };

    QString errorMessage;
    bool failed = false;
    const QString patchBaseName = QStringLiteral("膜片");
    {
        // One bulk scope and one patch batch for all loops: per-loop self-weight, group and
        // lookup refreshes and whole-model boundary scans made N loops cost O(N^2).
        auto bulkMutation = model.beginBulkMutation();
        gt::model::MembranePatchBatch patchBatch;
        for (int loopIndex = 0; loopIndex < static_cast<int>(loops.size()); ++loopIndex) {
            if (stopRequested != nullptr && stopRequested->load()) {
                outcome.stopped = true;
                break;
            }
            std::vector<gt::model::MembraneBoundaryEdgeInput> boundaryEdges;
            if (!makeBoundaryEdges(loops[static_cast<std::size_t>(loopIndex)], &boundaryEdges, &errorMessage)) {
                outcome.errorMessage = errorMessage;
                outcome.failureText = errorMessage;
                failed = true;
                break;
            }

            gt::model::MembranePatchOptions patchOptions;
            patchOptions.divisionCount = std::max(1, settings.divisionCount);
            gt::model::MembranePatchMesh mesh;
            if (!gt::model::MembranePatchBuilder::buildMesh(model, boundaryEdges, patchOptions, &mesh,
                                                            &errorMessage, &patchBatch)) {
                outcome.errorMessage = errorMessage;
                outcome.failureText = errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "膜网格生成失败。") : errorMessage;
                failed = true;
                break;
            }

            gt::model::MembranePatchCreateResult createPatchResult;
            if (!gt::model::MembranePatchBuilder::createPatch(model,
                                                              mesh,
                                                              settings.analysisType,
                                                              settings.stiffness,
                                                              settings.forceValue,
                                                              settings.poissonRatio,
                                                              settings.resetReferenceMetricToCurrent,
                                                              settings.rhoOverE,
                                                              settings.elasticModulus,
                                                              settings.thickness,
                                                              settings.density,
                                                              patchBaseName,
                                                              &createPatchResult,
                                                              &errorMessage,
                                                              &patchBatch)) {
                outcome.errorMessage = errorMessage;
                outcome.failureText = errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "膜片创建失败。") : errorMessage;
                failed = true;
                break;
            }

            for (int elementId : createPatchResult.createdMembraneElementIds) {
                model.updateMembraneMaterialModel(elementId,
                                                  settings.materialModel,
                                                  settings.membraneE1,
                                                  settings.membraneE2,
                                                  settings.membraneG12,
                                                  settings.membraneNu12,
                                                  settings.membraneMaterialAngle);
            }
            for (int id : createPatchResult.replacedBoundaryElementIds) {
                if (replacedElementIds.insert(id).second) outcome.created.replacedBoundaryElementIds.push_back(id);
            }
            for (int id : createPatchResult.replacedBoundaryBeamElementIds) {
                if (!replacedBeamElementIds.contains(id)) outcome.created.replacedBoundaryBeamElementIds.push_back(id);
            }
            replacedElementIds.insert(createPatchResult.replacedBoundaryElementIds.begin(),
                                      createPatchResult.replacedBoundaryElementIds.end());
            replacedBeamElementIds.insert(createPatchResult.replacedBoundaryBeamElementIds.begin(),
                                          createPatchResult.replacedBoundaryBeamElementIds.end());
            for (int elementId : createPatchResult.createdBoundaryElementIds) {
                if (const gt::model::Element* segment = model.findElement(elementId)) {
                    indexBoundarySegment(*segment);
                }
            }

            outcome.created.createdNodeIds.insert(outcome.created.createdNodeIds.end(),
                                                  createPatchResult.createdNodeIds.begin(),
                                                  createPatchResult.createdNodeIds.end());
            outcome.created.createdMembraneElementIds.insert(outcome.created.createdMembraneElementIds.end(),
                                                             createPatchResult.createdMembraneElementIds.begin(),
                                                             createPatchResult.createdMembraneElementIds.end());
            outcome.created.createdBoundaryElementIds.insert(outcome.created.createdBoundaryElementIds.end(),
                                                             createPatchResult.createdBoundaryElementIds.begin(),
                                                             createPatchResult.createdBoundaryElementIds.end());
            outcome.created.createdBoundaryBeamElementIds.insert(outcome.created.createdBoundaryBeamElementIds.end(),
                                                                 createPatchResult.createdBoundaryBeamElementIds.begin(),
                                                                 createPatchResult.createdBoundaryBeamElementIds.end());
            if (loopsDone != nullptr) {
                loopsDone->fetch_add(1);
            }
        }
        if (!failed && !outcome.stopped) {
            gt::model::MembranePatchBuilder::finishBatch(model, &patchBatch);
        }
    }
    outcome.ok = !failed && !outcome.stopped;
    return outcome;
}

} // namespace

std::vector<std::vector<MembraneCreationManager::BoundaryTarget>> MembraneCreationManager::findClosedLoops(
    const gt::model::GuiModel& model,
    const std::vector<BoundaryTarget>& targets,
    bool* searchTruncated) {
    std::vector<std::vector<BoundaryTarget>> loops;
    for (BoundaryLoopCandidate& candidate : findBoundaryLoopCandidates(model, targets, searchTruncated)) {
        loops.push_back(std::move(candidate.targets));
    }
    return loops;
}

MembraneCreationManager::BatchOutcome MembraneCreationManager::createPatches(
    gt::model::GuiModel& model,
    const std::vector<std::vector<BoundaryTarget>>& loops,
    const MembraneElementDialog::Result& settings,
    std::atomic_int* loopsDone,
    const std::atomic_bool* stopRequested) {
    return createMembranePatches(model, loops, settings, loopsDone, stopRequested);
}

QString MembraneCreationManager::batchSummary(const BatchOutcome& outcome) {
    return membraneBatchSummary(outcome);
}

void MembraneCreationManager::applyMembrane() {
    if (!canApplyMembrane()) {
        setHint(QCoreApplication::translate("CGCS", "请先建立闭合边界环，再创建膜片。"));
        return;
    }

    std::vector<std::vector<BoundaryTarget>> loopsToCreate = selectedBoundaryLoops_;
    if (loopsToCreate.empty()) {
        loopsToCreate.push_back(selectedBoundaryTargets_);
    }

    loopsToCreate.erase(std::remove_if(loopsToCreate.begin(),
                                       loopsToCreate.end(),
                                       [](const auto& loopTargets) {
                                           return loopTargets.size() < 3;
                                       }),
                        loopsToCreate.end());
    if (loopsToCreate.empty()) {
        setHint(QCoreApplication::translate("CGCS", "膜边界至少需要三段边界。"));
        return;
    }

    const MembraneElementDialog::Result createResult = membraneDialog_->result();
    if (callbacks_.commitModel) {
        if (callbacks_.confirmModelChange && !callbacks_.confirmModelChange()) {
            return;
        }
        startBackgroundRun(std::move(loopsToCreate), createResult);
        return;
    }

    if (callbacks_.captureUndoSnapshot && !callbacks_.captureUndoSnapshot()) {
        return;
    }
    gt::model::GuiModel working = guiModel_;
    const MembraneBatchOutcome outcome = createMembranePatches(working, loopsToCreate, createResult, nullptr, nullptr);
    if (!outcome.ok) {
        if (callbacks_.discardUndoSnapshot) {
            callbacks_.discardUndoSnapshot();
        }
        QMessageBox::warning(dialog_, QCoreApplication::translate("CGCS", "创建膜片"), outcome.failureText);
        setHint(outcome.errorMessage);
        return;
    }
    guiModel_ = std::move(working);
    if (callbacks_.refreshModelView) {
        callbacks_.refreshModelView();
    }
    setHint(membraneBatchSummary(outcome));
    restartFlow();
}

void MembraneCreationManager::startBackgroundRun(std::vector<std::vector<BoundaryTarget>> loops,
                                                 const MembraneElementDialog::Result& settings) {
    auto model = std::make_shared<gt::model::GuiModel>(guiModel_);
    auto loopsDone = std::make_shared<std::atomic_int>(0);
    auto stopRequested = std::make_shared<std::atomic_bool>(false);
    const quint64 sourceVersion = callbacks_.modelVersion ? callbacks_.modelVersion() : 0;
    backgroundRunning_ = true;
    backgroundLoopCount_ = static_cast<int>(loops.size());
    backgroundLoopsDone_ = loopsDone;
    backgroundStopRequested_ = stopRequested;
    if (backgroundProgressTimer_ == nullptr) {
        backgroundProgressTimer_ = new QTimer(this);
        backgroundProgressTimer_->setInterval(100);
        connect(backgroundProgressTimer_, &QTimer::timeout, this, &MembraneCreationManager::reportBackgroundProgress);
    }
    backgroundProgressTimer_->start();
    reportBackgroundProgress();
    // Free for the next selection; Create stays disabled until this run is written back.
    restartFlow();

    const QPointer<MembraneCreationManager> manager(this);
    std::thread([manager, model, loops = std::move(loops), settings, loopsDone, stopRequested, sourceVersion]() {
        auto outcome = std::make_shared<MembraneBatchOutcome>();
        try {
            *outcome = createMembranePatches(*model, loops, settings, loopsDone.get(), stopRequested.get());
        } catch (const std::exception& ex) {
            outcome->failureText = QString::fromUtf8(ex.what());
            outcome->errorMessage = outcome->failureText;
        }
        QCoreApplication* application = QCoreApplication::instance();
        if (application == nullptr) {
            return;
        }
        QMetaObject::invokeMethod(application, [manager, model, outcome, sourceVersion]() {
            if (manager == nullptr) {
                return;
            }
            MembraneCreationManager& self = *manager;
            self.backgroundRunning_ = false;
            self.backgroundLoopsDone_.reset();
            self.backgroundStopRequested_.reset();
            if (self.backgroundProgressTimer_ != nullptr) {
                self.backgroundProgressTimer_->stop();
            }
            if (self.callbacks_.backgroundProgress) {
                self.callbacks_.backgroundProgress(false, outcome->loopCount, outcome->loopCount);
            }
            self.refreshUiState();
            QWidget* parent = self.dialog_ != nullptr ? self.dialog_.data() : self.ownerWidget_.data();
            if (outcome->stopped) {
                self.showResultText(QCoreApplication::translate("CGCS", "膜片创建已取消，模型未改动。"));
                return;
            }
            if (!outcome->ok) {
                QMessageBox::warning(parent, QCoreApplication::translate("CGCS", "创建膜片"), outcome->failureText);
                self.showResultText(outcome->errorMessage);
                return;
            }
            if (self.callbacks_.modelVersion && self.callbacks_.modelVersion() != sourceVersion) {
                QMessageBox::warning(parent,
                                     QCoreApplication::translate("CGCS", "创建膜片"),
                                     QCoreApplication::translate("CGCS", "后台创建期间模型已被修改，本次膜片未写入模型。"));
                self.showResultText(QCoreApplication::translate("CGCS", "模型已变更，膜片未写入。"));
                return;
            }
            if (self.callbacks_.commitModel(std::move(*model))) {
                self.showResultText(membraneBatchSummary(*outcome));
            }
        }, Qt::QueuedConnection);
    }).detach();
}

void MembraneCreationManager::reportBackgroundProgress() {
    if (backgroundRunning_ && callbacks_.backgroundProgress) {
        callbacks_.backgroundProgress(true,
                                      backgroundLoopsDone_ != nullptr ? backgroundLoopsDone_->load() : 0,
                                      backgroundLoopCount_);
    }
}

void MembraneCreationManager::cancelBackgroundRun() {
    if (backgroundStopRequested_ != nullptr) {
        backgroundStopRequested_->store(true);
    }
}

void MembraneCreationManager::showResultText(const QString& text) {
    if (isOpen()) {
        setHint(text);
    } else if (callbacks_.setStatusText) {
        callbacks_.setStatusText(text);
    }
}
