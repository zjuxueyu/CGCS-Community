#include "managers/NodePlacementManager.h"

#include <QTimer>

#include "SceneViewportWidget.h"
#include "dialogs/NodeCreationDialog.h"
#include "modelling/PlacementSnapService.h"
#include "ui/UiHelpers.h"

namespace {

SceneViewportWidget::PlacementSettings settingsFromDialog(const NodeCreationDialog& dialog,
                                                          bool hasBasePoint,
                                                          const QVector3D& basePoint) {
    const NodeCreationDialog::PlacementOptions options = dialog.placementOptions();
    SceneViewportWidget::PlacementSettings settings;
    switch (options.workPlane) {
    case 1:
        settings.workPlane = SceneViewportWidget::PlacementWorkPlane::XY;
        break;
    case 2:
        settings.workPlane = SceneViewportWidget::PlacementWorkPlane::XZ;
        break;
    case 3:
        settings.workPlane = SceneViewportWidget::PlacementWorkPlane::YZ;
        break;
    default:
        settings.workPlane = SceneViewportWidget::PlacementWorkPlane::Auto;
        break;
    }
    settings.planeOffsets = options.planeOffsets;
    settings.snapFilter = options.snapFilter;
    settings.typedInput = true;
    settings.hasBasePoint = hasBasePoint;
    settings.basePoint = basePoint;
    return settings;
}

SceneViewportWidget::PlacementPreview singleNodePreview() {
    SceneViewportWidget::PlacementPreview preview;
    preview.markerPoints.push_back(QVector3D(0.0f, 0.0f, 0.0f));
    return preview;
}

} // namespace

NodePlacementManager::NodePlacementManager(SceneViewportWidget* viewport, QWidget* ownerWidget, Callbacks callbacks)
    : QObject(ownerWidget)
    , viewport_(viewport)
    , ownerWidget_(ownerWidget)
    , callbacks_(std::move(callbacks)) {
    if (viewport_ != nullptr) {
        connect(viewport_, &SceneViewportWidget::placementHovered, this, &NodePlacementManager::handleHovered);
        connect(viewport_, &SceneViewportWidget::placementClicked, this, &NodePlacementManager::handleClicked);
        connect(viewport_, &SceneViewportWidget::placementHoverLeft, this, &NodePlacementManager::handleHoverLeft);
        connect(viewport_, &SceneViewportWidget::pickModeEnded, this, &NodePlacementManager::handlePickModeEnded);
    }
}

NodePlacementManager::~NodePlacementManager() {
    close();
}

void NodePlacementManager::open() {
    if (dialog_ == nullptr) {
        dialog_ = new NodeCreationDialog(ownerWidget_);
        gt::ui::placeDialogTopRight(dialog_, ownerWidget_);
        connect(dialog_, &NodeCreationDialog::applyRequested, this, [this]() {
            // 对话框“创建”按钮：按对话框中的坐标创建。
            if (dialog_ != nullptr) {
                createAt(dialog_->placementPoint());
            }
        });
        connect(dialog_, &NodeCreationDialog::placementOptionsChanged, this, &NodePlacementManager::pushSettings);
        connect(dialog_, &NodeCreationDialog::coordinatesEdited, this, [this]() {
            if (dialog_ != nullptr) {
                committedPoint_ = dialog_->placementPoint();
            }
        });
        connect(dialog_, &NodeCreationDialog::batchImportRequested, this, &NodePlacementManager::importNodes);
        connect(dialog_, &QDialog::finished, this, [this](int) {
            QPointer<NodeCreationDialog> handle = dialog_;
            dialog_ = nullptr;
            hovering_ = false;
            hasLastPoint_ = false;
            if (viewport_ != nullptr && viewport_->pickMode() == SceneViewportWidget::PickMode::Placement) {
                changingMode_ = true;
                viewport_->endPickMode();
                changingMode_ = false;
            }
            if (callbacks_.clearStatusText) {
                callbacks_.clearStatusText();
            }
            if (handle != nullptr) {
                handle->deleteLater();
            }
        });
        committedPoint_ = dialog_->placementPoint();
        hovering_ = false;
    }
    // 不激活对话框：键盘焦点留在主窗口/绘图区，直接键入的坐标即进入绘图区输入框。
    dialog_->setAttribute(Qt::WA_ShowWithoutActivating, true);
    dialog_->show();
    dialog_->raise();
    dialog_->setAttribute(Qt::WA_ShowWithoutActivating, false);
    syncPlacementMode();
    if (viewport_ != nullptr) {
        viewport_->setFocus(Qt::OtherFocusReason);
    }
}

void NodePlacementManager::close() {
    if (dialog_ != nullptr) {
        // finished 处理器负责结束放置模式并释放对话框。
        dialog_->reject();
    }
}

bool NodePlacementManager::isOpen() const noexcept {
    return dialog_ != nullptr && dialog_->isVisible();
}

bool NodePlacementManager::handleEscape() {
    if (!isOpen()) {
        return false;
    }
    close();
    return true;
}

void NodePlacementManager::syncPlacementMode() {
    if (viewport_ == nullptr || dialog_ == nullptr) {
        return;
    }
    changingMode_ = true;
    // 不显示绘图区左上角的操作提示框。
    viewport_->beginPlacement(settingsFromDialog(*dialog_, hasLastPoint_, lastPoint_));
    viewport_->setPlacementPreview(singleNodePreview());
    changingMode_ = false;
}

void NodePlacementManager::pushSettings() {
    if (viewport_ == nullptr || dialog_ == nullptr
        || viewport_->pickMode() != SceneViewportWidget::PickMode::Placement) {
        return;
    }
    viewport_->setPlacementSettings(settingsFromDialog(*dialog_, hasLastPoint_, lastPoint_));
}

void NodePlacementManager::createAt(const QVector3D& point) {
    if (dialog_ == nullptr || !callbacks_.applyCreation) {
        return;
    }
    QPointer<NodeCreationDialog> handle = dialog_;
    callbacks_.applyCreation(*dialog_);
    if (handle == nullptr) {
        return;
    }
    // 创建后对话框保留本次坐标，继续悬停/单击/键入可接着放置下一个；本点成为相对输入的基点。
    committedPoint_ = point;
    hasLastPoint_ = true;
    lastPoint_ = point;
    if (viewport_ != nullptr && viewport_->pickMode() == SceneViewportWidget::PickMode::Placement) {
        viewport_->setPlacementSettings(settingsFromDialog(*dialog_, hasLastPoint_, lastPoint_));
    }
}

void NodePlacementManager::importNodes() {
    if (dialog_ == nullptr || !callbacks_.importNodes) {
        return;
    }
    QPointer<NodeCreationDialog> handle = dialog_;
    const int created = callbacks_.importNodes(*dialog_);
    if (handle == nullptr || created <= 0 || viewport_ == nullptr) {
        return;
    }
    // 放置期间投影基准是冻结的，导入的点可能落在视野外：结束放置、重新取景后再恢复放置。
    changingMode_ = true;
    viewport_->endPickMode();
    viewport_->fitView();
    changingMode_ = false;
    hovering_ = false;
    syncPlacementMode();
}

void NodePlacementManager::handleHovered(const QVector3D& point, int snapKind, int planeAxis) {
    Q_UNUSED(snapKind);
    if (dialog_ == nullptr) {
        return;
    }
    dialog_->setActivePlaneAxis(planeAxis);
    if (!hovering_) {
        committedPoint_ = dialog_->placementPoint();
        hovering_ = true;
    }
    if (!dialog_->isEditingCoordinates()) {
        dialog_->setPlacementPoint(point);
    }
}

void NodePlacementManager::handleHoverLeft() {
    if (dialog_ == nullptr || !hovering_) {
        return;
    }
    dialog_->setPlacementPoint(committedPoint_);
    hovering_ = false;
}

void NodePlacementManager::handleClicked(const QVector3D& point, int snapKind, int planeAxis) {
    Q_UNUSED(snapKind);
    Q_UNUSED(planeAxis);
    if (dialog_ == nullptr) {
        return;
    }
    // 单击与键入坐标回车都走这里。
    dialog_->setPlacementPoint(point);
    createAt(point);
}

void NodePlacementManager::handlePickModeEnded() {
    if (changingMode_ || dialog_ == nullptr || resumeQueued_) {
        return;
    }
    // 放置模式被别处结束：若随后有其他工具接管了拾取（如开始创建单元），关闭本对话框；
    // 若只是通用的结束（撤销、刷新等），在事件循环回来后恢复放置。
    resumeQueued_ = true;
    QTimer::singleShot(0, this, [this]() {
        resumeQueued_ = false;
        if (dialog_ == nullptr || viewport_ == nullptr) {
            return;
        }
        if (viewport_->pickMode() != SceneViewportWidget::PickMode::None) {
            if (viewport_->pickMode() != SceneViewportWidget::PickMode::Placement) {
                close();
            }
            return;
        }
        hovering_ = false;
        syncPlacementMode();
    });
}
