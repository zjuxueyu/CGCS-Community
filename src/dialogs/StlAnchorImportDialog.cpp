#include "dialogs/StlAnchorImportDialog.h"

#include <algorithm>
#include <cmath>
#include <QAbstractItemView>
#include <QDialogButtonBox>
#include <QFont>
#include <QHBoxLayout>
#include <QLabel>
#include <QLinearGradient>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QVBoxLayout>

#include "model/StlAnchorService.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

class StlAnchorImportDialog::PreviewWidget : public QWidget {
public:
    explicit PreviewWidget(StlAnchorImportDialog* owner, QWidget* parent = nullptr)
        : QWidget(parent),
          owner_(owner) {
        setMinimumSize(gt::ui::dps(360, 360));
        setMouseTracking(true);
    }

protected:
    void mousePressEvent(QMouseEvent* event) override {
        if (owner_ == nullptr || event == nullptr) {
            QWidget::mousePressEvent(event);
            return;
        }
        if (event->button() == Qt::RightButton) {
            rotating_ = true;
            lastMousePos_ = event->position().toPoint();
            setCursor(Qt::ClosedHandCursor);
            event->accept();
            return;
        }
        if (event->button() != Qt::LeftButton) {
            QWidget::mousePressEvent(event);
            return;
        }
        const int candidateIndex = owner_->resolveClickedCandidateIndex(event->position().toPoint());
        if (candidateIndex >= 0) {
            owner_->toggleCandidate(candidateIndex);
            event->accept();
            return;
        }
        QWidget::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (owner_ == nullptr || event == nullptr) {
            QWidget::mouseMoveEvent(event);
            return;
        }
        if (rotating_) {
            const QPoint currentPos = event->position().toPoint();
            const QPoint delta = currentPos - lastMousePos_;
            lastMousePos_ = currentPos;
            owner_->previewCamera_.yawDeg += static_cast<float>(delta.x()) * 0.55f;
            owner_->previewCamera_.pitchDeg += static_cast<float>(delta.y()) * 0.40f;
            owner_->previewCamera_.pitchDeg = std::clamp(owner_->previewCamera_.pitchDeg, -89.0f, 89.0f);
            update();
            event->accept();
            return;
        }
        QWidget::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event != nullptr && event->button() == Qt::RightButton && rotating_) {
            rotating_ = false;
            unsetCursor();
            event->accept();
            return;
        }
        QWidget::mouseReleaseEvent(event);
    }

    void wheelEvent(QWheelEvent* event) override {
        if (owner_ == nullptr || event == nullptr) {
            QWidget::wheelEvent(event);
            return;
        }
        const QPoint angleDelta = event->angleDelta();
        if (angleDelta.y() == 0) {
            QWidget::wheelEvent(event);
            return;
        }
        const float factor = angleDelta.y() > 0 ? 1.12f : (1.0f / 1.12f);
        owner_->previewCamera_.zoomScale = std::clamp(owner_->previewCamera_.zoomScale * factor, 0.25f, 6.0f);
        update();
        event->accept();
    }

    void paintEvent(QPaintEvent* event) override {
        Q_UNUSED(event);
        if (owner_ == nullptr) {
            return;
        }

        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);

        QLinearGradient gradient(rect().bottomLeft(), rect().topLeft());
        gradient.setColorAt(0.0, QColor(26, 31, 37));
        gradient.setColorAt(1.0, QColor(32, 38, 45));
        painter.fillRect(rect(), gradient);

        const QRectF safeRect = owner_->previewSafeRect();
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.drawRect(safeRect);

        QVector3D minPoint;
        QVector3D maxPoint;
        bool hasPoints = false;
        owner_->computePreviewBounds(minPoint, maxPoint, hasPoints);
        if (!hasPoints) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(safeRect, Qt::AlignCenter, QStringLiteral("No STL preview"));
            return;
        }

        const QVector3D center = 0.5f * (minPoint + maxPoint);
        const QVector3D span = maxPoint - minPoint;
        const float extent = std::max({std::abs(span.x()), std::abs(span.y()), std::abs(span.z()), 1.0f});
        const float scale = static_cast<float>(0.78 * std::min(safeRect.width(), safeRect.height()) / extent)
                            * owner_->previewCamera_.zoomScale;

        if (!owner_->importData_.meshVertices.empty() && !owner_->importData_.meshFaces.empty()) {
            std::vector<QPointF> projectedMesh;
            projectedMesh.reserve(owner_->importData_.meshVertices.size());
            for (const QVector3D& vertex : owner_->importData_.meshVertices) {
                projectedMesh.push_back(owner_->projectPoint(owner_->applyPreviewRotation(vertex, center), safeRect, scale, QVector3D(0.0f, 0.0f, 0.0f)));
            }

            painter.setBrush(QColor(160, 172, 184, 42));
            painter.setPen(QPen(QColor(120, 132, 144, 110), 0.8));
            for (const auto& face : owner_->importData_.meshFaces) {
                if (face[0] < 0 || face[1] < 0 || face[2] < 0
                    || face[0] >= static_cast<int>(projectedMesh.size())
                    || face[1] >= static_cast<int>(projectedMesh.size())
                    || face[2] >= static_cast<int>(projectedMesh.size())) {
                    continue;
                }
                QPolygonF polygon;
                polygon << projectedMesh[static_cast<std::size_t>(face[0])]
                        << projectedMesh[static_cast<std::size_t>(face[1])]
                        << projectedMesh[static_cast<std::size_t>(face[2])];
                painter.drawPolygon(polygon);
            }
        }

        const int currentRow = owner_->candidateList_ != nullptr ? owner_->candidateList_->currentRow() : -1;
        for (std::size_t idx = 0; idx < owner_->importData_.candidatePoints.size(); ++idx) {
            const QPointF p = owner_->projectPoint(owner_->applyPreviewRotation(owner_->importData_.candidatePoints[idx], center),
                                                   safeRect,
                                                   scale,
                                                   QVector3D(0.0f, 0.0f, 0.0f));
            const bool selected = idx < owner_->importData_.selectedMask.size() && owner_->importData_.selectedMask[idx];
            const bool current = static_cast<int>(idx) == currentRow;
            painter.setBrush(selected ? QColor(219, 55, 55) : QColor(125, 130, 138));
            painter.setPen(QPen(selected ? QColor(166, 52, 52) : QColor(168, 178, 188), 1.0));
            const qreal radius = selected ? 5.4 : 3.4;
            painter.drawEllipse(p, radius, radius);
            if (current) {
                painter.setBrush(Qt::NoBrush);
                painter.setPen(QPen(QColor(255, 199, 74), 1.8));
                painter.drawEllipse(p, radius + 4.2, radius + 4.2);
            }
        }

        painter.setPen(QColor(201, 211, 220));
        QFont titleFont = painter.font();
        titleFont.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
        titleFont.setBold(true);
        painter.setFont(titleFont);
        painter.drawText(QRectF(safeRect.left() + 8.0, safeRect.top() + 6.0, 220.0, 18.0),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QStringLiteral("Mesh Preview"));
        painter.setPen(QColor(154, 166, 178));
        QFont hintFont = painter.font();
        hintFont.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
        hintFont.setBold(false);
        painter.setFont(hintFont);
    }

private:
    StlAnchorImportDialog* owner_ = nullptr;
    bool rotating_ = false;
    QPoint lastMousePos_;
};

StlAnchorImportDialog::StlAnchorImportDialog(const gt::model::StlImportData& importData,
                                             QWidget* parent)
    : QDialog(parent),
      importData_(importData) {
    setWindowTitle(QStringLiteral("STL Anchor Selection"));
    setModal(true);
    resize(gt::ui::dps(900, 620));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QStringLiteral("STL Anchor Selection"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(14.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* contentRow = new QHBoxLayout();
    contentRow->setSpacing(gt::ui::dp(12));

    previewWidget_ = new PreviewWidget(this, this);
    contentRow->addWidget(previewWidget_, 1);

    auto* rightPanel = new QWidget(this);
    rightPanel->setFixedWidth(gt::ui::dp(320));
    auto* rightLayout = new QVBoxLayout(rightPanel);
    rightLayout->setContentsMargins(0, 0, 0, 0);
    rightLayout->setSpacing(gt::ui::dp(8));

    summaryLabel_ = new QLabel(this);
    QFont summaryFont = summaryLabel_->font();
    summaryFont.setBold(true);
    summaryLabel_->setFont(summaryFont);
    rightLayout->addWidget(summaryLabel_);

    auto* actionRow = new QWidget(this);
    auto* actionLayout = new QHBoxLayout(actionRow);
    actionLayout->setContentsMargins(0, 0, 0, 0);
    actionLayout->setSpacing(6);
    auto* autoButton = new QPushButton(QStringLiteral("Auto Select"), actionRow);
    auto* selectAllButton = new QPushButton(QStringLiteral("Select All"), actionRow);
    auto* clearAllButton = new QPushButton(QStringLiteral("Clear All"), actionRow);
    actionLayout->addWidget(autoButton);
    actionLayout->addWidget(selectAllButton);
    actionLayout->addWidget(clearAllButton);
    rightLayout->addWidget(actionRow);

    candidateList_ = new QListWidget(this);
    candidateList_->setSelectionMode(QAbstractItemView::SingleSelection);
    rightLayout->addWidget(candidateList_, 1);

    contentRow->addWidget(rightPanel, 0);
    rootLayout->addLayout(contentRow, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, [this]() {
        const bool hasAnchor = std::any_of(importData_.selectedMask.begin(), importData_.selectedMask.end(), [](bool flag) {
            return flag;
        });
        if (!hasAnchor) {
            return;
        }
        accept();
    });
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(candidateList_, &QListWidget::itemChanged, this, [this](QListWidgetItem* item) {
        if (item == nullptr) {
            return;
        }
        const int row = candidateList_->row(item);
        if (row < 0 || row >= static_cast<int>(importData_.selectedMask.size())) {
            return;
        }
        importData_.selectedMask[static_cast<std::size_t>(row)] = item->checkState() == Qt::Checked;
        refreshSummary();
        if (previewWidget_ != nullptr) {
            previewWidget_->update();
        }
    });

    connect(candidateList_, &QListWidget::currentRowChanged, this, [this](int row) {
        Q_UNUSED(row);
        if (previewWidget_ != nullptr) {
            previewWidget_->update();
        }
    });

    connect(selectAllButton, &QPushButton::clicked, this, [this]() {
        importData_.selectedMask.assign(importData_.candidatePoints.size(), true);
        refreshCandidateList();
        if (previewWidget_ != nullptr) {
            previewWidget_->update();
        }
    });

    connect(clearAllButton, &QPushButton::clicked, this, [this]() {
        importData_.selectedMask.assign(importData_.candidatePoints.size(), false);
        refreshCandidateList();
        if (previewWidget_ != nullptr) {
            previewWidget_->update();
        }
    });

    connect(autoButton, &QPushButton::clicked, this, [this]() {
        importData_.selectedMask = gt::model::StlAnchorService::buildAutoSelection(importData_.candidatePoints, 16);
        refreshCandidateList();
        if (previewWidget_ != nullptr) {
            previewWidget_->update();
        }
    });

    refreshCandidateList();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(900, 620));
}

StlAnchorImportDialog::Result StlAnchorImportDialog::result() const {
    Result value;
    value.confirmed = true;
    value.candidatePoints = importData_.candidatePoints;
    value.selectedMask = importData_.selectedMask;
    value.meshVertices = importData_.meshVertices;
    value.meshFaces = importData_.meshFaces;
    for (std::size_t idx = 0; idx < importData_.candidatePoints.size() && idx < importData_.selectedMask.size(); ++idx) {
        if (importData_.selectedMask[idx]) {
            value.anchorPoints.push_back(importData_.candidatePoints[idx]);
        }
    }
    return value;
}

void StlAnchorImportDialog::refreshCandidateList() {
    if (candidateList_ == nullptr) {
        return;
    }
    candidateList_->blockSignals(true);
    const int currentRow = candidateList_->currentRow();
    candidateList_->clear();
    for (std::size_t idx = 0; idx < importData_.candidatePoints.size(); ++idx) {
        const QVector3D& point = importData_.candidatePoints[idx];
        auto* item = new QListWidgetItem(
            QStringLiteral("#%1   (%2, %3, %4)")
                .arg(static_cast<int>(idx + 1))
                .arg(point.x(), 0, 'g', 6)
                .arg(point.y(), 0, 'g', 6)
                .arg(point.z(), 0, 'g', 6),
            candidateList_);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable | Qt::ItemIsSelectable);
        const bool checked = idx < importData_.selectedMask.size() && importData_.selectedMask[idx];
        item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
        item->setForeground(checked ? QColor(235, 130, 130) : QBrush());
        item->setBackground(checked ? QColor(66, 40, 40) : QBrush());
    }
    if (currentRow >= 0 && currentRow < candidateList_->count()) {
        candidateList_->setCurrentRow(currentRow);
    }
    candidateList_->blockSignals(false);
    refreshSummary();
}

void StlAnchorImportDialog::refreshSummary() {
    if (summaryLabel_ == nullptr) {
        return;
    }
    int selectedCount = 0;
    for (bool flag : importData_.selectedMask) {
        if (flag) {
            ++selectedCount;
        }
    }
    summaryLabel_->setText(
        QStringLiteral("Selected %1 / %2 candidates")
            .arg(selectedCount)
            .arg(static_cast<int>(importData_.candidatePoints.size())));
}

void StlAnchorImportDialog::toggleCandidate(int index) {
    if (index < 0 || index >= static_cast<int>(importData_.selectedMask.size())) {
        return;
    }
    importData_.selectedMask[static_cast<std::size_t>(index)] = !importData_.selectedMask[static_cast<std::size_t>(index)];
    refreshCandidateList();
    if (candidateList_ != nullptr && index < candidateList_->count()) {
        candidateList_->setCurrentRow(index);
    }
    if (previewWidget_ != nullptr) {
        previewWidget_->update();
    }
}

QRectF StlAnchorImportDialog::previewSafeRect() const {
    if (previewWidget_ == nullptr) {
        return QRectF();
    }
    return previewWidget_->rect().adjusted(16, 16, -16, -16);
}

QPointF StlAnchorImportDialog::projectPoint(const QVector3D& point,
                                            const QRectF& viewRect,
                                            float scale,
                                            const QVector3D& center) const {
    const QVector3D relative = point - center;
    const double screenX = viewRect.center().x()
                           + static_cast<double>((relative.x() - 0.45f * relative.y()) * scale);
    const double screenY = viewRect.center().y()
                           - static_cast<double>((relative.z() + 0.45f * relative.y()) * scale);
    return QPointF(screenX, screenY);
}

QVector3D StlAnchorImportDialog::applyPreviewRotation(const QVector3D& point, const QVector3D& center) const {
    QVector3D relative = point - center;

    const float yawRad = previewCamera_.yawDeg * static_cast<float>(3.14159265358979323846 / 180.0);
    const float pitchRad = previewCamera_.pitchDeg * static_cast<float>(3.14159265358979323846 / 180.0);

    const float cosYaw = std::cos(yawRad);
    const float sinYaw = std::sin(yawRad);
    const float cosPitch = std::cos(pitchRad);
    const float sinPitch = std::sin(pitchRad);

    const QVector3D yawRotated(
        relative.x() * cosYaw - relative.y() * sinYaw,
        relative.x() * sinYaw + relative.y() * cosYaw,
        relative.z());

    const QVector3D pitchRotated(
        yawRotated.x(),
        yawRotated.y() * cosPitch - yawRotated.z() * sinPitch,
        yawRotated.y() * sinPitch + yawRotated.z() * cosPitch);

    return pitchRotated;
}

void StlAnchorImportDialog::computePreviewBounds(QVector3D& minPoint, QVector3D& maxPoint, bool& hasPoints) const {
    hasPoints = false;
    auto accumulate = [&](const std::vector<QVector3D>& points) {
        for (const QVector3D& point : points) {
            if (!hasPoints) {
                minPoint = point;
                maxPoint = point;
                hasPoints = true;
            } else {
                minPoint.setX(std::min(minPoint.x(), point.x()));
                minPoint.setY(std::min(minPoint.y(), point.y()));
                minPoint.setZ(std::min(minPoint.z(), point.z()));
                maxPoint.setX(std::max(maxPoint.x(), point.x()));
                maxPoint.setY(std::max(maxPoint.y(), point.y()));
                maxPoint.setZ(std::max(maxPoint.z(), point.z()));
            }
        }
    };

    accumulate(importData_.meshVertices);
    accumulate(importData_.candidatePoints);
}

int StlAnchorImportDialog::resolveClickedCandidateIndex(const QPoint& pos) const {
    if (previewWidget_ == nullptr || importData_.candidatePoints.empty()) {
        return -1;
    }

    QVector3D minPoint;
    QVector3D maxPoint;
    bool hasPoints = false;
    computePreviewBounds(minPoint, maxPoint, hasPoints);
    if (!hasPoints) {
        return -1;
    }

    const QRectF safeRect = previewSafeRect();
    const QVector3D center = 0.5f * (minPoint + maxPoint);
    const QVector3D span = maxPoint - minPoint;
    const float extent = std::max({std::abs(span.x()), std::abs(span.y()), std::abs(span.z()), 1.0f});
    const float scale = static_cast<float>(0.78 * std::min(safeRect.width(), safeRect.height()) / extent)
                        * previewCamera_.zoomScale;

    int bestIndex = -1;
    double bestDistance = 1.0e100;
    for (int idx = 0; idx < static_cast<int>(importData_.candidatePoints.size()); ++idx) {
        const QPointF projected = projectPoint(applyPreviewRotation(importData_.candidatePoints[static_cast<std::size_t>(idx)], center),
                                               safeRect,
                                               scale,
                                               QVector3D(0.0f, 0.0f, 0.0f));
        const QPointF delta = projected - QPointF(pos);
        const double distance = std::hypot(delta.x(), delta.y());
        if (distance < bestDistance) {
            bestDistance = distance;
            bestIndex = idx;
        }
    }

    return bestDistance <= 12.0 ? bestIndex : -1;
}
