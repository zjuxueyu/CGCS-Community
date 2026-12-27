#include <QCoreApplication>
#include "dialogs/DrivenResponseCurveDialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QFont>
#include <QFormLayout>
#include <QLabel>
#include <QPainter>
#include <QPen>
#include <QPushButton>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

#include "analysis/AnalysisTaskTypes.h"
#include "ui/PlotAxisHelpers.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

namespace {

QString responseTypeText(const QString& value) {
    const QString normalized = gt::analysis::normalizedDrivenResponseType(value);
    if (normalized == QStringLiteral("node_displacement")) {
        return QStringLiteral("Node displacement");
    }
    return QStringLiteral("Element force");
}

QString axisComponentText(const QString& value) {
    const QString normalized = value.trimmed().toLower();
    if (normalized == QStringLiteral("ux")) {
        return QStringLiteral("Ux");
    }
    if (normalized == QStringLiteral("uy")) {
        return QStringLiteral("Uy");
    }
    if (normalized == QStringLiteral("uz")) {
        return QStringLiteral("Uz");
    }
    return QStringLiteral("|U|");
}

QString axisComponentValue(const QString& label) {
    const QString normalized = label.trimmed().toLower();
    if (normalized == QStringLiteral("ux")) {
        return QStringLiteral("ux");
    }
    if (normalized == QStringLiteral("uy")) {
        return QStringLiteral("uy");
    }
    if (normalized == QStringLiteral("uz")) {
        return QStringLiteral("uz");
    }
    return QStringLiteral("umag");
}

QVector3D findSubnodeCoord(const gt::model::GuiModel* model, int subnodeId) {
    if (model == nullptr) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    const gt::model::Subnode* subnode = model->findSubnode(subnodeId);
    return subnode != nullptr ? subnode->localCoord : QVector3D(0.0f, 0.0f, 0.0f);
}

QVector3D solvedSubnodeCoordOrModelCoord(const gt::analysis::FormFindingResult& result,
                                         const gt::model::GuiModel* fallbackModel,
                                         int subnodeId) {
    const auto solvedIt = result.solvedSubnodeCoords.find(subnodeId);
    if (solvedIt != result.solvedSubnodeCoords.end()) {
        return QVector3D(static_cast<float>(solvedIt->second(0)),
                         static_cast<float>(solvedIt->second(1)),
                         static_cast<float>(solvedIt->second(2)));
    }
    return findSubnodeCoord(fallbackModel, subnodeId);
}

bool tryElementForceById(const gt::analysis::FormFindingResult& result, int elementId, double* valueOut) {
    if (valueOut == nullptr || elementId <= 0) {
        return false;
    }
    if (result.tables.modelElementIds.empty()
        || result.tables.modelElementIds.size() != result.elementForces.size()) {
        return false;
    }
    for (std::size_t idx = 0; idx < result.tables.modelElementIds.size(); ++idx) {
        if (result.tables.modelElementIds[idx] == elementId) {
            *valueOut = result.elementForces[idx];
            return true;
        }
    }
    return false;
}

class CurveCanvas : public QWidget {
public:
    explicit CurveCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dps(520, 320));
    }

    void setCurve(const QVector<DrivenResponseCurveDialog::CurvePoint>& points,
                  const QString& xLabel,
                  const QString& yLabel) {
        points_ = points;
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        update();
    }

    const auto& dataPoints() const { return points_; }
    const QString& xLabel() const { return xLabel_; }

protected:
    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);

        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        // 先算数据范围与刻度文字，再按文字实宽定左边距，避免长数字被固定窄矩形裁掉。
        const bool hasData = points_.size() >= 1;
        double xMin = 0.0;
        double xMax = 1.0;
        double yMin = 0.0;
        double yMax = 1.0;
        if (hasData) {
            xMin = xMax = points_.front().x;
            yMin = yMax = points_.front().y;
            for (const auto& point : points_) {
                xMin = std::min(xMin, point.x);
                xMax = std::max(xMax, point.x);
                yMin = std::min(yMin, point.y);
                yMax = std::max(yMax, point.y);
            }
        }

        const double xSpan = std::max(1.0e-12, xMax - xMin);
        double ySpan = yMax - yMin;
        if (!(ySpan > 1.0e-12)) {
            const double pad = std::max(1.0, std::abs(yMax)) * 0.1;
            yMin -= pad;
            yMax += pad;
            ySpan = yMax - yMin;
        }

        const QString yMaxText = QString::number(yMax, 'g', 4);
        const QString yMinText = QString::number(yMin, 'g', 4);
        const QFontMetricsF metrics(font());
        const qreal leftMargin = hasData
                                     ? gt::ui::plotMarginForTicks(metrics,
                                                                  {yMaxText, yMinText},
                                                                  gt::ui::dp(58),
                                                                  gt::ui::dp(12))
                                     : gt::ui::dp(58);
        const QRectF plotRect = rect().adjusted(leftMargin,
                                                gt::ui::dp(22),
                                                -gt::ui::dp(24),
                                                -gt::ui::dp(52));
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(plotRect);

        if (!hasData) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QStringLiteral("No response curve data"));
            return;
        }

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0, Qt::DashLine));
        for (int idx = 1; idx < 5; ++idx) {
            const double t = static_cast<double>(idx) / 5.0;
            const double y = plotRect.bottom() - plotRect.height() * t;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        auto mapPoint = [&](const DrivenResponseCurveDialog::CurvePoint& point) {
            const double x = plotRect.left() + (point.x - xMin) / xSpan * plotRect.width();
            const double y = plotRect.bottom() - (point.y - yMin) / ySpan * plotRect.height();
            return QPointF(x, y);
        };

        // 多点时程（动力分析等）用细线、不画散点；少量步（驱动/静力分级）才点+稍粗线。
        const bool fewPoints = points_.size() <= 60;
        painter.setPen(QPen(QColor(86, 148, 235), fewPoints ? 2.2 : 1.2,
                            Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        for (int idx = 1; idx < points_.size(); ++idx) {
            painter.drawLine(mapPoint(points_[idx - 1]), mapPoint(points_[idx]));
        }

        if (fewPoints) {
            painter.setBrush(QColor(86, 148, 235));
            painter.setPen(Qt::NoPen);
            for (const auto& point : points_) {
                painter.drawEllipse(mapPoint(point), 4.5, 4.5);
            }
        }

        painter.setPen(QColor(154, 166, 178));
        painter.drawText(QRectF(plotRect.left(), plotRect.bottom() + 12, plotRect.width(), 22),
                         Qt::AlignCenter,
                         xLabel_);

        painter.save();
        painter.translate(18, plotRect.center().y());
        painter.rotate(-90.0);
        painter.drawText(QRectF(-plotRect.height() / 2.0, -26, plotRect.height(), 22),
                         Qt::AlignCenter,
                         yLabel_);
        painter.restore();

        painter.drawText(QRectF(plotRect.left() - 10, plotRect.bottom() + 4, 80, 16),
                         Qt::AlignLeft | Qt::AlignTop,
                         QString::number(xMin, 'g', 4));
        painter.drawText(QRectF(plotRect.right() - 70, plotRect.bottom() + 4, 80, 16),
                         Qt::AlignRight | Qt::AlignTop,
                         QString::number(xMax, 'g', 4));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         yMaxText);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip,
                         yMinText);
    }

private:
    QVector<DrivenResponseCurveDialog::CurvePoint> points_;
    QString xLabel_;
    QString yLabel_;
};

} // namespace

class DrivenResponseCurveDialog::CurveWidget : public CurveCanvas {
public:
    using CurveCanvas::CurveCanvas;
};

DrivenResponseCurveDialog::DrivenResponseCurveDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QStringLiteral("Driven Response Curve"));
    setModal(true);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(16, 16, 16, 16);
    rootLayout->setSpacing(10);

    auto* titleLabel = new QLabel(QStringLiteral("Driven Response Curve"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    summaryLabel_ = new QLabel(this);
    summaryLabel_->setWordWrap(true);
    summaryLabel_->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    rootLayout->addWidget(summaryLabel_);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(12);
    formLayout->setVerticalSpacing(8);

    responseTypeCombo_ = new QComboBox(this);
    responseTypeCombo_->addItem(QStringLiteral("Node displacement"), QStringLiteral("node_displacement"));
    responseTypeCombo_->addItem(QStringLiteral("Element force"), QStringLiteral("element_force"));
    formLayout->addRow(QStringLiteral("Response type"), responseTypeCombo_);

    targetCombo_ = new QComboBox(this);
    formLayout->addRow(QStringLiteral("Target"), targetCombo_);

    componentCombo_ = new QComboBox(this);
    formLayout->addRow(QStringLiteral("Component"), componentCombo_);

    rootLayout->addLayout(formLayout);

    curveWidget_ = new CurveWidget(this);
    rootLayout->addWidget(curveWidget_, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Close, this);
    auto* pin = buttonBox->addButton(gt::ui::isEnglish() ? QStringLiteral("Show in animation") : QStringLiteral("同步到动画"),
                                     QDialogButtonBox::AcceptRole);
    pin->setObjectName("pinPlaybackCurve");
    pin->setAutoDefault(false);
    auto* forceCurve = buttonBox->addButton(
        gt::ui::isEnglish() ? QStringLiteral("Force–displacement curve…") : QStringLiteral("荷载–位移曲线…"),
        QDialogButtonBox::ActionRole);
    forceCurve->setObjectName(QStringLiteral("openForceDisplacement"));
    forceCurve->setAutoDefault(false);
    connect(forceCurve, &QPushButton::clicked, this, &DrivenResponseCurveDialog::forceDisplacementRequested);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    rootLayout->addWidget(buttonBox);

    connect(responseTypeCombo_,
            &QComboBox::currentIndexChanged,
            this,
            [this](int) {
                rebuildTargetCombo();
                rebuildComponentCombo();
                refreshCurve();
            });
    connect(targetCombo_, &QComboBox::currentIndexChanged, this, [this](int) { refreshCurve(); });
    connect(componentCombo_, &QComboBox::currentIndexChanged, this, [this](int) { refreshCurve(); });

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(720, 560));
}

void DrivenResponseCurveDialog::setTaskName(const QString& taskName) {
    taskName_ = taskName;
    rebuildUi();
}

void DrivenResponseCurveDialog::setDrivenResult(const gt::analysis::DrivenSimulationResult& result) {
    responseKind_ = ResponseKind::Driven;
    result_ = &result;
    staticResult_ = nullptr;
    nodeTargets_.clear();
    elementTargets_.clear();

    const gt::model::GuiModel* sourceModel = nullptr;
    if (!result.baseModel.generalizedNodes().empty()) {
        sourceModel = &result.baseModel;
    } else if (!result.steps.empty()) {
        sourceModel = &result.steps.front().previewModel;
    }

    if (sourceModel != nullptr) {
        for (const auto& node : sourceModel->generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                if (!subnode.active) {
                    continue;
                }
                TargetOption option;
                option.id = subnode.id;
                option.label = subnode.name.isEmpty()
                                   ? QStringLiteral("Subnode %1").arg(subnode.id)
                                   : QStringLiteral("Subnode %1 | %2").arg(subnode.id).arg(subnode.name);
                nodeTargets_.push_back(option);
            }
        }
        for (const auto& element : sourceModel->elements()) {
            if (element.analysisType != 0 && element.analysisType != 1) {
                continue;
            }
            TargetOption option;
            option.id = element.id;
            const QString roleText = element.role.isEmpty() ? QStringLiteral("member") : element.role;
            option.label = QStringLiteral("Element %1 | %2").arg(element.id).arg(roleText);
            elementTargets_.push_back(option);
        }
    }

    rebuildUi();
}

void DrivenResponseCurveDialog::setStaticResult(const gt::analysis::AnalysisTask::StaticResult& result) {
    responseKind_ = ResponseKind::Static;
    staticResult_ = &result;
    result_ = nullptr;
    nodeTargets_.clear();
    elementTargets_.clear();

    const gt::model::GuiModel* sourceModel = nullptr;
    if (!result.referenceModel.generalizedNodes().empty()) {
        sourceModel = &result.referenceModel;
    } else if (!result.steps.empty()) {
        sourceModel = &result.steps.front().previewModel;
    }

    if (sourceModel != nullptr) {
        for (const auto& node : sourceModel->generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                if (!subnode.active) {
                    continue;
                }
                TargetOption option;
                option.id = subnode.id;
                option.label = subnode.name.isEmpty()
                                   ? QStringLiteral("Subnode %1").arg(subnode.id)
                                   : QStringLiteral("Subnode %1 | %2").arg(subnode.id).arg(subnode.name);
                nodeTargets_.push_back(option);
            }
        }
        for (const auto& element : sourceModel->elements()) {
            if (element.analysisType != 0 && element.analysisType != 1) {
                continue;
            }
            TargetOption option;
            option.id = element.id;
            const QString roleText = element.role.isEmpty() ? QStringLiteral("member") : element.role;
            option.label = QStringLiteral("Element %1 | %2").arg(element.id).arg(roleText);
            elementTargets_.push_back(option);
        }
    }

    rebuildUi();
}

void DrivenResponseCurveDialog::setBaseModel(const gt::model::GuiModel* model) {
    baseModel_ = model;
    refreshCurve();
}

void DrivenResponseCurveDialog::setConfig(const gt::analysis::DrivenResponseCurveConfig& config) {
    config_ = config;
    rebuildUi();
}

gt::analysis::DrivenResponseCurveConfig DrivenResponseCurveDialog::config() const {
    gt::analysis::DrivenResponseCurveConfig value = config_;
    if (responseTypeCombo_ != nullptr) {
        value.responseType = responseTypeCombo_->currentData().toString();
    }
    if (targetCombo_ != nullptr) {
        value.targetId = targetCombo_->currentData().toInt();
    }
    if (componentCombo_ != nullptr) {
        value.component = normalizeComponentFromLabel(componentCombo_->currentData().toString());
    }
    value.responseType = gt::analysis::normalizedDrivenResponseType(value.responseType);
    value.component = gt::analysis::normalizedDrivenResponseComponent(value.component, value.responseType);
    return value;
}

void DrivenResponseCurveDialog::rebuildUi() {
    if (responseTypeCombo_ == nullptr || (result_ == nullptr && staticResult_ == nullptr)) {
        return;
    }

    const QString typeValue = gt::analysis::normalizedDrivenResponseType(config_.responseType);
    const bool hasNodeTargets = !nodeTargets_.isEmpty();
    const bool hasElementTargets = !elementTargets_.isEmpty();
    QString resolvedType = typeValue;
    if (resolvedType == QStringLiteral("node_displacement") && !hasNodeTargets) {
        resolvedType = QStringLiteral("element_force");
    }
    if (resolvedType == QStringLiteral("element_force") && !hasElementTargets) {
        resolvedType = QStringLiteral("node_displacement");
    }

    const int responseTypeIndex = responseTypeCombo_->findData(resolvedType);
    responseTypeCombo_->blockSignals(true);
    responseTypeCombo_->setCurrentIndex(responseTypeIndex >= 0 ? responseTypeIndex : 0);
    responseTypeCombo_->blockSignals(false);

    if (responseKind_ == ResponseKind::Driven && result_ != nullptr) {
        const int targetCount = !result_->targetElementIds.empty()
                                    ? static_cast<int>(result_->targetElementIds.size())
                                    : (result_->targetElementId > 0 ? 1 : 0);
        const bool support = result_->driverMode == QStringLiteral("support");
        if (support) {
            summaryLabel_->setText((gt::ui::isEnglish()
                ? QStringLiteral("%1\nSupport displacement | completed steps %2/%3")
                : QStringLiteral("%1\n支座位移加载 | 完成步数 %2/%3"))
                .arg(taskName_).arg(result_->completedStepCount).arg(result_->stepCount));
        } else {
            summaryLabel_->setText(
                QStringLiteral("%1\nDriven %2 | completed steps %3/%4")
                .arg(taskName_.isEmpty() ? QStringLiteral("Driven simulation task") : taskName_)
                .arg(targetCount <= 1
                         ? QStringLiteral("element %1").arg(result_->targetElementId)
                         : QStringLiteral("%1 elements").arg(targetCount))
                .arg(result_->completedStepCount)
                .arg(result_->stepCount));
        }
        setWindowTitle(QStringLiteral("Driven Response Curve"));
    } else if (responseKind_ == ResponseKind::Static && staticResult_ != nullptr) {
        summaryLabel_->setText(
            QStringLiteral("%1\nCompleted steps %2/%3")
                .arg(taskName_.isEmpty() ? QStringLiteral("Static analysis task") : taskName_)
                .arg(staticResult_->completedStepCount)
                .arg(staticResult_->stepCount));
        setWindowTitle(QStringLiteral("Static Response Curve"));
    }

    rebuildTargetCombo();
    rebuildComponentCombo();
    refreshCurve();
}

void DrivenResponseCurveDialog::rebuildTargetCombo() {
    if (targetCombo_ == nullptr || responseTypeCombo_ == nullptr) {
        return;
    }

    const QString responseType = gt::analysis::normalizedDrivenResponseType(responseTypeCombo_->currentData().toString());
    const QVector<TargetOption>& options =
        responseType == QStringLiteral("node_displacement") ? nodeTargets_ : elementTargets_;

    targetCombo_->blockSignals(true);
    targetCombo_->clear();
    int selectedIndex = -1;
    for (int idx = 0; idx < options.size(); ++idx) {
        targetCombo_->addItem(options[idx].label, options[idx].id);
        if (options[idx].id == config_.targetId) {
            selectedIndex = idx;
        }
    }
    if (selectedIndex >= 0) {
        targetCombo_->setCurrentIndex(selectedIndex);
    } else if (!options.isEmpty()) {
        targetCombo_->setCurrentIndex(0);
    }
    targetCombo_->blockSignals(false);
}

void DrivenResponseCurveDialog::rebuildComponentCombo() {
    if (componentCombo_ == nullptr || responseTypeCombo_ == nullptr) {
        return;
    }

    componentCombo_->blockSignals(true);
    componentCombo_->clear();

    const QString responseType = gt::analysis::normalizedDrivenResponseType(responseTypeCombo_->currentData().toString());
    if (responseType == QStringLiteral("node_displacement")) {
        const QStringList values = {
            QStringLiteral("ux"),
            QStringLiteral("uy"),
            QStringLiteral("uz"),
            QStringLiteral("umag")
        };
        const QString currentValue =
            gt::analysis::normalizedDrivenResponseComponent(config_.component, responseType);
        int selectedIndex = -1;
        for (int idx = 0; idx < values.size(); ++idx) {
            componentCombo_->addItem(axisComponentText(values[idx]), values[idx]);
            if (values[idx] == currentValue) {
                selectedIndex = idx;
            }
        }
        componentCombo_->setCurrentIndex(selectedIndex >= 0 ? selectedIndex : 3);
    } else {
        componentCombo_->addItem(QStringLiteral("Force"), QStringLiteral("force"));
        componentCombo_->setCurrentIndex(0);
    }
    componentCombo_->blockSignals(false);
}

void DrivenResponseCurveDialog::refreshCurve() {
    if (curveWidget_ == nullptr || (result_ == nullptr && staticResult_ == nullptr)) {
        return;
    }

    config_ = config();
    QVector<CurvePoint> points;
    QString xLabel = QStringLiteral("Response");
    QString yLabel = QStringLiteral("Response");
    if (responseKind_ == ResponseKind::Driven && result_ != nullptr) {
        const bool timed = !result_->steps.empty() && result_->steps.front().time >= 0.;
        xLabel = timed ? (gt::ui::isEnglish() ? QStringLiteral("Time (s)") : QStringLiteral("时间 (s)"))
                       : QCoreApplication::translate("CGCS", "驱动步骤");
        const int stepCount = static_cast<int>(result_->steps.size());
        points.reserve(stepCount);
        for (int stepIndex = 0; stepIndex < stepCount; ++stepIndex) {
            CurvePoint point;
            const auto& step = result_->steps[static_cast<std::size_t>(stepIndex)];
            point.x = timed ? step.time : static_cast<double>(step.index > 0 ? step.index : stepIndex + 1);
            if (config_.responseType == QStringLiteral("node_displacement")) {
                point.y = resolveNodeDisplacementY(config_.targetId, stepIndex, config_.component);
            } else {
                point.y = resolveElementForceY(config_.targetId, stepIndex);
            }
            points.push_back(point);
        }
    } else if (responseKind_ == ResponseKind::Static && staticResult_ != nullptr) {
        xLabel = staticResult_->responseXAxisLabel.isEmpty()
                     ? QStringLiteral("Load factor")
                     : staticResult_->responseXAxisLabel;
        const int stepCount = static_cast<int>(staticResult_->steps.size());
        points.reserve(stepCount);
        for (int stepIndex = 0; stepIndex < stepCount; ++stepIndex) {
            CurvePoint point;
            point.x = stepIndex < static_cast<int>(staticResult_->responseXAxisValues.size())
                          ? staticResult_->responseXAxisValues[static_cast<std::size_t>(stepIndex)]
                          : staticResult_->steps[static_cast<std::size_t>(stepIndex)].loadFactor;
            if (config_.responseType == QStringLiteral("node_displacement")) {
                point.y = resolveNodeDisplacementY(config_.targetId, stepIndex, config_.component);
            } else {
                point.y = resolveElementForceY(config_.targetId, stepIndex);
            }
            points.push_back(point);
        }
    }

    if (config_.responseType == QStringLiteral("node_displacement")) {
        yLabel = QStringLiteral("Subnode %1 displacement (%2)")
                     .arg(config_.targetId)
                     .arg(axisComponentText(config_.component));
    } else {
        yLabel = QStringLiteral("Element %1 force").arg(config_.targetId);
    }
    curveWidget_->setCurve(points, xLabel, yLabel);
    findChild<QPushButton*>("pinPlaybackCurve")->setEnabled(!points.empty() && config_.targetId>0);
}

double DrivenResponseCurveDialog::resolveElementForceY(int elementId, int stepIndex) const {
    if (responseKind_ == ResponseKind::Driven) {
        if (result_ == nullptr
            || stepIndex < 0
            || stepIndex >= static_cast<int>(result_->steps.size())) {
            return 0.0;
        }

        const auto& step = result_->steps[static_cast<std::size_t>(stepIndex)];
        double mappedValue = 0.0;
        if (tryElementForceById(step.formFindingResult, elementId, &mappedValue)) {
            return mappedValue;
        }
        const auto& elements = step.previewModel.elements();
        const std::size_t forceCount = std::min(elements.size(), step.formFindingResult.elementForces.size());
        for (std::size_t idx = 0; idx < forceCount; ++idx) {
            if (elements[idx].id == elementId) {
                return step.formFindingResult.elementForces[idx];
            }
        }
        return 0.0;
    }

    if (staticResult_ == nullptr
        || stepIndex < 0
        || stepIndex >= static_cast<int>(staticResult_->steps.size())) {
        return 0.0;
    }

    const auto& step = staticResult_->steps[static_cast<std::size_t>(stepIndex)];
    double mappedValue = 0.0;
    if (tryElementForceById(step.formFindingResult, elementId, &mappedValue)) {
        return mappedValue;
    }
    const auto& elements = step.previewModel.elements();
    const std::size_t forceCount = std::min(elements.size(), step.formFindingResult.elementForces.size());
    for (std::size_t idx = 0; idx < forceCount; ++idx) {
        if (elements[idx].id == elementId) {
            return step.formFindingResult.elementForces[idx];
        }
    }
    return 0.0;
}

double DrivenResponseCurveDialog::resolveNodeDisplacementY(int subnodeId,
                                                           int stepIndex,
                                                           const QString& component) const {
    if (responseKind_ == ResponseKind::Driven) {
        if (result_ == nullptr
            || stepIndex < 0
            || stepIndex >= static_cast<int>(result_->steps.size())) {
            return 0.0;
        }

        const QVector3D baseCoord = findSubnodeCoord(baseModel_ != nullptr ? baseModel_ : &result_->baseModel, subnodeId);
        const auto& step = result_->steps[static_cast<std::size_t>(stepIndex)];
        const QVector3D currentCoord =
            solvedSubnodeCoordOrModelCoord(step.formFindingResult, &step.previewModel, subnodeId);
        const QVector3D delta = currentCoord - baseCoord;
        const QString normalized = gt::analysis::normalizedDrivenResponseComponent(component, QStringLiteral("node_displacement"));
        if (normalized == QStringLiteral("ux")) {
            return delta.x();
        }
        if (normalized == QStringLiteral("uy")) {
            return delta.y();
        }
        if (normalized == QStringLiteral("uz")) {
            return delta.z();
        }
        return static_cast<double>(delta.length());
    }

    if (staticResult_ == nullptr
        || stepIndex < 0
        || stepIndex >= static_cast<int>(staticResult_->steps.size())) {
        return 0.0;
    }

    const QVector3D baseCoord =
        findSubnodeCoord(baseModel_ != nullptr ? baseModel_ : &staticResult_->referenceModel, subnodeId);
    const auto& step = staticResult_->steps[static_cast<std::size_t>(stepIndex)];
    const QVector3D currentCoord =
        solvedSubnodeCoordOrModelCoord(step.formFindingResult, &step.previewModel, subnodeId);
    const QVector3D delta = currentCoord - baseCoord;
    const QString normalized = gt::analysis::normalizedDrivenResponseComponent(component, QStringLiteral("node_displacement"));
    if (normalized == QStringLiteral("ux")) {
        return delta.x();
    }
    if (normalized == QStringLiteral("uy")) {
        return delta.y();
    }
    if (normalized == QStringLiteral("uz")) {
        return delta.z();
    }
    return static_cast<double>(delta.length());
}

QString DrivenResponseCurveDialog::responseTypeLabel(const QString& value) {
    return responseTypeText(value);
}

QString DrivenResponseCurveDialog::responseComponentLabel(const QString& value) {
    return axisComponentText(value);
}

QString DrivenResponseCurveDialog::normalizeComponentFromLabel(const QString& value) {
    return axisComponentValue(value);
}

gt::ui::PlaybackCurve DrivenResponseCurveDialog::playbackCurve() const {
    gt::ui::PlaybackCurve curve;
    curve.xLabel = curveWidget_->xLabel();
    const bool displacement = config_.responseType=="node_displacement";
    curve.title = (displacement ? (gt::ui::isEnglish()?QString("Node %1"):QString("节点 %1"))
                                 : (gt::ui::isEnglish()?QString("Element %1"):QString("单元 %1"))).arg(config_.targetId);
    curve.yLabel = displacement ? axisComponentText(config_.component)+" (m)"
                                : (gt::ui::isEnglish()?QString("Force (N)"):QString("轴力 (N)"));
    const auto& data = curveWidget_->dataPoints();
    curve.points.reserve(data.size());
    for (int i=0; i<data.size(); ++i) {
        const bool available = result_ ? (result_->steps[i].success || result_->steps[i].exitFlag>0)
                                       : staticResult_ && (staticResult_->steps[i].success || staticResult_->steps[i].exitFlag>0);
        curve.points << (available ? QPointF(data.at(i).x,data.at(i).y) : gt::ui::PlaybackCurve::missing());
    }
    return curve;
}
