#include <QCoreApplication>
#include "managers/ElementCreationManager.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QListWidget>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QStringList>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "dialogs/SectionSelectionDialog.h"
#include "model/SectionGeometry.h"

class LengthRangeSlider : public QWidget {
public:
    explicit LengthRangeSlider(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumHeight(gt::ui::dp(30));
        setMouseTracking(true);
    }

    int lowerValue() const noexcept { return lowerValue_; }
    int upperValue() const noexcept { return upperValue_; }
    void setValuesChangedCallback(std::function<void(int, int)> callback) {
        valuesChangedCallback_ = std::move(callback);
    }

    void setValues(int lowerValue, int upperValue) {
        const int normalizedLower = std::clamp(lowerValue, 0, 1000);
        const int normalizedUpper = std::clamp(upperValue, 0, 1000);
        const int newLower = std::min(normalizedLower, normalizedUpper);
        const int newUpper = std::max(normalizedLower, normalizedUpper);
        if (newLower == lowerValue_ && newUpper == upperValue_) {
            return;
        }
        lowerValue_ = newLower;
        upperValue_ = newUpper;
        update();
        if (valuesChangedCallback_) {
            valuesChangedCallback_(lowerValue_, upperValue_);
        }
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);

        const QRectF groove = grooveRect();
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(68, 80, 94));
        const double grooveRadius = gt::ui::dp(3);
        painter.drawRoundedRect(groove, grooveRadius, grooveRadius);

        const double lowerX = valueToX(lowerValue_);
        const double upperX = valueToX(upperValue_);
        QRectF activeRect(QPointF(lowerX, groove.top()), QPointF(upperX, groove.bottom()));
        painter.setBrush(QColor(72, 210, 164));
        painter.drawRoundedRect(activeRect.normalized(), grooveRadius, grooveRadius);

        drawHandle(painter, lowerX, groove.center().y(), activeHandle_ == Handle::Lower);
        drawHandle(painter, upperX, groove.center().y(), activeHandle_ == Handle::Upper);
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event == nullptr || event->button() != Qt::LeftButton) {
            return;
        }
        const double lowerDistance = std::abs(event->position().x() - valueToX(lowerValue_));
        const double upperDistance = std::abs(event->position().x() - valueToX(upperValue_));
        activeHandle_ = lowerDistance <= upperDistance ? Handle::Lower : Handle::Upper;
        updateHandleFromX(event->position().x());
        event->accept();
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (event == nullptr || activeHandle_ == Handle::None) {
            return;
        }
        updateHandleFromX(event->position().x());
        event->accept();
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event != nullptr && event->button() == Qt::LeftButton) {
            activeHandle_ = Handle::None;
            update();
            event->accept();
        }
    }

private:
    enum class Handle {
        None,
        Lower,
        Upper
    };

    QRectF grooveRect() const {
        const double margin = gt::ui::dp(10);
        const double halfHeight = gt::ui::dp(3);
        return QRectF(margin, height() * 0.5 - halfHeight, std::max(1.0, width() - 2.0 * margin), 2.0 * halfHeight);
    }

    double valueToX(int value) const {
        const QRectF groove = grooveRect();
        return groove.left() + groove.width() * static_cast<double>(value) / 1000.0;
    }

    int xToValue(double x) const {
        const QRectF groove = grooveRect();
        const double ratio = groove.width() > 0.0
                                 ? (std::clamp(x, groove.left(), groove.right()) - groove.left()) / groove.width()
                                 : 0.0;
        return std::clamp(static_cast<int>(std::round(ratio * 1000.0)), 0, 1000);
    }

    void updateHandleFromX(double x) {
        if (activeHandle_ == Handle::None) {
            return;
        }
        int newLower = lowerValue_;
        int newUpper = upperValue_;
        if (activeHandle_ == Handle::Lower) {
            newLower = std::min(xToValue(x), upperValue_);
        } else {
            newUpper = std::max(xToValue(x), lowerValue_);
        }
        setValues(newLower, newUpper);
    }

    void drawHandle(QPainter& painter, double x, double y, bool active) const {
        painter.setPen(QPen(active ? QColor(255, 255, 255) : QColor(204, 216, 226), gt::ui::dp(1.2)));
        painter.setBrush(active ? QColor(98, 230, 184) : QColor(36, 47, 59));
        const double radius = gt::ui::dp(7);
        painter.drawEllipse(QPointF(x, y), radius, radius);
    }

    int lowerValue_ = 0;
    int upperValue_ = 1000;
    Handle activeHandle_ = Handle::None;
    std::function<void(int, int)> valuesChangedCallback_;
};

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDefaultLineElasticModulus = 2.06e11;

double safeLineElasticModulus(double value) {
    return std::isfinite(value) && value > 0.0 ? value : kDefaultLineElasticModulus;
}

struct LineElementInputValues {
    double stiffness = 10000.0;
    double initialStrain = 0.0;
    double forceValue = 0.0;
    double rhoOverE = 0.0;
    double elasticModulus = kDefaultLineElasticModulus;
    double area = 10000.0 / kDefaultLineElasticModulus;
    double density = 0.0;
    QString forceUnit;
    QString elasticModulusUnit = QStringLiteral("GPa");
    QString areaUnit = QStringLiteral("mm2");
    QString densityUnit;
};

LineElementInputValues readLineElementInputValues(gt::ui::UnitValueWidget* forceSpin,
                                                  gt::ui::UnitValueWidget* elasticModulusSpin,
                                                  gt::ui::UnitValueWidget* areaSpin,
                                                  QDoubleSpinBox* initialStrainSpin,
                                                  gt::ui::UnitValueWidget* densitySpin) {
    LineElementInputValues values;
    values.elasticModulus = safeLineElasticModulus(elasticModulusSpin != nullptr
                                                       ? elasticModulusSpin->siValue()
                                                       : kDefaultLineElasticModulus);
    values.area = std::max(0.0, areaSpin != nullptr
                                    ? areaSpin->siValue()
                                    : 10000.0 / kDefaultLineElasticModulus);
    values.density = std::max(0.0, densitySpin != nullptr ? densitySpin->siValue() : 0.0);
    values.stiffness = values.elasticModulus * values.area;
    values.initialStrain = initialStrainSpin != nullptr ? initialStrainSpin->value() : 0.0;
    values.forceValue = forceSpin != nullptr ? forceSpin->siValue() : 0.0;
    values.rhoOverE = values.elasticModulus > 0.0 ? values.density / values.elasticModulus : 0.0;
    values.forceUnit = forceSpin != nullptr ? forceSpin->unitId() : QString();
    values.elasticModulusUnit = elasticModulusSpin != nullptr ? elasticModulusSpin->unitId() : QStringLiteral("GPa");
    values.areaUnit = areaSpin != nullptr ? areaSpin->unitId() : QStringLiteral("mm2");
    values.densityUnit = densitySpin != nullptr ? densitySpin->unitId() : QString();
    return values;
}

QString lineElementUnitMetadataKey(int elementId, const QString& fieldName) {
    return QStringLiteral("element/%1/%2").arg(elementId).arg(fieldName);
}

void storeLineElementInputMetadata(gt::model::GuiModel& guiModel,
                                   int elementId,
                                   const LineElementInputValues& values,
                                   bool storeInitialStrain) {
    if (elementId <= 0) {
        return;
    }
    const auto store = [&guiModel, elementId](const QString& fieldName,
                                              const QString& quantity,
                                              double displayValue,
                                              const QString& unit) {
        if (unit.trimmed().isEmpty()) {
            return;
        }
        gt::model::UnitInputRecord record;
        record.quantity = quantity;
        record.value = displayValue;
        record.unit = unit;
        guiModel.setUnitInputRecord(lineElementUnitMetadataKey(elementId, fieldName), record);
    };
    store(QStringLiteral("forceValue"),
          QStringLiteral("Force"),
          gt::units::fromSi(gt::units::Quantity::Force, values.forceValue, values.forceUnit),
          values.forceUnit);
    store(QStringLiteral("elasticModulus"),
          QStringLiteral("ElasticModulus"),
          gt::units::fromSi(gt::units::Quantity::ElasticModulus,
                            values.elasticModulus,
                            values.elasticModulusUnit),
          values.elasticModulusUnit);
    store(QStringLiteral("area"),
          QStringLiteral("Area"),
          gt::units::fromSi(gt::units::Quantity::Area, values.area, values.areaUnit),
          values.areaUnit);
    if (storeInitialStrain) {
        store(QStringLiteral("initialStrain"),
              QStringLiteral("Strain"),
              values.initialStrain,
              QStringLiteral("strain"));
    }
    store(QStringLiteral("density"),
          QStringLiteral("Density"),
          gt::units::fromSi(gt::units::Quantity::Density, values.density, values.densityUnit),
          values.densityUnit);
}

QString targetLabelText(const ElementCreationManager::TargetInfo& targetInfo) {
    if (!targetInfo.isValid()) {
        return QStringLiteral("not selected");
    }
    return QStringLiteral("%1 / %2").arg(targetInfo.ownerLabel, targetInfo.subnodeLabel);
}

}

ElementCreationManager::ElementCreationManager(gt::model::GuiModel& guiModel,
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
                this, &ElementCreationManager::handleSubnodePicked);
        viewport_->installEventFilter(this);
    }
}

bool ElementCreationManager::eventFilter(QObject* watched, QEvent* event) {
    // 视口有焦点时按回车即应用单元，免去回到对话框点按钮。
    if (watched == viewport_ && event->type() == QEvent::KeyPress && isOpen()) {
        auto* keyEvent = static_cast<QKeyEvent*>(event);
        if ((keyEvent->key() == Qt::Key_Return || keyEvent->key() == Qt::Key_Enter)
            && keyEvent->modifiers().testFlag(Qt::ControlModifier) == false
            && (ambiguityDialog_ == nullptr || !ambiguityDialog_->isVisible())
            && applyButton_ != nullptr && applyButton_->isEnabled()) {
            applyButton_->click();
            return true;
        }
    }
    return QObject::eventFilter(watched, event);
}

ElementCreationManager::~ElementCreationManager() {
    close();
}

void ElementCreationManager::open() {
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

void ElementCreationManager::openWithInitialSelection(const QVector<int>& subnodeIds) {
    open();
    if (!isOpen() || subnodeIds.isEmpty()) {
        return;
    }
    clearSelection();
    for (int subnodeId : subnodeIds) {
        const TargetInfo target = resolveTarget(subnodeId);
        if (target.isValid()) {
            commitTargetSelection(target);
        }
    }
    refreshBatchCandidates();
    refreshSimilarCandidates();
    refreshUiState();
    refreshPreview();
}

void ElementCreationManager::setBatchSelectionFromBox(const QVector<int>& subnodeIds) {
    if (!isOpen()) {
        return;
    }
    closeAmbiguityDialog(false);
    selectedTargets_.clear();
    batchCandidates_.clear();
    for (int subnodeId : subnodeIds) {
        const TargetInfo target = resolveTarget(subnodeId);
        if (!target.isValid()) {
            continue;
        }
        bool duplicate = false;
        for (const TargetInfo& existing : selectedTargets_) {
            if (existing.subnodeId == target.subnodeId) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) {
            selectedTargets_.push_back(target);
        }
    }
    if (batchModeCheck_ != nullptr) {
        batchModeCheck_->setChecked(selectedTargets_.size() >= 2);
    }
    syncBatchRangeSliderFromSpin();
    refreshBatchCandidates();
    refreshSimilarCandidates();
    refreshUiState();
    refreshPreview();
    setHint(QStringLiteral("Box selected %1 node(s). Adjust min/max length to preview auto-created two-node elements.")
                .arg(selectedTargets_.size()));
}

void ElementCreationManager::close() {
    closeAmbiguityDialog(false);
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

bool ElementCreationManager::isOpen() const noexcept {
    return dialog_ != nullptr && dialog_->isVisible();
}

void ElementCreationManager::ensureDialog() {
    if (dialog_ != nullptr) {
        return;
    }
    buildDialog();
}

void ElementCreationManager::buildDialog() {
    dialog_ = new QDialog(ownerWidget_);
    dialog_->setWindowTitle(QStringLiteral("Create Element"));
    dialog_->setModal(false);
    dialog_->setWindowModality(Qt::NonModal);
    dialog_->setWindowFlag(Qt::WindowStaysOnTopHint, true);
    dialog_->resize(gt::ui::dps(460, 560));

    auto* rootLayout = new QVBoxLayout(dialog_);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(7));

    auto* titleLabel = new QLabel(QStringLiteral("Create Line Element"), dialog_);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* targetGroup = new QGroupBox(QStringLiteral("Selection"), dialog_);
    auto* targetLayout = new QVBoxLayout(targetGroup);

    sequenceLabel_ = new QLabel(QStringLiteral("No selection"), targetGroup);
    sequenceLabel_->setWordWrap(true);
    sequenceLabel_->setStyleSheet(QStringLiteral("color:#e8edf2;"));
    targetLayout->addWidget(sequenceLabel_);

    summaryLabel_ = new QLabel(targetGroup);
    summaryLabel_->setWordWrap(true);
    summaryLabel_->setStyleSheet(QStringLiteral("color:#96a3af;"));
    targetLayout->addWidget(summaryLabel_);

    auto* targetButtonRow = new QHBoxLayout();
    startPickButton_ = new QPushButton(QStringLiteral("Start Picking"), targetGroup);
    undoButton_ = new QPushButton(QStringLiteral("Undo"), targetGroup);
    clearButton_ = new QPushButton(QStringLiteral("Clear"), targetGroup);
    targetButtonRow->addWidget(startPickButton_);
    targetButtonRow->addWidget(undoButton_);
    targetButtonRow->addWidget(clearButton_);
    targetButtonRow->addStretch(1);
    targetLayout->addLayout(targetButtonRow);
    rootLayout->addWidget(targetGroup);

    auto* topFormLayout = new QFormLayout();
    topFormLayout->setHorizontalSpacing(12);
    topFormLayout->setVerticalSpacing(6);

    typeCombo_ = new QComboBox(dialog_);
    typeCombo_->addItem(QStringLiteral("Type 0: Prescribed Force"), 0);
    typeCombo_->addItem(QCoreApplication::translate("CGCS", "Type 1: 初应变 + EA"), 1);
    typeCombo_->setCurrentIndex(1);
    topFormLayout->addRow(QStringLiteral("Analysis Type"), typeCombo_);

    roleCombo_ = new QComboBox(dialog_);
    roleCombo_->addItem(QStringLiteral("Cable"), QStringLiteral("Cable"));
    roleCombo_->addItem(QStringLiteral("Strut"), QStringLiteral("Strut"));
    topFormLayout->addRow(QStringLiteral("Role"), roleCombo_);
    rootLayout->addLayout(topFormLayout);

    auto* paramGroup = new QGroupBox(QStringLiteral("Parameters"), dialog_);
    auto* paramLayout = new QFormLayout(paramGroup);
    paramLayout->setHorizontalSpacing(12);
    paramLayout->setVerticalSpacing(6);

    forceSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, paramGroup);
    forceSpin_->setRange(-1.0e12, 1.0e12);
    forceSpin_->setDecimals(6);
    forceSpin_->setSiValue(0.0);
    paramLayout->addRow(QStringLiteral("Force"), forceSpin_);

    elasticModulusSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, paramGroup);
    elasticModulusSpin_->setRange(1.0e-12, 1.0e12);
    elasticModulusSpin_->setDecimals(6);
    elasticModulusSpin_->setSiValue(kDefaultLineElasticModulus, QStringLiteral("GPa"));
    paramLayout->addRow(QStringLiteral("E"), elasticModulusSpin_);

    areaSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, paramGroup);
    areaSpin_->setRange(1.0e-18, 1.0e12);
    areaSpin_->setDecimals(6);
    areaSpin_->setSiValue(10000.0 / kDefaultLineElasticModulus, QStringLiteral("mm2"));
    paramLayout->addRow(QStringLiteral("A"), areaSpin_);

    initialStrainSpin_ = new gt::ui::SmartDoubleSpinBox(paramGroup);
    initialStrainSpin_->setRange(-0.999999999, 1.0e6);
    initialStrainSpin_->setDecimals(9);
    initialStrainSpin_->setSingleStep(0.0001);
    initialStrainSpin_->setValue(0.0);
    paramLayout->addRow(QCoreApplication::translate("CGCS", "初应变"), initialStrainSpin_);

    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, paramGroup);
    densitySpin_->setRange(0.0, 1.0e12);
    densitySpin_->setDecimals(6);
    densitySpin_->setSiValue(0.0);
    paramLayout->addRow(QCoreApplication::translate("CGCS", "密度"), densitySpin_);
    auto* sectionRow = new QWidget(paramGroup);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    sectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    sectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    sectionLabel_->setWordWrap(true);
    sectionLayout->addWidget(sectionButton_);
    sectionLayout->addWidget(sectionLabel_, 1);
    paramLayout->addRow(QCoreApplication::translate("CGCS", "截面"), sectionRow);
    rootLayout->addWidget(paramGroup);

    auto* batchGroup = new QGroupBox(QStringLiteral("Auto Create Two-Node Elements"), dialog_);
    auto* batchLayout = new QFormLayout(batchGroup);
    batchLayout->setHorizontalSpacing(12);
    batchLayout->setVerticalSpacing(6);

    batchModeCheck_ = new QCheckBox(QStringLiteral("Preview all pairs within length range"), batchGroup);
    batchLayout->addRow(batchModeCheck_);

    batchMinLengthSpin_ = new gt::ui::SmartDoubleSpinBox(batchGroup);
    batchMinLengthSpin_->setRange(0.0, 1.0e12);
    batchMinLengthSpin_->setDecimals(6);
    batchMinLengthSpin_->setValue(0.0);
    batchLayout->addRow(QStringLiteral("Min Length"), batchMinLengthSpin_);

    batchMaxLengthSpin_ = new gt::ui::SmartDoubleSpinBox(batchGroup);
    batchMaxLengthSpin_->setRange(0.0, 1.0e12);
    batchMaxLengthSpin_->setDecimals(6);
    batchMaxLengthSpin_->setValue(1.0);
    batchLayout->addRow(QStringLiteral("Max Length"), batchMaxLengthSpin_);

    batchLengthRangeSlider_ = new LengthRangeSlider(batchGroup);
    batchLayout->addRow(QStringLiteral("Length Range"), batchLengthRangeSlider_);

    batchSummaryLabel_ = new QLabel(batchGroup);
    batchSummaryLabel_->setWordWrap(true);
    batchSummaryLabel_->setStyleSheet(QStringLiteral("color:#96a3af;"));
    batchLayout->addRow(QStringLiteral("Preview"), batchSummaryLabel_);
    rootLayout->addWidget(batchGroup);

    auto* buttonRow = new QHBoxLayout();
    applyButton_ = new QPushButton(QStringLiteral("Apply Element"), dialog_);
    applySimilarButton_ = new QPushButton(QStringLiteral("Apply Similar"), dialog_);
    auto* closeButton = new QPushButton(QStringLiteral("Close"), dialog_);
    // 回车键始终触发“应用单元”，其余按钮不抢默认键。
    applyButton_->setAutoDefault(true);
    applyButton_->setDefault(true);
    applySimilarButton_->setAutoDefault(false);
    closeButton->setAutoDefault(false);
    startPickButton_->setAutoDefault(false);
    undoButton_->setAutoDefault(false);
    clearButton_->setAutoDefault(false);
    sectionButton_->setAutoDefault(false);
    buttonRow->addWidget(applyButton_);
    buttonRow->addWidget(applySimilarButton_);
    buttonRow->addStretch(1);
    buttonRow->addWidget(closeButton);
    rootLayout->addLayout(buttonRow);

    connect(typeCombo_, &QComboBox::currentIndexChanged, this, [this]() { refreshUiState(); });
    connect(roleCombo_, &QComboBox::currentIndexChanged, this, &ElementCreationManager::handleRoleChanged);
    connect(sectionButton_, &QPushButton::clicked, this, &ElementCreationManager::chooseSection);
    connect(batchModeCheck_, &QCheckBox::checkStateChanged, this, &ElementCreationManager::handleBatchControlsChanged);
    connect(batchMinLengthSpin_, &QDoubleSpinBox::valueChanged, this, [this]() {
        if (!syncingBatchLengthSlider_) {
            syncBatchRangeSliderFromSpin();
        }
        handleBatchControlsChanged();
    });
    connect(batchMaxLengthSpin_, &QDoubleSpinBox::valueChanged, this, [this]() {
        if (!syncingBatchLengthSlider_) {
            syncBatchRangeSliderFromSpin();
        }
        handleBatchControlsChanged();
    });
    batchLengthRangeSlider_->setValuesChangedCallback([this](int lowerValue, int upperValue) {
        if (syncingBatchLengthSlider_ || batchMinLengthSpin_ == nullptr || batchMaxLengthSpin_ == nullptr) {
            return;
        }
        syncingBatchLengthSlider_ = true;
        const double upperBound = batchLengthSliderUpperBound();
        batchMinLengthSpin_->setValue(upperBound * static_cast<double>(lowerValue) / 1000.0);
        batchMaxLengthSpin_->setValue(upperBound * static_cast<double>(upperValue) / 1000.0);
        syncingBatchLengthSlider_ = false;
        handleBatchControlsChanged();
    });
    connect(startPickButton_, &QPushButton::clicked, this, &ElementCreationManager::startPicking);
    connect(undoButton_, &QPushButton::clicked, this, &ElementCreationManager::undoLastSelection);
    connect(clearButton_, &QPushButton::clicked, this, &ElementCreationManager::clearSelection);
    connect(applyButton_, &QPushButton::clicked, this, &ElementCreationManager::applyElement);
    connect(applySimilarButton_, &QPushButton::clicked, this, &ElementCreationManager::applySimilarElements);
    connect(closeButton, &QPushButton::clicked, this, [this]() { close(); });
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

    refreshUiState();
    gt::ui::finalizeDialogWindow(dialog_, ownerWidget_, QSize(460, 560));
}

void ElementCreationManager::resetState() {
    selectedTargets_.clear();
    batchCandidates_.clear();
    similarCandidates_.clear();
    ambiguityCandidates_.clear();
    pendingCandidate_ = TargetInfo{};
    overlapCandidateMap_.clear();
    overlapTolerance_ = 1.0e-6;
    ambiguitySelectedIndex_ = -1;
    isPicking_ = false;
    refreshUiState();
    refreshPreview();
}

void ElementCreationManager::refreshUiState() {
    if (sequenceLabel_ != nullptr) {
        sequenceLabel_->setText(formatSelectionSequence());
    }

    const int analysisType = typeCombo_ != nullptr ? typeCombo_->currentData().toInt() : 1;
    const bool prescribedForce = analysisType == 0;
    if (forceSpin_ != nullptr) {
        forceSpin_->setEnabled(prescribedForce);
    }
    if (initialStrainSpin_ != nullptr) {
        initialStrainSpin_->setEnabled(!prescribedForce);
    }

    const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
    const bool batchMode = batchModeCheck_ != nullptr && batchModeCheck_->isChecked();
    if (summaryLabel_ != nullptr) {
        summaryLabel_->setText(QStringLiteral("%1 | %2 | %3 selected")
                                   .arg(prescribedForce ? QStringLiteral("Type 0") : QStringLiteral("Type 1"),
                                        role,
                                        QString::number(selectedTargets_.size())));
    }

    if (batchMinLengthSpin_ != nullptr) {
        batchMinLengthSpin_->setEnabled(batchMode);
    }
    if (batchMaxLengthSpin_ != nullptr) {
        batchMaxLengthSpin_->setEnabled(batchMode);
    }
    if (batchLengthRangeSlider_ != nullptr) {
        batchLengthRangeSlider_->setEnabled(batchMode);
    }
    if (batchSummaryLabel_ != nullptr) {
        batchSummaryLabel_->setText(batchMode
                                        ? QStringLiteral("%1 candidates").arg(batchCandidates_.size())
                                        : QStringLiteral("Disabled"));
    }
    if (applyButton_ != nullptr) {
        applyButton_->setEnabled(canApplyElement());
        applyButton_->setText(batchMode ? QStringLiteral("Apply Batch Elements")
                                        : QStringLiteral("Apply Element"));
    }
    if (applySimilarButton_ != nullptr) {
        applySimilarButton_->setEnabled(!batchMode && selectedTargets_.size() == 2);
    }
    if (undoButton_ != nullptr) {
        undoButton_->setEnabled(!selectedTargets_.isEmpty());
    }
    if (clearButton_ != nullptr) {
        clearButton_->setEnabled(!selectedTargets_.isEmpty());
    }

    if (isPicking_ && ambiguityDialog_ == nullptr) {
        setHint(pickPrompt());
    }
}

void ElementCreationManager::refreshPreview() {
    if (viewport_ == nullptr) {
        return;
    }

    QVector<SceneViewportWidget::PreviewMarker> markers;
    QVector<SceneViewportWidget::PreviewSegment> segments;

    const bool batchMode = batchModeCheck_ != nullptr && batchModeCheck_->isChecked();
    for (int idx = 0; idx < selectedTargets_.size(); ++idx) {
        const TargetInfo& target = selectedTargets_[idx];
        if (!target.isValid()) {
            continue;
        }
        SceneViewportWidget::PreviewMarker marker;
        marker.subnodeId = target.subnodeId;
        marker.label = QString::number(idx + 1);
        marker.color = QColor(244, 126, 255);
        markers.push_back(marker);
        if (batchMode || idx <= 0) {
            continue;
        }
        SceneViewportWidget::PreviewSegment segment;
        segment.startSubnodeId = selectedTargets_[idx - 1].subnodeId;
        segment.endSubnodeId = target.subnodeId;
        segment.color = QColor(244, 126, 255);
        segments.push_back(segment);
    }

    if (batchMode) {
        for (const BatchCandidate& candidate : batchCandidates_) {
            SceneViewportWidget::PreviewSegment segment;
            segment.startSubnodeId = candidate.subnodeIdA;
            segment.endSubnodeId = candidate.subnodeIdB;
            segment.color = QColor(72, 210, 164);
            segments.push_back(segment);
        }
    }

    if (pendingCandidate_.isValid()) {
        SceneViewportWidget::PreviewMarker marker;
        marker.subnodeId = pendingCandidate_.subnodeId;
        marker.label = QString::number(selectedTargets_.size() + 1);
        marker.color = QColor(255, 226, 118);
        markers.push_back(marker);
        if (!selectedTargets_.isEmpty()) {
            SceneViewportWidget::PreviewSegment segment;
            segment.startSubnodeId = selectedTargets_.back().subnodeId;
            segment.endSubnodeId = pendingCandidate_.subnodeId;
            segment.color = QColor(255, 226, 118);
            segment.style = Qt::DashLine;
            segments.push_back(segment);
        }
    }

    viewport_->setConstraintPreview(markers, segments);
    viewport_->setHighlightedOwnerIds({});

    // 光标预览（同几何模块画线）：悬停节点画方框，上一个已选节点到光标画虚线。
    if (isPicking_ && viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) {
        const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
        const bool strut = role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0;
        QString prompt;
        int anchorSubnodeId = 0;
        if (batchMode) {
            prompt = QCoreApplication::translate("CGCS", "选择节点");
        } else if (selectedTargets_.isEmpty()) {
            prompt = QCoreApplication::translate("CGCS", "指定起点");
        } else if (!strut || selectedTargets_.size() < 2) {
            prompt = strut ? QCoreApplication::translate("CGCS", "指定终点") : QCoreApplication::translate("CGCS", "指定下一点");
            anchorSubnodeId = selectedTargets_.back().subnodeId;
        }
        viewport_->setSubnodePickGuide(prompt, anchorSubnodeId);
    }
}

void ElementCreationManager::refreshBatchCandidates() {
    batchCandidates_.clear();
    const bool batchMode = batchModeCheck_ != nullptr && batchModeCheck_->isChecked();
    if (!batchMode || selectedTargets_.size() < 2) {
        return;
    }

    double minLength = batchMinLengthSpin_ != nullptr ? batchMinLengthSpin_->value() : 0.0;
    double maxLength = batchMaxLengthSpin_ != nullptr ? batchMaxLengthSpin_->value() : 0.0;
    if (maxLength < minLength) {
        std::swap(minLength, maxLength);
    }

    for (int i = 0; i < selectedTargets_.size(); ++i) {
        const TargetInfo& a = selectedTargets_[i];
        if (!a.isValid()) {
            continue;
        }
        for (int j = i + 1; j < selectedTargets_.size(); ++j) {
            const TargetInfo& b = selectedTargets_[j];
            if (!b.isValid() || a.subnodeId == b.subnodeId) {
                continue;
            }
            const double length = static_cast<double>((a.coord - b.coord).length());
            if (length < minLength || length > maxLength) {
                continue;
            }
            if (hasExistingTwoNodeElement(a.subnodeId, b.subnodeId)) {
                continue;
            }
            BatchCandidate candidate;
            candidate.subnodeIdA = a.subnodeId;
            candidate.subnodeIdB = b.subnodeId;
            candidate.length = length;
            batchCandidates_.push_back(candidate);
        }
    }
}

void ElementCreationManager::refreshSimilarCandidates() {
    similarCandidates_ = buildSimilarCandidates(QStringLiteral("Z"), 4, computeOverlapTolerance());
}

QVector<ElementCreationManager::SimilarCandidate> ElementCreationManager::buildSimilarCandidates(const QString& axis,
                                                                                                 int order,
                                                                                                 double tolerance) const {
    QVector<SimilarCandidate> candidates;
    if (selectedTargets_.size() != 2) {
        return candidates;
    }
    const TargetInfo& baseA = selectedTargets_[0];
    const TargetInfo& baseB = selectedTargets_[1];
    if (!baseA.isValid()
        || !baseB.isValid()
        || baseA.subnodeId == baseB.subnodeId) {
        return candidates;
    }

    const int normalizedOrder = std::clamp(order, 2, 360);
    const double normalizedTolerance = std::max(1.0e-12, tolerance);

    for (int step = 1; step < normalizedOrder; ++step) {
        const double angle = 2.0 * kPi * static_cast<double>(step) / static_cast<double>(normalizedOrder);
        const QVector3D targetA = rotatePointAroundGlobalAxis(baseA.coord, axis, angle);
        const QVector3D targetB = rotatePointAroundGlobalAxis(baseB.coord, axis, angle);
        const int subnodeIdA = findNearestInteractiveSubnode(targetA, normalizedTolerance);
        const int subnodeIdB = findNearestInteractiveSubnode(targetB, normalizedTolerance);
        if (subnodeIdA <= 0 || subnodeIdB <= 0 || subnodeIdA == subnodeIdB) {
            continue;
        }
        if ((subnodeIdA == baseA.subnodeId && subnodeIdB == baseB.subnodeId)
            || (subnodeIdA == baseB.subnodeId && subnodeIdB == baseA.subnodeId)) {
            continue;
        }
        bool duplicateCandidate = false;
        for (const SimilarCandidate& candidate : candidates) {
            if ((candidate.subnodeIdA == subnodeIdA && candidate.subnodeIdB == subnodeIdB)
                || (candidate.subnodeIdA == subnodeIdB && candidate.subnodeIdB == subnodeIdA)) {
                duplicateCandidate = true;
                break;
            }
        }
        if (hasExistingTwoNodeElement(subnodeIdA, subnodeIdB) || duplicateCandidate) {
            continue;
        }
        const TargetInfo resolvedA = resolveTarget(subnodeIdA);
        const TargetInfo resolvedB = resolveTarget(subnodeIdB);
        if (!resolvedA.isValid() || !resolvedB.isValid()) {
            continue;
        }

        SimilarCandidate candidate;
        candidate.subnodeIdA = subnodeIdA;
        candidate.subnodeIdB = subnodeIdB;
        candidate.length = static_cast<double>((resolvedA.coord - resolvedB.coord).length());
        candidate.stepIndex = step;
        candidates.push_back(candidate);
    }
    return candidates;
}

void ElementCreationManager::syncBatchRangeSliderFromSpin() {
    if (batchLengthRangeSlider_ == nullptr || batchMinLengthSpin_ == nullptr || batchMaxLengthSpin_ == nullptr) {
        return;
    }
    const double upperBound = batchLengthSliderUpperBound();
    const double minValue = batchMinLengthSpin_->value();
    const double maxValue = batchMaxLengthSpin_->value();
    int lowerSliderValue = upperBound > 0.0
                               ? std::clamp(static_cast<int>(std::round(std::min(minValue, maxValue) / upperBound * 1000.0)), 0, 1000)
                               : 0;
    int upperSliderValue = upperBound > 0.0
                               ? std::clamp(static_cast<int>(std::round(std::max(minValue, maxValue) / upperBound * 1000.0)), 0, 1000)
                               : 0;
    syncingBatchLengthSlider_ = true;
    batchLengthRangeSlider_->setValues(lowerSliderValue, upperSliderValue);
    syncingBatchLengthSlider_ = false;
}

double ElementCreationManager::batchLengthSliderUpperBound() const {
    double maxDistance = 0.0;
    for (int i = 0; i < selectedTargets_.size(); ++i) {
        const TargetInfo& a = selectedTargets_[i];
        if (!a.isValid()) {
            continue;
        }
        for (int j = i + 1; j < selectedTargets_.size(); ++j) {
            const TargetInfo& b = selectedTargets_[j];
            if (!b.isValid()) {
                continue;
            }
            maxDistance = std::max(maxDistance, static_cast<double>((a.coord - b.coord).length()));
        }
    }
    if (batchMaxLengthSpin_ != nullptr) {
        maxDistance = std::max(maxDistance, batchMaxLengthSpin_->value());
    }
    if (batchMinLengthSpin_ != nullptr) {
        maxDistance = std::max(maxDistance, batchMinLengthSpin_->value());
    }
    return std::max(1.0, maxDistance);
}

void ElementCreationManager::clearViewportGuidance() {
    isPicking_ = false;
    if (viewport_ == nullptr) {
        return;
    }
    viewport_->endPickMode();
    viewport_->setConstraintPreview({}, {});
    viewport_->setHighlightedOwnerIds({});
    viewport_->setOperationHint(QString());
}

void ElementCreationManager::closeAmbiguityDialog(bool refreshPreviewValue) {
    pendingCandidate_ = TargetInfo{};
    ambiguityCandidates_.clear();
    ambiguitySelectedIndex_ = -1;
    ambiguityList_ = nullptr;

    QPointer<QDialog> dialogHandle = ambiguityDialog_;
    ambiguityDialog_ = nullptr;
    if (dialogHandle != nullptr) {
        dialogHandle->close();
        dialogHandle->deleteLater();
    }

    if (refreshPreviewValue) {
        refreshPreview();
        refreshUiState();
    }
}

void ElementCreationManager::setHint(const QString& text) {
    if (viewport_ != nullptr) {
        viewport_->setOperationHint(text);
    }
    if (callbacks_.setStatusText) {
        callbacks_.setStatusText(text);
    }
}

void ElementCreationManager::startPicking() {
    closeAmbiguityDialog(false);
    isPicking_ = true;
    rebuildOverlapCandidateCache();
    if (viewport_ != nullptr) {
        viewport_->beginSubnodePick(pickPrompt());
    }
    refreshPreview();
    setHint(pickPrompt());
}

void ElementCreationManager::undoLastSelection() {
    closeAmbiguityDialog(true);
    if (selectedTargets_.isEmpty()) {
        return;
    }
    selectedTargets_.removeLast();
    refreshBatchCandidates();
    refreshSimilarCandidates();
    refreshUiState();
    refreshPreview();
    if (selectedTargets_.isEmpty()) {
        setHint(QStringLiteral("Element selection cleared. Keep picking subnodes in order."));
    } else {
        setHint(QStringLiteral("Removed the last selected subnode. Current count: %1.")
                    .arg(selectedTargets_.size()));
    }
}

void ElementCreationManager::clearSelection() {
    closeAmbiguityDialog(false);
    if (selectedTargets_.isEmpty()) {
        return;
    }
    selectedTargets_.clear();
    batchCandidates_.clear();
    similarCandidates_.clear();
    refreshUiState();
    refreshPreview();
    setHint(QStringLiteral("Element point selection cleared. Keep picking subnodes in order."));
}

void ElementCreationManager::restartFlow() {
    resetState();
    startPicking();
}

void ElementCreationManager::rebuildOverlapCandidateCache() {
    overlapCandidateMap_.clear();
    overlapTolerance_ = computeOverlapTolerance();

    for (const auto& node : guiModel_.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            if (!guiModel_.isInteractiveSubnode(subnode.id)) {
                continue;
            }
            const QString keyValue = makeOverlapPointKey(subnode.localCoord, overlapTolerance_);
            overlapCandidateMap_[keyValue].push_back(subnode.id);
        }
    }
}

QVector<int> ElementCreationManager::lookupOverlapCandidateIds(const QVector3D& point) const {
    if (overlapCandidateMap_.isEmpty()) {
        return {};
    }
    const QString keyValue = makeOverlapPointKey(point, overlapTolerance_);
    QVector<int> candidateIds = overlapCandidateMap_.value(keyValue);
    std::sort(candidateIds.begin(), candidateIds.end());
    candidateIds.erase(std::unique(candidateIds.begin(), candidateIds.end()), candidateIds.end());
    return candidateIds;
}

QString ElementCreationManager::makeOverlapPointKey(const QVector3D& point, double tolerance) const {
    const double safeTol = std::max(tolerance, 1.0e-12);
    const qint64 xValue = qRound64(static_cast<double>(point.x()) / safeTol);
    const qint64 yValue = qRound64(static_cast<double>(point.y()) / safeTol);
    const qint64 zValue = qRound64(static_cast<double>(point.z()) / safeTol);
    return QStringLiteral("%1_%2_%3").arg(xValue).arg(yValue).arg(zValue);
}

double ElementCreationManager::computeOverlapTolerance() const {
    bool hasPoint = false;
    QVector3D minPoint;
    QVector3D maxPoint;
    for (const auto& node : guiModel_.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            if (!hasPoint) {
                minPoint = subnode.localCoord;
                maxPoint = subnode.localCoord;
                hasPoint = true;
                continue;
            }
            minPoint.setX(std::min(minPoint.x(), subnode.localCoord.x()));
            minPoint.setY(std::min(minPoint.y(), subnode.localCoord.y()));
            minPoint.setZ(std::min(minPoint.z(), subnode.localCoord.z()));
            maxPoint.setX(std::max(maxPoint.x(), subnode.localCoord.x()));
            maxPoint.setY(std::max(maxPoint.y(), subnode.localCoord.y()));
            maxPoint.setZ(std::max(maxPoint.z(), subnode.localCoord.z()));
        }
    }

    if (!hasPoint) {
        return 1.0e-6;
    }
    const QVector3D span = maxPoint - minPoint;
    const double spanValue = std::max({static_cast<double>(span.x()),
                                       static_cast<double>(span.y()),
                                       static_cast<double>(span.z()),
                                       1.0});
    return std::max(1.0e-6, 1.0e-6 * spanValue);
}

QVector<ElementCreationManager::TargetInfo> ElementCreationManager::collectOverlappingCandidates(const TargetInfo& baseTarget) const {
    QVector<TargetInfo> candidates;
    if (!baseTarget.isValid()) {
        return candidates;
    }

    const QVector<int> candidateIds = lookupOverlapCandidateIds(baseTarget.coord);
    if (candidateIds.size() <= 1) {
        return candidates;
    }

    candidates.reserve(candidateIds.size());
    for (int subnodeId : candidateIds) {
        const TargetInfo target = resolveTarget(subnodeId);
        if (target.isValid()) {
            candidates.push_back(target);
        }
    }

    std::stable_sort(candidates.begin(), candidates.end(), [&baseTarget](const TargetInfo& a, const TargetInfo& b) {
        if (a.subnodeId == baseTarget.subnodeId) {
            return true;
        }
        if (b.subnodeId == baseTarget.subnodeId) {
            return false;
        }
        const int ownerCompare = QString::compare(a.ownerLabel, b.ownerLabel, Qt::CaseInsensitive);
        if (ownerCompare != 0) {
            return ownerCompare < 0;
        }
        const int subnodeCompare = QString::compare(a.subnodeLabel, b.subnodeLabel, Qt::CaseInsensitive);
        if (subnodeCompare != 0) {
            return subnodeCompare < 0;
        }
        return a.subnodeId < b.subnodeId;
    });
    return candidates;
}

void ElementCreationManager::openAmbiguityDialog(const QVector<TargetInfo>& candidates) {
    closeAmbiguityDialog(false);
    if (candidates.isEmpty()) {
        return;
    }

    ambiguityCandidates_ = candidates;
    ambiguitySelectedIndex_ = 0;

    ambiguityDialog_ = new QDialog(dialog_ != nullptr ? dialog_.data() : ownerWidget_.data());
    ambiguityDialog_->setWindowTitle(QStringLiteral("Subnode Selection"));
    ambiguityDialog_->setModal(false);
    ambiguityDialog_->setWindowModality(Qt::NonModal);
    ambiguityDialog_->setWindowFlag(Qt::WindowStaysOnTopHint, true);
    ambiguityDialog_->resize(gt::ui::dps(340, 260));

    auto* rootLayout = new QVBoxLayout(ambiguityDialog_);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QStringLiteral("Overlapping Subnodes"), ambiguityDialog_);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(12.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    ambiguityList_ = new QListWidget(ambiguityDialog_);
    for (const TargetInfo& target : ambiguityCandidates_) {
        ambiguityList_->addItem(targetLabelText(target));
    }
    ambiguityList_->setCurrentRow(0);
    rootLayout->addWidget(ambiguityList_, 1);

    auto* buttonRow = new QHBoxLayout();
    auto* confirmButton = new QPushButton(QStringLiteral("Confirm"), ambiguityDialog_);
    auto* cancelButton = new QPushButton(QStringLiteral("Cancel"), ambiguityDialog_);
    buttonRow->addWidget(confirmButton);
    buttonRow->addWidget(cancelButton);
    buttonRow->addStretch(1);
    rootLayout->addLayout(buttonRow);

    connect(ambiguityList_, &QListWidget::currentRowChanged, this, &ElementCreationManager::previewAmbiguityCandidate);
    connect(confirmButton, &QPushButton::clicked, this, &ElementCreationManager::confirmAmbiguityCandidate);
    connect(cancelButton, &QPushButton::clicked, this, [this]() { closeAmbiguityDialog(true); });
    connect(ambiguityDialog_, &QDialog::finished, this, [this](int) {
        if (ambiguityDialog_ != nullptr) {
            closeAmbiguityDialog(true);
        }
    });

    gt::ui::finalizeDialogWindow(ambiguityDialog_, ownerWidget_, QSize(340, 260));
    ambiguityDialog_->show();
    ambiguityDialog_->raise();
    ambiguityDialog_->activateWindow();
    previewAmbiguityCandidate(0);
}

void ElementCreationManager::previewAmbiguityCandidate(int index) {
    if (ambiguityCandidates_.isEmpty()) {
        return;
    }
    const int maxIndex = static_cast<int>(ambiguityCandidates_.size()) - 1;
    const int previewIndex = std::clamp(index, 0, maxIndex);
    ambiguitySelectedIndex_ = previewIndex;
    pendingCandidate_ = ambiguityCandidates_[previewIndex];
    refreshPreview();
    if (viewport_ != nullptr && pendingCandidate_.ownerId > 0) {
        viewport_->flashHighlightedOwnerIds({pendingCandidate_.ownerId});
    }
    setHint(QStringLiteral("Previewing %1. Confirm to use this subnode.")
                .arg(targetLabelText(pendingCandidate_)));
}

void ElementCreationManager::confirmAmbiguityCandidate() {
    if (ambiguityCandidates_.isEmpty() || ambiguitySelectedIndex_ < 0
        || ambiguitySelectedIndex_ >= ambiguityCandidates_.size()) {
        return;
    }
    const TargetInfo target = ambiguityCandidates_[ambiguitySelectedIndex_];
    closeAmbiguityDialog(false);
    commitTargetSelection(target);
}

void ElementCreationManager::commitTargetSelection(const TargetInfo& target) {
    if (!target.isValid()) {
        setHint(QStringLiteral("Please click a valid subnode."));
        return;
    }

    if (!selectedTargets_.isEmpty() && selectedTargets_.back().subnodeId == target.subnodeId) {
        setHint(QStringLiteral("Adjacent nodes cannot be duplicated."));
        return;
    }

    const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
    if (role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0
        && selectedTargets_.size() >= 2) {
        setHint(QStringLiteral("A strut can connect at most two points."));
        return;
    }

    selectedTargets_.push_back(target);
    refreshBatchCandidates();
    refreshSimilarCandidates();
    refreshUiState();
    refreshPreview();
    if (viewport_ != nullptr && target.ownerId > 0) {
        viewport_->flashHighlightedOwnerIds({target.ownerId});
    }
    setHint(QStringLiteral("Selected %1. Current subnode count: %2.")
                .arg(targetLabelText(target))
                .arg(selectedTargets_.size()));
}

ElementCreationManager::TargetInfo ElementCreationManager::resolveTarget(int subnodeId) const {
    TargetInfo target;
    const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
    if (subnode == nullptr || !guiModel_.isInteractiveSubnode(subnodeId)) {
        return target;
    }
    target.subnodeId = subnode->id;
    target.ownerId = guiModel_.ownerNodeIdForSubnode(subnodeId);
    target.subnodeLabel = subnode->name;
    target.coord = subnode->localCoord;
    const gt::model::GeneralizedNode* owner = guiModel_.findGeneralizedNode(target.ownerId);
    target.ownerLabel = owner == nullptr ? QStringLiteral("Unknown node") : owner->name;
    return target;
}

bool ElementCreationManager::hasExistingTwoNodeElement(int subnodeIdA, int subnodeIdB) const {
    if (subnodeIdA <= 0 || subnodeIdB <= 0 || subnodeIdA == subnodeIdB) {
        return true;
    }
    for (const gt::model::Element& element : guiModel_.elements()) {
        if (gt::model::isMembraneElement(element) || element.subnodeIds.size() != 2) {
            continue;
        }
        const int firstId = element.subnodeIds[0];
        const int secondId = element.subnodeIds[1];
        if ((firstId == subnodeIdA && secondId == subnodeIdB)
            || (firstId == subnodeIdB && secondId == subnodeIdA)) {
            return true;
        }
    }
    return false;
}

QVector3D ElementCreationManager::rotatePointAroundGlobalAxis(const QVector3D& point,
                                                              const QString& axis,
                                                              double angleRadians) const {
    const double c = std::cos(angleRadians);
    const double s = std::sin(angleRadians);
    const double x = static_cast<double>(point.x());
    const double y = static_cast<double>(point.y());
    const double z = static_cast<double>(point.z());

    if (axis.compare(QStringLiteral("X"), Qt::CaseInsensitive) == 0) {
        return QVector3D(static_cast<float>(x),
                         static_cast<float>(c * y - s * z),
                         static_cast<float>(s * y + c * z));
    }
    if (axis.compare(QStringLiteral("Y"), Qt::CaseInsensitive) == 0) {
        return QVector3D(static_cast<float>(c * x + s * z),
                         static_cast<float>(y),
                         static_cast<float>(-s * x + c * z));
    }
    return QVector3D(static_cast<float>(c * x - s * y),
                     static_cast<float>(s * x + c * y),
                     static_cast<float>(z));
}

int ElementCreationManager::findNearestInteractiveSubnode(const QVector3D& targetPoint, double tolerance) const {
    const double toleranceSquared = std::max(1.0e-24, tolerance * tolerance);
    double bestDistanceSquared = toleranceSquared;
    int bestSubnodeId = 0;
    for (const auto& node : guiModel_.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            if (!guiModel_.isInteractiveSubnode(subnode.id)) {
                continue;
            }
            const QVector3D delta = subnode.localCoord - targetPoint;
            const double distanceSquared = static_cast<double>(QVector3D::dotProduct(delta, delta));
            if (distanceSquared <= bestDistanceSquared) {
                bestDistanceSquared = distanceSquared;
                bestSubnodeId = subnode.id;
            }
        }
    }
    return bestSubnodeId;
}

bool ElementCreationManager::hasSimilarCandidate(int subnodeIdA, int subnodeIdB) const {
    if (subnodeIdA <= 0 || subnodeIdB <= 0 || subnodeIdA == subnodeIdB) {
        return true;
    }
    for (const SimilarCandidate& candidate : similarCandidates_) {
        if ((candidate.subnodeIdA == subnodeIdA && candidate.subnodeIdB == subnodeIdB)
            || (candidate.subnodeIdA == subnodeIdB && candidate.subnodeIdB == subnodeIdA)) {
            return true;
        }
    }
    return false;
}

QString ElementCreationManager::pickPrompt() const {
    return QStringLiteral("Element | Click subnodes in sequence in the 3D view. Cable supports continuous multi-node selection.");
}

bool ElementCreationManager::canApplyElement() const {
    const bool batchMode = batchModeCheck_ != nullptr && batchModeCheck_->isChecked();
    if (batchMode) {
        return !batchCandidates_.isEmpty();
    }
    const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
    if (role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0) {
        return selectedTargets_.size() == 2;
    }
    return selectedTargets_.size() >= 2;
}

QString ElementCreationManager::formatSelectionSequence() const {
    if (selectedTargets_.isEmpty()) {
        return QStringLiteral("No selection");
    }
    const bool batchMode = batchModeCheck_ != nullptr && batchModeCheck_->isChecked();
    if (batchMode) {
        return QStringLiteral("%1 selected for auto creation").arg(selectedTargets_.size());
    }
    return QStringLiteral("%1 selected in order").arg(selectedTargets_.size());
}

void ElementCreationManager::handleSubnodePicked(int subnodeId) {
    if (!isOpen() || !isPicking_) {
        return;
    }

    if (ambiguityDialog_ != nullptr) {
        setHint(QStringLiteral("Please confirm or cancel the overlapping subnode selection first."));
        return;
    }

    const TargetInfo target = resolveTarget(subnodeId);
    if (!target.isValid()) {
        setHint(QStringLiteral("Please click a valid subnode."));
        return;
    }

    const QVector<TargetInfo> candidates = collectOverlappingCandidates(target);
    if (candidates.size() > 1) {
        openAmbiguityDialog(candidates);
        return;
    }

    commitTargetSelection(target);
}

void ElementCreationManager::handleRoleChanged() {
    const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
    if (role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0 && selectedTargets_.size() > 2) {
        selectedTargets_.resize(2);
        setHint(QStringLiteral("Only the first two selected nodes are kept for the strut."));
    }
    if (ambiguityDialog_ != nullptr) {
        previewAmbiguityCandidate(ambiguitySelectedIndex_ < 0 ? 0 : ambiguitySelectedIndex_);
    }
    refreshBatchCandidates();
    refreshSimilarCandidates();
    refreshUiState();
    refreshPreview();
}

void ElementCreationManager::handleBatchControlsChanged() {
    if (!syncingBatchLengthSlider_) {
        syncBatchRangeSliderFromSpin();
    }
    refreshBatchCandidates();
    refreshSimilarCandidates();
    refreshUiState();
    refreshPreview();
}

void ElementCreationManager::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = elasticModulusSpin_ != nullptr
                                 ? safeLineElasticModulus(elasticModulusSpin_->siValue())
                                 : kDefaultLineElasticModulus;
    initial.area = areaSpin_ != nullptr ? std::max(0.0, areaSpin_->siValue()) : 0.0;
    initial.density = densitySpin_ != nullptr ? std::max(0.0, densitySpin_->siValue()) : 0.0;
    SectionSelectionDialog dialog(initial, ownerWidget_);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    sectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    sectionName_ = selected.sectionName.trimmed();
    sectionParameters_ = selected.sectionParameters;
    if (elasticModulusSpin_ != nullptr) {
        elasticModulusSpin_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (areaSpin_ != nullptr) {
        areaSpin_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (densitySpin_ != nullptr) {
        densitySpin_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    if (sectionLabel_ != nullptr) {
        const QString label = gt::sections::sectionShapeLabel(sectionLibraryKind_);
        sectionLabel_->setText(label.isEmpty() ? QCoreApplication::translate("CGCS", "未选择截面") : label);
    }
}

void ElementCreationManager::applyElement() {
    if (ambiguityDialog_ != nullptr) {
        setHint(QStringLiteral("Please confirm or cancel the overlapping subnode selection first."));
        return;
    }

    const bool batchMode = batchModeCheck_ != nullptr && batchModeCheck_->isChecked();
    if (!canApplyElement()) {
        if (batchMode) {
            setHint(QStringLiteral("No candidate element is available in the current length range."));
            return;
        }
        const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
        if (role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0) {
            setHint(QStringLiteral("A strut must connect exactly two nodes."));
        } else {
            setHint(QStringLiteral("Please select at least two nodes."));
        }
        return;
    }

    if (batchMode) {
        const int analysisType = typeCombo_ != nullptr ? typeCombo_->currentData().toInt() : 1;
        const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
        const LineElementInputValues inputValues = readLineElementInputValues(forceSpin_,
                                                                              elasticModulusSpin_,
                                                                              areaSpin_,
                                                                              initialStrainSpin_,
                                                                              densitySpin_);
        int createdCount = 0;
        const int firstElementIndex = static_cast<int>(guiModel_.elements().size()) + 1;
        const gt::model::GuiModel snapshot = guiModel_;
        if (callbacks_.captureUndoSnapshot) {
            if (!callbacks_.captureUndoSnapshot()) {
                return;
            }
        }
        for (const BatchCandidate& candidate : batchCandidates_) {
            const double restLength = analysisType == 1
                                          ? gt::model::restLengthFromInitialStrain(candidate.length,
                                                                                  inputValues.initialStrain)
                                          : 0.0;
            const int newElementId = guiModel_.addElement(
                QStringLiteral("Element %1").arg(firstElementIndex + createdCount),
                candidate.subnodeIdA,
                candidate.subnodeIdB,
                analysisType,
                role,
                inputValues.stiffness,
                restLength,
                inputValues.forceValue,
                inputValues.rhoOverE);
            if (newElementId > 0) {
                guiModel_.updateElementMaterial(newElementId,
                                                inputValues.elasticModulus,
                                                inputValues.area,
                                                inputValues.density);
                guiModel_.setLineElementSection(newElementId,
                                                sectionLibraryKind_,
                                                sectionName_,
                                                sectionParameters_);
                storeLineElementInputMetadata(guiModel_,
                                              newElementId,
                                              inputValues,
                                              analysisType == 1);
                ++createdCount;
            }
        }
        if (createdCount <= 0) {
            guiModel_ = snapshot;
            if (callbacks_.discardUndoSnapshot) {
                callbacks_.discardUndoSnapshot();
            }
            setHint(QStringLiteral("No batch element was created. Existing elements may have been skipped."));
            refreshBatchCandidates();
            refreshUiState();
            refreshPreview();
            return;
        }
        if (callbacks_.refreshModelView) {
            callbacks_.refreshModelView();
        }
        setHint(QStringLiteral("Batch created %1 two-node element(s).").arg(createdCount));
        restartFlow();
        return;
    }

    std::vector<int> subnodeIds;
    subnodeIds.reserve(static_cast<std::size_t>(selectedTargets_.size()));
    for (const TargetInfo& target : selectedTargets_) {
        subnodeIds.push_back(target.subnodeId);
    }

    const int elementIndex = static_cast<int>(guiModel_.elements().size()) + 1;
    const gt::model::GuiModel snapshot = guiModel_;
    if (callbacks_.captureUndoSnapshot) {
        if (!callbacks_.captureUndoSnapshot()) {
            return;
        }
    }
    const LineElementInputValues inputValues = readLineElementInputValues(forceSpin_,
                                                                          elasticModulusSpin_,
                                                                          areaSpin_,
                                                                          initialStrainSpin_,
                                                                          densitySpin_);
    const int analysisType = typeCombo_ != nullptr ? typeCombo_->currentData().toInt() : 1;
    const double currentLength = guiModel_.sequenceLengthPrecise(subnodeIds);
    const double restLength = analysisType == 1
                                  ? gt::model::restLengthFromInitialStrain(currentLength,
                                                                          inputValues.initialStrain)
                                  : 0.0;
    if (analysisType == 1 && restLength <= 0.0) {
        guiModel_ = snapshot;
        if (callbacks_.discardUndoSnapshot) {
            callbacks_.discardUndoSnapshot();
        }
        setHint(QStringLiteral("Initial strain must be greater than -1 and the current element length must be positive."));
        return;
    }
    const int newElementId = guiModel_.addElement(
        QStringLiteral("Element %1").arg(elementIndex),
        subnodeIds,
        analysisType,
        roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable"),
        inputValues.stiffness,
        restLength,
        inputValues.forceValue,
        inputValues.rhoOverE);

    if (newElementId <= 0) {
        guiModel_ = snapshot;
        if (callbacks_.discardUndoSnapshot) {
            callbacks_.discardUndoSnapshot();
        }
        setHint(QStringLiteral("The element could not be created. Multi-node selection is only allowed for cables."));
        return;
    }
    guiModel_.updateElementMaterial(newElementId,
                                    inputValues.elasticModulus,
                                    inputValues.area,
                                    inputValues.density);
    guiModel_.setLineElementSection(newElementId,
                                    sectionLibraryKind_,
                                    sectionName_,
                                    sectionParameters_);
    storeLineElementInputMetadata(guiModel_, newElementId, inputValues, analysisType == 1);

    if (callbacks_.refreshModelView) {
        callbacks_.refreshModelView();
    }
    setHint(QStringLiteral("Element created. You can continue selecting subnodes for the next element."));
    restartFlow();
}

void ElementCreationManager::applySimilarElements() {
    if (ambiguityDialog_ != nullptr) {
        setHint(QStringLiteral("Please confirm or cancel the overlapping subnode selection first."));
        return;
    }
    if (batchModeCheck_ != nullptr && batchModeCheck_->isChecked()) {
        setHint(QStringLiteral("Disable auto creation before applying similar elements."));
        return;
    }
    if (selectedTargets_.size() != 2
        || !selectedTargets_[0].isValid()
        || !selectedTargets_[1].isValid()
        || selectedTargets_[0].subnodeId == selectedTargets_[1].subnodeId) {
        setHint(QStringLiteral("Select exactly two base nodes before applying similar elements."));
        return;
    }

    QDialog dialog(ownerWidget_);
    dialog.setWindowTitle(QStringLiteral("Apply Similar Elements"));
    dialog.setModal(true);

    auto* rootLayout = new QVBoxLayout(&dialog);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(12);
    formLayout->setVerticalSpacing(8);

    auto* axisCombo = new QComboBox(&dialog);
    axisCombo->addItem(QStringLiteral("X"), QStringLiteral("X"));
    axisCombo->addItem(QStringLiteral("Y"), QStringLiteral("Y"));
    axisCombo->addItem(QStringLiteral("Z"), QStringLiteral("Z"));
    axisCombo->setCurrentIndex(2);
    formLayout->addRow(QStringLiteral("Axis"), axisCombo);

    auto* orderSpin = new gt::ui::SmartDoubleSpinBox(&dialog);
    orderSpin->setRange(2.0, 360.0);
    orderSpin->setDecimals(0);
    orderSpin->setSingleStep(1.0);
    orderSpin->setValue(4.0);
    formLayout->addRow(QStringLiteral("Rotational Order"), orderSpin);

    auto* toleranceSpin = new gt::ui::SmartDoubleSpinBox(&dialog);
    toleranceSpin->setRange(1.0e-12, 1.0e9);
    toleranceSpin->setDecimals(9);
    toleranceSpin->setValue(computeOverlapTolerance());
    formLayout->addRow(QStringLiteral("Match Tolerance"), toleranceSpin);

    auto* previewLabel = new QLabel(&dialog);
    previewLabel->setWordWrap(true);
    previewLabel->setStyleSheet(QStringLiteral("color:#96a3af;"));
    formLayout->addRow(QStringLiteral("Preview"), previewLabel);
    rootLayout->addLayout(formLayout);

    auto refreshDialogPreview = [&]() {
        const QVector<SimilarCandidate> candidates = buildSimilarCandidates(
            axisCombo->currentData().toString(),
            std::clamp(static_cast<int>(std::round(orderSpin->value())), 2, 360),
            toleranceSpin->value());
        const bool baseAvailable = !hasExistingTwoNodeElement(selectedTargets_[0].subnodeId,
                                                              selectedTargets_[1].subnodeId);
        previewLabel->setText(QStringLiteral("%1 similar candidates%2")
                                  .arg(candidates.size())
                                  .arg(baseAvailable ? QStringLiteral(" + base element")
                                                     : QStringLiteral("")));
    };
    refreshDialogPreview();

    connect(axisCombo, &QComboBox::currentIndexChanged, &dialog, refreshDialogPreview);
    connect(orderSpin, &QDoubleSpinBox::valueChanged, &dialog, refreshDialogPreview);
    connect(toleranceSpin, &QDoubleSpinBox::valueChanged, &dialog, refreshDialogPreview);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(&dialog, ownerWidget_, QSize(360, 220));
    if (dialog.exec() != QDialog::Accepted) {
        refreshPreview();
        return;
    }

    const QString axis = axisCombo->currentData().toString();
    const int order = std::clamp(static_cast<int>(std::round(orderSpin->value())), 2, 360);
    const double tolerance = toleranceSpin->value();

    QVector<SimilarCandidate> candidates;
    if (!hasExistingTwoNodeElement(selectedTargets_[0].subnodeId, selectedTargets_[1].subnodeId)) {
        SimilarCandidate baseCandidate;
        baseCandidate.subnodeIdA = selectedTargets_[0].subnodeId;
        baseCandidate.subnodeIdB = selectedTargets_[1].subnodeId;
        baseCandidate.length = static_cast<double>((selectedTargets_[0].coord - selectedTargets_[1].coord).length());
        baseCandidate.stepIndex = 0;
        candidates.push_back(baseCandidate);
    }
    const QVector<SimilarCandidate> generatedCandidates = buildSimilarCandidates(axis, order, tolerance);
    for (const SimilarCandidate& candidate : generatedCandidates) {
        candidates.push_back(candidate);
    }

    if (candidates.isEmpty()) {
        setHint(QStringLiteral("No similar element is available. Existing elements may have been skipped."));
        refreshPreview();
        return;
    }

    const int analysisType = typeCombo_ != nullptr ? typeCombo_->currentData().toInt() : 1;
    const QString role = roleCombo_ != nullptr ? roleCombo_->currentData().toString() : QStringLiteral("Cable");
    const LineElementInputValues inputValues = readLineElementInputValues(forceSpin_,
                                                                          elasticModulusSpin_,
                                                                          areaSpin_,
                                                                          initialStrainSpin_,
                                                                          densitySpin_);

    int createdCount = 0;
    const int firstElementIndex = static_cast<int>(guiModel_.elements().size()) + 1;
    const gt::model::GuiModel snapshot = guiModel_;
    if (callbacks_.captureUndoSnapshot) {
        if (!callbacks_.captureUndoSnapshot()) {
            return;
        }
    }
    for (const SimilarCandidate& candidate : candidates) {
        if (hasExistingTwoNodeElement(candidate.subnodeIdA, candidate.subnodeIdB)) {
            continue;
        }
        const double restLength = analysisType == 1
                                      ? gt::model::restLengthFromInitialStrain(candidate.length,
                                                                              inputValues.initialStrain)
                                      : 0.0;
        const int newElementId = guiModel_.addElement(
            QStringLiteral("Element %1").arg(firstElementIndex + createdCount),
            candidate.subnodeIdA,
            candidate.subnodeIdB,
            analysisType,
            role,
            inputValues.stiffness,
            restLength,
            inputValues.forceValue,
            inputValues.rhoOverE);
        if (newElementId > 0) {
            guiModel_.updateElementMaterial(newElementId,
                                            inputValues.elasticModulus,
                                            inputValues.area,
                                            inputValues.density);
            guiModel_.setLineElementSection(newElementId,
                                            sectionLibraryKind_,
                                            sectionName_,
                                            sectionParameters_);
            storeLineElementInputMetadata(guiModel_,
                                          newElementId,
                                          inputValues,
                                          analysisType == 1);
            ++createdCount;
        }
    }
    if (createdCount <= 0) {
        guiModel_ = snapshot;
        if (callbacks_.discardUndoSnapshot) {
            callbacks_.discardUndoSnapshot();
        }
        setHint(QStringLiteral("No similar element was created. Existing elements may have been skipped."));
        refreshUiState();
        refreshPreview();
        return;
    }
    if (callbacks_.refreshModelView) {
        callbacks_.refreshModelView();
    }
    setHint(QStringLiteral("Created %1 rotationally similar element(s).").arg(createdCount));
    restartFlow();
}
