#include <QCoreApplication>
#include "dialogs/MembraneCuttingPatternDialog.h"
#include "dialogs/MembranePatternPreviewLayout.h"
#include "dialogs/MembraneCutBackDialog.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QCryptographicHash>
#include <QDataStream>
#include <QScrollArea>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QFileDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonObject>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPointer>
#include <QProgressDialog>
#include <QPushButton>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStringList>
#include <QTableWidget>
#include <QTabWidget>
#include <QTableWidgetItem>
#include <QThread>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <QHBoxLayout>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <unordered_map>
#include <unordered_set>

#include "export/MembraneCuttingDxfExporter.h"
#include "model/GuiModel.h"
#include "util/ExceptionText.h"

namespace {

QString cutBackBlocker(const gt::model::MembraneCuttingPatternResult& result) {
    if (result.panels.empty()) return QStringLiteral("请先划分并展平。");
    for (const auto& p : result.panels) {
        if (p.flippedTriangleCount || p.boundarySelfIntersectionCount ||
            p.qualityStatus == QStringLiteral("GEOMETRY_LIMITED"))
            return QStringLiteral("%1 几何不合格，请检查翻转、自交或退化后重新划分。").arg(p.name);
        if (p.invalidStressTargetCount)
            return QStringLiteral("%1 有 %2 个受压或无效目标，请先核实膜力。").arg(p.name).arg(p.invalidStressTargetCount);
    }
    return {};
}

QString seamSummary(const gt::model::MembraneCuttingPatternResult& r) {
    if (!r.seamMatchedEdges) return QStringLiteral("无配对缝边，缝长差未评估");
    return QStringLiteral("%1 对共缝边段，缝长相对差 RMS %2%，最大 %3%")
        .arg(r.seamMatchedEdges).arg(100.*r.seamLengthMismatchRms, 0, 'g', 5)
        .arg(100.*r.seamLengthMismatchMax, 0, 'g', 5);
}

struct DrawingExportChoice {
    gt::exporting::MembraneCuttingDrawingOptions options;
    bool perPanelFiles = true;
};

DrawingExportChoice drawingExportChoiceFromJson(const QJsonObject& json) {
    DrawingExportChoice choice;
    gt::exporting::MembraneCuttingDrawingOptions& options = choice.options;
    options.projectName = json.value(QStringLiteral("projectName")).toString();
    options.drawingTitle = json.value(QStringLiteral("drawingTitle")).toString();
    options.drawingNumber = json.value(QStringLiteral("drawingNumber")).toString(QStringLiteral("MC-01"));
    options.materialName = json.value(QStringLiteral("materialName")).toString();
    options.designer = json.value(QStringLiteral("designer")).toString();
    options.boundaryAllowance = json.value(QStringLiteral("boundaryAllowance")).toDouble(options.boundaryAllowance);
    options.matchMarkSpacing = json.value(QStringLiteral("matchMarkSpacing")).toDouble(options.matchMarkSpacing);
    options.fabricWidth = json.value(QStringLiteral("fabricWidth")).toDouble(options.fabricWidth);
    options.alignWarpHorizontal = json.value(QStringLiteral("alignWarpHorizontal")).toBool(options.alignWarpHorizontal);
    options.includeFrame = json.value(QStringLiteral("includeFrame")).toBool(options.includeFrame);
    options.includeKeyPlan = json.value(QStringLiteral("includeKeyPlan")).toBool(options.includeKeyPlan);
    options.includeCoordinateTable =
        json.value(QStringLiteral("includeCoordinateTable")).toBool(options.includeCoordinateTable);
    options.includeReferenceMesh = json.value(QStringLiteral("includeReferenceMesh")).toBool(options.includeReferenceMesh);
    choice.perPanelFiles = json.value(QStringLiteral("perPanelFiles")).toBool(choice.perPanelFiles);
    return choice;
}

QJsonObject drawingExportChoiceToJson(const DrawingExportChoice& choice) {
    const gt::exporting::MembraneCuttingDrawingOptions& options = choice.options;
    QJsonObject json;
    json.insert(QStringLiteral("projectName"), options.projectName);
    json.insert(QStringLiteral("drawingTitle"), options.drawingTitle);
    json.insert(QStringLiteral("drawingNumber"), options.drawingNumber);
    json.insert(QStringLiteral("materialName"), options.materialName);
    json.insert(QStringLiteral("designer"), options.designer);
    json.insert(QStringLiteral("boundaryAllowance"), options.boundaryAllowance);
    json.insert(QStringLiteral("matchMarkSpacing"), options.matchMarkSpacing);
    json.insert(QStringLiteral("fabricWidth"), options.fabricWidth);
    json.insert(QStringLiteral("alignWarpHorizontal"), options.alignWarpHorizontal);
    json.insert(QStringLiteral("includeFrame"), options.includeFrame);
    json.insert(QStringLiteral("includeKeyPlan"), options.includeKeyPlan);
    json.insert(QStringLiteral("includeCoordinateTable"), options.includeCoordinateTable);
    json.insert(QStringLiteral("includeReferenceMesh"), options.includeReferenceMesh);
    json.insert(QStringLiteral("perPanelFiles"), choice.perPanelFiles);
    return json;
}

// 施工图导出选项对话框。缝边外放取裁剪参数里的"缝边/搭接宽度"作初值。
bool promptDrawingExportChoice(QWidget* parent, DrawingExportChoice* choice) {
    QDialog dialog(parent);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "导出膜裁剪施工图（DXF）"));
    auto* layout = new QVBoxLayout(&dialog);

    auto* titleGroup = new QGroupBox(QCoreApplication::translate("CGCS", "图签"), &dialog);
    auto* titleForm = new QFormLayout(titleGroup);
    auto* projectEdit = new QLineEdit(choice->options.projectName, titleGroup);
    auto* titleEdit = new QLineEdit(choice->options.drawingTitle, titleGroup);
    titleEdit->setPlaceholderText(QCoreApplication::translate("CGCS", "膜结构裁剪图"));
    auto* numberEdit = new QLineEdit(choice->options.drawingNumber, titleGroup);
    auto* materialEdit = new QLineEdit(choice->options.materialName, titleGroup);
    materialEdit->setPlaceholderText(QCoreApplication::translate("CGCS", "如 PTFE 膜材 / PVDF 涂层聚酯膜材"));
    auto* designerEdit = new QLineEdit(choice->options.designer, titleGroup);
    titleForm->addRow(QCoreApplication::translate("CGCS", "工程名称"), projectEdit);
    titleForm->addRow(QCoreApplication::translate("CGCS", "图名"), titleEdit);
    titleForm->addRow(QCoreApplication::translate("CGCS", "图号"), numberEdit);
    titleForm->addRow(QCoreApplication::translate("CGCS", "膜材"), materialEdit);
    titleForm->addRow(QCoreApplication::translate("CGCS", "设计"), designerEdit);
    layout->addWidget(titleGroup);

    const auto makeMmSpin = [&dialog](double meters, double maxMm, const QString& specialZero) {
        auto* spin = new QDoubleSpinBox(&dialog);
        spin->setRange(0.0, maxMm);
        spin->setDecimals(0);
        spin->setSingleStep(5.0);
        spin->setSuffix(QStringLiteral(" mm"));
        if (!specialZero.isEmpty()) {
            spin->setSpecialValueText(specialZero);
        }
        spin->setValue(meters * 1000.0);
        return spin;
    };
    auto* fabricationGroup = new QGroupBox(QCoreApplication::translate("CGCS", "下料"), &dialog);
    auto* fabricationForm = new QFormLayout(fabricationGroup);
    auto* seamSpin = makeMmSpin(choice->options.seamAllowance, 500.0, QString());
    seamSpin->setToolTip(QCoreApplication::translate("CGCS", "自净尺寸线（焊缝线）向外的裁剪余量，每片每侧"));
    auto* boundarySpin = makeMmSpin(choice->options.boundaryAllowance, 1000.0, QString());
    boundarySpin->setToolTip(QCoreApplication::translate("CGCS", "膜边界（索套、夹板边）向外的裁剪余量，请按节点详图取值"));
    auto* markSpin = makeMmSpin(choice->options.matchMarkSpacing, 20000.0, QStringLiteral("仅缝端"));
    markSpin->setSingleStep(100.0);
    markSpin->setToolTip(QCoreApplication::translate("CGCS", "沿缝按 3D 弧长等分放置对位标记，相邻片同号标记对应同一材料点"));
    auto* fabricSpin = makeMmSpin(choice->options.fabricWidth, 20000.0, QStringLiteral("不校核"));
    fabricSpin->setSingleStep(100.0);
    fabricSpin->setToolTip(QCoreApplication::translate("CGCS", "卷材有效幅宽；含外放的垂直经向宽度超过此值的片会在明细表与提示中标出"));
    fabricationForm->addRow(QCoreApplication::translate("CGCS", "缝边外放（每侧）"), seamSpin);
    fabricationForm->addRow(QCoreApplication::translate("CGCS", "边界外放（索套/夹板）"), boundarySpin);
    fabricationForm->addRow(QCoreApplication::translate("CGCS", "对位标记间距"), markSpin);
    fabricationForm->addRow(QCoreApplication::translate("CGCS", "卷材有效幅宽"), fabricSpin);
    layout->addWidget(fabricationGroup);

    auto* contentGroup = new QGroupBox(QCoreApplication::translate("CGCS", "图面内容"), &dialog);
    auto* contentLayout = new QVBoxLayout(contentGroup);
    const auto makeCheck = [contentGroup, contentLayout](const QString& text, bool checked) {
        auto* check = new QCheckBox(text, contentGroup);
        check->setChecked(checked);
        contentLayout->addWidget(check);
        return check;
    };
    auto* warpCheck = makeCheck(QStringLiteral("各片经向水平排版（与卷材长度方向一致）"), choice->options.alignWarpHorizontal);
    auto* frameCheck = makeCheck(QStringLiteral("图框、标题栏与说明"), choice->options.includeFrame);
    auto* keyPlanCheck = makeCheck(QStringLiteral("布片索引图"), choice->options.includeKeyPlan);
    auto* tableCheck = makeCheck(QStringLiteral("角点坐标表"), choice->options.includeCoordinateTable);
    auto* meshCheck = makeCheck(QStringLiteral("参考网格（MESH 层，默认关闭显示）"), choice->options.includeReferenceMesh);
    auto* perPanelCheck = makeCheck(QStringLiteral("另存每片单独 DXF（数控裁床下料）"), choice->perPanelFiles);
    layout->addWidget(contentGroup);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "导出"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);

    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    gt::exporting::MembraneCuttingDrawingOptions& options = choice->options;
    options.projectName = projectEdit->text().trimmed();
    options.drawingTitle = titleEdit->text().trimmed();
    options.drawingNumber = numberEdit->text().trimmed();
    options.materialName = materialEdit->text().trimmed();
    options.designer = designerEdit->text().trimmed();
    options.seamAllowance = seamSpin->value() / 1000.0;
    options.boundaryAllowance = boundarySpin->value() / 1000.0;
    options.matchMarkSpacing = markSpin->value() / 1000.0;
    options.fabricWidth = fabricSpin->value() / 1000.0;
    options.alignWarpHorizontal = warpCheck->isChecked();
    options.includeFrame = frameCheck->isChecked();
    options.includeKeyPlan = keyPlanCheck->isChecked();
    options.includeCoordinateTable = tableCheck->isChecked();
    options.includeReferenceMesh = meshCheck->isChecked();
    choice->perPanelFiles = perPanelCheck->isChecked();
    return true;
}

QString formatNumber(double value, int decimals = 6) {
    return QString::number(value, 'f', decimals);
}

double stressCloudMpa(double valuePa) {
    return valuePa * 1.0e-6;
}

QString formatStressCloudMpa(double valuePa, int decimals = 3) {
    return formatNumber(stressCloudMpa(valuePa), decimals);
}

gt::model::MembraneCuttingLineMode lineModeFromValue(int value) {
    if (value == static_cast<int>(gt::model::MembraneCuttingLineMode::Planar)) {
        return gt::model::MembraneCuttingLineMode::Planar;
    }
    if (value == static_cast<int>(gt::model::MembraneCuttingLineMode::Custom)) {
        return gt::model::MembraneCuttingLineMode::Custom;
    }
    return gt::model::MembraneCuttingLineMode::Geodesic;
}

int lineModeValue(gt::model::MembraneCuttingLineMode mode) {
    return static_cast<int>(mode);
}

void setComboToLineMode(QComboBox* combo, gt::model::MembraneCuttingLineMode mode) {
    if (combo == nullptr) {
        return;
    }
    const int index = combo->findData(lineModeValue(mode));
    if (index >= 0) {
        combo->setCurrentIndex(index);
    }
}

QJsonArray intVectorToJsonArray(const std::vector<int>& values) {
    QJsonArray array;
    for (int value : values) {
        array.append(value);
    }
    return array;
}

std::vector<int> intVectorFromJsonArray(const QJsonValue& value) {
    std::vector<int> values;
    const QJsonArray array = value.toArray();
    values.reserve(static_cast<std::size_t>(array.size()));
    for (const QJsonValue& entry : array) {
        values.push_back(entry.toInt());
    }
    return values;
}

std::vector<int> sortedUniqueVector(std::vector<int> values) {
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end()), values.end());
    return values;
}

QString lineModeLabel(gt::model::MembraneCuttingLineMode mode) {
    if (mode == gt::model::MembraneCuttingLineMode::Planar) {
        return QStringLiteral("\u5782\u76f4\u7ebf");
    }
    if (mode == gt::model::MembraneCuttingLineMode::Custom) {
        return QStringLiteral("\u81ea\u5b9a\u4e49\u88c1\u526a\u7ebf");
    }
    return QStringLiteral("\u6d4b\u5730\u7ebf");
}

QString manualLineModeLabel(gt::model::MembraneCuttingLineMode mode) {
    if (mode == gt::model::MembraneCuttingLineMode::Planar) {
        return QStringLiteral("\u5782\u76f4\u7ebf");
    }
    return QStringLiteral("\u6d4b\u5730\u7ebf");
}

QTableWidgetItem* makeItem(const QString& text) {
    auto* item = new QTableWidgetItem(text);
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    return item;
}

QString progressPanelText(const gt::model::MembraneCuttingProgress& progress) {
    if (progress.totalPanels <= 0) {
        return {};
    }
    return QCoreApplication::translate("CGCS", "\n\u88c1\u526a\u7247\uff1a%1/%2 %3")
        .arg(progress.currentPanel)
        .arg(progress.totalPanels)
        .arg(progress.panelName);
}

QString progressSolverText(const gt::model::MembraneCuttingProgress& progress) {
    if (progress.totalPhases <= 0 && progress.totalIterations <= 0) {
        return {};
    }
    return QCoreApplication::translate("CGCS", "\n\u540c\u4f26\u9636\u6bb5\uff1a%1/%2\nLM\u8fed\u4ee3\uff1a%3/%4\n\u865a\u62df\u652f\u5ea7\u6743\u91cd\uff1a%5\n\u76ee\u6807\u51fd\u6570\u80fd\u91cf\uff1a%6\n\u963b\u5c3c\uff1a%7")
        .arg(progress.phase)
        .arg(progress.totalPhases)
        .arg(progress.iteration)
        .arg(progress.totalIterations)
        .arg(formatNumber(progress.supportWeight, 4))
        .arg(formatNumber(progress.energy, 6))
        .arg(formatNumber(progress.damping, 6));
}

int progressValueFor(const gt::model::MembraneCuttingProgress& progress) {
    if (progress.stage.contains(QStringLiteral("\u5b8c\u6210"))) {
        return 100;
    }
    if (progress.totalPanels <= 0) {
        return 8;
    }
    const double panelBase =
        static_cast<double>(std::max(0, progress.currentPanel - 1))
        / static_cast<double>(std::max(1, progress.totalPanels));
    double panelLocal = 0.5;
    if (progress.totalIterations > 0) {
        panelLocal = static_cast<double>(std::clamp(progress.iteration, 0, progress.totalIterations))
                     / static_cast<double>(std::max(1, progress.totalIterations));
        return std::clamp(static_cast<int>(std::round(45.0 + 42.0 * (panelBase + panelLocal / progress.totalPanels))),
                          0,
                          99);
    }
    return std::clamp(static_cast<int>(std::round(18.0 + 22.0 * (panelBase + panelLocal / progress.totalPanels))),
                      0,
                      99);
}

QString edgeKey(int a, int b) {
    if (a > b) {
        std::swap(a, b);
    }
    return QStringLiteral("%1:%2").arg(a).arg(b);
}

QColor interpolateColor(const QColor& a, const QColor& b, double t) {
    t = std::clamp(t, 0.0, 1.0);
    return QColor(static_cast<int>(std::round(a.red() + (b.red() - a.red()) * t)),
                  static_cast<int>(std::round(a.green() + (b.green() - a.green()) * t)),
                  static_cast<int>(std::round(a.blue() + (b.blue() - a.blue()) * t)));
}

QColor stressColor(double value, double minValue, double maxValue) {
    const double denom = maxValue - minValue;
    const double t = denom > 1.0e-12 ? std::clamp((value - minValue) / denom, 0.0, 1.0) : 0.5;
    const QColor blue(QStringLiteral("#2f80ed"));
    const QColor cyan(QStringLiteral("#56ccf2"));
    const QColor yellow(QStringLiteral("#f2c94c"));
    const QColor red(QStringLiteral("#eb5757"));
    if (t < 0.33) {
        return interpolateColor(blue, cyan, t / 0.33);
    }
    if (t < 0.66) {
        return interpolateColor(cyan, yellow, (t - 0.33) / 0.33);
    }
    return interpolateColor(yellow, red, (t - 0.66) / 0.34);
}

} // namespace

class MembranePatternPreviewWidget : public QWidget {
public:
    explicit MembranePatternPreviewWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(420, 420);
        setFocusPolicy(Qt::WheelFocus);
        setAutoFillBackground(false);
    }

    void setResult(const gt::model::MembraneCuttingPatternResult& result) {
        result_ = result;
        hasResult_ = true;
        flatLayout_ = isSurfaceMeshResult() ? gt::ui::MembranePatternPreviewLayout{}
                                            : gt::ui::layoutMembranePatterns(result_);
        resetViewTransform();
        update();
    }

    bool isShowingResult() const { return hasResult_; }

    void setCuttingPreview(const gt::model::GuiModel& guiModel,
                           std::vector<int> membraneElementIds,
                           const gt::model::MembraneCuttingPatternPreview& preview) {
        if (guiModel_ != &guiModel || previewElementIds_ != membraneElementIds) {
            resetViewTransform();
        }
        guiModel_ = &guiModel;
        previewElementIds_ = std::move(membraneElementIds);
        cuttingPreview_ = preview;
        hasCuttingPreview_ = true;
        hasInteractivePreview_ = false;
        update();
    }

    void setInteractivePreview(const gt::model::MembraneCuttingInteractivePreview& preview,
                               int selectedPointId) {
        interactivePreview_ = preview;
        selectedInteractivePointId_ = selectedPointId;
        hasInteractivePreview_ = true;
        update();
    }

    void setHideLineInteriorControlPoints(bool hide) {
        if (hideLineInteriorControlPoints_ == hide) {
            return;
        }
        hideLineInteriorControlPoints_ = hide;
        update();
    }

    void setInteractivePointPickedCallback(std::function<void(int)> callback) {
        interactivePointPickedCallback_ = std::move(callback);
    }

    void setLinePickedCallback(std::function<void(int)> callback) {
        linePickedCallback_ = std::move(callback);
    }

    void setSelectedLineSeed(int seedIndex) {
        if (selectedSeedIndex_ == seedIndex) {
            return;
        }
        selectedSeedIndex_ = seedIndex;
        update();
    }

    void clearResult() {
        if (!hasResult_) return;
        result_ = gt::model::MembraneCuttingPatternResult{};
        flatLayout_ = {};
        hasResult_ = false;
        resetViewTransform();
        update();
    }

    void clearCuttingPreview() {
        cuttingPreview_ = gt::model::MembraneCuttingPatternPreview{};
        interactivePreview_ = gt::model::MembraneCuttingInteractivePreview{};
        previewElementIds_.clear();
        guiModel_ = nullptr;
        hasCuttingPreview_ = false;
        hasInteractivePreview_ = false;
        hideLineInteriorControlPoints_ = false;
        selectedInteractivePointId_ = 0;
        selectedSeedIndex_ = -1;
        resetViewTransform();
        update();
    }

protected:
    void mousePressEvent(QMouseEvent* event) override {
        const bool surfaceMeshResult = isSurfaceMeshResult();
        const bool shiftLeftPan = event->button() == Qt::LeftButton
                                  && (event->modifiers() & Qt::ShiftModifier);
        if (!shiftLeftPan && event->button() == Qt::LeftButton && hasCuttingPreview_ && !hasResult_) {
            const bool lineOnly = event->modifiers().testFlag(Qt::ControlModifier);
            const int pickedPointId = lineOnly ? 0 : pickInteractivePoint(event->pos());
            if (pickedPointId > 0 && interactivePointPickedCallback_) {
                interactivePointPickedCallback_(pickedPointId);
                event->accept();
                return;
            }
            const int pickedSeedIndex = pickInteractiveLine(event->pos());
            if (pickedSeedIndex >= 0 && linePickedCallback_) {
                linePickedCallback_(pickedSeedIndex);
                event->accept();
                return;
            }
        }
        const bool plainPlanarResultPan =
            event->button() == Qt::LeftButton && hasResult_ && !surfaceMeshResult;
        const bool auxiliaryPan =
            event->button() == Qt::MiddleButton || event->button() == Qt::RightButton || shiftLeftPan;
        if (hasZoomableContent() && (plainPlanarResultPan || auxiliaryPan)) {
            panningPreview_ = true;
            panningButton_ = event->button();
            lastMousePos_ = event->pos();
            setCursor(Qt::ClosedHandCursor);
            event->accept();
            return;
        }
        if (event->button() == Qt::LeftButton
            && ((hasCuttingPreview_ && !hasResult_) || surfaceMeshResult)) {
            rotatingPreview_ = true;
            lastMousePos_ = event->pos();
            setCursor(Qt::ClosedHandCursor);
            event->accept();
            return;
        }
        QWidget::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (panningPreview_) {
            const QPoint delta = event->pos() - lastMousePos_;
            lastMousePos_ = event->pos();
            panOffset_ += QPointF(static_cast<double>(delta.x()), static_cast<double>(delta.y()));
            update();
            event->accept();
            return;
        }
        if (rotatingPreview_ && ((hasCuttingPreview_ && !hasResult_) || isSurfaceMeshResult())) {
            const QPoint delta = event->pos() - lastMousePos_;
            lastMousePos_ = event->pos();
            yawRadians_ += static_cast<double>(delta.x()) * 0.010;
            pitchRadians_ = std::clamp(pitchRadians_ + static_cast<double>(delta.y()) * 0.010,
                                       -1.35,
                                       1.35);
            update();
            event->accept();
            return;
        }
        QWidget::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (panningPreview_ && event->button() == panningButton_) {
            panningPreview_ = false;
            panningButton_ = Qt::NoButton;
            unsetCursor();
            event->accept();
            return;
        }
        if (event->button() == Qt::LeftButton && rotatingPreview_) {
            rotatingPreview_ = false;
            unsetCursor();
            event->accept();
            return;
        }
        QWidget::mouseReleaseEvent(event);
    }

    void wheelEvent(QWheelEvent* event) override {
        if (hasZoomableContent()) {
            const QPoint angleDelta = event->angleDelta();
            const QPoint pixelDelta = event->pixelDelta();
            const double steps = angleDelta.y() != 0
                                     ? static_cast<double>(angleDelta.y()) / 120.0
                                     : static_cast<double>(pixelDelta.y()) / 80.0;
            if (std::abs(steps) <= 1.0e-9) {
                QWidget::wheelEvent(event);
                return;
            }
            const double maxZoom = hasResult_ && !isSurfaceMeshResult() ? 12.0 : 4.0;
            zoomScale_ = std::clamp(zoomScale_ * std::pow(1.10, steps), 0.35, maxZoom);
            update();
            event->accept();
            return;
        }
        QWidget::wheelEvent(event);
    }

    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(QStringLiteral("#1e242b")));

        QRectF canvas = rect().adjusted(18, 18, -18, -18);
        painter.setPen(QPen(QColor(QStringLiteral("#3a4550")), 1.0));
        painter.setBrush(QColor(QStringLiteral("#262d35")));
        painter.drawRoundedRect(canvas, 6.0, 6.0);

        if (!hasResult_ || result_.panels.empty()) {
            if (hasCuttingPreview_ && guiModel_ != nullptr) {
                drawCuttingPreview(painter, canvas);
                return;
            }
            painter.setPen(QColor(QStringLiteral("#8a97a4")));
            painter.drawText(canvas,
                             Qt::AlignCenter,
                             QCoreApplication::translate("CGCS", "点击“生成/更新裁剪线”预览裁剪线；点击“划分”后显示裁剪片。"));
            return;
        }

        if (isSurfaceMeshResult()) {
            drawSurfaceMeshResult(painter, canvas);
            return;
        }

        const QRectF drawArea = canvas.adjusted(16, 48, -16, -16);
        const auto& bounds = flatLayout_.bounds;
        const double fitScale = std::min(drawArea.width() / std::max(bounds.width(), 1.e-9),
                                         drawArea.height() / std::max(bounds.height(), 1.e-9));
        const double scale = fitScale * zoomScale_;
        const auto screen = [&](QPointF p) {
            const QPointF d = p - bounds.center();
            return drawArea.center() + panOffset_ + QPointF(d.x(), -d.y()) * scale;
        };
        painter.save();
        painter.setClipRect(canvas.adjusted(1, 38, -1, -1));
        const QColor stroke(QStringLiteral("#b6d5df"));
        const QColor mesh(35, 61, 76, 135);
        double stressMin = std::numeric_limits<double>::max();
        double stressMax = -std::numeric_limits<double>::max();
        for (const auto& panel : result_.panels) {
            if (panel.stressCloudMax > panel.stressCloudMin || panel.stressCloudMax > 0.0) {
                stressMin = std::min(stressMin, panel.stressCloudMin);
                stressMax = std::max(stressMax, panel.stressCloudMax);
            }
        }
        if (!(stressMax >= stressMin) || !std::isfinite(stressMin) || !std::isfinite(stressMax)) {
            stressMin = 0.0;
            stressMax = 1.0;
        }

        for (std::size_t panelIndex = 0; panelIndex < result_.panels.size(); ++panelIndex) {
            const auto& panel = result_.panels[panelIndex];
            const auto& placement = flatLayout_.placements[panelIndex];
            auto toScreen2d = [&](double x, double y) {
                return screen(placement.transform.map(QPointF(x, y)));
            };

            std::map<std::pair<int, int>, int> edgeUseCount;
            for (const auto& triangle : panel.triangles) {
                for (int local = 0; local < 3; ++local) {
                    int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
                    int bIndex = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
                    if (a > bIndex) {
                        std::swap(a, bIndex);
                    }
                    ++edgeUseCount[{a, bIndex}];
                }
            }

            painter.setPen(Qt::NoPen);
            for (const auto& triangle : panel.triangles) {
                QPolygonF polygon;
                for (int vertexIndex : triangle.vertexIndices) {
                    const auto& vertex = panel.vertices[static_cast<std::size_t>(vertexIndex)];
                    polygon << toScreen2d(vertex.x, vertex.y);
                }
                painter.setBrush(stressColor(triangle.stressCloudValue, stressMin, stressMax));
                painter.drawPolygon(polygon);
            }

            painter.setPen(QPen(mesh, 0.8));
            painter.setBrush(Qt::NoBrush);
            for (const auto& entry : edgeUseCount) {
                if (entry.second <= 1) {
                    continue;
                }
                const auto& a = panel.vertices[static_cast<std::size_t>(entry.first.first)];
                const auto& bVertex = panel.vertices[static_cast<std::size_t>(entry.first.second)];
                painter.drawLine(toScreen2d(a.x, a.y), toScreen2d(bVertex.x, bVertex.y));
            }

            painter.setPen(QPen(stroke, 1.2));
            painter.setBrush(Qt::NoBrush);
            if (!panel.outline.empty()) {
                QPolygonF outline;
                for (const auto& vertex : panel.outline) {
                    outline << toScreen2d(vertex.x, vertex.y);
                }
                painter.drawPolygon(outline);
                for (const auto& hole : panel.holes) {
                    QPolygonF holePolygon;
                    for (const auto& vertex : hole) {
                        holePolygon << toScreen2d(vertex.x, vertex.y);
                    }
                    painter.drawPolygon(holePolygon);
                }
            } else {
                for (const auto& entry : edgeUseCount) {
                    if (entry.second != 1) {
                        continue;
                    }
                    const auto& a = panel.vertices[static_cast<std::size_t>(entry.first.first)];
                    const auto& bVertex = panel.vertices[static_cast<std::size_t>(entry.first.second)];
                    painter.drawLine(toScreen2d(a.x, a.y), toScreen2d(bVertex.x, bVertex.y));
                }
            }
        }

        // Put labels inside the pieces, after all edges have been drawn.
        // Compact IDs keep a dense layout legible. Zoom reveals full names.
        QFont labelFont = painter.font();
        labelFont.setPixelSize(11);
        labelFont.setWeight(QFont::DemiBold);
        painter.setFont(labelFont);
        const QFontMetricsF metrics(labelFont);
        const bool compact = flatLayout_.typicalSize * scale < 66.;
        std::vector<QRectF> labels;
        for (std::size_t i = 0; i < result_.panels.size(); ++i) {
            const auto& panel = result_.panels[i];
            const auto anchor = screen(flatLayout_.placements[i].labelCenter);
            if (!drawArea.contains(anchor)) continue;
            const auto label = compact && panel.index > 0 ? QString::number(panel.index) : panel.name;
            QRectF box(0., 0., metrics.horizontalAdvance(label) + 6., metrics.height() + 1.);
            box.moveCenter(anchor);
            if (std::any_of(labels.begin(), labels.end(), [&](const QRectF& other) {
                    return other.intersects(box);
                })) continue;
            labels.push_back(box.adjusted(-1., -1., 1., 1.));
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(16, 31, 45, 212));
            painter.drawRoundedRect(box, 3., 3.);
            painter.setPen(Qt::white);
            painter.drawText(box, Qt::AlignCenter, label);
        }
        painter.restore();

        const QRectF legend(canvas.right() - 174.0, canvas.top() + 19.0, 150.0, 8.0);
        for (int idx = 0; idx < static_cast<int>(legend.width()); ++idx) {
            const double t = static_cast<double>(idx) / std::max(1.0, legend.width() - 1.0);
            painter.setPen(stressColor(stressMin + (stressMax - stressMin) * t, stressMin, stressMax));
            painter.drawLine(QPointF(legend.left() + idx, legend.top()),
                             QPointF(legend.left() + idx, legend.bottom()));
        }
        painter.setPen(QColor(QStringLiteral("#c9d3dc")));
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(legend);
        painter.drawText(QPointF(legend.left(), legend.bottom() + 14.0),
                         QStringLiteral("%1").arg(formatStressCloudMpa(stressMin, 3)));
        painter.drawText(QRectF(legend.right() - 80.0, legend.bottom() + 2.0, 80.0, 14.0),
                         Qt::AlignRight,
                         QStringLiteral("%1").arg(formatStressCloudMpa(stressMax, 3)));
        painter.drawText(QPointF(legend.left(), legend.top() - 4.0),
                         QCoreApplication::translate("CGCS", "单片拉回应力云图 (MPa)"));
    }

private:
    void resetViewTransform() {
        zoomScale_ = 1.0;
        panOffset_ = QPointF(0.0, 0.0);
        panningPreview_ = false;
        panningButton_ = Qt::NoButton;
    }

    bool isSurfaceMeshResult() const {
        return hasResult_ && result_.stressEvaluationMode == QStringLiteral("debug_panel_meshing");
    }

    bool hasZoomableContent() const {
        return (hasCuttingPreview_ && guiModel_ != nullptr) || (hasResult_ && !result_.panels.empty());
    }

    struct PreviewBounds {
        double minX = std::numeric_limits<double>::max();
        double minY = std::numeric_limits<double>::max();
        double maxX = -std::numeric_limits<double>::max();
        double maxY = -std::numeric_limits<double>::max();

        void add(const QPointF& point) {
            minX = std::min(minX, point.x());
            minY = std::min(minY, point.y());
            maxX = std::max(maxX, point.x());
            maxY = std::max(maxY, point.y());
        }

        bool valid() const {
            return maxX > minX && maxY > minY;
        }
    };

    QPointF projectSurfaceResultPoint(const gt::math::Vector3& point,
                                      const gt::math::Vector3& center) const {
        const gt::math::Vector3 delta = point - center;
        const double cy = std::cos(yawRadians_);
        const double sy = std::sin(yawRadians_);
        const double cp = std::cos(pitchRadians_);
        const double sp = std::sin(pitchRadians_);
        const double yawX = cy * delta.x() - sy * delta.y();
        const double yawY = sy * delta.x() + cy * delta.y();
        const double rotatedZ = sp * yawY + cp * delta.z();
        return QPointF(yawX, -rotatedZ);
    }

    QPointF projectPreviewPoint(const gt::math::Vector3& point) const {
        const gt::math::Vector3 delta = point - cuttingPreview_.origin;
        const double x = delta.dot(cuttingPreview_.axisU);
        const double y = delta.dot(cuttingPreview_.axisV);
        const double z = delta.dot(cuttingPreview_.axisN);
        const double cy = std::cos(yawRadians_);
        const double sy = std::sin(yawRadians_);
        const double cp = std::cos(pitchRadians_);
        const double sp = std::sin(pitchRadians_);
        const double yawX = cy * x - sy * y;
        const double yawY = sy * x + cy * y;
        const double rotatedZ = sp * yawY + cp * z;
        return QPointF(yawX, -rotatedZ);
    }

    void drawSurfaceMeshResult(QPainter& painter, const QRectF& canvas) const {
        const QRectF drawArea = canvas.adjusted(22, 22, -22, -22);
        gt::math::Vector3 center = gt::math::Vector3::Zero();
        int pointCount = 0;
        for (const gt::model::MembranePatternPanel& panel : result_.panels) {
            for (const gt::model::MembranePatternVertex& vertex : panel.vertices) {
                center += vertex.xyz;
                ++pointCount;
            }
        }
        if (pointCount <= 0) {
            painter.setPen(QColor(QStringLiteral("#8a97a4")));
            painter.drawText(canvas, Qt::AlignCenter, QStringLiteral("No surface mesh to display."));
            return;
        }
        center /= static_cast<double>(pointCount);

        PreviewBounds bounds;
        for (const gt::model::MembranePatternPanel& panel : result_.panels) {
            for (const gt::model::MembranePatternVertex& vertex : panel.vertices) {
                bounds.add(projectSurfaceResultPoint(vertex.xyz, center));
            }
        }
        if (!bounds.valid()) {
            painter.setPen(QColor(QStringLiteral("#8a97a4")));
            painter.drawText(canvas, Qt::AlignCenter, QStringLiteral("No surface mesh to display."));
            return;
        }

        const double rawWidth = std::max(bounds.maxX - bounds.minX, 1.0e-9);
        const double rawHeight = std::max(bounds.maxY - bounds.minY, 1.0e-9);
        const double fitScale = std::min(drawArea.width() / rawWidth, drawArea.height() / rawHeight);
        const double scale = fitScale * zoomScale_;
        const double centerX = 0.5 * (bounds.minX + bounds.maxX);
        const double centerY = 0.5 * (bounds.minY + bounds.maxY);
        const double offsetX = drawArea.center().x() + panOffset_.x() - centerX * scale;
        const double offsetY = drawArea.center().y() + panOffset_.y() - centerY * scale;
        auto toScreen = [&](const gt::math::Vector3& point) {
            const QPointF projected = projectSurfaceResultPoint(point, center);
            return QPointF(offsetX + projected.x() * scale, offsetY + projected.y() * scale);
        };
        auto panelColor = [](int panelIndex) {
            static const std::array<QColor, 12> colors = {
                QColor(QStringLiteral("#f472b6")),
                QColor(QStringLiteral("#60a5fa")),
                QColor(QStringLiteral("#34d399")),
                QColor(QStringLiteral("#fbbf24")),
                QColor(QStringLiteral("#a78bfa")),
                QColor(QStringLiteral("#f87171")),
                QColor(QStringLiteral("#2dd4bf")),
                QColor(QStringLiteral("#fb923c")),
                QColor(QStringLiteral("#818cf8")),
                QColor(QStringLiteral("#84cc16")),
                QColor(QStringLiteral("#ec4899")),
                QColor(QStringLiteral("#22c55e"))
            };
            if (panelIndex >= 0 && static_cast<std::size_t>(panelIndex) < colors.size()) {
                return colors[static_cast<std::size_t>(panelIndex)];
            }
            QColor color;
            color.setHsv((panelIndex * 47) % 360, 150, 235);
            return color;
        };

        struct PanelLabel {
            QPointF point;
            QString label;
            QColor color;
        };
        std::vector<PanelLabel> panelLabels;
        panelLabels.reserve(result_.panels.size());

        for (std::size_t panelIndex = 0; panelIndex < result_.panels.size(); ++panelIndex) {
            const gt::model::MembranePatternPanel& panel = result_.panels[panelIndex];
            QColor color = panelColor(static_cast<int>(panelIndex));
            QColor fill = color;
            fill.setAlpha(126);
            QColor stroke = color.darker(145);
            stroke.setAlpha(210);
            painter.setPen(QPen(stroke, 0.75));
            painter.setBrush(fill);
            for (const gt::model::MembranePatternTriangle& triangle : panel.triangles) {
                QPolygonF polygon;
                for (int vertexIndex : triangle.vertexIndices) {
                    if (vertexIndex < 0 || static_cast<std::size_t>(vertexIndex) >= panel.vertices.size()) {
                        polygon.clear();
                        break;
                    }
                    polygon << toScreen(panel.vertices[static_cast<std::size_t>(vertexIndex)].xyz);
                }
                if (polygon.size() == 3) {
                    painter.drawPolygon(polygon);
                }
            }
            if (!panel.vertices.empty()) {
                gt::math::Vector3 panelCenter = gt::math::Vector3::Zero();
                for (const gt::model::MembranePatternVertex& vertex : panel.vertices) {
                    panelCenter += vertex.xyz;
                }
                panelCenter /= static_cast<double>(panel.vertices.size());
                panelLabels.push_back({toScreen(panelCenter),
                                       panel.name.isEmpty()
                                           ? QStringLiteral("P%1").arg(panelIndex + 1)
                                           : panel.name,
                                       color});
            }
        }

        painter.setPen(QPen(QColor(QStringLiteral("#9ac4d4")), 1.7));
        painter.setBrush(Qt::NoBrush);
        for (const gt::model::MembranePatternPanel& panel : result_.panels) {
            if (!panel.outline.empty()) {
                QPolygonF outline;
                for (const gt::model::MembranePatternVertex& vertex : panel.outline) {
                    outline << toScreen(vertex.xyz);
                }
                if (outline.size() >= 3) {
                    painter.drawPolygon(outline);
                }
                for (const auto& hole : panel.holes) {
                    QPolygonF holePolygon;
                    for (const gt::model::MembranePatternVertex& vertex : hole) {
                        holePolygon << toScreen(vertex.xyz);
                    }
                    if (holePolygon.size() >= 3) {
                        painter.drawPolygon(holePolygon);
                    }
                }
                continue;
            }

            std::map<std::pair<int, int>, int> edgeUseCount;
            for (const gt::model::MembranePatternTriangle& triangle : panel.triangles) {
                for (int local = 0; local < 3; ++local) {
                    int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
                    int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
                    if (a > b) {
                        std::swap(a, b);
                    }
                    ++edgeUseCount[{a, b}];
                }
            }
            for (const auto& entry : edgeUseCount) {
                if (entry.second != 1) {
                    continue;
                }
                const int a = entry.first.first;
                const int b = entry.first.second;
                if (a < 0 || b < 0
                    || static_cast<std::size_t>(a) >= panel.vertices.size()
                    || static_cast<std::size_t>(b) >= panel.vertices.size()) {
                    continue;
                }
                painter.drawLine(toScreen(panel.vertices[static_cast<std::size_t>(a)].xyz),
                                 toScreen(panel.vertices[static_cast<std::size_t>(b)].xyz));
            }
        }

        painter.setPen(QPen(QColor(QStringLiteral("#7f1d16")), 1.0));
        painter.setBrush(QColor(QStringLiteral("#d43d2a")));
        for (const gt::model::MembranePatternPanel& panel : result_.panels) {
            for (const gt::model::MembranePatternVertex& vertex : panel.vertices) {
                if ((vertex.anchorKey >> 48) != 15ull) {
                    continue;
                }
                painter.drawEllipse(toScreen(vertex.xyz), 4.0, 4.0);
            }
        }

        // \u8c03\u8bd5\u53ef\u89c6\u5316\uff1a\u7f1d\u8282\u70b9\u300c\u539f\u8def\u8fb9\u7f51\u683c\u70b9(\u7070)\u2192\u5438\u9644\u76ee\u6807(\u7eff)\u300d\u8fde\u7ebf(\u6a59)\uff0c\u4ea4\u53c9\u70b9(\u54c1\u7ea2)\u3002
        for (const std::array<gt::math::Vector3, 2>& mv : result_.debugSnapMoves) {
            const QPointF a = toScreen(mv[0]);
            const QPointF b = toScreen(mv[1]);
            painter.setPen(QPen(QColor(230, 150, 40, 200), 1.0));
            painter.drawLine(a, b);
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(120, 120, 120, 230));
            painter.drawEllipse(a, 2.6, 2.6);
            painter.setBrush(QColor(40, 170, 70, 235));
            painter.drawEllipse(b, 2.6, 2.6);
        }
        painter.setPen(QPen(QColor(120, 20, 120), 1.2));
        painter.setBrush(QColor(210, 40, 210, 235));
        for (const gt::math::Vector3& x : result_.debugSnapCrossings) {
            painter.drawEllipse(toScreen(x), 5.0, 5.0);
        }

        QFont labelFont = painter.font();
        labelFont.setFamily(QStringLiteral("Microsoft YaHei"));
        labelFont.setPointSizeF(8.5);
        labelFont.setBold(true);
        painter.setFont(labelFont);
        const QFontMetricsF labelMetrics(labelFont);
        for (const PanelLabel& label : panelLabels) {
            const double textWidth = labelMetrics.horizontalAdvance(label.label);
            const QRectF box(label.point.x() - textWidth * 0.5 - 5.0,
                             label.point.y() - labelMetrics.height() * 0.5 - 2.0,
                             textWidth + 10.0,
                             labelMetrics.height() + 4.0);
            QColor boxColor = label.color.darker(160);
            boxColor.setAlpha(172);
            painter.setPen(Qt::NoPen);
            painter.setBrush(boxColor);
            painter.drawRoundedRect(box, 4.0, 4.0);
            painter.setPen(QColor(255, 255, 255, 236));
            painter.drawText(box, Qt::AlignCenter, label.label);
        }

        const int visibleLegendCount = std::min(14, static_cast<int>(result_.panels.size()));
        if (visibleLegendCount > 0) {
            const double rowHeight = 18.0;
            const double legendWidth = 126.0;
            const double legendHeight =
                31.0 + rowHeight * visibleLegendCount
                + (static_cast<int>(result_.panels.size()) > visibleLegendCount ? rowHeight : 0.0);
            const QRectF legendBox(drawArea.right() - legendWidth - 8.0,
                                   drawArea.top() + 22.0,
                                   legendWidth,
                                   legendHeight);
            painter.setPen(QPen(QColor(62, 74, 86, 200), 1.0));
            painter.setBrush(QColor(30, 37, 44, 225));
            painter.drawRoundedRect(legendBox, 6.0, 6.0);
            QFont legendFont = painter.font();
            legendFont.setFamily(QStringLiteral("Microsoft YaHei"));
            legendFont.setPointSizeF(8.0);
            legendFont.setBold(true);
            painter.setFont(legendFont);
            painter.setPen(QColor(QStringLiteral("#c9d3dc")));
            painter.drawText(QRectF(legendBox.left() + 10.0,
                                    legendBox.top() + 6.0,
                                    legendBox.width() - 20.0,
                                    16.0),
                             Qt::AlignLeft | Qt::AlignVCenter,
                             QCoreApplication::translate("CGCS", "后续裁剪分片"));
            for (int idx = 0; idx < visibleLegendCount; ++idx) {
                const gt::model::MembranePatternPanel& panel = result_.panels[static_cast<std::size_t>(idx)];
                const double y = legendBox.top() + 27.0 + rowHeight * idx;
                QColor color = panelColor(idx);
                painter.setPen(QPen(QColor(255, 255, 255, 170), 0.8));
                painter.setBrush(color);
                painter.drawRoundedRect(QRectF(legendBox.left() + 10.0, y + 3.0, 12.0, 12.0), 2.0, 2.0);
                painter.setPen(QColor(QStringLiteral("#c9d3dc")));
                painter.drawText(QRectF(legendBox.left() + 28.0,
                                        y,
                                        legendBox.width() - 36.0,
                                        rowHeight),
                                 Qt::AlignLeft | Qt::AlignVCenter,
                                 panel.name.isEmpty()
                                     ? QStringLiteral("P%1").arg(idx + 1)
                                     : panel.name);
            }
            if (static_cast<int>(result_.panels.size()) > visibleLegendCount) {
                painter.setPen(QColor(QStringLiteral("#8a97a4")));
                painter.drawText(QRectF(legendBox.left() + 10.0,
                                        legendBox.top() + 27.0 + rowHeight * visibleLegendCount,
                                        legendBox.width() - 20.0,
                                        rowHeight),
                                 Qt::AlignLeft | Qt::AlignVCenter,
                                 QCoreApplication::translate("CGCS", "... 共 %1 片").arg(result_.panels.size()));
            }
        }

        painter.setPen(QColor(QStringLiteral("#c9d3dc")));
        painter.drawText(QPointF(drawArea.left(), drawArea.top() + 12.0),
                         QCoreApplication::translate("CGCS", "\u66f2\u9762\u7f51\u683c\u5212\u5206"));
    }

    void drawCuttingPreview(QPainter& painter, const QRectF& canvas) const {
        const QRectF drawArea = canvas.adjusted(22, 22, -22, -22);
        PreviewBounds bounds;

        for (int elementId : previewElementIds_) {
            const gt::model::Element* element = guiModel_->findElement(elementId);
            if (element == nullptr || !gt::model::isMembraneElement(*element) || element->subnodeIds.size() != 3) {
                continue;
            }
            for (int subnodeId : element->subnodeIds) {
                const gt::model::Subnode* subnode = guiModel_->findSubnode(subnodeId);
                if (subnode != nullptr) {
                    bounds.add(projectPreviewPoint(subnode->preciseLocalCoord));
                }
            }
        }
        for (const gt::model::MembraneCuttingPreviewPlane& plane : cuttingPreview_.planes) {
            if (plane.showPlane) {
                for (const gt::math::Vector3& corner : plane.corners) {
                    bounds.add(projectPreviewPoint(corner));
                }
            }
            for (const auto& segment : plane.intersectionSegments) {
                bounds.add(projectPreviewPoint(segment[0]));
                bounds.add(projectPreviewPoint(segment[1]));
            }
        }
        if (!bounds.valid()) {
            painter.setPen(QColor(QStringLiteral("#8a97a4")));
            painter.drawText(canvas, Qt::AlignCenter, QCoreApplication::translate("CGCS", "暂无可显示的分割预览"));
            return;
        }

        const double rawWidth = std::max(bounds.maxX - bounds.minX, 1.0e-9);
        const double rawHeight = std::max(bounds.maxY - bounds.minY, 1.0e-9);
        const double fitScale = std::min(drawArea.width() / rawWidth, drawArea.height() / rawHeight);
        const double scale = fitScale * zoomScale_;
        const double centerX = 0.5 * (bounds.minX + bounds.maxX);
        const double centerY = 0.5 * (bounds.minY + bounds.maxY);
        const double offsetX = drawArea.center().x() + panOffset_.x() - centerX * scale;
        const double offsetY = drawArea.center().y() + panOffset_.y() - centerY * scale;
        auto toScreen = [&](const QPointF& point) {
            return QPointF(offsetX + point.x() * scale, offsetY + point.y() * scale);
        };

        painter.setPen(QPen(QColor(QStringLiteral("#64828e")), 0.8));
        painter.setBrush(QColor(QStringLiteral("#31424c")));
        for (int elementId : previewElementIds_) {
            const gt::model::Element* element = guiModel_->findElement(elementId);
            if (element == nullptr || !gt::model::isMembraneElement(*element) || element->subnodeIds.size() != 3) {
                continue;
            }
            QPolygonF polygon;
            for (int subnodeId : element->subnodeIds) {
                const gt::model::Subnode* subnode = guiModel_->findSubnode(subnodeId);
                if (subnode != nullptr) {
                    polygon << toScreen(projectPreviewPoint(subnode->preciseLocalCoord));
                }
            }
            if (polygon.size() == 3) {
                painter.drawPolygon(polygon);
            }
        }

        for (const gt::model::MembraneCuttingPreviewPlane& plane : cuttingPreview_.planes) {
            if (!plane.showPlane) {
                continue;
            }
            QPolygonF planePolygon;
            for (const gt::math::Vector3& corner : plane.corners) {
                planePolygon << toScreen(projectPreviewPoint(corner));
            }
            painter.setPen(QPen(QColor(246, 201, 71, 60), 0.8));
            painter.setBrush(QColor(246, 201, 71, 24));
            painter.drawPolygon(planePolygon);
        }

        painter.setPen(QPen(QColor(230, 176, 66, 235), 2.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(Qt::NoBrush);
        for (const gt::model::MembraneCuttingPreviewPlane& plane : cuttingPreview_.planes) {
            for (const auto& segment : plane.intersectionSegments) {
                painter.drawLine(toScreen(projectPreviewPoint(segment[0])),
                                 toScreen(projectPreviewPoint(segment[1])));
            }
        }

        if (!hasInteractivePreview_) {
            return;
        }

        painter.setPen(QPen(QColor(86, 156, 192, 220), 0.8));
        painter.setBrush(QColor(86, 156, 192, 180));
        for (const gt::model::MembraneCuttingControlPoint& point : interactivePreview_.boundaryPoints) {
            if (point.id == selectedInteractivePointId_) {
                continue;
            }
            const QPointF screen = toScreen(projectPreviewPoint(point.xyz));
            painter.drawEllipse(screen, 2.4, 2.4);
        }

        // drawPath 会用当前画刷填充路径，必须清掉上面画轮廓点遗留的填充刷，
        // 否则折线被填成扇形色块。
        painter.setBrush(Qt::NoBrush);
        for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
            QPainterPath path;
            bool started = false;
            for (const gt::math::Vector3& point : line.polyline) {
                const QPointF screen = toScreen(projectPreviewPoint(point));
                if (!started) {
                    path.moveTo(screen);
                    started = true;
                } else {
                    path.lineTo(screen);
                }
            }
            const bool selected = line.seedIndex >= 0 && line.seedIndex == selectedSeedIndex_;
            painter.setPen(selected
                               ? QPen(QColor(210, 66, 42, 245), 3.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin)
                               : QPen(QColor(230, 176, 66, 235), 2.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPath(path);
        }

        if (!hideLineInteriorControlPoints_) {
            painter.setPen(QPen(QColor(150, 110, 30, 190), 0.8));
            painter.setBrush(QColor(230, 176, 66, 130));
            for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
                // Structural lines often end on another line, away from the membrane perimeter.
                const std::size_t trim = line.structural ? 0 : 1;
                for (std::size_t pointIndex = trim; pointIndex + trim < line.controlPoints.size(); ++pointIndex) {
                    const gt::model::MembraneCuttingControlPoint& control = line.controlPoints[pointIndex];
                    if (control.id == selectedInteractivePointId_) {
                        continue;
                    }
                    const QPointF screen = toScreen(projectPreviewPoint(control.xyz));
                    painter.drawEllipse(screen, 1.9, 1.9);
                }
            }
        }

        if (selectedInteractivePointId_ > 0) {
            const auto selectedIt = std::find_if(interactivePreview_.boundaryPoints.begin(),
                                                 interactivePreview_.boundaryPoints.end(),
                                                 [this](const gt::model::MembraneCuttingControlPoint& point) {
                                                     return point.id == selectedInteractivePointId_;
                                                 });
            if (selectedIt != interactivePreview_.boundaryPoints.end()) {
                const QPointF screen = toScreen(projectPreviewPoint(selectedIt->xyz));
                painter.setPen(QPen(QColor(210, 66, 42), 2.0));
                painter.setBrush(QColor(210, 66, 42, 210));
                painter.drawEllipse(screen, 4.8, 4.8);
            } else {
                bool selectedLinePointDrawn = false;
                if (!hideLineInteriorControlPoints_) {
                    for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
                        const auto selectedLineIt =
                            std::find_if(line.controlPoints.begin(),
                                         line.controlPoints.end(),
                                         [this](const gt::model::MembraneCuttingControlPoint& point) {
                                             return point.id == selectedInteractivePointId_;
                                         });
                        if (selectedLineIt == line.controlPoints.end()) {
                            continue;
                        }
                        const QPointF screen = toScreen(projectPreviewPoint(selectedLineIt->xyz));
                        painter.setPen(QPen(QColor(210, 66, 42), 2.0));
                        painter.setBrush(QColor(210, 66, 42, 210));
                        painter.drawEllipse(screen, 4.8, 4.8);
                        selectedLinePointDrawn = true;
                        break;
                    }
                }
                Q_UNUSED(selectedLinePointDrawn);
            }
        }
    }

    int pickInteractivePoint(const QPoint& pos) const {
        if (!hasInteractivePreview_ || !hasCuttingPreview_ || guiModel_ == nullptr) {
            return 0;
        }
        const QRectF canvas = rect().adjusted(18, 18, -18, -18);
        const QRectF drawArea = canvas.adjusted(22, 22, -22, -22);
        PreviewBounds bounds;
        for (int elementId : previewElementIds_) {
            const gt::model::Element* element = guiModel_->findElement(elementId);
            if (element == nullptr || !gt::model::isMembraneElement(*element) || element->subnodeIds.size() != 3) {
                continue;
            }
            for (int subnodeId : element->subnodeIds) {
                const gt::model::Subnode* subnode = guiModel_->findSubnode(subnodeId);
                if (subnode != nullptr) {
                    bounds.add(projectPreviewPoint(subnode->preciseLocalCoord));
                }
            }
        }
        for (const gt::model::MembraneCuttingPreviewPlane& plane : cuttingPreview_.planes) {
            for (const auto& segment : plane.intersectionSegments) {
                bounds.add(projectPreviewPoint(segment[0]));
                bounds.add(projectPreviewPoint(segment[1]));
            }
        }
        for (const gt::model::MembraneCuttingControlPoint& point : interactivePreview_.boundaryPoints) {
            bounds.add(projectPreviewPoint(point.xyz));
        }
        for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
            for (const gt::math::Vector3& point : line.polyline) {
                bounds.add(projectPreviewPoint(point));
            }
        }
        if (!bounds.valid()) {
            return 0;
        }

        const double rawWidth = std::max(bounds.maxX - bounds.minX, 1.0e-9);
        const double rawHeight = std::max(bounds.maxY - bounds.minY, 1.0e-9);
        const double fitScale = std::min(drawArea.width() / rawWidth, drawArea.height() / rawHeight);
        const double scale = fitScale * zoomScale_;
        const double centerX = 0.5 * (bounds.minX + bounds.maxX);
        const double centerY = 0.5 * (bounds.minY + bounds.maxY);
        const double offsetX = drawArea.center().x() + panOffset_.x() - centerX * scale;
        const double offsetY = drawArea.center().y() + panOffset_.y() - centerY * scale;
        auto toScreen = [&](const QPointF& point) {
            return QPointF(offsetX + point.x() * scale, offsetY + point.y() * scale);
        };

        int bestPointId = 0;
        double bestDistance2 = 5.0 * 5.0;
        for (const gt::model::MembraneCuttingControlPoint& point : interactivePreview_.boundaryPoints) {
            const QPointF screen = toScreen(projectPreviewPoint(point.xyz));
            const double dx = screen.x() - static_cast<double>(pos.x());
            const double dy = screen.y() - static_cast<double>(pos.y());
            const double d2 = dx * dx + dy * dy;
            if (d2 < bestDistance2) {
                bestDistance2 = d2;
                bestPointId = point.id;
            }
        }
        if (!hideLineInteriorControlPoints_) {
            for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
                const std::size_t trim = line.structural ? 0 : 1;
                for (std::size_t pointIndex = trim; pointIndex + trim < line.controlPoints.size(); ++pointIndex) {
                    const gt::model::MembraneCuttingControlPoint& point = line.controlPoints[pointIndex];
                    const QPointF screen = toScreen(projectPreviewPoint(point.xyz));
                    const double dx = screen.x() - static_cast<double>(pos.x());
                    const double dy = screen.y() - static_cast<double>(pos.y());
                    const double d2 = dx * dx + dy * dy;
                    if (d2 < bestDistance2) {
                        bestDistance2 = d2;
                        bestPointId = point.id;
                    }
                }
            }
        }
        return bestPointId;
    }

    // 命中测试裁剪线：返回最近线的 seedIndex（屏幕距离 < 7px），否则 -1。
    int pickInteractiveLine(const QPoint& pos) const {
        if (!hasInteractivePreview_ || !hasCuttingPreview_ || guiModel_ == nullptr
            || interactivePreview_.manualLines.empty()) {
            return -1;
        }
        const QRectF canvas = rect().adjusted(18, 18, -18, -18);
        const QRectF drawArea = canvas.adjusted(22, 22, -22, -22);
        PreviewBounds bounds;
        for (int elementId : previewElementIds_) {
            const gt::model::Element* element = guiModel_->findElement(elementId);
            if (element == nullptr || !gt::model::isMembraneElement(*element) || element->subnodeIds.size() != 3) {
                continue;
            }
            for (int subnodeId : element->subnodeIds) {
                const gt::model::Subnode* subnode = guiModel_->findSubnode(subnodeId);
                if (subnode != nullptr) {
                    bounds.add(projectPreviewPoint(subnode->preciseLocalCoord));
                }
            }
        }
        for (const gt::model::MembraneCuttingPreviewPlane& plane : cuttingPreview_.planes) {
            for (const auto& segment : plane.intersectionSegments) {
                bounds.add(projectPreviewPoint(segment[0]));
                bounds.add(projectPreviewPoint(segment[1]));
            }
        }
        for (const gt::model::MembraneCuttingControlPoint& point : interactivePreview_.boundaryPoints) {
            bounds.add(projectPreviewPoint(point.xyz));
        }
        for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
            for (const gt::math::Vector3& point : line.polyline) {
                bounds.add(projectPreviewPoint(point));
            }
        }
        if (!bounds.valid()) {
            return -1;
        }

        const double rawWidth = std::max(bounds.maxX - bounds.minX, 1.0e-9);
        const double rawHeight = std::max(bounds.maxY - bounds.minY, 1.0e-9);
        const double fitScale = std::min(drawArea.width() / rawWidth, drawArea.height() / rawHeight);
        const double scale = fitScale * zoomScale_;
        const double centerX = 0.5 * (bounds.minX + bounds.maxX);
        const double centerY = 0.5 * (bounds.minY + bounds.maxY);
        const double offsetX = drawArea.center().x() + panOffset_.x() - centerX * scale;
        const double offsetY = drawArea.center().y() + panOffset_.y() - centerY * scale;
        auto toScreen = [&](const QPointF& point) {
            return QPointF(offsetX + point.x() * scale, offsetY + point.y() * scale);
        };

        const auto segmentDistance2 = [](const QPointF& p, const QPointF& a, const QPointF& b) {
            const double dx = b.x() - a.x();
            const double dy = b.y() - a.y();
            const double length2 = dx * dx + dy * dy;
            const double t = length2 > 1.0e-12
                                 ? std::clamp(((p.x() - a.x()) * dx + (p.y() - a.y()) * dy) / length2, 0.0, 1.0)
                                 : 0.0;
            const double ex = p.x() - (a.x() + t * dx);
            const double ey = p.y() - (a.y() + t * dy);
            return ex * ex + ey * ey;
        };

        const QPointF cursor(static_cast<double>(pos.x()), static_cast<double>(pos.y()));
        int bestSeedIndex = -1;
        double bestDistance2 = 7.0 * 7.0;
        for (const gt::model::MembraneCuttingInteractiveLine& line : interactivePreview_.manualLines) {
            if (line.seedIndex < 0 || line.polyline.size() < 2) {
                continue;
            }
            QPointF previous = toScreen(projectPreviewPoint(line.polyline.front()));
            for (std::size_t pointIndex = 1; pointIndex < line.polyline.size(); ++pointIndex) {
                const QPointF current = toScreen(projectPreviewPoint(line.polyline[pointIndex]));
                const double d2 = segmentDistance2(cursor, previous, current);
                if (d2 < bestDistance2) {
                    bestDistance2 = d2;
                    bestSeedIndex = line.seedIndex;
                }
                previous = current;
            }
        }
        return bestSeedIndex;
    }

    gt::model::MembraneCuttingPatternResult result_;
    gt::ui::MembranePatternPreviewLayout flatLayout_;
    gt::model::MembraneCuttingPatternPreview cuttingPreview_;
    gt::model::MembraneCuttingInteractivePreview interactivePreview_;
    const gt::model::GuiModel* guiModel_ = nullptr;
    std::vector<int> previewElementIds_;
    std::function<void(int)> interactivePointPickedCallback_;
    std::function<void(int)> linePickedCallback_;
    int selectedSeedIndex_ = -1;
    bool hasResult_ = false;
    bool hasCuttingPreview_ = false;
    bool hasInteractivePreview_ = false;
    bool hideLineInteriorControlPoints_ = false;
    bool rotatingPreview_ = false;
    bool panningPreview_ = false;
    Qt::MouseButton panningButton_ = Qt::NoButton;
    int selectedInteractivePointId_ = 0;
    QPoint lastMousePos_;
    QPointF panOffset_;
    double yawRadians_ = -0.42;
    double pitchRadians_ = 0.48;
    double zoomScale_ = 1.0;
};

MembraneCuttingPatternDialog::MembraneCuttingPatternDialog(const gt::model::GuiModel& guiModel,
                                                           std::vector<int> membraneElementIds,
                                                           const QJsonObject& savedSettings,
                                                           QWidget* parent)
    : QDialog(parent),
      guiModel_(guiModel),
      membraneElementIds_(std::move(membraneElementIds)) {
    buildRegions();
    buildUiV2();
    applyEstimatedParameters();
    applySavedCuttingSettings(savedSettings);
    previousRegion_ = regionCombo_->currentIndex();
    refreshCuttingPreview();
}

MembraneCuttingPatternDialog::~MembraneCuttingPatternDialog() = default;

bool MembraneCuttingPatternDialog::hasCutBackDraftModel() const {
    return cutBackDraftModel_ != nullptr;
}

std::unique_ptr<gt::model::GuiModel> MembraneCuttingPatternDialog::takeCutBackDraftModel() {
    return std::move(cutBackDraftModel_);
}

const gt::model::MembraneCuttingCutBackModelSummary& MembraneCuttingPatternDialog::cutBackDraftModelSummary() const {
    return cutBackSummary_;
}

QJsonObject MembraneCuttingPatternDialog::savedCuttingSettings() const {
    QJsonObject root;
    root.insert(QStringLiteral("version"), 3);
    const auto key = geometryKey();
    root.insert(QStringLiteral("geometryKey"), key);
    root.insert(QStringLiteral("targetMembraneElementIds"), intVectorToJsonArray(activeMembraneElementIds()));

    const gt::model::MembraneCuttingPatternOptions patternOptions = currentOptions();
    QJsonObject patternObject;
    patternObject.insert(QStringLiteral("lineMode"), lineModeValue(patternOptions.lineMode));
    patternObject.insert(QStringLiteral("stripWidth"), patternOptions.stripWidth);
    patternObject.insert(QStringLiteral("partitionByStructure"), patternOptions.partitionByStructure);
    patternObject.insert(QStringLiteral("directionAngle"), patternOptions.directionAngle);
    patternObject.insert(QStringLiteral("seamAllowance"), patternOptions.seamAllowance);
    patternObject.insert(QStringLiteral("relaxationIterations"), patternOptions.relaxationIterations);
    patternObject.insert(QStringLiteral("enableSeamCouplingRefinement"),
                         patternOptions.enableSeamCouplingRefinement);
    root.insert(QStringLiteral("patternOptions"), patternObject);

    const gt::model::MembraneCuttingInteractiveOptions interactiveOptions = currentInteractiveOptions();
    QJsonObject interactiveObject;
    interactiveObject.insert(QStringLiteral("lineMode"), lineModeValue(interactiveOptions.lineMode));
    interactiveObject.insert(QStringLiteral("directionAngle"), interactiveOptions.directionAngle);
    interactiveObject.insert(QStringLiteral("boundaryPointCount"), interactiveOptions.boundaryPointCount);
    interactiveObject.insert(QStringLiteral("linePointCount"), interactiveOptions.linePointCount);

    QJsonArray lines;
    for (std::size_t idx = 0; idx < manualLineSeeds_.size(); ++idx) {
        const gt::model::MembraneCuttingManualLineSeed& seed = manualLineSeeds_[idx];
        QJsonObject line;
        line.insert(QStringLiteral("startPointId"), seed.startPointId);
        line.insert(QStringLiteral("endPointId"), seed.endPointId);
        line.insert(QStringLiteral("lineMode"), lineModeValue(seed.lineMode));
        line.insert(QStringLiteral("hasUv"), seed.hasUv);
        line.insert(QStringLiteral("startU"), seed.startU);
        line.insert(QStringLiteral("startV"), seed.startV);
        line.insert(QStringLiteral("endU"), seed.endU);
        line.insert(QStringLiteral("endV"), seed.endV);
        line.insert(QStringLiteral("startOnBoundary"), seed.startOnBoundary);
        line.insert(QStringLiteral("endOnBoundary"), seed.endOnBoundary);
        if (!seed.structuralSubnodes.empty()) {
            line.insert(QStringLiteral("structuralSubnodes"), intVectorToJsonArray(seed.structuralSubnodes));
        }
        line.insert(QStringLiteral("autoGenerated"),
                    idx < lineSeedAutoFlags_.size() ? lineSeedAutoFlags_[idx] : false);
        lines.append(line);
    }
    interactiveObject.insert(QStringLiteral("manualLines"), lines);
    // An explicitly empty list (all structural cuts deleted) must stay empty on reload.
    interactiveObject.insert(QStringLiteral("structuralLinesMaterialized"), patternOptions.partitionByStructure);
    interactiveObject.insert(QStringLiteral("lineListEdited"), lineListEdited_);
    root.insert(QStringLiteral("interactiveOptions"), interactiveObject);
    if (!drawingExportSettings_.isEmpty()) {
        root.insert(QStringLiteral("drawingExport"), drawingExportSettings_);
    }
    auto byRegion = settingsByRegion_;
    byRegion.insert(key, root);
    root.insert(QStringLiteral("byRegion"), byRegion);
    return root;
}

QString MembraneCuttingPatternDialog::geometryKey() const {
    QByteArray data;
    QDataStream stream(&data, QIODevice::WriteOnly);
    for (int id : activeMembraneElementIds()) {
        stream << qint32(id);
        const auto* element = guiModel_.findElement(id);
        if (!element) continue;
        for (int sub : element->subnodeIds) {
            stream << qint32(sub);
            if (const auto* node = guiModel_.findSubnode(sub)) {
                const auto& p = node->preciseLocalCoord;
                stream << p.x() << p.y() << p.z();
            }
        }
    }
    return QString::fromLatin1(QCryptographicHash::hash(data, QCryptographicHash::Sha256).toHex());
}

void MembraneCuttingPatternDialog::stageCuttingSettings() {
    emit cuttingSettingsStaged(savedCuttingSettings());
    if (stageCuttingLinesButton_ != nullptr) {
        stageCuttingLinesButton_->setText(QCoreApplication::translate("CGCS", "\u5df2\u6682\u5b58"));
    }
    setStatusText(QCoreApplication::translate("CGCS", "\u88c1\u526a\u7ebf\u5df2\u6682\u5b58\u5230\u9879\u76ee\u6570\u636e\uff0c\u4fdd\u5b58\u9879\u76ee\u540e\u91cd\u65b0\u6253\u5f00\u53ef\u6062\u590d\u3002"));
}

void MembraneCuttingPatternDialog::markCuttingSettingsModified() {
    if (stageCuttingLinesButton_ != nullptr) {
        stageCuttingLinesButton_->setText(QCoreApplication::translate("CGCS", "\u6682\u5b58\u88c1\u526a\u7ebf"));
    }
}

void MembraneCuttingPatternDialog::buildRegions() {
    regions_.clear();

    std::unordered_map<int, const gt::model::Element*> membraneById;
    for (int elementId : membraneElementIds_) {
        const auto* element = guiModel_.findElement(elementId);
        if (element != nullptr && gt::model::isMembraneElement(*element) && element->subnodeIds.size() == 3) {
            membraneById.emplace(element->id, element);
        }
    }
    if (membraneById.empty()) {
        return;
    }

    std::unordered_map<QString, std::vector<int>> edgeOwners;
    for (const auto& entry : membraneById) {
        const auto& ids = entry.second->subnodeIds;
        edgeOwners[edgeKey(ids[0], ids[1])].push_back(entry.first);
        edgeOwners[edgeKey(ids[1], ids[2])].push_back(entry.first);
        edgeOwners[edgeKey(ids[2], ids[0])].push_back(entry.first);
    }

    std::unordered_map<int, std::vector<int>> adjacency;
    for (const auto& entry : edgeOwners) {
        const std::vector<int>& owners = entry.second;
        for (int a : owners) {
            for (int b : owners) {
                if (a != b) {
                    adjacency[a].push_back(b);
                }
            }
        }
    }

    std::set<int> visited;
    std::vector<MembraneRegion> regions;
    for (const auto& entry : membraneById) {
        const int startId = entry.first;
        if (visited.find(startId) != visited.end()) {
            continue;
        }
        MembraneRegion region;
        std::queue<int> pending;
        pending.push(startId);
        visited.insert(startId);
        while (!pending.empty()) {
            const int current = pending.front();
            pending.pop();
            region.elementIds.push_back(current);
            for (int next : adjacency[current]) {
                if (visited.insert(next).second) {
                    pending.push(next);
                }
            }
        }
        std::sort(region.elementIds.begin(), region.elementIds.end());
        regions.push_back(std::move(region));
    }

    std::sort(regions.begin(), regions.end(), [](const MembraneRegion& a, const MembraneRegion& b) {
        if (a.elementIds.size() != b.elementIds.size()) {
            return a.elementIds.size() > b.elementIds.size();
        }
        return a.elementIds < b.elementIds;
    });

    for (std::size_t idx = 0; idx < regions.size(); ++idx) {
        regions[idx].name = QStringLiteral("\u819c\u7247 %1\uff08%2 \u4e2a\u819c\u5355\u5143\uff09")
                                .arg(static_cast<int>(idx) + 1)
                                .arg(regions[idx].elementIds.size());
        regions_.push_back(std::move(regions[idx]));
    }
}


void MembraneCuttingPatternDialog::buildUiV2() {
    setWindowTitle(QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"));
    resize(1240, 760);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(12, 12, 12, 12);
    rootLayout->setSpacing(8);

    auto* body = new QWidget(this);
    auto* bodyLayout = new QGridLayout(body);
    bodyLayout->setContentsMargins(0, 0, 0, 0);
    bodyLayout->setHorizontalSpacing(12);
    bodyLayout->setVerticalSpacing(8);
    bodyLayout->setColumnStretch(0, 0);
    bodyLayout->setColumnStretch(1, 1);
    bodyLayout->setRowStretch(0, 1);
    bodyLayout->setRowStretch(1, 0);

    auto* cutLineGroup = new QGroupBox(QCoreApplication::translate("CGCS", "\u88c1\u526a\u7ebf\u521b\u5efa\u4e0e\u7f16\u8f91"), body);
    auto* cutLineLayout = new QVBoxLayout(cutLineGroup);
    cutLineLayout->setContentsMargins(10, 12, 10, 10);
    cutLineLayout->setSpacing(6);

    // 候选膜单元数量信息并入状态栏与裁剪对象下拉项，标签隐藏以压缩高度。
    sourceLabel_ = new QLabel(this);
    sourceLabel_->hide();

    auto* cutLineFormHost = new QWidget(cutLineGroup);
    auto* cutLineForm = new QFormLayout(cutLineFormHost);
    cutLineForm->setContentsMargins(0, 0, 0, 0);
    cutLineForm->setHorizontalSpacing(10);
    cutLineForm->setVerticalSpacing(3);

    regionCombo_ = new QComboBox(cutLineFormHost);
    regionCombo_->setObjectName("cuttingRegion");
    for (std::size_t idx = 0; idx < regions_.size(); ++idx) {
        regionCombo_->addItem(regions_[idx].name, static_cast<int>(idx));
    }
    cutLineForm->addRow(QCoreApplication::translate("CGCS", "\u88c1\u526a\u5bf9\u8c61"), regionCombo_);
    partitionCheck_ = new QCheckBox(QStringLiteral("按索和梁边界分区裁剪"), cutLineFormHost);
    partitionCheck_->setObjectName("partitionByStructure");
    partitionCheck_->setToolTip(QStringLiteral("沿索和启用梁与膜网格的共边生成可编辑的裁剪线，替换自动布幅线。可选线删除或继续手绘。取消勾选移除索梁线，保留手工线。"));
    cutLineForm->addRow(partitionCheck_);

    cuttingLineModeCombo_ = new QComboBox(cutLineFormHost);
    cuttingLineModeCombo_->setObjectName("cuttingLineMode");
    cuttingLineModeCombo_->addItem(QCoreApplication::translate("CGCS", "\u6d4b\u5730\u7ebf"),
                                   static_cast<int>(gt::model::MembraneCuttingLineMode::Geodesic));
    cuttingLineModeCombo_->addItem(QCoreApplication::translate("CGCS", "\u5782\u76f4\u7ebf"),
                                   static_cast<int>(gt::model::MembraneCuttingLineMode::Planar));
    cuttingLineModeCombo_->setCurrentIndex(0);
    cuttingLineModeCombo_->setToolTip(QCoreApplication::translate("CGCS", "\u51b3\u5b9a\u65b0\u624b\u52a8\u88c1\u526a\u7ebf\u548c\u81ea\u52a8\u751f\u6210\u88c1\u526a\u7ebf\u7684\u7c7b\u578b\uff1b\u5df2\u6709\u7ebf\u4fdd\u7559\u521b\u5efa\u65f6\u7684\u7c7b\u578b"));
    cutLineForm->addRow(QCoreApplication::translate("CGCS", "\u88c1\u526a\u7ebf\u7c7b\u578b"), cuttingLineModeCombo_);

    stripWidthSpin_ = new QDoubleSpinBox(cutLineFormHost);
    stripWidthSpin_->setObjectName("cuttingStripWidth");
    stripWidthSpin_->setRange(0.001, 1000000.0);
    stripWidthSpin_->setDecimals(4);
    stripWidthSpin_->setSingleStep(0.1);
    stripWidthSpin_->setValue(2.0);
    stripWidthSpin_->setSuffix(QStringLiteral(" m"));
    stripWidthSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u76f8\u90bb\u88c1\u526a\u7ebf\u7684\u95f4\u8ddd\uff0c\u5373\u6bcf\u5e45\u819c\u6750\u7684\u5bbd\u5ea6"));
    cutLineForm->addRow(QCoreApplication::translate("CGCS", "\u5e03\u5e45\u5bbd\u5ea6"), stripWidthSpin_);

    directionAngleSpin_ = new QDoubleSpinBox(cutLineFormHost);
    directionAngleSpin_->setObjectName("cuttingDirection");
    directionAngleSpin_->setRange(-360.0, 360.0);
    directionAngleSpin_->setDecimals(2);
    directionAngleSpin_->setSingleStep(5.0);
    directionAngleSpin_->setValue(0.0);
    directionAngleSpin_->setSuffix(QStringLiteral(" deg"));
    directionAngleSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u81ea\u52a8\u751f\u6210\u88c1\u526a\u7ebf\u65f6\u7684\u8d70\u5411\u89d2\u5ea6\uff1b\u624b\u52a8\u70b9\u9009\u88c1\u526a\u7ebf\u4e0d\u53d7\u5f71\u54cd"));
    cutLineForm->addRow(QCoreApplication::translate("CGCS", "\u81ea\u52a8\u7ebf\u65b9\u5411\u89d2"), directionAngleSpin_);

    // \u53ef\u9009\u70b9\u5bc6\u5ea6\u5408\u5e76\u4e3a\u4e00\u884c\uff08\u5de6\uff1a\u8f6e\u5ed3\u70b9\u6570\uff0c\u53f3\uff1a\u6bcf\u6761\u7ebf\u4e0a\u7684\u951a\u70b9\u6570\uff09\u3002
    auto* pickCountHost = new QWidget(cutLineFormHost);
    auto* pickCountRow = new QHBoxLayout(pickCountHost);
    pickCountRow->setContentsMargins(0, 0, 0, 0);
    pickCountRow->setSpacing(6);
    boundaryPointCountSpin_ = new QSpinBox(pickCountHost);
    boundaryPointCountSpin_->setObjectName("boundaryPointCount");
    boundaryPointCountSpin_->setKeyboardTracking(false);
    boundaryPointCountSpin_->setRange(8, 256);
    boundaryPointCountSpin_->setSingleStep(4);
    boundaryPointCountSpin_->setValue(56);
    boundaryPointCountSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u5916\u8f6e\u5ed3\u4e0a\u53ef\u70b9\u9009\u7684\u5019\u9009\u70b9\u6570\uff1b\u8d8a\u5927\u8d8a\u5bb9\u6613\u7cbe\u7ec6\u5b9a\u4f4d\u624b\u52a8\u5206\u5272\u7ebf"));
    linePointCountSpin_ = new QSpinBox(pickCountHost);
    linePointCountSpin_->setObjectName("linePointCount");
    linePointCountSpin_->setKeyboardTracking(false);
    linePointCountSpin_->setRange(4, 128);
    linePointCountSpin_->setSingleStep(2);
    linePointCountSpin_->setValue(24);
    linePointCountSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u6bcf\u6761\u88c1\u526a\u7ebf\u4e0a\u81ea\u52a8\u7b49\u5206\u751f\u6210\u7684\u53ef\u9009\u951a\u70b9\u6570"));
    pickCountRow->addWidget(boundaryPointCountSpin_, 1);
    pickCountRow->addWidget(linePointCountSpin_, 1);
    cutLineForm->addRow(QCoreApplication::translate("CGCS", "\u53ef\u9009\u70b9(\u8f6e\u5ed3/\u7ebf)"), pickCountHost);

    cutLineLayout->addWidget(cutLineFormHost);

    auto* cutLineButtonRow = new QHBoxLayout();
    cutLineButtonRow->setContentsMargins(0, 0, 0, 0);
    cutLineButtonRow->setSpacing(6);
    refreshCuttingPreviewButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u751f\u6210/\u66f4\u65b0\u88c1\u526a\u7ebf"), cutLineGroup);
    refreshCuttingPreviewButton_->setToolTip(QCoreApplication::translate("CGCS", "\u5df2\u6709\u624b\u52a8\u7ebf\u65f6\u8ba1\u7b97\u771f\u5b9e\u88c1\u526a\u7ebf\u9884\u89c8\uff1b\u65e0\u7ebf\u65f6\u6309\u7c7b\u578b\u3001\u89d2\u5ea6\u548c\u5e03\u5e45\u5bbd\u5ea6\u81ea\u52a8\u751f\u6210\u88c1\u526a\u7ebf"));
    stageCuttingLinesButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u6682\u5b58\u88c1\u526a\u7ebf"), cutLineGroup);
    stageCuttingLinesButton_->setToolTip(QCoreApplication::translate("CGCS", "\u5c06\u5f53\u524d\u88c1\u526a\u7ebf\u5217\u8868\u548c\u88c1\u526a\u53c2\u6570\u6682\u5b58\u5230\u9879\u76ee\u6570\u636e\uff1b\u4fdd\u5b58\u9879\u76ee\u540e\u53ef\u5728\u4e0b\u6b21\u6253\u5f00\u65f6\u6062\u590d"));
    refreshCuttingPreviewButton_->setObjectName("regenerateCutLines");
    stageCuttingLinesButton_->setObjectName("stageCuttingLines");
    cutLineButtonRow->addWidget(refreshCuttingPreviewButton_, 1);
    cutLineButtonRow->addWidget(stageCuttingLinesButton_);
    cutLineLayout->addLayout(cutLineButtonRow);

    auto* settingsGroup = new QGroupBox(QCoreApplication::translate("CGCS", "\u7f51\u683c\u4e0e\u5c55\u5e73"), body);
    auto* settingsLayout = new QVBoxLayout(settingsGroup);
    settingsLayout->setContentsMargins(10, 12, 10, 10);
    settingsLayout->setSpacing(6);

    auto* settingsFormHost = new QWidget(settingsGroup);
    auto* settingsForm = new QFormLayout(settingsFormHost);
    settingsForm->setContentsMargins(0, 0, 0, 0);
    settingsForm->setHorizontalSpacing(12);
    settingsForm->setVerticalSpacing(4);

    seamAllowanceSpin_ = new QDoubleSpinBox(settingsFormHost);
    seamAllowanceSpin_->setRange(0.0, 10.0);
    seamAllowanceSpin_->setDecimals(4);
    seamAllowanceSpin_->setSingleStep(0.005);
    seamAllowanceSpin_->setValue(0.02);
    seamAllowanceSpin_->setSuffix(QStringLiteral(" m"));
    settingsForm->addRow(QCoreApplication::translate("CGCS", "\u7f1d\u8fb9/\u642d\u63a5\u5bbd\u5ea6"), seamAllowanceSpin_);

    relaxationSpin_ = new QDoubleSpinBox(settingsFormHost);
    relaxationSpin_->setRange(0.0, 1200.0);
    relaxationSpin_->setDecimals(0);
    relaxationSpin_->setSingleStep(20.0);
    relaxationSpin_->setValue(1200.0);
    relaxationSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u5e94\u529b\u76ee\u6807\u5c55\u5e73\u7684\u6700\u5927\u8fed\u4ee3\u6b21\u6570\uff1b\u4e00\u822c\u4fdd\u6301\u9ed8\u8ba4\u5373\u53ef\uff0c\u51cf\u5c0f\u53ef\u52a0\u5feb\u901f\u5ea6\u4f46\u5e94\u529b\u8bef\u5dee\u4f1a\u53d8\u5927"));
    settingsForm->addRow(QCoreApplication::translate("CGCS", "\u6700\u5927\u8fed\u4ee3\u6b21\u6570"), relaxationSpin_);

    seamCouplingRefinementCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "\u8de8\u7247\u7f1d\u957f\u8026\u5408\u7cbe\u4fee"), settingsFormHost);
    seamCouplingRefinementCheck_->setChecked(true);
    seamCouplingRefinementCheck_->setToolTip(QCoreApplication::translate("CGCS", "\u5c55\u5e73\u540e\u628a\u76f8\u90bb\u88c1\u526a\u7247\u653e\u5165\u540c\u4e00\u4e2a LM \u95ee\u9898\uff0c\u5c1d\u8bd5\u964d\u4f4e\u5171\u7f1d\u4e24\u4fa7\u7684 2D \u957f\u5ea6\u5dee\uff1b\u5173\u95ed\u53ef\u52a0\u5feb\u5e76\u4fdd\u7559\u5404\u7247\u72ec\u7acb\u5c55\u5e73\u7ed3\u679c"));
    settingsForm->addRow(QString(), seamCouplingRefinementCheck_);

    settingsLayout->addWidget(settingsFormHost);

    auto* executionRow = new QHBoxLayout();
    executionRow->setContentsMargins(0, 0, 0, 0);
    auto* generateButton = new QPushButton(QCoreApplication::translate("CGCS", "\u5212\u5206\u5e76\u5c55\u5e73"), settingsGroup);
    generateButton->setDefault(true);
    divideButton_ = generateButton;
    divideButton_->setObjectName("generatePattern");
    debugResultsButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u67e5\u770b\u7f51\u683c"), settingsGroup);
    debugResultsButton_->setToolTip(QCoreApplication::translate("CGCS", "\u663e\u793a\u540e\u7eed\u88c1\u526a\u5c55\u5e73\u4f7f\u7528\u7684\u5b9e\u9645\u7f51\u683c\u5212\u5206"));
    debugResultsButton_->setFlat(true);
    executionRow->addWidget(generateButton, 1);
    executionRow->addWidget(debugResultsButton_);
    settingsLayout->addLayout(executionRow);
    settingsLayout->addStretch(1);

    connect(debugResultsButton_, &QPushButton::clicked, this, [this]() {
        runDebugStep(gt::model::MembraneCuttingDebugStep::PanelMeshing);
    });

    auto* previewGroup = new QGroupBox(QCoreApplication::translate("CGCS", "\u9884\u89c8"), body);
    auto* previewLayout = new QVBoxLayout(previewGroup);
    previewLayout->setContentsMargins(10, 12, 10, 10);
    previewLayout->setSpacing(6);
    previewWidget_ = new MembranePatternPreviewWidget(previewGroup);
    previewWidget_->setObjectName("cuttingPreview");
    previewWidget_->setMinimumSize(420, 360);
    previewWidget_->setInteractivePointPickedCallback([this](int pointId) {
        handleInteractivePointPicked(pointId);
    });
    previewLayout->addWidget(previewWidget_, 1);
    auto* previewHintLabel = new QLabel(
        QCoreApplication::translate("CGCS", "\u5de6\u952e\u62d6\u52a8\u65cb\u8f6c \u00b7 \u6eda\u8f6e\u7f29\u653e \u00b7 \u70b9\u51fb\u88c1\u526a\u7ebf\u9009\u4e2d \u00b7 \u4f9d\u6b21\u70b9\u51fb\u4e24\u4e2a\u8f6e\u5ed3\u70b9\u6dfb\u52a0\u65b0\u7ebf"),
        previewGroup);
    previewHintLabel->setStyleSheet(QStringLiteral("QLabel { color: #8a9aa5; font-size: 11px; }"));
    previewLayout->addWidget(previewHintLabel);
    previewHint_ = previewHintLabel;

    auto* linesGroup = new QWidget(cutLineGroup);
    linesGroup->setFixedHeight(116);
    auto* linesLayout = new QHBoxLayout(linesGroup);
    linesLayout->setContentsMargins(0, 0, 0, 0);
    linesLayout->setSpacing(8);

    lineTable_ = new QTableWidget(linesGroup);
    lineTable_->setObjectName("cuttingLineTable");
    lineTable_->setColumnCount(4);
    lineTable_->setHorizontalHeaderLabels({
        QStringLiteral("#"),
        QStringLiteral("\u6765\u6e90"),
        QStringLiteral("\u7c7b\u578b"),
        QStringLiteral("\u957f\u5ea6(m)")
    });
    lineTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    lineTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    lineTable_->verticalHeader()->setVisible(false);
    lineTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    lineTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    lineTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    lineTable_->verticalHeader()->setDefaultSectionSize(27);
    lineTable_->setMinimumHeight(116);
    lineTable_->setMaximumHeight(116);
    lineTable_->setToolTip(QCoreApplication::translate("CGCS", "\u5f53\u524d\u5168\u90e8\u88c1\u526a\u7ebf\uff1b\u5728\u8fd9\u91cc\u6216\u9884\u89c8\u56fe\u4e2d\u70b9\u51fb\u9009\u4e2d\u540e\u53ef\u5220\u9664/\u590d\u5236/\u5e73\u79fb/\u65cb\u8f6c"));
    linesLayout->addWidget(lineTable_, 1);

    // \u64cd\u4f5c\u533a\u5b9a\u5bbd\uff0c\u628a\u5bbd\u5ea6\u7559\u7ed9\u8868\u683c\u3002
    auto* lineOpsHost = new QWidget(linesGroup);
    lineOpsHost->setFixedWidth(148);
    lineOpsHost->setFixedHeight(116);
    auto* lineOpsGrid = new QGridLayout(lineOpsHost);
    lineOpsGrid->setContentsMargins(0, 0, 0, 0);
    lineOpsGrid->setHorizontalSpacing(6);
    lineOpsGrid->setVerticalSpacing(3);
    deleteLineButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u5220\u9664"), lineOpsHost);
    copyLineButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u590d\u5236"), lineOpsHost);
    copyLineButton_->setToolTip(QCoreApplication::translate("CGCS", "\u590d\u5236\u9009\u4e2d\u7ebf\u5e76\u6309\u201c\u5e73\u79fb\u201d\u8ddd\u79bb\u504f\u79fb\u653e\u7f6e"));
    deleteLineButton_->setObjectName("deleteCuttingLine");
    deleteLineButton_->setToolTip(QStringLiteral("选中表格行或按住 Ctrl 单击裁剪线，再点击删除或按 Delete"));
    copyLineButton_->setObjectName("copyCuttingLine");
    lineOpsGrid->addWidget(deleteLineButton_, 0, 0);
    lineOpsGrid->addWidget(copyLineButton_, 0, 1);

    translateOffsetSpin_ = new QDoubleSpinBox(lineOpsHost);
    translateOffsetSpin_->setObjectName("cuttingTranslateOffset");
    translateOffsetSpin_->setRange(-1000000.0, 1000000.0);
    translateOffsetSpin_->setDecimals(3);
    translateOffsetSpin_->setSingleStep(0.1);
    translateOffsetSpin_->setValue(0.5);
    translateOffsetSpin_->setSuffix(QStringLiteral(" m"));
    translateOffsetSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u6cbf\u88c1\u526a\u7ebf\u6cd5\u5411\u7684\u5e73\u79fb\u8ddd\u79bb\uff0c\u6b63\u8d1f\u51b3\u5b9a\u65b9\u5411"));
    translateLineButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u5e73\u79fb"), lineOpsHost);
    translateLineButton_->setObjectName("translateCuttingLine");
    lineOpsGrid->addWidget(translateOffsetSpin_, 1, 0);
    lineOpsGrid->addWidget(translateLineButton_, 1, 1);

    rotateAngleSpin_ = new QDoubleSpinBox(lineOpsHost);
    rotateAngleSpin_->setObjectName("cuttingRotateAngle");
    rotateAngleSpin_->setRange(-180.0, 180.0);
    rotateAngleSpin_->setDecimals(1);
    rotateAngleSpin_->setSingleStep(5.0);
    rotateAngleSpin_->setValue(15.0);
    rotateAngleSpin_->setSuffix(QStringLiteral(" \u00b0"));
    rotateAngleSpin_->setToolTip(QCoreApplication::translate("CGCS", "\u7ed5\u88c1\u526a\u7ebf\u4e2d\u70b9\u7684\u65cb\u8f6c\u89d2\u5ea6\uff0c\u9006\u65f6\u9488\u4e3a\u6b63"));
    rotateLineButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u65cb\u8f6c"), lineOpsHost);
    rotateLineButton_->setObjectName("rotateCuttingLine");
    lineOpsGrid->addWidget(rotateAngleSpin_, 2, 0);
    lineOpsGrid->addWidget(rotateLineButton_, 2, 1);

    undoManualLineButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u64a4\u9500"), lineOpsHost);
    undoManualLineButton_->setToolTip(QCoreApplication::translate("CGCS", "\u79fb\u9664\u5217\u8868\u4e2d\u6700\u540e\u4e00\u6761\u88c1\u526a\u7ebf"));
    clearManualLinesButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u6e05\u7a7a"), lineOpsHost);
    clearManualLinesButton_->setToolTip(QCoreApplication::translate("CGCS", "\u79fb\u9664\u5217\u8868\u4e2d\u5168\u90e8\u88c1\u526a\u7ebf\uff08\u5305\u542b\u81ea\u52a8\u751f\u6210\u7684\u7ebf\uff09"));
    undoManualLineButton_->setObjectName("undoCuttingLine");
    clearManualLinesButton_->setObjectName("clearCuttingLines");
    lineOpsGrid->addWidget(undoManualLineButton_, 3, 0);
    lineOpsGrid->addWidget(clearManualLinesButton_, 3, 1);
    lineOpsGrid->setColumnStretch(0, 3);
    lineOpsGrid->setColumnStretch(1, 2);
    linesLayout->addWidget(lineOpsHost);
    cutLineLayout->addWidget(linesGroup, 0);

    auto* resultGroup = new QGroupBox(QCoreApplication::translate("CGCS", "\u7ed3\u679c\u6982\u89c8"), body);
    auto* resultLayout = new QVBoxLayout(resultGroup);
    resultLayout->setContentsMargins(10, 12, 10, 10);
    resultLayout->setSpacing(6);
    panelTable_ = new QTableWidget(resultGroup);
    panelTable_->setRowCount(1);
    panelTable_->setColumnCount(0);
    panelTable_->setVerticalHeaderLabels({
        QStringLiteral("\u9762\u79ef\u8bef\u5dee(\u2030)")
    });
    panelTable_->setToolTip(QCoreApplication::translate("CGCS", "\u7b80\u7565\u663e\u793a\u88c1\u526a\u7247\u9762\u79ef\u8bef\u5dee\uff1b\u70b9\u51fb\u201c\u8be6\u7ec6\u7ed3\u679c\u201d\u67e5\u770b\u5b8c\u6574\u8bef\u5dee\u548c\u5e94\u529b\u8303\u56f4"));
    panelTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Fixed);
    panelTable_->horizontalHeader()->setDefaultSectionSize(92);
    panelTable_->verticalHeader()->setVisible(true);
    panelTable_->verticalHeader()->setSectionResizeMode(QHeaderView::Fixed);
    panelTable_->verticalHeader()->setDefaultSectionSize(28);
    panelTable_->verticalHeader()->setMinimumWidth(108);
    panelTable_->setSelectionBehavior(QAbstractItemView::SelectColumns);
    panelTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    panelTable_->setHorizontalScrollMode(QAbstractItemView::ScrollPerPixel);
    panelTable_->setHorizontalScrollBarPolicy(Qt::ScrollBarAsNeeded);
    panelTable_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    panelTable_->setMinimumHeight(72);
    panelTable_->setMaximumHeight(84);
    resultLayout->addWidget(panelTable_, 0);

    auto* resultButtonRow = new QHBoxLayout();
    resultButtonRow->setContentsMargins(0, 0, 0, 0);
    detailResultsButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u8be6\u7ec6\u7ed3\u679c"), resultGroup);
    detailResultsButton_->setEnabled(false);
    cutBackModelButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u751f\u6210\u56de\u4ee3\u6a21\u578b"), resultGroup);
    cutBackModelButton_->setEnabled(false);
    cutBackModelButton_->setText(QStringLiteral("回代与平衡校核…"));
    cutBackModelButton_->setObjectName("cutBackReviewButton");
    cutBackModelButton_->setToolTip(QCoreApplication::translate("CGCS", "\u628a\u88c1\u526a\u7247\u91cd\u65b0\u88c5\u914d\u4e3a\u53ef\u6c42\u89e3\u7684\u8bbe\u8ba1\u6a21\u578b\uff0c\u9a8c\u8bc1\u56de\u4ee3\u5e73\u8861"));
    exportDxfButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u5bfc\u51fa\u65bd\u5de5\u56fe DXF"), resultGroup);
    exportDxfButton_->setToolTip(QStringLiteral("\u5bfc\u51fa 1:1 \u88c1\u526a\u65bd\u5de5\u56fe\uff1a\u88c1\u526a\u7ebf/\u51c0\u7ebf\u5206\u5c42\u3001\u7f1d\u8fb9\u4e0e\u8fb9\u754c\u5916\u653e\u3001\u5bf9\u4f4d\u6807\u8bb0\u3001"
                                                "\u5c3a\u5bf8\u3001\u89d2\u70b9\u5750\u6807\u3001\u660e\u7ec6\u8868\u3001\u5e03\u7247\u7d22\u5f15\u56fe\u4e0e\u56fe\u6846\u6807\u9898\u680f"));
    exportCsvButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u5bfc\u51fa CSV"), resultGroup);
    exportDxfButton_->setEnabled(false);
    exportCsvButton_->setEnabled(false);
    resultButtonRow->addWidget(detailResultsButton_);
    resultButtonRow->addWidget(cutBackModelButton_);
    resultLayout->addLayout(resultButtonRow);
    auto* exportButtonRow = new QHBoxLayout();
    exportButtonRow->setContentsMargins(0, 0, 0, 0);
    exportButtonRow->addWidget(exportDxfButton_, 1);
    exportButtonRow->addWidget(exportCsvButton_);
    resultLayout->addLayout(exportButtonRow);

    auto* leftPanel = new QWidget(body);
    leftPanel->setMinimumWidth(360);
    leftPanel->setMaximumWidth(390);
    auto* leftLayout = new QVBoxLayout(leftPanel);
    leftLayout->setContentsMargins(0, 0, 0, 0);
    leftLayout->setSpacing(10);
    leftLayout->addWidget(cutLineGroup, 0);
    leftLayout->addWidget(settingsGroup, 0);
    leftLayout->addWidget(resultGroup, 0);
    leftLayout->addStretch(1);

    auto* scroll = new QScrollArea(body);
    scroll->setFrameShape(QFrame::NoFrame);
    scroll->setMinimumWidth(398);
    scroll->setMaximumWidth(416);
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setWidget(leftPanel);
    bodyLayout->addWidget(scroll, 0, 0);
    bodyLayout->setColumnStretch(1, 1);
    bodyLayout->addWidget(previewGroup, 0, 1);
    rootLayout->addWidget(body, 1);

    statusLabel_ = new QLabel(this);
    statusLabel_->setObjectName("cuttingStatus");
    statusLabel_->setTextFormat(Qt::PlainText);
    statusLabel_->setWordWrap(true);
    statusLabel_->setMinimumHeight(34);
    statusLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    auto* closeRow = new QHBoxLayout();
    closeRow->setContentsMargins(0, 0, 0, 0);
    closeRow->addWidget(statusLabel_, 1);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), this);
    closeButton->setAutoDefault(false);
    closeRow->addWidget(closeButton, 0, Qt::AlignRight);
    rootLayout->addLayout(closeRow);

    auto invalidateCuttingLines = [this]() {
        markCuttingSettingsModified();
        if (partitionCheck_->isChecked()) return;
        manualLineSeeds_.clear();
        lineSeedAutoFlags_.clear();
        lineListEdited_ = false;
        selectedInteractivePointId_ = 0;
        firstLightweightLineSeedIndex_ = 0;
        refreshCuttingPreview();
        setStatusText(QCoreApplication::translate("CGCS", "\u88c1\u526a\u7ebf\u53c2\u6570\u5df2\u4fee\u6539\uff0c\u70b9\u51fb\u201c\u751f\u6210/\u66f4\u65b0\u88c1\u526a\u7ebf\u201d\u540e\u518d\u5212\u5206\u3002"));
    };
    auto invalidateGeneratedResult = [this]() {
        markCuttingSettingsModified();
        clearGeneratedResult();
        setStatusText(QCoreApplication::translate("CGCS", "\u7f51\u683c\u6216\u5c55\u5e73\u53c2\u6570\u5df2\u4fee\u6539\uff0c\u9700\u8981\u91cd\u65b0\u201c\u5212\u5206\u5e76\u5c55\u5e73\u201d\u3002"));
    };

    connect(refreshCuttingPreviewButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::regenerateCutLines);
    connect(stageCuttingLinesButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::stageCuttingSettings);
    connect(generateButton, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::generatePattern);
    connect(cutBackModelButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::generateCutBackDraftModel);
    connect(undoManualLineButton_, &QPushButton::clicked, this, [this]() {
        if (!manualLineSeeds_.empty()) {
            markCuttingSettingsModified();
            manualLineSeeds_.pop_back();
            lineSeedAutoFlags_.pop_back();
            lineListEdited_ = true;
            firstLightweightLineSeedIndex_ =
                std::min(firstLightweightLineSeedIndex_, static_cast<int>(manualLineSeeds_.size()));
        }
        selectedInteractivePointId_ = 0;
        lineTable_->clearSelection();
        refreshCuttingPreview();
    });
    connect(clearManualLinesButton_, &QPushButton::clicked, this, [this]() {
        markCuttingSettingsModified();
        manualLineSeeds_.clear();
        lineSeedAutoFlags_.clear();
        lineListEdited_ = false;
        selectedInteractivePointId_ = 0;
        firstLightweightLineSeedIndex_ = 0;
        refreshCuttingPreview();
    });
    connect(regionCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, &MembraneCuttingPatternDialog::handleRegionChanged);
    connect(partitionCheck_, &QCheckBox::toggled, this, [this](bool enabled) {
        markCuttingSettingsModified();
        setStructuralCutLines(enabled);
        refreshCuttingPreview();
    });
    connect(cuttingLineModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged),
            this, [this]() {
                markCuttingSettingsModified();
                if (partitionCheck_->isChecked()) return;
                if (!lineListEdited_ && !manualLineSeeds_.empty()) {
                    manualLineSeeds_.clear();
                    lineSeedAutoFlags_.clear();
                    selectedInteractivePointId_ = 0;
                    firstLightweightLineSeedIndex_ = 0;
                    refreshCuttingPreview();
                    setStatusText(QCoreApplication::translate("CGCS", "\u88c1\u526a\u7ebf\u7c7b\u578b\u5df2\u4fee\u6539\uff0c\u70b9\u51fb\u201c\u751f\u6210/\u66f4\u65b0\u88c1\u526a\u7ebf\u201d\u91cd\u65b0\u81ea\u52a8\u751f\u6210\u3002"));
                    return;
                }
                updateWorkflowState();
            });
    connect(boundaryPointCountSpin_, qOverload<int>(&QSpinBox::valueChanged),
            this, &MembraneCuttingPatternDialog::refreshControlPoints);
    connect(linePointCountSpin_, qOverload<int>(&QSpinBox::valueChanged),
            this, &MembraneCuttingPatternDialog::refreshControlPoints);
    connect(stripWidthSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, invalidateCuttingLines);
    connect(directionAngleSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, invalidateCuttingLines);
    connect(lineTable_, &QTableWidget::itemSelectionChanged,
            this, &MembraneCuttingPatternDialog::handleLineSelectionChanged);
    connect(deleteLineButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::deleteSelectedLine);
    for (QWidget* host : {static_cast<QWidget*>(lineTable_), static_cast<QWidget*>(previewWidget_)}) {
        auto* shortcut = new QShortcut(QKeySequence(Qt::Key_Delete), host);
        shortcut->setContext(Qt::WidgetWithChildrenShortcut);
        connect(shortcut, &QShortcut::activated, this, &MembraneCuttingPatternDialog::deleteSelectedLine);
    }
    connect(copyLineButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::copySelectedLine);
    connect(translateLineButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::translateSelectedLine);
    connect(rotateLineButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::rotateSelectedLine);
    previewWidget_->setLinePickedCallback([this](int seedIndex) {
        handleLinePicked(seedIndex);
    });
    connect(seamAllowanceSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, [this](double v) {
        markCuttingSettingsModified();
        if (hasGeneratedResult_) result_.seamAllowance = v;
    });
    connect(relaxationSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, invalidateGeneratedResult);
    connect(seamCouplingRefinementCheck_, &QCheckBox::toggled,
            this, invalidateGeneratedResult);
    connect(detailResultsButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::showDetailedResults);
    connect(exportDxfButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::exportDxf);
    connect(exportCsvButton_, &QPushButton::clicked, this, &MembraneCuttingPatternDialog::exportCsv);
    connect(closeButton, &QPushButton::clicked, this, &QDialog::reject);

    sourceLabel_->setText(QCoreApplication::translate("CGCS", "\u5019\u9009\u819c\u5355\u5143\uff1a%1 \u4e2a\uff0c\u81ea\u52a8\u8bc6\u522b\u819c\u7247\uff1a%2 \u4e2a")
                              .arg(membraneElementIds_.size())
                              .arg(regions_.size()));
    setStatusText(QCoreApplication::translate("CGCS", "\u7b2c 1 \u6b65\uff1a\u70b9\u51fb\u201c\u751f\u6210/\u66f4\u65b0\u88c1\u526a\u7ebf\u201d\u9884\u89c8\uff1b\u7b2c 2 \u6b65\uff1a\u5212\u5206\u5e76\u5c55\u5e73\uff1b\u7b2c 3 \u6b65\uff1a\u5bfc\u51fa\u6216\u751f\u6210\u56de\u4ee3\u6a21\u578b\u3002"));
    updateWorkflowState();
}


std::vector<int> MembraneCuttingPatternDialog::activeMembraneElementIds() const {
    if (regions_.empty()) {
        return {};
    }
    int regionIndex = regionCombo_ != nullptr ? regionCombo_->currentData().toInt() : 0;
    if (regionIndex < 0 || static_cast<std::size_t>(regionIndex) >= regions_.size()) {
        regionIndex = 0;
    }
    return regions_[static_cast<std::size_t>(regionIndex)].elementIds;
}

void MembraneCuttingPatternDialog::setStructuralCutLines(bool enabled) {
    // The switch controls which automatic source is used. After materialization
    // the list owns the geometry, including deletions and manually added cuts.
    std::vector<gt::model::MembraneCuttingManualLineSeed> lines;
    const auto ids = activeMembraneElementIds();
    if (enabled && !ids.empty()) {
        const auto options = currentOptions();
        QString error;
        bool ok = false;
        runBusy(QStringLiteral("正在生成索梁裁剪线…"), [&] {
            ok = gt::model::MembraneCuttingPatternService::materializeAutoCutLineSeeds(
                guiModel_, ids, options, &lines, &error);
        });
        if (!ok) {
            const QSignalBlocker blocker(partitionCheck_);
            partitionCheck_->setChecked(false);
            QMessageBox::warning(this, QStringLiteral("膜结构裁剪"),
                                 error.isEmpty() ? QStringLiteral("无法生成索梁裁剪线。") : error);
            return;
        }
    }

    std::vector<bool> flags(lines.size(), true);
    for (std::size_t i = 0; i < manualLineSeeds_.size(); ++i) {
        const auto& line = manualLineSeeds_[i];
        if (!line.structuralSubnodes.empty() || (enabled && lineSeedAutoFlags_[i])) continue;
        lines.push_back(line);
        flags.push_back(lineSeedAutoFlags_[i]);
    }
    manualLineSeeds_ = std::move(lines);
    lineSeedAutoFlags_ = std::move(flags);
    lineListEdited_ = std::find(lineSeedAutoFlags_.begin(), lineSeedAutoFlags_.end(), false) != lineSeedAutoFlags_.end();
    firstLightweightLineSeedIndex_ = static_cast<int>(manualLineSeeds_.size());
    selectedInteractivePointId_ = 0;
    lineTable_->clearSelection();
}

void MembraneCuttingPatternDialog::refreshControlPoints() {
    // Older projects can still contain endpoints addressed by a control point
    // number. Freeze those UVs before changing the sampling density.
    for (const auto& line : lastInteractivePreview_.manualLines) {
        if (line.seedIndex < 0 || static_cast<std::size_t>(line.seedIndex) >= manualLineSeeds_.size()
            || line.controlPoints.size() < 2) continue;
        auto& seed = manualLineSeeds_[line.seedIndex];
        if (seed.hasUv) continue;
        seed.startU = line.controlPoints.front().u;
        seed.startV = line.controlPoints.front().v;
        seed.endU = line.controlPoints.back().u;
        seed.endV = line.controlPoints.back().v;
        seed.hasUv = true;
    }
    markCuttingSettingsModified();
    selectedInteractivePointId_ = 0;
    refreshCuttingPreview();
}

void MembraneCuttingPatternDialog::applyEstimatedParameters() {
    const std::vector<int> targetIds = activeMembraneElementIds();
    if (targetIds.empty()) {
        return;
    }
    const double fallbackStripWidth = stripWidthSpin_ != nullptr ? stripWidthSpin_->value() : 2.0;
    const gt::model::MembraneCuttingPatternEstimate estimate =
        gt::model::MembraneCuttingPatternService::estimateDefaultOptions(guiModel_, targetIds, fallbackStripWidth);

    if (directionAngleSpin_ != nullptr) {
        const QSignalBlocker blocker(directionAngleSpin_);
        directionAngleSpin_->setValue(estimate.options.directionAngle * 180.0 / 3.14159265358979323846);
    }
    // 网格相对条宽过粗时估算会抬高条宽（裁剪线只能沿网格边走）。
    if (stripWidthSpin_ != nullptr && estimate.options.stripWidth > fallbackStripWidth + 1.0e-9) {
        const QSignalBlocker blocker(stripWidthSpin_);
        stripWidthSpin_->setValue(estimate.options.stripWidth);
        setStatusText(QStringLiteral("膜网格较粗（平均边长 %1 m），条宽已调到 %2 m；"
                                     "要按卷材幅宽裁剪请先细化膜网格。")
                          .arg(estimate.meanEdgeLength, 0, 'f', 2)
                          .arg(estimate.options.stripWidth, 0, 'f', 2));
    }
}

void MembraneCuttingPatternDialog::applySavedCuttingSettings(const QJsonObject& settings) {
    if (settings.isEmpty()) {
        return;
    }
    drawingExportSettings_ = settings.value(QStringLiteral("drawingExport")).toObject();

    const std::vector<int> savedIds =
        sortedUniqueVector(intVectorFromJsonArray(settings.value(QStringLiteral("targetMembraneElementIds"))));
    if (!savedIds.empty() && regionCombo_ != nullptr) {
        for (int index = 0; index < static_cast<int>(regions_.size()); ++index) {
            if (sortedUniqueVector(regions_[static_cast<std::size_t>(index)].elementIds) == savedIds) {
                const QSignalBlocker blocker(regionCombo_);
                regionCombo_->setCurrentIndex(index);
                break;
            }
        }
    }

    if (settings.contains("byRegion")) settingsByRegion_ = settings.value("byRegion").toObject();
    const auto key = geometryKey();
    const bool sameIds = !savedIds.empty() && savedIds == sortedUniqueVector(activeMembraneElementIds());
    const bool sameGeometry = !settings.contains("geometryKey") || key == settings.value("geometryKey").toString();
    const auto active = (sameIds && sameGeometry) ? settings : settingsByRegion_.value(key).toObject();
    if (active.isEmpty()) return;
    const QJsonObject patternObject = active.value(QStringLiteral("patternOptions")).toObject();
    {
        const QSignalBlocker block(partitionCheck_);
        partitionCheck_->setChecked(patternObject.value("partitionByStructure").toBool());
    }
    if (!patternObject.isEmpty()) {
        if (cuttingLineModeCombo_ != nullptr) {
            const QSignalBlocker blocker(cuttingLineModeCombo_);
            const gt::model::MembraneCuttingLineMode savedMode =
                lineModeFromValue(patternObject.value(QStringLiteral("lineMode"))
                                      .toInt(lineModeValue(currentOptions().lineMode)));
            setComboToLineMode(cuttingLineModeCombo_,
                               savedMode == gt::model::MembraneCuttingLineMode::Planar
                                   ? gt::model::MembraneCuttingLineMode::Planar
                                   : gt::model::MembraneCuttingLineMode::Geodesic);
        }
        if (stripWidthSpin_ != nullptr) {
            const QSignalBlocker blocker(stripWidthSpin_);
            stripWidthSpin_->setValue(patternObject.value(QStringLiteral("stripWidth"))
                                          .toDouble(stripWidthSpin_->value()));
        }
        if (directionAngleSpin_ != nullptr) {
            const QSignalBlocker blocker(directionAngleSpin_);
            const double angleRad = patternObject.value(QStringLiteral("directionAngle"))
                                        .toDouble(directionAngleSpin_->value()
                                                  * 3.14159265358979323846 / 180.0);
            directionAngleSpin_->setValue(angleRad * 180.0 / 3.14159265358979323846);
        }
        if (seamAllowanceSpin_ != nullptr) {
            const QSignalBlocker blocker(seamAllowanceSpin_);
            seamAllowanceSpin_->setValue(patternObject.value(QStringLiteral("seamAllowance"))
                                             .toDouble(seamAllowanceSpin_->value()));
        }
        if (relaxationSpin_ != nullptr) {
            const QSignalBlocker blocker(relaxationSpin_);
            relaxationSpin_->setValue(patternObject.value(QStringLiteral("relaxationIterations"))
                                          .toDouble(relaxationSpin_->value()));
        }
        if (seamCouplingRefinementCheck_ != nullptr) {
            const QSignalBlocker blocker(seamCouplingRefinementCheck_);
            seamCouplingRefinementCheck_->setChecked(
                patternObject.value(QStringLiteral("enableSeamCouplingRefinement"))
                    .toBool(seamCouplingRefinementCheck_->isChecked()));
        }
    }

    const QJsonObject interactiveObject = active.value(QStringLiteral("interactiveOptions")).toObject();
    if (boundaryPointCountSpin_ != nullptr) {
        const QSignalBlocker blocker(boundaryPointCountSpin_);
        boundaryPointCountSpin_->setValue(interactiveObject.value(QStringLiteral("boundaryPointCount"))
                                              .toInt(boundaryPointCountSpin_->value()));
    }
    if (linePointCountSpin_ != nullptr) {
        const QSignalBlocker blocker(linePointCountSpin_);
        linePointCountSpin_->setValue(interactiveObject.value(QStringLiteral("linePointCount"))
                                          .toInt(linePointCountSpin_->value()));
    }

    manualLineSeeds_.clear();
    lineSeedAutoFlags_.clear();
    const QJsonArray lines = interactiveObject.value(QStringLiteral("manualLines")).toArray();
    manualLineSeeds_.reserve(static_cast<std::size_t>(lines.size()));
    lineSeedAutoFlags_.reserve(static_cast<std::size_t>(lines.size()));
    for (const QJsonValue& value : lines) {
        const QJsonObject line = value.toObject();
        gt::model::MembraneCuttingManualLineSeed seed;
        seed.startPointId = line.value(QStringLiteral("startPointId")).toInt(0);
        seed.endPointId = line.value(QStringLiteral("endPointId")).toInt(0);
        seed.lineMode = lineModeFromValue(line.value(QStringLiteral("lineMode"))
                                              .toInt(lineModeValue(gt::model::MembraneCuttingLineMode::Geodesic)));
        seed.hasUv = line.value(QStringLiteral("hasUv")).toBool(false);
        seed.startU = line.value(QStringLiteral("startU")).toDouble(0.0);
        seed.startV = line.value(QStringLiteral("startV")).toDouble(0.0);
        seed.endU = line.value(QStringLiteral("endU")).toDouble(0.0);
        seed.endV = line.value(QStringLiteral("endV")).toDouble(0.0);
        seed.startOnBoundary = line.value(QStringLiteral("startOnBoundary")).toBool(true);
        seed.endOnBoundary = line.value(QStringLiteral("endOnBoundary")).toBool(true);
        seed.structuralSubnodes = intVectorFromJsonArray(line.value(QStringLiteral("structuralSubnodes")));
        if (seed.structuralSubnodes.empty() && !seed.hasUv && seed.startPointId <= 0 && seed.endPointId <= 0) {
            continue;
        }
        manualLineSeeds_.push_back(seed);
        lineSeedAutoFlags_.push_back(!seed.structuralSubnodes.empty() || line.value(QStringLiteral("autoGenerated")).toBool());
    }
    lineListEdited_ = interactiveObject.value(QStringLiteral("lineListEdited")).toBool(!manualLineSeeds_.empty());
    firstLightweightLineSeedIndex_ = static_cast<int>(manualLineSeeds_.size());
    selectedInteractivePointId_ = 0;
    if (lineTable_ != nullptr) {
        lineTable_->clearSelection();
    }
    // Older projects stored a switch and the separate, inactive list of hand-drawn cuts.
    if (partitionCheck_->isChecked() && !interactiveObject.value("structuralLinesMaterialized").toBool()) {
        setStructuralCutLines(true);
    }
}

gt::model::MembraneCuttingInteractiveOptions MembraneCuttingPatternDialog::currentInteractiveOptions() const {
    gt::model::MembraneCuttingInteractiveOptions options;
    if (cuttingLineModeCombo_ != nullptr) {
        const int modeValue = cuttingLineModeCombo_->currentData().toInt();
        options.lineMode = lineModeFromValue(modeValue);
    }
    const double angleDeg = directionAngleSpin_ != nullptr ? directionAngleSpin_->value() : 0.0;
    options.directionAngle = angleDeg * 3.14159265358979323846 / 180.0;
    options.boundaryPointCount =
        boundaryPointCountSpin_ != nullptr ? boundaryPointCountSpin_->value() : options.boundaryPointCount;
    options.linePointCount =
        linePointCountSpin_ != nullptr ? linePointCountSpin_->value() : options.linePointCount;
    options.manualLines = manualLineSeeds_;
    return options;
}

gt::model::MembraneCuttingPatternOptions MembraneCuttingPatternDialog::currentOptions() const {
    gt::model::MembraneCuttingPatternOptions options;
    if (cuttingLineModeCombo_ != nullptr) {
        const int modeValue = cuttingLineModeCombo_->currentData().toInt();
        options.lineMode = lineModeFromValue(modeValue);
    }
    options.partitionByStructure = partitionCheck_->isChecked();
    options.stripWidth = stripWidthSpin_ != nullptr ? stripWidthSpin_->value() : options.stripWidth;
    const double angleDeg = directionAngleSpin_ != nullptr ? directionAngleSpin_->value() : 0.0;
    options.directionAngle = angleDeg * 3.14159265358979323846 / 180.0;
    options.seamAllowance = seamAllowanceSpin_ != nullptr ? seamAllowanceSpin_->value() : 0.0;
    options.relaxationIterations =
        relaxationSpin_ != nullptr ? static_cast<int>(std::lround(relaxationSpin_->value())) : 1200;
    options.enableSeamCouplingRefinement =
        seamCouplingRefinementCheck_ != nullptr
            ? seamCouplingRefinementCheck_->isChecked()
            : options.enableSeamCouplingRefinement;
    return options;
}

void MembraneCuttingPatternDialog::clearGeneratedResult() {
    result_ = gt::model::MembraneCuttingPatternResult{};
    cutBackDraftModel_.reset();
    cutBackSummary_ = gt::model::MembraneCuttingCutBackModelSummary{};
    hasGeneratedResult_ = false;
    if (previewWidget_ != nullptr) {
        previewWidget_->clearResult();
    }
    if (panelTable_ != nullptr) {
        panelTable_->setColumnCount(0);
        panelTable_->setRowCount(1);
        panelTable_->setVerticalHeaderLabels({
            QStringLiteral("\u9762\u79ef\u8bef\u5dee(\u2030)")
        });
    }
    updateWorkflowState();
}


void MembraneCuttingPatternDialog::runBusy(const QString& text, const std::function<void()>& work) {
    QProgressDialog monitor(text, QString(), 0, 0, this);
    monitor.setWindowTitle(QCoreApplication::translate("CGCS", "膜结构裁剪"));
    monitor.setCancelButton(nullptr);
    // 关掉 QProgressDialog 自带的定时弹出，由下面的单次定时器决定：快的计算不闪窗。
    monitor.setMinimumDuration(std::numeric_limits<int>::max());
    monitor.setWindowModality(Qt::WindowModal);
    QTimer::singleShot(400, &monitor, &QProgressDialog::show);

    QEventLoop waitLoop;
    QThread* worker = QThread::create([&work]() {
        // 异常逃出 QThread::create 的 lambda 会 std::terminate；work 自己负责记录错误。
        try {
            work();
        } catch (...) {
        }
    });
    connect(worker, &QThread::finished, &waitLoop, &QEventLoop::quit);
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    worker->start();
    waitLoop.exec(QEventLoop::ExcludeUserInputEvents);
    QApplication::restoreOverrideCursor();
}

void MembraneCuttingPatternDialog::refreshCuttingPreview() {
    const auto targetIds = activeMembraneElementIds();
    cutLinePreviewValid_ = false;
    clearGeneratedResult();
    firstLightweightLineSeedIndex_ = std::clamp(firstLightweightLineSeedIndex_, 0,
                                                static_cast<int>(manualLineSeeds_.size()));
    const int lightweightStart = firstLightweightLineSeedIndex_;
    const bool lightweight = lightweightStart < static_cast<int>(manualLineSeeds_.size());
    const auto options = currentInteractiveOptions();
    auto cache = interactivePreviewCache_;
    gt::model::MembraneCuttingInteractivePreview preview;
    QString error;
    bool ok = false;
    if (!targetIds.empty()) {
        const auto build = [&] {
            ok = gt::model::MembraneCuttingPatternService::buildInteractivePreview(
                guiModel_, targetIds, options, &preview, &error, lightweight, lightweightStart, &cache);
        };
        // Avoid a nested event loop during construction of the initial uncut view.
        if (options.manualLines.empty()) build();
        else runBusy(QStringLiteral("正在计算裁剪线…"), build);
    }
    if (!ok) {
        interactivePreviewCache_ = {};
        lastInteractivePreview_ = {};
        selectedInteractivePointId_ = 0;
        previewWidget_->clearCuttingPreview();
        refreshLineTable(lastInteractivePreview_);
        updateWorkflowState();
        setStatusText(error.isEmpty() ? QStringLiteral("无法预览裁剪线，请检查裁剪对象及线列表。") : error);
        return;
    }

    // Use the same fitted frame and the same editable lines for drawing and
    // picking. Regenerating a second set of partition edges would resurrect cuts.
    interactivePreviewCache_ = std::move(cache);
    lastInteractivePreview_ = std::move(preview);
    gt::model::MembraneCuttingPatternPreview base;
    base.sourceMembraneElementIds = targetIds;
    base.origin = lastInteractivePreview_.origin;
    base.axisU = lastInteractivePreview_.axisU;
    base.axisV = lastInteractivePreview_.axisV;
    base.axisN = lastInteractivePreview_.axisN;
    previewWidget_->setCuttingPreview(guiModel_, targetIds, base);
    previewWidget_->setHideLineInteriorControlPoints(false);
    previewWidget_->setInteractivePreview(lastInteractivePreview_, selectedInteractivePointId_);
    refreshLineTable(lastInteractivePreview_);
    cutLinePreviewValid_ = lastInteractivePreview_.manualLines.size() == manualLineSeeds_.size();
    updateWorkflowState();
    if (!cutLinePreviewValid_) {
        setStatusText(QStringLiteral("部分裁剪线无效。请删除列表中标为无效的线，再重新添加。"));
        return;
    }

    const int automatic = static_cast<int>(std::count(lineSeedAutoFlags_.begin(), lineSeedAutoFlags_.end(), true));
    QString status = QStringLiteral("共 %1 条裁剪线（%2 %3，手动 %4）。")
                         .arg(manualLineSeeds_.size())
                         .arg(partitionCheck_->isChecked() ? QStringLiteral("索梁") : QStringLiteral("自动"))
                         .arg(automatic).arg(manualLineSeeds_.size() - automatic);
    if (manualLineSeeds_.empty()) {
        status = QStringLiteral("当前无裁剪线，可直接整片展平，也可点击两点手动添加。");
    } else if (lightweight) {
        status += QStringLiteral("新线暂以直线显示，点击“更新裁剪线”计算实际路径。");
    } else {
        status += QStringLiteral("可选线删除或点击两点继续添加，确认后点击“划分并展平”。");
    }
    setStatusText(status, QStringLiteral("新线类型 %1，膜单元 %2 个。按住 Ctrl 单击只选线。")
                              .arg(lineModeLabel(options.lineMode)).arg(targetIds.size()));
}

void MembraneCuttingPatternDialog::updatePartitionMode() {
    const bool structural = partitionCheck_->isChecked();
    stripWidthSpin_->setEnabled(!structural);
    directionAngleSpin_->setEnabled(!structural);
    if (previewWidget_->isShowingResult()) {
        refreshCuttingPreviewButton_->setText(QStringLiteral("返回编辑裁剪线"));
        refreshCuttingPreviewButton_->setToolTip(QStringLiteral("关闭当前预览结果，保留列表中的裁剪线继续编辑。"));
        return;
    }
    previewHint_->setText(QStringLiteral("点两点添加裁剪线 · Ctrl + 单击选线 · Delete 删除 · 拖动旋转 · 滚轮缩放"));
    if (manualLineSeeds_.empty()) {
        refreshCuttingPreviewButton_->setText(structural ? QStringLiteral("生成索梁裁剪线") : QStringLiteral("生成裁剪线"));
        refreshCuttingPreviewButton_->setToolTip(structural
            ? QStringLiteral("沿索和启用梁与膜网格的共边生成可编辑的裁剪线。")
            : QStringLiteral("按所选线型、方向角和布幅宽度生成裁剪线。"));
    } else {
        refreshCuttingPreviewButton_->setText(QStringLiteral("更新裁剪线"));
        refreshCuttingPreviewButton_->setToolTip(QStringLiteral("计算列表中各条线的实际路径，保留手工线和删除操作。"));
    }
}

void MembraneCuttingPatternDialog::regenerateCutLines() {
    const auto targetIds = activeMembraneElementIds();
    if (targetIds.empty()) return;

    if (previewWidget_->isShowingResult() || !manualLineSeeds_.empty()) {
        selectedInteractivePointId_ = 0;
        firstLightweightLineSeedIndex_ = static_cast<int>(manualLineSeeds_.size());
        refreshCuttingPreview();
        return;
    }
    if (partitionCheck_->isChecked()) {
        setStructuralCutLines(true);
    } else {
        QString error;
        std::vector<gt::model::MembraneCuttingManualLineSeed> seeds;
        const auto options = currentOptions();
        bool ok = false;
        runBusy(QStringLiteral("正在生成裁剪线…"), [&] {
            ok = gt::model::MembraneCuttingPatternService::materializeAutoCutLineSeeds(
                guiModel_, targetIds, options, &seeds, &error);
        });
        if (!ok) {
            setStatusText(error);
            QMessageBox::warning(this, QStringLiteral("膜结构裁剪"), error);
            return;
        }
        manualLineSeeds_ = std::move(seeds);
        lineListEdited_ = false;
        selectedInteractivePointId_ = 0;
        lineSeedAutoFlags_.assign(manualLineSeeds_.size(), true);
        firstLightweightLineSeedIndex_ = static_cast<int>(manualLineSeeds_.size());
    }
    markCuttingSettingsModified();
    refreshCuttingPreview();
}

void MembraneCuttingPatternDialog::refreshLineTable(
    const gt::model::MembraneCuttingInteractivePreview& preview) {
    // Keep invalid entries selectable for deletion rather than silently hiding
    // them or assigning their operation to the following visible cut.
    std::vector<const gt::model::MembraneCuttingInteractiveLine*> lines(manualLineSeeds_.size());
    for (const auto& line : preview.manualLines) {
        if (line.seedIndex >= 0 && static_cast<std::size_t>(line.seedIndex) < lines.size())
            lines[line.seedIndex] = &line;
    }
    const int previous = selectedSeedIndex();
    const QSignalBlocker blocker(lineTable_);
    lineTable_->setRowCount(static_cast<int>(lines.size()));
    for (int row = 0; row < lineTable_->rowCount(); ++row) {
        const auto& seed = manualLineSeeds_[row];
        const auto* line = lines[row];
        auto* numberItem = makeItem(QString::number(row + 1));
        numberItem->setData(Qt::UserRole, row);
        lineTable_->setItem(row, 0, numberItem);
        lineTable_->setItem(row, 1, makeItem(lineSeedAutoFlags_[row] ? QStringLiteral("自动") : QStringLiteral("手动")));
        lineTable_->setItem(row, 2, makeItem(seed.structuralSubnodes.empty()
                                           ? manualLineModeLabel(seed.lineMode) : QStringLiteral("索梁线")));
        lineTable_->setItem(row, 3, makeItem(line ? formatNumber(line->length3d, 3) : QStringLiteral("无效")));
    }
    if (previous >= 0) lineTable_->selectRow(previous);
    else lineTable_->clearSelection();
    previewWidget_->setSelectedLineSeed(previous);
}

int MembraneCuttingPatternDialog::selectedSeedIndex() const {
    if (lineTable_ == nullptr) {
        return -1;
    }
    const auto selected = lineTable_->selectionModel() != nullptr
                              ? lineTable_->selectionModel()->selectedRows()
                              : QModelIndexList{};
    if (selected.isEmpty()) {
        return -1;
    }
    const QTableWidgetItem* item = lineTable_->item(selected.front().row(), 0);
    if (item == nullptr) {
        return -1;
    }
    bool ok = false;
    const int seedIndex = item->data(Qt::UserRole).toInt(&ok);
    return ok && seedIndex >= 0 && static_cast<std::size_t>(seedIndex) < manualLineSeeds_.size()
               ? seedIndex
               : -1;
}

void MembraneCuttingPatternDialog::handleLineSelectionChanged() {
    const int seedIndex = selectedSeedIndex();
    if (previewWidget_ != nullptr) {
        if (seedIndex >= 0 && selectedInteractivePointId_ > 0) {
            selectedInteractivePointId_ = 0;
            previewWidget_->setInteractivePreview(lastInteractivePreview_, 0);
            setStatusText(QStringLiteral("已选中第 %1 条裁剪线。").arg(seedIndex + 1));
        }
        previewWidget_->setSelectedLineSeed(seedIndex);
    }
    updateWorkflowState();
}

void MembraneCuttingPatternDialog::handleLinePicked(int seedIndex) {
    if (lineTable_ == nullptr) {
        return;
    }
    for (int row = 0; row < lineTable_->rowCount(); ++row) {
        const QTableWidgetItem* item = lineTable_->item(row, 0);
        if (item != nullptr && item->data(Qt::UserRole).toInt() == seedIndex) {
            lineTable_->selectRow(row);
            return;
        }
    }
}

void MembraneCuttingPatternDialog::deleteSelectedLine() {
    const int seedIndex = selectedSeedIndex();
    if (seedIndex < 0) {
        return;
    }
    lineTable_->clearSelection();
    manualLineSeeds_.erase(manualLineSeeds_.begin() + seedIndex);
    lineSeedAutoFlags_.erase(lineSeedAutoFlags_.begin() + seedIndex);
    lineListEdited_ = true;
    selectedInteractivePointId_ = 0;
    if (seedIndex < firstLightweightLineSeedIndex_) {
        --firstLightweightLineSeedIndex_;
    }
    firstLightweightLineSeedIndex_ =
        std::clamp(firstLightweightLineSeedIndex_,
                   0,
                   static_cast<int>(manualLineSeeds_.size()));
    markCuttingSettingsModified();
    refreshCuttingPreview();
}

bool MembraneCuttingPatternDialog::applyTransformToSelected(double offsetDistance,
                                                            double rotateDegrees,
                                                            bool copyAsNew) {
    const int seedIndex = selectedSeedIndex();
    if (seedIndex < 0) {
        return false;
    }
    const std::vector<int> targetIds = activeMembraneElementIds();
    if (targetIds.empty()) {
        return false;
    }
    QString errorMessage;
    gt::model::MembraneCuttingManualLineSeed transformed;
    if (!gt::model::MembraneCuttingPatternService::transformCutLineSeed(guiModel_,
                                                                        targetIds,
                                                                        currentInteractiveOptions(),
                                                                        seedIndex,
                                                                        offsetDistance,
                                                                        rotateDegrees,
                                                                        &transformed,
                                                                        &errorMessage)) {
        setStatusText(errorMessage);
        return false;
    }
    int reselectSeedIndex = seedIndex;
    if (copyAsNew) {
        const int newSeedIndex = static_cast<int>(manualLineSeeds_.size());
        manualLineSeeds_.push_back(transformed);
        lineSeedAutoFlags_.push_back(false);
        reselectSeedIndex = static_cast<int>(manualLineSeeds_.size()) - 1;
        firstLightweightLineSeedIndex_ = std::min(firstLightweightLineSeedIndex_, newSeedIndex);
    } else {
        manualLineSeeds_[static_cast<std::size_t>(seedIndex)] = transformed;
        lineSeedAutoFlags_[static_cast<std::size_t>(seedIndex)] = false;
        firstLightweightLineSeedIndex_ = std::min(firstLightweightLineSeedIndex_, seedIndex);
    }
    lineListEdited_ = true;
    selectedInteractivePointId_ = 0;
    markCuttingSettingsModified();
    refreshCuttingPreview();
    handleLinePicked(reselectSeedIndex);
    return true;
}

void MembraneCuttingPatternDialog::copySelectedLine() {
    const double offset = translateOffsetSpin_ != nullptr ? translateOffsetSpin_->value() : 0.5;
    applyTransformToSelected(std::abs(offset) > 1.0e-9 ? offset : 0.5, 0.0, true);
}

void MembraneCuttingPatternDialog::translateSelectedLine() {
    const double offset = translateOffsetSpin_ != nullptr ? translateOffsetSpin_->value() : 0.0;
    if (std::abs(offset) <= 1.0e-12) {
        setStatusText(QCoreApplication::translate("CGCS", "\u5e73\u79fb\u8ddd\u79bb\u4e3a 0\uff0c\u672a\u4fee\u6539\u3002"));
        return;
    }
    applyTransformToSelected(offset, 0.0, false);
}

void MembraneCuttingPatternDialog::rotateSelectedLine() {
    const double angle = rotateAngleSpin_ != nullptr ? rotateAngleSpin_->value() : 0.0;
    if (std::abs(angle) <= 1.0e-12) {
        setStatusText(QCoreApplication::translate("CGCS", "\u65cb\u8f6c\u89d2\u5ea6\u4e3a 0\uff0c\u672a\u4fee\u6539\u3002"));
        return;
    }
    applyTransformToSelected(0.0, angle, false);
}

void MembraneCuttingPatternDialog::generatePattern() {
    if (!cutLinePreviewValid_) return;
    selectedInteractivePointId_ = 0;
    previewWidget_->setInteractivePreview(lastInteractivePreview_, 0);
    clearGeneratedResult();
    const std::vector<int> targetIds = activeMembraneElementIds();
    if (targetIds.empty()) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"),
                             QCoreApplication::translate("CGCS", "\u6ca1\u6709\u53ef\u88c1\u526a\u7684\u819c\u7247\u533a\u57df\u3002"));
        return;
    }

    QProgressDialog monitor(QStringLiteral("\u6b63\u5728\u51c6\u5907\u819c\u88c1\u526a\u5206\u6790..."),
                            QString(),
                            0,
                            100,
                            this);
    monitor.setWindowTitle(QCoreApplication::translate("CGCS", "\u819c\u88c1\u526a\u6c42\u89e3\u76d1\u63a7"));
    monitor.setCancelButton(nullptr);
    monitor.setMinimumDuration(0);
    monitor.setValue(0);
    monitor.show();

    const gt::model::MembraneCuttingPatternOptions options = currentOptions();
    const gt::model::MembraneCuttingInteractiveOptions interactiveOptions = currentInteractiveOptions();
    QString errorMessage;
    gt::model::MembraneCuttingPatternResult nextResult;
    bool ok = false;
    QPointer<QProgressDialog> monitorPtr(&monitor);
    auto progressCallback = [this, monitorPtr](const gt::model::MembraneCuttingProgress& progress) {
        QMetaObject::invokeMethod(this,
                                  [this, monitorPtr, progress]() {
                                      if (monitorPtr == nullptr) {
                                          return;
                                      }
                                      const QString panelText = progressPanelText(progress);
                                      const QString solverText = progressSolverText(progress);
                                      setStatusText(QCoreApplication::translate("CGCS", "\u6b63\u5728\u5212\u5206\uff1a%1").arg(progress.stage),
                                                    QStringLiteral("%1%2%3").arg(progress.stage, panelText, solverText));
                                      monitorPtr->setValue(progressValueFor(progress));
                                      monitorPtr->setLabelText(QStringLiteral("%1%2%3").arg(progress.stage, panelText, solverText));
                                  },
                                  Qt::QueuedConnection);
    };
    QEventLoop waitLoop;
    QThread* worker = QThread::create([&]() {
        // 异常必须在 worker 线程内截获：逃出 QThread::create 的 lambda 会 std::terminate。
        try {
            ok = gt::model::MembraneCuttingPatternService::buildInteractive(guiModel_,
                                                                            targetIds,
                                                                            options,
                                                                            interactiveOptions,
                                                                            &nextResult,
                                                                            &errorMessage,
                                                                            progressCallback);
        } catch (const std::exception& ex) {
            ok = false;
            errorMessage = QCoreApplication::translate("CGCS", "膜裁剪划分发生异常：%1")
                               .arg(gt::util::decodeExceptionText(ex.what()));
        } catch (...) {
            ok = false;
            errorMessage = QStringLiteral("膜裁剪划分发生未知异常。");
        }
    });
    connect(worker, &QThread::finished, &waitLoop, &QEventLoop::quit);
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    worker->start();
    waitLoop.exec(QEventLoop::ExcludeUserInputEvents);
    if (!ok) {
        monitor.setValue(100);
        setStatusText(errorMessage);
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"), errorMessage);
        return;
    }
    monitor.setValue(100);
    result_ = std::move(nextResult);
    hasGeneratedResult_ = true;
    updateWorkflowState();
    updateSummary();
    if (!result_.warnings.isEmpty()) {
        const QString text = QStringLiteral("- ") + result_.warnings.join(QStringLiteral("\n- "));
        statusLabel_->setToolTip(statusLabel_->toolTip() + "\n" + text);
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "膜结构裁剪"), QCoreApplication::translate("CGCS", "裁剪已完成，请注意：\n") + text);
    }
}

void MembraneCuttingPatternDialog::generateCutBackDraftModel() {
    const std::vector<int> targetIds = activeMembraneElementIds();
    if (targetIds.empty()) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"),
                             QCoreApplication::translate("CGCS", "\u6ca1\u6709\u53ef\u56de\u4ee3\u7684\u819c\u7247\u533a\u57df\u3002"));
        return;
    }
    if (!hasGeneratedResult_) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"),
                                 QCoreApplication::translate("CGCS", "\u8bf7\u5148\u70b9\u51fb\u201c\u5212\u5206\u201d\u751f\u6210\u88c1\u526a\u7247\uff0c\u518d\u751f\u6210\u56de\u4ee3\u6a21\u578b\u3002"));
        return;
    }

    const QString blocker = cutBackBlocker(result_);
    if (!blocker.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("请重新划分"), blocker);
        return;
    }
    QProgressDialog monitor(QStringLiteral("正在组装回代副本…"),
                            QString(),
                            0,
                            100,
                            this);
    monitor.setWindowTitle(QCoreApplication::translate("CGCS", "\u819c\u88c1\u526a\u56de\u4ee3\u76d1\u63a7"));
    monitor.setCancelButton(nullptr);
    monitor.setMinimumDuration(0);
    monitor.setValue(0);
    monitor.show();

    QString errorMessage;
    auto nextModel = std::make_unique<gt::model::GuiModel>();
    gt::model::MembraneCuttingCutBackModelSummary nextSummary;
    bool ok = false;
    const gt::model::MembraneCuttingPatternResult resultSnapshot = result_;
    QPointer<QProgressDialog> monitorPtr(&monitor);
    auto progressCallback = [this, monitorPtr](const gt::model::MembraneCuttingProgress& progress) {
        QMetaObject::invokeMethod(this,
                                  [this, monitorPtr, progress]() {
                                      if (monitorPtr == nullptr) {
                                          return;
                                      }
                                      const QString panelText = progressPanelText(progress);
                                      const QString solverText = progressSolverText(progress);
                                      setStatusText(QCoreApplication::translate("CGCS", "\u6b63\u5728\u751f\u6210\u56de\u4ee3\u6a21\u578b\uff1a%1").arg(progress.stage),
                                                    QStringLiteral("%1%2%3").arg(progress.stage, panelText, solverText));
                                      monitorPtr->setValue(progressValueFor(progress));
                                      monitorPtr->setLabelText(QStringLiteral("%1%2%3").arg(progress.stage, panelText, solverText));
                                  },
                                  Qt::QueuedConnection);
    };

    QEventLoop waitLoop;
    QThread* worker = QThread::create([&]() {
        // 异常必须在 worker 线程内截获：逃出 QThread::create 的 lambda 会 std::terminate。
        try {
            ok = gt::model::MembraneCuttingPatternService::buildCutBackDraftModel(guiModel_,
                                                                                  targetIds,
                                                                                  resultSnapshot,
                                                                                  nextModel.get(),
                                                                                  &nextSummary,
                                                                                  &errorMessage,
                                                                                  progressCallback);
        } catch (const std::exception& ex) {
            ok = false;
            errorMessage = QCoreApplication::translate("CGCS", "生成裁剪回代模型发生异常：%1")
                               .arg(gt::util::decodeExceptionText(ex.what()));
        } catch (...) {
            ok = false;
            errorMessage = QStringLiteral("生成裁剪回代模型发生未知异常。");
        }
    });
    connect(worker, &QThread::finished, &waitLoop, &QEventLoop::quit);
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    worker->start();
    waitLoop.exec(QEventLoop::ExcludeUserInputEvents);
    monitor.setValue(100);
    if (!ok) {
        setStatusText(errorMessage);
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"), errorMessage);
        return;
    }

    if (nextSummary.droppedTriangles || nextSummary.staleSourceMembranes) {
        QMessageBox::warning(this, QStringLiteral("回代组装未完成"),
            QStringLiteral("丢弃 %1 个三角形，%2 个膜单元未更新。已阻止写入，请重新划分。")
                .arg(nextSummary.droppedTriangles).arg(nextSummary.staleSourceMembranes));
        return;
    }
    auto solved = std::make_unique<gt::model::GuiModel>();
    setStatusText(QStringLiteral("回代副本已组装，尚未写入当前模型。"));
    if (!reviewMembraneCutBack(this, guiModel_, *nextModel, result_, solved.get())) {
        setStatusText(QStringLiteral("未应用回代结果，原模型未更改。"));
        return;
    }
    cutBackDraftModel_ = std::move(solved);
    cutBackSummary_ = nextSummary;
    accept();
}

void MembraneCuttingPatternDialog::handleRegionChanged(int index) {
    if (previousRegion_ >= 0 && previousRegion_ != index) {
        const QSignalBlocker block(regionCombo_);
        regionCombo_->setCurrentIndex(previousRegion_);
        settingsByRegion_ = savedCuttingSettings().value("byRegion").toObject();
        regionCombo_->setCurrentIndex(index);
    }
    previousRegion_ = index;
    markCuttingSettingsModified();
    manualLineSeeds_.clear();
    lineSeedAutoFlags_.clear();
    lineListEdited_ = false;
    selectedInteractivePointId_ = 0;
    firstLightweightLineSeedIndex_ = 0;
    if (lineTable_ != nullptr) {
        lineTable_->setRowCount(0);
    }
    applyEstimatedParameters();
    const auto saved = settingsByRegion_.value(geometryKey()).toObject();
    if (!saved.isEmpty()) applySavedCuttingSettings(saved);
    else if (partitionCheck_->isChecked()) setStructuralCutLines(true);
    refreshCuttingPreview();
    if (!cutLinePreviewValid_ || !saved.isEmpty() || partitionCheck_->isChecked()) return;
    setStatusText(QCoreApplication::translate("CGCS", "\u5df2\u5207\u6362\u88c1\u526a\u5bf9\u8c61\uff0c\u70b9\u51fb\u201c\u751f\u6210/\u66f4\u65b0\u88c1\u526a\u7ebf\u201d\u9884\u89c8\u88c1\u526a\u7ebf\u3002"));
}

void MembraneCuttingPatternDialog::handleInteractivePointPicked(int pointId) {
    if (pointId <= 0 || previewWidget_->isShowingResult()) return;
    const auto findPoint = [this](int id) -> const gt::model::MembraneCuttingControlPoint* {
        for (const auto& point : lastInteractivePreview_.boundaryPoints)
            if (point.id == id) return &point;
        for (const auto& line : lastInteractivePreview_.manualLines)
            for (const auto& point : line.controlPoints)
                if (point.id == id) return &point;
        return nullptr;
    };
    const auto* end = findPoint(pointId);
    if (!end) return;
    const auto* start = findPoint(selectedInteractivePointId_);
    if (!start || start->id == pointId) {
        lineTable_->clearSelection();
        selectedInteractivePointId_ = start ? 0 : pointId;
        previewWidget_->setInteractivePreview(lastInteractivePreview_, selectedInteractivePointId_);
        setStatusText(start ? QStringLiteral("已取消起点。") : QStringLiteral("已选起点，点击另一点完成裁剪线。再次点击起点可取消。"));
        return;
    }
    if (std::hypot(start->u - end->u, start->v - end->v) <= 1.e-8) {
        setStatusText(QStringLiteral("两点重合，请选择另一点。"));
        return;
    }

    // Control IDs can be reassigned when a line is deleted or the point density
    // changes. Explicit UV endpoints retain both position and T-junction intent.
    gt::model::MembraneCuttingManualLineSeed seed;
    seed.lineMode = currentOptions().lineMode;
    seed.hasUv = true;
    seed.startPointId = start->id;
    seed.endPointId = end->id;
    seed.startU = start->u;
    seed.startV = start->v;
    seed.endU = end->u;
    seed.endV = end->v;
    seed.startOnBoundary = start->onBoundary;
    seed.endOnBoundary = end->onBoundary;
    const int newSeedIndex = static_cast<int>(manualLineSeeds_.size());
    manualLineSeeds_.push_back(seed);
    lineSeedAutoFlags_.push_back(false);
    lineListEdited_ = true;
    selectedInteractivePointId_ = 0;
    firstLightweightLineSeedIndex_ = std::min(firstLightweightLineSeedIndex_, newSeedIndex);
    markCuttingSettingsModified();
    refreshCuttingPreview();
}

void MembraneCuttingPatternDialog::runDebugStep(gt::model::MembraneCuttingDebugStep step) {
    const std::vector<int> targetIds = activeMembraneElementIds();
    if (targetIds.empty()) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"),
                             QCoreApplication::translate("CGCS", "\u6ca1\u6709\u53ef\u8c03\u8bd5\u7684\u819c\u7247\u533a\u57df\u3002"));
        return;
    }

    QString errorMessage;
    gt::model::MembraneCuttingDebugStepResult debugResult;
    const gt::model::MembraneCuttingInteractiveOptions interactiveOptions = currentInteractiveOptions();
    const auto patternOptions = currentOptions();
    bool ok = false;
    runBusy(QStringLiteral("正在划分裁剪网格…"), [&] {
        ok = gt::model::MembraneCuttingPatternService::buildDebugStep(
            guiModel_, targetIds, patternOptions, &interactiveOptions, step, &debugResult, &errorMessage);
    });
    if (!ok) {
        if (errorMessage.isEmpty()) errorMessage = QStringLiteral("裁剪网格预览失败。");
        setStatusText(errorMessage);
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"), errorMessage);
        return;
    }

    if (hasGeneratedResult_) {
        // Inspect the intermediate mesh without discarding the flattened result.
        QDialog dialog(this);
        dialog.setWindowTitle(debugResult.title);
        dialog.resize(900, 680);
        auto* layout = new QVBoxLayout(&dialog);
        auto* view = new MembranePatternPreviewWidget(&dialog);
        view->setResult(debugResult.previewResult);
        layout->addWidget(view, 1);
        auto* text = new QLabel(debugResult.summary, &dialog);
        text->setWordWrap(true);
        layout->addWidget(text);
        auto* close = new QPushButton(QStringLiteral("返回展平结果"), &dialog);
        connect(close, &QPushButton::clicked, &dialog, &QDialog::accept);
        layout->addWidget(close, 0, Qt::AlignRight);
        dialog.exec();
        return;
    }
    showResultPreview(debugResult.previewResult);
    previewHint_->setText(QStringLiteral("左键拖动旋转 · 滚轮缩放 · 点击“返回编辑裁剪线”继续修改"));
    setStatusText(QCoreApplication::translate("CGCS", "\u4e2d\u95f4\u7ed3\u679c\uff1a%1").arg(debugResult.title),
                  debugResult.summary);
}


void MembraneCuttingPatternDialog::updateSummary() {
    const auto block = cutBackBlocker(result_);
    const QString text = QStringLiteral("%1 条裁剪线 · %2 片    %3")
                             .arg(manualLineSeeds_.size()).arg(result_.panels.size()).arg(seamSummary(result_));
    const QString detail = QStringLiteral("空间面积 %1 m²，展平面积 %2 m²，分区交界 %3 对边段。\n%4")
        .arg(formatNumber(result_.totalArea3d), formatNumber(result_.totalArea2d))
        .arg(result_.partitionBoundaryEdges).arg(result_.seamCouplingNote);
    setStatusText(block.isEmpty() ? text : text + "\n" + block, detail + "\n" + result_.warnings.join('\n'));
    showResultPreview(result_);
    previewHint_->setText(QStringLiteral("裁片按原结构位置分开展示 · 左键拖动平移 · 滚轮放大查看完整片号"));
}

void MembraneCuttingPatternDialog::showResultPreview(const gt::model::MembraneCuttingPatternResult& result) {
    if (previewWidget_ != nullptr) {
        previewWidget_->setResult(result);
        updatePartitionMode();
    }

    if (panelTable_ == nullptr) {
        return;
    }
    panelTable_->setRowCount(1);
    panelTable_->setVerticalHeaderLabels({
        QStringLiteral("\u9762\u79ef\u8bef\u5dee(\u2030)")
    });
    panelTable_->setColumnCount(static_cast<int>(result.panels.size()));
    QStringList panelHeaders;
    panelHeaders.reserve(static_cast<int>(result.panels.size()));
    for (int column = 0; column < static_cast<int>(result.panels.size()); ++column) {
        const auto& panel = result.panels[static_cast<std::size_t>(column)];
        panelHeaders.push_back(panel.name);
        panelTable_->setItem(0,
                             column,
                             makeItem(QStringLiteral("%1\u2030").arg(formatNumber(panel.areaError * 1000.0, 3))));
        panelTable_->setColumnWidth(column, 92);
    }
    panelTable_->setHorizontalHeaderLabels(panelHeaders);
}

void MembraneCuttingPatternDialog::showDetailedResults() {
    if (!hasGeneratedResult_) {
        return;
    }

    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "\u819c\u88c1\u526a\u8be6\u7ec6\u7ed3\u679c"));
    dialog.resize(1100, 520);

    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(12, 12, 12, 12);
    layout->setSpacing(10);

    auto* heading = new QLabel(QStringLiteral("%1 个分区，%2 条裁剪线，%3 片。%4。跨区 %5 对边段。")
        .arg(result_.partitionCount).arg(result_.cutLineCount).arg(result_.panels.size())
        .arg(seamSummary(result_)).arg(result_.partitionBoundaryEdges));
    heading->setWordWrap(true);
    heading->setToolTip(result_.seamCouplingNote);
    layout->addWidget(heading);
    auto* tabs = new QTabWidget(&dialog);
    auto* table = new QTableWidget(tabs);
    table->setColumnCount(12);
    table->setHorizontalHeaderLabels({
        QStringLiteral("\u88c1\u526a\u7247"),
        QStringLiteral("\u5355\u5143\u6570"),
        QStringLiteral("\u9762\u79ef(m\u00b2)"),
        QStringLiteral("\u9762\u79ef\u8bef\u5dee"),
        QStringLiteral("\u7b49\u6548\u5e94\u529b\u8303\u56f4(MPa)"),
        QStringLiteral("应力RMS误差（张量）"),
        QStringLiteral("应力最大误差（张量）"),
        QStringLiteral("\u7ffb\u9762"),
        QStringLiteral("评级"), QStringLiteral("分区"), QStringLiteral("自交"), QStringLiteral("无效目标")
    });
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    table->verticalHeader()->setVisible(false);
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setRowCount(static_cast<int>(result_.panels.size()));
    for (int row = 0; row < static_cast<int>(result_.panels.size()); ++row) {
        const auto& panel = result_.panels[static_cast<std::size_t>(row)];
        table->setItem(row, 0, makeItem(panel.name));
        table->setItem(row, 1, makeItem(QString::number(panel.sourceElementIds.size())));
        table->setItem(row, 2, makeItem(formatNumber(panel.area2d, 4)));
        table->setItem(row,
                       3,
                       makeItem(QStringLiteral("%1%").arg(formatNumber(panel.areaError * 100.0, 3))));
        table->setItem(row,
                       4,
                       makeItem(QStringLiteral("%1 - %2")
                                    .arg(formatStressCloudMpa(panel.stressCloudMin, 3))
                                    .arg(formatStressCloudMpa(panel.stressCloudMax, 3))));
        const bool rated = panel.hasStressTarget && !panel.invalidStressTargetCount;
        table->setItem(row, 5, makeItem(rated ? QStringLiteral("%1%").arg(formatNumber(panel.stressErrorRms * 100.0, 3)) : QStringLiteral("未评估")));
        table->setItem(row, 6, makeItem(rated ? QStringLiteral("%1%").arg(formatNumber(panel.stressErrorMax * 100.0, 3)) : QStringLiteral("未评估")));
        table->setItem(row, 7, makeItem(QString::number(panel.flippedTriangleCount)));
        QTableWidgetItem* qualityItem = makeItem(panel.qualityStatus);
        qualityItem->setToolTip(panel.qualityNote);
        table->setItem(row, 8, qualityItem);
        table->setItem(row, 9, makeItem(QString::number(panel.partitionIndex)));
        table->setItem(row, 10, makeItem(QString::number(panel.boundarySelfIntersectionCount)));
        table->setItem(row, 11, makeItem(QString::number(panel.invalidStressTargetCount)));
    }
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    tabs->addTab(table, QStringLiteral("裁片质量"));
    auto* seams = new QTableWidget(static_cast<int>(result_.panelSeams.size()), 7);
    seams->setHorizontalHeaderLabels({"裁片 A","裁片 B","边段对","A 总长 (m)","B 总长 (m)","长度差 (mm)","最大段差 (%)"});
    seams->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    seams->setEditTriggers(QAbstractItemView::NoEditTriggers);
    for (int row = 0; row < seams->rowCount(); ++row) {
        const auto& s = result_.panelSeams[row];
        seams->setItem(row, 0, makeItem(s.firstPanel));
        seams->setItem(row, 1, makeItem(s.secondPanel));
        seams->setItem(row, 2, makeItem(QString::number(s.edges)));
        seams->setItem(row, 3, makeItem(formatNumber(s.firstLength)));
        seams->setItem(row, 4, makeItem(formatNumber(s.secondLength)));
        seams->setItem(row, 5, makeItem(formatNumber(1000.*std::abs(s.firstLength-s.secondLength), 4)));
        seams->setItem(row, 6, makeItem(formatNumber(100.*s.maxRelative, 5)));
    }
    tabs->addTab(seams, QStringLiteral("相邻裁片共缝"));
    layout->addWidget(tabs, 1);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, &dialog);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);
    dialog.exec();
}

void MembraneCuttingPatternDialog::setStatusText(const QString& text, const QString& tooltip) {
    if (statusLabel_ == nullptr) {
        return;
    }
    statusLabel_->setText(text);
    statusLabel_->setToolTip(tooltip.isEmpty() ? text : tooltip);
}

// 按工作流状态集中刷新控件使能；线编辑操作只在选中线后可用。
void MembraneCuttingPatternDialog::updateWorkflowState() {
    updatePartitionMode();
    const bool hasLines = !manualLineSeeds_.empty();
    const bool hasSelection = selectedSeedIndex() >= 0;
    if (undoManualLineButton_ != nullptr) {
        undoManualLineButton_->setEnabled(hasLines);
    }
    if (clearManualLinesButton_ != nullptr) {
        clearManualLinesButton_->setEnabled(hasLines);
    }
    if (deleteLineButton_ != nullptr) {
        deleteLineButton_->setEnabled(hasSelection);
    }
    if (copyLineButton_ != nullptr) {
        copyLineButton_->setEnabled(hasSelection && cutLinePreviewValid_);
    }
    if (translateLineButton_ != nullptr) {
        translateLineButton_->setEnabled(hasSelection && cutLinePreviewValid_);
    }
    if (rotateLineButton_ != nullptr) {
        rotateLineButton_->setEnabled(hasSelection && cutLinePreviewValid_);
    }
    if (debugResultsButton_) debugResultsButton_->setEnabled(cutLinePreviewValid_);
    if (divideButton_ != nullptr) {
        divideButton_->setEnabled(cutLinePreviewValid_);
        divideButton_->setToolTip(hasLines
                                      ? QCoreApplication::translate("CGCS", "按当前裁剪线划分网格并做应力目标展平")
                                      : QCoreApplication::translate("CGCS", "无裁剪线时将整块膜作为一个裁剪片展平"));
    }
    if (cutBackModelButton_ != nullptr) {
        const auto problem = cutBackBlocker(result_);
        cutBackModelButton_->setEnabled(hasGeneratedResult_ && problem.isEmpty());
        cutBackModelButton_->setToolTip(problem.isEmpty() ? QStringLiteral("组装副本，在相同荷载下求解两个模型并对比。确认后才写入。") : problem);
    }
    if (detailResultsButton_ != nullptr) {
        detailResultsButton_->setEnabled(hasGeneratedResult_);
    }
    if (exportDxfButton_ != nullptr) {
        const auto issue = cutBackBlocker(result_);
        exportDxfButton_->setEnabled(hasGeneratedResult_ && issue.isEmpty());
        exportDxfButton_->setToolTip(issue.isEmpty() ? QStringLiteral("导出前检查几何、孔轮廓及幅宽") : issue);
    }
    if (exportCsvButton_ != nullptr) {
        exportCsvButton_->setEnabled(hasGeneratedResult_);
    }
}


void MembraneCuttingPatternDialog::exportDxf() {
    if (!hasGeneratedResult_) {
        return;
    }
    DrawingExportChoice choice = drawingExportChoiceFromJson(drawingExportSettings_);
    choice.options.seamAllowance = result_.seamAllowance;
    if (!promptDrawingExportChoice(this, &choice)) {
        return;
    }
    gt::exporting::MembraneCuttingDrawingSummary preflight;
    QString preflightError;
    if (!gt::exporting::preflightMembraneCuttingDxf(result_, choice.options, choice.perPanelFiles, &preflight, &preflightError)) {
        QMessageBox::warning(this, QStringLiteral("无法导出下料图"), preflightError);
        return;
    }
    if (!preflight.warnings.isEmpty() && QMessageBox::question(this, QStringLiteral("导出前复核"),
            preflight.warnings.join('\n') + QStringLiteral("\n\n是否继续导出？"), QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No) != QMessageBox::Yes) return;
    drawingExportSettings_ = drawingExportChoiceToJson(choice);
    markCuttingSettingsModified();

    const QString filePath = QFileDialog::getSaveFileName(this,
                                                          QCoreApplication::translate("CGCS", "导出膜裁剪施工图 DXF"),
                                                          QStringLiteral("membrane_cutting_drawing.dxf"),
                                                          QStringLiteral("DXF (*.dxf)"));
    if (filePath.isEmpty()) {
        return;
    }
    QString errorMessage;
    gt::exporting::MembraneCuttingDrawingSummary summary;
    if (!gt::exporting::exportMembraneCuttingDxf(result_, choice.options, filePath, &summary, &errorMessage)) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "膜结构裁剪"), errorMessage);
        return;
    }
    QStringList panelFiles;
    QString panelDirectory;
    if (choice.perPanelFiles) {
        const QFileInfo info(filePath);
        panelDirectory = QDir(info.absolutePath()).filePath(info.completeBaseName() + QStringLiteral("_panels"));
        if (!gt::exporting::exportMembraneCuttingPanelDxfs(result_,
                                                           choice.options,
                                                           panelDirectory,
                                                           info.completeBaseName(),
                                                           &panelFiles,
                                                           &errorMessage)) {
            QMessageBox::warning(this, QCoreApplication::translate("CGCS", "膜结构裁剪"), errorMessage);
            return;
        }
    }

    QString message = QStringLiteral("施工图已导出（打印比例 1:%1，%2 图幅；几何 1:1，单位 mm）。\n"
                                     "裁剪片 %3 片，缝 %4 条，对位标记 %5 个；净面积 %6 m\u00b2，裁剪面积 %7 m\u00b2。")
                          .arg(summary.scaleDenominator)
                          .arg(summary.sheetName)
                          .arg(summary.panels.size())
                          .arg(summary.seamCount)
                          .arg(summary.matchMarkCount)
                          .arg(summary.totalNetArea, 0, 'f', 3)
                          .arg(summary.totalCutArea, 0, 'f', 3);
    if (!panelFiles.isEmpty()) {
        message += QCoreApplication::translate("CGCS", "\n单片下料文件 %1 个：%2")
                       .arg(panelFiles.size())
                       .arg(QDir::toNativeSeparators(panelDirectory));
    }
    if (!summary.warnings.isEmpty()) {
        message += QStringLiteral("\n\n请注意：\n- ") + summary.warnings.join(QStringLiteral("\n- "));
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "膜结构裁剪"), message);
        return;
    }
    QMessageBox::information(this, QCoreApplication::translate("CGCS", "膜结构裁剪"), message);
}

void MembraneCuttingPatternDialog::exportCsv() {
    if (!hasGeneratedResult_) {
        return;
    }
    const QString filePath = QFileDialog::getSaveFileName(this,
                                                          QCoreApplication::translate("CGCS", "\u5bfc\u51fa\u819c\u88c1\u526a CSV"),
                                                          QStringLiteral("membrane_cutting_patterns.csv"),
                                                          QStringLiteral("CSV (*.csv)"));
    if (filePath.isEmpty()) {
        return;
    }
    QString errorMessage;
    if (!gt::model::MembraneCuttingPatternService::exportCsv(result_, filePath, &errorMessage)) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"), errorMessage);
        return;
    }
    QMessageBox::information(this, QCoreApplication::translate("CGCS", "\u819c\u7ed3\u6784\u88c1\u526a"), QCoreApplication::translate("CGCS", "CSV \u5df2\u5bfc\u51fa\u3002"));
}
