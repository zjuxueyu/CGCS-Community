#include "ui/UiLanguage.h"
#include "MainWindow.h"
#include "ui/AxialSpringUi.h"
#include "dialogs/GlobalStabilityWindow.h"
#include "dialogs/AssetAppearanceDialog.h"
#include "dialogs/RenderSettingsDialog.h"
#include "dialogs/RollerGuideDialog.h"
#include "dialogs/ModelContactDialog.h"

#include <QActionGroup>

#include "util/ExceptionText.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"
#include "ai/AiToolHelpers.h"
#include "ai/AiToolRegistry.h"
#include "dialogs/AutoGroupDialog.h"
#include "dialogs/BeamElementBatchEditDialog.h"
#include "dialogs/CableDomeTemplateDialog.h"
#include "dialogs/CableNetTemplateDialog.h"
#include "dialogs/CableTrussTemplateDialog.h"
#include "dialogs/RingTrussTemplateDialog.h"
#include "dialogs/CopyDialog.h"
#include "dialogs/ConstraintCreationDialog.h"
#include "dialogs/CurveGridFrameTemplateDialog.h"
#include "dialogs/ElementCreationDialog.h"
#include "dialogs/GeneralizedNodeEditDialog.h"
#include "dialogs/GradientAnalysisDialog.h"
#include "dialogs/LoadCreationDialog.h"
#include "dialogs/MembraneElementDialog.h"
#include "dialogs/MembraneCuttingPatternDialog.h"
#include "model/MembraneDirectionFieldService.h"
#include "dialogs/ModalAnalysisTaskDialog.h"
#include "dialogs/NodeCreationDialog.h"
#include "dialogs/ForceFindingTaskDialog.h"
#include "dialogs/ForceOptimizationDialog.h"
#include "dialogs/ParameterDesignTaskDialog.h"
#include "dialogs/TopologyFindingTaskDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/JointDriveDialog.h"
#include "analysis/JointDriveTasks.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "dialogs/DrivenResponseCurveDialog.h"
#include "dialogs/ForceDisplacementDialog.h"
#include "dialogs/InflatableCapsuleTemplateDialog.h"
#include "dialogs/ViewportExportDialog.h"
#include "dialogs/SolveMonitorDialog.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "dialogs/SectionOptimizationTaskDialog.h"
#include "dialogs/SectionSelectionDialog.h"
#include "dialogs/SpaceFrameTemplateDialog.h"
#include "dialogs/SphericalShellTemplateDialog.h"
#include "dialogs/StaticAnalysisTaskDialog.h"
#include "analysis/StaticFrictionAnalysisService.h"
#include "dialogs/StabilityTaskDialog.h"
#include "dialogs/StlAnchorImportDialog.h"
#include "dialogs/SubnodeEditDialog.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/ForceFindingService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "tasks/TopologyHistoryPresentation.h"
#include "modelling/MainWindowModelEditingHelpers.h"
#include "analysis/InitialLagrangeEstimator.h"
#include "analysis/MembraneMaterial.h"
#include "analysis/ModalAnalysisService.h"
#include "analysis/SelfStressOptimizationService.h"
#include "analysis/SensitivityAnalysisService.h"
#include "analysis/SectionOptimizationService.h"
#include "analysis/StabilityAnalysisService.h"
#include "analysis/TopologyFindingService.h"
#include "io/AnsysApdlExportService.h"
#include "io/ModelFileReader.h"
#include "io/ProjectFileService.h"
#include "io/StlMeshIO.h"
#include "io/TxtModelFileService.h"
#include "export/ViewportVideoExporter.h"
#include "managers/ConstraintCreationManager.h"
#include "managers/ElementCreationManager.h"
#include "managers/LoadCreationManager.h"
#include "managers/MembraneCreationManager.h"
#include "managers/NodePlacementManager.h"
#include "managers/SubnodeEditManager.h"
#include "SceneViewportWidget.h"
#include "model/ConstraintValidationService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include "model/GroupingService.h"
#include "model/ImportReviewGroup.h"
#include "model/RealJointBuilder.h"
#include "model/SectionLibraryService.h"
#include "model/StlAnchorService.h"
#include "tree/ModelTreeModel.h"
#include "templates/CableDomeTemplateService.h"
#include "templates/CableNetTemplateService.h"
#include "templates/CurveGridFrameTemplateService.h"
#include "templates/InflatableCapsuleTemplateService.h"
#include "templates/SpaceFrameTemplateService.h"
#include "templates/SphericalShellTemplateService.h"
#include "ui/ChineseLocalization.h"
#include "ui/CgcsIcon.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <QAbstractSpinBox>
#include <QAbstractItemView>
#include <QAbstractButton>
#include <QAction>
#include <QApplication>
#include <QButtonGroup>
#include <QBrush>
#include <QBuffer>
#include <QCloseEvent>
#include <QColorDialog>
#include <QComboBox>
#include <QCoreApplication>
#include <QCheckBox>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QDir>
#include <QDropEvent>
#include <QMimeData>
#include <QUrl>
#include <QEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFont>
#include <QFrame>
#include <QFormLayout>
#include <QGridLayout>
#include <QGuiApplication>
#include <QHash>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QIcon>
#include <QInputDialog>
#include <QItemSelection>
#include <QKeyEvent>
#include <QLabel>
#include <QImage>
#include <QImageWriter>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLineF>
#include <QList>
#include <QListWidget>
#include <QEventLoop>
#include <QMessageBox>
#include <QItemSelectionModel>
#include <QPainter>
#include <QPainterPath>
#include <QRadioButton>
#include <QLineEdit>
#include <QLocale>
#include <QMouseEvent>
#include <QMenu>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QProgressDialog>
#include <QPixmap>
#include <QSpinBox>
#include <QDoubleValidator>
#include <QStyle>
#include "ui/AiActivityButton.h"
#include <QElapsedTimer>
#include <QIntValidator>
#include <QShortcut>
#include <QScrollArea>
#include <QScreen>
#include <QSlider>
#include <QSplitter>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStackedWidget>
#include <QSettings>
#include <QTime>
#include <QTimer>
#include <QSet>
#include <QTextEdit>
#include <QTextCursor>
#include <QTextDocument>
#include <QTextStream>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QWidgetAction>
#include <QThread>
#include <QThreadPool>
#include <QToolButton>
#include <QTreeView>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <QWidget>
#include <cmath>
#include <cstring>
#include <exception>
#include <numbers>
#include <limits>
#include <memory>
#include <map>
#include <mutex>
#include <numeric>
#include <thread>
#include <tuple>
#include <optional>
#include <set>
#include <unordered_set>
#include <utility>
#include <functional>
#include <QVector2D>
#include <QPointer>
#include <QRegularExpression>

#include <algorithm>
#include <chrono>
#include <Eigen/SVD>

#include "analysis/FormFindingService.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "modelling/MainWindowModelEditingHelpers.h"

using namespace gt::mainwindow_post;
using namespace gt::mainwindow_tasks;
using namespace gt::mainwindow_modelling;

namespace {

const QStringList& modelFilePatterns() {
    static const QStringList patterns = QStringLiteral(
        "*.cgcs *.txt *.mgt *.igs *.iges *.mac *.apdl *.ans *.inp *.cdb *.dat *.lgw *.gtmodel *.gtjson *.json")
        .split(QLatin1Char(' '));
    return patterns;
}

QString droppedModelPath(const QMimeData* data) {
    if (!data || !data->hasUrls()) return {};
    const auto urls = data->urls();
    if (urls.size() != 1 || !urls.front().isLocalFile()) return {};
    const QString path = urls.front().toLocalFile();
    const QFileInfo file(path);
    if (!modelFilePatterns().contains(QStringLiteral("*.") + file.suffix(), Qt::CaseInsensitive)
        || !file.isFile()) return {};
    return path;
}

constexpr int kLineLoadSelectionOffset = 100000000;
constexpr double kProjectBrowserWidthDp = 224.0;
constexpr double kUtilityRailWidthDp = 44.0;
constexpr double kAiFloatingDockWidthDp = 560.0;
constexpr double kAiFloatingDockHeightDp = 560.0;
constexpr double kToolboxFloatingDockWidthDp = 360.0;
constexpr double kToolboxFloatingDockHeightDp = 540.0;
constexpr double kBackgroundSolveStatusWidthDp = 520.0;

const QString kAiFloatingDockGeometryKey = QStringLiteral("ui/floatingDocks/aiGeometry");
const QString kToolboxFloatingDockGeometryKey = QStringLiteral("ui/floatingDocks/toolboxGeometry");

using gt::util::decodeExceptionText;

class ViewCubeWidget final : public QWidget {
public:
    struct ViewTarget {
        float yawDeg = 34.0f;
        float pitchDeg = 24.0f;
    };

    explicit ViewCubeWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMouseTracking(true);
        setCursor(Qt::PointingHandCursor);
        setToolTip(QCoreApplication::translate("CGCS", "视图立方体：点击面、边或角点切换对应视角"));
        setAttribute(Qt::WA_TranslucentBackground, true);
    }

    void setViewTargetCallback(std::function<void(ViewTarget)> callback) {
        viewTargetCallback_ = std::move(callback);
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);

        const CubeGeometry cube = geometry();
        // 与视口背景同一中性灰色系且明度贴近背景顶部渐变，仅靠微弱明度差区分三个面。
        drawFace(painter,
                 cube.front,
                 faceFill(Zone::FrontFace, QColor(35, 42, 50)),
                 Zone::FrontFace,
                 QStringLiteral("前"));
        drawFace(painter,
                 cube.right,
                 faceFill(Zone::RightFace, QColor(27, 33, 40)),
                 Zone::RightFace,
                 QStringLiteral("右"));
        drawFace(painter,
                 cube.top,
                 faceFill(Zone::TopFace, QColor(47, 55, 65)),
                 Zone::TopFace,
                 QStringLiteral("顶"));

        painter.setPen(QPen(QColor(96, 110, 124, 175), 1.2));
        painter.setBrush(Qt::NoBrush);
        painter.drawPath(cube.outline);
        drawActiveEdgeOrCorner(painter, cube);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        const Zone zone = zoneAt(event->position());
        if (hoveredZone_ != zone) {
            hoveredZone_ = zone;
            update();
        }
    }

    void leaveEvent(QEvent*) override {
        if (hoveredZone_ != Zone::None) {
            hoveredZone_ = Zone::None;
            update();
        }
    }

    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() != Qt::LeftButton || !viewTargetCallback_) {
            return;
        }
        const Zone zone = zoneAt(event->position());
        if (zone == Zone::None) {
            return;
        }
        activeZone_ = zone;
        viewTargetCallback_(targetForZone(zone));
        update();
    }

private:
    enum class Zone {
        None,
        TopFace,
        FrontFace,
        RightFace,
        TopFrontEdge,
        TopRightEdge,
        FrontRightEdge,
        TopFrontCorner,
        TopRightCorner,
        FrontRightCorner,
        TopFrontRightCorner
    };

    struct CubeGeometry {
        QPolygonF top;
        QPolygonF front;
        QPolygonF right;
        QPainterPath outline;
        QPointF topPoint;
        QPointF rightTop;
        QPointF center;
        QPointF leftTop;
        QPointF leftBottom;
        QPointF bottom;
        QPointF rightBottom;
    };

    CubeGeometry geometry() const {
        const double s = static_cast<double>(std::min(width(), height()));
        const QPointF offset((width() - s) * 0.5, (height() - s) * 0.5);
        auto pt = [s, offset](double x, double y) {
            return QPointF(offset.x() + x * s, offset.y() + y * s);
        };

        CubeGeometry cube;
        cube.topPoint = pt(0.50, 0.10);
        cube.rightTop = pt(0.83, 0.29);
        cube.center = pt(0.50, 0.48);
        cube.leftTop = pt(0.17, 0.29);
        cube.leftBottom = pt(0.17, 0.66);
        cube.bottom = pt(0.50, 0.85);
        cube.rightBottom = pt(0.83, 0.66);

        cube.top << cube.topPoint << cube.rightTop << cube.center << cube.leftTop;
        cube.front << cube.leftTop << cube.center << cube.bottom << cube.leftBottom;
        cube.right << cube.rightTop << cube.rightBottom << cube.bottom << cube.center;

        cube.outline.addPolygon(QPolygonF{cube.topPoint,
                                          cube.rightTop,
                                          cube.rightBottom,
                                          cube.bottom,
                                          cube.leftBottom,
                                          cube.leftTop,
                                          cube.topPoint});
        cube.outline.moveTo(cube.leftTop);
        cube.outline.lineTo(cube.center);
        cube.outline.lineTo(cube.rightTop);
        cube.outline.moveTo(cube.center);
        cube.outline.lineTo(cube.bottom);

        return cube;
    }

    Zone zoneAt(const QPointF& point) const {
        const CubeGeometry cube = geometry();
        const double s = static_cast<double>(std::min(width(), height()));
        const double vertexRadius = std::max(4.5, s * 0.085);
        const double edgeRadius = std::max(4.0, s * 0.070);

        const QVector<std::pair<Zone, QPointF>> vertices = {
            {Zone::TopFrontRightCorner, cube.center},
            {Zone::TopFrontEdge, cube.leftTop},
            {Zone::TopRightEdge, cube.rightTop},
            {Zone::FrontRightEdge, cube.bottom}
        };
        for (const auto& [zone, vertex] : vertices) {
            if (QLineF(point, vertex).length() <= vertexRadius) {
                return zone;
            }
        }

        const QVector<std::tuple<Zone, QPointF, QPointF>> edges = {
            {Zone::TopFrontEdge, cube.leftTop, cube.center},
            {Zone::TopFrontEdge, cube.topPoint, cube.leftTop},
            {Zone::TopRightEdge, cube.center, cube.rightTop},
            {Zone::TopRightEdge, cube.topPoint, cube.rightTop},
            {Zone::FrontRightEdge, cube.center, cube.bottom},
            {Zone::FrontRightEdge, cube.bottom, cube.rightBottom},
            {Zone::FrontRightEdge, cube.leftBottom, cube.bottom}
        };
        for (const auto& [zone, a, b] : edges) {
            if (distanceToSegment(point, a, b) <= edgeRadius) {
                return zone;
            }
        }

        if (cube.top.containsPoint(point, Qt::OddEvenFill)) {
            return Zone::TopFace;
        }
        if (cube.front.containsPoint(point, Qt::OddEvenFill)) {
            return Zone::FrontFace;
        }
        if (cube.right.containsPoint(point, Qt::OddEvenFill)) {
            return Zone::RightFace;
        }
        return Zone::None;
    }

    QColor faceFill(Zone zone, const QColor& base) const {
        QColor color = base;
        if (activeZone_ == zone) {
            color = QColor(47, 111, 237, 238);
        } else if (hoveredZone_ == zone) {
            color = base.lighter(126);
            color.setAlpha(238);
        } else {
            color.setAlpha(214);
        }
        return color;
    }

    void drawFace(QPainter& painter,
                  const QPolygonF& polygon,
                  const QColor& fill,
                  Zone zone,
                  const QString& label) const {
        const bool active = activeZone_ == zone;
        painter.setPen(QPen(active ? QColor(167, 215, 255, 245) : QColor(96, 110, 124, 175),
                            active ? 1.8 : 1.1));
        painter.setBrush(fill);
        painter.drawPolygon(polygon);

        QFont labelFont = painter.font();
        labelFont.setBold(true);
        labelFont.setPointSizeF(8.5 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(labelFont);
        painter.setPen(QColor(203, 213, 222));
        const QString face = gt::ui::isEnglish()
            ? (label == QStringLiteral("前") ? QStringLiteral("F") : label == QStringLiteral("右")
                   ? QStringLiteral("R") : QStringLiteral("T"))
            : label;
        painter.drawText(polygon.boundingRect(), Qt::AlignCenter, face);
    }

    void drawActiveEdgeOrCorner(QPainter& painter, const CubeGeometry& cube) const {
        const Zone zone = hoveredZone_ != Zone::None ? hoveredZone_ : activeZone_;
        const bool active = activeZone_ == zone;
        const QColor color = active ? QColor(47, 111, 237, 245) : QColor(148, 201, 232, 220);
        painter.setPen(QPen(color, active ? 4.0 : 2.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(QColor(color.red(), color.green(), color.blue(), active ? 235 : 170));

        switch (zone) {
        case Zone::TopFrontEdge:
            painter.drawLine(cube.leftTop, cube.center);
            painter.drawEllipse(cube.leftTop, active ? 4.2 : 3.5, active ? 4.2 : 3.5);
            break;
        case Zone::TopRightEdge:
            painter.drawLine(cube.center, cube.rightTop);
            painter.drawEllipse(cube.rightTop, active ? 4.2 : 3.5, active ? 4.2 : 3.5);
            break;
        case Zone::FrontRightEdge:
            painter.drawLine(cube.center, cube.bottom);
            painter.drawEllipse(cube.bottom, active ? 4.2 : 3.5, active ? 4.2 : 3.5);
            break;
        case Zone::TopFrontRightCorner:
            painter.drawEllipse(cube.center, 4.4, 4.4);
            break;
        default:
            break;
        }
    }

    double distanceToSegment(const QPointF& point, const QPointF& a, const QPointF& b) const {
        const QPointF ab = b - a;
        const QPointF ap = point - a;
        const double ab2 = QPointF::dotProduct(ab, ab);
        if (ab2 <= 1.0e-9) {
            return QLineF(point, a).length();
        }
        const double t = std::clamp(QPointF::dotProduct(ap, ab) / ab2, 0.0, 1.0);
        const QPointF closest = a + ab * t;
        return QLineF(point, closest).length();
    }

    ViewTarget targetForZone(Zone zone) const {
        switch (zone) {
        case Zone::TopFace:
            return ViewTarget{0.0f, 89.0f};
        case Zone::FrontFace:
            return ViewTarget{0.0f, 0.0f};
        case Zone::RightFace:
            return ViewTarget{90.0f, 0.0f};
        case Zone::TopFrontEdge:
        case Zone::TopFrontCorner:
            return ViewTarget{0.0f, 45.0f};
        case Zone::TopRightEdge:
        case Zone::TopRightCorner:
            return ViewTarget{90.0f, 45.0f};
        case Zone::FrontRightEdge:
        case Zone::FrontRightCorner:
            return ViewTarget{45.0f, 0.0f};
        case Zone::TopFrontRightCorner:
            return ViewTarget{45.0f, 30.0f};
        case Zone::None:
            break;
        }
        return ViewTarget{34.0f, 24.0f};
    }

    Zone hoveredZone_ = Zone::None;
    Zone activeZone_ = Zone::None;
    std::function<void(ViewTarget)> viewTargetCallback_;
};

class ToolboxCardFrame : public QFrame {
public:
    explicit ToolboxCardFrame(QWidget* parent = nullptr)
        : QFrame(parent) {}

    std::function<void()> onClicked;

protected:
    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event != nullptr
            && event->button() == Qt::LeftButton
            && rect().contains(event->pos())
            && onClicked) {
            onClicked();
        }
        QFrame::mouseReleaseEvent(event);
    }
};

QJsonObject circularTubeSectionParameters(const QJsonObject& section) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    double outerDiameter = section.value(QStringLiteral("outerDiameter_m")).toDouble(0.0);
    if (!(outerDiameter > 0.0)) {
        outerDiameter = section.value(QStringLiteral("outerDiameterMm")).toDouble(0.0) * 1.0e-3;
    }
    double thickness = section.value(QStringLiteral("thickness_m")).toDouble(0.0);
    if (!(thickness > 0.0)) {
        thickness = section.value(QStringLiteral("thicknessMm")).toDouble(0.0) * 1.0e-3;
    }
    double innerDiameter = section.value(QStringLiteral("innerDiameter_m")).toDouble(-1.0);
    if (!(innerDiameter >= 0.0)) {
        innerDiameter = std::max(0.0, outerDiameter - 2.0 * thickness);
    }
    parameters.insert(QStringLiteral("outerDiameter"), std::max(0.0, outerDiameter));
    parameters.insert(QStringLiteral("innerDiameter"), std::clamp(innerDiameter, 0.0, std::max(0.0, outerDiameter)));
    return parameters;
}

QJsonObject circularSolidSectionParametersFromArea(double area) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    const double diameter = area > 0.0 && std::isfinite(area)
                                ? std::sqrt(4.0 * area / 3.14159265358979323846)
                                : 0.0;
    parameters.insert(QStringLiteral("outerDiameter"), diameter);
    parameters.insert(QStringLiteral("innerDiameter"), 0.0);
    return parameters;
}

struct ElementFamilyCounts {
    int lineCount = 0;
    int membraneCount = 0;
};

ElementFamilyCounts countElementFamilies(const gt::model::GuiModel* model, const QVector<int>& elementIds) {
    ElementFamilyCounts counts;
    if (model == nullptr) {
        return counts;
    }
    QSet<int> selectedIds(elementIds.begin(), elementIds.end());
    selectedIds.remove(0);
    if (selectedIds.isEmpty()) {
        return counts;
    }
    for (const auto& element : model->elements()) {
        if (!selectedIds.contains(element.id)) {
            continue;
        }
        if (gt::model::isMembraneElement(element)) {
            ++counts.membraneCount;
        } else {
            ++counts.lineCount;
        }
    }
    return counts;
}

QString elementFamilySelectionText(const gt::model::GuiModel* model,
                                   const QVector<int>& elementIds,
                                   const QString& lineLabel,
                                   const QString& membraneLabel) {
    const ElementFamilyCounts counts = countElementFamilies(model, elementIds);
    QStringList parts;
    if (counts.lineCount > 0) {
        parts << QStringLiteral("%1 %2").arg(counts.lineCount).arg(lineLabel);
    }
    if (counts.membraneCount > 0) {
        parts << QStringLiteral("%1 %2").arg(counts.membraneCount).arg(membraneLabel);
    }
    return parts.join(QStringLiteral(" | "));
}

QSet<int> availableDrivenInflationLoadIdSet(const gt::model::GuiModel& sourceModel) {
    QSet<int> ids;
    for (const gt::model::InflationLoad& load : sourceModel.inflationLoads()) {
        if (load.pressureMode == gt::model::InflationPressureMode::SealedGas) {
            ids.insert(load.id);
        }
    }
    return ids;
}

struct TaskTreeSelectionSnapshot {
    enum class Domain {
        None,
        Design,
        Analysis
    };

    Domain domain = Domain::None;
    int taskId = 0;
    QString previewKind;
};

TaskTreeSelectionSnapshot captureTaskTreeSelection(QTreeWidget* tree) {
    TaskTreeSelectionSnapshot snapshot;
    if (tree == nullptr) {
        return snapshot;
    }

    QTreeWidgetItem* current = tree->currentItem();
    if (current == nullptr) {
        return snapshot;
    }

    snapshot.previewKind = current->data(0, kTaskPreviewKindRole).toString();
    QTreeWidgetItem* item = current;
    while (item != nullptr) {
        const QString itemKind = item->data(0, kTaskItemKindRole).toString();
        if (itemKind == QStringLiteral("analysis_task")) {
            snapshot.domain = TaskTreeSelectionSnapshot::Domain::Analysis;
            snapshot.taskId = item->data(0, kTaskIdRole).toInt();
            break;
        }
        if (itemKind == QStringLiteral("task")) {
            snapshot.domain = TaskTreeSelectionSnapshot::Domain::Design;
            snapshot.taskId = item->data(0, kTaskIdRole).toInt();
            break;
        }
        item = item->parent();
    }
    return snapshot;
}

QTreeWidgetItem* findTaskTreePreviewItem(QTreeWidget* tree,
                                         int taskId,
                                         const QString& itemKind,
                                         const QString& previewKind) {
    if (tree == nullptr || taskId <= 0 || itemKind.isEmpty() || previewKind.isEmpty()) {
        return nullptr;
    }

    QTreeWidgetItemIterator iterator(tree);
    while (*iterator != nullptr) {
        QTreeWidgetItem* item = *iterator;
        if (item->data(0, kTaskItemKindRole).toString() == itemKind
            && item->data(0, kTaskIdRole).toInt() == taskId
            && item->data(0, kTaskPreviewKindRole).toString() == previewKind) {
            return item;
        }
        ++iterator;
    }
    return nullptr;
}

QTreeWidgetItem* restoreTaskTreeSelectionItem(QTreeWidget* tree,
                                              const TaskTreeSelectionSnapshot& snapshot) {
    if (tree == nullptr || snapshot.taskId <= 0) {
        return nullptr;
    }

    if (snapshot.domain == TaskTreeSelectionSnapshot::Domain::Analysis) {
        if (QTreeWidgetItem* preview =
                findTaskTreePreviewItem(tree,
                                        snapshot.taskId,
                                        QStringLiteral("analysis_preview"),
                                        snapshot.previewKind)) {
            return preview;
        }
        if (QTreeWidgetItem* group =
                findTaskTreePreviewItem(tree,
                                        snapshot.taskId,
                                        QStringLiteral("analysis_result_group"),
                                        snapshot.previewKind)) {
            return group;
        }
        return findAnalysisTaskTreeItem(tree, snapshot.taskId);
    }

    if (snapshot.domain == TaskTreeSelectionSnapshot::Domain::Design) {
        if (QTreeWidgetItem* preview =
                findTaskTreePreviewItem(tree,
                                        snapshot.taskId,
                                        QStringLiteral("preview"),
                                        snapshot.previewKind)) {
            return preview;
        }
        if (QTreeWidgetItem* group =
                findTaskTreePreviewItem(tree,
                                        snapshot.taskId,
                                        QStringLiteral("result_group"),
                                        snapshot.previewKind)) {
            return group;
        }
        if (QTreeWidgetItem* taskPreview =
                findTaskTreePreviewItem(tree,
                                        snapshot.taskId,
                                        QStringLiteral("task"),
                                        snapshot.previewKind)) {
            return taskPreview;
        }
        return findDesignTaskTreeItem(tree, snapshot.taskId);
    }

    return nullptr;
}

QString localizedResultClearTitle(const QString& title, const QString& fallback) {
    const QString key = title.trimmed();
    if (key.isEmpty()) {
        return fallback;
    }
    if (key == QStringLiteral("Modify Model")) return QCoreApplication::translate("CGCS", "修改模型");
    if (key == QStringLiteral("Modify Design")) return QCoreApplication::translate("CGCS", "修改设计");
    if (key == QStringLiteral("Run Design")) return QCoreApplication::translate("CGCS", "运行设计");
    if (key == QStringLiteral("Clear Model")) return QCoreApplication::translate("CGCS", "清空模型");
    if (key == QStringLiteral("Clear Design")) return QCoreApplication::translate("CGCS", "清空设计");
    if (key == QStringLiteral("Apply Designed Model")) return QCoreApplication::translate("CGCS", "应用设计模型");
    if (key == QStringLiteral("Import Model")) return QStringLiteral("导入模型");
    if (key == QStringLiteral("New Project")) return QStringLiteral("新建项目");
    if (key == QStringLiteral("Open Project")) return QStringLiteral("打开项目");
    return gt::ui::zhText(key);
}

QColor taskStatusColor(const QString& rawStatus) {
    const QString status = rawStatus.trimmed().toLower();
    if (status == QStringLiteral("completed")) {
        return QColor(QStringLiteral("#22c55e"));
    }
    if (status == QStringLiteral("skipped")) {
        return QColor(QStringLiteral("#f59e0b"));
    }
    if (status == QStringLiteral("failed")) {
        return QColor(QStringLiteral("#f05252"));
    }
    if (status == QStringLiteral("running")) {
        return QColor(QStringLiteral("#38bdf8"));
    }
    if (status == QStringLiteral("stopped")) {
        return QColor(QStringLiteral("#fb923c"));
    }
    return QColor(QStringLiteral("#14b8a6"));
}

QString compactTaskStatusText(const QString& rawStatus) {
    const QString status = rawStatus.trimmed().toLower();
    if (status == QStringLiteral("completed")) {
        return QStringLiteral("Done");
    }
    if (status == QStringLiteral("skipped")) {
        return QStringLiteral("Skipped");
    }
    if (status == QStringLiteral("failed")) {
        return QStringLiteral("Failed");
    }
    if (status == QStringLiteral("running")) {
        return QStringLiteral("Running");
    }
    if (status == QStringLiteral("stopped")) {
        return QStringLiteral("Stopped");
    }
    return QStringLiteral("Pending");
}

QString singleColumnTaskLabel(const QString& title, const QString& rawStatus) {
    const QString cleanTitle = title.trimmed().isEmpty() ? QStringLiteral("Task") : title.trimmed();
    return QStringLiteral("%1 [%2]")
        .arg(gt::ui::zhText(cleanTitle), gt::ui::zhText(compactTaskStatusText(rawStatus)));
}

QIcon taskStatusIndicatorIcon(const QString& rawStatus, bool emphasize = false) {
    // 1x 位图在高 DPI 屏上会被拉伸补齐 devicePixelRatio，圆点边缘发糊；
    // 按 4x 过采样并声明像素比，QIcon 绘制时平滑缩到目标分辨率。
    const int iconSize = emphasize ? 12 : 10;
    constexpr int kOversample = 4;
    QPixmap pixmap(iconSize * kOversample, iconSize * kOversample);
    pixmap.setDevicePixelRatio(kOversample);
    pixmap.fill(Qt::transparent);

    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    const QColor color = taskStatusColor(rawStatus);

    const QPointF center(iconSize / 2.0, iconSize / 2.0);
    const qreal radius = emphasize ? 4.2 : 3.6;
    painter.setPen(Qt::NoPen);
    painter.setBrush(color);
    painter.drawEllipse(center, radius, radius);

    return QIcon(pixmap);
}

void applyTaskItemStatusColor(QTreeWidgetItem* item, const QString& status, bool emphasize = false) {
    if (item == nullptr) {
        return;
    }
    const QColor statusColor = taskStatusColor(status);
    item->setIcon(0, taskStatusIndicatorIcon(status, emphasize));
    item->setForeground(0, QBrush(emphasize ? QColor(QStringLiteral("#dde5ec"))
                                            : QColor(QStringLiteral("#aab6c2"))));

    QFont nameFont = item->font(0);
    nameFont.setFamily(QStringLiteral("Microsoft YaHei"));
    nameFont.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
    nameFont.setBold(false);
    item->setFont(0, nameFont);
    Q_UNUSED(statusColor);
}

void applyTaskNoteAppearance(QTreeWidgetItem* item) {
    if (item == nullptr) {
        return;
    }
    item->setForeground(0, QBrush(QColor(QStringLiteral("#8a97a4"))));
    QFont noteFont = item->font(0);
    noteFont.setFamily(QStringLiteral("Microsoft YaHei"));
    noteFont.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    noteFont.setBold(false);
    item->setFont(0, noteFont);
}

void applyTaskSectionAppearance(QTreeWidgetItem* item, bool emphasize = false) {
    if (item == nullptr) {
        return;
    }
    item->setForeground(0, QBrush(emphasize ? QColor(QStringLiteral("#c9d3dc"))
                                            : QColor(QStringLiteral("#9aa7b4"))));
    QFont font = item->font(0);
    font.setFamily(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
    font.setBold(false);
    item->setFont(0, font);
}

void applyTaskSubsectionAppearance(QTreeWidgetItem* item, bool emphasize = false) {
    if (item == nullptr) {
        return;
    }
    item->setForeground(0, QBrush(emphasize ? QColor(QStringLiteral("#c9d3dc"))
                                            : QColor(QStringLiteral("#9aa7b4"))));
    QFont font = item->font(0);
    font.setFamily(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    font.setBold(emphasize);
    item->setFont(0, font);
}

void expandModelTreeAncestors(QTreeView* tree, const QModelIndex& index) {
    if (tree == nullptr || !index.isValid()) {
        return;
    }
    QVector<QModelIndex> ancestors;
    for (QModelIndex parentIndex = index.parent(); parentIndex.isValid(); parentIndex = parentIndex.parent()) {
        ancestors.push_back(parentIndex);
    }
    for (auto it = ancestors.crbegin(); it != ancestors.crend(); ++it) {
        tree->expand(*it);
    }
}

QString symbolFileName(const QString& symbolKey) {
    const QString key = symbolKey.trimmed().toLower();
    if (key == QStringLiteral("new project")) return QStringLiteral("New project.png");
    if (key == QStringLiteral("project_import")) return QStringLiteral("project_import.png");
    if (key == QStringLiteral("project_save")) return QStringLiteral("project_save.png");
    if (key == QStringLiteral("save_as")) return QStringLiteral("project_save as.png");
    if (key == QStringLiteral("list")) return QStringLiteral("list.png");
    if (key == QStringLiteral("interface_scale")) return QStringLiteral("interface_scale.svg");
    if (key == QStringLiteral("viewsettings")) return QStringLiteral("view setting.png");
    if (key == QStringLiteral("model_import")) return QStringLiteral("model_import.png");
    if (key == QStringLiteral("model_export")) return QStringLiteral("model_export.png");
    if (key == QStringLiteral("add")) return QStringLiteral("add.png");
    if (key == QStringLiteral("move")) return QStringLiteral("move.png");
    if (key == QStringLiteral("copy")) return QStringLiteral("copy.png");
    if (key == QStringLiteral("element")) return QStringLiteral("element.png");
    if (key == QStringLiteral("divide_cable")) return QStringLiteral("devide cable.png");
    if (key == QStringLiteral("connect_cables")) return QStringLiteral("connect cables.png");
    if (key == QStringLiteral("connect_nodes")) return QStringLiteral("connect nodes.png");
    if (key == QStringLiteral("realjoint")) return QStringLiteral("realjoint.png");
    if (key == QStringLiteral("membrane")) return QStringLiteral("membrane.png");
    if (key == QStringLiteral("load")) return QStringLiteral("load.png");
    if (key == QStringLiteral("constraint")) return QStringLiteral("constraint.png");
    if (key == QStringLiteral("ground")) return QStringLiteral("ground.png");
    if (key == QStringLiteral("super_element")) return QStringLiteral("fream.png");
    if (key == QStringLiteral("beam")) return QStringLiteral("beam.png");
    if (key == QStringLiteral("group")) return QStringLiteral("group.png");
    if (key == QStringLiteral("edit")) return QStringLiteral("edit.png");
    if (key == QStringLiteral("delete")) return QStringLiteral("delete.png");
    if (key == QStringLiteral("delete_useless_nodes")) return QStringLiteral("delete useless nodes.png");
    if (key == QStringLiteral("clear")) return QStringLiteral("clear.png");
    if (key == QStringLiteral("shape")) return QStringLiteral("shape.png");
    if (key == QStringLiteral("topologyfinding")) return QStringLiteral("topologyfinding.png");
    if (key == QStringLiteral("formfind")) return QStringLiteral("formfind.png");
    if (key == QStringLiteral("forcefinding")) return QStringLiteral("forcefinding.png");
    if (key == QStringLiteral("play")) return QStringLiteral("play.png");
    if (key == QStringLiteral("stop")) return QStringLiteral("stop.png");
    if (key == QStringLiteral("drive")) return QStringLiteral("drive.png");
    if (key == QStringLiteral("occupy")) return QStringLiteral("occupy.png");
    if (key == QStringLiteral("drivensimulation")) return QStringLiteral("drive.png");
    if (key == QStringLiteral("static")) return QStringLiteral("static.png");
    if (key == QStringLiteral("modal")) return QStringLiteral("modal_analysis.png");
    if (key == QStringLiteral("dynamic")) return QStringLiteral("dynamic.png");
    return QString();
}

QIcon loadSymbolIcon(const QString& symbolKey) {
    const QString normalizedKey = symbolKey.trimmed().toLower();
    static QHash<QString, QIcon> unifiedIconCache;
    const auto unifiedCached = unifiedIconCache.constFind(normalizedKey);
    if (unifiedCached != unifiedIconCache.constEnd()) {
        return unifiedCached.value();
    }
    const QIcon unifiedIcon = gt::ui::cgcsIcon(normalizedKey);
    if (!unifiedIcon.isNull()) {
        unifiedIconCache.insert(normalizedKey, unifiedIcon);
        return unifiedIcon;
    }

    const QString fileName = symbolFileName(symbolKey);
    if (fileName.isEmpty()) {
        return QIcon();
    }
    // 深色主题适配：符号图标多为黑色线稿，直接放在暗色界面上不可见。
    // 黑色线稿统一染成浅灰（SourceIn 保留 alpha 形状），彩色图标按比例提亮。
    static QHash<QString, QIcon> tintedIconCache;
    const auto cached = tintedIconCache.constFind(fileName);
    if (cached != tintedIconCache.constEnd()) {
        return cached.value();
    }
    const QString path = QStringLiteral(":/symbols/%1").arg(fileName);
    QImage source(path);
    if (source.isNull()) {
        return QIcon(path);
    }
    source = source.convertToFormat(QImage::Format_ARGB32);
    qint64 luminanceSum = 0;
    qint64 opaqueCount = 0;
    for (int y = 0; y < source.height(); ++y) {
        const QRgb* row = reinterpret_cast<const QRgb*>(source.constScanLine(y));
        for (int x = 0; x < source.width(); ++x) {
            if (qAlpha(row[x]) > 40) {
                luminanceSum += qGray(row[x]);
                ++opaqueCount;
            }
        }
    }
    const bool darkGlyph = opaqueCount > 0 && (luminanceSum / opaqueCount) < 60;
    QImage tinted = source;
    QImage disabled = source;
    if (darkGlyph) {
        QPainter painter(&tinted);
        painter.setCompositionMode(QPainter::CompositionMode_SourceIn);
        painter.fillRect(tinted.rect(), QColor(0xc3, 0xcd, 0xd7));
        painter.end();
        QPainter dimPainter(&disabled);
        dimPainter.setCompositionMode(QPainter::CompositionMode_SourceIn);
        dimPainter.fillRect(disabled.rect(), QColor(0x5c, 0x68, 0x73));
        dimPainter.end();
    } else {
        for (int y = 0; y < tinted.height(); ++y) {
            QRgb* row = reinterpret_cast<QRgb*>(tinted.scanLine(y));
            QRgb* dimRow = reinterpret_cast<QRgb*>(disabled.scanLine(y));
            for (int x = 0; x < tinted.width(); ++x) {
                const QRgb px = row[x];
                const int a = qAlpha(px);
                if (a == 0) {
                    continue;
                }
                const int r = qRed(px) + ((255 - qRed(px)) * 35) / 100;
                const int g = qGreen(px) + ((255 - qGreen(px)) * 35) / 100;
                const int b = qBlue(px) + ((255 - qBlue(px)) * 35) / 100;
                row[x] = qRgba(r, g, b, a);
                const int gray = 0x5c + (qGray(px) * 20) / 255;
                dimRow[x] = qRgba(gray, gray + 6, gray + 12, a);
            }
        }
    }
    QIcon icon;
    icon.addPixmap(QPixmap::fromImage(tinted), QIcon::Normal);
    icon.addPixmap(QPixmap::fromImage(tinted), QIcon::Active);
    icon.addPixmap(QPixmap::fromImage(disabled), QIcon::Disabled);
    tintedIconCache.insert(fileName, icon);
    return icon;
}

QIcon makeViewToolIcon(const QString& toolKey) {
    const QIcon unifiedIcon = gt::ui::cgcsIcon(QStringLiteral("view.") + toolKey.trimmed().toLower());
    if (!unifiedIcon.isNull()) {
        return unifiedIcon;
    }

    QPixmap pixmap(48, 48);
    pixmap.fill(Qt::transparent);

    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);

    const QColor ink(248, 252, 255);
    const QColor accent(186, 224, 255);
    QPen pen(ink, 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);

    const QString key = toolKey.trimmed().toLower();
    if (key == QStringLiteral("sel")) {
        QPolygonF cursor;
        cursor << QPointF(15, 9) << QPointF(34, 27) << QPointF(25, 29)
               << QPointF(30, 40) << QPointF(24, 42) << QPointF(19, 31)
               << QPointF(12, 38);
        painter.setBrush(QColor(248, 252, 255, 230));
        painter.drawPolygon(cursor);
    } else if (key == QStringLiteral("pan")) {
        painter.drawLine(QPointF(24, 10), QPointF(24, 38));
        painter.drawLine(QPointF(10, 24), QPointF(38, 24));
        painter.setBrush(ink);
        painter.drawPolygon(QPolygonF{QPointF(24, 7), QPointF(19, 14), QPointF(29, 14)});
        painter.drawPolygon(QPolygonF{QPointF(24, 41), QPointF(19, 34), QPointF(29, 34)});
        painter.drawPolygon(QPolygonF{QPointF(7, 24), QPointF(14, 19), QPointF(14, 29)});
        painter.drawPolygon(QPolygonF{QPointF(41, 24), QPointF(34, 19), QPointF(34, 29)});
    } else if (key == QStringLiteral("rot")) {
        painter.drawArc(QRectF(11, 11, 26, 26), 35 * 16, 265 * 16);
        painter.setBrush(ink);
        painter.drawPolygon(QPolygonF{QPointF(35, 11), QPointF(39, 22), QPointF(29, 18)});
    } else if (key == QStringLiteral("zoo")) {
        painter.drawEllipse(QPointF(21, 20), 10, 10);
        painter.drawLine(QPointF(29, 28), QPointF(39, 38));
        painter.drawLine(QPointF(15, 20), QPointF(27, 20));
        painter.drawLine(QPointF(21, 14), QPointF(21, 26));
    } else if (key == QStringLiteral("fit")) {
        painter.drawRect(QRectF(13, 13, 22, 22));
        painter.drawLine(QPointF(8, 8), QPointF(17, 8));
        painter.drawLine(QPointF(8, 8), QPointF(8, 17));
        painter.drawLine(QPointF(40, 8), QPointF(31, 8));
        painter.drawLine(QPointF(40, 8), QPointF(40, 17));
        painter.drawLine(QPointF(8, 40), QPointF(17, 40));
        painter.drawLine(QPointF(8, 40), QPointF(8, 31));
        painter.drawLine(QPointF(40, 40), QPointF(31, 40));
        painter.drawLine(QPointF(40, 40), QPointF(40, 31));
    } else if (key == QStringLiteral("iso")) {
        QPolygonF top;
        top << QPointF(24, 8) << QPointF(38, 16) << QPointF(24, 24) << QPointF(10, 16);
        QPolygonF left;
        left << QPointF(10, 16) << QPointF(24, 24) << QPointF(24, 40) << QPointF(10, 32);
        QPolygonF right;
        right << QPointF(38, 16) << QPointF(24, 24) << QPointF(24, 40) << QPointF(38, 32);
        painter.setBrush(QColor(248, 252, 255, 34));
        painter.drawPolygon(top);
        painter.setBrush(QColor(248, 252, 255, 18));
        painter.drawPolygon(left);
        painter.drawPolygon(right);
    } else {
        const bool isTop = key == QStringLiteral("top");
        const bool isFront = key == QStringLiteral("fro");
        painter.setPen(QPen(ink, 2.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        if (isTop) {
            painter.drawEllipse(QPointF(24, 24), 13, 13);
            painter.drawLine(QPointF(11, 24), QPointF(37, 24));
            painter.drawLine(QPointF(24, 11), QPointF(24, 37));
        } else if (isFront) {
            painter.drawRect(QRectF(12, 12, 24, 24));
            painter.drawLine(QPointF(12, 24), QPointF(36, 24));
            painter.drawLine(QPointF(24, 12), QPointF(24, 36));
        } else {
            painter.drawRect(QRectF(16, 10, 16, 28));
            painter.drawLine(QPointF(24, 10), QPointF(24, 38));
            painter.drawLine(QPointF(16, 24), QPointF(32, 24));
        }
        painter.setPen(QPen(accent, 2.0));
        QFont font = painter.font();
        font.setBold(true);
        font.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(font);
        painter.drawText(QRectF(0, 31, 48, 14),
                         Qt::AlignCenter,
                         isTop ? QStringLiteral("TOP") : (isFront ? QStringLiteral("FR") : QStringLiteral("R")));
    }

    return QIcon(pixmap);
}

QString viewToolDescription(const QString& toolKey) {
    const QString key = toolKey.trimmed().toLower();
    if (key == QStringLiteral("sel")) return gt::ui::zhText(QStringLiteral("Interaction: Select"));
    if (key == QStringLiteral("pan")) return gt::ui::zhText(QStringLiteral("Interaction: Pan"));
    if (key == QStringLiteral("rot")) return gt::ui::zhText(QStringLiteral("Interaction: Rotate"));
    if (key == QStringLiteral("zoo")) return gt::ui::zhText(QStringLiteral("Interaction: Zoom box"));
    if (key == QStringLiteral("fit")) return gt::ui::zhText(QStringLiteral("View preset: Fit"));
    if (key == QStringLiteral("iso")) return gt::ui::zhText(QStringLiteral("View preset: Isometric"));
    if (key == QStringLiteral("top")) return gt::ui::zhText(QStringLiteral("View preset: Top"));
    if (key == QStringLiteral("fro")) return gt::ui::zhText(QStringLiteral("View preset: Front"));
    if (key == QStringLiteral("rig")) return gt::ui::zhText(QStringLiteral("View preset: Right"));
    return toolKey;
}

QString workspaceTabDescription(const QString& tabText) {
    const QString key = tabText.trimmed().toLower();
    if (key == QStringLiteral("几何")) return QStringLiteral("几何工作区：三维实体建模，生成与结构模型关联的刚体");
    if (key == QStringLiteral("modelling") || key == QStringLiteral("结构")) return gt::ui::zhText(QStringLiteral("Switch to the modelling workspace"));
    if (key == QStringLiteral("design") || key == QStringLiteral("形态")) return gt::ui::zhText(QStringLiteral("Switch to the design workspace"));
    if (key == QStringLiteral("analysis") || key == QStringLiteral("分析 / 后处理")) return gt::ui::zhText(QStringLiteral("Switch to the analysis workspace"));
    if (key == QStringLiteral("agent") || key == QStringLiteral("智能体")) return QStringLiteral("打开或隐藏AI助手窗口");
    return tabText;
}

QString viewportOverlayDescription(const QString& overlayKey) {
    const QString key = overlayKey.trimmed().toUpper();
    if (key == QStringLiteral("VIS")) return QStringLiteral("选择绘图区显示内容");
    if (key == QStringLiteral("RD")) return gt::ui::zhText(QStringLiteral("Display: Reset"));
    if (key == QStringLiteral("ND")) return gt::ui::zhText(QStringLiteral("Display: Nodes"));
    if (key == QStringLiteral("REF")) return gt::ui::zhText(QStringLiteral("Display: Reference model"));
    if (key == QStringLiteral("VAL")) return gt::ui::zhText(QStringLiteral("Display: Result values"));
    if (key == QStringLiteral("CN")) return gt::ui::zhText(QStringLiteral("Display: Constraints"));
    if (key == QStringLiteral("LD")) return gt::ui::zhText(QStringLiteral("Display: Loads"));
    if (key == QStringLiteral("MEM")) return gt::ui::zhText(QStringLiteral("Display: Membranes"));
    if (key == QStringLiteral("GD")) return gt::ui::zhText(QStringLiteral("Display: Ground"));
    if (key == QStringLiteral("AX")) return gt::ui::zhText(QStringLiteral("Display: Axis triad"));
    if (key == QStringLiteral("ID")) return gt::ui::zhText(QStringLiteral("Display: IDs"));
    if (key == QStringLiteral("SEL")) return QStringLiteral("只显示选中的节点和单元");
    if (key == QStringLiteral("SL")) return QStringLiteral("显示摩擦滑动方向");
    if (key == QStringLiteral("SEC")) return QStringLiteral("3D显示：真实截面与实体边线");
    return overlayKey;
}

bool isActiveSubnode(const gt::model::GuiModel& guiModel, int subnodeId) {
    const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
    return subnode != nullptr && subnode->active;
}

QVector<int> filterActiveSubnodeIds(const gt::model::GuiModel& guiModel, const QVector<int>& subnodeIds) {
    QVector<int> activeIds;
    activeIds.reserve(subnodeIds.size());
    QSet<int> seen;
    seen.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (subnodeId > 0 && !seen.contains(subnodeId) && isActiveSubnode(guiModel, subnodeId)) {
            seen.insert(subnodeId);
            activeIds.push_back(subnodeId);
        }
    }
    return activeIds;
}

QVector<int> filterInteractiveSubnodeIds(const gt::model::GuiModel& guiModel, const QVector<int>& subnodeIds) {
    QVector<int> interactiveIds;
    interactiveIds.reserve(subnodeIds.size());
    QSet<int> seen;
    seen.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (subnodeId > 0 && !seen.contains(subnodeId) && isInteractiveSubnode(guiModel, subnodeId)) {
            seen.insert(subnodeId);
            interactiveIds.push_back(subnodeId);
        }
    }
    return interactiveIds;
}

QVector<int> ownerIdsFromSubnodeIds(const gt::model::GuiModel& guiModel, const QVector<int>& subnodeIds) {
    QVector<int> ownerIds;
    ownerIds.reserve(subnodeIds.size());
    QSet<int> seen;
    seen.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        const int ownerId = guiModel.ownerNodeIdForSubnode(subnodeId);
        if (ownerId > 0 && !seen.contains(ownerId)) {
            seen.insert(ownerId);
            ownerIds.push_back(ownerId);
        }
    }
    return ownerIds;
}

QString buildModelDiagnosticSummary(const gt::model::GuiModel& model,
                                    const QString& title,
                                    int maxWarnings = 12) {
    int subnodeCount = 0;
    for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
        subnodeCount += static_cast<int>(node.subnodes.size());
    }
    int lineElementCount = 0;
    int membraneElementCount = 0;
    for (const gt::model::Element& element : model.elements()) {
        if (gt::model::isMembraneElement(element)) {
            ++membraneElementCount;
        } else {
            ++lineElementCount;
        }
    }

    QStringList warnings;
    auto addWarning = [&warnings, maxWarnings](const QString& text) {
        if (warnings.size() < maxWarnings) {
            warnings.push_back(text);
        }
    };

    for (const gt::model::Element& element : model.elements()) {
        if (element.subnodeIds.size() < (gt::model::isMembraneElement(element) ? 3 : 2)) {
            addWarning(QCoreApplication::translate("CGCS", "单元 %1 的节点数量不足。").arg(element.id));
        }
        for (int subnodeId : element.subnodeIds) {
            if (model.findSubnode(subnodeId) == nullptr) {
                addWarning(QCoreApplication::translate("CGCS", "单元 %1 引用了不存在的子节点 %2。").arg(element.id).arg(subnodeId));
            }
        }
        if (gt::model::isAxialSpring(element)) {
            const auto error = gt::model::validateSpringSettings(gt::model::springSettings(element));
            if (!error.isEmpty()) addWarning(QStringLiteral("%1 #%2 · %3").arg(element.name).arg(element.id).arg(error));
        } else if (gt::model::isLineElement(element) && element.analysisType == 1 && !(element.stiffness > 0.0)) {
            addWarning(QCoreApplication::translate("CGCS", "线单元 %1 的轴向刚度不大于 0。").arg(element.id));
        }
    }
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (model.findSubnode(beam.startSubnodeId) == nullptr || model.findSubnode(beam.endSubnodeId) == nullptr) {
            addWarning(QCoreApplication::translate("CGCS", "梁单元 %1 的端点引用无效。").arg(beam.id));
        }
        if (!(beam.elasticModulus > 0.0) || !(beam.area > 0.0)) {
            addWarning(QCoreApplication::translate("CGCS", "梁单元 %1 的 E 或 A 不大于 0。").arg(beam.id));
        }
    }
    for (const gt::model::PointLoad& load : model.loads()) {
        if (model.findSubnode(load.targetSubnodeId) == nullptr) {
            addWarning(QCoreApplication::translate("CGCS", "点荷载 %1 引用了不存在的子节点 %2。").arg(load.id).arg(load.targetSubnodeId));
        }
    }
    for (const gt::model::LineLoad& load : model.lineLoads()) {
        const bool targetOk = load.targetKind == gt::model::LineLoadTargetKind::BeamElement
                                  ? model.findBeamElement(load.targetElementId) != nullptr
                                  : model.findElement(load.targetElementId) != nullptr;
        if (!targetOk) {
            addWarning(QCoreApplication::translate("CGCS", "线荷载 %1 的目标单元 %2 无效。").arg(load.id).arg(load.targetElementId));
        }
    }
    for (const gt::model::SurfaceLoad& load : model.surfaceLoads()) {
        if (load.projectedHullSubnodeIds.size() < 3) {
            addWarning(QCoreApplication::translate("CGCS", "面荷载 %1 的凸包节点不足。").arg(load.id));
        }
    }
    for (const gt::model::Constraint& constraint : model.constraints()) {
        for (int subnodeId : constraint.subnodeIds) {
            if (model.findSubnode(subnodeId) == nullptr) {
                addWarning(QCoreApplication::translate("CGCS", "约束 %1 引用了不存在的子节点 %2。").arg(constraint.id).arg(subnodeId));
            }
        }
    }

    QStringList lines;
    if (!title.trimmed().isEmpty()) {
        lines << title.trimmed();
    }
    lines << QCoreApplication::translate("CGCS", "节点对象：%1，子节点：%2").arg(model.generalizedNodes().size()).arg(subnodeCount);
    lines << QCoreApplication::translate("CGCS", "线单元：%1，膜单元：%2，梁单元：%3，超单元：%4")
                 .arg(lineElementCount)
                 .arg(membraneElementCount)
                 .arg(model.beamElements().size())
                 .arg(model.superElements().size());
    lines << QCoreApplication::translate("CGCS", "点荷载：%1，线荷载：%2，面荷载：%3，约束：%4，荷载组：%5")
                 .arg(model.loads().size())
                 .arg(model.lineLoads().size())
                 .arg(model.surfaceLoads().size())
                 .arg(model.constraints().size())
                 .arg(model.loadGroups().size());
    if (warnings.isEmpty()) {
        lines << QCoreApplication::translate("CGCS", "诊断：未发现明显引用或参数风险。");
    } else {
        lines << QCoreApplication::translate("CGCS", "诊断警告：");
        for (const QString& warning : warnings) {
            lines << QStringLiteral("- %1").arg(warning);
        }
        if (warnings.size() >= maxWarnings) {
            lines << QCoreApplication::translate("CGCS", "- 仅显示前 %1 条警告。").arg(maxWarnings);
        }
    }
    return lines.join(QStringLiteral("\n"));
}

int firstActiveSubnodeForOwner(const gt::model::GuiModel& guiModel, int ownerId, int avoidSubnodeId = 0) {
    const gt::model::GeneralizedNode* node = guiModel.findGeneralizedNode(ownerId);
    if (node == nullptr) {
        return 0;
    }
    for (const auto& subnode : node->subnodes) {
        if (subnode.active && subnode.id != avoidSubnodeId) {
            return subnode.id;
        }
    }
    return 0;
}

QColor autoGroupPreviewColor(int groupIndex) {
    static const std::array<QColor, 12> palette = {
        QColor(QStringLiteral("#ff6b6b")),
        QColor(QStringLiteral("#4dabf7")),
        QColor(QStringLiteral("#51cf66")),
        QColor(QStringLiteral("#fcc419")),
        QColor(QStringLiteral("#b197fc")),
        QColor(QStringLiteral("#ff922b")),
        QColor(QStringLiteral("#63e6be")),
        QColor(QStringLiteral("#f06595")),
        QColor(QStringLiteral("#74c0fc")),
        QColor(QStringLiteral("#94d82d")),
        QColor(QStringLiteral("#ffd43b")),
        QColor(QStringLiteral("#c0a0ff"))
    };
    if (groupIndex < 0) {
        groupIndex = 0;
    }
    return palette[static_cast<std::size_t>(groupIndex) % palette.size()];
}

QJsonArray aiHighlightColorNamesJson() {
    return QJsonArray{
        QStringLiteral("red"),
        QStringLiteral("orange"),
        QStringLiteral("yellow"),
        QStringLiteral("green"),
        QStringLiteral("blue"),
        QStringLiteral("cyan"),
        QStringLiteral("purple"),
        QStringLiteral("gray")
    };
}

QColor aiHighlightColor(const QString& colorName, bool* okOut = nullptr) {
    const QString key = colorName.trimmed().toLower();
    auto finish = [okOut](const QColor& color, bool ok) {
        if (okOut != nullptr) {
            *okOut = ok;
        }
        return color;
    };
    if (key == QStringLiteral("red")) {
        return finish(QColor(QStringLiteral("#ef4444")), true);
    }
    if (key == QStringLiteral("orange")) {
        return finish(QColor(QStringLiteral("#f97316")), true);
    }
    if (key == QStringLiteral("yellow")) {
        return finish(QColor(QStringLiteral("#eab308")), true);
    }
    if (key == QStringLiteral("green")) {
        return finish(QColor(QStringLiteral("#22c55e")), true);
    }
    if (key == QStringLiteral("blue")) {
        return finish(QColor(QStringLiteral("#3b82f6")), true);
    }
    if (key == QStringLiteral("cyan")) {
        return finish(QColor(QStringLiteral("#06b6d4")), true);
    }
    if (key == QStringLiteral("purple")) {
        return finish(QColor(QStringLiteral("#a855f7")), true);
    }
    if (key == QStringLiteral("gray") || key == QStringLiteral("grey")) {
        return finish(QColor(QStringLiteral("#64748b")), true);
    }
    return finish(QColor(), false);
}

void appendUniqueInt(QVector<int>& values, int value) {
    if (value > 0 && !values.contains(value)) {
        values.push_back(value);
    }
}

void appendUniqueMarker(QVector<SceneViewportWidget::PreviewMarker>& markers,
                        const SceneViewportWidget::PreviewMarker& marker) {
    if (marker.subnodeId <= 0) {
        return;
    }
    for (const auto& existing : markers) {
        if (existing.subnodeId == marker.subnodeId
            && existing.label == marker.label
            && existing.color == marker.color) {
            return;
        }
    }
    markers.push_back(marker);
}

void appendUniqueSegment(QVector<SceneViewportWidget::PreviewSegment>& segments,
                         const SceneViewportWidget::PreviewSegment& segment) {
    if (segment.startSubnodeId <= 0 || segment.endSubnodeId <= 0) {
        return;
    }
    for (const auto& existing : segments) {
        if (existing.startSubnodeId == segment.startSubnodeId
            && existing.endSubnodeId == segment.endSubnodeId
            && existing.color == segment.color
            && existing.style == segment.style) {
            return;
        }
    }
    segments.push_back(segment);
}

void appendUniqueText(QVector<SceneViewportWidget::PreviewText>& texts,
                      const SceneViewportWidget::PreviewText& text) {
    for (const auto& existing : texts) {
        if (existing.label == text.label
            && existing.color == text.color
            && existing.elementId == text.elementId
            && (existing.modelPoint - text.modelPoint).lengthSquared() <= 1.0e-8f) {
            return;
        }
    }
    texts.push_back(text);
}

struct AutoGroupPreviewData {
    QVector<int> ownerIds;
    QVector<int> elementIds;
    QVector<int> subnodeIds;
    QVector<int> beamElementIds;
    QVector<SceneViewportWidget::PreviewMarker> markers;
    QVector<SceneViewportWidget::PreviewSegment> segments;
    QVector<SceneViewportWidget::PreviewText> texts;
    SceneViewportWidget::GroupPreviewStyle style;
};

AutoGroupPreviewData buildAutoGroupPreviewData(const gt::model::GuiModel& guiModel,
                                               const QString& targetType,
                                               const gt::model::GroupingCandidate& candidate) {
    AutoGroupPreviewData data;
    const QString normalizedTarget = targetType.trimmed().toLower();
    for (int groupIndex = 0; groupIndex < static_cast<int>(candidate.groups.size()); ++groupIndex) {
        const auto& group = candidate.groups[static_cast<std::size_t>(groupIndex)];
        const QColor color = autoGroupPreviewColor(groupIndex);
        const QString label = QStringLiteral("G%1").arg(groupIndex + 1);

        if (normalizedTarget == QStringLiteral("beams")) {
            for (int memberId : group.memberIds) {
                appendUniqueInt(data.beamElementIds, memberId);
                data.style.beamColors[memberId] = color;
                const gt::model::BeamElement* beamElement = guiModel.findBeamElement(memberId);
                if (beamElement == nullptr) {
                    continue;
                }
                for (int subnodeId : {beamElement->startSubnodeId, beamElement->endSubnodeId}) {
                    appendUniqueInt(data.subnodeIds, subnodeId);
                    data.style.subnodeColors[subnodeId] = color;
                    appendUniqueMarker(data.markers, SceneViewportWidget::PreviewMarker{subnodeId, QString(), color});
                }
                appendUniqueSegment(data.segments,
                                    SceneViewportWidget::PreviewSegment{
                                        beamElement->startSubnodeId,
                                        beamElement->endSubnodeId,
                                        color,
                                        Qt::SolidLine
                                    });
            }
            if (!group.memberIds.empty()) {
                const gt::model::BeamElement* beamElement = guiModel.findBeamElement(group.memberIds.front());
                if (beamElement != nullptr) {
                    const gt::model::Subnode* start = guiModel.findSubnode(beamElement->startSubnodeId);
                    const gt::model::Subnode* end = guiModel.findSubnode(beamElement->endSubnodeId);
                    if (start != nullptr && end != nullptr) {
                        appendUniqueText(data.texts,
                                         SceneViewportWidget::PreviewText{
                                             0.5f * (start->localCoord + end->localCoord),
                                             label,
                                             color,
                                             group.memberIds.front()
                                         });
                    }
                }
            }
        } else if (normalizedTarget == QStringLiteral("elements")) {
            for (int memberId : group.memberIds) {
                appendUniqueInt(data.elementIds, memberId);
                data.style.elementColors[memberId] = color;
                const gt::model::Element* element = guiModel.findElement(memberId);
                if (element == nullptr) {
                    continue;
                }
                for (int subnodeId : element->subnodeIds) {
                    appendUniqueInt(data.subnodeIds, subnodeId);
                    data.style.subnodeColors[subnodeId] = color;
                    appendUniqueMarker(data.markers, SceneViewportWidget::PreviewMarker{subnodeId, QString(), color});
                }
                for (std::size_t idx = 1; idx < element->subnodeIds.size(); ++idx) {
                    appendUniqueSegment(data.segments,
                                        SceneViewportWidget::PreviewSegment{
                                            element->subnodeIds[idx - 1],
                                            element->subnodeIds[idx],
                                            color,
                                            Qt::SolidLine
                                        });
                }
                if (gt::model::isMembraneElement(*element) && element->subnodeIds.size() == 3) {
                    appendUniqueSegment(data.segments,
                                        SceneViewportWidget::PreviewSegment{
                                            element->subnodeIds[2],
                                            element->subnodeIds[0],
                                            color,
                                            Qt::SolidLine
                                        });
                }
            }
            if (!group.memberIds.empty()) {
                appendUniqueText(data.texts,
                                 SceneViewportWidget::PreviewText{
                                     elementCenter(guiModel, group.memberIds.front()),
                                     label,
                                     color,
                                     group.memberIds.front()
                                 });
            }
        } else {
            for (int memberId : group.memberIds) {
                appendUniqueInt(data.ownerIds, memberId);
                data.style.ownerColors[memberId] = color;
                const gt::model::GeneralizedNode* node = guiModel.findGeneralizedNode(memberId);
                if (node == nullptr) {
                    continue;
                }
                const QVector<int> interactiveIds = guiModel.interactiveSubnodeIdsForOwner(node->id);
                QVector<int> groupInteractiveIds;
                for (int subnodeId : interactiveIds) {
                    appendUniqueInt(data.subnodeIds, subnodeId);
                    data.style.subnodeColors[subnodeId] = color;
                    appendUniqueMarker(data.markers, SceneViewportWidget::PreviewMarker{subnodeId, QString(), color});
                    groupInteractiveIds.push_back(subnodeId);
                }
                for (int idx = 1; idx < groupInteractiveIds.size(); ++idx) {
                    appendUniqueSegment(data.segments,
                                        SceneViewportWidget::PreviewSegment{
                                            groupInteractiveIds[idx - 1],
                                            groupInteractiveIds[idx],
                                            color,
                                            Qt::DashLine
                                        });
                }
                appendUniqueText(data.texts,
                                 SceneViewportWidget::PreviewText{
                                     generalizedNodeCenter(guiModel, node->id),
                                     label,
                                     color
                                 });
            }
        }
    }
    return data;
}

void populateSolverAlgorithmCombo(QComboBox* comboBox) {
    if (comboBox == nullptr) {
        return;
    }
    comboBox->clear();
    comboBox->addItem(QCoreApplication::translate("CGCS", "默认(均衡)"), QStringLiteral("improved_lm"));
    comboBox->addItem(QCoreApplication::translate("CGCS", "稳定"), QStringLiteral("lm_unit_damping"));
    comboBox->addItem(QCoreApplication::translate("CGCS", "快速"), QStringLiteral("damped_newton"));
    comboBox->addItem(QCoreApplication::translate("CGCS", "索膜找形"), QStringLiteral("lm_membrane"));
    comboBox->addItem(QCoreApplication::translate("CGCS", "稳定+"), QStringLiteral("lm_qr"));
}

std::vector<double> defaultMembraneHomotopyFactors() {
    return {1000.0, 100.0, 10.0, 1.0, 0.1, 0.01, 0.001, 0.0001, 0.00001, 0.0};
}

QString formatHomotopyFactorsText(const std::vector<double>& factors) {
    QStringList parts;
    parts.reserve(static_cast<int>(factors.size()));
    for (double value : factors) {
        parts.push_back(QString::number(value, 'g', 12));
    }
    return parts.join(QStringLiteral(", "));
}

std::vector<double> parseHomotopyFactorsText(const QString& text, bool* okOut) {
    std::vector<double> factors;
    const QStringList tokens = text.split(QRegularExpression(QStringLiteral("[,;\\s]+")), Qt::SkipEmptyParts);
    bool ok = true;
    factors.reserve(static_cast<std::size_t>(tokens.size()));
    for (const QString& token : tokens) {
        bool valueOk = false;
        const double value = QLocale::c().toDouble(token.trimmed(), &valueOk);
        if (!valueOk || !std::isfinite(value) || value < 0.0) {
            ok = false;
            continue;
        }
        factors.push_back(value);
    }
    if (factors.empty()) {
        ok = false;
    } else if (factors.back() != 0.0) {
        factors.push_back(0.0);
    }
    if (okOut != nullptr) {
        *okOut = ok;
    }
    return factors;
}

constexpr double kMinimumSolverTolerance = 1.0e-12;
constexpr double kMaximumSolverTolerance = 1.0e12;

QString formatSolverTolerance(double value) {
    const double safeValue = std::clamp(std::isfinite(value) && value > 0.0 ? value : 1.0e-6,
                                       kMinimumSolverTolerance, kMaximumSolverTolerance);
    QString text = QString::number(safeValue, 'e', 2);
    text.replace(QStringLiteral("e-0"), QStringLiteral("e-"));
    text.replace(QStringLiteral("e+0"), QStringLiteral("e"));
    text.replace(QStringLiteral("e+"), QStringLiteral("e"));
    text.replace(QStringLiteral(".00e"), QStringLiteral("e"));
    text.replace(QStringLiteral(".0e"), QStringLiteral("e"));
    return text;
}

double parseSolverToleranceText(const QString& text, bool* okOut = nullptr) {
    bool ok = false;
    double value = QLocale::c().toDouble(text.trimmed(), &ok);
    if (!ok) {
        value = text.trimmed().toDouble(&ok);
    }
    ok = ok && std::isfinite(value) && value > 0.0;
    if (okOut != nullptr) {
        *okOut = ok;
    }
    return ok ? std::clamp(value, kMinimumSolverTolerance, kMaximumSolverTolerance) : 1.0e-6;
}

QString rootStyleSheet() {
    // 深色主题调色板（与商业 CAE 风格重设计对应）：
    //   窗口最深底 #101418 / 标题与状态条 #12161b / 面板 #1a1f25 / 卡片 #1f252c
    //   输入框 #232a32 / 悬停 #262d35 / 选中底 #243043
    //   边框 #262d35 / 强边框 #2c333b / 输入框边 #2f3841
    //   文字：标题 #dde5ec / 正文 #c9d3dc / 次要 #aab6c2 / 弱化 #8a97a4 / 提示 #6b7885 / 禁用 #5c6873
    //   强调色 #2f6fed（唯一语义蓝：激活/主操作/选中），成功 #3fb970 警告 #e0a63a 危险 #e0512e
    const gt::ui::UiScale& ui = gt::ui::UiScale::instance();
    auto px = [&ui](double value) {
        return QString::number(ui.dp(value));
    };
    QString style = QStringLiteral(R"(
        QMainWindow {
            background: #101418;
        }
        QWidget#centralRoot,
        QWidget#centralRoot QWidget {
            color: #c9d3dc;
        }
        QWidget#centralRoot {
            background: #101418;
        }
        QToolButton#windowControlButton, QToolButton#windowCloseButton {
            background: transparent;
            border: none;
            border-radius: %1px;
            color: #8a97a4;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %1px;
            font-weight: 400;
            padding: 0px;
        }
        QToolButton#windowControlButton:hover {
            background: #262d35;
            color: #dde5ec;
        }
        QToolButton#windowCloseButton:hover {
            background: #e05252;
            color: #ffffff;
        }
        QFrame#topWorkspaceArea {
            background: #171d24;
            border: none;
            border-bottom: 1px solid #303a44;
            border-radius: 0px;
        }
        QWidget#workspaceTabBar {
            background: #10151b;
            border-bottom: 1px solid #303a44;
        }
        QWidget#workspaceTabSegment {
            background: transparent;
            border: none;
            border-radius: 0px;
        }
        QLabel#workspaceBrandChip {
            background: transparent;
            border: none;
        }
        QFrame#leftInfoPanel {
            background: #1a1f25;
            border: 1px solid #262d35;
            border-radius: %3px;
        }
        QFrame#utilityRail {
            background: #1a1f25;
            border: 1px solid #262d35;
            border-radius: %3px;
        }
        QFrame#utilityRailSeparator {
            background: #303a44;
            border: none;
            min-height: 1px;
            max-height: 1px;
        }
        QFrame#viewportPanel {
            background: #0b1015;
            border: 1px solid #303b45;
            border-radius: %11px;
        }
        QFrame#statusPanel {
            background: #12161b;
            border-top: 1px solid #262d35;
            border-radius: 0px;
        }
        QFrame#toolbarSection {
            background: #171d24;
            border: none;
            border-radius: 0px;
        }
        QStackedWidget#topToolbarStack,
        QWidget#toolbarPage {
            background: #171d24;
            border: none;
        }
        QWidget#toolbarGroup {
            background: transparent;
            border: none;
        }
        QFrame#toolbarSeparator {
            background: #394550;
            border: none;
            min-width: 1px;
            max-width: 1px;
            min-height: %22px;
            max-height: %22px;
        }
        QFrame#toolbarSubSeparator {
            background: #2e3841;
            border: none;
            min-width: 1px;
            max-width: 1px;
            min-height: %23px;
            max-height: %23px;
        }
        QFrame#solverControlPanel {
            background: transparent;
            border: none;
            border-radius: 0px;
        }
        QLabel#solverControlLabel {
            color: #8a97a4;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %6px;
            font-weight: 500;
            background: transparent;
            border: none;
            padding: 0px;
        }
        QComboBox#solverAlgorithmCombo, QLineEdit#solverToleranceEdit {
            background: #232a32;
            border: 1px solid transparent;
            border-radius: %11px;
            color: #d5dde5;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %16px;
            min-height: %17px;
            padding-left: %18px;
            padding-right: %18px;
        }
        QLineEdit#solverToleranceEdit {
            font-family: Consolas, "Cascadia Mono", "Microsoft YaHei";
        }
        QComboBox#solverAlgorithmCombo:hover, QLineEdit#solverToleranceEdit:hover {
            background: #262d35;
            border-color: #3a4550;
        }
        QComboBox#solverAlgorithmCombo:focus, QLineEdit#solverToleranceEdit:focus {
            background: #232a32;
            border-color: #2f6fed;
        }
        QComboBox#solverAlgorithmCombo:disabled, QLineEdit#solverToleranceEdit:disabled {
            background: #1c2127;
            color: #5c6873;
            border-color: transparent;
        }
        QToolButton#topRunButton {
            background: #262f39;
            border: 1px solid #3a4753;
            border-radius: %14px;
            padding: %18px;
            color: #d7e0e7;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %16px;
            font-weight: 500;
        }
        QToolButton#topRunButton:hover {
            background: #29343e;
            border-color: #536472;
            color: #eef4f8;
        }
        QToolButton#topRunButton[solveStop="true"] {
            background: #8f3038;
            border-color: #b04a52;
            color: #ffe3e3;
        }
        QToolButton#topRunButton[solveStop="true"]:hover {
            background: #a63b44;
            border-color: #c85b64;
        }
        QToolButton#topRunButton:disabled {
            background: #1c2228;
            border-color: #29323a;
            color: #5c6873;
        }
        QLabel#workspaceBrand {
            color: #dde5ec;
            font-size: %7px;
            font-weight: 700;
        }
        QLabel#workspaceRibbonHint {
            color: #6b7885;
            font-size: %6px;
            font-weight: 500;
        }
        QLabel#workspaceFileLabel {
            color: #8a97a4;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %16px;
            font-weight: 400;
            padding: 0 %8px;
            background: transparent;
            border: none;
            min-height: %9px;
        }
        QPushButton#workspaceTabButton {
            background: transparent;
            border: none;
            border-bottom: 2px solid transparent;
            border-radius: 0px;
            padding: 0px %8px;
            font-size: %24px;
            font-weight: 600;
            color: #8a97a4;
        }
        QPushButton#workspaceTabButton:hover {
            background: transparent;
            color: #c9d3dc;
        }
        QPushButton#workspaceTabButton:checked {
            background: transparent;
            color: #dde5ec;
            border-bottom-color: #2f6fed;
        }
        QPushButton#workspaceTabButton::menu-indicator {
            image: none;
        }
        QToolButton#toolbarLargeButton {
            background: transparent;
            border: none;
            border-radius: %11px;
            padding: 1px 0px 0px 0px;
            color: #aab6c2;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %13px;
            font-weight: 400;
        }
        QToolButton#toolbarLargeButton:hover {
            background: #232a32;
            color: #e8eef4;
        }
        QToolButton#toolbarLargeButton:checked {
            background: transparent;
            color: #e8eef4;
            border-bottom: 2px solid #2f6fed;
        }
        QToolButton#toolbarActionButton {
            background: transparent;
            border: none;
            border-radius: %11px;
            padding: 1px 0px 0px 0px;
            color: #aab6c2;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %13px;
            font-weight: 400;
        }
        QToolButton#toolbarActionButton:hover {
            background: #232a32;
            color: #e8eef4;
        }
        QToolButton#toolbarMicroButton, QToolButton#toolbarFileMiniButton {
            background: transparent;
            border: none;
            border-radius: %11px;
            padding: 0px;
        }
        QToolButton#toolbarMicroButton:hover, QToolButton#toolbarFileMiniButton:hover {
            background: #232a32;
        }
        QToolButton#modellingMainButton, QToolButton#modellingSmallButton, QToolButton#toolbarModeButton,
        QToolButton#analysisDrive {
            background: transparent;
            border: none;
            border-radius: %11px;
            padding: 0px;
        }
        QToolButton#modellingMainButton:hover, QToolButton#modellingSmallButton:hover, QToolButton#toolbarModeButton:hover,
        QToolButton#analysisDrive:hover, QToolButton#analysisDrive:pressed {
            background: #232a32;
        }
        QToolButton#toolbarModeButton:checked {
            background: transparent;
            border-bottom: 2px solid #2f6fed;
        }
        QToolButton#utilityRailButton, QToolButton#languageButton {
            background: transparent;
            border: 1px solid transparent;
            border-radius: %14px;
            padding: 0px;
            color: #aab6c2;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %6px;
            font-weight: 400;
        }
        QToolButton#utilityRailButton:hover, QToolButton#languageButton:hover {
            background: #232a32;
            border-color: #35414b;
        }
        QToolButton#utilityRailButton:checked {
            background: rgba(68, 188, 235, 14%);
            border-color: rgba(68, 188, 235, 55%);
        }
        QToolButton#utilityRailButton:disabled {
            color: #5c6873;
        }
        QToolButton#utilityRailButton::menu-indicator {
            image: none;
            width: 0px;
        }
        QLabel#modellingToolLabel {
            color: #8a97a4;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %16px;
            font-weight: 400;
        }
        QFrame#navigatorHeader {
            background: transparent;
            border: none;
            border-radius: 0px;
        }
        QLabel#navigatorHeaderTitle {
            color: #dde5ec;
            font-size: %7px;
            font-weight: 700;
        }
        QFrame#panelDivider {
            background: #262d35;
            border-radius: 1px;
            min-height: 1px;
            max-height: 1px;
        }
        QWidget#treeStackCard {
            background: transparent;
            border: none;
            border-radius: 0px;
        }
        QToolButton#treeToggleButton {
            background: transparent;
            border: 1px solid #2f3841;
            border-radius: %11px;
            color: #aab6c2;
            font-size: %6px;
            font-weight: 600;
        }
        QToolButton#treeToggleButton:hover {
            border-color: #3a4550;
            background: #232a32;
        }
        QToolButton#treeToggleButton:checked {
            background: #243043;
            color: #7db4ff;
            border-color: #31507e;
        }
        QToolButton#treeToggleButton:disabled {
            color: #5c6873;
        }
    )");
    style += QStringLiteral(R"(
        QWidget#toolbarArea {
            background: #171d24;
            border: none;
        }
        QTreeWidget#geometryObjectTree {
            background: transparent;
            border: none;
        }
        QToolButton#topAiActionButton,
        QToolButton#topToolboxActionButton {
            background: transparent;
            border: none;
            border-radius: %14px;
            padding: 0px %18px;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %16px;
            font-weight: 600;
        }
        QToolButton#topAiActionButton {
            color: #d58cff;
        }
        QToolButton#topToolboxActionButton {
            color: #69b7ff;
        }
        QToolButton#topAiActionButton:hover {
            color: #f0b3ff;
            background: rgba(172, 103, 255, 14%);
        }
        QToolButton#topToolboxActionButton:hover {
            color: #9fd3ff;
            background: rgba(67, 158, 255, 14%);
        }
        QToolButton#topAiActionButton:checked {
            color: #f2c2ff;
            background: rgba(172, 103, 255, 20%);
        }
        QToolButton#topToolboxActionButton:checked {
            color: #b9ddff;
            background: rgba(67, 158, 255, 20%);
        }
    )");
    style += QStringLiteral(R"(
        QToolButton#overlayButton {
            background: transparent;
            border: 1px solid transparent;
            border-radius: %11px;
            color: #b7c3ce;
            font-size: %6px;
            font-weight: 600;
        }
        QToolButton#overlayButton:hover {
            background: #29323a;
            border-color: #3c4954;
        }
        QToolButton#overlayButton:checked {
            background: rgba(68, 188, 235, 14%);
            border-color: rgba(68, 188, 235, 55%);
            color: #44bceb;
        }
        QToolButton#overlayButton:pressed {
            background: rgba(68, 188, 235, 22%);
        }
        QToolButton#overlayButton::menu-button {
            subcontrol-position: right center;
            width: 10px;
            border: none;
            border-left: 1px solid rgba(94, 111, 125, 45%);
            background: transparent;
        }
        QToolButton#overlayButton::menu-indicator {
            image: none;
        }
        QToolButton#viewToolButton {
            background: transparent;
            border: 1px solid transparent;
            border-radius: %11px;
            color: #b7c3ce;
            font-size: %6px;
            font-weight: 700;
        }
        QToolButton#viewToolButton:hover {
            background: #29323a;
            border-color: #3c4954;
        }
        QToolButton#viewToolButton:checked {
            background: rgba(68, 188, 235, 14%);
            border-color: rgba(68, 188, 235, 55%);
        }
        QToolButton#viewToolButton::menu-button {
            subcontrol-position: right center;
            width: 6px;
            border: none;
            background: transparent;
        }
        QToolButton#viewToolButton::menu-indicator {
            subcontrol-position: right bottom;
            width: 4px;
            height: 4px;
        }
        QTreeWidget, QTreeView {
            background: transparent;
            border: none;
            outline: none;
            selection-background-color: #243043;
            selection-color: #dbe7f4;
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-size: %6px;
        }
        QTreeWidget::branch:selected, QTreeView::branch:selected {
            background: transparent;
        }
        QTreeWidget::item {
            padding: %20px %18px;
        }
        QTreeWidget::item:selected {
            background: #243043;
            color: #dbe7f4;
            border-radius: 6px;
        }
        QTreeView::item {
            padding: %20px %18px;
        }
        QTreeView::item:selected {
            background: #243043;
            color: #dbe7f4;
        }
        QHeaderView::section {
            background: transparent;
            border: none;
            color: #6b7885;
            font-size: %6px;
            font-weight: 700;
            padding: %19px %18px;
        }
        QLabel#leftPanelTitle {
            font-size: %5px;
            font-weight: 700;
            color: #dde5ec;
        }
        QLabel#viewportMetaLabel {
            color: #6b7885;
            font-size: %6px;
            font-weight: 500;
        }
        QLabel#viewportTitle {
            font-size: %5px;
            font-weight: 700;
            color: #dde5ec;
        }
        QLabel#statusIcon {
            color: #3fb970;
            font-weight: 700;
        }
        QLabel#statusText {
            color: #9fb0be;
            font-weight: 400;
        }
        QLabel#statusMetric {
            color: #8a97a4;
            padding: 0 %8px;
            border-left: 1px solid #2c333b;
        }
        QLabel#statusBadge {
            color: #aab6c2;
            font-weight: 600;
            padding: %20px %17px;
            background: transparent;
            border: 1px solid #2c333b;
            border-radius: %14px;
        }
        QWidget#viewportHeaderBar {
            background: transparent;
        }
        QWidget#viewportAnimationPanelChrome {
            background: rgba(20, 26, 32, 86%);
            border: 1px solid rgba(70, 82, 94, 75%);
            border-radius: 10px;
        }
        QWidget#viewportToolRailChrome {
            background: rgba(19, 25, 31, 92%);
            border: 1px solid rgba(94, 111, 125, 45%);
            border-radius: 8px;
        }
        QFrame#viewportOverlaySeparator {
            background: rgba(94, 111, 125, 45%);
            border: none;
            min-height: 1px;
            max-height: 1px;
        }
)");
    style += QStringLiteral(R"(
        QFrame#contextInspectorPanel {
            background: #171d24;
            border: 1px solid #303b45;
            border-radius: %3px;
        }
        QLabel#inspectorTitle {
            color: #dde5ec;
            font-size: %7px;
            font-weight: 700;
        }
        QLabel#propertyContext {
            color: #d7e0e7;
            font-size: %16px;
            font-weight: 600;
            padding: %18px 0;
        }
        QFrame#propertyCard {
            background: #1c232a;
            border: 1px solid #2f3943;
            border-radius: %11px;
        }
        QLabel#propertyName {
            color: #8f9eab;
            font-size: %6px;
            font-weight: 500;
            padding-top: %18px;
        }
        QLabel#propertyValue {
            color: #d2dbe3;
            font-size: %16px;
            font-weight: 500;
            padding: %18px %1px;
            background: #202830;
            border: 1px solid #2d3943;
            border-radius: %18px;
        }
        QLabel#propertyEmpty {
            color: #71808e;
            font-size: %16px;
            padding: %12px;
            background: #1a2027;
            border: 1px dashed #303b45;
            border-radius: %11px;
        }
        QPushButton#propertyEditButton {
            background: #2f6fed;
            color: #ffffff;
            border: 1px solid #2f6fed;
            border-radius: %11px;
            min-height: %9px;
            padding: 0 %12px;
            font-size: %16px;
            font-weight: 600;
        }
        QPushButton#propertyEditButton:hover {
            background: #4b83f0;
            border-color: #4b83f0;
        }
        QPushButton#propertyEditButton:disabled {
            background: #202830;
            border-color: #303b45;
            color: #596672;
        }
        QLineEdit#projectSearchEdit {
            background: #171c22;
            border: 1px solid #2c333b;
            border-radius: %11px;
            color: #c9d3dc;
            font-size: %16px;
            min-height: %9px;
            padding: 0 %12px;
            selection-background-color: #2f6fed;
        }
        QLineEdit#projectSearchEdit:focus {
            border-color: #2f6fed;
        }
    )");
    const QVector<QString> values{
        px(5.0),
        px(16.0),
        px(9.0),
        px(32.0),
        px(14.0),
        px(10.0),
        px(13.0),
        px(10.0),
        px(22.0),
        px(13.0),
        px(6.0),
        px(8.0),
        px(8.0),
        px(8.0),
        px(15.0),
        px(11.0),
        px(7.0),
        px(2.0),
        px(3.0),
        px(1.0),
        px(11.0),
        px(44.0),
        px(34.0),
        px(12.0),
    };
    for (int idx = values.size(); idx >= 1; --idx) {
        style.replace(QStringLiteral("%") + QString::number(idx),
                      values.at(idx - 1));
    }
    return style;
}

QString toolboxStyleSheet() {
    const gt::ui::UiScale& ui = gt::ui::UiScale::instance();
    auto px = [&ui](double value) {
        return QString::number(ui.dp(value));
    };
    QString style = QStringLiteral(R"(
        QDockWidget#toolboxDockWindow {
            background: #1a1f25;
            border: 1px solid #2c333b;
            border-radius: %1px;
        }
        QWidget#toolboxContent {
            background: #1a1f25;
        }
        QLabel#toolboxTitle {
            color: #dde5ec;
            font-size: %2px;
            font-weight: 700;
        }
        QLineEdit#toolboxSearchEdit {
            background: #232a32;
            border: 1px solid #2f3841;
            border-radius: %4px;
            color: #d5dde5;
            font-size: %5px;
            min-height: %6px;
            padding-left: %7px;
            padding-right: %7px;
        }
        QLineEdit#toolboxSearchEdit:focus {
            border-color: #2f6fed;
        }
        QToolButton#toolboxCategoryButton {
            background: transparent;
            border: 1px solid #2f3841;
            border-radius: %4px;
            color: #aab6c2;
            font-size: %5px;
            font-weight: 600;
            padding: 0px %7px;
            min-height: %8px;
        }
        QToolButton#toolboxCategoryButton:hover {
            background: #232a32;
            border-color: #3a4550;
        }
        QToolButton#toolboxCategoryButton:checked {
            background: #252f38;
            border-color: #4976b8;
            color: #e7eef5;
        }
        QFrame#toolboxCard {
            background: #1f252c;
            border: 1px solid #2c333b;
            border-radius: %1px;
        }
        QFrame#toolboxCard:hover {
            border-color: #3a4550;
            background: #232a32;
        }
        QLabel#toolboxCardTitle {
            color: #d5dde5;
            font-size: %5px;
            font-weight: 700;
        }
        QLabel#toolboxCardDescription {
            color: #8a97a4;
            font-size: %3px;
            font-weight: 400;
        }
    )");
    const QVector<QString> values{
        px(9.0),
        px(13.0),
        px(9.5),
        px(6.0),
        px(11.5),
        px(26.0),
        px(8.0),
        px(16.0),
    };
    for (int idx = values.size(); idx >= 1; --idx) {
        style.replace(QStringLiteral("%") + QString::number(idx),
                      values.at(idx - 1));
    }
    return style;
}

QToolButton* makeOverlayButton(const QString& text, const QString& objectName) {
    auto* button = new QToolButton();
    button->setObjectName(objectName);
    button->setCheckable(false);
    button->setText(text);
    button->setToolButtonStyle(Qt::ToolButtonTextOnly);
    return button;
}

QIcon makeOverlayGlyphIcon(const QString& overlayKey) {
    const QIcon unifiedIcon = gt::ui::cgcsIcon(QStringLiteral("display.") + overlayKey.trimmed().toLower());
    if (!unifiedIcon.isNull()) {
        return unifiedIcon;
    }

    QPixmap pixmap(48, 48);
    pixmap.fill(Qt::transparent);

    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    const QColor ink(238, 245, 250);
    QPen pen(ink, 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);

    const QString key = overlayKey.trimmed().toUpper();
    if (key == QStringLiteral("ED")) {
        painter.drawRect(QRectF(12, 18, 18, 18));
        painter.drawPolygon(QPolygonF{QPointF(12, 18), QPointF(20, 11), QPointF(38, 11), QPointF(30, 18)});
        painter.drawPolygon(QPolygonF{QPointF(30, 18), QPointF(38, 11), QPointF(38, 29), QPointF(30, 36)});
    } else if (key == QStringLiteral("ND")) {
        painter.setPen(QPen(ink, 1.6, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(QPointF(14, 34), QPointF(24, 13));
        painter.drawLine(QPointF(24, 13), QPointF(34, 34));
        painter.drawLine(QPointF(14, 34), QPointF(34, 34));
        painter.setPen(Qt::NoPen);
        painter.setBrush(ink);
        painter.drawEllipse(QPointF(14, 34), 4.2, 4.2);
        painter.drawEllipse(QPointF(34, 34), 4.2, 4.2);
        painter.drawEllipse(QPointF(24, 13), 4.2, 4.2);
    } else if (key == QStringLiteral("REF")) {
        QPen dashPen(ink, 2.6, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin);
        painter.setPen(dashPen);
        painter.drawRect(QRectF(10, 10, 28, 28));
    } else if (key == QStringLiteral("VAL")) {
        painter.drawRoundedRect(QRectF(8, 12, 32, 24), 4, 4);
        painter.setPen(QPen(ink, 2.4, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(QPointF(14, 21), QPointF(34, 21));
        painter.drawLine(QPointF(14, 28), QPointF(27, 28));
    } else if (key == QStringLiteral("CN")) {
        painter.drawLine(QPointF(10, 14), QPointF(38, 14));
        painter.drawPolygon(QPolygonF{QPointF(24, 14), QPointF(15, 30), QPointF(33, 30)});
        painter.setPen(QPen(ink, 2.0, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(QPointF(13, 37), QPointF(19, 31));
        painter.drawLine(QPointF(21, 37), QPointF(27, 31));
        painter.drawLine(QPointF(29, 37), QPointF(35, 31));
    } else if (key == QStringLiteral("LD")) {
        painter.drawLine(QPointF(24, 8), QPointF(24, 30));
        painter.setBrush(ink);
        painter.drawPolygon(QPolygonF{QPointF(24, 38), QPointF(17, 28), QPointF(31, 28)});
        painter.setBrush(Qt::NoBrush);
        painter.drawLine(QPointF(10, 41), QPointF(38, 41));
    } else if (key == QStringLiteral("MEM")) {
        painter.setBrush(QColor(238, 245, 250, 70));
        painter.drawPolygon(QPolygonF{QPointF(9, 32), QPointF(20, 11), QPointF(39, 16), QPointF(28, 37)});
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(ink, 1.8, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(QPointF(14.5, 21.5), QPointF(33.5, 26.5));
    } else if (key == QStringLiteral("GD")) {
        painter.drawLine(QPointF(8, 22), QPointF(40, 22));
        painter.setPen(QPen(ink, 2.2, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(QPointF(11, 32), QPointF(18, 23));
        painter.drawLine(QPointF(19, 32), QPointF(26, 23));
        painter.drawLine(QPointF(27, 32), QPointF(34, 23));
        painter.drawLine(QPointF(35, 32), QPointF(42, 23));
    } else if (key == QStringLiteral("AX")) {
        painter.drawLine(QPointF(12, 36), QPointF(40, 36));
        painter.drawLine(QPointF(12, 36), QPointF(12, 8));
        painter.drawLine(QPointF(12, 36), QPointF(30, 20));
        painter.setBrush(ink);
        painter.drawPolygon(QPolygonF{QPointF(40, 36), QPointF(33, 32), QPointF(33, 40)});
        painter.drawPolygon(QPolygonF{QPointF(12, 8), QPointF(8, 15), QPointF(16, 15)});
    } else if (key == QStringLiteral("ID")) {
        QFont font(QStringLiteral("Segoe UI"));
        font.setPixelSize(30);
        font.setWeight(QFont::DemiBold);
        painter.setFont(font);
        painter.drawText(QRectF(0, 0, 48, 48), Qt::AlignCenter, QStringLiteral("#"));
    } else if (key == QStringLiteral("SEL")) {
        QPolygonF cursor;
        cursor << QPointF(15, 8) << QPointF(34, 26) << QPointF(25, 28)
               << QPointF(30, 39) << QPointF(24, 41) << QPointF(19, 30)
               << QPointF(12, 37);
        painter.setBrush(QColor(238, 245, 250, 230));
        painter.drawPolygon(cursor);
    } else if (key == QStringLiteral("SL")) {
        painter.drawLine(QPointF(9, 36), QPointF(39, 20));
        painter.setBrush(ink);
        painter.drawPolygon(QPolygonF{QPointF(39, 12), QPointF(30, 13), QPointF(36, 21)});
        painter.setBrush(Qt::NoBrush);
        painter.drawLine(QPointF(22, 29), QPointF(33, 23));
    } else if (key == QStringLiteral("RD")) {
        painter.drawArc(QRectF(11, 11, 26, 26), 35 * 16, 265 * 16);
        painter.setBrush(ink);
        painter.drawPolygon(QPolygonF{QPointF(35, 11), QPointF(39, 22), QPointF(29, 18)});
        painter.setBrush(Qt::NoBrush);
        painter.drawEllipse(QPointF(24, 24), 2.2, 2.2);
    } else {
        QFont font(QStringLiteral("Segoe UI"));
        font.setPixelSize(16);
        font.setWeight(QFont::DemiBold);
        painter.setFont(font);
        painter.drawText(QRectF(0, 0, 48, 48), Qt::AlignCenter, key);
    }
    return QIcon(pixmap);
}

QFrame* createToolbarCard(QWidget* parent) {
    auto* card = new QFrame(parent);
    card->setObjectName(QStringLiteral("toolbarSection"));
    // 分组说明文字移除后收紧工具条高度。
    card->setFixedHeight(gt::ui::dp(60));
    return card;
}

QFrame* createToolbarSeparator(QWidget* parent) {
    auto* separator = new QFrame(parent);
    separator->setObjectName(QStringLiteral("toolbarSeparator"));
    separator->setFixedSize(gt::ui::dp(1), gt::ui::dp(44));
    return separator;
}

QFrame* createToolbarSubSeparator(QWidget* parent) {
    auto* separator = new QFrame(parent);
    separator->setObjectName(QStringLiteral("toolbarSubSeparator"));
    separator->setFixedSize(gt::ui::dp(1), gt::ui::dp(34));
    return separator;
}

QWidget* wrapToolbarGroup(QWidget* section, QWidget* parent) {
    auto* group = new QWidget(parent);
    group->setObjectName(QStringLiteral("toolbarGroup"));
    auto* layout = new QVBoxLayout(group);
    layout->setContentsMargins(gt::ui::dp(3), gt::ui::dp(2), gt::ui::dp(3), gt::ui::dp(1));
    layout->setSpacing(0);
    layout->addWidget(section, 1, Qt::AlignVCenter);
    return group;
}

QWidget* eventWidget(QObject* watched) {
    if (auto* widget = qobject_cast<QWidget*>(watched)) {
        return widget;
    }
    return QApplication::focusWidget();
}

bool isEditableInputWidget(QWidget* widget) {
    if (widget == nullptr) {
        return false;
    }
    if (qobject_cast<QLineEdit*>(widget) != nullptr
        || qobject_cast<QTextEdit*>(widget) != nullptr
        || qobject_cast<QPlainTextEdit*>(widget) != nullptr
        || qobject_cast<QAbstractSpinBox*>(widget) != nullptr) {
        return true;
    }
    if (auto* comboBox = qobject_cast<QComboBox*>(widget)) {
        return comboBox->isEditable();
    }
    return false;
}

QDialog* topLevelDialogForWidget(QWidget* widget) {
    if (widget == nullptr) {
        return nullptr;
    }
    return qobject_cast<QDialog*>(widget->window());
}

void applyFileDialogInitialPath(QFileDialog* dialog, const QString& initialPath) {
    if (dialog == nullptr || initialPath.trimmed().isEmpty()) {
        return;
    }
    const QFileInfo info(initialPath);
    if (info.isDir()) {
        dialog->setDirectory(initialPath);
        return;
    }
    const QString directoryPath = info.absolutePath();
    if (!directoryPath.isEmpty()) {
        dialog->setDirectory(directoryPath);
    }
    if (!info.fileName().isEmpty()) {
        dialog->selectFile(info.fileName());
    }
}

QString chooseCgcsProjectSavePath(QWidget* parent, const QString& title, const QString& initialPath) {
    QFileDialog dialog(parent, title);
    dialog.setAcceptMode(QFileDialog::AcceptSave);
    dialog.setFileMode(QFileDialog::AnyFile);
    dialog.setNameFilter(QStringLiteral("CGCS Files (*.cgcs)"));
    dialog.setDefaultSuffix(QStringLiteral("cgcs"));
    applyFileDialogInitialPath(&dialog, initialPath);
    while (dialog.exec() == QDialog::Accepted) {
        QString path = dialog.selectedFiles().value(0);
        if (path.isEmpty()) {
            return {};
        }
        if (!path.endsWith(QStringLiteral(".cgcs"), Qt::CaseInsensitive)) {
            path += QStringLiteral(".cgcs");
            // The dialog only confirmed the entered name, not this adjusted target.
            if (QFileInfo::exists(path)
                && QMessageBox::question(parent,
                                         title,
                                         QCoreApplication::translate("CGCS", "文件已存在：\n%1\n是否替换？").arg(path),
                                         QMessageBox::Yes | QMessageBox::No,
                                         QMessageBox::No) != QMessageBox::Yes) {
                dialog.selectFile(path);
                continue;
            }
        }
        return path;
    }
    return {};
}

// 保存对话框的建议路径：当前工程的 .cgcs；打开的是外部文件时用同名 .cgcs。
QString suggestedCgcsProjectPath(const QString& currentPath) {
    if (currentPath.isEmpty()) {
        return QStringLiteral("project.cgcs");
    }
    if (currentPath.endsWith(QStringLiteral(".cgcs"), Qt::CaseInsensitive)) {
        return currentPath;
    }
    const QFileInfo source(currentPath);
    return source.absoluteDir().filePath(source.completeBaseName() + QStringLiteral(".cgcs"));
}

enum class SaveAsFormat { Cgcs, Txt, Apdl };

struct SaveAsTarget {
    QString path;
    SaveAsFormat format = SaveAsFormat::Cgcs;
};

// 另存为的文件类型由扩展名决定：.cgcs 工程，.mac/.inp/.ans/.apdl 命令流，.txt 按所选类型（TXT 模型或
// ANSYS 命令流）。没写扩展名、或沿用建议的 .cgcs 却选了别的类型时，换成所选类型的扩展名。
SaveAsTarget chooseSaveAsTarget(QWidget* parent, const QString& title, const QString& initialPath) {
    const QString cgcsFilter = QCoreApplication::translate("CGCS", "CGCS 工程 (*.cgcs)");
    const QString txtFilter = QCoreApplication::translate("CGCS", "TXT 模型 (*.txt)");
    const QString apdlFilter = QCoreApplication::translate("CGCS", "ANSYS APDL 命令流 (*.txt *.mac *.inp *.ans)");
    QFileDialog dialog(parent, title);
    dialog.setAcceptMode(QFileDialog::AcceptSave);
    dialog.setFileMode(QFileDialog::AnyFile);
    dialog.setNameFilters({cgcsFilter, txtFilter, apdlFilter});
    applyFileDialogInitialPath(&dialog, initialPath);
    while (dialog.exec() == QDialog::Accepted) {
        const QString chosen = dialog.selectedFiles().value(0);
        if (chosen.isEmpty()) {
            return {};
        }
        const QString filter = dialog.selectedNameFilter();
        const SaveAsFormat filterFormat = filter == apdlFilter  ? SaveAsFormat::Apdl
                                          : filter == txtFilter ? SaveAsFormat::Txt
                                                                : SaveAsFormat::Cgcs;
        const QString suffix = QFileInfo(chosen).suffix().toLower();
        SaveAsTarget target{chosen, filterFormat};
        if (suffix == QStringLiteral("mac") || suffix == QStringLiteral("inp") || suffix == QStringLiteral("ans")
            || suffix == QStringLiteral("apdl")) {
            target.format = SaveAsFormat::Apdl;
        } else if (suffix == QStringLiteral("txt")) {
            target.format = filterFormat == SaveAsFormat::Apdl ? SaveAsFormat::Apdl : SaveAsFormat::Txt;
        } else if (suffix == QStringLiteral("cgcs")) {
            if (filterFormat != SaveAsFormat::Cgcs) {
                target.path = chosen.left(chosen.size() - suffix.size()) + QStringLiteral("txt");
            }
        } else {
            target.path += filterFormat == SaveAsFormat::Cgcs ? QStringLiteral(".cgcs") : QStringLiteral(".txt");
        }
        // The dialog only confirmed the entered name, not this adjusted target.
        if (target.path != chosen && QFileInfo::exists(target.path)
            && QMessageBox::question(parent,
                                     title,
                                     QCoreApplication::translate("CGCS", "文件已存在：\n%1\n是否替换？").arg(target.path),
                                     QMessageBox::Yes | QMessageBox::No,
                                     QMessageBox::No) != QMessageBox::Yes) {
            dialog.selectFile(target.path);
            continue;
        }
        return target;
    }
    return {};
}

QToolButton* createToolbarButton(QWidget* parent,
                                 const QString& objectName,
                                 const QString& iconKey,
                                 const QString& text,
                                 const QSize& iconSize,
                                 Qt::ToolButtonStyle style,
                                 bool checkable = false) {
    auto* button = new QToolButton(parent);
    button->setObjectName(objectName);
    button->setCheckable(checkable);
    button->setToolButtonStyle(style);
    button->setIcon(loadSymbolIcon(iconKey));
    button->setIconSize(gt::ui::dps(iconSize.width(), iconSize.height()));
    button->setText(gt::ui::zhText(text));
    if (!text.trimmed().isEmpty()) {
        button->setToolTip(gt::ui::zhText(text));
    }
    return button;
}

QToolButton* createModellingIconButton(QWidget* parent,
                                       const QString& iconKey,
                                       const QSize& buttonSize,
                                       const QSize& iconSize,
                                       const QString& toolTip = QString()) {
    auto* button = createToolbarButton(parent,
                                       QStringLiteral("modellingMainButton"),
                                       iconKey,
                                       QString(),
                                       iconSize,
                                       Qt::ToolButtonIconOnly);
    button->setFixedSize(gt::ui::dps(buttonSize.width(), std::min(buttonSize.height(), 34)));
    if (!toolTip.isEmpty()) {
        button->setToolTip(gt::ui::zhText(toolTip));
    }
    return button;
}

QToolButton* createToolbarModeIconButton(QWidget* parent,
                                         const QString& iconKey,
                                         const QSize& buttonSize,
                                         const QSize& iconSize,
                                         const QString& toolTip = QString(),
                                         bool checkable = false) {
    auto* button = createToolbarButton(parent,
                                       QStringLiteral("toolbarModeButton"),
                                       iconKey,
                                       QString(),
                                       iconSize,
                                       Qt::ToolButtonIconOnly,
                                       checkable);
    button->setFixedSize(gt::ui::dps(buttonSize.width(), std::min(buttonSize.height(), 34)));
    if (!toolTip.isEmpty()) {
        button->setToolTip(gt::ui::zhText(toolTip));
    }
    return button;
}

QLabel* createModellingToolLabel(QWidget* parent, const QString& text) {
    QString caption = gt::ui::zhText(text);
    if (gt::ui::isEnglish()) {
        // These are legacy toolbar command IDs, not the names of the workflows.
        static const QHash<QString, QString> labels = {
            {"node","Node"}, {"load","Load"}, {"constraint","Constraint"}, {"divide","Split"},
            {"topo","Topology"}, {"param","Form finding"}, {"shape","Force finding"}, {"apply","Apply"},
            {"static","Static"}, {"dynamic","Dynamic"}, {"drive","Drive"}, {"element","Element"},
            {"membrane","Membrane"}, {QStringLiteral("真实节点"),"Joint"}
        };
        caption = labels.value(text, caption);
    }
    auto* label = new QLabel(caption, parent);
    label->setObjectName(QStringLiteral("modellingToolLabel"));
    label->setAlignment(Qt::AlignCenter);
    label->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    label->setFixedHeight(gt::ui::dp(16));
    return label;
}

QWidget* createModellingSingleTool(QWidget* parent,
                                   const QString& iconKey,
                                   const QString& labelText,
                                   const QSize& groupSize,
                                   const QSize& buttonSize,
                                   const QSize& iconSize,
                                   void (MainWindow::*handler)(),
                                   MainWindow* receiver,
                                   const QString& toolTip = QString()) {
    auto* group = new QWidget(parent);
    group->setFixedSize(gt::ui::dps(groupSize.width(), 50));
    auto* layout = new QVBoxLayout(group);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    QToolButton* button = createModellingIconButton(group, iconKey, buttonSize, iconSize, toolTip);
    if (iconKey == QStringLiteral("axial_spring")) {
        button->setProperty("axialSpringTool", true);
        button->setAccessibleName(labelText);
    }
    button->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    QObject::connect(button, &QToolButton::clicked, receiver, handler);
    layout->addWidget(button, 0, Qt::AlignHCenter);
    auto* caption = createModellingToolLabel(group, labelText);
    if (gt::ui::isEnglish()) group->setFixedWidth(qMax(group->width(), caption->sizeHint().width() + gt::ui::dp(8)));
    layout->addWidget(caption, 0, Qt::AlignHCenter);
    layout->addStretch(1);
    return group;
}

QWidget* createToolbarSingleTool(QWidget* parent,
                                 const QString& iconKey,
                                 const QString& labelText,
                                 const QSize& groupSize,
                                 const QSize& buttonSize,
                                 const QSize& iconSize,
                                 const QString& toolTip = QString(),
                                 QToolButton** buttonOut = nullptr,
                                 bool checkable = false) {
    auto* group = new QWidget(parent);
    group->setFixedSize(gt::ui::dps(groupSize.width(), 50));
    auto* layout = new QVBoxLayout(group);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);

    QToolButton* button = createToolbarModeIconButton(group, iconKey, buttonSize, iconSize, toolTip, checkable);
    button->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    if (buttonOut != nullptr) {
        *buttonOut = button;
    }
    layout->addWidget(button, 0, Qt::AlignHCenter);
    auto* caption = createModellingToolLabel(group, labelText);
    if (gt::ui::isEnglish()) group->setFixedWidth(qMax(group->width(), caption->sizeHint().width() + gt::ui::dp(8)));
    layout->addWidget(caption, 0, Qt::AlignHCenter);
    layout->addStretch(1);
    return group;
}

QString compactDesignTaskLabel(const gt::design::ParameterDesignTask& task) {
    const QString stepKey = task.stepKey.trimmed().toLower();
    const QString typeKey = task.typeKey.trimmed().toLower();
    if (stepKey == QStringLiteral("initiallagrange") || typeKey == QStringLiteral("initiallagrange")) {
        return QStringLiteral("Initial guess");
    }
    if (stepKey == QStringLiteral("topology") || typeKey == QStringLiteral("topologyfinding")) {
        return QStringLiteral("Topology");
    }
    if (stepKey == QStringLiteral("selfstress") || typeKey == QStringLiteral("forcefinding")) {
        return QStringLiteral("Self-stress");
    }
    if (stepKey == QStringLiteral("forceopt") || typeKey == QStringLiteral("applyprestress")) {
        return QStringLiteral("Force opt");
    }
    if (stepKey == QStringLiteral("equilibrium") || typeKey == QStringLiteral("formfinding")) {
        return QStringLiteral("Equilibrium");
    }
    if (stepKey == QStringLiteral("stability") || typeKey == QStringLiteral("stabilityanalysis")) {
        return QStringLiteral("Stability");
    }
    return task.name.trimmed().isEmpty() ? QStringLiteral("Task") : task.name;
}

QString compactAnalysisTaskLabel(const gt::analysis::AnalysisTask& task) {
    const QString typeKey = task.typeKey.trimmed().toLower();
    if (typeKey == "drivensimulation" || (typeKey=="dynamic" && task.dynamicOptions.analysisType=="driven")) {
        return task.name.trimmed().isEmpty() ? (gt::ui::isEnglish() ? QStringLiteral("Drive") : QStringLiteral("驱动"))
                                             : task.name.trimmed();
    }
    if (typeKey == QStringLiteral("static")) {
        return task.name.trimmed().isEmpty() ? QStringLiteral("模态分析") : task.name.trimmed();
    }
    if (typeKey == QStringLiteral("modal")) {
        return task.name.trimmed().isEmpty() ? QStringLiteral("模态分析") : task.name.trimmed();
    }
    if (typeKey == QStringLiteral("dynamic")) {
        return QStringLiteral("Dynamic");
    }
    return task.name.trimmed().isEmpty() ? QStringLiteral("Task") : task.name;
}

QIcon makeWindowControlIcon(const QString& kind) {
    QPixmap pixmap(16, 16);
    pixmap.fill(Qt::transparent);

    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    QPen pen(QColor(QStringLiteral("#516775")));
    pen.setWidthF(1.8);
    pen.setCapStyle(Qt::RoundCap);
    pen.setJoinStyle(Qt::RoundJoin);
    painter.setPen(pen);
    painter.setBrush(Qt::NoBrush);

    const QString key = kind.trimmed().toLower();
    if (key == QStringLiteral("min")) {
        painter.drawLine(QPointF(3.5, 8.0), QPointF(12.5, 8.0));
    } else if (key == QStringLiteral("max")) {
        painter.drawRect(QRectF(3.8, 3.8, 8.4, 8.4));
    } else if (key == QStringLiteral("close")) {
        painter.drawLine(QPointF(4.1, 4.1), QPointF(11.9, 11.9));
        painter.drawLine(QPointF(11.9, 4.1), QPointF(4.1, 11.9));
    }

    return QIcon(pixmap);
}

class FloatingDockTitleBar final : public QWidget {
public:
    FloatingDockTitleBar(QDockWidget* dock,
                         const QString& title,
                         const QString& iconKey)
        : QWidget(dock), dock_(dock) {
        setObjectName(QStringLiteral("floatingDockTitleBar"));
        setFixedHeight(gt::ui::dp(32));
        setStyleSheet(QStringLiteral(R"(
            QWidget#floatingDockTitleBar {
                background: #151b21;
                border: 1px solid #303b45;
                border-bottom: none;
            }
            QLabel#floatingDockTitleLabel {
                color: #d9e2e9;
                font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial;
                font-size: %1px;
                font-weight: 600;
                background: transparent;
                border: none;
            }
            QToolButton#floatingDockCloseButton {
                color: #8f9ba6;
                background: transparent;
                border: none;
                border-radius: %2px;
                font-size: %3px;
                font-weight: 400;
                padding: 0px;
            }
            QToolButton#floatingDockCloseButton:hover {
                color: #ffffff;
                background: #d65353;
            }
        )")
                          .arg(gt::ui::dp(11))
                          .arg(gt::ui::dp(5))
                          .arg(gt::ui::dp(16)));

        auto* layout = new QHBoxLayout(this);
        layout->setContentsMargins(gt::ui::dp(9), 0, gt::ui::dp(4), 0);
        layout->setSpacing(gt::ui::dp(6));

        auto* iconLabel = new QLabel(this);
        iconLabel->setPixmap(gt::ui::cgcsIcon(iconKey).pixmap(gt::ui::dps(17, 17)));
        iconLabel->setFixedSize(gt::ui::dps(18, 18));
        iconLabel->setAlignment(Qt::AlignCenter);
        iconLabel->setAttribute(Qt::WA_TransparentForMouseEvents);
        layout->addWidget(iconLabel, 0, Qt::AlignVCenter);

        auto* titleLabel = new QLabel(title, this);
        titleLabel->setObjectName(QStringLiteral("floatingDockTitleLabel"));
        titleLabel->setAttribute(Qt::WA_TransparentForMouseEvents);
        layout->addWidget(titleLabel, 1, Qt::AlignVCenter);

        auto* closeButton = new QToolButton(this);
        closeButton->setObjectName(QStringLiteral("floatingDockCloseButton"));
        closeButton->setText(QStringLiteral("×"));
        closeButton->setAccessibleName(QCoreApplication::translate("CGCS", "关闭%1").arg(title));
        closeButton->setToolTip(QCoreApplication::translate("CGCS", "关闭"));
        closeButton->setFixedSize(gt::ui::dps(24, 24));
        connect(closeButton, &QToolButton::clicked, dock_, &QWidget::hide);
        layout->addWidget(closeButton, 0, Qt::AlignVCenter);
    }

protected:
    void mousePressEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton && dock_ != nullptr) {
            dragging_ = true;
            dragOffset_ = event->globalPosition().toPoint() - dock_->frameGeometry().topLeft();
            event->accept();
            return;
        }
        QWidget::mousePressEvent(event);
    }

    void mouseMoveEvent(QMouseEvent* event) override {
        if (dragging_ && dock_ != nullptr && (event->buttons() & Qt::LeftButton)) {
            dock_->move(event->globalPosition().toPoint() - dragOffset_);
            event->accept();
            return;
        }
        QWidget::mouseMoveEvent(event);
    }

    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton) {
            dragging_ = false;
        }
        QWidget::mouseReleaseEvent(event);
    }

private:
    QDockWidget* dock_ = nullptr;
    QPoint dragOffset_;
    bool dragging_ = false;
};

QIcon makeRunButtonIcon() {
    // 运行入口只保留醒目的播放轮廓；求解一律走后台线程，无运行设置入口。
    QPixmap pixmap(48, 48);
    pixmap.fill(Qt::transparent);
    QPainter painter(&pixmap);
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(255, 255, 255));
    QPolygonF triangle;
    triangle << QPointF(13.5, 9.5) << QPointF(39.5, 24.0) << QPointF(13.5, 38.5);
    painter.drawPolygon(triangle);
    return QIcon(pixmap);
}

void saveFloatingDockGeometry(QDockWidget* dock, const QString& settingsKey) {
    if (dock == nullptr || !dock->isFloating()) {
        return;
    }
    QSettings settings;
    settings.setValue(settingsKey, dock->saveGeometry());
}

void restoreFloatingDockGeometry(QDockWidget* dock,
                                 QWidget* owner,
                                 const QString& settingsKey,
                                 const QSize& defaultSize,
                                 int rightInset) {
    if (dock == nullptr) {
        return;
    }

    dock->resize(defaultSize);
    QSettings settings;
    const QByteArray savedGeometry = settings.value(settingsKey).toByteArray();
    if (!savedGeometry.isEmpty() && dock->restoreGeometry(savedGeometry)) {
        return;
    }

    QScreen* targetScreen = owner != nullptr ? owner->screen() : QGuiApplication::primaryScreen();
    if (targetScreen == nullptr) {
        return;
    }

    const QRect available = targetScreen->availableGeometry();
    const int margin = gt::ui::dp(12);
    const int maximumWidth = std::max(1, available.width() - margin * 2);
    const int maximumHeight = std::max(1, available.height() - margin * 2);
    dock->resize(std::min(defaultSize.width(), maximumWidth),
                 std::min(defaultSize.height(), maximumHeight));

    QRect reference = owner != nullptr ? owner->frameGeometry() : available;
    reference = reference.intersected(available);
    if (reference.isEmpty()) {
        reference = available;
    }

    const int minimumX = available.left() + margin;
    const int minimumY = available.top() + margin;
    const int maximumX = std::max(minimumX, available.right() - margin - dock->width() + 1);
    const int maximumY = std::max(minimumY, available.bottom() - margin - dock->height() + 1);
    const int desiredX = reference.right() - rightInset - dock->width() + 1;
    const int desiredY = reference.top() + gt::ui::dp(104);
    dock->move(qBound(minimumX, desiredX, maximumX),
               qBound(minimumY, desiredY, maximumY));
}

void ensureFloatingDockTitleVisible(QDockWidget* dock,
                                    QWidget* owner,
                                    int rightInset) {
    if (dock == nullptr) {
        return;
    }

    QRect titleGeometry = dock->frameGeometry();
    titleGeometry.setHeight(gt::ui::dp(32));
    const int requiredWidth = gt::ui::dp(48);
    const int requiredHeight = gt::ui::dp(16);
    for (QScreen* screen : QGuiApplication::screens()) {
        if (screen == nullptr) {
            continue;
        }
        const QRect visibleTitle = titleGeometry.intersected(screen->availableGeometry());
        if (visibleTitle.width() >= requiredWidth && visibleTitle.height() >= requiredHeight) {
            return;
        }
    }

    QScreen* targetScreen = owner != nullptr ? owner->screen() : QGuiApplication::primaryScreen();
    if (targetScreen == nullptr) {
        return;
    }
    const QRect available = targetScreen->availableGeometry();
    const int margin = gt::ui::dp(12);
    QRect reference = owner != nullptr ? owner->frameGeometry() : available;
    reference = reference.intersected(available);
    if (reference.isEmpty()) {
        reference = available;
    }
    const int minimumX = available.left() + margin;
    const int minimumY = available.top() + margin;
    const int maximumX = std::max(minimumX, available.right() - margin - dock->width() + 1);
    const int maximumY = std::max(minimumY, available.bottom() - margin - dock->height() + 1);
    const int desiredX = reference.right() - rightInset - dock->width() + 1;
    const int desiredY = reference.top() + gt::ui::dp(104);
    dock->move(qBound(minimumX, desiredX, maximumX),
               qBound(minimumY, desiredY, maximumY));
}

// Background-job curves: a non-empty rightYLabel selects the dual-axis plot.
void configureBackgroundMonitorPlot(SolveMonitorDialog* monitor,
                                    const QString& xLabel,
                                    const QString& yLabel,
                                    const QString& rightYLabel,
                                    bool logScale,
                                    bool multiSeries) {
    if (!rightYLabel.isEmpty()) {
        monitor->configureDualAxisPlot(xLabel, yLabel, rightYLabel);
    } else {
        monitor->configurePlot(xLabel, yLabel, logScale, multiSeries);
    }
}

void appendBackgroundMonitorPoint(SolveMonitorDialog* monitor,
                                  bool dualAxis,
                                  int stepIndex,
                                  int totalSteps,
                                  double xValue,
                                  double yValue,
                                  double rightYValue) {
    if (dualAxis) {
        const bool hasRightY = std::isfinite(rightYValue);
        monitor->appendDualAxisPoint(xValue, yValue, hasRightY ? rightYValue : 0.0, hasRightY);
    } else if (stepIndex > 0 && totalSteps > 0) {
        monitor->appendStepPoint(stepIndex, totalSteps, xValue, yValue);
    } else {
        monitor->appendPoint(xValue, yValue);
    }
}

} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent),
      guiModel_() {
    guiModel_.clear();
    buildUi();
    auto* quadruped = new QAction(this);
    quadruped->setObjectName(QStringLiteral("openNativeQuadruped"));
    quadruped->setShortcut(QKeySequence(QStringLiteral("Ctrl+Alt+R")));
    addAction(quadruped);
    connect(quadruped, &QAction::triggered, this, [this] { launchDriveExample("quadruped"); });
    registerAiTools();
    applyViewportDisplayStyleSettings();
    ensureParameterWorkflow();
    qApp->installEventFilter(this);
    constraintCreationManager_ = new ConstraintCreationManager(
        guiModel_,
        viewport_,
        this,
        ConstraintCreationManager::Callbacks{
            [this]() { return confirmAndPrepareModellingMutation(QStringLiteral("Modify Model")); },
            [this]() { discardLatestModellingUndoSnapshot(); },
            [this]() { refreshModelTreeView(); markProjectDirty(); },
            [this](const QString& text) { setStatusOverrideText(text); },
            [this]() { clearStatusOverrideText(); }
        });
    elementCreationManager_ = new ElementCreationManager(
        guiModel_,
        viewport_,
        this,
        ElementCreationManager::Callbacks{
            [this]() { return confirmAndPrepareModellingMutation(QStringLiteral("Modify Model")); },
            [this]() { discardLatestModellingUndoSnapshot(); },
            [this]() { refreshModelTreeView(); markProjectDirty(); },
            [this](const QString& text) { setStatusOverrideText(text); },
            [this]() { clearStatusOverrideText(); }
        });
    loadCreationManager_ = new LoadCreationManager(
        guiModel_,
        viewport_,
        this,
        LoadCreationManager::Callbacks{
            [this]() { return prepareNonInvalidatingModellingMutation(); },
            [this]() { discardLatestModellingUndoSnapshot(); },
            [this]() {
                refreshModelTreeView();
                markProjectDirty();
            },
            [this](const QString& text) { setStatusOverrideText(text); },
            [this]() { clearStatusOverrideText(); }
        });
    membraneCreationManager_ = new MembraneCreationManager(
        guiModel_,
        viewport_,
        this,
        MembraneCreationManager::Callbacks{
            [this]() { return confirmAndPrepareModellingMutation(QStringLiteral("Modify Model")); },
            [this]() { discardLatestModellingUndoSnapshot(); },
            [this]() { refreshModelTreeView(); markProjectDirty(); },
            [this](const QString& text) { setStatusOverrideText(text); },
            [this]() { clearStatusOverrideText(); },
            // Batch Create runs in the background; the result is dropped if the model changes meanwhile.
            [this]() { return confirmStructuralModellingChange(QStringLiteral("创建膜片")); },
            [this]() { return modellingModelVersion_; },
            [this](gt::model::GuiModel&& model) {
                if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                              QStringLiteral("创建膜片"),
                                              true)) {
                    return false;
                }
                guiModel_ = std::move(model);
                refreshModelTreeView();
                markProjectDirty();
                return true;
            },
            [this](bool running, int loopsDone, int loopCount) {
                updateMembraneBackgroundProgress(running, loopsDone, loopCount);
            }
        });
    nodePlacementManager_ = new NodePlacementManager(
        viewport_,
        this,
        NodePlacementManager::Callbacks{
            [this](NodeCreationDialog& dialog) { applyNodeCreation(dialog); },
            [this]() { clearStatusOverrideText(); },
            [this](NodeCreationDialog& dialog) { return importNodesFromFile(dialog); }
        });
    setupGeometryWorkbench();
    subnodeEditManager_ = new SubnodeEditManager(
        guiModel_,
        viewport_,
        this,
        SubnodeEditManager::Callbacks{
            [this]() { return confirmAndPrepareModellingMutation(QStringLiteral("Modify Model")); },
            [this]() { discardLatestModellingUndoSnapshot(); },
            [this]() {
                resetTopologyDesignState();
                resetParameterDesignState();
                resetShapeDesignState();
                refreshModelTreeView();
                markProjectDirty();
            },
            [this](const QString& text) { setStatusOverrideText(text); },
            [this]() { clearStatusOverrideText(); }
        });
    auto* undoShortcut = new QShortcut(QKeySequence::Undo, this);
    undoShortcut->setContext(Qt::WindowShortcut);
    connect(undoShortcut, &QShortcut::activated, this, &MainWindow::handleUndoModelling);
    auto* redoShortcut = new QShortcut(QKeySequence::Redo, this);
    redoShortcut->setContext(Qt::WindowShortcut);
    connect(redoShortcut, &QShortcut::activated, this, &MainWindow::handleRedoModelling);
    updateDesignModeUi();
    updateWorkspaceUi();
    updateDesignTreeUi();
    updateViewportOverlayLayout();
}

void MainWindow::buildUi() {
      setWindowTitle(QStringLiteral("General Tensegrity Studio"));
    setWindowFlags(Qt::Window | Qt::FramelessWindowHint | Qt::WindowMinMaxButtonsHint);
    setAttribute(Qt::WA_TranslucentBackground, false);
    gt::ui::UiScale::instance().refreshForScreen(screen());
    resize(gt::ui::dps(1680, 940));
    setMinimumSize(gt::ui::dps(1180, 720));
      setStyleSheet(rootStyleSheet());

    centralRoot_ = new QWidget(this);
    centralRoot_->setObjectName(QStringLiteral("centralRoot"));
    QFont workspaceFont = centralRoot_->font();
    workspaceFont.setFamilies({QStringLiteral("Microsoft YaHei"),
                               QStringLiteral("Microsoft YaHei UI"),
                               QStringLiteral("Arial"),
                               QStringLiteral("Segoe UI"),
                               QStringLiteral("Noto Sans SC")});
    workspaceFont.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    centralRoot_->setFont(workspaceFont);
    setCentralWidget(centralRoot_);
  
    auto* rootLayout = new QVBoxLayout(centralRoot_);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(0);

    // 几何工作区：显示层挂在主绘图区上，工作台的部件分别放进工具条与左侧命令栏。
    geometryLayer_ = new gt::geometry::GeometryViewLayer(this);
    geometryWorkbench_ = new gt::geometry::GeometryWorkbench(geometryLayer_, this);

    QWidget* topArea = buildTopWorkspaceArea();
      topArea->setFixedHeight(gt::ui::dp(96));
    rootLayout->addWidget(topArea, 0);
  
    auto* bodyLayout = new QHBoxLayout();
    bodyLayout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(4), gt::ui::dp(4), gt::ui::dp(4));
    bodyLayout->setSpacing(gt::ui::dp(4));

    utilityRail_ = buildUtilityRail();
    bodyLayout->addWidget(utilityRail_, 0);

    leftInfoPanel_ = buildLeftInfoPanel();
      leftInfoPanel_->setFixedWidth(gt::ui::dp(kProjectBrowserWidthDp));
    bodyLayout->addWidget(leftInfoPanel_, 0);
    geometryCommandPanel_ = buildGeometryCommandPanel();
    geometryCommandPanel_->setFixedWidth(gt::ui::dp(1.5 * kProjectBrowserWidthDp));
    geometryCommandPanel_->hide();
    bodyLayout->addWidget(geometryCommandPanel_, 0);
      QWidget* viewportPanel = buildViewportPanel();
      bodyLayout->addWidget(viewportPanel, 1);

    contextInspectorPanel_ = buildContextInspectorPanel();
    contextInspectorPanel_->setFixedWidth(gt::ui::dp(228));
    bodyLayout->addWidget(contextInspectorPanel_, 0);
  
    rootLayout->addLayout(bodyLayout, 1);
    QWidget* statusPanel = buildStatusBarPanel();
    rootLayout->addWidget(statusPanel, 0);
    connect(qApp, &QCoreApplication::aboutToQuit, this, [this]() {
        saveFloatingDockGeometry(aiDock_, kAiFloatingDockGeometryKey);
        saveFloatingDockGeometry(toolboxDock_, kToolboxFloatingDockGeometryKey);
    });
    refreshContextInspector();
    }

QWidget* MainWindow::buildUtilityRail() {
    auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("utilityRail"));
    frame->setFixedWidth(gt::ui::dp(kUtilityRailWidthDp));

    utilityRailLayout_ = new QVBoxLayout(frame);
    utilityRailLayout_->setContentsMargins(gt::ui::dp(4), gt::ui::dp(6), gt::ui::dp(4), gt::ui::dp(6));
    utilityRailLayout_->setSpacing(gt::ui::dp(2));
    const auto addRailSeparator = [this, frame]() {
        auto* separator = new QFrame(frame);
        separator->setObjectName(QStringLiteral("utilityRailSeparator"));
        separator->setFixedSize(gt::ui::dps(24, 1));
        utilityRailLayout_->addWidget(separator, 0, Qt::AlignHCenter);
    };

    utilityNewBtn_ = createUtilityRailButton(QStringLiteral("new"),
                                             QStringLiteral("new project"),
                                             QStringLiteral("Create a new project"),
                                             frame);
    utilityOpenBtn_ = createUtilityRailButton(QStringLiteral("open"),
                                              QStringLiteral("project_import"),
                                              QStringLiteral("Open a project or model file"),
                                              frame);
    utilitySaveBtn_ = createUtilityRailButton(QStringLiteral("save"),
                                              QStringLiteral("project_save"),
                                              QStringLiteral("Save the current project"),
                                              frame);
    utilitySaveAsBtn_ = createUtilityRailButton(QStringLiteral("saveas"),
                                                QStringLiteral("save_as"),
                                                QStringLiteral("Save as a project or model file"),
                                                frame);
    utilityListBtn_ = createUtilityRailButton(QStringLiteral("list"),
                                              QStringLiteral("list"),
                                              QStringLiteral("List model and result data"),
                                              frame);
    utilityViewSettingsBtn_ = createUtilityRailButton(QStringLiteral("viewsettings"),
                                                      QStringLiteral("viewsettings"),
                                                      QStringLiteral("Display settings"),
                                                      frame);
    utilityMoveBtn_ = createUtilityRailButton(QStringLiteral("move"),
                                              QStringLiteral("move"),
                                              QStringLiteral("Move selection"),
                                              frame);
    utilityCopyBtn_ = createUtilityRailButton(QStringLiteral("copy"),
                                              QStringLiteral("copy"),
                                              QStringLiteral("Copy selection"),
                                              frame);
    utilityMeasureBtn_ = createUtilityRailButton(QStringLiteral("measure"),
                                                QStringLiteral("measure"),
                                                QStringLiteral("尺寸测量：点击线/梁单元测长，或依次点击两个节点测距（m）；Esc 退出"),
                                                frame);
    utilityMeasureBtn_->setCheckable(true);
    utilityMeasureBtn_->setAccessibleName(QCoreApplication::translate("CGCS", "尺寸测量"));
    formatBrushBtn_ = createUtilityRailButton(
        QStringLiteral("formatbrush"),
        QStringLiteral("format_brush"),
        QStringLiteral("格式刷"),
        frame);
    formatBrushBtn_->setCheckable(true);
    utilityGroupBtn_ = createUtilityRailButton(QStringLiteral("group"),
                                               QStringLiteral("group"),
                                               QStringLiteral("Auto grouping"),
                                               frame);
    utilityEditBtn_ = createUtilityRailButton(QStringLiteral("edit"),
                                              QStringLiteral("edit"),
                                              QStringLiteral("Edit current selection or task"),
                                              frame);
    utilityDeleteBtn_ = createUtilityRailButton(QStringLiteral("delete"),
                                                QStringLiteral("delete"),
                                                QStringLiteral("Delete current selection or task"),
                                                frame);
    utilityDeleteUnusedNodesBtn_ = createUtilityRailButton(QStringLiteral("deleteunusednodes"),
                                                           QStringLiteral("delete_useless_nodes"),
                                                           QStringLiteral("Delete nodes not connected to any element"),
                                                           frame);
    utilityClearBtn_ = createUtilityRailButton(QStringLiteral("clear"),
                                               QStringLiteral("clear"),
                                               QStringLiteral("Clear current workspace state"),
                                               frame);

    utilityRailLayout_->addWidget(utilityNewBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityOpenBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilitySaveBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilitySaveAsBtn_, 0, Qt::AlignHCenter);
    addRailSeparator();
    utilityRailLayout_->addWidget(utilityListBtn_, 0, Qt::AlignHCenter);
    addRailSeparator();
    utilityRailLayout_->addWidget(utilityMoveBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityCopyBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityMeasureBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(formatBrushBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityGroupBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityEditBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityDeleteBtn_, 0, Qt::AlignHCenter);
    addRailSeparator();
    utilityRailLayout_->addWidget(utilityDeleteUnusedNodesBtn_, 0, Qt::AlignHCenter);
    utilityRailLayout_->addWidget(utilityClearBtn_, 0, Qt::AlignHCenter);

    utilityRailLayout_->addStretch(1);
    utilityRailLayout_->addWidget(utilityViewSettingsBtn_, 0, Qt::AlignHCenter);

    auto* languageButton = new QToolButton(frame);
    languageButton->setObjectName(QStringLiteral("languageButton"));
    languageButton->setText(QStringLiteral("中/EN"));
    languageButton->setToolTip(gt::ui::isEnglish() ? QStringLiteral("切换到简体中文")
                                                   : QStringLiteral("Switch to English"));
    languageButton->setAccessibleName(languageButton->toolTip());
    languageButton->setFixedSize(gt::ui::dps(34, 28));
    languageButton->setCursor(Qt::PointingHandCursor);
    connect(languageButton, &QToolButton::clicked, this, [this] {
        const bool toEnglish = !gt::ui::isEnglish();
        const auto answer = QMessageBox::question(
            this, QStringLiteral("Language / 语言"),
            toEnglish ? QStringLiteral("Use English the next time CGCS starts?\n下次启动 CGCS 时使用英语吗？")
                      : QStringLiteral("下次启动 CGCS 时使用简体中文吗？\nUse Simplified Chinese the next time CGCS starts?"),
            QMessageBox::Yes | QMessageBox::No, QMessageBox::Yes);
        if (answer == QMessageBox::Yes) {
            QSettings().setValue(QStringLiteral("ui/language"), toEnglish ? QStringLiteral("en") : QStringLiteral("zh"));
        }
    });
    utilityRailLayout_->addWidget(languageButton, 0, Qt::AlignHCenter);

    return frame;
}

QWidget* MainWindow::buildTopWorkspaceArea() {
    auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("topWorkspaceArea"));

    auto* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(gt::ui::dp(1), 0, gt::ui::dp(1), 0);
    layout->setSpacing(0);

    QWidget* tabBar = buildWorkspaceTabBar();
    tabBar->setFixedHeight(gt::ui::dp(34));
    layout->addWidget(tabBar, 0);

    QWidget* toolbarPages = buildToolbarPages();
    toolbarPages->setFixedHeight(gt::ui::dp(62));
    layout->addWidget(toolbarPages, 0);
    return frame;
}

QWidget* MainWindow::buildWorkspaceTabBar() {
    auto* wrapper = new QWidget();
    wrapper->setObjectName(QStringLiteral("workspaceTabBar"));
    wrapper->setFixedHeight(gt::ui::dp(34));
    titleDragBar_ = wrapper;

    workspaceTabGroup_ = new QButtonGroup(this);
    workspaceTabGroup_->setExclusive(true);

    // 标签次序：几何 · 结构 · 形态 · 分析；按钮编号即 WorkspaceTab。
    const QList<QPair<QString, int>> tabs = {
        {QStringLiteral("几何"), GeometryTab},
        {QStringLiteral("结构"), ModellingTab},
        {QStringLiteral("形态"), DesignTab},
        {QStringLiteral("分析 / 后处理"), AnalysisTab}
    };

    auto* layout = new QHBoxLayout(wrapper);
    layout->setContentsMargins(gt::ui::dp(10), 0, 0, 0);
    layout->setSpacing(gt::ui::dp(6));

    // 扁平结构立方体标识：在小尺寸下保持清晰，不再缩放旧的多色位图。
    auto* brandChip = new QLabel(wrapper);
    brandChip->setObjectName(QStringLiteral("workspaceBrandChip"));
    {
        const int chipSize = gt::ui::dp(20);
        QPixmap chip(chipSize, chipSize);
        chip.fill(Qt::transparent);
        QPainter chipPainter(&chip);
        chipPainter.setRenderHint(QPainter::Antialiasing, true);
        QPen markPen(QColor(QStringLiteral("#28c7f7")));
        markPen.setWidthF(std::max(1.4, chipSize / 15.0));
        markPen.setJoinStyle(Qt::RoundJoin);
        markPen.setCapStyle(Qt::RoundCap);
        chipPainter.setPen(markPen);
        chipPainter.setBrush(QColor(40, 199, 247, 18));
        const QPointF top(chipSize * 0.50, chipSize * 0.08);
        const QPointF upperRight(chipSize * 0.87, chipSize * 0.28);
        const QPointF lowerRight(chipSize * 0.87, chipSize * 0.72);
        const QPointF bottom(chipSize * 0.50, chipSize * 0.92);
        const QPointF lowerLeft(chipSize * 0.13, chipSize * 0.72);
        const QPointF upperLeft(chipSize * 0.13, chipSize * 0.28);
        const QPointF center(chipSize * 0.50, chipSize * 0.51);
        chipPainter.drawPolygon(QPolygonF{top, upperRight, lowerRight, bottom, lowerLeft, upperLeft});
        chipPainter.drawLine(top, center);
        chipPainter.drawLine(upperRight, center);
        chipPainter.drawLine(upperLeft, center);
        chipPainter.drawLine(center, bottom);
        brandChip->setPixmap(chip);
    }
    brandChip->setFixedSize(gt::ui::dps(22, 22));
    brandChip->setAlignment(Qt::AlignCenter);
    layout->addWidget(brandChip, 0, Qt::AlignVCenter);

    auto* brandLabel = new QLabel(QStringLiteral("CGCS"), wrapper);
    brandLabel->setObjectName(QStringLiteral("workspaceBrand"));
    layout->addWidget(brandLabel, 0, Qt::AlignVCenter);

    layout->addSpacing(gt::ui::dp(14));

    // 一级工作区只使用下划线表达激活状态，避免消费级的胶囊按钮感。
    auto* tabSegment = new QWidget(wrapper);
    tabSegment->setObjectName(QStringLiteral("workspaceTabSegment"));
    auto* segmentLayout = new QHBoxLayout(tabSegment);
    segmentLayout->setContentsMargins(0, 0, 0, 0);
    segmentLayout->setSpacing(gt::ui::dp(4));

    for (const auto& [text, id] : tabs) {
        QPushButton* button = createTabButton(text, id == currentWorkspaceTab_);
        button->setFixedSize(gt::ui::dp(gt::ui::isEnglish() ? (id == AnalysisTab ? 138 : 88) : (id == AnalysisTab ? 112 : 76)), gt::ui::dp(32));
        workspaceTabGroup_->addButton(button, id);
        segmentLayout->addWidget(button, 0, Qt::AlignVCenter);
    }
    layout->addWidget(tabSegment, 0, Qt::AlignVCenter);

    layout->addStretch(2);

    projectFileLabel_ = new QLabel(QStringLiteral("untitled.cgcs"), wrapper);
    projectFileLabel_->setObjectName(QStringLiteral("workspaceFileLabel"));
    projectFileLabel_->setAlignment(Qt::AlignCenter);
    projectFileLabel_->setFixedWidth(gt::ui::dp(220));
    projectFileLabel_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);
    layout->addWidget(projectFileLabel_, 0, Qt::AlignVCenter);

    layout->addStretch(3);

    layout->addSpacing(gt::ui::dp(4));

    aiDockToggleBtn_ = new gt::ui::AiActivityButton(wrapper);
    aiDockToggleBtn_->setObjectName(QStringLiteral("topAiActionButton"));
    aiDockToggleBtn_->setCheckable(true);
    aiDockToggleBtn_->setText(QStringLiteral("AI"));
    aiDockToggleBtn_->setIcon(gt::ui::cgcsIcon(QStringLiteral("ai")));
    aiDockToggleBtn_->setIconSize(gt::ui::dps(16, 16));
    aiDockToggleBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    aiDockToggleBtn_->setFixedSize(gt::ui::dps(50, 28));
    aiDockToggleBtn_->setAccessibleName(QCoreApplication::translate("CGCS", "AI 助手"));
    aiDockToggleBtn_->setToolTip(QCoreApplication::translate("CGCS", "打开AI助手"));
    connect(aiDockToggleBtn_, &QToolButton::clicked, this, &MainWindow::toggleAiDockWindow);
    layout->addWidget(aiDockToggleBtn_, 0, Qt::AlignVCenter);
    // Owned by the toolbar, so activity remains visible when the AI dock is hidden.
    auto* aiActivityTimer = new QTimer(aiDockToggleBtn_);
    connect(aiActivityTimer, &QTimer::timeout, aiDockToggleBtn_, [this]() {
        const bool busy = aiStatus_.busy;
        static_cast<gt::ui::AiActivityButton*>(aiDockToggleBtn_)->setWorking(busy);
        const QString hint = busy
            ? QCoreApplication::translate("CGCS", "AI 正在工作（关闭窗口后仍会继续）\n%1\n%2\n点击打开或隐藏 AI 助手")
                  .arg(gt::ui::displayText(aiStatus_.title), gt::ui::displayText(aiStatus_.detail))
            : QCoreApplication::translate("CGCS", "打开或隐藏 AI 助手");
        if (aiDockToggleBtn_->toolTip() != hint) {
            aiDockToggleBtn_->setToolTip(hint);
            aiDockToggleBtn_->setAccessibleName(busy
                ? QCoreApplication::translate("CGCS", "AI 助手，正在工作：%1").arg(aiStatus_.title)
                : QCoreApplication::translate("CGCS", "AI 助手"));
        }
    });
    aiActivityTimer->start(250);

    utilityToolboxBtn_ = new QToolButton(wrapper);
    utilityToolboxBtn_->setObjectName(QStringLiteral("topToolboxActionButton"));
    utilityToolboxBtn_->setCheckable(true);
    utilityToolboxBtn_->setText(QStringLiteral("APP"));
    utilityToolboxBtn_->setIcon(gt::ui::cgcsIcon(QStringLiteral("toolbox")));
    utilityToolboxBtn_->setIconSize(gt::ui::dps(16, 16));
    utilityToolboxBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    utilityToolboxBtn_->setFixedSize(gt::ui::dps(58, 28));
    utilityToolboxBtn_->setAccessibleName(QCoreApplication::translate("CGCS", "扩展工具"));
    utilityToolboxBtn_->setToolTip(QCoreApplication::translate("CGCS", "打开拓展工具"));
    connect(utilityToolboxBtn_, &QToolButton::clicked, this, &MainWindow::toggleToolboxDockWindow);
    layout->addWidget(utilityToolboxBtn_, 0, Qt::AlignVCenter);

    layout->addSpacing(gt::ui::dp(4));

    auto* controlRow = new QWidget(wrapper);
    controlRow->setFixedHeight(gt::ui::dp(30));
    controlRow->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    auto* controlLayout = new QHBoxLayout(controlRow);
    controlLayout->setContentsMargins(0, 0, 0, 0);
    controlLayout->setSpacing(0);
    controlLayout->setAlignment(Qt::AlignCenter);

    auto* minimizeButton = new QToolButton(controlRow);
    minimizeButton->setObjectName(QStringLiteral("windowControlButton"));
    minimizeButton->setText(QString());
    minimizeButton->setToolButtonStyle(Qt::ToolButtonIconOnly);
    minimizeButton->setIcon(makeWindowControlIcon(QStringLiteral("min")));
    minimizeButton->setIconSize(gt::ui::dps(13, 13));
    minimizeButton->setAutoRaise(true);
    minimizeButton->setFixedSize(gt::ui::dps(38, 30));
    minimizeButton->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    minimizeButton->setToolTip(gt::ui::zhText(QStringLiteral("Minimize window")));
    connect(minimizeButton, &QToolButton::clicked, this, &QWidget::showMinimized);
    controlLayout->addWidget(minimizeButton, 0, Qt::AlignVCenter);

    auto* maximizeButton = new QToolButton(controlRow);
    maximizeButton->setObjectName(QStringLiteral("windowControlButton"));
    maximizeButton->setText(QString());
    maximizeButton->setToolButtonStyle(Qt::ToolButtonIconOnly);
    maximizeButton->setIcon(makeWindowControlIcon(QStringLiteral("max")));
    maximizeButton->setIconSize(gt::ui::dps(13, 13));
    maximizeButton->setAutoRaise(true);
    maximizeButton->setFixedSize(gt::ui::dps(38, 30));
    maximizeButton->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    maximizeButton->setToolTip(gt::ui::zhText(QStringLiteral("Maximize or restore window")));
    connect(maximizeButton, &QToolButton::clicked, this, [this]() {
        if (isMaximized()) {
            showNormal();
        } else {
            showMaximized();
        }
    });
    controlLayout->addWidget(maximizeButton, 0, Qt::AlignVCenter);

    auto* closeButton = new QToolButton(controlRow);
    closeButton->setObjectName(QStringLiteral("windowCloseButton"));
    closeButton->setText(QString());
    closeButton->setToolButtonStyle(Qt::ToolButtonIconOnly);
    closeButton->setIcon(makeWindowControlIcon(QStringLiteral("close")));
    closeButton->setIconSize(gt::ui::dps(13, 13));
    closeButton->setAutoRaise(true);
    closeButton->setFixedSize(gt::ui::dps(38, 30));
    closeButton->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    closeButton->setToolTip(gt::ui::zhText(QStringLiteral("Close window")));
    connect(closeButton, &QToolButton::clicked, this, &QWidget::close);
    controlLayout->addWidget(closeButton, 0, Qt::AlignVCenter);

    layout->addWidget(controlRow, 0, Qt::AlignVCenter);

    connect(workspaceTabGroup_, &QButtonGroup::idClicked, this, &MainWindow::handleWorkspaceTabChanged);
    return wrapper;
}

QWidget* MainWindow::buildToolbarPages() {
    auto* host = new QWidget();
    host->setObjectName(QStringLiteral("toolbarArea"));
    auto* hostLayout = new QHBoxLayout(host);
    hostLayout->setContentsMargins(0, 0, 0, 0);
    hostLayout->setSpacing(0);

    topToolbarStack_ = new QStackedWidget(host);
    topToolbarStack_->setObjectName(QStringLiteral("topToolbarStack"));
    topToolbarStack_->setContentsMargins(0, 0, 0, 0);
    topToolbarStack_->addWidget(buildModellingToolbarPage());
    topToolbarStack_->addWidget(buildDesignToolbarPage());
    topToolbarStack_->addWidget(buildAnalysisToolbarPage());
    topToolbarStack_->addWidget(buildGeometryToolbarPage());
    hostLayout->addWidget(topToolbarStack_, 1);

    solverControlPanel_ = buildSolverControlPanel();
    attachSolverControlPanelToCurrentToolbar();
    return host;
}

QWidget* MainWindow::buildAiToolbarPage() {
    auto* page = new QWidget();
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(gt::ui::dp(2), 0, gt::ui::dp(2), 0);
    layout->setSpacing(gt::ui::dp(6));

    auto* strip = createToolbarCard(page);
    strip->setMinimumHeight(gt::ui::dp(42));
    aiToolbarLayout_ = new QHBoxLayout(strip);
    aiToolbarLayout_->setContentsMargins(gt::ui::dp(4), gt::ui::dp(3), gt::ui::dp(4), gt::ui::dp(3));
    aiToolbarLayout_->setSpacing(gt::ui::dp(2));

    aiUrlEdit_ = new QLineEdit(strip);
    aiUrlEdit_->hide();
    aiUrlEdit_->setText(QStringLiteral("https://api.4399ai.cn/v1/responses"));

    aiApiKeyEdit_ = new QLineEdit(strip);
    aiApiKeyEdit_->hide();
    aiApiKeyEdit_->setEchoMode(QLineEdit::Password);

    aiSettingsBtn_ = new QPushButton(QCoreApplication::translate("CGCS", "配置"), strip);
    aiSettingsBtn_->setFixedSize(gt::ui::dps(gt::ui::isEnglish() ? 78 : 56, 30));
    connect(aiSettingsBtn_, &QPushButton::clicked, this, &MainWindow::handleAiSettingsClicked);

    aiConnectBtn_ = new QPushButton(QCoreApplication::translate("CGCS", "测试连接"), strip);
    aiConnectBtn_->setMinimumSize(gt::ui::dps(84, 30));
    connect(aiConnectBtn_, &QPushButton::clicked, this, &MainWindow::handleAiConnectClicked);

    aiModelCombo_ = new QComboBox(strip);
    aiModelCombo_->setEditable(true);
    aiModelCombo_->setPlaceholderText(QCoreApplication::translate("CGCS", "模型"));
    aiModelCombo_->setEnabled(false);
    aiModelCombo_->setMinimumSize(gt::ui::dps(120, 30));
    aiModelCombo_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    connect(aiModelCombo_, &QComboBox::currentTextChanged, this, [this]() {
        // A different model may accept different parameters and tools.
        resetAiProviderAdaptations();
        aiStatus_.configure(aiEndpointUrl(), aiModelName());
        if (!aiStatus_.busy) updateAiConnectionStatus(QStringLiteral("连接"), QColor(143, 163, 183));
        saveAiConnectionSettings();
    });

    aiSendBtn_ = new QPushButton(QCoreApplication::translate("CGCS", "发送"), strip);
    aiSendBtn_->setFixedSize(gt::ui::dps(56, 30));
    connect(aiSendBtn_, &QPushButton::clicked, this, [this]() {
        if (aiStatus_.busy) requestAiStop();
        else handleAiSendClicked();
    });

    aiToolbarLayout_->addWidget(aiSettingsBtn_);
    aiToolbarLayout_->addWidget(aiConnectBtn_);
    aiToolbarLayout_->addWidget(aiModelCombo_, 1);
    aiToolbarLayout_->addWidget(aiSendBtn_);

    aiStatusWidget_ = new gt::ai::StatusWidget(&aiStatus_, page);
    aiStatusWidget_->setMinimumHeight(gt::ui::dp(104));
    loadAiConnectionSettings();
    aiStatus_.configure(aiEndpointUrl(), aiModelName());
    updateAiTokenUsageLabel();
    scheduleAiAutoConnect();

    layout->addWidget(strip);
    layout->addWidget(aiStatusWidget_);
    return page;
}

QWidget* MainWindow::buildAiDockContent(QWidget* parent) {
    auto* content = new QWidget(parent);
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8));
    layout->setSpacing(gt::ui::dp(6));

    aiChatPanel_ = buildAiChatPanel(content);
    layout->addWidget(aiChatPanel_, 1);
    layout->addWidget(buildAiToolbarPage(), 0);
    return content;
}

void MainWindow::buildAiDockWindow() {
    if (aiDock_ != nullptr) {
        return;
    }

    aiDock_ = new QDockWidget(QStringLiteral("AI助手"), this);
    aiDock_->setObjectName(QStringLiteral("aiDockWindow"));
    aiDock_->setTitleBarWidget(
        new FloatingDockTitleBar(aiDock_, QStringLiteral("AI 助手"), QStringLiteral("ai")));
    aiDock_->setFeatures(QDockWidget::DockWidgetClosable
                         | QDockWidget::DockWidgetMovable
                         | QDockWidget::DockWidgetFloatable);
    aiDock_->setAttribute(Qt::WA_DeleteOnClose, false);
    aiDock_->setMinimumWidth(gt::ui::dp(460));
    aiDock_->setWidget(buildAiDockContent(aiDock_));
    aiDock_->hide();
    addDockWidget(Qt::RightDockWidgetArea, aiDock_);
    aiDock_->setFloating(true);
    aiDock_->setAllowedAreas(Qt::NoDockWidgetArea);
    restoreFloatingDockGeometry(aiDock_,
                                this,
                                kAiFloatingDockGeometryKey,
                                gt::ui::dps(kAiFloatingDockWidthDp, kAiFloatingDockHeightDp),
                                gt::ui::dp(18));
    aiDock_->hide();

    connect(aiDock_, &QDockWidget::visibilityChanged, this, [this](bool visible) {
        if (aiDockToggleBtn_ != nullptr) {
            const QSignalBlocker blocker(aiDockToggleBtn_);
            aiDockToggleBtn_->setChecked(visible);
        }
        if (!visible) {
            saveFloatingDockGeometry(aiDock_, kAiFloatingDockGeometryKey);
        }
    });
}

void MainWindow::toggleAiDockWindow() {
    if (aiDock_ == nullptr) {
        buildAiDockWindow();
    }
    if (aiDock_ == nullptr) {
        return;
    }

    if (aiDock_->isVisible()) {
        aiDock_->hide();
    } else {
        if (!aiDock_->isFloating()) {
            aiDock_->setFloating(true);
        }
        ensureFloatingDockTitleVisible(aiDock_, this, gt::ui::dp(18));
        aiDock_->show();
        aiDock_->raise();
        aiDock_->activateWindow();
    }
}

void MainWindow::buildToolboxDockWindow() {
    if (toolboxDock_ != nullptr) {
        return;
    }

    toolboxDock_ = new QDockWidget(QStringLiteral("扩展工具"), this);
    toolboxDock_->setObjectName(QStringLiteral("toolboxDockWindow"));
    toolboxDock_->setStyleSheet(toolboxStyleSheet());
    toolboxDock_->setTitleBarWidget(
        new FloatingDockTitleBar(toolboxDock_, QStringLiteral("扩展工具"), QStringLiteral("toolbox")));
    toolboxDock_->setFeatures(QDockWidget::DockWidgetClosable
                              | QDockWidget::DockWidgetMovable
                              | QDockWidget::DockWidgetFloatable);
    toolboxDock_->setAttribute(Qt::WA_DeleteOnClose, false);
    toolboxDock_->setMinimumWidth(gt::ui::dp(330));
    toolboxDock_->setWidget(buildToolboxDockContent(toolboxDock_));
    toolboxDock_->hide();
    addDockWidget(Qt::RightDockWidgetArea, toolboxDock_);
    toolboxDock_->setFloating(true);
    toolboxDock_->setAllowedAreas(Qt::NoDockWidgetArea);
    restoreFloatingDockGeometry(
        toolboxDock_,
        this,
        kToolboxFloatingDockGeometryKey,
        gt::ui::dps(kToolboxFloatingDockWidthDp, kToolboxFloatingDockHeightDp),
        gt::ui::dp(kAiFloatingDockWidthDp + 58.0));
    toolboxDock_->hide();

    connect(toolboxDock_, &QDockWidget::visibilityChanged, this, [this](bool visible) {
        if (utilityToolboxBtn_ != nullptr) {
            const QSignalBlocker blocker(utilityToolboxBtn_);
            utilityToolboxBtn_->setChecked(visible);
        }
        if (!visible) {
            saveFloatingDockGeometry(toolboxDock_, kToolboxFloatingDockGeometryKey);
        }
    });
}

QWidget* MainWindow::buildToolboxDockContent(QWidget* parent) {
    auto* content = new QWidget(parent);
    content->setObjectName(QStringLiteral("toolboxContent"));
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(10));
    layout->setSpacing(gt::ui::dp(7));

    toolboxSearchEdit_ = new QLineEdit(content);
    toolboxSearchEdit_->setObjectName(QStringLiteral("toolboxSearchEdit"));
    toolboxSearchEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "搜索工具、模板、优化、诊断..."));
    toolboxSearchEdit_->setClearButtonEnabled(true);
    layout->addWidget(toolboxSearchEdit_, 0);

    auto* categoryRow = new QWidget(content);
    auto* categoryLayout = new QHBoxLayout(categoryRow);
    categoryLayout->setContentsMargins(0, 0, 0, 0);
    categoryLayout->setSpacing(gt::ui::dp(5));
    toolboxCategoryGroup_ = new QButtonGroup(this);
    toolboxCategoryGroup_->setExclusive(true);

    auto addCategoryButton = [this, categoryLayout, categoryRow](const QString& text,
                                                                 const QString& category,
                                                                 bool checked = false) {
        auto* button = new QToolButton(categoryRow);
        button->setObjectName(QStringLiteral("toolboxCategoryButton"));
        button->setText(text);
        button->setProperty("toolboxCategory", category);
        button->setCheckable(true);
        button->setChecked(checked);
        button->setToolButtonStyle(Qt::ToolButtonTextOnly);
        toolboxCategoryGroup_->addButton(button);
        categoryLayout->addWidget(button, 0);
        return button;
    };
    addCategoryButton(QStringLiteral("全部"), QString(), true);
    addCategoryButton(QStringLiteral("模板"), QStringLiteral("模板"));
    addCategoryButton(QStringLiteral("优化"), QStringLiteral("优化"));
    addCategoryButton(QStringLiteral("分析"), QStringLiteral("分析"));
    addCategoryButton(QStringLiteral("制造"), QStringLiteral("制造"));
    addCategoryButton(QCoreApplication::translate("CGCS", "诊断"), QCoreApplication::translate("CGCS", "诊断"));
    categoryLayout->addStretch(1);
    layout->addWidget(categoryRow, 0);

    auto* scrollArea = new QScrollArea(content);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scrollArea->setStyleSheet(QStringLiteral("QScrollArea { background: transparent; border: none; }"));
    auto* listHost = new QWidget(scrollArea);
    auto* listLayout = new QVBoxLayout(listHost);
    listLayout->setContentsMargins(0, 0, gt::ui::dp(2), 0);
    listLayout->setSpacing(gt::ui::dp(7));

    toolboxToolCards_.clear();
    auto addTool = [this, listHost, listLayout](const QString& toolId,
                                                const QString& category,
                                                const QString& title,
                                                const QString& description,
                                                const QString& keywords) {
        QWidget* card = createToolboxToolCard(listHost, toolId, category, title, description, keywords);
        toolboxToolCards_.push_back(card);
        listLayout->addWidget(card, 0);
    };

    addTool(QStringLiteral("template.space_frame"),
            QStringLiteral("模板"),
            QStringLiteral("网架模板"),
            QStringLiteral("快速创建平面、柱面或球面双层网架。"),
            QStringLiteral("space frame 网架 球面 柱面 双层"));
    addTool(QStringLiteral("template.curve_grid_frame"),
            QStringLiteral("模板"),
            QStringLiteral("曲面网架"),
            QStringLiteral("沿自定义曲线或斜线创建双层曲面网架。"),
            QStringLiteral("curve grid frame 曲面 网架 曲线 斜线 双层"));
    addTool(QStringLiteral("template.spherical_shell"),
            QStringLiteral("模板"),
            QStringLiteral("球面网壳"),
            QStringLiteral("创建 Kiewitt、Schwedler、三向或测地单层网壳。"),
            QStringLiteral("spherical lattice shell 球面 网壳 kiewitt schwedler"));
    addTool(QStringLiteral("template.cable_net"),
            QStringLiteral("模板"),
            QStringLiteral("索网模板"),
            QStringLiteral("创建鞍形或边界支承索网模型。"),
            QStringLiteral("cable net 索网 鞍形 边界"));
    addTool(QStringLiteral("template.cable_dome"),
            QStringLiteral("模板"),
            QStringLiteral("索穹顶模板"),
            QStringLiteral("创建 Geiger/肋环、葵花或 Levy 索穹顶。"),
            QStringLiteral("cable dome geiger levy rib ring sunflower 索穹顶"));
    addTool(QStringLiteral("template.cable_truss"),
            QStringLiteral("模板"),
            QStringLiteral("轮辐式索桁架"),
            QStringLiteral("创建椭圆边界、中部开口的双层内环轮辐式索桁架屋盖。"),
            QStringLiteral("spoke wheel cable truss 索桁架 轮辐 车辐 椭圆 内环 开口"));
    addTool(QStringLiteral("template.ring_truss"),
            QStringLiteral("模板"),
            QStringLiteral("环桁架"),
            QStringLiteral("沿圆/椭圆环布置三角形或菱形截面的管桁架（主梁+横隔框+Warren 腹杆）。"),
            QStringLiteral("ring truss 环桁架 环梁 三角形 菱形 管桁架 主梁 腹杆"));
    addTool(QStringLiteral("template.string_truss"),
            QStringLiteral("模板"),
            QStringLiteral("张弦桁架"),
            QStringLiteral("创建倒三角/矩形/正三角空间张弦桁架，支持竖向/V 形斜撑、滑动连续索及多榀屋盖布置。"),
            QStringLiteral("string truss beam string structure bss tss 张弦桁架 张弦梁 管桁架 倒三角 矩形 正三角 下弦索 滑动连续索 滑移索 撑杆 V形斜撑 预应力 屋盖"));
    addTool(QStringLiteral("template.transmission_line"),
            QStringLiteral("模板"),
            QStringLiteral("输电塔线"),
            QStringLiteral("创建酒杯型、猫头型或双回路鼓型角钢塔，多基塔之间按弧垂连导线与地线。"),
            QStringLiteral("transmission tower line conductor ground wire 输电塔 输电线路 铁塔 酒杯 猫头 鼓型 双回路 导线 地线 绝缘子 拉索"));
    addTool(QStringLiteral("template.inflatable_capsule"),
            QStringLiteral("模板"),
            QStringLiteral("充气膜模板"),
            QStringLiteral("创建建筑用半胶囊型充气膜结构。"),
            QStringLiteral("inflatable capsule membrane 充气膜 胶囊 膜"));
    addTool(QStringLiteral("manufacturing.membrane_cutting"),
            QStringLiteral("制造"),
            QStringLiteral("膜结构裁剪"),
            QStringLiteral("从膜面生成测地线分幅、裁剪片展开、补偿和 DXF/CSV 输出。"),
            QStringLiteral("membrane cutting pattern geodesic seam dxf csv 裁剪 展开 补偿 缝边 膜"));
    addTool(QStringLiteral("optimization.full_stress_section"),
            QStringLiteral("优化"),
            QStringLiteral("满应力截面选配"),
            QStringLiteral("根据静力包络自动推荐并写回构件截面。"),
            QStringLiteral("full stress section optimize 截面 选配 满应力"));
    addTool(QStringLiteral("optimization.structure"),
            QStringLiteral("优化"),
            QStringLiteral("工程结构优化"),
            QStringLiteral("在独立窗口中联合优化节点形状和索预应力分组，查看结果后应用到模型。"),
            QStringLiteral("structural shape prestress optimize 工程结构优化 形状优化 预应力优化 索力优化 整体变形 最大位移 索力均匀性"));
    addTool(QStringLiteral("analysis.construction"),
            QStringLiteral("分析"),
            QStringLiteral("施工过程模拟"),
            QStringLiteral("基于当前模型分阶段激活构件、提升和张拉，在独立窗口查看子步结果及过程动画。"),
            QStringLiteral("construction stage activation lifting tension 施工 阶段 激活 提升 张拉 子步 动画"));
    addTool(QStringLiteral("analysis.gradient_matrix"),
            QStringLiteral("分析"),
            QStringLiteral("灵敏度分析（梯度矩阵）"),
            QStringLiteral("选择变化参数、荷载工况和响应，计算灵敏度矩阵。"),
            QStringLiteral("gradient sensitivity matrix 梯度 灵敏度 参数 响应 荷载 工况"));
    addTool(QStringLiteral("analysis.global_stability"),
            QStringLiteral("分析"),
            QStringLiteral("整体稳定分析"),
            QStringLiteral("计算所选设计荷载下的线性屈曲系数和非线性稳定系数。"),
            QStringLiteral("global stability buckling 整体稳定系数 屈曲 初始缺陷 极限荷载"));
    addTool(QStringLiteral("analysis.cable_rupture"),
            QStringLiteral("分析"),
            QStringLiteral("断索动力分析"),
            QStringLiteral("在指定时刻切断索单元，求解断索引起的非线性动力时程响应。"),
            QStringLiteral("cable rupture break dynamic time history 断索 断缆 失效 动力 时程 冲击"));
    addTool(QStringLiteral("analysis.quadruped"), QStringLiteral("分析"),
            gt::ui::isEnglish() ? QStringLiteral("Flexible quadruped") : QStringLiteral("刚柔四足"),
            gt::ui::isEnglish() ? QStringLiteral("Open a quadruped with cables, rods and knee flexures in a new window.")
                                : QStringLiteral("在新窗口打开带膝部索、杆、梁的四足跳跃算例。"),
            QStringLiteral("robot quadruped jump 机器人 机器狗 跳跃 关节驱动 Ctrl+Alt+R"));
    addTool(QStringLiteral("analysis.backflip"), QStringLiteral("分析"),
            gt::ui::isEnglish() ? QStringLiteral("Quadruped backflip") : QStringLiteral("四足后空翻"),
            gt::ui::isEnglish() ? QStringLiteral("Open an eight-axis ideal joint drive example in a new window.")
                                : QStringLiteral("在新窗口打开八轴理想位置驱动的后空翻算例。"),
            QStringLiteral("robot quadruped backflip 机器人 机器狗 关节驱动"));
    addTool(QStringLiteral("analysis.motor-cable"), QStringLiteral("分析"),
            gt::ui::isEnglish() ? QStringLiteral("Joint motor and cable") : QStringLiteral("运动副与弹性索"),
            gt::ui::isEnglish() ? QStringLiteral("Open a motor and elastic cable example in a new window.")
                                : QStringLiteral("在新窗口打开电机和弹性索耦合算例。"),
            QStringLiteral("joint motor cable 电机 索 驱动"));
    addTool(QStringLiteral("analysis.cable_jump"), QStringLiteral("分析"),
            gt::ui::isEnglish() ? QStringLiteral("Cable drive optimization") : QStringLiteral("索驱动优化"),
            gt::ui::isEnglish() ? QStringLiteral("Optimize cable commands for height at a specified time.")
                                : QStringLiteral("以指定时刻的质量加权高度为目标，优化张拉整体的收索幅度。"),
            QStringLiteral("robot cable optimization jump 张拉整体 机器人 跳跃 梯度"));
    addTool(QStringLiteral("analysis.driven_dynamic"),
            QStringLiteral("分析"),
            gt::ui::isEnglish() ? QStringLiteral("Drive curves") : QStringLiteral("驱动时程"),
            gt::ui::isEnglish() ? QStringLiteral("Set cable, joint and pneumatic curves for dynamic or static steps.")
                                : QStringLiteral("设置绳驱、关节与充气曲线，选择动力积分或逐步静力平衡。"),
            QStringLiteral("driven actuation cable pneumatic joint 驱动 充气 收索 关节 原长 动力 静力 时程"));
    if (!gt::ui::isEnglish()) {
        addTool(QStringLiteral("analysis.calculation_report"),
                QStringLiteral("分析"),
                QStringLiteral("结构计算书导出"),
                QStringLiteral("按交付标准自动生成含三维视图、云图、曲线图表与规范验算的 Word (.docx) 结构计算书。"),
                QStringLiteral("calculation report word docx 计算书 报告 导出 规范验算"));
    }
    addTool(QStringLiteral("diagnostics.model_health"),
            QCoreApplication::translate("CGCS", "诊断"),
            QStringLiteral("模型健康检查"),
            QStringLiteral("检查几何、材料、约束、荷载和质量数据。"),
            QStringLiteral("diagnose model health 模型 健康 检查 几何 材料 约束 荷载"));
    addTool(QStringLiteral("diagnostics.nonconvergence"),
            QCoreApplication::translate("CGCS", "诊断"),
            QStringLiteral("不收敛诊断"),
            QStringLiteral("定位求解失败任务中的残差和潜在问题。"),
            QStringLiteral("solve failure nonconverged residual 不收敛 失败 残差"));

    listLayout->addStretch(1);
    scrollArea->setWidget(listHost);
    layout->addWidget(scrollArea, 1);

    connect(toolboxSearchEdit_, &QLineEdit::textChanged, this, &MainWindow::updateToolboxToolFilter);
    connect(toolboxCategoryGroup_,
            qOverload<QAbstractButton*>(&QButtonGroup::buttonClicked),
            this,
            [this](QAbstractButton*) { updateToolboxToolFilter(); });
    return content;
}

QWidget* MainWindow::createToolboxToolCard(QWidget* parent,
                                          const QString& toolId,
                                          const QString& category,
                                          const QString& title,
                                          const QString& description,
                                          const QString& keywords) {
    auto* card = new ToolboxCardFrame(parent);
    card->setObjectName(QStringLiteral("toolboxCard"));
    card->setProperty("toolboxToolId", toolId);
    card->setProperty("toolboxCategory", category);
    card->setProperty("toolboxSearchText",
                      QStringLiteral("%1 %2 %3 %4")
                          .arg(gt::ui::displayText(category), gt::ui::displayText(title), gt::ui::displayText(description), keywords)
                          .toLower());
    card->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    card->setCursor(Qt::PointingHandCursor);
    card->onClicked = [this, toolId, title]() {
        if (toolId == QStringLiteral("template.space_frame")) {
            openSpaceFrameTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.curve_grid_frame")) {
            openCurveGridFrameTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.spherical_shell")) {
            openSphericalShellTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.cable_net")) {
            openCableNetTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.cable_dome")) {
            openCableDomeTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.cable_truss")) {
            openCableTrussTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.ring_truss")) {
            openRingTrussTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.string_truss")) {
            openStringTrussTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.transmission_line")) {
            openTransmissionTowerTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("template.inflatable_capsule")) {
            openInflatableCapsuleTemplateTool();
            return;
        }
        if (toolId == QStringLiteral("manufacturing.membrane_cutting")) {
            handleMembraneCuttingPattern();
            return;
        }
        if (toolId == QStringLiteral("optimization.full_stress_section")) {
            openFullStressSectionOptimizationTool();
            return;
        }
        if (toolId == QStringLiteral("optimization.structure")) {
            openStructuralOptimizationTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.gradient_matrix")) {
            openGradientAnalysisTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.construction")) {
            openConstructionSimulationTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.quadruped") || toolId == QStringLiteral("analysis.backflip")
            || toolId == QStringLiteral("analysis.motor-cable")) {
            launchDriveExample(toolId.section('.', 1));
            return;
        }
        if (toolId == QStringLiteral("analysis.cable_jump")) {
            openCableJumpTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.driven_dynamic")) {
            openDrivenDynamicTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.global_stability")) {
            openGlobalStabilityTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.cable_rupture")) {
            openCableRuptureDynamicTool();
            return;
        }
        if (toolId == QStringLiteral("analysis.calculation_report")) {
            handleExportCalculationReport();
            return;
        }
        if (toolId == QStringLiteral("diagnostics.model_health")) {
            openModelHealthCheckTool();
            return;
        }
        setStatusOverrideText(QCoreApplication::translate("CGCS", "%1 工具入口已预留，具体功能尚未接入。").arg(title));
    };

    auto* layout = new QVBoxLayout(card);
    layout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(9), gt::ui::dp(10), gt::ui::dp(9));
    layout->setSpacing(gt::ui::dp(3));

    auto* titleLabel = new QLabel(gt::ui::displayText(title), card);
    titleLabel->setObjectName(QStringLiteral("toolboxCardTitle"));
    titleLabel->setWordWrap(true);
    layout->addWidget(titleLabel, 0);

    auto* descriptionLabel = new QLabel(gt::ui::displayText(description), card);
    descriptionLabel->setObjectName(QStringLiteral("toolboxCardDescription"));
    descriptionLabel->setWordWrap(true);
    layout->addWidget(descriptionLabel, 0);

    return card;
}

void MainWindow::toggleToolboxDockWindow() {
    if (toolboxDock_ == nullptr) {
        buildToolboxDockWindow();
    }
    if (toolboxDock_ == nullptr) {
        return;
    }

    if (toolboxDock_->isVisible()) {
        toolboxDock_->hide();
    } else {
        if (!toolboxDock_->isFloating()) {
            toolboxDock_->setFloating(true);
        }
        ensureFloatingDockTitleVisible(
            toolboxDock_, this, gt::ui::dp(kAiFloatingDockWidthDp + 58.0));
        toolboxDock_->show();
        toolboxDock_->raise();
        toolboxDock_->activateWindow();
        if (toolboxSearchEdit_ != nullptr) {
            toolboxSearchEdit_->setFocus(Qt::OtherFocusReason);
        }
    }
}

void MainWindow::updateToolboxToolFilter() {
    QString category;
    if (toolboxCategoryGroup_ != nullptr && toolboxCategoryGroup_->checkedButton() != nullptr) {
        category = toolboxCategoryGroup_->checkedButton()->property("toolboxCategory").toString();
    }
    const QString query = toolboxSearchEdit_ != nullptr
                              ? toolboxSearchEdit_->text().trimmed().toLower()
                              : QString();
    const QStringList terms = query.split(QRegularExpression(QStringLiteral("\\s+")), Qt::SkipEmptyParts);

    for (QWidget* card : std::as_const(toolboxToolCards_)) {
        if (card == nullptr) {
            continue;
        }
        const QString cardCategory = card->property("toolboxCategory").toString();
        const QString searchText = card->property("toolboxSearchText").toString();
        bool visible = category.isEmpty() || cardCategory == category;
        for (const QString& term : terms) {
            visible = visible && searchText.contains(term);
        }
        card->setVisible(visible);
    }
}

QWidget* MainWindow::buildSolverControlPanel() {
    auto* frame = new QFrame(topToolbarStack_);
    frame->setObjectName(QStringLiteral("solverControlPanel"));
    frame->setFixedSize(gt::ui::dps(278, 56));

    auto* layout = new QHBoxLayout(frame);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(3), gt::ui::dp(8), gt::ui::dp(3));
    layout->setSpacing(gt::ui::dp(6));

    layout->addWidget(createToolbarSubSeparator(frame), 0, Qt::AlignVCenter);

    auto* inputColumn = new QWidget(frame);
    inputColumn->setFixedSize(gt::ui::dps(200, 50));
    auto* inputLayout = new QGridLayout(inputColumn);
    inputLayout->setContentsMargins(0, 0, 0, 0);
    inputLayout->setHorizontalSpacing(gt::ui::dp(4));
    inputLayout->setVerticalSpacing(gt::ui::dp(2));
    inputLayout->setColumnStretch(0, 0);
    inputLayout->setColumnStretch(1, 1);

    auto* algorithmLabel = new QLabel(QCoreApplication::translate("CGCS", "算法"), inputColumn);
    algorithmLabel->setObjectName(QStringLiteral("solverControlLabel"));
    algorithmLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    algorithmLabel->setFixedWidth(gt::ui::dp(34));

    auto* toleranceLabel = new QLabel(QCoreApplication::translate("CGCS", "容差"), inputColumn);
    toleranceLabel->setObjectName(QStringLiteral("solverControlLabel"));
    toleranceLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    toleranceLabel->setFixedWidth(gt::ui::dp(34));

    topSolverAlgorithmCombo_ = new QComboBox(frame);
    topSolverAlgorithmCombo_->setObjectName(QStringLiteral("solverAlgorithmCombo"));
    topSolverAlgorithmCombo_->setFixedSize(gt::ui::dps(110, 24));
    topSolverAlgorithmCombo_->setToolTip(QCoreApplication::translate("CGCS", "当前任务的求解算法"));
    populateSolverAlgorithmCombo(topSolverAlgorithmCombo_);

    topSolverAdvancedBtn_ = new QToolButton(frame);
    topSolverAdvancedBtn_->setObjectName(QStringLiteral("toolbarMicroButton"));
    topSolverAdvancedBtn_->setIcon(style()->standardIcon(QStyle::SP_FileDialogDetailedView));
    topSolverAdvancedBtn_->setIconSize(gt::ui::dps(15, 15));
    topSolverAdvancedBtn_->setFixedSize(gt::ui::dps(22, 24));
    topSolverAdvancedBtn_->setToolTip(QCoreApplication::translate("CGCS", "高级求解设置"));

    topSolverToleranceEdit_ = new QLineEdit(frame);
    topSolverToleranceEdit_->setObjectName(QStringLiteral("solverToleranceEdit"));
    topSolverToleranceEdit_->setAlignment(Qt::AlignCenter);
    topSolverToleranceEdit_->setText(formatSolverTolerance(1.0e-6));
    topSolverToleranceEdit_->setFixedSize(gt::ui::dps(110, 24));
    topSolverToleranceEdit_->setToolTip(QCoreApplication::translate("CGCS", "当前任务的 RMS 残差容差"));
    auto* toleranceValidator = new QDoubleValidator(kMinimumSolverTolerance, kMaximumSolverTolerance,
                                                    12, topSolverToleranceEdit_);
    toleranceValidator->setNotation(QDoubleValidator::ScientificNotation);
    toleranceValidator->setLocale(QLocale::c());
    topSolverToleranceEdit_->setValidator(toleranceValidator);

    auto* algorithmRow = new QWidget(inputColumn);
    auto* algorithmRowLayout = new QHBoxLayout(algorithmRow);
    algorithmRowLayout->setContentsMargins(0, 0, 0, 0);
    algorithmRowLayout->setSpacing(gt::ui::dp(3));
    algorithmRowLayout->addWidget(topSolverAlgorithmCombo_, 0, Qt::AlignLeft | Qt::AlignVCenter);
    algorithmRowLayout->addWidget(topSolverAdvancedBtn_, 0, Qt::AlignLeft | Qt::AlignVCenter);
    algorithmRowLayout->addStretch(1);

    inputLayout->addWidget(algorithmLabel, 0, 0, Qt::AlignRight | Qt::AlignVCenter);
    inputLayout->addWidget(algorithmRow, 0, 1, Qt::AlignLeft | Qt::AlignVCenter);
    topSolverAutoToleranceCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "自动"), inputColumn);
    topSolverAutoToleranceCheck_->setObjectName(QStringLiteral("solverAutoToleranceCheck"));
    topSolverAutoToleranceCheck_->setToolTip(QCoreApplication::translate("CGCS", "使用根据荷载与索力自动生成的容差"));
    topSolverAutoToleranceCheck_->setFixedHeight(gt::ui::dp(24));

    auto* toleranceRow = new QWidget(inputColumn);
    auto* toleranceRowLayout = new QHBoxLayout(toleranceRow);
    toleranceRowLayout->setContentsMargins(0, 0, 0, 0);
    toleranceRowLayout->setSpacing(gt::ui::dp(4));
    toleranceRowLayout->addWidget(topSolverToleranceEdit_, 0, Qt::AlignLeft | Qt::AlignVCenter);
    toleranceRowLayout->addWidget(topSolverAutoToleranceCheck_, 0, Qt::AlignLeft | Qt::AlignVCenter);
    toleranceRowLayout->addStretch(1);

    inputLayout->addWidget(toleranceLabel, 1, 0, Qt::AlignRight | Qt::AlignVCenter);
    inputLayout->addWidget(toleranceRow, 1, 1, Qt::AlignLeft | Qt::AlignVCenter);

    // 运行按钮贯通两行、图标+文字一体，与左侧输入区同卡片成一个整体。
    topRunBtn_ = new QToolButton(frame);
    topRunBtn_->setObjectName(QStringLiteral("topRunButton"));
    topRunBtn_->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
    topRunBtn_->setIcon(makeRunButtonIcon());
    topRunBtn_->setIconSize(gt::ui::dps(20, 20));
    topRunBtn_->setText(QCoreApplication::translate("CGCS", "运行"));
    topRunBtn_->setFixedSize(gt::ui::dps(48, 50));
    topRunBtn_->setToolTip(gt::ui::zhText(QStringLiteral("Run current task")));

    layout->addWidget(inputColumn, 0, Qt::AlignVCenter);
    layout->addWidget(topRunBtn_, 0, Qt::AlignVCenter);

    connect(topSolverAlgorithmCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            &MainWindow::handleTopSolverControlsChanged);
    connect(topSolverToleranceEdit_,
            &QLineEdit::textEdited,
            this,
            [this]() {
                if (!syncingTopSolverControls_) {
                    topSolverToleranceEdited_ = true;
                    if (topSolverAutoToleranceCheck_ != nullptr) {
                        topSolverAutoToleranceCheck_->setChecked(false);
                    }
                }
            });
    connect(topSolverToleranceEdit_,
            &QLineEdit::editingFinished,
            this,
            &MainWindow::handleTopSolverControlsChanged);
    connect(topSolverAutoToleranceCheck_,
            &QCheckBox::toggled,
            this,
            [this](bool checked) {
                if (syncingTopSolverControls_) {
                    return;
                }
                topSolverToleranceEdited_ = !checked;
                applyTopSolverControlsToCurrentTask();
            });
    connect(topSolverAdvancedBtn_, &QToolButton::clicked, this, &MainWindow::handleTopSolverAdvancedSettings);
    connect(topRunBtn_, &QToolButton::clicked, this, &MainWindow::handleTopRunTask);

    return frame;
}

void MainWindow::attachSolverControlPanelToCurrentToolbar() {
    if (solverControlPanel_ == nullptr) {
        return;
    }

    if (solverControlHostLayout_ != nullptr) {
        solverControlHostLayout_->removeWidget(solverControlPanel_);
        solverControlHostLayout_ = nullptr;
    }

    QHBoxLayout* targetLayout = nullptr;
    if (currentWorkspaceTab_ == DesignTab) {
        targetLayout = designToolbarLayout_;
    } else if (currentWorkspaceTab_ == AnalysisTab) {
        targetLayout = analysisToolbarLayout_;
    }

    if (targetLayout == nullptr) {
        solverControlPanel_->hide();
        return;
    }

    const int insertIndex = std::max(0, targetLayout->count() - 1);
    targetLayout->insertWidget(insertIndex, solverControlPanel_, 0, Qt::AlignVCenter);
    solverControlHostLayout_ = targetLayout;
    solverControlPanel_->show();
}

QWidget* MainWindow::buildModellingToolbarPage() {
    auto* page = new QWidget();
    page->setObjectName(QStringLiteral("toolbarPage"));
    auto* pageLayout = new QHBoxLayout(page);
    pageLayout->setContentsMargins(0, 0, 0, 0);
    pageLayout->setSpacing(0);

    auto* strip = createToolbarCard(page);
    auto* stripLayout = new QHBoxLayout(strip);
    modellingToolbarLayout_ = stripLayout;
    stripLayout->setContentsMargins(gt::ui::dp(2), 0, 0, 0);
    stripLayout->setSpacing(0);

    auto createSection = [&](QWidget* parent) {
        auto* section = new QWidget(parent);
        auto* layout = new QHBoxLayout(section);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->setSpacing(gt::ui::dp(1));
        return qMakePair(section, layout);
    };
    const auto addSectionSeparator = [&]() {
        stripLayout->addSpacing(gt::ui::dp(4));
        stripLayout->addWidget(createToolbarSeparator(strip), 0, Qt::AlignVCenter);
        stripLayout->addSpacing(gt::ui::dp(4));
    };
    auto addToolToSection = [&](QHBoxLayout* sectionLayout,
                                QWidget* sectionParent,
                                const QString& iconKey,
                                const QString& text,
                                const QSize& groupSize,
                                const QSize& buttonSize,
                                const QSize& iconSize,
                                void (MainWindow::*handler)(),
                                const QString& toolTip) {
        sectionLayout->addWidget(createModellingSingleTool(sectionParent,
                                                           iconKey,
                                                           text,
                                                           groupSize,
                                                           buttonSize,
                                                           iconSize,
                                                           handler,
                                                           this,
                                                           toolTip),
                                 0,
                                 Qt::AlignVCenter);
    };

    auto [createSectionWidget, createLayout] = createSection(strip);
    addToolToSection(createLayout,
                     createSectionWidget,
                     QStringLiteral("add"),
                     QStringLiteral("node"),
                     QSize(56, 50),
                     QSize(54, 34),
                     QSize(34, 24),
                     &MainWindow::handleAddNode,
                     QStringLiteral("Create node"));
    addToolToSection(createLayout,
                     createSectionWidget,
                     QStringLiteral("element"),
                     QStringLiteral("索/杆"),
                     QSize(52, 50),
                     QSize(50, 34),
                     QSize(30, 26),
                     &MainWindow::handleAddElement,
                     QStringLiteral("Create line element"));
    addToolToSection(createLayout,
                     createSectionWidget,
                     QStringLiteral("axial_spring"),
                     gt::ui::isEnglish() ? QStringLiteral("Spring") : QStringLiteral("弹簧"),
                     QSize(52, 50),
                     QSize(50, 34),
                     QSize(30, 26),
                     &MainWindow::handleAddAxialSpring,
                     gt::ui::isEnglish() ? QStringLiteral("Create a spring or damper")
                                         : QStringLiteral("创建轴向弹簧或阻尼器"));
    addToolToSection(createLayout,
                     createSectionWidget,
                     QStringLiteral("beam"),
                     QStringLiteral("梁"),
                     QSize(52, 50),
                     QSize(50, 34),
                     QSize(30, 26),
                     &MainWindow::handleAddBeamElement,
                     QStringLiteral("Create beam element"));
    addToolToSection(createLayout,
                     createSectionWidget,
                     QStringLiteral("membrane"),
                     QStringLiteral("膜"),
                     QSize(54, 50),
                     QSize(52, 34),
                     QSize(30, 26),
                     &MainWindow::handleAddMembrane,
                     QStringLiteral("Create membrane"));
    stripLayout->addWidget(wrapToolbarGroup(createSectionWidget, strip), 0, Qt::AlignVCenter);
    addSectionSeparator();

    auto [editSection, editLayout] = createSection(strip);
    addToolToSection(editLayout,
                     editSection,
                     QStringLiteral("divide_cable"),
                     QStringLiteral("divide"),
                     QSize(54, 50),
                     QSize(52, 34),
                     QSize(30, 26),
                     &MainWindow::handleDivideCable,
                     QStringLiteral("Divide selected cable element"));
    addToolToSection(editLayout,
                     editSection,
                     QStringLiteral("membrane_refine"),
                     QStringLiteral("膜加密"),
                     QSize(56, 50),
                     QSize(54, 34),
                     QSize(30, 26),
                     &MainWindow::handleRefineMembrane,
                     QStringLiteral("膜网格加密：所选膜所在的整块膜面按边中点一分四（未选则全部膜面）"));
    addToolToSection(editLayout,
                     editSection,
                     QStringLiteral("connect_cables"),
                     QStringLiteral("合索"),
                     QSize(56, 50),
                     QSize(54, 34),
                     QSize(30, 26),
                     &MainWindow::handleMergeContinuousCable,
                     QStringLiteral("Merge selected continuous cables"));
    addToolToSection(editLayout,
                     editSection,
                     QStringLiteral("connect_nodes"),
                     QStringLiteral("合点"),
                     QSize(56, 50),
                     QSize(54, 34),
                     QSize(30, 26),
                     &MainWindow::handleMergeRigidNodes,
                     QStringLiteral("Merge selected rigid nodes"));
    addToolToSection(editLayout,
                     editSection,
                     QStringLiteral("realjoint"),
                     QStringLiteral("真实节点"),
                     QSize(64, 50),
                     QSize(62, 34),
                     QSize(30, 26),
                     &MainWindow::handleCreateRealJoint,
                     QStringLiteral("将选中节点转换为带耳板的刚体节点"));
    addToolToSection(editLayout,
                     editSection,
                     QStringLiteral("subnode_edit"),
                     QStringLiteral("子节点"),
                     QSize(56, 50),
                     QSize(54, 34),
                     QSize(30, 26),
                     &MainWindow::handleEditRigidSubnodes,
                     QStringLiteral("编辑刚体子节点：新增、停用（删除）、启用"));
    stripLayout->addWidget(wrapToolbarGroup(editSection, strip), 0, Qt::AlignVCenter);
    addSectionSeparator();

    auto [conditionSection, conditionLayout] = createSection(strip);
    addToolToSection(conditionLayout,
                     conditionSection,
                     QStringLiteral("load"),
                     QStringLiteral("load"),
                     QSize(52, 50),
                     QSize(50, 36),
                     QSize(28, 25),
                     &MainWindow::handleAddLoad,
                     QStringLiteral("Create load"));
    addToolToSection(conditionLayout,
                     conditionSection,
                     QStringLiteral("constraint"),
                     QStringLiteral("constraint"),
                     QSize(68, 50),
                     QSize(66, 36),
                     QSize(34, 25),
                     &MainWindow::handleAddConstraint,
                     QStringLiteral("Create constraint"));
    addToolToSection(conditionLayout,
                     conditionSection,
                     QStringLiteral("contact"),
                     gt::ui::isEnglish() ? QStringLiteral("Point") : QStringLiteral("点接触"),
                     QSize(54, 50),
                     QSize(52, 36),
                     QSize(30, 26),
                     &MainWindow::handleAddContactElement,
                     QStringLiteral("在两个节点间创建球面接触单元"));
    QToolButton* contactFaces = nullptr;
    const bool english = gt::ui::isEnglish();
    const QString contactTitle = english ? QStringLiteral("Contacts") : QStringLiteral("接触面");
    conditionLayout->addWidget(createToolbarSingleTool(conditionSection, QStringLiteral("contact_faces"),
        contactTitle, QSize(60, 50), QSize(54, 36), QSize(30, 26),
        english ? QStringLiteral("Contact pairs, rigid collisions and pulleys") : QStringLiteral("点选接触面、设置刚体碰撞与滑轮"),
        &contactFaces), 0, Qt::AlignVCenter);
    contactFaces->setProperty("modelContactTool", true);
    contactFaces->setAccessibleName(contactTitle);
    connect(contactFaces, &QToolButton::clicked, this, [this, contactTitle] {
        closeViewportPickTools();
        auto draft = guiModel_;
        if (!gt::ui::editModelContacts(this, draft, analysisTaskState_, viewport_)) return;
        if (!confirmAndPrepareModellingMutation(contactTitle)) return;
        guiModel_ = std::move(draft);
        markProjectDirty();
        refreshModelTreeView();
        setStatusOverrideText(gt::ui::isEnglish() ? QStringLiteral("Model contacts updated") : QStringLiteral("已更新模型接触设置"));
    });
    addToolToSection(conditionLayout,
                     conditionSection,
                     QStringLiteral("ground"),
                     QStringLiteral("地面"),
                     QSize(54, 50),
                     QSize(52, 36),
                     QSize(30, 26),
                     &MainWindow::handleAddGroundContact,
                     QStringLiteral("创建或编辑地面接触"));
    stripLayout->addWidget(wrapToolbarGroup(conditionSection, strip), 0, Qt::AlignVCenter);
    addSectionSeparator();

    auto [checkSection, checkLayout] = createSection(strip);
    QWidget* checkTool = createModellingSingleTool(checkSection,
                                                    QStringLiteral("modelcheck"),
                                                    QStringLiteral("模型检查"),
                                                    QSize(76, 50),
                                                    QSize(70, 36),
                                                    QSize(28, 25),
                                                    &MainWindow::openModelHealthCheckTool,
                                                    this,
                                                    QStringLiteral("运行模型健康检查"));
    checkLayout->addWidget(checkTool, 0, Qt::AlignVCenter);
    stripLayout->addWidget(wrapToolbarGroup(checkSection, strip), 0, Qt::AlignVCenter);
    stripLayout->addStretch(1);

    pageLayout->addWidget(strip, 0, Qt::AlignLeft | Qt::AlignTop);
    pageLayout->addStretch(1);
    return page;
}

// 几何工作区工具条：与其他工作区同一张工具条卡片。建模命令按组排成两行小图标（一键直达），
// 输出到结构模型的命令用带文字的大图标，最后是撤销/重做/清空与工作平面一组。
QWidget* MainWindow::buildGeometryToolbarPage() {
    auto* page = new QWidget();
    page->setObjectName(QStringLiteral("toolbarPage"));
    auto* pageLayout = new QHBoxLayout(page);
    pageLayout->setContentsMargins(0, 0, 0, 0);
    pageLayout->setSpacing(0);

    auto* strip = createToolbarCard(page);
    auto* stripLayout = new QHBoxLayout(strip);
    stripLayout->setContentsMargins(gt::ui::dp(2), 0, 0, 0);
    stripLayout->setSpacing(0);
    const auto addSectionSeparator = [&]() {
        stripLayout->addSpacing(gt::ui::dp(4));
        stripLayout->addWidget(createToolbarSeparator(strip), 0, Qt::AlignVCenter);
        stripLayout->addSpacing(gt::ui::dp(4));
    };
    const auto makeSmallButton = [&](QWidget* parent, const QString& iconKey, const QString& toolTip, bool checkable) {
        auto* button = new QToolButton(parent);
        button->setObjectName(QStringLiteral("toolbarModeButton"));
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setIcon(loadSymbolIcon(iconKey));
        button->setIconSize(gt::ui::dps(20, 20));
        button->setFixedSize(gt::ui::dps(27, 24));
        button->setCheckable(checkable);
        button->setFocusPolicy(Qt::NoFocus);
        button->setToolTip(toolTip);
        return button;
    };
    const std::vector<gt::geometry::GeometryWorkbench::CommandInfo> commands = gt::geometry::GeometryWorkbench::ribbonCommands();
    const QStringList groups = gt::geometry::GeometryWorkbench::ribbonGroups();
    for (int groupIndex = 0; groupIndex < groups.size(); ++groupIndex) {
        std::vector<gt::geometry::GeometryWorkbench::CommandInfo> members;
        for (const auto& command : commands) {
            if (command.group == groups[groupIndex]) {
                members.push_back(command);
            }
        }
        if (members.empty()) {
            continue;
        }
        auto* section = new QWidget(strip);
        auto* grid = new QGridLayout(section);
        grid->setContentsMargins(0, 0, 0, 0);
        grid->setHorizontalSpacing(gt::ui::dp(1));
        grid->setVerticalSpacing(gt::ui::dp(2));
        const int columns = static_cast<int>((members.size() + 1) / 2);
        for (std::size_t index = 0; index < members.size(); ++index) {
            const auto& command = members[index];
            QToolButton* button = makeSmallButton(section, command.iconKey, QStringLiteral("%1 · %2").arg(gt::ui::displayText(command.group), command.toolTip), true);
            button->setAccessibleName(gt::ui::displayText(command.title));
            const QString key = command.key;
            connect(button, &QToolButton::clicked, this, [this, key, button]() {
                if (geometryWorkbench_ == nullptr) {
                    return;
                }
                // 按钮状态由 activeCommandChanged 决定（命令结束时弹起）。
                button->setChecked(false);
                geometryWorkbench_->activateCommand(key);
                geometryWorkbench_->focusCommandLine();
            });
            grid->addWidget(button, static_cast<int>(index) / columns, static_cast<int>(index) % columns);
            geometryCommandButtons_.insert(key, button);
        }
        stripLayout->addWidget(wrapToolbarGroup(section, strip), 0, Qt::AlignVCenter);
        addSectionSeparator();
    }

    // —— 刚体设置（实体即刚体：网格精度、新刚体密度与子节点规则）——
    auto* outputSection = new QWidget(strip);
    auto* outputLayout = new QHBoxLayout(outputSection);
    outputLayout->setContentsMargins(0, 0, 0, 0);
    outputLayout->setSpacing(gt::ui::dp(1));
    auto bodyTool = [&](const QString& icon, const QString& title, const QString& tip, const char* name) {
        QToolButton* button = nullptr;
        outputLayout->addWidget(createToolbarSingleTool(outputSection, icon, title,
            QSize(60, 50), QSize(58, 34), QSize(24, 24), tip, &button), 0, Qt::AlignVCenter);
        button->setAccessibleName(title);
        button->setProperty("geometryTool", QString::fromLatin1(name));
        return button;
    };
    const bool english = gt::ui::isEnglish();
    connect(bodyTool(QStringLiteral("turned_part"), english ? QStringLiteral("Turned") : QStringLiteral("轴与套筒"),
                     english ? QStringLiteral("Create a stepped shaft or sleeve") : QStringLiteral("用旋转截面创建台阶轴、盲孔套筒或通孔套筒"),
                     "turnedPart"), &QToolButton::clicked, this, &MainWindow::createTurnedPart);
    connect(bodyTool(QStringLiteral("turned_part"),english ? "Guide" : "滚轮导轨",
                     english ? "Create a roller guide project from two IGES parts" : "选择两张 IGES 图纸，装配滚轮、滑板、连续索及支座",
                     "rollerGuide"),&QToolButton::clicked,this,[this,english] {
        gt::io::ProjectWorkspace draft;
        if (!gt::ui::createRollerGuide(this,draft)) return;
        QString file;
        do {
            file=QFileDialog::getSaveFileName(this,english?"Create guide project":"新建滚轮导轨工程",
                                             "RollerGuide.cgcs","CGCS (*.cgcs)",nullptr,QFileDialog::DontConfirmOverwrite);
            if(file.isEmpty()) return;
            if(!file.endsWith(".cgcs",Qt::CaseInsensitive)) file+=".cgcs";
            if(!QFileInfo::exists(file)) break;
            QMessageBox::warning(this,"CGCS",english?"Choose a new file name.":"请另取新文件名，保留现有工程。");
        } while(true);
        QString why;
        if(!gt::io::ProjectFileService::saveProjectWorkspace(file,draft,&why)) {
            QMessageBox::warning(this,"CGCS",why);return;
        }
        if(prepareToOpenProject()) openModelFileInBackground(file,false);
    });
    connect(bodyTool(QStringLiteral("appearance"), english ? QStringLiteral("Material") : QStringLiteral("构件材质"),
                     english ? QStringLiteral("Edit color, surface, density and collision") : QStringLiteral("设置选中实体的颜色、表面材质、密度与碰撞外形"),
                     "material"), &QToolButton::clicked, this, &MainWindow::editAssetAppearance);
    QToolButton* settingsButton = nullptr;
    outputLayout->addWidget(createToolbarSingleTool(outputSection, QStringLiteral("viewsettings"), QStringLiteral("刚体设置"),
                                                    QSize(60, 50), QSize(58, 34), QSize(24, 24),
                                                    QStringLiteral("实体对应刚体的网格精度、密度与子节点规则"), &settingsButton),
                            0, Qt::AlignVCenter);
    connect(settingsButton, &QToolButton::clicked, this, [this]() {
        if (geometryWorkbench_ != nullptr) {
            geometryWorkbench_->openRigidBodySettings();
        }
    });
    stripLayout->addWidget(wrapToolbarGroup(outputSection, strip), 0, Qt::AlignVCenter);
    addSectionSeparator();

    // —— 撤销 / 重做 / 清空 ——
    auto* historySection = new QWidget(strip);
    auto* historyGrid = new QGridLayout(historySection);
    historyGrid->setContentsMargins(0, 0, 0, 0);
    historyGrid->setHorizontalSpacing(gt::ui::dp(1));
    historyGrid->setVerticalSpacing(gt::ui::dp(2));
    QToolButton* undoButton = makeSmallButton(historySection, QStringLiteral("solid.undo"), QStringLiteral("撤销（U / Ctrl+Z）"), false);
    QToolButton* redoButton = makeSmallButton(historySection, QStringLiteral("solid.redo"), QStringLiteral("重做（REDO / Ctrl+Y）"), false);
    QToolButton* clearButton = makeSmallButton(historySection, QStringLiteral("clear"), QStringLiteral("清空几何工作区（可撤销）"), false);
    historyGrid->addWidget(undoButton, 0, 0);
    historyGrid->addWidget(redoButton, 1, 0);
    historyGrid->addWidget(clearButton, 0, 1);
    connect(undoButton, &QToolButton::clicked, this, [this]() {
        if (geometryWorkbench_ != nullptr) {
            geometryWorkbench_->undo();
        }
    });
    connect(redoButton, &QToolButton::clicked, this, [this]() {
        if (geometryWorkbench_ != nullptr) {
            geometryWorkbench_->redo();
        }
    });
    connect(clearButton, &QToolButton::clicked, this, [this]() {
        if (geometryWorkbench_ != nullptr) {
            geometryWorkbench_->clearWorkspace();
        }
    });
    stripLayout->addWidget(wrapToolbarGroup(historySection, strip), 0, Qt::AlignVCenter);
    addSectionSeparator();

    // —— 视图方向、工作平面与捕捉 ——
    if (geometryWorkbench_ != nullptr) {
        stripLayout->addWidget(wrapToolbarGroup(geometryWorkbench_->workPlaneBar(), strip), 0, Qt::AlignVCenter);
    }
    stripLayout->addStretch(1);

    pageLayout->addWidget(strip, 0, Qt::AlignLeft | Qt::AlignTop);
    pageLayout->addStretch(1);
    return page;
}

QWidget* MainWindow::buildDesignToolbarPage() {
    auto* page = new QWidget();
    page->setObjectName(QStringLiteral("toolbarPage"));
    auto* pageLayout = new QHBoxLayout(page);
    pageLayout->setContentsMargins(0, 0, 0, 0);
    pageLayout->setSpacing(0);

    auto* strip = createToolbarCard(page);
    auto* stripLayout = new QHBoxLayout(strip);
    designToolbarLayout_ = stripLayout;
    stripLayout->setContentsMargins(gt::ui::dp(2), 0, 0, 0);
    stripLayout->setSpacing(0);

    designModeGroup_ = new QButtonGroup(this);
    designModeGroup_->setExclusive(true);

    auto* modeSection = new QWidget(strip);
    auto* modeLayout = new QHBoxLayout(modeSection);
    modeLayout->setContentsMargins(0, 0, 0, 0);
    modeLayout->setSpacing(gt::ui::dp(1));

    auto makeModeButton = [&](const QString& iconKey,
                              const QString& text,
                              const QString& toolTip,
                              int id,
                              const QSize& groupSize,
                              const QSize& buttonSize,
                              const QSize& iconSize) -> QToolButton* {
        QToolButton* button = nullptr;
        modeLayout->addWidget(createToolbarSingleTool(modeSection,
                                                      iconKey,
                                                      text,
                                                      groupSize,
                                                      buttonSize,
                                                      iconSize,
                                                      toolTip,
                                                      &button,
                                                      true),
                              0,
                              Qt::AlignVCenter);
        designModeGroup_->addButton(button, id);
        return button;
    };

    designTopologyBtn_ = makeModeButton(QStringLiteral("topologyfinding"), QStringLiteral("topo"), QStringLiteral("Switch to topology-based design"), TopologyMode, QSize(52, 50), QSize(50, 36), QSize(25, 25));
    designParameterModeBtn_ = makeModeButton(QStringLiteral("formfind"), QStringLiteral("param"), QStringLiteral("Switch to parameter-based design"), ParameterMode, QSize(56, 50), QSize(54, 36), QSize(25, 25));
    designShapeModeBtn_ = makeModeButton(QStringLiteral("forcefinding"), QStringLiteral("shape"), QStringLiteral("Switch to shape-based design"), ShapeMode, QSize(56, 50), QSize(54, 36), QSize(25, 25));
    connect(designModeGroup_, &QButtonGroup::idClicked, this, &MainWindow::handleDesignModeChanged);
    stripLayout->addWidget(wrapToolbarGroup(modeSection, strip), 0, Qt::AlignVCenter);
    stripLayout->addSpacing(gt::ui::dp(4));
    stripLayout->addWidget(createToolbarSeparator(strip), 0, Qt::AlignVCenter);
    stripLayout->addSpacing(gt::ui::dp(4));

    auto* actionSection = new QWidget(strip);
    auto* actionLayout = new QHBoxLayout(actionSection);
    actionLayout->setContentsMargins(0, 0, 0, 0);
    actionLayout->setSpacing(gt::ui::dp(1));

    const struct ActionSpec {
        QString icon;
        QString text;
        QString toolTip;
        void (MainWindow::*handler)();
        QSize groupSize;
        QSize buttonSize;
        QSize iconSize;
        bool separatorAfter;
    } actions[] = {
        {QStringLiteral("occupy"), QStringLiteral("apply"), QStringLiteral("Apply the designed model to the modelling workspace"), &MainWindow::handleApplyDesignedModel, QSize(54, 50), QSize(52, 36), QSize(25, 25), false}
    };
    for (const ActionSpec& action : actions) {
        QToolButton* button = nullptr;
        actionLayout->addWidget(createToolbarSingleTool(actionSection,
                                                        action.icon,
                                                        action.text,
                                                        action.groupSize,
                                                        action.buttonSize,
                                                        action.iconSize,
                                                        action.toolTip,
                                                        &button),
                                0,
                                Qt::AlignVCenter);
        connect(button, &QToolButton::clicked, this, action.handler);
        Q_UNUSED(action.separatorAfter);
    }
    stripLayout->addWidget(wrapToolbarGroup(actionSection, strip), 0, Qt::AlignVCenter);
    stripLayout->addStretch(1);

    pageLayout->addWidget(strip, 0, Qt::AlignLeft | Qt::AlignTop);
    pageLayout->addStretch(1);
    return page;
}

QWidget* MainWindow::buildAnalysisToolbarPage() {
    auto* page = new QWidget();
    page->setObjectName(QStringLiteral("toolbarPage"));
    auto* pageLayout = new QHBoxLayout(page);
    pageLayout->setContentsMargins(0, 0, 0, 0);
    pageLayout->setSpacing(0);

    auto* strip = createToolbarCard(page);
    auto* stripLayout = new QHBoxLayout(strip);
    analysisToolbarLayout_ = stripLayout;
    stripLayout->setContentsMargins(gt::ui::dp(2), 0, 0, 0);
    stripLayout->setSpacing(gt::ui::dp(1));

    auto* taskSection = new QWidget(strip);
    auto* taskSectionLayout = new QHBoxLayout(taskSection);
    taskSectionLayout->setContentsMargins(0, 0, 0, 0);
    taskSectionLayout->setSpacing(gt::ui::dp(1));

    const bool en = gt::ui::isEnglish();
    auto* drive = createToolbarButton(taskSection, "analysisDrive", "drivensimulation",
                                     en ? "Drive" : "驱动", QSize(25, 25), Qt::ToolButtonTextUnderIcon);
    drive->setFixedSize(gt::ui::dps(en ? 66 : 56, 50));
    drive->setAccessibleName(drive->text());
    drive->setToolTip(en ? "Edit cable, joint and pneumatic curves on a shared timeline"
                         : "在同一时间轴上设置绳驱、关节驱动与充气驱动");
    taskSectionLayout->addWidget(drive, 0, Qt::AlignVCenter);
    connect(drive, &QToolButton::clicked, this, [this, en] {
        if (currentWorkspaceTab_ != AnalysisTab ||
            !ensureAnalysisPrerequisite(en ? "Drive" : "驱动")) return;
        const auto* model = analysisBaselineModel();
        if (!model) return;
        const int id = gt::analysis::nextTaskId(analysisTaskState_);
        const auto name = (en ? QString("Drive %1") : QString("驱动 %1")).arg(id);
        auto task = gt::analysis::makeJointDriveTask(id, name, *model, analysisTaskState_);
        const auto settings = [this](gt::analysis::AnalysisTask& draft) {
            return editDynamicAnalysisTask(draft);
        };
        if (!gt::ui::editDynamicTask(this, *model, task, settings, true)) return;
        const bool engineering = task.typeKey == "drivensimulation";
        const bool solve = task.typeKey == "dynamic" && task.dynamicOptions.analysisType == "driven";
        analysisTaskState_.tasks.push_back(std::move(task));
        refreshTaskTreeView();
        if (auto* item = findAnalysisTaskTreeItem(taskTree_, id))
            taskTree_->setCurrentItem(item);
        else
            refreshSceneModelBindings();
        markProjectDirty();
        if (auto* saved = findAnalysisTask(id)) {
            if (engineering) startBackgroundDrivenSimulationTask(*saved);
            else if (solve) startBackgroundDynamicAnalysisTask(*saved);
        }
    });

    const struct LargeSpec {
        QString icon;
        QString key;
        QString label;
        QString toolTip;
        QSize groupSize;
        QSize buttonSize;
        QSize iconSize;
    } largeButtons[] = {
        {QStringLiteral("static"), QStringLiteral("static"), QStringLiteral("静力"), QStringLiteral("创建静力分析任务"), QSize(52, 50), QSize(50, 36), QSize(25, 25)},
        {QStringLiteral("modal"), QStringLiteral("modal"), QStringLiteral("模态"), QStringLiteral("创建模态分析任务"), QSize(52, 50), QSize(50, 36), QSize(25, 25)},
        {QStringLiteral("dynamic"), QStringLiteral("dynamic"), QStringLiteral("动力"), QStringLiteral("动力分析入口"), QSize(58, 50), QSize(56, 36), QSize(25, 25)}
    };
    for (const LargeSpec& spec : largeButtons) {
        QToolButton* button = nullptr;
        taskSectionLayout->addWidget(createToolbarSingleTool(taskSection,
                                                             spec.icon,
                                                             spec.label,
                                                             spec.groupSize,
                                                             spec.buttonSize,
                                                             spec.iconSize,
                                                             spec.toolTip,
                                                             &button),
                                     0,
                                     Qt::AlignVCenter);
        if (spec.key == QStringLiteral("static")) {
            connect(button, &QToolButton::clicked, this, &MainWindow::handleAddAnalysisTask);
        } else if (spec.key == QStringLiteral("modal")) {
            connect(button,
                    &QToolButton::clicked,
                    this,
                    [this]() {
                        if (currentWorkspaceTab_ != AnalysisTab) {
                            return;
                        }
                        if (!ensureAnalysisPrerequisite(QStringLiteral("模态分析"))) {
                            return;
                        }
                        const gt::model::GuiModel* baselineModel = analysisBaselineModel();
                        if (baselineModel == nullptr) {
                            QMessageBox::warning(this,
                                                 QCoreApplication::translate("CGCS", "模态分析"),
                                                 QCoreApplication::translate("CGCS", "没有可用于分析的设计模型。"));
                            return;
                        }
                        const int newTaskId = gt::analysis::nextTaskId(analysisTaskState_);
                        gt::analysis::AnalysisTask newTask =
                            gt::analysis::makeModalTask(newTaskId,
                                                        QCoreApplication::translate("CGCS", "模态分析 %1").arg(analysisTaskState_.tasks.size() + 1));
                        ModalAnalysisTaskDialog dialog(this);
                        std::vector<ModalAnalysisTaskDialog::LoadGroupOption> loadOptions;
                        for (const auto& group : staticLoadGroupOptions(*baselineModel)) {
                            loadOptions.push_back({group.id, group.name, group.autoGenerated});
                        }
                        dialog.setLoadGroupOptions(loadOptions);
                        dialog.setTask(newTask);
                        if (dialog.exec() != QDialog::Accepted) {
                            return;
                        }
                        analysisTaskState_.tasks.push_back(dialog.resultTask());
                        refreshTaskTreeView();
                        if (QTreeWidgetItem* taskItem = findAnalysisTaskTreeItem(taskTree_, newTaskId)) {
                            taskTree_->setCurrentItem(taskItem);
                        }
                        markProjectDirty();
                    });
        } else if (spec.key == QStringLiteral("dynamic")) {
            connect(button,
                    &QToolButton::clicked,
                    this,
                    [this]() {
                        if (currentWorkspaceTab_ != AnalysisTab) {
                            return;
                        }
                        if (!ensureAnalysisPrerequisite(QStringLiteral("动力时程分析"))) {
                            return;
                        }
                        if (analysisBaselineModel() == nullptr) {
                            QMessageBox::warning(this,
                                                 QCoreApplication::translate("CGCS", "动力时程分析"),
                                                 QCoreApplication::translate("CGCS", "没有可用于分析的设计模型。"));
                            return;
                        }
                        const int newTaskId = gt::analysis::nextTaskId(analysisTaskState_);
                        gt::analysis::AnalysisTask newTask = gt::analysis::makeDynamicTask(
                            newTaskId,
                            QCoreApplication::translate("CGCS", "动力时程 %1").arg(analysisTaskState_.tasks.size() + 1));
                        newTask.options.considerSelfWeight = true;
                        if (!editDynamicAnalysisTask(newTask, true)) {
                            return;
                        }
                        analysisTaskState_.tasks.push_back(newTask);
                        refreshTaskTreeView();
                        if (QTreeWidgetItem* taskItem = findAnalysisTaskTreeItem(taskTree_, newTaskId)) {
                            taskTree_->setCurrentItem(taskItem);
                        }
                        markProjectDirty();
                    });
        }
    }
    stripLayout->addWidget(wrapToolbarGroup(taskSection, strip), 0, Qt::AlignVCenter);
    stripLayout->addStretch(1);

    pageLayout->addWidget(strip, 0, Qt::AlignLeft | Qt::AlignTop);
    pageLayout->addStretch(1);
    return page;
}

QPushButton* MainWindow::createTabButton(const QString& text, bool checked) {
    auto* button = new QPushButton(gt::ui::zhText(text));
    button->setObjectName(QStringLiteral("workspaceTabButton"));
    button->setCheckable(true);
    button->setChecked(checked);
    button->setToolTip(gt::ui::zhText(workspaceTabDescription(text)));
    return button;
}

QWidget* MainWindow::buildLeftInfoPanel() {
      auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("leftInfoPanel"));

    auto* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(7));
    layout->setSpacing(gt::ui::dp(6));

    auto* headerCard = new QFrame(frame);
    headerCard->setObjectName(QStringLiteral("navigatorHeader"));
    auto* headerLayout = new QVBoxLayout(headerCard);
    headerLayout->setContentsMargins(0, 0, 0, 0);
    headerLayout->setSpacing(0);

    leftPanelTitleLabel_ = new QLabel(QCoreApplication::translate("CGCS", "项目浏览器"));
    leftPanelTitleLabel_->setObjectName(QStringLiteral("navigatorHeaderTitle"));
    headerLayout->addWidget(leftPanelTitleLabel_, 0);

    layout->addWidget(headerCard, 0);

    projectSearchEdit_ = new QLineEdit(frame);
    projectSearchEdit_->setObjectName(QStringLiteral("projectSearchEdit"));
    projectSearchEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "搜索模型、任务或结果"));
    projectSearchEdit_->setClearButtonEnabled(true);
    layout->addWidget(projectSearchEdit_, 0);

    designTreeToggleBar_ = new QWidget();
    designTreeToggleBar_->setFixedHeight(gt::ui::dp(24));
    auto* designTreeToggleLayout = new QHBoxLayout(designTreeToggleBar_);
    designTreeToggleLayout->setContentsMargins(0, 0, 0, 0);
    designTreeToggleLayout->setSpacing(gt::ui::dp(4));

    designTreeModeGroup_ = new QButtonGroup(this);
    designTreeModeGroup_->setExclusive(true);

    designTaskTreeToggleBtn_ = new QToolButton(designTreeToggleBar_);
    designTaskTreeToggleBtn_->setObjectName(QStringLiteral("treeToggleButton"));
    designTaskTreeToggleBtn_->setText(gt::ui::zhText(QStringLiteral("Tasks")));
    designTaskTreeToggleBtn_->setCheckable(true);
    designTaskTreeToggleBtn_->setChecked(true);
    designTaskTreeToggleBtn_->setFixedHeight(gt::ui::dp(22));
    designTaskTreeToggleBtn_->setMinimumWidth(gt::ui::dp(74));
    designTaskTreeToggleBtn_->setToolTip(gt::ui::zhText(QStringLiteral("Show the design task tree")));

    designModelTreeToggleBtn_ = new QToolButton(designTreeToggleBar_);
    designModelTreeToggleBtn_->setObjectName(QStringLiteral("treeToggleButton"));
    designModelTreeToggleBtn_->setText(gt::ui::zhText(QStringLiteral("Design Model")));
    designModelTreeToggleBtn_->setCheckable(true);
    designModelTreeToggleBtn_->setFixedHeight(gt::ui::dp(22));
    designModelTreeToggleBtn_->setMinimumWidth(gt::ui::dp(100));
    designModelTreeToggleBtn_->setToolTip(gt::ui::zhText(QStringLiteral("Show the designed model tree")));

    designTreeToggleLayout->addWidget(designTaskTreeToggleBtn_, 0);
    designTreeToggleLayout->addWidget(designModelTreeToggleBtn_, 0);
    designTreeToggleLayout->addStretch(1);

    designTreeModeGroup_->addButton(designTaskTreeToggleBtn_, DesignTaskMode);
    designTreeModeGroup_->addButton(designModelTreeToggleBtn_, DesignedModelMode);

    connect(designTreeModeGroup_, &QButtonGroup::idClicked, this, &MainWindow::handleDesignTreeModeChanged);
    layout->addWidget(designTreeToggleBar_, 0);

    auto* divider = new QFrame();
    divider->setObjectName(QStringLiteral("panelDivider"));
    divider->setFrameShape(QFrame::NoFrame);
    layout->addWidget(divider, 0);

    auto* treeStackCard = new QWidget(frame);
    treeStackCard->setObjectName(QStringLiteral("treeStackCard"));
    auto* treeStackLayout = new QVBoxLayout(treeStackCard);
    treeStackLayout->setContentsMargins(0, gt::ui::dp(1), 0, 0);
    treeStackLayout->setSpacing(gt::ui::dp(2));

    modelTree_ = new QTreeView();
    modelTree_->setHeaderHidden(true);
    modelTree_->setRootIsDecorated(true);
    modelTree_->setAlternatingRowColors(false);
    modelTree_->setUniformRowHeights(true);
    modelTree_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    modelTree_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    modelTree_->setSelectionBehavior(QAbstractItemView::SelectRows);
    modelTree_->setItemsExpandable(true);
    modelTree_->setExpandsOnDoubleClick(true);
    modelTree_->setIndentation(gt::ui::dp(9));
    modelTreeModel_ = new ModelTreeModel(this);
    modelTree_->setModel(modelTreeModel_);
    modelTree_->header()->setStretchLastSection(true);
    modelTree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    connect(modelTree_->selectionModel(),
            &QItemSelectionModel::currentChanged,
            this,
            qOverload<const QModelIndex&, const QModelIndex&>(&MainWindow::handleModelTreeSelectionChanged));
    connect(modelTree_->selectionModel(), &QItemSelectionModel::selectionChanged,
            this, qOverload<const QItemSelection&, const QItemSelection&>(&MainWindow::handleModelTreeSelectionChanged));
    connect(modelTree_, &QTreeView::expanded, this, [this](const QModelIndex& index) {
        if (modelTreeModel_ != nullptr) {
            modelTreeModel_->ensureChildrenLoaded(index);
        }
    });
    // 分组可以重命名：右键菜单或 F2。
    modelTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(modelTree_, &QWidget::customContextMenuRequested, this, [this](const QPoint& position) {
        const QModelIndex index = modelTree_->indexAt(position);
        if (!index.isValid() || modelTreeModel_ == nullptr) {
            return;
        }
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind == ModelTreeModel::ItemKind::GeneralizedNode || itemRef.kind == ModelTreeModel::ItemKind::Subnode) {
            const int ownerId = itemRef.kind == ModelTreeModel::ItemKind::GeneralizedNode
                                    ? itemRef.id
                                    : guiModel_.ownerNodeIdForSubnode(itemRef.id);
            const gt::model::GeneralizedNode* owner = ownerId > 0 ? guiModel_.findGeneralizedNode(ownerId) : nullptr;
            const bool canEditSubnodes = ownerId > 0 && guiModel_.canEditSubnodesOf(ownerId);
            const bool canEditGeometry = owner && !owner->meshVertices.empty() && !owner->meshFaces.empty();
            if (!canEditSubnodes && !canEditGeometry) {
                return;
            }
            QMenu menu(modelTree_);
            QAction* editSubnodesAction = canEditSubnodes ? menu.addAction(QCoreApplication::translate("CGCS", "编辑子节点…")) : nullptr;
            QAction* editGeometryAction = canEditGeometry ? menu.addAction(QCoreApplication::translate("CGCS", "在几何工作区中编辑")) : nullptr;
            QAction* chosen = menu.exec(modelTree_->viewport()->mapToGlobal(position));
            if (chosen != nullptr && chosen == editSubnodesAction && subnodeEditManager_ != nullptr) {
                if (nodePlacementManager_ != nullptr) {
                    nodePlacementManager_->close();
                }
                subnodeEditManager_->open(ownerId);
            } else if (chosen != nullptr && chosen == editGeometryAction) {
                editBodyInGeometry(ownerId);
            }
            return;
        }
        if (itemRef.kind != ModelTreeModel::ItemKind::NodeGroup && itemRef.kind != ModelTreeModel::ItemKind::ElementGroup) {
            return;
        }
        QMenu menu(modelTree_);
        QAction* renameAction = menu.addAction(QCoreApplication::translate("CGCS", "重命名分组…"));
        renameAction->setShortcut(QKeySequence(Qt::Key_F2));
        if (menu.exec(modelTree_->viewport()->mapToGlobal(position)) == renameAction) {
            renameModelTreeGroup(itemRef);
        }
    });
    auto* renameGroupShortcut = new QShortcut(QKeySequence(Qt::Key_F2), modelTree_);
    renameGroupShortcut->setContext(Qt::WidgetShortcut);
    connect(renameGroupShortcut, &QShortcut::activated, this, [this]() {
        if (modelTreeModel_ != nullptr) {
            renameModelTreeGroup(modelTreeModel_->itemRefForIndex(modelTree_->currentIndex()));
        }
    });
    populateModelTree();
    modelTree_->collapseAll();
  
    taskTree_ = new QTreeWidget();
    taskTree_->setColumnCount(1);
    taskTree_->setHeaderLabels({QStringLiteral("Task")});
    taskTree_->setHeaderHidden(true);
    taskTree_->header()->setStretchLastSection(true);
    taskTree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    taskTree_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    taskTree_->setRootIsDecorated(true);
    taskTree_->setItemsExpandable(true);
    taskTree_->setExpandsOnDoubleClick(true);
    taskTree_->setIndentation(gt::ui::dp(9));
    populateTaskTree();
    connect(taskTree_, &QTreeWidget::itemSelectionChanged, this, &MainWindow::handleTaskTreeSelectionChanged);
    connect(taskTree_, &QTreeWidget::itemSelectionChanged, this, &MainWindow::refreshContextInspector);
    // Explicit activation also works on re-click. Restoring the tree when a
    // project reopens must never launch a modal chart by itself.
    const auto showForceCurve = [this](int taskId) {
        const auto* task = findAnalysisTask(taskId);
        if (currentWorkspaceTab_ != AnalysisTab || !task || !task->hasResult) return;
        const auto* baseline = analysisBaselineModel();
        auto curve = gt::ui::showForceDisplacementDialog(this, *task, baseline ? *baseline : guiModel_);
        gt::ui::pinPlaybackCurve(viewportAnimationPanel_, taskTree_, taskId, std::move(curve));
    };
    const auto activateCurveItem = [showForceCurve](QTreeWidgetItem* item) {
        if (item && item->data(0, kTaskPreviewKindRole).toString() == QStringLiteral("force_displacement"))
            showForceCurve(item->data(0, kTaskIdRole).toInt());
    };
    connect(taskTree_, &QTreeWidget::itemClicked, this, activateCurveItem);
    connect(taskTree_, &QTreeWidget::itemActivated, this, activateCurveItem);
    taskTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(taskTree_, &QWidget::customContextMenuRequested, this, [this, showForceCurve](const QPoint& position) {
        if (currentWorkspaceTab_ != AnalysisTab) return;
        const auto* item = taskTree_->itemAt(position);
        if (!item) return;
        const QString kind = item->data(0, kTaskItemKindRole).toString();
        if (kind != QStringLiteral("analysis_task") && kind != QStringLiteral("analysis_result_group")) return;
        const int taskId = item->data(0, kTaskIdRole).toInt();
        const auto* task = findAnalysisTask(taskId);
        if (!task || !task->hasResult || (task->typeKey != QStringLiteral("drivensimulation")
            && task->typeKey != QStringLiteral("static") && task->typeKey != QStringLiteral("dynamic"))) return;
        QMenu menu(taskTree_);
        auto* curve = menu.addAction(gt::ui::isEnglish() ? QStringLiteral("Force–displacement curve")
                                                        : QStringLiteral("荷载–位移曲线"));
        curve->setObjectName(QStringLiteral("taskForceDisplacement"));
        if (menu.exec(taskTree_->viewport()->mapToGlobal(position)) == curve) showForceCurve(taskId);
    });

    connect(projectSearchEdit_, &QLineEdit::textChanged, this, [this](const QString& text) {
        const QString query = text.trimmed();
        if (modelTree_ != nullptr && modelTree_->model() != nullptr) {
            std::function<bool(const QModelIndex&)> filterRows = [&](const QModelIndex& parent) {
                bool anyVisible = false;
                const int rowCount = modelTree_->model()->rowCount(parent);
                for (int row = 0; row < rowCount; ++row) {
                    const QModelIndex index = modelTree_->model()->index(row, 0, parent);
                    const bool childVisible = filterRows(index);
                    const bool selfVisible = query.isEmpty()
                                             || index.data(Qt::DisplayRole).toString().contains(query, Qt::CaseInsensitive);
                    const bool visible = selfVisible || childVisible;
                    modelTree_->setRowHidden(row, parent, !visible);
                    anyVisible = anyVisible || visible;
                }
                return anyVisible;
            };
            filterRows(QModelIndex());
        }
        if (taskTree_ != nullptr) {
            std::function<bool(QTreeWidgetItem*)> filterItem = [&](QTreeWidgetItem* item) {
                bool childVisible = false;
                for (int childIndex = 0; childIndex < item->childCount(); ++childIndex) {
                    childVisible = filterItem(item->child(childIndex)) || childVisible;
                }
                const bool selfVisible = query.isEmpty()
                                         || item->text(0).contains(query, Qt::CaseInsensitive);
                const bool visible = selfVisible || childVisible;
                item->setHidden(!visible);
                return visible;
            };
            for (int topIndex = 0; topIndex < taskTree_->topLevelItemCount(); ++topIndex) {
                filterItem(taskTree_->topLevelItem(topIndex));
            }
        }
    });
  
    treeStackLayout->addWidget(modelTree_, 1);
    treeStackLayout->addWidget(taskTree_, 1);
    layout->addWidget(treeStackCard, 1);
      return frame;
}

QWidget* MainWindow::buildGeometryCommandPanel() {
    auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("leftInfoPanel"));
    auto* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(7));
    layout->setSpacing(gt::ui::dp(6));
    auto* header = new QHBoxLayout();
    header->setContentsMargins(0, 0, 0, 0);
    header->setSpacing(gt::ui::dp(4));
    auto* title = new QLabel(QCoreApplication::translate("CGCS", "命令"), frame);
    title->setObjectName(QStringLiteral("navigatorHeaderTitle"));
    header->addWidget(title, 1);
    auto* clearButton = new QToolButton(frame);
    clearButton->setObjectName(QStringLiteral("geometryClearLogButton"));
    clearButton->setIcon(loadSymbolIcon(QStringLiteral("clear")));
    clearButton->setIconSize(gt::ui::dps(16, 16));
    clearButton->setFixedSize(gt::ui::dps(24, 22));
    clearButton->setAutoRaise(true);
    clearButton->setFocusPolicy(Qt::NoFocus);
    clearButton->setToolTip(QCoreApplication::translate("CGCS", "清空对话记录"));
    connect(clearButton, &QToolButton::clicked, this, [this]() {
        if (geometryWorkbench_ != nullptr) {
            geometryWorkbench_->clearCommandLog();
            geometryWorkbench_->focusCommandLine();
        }
    });
    header->addWidget(clearButton, 0, Qt::AlignVCenter);
    layout->addLayout(header, 0);
    if (geometryWorkbench_ != nullptr) {
        layout->addWidget(geometryWorkbench_->commandBar(), 1);
    }
    return frame;
}

QWidget* MainWindow::buildContextInspectorPanel() {
    auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("contextInspectorPanel"));

    auto* layout = new QVBoxLayout(frame);
    layout->setContentsMargins(gt::ui::dp(9), gt::ui::dp(10), gt::ui::dp(9), gt::ui::dp(9));
    layout->setSpacing(gt::ui::dp(6));

    auto* title = new QLabel(QCoreApplication::translate("CGCS", "属性"), frame);
    title->setObjectName(QStringLiteral("inspectorTitle"));
    layout->addWidget(title, 0);

    inspectorContextLabel_ = new QLabel(frame);
    inspectorContextLabel_->setObjectName(QStringLiteral("propertyContext"));
    inspectorContextLabel_->setWordWrap(true);
    layout->addWidget(inspectorContextLabel_, 0);

    inspectorPropertyCard_ = new QFrame(frame);
    inspectorPropertyCard_->setObjectName(QStringLiteral("propertyCard"));
    auto* propertyLayout = new QGridLayout(inspectorPropertyCard_);
    propertyLayout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(7), gt::ui::dp(8), gt::ui::dp(7));
    propertyLayout->setHorizontalSpacing(gt::ui::dp(7));
    propertyLayout->setVerticalSpacing(gt::ui::dp(3));
    propertyLayout->setColumnStretch(0, 0);
    propertyLayout->setColumnStretch(1, 1);

    inspectorPropertyNameLabels_.clear();
    inspectorPropertyValueLabels_.clear();
    for (int row = 0; row < 7; ++row) {
        auto* nameLabel = new QLabel(inspectorPropertyCard_);
        nameLabel->setObjectName(QStringLiteral("propertyName"));
        nameLabel->setAlignment(Qt::AlignLeft | Qt::AlignTop);
        nameLabel->setFixedWidth(gt::ui::dp(62));
        propertyLayout->addWidget(nameLabel, row, 0, Qt::AlignTop);
        inspectorPropertyNameLabels_.push_back(nameLabel);

        auto* valueLabel = new QLabel(inspectorPropertyCard_);
        valueLabel->setObjectName(QStringLiteral("propertyValue"));
        valueLabel->setAlignment(Qt::AlignLeft | Qt::AlignTop);
        valueLabel->setWordWrap(true);
        valueLabel->setTextInteractionFlags(Qt::TextSelectableByMouse);
        propertyLayout->addWidget(valueLabel, row, 1);
        inspectorPropertyValueLabels_.push_back(valueLabel);
    }
    inspectorBodyAppearance_ = new BodyAppearanceEditor(inspectorPropertyCard_);
    inspectorBodyAppearance_->setObjectName("inspectorBodyAppearance");
    inspectorBodyAppearance_->hide();
    propertyLayout->addWidget(inspectorBodyAppearance_, inspectorPropertyNameLabels_.size(), 0, 1, 2);
    connect(inspectorBodyAppearance_, &BodyAppearanceEditor::editedByUser, this, [this] {
        applyBodyAppearance(*inspectorBodyAppearance_);
    });
    layout->addWidget(inspectorPropertyCard_, 0);

    inspectorEmptyLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择对象"), frame);
    inspectorEmptyLabel_->setObjectName(QStringLiteral("propertyEmpty"));
    inspectorEmptyLabel_->setAlignment(Qt::AlignCenter);
    inspectorEmptyLabel_->setWordWrap(true);
    inspectorEmptyLabel_->setMinimumHeight(gt::ui::dp(64));
    layout->addWidget(inspectorEmptyLabel_, 0);

    layout->addStretch(1);

    inspectorEditButton_ = new QPushButton(QCoreApplication::translate("CGCS", "编辑属性…"), frame);
    inspectorEditButton_->setObjectName(QStringLiteral("propertyEditButton"));
    inspectorEditButton_->setIcon(loadSymbolIcon(QStringLiteral("edit")));
    inspectorEditButton_->setIconSize(gt::ui::dps(15, 15));
    inspectorEditButton_->setToolTip(QCoreApplication::translate("CGCS", "打开当前对象或任务的编辑器"));
    connect(inspectorEditButton_, &QPushButton::clicked, this, [this]() {
        triggerUtilityAction(QStringLiteral("edit"));
    });
    layout->addWidget(inspectorEditButton_, 0);
    return frame;
}

void MainWindow::refreshContextInspector() {
    QVector<int> bodyIds;
    QString context;
    QList<QPair<QString, QString>> properties;
    bool editable = false;

    const auto numberText = [](double value, const QString& unit = QString()) {
        const QString formatted = QString::number(value, 'g', 6);
        return unit.isEmpty() ? formatted : QStringLiteral("%1 %2").arg(formatted, unit);
    };
    const auto yesNo = [](bool value) {
        return value ? QStringLiteral("是") : QStringLiteral("否");
    };
    const auto namedObject = [](const QString& name, const QString& fallback) {
        return name.trimmed().isEmpty() ? fallback : name.trimmed();
    };
    const auto dofText = [](const std::array<bool, 3>& dofs) {
        QStringList result;
        if (dofs[0]) result.push_back(QStringLiteral("X"));
        if (dofs[1]) result.push_back(QStringLiteral("Y"));
        if (dofs[2]) result.push_back(QStringLiteral("Z"));
        return result.isEmpty() ? QStringLiteral("无") : result.join(QStringLiteral(" / "));
    };

    if (currentWorkspaceTab_ == ModellingTab) {
        const QVector<int> beamIds = selectedBeamElementIds();
        const QVector<int> elementIds = selectedElementIds();
        const QVector<int> constraintIds = selectedConstraintIds();
        if (!constraintIds.isEmpty()) {
            const gt::model::Constraint* constraint = guiModel_.findConstraint(constraintIds.constFirst());
            const bool allSupport = std::all_of(
                constraintIds.cbegin(), constraintIds.cend(), [this](int id) {
                    const gt::model::Constraint* current = guiModel_.findConstraint(id);
                    return current != nullptr
                           && current->type.compare(QStringLiteral("Support"), Qt::CaseInsensitive) == 0;
                });
            editable = constraint != nullptr && (constraintIds.size() == 1 || allSupport);
            if (editable) {
                context = constraintIds.size() > 1
                              ? QCoreApplication::translate("CGCS", "批量编辑 · %1 个支座约束").arg(constraintIds.size())
                              : QCoreApplication::translate("CGCS", "约束 · %1")
                                    .arg(namedObject(constraint->name,
                                                     QStringLiteral("#%1").arg(constraint->id)));
                properties.push_back({QStringLiteral("约束类型"), constraint->type});
                if (constraintIds.size() == 1) {
                    properties.push_back({QStringLiteral("目标数量"),
                                          QString::number(constraint->subnodeIds.size())});
                } else {
                    properties.push_back({QStringLiteral("位置 X"),
                                          numberText(constraint->precisePrescribedTranslation.x(),
                                                     QStringLiteral("m"))});
                    properties.push_back({QStringLiteral("位置 Y"),
                                          numberText(constraint->precisePrescribedTranslation.y(),
                                                     QStringLiteral("m"))});
                    properties.push_back({QStringLiteral("位置 Z"),
                                          numberText(constraint->precisePrescribedTranslation.z(),
                                                     QStringLiteral("m"))});
                }
                properties.push_back({QStringLiteral("固定平移"), dofText(constraint->fixedTranslations)});
                properties.push_back({QStringLiteral("固定转动"), dofText(constraint->fixedRotations)});
            }
        } else if (!beamIds.isEmpty()) {
            const gt::model::BeamElement* beam = guiModel_.findBeamElement(beamIds.constFirst());
            if (beam != nullptr) {
                context = beamIds.size() > 1
                              ? QCoreApplication::translate("CGCS", "批量编辑 · %1 个梁单元").arg(beamIds.size())
                              : QCoreApplication::translate("CGCS", "梁单元 · %1")
                                    .arg(namedObject(beam->name, QStringLiteral("#%1").arg(beam->id)));
                properties = {
                    {QStringLiteral("截面"), beam->sectionName.trimmed().isEmpty() ? QStringLiteral("未指定") : beam->sectionName},
                    {QStringLiteral("弹性模量"), numberText(beam->elasticModulus / 1.0e9, QStringLiteral("GPa"))},
                    {QStringLiteral("截面面积"), numberText(beam->area * 1.0e6, QStringLiteral("mm²"))},
                    {QStringLiteral("惯性矩 Iy"), numberText(beam->inertiaY * 1.0e12, QStringLiteral("mm⁴"))},
                    {QStringLiteral("惯性矩 Iz"), numberText(beam->inertiaZ * 1.0e12, QStringLiteral("mm⁴"))},
                    {QStringLiteral("密度"), numberText(beam->density, QStringLiteral("kg/m³"))}
                };
                editable = true;
            }
        } else if (!elementIds.isEmpty()) {
            const gt::model::Element* element = guiModel_.findElement(elementIds.constFirst());
            if (element != nullptr && gt::model::isAxialSpring(*element)) {
                context = QStringLiteral("%1 · %2")
                              .arg(gt::ui::springModeLabel(element->sectionParameters["mode"].toString()),
                                   namedObject(element->name, QStringLiteral("#%1").arg(element->id)));
                properties = gt::ui::springProperties(*element, guiModel_.sequenceLengthPrecise(element->subnodeIds));
                editable = elementIds.size() == 1;
            } else if (element != nullptr && gt::model::isContactElement(*element)) {
                bool allContact = true;
                for (int elementId : elementIds) {
                    const gt::model::Element* current = guiModel_.findElement(elementId);
                    allContact = allContact && current != nullptr
                                 && gt::model::isContactElement(*current);
                }
                context = elementIds.size() > 1
                              ? QCoreApplication::translate("CGCS", "批量编辑 · %1 个接触单元").arg(elementIds.size())
                              : QCoreApplication::translate("CGCS", "接触单元 · %1")
                                    .arg(namedObject(element->name,
                                                     QStringLiteral("#%1").arg(element->id)));
                const double currentDistance =
                    guiModel_.sequenceLengthPrecise(element->subnodeIds);
                properties = {
                    {QStringLiteral("类型"), gt::model::isAdhesiveContactElement(*element)
                                                 ? QStringLiteral("吸附（靠近吸紧）")
                                                 : QStringLiteral("排斥（靠近顶开）")},
                    {QStringLiteral("接触距离"), numberText(element->contactDistance, QStringLiteral("m"))},
                    {QStringLiteral("刚度 k"), numberText(element->stiffness, QStringLiteral("N/m"))},
                    {QStringLiteral("法向阻尼比 ζ"), numberText(element->contactDampingRatio)},
                    {QStringLiteral("激活距离"), numberText(element->contactActivationDistance, QStringLiteral("m"))},
                    {QStringLiteral("光滑宽度"), numberText(element->contactSmoothWidth, QStringLiteral("m"))},
                    {QStringLiteral("当前间距"), numberText(currentDistance, QStringLiteral("m"))}
                };
                editable = allContact;
            } else if (element != nullptr) {
                const bool membrane = gt::model::isMembraneElement(*element);
                bool mixedFamilies = false;
                for (int elementId : elementIds) {
                    const gt::model::Element* current = guiModel_.findElement(elementId);
                    mixedFamilies = mixedFamilies
                                    || current == nullptr
                                    || gt::model::isAxialSpring(*current)
                                    || gt::model::isContactElement(*current)
                                    || gt::model::isMembraneElement(*current) != membrane;
                }
                context = elementIds.size() > 1
                              ? QCoreApplication::translate("CGCS", "批量编辑 · %1 个%2")
                                    .arg(elementIds.size())
                                    .arg(membrane ? QStringLiteral("膜单元") : QStringLiteral("线单元"))
                              : QStringLiteral("%1 · %2")
                                    .arg(membrane ? QStringLiteral("膜单元") : QStringLiteral("索 / 杆单元"),
                                         namedObject(element->name, QStringLiteral("#%1").arg(element->id)));
                if (membrane) {
                    const bool orthotropic = gt::model::isOrthotropicMembraneElement(*element);
                    properties.push_back({QStringLiteral("分析类型"),
                                          element->analysisType == 0
                                              ? QStringLiteral("指定膜力")
                                              : QStringLiteral("参考形状 + Eh")});
                    properties.push_back({QStringLiteral("材料模型"),
                                          orthotropic ? QStringLiteral("正交各向异性")
                                                      : QStringLiteral("各向同性")});
                    if (orthotropic) {
                        properties.push_back({QStringLiteral("E1 / E2"),
                                              QStringLiteral("%1 / %2 GPa")
                                                  .arg(numberText(element->membraneE1 / 1.0e9),
                                                       numberText(element->membraneE2 / 1.0e9))});
                        properties.push_back({QStringLiteral("G12 / ν12"),
                                              QStringLiteral("%1 GPa / %2")
                                                  .arg(numberText(element->membraneG12 / 1.0e9),
                                                       numberText(element->membraneNu12))});
                        properties.push_back({QStringLiteral("厚度"),
                                              numberText(element->thickness * 1.0e3,
                                                         QStringLiteral("mm"))});
                        properties.push_back({QStringLiteral("材料方向"),
                                              numberText(element->membraneMaterialAngle * 180.0 / M_PI,
                                                         QStringLiteral("°"))});
                    } else {
                        properties.push_back({QStringLiteral("弹性模量"),
                                              numberText(element->elasticModulus / 1.0e9,
                                                         QStringLiteral("GPa"))});
                        properties.push_back({QStringLiteral("厚度"),
                                              numberText(element->thickness * 1.0e3,
                                                         QStringLiteral("mm"))});
                        properties.push_back({QStringLiteral("泊松比"),
                                              numberText(element->poissonRatio)});
                        properties.push_back({element->analysisType == 0
                                                  ? QStringLiteral("指定膜力")
                                                  : QStringLiteral("密度"),
                                              element->analysisType == 0
                                                  ? numberText(element->forceValue / 1.0e3,
                                                               QStringLiteral("kN/m"))
                                                  : numberText(element->density,
                                                               QStringLiteral("kg/m³"))});
                    }
                } else {
                    const bool prescribedForce = element->analysisType == 0;
                    const double currentLength = guiModel_.lineElementLengthPrecise(*element);
                    const double initialStrain =
                        gt::model::initialStrainFromRestLength(currentLength, element->restLength);
                    properties = {
                        {QStringLiteral("分析类型"), prescribedForce ? QStringLiteral("指定内力")
                                                                    : QStringLiteral("初应变")},
                        {QStringLiteral("构件角色"), element->role.trimmed().isEmpty() ? QStringLiteral("未指定") : element->role},
                        {prescribedForce ? QStringLiteral("初始力") : QStringLiteral("初应变"),
                         prescribedForce ? numberText(element->forceValue / 1.0e3, QStringLiteral("kN"))
                                         : numberText(initialStrain)},
                        {QStringLiteral("弹性模量"), numberText(element->elasticModulus / 1.0e9, QStringLiteral("GPa"))},
                        {QStringLiteral("截面面积"), numberText(element->area * 1.0e6, QStringLiteral("mm²"))},
                        {QStringLiteral("密度"), numberText(element->density, QStringLiteral("kg/m³"))}
                    };
                }
                editable = !mixedFamilies;
            }
        } else {
            const QVector<ModelTreeModel::ItemRef> itemRefs = currentSelectedItemRefs();
            bool sameKind = !itemRefs.isEmpty();
            for (const ModelTreeModel::ItemRef& ref : itemRefs) {
                sameKind = sameKind && ref.kind == itemRefs.constFirst().kind;
            }
            if (sameKind) {
                const ModelTreeModel::ItemRef ref = itemRefs.constFirst();
                const int selectedCount = itemRefs.size();
                if (ref.kind == ModelTreeModel::ItemKind::GeneralizedNode) {
                    if (const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(ref.id)) {
                        context = selectedCount > 1
                                      ? QCoreApplication::translate("CGCS", "批量编辑 · %1 个节点").arg(selectedCount)
                                      : QCoreApplication::translate("CGCS", "节点 · %1")
                                            .arg(namedObject(node->name, QStringLiteral("#%1").arg(node->id)));
                        properties = {
                            {QStringLiteral("质量"), numberText(node->mass, QStringLiteral("kg"))},
                            {QStringLiteral("密度"), numberText(node->density, QStringLiteral("kg/m³"))}
                        };
                        for (const auto& item : itemRefs) bodyIds.append(item.id);
                        editable = true;
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::Subnode) {
                    if (selectedCount == 1) {
                        const gt::model::Subnode* node = guiModel_.findSubnode(ref.id);
                        if (node != nullptr) {
                            context = QCoreApplication::translate("CGCS", "子节点 · %1")
                                          .arg(namedObject(node->name,
                                                           QStringLiteral("#%1").arg(node->id)));
                            properties = {
                                {QStringLiteral("名称"), namedObject(node->name, QStringLiteral("未命名"))},
                                {QStringLiteral("坐标 X"), numberText(node->preciseLocalCoord.x(), QStringLiteral("m"))},
                                {QStringLiteral("坐标 Y"), numberText(node->preciseLocalCoord.y(), QStringLiteral("m"))},
                                {QStringLiteral("坐标 Z"), numberText(node->preciseLocalCoord.z(), QStringLiteral("m"))},
                                {QStringLiteral("启用"), yesNo(node->active)}
                            };
                            editable = true;
                        }
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::Load) {
                    if (const gt::model::PointLoad* load = guiModel_.findLoad(ref.id)) {
                        context = selectedCount > 1
                                      ? QCoreApplication::translate("CGCS", "批量编辑 · %1 个点荷载").arg(selectedCount)
                                      : QCoreApplication::translate("CGCS", "点荷载 · %1")
                                            .arg(namedObject(load->name, QStringLiteral("#%1").arg(load->id)));
                        if (selectedCount == 1) {
                            properties.push_back({QStringLiteral("目标节点"),
                                                  QString::number(load->targetSubnodeId)});
                        }
                        properties.push_back({QStringLiteral("荷载组"), QString::number(load->groupId)});
                        properties.push_back({QStringLiteral("力 X"), numberText(load->preciseForce.x() / 1.0e3, QStringLiteral("kN"))});
                        properties.push_back({QStringLiteral("力 Y"), numberText(load->preciseForce.y() / 1.0e3, QStringLiteral("kN"))});
                        properties.push_back({QStringLiteral("力 Z"), numberText(load->preciseForce.z() / 1.0e3, QStringLiteral("kN"))});
                        editable = true;
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::LineLoad) {
                    if (selectedCount == 1) {
                        const gt::model::LineLoad* load = guiModel_.findLineLoad(ref.id);
                        if (load != nullptr) {
                            context = QCoreApplication::translate("CGCS", "线荷载 · %1")
                                          .arg(namedObject(load->name, QStringLiteral("#%1").arg(load->id)));
                            properties = {
                                {QStringLiteral("荷载组"), QString::number(load->groupId)},
                                {QStringLiteral("荷载 X"), numberText(load->preciseLoad.x() / 1.0e3, QStringLiteral("kN/m"))},
                                {QStringLiteral("荷载 Y"), numberText(load->preciseLoad.y() / 1.0e3, QStringLiteral("kN/m"))},
                                {QStringLiteral("荷载 Z"), numberText(load->preciseLoad.z() / 1.0e3, QStringLiteral("kN/m"))}
                            };
                            editable = true;
                        }
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::SurfaceLoad) {
                    if (selectedCount == 1) {
                        const gt::model::SurfaceLoad* load = guiModel_.findSurfaceLoad(ref.id);
                        if (load != nullptr) {
                            context = QCoreApplication::translate("CGCS", "面荷载 · %1")
                                          .arg(namedObject(load->name, QStringLiteral("#%1").arg(load->id)));
                            properties = {
                                {QStringLiteral("荷载组"), QString::number(load->groupId)},
                                {QStringLiteral("荷载 X"), numberText(load->preciseLoad.x() / 1.0e3, QStringLiteral("kN/m²"))},
                                {QStringLiteral("荷载 Y"), numberText(load->preciseLoad.y() / 1.0e3, QStringLiteral("kN/m²"))},
                                {QStringLiteral("荷载 Z"), numberText(load->preciseLoad.z() / 1.0e3, QStringLiteral("kN/m²"))}
                            };
                            editable = true;
                        }
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::TemperatureLoad) {
                    if (selectedCount == 1) {
                        const gt::model::TemperatureLoad* load = guiModel_.findTemperatureLoad(ref.id);
                        if (load != nullptr) {
                            context = QCoreApplication::translate("CGCS", "温度荷载 · %1")
                                          .arg(namedObject(load->name, QStringLiteral("#%1").arg(load->id)));
                            properties = {
                                {QStringLiteral("荷载组"), QString::number(load->groupId)},
                                {QStringLiteral("温差"), numberText(load->deltaTemperature, QStringLiteral("°C"))},
                                {QStringLiteral("热膨胀系数"), numberText(load->thermalExpansionCoefficient, QStringLiteral("1/°C"))}
                            };
                            editable = true;
                        }
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::InflationLoad) {
                    if (selectedCount == 1) {
                        const gt::model::InflationLoad* load = guiModel_.findInflationLoad(ref.id);
                        if (load != nullptr) {
                            const bool sealedGas =
                                load->pressureMode == gt::model::InflationPressureMode::SealedGas;
                            const QString closureText =
                                load->closureMode == gt::model::InflationClosureMode::ClosedSurface
                                    ? QStringLiteral("闭合膜壳")
                                    : QStringLiteral("自动平面封底");
                            context = QCoreApplication::translate("CGCS", "充气荷载 · %1")
                                          .arg(namedObject(load->name, QStringLiteral("#%1").arg(load->id)));
                            properties.push_back({QStringLiteral("荷载组"), QString::number(load->groupId)});
                            properties.push_back({QStringLiteral("压力模式"), sealedGas ? QStringLiteral("封闭气体")
                                                                                       : QStringLiteral("恒定压差")});
                            properties.push_back({QStringLiteral("初始压差"), numberText(load->initialGaugePressure / 1.0e3, QStringLiteral("kPa"))});
                            if (sealedGas) {
                                properties.push_back({QStringLiteral("外部压力"), numberText(load->externalPressure / 1.0e3, QStringLiteral("kPa"))});
                                properties.push_back({QStringLiteral("气体温度"), numberText(load->gasTemperature, QStringLiteral("K"))});
                            }
                            properties.push_back({QStringLiteral("封闭方式"), closureText});
                            if (!sealedGas) {
                                properties.push_back({QStringLiteral("方向"), load->reverseDirection ? QStringLiteral("反向")
                                                                                                  : QStringLiteral("正向")});
                            }
                            editable = true;
                        }
                    }
                } else if (ref.kind == ModelTreeModel::ItemKind::SuperElement) {
                    if (selectedCount == 1) {
                        const gt::model::SuperElement* element = guiModel_.findSuperElement(ref.id);
                        if (element != nullptr) {
                            context = QCoreApplication::translate("CGCS", "超级单元 · %1")
                                          .arg(namedObject(element->name, QStringLiteral("#%1").arg(element->id)));
                            properties = {
                                {QStringLiteral("名称"), namedObject(element->name, QStringLiteral("未命名"))},
                                {QStringLiteral("节点数量"), QString::number(element->subnodeIds.size())},
                                {QStringLiteral("矩阵规模"), QStringLiteral("%1 × %2").arg(element->stiffnessMatrix.rows()).arg(element->stiffnessMatrix.cols())}
                            };
                            editable = true;
                        }
                    }
                }
            }

            if (!editable && selectedSubnodeIds_.size() == 1) {
                if (const gt::model::Subnode* node = guiModel_.findSubnode(selectedSubnodeIds_.constFirst())) {
                    context = QCoreApplication::translate("CGCS", "子节点 · %1")
                                  .arg(namedObject(node->name, QStringLiteral("#%1").arg(node->id)));
                    properties = {
                        {QStringLiteral("名称"), namedObject(node->name, QStringLiteral("未命名"))},
                        {QStringLiteral("坐标 X"), numberText(node->preciseLocalCoord.x(), QStringLiteral("m"))},
                        {QStringLiteral("坐标 Y"), numberText(node->preciseLocalCoord.y(), QStringLiteral("m"))},
                        {QStringLiteral("坐标 Z"), numberText(node->preciseLocalCoord.z(), QStringLiteral("m"))},
                        {QStringLiteral("启用"), yesNo(node->active)}
                    };
                    editable = true;
                }
            }
        }
    } else if (currentWorkspaceTab_ == DesignTab) {
        if (const gt::design::ParameterDesignTask* task = selectedParameterDesignTask()) {
            context = QCoreApplication::translate("CGCS", "设计任务 · %1").arg(task->name);
            properties.push_back({QStringLiteral("任务名称"), task->name});
            if (currentDesignMode_ == ParameterMode
                && task->typeKey == QStringLiteral("initiallagrange")) {
                editable = false;
            } else if (task->typeKey == QStringLiteral("forcefinding")) {
                properties.push_back({QStringLiteral("精度位数"), QString::number(task->forceFindingOptions.precisionDigits)});
                properties.push_back({QStringLiteral("奇异容差"), numberText(task->forceFindingOptions.singularTolerance)});
                properties.push_back({QStringLiteral("归一化"), task->forceFindingOptions.modeNormalization});
                editable = true;
            } else if (task->typeKey == QStringLiteral("topologyfinding")) {
                const auto& topology = task->topologyFindingOptions;
                properties.push_back({QStringLiteral("构件 EA"), numberText(topology.candidateElementEA, QStringLiteral("N"))});
                properties.push_back({QStringLiteral("最大内力"), numberText(topology.targetElementForce, QStringLiteral("N"))});
                properties.push_back({QStringLiteral("最大/最小内力比"), numberText(topology.maxForceRatio)});
                properties.push_back({QStringLiteral("构件类型"),
                                      topology.allowStrutMembers ? QStringLiteral("索 + 压杆") : QStringLiteral("仅索")});
                properties.push_back({QStringLiteral("支座"),
                                      topology.useSupportReactions ? QStringLiteral("参与平衡") : QStringLiteral("忽略（自平衡）")});
                properties.push_back({QStringLiteral("已有构件"),
                                      topology.keepExistingStruts && topology.keepExistingCables ? QStringLiteral("保留撑杆和索")
                                      : topology.keepExistingStruts                             ? QStringLiteral("保留撑杆")
                                      : topology.keepExistingCables                             ? QStringLiteral("保留索")
                                                                                                : QStringLiteral("全部删除")});
                properties.push_back({QStringLiteral("精确搜索时间"), numberText(topology.mipTimeLimitSeconds, QStringLiteral("s"))});
                QStringList objectives;
                if (topology.objectiveCost) {
                    objectives << QStringLiteral("加权构件数与长度");
                }
                if (topology.objectiveForceUniformity) {
                    objectives << QStringLiteral("内力均匀性");
                }
                if (topology.objectiveDirectionUniformity) {
                    objectives << QStringLiteral("方向均匀性");
                }
                properties.push_back({QStringLiteral("精确搜索目标"),
                                      objectives.isEmpty() ? QStringLiteral("加权构件数与长度") : objectives.join(QStringLiteral(" + "))});
                const QString symmetryKey = topology.symmetry.trimmed().toLower();
                properties.push_back({QStringLiteral("对称约束"),
                                      symmetryKey == QStringLiteral("rotation") ? QStringLiteral("旋转对称")
                                      : symmetryKey == QStringLiteral("mirror") ? QStringLiteral("镜像对称")
                                      : symmetryKey == QStringLiteral("all")    ? QStringLiteral("旋转 + 镜像")
                                                                                : QStringLiteral("不考虑")});
                editable = true;
            } else if (task->typeKey == QStringLiteral("applyprestress")) {
                const auto& options = task->selfStressOptimizationOptions;
                properties.push_back({QStringLiteral("目标最大内力"), numberText(options.targetElementForce)});
                properties.push_back({QStringLiteral("约束权重"), numberText(options.constraintForceWeight)});
                properties.push_back({QStringLiteral("正则权重"), numberText(options.regularizationWeight)});
                properties.push_back({QStringLiteral("正力偏置"), numberText(options.positiveForceBiasWeight)});
                properties.push_back({QStringLiteral("更新初始长度"), yesNo(options.updateInitialLengths)});
                editable = true;
            } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
                properties.push_back({QStringLiteral("特征值数量"), QString::number(task->stabilityOptions.eigenvalueCount)});
                properties.push_back({QStringLiteral("特征求解器"), task->stabilityOptions.eigenSolver});
                properties.push_back({QStringLiteral("特征值容差"), numberText(task->stabilityOptions.eigenvalueTolerance)});
                properties.push_back({QStringLiteral("最大迭代"), QString::number(task->stabilityOptions.maxEigenIterations)});
                editable = true;
            } else if (task->typeKey == QStringLiteral("formfinding")) {
                properties.push_back({QStringLiteral("求解算法"), task->formFindingOptions.solverAlgorithm});
                properties.push_back({QStringLiteral("收敛容差"), numberText(task->formFindingOptions.residualTolerance)});
                properties.push_back({QStringLiteral("最大迭代"), QString::number(task->formFindingOptions.maxIterations)});
                properties.push_back({QStringLiteral("考虑荷载"), yesNo(task->formFindingOptions.considerLoads)});
                properties.push_back({QStringLiteral("考虑自重"), yesNo(task->formFindingOptions.considerSelfWeight)});
                editable = true;
            }
        }
    } else if (currentWorkspaceTab_ == GeometryTab) {
        if (geometryWorkbench_ != nullptr) {
            context = geometryWorkbench_->selectionContext();
            properties = geometryWorkbench_->selectionProperties();
            editable = geometryWorkbench_->selectedObjectIds().size() == 1;
        }
    } else if (const gt::analysis::AnalysisTask* task = selectedAnalysisTask()) {
        context = QCoreApplication::translate("CGCS", "分析任务 · %1").arg(task->name);
        properties.push_back({QStringLiteral("任务名称"), task->name});
        if (task->typeKey == QStringLiteral("drivensimulation")) {
            const auto& drive=task->drivenOptions.dynamicDrive;
            const bool dynamic=drive.value("enabled").toBool();
            properties.push_back({QStringLiteral("求解方式"), dynamic ? QStringLiteral("动力积分") : QStringLiteral("逐步静力平衡")});
            if (dynamic) {
                properties.push_back({QStringLiteral("总时长"), numberText(drive.value("duration").toDouble(1.), "s")});
                properties.push_back({QStringLiteral("时间步长"), numberText(drive.value("timeStep").toDouble(.001), "s")});
            } else {
                properties.push_back({QStringLiteral("驱动步数"), QString::number(task->drivenOptions.stepCount)});
            }
            properties.push_back({QStringLiteral("求解算法"), task->drivenOptions.solverAlgorithm});
            properties.push_back({QStringLiteral("收敛容差"), numberText(task->drivenOptions.residualTolerance)});
            properties.push_back({QStringLiteral("地面接触"), yesNo(task->drivenOptions.considerGroundContact)});
            properties.push_back({QStringLiteral("摩擦模式"), task->drivenOptions.frictionMode});
        } else if (task->typeKey == QStringLiteral("modal")) {
            properties.push_back({QStringLiteral("模态数量"), QString::number(task->modalOptions.modeCount)});
            properties.push_back({QStringLiteral("质量模型"), task->modalOptions.massModel});
            properties.push_back({QStringLiteral("特征求解器"), task->modalOptions.eigenSolver});
            properties.push_back({QStringLiteral("特征值容差"), numberText(task->modalOptions.eigenvalueTolerance)});
            properties.push_back({QStringLiteral("最大迭代"), QString::number(task->modalOptions.maxEigenIterations)});
        } else if (task->typeKey == QStringLiteral("globalstability")) {
            const gt::analysis::GlobalStabilityOptions& gs = task->globalStabilityOptions;
            properties.push_back({QStringLiteral("设计荷载组数"),
                                  QString::number(static_cast<int>(task->options.activeLoadGroupIds.size()))});
            properties.push_back({QStringLiteral("屈曲模态阶数"), QString::number(gs.bucklingModeCount)});
            properties.push_back({QStringLiteral("初始缺陷"),
                                  gs.imperfectionMode == QStringLiteral("first_mode")
                                      ? (gs.imperfectionAmplitude > 0.0
                                             ? QCoreApplication::translate("CGCS", "一阶屈曲模态，%1 m").arg(gs.imperfectionAmplitude, 0, 'g', 4)
                                             : QCoreApplication::translate("CGCS", "一阶屈曲模态，跨度/%1").arg(gs.imperfectionSpanDivisor, 0, 'g', 4))
                                      : QStringLiteral("无")});
            properties.push_back({QStringLiteral("正负缺陷"), yesNo(gs.imperfectionBothSigns)});
            properties.push_back({QStringLiteral("最大荷载系数"),
                                  gs.maxLoadFactor > 0.0 ? numberText(gs.maxLoadFactor) : QStringLiteral("自动")});
            properties.push_back({QStringLiteral("荷载系数精度"),
                                  QStringLiteral("%1 %").arg(gs.loadFactorTolerance * 100.0, 0, 'g', 3)});
            properties.push_back({QStringLiteral("规范要求 K"), numberText(gs.requiredFactor)});
            properties.push_back({QStringLiteral("求解算法"), task->options.solverAlgorithm});
        } else if (task->typeKey == QStringLiteral("dynamic")) {
            if (task->dynamicOptions.analysisType == "driven") {
                const bool statics = task->dynamicOptions.robotDynamics.value("quasiStatic").toBool();
                properties.push_back({gt::ui::isEnglish() ? "Solution" : "求解方式", gt::ui::isEnglish()
                    ? (statics ? "Static equilibrium per step" : "Dynamics")
                    : (statics ? "逐步静力平衡" : "动力积分")});
            }
            if (task->dynamicOptions.analysisType == "driven" &&
                task->dynamicOptions.robotDynamics.value("quasiStatic").toBool()) {
                const auto& o=task->dynamicOptions;
                const auto n=o.robotDynamics.value("driveStepCount").toInt();
                properties.push_back({QStringLiteral("驱动步数"), QString::number(n>0 ? n :
                    std::max(1, qRound(o.totalTime/std::max(o.timeStep,1.e-12))))});
            } else {
                properties.push_back({QStringLiteral("总时长"), numberText(task->dynamicOptions.totalTime, QStringLiteral("s"))});
                properties.push_back({QStringLiteral("时间步长"), numberText(task->dynamicOptions.timeStep, QStringLiteral("s"))});
                properties.push_back({QStringLiteral("自动接触子步"), yesNo(task->dynamicOptions.autoContactTimeStep)});
                properties.push_back({QStringLiteral("每接触周期步数"), QString::number(task->dynamicOptions.contactStepsPerPeriod)});
                if (task->dynamicResult.timeStepUsed > 0.0) {
                    properties.push_back({QStringLiteral("实际内部步长"),
                                          numberText(task->dynamicResult.timeStepUsed, QStringLiteral("s"))});
                    properties.push_back({QStringLiteral("接触子步数"),
                                          QString::number(task->dynamicResult.contactSubsteps)});
                }
                properties.push_back({QStringLiteral("质量模型"), task->dynamicOptions.massModel});
                properties.push_back({QStringLiteral("阻尼比"), numberText(task->dynamicOptions.dampingRatio)});
            }
            properties.push_back({QStringLiteral("最大牛顿迭代"), QString::number(task->dynamicOptions.maxNewtonIterations)});
        } else {
            properties.push_back({QStringLiteral("求解算法"), task->options.solverAlgorithm});
            properties.push_back({QStringLiteral("收敛容差"), numberText(task->options.residualTolerance)});
            properties.push_back({QStringLiteral("最大迭代"), QString::number(task->options.maxIterations)});
            properties.push_back({QStringLiteral("考虑荷载"), yesNo(task->options.considerLoads)});
            properties.push_back({QStringLiteral("考虑自重"), yesNo(task->options.considerSelfWeight)});
        }
        editable = true;
    }

    const bool showProperties = (editable || currentWorkspaceTab_ == GeometryTab) && !properties.isEmpty();
    const bool hasInspectorSelection = !context.isEmpty()
                                       || !currentSelectedItemRefs().isEmpty()
                                       || !largeSelectedElementIds_.isEmpty()
                                       || !largeSelectedBeamElementIds_.isEmpty()
                                       || !largeSelectedConstraintIds_.isEmpty()
                                       || !selectedSubnodeIds_.isEmpty();
    if (inspectorContextLabel_ != nullptr) {
        inspectorContextLabel_->setText(context);
        inspectorContextLabel_->setVisible(showProperties);
    }
    if (inspectorBodyAppearance_) {
        const bool hasBodies = inspectorBodyAppearance_->setBodies(guiModel_, bodyIds);
        inspectorBodyAppearance_->setVisible(showProperties && hasBodies);
    }
    if (inspectorPropertyCard_ != nullptr) {
        inspectorPropertyCard_->setVisible(showProperties);
    }
    if (inspectorEmptyLabel_ != nullptr) {
        inspectorEmptyLabel_->setText(
            hasInspectorSelection
                ? QCoreApplication::translate("CGCS", "无可编辑属性")
                : QCoreApplication::translate("CGCS", "未选择对象"));
        inspectorEmptyLabel_->setVisible(!showProperties);
    }
    if (inspectorEditButton_ != nullptr) {
        inspectorEditButton_->setEnabled(editable);
    }
    for (int row = 0; row < inspectorPropertyNameLabels_.size(); ++row) {
        const bool visible = row < properties.size();
        QLabel* nameLabel = inspectorPropertyNameLabels_.at(row);
        QLabel* valueLabel = inspectorPropertyValueLabels_.value(row);
        if (nameLabel != nullptr) {
            nameLabel->setVisible(visible);
            nameLabel->setText(visible ? properties.at(row).first : QString());
        }
        if (valueLabel != nullptr) {
            valueLabel->setVisible(visible);
            valueLabel->setText(visible ? properties.at(row).second : QString());
            valueLabel->setToolTip(visible ? properties.at(row).second : QString());
        }
    }

    int selectionCount = currentSelectedItemRefs().size();
    selectionCount += largeSelectedElementIds_.size();
    selectionCount += largeSelectedBeamElementIds_.size();
    selectionCount += largeSelectedConstraintIds_.size();
    if (selectionCount == 0) {
        selectionCount = selectedSubnodeIds_.size();
    }
    if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr) {
        selectionCount = geometryWorkbench_->selectedObjectIds().size();
    }
    if (statusSelectionLabel_ != nullptr) {
        statusSelectionLabel_->setText(QCoreApplication::translate("CGCS", "选择 %1").arg(selectionCount));
    }
    if (statusSourceLabel_ != nullptr) {
        QString sourceText = QStringLiteral("建模模型");
        if (currentWorkspaceTab_ == GeometryTab) {
            sourceText = QStringLiteral("几何工作区");
        } else if (currentWorkspaceTab_ == DesignTab) {
            sourceText = hasAvailableDesignedModel() ? QStringLiteral("设计模型")
                                                     : QStringLiteral("建模模型");
        } else if (currentWorkspaceTab_ == AnalysisTab) {
            const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
            if (task != nullptr && task->hasResult) {
                sourceText = QStringLiteral("分析结果");
            } else if (analysisBaselineModel() == nullptr) {
                sourceText = QStringLiteral("分析基准：无可用模型");
            } else if (designedModel() != nullptr && !isDesignedModelModellingBaseline()) {
                sourceText = QStringLiteral("分析基准：设计模型");
            } else {
                sourceText = QStringLiteral("分析基准：建模模型");
            }
        }
        statusSourceLabel_->setText(gt::ui::displayText(sourceText));
    }
}

QWidget* MainWindow::buildViewportPanel() {
    auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("viewportPanel"));

    auto* rootLayout = new QVBoxLayout(frame);
    rootLayout->setContentsMargins(gt::ui::dp(1), gt::ui::dp(1), gt::ui::dp(1), gt::ui::dp(1));
    rootLayout->setSpacing(0);

    viewportHost_ = new QWidget();
    viewportHost_->setAcceptDrops(true);
    viewportHost_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    viewportHost_->installEventFilter(this);

    if (qEnvironmentVariableIsSet("CGCS_DISABLE_VIEWPORT")) {
        auto* placeholder = new QLabel(QStringLiteral("Viewport disabled"), viewportHost_);
        placeholder->setAlignment(Qt::AlignCenter);
        placeholder->setStyleSheet(QStringLiteral("color:#dce7ee; background:#1f3548;"));
        placeholder->setGeometry(0, 0, gt::ui::dp(900), gt::ui::dp(600));
        viewport_ = nullptr;
    } else {
        viewport_ = new SceneViewportWidget(viewportHost_);
        viewport_->setGeometry(0, 0, gt::ui::dp(900), gt::ui::dp(600));
        viewport_->setGuiModel(&guiModel_);
        viewport_->setGeometryLayer(geometryLayer_);
        connect(viewport_, &SceneViewportWidget::measurementActiveChanged, this, [this](bool active) {
            if (utilityMeasureBtn_ != nullptr) {
                const QSignalBlocker blocker(utilityMeasureBtn_);
                utilityMeasureBtn_->setChecked(active);
            }
        });
        connect(viewport_, &SceneViewportWidget::selectedSubnodeIdsChanged,
                this, &MainWindow::handleViewportSelectionChanged);
        connect(viewport_, &SceneViewportWidget::contextClickRequested,
                this, &MainWindow::handleViewportContextClick);
        connect(viewport_, &SceneViewportWidget::boxSelectionRequested,
                this, &MainWindow::handleViewportBoxSelectionRequested);
    }

    viewportAnimationPanel_ = new QWidget(viewportHost_);
    viewportAnimationPanel_->setObjectName(QStringLiteral("viewportAnimationPanelChrome"));
    viewportAnimationPanel_->setFixedSize(gt::ui::dps(690, 44));
    viewportAnimationPanel_->setStyleSheet(QStringLiteral(R"(
        QWidget#viewportAnimationPanelChrome {
            background: rgba(13, 25, 34, 190);
            border: 1px solid rgba(70, 82, 94, 190);
            border-radius: %1px;
        }
        QLabel#viewportAnimationLabel {
            color: #e5f3f8;
            font: %2px "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            background: transparent;
        }
        QToolButton#viewportAnimationButton {
            color: #edf8fc;
            background: rgba(255, 255, 255, 18);
            border: 1px solid rgba(120, 138, 152, 115);
            border-radius: %3px;
            padding: %4px %5px;
            font: %6px "Microsoft YaHei", "Microsoft YaHei UI", Arial;
        }
        QToolButton#viewportAnimationButton:hover {
            background: rgba(47, 111, 237, 96);
            border-color: rgba(125, 180, 255, 150);
        }
        QToolButton#viewportAnimationButton:pressed {
            background: rgba(47, 111, 237, 130);
        }
        QToolButton#viewportAnimationButton:checked {
            color: #ffffff;
            background: rgba(47, 111, 237, 150);
            border-color: rgba(125, 180, 255, 190);
        }
        QToolButton#viewportAnimationButton:disabled {
            color: rgba(237, 248, 252, 90);
            background: rgba(255, 255, 255, 10);
            border-color: rgba(120, 138, 152, 60);
        }
        QComboBox#viewportAnimationSpeedCombo {
            color: #edf8fc;
            background: rgba(255, 255, 255, 16);
            border: 1px solid rgba(120, 138, 152, 115);
            border-radius: %3px;
            padding: %4px %5px;
            font: %6px "Microsoft YaHei", "Microsoft YaHei UI", Arial;
        }
        QComboBox#viewportAnimationSpeedCombo::drop-down {
            width: 0px;
            border: none;
        }
        QComboBox#viewportAnimationSpeedCombo QAbstractItemView {
            color: #d5dde5;
            background: #232a32;
            selection-color: #ffffff;
            selection-background-color: #2f6fed;
            border: 1px solid #3a4550;
        }
        QSlider#viewportAnimationSlider {
            background: transparent;
        }
        QSlider#viewportAnimationSlider::groove:horizontal {
            height: %7px;
            background: rgba(218, 239, 246, 55);
            border-radius: %8px;
        }
        QSlider#viewportAnimationSlider::sub-page:horizontal {
            background: rgba(79, 139, 240, 200);
            border-radius: %8px;
        }
        QSlider#viewportAnimationSlider::handle:horizontal {
            width: %9px;
            height: %9px;
            margin: -%10px 0;
            background: #edf8fc;
            border: 1px solid rgba(125, 180, 255, 220);
            border-radius: %11px;
        }
    )")
        .arg(gt::ui::dp(12))
        .arg(gt::ui::dp(10))
        .arg(gt::ui::dp(7))
        .arg(gt::ui::dp(3))
        .arg(gt::ui::dp(8))
        .arg(gt::ui::dp(10))
        .arg(gt::ui::dp(4))
        .arg(gt::ui::dp(2))
        .arg(gt::ui::dp(12))
        .arg(gt::ui::dp(4))
        .arg(gt::ui::dp(6)));
    viewportAnimationPanel_->hide();
    auto* animationLayout = new QHBoxLayout(viewportAnimationPanel_);
    animationLayout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(5), gt::ui::dp(8), gt::ui::dp(5));
    animationLayout->setSpacing(gt::ui::dp(5));
    viewportAnimationLabel_ = new QLabel(QStringLiteral("Driven step 1/1"), viewportAnimationPanel_);
    viewportAnimationLabel_->setObjectName(QStringLiteral("viewportAnimationLabel"));
    animationLayout->addWidget(viewportAnimationLabel_, 0);
    viewportAnimationResultCombo_ = new QComboBox(viewportAnimationPanel_);
    viewportAnimationResultCombo_->setObjectName(QStringLiteral("viewportAnimationSpeedCombo"));
    viewportAnimationResultCombo_->setToolTip(QCoreApplication::translate("CGCS", "动力动画云图结果"));
    viewportAnimationResultCombo_->addItem(QCoreApplication::translate("CGCS", "位移"), QStringLiteral("displacement"));
    viewportAnimationResultCombo_->addItem(QCoreApplication::translate("CGCS", "内力"), QStringLiteral("force"));
    viewportAnimationResultCombo_->addItem(gt::ui::isEnglish() ? QStringLiteral("Original") : QStringLiteral("原色"),
                                            QStringLiteral("appearance"));
    viewportAnimationResultCombo_->setFixedWidth(gt::ui::dp(gt::ui::isEnglish() ? 130 : 70));
    viewportAnimationResultCombo_->hide();
    animationLayout->addWidget(viewportAnimationResultCombo_, 0);
    viewportAnimationSlider_ = new QSlider(Qt::Horizontal, viewportAnimationPanel_);
    viewportAnimationSlider_->setObjectName(QStringLiteral("viewportAnimationSlider"));
    viewportAnimationSlider_->setRange(1, 1);
    viewportAnimationSlider_->setValue(1);
    animationLayout->addWidget(viewportAnimationSlider_, 1);
    viewportAnimationPlayButton_ = new QToolButton(viewportAnimationPanel_);
    viewportAnimationPlayButton_->setObjectName(QStringLiteral("viewportAnimationButton"));
    viewportAnimationPlayButton_->setText(QStringLiteral("Play"));
    viewportAnimationPlayButton_->setFixedWidth(gt::ui::dp(48));
    viewportAnimationPlayButton_->setToolTip(gt::ui::zhText(QStringLiteral("Play or pause the result animation")));
    animationLayout->addWidget(viewportAnimationPlayButton_, 0);
    viewportAnimationReverseButton_ = new QToolButton(viewportAnimationPanel_);
    viewportAnimationReverseButton_->setObjectName(QStringLiteral("viewportAnimationButton"));
    viewportAnimationReverseButton_->setText(QStringLiteral("Rev"));
    viewportAnimationReverseButton_->setCheckable(true);
    viewportAnimationReverseButton_->setFixedWidth(gt::ui::dp(42));
    viewportAnimationReverseButton_->setToolTip(gt::ui::zhText(QStringLiteral("Play animation backward")));
    animationLayout->addWidget(viewportAnimationReverseButton_, 0);
    viewportAnimationSpeedCombo_ = new QComboBox(viewportAnimationPanel_);
    viewportAnimationSpeedCombo_->setObjectName(QStringLiteral("viewportAnimationSpeedCombo"));
    viewportAnimationSpeedCombo_->setToolTip(tr("播放倍率 1/20× – 20×，输入后按回车"));
    viewportAnimationSpeedCombo_->setEditable(true);
    viewportAnimationSpeedCombo_->setInsertPolicy(QComboBox::NoInsert);
    viewportAnimationSpeedCombo_->setCompleter(nullptr);
    for (double v : {0.05, 0.1, 0.25, 0.5, 1., 2., 4., 5., 10., 20.})
        viewportAnimationSpeedCombo_->addItem(QString::number(v) + "x", v);
    viewportAnimationSpeedCombo_->setCurrentIndex(4);
    viewportAnimationSpeedCombo_->setFixedWidth(gt::ui::dp(90));
    connect(viewportAnimationSpeedCombo_->lineEdit(), &QLineEdit::editingFinished, this, [this] {
        auto text = viewportAnimationSpeedCombo_->currentText().trimmed().toLower();
        if (text.endsWith('x') || text.endsWith(QChar(0xd7)) || text.endsWith(QStringLiteral("倍"))) text.chop(1);
        const auto parts = text.split('/');
        const double denominator = parts.size() == 2 ? parts.last().toDouble() : 1.;
        setPlaybackSpeed(parts.size() <= 2 && denominator > 0. ? parts.first().toDouble() / denominator : 0.);
    });
    animationLayout->addWidget(viewportAnimationSpeedCombo_, 0);
    viewportAnimationScaleCombo_ = new QComboBox(viewportAnimationPanel_);
    viewportAnimationScaleCombo_->setObjectName(QStringLiteral("viewportAnimationScaleCombo"));
    viewportAnimationScaleCombo_->setToolTip(
        gt::ui::zhText(QCoreApplication::translate("CGCS", "位移放大倍数（动力时程动画）")));
    for (double factor : {1.0, 5.0, 10.0, 20.0, 50.0, 100.0, 200.0, 500.0, 1000.0}) {
        viewportAnimationScaleCombo_->addItem(QStringLiteral("×%1").arg(factor, 0, 'g', 4), factor);
    }
    viewportAnimationScaleCombo_->setCurrentIndex(0);
    viewportAnimationScaleCombo_->setFixedWidth(gt::ui::dp(74));
    animationLayout->addWidget(viewportAnimationScaleCombo_, 0);
    viewportAnimationTimer_ = new QTimer(this);
    viewportAnimationTimer_->setInterval(350);
    connect(viewportAnimationSlider_, &QSlider::valueChanged,
            this, &MainWindow::handleDrivenAnimationStepChanged);
    connect(viewportAnimationPlayButton_, &QToolButton::clicked,
            this, &MainWindow::handleDrivenAnimationPlayPause);
    connect(viewportAnimationSpeedCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            [this]() {
                updateViewportAnimationTimerInterval();
            });
    connect(viewportAnimationResultCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            [this]() {
                refreshViewportPreviewOnly();
            });
    connect(viewportAnimationScaleCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            [this]() {
                const double factor = viewportAnimationScaleCombo_->currentData().toDouble();
                dynamicAnimationScale_ = factor > 0.0 ? factor : 1.0;
                clearAnalysisPreviewCache(); // 放大倍数变化需重建变形帧
                refreshSceneModelBindings();
            });
    connect(viewportAnimationTimer_, &QTimer::timeout,
            this, &MainWindow::advanceDrivenAnimationFrame);

    viewportExportPanel_ = new QWidget(viewportHost_);
    viewportExportPanel_->setObjectName(QStringLiteral("viewportExportPanelChrome"));
    viewportExportPanel_->setFixedSize(gt::ui::dps(124, 30));
    viewportExportPanel_->setStyleSheet(QStringLiteral(R"(
        QWidget#viewportExportPanelChrome {
            background: rgba(13, 25, 34, 188);
            border: 1px solid rgba(70, 82, 94, 190);
            border-radius: %1px;
        }
        QToolButton#viewportExportButton {
            color: #edf8fc;
            background: rgba(255, 255, 255, 18);
            border: 1px solid rgba(120, 138, 152, 115);
            border-radius: %2px;
            padding: %3px %4px;
            font: %5px "Microsoft YaHei", "Microsoft YaHei UI", Arial;
        }
        QToolButton#viewportExportButton:hover {
            background: rgba(47, 111, 237, 96);
            border-color: rgba(125, 180, 255, 150);
        }
        QToolButton#viewportExportButton:pressed {
            background: rgba(47, 111, 237, 130);
        }
        QToolButton#viewportExportButton:disabled {
            color: rgba(237, 248, 252, 88);
            background: rgba(255, 255, 255, 10);
            border-color: rgba(120, 138, 152, 60);
        }
    )")
        .arg(gt::ui::dp(9))
        .arg(gt::ui::dp(7))
        .arg(gt::ui::dp(2))
        .arg(gt::ui::dp(6))
        .arg(gt::ui::dp(9)));
    auto* exportLayout = new QHBoxLayout(viewportExportPanel_);
    exportLayout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(3), gt::ui::dp(4), gt::ui::dp(3));
    exportLayout->setSpacing(gt::ui::dp(4));
    viewportExportImageButton_ = new QToolButton(viewportExportPanel_);
    viewportExportImageButton_->setObjectName(QStringLiteral("viewportExportButton"));
    viewportExportImageButton_->setText(QStringLiteral("PNG"));
    viewportExportImageButton_->setToolTip(gt::ui::isEnglish() ? QStringLiteral("Export current view as an image")
                                                               : QStringLiteral("导出当前视图图片"));
    viewportExportImageButton_->setFixedWidth(gt::ui::dp(54));
    exportLayout->addWidget(viewportExportImageButton_);
    viewportExportMp4Button_ = new QToolButton(viewportExportPanel_);
    viewportExportMp4Button_->setObjectName(QStringLiteral("viewportExportButton"));
    viewportExportMp4Button_->setText(QStringLiteral("MP4"));
    viewportExportMp4Button_->setToolTip(QCoreApplication::translate("CGCS", "导出当前结果动画 MP4"));
    viewportExportMp4Button_->setFixedWidth(gt::ui::dp(54));
    exportLayout->addWidget(viewportExportMp4Button_);
    viewportExportPanel_->hide();
    connect(viewportExportImageButton_, &QToolButton::clicked,
            this, &MainWindow::handleExportContourImage);
    connect(viewportExportMp4Button_, &QToolButton::clicked,
            this, &MainWindow::handleExportContourMp4);

    viewportViewToolRail_ = new QWidget(viewportHost_);
    viewportViewToolRail_->setObjectName(QStringLiteral("viewportToolRailChrome"));
    viewportToolGroup_ = new QButtonGroup(this);
    viewportToolGroup_->setExclusive(true);
    const QStringList viewTools = {
        QStringLiteral("Sel"),
        QStringLiteral("Pan"),
        QStringLiteral("Zoo"),
        QStringLiteral("Fit")
    };
    int y = gt::ui::dp(5);
    for (const QString& tool : viewTools) {
        QToolButton* button = makeOverlayButton(tool, QStringLiteral("viewToolButton"));
        button->setParent(viewportViewToolRail_);
        button->setGeometry(gt::ui::dp(5), y, gt::ui::dp(26), gt::ui::dp(26));
        button->setText(QString());
        button->setIcon(makeViewToolIcon(tool));
        button->setIconSize(gt::ui::dps(20, 20));
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setToolTip(viewToolDescription(tool));
        button->setAccessibleName(viewToolDescription(tool));
        button->setProperty("viewportTool", tool);
        const bool persistentTool =
            tool == QStringLiteral("Sel")
            || tool == QStringLiteral("Pan")
            || tool == QStringLiteral("Zoo");
        button->setCheckable(persistentTool);
        if (persistentTool) {
            if (tool == QStringLiteral("Sel")) {
                button->setChecked(true);
            }
            viewportToolGroup_->addButton(button);
        }
        connect(button, &QToolButton::clicked, this, &MainWindow::handleViewportToolClicked);
        y += gt::ui::dp(28);
    }
    viewportActualSectionButton_ = makeOverlayButton(QStringLiteral("SEC"), QStringLiteral("viewToolButton"));
    viewportActualSectionButton_->setParent(viewportViewToolRail_);
    viewportActualSectionButton_->setGeometry(gt::ui::dp(5), y + gt::ui::dp(3),
                                              gt::ui::dp(26), gt::ui::dp(26));
    viewportActualSectionButton_->setText(QString());
    viewportActualSectionButton_->setIcon(makeOverlayGlyphIcon(QStringLiteral("ED")));
    viewportActualSectionButton_->setIconSize(gt::ui::dps(20, 20));
    viewportActualSectionButton_->setToolButtonStyle(Qt::ToolButtonIconOnly);
    viewportActualSectionButton_->setCheckable(true);
    viewportActualSectionButton_->setProperty("overlayKey", QStringLiteral("SEC"));
    viewportActualSectionButton_->setProperty("showRigidBody3d", true);
    viewportActualSectionButton_->setProperty("showActualSections3d", true);
    viewportActualSectionButton_->setToolTip(viewportOverlayDescription(QStringLiteral("SEC")));
    viewportActualSectionButton_->setAccessibleName(viewportOverlayDescription(QStringLiteral("SEC")));
    auto* threeDimensionalMenu = new QMenu(viewportActualSectionButton_);
    threeDimensionalMenu->setObjectName(QStringLiteral("viewportRenderModeMenu"));
    using gt::rendering::RenderMode;
    auto* modes = new QActionGroup(threeDimensionalMenu);
    modes->setExclusive(true);
    auto addMode = [this, threeDimensionalMenu, modes](RenderMode mode, const QString& name) {
        auto* action = threeDimensionalMenu->addAction(RenderSettingsDialog::modeName(mode));
        action->setObjectName(QStringLiteral("renderMode") + name);
        action->setCheckable(true);
        action->setProperty("renderMode", int(mode));
        modes->addAction(action);
        connect(action, &QAction::triggered, this, [this, mode] {
            if (!viewport_) return;
            auto settings = viewport_->renderSettings();
            settings.mode = mode;
            applyViewportRenderSettings(settings, true);
        });
    };
    addMode(RenderMode::Wireframe, QStringLiteral("Wireframe"));
    addMode(RenderMode::Engineering, QStringLiteral("Engineering"));
    addMode(RenderMode::Realistic, QStringLiteral("Realistic"));
    addMode(RenderMode::Presentation, QStringLiteral("Presentation"));
    threeDimensionalMenu->addSeparator();
    auto switchGeometry = [this](const char* key, bool on) {
        if (!viewport_ || !viewportActualSectionButton_) return;
        viewportActualSectionButton_->setProperty(key, on);
        auto settings = viewport_->renderSettings();
        if (!settings.studio() && !viewportActualSectionButton_->property("showRigidBody3d").toBool()
            && !viewportActualSectionButton_->property("showActualSections3d").toBool()) {
            settings.mode = RenderMode::Wireframe;
        } else if (on && settings.mode == RenderMode::Wireframe) {
            settings.mode = RenderMode::Engineering;
        }
        applyViewportRenderSettings(settings, true);
    };
    QAction* rigidBody3dAction = threeDimensionalMenu->addAction(QCoreApplication::translate("CGCS", "刚体 3D"));
    rigidBody3dAction->setCheckable(true);
    rigidBody3dAction->setChecked(true);
    rigidBody3dAction->setProperty("threeDimensionalMode", QStringLiteral("rigidBody"));
    connect(rigidBody3dAction, &QAction::triggered, this, [switchGeometry](bool checked) {
        switchGeometry("showRigidBody3d", checked);
    });
    QAction* actualSection3dAction =
        threeDimensionalMenu->addAction(QCoreApplication::translate("CGCS", "单元实际截面 3D"));
    actualSection3dAction->setCheckable(true);
    actualSection3dAction->setChecked(true);
    actualSection3dAction->setProperty("threeDimensionalMode", QStringLiteral("actualSection"));
    actualSection3dAction->setToolTip(QCoreApplication::translate("CGCS", "按实际截面尺寸显示线单元和梁单元"));
    connect(actualSection3dAction, &QAction::triggered, this, [switchGeometry](bool checked) {
        switchGeometry("showActualSections3d", checked);
    });
    threeDimensionalMenu->addSeparator();
    auto* settingsAction = threeDimensionalMenu->addAction(
        gt::ui::isEnglish() ? QStringLiteral("Rendering settings…") : QStringLiteral("渲染设置…"));
    settingsAction->setObjectName(QStringLiteral("renderSettingsAction"));
    connect(settingsAction, &QAction::triggered, this, &MainWindow::editViewportRenderSettings);
    viewportActualSectionButton_->setMenu(threeDimensionalMenu);
    viewportActualSectionButton_->setPopupMode(QToolButton::MenuButtonPopup);
    connect(viewportActualSectionButton_, &QToolButton::toggled, this, [this](bool on) {
        if (!viewport_) return;
        auto settings = viewport_->renderSettings();
        const int previous = viewportActualSectionButton_->property("last3dMode").toInt();
        settings.mode = on ? (previous ? RenderMode(previous) : RenderMode::Engineering) : RenderMode::Wireframe;
        applyViewportRenderSettings(settings, true);
    });
    applyViewportRenderSettings(RenderSettingsDialog::load(), false, true);
    y += gt::ui::dp(3) + gt::ui::dp(28);

    // 显示开关与视图工具合并为右侧单列功能区，组间用短分隔线。
    auto addRailSeparator = [this, &y]() {
        auto* separator = new QFrame(viewportViewToolRail_);
        separator->setObjectName(QStringLiteral("viewportOverlaySeparator"));
        separator->setGeometry(gt::ui::dp(9), y + gt::ui::dp(3), gt::ui::dp(18), 1);
        y += gt::ui::dp(8);
    };
    addRailSeparator();
    const QStringList overlayTexts = {
        QStringLiteral("VIS"),
        QStringLiteral("VAL"),
        QStringLiteral("ID"),
        QStringLiteral("SEL"),
        QStringLiteral("RD")
    };
    for (const QString& text : overlayTexts) {
        if (text == QStringLiteral("ID")
            || text == QStringLiteral("RD")) {
            addRailSeparator();
        }
        QToolButton* button = makeOverlayButton(text, QStringLiteral("overlayButton"));
        button->setParent(viewportViewToolRail_);
        button->setGeometry(gt::ui::dp(5), y, gt::ui::dp(26), gt::ui::dp(26));
        button->setText(QString());
        button->setIcon(makeOverlayGlyphIcon(text));
        button->setIconSize(gt::ui::dps(20, 20));
        button->setToolButtonStyle(Qt::ToolButtonIconOnly);
        button->setCheckable(text != QStringLiteral("RD") && text != QStringLiteral("VIS"));
        button->setProperty("overlayKey", text);
        button->setToolTip(viewportOverlayDescription(text));
        button->setAccessibleName(viewportOverlayDescription(text));
        if (text == QStringLiteral("VIS")) {
            viewportLoadDisplayButton_ = button;
            button->setProperty("showNodes", true);
            button->setProperty("showReference", false);
            button->setProperty("showLoads", true);
            button->setProperty("showSelfWeight", false);
            button->setProperty("showConstraints", true);
            button->setProperty("showGround", true);
            button->setProperty("showMembranes", true);
            button->setProperty("showSliding", false);
            button->setProperty("slidingAvailable", false);
            viewportLoadDisplayMenu_ = new QMenu(button);
            button->setMenu(viewportLoadDisplayMenu_);
            button->setPopupMode(QToolButton::InstantPopup);
            connect(viewportLoadDisplayMenu_, &QMenu::aboutToShow,
                    this, &MainWindow::rebuildLoadDisplayMenu);
        }
        connect(button, &QToolButton::clicked, this, &MainWindow::handleViewportOverlayClicked);
        viewportOverlayButtons_.push_back(button);
        y += gt::ui::dp(28);
    }
    rebuildLoadDisplayMenu();
    viewportViewToolRail_->setFixedSize(gt::ui::dp(36), y + gt::ui::dp(3));

    auto* viewCube = new ViewCubeWidget(viewportHost_);
    viewCube->setObjectName(QStringLiteral("viewportViewCube"));
    viewCube->setFixedSize(gt::ui::dps(58, 58));
    viewCube->setViewTargetCallback([this](ViewCubeWidget::ViewTarget target) {
        if (viewport_ == nullptr) {
            return;
        }
        if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr) {
            // 几何工作区：切到顶/前/右视时工作平面随之换成正对屏幕的那个（AutoCAD UCSORTHO），俯视取正 90°。
            const bool top = target.pitchDeg >= 89.0f;
            const bool side = std::abs(target.pitchDeg) < 1.0e-3f;
            viewport_->layerSetViewAngles(target.yawDeg, top ? 90.0 : target.pitchDeg);
            if (top) {
                geometryWorkbench_->setWorkPlaneOrientation(0);
            } else if (side && std::abs(target.yawDeg) < 1.0e-3f) {
                geometryWorkbench_->setWorkPlaneOrientation(1);
            } else if (side && std::abs(std::abs(target.yawDeg) - 90.0f) < 1.0e-3f) {
                geometryWorkbench_->setWorkPlaneOrientation(2);
            }
            return;
        }
        viewport_->setViewAngles(target.yawDeg, target.pitchDeg);
    });
    viewportViewCube_ = viewCube;

    rootLayout->addWidget(viewportHost_, 1);
    return frame;
}

QWidget* MainWindow::buildStatusBarPanel() {
    auto* frame = new QFrame();
    frame->setObjectName(QStringLiteral("statusPanel"));
    frame->setFixedHeight(gt::ui::dp(26));

    auto* layout = new QHBoxLayout(frame);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(1), gt::ui::dp(8), gt::ui::dp(1));
    layout->setSpacing(gt::ui::dp(4));

    auto* statusContent = new QWidget(frame);
    auto* statusContentLayout = new QHBoxLayout(statusContent);
    statusContentLayout->setContentsMargins(0, 0, 0, 0);
    statusContentLayout->setSpacing(gt::ui::dp(4));

    statusIconLabel_ = new QLabel(QCoreApplication::translate("CGCS", "● 就绪"), statusContent);
    statusIconLabel_->setObjectName(QStringLiteral("statusIcon"));
    statusIconLabel_->setMinimumHeight(gt::ui::dp(18));

    statusSelectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "选择 0"), statusContent);
    statusSelectionLabel_->setObjectName(QStringLiteral("statusMetric"));

    statusUnitsLabel_ = new QLabel(QCoreApplication::translate("CGCS", "单位 kN · m"), statusContent);
    statusUnitsLabel_->setObjectName(QStringLiteral("statusMetric"));

    statusSourceLabel_ = new QLabel(QCoreApplication::translate("CGCS", "当前模型：建模模型"), statusContent);
    statusSourceLabel_->setObjectName(QStringLiteral("statusMetric"));

    statusTextLabel_ = new QLabel(statusContent);
    statusTextLabel_->setObjectName(QStringLiteral("statusText"));
    statusTextLabel_->setMinimumHeight(gt::ui::dp(18));

    backgroundSolveStatusBtn_ = new QToolButton(statusContent);
    backgroundSolveStatusBtn_->setObjectName(QStringLiteral("backgroundSolveStatusButton"));
    backgroundSolveStatusBtn_->setToolButtonStyle(Qt::ToolButtonTextOnly);
    backgroundSolveStatusBtn_->setText(QCoreApplication::translate("CGCS", "后台计算"));
    backgroundSolveStatusBtn_->setVisible(false);
    backgroundSolveStatusBtn_->setFixedHeight(gt::ui::dp(18));
    backgroundSolveStatusBtn_->setMinimumWidth(0);
    backgroundSolveStatusBtn_->setFixedWidth(gt::ui::dp(kBackgroundSolveStatusWidthDp));
    backgroundSolveStatusBtn_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    backgroundSolveStatusBtn_->setToolTip(QCoreApplication::translate("CGCS", "查看后台求解监视曲线"));
    backgroundSolveStatusBtn_->setStyleSheet(QStringLiteral(R"(
        QToolButton#backgroundSolveStatusButton {
            background: transparent;
            border: none;
            border-radius: 0px;
            color: #d9a441;
            font-weight: 700;
            padding: 0px;
            margin: 0px;
            text-align: left;
        }
        QToolButton#backgroundSolveStatusButton:hover {
            background: transparent;
            color: #e8bd63;
        }
    )"));
    connect(backgroundSolveStatusBtn_,
            &QToolButton::clicked,
            this,
            &MainWindow::showBackgroundSolveMonitor);
    // Background membrane creation (membraneCreationManager_).
    membraneProgressBar_ = new QProgressBar(statusContent);
    membraneProgressBar_->setObjectName(QStringLiteral("membraneProgressBar"));
    membraneProgressBar_->setFixedSize(gt::ui::dp(200), gt::ui::dp(16));
    membraneProgressBar_->setFormat(QCoreApplication::translate("CGCS", "创建膜片 %v/%m"));
    membraneProgressBar_->setVisible(false);
    membraneCancelBtn_ = new QToolButton(statusContent);
    membraneCancelBtn_->setText(QCoreApplication::translate("CGCS", "取消"));
    membraneCancelBtn_->setToolTip(QCoreApplication::translate("CGCS", "停止后台创建膜片，模型保持不变"));
    membraneCancelBtn_->setFixedHeight(gt::ui::dp(18));
    membraneCancelBtn_->setVisible(false);
    connect(membraneCancelBtn_, &QToolButton::clicked, this, [this]() {
        if (membraneCreationManager_ != nullptr) {
            membraneCreationManager_->cancelBackgroundRun();
        }
        membraneCancelBtn_->setEnabled(false);
    });
    statusContentLayout->addWidget(statusIconLabel_, 0);
    statusContentLayout->addWidget(statusTextLabel_, 1);
    // Background Open (openModelFileInBackground).
    modelOpenProgressBar_ = new QProgressBar(statusContent);
    modelOpenProgressBar_->setObjectName(QStringLiteral("modelOpenProgressBar"));
    modelOpenProgressBar_->setFixedSize(gt::ui::dp(240), gt::ui::dp(16));
    modelOpenProgressBar_->setVisible(false);
    modelOpenCancelBtn_ = new QToolButton(statusContent);
    modelOpenCancelBtn_->setObjectName(QStringLiteral("modelOpenCancelButton"));
    modelOpenCancelBtn_->setText(QCoreApplication::translate("CGCS", "取消"));
    modelOpenCancelBtn_->setToolTip(QCoreApplication::translate("CGCS", "停止导入，当前工程保持不变"));
    modelOpenCancelBtn_->setFixedHeight(gt::ui::dp(18));
    modelOpenCancelBtn_->setVisible(false);
    connect(modelOpenCancelBtn_, &QToolButton::clicked, this, &MainWindow::cancelBackgroundModelOpen);
    statusContentLayout->addWidget(membraneProgressBar_, 0, Qt::AlignVCenter);
    statusContentLayout->addWidget(membraneCancelBtn_, 0, Qt::AlignVCenter);
    statusContentLayout->addWidget(modelOpenProgressBar_, 0, Qt::AlignVCenter);
    statusContentLayout->addWidget(modelOpenCancelBtn_, 0, Qt::AlignVCenter);
    statusContentLayout->addWidget(backgroundSolveStatusBtn_, 0, Qt::AlignRight | Qt::AlignVCenter);
    statusContentLayout->addWidget(statusSourceLabel_, 0);
    statusContentLayout->addWidget(statusSelectionLabel_, 0);
    statusContentLayout->addWidget(statusUnitsLabel_, 0);
    layout->addWidget(statusContent, 1);

    return frame;
}

void MainWindow::populateModelTree() {
    if (modelTreeModel_ != nullptr) {
        modelTreeModel_->setGuiModel(activeTreeModel());
    }
}

void MainWindow::populateTaskTree() {
      if (taskTree_ == nullptr) {
            return;
    }
    QSignalBlocker taskTreeSignalBlocker(taskTree_);
      taskTree_->clear();
  
    if (currentWorkspaceTab_ == AnalysisTab) {
        const QString workflowState = gt::analysis::aggregateWorkflowStatus(analysisTaskState_);
        auto* root = new QTreeWidgetItem(taskTree_, {singleColumnTaskLabel(QStringLiteral("Analysis"), workflowState)});
        applyTaskItemStatusColor(root, workflowState, true);
        if (analysisTaskState_.tasks.isEmpty()) {
            auto* infoItem = new QTreeWidgetItem(root, {QStringLiteral("No task yet. Click Static or Drive to add one.")});
            infoItem->setFlags(infoItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(infoItem);
            taskTree_->expandToDepth(0);
            taskTreeSignalBlocker.unblock();
            handleTaskTreeSelectionChanged();
            return;
        }
        QList<QTreeWidgetItem*> drivenResultGroups;
        const auto addSlipHistory = [](QTreeWidgetItem* parent, const gt::analysis::AnalysisTask& task) {
            const auto& driven = task.drivenResult.steps;
            const auto& friction = task.staticResult.frictionSteps;
            const bool hasGuides = task.typeKey == "drivensimulation"
                ? std::any_of(driven.begin(), driven.end(), [](const auto& step) { return !step.frictionContacts.empty(); })
                : std::any_of(friction.begin(), friction.end(), [](const auto& step) { return !step.contacts.empty(); });
            if (!hasGuides) return;
            auto* item = addAnalysisPreviewItem(parent,task.id,
                gt::ui::isEnglish() ? QStringLiteral("Cable slip and tensions") : QStringLiteral("索段张力 / 摩擦滑移"),
                QStringLiteral("static_friction_table"));
            applyTaskSectionAppearance(item);
        };
        const auto addForceDisplacement = [](QTreeWidgetItem* parent, int taskId) {
            auto* item = addAnalysisPreviewItem(parent, taskId,
                                               gt::ui::isEnglish() ? QStringLiteral("Force–displacement curve")
                                                                   : QStringLiteral("荷载–位移曲线"),
                                               QStringLiteral("force_displacement"));
            applyTaskSectionAppearance(item);
            item->setToolTip(0, gt::ui::isEnglish()
                ? QStringLiteral("Plot a support reaction, applied load or internal force against a displacement component.")
                : QStringLiteral("选择支座反力、施加的荷载或内力，与任意位移分量绘制曲线。"));
        };
        for (const gt::analysis::AnalysisTask& task : analysisTaskState_.tasks) {
            auto* taskItem = new QTreeWidgetItem(
                root,
                {singleColumnTaskLabel(compactAnalysisTaskLabel(task), task.runtimeStatus)});
            taskItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_task"));
            taskItem->setData(0, kTaskIdRole, task.id);
            applyTaskItemStatusColor(taskItem, gt::analysis::normalizedTaskStatus(task.runtimeStatus));

            if (task.typeKey == QStringLiteral("globalstability")) continue;

            const bool completedResultSummaryWillBeShown =
                task.hasResult
                && task.runtimeStatus.trimmed().compare(QStringLiteral("completed"), Qt::CaseInsensitive) == 0;
            if (!completedResultSummaryWillBeShown && !task.runtimeMessage.trimmed().isEmpty()) {
                auto* msgItem = new QTreeWidgetItem(taskItem, {task.runtimeMessage});
                msgItem->setFlags(msgItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(msgItem);
            }
            if (task.hasResult && task.typeKey == QStringLiteral("drivensimulation")) {
                const int stepCount = static_cast<int>(task.drivenResult.steps.size());
                const std::vector<int> targetIds = normalizedDrivenTargetElementIds(task.drivenResult);
                const QString targetText =
                    task.drivenResult.driverMode == QStringLiteral("air")
                        ? drivenInflationTargetSummary(task.drivenResult.targetInflationLoadIds)
                        : (task.drivenResult.driverMode == QStringLiteral("joint")
                               ? drivenJointTargetSummary(task.drivenResult.drivenJointRanges)
                               : (task.drivenResult.driverMode == QStringLiteral("support")
                                      ? drivenSupportTargetSummary(task.drivenResult.drivenSupportRanges)
                                      : drivenTargetSummary(targetIds)));
                auto* summaryItem = new QTreeWidgetItem(
                    taskItem,
                    {QStringLiteral("Target %1 | steps %2/%3")
                         .arg(targetText)
                         .arg(task.drivenResult.completedStepCount)
                         .arg(task.drivenResult.stepCount)});
                summaryItem->setFlags(summaryItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(summaryItem);

                auto* resultItem = new QTreeWidgetItem(taskItem, {QStringLiteral("Result")});
                resultItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
                resultItem->setData(0, kTaskIdRole, task.id);
                applyTaskSectionAppearance(resultItem, true);

                auto* animationItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Animation")});
                animationItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                animationItem->setData(0, kTaskIdRole, task.id);
                animationItem->setData(0, kTaskPreviewKindRole, QStringLiteral("driven_animation"));
                applyTaskSectionAppearance(animationItem);

                auto* curveItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Response curve")});
                curveItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                curveItem->setData(0, kTaskIdRole, task.id);
                curveItem->setData(0, kTaskPreviewKindRole, QStringLiteral("driven_response_curve"));
                applyTaskSectionAppearance(curveItem);

                addForceDisplacement(resultItem, task.id);
                addSlipHistory(resultItem, task);
                drivenResultGroups.append(resultItem);
                auto* stepsRootItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Steps")});
                stepsRootItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
                stepsRootItem->setData(0, kTaskIdRole, task.id);
                applyTaskSectionAppearance(stepsRootItem, true);

                for (int stepIdx = 0; stepIdx < stepCount; ++stepIdx) {
                    const auto& step = task.drivenResult.steps[static_cast<std::size_t>(stepIdx)];
                    if (!step.success && step.exitFlag <= 0) {
                        continue;
                    }
                    const QString stepLabel = step.time >= 0.
                        ? QStringLiteral("Step %1 | t = %2 s").arg(step.index).arg(step.time, 0, 'g', 8)
                        : QStringLiteral("Step %1 | %2 = %3").arg(step.index)
                            .arg(task.drivenResult.driverMode == "support" ? "Δu" : "dL")
                            .arg(step.targetDelta, 0, 'g', 6);
                    auto* groupItem = new QTreeWidgetItem(stepsRootItem, QStringList{stepLabel});
                    groupItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                    groupItem->setData(0, kTaskIdRole, task.id);
                    groupItem->setData(0,
                                       kTaskPreviewKindRole,
                                       QStringLiteral("driven_step_group_%1").arg(step.index));
                    applyTaskSectionAppearance(groupItem);

                    addDisplacementPreviewItems(groupItem,
                                                task.id,
                                                QStringLiteral("driven_step_shape_%1").arg(step.index));
                    addForcePreviewItems(groupItem,
                                         task.id,
                                         QStringLiteral("driven_step_force_%1").arg(step.index),
                                         !step.formFindingResult.tables.beamElementRecords.empty()
                                             || !step.formFindingResult.beamEndMoments.empty());
                }
            } else if (task.hasResult && task.typeKey == QStringLiteral("modal")) {
                const int count = task.modalResult.modeCount;
                const double firstHz =
                    task.modalResult.frequencyHz.size() > 0 ? task.modalResult.frequencyHz(0) : 0.0;
                auto* summaryItem = new QTreeWidgetItem(
                    taskItem,
                    {QCoreApplication::translate("CGCS", "模态阶数 %1 | 一阶频率 %2 Hz | %3")
                         .arg(count)
                         .arg(firstHz, 0, 'g', 6)
                         .arg(task.modalResult.massModelUsed)});
                summaryItem->setFlags(summaryItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(summaryItem);

                auto* resultItem = new QTreeWidgetItem(taskItem, {QStringLiteral("模态结果")});
                resultItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
                resultItem->setData(0, kTaskIdRole, task.id);
                applyTaskSectionAppearance(resultItem, true);
                for (int modeIdx = 0; modeIdx < count; ++modeIdx) {
                    const double omega2 = task.modalResult.omegaSquared(modeIdx);
                    const double freq = task.modalResult.frequencyHz(modeIdx);
                    const double period = task.modalResult.periodSec(modeIdx);
                    const double residual = task.modalResult.modalResidualNorms(modeIdx);
                    auto* modeItem = new QTreeWidgetItem(
                        resultItem,
                        {QCoreApplication::translate("CGCS", "第 %1 阶 | 频率 %2 Hz | 周期 %3 s | ω² %4 | 残差 %5")
                             .arg(modeIdx + 1)
                             .arg(freq, 0, 'g', 6)
                             .arg(period, 0, 'g', 6)
                             .arg(omega2, 0, 'e', 3)
                             .arg(residual, 0, 'e', 2)});
                    modeItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                    modeItem->setData(0, kTaskIdRole, task.id);
                    modeItem->setData(0, kTaskPreviewKindRole, QStringLiteral("modal_mode_%1").arg(modeIdx + 1));
                    applyTaskSectionAppearance(modeItem);
                }
                if (!task.modalResult.warnings.empty()) {
                    auto* warnRoot = new QTreeWidgetItem(resultItem, {QStringLiteral("警告")});
                    warnRoot->setFlags(warnRoot->flags() & ~Qt::ItemIsSelectable);
                    applyTaskNoteAppearance(warnRoot);
                    const int limit = std::min(5, static_cast<int>(task.modalResult.warnings.size()));
                    for (int idx = 0; idx < limit; ++idx) {
                        auto* warningItem =
                            new QTreeWidgetItem(warnRoot, {task.modalResult.warnings[static_cast<std::size_t>(idx)]});
                        warningItem->setFlags(warningItem->flags() & ~Qt::ItemIsSelectable);
                        applyTaskNoteAppearance(warningItem);
                    }
                }
            } else if (task.hasResult && task.typeKey == QStringLiteral("static")) {
                const double residualNorm = gt::analysis::convergenceResidualRmsNorm(task.result);
                auto* summaryItem = new QTreeWidgetItem(
                    taskItem,
                    {QStringLiteral("RMS residual %1 | DOF %2 | Unknowns %3")
                         .arg(residualNorm, 0, 'e', 3)
                         .arg(task.result.dofNumber)
                         .arg(task.result.unknownNumber)});
                summaryItem->setFlags(summaryItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(summaryItem);

                auto* resultItem = new QTreeWidgetItem(taskItem, {QStringLiteral("Result")});
                resultItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
                resultItem->setData(0, kTaskIdRole, task.id);
                applyTaskSectionAppearance(resultItem, true);

                auto* finalShapeItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Shape")});
                finalShapeItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                finalShapeItem->setData(0, kTaskIdRole, task.id);
                finalShapeItem->setData(0, kTaskPreviewKindRole, QStringLiteral("finalshape"));
                applyTaskSectionAppearance(finalShapeItem);

                addDisplacementPreviewItems(resultItem, task.id, QStringLiteral("displacement"));
                addForcePreviewItems(resultItem,
                                     task.id,
                                     QStringLiteral("internalforce"),
                                     !task.resultModel.beamElements().empty());

                addForceDisplacement(resultItem, task.id);
                addSlipHistory(resultItem, task);

                if (task.staticResult.loadSteppingEnabled && !task.staticResult.steps.empty()) {
                    auto* animationItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Animation")});
                    animationItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                    animationItem->setData(0, kTaskIdRole, task.id);
                    animationItem->setData(0, kTaskPreviewKindRole, QStringLiteral("static_animation"));
                    applyTaskSectionAppearance(animationItem);

                    auto* curveItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Response curve")});
                    curveItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                    curveItem->setData(0, kTaskIdRole, task.id);
                    curveItem->setData(0, kTaskPreviewKindRole, QStringLiteral("static_response_curve"));
                    applyTaskSectionAppearance(curveItem);

                    auto* stepsItem = new QTreeWidgetItem(resultItem, {QStringLiteral("Load steps")});
                    stepsItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
                    stepsItem->setData(0, kTaskIdRole, task.id);
                    applyTaskSectionAppearance(stepsItem, true);

                    for (const auto& step : task.staticResult.steps) {
                        auto* groupItem = new QTreeWidgetItem(
                            stepsItem,
                            {QStringLiteral("Step %1 | load %2")
                                 .arg(step.index)
                                 .arg(step.loadFactor, 0, 'g', 6)});
                        groupItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                        groupItem->setData(0, kTaskIdRole, task.id);
                        groupItem->setData(0,
                                           kTaskPreviewKindRole,
                                           QStringLiteral("static_step_group_%1").arg(step.index));
                        applyTaskSectionAppearance(groupItem);

                        addDisplacementPreviewItems(groupItem,
                                                    task.id,
                                                    QStringLiteral("static_step_displacement_%1").arg(step.index));
                        addForcePreviewItems(groupItem,
                                             task.id,
                                             QStringLiteral("static_step_force_%1").arg(step.index),
                                             !step.formFindingResult.tables.beamElementRecords.empty()
                                                 || !step.formFindingResult.beamEndMoments.empty());
                    }
                }
            } else if (task.hasResult && task.typeKey == QStringLiteral("dynamic")) {
                // 帧数以持久化的 staticResult 帧为准；dynamicResult 仅持久化时间步元数据，
                // 完整时程重开后不在内存中。
                const int frameCount = static_cast<int>(task.staticResult.steps.size());
                const QString integratorLabel =
                    !task.dynamicResult.integratorUsed.isEmpty()
                        ? task.dynamicResult.integratorUsed
                        : (task.dynamicOptions.integrator == gt::analysis::DynamicIntegrator::HHTAlpha
                               ? QStringLiteral("hht_alpha")
                               : QStringLiteral("newmark"));
                const bool statics=task.dynamicOptions.analysisType=="driven"
                    && task.dynamicOptions.robotDynamics.value("quasiStatic").toBool();
                const auto summary=statics
                    ? (gt::ui::isEnglish() ? QString("Static · %1 steps · %2 frames") : QString("逐步静力平衡 · %1 步 · %2 帧"))
                        .arg(task.dynamicOptions.robotDynamics.value("driveStepCount").toInt(task.dynamicResult.totalSteps))
                        .arg(frameCount)
                    : QCoreApplication::translate("CGCS", "帧数 %1 | 步长 %2 s | %3")
                        .arg(frameCount)
                        .arg(task.dynamicResult.timeStepUsed > 0.0
                            ? task.dynamicResult.timeStepUsed : task.dynamicOptions.timeStep, 0, 'g', 4)
                        .arg(integratorLabel);
                auto* summaryItem = new QTreeWidgetItem(taskItem,{summary});
                summaryItem->setFlags(summaryItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(summaryItem);

                auto* resultItem = new QTreeWidgetItem(taskItem, {QStringLiteral("Result")});
                resultItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
                resultItem->setData(0, kTaskIdRole, task.id);
                applyTaskSectionAppearance(resultItem, true);

                auto* animationItem = new QTreeWidgetItem(resultItem, {QStringLiteral("时程动画")});
                animationItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                animationItem->setData(0, kTaskIdRole, task.id);
                animationItem->setData(0, kTaskPreviewKindRole, QStringLiteral("static_animation"));
                applyTaskSectionAppearance(animationItem);

                auto* curveItem = new QTreeWidgetItem(resultItem, {QStringLiteral("位移/内力时程曲线")});
                curveItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                curveItem->setData(0, kTaskIdRole, task.id);
                curveItem->setData(0, kTaskPreviewKindRole, QStringLiteral("static_response_curve"));
                applyTaskSectionAppearance(curveItem);

                addForceDisplacement(resultItem, task.id);
                addSlipHistory(resultItem, task);
                auto* kinematicCurveItem =
                    new QTreeWidgetItem(resultItem, {task.dynamicResult.motorHistory.empty()
                        ? QStringLiteral("速度/加速度时程曲线")
                        : (gt::ui::isEnglish()?QStringLiteral("Joint drives and dynamics"):QStringLiteral("关节驱动 / 速度 / 加速度时程曲线"))});
                kinematicCurveItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                kinematicCurveItem->setData(0, kTaskIdRole, task.id);
                kinematicCurveItem->setData(0, kTaskPreviewKindRole, QStringLiteral("dynamic_response_curve"));
                applyTaskSectionAppearance(kinematicCurveItem);

                // 位移/内力包络云图（全时程逐帧取最值）。分量包络保留
                // 绝对值最大时刻的符号，便于识别主导运动方向。
                auto* dispEnvGroup = addAnalysisResultGroupItem(
                    resultItem, task.id, QStringLiteral("位移包络云图"));
                addAnalysisPreviewItem(dispEnvGroup,
                                       task.id,
                                       QStringLiteral("总位移"),
                                       QStringLiteral("dynamic_envelope_displacement:total"));
                addAnalysisPreviewItem(dispEnvGroup,
                                       task.id,
                                       QStringLiteral("X 分量"),
                                       QStringLiteral("dynamic_envelope_displacement:x"));
                addAnalysisPreviewItem(dispEnvGroup,
                                       task.id,
                                       QStringLiteral("Y 分量"),
                                       QStringLiteral("dynamic_envelope_displacement:y"));
                addAnalysisPreviewItem(dispEnvGroup,
                                       task.id,
                                       QStringLiteral("Z 分量"),
                                       QStringLiteral("dynamic_envelope_displacement:z"));

                auto* forceEnvItem =
                    new QTreeWidgetItem(resultItem, {QStringLiteral("内力包络云图")});
                forceEnvItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                forceEnvItem->setData(0, kTaskIdRole, task.id);
                forceEnvItem->setData(0, kTaskPreviewKindRole, QStringLiteral("dynamic_envelope_force"));
                applyTaskSectionAppearance(forceEnvItem);

                // 最终态云图（末帧的变形 / 内力）。
                auto* dispFinalGroup = addAnalysisResultGroupItem(
                    resultItem, task.id, QStringLiteral("最终变形云图"));
                addAnalysisPreviewItem(dispFinalGroup,
                                       task.id,
                                       QStringLiteral("总位移"),
                                       QStringLiteral("dynamic_final_displacement:total"));
                addAnalysisPreviewItem(dispFinalGroup,
                                       task.id,
                                       QStringLiteral("X 分量"),
                                       QStringLiteral("dynamic_final_displacement:x"));
                addAnalysisPreviewItem(dispFinalGroup,
                                       task.id,
                                       QStringLiteral("Y 分量"),
                                       QStringLiteral("dynamic_final_displacement:y"));
                addAnalysisPreviewItem(dispFinalGroup,
                                       task.id,
                                       QStringLiteral("Z 分量"),
                                       QStringLiteral("dynamic_final_displacement:z"));

                auto* forceFinalItem =
                    new QTreeWidgetItem(resultItem, {QStringLiteral("最终内力云图")});
                forceFinalItem->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
                forceFinalItem->setData(0, kTaskIdRole, task.id);
                forceFinalItem->setData(0, kTaskPreviewKindRole, QStringLiteral("dynamic_final_force"));
                applyTaskSectionAppearance(forceFinalItem);
            } else if (task.hasResult) {
                const double residualNorm = gt::analysis::convergenceResidualRmsNorm(task.result);
                auto* summaryItem = new QTreeWidgetItem(
                    taskItem,
                    {QStringLiteral("RMS residual %1 | DOF %2 | Unknowns %3")
                         .arg(residualNorm, 0, 'e', 3)
                         .arg(task.result.dofNumber)
                         .arg(task.result.unknownNumber)});
                summaryItem->setFlags(summaryItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(summaryItem);
            }
        }
        taskTree_->expandToDepth(1);
        // Keep the drive charts visible without expanding thousands of step rows.
        for (auto* group : drivenResultGroups) group->setExpanded(true);
        taskTreeSignalBlocker.unblock();
        handleTaskTreeSelectionChanged();
        return;
    }

    if (currentDesignMode_ == TopologyMode) {
            ensureTopologyWorkflow();
    } else if (currentDesignMode_ == ParameterMode) {
            ensureParameterWorkflow();
    } else if (currentDesignMode_ == ShapeMode) {
            ensureShapeWorkflow();
    }
  
    const gt::design::ParameterDesignState& designState = currentDesignState();
      const QString workflowState = gt::design::aggregateWorkflowStatus(designState);
    const QString workflowTitle =
        currentDesignMode_ == TopologyMode ? QStringLiteral("Topology design")
        : currentDesignMode_ == ShapeMode ? QStringLiteral("Shape design")
                                          : QStringLiteral("Parameter design");
    auto* root = new QTreeWidgetItem(
        taskTree_,
        {singleColumnTaskLabel(workflowTitle, workflowState)});
    applyTaskItemStatusColor(root, workflowState, true);
  
    for (int taskIndex = 0; taskIndex < designState.tasks.size(); ++taskIndex) {
        const gt::design::ParameterDesignTask& task = designState.tasks[taskIndex];
                const QString taskItemText = compactDesignTaskLabel(task);
            auto* taskItem = new QTreeWidgetItem(
            root,
            {singleColumnTaskLabel(taskItemText, task.runtimeStatus)});
            taskItem->setData(0, kTaskItemKindRole, QStringLiteral("task"));
        taskItem->setData(0, kTaskIdRole, task.id);
        applyTaskItemStatusColor(taskItem, gt::design::normalizedTaskStatus(task.runtimeStatus));
    
        if (!task.runtimeMessage.trimmed().isEmpty()) {
            auto* msgItem = new QTreeWidgetItem(taskItem, {task.runtimeMessage});
            msgItem->setFlags(msgItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(msgItem);
        }
        if (task.hasInitialLagrangeResult) {
            auto* lagrangeSummaryItem = new QTreeWidgetItem(
                taskItem,
                {QStringLiteral("Initial guess | rank %1/%2 | rel residual %3 | norm %4")
                     .arg(task.initialLagrangeConstraintRank)
                     .arg(task.initialLagrangeConstraintCount)
                     .arg(task.initialLagrangeRelativeResidual, 0, 'e', 3)
                     .arg(task.initialLagrangeNorm, 0, 'e', 3)});
            lagrangeSummaryItem->setFlags(lagrangeSummaryItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(lagrangeSummaryItem);
        }
        if (task.hasTopologyFindingResult) {
            const auto& topology = task.topologyFindingResult;
            auto* topologySummaryItem = new QTreeWidgetItem(
                taskItem,
                {QCoreApplication::translate("CGCS", "候选 %1 | 结果 %2 根 | 自应力 %3 | 机构 %4 | 内力比 %5%7%6")
                     .arg(topology.initialCandidateCount)
                     .arg(topology.finalElementCount)
                     .arg(topology.finalSelfStressCount)
                     .arg(topology.finalMechanismCount)
                     .arg(topology.finalForceRatio, 0, 'f', 2)
                     .arg(topology.fixedStrutCount + topology.fixedCableCount > 0
                              ? QCoreApplication::translate("CGCS", " | 保留撑杆 %1、索 %2").arg(topology.fixedStrutCount).arg(topology.fixedCableCount)
                              : QString())
                     .arg(std::isfinite(topology.finalDirectionUniformity)
                              ? QCoreApplication::translate("CGCS", " | 方向均匀性 %1").arg(topology.finalDirectionUniformity, 0, 'f', 3)
                              : QString())});
            topologySummaryItem->setFlags(topologySummaryItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(topologySummaryItem);

            // Post-processing in the four stages of the search; each shows its layouts side by side.
            for (const auto stage : {gt::mainwindow_tasks::TopologyGalleryStage::GroundStructure,
                                     gt::mainwindow_tasks::TopologyGalleryStage::SparseLp,
                                     gt::mainwindow_tasks::TopologyGalleryStage::Prune,
                                     gt::mainwindow_tasks::TopologyGalleryStage::Milp}) {
                auto* stageItem = new QTreeWidgetItem(
                    taskItem,
                    {gt::mainwindow_tasks::topologyGallerySection(topology, stage).title});
                stageItem->setData(0, kTaskItemKindRole, QStringLiteral("task"));
                stageItem->setData(0, kTaskIdRole, task.id);
                stageItem->setData(0,
                                   kTaskPreviewKindRole,
                                   QStringLiteral("topology_stage_%1").arg(static_cast<int>(stage)));
                applyTaskSubsectionAppearance(stageItem, true);
            }
        }
        if (task.hasForceFindingResult) {
            auto* ffItem = new QTreeWidgetItem(
                taskItem,
                {QStringLiteral("Self-stress modes %1 | has mode %2")
                     .arg(task.forceFindingResult.nullity)
                     .arg(task.forceFindingResult.hasSelfStress ? QStringLiteral("yes") : QStringLiteral("no"))});
            ffItem->setFlags(ffItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(ffItem);

            const auto& forceFindingResult = task.forceFindingResult;
            auto* ffSummaryItem = new QTreeWidgetItem(
                taskItem,
                {QStringLiteral("Members %1 | Effective %2 | Rank %3 | Nullity %4 | Constraint rank %5")
                     .arg(forceFindingResult.memberCount)
                     .arg(forceFindingResult.effectiveMemberCount)
                     .arg(forceFindingResult.rank)
                     .arg(forceFindingResult.nullity)
                     .arg(forceFindingResult.constraintRank)});
            ffSummaryItem->setFlags(ffSummaryItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(ffSummaryItem);

            if ((currentDesignMode_ == ShapeMode || currentDesignMode_ == TopologyMode)
                && task.typeKey == QStringLiteral("forcefinding")) {
                if (task.forceFindingResult.hasSelfStress && task.forceFindingResult.nullity > 0) {
                    for (int modeIdx = 0; modeIdx < task.forceFindingResult.nullity; ++modeIdx) {
                        auto* modeItem = new QTreeWidgetItem(
                            taskItem,
                            {QStringLiteral("Mode %1").arg(modeIdx + 1)});
                        modeItem->setData(0, kTaskItemKindRole, QStringLiteral("task"));
                        modeItem->setData(0, kTaskIdRole, task.id);
                        modeItem->setData(0, kTaskPreviewKindRole, QStringLiteral("forcefinding_mode_%1").arg(modeIdx + 1));
                        applyTaskSectionAppearance(modeItem);
                    }
                } else {
                    auto* emptyItem = new QTreeWidgetItem(taskItem, {QStringLiteral("No self-stress mode")});
                    emptyItem->setFlags(emptyItem->flags() & ~Qt::ItemIsSelectable);
                    applyTaskNoteAppearance(emptyItem);
                }
            }
        }
        if (task.hasSelfStressOptimizationResult) {
            auto* optSummaryItem = new QTreeWidgetItem(
                taskItem,
                {QStringLiteral("Force opt | updated %1 | lambda norm %2")
                     .arg(task.selfStressOptimizationResult.updatedElementCount)
                     .arg(task.selfStressOptimizationResult.metrics.constraintForceNorm, 0, 'e', 3)});
            optSummaryItem->setFlags(optSummaryItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(optSummaryItem);

            auto* optForceItem = new QTreeWidgetItem(taskItem, {QStringLiteral("Force")});
            optForceItem->setData(0, kTaskItemKindRole, QStringLiteral("task"));
            optForceItem->setData(0, kTaskIdRole, task.id);
            optForceItem->setData(0, kTaskPreviewKindRole, QStringLiteral("applyprestress_force"));
            applyTaskSectionAppearance(optForceItem);

            auto* optConstraintItem = new QTreeWidgetItem(taskItem, {QStringLiteral("Lambda")});
            optConstraintItem->setData(0, kTaskItemKindRole, QStringLiteral("task"));
            optConstraintItem->setData(0, kTaskIdRole, task.id);
            optConstraintItem->setData(0, kTaskPreviewKindRole, QStringLiteral("applyprestress_constraint"));
            applyTaskSectionAppearance(optConstraintItem);
        }
        if (task.hasFormFindingResult) {
            auto* resultItem = new QTreeWidgetItem(
                taskItem,
                {safeFormFindingResultSummary(task.formFindingResult)});
            resultItem->setFlags(resultItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(resultItem);

            if (task.typeKey == QStringLiteral("formfinding")) {
                auto* resultRootItem = new QTreeWidgetItem(taskItem, {QStringLiteral("Result")});
                resultRootItem->setData(0, kTaskItemKindRole, QStringLiteral("result_group"));
                resultRootItem->setData(0, kTaskIdRole, task.id);
                applyTaskSectionAppearance(resultRootItem, true);

                auto* finalShapeItem = new QTreeWidgetItem(resultRootItem, {QStringLiteral("形态")});
                finalShapeItem->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                finalShapeItem->setData(0, kTaskIdRole, task.id);
                finalShapeItem->setData(0, kTaskPreviewKindRole, QStringLiteral("finalshape"));
                applyTaskSectionAppearance(finalShapeItem);

                QTreeWidgetItem* forceRoot = new QTreeWidgetItem(resultRootItem, {QStringLiteral("内力")});
                forceRoot->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                forceRoot->setData(0, kTaskIdRole, task.id);
                forceRoot->setData(0, kTaskPreviewKindRole, QStringLiteral("internalforce:axial"));
                applyTaskSectionAppearance(forceRoot);

                auto* axialItem = new QTreeWidgetItem(forceRoot, {QStringLiteral("轴力")});
                axialItem->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                axialItem->setData(0, kTaskIdRole, task.id);
                axialItem->setData(0, kTaskPreviewKindRole, QStringLiteral("internalforce:axial"));
                applyTaskSectionAppearance(axialItem);

                auto* stressItem = new QTreeWidgetItem(forceRoot, {QStringLiteral("应力")});
                stressItem->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                stressItem->setData(0, kTaskIdRole, task.id);
                stressItem->setData(0, kTaskPreviewKindRole, QStringLiteral("internalforce:stress"));
                applyTaskSectionAppearance(stressItem);

                if (!task.formFindingResult.tables.beamElementRecords.empty()
                    || !task.formFindingResult.beamEndMoments.empty()) {
                    auto* momentRoot = new QTreeWidgetItem(forceRoot, {QStringLiteral("梁端弯矩")});
                    momentRoot->setData(0, kTaskItemKindRole, QStringLiteral("result_group"));
                    momentRoot->setData(0, kTaskIdRole, task.id);
                    applyTaskSectionAppearance(momentRoot, true);

                    auto* myItem = new QTreeWidgetItem(momentRoot, {QStringLiteral("My 弯矩")});
                    myItem->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                    myItem->setData(0, kTaskIdRole, task.id);
                    myItem->setData(0, kTaskPreviewKindRole, QStringLiteral("internalforce:moment_y"));
                    applyTaskSectionAppearance(myItem);

                    auto* mzItem = new QTreeWidgetItem(momentRoot, {QStringLiteral("Mz 弯矩")});
                    mzItem->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                    mzItem->setData(0, kTaskIdRole, task.id);
                    mzItem->setData(0, kTaskPreviewKindRole, QStringLiteral("internalforce:moment_z"));
                    applyTaskSectionAppearance(mzItem);
                }
            }
        }
        if (task.hasStabilityResult) {
            auto* stabilitySummaryItem = new QTreeWidgetItem(
                taskItem,
                {QStringLiteral("Min eig %1 | Nullity %2 | %3 | %4")
                     .arg(task.stabilityResult.minStabilityEigenvalue, 0, 'e', 3)
                     .arg(task.stabilityResult.nullity)
                     .arg(task.stabilityResult.classification)
                     .arg(task.stabilityResult.eigenSolverUsed)});
            stabilitySummaryItem->setFlags(stabilitySummaryItem->flags() & ~Qt::ItemIsSelectable);
            applyTaskNoteAppearance(stabilitySummaryItem);

            const int eigenvalueCount =
                std::min(10, static_cast<int>(task.stabilityResult.stabilityEigenvalues.size()));
            if (eigenvalueCount > 0) {
                for (int valueIdx = 0; valueIdx < eigenvalueCount; ++valueIdx) {
                    auto* eigenItem = new QTreeWidgetItem(
                        taskItem,
                        {QStringLiteral("Eigen %1 | %2")
                             .arg(valueIdx + 1)
                             .arg(task.stabilityResult.stabilityEigenvalues(valueIdx), 0, 'e', 3)});
                    if (valueIdx < static_cast<int>(task.stabilityResult.deformedNodeTables.size())) {
                        eigenItem->setData(0, kTaskItemKindRole, QStringLiteral("preview"));
                        eigenItem->setData(0, kTaskIdRole, task.id);
                        eigenItem->setData(0,
                                           kTaskPreviewKindRole,
                                           QStringLiteral("stability_mode_%1").arg(valueIdx + 1));
                        applyTaskSectionAppearance(eigenItem);
                    } else {
                        eigenItem->setFlags(eigenItem->flags() & ~Qt::ItemIsSelectable);
                        applyTaskNoteAppearance(eigenItem);
                    }
                }
            } else {
                auto* emptyItem = new QTreeWidgetItem(taskItem, {QStringLiteral("No stability eigenvalue")});
                emptyItem->setFlags(emptyItem->flags() & ~Qt::ItemIsSelectable);
                applyTaskNoteAppearance(emptyItem);
            }
        }
    }

    taskTree_->expandToDepth(1);
      taskTreeSignalBlocker.unblock();
    handleTaskTreeSelectionChanged();
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
    if (watched == viewportHost_ && event
        && (event->type() == QEvent::DragEnter || event->type() == QEvent::Drop)) {
        auto* drop = static_cast<QDropEvent*>(event);
        const QString path = droppedModelPath(drop->mimeData());
        if (path.isEmpty() || !drop->possibleActions().testFlag(Qt::CopyAction)) {
            drop->ignore();
            return true;
        }
        drop->setDropAction(Qt::CopyAction);
        drop->accept();
        if (event->type() == QEvent::Drop) {
            // End the native drag session before showing a possible confirmation dialog.
            QTimer::singleShot(0, this, [this, path]() {
                if (prepareToOpenProject()) openModelFileInBackground(path);
            });
        }
        return true;
    }
    if (watched == viewportHost_ && event != nullptr && event->type() == QEvent::Resize) {
        updateViewportOverlayLayout();
    }

    if (event != nullptr && event->type() == QEvent::KeyPress) {
        auto* keyEvent = static_cast<QKeyEvent*>(event);
        QWidget* targetWidget = eventWidget(watched);
        if (watched == aiInputEdit_
            && (keyEvent->key() == Qt::Key_Return || keyEvent->key() == Qt::Key_Enter)
            && !keyEvent->modifiers().testFlag(Qt::ShiftModifier)
            && !keyEvent->modifiers().testFlag(Qt::ControlModifier)
            && !keyEvent->modifiers().testFlag(Qt::AltModifier)) {
            handleAiSendClicked();
            return true;
        }
        // 绘图区放置（创建节点、拾取阵列中心等）：焦点不在输入框时直接键入的坐标交给绘图区，
        // 不必先点对话框里的输入框（类似 AutoCAD 动态输入）。
        if (viewport_ != nullptr
            && viewport_->pickMode() == SceneViewportWidget::PickMode::Placement
            && !isEditableInputWidget(targetWidget)
            && QApplication::activeModalWidget() == nullptr
            && viewport_->handlePlacementKey(keyEvent)) {
            return true;
        }
        const bool managerDialogOpen =
            (constraintCreationManager_ != nullptr && constraintCreationManager_->isOpen())
            || (elementCreationManager_ != nullptr && elementCreationManager_->isOpen())
            || (loadCreationManager_ != nullptr && loadCreationManager_->isOpen())
            || (membraneCreationManager_ != nullptr && membraneCreationManager_->isOpen());
        const bool insideDialog = topLevelDialogForWidget(targetWidget) != nullptr;

        // 几何工作区：焦点在绘图区或工具条上时直接键入的字符交给命令行（AutoCAD 习惯，不必先点命令行）。
        if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr && !insideDialog
            && QApplication::activeModalWidget() == nullptr && geometryWorkbench_->commandInput() != nullptr) {
            QWidget* commandLine = geometryWorkbench_->commandInput();
            QWidget* focus = QApplication::focusWidget();
            const bool fromCanvas = focus == nullptr || focus == viewport_ || focus == viewportHost_ || focus == this
                                    || focus == centralRoot_ || qobject_cast<QToolButton*>(focus) != nullptr;
            if (watched != commandLine && fromCanvas
                && (viewport_ == nullptr || viewport_->pickMode() == SceneViewportWidget::PickMode::None)) {
                const QString text = keyEvent->text();
                const bool modifierCombo = (keyEvent->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)) != 0;
                const bool printable = !text.isEmpty() && text.at(0).isPrint() && !modifierCombo;
                const bool enter = keyEvent->key() == Qt::Key_Return || keyEvent->key() == Qt::Key_Enter;
                if (printable || enter) {
                    commandLine->setFocus();
                    QApplication::sendEvent(commandLine, keyEvent);
                    return true;
                }
                if (keyEvent->matches(QKeySequence::SelectAll) && geometryWorkbench_->handleKeyPress(keyEvent)) {
                    return true;
                }
            }
        }

        if (keyEvent->matches(QKeySequence::Save)) {
            if (!isEditableInputWidget(targetWidget)) {
                handleSaveProject();
                return true;
            }
        } else if (currentWorkspaceTab_ == GeometryTab
                   && (keyEvent->key() == Qt::Key_Delete || keyEvent->key() == Qt::Key_Backspace)) {
            if (keyEvent->key() == Qt::Key_Delete && !insideDialog && !isEditableInputWidget(targetWidget)
                && geometryWorkbench_ != nullptr && geometryWorkbench_->handleKeyPress(keyEvent)) {
                return true;
            }
        } else if (keyEvent->key() == Qt::Key_Delete || keyEvent->key() == Qt::Key_Backspace) {
            const bool taskTreeDelete =
                currentWorkspaceTab_ == DesignTab || currentWorkspaceTab_ == AnalysisTab;
            const bool hasModelDeleteSelection =
                !currentSelectedItemRefs().isEmpty()
                || !largeSelectedElementIds_.isEmpty()
                || !largeSelectedBeamElementIds_.isEmpty()
                || !largeSelectedConstraintIds_.isEmpty();
            if (!insideDialog
                && !isEditableInputWidget(targetWidget)
                && (taskTreeDelete || hasModelDeleteSelection)) {
                handleDeleteSelection();
                return true;
            }
        } else if (keyEvent->key() == Qt::Key_Escape) {
            // A nested modal dialog owns Esc. Closing a modelling panel here
            // can destroy its child dialog while that dialog is still in exec().
            if (QApplication::activeModalWidget() != nullptr) {
                return QMainWindow::eventFilter(watched, event);
            }
            if (formatBrushActive_) {
                deactivateFormatBrush();
                return true;
            }
            if (nodePlacementManager_ != nullptr && nodePlacementManager_->handleEscape()) {
                return true;
            }
            if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr && !insideDialog
                && watched != geometryWorkbench_->commandInput()
                && (viewport_ == nullptr || viewport_->pickMode() == SceneViewportWidget::PickMode::None)
                && geometryWorkbench_->handleKeyPress(keyEvent)) {
                return true;
            }
            if (subnodeEditManager_ != nullptr && subnodeEditManager_->handleEscape()) {
                return true;
            }
            if (axialSpringDialog_) {
                axialSpringDialog_->close();
                return true;
            }
            if (managerDialogOpen) {
                if (constraintCreationManager_ != nullptr) {
                    constraintCreationManager_->close();
                }
                if (elementCreationManager_ != nullptr) {
                    elementCreationManager_->close();
                }
                if (loadCreationManager_ != nullptr) {
                    loadCreationManager_->close();
                }
                if (membraneCreationManager_ != nullptr) {
                    membraneCreationManager_->close();
                }
                return true;
            }
            if (viewport_ != nullptr && viewport_->pickMode() != SceneViewportWidget::PickMode::None) {
                viewport_->endPickMode();
                clearStatusOverrideText();
                return true;
            }
            if (viewport_ != nullptr && viewport_->handleGalleryEscape()) {
                return true;
            }
            if (!insideDialog) {
                if (viewport_ != nullptr && viewport_->aiAnnotationCount() > 0) {
                    viewport_->clearAiAnnotations();
                    recordAiViewToolCall({QStringLiteral("view.clear_annotations"), {}});
                }
                if (modelTree_ != nullptr && modelTree_->selectionModel() != nullptr) {
                    syncingSelection_ = true;
                    modelTree_->selectionModel()->clearSelection();
                    modelTree_->selectionModel()->setCurrentIndex(QModelIndex(), QItemSelectionModel::NoUpdate);
                    syncingSelection_ = false;
                }
                clearViewportSelection();
                return true;
            }
        }
    }

    return QMainWindow::eventFilter(watched, event);
}

void MainWindow::mousePressEvent(QMouseEvent* event) {
    if (event == nullptr) {
        return;
    }
    if (event->button() == Qt::LeftButton && titleDragBar_ != nullptr) {
        const QPoint localPos = titleDragBar_->mapFrom(this, event->pos());
        if (titleDragBar_->rect().contains(localPos)) {
            QWidget* child = titleDragBar_->childAt(localPos);
            if (qobject_cast<QAbstractButton*>(child) == nullptr) {
                windowDragActive_ = true;
                windowDragOffset_ = event->globalPosition().toPoint() - frameGeometry().topLeft();
                event->accept();
                return;
            }
        }
    }
    QMainWindow::mousePressEvent(event);
}

void MainWindow::mouseMoveEvent(QMouseEvent* event) {
    if (event == nullptr) {
        return;
    }
    if (windowDragActive_ && (event->buttons() & Qt::LeftButton)) {
        if (isMaximized()) {
            const QRect maximizedFrame = frameGeometry();
            const double dragRatioX = maximizedFrame.width() > 0
                ? static_cast<double>(event->globalPosition().toPoint().x() - maximizedFrame.left()) /
                      static_cast<double>(maximizedFrame.width())
                : 0.5;
            const int dragY = titleDragBar_ != nullptr
                ? std::clamp(event->globalPosition().toPoint().y() - titleDragBar_->mapToGlobal(QPoint(0, 0)).y(),
                             0,
                             titleDragBar_->height())
                : 12;
            showNormal();
            const int restoredX = std::clamp(static_cast<int>(std::round(width() * dragRatioX)),
                                             80,
                                             std::max(80, width() - 80));
            windowDragOffset_ = QPoint(restoredX, std::max(1, dragY));
        }
        move(event->globalPosition().toPoint() - windowDragOffset_);
        event->accept();
        return;
    }
    QMainWindow::mouseMoveEvent(event);
}

void MainWindow::mouseReleaseEvent(QMouseEvent* event) {
    windowDragActive_ = false;
    QMainWindow::mouseReleaseEvent(event);
}

void MainWindow::closeEvent(QCloseEvent* event) {
    if (event == nullptr) {
        return;
    }
    if (constructionSimulationRunning()) {
        constructionSimulationDialog_->close();
        setStatusOverrideText(QCoreApplication::translate("CGCS", "正在停止施工过程计算，请等待安全退出后再关闭工程。"));
        event->ignore();
        return;
    }
    if (solveInProgress_) {
        requestBackgroundSolvesStop();
        if (solveMonitorDialog_ != nullptr) {
            solveMonitorDialog_->show();
            solveMonitorDialog_->raise();
            solveMonitorDialog_->activateWindow();
        } else if (!backgroundSolveJobs_.isEmpty()) {
            showBackgroundSolveMonitor();
        }
        setStatusOverrideText(QCoreApplication::translate("CGCS", "正在请求停止当前计算，请等待求解安全退出。"));
        event->ignore();
        return;
    }
    if (!projectDirty_) {
        event->accept();
        return;
    }

    QMessageBox prompt(this);
    prompt.setWindowTitle(QStringLiteral("Close Project"));
    prompt.setText(QStringLiteral("The current model has unsaved changes. Save before closing?"));
    prompt.setIcon(QMessageBox::Question);
    QPushButton* saveButton = prompt.addButton(QStringLiteral("Save"), QMessageBox::AcceptRole);
    QPushButton* discardButton = prompt.addButton(QStringLiteral("Discard"), QMessageBox::DestructiveRole);
    QPushButton* cancelButton = prompt.addButton(QStringLiteral("Cancel"), QMessageBox::RejectRole);
    prompt.exec();

    if (prompt.clickedButton() == saveButton) {
        if (handleSaveProject(), projectDirty_) {
            event->ignore();
            return;
        }
        event->accept();
        return;
    }
    if (prompt.clickedButton() == discardButton) {
        event->accept();
        return;
    }
    Q_UNUSED(cancelButton);
    event->ignore();
}

void MainWindow::handleWorkspaceTabChanged(int tabIndex) {
    if (tabIndex != ModellingTab) {
        if (axialSpringDialog_) axialSpringDialog_->close();
        if (formatBrushActive_) {
            deactivateFormatBrush(false);
        }
        if (constraintCreationManager_ != nullptr) {
            constraintCreationManager_->close();
        }
        if (elementCreationManager_ != nullptr) {
            elementCreationManager_->close();
        }
        if (membraneCreationManager_ != nullptr) {
            membraneCreationManager_->close();
        }
        if (loadCreationManager_ != nullptr) {
            loadCreationManager_->close();
        }
        if (nodePlacementManager_ != nullptr) {
            nodePlacementManager_->close();
        }
        if (subnodeEditManager_ != nullptr) {
            subnodeEditManager_->close();
        }
        if (viewport_ != nullptr && viewport_->pickMode() == SceneViewportWidget::PickMode::Measurement) {
            viewport_->endPickMode();
        }
    }
    currentWorkspaceTab_ = tabIndex;
    updateWorkspaceUi();
}

void MainWindow::handleUtilityAction() {
    QToolButton* button = qobject_cast<QToolButton*>(sender());
    if (button == nullptr) {
        return;
    }
    triggerUtilityAction(button->property("utilityAction").toString());
}

void MainWindow::handleInterfaceScaleSettings() {
    handleViewportStyleSettings();
}

void MainWindow::handleViewportStyleSettings() {
    if (auto* existing = findChild<QDialog*>(QStringLiteral("viewportStyleDialog")); existing && existing->isVisible()) {
        existing->raise();
        existing->activateWindow();
        return;
    }
    using Style = SceneViewportWidget::DisplayStyle;
    const Style original =
        viewport_ != nullptr ? viewport_->displayStyle() : loadViewportDisplayStyleSettings();
    const auto style = std::make_shared<Style>(original);
    const auto preview = [this, style] {
        if (viewport_) viewport_->setDisplayStyle(*style);
    };
    const QStringList interfaceScaleItems = {
        QStringLiteral("Auto"),
        QStringLiteral("100%"),
        QStringLiteral("110%"),
        QStringLiteral("125%"),
        QStringLiteral("150%"),
        QStringLiteral("175%"),
        QStringLiteral("200%")
    };
    QSettings settings;
    const QString savedInterfaceScale =
        settings.value(QStringLiteral("ui/interfaceScale"), QStringLiteral("auto")).toString().trimmed();


    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setObjectName(QStringLiteral("viewportStyleDialog"));
    dialog->setWindowTitle(QCoreApplication::translate("CGCS", "显示设置"));
    auto* rootLayout = new QVBoxLayout(dialog);
    rootLayout->setSizeConstraint(QLayout::SetFixedSize);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(12), gt::ui::dp(14), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* formLayout = new QFormLayout();
    formLayout->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    formLayout->setFormAlignment(Qt::AlignTop);
    formLayout->setHorizontalSpacing(gt::ui::dp(8));
    formLayout->setVerticalSpacing(gt::ui::dp(6));
    rootLayout->addLayout(formLayout);
    const int settingsFieldWidth = gt::ui::dp(148);

    auto* interfaceScaleCombo = new QComboBox(dialog);
    for (const QString& item : interfaceScaleItems) {
        const QString storedValue =
            item.compare(QStringLiteral("Auto"), Qt::CaseInsensitive) == 0 ? QStringLiteral("auto") : item;
        interfaceScaleCombo->addItem(item, storedValue);
    }
    interfaceScaleCombo->setFixedWidth(settingsFieldWidth);

    auto* backgroundModeCombo = new QComboBox(dialog);
    backgroundModeCombo->addItem(QCoreApplication::translate("CGCS", "渐变背景"),
                                 static_cast<int>(SceneViewportWidget::BackgroundMode::DefaultGradient));
    backgroundModeCombo->addItem(QCoreApplication::translate("CGCS", "纯色背景"),
                                 static_cast<int>(SceneViewportWidget::BackgroundMode::SolidColor));
    backgroundModeCombo->setFixedWidth(settingsFieldWidth);

    auto* backgroundColorButton = new QPushButton(dialog);
    auto* cableColorButton = new QPushButton(dialog);
    auto* rodColorButton = new QPushButton(dialog);
    auto* beamColorButton = new QPushButton(dialog);
    auto* rigidColorButton = new QPushButton(dialog);

    auto* cableWidthSpin = new QDoubleSpinBox(dialog);
    auto* rodWidthSpin = new QDoubleSpinBox(dialog);
    auto* beamWidthSpin = new QDoubleSpinBox(dialog);
    auto* rigidOpacitySpin = new QDoubleSpinBox(dialog);
    auto* nodeSizeModeCombo = new QComboBox(dialog);
    auto* nodeSizeSpin = new QDoubleSpinBox(dialog);

    const auto configureWidthSpin = [settingsFieldWidth](QDoubleSpinBox* spin, double minimum, double maximum) {
        if (spin == nullptr) {
            return;
        }
        spin->setDecimals(2);
        spin->setRange(minimum, maximum);
        spin->setSingleStep(0.2);
        spin->setButtonSymbols(QAbstractSpinBox::UpDownArrows);
        spin->setFixedWidth(settingsFieldWidth);
    };
    configureWidthSpin(cableWidthSpin, 0.1, 50.0);
    configureWidthSpin(rodWidthSpin, 0.1, 50.0);
    configureWidthSpin(beamWidthSpin, 0.1, 50.0);

    rigidOpacitySpin->setDecimals(1);
    rigidOpacitySpin->setRange(0.0, 100.0);
    rigidOpacitySpin->setSingleStep(5.0);
    rigidOpacitySpin->setSuffix(QStringLiteral("%"));
    rigidOpacitySpin->setButtonSymbols(QAbstractSpinBox::UpDownArrows);
    rigidOpacitySpin->setFixedWidth(settingsFieldWidth);

    auto* membraneSlider = new QSlider(Qt::Horizontal, dialog);
    membraneSlider->setRange(-1, 100);
    auto* membranePercent = new QSpinBox(dialog);
    membranePercent->setRange(-1, 100);
    membranePercent->setSuffix(QStringLiteral("%"));
    membranePercent->setSpecialValueText(QStringLiteral("自动"));
    membranePercent->setToolTip(QCoreApplication::translate("CGCS", "自动时沿用当前显示模式的膜面效果。0% 为全透明，100% 为不透明。"));
    auto* membraneRow = new QHBoxLayout();
    membraneRow->addWidget(membraneSlider);
    membraneRow->addWidget(membranePercent);
    connect(membraneSlider, &QSlider::valueChanged, membranePercent, &QSpinBox::setValue);
    connect(membranePercent, &QSpinBox::valueChanged, membraneSlider, &QSlider::setValue);

    nodeSizeModeCombo->addItem(QCoreApplication::translate("CGCS", "随缩放自适应"), true);
    nodeSizeModeCombo->addItem(QCoreApplication::translate("CGCS", "固定像素"), false);
    nodeSizeModeCombo->setFixedWidth(settingsFieldWidth);
    nodeSizeModeCombo->setToolTip(QCoreApplication::translate("CGCS", "自适应：节点及支座、荷载符号按节点间距随缩放变化，缩小看全局时一起变小，避免密集符号遮住构件。"));
    nodeSizeSpin->setDecimals(1);
    nodeSizeSpin->setRange(2.0, 30.0);
    nodeSizeSpin->setSingleStep(0.5);
    nodeSizeSpin->setSuffix(QStringLiteral(" px"));
    nodeSizeSpin->setButtonSymbols(QAbstractSpinBox::UpDownArrows);
    nodeSizeSpin->setFixedWidth(settingsFieldWidth);
    nodeSizeSpin->setToolTip(QCoreApplication::translate("CGCS", "节点直径；自适应模式下为放大时的最大直径。"));
    formLayout->addRow(QCoreApplication::translate("CGCS", "界面缩放"), interfaceScaleCombo);

    formLayout->addRow(QCoreApplication::translate("CGCS", "背景模式"), backgroundModeCombo);
    formLayout->addRow(QCoreApplication::translate("CGCS", "背景颜色"), backgroundColorButton);
    formLayout->addRow(QCoreApplication::translate("CGCS", "索颜色"), cableColorButton);
    formLayout->addRow(QCoreApplication::translate("CGCS", "索粗细"), cableWidthSpin);
    formLayout->addRow(QCoreApplication::translate("CGCS", "杆颜色"), rodColorButton);
    formLayout->addRow(QCoreApplication::translate("CGCS", "杆粗细"), rodWidthSpin);
    formLayout->addRow(QCoreApplication::translate("CGCS", "梁颜色"), beamColorButton);
    formLayout->addRow(QCoreApplication::translate("CGCS", "梁粗细"), beamWidthSpin);
    formLayout->addRow(QCoreApplication::translate("CGCS", "刚体颜色"), rigidColorButton);
    formLayout->addRow(QCoreApplication::translate("CGCS", "刚体不透明度"), rigidOpacitySpin);
    formLayout->addRow(QCoreApplication::translate("CGCS", "膜面不透明度"), membraneRow);
    formLayout->addRow(QCoreApplication::translate("CGCS", "节点尺寸"), nodeSizeModeCombo);
    formLayout->addRow(QCoreApplication::translate("CGCS", "节点大小"), nodeSizeSpin);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dialog);
    auto* restoreDefaultsButton = buttonBox->addButton(QCoreApplication::translate("CGCS", "恢复默认"), QDialogButtonBox::ResetRole);
    rootLayout->addWidget(buttonBox);
    restoreDefaultsButton->setText(QCoreApplication::translate("CGCS", "恢复默认"));

    auto updateColorButton = [settingsFieldWidth](QPushButton* button,
                                                  const QColor& color,
                                                  bool useDefault,
                                                  const QString& defaultText,
                                                  bool enabled) {
        if (button == nullptr) {
            return;
        }
        const QColor swatch = color.isValid() ? color : QColor(128, 128, 128);
        const QColor textColor = swatch.lightnessF() < 0.5f ? QColor(245, 247, 250) : QColor(24, 28, 32);
        button->setEnabled(enabled);
        button->setFixedWidth(settingsFieldWidth);
        button->setFixedHeight(gt::ui::dp(24));
        button->setText(useDefault ? defaultText : swatch.name(QColor::HexRgb).toUpper());
        button->setStyleSheet(QStringLiteral(
                                  "QPushButton {"
                                  " background:%1;"
                                  " color:%2;"
                                  " border:1px solid rgba(25,35,45,90);"
                                  " border-radius:4px;"
                                  " padding:2px 8px;"
                                  " text-align:left;"
                                  "}"
                                  "QPushButton:disabled {"
                                  " color:rgba(140,150,160,150);"
                                  " background:rgba(40,48,56,180);"
                                  "}")
                                  .arg(swatch.name(QColor::HexRgb),
                                       textColor.name(QColor::HexRgb)));
    };

    auto applyStyleToControls = [=](const QString& scale) {
        const QSignalBlocker blockMembraneSlider(membraneSlider);
        const QSignalBlocker blockMembranePercent(membranePercent);
        const int percent = style->membraneOpacity ? qRound(*style->membraneOpacity * 100.0) : -1;
        membraneSlider->setValue(percent);
        membranePercent->setValue(percent);
        const QSignalBlocker blockScale(interfaceScaleCombo);
        const QSignalBlocker blockBgMode(backgroundModeCombo);
        const QSignalBlocker blockCableWidth(cableWidthSpin);
        const QSignalBlocker blockRodWidth(rodWidthSpin);
        const QSignalBlocker blockBeamWidth(beamWidthSpin);
        const QSignalBlocker blockRigidOpacity(rigidOpacitySpin);
        const QSignalBlocker blockNodeSizeMode(nodeSizeModeCombo);
        const QSignalBlocker blockNodeSize(nodeSizeSpin);

        for (int idx = 0; idx < interfaceScaleCombo->count(); ++idx) {
            if (interfaceScaleCombo->itemData(idx).toString().trimmed().compare(scale.trimmed(),
                                                                                Qt::CaseInsensitive)
                == 0) {
                interfaceScaleCombo->setCurrentIndex(idx);
                break;
            }
        }
        backgroundModeCombo->setCurrentIndex(
            style->backgroundMode == SceneViewportWidget::BackgroundMode::SolidColor ? 1 : 0);
        cableWidthSpin->setValue(style->cableWidth);
        rodWidthSpin->setValue(style->rodWidth);
        beamWidthSpin->setValue(style->beamWidth);
        rigidOpacitySpin->setValue(std::clamp(style->rigidOpacity, 0.0, 1.0) * 100.0);
        nodeSizeModeCombo->setCurrentIndex(style->adaptiveNodeSize ? 0 : 1);
        nodeSizeSpin->setValue(style->nodeSize);

        const bool solidBackground =
            style->backgroundMode == SceneViewportWidget::BackgroundMode::SolidColor;
        updateColorButton(backgroundColorButton,
                          style->backgroundColor,
                          false,
                          QString(),
                          solidBackground);
        updateColorButton(cableColorButton,
                          style->useDefaultCableColor
                              ? SceneViewportWidget::defaultDisplayStyle().cableColor
                              : style->cableColor,
                          style->useDefaultCableColor,
                                  QStringLiteral("默认"),
                          true);
        updateColorButton(rodColorButton,
                          style->useDefaultRodColor
                              ? SceneViewportWidget::defaultDisplayStyle().rodColor
                              : style->rodColor,
                          style->useDefaultRodColor,
                                  QStringLiteral("默认"),
                          true);
        updateColorButton(beamColorButton,
                          style->useDefaultBeamColor
                              ? SceneViewportWidget::defaultDisplayStyle().beamColor
                              : style->beamColor,
                          style->useDefaultBeamColor,
                                  QStringLiteral("默认"),
                          true);
        updateColorButton(rigidColorButton,
                          style->useDefaultRigidColor
                              ? SceneViewportWidget::defaultDisplayStyle().rigidColor
                              : style->rigidColor,
                          style->useDefaultRigidColor,
                                  QStringLiteral("默认"),
                          true);
    };

    const auto refresh = [=] {
        applyStyleToControls(interfaceScaleCombo->currentData().toString());
        preview();
    };
    const auto bindColor = [=](QPushButton* button, QColor Style::* field, bool Style::* useDefault = nullptr) {
        connect(button, &QPushButton::clicked, dialog, [=] {
            Style& current = *style;
            const QColor oldColor = current.*field;
            const bool wasDefault = useDefault && current.*useDefault;
            QColorDialog picker(wasDefault ? Style{}.*field : oldColor, dialog);
            picker.setWindowTitle(QCoreApplication::translate("CGCS", "选择颜色"));
            picker.setOption(QColorDialog::ShowAlphaChannel);
            const auto updateColor = [&](const QColor& color) {
                current.*field = color;
                if (useDefault) current.*useDefault = false;
                refresh();
            };
            connect(&picker, &QColorDialog::currentColorChanged, &picker, updateColor);
            if (picker.exec() == QDialog::Accepted) {
                updateColor(picker.selectedColor());
            } else {
                current.*field = oldColor;
                if (useDefault) current.*useDefault = wasDefault;
                refresh();
            }
        });
    };
    bindColor(backgroundColorButton, &Style::backgroundColor);
    bindColor(cableColorButton, &Style::cableColor, &Style::useDefaultCableColor);
    bindColor(rodColorButton, &Style::rodColor, &Style::useDefaultRodColor);
    bindColor(beamColorButton, &Style::beamColor, &Style::useDefaultBeamColor);
    bindColor(rigidColorButton, &Style::rigidColor, &Style::useDefaultRigidColor);

    connect(backgroundModeCombo, &QComboBox::currentIndexChanged, dialog, [=] {
        style->backgroundMode = static_cast<SceneViewportWidget::BackgroundMode>(backgroundModeCombo->currentData().toInt());
        refresh();
    });
    const auto bindNumber = [=](QDoubleSpinBox* spin, double Style::* field, double divisor = 1.0) {
        connect(spin, &QDoubleSpinBox::valueChanged, dialog, [=](double value) {
            (*style).*field = value / divisor;
            preview();
        });
    };
    bindNumber(cableWidthSpin, &Style::cableWidth);
    bindNumber(rodWidthSpin, &Style::rodWidth);
    bindNumber(beamWidthSpin, &Style::beamWidth);
    bindNumber(rigidOpacitySpin, &Style::rigidOpacity, 100.0);
    bindNumber(nodeSizeSpin, &Style::nodeSize);
    connect(nodeSizeModeCombo, &QComboBox::currentIndexChanged, dialog, [=](int index) {
        style->adaptiveNodeSize = nodeSizeModeCombo->itemData(index).toBool();
        preview();
    });
    connect(membranePercent, &QSpinBox::valueChanged, dialog, [=](int percent) {
        style->membraneOpacity = percent < 0 ? std::nullopt : std::optional<double>(percent / 100.0);
        preview();
    });
    connect(restoreDefaultsButton, &QPushButton::clicked, dialog, [=] {
        *style = SceneViewportWidget::defaultDisplayStyle();
        applyStyleToControls(QStringLiteral("auto"));
        preview();
    });
    connect(buttonBox, &QDialogButtonBox::accepted, dialog, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
    connect(dialog, &QDialog::rejected, this, [this, original] {
        if (viewport_) viewport_->setDisplayStyle(original);
    });
    connect(dialog, &QDialog::accepted, this, [this, style, interfaceScaleCombo, savedInterfaceScale] {
        saveViewportDisplayStyleSettings(*style);
        const QString scale = interfaceScaleCombo->currentData().toString();
        if (scale.compare(savedInterfaceScale, Qt::CaseInsensitive) != 0) {
            QSettings().setValue(QStringLiteral("ui/interfaceScale"), scale);
            QMessageBox::information(this, QCoreApplication::translate("CGCS", "界面缩放"),
                                     QCoreApplication::translate("CGCS", "界面缩放设置已保存。请重启 CGCS 以保证界面尺寸一致。"));
        }
    });
    applyStyleToControls(savedInterfaceScale);
    dialog->adjustSize();
    gt::ui::placeDialogTopRight(dialog, this);
    dialog->show();
}

SceneViewportWidget::DisplayStyle MainWindow::loadViewportDisplayStyleSettings() const {
    SceneViewportWidget::DisplayStyle style = SceneViewportWidget::defaultDisplayStyle();
    QSettings settings;
    settings.beginGroup(QStringLiteral("viewport/displayStyle"));

    style.backgroundMode = static_cast<SceneViewportWidget::BackgroundMode>(
        settings.value(QStringLiteral("backgroundMode"), static_cast<int>(style.backgroundMode)).toInt());

    const QColor backgroundColor =
        settings.value(QStringLiteral("backgroundColor"), style.backgroundColor).value<QColor>();
    if (backgroundColor.isValid()) {
        style.backgroundColor = backgroundColor;
    }

    style.useDefaultCableColor =
        settings.value(QStringLiteral("useDefaultCableColor"), style.useDefaultCableColor).toBool();
    const QColor cableColor = settings.value(QStringLiteral("cableColor"), style.cableColor).value<QColor>();
    if (cableColor.isValid()) {
        style.cableColor = cableColor;
    }
    style.cableWidth = settings.value(QStringLiteral("cableWidth"), style.cableWidth).toDouble();

    style.useDefaultRodColor =
        settings.value(QStringLiteral("useDefaultRodColor"), style.useDefaultRodColor).toBool();
    const QColor rodColor = settings.value(QStringLiteral("rodColor"), style.rodColor).value<QColor>();
    if (rodColor.isValid()) {
        style.rodColor = rodColor;
    }
    style.rodWidth = settings.value(QStringLiteral("rodWidth"), style.rodWidth).toDouble();

    style.useDefaultBeamColor =
        settings.value(QStringLiteral("useDefaultBeamColor"), style.useDefaultBeamColor).toBool();
    const QColor beamColor = settings.value(QStringLiteral("beamColor"), style.beamColor).value<QColor>();
    if (beamColor.isValid()) {
        style.beamColor = beamColor;
    }
    style.beamWidth = settings.value(QStringLiteral("beamWidth"), style.beamWidth).toDouble();

    style.useDefaultRigidColor =
        settings.value(QStringLiteral("useDefaultRigidColor"), style.useDefaultRigidColor).toBool();
    const QColor rigidColor = settings.value(QStringLiteral("rigidColor"), style.rigidColor).value<QColor>();
    if (rigidColor.isValid()) {
        style.rigidColor = rigidColor;
    }
    bool validOpacity = false;
    const double opacity = settings.value(QStringLiteral("membraneOpacity")).toDouble(&validOpacity);
    if (validOpacity && opacity >= 0.0 && opacity <= 1.0) style.membraneOpacity = opacity;
    style.rigidOpacity = std::clamp(
        settings.value(QStringLiteral("rigidOpacity"), style.rigidOpacity).toDouble(), 0.0, 1.0);
    style.adaptiveNodeSize =
        settings.value(QStringLiteral("adaptiveNodeSize"), style.adaptiveNodeSize).toBool();
    style.nodeSize = std::clamp(
        settings.value(QStringLiteral("nodeSize"), style.nodeSize).toDouble(), 2.0, 30.0);

    settings.endGroup();

    style.cableWidth = std::max(0.1, style.cableWidth);
    style.rodWidth = std::max(0.1, style.rodWidth);
    style.beamWidth = std::max(0.1, style.beamWidth);
    return style;
}

void MainWindow::saveViewportDisplayStyleSettings(const SceneViewportWidget::DisplayStyle& style) const {
    QSettings settings;
    settings.beginGroup(QStringLiteral("viewport/displayStyle"));
    settings.setValue(QStringLiteral("backgroundMode"), static_cast<int>(style.backgroundMode));
    settings.setValue(QStringLiteral("backgroundColor"), style.backgroundColor);
    settings.setValue(QStringLiteral("useDefaultCableColor"), style.useDefaultCableColor);
    settings.setValue(QStringLiteral("cableColor"), style.cableColor);
    settings.setValue(QStringLiteral("cableWidth"), style.cableWidth);
    settings.setValue(QStringLiteral("useDefaultRodColor"), style.useDefaultRodColor);
    settings.setValue(QStringLiteral("rodColor"), style.rodColor);
    settings.setValue(QStringLiteral("rodWidth"), style.rodWidth);
    settings.setValue(QStringLiteral("useDefaultBeamColor"), style.useDefaultBeamColor);
    settings.setValue(QStringLiteral("beamColor"), style.beamColor);
    settings.setValue(QStringLiteral("beamWidth"), style.beamWidth);
    settings.setValue(QStringLiteral("useDefaultRigidColor"), style.useDefaultRigidColor);
    settings.setValue(QStringLiteral("rigidColor"), style.rigidColor);
    if (style.membraneOpacity) {
        settings.setValue(QStringLiteral("membraneOpacity"), *style.membraneOpacity);
    } else {
        settings.remove(QStringLiteral("membraneOpacity"));
    }
    settings.setValue(QStringLiteral("rigidOpacity"), std::clamp(style.rigidOpacity, 0.0, 1.0));
    settings.setValue(QStringLiteral("adaptiveNodeSize"), style.adaptiveNodeSize);
    settings.setValue(QStringLiteral("nodeSize"), style.nodeSize);
    settings.endGroup();
    settings.sync();
}

void MainWindow::applyViewportDisplayStyleSettings() {
    if (viewport_ == nullptr) {
        return;
    }
    viewport_->setDisplayStyle(loadViewportDisplayStyleSettings());
}

void MainWindow::handleListOutput() {
    QDialog dialog(this);
    dialog.setWindowTitle(QStringLiteral("List"));
    dialog.setMinimumWidth(gt::ui::dp(420));

    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "高级求解设置"));
    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(gt::ui::dp(18), gt::ui::dp(16), gt::ui::dp(18), gt::ui::dp(14));
    layout->setSpacing(gt::ui::dp(10));

    auto* title = new QLabel(QCoreApplication::translate("CGCS", "选择需要列出的结构信息"), &dialog);
    QFont titleFont = title->font();
    titleFont.setFamily(QStringLiteral("Microsoft YaHei"));
    titleFont.setPointSizeF(10.5 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(false);
    title->setFont(titleFont);
    layout->addWidget(title);

    auto* modelNodesCheck = new QCheckBox(QCoreApplication::translate("CGCS", "建模区：节点信息"), &dialog);
    auto* modelElementsCheck = new QCheckBox(QCoreApplication::translate("CGCS", "建模区：单元信息"), &dialog);
    auto* designNodesCheck = new QCheckBox(QCoreApplication::translate("CGCS", "设计区：节点坐标"), &dialog);
    auto* designElementsCheck = new QCheckBox(QCoreApplication::translate("CGCS", "设计区：单元内力"), &dialog);
    auto* analysisDisplacementsCheck = new QCheckBox(QCoreApplication::translate("CGCS", "求解区：节点三向位移"), &dialog);
    auto* analysisForcesCheck = new QCheckBox(QCoreApplication::translate("CGCS", "求解区：单元内力"), &dialog);
    auto* allStepsCheck = new QCheckBox(QCoreApplication::translate("CGCS", "多步结果按全部求解步列出"), &dialog);

    modelNodesCheck->setChecked(true);
    modelElementsCheck->setChecked(true);
    allStepsCheck->setChecked(true);

    const bool hasDesign = designedModel() != nullptr;
    const bool hasAnalysis = false
                             || std::any_of(analysisTaskState_.tasks.begin(),
                                            analysisTaskState_.tasks.end(),
                                            [](const gt::analysis::AnalysisTask& task) {
                                                return task.hasResult;
                                            });
    designNodesCheck->setEnabled(hasDesign);
    designElementsCheck->setEnabled(hasDesign);
    analysisDisplacementsCheck->setEnabled(hasAnalysis);
    analysisForcesCheck->setEnabled(hasAnalysis);
    allStepsCheck->setEnabled(hasAnalysis);

    for (QCheckBox* check : {
             modelNodesCheck,
             modelElementsCheck,
             designNodesCheck,
             designElementsCheck,
             analysisDisplacementsCheck,
             analysisForcesCheck,
             allStepsCheck}) {
        check->setFont(gt::ui::scaledFont(10.0));
        layout->addWidget(check);
    }

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "生成"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttons);

    gt::ui::localizeWidgetTree(&dialog);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    ListOptions options;
    options.modelNodes = modelNodesCheck->isChecked();
    options.modelElements = modelElementsCheck->isChecked();
    options.designNodeCoordinates = designNodesCheck->isChecked();
    options.designElementForces = designElementsCheck->isChecked();
    options.analysisNodeDisplacements = analysisDisplacementsCheck->isChecked();
    options.analysisElementForces = analysisForcesCheck->isChecked();
    options.analysisAllSteps = allStepsCheck->isChecked();

    const QString text = buildListOutputText(options);
    if (text.trimmed().isEmpty()) {
        QMessageBox::information(this,
                                 QStringLiteral("List"),
                                 QCoreApplication::translate("CGCS", "没有选择可列出的内容。"));
        return;
    }
    showListOutputText(text);
}

QString MainWindow::buildListOutputText(const ListOptions& options) const {
    QString text;
    QTextStream out(&text);
    out.setEncoding(QStringConverter::Utf8);

    const QString projectName = currentProjectPath_.isEmpty()
                ? QStringLiteral("cgcs_list.txt")
                                    : QFileInfo(currentProjectPath_).fileName();
    out << "CGCS List Output\n";
    out << "Project\t" << projectName << "\n";
    out << "Generated\t" << QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm:ss")) << "\n\n";

    auto appendSubnodeTable =
        [&out](const QString& title, const gt::model::GuiModel& model, bool includeActive) {
            out << "[" << title << "]\n";
            out << "SubnodeID\tOwnerID\tOwnerName\tSubnodeName";
            if (includeActive) {
                out << "\tActive";
            }
            out << "\tX\tY\tZ\n";
            for (const auto& node : model.generalizedNodes()) {
                for (const auto& subnode : node.subnodes) {
                    out << subnode.id << "\t"
                        << node.id << "\t"
                        << node.name << "\t"
                        << subnode.name;
                    if (includeActive) {
                        out << "\t" << (subnode.active ? "yes" : "no");
                    }
                    out << "\t" << listPoint(subnode.localCoord) << "\n";
                }
            }
            out << "\n";
        };

    auto appendElementTable =
        [&out](const QString& title,
               const gt::model::GuiModel& model,
               const gt::analysis::FormFindingResult* result) {
            out << "[" << title << "]\n";
            out << "ElementID\tName\tFamily\tType\tRole\tSectionKind\tSectionName\tSubnodes\tMeasureType\tMeasure\tReference\tStiffness\tForce\n";
            for (std::size_t idx = 0; idx < model.elements().size(); ++idx) {
                const auto& element = model.elements()[idx];
                const double force = result != nullptr
                                         ? elementForceForPreview(element, model, *result, idx)
                                         : elementForceForPreview(element,
                                                                  model,
                                                                  gt::analysis::FormFindingResult(),
                                                                  idx);
                QString reference;
                if (gt::model::isMembraneElement(element)) {
                    reference = QStringLiteral("%1,%2,%3")
                                    .arg(listNumber(element.referenceMetric[0]),
                                         listNumber(element.referenceMetric[1]),
                                         listNumber(element.referenceMetric[2]));
                } else {
                    reference = listNumber(element.restLength);
                }
                out << element.id << "\t"
                    << element.name << "\t"
                    << gt::model::normalizedElementFamily(element.family) << "\t"
                    << elementTypeText(element) << "\t"
                    << element.role << "\t"
                    << element.sectionLibraryKind << "\t"
                    << element.sectionName << "\t"
                    << listSubnodeIds(element.subnodeIds) << "\t"
                    << elementMeasureHeader(element) << "\t"
                    << listNumber(elementMeasureForList(model, element)) << "\t"
                    << reference << "\t"
                    << listNumber(element.stiffness) << "\t"
                    << listNumber(force) << "\n";
            }
            out << "\n";
        };

    auto appendBeamElementTable =
        [&out](const QString& title,
               const gt::model::GuiModel& model,
               const gt::analysis::FormFindingResult* result) {
            out << "[" << title << "]\n";
            out << "BeamElementID\tName\tSectionKind\tSectionName\tStartSubnodeID\tEndSubnodeID\tLength\tE\tA\tIy\tIz\tJ\tDensity\tPoissonRatio\tFormulation\tEnabled\tAxialForce\tStartMy\tEndMy\tStartMz\tEndMz\n";
            for (const gt::model::BeamElement& beam : model.beamElements()) {
                const gt::model::Subnode* start = model.findSubnode(beam.startSubnodeId);
                const gt::model::Subnode* end = model.findSubnode(beam.endSubnodeId);
                double length = std::numeric_limits<double>::quiet_NaN();
                if (start != nullptr && end != nullptr) {
                    length = (end->preciseLocalCoord - start->preciseLocalCoord).norm();
                }

                double axialForce = std::numeric_limits<double>::quiet_NaN();
                if (result != nullptr) {
                    tryResultBeamForceById(*result, &model, beam.id, &axialForce);
                }

                double startMy = std::numeric_limits<double>::quiet_NaN();
                double endMy = std::numeric_limits<double>::quiet_NaN();
                double startMz = std::numeric_limits<double>::quiet_NaN();
                double endMz = std::numeric_limits<double>::quiet_NaN();
                if (result != nullptr) {
                    tryBeamEndMomentsById(*result, beam.id, &startMy, &endMy, &startMz, &endMz);
                }

                out << beam.id << "\t"
                    << beam.name << "\t"
                    << beam.sectionLibraryKind << "\t"
                    << beam.sectionName << "\t"
                    << beam.startSubnodeId << "\t"
                    << beam.endSubnodeId << "\t"
                    << listNumber(length) << "\t"
                    << listNumber(beam.elasticModulus) << "\t"
                    << listNumber(beam.area) << "\t"
                    << listNumber(beam.inertiaY) << "\t"
                    << listNumber(beam.inertiaZ) << "\t"
                    << listNumber(beam.torsionConstant) << "\t"
                    << listNumber(beam.density) << "\t"
                    << listNumber(beam.poissonRatio) << "\t"
                    << beam.formulation << "\t"
                    << (beam.enabled ? "yes" : "no") << "\t"
                    << listNumber(axialForce) << "\t"
                    << listNumber(startMy) << "\t"
                    << listNumber(endMy) << "\t"
                    << listNumber(startMz) << "\t"
                    << listNumber(endMz) << "\n";
            }
            out << "\n";
        };

    auto appendDisplacementTable =
        [&out](const QString& title,
               const gt::model::GuiModel& model,
               const gt::model::GuiModel* referenceModel) {
            out << "[" << title << "]\n";
            if (referenceModel == nullptr) {
                out << "No reference design model is available.\n\n";
                return;
            }
            out << "SubnodeID\tOwnerID\tOwnerName\tUx\tUy\tUz\t|U|\n";
            for (const auto& node : model.generalizedNodes()) {
                for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
                    const auto& subnode = node.subnodes[idx];
                    const gt::model::Subnode* referenceSubnode =
                        matchingReferenceSubnodeForList(referenceModel, node, idx);
                    if (referenceSubnode == nullptr) {
                        continue;
                    }
                    const QVector3D displacement = subnode.localCoord - referenceSubnode->localCoord;
                    out << subnode.id << "\t"
                        << node.id << "\t"
                        << node.name << "\t"
                        << listPoint(displacement) << "\t"
                        << listNumber(displacement.length()) << "\n";
                }
            }
            out << "\n";
        };

    if (options.modelNodes) {
        appendSubnodeTable(QStringLiteral("MODEL NODES"), guiModel_, true);
    }
    if (options.modelElements) {
        appendElementTable(QStringLiteral("MODEL ELEMENTS"), guiModel_, nullptr);
        appendBeamElementTable(QStringLiteral("MODEL BEAM ELEMENTS"), guiModel_, nullptr);
    }

    const gt::model::GuiModel* designModel = designedModel();
    if (options.designNodeCoordinates || options.designElementForces) {
        if (designModel == nullptr) {
            out << "[DESIGN MODEL]\nNo designed model is available.\n\n";
        } else {
            if (options.designNodeCoordinates) {
                appendSubnodeTable(QStringLiteral("DESIGN NODE COORDINATES"), *designModel, false);
            }
            if (options.designElementForces) {
                appendElementTable(QStringLiteral("DESIGN ELEMENT FORCES"), *designModel, nullptr);
                appendBeamElementTable(QStringLiteral("DESIGN BEAM ELEMENT FORCES"), *designModel, nullptr);
            }
        }
    }

    auto staticReferenceModel = [this](const gt::analysis::AnalysisTask& task) -> const gt::model::GuiModel* {
        if (!task.staticResult.referenceModel.generalizedNodes().empty()) {
            return &task.staticResult.referenceModel;
        }
        return analysisBaselineModel();
    };
    auto drivenReferenceModel = [this](const gt::analysis::AnalysisTask& task) -> const gt::model::GuiModel* {
        if (!task.drivenResult.baseModel.generalizedNodes().empty()) {
            return &task.drivenResult.baseModel;
        }
        return analysisBaselineModel();
    };

    if (options.analysisNodeDisplacements || options.analysisElementForces) {
        bool anyAnalysis = false;
        for (const gt::analysis::AnalysisTask& task : analysisTaskState_.tasks) {
            if (!task.hasResult) {
                continue;
            }
            anyAnalysis = true;
            out << "[ANALYSIS TASK]\n";
            out << "TaskID\t" << task.id << "\n";
            out << "Name\t" << task.name << "\n";
            out << "Type\t" << task.typeKey << "\n\n";

            if (task.typeKey == QStringLiteral("static") && !task.staticResult.steps.empty()) {
                const int stepCount = static_cast<int>(task.staticResult.steps.size());
                const int startStep = options.analysisAllSteps ? 0 : stepCount - 1;
                const gt::model::GuiModel* referenceModel = staticReferenceModel(task);
                for (int stepIdx = startStep; stepIdx < stepCount; ++stepIdx) {
                    const auto& step = task.staticResult.steps[static_cast<std::size_t>(stepIdx)];
                    const gt::model::GuiModel* stepModel = previewModelForStaticStep(task, step);
                    if (stepModel == nullptr) {
                        continue;
                    }
                    const QString prefix = QStringLiteral("STATIC STEP %1").arg(step.index);
                    out << "[" << prefix << " SUMMARY]\n";
                    out << "LoadFactor\t" << listNumber(step.loadFactor) << "\n";
                    out << "ExitFlag\t" << step.exitFlag << "\n";
                    out << "RMSResidual\t" << listNumber(step.residualNorm) << "\n\n";
                    if (options.analysisNodeDisplacements) {
                        appendDisplacementTable(prefix + QStringLiteral(" NODE DISPLACEMENT"),
                                                *stepModel,
                                                referenceModel);
                    }
                    if (options.analysisElementForces) {
                        appendElementTable(prefix + QStringLiteral(" ELEMENT FORCES"),
                                           *stepModel,
                                           &step.formFindingResult);
                        appendBeamElementTable(prefix + QStringLiteral(" BEAM ELEMENT FORCES"),
                                               *stepModel,
                                               &step.formFindingResult);
                    }
                }
            } else if (task.typeKey == QStringLiteral("drivensimulation") && !task.drivenResult.steps.empty()) {
                std::vector<int> displayStepIndices;
                displayStepIndices.reserve(task.drivenResult.steps.size());
                for (int stepIdx = 0; stepIdx < static_cast<int>(task.drivenResult.steps.size()); ++stepIdx) {
                    const auto& step = task.drivenResult.steps[static_cast<std::size_t>(stepIdx)];
                    if (step.success || step.exitFlag > 0) {
                        displayStepIndices.push_back(stepIdx);
                    }
                }
                if (displayStepIndices.empty()) {
                    continue;
                }
                const int startDisplayStep = options.analysisAllSteps ? 0 : static_cast<int>(displayStepIndices.size()) - 1;
                const gt::model::GuiModel* referenceModel = drivenReferenceModel(task);
                for (int displayIdx = startDisplayStep; displayIdx < static_cast<int>(displayStepIndices.size()); ++displayIdx) {
                    const int stepIdx = displayStepIndices[static_cast<std::size_t>(displayIdx)];
                    const auto& step = task.drivenResult.steps[static_cast<std::size_t>(stepIdx)];
                    const gt::model::GuiModel* stepModel = previewModelForDrivenStep(task, step);
                    if (stepModel == nullptr) {
                        continue;
                    }
                    const QString prefix = QStringLiteral("DRIVEN STEP %1").arg(step.index);
                    out << "[" << prefix << " SUMMARY]\n";
                    out << "TargetLength\t" << listNumber(step.targetLength) << "\n";
                    out << "TargetDelta\t" << listNumber(step.targetDelta) << "\n";
                    out << "ExitFlag\t" << step.exitFlag << "\n";
                    out << "RMSResidual\t" << listNumber(step.residualNorm) << "\n\n";
                    if (options.analysisNodeDisplacements) {
                        appendDisplacementTable(prefix + QStringLiteral(" NODE DISPLACEMENT"),
                                                *stepModel,
                                                referenceModel);
                    }
                    if (options.analysisElementForces) {
                        appendElementTable(prefix + QStringLiteral(" ELEMENT FORCES"),
                                           *stepModel,
                                           &step.formFindingResult);
                        appendBeamElementTable(prefix + QStringLiteral(" BEAM ELEMENT FORCES"),
                                               *stepModel,
                                               &step.formFindingResult);
                    }
                }
            } else {
                const gt::model::GuiModel* referenceModel = analysisBaselineModel();
                if (options.analysisNodeDisplacements) {
                    appendDisplacementTable(QStringLiteral("ANALYSIS NODE DISPLACEMENT"),
                                            task.resultModel,
                                            referenceModel);
                }
                if (options.analysisElementForces) {
                    appendElementTable(QStringLiteral("ANALYSIS ELEMENT FORCES"),
                                       task.resultModel,
                                       &task.result);
                    appendBeamElementTable(QStringLiteral("ANALYSIS BEAM ELEMENT FORCES"),
                                           task.resultModel,
                                           &task.result);
                }
            }
        }
        if (!anyAnalysis) {
            out << "[ANALYSIS]\nNo analysis result is available.\n\n";
        }
    }

    return text;
}

void MainWindow::showListOutputText(const QString& text) {
    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(QStringLiteral("List Output"));
    dialog->resize(gt::ui::dp(860), gt::ui::dp(620));

    auto* layout = new QVBoxLayout(dialog);
    layout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12));
    layout->setSpacing(gt::ui::dp(8));

    auto* editor = new QPlainTextEdit(dialog);
    editor->setReadOnly(true);
    editor->setPlainText(text);
    editor->setLineWrapMode(QPlainTextEdit::NoWrap);
    QFont monoFont(QStringLiteral("Consolas"));
    monoFont.setPointSizeF(9.5 * gt::ui::UiScale::instance().fontScale());
    editor->setFont(monoFont);
    layout->addWidget(editor, 1);

    auto* buttonRow = new QHBoxLayout();
    buttonRow->addStretch(1);
    auto* exportButton = new QPushButton(QCoreApplication::translate("CGCS", "导出 TXT"), dialog);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "鍏抽棴"), dialog);
    buttonRow->addWidget(exportButton);
    buttonRow->addWidget(closeButton);
    layout->addLayout(buttonRow);

    connect(closeButton, &QPushButton::clicked, dialog, &QDialog::accept);
    connect(exportButton, &QPushButton::clicked, this, [this, dialog, text]() {
        const QString defaultPath =
            currentProjectPath_.isEmpty()
            ? QStringLiteral("project.cgcs")
                : QFileInfo(currentProjectPath_).absoluteDir().filePath(
                      QFileInfo(currentProjectPath_).completeBaseName() + QStringLiteral("_list.txt"));
        QString filePath = QFileDialog::getSaveFileName(dialog,
                                                        QStringLiteral("Export List"),
                                                        defaultPath,
                                                        QStringLiteral("Text Files (*.txt);;All Files (*.*)"));
        if (filePath.isEmpty()) {
            return;
        }
        if (!filePath.endsWith(QStringLiteral(".txt"), Qt::CaseInsensitive)) {
            filePath += QStringLiteral(".txt");
        }
        QFile file(filePath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            QMessageBox::critical(dialog,
                                  QStringLiteral("Export List"),
                                  QStringLiteral("Failed to write file: %1").arg(file.errorString()));
            return;
        }
        QTextStream stream(&file);
        stream.setEncoding(QStringConverter::Utf8);
        stream << text;
        file.close();
        setStatusOverrideText(QStringLiteral("List exported: %1").arg(QFileInfo(filePath).fileName()));
    });

    gt::ui::localizeWidgetTree(dialog);
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
}

MainWindow::~MainWindow() {
    delete globalStabilityWindow_.data();
  
    blockSignals(true);
    // A running background Open stops at its next progress step; QCoreApplication joins the pool.
    cancelBackgroundModelOpen();
    disposeConstructionSimulation();
    disposeStructuralOptimization();

    if (qApp != nullptr) {
        qApp->removeEventFilter(this);
        }
    if (viewportHost_ != nullptr) {
        viewportHost_->removeEventFilter(this);
        }

    stopDrivenAnimation();
    if (viewportAnimationTimer_ != nullptr) {
        viewportAnimationTimer_->stop();
        QObject::disconnect(viewportAnimationTimer_, nullptr, this, nullptr);
        }

    if (taskTree_ != nullptr) {
        QObject::disconnect(taskTree_, nullptr, this, nullptr);
        taskTree_->clearSelection();
        taskTree_->clear();
        }

    if (modelTree_ != nullptr) {
        QObject::disconnect(modelTree_, nullptr, this, nullptr);
        if (modelTree_->selectionModel() != nullptr) {
            QObject::disconnect(modelTree_->selectionModel(), nullptr, this, nullptr);
            modelTree_->selectionModel()->clearSelection();
            modelTree_->selectionModel()->setCurrentIndex(QModelIndex(), QItemSelectionModel::NoUpdate);
        }
        modelTree_->setModel(nullptr);
        }

    if (viewport_ != nullptr) {
        QObject::disconnect(viewport_, nullptr, this, nullptr);
        viewport_->endPickMode();
        viewport_->setHighlightedOwnerIds({});
        viewport_->setGuiModel(nullptr);
        viewport_->setProjectionAnchorModel(nullptr);
        viewport_->setReferenceModel(nullptr);
        viewport_->setSelectedSubnodeIds({});
        viewport_->setDisplaySelection({}, {}, {}, {});
        viewport_->setConstraintPreview({}, {});
        viewport_->setPreviewTexts({});
        viewport_->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
        viewport_->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
        viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
        viewport_->setOperationHint(QString());
        }

    transientPreviewModel_.reset();
  
    if (drivenResponseCurveDialog_ != nullptr) {
        drivenResponseCurveDialog_->hide();
        drivenResponseCurveDialog_.reset();
        }
    if (solveMonitorDialog_ != nullptr) {
        solveMonitorDialog_->hide();
        solveMonitorDialog_.reset();
        }

    if (constraintCreationManager_ != nullptr) {
        delete constraintCreationManager_;
        constraintCreationManager_ = nullptr;
        }
    if (elementCreationManager_ != nullptr) {
        delete elementCreationManager_;
        elementCreationManager_ = nullptr;
        }
    if (loadCreationManager_ != nullptr) {
        delete loadCreationManager_;
        loadCreationManager_ = nullptr;
        }
    if (membraneCreationManager_ != nullptr) {
        delete membraneCreationManager_;
        membraneCreationManager_ = nullptr;
        }
    if (nodePlacementManager_ != nullptr) {
        delete nodePlacementManager_;
        nodePlacementManager_ = nullptr;
    }
    if (viewport_ != nullptr) {
        viewport_->setGeometryLayer(nullptr);
    }
    delete geometryWorkbench_;
    geometryWorkbench_ = nullptr;
    delete geometryLayer_;
    geometryLayer_ = nullptr;
    if (subnodeEditManager_ != nullptr) {
        delete subnodeEditManager_;
        subnodeEditManager_ = nullptr;
    }

    if (modelTreeModel_ != nullptr) {
        modelTreeModel_->setGuiModel(nullptr);
        delete modelTreeModel_;
        modelTreeModel_ = nullptr;
        }

    if (QWidget* central = takeCentralWidget()) {
        centralRoot_ = nullptr;
        delete central;
        } else {
        centralRoot_ = nullptr;
    }

    viewport_ = nullptr;
    viewportHost_ = nullptr;
    modelTree_ = nullptr;
    taskTree_ = nullptr;
    statusIconLabel_ = nullptr;
    statusTextLabel_ = nullptr;
    backgroundSolveStatusBtn_ = nullptr;
    membraneProgressBar_ = nullptr;
    membraneCancelBtn_ = nullptr;
    modelOpenProgressBar_ = nullptr;
    modelOpenCancelBtn_ = nullptr;
    viewportAnimationPanel_ = nullptr;
    viewportAnimationSpeedCombo_ = nullptr;
    viewportAnimationLabel_ = nullptr;
    viewportMetaLabel_ = nullptr;
    viewportAnimationSlider_ = nullptr;
    viewportAnimationPlayButton_ = nullptr;
    viewportAnimationResultCombo_ = nullptr;
    viewportAnimationScaleCombo_ = nullptr;
    viewportViewCube_ = nullptr;
    viewportViewToolRail_ = nullptr;
    viewportActualSectionButton_ = nullptr;
  }

SolveMonitorDialog* MainWindow::ensureSolveMonitorDialog() {
    if (solveMonitorDialog_ == nullptr) {
        solveMonitorDialog_ = std::make_unique<SolveMonitorDialog>(this);
        connect(solveMonitorDialog_.get(),
                &SolveMonitorDialog::stopRequestedByUser,
                this,
                &MainWindow::handleSolveMonitorStopRequested);
    }
    return solveMonitorDialog_.get();
}

void MainWindow::beginSolveMonitorSession(const QString& title,
                                          const QString& statusText,
                                          const QString& summaryText,
                                          const QString& xLabel,
                                          const QString& yLabel,
                                          bool logScale,
                                          bool multiSeries) {
    solveStopRequested_.store(false);
    solveInProgress_ = true;
    updateTopSolverControls();
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();
    if (monitor == nullptr) {
        return;
    }
    monitor->resetMonitor();
    monitor->setCloseStopsRunning(true);
    monitor->setMonitorTitle(title);
    monitor->configurePlot(xLabel, yLabel, logScale, multiSeries);
    monitor->setStatusText(statusText);
    monitor->setSummaryText(summaryText);
    monitor->setTaskRunning(true);
    monitor->show();
    monitor->raise();
    monitor->activateWindow();
    QCoreApplication::processEvents();
}

void MainWindow::finishSolveMonitorSession(const QString& statusText,
                                           const QString& summaryText) {
    solveInProgress_ = false;
    solveStopRequested_.store(false);
    updateTopSolverControls();
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();
    if (monitor == nullptr) {
        return;
    }
    monitor->setTaskRunning(false);
    monitor->setStatusText(statusText);
    monitor->setSummaryText(summaryText);
    QCoreApplication::processEvents();
}

void MainWindow::handleBackgroundSolveProgress(int jobId,
                                               const QString& statusText,
                                               const QString& summaryText,
                                               int stepIndex,
                                               int totalSteps,
                                               double xValue,
                                               double yValue,
                                               bool hasPoint,
                                               bool resetCurveBeforePoint,
                                               double rightYValue) {
    auto findJob = [this](int targetJobId) -> BackgroundSolveJobUi* {
        for (BackgroundSolveJobUi& job : backgroundSolveJobs_) {
            if (job.jobId == targetJobId) {
                return &job;
            }
        }
        return nullptr;
    };
    for (BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.jobId != jobId) {
            continue;
        }
        if (!statusText.trimmed().isEmpty()) {
            job.statusText = statusText;
        }
        if (!summaryText.trimmed().isEmpty()) {
            job.summaryText = summaryText;
        }
        // 整体稳定分析的 stepIndex<=0 是求解器残差，不能写进荷载–位移曲线，也不能清空它。
        const bool convergenceSample =
            job.jobKind == QStringLiteral("analysis_globalstability") && stepIndex <= 0;
        if (resetCurveBeforePoint && !convergenceSample) {
            job.points.clear();
        }
        if (hasPoint && !convergenceSample) {
            BackgroundCurvePoint point;
            point.stepIndex = stepIndex;
            point.totalSteps = totalSteps;
            point.x = xValue;
            point.y = yValue;
            point.rightY = rightYValue;
            job.points.push_back(point);
        }
        if (job.jobKind == QStringLiteral("analysis_globalstability")) {
            if (convergenceSample && globalStabilityWindow_) {
                globalStabilityWindow_->showSolverConvergence(job.statusText,
                                                              job.summaryText,
                                                              xValue,
                                                              yValue,
                                                              resetCurveBeforePoint,
                                                              hasPoint);
            }
            updateGlobalStabilityProgress();
            break;
        }
        const int previousActiveJobId = activeBackgroundSolveMonitorJobId_;
        if (hasPoint || resetCurveBeforePoint) {
            BackgroundSolveJobUi* activeJob = findJob(activeBackgroundSolveMonitorJobId_);
            const bool activeWaiting = activeJob != nullptr
                && activeJob->running
                && activeJob->statusText.contains(QStringLiteral("等待后台求解队列"));
            const bool activeHasCurve = activeJob != nullptr && !activeJob->points.isEmpty();
            if (activeJob == nullptr
                || activeJob == &job
                || !activeJob->running
                || activeWaiting
                || !activeHasCurve) {
                activeBackgroundSolveMonitorJobId_ = jobId;
            }
        }
        if (solveMonitorDialog_ != nullptr
            && activeBackgroundSolveMonitorJobId_ == jobId) {
            const bool switchedMonitorJob = previousActiveJobId != jobId;
            if (switchedMonitorJob) {
                job.monitorOpened = true;
                solveMonitorDialog_->clearStopRequested();
                solveMonitorDialog_->setCloseStopsRunning(false);
                solveMonitorDialog_->setMonitorTitle(job.monitorTitle.trimmed().isEmpty()
                                                         ? QCoreApplication::translate("CGCS", "后台求解 | %1").arg(job.taskName)
                                                         : job.monitorTitle);
                configureBackgroundMonitorPlot(solveMonitorDialog_.get(),
                                               job.xLabel,
                                               job.yLabel,
                                               job.rightYLabel,
                                               job.logScale,
                                               job.multiSeries);
            }
            solveMonitorDialog_->setStatusText(job.statusText);
            solveMonitorDialog_->setSummaryText(job.summaryText);
            const bool dualAxis = !job.rightYLabel.isEmpty();
            if (switchedMonitorJob) {
                for (const BackgroundCurvePoint& point : job.points) {
                    appendBackgroundMonitorPoint(solveMonitorDialog_.get(),
                                                 dualAxis,
                                                 point.stepIndex,
                                                 point.totalSteps,
                                                 point.x,
                                                 point.y,
                                                 point.rightY);
                }
            } else if (resetCurveBeforePoint) {
                solveMonitorDialog_->clearCurrentStepSeries(job.xLabel, job.yLabel, job.logScale);
            }
            if (!switchedMonitorJob && hasPoint) {
                appendBackgroundMonitorPoint(solveMonitorDialog_.get(),
                                             dualAxis,
                                             stepIndex,
                                             totalSteps,
                                             xValue,
                                             yValue,
                                             rightYValue);
            }
            solveMonitorDialog_->setTaskRunning(job.running);
            if (job.monitorOpened
                && solveMonitorDialog_->stopRequested()
                && job.stopRequested != nullptr) {
                job.stopRequested->store(true);
            }
        }
        break;
    }
    updateBackgroundSolveStatusButton();
}

void MainWindow::showBackgroundSolveMonitor() {
    if (sectionOptimizationRunning_
        && !sectionOptimizationMonitorDialog_.isNull()) {
        showSectionOptimizationMonitor();
        return;
    }
    if (backgroundSolveJobs_.isEmpty()) {
        return;
    }
    int chosenJobId = activeBackgroundSolveMonitorJobId_;
    auto findJob = [this](int jobId) -> BackgroundSolveJobUi* {
        for (BackgroundSolveJobUi& job : backgroundSolveJobs_) {
            if (job.jobId == jobId) {
                return &job;
            }
        }
        return nullptr;
    };
    auto isWaitingJob = [](const BackgroundSolveJobUi* job) -> bool {
        return job != nullptr
            && job->running
            && job->statusText.contains(QStringLiteral("等待后台求解队列"));
    };
    auto hasCurve = [](const BackgroundSolveJobUi* job) -> bool {
        return job != nullptr && !job->points.isEmpty();
    };
    BackgroundSolveJobUi* activeJob = findJob(chosenJobId);
    BackgroundSolveJobUi* job = nullptr;
    if (activeJob != nullptr && activeJob->running && hasCurve(activeJob)) {
        job = activeJob;
    }
    if (job == nullptr) {
        for (BackgroundSolveJobUi& candidate : backgroundSolveJobs_) {
            if (candidate.running && hasCurve(&candidate)) {
                job = &candidate;
                break;
            }
        }
    }
    if (job == nullptr && activeJob != nullptr && activeJob->running && !isWaitingJob(activeJob)) {
        job = activeJob;
    }
    if (job == nullptr) {
        for (BackgroundSolveJobUi& candidate : backgroundSolveJobs_) {
            if (candidate.running && !isWaitingJob(&candidate)) {
                job = &candidate;
                break;
            }
        }
    }
    if (job == nullptr && activeJob != nullptr && activeJob->running) {
        job = activeJob;
    }
    if (job == nullptr) {
        for (BackgroundSolveJobUi& candidate : backgroundSolveJobs_) {
            if (candidate.running) {
                job = &candidate;
                break;
            }
        }
    }
    if (job == nullptr && activeJob != nullptr && hasCurve(activeJob)) {
        job = activeJob;
    }
    if (job == nullptr) {
        for (BackgroundSolveJobUi& candidate : backgroundSolveJobs_) {
            if (hasCurve(&candidate)) {
                job = &candidate;
                break;
            }
        }
    }
    if (job == nullptr) {
        job = &backgroundSolveJobs_.back();
    }
    if (job->jobKind == QStringLiteral("analysis_globalstability")) {
        openGlobalStabilityTool(job->taskId);
        return;
    }
    activeBackgroundSolveMonitorJobId_ = job->jobId;
    job->monitorOpened = true;

    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();
    if (monitor == nullptr) {
        return;
    }
    monitor->resetMonitor();
    monitor->setCloseStopsRunning(false);
    monitor->setMonitorTitle(job->monitorTitle.trimmed().isEmpty()
                                 ? QCoreApplication::translate("CGCS", "后台求解 | %1").arg(job->taskName)
                                 : job->monitorTitle);
    configureBackgroundMonitorPlot(monitor, job->xLabel, job->yLabel, job->rightYLabel, job->logScale, job->multiSeries);
    monitor->setStatusText(job->statusText);
    monitor->setSummaryText(job->summaryText);
    for (const BackgroundCurvePoint& point : job->points) {
        appendBackgroundMonitorPoint(monitor,
                                     !job->rightYLabel.isEmpty(),
                                     point.stepIndex,
                                     point.totalSteps,
                                     point.x,
                                     point.y,
                                     point.rightY);
    }
    monitor->setTaskRunning(job->running);
    monitor->show();
    monitor->raise();
    monitor->activateWindow();
}

void MainWindow::showSectionOptimizationMonitor() {
    if (sectionOptimizationMonitorDialog_.isNull()) {
        return;
    }
    sectionOptimizationMonitorDialog_->show();
    sectionOptimizationMonitorDialog_->raise();
    sectionOptimizationMonitorDialog_->activateWindow();
}


void MainWindow::updateBackgroundSolveStatusButton() {
    if (backgroundSolveStatusBtn_ == nullptr) {
        return;
    }
    const bool sectionOptimizationActive =
        sectionOptimizationRunning_ && !sectionOptimizationMonitorDialog_.isNull();
    if (backgroundSolveJobs_.isEmpty() && !sectionOptimizationActive) {
        backgroundSolveStatusBtn_->setVisible(false);
        if (statusTextLabel_ != nullptr) {
            statusTextLabel_->setVisible(true);
        }
        if (statusIconLabel_ != nullptr) {
            statusIconLabel_->setVisible(true);
            statusIconLabel_->setText(QCoreApplication::translate("CGCS", "● 就绪"));
            statusIconLabel_->setStyleSheet(QString());
        }
        solveInProgress_ = false;
        updateTopSolverControls();
        return;
    }

    int backgroundRunningCount = 0;
    const BackgroundSolveJobUi* featuredJob = nullptr;
    const BackgroundSolveJobUi* activeJob = nullptr;
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.jobId == activeBackgroundSolveMonitorJobId_) {
            activeJob = &job;
        }
        if (job.running) {
            ++backgroundRunningCount;
        }
        if (featuredJob == nullptr) {
            featuredJob = &job;
        }
    }
    auto isWaitingJob = [](const BackgroundSolveJobUi* job) -> bool {
        return job != nullptr
            && job->running
            && job->statusText.contains(QStringLiteral("等待后台求解队列"));
    };
    auto hasCurve = [](const BackgroundSolveJobUi* job) -> bool {
        return job != nullptr && !job->points.isEmpty();
    };
    if (backgroundRunningCount > 0) {
        featuredJob = nullptr;
        if (activeJob != nullptr && activeJob->running && hasCurve(activeJob)) {
            featuredJob = activeJob;
        }
        if (featuredJob == nullptr) {
            for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
                if (job.running && hasCurve(&job)) {
                    featuredJob = &job;
                    break;
                }
            }
        }
        if (featuredJob == nullptr && activeJob != nullptr && activeJob->running && !isWaitingJob(activeJob)) {
            featuredJob = activeJob;
        }
        if (featuredJob == nullptr) {
            for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
                if (job.running && !isWaitingJob(&job)) {
                    featuredJob = &job;
                    break;
                }
            }
        }
        if (featuredJob == nullptr && activeJob != nullptr && activeJob->running) {
            featuredJob = activeJob;
        }
        if (featuredJob == nullptr) {
            for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
                if (job.running) {
                    featuredJob = &job;
                    break;
                }
            }
        }
    }

    const int runningCount = backgroundRunningCount + (sectionOptimizationActive ? 1 : 0);
    if (runningCount > 0) {
        const QString taskName = featuredJob != nullptr ? featuredJob->taskName : QStringLiteral("-");
        const QString status = featuredJob != nullptr ? featuredJob->statusText.simplified() : QString();
        const QString summary = featuredJob != nullptr ? featuredJob->summaryText.simplified() : QString();
        const QString statusDetail =
            sectionOptimizationActive
                ? QStringLiteral("%1 | %2")
                      .arg(runningCount > 1
                               ? QCoreApplication::translate("CGCS", "%1个任务，满应力截面选配").arg(runningCount)
                               : QStringLiteral("满应力截面选配"))
                      .arg(sectionOptimizationStatusText_.trimmed().isEmpty()
                               ? QStringLiteral("运行中")
                               : sectionOptimizationStatusText_.simplified())
                : QStringLiteral("%1 | %2 | %3")
                      .arg(runningCount > 1
                               ? QCoreApplication::translate("CGCS", "%1个任务").arg(runningCount)
                               : taskName)
                      .arg(status.isEmpty() ? QStringLiteral("运行中") : status)
                      .arg(summary.isEmpty() ? QStringLiteral("等待迭代信息") : summary);
        const QString statusButtonText = QStringLiteral("running | %1").arg(statusDetail);
        const int statusButtonWidth = gt::ui::dp(kBackgroundSolveStatusWidthDp);
        backgroundSolveStatusBtn_->setText(
            backgroundSolveStatusBtn_->fontMetrics().elidedText(statusButtonText,
                                                                Qt::ElideRight,
                                                                statusButtonWidth - gt::ui::dp(8)));
        backgroundSolveStatusBtn_->setToolTip(
            sectionOptimizationActive
                ? QCoreApplication::translate("CGCS", "%1\n点击查看满应力截面选配监控").arg(statusButtonText)
                : QCoreApplication::translate("CGCS", "%1\n有 %2 个任务正在后台运行，点击查看监视曲线")
                      .arg(statusButtonText)
                      .arg(runningCount));
    } else {
        backgroundSolveStatusBtn_->setVisible(false);
        if (statusTextLabel_ != nullptr) {
            statusTextLabel_->setVisible(true);
        }
        if (statusIconLabel_ != nullptr) {
            statusIconLabel_->setVisible(true);
            statusIconLabel_->setText(QCoreApplication::translate("CGCS", "● 就绪"));
            statusIconLabel_->setStyleSheet(QString());
        }
        solveInProgress_ = false;
        solveStopRequested_.store(false);
        updateTopSolverControls();
        return;
    }
    if (statusTextLabel_ != nullptr) {
        statusTextLabel_->setVisible(false);
    }
    if (statusIconLabel_ != nullptr) {
        statusIconLabel_->setVisible(false);
    }
    backgroundSolveStatusBtn_->setVisible(true);
    solveInProgress_ = runningCount > 0;
    if (runningCount == 0) {
        solveStopRequested_.store(false);
    }
    updateTopSolverControls();
}

void MainWindow::updateMembraneBackgroundProgress(bool running, int loopsDone, int loopCount) {
    if (membraneProgressBar_ == nullptr || membraneCancelBtn_ == nullptr) {
        return;
    }
    if (!running) {
        membraneProgressBar_->setVisible(false);
        membraneCancelBtn_->setVisible(false);
        membraneCancelBtn_->setEnabled(true);
        return;
    }
    membraneProgressBar_->setRange(0, std::max(1, loopCount));
    membraneProgressBar_->setValue(std::clamp(loopsDone, 0, std::max(1, loopCount)));
    membraneProgressBar_->setVisible(true);
    membraneCancelBtn_->setVisible(true);
}

void MainWindow::requestBackgroundSolvesStop() {
    solveStopRequested_.store(true);
    for (BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.stopRequested != nullptr) {
            job.stopRequested->store(true);
        }
    }
    if (sectionOptimizationRunning_ && sectionOptimizationStopRequested_ != nullptr) {
        sectionOptimizationStopRequested_->store(true);
        sectionOptimizationStatusText_ = QStringLiteral("正在停止...");
    }
    updateBackgroundSolveStatusButton();
}

void MainWindow::handleSolveMonitorStopRequested() {
    bool appliedToBackgroundJob = false;
    for (BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.jobId != activeBackgroundSolveMonitorJobId_ || !job.running) {
            continue;
        }
        if (job.stopRequested != nullptr) {
            job.stopRequested->store(true);
            appliedToBackgroundJob = true;
            if (!job.statusText.contains(QStringLiteral("停止"))) {
                job.statusText = QStringLiteral("后台求解正在停止...");
            }
            if (job.summaryText.trimmed().isEmpty()
                || job.summaryText.contains(QStringLiteral("waiting"), Qt::CaseInsensitive)) {
                job.summaryText = QStringLiteral("Stop requested. Waiting for solver interruption point.");
            }
        }
        break;
    }
    if (!appliedToBackgroundJob) {
        solveStopRequested_.store(true);
    }
    updateBackgroundSolveStatusButton();
    updateTopSolverControls();
}

QToolButton* MainWindow::createUtilityRailButton(const QString& actionKey,
                                                 const QString& iconKey,
                                                 const QString& toolTip,
                                                 QWidget* parent) {
    auto* button = createToolbarButton(parent,
                                       QStringLiteral("utilityRailButton"),
                                       iconKey,
                                       QString(),
                                       QSize(20, 20),
                                       Qt::ToolButtonIconOnly);
    button->setFixedSize(gt::ui::dps(32, 32));
    button->setToolTip(gt::ui::zhText(toolTip));
    button->setProperty("utilityAction", actionKey);
    connect(button, &QToolButton::clicked, this, &MainWindow::handleUtilityAction);
    return button;
}

void MainWindow::handleDesignTreeModeChanged(int modeIndex) {
    currentDesignTreeMode_ = modeIndex;
    updateDesignTreeUi();
    refreshSceneModelBindings();
}

void MainWindow::handleDesignModeChanged(int modeIndex) {
    currentDesignMode_ = modeIndex;
    if (currentDesignMode_ == TopologyMode) {
        ensureTopologyWorkflow();
    } else if (currentDesignMode_ == ParameterMode) {
        ensureParameterWorkflow();
    } else if (currentDesignMode_ == ShapeMode) {
        ensureShapeWorkflow();
    }
    refreshTaskTreeView();
    updateDesignModeUi();
    updateDesignTreeUi();
    refreshSceneModelBindings();
}

void MainWindow::handleTaskTreeSelectionChanged() {
    if (taskTree_ == nullptr) {
        return;
    }
    if (currentWorkspaceTab_ == DesignTab
        && (currentDesignMode_ == ParameterMode
            || currentDesignMode_ == ShapeMode
            || currentDesignMode_ == TopologyMode)) {
        updateUtilityRailUi();
        const gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        if (task == nullptr) {
            updateTopSolverControls();
            clearStatusOverrideText();
            refreshSceneModelBindings();
            return;
        }

        QString statusText = QStringLiteral("%1 | %2")
                                 .arg(task->name, gt::design::displayStatusText(task->runtimeStatus));
        const QString previewKind =
            taskTree_->currentItem() != nullptr ? taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString() : QString();
        if (!previewKind.isEmpty()) {
            statusText += QStringLiteral(" | %1").arg(previewKind);
        } else if (!task->runtimeMessage.trimmed().isEmpty()) {
            statusText += QStringLiteral(" | %1").arg(task->runtimeMessage);
        }
        setStatusOverrideText(statusText);
        refreshSceneModelBindings();
        updateDrivenAnimationUi();
        updateTopSolverControls();
        return;
    }

    if (currentWorkspaceTab_ == AnalysisTab) {
        updateUtilityRailUi();
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        drivenPlaybackFraction_ = 0.;
        drivenPlaybackTimes_.clear();
        dynamicFrameFraction_ = 0.0;
        if (task == nullptr) {
            updateTopSolverControls();
            clearStatusOverrideText();
            drivenAnimationStepIndex_ = -1;
            staticAnimationStepIndex_ = -1;
            refreshSceneModelBindings();
            updateDrivenAnimationUi();
            return;
        }

        const QString previewKind =
            taskTree_->currentItem() != nullptr ? taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString() : QString();
        if (task->typeKey == QStringLiteral("drivensimulation")) {
            const int selectedStepIndex = selectedDrivenPreviewStepIndex(*task, false);
            if (selectedStepIndex >= 0) {
                int displayStepIndex = -1;
                int displayCounter = 0;
                for (int stepIdx = 0; stepIdx < static_cast<int>(task->drivenResult.steps.size()); ++stepIdx) {
                    const auto& step = task->drivenResult.steps[static_cast<std::size_t>(stepIdx)];
                    if (!step.success && step.exitFlag <= 0) {
                        continue;
                    }
                    if (stepIdx == selectedStepIndex) {
                        displayStepIndex = displayCounter;
                        break;
                    }
                    ++displayCounter;
                }
                drivenAnimationStepIndex_ = displayStepIndex;
            } else if (previewKind == QStringLiteral("driven_animation")) {
                int displayStepCount = 0;
                for (const auto& step : task->drivenResult.steps) {
                    if (step.success || step.exitFlag > 0) {
                        ++displayStepCount;
                    }
                }
                if (drivenAnimationStepIndex_ < 0
                    || drivenAnimationStepIndex_ >= displayStepCount) {
                    drivenAnimationStepIndex_ = 0;
                }
            } else {
                drivenAnimationStepIndex_ = -1;
            }
            staticAnimationStepIndex_ = -1;
        } else if (gt::analysis::taskUsesStaticPostProcessing(task->typeKey)) {
            drivenAnimationStepIndex_ = -1;
            const int selectedStepIndex = selectedStaticPreviewStepIndex(*task, false);
            if (selectedStepIndex >= 0) {
                staticAnimationStepIndex_ = selectedStepIndex;
            } else if (previewKind == QStringLiteral("static_animation")) {
                if (staticAnimationStepIndex_ < 0
                    || staticAnimationStepIndex_ >= static_cast<int>(task->staticResult.steps.size())) {
                    staticAnimationStepIndex_ = 0;
                }
            } else {
                staticAnimationStepIndex_ = -1;
            }
        } else {
            drivenAnimationStepIndex_ = -1;
            staticAnimationStepIndex_ = -1;
        }
        if (previewKind == QStringLiteral("driven_response_curve")
            && task->typeKey == QStringLiteral("drivensimulation")
            && task->hasResult) {
            gt::analysis::AnalysisTask* mutableTask = selectedAnalysisTask();
            if (mutableTask != nullptr) {
                openDrivenResponseCurveDialog(*mutableTask);
            }
        } else if (previewKind == QStringLiteral("static_response_curve")
                   && gt::analysis::taskUsesStaticPostProcessing(task->typeKey)
                   && task->hasResult) {
            gt::analysis::AnalysisTask* mutableTask = selectedAnalysisTask();
            if (mutableTask != nullptr) {
                openDrivenResponseCurveDialog(*mutableTask);
            }
        } else if (previewKind == QStringLiteral("dynamic_response_curve")
                   && task->typeKey == QStringLiteral("dynamic")
                   && task->hasResult) {
            gt::analysis::AnalysisTask* mutableTask = selectedAnalysisTask();
            if (mutableTask != nullptr) {
                openDynamicResponseCurveDialog(*mutableTask);
            }
        } else if (previewKind == QStringLiteral("static_friction_table")
                   && task->hasResult) {
            gt::analysis::AnalysisTask* mutableTask = selectedAnalysisTask();
            if (mutableTask != nullptr) {
                openStaticFrictionTableDialog(*mutableTask);
            }
        }

        QString statusText = QStringLiteral("%1 | %2")
                                 .arg(task->name, gt::analysis::displayStatusText(task->runtimeStatus));
        if (!previewKind.isEmpty()) {
            statusText += QStringLiteral(" | %1").arg(previewKind);
        } else if (task->typeKey != QStringLiteral("globalstability") && !task->runtimeMessage.trimmed().isEmpty()) {
            statusText += QStringLiteral(" | %1").arg(task->runtimeMessage);
        }
        setStatusOverrideText(statusText);
        refreshSceneModelBindings();
        updateDrivenAnimationUi();
        updateViewportDisplayOptions();
        updateTopSolverControls();
    }
}

bool MainWindow::confirmDiscardUnsavedChanges(const QString& title, const QString& message) {
    if (!projectDirty_) {
        return true;
    }
    const QMessageBox::StandardButton choice =
        QMessageBox::question(this,
                              title,
                              message,
                              QMessageBox::Yes | QMessageBox::No,
                              QMessageBox::No);
    return choice == QMessageBox::Yes;
}

void MainWindow::handleNewProject() {
    if (!closeConstructionSimulationForProjectChange()) return;
    if (!closeStructuralOptimizationForProjectChange()) return;
    if (!confirmDiscardUnsavedChanges(QStringLiteral("新建项目"),
                                      QStringLiteral("新建空项目会清除当前未保存的建模数据。是否继续？"))) {
        return;
    }

    const QString defaultPath =
        currentProjectPath_.isEmpty()
            ? QStringLiteral("project.cgcs")
            : QFileInfo(currentProjectPath_).absoluteDir().filePath(QStringLiteral("project.cgcs"));
    const QString filePath = chooseCgcsProjectSavePath(this, QStringLiteral("Create Project"), defaultPath);
    if (filePath.isEmpty()) {
        setStatusOverrideText(QStringLiteral("Create project cancelled."));
        return;
    }
    gt::io::ProjectWorkspace newWorkspace;
    gt::design::ensureParameterWorkflow(newWorkspace.parameterDesignState);
    gt::design::ensureShapeWorkflow(newWorkspace.shapeDesignState);
    gt::design::ensureTopologyWorkflow(newWorkspace.topologyDesignState);

    QString errorMessage;
    if (!gt::io::ProjectFileService::saveProjectWorkspace(filePath, newWorkspace, &errorMessage)) {
        setStatusOverrideText(QStringLiteral("Create project failed: %1").arg(errorMessage));
        QMessageBox::critical(this,
                              QStringLiteral("Create Project"),
                              QStringLiteral("Project create failed: %1").arg(errorMessage));
        return;
    }

    cancelBackgroundModelOpen();
    closeModellingCreationManagers();
    exchangeProjectWorkspace(newWorkspace);
    releaseWorkspaceInBackground(std::move(newWorkspace));
    ++modellingModelVersion_;
    designedModelSourceVersion_ = modellingModelVersion_;
    ensureDesignedModelBaseline();
    if (isDesignedModelModellingBaseline()) {
        resetDesignedModelToModellingBaseline();
    }
    if (geometryWorkbench_ != nullptr) {
        geometryStateLoading_ = true;
        geometryMeshFailures_.clear();
        geometryWorkbench_->resetWorkspace();
        geometryStateLoading_ = false;
    }
    currentProjectPath_ = filePath;
    projectDirty_ = false;
    // A clean new project never passes through markProjectDirty: cached queries
    // of the old one must re-run, not read as current.
    invalidateAiToolCache(QStringLiteral("project_new"));
    clearModellingUndoHistory();
    clearViewportSelection();
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    updateProjectFileLabel();
    refreshGeometryDisplayState();
    setStatusOverrideText(QStringLiteral("Project created: %1 | %2")
                              .arg(QFileInfo(filePath).fileName(),
                                   QTime::currentTime().toString(QStringLiteral("HH:mm:ss"))));
}

void MainWindow::closeModellingCreationManagers() {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (constraintCreationManager_ != nullptr) {
        constraintCreationManager_->close();
    }
    if (elementCreationManager_ != nullptr) {
        elementCreationManager_->close();
    }
    if (loadCreationManager_ != nullptr) {
        loadCreationManager_->close();
    }
    if (membraneCreationManager_ != nullptr) {
        membraneCreationManager_->close();
    }
    if (nodePlacementManager_ != nullptr) {
        nodePlacementManager_->close();
    }
    if (subnodeEditManager_ != nullptr) {
        subnodeEditManager_->close();
    }
}

bool MainWindow::prepareToOpenProject() {
    closeModellingCreationManagers();
    return confirmDiscardUnsavedChanges(QStringLiteral("打开项目"),
                                        QStringLiteral("打开其他项目会清除当前未保存的建模数据。是否继续？"));
}

void MainWindow::handleOpenProject() {
    if (!prepareToOpenProject()) {
        return;
    }
    QString selectedFilter;
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("Open Project"),
        QString(),
        QCoreApplication::translate("CGCS", "CGCS 支持的文件 (%1);;"
                       "CGCS 工程 (*.cgcs);;TXT 模型 (*.txt);;MIDAS MGT (*.mgt);;CAD IGES (*.igs *.iges);;"
                       "ANSYS APDL (*.mac *.apdl *.ans *.inp *.cdb *.dat *.lgw *.txt);;"
                       "Legacy JSON (*.gtmodel *.gtjson *.json);;All Files (*.*)").arg(modelFilePatterns().join(QLatin1Char(' '))),
        &selectedFilter);
    if (filePath.isEmpty()) {
        return;
    }
    // APDL command streams are often saved as .txt: the ANSYS filter or the file content decides.
    openModelFileInBackground(filePath, selectedFilter.startsWith(QStringLiteral("ANSYS")));
}

bool MainWindow::loadProjectFromPath(const QString& filePath, QString* errorMessage) {
    return openModelFile(filePath, false, errorMessage, nullptr);
}

// Shared by the GUI thread and the worker of a background Open. The worker writes the outcome
// fields before it posts finishBackgroundModelOpen, which reads them on the GUI thread.
struct MainWindow::BackgroundModelOpen {
    QString filePath;
    bool forceApdl = false;
    quint64 startVersion = 0;
    std::atomic_bool cancelRequested{false};
    std::atomic_int progressValue{0};
    std::atomic_int progressMaximum{100};
    gt::io::ModelFileReader::Kind kind = gt::io::ModelFileReader::Kind::Project;
    bool ok = false;
    QString message;
    gt::io::ProjectWorkspace workspace;
};

void MainWindow::openModelFileInBackground(const QString& filePath, bool forceApdl) {
    if (backgroundModelOpen_ != nullptr) {
        const QMessageBox::StandardButton choice = QMessageBox::question(
            this,
            QStringLiteral("Open Project"),
            QCoreApplication::translate("CGCS", "正在导入 %1。是否取消它并改为打开 %2？")
                .arg(QFileInfo(backgroundModelOpen_->filePath).fileName(), QFileInfo(filePath).fileName()),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);
        if (choice != QMessageBox::Yes) {
            return;
        }
        cancelBackgroundModelOpen();
    }
    auto job = std::make_shared<BackgroundModelOpen>();
    job->filePath = filePath;
    job->forceApdl = forceApdl;
    job->startVersion = modellingModelVersion_;
    backgroundModelOpen_ = job;
    if (modelOpenProgressBar_ != nullptr) {
        const QString name = modelOpenProgressBar_->fontMetrics().elidedText(
            QFileInfo(filePath).fileName(), Qt::ElideMiddle, gt::ui::dp(160));
        modelOpenProgressBar_->setFormat(QCoreApplication::translate("CGCS", "导入 %1  %p%").arg(name));
        modelOpenProgressBar_->setToolTip(QDir::toNativeSeparators(filePath));
    }
    if (modelOpenProgressTimer_ == nullptr) {
        modelOpenProgressTimer_ = new QTimer(this);
        modelOpenProgressTimer_->setInterval(100);
        connect(modelOpenProgressTimer_, &QTimer::timeout, this, &MainWindow::updateBackgroundModelOpenProgress);
    }
    modelOpenProgressTimer_->start();
    updateBackgroundModelOpenProgress();

    const QPointer<MainWindow> window(this);
    // The global pool (not a detached thread): QCoreApplication waits for it on exit, so a read
    // that is still running never races static destruction.
    QThreadPool::globalInstance()->start([window, job]() {
        try {
            job->kind = gt::io::ModelFileReader::kindOf(job->filePath, job->forceApdl);
            job->ok = gt::io::ModelFileReader::read(
                job->filePath,
                job->kind,
                job->workspace,
                &job->message,
                [&job](int value, int maximum, const QString&) {
                    if (job->cancelRequested.load()) {
                        throw gt::io::LoadCancelled{};
                    }
                    job->progressMaximum.store(std::max(1, maximum));
                    job->progressValue.store(value);
                });
        } catch (const gt::io::LoadCancelled&) {
            job->ok = false;
        } catch (const std::bad_alloc&) {
            job->ok = false;
            job->message = QStringLiteral("内存不足，无法读取该文件。");
        } catch (const std::exception& error) {
            job->ok = false;
            job->message = gt::util::decodeExceptionText(error.what());
        }
        QCoreApplication* application = QCoreApplication::instance();
        if (application == nullptr) {
            return;
        }
        QMetaObject::invokeMethod(application, [window, job]() {
            if (window != nullptr) {
                window->finishBackgroundModelOpen(job);
            }
        }, Qt::QueuedConnection);
    });
}

void MainWindow::cancelBackgroundModelOpen() {
    if (backgroundModelOpen_ == nullptr) {
        return;
    }
    backgroundModelOpen_->cancelRequested.store(true);
    // Its finish call then only frees what was read.
    backgroundModelOpen_.reset();
    updateBackgroundModelOpenProgress();
}

void MainWindow::updateBackgroundModelOpenProgress() {
    const BackgroundModelOpen* job = backgroundModelOpen_.get();
    if (job == nullptr && modelOpenProgressTimer_ != nullptr) {
        modelOpenProgressTimer_->stop();
    }
    if (modelOpenProgressBar_ == nullptr || modelOpenCancelBtn_ == nullptr) {
        return;
    }
    modelOpenProgressBar_->setVisible(job != nullptr);
    modelOpenCancelBtn_->setVisible(job != nullptr);
    if (job != nullptr) {
        modelOpenProgressBar_->setRange(0, job->progressMaximum.load());
        modelOpenProgressBar_->setValue(std::clamp(job->progressValue.load(), 0, modelOpenProgressBar_->maximum()));
    }
}

void MainWindow::finishBackgroundModelOpen(const std::shared_ptr<BackgroundModelOpen>& job) {
    if (job != backgroundModelOpen_) {
        // Cancelled, or replaced by another open.
        releaseWorkspaceInBackground(std::move(job->workspace));
        return;
    }
    if (QApplication::activeModalWidget() != nullptr || QApplication::activePopupWidget() != nullptr
        || QThread::currentThread()->loopLevel() > 1) {
        // A dialog, menu or nested event loop may still hold references into the current project.
        QTimer::singleShot(200, this, [this, job]() { finishBackgroundModelOpen(job); });
        return;
    }
    backgroundModelOpen_.reset();
    updateBackgroundModelOpenProgress();
    const QString fileName = QFileInfo(job->filePath).fileName();
    if (!job->ok) {
        releaseWorkspaceInBackground(std::move(job->workspace));
        QMessageBox::critical(this,
                              QStringLiteral("Open Project"),
                              QStringLiteral("Project import failed: %1").arg(job->message));
        return;
    }
    // The discard question was asked before the read; edits made while it ran are new.
    if (projectDirty_ && modellingModelVersion_ != job->startVersion
        && QMessageBox::question(this,
                                 QStringLiteral("Open Project"),
                                 QCoreApplication::translate("CGCS", "%1 已读取完成。当前工程在导入期间有未保存的修改，打开后这些修改将丢失。是否继续打开？")
                                     .arg(fileName),
                                 QMessageBox::Yes | QMessageBox::No,
                                 QMessageBox::No) != QMessageBox::Yes) {
        releaseWorkspaceInBackground(std::move(job->workspace));
        return;
    }
    QString errorMessage;
    const bool installed = installProjectWorkspace(job->workspace, job->filePath, &errorMessage);
    releaseWorkspaceInBackground(std::move(job->workspace));
    if (!installed) {
        if (!errorMessage.isEmpty()) {
            QMessageBox::critical(this, QStringLiteral("Open Project"), errorMessage);
        }
        return;
    }
    const QString title = gt::io::ModelFileReader::importTitle(job->kind);
    if (!title.isEmpty()) {
        QString report = buildModelDiagnosticSummary(guiModel_, QCoreApplication::translate("CGCS", "模型导入完成：%1").arg(fileName));
        if (!job->message.trimmed().isEmpty()) {
            report += QStringLiteral("\n\n导入日志：\n") + job->message;
        }
        QMessageBox::information(this, title, report);
    }
}

bool MainWindow::openModelFile(const QString& filePath,
                               bool forceApdl,
                               QString* errorMessage,
                               ModelFileConversion* conversion) {
    // Opening synchronously (AI tools, tests) supersedes a background open.
    cancelBackgroundModelOpen();
    QProgressDialog progress(QStringLiteral("Opening project..."),
                             QString(),
                             0,
                             100,
                             this);
    progress.setWindowTitle(QStringLiteral("Open Project"));
    progress.setWindowModality(Qt::ApplicationModal);
    progress.setCancelButton(nullptr);
    progress.setMinimumDuration(0);
    progress.setAutoClose(false);
    progress.setAutoReset(false);
    progress.setValue(0);
    progress.show();
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

    const auto progressCallback = [&progress](int value, int maximum, const QString& message) {
        progress.setMaximum(maximum > 0 ? maximum : 100);
        progress.setValue(std::clamp(value, 0, progress.maximum()));
        if (!message.isEmpty()) {
            progress.setLabelText(message);
        }
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    };

    const gt::io::ModelFileReader::Kind kind = gt::io::ModelFileReader::kindOf(filePath, forceApdl);
    gt::io::ProjectWorkspace workspace;
    QString message;
    if (!gt::io::ModelFileReader::read(filePath, kind, workspace, &message, progressCallback)) {
        progress.close();
        if (errorMessage != nullptr) {
            *errorMessage = message;
        }
        return false;
    }
    if (conversion != nullptr) {
        conversion->title = gt::io::ModelFileReader::importTitle(kind);
        conversion->log = conversion->title.isEmpty() ? QString() : message;
    }

    const bool installed = installProjectWorkspace(workspace, filePath, errorMessage);
    releaseWorkspaceInBackground(std::move(workspace));
    if (!installed) {
        return false;
    }
    progress.setLabelText(QStringLiteral("Project loaded."));
    progress.setRange(0, 100);
    progress.setValue(100);
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    progress.close();
    return true;
}

void MainWindow::releaseWorkspaceInBackground(gt::io::ProjectWorkspace&& workspace) {
    auto* released = new gt::io::ProjectWorkspace(std::move(workspace));
    QThreadPool::globalInstance()->start([released]() { delete released; });
}

void MainWindow::exchangeProjectWorkspace(gt::io::ProjectWorkspace& workspace) {
    delete globalStabilityWindow_.data();
    // Completed jobs refer to task IDs in the outgoing project.
    backgroundSolveJobs_.removeIf([](const BackgroundSolveJobUi& job) {
        return job.jobKind == QStringLiteral("analysis_globalstability") && !job.running;
    });
    std::swap(guiModel_, workspace.modellingModel);
    std::swap(designedModel_, workspace.designedModel);
    std::swap(hasDesignedModel_, workspace.hasDesignedModel);
    std::swap(designedModelWorkflowKey_, workspace.designedModelWorkflowKey);
    std::swap(designedModelStageKey_, workspace.designedModelStageKey);
    std::swap(parameterDesignState_, workspace.parameterDesignState);
    std::swap(shapeDesignState_, workspace.shapeDesignState);
    std::swap(topologyDesignState_, workspace.topologyDesignState);
    std::swap(analysisTaskState_, workspace.analysisTaskState);
    std::swap(constructionSimulationState_, workspace.constructionSimulationState);
    std::swap(structuralOptimizationState_, workspace.structuralOptimizationState);
    std::swap(legacyRobotWorkspace_, workspace.legacyRobotWorkspace);
}

bool MainWindow::installProjectWorkspace(gt::io::ProjectWorkspace& workspace,
                                         const QString& filePath,
                                         QString* errorMessage) {
    if (!closeConstructionSimulationForProjectChange(errorMessage)) return false;
    if (!closeStructuralOptimizationForProjectChange(errorMessage)) return false;
    closeModellingCreationManagers();
    exchangeProjectWorkspace(workspace);
    ++modellingModelVersion_;
    designedModelSourceVersion_ = modellingModelVersion_;
    ensureDesignedModelBaseline();
    if (isDesignedModelModellingBaseline()) {
        resetDesignedModelToModellingBaseline();
    }
    if (geometryWorkbench_ != nullptr) {
        geometryStateLoading_ = true;
        geometryMeshFailures_.clear();
        QString geometryError;
        if (!geometryWorkbench_->loadState(workspace.geometryState, &geometryError)) {
            setStatusOverrideText(geometryError);
        }
        // 仅在载入时修复缺失的实体。不能把文件中缺失的几何数据视为用户删除结构刚体。
        for (const auto& node : guiModel_.generalizedNodes()) {
            if (node.geometryLink.isEmpty() || node.meshVertices.empty() || node.meshFaces.empty()) continue;
            gt::geometry::BodyLink link;
            if (!gt::geometry::BodyLink::fromJson(node.geometryLink, &link) || link.objectIds.size() != 1) continue;
            const auto* object = geometryWorkbench_->findObject(link.objectIds.front());
            if (!object || object->shape.kind() != gt::modelling::solid::ShapeKind::Solid)
                guiModel_.setGeometryLink(node.id, {});
        }
        geometryStateLoading_ = false;
    }
    // 外部文件也记为当前路径（标题显示文件名）；保存时它不是 .cgcs，会改选同名 .cgcs。
    currentProjectPath_ = filePath;
    projectDirty_ = false;
    invalidateAiToolCache(QStringLiteral("project_opened"));
    clearModellingUndoHistory();

    clearViewportSelection();
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    updateUtilityRailUi();
    updateProjectFileLabel();
    refreshSceneModelBindings();
    reconcileGeometry();
    applyPostImportViewportDefaults();
    if (!legacyRobotWorkspace_.isEmpty() && guiModel_.generalizedNodes().empty()) {
        setStatusOverrideText(gt::ui::isEnglish()
            ? QStringLiteral("This file contains legacy robot scenes. They are preserved but cannot be simulated.")
            : QStringLiteral("此文件包含旧版机器人场景。数据已保留，当前版本不再运行这些场景。"));
    }
    return true;
}

void MainWindow::handleAutoGroup() {
    const QVector<int> currentSelectedElementIds = selectedElementIds();
    const QVector<int> currentSelectedBeamElementIds = selectedBeamElementIds();
    const QVector<int> currentSelectedOwnerNodeIds = selectedOwnerNodeIds();
    const std::vector<int> selectedElementIdsStd(currentSelectedElementIds.begin(),
                                                 currentSelectedElementIds.end());
    const std::vector<int> selectedBeamElementIdsStd(currentSelectedBeamElementIds.begin(),
                                                     currentSelectedBeamElementIds.end());
    const std::vector<int> selectedOwnerNodeIdsStd(currentSelectedOwnerNodeIds.begin(),
                                                  currentSelectedOwnerNodeIds.end());
    const QVector<ModelTreeModel::ItemRef> selectedRefs = currentSelectedItemRefs();
    bool hasNodeSelection = !currentSelectedOwnerNodeIds.isEmpty();
    bool hasElementSelection = !currentSelectedElementIds.isEmpty();
    bool hasBeamSelection = !currentSelectedBeamElementIds.isEmpty();
    for (const ModelTreeModel::ItemRef& itemRef : selectedRefs) {
        if (itemRef.kind == ModelTreeModel::ItemKind::GeneralizedNode
            || itemRef.kind == ModelTreeModel::ItemKind::NodeGroup
            || itemRef.kind == ModelTreeModel::ItemKind::Subnode) {
            hasNodeSelection = true;
        } else if (itemRef.kind == ModelTreeModel::ItemKind::Element
                   || itemRef.kind == ModelTreeModel::ItemKind::ElementGroup) {
            const gt::model::ItemGroup* group =
                itemRef.kind == ModelTreeModel::ItemKind::ElementGroup ? guiModel_.findBeamElementGroup(itemRef.id) : nullptr;
            if (group != nullptr) {
                hasBeamSelection = true;
            } else {
                hasElementSelection = true;
            }
        } else if (itemRef.kind == ModelTreeModel::ItemKind::BeamElement) {
            hasBeamSelection = true;
        }
    }

    AutoGroupDialog dialog(this);
    QStringList availableTargets;
    if (hasNodeSelection && !hasElementSelection && !hasBeamSelection) {
        availableTargets.push_back(QStringLiteral("nodes"));
    }
    if (hasElementSelection && !currentSelectedElementIds.isEmpty()) {
        availableTargets.push_back(QStringLiteral("elements"));
    }
    if (hasBeamSelection && !currentSelectedBeamElementIds.isEmpty()) {
        availableTargets.push_back(QStringLiteral("beams"));
    }
    if (availableTargets.isEmpty()) {
        QMessageBox::information(this,
                                 QStringLiteral("Create Node"),
                                 QCoreApplication::translate("CGCS", "请先选择需要分组的节点、单元或梁单元。"));
        return;
    }
    // 惰性求解：只计算用户当前查看的对象类型，切换下拉时再算下一种。
    dialog.setCandidateProvider(
        [this, selectedOwnerNodeIdsStd, selectedElementIdsStd, selectedBeamElementIdsStd](
            const QString& targetType) -> std::vector<gt::model::GroupingCandidate> {
            if (targetType == QStringLiteral("nodes")) {
                return gt::model::GroupingService::buildCandidates(guiModel_, targetType, selectedOwnerNodeIdsStd);
            }
            if (targetType == QStringLiteral("elements")) {
                return gt::model::GroupingService::buildCandidates(guiModel_, targetType, selectedElementIdsStd);
            }
            if (targetType == QStringLiteral("beams")) {
                return gt::model::GroupingService::buildCandidates(guiModel_, targetType, selectedBeamElementIdsStd);
            }
            return {};
        });
    dialog.setAvailableTargets(availableTargets);
    connect(&dialog,
            &AutoGroupDialog::previewCandidateChanged,
            this,
            [this](const QString& targetType,
                   bool hasCandidate,
                   const gt::model::GroupingCandidate& candidate) {
                if (viewport_ == nullptr) {
                    return;
                }

                if (hasCandidate) {
                    const AutoGroupPreviewData previewData =
                        buildAutoGroupPreviewData(guiModel_, targetType, candidate);
                    viewport_->setGroupPreviewStyle(previewData.style);
                    viewport_->setConstraintPreview(previewData.markers, previewData.segments);
                    viewport_->setPreviewTexts(previewData.texts);
                    viewport_->setDisplaySelection(previewData.ownerIds,
                                                  previewData.elementIds,
                                                  previewData.subnodeIds,
                                                  {},
                                                  {},
                                                  previewData.beamElementIds);
                    return;
                }
                viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
                viewport_->setConstraintPreview({}, {});
                viewport_->setPreviewTexts({});
                viewport_->setDisplaySelection({}, {}, {}, {});
            });
    connect(&dialog, &AutoGroupDialog::previewCleared, this, [this]() {
        if (viewport_ != nullptr) {
            viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
            viewport_->setConstraintPreview({}, {});
            viewport_->setPreviewTexts({});
        }
        refreshViewportSelectionVisuals();
    });
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    const AutoGroupDialog::Result dialogResult = dialog.result();
    if (!dialogResult.hasCandidate || dialogResult.candidateIndex < 0) {
        QMessageBox::information(this,
                                 QStringLiteral("Create Element"),
                                 QCoreApplication::translate("CGCS", "当前选择没有可用分组方案。"));
        return;
    }

    const gt::model::GroupingCandidate& candidate = dialogResult.candidate;
    const QString normalizedTarget = dialogResult.targetType.trimmed().toLower();
    const std::vector<int>& memberIds = normalizedTarget == QStringLiteral("elements") ? selectedElementIdsStd
                                        : normalizedTarget == QStringLiteral("beams")  ? selectedBeamElementIdsStd
                                                                                       : selectedOwnerNodeIdsStd;
    if (normalizedTarget != QStringLiteral("nodes") && memberIds.empty()) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "自动分组"),
                                 normalizedTarget == QStringLiteral("beams") ? QCoreApplication::translate("CGCS", "请先选择需要分组的梁单元。")
                                                                             : QCoreApplication::translate("CGCS", "请先选择需要分组的单元。"));
        return;
    }
    // 先在副本上试写：名称重复等问题在改动模型之前报出。
    {
        gt::model::GuiModel probe = guiModel_;
        QString error;
        if (gt::model::GroupingService::applyGroups(probe, normalizedTarget, memberIds, candidate.groups,
                                                    dialogResult.name, &error)
                .empty()) {
            QMessageBox::warning(this, QCoreApplication::translate("CGCS", "自动分组"), error);
            return;
        }
    }
    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
    // 所选对象先从同类既有分组中移出，再追加新分组（节点组也合并，不再整体替换）。
    gt::model::GroupingService::applyGroups(guiModel_, normalizedTarget, memberIds, candidate.groups, dialogResult.name);
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState();
    refreshModelTreeView();
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "自动分组完成：生成 %1 个分组。").arg(candidate.groupCount));
}

void MainWindow::renameModelTreeGroup(const ModelTreeModel::ItemRef& itemRef) {
    QString targetType;
    const gt::model::ItemGroup* group = nullptr;
    if (itemRef.kind == ModelTreeModel::ItemKind::NodeGroup) {
        group = guiModel_.findNodeGroup(itemRef.id);
        targetType = QStringLiteral("nodes");
    } else if (itemRef.kind == ModelTreeModel::ItemKind::ElementGroup) {
        group = guiModel_.findBeamElementGroup(itemRef.id);
        targetType = QStringLiteral("beams");
        if (group == nullptr) {
            group = guiModel_.findElementGroup(itemRef.id);
            targetType = QStringLiteral("elements");
        }
    } else {
        return;
    }
    if (group == nullptr) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "建模模型中没有这个分组；请在结构页重命名。"));
        return;
    }
    const int groupId = group->id;
    const QString oldName = group->name;
    const QString summary = group->summary;
    bool accepted = false;
    const QString name = QInputDialog::getText(this,
                                               QCoreApplication::translate("CGCS", "重命名分组"),
                                               QCoreApplication::translate("CGCS", "%1 #%2 的新名称：")
                                                   .arg(gt::model::GroupingService::defaultGroupPrefix(targetType))
                                                   .arg(groupId),
                                               QLineEdit::Normal,
                                               oldName,
                                               &accepted)
                             .trimmed();
    if (!accepted || name == oldName.trimmed()) {
        return;
    }
    {
        gt::model::GuiModel probe = guiModel_;
        QString error;
        if (!gt::model::GroupingService::renameGroup(probe, targetType, groupId, name, &error)) {
            QMessageBox::warning(this, QCoreApplication::translate("CGCS", "重命名分组"), error);
            return;
        }
    }
    // 只改名称：按“只改显示”处理，可撤销，不清除设计/分析结果。例外：“待核对·”导入复核组
    // 不参与分组找力，改名使它进出这一类会改变找力分组，按模型修改处理。
    const bool reviewStatusChanges =
        gt::model::isImportReviewGroup(oldName, summary) != gt::model::isImportReviewGroup(name, summary);
    if (reviewStatusChanges ? !confirmAndPrepareModellingMutation(QStringLiteral("重命名分组"))
                            : !prepareModellingMutation(ModellingMutationImpact::DisplayOnly, QStringLiteral("重命名分组"))) {
        return;
    }
    gt::model::GroupingService::renameGroup(guiModel_, targetType, groupId, name);
    // 已求解的设计模型里同一分组一起改名（作为建模基线副本的设计模型会随版本自动同步）。
    if (hasDesignedModel_ && !isDesignedModelModellingBaseline()) {
        gt::model::GroupingService::renameGroup(designedModel_, targetType, groupId, name);
    }
    markProjectDirty();
    refreshModelTreeView();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "分组已重命名：%1 → %2").arg(oldName, name));
}

void MainWindow::handleSaveProject() {
    QString filePath = currentProjectPath_;
    if (!filePath.endsWith(QStringLiteral(".cgcs"), Qt::CaseInsensitive)) {
        // 保存总是完整工程：当前打开的是 TXT/MGT/APDL 等外部文件时改存同名 .cgcs。
        filePath = chooseCgcsProjectSavePath(this,
                                             QStringLiteral("Save Project As"),
                                             suggestedCgcsProjectPath(currentProjectPath_));
        if (filePath.isEmpty()) {
            setStatusOverrideText(QStringLiteral("Save cancelled."));
            return;
        }
    }
    setStatusOverrideText(QStringLiteral("Saving project: %1...")
                              .arg(QFileInfo(filePath).fileName()));
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    saveProjectToPath(filePath);
}

void MainWindow::handleSaveProjectAs() {
    const SaveAsTarget target =
        chooseSaveAsTarget(this, QStringLiteral("Save Project As"), suggestedCgcsProjectPath(currentProjectPath_));
    if (target.path.isEmpty()) {
        setStatusOverrideText(QStringLiteral("Save cancelled."));
        return;
    }
    if (target.format == SaveAsFormat::Cgcs) {
        setStatusOverrideText(QStringLiteral("Saving project: %1...")
                                  .arg(QFileInfo(target.path).fileName()));
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        saveProjectToPath(target.path);
        return;
    }
    // TXT 与 ANSYS 命令流只写结构模型的副本：当前工程仍是原来的 .cgcs，未保存状态不变。
    QString log;
    if (target.format == SaveAsFormat::Apdl) {
        if (!gt::io::AnsysApdlExportService::saveGuiModel(target.path, guiModel_, &log)) {
            QMessageBox::critical(this, QStringLiteral("ANSYS APDL Export"), QStringLiteral("Model export failed: %1").arg(log));
            return;
        }
        setStatusOverrideText(QStringLiteral("Model exported: %1").arg(QFileInfo(target.path).fileName()));
        QMessageBox::information(this, QStringLiteral("ANSYS APDL Export"), log);
        return;
    }
    if (!gt::io::TxtModelFileService::saveGuiModel(target.path, guiModel_, &log)) {
        QMessageBox::critical(this, QStringLiteral("Export Model"), QStringLiteral("Model export failed: %1").arg(log));
        return;
    }
    setStatusOverrideText(QStringLiteral("Model exported: %1").arg(QFileInfo(target.path).fileName()));
}

void MainWindow::handleViewportSelectionChanged(const QVector<int>& selectedSubnodeIds) {
    selectedSubnodeIds_ = selectedSubnodeIds;
    syncModelTreeSelectionFromSubnodes(selectedSubnodeIds_);
    if (superElementDialog_ != nullptr && editingSuperElementId_ == 0) {
        updateSuperElementDialogSelection(selectedSubnodeIds_);
    }
    handleRealJointDialogSelectionChanged();
    refreshViewportSelectionVisuals();
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

void MainWindow::handleFormatBrush() {
    if (formatBrushActive_) {
        deactivateFormatBrush();
        return;
    }
    auto rejectActivation = [this](const QString& message) {
        if (formatBrushBtn_ != nullptr) {
            const QSignalBlocker blocker(formatBrushBtn_);
            formatBrushBtn_->setChecked(false);
        }
        setStatusOverrideText(message);
    };
    if (currentWorkspaceTab_ != ModellingTab) {
        rejectActivation(QStringLiteral("格式刷仅在结构页可用。"));
        return;
    }

    const QVector<int> beamIds = selectedBeamElementIds();
    QVector<int> lineIds;
    for (int elementId : selectedElementIds()) {
        const gt::model::Element* element = guiModel_.findElement(elementId);
        if (element != nullptr && gt::model::isLineElement(*element) && !gt::model::isAxialSpring(*element)) {
            lineIds.push_back(elementId);
        }
    }

    if (beamIds.size() == 1 && lineIds.isEmpty()) {
        const gt::model::BeamElement* beam = guiModel_.findBeamElement(beamIds.first());
        if (beam == nullptr) {
            rejectActivation(QStringLiteral("格式刷：找不到选中的梁单元。"));
            return;
        }
        gt::model::BeamElementBatchUpdate update;
        update.overwriteElasticModulus = true;
        update.elasticModulus = beam->elasticModulus;
        update.overwriteDensity = true;
        update.density = beam->density;
        update.overwriteArea = true;
        update.area = beam->area;
        update.overwriteInertiaY = true;
        update.inertiaY = beam->inertiaY;
        update.overwriteInertiaZ = true;
        update.inertiaZ = beam->inertiaZ;
        update.overwriteTorsionConstant = true;
        update.torsionConstant = beam->torsionConstant;
        update.overwriteSection = true;
        update.sectionLibraryKind = beam->sectionLibraryKind;
        update.sectionName = beam->sectionName;
        update.sectionParameters = beam->sectionParameters;
        formatBrushBeamUpdate_ = update;
        formatBrushBeamSource_ = true;
        formatBrushSourceId_ = beam->id;
    } else if (lineIds.size() == 1 && beamIds.isEmpty()) {
        const gt::model::Element* element = guiModel_.findElement(lineIds.first());
        if (element == nullptr) {
            rejectActivation(QStringLiteral("格式刷：找不到选中的单元。"));
            return;
        }
        gt::model::LineElementBatchUpdate update;
        update.overwriteElasticModulus = true;
        update.elasticModulus = element->elasticModulus;
        update.overwriteDensity = true;
        update.density = element->density;
        update.overwriteSection = true;
        update.sectionLibraryKind = element->sectionLibraryKind;
        update.sectionName = element->sectionName;
        update.sectionParameters = element->sectionParameters;
        update.overwriteArea = true;
        update.area = element->area;
        update.overwriteAnalysisType = true;
        update.analysisType = element->analysisType;
        if (element->analysisType == 0) {
            update.overwriteForceValue = true;
            update.forceValue = element->forceValue;
        } else {
            update.overwriteInitialStrain = true;
            update.initialStrain = gt::model::initialStrainFromRestLength(
                guiModel_.lineElementLengthPrecise(*element), element->restLength);
        }
        formatBrushLineUpdate_ = update;
        formatBrushBeamSource_ = false;
        formatBrushSourceId_ = element->id;
    } else {
        rejectActivation(QStringLiteral("格式刷：请先只选中一根索/杆或一根梁作为样板。"));
        return;
    }

    formatBrushActive_ = true;
    if (formatBrushBtn_ != nullptr) {
        const QSignalBlocker blocker(formatBrushBtn_);
        formatBrushBtn_->setChecked(true);
    }
    clearViewportSelection();
    setStatusOverrideText(formatBrushBeamSource_
                              ? QCoreApplication::translate("CGCS", "格式刷已激活（样板：梁 %1，复制截面/弹性模量/密度）。点选或框选目标梁应用，Esc 退出。")
                                    .arg(formatBrushSourceId_)
                              : QCoreApplication::translate("CGCS", "格式刷已激活（样板：单元 %1，复制截面/弹性模量/密度/类型/%2）。点选或框选目标索杆应用，Esc 退出。")
                                    .arg(formatBrushSourceId_)
                                    .arg(formatBrushLineUpdate_.analysisType == 0
                                             ? QStringLiteral("初始内力")
                                             : QStringLiteral("初应变")));
}

void MainWindow::deactivateFormatBrush(bool announce) {
    if (!formatBrushActive_ && formatBrushBtn_ != nullptr && !formatBrushBtn_->isChecked()) {
        return;
    }
    formatBrushActive_ = false;
    formatBrushSourceId_ = 0;
    if (formatBrushBtn_ != nullptr) {
        const QSignalBlocker blocker(formatBrushBtn_);
        formatBrushBtn_->setChecked(false);
    }
    if (announce) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "格式刷已退出。"));
    }
}

void MainWindow::applyFormatBrushToPicked(const QVector<int>& elementIds,
                                          const QVector<int>& beamElementIds) {
    if (!formatBrushActive_) {
        return;
    }
    if (currentWorkspaceTab_ != ModellingTab) {
        deactivateFormatBrush(false);
        return;
    }

    if (formatBrushBeamSource_) {
        std::vector<int> targets;
        targets.reserve(beamElementIds.size());
        for (int beamId : beamElementIds) {
            if (beamId != formatBrushSourceId_) {
                targets.push_back(beamId);
            }
        }
        if (targets.empty()) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "格式刷：请点选或框选目标梁单元（样板为梁）。"));
            return;
        }
        if (!confirmAndPrepareModellingMutation(QStringLiteral("格式刷"))) {
            return;
        }
        int failedCount = 0;
        const int updatedCount = guiModel_.updateBeamElementsBatch(targets, formatBrushBeamUpdate_, &failedCount);
        if (updatedCount <= 0) {
            discardLatestModellingUndoSnapshot();
            setStatusOverrideText(QCoreApplication::translate("CGCS", "格式刷：目标梁单元无法更新。"));
            return;
        }
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        if (targets.size() >= 500) {
            refreshSceneModelBindings(false);
            refreshViewportSelectionVisuals();
            updateViewportDisplayOptions();
            updateTopContextBar();
        } else {
            refreshModelTreeView();
        }
        markProjectDirty();
        setStatusOverrideText(failedCount > 0
                                  ? QCoreApplication::translate("CGCS", "格式刷：已刷 %1 根梁，%2 根失败。继续刷其他单元，Esc 退出。")
                                        .arg(updatedCount)
                                        .arg(failedCount)
                                  : QCoreApplication::translate("CGCS", "格式刷：已刷 %1 根梁。继续刷其他单元，Esc 退出。")
                                        .arg(updatedCount));
        return;
    }

    std::vector<int> targets;
    targets.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (elementId == formatBrushSourceId_) {
            continue;
        }
        const gt::model::Element* element = guiModel_.findElement(elementId);
        if (element != nullptr && gt::model::isLineElement(*element) && !gt::model::isAxialSpring(*element)) {
            targets.push_back(elementId);
        }
    }
    if (targets.empty()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "格式刷：请点选或框选目标索/杆单元（样板为索/杆）。"));
        return;
    }
    if (!confirmAndPrepareModellingMutation(QStringLiteral("格式刷"))) {
        return;
    }
    int failedCount = 0;
    std::vector<int> updatedElementIds;
    const int updatedCount =
        guiModel_.updateLineElementsBatch(targets, formatBrushLineUpdate_, &failedCount, &updatedElementIds);
    if (updatedCount <= 0) {
        discardLatestModellingUndoSnapshot();
        setStatusOverrideText(QCoreApplication::translate("CGCS", "格式刷：目标单元无法更新。"));
        return;
    }
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    if (targets.size() >= 500) {
        refreshSceneModelBindings(false);
        refreshViewportSelectionVisuals();
        updateViewportDisplayOptions();
        updateTopContextBar();
    } else {
        refreshModelTreeView();
    }
    markProjectDirty();
    setStatusOverrideText(failedCount > 0
                              ? QCoreApplication::translate("CGCS", "格式刷：已刷 %1 个单元，%2 个失败。继续刷其他单元，Esc 退出。")
                                    .arg(updatedCount)
                                    .arg(failedCount)
                              : QCoreApplication::translate("CGCS", "格式刷：已刷 %1 个单元。继续刷其他单元，Esc 退出。")
                                    .arg(updatedCount));
}

void MainWindow::handleViewportBoxSelectionRequested(const QVector<int>& subnodeIds,
                                                     const QVector<int>& elementIds,
                                                     const QVector<int>& loadIds,
                                                     const QVector<int>& constraintIds,
                                                     const QVector<int>& superElementIds,
                                                     const QVector<int>& beamElementIds,
                                                     Qt::KeyboardModifiers modifiers,
                                                     bool pointPick) {
    if (viewport_ && viewport_->property("driveSelectionActive").toBool()) return;
    if (formatBrushActive_ && superElementDialog_ == nullptr) {
        Q_UNUSED(subnodeIds);
        Q_UNUSED(loadIds);
        Q_UNUSED(constraintIds);
        Q_UNUSED(superElementIds);
        Q_UNUSED(modifiers);
        Q_UNUSED(pointPick);
        applyFormatBrushToPicked(elementIds, beamElementIds);
        return;
    }
    if (superElementDialog_ != nullptr) {
        Q_UNUSED(elementIds);
        Q_UNUSED(loadIds);
        Q_UNUSED(constraintIds);
        Q_UNUSED(superElementIds);
        Q_UNUSED(beamElementIds);
        if (!subnodeIds.isEmpty()) {
            addSuperElementPickedSubnodes(subnodeIds, modifiers);
        } else {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "超级单元：请点选或框选节点。"));
        }
        return;
    }

    if (membraneCreationManager_ != nullptr && membraneCreationManager_->isOpen()) {
        if (!elementIds.isEmpty() || !beamElementIds.isEmpty()) {
            QString errorMessage;
            if (membraneCreationManager_->trySetBoundaryFromElements(elementIds, beamElementIds, &errorMessage)) {
                return;
            }
            if (!errorMessage.isEmpty()) {
                setStatusOverrideText(errorMessage);
                return;
            }
        }
    }

    if (elementCreationManager_ != nullptr && elementCreationManager_->isOpen()) {
        if (!subnodeIds.isEmpty()) {
            elementCreationManager_->setBatchSelectionFromBox(subnodeIds);
            return;
        }
    }

    if (loadCreationManager_ != nullptr && loadCreationManager_->isOpen()) {
        if (loadCreationManager_->isInflationMode()) {
            if (!elementIds.isEmpty()) {
                loadCreationManager_->setMembraneTargetsFromBoxSelection(elementIds);
            }
            return;
        }
        if (loadCreationManager_->isLineMode()) {
            if (!elementIds.isEmpty() || !beamElementIds.isEmpty()) {
                loadCreationManager_->setLineTargetsFromBoxSelection(elementIds, beamElementIds);
            }
            return;
        }
        if (!subnodeIds.isEmpty()) {
            loadCreationManager_->setTargetsFromBoxSelection(subnodeIds);
            return;
        }
    }

    if (constraintCreationManager_ != nullptr && constraintCreationManager_->isOpen()) {
        if (!subnodeIds.isEmpty()) {
            constraintCreationManager_->setSupportTargetsFromBoxSelection(subnodeIds);
            return;
        }
    }

    const gt::model::GuiModel* currentModel = activeTreeModel();
    if (currentModel == nullptr) {
        return;
    }

    constexpr int kLargeElementBoxSelectionThreshold = 300;
    constexpr int kLargeBeamBoxSelectionThreshold = 300;
    constexpr int kLargeNodeBoxSelectionThreshold = 300;
    constexpr int kLargeMixedBoxSelectionThreshold = 300;
    auto setLargeElementSelection = [this](const QVector<int>& selectedElementIds,
                                           const gt::model::GuiModel& model,
                                           const QString& statusText) {
        QVector<int> selectedSubnodeIds;
        selectedSubnodeIds.reserve(selectedElementIds.size() * 3);
        QSet<int> selectedSubnodeIdSet;
        selectedSubnodeIdSet.reserve(selectedElementIds.size() * 3);
        QSet<int> selectedElementIdSet(selectedElementIds.begin(), selectedElementIds.end());
        selectedElementIdSet.reserve(selectedElementIds.size());
        for (const gt::model::Element& element : model.elements()) {
            if (!selectedElementIdSet.contains(element.id)) {
                continue;
            }
            for (int subnodeId : element.subnodeIds) {
                if (subnodeId > 0 && !selectedSubnodeIdSet.contains(subnodeId)) {
                    selectedSubnodeIdSet.insert(subnodeId);
                    selectedSubnodeIds.push_back(subnodeId);
                }
            }
        }
        setLargeViewportLineSelection(selectedElementIds, selectedSubnodeIds);
        setStatusOverrideText(statusText.arg(largeSelectedElementIds_.size()));
    };
    const auto toQVector = [](const std::vector<int>& ids) {
        QVector<int> result;
        result.reserve(static_cast<qsizetype>(ids.size()));
        for (int id : ids) {
            result.push_back(id);
        }
        return result;
    };
    const bool onlyElementHits = subnodeIds.isEmpty()
                                 && !elementIds.isEmpty()
                                 && loadIds.isEmpty()
                                 && constraintIds.isEmpty()
                                 && superElementIds.isEmpty()
                                 && beamElementIds.isEmpty();
    if (onlyElementHits && elementIds.size() > kLargeElementBoxSelectionThreshold) {
        const std::vector<int> hitIds(elementIds.begin(), elementIds.end());
        const gt::model::ElementFamilyIdPartition partition =
            gt::model::partitionElementIdsByFamily(*currentModel, hitIds);
        const int populatedFamilyCount =
            (!partition.lineElementIds.empty() ? 1 : 0)
            + (!partition.membraneElementIds.empty() ? 1 : 0)
            + (!partition.contactElementIds.empty() ? 1 : 0);
        if (populatedFamilyCount == 1 && partition.missingElementIds.empty()) {
            if (!partition.lineElementIds.empty()) {
                setLargeElementSelection(toQVector(partition.lineElementIds),
                                         *currentModel,
                                         QCoreApplication::translate("CGCS", "已框选索杆单元：%1 个"));
            } else if (!partition.membraneElementIds.empty()) {
                setLargeElementSelection(toQVector(partition.membraneElementIds),
                                         *currentModel,
                                         QCoreApplication::translate("CGCS", "已框选膜单元：%1 个"));
            } else {
                setLargeElementSelection(toQVector(partition.contactElementIds),
                                         *currentModel,
                                         QCoreApplication::translate("CGCS", "已框选接触单元：%1 个"));
            }
            return;
        }
    }

    const bool onlyBeamHits = subnodeIds.isEmpty()
                              && elementIds.isEmpty()
                              && loadIds.isEmpty()
                              && constraintIds.isEmpty()
                              && superElementIds.isEmpty()
                              && !beamElementIds.isEmpty();
    if (onlyBeamHits && beamElementIds.size() > kLargeBeamBoxSelectionThreshold) {
        QVector<int> beamSubnodeIds;
        beamSubnodeIds.reserve(beamElementIds.size() * 2);
        QSet<int> beamSubnodeIdSet;
        beamSubnodeIdSet.reserve(beamElementIds.size() * 2);
        QSet<int> selectedBeamIdSet;
        selectedBeamIdSet.reserve(beamElementIds.size());
        for (int beamElementId : beamElementIds) {
            if (beamElementId > 0) {
                selectedBeamIdSet.insert(beamElementId);
            }
        }
        for (const gt::model::BeamElement& beamElement : currentModel->beamElements()) {
            if (!selectedBeamIdSet.contains(beamElement.id)) {
                continue;
            }
            for (int subnodeId : {beamElement.startSubnodeId, beamElement.endSubnodeId}) {
                if (subnodeId > 0 && !beamSubnodeIdSet.contains(subnodeId)) {
                    beamSubnodeIdSet.insert(subnodeId);
                    beamSubnodeIds.push_back(subnodeId);
                }
            }
        }
        setLargeViewportBeamSelection(beamElementIds, beamSubnodeIds);
        setStatusOverrideText(QCoreApplication::translate("CGCS", "已框选梁单元：%1 个").arg(largeSelectedBeamElementIds_.size()));
        return;
    }

    QVector<QPair<QString, QVector<ModelTreeModel::ItemRef>>> categories;
    QVector<int> boxOwnerIds;

    if (!subnodeIds.isEmpty()) {
        QVector<ModelTreeModel::ItemRef> refs;
        boxOwnerIds = ownerIdsFromSubnodeIds(*currentModel, subnodeIds);
        refs.reserve(boxOwnerIds.size());
        for (int id : boxOwnerIds) {
            refs.push_back({ModelTreeModel::ItemKind::GeneralizedNode, id});
        }
        categories.push_back({QStringLiteral("节点"), refs});
    }
    if (!elementIds.isEmpty()) {
        QVector<ModelTreeModel::ItemRef> lineRefs;
        QVector<ModelTreeModel::ItemRef> membraneRefs;
        QVector<ModelTreeModel::ItemRef> contactRefs;
        lineRefs.reserve(elementIds.size());
        membraneRefs.reserve(elementIds.size());
        contactRefs.reserve(elementIds.size());
        const std::vector<int> hitIds(elementIds.begin(), elementIds.end());
        const gt::model::ElementFamilyIdPartition partition =
            gt::model::partitionElementIdsByFamily(*currentModel, hitIds);
        const auto appendElementRefs = [](const std::vector<int>& ids,
                                          QVector<ModelTreeModel::ItemRef>* refs) {
            if (refs == nullptr) {
                return;
            }
            for (int id : ids) {
                refs->push_back({ModelTreeModel::ItemKind::Element, id});
            }
        };
        appendElementRefs(partition.lineElementIds, &lineRefs);
        appendElementRefs(partition.membraneElementIds, &membraneRefs);
        appendElementRefs(partition.contactElementIds, &contactRefs);
        if (!lineRefs.isEmpty()) {
            categories.push_back({QStringLiteral("索杆单元"), lineRefs});
        }
        if (!membraneRefs.isEmpty()) {
            categories.push_back({QStringLiteral("膜单元"), membraneRefs});
        }
        if (!contactRefs.isEmpty()) {
            categories.push_back({QStringLiteral("接触单元"), contactRefs});
        }
    }
    if (!loadIds.isEmpty()) {
        QVector<ModelTreeModel::ItemRef> refs;
        refs.reserve(loadIds.size());
        for (int id : loadIds) {
            refs.push_back(id <= -kLineLoadSelectionOffset
                               ? ModelTreeModel::ItemRef{ModelTreeModel::ItemKind::LineLoad,
                                                         -id - kLineLoadSelectionOffset}
                               : (id < 0
                                      ? ModelTreeModel::ItemRef{ModelTreeModel::ItemKind::SurfaceLoad, -id}
                                      : ModelTreeModel::ItemRef{ModelTreeModel::ItemKind::Load, id}));
        }
        categories.push_back({QStringLiteral("荷载"), refs});
    }
    if (!constraintIds.isEmpty()) {
        QVector<ModelTreeModel::ItemRef> refs;
        refs.reserve(constraintIds.size());
        for (int id : constraintIds) {
            refs.push_back({ModelTreeModel::ItemKind::Constraint, id});
        }
        categories.push_back({QStringLiteral("支座"), refs});
    }
    if (!superElementIds.isEmpty()) {
        QVector<ModelTreeModel::ItemRef> refs;
        refs.reserve(superElementIds.size());
        for (int id : superElementIds) {
            refs.push_back({ModelTreeModel::ItemKind::SuperElement, id});
        }
        categories.push_back({QStringLiteral("超级单元"), refs});
    }
    if (!beamElementIds.isEmpty()) {
        QVector<ModelTreeModel::ItemRef> refs;
        refs.reserve(beamElementIds.size());
        for (int id : beamElementIds) {
            refs.push_back({ModelTreeModel::ItemKind::BeamElement, id});
        }
        categories.push_back({QStringLiteral("梁单元"), refs});
    }

    if (categories.isEmpty()) {
        return;
    }

    QVector<ModelTreeModel::ItemRef> allRefs;
    QSet<qulonglong> allRefKeys;
    int allRefReserve = 0;
    for (const auto& category : categories) {
        allRefReserve += category.second.size();
    }
    allRefs.reserve(allRefReserve);
    allRefKeys.reserve(allRefReserve);
    for (const auto& category : categories) {
        for (const ModelTreeModel::ItemRef& itemRef : category.second) {
            const qulonglong key =
                (static_cast<qulonglong>(static_cast<unsigned int>(itemRef.kind)) << 32)
                | static_cast<unsigned int>(itemRef.id);
            if (!allRefKeys.contains(key)) {
                allRefKeys.insert(key);
                allRefs.push_back(itemRef);
            }
        }
    }

    int chosenIndex = 0;
    bool useAll = false;
    if (categories.size() > 1) {
        QStringList labels;
        labels.reserve(categories.size() + 1);
        labels.push_back(QCoreApplication::translate("CGCS", "全部（%1）").arg(allRefs.size()));
        for (const auto& category : categories) {
            labels.push_back(QStringLiteral("%1（%2）").arg(category.first).arg(category.second.size()));
        }

        QMessageBox prompt(this);
        prompt.setWindowTitle(QCoreApplication::translate("CGCS", "选择对象"));
        prompt.setText(QCoreApplication::translate("CGCS", "框选范围内包含多种对象类型，请选择要选中的类型。"));
        prompt.setIcon(QMessageBox::Question);
        QVector<QAbstractButton*> buttons;
        buttons.reserve(labels.size() + 1);
        for (const QString& label : labels) {
            buttons.push_back(prompt.addButton(label, QMessageBox::AcceptRole));
        }
        QAbstractButton* cancelButton = prompt.addButton(QCoreApplication::translate("CGCS", "取消"), QMessageBox::RejectRole);
        prompt.exec();
        if (prompt.clickedButton() == nullptr || prompt.clickedButton() == cancelButton) {
            return;
        }
        chosenIndex = buttons.indexOf(prompt.clickedButton());
        if (chosenIndex < 0) {
            return;
        }
        useAll = chosenIndex == 0;
        if (!useAll) {
            chosenIndex -= 1;
            if (chosenIndex < 0 || chosenIndex >= categories.size()) {
                return;
            }
        }
    }

    const bool clearExisting = !modifiers.testFlag(Qt::ShiftModifier)
                               && !modifiers.testFlag(Qt::ControlModifier);
    const QVector<ModelTreeModel::ItemRef>& selectedCategoryRefs =
        useAll ? allRefs : categories[chosenIndex].second;
    auto setLargeViewportSelectionFromRefs =
        [this, currentModel](const QVector<ModelTreeModel::ItemRef>& itemRefs,
                             const QString& statusText) -> bool {
        QVector<int> selectedOwnerIds;
        QVector<int> selectedElementIds;
        QVector<int> selectedBeamIds;
        QVector<int> selectedConstraintIds;
        QSet<int> selectedOwnerIdSet;
        QSet<int> selectedElementIdSet;
        QSet<int> selectedBeamIdSet;
        QSet<int> selectedConstraintIdSet;
        selectedOwnerIds.reserve(itemRefs.size());
        selectedElementIds.reserve(itemRefs.size());
        selectedBeamIds.reserve(itemRefs.size());
        selectedConstraintIds.reserve(itemRefs.size());
        selectedOwnerIdSet.reserve(itemRefs.size());
        selectedElementIdSet.reserve(itemRefs.size());
        selectedBeamIdSet.reserve(itemRefs.size());
        selectedConstraintIdSet.reserve(itemRefs.size());

        for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
            if (itemRef.id <= 0) {
                continue;
            }
            switch (itemRef.kind) {
            case ModelTreeModel::ItemKind::GeneralizedNode:
                if (!selectedOwnerIdSet.contains(itemRef.id)) {
                    selectedOwnerIdSet.insert(itemRef.id);
                    selectedOwnerIds.push_back(itemRef.id);
                }
                break;
            case ModelTreeModel::ItemKind::Element:
                if (!selectedElementIdSet.contains(itemRef.id)) {
                    selectedElementIdSet.insert(itemRef.id);
                    selectedElementIds.push_back(itemRef.id);
                }
                break;
            case ModelTreeModel::ItemKind::BeamElement:
                if (!selectedBeamIdSet.contains(itemRef.id)) {
                    selectedBeamIdSet.insert(itemRef.id);
                    selectedBeamIds.push_back(itemRef.id);
                }
                break;
            case ModelTreeModel::ItemKind::Constraint:
                if (!selectedConstraintIdSet.contains(itemRef.id)) {
                    selectedConstraintIdSet.insert(itemRef.id);
                    selectedConstraintIds.push_back(itemRef.id);
                }
                break;
            default:
                return false;
            }
        }

        QVector<int> selectedSubnodes;
        selectedSubnodes.reserve(selectedOwnerIds.size()
                                 + selectedElementIds.size() * 2
                                 + selectedBeamIds.size() * 2
                                 + selectedConstraintIds.size());
        QSet<int> selectedSubnodeIdSet;
        selectedSubnodeIdSet.reserve(selectedSubnodes.capacity());
        auto addSubnode = [&selectedSubnodes, &selectedSubnodeIdSet](int subnodeId) {
            if (subnodeId > 0 && !selectedSubnodeIdSet.contains(subnodeId)) {
                selectedSubnodeIdSet.insert(subnodeId);
                selectedSubnodes.push_back(subnodeId);
            }
        };
        for (int ownerId : selectedOwnerIds) {
            for (int subnodeId : currentModel->interactiveSubnodeIdsForOwner(ownerId)) {
                addSubnode(subnodeId);
            }
        }
        if (!selectedElementIdSet.isEmpty()) {
            for (const gt::model::Element& element : currentModel->elements()) {
                if (!selectedElementIdSet.contains(element.id)) {
                    continue;
                }
                for (int subnodeId : element.subnodeIds) {
                    addSubnode(subnodeId);
                }
            }
        }
        if (!selectedBeamIdSet.isEmpty()) {
            for (const gt::model::BeamElement& beamElement : currentModel->beamElements()) {
                if (!selectedBeamIdSet.contains(beamElement.id)) {
                    continue;
                }
                addSubnode(beamElement.startSubnodeId);
                addSubnode(beamElement.endSubnodeId);
            }
        }
        if (!selectedConstraintIdSet.isEmpty()) {
            for (const gt::model::Constraint& constraint : currentModel->constraints()) {
                if (!selectedConstraintIdSet.contains(constraint.id)) {
                    continue;
                }
                for (int subnodeId : constraint.subnodeIds) {
                    addSubnode(subnodeId);
                }
            }
        }

        setLargeViewportSelection(selectedOwnerIds,
                                  selectedElementIds,
                                  selectedBeamIds,
                                  selectedSubnodes,
                                  selectedConstraintIds);
        setStatusOverrideText(statusText.arg(itemRefs.size()));
        return true;
    };
    const bool selectedNodeOnly =
        !selectedCategoryRefs.isEmpty()
        && std::all_of(selectedCategoryRefs.begin(),
                       selectedCategoryRefs.end(),
                       [](const ModelTreeModel::ItemRef& itemRef) {
                           return itemRef.kind == ModelTreeModel::ItemKind::GeneralizedNode;
                       });
    if (selectedNodeOnly && selectedCategoryRefs.size() > kLargeNodeBoxSelectionThreshold) {
        QVector<int> selectedOwnerIds;
        selectedOwnerIds.reserve(selectedCategoryRefs.size());
        for (const ModelTreeModel::ItemRef& itemRef : selectedCategoryRefs) {
            if (itemRef.id > 0) {
                selectedOwnerIds.push_back(itemRef.id);
            }
        }
        QVector<int> selectedSubnodes = subnodeIds;
        if (selectedSubnodes.isEmpty()) {
            selectedSubnodes.reserve(selectedOwnerIds.size());
            QSet<int> seenSubnodeIds;
            seenSubnodeIds.reserve(selectedOwnerIds.size());
            for (int ownerId : selectedOwnerIds) {
                for (int subnodeId : currentModel->interactiveSubnodeIdsForOwner(ownerId)) {
                    if (subnodeId > 0 && !seenSubnodeIds.contains(subnodeId)) {
                        seenSubnodeIds.insert(subnodeId);
                        selectedSubnodes.push_back(subnodeId);
                    }
                }
            }
        }
        setLargeViewportSelection(selectedOwnerIds, {}, {}, selectedSubnodes);
        setStatusOverrideText(QCoreApplication::translate("CGCS", "已框选节点：%1 个").arg(selectedOwnerIds.size()));
        return;
    }

    if (useAll && selectedCategoryRefs.size() > kLargeMixedBoxSelectionThreshold) {
        if (setLargeViewportSelectionFromRefs(selectedCategoryRefs,
                                              QCoreApplication::translate("CGCS", "已框选对象：%1 个"))) {
            return;
        }
    }

    const bool selectedElementOnly =
        !selectedCategoryRefs.isEmpty()
        && std::all_of(selectedCategoryRefs.begin(),
                       selectedCategoryRefs.end(),
                       [](const ModelTreeModel::ItemRef& itemRef) {
                           return itemRef.kind == ModelTreeModel::ItemKind::Element;
                       });
    // A point pick uses a small crossing rectangle and can hit many overlapping elements.
    // Keep that multi-selection in the viewport instead of materializing every row in the tree.
    if (pointPick && selectedElementOnly && selectedCategoryRefs.size() > 1) {
        if (setLargeViewportSelectionFromRefs(selectedCategoryRefs,
                                              QCoreApplication::translate("CGCS", "已点选单元：%1 个"))) {
            return;
        }
    }
    if (selectedElementOnly && selectedCategoryRefs.size() > kLargeElementBoxSelectionThreshold) {
        std::vector<int> selectedElementIds;
        selectedElementIds.reserve(static_cast<std::size_t>(selectedCategoryRefs.size()));
        for (const ModelTreeModel::ItemRef& itemRef : selectedCategoryRefs) {
            if (itemRef.id > 0) {
                selectedElementIds.push_back(itemRef.id);
            }
        }
        const gt::model::ElementFamilyIdPartition partition =
            gt::model::partitionElementIdsByFamily(*currentModel, selectedElementIds);
        const int populatedFamilyCount =
            (!partition.lineElementIds.empty() ? 1 : 0)
            + (!partition.membraneElementIds.empty() ? 1 : 0)
            + (!partition.contactElementIds.empty() ? 1 : 0);
        if (populatedFamilyCount == 1 && partition.missingElementIds.empty()) {
            if (!partition.lineElementIds.empty()) {
                setLargeElementSelection(toQVector(partition.lineElementIds),
                                         *currentModel,
                                         QCoreApplication::translate("CGCS", "已框选索杆单元：%1 个"));
            } else if (!partition.membraneElementIds.empty()) {
                setLargeElementSelection(toQVector(partition.membraneElementIds),
                                         *currentModel,
                                         QCoreApplication::translate("CGCS", "已框选膜单元：%1 个"));
            } else {
                setLargeElementSelection(toQVector(partition.contactElementIds),
                                         *currentModel,
                                         QCoreApplication::translate("CGCS", "已框选接触单元：%1 个"));
            }
            return;
        }
    }

    const bool selectedBeamOnly =
        !selectedCategoryRefs.isEmpty()
        && std::all_of(selectedCategoryRefs.begin(),
                       selectedCategoryRefs.end(),
                       [](const ModelTreeModel::ItemRef& itemRef) {
                           return itemRef.kind == ModelTreeModel::ItemKind::BeamElement;
                       });
    if (pointPick && selectedBeamOnly && selectedCategoryRefs.size() > 1) {
        if (setLargeViewportSelectionFromRefs(selectedCategoryRefs,
                                              QCoreApplication::translate("CGCS", "已点选梁单元：%1 个"))) {
            return;
        }
    }
    if (selectedBeamOnly && selectedCategoryRefs.size() > kLargeBeamBoxSelectionThreshold) {
        QVector<int> selectedBeamIds;
        selectedBeamIds.reserve(selectedCategoryRefs.size());
        for (const ModelTreeModel::ItemRef& itemRef : selectedCategoryRefs) {
            if (itemRef.id > 0) {
                selectedBeamIds.push_back(itemRef.id);
            }
        }
        QVector<int> beamSubnodeIds;
        beamSubnodeIds.reserve(selectedBeamIds.size() * 2);
        QSet<int> beamSubnodeIdSet;
        beamSubnodeIdSet.reserve(selectedBeamIds.size() * 2);
        QSet<int> selectedBeamIdSet;
        selectedBeamIdSet.reserve(selectedBeamIds.size());
        for (int beamElementId : selectedBeamIds) {
            selectedBeamIdSet.insert(beamElementId);
        }
        for (const gt::model::BeamElement& beamElement : currentModel->beamElements()) {
            if (!selectedBeamIdSet.contains(beamElement.id)) {
                continue;
            }
            for (int subnodeId : {beamElement.startSubnodeId, beamElement.endSubnodeId}) {
                if (subnodeId > 0 && !beamSubnodeIdSet.contains(subnodeId)) {
                    beamSubnodeIdSet.insert(subnodeId);
                    beamSubnodeIds.push_back(subnodeId);
                }
            }
        }
        setLargeViewportBeamSelection(selectedBeamIds, beamSubnodeIds);
        setStatusOverrideText(QCoreApplication::translate("CGCS", "已框选梁单元：%1 个").arg(largeSelectedBeamElementIds_.size()));
        return;
    }
    if (selectedCategoryRefs.size() > kLargeMixedBoxSelectionThreshold
        && setLargeViewportSelectionFromRefs(selectedCategoryRefs,
                                             QCoreApplication::translate("CGCS", "已框选对象：%1 个"))) {
        return;
    }
    selectModelTreeItems(selectedCategoryRefs, clearExisting, true);
}

void MainWindow::handleModelTreeSelectionChanged(const QModelIndex& current, const QModelIndex& previous) {
    Q_UNUSED(previous);
    if (syncingSelection_) {
        return;
    }
    if (modelTreeModel_ == nullptr || !current.isValid()) {
        return;
    }

    const QVector<int> subnodeIds = selectedTreeSubnodeIds();
    if (subnodeIds.isEmpty()) {
        clearViewportSelection();
        return;
    }

    selectedSubnodeIds_ = subnodeIds;
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    if (superElementDialog_ != nullptr && editingSuperElementId_ == 0) {
        updateSuperElementDialogSelection(subnodeIds);
    }
    handleRealJointDialogSelectionChanged();
    refreshViewportSelectionVisuals();
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

void MainWindow::handleModelTreeSelectionChanged(const QItemSelection& selected, const QItemSelection& deselected) {
    Q_UNUSED(selected);
    Q_UNUSED(deselected);
    if (syncingSelection_) {
        return;
    }
    if (modelTreeModel_ == nullptr || modelTree_ == nullptr) {
        return;
    }

    const QVector<int> subnodeIds = selectedTreeSubnodeIds();
    selectedSubnodeIds_ = subnodeIds;
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    if (superElementDialog_ != nullptr && editingSuperElementId_ == 0) {
        updateSuperElementDialogSelection(subnodeIds);
    }
    handleRealJointDialogSelectionChanged();
    refreshViewportSelectionVisuals();
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

void MainWindow::handleViewportToolClicked() {
    auto* button = qobject_cast<QAbstractButton*>(sender());
    if (viewport_ == nullptr || button == nullptr) {
        return;
    }

    const QString tool = button->property("viewportTool").toString();
    if (tool == QStringLiteral("Sel")) {
        viewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Selection);
    } else if (tool == QStringLiteral("Pan")) {
        viewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Pan);
    } else if (tool == QStringLiteral("Rot")) {
        viewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    } else if (tool == QStringLiteral("Zoo")) {
        viewport_->setInteractionMode(SceneViewportWidget::InteractionMode::ZoomBox);
    } else if (tool == QStringLiteral("Fit")) {
        viewport_->fitView();
    } else if (tool == QStringLiteral("ISO") || tool == QStringLiteral("Iso")) {
        viewport_->setViewPreset(SceneViewportWidget::ViewPreset::Isometric);
    }
}

void MainWindow::handleViewportOverlayClicked() {
    auto* button = qobject_cast<QAbstractButton*>(sender());
    if (button != nullptr && button->property("overlayKey").toString() == QStringLiteral("RD")) {
        refreshSceneModelBindings();
        if (viewport_ != nullptr) {
            viewport_->update();
        }
        refreshContextInspector();
        return;
    }
    updateViewportDisplayOptions();
    if (button != nullptr
        && button->property("overlayKey").toString() == QStringLiteral("SEL")
        && button->isChecked()) {
        clearViewportSelection();
    } else if (button != nullptr && button->property("overlayKey").toString() == QStringLiteral("SEL")) {
        refreshPreviewForSelectionScalarRange();
    }
    if (button != nullptr && button->property("overlayKey").toString() == QStringLiteral("SL")) {
        refreshViewportPreviewOnly();
    }
}

void MainWindow::handleEditDesignTask() {
      if (currentWorkspaceTab_ != DesignTab) {
        QMessageBox::information(this,
                                 QStringLiteral("Design Task"),
                                 QStringLiteral("Design tasks are only available in the design workspace."));
            return;
    }

    if (currentDesignMode_ == TopologyMode) {
        ensureTopologyWorkflow();
    } else if (currentDesignMode_ == ParameterMode) {
        ensureParameterWorkflow();
    } else if (currentDesignMode_ == ShapeMode) {
        ensureShapeWorkflow();
    }

    gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
    if (task == nullptr) {
            const gt::design::ParameterDesignState& designState = currentDesignState();
        const QString defaultStep =
            currentDesignMode_ == TopologyMode ? QStringLiteral("topology")
            : currentDesignMode_ == ShapeMode ? QStringLiteral("selfstress")
                                              : QStringLiteral("equilibrium");
        const int defaultIdx = gt::design::findStepIndex(designState, defaultStep);
        if (defaultIdx >= 0) {
            task = &currentDesignState().tasks[defaultIdx];
        }
    }
    if (task == nullptr) {
            QMessageBox::warning(this,
                             QStringLiteral("Design Task"),
                             QStringLiteral("No design task is available."));
        return;
    }

    gt::design::ParameterDesignTask editableTask = *task;

    if (currentDesignMode_ == ParameterMode && editableTask.typeKey == QStringLiteral("initiallagrange")) {
        QMessageBox::information(this,
                                 QStringLiteral("Initial Lagrange Multipliers"),
                                 QStringLiteral("This optional step is generated automatically. Configure loads and solver settings in Equilibrium. Run it to estimate an initial guess, or run Equilibrium directly to start from zero multipliers."));
        return;
    }

    const int taskId = editableTask.id;
    const QString taskType = editableTask.typeKey;
    const QString taskStep = editableTask.stepKey;

    if (currentDesignMode_ == TopologyMode && editableTask.typeKey == QStringLiteral("topologyfinding")) {
        TopologyFindingTaskDialog dialog(this);
        dialog.setTask(editableTask);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask = dialog.resultTask();
    } else if (currentDesignMode_ == TopologyMode && editableTask.typeKey == QStringLiteral("forcefinding")) {
        ForceFindingTaskDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setOptions(editableTask.forceFindingOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        editableTask.forceFindingOptions = dialog.options();
        if (editableTask.name.trimmed().isEmpty()) {
            editableTask.name = QStringLiteral("Self-stress");
        }
    } else if (currentDesignMode_ == TopologyMode && editableTask.typeKey == QStringLiteral("applyprestress")) {
        const int forceTaskIdx = gt::design::findStepIndex(topologyDesignState_, QStringLiteral("selfstress"));
        const QString baseTaskName =
            forceTaskIdx >= 0 ? topologyDesignState_.tasks[forceTaskIdx].name : QStringLiteral("Selected self-stress task");
        ForceOptimizationDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setBaseTaskName(baseTaskName);
        dialog.setOptions(editableTask.selfStressOptimizationOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        editableTask.selfStressOptimizationOptions = dialog.options();
        if (editableTask.name.trimmed().isEmpty()) {
            editableTask.name = QStringLiteral("Force opt");
        }
    } else if (currentDesignMode_ == TopologyMode && editableTask.typeKey == QStringLiteral("formfinding")) {
        ParameterDesignTaskDialog dialog(this);
        std::vector<ParameterDesignTaskDialog::LoadGroupOption> groups;
        groups.reserve(guiModel_.loadGroups().size());
        for (const auto& group : guiModel_.loadGroups()) {
            groups.push_back({group.id, group.name, group.autoGenerated});
        }
        dialog.setLoadGroupOptions(groups);
        dialog.setTask(editableTask);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask = dialog.resultTask();
        editableTask.name = editableTask.name.trimmed().isEmpty() ? QStringLiteral("Equilibrium") : editableTask.name;
    } else if (currentDesignMode_ == TopologyMode && editableTask.typeKey == QStringLiteral("stabilityanalysis")) {
        StabilityTaskDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setOptions(editableTask.stabilityOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        if (editableTask.name.isEmpty()) {
            editableTask.name = QStringLiteral("Stability");
        }
        editableTask.stabilityOptions = dialog.options();
    } else if (currentDesignMode_ == ParameterMode && editableTask.typeKey == QStringLiteral("formfinding")) {
            ParameterDesignTaskDialog dialog(this);
            std::vector<ParameterDesignTaskDialog::LoadGroupOption> groups;
        groups.reserve(guiModel_.loadGroups().size());
        for (const auto& group : guiModel_.loadGroups()) {
            groups.push_back({group.id, group.name, group.autoGenerated});
        }
            dialog.setLoadGroupOptions(groups);
            dialog.setTask(editableTask);
            gt::ui::placeDialogTopRight(&dialog, this);
            if (dialog.exec() != QDialog::Accepted) {
                  return;
        }
            editableTask = dialog.resultTask();
        const int initialIdx = gt::design::findStepIndex(parameterDesignState_, QStringLiteral("initiallagrange"));
        if (initialIdx >= 0) {
            clearDesignTaskRuntimeData(parameterDesignState_.tasks[initialIdx]);
        }
    } else if (currentDesignMode_ == ParameterMode && editableTask.typeKey == QStringLiteral("stabilityanalysis")) {
        StabilityTaskDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setOptions(editableTask.stabilityOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        if (editableTask.name.isEmpty()) {
            editableTask.name = QStringLiteral("Stability");
        }
        editableTask.stabilityOptions = dialog.options();
    } else if (currentDesignMode_ == ShapeMode && editableTask.typeKey == QStringLiteral("forcefinding")) {
        ForceFindingTaskDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setOptions(editableTask.forceFindingOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        editableTask.forceFindingOptions = dialog.options();
        if (editableTask.name.trimmed().isEmpty()) {
            editableTask.name = QStringLiteral("Self-stress");
        }
    } else if (currentDesignMode_ == ShapeMode && editableTask.typeKey == QStringLiteral("applyprestress")) {
        const int forceTaskIdx = gt::design::findStepIndex(shapeDesignState_, QStringLiteral("selfstress"));
        const QString baseTaskName =
            forceTaskIdx >= 0 ? shapeDesignState_.tasks[forceTaskIdx].name : QStringLiteral("Selected self-stress task");
        ForceOptimizationDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setBaseTaskName(baseTaskName);
        dialog.setOptions(editableTask.selfStressOptimizationOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        editableTask.selfStressOptimizationOptions = dialog.options();
        if (editableTask.name.trimmed().isEmpty()) {
            editableTask.name = QStringLiteral("Force opt");
        }
    } else if (currentDesignMode_ == ShapeMode && editableTask.typeKey == QStringLiteral("formfinding")) {
            ParameterDesignTaskDialog dialog(this);
            std::vector<ParameterDesignTaskDialog::LoadGroupOption> groups;
        groups.reserve(guiModel_.loadGroups().size());
        for (const auto& group : guiModel_.loadGroups()) {
            groups.push_back({group.id, group.name, group.autoGenerated});
        }
            dialog.setLoadGroupOptions(groups);
            dialog.setTask(editableTask);
            gt::ui::placeDialogTopRight(&dialog, this);
            if (dialog.exec() != QDialog::Accepted) {
                  return;
        }
            editableTask = dialog.resultTask();
        editableTask.name = editableTask.name.trimmed().isEmpty() ? QStringLiteral("Equilibrium") : editableTask.name;
    } else if (currentDesignMode_ == ShapeMode && editableTask.typeKey == QStringLiteral("stabilityanalysis")) {
        StabilityTaskDialog dialog(this);
        dialog.setTaskName(editableTask.name);
        dialog.setOptions(editableTask.stabilityOptions);
        gt::ui::placeDialogTopRight(&dialog, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        editableTask.name = dialog.taskName().trimmed();
        if (editableTask.name.isEmpty()) {
            editableTask.name = QStringLiteral("Stability");
        }
        editableTask.stabilityOptions = dialog.options();
    } else {
        QMessageBox::information(this,
                                 QStringLiteral("Design Task"),
                                 QStringLiteral("This design step is not available yet."));
        return;
    }

    gt::design::ParameterDesignTask* updatedTask = findParameterDesignTask(taskId);
    if (updatedTask == nullptr) {
        QMessageBox::warning(this,
                             QStringLiteral("Design Task"),
                             QStringLiteral("The selected design task is no longer available."));
        return;
    }

    editableTask.id = taskId;
    editableTask.typeKey = taskType;
    editableTask.stepKey = taskStep;
    if (!confirmAndPrepareDesignMutation(QStringLiteral("Modify Design"))) {
        return;
    }
    *updatedTask = editableTask;
      refreshTaskTreeView();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Updated design task: %1").arg(updatedTask->name));
  }

void MainWindow::handleRunDesignTask() {
    applyTopSolverControlsToCurrentTask();

    if (currentWorkspaceTab_ != DesignTab) {
        QMessageBox::information(this,
                                 QStringLiteral("Design Task"),
                                 QStringLiteral("Design tasks are only available in the design workspace."));
        return;
    }

    if (currentDesignMode_ == TopologyMode) {
        ensureTopologyWorkflow();
    } else if (currentDesignMode_ == ParameterMode) {
        ensureParameterWorkflow();
    } else if (currentDesignMode_ == ShapeMode) {
        ensureShapeWorkflow();
    }

    gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
    if (task == nullptr) {
        const gt::design::ParameterDesignState& designState = currentDesignState();
        const QString defaultStep =
            currentDesignMode_ == TopologyMode ? QStringLiteral("topology")
            : currentDesignMode_ == ShapeMode ? QStringLiteral("selfstress")
                                              : QStringLiteral("equilibrium");
        const int defaultIdx = gt::design::findStepIndex(designState, defaultStep);
        if (defaultIdx >= 0) {
            task = &currentDesignState().tasks[defaultIdx];
        }
    }
    if (task == nullptr) {
        QMessageBox::warning(this,
                             QStringLiteral("Run Design"),
                             QStringLiteral("No design task is available."));
        return;
    }
    const int taskId = task->id;

    const bool shouldClearAnalysisResults = hasAnyAnalysisResultData();

    const QString workflowKey = currentDesignWorkflowKey();
    const bool resetDesignedModelToModelling =
        (currentDesignMode_ == TopologyMode && task->typeKey == QStringLiteral("topologyfinding"))
        || (currentDesignMode_ == ParameterMode && task->typeKey == QStringLiteral("initiallagrange"))
        || (currentDesignMode_ == ParameterMode && task->typeKey == QStringLiteral("formfinding"))
        || (currentDesignMode_ == ShapeMode
            && task->typeKey == QStringLiteral("forcefinding"));
    const QString confirmationTitle = QCoreApplication::translate("CGCS", "运行设计");
    const QString confirmationMessage =
        currentDesignMode_ == TopologyMode
            ? QStringLiteral("运行该任务会清除当前基于拓扑的设计模型及其下游结果，并从建模模型重新开始。是否继续？")
        : currentDesignMode_ == ShapeMode
            ? QStringLiteral("运行该任务会清除当前基于形状的设计模型及其下游结果，并从建模模型重新开始。是否继续？")
            : QStringLiteral("运行该任务会清除当前基于参数的设计模型及其下游结果，并从建模模型重新开始。是否继续？");
    if (!prepareDesignTaskExecution(*task,
                                    workflowKey,
                                    resetDesignedModelToModelling,
                                    shouldClearAnalysisResults,
                                    confirmationTitle,
                                    confirmationMessage)) {
        return;
    }
    task = findParameterDesignTask(taskId);
    if (task == nullptr) {
        QMessageBox::warning(this,
                             QStringLiteral("Run Design"),
                             QStringLiteral("The selected design task is no longer available."));
        return;
    }
    clearModellingUndoHistory();

    if (currentDesignMode_ == TopologyMode) {
        if (task->typeKey == QStringLiteral("topologyfinding")) {
            startBackgroundTopologyFindingTask(*task);
        } else if (task->typeKey == QStringLiteral("forcefinding")) {
            executeTopologyForceFindingTask(*task);
        } else if (task->typeKey == QStringLiteral("applyprestress")) {
            executeTopologyForceOptimizationTask(*task);
        } else if (task->typeKey == QStringLiteral("formfinding")) {
            startBackgroundDesignFormFindingTask(*task,
                                                 QStringLiteral("topology"),
                                                 topologyDesignState_,
                                                 QStringLiteral("拓扑流程平衡求解"),
                                                 QStringLiteral("Topology"));
        } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
            startBackgroundDesignStabilityTask(*task,
                                               QStringLiteral("topology"),
                                               topologyDesignState_,
                                               QStringLiteral("拓扑流程稳定性分析"),
                                               QStringLiteral("Topology"));
        } else {
            QMessageBox::information(this,
                                     QStringLiteral("Run Design"),
                                     QStringLiteral("This topology-design step is not available yet."));
        }
        return;
    }

    if (currentDesignMode_ == ParameterMode) {
        if (task->typeKey == QStringLiteral("initiallagrange")) {
            executeParameterInitialLagrangeTask(*task);
        } else if (task->typeKey == QStringLiteral("formfinding")) {
            startBackgroundDesignFormFindingTask(*task,
                                                 QStringLiteral("parameter"),
                                                 parameterDesignState_,
                                                 QStringLiteral("参数流程平衡求解"),
                                                 QStringLiteral("Parameter"));
        } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
            startBackgroundDesignStabilityTask(*task,
                                               QStringLiteral("parameter"),
                                               parameterDesignState_,
                                               QStringLiteral("参数流程稳定性分析"),
                                               QStringLiteral("Parameter"));
        } else {
            QMessageBox::information(this,
                                     QStringLiteral("Run Design"),
                                     QStringLiteral("This parameter-design step is not available yet."));
        }
        return;
    }

    if (currentDesignMode_ == ShapeMode) {
        if (task->typeKey == QStringLiteral("forcefinding")) {
            executeShapeForceFindingTask(*task);
        } else if (task->typeKey == QStringLiteral("applyprestress")) {
            executeShapeForceOptimizationTask(*task);
        } else if (task->typeKey == QStringLiteral("formfinding")) {
            startBackgroundDesignFormFindingTask(*task,
                                                 QStringLiteral("shape"),
                                                 shapeDesignState_,
                                                 QStringLiteral("形状流程平衡求解"),
                                                 QStringLiteral("Shape"));
        } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
            startBackgroundDesignStabilityTask(*task,
                                               QStringLiteral("shape"),
                                               shapeDesignState_,
                                               QStringLiteral("形状流程稳定性分析"),
                                               QStringLiteral("Shape"));
        } else {
            QMessageBox::information(this,
                                     QStringLiteral("Run Design"),
                                     QStringLiteral("This shape-design step is not available yet."));
        }
        return;
    }

    QMessageBox::information(this,
                             QStringLiteral("Run Design"),
                             QStringLiteral("This design workflow is not wired yet."));
}

void MainWindow::updateWorkspaceUi() {
    // 几何工作区的状态跟随当前工作区（有些操作直接改 currentWorkspaceTab_，统一在这里同步）。
    const bool isGeometry = currentWorkspaceTab_ == GeometryTab;
    if (geometryWorkbench_ != nullptr && geometryWorkbench_->isActive() != isGeometry) {
        // 切换工作区前把两边对上（建模中移动/复制的刚体带到几何，几何的修改带到刚体）。
        reconcileGeometry();
        geometryWorkbench_->setActive(isGeometry);
    }
    if (workspaceTabGroup_ != nullptr) {
        if (QAbstractButton* button = workspaceTabGroup_->button(currentWorkspaceTab_); button != nullptr && !button->isChecked()) {
            button->setChecked(true);
        }
    }
    if (topToolbarStack_ != nullptr) {
        topToolbarStack_->setCurrentIndex(currentWorkspaceTab_);
    }
    attachSolverControlPanelToCurrentToolbar();

    const bool isDesign = currentWorkspaceTab_ == DesignTab;
    const bool isAnalysis = currentWorkspaceTab_ == AnalysisTab;

    if (designTreeToggleBar_ != nullptr) {
        designTreeToggleBar_->setVisible(isDesign);
    }

    if (modelTree_ != nullptr && taskTree_ != nullptr) {
        const bool showTaskTree = isDesign || isAnalysis;
        modelTree_->setVisible(!showTaskTree);
        taskTree_->setVisible(showTaskTree);
    }
    // 几何工作区：左侧是命令栏（不要项目浏览器），右侧不要属性栏。
    if (leftInfoPanel_ != nullptr) {
        leftInfoPanel_->setVisible(!isGeometry);
    }
    if (contextInspectorPanel_ != nullptr) {
        contextInspectorPanel_->setVisible(!isGeometry);
    }
    if (geometryCommandPanel_ != nullptr) {
        geometryCommandPanel_->setVisible(isGeometry);
    }
    if (geometryWorkbench_ != nullptr && isGeometry) {
        geometryWorkbench_->focusCommandLine();
    }
    refreshGeometryDisplayState();
    if (leftInfoPanel_ != nullptr) {
        leftInfoPanel_->setFixedWidth(gt::ui::dp(kProjectBrowserWidthDp));
    }

    refreshTaskTreeView();
    updateDesignTreeUi();
    updateUtilityRailUi();
    updateTopSolverControls();
    refreshSceneModelBindings();
    updateDrivenAnimationUi();
    updateWorkspaceChrome();
    updateViewportDisplayOptions();
    updateViewportExportButtonsUi();
    refreshContextInspector();
}

void MainWindow::updateUtilityRailUi() {
    const bool isModelling = currentWorkspaceTab_ == ModellingTab;
    const bool isDesign = currentWorkspaceTab_ == DesignTab;
    const bool isAnalysis = currentWorkspaceTab_ == AnalysisTab;
    const bool isGeometry = currentWorkspaceTab_ == GeometryTab;
    const bool hasGeometrySelection = isGeometry && geometryWorkbench_ != nullptr && !geometryWorkbench_->selectedObjectIds().isEmpty();

    if (utilityMoveBtn_ != nullptr) utilityMoveBtn_->setEnabled(isModelling || isGeometry);
    if (utilityCopyBtn_ != nullptr) utilityCopyBtn_->setEnabled(isModelling || isGeometry);
    if (formatBrushBtn_ != nullptr) formatBrushBtn_->setEnabled(isModelling);
    if (utilityGroupBtn_ != nullptr) utilityGroupBtn_->setEnabled(isModelling);

    const bool hasModelSelection = !currentSelectedItemRefs().isEmpty()
                                   || !largeSelectedElementIds_.isEmpty()
                                   || !largeSelectedBeamElementIds_.isEmpty()
                                   || !largeSelectedConstraintIds_.isEmpty();
    bool hasAvailableDesignTask = selectedParameterDesignTask() != nullptr;
    if (!hasAvailableDesignTask && isDesign) {
        const gt::design::ParameterDesignState& designState = currentDesignState();
        hasAvailableDesignTask = !designState.tasks.isEmpty();
    }
    const bool hasAnalysisTask = selectedAnalysisTask() != nullptr;

    if (utilityEditBtn_ != nullptr) {
        utilityEditBtn_->setEnabled(isModelling
                                    || (isDesign && hasAvailableDesignTask)
                                    || (isAnalysis && hasAnalysisTask)
                                    || hasGeometrySelection);
    }
    if (utilityDeleteBtn_ != nullptr) {
        utilityDeleteBtn_->setEnabled((isModelling && hasModelSelection)
                                      || (isAnalysis && hasAnalysisTask)
                                      || hasGeometrySelection);
    }
    if (utilityDeleteUnusedNodesBtn_ != nullptr) {
        utilityDeleteUnusedNodesBtn_->setEnabled(isModelling && !guiModel_.generalizedNodes().empty());
    }
    if (utilityClearBtn_ != nullptr) {
        utilityClearBtn_->setEnabled(isModelling || isDesign || isAnalysis
                                     || (isGeometry && geometryWorkbench_ != nullptr && !geometryWorkbench_->isEmpty()));
    }
    if (utilityToolboxBtn_ != nullptr) {
        utilityToolboxBtn_->setEnabled(true);
        const QSignalBlocker blocker(utilityToolboxBtn_);
        utilityToolboxBtn_->setChecked(toolboxDock_ != nullptr && toolboxDock_->isVisible());
    }
}

bool MainWindow::currentTaskSupportsTopSolverControls() const {
    if (currentWorkspaceTab_ == DesignTab) {
        const gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        if (task == nullptr) {
            const gt::design::ParameterDesignState& designState = currentDesignState();
            const QString defaultStep =
                currentDesignMode_ == TopologyMode ? QStringLiteral("topology")
                : currentDesignMode_ == ShapeMode ? QStringLiteral("selfstress")
                                                  : QStringLiteral("equilibrium");
            const int defaultIdx = gt::design::findStepIndex(designState, defaultStep);
            if (defaultIdx >= 0) {
                task = &designState.tasks[defaultIdx];
            }
        }
        return task != nullptr && task->typeKey == QStringLiteral("formfinding");
    }

    if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        return task != nullptr
               && (task->typeKey == QStringLiteral("static")
                   || task->typeKey == QStringLiteral("drivensimulation")
                   || task->typeKey == QStringLiteral("modal")
                   || task->typeKey == QStringLiteral("globalstability"));
    }

    return false;
}

void MainWindow::handleTopSolverAdvancedSettings() {
    if (!currentTaskSupportsTopSolverControls()) {
        return;
    }
    updateTopSolverControls();

    int remeshTaskId = 0;
    bool remeshEnabled = false;
    const QString remeshWorkflowKey = currentWorkspaceTab_ == DesignTab
                                         ? currentDesignWorkflowKey() : QString();
    auto currentTaskSolverAlgorithm = [this, &remeshTaskId, &remeshEnabled]() {
        QString algorithm = QStringLiteral("improved_lm");
        if (currentWorkspaceTab_ == DesignTab) {
            const gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
            if (task == nullptr) {
                const gt::design::ParameterDesignState& designState = currentDesignState();
                const QString defaultStep =
                    currentDesignMode_ == TopologyMode ? QStringLiteral("topology")
                    : currentDesignMode_ == ShapeMode ? QStringLiteral("selfstress")
                                                      : QStringLiteral("equilibrium");
                const int defaultIdx = gt::design::findStepIndex(designState, defaultStep);
                if (defaultIdx >= 0) {
                    task = &designState.tasks[defaultIdx];
                }
            }
            if (task != nullptr && task->typeKey == QStringLiteral("formfinding")) {
                algorithm = task->formFindingOptions.solverAlgorithm;
                remeshTaskId = task->id;
                remeshEnabled = task->formFindingOptions.remeshMembranesBetweenHomotopyStages;
            }
        } else if (currentWorkspaceTab_ == AnalysisTab) {
            const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
            if (task != nullptr && (task->typeKey == QStringLiteral("static")
                                    || task->typeKey == QStringLiteral("modal")
                                    || task->typeKey == QStringLiteral("globalstability"))) {
                algorithm = task->options.solverAlgorithm;
            } else if (task != nullptr && task->typeKey == QStringLiteral("drivensimulation")) {
                algorithm = task->drivenOptions.solverAlgorithm;
            }
        }
        return gt::analysis::normalizedFormFindingAlgorithm(algorithm);
    };

    const QString algorithm = currentTaskSolverAlgorithm();
    const bool showLmParameters = algorithm != QStringLiteral("damped_newton");
    const bool showHomotopyParameters = algorithm == QStringLiteral("lm_membrane");
    const bool showRemeshOption = showHomotopyParameters && remeshTaskId > 0;
    if (!showHomotopyParameters) {
        topSolverAdvancedOverrides_.membraneHomotopyFactors.clear();
    }

    auto formatScientificText = [](double value) {
        QString text = QString::number(value, 'e', 6);
        text.replace(QStringLiteral("e+0"), QStringLiteral("e"));
        text.replace(QStringLiteral("e+"), QStringLiteral("e"));
        text.replace(QStringLiteral("e-0"), QStringLiteral("e-"));
        return text;
    };

    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "\u9ad8\u7ea7\u6c42\u89e3\u8bbe\u7f6e"));
    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(14), gt::ui::dp(16), gt::ui::dp(12));
    layout->setSpacing(gt::ui::dp(10));

    auto* form = new QFormLayout();
    form->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    form->setFormAlignment(Qt::AlignLeft | Qt::AlignTop);
    form->setHorizontalSpacing(gt::ui::dp(10));
    form->setVerticalSpacing(gt::ui::dp(8));

    auto* scientificValidator = new QDoubleValidator(1.0e-18, 1.0e12, 12, &dialog);
    scientificValidator->setNotation(QDoubleValidator::ScientificNotation);
    scientificValidator->setLocale(QLocale::c());

    auto* initialLambdaEdit = new QLineEdit(&dialog);
    initialLambdaEdit->setValidator(scientificValidator);
    initialLambdaEdit->setText(formatScientificText(topSolverAdvancedOverrides_.initialLambda));
    initialLambdaEdit->setMinimumWidth(gt::ui::dp(180));
    initialLambdaEdit->setToolTip(QCoreApplication::translate("CGCS", "LM \u963b\u5c3c\u53c2\u6570\u521d\u59cb\u503c"));
    initialLambdaEdit->setVisible(showLmParameters);

    auto* minLambdaEdit = new QLineEdit(&dialog);
    minLambdaEdit->setValidator(scientificValidator);
    minLambdaEdit->setText(formatScientificText(topSolverAdvancedOverrides_.minLambda));
    minLambdaEdit->setMinimumWidth(gt::ui::dp(180));
    minLambdaEdit->setToolTip(QCoreApplication::translate("CGCS", "LM \u963b\u5c3c\u53c2\u6570\u6700\u5c0f\u503c"));
    minLambdaEdit->setVisible(showLmParameters);

    const std::vector<double> homotopyFactors =
        topSolverAdvancedOverrides_.membraneHomotopyFactors.empty()
            ? defaultMembraneHomotopyFactors()
            : topSolverAdvancedOverrides_.membraneHomotopyFactors;
    auto* homotopyEdit = new QLineEdit(&dialog);
    homotopyEdit->setText(formatHomotopyFactorsText(homotopyFactors));
    homotopyEdit->setMinimumWidth(gt::ui::dp(280));
    homotopyEdit->setToolTip(QCoreApplication::translate("CGCS", "\u7d22\u819c\u627e\u5f62\u540c\u4f26 k \u7cfb\u6570\uff0c\u9017\u53f7\u6216\u7a7a\u683c\u5206\u9694\uff1b\u672b\u5c3e\u4f1a\u81ea\u52a8\u8865 0"));
    homotopyEdit->setVisible(showHomotopyParameters);

    auto* remeshCheck = new QCheckBox(QCoreApplication::translate("CGCS", "重划膜网格"), &dialog);
    remeshCheck->setObjectName(QStringLiteral("remeshMembranesBetweenHomotopyStages"));
    remeshCheck->setToolTip(QStringLiteral(
        "同伦阶段之间，仅重划质量变差或出现翻折的 type0 膜区域；质量良好的区域保留原网格。\n"
        "重划会改变膜单元与自由内点编号，引用旧膜单元的后续任务（如空气驱动气室）需重新选择。\n"
        "随工程保存，默认关闭。"));
    remeshCheck->setChecked(remeshEnabled);
    remeshCheck->setVisible(showRemeshOption);

    if (showLmParameters) {
        form->addRow(QCoreApplication::translate("CGCS", "LM \u521d\u59cb lambda"), initialLambdaEdit);
        form->addRow(QCoreApplication::translate("CGCS", "LM \u6700\u5c0f lambda"), minLambdaEdit);
    }
    if (showHomotopyParameters) {
        form->addRow(QCoreApplication::translate("CGCS", "\u540c\u4f26 k"), homotopyEdit);
    }
    if (showRemeshOption) {
        form->addRow(QString(), remeshCheck);
    }
    if (!showLmParameters && !showHomotopyParameters) {
        auto* emptyLabel = new QLabel(QCoreApplication::translate("CGCS", "\u5f53\u524d\u7b97\u6cd5\u6ca1\u6709\u53ef\u8bbe\u7f6e\u7684\u9ad8\u7ea7\u53c2\u6570\u3002"), &dialog);
        emptyLabel->setStyleSheet(QStringLiteral("color: #8a97a4;"));
        layout->addWidget(emptyLabel);
    }
    layout->addLayout(form);

    auto* note = new QLabel(QCoreApplication::translate("CGCS", "\u8fd9\u4e9b\u8bbe\u7f6e\u53ea\u5f71\u54cd\u4e0b\u4e00\u6b21\u9876\u90e8\u8fd0\u884c\uff0c\u6c42\u89e3\u7ed3\u675f\u540e\u81ea\u52a8\u6062\u590d\u9ed8\u8ba4\u3002"), &dialog);
    if (showRemeshOption) {
        note->setText(QCoreApplication::translate("CGCS", "LM、同伦参数：仅下次运行\n膜网格重划：随工程保存"));
    }
    note->setWordWrap(true);
    note->setStyleSheet(QStringLiteral("color: #8a97a4;"));
    layout->addWidget(note);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel | QDialogButtonBox::RestoreDefaults,
                                         Qt::Horizontal,
                                         &dialog);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    if (QPushButton* restoreButton = buttons->button(QDialogButtonBox::RestoreDefaults)) {
        restoreButton->setText(QCoreApplication::translate("CGCS", "\u9ed8\u8ba4"));
        connect(restoreButton, &QPushButton::clicked, &dialog, [&]() {
            initialLambdaEdit->setText(formatScientificText(1.0e-3));
            minLambdaEdit->setText(formatScientificText(gt::analysis::defaultLmMinLambda()));
            homotopyEdit->setText(formatHomotopyFactorsText(defaultMembraneHomotopyFactors()));
            remeshCheck->setChecked(false);
        });
    }

    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    double initialLambdaValue = topSolverAdvancedOverrides_.initialLambda;
    double minLambdaValue = topSolverAdvancedOverrides_.minLambda;
    if (showLmParameters) {
        bool initialOk = false;
        bool minOk = false;
        initialLambdaValue = QLocale::c().toDouble(initialLambdaEdit->text().trimmed(), &initialOk);
        minLambdaValue = QLocale::c().toDouble(minLambdaEdit->text().trimmed(), &minOk);
        if (!initialOk || !minOk || !(initialLambdaValue > 0.0) || !(minLambdaValue > 0.0)) {
            QMessageBox::warning(this,
                                 QCoreApplication::translate("CGCS", "\u9ad8\u7ea7\u6c42\u89e3\u8bbe\u7f6e"),
                                 QCoreApplication::translate("CGCS", "LM lambda \u53c2\u6570\u683c\u5f0f\u65e0\u6548\uff0c\u8bf7\u8f93\u5165\u6b63\u6570\uff0c\u652f\u6301 1e-3 \u8fd9\u6837\u7684\u79d1\u5b66\u8ba1\u6570\u6cd5\u3002"));
            return;
        }
    }

    std::vector<double> parsedHomotopy;
    if (showHomotopyParameters) {
        bool homotopyOk = false;
        parsedHomotopy = parseHomotopyFactorsText(homotopyEdit->text(), &homotopyOk);
        if (!homotopyOk) {
            QMessageBox::warning(this,
                                 QCoreApplication::translate("CGCS", "\u9ad8\u7ea7\u6c42\u89e3\u8bbe\u7f6e"),
                                 QCoreApplication::translate("CGCS", "\u540c\u4f26 k \u53c2\u6570\u683c\u5f0f\u65e0\u6548\uff0c\u8bf7\u8f93\u5165\u975e\u8d1f\u6570\u5b57\uff0c\u5e76\u7528\u9017\u53f7\u3001\u5206\u53f7\u6216\u7a7a\u683c\u5206\u9694\u3002"));
            return;
        }
    }

    if (showRemeshOption) {
        // Resolve the task again after the modal event loop; a background job
        // may have updated its workflow while this dialog was open.
        auto* state = designStateForWorkflow(remeshWorkflowKey);
        const int index = state != nullptr ? gt::design::findTaskIndex(*state, remeshTaskId) : -1;
        if (index >= 0 && state->tasks[index].typeKey == QStringLiteral("formfinding")) {
            auto& options = state->tasks[index].formFindingOptions;
            if (options.remeshMembranesBetweenHomotopyStages != remeshCheck->isChecked()) {
                options.remeshMembranesBetweenHomotopyStages = remeshCheck->isChecked();
                markProjectDirty();
            }
        }
    }

    topSolverAdvancedOverrides_.initialLambda = initialLambdaValue;
    topSolverAdvancedOverrides_.minLambda = gt::analysis::normalizedLmMinLambda(minLambdaValue);
    topSolverAdvancedOverrides_.membraneHomotopyFactors =
        showHomotopyParameters ? std::move(parsedHomotopy) : std::vector<double>{};
    topSolverAdvancedOverrides_.custom = true;
    if (topSolverAdvancedBtn_ != nullptr) {
        topSolverAdvancedBtn_->setChecked(true);
        topSolverAdvancedBtn_->setToolTip(QCoreApplication::translate("CGCS", "高级求解设置（临时参数已设置）"));
    }
    setStatusOverrideText(showRemeshOption
        ? QCoreApplication::translate("CGCS", "膜网格设置已保存；LM 与同伦参数仅下次运行生效。")
        : QCoreApplication::translate("CGCS", "高级求解设置已设置，仅下次运行生效。"));
}

void MainWindow::resetTopSolverAdvancedOverrides() {
    topSolverAdvancedOverrides_ = SolverAdvancedOverrides{};
    if (topSolverAdvancedBtn_ != nullptr) {
        topSolverAdvancedBtn_->setChecked(false);
        topSolverAdvancedBtn_->setToolTip(QCoreApplication::translate("CGCS", "高级求解设置"));
    }
}

void MainWindow::applyTopSolverAdvancedOverrides(gt::analysis::FormFindingOptions* options) const {
    if (options == nullptr || !topSolverAdvancedOverrides_.custom) {
        return;
    }
    const QString algorithm = gt::analysis::normalizedFormFindingAlgorithm(options->solverAlgorithm);
    if (algorithm != QStringLiteral("damped_newton")) {
        options->initialLambda = topSolverAdvancedOverrides_.initialLambda;
        options->minLambda = gt::analysis::normalizedLmMinLambda(topSolverAdvancedOverrides_.minLambda);
    }
    options->membraneHomotopyFactors =
        algorithm == QStringLiteral("lm_membrane")
            ? topSolverAdvancedOverrides_.membraneHomotopyFactors
            : std::vector<double>{};
}

void MainWindow::applyTopSolverAdvancedOverrides(gt::analysis::DrivenSimulationOptions* options) const {
    if (options == nullptr || !topSolverAdvancedOverrides_.custom) {
        return;
    }
    const QString algorithm = gt::analysis::normalizedFormFindingAlgorithm(options->solverAlgorithm);
    if (algorithm != QStringLiteral("damped_newton")) {
        options->initialLambda = topSolverAdvancedOverrides_.initialLambda;
        options->minLambda = gt::analysis::normalizedLmMinLambda(topSolverAdvancedOverrides_.minLambda);
    }
    options->membraneHomotopyFactors =
        algorithm == QStringLiteral("lm_membrane")
            ? topSolverAdvancedOverrides_.membraneHomotopyFactors
            : std::vector<double>{};
}

void MainWindow::updateTopSolverControls() {
    if (topSolverAlgorithmCombo_ == nullptr
        || topSolverToleranceEdit_ == nullptr
        || topRunBtn_ == nullptr) {
        return;
    }

    syncingTopSolverControls_ = true;
    const bool supportsSolverControls = currentTaskSupportsTopSolverControls();
    QString algorithm = QStringLiteral("improved_lm");
    double tolerance = 1.0e-6;
    bool autoTolerance = true;
    bool hasRunnableTask = false;

    if (currentWorkspaceTab_ == DesignTab) {
        const gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        if (task == nullptr) {
            const gt::design::ParameterDesignState& designState = currentDesignState();
            const QString defaultStep =
                currentDesignMode_ == TopologyMode ? QStringLiteral("topology")
                : currentDesignMode_ == ShapeMode ? QStringLiteral("selfstress")
                                                  : QStringLiteral("equilibrium");
            const int defaultIdx = gt::design::findStepIndex(designState, defaultStep);
            if (defaultIdx >= 0) {
                task = &designState.tasks[defaultIdx];
            }
        }
        hasRunnableTask = task != nullptr;
        if (task != nullptr && task->typeKey == QStringLiteral("formfinding")) {
            algorithm = task->formFindingOptions.solverAlgorithm;
            autoTolerance = task->formFindingOptions.autoResidualTolerance;
            tolerance = task->formFindingOptions.residualTolerance > 0.0
                            ? task->formFindingOptions.residualTolerance
                            : tolerance;
        }
    } else if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        hasRunnableTask = task != nullptr;
        if (task != nullptr && task->typeKey == QStringLiteral("static")) {
            algorithm = task->options.solverAlgorithm;
            autoTolerance = task->options.autoResidualTolerance;
            tolerance = task->options.residualTolerance > 0.0
                            ? task->options.residualTolerance
                            : tolerance;
        } else if (task != nullptr && (task->typeKey == QStringLiteral("modal")
                                       || task->typeKey == QStringLiteral("globalstability"))) {
            algorithm = task->options.solverAlgorithm;
            autoTolerance = task->options.autoResidualTolerance;
            tolerance = task->options.residualTolerance > 0.0
                            ? task->options.residualTolerance
                            : tolerance;
        } else if (task != nullptr && task->typeKey == QStringLiteral("drivensimulation")) {
            algorithm = task->drivenOptions.solverAlgorithm;
            autoTolerance = task->drivenOptions.autoResidualTolerance;
            tolerance = task->drivenOptions.residualTolerance > 0.0
                            ? task->drivenOptions.residualTolerance
                            : tolerance;
        }
    }

    const QString normalizedAlgorithm = gt::analysis::normalizedFormFindingAlgorithm(algorithm);
    const int algorithmIndex = topSolverAlgorithmCombo_->findData(normalizedAlgorithm);
    topSolverAlgorithmCombo_->setCurrentIndex(algorithmIndex >= 0 ? algorithmIndex : 1);
    topSolverToleranceEdit_->setText(formatSolverTolerance(tolerance));
    if (topSolverAutoToleranceCheck_ != nullptr) {
        topSolverAutoToleranceCheck_->setChecked(autoTolerance);
    }
    topSolverToleranceEdited_ = false;

    topSolverAlgorithmCombo_->setEnabled(supportsSolverControls);
    topSolverToleranceEdit_->setEnabled(supportsSolverControls);
    if (topSolverAutoToleranceCheck_ != nullptr) {
        topSolverAutoToleranceCheck_->setEnabled(supportsSolverControls);
    }
    if (topSolverAdvancedBtn_ != nullptr) {
        const bool advancedAppliesToCurrentAlgorithm =
            topSolverAdvancedOverrides_.custom
            && (normalizedAlgorithm != QStringLiteral("damped_newton")
                || (normalizedAlgorithm == QStringLiteral("lm_membrane")
                    && !topSolverAdvancedOverrides_.membraneHomotopyFactors.empty()));
        topSolverAdvancedBtn_->setCheckable(true);
        topSolverAdvancedBtn_->setChecked(advancedAppliesToCurrentAlgorithm);
        topSolverAdvancedBtn_->setEnabled(supportsSolverControls);
        topSolverAdvancedBtn_->setToolTip(supportsSolverControls
                                              ? (advancedAppliesToCurrentAlgorithm
                             ? QCoreApplication::translate("CGCS", "高级求解设置（临时参数已设置）")
                                                      : QCoreApplication::translate("CGCS", "高级求解设置"))
                                              : QCoreApplication::translate("CGCS", "\u5f53\u524d\u4efb\u52a1\u4e0d\u4f7f\u7528\u9ad8\u7ea7\u6c42\u89e3\u8bbe\u7f6e"));
    }
    topRunBtn_->setEnabled((currentWorkspaceTab_ == DesignTab || currentWorkspaceTab_ == AnalysisTab)
                           && (hasRunnableTask || solveInProgress_));
    topRunBtn_->setIcon(loadSymbolIcon(solveInProgress_
                                           ? QStringLiteral("stop")
                                           : QStringLiteral("play")));
    topRunBtn_->setIconSize(gt::ui::dps(solveInProgress_ ? 18 : 20,
                                        solveInProgress_ ? 18 : 20));
    topRunBtn_->setText(solveInProgress_ ? QCoreApplication::translate("CGCS", "停止") : QCoreApplication::translate("CGCS", "运行"));
    topRunBtn_->setToolTip(solveInProgress_
                               ? QCoreApplication::translate("CGCS", "停止当前求解")
                               : gt::ui::zhText(QStringLiteral("Run current task")));
    if (topRunBtn_->property("solveStop").toBool() != solveInProgress_) {
        // 求解期间按钮切为红色调，强化“停止”语义。
        topRunBtn_->setProperty("solveStop", solveInProgress_);
        topRunBtn_->style()->unpolish(topRunBtn_);
        topRunBtn_->style()->polish(topRunBtn_);
    }

    if (supportsSolverControls) {
        topSolverAlgorithmCombo_->setToolTip(QCoreApplication::translate("CGCS", "当前任务的求解算法"));
        topSolverToleranceEdit_->setToolTip(QCoreApplication::translate("CGCS", "当前任务的 RMS 残差容差；数值越大，收敛判定越宽松"));
    } else {
        topSolverAlgorithmCombo_->setToolTip(QCoreApplication::translate("CGCS", "当前任务不使用此求解控制参数"));
        topSolverToleranceEdit_->setToolTip(QCoreApplication::translate("CGCS", "当前任务不使用此求解控制参数"));
    }
    syncingTopSolverControls_ = false;
}

void MainWindow::applyTopSolverControlsToCurrentTask() {
    if (syncingTopSolverControls_
        || topSolverAlgorithmCombo_ == nullptr
        || topSolverToleranceEdit_ == nullptr
        || !currentTaskSupportsTopSolverControls()) {
        return;
    }

    const QString algorithm =
        gt::analysis::normalizedFormFindingAlgorithm(topSolverAlgorithmCombo_->currentData().toString());
    const bool autoTolerance =
        topSolverAutoToleranceCheck_ != nullptr && topSolverAutoToleranceCheck_->isChecked();
    const bool useManualTolerance = !autoTolerance && topSolverToleranceEdited_;
    bool toleranceOk = false;
    const double tolerance = parseSolverToleranceText(topSolverToleranceEdit_->text(), &toleranceOk);
    if (!toleranceOk) {
        topSolverToleranceEdit_->setText(formatSolverTolerance(tolerance));
    }

    bool changed = false;
    if (currentWorkspaceTab_ == DesignTab) {
        gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        if (task == nullptr) {
            gt::design::ParameterDesignState& designState = currentDesignState();
            const QString defaultStep =
                currentDesignMode_ == TopologyMode ? QStringLiteral("topology")
                : currentDesignMode_ == ShapeMode ? QStringLiteral("selfstress")
                                                  : QStringLiteral("equilibrium");
            const int defaultIdx = gt::design::findStepIndex(designState, defaultStep);
            if (defaultIdx >= 0) {
                task = &designState.tasks[defaultIdx];
            }
        }
        if (task != nullptr && task->typeKey == QStringLiteral("formfinding")) {
            changed = task->formFindingOptions.solverAlgorithm != algorithm
                      || task->formFindingOptions.autoResidualTolerance != autoTolerance
                      || (useManualTolerance
                          && std::abs(task->formFindingOptions.residualTolerance - tolerance) > 0.0);
            task->formFindingOptions.solverAlgorithm = algorithm;
            task->formFindingOptions.autoResidualTolerance = autoTolerance;
            if (useManualTolerance) {
                task->formFindingOptions.residualTolerance = tolerance;
            }
            if (task->formFindingOptions.stepTolerance <= 0.0) {
                task->formFindingOptions.stepTolerance = gt::design::defaultFormFindingOptions().stepTolerance;
            }
        }
    } else if (currentWorkspaceTab_ == AnalysisTab) {
        gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        if (task != nullptr && task->typeKey == QStringLiteral("static")) {
            changed = task->options.solverAlgorithm != algorithm
                      || task->options.autoResidualTolerance != autoTolerance
                      || (useManualTolerance
                          && std::abs(task->options.residualTolerance - tolerance) > 0.0);
            task->options.solverAlgorithm = algorithm;
            task->options.autoResidualTolerance = autoTolerance;
            if (useManualTolerance) {
                task->options.residualTolerance = tolerance;
            }
            if (task->options.stepTolerance <= 0.0) {
                task->options.stepTolerance = gt::analysis::defaultStaticOptions().stepTolerance;
            }
        } else if (task != nullptr && (task->typeKey == QStringLiteral("modal")
                                       || task->typeKey == QStringLiteral("globalstability"))) {
            changed = task->options.solverAlgorithm != algorithm
                      || task->options.autoResidualTolerance != autoTolerance
                      || (useManualTolerance
                          && std::abs(task->options.residualTolerance - tolerance) > 0.0);
            task->options.solverAlgorithm = algorithm;
            task->options.autoResidualTolerance = autoTolerance;
            if (useManualTolerance) {
                task->options.residualTolerance = tolerance;
            }
            if (task->options.stepTolerance <= 0.0) {
                task->options.stepTolerance = gt::analysis::defaultStaticOptions().stepTolerance;
            }
        } else if (task != nullptr && task->typeKey == QStringLiteral("drivensimulation")) {
            changed = task->drivenOptions.solverAlgorithm != algorithm
                      || task->drivenOptions.autoResidualTolerance != autoTolerance
                      || (useManualTolerance
                          && std::abs(task->drivenOptions.residualTolerance - tolerance) > 0.0);
            task->drivenOptions.solverAlgorithm = algorithm;
            task->drivenOptions.autoResidualTolerance = autoTolerance;
            if (useManualTolerance) {
                task->drivenOptions.residualTolerance = tolerance;
                task->drivenOptions.stepTolerance = tolerance;
            }
        }
    }

    if (changed) {
        markProjectDirty();
    }
    topSolverToleranceEdit_->setText(formatSolverTolerance(tolerance));
    topSolverToleranceEdited_ = false;
}

void MainWindow::handleTopSolverControlsChanged() {
    if (syncingTopSolverControls_) {
        return;
    }
    applyTopSolverControlsToCurrentTask();
}

void MainWindow::handleTopRunTask() {
    if (solveInProgress_) {
        bool hasBackgroundRunning = false;
        for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
            if (job.running) {
                hasBackgroundRunning = true;
                break;
            }
        }
        if (hasBackgroundRunning) {
            requestBackgroundSolvesStop();
        } else {
            solveStopRequested_.store(true);
        }
        if (solveMonitorDialog_ != nullptr) {
            solveMonitorDialog_->requestStop();
        }
        updateTopSolverControls();
        setStatusOverrideText(QCoreApplication::translate("CGCS", "已请求停止当前求解，等待安全中断点..."));
        return;
    }
    if (refuseSolveWhileConstructionRunning()) {
        return;
    }

    applyTopSolverControlsToCurrentTask();
    struct ResetGuard {
        MainWindow* window = nullptr;
        ~ResetGuard() {
            if (window != nullptr) {
                window->resetTopSolverAdvancedOverrides();
                window->updateTopSolverControls();
            }
        }
    } resetGuard{topSolverAdvancedOverrides_.custom ? this : nullptr};

    if (currentWorkspaceTab_ == DesignTab) {
        const QVector<int> selectedTaskIds = selectedDesignTaskIdsForRun();
        if (selectedTaskIds.size() > 1) {
            startSelectedDesignTasksInBackground(selectedTaskIds);
            return;
        }
        handleRunDesignTask();
    } else if (currentWorkspaceTab_ == AnalysisTab) {
        const QVector<int> selectedTaskIds = selectedAnalysisTaskIdsForRun();
        if (selectedTaskIds.size() > 1) {
            startSelectedAnalysisTasksInBackground(selectedTaskIds);
            return;
        }
        handleRunAnalysisTask();
    }
}

void MainWindow::triggerUtilityAction(const QString& actionKey) {
    const QString key = actionKey.trimmed().toLower();
    if (key == QStringLiteral("new")) {
        handleNewProject();
        return;
    }
    if (key == QStringLiteral("open")) {
        handleOpenProject();
        return;
    }
    if (key == QStringLiteral("save")) {
        handleSaveProject();
        return;
    }
    if (key == QStringLiteral("saveas")) {
        handleSaveProjectAs();
        return;
    }
    if (key == QStringLiteral("list")) {
        handleListOutput();
        return;
    }
    if (key == QStringLiteral("scale")) {
        handleInterfaceScaleSettings();
        return;
    }
    if (key == QStringLiteral("viewsettings")) {
        handleViewportStyleSettings();
        return;
    }
    if (key == QStringLiteral("toolbox")) {
        toggleToolboxDockWindow();
        return;
    }
    if (key == QStringLiteral("formatbrush")) {
        handleFormatBrush();
        return;
    }
    if (key == QStringLiteral("measure")) {
        if (formatBrushActive_) deactivateFormatBrush();
        if (viewport_ != nullptr && viewport_->pickMode() == SceneViewportWidget::PickMode::Measurement) {
            viewport_->endPickMode();
        } else if (viewport_ == nullptr || !viewport_->beginMeasurement()) {
            if (utilityMeasureBtn_ != nullptr) utilityMeasureBtn_->setChecked(false);
            setStatusOverrideText(QCoreApplication::translate("CGCS", "请先结束当前拾取操作，再开始尺寸测量。"));
        } else {
            clearStatusOverrideText();
            viewport_->setFocus();
        }
        return;
    }
    if (key == QStringLiteral("move") || key == QStringLiteral("copy")) {
        if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr) {
            geometryWorkbench_->activateCommand(key);
            geometryWorkbench_->focusCommandLine();
        } else if (currentWorkspaceTab_ == ModellingTab) {
            if (key == QStringLiteral("move")) {
                handleMoveSelection();
            } else {
                handleCopySelection();
            }
        }
        return;
    }
    if (key == QStringLiteral("group")) {
        if (currentWorkspaceTab_ == ModellingTab) {
            handleAutoGroup();
        }
        return;
    }
    if (key == QStringLiteral("edit")) {
        if (currentWorkspaceTab_ == GeometryTab) {
            if (geometryWorkbench_ != nullptr) {
                geometryWorkbench_->renameSelected();
            }
        } else if (currentWorkspaceTab_ == ModellingTab) {
            handleEditSelection();
        } else if (currentWorkspaceTab_ == DesignTab) {
            handleEditDesignTask();
        } else if (currentWorkspaceTab_ == AnalysisTab) {
            handleEditAnalysisTask();
        }
        return;
    }
    if (key == QStringLiteral("delete")) {
        if (currentWorkspaceTab_ == GeometryTab) {
            if (geometryWorkbench_ != nullptr && !geometryWorkbench_->selectedObjectIds().isEmpty()) {
                geometryWorkbench_->executeCommand(QStringLiteral("erase"),
                                                   {{QStringLiteral("objects"), QVariant::fromValue(geometryWorkbench_->selectedObjectIds())}});
            }
            return;
        }
        if (currentWorkspaceTab_ == ModellingTab
            || currentWorkspaceTab_ == DesignTab
            || currentWorkspaceTab_ == AnalysisTab) {
            handleDeleteSelection();
        }
        return;
    }
    if (key == QStringLiteral("deleteunusednodes")) {
        if (currentWorkspaceTab_ == ModellingTab) {
            handleDeleteUnusedNodes();
        }
        return;
    }
    if (key == QStringLiteral("run")) {
        handleTopRunTask();
        return;
    }
    if (key == QStringLiteral("clear")) {
        if (currentWorkspaceTab_ == GeometryTab) {
            if (geometryWorkbench_ != nullptr) {
                geometryWorkbench_->clearWorkspace();
            }
        } else if (currentWorkspaceTab_ == ModellingTab) {
            handleClearModel();
        } else if (currentWorkspaceTab_ == DesignTab) {
            handleClearDesignState();
        } else if (currentWorkspaceTab_ == AnalysisTab) {
            resetAnalysisTaskState(true);
            refreshTaskTreeView();
            refreshSceneModelBindings();
            markProjectDirty();
            setStatusOverrideText(QStringLiteral("Cleared analysis tasks."));
        }
        return;
    }
}

void MainWindow::updateDesignTreeUi() {
    if (taskTree_ == nullptr || modelTree_ == nullptr) {
        return;
    }

    if (currentWorkspaceTab_ != DesignTab) {
        return;
    }

    if (currentDesignTreeMode_ == DesignedModelMode && !hasAvailableDesignedModel()) {
        currentDesignTreeMode_ = DesignTaskMode;
    }

    const bool showTaskTree = currentDesignTreeMode_ == DesignTaskMode;
    taskTree_->setVisible(showTaskTree);
    modelTree_->setVisible(!showTaskTree);
    if (designTaskTreeToggleBtn_ != nullptr) {
        designTaskTreeToggleBtn_->setChecked(showTaskTree);
    }
    if (designModelTreeToggleBtn_ != nullptr) {
        designModelTreeToggleBtn_->setChecked(!showTaskTree);
        designModelTreeToggleBtn_->setEnabled(hasAvailableDesignedModel());
    }
}

void MainWindow::updateDesignModeUi() {
    if (designTopologyBtn_ != nullptr) {
        designTopologyBtn_->setChecked(currentDesignMode_ == TopologyMode);
    }
    if (designParameterModeBtn_ != nullptr) {
        designParameterModeBtn_->setChecked(currentDesignMode_ == ParameterMode);
    }
    if (designShapeModeBtn_ != nullptr) {
        designShapeModeBtn_->setChecked(currentDesignMode_ == ShapeMode);
    }
    updateWorkspaceChrome();
}

void MainWindow::updateWorkspaceChrome() {
    if (leftPanelTitleLabel_ != nullptr) {
        leftPanelTitleLabel_->setText(QCoreApplication::translate("CGCS", "项目浏览器"));
    }
    updateTopContextBar();
    refreshContextInspector();
}

void MainWindow::refreshModelTreeView() {
    const QVector<ModelTreeModel::ItemRef> previousItemRefs = currentSelectedItemRefs();
    const QVector<int> previousSelectedSubnodeIds = selectedSubnodeIds_;
    const QVector<int> previousLargeElementIds = largeSelectedElementIds_;
    const QVector<int> previousLargeBeamElementIds = largeSelectedBeamElementIds_;
    const QSignalBlocker selectionBlocker(
        modelTree_ != nullptr ? modelTree_->selectionModel() : nullptr);
    syncingSelection_ = true;
    if (modelTree_ != nullptr && modelTree_->selectionModel() != nullptr) {
        modelTree_->selectionModel()->clearSelection();
        modelTree_->selectionModel()->setCurrentIndex(QModelIndex(), QItemSelectionModel::NoUpdate);
    }
    populateModelTree();
    if (modelTree_ != nullptr) {
        modelTree_->expandToDepth(0);
    }
    syncingSelection_ = false;
    if (!previousItemRefs.isEmpty()) {
        selectModelTreeItems(previousItemRefs, true, false);
    } else if (!previousLargeElementIds.isEmpty()) {
        setLargeViewportLineSelection(previousLargeElementIds, previousSelectedSubnodeIds);
    } else if (!previousLargeBeamElementIds.isEmpty()) {
        setLargeViewportBeamSelection(previousLargeBeamElementIds, previousSelectedSubnodeIds);
    } else if (!previousSelectedSubnodeIds.isEmpty()) {
        syncModelTreeSelectionFromSubnodes(previousSelectedSubnodeIds);
    }
    refreshSceneModelBindings(false);
    updateTopContextBar();
    if (subnodeEditManager_ != nullptr) {
        subnodeEditManager_->refreshFromModel();
    }
}

void MainWindow::refreshTaskTreeView() {
    if (globalStabilityWindow_) syncGlobalStabilityWindow();
    const TaskTreeSelectionSnapshot previousSelection = captureTaskTreeSelection(taskTree_);
    populateTaskTree();
    if (QTreeWidgetItem* restoredItem = restoreTaskTreeSelectionItem(taskTree_, previousSelection)) {
        QSignalBlocker taskTreeSignalBlocker(taskTree_);
        taskTree_->setCurrentItem(restoredItem);
    }
    gt::ui::localizeTreeWidget(taskTree_);
    handleTaskTreeSelectionChanged();
    updateTopContextBar();
}

void MainWindow::refreshSceneModelBindings(bool updateTreeModel) {
    AnalysisPreviewConfig analysisPreview;
    const bool usePreviewBindings =
        currentWorkspaceTab_ == AnalysisTab || currentWorkspaceTab_ == DesignTab;
    if (usePreviewBindings) {
        try {
            analysisPreview = buildAnalysisPreviewConfig();
            applySelectedElementScalarRange(&analysisPreview);
        } catch (const std::exception& ex) {
                analysisPreview.sceneModel = activeSceneModel();
            analysisPreview.treeModel = activeTreeModel();
        } catch (...) {
                analysisPreview.sceneModel = activeSceneModel();
            analysisPreview.treeModel = activeTreeModel();
        }
    }
    const gt::model::GuiModel* treeModel =
        usePreviewBindings ? analysisPreview.treeModel : activeTreeModel();
    const gt::model::GuiModel* sceneModel =
        usePreviewBindings ? analysisPreview.sceneModel : activeSceneModel();

    if (updateTreeModel && modelTreeModel_ != nullptr) {
        modelTreeModel_->setGuiModel(treeModel);
    }
    if (modelTree_ != nullptr) {
        modelTree_->collapseAll();
    }
    if (viewport_ != nullptr) {
        viewport_->clearAiAnnotations();
        viewport_->setGuiModel(sceneModel);
        viewport_->setProjectionAnchorModel(
            usePreviewBindings ? analysisPreview.projectionAnchorModel : nullptr);
        viewport_->setReferenceModel(nullptr);
        viewport_->setConstraintPreview({}, {});
        viewport_->setPreviewTexts({});
        viewport_->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
        viewport_->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
        viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
        SceneViewportWidget::GroundPlaneDisplay groundDisplay;
        if (guiModel_.groundContactOptions().enabled) {
            const gt::model::GroundContactOptions& ground = guiModel_.groundContactOptions();
            groundDisplay.enabled = true;
            groundDisplay.z = ground.groundZ;
        }
        viewport_->setGroundPlaneDisplay(groundDisplay);

        if (usePreviewBindings) {
            QVector<SceneViewportWidget::PreviewText> viewportTexts;
            viewportTexts.reserve(analysisPreview.previewTexts.size());
            for (const AnalysisPreviewText& text : analysisPreview.previewTexts) {
                viewportTexts.push_back(SceneViewportWidget::PreviewText{
                    text.modelPoint,
                    text.label,
                    text.color,
                    text.elementId,
                    text.showWithGround,
                    text.showArrow,
                    text.arrowVector,
                    text.arrowColor
                });
            }

            SceneViewportWidget::ElementScalarStyle viewportScalarStyle;
            viewportScalarStyle.enabled = analysisPreview.scalarStyle.enabled;
            viewportScalarStyle.maxAbsValue = analysisPreview.scalarStyle.maxAbsValue;
            viewportScalarStyle.displayMinValue = analysisPreview.scalarStyle.displayMinValue;
            viewportScalarStyle.displayMaxValue = analysisPreview.scalarStyle.displayMaxValue;
            viewportScalarStyle.valuesByElementId = analysisPreview.scalarStyle.valuesByElementId;
            viewportScalarStyle.valuesByElementSegmentKey = analysisPreview.scalarStyle.valuesByElementSegmentKey;
            viewportScalarStyle.beamStressById = analysisPreview.scalarStyle.beamStressById;
            viewportScalarStyle.label = analysisPreview.scalarStyle.label;

            SceneViewportWidget::NodalScalarStyle viewportNodalScalarStyle;
            viewportNodalScalarStyle.enabled = analysisPreview.nodalScalarStyle.enabled;
            viewportNodalScalarStyle.signedValues = analysisPreview.nodalScalarStyle.signedValues;
            viewportNodalScalarStyle.maxValue = analysisPreview.nodalScalarStyle.maxValue;
            viewportNodalScalarStyle.displayMinValue = analysisPreview.nodalScalarStyle.displayMinValue;
            viewportNodalScalarStyle.displayMaxValue = analysisPreview.nodalScalarStyle.displayMaxValue;
            viewportNodalScalarStyle.valuesBySubnodeId = analysisPreview.nodalScalarStyle.valuesBySubnodeId;
            viewportNodalScalarStyle.label = analysisPreview.nodalScalarStyle.label;

            QVector<SceneViewportWidget::PreviewMarker> viewportMarkers;
            viewportMarkers.reserve(analysisPreview.previewMarkers.size());
            for (const AnalysisPreviewMarker& marker : analysisPreview.previewMarkers) {
                viewportMarkers.push_back(SceneViewportWidget::PreviewMarker{
                    marker.subnodeId,
                    marker.label,
                    marker.color,
                    false
                });
            }

            QVector<SceneViewportWidget::PreviewSegment> viewportSegments;
            viewportSegments.reserve(analysisPreview.previewSegments.size());
            for (const AnalysisPreviewSegment& segment : analysisPreview.previewSegments) {
                viewportSegments.push_back(SceneViewportWidget::PreviewSegment{
                    segment.startSubnodeId,
                    segment.endSubnodeId,
                    segment.color,
                    segment.style
                });
            }
            for (const AnalysisGroundReaction& reaction : analysisPreview.groundReactions) {
                if (!(reaction.force > 0.0)) {
                    continue;
                }
                viewportTexts.push_back(SceneViewportWidget::PreviewText{
                    reaction.point,
                    QString::number(reaction.force, 'g', 4),
                    QColor(178, 231, 255),
                    0,
                    true,
                    true,
                    QVector3D(0.0f, 0.0f, 1.0f),
                    QColor(105, 207, 255)
                });
                const gt::model::Subnode* subnode =
                    analysisPreview.sceneModel != nullptr
                        ? analysisPreview.sceneModel->findSubnode(reaction.subnodeId)
                        : nullptr;
                if (subnode != nullptr) {
                    viewportMarkers.push_back(SceneViewportWidget::PreviewMarker{
                        reaction.subnodeId,
                        QString(),
                        QColor(105, 207, 255),
                        true
                    });
                }
            }

            viewport_->setReferenceModel(analysisPreview.referenceModel);
            viewport_->setConstraintPreview(viewportMarkers, viewportSegments);
            viewport_->setPreviewTexts(viewportTexts);
            viewport_->setElementScalarStyle(viewportScalarStyle);
            viewport_->setNodalScalarStyle(viewportNodalScalarStyle);
        }
        viewport_->setGalleryPanels(usePreviewBindings ? analysisPreview.galleryPanels
                                                       : QVector<SceneViewportWidget::GalleryPanel>{});
    }
    refreshViewportSelectionVisuals();
    updateViewportDisplayOptions();
}

void MainWindow::refreshViewportPreviewOnly() {
    if (viewport_ == nullptr) {
        return;
    }

    AnalysisPreviewConfig analysisPreview;
    try {
        analysisPreview = buildAnalysisPreviewConfig();
        applySelectedElementScalarRange(&analysisPreview);
    } catch (...) {
        analysisPreview.sceneModel = activeSceneModel();
        analysisPreview.treeModel = activeTreeModel();
    }

    const bool usePreviewBindings =
        currentWorkspaceTab_ == AnalysisTab || currentWorkspaceTab_ == DesignTab;
    const gt::model::GuiModel* sceneModel =
        usePreviewBindings ? analysisPreview.sceneModel : activeSceneModel();

    viewport_->clearAiAnnotations();
    viewport_->setGuiModel(sceneModel);
    viewport_->setProjectionAnchorModel(
        usePreviewBindings ? analysisPreview.projectionAnchorModel : nullptr);
    viewport_->setReferenceModel(nullptr);
    viewport_->setConstraintPreview({}, {});
    viewport_->setPreviewTexts({});
    viewport_->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
    viewport_->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
    viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
    viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    SceneViewportWidget::GroundPlaneDisplay groundDisplay;
    if (guiModel_.groundContactOptions().enabled) {
        const gt::model::GroundContactOptions& ground = guiModel_.groundContactOptions();
        groundDisplay.enabled = true;
        groundDisplay.z = ground.groundZ;
    }
    viewport_->setGroundPlaneDisplay(groundDisplay);

    if (usePreviewBindings) {
        QVector<SceneViewportWidget::PreviewText> viewportTexts;
        viewportTexts.reserve(analysisPreview.previewTexts.size());
        for (const AnalysisPreviewText& text : analysisPreview.previewTexts) {
            viewportTexts.push_back(SceneViewportWidget::PreviewText{
                text.modelPoint,
                text.label,
                text.color,
                text.elementId,
                text.showWithGround,
                text.showArrow,
                text.arrowVector,
                text.arrowColor
            });
        }

        SceneViewportWidget::ElementScalarStyle viewportScalarStyle;
        viewportScalarStyle.enabled = analysisPreview.scalarStyle.enabled;
        viewportScalarStyle.maxAbsValue = analysisPreview.scalarStyle.maxAbsValue;
        viewportScalarStyle.displayMinValue = analysisPreview.scalarStyle.displayMinValue;
        viewportScalarStyle.displayMaxValue = analysisPreview.scalarStyle.displayMaxValue;
        viewportScalarStyle.valuesByElementId = analysisPreview.scalarStyle.valuesByElementId;
        viewportScalarStyle.valuesByElementSegmentKey = analysisPreview.scalarStyle.valuesByElementSegmentKey;
        viewportScalarStyle.beamStressById = analysisPreview.scalarStyle.beamStressById;
        viewportScalarStyle.label = analysisPreview.scalarStyle.label;

        SceneViewportWidget::NodalScalarStyle viewportNodalScalarStyle;
        viewportNodalScalarStyle.enabled = analysisPreview.nodalScalarStyle.enabled;
        viewportNodalScalarStyle.signedValues = analysisPreview.nodalScalarStyle.signedValues;
        viewportNodalScalarStyle.maxValue = analysisPreview.nodalScalarStyle.maxValue;
        viewportNodalScalarStyle.displayMinValue = analysisPreview.nodalScalarStyle.displayMinValue;
        viewportNodalScalarStyle.displayMaxValue = analysisPreview.nodalScalarStyle.displayMaxValue;
        viewportNodalScalarStyle.valuesBySubnodeId = analysisPreview.nodalScalarStyle.valuesBySubnodeId;
        viewportNodalScalarStyle.label = analysisPreview.nodalScalarStyle.label;

        QVector<SceneViewportWidget::PreviewMarker> viewportMarkers;
        viewportMarkers.reserve(analysisPreview.previewMarkers.size());
        for (const AnalysisPreviewMarker& marker : analysisPreview.previewMarkers) {
            viewportMarkers.push_back(SceneViewportWidget::PreviewMarker{
                marker.subnodeId,
                marker.label,
                marker.color,
                false
            });
        }

        QVector<SceneViewportWidget::PreviewSegment> viewportSegments;
        viewportSegments.reserve(analysisPreview.previewSegments.size());
        for (const AnalysisPreviewSegment& segment : analysisPreview.previewSegments) {
            viewportSegments.push_back(SceneViewportWidget::PreviewSegment{
                segment.startSubnodeId,
                segment.endSubnodeId,
                segment.color,
                segment.style
            });
        }
        for (const AnalysisGroundReaction& reaction : analysisPreview.groundReactions) {
            if (!(reaction.force > 0.0)) {
                continue;
            }
            viewportTexts.push_back(SceneViewportWidget::PreviewText{
                reaction.point,
                QString::number(reaction.force, 'g', 4),
                QColor(178, 231, 255),
                0,
                true,
                true,
                QVector3D(0.0f, 0.0f, 1.0f),
                QColor(105, 207, 255)
            });
            const gt::model::Subnode* subnode =
                analysisPreview.sceneModel != nullptr
                    ? analysisPreview.sceneModel->findSubnode(reaction.subnodeId)
                    : nullptr;
            if (subnode != nullptr) {
                viewportMarkers.push_back(SceneViewportWidget::PreviewMarker{
                    reaction.subnodeId,
                    QString(),
                    QColor(105, 207, 255),
                    true
                });
            }
        }

        viewport_->setReferenceModel(analysisPreview.referenceModel);
        viewport_->setConstraintPreview(viewportMarkers, viewportSegments);
        viewport_->setPreviewTexts(viewportTexts);
        viewport_->setElementScalarStyle(viewportScalarStyle);
        viewport_->setNodalScalarStyle(viewportNodalScalarStyle);
    }
    viewport_->setGalleryPanels(usePreviewBindings ? analysisPreview.galleryPanels
                                                   : QVector<SceneViewportWidget::GalleryPanel>{});

    refreshViewportSelectionVisuals();
    updateViewportExportButtonsUi();
}

bool MainWindow::saveProjectToPath(const QString& filePath) {
    if (!filePath.endsWith(QStringLiteral(".cgcs"), Qt::CaseInsensitive)) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "工程请保存为 .cgcs。"));
        return false;
    }
    if (projectSaveInProgress_) {
        setStatusOverrideText(QStringLiteral("Project save is already in progress."));
        return false;
    }

    // 保存前把几何与结构模型对上。
    reconcileGeometry();
    projectSaveInProgress_ = true;
    const bool wasEnabled = isEnabled();
    setEnabled(false);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    auto finishSave = [this, wasEnabled]() {
        QApplication::restoreOverrideCursor();
        setEnabled(wasEnabled);
        projectSaveInProgress_ = false;
    };

    QString errorMessage;
    bool saveOk = false;
    try {
        gt::io::ProjectWorkspace workspace;
        if (geometryWorkbench_ != nullptr) {
            workspace.geometryState = geometryWorkbench_->saveState();
        }
        workspace.modellingModel = guiModel_;
        workspace.designedModel = designedModel_;
        workspace.hasDesignedModel = hasDesignedModel_;
        workspace.designedModelWorkflowKey = designedModelWorkflowKey_;
        workspace.designedModelStageKey = designedModelStageKey_;
        workspace.parameterDesignState = parameterDesignState_;
        workspace.shapeDesignState = shapeDesignState_;
        workspace.topologyDesignState = topologyDesignState_;
        workspace.analysisTaskState = analysisTaskState_;
        workspace.constructionSimulationState = constructionSimulationState_;
        workspace.structuralOptimizationState = currentStructuralOptimizationState();
        workspace.legacyRobotWorkspace = legacyRobotWorkspace_;
        saveOk = gt::io::ProjectFileService::saveProjectWorkspace(filePath, workspace, &errorMessage);
    } catch (const std::bad_alloc&) {
        errorMessage = QStringLiteral("Not enough memory to save the project. Try clearing large analysis/design results and save again.");
        saveOk = false;
    } catch (const std::exception& ex) {
        errorMessage = decodeExceptionText(ex.what());
        saveOk = false;
    } catch (...) {
        errorMessage = QStringLiteral("Unknown project save error.");
        saveOk = false;
    }

    finishSave();

    if (!saveOk) {
        if (errorMessage.isEmpty()) {
            errorMessage = QStringLiteral("Unknown project save error.");
        }
            setStatusOverrideText(QStringLiteral("Save failed: %1").arg(errorMessage));
            QMessageBox::critical(this,
                                  QStringLiteral("Save Project"),
                                  QStringLiteral("Project save failed: %1").arg(errorMessage));
            return false;
    }

    currentProjectPath_ = filePath;
    projectDirty_ = false;
    clearModellingUndoHistory();
    updateProjectFileLabel();
    setStatusOverrideText(QStringLiteral("Project saved: %1 | %2")
                              .arg(QFileInfo(filePath).fileName(),
                                   QTime::currentTime().toString(QStringLiteral("HH:mm:ss"))));
    return true;
}

MainWindow::ModellingUndoEntry MainWindow::currentModellingUndoEntry() const {
    ModellingUndoEntry entry;
    entry.model = guiModel_;
    if (geometryWorkbench_ != nullptr) {
        entry.geometry = geometryWorkbench_->snapshot();
    }
    return entry;
}

void MainWindow::pushModellingUndoSnapshot() {
    // 模型小时多留几步（几何建模的撤销步多），大模型每份快照都占内存，只留 10 步。
    const std::size_t modelSize = guiModel_.generalizedNodes().size() + guiModel_.elements().size() + guiModel_.beamElements().size();
    const std::size_t kMaxUndoSnapshots = modelSize < 5000 ? 50 : 10;
    modellingUndoStack_.push_back(currentModellingUndoEntry());
    modellingRedoStack_.clear();
    if (modellingUndoStack_.size() > kMaxUndoSnapshots) {
        modellingUndoStack_.erase(modellingUndoStack_.begin(),
                                  modellingUndoStack_.begin()
                                      + static_cast<std::ptrdiff_t>(modellingUndoStack_.size() - kMaxUndoSnapshots));
    }
}

void MainWindow::discardLatestModellingUndoSnapshot() {
    if (!modellingUndoStack_.empty()) {
        modellingUndoStack_.pop_back();
    }
    pendingModellingMutationResultClear_ = false;
    pendingModellingMutationImpact_ = ModellingMutationImpact::StructuralInvalidating;
}

void MainWindow::clearModellingUndoHistory() {
    modellingUndoStack_.clear();
    modellingRedoStack_.clear();
    pendingModellingMutationResultClear_ = false;
    pendingModellingMutationImpact_ = ModellingMutationImpact::StructuralInvalidating;
}

bool MainWindow::hasAnyDesignResultData() const {
    if (hasDesignedModel_ && !isDesignedModelModellingBaseline()) {
        return true;
    }
    const auto stateHasData = [](const gt::design::ParameterDesignState& state) {
        if (state.hasDesignModel || !state.designModel.generalizedNodes().empty()) {
            return true;
        }
        for (const gt::design::ParameterDesignTask& task : state.tasks) {
            if (designTaskHasRuntimeData(task)) {
                return true;
            }
        }
        return false;
    };
    return stateHasData(topologyDesignState_)
           || stateHasData(parameterDesignState_)
           || stateHasData(shapeDesignState_);
}

bool MainWindow::hasAnyAnalysisResultData() const {
    for (const gt::analysis::AnalysisTask& task : analysisTaskState_.tasks) {
        if (gt::analysis::normalizedTaskStatus(task.runtimeStatus) != QStringLiteral("pending")
            || !task.runtimeMessage.trimmed().isEmpty()
            || task.hasResult
            || !task.resultModel.generalizedNodes().empty()
            || !task.drivenResult.steps.empty()
            || !task.staticResult.steps.empty()) {
            return true;
        }
    }
    return false;
}

void MainWindow::clearDesignAndAnalysisResultsAfterModellingMutation() {
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetDesignedModelToModellingBaseline();
    resetAnalysisTaskState();
}

void MainWindow::clearAnalysisResultsAfterDesignMutation() {
    resetAnalysisTaskState();
}

void MainWindow::syncAnalysisInputsAfterLoadMutation() {
    ensureDesignedModelBaseline();
    if (hasDesignedModel_) {
        designedModel_.replaceLoadData(guiModel_.loadGroups(),
                                       guiModel_.loads(),
                                       guiModel_.lineLoads(),
                                       guiModel_.surfaceLoads(),
                                       false,
                                       guiModel_.temperatureLoads(),
                                       guiModel_.inflationLoads());
        if (!designedModelWorkflowKey_.trimmed().isEmpty()) {
            syncWorkflowDesignModelState(designedModelWorkflowKey_, &designedModel_, true);
        }
    }
    clearAnalysisResultsAfterDesignMutation();
}

void MainWindow::ensureDesignedModelAnalysisInputsSynchronized() {
    ensureDesignedModelBaseline();
    if (!hasDesignedModel_) {
        return;
    }
    designedModel_.replaceLoadData(guiModel_.loadGroups(),
                                   guiModel_.loads(),
                                   guiModel_.lineLoads(),
                                   guiModel_.surfaceLoads(),
                                   false,
                                   guiModel_.temperatureLoads(),
                                   guiModel_.inflationLoads());
    designedModel_.setGroundContactOptions(guiModel_.groundContactOptions(), false);
    if (!designedModelWorkflowKey_.trimmed().isEmpty()) {
        syncWorkflowDesignModelState(designedModelWorkflowKey_, &designedModel_, true);
    }
}

void MainWindow::synchronizeDesignedModelAfterModellingMutation(ModellingMutationImpact impact) {
    switch (impact) {
    case ModellingMutationImpact::StructuralInvalidating:
        if (isDesignedModelModellingBaseline()) {
            resetDesignedModelToModellingBaseline();
        }
        break;
    case ModellingMutationImpact::AnalysisInputOnly:
        syncAnalysisInputsAfterLoadMutation();
        break;
    case ModellingMutationImpact::GroundEnvironment:
        ensureDesignedModelBaseline();
        if (hasDesignedModel_) {
            designedModel_.setGroundContactOptions(guiModel_.groundContactOptions(), false);
            if (!designedModelWorkflowKey_.trimmed().isEmpty()) {
                syncWorkflowDesignModelState(designedModelWorkflowKey_, &designedModel_, true);
            }
        }
        clearAnalysisResultsAfterDesignMutation();
        break;
    case ModellingMutationImpact::DisplayOnly:
        break;
    }
}

void MainWindow::completeModellingMutation(ModellingMutationImpact impact) {
    ++modellingModelVersion_;
    synchronizeDesignedModelAfterModellingMutation(impact);
    pendingModellingMutationImpact_ = ModellingMutationImpact::StructuralInvalidating;
    projectDirty_ = true;
    updateProjectFileLabel();
}

bool MainWindow::confirmAndPrepareModellingMutation(const QString& title, bool skipConfirmation) {
    return prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, title, skipConfirmation);
}

bool MainWindow::prepareModellingMutation(ModellingMutationImpact impact,
                                          const QString& title,
                                          bool skipConfirmation) {
    if (constructionSimulationRunning()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "施工过程正在计算，请先停止计算再修改模型。"));
        return false;
    }
    if (impact == ModellingMutationImpact::AnalysisInputOnly
        || impact == ModellingMutationImpact::GroundEnvironment
        || impact == ModellingMutationImpact::DisplayOnly) {
        pushModellingUndoSnapshot();
        pendingModellingMutationResultClear_ = false;
        pendingModellingMutationImpact_ = impact;
        return true;
    }

    const bool shouldClearDownstreamResults = hasAnyDesignResultData() || hasAnyAnalysisResultData();
    if (shouldClearDownstreamResults && !skipConfirmation && !confirmStructuralModellingChange(title)) {
        return false;
    }
    pushModellingUndoSnapshot();
    pendingModellingMutationResultClear_ = shouldClearDownstreamResults;
    pendingModellingMutationImpact_ = impact;
    return true;
}

bool MainWindow::confirmStructuralModellingChange(const QString& title) {
    if (constructionSimulationRunning()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "施工过程正在计算，请先停止计算再修改模型。"));
        return false;
    }
    if (!hasAnyDesignResultData() && !hasAnyAnalysisResultData()) {
        return true;
    }
    const QMessageBox::StandardButton choice =
        QMessageBox::question(this,
                              localizedResultClearTitle(title, QCoreApplication::translate("CGCS", "修改设计")),
                              QCoreApplication::translate("CGCS", "该操作会修改设计模型，并清除已有分析结果。是否继续？"),
                              QMessageBox::Yes | QMessageBox::No,
                              QMessageBox::No);
    return choice == QMessageBox::Yes;
}

bool MainWindow::prepareNonInvalidatingModellingMutation() {
    return prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly);
}

bool MainWindow::confirmAndPrepareDesignMutation(const QString& title, bool skipConfirmation) {
    const bool shouldClearAnalysisResults = hasAnyAnalysisResultData();
    if (shouldClearAnalysisResults && !skipConfirmation) {
        const QMessageBox::StandardButton choice =
            QMessageBox::question(this,
                                  localizedResultClearTitle(title, QCoreApplication::translate("CGCS", "修改设计")),
                                  QCoreApplication::translate("CGCS", "该操作会修改设计模型，并清除已有分析结果。是否继续？"),
                                  QMessageBox::Yes | QMessageBox::No,
                                  QMessageBox::No);
        if (choice != QMessageBox::Yes) {
            return false;
        }
    }
    if (shouldClearAnalysisResults) {
        clearAnalysisResultsAfterDesignMutation();
    }
    return true;
}

void MainWindow::markProjectDirty() {
    invalidateAiToolCache(QStringLiteral("project_dirty"));
    // 结构模型改了：刚体在建模中的移动/复制/删除带到几何，参考虚线按新单元更新。
    scheduleGeometryReconcile();
    if (pendingModellingMutationResultClear_) {
        ++modellingModelVersion_;
        clearDesignAndAnalysisResultsAfterModellingMutation();
        pendingModellingMutationResultClear_ = false;
        pendingModellingMutationImpact_ = ModellingMutationImpact::StructuralInvalidating;
        projectDirty_ = true;
        updateProjectFileLabel();
        return;
    }
    completeModellingMutation(pendingModellingMutationImpact_);
}

void MainWindow::clearViewportSelection() {
    clearLargeViewportElementSelection();
    selectedSubnodeIds_.clear();
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    if (superElementDialog_ != nullptr && editingSuperElementId_ == 0) {
        updateSuperElementDialogSelection(selectedSubnodeIds_);
    }
    refreshViewportSelectionVisuals();
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

namespace {

// 选中单元/梁时只高亮单元本身，不把它们的端节点当作选中节点画出来（单元多时满屏节点很乱）；
// 显式选中的节点照常高亮。selectedSubnodeIds_ 本身不变，节点相关的操作仍按它来。
QVector<int> withoutElementEndpointHighlights(const gt::model::GuiModel* model,
                                              const QVector<int>& subnodeIds,
                                              const QVector<int>& elementIds,
                                              const QVector<int>& beamElementIds,
                                              const QSet<int>& explicitSubnodeIds) {
    if (model == nullptr || subnodeIds.isEmpty() || (elementIds.isEmpty() && beamElementIds.isEmpty())) {
        return subnodeIds;
    }
    QSet<int> endpointIds;
    const QSet<int> elementIdSet(elementIds.begin(), elementIds.end());
    for (const gt::model::Element& element : model->elements()) {
        if (elementIdSet.contains(element.id)) {
            for (int subnodeId : element.subnodeIds) {
                endpointIds.insert(subnodeId);
            }
        }
    }
    const QSet<int> beamElementIdSet(beamElementIds.begin(), beamElementIds.end());
    for (const gt::model::BeamElement& beamElement : model->beamElements()) {
        if (beamElementIdSet.contains(beamElement.id)) {
            endpointIds.insert(beamElement.startSubnodeId);
            endpointIds.insert(beamElement.endSubnodeId);
        }
    }
    QVector<int> result;
    result.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (!endpointIds.contains(subnodeId) || explicitSubnodeIds.contains(subnodeId)) {
            result.push_back(subnodeId);
        }
    }
    return result;
}

} // namespace

void MainWindow::refreshViewportSelectionVisuals() {
    if (viewport_ == nullptr) {
        return;
    }
    const gt::model::GuiModel* currentModel = activeSceneModel();
    if (currentModel == nullptr) {
        viewport_->setDisplaySelection({}, {}, {}, {});
        return;
    }

    const QVector<ModelTreeModel::ItemRef> itemRefs = currentSelectedItemRefs();
    if (itemRefs.isEmpty()
        && (!largeSelectedElementIds_.isEmpty()
            || !largeSelectedBeamElementIds_.isEmpty()
            || !largeSelectedConstraintIds_.isEmpty())) {
        viewport_->setDisplaySelection({},
                                       largeSelectedElementIds_,
                                       largeSelectedHighlightSubnodeIds_,
                                       largeSelectedConstraintIds_,
                                       {},
                                       largeSelectedBeamElementIds_);
        return;
    }

    QVector<int> ownerIds;
    QVector<int> elementIds;
    QVector<int> subnodeIds;
    QVector<int> constraintIds;
    QVector<int> superElementIds;
    QVector<int> beamElementIds;
    QVector<int> inflationLoadIds;
    QSet<int> ownerIdSet;
    QSet<int> elementIdSet;
    QSet<int> subnodeIdSet;
    QSet<int> constraintIdSet;
    QSet<int> superElementIdSet;
    QSet<int> beamElementIdSet;
    QSet<int> inflationLoadIdSet;

    ownerIds.reserve(itemRefs.size());
    elementIds.reserve(itemRefs.size());
    subnodeIds.reserve(itemRefs.size());
    constraintIds.reserve(itemRefs.size());
    superElementIds.reserve(itemRefs.size());
    beamElementIds.reserve(itemRefs.size());
    inflationLoadIds.reserve(itemRefs.size());
    ownerIdSet.reserve(itemRefs.size());
    elementIdSet.reserve(itemRefs.size());
    subnodeIdSet.reserve(itemRefs.size());
    constraintIdSet.reserve(itemRefs.size());
    superElementIdSet.reserve(itemRefs.size());
    beamElementIdSet.reserve(itemRefs.size());
    inflationLoadIdSet.reserve(itemRefs.size());
    for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
        switch (itemRef.kind) {
        case ModelTreeModel::ItemKind::GeneralizedNode:
            if (itemRef.id > 0 && !ownerIdSet.contains(itemRef.id)) {
                ownerIdSet.insert(itemRef.id);
                ownerIds.push_back(itemRef.id);
            }
            break;
        case ModelTreeModel::ItemKind::NodeGroup: {
            const gt::model::ItemGroup* group = currentModel->findNodeGroup(itemRef.id);
            if (group == nullptr) {
                break;
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !ownerIdSet.contains(memberId)) {
                    ownerIdSet.insert(memberId);
                    ownerIds.push_back(memberId);
                }
            }
            break;
        }
        case ModelTreeModel::ItemKind::Element:
            if (itemRef.id > 0 && !elementIdSet.contains(itemRef.id)) {
                elementIdSet.insert(itemRef.id);
                elementIds.push_back(itemRef.id);
            }
            break;
        case ModelTreeModel::ItemKind::ElementGroup: {
            const gt::model::ItemGroup* group = currentModel->findElementGroup(itemRef.id);
            if (group == nullptr) {
                const gt::model::ItemGroup* beamGroup = currentModel->findBeamElementGroup(itemRef.id);
                if (beamGroup != nullptr) {
                    for (int memberId : beamGroup->memberIds) {
                        const gt::model::BeamElement* beamElement = currentModel->findBeamElement(memberId);
                        if (beamElement == nullptr) {
                            continue;
                        }
                        if (memberId > 0 && !beamElementIdSet.contains(memberId)) {
                            beamElementIdSet.insert(memberId);
                            beamElementIds.push_back(memberId);
                        }
                    }
                }
                break;
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !elementIdSet.contains(memberId)) {
                    elementIdSet.insert(memberId);
                    elementIds.push_back(memberId);
                }
            }
            break;
        }
        case ModelTreeModel::ItemKind::Subnode:
            if (itemRef.id > 0 && !subnodeIdSet.contains(itemRef.id)) {
                subnodeIdSet.insert(itemRef.id);
                subnodeIds.push_back(itemRef.id);
            }
            break;
        case ModelTreeModel::ItemKind::Constraint:
            if (itemRef.id > 0 && !constraintIdSet.contains(itemRef.id)) {
                constraintIdSet.insert(itemRef.id);
                constraintIds.push_back(itemRef.id);
            }
            break;
        case ModelTreeModel::ItemKind::SuperElement: {
            const gt::model::SuperElement* superElement = currentModel->findSuperElement(itemRef.id);
            if (superElement == nullptr) {
                break;
            }
            if (itemRef.id > 0 && !superElementIdSet.contains(itemRef.id)) {
                superElementIdSet.insert(itemRef.id);
                superElementIds.push_back(itemRef.id);
            }
            for (int subnodeId : superElement->subnodeIds) {
                if (subnodeId > 0 && !subnodeIdSet.contains(subnodeId)) {
                    subnodeIdSet.insert(subnodeId);
                    subnodeIds.push_back(subnodeId);
                }
            }
            break;
        }
        case ModelTreeModel::ItemKind::BeamElement: {
            const gt::model::BeamElement* beamElement = currentModel->findBeamElement(itemRef.id);
            if (beamElement == nullptr) {
                break;
            }
            if (itemRef.id > 0 && !beamElementIdSet.contains(itemRef.id)) {
                beamElementIdSet.insert(itemRef.id);
                beamElementIds.push_back(itemRef.id);
            }
            break;
        }
        case ModelTreeModel::ItemKind::InflationLoad: {
            const gt::model::InflationLoad* load = currentModel->findInflationLoad(itemRef.id);
            if (load == nullptr) {
                break;
            }
            if (itemRef.id > 0 && !inflationLoadIdSet.contains(itemRef.id)) {
                inflationLoadIdSet.insert(itemRef.id);
                inflationLoadIds.push_back(itemRef.id);
            }
            for (int elementId : load->targetMembraneElementIds) {
                if (elementId > 0 && !elementIdSet.contains(elementId)) {
                    elementIdSet.insert(elementId);
                    elementIds.push_back(elementId);
                }
                const gt::model::Element* element = currentModel->findElement(elementId);
                if (element == nullptr) {
                    continue;
                }
                for (int subnodeId : element->subnodeIds) {
                    if (subnodeId > 0 && !subnodeIdSet.contains(subnodeId)) {
                        subnodeIdSet.insert(subnodeId);
                        subnodeIds.push_back(subnodeId);
                    }
                }
            }
            break;
        }
        default:
            break;
        }
    }

    // 到这里收集的都是显式选中的节点（子节点、超级单元、充气荷载目标）；再加上所选节点本身。
    QSet<int> explicitSubnodeIdSet = subnodeIdSet;
    for (int ownerId : ownerIds) {
        for (int subnodeId : currentModel->interactiveSubnodeIdsForOwner(ownerId)) {
            explicitSubnodeIdSet.insert(subnodeId);
        }
    }
    if (itemRefs.isEmpty() && !selectedSubnodeIds_.isEmpty()) {
        subnodeIds = selectedSubnodeIds_;
    } else if (!selectedSubnodeIds_.isEmpty()) {
        for (int subnodeId : selectedSubnodeIds_) {
            if (subnodeId > 0 && !subnodeIdSet.contains(subnodeId)) {
                subnodeIdSet.insert(subnodeId);
                subnodeIds.push_back(subnodeId);
            }
        }
    }
    subnodeIds = withoutElementEndpointHighlights(currentModel, subnodeIds, elementIds, beamElementIds,
                                                  explicitSubnodeIdSet);

    viewport_->setDisplaySelection(ownerIds,
                                   elementIds,
                                   subnodeIds,
                                   constraintIds,
                                   superElementIds,
                                   beamElementIds,
                                   {},
                                   {},
                                   {},
                                   inflationLoadIds);
}

void MainWindow::clearLargeViewportElementSelection() {
    largeSelectedElementIds_.clear();
    largeSelectedBeamElementIds_.clear();
    largeSelectedConstraintIds_.clear();
    largeSelectedHighlightSubnodeIds_.clear();
}

void MainWindow::setLargeViewportSelection(const QVector<int>& ownerIds,
                                           const QVector<int>& elementIds,
                                           const QVector<int>& beamElementIds,
                                           const QVector<int>& subnodeIds,
                                           const QVector<int>& constraintIds) {
    clearLargeViewportElementSelection();

    largeSelectedElementIds_.reserve(elementIds.size());
    QSet<int> seenElementIds;
    seenElementIds.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (elementId > 0 && !seenElementIds.contains(elementId)) {
            seenElementIds.insert(elementId);
            largeSelectedElementIds_.push_back(elementId);
        }
    }

    largeSelectedBeamElementIds_.reserve(beamElementIds.size());
    QSet<int> seenBeamIds;
    seenBeamIds.reserve(beamElementIds.size());
    for (int beamElementId : beamElementIds) {
        if (beamElementId > 0 && !seenBeamIds.contains(beamElementId)) {
            seenBeamIds.insert(beamElementId);
            largeSelectedBeamElementIds_.push_back(beamElementId);
        }
    }

    largeSelectedConstraintIds_.reserve(constraintIds.size());
    QSet<int> seenConstraintIds;
    seenConstraintIds.reserve(constraintIds.size());
    for (int constraintId : constraintIds) {
        if (constraintId > 0 && !seenConstraintIds.contains(constraintId)) {
            seenConstraintIds.insert(constraintId);
            largeSelectedConstraintIds_.push_back(constraintId);
        }
    }

    selectedSubnodeIds_.clear();
    selectedSubnodeIds_.reserve(subnodeIds.size());
    QSet<int> seenSubnodeIds;
    seenSubnodeIds.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (subnodeId > 0 && !seenSubnodeIds.contains(subnodeId)) {
            seenSubnodeIds.insert(subnodeId);
            selectedSubnodeIds_.push_back(subnodeId);
        }
    }

    if (modelTree_ != nullptr && modelTree_->selectionModel() != nullptr) {
        QSignalBlocker blocker(modelTree_->selectionModel());
        modelTree_->selectionModel()->clearSelection();
    }
    // 只高亮所选节点和支座上的节点，单元/梁的端节点不高亮。
    QSet<int> explicitSubnodeIds;
    if (const gt::model::GuiModel* model = activeSceneModel()) {
        for (int ownerId : ownerIds) {
            for (int subnodeId : model->interactiveSubnodeIdsForOwner(ownerId)) {
                explicitSubnodeIds.insert(subnodeId);
            }
        }
        for (const gt::model::Constraint& constraint : model->constraints()) {
            if (largeSelectedConstraintIds_.contains(constraint.id)) {
                for (int subnodeId : constraint.subnodeIds) {
                    explicitSubnodeIds.insert(subnodeId);
                }
            }
        }
        largeSelectedHighlightSubnodeIds_ = withoutElementEndpointHighlights(model,
                                                                             selectedSubnodeIds_,
                                                                             largeSelectedElementIds_,
                                                                             largeSelectedBeamElementIds_,
                                                                             explicitSubnodeIds);
    } else {
        largeSelectedHighlightSubnodeIds_ = selectedSubnodeIds_;
    }
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
        viewport_->setDisplaySelection(ownerIds,
                                       largeSelectedElementIds_,
                                       largeSelectedHighlightSubnodeIds_,
                                       largeSelectedConstraintIds_,
                                       {},
                                       largeSelectedBeamElementIds_);
    }
    if (superElementDialog_ != nullptr && editingSuperElementId_ == 0) {
        updateSuperElementDialogSelection(selectedSubnodeIds_);
    }
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

void MainWindow::setLargeViewportLineSelection(const QVector<int>& elementIds,
                                               const QVector<int>& subnodeIds) {
    clearLargeViewportElementSelection();
    largeSelectedElementIds_.reserve(elementIds.size());
    QSet<int> seenElementIds;
    seenElementIds.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (elementId > 0 && !seenElementIds.contains(elementId)) {
            seenElementIds.insert(elementId);
            largeSelectedElementIds_.push_back(elementId);
        }
    }

    selectedSubnodeIds_.clear();
    selectedSubnodeIds_.reserve(subnodeIds.size());
    QSet<int> seenSubnodeIds;
    seenSubnodeIds.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (subnodeId > 0 && !seenSubnodeIds.contains(subnodeId)) {
            seenSubnodeIds.insert(subnodeId);
            selectedSubnodeIds_.push_back(subnodeId);
        }
    }

    if (modelTree_ != nullptr && modelTree_->selectionModel() != nullptr) {
        QSignalBlocker blocker(modelTree_->selectionModel());
        modelTree_->selectionModel()->clearSelection();
    }
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
        // 单元的端节点留在 selectedSubnodeIds_ 里供操作使用，但不高亮。
        viewport_->setDisplaySelection({}, largeSelectedElementIds_, {}, {}, {}, {});
    }
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

void MainWindow::setLargeViewportBeamSelection(const QVector<int>& beamElementIds,
                                               const QVector<int>& subnodeIds) {
    clearLargeViewportElementSelection();
    largeSelectedBeamElementIds_.reserve(beamElementIds.size());
    QSet<int> seenBeamIds;
    seenBeamIds.reserve(beamElementIds.size());
    for (int beamElementId : beamElementIds) {
        if (beamElementId > 0 && !seenBeamIds.contains(beamElementId)) {
            seenBeamIds.insert(beamElementId);
            largeSelectedBeamElementIds_.push_back(beamElementId);
        }
    }

    selectedSubnodeIds_.clear();
    selectedSubnodeIds_.reserve(subnodeIds.size());
    QSet<int> seenSubnodeIds;
    seenSubnodeIds.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (subnodeId > 0 && !seenSubnodeIds.contains(subnodeId)) {
            seenSubnodeIds.insert(subnodeId);
            selectedSubnodeIds_.push_back(subnodeId);
        }
    }

    if (modelTree_ != nullptr && modelTree_->selectionModel() != nullptr) {
        QSignalBlocker blocker(modelTree_->selectionModel());
        modelTree_->selectionModel()->clearSelection();
    }
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
        // 梁的端节点留在 selectedSubnodeIds_ 里供操作使用，但不高亮。
        viewport_->setDisplaySelection({}, {}, {}, {}, {}, largeSelectedBeamElementIds_);
    }
    refreshPreviewForSelectionScalarRange();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

void MainWindow::syncModelTreeSelectionFromSubnodes(const QVector<int>& subnodeIds) {
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return;
    }
    const gt::model::GuiModel* currentModel = activeTreeModel();
    if (currentModel == nullptr) {
        return;
    }

    const QVector<int> ownerIds = ownerIdsFromSubnodeIds(*currentModel, subnodeIds);

    syncingSelection_ = true;
    QItemSelectionModel* selectionModel = modelTree_->selectionModel();
    selectionModel->clearSelection();

    if (ownerIds.isEmpty()) {
        selectionModel->setCurrentIndex(QModelIndex(), QItemSelectionModel::NoUpdate);
        syncingSelection_ = false;
        updateUtilityRailUi();
        return;
    }

    QModelIndex firstIndex;
    for (int ownerId : ownerIds) {
        const QModelIndex index =
            modelTreeModel_->indexForItemRef(ModelTreeModel::ItemKind::GeneralizedNode, ownerId);
        if (!index.isValid()) {
            continue;
        }
        expandModelTreeAncestors(modelTree_, index);
        if (!firstIndex.isValid()) {
            firstIndex = index;
        }
        selectionModel->select(index, QItemSelectionModel::Select | QItemSelectionModel::Rows);
    }

    if (firstIndex.isValid()) {
        selectionModel->setCurrentIndex(firstIndex, QItemSelectionModel::NoUpdate);
        modelTree_->scrollTo(firstIndex, QAbstractItemView::PositionAtCenter);
    }
    syncingSelection_ = false;
    updateUtilityRailUi();
}

void MainWindow::applyViewportRenderSettings(const gt::rendering::RenderSettings& settings,
                                             bool persist, bool initializing) {
    using gt::rendering::RenderMode;
    auto* button = viewportActualSectionButton_;
    if (!button || !viewport_) return;
    const bool wasStudio = viewport_->renderSettings().studio();
    if (!persist && !initializing && viewport_->renderSettings().mode == settings.mode) {
        viewport_->setRenderSettings(settings);
        return;
    }
    const bool solid = settings.mode != RenderMode::Wireframe;
    const QSignalBlocker block(button);
    if (initializing && !solid) {
        const int last = QSettings().value(QStringLiteral("viewport/rendering/last3dMode")).toInt();
        if (last >= int(RenderMode::Engineering) && last <= int(RenderMode::Presentation))
            button->setProperty("last3dMode", last);
    }
    if (solid) {
        button->setProperty("last3dMode", int(settings.mode));
        if (!settings.studio() && !button->property("showRigidBody3d").toBool()
            && !button->property("showActualSections3d").toBool())
            button->setProperty("showRigidBody3d", true);
    }
    button->setChecked(solid);
    for (auto* action : button->menu()->actions()) {
        const auto mode = action->property("renderMode");
        if (mode.isValid()) action->setChecked(mode.toInt() == int(settings.mode));
        const auto geometry = action->property("threeDimensionalMode").toString();
        if (geometry == QStringLiteral("rigidBody")) action->setChecked(button->property("showRigidBody3d").toBool());
        if (geometry == QStringLiteral("actualSection")) action->setChecked(button->property("showActualSections3d").toBool());
    }
    viewport_->setRenderSettings(settings);
    if (!initializing) updateViewportDisplayOptions();

    // Change the animation default only when crossing between engineering and studio modes.
    auto* combo = viewportAnimationResultCombo_;
    if (combo && (initializing || wasStudio != settings.studio())) {
        QSignalBlocker comboBlock(combo);
        if (!initializing) comboBlock.unblock();
        const auto original = QStringLiteral("appearance");
        if (settings.studio()) {
            combo->setProperty("priorResult", combo->currentData());
            combo->setCurrentIndex(combo->findData(original));
        } else if (combo->currentData() == original) {
            combo->setCurrentIndex(qMax(0, combo->findData(combo->property("priorResult"))));
        }
    }
    if (!initializing) updateViewportExportButtonsUi();
    if (persist) {
        RenderSettingsDialog::save(settings);
        QSettings().setValue(QStringLiteral("viewport/rendering/last3dMode"), button->property("last3dMode"));
    }
}

void MainWindow::editViewportRenderSettings() {
    if (!viewport_ || !viewportActualSectionButton_) return;
    auto* button = viewportActualSectionButton_;
    auto* combo = viewportAnimationResultCombo_;
    const auto previous = viewport_->renderSettings();
    const auto previousMode = button->property("last3dMode");
    const auto rigid = button->property("showRigidBody3d");
    const auto result = combo->currentIndex();
    const auto priorResult = combo->property("priorResult");
    auto draft = previous;
    auto preview = [this](const auto& settings) { applyViewportRenderSettings(settings, false); };
    if (!draft.studio()) {
        draft.mode = gt::rendering::RenderMode::Realistic;
        preview(draft);
    }
    if (RenderSettingsDialog::edit(this, draft, preview)) {
        applyViewportRenderSettings(draft, true);
    } else {
        button->setProperty("last3dMode", previousMode);
        button->setProperty("showRigidBody3d", rigid);
        preview(previous);
        combo->setProperty("priorResult", priorResult);
        combo->setCurrentIndex(result);
    }
}

bool MainWindow::assetEditingBusy() const {
    return modelFileOpenRunning() || projectSaveInProgress_ || sectionOptimizationRunning_
        || constructionSimulationRunning() || structuralOptimizationRunning() || solveInProgress_
        || std::any_of(backgroundSolveJobs_.cbegin(), backgroundSolveJobs_.cend(),
                       [](const auto& job) { return job.running; });
}

void MainWindow::applyBodyAppearance(const BodyAppearanceEditor& editor) {
    const QString title = gt::ui::isEnglish() ? QStringLiteral("Body appearance") : QStringLiteral("刚体外观");
    if (assetEditingBusy()) {
        refreshContextInspector();
        QMessageBox::information(this, title, gt::ui::isEnglish()
            ? QStringLiteral("Wait for the current task to finish before editing the model.")
            : QStringLiteral("请在当前任务完成后编辑模型。"));
        return;
    }
    QVector<QPair<int, gt::rendering::AssetAppearance>> changes;
    for (int id : editor.bodyIds()) {
        const auto* node = guiModel_.findGeneralizedNode(id);
        if (!node) return;
        const auto appearance = editor.edited(node->appearance);
        if (appearance != node->appearance) changes.append({id, appearance});
    }
    if (changes.isEmpty()) return;
    if (!prepareModellingMutation(ModellingMutationImpact::DisplayOnly, title)) {
        refreshContextInspector();
        return;
    }
    for (const auto& [id, appearance] : std::as_const(changes))
        guiModel_.findGeneralizedNodeMutable(id)->appearance = appearance;
    finishAssetChanges(false);
}

void MainWindow::editAssetAppearance() {
    const QString title = gt::ui::isEnglish() ? QStringLiteral("Appearance and collision") : QStringLiteral("外观与碰撞");
    if (assetEditingBusy()) {
        QMessageBox::information(this, title, gt::ui::isEnglish()
            ? QStringLiteral("Wait for the current task to finish before editing the model.")
            : QStringLiteral("请在当前任务完成后编辑模型。"));
        return;
    }
    const bool geometry = currentWorkspaceTab_ == GeometryTab && geometryWorkbench_;
    if (geometry && geometryReconcileQueued_) reconcileGeometry();
    if (guiModel_.beamElements().empty()
        && std::none_of(guiModel_.elements().begin(), guiModel_.elements().end(),
                        [](const auto& e) { return !gt::model::isContactElement(e); })
        && std::none_of(guiModel_.generalizedNodes().begin(), guiModel_.generalizedNodes().end(),
                        [](const auto& n) { return !n.meshVertices.empty() && !n.meshFaces.empty(); })) {
        QMessageBox::information(this, title, gt::ui::isEnglish()
            ? QStringLiteral("Create a rigid body or a structural element first.")
            : QStringLiteral("请先创建刚体或结构单元。"));
        return;
    }
    auto ids = [](const QVector<int>& values) { return QSet<int>(values.begin(), values.end()); };
    AssetAppearanceDialog dialog(guiModel_, this);
    if (geometry) {
        QSet<int> owners;
        for (int id : geometryWorkbench_->selectedObjectIds()) {
            if (const auto* object = geometryWorkbench_->findObject(id); object && object->bodyNodeId > 0)
                owners.insert(object->bodyNodeId);
        }
        if (owners.isEmpty() && !geometryWorkbench_->selectedObjectIds().isEmpty()) {
            QMessageBox::information(this, title, gt::ui::isEnglish() ? QStringLiteral("Select a solid body.") : QStringLiteral("请选择实体构件。"));
            return;
        }
        dialog.setSelectedIds(owners, {}, {});
    } else {
        dialog.setSelectedIds(ids(selectedOwnerNodeIds()), ids(aiSelectedLineElementIds()), ids(aiSelectedBeamElementIds()));
    }
    if (dialog.exec() != QDialog::Accepted || !dialog.changed()) return;
    const auto impact = dialog.physicsChanged() ? ModellingMutationImpact::StructuralInvalidating
                                                   : ModellingMutationImpact::DisplayOnly;
    if (!prepareModellingMutation(impact, title)) return;
    dialog.applyTo(guiModel_);
    finishAssetChanges(dialog.physicsChanged());
}

void MainWindow::finishAssetChanges(bool physicsChanged) {
    if (!physicsChanged) {
        modellingUndoStack_.back().appearanceOnly = true;
        synchronizeAssetAppearances(modellingUndoStack_.back().model, guiModel_);
    } else {
        if (geometryWorkbench_) geometryWorkbench_->refreshBodyProperties(guiModel_);
        markProjectDirty();
        refreshModelTreeView();
        refreshSceneModelBindings();
        updateUtilityRailUi();
    }
}

void MainWindow::synchronizeAssetAppearances(const gt::model::GuiModel& previous,
                                             const gt::model::GuiModel& next) {
    // Only copy changed appearance fields. Analysis snapshots have independent geometry and results.
    using Changes = std::vector<std::pair<int, gt::rendering::AssetAppearance>>;
    Changes nodes, elements, beams;
    for (const auto& n : next.generalizedNodes()) {
        const auto* old = previous.findGeneralizedNode(n.id);
        if (old && old->appearance != n.appearance) nodes.emplace_back(n.id, n.appearance);
    }
    for (const auto& e : next.elements()) {
        const auto* old = previous.findElement(e.id);
        if (old && old->appearance != e.appearance) elements.emplace_back(e.id, e.appearance);
    }
    for (const auto& b : next.beamElements()) {
        const auto* old = previous.findBeamElement(b.id);
        if (old && old->appearance != b.appearance) beams.emplace_back(b.id, b.appearance);
    }
    auto apply = [&](gt::model::GuiModel& model) {
        if (model.generalizedNodes().empty()) return;
        for (const auto& [id, style] : nodes)
            if (auto* n = model.findGeneralizedNodeMutable(id)) n->appearance = style;
        for (const auto& [id, style] : elements) model.setElementAppearance(id, style);
        for (const auto& [id, style] : beams) model.setBeamAppearance(id, style);
    };
    if (&next != &guiModel_) apply(guiModel_);
    if (geometryWorkbench_) geometryWorkbench_->refreshBodyProperties(guiModel_);
    apply(designedModel_);
    apply(topologyDesignState_.designModel);
    apply(parameterDesignState_.designModel);
    apply(shapeDesignState_.designModel);
    for (auto& task : analysisTaskState_.tasks) {
        apply(task.resultModel);
        apply(task.staticResult.referenceModel);
        apply(task.staticResult.finalStep.previewModel);
        for (auto& step : task.staticResult.steps) apply(step.previewModel);
        apply(task.drivenResult.baseModel);
        for (auto& step : task.drivenResult.steps) apply(step.previewModel);
    }
    cachedTopologyGalleryKey_.clear();
    clearAnalysisPreviewCache();
    invalidateAiToolCache(QStringLiteral("appearance"));
    if (designedModelSourceVersion_ == modellingModelVersion_) ++designedModelSourceVersion_;
    completeModellingMutation(ModellingMutationImpact::DisplayOnly);
    // Rebinding the tree clears its selection. A finish change only requires
    // an in-place viewport refresh when editing the modelling model.
    if (currentWorkspaceTab_ == ModellingTab) {
        if (viewport_) viewport_->setGuiModel(activeSceneModel());
    } else {
        refreshSceneModelBindings();
    }
    refreshContextInspector();
}

void MainWindow::updateViewportDisplayOptions() {
    if (viewport_ == nullptr) {
        return;
    }

    SceneViewportWidget::DisplayOptions options = viewport_->displayOptions();
    for (QToolButton* button : viewportOverlayButtons_) {
        if (button == nullptr) {
            continue;
        }
        const QString key = button->property("overlayKey").toString();
        if (key == QStringLiteral("VIS")) {
            options.showNodes = button->property("showNodes").toBool();
            options.showReference = button->property("showReference").toBool();
            options.showLoads = button->property("showLoads").toBool();
            options.showSelfWeightLoads = button->property("showSelfWeight").toBool();
            options.showConstraints = button->property("showConstraints").toBool();
            options.showGround = button->property("showGround").toBool();
            options.showMembranes = button->property("showMembranes").toBool();
        } else if (key == QStringLiteral("VAL")) {
            options.showValues = button->isChecked();
        } else if (key == QStringLiteral("ID")) {
            options.showIds = button->isChecked();
        } else if (key == QStringLiteral("SEL")) {
            options.showOnlySelection = button->isChecked();
        }
    }
    // 三维坐标轴是绘图区的基础方向提示，固定显示，不再占用右侧开关位。
    options.showAxis = true;
    options.showMembranePrincipalDirections =
        options.showMembranes && showViewportMembranePrincipalDirections_;
    // 3D 总开关下可分别启用真实刚体和单元实际截面；线图仍采用简化刚体与单元中心线。
    options.showActualSections = false;
    options.showSolidEdges = false;
    if (viewportActualSectionButton_ != nullptr) {
        const QString previewKind =
            taskTree_ != nullptr && taskTree_->currentItem() != nullptr
                ? taskTree_->currentItem()->data(0, kTaskPreviewKindRole).toString()
                : QString();
        const QString itemKind =
            taskTree_ != nullptr && taskTree_->currentItem() != nullptr
                ? taskTree_->currentItem()->data(0, kTaskItemKindRole).toString()
                : QString();
        const bool stressPreview =
            (currentWorkspaceTab_ == AnalysisTab || currentWorkspaceTab_ == DesignTab)
            && previewComponent(previewKind).trimmed().toLower() == QStringLiteral("stress");
        const bool postPreview =
            (currentWorkspaceTab_ == AnalysisTab || currentWorkspaceTab_ == DesignTab)
            && (itemKind == QStringLiteral("analysis_preview")
                || itemKind == QStringLiteral("preview"))
            && !previewKind.isEmpty();
        const bool actualSectionAvailable = !postPreview || stressPreview;
        viewportActualSectionButton_->setEnabled(true);
        if (QMenu* menu = viewportActualSectionButton_->menu()) {
            for (QAction* action : menu->actions()) {
                if (action->property("threeDimensionalMode").toString() == QStringLiteral("actualSection")) {
                    action->setEnabled(actualSectionAvailable);
                    action->setToolTip(
                        actualSectionAvailable
                            ? QCoreApplication::translate("CGCS", "按实际截面尺寸显示线单元和梁单元")
                            : QCoreApplication::translate("CGCS", "当前后处理结果不支持单元实际截面 3D"));
                    break;
                }
            }
        }
        const bool threeDimensionalModeEnabled = viewportActualSectionButton_->isChecked();
        const bool showRigidBody3d =
            viewportActualSectionButton_->property("showRigidBody3d").toBool();
        const bool showActualSections3d =
            viewportActualSectionButton_->property("showActualSections3d").toBool();
        options.showSolidEdges = threeDimensionalModeEnabled && showRigidBody3d;
        options.showActualSections = threeDimensionalModeEnabled
                                     && actualSectionAvailable
                                     && showActualSections3d;
        const auto modeName = RenderSettingsDialog::modeName(viewport_->renderSettings().mode);
        viewportActualSectionButton_->setToolTip(
            (gt::ui::isEnglish()
                ? QStringLiteral("3D · %1\nClick to toggle wireframe. Open the menu for modes, lighting and materials.")
                : QStringLiteral("3D · %1\n单击切换线框，点下拉箭头选择模式、光照与材质。")).arg(modeName));
        viewportActualSectionButton_->setAccessibleName(QCoreApplication::translate("CGCS", "3D 显示模式"));
    }
    if (viewportLoadDisplayButton_ != nullptr) {
        const bool slidingAvailable = selectedAnalysisTaskHasSlidingResults();
        viewportLoadDisplayButton_->setProperty("slidingAvailable", slidingAvailable);
        if (!slidingAvailable) {
            viewportLoadDisplayButton_->setProperty("showSliding", false);
        }
    }
    options.visibleLoadGroupIds = visibleViewportLoadGroupIds_;
    options.showGroundReactions = showViewportGroundReactions_;
    viewport_->setDisplayOptions(options);
    refreshContextInspector();
}

void MainWindow::rebuildGroundDisplayMenu() {
    if (viewportGroundDisplayMenu_ == nullptr) {
        return;
    }

    QSignalBlocker menuBlocker(viewportGroundDisplayMenu_);
    viewportGroundDisplayMenu_->clear();

    QAction* reactionAction = viewportGroundDisplayMenu_->addAction(QCoreApplication::translate("CGCS", "显示地面反力"));
    reactionAction->setCheckable(true);
    reactionAction->setChecked(showViewportGroundReactions_);
    connect(reactionAction, &QAction::triggered, this, [this](bool checked) {
        showViewportGroundReactions_ = checked;
        updateViewportDisplayOptions();
    });

    if (viewportGroundDisplayButton_ != nullptr) {
        viewportGroundDisplayButton_->setText(QStringLiteral("GD"));
        viewportGroundDisplayButton_->setToolTip(
            showViewportGroundReactions_
                ? QCoreApplication::translate("CGCS", "显示地面：显示地面反力")
                : QCoreApplication::translate("CGCS", "显示地面：隐藏地面反力"));
    }
}

void MainWindow::rebuildMembraneDisplayMenu() {
    if (viewportMembraneDisplayMenu_ == nullptr) {
        return;
    }

    QSignalBlocker menuBlocker(viewportMembraneDisplayMenu_);
    viewportMembraneDisplayMenu_->clear();

    const bool membraneIsN2 =
        viewportMembraneContourComponentKey_.compare(QStringLiteral("N2"), Qt::CaseInsensitive) == 0;
    const bool membraneIsN12 =
        viewportMembraneContourComponentKey_.compare(QStringLiteral("N12"), Qt::CaseInsensitive) == 0;

    QAction* forceN1Action = viewportMembraneDisplayMenu_->addAction(QCoreApplication::translate("CGCS", "云图 N1"));
    viewportMembraneDisplayMenu_->setToolTipsVisible(true);
    forceN1Action->setToolTip(QCoreApplication::translate("CGCS", "类型 1：参考材料方向 1 的 PK2 应力（膜力除以参考厚度）"));
    forceN1Action->setCheckable(true);
    forceN1Action->setChecked(!membraneIsN2 && !membraneIsN12);
    connect(forceN1Action, &QAction::triggered, this, [this]() {
        viewportMembraneContourComponentKey_ = QStringLiteral("N1");
        refreshViewportPreviewOnly();
        updateViewportDisplayOptions();
    });

    QAction* forceN2Action = viewportMembraneDisplayMenu_->addAction(QCoreApplication::translate("CGCS", "云图 N2"));
    forceN2Action->setToolTip(QCoreApplication::translate("CGCS", "类型 1：参考材料方向 2 的 PK2 应力（膜力除以参考厚度）"));
    forceN2Action->setCheckable(true);
    forceN2Action->setChecked(membraneIsN2);
    connect(forceN2Action, &QAction::triggered, this, [this]() {
        viewportMembraneContourComponentKey_ = QStringLiteral("N2");
        refreshViewportPreviewOnly();
        updateViewportDisplayOptions();
    });

    QAction* forceN12Action = viewportMembraneDisplayMenu_->addAction(QCoreApplication::translate("CGCS", "云图 N12（剪力）"));
    forceN12Action->setToolTip(QCoreApplication::translate("CGCS", "类型 1：参考材料方向的 PK2 剪应力（膜力除以参考厚度）"));
    forceN12Action->setCheckable(true);
    forceN12Action->setChecked(membraneIsN12);
    connect(forceN12Action, &QAction::triggered, this, [this]() {
        viewportMembraneContourComponentKey_ = QStringLiteral("N12");
        refreshViewportPreviewOnly();
        updateViewportDisplayOptions();
    });

    viewportMembraneDisplayMenu_->addSeparator();

    QAction* directionAction = viewportMembraneDisplayMenu_->addAction(QCoreApplication::translate("CGCS", "显示膜主方向"));
    directionAction->setCheckable(true);
    directionAction->setChecked(showViewportMembranePrincipalDirections_);
    connect(directionAction, &QAction::triggered, this, [this](bool checked) {
        showViewportMembranePrincipalDirections_ = checked;
        updateViewportDisplayOptions();
    });

    if (viewportMembraneDisplayButton_ != nullptr) {
        viewportMembraneDisplayButton_->setText(QStringLiteral("MEM"));
        viewportMembraneDisplayButton_->setToolTip(
            showViewportMembranePrincipalDirections_
                ? QCoreApplication::translate("CGCS", "显示膜面：云图 %1，主方向已显示").arg(viewportMembraneContourComponentKey_)
                : QCoreApplication::translate("CGCS", "显示膜面：云图 %1").arg(viewportMembraneContourComponentKey_));
    }
}

void MainWindow::rebuildLoadDisplayMenu() {
    if (viewportLoadDisplayMenu_ == nullptr || viewportLoadDisplayButton_ == nullptr) {
        return;
    }

    viewportLoadDisplayMenu_->clear();

    const gt::model::GuiModel* model = activeSceneModel();
    if (model == nullptr) {
        model = &guiModel_;
    }

    QSet<int> availableGroupIds;
    for (const gt::model::LoadGroup& group : model->loadGroups()) {
        availableGroupIds.insert(group.id);
    }
    for (const gt::model::PointLoad& load : model->loads()) {
        availableGroupIds.insert(load.groupId);
    }
    for (const gt::model::LineLoad& load : model->lineLoads()) {
        availableGroupIds.insert(load.groupId);
    }
    for (const gt::model::SurfaceLoad& load : model->surfaceLoads()) {
        availableGroupIds.insert(load.groupId);
    }
    for (const gt::model::TemperatureLoad& load : model->temperatureLoads()) {
        availableGroupIds.insert(load.groupId);
    }
    for (const gt::model::InflationLoad& load : model->inflationLoads()) {
        availableGroupIds.insert(load.groupId);
    }
    // 自重荷载每个有质量的节点一支箭头，太密；它有单独的开关（默认关），不进分组过滤。
    const int selfWeightGroupId = model->selfWeightGroupId();
    availableGroupIds.remove(selfWeightGroupId);
    const bool hasSelfWeightLoads =
        selfWeightGroupId > 0
        && std::any_of(model->loads().begin(), model->loads().end(), [selfWeightGroupId](const gt::model::PointLoad& load) {
               return load.groupId == selfWeightGroupId;
           });
    if (!visibleViewportLoadGroupIds_.isEmpty()) {
        QSet<int> retainedGroupIds;
        for (int groupId : visibleViewportLoadGroupIds_) {
            if (availableGroupIds.contains(groupId)) {
                retainedGroupIds.insert(groupId);
            }
        }
        visibleViewportLoadGroupIds_ = retainedGroupIds;
        if (visibleViewportLoadGroupIds_.size() == availableGroupIds.size()) {
            visibleViewportLoadGroupIds_.clear();
        }
    }

    QVector<int> groupIds;
    groupIds.reserve(availableGroupIds.size());
    for (int groupId : availableGroupIds) {
        groupIds.push_back(groupId);
    }
    std::sort(groupIds.begin(), groupIds.end());

    auto groupName = [model](int groupId) {
        for (const gt::model::LoadGroup& group : model->loadGroups()) {
            if (group.id == groupId) {
                return group.name.isEmpty()
                           ? QCoreApplication::translate("CGCS", "荷载组 %1").arg(groupId)
                           : group.name;
            }
        }
        return groupId > 0 ? QCoreApplication::translate("CGCS", "荷载组 %1").arg(groupId) : QStringLiteral("未分组");
    };

    auto* panel = new QWidget(viewportLoadDisplayMenu_);
    panel->setObjectName(QStringLiteral("viewportDisplayPopupPanel"));
    panel->setFixedWidth(gt::ui::dp(196));
    auto* panelLayout = new QVBoxLayout(panel);
    panelLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10),
                                    gt::ui::dp(12), gt::ui::dp(10));
    panelLayout->setSpacing(gt::ui::dp(4));

    auto addDisplayCheck = [this, panel, panelLayout](const QString& text,
                                                      const char* propertyName,
                                                      bool enabled = true) {
        auto* check = new QCheckBox(text, panel);
        check->setObjectName(QStringLiteral("viewportDisplayPopupCheck"));
        check->setChecked(viewportLoadDisplayButton_->property(propertyName).toBool());
        check->setEnabled(enabled);
        panelLayout->addWidget(check);
        connect(check, &QCheckBox::toggled, this, [this, propertyName](bool checked) {
            if (viewportLoadDisplayButton_ == nullptr) {
                return;
            }
            viewportLoadDisplayButton_->setProperty(propertyName, checked);
            updateViewportDisplayOptions();
            if (QString::fromLatin1(propertyName) == QStringLiteral("showSliding")) {
                refreshViewportPreviewOnly();
            }
        });
        return check;
    };

    addDisplayCheck(QStringLiteral("节点"), "showNodes");
    addDisplayCheck(QStringLiteral("参考模型"), "showReference");
    // 荷载主开关不走通用 addDisplayCheck：它必须和下面的分组勾选保持同一状态，
    // 否则会出现"列表里全未勾选、视口却画出全部荷载"的错位（见下方 syncLoadGroupChecks）。
    auto* loadCheck = new QCheckBox(QCoreApplication::translate("CGCS", "荷载"), panel);
    loadCheck->setObjectName(QStringLiteral("viewportDisplayPopupCheck"));
    loadCheck->setChecked(viewportLoadDisplayButton_->property("showLoads").toBool());
    panelLayout->addWidget(loadCheck);

    // 荷载工况一键全选/全不选。
    auto* loadSelectRow = new QWidget(panel);
    auto* loadSelectLayout = new QHBoxLayout(loadSelectRow);
    loadSelectLayout->setContentsMargins(gt::ui::dp(20), 0, 0, 0);
    loadSelectLayout->setSpacing(gt::ui::dp(10));
    auto makeLoadLinkButton = [loadSelectRow, loadSelectLayout](const QString& text) {
        auto* btn = new QToolButton(loadSelectRow);
        btn->setText(text);
        btn->setAutoRaise(true);
        btn->setCursor(Qt::PointingHandCursor);
        btn->setStyleSheet(QStringLiteral(
            "QToolButton { color:#7db4ff; background:transparent; border:none; padding:0; }"
            "QToolButton:hover { color:#a4ccff; }"
            "QToolButton:disabled { color:#5c6873; }"));
        loadSelectLayout->addWidget(btn, 0);
        return btn;
    };
    QToolButton* loadSelectAllBtn = makeLoadLinkButton(QStringLiteral("全选"));
    QToolButton* loadSelectNoneBtn = makeLoadLinkButton(QStringLiteral("全不选"));
    loadSelectLayout->addStretch(1);
    loadSelectAllBtn->setEnabled(!groupIds.isEmpty());
    loadSelectNoneBtn->setEnabled(!groupIds.isEmpty());
    panelLayout->addWidget(loadSelectRow);

    auto* loadList = new QListWidget(panel);
    loadList->setObjectName(QStringLiteral("viewportLoadGroupList"));
    loadList->setFixedHeight(gt::ui::dp(112));
    loadList->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    loadList->setVerticalScrollMode(QAbstractItemView::ScrollPerPixel);
    loadList->setAlternatingRowColors(false);
    loadList->setEnabled(loadCheck->isChecked() && !groupIds.isEmpty());
    if (groupIds.isEmpty()) {
        auto* emptyItem = new QListWidgetItem(QCoreApplication::translate("CGCS", "当前模型没有荷载组"), loadList);
        emptyItem->setFlags(Qt::NoItemFlags);
    } else {
        for (int groupId : groupIds) {
            auto* item = new QListWidgetItem(groupName(groupId), loadList);
            item->setData(Qt::UserRole, groupId);
            item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        }
    }
    panelLayout->addWidget(loadList);

    auto* selfWeightCheck = new QCheckBox(QCoreApplication::translate("CGCS", "自重荷载"), panel);
    selfWeightCheck->setObjectName(QStringLiteral("viewportDisplayPopupCheck"));
    selfWeightCheck->setToolTip(QCoreApplication::translate("CGCS", "自动生成的自重荷载：每个有质量的节点一支箭头，默认不显示。"));
    selfWeightCheck->setChecked(viewportLoadDisplayButton_->property("showSelfWeight").toBool());
    panelLayout->addWidget(selfWeightCheck);
    const auto syncSelfWeightCheckEnabled = [selfWeightCheck, hasSelfWeightLoads](bool showLoads) {
        selfWeightCheck->setEnabled(showLoads && hasSelfWeightLoads);
    };
    syncSelfWeightCheckEnabled(loadCheck->isChecked());
    connect(selfWeightCheck, &QCheckBox::toggled, this, [this](bool checked) {
        if (viewportLoadDisplayButton_ == nullptr) {
            return;
        }
        viewportLoadDisplayButton_->setProperty("showSelfWeight", checked);
        updateViewportDisplayOptions();
    });

    // 勾选状态的唯一真值来源：主开关 showLoads + 过滤集（空集=全部显示）。主开关关闭时
    // 一律显示为未勾选——否则"荷载"未勾而各组全勾，跟视口一个荷载都不画自相矛盾。
    const auto syncLoadGroupChecks = [this, loadList](bool showLoads) {
        const QSignalBlocker blocker(loadList);
        const bool showAllGroups = visibleViewportLoadGroupIds_.isEmpty();
        for (int row = 0; row < loadList->count(); ++row) {
            QListWidgetItem* item = loadList->item(row);
            if (item == nullptr || !(item->flags() & Qt::ItemIsUserCheckable)) {
                continue;
            }
            const int groupId = item->data(Qt::UserRole).toInt();
            const bool visible =
                showLoads && (showAllGroups || visibleViewportLoadGroupIds_.contains(groupId));
            item->setCheckState(visible ? Qt::Checked : Qt::Unchecked);
        }
    };
    syncLoadGroupChecks(loadCheck->isChecked());

    connect(loadCheck, &QCheckBox::toggled, this,
            [this, loadList, groupIds, syncLoadGroupChecks, syncSelfWeightCheckEnabled](bool checked) {
        if (viewportLoadDisplayButton_ == nullptr) {
            return;
        }
        // 只翻主开关，保留用户的分组过滤；重新打开时按过滤集回填勾选状态。
        viewportLoadDisplayButton_->setProperty("showLoads", checked);
        syncLoadGroupChecks(checked);
        loadList->setEnabled(checked && !groupIds.isEmpty());
        syncSelfWeightCheckEnabled(checked);
        updateViewportDisplayOptions();
    });
    connect(loadList, &QListWidget::itemChanged, this,
            [this, loadCheck, loadList, availableGroupIds, syncSelfWeightCheckEnabled](QListWidgetItem* item) {
        if (item == nullptr || viewportLoadDisplayButton_ == nullptr) {
            return;
        }
        const int groupId = item->data(Qt::UserRole).toInt();
        if (!availableGroupIds.contains(groupId)) {
            return;
        }
        const bool wasShowingLoads = viewportLoadDisplayButton_->property("showLoads").toBool();
        if (item->checkState() == Qt::Checked) {
            if (!wasShowingLoads) {
                visibleViewportLoadGroupIds_.clear();
                visibleViewportLoadGroupIds_.insert(groupId);
                viewportLoadDisplayButton_->setProperty("showLoads", true);
                QSignalBlocker blocker(loadCheck);
                loadCheck->setChecked(true);
                loadList->setEnabled(true);
            } else if (!visibleViewportLoadGroupIds_.isEmpty()) {
                visibleViewportLoadGroupIds_.insert(groupId);
            }
        } else {
            if (visibleViewportLoadGroupIds_.isEmpty()) {
                visibleViewportLoadGroupIds_ = availableGroupIds;
            }
            visibleViewportLoadGroupIds_.remove(groupId);
            if (visibleViewportLoadGroupIds_.isEmpty()) {
                viewportLoadDisplayButton_->setProperty("showLoads", false);
                QSignalBlocker blocker(loadCheck);
                loadCheck->setChecked(false);
                loadList->setEnabled(false);
            }
        }
        if (visibleViewportLoadGroupIds_.size() == availableGroupIds.size()) {
            visibleViewportLoadGroupIds_.clear();
        }
        syncSelfWeightCheckEnabled(viewportLoadDisplayButton_->property("showLoads").toBool());
        updateViewportDisplayOptions();
    });

    auto setAllLoadGroups = [this, loadCheck, loadList, syncLoadGroupChecks, syncSelfWeightCheckEnabled](bool selectAll) {
        if (viewportLoadDisplayButton_ == nullptr) {
            return;
        }
        visibleViewportLoadGroupIds_.clear(); // 空集=全部显示；全不选用 showLoads=false 表达
        viewportLoadDisplayButton_->setProperty("showLoads", selectAll);
        {
            const QSignalBlocker checkBlocker(loadCheck);
            loadCheck->setChecked(selectAll);
        }
        syncLoadGroupChecks(selectAll);
        loadList->setEnabled(selectAll && loadList->count() > 0);
        syncSelfWeightCheckEnabled(selectAll);
        updateViewportDisplayOptions();
    };
    connect(loadSelectAllBtn, &QToolButton::clicked, this,
            [setAllLoadGroups]() { setAllLoadGroups(true); });
    connect(loadSelectNoneBtn, &QToolButton::clicked, this,
            [setAllLoadGroups]() { setAllLoadGroups(false); });

    addDisplayCheck(QStringLiteral("约束"), "showConstraints");
    QCheckBox* groundCheck = addDisplayCheck(QStringLiteral("地面"), "showGround");
    auto* reactionCheck = new QCheckBox(QCoreApplication::translate("CGCS", "    地面反力"), panel);
    reactionCheck->setChecked(showViewportGroundReactions_);
    reactionCheck->setEnabled(groundCheck->isChecked());
    panelLayout->addWidget(reactionCheck);
    connect(groundCheck, &QCheckBox::toggled, reactionCheck, &QWidget::setEnabled);
    connect(reactionCheck, &QCheckBox::toggled, this, [this](bool checked) {
        showViewportGroundReactions_ = checked;
        updateViewportDisplayOptions();
    });

    QCheckBox* membraneCheck = addDisplayCheck(QStringLiteral("膜"), "showMembranes");
    auto* membraneOptions = new QWidget(panel);
    auto* membraneOptionsLayout = new QVBoxLayout(membraneOptions);
    membraneOptionsLayout->setContentsMargins(gt::ui::dp(20), 0, 0, 0);
    membraneOptionsLayout->setSpacing(gt::ui::dp(2));
    auto* membraneN1 = new QRadioButton(QCoreApplication::translate("CGCS", "云图 N1"), membraneOptions);
    auto* membraneN2 = new QRadioButton(QCoreApplication::translate("CGCS", "云图 N2"), membraneOptions);
    auto* membraneN12 = new QRadioButton(QCoreApplication::translate("CGCS", "云图 N12（剪力）"), membraneOptions);
    membraneN1->setToolTip(QCoreApplication::translate("CGCS", "类型 1：参考材料方向 1 的 PK2 应力（膜力除以参考厚度）"));
    membraneN2->setToolTip(QCoreApplication::translate("CGCS", "类型 1：参考材料方向 2 的 PK2 应力（膜力除以参考厚度）"));
    membraneN12->setToolTip(QCoreApplication::translate("CGCS", "类型 1：参考材料方向的 PK2 剪应力（膜力除以参考厚度）"));
    const QString membraneComponent = viewportMembraneContourComponentKey_.trimmed().toUpper();
    membraneN1->setChecked(membraneComponent != QStringLiteral("N2")
                           && membraneComponent != QStringLiteral("N12"));
    membraneN2->setChecked(membraneComponent == QStringLiteral("N2"));
    membraneN12->setChecked(membraneComponent == QStringLiteral("N12"));
    membraneOptionsLayout->addWidget(membraneN1);
    membraneOptionsLayout->addWidget(membraneN2);
    membraneOptionsLayout->addWidget(membraneN12);
    membraneOptions->setEnabled(membraneCheck->isChecked());
    panelLayout->addWidget(membraneOptions);
    connect(membraneCheck, &QCheckBox::toggled, membraneOptions, &QWidget::setEnabled);
    const auto selectMembraneComponent = [this](const QString& component) {
        viewportMembraneContourComponentKey_ = component;
        refreshViewportPreviewOnly();
        updateViewportDisplayOptions();
    };
    connect(membraneN1, &QRadioButton::clicked, this,
            [selectMembraneComponent]() { selectMembraneComponent(QStringLiteral("N1")); });
    connect(membraneN2, &QRadioButton::clicked, this,
            [selectMembraneComponent]() { selectMembraneComponent(QStringLiteral("N2")); });
    connect(membraneN12, &QRadioButton::clicked, this,
            [selectMembraneComponent]() { selectMembraneComponent(QStringLiteral("N12")); });
    auto* directionCheck = new QCheckBox(QCoreApplication::translate("CGCS", "    膜主方向"), panel);
    directionCheck->setChecked(showViewportMembranePrincipalDirections_);
    directionCheck->setEnabled(membraneCheck->isChecked());
    panelLayout->addWidget(directionCheck);
    connect(membraneCheck, &QCheckBox::toggled, directionCheck, &QWidget::setEnabled);
    connect(directionCheck, &QCheckBox::toggled, this, [this](bool checked) {
        showViewportMembranePrincipalDirections_ = checked;
        updateViewportDisplayOptions();
    });

    const bool slidingAvailable = viewportLoadDisplayButton_->property("slidingAvailable").toBool();
    QCheckBox* slidingCheck = addDisplayCheck(QStringLiteral("滑动"),
                                              "showSliding",
                                              slidingAvailable);
    slidingCheck->setToolTip(slidingAvailable
                                 ? QCoreApplication::translate("CGCS", "显示摩擦滑动方向")
                                 : QCoreApplication::translate("CGCS", "当前任务没有可显示的滑动结果"));

    auto* panelAction = new QWidgetAction(viewportLoadDisplayMenu_);
    panelAction->setDefaultWidget(panel);
    viewportLoadDisplayMenu_->addAction(panelAction);

    const int enabledCount =
        (viewportLoadDisplayButton_->property("showNodes").toBool() ? 1 : 0)
        + (viewportLoadDisplayButton_->property("showReference").toBool() ? 1 : 0)
        + (viewportLoadDisplayButton_->property("showLoads").toBool() ? 1 : 0)
        + (viewportLoadDisplayButton_->property("showConstraints").toBool() ? 1 : 0)
        + (viewportLoadDisplayButton_->property("showGround").toBool() ? 1 : 0)
        + (viewportLoadDisplayButton_->property("showMembranes").toBool() ? 1 : 0)
        + (viewportLoadDisplayButton_->property("showSliding").toBool() ? 1 : 0);
    viewportLoadDisplayButton_->setToolTip(
        QCoreApplication::translate("CGCS", "显示内容：已启用 %1 项").arg(enabledCount));
}

void MainWindow::applyPostImportViewportDefaults() {
    if (viewport_ == nullptr) {
        return;
    }

    for (QToolButton* button : viewportOverlayButtons_) {
        if (button == nullptr) {
            continue;
        }
        const QString key = button->property("overlayKey").toString();
        if (key == QStringLiteral("VIS")) {
            button->setProperty("showLoads", false);
        } else if (key == QStringLiteral("SEL")) {
            button->setChecked(false);
        }
    }
    updateViewportDisplayOptions();
    viewport_->fitView();
}

QVector<int> MainWindow::selectedTreeSubnodeIds() const {
    QVector<int> subnodeIds;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return subnodeIds;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    subnodeIds.reserve(rows.size());
    QSet<int> seen;
    seen.reserve(rows.size());
    for (const QModelIndex& index : rows) {
        const QVector<int> ids = modelTreeModel_->subnodeIdsForIndex(index);
        for (int id : ids) {
            if (id > 0 && !seen.contains(id)) {
                seen.insert(id);
                subnodeIds.push_back(id);
            }
        }
    }
    return subnodeIds;
}

QVector<int> MainWindow::selectedElementIds() const {
    if (!largeSelectedElementIds_.isEmpty()
        && (modelTree_ == nullptr
            || modelTree_->selectionModel() == nullptr
            || modelTree_->selectionModel()->selectedRows(0).isEmpty())) {
        return largeSelectedElementIds_;
    }

    QVector<int> elementIds;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return elementIds;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    elementIds.reserve(rows.size());
    QSet<int> seen;
    seen.reserve(rows.size());
    for (const QModelIndex& index : rows) {
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind == ModelTreeModel::ItemKind::Element) {
            if (itemRef.id > 0 && !seen.contains(itemRef.id)) {
                seen.insert(itemRef.id);
                elementIds.push_back(itemRef.id);
            }
            continue;
        }
        if (itemRef.kind == ModelTreeModel::ItemKind::ElementGroup) {
            const gt::model::ItemGroup* group = guiModel_.findElementGroup(itemRef.id);
            if (group == nullptr) {
                return {};
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !seen.contains(memberId)) {
                    seen.insert(memberId);
                    elementIds.push_back(memberId);
                }
            }
            continue;
        }
        if (rows.size() <= 1) {
            return {};
        }
        if (itemRef.kind != ModelTreeModel::ItemKind::Element) {
            return {};
        }
    }
    return elementIds;
}

QVector<int> MainWindow::selectedBeamElementIds() const {
    if (!largeSelectedBeamElementIds_.isEmpty()
        && (modelTree_ == nullptr
            || modelTree_->selectionModel() == nullptr
            || modelTree_->selectionModel()->selectedRows(0).isEmpty())) {
        return largeSelectedBeamElementIds_;
    }

    QVector<int> beamElementIds;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return beamElementIds;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    beamElementIds.reserve(rows.size());
    QSet<int> seen;
    seen.reserve(rows.size());
    for (const QModelIndex& index : rows) {
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind == ModelTreeModel::ItemKind::BeamElement) {
            if (itemRef.id > 0 && !seen.contains(itemRef.id)) {
                seen.insert(itemRef.id);
                beamElementIds.push_back(itemRef.id);
            }
            continue;
        }
        if (itemRef.kind == ModelTreeModel::ItemKind::ElementGroup) {
            const gt::model::ItemGroup* group = guiModel_.findBeamElementGroup(itemRef.id);
            if (group == nullptr) {
                return {};
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !seen.contains(memberId)) {
                    seen.insert(memberId);
                    beamElementIds.push_back(memberId);
                }
            }
            continue;
        }
        if (rows.size() <= 1) {
            return {};
        }
        return {};
    }
    return beamElementIds;
}

QVector<int> MainWindow::aiSelectedLineElementIds() const {
    QVector<int> elementIds = selectedElementIds();
    if (!elementIds.isEmpty()) {
        return elementIds;
    }
    QSet<int> seen;
    for (const ModelTreeModel::ItemRef& itemRef : currentSelectedItemRefs()) {
        if (itemRef.kind == ModelTreeModel::ItemKind::Element) {
            if (!seen.contains(itemRef.id)) {
                seen.insert(itemRef.id);
                elementIds.push_back(itemRef.id);
            }
        } else if (itemRef.kind == ModelTreeModel::ItemKind::ElementGroup) {
            const gt::model::ItemGroup* group = guiModel_.findElementGroup(itemRef.id);
            if (group == nullptr) {
                continue;
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !seen.contains(memberId)) {
                    seen.insert(memberId);
                    elementIds.push_back(memberId);
                }
            }
        }
    }
    return elementIds;
}

QVector<int> MainWindow::aiSelectedBeamElementIds() const {
    QVector<int> beamElementIds = selectedBeamElementIds();
    if (!beamElementIds.isEmpty()) {
        return beamElementIds;
    }
    QSet<int> seen;
    for (const ModelTreeModel::ItemRef& itemRef : currentSelectedItemRefs()) {
        if (itemRef.kind == ModelTreeModel::ItemKind::BeamElement) {
            if (!seen.contains(itemRef.id)) {
                seen.insert(itemRef.id);
                beamElementIds.push_back(itemRef.id);
            }
        } else if (itemRef.kind == ModelTreeModel::ItemKind::ElementGroup) {
            const gt::model::ItemGroup* group = guiModel_.findBeamElementGroup(itemRef.id);
            if (group == nullptr) {
                continue;
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !seen.contains(memberId)) {
                    seen.insert(memberId);
                    beamElementIds.push_back(memberId);
                }
            }
        }
    }
    return beamElementIds;
}

QVector<int> MainWindow::selectedElementGroupIds() const {
    QVector<int> groupIds;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return groupIds;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    for (const QModelIndex& index : rows) {
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind == ModelTreeModel::ItemKind::ElementGroup
            && itemRef.id > 0
            && !groupIds.contains(itemRef.id)) {
            groupIds.push_back(itemRef.id);
        }
    }
    return groupIds;
}

QVector<int> MainWindow::selectedLoadIds() const {
    QVector<int> loadIds;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return loadIds;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    for (const QModelIndex& index : rows) {
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind != ModelTreeModel::ItemKind::Load) {
            return {};
        }
        if (itemRef.id > 0 && !loadIds.contains(itemRef.id)) {
            loadIds.push_back(itemRef.id);
        }
    }
    return loadIds;
}

QVector<int> MainWindow::selectedConstraintIds() const {
    QVector<int> constraintIds;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return constraintIds;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    if (rows.isEmpty() && !largeSelectedConstraintIds_.isEmpty()) {
        return largeSelectedConstraintIds_;
    }
    for (const QModelIndex& index : rows) {
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind != ModelTreeModel::ItemKind::Constraint) {
            return {};
        }
        if (itemRef.id > 0 && !constraintIds.contains(itemRef.id)) {
            constraintIds.push_back(itemRef.id);
        }
    }
    return constraintIds;
}

QVector<ModelTreeModel::ItemRef> MainWindow::currentSelectedItemRefs() const {
    QVector<ModelTreeModel::ItemRef> itemRefs;
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return itemRefs;
    }

    const QModelIndexList rows = modelTree_->selectionModel()->selectedRows(0);
    itemRefs.reserve(rows.size());
    QSet<qulonglong> seen;
    seen.reserve(rows.size());
    for (const QModelIndex& index : rows) {
        const ModelTreeModel::ItemRef itemRef = modelTreeModel_->itemRefForIndex(index);
        if (itemRef.kind == ModelTreeModel::ItemKind::None || itemRef.id <= 0) {
            continue;
        }
        const qulonglong key =
            (static_cast<qulonglong>(static_cast<unsigned int>(itemRef.kind)) << 32)
            | static_cast<unsigned int>(itemRef.id);
        if (!seen.contains(key)) {
            seen.insert(key);
            itemRefs.push_back(itemRef);
        }
    }
    return itemRefs;
}

void MainWindow::selectModelTreeItems(const QVector<ModelTreeModel::ItemRef>& itemRefs,
                                      bool clearExisting,
                                      bool scrollToFirst) {
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr || modelTree_->selectionModel() == nullptr) {
        return;
    }
    if (itemRefs.isEmpty()) {
        if (clearExisting) {
            clearLargeViewportElementSelection();
            modelTree_->selectionModel()->clearSelection();
            clearViewportSelection();
        }
        return;
    }

    clearLargeViewportElementSelection();
    syncingSelection_ = true;
    QItemSelectionModel* selectionModel = modelTree_->selectionModel();
    const bool largeSelection = itemRefs.size() > 300;
    const bool previousUpdatesEnabled = modelTree_->updatesEnabled();
    QSignalBlocker selectionBlocker(selectionModel);
    QSignalBlocker treeBlocker(modelTree_);
    modelTree_->setUpdatesEnabled(false);

    QModelIndex firstIndex;
    QItemSelection batchSelection;
    QVector<int> selectedSubnodeIds;
    selectedSubnodeIds.reserve(itemRefs.size());
    QSet<int> selectedSubnodeIdSet;
    selectedSubnodeIdSet.reserve(itemRefs.size());
    for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
        const QModelIndex index = modelTreeModel_->indexForItemRef(itemRef.kind, itemRef.id);
        if (!index.isValid()) {
            continue;
        }
        if (!largeSelection) {
            expandModelTreeAncestors(modelTree_, index);
        }
        if (!firstIndex.isValid()) {
            firstIndex = index;
        }
        batchSelection.select(index, index);
        for (int subnodeId : modelTreeModel_->subnodeIdsForIndex(index)) {
            if (subnodeId > 0 && !selectedSubnodeIdSet.contains(subnodeId)) {
                selectedSubnodeIdSet.insert(subnodeId);
                selectedSubnodeIds.push_back(subnodeId);
            }
        }
    }

    if (clearExisting) {
        selectionModel->clearSelection();
    }
    if (!batchSelection.isEmpty()) {
        selectionModel->select(batchSelection, QItemSelectionModel::Select | QItemSelectionModel::Rows);
    }
    if (firstIndex.isValid()) {
        selectionModel->setCurrentIndex(firstIndex, QItemSelectionModel::NoUpdate);
        if (scrollToFirst && !largeSelection) {
            modelTree_->scrollTo(firstIndex, QAbstractItemView::PositionAtCenter);
        }
    }
    modelTree_->setUpdatesEnabled(previousUpdatesEnabled);
    syncingSelection_ = false;

    selectedSubnodeIds_ = selectedSubnodeIds;
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    if (superElementDialog_ != nullptr && editingSuperElementId_ == 0) {
        updateSuperElementDialogSelection(selectedSubnodeIds_);
    }
    refreshViewportSelectionVisuals();
    updateSelectionStatusText();
    updateUtilityRailUi();
}

std::pair<int, int> MainWindow::preferredElementSubnodes() const {
    const QVector<int> ownerIds = ownerIdsFromSubnodeIds(guiModel_, selectedSubnodeIds_);
    if (ownerIds.size() >= 2) {
        const int firstOwnerSubnode = firstActiveSubnodeForOwner(guiModel_, ownerIds[0]);
        const int secondOwnerSubnode = firstActiveSubnodeForOwner(guiModel_, ownerIds[1]);
        if (firstOwnerSubnode > 0 && secondOwnerSubnode > 0 && firstOwnerSubnode != secondOwnerSubnode) {
            return {firstOwnerSubnode, secondOwnerSubnode};
        }
    }

    int firstId = 0;
    int secondId = 0;
    for (int subnodeId : filterInteractiveSubnodeIds(guiModel_, selectedSubnodeIds_)) {
        if (subnodeId <= 0) {
            continue;
        }
        if (firstId <= 0) {
            firstId = subnodeId;
        } else if (secondId <= 0 && subnodeId != firstId) {
            secondId = subnodeId;
            return {firstId, secondId};
        }
    }

    if (firstId > 0) {
        for (const auto& node : guiModel_.generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                if (subnode.id != firstId) {
                    return {firstId, subnode.id};
                }
            }
        }
    }

    for (const auto& node : guiModel_.generalizedNodes()) {
        const QVector<int> interactiveIds = guiModel_.interactiveSubnodeIdsForOwner(node.id);
        for (int subnodeId : interactiveIds) {
            if (firstId <= 0) {
                firstId = subnodeId;
            } else if (subnodeId != firstId) {
                return {firstId, subnodeId};
            }
        }
    }

    return guiModel_.firstTwoSubnodeIds();
}

ModelTreeModel::ItemRef MainWindow::currentModelTreeItemRef() const {
    if (modelTree_ == nullptr || modelTreeModel_ == nullptr) {
        return {};
    }
    return modelTreeModel_->itemRefForIndex(modelTree_->currentIndex());
}

QVector<int> MainWindow::selectedOwnerNodeIds() const {
    QVector<int> ownerIds;

    const QVector<ModelTreeModel::ItemRef> itemRefs = currentSelectedItemRefs();
    if (itemRefs.isEmpty() && !selectedSubnodeIds_.isEmpty()) {
        ownerIds.reserve(selectedSubnodeIds_.size());
        QSet<int> seenOwnerIds;
        seenOwnerIds.reserve(selectedSubnodeIds_.size());
        for (int subnodeId : selectedSubnodeIds_) {
            const int ownerId = guiModel_.ownerNodeIdForSubnode(subnodeId);
            if (ownerId > 0 && !seenOwnerIds.contains(ownerId)) {
                seenOwnerIds.insert(ownerId);
                ownerIds.push_back(ownerId);
            }
        }
        return ownerIds;
    }

    for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
        switch (itemRef.kind) {
        case ModelTreeModel::ItemKind::GeneralizedNode:
            if (itemRef.id > 0 && !ownerIds.contains(itemRef.id)) {
                ownerIds.push_back(itemRef.id);
            }
            break;
        case ModelTreeModel::ItemKind::NodeGroup: {
            const gt::model::ItemGroup* group = guiModel_.findNodeGroup(itemRef.id);
            if (group == nullptr) {
                break;
            }
            for (int memberId : group->memberIds) {
                if (memberId > 0 && !ownerIds.contains(memberId)) {
                    ownerIds.push_back(memberId);
                }
            }
            break;
        }
        case ModelTreeModel::ItemKind::Subnode: {
            const int ownerId = guiModel_.ownerNodeIdForSubnode(itemRef.id);
            if (ownerId > 0 && !ownerIds.contains(ownerId)) {
                ownerIds.push_back(ownerId);
            }
            break;
        }
        default:
            break;
        }
    }

    if (!ownerIds.isEmpty()) {
        return ownerIds;
    }

    for (int subnodeId : selectedSubnodeIds_) {
        const int ownerId = guiModel_.ownerNodeIdForSubnode(subnodeId);
        if (ownerId > 0 && !ownerIds.contains(ownerId)) {
            ownerIds.push_back(ownerId);
        }
    }
    return ownerIds;
}

QString MainWindow::describeOwnerSelection(const QVector<int>& ownerIds) const {
    const gt::model::GuiModel* currentModel = activeSceneModel();
    if (ownerIds.size() == 1) {
        const gt::model::GeneralizedNode* node =
            currentModel != nullptr ? currentModel->findGeneralizedNode(ownerIds.first()) : nullptr;
        if (node != nullptr) {
            return QStringLiteral("node \"%1\"").arg(node->name);
        }
        return QStringLiteral("1 node");
    }
    return QStringLiteral("%1 nodes").arg(ownerIds.size());
}

void MainWindow::updateSelectionStatusText() {
    if (statusTextLabel_ == nullptr) {
        return;
    }
    auto setStatusText = [this](const QString& text) {
        statusTextLabel_->setText(gt::ui::zhText(text));
        refreshContextInspector();
    };
    if (!statusOverrideText_.isEmpty()) {
        setStatusText(statusOverrideText_);
        return;
    }
    const QVector<ModelTreeModel::ItemRef> itemRefs = currentSelectedItemRefs();
    if (!largeSelectedElementIds_.isEmpty() && itemRefs.isEmpty()) {
        setStatusText(QStringLiteral("Selected line element(s): %1").arg(largeSelectedElementIds_.size()));
        return;
    }
    if (!largeSelectedBeamElementIds_.isEmpty() && itemRefs.isEmpty()) {
        setStatusText(QStringLiteral("Selected beam element(s): %1").arg(largeSelectedBeamElementIds_.size()));
        return;
    }
    if (!largeSelectedConstraintIds_.isEmpty() && itemRefs.isEmpty()) {
        setStatusText(QStringLiteral("Selected constraint(s): %1").arg(largeSelectedConstraintIds_.size()));
        return;
    }
    if (!selectedSubnodeIds_.isEmpty() && itemRefs.isEmpty()) {
        setStatusText(QStringLiteral("Selected subnodes: %1").arg(selectedSubnodeIds_.size()));
        return;
    }
    if (!itemRefs.isEmpty()) {
        const ModelTreeModel::ItemKind firstKind = itemRefs.first().kind;
        const bool sameKind = std::all_of(itemRefs.begin(), itemRefs.end(), [firstKind](const ModelTreeModel::ItemRef& itemRef) {
            return itemRef.kind == firstKind;
        });
        if (sameKind) {
            switch (firstKind) {
            case ModelTreeModel::ItemKind::Element: {
                if (itemRefs.size() > 500) {
                    setStatusText(QStringLiteral("Selected element(s): %1").arg(itemRefs.size()));
                    return;
                }
                QVector<int> elementIds;
                elementIds.reserve(itemRefs.size());
                QSet<int> seen;
                seen.reserve(itemRefs.size());
                for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
                    if (itemRef.id > 0 && !seen.contains(itemRef.id)) {
                        seen.insert(itemRef.id);
                        elementIds.push_back(itemRef.id);
                    }
                }
                const QString elementText =
                    elementFamilySelectionText(activeSceneModel(),
                                               elementIds,
                                               QStringLiteral("element(s)"),
                                               QStringLiteral("membrane(s)"));
                setStatusText(elementText.isEmpty()
                                  ? QStringLiteral("Selected element(s): %1").arg(itemRefs.size())
                                  : QStringLiteral("Selected %1").arg(elementText));
                return;
            }
            case ModelTreeModel::ItemKind::ElementGroup: {
                const QVector<int> elementIds = selectedElementIds();
                const QString familyText =
                    elementFamilySelectionText(activeSceneModel(),
                                               elementIds,
                                               QStringLiteral("element(s)"),
                                               QStringLiteral("membrane(s)"));
                setStatusText(itemRefs.size() == 1
                                  ? QStringLiteral("Selected element group: %1").arg(
                                        familyText.isEmpty()
                                            ? QStringLiteral("%1 element(s)").arg(elementIds.size())
                                            : familyText)
                                  : QStringLiteral("Selected element groups: %1 | %2")
                                        .arg(itemRefs.size())
                                        .arg(familyText.isEmpty()
                                                 ? QStringLiteral("elements: %1").arg(elementIds.size())
                                                 : familyText));
                return;
            }
            case ModelTreeModel::ItemKind::Load:
            case ModelTreeModel::ItemKind::LineLoad:
            case ModelTreeModel::ItemKind::SurfaceLoad:
            case ModelTreeModel::ItemKind::TemperatureLoad:
            case ModelTreeModel::ItemKind::InflationLoad:
                setStatusText(itemRefs.size() == 1
                                  ? QStringLiteral("Selected load")
                                  : QStringLiteral("Selected loads: %1").arg(itemRefs.size()));
                return;
            case ModelTreeModel::ItemKind::Constraint:
                setStatusText(itemRefs.size() == 1
                                  ? QStringLiteral("Selected constraint")
                                  : QStringLiteral("Selected constraints: %1").arg(itemRefs.size()));
                return;
            case ModelTreeModel::ItemKind::SuperElement:
                setStatusText(itemRefs.size() == 1
                                  ? QStringLiteral("Selected super element")
                                  : QStringLiteral("Selected super elements: %1").arg(itemRefs.size()));
                return;
            default:
                break;
            }
        } else if (itemRefs.size() > 1) {
            int nodeCount = 0;
            int subnodeCount = 0;
            int nodeGroupCount = 0;
            int elementGroupCount = 0;
            int loadGroupCount = 0;
            int loadCount = 0;
            int constraintCount = 0;
            int superElementCount = 0;
            QVector<int> mixedElementIds;
            QSet<int> mixedElementIdSet;
            mixedElementIds.reserve(itemRefs.size());
            mixedElementIdSet.reserve(itemRefs.size());
            for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
                switch (itemRef.kind) {
                case ModelTreeModel::ItemKind::GeneralizedNode:
                    ++nodeCount;
                    break;
                case ModelTreeModel::ItemKind::Subnode:
                    ++subnodeCount;
                    break;
                case ModelTreeModel::ItemKind::NodeGroup:
                    ++nodeGroupCount;
                    break;
                case ModelTreeModel::ItemKind::Element:
                    if (itemRef.id > 0 && !mixedElementIdSet.contains(itemRef.id)) {
                        mixedElementIdSet.insert(itemRef.id);
                        mixedElementIds.push_back(itemRef.id);
                    }
                    break;
                case ModelTreeModel::ItemKind::ElementGroup:
                    ++elementGroupCount;
                    break;
                case ModelTreeModel::ItemKind::LoadGroup:
                    ++loadGroupCount;
                    break;
                case ModelTreeModel::ItemKind::Load:
                case ModelTreeModel::ItemKind::LineLoad:
                case ModelTreeModel::ItemKind::SurfaceLoad:
                case ModelTreeModel::ItemKind::TemperatureLoad:
                case ModelTreeModel::ItemKind::InflationLoad:
                    ++loadCount;
                    break;
                case ModelTreeModel::ItemKind::Constraint:
                    ++constraintCount;
                    break;
                case ModelTreeModel::ItemKind::SuperElement:
                    ++superElementCount;
                    break;
                default:
                    break;
                }
            }
            QStringList parts;
            if (nodeCount > 0) parts << QStringLiteral("%1 node(s)").arg(nodeCount);
            if (subnodeCount > 0) parts << QStringLiteral("%1 subnode(s)").arg(subnodeCount);
            if (nodeGroupCount > 0) parts << QStringLiteral("%1 node group(s)").arg(nodeGroupCount);
            const QString familyText =
                elementFamilySelectionText(activeSceneModel(),
                                           mixedElementIds,
                                           QStringLiteral("element(s)"),
                                           QStringLiteral("membrane(s)"));
            if (!familyText.isEmpty()) parts << familyText;
            if (elementGroupCount > 0) parts << QStringLiteral("%1 element group(s)").arg(elementGroupCount);
            if (loadGroupCount > 0) parts << QStringLiteral("%1 load group(s)").arg(loadGroupCount);
            if (loadCount > 0) parts << QStringLiteral("%1 load(s)").arg(loadCount);
            if (constraintCount > 0) parts << QStringLiteral("%1 constraint(s)").arg(constraintCount);
            if (superElementCount > 0) parts << QStringLiteral("%1 super element(s)").arg(superElementCount);
            setStatusText(parts.isEmpty()
                              ? QStringLiteral("Selected components: %1").arg(itemRefs.size())
                              : QStringLiteral("Selected %1").arg(parts.join(QStringLiteral(" | "))));
            return;
        }
    }

    if (selectedSubnodeIds_.isEmpty()) {
        setStatusText(QString());
        return;
    }

    const gt::model::GuiModel* currentModel = activeSceneModel();
    const QVector<int> ownerIds =
        currentModel != nullptr ? ownerIdsFromSubnodeIds(*currentModel, selectedSubnodeIds_) : QVector<int>();
    if (ownerIds.size() == 1) {
        const gt::model::GeneralizedNode* node =
            currentModel != nullptr ? currentModel->findGeneralizedNode(ownerIds.first()) : nullptr;
        if (node != nullptr) {
            setStatusText(QStringLiteral("Selected node: %1").arg(node->name));
            return;
        }
    }
    if (!ownerIds.isEmpty()) {
        setStatusText(QStringLiteral("Selected nodes: %1").arg(ownerIds.size()));
        return;
    }

    setStatusText(QStringLiteral("Selected subnodes: %1").arg(selectedSubnodeIds_.size()));
}

const gt::model::GuiModel* MainWindow::activeSceneModel() const {
    if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        if (task != nullptr && task->hasResult && task->typeKey != QStringLiteral("globalstability")) {
            return &task->resultModel;
        }
        const gt::model::GuiModel* baseline = analysisBaselineModel();
        return baseline != nullptr ? baseline : &guiModel_;
    }
    if (currentWorkspaceTab_ == DesignTab) {
        if (currentDesignTreeMode_ == DesignedModelMode && hasAvailableDesignedModel()) {
            return designedModel();
        }
        if (hasAvailableDesignedModel()) {
            return designedModel();
        }
    }
    return &guiModel_;
}

const gt::model::GuiModel* MainWindow::activeTreeModel() const {
    if (currentWorkspaceTab_ == DesignTab && currentDesignTreeMode_ == DesignedModelMode && hasAvailableDesignedModel()) {
        return designedModel();
    }
    if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        if (task != nullptr && task->hasResult && task->typeKey != QStringLiteral("globalstability")) {
            return &task->resultModel;
        }
        const gt::model::GuiModel* baseline = analysisBaselineModel();
        return baseline != nullptr ? baseline : &guiModel_;
    }
    return &guiModel_;
}

bool MainWindow::hasAvailableDesignedModel() const {
    return designedModel() != nullptr;
}

const gt::model::GuiModel* MainWindow::designedModel() {
    if (isDesignedModelModellingBaseline()
        && designedModelSourceVersion_ != modellingModelVersion_) {
        resetDesignedModelToModellingBaseline();
    }
    return hasDesignedModel_ && !designedModel_.generalizedNodes().empty() ? &designedModel_ : nullptr;
}

const gt::model::GuiModel* MainWindow::designedModel() const {
    if (isDesignedModelModellingBaseline()
        && designedModelSourceVersion_ != modellingModelVersion_) {
        const_cast<MainWindow*>(this)->resetDesignedModelToModellingBaseline();
    }
    return hasDesignedModel_ && !designedModel_.generalizedNodes().empty() ? &designedModel_ : nullptr;
}

bool MainWindow::isDesignedModelModellingBaseline() const {
    return hasDesignedModel_
           && designedModelStageKey_.trimmed().toLower() == QStringLiteral("modelling_baseline");
}

void MainWindow::resetDesignedModelToModellingBaseline() {
    QJsonObject preservedCuttingSettings = guiModel_.membraneCuttingSettings();
    if (preservedCuttingSettings.isEmpty()) {
        preservedCuttingSettings = designedModel_.membraneCuttingSettings();
    }
    QJsonObject preservedGradientState = guiModel_.gradientAnalysisState();
    if (preservedGradientState.isEmpty()) {
        preservedGradientState = designedModel_.gradientAnalysisState();
    }
    designedModel_ = guiModel_;
    if (!preservedCuttingSettings.isEmpty()) {
        guiModel_.setMembraneCuttingSettings(preservedCuttingSettings);
        designedModel_.setMembraneCuttingSettings(preservedCuttingSettings);
    }
    if (!preservedGradientState.isEmpty()) {
        guiModel_.setGradientAnalysisState(preservedGradientState);
        designedModel_.setGradientAnalysisState(preservedGradientState);
    }
    designedModel_.setGroundContactOptions(guiModel_.groundContactOptions(), false);
    hasDesignedModel_ = true;
    designedModelWorkflowKey_.clear();
    designedModelStageKey_ = QStringLiteral("modelling_baseline");
    designedModelSourceVersion_ = modellingModelVersion_;
}

void MainWindow::ensureDesignedModelBaseline() {
    if (!hasDesignedModel_ || designedModel_.generalizedNodes().empty()) {
        resetDesignedModelToModellingBaseline();
        return;
    }
    designedModel_.setGroundContactOptions(guiModel_.groundContactOptions(), false);
}

QString MainWindow::currentDesignWorkflowKey() const {
    if (currentDesignMode_ == TopologyMode) {
        return QStringLiteral("topology");
    }
    return currentDesignMode_ == ShapeMode ? QStringLiteral("shape") : QStringLiteral("parameter");
}

bool MainWindow::hasDesignedModelForWorkflow(const QString& workflowKey) const {
    return hasDesignedModel_ && designedModelWorkflowKey_ == workflowKey.trimmed().toLower();
}

bool MainWindow::hasAnalysisReadyDesignedModel() const {
    if (isDesignedModelModellingBaseline()) {
        return true;
    }
    if (designedModelWorkflowKey_ == QStringLiteral("topology")) {
        return gt::design::hasCompletedEquilibrium(topologyDesignState_);
    }
    if (designedModelWorkflowKey_ == QStringLiteral("shape")) {
        return gt::design::hasCompletedEquilibrium(shapeDesignState_);
    }
    if (designedModelWorkflowKey_ == QStringLiteral("parameter")) {
        return gt::design::hasCompletedEquilibrium(parameterDesignState_);
    }
    return false;
}

const gt::model::GuiModel* MainWindow::analysisBaselineModel() const {
    if (const gt::model::GuiModel* model = designedModel()) {
        return model;
    }
    return guiModel_.generalizedNodes().empty() ? nullptr : &guiModel_;
}

const gt::model::GuiModel* MainWindow::analysisBaselineModel() {
    if (const gt::model::GuiModel* model = designedModel()) {
        return model;
    }
    return guiModel_.generalizedNodes().empty() ? nullptr : &guiModel_;
}

const gt::design::ParameterDesignState* MainWindow::designedModelOwnerState() const {
    if (!hasDesignedModel_) {
        return nullptr;
    }
    if (designedModelWorkflowKey_ == QStringLiteral("topology")) {
        return &topologyDesignState_;
    }
    if (designedModelWorkflowKey_ == QStringLiteral("shape")) {
        return &shapeDesignState_;
    }
    if (designedModelWorkflowKey_ == QStringLiteral("parameter")) {
        return &parameterDesignState_;
    }
    return nullptr;
}

gt::design::ParameterDesignState* MainWindow::designStateForWorkflow(const QString& workflowKey) {
    const QString normalized = workflowKey.trimmed().toLower();
    if (normalized == QStringLiteral("topology")) {
        return &topologyDesignState_;
    }
    if (normalized == QStringLiteral("shape")) {
        return &shapeDesignState_;
    }
    if (normalized == QStringLiteral("parameter")) {
        return &parameterDesignState_;
    }
    return nullptr;
}

const gt::design::ParameterDesignState* MainWindow::designStateForWorkflow(const QString& workflowKey) const {
    const QString normalized = workflowKey.trimmed().toLower();
    if (normalized == QStringLiteral("topology")) {
        return &topologyDesignState_;
    }
    if (normalized == QStringLiteral("shape")) {
        return &shapeDesignState_;
    }
    if (normalized == QStringLiteral("parameter")) {
        return &parameterDesignState_;
    }
    return nullptr;
}

bool MainWindow::ensureAnalysisPrerequisite(const QString& title) {
    if (analysisBaselineModel() != nullptr) {
        ensureDesignedModelAnalysisInputsSynchronized();
        return true;
    }
    ensureDesignedModelAnalysisInputsSynchronized();
    if (analysisBaselineModel() != nullptr) {
        return true;
    }
    QMessageBox::information(this,
                             title,
                             QStringLiteral("Current model is empty; analysis cannot run."));
    return false;
}

void MainWindow::setDesignedModel(const gt::model::GuiModel& model,
                                  const QString& workflowKey,
                                  const QString& stageKey) {
    designedModel_ = model;
    designedModel_.setGroundContactOptions(guiModel_.groundContactOptions(), false);
    hasDesignedModel_ = true;
    designedModelWorkflowKey_ = workflowKey.trimmed().toLower();
    designedModelStageKey_ = stageKey.trimmed().toLower();
    designedModelSourceVersion_ = modellingModelVersion_;
    syncWorkflowDesignModelState(designedModelWorkflowKey_, &designedModel_, true);
}

void MainWindow::setDesignedModel(gt::model::GuiModel&& model,
                                  const QString& workflowKey,
                                  const QString& stageKey) {
    designedModel_ = std::move(model);
    designedModel_.setGroundContactOptions(guiModel_.groundContactOptions(), false);
    hasDesignedModel_ = true;
    designedModelWorkflowKey_ = workflowKey.trimmed().toLower();
    designedModelStageKey_ = stageKey.trimmed().toLower();
    designedModelSourceVersion_ = modellingModelVersion_;
    syncWorkflowDesignModelState(designedModelWorkflowKey_, &designedModel_, true);
}

void MainWindow::clearDesignedModel() {
    const QString ownerWorkflowKey = designedModelWorkflowKey_;
    resetDesignedModelToModellingBaseline();
    syncWorkflowDesignModelState(ownerWorkflowKey, nullptr, false);
}

void MainWindow::clearDesignedModelOwnedBy(const QString& workflowKey) {
    if (hasDesignedModelForWorkflow(workflowKey)) {
        clearDesignedModel();
        return;
    }
    syncWorkflowDesignModelState(workflowKey, nullptr, false);
}

void MainWindow::syncWorkflowDesignModelState(const QString& workflowKey,
                                              const gt::model::GuiModel* model,
                                              bool hasModel) {
    gt::design::ParameterDesignState* state = designStateForWorkflow(workflowKey);
    if (state == nullptr) {
        return;
    }
    if (hasModel && model != nullptr) {
        state->designModel = *model;
        state->hasDesignModel = true;
        return;
    }
    state->designModel.clear();
    state->hasDesignModel = false;
}

void MainWindow::clearDesignTaskRuntimeData(gt::design::ParameterDesignTask& task) {
    task.runtimeStatus = QStringLiteral("pending");
    task.runtimeMessage.clear();
    task.hasInitialLagrangeResult = false;
    task.initialLagrangeState = gt::math::Vector::Zero(0);
    task.initialLagrangeMultipliers = gt::math::Vector::Zero(0);
    task.initialLagrangeConstraintRank = 0;
    task.initialLagrangeConstraintCount = 0;
    task.initialLagrangeRelativeResidual = 0.0;
    task.initialLagrangeNorm = 0.0;
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasForceFindingResult = false;
    task.forceFindingResult = gt::analysis::ForceFindingResult();
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    task.hasTopologyFindingResult = false;
    task.topologyFindingResult = gt::analysis::TopologyFindingResult();
}

bool MainWindow::designTaskHasRuntimeData(const gt::design::ParameterDesignTask& task) {
    return gt::design::normalizedTaskStatus(task.runtimeStatus) != QStringLiteral("pending")
           || !task.runtimeMessage.trimmed().isEmpty()
           || task.hasInitialLagrangeResult
           || task.hasFormFindingResult
           || task.hasForceFindingResult
           || task.hasSelfStressOptimizationResult
           || task.hasStabilityResult
           || task.hasTopologyFindingResult;
}

bool MainWindow::prepareDesignTaskExecution(gt::design::ParameterDesignTask& task,
                                            const QString& workflowKey,
                                            bool resetDesignedModelToModelling,
                                            bool clearAnalysisResults,
                                            const QString& confirmationTitle,
                                            const QString& confirmationMessage) {
    if (refuseSolveWhileConstructionRunning()) {
        return false;
    }
    const gt::design::ParameterDesignState* state = designStateForWorkflow(workflowKey);
    if (state == nullptr) {
        return true;
    }

    const int taskIdx = gt::design::findTaskIndex(*state, task.id);
    if (taskIdx < 0) {
        return true;
    }

    // "下游"按规范步骤顺序判定，不能按向量下标：任务被删除后 ensure 补建的步骤
    // 落在向量末尾（如平衡排到稳定之后），按下标会把"运行稳定性"当成上游、
    // 误清掉刚算完的平衡结果，导致稳定性入口报"请先完成平衡求解"。
    const int clickedRank = gt::design::workflowStepRank(workflowKey, task.stepKey);
    const auto isDownstreamOrSelf = [&](const gt::design::ParameterDesignTask& other) {
        return gt::design::workflowStepRank(workflowKey, other.stepKey) >= clickedRank;
    };

    bool hasExistingWorkflowData = false;
    for (const gt::design::ParameterDesignTask& other : state->tasks) {
        if (isDownstreamOrSelf(other) && designTaskHasRuntimeData(other)) {
            hasExistingWorkflowData = true;
            break;
        }
    }
    hasExistingWorkflowData =
        hasExistingWorkflowData
        || (hasDesignedModelForWorkflow(workflowKey) && !isDesignedModelModellingBaseline());
    if (!hasExistingWorkflowData && !clearAnalysisResults) {
        return true;
    }

    if (hasExistingWorkflowData || clearAnalysisResults) {
        const QString title = localizedResultClearTitle(confirmationTitle, QCoreApplication::translate("CGCS", "运行设计"));
        QString message;
        if (hasExistingWorkflowData && resetDesignedModelToModelling) {
            message = confirmationMessage.isEmpty()
                          ? QStringLiteral("运行该任务会清除当前设计模型及其下游结果，并从建模模型重新开始。是否继续？")
                          : confirmationMessage;
        } else if (hasExistingWorkflowData) {
            message = QStringLiteral("运行该任务会修改设计模型，并清除已有分析结果。是否继续？");
        } else {
            message = QStringLiteral("运行该任务会修改设计模型，并清除已有分析结果。是否继续？");
        }
        if (clearAnalysisResults && !message.contains(QStringLiteral("分析结果"))) {
            message += QStringLiteral("\n\n同时会清除已有分析结果。");
        }
        const QMessageBox::StandardButton choice =
            QMessageBox::question(this,
                                  title,
                                  message,
                                  QMessageBox::Yes | QMessageBox::No,
                                  QMessageBox::No);
        if (choice != QMessageBox::Yes) {
            return false;
        }
    }

    gt::design::ParameterDesignState* mutableState = designStateForWorkflow(workflowKey);
    if (mutableState == nullptr) {
        return true;
    }
    for (gt::design::ParameterDesignTask& other : mutableState->tasks) {
        if (isDownstreamOrSelf(other)) {
            clearDesignTaskRuntimeData(other);
        }
    }

    if (resetDesignedModelToModelling) {
        mutableState->designModel = guiModel_;
        mutableState->hasDesignModel = false;
        clearDesignedModelOwnedBy(workflowKey);
        resetDesignedModelToModellingBaseline();
    }
    if (clearAnalysisResults) {
        clearAnalysisResultsAfterDesignMutation();
    }

    refreshTaskTreeView();
    refreshSceneModelBindings();
    updateDesignTreeUi();
    return true;
}

const gt::design::ParameterDesignState& MainWindow::currentDesignState() const {
    if (currentDesignMode_ == TopologyMode) {
        return topologyDesignState_;
    }
    return currentDesignMode_ == ShapeMode ? shapeDesignState_ : parameterDesignState_;
}

gt::design::ParameterDesignState& MainWindow::currentDesignState() {
    if (currentDesignMode_ == TopologyMode) {
        return topologyDesignState_;
    }
    return currentDesignMode_ == ShapeMode ? shapeDesignState_ : parameterDesignState_;
}

void MainWindow::ensureTopologyWorkflow() {
    gt::design::ensureTopologyWorkflow(topologyDesignState_);
}

void MainWindow::ensureParameterWorkflow() {
    gt::design::ensureParameterWorkflow(parameterDesignState_);
}

void MainWindow::ensureShapeWorkflow() {
    gt::design::ensureShapeWorkflow(shapeDesignState_);
}

void MainWindow::resetTopologyDesignState(bool clearDesignModel) {
    ensureTopologyWorkflow();
    gt::design::resetRuntime(topologyDesignState_, clearDesignModel);
    if (clearDesignModel) {
        clearDesignedModelOwnedBy(QStringLiteral("topology"));
    }
    refreshTaskTreeView();
    updateDesignTreeUi();
}

void MainWindow::resetParameterDesignState(bool clearDesignModel) {
    ensureParameterWorkflow();
    gt::design::resetRuntime(parameterDesignState_, clearDesignModel);
    if (clearDesignModel) {
        clearDesignedModelOwnedBy(QStringLiteral("parameter"));
    }
    refreshTaskTreeView();
    updateDesignTreeUi();
}

void MainWindow::resetShapeDesignState(bool clearDesignModel) {
    ensureShapeWorkflow();
    gt::design::resetRuntime(shapeDesignState_, clearDesignModel);
    if (clearDesignModel) {
        clearDesignedModelOwnedBy(QStringLiteral("shape"));
    }
    refreshTaskTreeView();
    updateDesignTreeUi();
}

void MainWindow::resetAnalysisTaskState(bool clearTasks) {
    clearAnalysisPreviewCache();
    if (clearTasks) {
        analysisTaskState_.tasks.clear();
    } else {
        gt::analysis::resetRuntime(analysisTaskState_);
    }
    refreshTaskTreeView();
}

gt::design::ParameterDesignTask* MainWindow::findParameterDesignTask(int taskId) {
    gt::design::ParameterDesignState& designState = currentDesignState();
    const int idx = gt::design::findTaskIndex(designState, taskId);
    return idx >= 0 ? &designState.tasks[idx] : nullptr;
}

const gt::design::ParameterDesignTask* MainWindow::findParameterDesignTask(int taskId) const {
    const gt::design::ParameterDesignState& designState = currentDesignState();
    const int idx = gt::design::findTaskIndex(designState, taskId);
    return idx >= 0 ? &designState.tasks[idx] : nullptr;
}

gt::design::ParameterDesignTask* MainWindow::selectedParameterDesignTask() {
    if (taskTree_ == nullptr
        || (currentDesignMode_ != ParameterMode
            && currentDesignMode_ != ShapeMode
            && currentDesignMode_ != TopologyMode)) {
        return nullptr;
    }
    QTreeWidgetItem* item = taskTree_->currentItem();
    while (item != nullptr) {
        const QString itemKind = item->data(0, kTaskItemKindRole).toString();
        if (itemKind == QStringLiteral("task")) {
            return findParameterDesignTask(item->data(0, kTaskIdRole).toInt());
        }
        if (itemKind == QStringLiteral("preview")
            || itemKind == QStringLiteral("result_group")) {
            item = item->parent();
            continue;
        }
        item = item->parent();
    }
    return nullptr;
}

const gt::design::ParameterDesignTask* MainWindow::selectedParameterDesignTask() const {
    if (taskTree_ == nullptr
        || (currentDesignMode_ != ParameterMode
            && currentDesignMode_ != ShapeMode
            && currentDesignMode_ != TopologyMode)) {
        return nullptr;
    }
    QTreeWidgetItem* item = taskTree_->currentItem();
    while (item != nullptr) {
        const QString itemKind = item->data(0, kTaskItemKindRole).toString();
        if (itemKind == QStringLiteral("task")) {
            return findParameterDesignTask(item->data(0, kTaskIdRole).toInt());
        }
        if (itemKind == QStringLiteral("preview")
            || itemKind == QStringLiteral("result_group")) {
            item = item->parent();
            continue;
        }
        item = item->parent();
    }
    return nullptr;
}

QVector<int> MainWindow::selectedDesignTaskIdsForRun() const {
    QVector<int> result;
    if (taskTree_ == nullptr || currentWorkspaceTab_ != DesignTab) {
        return result;
    }

    QSet<int> selectedIds;
    const QList<QTreeWidgetItem*> selectedItems = taskTree_->selectedItems();
    for (QTreeWidgetItem* selectedItem : selectedItems) {
        QTreeWidgetItem* item = selectedItem;
        while (item != nullptr) {
            const QString itemKind = item->data(0, kTaskItemKindRole).toString();
            if (itemKind == QStringLiteral("task")) {
                const int taskId = item->data(0, kTaskIdRole).toInt();
                if (taskId > 0) {
                    selectedIds.insert(taskId);
                }
                break;
            }
            if (itemKind == QStringLiteral("preview")
                || itemKind == QStringLiteral("result_group")) {
                item = item->parent();
                continue;
            }
            item = item->parent();
        }
    }

    if (selectedIds.isEmpty()) {
        return result;
    }
    // Result rows under a task (e.g. the topology stage nodes) carry the task's kind and id too;
    // each task is listed once, in tree order.
    QTreeWidgetItemIterator iterator(taskTree_);
    while (*iterator != nullptr) {
        QTreeWidgetItem* item = *iterator;
        if (item->data(0, kTaskItemKindRole).toString() == QStringLiteral("task")) {
            const int taskId = item->data(0, kTaskIdRole).toInt();
            if (selectedIds.remove(taskId)) {
                result.push_back(taskId);
            }
        }
        ++iterator;
    }
    return result;
}

bool MainWindow::startSelectedDesignTasksInBackground(const QVector<int>& taskIds) {
    if (currentWorkspaceTab_ != DesignTab || taskIds.size() <= 1) {
        return false;
    }

    const QString workflowKey = currentDesignWorkflowKey();
    gt::design::ParameterDesignState* designState = designStateForWorkflow(workflowKey);
    if (designState == nullptr) {
        return false;
    }

    const QString monitorTitle =
        workflowKey == QStringLiteral("topology") ? QStringLiteral("拓扑流程")
        : workflowKey == QStringLiteral("shape") ? QStringLiteral("形状流程")
                                                  : QStringLiteral("参数流程");
    const QString statusPrefix =
        workflowKey == QStringLiteral("topology") ? QStringLiteral("Topology")
        : workflowKey == QStringLiteral("shape") ? QStringLiteral("Shape")
                                                  : QStringLiteral("Parameter");

    int startedCount = 0;
    int skippedCount = 0;
    for (int taskId : taskIds) {
        gt::design::ParameterDesignTask* task = findParameterDesignTask(taskId);
        if (task == nullptr) {
            ++skippedCount;
            continue;
        }
        bool started = false;
        if (task->typeKey == QStringLiteral("formfinding")) {
            started = startBackgroundDesignFormFindingTask(*task,
                                                           workflowKey,
                                                           *designState,
                                                           QCoreApplication::translate("CGCS", "%1平衡求解").arg(monitorTitle),
                                                           statusPrefix);
        } else if (task->typeKey == QStringLiteral("stabilityanalysis")) {
            started = startBackgroundDesignStabilityTask(*task,
                                                         workflowKey,
                                                         *designState,
                                                         QCoreApplication::translate("CGCS", "%1稳定性分析").arg(monitorTitle),
                                                         statusPrefix);
        } else {
            ++skippedCount;
            continue;
        }
        if (started) {
            ++startedCount;
        } else {
            ++skippedCount;
        }
    }

    if (startedCount > 0) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "已将 %1 个设计后台任务加入求解队列。").arg(startedCount));
        if (skippedCount > 0) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "已将 %1 个设计后台任务加入求解队列，%2 个任务跳过。")
                                      .arg(startedCount)
                                      .arg(skippedCount));
        }
        return true;
    }
    QMessageBox::information(this,
                             QCoreApplication::translate("CGCS", "批量运行"),
                             QCoreApplication::translate("CGCS", "选中的设计任务中，只有平衡求解和稳定性分析支持批量后台运行。"));
    return false;
}

void MainWindow::setStatusOverrideText(const QString& text) {
    statusOverrideText_ = text;
    updateSelectionStatusText();
}

void MainWindow::clearStatusOverrideText() {
    statusOverrideText_.clear();
    updateSelectionStatusText();
}

void MainWindow::updateProjectFileLabel() {
    if (projectFileLabel_ == nullptr) {
        return;
    }
    if (currentProjectPath_.isEmpty()) {
        projectFileLabel_->setText(projectDirty_ ? QStringLiteral("untitled.cgcs*") : QStringLiteral("untitled.cgcs"));
        updateTopContextBar();
        return;
    }
    QString text = QFileInfo(currentProjectPath_).fileName();
    if (projectDirty_) {
        text += QStringLiteral("*");
    }
    projectFileLabel_->setText(text);
    updateTopContextBar();
}

QString MainWindow::currentAnalysisBaselineSourceText() const {
    if (!hasDesignedModel_ || designedModel_.generalizedNodes().empty()) {
        return QStringLiteral("No baseline");
    }
    if (isDesignedModelModellingBaseline()) {
        return QStringLiteral("Baseline: modelling model");
    }
    const QString workflow = designedModelWorkflowKey_.trimmed();
    const QString stage = designedModelStageKey_.trimmed();
    if (!workflow.isEmpty() || !stage.isEmpty()) {
        return QStringLiteral("Baseline: designed model %1/%2")
            .arg(workflow.isEmpty() ? QStringLiteral("-") : workflow,
                 stage.isEmpty() ? QStringLiteral("-") : stage);
    }
    return QStringLiteral("Baseline: designed model");
}

QString MainWindow::currentModelSourceText() const {
    if (currentWorkspaceTab_ == ModellingTab) {
        return QStringLiteral("View: modelling model");
    }
    if (currentWorkspaceTab_ == DesignTab) {
        if (currentDesignTreeMode_ == DesignedModelMode && hasAvailableDesignedModel()) {
            return QStringLiteral("View: designed model");
        }
        if (hasAvailableDesignedModel()) {
            return QStringLiteral("View: designed model");
        }
        return QStringLiteral("View: modelling model");
    }
    if (currentWorkspaceTab_ == AnalysisTab) {
        const gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        if (task != nullptr && task->hasResult) {
            return QStringLiteral("View: analysis result");
        }
        return currentAnalysisBaselineSourceText();
    }
    return QStringLiteral("View: modelling model");
}

void MainWindow::updateTopContextBar() {
    QString statsText;
    if (currentWorkspaceTab_ == DesignTab) {
        const gt::design::ParameterDesignState& state = currentDesignState();
        int completedCount = 0;
        int failedCount = 0;
        int skippedCount = 0;
        for (const gt::design::ParameterDesignTask& task : state.tasks) {
            const QString status = task.runtimeStatus.trimmed().toLower();
            if (status == QStringLiteral("completed")) {
                ++completedCount;
            } else if (status == QStringLiteral("failed")) {
                ++failedCount;
            } else if (status == QStringLiteral("skipped")) {
                ++skippedCount;
            }
        }
        statsText = QStringLiteral("%1 | Tasks %2 | Completed %3 | Failed %4 | Skipped %5")
                        .arg(currentModelSourceText())
                        .arg(state.tasks.size())
                        .arg(completedCount)
                        .arg(failedCount)
                        .arg(skippedCount);
    } else if (currentWorkspaceTab_ == AnalysisTab) {
        int completedCount = 0;
        int runningCount = 0;
        int failedCount = 0;
        for (const gt::analysis::AnalysisTask& task : analysisTaskState_.tasks) {
            const QString status = task.runtimeStatus.trimmed().toLower();
            if (status == QStringLiteral("completed")) {
                ++completedCount;
            } else if (status == QStringLiteral("running")) {
                ++runningCount;
            } else if (status == QStringLiteral("failed")) {
                ++failedCount;
            }
        }
        statsText = QStringLiteral("%1 | Tasks %2 | Completed %3 | Running %4 | Failed %5")
                        .arg(currentModelSourceText())
                        .arg(analysisTaskState_.tasks.size())
                        .arg(completedCount)
                        .arg(runningCount)
                        .arg(failedCount);
    } else {
        statsText = QStringLiteral("%1 | Joints %2 | Elements %3 | Loads %4 | Constraints %5")
                        .arg(currentModelSourceText())
                        .arg(guiModel_.generalizedNodes().size())
                        .arg(guiModel_.elements().size())
                        .arg(guiModel_.loads().size())
                        .arg(guiModel_.constraints().size());
    }

    if (projectFileLabel_ != nullptr) {
        projectFileLabel_->setToolTip(gt::ui::zhText(statsText));
    }
    refreshContextInspector();
}

void MainWindow::updateViewportOverlayLayout() {
    if (viewportHost_ == nullptr || viewport_ == nullptr) {
        return;
    }

    const QRect hostRect = viewportHost_->rect();
    viewport_->setGeometry(hostRect);

    if (viewportAnimationPanel_ != nullptr && viewportAnimationPanel_->isVisible()) {
        const int panelMargin = 12;
        const int available = std::max(1,hostRect.width()-2*panelMargin);
        viewportAnimationPanel_->setFixedWidth(std::min(available,gt::ui::dp(690)));
        const QSize panelSize = viewportAnimationPanel_->size();
        viewportAnimationPanel_->move(hostRect.left() + panelMargin,
                                      hostRect.bottom() - panelSize.height() - panelMargin + 1);
        viewportAnimationPanel_->raise();
    }

    if (viewportExportPanel_ != nullptr && viewportExportPanel_->isVisible()) {
        const int panelMargin = 12;
        const QSize exportSize = viewportExportPanel_->size();
        // 右侧功能区合并后变高，导出浮窗左移一个栏宽避免重叠。
        const int railInset = viewportViewToolRail_ != nullptr
                                  ? viewportViewToolRail_->width() + gt::ui::dp(8)
                                  : 0;
        const int x = hostRect.right() - exportSize.width() - panelMargin - railInset + 1;
        int y = hostRect.bottom() - exportSize.height() - panelMargin + 1;
        if (viewportAnimationPanel_ && viewportAnimationPanel_->isVisible()
            && x < viewportAnimationPanel_->geometry().right()+gt::ui::dp(8))
            y = viewportAnimationPanel_->y()-exportSize.height()-gt::ui::dp(6);
        viewportExportPanel_->move(x,y);
        viewportExportPanel_->raise();
    }

    if (viewportViewCube_ != nullptr) {
        const int railMargin = 12;
        const QSize cubeSize = viewportViewCube_->size();
        const int railWidth = viewportViewToolRail_ != nullptr ? viewportViewToolRail_->width() : gt::ui::dp(44);
        const int railLeft = hostRect.right() - railWidth - railMargin + 1;
        const int cubeLeft = railLeft + (railWidth - cubeSize.width()) / 2;
        viewportViewCube_->move(cubeLeft, hostRect.top() + railMargin);
        viewportViewCube_->raise();
    }

    if (viewportViewToolRail_ != nullptr) {
        const int railMargin = 12;
        const QSize railSize = viewportViewToolRail_->size();
        int railTop = hostRect.top() + railMargin;
        if (viewportViewCube_ != nullptr) {
            railTop += viewportViewCube_->height() + gt::ui::dp(2);
        }
        viewportViewToolRail_->move(hostRect.right() - railSize.width() - railMargin + 1, railTop);
        viewportViewToolRail_->raise();
    }

}
