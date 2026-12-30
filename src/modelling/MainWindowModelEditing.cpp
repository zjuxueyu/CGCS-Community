// MainWindow 建模创建与编辑操作（节点/单元/索操作/实体节点/膜/接触/梁/超单元
// 创建对话框，移动/复制/编辑/删除选择，撤销）。从 MainWindow.cpp 拆出的编译
// 单元：同一 MainWindow 类，仅定义分文件；块内独占助手在下方匿名命名空间，
// 梁对话框助手保持原有的独立匿名命名空间（在成员函数之间，随块原样搬入）。
#include "MainWindow.h"
#include "dialogs/AxialSpringDialog.h"
#include "model/AxialSpring.h"
#include "ui/AxialSpringUi.h"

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
#include "model/MembraneRefinementService.h"
#include "analysis/SolutionGuessTransfer.h"
#include "model/MembraneDirectionFieldService.h"
#include "dialogs/ModalAnalysisTaskDialog.h"
#include "dialogs/NodeCreationDialog.h"
#include "dialogs/NodeImportDialog.h"
#include "dialogs/ForceFindingTaskDialog.h"
#include "dialogs/ForceOptimizationDialog.h"
#include "dialogs/ParameterDesignTaskDialog.h"
#include "dialogs/TopologyFindingTaskDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "dialogs/DrivenResponseCurveDialog.h"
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
#include "dialogs/SubnodeEditDialog.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/ForceFindingService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "analysis/InitialLagrangeEstimator.h"
#include "analysis/MembraneMaterial.h"
#include "analysis/ModalAnalysisService.h"
#include "analysis/SelfStressOptimizationService.h"
#include "analysis/SensitivityAnalysisService.h"
#include "analysis/SectionOptimizationService.h"
#include "analysis/StabilityAnalysisService.h"
#include "analysis/TopologyFindingService.h"
#include "io/CadGeometryImportService.h"
#include "io/MidasMgtFileService.h"
#include "io/ProjectFileService.h"
#include "io/TxtModelFileService.h"
#include "export/ViewportVideoExporter.h"
#include "managers/ConstraintCreationManager.h"
#include "managers/ElementCreationManager.h"
#include "managers/LoadCreationManager.h"
#include "managers/MembraneCreationManager.h"
#include "managers/NodePlacementManager.h"
#include "managers/SubnodeEditManager.h"
#include "SceneViewportWidget.h"
#include "rendering/MeshShading.h"
#include "model/ConstraintValidationService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include "model/GroupingService.h"
#include "model/RealJointBuilder.h"
#include "dialogs/RealJointOptionsWidget.h"
#include "model/SectionLibraryService.h"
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
#include <QScopedValueRollback>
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
#include <QScopeGuard>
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
#include <QProgressDialog>
#include <QPixmap>
#include <QSpinBox>
#include <QDoubleValidator>
#include <QStyle>
#include <QElapsedTimer>
#include <QIntValidator>
#include <QShortcut>
#include <QScrollArea>
#include <QScreen>
#include <QSlider>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStackedWidget>
#include <QSettings>
#include <QTime>
#include <QThread>
#include <QTimer>
#include <QSet>
#include <QTextEdit>
#include <QTextCursor>
#include <QTextDocument>
#include <QTextStream>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QWidgetAction>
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

using namespace gt::mainwindow_post;
using namespace gt::mainwindow_tasks;

#include "modelling/MainWindowModelEditingHelpers.h"
#include "model/SectionGeometry.h"

using namespace gt::mainwindow_modelling;

namespace {

// 两端点单元（梁、接触）的光标预览，同几何模块画线：未选端点时“指定起点”，已选一个时
// 从它到光标画虚线；两个都选了只保留节点读数。须在 beginSubnodePick 之后调用。
void setEndpointPickGuide(SceneViewportWidget* viewport, const QVector<int>& endpointIds) {
    if (viewport == nullptr || viewport->pickMode() != SceneViewportWidget::PickMode::Subnode) {
        return;
    }
    if (endpointIds.isEmpty()) {
        viewport->setSubnodePickGuide(QStringLiteral("指定起点"));
    } else if (endpointIds.size() == 1) {
        viewport->setSubnodePickGuide(QStringLiteral("指定终点"), endpointIds.front());
    } else {
        viewport->setSubnodePickGuide(QString());
    }
}

bool sectionMaterialValueChanged(double currentValue, double nextValue) {
    if (!std::isfinite(currentValue) || !std::isfinite(nextValue)) {
        return currentValue != nextValue;
    }
    const double scale = std::max({1.0, std::abs(currentValue), std::abs(nextValue)});
    return std::abs(currentValue - nextValue) > scale * 1.0e-9;
}

bool sectionMetadataSame(const QString& currentKind,
                         const QString& currentName,
                         const QJsonObject& currentParameters,
                         const QString& nextKind,
                         const QString& nextName,
                         const QJsonObject& nextParameters) {
    return currentKind.trimmed().compare(nextKind.trimmed(), Qt::CaseInsensitive) == 0
           && currentName.trimmed() == nextName.trimmed()
           && currentParameters == nextParameters;
}

bool isOrthogonalCableClampCandidate(const gt::model::GuiModel& model, int subnodeId) {
    if (subnodeId <= 0 || model.findSubnode(subnodeId) == nullptr) {
        return false;
    }
    int cableCount = 0;
    for (const gt::model::Element& element : model.elements()) {
        if (!gt::model::isLineElement(element)) {
            continue;
        }
        bool touches = false;
        for (int id : element.subnodeIds) {
            if (id == subnodeId) {
                touches = true;
                break;
            }
        }
        if (!touches) {
            continue;
        }
        if (gt::model::isStrutRole(element.role) || gt::model::isAxialSpring(element)) {
            return false;
        }
        ++cableCount;
    }
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (beam.startSubnodeId == subnodeId || beam.endSubnodeId == subnodeId) {
            return false;
        }
    }
    return cableCount == 4;
}

QString matrixToPlainText(const gt::math::Matrix& matrix) {
    QStringList lines;
    lines.reserve(matrix.rows());
    for (int row = 0; row < matrix.rows(); ++row) {
        QStringList values;
        values.reserve(matrix.cols());
        for (int col = 0; col < matrix.cols(); ++col) {
            values.push_back(QString::number(matrix(row, col), 'g', 12));
        }
        lines.push_back(values.join(QLatin1Char(' ')));
    }
    return lines.join(QLatin1Char('\n'));
}

gt::math::Matrix diagonalMatrix(int size, double diagonalValue) {
    if (size <= 0) {
        return gt::math::Matrix::Zero(0, 0);
    }
    gt::math::Matrix matrix = gt::math::Matrix::Zero(size, size);
    for (int idx = 0; idx < size; ++idx) {
        matrix(idx, idx) = diagonalValue;
    }
    return matrix;
}

gt::math::Matrix remappedSuperElementStiffnessMatrix(const gt::math::Matrix& source,
                                                     const QVector<int>& oldSubnodeIds,
                                                     const QVector<int>& newSubnodeIds,
                                                     double defaultDiagonalValue) {
    const int oldDofCount = 3 * std::max(0, static_cast<int>(oldSubnodeIds.size()));
    const int newDofCount = 3 * std::max(0, static_cast<int>(newSubnodeIds.size()));
    if (newDofCount <= 0) {
        return gt::math::Matrix::Zero(0, 0);
    }

    gt::math::Matrix matrix = diagonalMatrix(newDofCount, defaultDiagonalValue);
    if (oldDofCount <= 0
        || source.rows() != oldDofCount
        || source.cols() != oldDofCount) {
        return matrix;
    }

    for (int newRowNode = 0; newRowNode < newSubnodeIds.size(); ++newRowNode) {
        const int oldRowNode = oldSubnodeIds.indexOf(newSubnodeIds[newRowNode]);
        if (oldRowNode < 0) {
            continue;
        }
        for (int newColNode = 0; newColNode < newSubnodeIds.size(); ++newColNode) {
            const int oldColNode = oldSubnodeIds.indexOf(newSubnodeIds[newColNode]);
            if (oldColNode < 0) {
                continue;
            }
            matrix.block(3 * newRowNode, 3 * newColNode, 3, 3) =
                source.block(3 * oldRowNode, 3 * oldColNode, 3, 3);
        }
    }
    return matrix;
}

bool parsePlainTextMatrix(const QString& text,
                          int expectedSize,
                          gt::math::Matrix* matrixOut,
                          QString* errorMessage) {
    if (matrixOut == nullptr) {
        return false;
    }

    QVector<QVector<double>> rows;
    const QString normalizedText = text.trimmed();
    if (normalizedText.isEmpty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("刚度矩阵为空。");
        }
        return false;
    }

    const QStringList lineList = normalizedText.split(QRegularExpression(QStringLiteral("[\\r\\n]+")),
                                                      Qt::SkipEmptyParts);
    rows.reserve(lineList.size());
    for (const QString& line : lineList) {
        const QStringList parts = line.trimmed().split(QRegularExpression(QStringLiteral("[,;\\s]+")),
                                                       Qt::SkipEmptyParts);
        if (parts.isEmpty()) {
            continue;
        }
        QVector<double> rowValues;
        rowValues.reserve(parts.size());
        for (const QString& part : parts) {
            bool ok = false;
            double value = QLocale::c().toDouble(part, &ok);
            if (!ok) {
                value = part.toDouble(&ok);
            }
            if (!ok || !std::isfinite(value)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QCoreApplication::translate("CGCS", "刚度矩阵包含无法识别的数值：%1").arg(part);
                }
                return false;
            }
            rowValues.push_back(value);
        }
        rows.push_back(rowValues);
    }

    if (rows.size() != expectedSize) {
        if (errorMessage != nullptr) {
            *errorMessage = QCoreApplication::translate("CGCS", "刚度矩阵行数应为 %1，当前为 %2。")
                                .arg(expectedSize)
                                .arg(rows.size());
        }
        return false;
    }
    for (int row = 0; row < rows.size(); ++row) {
        if (rows[row].size() != expectedSize) {
            if (errorMessage != nullptr) {
                *errorMessage = QCoreApplication::translate("CGCS", "第 %1 行列数应为 %2，当前为 %3。")
                                    .arg(row + 1)
                                    .arg(expectedSize)
                                    .arg(rows[row].size());
            }
            return false;
        }
    }

    gt::math::Matrix matrix = gt::math::Matrix::Zero(expectedSize, expectedSize);
    for (int row = 0; row < expectedSize; ++row) {
        for (int col = 0; col < expectedSize; ++col) {
            matrix(row, col) = rows[row][col];
        }
    }
    *matrixOut = std::move(matrix);
    return true;
}

bool projectedGlobalMembraneAngle(const gt::model::GuiModel& guiModel,
                                  const gt::model::Element& element,
                                  const gt::math::Vector3& globalDirection,
                                  double* angleOut) {
    if (angleOut == nullptr
        || !gt::model::isMembraneElement(element)
        || element.subnodeIds.size() != 3
        || globalDirection.squaredNorm() <= 1.0e-20) {
        return false;
    }

    const gt::model::Subnode* subnode0 = guiModel.findSubnode(element.subnodeIds[0]);
    const gt::model::Subnode* subnode1 = guiModel.findSubnode(element.subnodeIds[1]);
    const gt::model::Subnode* subnode2 = guiModel.findSubnode(element.subnodeIds[2]);
    if (subnode0 == nullptr || subnode1 == nullptr || subnode2 == nullptr) {
        return false;
    }

    const gt::math::Vector3 p0 = subnode0->preciseLocalCoord;
    const gt::math::Vector3 p1 = subnode1->preciseLocalCoord;
    const gt::math::Vector3 p2 = subnode2->preciseLocalCoord;
    gt::math::Vector3 u = p1 - p0;
    if (u.squaredNorm() <= 1.0e-20) {
        return false;
    }
    u.normalize();

    gt::math::Vector3 normal = (p1 - p0).cross(p2 - p0);
    if (normal.squaredNorm() <= 1.0e-20) {
        return false;
    }
    normal.normalize();

    gt::math::Vector3 v = normal.cross(u);
    if (v.squaredNorm() <= 1.0e-20) {
        return false;
    }
    v.normalize();

    gt::math::Vector3 projected = globalDirection - normal * globalDirection.dot(normal);
    if (projected.squaredNorm() <= 1.0e-20) {
        projected = u;
    } else {
        projected.normalize();
    }

    *angleOut = std::atan2(projected.dot(v), projected.dot(u));
    return std::isfinite(*angleOut);
}

void traceMembraneBatchEdit(const QString&) {
}

gt::model::Element sanitizedMembraneElementForEdit(const gt::model::Element& element) {
    gt::model::Element safeElement = element;
    safeElement.analysisType = safeElement.analysisType == 1 ? 1 : 0;
    if (!std::isfinite(safeElement.forceValue)) {
        safeElement.forceValue = 0.0;
    }
    if (!std::isfinite(safeElement.stiffness) || !(safeElement.stiffness > 0.0)) {
        safeElement.stiffness = 1000.0;
    }
    if (!std::isfinite(safeElement.poissonRatio)) {
        safeElement.poissonRatio = 0.3;
    }
    safeElement.poissonRatio = std::clamp(safeElement.poissonRatio, -0.49, 0.49);
    if (!std::isfinite(safeElement.rhoOverE) || safeElement.rhoOverE < 0.0) {
        safeElement.rhoOverE = 0.0;
    }
    if (!(safeElement.elasticModulus > 0.0) || !std::isfinite(safeElement.elasticModulus)) {
        safeElement.elasticModulus = 1.0e9;
    }
    if (!(safeElement.thickness > 0.0) || !std::isfinite(safeElement.thickness)) {
        safeElement.thickness = safeElement.stiffness > 0.0
                                    ? safeElement.stiffness / safeElement.elasticModulus
                                    : 1.0e-3;
    }
    if (!std::isfinite(safeElement.density) || safeElement.density < 0.0) {
        safeElement.density = safeElement.rhoOverE > 0.0
                                  ? safeElement.rhoOverE * safeElement.elasticModulus
                                  : 0.0;
    }
    safeElement.membraneMaterialModel =
        safeElement.membraneMaterialModel.trimmed().compare(QStringLiteral("orthotropic"), Qt::CaseInsensitive) == 0
            ? QStringLiteral("orthotropic")
            : QStringLiteral("isotropic");
    if (!(safeElement.membraneE1 > 0.0) || !std::isfinite(safeElement.membraneE1)) {
        safeElement.membraneE1 = safeElement.elasticModulus;
    }
    if (!(safeElement.membraneE2 > 0.0) || !std::isfinite(safeElement.membraneE2)) {
        safeElement.membraneE2 = safeElement.elasticModulus;
    }
    if (!(safeElement.membraneG12 > 0.0) || !std::isfinite(safeElement.membraneG12)) {
        safeElement.membraneG12 = safeElement.elasticModulus / (2.0 * (1.0 + safeElement.poissonRatio));
    }
    if (!std::isfinite(safeElement.membraneNu12)) {
        safeElement.membraneNu12 = safeElement.poissonRatio;
    }
    safeElement.membraneNu12 = std::clamp(safeElement.membraneNu12, -0.95, 0.95);
    if (!std::isfinite(safeElement.membraneMaterialAngle)) {
        safeElement.membraneMaterialAngle = 0.0;
    }
    return safeElement;
}

std::optional<gt::model::ContactElementBatchUpdate> requestContactElementBatchUpdate(
    const gt::model::Element& initial,
    int selectedCount,
    QWidget* parent) {
    QDialog dialog(parent);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "批量编辑接触单元"));
    dialog.setModal(true);

    auto* rootLayout = new QVBoxLayout(&dialog);
    rootLayout->setContentsMargins(gt::ui::dp(14),
                                   gt::ui::dp(12),
                                   gt::ui::dp(14),
                                   gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* infoLabel = new QLabel(
        QCoreApplication::translate("CGCS", "已选择 %1 个接触单元。仅勾选的参数会覆盖到全部所选单元。")
            .arg(std::max(0, selectedCount)),
        &dialog);
    infoLabel->setWordWrap(true);
    rootLayout->addWidget(infoLabel);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(10));
    formLayout->setVerticalSpacing(gt::ui::dp(7));
    rootLayout->addLayout(formLayout);

    const auto makeLabel = [&dialog](const QString& text, QCheckBox** checkOut) {
        auto* widget = new QWidget(&dialog);
        auto* layout = new QHBoxLayout(widget);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->setSpacing(gt::ui::dp(5));
        auto* check = new QCheckBox(widget);
        auto* label = new QLabel(text, widget);
        layout->addWidget(check);
        layout->addWidget(label);
        layout->addStretch(1);
        if (checkOut != nullptr) {
            *checkOut = check;
        }
        return widget;
    };
    const auto makeUnitEdit = [&dialog](gt::units::Quantity quantity,
                                        double value,
                                        double minimum,
                                        double maximum) {
        auto* edit = new gt::ui::UnitValueWidget(quantity, &dialog);
        edit->setRange(minimum, maximum);
        edit->setDecimals(6);
        edit->setSiValue(value, QString());
        edit->setMinimumWidth(gt::ui::dp(180));
        return edit;
    };

    QCheckBox* modeCheck = nullptr;
    QCheckBox* distanceCheck = nullptr;
    QCheckBox* stiffnessCheck = nullptr;
    QCheckBox* dampingCheck = nullptr;
    QCheckBox* activationCheck = nullptr;
    QCheckBox* smoothCheck = nullptr;

    auto* modeCombo = new QComboBox(&dialog);
    modeCombo->addItem(QCoreApplication::translate("CGCS", "排斥（靠近顶开）"), QStringLiteral("repulsion"));
    modeCombo->addItem(QCoreApplication::translate("CGCS", "吸附（靠近吸紧）"), QStringLiteral("adhesion"));
    modeCombo->setCurrentIndex(gt::model::isAdhesiveContactElement(initial) ? 1 : 0);

    auto* distanceEdit = makeUnitEdit(gt::units::Quantity::Length,
                                      std::max(0.0, initial.contactDistance),
                                      0.0,
                                      1.0e12);
    auto* stiffnessEdit = makeUnitEdit(gt::units::Quantity::LineStiffness,
                                       initial.stiffness > 0.0 ? initial.stiffness : 1.0e5,
                                       1.0e-12,
                                       1.0e18);
    auto* dampingSpin = new QDoubleSpinBox(&dialog);
    dampingSpin->setRange(0.0, 5.0);
    dampingSpin->setDecimals(4);
    dampingSpin->setSingleStep(0.05);
    dampingSpin->setValue(std::clamp(std::isfinite(initial.contactDampingRatio)
                                         ? initial.contactDampingRatio
                                         : 0.0,
                                     0.0,
                                     5.0));
    dampingSpin->setMinimumWidth(gt::ui::dp(180));
    dampingSpin->setToolTip(
        QCoreApplication::translate("CGCS", "仅排斥接触在动力分析中使用该阻尼比；吸附接触会保留数值但不施加单边法向阻尼。"));
    auto* activationEdit = makeUnitEdit(
        gt::units::Quantity::Length,
        std::isfinite(initial.contactActivationDistance)
            ? initial.contactActivationDistance
            : 0.0,
        -1.0e12,
        1.0e12);
    auto* smoothEdit = makeUnitEdit(gt::units::Quantity::Length,
                                    initial.contactSmoothWidth > 0.0
                                        ? initial.contactSmoothWidth
                                        : 1.0e-3,
                                    1.0e-12,
                                    1.0e12);

    formLayout->addRow(makeLabel(QCoreApplication::translate("CGCS", "类型"), &modeCheck), modeCombo);
    formLayout->addRow(makeLabel(QCoreApplication::translate("CGCS", "接触距离"), &distanceCheck), distanceEdit);
    formLayout->addRow(makeLabel(QCoreApplication::translate("CGCS", "刚度"), &stiffnessCheck), stiffnessEdit);
    formLayout->addRow(makeLabel(QCoreApplication::translate("CGCS", "法向阻尼比 ζ"), &dampingCheck), dampingSpin);
    formLayout->addRow(makeLabel(QCoreApplication::translate("CGCS", "激活距离"), &activationCheck), activationEdit);
    formLayout->addRow(makeLabel(QCoreApplication::translate("CGCS", "平滑宽度"), &smoothCheck), smoothEdit);

    const auto updateEnabledState = [=]() {
        modeCombo->setEnabled(modeCheck->isChecked());
        distanceEdit->setEnabled(distanceCheck->isChecked());
        stiffnessEdit->setEnabled(stiffnessCheck->isChecked());
        dampingSpin->setEnabled(dampingCheck->isChecked());
        activationEdit->setEnabled(activationCheck->isChecked());
        smoothEdit->setEnabled(smoothCheck->isChecked());
    };
    for (QCheckBox* check : {modeCheck,
                             distanceCheck,
                             stiffnessCheck,
                             dampingCheck,
                             activationCheck,
                             smoothCheck}) {
        QObject::connect(check, &QCheckBox::toggled, &dialog, updateEnabledState);
    }
    updateEnabledState();

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel,
                                         &dialog);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    rootLayout->addWidget(buttons);
    gt::ui::finalizeDialogWindow(&dialog, parent, QSize(430, 390));

    if (dialog.exec() != QDialog::Accepted) {
        return std::nullopt;
    }

    gt::model::ContactElementBatchUpdate update;
    update.overwriteMode = modeCheck->isChecked();
    update.overwriteDistance = distanceCheck->isChecked();
    update.overwriteStiffness = stiffnessCheck->isChecked();
    update.overwriteDampingRatio = dampingCheck->isChecked();
    update.overwriteActivationDistance = activationCheck->isChecked();
    update.overwriteSmoothWidth = smoothCheck->isChecked();
    update.contactMode = modeCombo->currentData().toString();
    update.contactDistance = distanceEdit->siValue();
    update.stiffness = stiffnessEdit->siValue();
    update.contactDampingRatio = dampingSpin->value();
    update.contactActivationDistance = activationEdit->siValue();
    update.contactSmoothWidth = smoothEdit->siValue();
    return update;
}

ElementCreationDialog::Result lineElementDialogValueFromElement(const gt::model::GuiModel& model,
                                                                const gt::model::Element& element) {
    constexpr double kDefaultLineElasticModulus = 2.06e11;
    ElementCreationDialog::Result value;
    value.analysisType = element.analysisType == 0 ? 0 : 1;
    value.role = element.role;
    value.forceValue = std::isfinite(element.forceValue) ? element.forceValue : 0.0;
    value.stiffness = (std::isfinite(element.stiffness) && element.stiffness > 0.0)
                          ? element.stiffness
                          : 10000.0;
    value.restLength = (std::isfinite(element.restLength) && element.restLength > 0.0)
                           ? element.restLength
                           : 0.0;
    value.initialStrain =
        gt::model::initialStrainFromRestLength(model.lineElementLengthPrecise(element),
                                               value.restLength);
    value.rhoOverE = (std::isfinite(element.rhoOverE) && element.rhoOverE > 0.0)
                         ? element.rhoOverE
                         : 0.0;
    value.elasticModulus =
        (std::isfinite(element.elasticModulus) && element.elasticModulus > 0.0)
            ? element.elasticModulus
            : kDefaultLineElasticModulus;
    value.area =
        (std::isfinite(element.area) && element.area > 0.0)
            ? element.area
            : value.stiffness / value.elasticModulus;
    value.density =
        (std::isfinite(element.density) && element.density >= 0.0)
            ? element.density
            : value.rhoOverE * value.elasticModulus;
    value.sectionLibraryKind = element.sectionLibraryKind;
    value.sectionName = element.sectionName;
    value.sectionParameters = element.sectionParameters;
    return value;
}

QString lineElementUnitMetadataKey(int elementId, const QString& fieldName) {
    return QStringLiteral("element/%1/%2").arg(elementId).arg(fieldName);
}

void applyLineElementUnitMetadata(const gt::model::GuiModel& model,
                                  int elementId,
                                  ElementCreationDialog::Result* value) {
    if (value == nullptr || elementId <= 0) {
        return;
    }
    const auto applyUnit = [&model, elementId](const QString& fieldName, QString* unitOut) {
        if (unitOut == nullptr) {
            return;
        }
        const gt::model::UnitInputRecord record =
            model.unitInputRecord(lineElementUnitMetadataKey(elementId, fieldName));
        if (!record.unit.trimmed().isEmpty()) {
            *unitOut = record.unit;
        }
    };
    applyUnit(QStringLiteral("forceValue"), &value->forceUnit);
    applyUnit(QStringLiteral("elasticModulus"), &value->elasticModulusUnit);
    applyUnit(QStringLiteral("area"), &value->areaUnit);
    applyUnit(QStringLiteral("density"), &value->densityUnit);
}

void storeLineElementUnitMetadata(gt::model::GuiModel& model,
                                  int elementId,
                                  const ElementCreationDialog::Result& value,
                                  bool storeForce,
                                  bool storeElasticModulus,
                                  bool storeArea,
                                  bool storeRestLength,
                                  bool storeDensity) {
    if (elementId <= 0) {
        return;
    }
    const auto store = [&model, elementId](const QString& fieldName,
                                           const QString& quantity,
                                           double displayValue,
                                           const QString& unit,
                                           bool enabled) {
        if (!enabled || unit.trimmed().isEmpty()) {
            return;
        }
        gt::model::UnitInputRecord record;
        record.quantity = quantity;
        record.value = displayValue;
        record.unit = unit;
        model.setUnitInputRecord(lineElementUnitMetadataKey(elementId, fieldName), record);
    };
    store(QStringLiteral("forceValue"),
          QStringLiteral("Force"),
          gt::units::fromSi(gt::units::Quantity::Force, value.forceValue, value.forceUnit),
          value.forceUnit,
          storeForce);
    store(QStringLiteral("elasticModulus"),
          QStringLiteral("ElasticModulus"),
          gt::units::fromSi(gt::units::Quantity::ElasticModulus, value.elasticModulus, value.elasticModulusUnit),
          value.elasticModulusUnit,
          storeElasticModulus);
    store(QStringLiteral("area"),
          QStringLiteral("Area"),
          gt::units::fromSi(gt::units::Quantity::Area, value.area, value.areaUnit),
          value.areaUnit,
          storeArea);
    if (storeRestLength) {
        gt::model::UnitInputRecord record;
        record.quantity = QStringLiteral("Strain");
        record.value = value.initialStrain;
        record.unit = QStringLiteral("strain");
        model.setUnitInputRecord(lineElementUnitMetadataKey(elementId, QStringLiteral("initialStrain")), record);
    }
    store(QStringLiteral("density"),
          QStringLiteral("Density"),
          gt::units::fromSi(gt::units::Quantity::Density, value.density, value.densityUnit),
          value.densityUnit,
          storeDensity);
}

std::vector<std::pair<QString, gt::model::UnitInputRecord>> lineElementUnitMetadataRecords(
    int elementId,
    const ElementCreationDialog::Result& value,
    bool storeForce,
    bool storeElasticModulus,
    bool storeArea,
    bool storeRestLength,
    bool storeDensity) {
    std::vector<std::pair<QString, gt::model::UnitInputRecord>> records;
    if (elementId <= 0) {
        return records;
    }
    records.reserve(5);
    auto append = [&records, elementId](const QString& fieldName,
                                        const QString& quantity,
                                        double displayValue,
                                        const QString& unit,
                                        bool enabled) {
        if (!enabled || unit.trimmed().isEmpty()) {
            return;
        }
        gt::model::UnitInputRecord record;
        record.quantity = quantity;
        record.value = displayValue;
        record.unit = unit;
        records.emplace_back(lineElementUnitMetadataKey(elementId, fieldName), record);
    };
    append(QStringLiteral("forceValue"),
           QStringLiteral("Force"),
           gt::units::fromSi(gt::units::Quantity::Force, value.forceValue, value.forceUnit),
           value.forceUnit,
           storeForce);
    append(QStringLiteral("elasticModulus"),
           QStringLiteral("ElasticModulus"),
           gt::units::fromSi(gt::units::Quantity::ElasticModulus, value.elasticModulus, value.elasticModulusUnit),
           value.elasticModulusUnit,
           storeElasticModulus);
    append(QStringLiteral("area"),
           QStringLiteral("Area"),
           gt::units::fromSi(gt::units::Quantity::Area, value.area, value.areaUnit),
           value.areaUnit,
           storeArea);
    if (storeRestLength) {
        gt::model::UnitInputRecord record;
        record.quantity = QStringLiteral("Strain");
        record.value = value.initialStrain;
        record.unit = QStringLiteral("strain");
        records.emplace_back(lineElementUnitMetadataKey(elementId, QStringLiteral("initialStrain")), record);
    }
    append(QStringLiteral("density"),
           QStringLiteral("Density"),
           gt::units::fromSi(gt::units::Quantity::Density, value.density, value.densityUnit),
           value.densityUnit,
           storeDensity);
    return records;
}

QVector3D generalizedNodeEditCenter(const gt::model::GuiModel& guiModel, const QVector<int>& ownerIds) {
    QVector3D center(0.0f, 0.0f, 0.0f);
    int count = 0;

    auto accumulateNodePoints = [&center, &count](const gt::model::GeneralizedNode& node, bool activeOnly) {
        int localCount = 0;
        for (const auto& subnode : node.subnodes) {
            if (activeOnly && !subnode.active) {
                continue;
            }
            center += subnode.localCoord;
            ++count;
            ++localCount;
        }
        return localCount;
    };

    for (int ownerId : ownerIds) {
        const gt::model::GeneralizedNode* node = guiModel.findGeneralizedNode(ownerId);
        if (node == nullptr) {
            continue;
        }
        if (accumulateNodePoints(*node, true) <= 0) {
            accumulateNodePoints(*node, false);
        }
    }

    if (count <= 0) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    center /= static_cast<float>(count);
    return center;
}

QVector3D axisVectorFromName(const QString& axisName) {
    if (axisName.compare(QStringLiteral("X"), Qt::CaseInsensitive) == 0) {
        return QVector3D(1.0f, 0.0f, 0.0f);
    }
    if (axisName.compare(QStringLiteral("Y"), Qt::CaseInsensitive) == 0) {
        return QVector3D(0.0f, 1.0f, 0.0f);
    }
    return QVector3D(0.0f, 0.0f, 1.0f);
}

bool isSinglePointGeneralizedNode(const gt::model::GeneralizedNode& node) {
    return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

// 移动命令的绘图区虚影（以基点为原点，随鼠标平移）：所选广义节点的子节点、刚体网格，以及
// 两端都在移动集合内的单元；一端移动一端不动的单元画成一端固定的虚线，看得到被拉伸的杆件。
SceneViewportWidget::PlacementPreview buildMoveGhost(const gt::model::GuiModel& model,
                                                     const QVector<int>& ownerIds,
                                                     const QVector3D& basePoint) {
    // 虚影每帧用 QPainter 画，线和面都限量；整体移动大模型时按步长抽稀。
    constexpr std::size_t kMaxGhostEdges = 12000;
    constexpr std::size_t kMaxGhostFaces = 4000;
    SceneViewportWidget::PlacementPreview preview;
    preview.fixedPoints.push_back(basePoint);
    QHash<int, int> movingVertexBySubnode;
    for (int ownerId : ownerIds) {
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(ownerId);
        if (node == nullptr) {
            continue;
        }
        for (const gt::model::Subnode& subnode : node->subnodes) {
            const QVector3D offset = subnode.localCoord - basePoint;
            movingVertexBySubnode.insert(subnode.id, static_cast<int>(preview.vertices.size()));
            preview.vertices.push_back(offset);
            if (subnode.active) {
                preview.markerPoints.push_back(offset);
            }
        }
        if (node->meshVertices.size() < 3 || node->meshFaces.empty()) {
            continue;
        }
        const int meshOffset = static_cast<int>(preview.vertices.size());
        for (const QVector3D& vertex : node->meshVertices) {
            preview.vertices.push_back(vertex - basePoint);
        }
        const std::vector<int> noGroups;
        const std::vector<int>& faceGroups =
            node->meshFaceGroups.size() == node->meshFaces.size() ? node->meshFaceGroups : noGroups;
        const std::vector<std::array<int, 2>> meshEdges =
            gt::rendering::buildMeshSmoothing(node->meshVertices, node->meshFaces, faceGroups).edges;
        const std::size_t edgeRoom = kMaxGhostEdges - std::min(kMaxGhostEdges, preview.edges.size());
        if (edgeRoom > 0) {
            const std::size_t stride = std::max<std::size_t>(1, (meshEdges.size() + edgeRoom - 1) / edgeRoom);
            for (std::size_t index = 0; index < meshEdges.size(); index += stride) {
                preview.edges.push_back({meshEdges[index][0] + meshOffset, meshEdges[index][1] + meshOffset});
            }
        }
        const std::size_t faceRoom = kMaxGhostFaces - std::min(kMaxGhostFaces, preview.faces.size());
        if (faceRoom > 0) {
            const std::size_t faceCount = node->meshFaces.size();
            const std::size_t stride = std::max<std::size_t>(1, (faceCount + faceRoom - 1) / faceRoom);
            for (std::size_t index = 0; index < faceCount; index += stride) {
                const std::array<int, 3>& face = node->meshFaces[index];
                preview.faces.push_back({face[0] + meshOffset, face[1] + meshOffset, face[2] + meshOffset});
            }
        }
    }

    auto addSegment = [&](int startId, int endId) {
        if (preview.edges.size() + preview.anchoredEdges.size() >= kMaxGhostEdges) {
            return;
        }
        const auto start = movingVertexBySubnode.constFind(startId);
        const auto end = movingVertexBySubnode.constFind(endId);
        const bool startMoves = start != movingVertexBySubnode.constEnd();
        const bool endMoves = end != movingVertexBySubnode.constEnd();
        if (startMoves && endMoves) {
            preview.edges.push_back({start.value(), end.value()});
        } else if (startMoves || endMoves) {
            const gt::model::Subnode* fixed = model.findSubnode(startMoves ? endId : startId);
            if (fixed != nullptr) {
                preview.anchoredEdges.emplace_back(fixed->localCoord, startMoves ? start.value() : end.value());
            }
        }
    };
    for (const gt::model::Element& element : model.elements()) {
        const std::vector<int>& ids = element.subnodeIds;
        if (ids.size() < 2
            || std::none_of(ids.begin(), ids.end(), [&](int id) { return movingVertexBySubnode.contains(id); })) {
            continue;
        }
        for (std::size_t index = 0; index + 1 < ids.size(); ++index) {
            addSegment(ids[index], ids[index + 1]);
        }
        if (ids.size() >= 3 && gt::model::isMembraneElement(element)) {
            addSegment(ids.back(), ids.front());
        }
    }
    for (const gt::model::BeamElement& beam : model.beamElements()) {
        if (beam.enabled) {
            addSegment(beam.startSubnodeId, beam.endSubnodeId);
        }
    }
    return preview;
}

} // namespace

void MainWindow::handleAddNode() {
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
    if (subnodeEditManager_ != nullptr) {
        subnodeEditManager_->close();
    }
    // 非模态对话框 + 绘图区放置：悬停预览、单击创建、自动捕捉（见 NodePlacementManager）。
    if (nodePlacementManager_ != nullptr) {
        nodePlacementManager_->open();
    }
}

void MainWindow::handleEditRigidSubnodes() {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (subnodeEditManager_ == nullptr) {
        return;
    }
    // 优先用当前选中的刚体（选中子节点则取其所属刚体）。
    int ownerId = 0;
    for (const ModelTreeModel::ItemRef& itemRef : currentSelectedItemRefs()) {
        const int candidate = itemRef.kind == ModelTreeModel::ItemKind::GeneralizedNode ? itemRef.id
                              : itemRef.kind == ModelTreeModel::ItemKind::Subnode     ? guiModel_.ownerNodeIdForSubnode(itemRef.id)
                                                                                      : 0;
        if (candidate > 0 && guiModel_.canEditSubnodesOf(candidate)) {
            ownerId = candidate;
            break;
        }
    }
    if (ownerId <= 0) {
        for (int subnodeId : selectedSubnodeIds_) {
            const int candidate = guiModel_.ownerNodeIdForSubnode(subnodeId);
            if (candidate > 0 && guiModel_.canEditSubnodesOf(candidate)) {
                ownerId = candidate;
                break;
            }
        }
    }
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
    subnodeEditManager_->open(ownerId);
}

void MainWindow::applyNodeCreation(NodeCreationDialog& dialog) {
    const NodeCreationDialog::Result createResult = dialog.result();
    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
    const QString nodeName = QStringLiteral("Node %1").arg(guiModel_.generalizedNodes().size() + 1);
    guiModel_.addSingleNodePrecise(nodeName,
                                   gt::math::Vector3(createResult.coord[0], createResult.coord[1], createResult.coord[2]),
                                   createResult.mass,
                                   0.0);
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已创建 %1，可继续单击或键入坐标创建下一个节点。").arg(nodeName));
}

int MainWindow::importNodesFromFile(NodeCreationDialog& dialog) {
    std::vector<std::array<double, 3>> existingPoints;
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            existingPoints.push_back({subnode.preciseLocalCoord.x(),
                                      subnode.preciseLocalCoord.y(),
                                      subnode.preciseLocalCoord.z()});
        }
    }
    NodeImportDialog importDialog(std::move(existingPoints), dialog.result().mass, &dialog);
    if (importDialog.exec() != QDialog::Accepted) {
        return 0;
    }
    const NodeImportDialog::Result imported = importDialog.result();
    if (imported.rows.empty() || !confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return 0;
    }
    static const QRegularExpression integerLabel(QStringLiteral("^[+-]?\\d+$"));
    int created = 0;
    {
        auto bulkMutation = guiModel_.beginBulkMutation();
        for (const gt::io::NodeCoordinateRow& row : imported.rows) {
            const QString label = row.label.trimmed();
            QString nodeName;
            if (imported.useLabels && !label.isEmpty()) {
                // 纯数字编号沿用 “Node n” 的命名习惯，其余名称原样使用。
                nodeName = integerLabel.match(label).hasMatch() ? QStringLiteral("Node %1").arg(label) : label;
            } else {
                nodeName = QStringLiteral("Node %1").arg(guiModel_.generalizedNodes().size() + 1);
            }
            if (guiModel_.addSingleNodePrecise(nodeName,
                                               gt::math::Vector3(row.coord[0], row.coord[1], row.coord[2]),
                                               static_cast<float>(imported.mass),
                                               0.0)
                > 0) {
                ++created;
            }
        }
    }
    if (created <= 0) {
        discardLatestModellingUndoSnapshot();
        return 0;
    }
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已从文件导入 %1 个节点。").arg(created));
    return created;
}

void MainWindow::handleAddElement() {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (!guiModel_.canCreateTwoPointElement()) {
        QMessageBox::information(this,
                                 QStringLiteral("Create Element"),
                                 QStringLiteral("At least two subnodes are required before creating an element."));
        return;
    }
    if (constraintCreationManager_ != nullptr) {
        constraintCreationManager_->close();
    }
    if (loadCreationManager_ != nullptr) {
        loadCreationManager_->close();
    }
    if (membraneCreationManager_ != nullptr) {
        membraneCreationManager_->close();
    }
    if (elementCreationManager_ != nullptr) {
        QVector<int> selectedSubnodes;
        const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
            if (subnodeId > 0
                && guiModel_.findSubnode(subnodeId) != nullptr
                && guiModel_.isInteractiveSubnode(subnodeId)
                && !selectedSubnodes.contains(subnodeId)) {
                selectedSubnodes.push_back(subnodeId);
            }
        };
        for (int subnodeId : selectedSubnodeIds_) {
            appendValidSubnode(subnodeId);
        }
        if (selectedSubnodes.isEmpty()) {
            for (int subnodeId : selectedTreeSubnodeIds()) {
                appendValidSubnode(subnodeId);
            }
        }
        elementCreationManager_->openWithInitialSelection(selectedSubnodes);
    }
}

void MainWindow::handleDivideCable() {
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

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

    const QVector<int> elementIds = selectedElementIds();
    if (elementIds.isEmpty()) {
        QMessageBox::information(this,
                                 QStringLiteral("Divide Cable"),
                                 QStringLiteral("Please select one or more cable elements in the model tree first."));
        return;
    }

    int eligibleCount = 0;
    for (int elementId : elementIds) {
        const gt::model::Element* element = guiModel_.findElement(elementId);
        if (element != nullptr
            && gt::model::isLineElement(*element)
            && gt::model::isCableRole(element->role)
            && element->subnodeIds.size() >= 2) {
            ++eligibleCount;
        }
    }
    if (eligibleCount <= 0) {
        QMessageBox::warning(this,
                             QStringLiteral("Divide Cable"),
                             QStringLiteral("The current selection does not contain any cable elements that can be divided."));
        return;
    }

    bool ok = false;
    const int segmentCount = QInputDialog::getInt(this,
                                                  QStringLiteral("Divide Cable"),
                                                  QStringLiteral("Number of segments for each original cable span:"),
                                                  2,
                                                  2,
                                                  200,
                                                  1,
                                                  &ok);
    if (!ok) {
        return;
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
    int dividedCount = 0;
    int failedCount = 0;
    int createdSegmentCount = 0;
    QVector<ModelTreeModel::ItemRef> reselectionRefs;
    for (int elementId : elementIds) {
        const gt::model::Element* element = guiModel_.findElement(elementId);
        if (element == nullptr
            || gt::model::isMembraneElement(*element)
            || !gt::model::isCableRole(element->role)) {
            ++failedCount;
            continue;
        }
        const std::vector<int> newElementIds = guiModel_.divideCableElement(elementId, segmentCount);
        if (!newElementIds.empty()) {
            ++dividedCount;
            createdSegmentCount += static_cast<int>(newElementIds.size());
            for (int newElementId : newElementIds) {
                reselectionRefs.push_back({ModelTreeModel::ItemKind::Element, newElementId});
            }
        } else {
            ++failedCount;
        }
    }

    if (dividedCount <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QStringLiteral("Divide Cable"),
                             QStringLiteral("No cable element was divided."));
        return;
    }

    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    if (!reselectionRefs.isEmpty()) {
        selectModelTreeItems(reselectionRefs, true, true);
    }
    markProjectDirty();

    QString message = QStringLiteral("Replaced %1 cable element(s) with %2 cable child element(s). Each original span was divided into %3 segment(s); original continuous-cable sliding nodes were preserved.")
                          .arg(dividedCount)
                          .arg(createdSegmentCount)
                          .arg(segmentCount);
    if (failedCount > 0) {
        message += QStringLiteral("\nSkipped %1 selected item(s) that were not valid cable elements.").arg(failedCount);
    }
    setStatusOverrideText(message);
}

void MainWindow::handleRefineMembrane() {
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

    // 选中的膜单元/单元组所在的整块膜面；什么都没选时加密全部膜面。
    std::vector<int> seeds;
    for (int elementId : selectedElementIds()) {
        seeds.push_back(elementId);
    }
    for (int groupId : selectedElementGroupIds()) {
        if (const gt::model::ItemGroup* group = guiModel_.findElementGroup(groupId)) {
            seeds.insert(seeds.end(), group->memberIds.begin(), group->memberIds.end());
        }
    }
    std::vector<int> region = gt::model::MembraneRefinementService::connectedMembraneRegion(guiModel_, seeds);
    const bool wholeModel = region.empty();
    if (wholeModel) {
        seeds.clear();
        for (const gt::model::Element& element : guiModel_.elements()) {
            if (gt::model::isMembraneElement(element) && element.subnodeIds.size() == 3) {
                seeds.push_back(element.id);
            }
        }
        region = gt::model::MembraneRefinementService::connectedMembraneRegion(guiModel_, seeds);
    }
    if (region.empty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "膜网格加密"), QCoreApplication::translate("CGCS", "当前模型中没有可加密的三角形膜单元。"));
        return;
    }

    const double meanEdge = gt::model::MembraneRefinementService::meanEdgeLength(guiModel_, region);
    bool ok = false;
    const int passes = QInputDialog::getInt(
        this,
        QCoreApplication::translate("CGCS", "膜网格加密"),
        QCoreApplication::translate("CGCS", "%1：%2 个膜单元，平均边长 %3 m。\n"
                       "每加密一次，每个三角形按边中点分成 4 个，边长减半。\n"
                       "新节点放在原三角形平面上；加密后请重新找形/平衡分析。\n\n加密次数：")
            .arg(wholeModel ? QCoreApplication::translate("CGCS", "全部膜面") : QCoreApplication::translate("CGCS", "所选整块膜面"))
            .arg(region.size())
            .arg(meanEdge, 0, 'f', 3),
        1,
        1,
        3,
        1,
        &ok);
    if (!ok) {
        return;
    }
    const double predicted = static_cast<double>(region.size()) * std::pow(4.0, passes);
    if (predicted > 200000.0
        && QMessageBox::question(this,
                                 QCoreApplication::translate("CGCS", "膜网格加密"),
                                 QCoreApplication::translate("CGCS", "加密后约有 %1 个膜单元，计算会明显变慢。是否继续？")
                                     .arg(static_cast<qlonglong>(predicted)),
                                 QMessageBox::Yes | QMessageBox::No,
                                 QMessageBox::No)
               != QMessageBox::Yes) {
        return;
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("膜网格加密"))) {
        return;
    }
    // 乘子按该流程平衡求解会用的选项（含荷载）重估，与 startBackgroundDesignFormFindingTask 一致。
    const auto equilibriumSolveOptions = [this](const QString& workflowKey) {
        gt::analysis::FormFindingOptions options = gt::design::defaultFormFindingOptions();
        if (const gt::design::ParameterDesignState* state = designStateForWorkflow(workflowKey)) {
            const int index = gt::design::findStepIndex(*state, QStringLiteral("equilibrium"));
            if (index >= 0) {
                options = state->tasks[index].formFindingOptions;
            }
        }
        applyTopSolverAdvancedOverrides(&options);
        options.considerLoads = workflowKey != QStringLiteral("shape") && !options.activeLoadGroupIds.empty();
        options.considerSelfWeight = false;
        return options;
    };
    // 设计模型若是求解得到的平衡态（不是建模基线的副本），一起加密并保留为计算基准。
    const QString designedWorkflowKey = designedModelWorkflowKey_;
    const QString designedStageKey = designedModelStageKey_;
    const bool refineDesignedModel =
        hasDesignedModel_ && !isDesignedModelModellingBaseline() && !designedModel_.generalizedNodes().empty();

    // 以下计算（加密 + 求解初值迁移，大模型要十几秒）放到工作线程，只读这里的副本；
    // 主线程转事件循环（不收用户输入），界面照常重绘，不会“未响应”。
    const gt::model::GuiModel modellingInput = guiModel_;
    const gt::model::GuiModel designedInput = refineDesignedModel ? designedModel_ : gt::model::GuiModel();
    const gt::analysis::FormFindingOptions modellingSolveOptions = equilibriumSolveOptions(QStringLiteral("parameter"));
    const gt::analysis::FormFindingOptions designedSolveOptions = equilibriumSolveOptions(designedWorkflowKey);
    gt::model::MembraneRefinementResult result;
    gt::model::GuiModel refinedDesignedModel;
    bool keepDesignedModel = false;
    QString workerError;

    QProgressDialog monitor(QStringLiteral("正在加密膜网格..."), QString(), 0, 0, this);
    monitor.setWindowTitle(QCoreApplication::translate("CGCS", "膜网格加密"));
    monitor.setCancelButton(nullptr);
    // 关掉 QProgressDialog 自带的定时弹出，由单次定时器决定：快的操作不闪窗。
    monitor.setMinimumDuration(std::numeric_limits<int>::max());
    monitor.setWindowModality(Qt::WindowModal);
    QTimer::singleShot(400, &monitor, &QProgressDialog::show);
    const auto setStage = [&monitor](const QString& text) {
        QMetaObject::invokeMethod(&monitor, [&monitor, text]() { monitor.setLabelText(text); }, Qt::QueuedConnection);
    };

    QEventLoop waitLoop;
    QThread* worker = QThread::create([&]() {
        // 异常必须在工作线程内截获：逃出 QThread::create 的 lambda 会 std::terminate。
        try {
            result = gt::model::MembraneRefinementService::refine(modellingInput, region, passes);
            if (!result.changed) {
                return;
            }
            // 已求解的平衡态不能丢：求解初值（含支反力等拉格朗日乘子）随加密迁移，
            // 后续计算从平衡态热启动。
            setStage(QStringLiteral("正在迁移求解初值..."));
            gt::analysis::transferSolutionGuessAfterTopologyChange(modellingInput, &result.model, modellingSolveOptions);
            if (!refineDesignedModel) {
                return;
            }
            setStage(QStringLiteral("正在加密设计模型..."));
            gt::model::MembraneRefinementResult designedResult =
                gt::model::MembraneRefinementService::refine(designedInput, region, passes);
            // 拓扑与加密后的建模模型对不上（如拓扑设计改过单元）时放弃，按原规则重置。
            bool sameTopology = designedResult.changed
                                && designedResult.refinedMembraneElementIds == result.refinedMembraneElementIds;
            for (int elementId : result.refinedMembraneElementIds) {
                const gt::model::Element* modelling = result.model.findElement(elementId);
                const gt::model::Element* designed = designedResult.model.findElement(elementId);
                if (!sameTopology || modelling == nullptr || designed == nullptr
                    || modelling->subnodeIds != designed->subnodeIds) {
                    sameTopology = false;
                    break;
                }
            }
            if (sameTopology) {
                setStage(QStringLiteral("正在迁移设计模型的求解初值..."));
                gt::analysis::transferSolutionGuessAfterTopologyChange(designedInput,
                                                                       &designedResult.model,
                                                                       designedSolveOptions);
                refinedDesignedModel = std::move(designedResult.model);
                keepDesignedModel = true;
            }
        } catch (const std::exception& error) {
            workerError = QString::fromLocal8Bit(error.what());
        } catch (...) {
            workerError = QStringLiteral("未知错误");
        }
    });
    connect(worker, &QThread::finished, &waitLoop, &QEventLoop::quit);
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    worker->start();
    waitLoop.exec(QEventLoop::ExcludeUserInputEvents);
    QApplication::restoreOverrideCursor();

    if (!workerError.isEmpty() || !result.changed) {
        monitor.close();
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "膜网格加密"),
                             !workerError.isEmpty() ? QCoreApplication::translate("CGCS", "膜网格加密失败：%1").arg(workerError)
                             : result.notes.isEmpty() ? QCoreApplication::translate("CGCS", "没有膜单元被加密。")
                                                      : result.notes.join('\n'));
        return;
    }
    monitor.setLabelText(QCoreApplication::translate("CGCS", "正在更新显示..."));
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

    guiModel_ = std::move(result.model);
    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    markProjectDirty();
    if (keepDesignedModel) {
        setDesignedModel(std::move(refinedDesignedModel), designedWorkflowKey, designedStageKey);
    }
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    updateTopContextBar();

    monitor.close();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "膜网格已加密：%1 → %2 个膜片").arg(result.sourceMembraneCount).arg(result.membraneCount));
    QMessageBox::information(this,
                             QCoreApplication::translate("CGCS", "膜网格加密"),
                             QCoreApplication::translate("CGCS", "已成功加密成 %1 个膜片。").arg(result.membraneCount));
}

void MainWindow::handleMergeContinuousCable() {
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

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

    const QVector<int> elementIds = selectedElementIds();
    if (elementIds.size() < 2) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "合并连续索"),
                                 QCoreApplication::translate("CGCS", "请先在树状区或绘图区选择至少两根首尾相连的普通索。"));
        return;
    }

    std::vector<int> ids;
    ids.reserve(elementIds.size());
    for (int elementId : elementIds) {
        ids.push_back(elementId);
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }

    QString errorMessage;
    const int mergedElementId = guiModel_.mergeCableElementsToContinuousCable(ids, &errorMessage);
    if (mergedElementId <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "合并连续索"),
                             errorMessage.trimmed().isEmpty()
                                 ? QCoreApplication::translate("CGCS", "选择的索段不能合并为一根连续索。")
                                 : errorMessage);
        return;
    }

    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    selectModelTreeItems({{ModelTreeModel::ItemKind::Element, mergedElementId}}, true, true);
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已将 %1 根短索合并为连续索 %2。")
                              .arg(ids.size())
                              .arg(mergedElementId));
}

void MainWindow::handleMergeRigidNodes() {
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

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

    const QVector<int> ownerIds = selectedOwnerNodeIds();
    if (ownerIds.size() < 2) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "合并刚体"),
                                 QCoreApplication::translate("CGCS", "请先选择至少两个刚体、单节点，或它们的子节点。"));
        return;
    }

    std::vector<int> ids;
    ids.reserve(ownerIds.size());
    for (int ownerId : ownerIds) {
        ids.push_back(ownerId);
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }

    QString errorMessage;
    const int mergedNodeId = guiModel_.mergeGeneralizedNodes(ids, &errorMessage);
    if (mergedNodeId <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "合并刚体"),
                             errorMessage.trimmed().isEmpty()
                                 ? QCoreApplication::translate("CGCS", "选择的刚体或节点不能合并。")
                                 : errorMessage);
        return;
    }

    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    clearViewportSelection();
    refreshModelTreeView();
    selectModelTreeItems({{ModelTreeModel::ItemKind::GeneralizedNode, mergedNodeId}}, true, true);
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已将 %1 个刚体/节点合并为合并刚体 %2。")
                              .arg(ids.size())
                              .arg(mergedNodeId));
}

void MainWindow::handleCreateRealJoint() {
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_)
            if (auto *b = workspaceTabGroup_->button(ModellingTab))
                b->setChecked(true);
        updateWorkspaceUi();
    }
    if (constraintCreationManager_)
        constraintCreationManager_->close();
    if (elementCreationManager_)
        elementCreationManager_->close();
    if (loadCreationManager_)
        loadCreationManager_->close();
    if (membraneCreationManager_)
        membraneCreationManager_->close();
    if (realJointDialog_) {
        realJointDialog_->raise();
        realJointDialog_->activateWindow();
        handleRealJointDialogSelectionChanged();
        return;
    }
    realJointDialog_ = new QDialog(this);
    realJointDialog_->setObjectName("realJointDialog");
    realJointDialog_->setWindowTitle(QCoreApplication::translate("CGCS", "真实节点 — 创建与编辑"));
    realJointDialog_->setAttribute(Qt::WA_DeleteOnClose);
    realJointDialog_->resize(gt::ui::dps(940, 720));
    auto *layout = new QHBoxLayout(realJointDialog_);
    auto *controls = new QWidget(realJointDialog_);
    auto *left = new QVBoxLayout(controls);
    realJointSelectionLabel_ = new QLabel(controls);
    realJointSelectionLabel_->setWordWrap(true);
    left->addWidget(realJointSelectionLabel_);
    auto *scroll = new QScrollArea(controls);
    scroll->setWidgetResizable(true);
    scroll->setMinimumWidth(gt::ui::dp(400));
    realJointOptionsWidget_ = new gt::ui::RealJointOptionsWidget(scroll);
    scroll->setWidget(realJointOptionsWidget_);
    left->addWidget(scroll, 1);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Close, controls);
    auto *generate = buttons->addButton(QCoreApplication::translate("CGCS", "生成 / 更新"), QDialogButtonBox::AcceptRole);
    generate->setObjectName("realJointGenerate");
    buttons->button(QDialogButtonBox::Close)->setText(QCoreApplication::translate("CGCS", "关闭"));
    left->addWidget(buttons);
    layout->addWidget(controls);
    auto *panel = new QWidget(realJointDialog_);
    auto *right = new QVBoxLayout(panel);
    // Only a failure to generate is shown as text; sizes are a tooltip on the preview.
    realJointPreviewLabel_ = new QLabel(panel);
    realJointPreviewLabel_->setWordWrap(true);
    realJointPreviewLabel_->hide();
    right->addWidget(realJointPreviewLabel_);
    realJointPreviewViewport_ = new SceneViewportWidget(panel);
    realJointPreviewViewport_->setMinimumSize(gt::ui::dps(400, 350));
    realJointPreviewViewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    SceneViewportWidget::DisplayOptions display;
    display.showActualSections = true;
    display.showGround = false;
    display.showLoads = false;
    display.showConstraints = false;
    display.showAxis = false;
    display.showBrandOverlay = false;
    display.showNodes = true;
    realJointPreviewViewport_->setDisplayOptions(display);
    realJointPreviewViewport_->setDisplayStyle(viewport_ ? viewport_->displayStyle()
                                                         : SceneViewportWidget::defaultDisplayStyle());
    right->addWidget(realJointPreviewViewport_, 1);
    layout->addWidget(panel, 1);
    realJointPreviewTimer_ = new QTimer(realJointDialog_);
    realJointPreviewTimer_->setSingleShot(true);
    realJointPreviewTimer_->setInterval(250);
    connect(realJointPreviewTimer_, &QTimer::timeout, this, &MainWindow::refreshRealJointPreview);
    realJointOptionsWidget_->onChanged = [this] { scheduleRealJointPreviewRefresh(); };
    connect(generate, &QPushButton::clicked, this, &MainWindow::handleRealJointDialogGenerate);
    connect(buttons, &QDialogButtonBox::rejected, realJointDialog_, &QDialog::close);
    connect(realJointDialog_, &QObject::destroyed, this, [this] {
        realJointDialog_ = nullptr;
        realJointOptionsWidget_ = nullptr;
        realJointSelectionLabel_ = nullptr;
        realJointPreviewLabel_ = nullptr;
        realJointPreviewViewport_ = nullptr;
        realJointPreviewTimer_ = nullptr;
        realJointPreviewModel_.reset();
        realJointLoadedOwnerId_ = 0;
    });
    handleRealJointDialogSelectionChanged();
    realJointDialog_->show();
    realJointDialog_->raise();
}

void MainWindow::handleRealJointDialogSelectionChanged() {
    if (!realJointOptionsWidget_ || !realJointSelectionLabel_)
        return;
    const auto owners = selectedOwnerNodeIds();
    QVector<int> subs = selectedTreeSubnodeIds();
    for (int id : selectedSubnodeIds_)
        if (!subs.contains(id))
            subs.push_back(id);
    int owner =
        owners.isEmpty() ? (subs.isEmpty() ? 0 : guiModel_.ownerNodeIdForSubnode(subs.front())) : owners.front();
    const auto *node = guiModel_.findGeneralizedNode(owner);
    if (node && node->realJoint.value("parentNodeId").toInt() > 0) {
        owner = node->realJoint.value("parentNodeId").toInt();
        node = guiModel_.findGeneralizedNode(owner);
    }
    if (node && owner != realJointLoadedOwnerId_) {
        realJointLoadedOwnerId_ = owner;
        if (gt::model::isEditableRealJoint(*node))
            realJointOptionsWidget_->setOptions(
                gt::model::realJointOptionsFromJson(node->realJoint.value("options").toObject()));
        else if (node->subnodes.size() == 1 && isOrthogonalCableClampCandidate(guiModel_, node->subnodes.front().id)) {
            auto options = realJointOptionsWidget_->options();
            options.jointType = "orthogonal_cable_clamp";
            realJointOptionsWidget_->setOptions(options);
        }
    }
    realJointSelectionLabel_->setText(QCoreApplication::translate("CGCS", "已选 %1 个节点、%2 个子节点。已有真实节点可直接更新尺寸和类型。")
                                          .arg(owners.size())
                                          .arg(subs.size()));
    refreshRealJointPreviewNow();
}
void MainWindow::updateRealJointTypeFields() {
    if (realJointOptionsWidget_)
        realJointOptionsWidget_->updateFields();
}
void MainWindow::scheduleRealJointPreviewRefresh() {
    if (realJointPreviewTimer_)
        realJointPreviewTimer_->start(250);
}
void MainWindow::refreshRealJointPreviewNow() {
    if (realJointPreviewTimer_)
        realJointPreviewTimer_->start(30);
}

void MainWindow::refreshRealJointPreview() {
    if (!realJointOptionsWidget_ || !realJointPreviewViewport_ || !realJointPreviewLabel_)
        return;
    auto owners = selectedOwnerNodeIds();
    auto subs = selectedTreeSubnodeIds();
    for (int id : selectedSubnodeIds_)
        if (!subs.contains(id))
            subs.push_back(id);
    int owner =
        owners.isEmpty() ? (subs.isEmpty() ? 0 : guiModel_.ownerNodeIdForSubnode(subs.front())) : owners.front();
    const auto *source = guiModel_.findGeneralizedNode(owner);
    if (source && source->realJoint.value("parentNodeId").toInt() > 0) {
        owner = source->realJoint.value("parentNodeId").toInt();
        source = guiModel_.findGeneralizedNode(owner);
    }
    if (!source || source->subnodes.empty()) {
        realJointPreviewViewport_->setGuiModel(nullptr);
        realJointPreviewModel_.reset();
        realJointPreviewLabel_->clear();
        realJointPreviewLabel_->hide();
        realJointPreviewViewport_->setToolTip({});
        return;
    }
    // Generate against the original full model. Clipping before validation can
    // shorten adjacent members and make a valid joint incorrectly fail.
    auto preview = std::make_unique<gt::model::GuiModel>(guiModel_);
    auto options = realJointOptionsWidget_->options();
    options.lightweightPreview = true;
    auto result = gt::model::createBasicRealJoints(preview.get(), {owner}, {}, options);
    realJointPreviewLabel_->setText(result.success ? QString() : QCoreApplication::translate("CGCS", "无法生成：%1").arg(result.message));
    realJointPreviewLabel_->setVisible(!result.success);
    realJointPreviewViewport_->setToolTip({});
    const auto *joint = preview->findGeneralizedNode(owner);
    if (!joint)
        joint = source;
    if (result.success) {
        QStringList dimensions;
        if (const auto ball = joint->realJoint.value("boltBall").toObject(); !ball.isEmpty())
            dimensions << QCoreApplication::translate("CGCS", "螺栓球 D%1 mm（%2，规程最小 %3 mm）")
                              .arg(ball.value("ballDiameter").toDouble() * 1000, 0, 'f', 0)
                              .arg(ball.value("ballMaterial").toString())
                              .arg(ball.value("requiredDiameter").toDouble() * 1000, 0, 'f', 0);
        int index = 0;
        for (const auto &value : joint->realJoint.value("ports").toArray()) {
            ++index;
            const auto d = value.toObject().value("dimensions").toObject();
            auto mm = [&](const char *key) {
                return QString::number(d.value(QLatin1String(key)).toDouble() * 1000, 'f', 1);
            };
            if (d.contains("plateWidth"))
                dimensions << QCoreApplication::translate("CGCS", "出口 %1：耳板 %2 × %3 mm，孔径 %4 mm，销径 %5 mm")
                                  .arg(index)
                                  .arg(mm("plateWidth"), mm("plateThickness"), mm("holeDiameter"), mm("pinDiameter"));
            else if (d.contains("boltName"))
                dimensions << QCoreApplication::translate("CGCS", "出口 %1：%2（%3 级，%4 kN ≥ %5 kN），套筒 S%6×%7，%8 %9 mm")
                                  .arg(index)
                                  .arg(d.value("boltName").toString(), d.value("boltGrade").toString())
                                  .arg(d.value("boltCapacity").toDouble() / 1e3, 0, 'f', 1)
                                  .arg(d.value("designForce").toDouble() / 1e3, 0, 'f', 1)
                                  .arg(mm("sleeveAcrossFlats").chopped(2), mm("sleeveLength").chopped(2))
                                  .arg(d.value("endType").toString() == "cone" ? QStringLiteral("锥头底板")
                                                                               : QStringLiteral("封板"))
                                  .arg(mm("endPlateThickness").chopped(2));
            else if (d.contains("clampLength") && dimensions.isEmpty())
                dimensions << QCoreApplication::translate("CGCS", "索夹实际长度 %1 mm，夹体厚度 %2 mm")
                                  .arg(mm("clampLength"), mm("clampThickness"));
        }
        realJointPreviewViewport_->setToolTip(dimensions.join('\n'));
    }
    gt::math::Vector3 center = joint->subnodes.front().preciseLocalCoord;
    double radius = std::max(.3, options.bodyDiameter * 2);
    for (const auto &s : joint->subnodes)
        radius = std::max(radius, (s.preciseLocalCoord - center).norm() * 2.5);
    QSet<int> localOwners{owner}, localSubs;
    QHash<int, gt::math::Vector3> localPoints;
    for (const auto &n : preview->generalizedNodes())
        if (n.id == owner || n.realJoint.value("parentNodeId").toInt() == owner) {
            localOwners.insert(n.id);
            for (const auto &s : n.subnodes) {
                localSubs.insert(s.id);
                localPoints.insert(s.id, s.preciseLocalCoord);
            }
        }
    std::vector<gt::model::Element> elements;
    std::vector<gt::model::BeamElement> beams;
    QSet<int> needed = localSubs;
    // Clip a member along its own line from the port, so it still enters the joint
    // straight even though the port lies off the node centre.
    QHash<int, gt::math::Vector3> clipFrom;
    auto noteClip = [&](int port, int far) {
        if (localSubs.contains(port) && !localSubs.contains(far))
            clipFrom.insert(far, localPoints.value(port));
    };
    for (const auto &e : preview->elements())
        if (std::any_of(e.subnodeIds.begin(), e.subnodeIds.end(), [&](int id) { return localSubs.contains(id); })) {
            elements.push_back(e);
            for (int id : e.subnodeIds)
                needed.insert(id);
            for (size_t i = 1; i < e.subnodeIds.size(); ++i) {
                noteClip(e.subnodeIds[i - 1], e.subnodeIds[i]);
                noteClip(e.subnodeIds[i], e.subnodeIds[i - 1]);
            }
        }
    for (const auto &b : preview->beamElements())
        if (localSubs.contains(b.startSubnodeId) || localSubs.contains(b.endSubnodeId)) {
            beams.push_back(b);
            needed.insert(b.startSubnodeId);
            needed.insert(b.endSubnodeId);
            noteClip(b.startSubnodeId, b.endSubnodeId);
            noteClip(b.endSubnodeId, b.startSubnodeId);
        }
    std::vector<gt::model::GeneralizedNode> nodes;
    for (const auto &n : preview->generalizedNodes()) {
        if (localOwners.contains(n.id)) {
            nodes.push_back(n);
            continue;
        }
        gt::model::GeneralizedNode copy = n;
        copy.subnodes.clear();
        copy.meshVertices.clear();
        copy.meshFaces.clear();
        copy.meshFaceGroups.clear();
        copy.realJoint = {};
        for (auto s : n.subnodes)
            if (needed.contains(s.id)) {
                const gt::math::Vector3 from = clipFrom.value(s.id, center);
                auto d = s.preciseLocalCoord - from;
                if (d.norm() > radius)
                    s.preciseLocalCoord = from + d.normalized() * radius;
                s.localCoord = QVector3D(s.preciseLocalCoord.x(), s.preciseLocalCoord.y(), s.preciseLocalCoord.z());
                copy.subnodes.push_back(s);
            }
        if (!copy.subnodes.empty())
            nodes.push_back(copy);
    }
    preview->replaceData(std::move(nodes), std::move(elements), {}, {}, {}, {}, {}, {}, {}, {}, std::move(beams));
    realJointPreviewViewport_->setGuiModel(nullptr);
    realJointPreviewModel_ = std::move(preview);
    realJointPreviewViewport_->setGuiModel(realJointPreviewModel_.get());
    realJointPreviewViewport_->fitView();
    realJointPreviewViewport_->update();
}

void MainWindow::handleRealJointDialogGenerate() {
    if (!realJointOptionsWidget_)
        return;
    const auto owners = selectedOwnerNodeIds();
    auto subs = selectedTreeSubnodeIds();
    for (int id : selectedSubnodeIds_)
        if (!subs.contains(id))
            subs.push_back(id);
    if (owners.isEmpty() && subs.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "真实节点"), QCoreApplication::translate("CGCS", "请先选择节点。"));
        return;
    }
    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("真实节点")))
        return;
    auto result = gt::model::createBasicRealJoints(&guiModel_, std::vector<int>(owners.begin(), owners.end()),
                                                   std::vector<int>(subs.begin(), subs.end()),
                                                   realJointOptionsWidget_->options());
    if (!result.success) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "真实节点"), result.message);
        return;
    }
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    clearViewportSelection();
    refreshModelTreeView();
    QVector<ModelTreeModel::ItemRef> refs;
    for (int id : result.createdNodeIds)
        refs.push_back({ModelTreeModel::ItemKind::GeneralizedNode, id});
    for (int id : result.updatedNodeIds)
        refs.push_back({ModelTreeModel::ItemKind::GeneralizedNode, id});
    if (!refs.isEmpty())
        selectModelTreeItems(refs, true, true);
    markProjectDirty();
    QString status = result.message + QCoreApplication::translate("CGCS", " 杆转梁 %1 根，新增索段 %2 根。")
                                          .arg(result.convertedStrutElementIds.size())
                                          .arg(result.createdElementIds.size());
    if (!result.warnings.isEmpty())
        status += QStringLiteral(" 提示：") + result.warnings.join(QStringLiteral("；"));
    setStatusOverrideText(status);
    handleRealJointDialogSelectionChanged();
}

void MainWindow::handleAddMembrane() {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }
    if (constraintCreationManager_ != nullptr) {
        constraintCreationManager_->close();
    }
    if (loadCreationManager_ != nullptr) {
        loadCreationManager_->close();
    }
    if (elementCreationManager_ != nullptr) {
        elementCreationManager_->close();
    }
    if (membraneCreationManager_ != nullptr) {
        if (viewport_ != nullptr) {
            viewport_->setGuiModel(&guiModel_);
            viewport_->setProjectionAnchorModel(nullptr);
            viewport_->setReferenceModel(nullptr);
            viewport_->setConstraintPreview({}, {});
            viewport_->setPreviewTexts({});
            viewport_->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
            viewport_->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
            viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
        }

        const QVector<int> selectedLines = selectedElementIds();
        const QVector<int> selectedBeams = selectedBeamElementIds();
        if (!selectedLines.isEmpty() || !selectedBeams.isEmpty()) {
            membraneCreationManager_->openWithInitialSelection({});
            QString errorMessage;
            if (!membraneCreationManager_->trySetBoundaryFromElements(selectedLines, selectedBeams, &errorMessage)
                && !errorMessage.isEmpty()) {
                setStatusOverrideText(errorMessage);
            }
            return;
        }

        QVector<int> selectedSubnodes;
        const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
            if (subnodeId > 0
                && guiModel_.findSubnode(subnodeId) != nullptr
                && guiModel_.isInteractiveSubnode(subnodeId)
                && !selectedSubnodes.contains(subnodeId)) {
                selectedSubnodes.push_back(subnodeId);
            }
        };
        for (int subnodeId : selectedSubnodeIds_) {
            appendValidSubnode(subnodeId);
        }
        if (selectedSubnodes.isEmpty()) {
            for (int subnodeId : selectedTreeSubnodeIds()) {
                appendValidSubnode(subnodeId);
            }
        }
        selectedSubnodeIds_ = selectedSubnodes;
        if (viewport_ != nullptr) {
            viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
        }
        refreshViewportSelectionVisuals();
        membraneCreationManager_->openWithInitialSelection(selectedSubnodes);
    }
}

void MainWindow::handleMembraneCuttingPattern() {
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

    if (constraintCreationManager_ != nullptr) {
        constraintCreationManager_->close();
    }
    if (loadCreationManager_ != nullptr) {
        loadCreationManager_->close();
    }
    if (elementCreationManager_ != nullptr) {
        elementCreationManager_->close();
    }
    if (membraneCreationManager_ != nullptr) {
        membraneCreationManager_->close();
    }

    ensureDesignedModelBaseline();
    const gt::model::GuiModel* cuttingModel = designedModel();
    if (cuttingModel == nullptr) {
        cuttingModel = &guiModel_;
    }

    std::vector<int> membraneElementIds;
    const auto appendMembraneElement = [cuttingModel, &membraneElementIds](int elementId) {
        if (elementId <= 0
            || std::find(membraneElementIds.begin(), membraneElementIds.end(), elementId) != membraneElementIds.end()) {
            return;
        }
        const gt::model::Element* element = cuttingModel->findElement(elementId);
        if (element != nullptr && gt::model::isMembraneElement(*element) && element->subnodeIds.size() == 3) {
            membraneElementIds.push_back(elementId);
        }
    };

    for (int elementId : selectedElementIds()) {
        appendMembraneElement(elementId);
    }
    for (int groupId : selectedElementGroupIds()) {
        const gt::model::ItemGroup* group = cuttingModel->findElementGroup(groupId);
        if (group == nullptr) {
            continue;
        }
        for (int memberId : group->memberIds) {
            appendMembraneElement(memberId);
        }
    }
    if (membraneElementIds.empty()) {
        for (const gt::model::Element& element : cuttingModel->elements()) {
            appendMembraneElement(element.id);
        }
    }

    if (membraneElementIds.empty()) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "膜结构裁剪"),
                                 QCoreApplication::translate("CGCS", "当前设计模型中没有可裁剪的膜单元。"));
        return;
    }

    auto cuttingSettingsEqual = [](const QJsonObject& a, const QJsonObject& b) {
        return QJsonDocument(a).toJson(QJsonDocument::Compact)
               == QJsonDocument(b).toJson(QJsonDocument::Compact);
    };
    auto persistedCuttingSettings = [this, cuttingModel]() {
        if (cuttingModel == &designedModel_) {
            const QJsonObject designedSettings = designedModel_.membraneCuttingSettings();
            if (!designedSettings.isEmpty() || !isDesignedModelModellingBaseline()) {
                return designedSettings;
            }
        }
        return guiModel_.membraneCuttingSettings();
    };
    auto persistCuttingSettingsToModels = [this, cuttingModel, cuttingSettingsEqual](const QJsonObject& settings) {
        bool changed = false;
        if (cuttingModel == &designedModel_) {
            if (!cuttingSettingsEqual(designedModel_.membraneCuttingSettings(), settings)) {
                designedModel_.setMembraneCuttingSettings(settings);
                changed = true;
            }
            if (isDesignedModelModellingBaseline()
                && !cuttingSettingsEqual(guiModel_.membraneCuttingSettings(), settings)) {
                guiModel_.setMembraneCuttingSettings(settings);
                changed = true;
            }
        } else {
            if (!cuttingSettingsEqual(guiModel_.membraneCuttingSettings(), settings)) {
                guiModel_.setMembraneCuttingSettings(settings);
                changed = true;
            }
            if (isDesignedModelModellingBaseline()
                && !cuttingSettingsEqual(designedModel_.membraneCuttingSettings(), settings)) {
                designedModel_.setMembraneCuttingSettings(settings);
                changed = true;
            }
        }
        if (changed) {
            markProjectDirty();
        }
        return changed;
    };

    const QJsonObject previousCuttingSettings = persistedCuttingSettings();
    MembraneCuttingPatternDialog dialog(*cuttingModel,
                                        membraneElementIds,
                                        previousCuttingSettings,
                                        this);
    auto persistCuttingSettings = [this, persistCuttingSettingsToModels](const QJsonObject& settings) {
        persistCuttingSettingsToModels(settings);
        setStatusOverrideText(QCoreApplication::translate("CGCS", "膜裁剪线已暂存到项目；保存项目后，重新打开可恢复当前裁剪线。"));
    };
    connect(&dialog,
            &MembraneCuttingPatternDialog::cuttingSettingsStaged,
            this,
            persistCuttingSettings);
    // Only the explicit staging action may persist settings on Cancel.
    if (dialog.exec() == QDialog::Accepted && dialog.hasCutBackDraftModel()) {
        const gt::model::MembraneCuttingCutBackModelSummary& summary = dialog.cutBackDraftModelSummary();
        std::unique_ptr<gt::model::GuiModel> cutBackModel = dialog.takeCutBackDraftModel();
        if (cutBackModel != nullptr
            && confirmAndPrepareModellingMutation(QStringLiteral("膜裁剪回代模型"), false)) {
            cutBackModel->setMembraneCuttingSettings(dialog.savedCuttingSettings());
            guiModel_ = std::move(*cutBackModel);
            clearViewportSelection();
            markProjectDirty();
            refreshModelTreeView();
            refreshTaskTreeView();
            updateDesignTreeUi();
            updateTopContextBar();
            setStatusOverrideText(QCoreApplication::translate("CGCS", "已应用回代平衡模型，共 %1 个节点，更新 %2 个膜单元，保留 %3 个线单元")
                                      .arg(summary.nodes)
                                      .arg(summary.membraneElements)
                                      .arg(summary.lineElements));
        }
    }
}

void MainWindow::handleAddLoad() {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (guiModel_.totalInteractiveSubnodeCount() <= 0) {
        QMessageBox::information(this,
                                 QStringLiteral("Create Load"),
                                 QStringLiteral("At least one subnode is required before creating a load."));
        return;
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
        const QVector<int> selectedLines = selectedElementIds();
        const QVector<int> selectedBeams = selectedBeamElementIds();
        if (!selectedLines.isEmpty() || !selectedBeams.isEmpty()) {
            loadCreationManager_->openWithInitialElementSelection(selectedLines, selectedBeams);
            return;
        }
        QVector<int> selectedSubnodes;
        const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
            if (subnodeId > 0
                && guiModel_.findSubnode(subnodeId) != nullptr
                && guiModel_.isInteractiveSubnode(subnodeId)
                && !selectedSubnodes.contains(subnodeId)) {
                selectedSubnodes.push_back(subnodeId);
            }
        };
        for (int subnodeId : selectedSubnodeIds_) {
            appendValidSubnode(subnodeId);
        }
        if (selectedSubnodes.isEmpty()) {
            for (int subnodeId : selectedTreeSubnodeIds()) {
                appendValidSubnode(subnodeId);
            }
        }
        loadCreationManager_->openWithInitialSelection(selectedSubnodes);
    }
}

void MainWindow::handleAddConstraint() {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (guiModel_.totalInteractiveSubnodeCount() <= 0) {
        QMessageBox::information(this,
                                 QStringLiteral("Create Constraint"),
                                 QStringLiteral("At least one subnode is required before creating a constraint."));
        return;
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
    if (constraintCreationManager_ != nullptr) {
        QVector<int> selectedSubnodes;
        const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
            if (subnodeId > 0
                && guiModel_.findSubnode(subnodeId) != nullptr
                && guiModel_.isInteractiveSubnode(subnodeId)
                && !selectedSubnodes.contains(subnodeId)) {
                selectedSubnodes.push_back(subnodeId);
            }
        };
        for (int subnodeId : selectedSubnodeIds_) {
            appendValidSubnode(subnodeId);
        }
        if (selectedSubnodes.isEmpty()) {
            for (int subnodeId : selectedTreeSubnodeIds()) {
                appendValidSubnode(subnodeId);
            }
        }
        constraintCreationManager_->openWithInitialSelection(selectedSubnodes);
    }
}

void MainWindow::handleAddAxialSpring() {
    openAxialSpringDialog(0);
}

void MainWindow::openAxialSpringDialog(int editId) {
    const QString title = gt::ui::isEnglish() ? QStringLiteral("Spring / damper") : QStringLiteral("弹簧 / 阻尼器");
    if (currentWorkspaceTab_ != ModellingTab) {
        if (workspaceTabGroup_ && workspaceTabGroup_->button(ModellingTab))
            workspaceTabGroup_->button(ModellingTab)->setChecked(true);
        handleWorkspaceTabChanged(ModellingTab);
    }
    if (!guiModel_.canCreateTwoPointElement()) {
        QMessageBox::information(this, title, gt::ui::isEnglish() ? QStringLiteral("Create at least two nodes first.")
                                                                 : QStringLiteral("请先建立至少两个可选节点。"));
        return;
    }
    const auto* existing = editId ? guiModel_.findElement(editId) : nullptr;
    if (editId && (!existing || !gt::model::isAxialSpring(*existing) || existing->subnodeIds.size() != 2))
        return;

    QVector<int> ids;
    if (existing) ids = {existing->subnodeIds[0], existing->subnodeIds[1]};
    else {
        for (int id : selectedSubnodeIds_ + selectedTreeSubnodeIds())
            if (guiModel_.isInteractiveSubnode(id) && !ids.contains(id)) ids.append(id);
        if (ids.size() > 2) ids.clear();
    }
    closeModellingCreationManagers();
    if (beamElementDialog_) beamElementDialog_->close();
    if (contactElementDialog_) contactElementDialog_->close();
    if (superElementDialog_) superElementDialog_->close();
    if (formatBrushActive_) deactivateFormatBrush(false);

    auto* dialog = new AxialSpringDialog(guiModel_, editId, this);
    axialSpringDialog_ = dialog;
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->applyChanges = [this, dialog, editId, title, version = modellingModelVersion_]
            (const QString& name, int a, int b, const QJsonObject& settings) {
        if (version != modellingModelVersion_) {
            QMessageBox::warning(dialog, title,
                gt::ui::isEnglish() ? QStringLiteral("Model changed. Reopen this editor before saving.")
                                    : QStringLiteral("模型已更改，请重新打开弹簧编辑窗口。"));
            return false;
        }
        if (!confirmAndPrepareModellingMutation(title)) return false;
        QString error;
        const int id = gt::model::setAxialSpring(guiModel_, editId, name, a, b, settings, &error);
        if (id <= 0) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(dialog, title, error);
            return false;
        }
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("%1 #%2 · %3 ↔ %4")
                                  .arg(gt::ui::springModeLabel(settings["mode"].toString())).arg(id).arg(a).arg(b));
        return true;
    };
    if (viewport_) {
        const auto prompt = gt::ui::isEnglish() ? QStringLiteral("Spring · Pick endpoints A and B")
                                                : QStringLiteral("弹簧 · 点选端点 A、B");
        viewport_->beginSubnodePick(prompt);
        setStatusOverrideText(prompt);
        connect(viewport_, &SceneViewportWidget::subnodePicked, dialog, [this, dialog](int id) {
            if (axialSpringDialog_ == dialog && viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode)
                dialog->pick(id);
        });
        dialog->onEndpointsChanged = [this](const QVector<int>& endpoints) {
            QVector<SceneViewportWidget::PreviewMarker> markers;
            QVector<SceneViewportWidget::PreviewSegment> segments;
            const QColor color(233, 173, 57);
            for (int id : endpoints) {
                SceneViewportWidget::PreviewMarker marker;
                marker.subnodeId = id;
                marker.label = markers.isEmpty() ? QStringLiteral("A") : QStringLiteral("B");
                marker.color = color;
                markers.push_back(marker);
            }
            if (endpoints.size() == 2) {
                SceneViewportWidget::PreviewSegment line;
                line.startSubnodeId = endpoints.front();
                line.endSubnodeId = endpoints.back();
                line.color = color;
                line.style = Qt::DashLine;
                segments.push_back(line);
            }
            viewport_->setConstraintPreview(markers, segments);
            setEndpointPickGuide(viewport_, endpoints);
        };
    }
    connect(dialog, &QDialog::finished, this, [this, dialog](int result) {
        if (axialSpringDialog_ != dialog) return;
        axialSpringDialog_.clear();
        if (viewport_) {
            viewport_->setConstraintPreview({}, {});
            if (viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) viewport_->endPickMode();
        }
        if (result != QDialog::Accepted) clearStatusOverrideText();
    });
    dialog->setEndpoints(ids.value(0), ids.value(1));
    gt::ui::UiScale::instance().applyToWidgetTree(dialog);
    gt::ui::localizeWidgetTree(dialog);
    gt::ui::placeDialogTopRight(dialog, this);
    dialog->show();
}

void MainWindow::handleAddContactElement() {
    openContactElementDialog(0);
}

void MainWindow::openContactElementDialog(int editContactElementId) {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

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

    const gt::model::Element* editElement =
        editContactElementId > 0 ? guiModel_.findElement(editContactElementId) : nullptr;
    if (editContactElementId > 0
        && (editElement == nullptr || !gt::model::isContactElement(*editElement))) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "接触单元"),
                             QCoreApplication::translate("CGCS", "选中的接触单元不存在，无法编辑。"));
        return;
    }

    const auto applyDialogState = [this](const gt::model::Element* element, int editId) {
        editingContactElementId_ = editId;
        if (contactElementDialog_ != nullptr) {
            contactElementDialog_->setWindowTitle(editId > 0 ? QCoreApplication::translate("CGCS", "编辑接触单元")
                                                             : QCoreApplication::translate("CGCS", "创建接触单元"));
        }
        contactElementDialogSubnodeIds_.clear();
        if (element != nullptr) {
            // 编辑：预填原参数；接触距离视为已手动设定，选点不再自动覆盖。
            contactElementDistanceEdited_ = true;
            if (contactElementModeCombo_ != nullptr) {
                contactElementModeCombo_->setCurrentIndex(
                    gt::model::isAdhesiveContactElement(*element) ? 1 : 0);
            }
            contactElementUpdatingDistance_ = true;
            if (contactElementDistanceEdit_ != nullptr) {
                contactElementDistanceEdit_->setSiValue(element->contactDistance, QString());
            }
            contactElementUpdatingDistance_ = false;
            if (contactElementStiffnessEdit_ != nullptr) {
                contactElementStiffnessEdit_->setSiValue(element->stiffness, QString());
            }
            if (contactElementDampingRatioSpin_ != nullptr) {
                contactElementDampingRatioSpin_->setValue(element->contactDampingRatio);
                contactElementDampingRatioSpin_->setEnabled(
                    !gt::model::isAdhesiveContactElement(*element));
            }
            if (contactElementActivationEdit_ != nullptr) {
                contactElementActivationEdit_->setSiValue(element->contactActivationDistance, QString());
            }
            if (contactElementSmoothEdit_ != nullptr) {
                contactElementSmoothEdit_->setSiValue(element->contactSmoothWidth, QString());
            }
            QVector<int> endpoints;
            if (element->subnodeIds.size() >= 2) {
                endpoints = {element->subnodeIds.front(), element->subnodeIds.back()};
            }
            updateContactElementDialogSelection(endpoints);
        } else {
            contactElementDistanceEdited_ = false;
            updateContactElementDialogSelection({});
        }
    };

    if (contactElementDialog_ != nullptr) {
        applyDialogState(editElement, editContactElementId);
        contactElementDialog_->raise();
        contactElementDialog_->activateWindow();
        startContactElementSubnodePick();
        return;
    }

    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose, true);
    dialog->setWindowTitle(QCoreApplication::translate("CGCS", "创建接触单元"));
    dialog->setModal(false);
    contactElementDialog_ = dialog;
    contactElementDialogSubnodeIds_.clear();
    contactElementDistanceEdited_ = false;

    auto* rootLayout = new QVBoxLayout(dialog);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
    rootLayout->setSpacing(gt::ui::dp(8));

    contactElementInfoLabel_ = new QLabel(dialog);
    contactElementInfoLabel_->setWordWrap(true);
    rootLayout->addWidget(contactElementInfoLabel_);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(8));
    formLayout->setVerticalSpacing(gt::ui::dp(6));

    auto makeUnitEdit = [dialog](gt::units::Quantity quantity,
                                 double value,
                                 double bottom,
                                 double top) {
        auto* edit = new gt::ui::UnitValueWidget(quantity, dialog);
        edit->setRange(bottom, top);
        edit->setDecimals(6);
        edit->setSiValue(value, QString());
        edit->setFixedWidth(gt::ui::dp(170));
        return edit;
    };

    contactElementModeCombo_ = new QComboBox(dialog);
    contactElementModeCombo_->addItem(QCoreApplication::translate("CGCS", "排斥（靠近顶开）"), QStringLiteral("repulsion"));
    contactElementModeCombo_->addItem(QCoreApplication::translate("CGCS", "吸附（靠近吸紧）"), QStringLiteral("adhesion"));
    contactElementDistanceEdit_ =
        makeUnitEdit(gt::units::Quantity::Length, 0.1, 0.0, 1.0e12);
    contactElementStiffnessEdit_ =
        makeUnitEdit(gt::units::Quantity::LineStiffness, 1.0e5, 0.0, 1.0e18);
    contactElementDampingRatioSpin_ = new QDoubleSpinBox(dialog);
    contactElementDampingRatioSpin_->setRange(0.0, 5.0);
    contactElementDampingRatioSpin_->setDecimals(4);
    contactElementDampingRatioSpin_->setSingleStep(0.05);
    contactElementDampingRatioSpin_->setValue(0.0);
    contactElementDampingRatioSpin_->setFixedWidth(gt::ui::dp(170));
    contactElementDampingRatioSpin_->setToolTip(
        QCoreApplication::translate("CGCS", "仅用于动力分析；按接触有效质量自动换算 c=2ζ√(k·m_eff)。吸附接触不施加单边法向阻尼。"));
    contactElementActivationEdit_ =
        makeUnitEdit(gt::units::Quantity::Length, 0.0, -1.0e12, 1.0e12);
    contactElementSmoothEdit_ =
        makeUnitEdit(gt::units::Quantity::Length, 1.0e-3, 1.0e-12, 1.0e12);
    formLayout->addRow(QCoreApplication::translate("CGCS", "类型"), contactElementModeCombo_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "接触距离"), contactElementDistanceEdit_);
    formLayout->addRow(gt::ui::zhText(QStringLiteral("Stiffness")), contactElementStiffnessEdit_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "法向阻尼比 ζ"), contactElementDampingRatioSpin_);
    formLayout->addRow(gt::ui::zhText(QStringLiteral("Activation distance")), contactElementActivationEdit_);
    formLayout->addRow(gt::ui::zhText(QStringLiteral("Smooth width")), contactElementSmoothEdit_);
    rootLayout->addLayout(formLayout);

    contactElementPreviewLabel_ = new QLabel(dialog);
    contactElementPreviewLabel_->setMinimumSize(gt::ui::dps(280, 170));
    contactElementPreviewLabel_->setFrameShape(QFrame::NoFrame);
    rootLayout->addWidget(contactElementPreviewLabel_);

    // 手动改过接触距离后，选点联动不再自动覆盖它。
    connect(contactElementDistanceEdit_, &gt::ui::UnitValueWidget::valueChanged, this, [this]() {
        if (!contactElementUpdatingDistance_) {
            contactElementDistanceEdited_ = true;
        }
    });
    connect(contactElementModeCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            [this](int index) {
                if (contactElementDampingRatioSpin_ != nullptr) {
                    contactElementDampingRatioSpin_->setEnabled(index == 0);
                }
                updateContactElementPreview();
            });
    for (gt::ui::UnitValueWidget* edit : {contactElementDistanceEdit_.data(),
                                          contactElementStiffnessEdit_.data(),
                                          contactElementActivationEdit_.data(),
                                          contactElementSmoothEdit_.data()}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, [this]() {
            updateContactElementPreview();
        });
    }

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dialog);
    contactElementOkButton_ = buttonBox->button(QDialogButtonBox::Ok);
    if (contactElementOkButton_ != nullptr) {
        contactElementOkButton_->setEnabled(false);
    }
    rootLayout->addWidget(buttonBox);
    connect(buttonBox, &QDialogButtonBox::accepted, this, [this]() {
        acceptContactElementDialog();
    });
    connect(buttonBox, &QDialogButtonBox::rejected, dialog, &QDialog::close);
    connect(dialog, &QObject::destroyed, this, [this]() {
        clearContactElementDialogState();
    });

    gt::ui::UiScale::instance().applyToWidgetTree(dialog);
    gt::ui::localizeWidgetTree(dialog);
    dialog->setFixedWidth(gt::ui::dp(330));
    gt::ui::placeDialogTopRight(dialog, this);
    dialog->show();

    applyDialogState(editElement, editContactElementId);
    startContactElementSubnodePick();
}

void MainWindow::updateContactElementDialogSelection(const QVector<int>& preferredSubnodeIds) {
    if (contactElementDialog_ == nullptr) {
        return;
    }

    QVector<int> selectedSubnodes;
    const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
        if (selectedSubnodes.size() >= 2 || subnodeId <= 0
            || guiModel_.findSubnode(subnodeId) == nullptr
            || !guiModel_.isInteractiveSubnode(subnodeId)
            || selectedSubnodes.contains(subnodeId)) {
            return;
        }
        selectedSubnodes.push_back(subnodeId);
    };

    for (int subnodeId : preferredSubnodeIds) {
        appendValidSubnode(subnodeId);
    }
    if (selectedSubnodes.isEmpty()) {
        for (int subnodeId : selectedSubnodeIds_) {
            appendValidSubnode(subnodeId);
        }
        for (int subnodeId : selectedTreeSubnodeIds()) {
            appendValidSubnode(subnodeId);
        }
    }
    if (selectedSubnodes.isEmpty() && !contactElementDialogSubnodeIds_.isEmpty()) {
        selectedSubnodes = contactElementDialogSubnodeIds_;
    }
    while (selectedSubnodes.size() > 2) {
        selectedSubnodes.removeFirst();
    }
    contactElementDialogSubnodeIds_ = selectedSubnodes;

    double currentDistance = 0.0;
    if (selectedSubnodes.size() == 2) {
        const gt::model::Subnode* a = guiModel_.findSubnode(selectedSubnodes[0]);
        const gt::model::Subnode* b = guiModel_.findSubnode(selectedSubnodes[1]);
        if (a != nullptr && b != nullptr) {
            currentDistance = (b->preciseLocalCoord - a->preciseLocalCoord).norm();
        }
    }

    if (contactElementInfoLabel_ != nullptr) {
        if (selectedSubnodes.isEmpty()) {
            contactElementInfoLabel_->setText(
                QCoreApplication::translate("CGCS", "请在绘图区点选两个节点，作为接触单元的两个端点。"));
        } else if (selectedSubnodes.size() == 1) {
            contactElementInfoLabel_->setText(
                QCoreApplication::translate("CGCS", "已选择 1 个端点：%1。请继续点选另一个端点。").arg(selectedSubnodes.front()));
        } else {
            contactElementInfoLabel_->setText(
                QCoreApplication::translate("CGCS", "节点 %1 ↔ 节点 %2 | 当前间距 %3 m")
                    .arg(selectedSubnodes[0])
                    .arg(selectedSubnodes[1])
                    .arg(currentDistance, 0, 'g', 6));
        }
    }

    if (selectedSubnodes.size() == 2 && currentDistance > 0.0
        && !contactElementDistanceEdited_ && contactElementDistanceEdit_ != nullptr) {
        contactElementUpdatingDistance_ = true;
        contactElementDistanceEdit_->setSiValue(0.5 * currentDistance, QString());
        contactElementUpdatingDistance_ = false;
    }

    if (viewport_ != nullptr) {
        QVector<SceneViewportWidget::PreviewMarker> markers;
        QVector<SceneViewportWidget::PreviewSegment> segments;
        markers.reserve(selectedSubnodes.size());
        for (int idx = 0; idx < selectedSubnodes.size(); ++idx) {
            SceneViewportWidget::PreviewMarker marker;
            marker.subnodeId = selectedSubnodes[idx];
            marker.label = QString::number(idx + 1);
            marker.color = QColor(255, 138, 40);
            markers.push_back(marker);
        }
        if (selectedSubnodes.size() == 2) {
            SceneViewportWidget::PreviewSegment segment;
            segment.startSubnodeId = selectedSubnodes[0];
            segment.endSubnodeId = selectedSubnodes[1];
            segment.color = QColor(255, 138, 40);
            segment.style = Qt::DashLine;
            segments.push_back(segment);
        }
        viewport_->setConstraintPreview(markers, segments);
        setEndpointPickGuide(viewport_, selectedSubnodes);
    }

    if (contactElementOkButton_ != nullptr) {
        contactElementOkButton_->setEnabled(selectedSubnodes.size() == 2);
    }
    updateContactElementPreview();
}

void MainWindow::addContactElementPickedSubnode(int subnodeId) {
    if (contactElementDialog_ == nullptr) {
        return;
    }
    if (subnodeId <= 0 || guiModel_.findSubnode(subnodeId) == nullptr
        || !guiModel_.isInteractiveSubnode(subnodeId)) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "接触单元：请点选有效节点作为端点。"));
        return;
    }

    QVector<int> selectedSubnodes = contactElementDialogSubnodeIds_;
    selectedSubnodes.removeAll(subnodeId);
    selectedSubnodes.push_back(subnodeId);
    while (selectedSubnodes.size() > 2) {
        selectedSubnodes.removeFirst();
    }
    updateContactElementDialogSelection(selectedSubnodes);

    if (viewport_ != nullptr) {
        viewport_->beginSubnodePick(QStringLiteral("接触单元：连续点选两个节点作为端点，Esc 结束点选。"));
        setEndpointPickGuide(viewport_, contactElementDialogSubnodeIds_);
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "接触单元：已选择 %1 / 2 个端点。").arg(contactElementDialogSubnodeIds_.size()));
}

void MainWindow::startContactElementSubnodePick() {
    if (viewport_ == nullptr || contactElementDialog_ == nullptr) {
        return;
    }
    if (!contactElementSubnodePickConnection_) {
        contactElementSubnodePickConnection_ =
            connect(viewport_, &SceneViewportWidget::subnodePicked, this, [this](int subnodeId) {
                addContactElementPickedSubnode(subnodeId);
            });
    }
    viewport_->beginSubnodePick(QStringLiteral("接触单元：连续点选两个节点作为端点，Esc 结束点选。"));
    setEndpointPickGuide(viewport_, contactElementDialogSubnodeIds_);
    if (viewportToolGroup_ != nullptr) {
        for (QAbstractButton* button : viewportToolGroup_->buttons()) {
            if (button != nullptr && button->property("viewportTool").toString() == QStringLiteral("Sel")) {
                button->setChecked(true);
                break;
            }
        }
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "接触单元：请在绘图区点选两个节点。"));
}

void MainWindow::clearContactElementDialogState() {
    if (contactElementSubnodePickConnection_) {
        disconnect(contactElementSubnodePickConnection_);
        contactElementSubnodePickConnection_ = QMetaObject::Connection();
    }
    if (viewport_ != nullptr) {
        viewport_->setConstraintPreview({}, {});
    }
    contactElementDialog_.clear();
    contactElementInfoLabel_.clear();
    contactElementModeCombo_.clear();
    contactElementDistanceEdit_.clear();
    contactElementStiffnessEdit_.clear();
    contactElementDampingRatioSpin_.clear();
    contactElementActivationEdit_.clear();
    contactElementSmoothEdit_.clear();
    contactElementPreviewLabel_.clear();
    contactElementOkButton_.clear();
    contactElementDialogSubnodeIds_.clear();
    contactElementDistanceEdited_ = false;
    contactElementUpdatingDistance_ = false;
    editingContactElementId_ = 0;
}

void MainWindow::updateContactElementPreview() {
    if (contactElementPreviewLabel_ == nullptr) {
        return;
    }
    auto readEdit = [](gt::ui::UnitValueWidget* edit, double fallback) {
        if (edit == nullptr) {
            return fallback;
        }
        const double value = edit->siValue();
        return std::isfinite(value) ? value : fallback;
    };
    {
        const double contactDist = std::max(0.0, readEdit(contactElementDistanceEdit_, 0.1));
        const double stiffness = std::max(0.0, readEdit(contactElementStiffnessEdit_, 1.0e5));
        const double activation = readEdit(contactElementActivationEdit_, 0.0);
        const double smooth = std::max(1.0e-12, readEdit(contactElementSmoothEdit_, 1.0e-3));
        const double modeSign =
            contactElementModeCombo_ != nullptr && contactElementModeCombo_->currentIndex() == 1
                ? -1.0
                : 1.0;
        QImage image(gt::ui::dps(280, 170), QImage::Format_ARGB32_Premultiplied);
        image.fill(contactElementPreviewLabel_->palette().color(QPalette::Window));
        QPainter painter(&image);
        painter.setRenderHint(QPainter::Antialiasing, true);

        QFont font = painter.font();
        font.setFamily(QStringLiteral("Microsoft YaHei"));
        font.setPointSizeF(8.0 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(font);

        const QRectF plotRect(gt::ui::dp(58), gt::ui::dp(16), gt::ui::dp(190), gt::ui::dp(104));
        painter.setPen(QPen(QColor(90, 104, 118), 1));
        painter.drawRect(plotRect);
        const double threshold = contactDist + activation;
        const double span = std::max({6.0 * smooth, 0.4 * std::abs(threshold), 1.0e-6});
        const double xMin = std::max(0.0, threshold - span);
        const double xMax = std::max(xMin + 1.0e-9, threshold + 0.35 * span);
        auto forceAtDistance = [=](double distance) {
            const double a = threshold - distance;
            const double root = std::sqrt(a * a + smooth * smooth);
            const double p = 0.5 * (a + root);
            const double dp = 0.5 * (1.0 + a / root);
            return modeSign * stiffness * p * dp;
        };
        double fMax = 0.0;
        double fMin = 0.0;
        for (int idx = 0; idx < 160; ++idx) {
            const double t = static_cast<double>(idx) / 159.0;
            const double sample = forceAtDistance(xMin + (xMax - xMin) * t);
            fMax = std::max(fMax, sample);
            fMin = std::min(fMin, sample);
        }
        if (fMax - fMin < 1.0) {
            fMax = fMin + 1.0;
        }

        auto formatAxisValue = [](double value) {
            const double absValue = std::abs(value);
            return QString::number(value, absValue >= 1.0e4 || (absValue > 0.0 && absValue < 1.0e-3) ? 'e' : 'g', 3);
        };

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1, Qt::DashLine));
        for (int tick = 1; tick <= 3; ++tick) {
            const double ratio = static_cast<double>(tick) / 4.0;
            const double x = plotRect.left() + ratio * plotRect.width();
            painter.drawLine(QPointF(x, plotRect.top()), QPointF(x, plotRect.bottom()));
            const double y = plotRect.bottom() - ratio * plotRect.height();
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        painter.setPen(QPen(QColor(138, 151, 164), 1));
        for (int tick = 0; tick <= 4; ++tick) {
            const double ratio = static_cast<double>(tick) / 4.0;
            const double x = plotRect.left() + ratio * plotRect.width();
            const double distanceValue = xMin + (xMax - xMin) * ratio;
            painter.drawLine(QPointF(x, plotRect.bottom()), QPointF(x, plotRect.bottom() + gt::ui::dp(4)));
            painter.drawText(QRectF(x - gt::ui::dp(26),
                                    plotRect.bottom() + gt::ui::dp(6),
                                    gt::ui::dp(52),
                                    gt::ui::dp(16)),
                             Qt::AlignCenter,
                             formatAxisValue(distanceValue));

            const double y = plotRect.bottom() - ratio * plotRect.height();
            const double forceValue = fMin + (fMax - fMin) * ratio;
            painter.drawLine(QPointF(plotRect.left() - gt::ui::dp(4), y), QPointF(plotRect.left(), y));
            painter.drawText(QRectF(gt::ui::dp(2),
                                    y - gt::ui::dp(8),
                                    gt::ui::dp(50),
                                    gt::ui::dp(16)),
                             Qt::AlignRight | Qt::AlignVCenter,
                             formatAxisValue(forceValue));
        }

        QPainterPath path;
        for (int idx = 0; idx < 160; ++idx) {
            const double t = static_cast<double>(idx) / 159.0;
            const double distance = xMin + (xMax - xMin) * t;
            const double force = forceAtDistance(distance);
            const QPointF point(plotRect.left() + t * plotRect.width(),
                                plotRect.bottom()
                                    - std::clamp((force - fMin) / (fMax - fMin), 0.0, 1.0)
                                          * plotRect.height());
            if (idx == 0) {
                path.moveTo(point);
            } else {
                path.lineTo(point);
            }
        }
        painter.setPen(QPen(QColor(75, 131, 240), 2));
        painter.drawPath(path);
        const double thresholdT = (threshold - xMin) / (xMax - xMin);
        const double thresholdX = plotRect.left() + std::clamp(thresholdT, 0.0, 1.0) * plotRect.width();
        painter.setPen(QPen(QColor(240, 152, 92), 1, Qt::DashLine));
        painter.drawLine(QPointF(thresholdX, plotRect.top()), QPointF(thresholdX, plotRect.bottom()));
        if (fMin < 0.0 && fMax > 0.0) {
            const double zeroY =
                plotRect.bottom() - (0.0 - fMin) / (fMax - fMin) * plotRect.height();
            painter.setPen(QPen(QColor(138, 151, 164), 1));
            painter.drawLine(QPointF(plotRect.left(), zeroY), QPointF(plotRect.right(), zeroY));
        }

        painter.setPen(QColor(201, 211, 220));
        font.setPointSizeF(8.5 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(font);
        painter.drawText(QRectF(plotRect.left(),
                                plotRect.bottom() + gt::ui::dp(30),
                                plotRect.width(),
                                gt::ui::dp(18)),
                         Qt::AlignCenter,
                         QCoreApplication::translate("CGCS", "两点间距 d"));
        painter.save();
        painter.translate(gt::ui::dp(12), plotRect.center().y());
        painter.rotate(-90.0);
        painter.drawText(QRectF(-gt::ui::dp(45), -gt::ui::dp(9), gt::ui::dp(90), gt::ui::dp(18)),
                         Qt::AlignCenter,
                         QStringLiteral("force"));
        painter.restore();
        contactElementPreviewLabel_->setPixmap(QPixmap::fromImage(image));
    }
}

void MainWindow::acceptContactElementDialog() {
    if (contactElementDialog_ == nullptr) {
        return;
    }

    updateContactElementDialogSelection(contactElementDialogSubnodeIds_);
    if (contactElementDialogSubnodeIds_.size() != 2) {
        QMessageBox::information(contactElementDialog_,
                                 QCoreApplication::translate("CGCS", "接触单元"),
                                 QCoreApplication::translate("CGCS", "请先点选两个节点作为接触单元端点。"));
        return;
    }
    const int subnodeA = contactElementDialogSubnodeIds_[0];
    const int subnodeB = contactElementDialogSubnodeIds_[1];

    auto readEdit = [](gt::ui::UnitValueWidget* edit, double fallback) {
        if (edit == nullptr) {
            return fallback;
        }
        const double value = edit->siValue();
        return std::isfinite(value) ? value : fallback;
    };
    const double contactDist = std::max(0.0, readEdit(contactElementDistanceEdit_, 0.1));
    const double stiffness = readEdit(contactElementStiffnessEdit_, 1.0e5);
    const double dampingRatio = contactElementDampingRatioSpin_ != nullptr
                                    ? contactElementDampingRatioSpin_->value()
                                    : 0.0;
    const double activation = readEdit(contactElementActivationEdit_, 0.0);
    const double smooth = std::max(1.0e-12, readEdit(contactElementSmoothEdit_, 1.0e-3));
    if (!(stiffness > 0.0)) {
        QMessageBox::warning(contactElementDialog_,
                             QCoreApplication::translate("CGCS", "接触单元"),
                             QCoreApplication::translate("CGCS", "接触刚度必须为正。"));
        return;
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("接触单元"))) {
        return;
    }

    const QString contactMode =
        contactElementModeCombo_ != nullptr && contactElementModeCombo_->currentIndex() == 1
            ? QStringLiteral("adhesion")
            : QStringLiteral("repulsion");

    if (editingContactElementId_ > 0) {
        QString errorMessage;
        if (!guiModel_.updateContactElement(editingContactElementId_,
                                            subnodeA,
                                            subnodeB,
                                            stiffness,
                                            contactDist,
                                            activation,
                                            smooth,
                                            dampingRatio,
                                            contactMode,
                                            &errorMessage)) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(contactElementDialog_,
                                 QCoreApplication::translate("CGCS", "接触单元"),
                                 errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "接触单元更新失败。") : errorMessage);
            return;
        }
        const int editedId = editingContactElementId_;
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        setStatusOverrideText(QCoreApplication::translate("CGCS", "接触单元 %1 已更新 | 节点 %2 ↔ %3 | 接触距离 %4 | k %5")
                                  .arg(editedId)
                                  .arg(subnodeA)
                                  .arg(subnodeB)
                                  .arg(contactDist, 0, 'g', 6)
                                  .arg(stiffness, 0, 'g', 6));
        if (contactElementDialog_ != nullptr) {
            contactElementDialog_->close();
        }
        return;
    }

    int contactCount = 0;
    for (const gt::model::Element& element : guiModel_.elements()) {
        if (gt::model::isContactElement(element)) {
            ++contactCount;
        }
    }
    QString errorMessage;
    const int elementId = guiModel_.addContactElement(QCoreApplication::translate("CGCS", "接触单元 %1").arg(contactCount + 1),
                                                      subnodeA,
                                                      subnodeB,
                                                      stiffness,
                                                      contactDist,
                                                      activation,
                                                      smooth,
                                                      dampingRatio,
                                                      contactMode,
                                                      &errorMessage);
    if (elementId <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(contactElementDialog_,
                             QCoreApplication::translate("CGCS", "接触单元"),
                             errorMessage.isEmpty() ? QCoreApplication::translate("CGCS", "接触单元创建失败。") : errorMessage);
        return;
    }

    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    markProjectDirty();

    // 连续创建：清空端点继续点选，弹窗保持打开。
    contactElementDialogSubnodeIds_.clear();
    contactElementDistanceEdited_ = false;
    if (viewport_ != nullptr) {
        viewport_->setConstraintPreview({}, {});
        viewport_->beginSubnodePick(QStringLiteral("接触单元：连续点选两个节点作为端点，Esc 结束点选。"));
        setEndpointPickGuide(viewport_, contactElementDialogSubnodeIds_);
    }
    if (contactElementInfoLabel_ != nullptr) {
        contactElementInfoLabel_->setText(QCoreApplication::translate("CGCS", "请继续点选两个节点，创建下一个接触单元。"));
    }
    if (contactElementOkButton_ != nullptr) {
        contactElementOkButton_->setEnabled(false);
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已创建接触单元 %1 | 节点 %2 ↔ %3 | 接触距离 %4 | k %5 | 可继续创建下一个")
                              .arg(elementId)
                              .arg(subnodeA)
                              .arg(subnodeB)
                              .arg(contactDist, 0, 'g', 6)
                              .arg(stiffness, 0, 'g', 6));
}

void MainWindow::handleAddGroundContact() {
    if (!prepareModellingMutation(ModellingMutationImpact::GroundEnvironment,
                                  QStringLiteral("地面支撑"))) {
        return;
    }

    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "地面支撑"));
    dialog.setModal(true);
    auto* rootLayout = new QVBoxLayout(&dialog);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(8));
    formLayout->setVerticalSpacing(gt::ui::dp(6));

    const gt::model::GroundContactOptions existing = guiModel_.groundContactOptions();
    auto makeUnitEdit = [&dialog](gt::units::Quantity quantity,
                                  double value,
                                  double bottom,
                                  double top,
                                  const QString& preferredUnitId = QString()) {
        auto* edit = new gt::ui::UnitValueWidget(quantity, &dialog);
        edit->setRange(bottom, top);
        edit->setDecimals(6);
        edit->setSiValue(value, preferredUnitId);
        edit->setFixedWidth(gt::ui::dp(170));
        return edit;
    };

    gt::ui::UnitValueWidget* zEdit =
        makeUnitEdit(gt::units::Quantity::Length, existing.groundZ, -1.0e12, 1.0e12);
    gt::ui::UnitValueWidget* stiffnessEdit =
        makeUnitEdit(gt::units::Quantity::LineStiffness, existing.stiffness, 0.0, 1.0e18);
    auto* dampingRatioSpin = new QDoubleSpinBox(&dialog);
    dampingRatioSpin->setRange(0.0, 5.0);
    dampingRatioSpin->setDecimals(4);
    dampingRatioSpin->setSingleStep(0.05);
    dampingRatioSpin->setValue(existing.dampingRatio);
    dampingRatioSpin->setFixedWidth(gt::ui::dp(170));
    dampingRatioSpin->setToolTip(
        QCoreApplication::translate("CGCS", "仅用于动力分析；按接触点有效质量自动换算 c=2ζ√(k·m_eff)。"));
    gt::ui::UnitValueWidget* activationEdit =
        makeUnitEdit(gt::units::Quantity::Length, existing.activationDistance, -1.0e12, 1.0e12);
    gt::ui::UnitValueWidget* smoothEdit =
        makeUnitEdit(gt::units::Quantity::Length, existing.smoothWidth, 1.0e-12, 1.0e12);
    formLayout->addRow(QCoreApplication::translate("CGCS", "地面 z"), zEdit);
    formLayout->addRow(gt::ui::zhText(QStringLiteral("Stiffness")), stiffnessEdit);
    formLayout->addRow(QCoreApplication::translate("CGCS", "法向阻尼比 ζ"), dampingRatioSpin);
    formLayout->addRow(gt::ui::zhText(QStringLiteral("Activation distance")), activationEdit);
    formLayout->addRow(gt::ui::zhText(QStringLiteral("Smooth width")), smoothEdit);
    rootLayout->addLayout(formLayout);

    auto* previewLabel = new QLabel(&dialog);
    previewLabel->setMinimumSize(gt::ui::dps(280, 170));
    previewLabel->setFrameShape(QFrame::NoFrame);
    rootLayout->addWidget(previewLabel);

    auto readEdit = [](gt::ui::UnitValueWidget* edit, double fallback) {
        if (edit == nullptr) {
            return fallback;
        }
        const double value = edit->siValue();
        return std::isfinite(value) ? value : fallback;
    };

    auto updatePreview = [=]() {
        const double stiffness = std::max(0.0, readEdit(stiffnessEdit, existing.stiffness));
        const double activation = readEdit(activationEdit, existing.activationDistance);
        const double smooth = std::max(1.0e-12, readEdit(smoothEdit, existing.smoothWidth));
        QImage image(gt::ui::dps(280, 170), QImage::Format_ARGB32_Premultiplied);
        image.fill(previewLabel->palette().color(QPalette::Window));
        QPainter painter(&image);
        painter.setRenderHint(QPainter::Antialiasing, true);

        QFont font = painter.font();
        font.setFamily(QStringLiteral("Microsoft YaHei"));
        font.setPointSizeF(8.0 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(font);

        const QRectF plotRect(gt::ui::dp(58), gt::ui::dp(16), gt::ui::dp(190), gt::ui::dp(104));
        painter.setPen(QPen(QColor(90, 104, 118), 1));
        painter.drawRect(plotRect);
        const double xMin = activation - 2.0 * smooth;
        const double xMax = activation + 4.0 * smooth;
        auto forceAtGap = [=](double gap) {
            const double a = activation - gap;
            const double root = std::sqrt(a * a + smooth * smooth);
            const double p = 0.5 * (a + root);
            const double dp = 0.5 * (1.0 + a / root);
            return stiffness * p * dp;
        };
        double fMax = 0.0;
        for (int idx = 0; idx < 160; ++idx) {
            const double t = static_cast<double>(idx) / 159.0;
            fMax = std::max(fMax, forceAtGap(xMin + (xMax - xMin) * t));
        }
        fMax = std::max(fMax, 1.0);

        auto formatAxisValue = [](double value) {
            const double absValue = std::abs(value);
            return QString::number(value, absValue >= 1.0e4 || (absValue > 0.0 && absValue < 1.0e-3) ? 'e' : 'g', 3);
        };

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1, Qt::DashLine));
        for (int tick = 1; tick <= 3; ++tick) {
            const double ratio = static_cast<double>(tick) / 4.0;
            const double x = plotRect.left() + ratio * plotRect.width();
            painter.drawLine(QPointF(x, plotRect.top()), QPointF(x, plotRect.bottom()));
            const double y = plotRect.bottom() - ratio * plotRect.height();
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        painter.setPen(QPen(QColor(138, 151, 164), 1));
        for (int tick = 0; tick <= 4; ++tick) {
            const double ratio = static_cast<double>(tick) / 4.0;
            const double x = plotRect.left() + ratio * plotRect.width();
            const double gap = xMin + (xMax - xMin) * ratio;
            painter.drawLine(QPointF(x, plotRect.bottom()), QPointF(x, plotRect.bottom() + gt::ui::dp(4)));
            painter.drawText(QRectF(x - gt::ui::dp(26),
                                    plotRect.bottom() + gt::ui::dp(6),
                                    gt::ui::dp(52),
                                    gt::ui::dp(16)),
                             Qt::AlignCenter,
                             formatAxisValue(gap));

            const double yRatio = ratio;
            const double y = plotRect.bottom() - yRatio * plotRect.height();
            const double forceValue = fMax * yRatio;
            painter.drawLine(QPointF(plotRect.left() - gt::ui::dp(4), y), QPointF(plotRect.left(), y));
            painter.drawText(QRectF(gt::ui::dp(2),
                                    y - gt::ui::dp(8),
                                    gt::ui::dp(50),
                                    gt::ui::dp(16)),
                             Qt::AlignRight | Qt::AlignVCenter,
                             formatAxisValue(forceValue));
        }

        QPainterPath path;
        for (int idx = 0; idx < 160; ++idx) {
            const double t = static_cast<double>(idx) / 159.0;
            const double gap = xMin + (xMax - xMin) * t;
            const double force = forceAtGap(gap);
            const QPointF point(plotRect.left() + t * plotRect.width(),
                                plotRect.bottom() - std::clamp(force / fMax, 0.0, 1.0) * plotRect.height());
            if (idx == 0) {
                path.moveTo(point);
            } else {
                path.lineTo(point);
            }
        }
        painter.setPen(QPen(QColor(75, 131, 240), 2));
        painter.drawPath(path);
        const double activationT = (activation - xMin) / (xMax - xMin);
        const double activationX = plotRect.left() + std::clamp(activationT, 0.0, 1.0) * plotRect.width();
        painter.setPen(QPen(QColor(240, 152, 92), 1, Qt::DashLine));
        painter.drawLine(QPointF(activationX, plotRect.top()), QPointF(activationX, plotRect.bottom()));

        painter.setPen(QColor(201, 211, 220));
        font.setPointSizeF(8.5 * gt::ui::UiScale::instance().fontScale());
        painter.setFont(font);
        painter.drawText(QRectF(plotRect.left(),
                                plotRect.bottom() + gt::ui::dp(30),
                                plotRect.width(),
                                gt::ui::dp(18)),
                         Qt::AlignCenter,
                         QStringLiteral("z - z_ground"));
        painter.save();
        painter.translate(gt::ui::dp(12), plotRect.center().y());
        painter.rotate(-90.0);
        painter.drawText(QRectF(-gt::ui::dp(45), -gt::ui::dp(9), gt::ui::dp(90), gt::ui::dp(18)),
                         Qt::AlignCenter,
                         QStringLiteral("force"));
        painter.restore();
        previewLabel->setPixmap(QPixmap::fromImage(image));
    };

    for (gt::ui::UnitValueWidget* edit : {zEdit, stiffnessEdit, activationEdit, smoothEdit}) {
        QObject::connect(edit, &gt::ui::UnitValueWidget::valueChanged, &dialog, updatePreview);
    }
    updatePreview();

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    rootLayout->addWidget(buttonBox);
    QObject::connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);

    gt::ui::UiScale::instance().applyToWidgetTree(&dialog);
    gt::ui::localizeWidgetTree(&dialog);
    dialog.setFixedWidth(gt::ui::dp(330));
    gt::ui::placeDialogTopRight(&dialog, this);
    if (dialog.exec() != QDialog::Accepted) {
        discardLatestModellingUndoSnapshot();
        return;
    }

    gt::model::GroundContactOptions options;
    options.enabled = true;
    options.groundZ = readEdit(zEdit, existing.groundZ);
    options.stiffness = std::max(0.0, readEdit(stiffnessEdit, existing.stiffness));
    options.dampingRatio = dampingRatioSpin->value();
    options.activationDistance = readEdit(activationEdit, existing.activationDistance);
    options.smoothWidth = std::max(1.0e-12, readEdit(smoothEdit, existing.smoothWidth));
    options.planeSize = existing.planeSize;
    guiModel_.setGroundContactOptions(options);
    for (gt::analysis::AnalysisTask& analysisTask : analysisTaskState_.tasks) {
        analysisTask.resultModel.setGroundContactOptions(options, false);
        analysisTask.staticResult.referenceModel.setGroundContactOptions(options, false);
        analysisTask.drivenResult.baseModel.setGroundContactOptions(options, false);
    }
    clearAnalysisPreviewCache();
    refreshSceneModelBindings();
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "地面支撑已启用 | z %1 | k %2")
                              .arg(options.groundZ, 0, 'g', 6)
                              .arg(options.stiffness, 0, 'g', 6));
}

void MainWindow::handleAddSuperElement() {
    openSuperElementDialog(0);
}

namespace {
struct BeamDialogResult {
    QString name;
    int startSubnodeId = 0;
    int endSubnodeId = 0;
    double elasticModulus = 2.06e11;
    double area = 1.0e-4;
    double inertiaY = 1.0e-8;
    double inertiaZ = 1.0e-8;
    double torsionConstant = 1.0e-8;
    double density = 0.0;
    double poissonRatio = 0.3;
    double sectionRotationDeg = 0.0;
    QString sectionLibraryKind;
    QString sectionName;
    QJsonObject sectionParameters;
    bool enabled = true;
};

gt::math::Vector3 beamDefaultLocalYHint(const gt::math::Vector3& start,
                                        const gt::math::Vector3& end) {
    gt::math::Vector3 ex = end - start;
    if (ex.norm() <= 1.0e-12) {
        return gt::math::Vector3(0.0, 0.0, 1.0);
    }
    ex.normalize();
    gt::math::Vector3 reference(0.0, 0.0, 1.0);
    if (std::abs(ex.dot(reference)) > 0.92) {
        reference = gt::math::Vector3(0.0, 1.0, 0.0);
    }
    gt::math::Vector3 ey = reference - ex * reference.dot(ex);
    if (ey.norm() <= 1.0e-12) {
        return gt::math::Vector3(0.0, 0.0, 1.0);
    }
    return ey.normalized();
}

gt::math::Vector3 rotateVectorAroundAxis(const gt::math::Vector3& vector,
                                         const gt::math::Vector3& axis,
                                         double angleRadians) {
    gt::math::Vector3 ex = axis;
    if (ex.norm() <= 1.0e-12) {
        return vector;
    }
    ex.normalize();
    const double c = std::cos(angleRadians);
    const double s = std::sin(angleRadians);
    return vector * c + ex.cross(vector) * s + ex * (ex.dot(vector)) * (1.0 - c);
}

gt::math::Vector3 beamLocalYHintFromRotation(const gt::math::Vector3& start,
                                             const gt::math::Vector3& end,
                                             double angleDeg) {
    const gt::math::Vector3 base = beamDefaultLocalYHint(start, end);
    return rotateVectorAroundAxis(base, end - start, angleDeg * 3.14159265358979323846 / 180.0).normalized();
}

double beamRotationFromLocalYHint(const gt::math::Vector3& start,
                                  const gt::math::Vector3& end,
                                  const gt::math::Vector3& localYHint) {
    gt::math::Vector3 ex = end - start;
    if (ex.norm() <= 1.0e-12) {
        return 0.0;
    }
    ex.normalize();
    const gt::math::Vector3 base = beamDefaultLocalYHint(start, end);
    gt::math::Vector3 hint = localYHint - ex * localYHint.dot(ex);
    if (hint.norm() <= 1.0e-12 || base.norm() <= 1.0e-12) {
        return 0.0;
    }
    hint.normalize();
    const double sinValue = ex.dot(base.cross(hint));
    const double cosValue = std::clamp(base.dot(hint), -1.0, 1.0);
    return std::atan2(sinValue, cosValue) * 180.0 / 3.14159265358979323846;
}

QLineEdit* makeNumericEdit(QWidget* parent, double value) {
    auto* edit = new QLineEdit(QString::number(value, 'g', 12), parent);
    edit->setValidator(new QDoubleValidator(edit));
    return edit;
}

double numericEditValue(const QLineEdit* edit, double fallback) {
    if (edit == nullptr) {
        return fallback;
    }
    bool ok = false;
    const double value = edit->text().trimmed().toDouble(&ok);
    return ok && std::isfinite(value) ? value : fallback;
}

gt::ui::UnitValueWidget* makeUnitValueEdit(QWidget* parent,
                                           gt::units::Quantity quantity,
                                           double value,
                                           const QString& preferredUnitId) {
    auto* edit = new gt::ui::UnitValueWidget(quantity, parent);
    edit->setRange(-1.0e18, 1.0e18);
    edit->setDecimals(6);
    edit->setSiValue(value, preferredUnitId);
    return edit;
}

double unitEditValue(const gt::ui::UnitValueWidget* edit, double fallback) {
    if (edit == nullptr) {
        return fallback;
    }
    const double value = edit->siValue();
    return std::isfinite(value) ? value : fallback;
}

bool isValidBeamEndpointSubnode(const gt::model::GuiModel& guiModel, int subnodeId) {
    if (subnodeId <= 0 || guiModel.findSubnode(subnodeId) == nullptr || !guiModel.isInteractiveSubnode(subnodeId)) {
        return false;
    }
    const int ownerId = guiModel.ownerNodeIdForSubnode(subnodeId);
    const gt::model::GeneralizedNode* owner = guiModel.findGeneralizedNode(ownerId);
    if (owner == nullptr) {
        return false;
    }
    if (owner->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0) {
        return owner->subnodes.size() == 1
               && owner->subnodes.front().id == subnodeId;
    }
    return std::find_if(owner->subnodes.begin(),
                        owner->subnodes.end(),
                        [subnodeId](const gt::model::Subnode& subnode) {
                            return subnode.id == subnodeId;
                        }) != owner->subnodes.end();
}
} // namespace

void MainWindow::handleAddBeamElement() {
    openBeamElementDialog(0);
}

QVector<int> MainWindow::currentValidBeamEndpointSelection() const {
    QVector<int> selectedSubnodes;
    const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
        if (selectedSubnodes.size() >= 2 || !isValidBeamEndpointSubnode(guiModel_, subnodeId)
            || selectedSubnodes.contains(subnodeId)) {
            return;
        }
        selectedSubnodes.push_back(subnodeId);
    };
    for (int subnodeId : selectedSubnodeIds_) {
        appendValidSubnode(subnodeId);
    }
    if (selectedSubnodes.size() >= 2) {
        return selectedSubnodes;
    }
    for (int subnodeId : selectedTreeSubnodeIds()) {
        appendValidSubnode(subnodeId);
        if (selectedSubnodes.size() >= 2) {
            break;
        }
    }
    return selectedSubnodes;
}

void MainWindow::openBeamElementDialog(int editBeamElementId) {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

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

    const gt::model::BeamElement* editBeam =
        editBeamElementId > 0 ? guiModel_.findBeamElement(editBeamElementId) : nullptr;
    if (editBeamElementId > 0 && editBeam == nullptr) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "梁单元"), QCoreApplication::translate("CGCS", "选中的梁单元不存在，无法编辑。"));
        return;
    }

    BeamDialogResult initial;
    QVector<int> endpoints;
    if (editBeam != nullptr) {
        initial.name = editBeam->name;
        initial.startSubnodeId = editBeam->startSubnodeId;
        initial.endSubnodeId = editBeam->endSubnodeId;
        initial.elasticModulus = editBeam->elasticModulus;
        initial.area = editBeam->area;
        initial.inertiaY = editBeam->inertiaY;
        initial.inertiaZ = editBeam->inertiaZ;
        initial.torsionConstant = editBeam->torsionConstant;
        initial.density = editBeam->density;
        initial.poissonRatio = editBeam->poissonRatio;
        initial.sectionRotationDeg = beamRotationFromLocalYHint(editBeam->referenceStart,
                                                                editBeam->referenceEnd,
                                                                editBeam->localYHint);
        initial.sectionLibraryKind = editBeam->sectionLibraryKind;
        initial.sectionName = editBeam->sectionName;
        initial.sectionParameters = editBeam->sectionParameters;
        endpoints = {editBeam->startSubnodeId, editBeam->endSubnodeId};
    } else {
        initial.name = QCoreApplication::translate("CGCS", "梁单元 %1").arg(guiModel_.beamElements().size() + 1);
        endpoints = currentValidBeamEndpointSelection();
        if (endpoints.size() < 2) {
            const auto preferred = preferredElementSubnodes();
            if (preferred.first > 0
                && preferred.second > 0
                && preferred.first != preferred.second
                && isValidBeamEndpointSubnode(guiModel_, preferred.first)
                && isValidBeamEndpointSubnode(guiModel_, preferred.second)) {
                endpoints = {preferred.first, preferred.second};
            }
        }
        if (endpoints.size() >= 2) {
            initial.startSubnodeId = endpoints[0];
            initial.endSubnodeId = endpoints[1];
        }
    }

    const auto applyDialogState = [this](const BeamDialogResult& state,
                                         const QVector<int>& selectedEndpoints,
                                         int editId) {
        editingBeamElementId_ = editId;
        if (beamElementDialog_ != nullptr) {
            beamElementDialog_->setWindowTitle(editId > 0 ? QCoreApplication::translate("CGCS", "编辑梁单元")
                                                          : QCoreApplication::translate("CGCS", "创建梁单元"));
        }
        if (beamElementNameEdit_ != nullptr) {
            beamElementNameEdit_->setText(state.name);
        }
        if (beamElementElasticModulusEdit_ != nullptr) {
            beamElementElasticModulusEdit_->setSiValue(state.elasticModulus, QStringLiteral("GPa"));
        }
        if (beamElementAreaEdit_ != nullptr) {
            beamElementAreaEdit_->setSiValue(state.area, QStringLiteral("mm2"));
        }
        if (beamElementInertiaYEdit_ != nullptr) {
            beamElementInertiaYEdit_->setSiValue(state.inertiaY, QStringLiteral("mm4"));
        }
        if (beamElementInertiaZEdit_ != nullptr) {
            beamElementInertiaZEdit_->setSiValue(state.inertiaZ, QStringLiteral("mm4"));
        }
        if (beamElementTorsionEdit_ != nullptr) {
            beamElementTorsionEdit_->setSiValue(state.torsionConstant, QStringLiteral("mm4"));
        }
        if (beamElementDensityEdit_ != nullptr) {
            beamElementDensityEdit_->setSiValue(state.density, QStringLiteral("kg/m3"));
        }
        if (beamElementPoissonEdit_ != nullptr) {
            beamElementPoissonEdit_->setText(QString::number(state.poissonRatio, 'g', 12));
        }
        if (beamElementSectionRotationEdit_ != nullptr) {
            beamElementSectionRotationEdit_->setText(QString::number(state.sectionRotationDeg, 'g', 8));
        }
        beamElementSectionLibraryKind_ = state.sectionLibraryKind.trimmed().toLower();
        beamElementSectionName_ = state.sectionName.trimmed();
        beamElementSectionParameters_ = state.sectionParameters;
        if (beamElementSectionLabel_ != nullptr) {
            const QString label = gt::sections::sectionShapeLabel(beamElementSectionLibraryKind_);
        beamElementSectionLabel_->setText(label.isEmpty() ? QCoreApplication::translate("CGCS", "未选择截面") : label);
        }
        updateBeamElementDialogSelection(selectedEndpoints);
    };

    if (beamElementDialog_ != nullptr) {
        applyDialogState(initial, endpoints, editBeam != nullptr ? editBeam->id : 0);
        beamElementDialog_->raise();
        beamElementDialog_->activateWindow();
        startBeamElementSubnodePick();
        return;
    }

    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose, true);
    dialog->setWindowTitle(editBeam != nullptr ? QCoreApplication::translate("CGCS", "编辑梁单元")
                                               : QCoreApplication::translate("CGCS", "创建梁单元"));
    dialog->setModal(false);
    beamElementDialog_ = dialog;

    auto* rootLayout = new QVBoxLayout(dialog);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
    rootLayout->setSpacing(gt::ui::dp(8));

    beamElementInfoLabel_ = new QLabel(dialog);
    beamElementInfoLabel_->setWordWrap(true);
    rootLayout->addWidget(beamElementInfoLabel_);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(8));
    formLayout->setVerticalSpacing(gt::ui::dp(6));
    beamElementNameEdit_ = new QLineEdit(dialog);
    beamElementStartEdit_ = new QLineEdit(dialog);
    beamElementEndEdit_ = new QLineEdit(dialog);
    beamElementElasticModulusEdit_ =
        makeUnitValueEdit(dialog, gt::units::Quantity::ElasticModulus, initial.elasticModulus, QStringLiteral("GPa"));
    beamElementAreaEdit_ =
        makeUnitValueEdit(dialog, gt::units::Quantity::Area, initial.area, QStringLiteral("mm2"));
    beamElementInertiaYEdit_ =
        makeUnitValueEdit(dialog, gt::units::Quantity::Inertia, initial.inertiaY, QStringLiteral("mm4"));
    beamElementInertiaZEdit_ =
        makeUnitValueEdit(dialog, gt::units::Quantity::Inertia, initial.inertiaZ, QStringLiteral("mm4"));
    beamElementTorsionEdit_ =
        makeUnitValueEdit(dialog, gt::units::Quantity::Inertia, initial.torsionConstant, QStringLiteral("mm4"));
    beamElementDensityEdit_ =
        makeUnitValueEdit(dialog, gt::units::Quantity::Density, initial.density, QStringLiteral("kg/m3"));
    beamElementPoissonEdit_ = makeNumericEdit(dialog, initial.poissonRatio);
    beamElementSectionRotationEdit_ = makeNumericEdit(dialog, initial.sectionRotationDeg);
    beamElementStartEdit_->setReadOnly(true);
    beamElementEndEdit_->setReadOnly(true);

    formLayout->addRow(QCoreApplication::translate("CGCS", "名称"), beamElementNameEdit_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "起点子节点"), beamElementStartEdit_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "终点子节点"), beamElementEndEdit_);
    formLayout->addRow(QStringLiteral("E"), beamElementElasticModulusEdit_);
    formLayout->addRow(QStringLiteral("A"), beamElementAreaEdit_);
    formLayout->addRow(QStringLiteral("Iy"), beamElementInertiaYEdit_);
    formLayout->addRow(QStringLiteral("Iz"), beamElementInertiaZEdit_);
    formLayout->addRow(QStringLiteral("J"), beamElementTorsionEdit_);
    formLayout->addRow(QStringLiteral("Density"), beamElementDensityEdit_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "泊松比"), beamElementPoissonEdit_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "截面旋转角(°)"), beamElementSectionRotationEdit_);
    auto* beamSectionRow = new QWidget(dialog);
    auto* beamSectionLayout = new QHBoxLayout(beamSectionRow);
    beamSectionLayout->setContentsMargins(0, 0, 0, 0);
    beamSectionLayout->setSpacing(gt::ui::dp(8));
    beamElementSectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), beamSectionRow);
    beamElementSectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), beamSectionRow);
    beamElementSectionLabel_->setWordWrap(true);
    beamSectionLayout->addWidget(beamElementSectionButton_);
    beamSectionLayout->addWidget(beamElementSectionLabel_, 1);
    formLayout->addRow(QCoreApplication::translate("CGCS", "截面"), beamSectionRow);
    rootLayout->addLayout(formLayout);

    auto* pickButton = new QPushButton(QCoreApplication::translate("CGCS", "点选端点"), dialog);
    QObject::connect(beamElementSectionButton_, &QPushButton::clicked, this, [this]() {
        SectionSelectionDialog::Result initial;
        initial.sectionLibraryKind = beamElementSectionLibraryKind_;
        initial.sectionName = beamElementSectionName_;
        initial.sectionParameters = beamElementSectionParameters_;
        initial.elasticModulus = unitEditValue(beamElementElasticModulusEdit_, 2.06e11);
        initial.area = unitEditValue(beamElementAreaEdit_, 1.0e-4);
        initial.inertiaY = unitEditValue(beamElementInertiaYEdit_, 1.0e-8);
        initial.inertiaZ = unitEditValue(beamElementInertiaZEdit_, 1.0e-8);
        initial.torsionConstant = unitEditValue(beamElementTorsionEdit_, 1.0e-8);
        initial.density = unitEditValue(beamElementDensityEdit_, 0.0);
        initial.poissonRatio = numericEditValue(beamElementPoissonEdit_, 0.3);
        SectionSelectionDialog dialog(initial, beamElementDialog_);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        const SectionSelectionDialog::Result selected = dialog.result();
        beamElementSectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
        beamElementSectionName_ = selected.sectionName.trimmed();
        beamElementSectionParameters_ = selected.sectionParameters;
        beamElementElasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
        beamElementAreaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
        beamElementInertiaYEdit_->setSiValue(selected.inertiaY, QStringLiteral("mm4"));
        beamElementInertiaZEdit_->setSiValue(selected.inertiaZ, QStringLiteral("mm4"));
        beamElementTorsionEdit_->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
        beamElementDensityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
        beamElementPoissonEdit_->setText(QString::number(selected.poissonRatio, 'g', 12));
        const QString label = gt::sections::sectionShapeLabel(beamElementSectionLibraryKind_);
        beamElementSectionLabel_->setText(label.isEmpty() ? QCoreApplication::translate("CGCS", "未选择截面") : label);
    });
    QObject::connect(pickButton, &QPushButton::clicked, this, &MainWindow::startBeamElementSubnodePick);
    rootLayout->addWidget(pickButton, 0, Qt::AlignLeft);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dialog);
    beamElementOkButton_ = buttonBox->button(QDialogButtonBox::Ok);
    QObject::connect(buttonBox, &QDialogButtonBox::accepted, this, &MainWindow::acceptBeamElementDialog);
    QObject::connect(buttonBox, &QDialogButtonBox::rejected, dialog, &QDialog::close);
    QObject::connect(dialog, &QObject::destroyed, this, [this]() {
        if (viewport_ != nullptr && viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) {
            viewport_->endPickMode();
        }
        clearBeamElementDialogState();
    });
    rootLayout->addWidget(buttonBox);

    gt::ui::UiScale::instance().applyToWidgetTree(dialog);
    gt::ui::localizeWidgetTree(dialog);
    dialog->resize(gt::ui::dps(370, 430));
    gt::ui::placeDialogTopRight(dialog, this);

    applyDialogState(initial, endpoints, editBeam != nullptr ? editBeam->id : 0);
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
    startBeamElementSubnodePick();
}

void MainWindow::updateBeamElementDialogSelection(const QVector<int>& preferredSubnodeIds) {
    if (beamElementDialog_ == nullptr) {
        return;
    }

    QVector<int> selectedSubnodes;
    const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
        if (selectedSubnodes.size() >= 2 || !isValidBeamEndpointSubnode(guiModel_, subnodeId)
            || selectedSubnodes.contains(subnodeId)) {
            return;
        }
        selectedSubnodes.push_back(subnodeId);
    };

    for (int subnodeId : preferredSubnodeIds) {
        appendValidSubnode(subnodeId);
    }
    if (selectedSubnodes.isEmpty()) {
        selectedSubnodes = currentValidBeamEndpointSelection();
    }
    if (selectedSubnodes.isEmpty() && !beamElementDialogSubnodeIds_.isEmpty()) {
        selectedSubnodes = beamElementDialogSubnodeIds_;
    }
    while (selectedSubnodes.size() > 2) {
        selectedSubnodes.removeFirst();
    }
    beamElementDialogSubnodeIds_ = selectedSubnodes;

    if (beamElementStartEdit_ != nullptr) {
        beamElementStartEdit_->setText(selectedSubnodes.size() >= 1 ? QString::number(selectedSubnodes[0])
                                                                    : QString());
    }
    if (beamElementEndEdit_ != nullptr) {
        beamElementEndEdit_->setText(selectedSubnodes.size() >= 2 ? QString::number(selectedSubnodes[1])
                                                                  : QString());
    }

    if (viewport_ != nullptr) {
        QVector<SceneViewportWidget::PreviewMarker> markers;
        QVector<SceneViewportWidget::PreviewSegment> segments;
        markers.reserve(selectedSubnodes.size());
        for (int idx = 0; idx < selectedSubnodes.size(); ++idx) {
            SceneViewportWidget::PreviewMarker marker;
            marker.subnodeId = selectedSubnodes[idx];
            marker.label = QString::number(idx + 1);
            marker.color = QColor(244, 126, 255);
            markers.push_back(marker);
        }
        if (selectedSubnodes.size() == 2) {
            SceneViewportWidget::PreviewSegment segment;
            segment.startSubnodeId = selectedSubnodes[0];
            segment.endSubnodeId = selectedSubnodes[1];
            segment.color = QColor(244, 126, 255);
            segment.style = Qt::SolidLine;
            segments.push_back(segment);
        }
        viewport_->setConstraintPreview(markers, segments);
        setEndpointPickGuide(viewport_, selectedSubnodes);
    }

    if (beamElementInfoLabel_ != nullptr) {
        if (selectedSubnodes.isEmpty()) {
            beamElementInfoLabel_->setText(QCoreApplication::translate("CGCS", "请在绘图区点选两个普通单节点，作为梁单元端点。"));
        } else if (selectedSubnodes.size() == 1) {
            beamElementInfoLabel_->setText(
                QCoreApplication::translate("CGCS", "已选择 1 个端点：%1。请继续点选另一个端点。").arg(selectedSubnodes.front()));
        } else {
            beamElementInfoLabel_->setText(QCoreApplication::translate("CGCS", "已选择两个端点：%1 - %2。可以确认创建或编辑梁单元。")
                                               .arg(selectedSubnodes[0])
                                               .arg(selectedSubnodes[1]));
        }
    }
    if (beamElementOkButton_ != nullptr) {
        beamElementOkButton_->setEnabled(selectedSubnodes.size() == 2);
    }
}

void MainWindow::addBeamElementPickedSubnode(int subnodeId) {
    if (beamElementDialog_ == nullptr) {
        return;
    }
    if (!isValidBeamEndpointSubnode(guiModel_, subnodeId)) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "梁单元：只支持点选普通单节点作为端点。"));
        return;
    }

    QVector<int> selectedSubnodes = beamElementDialogSubnodeIds_;
    selectedSubnodes.removeAll(subnodeId);
    selectedSubnodes.push_back(subnodeId);
    while (selectedSubnodes.size() > 2) {
        selectedSubnodes.removeFirst();
    }
    updateBeamElementDialogSelection(selectedSubnodes);

    if (viewport_ != nullptr) {
        viewport_->beginSubnodePick(QCoreApplication::translate("CGCS", "梁单元：连续点选两个普通单节点作为端点，Esc 结束点选。"));
        setEndpointPickGuide(viewport_, beamElementDialogSubnodeIds_);
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "梁单元：已选择 %1 / 2 个端点。").arg(beamElementDialogSubnodeIds_.size()));
}

void MainWindow::startBeamElementSubnodePick() {
    if (viewport_ == nullptr || beamElementDialog_ == nullptr) {
        return;
    }
    if (!beamElementSubnodePickConnection_) {
        beamElementSubnodePickConnection_ =
            connect(viewport_, &SceneViewportWidget::subnodePicked, this, [this](int subnodeId) {
                addBeamElementPickedSubnode(subnodeId);
            });
    }
    viewport_->beginSubnodePick(QCoreApplication::translate("CGCS", "梁单元：连续点选两个普通单节点作为端点，Esc 结束点选。"));
    setEndpointPickGuide(viewport_, beamElementDialogSubnodeIds_);
    if (viewportToolGroup_ != nullptr) {
        for (QAbstractButton* button : viewportToolGroup_->buttons()) {
            if (button != nullptr && button->property("viewportTool").toString() == QStringLiteral("Sel")) {
                button->setChecked(true);
                break;
            }
        }
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "梁单元：请在绘图区点选两个普通单节点。"));
}

void MainWindow::acceptBeamElementDialog() {
    if (beamElementDialog_ == nullptr) {
        return;
    }

    updateBeamElementDialogSelection(beamElementDialogSubnodeIds_);
    if (beamElementDialogSubnodeIds_.size() != 2) {
        QMessageBox::information(beamElementDialog_,
                                 QCoreApplication::translate("CGCS", "梁单元"),
                                 QCoreApplication::translate("CGCS", "请先点选两个普通单节点作为梁单元端点。"));
        return;
    }

    const int startSubnodeId = beamElementDialogSubnodeIds_[0];
    const int endSubnodeId = beamElementDialogSubnodeIds_[1];
    if (startSubnodeId == endSubnodeId
        || !isValidBeamEndpointSubnode(guiModel_, startSubnodeId)
        || !isValidBeamEndpointSubnode(guiModel_, endSubnodeId)) {
        QMessageBox::warning(beamElementDialog_,
                             QCoreApplication::translate("CGCS", "梁单元"),
                             QCoreApplication::translate("CGCS", "梁单元当前仅支持连接两个不同的普通单节点。"));
        return;
    }

    const double elasticModulus = unitEditValue(beamElementElasticModulusEdit_, 2.06e11);
    const double area = unitEditValue(beamElementAreaEdit_, 1.0e-4);
    const double inertiaY = unitEditValue(beamElementInertiaYEdit_, 1.0e-8);
    const double inertiaZ = unitEditValue(beamElementInertiaZEdit_, 1.0e-8);
    const double torsionConstant = unitEditValue(beamElementTorsionEdit_, 1.0e-8);
    const double density = unitEditValue(beamElementDensityEdit_, 0.0);
    const double poissonRatio = numericEditValue(beamElementPoissonEdit_, 0.3);
    const double sectionRotationDeg = numericEditValue(beamElementSectionRotationEdit_, 0.0);
    if (!(elasticModulus > 0.0) || !(area > 0.0) || !(inertiaY > 0.0) || !(inertiaZ > 0.0)
        || !(torsionConstant > 0.0) || density < 0.0 || poissonRatio <= -0.49 || poissonRatio >= 0.49) {
        QMessageBox::warning(beamElementDialog_,
                             QCoreApplication::translate("CGCS", "梁单元"),
                             QCoreApplication::translate("CGCS", "梁参数无效。E、A、Iy、Iz、J 必须为正，ν 需要在 (-0.49, 0.49) 内。"));
        return;
    }

    const int editBeamElementId = editingBeamElementId_;
    const gt::model::BeamElement* existingBeam =
        editBeamElementId > 0 ? guiModel_.findBeamElement(editBeamElementId) : nullptr;
    const bool clearStaleSection =
        existingBeam != nullptr
        && sectionMetadataSame(existingBeam->sectionLibraryKind,
                               existingBeam->sectionName,
                               existingBeam->sectionParameters,
                               beamElementSectionLibraryKind_,
                               beamElementSectionName_,
                               beamElementSectionParameters_)
        && (sectionMaterialValueChanged(existingBeam->elasticModulus, elasticModulus)
            || sectionMaterialValueChanged(existingBeam->area, area)
            || sectionMaterialValueChanged(existingBeam->inertiaY, inertiaY)
            || sectionMaterialValueChanged(existingBeam->inertiaZ, inertiaZ)
            || sectionMaterialValueChanged(existingBeam->torsionConstant, torsionConstant));
    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }

    const QString beamName =
        beamElementNameEdit_ != nullptr && !beamElementNameEdit_->text().trimmed().isEmpty()
            ? beamElementNameEdit_->text().trimmed()
            : (editBeamElementId > 0 ? QCoreApplication::translate("CGCS", "梁单元 %1").arg(editBeamElementId)
                                     : QCoreApplication::translate("CGCS", "梁单元 %1").arg(guiModel_.beamElements().size() + 1));

    const gt::model::Subnode* startSubnode = guiModel_.findSubnode(startSubnodeId);
    const gt::model::Subnode* endSubnode = guiModel_.findSubnode(endSubnodeId);
    const gt::math::Vector3 localYHint =
        (startSubnode != nullptr && endSubnode != nullptr)
            ? beamLocalYHintFromRotation(startSubnode->preciseLocalCoord,
                                         endSubnode->preciseLocalCoord,
                                         sectionRotationDeg)
            : gt::math::Vector3(0.0, 0.0, 1.0);

    int beamId = editBeamElementId;
    bool success = false;
    if (editBeamElementId > 0) {
        success = guiModel_.updateBeamElement(beamId,
                                              beamName,
                                              startSubnodeId,
                                              endSubnodeId,
                                              elasticModulus,
                                              area,
                                              inertiaY,
                                              inertiaZ,
                                              torsionConstant,
                                              density,
                                              poissonRatio,
                                              true,
                                              localYHint);
    } else {
        beamId = guiModel_.addBeamElement(beamName,
                                          startSubnodeId,
                                          endSubnodeId,
                                          elasticModulus,
                                          area,
                                          inertiaY,
                                          inertiaZ,
                                          torsionConstant,
                                          density,
                                          poissonRatio,
                                          true,
                                          localYHint);
        success = beamId > 0;
    }

    if (!success || beamId <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(beamElementDialog_,
                             QCoreApplication::translate("CGCS", "梁单元"),
                             editBeamElementId > 0 ? QCoreApplication::translate("CGCS", "梁单元更新失败。")
                                                   : QCoreApplication::translate("CGCS", "梁单元创建失败。"));
        return;
    }

    guiModel_.setBeamElementSection(beamId,
                                    clearStaleSection ? QString() : beamElementSectionLibraryKind_,
                                    clearStaleSection ? QString() : beamElementSectionName_,
                                    clearStaleSection ? QJsonObject() : beamElementSectionParameters_);

    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    markProjectDirty();
    if (editBeamElementId > 0) {
        if (beamElementDialog_ != nullptr) {
            beamElementDialog_->close();
        }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已创建梁单元：%1。可继续创建下一根。").arg(beamId));
        return;
    }

    beamElementDialogSubnodeIds_.clear();
    if (beamElementStartEdit_ != nullptr) {
        beamElementStartEdit_->clear();
    }
    if (beamElementEndEdit_ != nullptr) {
        beamElementEndEdit_->clear();
    }
    if (viewport_ != nullptr) {
        viewport_->setConstraintPreview({}, {});
        viewport_->beginSubnodePick(QCoreApplication::translate("CGCS", "梁单元：连续点选两个普通单节点作为端点，Esc 结束点选。"));
        setEndpointPickGuide(viewport_, beamElementDialogSubnodeIds_);
    }
    if (beamElementInfoLabel_ != nullptr) {
        beamElementInfoLabel_->setText(QCoreApplication::translate("CGCS", "请继续点选两个普通单节点，创建下一根梁单元。"));
    }
    if (beamElementOkButton_ != nullptr) {
        beamElementOkButton_->setEnabled(false);
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已创建梁单元：%1。可继续创建下一根。").arg(beamId));
}

void MainWindow::clearBeamElementDialogState() {
    if (beamElementSubnodePickConnection_) {
        disconnect(beamElementSubnodePickConnection_);
        beamElementSubnodePickConnection_ = QMetaObject::Connection();
    }
    if (viewport_ != nullptr) {
        viewport_->setConstraintPreview({}, {});
    }
    beamElementDialog_.clear();
    beamElementInfoLabel_.clear();
    beamElementNameEdit_.clear();
    beamElementStartEdit_.clear();
    beamElementEndEdit_.clear();
    beamElementElasticModulusEdit_.clear();
    beamElementAreaEdit_.clear();
    beamElementInertiaYEdit_.clear();
    beamElementInertiaZEdit_.clear();
    beamElementTorsionEdit_.clear();
    beamElementDensityEdit_.clear();
    beamElementPoissonEdit_.clear();
    beamElementSectionRotationEdit_.clear();
    beamElementSectionButton_.clear();
    beamElementSectionLabel_.clear();
    beamElementOkButton_.clear();
    beamElementDialogSubnodeIds_.clear();
    editingBeamElementId_ = 0;
    beamElementSectionLibraryKind_.clear();
    beamElementSectionName_.clear();
    beamElementSectionParameters_ = QJsonObject();
}

void MainWindow::openSuperElementDialog(int editSuperElementId) {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (currentWorkspaceTab_ != ModellingTab) {
        currentWorkspaceTab_ = ModellingTab;
        if (workspaceTabGroup_ != nullptr) {
            if (QAbstractButton* modellingButton = workspaceTabGroup_->button(ModellingTab)) {
                modellingButton->setChecked(true);
            }
        }
        updateWorkspaceUi();
    }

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

    const gt::model::SuperElement* editSuperElement =
        editSuperElementId > 0 ? guiModel_.findSuperElement(editSuperElementId) : nullptr;
    if (editSuperElementId > 0 && editSuperElement == nullptr) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "超级单元"),
                             QCoreApplication::translate("CGCS", "选中的超级单元不存在，无法编辑。"));
        return;
    }

    if (superElementDialog_ != nullptr) {
        editingSuperElementId_ = editSuperElementId;
        if (editSuperElement != nullptr) {
            superElementDialogSubnodeIds_ = QVector<int>(editSuperElement->subnodeIds.begin(),
                                                         editSuperElement->subnodeIds.end());
            superElementDialogDofCount_ = 3 * superElementDialogSubnodeIds_.size();
            if (superElementNameEdit_ != nullptr) {
                superElementNameEdit_->setText(editSuperElement->name);
            }
            if (superElementMatrixEdit_ != nullptr) {
                superElementMatrixEdit_->setPlainText(matrixToPlainText(editSuperElement->stiffnessMatrix));
            }
            updateSuperElementDialogSelection(superElementDialogSubnodeIds_);
        } else {
            updateSuperElementDialogSelection();
        }
        superElementDialog_->raise();
        superElementDialog_->activateWindow();
        startSuperElementSubnodePick();
        return;
    }

    auto* dialog = new QDialog(this);
    dialog->setAttribute(Qt::WA_DeleteOnClose, true);
    dialog->setWindowTitle(editSuperElement != nullptr
                                 ? QCoreApplication::translate("CGCS", "超级单元更新失败，请检查节点选择和刚度矩阵维度。")
                               : QCoreApplication::translate("CGCS", "超级单元"));
    dialog->setModal(false);
    superElementDialog_ = dialog;
    editingSuperElementId_ = editSuperElement != nullptr ? editSuperElement->id : 0;

    auto* rootLayout = new QVBoxLayout(dialog);
    rootLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(8));
    formLayout->setVerticalSpacing(gt::ui::dp(6));
    superElementNameEdit_ = new QLineEdit(dialog);
    superElementNameEdit_->setText(editSuperElement != nullptr
                                       ? editSuperElement->name
                                       : QCoreApplication::translate("CGCS", "超级单元 %1").arg(guiModel_.superElements().size() + 1));
    superElementInfoLabel_ = new QLabel(dialog);
    superElementInfoLabel_->setWordWrap(true);
    formLayout->addRow(QCoreApplication::translate("CGCS", "名称"), superElementNameEdit_);
    formLayout->addRow(QCoreApplication::translate("CGCS", "维度"), superElementInfoLabel_);
    rootLayout->addLayout(formLayout);

    auto* contentLayout = new QHBoxLayout();
    contentLayout->setSpacing(gt::ui::dp(10));

    auto* selectionPanel = new QWidget(dialog);
    auto* selectionLayout = new QVBoxLayout(selectionPanel);
    selectionLayout->setContentsMargins(0, 0, 0, 0);
    selectionLayout->setSpacing(gt::ui::dp(6));
    selectionLayout->addWidget(new QLabel(QCoreApplication::translate("CGCS", "已选子节点"), dialog));
    superElementSubnodeList_ = new QListWidget(selectionPanel);
    superElementSubnodeList_->setMinimumSize(gt::ui::dps(170, 280));
    superElementSubnodeList_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    selectionLayout->addWidget(superElementSubnodeList_, 1);
    contentLayout->addWidget(selectionPanel, 0);

    auto* matrixPanel = new QWidget(dialog);
    auto* matrixLayout = new QVBoxLayout(matrixPanel);
    matrixLayout->setContentsMargins(0, 0, 0, 0);
    matrixLayout->setSpacing(gt::ui::dp(6));
    matrixLayout->addWidget(new QLabel(QCoreApplication::translate("CGCS", "刚度矩阵 K（全局坐标，按 u1x u1y u1z ... 排列）"), dialog));
    superElementMatrixEdit_ = new QPlainTextEdit(dialog);
    superElementMatrixEdit_->setMinimumSize(gt::ui::dps(500, 280));
    superElementMatrixEdit_->setLineWrapMode(QPlainTextEdit::NoWrap);
    QFont monoFont(QStringLiteral("Consolas"));
    monoFont.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    superElementMatrixEdit_->setFont(monoFont);
    matrixLayout->addWidget(superElementMatrixEdit_, 1);
    contentLayout->addWidget(matrixPanel, 1);
    rootLayout->addLayout(contentLayout, 1);

    superElementImportButton_ = new QPushButton(QCoreApplication::translate("CGCS", "从 txt 导入"), dialog);
    superElementResetButton_ = new QPushButton(QCoreApplication::translate("CGCS", "恢复默认对角矩阵"), dialog);
    superElementRemoveSubnodesButton_ = new QPushButton(QCoreApplication::translate("CGCS", "删除选中子节点"), dialog);
    auto* toolLayout = new QHBoxLayout();
    toolLayout->addWidget(superElementImportButton_);
    toolLayout->addWidget(superElementResetButton_);
    toolLayout->addWidget(superElementRemoveSubnodesButton_);
    toolLayout->addStretch(1);
    rootLayout->addLayout(toolLayout);

    QObject::connect(superElementImportButton_, &QPushButton::clicked, dialog, [this]() {
        if (superElementDialog_ == nullptr || superElementMatrixEdit_ == nullptr) {
            return;
        }
        const QString filePath =
            QFileDialog::getOpenFileName(superElementDialog_,
                                 QCoreApplication::translate("CGCS", "超级单元"),
                                         QString(),
                                         QStringLiteral("Text files (*.txt *.csv);;All files (*.*)"));
        if (filePath.trimmed().isEmpty()) {
            return;
        }
        QFile file(filePath);
        if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
            QMessageBox::warning(superElementDialog_,
                                 QCoreApplication::translate("CGCS", "导入失败"),
                                 QCoreApplication::translate("CGCS", "无法读取文件：%1").arg(file.errorString()));
            return;
        }
        QTextStream stream(&file);
        superElementMatrixEdit_->setPlainText(stream.readAll());
    });
    QObject::connect(superElementResetButton_, &QPushButton::clicked, dialog, [this]() {
        if (superElementMatrixEdit_ == nullptr || superElementDialogDofCount_ <= 0) {
            return;
        }
        superElementMatrixEdit_->setPlainText(
            matrixToPlainText(diagonalMatrix(superElementDialogDofCount_, 10000.0)));
    });
    QObject::connect(superElementRemoveSubnodesButton_,
                     &QPushButton::clicked,
                     this,
                     &MainWindow::removeSelectedSuperElementDialogSubnodes);
    QObject::connect(superElementSubnodeList_,
                     &QListWidget::itemSelectionChanged,
                     this,
                     &MainWindow::highlightSuperElementDialogListSelection);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, dialog);
    rootLayout->addWidget(buttonBox);
    superElementOkButton_ = buttonBox->button(QDialogButtonBox::Ok);
    QObject::connect(buttonBox, &QDialogButtonBox::rejected, dialog, &QDialog::close);
    QObject::connect(buttonBox, &QDialogButtonBox::accepted, this, &MainWindow::acceptSuperElementDialog);
    QObject::connect(dialog, &QObject::destroyed, this, [this]() {
        if (viewport_ != nullptr && viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) {
            viewport_->endPickMode();
        }
        clearSuperElementDialogState();
    });

    gt::ui::UiScale::instance().applyToWidgetTree(dialog);
    gt::ui::localizeWidgetTree(dialog);
    dialog->resize(gt::ui::dps(760, 520));
    gt::ui::placeDialogTopRight(dialog, this);
    if (editSuperElement != nullptr) {
        superElementDialogSubnodeIds_ = QVector<int>(editSuperElement->subnodeIds.begin(),
                                                     editSuperElement->subnodeIds.end());
        superElementDialogDofCount_ = 3 * superElementDialogSubnodeIds_.size();
        superElementMatrixEdit_->setPlainText(matrixToPlainText(editSuperElement->stiffnessMatrix));
        updateSuperElementDialogSelection(superElementDialogSubnodeIds_);
    } else {
        updateSuperElementDialogSelection();
    }
    dialog->show();
    dialog->raise();
    dialog->activateWindow();
    startSuperElementSubnodePick();
}

QVector<int> MainWindow::currentValidSuperElementSubnodeSelection() const {
    QVector<int> selectedSubnodes;
    const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
        if (subnodeId > 0
            && guiModel_.findSubnode(subnodeId) != nullptr
            && guiModel_.isInteractiveSubnode(subnodeId)
            && !selectedSubnodes.contains(subnodeId)) {
            selectedSubnodes.push_back(subnodeId);
        }
    };

    for (int subnodeId : selectedSubnodeIds_) {
        appendValidSubnode(subnodeId);
    }
    if (!selectedSubnodes.isEmpty()) {
        return selectedSubnodes;
    }
    for (int subnodeId : selectedTreeSubnodeIds()) {
        appendValidSubnode(subnodeId);
    }
    return selectedSubnodes;
}

void MainWindow::updateSuperElementDialogSelection(const QVector<int>& preferredSubnodeIds) {
    if (superElementDialog_ == nullptr) {
        return;
    }

    const QVector<int> previousSubnodes = superElementDialogSubnodeIds_;
    gt::math::Matrix previousStiffness;
    bool hasPreviousStiffness = false;
    if (superElementMatrixEdit_ != nullptr
        && !previousSubnodes.isEmpty()
        && superElementDialogDofCount_ > 0) {
        QString ignoredError;
        hasPreviousStiffness =
            parsePlainTextMatrix(superElementMatrixEdit_->toPlainText(),
                                 superElementDialogDofCount_,
                                 &previousStiffness,
                                 &ignoredError);
    }

    QVector<int> selectedSubnodes;
    const auto appendValidSubnode = [this, &selectedSubnodes](int subnodeId) {
        if (subnodeId > 0
            && guiModel_.findSubnode(subnodeId) != nullptr
            && guiModel_.isInteractiveSubnode(subnodeId)
            && !selectedSubnodes.contains(subnodeId)) {
            selectedSubnodes.push_back(subnodeId);
        }
    };
    for (int subnodeId : preferredSubnodeIds) {
        appendValidSubnode(subnodeId);
    }
    if (selectedSubnodes.isEmpty()) {
        selectedSubnodes = currentValidSuperElementSubnodeSelection();
    }

    if (selectedSubnodes.isEmpty()
        && editingSuperElementId_ > 0
        && !superElementDialogSubnodeIds_.isEmpty()) {
        selectedSubnodes = superElementDialogSubnodeIds_;
    }

    const int dofCount = 3 * selectedSubnodes.size();
    const bool sizeChanged = dofCount != superElementDialogDofCount_;
    superElementDialogSubnodeIds_ = selectedSubnodes;
    superElementDialogDofCount_ = dofCount;

    if (superElementSubnodeList_ != nullptr) {
        superElementSubnodeList_->clear();
        for (int subnodeId : selectedSubnodes) {
            const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
            const int ownerId = guiModel_.ownerNodeIdForSubnode(subnodeId);
            const gt::model::GeneralizedNode* owner = guiModel_.findGeneralizedNode(ownerId);
            const QString ownerLabel = owner != nullptr
                                           ? QStringLiteral("%1").arg(owner->name)
                                           : QCoreApplication::translate("CGCS", "节点 %1").arg(ownerId);
            const QString subnodeLabel = subnode != nullptr && !subnode->name.trimmed().isEmpty()
                                             ? subnode->name.trimmed()
                                             : QCoreApplication::translate("CGCS", "子节点 %1").arg(subnodeId);
            auto* item =
                new QListWidgetItem(QStringLiteral("%1 / %2").arg(ownerLabel, subnodeLabel),
                                    superElementSubnodeList_);
            item->setData(Qt::UserRole, subnodeId);
        }
    }

    if (viewport_ != nullptr) {
        QVector<SceneViewportWidget::PreviewMarker> markers;
        markers.reserve(selectedSubnodes.size() + superElementHighlightedSubnodeIds_.size());
        for (int subnodeId : selectedSubnodes) {
            SceneViewportWidget::PreviewMarker marker;
            marker.subnodeId = subnodeId;
            marker.label = QStringLiteral("SE");
            marker.color = QColor(255, 198, 76);
            markers.push_back(marker);
        }
        for (int subnodeId : superElementHighlightedSubnodeIds_) {
            if (!selectedSubnodes.contains(subnodeId)) {
                continue;
            }
            SceneViewportWidget::PreviewMarker marker;
            marker.subnodeId = subnodeId;
            marker.label = QStringLiteral("当前");
            marker.color = QColor(255, 48, 58, 255);
            marker.emphasis = true;
            markers.push_back(marker);
        }
        viewport_->setConstraintPreview(markers, {});
    }

    if (superElementInfoLabel_ != nullptr) {
        if (selectedSubnodes.isEmpty()) {
            superElementInfoLabel_->setText(QCoreApplication::translate("CGCS", "已选择 0 个子节点。请在绘图区或树状图中点选节点。"));
        } else {
            superElementInfoLabel_->setText(QCoreApplication::translate("CGCS", "%1 个子节点，刚度矩阵尺寸 %2 x %2")
                                                .arg(selectedSubnodes.size())
                                                .arg(dofCount));
        }
    }

    const bool hasSelection = dofCount > 0;
    if (superElementMatrixEdit_ != nullptr) {
        superElementMatrixEdit_->setEnabled(hasSelection);
        if (sizeChanged) {
            if (!hasSelection) {
                superElementMatrixEdit_->setPlainText(QString());
            } else if (hasPreviousStiffness) {
                superElementMatrixEdit_->setPlainText(
                    matrixToPlainText(remappedSuperElementStiffnessMatrix(previousStiffness,
                                                                          previousSubnodes,
                                                                          selectedSubnodes,
                                                                          10000.0)));
            } else {
                superElementMatrixEdit_->setPlainText(matrixToPlainText(diagonalMatrix(dofCount, 10000.0)));
            }
        }
    }
    if (superElementImportButton_ != nullptr) {
        superElementImportButton_->setEnabled(hasSelection);
    }
    if (superElementResetButton_ != nullptr) {
        superElementResetButton_->setEnabled(hasSelection);
    }
    if (superElementRemoveSubnodesButton_ != nullptr) {
        superElementRemoveSubnodesButton_->setEnabled(hasSelection);
    }
    if (superElementOkButton_ != nullptr) {
        superElementOkButton_->setEnabled(hasSelection);
    }
}

void MainWindow::addSuperElementPickedSubnodes(const QVector<int>& subnodeIds,
                                               Qt::KeyboardModifiers modifiers) {
    if (superElementDialog_ == nullptr || subnodeIds.isEmpty()) {
        return;
    }

    QVector<int> selectedSubnodes =
        (modifiers.testFlag(Qt::ShiftModifier) || modifiers.testFlag(Qt::ControlModifier))
            ? superElementDialogSubnodeIds_
            : superElementDialogSubnodeIds_;
    QSet<int> selectedSet;
    selectedSet.reserve(selectedSubnodes.size() + subnodeIds.size());
    for (int subnodeId : selectedSubnodes) {
        if (subnodeId > 0) {
            selectedSet.insert(subnodeId);
        }
    }

    for (int subnodeId : subnodeIds) {
        if (subnodeId <= 0
            || selectedSet.contains(subnodeId)
            || guiModel_.findSubnode(subnodeId) == nullptr
            || !guiModel_.isInteractiveSubnode(subnodeId)) {
            continue;
        }
        selectedSet.insert(subnodeId);
        selectedSubnodes.push_back(subnodeId);
    }

    selectedSubnodeIds_ = selectedSubnodes;
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    syncModelTreeSelectionFromSubnodes(selectedSubnodeIds_);
    updateSuperElementDialogSelection(selectedSubnodeIds_);
    refreshViewportSelectionVisuals();
    updateSelectionStatusText();

    if (viewport_ != nullptr) {
        viewport_->beginSubnodePick(QStringLiteral("超级单元：连续点选节点，点击确定创建，Esc 结束点选。"));
        viewport_->setSubnodePickGuide(QStringLiteral("选择节点"));
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "超级单元：已选择 %1 个节点，可继续点选节点。").arg(selectedSubnodeIds_.size()));
}

void MainWindow::removeSelectedSuperElementDialogSubnodes() {
    if (superElementDialog_ == nullptr || superElementSubnodeList_ == nullptr) {
        return;
    }

    QSet<int> removeIds;
    const QList<QListWidgetItem*> selectedItems = superElementSubnodeList_->selectedItems();
    removeIds.reserve(selectedItems.size());
    for (QListWidgetItem* item : selectedItems) {
        if (item == nullptr) {
            continue;
        }
        const int subnodeId = item->data(Qt::UserRole).toInt();
        if (subnodeId > 0) {
            removeIds.insert(subnodeId);
        }
    }
    if (removeIds.isEmpty()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "超级单元：请先在左侧列表选择要删除的子节点。"));
        return;
    }

    QVector<int> remainingSubnodes;
    remainingSubnodes.reserve(superElementDialogSubnodeIds_.size());
    for (int subnodeId : superElementDialogSubnodeIds_) {
        if (subnodeId > 0 && !removeIds.contains(subnodeId)) {
            remainingSubnodes.push_back(subnodeId);
        }
    }

    selectedSubnodeIds_ = remainingSubnodes;
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    syncModelTreeSelectionFromSubnodes(selectedSubnodeIds_);
    updateSuperElementDialogSelection(selectedSubnodeIds_);
    refreshViewportSelectionVisuals();
    updateSelectionStatusText();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "超级单元：已删除 %1 个子节点。").arg(removeIds.size()));
}

void MainWindow::highlightSuperElementDialogListSelection() {
    if (superElementDialog_ == nullptr || superElementSubnodeList_ == nullptr) {
        return;
    }

    QVector<int> highlightedSubnodes;
    const QList<QListWidgetItem*> selectedItems = superElementSubnodeList_->selectedItems();
    highlightedSubnodes.reserve(selectedItems.size());
    for (QListWidgetItem* item : selectedItems) {
        if (item == nullptr) {
            continue;
        }
        const int subnodeId = item->data(Qt::UserRole).toInt();
        if (subnodeId > 0 && !highlightedSubnodes.contains(subnodeId)) {
            highlightedSubnodes.push_back(subnodeId);
        }
    }
    if (highlightedSubnodes.isEmpty()) {
        highlightedSubnodes = superElementDialogSubnodeIds_;
    }
    superElementHighlightedSubnodeIds_ = highlightedSubnodes == superElementDialogSubnodeIds_
                                             ? QVector<int>{}
                                             : highlightedSubnodes;
    updateSuperElementDialogSelection(superElementDialogSubnodeIds_);
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(highlightedSubnodes);
    }
    refreshViewportSelectionVisuals();
    updateViewportExportButtonsUi();
}

void MainWindow::startSuperElementSubnodePick() {
    if (viewport_ == nullptr) {
        return;
    }
    if (!superElementSubnodePickConnection_) {
        superElementSubnodePickConnection_ =
            connect(viewport_,
                    &SceneViewportWidget::subnodePicked,
                    this,
                    [this](int subnodeId) {
                        addSuperElementPickedSubnodes({subnodeId}, Qt::ControlModifier);
                    });
    }
    viewport_->beginSubnodePick(QStringLiteral("超级单元：连续点选节点，点击确定创建，Esc 结束点选。"));
    viewport_->setSubnodePickGuide(QStringLiteral("选择节点"));
    if (viewportToolGroup_ != nullptr) {
        for (QAbstractButton* button : viewportToolGroup_->buttons()) {
            if (button != nullptr && button->property("viewportTool").toString() == QStringLiteral("Sel")) {
                button->setChecked(true);
                break;
            }
        }
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "超级单元：连续点选节点，或框选节点。"));
}

void MainWindow::acceptSuperElementDialog() {
    if (superElementDialog_ == nullptr || superElementMatrixEdit_ == nullptr) {
        return;
    }

    updateSuperElementDialogSelection();
    const QVector<int> selectedSubnodes = superElementDialogSubnodeIds_;
    const int dofCount = superElementDialogDofCount_;
    if (selectedSubnodes.isEmpty() || dofCount <= 0) {
        QMessageBox::information(superElementDialog_,
                                 QCoreApplication::translate("CGCS", "超级单元"),
                                 QCoreApplication::translate("CGCS", "请在绘图区或树状图中选择用于创建超级单元的子节点。"));
        return;
    }

    gt::math::Matrix stiffnessMatrix;
    QString errorMessage;
    if (!parsePlainTextMatrix(superElementMatrixEdit_->toPlainText(), dofCount, &stiffnessMatrix, &errorMessage)) {
        QMessageBox::warning(superElementDialog_, QCoreApplication::translate("CGCS", "刚度矩阵错误"), errorMessage);
        return;
    }

    std::vector<int> subnodeIds;
    subnodeIds.reserve(selectedSubnodes.size());
    std::vector<gt::math::Vector3> referenceCoords;
    referenceCoords.reserve(selectedSubnodes.size());
    for (int subnodeId : selectedSubnodes) {
        const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        subnodeIds.push_back(subnodeId);
        referenceCoords.push_back(subnode->preciseLocalCoord);
    }
    if (subnodeIds.empty()) {
        QMessageBox::warning(superElementDialog_,
                             QCoreApplication::translate("CGCS", "超级单元"),
                             QCoreApplication::translate("CGCS", "没有有效的子节点可用于创建超级单元。"));
        return;
    }

    const int editSuperElementId = editingSuperElementId_;
    if (!confirmAndPrepareModellingMutation(QStringLiteral("超级单元"))) {
        return;
    }
    const QString superElementName =
        superElementNameEdit_ != nullptr && !superElementNameEdit_->text().trimmed().isEmpty()
            ? superElementNameEdit_->text()
            : (editSuperElementId > 0
                   ? QCoreApplication::translate("CGCS", "超级单元 %1").arg(editSuperElementId)
                   : QCoreApplication::translate("CGCS", "超级单元 %1").arg(guiModel_.superElements().size() + 1));

    int superElementId = editSuperElementId;
    bool success = false;
    if (editSuperElementId > 0) {
        success = guiModel_.updateSuperElement(editSuperElementId,
                                               superElementName,
                                               subnodeIds,
                                               referenceCoords,
                                               stiffnessMatrix,
                                               true);
    } else {
        superElementId = guiModel_.addSuperElement(superElementName,
                                                   subnodeIds,
                                                   referenceCoords,
                                                   stiffnessMatrix,
                                                   true);
        success = superElementId > 0;
    }
    if (!success || superElementId <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "超级单元"),
                             editSuperElementId > 0
                                 ? QCoreApplication::translate("CGCS", "超级单元更新失败，请检查节点选择和刚度矩阵维度。")
                                 : QCoreApplication::translate("CGCS", "超级单元创建失败，请检查节点选择和刚度矩阵维度。"));
        return;
    }

    selectedSubnodeIds_ = selectedSubnodes;
    if (viewport_ != nullptr) {
        viewport_->setSelectedSubnodeIds(selectedSubnodeIds_);
    }
    if (superElementDialog_ != nullptr) {
        superElementDialog_->close();
    }
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    selectModelTreeItems({ModelTreeModel::ItemRef{ModelTreeModel::ItemKind::SuperElement, superElementId}},
                         true,
                         true);
    markProjectDirty();
    setStatusOverrideText((editSuperElementId > 0
                               ? QCoreApplication::translate("CGCS", "已更新超级单元 %1，节点数 %2，矩阵尺寸 %3 x %3。")
                               : QCoreApplication::translate("CGCS", "已创建超级单元 %1，节点数 %2，矩阵尺寸 %3 x %3。"))
                              .arg(superElementId)
                              .arg(subnodeIds.size())
                              .arg(dofCount));
}

void MainWindow::clearSuperElementDialogState() {
    if (superElementSubnodePickConnection_) {
        disconnect(superElementSubnodePickConnection_);
        superElementSubnodePickConnection_ = QMetaObject::Connection();
    }
    if (viewport_ != nullptr) {
        viewport_->setConstraintPreview({}, {});
    }
    superElementDialog_.clear();
    superElementNameEdit_.clear();
    superElementInfoLabel_.clear();
    superElementSubnodeList_.clear();
    superElementMatrixEdit_.clear();
    superElementImportButton_.clear();
    superElementResetButton_.clear();
    superElementRemoveSubnodesButton_.clear();
    superElementOkButton_.clear();
    superElementDialogSubnodeIds_.clear();
    superElementHighlightedSubnodeIds_.clear();
    superElementDialogDofCount_ = 0;
    editingSuperElementId_ = 0;
}

void MainWindow::handleClearModel() {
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
    QString message = QStringLiteral("清空所有建模数据？");
    if (hasAnyDesignResultData() || hasAnyAnalysisResultData()) {
        message += QStringLiteral("\n\n该操作会同时清除已有设计结果和分析结果。");
    }
    const QMessageBox::StandardButton choice =
        QMessageBox::question(this,
                             QStringLiteral("Copy"),
                              message,
                              QMessageBox::Yes | QMessageBox::No,
                              QMessageBox::No);
    if (choice != QMessageBox::Yes) {
        return;
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("清空模型"), true)) {
        return;
    }

    guiModel_.clear();
    ++modellingModelVersion_;
    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    markProjectDirty();
}

void MainWindow::closeViewportPickTools() {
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

void MainWindow::handleMoveSelection() {
    if (currentWorkspaceTab_ != ModellingTab || viewport_ == nullptr) {
        return;
    }
    const QVector<int> ownerIds = selectedOwnerNodeIds();
    if (ownerIds.isEmpty()) {
        QMessageBox::information(this,
                                 QStringLiteral("Move"),
                                 QStringLiteral("Please select a generalized node in the model tree, or select one of its subnodes in the viewport first."));
        return;
    }

    // 类似 AutoCAD 的 MOVE：绘图区先指定基点、再指定第二点，所选广义节点平移“第二点 − 基点”。
    // 两点都可捕捉模型特征点或直接键入坐标（第二点可用 @dx,dy,dz 相对基点，单个数字为沿鼠标
    // 方向的距离）；Esc 或改用其他工具即取消。命令不阻塞主窗口，状态挂在 session 上，
    // 结束时删除它即断开全部连接。
    closeViewportPickTools();
    if (viewport_->pickMode() != SceneViewportWidget::PickMode::None) {
        // 包括上一次尚未完成的移动：结束拾取即取消它。
        viewport_->endPickMode();
    }

    struct MoveCommandState {
        bool finished = false;
        bool hasBasePoint = false;
        QVector3D basePoint;
        SceneViewportWidget::PlacementSettings settings;
    };
    const auto state = std::make_shared<MoveCommandState>();
    // 未捕捉时工作平面过所选节点中心（第二步改为过基点），平移不会意外改变高度。
    const QVector3D selectionCenter = generalizedNodeEditCenter(guiModel_, ownerIds);
    state->settings.typedInput = true;
    state->settings.snapFilter.faceCenter = true;
    state->settings.planeOffsets = {static_cast<double>(selectionCenter.x()),
                                    static_cast<double>(selectionCenter.y()),
                                    static_cast<double>(selectionCenter.z())};

    auto* session = new QObject(this);
    const auto finish = [this, session, state]() {
        state->finished = true;
        session->deleteLater();
        if (viewport_ != nullptr) {
            viewport_->setHighlightedOwnerIds({});
        }
        clearStatusOverrideText();
        refreshViewportSelectionVisuals();
    };
    // Esc、撤销、切换到其他工具都会结束拾取，即取消本次移动。
    connect(viewport_, &SceneViewportWidget::pickModeEnded, session, [state, finish]() {
        if (!state->finished) {
            finish();
        }
    });
    connect(viewport_,
            &SceneViewportWidget::placementClicked,
            session,
            [this, state, ownerIds, finish](const QVector3D& point, int, int) {
                if (state->finished) {
                    return;
                }
                if (!state->hasBasePoint) {
                    state->hasBasePoint = true;
                    state->basePoint = point;
                    state->settings.hasBasePoint = true;
                    state->settings.basePoint = point;
                    state->settings.planeOffsets = {static_cast<double>(point.x()),
                                                    static_cast<double>(point.y()),
                                                    static_cast<double>(point.z())};
                    viewport_->setPlacementSettings(state->settings);
                    viewport_->setPlacementPreview(buildMoveGhost(guiModel_, ownerIds, point));
                    setStatusOverrideText(QCoreApplication::translate("CGCS", "移动：指定第二个点"));
                    return;
                }
                state->finished = true;
                const QVector3D delta = point - state->basePoint;
                // 等本次单击/回车处理完再改模型（确认对话框可能弹出）。改模型时放置模式仍冻结着
                // 投影基准，之后结束放置会换算缩放与平移，视图不随模型包围盒变化而跳动。
                QTimer::singleShot(0, this, [this, ownerIds, delta, finish]() {
                    bool moveFailed = false;
                    if (currentWorkspaceTab_ == ModellingTab
                        && delta.lengthSquared() > 0.0f
                        && confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
                        int movedCount = 0;
                        for (int ownerId : ownerIds) {
                            if (guiModel_.translateGeneralizedNode(ownerId, delta)) {
                                ++movedCount;
                            }
                        }
                        if (movedCount > 0) {
                            resetTopologyDesignState();
                            resetParameterDesignState();
                            resetShapeDesignState();
                            refreshModelTreeView();
                            markProjectDirty();
                        } else {
                            discardLatestModellingUndoSnapshot();
                            moveFailed = true;
                        }
                    }
                    if (viewport_ != nullptr
                        && viewport_->pickMode() == SceneViewportWidget::PickMode::Placement) {
                        viewport_->endPickMode();
                    }
                    finish();
                    if (moveFailed) {
                        QMessageBox::warning(this,
                                             QStringLiteral("Move"),
                                             QStringLiteral("The selected generalized node(s) could not be moved."));
                    }
                });
            });

    viewport_->setHighlightedOwnerIds(ownerIds);
    viewport_->beginPlacement(state->settings);
    setStatusOverrideText(QCoreApplication::translate("CGCS", "移动：指定基点"));
    viewport_->setFocus(Qt::OtherFocusReason);
}

void MainWindow::handleCopySelection() {
    // 环形阵列点选中心时运行局部事件循环，期间主窗口可操作：不允许再次进入复制。
    static bool copyInProgress = false;
    if (copyInProgress) {
        return;
    }
    copyInProgress = true;
    const auto copyGuard = qScopeGuard([] { copyInProgress = false; });
    gt::model::CopySelectionSpec copySelection;
    auto appendUnique = [](std::vector<int>& ids, int id) {
        if (id > 0 && std::find(ids.begin(), ids.end(), id) == ids.end()) {
            ids.push_back(id);
        }
    };
    auto appendQVector = [&appendUnique](std::vector<int>& ids, const QVector<int>& values) {
        for (int id : values) {
            appendUnique(ids, id);
        }
    };
    auto appendLoadGroupContents = [this, &appendUnique](gt::model::CopySelectionSpec& spec, int groupId) {
        for (const gt::model::PointLoad& load : guiModel_.loads()) {
            if (load.groupId == groupId) {
                appendUnique(spec.pointLoadIds, load.id);
            }
        }
        for (const gt::model::LineLoad& load : guiModel_.lineLoads()) {
            if (load.groupId == groupId) {
                appendUnique(spec.lineLoadIds, load.id);
            }
        }
        for (const gt::model::SurfaceLoad& load : guiModel_.surfaceLoads()) {
            if (load.groupId == groupId) {
                appendUnique(spec.surfaceLoadIds, load.id);
            }
        }
        for (const gt::model::TemperatureLoad& load : guiModel_.temperatureLoads()) {
            if (load.groupId == groupId) {
                appendUnique(spec.temperatureLoadIds, load.id);
            }
        }
        for (const gt::model::InflationLoad& load : guiModel_.inflationLoads()) {
            if (load.groupId == groupId) {
                appendUnique(spec.inflationLoadIds, load.id);
            }
        }
    };

    for (const ModelTreeModel::ItemRef& itemRef : currentSelectedItemRefs()) {
        switch (itemRef.kind) {
        case ModelTreeModel::ItemKind::GeneralizedNode:
            appendUnique(copySelection.generalizedNodeIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::NodeGroup: {
            const gt::model::ItemGroup* group = guiModel_.findNodeGroup(itemRef.id);
            if (group != nullptr) {
                for (int memberId : group->memberIds) {
                    appendUnique(copySelection.generalizedNodeIds, memberId);
                }
            }
            break;
        }
        case ModelTreeModel::ItemKind::Subnode: {
            const int ownerId = guiModel_.ownerNodeIdForSubnode(itemRef.id);
            appendUnique(copySelection.generalizedNodeIds, ownerId);
            break;
        }
        case ModelTreeModel::ItemKind::Element:
            appendUnique(copySelection.elementIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::ElementGroup: {
            const gt::model::ItemGroup* lineGroup = guiModel_.findElementGroup(itemRef.id);
            if (lineGroup != nullptr) {
                for (int memberId : lineGroup->memberIds) {
                    appendUnique(copySelection.elementIds, memberId);
                }
            }
            const gt::model::ItemGroup* beamGroup = guiModel_.findBeamElementGroup(itemRef.id);
            if (beamGroup != nullptr) {
                for (int memberId : beamGroup->memberIds) {
                    appendUnique(copySelection.beamElementIds, memberId);
                }
            }
            break;
        }
        case ModelTreeModel::ItemKind::LoadGroup:
            appendLoadGroupContents(copySelection, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::Load:
            appendUnique(copySelection.pointLoadIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::LineLoad:
            appendUnique(copySelection.lineLoadIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::SurfaceLoad:
            appendUnique(copySelection.surfaceLoadIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::TemperatureLoad:
            appendUnique(copySelection.temperatureLoadIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::InflationLoad:
            appendUnique(copySelection.inflationLoadIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::Constraint:
            appendUnique(copySelection.constraintIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::SuperElement:
            appendUnique(copySelection.superElementIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::BeamElement:
            appendUnique(copySelection.beamElementIds, itemRef.id);
            break;
        case ModelTreeModel::ItemKind::None:
            break;
        }
    }

    appendQVector(copySelection.generalizedNodeIds, selectedOwnerNodeIds());
    appendQVector(copySelection.elementIds, largeSelectedElementIds_);
    appendQVector(copySelection.beamElementIds, largeSelectedBeamElementIds_);
    appendQVector(copySelection.constraintIds, largeSelectedConstraintIds_);

    const int selectedObjectCount =
        static_cast<int>(copySelection.generalizedNodeIds.size()
                         + copySelection.elementIds.size()
                         + copySelection.beamElementIds.size()
                         + copySelection.superElementIds.size()
                         + copySelection.constraintIds.size()
                         + copySelection.pointLoadIds.size()
                         + copySelection.lineLoadIds.size()
                         + copySelection.surfaceLoadIds.size()
                         + copySelection.temperatureLoadIds.size()
                         + copySelection.inflationLoadIds.size());
    if (selectedObjectCount <= 0) {
        QMessageBox::information(this,
                                 QStringLiteral("Copy"),
                                 QStringLiteral("Please select model objects in the tree or viewport first."));
        return;
    }

    const QVector<int> ownerIds = selectedOwnerNodeIds();
    const bool simpleSingleNodeCopy =
        copySelection.generalizedNodeIds.size() == 1
        && copySelection.elementIds.empty()
        && copySelection.beamElementIds.empty()
        && copySelection.superElementIds.empty()
        && copySelection.constraintIds.empty()
        && copySelection.pointLoadIds.empty()
        && copySelection.lineLoadIds.empty()
        && copySelection.surfaceLoadIds.empty()
        && copySelection.temperatureLoadIds.empty()
        && copySelection.inflationLoadIds.empty()
        && ownerIds.size() == 1;

    const QStringList allowedModes =
        simpleSingleNodeCopy
            ? QStringList{QStringLiteral("translate"), QStringLiteral("rectangular"), QStringLiteral("circular")}
            : QStringList{QStringLiteral("translate"), QStringLiteral("rectangular")};

    CopyDialog dialog(QStringLiteral("Copy"),
                      simpleSingleNodeCopy
                          ? QStringLiteral("Copy %1").arg(describeOwnerSelection(ownerIds))
                          : QStringLiteral("Copy selected objects (%1)").arg(selectedObjectCount),
                      allowedModes,
                      this);
    // 环形阵列“在绘图区点选中心”：对话框暂时隐藏，绘图区拾取一点（可捕捉节点、可键入坐标，
    // @dx,dy 相对被复制节点）后写回中心与半径，再回到对话框。Esc 或其他工具结束拾取则原样返回。
    const QVector3D sourceCenter =
        simpleSingleNodeCopy ? generalizedNodeCenter(guiModel_, ownerIds.first()) : QVector3D(0.0f, 0.0f, 0.0f);
    auto pickArrayCenter = [this, &sourceCenter](QVector3D* pointOut) -> bool {
        if (viewport_ == nullptr) {
            return false;
        }
        // 其他放置工具也监听绘图区单击，先关掉，免得这次点选顺带创建了节点或刚体。
        closeViewportPickTools();
        SceneViewportWidget::PlacementSettings settings;
        // 绕竖直轴阵列，只有中心的平面位置有意义：工作平面取过被复制节点的水平面。
        settings.workPlane = SceneViewportWidget::PlacementWorkPlane::XY;
        settings.planeOffsets = {0.0, 0.0, static_cast<double>(sourceCenter.z())};
        settings.typedInput = true;
        settings.snapFilter.faceCenter = true;
        settings.hasBasePoint = true;
        settings.basePoint = sourceCenter;
        const QString prompt = QStringLiteral("环形阵列：单击指定阵列中心（可捕捉节点），或键入 x,y 回车"
                                              "（@dx,dy 相对被复制节点）；Esc 返回对话框。");
        QEventLoop loop;
        bool picked = false;
        const QMetaObject::Connection clickConnection =
            connect(viewport_, &SceneViewportWidget::placementClicked, &loop, [&](const QVector3D& point, int, int) {
                *pointOut = point;
                picked = true;
                loop.quit();
            });
        viewport_->beginPlacement(settings, prompt);
        const QMetaObject::Connection endConnection =
            connect(viewport_, &SceneViewportWidget::pickModeEnded, &loop, &QEventLoop::quit);
        setStatusOverrideText(prompt);
        activateWindow();
        viewport_->setFocus(Qt::OtherFocusReason);
        loop.exec();
        disconnect(clickConnection);
        disconnect(endConnection);
        if (viewport_->pickMode() == SceneViewportWidget::PickMode::Placement) {
            viewport_->endPickMode();
        }
        clearStatusOverrideText();
        return picked;
    };
    int dialogResult = dialog.exec();
    while (dialogResult == CopyDialog::PickCenterResult) {
        QVector3D center;
        if (pickArrayCenter(&center)) {
            dialog.setCenter(center);
            // 半径取被复制节点到中心的水平距离，复制件保持节点的当前位置开始排布。
            dialog.setRadius(std::hypot(static_cast<double>(sourceCenter.x() - center.x()),
                                        static_cast<double>(sourceCenter.y() - center.y())));
        }
        dialogResult = dialog.exec();
    }
    if (dialogResult != QDialog::Accepted) {
        return;
    }

    const CopyDialog::Result transform = dialog.result();
    if (transform.mode == CopyDialog::Mode::Circular
        && ownerIds.size() == 1
        && (!(transform.radius > 0.0) || transform.totalCount < 2)) {
        QMessageBox::warning(this,
                             QStringLiteral("Copy"),
                             QStringLiteral("Circular array requires a positive radius and a total count of at least 2."));
        return;
    }

    int createdCount = 0;
    QString lastCopyError;
    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }

    if (transform.mode == CopyDialog::Mode::Translate) {
        for (int copyIndex = 1; copyIndex <= transform.copyCount; ++copyIndex) {
            const QVector3D stepDelta = transform.delta * static_cast<float>(copyIndex);
            const QString nameSuffix = QStringLiteral(" Copy %1").arg(copyIndex);
            QString copyError;
            const int created = guiModel_.duplicateSelectionTranslated(copySelection,
                                                                       stepDelta,
                                                                       nameSuffix,
                                                                       nullptr,
                                                                       &copyError);
            if (created > 0) {
                createdCount += created;
            } else if (!copyError.isEmpty()) {
                lastCopyError = copyError;
            }
        }
    } else if (transform.mode == CopyDialog::Mode::Rectangular) {
        int serial = 1;
        for (int ix = 0; ix < transform.rectangularCounts[0]; ++ix) {
            for (int iy = 0; iy < transform.rectangularCounts[1]; ++iy) {
                for (int iz = 0; iz < transform.rectangularCounts[2]; ++iz) {
                    if (ix == 0 && iy == 0 && iz == 0) {
                        continue;
                    }
                    const QVector3D offset(transform.spacing.x() * static_cast<float>(ix),
                                           transform.spacing.y() * static_cast<float>(iy),
                                           transform.spacing.z() * static_cast<float>(iz));
                    const QString nameSuffix = QStringLiteral(" Copy %1").arg(serial++);
                    QString copyError;
                    const int created = guiModel_.duplicateSelectionTranslated(copySelection,
                                                                               offset,
                                                                               nameSuffix,
                                                                               nullptr,
                                                                               &copyError);
                    if (created > 0) {
                        createdCount += created;
                    } else if (!copyError.isEmpty()) {
                        lastCopyError = copyError;
                    }
                }
            }
        }
    } else {
        const int ownerId = ownerIds.first();
        const QVector3D sourceCenter = generalizedNodeCenter(guiModel_, ownerId);
        const QVector3D arrayCenter = transform.center;
        const QVector2D baseVec(sourceCenter.x() - arrayCenter.x(), sourceCenter.y() - arrayCenter.y());
        const double startAngle = baseVec.lengthSquared() <= 1.0e-12
                                      ? 0.0
                                      : std::atan2(static_cast<double>(baseVec.y()), static_cast<double>(baseVec.x()));
        const QVector3D targetCenter(static_cast<float>(arrayCenter.x() + transform.radius * std::cos(startAngle)),
                                     static_cast<float>(arrayCenter.y() + transform.radius * std::sin(startAngle)),
                                     sourceCenter.z());
        guiModel_.translateGeneralizedNode(ownerId, targetCenter - sourceCenter);

        const double denominator =
            std::abs(std::abs(transform.totalAngleDeg) - 360.0) < 1.0e-8
                ? static_cast<double>(transform.totalCount)
                : static_cast<double>(transform.totalCount - 1);

        for (int copyIndex = 1; copyIndex < transform.totalCount; ++copyIndex) {
            const QString nameSuffix = QStringLiteral(" Copy %1").arg(copyIndex);
            const int newOwnerId =
                guiModel_.duplicateGeneralizedNodeTranslated(ownerId, QVector3D(0.0f, 0.0f, 0.0f), nameSuffix);
            if (newOwnerId <= 0) {
                continue;
            }
            const double angleRad =
                std::numbers::pi * transform.totalAngleDeg * static_cast<double>(copyIndex) / (180.0 * denominator);
            if (guiModel_.rotateGeneralizedNode(newOwnerId,
                                                arrayCenter,
                                                QVector3D(0.0f, 0.0f, 1.0f),
                                                angleRad)) {
                ++createdCount;
            }
        }
    }

    if (createdCount <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QStringLiteral("Copy"),
                             lastCopyError.isEmpty()
                                 ? QStringLiteral("The selected object(s) could not be copied.")
                                 : lastCopyError);
        return;
    }

    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    markProjectDirty();
}

void MainWindow::handleEditSelection() {
    const QVector<int> beamElementIds = selectedBeamElementIds();
    if (beamElementIds.size() == 1) {
        openBeamElementDialog(beamElementIds.first());
        return;
    }
    if (beamElementIds.size() > 1) {
        const gt::model::BeamElement* firstBeam = guiModel_.findBeamElement(beamElementIds.first());
        if (firstBeam == nullptr) {
            return;
        }

        BeamElementBatchEditDialog::Result initialValue;
        initialValue.elasticModulus = firstBeam->elasticModulus;
        initialValue.area = firstBeam->area;
        initialValue.inertiaY = firstBeam->inertiaY;
        initialValue.inertiaZ = firstBeam->inertiaZ;
        initialValue.torsionConstant = firstBeam->torsionConstant;
        initialValue.density = firstBeam->density;
        initialValue.poissonRatio = firstBeam->poissonRatio;
        initialValue.sectionLibraryKind = firstBeam->sectionLibraryKind;
        initialValue.sectionName = firstBeam->sectionName;
        initialValue.sectionParameters = firstBeam->sectionParameters;

        BeamElementBatchEditDialog dialog(initialValue, beamElementIds.size(), this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }

        const BeamElementBatchEditDialog::Result editResult = dialog.result();
        if (!editResult.overwriteElasticModulus
            && !editResult.overwriteArea
            && !editResult.overwriteInertiaY
            && !editResult.overwriteInertiaZ
            && !editResult.overwriteTorsionConstant
            && !editResult.overwriteDensity
            && !editResult.overwritePoissonRatio
            && !editResult.overwriteSection) {
            QMessageBox::information(this,
                                     QStringLiteral("Edit"),
                                     QCoreApplication::translate("CGCS", "请至少勾选一个需要更新的参数。"));
            return;
        }

        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
            return;
        }

        gt::model::BeamElementBatchUpdate update;
        update.overwriteElasticModulus = editResult.overwriteElasticModulus;
        update.overwriteArea = editResult.overwriteArea;
        update.overwriteInertiaY = editResult.overwriteInertiaY;
        update.overwriteInertiaZ = editResult.overwriteInertiaZ;
        update.overwriteTorsionConstant = editResult.overwriteTorsionConstant;
        update.overwriteDensity = editResult.overwriteDensity;
        update.overwritePoissonRatio = editResult.overwritePoissonRatio;
        update.overwriteSection = editResult.overwriteSection;
        update.elasticModulus = editResult.elasticModulus;
        update.area = editResult.area;
        update.inertiaY = editResult.inertiaY;
        update.inertiaZ = editResult.inertiaZ;
        update.torsionConstant = editResult.torsionConstant;
        update.density = editResult.density;
        update.poissonRatio = editResult.poissonRatio;
        update.sectionLibraryKind = editResult.sectionLibraryKind;
        update.sectionName = editResult.sectionName;
        update.sectionParameters = editResult.sectionParameters;

        const std::vector<int> ids(beamElementIds.begin(), beamElementIds.end());
        int failedCount = 0;
        const int updatedCount = guiModel_.updateBeamElementsBatch(ids, update, &failedCount);
        if (updatedCount <= 0) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QCoreApplication::translate("CGCS", "选中的梁单元无法更新。"));
            return;
        }

        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        if (beamElementIds.size() >= 500) {
            refreshSceneModelBindings(false);
            refreshViewportSelectionVisuals();
            updateViewportDisplayOptions();
            updateTopContextBar();
        } else {
            refreshModelTreeView();
        }
        markProjectDirty();
        if (failedCount > 0) {
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QCoreApplication::translate("CGCS", "已更新 %1 个梁单元，%2 个梁单元未能更新。")
                                     .arg(updatedCount)
                                     .arg(failedCount));
        }
        return;
    }
    if (beamElementIds.size() > 1) {
        QMessageBox::information(this,
                                 QStringLiteral("Edit"),
                                 QCoreApplication::translate("CGCS", "请一次编辑一个梁单元。"));
        return;
    }

    const QVector<int> elementIds = selectedElementIds();
    if (elementIds.size() > 1) {
        int membraneCount = 0;
        int lineCount = 0;
        int contactCount = 0;
        for (int elementId : elementIds) {
            const gt::model::Element* element = guiModel_.findElement(elementId);
            if (element == nullptr) {
                continue;
            }
            if (gt::model::isAxialSpring(*element)) {
                QMessageBox::information(this, QStringLiteral("Edit"),
                    gt::ui::isEnglish() ? QStringLiteral("Edit springs one at a time.")
                                        : QStringLiteral("请一次编辑一个弹簧或阻尼器。"));
                return;
            }
            if (gt::model::isContactElement(*element)) {
                ++contactCount;
            } else if (gt::model::isMembraneElement(*element)) {
                ++membraneCount;
            } else {
                ++lineCount;
            }
        }

        const int validElementCount = lineCount + membraneCount + contactCount;
        const int populatedFamilyCount = (lineCount > 0 ? 1 : 0)
                                         + (membraneCount > 0 ? 1 : 0)
                                         + (contactCount > 0 ? 1 : 0);
        if (validElementCount != elementIds.size() || populatedFamilyCount != 1) {
            QMessageBox::information(this,
                                     QStringLiteral("Edit"),
                                     QCoreApplication::translate("CGCS", "请分别批量编辑索杆单元、膜单元和接触单元。"));
            return;
        }

        const gt::model::Element* firstElement = guiModel_.findElement(elementIds.first());
        if (firstElement == nullptr) {
            return;
        }

        if (contactCount > 0) {
            const std::optional<gt::model::ContactElementBatchUpdate> requestedUpdate =
                requestContactElementBatchUpdate(*firstElement, elementIds.size(), this);
            if (!requestedUpdate.has_value()) {
                return;
            }
            const gt::model::ContactElementBatchUpdate& update = *requestedUpdate;
            if (!update.overwriteMode
                && !update.overwriteDistance
                && !update.overwriteStiffness
                && !update.overwriteDampingRatio
                && !update.overwriteActivationDistance
                && !update.overwriteSmoothWidth) {
                QMessageBox::information(this,
                                         QCoreApplication::translate("CGCS", "编辑"),
                                         QCoreApplication::translate("CGCS", "请至少勾选一个需要更新的参数。"));
                return;
            }
            if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
                return;
            }

            const std::vector<int> ids(elementIds.begin(), elementIds.end());
            int failedCount = 0;
            const int updatedCount =
                guiModel_.updateContactElementsBatch(ids, update, &failedCount);
            if (updatedCount <= 0) {
                discardLatestModellingUndoSnapshot();
                QMessageBox::warning(this,
                                     QCoreApplication::translate("CGCS", "编辑"),
                                     QCoreApplication::translate("CGCS", "选中的接触单元无法更新。"));
                return;
            }

            resetTopologyDesignState();
            resetParameterDesignState();
            resetShapeDesignState();
            if (elementIds.size() >= 500) {
                refreshSceneModelBindings(false);
                refreshViewportSelectionVisuals();
                updateViewportDisplayOptions();
                updateTopContextBar();
            } else {
                refreshModelTreeView();
            }
            markProjectDirty();
            if (failedCount > 0) {
                QMessageBox::warning(this,
                                     QCoreApplication::translate("CGCS", "编辑"),
                                     QCoreApplication::translate("CGCS", "已更新 %1 个接触单元，%2 个单元无法更新。")
                                         .arg(updatedCount)
                                         .arg(failedCount));
            }
            return;
        }

        if (membraneCount > 0) {
            const gt::model::Element safeElement = sanitizedMembraneElementForEdit(*firstElement);
            MembraneElementDialog::Result initialValue;
            initialValue.analysisType = safeElement.analysisType;
            initialValue.forceValue = safeElement.forceValue;
            initialValue.stiffness = safeElement.stiffness;
            initialValue.poissonRatio = safeElement.poissonRatio;
            initialValue.rhoOverE = safeElement.rhoOverE;
            initialValue.elasticModulus = safeElement.elasticModulus;
            initialValue.thickness = safeElement.thickness;
            initialValue.density = safeElement.density;
            initialValue.materialModel = safeElement.membraneMaterialModel;
            initialValue.membraneE1 = safeElement.membraneE1;
            initialValue.membraneE2 = safeElement.membraneE2;
            initialValue.membraneG12 = safeElement.membraneG12;
            initialValue.membraneNu12 = safeElement.membraneNu12;
            initialValue.membraneMaterialAngle = safeElement.membraneMaterialAngle;
            initialValue.resetReferenceMetricToCurrent = false;

            MembraneElementDialog dialog(initialValue, this, true);
            dialog.setDialogTitles(QStringLiteral("Batch Edit Membranes"),
                                   QStringLiteral("Batch Edit Membranes"));
            if (dialog.exec() != QDialog::Accepted) {
                return;
            }

            const MembraneElementDialog::Result editResult = dialog.result();
            if (!editResult.overwriteAnalysisType
                && !editResult.overwriteForceValue
                && !editResult.overwriteStiffness
                && !editResult.overwritePoissonRatio
                && !editResult.overwriteRhoOverE
                && !editResult.overwriteReferenceMetric
                && !editResult.overwriteMaterialModel
                && !editResult.overwriteOrthotropicParameters
                && !editResult.overwriteMaterialAngle) {
                QMessageBox::information(this,
                                         QCoreApplication::translate("CGCS", "编辑"),
                                         QCoreApplication::translate("CGCS", "请至少启用一个要更新的字段。"));
                return;
            }

            int updatedCount = 0;
            int failedCount = 0;
            std::unordered_map<int, double> batchMaterialAngles;
            if (editResult.overwriteMaterialAngle) {
                const gt::math::Vector3 globalDirection(std::cos(editResult.membraneMaterialAngle),
                                                        std::sin(editResult.membraneMaterialAngle),
                                                        0.0);
                for (int elementId : elementIds) {
                    const gt::model::Element* angleElement = guiModel_.findElement(elementId);
                    if (angleElement == nullptr || !gt::model::isMembraneElement(*angleElement)) {
                        continue;
                    }
                    double projectedAngle = 0.0;
                    if (projectedGlobalMembraneAngle(guiModel_, *angleElement, globalDirection, &projectedAngle)) {
                        batchMaterialAngles[elementId] = projectedAngle;
                    }
                }
                if (batchMaterialAngles.empty()) {
                    QMessageBox::warning(this,
                                         QCoreApplication::translate("CGCS", "编辑"),
                                         QCoreApplication::translate("CGCS", "无法为选中的膜单元分配方向场。"));
                    return;
                }
#if 0
                traceMembraneBatchEdit(QStringLiteral("assign direction begin"));
                gt::model::MembraneDirectionOptions directionOptions;
                directionOptions.elementIds.reserve(elementIds.size());
                for (int elementId : elementIds) {
                    directionOptions.elementIds.push_back(elementId);
                }
                directionOptions.mode = gt::model::MembraneDirectionOptions::Mode::GlobalDirection;
                directionOptions.direction =
                    gt::math::Vector3(std::cos(editResult.membraneMaterialAngle),
                                      std::sin(editResult.membraneMaterialAngle),
                                      0.0);
                directionOptions.smoothingIterations = 30;
                const gt::model::MembraneDirectionResult directionResult =
                    gt::model::MembraneDirectionFieldService::assign(guiModel_, directionOptions);
                traceMembraneBatchEdit(QStringLiteral("assign direction end success=%1 assigned=%2 maxJump=%3")
                                           .arg(directionResult.success)
                                           .arg(directionResult.assignedCount)
                                           .arg(directionResult.maxNeighborAngleJump));
                if (!directionResult.success) {
                    QMessageBox::warning(this,
                                         QCoreApplication::translate("CGCS", "编辑"),
                                         QCoreApplication::translate("CGCS", "无法为选中的膜单元分配方向场。"));
                    return;
                }
                batchMaterialAngles = directionResult.materialAngles;
#endif
            }
            traceMembraneBatchEdit(QStringLiteral("confirm mutation begin"));
            if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
                traceMembraneBatchEdit(QStringLiteral("confirm mutation cancelled"));
                return;
            }
            traceMembraneBatchEdit(QStringLiteral("confirm mutation ok"));
            const bool updateBaseMembrane =
                editResult.overwriteAnalysisType
                || editResult.overwriteForceValue
                || editResult.overwriteStiffness
                || editResult.overwritePoissonRatio
                || editResult.overwriteRhoOverE
                || editResult.overwriteReferenceMetric;
            std::vector<gt::model::Element> updatedMembranes;
            updatedMembranes.reserve(static_cast<std::size_t>(elementIds.size()));
            for (int elementId : elementIds) {
                traceMembraneBatchEdit(QStringLiteral("element begin id=%1").arg(elementId));
                const gt::model::Element* element = guiModel_.findElement(elementId);
                if (element == nullptr || !gt::model::isMembraneElement(*element)) {
                    traceMembraneBatchEdit(QStringLiteral("element invalid id=%1").arg(elementId));
                    ++failedCount;
                    continue;
                }
                const gt::model::Element originalElement = *element;
                traceMembraneBatchEdit(QStringLiteral("element copied id=%1 subnodes=%2").arg(elementId).arg(originalElement.subnodeIds.size()));

                const int analysisType =
                    editResult.overwriteAnalysisType ? editResult.analysisType : originalElement.analysisType;
                const double forceValue =
                    editResult.overwriteForceValue ? editResult.forceValue : originalElement.forceValue;
                const double stiffness =
                    editResult.overwriteStiffness ? editResult.stiffness : originalElement.stiffness;
                const double elasticModulus =
                    editResult.overwriteStiffness ? editResult.elasticModulus : originalElement.elasticModulus;
                const double thickness =
                    editResult.overwriteStiffness ? editResult.thickness : originalElement.thickness;
                const double density =
                    editResult.overwriteRhoOverE ? editResult.density : originalElement.density;
                const double poissonRatio =
                    editResult.overwritePoissonRatio ? editResult.poissonRatio : originalElement.poissonRatio;
                const double rhoOverE =
                    editResult.overwriteRhoOverE
                        ? (elasticModulus > 0.0 ? density / elasticModulus : 0.0)
                        : originalElement.rhoOverE;
                std::array<double, 3> referenceMetric = originalElement.referenceMetric;
                if (analysisType == 1
                    && editResult.overwriteReferenceMetric
                    && editResult.resetReferenceMetricToCurrent
                    && !guiModel_.membraneReferenceMetricFromCurrent(originalElement.subnodeIds, &referenceMetric)) {
                    traceMembraneBatchEdit(QStringLiteral("reference metric failed id=%1").arg(elementId));
                    ++failedCount;
                    continue;
                }

                gt::model::Element updatedElement = originalElement;
                if (updateBaseMembrane) {
                    updatedElement.family = QStringLiteral("membrane");
                    updatedElement.analysisType = analysisType;
                    updatedElement.role = QStringLiteral("Membrane");
                    updatedElement.stiffness = stiffness;
                    updatedElement.restLength = 0.0;
                    updatedElement.forceValue = forceValue;
                    updatedElement.rhoOverE = rhoOverE;
                    updatedElement.elasticModulus = elasticModulus;
                    updatedElement.thickness = thickness;
                    updatedElement.density = density;
                    updatedElement.poissonRatio = poissonRatio;
                    updatedElement.referenceMetric = referenceMetric;
                }
                if (editResult.overwriteMaterialModel) {
                    updatedElement.membraneMaterialModel = editResult.materialModel;
                }
                if (editResult.overwriteOrthotropicParameters) {
                    updatedElement.membraneE1 = editResult.membraneE1;
                    updatedElement.membraneE2 = editResult.membraneE2;
                    updatedElement.membraneG12 = editResult.membraneG12;
                    updatedElement.membraneNu12 = editResult.membraneNu12;
                }
                if (editResult.overwriteMaterialAngle) {
                    const auto angleIt = batchMaterialAngles.find(elementId);
                    updatedElement.membraneMaterialAngle =
                        angleIt != batchMaterialAngles.end()
                            ? angleIt->second
                            : editResult.membraneMaterialAngle;
                }
                updatedMembranes.push_back(std::move(updatedElement));
            }
            int modelFailedCount = 0;
            if (!updatedMembranes.empty()) {
                updatedCount = guiModel_.updateMembraneElementsBatch(updatedMembranes, &modelFailedCount);
                failedCount += modelFailedCount;
            }

            if (updatedCount <= 0) {
                traceMembraneBatchEdit(QStringLiteral("updated count zero failed=%1").arg(failedCount));
                discardLatestModellingUndoSnapshot();
                QMessageBox::warning(this,
                                     QCoreApplication::translate("CGCS", "编辑"),
                                     QCoreApplication::translate("CGCS", "选中的膜单元无法更新。"));
                return;
            }

            resetTopologyDesignState();
            resetParameterDesignState();
            resetShapeDesignState();
            traceMembraneBatchEdit(QStringLiteral("post reset done updated=%1 failed=%2").arg(updatedCount).arg(failedCount));
            clearViewportSelection();
            traceMembraneBatchEdit(QStringLiteral("selection cleared"));
            if (elementIds.size() >= 500) {
                refreshSceneModelBindings(false);
                refreshViewportSelectionVisuals();
                updateViewportDisplayOptions();
                updateTopContextBar();
            } else {
                populateModelTree();
                traceMembraneBatchEdit(QStringLiteral("tree populated"));
                if (modelTree_ != nullptr) {
                    modelTree_->expandToDepth(0);
                }
                traceMembraneBatchEdit(QStringLiteral("tree expanded"));
                refreshSceneModelBindings(false);
                traceMembraneBatchEdit(QStringLiteral("scene bindings refreshed"));
                updateTopContextBar();
            }
            markProjectDirty();
            traceMembraneBatchEdit(QStringLiteral("dirty marked"));
            if (failedCount > 0) {
                QMessageBox::warning(this,
                                     QCoreApplication::translate("CGCS", "编辑"),
                                     QCoreApplication::translate("CGCS", "已更新 %1 个膜单元，%2 个膜单元无法更新。")
                                         .arg(updatedCount)
                                         .arg(failedCount));
            }
            return;
        }

        ElementCreationDialog::Result initialValue = lineElementDialogValueFromElement(guiModel_, *firstElement);
        applyLineElementUnitMetadata(guiModel_, firstElement->id, &initialValue);

        ElementCreationDialog dialog(initialValue, this, true);
        dialog.setDialogTitles(QStringLiteral("Batch Edit Elements"),
                               QStringLiteral("Batch Edit Elements"));
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }

        const ElementCreationDialog::Result editResult = dialog.result();
        if (!editResult.overwriteAnalysisType
            && !editResult.overwriteRole
            && !editResult.overwriteForceValue
            && !editResult.overwriteStiffness
            && !editResult.overwriteInitialStrain
            && !editResult.overwriteRhoOverE) {
            QMessageBox::information(this,
                                     QStringLiteral("Edit"),
                                     QStringLiteral("Please enable at least one field to update."));
            return;
        }
        int updatedCount = 0;
        int failedCount = 0;
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
            return;
        }
        gt::model::LineElementBatchUpdate batchUpdate;
        batchUpdate.overwriteAnalysisType = editResult.overwriteAnalysisType;
        batchUpdate.overwriteRole = editResult.overwriteRole;
        batchUpdate.overwriteForceValue = editResult.overwriteForceValue;
        batchUpdate.overwriteStiffness = editResult.overwriteStiffness;
        batchUpdate.overwriteInitialStrain = editResult.overwriteInitialStrain;
        batchUpdate.overwriteRhoOverE = editResult.overwriteRhoOverE;
        batchUpdate.overwriteElasticModulus = editResult.overwriteElasticModulus;
        batchUpdate.overwriteArea = editResult.overwriteArea;
        batchUpdate.overwriteDensity = editResult.overwriteDensity;
        batchUpdate.overwriteFrictionEnabled = false;
        batchUpdate.overwriteFrictionWrapAngles = false;
        batchUpdate.overwriteSection = editResult.overwriteSection;
        batchUpdate.analysisType = editResult.analysisType;
        batchUpdate.role = editResult.role;
        batchUpdate.forceValue = editResult.forceValue;
        batchUpdate.stiffness = editResult.stiffness;
        batchUpdate.initialStrain = editResult.initialStrain;
        batchUpdate.rhoOverE = editResult.rhoOverE;
        batchUpdate.elasticModulus = editResult.elasticModulus;
        batchUpdate.area = editResult.area;
        batchUpdate.density = editResult.density;
        batchUpdate.sectionLibraryKind = editResult.sectionLibraryKind;
        batchUpdate.sectionName = editResult.sectionName;
        batchUpdate.sectionParameters = editResult.sectionParameters;
        const std::vector<int> elementIdsStd(elementIds.begin(), elementIds.end());
        std::vector<int> updatedElementIds;
        updatedCount = guiModel_.updateLineElementsBatch(elementIdsStd, batchUpdate, &failedCount, &updatedElementIds);
        if (updatedCount > 0) {
            std::vector<std::pair<QString, gt::model::UnitInputRecord>> unitRecords;
            unitRecords.reserve(updatedElementIds.size() * 5);
            for (int elementId : updatedElementIds) {
                std::vector<std::pair<QString, gt::model::UnitInputRecord>> elementRecords =
                    lineElementUnitMetadataRecords(elementId,
                                                   editResult,
                                                   editResult.overwriteForceValue,
                                                   editResult.overwriteElasticModulus,
                                                   editResult.overwriteArea,
                                                   editResult.overwriteInitialStrain,
                                                   editResult.overwriteDensity);
                unitRecords.insert(unitRecords.end(),
                                   std::make_move_iterator(elementRecords.begin()),
                                   std::make_move_iterator(elementRecords.end()));
            }
            guiModel_.setUnitInputRecords(unitRecords);
        }

        if (updatedCount <= 0) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("The selected elements could not be updated."));
            return;
        }

        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        if (elementIds.size() >= 500) {
            refreshSceneModelBindings(false);
            refreshViewportSelectionVisuals();
            updateViewportDisplayOptions();
            updateTopContextBar();
        } else {
            refreshModelTreeView();
        }
        markProjectDirty();
        if (failedCount > 0) {
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("Updated %1 element(s). %2 element(s) could not be updated, usually because multi-node elements cannot be changed to a strut.")
                                     .arg(updatedCount)
                                     .arg(failedCount));
        }
        return;
    }

    if (elementIds.size() == 1 && currentModelTreeItemRef().kind != ModelTreeModel::ItemKind::Element) {
        selectModelTreeItems({{ModelTreeModel::ItemKind::Element, elementIds.first()}}, true, true);
    }

    const QVector<int> loadIds = selectedLoadIds();
    if (loadIds.size() > 1) {
        const gt::model::PointLoad* firstLoad = guiModel_.findLoad(loadIds.first());
        if (firstLoad == nullptr) {
            return;
        }

        LoadCreationDialog::Result initialValue;
        initialValue.targetSubnodeId = firstLoad->targetSubnodeId;
        initialValue.loadGroupId = firstLoad->groupId;
        initialValue.force = firstLoad->force;

        LoadCreationDialog dialog(guiModel_, initialValue, this, true);
        dialog.setDialogTitles(QStringLiteral("Batch Edit Loads"),
                               QStringLiteral("Batch Edit Loads"));
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }

        LoadCreationDialog::Result editResult = dialog.result();
        if (!editResult.overwriteGroup
            && !editResult.overwriteFx
            && !editResult.overwriteFy
            && !editResult.overwriteFz) {
            QMessageBox::information(this,
                                     QStringLiteral("Edit"),
                                     QStringLiteral("Please enable at least one field to update."));
            return;
        }

        if (!prepareNonInvalidatingModellingMutation()) {
            return;
        }
        int groupId = 0;
        if (editResult.overwriteGroup) {
            groupId = editResult.loadGroupId;
            if (groupId <= 0) {
                QString groupName = editResult.newLoadGroupName;
                if (groupName.isEmpty()) {
                    groupName = QStringLiteral("Load Group %1").arg(static_cast<int>(guiModel_.loadGroups().size()) + 1);
                }
                groupId = guiModel_.addLoadGroup(groupName, false);
            }
        }

        int updatedCount = 0;
        for (int loadId : loadIds) {
            const gt::model::PointLoad* load = guiModel_.findLoad(loadId);
            if (load == nullptr) {
                continue;
            }
            QVector3D force = load->force;
            if (editResult.overwriteFx) {
                force.setX(editResult.force.x());
            }
            if (editResult.overwriteFy) {
                force.setY(editResult.force.y());
            }
            if (editResult.overwriteFz) {
                force.setZ(editResult.force.z());
            }
            const int targetGroupId = editResult.overwriteGroup ? groupId : load->groupId;
            if (guiModel_.updateLoad(loadId, load->targetSubnodeId, targetGroupId, force)) {
                ++updatedCount;
            }
        }

        if (updatedCount <= 0) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("The selected loads could not be updated."));
            return;
        }

        refreshModelTreeView();
        markProjectDirty();
        return;
    }

    const QVector<int> constraintIds = selectedConstraintIds();
    if (constraintIds.size() > 1) {
        const gt::model::Constraint* firstConstraint = guiModel_.findConstraint(constraintIds.first());
        if (firstConstraint == nullptr) {
            return;
        }

        const bool allSupport = std::all_of(constraintIds.begin(), constraintIds.end(), [this](int id) {
            const gt::model::Constraint* constraint = guiModel_.findConstraint(id);
            return constraint != nullptr
                   && constraint->type.compare(QStringLiteral("Support"), Qt::CaseInsensitive) == 0;
        });
        if (!allSupport) {
            QMessageBox::information(this,
                                     QStringLiteral("Edit"),
                                     QStringLiteral("Batch constraint edit is currently available only for support constraints."));
            return;
        }

        ConstraintCreationDialog::Result initialValue;
        initialValue.typeKey = QStringLiteral("support");
        initialValue.subnodeIds = firstConstraint->subnodeIds;
        initialValue.fixedTranslations = firstConstraint->fixedTranslations;
        initialValue.supportPosition = firstConstraint->prescribedTranslation;
        initialValue.fixedRotations = firstConstraint->fixedRotations;

        ConstraintCreationDialog dialog(guiModel_, initialValue, this);
        dialog.setWindowTitle(QStringLiteral("Edit Constraints"));
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }

        const ConstraintCreationDialog::Result editResult = dialog.result();
        int updatedCount = 0;
        if (!prepareNonInvalidatingModellingMutation()) {
        return;
    }
        for (int constraintId : constraintIds) {
            const gt::model::Constraint* constraint = guiModel_.findConstraint(constraintId);
            if (constraint == nullptr) {
                continue;
            }
            const int targetSubnode = constraint->subnodeIds.empty() ? 0 : constraint->subnodeIds[0];
            const bool ok = guiModel_.updateSupportConstraint(constraintId,
                                                              targetSubnode,
                                                              editResult.fixedTranslations,
                                                              editResult.supportPosition,
                                                              editResult.fixedRotations,
                                                              QVector3D(0.0f, 0.0f, 0.0f));
            if (ok) {
                ++updatedCount;
            }
        }

        if (updatedCount <= 0) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("The selected constraints could not be updated."));
            return;
        }

        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        return;
    }

    const QVector<ModelTreeModel::ItemRef> selectedRefs = currentSelectedItemRefs();
    if (selectedRefs.isEmpty()) {
        QMessageBox::information(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("Please select a node, element, membrane, load, or constraint to edit."));
        return;
    }

    if (selectedRefs.size() == 1
        && selectedRefs.first().kind == ModelTreeModel::ItemKind::SuperElement) {
        openSuperElementDialog(selectedRefs.first().id);
        return;
    }
    if (selectedRefs.size() == 1
        && selectedRefs.first().kind == ModelTreeModel::ItemKind::BeamElement) {
        openBeamElementDialog(selectedRefs.first().id);
        return;
    }

    const bool nodeSelectionOnly =
        selectedRefs.size() > 1
        && std::all_of(selectedRefs.begin(), selectedRefs.end(), [](const ModelTreeModel::ItemRef& itemRef) {
               return itemRef.kind == ModelTreeModel::ItemKind::GeneralizedNode
                      || itemRef.kind == ModelTreeModel::ItemKind::NodeGroup
                      || itemRef.kind == ModelTreeModel::ItemKind::Subnode;
           });
    const QVector<int> ownerIds = nodeSelectionOnly ? selectedOwnerNodeIds() : QVector<int>();
    if (ownerIds.size() > 1) {
        const gt::model::GeneralizedNode* seedNode = guiModel_.findGeneralizedNode(ownerIds.first());
        const QString selectionText = describeOwnerSelection(ownerIds);
        GeneralizedNodeEditDialog dialog(selectionText,
                                         seedNode != nullptr ? seedNode->mass : 0.0f,
                                         seedNode != nullptr ? seedNode->density : 0.0,
                                         this,
                                         true);
        dialog.setBodies(guiModel_, ownerIds);
        dialog.setDialogTitles(QStringLiteral("Batch Edit Nodes"),
                               QStringLiteral("Batch Edit %1").arg(selectionText),
                               QStringLiteral("Apply one generalized-node transform or mass update to all selected nodes."));
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }

        const GeneralizedNodeEditDialog::Result editResult = dialog.result();
        if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Appearance) {
            applyBodyAppearance(dialog.appearanceEditor());
            return;
        }
        const QVector3D center = generalizedNodeEditCenter(guiModel_, ownerIds);
        const QVector3D axis = axisVectorFromName(editResult.axisName);
        const double angleRad = editResult.angleDeg * 3.14159265358979323846 / 180.0;

        int updatedCount = 0;
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
        for (int ownerId : ownerIds) {
            bool success = false;
            if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Rotate) {
                success = guiModel_.rotateGeneralizedNode(ownerId, center, axis, angleRad);
            } else if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Scale) {
                success = guiModel_.scaleGeneralizedNode(ownerId, center, editResult.directionName, editResult.scaleFactor);
            } else if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Mass) {
                success = guiModel_.setGeneralizedNodeMass(ownerId, static_cast<float>(editResult.massValue));
            } else {
                success = guiModel_.setGeneralizedNodeDensity(ownerId, editResult.densityValue);
            }
            if (success) {
                ++updatedCount;
            }
        }

        if (updatedCount <= 0) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("The selected generalized nodes could not be updated."));
            return;
        }

        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        return;
    }

    if (selectedRefs.size() > 1) {
        QMessageBox::information(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("Batch edit currently supports only one component type at a time: nodes, elements, loads, or constraints."));
        return;
    }

    const ModelTreeModel::ItemRef itemRef = currentModelTreeItemRef();
    switch (itemRef.kind) {
    case ModelTreeModel::ItemKind::GeneralizedNode: {
        const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(itemRef.id);
        if (node == nullptr) {
            return;
        }

        GeneralizedNodeEditDialog dialog(node->name, node->mass, node->density, this);
        dialog.setBodies(guiModel_, {itemRef.id});
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }

        const GeneralizedNodeEditDialog::Result editResult = dialog.result();
        if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Appearance) {
            applyBodyAppearance(dialog.appearanceEditor());
            return;
        }
        const QVector3D center = generalizedNodeEditCenter(guiModel_, QVector<int>{itemRef.id});

        bool success = false;
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
        if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Rotate) {
            if (isSinglePointGeneralizedNode(*node)) {
                success = true;
            } else {
                success = guiModel_.rotateGeneralizedNode(itemRef.id,
                                                          center,
                                                          axisVectorFromName(editResult.axisName),
                                                          editResult.angleDeg * 3.14159265358979323846 / 180.0);
            }
        } else if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Scale) {
            if (isSinglePointGeneralizedNode(*node)) {
                success = true;
            } else {
                success = guiModel_.scaleGeneralizedNode(itemRef.id,
                                                         center,
                                                         editResult.directionName,
                                                         editResult.scaleFactor);
            }
        } else if (editResult.mode == GeneralizedNodeEditDialog::EditMode::Mass) {
            success = guiModel_.setGeneralizedNodeMass(itemRef.id, static_cast<float>(editResult.massValue));
        } else {
            success = guiModel_.setGeneralizedNodeDensity(itemRef.id, editResult.densityValue);
        }

        if (!success) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("The selected generalized node could not be updated."));
            return;
        }

        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::Subnode: {
        const gt::model::Subnode* subnode = guiModel_.findSubnode(itemRef.id);
        if (subnode == nullptr) {
            return;
        }
        // “启用”指可交互（可连单元、参加拓扑优化）；停用会一并删除引用它的单元、约束、荷载。
        const bool wasInteractive = guiModel_.isInteractiveSubnode(itemRef.id);
        SubnodeEditDialog dialog(subnode->name, subnode->localCoord, wasInteractive, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        const SubnodeEditDialog::Result editResult = dialog.result();
        if (wasInteractive && !editResult.active) {
            const gt::model::SubnodeDependencySummary dependencies = guiModel_.subnodeDependencies({itemRef.id});
            if (dependencies.total() > 0
                && QMessageBox::question(this,
                                         QCoreApplication::translate("CGCS", "编辑子节点"),
                                         QCoreApplication::translate("CGCS", "该子节点连接着 %1 个单元/约束/荷载，停用后将一并删除。是否继续？")
                                             .arg(dependencies.total()))
                       != QMessageBox::Yes) {
                return;
            }
        }
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
        subnode = guiModel_.findSubnode(itemRef.id);
        if (subnode == nullptr) {
            return;
        }
        guiModel_.updateSubnode(itemRef.id,
                                editResult.name.isEmpty() ? subnode->name : editResult.name,
                                editResult.coord,
                                subnode->active);
        if (editResult.active != wasInteractive) {
            guiModel_.setSubnodesActive({itemRef.id}, editResult.active);
        }
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::Element: {
        const gt::model::Element* element = guiModel_.findElement(itemRef.id);
        if (element == nullptr) {
            return;
        }
        if (gt::model::isAxialSpring(*element)) {
            openAxialSpringDialog(itemRef.id);
            return;
        }
        if (gt::model::isContactElement(*element)) {
            openContactElementDialog(itemRef.id);
            return;
        }
        if (gt::model::isMembraneElement(*element)) {
            const gt::model::Element safeElement = sanitizedMembraneElementForEdit(*element);
            MembraneElementDialog::Result initialValue;
            initialValue.analysisType = safeElement.analysisType;
            initialValue.forceValue = safeElement.forceValue;
            initialValue.stiffness = safeElement.stiffness;
            initialValue.poissonRatio = safeElement.poissonRatio;
            initialValue.rhoOverE = safeElement.rhoOverE;
            initialValue.elasticModulus = safeElement.elasticModulus;
            initialValue.thickness = safeElement.thickness;
            initialValue.density = safeElement.density;
            initialValue.materialModel = safeElement.membraneMaterialModel;
            initialValue.membraneE1 = safeElement.membraneE1;
            initialValue.membraneE2 = safeElement.membraneE2;
            initialValue.membraneG12 = safeElement.membraneG12;
            initialValue.membraneNu12 = safeElement.membraneNu12;
            initialValue.membraneMaterialAngle = safeElement.membraneMaterialAngle;
            initialValue.resetReferenceMetricToCurrent = false;
            MembraneElementDialog dialog(initialValue, this);
            dialog.setDialogTitles(QStringLiteral("Edit Membrane"),
                                   QStringLiteral("Edit Membrane"));
            if (dialog.exec() != QDialog::Accepted) {
                return;
            }
            const MembraneElementDialog::Result editResult = dialog.result();
            std::array<double, 3> referenceMetric = element->referenceMetric;
            if (editResult.analysisType == 1
                && editResult.resetReferenceMetricToCurrent
                && !guiModel_.membraneReferenceMetricFromCurrent(element->subnodeIds, &referenceMetric)) {
                QMessageBox::warning(this,
                                     QStringLiteral("Edit"),
                                     QStringLiteral("The current membrane geometry is degenerate and cannot be used as a reference shape."));
                return;
            }
            if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
            if (!guiModel_.updateMembraneElement(itemRef.id,
                                                 editResult.analysisType,
                                                 editResult.stiffness,
                                                 editResult.forceValue,
                                                 editResult.poissonRatio,
                                                 referenceMetric,
                                                 editResult.rhoOverE,
                                                 editResult.elasticModulus,
                                                 editResult.thickness,
                                                 editResult.density)) {
                QMessageBox::warning(this,
                                     QStringLiteral("Edit"),
                                     QStringLiteral("This membrane element could not be updated."));
                discardLatestModellingUndoSnapshot();
                return;
            }
            guiModel_.updateMembraneMaterialModel(itemRef.id,
                                                  editResult.materialModel,
                                                  editResult.membraneE1,
                                                  editResult.membraneE2,
                                                  editResult.membraneG12,
                                                  editResult.membraneNu12,
                                                  editResult.membraneMaterialAngle);
            resetTopologyDesignState();
            resetParameterDesignState();
            resetShapeDesignState();
            refreshModelTreeView();
            markProjectDirty();
            return;
        }
        ElementCreationDialog::Result initialValue = lineElementDialogValueFromElement(guiModel_, *element);
        applyLineElementUnitMetadata(guiModel_, element->id, &initialValue);
        ElementCreationDialog dialog(initialValue, this);
        dialog.setDialogTitles(QStringLiteral("Edit Element"),
                               QStringLiteral("Edit Element"));
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        const ElementCreationDialog::Result editResult = dialog.result();
        const bool clearStaleSection =
            sectionMetadataSame(element->sectionLibraryKind,
                                element->sectionName,
                                element->sectionParameters,
                                editResult.sectionLibraryKind,
                                editResult.sectionName,
                                editResult.sectionParameters)
            && (sectionMaterialValueChanged(element->elasticModulus, editResult.elasticModulus)
                || sectionMaterialValueChanged(element->area, editResult.area));
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
        const double restLength = editResult.analysisType == 1
                                      ? gt::model::restLengthFromInitialStrain(
                                            guiModel_.lineElementLengthPrecise(*element),
                                            editResult.initialStrain)
                                      : 0.0;
        if (editResult.analysisType == 1 && restLength <= 0.0) {
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("Initial strain must be greater than -1 and the current element length must be positive."));
            return;
        }
        if (!guiModel_.updateElement(itemRef.id,
                                     editResult.analysisType,
                                     editResult.role,
                                     editResult.stiffness,
                                     restLength,
                                     editResult.forceValue,
                                     editResult.rhoOverE)
            || !guiModel_.updateElementMaterial(itemRef.id,
                                                editResult.elasticModulus,
                                                editResult.area,
                                                editResult.density)) {
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("This element could not be updated. Multi-node elements cannot be changed to a strut."));
            discardLatestModellingUndoSnapshot();
            return;
        }
        guiModel_.setLineElementSection(itemRef.id,
                                        clearStaleSection ? QString() : editResult.sectionLibraryKind,
                                        clearStaleSection ? QString() : editResult.sectionName,
                                        clearStaleSection ? QJsonObject() : editResult.sectionParameters);
        storeLineElementUnitMetadata(guiModel_,
                                     itemRef.id,
                                     editResult,
                                     true,
                                     true,
                                     true,
                                     true,
                                     true);
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::Load: {
        const gt::model::PointLoad* load = guiModel_.findLoad(itemRef.id);
        if (load == nullptr) {
            return;
        }
        LoadCreationDialog::Result initialValue;
        initialValue.targetSubnodeId = load->targetSubnodeId;
        initialValue.loadGroupId = load->groupId;
        initialValue.force = load->force;
        LoadCreationDialog dialog(guiModel_, initialValue, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        LoadCreationDialog::Result editResult = dialog.result();
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
        int groupId = editResult.loadGroupId;
        if (groupId <= 0) {
            QString groupName = editResult.newLoadGroupName;
            if (groupName.isEmpty()) {
                groupName = QStringLiteral("Load Group %1").arg(static_cast<int>(guiModel_.loadGroups().size()) + 1);
            }
            groupId = guiModel_.addLoadGroup(groupName, false);
        }
        guiModel_.updateLoad(itemRef.id, editResult.targetSubnodeId, groupId, editResult.force);
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::LineLoad: {
        const gt::model::LineLoad* load = guiModel_.findLineLoad(itemRef.id);
        if (load == nullptr) {
            return;
        }
        LoadCreationDialog::Result initialValue;
        initialValue.loadGroupId = load->groupId;
        initialValue.force = load->load;
        LoadCreationDialog dialog(guiModel_, initialValue, this);
        dialog.setDialogTitles(QStringLiteral("编辑线荷载"), QStringLiteral("编辑线荷载"));
        dialog.setComponentQuantity(gt::units::Quantity::DistributedLineLoad);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        LoadCreationDialog::Result editResult = dialog.result();
        if (!prepareNonInvalidatingModellingMutation()) {
            return;
        }
        int groupId = editResult.loadGroupId;
        if (groupId <= 0) {
            QString groupName = editResult.newLoadGroupName;
            if (groupName.isEmpty()) {
                groupName = QCoreApplication::translate("CGCS", "荷载组 %1").arg(static_cast<int>(guiModel_.loadGroups().size()) + 1);
            }
            groupId = guiModel_.addLoadGroup(groupName, false);
        }
        guiModel_.updateLineLoad(itemRef.id, groupId, editResult.force);
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::SurfaceLoad: {
        const gt::model::SurfaceLoad* load = guiModel_.findSurfaceLoad(itemRef.id);
        if (load == nullptr) {
            return;
        }
        LoadCreationDialog::Result initialValue;
        initialValue.targetSubnodeId = load->projectedHullSubnodeIds.empty()
                                           ? (load->targetSubnodeIds.empty() ? 0 : load->targetSubnodeIds.front())
                                           : load->projectedHullSubnodeIds.front();
        initialValue.loadGroupId = load->groupId;
        initialValue.force = load->load;
        LoadCreationDialog dialog(guiModel_, initialValue, this);
        dialog.setDialogTitles(QStringLiteral("编辑面荷载"), QStringLiteral("编辑面荷载"));
        dialog.setComponentQuantity(gt::units::Quantity::SurfaceLoad);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        LoadCreationDialog::Result editResult = dialog.result();
        if (!prepareNonInvalidatingModellingMutation()) {
            return;
        }
        int groupId = editResult.loadGroupId;
        if (groupId <= 0) {
            QString groupName = editResult.newLoadGroupName;
            if (groupName.isEmpty()) {
                groupName = QCoreApplication::translate("CGCS", "荷载组 %1").arg(static_cast<int>(guiModel_.loadGroups().size()) + 1);
            }
            groupId = guiModel_.addLoadGroup(groupName, false);
        }
        guiModel_.updateSurfaceLoad(itemRef.id, groupId, editResult.force);
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::InflationLoad: {
        const gt::model::InflationLoad* load = guiModel_.findInflationLoad(itemRef.id);
        if (load == nullptr) {
            return;
        }

        QDialog dialog(this);
        dialog.setWindowTitle(QCoreApplication::translate("CGCS", "编辑充气荷载"));
        auto* layout = new QVBoxLayout(&dialog);
        auto* form = new QFormLayout();
        auto* groupCombo = new QComboBox(&dialog);
        groupCombo->addItem(QCoreApplication::translate("CGCS", "新建荷载组"), 0);
        for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
            if (group.autoGenerated) {
                continue;
            }
            groupCombo->addItem(group.name.isEmpty() ? QCoreApplication::translate("CGCS", "荷载组 %1").arg(group.id) : group.name,
                                group.id);
        }
        const int groupIndex = groupCombo->findData(load->groupId);
        if (groupIndex >= 0) {
            groupCombo->setCurrentIndex(groupIndex);
        }
        auto* modeCombo = new QComboBox(&dialog);
        modeCombo->addItem(QCoreApplication::translate("CGCS", "恒定压差"), static_cast<int>(gt::model::InflationPressureMode::ConstantPressure));
        modeCombo->addItem(QCoreApplication::translate("CGCS", "封闭气体"), static_cast<int>(gt::model::InflationPressureMode::SealedGas));
        modeCombo->setCurrentIndex(modeCombo->findData(static_cast<int>(load->pressureMode)));
        auto* pressureSpin = new gt::ui::UnitValueWidget(gt::units::Quantity::SurfaceLoad, &dialog);
        pressureSpin->setRange(-1.0e9, 1.0e9);
        pressureSpin->setDecimals(6);
        pressureSpin->setUnitId(QStringLiteral("kPa"));
        pressureSpin->setSiValue(load->initialGaugePressure);
        auto* externalPressureSpin = new QDoubleSpinBox(&dialog);
        externalPressureSpin->setRange(0.0, 1.0e9);
        externalPressureSpin->setDecimals(6);
        externalPressureSpin->setValue(load->externalPressure);
        double currentVolume = 0.0;
        QString initialVolumeError;
        const bool hasCurrentVolume =
            guiModel_.inflationCavityVolume(load->targetMembraneElementIds,
                                            load->closureMode,
                                            &currentVolume,
                                            &initialVolumeError);
        auto* referenceVolumeDeltaSpin = new QDoubleSpinBox(&dialog);
        referenceVolumeDeltaSpin->setRange(-1.0e12, 1.0e12);
        referenceVolumeDeltaSpin->setDecimals(9);
        referenceVolumeDeltaSpin->setValue(hasCurrentVolume ? load->referenceVolume - currentVolume : 0.0);
        auto* temperatureSpin = new QDoubleSpinBox(&dialog);
        temperatureSpin->setRange(1.0, 1.0e5);
        temperatureSpin->setDecimals(3);
        temperatureSpin->setValue(load->gasTemperature);
        auto* regularizationSpin = new QDoubleSpinBox(&dialog);
        regularizationSpin->setRange(0.0, 1.0e12);
        regularizationSpin->setDecimals(12);
        regularizationSpin->setValue(load->volumeRegularization);
        auto* closureCombo = new QComboBox(&dialog);
        closureCombo->addItem(QCoreApplication::translate("CGCS", "闭合膜壳"), static_cast<int>(gt::model::InflationClosureMode::ClosedSurface));
        closureCombo->addItem(QCoreApplication::translate("CGCS", "自动平面封底"), static_cast<int>(gt::model::InflationClosureMode::AutoPlanarCap));
        closureCombo->setCurrentIndex(closureCombo->findData(static_cast<int>(load->closureMode)));
        auto* reverseCheck = new QCheckBox(QCoreApplication::translate("CGCS", "反向"), &dialog);
        reverseCheck->setChecked(load->reverseDirection);
        auto* volumeInfoLabel = new QLabel(&dialog);
        volumeInfoLabel->setWordWrap(true);
        const auto refreshVolumeInfo = [this,
                                        load,
                                        closureCombo,
                                        referenceVolumeDeltaSpin,
                                        volumeInfoLabel]() {
            double volume = 0.0;
            QString volumeError;
            const auto closureMode =
                static_cast<gt::model::InflationClosureMode>(closureCombo->currentData().toInt());
            if (!guiModel_.inflationCavityVolume(load->targetMembraneElementIds,
                                                 closureMode,
                                                 &volume,
                                                 &volumeError)) {
                volumeInfoLabel->setText(
                    QCoreApplication::translate("CGCS", "当前体积：无法计算（%1）").arg(volumeError));
                return;
            }
            const double volumeDelta = referenceVolumeDeltaSpin->value();
            volumeInfoLabel->setText(
                QCoreApplication::translate("CGCS", "当前体积：%1 m3\n体积差 ΔV：%2 m3\n参考体积：%3 m3")
                    .arg(volume, 0, 'g', 9)
                    .arg(volumeDelta, 0, 'g', 9)
                    .arg(volume + volumeDelta, 0, 'g', 9));
        };
        form->addRow(QCoreApplication::translate("CGCS", "荷载组"), groupCombo);
        form->addRow(QCoreApplication::translate("CGCS", "模式"), modeCombo);
        form->addRow(QCoreApplication::translate("CGCS", "初始压差"), pressureSpin);
        form->addRow(QCoreApplication::translate("CGCS", "外界压力 Pa"), externalPressureSpin);
        form->addRow(QCoreApplication::translate("CGCS", "体积差 ΔV m3"), referenceVolumeDeltaSpin);
        form->addRow(QCoreApplication::translate("CGCS", "温度 K"), temperatureSpin);
        form->addRow(QCoreApplication::translate("CGCS", "体积正则 m3"), regularizationSpin);
        form->addRow(QCoreApplication::translate("CGCS", "封闭方式"), closureCombo);
        form->addRow(QCoreApplication::translate("CGCS", "方向"), reverseCheck);
        form->addRow(volumeInfoLabel);
        layout->addLayout(form);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
        layout->addWidget(buttons);
        connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        connect(closureCombo, &QComboBox::currentIndexChanged, &dialog, refreshVolumeInfo);
        connect(referenceVolumeDeltaSpin,
                qOverload<double>(&QDoubleSpinBox::valueChanged),
                &dialog,
                refreshVolumeInfo);
        const auto refreshModeState = [form,
                                       modeCombo,
                                       externalPressureSpin,
                                       referenceVolumeDeltaSpin,
                                       temperatureSpin,
                                       regularizationSpin,
                                       volumeInfoLabel]() {
            const bool sealedGas =
                static_cast<gt::model::InflationPressureMode>(modeCombo->currentData().toInt())
                == gt::model::InflationPressureMode::SealedGas;
            for (QWidget* widget : {static_cast<QWidget*>(externalPressureSpin),
                                    static_cast<QWidget*>(referenceVolumeDeltaSpin),
                                    static_cast<QWidget*>(temperatureSpin),
                                    static_cast<QWidget*>(regularizationSpin),
                                    static_cast<QWidget*>(volumeInfoLabel)}) {
                widget->setVisible(sealedGas);
                if (QWidget* label = form->labelForField(widget); label != nullptr) {
                    label->setVisible(sealedGas);
                }
            }
        };
        connect(modeCombo, &QComboBox::currentIndexChanged, &dialog, [refreshModeState, refreshVolumeInfo]() {
            refreshModeState();
            refreshVolumeInfo();
        });
        refreshModeState();
        refreshVolumeInfo();
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        if (!prepareNonInvalidatingModellingMutation()) {
            return;
        }
        int groupId = groupCombo->currentData().toInt();
        if (groupId <= 0) {
            groupId = guiModel_.addLoadGroup(QCoreApplication::translate("CGCS", "荷载组 %1")
                                                 .arg(static_cast<int>(guiModel_.loadGroups().size()) + 1),
                                             false);
        }
        const auto pressureMode =
            static_cast<gt::model::InflationPressureMode>(modeCombo->currentData().toInt());
        const auto closureMode =
            static_cast<gt::model::InflationClosureMode>(closureCombo->currentData().toInt());
        double referenceVolume = 0.0;
        if (pressureMode == gt::model::InflationPressureMode::SealedGas) {
            double latestCurrentVolume = 0.0;
            QString volumeError;
            if (!guiModel_.inflationCavityVolume(load->targetMembraneElementIds,
                                                 closureMode,
                                                 &latestCurrentVolume,
                                                 &volumeError)) {
                discardLatestModellingUndoSnapshot();
                QMessageBox::warning(this,
                                     QCoreApplication::translate("CGCS", "编辑"),
                                     volumeError.isEmpty() ? QCoreApplication::translate("CGCS", "无法计算当前气室体积。") : volumeError);
                return;
            }
            referenceVolume = latestCurrentVolume + referenceVolumeDeltaSpin->value();
            if (!(referenceVolume > 1.0e-8)) {
                discardLatestModellingUndoSnapshot();
                QMessageBox::warning(this,
                                     QCoreApplication::translate("CGCS", "编辑"),
                                     QCoreApplication::translate("CGCS", "封闭气体荷载要求 当前体积 + 体积差 > 0。"));
                return;
            }
        }
        QString error;
        if (!guiModel_.updateInflationLoad(itemRef.id,
                                           groupId,
                                           pressureMode,
                                           pressureSpin->siValue(),
                                           externalPressureSpin->value(),
                                           referenceVolume,
                                           temperatureSpin->value(),
                                           regularizationSpin->value(),
                                           closureMode,
                                           reverseCheck->isChecked(),
                                           &error)) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QCoreApplication::translate("CGCS", "编辑"),
                                 error.isEmpty() ? QCoreApplication::translate("CGCS", "选中的充气荷载无法更新。") : error);
            return;
        }
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::TemperatureLoad: {
        const gt::model::TemperatureLoad* load = guiModel_.findTemperatureLoad(itemRef.id);
        if (load == nullptr) {
            return;
        }

        QDialog dialog(this);
        dialog.setWindowTitle(QCoreApplication::translate("CGCS", "\u7f16\u8f91\u6e29\u5ea6\u8377\u8f7d"));
        auto* layout = new QVBoxLayout(&dialog);
        auto* form = new QFormLayout();
        auto* groupCombo = new QComboBox(&dialog);
        groupCombo->addItem(QCoreApplication::translate("CGCS", "\u65b0\u5efa\u8377\u8f7d\u7ec4"), 0);
        for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
            if (group.autoGenerated) {
                continue;
            }
            groupCombo->addItem(group.name.isEmpty() ? QStringLiteral("Load Group %1").arg(group.id) : group.name,
                                group.id);
        }
        const int groupIndex = groupCombo->findData(load->groupId);
        if (groupIndex >= 0) {
            groupCombo->setCurrentIndex(groupIndex);
        }
        auto* dTSpin = new QDoubleSpinBox(&dialog);
        dTSpin->setDecimals(6);
        dTSpin->setRange(-1.0e9, 1.0e9);
        dTSpin->setValue(load->deltaTemperature);
        auto* alphaSpin = new QDoubleSpinBox(&dialog);
        alphaSpin->setDecimals(12);
        alphaSpin->setRange(-1.0, 1.0);
        alphaSpin->setSingleStep(1.0e-6);
        alphaSpin->setValue(load->thermalExpansionCoefficient);
        form->addRow(QCoreApplication::translate("CGCS", "\u8377\u8f7d\u7ec4"), groupCombo);
        form->addRow(QStringLiteral("dT"), dTSpin);
        form->addRow(QStringLiteral("alpha"), alphaSpin);
        layout->addLayout(form);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
        layout->addWidget(buttons);
        connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        if (!prepareNonInvalidatingModellingMutation()) {
            return;
        }
        int groupId = groupCombo->currentData().toInt();
        if (groupId <= 0) {
            groupId = guiModel_.addLoadGroup(QCoreApplication::translate("CGCS", "\u8377\u8f7d\u7ec4 %1")
                                                 .arg(static_cast<int>(guiModel_.loadGroups().size()) + 1),
                                             false);
        }
        QString error;
        if (!guiModel_.updateTemperatureLoad(itemRef.id,
                                             groupId,
                                             dTSpin->value(),
                                             alphaSpin->value(),
                                             &error)) {
            discardLatestModellingUndoSnapshot();
            QMessageBox::warning(this,
                                 QStringLiteral("Edit"),
                                 error.isEmpty() ? QStringLiteral("The selected temperature load could not be updated.") : error);
            return;
        }
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    case ModelTreeModel::ItemKind::Constraint: {
        const gt::model::Constraint* constraint = guiModel_.findConstraint(itemRef.id);
        if (constraint == nullptr) {
            return;
        }
        ConstraintCreationDialog::Result initialValue;
        initialValue.typeKey = constraint->type.trimmed().toLower();
        initialValue.stiffness = constraint->stiffness;
        initialValue.motors = constraint->motors;
        initialValue.subnodeIds = constraint->subnodeIds;
        initialValue.fixedTranslations = constraint->fixedTranslations;
        initialValue.supportPosition = constraint->prescribedTranslation;
        initialValue.fixedRotations = constraint->fixedRotations;
        ConstraintCreationDialog dialog(guiModel_, initialValue, this);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        const ConstraintCreationDialog::Result editResult = dialog.result();
        const gt::model::ConstraintValidationResult validation =
            gt::model::ConstraintValidationService::validate(guiModel_,
                                                             editResult.typeKey,
                                                             editResult.subnodeIds,
                                                             editResult.fixedTranslations,
                                                             editResult.fixedRotations,
                                                             editResult.stiffness);
        if (!validation.success) {
            QMessageBox::warning(this, QStringLiteral("Edit Constraint"), validation.message);
            return;
        }
        if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
        const QString typeKey = editResult.typeKey.trimmed().toLower();
        if (typeKey == QStringLiteral("support")) {
            guiModel_.updateSupportConstraint(itemRef.id,
                                             editResult.subnodeIds.empty() ? 0 : editResult.subnodeIds.front(),
                                             editResult.fixedTranslations,
                                             editResult.supportPosition,
                                             editResult.fixedRotations,
                                             QVector3D(0.0f, 0.0f, 0.0f));
        } else if (typeKey == QStringLiteral("spherical")) {
            guiModel_.updateSphericalConstraint(itemRef.id, editResult.subnodeIds[0],
                                                editResult.subnodeIds[1], editResult.stiffness);
        } else if (typeKey == QStringLiteral("revolute")) {
            guiModel_.updateRevoluteConstraint(itemRef.id, editResult.subnodeIds, editResult.stiffness);
        } else if (typeKey == QStringLiteral("cylindrical")) {
            guiModel_.updateCylindricalConstraint(itemRef.id, editResult.subnodeIds, editResult.stiffness);
        } else if (typeKey == QStringLiteral("prismatic")) {
            guiModel_.updatePrismaticConstraint(itemRef.id, editResult.subnodeIds, editResult.stiffness);
        }
        guiModel_.setConstraintMotors(itemRef.id, editResult.motors);
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
        return;
    }
    default:
        QMessageBox::information(this,
                                 QStringLiteral("Edit"),
                                 QStringLiteral("The selected item is not editable yet in the C++ port."));
        return;
    }
}

void MainWindow::handleDeleteSelection() {
    if (currentWorkspaceTab_ == DesignTab) {
        gt::design::ParameterDesignTask* task = selectedParameterDesignTask();
        if (task == nullptr) {
            return;
        }
        const int taskId = task->id;
        gt::design::ParameterDesignState& designState = currentDesignState();
        const int taskIdx = gt::design::findTaskIndex(designState, taskId);
        if (taskIdx < 0) {
            return;
        }

        // 必须确认：Delete/Backspace 很容易误触，而该操作会清空整个工作流的
        // 运行结果并把设计模型退回建模基线（被删的固定步骤随后会被 ensure 补建）。
        const QMessageBox::StandardButton choice = QMessageBox::question(
            this,
            QCoreApplication::translate("CGCS", "删除设计任务"),
            QCoreApplication::translate("CGCS", "删除“%1”会重置该设计流程的全部任务结果，并把设计模型退回建模基线。是否继续？")
                .arg(task->name.trimmed().isEmpty() ? task->stepKey : task->name),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);
        if (choice != QMessageBox::Yes) {
            return;
        }

        designState.tasks.remove(taskIdx);
        gt::design::resetRuntime(designState, true);
        clearDesignedModelOwnedBy(currentDesignWorkflowKey());
        resetDesignedModelToModellingBaseline();
        clearAnalysisResultsAfterDesignMutation();
        refreshTaskTreeView();
        refreshSceneModelBindings();
        updateDesignTreeUi();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("Deleted design task. Designed model reset to modelling baseline."));
        return;
    }

    if (currentWorkspaceTab_ == AnalysisTab) {
        gt::analysis::AnalysisTask* task = selectedAnalysisTask();
        if (task == nullptr) {
            return;
        }
        const int taskId = task->id;
        const int taskIdx = gt::analysis::findTaskIndex(analysisTaskState_, taskId);
        if (taskIdx < 0) {
            return;
        }
        analysisTaskState_.tasks.remove(taskIdx);
        refreshTaskTreeView();
        refreshSceneModelBindings();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("Deleted analysis task."));
        return;
    }

    QVector<ModelTreeModel::ItemRef> itemRefs = currentSelectedItemRefs();
    const bool hasTreeSelection = !itemRefs.isEmpty();
    const QVector<int> groupedElementIds = selectedElementIds();
    const QVector<int> selectedBeamElementIdsValue = selectedBeamElementIds();
    const QVector<int> selectedConstraintIdsValue = selectedConstraintIds();
    if (!hasTreeSelection
        && (!selectedBeamElementIdsValue.isEmpty() || !selectedConstraintIdsValue.isEmpty())) {
        itemRefs.reserve(selectedBeamElementIdsValue.size() + selectedConstraintIdsValue.size());
        for (int beamElementId : selectedBeamElementIdsValue) {
            if (beamElementId > 0) {
                itemRefs.push_back({ModelTreeModel::ItemKind::BeamElement, beamElementId});
            }
        }
        for (int constraintId : selectedConstraintIdsValue) {
            if (constraintId > 0) {
                itemRefs.push_back({ModelTreeModel::ItemKind::Constraint, constraintId});
            }
        }
    }
    if (itemRefs.isEmpty() && groupedElementIds.isEmpty()) {
        return;
    }
    const QVector<int> selectedElementGroupIdsValue = selectedElementGroupIds();

    int generalizedNodeCount = 0;
    int nodeGroupCount = 0;
    int subnodeCount = 0;
    int elementCount = 0;
    int elementGroupCount = 0;
    int loadGroupCount = 0;
    int loadCount = 0;
    int constraintCount = 0;
    int superElementCount = 0;
    int beamElementCount = 0;
    for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
        switch (itemRef.kind) {
        case ModelTreeModel::ItemKind::GeneralizedNode: ++generalizedNodeCount; break;
        case ModelTreeModel::ItemKind::NodeGroup: ++nodeGroupCount; break;
        case ModelTreeModel::ItemKind::Subnode: ++subnodeCount; break;
        case ModelTreeModel::ItemKind::Element: ++elementCount; break;
        case ModelTreeModel::ItemKind::ElementGroup: ++elementGroupCount; break;
        case ModelTreeModel::ItemKind::LoadGroup: ++loadGroupCount; break;
        case ModelTreeModel::ItemKind::Load: ++loadCount; break;
        case ModelTreeModel::ItemKind::LineLoad: ++loadCount; break;
        case ModelTreeModel::ItemKind::SurfaceLoad: ++loadCount; break;
        case ModelTreeModel::ItemKind::TemperatureLoad: ++loadCount; break;
        case ModelTreeModel::ItemKind::InflationLoad: ++loadCount; break;
        case ModelTreeModel::ItemKind::Constraint: ++constraintCount; break;
        case ModelTreeModel::ItemKind::SuperElement: ++superElementCount; break;
        case ModelTreeModel::ItemKind::BeamElement: ++beamElementCount; break;
        default: break;
        }
    }

    QStringList summary;
    if (generalizedNodeCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个节点").arg(generalizedNodeCount);
    if (nodeGroupCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个节点分组").arg(nodeGroupCount);
    if (subnodeCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个子节点").arg(subnodeCount);
    if (!groupedElementIds.isEmpty()) {
        summary << QCoreApplication::translate("CGCS", "%1 个单元").arg(groupedElementIds.size());
    } else if (elementCount > 0) {
        summary << QCoreApplication::translate("CGCS", "%1 个单元").arg(elementCount);
    }
    if (elementGroupCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个单元分组").arg(elementGroupCount);
    if (loadGroupCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个荷载分组").arg(loadGroupCount);
    if (loadCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个荷载").arg(loadCount);
    if (constraintCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个约束").arg(constraintCount);
    if (beamElementCount > 0) summary << QCoreApplication::translate("CGCS", "%1 个梁单元").arg(beamElementCount);

    const bool elementsOnly = (!groupedElementIds.isEmpty() || elementCount > 0)
                              && generalizedNodeCount == 0
                              && nodeGroupCount == 0
                              && subnodeCount == 0
                              && loadGroupCount == 0
                              && loadCount == 0
                              && constraintCount == 0
                              && superElementCount == 0
                              && beamElementCount == 0;
    const bool loadsOnly = groupedElementIds.isEmpty()
                           && generalizedNodeCount == 0
                           && nodeGroupCount == 0
                           && subnodeCount == 0
                           && elementCount == 0
                           && elementGroupCount == 0
                           && (loadGroupCount > 0 || loadCount > 0)
                           && constraintCount == 0
                           && superElementCount == 0
                           && beamElementCount == 0;
    if (!elementsOnly) {
        const QMessageBox::StandardButton choice =
            QMessageBox::question(this,
                                  QCoreApplication::translate("CGCS", "删除"),
                                  QCoreApplication::translate("CGCS", "删除选中的对象？\n%1").arg(summary.join(QStringLiteral("，"))));
        if (choice != QMessageBox::Yes) {
            return;
        }
    }

    int removedCount = 0;
    if (loadsOnly) {
        if (!prepareNonInvalidatingModellingMutation()) {
            return;
        }
    } else if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }

    auto removeByKind = [&](ModelTreeModel::ItemKind kind, auto remover) {
        for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
            if (itemRef.kind != kind || itemRef.id <= 0) {
                continue;
            }
            if (remover(itemRef.id)) {
                ++removedCount;
            }
        }
    };

    removeByKind(ModelTreeModel::ItemKind::Load, [this](int id) { return guiModel_.removeLoad(id); });
    removeByKind(ModelTreeModel::ItemKind::LineLoad,
                 [this](int id) { return guiModel_.removeLineLoad(id); });
    removeByKind(ModelTreeModel::ItemKind::SurfaceLoad,
                 [this](int id) { return guiModel_.removeSurfaceLoad(id); });
    removeByKind(ModelTreeModel::ItemKind::TemperatureLoad,
                 [this](int id) { return guiModel_.removeTemperatureLoad(id); });
    removeByKind(ModelTreeModel::ItemKind::InflationLoad,
                 [this](int id) { return guiModel_.removeInflationLoad(id); });
    removeByKind(ModelTreeModel::ItemKind::Constraint, [this](int id) { return guiModel_.removeConstraint(id); });
    removeByKind(ModelTreeModel::ItemKind::SuperElement, [this](int id) { return guiModel_.removeSuperElement(id); });

    QVector<int> beamElementIdsToRemove;
    beamElementIdsToRemove.reserve(itemRefs.size());
    for (const ModelTreeModel::ItemRef& itemRef : itemRefs) {
        if (itemRef.kind == ModelTreeModel::ItemKind::BeamElement && itemRef.id > 0) {
            beamElementIdsToRemove.push_back(itemRef.id);
        }
    }
    removedCount += guiModel_.removeBeamElements(beamElementIdsToRemove);
    removedCount += guiModel_.removeElements(groupedElementIds);

    for (int groupId : selectedElementGroupIdsValue) {
        if (guiModel_.removeElementGroup(groupId)) {
            ++removedCount;
        }
    }
    removeByKind(ModelTreeModel::ItemKind::Subnode, [this](int id) { return guiModel_.removeSubnode(id); });
    removeByKind(ModelTreeModel::ItemKind::GeneralizedNode, [this](int id) { return guiModel_.removeGeneralizedNode(id); });
    removeByKind(ModelTreeModel::ItemKind::NodeGroup, [this](int id) { return guiModel_.removeNodeGroup(id); });
    removeByKind(ModelTreeModel::ItemKind::LoadGroup, [this](int id) { return guiModel_.removeLoadGroup(id); });

    if (removedCount <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QStringLiteral("Delete"),
                             QStringLiteral("The selected item(s) could not be deleted."));
        return;
    }

    clearViewportSelection();
    if (!loadsOnly) {
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
    }
    refreshModelTreeView();
    markProjectDirty();
}

void MainWindow::handleDeleteUnusedNodes() {
    if (currentWorkspaceTab_ != ModellingTab) {
        return;
    }

    std::unordered_set<int> elementSubnodeIds;
    for (const gt::model::Element& element : guiModel_.elements()) {
        for (int subnodeId : element.subnodeIds) {
            if (subnodeId > 0) {
                elementSubnodeIds.insert(subnodeId);
            }
        }
    }
    for (const gt::model::SuperElement& superElement : guiModel_.superElements()) {
        for (int subnodeId : superElement.subnodeIds) {
            if (subnodeId > 0) {
                elementSubnodeIds.insert(subnodeId);
            }
        }
    }
    for (const gt::model::BeamElement& beamElement : guiModel_.beamElements()) {
        if (beamElement.startSubnodeId > 0) {
            elementSubnodeIds.insert(beamElement.startSubnodeId);
        }
        if (beamElement.endSubnodeId > 0) {
            elementSubnodeIds.insert(beamElement.endSubnodeId);
        }
    }

    QVector<int> unusedNodeIds;
    unusedNodeIds.reserve(static_cast<int>(guiModel_.generalizedNodes().size()));
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        bool connectedToElement = false;
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (elementSubnodeIds.contains(subnode.id)) {
                connectedToElement = true;
                break;
            }
        }
        if (!connectedToElement) {
            unusedNodeIds.push_back(node.id);
        }
    }

    if (unusedNodeIds.isEmpty()) {
        setStatusOverrideText(QStringLiteral("No unused nodes found."));
        QMessageBox::information(this,
                                 QStringLiteral("Delete Unused Nodes"),
                                 QStringLiteral("No nodes without element connections were found."));
        return;
    }

    const QMessageBox::StandardButton choice =
        QMessageBox::question(this,
                              QCoreApplication::translate("CGCS", "清理未连接节点"),
                              QCoreApplication::translate("CGCS", "删除 %1 个未连接任何单元的节点？\n"
                                             "相关荷载、约束和节点分组引用也会被删除。")
                                  .arg(unusedNodeIds.size()));
    if (choice != QMessageBox::Yes) {
        return;
    }

    if (!confirmAndPrepareModellingMutation(QStringLiteral("Modify Model"))) {
        return;
    }
    const int removedCount = guiModel_.removeGeneralizedNodes(unusedNodeIds);

    if (removedCount <= 0) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this,
                             QStringLiteral("Delete Unused Nodes"),
                             QStringLiteral("The unused nodes could not be deleted."));
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    refreshModelTreeView();
    refreshSceneModelBindings();
    updateUtilityRailUi();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Deleted unused nodes: %1").arg(removedCount));
}

namespace {

// 焦点在输入框里时 Ctrl+Z / Ctrl+Y 交给输入框（几何命令行有自己的 U / REDO）。
bool focusInTextInput() {
    QWidget* focus = QApplication::focusWidget();
    return qobject_cast<QLineEdit*>(focus) != nullptr || qobject_cast<QPlainTextEdit*>(focus) != nullptr
           || qobject_cast<QTextEdit*>(focus) != nullptr || qobject_cast<QAbstractSpinBox*>(focus) != nullptr
           || qobject_cast<QComboBox*>(focus) != nullptr;
}

} // namespace

void MainWindow::handleUndoModelling() {
    if (focusInTextInput() || (currentWorkspaceTab_ != ModellingTab && currentWorkspaceTab_ != GeometryTab)) {
        return;
    }
    if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr) {
        geometryWorkbench_->undo();  // 先结束进行中的命令，再交给共用的撤销链
        return;
    }
    undoModellingStep();
}

void MainWindow::handleRedoModelling() {
    if (focusInTextInput() || (currentWorkspaceTab_ != ModellingTab && currentWorkspaceTab_ != GeometryTab)) {
        return;
    }
    if (currentWorkspaceTab_ == GeometryTab && geometryWorkbench_ != nullptr) {
        geometryWorkbench_->redo();
        return;
    }
    redoModellingStep();
}

bool MainWindow::undoModellingStep() {
    if (modellingUndoStack_.empty()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "没有可撤销的操作。"));
        return false;
    }
    if (!modellingUndoStack_.back().appearanceOnly && (hasAnyDesignResultData() || hasAnyAnalysisResultData())) {
        const QMessageBox::StandardButton choice =
            QMessageBox::question(this, QCoreApplication::translate("CGCS", "撤销"), QCoreApplication::translate("CGCS", "撤销会清除已有的设计与分析结果。是否继续？"),
                                  QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (choice != QMessageBox::Yes) {
            return false;
        }
    }
    ModellingUndoEntry entry = std::move(modellingUndoStack_.back());
    modellingUndoStack_.pop_back();
    modellingRedoStack_.push_back(currentModellingUndoEntry());
    modellingRedoStack_.back().appearanceOnly = entry.appearanceOnly;
    restoreModellingUndoEntry(std::move(entry));
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已撤销。"));
    return true;
}

bool MainWindow::redoModellingStep() {
    if (modellingRedoStack_.empty()) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "没有可重做的操作。"));
        return false;
    }
    if (!modellingRedoStack_.back().appearanceOnly && (hasAnyDesignResultData() || hasAnyAnalysisResultData())) {
        const QMessageBox::StandardButton choice =
            QMessageBox::question(this, QCoreApplication::translate("CGCS", "重做"), QCoreApplication::translate("CGCS", "重做会清除已有的设计与分析结果。是否继续？"),
                                  QMessageBox::Yes | QMessageBox::No, QMessageBox::No);
        if (choice != QMessageBox::Yes) {
            return false;
        }
    }
    ModellingUndoEntry entry = std::move(modellingRedoStack_.back());
    modellingRedoStack_.pop_back();
    modellingUndoStack_.push_back(currentModellingUndoEntry());
    modellingUndoStack_.back().appearanceOnly = entry.appearanceOnly;
    restoreModellingUndoEntry(std::move(entry));
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已重做。"));
    return true;
}

void MainWindow::restoreModellingUndoEntry(ModellingUndoEntry&& entry) {
    if (axialSpringDialog_) axialSpringDialog_->close();
    if (entry.appearanceOnly) {
        synchronizeAssetAppearances(guiModel_, entry.model);
        return;
    }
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

    guiModel_ = std::move(entry.model);
    // The snapshot owns the cutting settings, including an intentionally empty
    // set. Otherwise resetting the design baseline resurrects the undone layout.
    designedModel_.setMembraneCuttingSettings(guiModel_.membraneCuttingSettings());
    if (geometryWorkbench_ != nullptr) {
        // 几何与结构模型是一起记下的，恢复后本就对得上。
        QScopedValueRollback<bool> guard(geometryReconciling_, true);
        geometryWorkbench_->restoreSnapshot(entry.geometry);
    }
    ++modellingModelVersion_;
    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState();
    refreshModelTreeView();
    refreshSceneModelBindings();
    updateUtilityRailUi();
    markProjectDirty();
}
