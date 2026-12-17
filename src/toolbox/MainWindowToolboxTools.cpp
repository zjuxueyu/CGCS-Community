// MainWindow 工具箱工具卡（结构模板生成、梯度分析、满应力截面优化、断索/驱动
// 动力工具、模型健康检查）。从 MainWindow.cpp 拆出的编译单元：
// 同一 MainWindow 类，仅定义分文件；灵敏度 JSON 序列化助手随块搬入匿名命名空间。
#include "ui/UiLanguage.h"
#include "MainWindow.h"

#include "util/ExceptionText.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"
#include "ai/AiToolHelpers.h"
#include "ai/AiToolRegistry.h"
#include "dialogs/AutoGroupDialog.h"
#include "dialogs/GlobalStabilityWindow.h"
#include "dialogs/BeamElementBatchEditDialog.h"
#include "dialogs/CableDomeTemplateDialog.h"
#include "dialogs/CableNetTemplateDialog.h"
#include "dialogs/CableTrussTemplateDialog.h"
#include "dialogs/RingTrussTemplateDialog.h"
#include "dialogs/StringTrussTemplateDialog.h"
#include "dialogs/TransmissionTowerTemplateDialog.h"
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
#include "modelling/MainWindowModelEditingHelpers.h"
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
#include "io/StlMeshIO.h"
#include "io/TxtModelFileService.h"
#include "export/ViewportVideoExporter.h"
#include "managers/ConstraintCreationManager.h"
#include "managers/ElementCreationManager.h"
#include "managers/LoadCreationManager.h"
#include "managers/MembraneCreationManager.h"
#include "SceneViewportWidget.h"
#include "model/ConstraintValidationService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include "model/GroupingService.h"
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
#include "modelling/MainWindowModelEditingHelpers.h"

using namespace gt::mainwindow_post;
using namespace gt::mainwindow_tasks;
using namespace gt::mainwindow_modelling;

using gt::util::decodeExceptionText;

namespace {

QJsonObject sensitivityParameterToJson(const gt::analysis::SensitivityParameter& parameter) {
    QJsonObject object;
    object.insert(QStringLiteral("kind"), parameter.kind);
    object.insert(QStringLiteral("targetId"), parameter.targetId);
    object.insert(QStringLiteral("component"), parameter.component);
    if (std::isfinite(parameter.baseValue)) {
        object.insert(QStringLiteral("baseValue"), parameter.baseValue);
    }
    return object;
}

gt::analysis::SensitivityParameter sensitivityParameterFromJson(const QJsonObject& object) {
    gt::analysis::SensitivityParameter parameter;
    parameter.kind = object.value(QStringLiteral("kind")).toString();
    parameter.targetId = object.value(QStringLiteral("targetId")).toInt();
    parameter.component = object.value(QStringLiteral("component")).toString();
    parameter.baseValue = object.contains(QStringLiteral("baseValue"))
                              ? object.value(QStringLiteral("baseValue")).toDouble()
                              : std::numeric_limits<double>::quiet_NaN();
    return parameter;
}

QJsonObject sensitivityResponseToJson(const gt::analysis::SensitivityResponse& response) {
    QJsonObject object;
    object.insert(QStringLiteral("kind"), response.kind);
    object.insert(QStringLiteral("targetId"), response.targetId);
    object.insert(QStringLiteral("component"), response.component);
    return object;
}

gt::analysis::SensitivityResponse sensitivityResponseFromJson(const QJsonObject& object) {
    gt::analysis::SensitivityResponse response;
    response.kind = object.value(QStringLiteral("kind")).toString();
    response.targetId = object.value(QStringLiteral("targetId")).toInt();
    response.component = object.value(QStringLiteral("component")).toString();
    return response;
}

QJsonArray sensitivityVectorToJson(const gt::math::Vector& vector) {
    QJsonArray array;
    for (int row = 0; row < vector.size(); ++row) {
        array.append(vector(row));
    }
    return array;
}

gt::math::Vector sensitivityVectorFromJson(const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    gt::math::Vector vector(array.size());
    for (int row = 0; row < array.size(); ++row) {
        vector(row) = array.at(row).toDouble();
    }
    return vector;
}

QJsonArray sensitivityMatrixToJson(const gt::math::Matrix& matrix) {
    QJsonArray rows;
    for (int row = 0; row < matrix.rows(); ++row) {
        QJsonArray values;
        for (int col = 0; col < matrix.cols(); ++col) {
            values.append(matrix(row, col));
        }
        rows.append(values);
    }
    return rows;
}

gt::math::Matrix sensitivityMatrixFromJson(const QJsonValue& value) {
    const QJsonArray rows = value.toArray();
    int cols = 0;
    for (const QJsonValue& rowValue : rows) {
        cols = std::max(cols, static_cast<int>(rowValue.toArray().size()));
    }
    gt::math::Matrix matrix(rows.size(), cols);
    matrix.setZero();
    for (int row = 0; row < rows.size(); ++row) {
        const QJsonArray values = rows.at(row).toArray();
        for (int col = 0; col < values.size(); ++col) {
            matrix(row, col) = values.at(col).toDouble();
        }
    }
    return matrix;
}

QJsonObject gradientSensitivityToJson(const gt::analysis::SensitivityResult& result,
                                      const QString& loadCaseName) {
    QJsonObject object;
    object.insert(QStringLiteral("version"), 1);
    object.insert(QStringLiteral("loadCaseName"), loadCaseName);
    object.insert(QStringLiteral("success"), result.success);
    object.insert(QStringLiteral("linearSolveMethod"), result.linearSolveMethod);
    object.insert(QStringLiteral("baseResidualNorm"), result.baseResidualNorm);
    object.insert(QStringLiteral("dofNumber"), result.dofNumber);
    object.insert(QStringLiteral("constraintNumber"), result.constraintNumber);
    object.insert(QStringLiteral("unknownNumber"), result.unknownNumber);
    QJsonArray parameters;
    for (const auto& parameter : result.parameters) {
        parameters.append(sensitivityParameterToJson(parameter));
    }
    object.insert(QStringLiteral("parameters"), parameters);
    QJsonArray responses;
    for (const auto& response : result.responses) {
        responses.append(sensitivityResponseToJson(response));
    }
    object.insert(QStringLiteral("responses"), responses);
    object.insert(QStringLiteral("parameterValues"), sensitivityVectorToJson(result.parameterValues));
    object.insert(QStringLiteral("baseResponses"), sensitivityVectorToJson(result.baseResponses));
    object.insert(QStringLiteral("responseSensitivity"), sensitivityMatrixToJson(result.responseSensitivity));
    QJsonArray warnings;
    for (const QString& warning : result.warnings) {
        warnings.append(warning);
    }
    object.insert(QStringLiteral("warnings"), warnings);
    return object;
}

bool gradientSensitivityFromJson(const QJsonObject& object,
                                 gt::analysis::SensitivityResult* result,
                                 QString* loadCaseName) {
    if (result == nullptr || object.isEmpty()) {
        return false;
    }
    result->parameters.clear();
    for (const QJsonValue& value : object.value(QStringLiteral("parameters")).toArray()) {
        result->parameters.push_back(sensitivityParameterFromJson(value.toObject()));
    }
    result->responses.clear();
    for (const QJsonValue& value : object.value(QStringLiteral("responses")).toArray()) {
        result->responses.push_back(sensitivityResponseFromJson(value.toObject()));
    }
    result->parameterValues = sensitivityVectorFromJson(object.value(QStringLiteral("parameterValues")));
    result->baseResponses = sensitivityVectorFromJson(object.value(QStringLiteral("baseResponses")));
    result->responseSensitivity = sensitivityMatrixFromJson(object.value(QStringLiteral("responseSensitivity")));
    result->linearSolveMethod = object.value(QStringLiteral("linearSolveMethod")).toString();
    result->baseResidualNorm = object.value(QStringLiteral("baseResidualNorm")).toDouble();
    result->dofNumber = object.value(QStringLiteral("dofNumber")).toInt();
    result->constraintNumber = object.value(QStringLiteral("constraintNumber")).toInt();
    result->unknownNumber = object.value(QStringLiteral("unknownNumber")).toInt();
    result->success = object.value(QStringLiteral("success")).toBool(!result->parameters.empty()
                                                                     && !result->responses.empty());
    result->warnings.clear();
    for (const QJsonValue& value : object.value(QStringLiteral("warnings")).toArray()) {
        result->warnings.push_back(value.toString());
    }
    if (loadCaseName != nullptr) {
        *loadCaseName = object.value(QStringLiteral("loadCaseName")).toString();
    }
    return !result->parameters.empty()
           && !result->responses.empty()
           && result->responseSensitivity.rows() == static_cast<int>(result->responses.size())
           && result->responseSensitivity.cols() == static_cast<int>(result->parameters.size());
}

// 索结构模板创建时在界面线程上找形/找力。
struct WaitCursorGuard {
    WaitCursorGuard() { QApplication::setOverrideCursor(Qt::WaitCursor); }
    ~WaitCursorGuard() { QApplication::restoreOverrideCursor(); }
    WaitCursorGuard(const WaitCursorGuard&) = delete;
    WaitCursorGuard& operator=(const WaitCursorGuard&) = delete;
};

QString cableEquilibriumStatusText(const gt::templates::CableTemplateEquilibriumResult& equilibrium) {
    if (!equilibrium.attempted()) {
        return {};
    }
    const QString mode = equilibrium.mode == gt::templates::CableEquilibriumMode::ForceFinding
                             ? QStringLiteral("找力")
                             : QStringLiteral("找形");
    return equilibrium.ok
               ? QCoreApplication::translate("CGCS", " | 已%1平衡，type1 杆件 %2").arg(mode).arg(equilibrium.convertedElementCount)
               : QCoreApplication::translate("CGCS", " | 未平衡，需%1").arg(mode);
}

} // namespace

void MainWindow::openSpaceFrameTemplateTool() {
    SpaceFrameTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建网架模板"))) {
        return;
    }

    const gt::templates::SpaceFrameTemplateResult result =
        gt::templates::createSpaceFrame(guiModel_, dialog.options());
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "网架模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "网架模板已创建：节点 %1 | 梁单元 %2 | 腹杆 %3 | 支座 %4")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("webMemberCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt()));
}

void MainWindow::openCurveGridFrameTemplateTool() {
    CurveGridFrameTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建曲面网架"))) {
        return;
    }

    const gt::templates::CurveGridFrameTemplateResult result =
        gt::templates::createCurveGridFrame(guiModel_, dialog.options());
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "曲面网架"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "曲面网架已创建：节点 %1 | 梁单元 %2 | 腹杆 %3 | 支座 %4")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("webMemberCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt()));
}

void MainWindow::openSphericalShellTemplateTool() {
    SphericalShellTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建球面网壳"))) {
        return;
    }

    const gt::templates::SphericalShellTemplateResult result =
        gt::templates::createSphericalShell(guiModel_, dialog.options());
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "球面网壳"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "球面网壳已创建：节点 %1 | 梁单元 %2 | 支座 %3")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt()));
}

void MainWindow::openCableNetTemplateTool() {
    CableNetTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建索网模板"))) {
        return;
    }

    gt::templates::CableNetTemplateResult result;
    {
        const WaitCursorGuard waitCursor;
        result = gt::templates::createCableNet(guiModel_, dialog.options());
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "索网模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "索网模板已创建：节点 %1 | 承重索 %2 | 稳定索 %3 | 环梁杆件 %4 | 支座 %5")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("carryingCableCount")).toInt())
                              .arg(data.value(QStringLiteral("stabilizingCableCount")).toInt())
                              .arg(data.value(QStringLiteral("ringBeamBeamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt())
                          + cableEquilibriumStatusText(result.equilibrium));
    const QString notice = gt::templates::cableEquilibriumFallbackNotice(result.equilibrium);
    if (!notice.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "索网模板"), notice);
    }
}

void MainWindow::openCableDomeTemplateTool() {
    CableDomeTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建索穹顶模板"))) {
        return;
    }

    gt::templates::CableDomeTemplateResult result;
    try {
        const WaitCursorGuard waitCursor;
        result = gt::templates::createCableDome(guiModel_, dialog.options());
    } catch (const std::exception& ex) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "索穹顶模板"), QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "索穹顶模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "索穹顶模板已创建：节点 %1 | 索 %2 | 撑杆 %3 | 环梁杆件 %4 | 支座 %5")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("cableElementCount")).toInt())
                              .arg(data.value(QStringLiteral("strutElementCount")).toInt())
                              .arg(data.value(QStringLiteral("ringBeamBeamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt())
                          + cableEquilibriumStatusText(result.equilibrium));
    const QString notice = gt::templates::cableEquilibriumFallbackNotice(result.equilibrium);
    if (!notice.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "索穹顶模板"), notice);
    }
}

void MainWindow::openCableTrussTemplateTool() {
    CableTrussTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建轮辐式索桁架模板"))) {
        return;
    }

    gt::templates::CableTrussTemplateResult result;
    try {
        const WaitCursorGuard waitCursor;
        result = gt::templates::createCableTruss(guiModel_, dialog.options());
    } catch (const std::exception& ex) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "轮辐式索桁架模板"), QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "轮辐式索桁架模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "轮辐式索桁架已创建：节点 %1 | 索 %2 | 撑杆 %3 | 环梁杆件 %4 | 支座 %5")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("cableElementCount")).toInt())
                              .arg(data.value(QStringLiteral("strutElementCount")).toInt())
                              .arg(data.value(QStringLiteral("ringBeamBeamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt())
                          + cableEquilibriumStatusText(result.equilibrium));
    const QString notice = gt::templates::cableEquilibriumFallbackNotice(result.equilibrium);
    if (!notice.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "轮辐式索桁架模板"), notice);
    }
}

void MainWindow::openRingTrussTemplateTool() {
    RingTrussTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建环桁架模板"))) {
        return;
    }

    gt::templates::RingTrussTemplateResult result;
    try {
        result = gt::templates::createRingTruss(guiModel_, dialog.options());
    } catch (const std::exception& ex) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "环桁架模板"), QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "环桁架模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "环桁架已创建：节点 %1 | 主梁 %2 | 横隔框 %3 | 腹杆 %4 | 支座 %5")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("chordBeamCount")).toInt())
                              .arg(data.value(QStringLiteral("frameBeamCount")).toInt())
                              .arg(data.value(QStringLiteral("webMemberCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt()));
}

void MainWindow::openStringTrussTemplateTool() {
    StringTrussTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建张弦桁架模板"))) {
        return;
    }

    gt::templates::StringTrussTemplateResult result;
    try {
        const WaitCursorGuard waitCursor;
        result = gt::templates::createStringTruss(guiModel_, dialog.options());
    } catch (const std::exception& ex) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "张弦桁架模板"), QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "张弦桁架模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "张弦桁架已创建：%1 榀 | 节点 %2 | 桁架梁 %3 | 下弦索 %4 | 撑杆 %5 | 支座 %6")
                              .arg(data.value(QStringLiteral("trussCount")).toInt())
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("cableElementCount")).toInt())
                              .arg(data.value(QStringLiteral("strutElementCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt()));
}

void MainWindow::openTransmissionTowerTemplateTool() {
    TransmissionTowerTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建输电塔线模板"))) {
        return;
    }

    gt::templates::TransmissionTowerTemplateResult result;
    try {
        result = gt::templates::createTransmissionLine(guiModel_, dialog.options());
    } catch (const std::exception& ex) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "输电塔线模板"), QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "输电塔线模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "输电塔线已创建：塔 %1 基 | 节点 %2 | 塔材 %3 | 导线 %4 | 地线 %5 | 绝缘子串 %6 | 支座 %7。分析时求解算法建议选“快速”。")
                              .arg(data.value(QStringLiteral("towerCount")).toInt())
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                              .arg(data.value(QStringLiteral("conductorElementCount")).toInt())
                              .arg(data.value(QStringLiteral("groundWireElementCount")).toInt())
                              .arg(data.value(QStringLiteral("insulatorCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt()));
}

void MainWindow::openInflatableCapsuleTemplateTool() {
    InflatableCapsuleTemplateDialog dialog(this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                  QStringLiteral("创建充气膜模板"))) {
        return;
    }

    gt::templates::InflatableCapsuleTemplateResult result;
    try {
        result = gt::templates::createInflatableCapsule(guiModel_, dialog.options());
    } catch (const std::exception& ex) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "充气膜模板"), QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        discardLatestModellingUndoSnapshot();
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "充气膜模板"), result.message);
        return;
    }

    clearViewportSelection();
    resetTopologyDesignState();
    resetParameterDesignState();
    resetShapeDesignState();
    resetAnalysisTaskState(true);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
    if (viewport_ != nullptr) {
        viewport_->fitView();
    }

    const QJsonObject data = result.data;
    setStatusOverrideText(QCoreApplication::translate("CGCS", "充气膜模板已创建：节点 %1 | 膜单元 %2 | 索 %3 | 支座 %4 | 充气荷载 %5")
                              .arg(data.value(QStringLiteral("nodeCount")).toInt())
                              .arg(data.value(QStringLiteral("membraneElementCount")).toInt())
                              .arg(data.value(QStringLiteral("hoopCableCount")).toInt()
                                   + data.value(QStringLiteral("longitudinalCableCount")).toInt()
                                   + data.value(QStringLiteral("helicalCableCount")).toInt())
                              .arg(data.value(QStringLiteral("supportCount")).toInt())
                              .arg(data.value(QStringLiteral("inflationLoadId")).toInt() > 0 ? QStringLiteral("已创建") : QStringLiteral("未创建")));
}

void MainWindow::openGradientAnalysisTool() {
    if (refuseSolveWhileConstructionRunning()) {
        return;
    }
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "灵敏度分析"),
                             baseResultError.isEmpty()
                                 ? QCoreApplication::translate("CGCS", "需要可用的分析基准模型。")
                                 : baseResultError);
        return;
    }
    if (baselineModel.generalizedNodes().empty()) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "灵敏度分析"), QCoreApplication::translate("CGCS", "当前模型为空，无法进行灵敏度分析。"));
        return;
    }

    QHash<int, int> loadCounts;
    const auto addLoadReference = [&loadCounts](int groupId) {
        if (groupId > 0) {
            loadCounts.insert(groupId, loadCounts.value(groupId, 0) + 1);
        }
    };
    for (const gt::model::PointLoad& load : baselineModel.loads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::LineLoad& load : baselineModel.lineLoads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::SurfaceLoad& load : baselineModel.surfaceLoads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::TemperatureLoad& load : baselineModel.temperatureLoads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::InflationLoad& load : baselineModel.inflationLoads()) {
        addLoadReference(load.groupId);
    }

    std::vector<GradientAnalysisDialog::LoadGroupOption> loadOptions;
    loadOptions.reserve(baselineModel.loadGroups().size());
    for (const gt::model::LoadGroup& group : baselineModel.loadGroups()) {
        loadOptions.push_back({group.id, group.name, loadCounts.value(group.id, 0)});
    }

    GradientAnalysisDialog dialog(this);
    dialog.setModel(&baselineModel);
    dialog.setLoadGroupOptions(loadOptions);

    bool gradientPickActive = false;
    bool gradientPickParameter = true;
    QString gradientPickKind;
    QString gradientPickComponent;
    std::vector<QMetaObject::Connection> gradientConnections;

    auto gradientPickUsesNodes = [&]() {
        const QString kind = gradientPickKind.trimmed().toLower();
        return kind == QStringLiteral("subnodecoordinate")
               || kind == QStringLiteral("supportsubnodecoordinate")
               || kind == QStringLiteral("subnodedisplacement");
    };
    auto gradientPickExpectsBeam = [&]() {
        const QString kind = gradientPickKind.trimmed().toLower();
        return gradientPickParameter ? kind.startsWith(QStringLiteral("beam"))
                                     : kind == QStringLiteral("beaminternalforce");
    };
    auto gradientPickTargetLabel = [&](int targetId) {
        return gradientPickParameter
                   ? GradientAnalysisDialog::parameterLabel({gradientPickKind, targetId, gradientPickComponent})
                   : GradientAnalysisDialog::responseLabel({gradientPickKind, targetId, gradientPickComponent});
    };
    auto refreshGradientPickPreview = [&]() {
        if (viewport_ != nullptr) {
            viewport_->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
            viewport_->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
            viewport_->setPreviewTexts({});
            viewport_->setDisplaySelection({},
                                           dialog.previewLineElementIds(),
                                           dialog.previewSubnodeIds(),
                                           {},
                                           {},
                                           dialog.previewBeamElementIds());
        }
    };
    auto stopGradientPick = [&]() {
        if (!gradientPickActive) {
            return;
        }
        gradientPickActive = false;
        if (viewport_ != nullptr) {
            if (viewport_->pickMode() == SceneViewportWidget::PickMode::Element
                || viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) {
                viewport_->endPickMode();
            }
            viewport_->clearElementPickFilter();
        }
        clearStatusOverrideText();
    };
    auto beginGradientPick = [&](bool parameter, const QString& kind, const QString& component) {
        gradientPickParameter = parameter;
        gradientPickKind = kind;
        gradientPickComponent = component;
        const bool nodeTarget = gradientPickUsesNodes();
        if (viewport_ != nullptr) {
            const QString prompt = QCoreApplication::translate("CGCS", "拾取%1：单击或框选%2，Esc 结束。")
                                       .arg(parameter ? QStringLiteral("变化参数") : QStringLiteral("目标响应"))
                                       .arg(nodeTarget ? QStringLiteral("节点") : QStringLiteral("单元"));
            if (nodeTarget) {
                viewport_->beginSubnodePick(prompt);
            } else {
                viewport_->beginElementPick(prompt);
            }
        }
        // 开始拾取可能先结束测量模式并发出 pickModeEnded，故拾取标志最后再置位。
        gradientPickActive = true;
        setStatusOverrideText(QCoreApplication::translate("CGCS", "正在拾取%1：在绘图区单击或框选%2，Esc 结束。")
                                  .arg(parameter ? QCoreApplication::translate("CGCS", "变化参数") : QCoreApplication::translate("CGCS", "目标响应"))
                                  .arg(nodeTarget ? QCoreApplication::translate("CGCS", "节点") : QCoreApplication::translate("CGCS", "单元")));
        refreshGradientPickPreview();
    };
    // 统一处理单击和框选拾取到的对象；返回实际加入的对象数。
    auto addGradientTargets = [&](const QVector<int>& ids, bool beamTargets) {
        if (!gradientPickActive || ids.isEmpty()) {
            return 0;
        }
        const bool nodeTarget = gradientPickUsesNodes();
        if (!nodeTarget && beamTargets != gradientPickExpectsBeam()) {
            setStatusOverrideText(gradientPickExpectsBeam()
                                      ? QCoreApplication::translate("CGCS", "未加入：当前类型需要拾取梁单元。")
                                      : QCoreApplication::translate("CGCS", "未加入：当前类型需要拾取线单元（索/杆）。"));
            return 0;
        }
        const int accepted = gradientPickParameter
                                 ? dialog.addPickedParameters(gradientPickKind, ids, gradientPickComponent)
                                 : dialog.addPickedResponses(gradientPickKind, ids, gradientPickComponent);
        if (accepted <= 0) {
            setStatusOverrideText(ids.size() == 1
                                      ? QCoreApplication::translate("CGCS", "未加入：%1 不适用于所选类型（初应变只适用于索/杆单元，支座坐标只适用于支座节点）。")
                                            .arg(gradientPickTargetLabel(ids.front()))
                                      : QCoreApplication::translate("CGCS", "框选范围内没有符合所选类型的对象。"));
            return 0;
        }
        if (viewport_ != nullptr) {
            if (nodeTarget) {
                QVector<int> ownerIds;
                for (int subnodeId : ids) {
                    const int ownerId = baselineModel.ownerNodeIdForSubnode(subnodeId);
                    if (ownerId > 0 && !ownerIds.contains(ownerId)) {
                        ownerIds.push_back(ownerId);
                    }
                }
                viewport_->flashHighlightedOwnerIds(ownerIds);
            } else if (beamTargets) {
                viewport_->flashHighlightedBeamElementIds(ids);
            } else {
                viewport_->flashHighlightedElementIds(ids);
            }
        }
        setStatusOverrideText(ids.size() == 1
                                  ? QCoreApplication::translate("CGCS", "已加入：%1").arg(gradientPickTargetLabel(ids.front()))
                                  : QCoreApplication::translate("CGCS", "已加入 %1 个对象（框选到 %2 个）。").arg(accepted).arg(ids.size()));
        return accepted;
    };
    auto showGradientCloud = [&]() {
        if (viewport_ == nullptr) {
            return;
        }
        const GradientAnalysisDialog::ViewportCloud cloud = dialog.currentCloud();
        if (!cloud.valid) {
            viewport_->setElementScalarStyle(SceneViewportWidget::ElementScalarStyle{});
            viewport_->setNodalScalarStyle(SceneViewportWidget::NodalScalarStyle{});
            viewport_->setPreviewTexts({});
            viewport_->setDisplaySelection({}, {}, {}, {}, {}, {});
            clearStatusOverrideText();
            return;
        }
        auto toQVector3D = [](const gt::math::Vector3& value) {
            return QVector3D(static_cast<float>(value(0)),
                             static_cast<float>(value(1)),
                             static_cast<float>(value(2)));
        };
        auto subnodePoint = [&](int subnodeId, QVector3D* pointOut) {
            const gt::model::Subnode* subnode = baselineModel.findSubnode(subnodeId);
            if (subnode == nullptr || pointOut == nullptr) {
                return false;
            }
            *pointOut = toQVector3D(subnode->preciseLocalCoord);
            return true;
        };
        auto lineElementPoint = [&](int elementId, QVector3D* pointOut) {
            const gt::model::Element* element = baselineModel.findElement(elementId);
            if (element == nullptr || pointOut == nullptr || element->subnodeIds.empty()) {
                return false;
            }
            gt::math::Vector3 sum = gt::math::Vector3::Zero();
            int count = 0;
            for (int subnodeId : element->subnodeIds) {
                const gt::model::Subnode* subnode = baselineModel.findSubnode(subnodeId);
                if (subnode == nullptr) {
                    continue;
                }
                sum += subnode->preciseLocalCoord;
                ++count;
            }
            if (count <= 0) {
                return false;
            }
            *pointOut = toQVector3D(sum / static_cast<double>(count));
            return true;
        };
        auto beamElementPoint = [&](int beamElementId, QVector3D* pointOut) {
            const gt::model::BeamElement* beam = baselineModel.findBeamElement(beamElementId);
            if (beam == nullptr || pointOut == nullptr) {
                return false;
            }
            const gt::model::Subnode* start = baselineModel.findSubnode(beam->startSubnodeId);
            const gt::model::Subnode* end = baselineModel.findSubnode(beam->endSubnodeId);
            if (start == nullptr || end == nullptr) {
                return false;
            }
            *pointOut = toQVector3D((start->preciseLocalCoord + end->preciseLocalCoord) * 0.5);
            return true;
        };

        QVector<int> lineIds;
        QVector<int> beamIds;
        QVector<int> subnodeIds;
        QVector<SceneViewportWidget::PreviewText> valueTexts;
        // 背景为深色，数值用浅黄、参数/响应标注用浅蓝；showArrow 让标签在未开启“显示数值”时也绘制。
        auto appendText = [&](const QVector3D& point, const QString& label, int elementId, const QColor& color) {
            SceneViewportWidget::PreviewText text;
            text.modelPoint = point;
            text.label = label;
            text.color = color;
            text.elementId = elementId;
            text.showArrow = true;
            valueTexts.push_back(text);
        };
        const QColor valueColor(255, 244, 178);
        const QColor markerColor(132, 196, 255);

        SceneViewportWidget::ElementScalarStyle elementStyle;
        elementStyle.grayUnvalued = true;
        elementStyle.label = cloud.elementLabel;
        for (const auto& [elementId, value] : cloud.lineElementValues) {
            elementStyle.valuesByElementId[elementId] = value;
            lineIds.push_back(elementId);
        }
        for (const auto& [beamElementId, value] : cloud.beamElementValues) {
            elementStyle.valuesByElementId[-beamElementId] = value;
            beamIds.push_back(beamElementId);
        }
        const double elementMaxAbs = cloud.elementMaxAbs > 0.0 ? cloud.elementMaxAbs : 1.0;
        elementStyle.enabled = !elementStyle.valuesByElementId.empty();
        elementStyle.maxAbsValue = elementMaxAbs;
        elementStyle.displayMinValue = -elementMaxAbs;
        elementStyle.displayMaxValue = elementMaxAbs;

        SceneViewportWidget::NodalScalarStyle nodalStyle;
        nodalStyle.signedValues = true;
        nodalStyle.grayUnvalued = true;
        nodalStyle.label = cloud.nodalLabel;
        for (const auto& [subnodeId, value] : cloud.subnodeValues) {
            nodalStyle.valuesBySubnodeId[subnodeId] = value;
            subnodeIds.push_back(subnodeId);
        }
        const double nodalMaxAbs = cloud.nodalMaxAbs > 0.0 ? cloud.nodalMaxAbs : 1.0;
        nodalStyle.enabled = !nodalStyle.valuesBySubnodeId.empty();
        nodalStyle.maxValue = nodalMaxAbs;
        nodalStyle.displayMinValue = -nodalMaxAbs;
        nodalStyle.displayMaxValue = nodalMaxAbs;

        QVector3D point;
        for (const auto& [subnodeId, label] : cloud.subnodeTexts) {
            if (subnodePoint(subnodeId, &point)) {
                appendText(point, label, 0, valueColor);
            }
        }
        for (const auto& [elementId, label] : cloud.lineElementTexts) {
            if (lineElementPoint(elementId, &point)) {
                appendText(point, label, elementId, valueColor);
            }
        }
        for (const auto& [beamElementId, label] : cloud.beamElementTexts) {
            if (beamElementPoint(beamElementId, &point)) {
                appendText(point, label, -beamElementId, valueColor);
            }
        }
        for (const GradientAnalysisDialog::CloudMarker& marker : cloud.markers) {
            if (marker.subnodeId > 0 && subnodePoint(marker.subnodeId, &point)) {
                appendText(point, marker.text, 0, markerColor);
                subnodeIds.push_back(marker.subnodeId);
            } else if (marker.lineElementId > 0 && lineElementPoint(marker.lineElementId, &point)) {
                appendText(point, marker.text, marker.lineElementId, markerColor);
                lineIds.push_back(marker.lineElementId);
            } else if (marker.beamElementId > 0 && beamElementPoint(marker.beamElementId, &point)) {
                appendText(point, marker.text, -marker.beamElementId, markerColor);
                beamIds.push_back(marker.beamElementId);
            }
        }

        viewport_->setElementScalarStyle(elementStyle);
        viewport_->setNodalScalarStyle(nodalStyle);
        viewport_->setPreviewTexts(valueTexts);
        viewport_->setDisplaySelection({}, lineIds, subnodeIds, {}, {}, beamIds);
        setStatusOverrideText(cloud.title);
    };

    gradientConnections.push_back(connect(&dialog,
                                          &GradientAnalysisDialog::pickParameterRequested,
                                          this,
                                          [&](const QString& kind, const QString& component) {
                                              beginGradientPick(true, kind, component);
                                          }));
    gradientConnections.push_back(connect(&dialog,
                                          &GradientAnalysisDialog::pickResponseRequested,
                                          this,
                                          [&](const QString& kind, const QString& component) {
                                              beginGradientPick(false, kind, component);
                                          }));
    gradientConnections.push_back(
        connect(&dialog, &GradientAnalysisDialog::stopPickRequested, this, [&]() { stopGradientPick(); }));
    gradientConnections.push_back(connect(&dialog, &GradientAnalysisDialog::selectionsChanged, this, [&]() {
        if (!dialog.isResultPageActive()) {
            refreshGradientPickPreview();
        }
    }));
    gradientConnections.push_back(
        connect(&dialog, &GradientAnalysisDialog::resultCloudChanged, this, [&]() { showGradientCloud(); }));
    gradientConnections.push_back(connect(&dialog,
                                          &GradientAnalysisDialog::pickedItemsFocused,
                                          this,
                                          [&](const QVector<int>& lineIds,
                                              const QVector<int>& beamIds,
                                              const QVector<int>& subnodeIds) {
                                              if (viewport_ == nullptr) {
                                                  return;
                                              }
                                              constexpr int kFocusFlashMs = 900;
                                              if (!lineIds.isEmpty()) {
                                                  viewport_->flashHighlightedElementIds(lineIds, kFocusFlashMs);
                                              }
                                              if (!beamIds.isEmpty()) {
                                                  viewport_->flashHighlightedBeamElementIds(beamIds, kFocusFlashMs);
                                              }
                                              QVector<int> ownerIds;
                                              for (int subnodeId : subnodeIds) {
                                                  const int ownerId = baselineModel.ownerNodeIdForSubnode(subnodeId);
                                                  if (ownerId > 0 && !ownerIds.contains(ownerId)) {
                                                      ownerIds.push_back(ownerId);
                                                  }
                                              }
                                              if (!ownerIds.isEmpty()) {
                                                  viewport_->flashHighlightedOwnerIds(ownerIds, kFocusFlashMs);
                                              }
                                          }));
    if (viewport_ != nullptr) {
        gradientConnections.push_back(
            connect(viewport_, &SceneViewportWidget::subnodePicked, this, [&](int subnodeId) {
                if (gradientPickActive && viewport_ != nullptr
                    && viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) {
                    addGradientTargets({subnodeId}, false);
                }
            }));
        gradientConnections.push_back(
            connect(viewport_, &SceneViewportWidget::elementPicked, this, [&](int elementId) {
                if (gradientPickActive && viewport_ != nullptr
                    && viewport_->pickMode() == SceneViewportWidget::PickMode::Element) {
                    addGradientTargets({elementId}, false);
                }
            }));
        gradientConnections.push_back(
            connect(viewport_, &SceneViewportWidget::beamElementPicked, this, [&](int beamElementId) {
                if (gradientPickActive && viewport_ != nullptr
                    && viewport_->pickMode() == SceneViewportWidget::PickMode::Element) {
                    addGradientTargets({beamElementId}, true);
                }
            }));
        gradientConnections.push_back(
            connect(viewport_,
                    &SceneViewportWidget::boxSelectionRequested,
                    this,
                    [&](const QVector<int>& subnodeIds,
                        const QVector<int>& elementIds,
                        const QVector<int>&,
                        const QVector<int>&,
                        const QVector<int>&,
                        const QVector<int>& beamElementIds,
                        Qt::KeyboardModifiers,
                        bool) {
                        if (!gradientPickActive || viewport_ == nullptr) {
                            return;
                        }
                        QVector<int> ids;
                        bool beamTargets = false;
                        if (viewport_->pickMode() == SceneViewportWidget::PickMode::Subnode) {
                            ids = subnodeIds;
                        } else if (viewport_->pickMode() == SceneViewportWidget::PickMode::Element) {
                            beamTargets = gradientPickExpectsBeam();
                            ids = beamTargets ? beamElementIds : elementIds;
                        } else {
                            return;
                        }
                        if (ids.isEmpty()) {
                            setStatusOverrideText(QCoreApplication::translate("CGCS", "框选范围内没有可加入的对象。"));
                            return;
                        }
                        addGradientTargets(ids, beamTargets);
                    }));
        // 绘图区内按 Esc 等方式结束拾取时，同步弹窗里的拾取按钮。
        gradientConnections.push_back(connect(viewport_, &SceneViewportWidget::pickModeEnded, this, [&]() {
            if (!gradientPickActive) {
                return;
            }
            gradientPickActive = false;
            if (viewport_ != nullptr) {
                viewport_->clearElementPickFilter();
            }
            clearStatusOverrideText();
            dialog.setPickActive(false);
        }));
    }

    gt::analysis::SensitivityResult storedSensitivity;
    QString storedLoadCaseName;
    if (gradientSensitivityFromJson(baselineModel.gradientAnalysisState(), &storedSensitivity, &storedLoadCaseName)) {
        // 恢复上次的参数/响应选择，便于改一个荷载系数后直接重算。
        dialog.restoreSelections(storedSensitivity.parameters, storedSensitivity.responses);
        dialog.setResult(storedSensitivity, storedLoadCaseName);
    }

    connect(&dialog, &GradientAnalysisDialog::computeRequested, this, [&]() {
        const std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor> loadFactors =
            dialog.selectedLoadGroupFactors();
        std::vector<gt::analysis::SensitivityParameter> parameters = dialog.selectedParameters();
        std::vector<gt::analysis::SensitivityResponse> responses = dialog.selectedResponses();
        if (loadFactors.empty()) {
            QMessageBox::warning(&dialog, QCoreApplication::translate("CGCS", "灵敏度分析"), QCoreApplication::translate("CGCS", "请至少选择一个荷载组。"));
            return;
        }
        if (parameters.empty()) {
            QMessageBox::warning(&dialog, QCoreApplication::translate("CGCS", "灵敏度分析"), QCoreApplication::translate("CGCS", "请至少选择一个变化参数。"));
            return;
        }
        if (responses.empty()) {
            QMessageBox::warning(&dialog, QCoreApplication::translate("CGCS", "灵敏度分析"), QCoreApplication::translate("CGCS", "请至少选择一个目标响应。"));
            return;
        }

        QStringList loadParts;
        std::vector<int> activeLoadGroupIds;
        activeLoadGroupIds.reserve(loadFactors.size());
        for (const gt::analysis::FormFindingOptions::LoadGroupFactor& factor : loadFactors) {
            activeLoadGroupIds.push_back(factor.loadGroupId);
            const gt::model::LoadGroup* group = baselineModel.findLoadGroup(factor.loadGroupId);
            loadParts.push_back(QStringLiteral("%1 x %2")
                                    .arg(group != nullptr ? group->name : QCoreApplication::translate("CGCS", "荷载组 %1").arg(factor.loadGroupId))
                                    .arg(factor.factor, 0, 'g', 4));
        }
        const QString loadCaseName = loadParts.join(QStringLiteral(" + "));

        solveStopRequested_.store(false);
        dialog.setRunning(true, QCoreApplication::translate("CGCS", "正在求解静力工况：%1").arg(loadCaseName));
        QProgressDialog progress(QStringLiteral("正在求解静力工况..."),
                                 QStringLiteral("停止"),
                                 0,
                                 0,
                                 &dialog);
        progress.setWindowTitle(QCoreApplication::translate("CGCS", "灵敏度分析"));
        progress.setWindowModality(Qt::ApplicationModal);
        progress.setMinimumDuration(0);
        progress.setAutoClose(false);
        progress.setAutoReset(false);
        progress.show();
        QCoreApplication::processEvents();

        bool ok = true;
        bool cursorSet = false;
        QString errorMessage;
        gt::analysis::FormFindingResult staticResult;
        gt::analysis::SensitivityResult sensitivity;
        try {
            gt::analysis::FormFindingOptions options = gt::analysis::defaultStaticOptions();
            options.considerLoads = true;
            options.activeLoadGroupIds = activeLoadGroupIds;
            options.loadGroupFactors = loadFactors;
            options.considerGroundContact = baselineModel.groundContactOptions().enabled;
            if (baseResult.solution.size() > 0) {
                options.initialGuess = baseResult.solution;
            }
            const QString monitorSolverAlgorithm = options.solverAlgorithm;
            options.iterationCallback =
                [this, &progress, monitorSolverAlgorithm](const gt::analysis::FormFindingIteration& iteration) {
                    progress.setLabelText(QCoreApplication::translate("CGCS", "正在求解静力工况 | iter %1\n%2")
                                              .arg(iteration.iteration)
                                              .arg(formFindingIterationSummaryText(iteration, monitorSolverAlgorithm)));
                    QCoreApplication::processEvents();
                    const bool stopRequested = solveStopRequested_.load() || progress.wasCanceled();
                    if (stopRequested) {
                        solveStopRequested_.store(true);
                    }
                    return stopRequested;
                };

            QApplication::setOverrideCursor(Qt::WaitCursor);
            cursorSet = true;
            staticResult = gt::analysis::FormFindingService::run(baselineModel, options);
            if (staticResult.exitFlag <= 0) {
                throw std::runtime_error("Static load case did not converge.");
            }
            progress.setLabelText(QCoreApplication::translate("CGCS", "静力工况已收敛，正在计算灵敏度矩阵..."));
            QCoreApplication::processEvents();

            QStringList selectionWarnings;
            const gt::analysis::SolverTables& tables = staticResult.tables;
            auto componentIsValid = [](const QString& component) {
                const QString c = component.trimmed().toLower();
                return c == QStringLiteral("x") || c == QStringLiteral("y") || c == QStringLiteral("z");
            };
            auto lineRowForId = [&tables](int elementId) -> int {
                for (int idx = 0; idx < static_cast<int>(tables.lineElementIds.size()); ++idx) {
                    if (tables.lineElementIds[static_cast<std::size_t>(idx)] == elementId) {
                        return static_cast<int>(tables.elementTable.rows())
                               - static_cast<int>(tables.lineElementIds.size())
                               + idx;
                    }
                }
                return -1;
            };
            auto beamIndexForId = [&tables](int elementId) {
                for (int idx = 0; idx < static_cast<int>(tables.beamElementRecords.size()); ++idx) {
                    if (tables.beamElementRecords[static_cast<std::size_t>(idx)].id == elementId) {
                        return idx;
                    }
                }
                return -1;
            };
            auto solverNodeForSubnode = [&tables](int subnodeId) {
                const auto it = tables.subnodeIdToSolverId.find(subnodeId);
                return it == tables.subnodeIdToSolverId.end() ? 0 : it->second;
            };
            auto supportReferencesSolverNode = [&tables](int solverNodeId) {
                if (solverNodeId <= 0) {
                    return false;
                }
                for (int row = 0; row < tables.constraintTable.rows(); ++row) {
                    const int type = static_cast<int>(std::llround(tables.constraintTable(row, 1)));
                    const int targetSolverNodeId = static_cast<int>(std::llround(tables.constraintTable(row, 2)));
                    if (type == 1 && targetSolverNodeId == solverNodeId) {
                        return true;
                    }
                }
                return false;
            };
            auto parameterIsValid = [&](const gt::analysis::SensitivityParameter& parameter) {
                const QString kind = parameter.kind.trimmed().toLower();
                if (kind == QStringLiteral("lineea") || kind == QStringLiteral("line_axial_rigidity")) {
                    return lineRowForId(parameter.targetId) >= 0;
                }
                if (kind == QStringLiteral("lineinitialstrain") || kind == QStringLiteral("line_initial_strain")) {
                    const int row = lineRowForId(parameter.targetId);
                    return row >= 0
                           && row < tables.elementTable.rows()
                           && static_cast<int>(std::llround(tables.elementTable(row, 1))) == 1;
                }
                if (kind == QStringLiteral("beamea") || kind == QStringLiteral("beameiy")
                    || kind == QStringLiteral("beameiz") || kind == QStringLiteral("beamgj")) {
                    return beamIndexForId(parameter.targetId) >= 0;
                }
                if (kind == QStringLiteral("subnodecoordinate") || kind == QStringLiteral("subnode_coordinate")) {
                    return solverNodeForSubnode(parameter.targetId) > 0 && componentIsValid(parameter.component);
                }
                if (kind == QStringLiteral("supportsubnodecoordinate")
                    || kind == QStringLiteral("support_subnode_coordinate")) {
                    const int solverNodeId = solverNodeForSubnode(parameter.targetId);
                    return solverNodeId > 0
                           && componentIsValid(parameter.component)
                           && supportReferencesSolverNode(solverNodeId);
                }
                return false;
            };
            auto responseIsValid = [&](const gt::analysis::SensitivityResponse& response) {
                const QString kind = response.kind.trimmed().toLower();
                if (kind == QStringLiteral("subnodedisplacement")
                    || kind == QStringLiteral("subnode_displacement")) {
                    return solverNodeForSubnode(response.targetId) > 0 && componentIsValid(response.component);
                }
                if (kind == QStringLiteral("internalforce") || kind == QStringLiteral("lineinternalforce")
                    || kind == QStringLiteral("line_internal_force")) {
                    return lineRowForId(response.targetId) >= 0 || beamIndexForId(response.targetId) >= 0;
                }
                if (kind == QStringLiteral("beaminternalforce") || kind == QStringLiteral("beam_internal_force")) {
                    return beamIndexForId(response.targetId) >= 0;
                }
                return false;
            };
            auto parameterText = [](const gt::analysis::SensitivityParameter& parameter) {
                return QStringLiteral("%1 #%2 %3")
                    .arg(parameter.kind)
                    .arg(parameter.targetId)
                    .arg(parameter.component);
            };
            auto responseText = [](const gt::analysis::SensitivityResponse& response) {
                return QStringLiteral("%1 #%2 %3")
                    .arg(response.kind)
                    .arg(response.targetId)
                    .arg(response.component);
            };

            std::vector<gt::analysis::SensitivityParameter> validParameters;
            validParameters.reserve(parameters.size());
            int skippedParameters = 0;
            for (const gt::analysis::SensitivityParameter& parameter : parameters) {
                if (parameterIsValid(parameter)) {
                    validParameters.push_back(parameter);
                } else {
                    ++skippedParameters;
                    if (selectionWarnings.size() < 24) {
                        selectionWarnings.push_back(QCoreApplication::translate("CGCS", "已跳过无效变化参数：%1").arg(parameterText(parameter)));
                    }
                }
            }
            std::vector<gt::analysis::SensitivityResponse> validResponses;
            validResponses.reserve(responses.size());
            int skippedResponses = 0;
            for (const gt::analysis::SensitivityResponse& response : responses) {
                if (responseIsValid(response)) {
                    validResponses.push_back(response);
                } else {
                    ++skippedResponses;
                    if (selectionWarnings.size() < 24) {
                        selectionWarnings.push_back(QCoreApplication::translate("CGCS", "已跳过无效目标响应：%1").arg(responseText(response)));
                    }
                }
            }
            if (skippedParameters > 0 || skippedResponses > 0) {
                selectionWarnings.push_back(QCoreApplication::translate("CGCS", "有效选择：参数 %1 / %2，响应 %3 / %4。")
                                                .arg(static_cast<int>(validParameters.size()))
                                                .arg(static_cast<int>(parameters.size()))
                                                .arg(static_cast<int>(validResponses.size()))
                                                .arg(static_cast<int>(responses.size())));
            }
            if (validParameters.empty()) {
                throw std::runtime_error("No valid sensitivity parameters remain for the solved load case.");
            }
            if (validResponses.empty()) {
                throw std::runtime_error("No valid sensitivity responses remain for the solved load case.");
            }
            parameters = std::move(validParameters);
            responses = std::move(validResponses);

            gt::analysis::SensitivityOptions sensitivityOptions;
            sensitivityOptions.useSparseSolve = true;
            sensitivityOptions.sparseSolveCache = std::make_shared<gt::analysis::SensitivitySparseSolveCache>();
            sensitivity = gt::analysis::SensitivityAnalysisService::analyze(staticResult,
                                                                            parameters,
                                                                            responses,
                                                                            sensitivityOptions);
            sensitivity.warnings.insert(sensitivity.warnings.begin(),
                                        selectionWarnings.begin(),
                                        selectionWarnings.end());
            if (cursorSet) {
                QApplication::restoreOverrideCursor();
                cursorSet = false;
            }
        } catch (const std::exception& ex) {
            if (cursorSet) {
                QApplication::restoreOverrideCursor();
                cursorSet = false;
            }
            ok = false;
            errorMessage = decodeExceptionText(ex.what());
        } catch (...) {
            if (cursorSet) {
                QApplication::restoreOverrideCursor();
                cursorSet = false;
            }
            ok = false;
            errorMessage = QStringLiteral("未知错误。");
        }
        const bool canceled = solveStopRequested_.load() || progress.wasCanceled();
        progress.close();
        solveStopRequested_.store(false);
        dialog.setRunning(false);

        if (canceled) {
            dialog.setFailure(QStringLiteral("灵敏度计算已停止。"));
            setStatusOverrideText(QCoreApplication::translate("CGCS", "灵敏度计算已停止。"));
            return;
        }
        if (!ok) {
            if (errorMessage == QStringLiteral("Static load case did not converge.")) {
                errorMessage = QStringLiteral("静力工况未收敛，无法计算灵敏度。请先确认该荷载工况的静力分析能够收敛。");
            }
            dialog.setFailure(QCoreApplication::translate("CGCS", "灵敏度计算失败：%1").arg(errorMessage));
            QMessageBox::warning(&dialog, QCoreApplication::translate("CGCS", "灵敏度分析"), QCoreApplication::translate("CGCS", "灵敏度计算失败：%1").arg(errorMessage));
            setStatusOverrideText(QCoreApplication::translate("CGCS", "灵敏度计算失败：%1").arg(errorMessage));
            return;
        }

        // setResult 会切到结果页并通过 resultCloudChanged 画出云图。
        dialog.setResult(sensitivity, loadCaseName);
        if (sensitivity.success) {
            const QJsonObject state = gradientSensitivityToJson(sensitivity, loadCaseName);
            guiModel_.setGradientAnalysisState(state);
            if (hasDesignedModel_) {
                designedModel_.setGradientAnalysisState(state);
            }
            markProjectDirty();
        }
        setStatusOverrideText(sensitivity.success
                                  ? QCoreApplication::translate("CGCS", "灵敏度计算完成：%1 个响应 × %2 个参数，点击结果页条目可切换云图。")
                                        .arg(sensitivity.responseSensitivity.rows())
                                        .arg(sensitivity.responseSensitivity.cols())
                                  : QCoreApplication::translate("CGCS", "灵敏度计算未成功，请查看结果页提示。"));
    });

    QEventLoop gradientDialogLoop;
    gradientConnections.push_back(connect(&dialog, &QDialog::finished, this, [&](int) {
        gradientDialogLoop.quit();
    }));
    gt::ui::placeDialogTopRight(&dialog, this);
    dialog.show();
    dialog.raise();
    dialog.activateWindow();
    gradientDialogLoop.exec();

    for (const QMetaObject::Connection& connection : gradientConnections) {
        disconnect(connection);
    }
    stopGradientPick();
    // 关闭后撤掉梯度云图和拾取高亮，恢复当前工作区的正常显示。
    clearStatusOverrideText();
    refreshViewportPreviewOnly();
}

void MainWindow::openFullStressSectionOptimizationTool() {
    if (refuseSolveWhileConstructionRunning()) {
        return;
    }
    if (sectionOptimizationRunning_) {
        setStatusOverrideText(QCoreApplication::translate("CGCS", "满应力截面选配已经在后台运行中。"));
        return;
    }
    if (guiModel_.generalizedNodes().empty()) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "截面选配"), QCoreApplication::translate("CGCS", "当前模型为空，无法进行截面选配。"));
        return;
    }
    if (guiModel_.beamElements().empty() && guiModel_.elements().empty()) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "截面选配"), QCoreApplication::translate("CGCS", "当前模型没有梁或线单元。"));
        return;
    }

    SectionOptimizationTaskDialog dialog(this);
    QHash<int, int> loadCounts;
    const auto addLoadReference = [&loadCounts](int groupId) {
        if (groupId > 0) {
            loadCounts.insert(groupId, loadCounts.value(groupId, 0) + 1);
        }
    };
    for (const gt::model::PointLoad& load : guiModel_.loads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::LineLoad& load : guiModel_.lineLoads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::SurfaceLoad& load : guiModel_.surfaceLoads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::TemperatureLoad& load : guiModel_.temperatureLoads()) {
        addLoadReference(load.groupId);
    }
    for (const gt::model::InflationLoad& load : guiModel_.inflationLoads()) {
        addLoadReference(load.groupId);
    }

    std::vector<SectionOptimizationTaskDialog::LoadGroupOption> groups;
    groups.reserve(guiModel_.loadGroups().size());
    for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
        groups.push_back({group.id, group.name, loadCounts.value(group.id, 0)});
    }
    dialog.setLoadGroupOptions(groups);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    gt::analysis::SectionOptimizationService::Options options = dialog.options();
    if (options.loadCases.empty()) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "截面选配"), QCoreApplication::translate("CGCS", "请至少添加一个荷载工况。"));
        return;
    }
    if (!options.optimizeBeams && !options.optimizeLineElements) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "截面选配"), QCoreApplication::translate("CGCS", "请至少选择一种选配目标。"));
        return;
    }

    if (dialog.optimizeBeamTargets()) {
        options.beamElementIds.reserve(guiModel_.beamElements().size());
        for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
            if (beam.enabled) {
                options.beamElementIds.push_back(beam.id);
            }
        }
    }
    const bool includeCables = dialog.optimizeCableTargets();
    const bool includeStruts = dialog.optimizeStrutTargets();
    if (includeCables || includeStruts) {
        options.lineElementIds.reserve(guiModel_.elements().size());
        for (const gt::model::Element& element : guiModel_.elements()) {
            if (!gt::model::isLineElement(element)) {
                continue;
            }
            const bool cable = gt::model::isCableRole(element.role);
            const bool strut = gt::model::isStrutRole(element.role) || !cable;
            if ((includeCables && cable) || (includeStruts && strut)) {
                options.lineElementIds.push_back(element.id);
            }
        }
    }
    options.optimizeBeams = dialog.optimizeBeamTargets() && !options.beamElementIds.empty();
    options.optimizeLineElements = (includeCables || includeStruts) && !options.lineElementIds.empty();
    if (!options.optimizeBeams && !options.optimizeLineElements) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "截面选配"),
                             QCoreApplication::translate("CGCS", "当前模型中没有匹配所选类别的索、杆或梁。"));
        return;
    }

    QPointer<SectionOptimizationMonitorDialog> monitor = new SectionOptimizationMonitorDialog(this);
    monitor->setAttribute(Qt::WA_DeleteOnClose, true);
    monitor->resetMonitor();
    monitor->setTaskRunning(true);

    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    connect(monitor.data(), &SectionOptimizationMonitorDialog::stopRequestedByUser, monitor.data(), [stopFlag]() {
        stopFlag->store(true);
    });
    sectionOptimizationMonitorDialog_ = monitor;
    sectionOptimizationStopRequested_ = stopFlag;
    sectionOptimizationRunning_ = true;
    sectionOptimizationStatusText_ = QStringLiteral("启动中");
    connect(monitor.data(), &QObject::destroyed, this, [this, monitor]() {
        if (sectionOptimizationMonitorDialog_ == monitor) {
            sectionOptimizationMonitorDialog_ = nullptr;
        }
    });

    const quint64 sourceModelVersion = modellingModelVersion_;
    const bool applyFinalSections = options.applyFinalSections;
    gt::model::GuiModel modelSnapshot = guiModel_;
    QPointer<MainWindow> window(this);
    auto lastMonitorEmitMs = std::make_shared<std::atomic_llong>(0);
    options.monitorCallback =
        [window, monitor, lastMonitorEmitMs](const gt::analysis::SectionOptimizationService::MonitorSnapshot& snapshot) {
            const bool urgentPhase = snapshot.phase == QStringLiteral("failed")
                                     || snapshot.phase == QStringLiteral("finished")
                                     || snapshot.phase == QStringLiteral("iteration_complete")
                                     || snapshot.phase.startsWith(QStringLiteral("sensitivity_guard"));
            const auto now = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count();
            const long long last = lastMonitorEmitMs->load();
            if (!urgentPhase && last > 0 && now - last < 80) {
                return;
            }
            lastMonitorEmitMs->store(now);
            if (monitor.isNull()) {
                return;
            }
            QObject* invokeContext = window.data() != nullptr
                                         ? static_cast<QObject*>(window.data())
                                         : static_cast<QObject*>(QCoreApplication::instance());
            QMetaObject::invokeMethod(invokeContext,
                                      [window, monitor, snapshot]() {
                                          if (!monitor.isNull()) {
                                              monitor->applySnapshot(snapshot);
                                          }
                                          if (window != nullptr) {
                                              QString statusText;
                                              if (snapshot.stats.totalCount > 0) {
                                                  auto formatUtilization = [](double value) {
                                                      return QString::number(std::isfinite(value) ? value : 0.0, 'f', 3);
                                                  };
                                                  statusText = QStringLiteral("第 %1 轮：目标 %2 个，替换 %3 个，增大 %4 个，减小 %5 个，未变 %6 个；最大利用率 %7，平均利用率 %8")
                                                                   .arg(snapshot.stats.iteration)
                                                                   .arg(snapshot.stats.totalCount)
                                                                   .arg(snapshot.stats.changedCount)
                                                                   .arg(snapshot.stats.increasedSectionCount)
                                                                   .arg(snapshot.stats.decreasedSectionCount)
                                                                   .arg(snapshot.stats.unchangedCount)
                                                                   .arg(formatUtilization(snapshot.stats.maxUtilization))
                                                                   .arg(formatUtilization(snapshot.stats.meanUtilization));
                                              } else {
                                                  if (snapshot.phase == QStringLiteral("analysis_iteration")
                                                      || snapshot.phase == QStringLiteral("analysis_complete")) {
                                                      statusText = QStringLiteral("第 %1 轮，分析 %2")
                                                                       .arg(snapshot.iteration)
                                                                      .arg(snapshot.loadCaseName.trimmed().isEmpty()
                                                                               ? QStringLiteral("未命名工况")
                                                                               : snapshot.loadCaseName.trimmed());
                                                  } else if (snapshot.phase == QStringLiteral("iteration_start")) {
                                                      statusText = QStringLiteral("第 %1 轮，准备分析").arg(snapshot.iteration);
                                                  } else if (snapshot.phase == QStringLiteral("iteration_complete")) {
                                                      statusText = QStringLiteral("第 %1 轮完成").arg(snapshot.iteration);
                                                  } else if (snapshot.phase == QStringLiteral("failed")) {
                                                      statusText = QStringLiteral("优化失败");
                                                  } else if (snapshot.phase == QStringLiteral("finished")) {
                                                      statusText = QStringLiteral("优化完成");
                                                  } else {
                                                      statusText = QStringLiteral("运行中");
                                                  }
                                              }
                                              window->sectionOptimizationStatusText_ = statusText;
                                              window->updateBackgroundSolveStatusButton();
                                          }
                                      },
                                      Qt::QueuedConnection);
        };
    options.stopRequestedCallback = [stopFlag]() {
        return stopFlag->load();
    };

    setStatusOverrideText(QCoreApplication::translate("CGCS", "截面选配已转入后台运行。"));
    updateBackgroundSolveStatusButton();
    std::thread([window,
                 monitor,
                 stopFlag,
                 sourceModelVersion,
                 applyFinalSections,
                 modelSnapshot = std::move(modelSnapshot),
                 options = std::move(options)]() mutable {
        gt::model::GuiModel optimizedModel;
        gt::analysis::SectionOptimizationService::Result result;
        try {
            result = gt::analysis::SectionOptimizationService::run(modelSnapshot, options, &optimizedModel);
        } catch (const std::exception& ex) {
            result.ok = false;
            result.message = QString::fromUtf8(ex.what());
        }

        auto resultPtr = std::make_shared<gt::analysis::SectionOptimizationService::Result>(std::move(result));
        auto optimizedModelPtr = std::make_shared<gt::model::GuiModel>(std::move(optimizedModel));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window,
                                       monitor,
                                       stopFlag,
                                       sourceModelVersion,
                                       applyFinalSections,
                                       resultPtr,
                                       optimizedModelPtr]() {
                                          if (window == nullptr) {
                                              return;
                                          }
                                          const bool stopped = stopFlag->load()
                                                               || (monitor != nullptr && monitor->stopRequested());
                                          if (!monitor.isNull()) {
                                              monitor->setFinished(resultPtr->ok && !stopped, resultPtr->message);
                                              if (resultPtr->ok && !stopped) {
                                                  monitor->setDesignReport(*resultPtr);
                                              }
                                          }
                                          if (window->sectionOptimizationMonitorDialog_ == monitor) {
                                              window->sectionOptimizationRunning_ = false;
                                              window->sectionOptimizationStatusText_ =
                                                  stopped
                                                      ? QStringLiteral("已停止")
                                                      : (resultPtr->ok ? QStringLiteral("已完成") : QStringLiteral("未完成"));
                                              window->sectionOptimizationStopRequested_.reset();
                                              window->updateBackgroundSolveStatusButton();
                                          }
                                          if (stopped) {
                                              window->setStatusOverrideText(QCoreApplication::translate("CGCS", "截面选配已停止。"));
                                              return;
                                          }
                                          if (!resultPtr->ok) {
                                              QMessageBox::warning(window.data(),
                                                                   QCoreApplication::translate("CGCS", "截面选配"),
                                                                   resultPtr->message);
                                              window->setStatusOverrideText(QCoreApplication::translate("CGCS", "截面选配未完成：%1")
                                                                                .arg(resultPtr->message));
                                              return;
                                          }

                                          struct SectionOptimizationUiSummary {
                                              int changed = 0;
                                              int beamChanged = 0;
                                              int lineChanged = 0;
                                              int increased = 0;
                                              int decreased = 0;
                                          };
                                          SectionOptimizationUiSummary summary;
                                          const std::vector<gt::analysis::SectionOptimizationService::ApplyAction>* actions = nullptr;
                                          if (!resultPtr->finalActions.empty()) {
                                              actions = &resultPtr->finalActions;
                                          } else if (!resultPtr->iterations.empty()) {
                                              actions = &resultPtr->iterations.back().actions;
                                          }
                                          if (actions != nullptr) {
                                              for (const gt::analysis::SectionOptimizationService::ApplyAction& action : *actions) {
                                                  if (!action.changed) {
                                                      continue;
                                                  }
                                                  ++summary.changed;
                                                  if (action.targetKind == QStringLiteral("beam")) {
                                                      ++summary.beamChanged;
                                                  } else if (action.targetKind == QStringLiteral("line")) {
                                                      ++summary.lineChanged;
                                                  }
                                                  if (action.sectionAreaChange > 0) {
                                                      ++summary.increased;
                                                  } else if (action.sectionAreaChange < 0) {
                                                      ++summary.decreased;
                                                  }
                                              }
                                          }

                                          QString writebackText = applyFinalSections
                                                                      ? QStringLiteral("已写回模型")
                                                                      : QStringLiteral("未写回模型");
                                          if (applyFinalSections) {
                                              if (window->modellingModelVersion_ != sourceModelVersion) {
                                                  writebackText = QStringLiteral("模型已变更，未写回");
                                                  QMessageBox::warning(window.data(),
                                                                       QCoreApplication::translate("CGCS", "截面选配"),
                                                                       QCoreApplication::translate("CGCS", "后台运行期间模型已被修改，截面选配结果未自动写回。"));
                                              } else if (window->prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                                                                         QStringLiteral("满应力截面选配"))) {
                                                  window->guiModel_ = *optimizedModelPtr;
                                                  window->clearViewportSelection();
                                                  window->resetTopologyDesignState();
                                                  window->resetParameterDesignState();
                                                  window->resetShapeDesignState();
                                                  window->resetAnalysisTaskState(true);
                                                  window->refreshModelTreeView();
                                                  window->refreshTaskTreeView();
                                                  window->updateDesignTreeUi();
                                                  window->refreshSceneModelBindings();
                                                  window->markProjectDirty();
                                              } else {
                                                  writebackText = QStringLiteral("用户取消写回");
                                              }
                                          }

                                          const QString designText =
                                              resultPtr->designChecks.empty()
                                                  ? QString()
                                                  : (resultPtr->designSatisfied
                                                         ? QCoreApplication::translate("CGCS", "验算全部满足（最大利用率 %1）。")
                                                               .arg(resultPtr->maxDesignUtilization, 0, 'f', 3)
                                                         : QCoreApplication::translate("CGCS", "验算 %1 根不满足（最大利用率 %2）。")
                                                               .arg(resultPtr->failedMemberCount)
                                                               .arg(resultPtr->maxDesignUtilization, 0, 'f', 3));
                                          window->setStatusOverrideText(
                                              QCoreApplication::translate("CGCS", "截面选配完成：迭代 %1 轮，更换 %2 个截面（梁 %3，线单元 %4；增大 %5，减小 %6）。%7%8")
                                                  .arg(static_cast<int>(resultPtr->iterations.size()))
                                                  .arg(summary.changed)
                                                  .arg(summary.beamChanged)
                                                  .arg(summary.lineChanged)
                                                  .arg(summary.increased)
                                                  .arg(summary.decreased)
                                                  .arg(designText, writebackText));
                                          if (!resultPtr->designChecks.empty() && !resultPtr->designSatisfied) {
                                              QStringList reasons;
                                              if (resultPtr->capacityExceededCount > 0) {
                                                  reasons.push_back(QCoreApplication::translate("CGCS", "%1 根构件在截面库内找不到满足要求的截面，需扩充截面库、放宽筛选条件或调整结构布置")
                                                                        .arg(resultPtr->capacityExceededCount));
                                              }
                                              if (resultPtr->slackCableCount > 0) {
                                                  reasons.push_back(QCoreApplication::translate("CGCS", "%1 根索在部分工况下松弛（JGJ 257 要求索不得松弛），需提高预应力")
                                                                        .arg(resultPtr->slackCableCount));
                                              }
                                              const int otherCount = resultPtr->failedMemberCount
                                                                     - resultPtr->capacityExceededCount
                                                                     - resultPtr->slackCableCount;
                                              if (otherCount > 0) {
                                                  reasons.push_back(QStringLiteral("其余不满足构件可增加迭代轮数或降低目标利用率后重新选配"));
                                              }
                                              QMessageBox::warning(window.data(),
                                                                   QCoreApplication::translate("CGCS", "截面选配"),
                                                                   (gt::ui::isEnglish()
                                                                        ? QStringLiteral("%1 member(s) failed the design check (maximum utilization %2).\n%3")
                                                                        : QStringLiteral("最终截面验算有 %1 根构件不满足规范要求（最大利用率 %2）：\n%3\n\n可在监控窗口点击“验算报告”查看逐构件明细。"))
                                                                       .arg(resultPtr->failedMemberCount)
                                                                       .arg(resultPtr->maxDesignUtilization, 0, 'f', 3)
                                                                       .arg(reasons.join(QLatin1Char('\n'))));
                                          }
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();
}

gt::analysis::FormFindingOptions MainWindow::optimizationSolverOptions() const {
    const int equilibriumIdx = gt::design::findStepIndex(parameterDesignState_, QStringLiteral("equilibrium"));
    gt::analysis::FormFindingOptions options =
        equilibriumIdx >= 0 ? parameterDesignState_.tasks[equilibriumIdx].formFindingOptions
                            : gt::design::defaultFormFindingOptions();
    applyTopSolverAdvancedOverrides(&options);
    options.considerLoads = false;
    options.activeLoadGroupIds.clear();
    options.loadGroupFactors.clear();
    options.initialGuess = gt::math::Vector::Zero(0);
    options.iterationCallback = nullptr;
    options.stageCallback = {};
    options.lmxWeakTrialCallback = {};
    return options;
}

gt::analysis::AnalysisTask& MainWindow::ensureSingleGlobalStabilityTask(int preferredId) {
    int chosenIndex = -1;
    int runningIndex = -1;
    int preferredIndex = -1;
    int lastResultIndex = -1;
    int lastMatchIndex = -1;
    for (int i = 0; i < analysisTaskState_.tasks.size(); ++i) {
        const auto& candidate = analysisTaskState_.tasks[i];
        if (candidate.typeKey != QStringLiteral("globalstability")) continue;
        lastMatchIndex = i;
        if (candidate.runtimeStatus == QStringLiteral("running")) runningIndex = i;
        if (preferredId > 0 && candidate.id == preferredId) preferredIndex = i;
        if (candidate.hasResult) lastResultIndex = i;
    }
    if (runningIndex >= 0) chosenIndex = runningIndex;
    else if (preferredIndex >= 0) chosenIndex = preferredIndex;
    else if (lastResultIndex >= 0) chosenIndex = lastResultIndex;
    else chosenIndex = lastMatchIndex;

    const gt::model::GuiModel* baseline = analysisBaselineModel();

    if (chosenIndex < 0) {
        const int id = gt::analysis::nextTaskId(analysisTaskState_);
        auto task = gt::analysis::makeGlobalStabilityTask(id, QStringLiteral("整体稳定系数"));
        if (baseline != nullptr) {
            for (const auto& group : baseline->loadGroups()) {
                task.options.activeLoadGroupIds.push_back(group.id);
            }
            task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
            task.options.considerSelfWeight = false;
        }
        analysisTaskState_.tasks.push_back(std::move(task));
        return analysisTaskState_.tasks.back();
    }

    const int chosenId = analysisTaskState_.tasks[chosenIndex].id;
    for (int i = analysisTaskState_.tasks.size() - 1; i >= 0; --i) {
        const auto& candidate = analysisTaskState_.tasks[i];
        if (candidate.typeKey != QStringLiteral("globalstability")) continue;
        if (candidate.id == chosenId || candidate.runtimeStatus == QStringLiteral("running")) continue;
        analysisTaskState_.tasks.removeAt(i);
    }

    int finalIndex = gt::analysis::findTaskIndex(analysisTaskState_, chosenId);
    if (finalIndex < 0) finalIndex = 0;
    gt::analysis::AnalysisTask& task = analysisTaskState_.tasks[finalIndex];
    task.name = QStringLiteral("整体稳定系数");

    if (baseline != nullptr && task.runtimeStatus != QStringLiteral("running") && !task.hasResult) {
        std::vector<int> validIds;
        for (int groupId : task.options.activeLoadGroupIds) {
            for (const auto& group : baseline->loadGroups()) {
                if (group.id == groupId) {
                    validIds.push_back(groupId);
                    break;
                }
            }
        }
        if (validIds.empty() && !baseline->loadGroups().empty() && task.runtimeMessage.trimmed().isEmpty()) {
            for (const auto& group : baseline->loadGroups()) {
                validIds.push_back(group.id);
            }
        }
        task.options.activeLoadGroupIds = std::move(validIds);
        task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
        task.options.considerSelfWeight = false;
    }
    return task;
}

void MainWindow::syncGlobalStabilityWindow(int preferredId) {
    if (!globalStabilityWindow_) return;
    if (!guiModel_.generalizedNodes().empty()) {
        ensureDesignedModelAnalysisInputsSynchronized();
    }
    const gt::model::GuiModel* baseline = analysisBaselineModel();
    std::vector<GlobalStabilityWindow::LoadGroupOption> loadOptions;
    if (baseline != nullptr) {
        loadOptions.reserve(baseline->loadGroups().size());
        for (const auto& group : baseline->loadGroups()) {
            loadOptions.push_back({group.id, group.name, group.autoGenerated});
        }
    }
    globalStabilityWindow_->setBaselineContext(baseline, constructionBaselineName(), loadOptions);
    globalStabilityWindow_->refresh(preferredId);
}

void MainWindow::openGlobalStabilityTool(int taskId) {
    bool hasSavedStabilityResult = false;
    for (const auto& candidate : analysisTaskState_.tasks) {
        if (candidate.typeKey == QStringLiteral("globalstability") && candidate.hasResult) {
            hasSavedStabilityResult = true;
            break;
        }
    }
    if (!hasSavedStabilityResult && !ensureAnalysisPrerequisite(QStringLiteral("整体稳定分析"))) {
        return;
    }
    if (!guiModel_.generalizedNodes().empty()) {
        ensureDesignedModelAnalysisInputsSynchronized();
    }
    int existingTaskId = taskId;
    if (existingTaskId <= 0) {
        for (const auto& candidate : analysisTaskState_.tasks) {
            if (candidate.typeKey == QStringLiteral("globalstability")) {
                existingTaskId = candidate.id;
                if (candidate.hasResult || candidate.runtimeStatus == QStringLiteral("running")) break;
            }
        }
    }
    if (existingTaskId > 0) {
        existingTaskId = ensureSingleGlobalStabilityTask(existingTaskId).id;
    }

    if (!globalStabilityWindow_) {
        auto* dialog = new GlobalStabilityWindow(analysisTaskState_, this);
        globalStabilityWindow_ = dialog;
        dialog->setAttribute(Qt::WA_DeleteOnClose);
        if (viewport_) dialog->viewport()->setDisplayStyle(viewport_->displayStyle());
        connect(dialog, &GlobalStabilityWindow::activated, this, [this, dialog] {
            if (!guiModel_.generalizedNodes().empty()) {
                ensureDesignedModelAnalysisInputsSynchronized();
            }
            const gt::model::GuiModel* baseline = analysisBaselineModel();
            std::vector<GlobalStabilityWindow::LoadGroupOption> loadOptions;
            if (baseline != nullptr) {
                loadOptions.reserve(baseline->loadGroups().size());
                for (const auto& group : baseline->loadGroups()) {
                    loadOptions.push_back({group.id, group.name, group.autoGenerated});
                }
            }
            dialog->setBaselineContext(baseline, constructionBaselineName(), loadOptions);
        });
        connect(dialog,
                &GlobalStabilityWindow::settingsChanged,
                this,
                [this](int id,
                       const gt::analysis::FormFindingOptions& loadOptions,
                       const gt::analysis::GlobalStabilityOptions& stabilityOptions) {
                    const bool hadTask = findAnalysisTask(id) != nullptr;
                    auto& task = ensureSingleGlobalStabilityTask(id);
                    if (task.runtimeStatus == QStringLiteral("running")) return;
                    task.options = loadOptions;
                    task.globalStabilityOptions = stabilityOptions;
                    if (!hadTask) refreshTaskTreeView();
                    markProjectDirty();
                });
        connect(dialog,
                &GlobalStabilityWindow::runRequested,
                this,
                [this](int id,
                       const gt::analysis::FormFindingOptions& loadOptions,
                       const gt::analysis::GlobalStabilityOptions& stabilityOptions) {
                    if (refuseSolveWhileConstructionRunning() || sectionOptimizationRunning_) return;
                    if (!ensureAnalysisPrerequisite(QStringLiteral("整体稳定分析"))) return;
                    auto& task = ensureSingleGlobalStabilityTask(id);
                    if (task.runtimeStatus == QStringLiteral("running")) return;
                    task.options = loadOptions;
                    task.globalStabilityOptions = stabilityOptions;
                    markProjectDirty();
                    startBackgroundGlobalStabilityTask(task);
                });
        connect(dialog, &GlobalStabilityWindow::stopRequested, this, [this](int id) {
            for (auto& job : backgroundSolveJobs_)
                if (job.running
                    && job.jobKind == QStringLiteral("analysis_globalstability")
                    && (id <= 0 || job.taskId == id))
                    job.stopRequested->store(true);
        });
        connect(dialog, &GlobalStabilityWindow::previewChanged, this, [this, dialog](const auto& model, const auto& reference) {
            const auto displacement = buildDisplacementScalarStyle(model, &reference, QStringLiteral("total"));
            SceneViewportWidget::NodalScalarStyle style;
            style.enabled = displacement.enabled;
            style.maxValue = displacement.maxValue;
            style.displayMinValue = displacement.displayMinValue;
            style.displayMaxValue = displacement.displayMaxValue;
            style.valuesBySubnodeId = displacement.valuesBySubnodeId;
            style.label = displacement.label;
            dialog->viewport()->setNodalScalarStyle(style);
        });
    }
    syncGlobalStabilityWindow(existingTaskId);
    updateGlobalStabilityProgress();
    globalStabilityWindow_->show();
    globalStabilityWindow_->raise();
    globalStabilityWindow_->activateWindow();
}

void MainWindow::updateGlobalStabilityProgress() {
    if (!globalStabilityWindow_) return;
    for (const auto& job : backgroundSolveJobs_) {
        if (!job.running || job.jobKind != QStringLiteral("analysis_globalstability")
            || job.taskId != globalStabilityWindow_->selectedId()) continue;
        const int direction = job.points.isEmpty() ? 0 : job.points.back().stepIndex;
        QVector<QPointF> points;
        for (const auto& p : job.points) if (p.stepIndex == direction) points.append(QPointF(p.x, p.y));
        globalStabilityWindow_->showProgress(job.statusText, points, direction);
        break;
    }
}

void MainWindow::openCableRuptureDynamicTool() {
    if (currentWorkspaceTab_ != AnalysisTab) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "断索动力分析"),
                                 QCoreApplication::translate("CGCS", "请切换到分析工作区后再使用断索动力分析。"));
        return;
    }
    if (!ensureAnalysisPrerequisite(QStringLiteral("断索动力分析"))) {
        return;
    }
    if (analysisBaselineModel() == nullptr) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "断索动力分析"),
                             QCoreApplication::translate("CGCS", "没有可用于分析的设计模型。"));
        return;
    }

    // 复用动力时程弹窗，分析类型预选到"断索分析"（用户无需再切下拉）。
    const int newTaskId = gt::analysis::nextTaskId(analysisTaskState_);
    gt::analysis::AnalysisTask newTask = gt::analysis::makeDynamicTask(
        newTaskId,
        QCoreApplication::translate("CGCS", "断索动力 %1").arg(analysisTaskState_.tasks.size() + 1));
    gt::analysis::DynamicAnalysisOptions& opt = newTask.dynamicOptions;
    opt.analysisType = QStringLiteral("cable_rupture");
    opt.integrator = gt::analysis::DynamicIntegrator::HHTAlpha; // 断索阶跃→默认数值阻尼
    opt.hhtAlpha = -0.05;
    opt.massModel = QStringLiteral("lumped");

    if (!editDynamicAnalysisTask(newTask, true)) {
        return;
    }
    analysisTaskState_.tasks.push_back(std::move(newTask));
    refreshTaskTreeView();
    if (QTreeWidgetItem* taskItem = findAnalysisTaskTreeItem(taskTree_, newTaskId)) {
        taskTree_->setCurrentItem(taskItem);
    }
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已创建断索动力任务，在任务上右键运行分析。"));
}

void MainWindow::openDrivenDynamicTool() {
    if (currentWorkspaceTab_ != AnalysisTab) {
        QMessageBox::information(this,
                                 QCoreApplication::translate("CGCS", "驱动动力分析"),
                                 QCoreApplication::translate("CGCS", "请切换到分析工作区后再使用驱动动力分析。"));
        return;
    }
    if (!ensureAnalysisPrerequisite(QStringLiteral("驱动动力分析"))) {
        return;
    }
    if (analysisBaselineModel() == nullptr) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "驱动动力分析"),
                             QCoreApplication::translate("CGCS", "没有可用于分析的设计模型。"));
        return;
    }

    // 复用动力时程弹窗，分析类型预选到"驱动分析"（用户无需再切下拉）。
    const int newTaskId = gt::analysis::nextTaskId(analysisTaskState_);
    gt::analysis::AnalysisTask newTask = gt::analysis::makeDynamicTask(
        newTaskId,
        QCoreApplication::translate("CGCS", "驱动动力 %1").arg(analysisTaskState_.tasks.size() + 1));
    gt::analysis::DynamicAnalysisOptions& opt = newTask.dynamicOptions;
    opt.analysisType = QStringLiteral("driven");
    opt.integrator = gt::analysis::DynamicIntegrator::HHTAlpha; // 驱动起停有加速度阶跃→默认数值阻尼
    opt.hhtAlpha = -0.05;
    opt.massModel = QStringLiteral("lumped");

    if (!editDynamicAnalysisTask(newTask, true)) {
        return;
    }
    analysisTaskState_.tasks.push_back(std::move(newTask));
    refreshTaskTreeView();
    if (QTreeWidgetItem* taskItem = findAnalysisTaskTreeItem(taskTree_, newTaskId)) {
        taskTree_->setCurrentItem(taskItem);
    }
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "已创建驱动动力任务，在任务上右键运行分析。"));
}

void MainWindow::openModelHealthCheckTool() {
    struct HealthIssue {
        QString severity;
        QString kind;
        QString objectType;
        int objectId = 0;
        QString message;
    };

    std::vector<HealthIssue> issues;
    int errorCount = 0;
    int warningCount = 0;
    const auto addIssue = [&issues, &errorCount, &warningCount](const QString& severity,
                                                               const QString& kind,
                                                               const QString& objectType,
                                                               int objectId,
                                                               const QString& message) {
        if (severity == QStringLiteral("error")) {
            ++errorCount;
        } else {
            ++warningCount;
        }
        issues.push_back({severity, kind, objectType, objectId, message});
    };
    const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
    const auto loadGroupOk = [this](int groupId) {
        return groupId > 0 && guiModel_.findLoadGroup(groupId) != nullptr;
    };

    int subnodeCount = 0;
    int lineCount = 0;
    int membraneCount = 0;
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        subnodeCount += static_cast<int>(node.subnodes.size());
        if (node.subnodes.empty()) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("empty_node"),
                     QStringLiteral("generalizedNode"),
                     node.id,
                     QStringLiteral("节点没有子节点。"));
        }
    }
    if (guiModel_.generalizedNodes().empty()) {
        addIssue(QStringLiteral("warning"),
                 QStringLiteral("empty_model"),
                 QStringLiteral("model"),
                 0,
                 QStringLiteral("当前模型没有节点。"));
    }

    for (const gt::model::Element& element : guiModel_.elements()) {
        const bool membrane = gt::model::isMembraneElement(element);
        membrane ? ++membraneCount : ++lineCount;
        const QString objectType = membrane ? QStringLiteral("membraneElement") : QStringLiteral("lineElement");
        const int minSubnodes = membrane ? 3 : 2;
        if (static_cast<int>(element.subnodeIds.size()) < minSubnodes) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("insufficient_subnodes"),
                     objectType,
                     element.id,
                     QStringLiteral("构件引用的子节点数量不足。"));
        }
        for (int subnodeId : element.subnodeIds) {
            if (guiModel_.findSubnode(subnodeId) == nullptr) {
                addIssue(QStringLiteral("error"),
                         QStringLiteral("missing_subnode"),
                         objectType,
                         element.id,
                         QCoreApplication::translate("CGCS", "构件引用了不存在的子节点 %1。").arg(subnodeId));
            }
        }
        if (membrane) {
            if (!(guiModel_.membraneAreaPrecise(element.subnodeIds) > 0.0)) {
                addIssue(QStringLiteral("error"),
                         QStringLiteral("degenerate_membrane_area"),
                         objectType,
                         element.id,
                         QStringLiteral("膜单元当前面积无效或接近 0。"));
            }
            if (!positive(element.elasticModulus) || !positive(element.thickness)) {
                addIssue(QStringLiteral("error"),
                         QStringLiteral("invalid_membrane_material"),
                         objectType,
                         element.id,
                         QStringLiteral("膜弹性模量 E 和厚度 h 必须大于 0。"));
            }
        } else {
            if (!(guiModel_.sequenceLengthPrecise(element.subnodeIds) > 0.0)) {
                addIssue(QStringLiteral("error"),
                         QStringLiteral("degenerate_line_length"),
                         objectType,
                         element.id,
                         QStringLiteral("索/杆当前长度无效或接近 0。"));
            }
            if (element.analysisType == 1 && (!positive(element.stiffness) || !positive(element.restLength))) {
                addIssue(QStringLiteral("error"),
                         QStringLiteral("invalid_line_material"),
                         objectType,
                         element.id,
                         QStringLiteral("type1 索/杆轴向刚度和原长必须大于 0。"));
            }
            if (element.analysisType != 1 && !positive(element.elasticModulus)) {
                addIssue(QStringLiteral("warning"),
                         QStringLiteral("line_elastic_modulus_missing"),
                         objectType,
                         element.id,
                         QStringLiteral("线单元弹性模量无效，部分分析或选配可能无法使用。"));
            }
        }
    }

    for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
        if (!beam.enabled) {
            continue;
        }
        if (guiModel_.findSubnode(beam.startSubnodeId) == nullptr
            || guiModel_.findSubnode(beam.endSubnodeId) == nullptr) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("missing_beam_endpoint"),
                     QStringLiteral("beamElement"),
                     beam.id,
                     QStringLiteral("梁端点子节点引用无效。"));
        }
        if (!positive(beam.elasticModulus) || !positive(beam.area)) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("invalid_beam_material"),
                     QStringLiteral("beamElement"),
                     beam.id,
                     QStringLiteral("梁弹性模量 E 和截面面积 A 必须大于 0。"));
        }
    }

    for (const gt::model::PointLoad& load : guiModel_.loads()) {
        if (!loadGroupOk(load.groupId) || guiModel_.findSubnode(load.targetSubnodeId) == nullptr) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("invalid_point_load_target"),
                     QStringLiteral("pointLoad"),
                     load.id,
                     QStringLiteral("点荷载荷载组或目标子节点无效。"));
        }
    }
    for (const gt::model::LineLoad& load : guiModel_.lineLoads()) {
        const bool targetOk = load.targetKind == gt::model::LineLoadTargetKind::BeamElement
                                  ? guiModel_.findBeamElement(load.targetElementId) != nullptr
                                  : guiModel_.findElement(load.targetElementId) != nullptr;
        if (!loadGroupOk(load.groupId) || !targetOk) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("invalid_line_load_target"),
                     QStringLiteral("lineLoad"),
                     load.id,
                     QStringLiteral("线荷载荷载组或目标构件无效。"));
        }
    }
    for (const gt::model::SurfaceLoad& load : guiModel_.surfaceLoads()) {
        bool targetOk = !load.targetSubnodeIds.empty();
        for (int subnodeId : load.targetSubnodeIds) {
            targetOk = targetOk && guiModel_.findSubnode(subnodeId) != nullptr;
        }
        if (!loadGroupOk(load.groupId) || !targetOk) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("invalid_surface_load_target"),
                     QStringLiteral("surfaceLoad"),
                     load.id,
                     QStringLiteral("面荷载荷载组或目标子节点无效。"));
        }
    }
    for (const gt::model::TemperatureLoad& load : guiModel_.temperatureLoads()) {
        bool targetOk = !load.targets.empty();
        for (const gt::model::TemperatureLoadTarget& target : load.targets) {
            const bool oneOk = target.kind == gt::model::TemperatureLoadTargetKind::BeamElement
                                   ? guiModel_.findBeamElement(target.elementId) != nullptr
                                   : guiModel_.findElement(target.elementId) != nullptr;
            targetOk = targetOk && oneOk;
        }
        if (!loadGroupOk(load.groupId) || !targetOk) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("invalid_temperature_load_target"),
                     QStringLiteral("temperatureLoad"),
                     load.id,
                     QStringLiteral("温度荷载荷载组或目标构件无效。"));
        }
    }
    for (const gt::model::InflationLoad& load : guiModel_.inflationLoads()) {
        double volume = 0.0;
        QString error;
        if (!loadGroupOk(load.groupId)
            || !guiModel_.inflationCavityVolume(load.targetMembraneElementIds,
                                                load.closureMode,
                                                &volume,
                                                &error)) {
            addIssue(QStringLiteral("error"),
                     QStringLiteral("invalid_inflation_cavity"),
                     QStringLiteral("inflationLoad"),
                     load.id,
                     error.isEmpty() ? QStringLiteral("充气荷载气室无效。") : error);
        }
    }

    for (const gt::model::Constraint& constraint : guiModel_.constraints()) {
        for (int subnodeId : constraint.subnodeIds) {
            if (guiModel_.findSubnode(subnodeId) == nullptr) {
                addIssue(QStringLiteral("error"),
                         QStringLiteral("missing_constraint_subnode"),
                         QStringLiteral("constraint"),
                         constraint.id,
                         QCoreApplication::translate("CGCS", "约束引用了不存在的子节点 %1。").arg(subnodeId));
            }
        }
    }

    // —— 工程性检查：覆盖既往实际事故模式（无支座刚体漂移、同节点冗余全锁支座致动力
    //    KKT 奇异、零质量自由节点致动力质量阵非正定），以及重复/重叠等常见建模失误。 ——
    const bool hasStructure =
        lineCount + membraneCount > 0 || !guiModel_.beamElements().empty();

    std::map<int, std::array<bool, 3>> subnodeFixedDirs;
    for (const gt::model::Constraint& constraint : guiModel_.constraints()) {
        for (int subnodeId : constraint.subnodeIds) {
            std::array<bool, 3>& fixed = subnodeFixedDirs[subnodeId];
            for (int axis = 0; axis < 3; ++axis) {
                fixed[static_cast<std::size_t>(axis)] =
                    fixed[static_cast<std::size_t>(axis)]
                    || constraint.fixedTranslations[static_cast<std::size_t>(axis)];
            }
        }
    }
    bool anySupport = false;
    for (const auto& entry : subnodeFixedDirs) {
        anySupport = anySupport || entry.second[0] || entry.second[1] || entry.second[2];
    }
    if (hasStructure && !anySupport) {
        addIssue(QStringLiteral("error"),
                 QStringLiteral("no_support"),
                 QStringLiteral("model"),
                 0,
                 QStringLiteral("模型没有任何固定平移的支座约束，静力/找形会发生刚体漂移。"));
    }

    const auto fullyFixed = [&subnodeFixedDirs](int subnodeId) {
        const auto it = subnodeFixedDirs.find(subnodeId);
        return it != subnodeFixedDirs.end() && it->second[0] && it->second[1] && it->second[2];
    };
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        int fullyFixedCount = 0;
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (fullyFixed(subnode.id)) {
                ++fullyFixedCount;
            }
        }
        if (fullyFixedCount >= 3) {
            addIssue(QStringLiteral("warning"),
                     QStringLiteral("redundant_full_supports"),
                     QStringLiteral("generalizedNode"),
                     node.id,
                     QStringLiteral("同一节点上有 %1 个全锁支座子节点，约束数超过刚体自由度即冗余，"
                                    "动力分析可能矩阵奇异（建议减少固定方向，或线性求解器选 auto/damped_lm）。")
                         .arg(fullyFixedCount));
        }
    }

    std::unordered_set<int> referencedSubnodes;
    for (const gt::model::Element& element : guiModel_.elements()) {
        for (int subnodeId : element.subnodeIds) {
            referencedSubnodes.insert(subnodeId);
        }
    }
    for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
        referencedSubnodes.insert(beam.startSubnodeId);
        referencedSubnodes.insert(beam.endSubnodeId);
    }
    constexpr int kMaxListedIssuesPerKind = 20;
    int orphanCount = 0;
    if (hasStructure) {
        for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
            for (const gt::model::Subnode& subnode : node.subnodes) {
                if (referencedSubnodes.count(subnode.id) > 0) {
                    continue;
                }
                ++orphanCount;
                if (orphanCount <= kMaxListedIssuesPerKind) {
                    addIssue(QStringLiteral("warning"),
                             QStringLiteral("orphan_subnode"),
                             QStringLiteral("subnode"),
                             subnode.id,
                             QStringLiteral("子节点未被任何单元引用；自由零质量节点会使动力/模态分析失败。"));
                }
            }
        }
        if (orphanCount > kMaxListedIssuesPerKind) {
            addIssue(QStringLiteral("warning"),
                     QStringLiteral("orphan_subnode"),
                     QStringLiteral("model"),
                     0,
                     QCoreApplication::translate("CGCS", "共 %1 个未引用子节点，仅列出前 %2 个。")
                         .arg(orphanCount)
                         .arg(kMaxListedIssuesPerKind));
        }
    }

    std::map<std::pair<int, int>, int> lineEndpointOwners;
    for (const gt::model::Element& element : guiModel_.elements()) {
        if (gt::model::isMembraneElement(element) || element.subnodeIds.size() != 2) {
            continue;
        }
        const std::pair<int, int> key =
            std::minmax(element.subnodeIds[0], element.subnodeIds[1]);
        const auto inserted = lineEndpointOwners.emplace(key, element.id);
        if (!inserted.second) {
            addIssue(QStringLiteral("warning"),
                     QStringLiteral("duplicate_line_element"),
                     QStringLiteral("lineElement"),
                     element.id,
                     QCoreApplication::translate("CGCS", "与单元 %1 端点完全相同，疑似重复建模。")
                         .arg(inserted.first->second));
        }
    }

    // 重合子节点：1e-6 m 栅格哈希粗筛（同格再精判），提示应使用“合点”。
    std::map<std::tuple<long long, long long, long long>, int> coordinateBuckets;
    int coincidentCount = 0;
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            const gt::math::Vector3& p = subnode.preciseLocalCoord;
            const auto key = std::make_tuple(static_cast<long long>(std::llround(p(0) * 1.0e6)),
                                             static_cast<long long>(std::llround(p(1) * 1.0e6)),
                                             static_cast<long long>(std::llround(p(2) * 1.0e6)));
            const auto inserted = coordinateBuckets.emplace(key, subnode.id);
            if (!inserted.second && inserted.first->second != subnode.id) {
                ++coincidentCount;
                if (coincidentCount <= kMaxListedIssuesPerKind) {
                    addIssue(QStringLiteral("warning"),
                             QStringLiteral("coincident_subnodes"),
                             QStringLiteral("subnode"),
                             subnode.id,
                             QCoreApplication::translate("CGCS", "与子节点 %1 坐标重合（<1e-6 m）；如属同一位置请使用“合点”。")
                                 .arg(inserted.first->second));
                }
            }
        }
    }
    if (coincidentCount > kMaxListedIssuesPerKind) {
        addIssue(QStringLiteral("warning"),
                 QStringLiteral("coincident_subnodes"),
                 QStringLiteral("model"),
                 0,
                 QCoreApplication::translate("CGCS", "共 %1 组重合子节点，仅列出前 %2 组。")
                     .arg(coincidentCount)
                     .arg(kMaxListedIssuesPerKind));
    }

    int zeroDensityCount = 0;
    for (const gt::model::Element& element : guiModel_.elements()) {
        if (!gt::model::isMembraneElement(element) && !(element.density > 0.0)) {
            ++zeroDensityCount;
        }
    }
    for (const gt::model::BeamElement& beam : guiModel_.beamElements()) {
        if (beam.enabled && !(beam.density > 0.0)) {
            ++zeroDensityCount;
        }
    }
    if (zeroDensityCount > 0) {
        addIssue(QStringLiteral("warning"),
                 QStringLiteral("zero_density_members"),
                 QStringLiteral("model"),
                 0,
                 QStringLiteral("有 %1 个索/杆/梁密度≤0：静力不受影响，但动力/模态会因零质量自由度"
                                "导致质量阵非正定而失败。")
                     .arg(zeroDensityCount));
    }

    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "模型健康检查"));
    dialog.resize(gt::ui::dps(760, 560));
    dialog.setMinimumSize(gt::ui::dps(620, 420));
    auto* rootLayout = new QVBoxLayout(&dialog);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(8));

    const QString statusText = errorCount > 0
                                   ? QCoreApplication::translate("CGCS", "发现 %1 个错误、%2 个警告").arg(errorCount).arg(warningCount)
                                   : (warningCount > 0
                                          ? QCoreApplication::translate("CGCS", "发现 %1 个警告").arg(warningCount)
                                          : QStringLiteral("未发现明显错误"));
    auto* summaryLabel = new QLabel(QCoreApplication::translate("CGCS", "%1\n节点 %2，子节点 %3，索/杆 %4，膜 %5，梁 %6，荷载组 %7。")
                                        .arg(statusText)
                                        .arg(guiModel_.generalizedNodes().size())
                                        .arg(subnodeCount)
                                        .arg(lineCount)
                                        .arg(membraneCount)
                                        .arg(guiModel_.beamElements().size())
                                        .arg(guiModel_.loadGroups().size()),
                                    &dialog);
    summaryLabel->setWordWrap(true);
    summaryLabel->setStyleSheet(errorCount > 0
                                    ? QStringLiteral("font-weight: 600; color: #ef7b6b;")
                                    : QStringLiteral("font-weight: 600; color: #3fb970;"));
    rootLayout->addWidget(summaryLabel);

    auto* issueTable = new QTableWidget(&dialog);
    issueTable->setColumnCount(5);
    issueTable->setHorizontalHeaderLabels({
        QStringLiteral("级别"),
        QStringLiteral("类型"),
        QStringLiteral("对象"),
        QStringLiteral("ID"),
        QStringLiteral("说明")
    });
    issueTable->verticalHeader()->setVisible(false);
    issueTable->setEditTriggers(QAbstractItemView::NoEditTriggers);
    issueTable->setSelectionBehavior(QAbstractItemView::SelectRows);
    issueTable->setRowCount(static_cast<int>(issues.size()));
    for (int row = 0; row < static_cast<int>(issues.size()); ++row) {
        const HealthIssue& issue = issues[static_cast<size_t>(row)];
        issueTable->setItem(row, 0, new QTableWidgetItem(issue.severity == QStringLiteral("error")
                                                             ? QCoreApplication::translate("CGCS", "错误")
                                                             : QCoreApplication::translate("CGCS", "警告")));
        issueTable->setItem(row, 1, new QTableWidgetItem(issue.kind));
        issueTable->setItem(row, 2, new QTableWidgetItem(issue.objectType));
        issueTable->setItem(row, 3, new QTableWidgetItem(issue.objectId > 0 ? QString::number(issue.objectId) : QString()));
        issueTable->setItem(row, 4, new QTableWidgetItem(issue.message));
    }
    issueTable->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    issueTable->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    issueTable->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    issueTable->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    issueTable->horizontalHeader()->setSectionResizeMode(4, QHeaderView::Stretch);
    rootLayout->addWidget(issueTable, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok, &dialog);
    if (QPushButton* okButton = buttonBox->button(QDialogButtonBox::Ok)) {
        okButton->setText(QCoreApplication::translate("CGCS", "关闭"));
    }
    connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    rootLayout->addWidget(buttonBox);

    setStatusOverrideText(QCoreApplication::translate("CGCS", "模型健康检查完成：%1").arg(statusText));
    dialog.exec();
}
