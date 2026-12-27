// MainWindow 设计/分析任务执行（execute*/startBackground*/edit*Task 及其后台
// 求解 runner）。从 MainWindow.cpp 拆出的编译单元：同一个 MainWindow 类，仅
// 定义分文件；本块独占的旧匿名命名空间助手随块搬入下方匿名命名空间。
#include "MainWindow.h"
#include "model/AxialSpring.h"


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
#include "dialogs/GlobalStabilityWindow.h"
#include "dialogs/NodeCreationDialog.h"
#include "dialogs/ForceFindingTaskDialog.h"
#include "dialogs/ForceOptimizationDialog.h"
#include "dialogs/ParameterDesignTaskDialog.h"
#include "dialogs/TopologyFindingTaskDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/JointDriveDialog.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/DrivenContact.h"
#include "model/ModelContact.h"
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
#include "analysis/GlobalStabilityAnalysisService.h"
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

using namespace gt::mainwindow_post;
using namespace gt::mainwindow_tasks;
using gt::util::decodeExceptionText;

namespace {
void enforceUnilateralForces(gt::analysis::FormFindingResult& frame,
                             const gt::analysis::DynamicAnalysisOptions& options) {
    const auto ids = options.robotDynamics.value("tensionOnly").toArray();
    if (ids.isEmpty()) return;
    const auto& numbers = frame.tables.modelElementIds;
    for (size_t i=0; i<std::min(numbers.size(),frame.elementForces.size()); ++i)
        if (ids.contains(numbers[i]) && frame.elementForces[i]<0.) frame.elementForces[i]=0.;
}


QVector<DrivenSimulationTaskDialog::BaseTaskOption> toDialogBaseTaskOptions(
    const QVector<MainWindow::DrivenBaseTaskRef>& refs) {
    QVector<DrivenSimulationTaskDialog::BaseTaskOption> options;
    options.reserve(refs.size());
    for (const auto& ref : refs) {
        DrivenSimulationTaskDialog::BaseTaskOption option;
        option.sourceKey = ref.sourceKey;
        option.taskId = ref.taskId;
        option.label = ref.label;
        option.name = ref.name;
        options.push_back(option);
    }
    return options;
}

QVector<DrivenSimulationTaskDialog::ElementOption> toDialogElementOptions(
    const QVector<MainWindow::DrivenElementOption>& refs) {
    QVector<DrivenSimulationTaskDialog::ElementOption> options;
    options.reserve(refs.size());
    for (const auto& ref : refs) {
        DrivenSimulationTaskDialog::ElementOption option;
        option.id = ref.id;
        option.segmentIndex = ref.segmentIndex;
        option.label = ref.label;
        option.shortLabel = ref.shortLabel.isEmpty()
                                ? (ref.segmentIndex > 0
                                       ? QStringLiteral("E%1-S%2").arg(ref.id).arg(ref.segmentIndex)
                                       : QStringLiteral("E%1").arg(ref.id))
                                : ref.shortLabel;
        option.defaultLength = ref.defaultLength;
        options.push_back(option);
    }
    return options;
}

QVector<DrivenSimulationTaskDialog::InflationLoadOption> toDialogInflationLoadOptions(
    const gt::model::GuiModel& model) {
    QVector<DrivenSimulationTaskDialog::InflationLoadOption> options;

    std::unordered_map<int, const gt::model::Element*> membranes;
    std::map<std::pair<int, int>, std::vector<int>> edgeToElements;
    for (const gt::model::Element& element : model.elements()) {
        if (!gt::model::isMembraneElement(element)
            || element.analysisType != 1
            || element.subnodeIds.size() != 3) {
            continue;
        }
        membranes.emplace(element.id, &element);
        for (int idx = 0; idx < 3; ++idx) {
            int a = element.subnodeIds[static_cast<std::size_t>(idx)];
            int b = element.subnodeIds[static_cast<std::size_t>((idx + 1) % 3)];
            if (a <= 0 || b <= 0 || a == b) {
                continue;
            }
            if (a > b) {
                std::swap(a, b);
            }
            edgeToElements[{a, b}].push_back(element.id);
        }
    }

    std::unordered_set<int> visited;
    int chamberIndex = 1;
    for (const auto& entry : membranes) {
        const int seedId = entry.first;
        if (visited.find(seedId) != visited.end()) {
            continue;
        }
        std::vector<int> stack = {seedId};
        std::vector<int> region;
        while (!stack.empty()) {
            const int id = stack.back();
            stack.pop_back();
            if (!visited.insert(id).second) {
                continue;
            }
            region.push_back(id);
            const gt::model::Element* element = membranes[id];
            for (int idx = 0; idx < 3; ++idx) {
                int a = element->subnodeIds[static_cast<std::size_t>(idx)];
                int b = element->subnodeIds[static_cast<std::size_t>((idx + 1) % 3)];
                if (a > b) {
                    std::swap(a, b);
                }
                const auto edgeIt = edgeToElements.find({a, b});
                if (edgeIt == edgeToElements.end()) {
                    continue;
                }
                for (int neighborId : edgeIt->second) {
                    if (visited.find(neighborId) == visited.end()) {
                        stack.push_back(neighborId);
                    }
                }
            }
        }
        std::sort(region.begin(), region.end());
        if (region.empty()) {
            continue;
        }

        double currentVolume = 0.0;
        gt::model::InflationClosureMode closureMode = gt::model::InflationClosureMode::ClosedSurface;
        if (!model.inflationCavityVolume(region,
                                         closureMode,
                                         &currentVolume,
                                         nullptr)) {
            closureMode = gt::model::InflationClosureMode::AutoPlanarCap;
            if (!model.inflationCavityVolume(region,
                                             closureMode,
                                             &currentVolume,
                                             nullptr)) {
                continue;
            }
        }

        DrivenSimulationTaskDialog::InflationLoadOption option;
        option.id = chamberIndex++;
        option.shortLabel = QStringLiteral("C%1").arg(option.id);
        option.label = QCoreApplication::translate("CGCS", "气室 %1 | 膜单元 %2 | V=%3 m3")
                           .arg(option.id)
                           .arg(static_cast<int>(region.size()))
                           .arg(currentVolume, 0, 'g', 6);
        option.targetMembraneElementIds = region;
        option.membraneElementCount = static_cast<int>(region.size());
        option.closureMode =
            closureMode == gt::model::InflationClosureMode::AutoPlanarCap
                ? QStringLiteral("auto_planar_cap")
                : QStringLiteral("closed_surface");
        option.currentVolume = currentVolume;
        option.referenceVolumeDelta = 0.0;
        option.initialGaugePressure = 0.0;
        option.externalPressure = 101325.0;
        option.gasTemperature = 293.15;
        option.volumeRegularization = 0.0;
        option.reverseDirection = false;
        options.push_back(option);
    }
    return options;
}

QVector<DrivenSimulationTaskDialog::JointOption> toDialogJointOptions(
    const gt::model::GuiModel& model) {
    QVector<DrivenSimulationTaskDialog::JointOption> options;
    int index = 1;
    for (const gt::model::Constraint& constraint : model.constraints()) {
        const QString type = constraint.type.trimmed().toLower();
        if (type != QStringLiteral("revolute") && type != QStringLiteral("prismatic")) {
            continue;
        }
        DrivenSimulationTaskDialog::JointOption option;
        option.id = constraint.id;
        option.type = type;
        option.coordinate = type == QStringLiteral("revolute")
                                ? QStringLiteral("angle")
                                : QStringLiteral("translation");
        option.shortLabel = QStringLiteral("J%1").arg(index++);
        option.label = QStringLiteral("%1 | %2")
                           .arg(constraint.name.isEmpty()
                                    ? QStringLiteral("约束 %1").arg(constraint.id)
                                    : constraint.name)
                           .arg(type == QStringLiteral("revolute")
                                    ? QStringLiteral("转动副角度")
                                    : QStringLiteral("棱柱副位移"));
        options.push_back(option);
    }
    return options;
}

QVector<DrivenSimulationTaskDialog::SupportOption> toDialogSupportOptions(
    const gt::model::GuiModel& model) {
    QVector<DrivenSimulationTaskDialog::SupportOption> options;
    int index = 1;
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || constraint.subnodeIds.empty()) {
            continue;
        }
        DrivenSimulationTaskDialog::SupportOption option;
        option.id = constraint.id;
        option.fixedTranslations = constraint.fixedTranslations;
        option.shortLabel = QStringLiteral("S%1").arg(index++);
        QStringList fixedNames;
        if (constraint.fixedTranslations[0]) fixedNames << QStringLiteral("X");
        if (constraint.fixedTranslations[1]) fixedNames << QStringLiteral("Y");
        if (constraint.fixedTranslations[2]) fixedNames << QStringLiteral("Z");
        option.label = QCoreApplication::translate("CGCS", "%1 | 已固定 %2")
                           .arg(constraint.name.isEmpty()
                                    ? QStringLiteral("支座 %1").arg(constraint.id)
                                    : constraint.name)
                           .arg(fixedNames.isEmpty() ? QStringLiteral("无") : fixedNames.join(QChar('/')));
        options.push_back(option);
    }
    return options;
}

bool isRestLengthDriveTarget(const gt::model::Element& element) {
    return gt::model::isLineElement(element) && !gt::model::isAxialSpring(element)
           && element.subnodeIds.size() >= 2;
}

QSet<int> availableDrivenElementIdSet(const gt::model::GuiModel& sourceModel) {
    QSet<int> ids;
    for (const auto& element : sourceModel.elements()) {
        if (isRestLengthDriveTarget(element)) ids.insert(element.id);
    }
    return ids;
}

QString stabilityProgressStageLabel(const QString& stageKey) {
    const QString key = stageKey.trimmed().toLower();
    if (key == QStringLiteral("prepare")) return QCoreApplication::translate("CGCS", "准备数据");
    if (key == QStringLiteral("element_table")) return QCoreApplication::translate("CGCS", "整理单元表");
    if (key == QStringLiteral("constraints")) return QCoreApplication::translate("CGCS", "整理约束");
    if (key == QStringLiteral("build_system")) return QCoreApplication::translate("CGCS", "建立方程");
    if (key == QStringLiteral("state")) return QCoreApplication::translate("CGCS", "整理平衡态");
    if (key == QStringLiteral("jacobian")) return QCoreApplication::translate("CGCS", "计算 Jacobian");
    if (key == QStringLiteral("constraint_matrix")) return QCoreApplication::translate("CGCS", "提取约束矩阵");
    if (key == QStringLiteral("energy_matrix")) return QCoreApplication::translate("CGCS", "组装投影刚度");
    if (key == QStringLiteral("constraint_space")) return QCoreApplication::translate("CGCS", "计算约束零空间");
    if (key == QStringLiteral("eigen_solve")) return QCoreApplication::translate("CGCS", "求解特征值");
    if (key == QStringLiteral("modes")) return QCoreApplication::translate("CGCS", "生成模态");
    if (key == QStringLiteral("mass")) return QCoreApplication::translate("CGCS", "质量矩阵");
    if (key == QStringLiteral("finished")) return QStringLiteral("完成");
    if (key == QStringLiteral("eigen")) return QCoreApplication::translate("CGCS", "模态求解");
    return stageKey;
}

gt::analysis::DrivenResponseCurveConfig sanitizeDrivenCurveConfig(int targetElementId) {
    gt::analysis::DrivenResponseCurveConfig config =
        gt::analysis::defaultDrivenResponseCurveConfig();
    config.responseType = QStringLiteral("element_force");
    config.component = QStringLiteral("force");
    config.targetId = std::max(0, targetElementId);
    return config;
}

gt::analysis::AnalysisTask editableDrivenTaskSnapshot(const gt::analysis::AnalysisTask& source) {
    gt::analysis::AnalysisTask editable;
    editable.id = source.id;
    editable.typeKey = QStringLiteral("drivensimulation");
    editable.name = source.name;
    editable.runtimeStatus = source.runtimeStatus;
    editable.runtimeMessage = source.runtimeMessage;
    editable.hasResult = source.hasResult;

    editable.drivenOptions = gt::analysis::defaultDrivenSimulationOptions();
    {
        const QString mode = source.drivenOptions.driverMode.trimmed().toLower();
        editable.drivenOptions.driverMode =
            mode == QStringLiteral("air")
                ? QStringLiteral("air")
                : (mode == QStringLiteral("joint")
                       ? QStringLiteral("joint")
                       : (mode == QStringLiteral("support") ? QStringLiteral("support")
                                                            : QStringLiteral("line")));
    }
    editable.drivenOptions.airDriveMode =
        source.drivenOptions.airDriveMode.trimmed().toLower() == QStringLiteral("pressure")
            ? QStringLiteral("pressure")
            : QStringLiteral("volume_delta");
    editable.drivenOptions.baseTaskSourceKey = source.drivenOptions.baseTaskSourceKey;
    editable.drivenOptions.baseTaskId = source.drivenOptions.baseTaskId;
    editable.drivenOptions.baseTaskName = source.drivenOptions.baseTaskName;
    editable.drivenOptions.targetElementId = source.drivenOptions.targetElementId;
    editable.drivenOptions.targetElementIds = normalizedDrivenTargetElementIds(source.drivenOptions);
    editable.drivenOptions.targetElementId = editable.drivenOptions.targetElementIds.empty()
                                                 ? 0
                                                 : editable.drivenOptions.targetElementIds.front();
    editable.drivenOptions.drivenElementRanges = source.drivenOptions.drivenElementRanges;
    editable.drivenOptions.drivenInflationRanges = source.drivenOptions.drivenInflationRanges;
    editable.drivenOptions.drivenJointRanges = source.drivenOptions.drivenJointRanges;
    editable.drivenOptions.drivenSupportRanges = source.drivenOptions.drivenSupportRanges;
    editable.drivenOptions.returnToStart = source.drivenOptions.returnToStart;
    editable.drivenOptions.contactOptions = source.drivenOptions.contactOptions;
    editable.drivenOptions.dynamicDrive = source.drivenOptions.dynamicDrive;
    editable.drivenOptions.startLength = source.drivenOptions.startLength;
    editable.drivenOptions.endLength = source.drivenOptions.endLength;
    editable.drivenOptions.stepCount = source.drivenOptions.stepCount;
    editable.drivenOptions.solverAlgorithm =
        gt::analysis::normalizedFormFindingAlgorithm(source.drivenOptions.solverAlgorithm);
    editable.drivenOptions.residualTolerance = source.drivenOptions.residualTolerance;
    editable.drivenOptions.stepTolerance = source.drivenOptions.stepTolerance;
    editable.drivenOptions.maxIterations = source.drivenOptions.maxIterations;
    editable.drivenOptions.initialLambda = source.drivenOptions.initialLambda;
    editable.drivenOptions.lambdaFactor = source.drivenOptions.lambdaFactor;
    editable.drivenOptions.maxLambda = source.drivenOptions.maxLambda;
    editable.drivenOptions.minLambda = source.drivenOptions.minLambda;
    editable.drivenOptions.finiteDifferenceStep = source.drivenOptions.finiteDifferenceStep;
    editable.drivenOptions.useCasadi = source.drivenOptions.useCasadi;
    editable.drivenOptions.activeLoadGroupIds = source.drivenOptions.activeLoadGroupIds;
    editable.drivenOptions.considerSelfWeight = source.drivenOptions.considerSelfWeight;
    editable.drivenOptions.considerGroundContact = source.drivenOptions.considerGroundContact;
    editable.drivenOptions.frictionMode =
        gt::analysis::normalizedStaticFrictionMode(source.drivenOptions.frictionMode);
    editable.drivenOptions.globalFrictionMu = source.drivenOptions.globalFrictionMu;
    editable.drivenOptions.statusCallback = {};
    editable.drivenOptions.iterationCallback = {};

    editable.drivenResult = gt::analysis::DrivenSimulationResult();
    editable.drivenResult.responseCurveConfig =
        sanitizeDrivenCurveConfig(editable.drivenOptions.targetElementId);
    return editable;
}

std::vector<DrivenSimulationTaskDialog::LoadGroupOption> drivenLoadGroupOptions(const gt::model::GuiModel& guiModel) {
    std::vector<DrivenSimulationTaskDialog::LoadGroupOption> groups;
    groups.reserve(guiModel.loadGroups().size());
    for (const auto& group : guiModel.loadGroups()) {
        groups.push_back(DrivenSimulationTaskDialog::LoadGroupOption{
            group.id,
            group.name,
            group.autoGenerated
        });
    }
    return groups;
}

gt::math::Vector rebaseFormFindingStateToCurrentSystem(const gt::analysis::FormFindingResult& formResult,
                                                       const gt::analysis::SolverTables& currentTables,
                                                       const gt::analysis::CasadiEquilibriumSystem& system) {
    gt::math::Vector qPart = system.initialGuess.head(system.dofNumber);
    gt::math::Vector lambdaPart = gt::math::Vector::Zero(system.constraintNumber);

    std::unordered_map<int, const gt::analysis::BodyRecord*> oldBodyByNodeId;
    oldBodyByNodeId.reserve(formResult.tables.bodyRecords.size());
    for (const gt::analysis::BodyRecord& oldRecord : formResult.tables.bodyRecords) {
        if (oldRecord.nodeId > 0 && oldRecord.baseIndex >= 0) {
            oldBodyByNodeId.emplace(oldRecord.nodeId, &oldRecord);
        }
    }

    for (const gt::analysis::BodyRecord& currentRecord : currentTables.bodyRecords) {
        if (currentRecord.solverType != 6
            || currentRecord.nodeId <= 0
            || currentRecord.baseIndex < 0
            || currentRecord.baseIndex + 5 >= qPart.size()) {
            continue;
        }
        const auto oldIt = oldBodyByNodeId.find(currentRecord.nodeId);
        if (oldIt == oldBodyByNodeId.end()) {
            continue;
        }
        const gt::analysis::BodyRecord* oldRecord = oldIt->second;
        if (oldRecord == nullptr
            || oldRecord->solverType != 6
            || oldRecord->baseIndex < 0
            || oldRecord->baseIndex + 5 >= formResult.dofNumber
            || formResult.solution.size() <= oldRecord->baseIndex + 5) {
            continue;
        }
        // Single beam nodes store translations in the model, but rotations only in the solver state.
        // Preserve solved beam rotations when rebasing a design result back to the current geometry.
        qPart.segment(currentRecord.baseIndex + 3, 3) =
            formResult.solution.segment(oldRecord->baseIndex + 3, 3);
    }

    if (formResult.dofNumber > 0 && formResult.solution.size() >= formResult.dofNumber) {
        const gt::math::Vector oldLambda = formResult.solution.tail(formResult.solution.size() - formResult.dofNumber);
        const int copyCount = std::min<int>(oldLambda.size(), system.constraintNumber);
        if (copyCount > 0) {
            lambdaPart.head(copyCount) = oldLambda.head(copyCount);
        }
    }

    gt::math::Vector rebased = gt::math::Vector::Zero(system.unknownNumber);
    if (qPart.size() > 0) {
        rebased.head(system.dofNumber) = qPart;
    }
    if (lambdaPart.size() > 0) {
        rebased.tail(system.constraintNumber) = lambdaPart;
    }
    return rebased;
}

gt::math::Vector rebaseFormFindingStateToCurrentTables(const gt::analysis::FormFindingResult& formResult,
                                                       const gt::analysis::SolverTables& currentTables) {
    const gt::analysis::CasadiEquilibriumSystem system =
        gt::analysis::CasadiEquilibriumSystemBuilder::build(currentTables);
    return rebaseFormFindingStateToCurrentSystem(formResult, currentTables, system);
}

// Only a converged predecessor defines the direction of sliding. A single
// equilibrium solve has no velocity or path and uses the normal law alone.
void continueStaticContacts(gt::analysis::FormFindingOptions& step,
                            const gt::analysis::SolverTables& base, int index) {
    if (index<=0 || base.surfaceContacts.isEmpty()) return;
    step.contactOptions={{"surfaceContacts",base.surfaceContacts},{"pulleys",base.pulleys}};
    gt::analysis::setDrivenContactReference(step.contactOptions,base,step.initialGuess);
    step.resolvedContactOptions=true;
}

// Baked coordinates reset the body frame. For a picked working surface that
// would silently change its offset, normal and moment arms. Reuse the full
// converged material state, including the rigid rotations, on the original mesh.
gt::math::Vector dynamicEquilibriumState(const gt::analysis::FormFindingResult& solved,
                                         const gt::analysis::SolverTables& tables,
                                         const gt::analysis::CasadiEquilibriumSystem& system,
                                         bool materialReference) {
    auto state=rebaseFormFindingStateToCurrentSystem(solved,tables,system);
    if (!materialReference) return state;
    if (solved.dofNumber!=system.dofNumber || solved.solution.size()<system.dofNumber)
        throw std::invalid_argument("静力与动力模型的自由度不一致，无法继承随体工作面。请核对刚体子节点及接触设置。");
    state.head(system.dofNumber)=solved.solution.head(system.dofNumber);
    const auto coords=system.coordinateFunction(state.head(system.dofNumber));
    for (int i=0;i<coords.rows();++i) {
        const auto it=solved.solvedSubnodeCoords.find(tables.solverNodeToSubnodeId.at(i));
        if (it!=solved.solvedSubnodeCoords.end() &&
            (coords.row(i).transpose()-it->second).norm()>1.e-7*(1.+it->second.norm()))
            throw std::invalid_argument("静力结果与当前模型的工作面参考构形不一致，请重新求解静力任务。");
    }
    return state;
}

gt::math::Vector rebuildEquilibriumGuessForCurrentModel(const gt::model::GuiModel& workingModel,
                                                        const gt::analysis::FormFindingOptions& options,
                                                        const gt::analysis::FormFindingResult& formResult,
                                                        const gt::analysis::SolverTables& currentTables,
                                                        const gt::analysis::CasadiEquilibriumSystem& system) {
    gt::math::Vector guess = rebaseFormFindingStateToCurrentSystem(formResult, currentTables, system);
    if (guess.size() != system.unknownNumber) {
        guess = system.initialGuess;
    }

    auto residualRms = [&system](const gt::math::Vector& state) {
        if (state.size() != system.unknownNumber || !system.residualFunction) {
            return std::numeric_limits<double>::infinity();
        }
        return gt::analysis::residualRmsNorm(system.residualFunction(state));
    };

    const double currentRms = residualRms(guess);
    const double acceptableRms = std::max(1.0e-8, options.residualTolerance);
    if (currentRms <= acceptableRms || system.constraintNumber <= 0) {
        return guess;
    }

    gt::analysis::InitialLagrangeEstimateOptions estimateOptions;
    estimateOptions.singularTolerance = 1.0e-10;
    const gt::analysis::InitialLagrangeEstimateResult estimate =
        gt::analysis::InitialLagrangeEstimator::estimate(workingModel, options, estimateOptions);
    if (!estimate.success || estimate.initialState.size() != system.unknownNumber) {
        return guess;
    }

    const double estimatedRms = residualRms(estimate.initialState);
    if (estimatedRms < currentRms || estimatedRms <= acceptableRms) {
        return estimate.initialState;
    }
    return guess;
}

void populateFormFindingElementForces(const gt::model::GuiModel& workingModel,
                                      gt::analysis::FormFindingResult* result) {
    if (result == nullptr) {
        return;
    }

    result->elementForces.clear();
    result->elementForces.reserve(workingModel.elements().size());
    for (const auto& element : workingModel.elements()) {
        if (gt::model::isMembraneElement(element)) {
            result->elementForces.push_back(workingModel.membraneStressValue(element));
            continue;
        }
        if (element.analysisType == 0) {
            result->elementForces.push_back(element.forceValue);
            continue;
        }
        const double currentLength = workingModel.lineElementLengthPrecise(element);
        if (gt::model::isAxialSpring(element)) {
            result->elementForces.push_back(gt::model::springForce(gt::model::springSettings(element),currentLength));
            continue;
        }
        if (element.analysisType == 1
            && std::isfinite(currentLength)
            && currentLength > 0.0
            && element.restLength > 0.0
            && element.stiffness > 0.0) {
            result->elementForces.push_back(
                element.stiffness / element.restLength * (currentLength - element.restLength));
        } else {
            result->elementForces.push_back(0.0);
        }
    }
}

// Short task-summary suffix for what is worth saying about how the solve ended: a residual left
// at the precision limit, between-stage membrane remeshing. Empty when there is nothing to say.
QString solveNotesSummaryText(const gt::analysis::FormFindingResult& result) {
    QString text;
    if (result.output.convergedAtPrecisionLimit) {
        text += QStringLiteral(" | 残差已到双精度极限（容差的 %1 倍）")
                    .arg(result.output.precisionLimitResidualRatio, 0, 'g', 3);
    }
    if (result.membraneRemeshingPasses <= 0 && result.membraneRemeshingNotes.isEmpty()) {
        return text;
    }
    text += QStringLiteral(" | 膜网格重划 %1 次").arg(result.membraneRemeshingPasses);
    constexpr int kShownNotes = 3;
    const QStringList shown = result.membraneRemeshingNotes.mid(0, kShownNotes);
    if (!shown.isEmpty()) {
        text += QStringLiteral("：") + shown.join(QStringLiteral("；"));
    }
    if (result.membraneRemeshingNotes.size() > kShownNotes) {
        text += QStringLiteral("（另有 %1 条）").arg(result.membraneRemeshingNotes.size() - kShownNotes);
    }
    return text;
}

QString rebuildFormFindingResultForCurrentModel(gt::model::GuiModel* workingModel,
                                                const gt::analysis::FormFindingOptions& options,
                                                gt::analysis::FormFindingResult* result) {
    if (workingModel == nullptr || result == nullptr) {
        return QStringLiteral("Result rebase skipped after solve: invalid state.");
    }

    if (result->remeshedModel) {
        result->remeshedModel = std::make_shared<const gt::model::GuiModel>(*workingModel);
    }
    try {
        const gt::analysis::SolverTables rebasedTables =
            gt::analysis::FormFindingModelBuilder::build(*workingModel, options);
        const gt::analysis::CasadiEquilibriumSystem rebasedSystem =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(rebasedTables);
        const gt::math::Vector rebasedSolution =
            rebuildEquilibriumGuessForCurrentModel(*workingModel,
                                                   options,
                                                   *result,
                                                   rebasedTables,
                                                   rebasedSystem);

        if (rebasedSolution.size() > 0) {
            std::vector<double> guessValues(static_cast<std::size_t>(rebasedSolution.size()), 0.0);
            for (int idx = 0; idx < rebasedSolution.size(); ++idx) {
                guessValues[static_cast<std::size_t>(idx)] = rebasedSolution(idx);
            }
            workingModel->setSolutionGuess(guessValues,
                                           rebasedSystem.dofNumber,
                                           rebasedSystem.constraintNumber,
                                           rebasedSystem.unknownNumber,
                                           QStringLiteral("formfinding"));
            result->solution = rebasedSolution;
        }

        result->tables = rebasedTables;
        result->dofNumber = rebasedSystem.dofNumber;
        result->constraintNumber = rebasedSystem.constraintNumber;
        result->unknownNumber = rebasedSystem.unknownNumber;
        result->solvedNodeTable = rebasedTables.nodeTable;
        if (rebasedSystem.coordinateFunction && rebasedSolution.size() >= rebasedSystem.dofNumber) {
            const gt::math::Matrix activeCoords =
                rebasedSystem.coordinateFunction(rebasedSolution.head(rebasedSystem.dofNumber));
            if (activeCoords.rows() == result->solvedNodeTable.rows() && activeCoords.cols() == 3) {
                result->solvedNodeTable.block(0, 1, activeCoords.rows(), 3) = activeCoords;
            }
        }

        result->solvedSubnodeCoords.clear();
        for (const auto& node : workingModel->generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                result->solvedSubnodeCoords[subnode.id] = subnode.preciseLocalCoord;
            }
        }
        populateFormFindingElementForces(*workingModel, result);
        return QString();
    } catch (const std::exception& ex) {
        const QString warning =
            QStringLiteral("Result rebase skipped after solve: %1").arg(decodeExceptionText(ex.what()));
        return warning;
    } catch (...) {
        const QString warning = QStringLiteral("Result rebase skipped after solve: unknown exception.");
        return warning;
    }
}

void appendFormFindingMonitorPoint(SolveMonitorDialog* monitor,
                                   const gt::analysis::FormFindingIteration& iteration,
                                   const QString& solverAlgorithm,
                                   double* activeHomotopyValue) {
    if (monitor == nullptr) {
        return;
    }

    const bool membraneLm = isMembraneLmAlgorithm(solverAlgorithm)
                            && std::isfinite(iteration.lmxGradientShift);
    if (membraneLm && activeHomotopyValue != nullptr) {
        const double value = iteration.lmxGradientShift;
        const bool changed =
            !std::isfinite(*activeHomotopyValue)
            || std::abs(*activeHomotopyValue - value)
                   > std::max(1.0, std::abs(value)) * 1.0e-12;
        if (changed) {
            *activeHomotopyValue = value;
            monitor->clearCurrentStepSeries(QStringLiteral("Iteration"),
                                            QStringLiteral("RMS residual"),
                                            true);
            monitor->setStatusText(QCoreApplication::translate("CGCS", "索膜找形 k %1").arg(value, 0, 'e', 3));
        }
    }
    monitor->appendPoint(static_cast<double>(iteration.iteration), iteration.residualNorm);
}

void resetMonitorCurveWhenHomotopyChanges(SolveMonitorDialog* monitor,
                                           const gt::analysis::FormFindingIteration& iteration,
                                           const QString& solverAlgorithm,
                                           double* activeHomotopyValue) {
    if (monitor == nullptr
        || activeHomotopyValue == nullptr
        || !isMembraneLmAlgorithm(solverAlgorithm)
        || !std::isfinite(iteration.lmxGradientShift)) {
        return;
    }

    const double value = iteration.lmxGradientShift;
    const bool changed =
        !std::isfinite(*activeHomotopyValue)
        || std::abs(*activeHomotopyValue - value)
               > std::max(1.0, std::abs(value)) * 1.0e-12;
    if (!changed) {
        return;
    }

    *activeHomotopyValue = value;
    monitor->clearCurrentStepSeries(QStringLiteral("Iteration"),
                                    QStringLiteral("RMS residual"),
                                    true);
    monitor->setStatusText(QCoreApplication::translate("CGCS", "索膜找形 k %1").arg(value, 0, 'e', 3));
}

void resetDrivenMonitorCurveWhenStepChanges(SolveMonitorDialog* monitor,
                                             const gt::analysis::DrivenSimulationStatus& status,
                                             int* activeDrivenStep) {
    if (monitor == nullptr
        || activeDrivenStep == nullptr
        || status.currentStep <= 0) {
        return;
    }
    if (*activeDrivenStep == status.currentStep) {
        return;
    }
    *activeDrivenStep = status.currentStep;
    monitor->clearCurrentStepSeries(QStringLiteral("Iteration"),
                                    QStringLiteral("RMS residual"),
                                    true);
}

class MonitorUpdateThrottle {
public:
    explicit MonitorUpdateThrottle(qint64 intervalMs = 120)
        : intervalMs_(intervalMs) {
        timer_.start();
    }

    bool shouldUpdate(int iteration) {
        if (iteration <= 1 || iteration == lastIteration_) {
            lastIteration_ = iteration;
            return true;
        }
        if (timer_.elapsed() >= intervalMs_) {
            timer_.restart();
            lastIteration_ = iteration;
            return true;
        }
        lastIteration_ = iteration;
        return false;
    }

private:
    QElapsedTimer timer_;
    qint64 intervalMs_ = 120;
    int lastIteration_ = -1;
};

struct BackgroundStaticSolveResult {
    int taskId = 0;
    QString taskName;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::AnalysisTask::StaticResult staticResult;
    gt::analysis::FormFindingResult finalResult;
    gt::model::GuiModel finalModel;
};

struct BackgroundModalSolveResult {
    int taskId = 0;
    QString taskName;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::FormFindingResult equilibriumResult;
    gt::analysis::ModalAnalysisResult modalResult;
    gt::model::GuiModel modalModel;
};

struct BackgroundGlobalStabilitySolveResult {
    int taskId = 0;
    QString taskName;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::GlobalStabilityResult stabilityResult;
    gt::analysis::FormFindingResult referenceResult;
    gt::model::GuiModel resultModel;
};

struct BackgroundStabilitySolveResult {
    int taskId = 0;
    QString taskName;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::StabilityAnalysisResult stabilityResult;
};

struct BackgroundDrivenSolveResult {
    int taskId = 0;
    QString taskName;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::DrivenSimulationResult drivenResult;
};

struct BackgroundDynamicSolveResult {
    int taskId = 0;
    QString taskName;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::DynamicAnalysisResult dynamicResult;
    gt::analysis::AnalysisTask::StaticResult staticResult; // 逐帧载体（动画/曲线/包络）
    gt::analysis::FormFindingResult finalResult;
    gt::model::GuiModel finalModel;
};

struct BackgroundDesignFormFindingResult {
    int taskId = 0;
    QString taskName;
    QString workflowKey;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::FormFindingResult formFindingResult;
    gt::model::GuiModel designedModel;
    gt::model::DesignBaselineSummary baselineSummary;
    QString rebaseWarning;
    double residualNorm = std::numeric_limits<double>::quiet_NaN();
};

std::mutex& backgroundStaticSolveMutex() {
    static std::mutex mutex;
    return mutex;
}

using BackgroundProgressCallback = std::function<bool(const QString& statusText,
                                                      const QString& summaryText,
                                                      int stepIndex,
                                                      int totalSteps,
                                                      double xValue,
                                                      double yValue,
                                                      bool hasPoint,
                                                      bool resetCurveBeforePoint)>;

class BackgroundHomotopyCurveTracker {
public:
    int curveIndexFor(int parentStepIndex,
                      const QString& solverAlgorithm,
                      const gt::analysis::FormFindingIteration& iteration,
                      bool* isHomotopyPoint) {
        const bool membraneLm = isMembraneLmAlgorithm(solverAlgorithm)
                                && std::isfinite(iteration.lmxGradientShift);
        if (isHomotopyPoint != nullptr) {
            *isHomotopyPoint = membraneLm;
        }
        if (!membraneLm) {
            return parentStepIndex;
        }

        const int parentKey = parentStepIndex > 0 ? parentStepIndex : 1;
        CurveState& state = states_[parentKey];
        const double value = iteration.lmxGradientShift;
        const bool changed =
            state.curveIndex <= 0
            || !std::isfinite(state.homotopyValue)
            || std::abs(state.homotopyValue - value)
                   > std::max(1.0, std::abs(value)) * 1.0e-12;
        if (changed) {
            state.homotopyValue = value;
            state.curveIndex = ++curveCount_;
        }
        return state.curveIndex;
    }

    int curveCount() const noexcept {
        return curveCount_;
    }

private:
    struct CurveState {
        double homotopyValue = std::numeric_limits<double>::quiet_NaN();
        int curveIndex = 0;
    };

    std::map<int, CurveState> states_;
    int curveCount_ = 0;
};

int backgroundCurveIndexForIteration(int parentStepIndex,
                                     int parentTotalSteps,
                                     const QString& solverAlgorithm,
                                     const gt::analysis::FormFindingIteration& iteration,
                                     BackgroundHomotopyCurveTracker& tracker,
                                     int* curveTotalSteps) {
    bool isHomotopyPoint = false;
    const int curveIndex =
        tracker.curveIndexFor(parentStepIndex, solverAlgorithm, iteration, &isHomotopyPoint);
    if (curveTotalSteps != nullptr) {
        *curveTotalSteps = isHomotopyPoint
                               ? std::max(1, tracker.curveCount())
                               : parentTotalSteps;
    }
    return curveIndex;
}

QString staticStageLabel(const QString& stage) {
    if (stage == QStringLiteral("build_friction_options")) {
        return QCoreApplication::translate("CGCS", "构造摩擦接触状态");
    }
    return QCoreApplication::translate("CGCS", "求解迭代");
}

BackgroundStaticSolveResult runBackgroundStaticSolve(
    const gt::analysis::AnalysisTask& taskSnapshot,
    const gt::analysis::FormFindingResult& baseResult,
    const gt::model::GuiModel& baselineModel,
    gt::analysis::FormFindingOptions options,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundStaticSolveResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;

    const bool requestedLoadStepping = taskSnapshot.staticResult.loadSteppingEnabled;
    const int requestedStepCount = taskSnapshot.staticResult.stepCount;
    const int requestedSteppedLoadGroupId = taskSnapshot.staticResult.steppedLoadGroupId;
    std::vector<int> requestedSteppedLoadGroupIds = taskSnapshot.staticResult.steppedLoadGroupIds;
    if (requestedSteppedLoadGroupIds.empty() && requestedSteppedLoadGroupId > 0) {
        requestedSteppedLoadGroupIds.push_back(requestedSteppedLoadGroupId);
    }
    const QString requestedFrictionMode =
        gt::analysis::normalizedStaticFrictionMode(taskSnapshot.staticResult.frictionMode);
    const double requestedGlobalFrictionMu = std::max(0.0, taskSnapshot.staticResult.globalFrictionMu);
    const bool requestedAutoFrictionSubstepping =
        taskSnapshot.staticResult.autoFrictionSubsteppingEnabled;
    const bool requestedInheritFrictionState =
        taskSnapshot.staticResult.inheritFrictionStateAcrossLoadSteps;
    const gt::analysis::DrivenResponseCurveConfig preservedCurveConfig =
        isStaticResponseCurveConfigValid(taskSnapshot.staticResult.responseCurveConfig)
            ? taskSnapshot.staticResult.responseCurveConfig
            : defaultStaticResponseCurveConfig();

    options.considerLoads = taskSnapshot.options.considerLoads
                            && !taskSnapshot.options.activeLoadGroupIds.empty();
    options.considerGroundContact =
        taskSnapshot.options.considerGroundContact && baselineModel.groundContactOptions().enabled;
    options.iterationCallback = {};

    gt::analysis::AnalysisTask::StaticResult staticResult;
    staticResult.loadSteppingEnabled = requestedLoadStepping || requestedStepCount > 1;
    staticResult.stepCount =
        staticResult.loadSteppingEnabled ? std::max(2, requestedStepCount) : 1;
    staticResult.steppedLoadGroupIds = requestedSteppedLoadGroupIds;
    staticResult.steppedLoadGroupId =
        !staticResult.steppedLoadGroupIds.empty() ? staticResult.steppedLoadGroupIds.front() : 0;
    QStringList steppedGroupNames;
    for (int groupId : staticResult.steppedLoadGroupIds) {
        const gt::model::LoadGroup* steppedGroup = baselineModel.findLoadGroup(groupId);
        if (steppedGroup != nullptr) {
            steppedGroupNames.push_back(steppedGroup->name);
        }
    }
    staticResult.responseXAxisLabel = steppedGroupNames.empty()
                                 ? QStringLiteral("The selected base form-finding task is unavailable. Please reselect it.")
                                 : QStringLiteral("Load factor of %1")
                                       .arg(steppedGroupNames.join(QStringLiteral(", ")));
    staticResult.responseCurveConfig = preservedCurveConfig;
    staticResult.referenceModel = baselineModel;
    staticResult.frictionMode = requestedFrictionMode;
    staticResult.globalFrictionMu = requestedGlobalFrictionMu;
    staticResult.autoFrictionSubsteppingEnabled =
        requestedFrictionMode == QStringLiteral("enabled") && requestedAutoFrictionSubstepping;
    staticResult.inheritFrictionStateAcrossLoadSteps =
        requestedFrictionMode == QStringLiteral("enabled") && requestedInheritFrictionState;

    if (staticResult.loadSteppingEnabled) {
        std::vector<int> activeSteppedGroups;
        for (int groupId : staticResult.steppedLoadGroupIds) {
            if (std::find(taskSnapshot.options.activeLoadGroupIds.begin(),
                          taskSnapshot.options.activeLoadGroupIds.end(),
                          groupId) != taskSnapshot.options.activeLoadGroupIds.end()) {
                activeSteppedGroups.push_back(groupId);
            }
        }
        staticResult.steppedLoadGroupIds = std::move(activeSteppedGroups);
        staticResult.steppedLoadGroupId =
            !staticResult.steppedLoadGroupIds.empty() ? staticResult.steppedLoadGroupIds.front() : 0;
        QStringList activeSteppedGroupNames;
        for (int groupId : staticResult.steppedLoadGroupIds) {
            const gt::model::LoadGroup* steppedGroup = baselineModel.findLoadGroup(groupId);
            if (steppedGroup != nullptr) {
                activeSteppedGroupNames.push_back(steppedGroup->name);
            }
        }
        staticResult.responseXAxisLabel = activeSteppedGroupNames.empty()
                                 ? QStringLiteral("The selected base form-finding task is unavailable. Please reselect it.")
                                 : QStringLiteral("Load factor of %1")
                                       .arg(activeSteppedGroupNames.join(QStringLiteral(", ")));
        if (staticResult.steppedLoadGroupIds.empty()) {
            staticResult.loadSteppingEnabled = false;
            staticResult.stepCount = 1;
            staticResult.steppedLoadGroupId = 0;
            staticResult.steppedLoadGroupIds.clear();
            staticResult.responseXAxisLabel = QStringLiteral("Load factor");
        }
    }

    gt::analysis::FormFindingResult finalResult;
    gt::model::GuiModel finalModel;
    QString solverError;
    bool solveOk = true;
    BackgroundHomotopyCurveTracker homotopyCurveTracker;
    auto makeStageCallback =
        [&progressCallback](const QString& prefix = QString()) {
            return [&progressCallback, prefix](const QString& stage, double elapsedMs) {
                const QString prefixText = prefix.trimmed().isEmpty()
                                               ? QString()
                                               : prefix.trimmed() + QStringLiteral(" | ");
                return progressCallback(prefixText + staticStageLabel(stage),
                                        QStringLiteral("Stage %1 | elapsed %2 ms")
                                            .arg(stage)
                                            .arg(elapsedMs, 0, 'f', 1),
                                        0,
                                        0,
                                        0.0,
                                        0.0,
                                        false,
                                        false);
            };
        };

    try {
        if (requestedFrictionMode == QStringLiteral("enabled")) {
            gt::analysis::StaticFrictionAnalysisService::Options frictionOptions;
            frictionOptions.formFindingOptions = options;
            frictionOptions.baseResult = baseResult;
            frictionOptions.baselineModel = baselineModel;
            frictionOptions.loadSteppingEnabled = staticResult.loadSteppingEnabled;
            frictionOptions.stepCount = staticResult.stepCount;
            frictionOptions.steppedLoadGroupId = staticResult.steppedLoadGroupId;
            frictionOptions.steppedLoadGroupIds = staticResult.steppedLoadGroupIds;
            frictionOptions.globalFrictionMu = requestedGlobalFrictionMu;
            frictionOptions.autoSubsteppingEnabled = staticResult.autoFrictionSubsteppingEnabled;
            frictionOptions.inheritStateAcrossLoadSteps =
                staticResult.inheritFrictionStateAcrossLoadSteps;
            frictionOptions.responseCurveConfig = staticResult.responseCurveConfig;
            frictionOptions.stepStageCallback =
                [&makeStageCallback](int parentStepIndex,
                                     int totalStepCount,
                                     double loadFactor,
                                     const QString& stage,
                                     double elapsedMs) {
                    const QString prefix =
                        QStringLiteral("Friction step %1/%2 | factor %3")
                            .arg(parentStepIndex)
                            .arg(totalStepCount)
                            .arg(loadFactor, 0, 'g', 6);
                    return makeStageCallback(prefix)(stage, elapsedMs);
                };
            const QString frictionSolverAlgorithm = frictionOptions.formFindingOptions.solverAlgorithm;
            frictionOptions.stepIterationCallback =
                [&progressCallback,
                 frictionSolverAlgorithm,
                 &homotopyCurveTracker](int parentStepIndex,
                                         int totalStepCount,
                                         double loadFactor,
                                         const gt::analysis::FormFindingIteration& iteration) {
                    int curveTotalSteps = totalStepCount;
                    const int curveIndex =
                        backgroundCurveIndexForIteration(parentStepIndex,
                                                         totalStepCount,
                                                         frictionSolverAlgorithm,
                                                         iteration,
                                                         homotopyCurveTracker,
                                                         &curveTotalSteps);
                    return progressCallback(QStringLiteral("Friction step %1/%2 | factor %3 | iter %4")
                                                .arg(parentStepIndex)
                                                .arg(totalStepCount)
                                                .arg(loadFactor, 0, 'g', 6)
                                                .arg(iteration.iteration),
                                            formFindingIterationSummaryText(iteration, frictionSolverAlgorithm),
                                            curveIndex,
                                            curveTotalSteps,
                                            static_cast<double>(iteration.iteration),
                                            iteration.residualNorm,
                                            true,
                                            false);
                };
            gt::analysis::StaticFrictionAnalysisService::Result frictionResult =
                gt::analysis::StaticFrictionAnalysisService::run(taskSnapshot, frictionOptions);
            staticResult = std::move(frictionResult.staticResult);
            finalResult = frictionResult.finalResult;
            finalModel = std::move(frictionResult.finalModel);
            if (!frictionResult.ok && frictionResult.stoppedByUser) {
                finalResult.exitFlag = -2;
            } else if (!frictionResult.ok && finalResult.exitFlag == 0) {
                finalResult.exitFlag = -1;
            }
            if (!frictionResult.errorMessage.isEmpty()) {
                throw std::runtime_error(frictionResult.errorMessage.toLocal8Bit().constData());
            }
        } else if (!staticResult.loadSteppingEnabled) {
            gt::model::GuiModel workingModel = baselineModel;
            const gt::analysis::SolverTables baseTables =
                gt::analysis::FormFindingModelBuilder::build(workingModel, options);
            const gt::math::Vector rebasedInitialState =
                rebaseFormFindingStateToCurrentTables(baseResult, baseTables);
            if (rebasedInitialState.size() > 0) {
                options.initialGuess = rebasedInitialState;
            }
            const QString monitorSolverAlgorithm = options.solverAlgorithm;
            options.iterationCallback =
                [&progressCallback,
                 monitorSolverAlgorithm,
                 &homotopyCurveTracker](const gt::analysis::FormFindingIteration& iteration) {
                    int curveTotalSteps = 1;
                    const int curveIndex =
                        backgroundCurveIndexForIteration(1,
                                                         1,
                                                         monitorSolverAlgorithm,
                                                         iteration,
                                                         homotopyCurveTracker,
                                                         &curveTotalSteps);
                    return progressCallback(QStringLiteral("Iteration %1").arg(iteration.iteration),
                                            formFindingIterationSummaryText(iteration, monitorSolverAlgorithm),
                                            curveIndex,
                                            curveTotalSteps,
                                            static_cast<double>(iteration.iteration),
                                            iteration.residualNorm,
                                            true,
                                            false);
                };
            options.stageCallback = makeStageCallback();

            finalResult = gt::analysis::FormFindingService::run(workingModel, options);
            QString previewError;
            if (!applyFormFindingResultForPreview(workingModel, finalResult, &previewError)
                && finalResult.exitFlag > 0) {
                throw std::runtime_error(previewError.toLocal8Bit().constData());
            }

            gt::analysis::AnalysisTask::StaticStepResult step;
            step.index = 1;
            step.loadFactor = 1.0;
            step.success = finalResult.exitFlag > 0;
            step.message = QStringLiteral("Static step 1/1");
            step.residualNorm = residualNormOf(finalResult);
            step.exitFlag = finalResult.exitFlag;
            step.formFindingResult = gt::analysis::makeRuntimeResultFrame(finalResult);
            staticResult.completedStepCount = finalResult.exitFlag > 0 ? 1 : 0;
            staticResult.loadFactors.push_back(1.0);
            staticResult.responseXAxisValues.push_back(1.0);
            staticResult.steps.push_back(std::move(step));
            staticResult.baseResult = baseResult;
            staticResult.finalStep.index = staticResult.steps.back().index;
            finalModel = std::move(workingModel);
        } else {
            gt::analysis::SolverTables baseTables =
                gt::analysis::FormFindingModelBuilder::build(baselineModel, options);
            gt::math::Vector previousSolution =
                rebaseFormFindingStateToCurrentTables(baseResult, baseTables);
            for (int stepIndex = 0; stepIndex < staticResult.stepCount; ++stepIndex) {
                const double loadFactor =
                    static_cast<double>(stepIndex + 1) / static_cast<double>(staticResult.stepCount);
                gt::model::GuiModel stepModel = baselineModel;
                if (!applyStaticLoadStepping(stepModel,
                                             loadFactor,
                                             taskSnapshot.options.activeLoadGroupIds,
                                             staticResult.steppedLoadGroupIds)) {
                    throw std::runtime_error("Failed to apply static load stepping.");
                }

                gt::analysis::FormFindingOptions stepOptions = options;
                stepOptions.initialGuess = previousSolution;
                continueStaticContacts(stepOptions,baseTables,stepIndex);
                const QString stepSolverAlgorithm = stepOptions.solverAlgorithm;
                stepOptions.iterationCallback =
                    [&progressCallback,
                     stepIndex,
                     &staticResult,
                     loadFactor,
                     stepSolverAlgorithm,
                     &homotopyCurveTracker](const gt::analysis::FormFindingIteration& iteration) {
                        int curveTotalSteps = staticResult.stepCount;
                        const int curveIndex =
                            backgroundCurveIndexForIteration(stepIndex + 1,
                                                             staticResult.stepCount,
                                                             stepSolverAlgorithm,
                                                             iteration,
                                                             homotopyCurveTracker,
                                                             &curveTotalSteps);
                        return progressCallback(QStringLiteral("Load stepping %1/%2 | factor %3 | iter %4")
                                                    .arg(stepIndex + 1)
                                                    .arg(staticResult.stepCount)
                                                    .arg(loadFactor, 0, 'g', 6)
                                                    .arg(iteration.iteration),
                                                formFindingIterationSummaryText(iteration, stepSolverAlgorithm),
                                                curveIndex,
                                                curveTotalSteps,
                                                static_cast<double>(iteration.iteration),
                                                iteration.residualNorm,
                                                true,
                                                false);
                    };
                stepOptions.stageCallback =
                    makeStageCallback(QStringLiteral("Load stepping %1/%2")
                                          .arg(stepIndex + 1)
                                          .arg(staticResult.stepCount));

                gt::analysis::FormFindingResult stepResult =
                    gt::analysis::FormFindingService::run(stepModel, stepOptions);

                gt::analysis::AnalysisTask::StaticStepResult step;
                step.index = stepIndex + 1;
                step.loadFactor = loadFactor;
                step.success = stepResult.exitFlag > 0;
                step.message = QStringLiteral("Static step %1/%2").arg(step.index).arg(staticResult.stepCount);
                step.residualNorm = residualNormOf(stepResult);
                step.exitFlag = stepResult.exitFlag;
                step.formFindingResult = gt::analysis::makeRuntimeResultFrame(stepResult);

                QString previewError;
                const bool previewApplied =
                    applyFormFindingResultForPreview(stepModel, stepResult, &previewError);
                if (!previewApplied && stepResult.exitFlag > 0) {
                    throw std::runtime_error(previewError.toLocal8Bit().constData());
                }

                if (stepResult.exitFlag > 0) {
                    previousSolution = stepResult.solution;
                    staticResult.completedStepCount = step.index;
                    finalResult = stepResult;
                    finalModel = std::move(stepModel);
                }

                staticResult.loadFactors.push_back(loadFactor);
                staticResult.responseXAxisValues.push_back(loadFactor);
                if (step.index == 1) {
                    staticResult.baseResult = baseResult;
                }
                staticResult.steps.push_back(std::move(step));
                staticResult.finalStep.index = staticResult.steps.back().index;
                progressCallback(QStringLiteral("Load stepping %1/%2 completed")
                                     .arg(stepIndex + 1)
                                     .arg(staticResult.stepCount),
                                 QStringLiteral("RMS residual %1").arg(residualNormOf(stepResult), 0, 'e', 3),
                                 stepIndex + 1,
                                 staticResult.stepCount,
                                 static_cast<double>(stepResult.output.iterations),
                                 residualNormOf(stepResult),
                                 true,
                                 false);

                if (stepResult.exitFlag <= 0) {
                    break;
                }
            }
        }
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown solver failure.");
        solveOk = false;
    }

    output.solveOk = solveOk;
    output.errorMessage = solverError;
    output.staticResult = std::move(staticResult);
    output.finalResult = std::move(finalResult);
    output.finalModel = std::move(finalModel);
    output.stoppedByUser = output.finalResult.exitFlag == -2;
    return output;
}

QString localizedModalAnalysisError(QString error) {
    if (error == QStringLiteral("Modal base equilibrium solve did not converge.")) {
        return QStringLiteral("模态分析基准平衡求解未收敛。");
    }
    if (error == QStringLiteral("Modal analysis stopped by user.")) {
        return QStringLiteral("模态分析已由用户停止。");
    }
    if (error == QStringLiteral("Modal analysis state vector is smaller than the DOF count.")) {
        return QStringLiteral("模态分析状态向量小于自由度数量。");
    }
    if (error == QStringLiteral("Modal analysis has no unconstrained DOF after projection.")) {
        return QStringLiteral("模态分析投影后没有可用的非约束自由度。");
    }
    if (error == QStringLiteral("Modal mass system is incompatible with the equilibrium DOF layout.")) {
        return QStringLiteral("模态质量系统与平衡自由度布置不匹配。");
    }
    if (error == QStringLiteral("Modal projected mass matrix is not positive definite.")
        || error == QStringLiteral("Modal generalized eigenvalue solve failed. Check mass density and constraints.")) {
        return QStringLiteral("模态广义特征值求解失败，请检查质量密度和约束设置。");
    }
    const QString sparseFailurePrefix = QStringLiteral("Modal sparse eigenvalue solve failed: ");
    if (error.startsWith(sparseFailurePrefix)) {
        return QStringLiteral("稀疏模态特征值求解失败（%1），请检查质量密度和约束设置，或改用稠密求解器。")
            .arg(error.mid(sparseFailurePrefix.size()));
    }
    return error;
}

BackgroundModalSolveResult runBackgroundModalSolve(
    const gt::analysis::AnalysisTask& taskSnapshot,
    const gt::analysis::FormFindingResult& baseResult,
    const gt::model::GuiModel& baselineModel,
    gt::analysis::FormFindingOptions equilibriumOptions,
    gt::analysis::ModalAnalysisOptions modalOptions,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundModalSolveResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;
    output.equilibriumResult = baseResult;
    output.modalModel = baselineModel;
    BackgroundHomotopyCurveTracker homotopyCurveTracker;

    equilibriumOptions.considerLoads = !equilibriumOptions.activeLoadGroupIds.empty();
    equilibriumOptions.considerSelfWeight = taskSnapshot.options.considerSelfWeight;
    equilibriumOptions.initialGuess = baseResult.solution;
    equilibriumOptions.iterationCallback =
        [&progressCallback,
         &homotopyCurveTracker,
         solverAlgorithm = equilibriumOptions.solverAlgorithm](
            const gt::analysis::FormFindingIteration& iteration) {
            int curveTotalSteps = 1;
            const int curveIndex =
                backgroundCurveIndexForIteration(1,
                                                 1,
                                                 solverAlgorithm,
                                                 iteration,
                                                 homotopyCurveTracker,
                                                 &curveTotalSteps);
            return progressCallback(QStringLiteral("正在求解模态分析基准平衡态 | iter %1")
                                        .arg(iteration.iteration),
                                    formFindingIterationSummaryText(iteration, solverAlgorithm),
                                    curveIndex,
                                    curveTotalSteps,
                                    static_cast<double>(iteration.iteration),
                                    iteration.residualNorm,
                                    true,
                                    false);
        };
    modalOptions.progressCallback =
        [&progressCallback](const gt::analysis::ModalAnalysisProgress& snapshot) {
            return progressCallback(QStringLiteral("%1 | 阶段: %2")
                                        .arg(snapshot.message,
                                             stabilityProgressStageLabel(snapshot.stageKey)),
                                    QStringLiteral("进度: %1 / %2")
                                        .arg(snapshot.step)
                                        .arg(snapshot.totalSteps),
                                    snapshot.step,
                                    snapshot.totalSteps,
                                    static_cast<double>(snapshot.step),
                                    snapshot.progress,
                                    false,
                                    false);
        };

    try {
        output.equilibriumResult =
            gt::analysis::FormFindingService::run(baselineModel, equilibriumOptions);
        if (output.equilibriumResult.exitFlag == -2) {
            output.stoppedByUser = true;
            return output;
        }
        if (output.equilibriumResult.exitFlag <= 0) {
            throw std::runtime_error("Modal base equilibrium solve did not converge.");
        }
        QString previewError;
        if (!applyFormFindingResultForPreview(output.modalModel,
                                              output.equilibriumResult,
                                              &previewError)) {
            throw std::runtime_error(
                (previewError.isEmpty()
                     ? QStringLiteral("Failed to apply modal base equilibrium result.")
                     : previewError)
                    .toLocal8Bit()
                    .constData());
        }
        const gt::analysis::SolverTables modalTables =
            gt::analysis::FormFindingModelBuilder::build(output.modalModel,
                                                         gt::analysis::FormFindingOptions());
        const gt::math::Vector rebasedState =
            rebaseFormFindingStateToCurrentTables(output.equilibriumResult, modalTables);
        output.modalResult = gt::analysis::ModalAnalysisService::analyze(modalTables,
                                                                         rebasedState,
                                                                         modalOptions);
    } catch (const std::exception& ex) {
        output.errorMessage = localizedModalAnalysisError(decodeExceptionText(ex.what()));
        output.solveOk = false;
    } catch (...) {
        output.errorMessage = QStringLiteral("未知的模态分析错误。");
        output.solveOk = false;
    }
    output.stoppedByUser = output.stoppedByUser
                           || output.errorMessage == QStringLiteral("模态分析已由用户停止。");
    return output;
}

QString localizedGlobalStabilityError(QString error) {
    if (error == QStringLiteral("Global stability analysis stopped by user.")) {
        return QStringLiteral("整体稳定系数分析已由用户停止。");
    }
    if (error == QStringLiteral("Global stability reference equilibrium did not converge.")) {
        return QStringLiteral("无外荷载（预应力）平衡态求解未收敛，请先确认模型在无荷载状态下可以平衡。");
    }
    if (error == QStringLiteral("Global stability analysis requires at least one design load group.")) {
        return QStringLiteral("请至少选择一个设计荷载组。");
    }
    if (error == QStringLiteral("Global stability analysis has no unconstrained DOF after projection.")) {
        return QStringLiteral("约束投影后没有可用的自由度。");
    }
    if (error == QStringLiteral("Failed to apply the initial geometric imperfection.")) {
        return QStringLiteral("施加初始几何缺陷失败。");
    }
    if (error.startsWith(QStringLiteral("Global stability: "))) {
        return QStringLiteral("整体稳定系数分析内部错误：%1").arg(error.mid(QStringLiteral("Global stability: ").size()));
    }
    return error;
}

BackgroundGlobalStabilitySolveResult runBackgroundGlobalStabilitySolve(
    const gt::analysis::AnalysisTask& taskSnapshot,
    const gt::analysis::FormFindingResult& baseResult,
    const gt::model::GuiModel& baselineModel,
    gt::analysis::FormFindingOptions designOptions,
    gt::analysis::GlobalStabilityOptions stabilityOptions,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundGlobalStabilitySolveResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;
    output.resultModel = baselineModel;

    designOptions.considerLoads = !designOptions.activeLoadGroupIds.empty();
    designOptions.considerGroundContact = false;
    designOptions.iterationCallback = {};
    designOptions.stageCallback = {};

    const QString solverAlgorithm = designOptions.solverAlgorithm;
    stabilityOptions.iterationCallback =
        [&progressCallback, solverAlgorithm](const gt::analysis::FormFindingIteration& iteration) {
            // stepIndex 0 是残差样本，不进入荷载–位移曲线。iteration 0 重开一条收敛曲线。
            return progressCallback(QString(),
                                    formFindingIterationSummaryText(iteration, solverAlgorithm),
                                    0,
                                    0,
                                    static_cast<double>(iteration.iteration),
                                    iteration.residualNorm,
                                    true,
                                    iteration.iteration <= 0);
        };
    stabilityOptions.progressCallback =
        [&progressCallback](const gt::analysis::GlobalStabilityProgress& snapshot) {
            if (snapshot.hasPathPoint) {
                // 监控曲线：横轴最大位移、纵轴荷载系数，每个缺陷方向一条曲线。
                return progressCallback(snapshot.message,
                                        QStringLiteral("λ = %1 | 最大位移 %2 m")
                                            .arg(snapshot.loadFactor, 0, 'g', 5)
                                            .arg(snapshot.maxDisplacement, 0, 'g', 4),
                                        snapshot.runIndex,
                                        snapshot.runCount,
                                        snapshot.maxDisplacement,
                                        snapshot.loadFactor,
                                        true,
                                        false);
            }
            return progressCallback(snapshot.message,
                                    snapshot.totalSteps > 0
                                        ? QStringLiteral("进度: %1 / %2").arg(snapshot.step).arg(snapshot.totalSteps)
                                        : QString(),
                                    0,
                                    0,
                                    0.0,
                                    0.0,
                                    false,
                                    false);
        };
    stabilityOptions.geometryUpdater = [](const gt::model::GuiModel& source,
                                          const gt::math::Matrix& nodeTable,
                                          gt::model::GuiModel* out) {
        return gt::mainwindow_post::buildStabilityPreviewModel(source, nodeTable, out);
    };

    try {
        // 设计流程的找形结果作为无荷载平衡态初值（对齐到当前模型的求解布置）。
        gt::math::Vector referenceGuess;
        if (baseResult.solution.size() > 0 && baseResult.dofNumber > 0) {
            gt::analysis::FormFindingOptions referenceOptions = designOptions;
            referenceOptions.considerLoads = false;
            referenceOptions.considerSelfWeight = false;
            referenceOptions.activeLoadGroupIds.clear();
            referenceOptions.loadGroupFactors.clear();
            const gt::analysis::SolverTables referenceTables =
                gt::analysis::FormFindingModelBuilder::build(baselineModel, referenceOptions);
            referenceGuess = rebaseFormFindingStateToCurrentTables(baseResult, referenceTables);
        }
        gt::analysis::FormFindingResult reference;
        output.stabilityResult =
            gt::analysis::GlobalStabilityAnalysisService::analyze(baselineModel,
                                                                  designOptions,
                                                                  referenceGuess,
                                                                  stabilityOptions,
                                                                  &reference);
        output.referenceResult = reference;
        QString previewError;
        gt::model::GuiModel referenceModel = baselineModel;
        if (applyFormFindingResultForPreview(referenceModel, reference, &previewError)) {
            output.resultModel = std::move(referenceModel);
        }
    } catch (const std::exception& ex) {
        output.errorMessage = localizedGlobalStabilityError(decodeExceptionText(ex.what()));
        output.solveOk = false;
    } catch (...) {
        output.errorMessage = QStringLiteral("未知的整体稳定系数分析错误。");
        output.solveOk = false;
    }
    output.stoppedByUser = output.errorMessage == QStringLiteral("整体稳定系数分析已由用户停止。");
    return output;
}

BackgroundDynamicSolveResult runBackgroundDynamicSolve(
    const gt::analysis::AnalysisTask& taskSnapshot,
    const gt::analysis::FormFindingResult& referencedEquilibrium,
    const gt::model::GuiModel& baselineModel,
    gt::analysis::FormFindingOptions equilibriumOptions,
    gt::analysis::DynamicAnalysisOptions dynOptions,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundDynamicSolveResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;
    output.finalModel = baselineModel;

    if (dynOptions.startFromCurrentState) {
        equilibriumOptions.considerLoads = !equilibriumOptions.activeLoadGroupIds.empty();
    }
    equilibriumOptions.considerSelfWeight = taskSnapshot.options.considerSelfWeight;
    // 地面接触：动力建表同开（结构若初始悬空则接触在平衡态不激活，无副作用）。
    equilibriumOptions.considerGroundContact = dynOptions.considerGroundContact;

    try {
        gt::model::GuiModel dynModel = baselineModel;
        const bool materialReference=!dynOptions.startFromCurrentState && !dynOptions.considerCableFriction
            && !gt::model::modelContactOptions(dynModel).value("surfaceContacts").toArray().isEmpty();
        gt::analysis::FormFindingResult equilibriumResult;
        if (dynOptions.startFromCurrentState) {
            // 以当前状态直接起步：跳过基准平衡求解，存储几何即初始状态。初始不平衡力
            // （自重/荷载 − 内力）由动力服务解成初始加速度 a₀=M⁻¹(F−r)，成为动力激励
            // ——适合自由下落/释放类工况（此类构型往往不存在静力平衡，解平衡必发散）。
        } else {
            // 静力平衡起步：直接使用所引用静力任务的收敛解作为初始状态（2026-07 起
            // 不再在动力内部重解基准平衡——内部求解配置不可见、不可调试；平衡不收敛
            // 请在所选静力任务中调试）。荷载工况已由上游从所选任务继承。
            equilibriumResult = referencedEquilibrium;
            if (equilibriumResult.exitFlag <= 0 || equilibriumResult.solution.size() == 0) {
                throw std::runtime_error(
                    "所选初始静力工况没有可用的收敛结果，请先求解该静力任务。");
            }
            // 连续索摩擦模型已在上游完成“应用平衡态 -> 拆段 -> 烘焙”。再次应用坐标会
            // 触发分段模型自重荷载重算，破坏所引用静力工况的初始平衡。
            if (!materialReference && dynOptions.frictionalCables.empty()) {
                QString previewError;
                if (!applyFormFindingResultForPreview(dynModel, equilibriumResult, &previewError)) {
                    throw std::runtime_error(
                        (previewError.isEmpty()
                             ? QCoreApplication::translate("CGCS", "无法应用所选静力工况的平衡结果（结果可能与当前模型"
                                              "不匹配，请重新求解该静力任务）。")
                             : previewError)
                            .toLocal8Bit()
                            .constData());
                }
            }
        }
        // 动力残差保留静力荷载，使结构在带载平衡态附近振动（当前状态起步时则作为不平衡激励）。
        gt::analysis::FormFindingOptions dynTableOptions = equilibriumOptions;
        dynTableOptions.includeJointMotors = dynOptions.useJointMotors && dynOptions.analysisType == "driven";
        dynTableOptions.initialGuess = gt::math::Vector();
        dynTableOptions.iterationCallback = {};
        const gt::analysis::SolverTables tables =
            gt::analysis::buildDynamicTables(dynModel, dynTableOptions, dynOptions);
        const auto ensureVelocitySubnodeMapped = [&](int subnodeId) {
            const bool mapped = std::any_of(
                tables.bodyRecords.begin(),
                tables.bodyRecords.end(),
                [subnodeId](const gt::analysis::BodyRecord& record) {
                    return record.baseIndex >= 0
                           && std::find(record.ownedSubnodeIds.begin(),
                                        record.ownedSubnodeIds.end(),
                                        subnodeId)
                                  != record.ownedSubnodeIds.end();
                });
            if (!mapped) {
                throw std::runtime_error(
                    QCoreApplication::translate("CGCS", "速度冲击目标子节点 %1 未进入动力求解自由度；"
                                   "请检查目标是否有效并参与当前分析模型。")
                        .arg(subnodeId)
                        .toLocal8Bit()
                        .constData());
            }
        };
        for (const auto& velocity : dynOptions.initialCondition.nodalVelocities) {
            ensureVelocitySubnodeMapped(static_cast<int>(std::llround(velocity[0])));
        }
        for (const gt::analysis::DynamicNodalVelocityImpulse& impulse :
             dynOptions.resolvedVelocityImpulses) {
            ensureVelocitySubnodeMapped(impulse.subnodeId);
        }
        // 当前状态起步：传空状态，动力服务回退到 system.initialGuess（存储几何）。
        const gt::analysis::CasadiEquilibriumSystem system =
            gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
        const gt::math::Vector rebasedState =
            dynOptions.startFromCurrentState
                ? gt::math::Vector()
                : dynamicEquilibriumState(equilibriumResult,tables,system,materialReference);

        dynOptions.considerStaticLoads = true;
        dynOptions.storeDeformedNodeTables = false;
        dynOptions.progressCallback =
            [&progressCallback](const gt::analysis::DynamicAnalysisProgress& snapshot) {
                // 注意约定相反：emitProgress 返回 true=请求停止；动力服务里
                // progressCallback 返回 false=中止。需取反，否则每步都被当成“停止”而在
                // 第 1 步后立即中止（后台动力一跑就失败的根因）。
                const bool stopRequested = progressCallback(
                    QStringLiteral("时间步 %1 / %2 | t = %3 s")
                        .arg(snapshot.step).arg(snapshot.totalSteps).arg(snapshot.time, 0, 'g', 4),
                    QStringLiteral("进度: %1 / %2").arg(snapshot.step).arg(snapshot.totalSteps),
                    snapshot.step, snapshot.totalSteps, snapshot.time, 0.0, false, false);
                return !stopRequested;
            };
        std::unordered_set<int> stressRuptureCableIds;
        if (dynOptions.autoRuptureByStress) {
            for (const auto& e : dynModel.elements()) {
                if (gt::model::isLineElement(e) && gt::model::isCableRole(e.role))
                    stressRuptureCableIds.insert(e.id);
            }
            if (stressRuptureCableIds.empty() || !(dynOptions.ruptureStressThreshold > 0.0)
                || !std::isfinite(dynOptions.ruptureStressThreshold))
                throw std::runtime_error("自动断索需要索单元和有效的正应力阈值。");
        }
        output.dynamicResult = gt::analysis::DynamicAnalysisService::analyze(
            tables, rebasedState, dynOptions, &stressRuptureCableIds);

        // 逐帧结果装入静力载体，复用动画/曲线/包络后处理。
        gt::analysis::AnalysisTask::StaticResult staticResult;
        staticResult.loadSteppingEnabled = false;
        staticResult.frictionMode = dynOptions.considerCableFriction
                                        ? QStringLiteral("enabled")
                                        : QStringLiteral("disabled");
        staticResult.globalFrictionMu = dynOptions.cableFrictionMu;
        staticResult.referenceModel = dynModel;
        if (materialReference) {
            QString previewError;
            if (!applyFormFindingResultForPreview(staticResult.referenceModel,equilibriumResult,&previewError))
                throw std::runtime_error(previewError.toStdString());
        }
        staticResult.responseXAxisLabel = QStringLiteral("时间 (s)");
        staticResult.responseCurveConfig = defaultStaticResponseCurveConfig();
        staticResult.responseCurveConfig.responseType = QStringLiteral("node_displacement");
        staticResult.responseCurveConfig.component = QStringLiteral("umag");
        // 断索动力：被断索在断裂时刻后内力应为 0。否则 buildResultFrame 用完整 EA 在已分离的
        // 两端算出巨大假张力，污染内力包络（还会把已隐藏的索画出大内力）。逐帧清零已断索的内力。
        const double ruptureTimeStep = output.dynamicResult.timeStepUsed > 0.0
                                           ? output.dynamicResult.timeStepUsed
                                           : dynOptions.timeStep;
        const double ruptureHalfDt = 0.5 * std::max(0.0, ruptureTimeStep);
        const auto zeroRupturedFrameForces =
            [&](gt::analysis::FormFindingResult& frame, double frameTime) {
                // 用实际发生的断索（含自动应力触发，运行期才确定）而非 options.cableRuptures。
                for (const gt::analysis::CableRuptureEvent& ev : output.dynamicResult.triggeredRuptures) {
                    if (ev.elementId <= 0 || ev.ruptureTime > frameTime + ruptureHalfDt) {
                        continue;
                    }
                    for (std::size_t i = 0; i < tables.modelElementIds.size()
                                            && i < frame.elementForces.size();
                         ++i) {
                        if (tables.modelElementIds[i] == ev.elementId) {
                            frame.elementForces[i] = 0.0;
                            break;
                        }
                    }
                }
            };
        // 驱动动力：被驱动索的内力须用该帧时刻的原长计算——buildResultFrame 若拿建表原长，
        // 驱动产生的张力会按错误的 L0 折算。逐帧把驱动索原长写成 L0+ΔL(t) 再建帧（ΔL(t)
        // 与求解器共用 drivenCableDeltaAt，口径一致）。
        struct FrameDrive {
            int row = -1;
            double baseRestLength = 0.0;
            const gt::analysis::DrivenCableSchedule* schedule = nullptr;
        };
        std::vector<FrameDrive> frameDrives;
        {
            const int lineRowOffset = std::max(
                0, static_cast<int>(tables.elementTable.rows())
                       - static_cast<int>(tables.lineElementIds.size()));
            for (const gt::analysis::DrivenCableSchedule& drive : dynOptions.cableDrives) {
                for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
                    if (tables.lineElementIds[i] == drive.elementId) {
                        FrameDrive frameDrive;
                        frameDrive.row = lineRowOffset + static_cast<int>(i);
                        frameDrive.baseRestLength = tables.elementTable(frameDrive.row, 4);
                        frameDrive.schedule = &drive;
                        frameDrives.push_back(frameDrive);
                        break;
                    }
                }
            }
        }
        std::vector<int> frictionFrameRows;
        QString frictionFrameError;
        if (!gt::analysis::DynamicAnalysisService::buildFrictionFrameRowMap(
                output.dynamicResult, tables, &frictionFrameRows, &frictionFrameError)) {
            throw std::runtime_error(frictionFrameError.toUtf8().constData());
        }
        const bool hasFrameRestLengthOverrides =
            !frameDrives.empty() || !frictionFrameRows.empty();
        gt::analysis::SolverTables dynamicFrameTables;
        if (hasFrameRestLengthOverrides) {
            dynamicFrameTables = tables;
        }
        const auto frameTablesAt = [&](const gt::analysis::DynamicStepState& dynStep)
            -> const gt::analysis::SolverTables& {
            for (const FrameDrive& frameDrive : frameDrives) {
                if (frameDrive.row >= 0 && frameDrive.row < dynamicFrameTables.elementTable.rows()) {
                    dynamicFrameTables.elementTable(frameDrive.row, 4) =
                        std::max(frameDrive.baseRestLength * 1.0e-6, frameDrive.baseRestLength
                            + gt::analysis::drivenCableDeltaAt(*frameDrive.schedule, dynStep.time));
                }
            }
            if (!gt::analysis::DynamicAnalysisService::applyFrictionFrameRestLengths(
                    frictionFrameRows, dynStep, &dynamicFrameTables, &frictionFrameError)) {
                throw std::runtime_error(frictionFrameError.toUtf8().constData());
            }
            return hasFrameRestLengthOverrides ? dynamicFrameTables : tables;
        };
        // 动力求解器为节省内存只逐帧保存摩擦索段有效原长。这里从相邻索段原长反算
        // 各过索点 slip，并用相邻输出帧的 slip 增量判定滑动方向；随后写入通用
        // frictionSteps，动画和工程重开都可直接复用静力摩擦箭头管线。
        std::vector<std::vector<double>> previousFrictionContactSlips(
            dynOptions.frictionalCables.size());
        double previousFrameTime = 0.0;
        int frameNo = 0;
        for (const auto& dynStep : output.dynamicResult.steps) {
            ++frameNo;
            gt::analysis::AnalysisTask::StaticStepResult frameStep;
            frameStep.index = frameNo;
            frameStep.loadFactor = dynStep.time;
            frameStep.success = true;
            frameStep.exitFlag = 1;
            frameStep.residualNorm = dynStep.residualNorm;
            // 逐帧只存轻量帧（去掉梁刚度矩阵/刚体记录等渲染用不到的重型数据）。
            gt::analysis::FormFindingResult fullFrame = gt::analysis::buildResultFrame(
                frameTablesAt(dynStep), system.coordinateFunction, dynStep.displacement,
                output.dynamicResult.dofNumber);
            fullFrame.frameForces = dynStep.frameForces;
            zeroRupturedFrameForces(fullFrame, dynStep.time);
            enforceUnilateralForces(fullFrame,dynOptions);

            gt::analysis::AnalysisTask::StaticFrictionStepResult frictionFrame;
            frictionFrame.parentStepIndex = frameNo;
            frictionFrame.acceptedSubstepIndex = frameNo;
            frictionFrame.stepStartFactor = previousFrameTime;
            frictionFrame.stepEndFactor = dynStep.time;
            if (!dynOptions.frictionalCables.empty()
                && !dynStep.frictionSegmentRestLengths.empty()) {
                std::unordered_map<int, double> forceByElementId;
                const std::size_t forceCount = std::min(
                    fullFrame.tables.modelElementIds.size(), fullFrame.elementForces.size());
                forceByElementId.reserve(forceCount);
                for (std::size_t idx = 0; idx < forceCount; ++idx) {
                    forceByElementId[fullFrame.tables.modelElementIds[idx]] =
                        fullFrame.elementForces[idx];
                }

                std::size_t segmentOffset = 0;
                for (std::size_t cableIdx = 0;
                     cableIdx < dynOptions.frictionalCables.size(); ++cableIdx) {
                    const auto& cable = dynOptions.frictionalCables[cableIdx];
                    const std::size_t segmentCount = cable.segmentElementIds.size();
                    const std::size_t contactCount = cable.contacts.size();
                    const bool validLayout = segmentCount == cable.referenceRestLengths.size()
                                             && contactCount + 1 == segmentCount
                                             && cable.subnodeIds.size() == segmentCount + 1
                                             && segmentOffset + segmentCount
                                                    <= dynStep.frictionSegmentRestLengths.size();
                    if (!validLayout) {
                        segmentOffset += segmentCount;
                        continue;
                    }

                    std::vector<double> slips(contactCount, 0.0);
                    for (std::size_t contactIdx = 0; contactIdx < contactCount; ++contactIdx) {
                        const double previousSlip = contactIdx > 0 ? slips[contactIdx - 1] : 0.0;
                        slips[contactIdx] = cable.referenceRestLengths[contactIdx]
                                            + previousSlip
                                            - dynStep.frictionSegmentRestLengths[
                                                segmentOffset + contactIdx];
                    }
                    const double cableLength = std::accumulate(
                        cable.referenceRestLengths.begin(),
                        cable.referenceRestLengths.end(),
                        0.0);
                    const double directionTolerance =
                        std::max(1.0e-10, 1.0e-9 * std::max(1.0, cableLength));
                    const auto& previousSlips = previousFrictionContactSlips[cableIdx];

                    for (std::size_t contactIdx = 0; contactIdx < contactCount; ++contactIdx) {
                        gt::analysis::AnalysisTask::StaticFrictionContactResult contact;
                        contact.elementId = cable.originalElementId;
                        contact.subnodeId = cable.subnodeIds[contactIdx + 1];
                        contact.contactIndex = static_cast<int>(contactIdx) + 1;
                        contact.leftSegmentElementId = cable.segmentElementIds[contactIdx];
                        contact.rightSegmentElementId = cable.segmentElementIds[contactIdx + 1];
                        contact.wrapAngle = cable.contacts[contactIdx].wrapAngle;
                        contact.slip = slips[contactIdx];
                        const double slipIncrement =
                            previousSlips.size() == contactCount
                                ? slips[contactIdx] - previousSlips[contactIdx]
                                : 0.0;
                        contact.state = slipIncrement > directionTolerance
                                            ? QStringLiteral("slip_forward")
                                        : slipIncrement < -directionTolerance
                                            ? QStringLiteral("slip_backward")
                                            : QStringLiteral("stick");
                        if (const auto it = forceByElementId.find(contact.leftSegmentElementId);
                            it != forceByElementId.end()) {
                            contact.leftForce = it->second;
                        }
                        if (const auto it = forceByElementId.find(contact.rightSegmentElementId);
                            it != forceByElementId.end()) {
                            contact.rightForce = it->second;
                        }
                        const double left = std::max(1.0e-12, std::abs(contact.leftForce));
                        const double right = std::max(1.0e-12, std::abs(contact.rightForce));
                        contact.logForceRatio = std::log(right / left);
                        contact.utilization =
                            contact.wrapAngle > 0.0 && dynOptions.cableFrictionMu > 0.0
                                ? std::abs(contact.logForceRatio)
                                      / std::max(1.0e-12,
                                                 dynOptions.cableFrictionMu * contact.wrapAngle)
                                : 0.0;
                        frictionFrame.contacts.push_back(std::move(contact));
                    }
                    previousFrictionContactSlips[cableIdx] = std::move(slips);
                    segmentOffset += segmentCount;
                }
            }
            frameStep.formFindingResult = gt::analysis::makeRuntimeResultFrame(fullFrame);
            staticResult.steps.push_back(std::move(frameStep));
            if (!dynOptions.frictionalCables.empty()) {
                staticResult.frictionSteps.push_back(std::move(frictionFrame));
            }
            staticResult.responseXAxisValues.push_back(dynStep.time);
            previousFrameTime = dynStep.time;
        }
        staticResult.stepCount = static_cast<int>(staticResult.steps.size());
        staticResult.completedStepCount = staticResult.stepCount;
        for (const auto& node : dynModel.generalizedNodes()) {
            if (!node.subnodes.empty()) {
                staticResult.responseCurveConfig.targetId = node.subnodes.front().id;
                break;
            }
        }
        output.staticResult = std::move(staticResult);
        if (!output.staticResult.steps.empty()) {
            const gt::analysis::FormFindingResult& lastFrame =
                output.staticResult.steps.back().formFindingResult;
            output.finalResult = gt::analysis::makeRuntimeResultFrame(lastFrame);
            gt::model::GuiModel finalModel;
            QString finalError;
            output.finalModel =
                gt::analysis::buildPreviewModelFromResultFrame(dynModel, lastFrame, &finalModel, &finalError)
                    ? finalModel
                    : dynModel;
            // 断索动力：最终态(用于内力包络/最终内力等显示)里移除所有已断索，避免把去掉的索画
            // 出来（内力包络的 sceneModel 用 resultModel=finalModel）。用实际触发的断索列表。
            for (const gt::analysis::CableRuptureEvent& ev : output.dynamicResult.triggeredRuptures) {
                if (ev.elementId > 0) {
                    output.finalModel.removeElement(ev.elementId);
                }
            }
        } else {
            output.finalModel = dynModel;
        }
    } catch (const std::exception& ex) {
        output.errorMessage = decodeExceptionText(ex.what());
        output.solveOk = false;
    } catch (...) {
        output.errorMessage = QStringLiteral("未知的动力时程分析错误。");
        output.solveOk = false;
    }
    return output;
}

BackgroundStabilitySolveResult runBackgroundStabilitySolve(
    const gt::design::ParameterDesignTask& taskSnapshot,
    const gt::analysis::FormFindingResult& equilibriumResult,
    const gt::model::GuiModel& stabilityModel,
    gt::analysis::StabilityAnalysisOptions stabilityOptions,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundStabilitySolveResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;
    stabilityOptions.progressCallback =
        [&progressCallback](const gt::analysis::StabilityAnalysisProgress& snapshot) {
            return progressCallback(QStringLiteral("%1 | 阶段: %2")
                                        .arg(snapshot.message,
                                             stabilityProgressStageLabel(snapshot.stageKey)),
                                    QStringLiteral("进度: %1 / %2")
                                        .arg(snapshot.step)
                                        .arg(snapshot.totalSteps),
                                    snapshot.step,
                                    snapshot.totalSteps,
                                    static_cast<double>(snapshot.step),
                                    snapshot.progress,
                                    false,
                                    false);
        };

    try {
        const gt::analysis::SolverTables stabilityTables =
            gt::analysis::FormFindingModelBuilder::build(stabilityModel,
                                                         gt::analysis::FormFindingOptions());
        const gt::math::Vector rebasedState =
            rebaseFormFindingStateToCurrentTables(equilibriumResult, stabilityTables);
        output.stabilityResult =
            gt::analysis::StabilityAnalysisService::analyze(stabilityTables,
                                                            rebasedState,
                                                            stabilityOptions);
        for (int idx = 0; idx < output.stabilityResult.stabilityEigenvalues.size(); ++idx) {
            progressCallback(QStringLiteral("稳定性特征值 %1").arg(idx + 1),
                             QStringLiteral("eig %1")
                                 .arg(output.stabilityResult.stabilityEigenvalues(idx), 0, 'e', 3),
                             0,
                             0,
                             static_cast<double>(idx + 1),
                             output.stabilityResult.stabilityEigenvalues(idx),
                             true,
                             false);
        }
    } catch (const std::exception& ex) {
        output.errorMessage = decodeExceptionText(ex.what());
        output.solveOk = false;
    } catch (...) {
        output.errorMessage = QStringLiteral("未知稳定性分析错误。");
        output.solveOk = false;
    }
    output.stoppedByUser = output.errorMessage.contains(QStringLiteral("stopped"), Qt::CaseInsensitive)
                           || output.errorMessage.contains(QStringLiteral("停止"));
    return output;
}

BackgroundDrivenSolveResult runBackgroundDrivenSolve(
    const gt::analysis::AnalysisTask& taskSnapshot,
    const gt::analysis::FormFindingResult& baseResult,
    const gt::model::GuiModel& baseModel,
    gt::analysis::DrivenSimulationOptions options,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundDrivenSolveResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;
    const bool pressureAirDriven =
        options.driverMode.trimmed().toLower() == QStringLiteral("air")
        && options.airDriveMode.trimmed().toLower() == QStringLiteral("pressure");
    BackgroundHomotopyCurveTracker homotopyCurveTracker;
    int activeDrivenStep = 0;
    options.statusCallback =
        [&progressCallback, pressureAirDriven, &activeDrivenStep](const gt::analysis::DrivenSimulationStatus& status) {
            QString label = status.message;
            if (status.currentStep > 0 && status.totalSteps > 0) {
                label = QStringLiteral("%1 | step %2/%3")
                            .arg(status.message)
                            .arg(status.currentStep)
                            .arg(status.totalSteps);
            }
            QString summary = QStringLiteral("Stage: %1").arg(status.stage);
            const bool airMode = status.stage.contains(QStringLiteral("air"));
            if (std::isfinite(status.residualNorm)) {
                summary = airMode
                              ? QStringLiteral("ΔV %1 | Vref %2 | RMS residual %3")
                                    .arg(status.targetDelta, 0, 'g', 8)
                                    .arg(status.targetLength, 0, 'g', 8)
                                    .arg(status.residualNorm, 0, 'e', 3)
                              : QStringLiteral("dL %1 | target length %2 | RMS residual %3")
                                    .arg(status.targetDelta, 0, 'g', 8)
                                    .arg(status.targetLength, 0, 'g', 8)
                                    .arg(status.residualNorm, 0, 'e', 3);
                if (airMode && pressureAirDriven) {
                    summary = QStringLiteral("Δp %1 kPa | RMS residual %2")
                                  .arg(status.targetDelta / 1000.0, 0, 'g', 8)
                                  .arg(status.residualNorm, 0, 'e', 3);
                }
            } else if (status.currentStep > 0 && status.totalSteps > 0) {
                summary = QStringLiteral("Step %1/%2 | %3 %4")
                              .arg(status.currentStep)
                              .arg(status.totalSteps)
                              .arg(airMode ? QStringLiteral("ΔV") : QStringLiteral("dL"))
                              .arg(status.targetDelta, 0, 'g', 8);
                if (airMode && pressureAirDriven) {
                    summary = QStringLiteral("Step %1/%2 | Δp(kPa) %3")
                                  .arg(status.currentStep)
                                  .arg(status.totalSteps)
                                  .arg(status.targetDelta / 1000.0, 0, 'g', 8);
                }
            }
            bool resetCurve = false;
            if (status.currentStep > 0 && activeDrivenStep != status.currentStep) {
                activeDrivenStep = status.currentStep;
                resetCurve = true;
            }
            return progressCallback(label, summary, 0, 0, 0.0, 0.0, false, resetCurve);
        };
    const QString drivenSolverAlgorithm = options.solverAlgorithm;
    options.iterationCallback =
        [&progressCallback, pressureAirDriven, drivenSolverAlgorithm, &homotopyCurveTracker](
            const gt::analysis::DrivenSimulationStatus& status,
            const gt::analysis::FormFindingIteration& iteration) {
            const bool airMode = status.stage.contains(QStringLiteral("air"));
            QString label = QStringLiteral("Step %1/%2 | %3 %4 | iter %5")
                                .arg(status.currentStep)
                                .arg(status.totalSteps)
                                .arg(airMode ? QStringLiteral("ΔV") : QStringLiteral("dL"))
                                .arg(status.targetDelta, 0, 'g', 8)
                                .arg(iteration.iteration);
            if (airMode && pressureAirDriven) {
                label = QStringLiteral("Step %1/%2 | Δp(kPa) %3 | iter %4")
                            .arg(status.currentStep)
                            .arg(status.totalSteps)
                            .arg(status.targetDelta / 1000.0, 0, 'g', 8)
                            .arg(iteration.iteration);
            }
            int curveTotalSteps = status.totalSteps;
            const int curveIndex =
                backgroundCurveIndexForIteration(status.currentStep,
                                                 status.totalSteps,
                                                 drivenSolverAlgorithm,
                                                 iteration,
                                                 homotopyCurveTracker,
                                                 &curveTotalSteps);
            return progressCallback(label,
                                    formFindingIterationSummaryText(iteration, drivenSolverAlgorithm),
                                    curveIndex,
                                    curveTotalSteps,
                                    static_cast<double>(iteration.iteration),
                                    iteration.residualNorm,
                                    true,
                                    false);
        };

    try {
        output.drivenResult =
            gt::analysis::DrivenSimulationService::run(baseModel, baseResult, options);
        output.stoppedByUser = output.drivenResult.stoppedByUser;
    } catch (const std::exception& ex) {
        output.errorMessage = decodeExceptionText(ex.what());
        output.solveOk = false;
    } catch (...) {
        output.errorMessage = QStringLiteral("Unknown driven simulation failure.");
        output.solveOk = false;
    }
    return output;
}

BackgroundDesignFormFindingResult runBackgroundDesignFormFindingSolve(
    const gt::design::ParameterDesignTask& taskSnapshot,
    const QString& workflowKey,
    gt::model::GuiModel workingModel,
    gt::analysis::FormFindingOptions options,
    const BackgroundProgressCallback& progressCallback) {
    BackgroundDesignFormFindingResult output;
    output.taskId = taskSnapshot.id;
    output.taskName = taskSnapshot.name;
    output.workflowKey = workflowKey;

    const QString solverAlgorithm = options.solverAlgorithm;
    QString lastMembraneFailure;
    options.stageCallback = [&progressCallback, &lastMembraneFailure](const QString& stage, double) {
        if (stage.startsWith(QStringLiteral("同伦终态无效："))
            || stage.startsWith(QStringLiteral("同伦阶段回退：膜单元"))) {
            lastMembraneFailure = stage;
        }
        if (stage.startsWith(QStringLiteral("同伦"))) {
            progressCallback(stage, QString(), 0, 0, 0.0, 0.0, false, false);
        }
    };
    BackgroundHomotopyCurveTracker homotopyCurveTracker;
    options.iterationCallback =
        [&progressCallback,
         solverAlgorithm,
         &homotopyCurveTracker](const gt::analysis::FormFindingIteration& iteration) {
            int curveTotalSteps = 1;
            const int curveIndex =
                backgroundCurveIndexForIteration(1,
                                                 1,
                                                 solverAlgorithm,
                                                 iteration,
                                                 homotopyCurveTracker,
                                                 &curveTotalSteps);
            return progressCallback(QStringLiteral("Iteration %1").arg(iteration.iteration),
                                    formFindingIterationSummaryText(iteration, solverAlgorithm),
                                    curveIndex,
                                    curveTotalSteps,
                                    static_cast<double>(iteration.iteration),
                                    iteration.residualNorm,
                                    true,
                                    false);
        };

    try {
        output.formFindingResult = gt::analysis::FormFindingService::run(workingModel, options);
        output.residualNorm = gt::analysis::convergenceResidualRmsNorm(output.formFindingResult);
        if (output.formFindingResult.exitFlag == -2) {
            output.stoppedByUser = true;
            return output;
        }
        if (output.formFindingResult.exitFlag <= 0) {
            if (output.formFindingResult.exitFlag == -3) {
                output.errorMessage = lastMembraneFailure;
            }
            return output;
        }

        QString applyError;
        if (!gt::model::FormFindingResultApplier::apply(workingModel,
                                                        output.formFindingResult,
                                                        &applyError)) {
            output.solveOk = false;
            output.errorMessage =
                applyError.isEmpty() ? QStringLiteral("Failed to apply solve result.") : applyError;
            return output;
        }

        progressCallback(QStringLiteral("Building design baseline"),
                         QStringLiteral("RMS residual %1").arg(output.residualNorm, 0, 'e', 3),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);

        QString baselineError;
        if (!gt::model::DesignBaselineService::applyType1Baseline(workingModel,
                                                                  &output.baselineSummary,
                                                                  &baselineError)) {
            output.solveOk = false;
            output.errorMessage = baselineError.isEmpty()
                                      ? QStringLiteral("Failed to build the design baseline.")
                                      : baselineError;
            return output;
        }

        output.rebaseWarning =
            rebuildFormFindingResultForCurrentModel(&workingModel,
                                                    options,
                                                    &output.formFindingResult);
        output.designedModel = std::move(workingModel);
    } catch (const std::exception& ex) {
        output.errorMessage = decodeExceptionText(ex.what());
        output.solveOk = false;
    } catch (...) {
        output.errorMessage = QStringLiteral("Unknown solver failure.");
        output.solveOk = false;
    }
    return output;
}

// Progress points of the topology search without an objective value leave the right axis empty.
constexpr double kNoTopologyObjective = std::numeric_limits<double>::quiet_NaN();

struct BackgroundTopologyFindingResult {
    int taskId = 0;
    bool solveOk = true;
    bool stoppedByUser = false;
    QString errorMessage;
    gt::analysis::TopologyFindingResult result;
    gt::model::GuiModel designedModel;
};

QString topologyProgressStageLabel(const QString& raw) {
    const QString key = raw.trimmed().toLower();
    if (key == QStringLiteral("round_start")) return QStringLiteral("轮次开始");
    if (key == QStringLiteral("tension_scan")) return QStringLiteral("拉索替换扫描");
    if (key == QStringLiteral("sparse_lp")) return QStringLiteral("稀疏自应力搜索");
    if (key == QStringLiteral("stable_layout")) return QStringLiteral("稳定布置");
    if (key == QStringLiteral("prune_remove")) return QStringLiteral("剪除冗余构件");
    if (key == QStringLiteral("milp")) return QStringLiteral("最少构件搜索");
    return raw;
}

QString topologyProgressSummary(const gt::analysis::TopologyFindingOptions::ProgressSnapshot& snapshot) {
    QString summary;
    if (snapshot.replacementRoundCount > 0) {
        summary = QStringLiteral("阶段 %1 | 构件 %2")
                      .arg(snapshot.replacementRoundIndex)
                      .arg(snapshot.replacementRoundCount);
        if (snapshot.candidateCount > 0) {
            summary += QStringLiteral(" | 候选 %1 / %2")
                           .arg(snapshot.candidateIndex)
                           .arg(snapshot.candidateCount);
        }
        if (!snapshot.detailStage.trimmed().isEmpty()) {
            summary += QStringLiteral(" | 阶段 %1").arg(topologyProgressStageLabel(snapshot.detailStage));
        }
    } else if (snapshot.objectiveAvailable) {
        summary = QStringLiteral("阶段 %1 | 构件 %2 | 目标 %3")
                      .arg(topologyProgressStageLabel(snapshot.phase))
                      .arg(snapshot.elementCount)
                      .arg(snapshot.objectiveValue, 0, 'f', 2);
    } else {
        summary = QStringLiteral("阶段 %1 | 构件 %2")
                      .arg(topologyProgressStageLabel(snapshot.phase))
                      .arg(snapshot.elementCount);
    }
    return summary;
}

} // namespace

bool MainWindow::executeShapeForceFindingTask(gt::design::ParameterDesignTask& task) {
    gt::model::GuiModel workingModel = guiModel_;

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasForceFindingResult = false;
    task.forceFindingResult = gt::analysis::ForceFindingResult();
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::analysis::FormFindingOptions formOptions = task.formFindingOptions;
    formOptions.considerLoads = false;
    formOptions.considerSelfWeight = false;

    gt::analysis::ForceFindingOptions options = task.forceFindingOptions;
    beginSolveMonitorSession(QStringLiteral("Shape-Based Design"),
                             QStringLiteral("Initializing self-stress solve"),
                             QStringLiteral("Singular values: -"),
                             QStringLiteral("Index"),
                             QStringLiteral("Singular value"),
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();

    options.statusCallback = [monitor](const QString& stage, const QString& message) {
        if (monitor != nullptr) {
            monitor->setStatusText(message);
            monitor->setSummaryText(QStringLiteral("Stage: %1").arg(stage));
        }
        QCoreApplication::processEvents();
        return monitor != nullptr && monitor->stopRequested();
    };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::ForceFindingResult result;
    try {
        result = gt::analysis::ForceFindingService::run(workingModel, formOptions, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown self-stress solver failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();
    const bool canceledByUser = monitor != nullptr && monitor->stopRequested();

    if (!solveOk) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("Self-stress solver failed.") : solverError;
        finishSolveMonitorSession(QStringLiteral("Self-stress solve failed"), task.runtimeMessage);
        QMessageBox::information(this,
                                 QStringLiteral("Shape-Based Design"),
                                 QStringLiteral("Self-stress solve failed: %1").arg(task.runtimeMessage));
        refreshTaskTreeView();
        return false;
    }

    if (canceledByUser) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Self-stress solve stopped by user."));
        refreshTaskTreeView();
        setStatusOverrideText(QStringLiteral("Shape-based self-stress solve stopped by user."));
        return false;
    }

    task.hasForceFindingResult = true;
    task.forceFindingResult = result;
    task.runtimeStatus = QStringLiteral("completed");
    task.runtimeMessage = QStringLiteral("Members %1 | Effective %2 | Rank %3 | Nullity %4 | Constraint rank %5")
                              .arg(result.memberCount)
                              .arg(result.effectiveMemberCount)
                              .arg(result.rank)
                              .arg(result.nullity)
                              .arg(result.constraintRank);
    if (monitor != nullptr) {
        monitor->setSeries(eigenVectorToQVector(result.singularValues),
                           QVector<double>(),
                           QStringLiteral("Index"),
                           QStringLiteral("Singular value"),
                           true);
    }
    finishSolveMonitorSession(QStringLiteral("Self-stress solve completed"),
                              QStringLiteral("Nullity %1 | Rank %2 | Constraint rank %3")
                                  .arg(result.nullity)
                                  .arg(result.rank)
                                  .arg(result.constraintRank));
    setDesignedModel(workingModel, QStringLiteral("shape"), QStringLiteral("selfstress"));

    const int forceOptIdx = gt::design::findStepIndex(shapeDesignState_, QStringLiteral("forceopt"));
    if (forceOptIdx >= 0) {
        shapeDesignState_.tasks[forceOptIdx].runtimeStatus = QStringLiteral("pending");
        shapeDesignState_.tasks[forceOptIdx].runtimeMessage =
            QStringLiteral("Ready to optimize force distribution.");
    }

    refreshTaskTreeView();
    refreshSceneModelBindings();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Shape-based self-stress completed | nullity %1")
                              .arg(result.nullity));
    return true;
}

bool MainWindow::executeTopologyFindingTask(gt::design::ParameterDesignTask& task) {
    const int taskId = task.id;
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == QStringLiteral("design_topologyfinding") && job.taskId == taskId) {
            task.runtimeMessage = QStringLiteral("该拓扑寻找任务已经在后台运行中。");
            return false;
        }
    }
    const gt::analysis::TopologyFindingOptions taskOptions = task.topologyFindingOptions;
    auto findTopologyTask = [this, taskId]() -> gt::design::ParameterDesignTask* {
        const int idx = gt::design::findTaskIndex(topologyDesignState_, taskId);
        return idx >= 0 ? &topologyDesignState_.tasks[idx] : nullptr;
    };

    gt::model::GuiModel designedModel;
    gt::design::ParameterDesignTask* runningTask = findTopologyTask();
    if (runningTask == nullptr) {
        return false;
    }
    runningTask->runtimeStatus = QStringLiteral("running");
    runningTask->runtimeMessage = QStringLiteral("Running...");
    runningTask->hasTopologyFindingResult = false;
    runningTask->topologyFindingResult = gt::analysis::TopologyFindingResult();
    runningTask->hasForceFindingResult = false;
    runningTask->forceFindingResult = gt::analysis::ForceFindingResult();
    runningTask->hasSelfStressOptimizationResult = false;
    runningTask->selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    runningTask->hasFormFindingResult = false;
    runningTask->formFindingResult = gt::analysis::FormFindingResult();
    runningTask->hasStabilityResult = false;
    runningTask->stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    beginSolveMonitorSession(QStringLiteral("Topology-Based Design"),
                             QStringLiteral("Initializing topology finding"),
                             QStringLiteral("Candidate members: building"),
                             QStringLiteral("Step"),
                             QStringLiteral("Value"),
                             false);
    QPointer<SolveMonitorDialog> monitor = ensureSolveMonitorDialog();
    if (monitor != nullptr) {
        monitor->configureDualAxisPlot(QStringLiteral("Step"),
                                       QStringLiteral("Element count"),
                                       QStringLiteral("Objective"));
    }

    gt::analysis::TopologyFindingOptions options = taskOptions;
    options.statusCallback = [this, monitor](const QString& stage, const QString& message) {
        if (monitor != nullptr) {
            monitor->setStatusText(message);
            monitor->setSummaryText(QStringLiteral("Stage: %1").arg(stage));
        }
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        const bool stopRequested = solveStopRequested_.load()
                                   || (monitor != nullptr && monitor->stopRequested());
        if (stopRequested) {
            solveStopRequested_.store(true);
        }
        return stopRequested;
    };
    options.progressCallback = [this, monitor](const gt::analysis::TopologyFindingOptions::ProgressSnapshot& snapshot) {
        if (monitor != nullptr) {
            monitor->appendDualAxisPoint(static_cast<double>(snapshot.stepIndex),
                                         static_cast<double>(snapshot.elementCount),
                                         snapshot.objectiveValue,
                                         snapshot.objectiveAvailable);
            if (!snapshot.detailMessage.trimmed().isEmpty()) {
                monitor->setStatusText(snapshot.detailMessage);
            }
            monitor->setSummaryText(topologyProgressSummary(snapshot));
        }
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
        if (monitor != nullptr && monitor->stopRequested()) {
            solveStopRequested_.store(true);
        }
    };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::TopologyFindingResult result;
    try {
        result = gt::analysis::TopologyFindingService::run(guiModel_, &designedModel, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown topology finding failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    const bool canceledByUser = solveStopRequested_.load()
                                || (monitor != nullptr && monitor->stopRequested());

    if (canceledByUser) {
        if (gt::design::ParameterDesignTask* stoppedTask = findTopologyTask()) {
            stoppedTask->runtimeStatus = QStringLiteral("pending");
            stoppedTask->runtimeMessage = QStringLiteral("Stopped by user");
        }
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Topology finding stopped by user."));
        refreshTaskTreeView();
        setStatusOverrideText(QStringLiteral("Topology finding stopped by user."));
        return false;
    }

    if (!solveOk) {
        const QString failureMessage =
            solverError.isEmpty() ? QStringLiteral("拓扑寻找失败。") : solverError;
        if (gt::design::ParameterDesignTask* failedTask = findTopologyTask()) {
            failedTask->runtimeStatus = QStringLiteral("failed");
            failedTask->runtimeMessage = failureMessage;
        }
        finishSolveMonitorSession(QStringLiteral("Topology finding failed"), failureMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Topology-Based Design"),
                              QStringLiteral("Topology finding failed: %1").arg(failureMessage));
        return false;
    }

    finishSolveMonitorSession(QStringLiteral("Topology finding completed"), result.runtimeMessage);
    return applyTopologyFindingResult(taskId, std::move(result), std::move(designedModel));
}

bool MainWindow::applyTopologyFindingResult(int taskId,
                                            gt::analysis::TopologyFindingResult&& result,
                                            gt::model::GuiModel&& designedModel) {
    if (gt::design::findTaskIndex(topologyDesignState_, taskId) < 0) {
        refreshTaskTreeView();
        return false;
    }
    QElapsedTimer finishTimer;
    finishTimer.start();
    setDesignedModel(std::move(designedModel), QStringLiteral("topology"), QStringLiteral("topology"));
    const qint64 designModelMs = finishTimer.elapsed();

    const qint64 resultWriteStartMs = finishTimer.elapsed();
    gt::design::ParameterDesignTask& completedTask =
        topologyDesignState_.tasks[gt::design::findTaskIndex(topologyDesignState_, taskId)];
    const QString runtimeMessage = result.runtimeMessage;
    completedTask.runtimeStatus = QStringLiteral("completed");
    completedTask.runtimeMessage = runtimeMessage;
    completedTask.hasTopologyFindingResult = true;
    completedTask.topologyFindingResult = std::move(result);
    const qint64 resultWriteMs = finishTimer.elapsed() - resultWriteStartMs;

    const int selfStressIdx = gt::design::findStepIndex(topologyDesignState_, QStringLiteral("selfstress"));
    if (selfStressIdx >= 0) {
        topologyDesignState_.tasks[selfStressIdx].runtimeStatus = QStringLiteral("pending");
        topologyDesignState_.tasks[selfStressIdx].runtimeMessage =
            QStringLiteral("Ready to solve self-stress modes on the topology design model.");
    }

    const qint64 taskTreeStartMs = finishTimer.elapsed();
    refreshTaskTreeView();
    const qint64 taskTreeMs = finishTimer.elapsed() - taskTreeStartMs;
    const qint64 sceneStartMs = finishTimer.elapsed();
    refreshSceneModelBindings();
    const qint64 sceneMs = finishTimer.elapsed() - sceneStartMs;
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("%1 | finish writeback %2 ms, result %3 ms, tree %4 ms, scene %5 ms")
                              .arg(runtimeMessage)
                              .arg(designModelMs)
                              .arg(resultWriteMs)
                              .arg(taskTreeMs)
                              .arg(sceneMs));
    return true;
}

bool MainWindow::startBackgroundTopologyFindingTask(gt::design::ParameterDesignTask& task) {
    const QString jobKind = QStringLiteral("design_topologyfinding");
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == jobKind && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该拓扑寻找任务已经在后台运行中。"));
            return false;
        }
    }

    const int taskId = task.id;
    const QString taskName =
        task.name.trimmed().isEmpty() ? QStringLiteral("Topology %1").arg(task.id) : task.name;
    // The search works on a snapshot of the modelling model; edits made meanwhile reset the
    // topology results, and the writeback then skips the stale layout.
    gt::model::GuiModel sourceModel = guiModel_;
    gt::analysis::TopologyFindingOptions options = task.topologyFindingOptions;

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台运行中...");
    task.hasTopologyFindingResult = false;
    task.topologyFindingResult = gt::analysis::TopologyFindingResult();
    task.hasForceFindingResult = false;
    task.forceFindingResult = gt::analysis::ForceFindingResult();
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskId;
    job.jobKind = jobKind;
    job.taskName = taskName;
    job.monitorTitle = QStringLiteral("后台拓扑寻找 | %1").arg(taskName);
    job.statusText = QStringLiteral("后台拓扑寻找启动中...");
    job.summaryText = QStringLiteral("Candidate members: building");
    job.xLabel = QStringLiteral("Step");
    job.yLabel = QStringLiteral("Element count");
    job.rightYLabel = QStringLiteral("Objective");
    job.logScale = false;
    job.multiSeries = false;
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    showBackgroundSolveMonitor();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台拓扑寻找已启动：%1").arg(taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 taskId,
                 sourceModel = std::move(sourceModel),
                 options = std::move(options)]() mutable {
        const auto stopped = [globalStop, stopFlag]() {
            return stopFlag->load() || (globalStop != nullptr && globalStop->load());
        };
        const auto post = [window, jobId](const QString& statusText,
                                          const QString& summaryText,
                                          bool hasPoint,
                                          double step,
                                          double elementCount,
                                          double objective) {
            if (window == nullptr) {
                return;
            }
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, statusText, summaryText, hasPoint, step, elementCount, objective]() {
                                          if (window != nullptr) {
                                              window->handleBackgroundSolveProgress(jobId,
                                                                                   statusText,
                                                                                   summaryText,
                                                                                   0,
                                                                                   0,
                                                                                   step,
                                                                                   elementCount,
                                                                                   hasPoint,
                                                                                   false,
                                                                                   objective);
                                          }
                                      },
                                      Qt::QueuedConnection);
        };
        QElapsedTimer statusClock;
        statusClock.start();
        qint64 lastStatusMs = -1000;
        // Status messages only refresh the text, so they are thinned out; the answer is always
        // the current stop request.
        options.statusCallback = [post, stopped, statusClock, lastStatusMs](const QString& stage,
                                                                            const QString& message) mutable {
            const qint64 now = statusClock.elapsed();
            if (now - lastStatusMs >= 100) {
                lastStatusMs = now;
                post(message, QStringLiteral("Stage: %1").arg(stage), false, 0.0, 0.0, kNoTopologyObjective);
            }
            return stopped();
        };
        options.progressCallback = [post](const gt::analysis::TopologyFindingOptions::ProgressSnapshot& snapshot) {
            post(snapshot.detailMessage,
                 topologyProgressSummary(snapshot),
                 true,
                 static_cast<double>(snapshot.stepIndex),
                 static_cast<double>(snapshot.elementCount),
                 snapshot.objectiveAvailable ? snapshot.objectiveValue : kNoTopologyObjective);
        };

        BackgroundTopologyFindingResult rawResult;
        rawResult.taskId = taskId;
        post(QStringLiteral("等待后台求解队列..."),
             QStringLiteral("Solver queue: waiting for previous background task"),
             false,
             0.0,
             0.0,
             kNoTopologyObjective);
        if (stopped()) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopped()) {
                rawResult.stoppedByUser = true;
            } else {
                post(QStringLiteral("后台拓扑寻找开始..."),
                     QStringLiteral("Candidate members: building"),
                     false,
                     0.0,
                     0.0,
                     kNoTopologyObjective);
                try {
                    rawResult.result =
                        gt::analysis::TopologyFindingService::run(sourceModel, &rawResult.designedModel, options);
                } catch (const std::exception& ex) {
                    rawResult.errorMessage = decodeExceptionText(ex.what());
                    rawResult.solveOk = false;
                } catch (...) {
                    rawResult.errorMessage = QStringLiteral("Unknown topology finding failure.");
                    rawResult.solveOk = false;
                }
                // A stop request ends the search with an exception; a search that finished
                // before noticing it keeps its result.
                rawResult.stoppedByUser = !rawResult.solveOk && stopped();
            }
        }

        auto result = std::make_shared<BackgroundTopologyFindingResult>(std::move(rawResult));
        if (window == nullptr) {
            return;
        }
        QMetaObject::invokeMethod(
            window.data(),
            [window, jobId, result]() {
                if (window == nullptr) {
                    return;
                }
                QString taskName;
                for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                    if (candidate.jobId == jobId) {
                        candidate.running = false;
                        candidate.stopped = result->stoppedByUser;
                        candidate.failed = !result->solveOk && !result->stoppedByUser;
                        taskName = candidate.taskName;
                        break;
                    }
                }

                // Model edits and workflow resets made during the run clear the task's running
                // state; its layout no longer belongs to the current model then.
                const int taskIdx = gt::design::findTaskIndex(window->topologyDesignState_, result->taskId);
                gt::design::ParameterDesignTask* task =
                    taskIdx >= 0 ? &window->topologyDesignState_.tasks[taskIdx] : nullptr;
                const bool superseded =
                    task == nullptr
                    || gt::design::normalizedTaskStatus(task->runtimeStatus) != QStringLiteral("running");
                QString statusText;
                QString summaryText;
                bool applied = false;
                if (superseded) {
                    statusText = QStringLiteral("后台拓扑寻找结束，任务已重置，结果未写回");
                    summaryText = QStringLiteral("Result writeback skipped.");
                } else if (result->stoppedByUser) {
                    task->runtimeStatus = QStringLiteral("pending");
                    task->runtimeMessage = QStringLiteral("Stopped by user");
                    statusText = QStringLiteral("后台拓扑寻找已停止");
                    summaryText = task->runtimeMessage;
                } else if (!result->solveOk) {
                    task->runtimeStatus = QStringLiteral("failed");
                    task->runtimeMessage = result->errorMessage.isEmpty() ? QStringLiteral("拓扑寻找失败。")
                                                                          : result->errorMessage;
                    statusText = QStringLiteral("后台拓扑寻找失败");
                    summaryText = task->runtimeMessage;
                } else {
                    statusText = QStringLiteral("后台拓扑寻找完成");
                    summaryText = result->result.runtimeMessage;
                    applied = window->applyTopologyFindingResult(result->taskId,
                                                                 std::move(result->result),
                                                                 std::move(result->designedModel));
                }

                for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                    if (candidate.jobId == jobId) {
                        candidate.statusText = statusText;
                        candidate.summaryText = summaryText;
                        break;
                    }
                }
                if (window->solveMonitorDialog_ != nullptr && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                    window->solveMonitorDialog_->setTaskRunning(false);
                    window->solveMonitorDialog_->setStatusText(statusText);
                    window->solveMonitorDialog_->setSummaryText(summaryText);
                }
                if (!applied) {
                    window->refreshTaskTreeView();
                    window->setStatusOverrideText(QStringLiteral("%1：%2 | %3").arg(statusText, taskName, summaryText));
                }
                window->updateBackgroundSolveStatusButton();
            },
            Qt::QueuedConnection);
    }).detach();
    return true;
}

bool MainWindow::executeTopologyForceFindingTask(gt::design::ParameterDesignTask& task) {
    if (!hasDesignedModelForWorkflow(QStringLiteral("topology"))) {
        QMessageBox::information(this,
                                 QStringLiteral("Topology-Based Design"),
                                 QStringLiteral("Run topology finding first so there is a topology design model."));
        return false;
    }
    gt::model::GuiModel workingModel = designedModel_;

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasForceFindingResult = false;
    task.forceFindingResult = gt::analysis::ForceFindingResult();
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::analysis::FormFindingOptions formOptions = task.formFindingOptions;
    formOptions.considerLoads = false;
    formOptions.considerSelfWeight = false;

    gt::analysis::ForceFindingOptions options = task.forceFindingOptions;
    beginSolveMonitorSession(QStringLiteral("Topology-Based Design"),
                             QStringLiteral("Initializing self-stress solve"),
                             QStringLiteral("Singular values: -"),
                             QStringLiteral("Index"),
                             QStringLiteral("Singular value"),
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();
    options.statusCallback = [monitor](const QString& stage, const QString& message) {
        if (monitor != nullptr) {
            monitor->setStatusText(message);
            monitor->setSummaryText(QStringLiteral("Stage: %1").arg(stage));
        }
        QCoreApplication::processEvents();
        return monitor != nullptr && monitor->stopRequested();
    };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::ForceFindingResult result;
    try {
        result = gt::analysis::ForceFindingService::run(workingModel, formOptions, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown self-stress solver failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    if (!solveOk) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("Solver failed.") : solverError;
        finishSolveMonitorSession(QStringLiteral("Self-stress solve failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::information(this,
                                 QStringLiteral("Topology-Based Design"),
                                 QStringLiteral("Self-stress solve failed: %1").arg(task.runtimeMessage));
        return false;
    }

    if (monitor != nullptr && monitor->stopRequested()) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Self-stress solve stopped by user."));
        refreshTaskTreeView();
        setStatusOverrideText(QStringLiteral("Topology-based self-stress solve stopped by user."));
        return false;
    }

    task.hasForceFindingResult = true;
    task.forceFindingResult = result;
    task.runtimeStatus = QStringLiteral("completed");
    task.runtimeMessage = QStringLiteral("Members %1 | Effective %2 | Rank %3 | Nullity %4 | Constraint rank %5")
                              .arg(result.memberCount)
                              .arg(result.effectiveMemberCount)
                              .arg(result.rank)
                              .arg(result.nullity)
                              .arg(result.constraintRank);
    setDesignedModel(workingModel, QStringLiteral("topology"), QStringLiteral("selfstress"));

    const int forceOptIdx = gt::design::findStepIndex(topologyDesignState_, QStringLiteral("forceopt"));
    if (forceOptIdx >= 0) {
        topologyDesignState_.tasks[forceOptIdx].runtimeStatus = QStringLiteral("pending");
        topologyDesignState_.tasks[forceOptIdx].runtimeMessage =
            QStringLiteral("Ready to optimize force distribution.");
    }

    if (monitor != nullptr) {
        monitor->setSeries(eigenVectorToQVector(result.singularValues),
                           QVector<double>(),
                           QStringLiteral("Index"),
                           QStringLiteral("Singular value"),
                           true);
    }
    finishSolveMonitorSession(QStringLiteral("Self-stress solve completed"),
                              QStringLiteral("Nullity %1 | Rank %2 | Constraint rank %3")
                                  .arg(result.nullity)
                                  .arg(result.rank)
                                  .arg(result.constraintRank));
    refreshTaskTreeView();
    refreshSceneModelBindings();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Topology-based self-stress completed | nullity %1").arg(result.nullity));
    return true;
}

bool MainWindow::executeTopologyForceOptimizationTask(gt::design::ParameterDesignTask& task) {
    if (!hasDesignedModelForWorkflow(QStringLiteral("topology"))) {
        QMessageBox::information(this,
                                 QStringLiteral("Topology-Based Design"),
                                 QStringLiteral("Run topology finding or self-stress first so there is a design model to optimize."));
        return false;
    }
    const int sourceTaskIdx = gt::design::findStepIndex(topologyDesignState_, QStringLiteral("selfstress"));
    if (sourceTaskIdx < 0 || !topologyDesignState_.tasks[sourceTaskIdx].hasForceFindingResult) {
        QMessageBox::information(this,
                                 QStringLiteral("Topology-Based Design"),
                                 QStringLiteral("Run the self-stress step first, then optimize the force distribution."));
        return false;
    }

    gt::model::GuiModel workingModel = designedModel_;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    QString applyError;
    gt::analysis::SelfStressOptimizationResult result;
    try {
        result = gt::analysis::SelfStressOptimizationService::optimize(
            workingModel,
            topologyDesignState_.tasks[sourceTaskIdx].forceFindingResult,
            task.selfStressOptimizationOptions);
        if (!gt::analysis::SelfStressOptimizationService::applyToModel(workingModel, result, &applyError)) {
            task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = applyError.isEmpty() ? QStringLiteral("Failed to apply solve result.") : applyError;
            refreshTaskTreeView();
            QMessageBox::critical(this,
                                  QStringLiteral("Topology-Based Design"),
                                  QStringLiteral("Force optimization failed: %1").arg(task.runtimeMessage));
            return false;
        }
    } catch (const std::exception& ex) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = decodeExceptionText(ex.what());
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Topology-Based Design"),
                              QStringLiteral("Force optimization failed: %1").arg(task.runtimeMessage));
        return false;
    } catch (...) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = QStringLiteral("Unknown force optimization failure.");
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Topology-Based Design"),
                              QStringLiteral("Force optimization failed: %1").arg(task.runtimeMessage));
        return false;
    }

    setDesignedModel(workingModel, QStringLiteral("topology"), QStringLiteral("forceopt"));
    task.hasSelfStressOptimizationResult = true;
    task.selfStressOptimizationResult = result;
    task.runtimeStatus = QStringLiteral("completed");
    task.runtimeMessage = QStringLiteral("Updated %1 | type0->type1 %2 | constraint norm %3")
                              .arg(result.updatedElementCount)
                              .arg(result.convertedType0Count)
                              .arg(result.metrics.constraintForceNorm, 0, 'e', 3);

    const int equilibriumIdx = gt::design::findStepIndex(topologyDesignState_, QStringLiteral("equilibrium"));
    if (equilibriumIdx >= 0) {
        topologyDesignState_.tasks[equilibriumIdx].runtimeStatus = QStringLiteral("pending");
        topologyDesignState_.tasks[equilibriumIdx].runtimeMessage =
            QStringLiteral("Ready to confirm equilibrium on the optimized design model.");
    }

    refreshTaskTreeView();
    refreshSceneModelBindings();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Topology-based force optimization completed | updated %1")
                              .arg(result.updatedElementCount));
    return true;
}

bool MainWindow::startBackgroundDesignFormFindingTask(gt::design::ParameterDesignTask& task,
                                                      const QString& workflowKey,
                                                      gt::design::ParameterDesignState& designState,
                                                      const QString& monitorTitle,
                                                      const QString& statusPrefix) {
    const QString jobKind = QStringLiteral("design_formfinding_%1").arg(workflowKey);
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == jobKind && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该平衡求解任务已经在后台运行中。"));
            return false;
        }
    }

    const bool parameterWorkflow = workflowKey == QStringLiteral("parameter");
    const bool shapeWorkflow = workflowKey == QStringLiteral("shape");
    if (!parameterWorkflow && !hasDesignedModelForWorkflow(workflowKey)) {
        QMessageBox::information(this,
                                 monitorTitle,
                                 shapeWorkflow
                                     ? QStringLiteral("Run force optimization first so there is a design model to confirm.")
                                     : QStringLiteral("Run topology finding first so there is a design model to confirm."));
        return false;
    }

    gt::model::GuiModel workingModel = parameterWorkflow ? guiModel_ : designedModel_;
    gt::analysis::FormFindingOptions options = task.formFindingOptions;
    applyTopSolverAdvancedOverrides(&options);
    options.considerLoads = !shapeWorkflow && !options.activeLoadGroupIds.empty();
    options.considerSelfWeight = false;

    if (parameterWorkflow) {
        gt::design::ParameterDesignTask* initialLagrangeTask = nullptr;
        const int initialLagrangeIdx =
            gt::design::findStepIndex(parameterDesignState_, QStringLiteral("initiallagrange"));
        if (initialLagrangeIdx >= 0) {
            initialLagrangeTask = &parameterDesignState_.tasks[initialLagrangeIdx];
        }
        options.estimateInitialLagrangeMultipliers = false;
        if (initialLagrangeTask != nullptr
            && initialLagrangeTask->hasInitialLagrangeResult
            && initialLagrangeTask->initialLagrangeState.size() > 0) {
            options.initialGuess = initialLagrangeTask->initialLagrangeState;
        } else {
            options.initialGuess = gt::math::Vector::Zero(0);
            // Preserve the applied design state, including beam rotations and
            // constraint multipliers. FormFindingService validates compatibility.
            if (initialLagrangeTask != nullptr) {
                initialLagrangeTask->runtimeStatus = QStringLiteral("skipped");
                initialLagrangeTask->runtimeMessage =
                    QStringLiteral("初值：优先使用兼容的已保存求解状态，否则使用几何初值。");
                initialLagrangeTask->hasInitialLagrangeResult = false;
                initialLagrangeTask->initialLagrangeState = gt::math::Vector::Zero(0);
                initialLagrangeTask->initialLagrangeMultipliers = gt::math::Vector::Zero(0);
                initialLagrangeTask->initialLagrangeConstraintRank = 0;
                initialLagrangeTask->initialLagrangeConstraintCount = 0;
                initialLagrangeTask->initialLagrangeRelativeResidual = 0.0;
                initialLagrangeTask->initialLagrangeNorm = 0.0;
            }
        }
    }

    gt::design::ParameterDesignTask taskSnapshot = task;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台运行中...");
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    if (parameterWorkflow) {
        task.hasForceFindingResult = false;
        task.forceFindingResult = gt::analysis::ForceFindingResult();
        task.hasSelfStressOptimizationResult = false;
        task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    }
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskSnapshot.id;
    job.jobKind = jobKind;
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("Equilibrium %1").arg(taskSnapshot.id)
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台平衡求解 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台平衡求解启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for iterations");
    job.xLabel = QStringLiteral("Iteration");
    job.yLabel = QStringLiteral("RMS residual");
    job.logScale = true;
    job.multiSeries = true;
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台平衡求解已启动：%1").arg(job.taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 workflowKey,
                 statusPrefix,
                 taskSnapshot,
                 workingModel,
                 options]() mutable {
        auto emitProgress =
            [window, globalStop, stopFlag, jobId](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                if (window != nullptr) {
                    QMetaObject::invokeMethod(window.data(),
                                              [window,
                                               jobId,
                                               statusText,
                                               summaryText,
                                               stepIndex,
                                               totalSteps,
                                               xValue,
                                               yValue,
                                               hasPoint,
                                               resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(jobId,
                                                                                           statusText,
                                                                                           summaryText,
                                                                                           stepIndex,
                                                                                           totalSteps,
                                                                                           xValue,
                                                                                           yValue,
                                                                                           hasPoint,
                                                                                           resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundDesignFormFindingResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        rawResult.workflowKey = workflowKey;
        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
            } else {
                emitProgress(QStringLiteral("后台平衡求解开始..."),
                             QStringLiteral("Solver queue: running"),
                             0,
                             0,
                             0.0,
                             0.0,
                             false,
                             false);
                rawResult = runBackgroundDesignFormFindingSolve(taskSnapshot,
                                                                workflowKey,
                                                                workingModel,
                                                                options,
                                                                emitProgress);
            }
        }

        auto result = std::make_shared<BackgroundDesignFormFindingResult>(std::move(rawResult));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result, workflowKey, statusPrefix]() {
                                          if (window == nullptr) {
                                              return;
                                          }
                                          BackgroundSolveJobUi* jobUi = nullptr;
                                          for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                                              if (candidate.jobId == jobId) {
                                                  jobUi = &candidate;
                                                  break;
                                              }
                                          }
                                          if (jobUi != nullptr) {
                                              jobUi->running = false;
                                              jobUi->stopped = result->stoppedByUser || stopFlag->load();
                                              jobUi->failed = !result->solveOk
                                                              || (!jobUi->stopped
                                                                  && result->formFindingResult.exitFlag <= 0);
                                          }

                                          gt::design::ParameterDesignState* writebackState = nullptr;
                                          if (workflowKey == QStringLiteral("topology")) {
                                              writebackState = &window->topologyDesignState_;
                                          } else if (workflowKey == QStringLiteral("shape")) {
                                              writebackState = &window->shapeDesignState_;
                                          } else {
                                              writebackState = &window->parameterDesignState_;
                                          }
                                          auto findTaskInState =
                                              [writebackState, result]() -> gt::design::ParameterDesignTask* {
                                              for (gt::design::ParameterDesignTask& candidate : writebackState->tasks) {
                                                  if (candidate.id == result->taskId) {
                                                      return &candidate;
                                                  }
                                              }
                                              return nullptr;
                                          };
                                          gt::design::ParameterDesignTask* completedTask = findTaskInState();
                                          if (completedTask == nullptr) {
                                              if (jobUi != nullptr) {
                                                  jobUi->failed = true;
                                                  jobUi->statusText = QStringLiteral("后台平衡求解完成，但任务已不存在");
                                                  jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                                              }
                                              window->updateBackgroundSolveStatusButton();
                                              return;
                                          }

                                          const double residualNorm =
                                              std::isfinite(result->residualNorm)
                                                  ? result->residualNorm
                                                  : gt::analysis::convergenceResidualRmsNorm(result->formFindingResult);
                                          if (!result->solveOk) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  result->errorMessage.isEmpty()
                                                      ? QStringLiteral("Solver failed.")
                                                      : result->errorMessage;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台平衡求解失败");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else if (result->stoppedByUser || stopFlag->load()
                                                     || result->formFindingResult.exitFlag == -2) {
                                              completedTask->runtimeStatus = QStringLiteral("pending");
                                              completedTask->runtimeMessage = QStringLiteral("Stopped by user");
                                              completedTask->hasFormFindingResult =
                                                  result->formFindingResult.solution.size() > 0;
                                              completedTask->formFindingResult = result->formFindingResult;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台平衡求解已停止");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else if (result->formFindingResult.exitFlag <= 0) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  QStringLiteral("Exit flag %1 | RMS residual %2")
                                                      .arg(result->formFindingResult.exitFlag)
                                                      .arg(residualNorm, 0, 'e', 3);
                                              if (!result->errorMessage.isEmpty()) {
                                                  completedTask->runtimeMessage += QStringLiteral(" | ") + result->errorMessage;
                                              }
                                              completedTask->runtimeMessage +=
                                                  solveNotesSummaryText(result->formFindingResult);
                                              completedTask->hasFormFindingResult =
                                                  result->formFindingResult.solution.size() > 0;
                                              completedTask->formFindingResult = result->formFindingResult;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台平衡求解未收敛");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else {
                                              window->setDesignedModel(result->designedModel,
                                                                       workflowKey,
                                                                       QStringLiteral("equilibrium"));
                                              completedTask = findTaskInState();
                                              if (completedTask != nullptr) {
                                                  completedTask->hasFormFindingResult = true;
                                                  completedTask->formFindingResult = result->formFindingResult;
                                                  completedTask->runtimeStatus = QStringLiteral("completed");
                                                  completedTask->runtimeMessage =
                                                      QStringLiteral("RMS residual %1 | baseline updated %2")
                                                          .arg(residualNorm, 0, 'e', 3)
                                                          .arg(result->baselineSummary.updatedCount);
                                                  if (!result->rebaseWarning.isEmpty()) {
                                                      completedTask->runtimeMessage +=
                                                          QStringLiteral(" | %1").arg(result->rebaseWarning);
                                                  }
                                                  completedTask->runtimeMessage +=
                                                      solveNotesSummaryText(result->formFindingResult);
                                              }
                                              const int stabilityIdx =
                                                  gt::design::findStepIndex(*writebackState,
                                                                            QStringLiteral("stability"));
                                              if (stabilityIdx >= 0) {
                                                  writebackState->tasks[stabilityIdx].runtimeStatus =
                                                      QStringLiteral("pending");
                                                  writebackState->tasks[stabilityIdx].runtimeMessage =
                                                      QStringLiteral("Ready to verify stability on the confirmed design model.");
                                              }
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台平衡求解完成");
                                                  jobUi->summaryText =
                                                      completedTask != nullptr
                                                          ? completedTask->runtimeMessage
                                                          : QStringLiteral("Completed.");
                                              }
                                          }

                                          if (window->solveMonitorDialog_ != nullptr
                                              && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                                              window->solveMonitorDialog_->setTaskRunning(false);
                                              if (jobUi != nullptr) {
                                                  window->solveMonitorDialog_->setStatusText(jobUi->statusText);
                                                  window->solveMonitorDialog_->setSummaryText(jobUi->summaryText);
                                              }
                                          }
                                          window->refreshTaskTreeView();
                                          window->refreshSceneModelBindings();
                                          window->markProjectDirty();
                                          window->updateBackgroundSolveStatusButton();
                                          const QString completedName =
                                              completedTask != nullptr ? completedTask->name : result->taskName;
                                          const QString completedMessage =
                                              completedTask != nullptr ? completedTask->runtimeMessage
                                                                      : QStringLiteral("Result writeback skipped.");
                                          window->setStatusOverrideText(
                                              completedTask != nullptr
                                                  && completedTask->runtimeStatus == QStringLiteral("completed")
                                                  ? QStringLiteral("%1 equilibrium completed | %2")
                                                        .arg(statusPrefix, completedMessage)
                                                  : QStringLiteral("后台平衡求解结束：%1 | %2")
                                                        .arg(completedName, completedMessage));
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();
    return true;
}

bool MainWindow::executeTopologyFormFindingTask(gt::design::ParameterDesignTask& task) {
    const int taskId = task.id;
    if (!hasDesignedModelForWorkflow(QStringLiteral("topology"))) {
        QMessageBox::information(this,
                                 QStringLiteral("Topology-Based Design"),
                                 QStringLiteral("Run topology finding first so there is a design model to confirm."));
        return false;
    }

    gt::model::GuiModel workingModel = designedModel_;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::analysis::FormFindingOptions options = task.formFindingOptions;
    applyTopSolverAdvancedOverrides(&options);
    options.considerLoads = !options.activeLoadGroupIds.empty();
    options.considerSelfWeight = false;

    beginSolveMonitorSession(QStringLiteral("Topology-Based Design"),
                             QStringLiteral("Initializing equilibrium confirmation"),
                             QStringLiteral("Summary: waiting for iterations"),
                             QStringLiteral("Iteration"),
                             QStringLiteral("RMS residual"),
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();

    auto monitorThrottle = std::make_shared<MonitorUpdateThrottle>();
    const QString monitorSolverAlgorithm = options.solverAlgorithm;
    auto activeHomotopyValue = std::make_shared<double>(std::numeric_limits<double>::quiet_NaN());
    options.iterationCallback = [monitor,
                                 monitorThrottle,
                                 monitorSolverAlgorithm,
                                 activeHomotopyValue](const gt::analysis::FormFindingIteration& iteration) {
        if (monitor != nullptr) {
            appendFormFindingMonitorPoint(monitor,
                                          iteration,
                                          monitorSolverAlgorithm,
                                          activeHomotopyValue.get());
            if (monitorThrottle->shouldUpdate(iteration.iteration)) {
                monitor->setStatusText(QStringLiteral("Iteration %1").arg(iteration.iteration));
                monitor->setSummaryText(formFindingIterationSummaryText(iteration, monitorSolverAlgorithm));
                QCoreApplication::processEvents();
            }
        }
        return monitor != nullptr && monitor->stopRequested();
    };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::FormFindingResult result;
    try {
        result = gt::analysis::FormFindingService::run(workingModel, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown solver failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    if (!solveOk) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("Solver failed.") : solverError;
        finishSolveMonitorSession(QStringLiteral("Equilibrium confirmation failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Topology-Based Design"),
                              QStringLiteral("Equilibrium confirmation failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const double residualNorm = gt::analysis::convergenceResidualRmsNorm(result);
    if (result.exitFlag == -2) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        task.hasFormFindingResult = result.solution.size() > 0;
        task.formFindingResult = result;
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Topology-based equilibrium confirmation stopped by user."));
        refreshTaskTreeView();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("Topology-based equilibrium confirmation stopped by user."));
        return false;
    }
    if (result.exitFlag <= 0) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = QStringLiteral("Exit flag %1 | RMS residual %2")
                                  .arg(result.exitFlag)
                                  .arg(residualNorm, 0, 'e', 3);
        task.hasFormFindingResult = result.solution.size() > 0;
        task.formFindingResult = result;
        finishSolveMonitorSession(QStringLiteral("Equilibrium confirmation did not converge"),
                                  QStringLiteral("Exit flag %1 | RMS residual %2")
                                      .arg(result.exitFlag)
                                      .arg(residualNorm, 0, 'e', 3));
        refreshTaskTreeView();
        markProjectDirty();
        QMessageBox::warning(this,
                             QStringLiteral("Topology-Based Design"),
                             QStringLiteral("Equilibrium confirmation did not converge.\n%1").arg(task.runtimeMessage));
        return false;
    }

    QString applyError;
    if (!gt::model::FormFindingResultApplier::apply(workingModel, result, &applyError)) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = applyError.isEmpty() ? QStringLiteral("Failed to apply solve result.") : applyError;
        finishSolveMonitorSession(QStringLiteral("Applying result failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Topology-Based Design"),
                              QStringLiteral("Applying the equilibrium result failed: %1").arg(task.runtimeMessage));
        return false;
    }

    gt::model::DesignBaselineSummary baselineSummary;
    QString baselineError;
    if (monitor != nullptr) {
        monitor->setStatusText(QStringLiteral("Building design baseline"));
        monitor->setSummaryText(QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3));
        QCoreApplication::processEvents();
    }
    if (!gt::model::DesignBaselineService::applyType1Baseline(workingModel, &baselineSummary, &baselineError)) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = baselineError.isEmpty() ? QStringLiteral("Failed to build the design baseline.") : baselineError;
        finishSolveMonitorSession(QStringLiteral("Updating design baseline failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Topology-Based Design"),
                              QStringLiteral("Updating the design baseline failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const QString rebaseWarning =
        rebuildFormFindingResultForCurrentModel(&workingModel,
                                                options,
                                                &result);
    setDesignedModel(workingModel, QStringLiteral("topology"), QStringLiteral("equilibrium"));
    gt::design::ParameterDesignTask* mutableTask = findParameterDesignTask(taskId);
    if (mutableTask == nullptr) {
        finishSolveMonitorSession(QStringLiteral("Topology-based equilibrium confirmed"),
                                  QStringLiteral("Completed, but task state was refreshed before result writeback."));
        return false;
    }
    mutableTask->hasFormFindingResult = true;
    mutableTask->formFindingResult = result;
    mutableTask->runtimeStatus = QStringLiteral("completed");
    mutableTask->runtimeMessage = QStringLiteral("RMS residual %1 | baseline updated %2")
                                      .arg(residualNorm, 0, 'e', 3)
                                      .arg(baselineSummary.updatedCount);
    if (!rebaseWarning.isEmpty()) {
        mutableTask->runtimeMessage += QStringLiteral(" | %1").arg(rebaseWarning);
    }
    mutableTask->runtimeMessage += solveNotesSummaryText(result);
    finishSolveMonitorSession(QStringLiteral("Topology-based equilibrium confirmed"),
                              mutableTask->runtimeMessage);

    const int stabilityIdx = gt::design::findStepIndex(topologyDesignState_, QStringLiteral("stability"));
    if (stabilityIdx >= 0) {
        topologyDesignState_.tasks[stabilityIdx].runtimeStatus = QStringLiteral("pending");
        topologyDesignState_.tasks[stabilityIdx].runtimeMessage =
            QStringLiteral("Ready to verify stability on the confirmed design model.");
    }

    refreshTaskTreeView();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Topology-based equilibrium confirmed | RMS residual %1")
                              .arg(residualNorm, 0, 'e', 3));
    return true;
}

bool MainWindow::executeTopologyStabilityTask(gt::design::ParameterDesignTask& task) {
    return executeDesignStabilityTask(task,
                                      QStringLiteral("topology"),
                                      topologyDesignState_,
                                      QStringLiteral("拓扑流程稳定性分析"),
                                  QStringLiteral("Parameter-based design stopped before form-finding."));
}

bool MainWindow::startBackgroundDesignStabilityTask(gt::design::ParameterDesignTask& task,
                                                    const QString& workflowKey,
                                                    gt::design::ParameterDesignState& designState,
                                                    const QString& monitorTitle,
                                                    const QString& statusPrefix) {
    const QString jobKind = QStringLiteral("design_stability_%1").arg(workflowKey);
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == jobKind && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该稳定性分析任务已经在后台运行中。"));
            return false;
        }
    }

    const int taskId = task.id;
    if (!hasDesignedModelForWorkflow(workflowKey)) {
        QMessageBox::information(this,
                                 monitorTitle,
                                 QCoreApplication::translate("CGCS", "请先完成平衡求解，再进行稳定性分析。"));
        return false;
    }

    const int equilibriumIdx = gt::design::findStepIndex(designState, QStringLiteral("equilibrium"));
    if (equilibriumIdx < 0 || !designState.tasks[equilibriumIdx].hasFormFindingResult) {
        QMessageBox::information(this,
                                 monitorTitle,
                                 QCoreApplication::translate("CGCS", "稳定性分析需要先得到已完成的平衡结果。"));
        return false;
    }
    const gt::analysis::FormFindingResult equilibriumResult =
        designState.tasks[equilibriumIdx].formFindingResult;
    gt::analysis::StabilityAnalysisOptions stabilityOptions = task.stabilityOptions;
    const gt::model::GuiModel stabilityModel = designedModel_;
    gt::design::ParameterDesignTask taskSnapshot = task;

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台运行中...");
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskId;
    job.jobKind = jobKind;
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("Stability %1").arg(taskSnapshot.id)
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台稳定性分析 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台稳定性分析启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for stability analysis");
    job.xLabel = QStringLiteral("Mode");
    job.yLabel = QStringLiteral("Eigenvalue");
    job.logScale = false;
    job.multiSeries = false;
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台稳定性分析已启动：%1").arg(job.taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 workflowKey,
                 statusPrefix,
                 taskSnapshot,
                 equilibriumResult,
                 stabilityModel,
                 stabilityOptions]() mutable {
        auto emitProgress =
            [window, globalStop, stopFlag, jobId](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                if (window != nullptr) {
                    QMetaObject::invokeMethod(window.data(),
                                              [window,
                                               jobId,
                                               statusText,
                                               summaryText,
                                               stepIndex,
                                               totalSteps,
                                               xValue,
                                               yValue,
                                               hasPoint,
                                               resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(jobId,
                                                                                           statusText,
                                                                                           summaryText,
                                                                                           stepIndex,
                                                                                           totalSteps,
                                                                                           xValue,
                                                                                           yValue,
                                                                                           hasPoint,
                                                                                           resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundStabilitySolveResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
            } else {
                emitProgress(QStringLiteral("后台稳定性分析开始..."),
                             QStringLiteral("Solver queue: running"),
                             0,
                             0,
                             0.0,
                             0.0,
                             false,
                             false);
                rawResult = runBackgroundStabilitySolve(taskSnapshot,
                                                        equilibriumResult,
                                                        stabilityModel,
                                                        stabilityOptions,
                                                        emitProgress);
            }
        }

        auto result = std::make_shared<BackgroundStabilitySolveResult>(std::move(rawResult));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result, workflowKey, statusPrefix]() {
                                          if (window == nullptr) {
                                              return;
                                          }
                                          BackgroundSolveJobUi* jobUi = nullptr;
                                          for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                                              if (candidate.jobId == jobId) {
                                                  jobUi = &candidate;
                                                  break;
                                              }
                                          }
                                          if (jobUi != nullptr) {
                                              jobUi->running = false;
                                              jobUi->stopped = result->stoppedByUser || stopFlag->load();
                                              jobUi->failed = !result->solveOk && !jobUi->stopped;
                                          }

                                          gt::design::ParameterDesignState* writebackState = nullptr;
                                          if (workflowKey == QStringLiteral("topology")) {
                                              writebackState = &window->topologyDesignState_;
                                          } else if (workflowKey == QStringLiteral("shape")) {
                                              writebackState = &window->shapeDesignState_;
                                          } else {
                                              writebackState = &window->parameterDesignState_;
                                          }
                                          gt::design::ParameterDesignTask* completedTask = nullptr;
                                          for (gt::design::ParameterDesignTask& candidate : writebackState->tasks) {
                                              if (candidate.id == result->taskId) {
                                                  completedTask = &candidate;
                                                  break;
                                              }
                                          }
                                          if (completedTask == nullptr) {
                                              if (jobUi != nullptr) {
                                                  jobUi->failed = true;
                                                  jobUi->statusText = QStringLiteral("后台稳定性分析完成，但任务已不存在");
                                                  jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                                              }
                                              window->updateBackgroundSolveStatusButton();
                                              return;
                                          }

                                          if (result->stoppedByUser || stopFlag->load()) {
                                              completedTask->runtimeStatus = QStringLiteral("pending");
                                              completedTask->runtimeMessage = QStringLiteral("用户已停止");
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台稳定性分析已停止");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else if (!result->solveOk) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  result->errorMessage.isEmpty()
                                                      ? QStringLiteral("稳定性分析失败。")
                                                      : result->errorMessage;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台稳定性分析失败");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else {
                                              completedTask->hasStabilityResult = true;
                                              completedTask->stabilityResult = result->stabilityResult;
                                              completedTask->runtimeStatus = QStringLiteral("completed");
                                              completedTask->runtimeMessage =
                                                  QStringLiteral("Min eig %1 | nullity %2 | %3 | %4")
                                                      .arg(result->stabilityResult.minStabilityEigenvalue, 0, 'e', 3)
                                                      .arg(result->stabilityResult.nullity)
                                                      .arg(result->stabilityResult.classification)
                                                      .arg(result->stabilityResult.eigenSolverUsed);
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台稳定性分析完成");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          }

                                          if (window->solveMonitorDialog_ != nullptr
                                              && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                                              window->solveMonitorDialog_->setTaskRunning(false);
                                              if (jobUi != nullptr) {
                                                  window->solveMonitorDialog_->setStatusText(jobUi->statusText);
                                                  window->solveMonitorDialog_->setSummaryText(jobUi->summaryText);
                                              }
                                          }
                                          window->refreshTaskTreeView();
                                          window->refreshSceneModelBindings();
                                          window->markProjectDirty();
                                          window->updateBackgroundSolveStatusButton();
                                          window->setStatusOverrideText(
                                              completedTask->runtimeStatus == QStringLiteral("completed")
                                                  ? QStringLiteral("%1 stability completed | %2")
                                                        .arg(statusPrefix, completedTask->runtimeMessage)
                                                  : QStringLiteral("%1 stability ended | %2")
                                                        .arg(statusPrefix, completedTask->runtimeMessage));
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();
    return true;
}

bool MainWindow::executeDesignStabilityTask(gt::design::ParameterDesignTask& task,
                                            const QString& workflowKey,
                                            gt::design::ParameterDesignState& designState,
                                            const QString& monitorTitle,
                                            const QString& statusPrefix) {
    const int taskId = task.id;
    if (!hasDesignedModelForWorkflow(workflowKey)) {
        QMessageBox::information(this,
                                 monitorTitle,
                                 QCoreApplication::translate("CGCS", "请先完成平衡求解，再进行稳定性分析。"));
        return false;
    }

    const int equilibriumIdx = gt::design::findStepIndex(designState, QStringLiteral("equilibrium"));
    if (equilibriumIdx < 0 || !designState.tasks[equilibriumIdx].hasFormFindingResult) {
        QMessageBox::information(this,
                                 monitorTitle,
                                 QCoreApplication::translate("CGCS", "稳定性分析需要先得到已完成的平衡结果。"));
        return false;
    }
    const gt::analysis::FormFindingResult equilibriumResult =
        designState.tasks[equilibriumIdx].formFindingResult;
    gt::analysis::StabilityAnalysisOptions stabilityOptions = task.stabilityOptions;
    const gt::model::GuiModel stabilityModel = designedModel_;

    task.runtimeStatus = QStringLiteral("running");
        task.runtimeMessage = QStringLiteral("Stopped by user");
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::design::ParameterDesignTask* mutableTask = findParameterDesignTask(taskId);
    if (mutableTask == nullptr) {
        return false;
    }

    solveStopRequested_.store(false);
    solveInProgress_ = true;
    QProgressDialog progress(QStringLiteral("正在准备稳定性分析..."),
                              QStringLiteral("Parameter-Based Design"),
                             0,
                             100,
                             this);
    progress.setWindowTitle(monitorTitle);
    progress.setWindowModality(Qt::ApplicationModal);
    progress.setMinimumDuration(0);
    progress.setAutoClose(false);
    progress.setAutoReset(false);
    progress.setValue(0);
    progress.show();
    QCoreApplication::processEvents();
    auto closeStabilityProgress = [&]() {
        progress.close();
        solveInProgress_ = false;
        solveStopRequested_.store(false);
        QCoreApplication::processEvents();
    };
    stabilityOptions.progressCallback =
        [this, &progress](const gt::analysis::StabilityAnalysisProgress& snapshot) {
            const QString stageLabel = stabilityProgressStageLabel(snapshot.stageKey);
            progress.setLabelText(QCoreApplication::translate("CGCS", "%1\n阶段: %2 | 进度: %3 / %4")
                                      .arg(snapshot.message, stageLabel)
                                      .arg(snapshot.step)
                                      .arg(snapshot.totalSteps));
            progress.setValue(std::clamp(static_cast<int>(std::round(snapshot.progress * 100.0)), 0, 100));
            QCoreApplication::processEvents();
            const bool stopRequested = solveStopRequested_.load() || progress.wasCanceled();
            if (stopRequested) {
                solveStopRequested_.store(true);
            }
            return stopRequested;
        };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::StabilityAnalysisResult result;
    try {
        const gt::analysis::SolverTables stabilityTables =
            gt::analysis::FormFindingModelBuilder::build(stabilityModel,
                                                         gt::analysis::FormFindingOptions());
        const gt::math::Vector rebasedState =
            rebaseFormFindingStateToCurrentTables(equilibriumResult, stabilityTables);
        result = gt::analysis::StabilityAnalysisService::analyze(stabilityTables,
                                                                 rebasedState,
                                                                 stabilityOptions);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("未知稳定性分析错误。");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    const bool canceledByUser = solveStopRequested_.load() || progress.wasCanceled();
    if (canceledByUser) {
        mutableTask = findParameterDesignTask(taskId);
        if (mutableTask != nullptr) {
            mutableTask->runtimeStatus = QStringLiteral("pending");
            mutableTask->runtimeMessage = QStringLiteral("用户已停止");
        }
        closeStabilityProgress();
        refreshTaskTreeView();
        setStatusOverrideText(QCoreApplication::translate("CGCS", "%1稳定性分析已停止。").arg(statusPrefix));
        return false;
    }

    if (!solveOk) {
        mutableTask = findParameterDesignTask(taskId);
        const QString failureMessage =
            solverError.isEmpty() ? QStringLiteral("稳定性分析失败。") : solverError;
        if (mutableTask != nullptr) {
            mutableTask->runtimeStatus = QStringLiteral("failed");
            mutableTask->runtimeMessage = failureMessage;
        }
        closeStabilityProgress();
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              monitorTitle,
                              QCoreApplication::translate("CGCS", "稳定性分析失败: %1").arg(failureMessage));
        return false;
    }

    mutableTask = findParameterDesignTask(taskId);
    if (mutableTask == nullptr) {
        closeStabilityProgress();
        return false;
    }
    mutableTask->hasStabilityResult = true;
    mutableTask->stabilityResult = result;
    mutableTask->runtimeStatus = QStringLiteral("completed");
    mutableTask->runtimeMessage = QStringLiteral("Min eig %1 | nullity %2 | %3 | %4")
                                      .arg(result.minStabilityEigenvalue, 0, 'e', 3)
                                      .arg(result.nullity)
                                      .arg(result.classification)
                                      .arg(result.eigenSolverUsed);

    mutableTask = findParameterDesignTask(taskId);
    const QString finalMessage =
        mutableTask != nullptr ? mutableTask->runtimeMessage : QStringLiteral("稳定性分析完成。");
    progress.setValue(100);
    progress.setLabelText(finalMessage);
    QCoreApplication::processEvents();
    closeStabilityProgress();
    refreshTaskTreeView();
    refreshSceneModelBindings();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Parameter-based design completed | RMS residual %1")
                              .arg(statusPrefix)
                              .arg(finalMessage));
    return true;
}

void MainWindow::handleClearDesignState() {
    if (currentWorkspaceTab_ != DesignTab) {
        return;
    }

    const gt::design::ParameterDesignState& designState = currentDesignState();
    if (!hasDesignedModelForWorkflow(currentDesignWorkflowKey())
        && std::none_of(designState.tasks.begin(),
                        designState.tasks.end(),
                        [](const gt::design::ParameterDesignTask& task) {
                            return gt::design::normalizedTaskStatus(task.runtimeStatus) != QStringLiteral("pending");
                        })) {
        return;
    }

    QString message =
        currentDesignMode_ == TopologyMode
                                          ? QStringLiteral("Initial Lagrange estimation failed.")
        : currentDesignMode_ == ShapeMode
                                          ? QStringLiteral("Initial Lagrange estimation failed.")
            : QStringLiteral("清空当前基于参数的设计结果，并重置相关任务状态？");
    if (hasAnyAnalysisResultData()) {
        message += QStringLiteral("\n\n该操作会同时清除已有分析结果。");
    }
    const QMessageBox::StandardButton choice =
        QMessageBox::question(this,
                                 QStringLiteral("Shape-Based Design"),
                              message,
                              QMessageBox::Yes | QMessageBox::No,
                              QMessageBox::No);
    if (choice != QMessageBox::Yes) {
        return;
    }

    if (!confirmAndPrepareDesignMutation(QStringLiteral("清空设计"), true)) {
        return;
    }

    if (currentDesignMode_ == TopologyMode) {
        resetTopologyDesignState();
    } else if (currentDesignMode_ == ShapeMode) {
        resetShapeDesignState();
    } else {
        resetParameterDesignState();
    }
    if (currentDesignTreeMode_ == DesignedModelMode) {
        currentDesignTreeMode_ = DesignTaskMode;
    }
    refreshTaskTreeView();
    updateDesignTreeUi();
    refreshSceneModelBindings();
    markProjectDirty();
}

void MainWindow::handleApplyDesignedModel() {
    if (!hasAvailableDesignedModel()) {
        QMessageBox::information(this,
                                 QStringLiteral("Apply Designed Model"),
                                 currentDesignMode_ == TopologyMode
                                          ? QStringLiteral("Initial Lagrange estimation failed.")
                                 : currentDesignMode_ == ShapeMode
                                          ? QStringLiteral("Initial Lagrange estimation failed.")
                                     : QStringLiteral("Run parameter-based design first so there is a designed model to apply."));
        return;
    }

    const QMessageBox::StandardButton choice =
        QMessageBox::question(this,
                                  QStringLiteral("Shape-Based Design"),
                                  QStringLiteral("Shape-Based Design"),
                              QMessageBox::Yes | QMessageBox::No,
                              QMessageBox::No);
    if (choice != QMessageBox::Yes) {
        return;
    }

    applyDesignedModelToModelling();
}

bool MainWindow::applyDesignedModelToModelling() {
    if (!hasAvailableDesignedModel()
        || !confirmAndPrepareModellingMutation(QStringLiteral("应用设计模型"), true)) {
        return false;
    }
    guiModel_ = designedModel_;
    ++modellingModelVersion_;
    refreshSceneModelBindings();
    clearViewportSelection();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Applied the designed model back to the modelling workspace."));
    return true;
}

bool MainWindow::executeParameterInitialLagrangeTask(gt::design::ParameterDesignTask& task) {
    const int taskId = task.id;
    gt::model::GuiModel workingModel = guiModel_;

    if (gt::design::ParameterDesignTask* runningTask = findParameterDesignTask(taskId)) {
        runningTask->runtimeStatus = QStringLiteral("running");
        runningTask->runtimeMessage = QStringLiteral("Estimating from current equilibrium matrix...");
        runningTask->hasInitialLagrangeResult = false;
        runningTask->initialLagrangeState = gt::math::Vector::Zero(0);
        runningTask->initialLagrangeMultipliers = gt::math::Vector::Zero(0);
        runningTask->initialLagrangeConstraintRank = 0;
        runningTask->initialLagrangeConstraintCount = 0;
        runningTask->initialLagrangeRelativeResidual = 0.0;
        runningTask->initialLagrangeNorm = 0.0;
    } else {
        return false;
    }
    refreshTaskTreeView();
    if (QTreeWidgetItem* taskItem = findDesignTaskTreeItem(taskTree_, taskId)) {
        taskTree_->setCurrentItem(taskItem);
    }
    updateSelectionStatusText();

    gt::design::ParameterDesignTask* equilibriumTask = nullptr;
    const int equilibriumIdx =
        gt::design::findStepIndex(parameterDesignState_, QStringLiteral("equilibrium"));
    if (equilibriumIdx >= 0) {
        equilibriumTask = &parameterDesignState_.tasks[equilibriumIdx];
    }

    gt::analysis::FormFindingOptions options =
        equilibriumTask != nullptr ? equilibriumTask->formFindingOptions
                                   : gt::design::defaultFormFindingOptions();
    applyTopSolverAdvancedOverrides(&options);
    const double singularTolerance =
        equilibriumTask != nullptr ? equilibriumTask->forceFindingOptions.singularTolerance
                                   : (findParameterDesignTask(taskId) != nullptr
                                          ? findParameterDesignTask(taskId)->forceFindingOptions.singularTolerance
                                          : gt::analysis::ForceFindingOptions().singularTolerance);
    options.considerLoads = !options.activeLoadGroupIds.empty();
    options.considerSelfWeight = false;
    options.estimateInitialLagrangeMultipliers = false;
    options.initialGuess = gt::math::Vector::Zero(0);
    options.iterationCallback = nullptr;

    beginSolveMonitorSession(QStringLiteral("Initial Lagrange Multipliers"),
                             QStringLiteral("Estimating initial multipliers"),
                             QStringLiteral("Solving least-squares system C lambda = p - A t"),
                             QStringLiteral("Step"),
                             QStringLiteral("Relative residual"),
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();
    if (monitor != nullptr) {
        monitor->appendPoint(0.0, 1.0);
        QCoreApplication::processEvents();
    }

    QApplication::setOverrideCursor(Qt::WaitCursor);
    gt::analysis::InitialLagrangeEstimateResult estimate;
    QString estimateError;
    bool estimateOk = true;
    try {
        gt::analysis::InitialLagrangeEstimateOptions estimateOptions;
        estimateOptions.singularTolerance = singularTolerance;
        estimate = gt::analysis::InitialLagrangeEstimator::estimate(workingModel,
                                                                    options,
                                                                    estimateOptions);
        estimateOk = estimate.success;
        if (!estimateOk) {
            estimateError = estimate.message;
        }
    } catch (const std::exception& ex) {
        estimateError = decodeExceptionText(ex.what());
        estimateOk = false;
    } catch (...) {
        estimateError = QStringLiteral("Unknown initial Lagrange estimation failure.");
        estimateOk = false;
    }
    QApplication::restoreOverrideCursor();

    if (!estimateOk) {
        gt::design::ParameterDesignTask* failedTask = findParameterDesignTask(taskId);
        if (failedTask == nullptr) {
            finishSolveMonitorSession(QStringLiteral("Initial Lagrange estimation failed"),
                                      estimateError.isEmpty()
                                  ? QStringLiteral("Driven Simulation")
                                          : estimateError);
            return false;
        }
        failedTask->runtimeStatus = QStringLiteral("failed");
        failedTask->runtimeMessage =
            estimateError.isEmpty() ? QStringLiteral("Initial Lagrange estimation failed.") : estimateError;
        finishSolveMonitorSession(QStringLiteral("Initial Lagrange estimation failed"), failedTask->runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Initial Lagrange Multipliers"),
                              QStringLiteral("Initial Lagrange estimation failed: %1").arg(failedTask->runtimeMessage));
        return false;
    }

    gt::design::ParameterDesignTask* completedTask = findParameterDesignTask(taskId);
    if (completedTask == nullptr) {
        finishSolveMonitorSession(QStringLiteral("Initial Lagrange estimation completed"),
                                  QStringLiteral("Completed, but task state was refreshed before result writeback."));
        return false;
    }

    completedTask->runtimeStatus = QStringLiteral("completed");
    completedTask->runtimeMessage =
        QStringLiteral("Estimated | rank %1/%2 | rel residual %3 | lambda norm %4")
            .arg(estimate.constraintRank)
            .arg(estimate.constraintNumber)
            .arg(estimate.relativeResidual, 0, 'e', 3)
            .arg(estimate.lambdaNorm, 0, 'e', 3);
    completedTask->hasInitialLagrangeResult = true;
    completedTask->initialLagrangeState = estimate.initialState;
    completedTask->initialLagrangeMultipliers = estimate.lambda;
    completedTask->initialLagrangeConstraintRank = estimate.constraintRank;
    completedTask->initialLagrangeConstraintCount = estimate.constraintNumber;
    completedTask->initialLagrangeRelativeResidual = estimate.relativeResidual;
    completedTask->initialLagrangeNorm = estimate.lambdaNorm;

    if (monitor != nullptr) {
        monitor->appendPoint(1.0, std::max(estimate.relativeResidual, 1.0e-16));
    }
    finishSolveMonitorSession(QStringLiteral("Initial Lagrange estimation completed"),
                              completedTask->runtimeMessage);
    refreshTaskTreeView();
    if (QTreeWidgetItem* taskItem = findDesignTaskTreeItem(taskTree_, taskId)) {
        taskTree_->setCurrentItem(taskItem);
    }
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Initial Lagrange multipliers estimated | rel residual %1")
                              .arg(estimate.relativeResidual, 0, 'e', 3));
    return true;
}

bool MainWindow::executeParameterFormFindingTask(gt::design::ParameterDesignTask& task) {
    const int taskId = task.id;
    gt::model::GuiModel workingModel = guiModel_;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasForceFindingResult = false;
    task.forceFindingResult = gt::analysis::ForceFindingResult();
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::analysis::FormFindingOptions options = task.formFindingOptions;
    applyTopSolverAdvancedOverrides(&options);
    options.considerLoads = !options.activeLoadGroupIds.empty();
    options.considerSelfWeight = false;

    beginSolveMonitorSession(QStringLiteral("Parameter-Based Design"),
                             QStringLiteral("Initializing solver"),
                             QStringLiteral("Summary: waiting for form-finding iterations"),
                             QStringLiteral("Iteration"),
                             QStringLiteral("RMS residual"),
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();

    auto monitorThrottle = std::make_shared<MonitorUpdateThrottle>();
    const QString monitorSolverAlgorithm = options.solverAlgorithm;
    auto activeHomotopyValue = std::make_shared<double>(std::numeric_limits<double>::quiet_NaN());
    options.iterationCallback = [monitor,
                                 monitorThrottle,
                                 monitorSolverAlgorithm,
                                 activeHomotopyValue](const gt::analysis::FormFindingIteration& iteration) {
        if (monitor != nullptr) {
            appendFormFindingMonitorPoint(monitor,
                                          iteration,
                                          monitorSolverAlgorithm,
                                          activeHomotopyValue.get());
            if (monitorThrottle->shouldUpdate(iteration.iteration)) {
                monitor->setStatusText(QStringLiteral("Iteration %1").arg(iteration.iteration));
                monitor->setSummaryText(formFindingIterationSummaryText(iteration, monitorSolverAlgorithm));
                QCoreApplication::processEvents();
            }
        }
        return monitor != nullptr && monitor->stopRequested();
    };
    if (monitor != nullptr && monitor->stopRequested()) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Parameter-based design stopped before form-finding."));
        refreshTaskTreeView();
        setStatusOverrideText(QStringLiteral("Parameter-based design stopped by user."));
        return false;
    }

    gt::design::ParameterDesignTask* initialLagrangeTask = nullptr;
    const int initialLagrangeIdx =
        gt::design::findStepIndex(parameterDesignState_, QStringLiteral("initiallagrange"));
    if (initialLagrangeIdx >= 0) {
        initialLagrangeTask = &parameterDesignState_.tasks[initialLagrangeIdx];
    }

    options.estimateInitialLagrangeMultipliers = false;
    if (initialLagrangeTask != nullptr
        && initialLagrangeTask->hasInitialLagrangeResult
        && initialLagrangeTask->initialLagrangeState.size() > 0) {
        options.initialGuess = initialLagrangeTask->initialLagrangeState;
        if (monitor != nullptr) {
            monitor->setStatusText(QStringLiteral("Using estimated initial Lagrange multipliers"));
            monitor->setSummaryText(QStringLiteral("Initial lambda rank %1/%2 | rel residual %3")
                                        .arg(initialLagrangeTask->initialLagrangeConstraintRank)
                                        .arg(initialLagrangeTask->initialLagrangeConstraintCount)
                                        .arg(initialLagrangeTask->initialLagrangeRelativeResidual, 0, 'e', 3));
            QCoreApplication::processEvents();
        }
    } else {
        options.initialGuess = gt::math::Vector::Zero(0);
        // Keep the same restart behavior as the background design solve.
        if (initialLagrangeTask != nullptr) {
            initialLagrangeTask->runtimeStatus = QStringLiteral("skipped");
            initialLagrangeTask->runtimeMessage =
                QStringLiteral("初值：优先使用兼容的已保存求解状态，否则使用几何初值。");
            initialLagrangeTask->hasInitialLagrangeResult = false;
            initialLagrangeTask->initialLagrangeState = gt::math::Vector::Zero(0);
            initialLagrangeTask->initialLagrangeMultipliers = gt::math::Vector::Zero(0);
            initialLagrangeTask->initialLagrangeConstraintRank = 0;
            initialLagrangeTask->initialLagrangeConstraintCount = 0;
            initialLagrangeTask->initialLagrangeRelativeResidual = 0.0;
            initialLagrangeTask->initialLagrangeNorm = 0.0;
            refreshTaskTreeView();
        }
        if (monitor != nullptr) {
            monitor->setStatusText(QCoreApplication::translate("CGCS", "使用当前模型初值"));
            monitor->setSummaryText(QStringLiteral("初值：已保存状态优先，几何初值兜底"));
            QCoreApplication::processEvents();
        }
    }

    QApplication::setOverrideCursor(Qt::WaitCursor);
    gt::analysis::FormFindingResult result;
    QString solverError;
    bool solveOk = true;
    try {
        result = gt::analysis::FormFindingService::run(workingModel, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown solver failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    if (!solveOk) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("Solver failed.") : solverError;
        finishSolveMonitorSession(QStringLiteral("Form-finding failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Parameter-Based Design"),
                              QStringLiteral("Form-finding failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const double residualNorm = gt::analysis::convergenceResidualRmsNorm(result);
    if (result.exitFlag == -2) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        task.hasFormFindingResult = result.solution.size() > 0;
        task.formFindingResult = result;
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Parameter-based design stopped by user."));
        refreshTaskTreeView();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("Parameter-based design stopped by user."));
        return false;
    }
    if (result.exitFlag <= 0) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = QStringLiteral("Exit flag %1 | RMS residual %2")
                                  .arg(result.exitFlag)
                                  .arg(residualNorm, 0, 'e', 3);
        task.hasFormFindingResult = result.solution.size() > 0;
        task.formFindingResult = result;
        finishSolveMonitorSession(QStringLiteral("Form-finding did not converge"),
                                  QStringLiteral("Exit flag %1 | RMS residual %2")
                                      .arg(result.exitFlag)
                                      .arg(residualNorm, 0, 'e', 3));
        refreshTaskTreeView();
        markProjectDirty();
        QMessageBox::warning(this,
                             QStringLiteral("Parameter-Based Design"),
                             QStringLiteral("Form-finding did not converge.\n%1").arg(task.runtimeMessage));
        return false;
    }

    QString applyError;
    if (!gt::model::FormFindingResultApplier::apply(workingModel, result, &applyError)) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = applyError.isEmpty() ? QStringLiteral("Failed to apply solve result.") : applyError;
        finishSolveMonitorSession(QStringLiteral("Applying result failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Parameter-Based Design"),
                              QStringLiteral("Applying the form-finding result failed: %1").arg(task.runtimeMessage));
        return false;
    }

    gt::model::DesignBaselineSummary baselineSummary;
    QString baselineError;
    if (monitor != nullptr) {
        monitor->setStatusText(QStringLiteral("Building design baseline"));
        monitor->setSummaryText(QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3));
        QCoreApplication::processEvents();
    }
    if (!gt::model::DesignBaselineService::applyType1Baseline(workingModel, &baselineSummary, &baselineError)) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = baselineError.isEmpty() ? QStringLiteral("Failed to build the design baseline.") : baselineError;
        finishSolveMonitorSession(QStringLiteral("Design baseline failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Parameter-Based Design"),
                              QStringLiteral("Creating the design baseline failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const QString rebaseWarning =
        rebuildFormFindingResultForCurrentModel(&workingModel,
                                                options,
                                                &result);

    setDesignedModel(workingModel, QStringLiteral("parameter"), QStringLiteral("equilibrium"));
    gt::design::ParameterDesignTask* mutableTask = findParameterDesignTask(taskId);
    if (mutableTask == nullptr) {
        finishSolveMonitorSession(QStringLiteral("Parameter-based design completed"),
                                  QStringLiteral("Completed, but task state was refreshed before result writeback."));
        return false;
    }
    mutableTask->runtimeStatus = QStringLiteral("completed");
    mutableTask->runtimeMessage = QStringLiteral("RMS residual %1 | baseline updated %2")
                                      .arg(residualNorm, 0, 'e', 3)
                                      .arg(baselineSummary.updatedCount);
    if (!rebaseWarning.isEmpty()) {
        mutableTask->runtimeMessage += QStringLiteral(" | %1").arg(rebaseWarning);
    }
    mutableTask->runtimeMessage += solveNotesSummaryText(result);
    mutableTask->hasFormFindingResult = true;
    mutableTask->formFindingResult = result;
    finishSolveMonitorSession(QStringLiteral("Parameter-based design completed"),
                              mutableTask->runtimeMessage);

    const int stabilityIdx = gt::design::findStepIndex(parameterDesignState_, QStringLiteral("stability"));
    if (stabilityIdx >= 0) {
        parameterDesignState_.tasks[stabilityIdx].runtimeStatus = QStringLiteral("pending");
        parameterDesignState_.tasks[stabilityIdx].runtimeMessage =
            QStringLiteral("Ready to verify stability on the designed model.");
    }

    refreshTaskTreeView();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Parameter-based design completed | RMS residual %1")
                              .arg(residualNorm, 0, 'e', 3));
    return true;
}

bool MainWindow::executeShapeForceOptimizationTask(gt::design::ParameterDesignTask& task) {
    const int sourceTaskIdx = gt::design::findStepIndex(shapeDesignState_, QStringLiteral("selfstress"));
    if (sourceTaskIdx < 0 || !shapeDesignState_.tasks[sourceTaskIdx].hasForceFindingResult) {
        QMessageBox::information(this,
                                 QStringLiteral("Shape-Based Design"),
                                 QStringLiteral("Run the self-stress step first, then optimize the force distribution."));
        return false;
    }

    if (!hasDesignedModelForWorkflow(QStringLiteral("shape"))) {
        QMessageBox::information(this,
                                 QStringLiteral("Shape-Based Design"),
                                 QStringLiteral("Run the self-stress step first so there is a design model to optimize."));
        return false;
    }

    gt::model::GuiModel workingModel = designedModel_;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasSelfStressOptimizationResult = false;
    task.selfStressOptimizationResult = gt::analysis::SelfStressOptimizationResult();
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    QString applyError;
    gt::analysis::SelfStressOptimizationResult result;
    try {
        result = gt::analysis::SelfStressOptimizationService::optimize(
            workingModel,
            shapeDesignState_.tasks[sourceTaskIdx].forceFindingResult,
            task.selfStressOptimizationOptions);
        if (!gt::analysis::SelfStressOptimizationService::applyToModel(workingModel, result, &applyError)) {
            task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = applyError.isEmpty() ? QStringLiteral("Failed to apply solve result.") : applyError;
            refreshTaskTreeView();
            QMessageBox::critical(this,
                                  QStringLiteral("Shape-Based Design"),
                                  QStringLiteral("Force optimization failed: %1").arg(task.runtimeMessage));
            return false;
        }
    } catch (const std::exception& ex) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = decodeExceptionText(ex.what());
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Shape-Based Design"),
                              QStringLiteral("Force optimization failed: %1").arg(task.runtimeMessage));
        return false;
    } catch (...) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = QStringLiteral("Unknown force optimization failure.");
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Shape-Based Design"),
                              QStringLiteral("Force optimization failed: %1").arg(task.runtimeMessage));
        return false;
    }

    setDesignedModel(workingModel, QStringLiteral("shape"), QStringLiteral("forceopt"));
    task.hasSelfStressOptimizationResult = true;
    task.selfStressOptimizationResult = result;
    task.runtimeStatus = QStringLiteral("completed");
    task.runtimeMessage = QStringLiteral("Updated %1 | type0->type1 %2 | constraint norm %3")
                              .arg(result.updatedElementCount)
                              .arg(result.convertedType0Count)
                              .arg(result.metrics.constraintForceNorm, 0, 'e', 3);

    const int equilibriumIdx = gt::design::findStepIndex(shapeDesignState_, QStringLiteral("equilibrium"));
    if (equilibriumIdx >= 0) {
        shapeDesignState_.tasks[equilibriumIdx].runtimeStatus = QStringLiteral("pending");
        shapeDesignState_.tasks[equilibriumIdx].runtimeMessage =
            QStringLiteral("Ready to confirm equilibrium on the optimized design model.");
    }

      refreshTaskTreeView();
      refreshSceneModelBindings();
      markProjectDirty();
    setStatusOverrideText(QStringLiteral("Shape-based force optimization completed | updated %1")
                              .arg(result.updatedElementCount));
    return true;
}

bool MainWindow::executeShapeFormFindingTask(gt::design::ParameterDesignTask& task) {
    const int taskId = task.id;
    if (!hasDesignedModelForWorkflow(QStringLiteral("shape"))) {
        QMessageBox::information(this,
                                 QStringLiteral("Shape-Based Design"),
                                 QStringLiteral("Run force optimization first so there is a design model to confirm."));
        return false;
    }

    gt::model::GuiModel workingModel = designedModel_;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasFormFindingResult = false;
    task.formFindingResult = gt::analysis::FormFindingResult();
    task.hasStabilityResult = false;
    task.stabilityResult = gt::analysis::StabilityAnalysisResult();
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::analysis::FormFindingOptions options = task.formFindingOptions;
    applyTopSolverAdvancedOverrides(&options);
    options.considerLoads = false;
    options.considerSelfWeight = false;

    beginSolveMonitorSession(QStringLiteral("Shape-Based Design"),
                             QStringLiteral("Initializing equilibrium confirmation"),
                             QStringLiteral("Summary: waiting for iterations"),
                             QStringLiteral("Iteration"),
                             QStringLiteral("RMS residual"),
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();

    auto monitorThrottle = std::make_shared<MonitorUpdateThrottle>();
    const QString monitorSolverAlgorithm = options.solverAlgorithm;
    auto activeHomotopyValue = std::make_shared<double>(std::numeric_limits<double>::quiet_NaN());
    options.iterationCallback = [monitor,
                                 monitorThrottle,
                                 monitorSolverAlgorithm,
                                 activeHomotopyValue](const gt::analysis::FormFindingIteration& iteration) {
        if (monitor != nullptr) {
            appendFormFindingMonitorPoint(monitor,
                                          iteration,
                                          monitorSolverAlgorithm,
                                          activeHomotopyValue.get());
            if (monitorThrottle->shouldUpdate(iteration.iteration)) {
                monitor->setStatusText(QStringLiteral("Iteration %1").arg(iteration.iteration));
                monitor->setSummaryText(formFindingIterationSummaryText(iteration, monitorSolverAlgorithm));
                QCoreApplication::processEvents();
            }
        }
        return monitor != nullptr && monitor->stopRequested();
    };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::FormFindingResult result;
    try {
        result = gt::analysis::FormFindingService::run(workingModel, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown solver failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();
    if (!solveOk) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("Solver failed.") : solverError;
        finishSolveMonitorSession(QStringLiteral("Equilibrium confirmation failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Shape-Based Design"),
                              QStringLiteral("Equilibrium confirmation failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const double residualNorm = gt::analysis::convergenceResidualRmsNorm(result);
    if (result.exitFlag == -2) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        task.hasFormFindingResult = result.solution.size() > 0;
        task.formFindingResult = result;
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Shape-based equilibrium confirmation stopped by user."));
        refreshTaskTreeView();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("Shape-based equilibrium confirmation stopped by user."));
        return false;
    }
    if (result.exitFlag <= 0) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = QStringLiteral("Exit flag %1 | RMS residual %2")
                                  .arg(result.exitFlag)
                                  .arg(residualNorm, 0, 'e', 3);
        task.hasFormFindingResult = result.solution.size() > 0;
        task.formFindingResult = result;
        finishSolveMonitorSession(QStringLiteral("Equilibrium confirmation did not converge"),
                                  QStringLiteral("Exit flag %1 | RMS residual %2")
                                      .arg(result.exitFlag)
                                      .arg(residualNorm, 0, 'e', 3));
        refreshTaskTreeView();
        markProjectDirty();
        QMessageBox::warning(this,
                             QStringLiteral("Shape-Based Design"),
                             QStringLiteral("Equilibrium confirmation did not converge.\n%1").arg(task.runtimeMessage));
        return false;
    }

    QString applyError;
    if (!gt::model::FormFindingResultApplier::apply(workingModel, result, &applyError)) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = applyError.isEmpty() ? QStringLiteral("Failed to apply solve result.") : applyError;
        finishSolveMonitorSession(QStringLiteral("Applying result failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Shape-Based Design"),
                              QStringLiteral("Applying the equilibrium result failed: %1").arg(task.runtimeMessage));
        return false;
    }

    gt::model::DesignBaselineSummary baselineSummary;
    QString baselineError;
    if (monitor != nullptr) {
        monitor->setStatusText(QStringLiteral("Building design baseline"));
        monitor->setSummaryText(QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3));
        QCoreApplication::processEvents();
    }
    if (!gt::model::DesignBaselineService::applyType1Baseline(workingModel, &baselineSummary, &baselineError)) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = baselineError.isEmpty() ? QStringLiteral("Failed to build the design baseline.") : baselineError;
        finishSolveMonitorSession(QStringLiteral("Updating design baseline failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Shape-Based Design"),
                              QStringLiteral("Updating the design baseline failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const QString rebaseWarning =
        rebuildFormFindingResultForCurrentModel(&workingModel,
                                                options,
                                                &result);
    setDesignedModel(workingModel, QStringLiteral("shape"), QStringLiteral("equilibrium"));
    gt::design::ParameterDesignTask* mutableTask = findParameterDesignTask(taskId);
    if (mutableTask == nullptr) {
        finishSolveMonitorSession(QStringLiteral("Shape-based equilibrium confirmed"),
                                  QStringLiteral("Completed, but task state was refreshed before result writeback."));
        return false;
    }
    mutableTask->hasFormFindingResult = true;
    mutableTask->formFindingResult = result;
    mutableTask->runtimeStatus = QStringLiteral("completed");
    mutableTask->runtimeMessage = QStringLiteral("RMS residual %1 | baseline updated %2")
                                      .arg(residualNorm, 0, 'e', 3)
                                      .arg(baselineSummary.updatedCount);
    if (!rebaseWarning.isEmpty()) {
        mutableTask->runtimeMessage += QStringLiteral(" | %1").arg(rebaseWarning);
    }
    mutableTask->runtimeMessage += solveNotesSummaryText(result);
    finishSolveMonitorSession(QStringLiteral("Shape-based equilibrium confirmed"),
                              mutableTask->runtimeMessage);

    const int stabilityIdx = gt::design::findStepIndex(shapeDesignState_, QStringLiteral("stability"));
    if (stabilityIdx >= 0) {
        shapeDesignState_.tasks[stabilityIdx].runtimeStatus = QStringLiteral("pending");
        shapeDesignState_.tasks[stabilityIdx].runtimeMessage =
            QStringLiteral("Ready to verify stability on the confirmed design model.");
    }

    refreshTaskTreeView();
    markProjectDirty();
    setStatusOverrideText(QStringLiteral("Shape-based equilibrium confirmed | RMS residual %1")
                              .arg(residualNorm, 0, 'e', 3));
    return true;
}

bool MainWindow::executeParameterStabilityTask(gt::design::ParameterDesignTask& task) {
    return executeDesignStabilityTask(task,
                                      QStringLiteral("parameter"),
                                      parameterDesignState_,
                                      QStringLiteral("参数流程稳定性分析"),
                                 QStringLiteral("This analysis task is not wired yet."));
}

bool MainWindow::executeShapeStabilityTask(gt::design::ParameterDesignTask& task) {
    return executeDesignStabilityTask(task,
                                      QStringLiteral("shape"),
                                      shapeDesignState_,
                                      QStringLiteral("找力流程稳定性分析"),
                                  QStringLiteral("Static analysis stopped by user."));
}

void MainWindow::ensureDefaultAnalysisTasks() {
    if (!analysisTaskState_.tasks.isEmpty()) {
        return;
    }
    gt::analysis::AnalysisTask task =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(analysisTaskState_),
                                     QStringLiteral("Static"));
    if (const gt::model::GuiModel* baselineModel = analysisBaselineModel()) {
        task.options.considerGroundContact = baselineModel->groundContactOptions().enabled;
    }
    analysisTaskState_.tasks.push_back(task);
}

gt::analysis::AnalysisTask* MainWindow::findAnalysisTask(int taskId) {
    const int idx = gt::analysis::findTaskIndex(analysisTaskState_, taskId);
    return idx >= 0 ? &analysisTaskState_.tasks[idx] : nullptr;
}

const gt::analysis::AnalysisTask* MainWindow::findAnalysisTask(int taskId) const {
    const int idx = gt::analysis::findTaskIndex(analysisTaskState_, taskId);
    return idx >= 0 ? &analysisTaskState_.tasks[idx] : nullptr;
}

gt::analysis::AnalysisTask* MainWindow::selectedAnalysisTask() {
    if (taskTree_ == nullptr || currentWorkspaceTab_ != AnalysisTab) {
        return nullptr;
    }
    QTreeWidgetItem* item = taskTree_->currentItem();
    while (item != nullptr) {
        const QString itemKind = item->data(0, kTaskItemKindRole).toString();
        if (itemKind == QStringLiteral("analysis_task")) {
            return findAnalysisTask(item->data(0, kTaskIdRole).toInt());
        }
        if (itemKind == QStringLiteral("analysis_preview")
            || itemKind == QStringLiteral("analysis_result_group")) {
            item = item->parent();
            continue;
        }
        item = item->parent();
    }
    return nullptr;
}

const gt::analysis::AnalysisTask* MainWindow::selectedAnalysisTask() const {
    if (taskTree_ == nullptr || currentWorkspaceTab_ != AnalysisTab) {
        return nullptr;
    }
    QTreeWidgetItem* item = taskTree_->currentItem();
    while (item != nullptr) {
        const QString itemKind = item->data(0, kTaskItemKindRole).toString();
        if (itemKind == QStringLiteral("analysis_task")) {
            return findAnalysisTask(item->data(0, kTaskIdRole).toInt());
        }
        if (itemKind == QStringLiteral("analysis_preview")
            || itemKind == QStringLiteral("analysis_result_group")) {
            item = item->parent();
            continue;
        }
        item = item->parent();
    }
    return nullptr;
}

QVector<int> MainWindow::selectedAnalysisTaskIdsForRun() const {
    QVector<int> result;
    if (taskTree_ == nullptr || currentWorkspaceTab_ != AnalysisTab) {
        return result;
    }

    QSet<int> selectedIds;
    const QList<QTreeWidgetItem*> selectedItems = taskTree_->selectedItems();
    for (QTreeWidgetItem* selectedItem : selectedItems) {
        QTreeWidgetItem* item = selectedItem;
        while (item != nullptr) {
            const QString itemKind = item->data(0, kTaskItemKindRole).toString();
            if (itemKind == QStringLiteral("analysis_task")) {
                const int taskId = item->data(0, kTaskIdRole).toInt();
                if (taskId > 0) {
                    selectedIds.insert(taskId);
                }
                break;
            }
            if (itemKind == QStringLiteral("analysis_preview")
                || itemKind == QStringLiteral("analysis_result_group")) {
                item = item->parent();
                continue;
            }
            item = item->parent();
        }
    }

    if (selectedIds.isEmpty()) {
        return result;
    }
    QTreeWidgetItemIterator iterator(taskTree_);
    while (*iterator != nullptr) {
        QTreeWidgetItem* item = *iterator;
        if (item->data(0, kTaskItemKindRole).toString() == QStringLiteral("analysis_task")) {
            const int taskId = item->data(0, kTaskIdRole).toInt();
            if (selectedIds.remove(taskId)) {
                result.push_back(taskId);
            }
        }
        ++iterator;
    }
    return result;
}

bool MainWindow::startSelectedAnalysisTasksInBackground(const QVector<int>& taskIds) {
    if (currentWorkspaceTab_ != AnalysisTab || taskIds.size() <= 1) {
        return false;
    }
    if (!ensureAnalysisPrerequisite(QStringLiteral("批量分析"))) {
        return false;
    }
    clearModellingUndoHistory();

    int startedCount = 0;
    int skippedCount = 0;
    for (int taskId : taskIds) {
        gt::analysis::AnalysisTask* task = findAnalysisTask(taskId);
        if (task == nullptr) {
            ++skippedCount;
            continue;
        }
        bool started = false;
        if (task->typeKey == QStringLiteral("drivensimulation")) {
            started = startBackgroundDrivenSimulationTask(*task);
        } else if (task->typeKey == QStringLiteral("static")) {
            started = startBackgroundStaticAnalysisTask(*task);
        } else if (task->typeKey == QStringLiteral("modal")) {
            started = startBackgroundModalAnalysisTask(*task);
        } else if (task->typeKey == QStringLiteral("globalstability")) {
            started = startBackgroundGlobalStabilityTask(*task);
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
        setStatusOverrideText(QCoreApplication::translate("CGCS", "已将 %1 个分析任务加入后台求解队列。").arg(startedCount));
        if (skippedCount > 0) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "已将 %1 个分析任务加入后台求解队列，%2 个任务跳过。")
                                      .arg(startedCount)
                                      .arg(skippedCount));
        }
        return true;
    }
    QMessageBox::information(this,
                             QCoreApplication::translate("CGCS", "批量运行"),
                             QCoreApplication::translate("CGCS", "选中的分析任务没有可后台运行的任务。"));
    return false;
}

void MainWindow::handleAddAnalysisTask() {
    if (currentWorkspaceTab_ != AnalysisTab) {
        return;
    }
    const gt::model::GuiModel* baselineModel = analysisBaselineModel();
    if (baselineModel == nullptr && !ensureAnalysisPrerequisite(QStringLiteral("Static Analysis"))) {
        return;
    }
    baselineModel = analysisBaselineModel();
    if (baselineModel == nullptr) {
        QMessageBox::warning(this,
                             QStringLiteral("Static Analysis"),
                             QStringLiteral("No designed model is available for analysis."));
        return;
    }
    const auto loadOptions = staticLoadGroupOptions(*baselineModel);

    gt::analysis::AnalysisTask newTask =
        gt::analysis::makeStaticTask(gt::analysis::nextTaskId(analysisTaskState_),
                                     QStringLiteral("Static %1").arg(analysisTaskState_.tasks.size() + 1));
    newTask.options.considerGroundContact = baselineModel->groundContactOptions().enabled;
    StaticAnalysisTaskDialog dialog(this);
    dialog.setLoadGroupOptions(loadOptions);
    dialog.setTask(newTask);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    analysisTaskState_.tasks.push_back(dialog.resultTask());
    refreshTaskTreeView();
    markProjectDirty();
}

void MainWindow::handleEditAnalysisTask() {
    if (currentWorkspaceTab_ != AnalysisTab) {
        return;
    }

    gt::analysis::AnalysisTask* task = selectedAnalysisTask();
    if (task == nullptr) {
        return;
    }

    // 编辑只改任务选项，跑完的结果一律作废（重编=pending）。跑过的动力/静力任务缓存了
    // 上百帧动画（每帧还含一份 GuiModel），若随 updated=*task / *task=updated / 对话框内部
    // 拷贝反复深拷贝，会在打开与关闭弹窗时各卡顿一次。故编辑期间把重的结果成员移出任务，
    // 令各处拷贝都很轻；用户取消编辑则由 RAII 守卫移回（覆盖所有提前返回分支）。
    const gt::analysis::DrivenResponseCurveConfig preservedStaticCurveConfig =
        isStaticResponseCurveConfigValid(task->staticResult.responseCurveConfig)
            ? task->staticResult.responseCurveConfig
            : defaultStaticResponseCurveConfig();
    const gt::analysis::DrivenResponseCurveConfig preservedDrivenCurveConfig =
        gt::analysis::isValidDrivenResponseCurveConfig(task->drivenResult.responseCurveConfig)
            ? task->drivenResult.responseCurveConfig
            : gt::analysis::defaultDrivenResponseCurveConfig();

    struct ResultStash {
        MainWindow* window = nullptr;
        gt::analysis::AnalysisTask* task = nullptr;
        gt::analysis::AnalysisTask::StaticResult staticResult;
        gt::analysis::DynamicAnalysisResult dynamicResult;
        gt::analysis::DrivenSimulationResult drivenResult;
        gt::analysis::ModalAnalysisResult modalResult;
        gt::analysis::GlobalStabilityResult globalStabilityResult;
        gt::analysis::FormFindingResult result;
        gt::model::GuiModel resultModel;
        bool hasResult = false;
        bool committed = false;
        ~ResultStash() {
            if (committed || task == nullptr) {
                return;
            }
            task->staticResult = std::move(staticResult);
            task->dynamicResult = std::move(dynamicResult);
            task->drivenResult = std::move(drivenResult);
            task->modalResult = std::move(modalResult);
            task->globalStabilityResult = std::move(globalStabilityResult);
            task->result = std::move(result);
            task->resultModel = std::move(resultModel);
            task->hasResult = hasResult;
            // 结果移回后视口改回显示结果。
            if (window != nullptr) {
                window->refreshSceneModelBindings();
            }
        }
    } stash;
    stash.window = this;
    stash.task = task;
    stash.staticResult = std::move(task->staticResult);
    stash.dynamicResult = std::move(task->dynamicResult);
    stash.drivenResult = std::move(task->drivenResult);
    stash.modalResult = std::move(task->modalResult);
    stash.globalStabilityResult = std::move(task->globalStabilityResult);
    stash.result = std::move(task->result);
    stash.resultModel = std::move(task->resultModel);
    stash.hasResult = task->hasResult;
    // 移动后源成员为未定义 moved-from 态，显式复位为干净空态，避免后续轻量拷贝读到脏数据。
    task->staticResult = gt::analysis::AnalysisTask::StaticResult();
    task->dynamicResult = gt::analysis::DynamicAnalysisResult();
    task->drivenResult = gt::analysis::DrivenSimulationResult();
    task->modalResult = gt::analysis::ModalAnalysisResult();
    task->globalStabilityResult = gt::analysis::GlobalStabilityResult();
    task->result = gt::analysis::FormFindingResult();
    task->resultModel.clear();
    task->hasResult = false;
    // 视口与模型树此前可能绑定在 task->resultModel / drivenResult.baseModel 上，二者刚被清空；
    // 视口按模型指针缓存子节点，不重新绑定会只剩缓存里的子节点、节点与单元全部消失。
    // 编辑期间改为显示分析基准模型（任务已无结果）。
    refreshSceneModelBindings();

    gt::analysis::AnalysisTask updated;
    if (task->typeKey == QStringLiteral("drivensimulation")) {
        if (!ensureAnalysisPrerequisite(QStringLiteral("Driven Simulation"))) {
            return;
        }
        updated = *task;
        if (!editDrivenSimulationTask(updated)) {
            return;
        }
    } else if (task->typeKey == QStringLiteral("modal")) {
        if (!ensureAnalysisPrerequisite(QStringLiteral("模态分析"))) {
            return;
        }
        updated = *task;
        if (!editModalAnalysisTask(updated)) {
            return;
        }
    } else if (task->typeKey == QStringLiteral("globalstability")) {
        openGlobalStabilityTool(task->id);
        return;
    } else if (task->typeKey == QStringLiteral("dynamic")) {
        if (!ensureAnalysisPrerequisite(QCoreApplication::translate("CGCS", "动力时程分析"))) {
            return;
        }
        updated = *task;
        const auto* model = analysisBaselineModel();
        const auto settings = [this](gt::analysis::AnalysisTask& draft) { return editDynamicAnalysisTask(draft); };
        if (!model || !gt::ui::editDynamicTask(this, *model, updated, settings)) {
            return;
        }
    } else {
        if (!ensureAnalysisPrerequisite(QStringLiteral("Static Analysis"))) {
            return;
        }
        const gt::model::GuiModel* baselineModel = analysisBaselineModel();
        if (baselineModel == nullptr) {
            QMessageBox::warning(this,
                                 QStringLiteral("Static Analysis"),
                                 QStringLiteral("No designed model is available for analysis."));
            return;
        }
        StaticAnalysisTaskDialog dialog(this);
        dialog.setLoadGroupOptions(staticLoadGroupOptions(*baselineModel));
        dialog.setTask(*task);
        if (dialog.exec() != QDialog::Accepted) {
            return;
        }
        updated = dialog.resultTask();
    }
    updated.runtimeStatus = QStringLiteral("pending");
    updated.runtimeMessage.clear();
    updated.hasResult = false;
    updated.result = gt::analysis::FormFindingResult();
    updated.drivenResult = gt::analysis::DrivenSimulationResult();
    updated.globalStabilityResult = gt::analysis::GlobalStabilityResult();
    updated.drivenResult.responseCurveConfig = preservedDrivenCurveConfig;
    updated.staticResult.responseCurveConfig = preservedStaticCurveConfig;
    updated.resultModel.clear();
    *task = updated;
    stash.committed = true; // 编辑已提交，结果作废，无需把暂存结果移回
    refreshTaskTreeView();
    refreshSceneModelBindings();
    updateTopSolverControls();
    markProjectDirty();
}

void MainWindow::handleRunAnalysisTask() {
    applyTopSolverControlsToCurrentTask();

    if (currentWorkspaceTab_ != AnalysisTab) {
        return;
    }

    gt::analysis::AnalysisTask* task = selectedAnalysisTask();
    if (task == nullptr) {
        ensureDefaultAnalysisTasks();
        task = analysisTaskState_.tasks.isEmpty() ? nullptr : &analysisTaskState_.tasks.front();
    }
    if (task == nullptr) {
        QMessageBox::warning(this,
                             QStringLiteral("Static Analysis"),
                             QStringLiteral("No analysis task is available."));
        return;
    }
    const QString taskTitle = task->typeKey == QStringLiteral("drivensimulation")
                                  ? QStringLiteral("Driven Simulation")
                                  : task->typeKey == QStringLiteral("modal")
                                        ? QStringLiteral("模态分析")
                                  : task->typeKey == QStringLiteral("globalstability")
                                        ? QStringLiteral("整体稳定系数")
                                        : QStringLiteral("Static Analysis");
    if (!ensureAnalysisPrerequisite(taskTitle)) {
        return;
    }
    clearModellingUndoHistory();

    if (task->typeKey == QStringLiteral("drivensimulation")) {
        startBackgroundDrivenSimulationTask(*task);
    } else if (task->typeKey == QStringLiteral("static")) {
        startBackgroundStaticAnalysisTask(*task);
    } else if (task->typeKey == QStringLiteral("modal")) {
        startBackgroundModalAnalysisTask(*task);
    } else if (task->typeKey == QStringLiteral("globalstability")) {
        startBackgroundGlobalStabilityTask(*task);
    } else if (task->typeKey == QStringLiteral("dynamic")) {
        startBackgroundDynamicAnalysisTask(*task);
    } else {
        QMessageBox::information(this,
                                 QStringLiteral("Analysis"),
                                 QStringLiteral("This analysis task is not wired yet."));
    }
}

bool MainWindow::startBackgroundStaticAnalysisTask(gt::analysis::AnalysisTask& task) {
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == QStringLiteral("analysis_static") && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该静力任务已经在后台求解中。"));
            return false;
        }
    }

    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        QMessageBox::warning(this,
                             QStringLiteral("Static Analysis"),
                             baseResultError.isEmpty()
                                 ? QStringLiteral("Static analysis needs an available analysis baseline model.")
                                 : baseResultError);
        return false;
    }

    gt::analysis::AnalysisTask taskSnapshot = task;
    gt::analysis::FormFindingOptions options = task.options;
    applyTopSolverAdvancedOverrides(&options);

    const gt::analysis::DrivenResponseCurveConfig preservedCurveConfig =
        isStaticResponseCurveConfigValid(task.staticResult.responseCurveConfig)
            ? task.staticResult.responseCurveConfig
            : defaultStaticResponseCurveConfig();
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台求解中...");
    task.hasResult = false;
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    task.staticResult = gt::analysis::AnalysisTask::StaticResult();
    task.staticResult.responseCurveConfig = preservedCurveConfig;
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskSnapshot.id;
    job.jobKind = QStringLiteral("analysis_static");
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("Static %1").arg(taskSnapshot.id)
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台静力求解 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台静力求解启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for iterations");
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台静力求解已启动：%1").arg(job.taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 taskSnapshot,
                 baseResult,
                 baselineModel,
                 options]() mutable {
        auto emitProgress =
            [window, globalStop, stopFlag, jobId](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                if (window != nullptr) {
                    QMetaObject::invokeMethod(window.data(),
                                              [window,
                                               jobId,
                                               statusText,
                                               summaryText,
                                               stepIndex,
                                               totalSteps,
                                               xValue,
                                               yValue,
                                               hasPoint,
                                               resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(jobId,
                                                                                           statusText,
                                                                                           summaryText,
                                                                                           stepIndex,
                                                                                           totalSteps,
                                                                                           xValue,
                                                                                           yValue,
                                                                                           hasPoint,
                                                                                           resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundStaticSolveResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        rawResult.solveOk = true;

        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
            rawResult.finalResult.exitFlag = -2;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
                rawResult.finalResult.exitFlag = -2;
            } else {
                emitProgress(QStringLiteral("后台静力求解开始..."),
                             QStringLiteral("Solver queue: running"),
                             0,
                             0,
                             0.0,
                             0.0,
                             false,
                             false);
                rawResult = runBackgroundStaticSolve(taskSnapshot,
                                                     baseResult,
                                                     baselineModel,
                                                     options,
                                                     emitProgress);
            }
        }

        auto result = std::make_shared<BackgroundStaticSolveResult>(std::move(rawResult));

        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result]() {
                                          if (window == nullptr) {
                                              return;
                                          }

                                          BackgroundSolveJobUi* jobUi = nullptr;
                                          for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                                              if (candidate.jobId == jobId) {
                                                  jobUi = &candidate;
                                                  break;
                                              }
                                          }
                                          if (jobUi != nullptr) {
                                              jobUi->running = false;
                                              jobUi->stopped = result->stoppedByUser || stopFlag->load();
                                              jobUi->failed = !result->solveOk
                                                              || (!jobUi->stopped
                                                                  && result->finalResult.exitFlag <= 0);
                                          }

                                          gt::analysis::AnalysisTask* completedTask =
                                              window->findAnalysisTask(result->taskId);
                                          if (completedTask == nullptr) {
                                              if (jobUi != nullptr) {
                                                  jobUi->failed = true;
                                                  jobUi->statusText = QStringLiteral("后台求解完成，但任务已不存在");
                                                  jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                                              }
                                              window->updateBackgroundSolveStatusButton();
                                              return;
                                          }

                                          const double residualNorm = residualNormOf(result->finalResult);
                                          if (!result->solveOk) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  result->errorMessage.isEmpty()
                                                      ? QStringLiteral("Solver failed.")
                                                      : result->errorMessage;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台静力求解失败");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else if (result->stoppedByUser || stopFlag->load()) {
                                              completedTask->runtimeStatus = QStringLiteral("pending");
                                              completedTask->runtimeMessage = QStringLiteral("Stopped by user");
                                              completedTask->hasResult = result->finalResult.solution.size() > 0;
                                              completedTask->result = result->finalResult;
                                              completedTask->staticResult = result->staticResult;
                                              completedTask->resultModel = result->finalModel;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台静力求解已停止");
                                                  jobUi->summaryText = QStringLiteral("Stopped by user");
                                              }
                                          } else if (result->finalResult.exitFlag <= 0) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  QStringLiteral("Exit flag %1 | RMS residual %2")
                                                      .arg(result->finalResult.exitFlag)
                                                      .arg(residualNorm, 0, 'e', 3);
                                              completedTask->hasResult = result->finalResult.solution.size() > 0;
                                              completedTask->result = result->finalResult;
                                              completedTask->staticResult = result->staticResult;
                                              completedTask->resultModel = result->finalModel;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台静力求解未收敛");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else {
                                              completedTask->runtimeStatus = QStringLiteral("completed");
                                              completedTask->runtimeMessage =
                                                  QStringLiteral("RMS residual %1 | steps %2")
                                                      .arg(residualNorm, 0, 'e', 3)
                                                      .arg(result->staticResult.completedStepCount);
                                              completedTask->hasResult = true;
                                              completedTask->result = result->finalResult;
                                              completedTask->staticResult = result->staticResult;
                                              completedTask->resultModel = result->finalModel;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台静力求解完成");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          }

                                          if (window->solveMonitorDialog_ != nullptr
                                              && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                                              window->solveMonitorDialog_->setTaskRunning(false);
                                              if (jobUi != nullptr) {
                                                  window->solveMonitorDialog_->setStatusText(jobUi->statusText);
                                                  window->solveMonitorDialog_->setSummaryText(jobUi->summaryText);
                                              }
                                          }

                                          window->refreshTaskTreeView();
                                          window->refreshSceneModelBindings();
                                          window->markProjectDirty();
                                          window->updateBackgroundSolveStatusButton();
                                          window->setStatusOverrideText(
                                              completedTask->runtimeStatus == QStringLiteral("completed")
                                                  ? QCoreApplication::translate("CGCS", "后台静力求解完成：%1").arg(completedTask->name)
                                                  : QCoreApplication::translate("CGCS", "后台静力求解结束：%1 | %2")
                                                        .arg(completedTask->name, completedTask->runtimeMessage));
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();

    return true;
}

bool MainWindow::startBackgroundModalAnalysisTask(gt::analysis::AnalysisTask& task) {
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == QStringLiteral("analysis_modal") && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该模态任务已经在后台求解中。"));
            return false;
        }
    }

    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "模态分析"),
                             baseResultError.isEmpty()
                                 ? QCoreApplication::translate("CGCS", "模态分析需要可用的分析基准模型。")
                                 : baseResultError);
        return false;
    }

    gt::analysis::AnalysisTask taskSnapshot = task;
    gt::analysis::FormFindingOptions equilibriumOptions = task.options;
    applyTopSolverAdvancedOverrides(&equilibriumOptions);
    gt::analysis::ModalAnalysisOptions modalOptions = task.modalOptions;

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台求解中...");
    task.hasResult = false;
    task.modalResult = gt::analysis::ModalAnalysisResult();
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskSnapshot.id;
    job.jobKind = QStringLiteral("analysis_modal");
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("Modal %1").arg(taskSnapshot.id)
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台模态分析 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台模态分析启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for modal analysis");
    job.xLabel = QStringLiteral("Iteration");
    job.yLabel = QStringLiteral("RMS residual");
    job.logScale = true;
    job.multiSeries = true;
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台模态分析已启动：%1").arg(job.taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 taskSnapshot,
                 baseResult,
                 baselineModel,
                 equilibriumOptions,
                 modalOptions]() mutable {
        auto emitProgress =
            [window, globalStop, stopFlag, jobId](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                if (window != nullptr) {
                    QMetaObject::invokeMethod(window.data(),
                                              [window,
                                               jobId,
                                               statusText,
                                               summaryText,
                                               stepIndex,
                                               totalSteps,
                                               xValue,
                                               yValue,
                                               hasPoint,
                                               resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(jobId,
                                                                                           statusText,
                                                                                           summaryText,
                                                                                           stepIndex,
                                                                                           totalSteps,
                                                                                           xValue,
                                                                                           yValue,
                                                                                           hasPoint,
                                                                                           resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundModalSolveResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
            } else {
                emitProgress(QStringLiteral("后台模态分析开始..."),
                             QStringLiteral("Solver queue: running"),
                             0,
                             0,
                             0.0,
                             0.0,
                             false,
                             false);
                rawResult = runBackgroundModalSolve(taskSnapshot,
                                                    baseResult,
                                                    baselineModel,
                                                    equilibriumOptions,
                                                    modalOptions,
                                                    emitProgress);
            }
        }

        auto result = std::make_shared<BackgroundModalSolveResult>(std::move(rawResult));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result]() {
                                          if (window == nullptr) {
                                              return;
                                          }
                                          BackgroundSolveJobUi* jobUi = nullptr;
                                          for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                                              if (candidate.jobId == jobId) {
                                                  jobUi = &candidate;
                                                  break;
                                              }
                                          }
                                          if (jobUi != nullptr) {
                                              jobUi->running = false;
                                              jobUi->stopped = result->stoppedByUser || stopFlag->load();
                                              jobUi->failed = !result->solveOk && !jobUi->stopped;
                                          }
                                          gt::analysis::AnalysisTask* completedTask =
                                              window->findAnalysisTask(result->taskId);
                                          if (completedTask == nullptr) {
                                              if (jobUi != nullptr) {
                                                  jobUi->failed = true;
                                                  jobUi->statusText = QStringLiteral("后台模态分析完成，但任务已不存在");
                                                  jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                                              }
                                              window->updateBackgroundSolveStatusButton();
                                              return;
                                          }

                                          if (result->stoppedByUser || stopFlag->load()) {
                                              completedTask->runtimeStatus = QStringLiteral("pending");
                                              completedTask->runtimeMessage = QStringLiteral("用户已停止");
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台模态分析已停止");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else if (!result->solveOk) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  result->errorMessage.isEmpty()
                                                      ? QStringLiteral("模态分析失败。")
                                                      : result->errorMessage;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台模态分析失败");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else {
                                              const double firstHz =
                                                  result->modalResult.frequencyHz.size() > 0
                                                      ? result->modalResult.frequencyHz(0)
                                                      : 0.0;
                                              completedTask->runtimeStatus = QStringLiteral("completed");
                                              completedTask->runtimeMessage =
                                                  QStringLiteral("模态阶数 %1 | 一阶频率 %2 Hz | %3")
                                                      .arg(result->modalResult.modeCount)
                                                      .arg(firstHz, 0, 'g', 6)
                                                      .arg(result->modalResult.massModelUsed);
                                              completedTask->hasResult = true;
                                              completedTask->modalResult = result->modalResult;
                                              completedTask->result =
                                                  gt::analysis::makeRuntimeResultFrame(result->equilibriumResult);
                                              completedTask->resultModel = result->modalModel;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台模态分析完成");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          }

                                          if (window->solveMonitorDialog_ != nullptr
                                              && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                                              window->solveMonitorDialog_->setTaskRunning(false);
                                              if (jobUi != nullptr) {
                                                  window->solveMonitorDialog_->setStatusText(jobUi->statusText);
                                                  window->solveMonitorDialog_->setSummaryText(jobUi->summaryText);
                                              }
                                          }
                                          window->refreshTaskTreeView();
                                          window->refreshSceneModelBindings();
                                          window->markProjectDirty();
                                          window->updateBackgroundSolveStatusButton();
                                          window->setStatusOverrideText(
                                              completedTask->runtimeStatus == QStringLiteral("completed")
                                                  ? QCoreApplication::translate("CGCS", "后台模态分析完成：%1").arg(completedTask->name)
                                                  : QCoreApplication::translate("CGCS", "后台模态分析结束：%1 | %2")
                                                        .arg(completedTask->name, completedTask->runtimeMessage));
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();
    return true;
}

bool MainWindow::startBackgroundGlobalStabilityTask(gt::analysis::AnalysisTask& task) {
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == QStringLiteral("analysis_globalstability") && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该整体稳定系数任务已经在后台求解中。"));
            return false;
        }
    }

    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "整体稳定系数"),
                             baseResultError.isEmpty()
                                 ? QCoreApplication::translate("CGCS", "整体稳定系数分析需要可用的分析基准模型。")
                                 : baseResultError);
        return false;
    }

    gt::analysis::AnalysisTask taskSnapshot = task;
    gt::analysis::FormFindingOptions equilibriumOptions = task.options;
    applyTopSolverAdvancedOverrides(&equilibriumOptions);
    gt::analysis::GlobalStabilityOptions stabilityOptions = task.globalStabilityOptions;

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台求解中...");
    task.hasResult = false;
    task.globalStabilityResult = gt::analysis::GlobalStabilityResult();
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskSnapshot.id;
    job.jobKind = QStringLiteral("analysis_globalstability");
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("整体稳定系数")
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台整体稳定系数分析 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台整体稳定系数分析启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for global stability analysis");
    job.xLabel = QStringLiteral("最大位移 (m)");
    job.yLabel = QStringLiteral("荷载系数 λ");
    job.logScale = false;
    job.multiSeries = true;
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台整体稳定系数分析已启动：%1").arg(job.taskName));
    if (!globalStabilityWindow_ || globalStabilityWindow_->selectedId() != taskSnapshot.id)
        openGlobalStabilityTool(taskSnapshot.id);
    if (globalStabilityWindow_) globalStabilityWindow_->beginSolverConvergence();

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 taskSnapshot,
                 baseResult,
                 baselineModel,
                 equilibriumOptions,
                 stabilityOptions]() mutable {
        auto emitProgress =
            [window, globalStop, stopFlag, jobId](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                if (window != nullptr) {
                    QMetaObject::invokeMethod(window.data(),
                                              [window,
                                               jobId,
                                               statusText,
                                               summaryText,
                                               stepIndex,
                                               totalSteps,
                                               xValue,
                                               yValue,
                                               hasPoint,
                                               resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(jobId,
                                                                                           statusText,
                                                                                           summaryText,
                                                                                           stepIndex,
                                                                                           totalSteps,
                                                                                           xValue,
                                                                                           yValue,
                                                                                           hasPoint,
                                                                                           resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundGlobalStabilitySolveResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
            } else {
                emitProgress(QStringLiteral("后台整体稳定系数分析开始..."),
                             QStringLiteral("Solver queue: running"),
                             0,
                             0,
                             0.0,
                             0.0,
                             false,
                             false);
                rawResult = runBackgroundGlobalStabilitySolve(taskSnapshot,
                                                              baseResult,
                                                              baselineModel,
                                                              equilibriumOptions,
                                                              stabilityOptions,
                                                              emitProgress);
            }
        }

        auto result = std::make_shared<BackgroundGlobalStabilitySolveResult>(std::move(rawResult));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result]() {
                                          if (window == nullptr) {
                                              return;
                                          }
                                          BackgroundSolveJobUi* jobUi = nullptr;
                                          for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                                              if (candidate.jobId == jobId) {
                                                  jobUi = &candidate;
                                                  break;
                                              }
                                          }
                                          if (jobUi != nullptr) {
                                              jobUi->running = false;
                                              jobUi->stopped = result->stoppedByUser || stopFlag->load();
                                              jobUi->failed = !result->solveOk && !jobUi->stopped;
                                          }
                                          gt::analysis::AnalysisTask* completedTask =
                                              window->findAnalysisTask(result->taskId);
                                          if (completedTask == nullptr) {
                                              if (jobUi != nullptr) {
                                                  jobUi->failed = true;
                                                  jobUi->statusText = QStringLiteral("后台整体稳定系数分析完成，但任务已不存在");
                                                  jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                                              }
                                              window->updateBackgroundSolveStatusButton();
                                              if (window->globalStabilityWindow_) {
                                                  window->globalStabilityWindow_->finishSolverConvergence(
                                                      jobUi != nullptr ? jobUi->statusText : QString());
                                              }
                                              return;
                                          }

                                          if (result->stoppedByUser || stopFlag->load()) {
                                              completedTask->runtimeStatus = QStringLiteral("pending");
                                              completedTask->runtimeMessage = QStringLiteral("用户已停止");
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台整体稳定系数分析已停止");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else if (!result->solveOk) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  result->errorMessage.isEmpty()
                                                      ? QStringLiteral("整体稳定系数分析失败。")
                                                      : result->errorMessage;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台整体稳定系数分析失败");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else {
                                              completedTask->runtimeStatus = QStringLiteral("completed");
                                              completedTask->runtimeMessage =
                                                  gt::analysis::globalStabilitySummaryText(result->stabilityResult);
                                              completedTask->hasResult = true;
                                              completedTask->globalStabilityResult = result->stabilityResult;
                                              completedTask->result =
                                                  gt::analysis::makeRuntimeResultFrame(result->referenceResult);
                                              completedTask->resultModel = result->resultModel;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台整体稳定系数分析完成");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          }

                                          if (window->globalStabilityWindow_) {
                                              window->globalStabilityWindow_->finishSolverConvergence(
                                                  jobUi != nullptr ? jobUi->statusText : completedTask->runtimeMessage);
                                          }
                                          window->refreshTaskTreeView();
                                          window->refreshSceneModelBindings();
                                          window->markProjectDirty();
                                          window->updateBackgroundSolveStatusButton();
                                          window->setStatusOverrideText(
                                              completedTask->runtimeStatus == QStringLiteral("completed")
                                                  ? QCoreApplication::translate("CGCS", "后台整体稳定系数分析完成：%1").arg(completedTask->name)
                                                  : QCoreApplication::translate("CGCS", "后台整体稳定系数分析结束：%1 | %2")
                                                        .arg(completedTask->name, completedTask->runtimeMessage));
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();
    return true;
}

bool MainWindow::startBackgroundDynamicAnalysisTask(gt::analysis::AnalysisTask& task, QString* launchError) {
    // 工具调用返回启动失败原因，避免无人响应的对话框；手动启动沿用原提示。
    const auto warn = [this, launchError](const QString& title, const QString& message) {
        if (launchError) *launchError = message;
        else QMessageBox::warning(this, title, message);
    };
    QStringList launchNotes;
    const auto inform = [this, launchError, &launchNotes](const QString& title, const QString& message) {
        if (launchError) launchNotes.append(message);
        else QMessageBox::information(this, title, message);
    };
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == QStringLiteral("analysis_dynamic") && job.taskId == task.id) {
            const QString message = QCoreApplication::translate("CGCS", "该动力时程任务已经在后台求解中。");
            if (launchError) *launchError = message;
            setStatusOverrideText(message);
            return false;
        }
    }
    if (task.dynamicOptions.analysisType == QStringLiteral("cable_rupture")
        && task.dynamicOptions.cableRuptures.empty()
        && !task.dynamicOptions.autoRuptureByStress) {
        warn(QCoreApplication::translate("CGCS", "断索动力分析"),
            QCoreApplication::translate("CGCS", "该断索分析任务没有任何断索事件，结构会保持平衡（变形为 0）。\n"
                           "请编辑任务，在断索页用下拉或“在绘图区点选”添加要切断的索单元与断裂时刻，"
                           "或勾选“自动识别断索（应力触发）”后再运行。"));
        return false;
    }
    if (task.dynamicOptions.analysisType == QStringLiteral("driven")
        && task.dynamicOptions.cableDrives.empty()
        && !(analysisBaselineModel() && gt::analysis::hasActiveDrives(*analysisBaselineModel(), task.dynamicOptions))
        && task.dynamicOptions.robotDynamics.value(QStringLiteral("motors")).toArray().isEmpty()) {
        warn(QCoreApplication::translate("CGCS", "驱动动力分析"),
            QCoreApplication::translate("CGCS", "该驱动分析任务没有任何驱动计划，结构会保持平衡（变形为 0）。\n"
                           "请在分析页的关节驱动中启用至少一个轴，或添加索原长变化计划。"));
        return false;
    }
    // A drop from rest starts with the unbalanced weight. Keep checking any
    // explicit excitation, including pulses that fail to resolve to nodal forces.
    const bool gravityRelease = task.dynamicOptions.startFromCurrentState
                                && task.options.considerSelfWeight
                                && task.dynamicOptions.loadCases.empty()
                                && task.dynamicOptions.velocityImpacts.empty();
    if (task.dynamicOptions.analysisType == QStringLiteral("impact")) {
        bool hasImpactLoad = false;
        bool hasDuration = false;
        for (const gt::analysis::DynamicLoadCase& lc : task.dynamicOptions.loadCases) {
            const bool enabledLoad =
                std::isfinite(lc.amplitude) && std::abs(lc.amplitude) > 1.0e-12
                && (!lc.sourceLoadGroupIds.empty() || !lc.nodalForces.empty());
            if (enabledLoad) {
                hasImpactLoad = true;
            }
            if (enabledLoad && lc.duration > 0.0) {
                hasDuration = true;
            }
        }
        const auto hasNonzeroRawVelocity = [](const gt::math::Vector& values) {
            for (Eigen::Index i = 0; i < values.size(); ++i) {
                if (std::isfinite(values(i)) && std::abs(values(i)) > 1.0e-12) {
                    return true;
                }
            }
            return false;
        };
        bool hasVelocityImpact = hasNonzeroRawVelocity(
            task.dynamicOptions.initialCondition.rawVelocity);
        for (const auto& velocity : task.dynamicOptions.initialCondition.nodalVelocities) {
            hasVelocityImpact =
                hasVelocityImpact
                || (std::isfinite(velocity[1]) && std::isfinite(velocity[2])
                    && std::isfinite(velocity[3])
                    && (std::abs(velocity[1]) > 1.0e-12
                        || std::abs(velocity[2]) > 1.0e-12
                        || std::abs(velocity[3]) > 1.0e-12));
        }
        for (const gt::analysis::DynamicVelocityImpact& velocity :
             task.dynamicOptions.velocityImpacts) {
            const double directionNorm =
                std::sqrt(velocity.direction[0] * velocity.direction[0]
                          + velocity.direction[1] * velocity.direction[1]
                          + velocity.direction[2] * velocity.direction[2]);
            hasVelocityImpact = hasVelocityImpact
                                || (velocity.targetId > 0 && std::isfinite(velocity.speed)
                                    && velocity.speed > 0.0 && std::isfinite(directionNorm)
                                    && directionNorm > 1.0e-12);
        }
        if (!hasImpactLoad && !hasVelocityImpact && !gravityRelease) {
            warn(QCoreApplication::translate("CGCS", "冲击模拟"),
                QCoreApplication::translate("CGCS", "该冲击任务既没有冲击荷载，也没有非零初速度。\n"
                               "请设置冲击荷载或速度冲击。自由落体可选从当前状态直接起步并开启自重。"));
            return false;
        }
        if (hasImpactLoad && !hasDuration) {
            warn(QCoreApplication::translate("CGCS", "冲击模拟"),
                QCoreApplication::translate("CGCS", "冲击荷载的作用时间为 0，脉冲不会施加。\n"
                               "请编辑任务，把冲击页的“作用时间”设为大于 0 的值后再运行。"));
            return false;
        }
    }

    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                             baseResultError.isEmpty()
                                 ? QStringLiteral("动力时程分析需要可用的分析基准模型。")
                                 : baseResultError);
        return false;
    }

    gt::analysis::AnalysisTask taskSnapshot = task;
    gt::analysis::FormFindingOptions equilibriumOptions = task.options;
    applyTopSolverAdvancedOverrides(&equilibriumOptions);
    gt::analysis::DynamicAnalysisOptions dynOptions = task.dynamicOptions;
    const gt::analysis::AnalysisTask* referencedStaticTask = nullptr;
    QString groundContactInheritanceNote;

    // 速度冲击在连续索分段前按原始模型解析为“广义节点 + 作用时刻 -> 全局平动速度增量”。
    // 一个刚体的多个子节点、旧版单元目标重复命中的同一刚体，在同一时刻只展开一次；
    // 同一节点在不同时刻可重复施加，从而与任意时刻开始的荷载冲击共同使用。
    struct PendingVelocityImpulse {
        int ownerId = 0;
        gt::math::Vector3 deltaVelocity = gt::math::Vector3::Zero();
        double applicationTime = 0.0;
    };
    std::vector<PendingVelocityImpulse> pendingVelocityImpulses;
    bool hasRawInitialVelocity = false;
    if (dynOptions.analysisType == QStringLiteral("impact")) {
        QString velocityError;
        for (Eigen::Index i = 0; i < dynOptions.initialCondition.rawVelocity.size(); ++i) {
            const double value = dynOptions.initialCondition.rawVelocity(i);
            if (!std::isfinite(value)) {
                velocityError = QStringLiteral("原始初速度向量包含非有限数值。");
                break;
            }
            hasRawInitialVelocity = hasRawInitialVelocity || std::abs(value) > 1.0e-12;
        }

        auto assignOwnerVelocity = [&](int ownerId,
                                       const gt::math::Vector3& velocity,
                                       double applicationTime,
                                       const QString& sourceLabel) {
            for (const PendingVelocityImpulse& existing : pendingVelocityImpulses) {
                const double timeScale =
                    std::max({1.0, std::abs(existing.applicationTime),
                              std::abs(applicationTime)});
                if (existing.ownerId != ownerId
                    || std::abs(existing.applicationTime - applicationTime)
                           > 1.0e-12 * timeScale) {
                    continue;
                }
                const double velocityScale =
                    std::max({1.0, existing.deltaVelocity.norm(), velocity.norm()});
                if ((existing.deltaVelocity - velocity).norm()
                    <= 1.0e-9 * velocityScale) {
                    // 旧版单元目标的共享端点或同一刚体被重复命中：同一事件只保留一次。
                    return true;
                }
                velocityError =
                    QCoreApplication::translate("CGCS", "节点/刚体 %1 在 %2 s 被多个速度冲击设置为不同速度增量。\n"
                                   "已有增量：[%3, %4, %5] m/s；%6 设置：[%7, %8, %9] m/s。\n"
                                   "请删除同一时刻的重叠目标或统一速度；不同时刻可分别设置。")
                        .arg(ownerId)
                        .arg(applicationTime, 0, 'g', 10)
                        .arg(existing.deltaVelocity.x(), 0, 'g', 8)
                        .arg(existing.deltaVelocity.y(), 0, 'g', 8)
                        .arg(existing.deltaVelocity.z(), 0, 'g', 8)
                        .arg(sourceLabel)
                        .arg(velocity.x(), 0, 'g', 8)
                        .arg(velocity.y(), 0, 'g', 8)
                        .arg(velocity.z(), 0, 'g', 8);
                return false;
            }
            pendingVelocityImpulses.push_back({ownerId, velocity, applicationTime});
            return true;
        };

        // 兼容既有脚本直接写入的 subnode 初速度，并同时消除同一刚体多子节点的倍增。
        if (velocityError.isEmpty()) {
            for (const auto& entry : dynOptions.initialCondition.nodalVelocities) {
                if (!std::isfinite(entry[0]) || !std::isfinite(entry[1])
                    || !std::isfinite(entry[2]) || !std::isfinite(entry[3])) {
                    velocityError = QStringLiteral("节点初速度包含非有限数值。");
                    break;
                }
                const int subnodeId = static_cast<int>(std::llround(entry[0]));
                if (subnodeId <= 0 || std::abs(entry[0] - static_cast<double>(subnodeId)) > 1.0e-6) {
                    velocityError = QStringLiteral("节点初速度包含无效的子节点 ID：%1。").arg(entry[0]);
                    break;
                }
                const gt::math::Vector3 velocity(entry[1], entry[2], entry[3]);
                if (velocity.norm() <= 1.0e-12) {
                    continue;
                }
                const int ownerId = baselineModel.ownerNodeIdForSubnode(subnodeId);
                if (ownerId <= 0 || baselineModel.findGeneralizedNode(ownerId) == nullptr) {
                    velocityError = QStringLiteral("节点初速度引用的子节点 %1 不在当前分析模型中。")
                                        .arg(subnodeId);
                    break;
                }
                if (!assignOwnerVelocity(
                        ownerId, velocity, 0.0, QStringLiteral("节点初速度"))) {
                    break;
                }
            }
        }

        if (velocityError.isEmpty()) {
            for (const gt::analysis::DynamicVelocityImpact& impact : dynOptions.velocityImpacts) {
                if (impact.targetId <= 0 || !std::isfinite(impact.speed)
                    || impact.speed < 0.0 || !std::isfinite(impact.applicationTime)
                    || impact.applicationTime < 0.0) {
                    velocityError = QStringLiteral("速度冲击包含无效的目标、速度或作用时刻。");
                    break;
                }
                const double endTimeTolerance =
                    1.0e-12 * std::max({1.0, std::abs(dynOptions.totalTime),
                                        std::abs(impact.applicationTime)});
                if (impact.applicationTime > dynOptions.totalTime + endTimeTolerance) {
                    velocityError =
                        QStringLiteral("速度冲击目标 %1 的作用时刻 %2 s 超出分析总时长 %3 s。")
                            .arg(impact.targetId)
                            .arg(impact.applicationTime, 0, 'g', 10)
                            .arg(dynOptions.totalTime, 0, 'g', 10);
                    break;
                }
                if (impact.speed <= 1.0e-12) {
                    continue;
                }
                const double directionNorm =
                    std::sqrt(impact.direction[0] * impact.direction[0]
                              + impact.direction[1] * impact.direction[1]
                              + impact.direction[2] * impact.direction[2]);
                if (!std::isfinite(directionNorm) || directionNorm <= 1.0e-12) {
                    velocityError = QStringLiteral("速度冲击目标 %1 的方向向量为零或包含无效数值。")
                                        .arg(impact.targetId);
                    break;
                }
                const gt::math::Vector3 velocity(impact.speed * impact.direction[0] / directionNorm,
                                                 impact.speed * impact.direction[1] / directionNorm,
                                                 impact.speed * impact.direction[2] / directionNorm);
                std::unordered_set<int> targetOwnerIds;
                if (impact.targetKind == gt::analysis::DynamicVelocityTargetKind::Node) {
                    const gt::model::GeneralizedNode* node =
                        baselineModel.findGeneralizedNode(impact.targetId);
                    if (node == nullptr || node->subnodes.empty()) {
                        velocityError = QStringLiteral("速度冲击引用的节点/刚体 %1 不在当前分析模型中。")
                                            .arg(impact.targetId);
                        break;
                    }
                    targetOwnerIds.insert(node->id);
                } else if (impact.targetKind
                           == gt::analysis::DynamicVelocityTargetKind::Element) {
                    const gt::model::Element* element = baselineModel.findElement(impact.targetId);
                    if (element == nullptr || element->subnodeIds.empty()) {
                        velocityError = QStringLiteral("速度冲击引用的单元 %1 不在当前分析模型中。")
                                            .arg(impact.targetId);
                        break;
                    }
                    for (int subnodeId : element->subnodeIds) {
                        const int ownerId = baselineModel.ownerNodeIdForSubnode(subnodeId);
                        if (ownerId > 0) {
                            targetOwnerIds.insert(ownerId);
                        }
                    }
                    if (targetOwnerIds.empty()) {
                        velocityError = QStringLiteral("速度冲击单元 %1 没有可参与动力分析的节点。")
                                            .arg(impact.targetId);
                        break;
                    }
                } else if (impact.targetKind
                           == gt::analysis::DynamicVelocityTargetKind::BeamElement) {
                    const gt::model::BeamElement* beam =
                        baselineModel.findBeamElement(impact.targetId);
                    if (beam == nullptr || !beam->enabled) {
                        velocityError = QStringLiteral("速度冲击引用的梁单元 %1 不在当前分析模型中。")
                                            .arg(impact.targetId);
                        break;
                    }
                    for (int subnodeId : {beam->startSubnodeId, beam->endSubnodeId}) {
                        const int ownerId = baselineModel.ownerNodeIdForSubnode(subnodeId);
                        if (ownerId > 0) {
                            targetOwnerIds.insert(ownerId);
                        }
                    }
                    if (targetOwnerIds.empty()) {
                        velocityError = QStringLiteral("速度冲击梁单元 %1 没有可参与动力分析的端节点。")
                                            .arg(impact.targetId);
                        break;
                    }
                } else {
                    velocityError = QStringLiteral("速度冲击目标 %1 的类型无效。").arg(impact.targetId);
                    break;
                }
                for (int ownerId : targetOwnerIds) {
                    if (!assignOwnerVelocity(
                            ownerId,
                            velocity,
                            impact.applicationTime,
                            impact.targetKind == gt::analysis::DynamicVelocityTargetKind::Element
                                ? QStringLiteral("单元 %1").arg(impact.targetId)
                                : (impact.targetKind
                                           == gt::analysis::DynamicVelocityTargetKind::BeamElement
                                       ? QStringLiteral("梁单元 %1").arg(impact.targetId)
                                       : QStringLiteral("节点/刚体 %1").arg(impact.targetId)))) {
                        break;
                    }
                }
                if (!velocityError.isEmpty()) {
                    break;
                }
            }
        }

        if (!velocityError.isEmpty()) {
            warn(QStringLiteral("速度冲击"), velocityError);
            return false;
        }
    }

    // 静力平衡起步：强制引用一个已求解的静力任务作为初始状态（不再内部重解基准
    // 平衡）；其收敛解直接作为动力起点，静力荷载工况随之完全继承。
    if (!dynOptions.startFromCurrentState) {
        for (const gt::analysis::AnalysisTask& candidate : analysisTaskState_.tasks) {
            if (candidate.id == dynOptions.baseStaticTaskId
                && candidate.typeKey == QStringLiteral("static")) {
                referencedStaticTask = &candidate;
                break;
            }
        }
        if (referencedStaticTask == nullptr || !referencedStaticTask->hasResult
            || referencedStaticTask->runtimeStatus != QStringLiteral("completed")
            || referencedStaticTask->result.exitFlag <= 0
            || referencedStaticTask->result.solution.size() == 0) {
            warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                QCoreApplication::translate("CGCS", "\"从静力工况起步\"需要一个已求解收敛的静力分析任务作为初始状态。\n"
                               "请先创建并求解一个静力分析任务，然后在动力任务对话框的"
                               "\"初始静力工况\"中选择它；\n"
                               "若希望不解平衡直接起步（自由释放类工况），请把起步状态改为"
                               "\"以当前状态直接起步\"。"));
            return false;
        }
        baseResult = referencedStaticTask->result;
        // 荷载工况完全继承所选静力任务（保证初始平衡态与动力恒载一致）。
        equilibriumOptions.activeLoadGroupIds = referencedStaticTask->options.activeLoadGroupIds;
        equilibriumOptions.considerLoads = referencedStaticTask->options.considerLoads;
        equilibriumOptions.loadGroupFactors = referencedStaticTask->options.loadGroupFactors;
        equilibriumOptions.considerSelfWeight = referencedStaticTask->options.considerSelfWeight;
        taskSnapshot.options.considerSelfWeight = referencedStaticTask->options.considerSelfWeight;
        // 静力解靠地面支承时，动力必须同样考虑地面，否则 t=0 即失去支承整体下坠。
        // 写回任务本身，使对话框与后处理（地面反力显示）和实际求解口径一致。
        if (referencedStaticTask->options.considerGroundContact
            && baselineModel.groundContactOptions().enabled
            && !dynOptions.considerGroundContact) {
            dynOptions.considerGroundContact = true;
            task.dynamicOptions.considerGroundContact = true;
            taskSnapshot.dynamicOptions.considerGroundContact = true;
            markProjectDirty();
            groundContactInheritanceNote =
                QCoreApplication::translate("CGCS", "初始静力工况“%1”考虑了地面接触，动力分析已自动继承地面接触"
                               "（否则结构起步即失去地面支承）。")
                    .arg(referencedStaticTask->name.trimmed().isEmpty()
                             ? QStringLiteral("静力任务 %1").arg(referencedStaticTask->id)
                             : referencedStaticTask->name);
        }
    }

    // 连续索摩擦：静力起步时先在连续索模型上应用平衡坐标，再拆段并烘焙各段原长。
    // 这个顺序还能保留静力工况的自重节点分配；若先拆段再应用坐标，GuiModel 会按各
    // 索段端点重算自重，改变原静力荷载向量。无摩擦基准按平衡态段长比例继承同一轴力；
    // 摩擦基准把最终 slip 写入相邻段原长。动力随后统一以零 slip 起步。
    if (dynOptions.considerCableFriction) {
        const bool frictionStaticBase =
            !dynOptions.startFromCurrentState && referencedStaticTask != nullptr
            && gt::analysis::normalizedStaticFrictionMode(
                   referencedStaticTask->staticResult.frictionMode)
                   == QStringLiteral("enabled");
        // 摩擦静力保存的 slip 是相对于未变形连续索的初始分段原长定义的；平衡坐标
        // 应用后仍需保留这份参考模型，避免把 slip 叠加到已按平衡态重分配的原长上。
        std::optional<gt::model::GuiModel> frictionRestLengthReferenceModel;
        if (frictionStaticBase) {
            frictionRestLengthReferenceModel.emplace(baselineModel);
        }
        if (!dynOptions.startFromCurrentState && referencedStaticTask != nullptr) {
            QString equilibriumApplyError;
            if (!applyFormFindingResultForPreview(baselineModel,
                                                  referencedStaticTask->result,
                                                  &equilibriumApplyError)) {
                warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                    equilibriumApplyError.isEmpty()
                        ? QStringLiteral("无法把所选静力平衡状态应用到连续索模型。")
                        : equilibriumApplyError);
                return false;
            }
        }

        gt::model::GuiModel segmentedModel;
        std::vector<gt::analysis::FrictionalCableDefinition> frictionalCables;
        QString frictionError;
        if (!gt::analysis::StaticFrictionAnalysisService::prepareDynamicFrictionModel(
                baselineModel,
                dynOptions.cableFrictionMu,
                &segmentedModel,
                &frictionalCables,
                &frictionError)) {
            warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                                 frictionError.isEmpty()
                                     ? QStringLiteral("连续索摩擦模型准备失败。")
                                     : frictionError);
            return false;
        }
        if (frictionalCables.empty()) {
            warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                QCoreApplication::translate("CGCS", "已勾选连续索摩擦，但模型中没有可滑移的连续索。\n"
                               "需要跨 3 个及以上节点的 type1 索单元（可用\"合索\"把分段索"
                               "合并为连续索）。"));
            return false;
        }
        if (!dynOptions.startFromCurrentState && referencedStaticTask != nullptr) {
            const gt::analysis::AnalysisTask::StaticFrictionStepResult* frictionState = nullptr;
            if (frictionStaticBase) {
                if (referencedStaticTask->staticResult.frictionSteps.empty()) {
                    warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                        QStringLiteral("所选摩擦静力工况没有保存最终滑移状态。请重新运行该静力任务后再启动动力分析。"));
                    return false;
                }
                frictionState = &referencedStaticTask->staticResult.frictionSteps.back();
            }

            int bakedSegmentCount = 0;
            QString bakeError;
            if (!gt::analysis::StaticFrictionAnalysisService::
                    bakeDynamicFrictionRestLengthsAtEquilibrium(&segmentedModel,
                                                                &frictionalCables,
                                                                frictionState,
                                                                &bakedSegmentCount,
                                                                &bakeError,
                                                                frictionRestLengthReferenceModel.has_value()
                                                                    ? &*frictionRestLengthReferenceModel
                                                                    : nullptr)) {
                warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                    bakeError.isEmpty()
                        ? QStringLiteral("无法将静力平衡状态写入连续索分段原长。")
                        : bakeError);
                return false;
            }
            if (bakedSegmentCount <= 0) {
                warn(QCoreApplication::translate("CGCS", "动力时程分析"),
                                     QStringLiteral("连续索分段原长烘焙未更新任何索段。"));
                return false;
            }
        }
        baselineModel = segmentedModel;
        dynOptions.frictionalCables = std::move(frictionalCables);
    }

    bool hasResolvedVelocityImpact = hasRawInitialVelocity;
    if (dynOptions.analysisType == QStringLiteral("impact")) {
        // 持久化输入保留在 velocityImpacts；求解器只接收按最终模型解析出的运行期事件。
        dynOptions.initialCondition.nodalVelocities.clear();
        dynOptions.resolvedVelocityImpulses.clear();
        std::unordered_set<int> referencedVelocityOwnerIds;
        for (const PendingVelocityImpulse& pending : pendingVelocityImpulses) {
            const int ownerId = pending.ownerId;
            const gt::math::Vector3& velocity = pending.deltaVelocity;
            if (!velocity.allFinite() || velocity.norm() <= 1.0e-12) {
                continue;
            }
            const gt::model::GeneralizedNode* node = baselineModel.findGeneralizedNode(ownerId);
            if (node == nullptr || node->subnodes.empty()) {
                warn(QStringLiteral("速度冲击"),
                    QStringLiteral("连续索/初始状态处理后找不到速度目标节点/刚体 %1。")
                        .arg(ownerId));
                return false;
            }
            // 速度目标本身也必须让孤立节点/刚体进入动力建表。刚体加入全部所属子节点，
            // 以保留其平动/转动求解类型；事件仍只通过一个代表点写入，避免倍增。
            if (referencedVelocityOwnerIds.insert(ownerId).second) {
                for (const gt::model::Subnode& subnode : node->subnodes) {
                    if (subnode.id > 0) {
                        equilibriumOptions.additionalReferencedSubnodeIds.push_back(subnode.id);
                    }
                }
            }
            int representativeSubnodeId = 0;
            for (const gt::model::Subnode& subnode : node->subnodes) {
                if (subnode.active) {
                    representativeSubnodeId = subnode.id;
                    break;
                }
            }
            if (representativeSubnodeId <= 0) {
                representativeSubnodeId = node->subnodes.front().id;
            }
            gt::analysis::DynamicNodalVelocityImpulse resolved;
            resolved.subnodeId = representativeSubnodeId;
            resolved.deltaVelocity = {velocity.x(), velocity.y(), velocity.z()};
            resolved.applicationTime = pending.applicationTime;
            dynOptions.resolvedVelocityImpulses.push_back(resolved);
            hasResolvedVelocityImpact = true;
        }
        std::sort(dynOptions.resolvedVelocityImpulses.begin(),
                  dynOptions.resolvedVelocityImpulses.end(),
                  [](const gt::analysis::DynamicNodalVelocityImpulse& lhs,
                     const gt::analysis::DynamicNodalVelocityImpulse& rhs) {
                      if (lhs.applicationTime != rhs.applicationTime) {
                          return lhs.applicationTime < rhs.applicationTime;
                      }
                      return lhs.subnodeId < rhs.subnodeId;
                  });
    }

    // 冲击模拟：把冲击荷载工况引用（sourceLoadGroupIds）解析成节点集中力 nodalForces。
    // 空间分布来自这些静力荷载工况内的点荷载，随后由动力服务按脉冲时间函数施加。
    // 仅解析点荷载；工况若含线/面等其他荷载类型，提示用户它们未被计入。
    if (dynOptions.analysisType == QStringLiteral("impact")) {
        bool hasUnsupportedLoads = false;
        bool requestedImpactLoad = false;
        double totalMagnitude = 0.0;
        for (gt::analysis::DynamicLoadCase& lc : dynOptions.loadCases) {
            requestedImpactLoad = requestedImpactLoad || !lc.sourceLoadGroupIds.empty()
                                  || !lc.nodalForces.empty();
            const double amplitudeScale = std::isfinite(lc.amplitude)
                                              ? std::abs(lc.amplitude)
                                              : 0.0;
            for (const auto& force : lc.nodalForces) {
                if (std::isfinite(force[1]) && std::isfinite(force[2])
                    && std::isfinite(force[3])) {
                    totalMagnitude += amplitudeScale
                                      * std::sqrt(force[1] * force[1]
                                                  + force[2] * force[2]
                                                  + force[3] * force[3]);
                }
            }
            if (lc.sourceLoadGroupIds.empty()) {
                continue;
            }
            std::unordered_map<int, gt::math::Vector3> accumulated;
            for (int groupId : lc.sourceLoadGroupIds) {
                for (const gt::model::PointLoad& load : baselineModel.loads()) {
                    if (load.groupId != groupId) {
                        continue;
                    }
                    auto [it, inserted] =
                        accumulated.emplace(load.targetSubnodeId, gt::math::Vector3::Zero());
                    (void)inserted;
                    it->second += load.preciseForce;
                }
                const auto groupHasOtherLoads = [groupId](const auto& container) {
                    for (const auto& item : container) {
                        if (item.groupId == groupId) {
                            return true;
                        }
                    }
                    return false;
                };
                if (groupHasOtherLoads(baselineModel.lineLoads())
                    || groupHasOtherLoads(baselineModel.surfaceLoads())
                    || groupHasOtherLoads(baselineModel.temperatureLoads())
                    || groupHasOtherLoads(baselineModel.inflationLoads())) {
                    hasUnsupportedLoads = true;
                }
            }
            for (const auto& [subnodeId, force] : accumulated) {
                lc.nodalForces.push_back(
                    std::array<double, 4>{static_cast<double>(subnodeId), force.x(), force.y(),
                                          force.z()});
                totalMagnitude += amplitudeScale * force.norm();
            }
        }
        if (totalMagnitude <= 0.0) {
            if (!hasResolvedVelocityImpact && !gravityRelease) {
                warn(QCoreApplication::translate("CGCS", "冲击模拟"),
                    QCoreApplication::translate("CGCS", "所选冲击荷载工况没有可解析的节点集中力，且没有有效初速度。\n"
                                   "请确认荷载工况内包含节点集中力，或添加速度冲击。"));
                return false;
            }
            if (requestedImpactLoad) {
                inform(QCoreApplication::translate("CGCS", "冲击模拟"),
                    QCoreApplication::translate("CGCS", "所选冲击荷载工况没有可解析的非零节点集中力；"
                                   "本次将仅施加速度冲击。"));
            }
        }
        if (hasUnsupportedLoads) {
            inform(QCoreApplication::translate("CGCS", "冲击模拟"),
                QCoreApplication::translate("CGCS", "所选冲击荷载工况包含线荷载/面荷载/温度/充气等非集中力荷载，"
                               "冲击模拟当前仅施加其中的节点集中力，其余荷载类型不计入冲击脉冲。"));
        }
    }

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台求解中...");
    task.hasResult = false;
    task.dynamicResult = gt::analysis::DynamicAnalysisResult();
    task.staticResult = gt::analysis::AnalysisTask::StaticResult();
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskSnapshot.id;
    job.jobKind = QStringLiteral("analysis_dynamic");
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("Dynamic %1").arg(taskSnapshot.id)
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台动力时程分析 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台动力时程分析启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for time integration");
    job.xLabel = QStringLiteral("时间步");
    job.yLabel = QStringLiteral("进度");
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台动力时程分析已启动：%1").arg(job.taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 taskSnapshot,
                 baseResult,
                 baselineModel,
                 equilibriumOptions,
                 dynOptions,
                 launchNotes,
                 groundContactInheritanceNote]() mutable {
        QElapsedTimer progressClock;
        progressClock.start();
        auto emitProgress =
            [window, globalStop, stopFlag, jobId, &progressClock](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                // 内部子步只需定期刷新界面，保留逐步取消检查。
                if (window != nullptr && (stepIndex <= 1 || stepIndex == totalSteps || progressClock.elapsed() >= 50)) {
                    progressClock.restart();
                    QMetaObject::invokeMethod(window.data(),
                                              [window, jobId, statusText, summaryText, stepIndex,
                                               totalSteps, xValue, yValue, hasPoint, resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(
                                                          jobId, statusText, summaryText, stepIndex,
                                                          totalSteps, xValue, yValue, hasPoint,
                                                          resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundDynamicSolveResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0, 0, 0.0, 0.0, false, false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
            } else {
                emitProgress(QStringLiteral("后台动力时程分析开始..."),
                             QStringLiteral("Solver queue: running"), 0, 0, 0.0, 0.0, false, false);
                rawResult = runBackgroundDynamicSolve(taskSnapshot, baseResult, baselineModel,
                                                      equilibriumOptions, dynOptions, emitProgress);
                for (const auto& note : launchNotes) rawResult.dynamicResult.warnings.push_back(note);
                if (!groundContactInheritanceNote.isEmpty()) {
                    rawResult.dynamicResult.warnings.push_back(groundContactInheritanceNote);
                }
            }
        }

        auto result = std::make_shared<BackgroundDynamicSolveResult>(std::move(rawResult));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result]() {
                if (window == nullptr) {
                    return;
                }
                BackgroundSolveJobUi* jobUi = nullptr;
                for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                    if (candidate.jobId == jobId) {
                        jobUi = &candidate;
                        break;
                    }
                }
                if (jobUi != nullptr) {
                    jobUi->running = false;
                    jobUi->stopped = result->stoppedByUser || stopFlag->load();
                    jobUi->failed = (!result->solveOk || !result->dynamicResult.completed) && !jobUi->stopped;
                }
                gt::analysis::AnalysisTask* completedTask = window->findAnalysisTask(result->taskId);
                if (completedTask == nullptr) {
                    if (jobUi != nullptr) {
                        jobUi->failed = true;
                        jobUi->statusText = QStringLiteral("后台动力时程分析完成，但任务已不存在");
                        jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                    }
                    window->updateBackgroundSolveStatusButton();
                    return;
                }

                if (result->stoppedByUser || stopFlag->load()) {
                    completedTask->runtimeStatus = QStringLiteral("pending");
                    completedTask->runtimeMessage = QStringLiteral("用户已停止");
                    if (jobUi != nullptr) {
                        jobUi->statusText = QStringLiteral("后台动力时程分析已停止");
                        jobUi->summaryText = completedTask->runtimeMessage;
                    }
                } else if (!result->solveOk) {
                    completedTask->runtimeStatus = QStringLiteral("failed");
                    completedTask->runtimeMessage = result->errorMessage.isEmpty()
                                                        ? QStringLiteral("动力时程分析失败。")
                                                        : result->errorMessage;
                    if (jobUi != nullptr) {
                        jobUi->statusText = QStringLiteral("后台动力时程分析失败");
                        jobUi->summaryText = completedTask->runtimeMessage;
                    }
                } else {
                    completedTask->staticResult = std::move(result->staticResult);
                    completedTask->dynamicResult = std::move(result->dynamicResult);
                    completedTask->result = std::move(result->finalResult);
                    completedTask->resultModel = std::move(result->finalModel);
                    completedTask->hasResult = !completedTask->staticResult.steps.empty();
                    completedTask->runtimeStatus =
                        completedTask->dynamicResult.completed ? QStringLiteral("completed") : QStringLiteral("failed");
                    completedTask->runtimeMessage =
                        QStringLiteral("积分步 %1/%2 | 步长 %3 s | %4")
                            .arg(completedTask->dynamicResult.completedSteps)
                            .arg(completedTask->dynamicResult.totalSteps)
                            .arg(completedTask->dynamicResult.timeStepUsed > 0.0
                                     ? completedTask->dynamicResult.timeStepUsed
                                     : completedTask->dynamicOptions.timeStep,
                                 0, 'g', 4)
                            .arg(completedTask->dynamicResult.integratorUsed);
                    if (!completedTask->dynamicResult.completed && !completedTask->dynamicResult.warnings.empty()) {
                        const auto& notes = completedTask->dynamicResult.warnings;
                        const auto failure = std::find_if(notes.rbegin(), notes.rend(), [](const QString& note) {
                            return note.contains(QStringLiteral("仍未收敛")) || note.contains(QStringLiteral("失败"));
                        });
                        completedTask->runtimeMessage +=
                            QStringLiteral(" | %1").arg(failure == notes.rend() ? notes.back() : *failure);
                    }
                    // 断索完成但在自由自由度上无释放力（两端约束/索力为零）：明确提示，
                    // 避免误以为是 bug。
                    for (const QString& w : completedTask->dynamicResult.warnings) {
                        if (w.contains(QStringLiteral("释放的力≈0"))) {
                            completedTask->runtimeMessage += QStringLiteral(" | %1").arg(w);
                            break;
                        }
                    }
                    if (jobUi != nullptr) {
                        jobUi->statusText = completedTask->dynamicResult.completed
                                                ? QStringLiteral("后台动力时程分析完成")
                                                : QStringLiteral("后台动力时程分析中止（未收敛，请减小 dt）");
                        jobUi->summaryText = completedTask->runtimeMessage;
                    }
                }

                if (window->solveMonitorDialog_ != nullptr
                    && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                    window->solveMonitorDialog_->setTaskRunning(false);
                    if (jobUi != nullptr) {
                        window->solveMonitorDialog_->setStatusText(jobUi->statusText);
                        window->solveMonitorDialog_->setSummaryText(jobUi->summaryText);
                    }
                }
                window->refreshTaskTreeView();
                window->refreshSceneModelBindings();
                window->markProjectDirty();
                window->updateBackgroundSolveStatusButton();
                window->setStatusOverrideText(
                    completedTask->runtimeStatus == QStringLiteral("completed")
                        ? QCoreApplication::translate("CGCS", "后台动力时程分析完成：%1").arg(completedTask->name)
                        : QCoreApplication::translate("CGCS", "后台动力时程分析结束：%1 | %2")
                              .arg(completedTask->name, completedTask->runtimeMessage));
            },
            Qt::QueuedConnection);
        }
    }).detach();
    return true;
}

bool MainWindow::executeStaticAnalysisTask(gt::analysis::AnalysisTask& task) {
    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        if (baseResultError.isEmpty()) {
            ensureAnalysisPrerequisite(QStringLiteral("Static Analysis"));
        } else {
            QMessageBox::warning(this,
                                 QStringLiteral("Static Analysis"),
                                 baseResultError);
        }
        return false;
    }
    const bool requestedLoadStepping = task.staticResult.loadSteppingEnabled;
    const int requestedStepCount = task.staticResult.stepCount;
    const int requestedSteppedLoadGroupId = task.staticResult.steppedLoadGroupId;
    std::vector<int> requestedSteppedLoadGroupIds = task.staticResult.steppedLoadGroupIds;
    if (requestedSteppedLoadGroupIds.empty() && requestedSteppedLoadGroupId > 0) {
        requestedSteppedLoadGroupIds.push_back(requestedSteppedLoadGroupId);
    }
    const QString requestedFrictionMode =
        gt::analysis::normalizedStaticFrictionMode(task.staticResult.frictionMode);
    const double requestedGlobalFrictionMu = std::max(0.0, task.staticResult.globalFrictionMu);
    const bool requestedAutoFrictionSubstepping =
        task.staticResult.autoFrictionSubsteppingEnabled;
    const bool requestedInheritFrictionState =
        task.staticResult.inheritFrictionStateAcrossLoadSteps;
    const gt::analysis::DrivenResponseCurveConfig preservedCurveConfig =
        isStaticResponseCurveConfigValid(task.staticResult.responseCurveConfig)
            ? task.staticResult.responseCurveConfig
            : defaultStaticResponseCurveConfig();

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasResult = false;
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    task.staticResult = gt::analysis::AnalysisTask::StaticResult();
    task.staticResult.responseCurveConfig = preservedCurveConfig;
    refreshTaskTreeView();
    updateSelectionStatusText();

    gt::analysis::FormFindingOptions options = task.options;
    applyTopSolverAdvancedOverrides(&options);
    options.considerLoads = task.options.considerLoads
                             && !task.options.activeLoadGroupIds.empty();
    options.considerGroundContact =
        task.options.considerGroundContact && baselineModel.groundContactOptions().enabled;
    options.iterationCallback = {};

    gt::analysis::AnalysisTask::StaticResult staticResult;
    staticResult.loadSteppingEnabled = requestedLoadStepping || requestedStepCount > 1;
    staticResult.stepCount =
        staticResult.loadSteppingEnabled ? std::max(2, requestedStepCount) : 1;
    staticResult.steppedLoadGroupIds = requestedSteppedLoadGroupIds;
    staticResult.steppedLoadGroupId =
        !staticResult.steppedLoadGroupIds.empty() ? staticResult.steppedLoadGroupIds.front() : 0;
    QStringList steppedGroupNames;
    for (int groupId : staticResult.steppedLoadGroupIds) {
        const gt::model::LoadGroup* steppedGroup = baselineModel.findLoadGroup(groupId);
        if (steppedGroup != nullptr) {
            steppedGroupNames.push_back(steppedGroup->name);
        }
    }
    staticResult.responseXAxisLabel = steppedGroupNames.empty()
                                 ? QStringLiteral("The selected base form-finding task is unavailable. Please reselect it.")
                                          : QStringLiteral("Load factor of %1")
                                                .arg(steppedGroupNames.join(QStringLiteral(", ")));
    staticResult.responseCurveConfig = preservedCurveConfig;
    staticResult.referenceModel = baselineModel;
    staticResult.frictionMode = requestedFrictionMode;
    staticResult.globalFrictionMu = requestedGlobalFrictionMu;
    staticResult.autoFrictionSubsteppingEnabled =
        requestedFrictionMode == QStringLiteral("enabled") && requestedAutoFrictionSubstepping;
    staticResult.inheritFrictionStateAcrossLoadSteps =
        requestedFrictionMode == QStringLiteral("enabled") && requestedInheritFrictionState;

    if (staticResult.loadSteppingEnabled) {
        std::vector<int> activeSteppedGroups;
        for (int groupId : staticResult.steppedLoadGroupIds) {
            if (std::find(task.options.activeLoadGroupIds.begin(),
                          task.options.activeLoadGroupIds.end(),
                          groupId) != task.options.activeLoadGroupIds.end()) {
                activeSteppedGroups.push_back(groupId);
            }
        }
        staticResult.steppedLoadGroupIds = std::move(activeSteppedGroups);
        staticResult.steppedLoadGroupId =
            !staticResult.steppedLoadGroupIds.empty() ? staticResult.steppedLoadGroupIds.front() : 0;
        QStringList activeSteppedGroupNames;
        for (int groupId : staticResult.steppedLoadGroupIds) {
            const gt::model::LoadGroup* steppedGroup = baselineModel.findLoadGroup(groupId);
            if (steppedGroup != nullptr) {
                activeSteppedGroupNames.push_back(steppedGroup->name);
            }
        }
        staticResult.responseXAxisLabel = activeSteppedGroupNames.empty()
                                 ? QStringLiteral("The selected base form-finding task is unavailable. Please reselect it.")
                                              : QStringLiteral("Load factor of %1")
                                                    .arg(activeSteppedGroupNames.join(QStringLiteral(", ")));
        if (staticResult.steppedLoadGroupIds.empty()) {
            staticResult.loadSteppingEnabled = false;
            staticResult.stepCount = 1;
            staticResult.steppedLoadGroupId = 0;
            staticResult.steppedLoadGroupIds.clear();
            staticResult.responseXAxisLabel = QStringLiteral("Load factor");
        }
    }

    beginSolveMonitorSession(QStringLiteral("Static Analysis"),
                             QStringLiteral("Initializing solver"),
                             staticResult.loadSteppingEnabled
                                 ? QStringLiteral("The selected base form-finding task is unavailable. Please reselect it.")
                                 : QStringLiteral("Summary: waiting for iterations"),
                             QStringLiteral("Iteration"),
                             QStringLiteral("RMS residual"),
                             true,
                             staticResult.loadSteppingEnabled);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();

    QApplication::setOverrideCursor(Qt::WaitCursor);
    gt::analysis::FormFindingResult finalResult;
    gt::model::GuiModel finalModel;
    QString solverError;
    bool solveOk = true;
    const auto makeStageCallback =
        [monitor](const QString& prefix = QString()) {
            return [monitor, prefix](const QString& stage, double elapsedMs) {
                if (monitor == nullptr) {
                    return;
                }
                QString label = stage;
                if (stage == QStringLiteral("build_tables")) {
                    label = QCoreApplication::translate("CGCS", "求解迭代");
                } else if (stage == QStringLiteral("build_casadi_system")) {
                    label = QCoreApplication::translate("CGCS", "求解迭代");
                } else if (stage == QStringLiteral("build_friction_options")) {
                    label = QCoreApplication::translate("CGCS", "构造摩擦接触状态");
                } else if (stage == QStringLiteral("apply_load_step")) {
                    label = QCoreApplication::translate("CGCS", "求解迭代");
                } else if (stage == QStringLiteral("build_frictional_casadi_system")) {
                    label = QCoreApplication::translate("CGCS", "求解迭代");
                } else if (stage == QStringLiteral("solve")) {
                    label = QCoreApplication::translate("CGCS", "求解迭代");
                }
                const QString prefixText = prefix.trimmed().isEmpty()
                                               ? QString()
                                               : prefix.trimmed() + QStringLiteral(" | ");
                monitor->setStatusText(prefixText + label);
                monitor->setSummaryText(QStringLiteral("dL %1 | target length %2 | RMS residual %3")
                                            .arg(prefixText,
                                                 label,
                                                 QString::number(elapsedMs, 'f', 1)));
                QCoreApplication::processEvents();
            };
        };
    try {
        if (requestedFrictionMode == QStringLiteral("enabled")) {
            gt::analysis::StaticFrictionAnalysisService::Options frictionOptions;
            frictionOptions.formFindingOptions = options;
            frictionOptions.baseResult = baseResult;
            frictionOptions.baselineModel = baselineModel;
            frictionOptions.loadSteppingEnabled = staticResult.loadSteppingEnabled;
            frictionOptions.stepCount = staticResult.stepCount;
            frictionOptions.steppedLoadGroupId = staticResult.steppedLoadGroupId;
            frictionOptions.steppedLoadGroupIds = staticResult.steppedLoadGroupIds;
            frictionOptions.globalFrictionMu = requestedGlobalFrictionMu;
            frictionOptions.autoSubsteppingEnabled = staticResult.autoFrictionSubsteppingEnabled;
            frictionOptions.inheritStateAcrossLoadSteps =
                staticResult.inheritFrictionStateAcrossLoadSteps;
            frictionOptions.responseCurveConfig = staticResult.responseCurveConfig;
            auto frictionMonitorThrottle = std::make_shared<MonitorUpdateThrottle>();
            frictionOptions.stepStageCallback =
                [monitor, makeStageCallback](int parentStepIndex,
                                             int totalStepCount,
                                             double loadFactor,
                                             const QString& stage,
                                             double elapsedMs) {
                    if (monitor == nullptr) {
                        return;
                    }
                    const QString prefix =
                        QStringLiteral("Friction step %1/%2 | factor %3")
                            .arg(parentStepIndex)
                            .arg(totalStepCount)
                            .arg(loadFactor, 0, 'g', 6);
                    makeStageCallback(prefix)(stage, elapsedMs);
            };
            const QString frictionSolverAlgorithm = frictionOptions.formFindingOptions.solverAlgorithm;
            frictionOptions.stepIterationCallback =
                [monitor,
                 frictionMonitorThrottle,
                 frictionSolverAlgorithm](int parentStepIndex,
                                          int totalStepCount,
                                          double loadFactor,
                                          const gt::analysis::FormFindingIteration& iteration) {
                    if (monitor != nullptr) {
                        monitor->appendStepPoint(parentStepIndex,
                                                 totalStepCount,
                                                 static_cast<double>(iteration.iteration),
                                                 iteration.residualNorm);
                        if (frictionMonitorThrottle->shouldUpdate(iteration.iteration)) {
                            monitor->setStatusText(
                                QStringLiteral("Friction step %1/%2 | factor %3 | iter %4")
                                    .arg(parentStepIndex)
                                    .arg(totalStepCount)
                                    .arg(loadFactor, 0, 'g', 6)
                                    .arg(iteration.iteration));
                            monitor->setSummaryText(
                                formFindingIterationSummaryText(iteration, frictionSolverAlgorithm));
                            QCoreApplication::processEvents();
                        }
                    }
                    return monitor != nullptr && monitor->stopRequested();
                };
            gt::analysis::StaticFrictionAnalysisService::Result frictionResult =
                gt::analysis::StaticFrictionAnalysisService::run(task, frictionOptions);
            staticResult = std::move(frictionResult.staticResult);
            finalResult = frictionResult.finalResult;
            finalModel = std::move(frictionResult.finalModel);
            if (!frictionResult.ok && frictionResult.stoppedByUser) {
                finalResult.exitFlag = -2;
            } else if (!frictionResult.ok && finalResult.exitFlag == 0) {
                finalResult.exitFlag = -1;
            }
            if (!frictionResult.errorMessage.isEmpty()) {
                throw std::runtime_error(frictionResult.errorMessage.toLocal8Bit().constData());
            }
        } else if (!staticResult.loadSteppingEnabled) {
            gt::model::GuiModel workingModel = baselineModel;
            const gt::analysis::SolverTables baseTables =
                gt::analysis::FormFindingModelBuilder::build(workingModel, options);
            const gt::math::Vector rebasedInitialState =
                rebaseFormFindingStateToCurrentTables(baseResult, baseTables);
            if (rebasedInitialState.size() > 0) {
                options.initialGuess = rebasedInitialState;
            }
            auto monitorThrottle = std::make_shared<MonitorUpdateThrottle>();
            const QString monitorSolverAlgorithm = options.solverAlgorithm;
            auto activeHomotopyValue = std::make_shared<double>(std::numeric_limits<double>::quiet_NaN());
            options.iterationCallback =
                [monitor,
                 monitorThrottle,
                 monitorSolverAlgorithm,
                 activeHomotopyValue](const gt::analysis::FormFindingIteration& iteration) {
                if (monitor != nullptr) {
                    appendFormFindingMonitorPoint(monitor,
                                                  iteration,
                                                  monitorSolverAlgorithm,
                                                  activeHomotopyValue.get());
                    if (monitorThrottle->shouldUpdate(iteration.iteration)) {
                        monitor->setStatusText(QStringLiteral("Iteration %1").arg(iteration.iteration));
                        monitor->setSummaryText(formFindingIterationSummaryText(iteration, monitorSolverAlgorithm));
                        QCoreApplication::processEvents();
                    }
                }
                return monitor != nullptr && monitor->stopRequested();
            };
            options.stageCallback = makeStageCallback();

            finalResult = gt::analysis::FormFindingService::run(workingModel, options);
            QString previewError;
            if (!applyFormFindingResultForPreview(workingModel, finalResult, &previewError)
                && finalResult.exitFlag > 0) {
                throw std::runtime_error(previewError.toLocal8Bit().constData());
            }

            gt::analysis::AnalysisTask::StaticStepResult step;
            step.index = 1;
            step.loadFactor = 1.0;
            step.success = finalResult.exitFlag > 0;
            step.message = QStringLiteral("Static step 1/1");
            step.residualNorm = residualNormOf(finalResult);
            step.exitFlag = finalResult.exitFlag;
            step.formFindingResult = gt::analysis::makeRuntimeResultFrame(finalResult);
            staticResult.completedStepCount = finalResult.exitFlag > 0 ? 1 : 0;
            staticResult.loadFactors.push_back(1.0);
            staticResult.responseXAxisValues.push_back(1.0);
            staticResult.steps.push_back(std::move(step));
            staticResult.baseResult = baseResult;
            staticResult.finalStep.index = staticResult.steps.back().index;
            finalModel = std::move(workingModel);
        } else {
            gt::analysis::SolverTables baseTables =
                gt::analysis::FormFindingModelBuilder::build(baselineModel, options);
            gt::math::Vector previousSolution =
                rebaseFormFindingStateToCurrentTables(baseResult, baseTables);
            for (int stepIndex = 0; stepIndex < staticResult.stepCount; ++stepIndex) {
                const double loadFactor =
                    static_cast<double>(stepIndex + 1) / static_cast<double>(staticResult.stepCount);
                gt::model::GuiModel stepModel = baselineModel;
                if (!applyStaticLoadStepping(stepModel,
                                             loadFactor,
                                             task.options.activeLoadGroupIds,
                                             staticResult.steppedLoadGroupIds)) {
                    throw std::runtime_error("Failed to apply static load stepping.");
                }

                gt::analysis::FormFindingOptions stepOptions = options;
                stepOptions.initialGuess = previousSolution;
                continueStaticContacts(stepOptions,baseTables,stepIndex);
                auto monitorThrottle = std::make_shared<MonitorUpdateThrottle>();
                const QString stepSolverAlgorithm = stepOptions.solverAlgorithm;
                stepOptions.iterationCallback =
                    [monitor,
                     monitorThrottle,
                     stepIndex,
                     &staticResult,
                     loadFactor,
                     stepSolverAlgorithm](const gt::analysis::FormFindingIteration& iteration) {
                        if (monitor != nullptr) {
                            monitor->appendStepPoint(stepIndex + 1,
                                                     staticResult.stepCount,
                                                     static_cast<double>(iteration.iteration),
                                                     iteration.residualNorm);
                            if (monitorThrottle->shouldUpdate(iteration.iteration)) {
                                monitor->setStatusText(
                                    QStringLiteral("Load stepping %1/%2 | factor %3 | iter %4")
                                        .arg(stepIndex + 1)
                                        .arg(staticResult.stepCount)
                                        .arg(loadFactor, 0, 'g', 6)
                                        .arg(iteration.iteration));
                                monitor->setSummaryText(
                                    formFindingIterationSummaryText(iteration, stepSolverAlgorithm));
                                QCoreApplication::processEvents();
                            }
                        }
                        return monitor != nullptr && monitor->stopRequested();
                    };
                stepOptions.stageCallback =
                    makeStageCallback(QStringLiteral("Load stepping %1/%2")
                                          .arg(stepIndex + 1)
                                          .arg(staticResult.stepCount));

                gt::analysis::FormFindingResult stepResult =
                    gt::analysis::FormFindingService::run(stepModel, stepOptions);

                gt::analysis::AnalysisTask::StaticStepResult step;
                step.index = stepIndex + 1;
                step.loadFactor = loadFactor;
                step.success = stepResult.exitFlag > 0;
                step.message = QStringLiteral("Static step %1/%2").arg(step.index).arg(staticResult.stepCount);
                step.residualNorm = residualNormOf(stepResult);
                step.exitFlag = stepResult.exitFlag;
                step.formFindingResult = gt::analysis::makeRuntimeResultFrame(stepResult);

                QString previewError;
                const bool previewApplied =
                    applyFormFindingResultForPreview(stepModel, stepResult, &previewError);
                if (!previewApplied && stepResult.exitFlag > 0) {
                    throw std::runtime_error(previewError.toLocal8Bit().constData());
                }

                if (stepResult.exitFlag > 0) {
                    previousSolution = stepResult.solution;
                    staticResult.completedStepCount = step.index;
                    finalResult = stepResult;
                    finalModel = std::move(stepModel);
                }

                staticResult.loadFactors.push_back(loadFactor);
                staticResult.responseXAxisValues.push_back(loadFactor);
                if (step.index == 1) {
                    staticResult.baseResult = baseResult;
                }
                const int completedStepIndex = step.index;
                const double completedStepResidual = step.residualNorm;
                staticResult.steps.push_back(std::move(step));
                staticResult.finalStep.index = staticResult.steps.back().index;
                if (monitor != nullptr) {
                    monitor->appendStepPoint(completedStepIndex,
                                             staticResult.stepCount,
                                             static_cast<double>(stepResult.output.iterations),
                                             completedStepResidual);
                    QCoreApplication::processEvents();
                }

                if (stepResult.exitFlag <= 0) {
                    break;
                }
            }
        }
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown solver failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    if (!solveOk) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("模态分析失败。") : solverError;
        finishSolveMonitorSession(QStringLiteral("Static solve failed"), task.runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Static Analysis"),
                              QStringLiteral("Static solve failed: %1").arg(task.runtimeMessage));
        return false;
    }

    const double residualNorm = residualNormOf(finalResult);
    if (finalResult.exitFlag == -2) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("Stopped by user");
        task.hasResult = !staticResult.steps.empty();
        task.result = gt::analysis::makeRuntimeResultFrame(finalResult);
        task.staticResult = std::move(staticResult);
        task.resultModel = std::move(finalModel);
        finishSolveMonitorSession(QStringLiteral("Stopped by user"),
                                  QStringLiteral("Static analysis stopped by user."));
        refreshTaskTreeView();
        refreshSceneModelBindings();
        markProjectDirty();
        setStatusOverrideText(QStringLiteral("Static analysis stopped by user."));
        return false;
    }
    if (finalResult.exitFlag <= 0) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = QStringLiteral("Exit flag %1 | RMS residual %2")
                                  .arg(finalResult.exitFlag)
                                  .arg(residualNorm, 0, 'e', 3);
        task.hasResult = !staticResult.steps.empty();
        task.result = gt::analysis::makeRuntimeResultFrame(finalResult);
        task.staticResult = std::move(staticResult);
        task.resultModel = std::move(finalModel);
        finishSolveMonitorSession(QStringLiteral("Static analysis did not converge"),
                                  QStringLiteral("Exit flag %1 | RMS residual %2")
                                      .arg(finalResult.exitFlag)
                                      .arg(residualNorm, 0, 'e', 3));
        refreshTaskTreeView();
        refreshSceneModelBindings();
        markProjectDirty();
        QMessageBox::warning(this,
                             QStringLiteral("Static Analysis"),
                             QStringLiteral("Static analysis did not converge.\n%1").arg(task.runtimeMessage));
        return false;
    }

    task.runtimeStatus = QStringLiteral("completed");
    task.runtimeMessage = staticResult.loadSteppingEnabled
                              ? QStringLiteral("Completed %1/%2 steps | RMS residual %3")
                                    .arg(staticResult.completedStepCount)
                                    .arg(staticResult.stepCount)
                                    .arg(residualNorm, 0, 'e', 3)
                              : QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3);
    task.runtimeMessage += solveNotesSummaryText(finalResult);
    task.hasResult = true;
    const int finalAnimationStepIndex =
        staticResult.loadSteppingEnabled && !staticResult.steps.empty()
            ? static_cast<int>(staticResult.steps.size()) - 1
            : -1;
    const QString finishTitle =
        staticResult.loadSteppingEnabled
            ? QStringLiteral("Static analysis completed | %1/%2 steps")
                  .arg(staticResult.completedStepCount)
                  .arg(staticResult.stepCount)
            : QStringLiteral("Static analysis completed");
    const QString finishSummary =
        staticResult.loadSteppingEnabled
            ? QStringLiteral("Completed %1/%2 steps | RMS residual %3")
                  .arg(staticResult.completedStepCount)
                  .arg(staticResult.stepCount)
                  .arg(residualNorm, 0, 'e', 3)
            : QStringLiteral("RMS residual %1").arg(residualNorm, 0, 'e', 3);
    task.result = gt::analysis::makeRuntimeResultFrame(finalResult);
    task.staticResult = std::move(staticResult);
    task.resultModel = std::move(finalModel);
    finishSolveMonitorSession(finishTitle, finishSummary);

    refreshTaskTreeView();
    markProjectDirty();
    staticAnimationStepIndex_ = finalAnimationStepIndex;
    setStatusOverrideText(QStringLiteral("Static analysis completed | RMS residual %1")
                              .arg(residualNorm, 0, 'e', 3));
    return true;
}

bool MainWindow::startBackgroundDrivenSimulationTask(gt::analysis::AnalysisTask& task) {
    for (const BackgroundSolveJobUi& job : backgroundSolveJobs_) {
        if (job.running && job.jobKind == QStringLiteral("analysis_driven") && job.taskId == task.id) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "该驱动模拟任务已经在后台运行中。"));
            return false;
        }
    }

    clearAnalysisPreviewCache();
    const int taskId = task.id;
    if (!ensureAnalysisPrerequisite(QStringLiteral("Driven Simulation"))) {
        return false;
    }

    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseTaskError;
    if (!resolveDrivenBaseTaskSource(task.drivenOptions, &baseResult, &baseModel, &baseTaskError)) {
        QMessageBox::warning(this,
                             QStringLiteral("Driven Simulation"),
                             baseTaskError.isEmpty()
                                 ? QStringLiteral("Driven simulation needs a completed base equilibrium task.")
                                 : baseTaskError);
        return false;
    }
    const bool airDrivenTask =
        task.drivenOptions.driverMode.trimmed().toLower() == QStringLiteral("air");
    const bool jointDrivenTask =
        task.drivenOptions.driverMode.trimmed().toLower() == QStringLiteral("joint");
    const bool supportDrivenTask =
        task.drivenOptions.driverMode.trimmed().toLower() == QStringLiteral("support");
    std::vector<int> targetElementIds = normalizedDrivenTargetElementIds(task.drivenOptions);
    if (!airDrivenTask && !jointDrivenTask && !supportDrivenTask && targetElementIds.empty()) {
        QMessageBox::warning(this,
                             QStringLiteral("Driven Simulation"),
                             QStringLiteral("Please choose at least one driven element first."));
        return false;
    }
    if (airDrivenTask) {
        if (task.drivenOptions.drivenInflationRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "空气驱动需要至少选择一个气室。"));
            return false;
        }
        for (const gt::analysis::DrivenInflationDriveRange& range : task.drivenOptions.drivenInflationRanges) {
            std::vector<int> membraneIds = range.targetMembraneElementIds;
            if (membraneIds.empty() && range.loadId > 0) {
                if (const gt::model::InflationLoad* legacyLoad = baseModel.findInflationLoad(range.loadId)) {
                    membraneIds = legacyLoad->targetMembraneElementIds;
                }
            }
            if (membraneIds.empty()) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "空气驱动气室没有有效的膜单元区域。"));
                return false;
            }
            // Equilibrium with membrane remeshing replaces membrane element IDs;
            // never drive a chamber assembled from IDs of an older topology.
            const auto missing = std::count_if(membraneIds.begin(), membraneIds.end(), [&](int id) {
                const gt::model::Element* element = baseModel.findElement(id);
                return element == nullptr || !gt::model::isMembraneElement(*element);
            });
            if (missing > 0) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "空气驱动气室引用的 %1 个膜单元在当前模型中已不存在"
                                                    "（平衡态重划膜网格后单元编号会改变），请重新选择气室。")
                                         .arg(missing));
                return false;
            }
        }
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenJointRanges.clear();
        task.drivenOptions.drivenSupportRanges.clear();
    } else if (jointDrivenTask) {
        if (task.drivenOptions.drivenJointRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "关节驱动需要至少选择一个转动副或棱柱副。"));
            return false;
        }
        for (const gt::analysis::DrivenJointDriveRange& range : task.drivenOptions.drivenJointRanges) {
            const gt::model::Constraint* constraint = baseModel.findConstraint(range.constraintId);
            const QString type = constraint != nullptr ? constraint->type.trimmed().toLower() : QString();
            if (constraint == nullptr
                || !((type == QStringLiteral("revolute") && range.coordinate == QStringLiteral("angle"))
                     || (type == QStringLiteral("prismatic") && range.coordinate == QStringLiteral("translation")))) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "关节驱动包含无效的运动副，请重新选择。"));
                return false;
            }
        }
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenInflationRanges.clear();
        task.drivenOptions.drivenSupportRanges.clear();
    } else if (supportDrivenTask) {
        if (task.drivenOptions.drivenSupportRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "位移加载需要至少选择一个支座。"));
            return false;
        }
        for (const gt::analysis::DrivenSupportDriveRange& range : task.drivenOptions.drivenSupportRanges) {
            const gt::model::Constraint* constraint = baseModel.findConstraint(range.constraintId);
            if (constraint == nullptr
                || constraint->type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
                || constraint->subnodeIds.empty()) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "位移加载包含无效的支座，请重新选择。"));
                return false;
            }
            if (!constraint->fixedTranslations[0] && !constraint->fixedTranslations[1]
                && !constraint->fixedTranslations[2]) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "支座 %1 没有约束任何平动方向，无法施加位移加载。")
                                         .arg(range.constraintId));
                return false;
            }
        }
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenInflationRanges.clear();
        task.drivenOptions.drivenJointRanges.clear();
    } else {
        const QSet<int> drivableElementIds = availableDrivenElementIdSet(baseModel);
        for (int targetElementId : targetElementIds) {
            const gt::model::Element* targetElement = baseModel.findElement(targetElementId);
            if (targetElement == nullptr || !gt::model::isLineElement(*targetElement)) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QStringLiteral("One selected driven element is unavailable in the current design baseline. Please choose line elements again."));
                return false;
            }
            if (!drivableElementIds.contains(targetElementId)) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QStringLiteral("One selected driven element is not valid for the current baseline model. Please choose valid line elements."));
                return false;
            }
        }
        task.drivenOptions.targetElementIds = targetElementIds;
        task.drivenOptions.targetElementId = targetElementIds.front();
        if (task.drivenOptions.drivenElementRanges.empty()) {
            for (int elementId : targetElementIds) {
                gt::analysis::DrivenElementDriveRange range;
                range.elementId = elementId;
                task.drivenOptions.drivenElementRanges.push_back(range);
            }
        }
    }

    const gt::analysis::DrivenResponseCurveConfig preservedCurveConfig =
        task.drivenResult.responseCurveConfig;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("后台运行中...");
    task.hasResult = false;
    task.result = gt::analysis::FormFindingResult();
    task.drivenResult = gt::analysis::DrivenSimulationResult();
    task.drivenResult.responseCurveConfig = preservedCurveConfig;
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();
    stopDrivenAnimation();

    gt::analysis::DrivenSimulationOptions options = task.drivenOptions;
    {
        const QString mode = options.driverMode.trimmed().toLower();
        options.driverMode = mode == QStringLiteral("air")
                                 ? QStringLiteral("air")
                                 : (mode == QStringLiteral("joint")
                                        ? QStringLiteral("joint")
                                        : (mode == QStringLiteral("support") ? QStringLiteral("support")
                                                                             : QStringLiteral("line")));
    }
    options.airDriveMode =
        options.driverMode == QStringLiteral("air")
                && options.airDriveMode.trimmed().toLower() == QStringLiteral("pressure")
            ? QStringLiteral("pressure")
            : QStringLiteral("volume_delta");
    task.drivenOptions.driverMode = options.driverMode;
    task.drivenOptions.airDriveMode = options.airDriveMode;
    applyTopSolverAdvancedOverrides(&options);
    options.considerGroundContact =
        task.drivenOptions.considerGroundContact && baseModel.groundContactOptions().enabled;
    gt::analysis::AnalysisTask taskSnapshot = task;

    const int jobId = nextBackgroundSolveJobId_++;
    auto stopFlag = std::make_shared<std::atomic_bool>(false);
    BackgroundSolveJobUi job;
    job.jobId = jobId;
    job.taskId = taskId;
    job.jobKind = QStringLiteral("analysis_driven");
    job.taskName = taskSnapshot.name.trimmed().isEmpty()
                       ? QStringLiteral("Driven %1").arg(taskSnapshot.id)
                       : taskSnapshot.name;
    job.monitorTitle = QStringLiteral("后台驱动模拟 | %1").arg(job.taskName);
    job.statusText = QStringLiteral("后台驱动模拟启动中...");
    job.summaryText = QStringLiteral("Summary: waiting for driven steps");
    job.xLabel = QStringLiteral("Iteration");
    job.yLabel = QStringLiteral("RMS residual");
    job.logScale = true;
    job.multiSeries = true;
    job.stopRequested = stopFlag;
    backgroundSolveJobs_.push_back(job);
    activeBackgroundSolveMonitorJobId_ = jobId;
    solveInProgress_ = true;
    solveStopRequested_.store(false);
    updateBackgroundSolveStatusButton();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "后台驱动模拟已启动：%1").arg(job.taskName));

    QPointer<MainWindow> window(this);
    std::atomic_bool* globalStop = &solveStopRequested_;
    std::thread([window,
                 globalStop,
                 stopFlag,
                 jobId,
                 taskSnapshot,
                 baseResult,
                 baseModel,
                 options,
                 preservedCurveConfig]() mutable {
        auto emitProgress =
            [window, globalStop, stopFlag, jobId](const QString& statusText,
                                                  const QString& summaryText,
                                                  int stepIndex,
                                                  int totalSteps,
                                                  double xValue,
                                                  double yValue,
                                                  bool hasPoint,
                                                  bool resetCurveBeforePoint) {
                if (window != nullptr) {
                    QMetaObject::invokeMethod(window.data(),
                                              [window,
                                               jobId,
                                               statusText,
                                               summaryText,
                                               stepIndex,
                                               totalSteps,
                                               xValue,
                                               yValue,
                                               hasPoint,
                                               resetCurveBeforePoint]() {
                                                  if (window != nullptr) {
                                                      window->handleBackgroundSolveProgress(jobId,
                                                                                           statusText,
                                                                                           summaryText,
                                                                                           stepIndex,
                                                                                           totalSteps,
                                                                                           xValue,
                                                                                           yValue,
                                                                                           hasPoint,
                                                                                           resetCurveBeforePoint);
                                                  }
                                              },
                                              Qt::QueuedConnection);
                }
                return stopFlag->load() || (globalStop != nullptr && globalStop->load());
            };

        BackgroundDrivenSolveResult rawResult;
        rawResult.taskId = taskSnapshot.id;
        rawResult.taskName = taskSnapshot.name;
        const bool stoppedBeforeQueue =
            emitProgress(QStringLiteral("等待后台求解队列..."),
                         QStringLiteral("Solver queue: waiting for previous background task"),
                         0,
                         0,
                         0.0,
                         0.0,
                         false,
                         false);
        if (stoppedBeforeQueue) {
            rawResult.stoppedByUser = true;
        } else {
            std::lock_guard<std::mutex> solveLock(backgroundStaticSolveMutex());
            if (stopFlag->load() || (globalStop != nullptr && globalStop->load())) {
                rawResult.stoppedByUser = true;
            } else {
                emitProgress(QStringLiteral("后台驱动模拟开始..."),
                             QStringLiteral("Solver queue: running"),
                             0,
                             0,
                             0.0,
                             0.0,
                             false,
                             false);
                rawResult = runBackgroundDrivenSolve(taskSnapshot,
                                                     baseResult,
                                                     baseModel,
                                                     options,
                                                     emitProgress);
            }
        }
        auto result = std::make_shared<BackgroundDrivenSolveResult>(std::move(rawResult));
        if (window != nullptr) {
            QMetaObject::invokeMethod(window.data(),
                                      [window, jobId, stopFlag, result, baseModel, preservedCurveConfig]() {
                                          if (window == nullptr) {
                                              return;
                                          }
                                          BackgroundSolveJobUi* jobUi = nullptr;
                                          for (BackgroundSolveJobUi& candidate : window->backgroundSolveJobs_) {
                                              if (candidate.jobId == jobId) {
                                                  jobUi = &candidate;
                                                  break;
                                              }
                                          }
                                          if (jobUi != nullptr) {
                                              jobUi->running = false;
                                              jobUi->stopped = result->stoppedByUser || stopFlag->load();
                                              jobUi->failed = !result->solveOk && !jobUi->stopped;
                                          }
                                          gt::analysis::AnalysisTask* completedTask =
                                              window->findAnalysisTask(result->taskId);
                                          if (completedTask == nullptr) {
                                              if (jobUi != nullptr) {
                                                  jobUi->failed = true;
                                                  jobUi->statusText = QStringLiteral("后台驱动模拟完成，但任务已不存在");
                                                  jobUi->summaryText = QStringLiteral("Result writeback skipped.");
                                              }
                                              window->updateBackgroundSolveStatusButton();
                                              return;
                                          }
                                          if (!result->solveOk) {
                                              completedTask->runtimeStatus = QStringLiteral("failed");
                                              completedTask->runtimeMessage =
                                                  result->errorMessage.isEmpty()
                                                      ? QStringLiteral("Solver failed.")
                                                      : result->errorMessage;
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText = QStringLiteral("后台驱动模拟失败");
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          } else {
                                              const gt::analysis::DrivenSimulationResult& drivenResult =
                                                  result->drivenResult;
                                              const std::vector<int> drivenTargetIds =
                                                  normalizedDrivenTargetElementIds(drivenResult);
                                              const QString drivenTargetText =
                                                  drivenResult.driverMode == QStringLiteral("air")
                                                      ? drivenInflationTargetSummary(drivenResult.targetInflationLoadIds)
                                                      : (drivenResult.driverMode == QStringLiteral("joint")
                                                             ? drivenJointTargetSummary(drivenResult.drivenJointRanges)
                                                             : (drivenResult.driverMode == QStringLiteral("support")
                                                                    ? drivenSupportTargetSummary(drivenResult.drivenSupportRanges)
                                                                    : drivenTargetSummary(drivenTargetIds)));
                                              const bool drivenStopped =
                                                  drivenResult.stoppedByUser || result->stoppedByUser || stopFlag->load();
                                              const bool drivenFullyConverged =
                                                  drivenResult.stepCount > 0
                                                  && drivenResult.completedStepCount >= drivenResult.stepCount;
                                              completedTask->runtimeStatus =
                                                  drivenStopped
                                                      ? QStringLiteral("pending")
                                                      : (drivenFullyConverged
                                                             ? QStringLiteral("completed")
                                                             : QStringLiteral("failed"));
                                              completedTask->runtimeMessage =
                                                  QStringLiteral("Driven %1 | converged steps %2/%3 | last RMS residual %4")
                                                      .arg(drivenTargetText)
                                                      .arg(drivenResult.completedStepCount)
                                                      .arg(drivenResult.stepCount)
                                                      .arg(drivenResult.stepResiduals.empty()
                                                               ? 0.0
                                                               : drivenResult.stepResiduals.back(),
                                                           0,
                                                           'e',
                                                           3);
                                              completedTask->hasResult = !drivenResult.steps.empty();
                                              completedTask->drivenResult = drivenResult;
                                              if (gt::analysis::isValidDrivenResponseCurveConfig(preservedCurveConfig)) {
                                                  completedTask->drivenResult.responseCurveConfig = preservedCurveConfig;
                                              } else {
                                                  completedTask->drivenResult.responseCurveConfig =
                                                      gt::analysis::defaultDrivenResponseCurveConfig();
                                                  completedTask->drivenResult.responseCurveConfig.responseType =
                                                      QStringLiteral("element_force");
                                                  completedTask->drivenResult.responseCurveConfig.targetId =
                                                      drivenTargetIds.empty() ? 0 : drivenTargetIds.front();
                                                  completedTask->drivenResult.responseCurveConfig.component =
                                                      QStringLiteral("force");
                                              }
                                              if (!drivenResult.steps.empty()) {
                                                  completedTask->result =
                                                      drivenResult.steps.back().formFindingResult;
                                                  const gt::analysis::DrivenSimulationStepResult& finalStep =
                                                      drivenResult.steps.back();
                                                  gt::model::GuiModel finalDrivenModel =
                                                      drivenResult.driverMode == QStringLiteral("air")
                                                          && !finalStep.previewModel.generalizedNodes().empty()
                                                          ? finalStep.previewModel
                                                          : !drivenResult.baseModel.generalizedNodes().empty()
                                                              ? drivenResult.baseModel
                                                              : baseModel;
                                                  if (drivenResult.driverMode != QStringLiteral("air")
                                                      && !finalStep.targetLengths.empty()) {
                                                      for (const auto& [elementId, restLength] :
                                                           gt::analysis::drivenElementRestLengthsAtStep(finalDrivenModel,
                                                                                                        drivenResult,
                                                                                                        finalStep)) {
                                                          const gt::model::Element* element =
                                                              finalDrivenModel.findElement(elementId);
                                                          if (element == nullptr) {
                                                              continue;
                                                          }
                                                          finalDrivenModel.updateElement(element->id,
                                                                                         element->analysisType,
                                                                                         element->role,
                                                                                         element->stiffness,
                                                                                         restLength,
                                                                                         element->forceValue,
                                                                                         element->rhoOverE);
                                                      }
                                                  }
                                                  QString previewError;
                                                  if (!gt::analysis::buildPreviewModelFromResultFrame(
                                                          finalDrivenModel,
                                                          finalStep.formFindingResult,
                                                          &completedTask->resultModel,
                                                          &previewError)) {
                                                      completedTask->resultModel = finalDrivenModel;
                                                  }
                                              }
                                              if (jobUi != nullptr) {
                                                  jobUi->statusText =
                                                      completedTask->runtimeStatus == QStringLiteral("completed")
                                                          ? QStringLiteral("后台驱动模拟完成")
                                                          : (drivenStopped
                                                                 ? QStringLiteral("后台驱动模拟已停止")
                                                                 : QStringLiteral("后台驱动模拟部分收敛"));
                                                  jobUi->summaryText = completedTask->runtimeMessage;
                                              }
                                          }

                                          if (window->solveMonitorDialog_ != nullptr
                                              && window->activeBackgroundSolveMonitorJobId_ == jobId) {
                                              window->solveMonitorDialog_->setTaskRunning(false);
                                              if (jobUi != nullptr) {
                                                  window->solveMonitorDialog_->setStatusText(jobUi->statusText);
                                                  window->solveMonitorDialog_->setSummaryText(jobUi->summaryText);
                                              }
                                          }
                                          window->refreshTaskTreeView();
                                          window->updateDrivenAnimationUi();
                                          window->markProjectDirty();
                                          window->updateBackgroundSolveStatusButton();
                                          window->setStatusOverrideText(
                                              completedTask->runtimeStatus == QStringLiteral("completed")
                                                  ? QCoreApplication::translate("CGCS", "后台驱动模拟完成：%1").arg(completedTask->name)
                                                  : QCoreApplication::translate("CGCS", "后台驱动模拟结束：%1 | %2")
                                                        .arg(completedTask->name, completedTask->runtimeMessage));
                                      },
                                      Qt::QueuedConnection);
        }
    }).detach();
    return true;
}

bool MainWindow::executeDrivenSimulationTask(gt::analysis::AnalysisTask& task) {
    clearAnalysisPreviewCache();
    const int taskId = task.id;
    if (!ensureAnalysisPrerequisite(QStringLiteral("Driven Simulation"))) {
        return false;
    }

    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baseModel;
    QString baseTaskError;
    if (!resolveDrivenBaseTaskSource(task.drivenOptions, &baseResult, &baseModel, &baseTaskError)) {
        QMessageBox::warning(this,
                             QStringLiteral("Driven Simulation"),
                             baseTaskError.isEmpty()
                                 ? QStringLiteral("The selected base form-finding task is unavailable. Please reselect it.")
                                 : baseTaskError);
        return false;
    }
    const bool airDrivenTask =
        task.drivenOptions.driverMode.trimmed().toLower() == QStringLiteral("air");
    const bool jointDrivenTask =
        task.drivenOptions.driverMode.trimmed().toLower() == QStringLiteral("joint");
    const bool supportDrivenTask =
        task.drivenOptions.driverMode.trimmed().toLower() == QStringLiteral("support");
    std::vector<int> targetElementIds = normalizedDrivenTargetElementIds(task.drivenOptions);
    if (!airDrivenTask && !jointDrivenTask && !supportDrivenTask && targetElementIds.empty()) {
        QMessageBox::warning(this,
                             QStringLiteral("Driven Simulation"),
                             QStringLiteral("Please choose at least one driven element first."));
        return false;
    }
    if (airDrivenTask) {
        if (task.drivenOptions.drivenInflationRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "空气驱动需要至少选择一个气室。"));
            return false;
        }
        for (const gt::analysis::DrivenInflationDriveRange& range : task.drivenOptions.drivenInflationRanges) {
            std::vector<int> membraneIds = range.targetMembraneElementIds;
            if (membraneIds.empty() && range.loadId > 0) {
                if (const gt::model::InflationLoad* legacyLoad = baseModel.findInflationLoad(range.loadId)) {
                    membraneIds = legacyLoad->targetMembraneElementIds;
                }
            }
            if (membraneIds.empty()) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "空气驱动气室没有有效的膜单元区域。"));
                return false;
            }
            // Equilibrium with membrane remeshing replaces membrane element IDs;
            // never drive a chamber assembled from IDs of an older topology.
            const auto missing = std::count_if(membraneIds.begin(), membraneIds.end(), [&](int id) {
                const gt::model::Element* element = baseModel.findElement(id);
                return element == nullptr || !gt::model::isMembraneElement(*element);
            });
            if (missing > 0) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "空气驱动气室引用的 %1 个膜单元在当前模型中已不存在"
                                                    "（平衡态重划膜网格后单元编号会改变），请重新选择气室。")
                                         .arg(missing));
                return false;
            }
        }
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenJointRanges.clear();
        task.drivenOptions.drivenSupportRanges.clear();
    } else if (jointDrivenTask) {
        if (task.drivenOptions.drivenJointRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "关节驱动需要至少选择一个转动副或棱柱副。"));
            return false;
        }
        for (const gt::analysis::DrivenJointDriveRange& range : task.drivenOptions.drivenJointRanges) {
            const gt::model::Constraint* constraint = baseModel.findConstraint(range.constraintId);
            const QString type = constraint != nullptr ? constraint->type.trimmed().toLower() : QString();
            if (constraint == nullptr
                || !((type == QStringLiteral("revolute") && range.coordinate == QStringLiteral("angle"))
                     || (type == QStringLiteral("prismatic") && range.coordinate == QStringLiteral("translation")))) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "关节驱动包含无效的运动副，请重新选择。"));
                return false;
            }
        }
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenInflationRanges.clear();
        task.drivenOptions.drivenSupportRanges.clear();
    } else if (supportDrivenTask) {
        if (task.drivenOptions.drivenSupportRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "位移加载需要至少选择一个支座。"));
            return false;
        }
        for (const gt::analysis::DrivenSupportDriveRange& range : task.drivenOptions.drivenSupportRanges) {
            const gt::model::Constraint* constraint = baseModel.findConstraint(range.constraintId);
            if (constraint == nullptr
                || constraint->type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
                || constraint->subnodeIds.empty()) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "位移加载包含无效的支座，请重新选择。"));
                return false;
            }
            if (!constraint->fixedTranslations[0] && !constraint->fixedTranslations[1]
                && !constraint->fixedTranslations[2]) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QCoreApplication::translate("CGCS", "支座 %1 没有约束任何平动方向，无法施加位移加载。")
                                         .arg(range.constraintId));
                return false;
            }
        }
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenInflationRanges.clear();
        task.drivenOptions.drivenJointRanges.clear();
    } else {
        const QSet<int> drivableElementIds = availableDrivenElementIdSet(baseModel);
        for (int targetElementId : targetElementIds) {
            const gt::model::Element* targetElement = baseModel.findElement(targetElementId);
            if (targetElement == nullptr || !gt::model::isLineElement(*targetElement)) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QStringLiteral("One selected driven element is unavailable in the current design baseline. Please choose line elements again."));
                return false;
            }
            if (!drivableElementIds.contains(targetElementId)) {
                QMessageBox::warning(this,
                                     QStringLiteral("Driven Simulation"),
                                     QStringLiteral("One selected driven element is not valid for the current baseline model. Please choose valid line elements."));
                return false;
            }
        }
        task.drivenOptions.targetElementIds = targetElementIds;
        task.drivenOptions.targetElementId = targetElementIds.front();
        if (task.drivenOptions.drivenElementRanges.empty()) {
            for (int elementId : targetElementIds) {
                gt::analysis::DrivenElementDriveRange range;
                range.elementId = elementId;
                task.drivenOptions.drivenElementRanges.push_back(range);
            }
        } else {
            std::vector<gt::analysis::DrivenElementDriveRange> normalizedRanges;
            normalizedRanges.reserve(targetElementIds.size());
            for (const gt::analysis::DrivenElementDriveRange& existingRange : task.drivenOptions.drivenElementRanges) {
                if (std::find(targetElementIds.begin(), targetElementIds.end(), existingRange.elementId)
                    == targetElementIds.end()) {
                    continue;
                }
                const bool duplicate =
                    std::find_if(normalizedRanges.begin(),
                                 normalizedRanges.end(),
                                 [&existingRange](const gt::analysis::DrivenElementDriveRange& range) {
                                     return range.elementId == existingRange.elementId
                                            && range.segmentIndex == existingRange.segmentIndex;
                                 }) != normalizedRanges.end();
                if (!duplicate) {
                    normalizedRanges.push_back(existingRange);
                }
            }
            for (int elementId : targetElementIds) {
                const bool hasRange =
                    std::find_if(normalizedRanges.begin(),
                                 normalizedRanges.end(),
                                 [elementId](const gt::analysis::DrivenElementDriveRange& range) {
                                     return range.elementId == elementId;
                                 }) != normalizedRanges.end();
                if (!hasRange) {
                    gt::analysis::DrivenElementDriveRange range;
                    range.elementId = elementId;
                    normalizedRanges.push_back(range);
                }
            }
            task.drivenOptions.drivenElementRanges = std::move(normalizedRanges);
        }
    }

    const gt::analysis::DrivenResponseCurveConfig preservedCurveConfig =
        task.drivenResult.responseCurveConfig;
    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("Running...");
    task.hasResult = false;
    task.result = gt::analysis::FormFindingResult();
    task.drivenResult = gt::analysis::DrivenSimulationResult();
    task.drivenResult.responseCurveConfig = preservedCurveConfig;
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();
    stopDrivenAnimation();

    gt::analysis::DrivenSimulationOptions options = task.drivenOptions;
    {
        const QString mode = options.driverMode.trimmed().toLower();
        options.driverMode = mode == QStringLiteral("air")
                                 ? QStringLiteral("air")
                                 : (mode == QStringLiteral("joint")
                                        ? QStringLiteral("joint")
                                        : (mode == QStringLiteral("support") ? QStringLiteral("support")
                                                                             : QStringLiteral("line")));
    }
    options.airDriveMode =
        options.driverMode == QStringLiteral("air")
                && options.airDriveMode.trimmed().toLower() == QStringLiteral("pressure")
            ? QStringLiteral("pressure")
            : QStringLiteral("volume_delta");
    task.drivenOptions.driverMode = options.driverMode;
    task.drivenOptions.airDriveMode = options.airDriveMode;
    applyTopSolverAdvancedOverrides(&options);
    options.considerGroundContact =
        task.drivenOptions.considerGroundContact && baseModel.groundContactOptions().enabled;
    const bool pressureAirDriven =
        options.driverMode.trimmed().toLower() == QStringLiteral("air")
        && options.airDriveMode.trimmed().toLower() == QStringLiteral("pressure");
    beginSolveMonitorSession(QStringLiteral("Driven Simulation"),
                             QStringLiteral("Preparing driven simulation"),
                             QStringLiteral("Summary: waiting for driven steps"),
                             QStringLiteral("Iteration"),
                             QStringLiteral("RMS residual"),
                             true,
                             true);
    SolveMonitorDialog* monitor = ensureSolveMonitorDialog();
    auto drivenActiveStep = std::make_shared<int>(0);
    options.statusCallback = [monitor, pressureAirDriven, drivenActiveStep](const gt::analysis::DrivenSimulationStatus& status) {
        if (monitor != nullptr) {
            resetDrivenMonitorCurveWhenStepChanges(monitor, status, drivenActiveStep.get());
            QString label = status.message;
            if (status.currentStep > 0 && status.totalSteps > 0) {
                label = QStringLiteral("%1 | step %2/%3")
                            .arg(status.message)
                            .arg(status.currentStep)
                            .arg(status.totalSteps);
            }
            monitor->setStatusText(label);
            if (std::isfinite(status.residualNorm)) {
                const bool airMode = status.stage.contains(QStringLiteral("air"));
                const QString summary =
                    airMode
                        ? QStringLiteral("ΔV %1 | Vref %2 | RMS residual %3")
                              .arg(status.targetDelta, 0, 'g', 8)
                              .arg(status.targetLength, 0, 'g', 8)
                              .arg(status.residualNorm, 0, 'e', 3)
                        : QStringLiteral("dL %1 | target length %2 | RMS residual %3")
                              .arg(status.targetDelta, 0, 'g', 8)
                              .arg(status.targetLength, 0, 'g', 8)
                              .arg(status.residualNorm, 0, 'e', 3);
                monitor->setSummaryText(summary);
                if (airMode && pressureAirDriven) {
                    monitor->setSummaryText(QStringLiteral("Δp %1 kPa | RMS residual %2")
                                                .arg(status.targetDelta / 1000.0, 0, 'g', 8)
                                                .arg(status.residualNorm, 0, 'e', 3));
                }
            } else if (status.currentStep > 0 && status.totalSteps > 0) {
                monitor->setSummaryText(QStringLiteral("Step %1/%2 | %3 %4")
                                            .arg(status.currentStep)
                                            .arg(status.totalSteps)
                                            .arg(status.stage.contains(QStringLiteral("air")) ? QStringLiteral("ΔV") : QStringLiteral("dL"))
                                            .arg(status.targetDelta, 0, 'g', 8));
                if (status.stage.contains(QStringLiteral("air")) && pressureAirDriven) {
                    monitor->setSummaryText(QStringLiteral("Step %1/%2 | Δp(kPa) %3")
                                                .arg(status.currentStep)
                                                .arg(status.totalSteps)
                                                .arg(status.targetDelta / 1000.0, 0, 'g', 8));
                }
            } else {
                monitor->setSummaryText(QStringLiteral("Stage: %1").arg(status.stage));
            }
        }
        QCoreApplication::processEvents();
        return monitor != nullptr && monitor->stopRequested();
    };
    auto drivenMonitorThrottle = std::make_shared<MonitorUpdateThrottle>();
    const QString drivenSolverAlgorithm = options.solverAlgorithm;
    auto drivenActiveHomotopyValue = std::make_shared<double>(std::numeric_limits<double>::quiet_NaN());
    options.iterationCallback =
        [monitor,
         drivenMonitorThrottle,
         drivenSolverAlgorithm,
         pressureAirDriven,
         drivenActiveHomotopyValue,
         drivenActiveStep](const gt::analysis::DrivenSimulationStatus& status,
                                    const gt::analysis::FormFindingIteration& iteration) {
            if (monitor != nullptr) {
                resetDrivenMonitorCurveWhenStepChanges(monitor, status, drivenActiveStep.get());
                resetMonitorCurveWhenHomotopyChanges(monitor,
                                                     iteration,
                                                     drivenSolverAlgorithm,
                                                     drivenActiveHomotopyValue.get());
                monitor->appendStepPoint(status.currentStep,
                                         status.totalSteps,
                                         static_cast<double>(iteration.iteration),
                                         iteration.residualNorm);
                if (drivenMonitorThrottle->shouldUpdate(iteration.iteration)) {
                    const bool airMode = status.stage.contains(QStringLiteral("air"));
                    monitor->setStatusText(
                        QStringLiteral("Step %1/%2 | %3 %4 | iter %5")
                            .arg(status.currentStep)
                            .arg(status.totalSteps)
                            .arg(airMode ? QStringLiteral("ΔV") : QStringLiteral("dL"))
                            .arg(status.targetDelta, 0, 'g', 8)
                            .arg(iteration.iteration));
                    if (airMode && pressureAirDriven) {
                        monitor->setStatusText(
                            QStringLiteral("Step %1/%2 | Δp(kPa) %3 | iter %4")
                                .arg(status.currentStep)
                                .arg(status.totalSteps)
                                .arg(status.targetDelta / 1000.0, 0, 'g', 8)
                                .arg(iteration.iteration));
                    }
                    monitor->setSummaryText(formFindingIterationSummaryText(iteration, drivenSolverAlgorithm));
                    QCoreApplication::processEvents();
                }
            }
            return monitor != nullptr && monitor->stopRequested();
        };

    QApplication::setOverrideCursor(Qt::WaitCursor);
    QString solverError;
    bool solveOk = true;
    gt::analysis::DrivenSimulationResult drivenResult;
    try {
        drivenResult = gt::analysis::DrivenSimulationService::run(baseModel, baseResult, options);
    } catch (const std::exception& ex) {
        solverError = decodeExceptionText(ex.what());
        solveOk = false;
    } catch (...) {
        solverError = QStringLiteral("Unknown driven simulation failure.");
        solveOk = false;
    }
    QApplication::restoreOverrideCursor();

    if (!solveOk) {
        gt::analysis::AnalysisTask* failedTask = findAnalysisTask(taskId);
        if (failedTask == nullptr) {
            finishSolveMonitorSession(QStringLiteral("Driven simulation failed"),
                                      solverError.isEmpty() ? QStringLiteral("Solver failed.") : solverError);
            return false;
        }
        failedTask->runtimeStatus = QStringLiteral("failed");
        failedTask->runtimeMessage = solverError.isEmpty() ? QStringLiteral("Solver failed.") : solverError;
        finishSolveMonitorSession(QStringLiteral("Driven simulation failed"), failedTask->runtimeMessage);
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QStringLiteral("Driven Simulation"),
                              QStringLiteral("Driven simulation failed: %1").arg(failedTask->runtimeMessage));
        return false;
    }

    const std::vector<int> drivenTargetIds = normalizedDrivenTargetElementIds(drivenResult);
    gt::analysis::AnalysisTask* completedTask = findAnalysisTask(taskId);
    if (completedTask == nullptr) {
        finishSolveMonitorSession(QStringLiteral("Driven simulation completed"),
                                  QStringLiteral("Completed, but task state was refreshed before result writeback."));
        return false;
    }
    const bool drivenFullyConverged =
        drivenResult.stepCount > 0 && drivenResult.completedStepCount >= drivenResult.stepCount;
    completedTask->runtimeStatus =
        drivenResult.stoppedByUser
            ? QStringLiteral("pending")
            : (drivenFullyConverged ? QStringLiteral("completed") : QStringLiteral("failed"));
    const QString drivenRuntimeTargetText =
        drivenResult.driverMode == QStringLiteral("air")
            ? drivenInflationTargetSummary(drivenResult.targetInflationLoadIds)
            : (drivenResult.driverMode == QStringLiteral("joint")
                   ? drivenJointTargetSummary(drivenResult.drivenJointRanges)
                   : (drivenResult.driverMode == QStringLiteral("support")
                          ? drivenSupportTargetSummary(drivenResult.drivenSupportRanges)
                          : drivenTargetSummary(drivenTargetIds)));
    completedTask->runtimeMessage = QStringLiteral("Driven %1 | converged steps %2/%3 | last RMS residual %4")
                                        .arg(drivenRuntimeTargetText)
                                        .arg(drivenResult.completedStepCount)
                                        .arg(drivenResult.stepCount)
                                        .arg(drivenResult.stepResiduals.empty()
                                                 ? 0.0
                                                 : drivenResult.stepResiduals.back(),
                                             0,
                                             'e',
                                             3);
    completedTask->hasResult = !drivenResult.steps.empty();
    completedTask->drivenResult = drivenResult;
    if (gt::analysis::isValidDrivenResponseCurveConfig(preservedCurveConfig)) {
        completedTask->drivenResult.responseCurveConfig = preservedCurveConfig;
    } else {
        completedTask->drivenResult.responseCurveConfig = gt::analysis::defaultDrivenResponseCurveConfig();
        completedTask->drivenResult.responseCurveConfig.responseType = QStringLiteral("element_force");
        completedTask->drivenResult.responseCurveConfig.targetId = drivenTargetIds.empty() ? 0 : drivenTargetIds.front();
        completedTask->drivenResult.responseCurveConfig.component = QStringLiteral("force");
    }
    if (!drivenResult.steps.empty()) {
        completedTask->result = drivenResult.steps.back().formFindingResult;
        const gt::analysis::DrivenSimulationStepResult& finalStep = drivenResult.steps.back();
        gt::model::GuiModel finalDrivenModel =
            drivenResult.driverMode == QStringLiteral("air")
                && !finalStep.previewModel.generalizedNodes().empty()
                ? finalStep.previewModel
            : !drivenResult.baseModel.generalizedNodes().empty()
                ? drivenResult.baseModel
                : baseModel;
        if (drivenResult.driverMode != QStringLiteral("air") && !finalStep.targetLengths.empty()) {
            for (const auto& [elementId, restLength] :
                 gt::analysis::drivenElementRestLengthsAtStep(finalDrivenModel, drivenResult, finalStep)) {
                const gt::model::Element* element = finalDrivenModel.findElement(elementId);
                if (element == nullptr) {
                    continue;
                }
                finalDrivenModel.updateElement(element->id,
                                               element->analysisType,
                                               element->role,
                                               element->stiffness,
                                               restLength,
                                               element->forceValue,
                                               element->rhoOverE);
            }
        }
        QString previewError;
        if (!gt::analysis::buildPreviewModelFromResultFrame(finalDrivenModel,
                                                            finalStep.formFindingResult,
                                                            &completedTask->resultModel,
                                                            &previewError)) {
            completedTask->resultModel = finalDrivenModel;
        }
    }
    const QString drivenTargetText =
        drivenResult.driverMode == QStringLiteral("air")
            ? drivenInflationTargetSummary(drivenResult.targetInflationLoadIds)
            : (drivenResult.driverMode == QStringLiteral("joint")
                   ? drivenJointTargetSummary(drivenResult.drivenJointRanges)
                   : (drivenResult.driverMode == QStringLiteral("support")
                          ? drivenSupportTargetSummary(drivenResult.drivenSupportRanges)
                          : drivenTargetSummary(drivenTargetIds)));
    const QString drivenFinishTitle =
        drivenResult.stoppedByUser
            ? QStringLiteral("Driven simulation stopped")
            : (drivenFullyConverged
                   ? QStringLiteral("Driven simulation completed")
                   : QStringLiteral("Driven simulation partially converged"));
    const QString drivenFinishSummary =
        QStringLiteral("Driven %1 | converged steps %2/%3 | last RMS residual %4")
            .arg(drivenTargetText)
            .arg(drivenResult.completedStepCount)
            .arg(drivenResult.stepCount)
            .arg(drivenResult.stepResiduals.empty()
                     ? 0.0
                     : drivenResult.stepResiduals.back(),
                 0,
                 'e',
                 3);
    finishSolveMonitorSession(drivenFinishTitle, drivenFinishSummary);

    refreshTaskTreeView();
    updateDrivenAnimationUi();
    markProjectDirty();
    setStatusOverrideText(drivenResult.stoppedByUser
                              ? QStringLiteral("Driven simulation stopped | %1 | steps %2")
                                    .arg(drivenTargetText)
                                    .arg(drivenResult.completedStepCount)
                              : (drivenFullyConverged
                                     ? QStringLiteral("Driven simulation completed | %1 | steps %2/%3")
                                           .arg(drivenTargetText)
                                           .arg(drivenResult.completedStepCount)
                                           .arg(drivenResult.stepCount)
                                     : QStringLiteral("Driven simulation partially converged | %1 | steps %2/%3")
                                           .arg(drivenTargetText)
                                           .arg(drivenResult.completedStepCount)
                                           .arg(drivenResult.stepCount)));
    return !drivenResult.stoppedByUser;
}

QVector<MainWindow::DrivenBaseTaskRef> MainWindow::availableDrivenBaseTasks() const {
    QVector<DrivenBaseTaskRef> refs;
  
    const auto appendFromState =
        [&refs](const gt::design::ParameterDesignState& state, const QString& sourceKey, const QString& sourceLabel) {
            if (!gt::design::hasCompletedEquilibrium(state)) {
                return;
            }
            for (const auto& task : state.tasks) {
                if (task.typeKey != QStringLiteral("formfinding")
                    || gt::design::normalizedTaskStatus(task.runtimeStatus) != QStringLiteral("completed")
                    || !task.hasFormFindingResult) {
                    continue;
                }
                DrivenBaseTaskRef ref;
                ref.sourceKey = sourceKey;
                ref.taskId = task.id;
                ref.name = task.name;
                ref.label = QStringLiteral("%1 | %2").arg(sourceLabel, task.name);
                refs.push_back(ref);
            }
        };

    if (designedModelWorkflowKey_ == QStringLiteral("topology")) {
        appendFromState(topologyDesignState_, QStringLiteral("topology"), QStringLiteral("Topology"));
    } else if (designedModelWorkflowKey_ == QStringLiteral("shape")) {
        appendFromState(shapeDesignState_, QStringLiteral("shape"), QStringLiteral("Shape"));
    } else if (designedModelWorkflowKey_ == QStringLiteral("parameter")) {
        appendFromState(parameterDesignState_, QStringLiteral("parameter"), QStringLiteral("Parameter"));
    } else {
        appendFromState(topologyDesignState_, QStringLiteral("topology"), QStringLiteral("Topology"));
        appendFromState(parameterDesignState_, QStringLiteral("parameter"), QStringLiteral("Parameter"));
        appendFromState(shapeDesignState_, QStringLiteral("shape"), QStringLiteral("Shape"));
    }
      return refs;
}

bool MainWindow::resolveDrivenBaseTaskSource(const gt::analysis::DrivenSimulationOptions& options,
                                             gt::analysis::FormFindingResult* resultOut,
                                             gt::model::GuiModel* modelOut,
                                             QString* errorMessage) const {
    if (resultOut == nullptr || modelOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Internal error: invalid driven simulation output buffers.");
        }
        return false;
    }

    const gt::model::GuiModel* baselineModel = analysisBaselineModel();
    if (baselineModel == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Current model is empty; analysis baseline model is unavailable.");
        }
        return false;
    }

    const QString ownerWorkflow = designedModelWorkflowKey_.trimmed().toLower();
    const QString requestedWorkflow = options.baseTaskSourceKey.trimmed().toLower();
    const bool hasOwnerWorkflow = ownerWorkflow == QStringLiteral("topology")
                                  || ownerWorkflow == QStringLiteral("shape")
                                  || ownerWorkflow == QStringLiteral("parameter");
    const QString resolvedWorkflow = hasOwnerWorkflow
                                         ? ownerWorkflow
                                         : (requestedWorkflow == QStringLiteral("topology")
                                                ? QStringLiteral("topology")
                                                : (requestedWorkflow == QStringLiteral("shape")
                                                       ? QStringLiteral("shape")
                                                       : QStringLiteral("parameter")));
    const gt::design::ParameterDesignState* state = nullptr;
    QString sourceLabel = QStringLiteral("parameter-based");
    if (resolvedWorkflow == QStringLiteral("topology")) {
        state = &topologyDesignState_;
        sourceLabel = QStringLiteral("topology-based");
    } else if (resolvedWorkflow == QStringLiteral("shape")) {
        state = &shapeDesignState_;
        sourceLabel = QStringLiteral("shape-based");
    } else {
        state = &parameterDesignState_;
        sourceLabel = QStringLiteral("parameter-based");
    }
    if (!gt::design::hasCompletedEquilibrium(*state)) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(guiModel_.groundContactOptions(), false);
        return true;
    }

    const auto taskIt = std::find_if(state->tasks.begin(),
                                     state->tasks.end(),
                                     [&options](const gt::design::ParameterDesignTask& task) {
                                         return task.id == options.baseTaskId
                                                && task.typeKey == QStringLiteral("formfinding")
                                                && gt::design::normalizedTaskStatus(task.runtimeStatus) == QStringLiteral("completed")
                                                && task.hasFormFindingResult;
                                     });
    if (taskIt == state->tasks.end()) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(guiModel_.groundContactOptions(), false);
        return true;
    }

    *resultOut = taskIt->formFindingResult;
    *modelOut = *baselineModel;
    modelOut->setGroundContactOptions(guiModel_.groundContactOptions(), false);
    return true;
}

bool MainWindow::resolveStaticBaseResult(gt::analysis::FormFindingResult* resultOut,
                                         gt::model::GuiModel* modelOut,
                                         QString* errorMessage) const {
    if (resultOut == nullptr || modelOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Internal error: invalid static analysis output buffers.");
        }
        return false;
    }

    const gt::model::GuiModel* baselineModel = analysisBaselineModel();
    if (baselineModel == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Current model is empty; analysis baseline model is unavailable.");
        }
        return false;
    }

    const QString ownerWorkflow = designedModelWorkflowKey_.trimmed().toLower();
    const gt::design::ParameterDesignState* state = nullptr;
    QString sourceLabel = QStringLiteral("parameter-based");
    if (ownerWorkflow == QStringLiteral("topology")) {
        state = &topologyDesignState_;
        sourceLabel = QStringLiteral("topology-based");
    } else if (ownerWorkflow == QStringLiteral("shape")) {
        state = &shapeDesignState_;
        sourceLabel = QStringLiteral("shape-based");
    } else if (ownerWorkflow == QStringLiteral("parameter")) {
        state = &parameterDesignState_;
        sourceLabel = QStringLiteral("parameter-based");
    }

    if (state == nullptr || !gt::design::hasCompletedEquilibrium(*state)) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(guiModel_.groundContactOptions(), false);
        return true;
    }

    const auto taskIt = std::find_if(state->tasks.begin(),
                                     state->tasks.end(),
                                     [](const gt::design::ParameterDesignTask& task) {
                                         return task.typeKey == QStringLiteral("formfinding")
                                                && task.stepKey == QStringLiteral("equilibrium")
                                                && gt::design::normalizedTaskStatus(task.runtimeStatus) == QStringLiteral("completed")
                                                && task.hasFormFindingResult;
                                     });
    if (taskIt == state->tasks.end()) {
        *resultOut = gt::analysis::FormFindingResult();
        *modelOut = *baselineModel;
        modelOut->setGroundContactOptions(guiModel_.groundContactOptions(), false);
        return true;
    }

    *resultOut = taskIt->formFindingResult;
    *modelOut = *baselineModel;
    modelOut->setGroundContactOptions(guiModel_.groundContactOptions(), false);
    return true;
}

QVector<MainWindow::DrivenElementOption> MainWindow::availableDrivenElements() const {
    QVector<DrivenElementOption> options;
  
    const gt::model::GuiModel* sourceModel = analysisBaselineModel();
    if (sourceModel == nullptr) {
            return options;
    }
      const QSet<int> drivableElementIds = availableDrivenElementIdSet(*sourceModel);
  
    for (const auto& element : sourceModel->elements()) {
        if (!drivableElementIds.contains(element.id)) {
            continue;
        }
        if (!gt::model::isLineElement(element)) {
            continue;
        }
        if (element.subnodeIds.size() < 2) {
            continue;
        }
        DrivenElementOption option;
        option.id = element.id;
        const QString roleText = element.role.isEmpty() ? QStringLiteral("member") : element.role;
        if (element.subnodeIds.size() > 2) {
            const double totalLength = sourceModel->sequenceLengthPrecise(element.subnodeIds);
            const double totalRestLength = element.restLength > 0.0 ? element.restLength : totalLength;
            for (std::size_t idx = 1; idx < element.subnodeIds.size(); ++idx) {
                DrivenElementOption segmentOption = option;
                segmentOption.segmentIndex = static_cast<int>(idx);
                const std::vector<int> segmentSubnodes{element.subnodeIds[idx - 1], element.subnodeIds[idx]};
                const double segmentLength = sourceModel->sequenceLengthPrecise(segmentSubnodes);
                segmentOption.defaultLength =
                    totalLength > 0.0 ? totalRestLength * segmentLength / totalLength : segmentLength;
                segmentOption.label = QStringLiteral("Element %1 segment %2 | %3 | L0 %4")
                                          .arg(element.id)
                                          .arg(segmentOption.segmentIndex)
                                          .arg(roleText)
                                          .arg(segmentOption.defaultLength, 0, 'g', 6);
                segmentOption.shortLabel =
                    QStringLiteral("E%1-S%2").arg(element.id).arg(segmentOption.segmentIndex);
                options.push_back(segmentOption);
            }
        } else {
            option.defaultLength = element.restLength > 0.0
                                       ? element.restLength
                                       : sourceModel->lineElementLengthPrecise(element);
            option.label = QStringLiteral("Element %1 | %2 | L0 %3")
                               .arg(element.id)
                               .arg(roleText)
                               .arg(option.defaultLength, 0, 'g', 6);
            option.shortLabel = QStringLiteral("E%1").arg(element.id);
            options.push_back(option);
        }
    }
      return options;
}

MainWindow::DrivenElementOption MainWindow::drivenElementOptionForId(int elementId) const {
    DrivenElementOption option;
    option.id = elementId;
    const gt::model::GuiModel* sourceModel = analysisBaselineModel();
    if (sourceModel == nullptr || elementId <= 0) {
        return option;
    }
    const gt::model::Element* element = sourceModel->findElement(elementId);
    if (element == nullptr || !isRestLengthDriveTarget(*element)) {
        option.id = 0;
        return option;
    }
    option.defaultLength = element->restLength > 0.0
                               ? element->restLength
                               : sourceModel->lineElementLengthPrecise(*element);
    const QString roleText = element->role.isEmpty() ? QStringLiteral("member") : element->role;
    option.label = QStringLiteral("Element %1 | %2 | L0 %3")
                       .arg(element->id)
                       .arg(roleText)
                       .arg(option.defaultLength, 0, 'g', 6);
    option.shortLabel = QStringLiteral("E%1").arg(element->id);
    return option;
}

MainWindow::DrivenElementOption MainWindow::drivenElementOptionForSegment(int elementId, int segmentIndex) const {
    if (segmentIndex <= 0) {
        return drivenElementOptionForId(elementId);
    }
    DrivenElementOption option;
    option.id = elementId;
    option.segmentIndex = segmentIndex;
    const gt::model::GuiModel* sourceModel = analysisBaselineModel();
    if (sourceModel == nullptr || elementId <= 0) {
        option.id = 0;
        return option;
    }
    const gt::model::Element* element = sourceModel->findElement(elementId);
    if (element == nullptr
        || !isRestLengthDriveTarget(*element)
        || segmentIndex >= static_cast<int>(element->subnodeIds.size())) {
        option.id = 0;
        return option;
    }
    if (!gt::analysis::isDrivenFrictionSegmentCable(*element)) {
        // 只有连续 type1 索会按段驱动，其它多子节点单元点在哪一段都整根驱动。
        return drivenElementOptionForId(elementId);
    }
    const std::vector<int> segmentSubnodes{
        element->subnodeIds[static_cast<std::size_t>(segmentIndex - 1)],
        element->subnodeIds[static_cast<std::size_t>(segmentIndex)]
    };
    const double totalLength = sourceModel->sequenceLengthPrecise(element->subnodeIds);
    const double segmentLength = sourceModel->sequenceLengthPrecise(segmentSubnodes);
    const double totalRestLength = element->restLength > 0.0 ? element->restLength : totalLength;
    option.defaultLength = totalLength > 0.0 ? totalRestLength * segmentLength / totalLength : segmentLength;
    const QString roleText = element->role.isEmpty() ? QStringLiteral("member") : element->role;
    option.label = QStringLiteral("Element %1 segment %2 | %3 | L0 %4")
                       .arg(element->id)
                       .arg(segmentIndex)
                       .arg(roleText)
                       .arg(option.defaultLength, 0, 'g', 6);
    option.shortLabel = QStringLiteral("E%1-S%2").arg(element->id).arg(segmentIndex);
    return option;
}

bool MainWindow::executeModalAnalysisTask(gt::analysis::AnalysisTask& task) {
    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "模态分析"),
                             baseResultError.isEmpty()
                                 ? QCoreApplication::translate("CGCS", "模态分析需要可用的分析基准模型。")
                                 : baseResultError);
        return false;
    }

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("正在运行...");
    task.hasResult = false;
    task.modalResult = gt::analysis::ModalAnalysisResult();
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();

    solveStopRequested_.store(false);
    solveInProgress_ = true;
    QProgressDialog progress(QStringLiteral("正在准备模态分析..."),
                             QStringLiteral("停止"),
                             0,
                             100,
                             this);
    progress.setWindowTitle(QCoreApplication::translate("CGCS", "模态分析"));
    progress.setWindowModality(Qt::ApplicationModal);
    progress.setMinimumDuration(0);
    progress.setAutoClose(false);
    progress.setAutoReset(false);
    progress.setValue(0);
    progress.show();
    QCoreApplication::processEvents();
    auto closeModalProgress = [&]() {
        progress.close();
        solveInProgress_ = false;
        solveStopRequested_.store(false);
        QCoreApplication::processEvents();
    };
    gt::analysis::ModalAnalysisOptions modalOptions = task.modalOptions;
    modalOptions.progressCallback =
        [this, &progress](const gt::analysis::ModalAnalysisProgress& snapshot) {
            progress.setRange(0, 100);
            progress.setLabelText(QCoreApplication::translate("CGCS", "%1\n阶段: %2 | 进度: %3 / %4")
                                      .arg(snapshot.message, stabilityProgressStageLabel(snapshot.stageKey))
                                      .arg(snapshot.step)
                                      .arg(snapshot.totalSteps));
            progress.setValue(std::clamp(static_cast<int>(std::round(snapshot.progress * 100.0)), 0, 100));
            QCoreApplication::processEvents();
            const bool stopRequested = solveStopRequested_.load() || progress.wasCanceled();
            if (stopRequested) {
                solveStopRequested_.store(true);
            }
            return stopRequested;
        };

    gt::analysis::FormFindingOptions equilibriumOptions = task.options;
    applyTopSolverAdvancedOverrides(&equilibriumOptions);
    equilibriumOptions.considerLoads = !equilibriumOptions.activeLoadGroupIds.empty();
    equilibriumOptions.considerSelfWeight = task.options.considerSelfWeight;

    bool ok = true;
    QString solverError;
    gt::analysis::FormFindingResult equilibriumResult = baseResult;
    gt::analysis::ModalAnalysisResult modalResult;
    gt::model::GuiModel modalModel = baselineModel;
    try {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        {
            equilibriumOptions.initialGuess = baseResult.solution;
            equilibriumOptions.iterationCallback =
                [this, &progress](const gt::analysis::FormFindingIteration& iteration) {
                    progress.setRange(0, 0);
                    progress.setLabelText(QCoreApplication::translate("CGCS", "正在求解模态分析基准平衡态 | iter %1\n%2")
                                              .arg(iteration.iteration)
                                              .arg(formFindingIterationSummaryText(iteration)));
                    QCoreApplication::processEvents();
                    const bool stopRequested = solveStopRequested_.load() || progress.wasCanceled();
                    if (stopRequested) {
                        solveStopRequested_.store(true);
                    }
                    return stopRequested;
                };
            equilibriumResult = gt::analysis::FormFindingService::run(baselineModel,
                                                                      equilibriumOptions);
            if (equilibriumResult.exitFlag <= 0) {
                throw std::runtime_error("Modal base equilibrium solve did not converge.");
            }
        }
        QString previewError;
        if (!applyFormFindingResultForPreview(modalModel, equilibriumResult, &previewError)) {
            throw std::runtime_error(
                (previewError.isEmpty()
                     ? QStringLiteral("Failed to apply modal base equilibrium result.")
                     : previewError)
                    .toLocal8Bit()
                    .constData());
        }
        const gt::analysis::SolverTables modalTables =
            gt::analysis::FormFindingModelBuilder::build(modalModel,
                                                         gt::analysis::FormFindingOptions());
        const gt::math::Vector rebasedState =
            rebaseFormFindingStateToCurrentTables(equilibriumResult, modalTables);
        progress.setRange(0, 100);
        progress.setValue(0);
        modalResult = gt::analysis::ModalAnalysisService::analyze(modalTables,
                                                                  rebasedState,
                                                                  modalOptions);
        QApplication::restoreOverrideCursor();
    } catch (const std::exception& ex) {
        QApplication::restoreOverrideCursor();
        solverError = localizedModalAnalysisError(decodeExceptionText(ex.what()));
        ok = false;
    } catch (...) {
        QApplication::restoreOverrideCursor();
        solverError = QStringLiteral("未知的模态分析错误。");
        ok = false;
    }

    const bool canceled = solveStopRequested_.load() || progress.wasCanceled();
    if (canceled) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("用户已停止");
        closeModalProgress();
        refreshTaskTreeView();
        return false;
    }
    if (!ok) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("模态分析失败。") : solverError;
        closeModalProgress();
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QCoreApplication::translate("CGCS", "模态分析"),
                              QCoreApplication::translate("CGCS", "模态分析失败：%1").arg(task.runtimeMessage));
        return false;
    }

    const double firstHz = modalResult.frequencyHz.size() > 0 ? modalResult.frequencyHz(0) : 0.0;
    task.runtimeStatus = QStringLiteral("completed");
    task.runtimeMessage = QStringLiteral("模态阶数 %1 | 一阶频率 %2 Hz | %3")
                              .arg(modalResult.modeCount)
                              .arg(firstHz, 0, 'g', 6)
                              .arg(modalResult.massModelUsed);
    task.hasResult = true;
    task.modalResult = std::move(modalResult);
    task.result = gt::analysis::makeRuntimeResultFrame(equilibriumResult);
    task.resultModel = std::move(modalModel);
    progress.setRange(0, 100);
    progress.setValue(100);
    progress.setLabelText(task.runtimeMessage);
    QCoreApplication::processEvents();
    closeModalProgress();
    refreshTaskTreeView();
    refreshSceneModelBindings();
    markProjectDirty();
    setStatusOverrideText(QCoreApplication::translate("CGCS", "模态分析完成 | %1").arg(task.runtimeMessage));
    return true;
}

bool MainWindow::editDynamicAnalysisTask(gt::analysis::AnalysisTask& task,
                                         bool useAutomaticOutputStrideDefault) {
    if (!ensureAnalysisPrerequisite(QCoreApplication::translate("CGCS", "动力时程分析"))) {
        return false;
    }
    DynamicAnalysisTaskDialog dialog(this);
    // 提供可断索单元列表，供断索分析类型的下拉选取。须用分析实际所用模型
    // （analysisBaselineModel：优先 designedModel，其 element.id 与求解时 lineElementIds 一致），
    // 而非 guiModel_——分析跑在设计模型上时 guiModel_ 可能为空，导致断索单元 id 取不到。
    std::vector<std::pair<int, QString>> cables;
    QVector<int> cableIds;
    std::vector<DynamicAnalysisTaskDialog::VelocityImpactTargetOption> velocityTargets;
    const gt::model::GuiModel* dialogModel = analysisBaselineModel();
    if (dialogModel != nullptr) {
        const gt::model::GuiModel* model = dialogModel;
        for (const gt::model::GeneralizedNode& node : model->generalizedNodes()) {
            if (node.id <= 0 || node.subnodes.empty()) {
                continue;
            }
            const bool rigidBody =
                node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) != 0;
            QString label = rigidBody ? QCoreApplication::translate("CGCS", "刚体 %1").arg(node.id)
                                      : QCoreApplication::translate("CGCS", "节点 %1").arg(node.id);
            if (!node.name.trimmed().isEmpty()) {
                label += QStringLiteral(" | %1").arg(node.name);
            }
            if (rigidBody) {
                label += QCoreApplication::translate("CGCS", "（整体平动）");
            }
            velocityTargets.push_back({node.id, label});
        }
        for (const gt::model::Element& element : model->elements()) {
            if (gt::model::isLineElement(element) && !gt::model::isAxialSpring(element)) {
                cables.emplace_back(element.id, QCoreApplication::translate("CGCS", "单元 %1").arg(element.id));
                cableIds.push_back(element.id);
            }
        }
    }
    if (dialogModel) dialog.setJointMotorModel(*dialogModel);
    dialog.setAvailableCableElements(cables);
    dialog.setVelocityImpactTargets(velocityTargets);
    if (dialogModel != nullptr) {
        const gt::model::GuiModel* model = dialogModel;
        std::vector<DynamicAnalysisTaskDialog::LoadGroupOption> loadGroups;
        for (const auto& g : staticLoadGroupOptions(*model)) {
            loadGroups.push_back({g.id, g.name});
        }
        dialog.setLoadGroupOptions(loadGroups);
    }
    {
        // 可作为初始状态的已求解静力任务（"静力平衡起步"模式引用其收敛解）。
        std::vector<DynamicAnalysisTaskDialog::StaticTaskOption> staticTasks;
        for (const gt::analysis::AnalysisTask& candidate : analysisTaskState_.tasks) {
            if (candidate.typeKey == QStringLiteral("static") && candidate.hasResult
                && candidate.result.exitFlag > 0 && candidate.result.solution.size() > 0
                && candidate.runtimeStatus == QStringLiteral("completed")) {
                staticTasks.push_back(
                    {candidate.id,
                     candidate.name.trimmed().isEmpty()
                         ? QStringLiteral("静力任务 %1").arg(candidate.id)
                         : candidate.name,
                     candidate.options.considerGroundContact && dialogModel != nullptr
                         && dialogModel->groundContactOptions().enabled});
            }
        }
        dialog.setStaticTaskOptions(staticTasks);
    }

    // 旧项目曾允许把速度冲击挂到普通/梁单元。新界面只允许节点，因此打开任务时把
    // 仍可解析的旧目标无损展开到其端节点；无法解析的旧项在接受编辑后仍原样保留，
    // 避免仅打开一次对话框就静默丢数据。
    gt::analysis::AnalysisTask dialogTask = task;
    std::vector<gt::analysis::DynamicVelocityImpact> unresolvedLegacyVelocityImpacts;
    if (!dialogTask.dynamicOptions.velocityImpacts.empty()) {
        std::vector<gt::analysis::DynamicVelocityImpact> nodeOnlyImpacts;
        for (const gt::analysis::DynamicVelocityImpact& impact :
             dialogTask.dynamicOptions.velocityImpacts) {
            if (impact.targetKind == gt::analysis::DynamicVelocityTargetKind::Node) {
                nodeOnlyImpacts.push_back(impact);
                continue;
            }
            std::unordered_set<int> ownerIds;
            if (dialogModel != nullptr
                && impact.targetKind == gt::analysis::DynamicVelocityTargetKind::Element) {
                if (const gt::model::Element* element =
                        dialogModel->findElement(impact.targetId)) {
                    for (int subnodeId : element->subnodeIds) {
                        const int ownerId = dialogModel->ownerNodeIdForSubnode(subnodeId);
                        if (ownerId > 0) {
                            ownerIds.insert(ownerId);
                        }
                    }
                }
            } else if (dialogModel != nullptr && impact.targetKind
                       == gt::analysis::DynamicVelocityTargetKind::BeamElement) {
                if (const gt::model::BeamElement* beam =
                        dialogModel->findBeamElement(impact.targetId)) {
                    for (int subnodeId : {beam->startSubnodeId, beam->endSubnodeId}) {
                        const int ownerId = dialogModel->ownerNodeIdForSubnode(subnodeId);
                        if (ownerId > 0) {
                            ownerIds.insert(ownerId);
                        }
                    }
                }
            }
            if (ownerIds.empty()) {
                unresolvedLegacyVelocityImpacts.push_back(impact);
                continue;
            }
            for (int ownerId : ownerIds) {
                gt::analysis::DynamicVelocityImpact migrated = impact;
                migrated.targetKind = gt::analysis::DynamicVelocityTargetKind::Node;
                migrated.targetId = ownerId;
                nodeOnlyImpacts.push_back(std::move(migrated));
            }
        }
        dialogTask.dynamicOptions.velocityImpacts = std::move(nodeOnlyImpacts);
    }
    dialog.setTask(dialogTask, useAutomaticOutputStrideDefault);

    // 对话框须非模态，使断索/速度冲击目标可从视口连续点选；用 QEventLoop 等待返回。
    dialog.setModal(false);
    enum class DynamicViewportPick {
        None,
        Cable,
        VelocityNode
    };
    DynamicViewportPick activePick = DynamicViewportPick::None;
    std::optional<SceneViewportWidget::DisplayOptions> displayBeforeVelocityNodePick;
    auto stopDynamicPick = [&]() {
        if (activePick == DynamicViewportPick::None) {
            return;
        }
        activePick = DynamicViewportPick::None;
        if (viewport_ != nullptr) {
            if (viewport_->pickMode() != SceneViewportWidget::PickMode::None) {
                viewport_->endPickMode();
            }
            viewport_->clearElementPickFilter();
            viewport_->setNodePickIsolationEnabled(false);
            if (displayBeforeVelocityNodePick.has_value()) {
                viewport_->setDisplayOptions(*displayBeforeVelocityNodePick);
                displayBeforeVelocityNodePick.reset();
            }
        }
        clearStatusOverrideText();
    };
    QMetaObject::Connection pickReqConn =
        connect(&dialog, &DynamicAnalysisTaskDialog::pickCableFromViewportRequested, this, [&]() {
            if (viewport_ == nullptr || cableIds.isEmpty()) {
                setStatusOverrideText(QCoreApplication::translate("CGCS", "当前模型没有可拾取的索（线）单元。"));
                return;
            }
            stopDynamicPick();
            activePick = DynamicViewportPick::Cable;
            viewport_->setElementPickFilter(cableIds);
            viewport_->beginElementPick(
                QStringLiteral("点击索单元（可连续点选），完成后回到对话框设置参数。"));
            setStatusOverrideText(QCoreApplication::translate("CGCS", "索单元拾取中：点击索单元添加一行。"));
        });
    QMetaObject::Connection velocityNodePickReqConn =
        connect(&dialog,
                &DynamicAnalysisTaskDialog::pickVelocityNodeFromViewportRequested,
                this,
                [&]() {
                    if (viewport_ == nullptr) {
                        return;
                    }
                    stopDynamicPick();
                    activePick = DynamicViewportPick::VelocityNode;
                    viewport_->clearElementPickFilter();
                    displayBeforeVelocityNodePick = viewport_->displayOptions();
                    SceneViewportWidget::DisplayOptions nodeOnlyOptions =
                        *displayBeforeVelocityNodePick;
                    // 点选期间显示一个普通节点代表点和完整刚体实体，不再显示刚体子节点。
                    nodeOnlyOptions.showEntities = true;
                    nodeOnlyOptions.showNodes = true;
                    nodeOnlyOptions.showReference = false;
                    nodeOnlyOptions.showValues = false;
                    nodeOnlyOptions.showConstraints = false;
                    nodeOnlyOptions.showLoads = false;
                    nodeOnlyOptions.showMembranes = false;
                    nodeOnlyOptions.showGround = false;
                    nodeOnlyOptions.showGroundReactions = false;
                    nodeOnlyOptions.showOnlySelection = false;
                    viewport_->setDisplayOptions(nodeOnlyOptions);
                    viewport_->setNodePickIsolationEnabled(true);
                    viewport_->beginOwnerPick(
                        QStringLiteral("点击要设置速度冲击的节点或刚体（可连续点选）。"));
                    setStatusOverrideText(
                        QCoreApplication::translate("CGCS", "速度冲击拾取中：当前仅显示节点/刚体，点击添加事件。"));
                });
    QMetaObject::Connection elementPickedConn;
    QMetaObject::Connection ownerPickedConn;
    QMetaObject::Connection pickModeEndedConn;
    if (viewport_ != nullptr) {
        pickModeEndedConn = connect(
            viewport_, &SceneViewportWidget::pickModeEnded, this, [&]() {
                // Esc 等全局入口会直接结束视口拾取；同步恢复速度点选前的显示状态。
                if (activePick != DynamicViewportPick::None) {
                    stopDynamicPick();
                }
            });
        elementPickedConn = connect(
            viewport_, &SceneViewportWidget::elementPicked, this, [&](int elementId) {
                if (viewport_ == nullptr
                    || viewport_->pickMode() != SceneViewportWidget::PickMode::Element) {
                    return;
                }
                if (activePick == DynamicViewportPick::Cable) {
                    if (!cableIds.contains(elementId)) {
                        setStatusOverrideText(QCoreApplication::translate("CGCS", "只能拾取索（线）单元。"));
                        return;
                    }
                    dialog.addPickedCable(elementId);
                    viewport_->flashHighlightedElementIds({elementId});
                    setStatusOverrideText(QCoreApplication::translate("CGCS", "已添加索单元 %1。").arg(elementId));
                }
            });
        ownerPickedConn = connect(
            viewport_, &SceneViewportWidget::ownerPicked, this, [&](int ownerId) {
                if (activePick != DynamicViewportPick::VelocityNode || viewport_ == nullptr
                    || viewport_->pickMode() != SceneViewportWidget::PickMode::Owner) {
                    return;
                }
                dialog.addPickedVelocityNode(ownerId);
                viewport_->flashHighlightedOwnerIds({ownerId});
                setStatusOverrideText(
                    QCoreApplication::translate("CGCS", "已添加速度冲击节点/刚体 %1。").arg(ownerId));
            });
    }

    QEventLoop loop;
    int code = QDialog::Rejected;
    QMetaObject::Connection finishedConn =
        connect(&dialog, &QDialog::finished, this, [&](int c) {
            code = c;
            loop.quit();
        });
    gt::ui::placeDialogTopRight(&dialog, this);
    dialog.show();
    dialog.raise();
    dialog.activateWindow();
    loop.exec();

    if (finishedConn) {
        disconnect(finishedConn);
    }
    if (pickReqConn) {
        disconnect(pickReqConn);
    }
    if (velocityNodePickReqConn) {
        disconnect(velocityNodePickReqConn);
    }
    if (elementPickedConn) {
        disconnect(elementPickedConn);
    }
    if (ownerPickedConn) {
        disconnect(ownerPickedConn);
    }
    if (pickModeEndedConn) {
        disconnect(pickModeEndedConn);
    }
    stopDynamicPick();
    refreshViewportSelectionVisuals();

    if (code != QDialog::Accepted) {
        return false;
    }
    task = dialog.resultTask();
    task.dynamicOptions.velocityImpacts.insert(
        task.dynamicOptions.velocityImpacts.end(),
        unresolvedLegacyVelocityImpacts.begin(),
        unresolvedLegacyVelocityImpacts.end());
    return true;
}

bool MainWindow::executeDynamicAnalysisTask(gt::analysis::AnalysisTask& task) {
    if (task.dynamicOptions.analysisType == QStringLiteral("cable_rupture")
        && task.dynamicOptions.cableRuptures.empty()
        && !task.dynamicOptions.autoRuptureByStress) {
        QMessageBox::warning(
            this,
            QCoreApplication::translate("CGCS", "断索动力分析"),
            QCoreApplication::translate("CGCS", "该断索分析任务没有任何断索事件，结构会保持平衡（变形为 0）。\n"
                           "请编辑任务，在断索页用下拉或“在绘图区点选”添加要切断的索单元与断裂时刻，"
                           "或勾选“自动识别断索（应力触发）”后再运行。"));
        return false;
    }
    if (task.dynamicOptions.analysisType == QStringLiteral("driven")
        && task.dynamicOptions.cableDrives.empty()
        && !(analysisBaselineModel() && gt::analysis::hasActiveDrives(*analysisBaselineModel(), task.dynamicOptions))
        && task.dynamicOptions.robotDynamics.value(QStringLiteral("motors")).toArray().isEmpty()) {
        QMessageBox::warning(
            this,
            QCoreApplication::translate("CGCS", "驱动动力分析"),
            QCoreApplication::translate("CGCS", "该驱动分析任务没有任何驱动计划，结构会保持平衡（变形为 0）。\n"
                           "请在分析页的关节驱动中启用至少一个轴，或添加索原长变化计划。"));
        return false;
    }
    clearAnalysisPreviewCache();
    gt::analysis::FormFindingResult baseResult;
    gt::model::GuiModel baselineModel;
    QString baseResultError;
    if (!resolveStaticBaseResult(&baseResult, &baselineModel, &baseResultError)) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "动力时程分析"),
                             baseResultError.isEmpty()
                                 ? QCoreApplication::translate("CGCS", "动力时程分析需要可用的分析基准模型。")
                                 : baseResultError);
        return false;
    }

    task.runtimeStatus = QStringLiteral("running");
    task.runtimeMessage = QStringLiteral("正在运行...");
    task.hasResult = false;
    task.dynamicResult = gt::analysis::DynamicAnalysisResult();
    task.staticResult = gt::analysis::AnalysisTask::StaticResult();
    task.result = gt::analysis::FormFindingResult();
    task.resultModel.clear();
    refreshTaskTreeView();
    updateSelectionStatusText();

    QProgressDialog progress(QStringLiteral("正在运行动力时程分析..."),
                             QStringLiteral("停止"), 0, 100, this);
    progress.setWindowTitle(QCoreApplication::translate("CGCS", "动力时程分析"));
    progress.setWindowModality(Qt::ApplicationModal);
    progress.setMinimumDuration(0);
    progress.setAutoClose(false);
    progress.setAutoReset(false);
    progress.setValue(0);
    progress.show();
    QCoreApplication::processEvents();
    solveStopRequested_.store(false);
    solveInProgress_ = true;
    auto closeProgress = [&]() {
        progress.close();
        solveInProgress_ = false;
        solveStopRequested_.store(false);
        QCoreApplication::processEvents();
    };

    bool ok = true;
    QString solverError;
    gt::analysis::DynamicAnalysisResult dynResult;
    gt::model::GuiModel dynModel = baselineModel;
    gt::analysis::SolverTables tables;
    gt::analysis::CasadiEquilibriumSystem system;
    try {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        gt::analysis::FormFindingOptions equilibriumOptions = task.options;
        equilibriumOptions.considerLoads = !equilibriumOptions.activeLoadGroupIds.empty();
        equilibriumOptions.initialGuess = baseResult.solution;
        gt::analysis::FormFindingResult equilibriumResult =
            gt::analysis::FormFindingService::run(baselineModel, equilibriumOptions);
        if (equilibriumResult.exitFlag <= 0) {
            throw std::runtime_error("动力时程基准平衡求解未收敛。");
        }
        const bool materialReference=!task.dynamicOptions.considerCableFriction
            && !gt::model::modelContactOptions(baselineModel).value("surfaceContacts").toArray().isEmpty();
        QString previewError;
        if (!applyFormFindingResultForPreview(dynModel, equilibriumResult, &previewError)) {
            throw std::runtime_error(previewError.isEmpty()
                                         ? std::string("无法应用动力时程基准平衡结果。")
                                         : previewError.toStdString());
        }
        // 动力残差需保留静力荷载，使结构在“带载平衡态”附近振动（地震/驱动均如此），
        // 否则会从带载几何弹回无载态，污染动力响应。
        gt::analysis::FormFindingOptions dynTableOptions = equilibriumOptions;
        dynTableOptions.includeJointMotors =
            task.dynamicOptions.useJointMotors && task.dynamicOptions.analysisType == "driven";
        dynTableOptions.initialGuess = gt::math::Vector();
        tables = gt::analysis::buildDynamicTables(materialReference ? baselineModel : dynModel,
                                                   dynTableOptions, task.dynamicOptions);
        system = gt::analysis::CasadiEquilibriumSystemBuilder::build(tables);
        const gt::math::Vector rebasedState =
            dynamicEquilibriumState(equilibriumResult,tables,system,materialReference);

        gt::analysis::DynamicAnalysisOptions dynOptions = task.dynamicOptions;
        dynOptions.considerStaticLoads = true;
        dynOptions.storeDeformedNodeTables = false;
        dynOptions.progressCallback =
            [this, &progress](const gt::analysis::DynamicAnalysisProgress& snapshot) {
                progress.setRange(0, 100);
                progress.setLabelText(QCoreApplication::translate("CGCS", "时间步 %1 / %2 | t = %3 s")
                                          .arg(snapshot.step)
                                          .arg(snapshot.totalSteps)
                                          .arg(snapshot.time, 0, 'g', 4));
                progress.setValue(std::clamp(static_cast<int>(std::round(snapshot.progress * 100.0)), 0, 100));
                QCoreApplication::processEvents();
                const bool stopRequested = solveStopRequested_.load() || progress.wasCanceled();
                if (stopRequested) {
                    solveStopRequested_.store(true);
                }
                return !stopRequested;
            };
        dynResult = gt::analysis::DynamicAnalysisService::analyze(tables, rebasedState, dynOptions);
        QApplication::restoreOverrideCursor();
    } catch (const std::exception& ex) {
        QApplication::restoreOverrideCursor();
        solverError = decodeExceptionText(ex.what());
        ok = false;
    } catch (...) {
        QApplication::restoreOverrideCursor();
        solverError = QStringLiteral("未知的动力时程分析错误。");
        ok = false;
    }

    if (solveStopRequested_.load() || progress.wasCanceled()) {
        task.runtimeStatus = QStringLiteral("pending");
        task.runtimeMessage = QStringLiteral("用户已停止");
        closeProgress();
        refreshTaskTreeView();
        return false;
    }
    if (!ok) {
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = solverError.isEmpty() ? QStringLiteral("动力时程分析失败。") : solverError;
        closeProgress();
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QCoreApplication::translate("CGCS", "动力时程分析"),
                              QCoreApplication::translate("CGCS", "动力时程分析失败：%1").arg(task.runtimeMessage));
        return false;
    }

    // 将逐帧结果装入静力载体 staticResult，复用静力后处理（动画 + 时间轴响应曲线）。
    gt::analysis::AnalysisTask::StaticResult staticResult;
    staticResult.loadSteppingEnabled = false;
    staticResult.referenceModel = dynModel;
    staticResult.responseXAxisLabel = QStringLiteral("时间 (s)");
    staticResult.responseCurveConfig = defaultStaticResponseCurveConfig();
    staticResult.responseCurveConfig.responseType = QStringLiteral("node_displacement");
    staticResult.responseCurveConfig.component = QStringLiteral("umag");
    // 断索动力：被断索在断裂时刻后内力应为 0（否则 buildResultFrame 用完整 EA 在已分离的两端
    // 算出巨大假张力，污染内力包络）。逐帧清零已断索的内力。
    const double ruptureTimeStep = dynResult.timeStepUsed > 0.0
                                       ? dynResult.timeStepUsed
                                       : task.dynamicOptions.timeStep;
    const double ruptureHalfDt = 0.5 * std::max(0.0, ruptureTimeStep);
    const auto zeroRupturedFrameForces =
        [&](gt::analysis::FormFindingResult& frame, double frameTime) {
            // 用实际发生的断索（含自动应力触发，运行期才确定）而非 options.cableRuptures。
            for (const gt::analysis::CableRuptureEvent& ev : dynResult.triggeredRuptures) {
                if (ev.elementId <= 0 || ev.ruptureTime > frameTime + ruptureHalfDt) {
                    continue;
                }
                for (std::size_t i = 0; i < tables.modelElementIds.size()
                                        && i < frame.elementForces.size();
                     ++i) {
                    if (tables.modelElementIds[i] == ev.elementId) {
                        frame.elementForces[i] = 0.0;
                        break;
                    }
                }
            }
        };
    // 驱动动力：被驱动索的内力须用该帧时刻的原长计算（与后台路径同口径，见
    // runBackgroundDynamicSolve）。逐帧把驱动索原长写成 L0+ΔL(t) 再建帧。
    struct FrameDrive {
        int row = -1;
        double baseRestLength = 0.0;
        const gt::analysis::DrivenCableSchedule* schedule = nullptr;
    };
    std::vector<FrameDrive> frameDrives;
    {
        const int lineRowOffset = std::max(
            0, static_cast<int>(tables.elementTable.rows())
                   - static_cast<int>(tables.lineElementIds.size()));
        for (const gt::analysis::DrivenCableSchedule& drive : task.dynamicOptions.cableDrives) {
            for (std::size_t i = 0; i < tables.lineElementIds.size(); ++i) {
                if (tables.lineElementIds[i] == drive.elementId) {
                    FrameDrive frameDrive;
                    frameDrive.row = lineRowOffset + static_cast<int>(i);
                    frameDrive.baseRestLength = tables.elementTable(frameDrive.row, 4);
                    frameDrive.schedule = &drive;
                    frameDrives.push_back(frameDrive);
                    break;
                }
            }
        }
    }
    std::vector<int> frictionFrameRows;
    QString framePostError;
    gt::analysis::DynamicAnalysisService::buildFrictionFrameRowMap(
        dynResult, tables, &frictionFrameRows, &framePostError);
    const bool hasFrameRestLengthOverrides =
        !frameDrives.empty() || !frictionFrameRows.empty();
    gt::analysis::SolverTables dynamicFrameTables;
    if (hasFrameRestLengthOverrides) {
        dynamicFrameTables = tables;
    }
    const auto frameTablesAt = [&](const gt::analysis::DynamicStepState& dynStep)
        -> const gt::analysis::SolverTables* {
        if (!framePostError.isEmpty()) {
            return nullptr;
        }
        for (const FrameDrive& frameDrive : frameDrives) {
            if (frameDrive.row >= 0 && frameDrive.row < dynamicFrameTables.elementTable.rows()) {
                dynamicFrameTables.elementTable(frameDrive.row, 4) =
                    std::max(frameDrive.baseRestLength * 1.0e-6, frameDrive.baseRestLength
                        + gt::analysis::drivenCableDeltaAt(*frameDrive.schedule, dynStep.time));
            }
        }
        if (!gt::analysis::DynamicAnalysisService::applyFrictionFrameRestLengths(
                frictionFrameRows, dynStep, &dynamicFrameTables, &framePostError)) {
            return nullptr;
        }
        return hasFrameRestLengthOverrides ? &dynamicFrameTables : &tables;
    };
    int frameNo = 0;
    for (const auto& dynStep : dynResult.steps) {
        ++frameNo;
        gt::analysis::AnalysisTask::StaticStepResult frameStep;
        frameStep.index = frameNo;
        frameStep.loadFactor = dynStep.time;
        frameStep.success = true;
        frameStep.exitFlag = 1;
        frameStep.residualNorm = dynStep.residualNorm;
        // 逐帧只存轻量帧（去掉梁刚度矩阵/刚体记录等渲染用不到的重型数据），
        // 避免数千帧时内存爆炸。
        const gt::analysis::SolverTables* frameTables = frameTablesAt(dynStep);
        if (!frameTables) {
            break;
        }
        gt::analysis::FormFindingResult fullFrame = gt::analysis::buildResultFrame(
            *frameTables, system.coordinateFunction, dynStep.displacement, dynResult.dofNumber);
        fullFrame.frameForces = dynStep.frameForces;
        zeroRupturedFrameForces(fullFrame, dynStep.time);
        enforceUnilateralForces(fullFrame,task.dynamicOptions);
        frameStep.formFindingResult = gt::analysis::makeRuntimeResultFrame(fullFrame);
        staticResult.steps.push_back(std::move(frameStep));
        staticResult.responseXAxisValues.push_back(dynStep.time);
    }
    if (!framePostError.isEmpty()) {
        task.dynamicResult = std::move(dynResult);
        task.runtimeStatus = QStringLiteral("failed");
        task.runtimeMessage = framePostError;
        closeProgress();
        refreshTaskTreeView();
        QMessageBox::critical(this,
                              QCoreApplication::translate("CGCS", "动力时程分析"),
                              QCoreApplication::translate("CGCS", "动力后处理失败：%1").arg(framePostError));
        return false;
    }
    staticResult.stepCount = static_cast<int>(staticResult.steps.size());
    staticResult.completedStepCount = staticResult.stepCount;
    if (staticResult.responseCurveConfig.targetId == 0) {
        for (const auto& node : dynModel.generalizedNodes()) {
            if (!node.subnodes.empty()) {
                staticResult.responseCurveConfig.targetId = node.subnodes.front().id;
                break;
            }
        }
    }

    task.staticResult = std::move(staticResult);
    task.dynamicResult = std::move(dynResult);
    if (!task.staticResult.steps.empty()) {
        const gt::analysis::FormFindingResult& lastFrame = task.staticResult.steps.back().formFindingResult;
        task.result = gt::analysis::makeRuntimeResultFrame(lastFrame);
        QString previewError;
        gt::model::GuiModel finalModel;
        if (gt::analysis::buildPreviewModelFromResultFrame(dynModel, lastFrame, &finalModel, &previewError)) {
            task.resultModel = finalModel;
        } else {
            task.resultModel = dynModel;
        }
        // 断索动力：最终态(内力包络/最终内力的 sceneModel)移除所有已断索（用实际触发列表）。
        for (const gt::analysis::CableRuptureEvent& ev : task.dynamicResult.triggeredRuptures) {
            if (ev.elementId > 0) {
                task.resultModel.removeElement(ev.elementId);
            }
        }
    } else {
        task.resultModel = dynModel;
    }
    task.hasResult = !task.staticResult.steps.empty();
    task.runtimeStatus = task.dynamicResult.completed ? QStringLiteral("completed") : QStringLiteral("failed");
    task.runtimeMessage = QStringLiteral("帧 %1/%2 | 步长 %3 s | %4")
                              .arg(task.dynamicResult.completedSteps)
                              .arg(task.dynamicResult.totalSteps)
                              .arg(task.dynamicResult.timeStepUsed > 0.0
                                       ? task.dynamicResult.timeStepUsed
                                       : task.dynamicOptions.timeStep,
                                   0, 'g', 4)
                              .arg(task.dynamicResult.integratorUsed);
    // 未完成时把失败原因（含残差）显式带出来，便于判断是发散/奇异/容差问题。
    QString dynamicFailureReason;
    if (!task.dynamicResult.completed && !task.dynamicResult.warnings.empty()) {
        dynamicFailureReason = task.dynamicResult.warnings.front();
        task.runtimeMessage += QStringLiteral(" | %1").arg(dynamicFailureReason);
    }

    closeProgress();
    refreshTaskTreeView();
    refreshSceneModelBindings();
    markProjectDirty();
    if (!task.dynamicResult.completed) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "动力时程分析"),
                             dynamicFailureReason.isEmpty()
                                 ? QCoreApplication::translate("CGCS", "动力时程分析未完成：%1").arg(task.runtimeMessage)
                                 : dynamicFailureReason);
    }
    setStatusOverrideText(QCoreApplication::translate("CGCS", "动力时程分析%1 | %2")
                              .arg(task.dynamicResult.completed ? QCoreApplication::translate("CGCS", "完成")
                                                               : QCoreApplication::translate("CGCS", "未完成"))
                              .arg(task.runtimeMessage));
    return true;
}

bool MainWindow::editDrivenSimulationTask(gt::analysis::AnalysisTask& task) {
      if (!ensureAnalysisPrerequisite(QStringLiteral("Driven Simulation"))) {
            return false;
    }
    const QVector<DrivenBaseTaskRef> baseTaskRefs = availableDrivenBaseTasks();
    const QVector<DrivenSimulationTaskDialog::BaseTaskOption> dialogBaseOptions =
        toDialogBaseTaskOptions(baseTaskRefs);
    const gt::model::GuiModel* baselineModelForLoads = analysisBaselineModel();
    const std::vector<DrivenSimulationTaskDialog::LoadGroupOption> dialogLoadOptions =
        baselineModelForLoads != nullptr
            ? drivenLoadGroupOptions(*baselineModelForLoads)
            : std::vector<DrivenSimulationTaskDialog::LoadGroupOption>();

    // 新建的线驱动任务从一个空驱动组开始：先填 ΔL 与起止步，再拾取单元。
    gt::analysis::AnalysisTask workingTask = editableDrivenTaskSnapshot(task);
    auto dialogElementOptionsForTask =
        [this](const gt::analysis::AnalysisTask& sourceTask) {
            QVector<DrivenElementOption> refs;
            for (const gt::analysis::DrivenElementDriveRange& range : sourceTask.drivenOptions.drivenElementRanges) {
                DrivenElementOption option = drivenElementOptionForSegment(range.elementId, range.segmentIndex);
                if (option.id > 0) {
                    refs.push_back(option);
                }
            }
            if (refs.isEmpty()) {
                for (int elementId : normalizedDrivenTargetElementIds(sourceTask.drivenOptions)) {
                    DrivenElementOption option = drivenElementOptionForId(elementId);
                    if (option.id > 0) {
                        refs.push_back(option);
                    }
                }
            }
            return toDialogElementOptions(refs);
        };

    DrivenSimulationTaskDialog dialog(this);
    DrivenSimulationTaskDialog* dialogPtr = &dialog;
    dialog.setBaseTaskOptions(dialogBaseOptions);
    dialog.setElementOptions(dialogElementOptionsForTask(workingTask));
    if (baselineModelForLoads != nullptr) {
        QSet<int> frictionSegmentCableIds;
        for (const gt::model::Element& element : baselineModelForLoads->elements()) {
            if (gt::analysis::isDrivenFrictionSegmentCable(element)) {
                frictionSegmentCableIds.insert(element.id);
            }
        }
        dialog.setFrictionSegmentCableIds(frictionSegmentCableIds);
        dialog.setInflationLoadOptions(toDialogInflationLoadOptions(*baselineModelForLoads));
        dialog.setJointOptions(toDialogJointOptions(*baselineModelForLoads));
        dialog.setSupportOptions(toDialogSupportOptions(*baselineModelForLoads));
        dialog.setContactModel(baselineModelForLoads);
    }
    dialog.setLoadGroupOptions(dialogLoadOptions);

    bool pickActive = false;
    QMetaObject::Connection elementConnection;
    QMetaObject::Connection elementBoxConnection;
    QMetaObject::Connection constraintConnection;
    QMetaObject::Connection pickConnection;
    QMetaObject::Connection previewConnection;

    auto stopElementPick = [&]() {
        if (!pickActive) {
            return;
        }
        pickActive = false;
        if (viewport_ != nullptr
            && (viewport_->pickMode() == SceneViewportWidget::PickMode::Element
                || viewport_->pickMode() == SceneViewportWidget::PickMode::Constraint)) {
            viewport_->endPickMode();
        }
        clearStatusOverrideText();
    };

    auto addPickedElement = [&](int pickedElementId, int segmentIndex) {
        if (pickedElementId <= 0) {
            return;
        }
        segmentIndex = std::max(0, segmentIndex);
        const gt::model::GuiModel* baselineModel = analysisBaselineModel();
        const gt::model::Element* pickedElement =
            baselineModel != nullptr ? baselineModel->findElement(pickedElementId) : nullptr;
        const bool validDrivenElement =
            baselineModel != nullptr
            && pickedElement != nullptr
            && isRestLengthDriveTarget(*pickedElement);
        if (pickedElement && gt::model::isAxialSpring(*pickedElement)) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "弹簧或阻尼器通过端点运动受力，请驱动支座或关节。"));
            return;
        }
        if (!validDrivenElement) {
            setStatusOverrideText(QStringLiteral("Please pick a valid line element in the analysis baseline."));
            return;
        }

        DrivenElementOption option = drivenElementOptionForSegment(pickedElementId, segmentIndex);
        if (option.id <= 0) {
            return;
        }
        dialog.addElementsToCurrentGroup(toDialogElementOptions(QVector<DrivenElementOption>{option}));
        setStatusOverrideText(option.segmentIndex > 0
                                  ? QStringLiteral("Driven segment E%1-S%2 added. Continue picking, or press Esc to stop picking.")
                                        .arg(pickedElementId)
                                        .arg(option.segmentIndex)
                                  : QStringLiteral("Driven element %1 added. Continue picking, or press Esc to stop picking.")
                                        .arg(pickedElementId));
    };

    auto addPickedJoint = [&](int pickedConstraintId) {
        if (pickedConstraintId <= 0) {
            return;
        }
        const gt::model::GuiModel* baselineModel = analysisBaselineModel();
        const gt::model::Constraint* pickedConstraint =
            baselineModel != nullptr ? baselineModel->findConstraint(pickedConstraintId) : nullptr;
        const QString typeKey = pickedConstraint != nullptr
                                    ? pickedConstraint->type.trimmed().toLower()
                                    : QString();
        if (pickedConstraint == nullptr
            || (typeKey != QStringLiteral("revolute") && typeKey != QStringLiteral("prismatic"))) {
            setStatusOverrideText(QStringLiteral("Please pick a revolute or prismatic joint in the analysis baseline."));
            return;
        }

        workingTask = editableDrivenTaskSnapshot(dialog.resultTask());
        workingTask.drivenOptions.driverMode = QStringLiteral("joint");
        const bool rangeExists =
            std::find_if(workingTask.drivenOptions.drivenJointRanges.begin(),
                         workingTask.drivenOptions.drivenJointRanges.end(),
                         [pickedConstraintId](const gt::analysis::DrivenJointDriveRange& range) {
                             return range.constraintId == pickedConstraintId;
                         }) != workingTask.drivenOptions.drivenJointRanges.end();
        if (!rangeExists) {
            gt::analysis::DrivenJointDriveRange range;
            range.constraintId = pickedConstraintId;
            range.jointType = typeKey;
            range.coordinate = typeKey == QStringLiteral("revolute")
                                   ? QStringLiteral("angle")
                                   : QStringLiteral("translation");
            range.startStep = 1;
            range.endStep = std::max(2, workingTask.drivenOptions.stepCount);
            workingTask.drivenOptions.drivenJointRanges.push_back(range);
        }
        dialog.addCurrentJointId(pickedConstraintId);
        setStatusOverrideText(typeKey == QStringLiteral("revolute")
                                  ? QStringLiteral("Revolute joint %1 added. Continue picking, or press Esc to stop picking.")
                                        .arg(pickedConstraintId)
                                  : QStringLiteral("Prismatic joint %1 added. Continue picking, or press Esc to stop picking.")
                                        .arg(pickedConstraintId));
    };

    auto addPickedSupport = [&](int pickedConstraintId) {
        if (pickedConstraintId <= 0) {
            return;
        }
        const gt::model::GuiModel* baselineModel = analysisBaselineModel();
        const gt::model::Constraint* pickedConstraint =
            baselineModel != nullptr ? baselineModel->findConstraint(pickedConstraintId) : nullptr;
        if (pickedConstraint == nullptr
            || pickedConstraint->type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || pickedConstraint->subnodeIds.empty()) {
            setStatusOverrideText(QStringLiteral("Please pick a support constraint in the analysis baseline."));
            return;
        }
        // 位移加载只能移动支座已经约束住的方向，一个平动都没约束的支座无从加载。
        if (!pickedConstraint->fixedTranslations[0] && !pickedConstraint->fixedTranslations[1]
            && !pickedConstraint->fixedTranslations[2]) {
            setStatusOverrideText(QCoreApplication::translate("CGCS", "支座 %1 没有约束任何平动自由度，无法施加位移加载。")
                                      .arg(pickedConstraintId));
            return;
        }

        workingTask = editableDrivenTaskSnapshot(dialog.resultTask());
        workingTask.drivenOptions.driverMode = QStringLiteral("support");
        const bool rangeExists =
            std::find_if(workingTask.drivenOptions.drivenSupportRanges.begin(),
                         workingTask.drivenOptions.drivenSupportRanges.end(),
                         [pickedConstraintId](const gt::analysis::DrivenSupportDriveRange& range) {
                             return range.constraintId == pickedConstraintId;
                         }) != workingTask.drivenOptions.drivenSupportRanges.end();
        if (!rangeExists) {
            gt::analysis::DrivenSupportDriveRange range;
            range.constraintId = pickedConstraintId;
            range.startStep = 1;
            range.endStep = std::max(2, workingTask.drivenOptions.stepCount);
            workingTask.drivenOptions.drivenSupportRanges.push_back(range);
        }
        dialog.addCurrentSupportId(pickedConstraintId);
        setStatusOverrideText(QStringLiteral("Support %1 added. Continue picking, or press Esc to stop picking.")
                                  .arg(pickedConstraintId));
    };

    pickConnection = connect(dialogPtr,
                             &DrivenSimulationTaskDialog::pickDrivenElementRequested,
                             this,
                             [&]() {
                                 if (viewport_ == nullptr) {
                                     return;
                                 }
                                 pickActive = true;
                                 const QString mode = dialog.resultTask().drivenOptions.driverMode.trimmed().toLower();
                                 if (mode == QStringLiteral("support")) {
                                     setStatusOverrideText(QStringLiteral("Pick support constraints in the viewport. Press Esc to stop picking."));
                                     viewport_->beginConstraintPick(QStringLiteral("Pick driven supports"));
                                 } else if (mode == QStringLiteral("joint")) {
                                     setStatusOverrideText(QStringLiteral("Pick revolute or prismatic joints in the viewport. Press Esc to stop picking."));
                                     viewport_->beginConstraintPick(QStringLiteral("Pick driven joints"));
                                 } else {
                                     setStatusOverrideText(QStringLiteral("Pick driven line elements in the viewport. Press Esc to stop picking."));
                                     viewport_->beginElementPick(QStringLiteral("Pick driven line elements"));
                                 }
                             });
    previewConnection = connect(
        dialogPtr, &DrivenSimulationTaskDialog::drivenElementSelectionPreviewRequested, this,
        [this](const QVector<DrivenSimulationTaskDialog::PreviewTarget>& targets) {
            if (viewport_ == nullptr) {
                return;
            }
            const auto* model = analysisBaselineModel();
            viewport_->setPreviewTexts({});
            viewport_->setConstraintPreview({}, {});
            if (targets.isEmpty() || !model) {
                viewport_->setDrivePreview({});
                viewport_->setInflationChamberPreview({});
                refreshSceneModelBindings();
                return;
            }

            using Drive = SceneViewportWidget::DrivePreview;
            QVector<Drive> drives;
            QVector<SceneViewportWidget::InflationChamberPreview> chambers;
            QVector<int> elementIds;
            QVector<int> constraintIds;
            // Normal selection adds a second yellow highlight. Keep it only when
            // needed for visibility filtering, or for the native support symbol.
            const bool selectionOnly = viewport_->displayOptions().showOnlySelection;
            for (const auto& target : targets) {
                if (!target.membraneElementIds.empty()) {
                    SceneViewportWidget::InflationChamberPreview chamber;
                    chamber.id = std::abs(target.elementId);
                    chamber.targetMembraneElementIds = target.membraneElementIds;
                    chamber.closureMode = target.closureMode;
                    chamber.label = target.label;
                    chambers.push_back(std::move(chamber));
                } else if (target.constraintId > 0) {
                    const auto* joint = model->findConstraint(target.constraintId);
                    if (!joint) {
                        continue;
                    }
                    const auto type = joint->type.trimmed().toLower();
                    if (selectionOnly || type == QStringLiteral("support")) {
                        constraintIds.push_back(joint->id);
                    }
                    if (type == QStringLiteral("revolute") || type == QStringLiteral("prismatic")) {
                        const auto kind = type == QStringLiteral("revolute") ? Drive::Kind::Rotation
                                                                            : Drive::Kind::Translation;
                        drives.push_back({kind, joint->subnodeIds, target.label, target.driveDelta});
                    }
                } else if (const auto* element = model->findElement(target.elementId)) {
                    const auto& ids = element->subnodeIds;
                    const auto segment = static_cast<std::size_t>(target.segmentIndex);
                    if (ids.size() < 2 || segment >= ids.size()) {
                        continue;
                    }
                    if (selectionOnly) {
                        elementIds.push_back(element->id);
                    }
                    const auto path = segment ? std::vector<int>{ids[segment - 1], ids[segment]} : ids;
                    drives.push_back({Drive::Kind::Length, path, target.label, target.driveDelta});
                }
            }
            viewport_->setDisplaySelection({}, elementIds, {}, constraintIds);
            viewport_->setInflationChamberPreview(chambers);
            viewport_->setDrivePreview(drives);
        });

    // Publish the initially selected group too, even if its row is never changed.
    dialog.setTask(workingTask);
    for (const ModelTreeModel::ItemRef& ref : currentSelectedItemRefs()) {
        if (ref.kind == ModelTreeModel::ItemKind::InflationLoad) {
            dialog.addCurrentInflationLoadId(ref.id);
        }
    }
    if (!findAnalysisTask(task.id) && baselineModelForLoads && gt::analysis::hasDriveAxes(*baselineModelForLoads))
        dialog.offerJointDriveWindow();

    if (viewport_ != nullptr) {
        elementConnection = connect(viewport_,
                                    &SceneViewportWidget::elementSegmentPicked,
                                    this,
                                    [&](int pickedElementId, int segmentIndex) {
                                        if (!pickActive
                                            || viewport_ == nullptr
                                            || viewport_->pickMode() != SceneViewportWidget::PickMode::Element
                                            || dialog.driverMode() != QStringLiteral("line")) {
                                            return;
                                        }
                                        addPickedElement(pickedElementId, segmentIndex);
                                    });
        // 框选：框内所有线单元一次加入当前驱动组（整根单元，不拆分段）。
        elementBoxConnection = connect(viewport_,
                                       &SceneViewportWidget::boxSelectionRequested,
                                       this,
                                       [&](const QVector<int>&,
                                           const QVector<int>& elementIds,
                                           const QVector<int>&,
                                           const QVector<int>&,
                                           const QVector<int>&,
                                           const QVector<int>&,
                                           Qt::KeyboardModifiers,
                                           bool pointPick) {
                                           if (!pickActive
                                               || pointPick
                                               || viewport_ == nullptr
                                               || viewport_->pickMode() != SceneViewportWidget::PickMode::Element
                                               || dialog.driverMode() != QStringLiteral("line")) {
                                               return;
                                           }
                                           const gt::model::GuiModel* baselineModel = analysisBaselineModel();
                                           // 考虑摩擦时连续索只能按具体段驱动，框选（整根）不加入，需点选具体段。
                                           const bool frictionSegmentsOnly = dialog.frictionEnabled();
                                           QVector<DrivenElementOption> boxed;
                                           QStringList skippedCables;
                                           boxed.reserve(elementIds.size());
                                           for (int elementId : elementIds) {
                                               const gt::model::Element* element =
                                                   baselineModel != nullptr ? baselineModel->findElement(elementId)
                                                                            : nullptr;
                                               if (element == nullptr
                                                   || !isRestLengthDriveTarget(*element)) {
                                                   continue;
                                               }
                                               if (frictionSegmentsOnly
                                                   && gt::analysis::isDrivenFrictionSegmentCable(*element)) {
                                                   skippedCables.push_back(QStringLiteral("E%1").arg(elementId));
                                                   continue;
                                               }
                                               const DrivenElementOption option = drivenElementOptionForId(elementId);
                                               if (option.id > 0) {
                                                   boxed.push_back(option);
                                               }
                                           }
                                           const QString skippedText =
                                               skippedCables.isEmpty()
                                                   ? QString()
                                                   : QStringLiteral("考虑摩擦时连续索 %1 需点选具体段。")
                                                         .arg(skippedCables.join(QStringLiteral("、")));
                                           if (boxed.isEmpty()) {
                                               setStatusOverrideText(skippedText.isEmpty()
                                                                         ? QCoreApplication::translate("CGCS", "框选范围内没有可驱动的线单元。")
                                                                         : skippedText);
                                               return;
                                           }
                                           const int added = dialog.addElementsToCurrentGroup(toDialogElementOptions(boxed));
                                           setStatusOverrideText(
                                               QCoreApplication::translate("CGCS", "已加入 %1 个驱动单元，继续拾取或按 Esc 结束。").arg(added)
                                               + skippedText);
                                       });
        constraintConnection = connect(viewport_,
                                       &SceneViewportWidget::constraintPicked,
                                       this,
                                       [&](int pickedConstraintId) {
                                           if (!pickActive
                                               || viewport_ == nullptr
                                               || viewport_->pickMode() != SceneViewportWidget::PickMode::Constraint) {
                                               return;
                                           }
                                           // 按当前驱动模式分流：两种模式共用约束拾取。
                                           const QString pickMode =
                                               dialog.resultTask().drivenOptions.driverMode.trimmed().toLower();
                                           if (pickMode == QStringLiteral("support")) {
                                               addPickedSupport(pickedConstraintId);
                                           } else {
                                               addPickedJoint(pickedConstraintId);
                                           }
                                       });
    }

    QEventLoop dialogLoop;
    int dialogCode = QDialog::Rejected;
    QMetaObject::Connection finishedConnection =
        connect(dialogPtr,
                &QDialog::finished,
                this,
                [&](int code) {
                    dialogCode = code;
                    dialogLoop.quit();
                });

    gt::ui::placeDialogTopRight(dialogPtr, this);
    dialog.show();
    dialog.raise();
    dialog.activateWindow();
    dialogLoop.exec();

    disconnect(finishedConnection);
    disconnect(pickConnection);
    disconnect(previewConnection);
    if (elementConnection) {
        disconnect(elementConnection);
    }
    if (elementBoxConnection) {
        disconnect(elementBoxConnection);
    }
    if (constraintConnection) {
        disconnect(constraintConnection);
    }
    stopElementPick();
    if (viewport_ != nullptr) {
        viewport_->setDrivePreview({});
        viewport_->setInflationChamberPreview({});
        viewport_->setPreviewTexts({});
        viewport_->setConstraintPreview({}, {});
    }
    refreshSceneModelBindings();

    if (dialogCode == DrivenSimulationTaskDialog::OpenJointDrives) {
        const auto* model = analysisBaselineModel();
        if (!model) return false;
        task = gt::analysis::makeJointDriveTask(task.id, dialog.resultTask().name, *model, analysisTaskState_);
        return gt::ui::editJointDrives(this, *model, task, true);
    }
    if (dialogCode != QDialog::Accepted) {
        return false;
    }
    workingTask = editableDrivenTaskSnapshot(dialog.resultTask());
    if (workingTask.drivenOptions.driverMode == QStringLiteral("air")) {
        if (workingTask.drivenOptions.drivenInflationRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "请选择至少一个气室。"));
            return false;
        }
    } else if (workingTask.drivenOptions.driverMode == QStringLiteral("joint")) {
        if (workingTask.drivenOptions.drivenJointRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "关节驱动需要至少选择一个转动副或棱柱副。"));
            return false;
        }
    } else if (workingTask.drivenOptions.driverMode == QStringLiteral("support")) {
        if (workingTask.drivenOptions.drivenSupportRanges.empty()) {
            QMessageBox::warning(this,
                                 QStringLiteral("Driven Simulation"),
                                 QCoreApplication::translate("CGCS", "位移加载需要先拾取至少一个支座。"));
            return false;
        }
        // 位移允许全为 0（支座停在基准位置），能不能填由支座约束了哪些方向决定，
        // 这里不再另外设门槛。
    } else if (normalizedDrivenTargetElementIds(workingTask.drivenOptions).empty()) {
        QMessageBox::warning(this,
                             QStringLiteral("Driven Simulation"),
                             QStringLiteral("Please pick at least one driven line element."));
        return false;
    }

    task = editableDrivenTaskSnapshot(workingTask);

    if (task.drivenOptions.driverMode == QStringLiteral("air")) {
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenJointRanges.clear();
        task.drivenOptions.drivenSupportRanges.clear();
    } else if (task.drivenOptions.driverMode == QStringLiteral("joint")) {
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenInflationRanges.clear();
        task.drivenOptions.drivenSupportRanges.clear();
    } else if (task.drivenOptions.driverMode == QStringLiteral("support")) {
        task.drivenOptions.targetElementIds.clear();
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.drivenElementRanges.clear();
        task.drivenOptions.drivenInflationRanges.clear();
        task.drivenOptions.drivenJointRanges.clear();
    } else {
        task.drivenOptions.targetElementIds = normalizedDrivenTargetElementIds(task.drivenOptions);
        task.drivenOptions.targetElementId = task.drivenOptions.targetElementIds.empty()
                                                 ? 0
                                                 : task.drivenOptions.targetElementIds.front();
    }
    if (task.drivenOptions.driverMode != QStringLiteral("air")
        && task.drivenOptions.driverMode != QStringLiteral("joint")
        && task.drivenOptions.driverMode != QStringLiteral("support")
        && !task.drivenOptions.drivenElementRanges.empty()) {
        std::vector<gt::analysis::DrivenElementDriveRange> normalizedRanges;
        normalizedRanges.reserve(task.drivenOptions.drivenElementRanges.size());
        for (const gt::analysis::DrivenElementDriveRange& range : task.drivenOptions.drivenElementRanges) {
            if (range.elementId <= 0) {
                continue;
            }
            const bool duplicate =
                std::find_if(normalizedRanges.begin(),
                             normalizedRanges.end(),
                             [&range](const gt::analysis::DrivenElementDriveRange& existing) {
                                 return existing.elementId == range.elementId
                                        && existing.segmentIndex == range.segmentIndex;
                             }) != normalizedRanges.end();
            if (!duplicate) {
                normalizedRanges.push_back(range);
            }
        }
        task.drivenOptions.drivenElementRanges = std::move(normalizedRanges);
        task.drivenOptions.targetElementIds.clear();
        for (const gt::analysis::DrivenElementDriveRange& range : task.drivenOptions.drivenElementRanges) {
            if (std::find(task.drivenOptions.targetElementIds.begin(),
                          task.drivenOptions.targetElementIds.end(),
                          range.elementId) == task.drivenOptions.targetElementIds.end()) {
                task.drivenOptions.targetElementIds.push_back(range.elementId);
            }
        }
    }
    task.drivenResult.responseCurveConfig =
        sanitizeDrivenCurveConfig(task.drivenOptions.targetElementId);
      return true;
}

bool MainWindow::editModalAnalysisTask(gt::analysis::AnalysisTask& task) {
    const gt::model::GuiModel* baselineModel = analysisBaselineModel();
    if (baselineModel == nullptr) {
        QMessageBox::warning(this,
                             QCoreApplication::translate("CGCS", "模态分析"),
                             QCoreApplication::translate("CGCS", "没有可用于分析的设计模型。"));
        return false;
    }
    ModalAnalysisTaskDialog dialog(this);
    std::vector<ModalAnalysisTaskDialog::LoadGroupOption> loadOptions;
    for (const auto& group : staticLoadGroupOptions(*baselineModel)) {
        loadOptions.push_back({group.id, group.name, group.autoGenerated});
    }
    dialog.setLoadGroupOptions(loadOptions);
    dialog.setTask(task);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    task = dialog.resultTask();
    return true;
}
