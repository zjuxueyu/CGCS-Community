#pragma once

#include "analysis/AnalysisTaskTypes.h"
#include "model/GuiModel.h"

#include <QTreeWidgetItem>
#include <QVector>
#include <QVector3D>
#include <QString>

#include <cstddef>
#include <unordered_map>
#include <vector>

namespace gt::mainwindow_post {

enum class MembraneContourComponent {
    N1,
    N2,
    N12
};

std::vector<int> normalizedDrivenTargetElementIds(const gt::analysis::DrivenSimulationOptions& options);
std::vector<int> normalizedDrivenTargetElementIds(const gt::analysis::DrivenSimulationResult& result);

QString previewComponent(const QString& previewKind,
                         const QString& defaultComponent = QStringLiteral("total"));
QString previewBaseKind(const QString& previewKind);
bool previewKindMatches(const QString& previewKind, const QString& expected);
bool previewKindStartsWith(const QString& previewKind, const QString& prefix);
int previewStepIndexAfterPrefix(const QString& previewKind,
                                const QString& prefix,
                                bool* okOut = nullptr);

bool isStaticResponseCurveConfigValid(const gt::analysis::DrivenResponseCurveConfig& config);
gt::analysis::DrivenResponseCurveConfig defaultStaticResponseCurveConfig();

double residualNormOf(const gt::analysis::FormFindingResult& result);
QString safeFormFindingResultSummary(const gt::analysis::FormFindingResult& result);
QVector<double> eigenVectorToQVector(const gt::math::Vector& values);

bool tryResultElementForceById(const gt::analysis::FormFindingResult& result,
                               int elementId,
                               double* valueOut);
bool tryResultBeamForceById(const gt::analysis::FormFindingResult& result,
                            const gt::model::GuiModel* sceneModel,
                            int beamElementId,
                            double* valueOut);
QVector<int> beamElementIdsForResultFrame(const gt::analysis::FormFindingResult& result,
                                          const gt::model::GuiModel* sceneModel);

long long elementSegmentScalarKey(int elementId, std::size_t segmentIndex);
MembraneContourComponent membraneContourComponentFromKey(const QString& key);
QString membraneContourComponentKey(MembraneContourComponent component);

bool tryBeamEndMomentsById(const gt::analysis::FormFindingResult& result,
                           int beamElementId,
                           double* startMy,
                           double* endMy,
                           double* startMz,
                           double* endMz);

bool signedLineStressMpa(const gt::model::Element& element,
                         double axialForce,
                         double* valueOut);
bool signedMembraneContourStressMpa(const gt::model::Element& element,
                                    const gt::model::GuiModel& model,
                                    double forcePerLength,
                                    MembraneContourComponent component,
                                    double* valueOut);
bool membraneContourForcePerLength(const gt::model::Element& element,
                                   const gt::model::GuiModel& model,
                                   double axialForceOrStress,
                                   MembraneContourComponent component,
                                   double* valueOut);
bool signedBeamMaxStressMpa(const gt::model::BeamElement& beamElement,
                            double axialForce,
                            double startMy,
                            double endMy,
                            double startMz,
                            double endMz,
                            double* valueOut);

void applyFormFindingElementForces(gt::model::GuiModel& model,
                                   const gt::analysis::FormFindingResult& result);
bool applyFormFindingResultForPreview(gt::model::GuiModel& model,
                                      const gt::analysis::FormFindingResult& result,
                                      QString* errorMessage);
double elementForceForPreview(const gt::model::Element& element,
                              const gt::model::GuiModel& sceneModel,
                              const gt::analysis::FormFindingResult& result,
                              std::size_t fallbackIndex);

double maxAbsElementForceForResult(const gt::analysis::FormFindingResult& result);
double maxAbsElementForceForDrivenSteps(const gt::analysis::DrivenSimulationResult& result);
double maxAbsBeamMomentForDrivenSteps(const gt::analysis::DrivenSimulationResult& result,
                                      const QString& component);
double maxAbsElementForceForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result);
double maxAbsBeamMomentForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result,
                                      const QString& component);
double maxAbsStressForResult(const gt::model::GuiModel& sceneModel,
                             const gt::analysis::FormFindingResult& result);
double maxAbsStressForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result,
                                  const gt::model::GuiModel* referenceModel);
double maxAbsStressForDrivenSteps(const gt::analysis::DrivenSimulationResult& result,
                                  const gt::model::GuiModel* referenceModel);
double maxDisplacementBetweenModels(const gt::model::GuiModel& deformedModel,
                                    const gt::model::GuiModel* referenceModel);
double maxDisplacementForResultFrame(const gt::analysis::FormFindingResult& result,
                                     const gt::model::GuiModel* referenceModel);
double maxDisplacementForDrivenSteps(const gt::analysis::DrivenSimulationResult& result,
                                     const gt::model::GuiModel* referenceModel);
double maxDisplacementForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result,
                                     const gt::model::GuiModel* referenceModel);

const gt::model::Subnode* matchingReferenceSubnode(const gt::model::GuiModel* referenceModel,
                                                   int nodeId,
                                                   int subnodeId,
                                                   std::size_t fallbackSubnodeIndex);

struct ReferenceSubnodeLookup {
    const gt::model::GuiModel* model = nullptr;
    std::unordered_map<int, const gt::model::Subnode*> bySubnodeId;
    std::unordered_map<int, const gt::model::GeneralizedNode*> byNodeId;

    explicit ReferenceSubnodeLookup(const gt::model::GuiModel* referenceModel = nullptr)
        : model(referenceModel) {
        if (model == nullptr) {
            return;
        }
        std::size_t subnodeCount = 0;
        for (const auto& node : model->generalizedNodes()) {
            subnodeCount += node.subnodes.size();
            byNodeId[node.id] = &node;
        }
        bySubnodeId.reserve(subnodeCount);
        for (const auto& node : model->generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                bySubnodeId[subnode.id] = &subnode;
            }
        }
    }

    const gt::model::Subnode* find(int nodeId,
                                   int subnodeId,
                                   std::size_t fallbackSubnodeIndex) const {
        if (model == nullptr) {
            return nullptr;
        }
        const auto subnodeIt = bySubnodeId.find(subnodeId);
        if (subnodeIt != bySubnodeId.end()) {
            return subnodeIt->second;
        }
        const auto nodeIt = byNodeId.find(nodeId);
        if (nodeIt == byNodeId.end()
            || fallbackSubnodeIndex >= nodeIt->second->subnodes.size()) {
            return nullptr;
        }
        return &nodeIt->second->subnodes[fallbackSubnodeIndex];
    }
};

QString listNumber(double value);
QString listPoint(const QVector3D& point);
QString listSubnodeIds(const std::vector<int>& ids);
QString elementTypeText(const gt::model::Element& element);
double elementMeasureForList(const gt::model::GuiModel& model, const gt::model::Element& element);
QString elementMeasureHeader(const gt::model::Element& element);
const gt::model::Subnode* matchingReferenceSubnodeForList(const gt::model::GuiModel* referenceModel,
                                                          const gt::model::GeneralizedNode& node,
                                                          std::size_t subnodeIndex);
bool applyStaticLoadStepping(gt::model::GuiModel& model,
                             double scaleFactor,
                             const std::vector<int>& activeLoadGroupIds,
                             const std::vector<int>& steppedLoadGroupIds);
QVector3D subnodeCenter(const gt::model::GuiModel& guiModel, int subnodeId);
QVector3D elementCenter(const gt::model::GuiModel& guiModel, int elementId);
std::vector<int> constraintEquationCounts(const gt::model::GuiModel& guiModel);
QVector3D constraintCenter(const gt::model::GuiModel& guiModel,
                           const gt::model::Constraint& constraint);

QTreeWidgetItem* addAnalysisPreviewItem(QTreeWidgetItem* parent,
                                        int taskId,
                                        const QString& label,
                                        const QString& previewKind,
                                        bool emphasize = false);
QTreeWidgetItem* addAnalysisResultGroupItem(QTreeWidgetItem* parent,
                                           int taskId,
                                           const QString& label,
                                           const QString& previewKind = QString());
void addDisplacementPreviewItems(QTreeWidgetItem* parent,
                                 int taskId,
                                 const QString& basePreviewKind);
void addForcePreviewItems(QTreeWidgetItem* parent,
                          int taskId,
                          const QString& basePreviewKind,
                          bool hasBeamElements);

bool buildStabilityPreviewModel(const gt::model::GuiModel& sourceModel,
                                const gt::math::Matrix& deformedNodeTable,
                                gt::model::GuiModel* previewModelOut);

} // namespace gt::mainwindow_post
