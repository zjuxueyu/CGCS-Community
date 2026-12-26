#include "MainWindow.h"
#include "model/ConstraintValidationService.h"

#include "ai/AiToolHelpers.h"

#include <QJsonArray>
#include <QHash>
#include <QJsonObject>
#include <QStringList>
#include <QVariant>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <array>
#include <utility>
#include <vector>

namespace {

QJsonArray vector3ToJson(const gt::math::Vector3& value) {
    return QJsonArray{value.x(), value.y(), value.z()};
}

QVector3D vector3FromJsonObject(const QJsonObject& object,
                                const QString& arrayKey,
                                const char* xKey,
                                const char* yKey,
                                const char* zKey,
                                const QVector3D& fallback) {
    const QJsonArray array = object.value(arrayKey).toArray();
    if (array.size() >= 3) {
        return QVector3D(static_cast<float>(array[0].toDouble(fallback.x())),
                         static_cast<float>(array[1].toDouble(fallback.y())),
                         static_cast<float>(array[2].toDouble(fallback.z())));
    }
    return QVector3D(static_cast<float>(object.value(QLatin1String(xKey)).toDouble(fallback.x())),
                     static_cast<float>(object.value(QLatin1String(yKey)).toDouble(fallback.y())),
                     static_cast<float>(object.value(QLatin1String(zKey)).toDouble(fallback.z())));
}

} // namespace

void MainWindow::registerAiLoadTools() {
    auto intFromJsonValue = [](const QJsonValue& value) {
        if (value.isDouble()) {
            return value.toInt();
        }
        if (value.isString()) {
            bool ok = false;
            const int id = value.toString().trimmed().toInt(&ok);
            return ok ? id : 0;
        }
        return 0;
    };
    auto toIntVector = [intFromJsonValue](const QJsonArray& array) {
        std::vector<int> values;
        values.reserve(static_cast<std::size_t>(array.size()));
        for (const QJsonValue& value : array) {
            const int id = intFromJsonValue(value);
            if (id > 0 && std::find(values.begin(), values.end(), id) == values.end()) {
                values.push_back(id);
            }
        }
        return values;
    };
    auto appendTemperatureTarget =
        [](std::vector<gt::model::TemperatureLoadTarget>* targets,
           gt::model::TemperatureLoadTargetKind kind,
           int elementId) {
            if (targets == nullptr || elementId <= 0) {
                return;
            }
            const auto duplicate = std::find_if(targets->begin(), targets->end(), [kind, elementId](const auto& target) {
                return target.kind == kind && target.elementId == elementId;
            });
            if (duplicate != targets->end()) {
                return;
            }
            gt::model::TemperatureLoadTarget target;
            target.kind = kind;
            target.elementId = elementId;
            targets->push_back(target);
        };
    auto appendTemperatureTargetIds =
        [appendTemperatureTarget, toIntVector](std::vector<gt::model::TemperatureLoadTarget>* targets,
                                               gt::model::TemperatureLoadTargetKind kind,
                                               const QJsonArray& ids) {
            for (int id : toIntVector(ids)) {
                appendTemperatureTarget(targets, kind, id);
            }
        };
    auto appendTemperatureTargetRange =
        [appendTemperatureTarget, intFromJsonValue](std::vector<gt::model::TemperatureLoadTarget>* targets,
                                                    gt::model::TemperatureLoadTargetKind kind,
                                                    const QJsonValue& rangeValue,
                                                    QStringList* errors,
                                                    const QString& fieldName) {
            int start = 0;
            int end = 0;
            if (rangeValue.isArray()) {
                const QJsonArray range = rangeValue.toArray();
                if (range.size() < 2) {
                    return;
                }
                start = intFromJsonValue(range.at(0));
                end = intFromJsonValue(range.at(1));
            } else {
                if (errors != nullptr) {
                    errors->push_back(QStringLiteral("%1 中的每个范围必须写成 [start,end]。").arg(fieldName));
                }
                return;
            }
            if (start <= 0 || end <= 0) {
                if (errors != nullptr) {
                    errors->push_back(QStringLiteral("%1 范围必须包含正整数起止编号。").arg(fieldName));
                }
                return;
            }
            constexpr int kMaxTemperatureRangeExpansion = 200000;
            const int count = std::abs(end - start) + 1;
            if (count > kMaxTemperatureRangeExpansion) {
                if (errors != nullptr) {
                    errors->push_back(QStringLiteral("%1 范围过大，最多一次展开 %2 个编号。")
                                          .arg(fieldName)
                                          .arg(kMaxTemperatureRangeExpansion));
                }
                return;
            }
            const int step = start <= end ? 1 : -1;
            for (int id = start;; id += step) {
                appendTemperatureTarget(targets, kind, id);
                if (id == end) {
                    break;
                }
            }
        };
    auto appendTemperatureTargetRanges =
        [appendTemperatureTargetRange](std::vector<gt::model::TemperatureLoadTarget>* targets,
                                       gt::model::TemperatureLoadTargetKind kind,
                                       const QJsonValue& rangesValue,
                                       QStringList* errors,
                                       const QString& fieldName) {
            const QJsonArray ranges = rangesValue.toArray();
            if (ranges.isEmpty()) {
                return;
            }
            const QJsonValue first = ranges.first();
            if (first.isDouble() || first.isString()) {
                if (errors != nullptr) {
                    errors->push_back(QStringLiteral("%1 必须写成 [[start,end],...]，不要写成单个 [start,end]。").arg(fieldName));
                }
                return;
            }
            for (const QJsonValue& rangeValue : ranges) {
                appendTemperatureTargetRange(targets, kind, rangeValue, errors, fieldName);
            }
        };
    auto vec3 = [](const QJsonObject& object, const char* xKey, const char* yKey, const char* zKey) {
        return QVector3D(static_cast<float>(object.value(QLatin1String(xKey)).toDouble()),
                         static_cast<float>(object.value(QLatin1String(yKey)).toDouble()),
                         static_cast<float>(object.value(QLatin1String(zKey)).toDouble()));
    };
    auto finishStructuralMutation = [this]() {
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        refreshModelTreeView();
        markProjectDirty();
    };
    auto finishAnalysisInputMutation = [this]() {
        refreshModelTreeView();
        markProjectDirty();
    };
    auto resolveAiLoadGroupId = [this](const QJsonObject& object) {
        const int explicitGroupId = object.value(QStringLiteral("groupId")).toInt(0);
        if (explicitGroupId > 0) {
            const gt::model::LoadGroup* group = guiModel_.findLoadGroup(explicitGroupId);
            return group != nullptr && !group->autoGenerated ? explicitGroupId : 0;
        }
        const QString groupName = object.value(QStringLiteral("groupName")).toString().trimmed();
        if (groupName.isEmpty()) {
            return 0;
        }
        for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
            if (!group.autoGenerated
                && group.name.trimmed().compare(groupName, Qt::CaseInsensitive) == 0) {
                return group.id;
            }
        }
        return guiModel_.addLoadGroup(groupName, false);
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.query_groups"), QStringLiteral("返回荷载组，并给出点荷载、线荷载、面荷载、温度荷载数量以及合力摘要。"), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            struct LoadGroupSummary {
                int pointCount = 0;
                int lineCount = 0;
                int surfaceCount = 0;
                gt::math::Vector3 pointForce = gt::math::Vector3::Zero();
                gt::math::Vector3 lineLoad = gt::math::Vector3::Zero();
                gt::math::Vector3 surfaceLoad = gt::math::Vector3::Zero();
                int temperatureCount = 0;
            };

            QHash<int, LoadGroupSummary> summaries;
            for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
                summaries.insert(group.id, LoadGroupSummary{});
            }
            for (const gt::model::PointLoad& load : guiModel_.loads()) {
                LoadGroupSummary& summary = summaries[load.groupId];
                ++summary.pointCount;
                summary.pointForce += load.preciseForce;
            }
            for (const gt::model::LineLoad& load : guiModel_.lineLoads()) {
                LoadGroupSummary& summary = summaries[load.groupId];
                ++summary.lineCount;
                summary.lineLoad += load.preciseLoad;
            }
            for (const gt::model::SurfaceLoad& load : guiModel_.surfaceLoads()) {
                LoadGroupSummary& summary = summaries[load.groupId];
                ++summary.surfaceCount;
                summary.surfaceLoad += load.preciseLoad;
            }
            for (const gt::model::TemperatureLoad& load : guiModel_.temperatureLoads()) {
                LoadGroupSummary& summary = summaries[load.groupId];
                ++summary.temperatureCount;
            }

            QJsonArray groups;
            int totalPointLoads = 0;
            int totalLineLoads = 0;
            int totalSurfaceLoads = 0;
            int totalTemperatureLoads = 0;
            for (const gt::model::LoadGroup& group : guiModel_.loadGroups()) {
                const LoadGroupSummary summary = summaries.value(group.id);
                totalPointLoads += summary.pointCount;
                totalLineLoads += summary.lineCount;
                totalSurfaceLoads += summary.surfaceCount;
                totalTemperatureLoads += summary.temperatureCount;

                QJsonObject item;
                item.insert(QStringLiteral("id"), group.id);
                item.insert(QStringLiteral("name"), group.name);
                item.insert(QStringLiteral("autoGenerated"), group.autoGenerated);
                item.insert(QStringLiteral("pointLoadCount"), summary.pointCount);
                item.insert(QStringLiteral("lineLoadCount"), summary.lineCount);
                item.insert(QStringLiteral("surfaceLoadCount"), summary.surfaceCount);
                item.insert(QStringLiteral("temperatureLoadCount"), summary.temperatureCount);
                item.insert(QStringLiteral("totalLoadCount"),
                            summary.pointCount + summary.lineCount + summary.surfaceCount + summary.temperatureCount);
                item.insert(QStringLiteral("pointForceSum_N"), vector3ToJson(summary.pointForce));
                item.insert(QStringLiteral("lineLoadVectorSum_N_per_m"), vector3ToJson(summary.lineLoad));
                item.insert(QStringLiteral("surfaceLoadVectorSum_N_per_m2"), vector3ToJson(summary.surfaceLoad));
                groups.push_back(item);
            }

            QJsonObject data;
            data.insert(QStringLiteral("groups"), groups);
            data.insert(QStringLiteral("groupCount"), groups.size());
            data.insert(QStringLiteral("pointLoadCount"), totalPointLoads);
            data.insert(QStringLiteral("lineLoadCount"), totalLineLoads);
            data.insert(QStringLiteral("surfaceLoadCount"), totalSurfaceLoads);
            data.insert(QStringLiteral("temperatureLoadCount"), totalTemperatureLoads);
            data.insert(QStringLiteral("usage"),
                        QStringLiteral("在 analysis.create_static_task 的 activeLoadGroupIds 和 steppedLoadGroupIds 中使用这些荷载组 id。"));
            return gt::ai::ToolResult{true, QStringLiteral("荷载组已返回。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.create_group"), QStringLiteral("创建荷载组。参数: name。"), gt::ai::toolSchema(R"JSON({"required":["name"],"properties":{"name":{"type":"string"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const QString name = parameters.value(QStringLiteral("name")).toString().trimmed();
            if (name.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("名称为空。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI 创建荷载组"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            const int id = guiModel_.addLoadGroup(name, false);
            if (id <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("荷载组创建失败。"), {}};
            }
            refreshModelTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("id"), id);
            data.insert(QStringLiteral("name"), name);
            return gt::ai::ToolResult{true, QStringLiteral("荷载组已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.create_point_loads"), QStringLiteral("创建点荷载。固定 schema: loads [{name,targetSubnodeId,groupName,fx,fy,fz}]。创建时使用 groupName。"), gt::ai::toolSchema(R"JSON({"required":["loads"],"properties":{"loads":{"type":"array","items":{"type":"object","required":["targetSubnodeId"],"properties":{"name":{"type":"string"},"targetSubnodeId":{"type":"integer"},"groupName":{"type":"string"},"groupId":{"type":"integer"},"fx":{"type":"number","description":"N"},"fy":{"type":"number"},"fz":{"type":"number"}}}}},"type":"object"})JSON")},
        [this, resolveAiLoadGroupId](const QJsonObject& parameters) {
            const QJsonArray loads = parameters.value(QStringLiteral("loads")).toArray();
            if (loads.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供点荷载。"), {}};
            }
            for (const QJsonValue& value : loads) {
                if (value.toObject().contains(QStringLiteral("groupId"))) {
                    return gt::ai::ToolResult{false, QStringLiteral("AI 创建荷载不接受 groupId，请使用 groupName。"), {}};
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI 创建荷载"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QStringList errors;
            for (const QJsonValue& value : loads) {
                const QJsonObject object = value.toObject();
                const int subnodeId = object.value(QStringLiteral("targetSubnodeId")).toInt();
                if (guiModel_.findSubnode(subnodeId) == nullptr) {
                    errors.push_back(QStringLiteral("点荷载的 targetSubnodeId 无效。"));
                    continue;
                }
                const int groupId = resolveAiLoadGroupId(object);
                if (groupId <= 0) {
                    errors.push_back(QStringLiteral("点荷载的 groupName 无效。"));
                    continue;
                }
                const int index = static_cast<int>(guiModel_.loads().size()) + 1;
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI 荷载 %1").arg(index)
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                const int id = guiModel_.addPointLoad(
                    name,
                    subnodeId,
                    groupId,
                    QVector3D(static_cast<float>(object.value(QStringLiteral("fx")).toDouble()),
                              static_cast<float>(object.value(QStringLiteral("fy")).toDouble()),
                              static_cast<float>(object.value(QStringLiteral("fz")).toDouble())));
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    created.push_back(item);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false,
                                          errors.isEmpty()
                                              ? QStringLiteral("未创建有效点荷载。")
                                              : errors.join(QStringLiteral("; ")),
                                          {}};
            }
            refreshModelTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("点荷载已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.create_line_loads"), QStringLiteral("创建线荷载。固定 schema: loads [{name,targetKind:'line'|'beam',targetElementId,groupName,px,py,pz}]。创建时使用 groupName。"), gt::ai::toolSchema(R"JSON({"required":["loads"],"properties":{"loads":{"type":"array","items":{"type":"object","required":["targetKind","targetElementId"],"properties":{"name":{"type":"string"},"targetKind":{"type":"string","enum":["line","beam"]},"targetElementId":{"type":"integer"},"groupName":{"type":"string"},"groupId":{"type":"integer"},"px":{"type":"number","description":"N/m"},"py":{"type":"number"},"pz":{"type":"number"}}}}},"type":"object"})JSON")},
        [this, vec3, resolveAiLoadGroupId](const QJsonObject& parameters) {
            const QJsonArray loads = parameters.value(QStringLiteral("loads")).toArray();
            if (loads.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供线荷载。"), {}};
            }
            for (const QJsonValue& value : loads) {
                if (value.toObject().contains(QStringLiteral("groupId"))) {
                    return gt::ai::ToolResult{false, QStringLiteral("AI 创建荷载不接受 groupId，请使用 groupName。"), {}};
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI 创建线荷载"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QStringList errors;
            for (const QJsonValue& value : loads) {
                const QJsonObject object = value.toObject();
                const int groupId = resolveAiLoadGroupId(object);
                if (groupId <= 0) {
                    errors.push_back(QStringLiteral("线荷载的 groupName 无效。"));
                    continue;
                }
                const QString targetKindText = object.value(QStringLiteral("targetKind")).toString(QStringLiteral("line")).trimmed().toLower();
                const gt::model::LineLoadTargetKind targetKind =
                    targetKindText == QStringLiteral("beam")
                        ? gt::model::LineLoadTargetKind::BeamElement
                        : gt::model::LineLoadTargetKind::LineElement;
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI 线荷载")
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                QString error;
                const int id = guiModel_.addLineLoad(name,
                                                     targetKind,
                                                     object.value(QStringLiteral("targetElementId")).toInt(),
                                                     groupId,
                                                     vec3(object, "px", "py", "pz"),
                                                     &error);
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    created.push_back(item);
                } else if (!error.isEmpty()) {
                    errors.push_back(error);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, errors.isEmpty() ? QStringLiteral("未创建有效线荷载。") : errors.join(QStringLiteral("; ")), {}};
            }
            refreshModelTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("线荷载已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.create_fitted_surface_loads"), QStringLiteral("创建拟合面荷载。固定 schema: loads [{name,targetSubnodeIds,groupName,px,py,pz}]。创建时使用 groupName。"), gt::ai::toolSchema(R"JSON({"required":["loads"],"properties":{"loads":{"type":"array","items":{"type":"object","required":["targetSubnodeIds"],"properties":{"name":{"type":"string"},"targetSubnodeIds":{"type":"array","items":{"type":"integer"}},"groupName":{"type":"string"},"groupId":{"type":"integer"},"px":{"type":"number","description":"N/m2"},"py":{"type":"number"},"pz":{"type":"number"}}}}},"type":"object"})JSON")},
        [this, toIntVector, vec3, resolveAiLoadGroupId](const QJsonObject& parameters) {
            const QJsonArray loads = parameters.value(QStringLiteral("loads")).toArray();
            if (loads.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供面荷载。"), {}};
            }
            for (const QJsonValue& value : loads) {
                if (value.toObject().contains(QStringLiteral("groupId"))) {
                    return gt::ai::ToolResult{false, QStringLiteral("AI 创建荷载不接受 groupId，请使用 groupName。"), {}};
                }
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI 创建面荷载"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QStringList errors;
            for (const QJsonValue& value : loads) {
                const QJsonObject object = value.toObject();
                const std::vector<int> subnodeIds = toIntVector(object.value(QStringLiteral("targetSubnodeIds")).toArray());
                if (subnodeIds.empty()) {
                    errors.push_back(QStringLiteral("targetSubnodeIds 必须是非空的显式数组。"));
                    continue;
                }
                const int groupId = resolveAiLoadGroupId(object);
                if (groupId <= 0) {
                    errors.push_back(QStringLiteral("拟合面荷载的 groupName 无效。"));
                    continue;
                }
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI 面荷载")
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                QString error;
                const int id = guiModel_.addFittedSurfaceLoad(name,
                                                             subnodeIds,
                                                             groupId,
                                                             vec3(object, "px", "py", "pz"),
                                                             &error);
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    created.push_back(item);
                } else if (!error.isEmpty()) {
                    errors.push_back(error);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, errors.isEmpty() ? QStringLiteral("未创建有效面荷载。") : errors.join(QStringLiteral("; ")), {}};
            }
            refreshModelTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("面荷载已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.create_temperature_loads"), QStringLiteral("创建温度荷载。固定 schema: loads [{name,groupName 或 groupId,deltaTemperature,thermalExpansionCoefficient,beamElementIds:[...],lineElementIds:[...],beamElementIdRanges:[[start,end]],lineElementIdRanges:[[start,end]]}]。不要使用 targets、targetKind、targetElementId 或 targetElementIds；大量连续编号必须用 ranges，范围为闭区间。"), gt::ai::toolSchema(R"JSON({"required":["loads"],"properties":{"loads":{"type":"array","items":{"type":"object","required":["deltaTemperature"],"properties":{"name":{"type":"string"},"groupName":{"type":"string"},"groupId":{"type":"integer"},"deltaTemperature":{"type":"number","description":"℃，>0 升温"},"thermalExpansionCoefficient":{"type":"number"},"beamElementIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"}},"beamElementIdRanges":{"type":"array","items":{"type":"array","items":{"type":"integer"}},"description":"闭区间 [[start,end],...]"},"lineElementIdRanges":{"type":"array","items":{"type":"array","items":{"type":"integer"}}}}}}},"type":"object"})JSON")},
        [this,
         resolveAiLoadGroupId,
         appendTemperatureTargetIds,
         appendTemperatureTargetRanges](const QJsonObject& parameters) {
            const QJsonArray loads = parameters.value(QStringLiteral("loads")).toArray();
            if (loads.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供温度荷载。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI 创建温度荷载"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QStringList errors;
            for (const QJsonValue& value : loads) {
                const QJsonObject object = value.toObject();
                const int groupId = resolveAiLoadGroupId(object);
                if (groupId <= 0) {
                    errors.push_back(QStringLiteral("温度荷载的 groupName 或 groupId 无效。"));
                    continue;
                }
                if (object.contains(QStringLiteral("targets"))
                    || object.contains(QStringLiteral("targetKind"))
                    || object.contains(QStringLiteral("targetElementId"))
                    || object.contains(QStringLiteral("targetElementIds"))
                    || object.contains(QStringLiteral("beamElementIdRange"))
                    || object.contains(QStringLiteral("lineElementIdRange"))) {
                    errors.push_back(QStringLiteral("温度荷载目标请使用固定 schema：beamElementIds、lineElementIds、beamElementIdRanges、lineElementIdRanges；不要使用 targets/targetKind/targetElementId。"));
                    continue;
                }
                std::vector<gt::model::TemperatureLoadTarget> targets;
                appendTemperatureTargetIds(&targets,
                                           gt::model::TemperatureLoadTargetKind::BeamElement,
                                           object.value(QStringLiteral("beamElementIds")).toArray());
                appendTemperatureTargetIds(&targets,
                                           gt::model::TemperatureLoadTargetKind::LineElement,
                                           object.value(QStringLiteral("lineElementIds")).toArray());
                appendTemperatureTargetRanges(&targets,
                                              gt::model::TemperatureLoadTargetKind::BeamElement,
                                              object.value(QStringLiteral("beamElementIdRanges")),
                                              &errors,
                                              QStringLiteral("beamElementIdRanges"));
                appendTemperatureTargetRanges(&targets,
                                              gt::model::TemperatureLoadTargetKind::LineElement,
                                              object.value(QStringLiteral("lineElementIdRanges")),
                                              &errors,
                                              QStringLiteral("lineElementIdRanges"));
                if (targets.empty()) {
                    errors.push_back(QStringLiteral("必须提供温度荷载目标。"));
                    continue;
                }
                const double dT = object.value(QStringLiteral("deltaTemperature")).toDouble(0.0);
                const double alpha = object.value(QStringLiteral("thermalExpansionCoefficient")).toDouble(1.2e-5);
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI 温度荷载")
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                QString error;
                const int id = guiModel_.addTemperatureLoad(name,
                                                            targets,
                                                            groupId,
                                                            dT,
                                                            alpha,
                                                            &error);
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    item.insert(QStringLiteral("targetCount"), static_cast<int>(targets.size()));
                    created.push_back(item);
                } else if (!error.isEmpty()) {
                    errors.push_back(error);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, errors.isEmpty() ? QStringLiteral("未创建有效温度荷载。") : errors.join(QStringLiteral("; ")), {}};
            }
            refreshModelTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("温度荷载已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.create_inflation_loads"), QStringLiteral("创建充气膜压力荷载。固定 schema: loads [{name,groupName 或 groupId,targetGasChamberSeedElementId 或 targetMembraneElementId 或 targetMembraneElementIds,pressureMode:'constant_pressure'|'sealed_gas',initialGaugePressure,pressureUnit:'Pa'|'kPa',externalPressure,referenceVolumeDelta,gasTemperature,volumeRegularization,closureMode:'closed_surface'|'auto_planar_cap',reverseDirection}]。气室种子膜会扩展为公共边连通的 type1 膜气室；sealed_gas 模式下 referenceVolumeDelta 会叠加到当前建模气室体积。"), gt::ai::toolSchema(R"JSON({"required":["loads"],"properties":{"loads":{"type":"array","items":{"type":"object","properties":{"name":{"type":"string"},"groupName":{"type":"string"},"groupId":{"type":"integer"},"targetGasChamberSeedElementId":{"type":"integer","description":"气室种子膜，自动扩展到连通的 type1 膜气室"},"targetMembraneElementId":{"type":"integer"},"targetMembraneElementIds":{"type":"array","items":{"type":"integer"}},"pressureMode":{"type":"string","enum":["constant_pressure","sealed_gas"]},"initialGaugePressure":{"type":"number"},"pressureUnit":{"type":"string","enum":["Pa","kPa"]},"externalPressure":{"type":"number"},"referenceVolumeDelta":{"type":"number"},"gasTemperature":{"type":"number"},"volumeRegularization":{"type":"number"},"closureMode":{"type":"string","enum":["closed_surface","auto_planar_cap"]},"reverseDirection":{"type":"boolean"}}}}},"type":"object"})JSON")},
        [this, toIntVector, resolveAiLoadGroupId](const QJsonObject& parameters) {
            const QJsonArray loads = parameters.value(QStringLiteral("loads")).toArray();
            if (loads.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供充气荷载。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI 创建充气荷载"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            QStringList errors;
            for (const QJsonValue& value : loads) {
                const QJsonObject object = value.toObject();
                const int groupId = resolveAiLoadGroupId(object);
                if (groupId <= 0) {
                    errors.push_back(QStringLiteral("充气荷载的 groupName 或 groupId 无效。"));
                    continue;
                }
                std::vector<int> elementIds =
                    toIntVector(object.value(QStringLiteral("targetMembraneElementIds")).toArray());
                std::vector<int> seedElementIds =
                    toIntVector(object.value(QStringLiteral("targetGasChamberSeedElementIds")).toArray());
                const int seedElementId = object.value(QStringLiteral("targetGasChamberSeedElementId")).toInt(
                    object.value(QStringLiteral("gasChamberSeedMembraneElementId")).toInt(0));
                if (seedElementId > 0) {
                    seedElementIds.push_back(seedElementId);
                }
                const int singleElementId = object.value(QStringLiteral("targetMembraneElementId")).toInt(0);
                if (singleElementId > 0) {
                    if (elementIds.empty()) {
                        seedElementIds.push_back(singleElementId);
                    } else {
                        elementIds.push_back(singleElementId);
                    }
                }
                if (!seedElementIds.empty()) {
                    elementIds = gt::ai::connectedType1MembraneRegion(guiModel_, seedElementIds);
                }
                if (elementIds.empty()) {
                    errors.push_back(QStringLiteral("充气荷载需要气室种子膜单元 id 或目标膜单元 id。"));
                    continue;
                }
                std::sort(elementIds.begin(), elementIds.end());
                elementIds.erase(std::unique(elementIds.begin(), elementIds.end()), elementIds.end());
                const QString pressureModeText =
                    object.value(QStringLiteral("pressureMode")).toString(QStringLiteral("constant_pressure")).trimmed().toLower();
                const gt::model::InflationPressureMode pressureMode =
                    pressureModeText == QStringLiteral("sealed_gas") || pressureModeText == QStringLiteral("sealedgas")
                        ? gt::model::InflationPressureMode::SealedGas
                        : gt::model::InflationPressureMode::ConstantPressure;
                double pressure = object.value(QStringLiteral("initialGaugePressure")).toDouble(0.0);
                const QString pressureUnit =
                    object.value(QStringLiteral("pressureUnit")).toString(QStringLiteral("Pa")).trimmed().toLower();
                if (pressureUnit == QStringLiteral("kpa") || pressureUnit == QStringLiteral("kn/m2")) {
                    pressure *= 1000.0;
                }
                const QString closureModeText =
                    object.value(QStringLiteral("closureMode")).toString(QStringLiteral("closed_surface")).trimmed().toLower();
                const gt::model::InflationClosureMode closureMode =
                    closureModeText == QStringLiteral("auto_planar_cap") || closureModeText == QStringLiteral("autoplanarcap")
                        ? gt::model::InflationClosureMode::AutoPlanarCap
                        : gt::model::InflationClosureMode::ClosedSurface;
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                         ? QStringLiteral("AI 充气荷载")
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                double referenceVolume = 0.0;
                double currentVolume = 0.0;
                bool hasCurrentVolume = false;
                if (pressureMode == gt::model::InflationPressureMode::SealedGas) {
                    QString volumeError;
                    if (!guiModel_.inflationCavityVolume(elementIds, closureMode, &currentVolume, &volumeError)) {
                        errors.push_back(volumeError.isEmpty()
                                             ? QStringLiteral("无法计算当前气室体积。")
                                             : volumeError);
                        continue;
                    }
                    hasCurrentVolume = true;
                    referenceVolume =
                        currentVolume + object.value(QStringLiteral("referenceVolumeDelta")).toDouble(0.0);
                    if (!(referenceVolume > 1.0e-8)) {
                        errors.push_back(QStringLiteral("封闭气体荷载要求 当前体积 + 体积差 > 0。"));
                        continue;
                    }
                } else {
                    QString volumeError;
                    hasCurrentVolume = guiModel_.inflationCavityVolume(elementIds,
                                                                       closureMode,
                                                                       &currentVolume,
                                                                       &volumeError);
                }
                QString error;
                const int id = guiModel_.addInflationLoad(name,
                                                          elementIds,
                                                          groupId,
                                                          pressureMode,
                                                          pressure,
                                                          object.value(QStringLiteral("externalPressure")).toDouble(101325.0),
                                                          referenceVolume,
                                                          object.value(QStringLiteral("gasTemperature")).toDouble(293.15),
                                                          object.value(QStringLiteral("volumeRegularization")).toDouble(0.0),
                                                          closureMode,
                                                          object.value(QStringLiteral("reverseDirection")).toBool(false),
                                                          &error);
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    item.insert(QStringLiteral("targetMembraneElementCount"), static_cast<int>(elementIds.size()));
                    if (hasCurrentVolume) {
                        item.insert(QStringLiteral("currentVolume"), currentVolume);
                    }
                    if (pressureMode == gt::model::InflationPressureMode::SealedGas) {
                        item.insert(QStringLiteral("referenceVolume"), referenceVolume);
                        item.insert(QStringLiteral("referenceVolumeDelta"), referenceVolume - currentVolume);
                    }
                    created.push_back(item);
                } else if (!error.isEmpty()) {
                    errors.push_back(error);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, errors.isEmpty() ? QStringLiteral("未创建有效充气荷载。") : errors.join(QStringLiteral("; ")), {}};
            }
            refreshModelTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("充气荷载已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("constraint.create_supports"), QStringLiteral("创建支座约束。supports [{name,targetSubnodeId,fixX,fixY,fixZ}]。支座位置自动取目标子节点坐标。"), gt::ai::toolSchema(R"JSON({"required":["supports"],"properties":{"supports":{"type":"array","items":{"type":"object","required":["targetSubnodeId"],"properties":{"name":{"type":"string"},"targetSubnodeId":{"type":"integer"},"fixX":{"type":"boolean"},"fixY":{"type":"boolean"},"fixZ":{"type":"boolean"}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            const QJsonArray supports = parameters.value(QStringLiteral("supports")).toArray();
            if (supports.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供支座。"), {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 创建支座"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            QJsonArray created;
            for (const QJsonValue& value : supports) {
                const QJsonObject object = value.toObject();
                const int subnodeId = object.value(QStringLiteral("targetSubnodeId")).toInt();
                const gt::model::Subnode* subnode = guiModel_.findSubnode(subnodeId);
                if (subnode == nullptr) {
                    continue;
                }
                const QString name = object.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                              ? QStringLiteral("支座")
                                         : object.value(QStringLiteral("name")).toString().trimmed();
                const std::array<bool, 3> fixed = {
                    object.value(QStringLiteral("fixX")).toBool(true),
                    object.value(QStringLiteral("fixY")).toBool(true),
                    object.value(QStringLiteral("fixZ")).toBool(true)};
                const QVector3D supportPosition(static_cast<float>(subnode->preciseLocalCoord.x()),
                                                 static_cast<float>(subnode->preciseLocalCoord.y()),
                                                 static_cast<float>(subnode->preciseLocalCoord.z()));
                const int id = guiModel_.addSupportConstraint(name, subnodeId, fixed, supportPosition);
                if (id > 0) {
                    QJsonObject item;
                    item.insert(QStringLiteral("id"), id);
                    item.insert(QStringLiteral("name"), name);
                    item.insert(QStringLiteral("targetSubnodeId"), subnodeId);
                    QJsonArray position;
                    position.push_back(supportPosition.x());
                    position.push_back(supportPosition.y());
                    position.push_back(supportPosition.z());
                    item.insert(QStringLiteral("supportPosition"), position);
                    created.push_back(item);
                }
            }
            if (created.isEmpty()) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("未创建有效支座。"), {}};
            }
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("支座已创建。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("constraint.create_kinematic"), QStringLiteral("批量创建运动副，全部校验通过后写入。subnodeIds 顺序为 spherical [A1,B1]、revolute/cylindrical [A1,A2,B1,B2]、prismatic [A1,A2,B1,B2,A3,B3,B4]。驱动指令另设于分析任务。"), gt::ai::toolSchema(R"JSON({"required":["constraints"],"properties":{"constraints":{"type":"array","items":{"type":"object","required":["type","subnodeIds"],"properties":{"type":{"type":"string","enum":["spherical","revolute","cylindrical","prismatic"]},"name":{"type":"string"},"slidingStiffness":{"type":"number","minimum":0,"description":"滑动刚度 N/m"},"rotationalStiffness":{"type":"number","minimum":0,"description":"转动刚度 N·m/rad"},"subnodeIds":{"type":"array","items":{"type":"integer"}}}}}},"type":"object"})JSON")},
        [this, toIntVector, finishStructuralMutation](const QJsonObject& parameters) {
            const QJsonArray constraints = parameters.value(QStringLiteral("constraints")).toArray();
            if (constraints.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("未提供约束。"), {}};
            }
            // Adding a joint activates its anchors. Stage the whole batch before changing
            // either those flags or the undo and analysis state of the current project.
            auto working = guiModel_;
            QJsonArray created;
            for (qsizetype i = 0; i < constraints.size(); ++i) {
                const auto invalid = [i](const QString& message) {
                    return gt::ai::toolError(QStringLiteral("constraints[%1] %2").arg(i).arg(message),
                                             QStringLiteral("invalid_parameters"), true);
                };
                const QJsonObject object = constraints.at(i).toObject();
                const QString type = object.value(QStringLiteral("type")).toString().trimmed().toLower();
                const QJsonArray anchors = object.value(QStringLiteral("subnodeIds")).toArray();
                const auto subnodeIds = toIntVector(anchors);
                if (subnodeIds.size() != static_cast<std::size_t>(anchors.size()))
                    return invalid(QStringLiteral("subnodeIds 须为互不重复的正整数，请按运动副锚点顺序给出。"));
                QString name = object.value(QStringLiteral("name")).toString().trimmed();
                if (name.isEmpty()) name = QStringLiteral("约束");
                const gt::model::JointStiffness stiffness{
                    object.value(QStringLiteral("slidingStiffness")).toVariant().toDouble(),
                    object.value(QStringLiteral("rotationalStiffness")).toVariant().toDouble()};
                const auto check = gt::model::ConstraintValidationService::validate(working, type, subnodeIds,
                                                                                   {}, {}, stiffness);
                if (!check.success) return invalid(check.message);
                int id = 0;
                if (type == QStringLiteral("spherical")) {
                    id = working.addSphericalConstraint(name, subnodeIds[0], subnodeIds[1], stiffness);
                } else if (type == QStringLiteral("revolute")) {
                    id = working.addRevoluteConstraint(name, subnodeIds, stiffness);
                } else if (type == QStringLiteral("cylindrical")) {
                    id = working.addCylindricalConstraint(name, subnodeIds, stiffness);
                } else if (type == QStringLiteral("prismatic")) {
                    id = working.addPrismaticConstraint(name, subnodeIds, stiffness);
                }
                if (id <= 0) return invalid(QStringLiteral("无法创建该运动副。"));
                created.append(QJsonObject{{"id", id}, {"name", name}, {"type", type}, {"subnodeIds", anchors}});
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 创建约束"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            guiModel_ = std::move(working);
            finishStructuralMutation();
            QJsonObject data;
            data.insert(QStringLiteral("created"), created);
            return gt::ai::ToolResult{true, QStringLiteral("约束已创建。"), data};
        });

    const auto groundData = [](const gt::model::GroundContactOptions& o) {
        return QJsonObject{{"enabled", o.enabled}, {"groundZ", o.groundZ}, {"stiffness", o.stiffness},
                           {"dampingRatio", o.dampingRatio}, {"activationDistance", o.activationDistance},
                           {"smoothWidth", o.smoothWidth}, {"planeSize", o.planeSize}};
    };
    aiToolRegistry_.registerTool(
        {"ground.get", QStringLiteral("读取模型地面开关、高度、法向刚度、阻尼比、激活距离、光滑宽度和显示尺寸。单位 m、N/m。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{},"additionalProperties":false})JSON")},
        [this, groundData](const QJsonObject& parameters) {
            if (!parameters.isEmpty()) return gt::ai::toolError("读取模型地面不需要参数。", "invalid_parameters", true);
            return gt::ai::ToolResult{true, "已读取模型地面。", groundData(guiModel_.groundContactOptions())};
        });

    const auto groundSchema = gt::ai::toolSchema(R"JSON({"type":"object","additionalProperties":false,"properties":{
        "enabled":{"type":"boolean"},
        "groundZ":{"type":"number","minimum":-1e12,"maximum":1e12},
        "stiffness":{"type":"number","minimum":0,"maximum":1e18},
        "dampingRatio":{"type":"number","minimum":0,"maximum":5},
        "activationDistance":{"type":"number","minimum":-1e12,"maximum":1e12},
        "smoothWidth":{"type":"number","minimum":1e-12,"maximum":1e12},
        "planeSize":{"type":"number","minimum":1}
    }})JSON");
    aiToolRegistry_.registerTool(
        {"ground.set", QStringLiteral("局部设置模型地面（m、N/m）。启用需 enabled=true。改动后须重新求解；动力任务还需 considerGroundContact=true。"), groundSchema},
        [this, groundData, groundSchema](const QJsonObject& parameters) {
            const auto fields = groundSchema.value("properties").toObject();
            if (parameters.isEmpty()) return gt::ai::toolError("请指定地面参数，查询使用 ground.get。", "invalid_parameters", true);
            for (auto it = parameters.begin(); it != parameters.end(); ++it) {
                const auto bounds = fields.value(it.key()).toObject();
                const double value = it.value().toDouble();
                if (bounds.isEmpty() || (it.key() == "enabled" ? !it.value().isBool() :
                    !it.value().isDouble() || !std::isfinite(value) || value < bounds["minimum"].toDouble() ||
                    (bounds.contains("maximum") && value > bounds["maximum"].toDouble())))
                    return gt::ai::toolError(QStringLiteral("地面参数 %1 未知、类型不符或超范围。").arg(it.key()), "invalid_parameters", true);
            }
            auto options = guiModel_.groundContactOptions();
            options.enabled = parameters["enabled"].toBool(options.enabled);
            options.groundZ = parameters["groundZ"].toDouble(options.groundZ);
            options.stiffness = parameters["stiffness"].toDouble(options.stiffness);
            options.dampingRatio = parameters["dampingRatio"].toDouble(options.dampingRatio);
            options.activationDistance = parameters["activationDistance"].toDouble(options.activationDistance);
            options.smoothWidth = parameters["smoothWidth"].toDouble(options.smoothWidth);
            options.planeSize = parameters["planeSize"].toDouble(options.planeSize);
            if (groundData(options) == groundData(guiModel_.groundContactOptions()))
                return gt::ai::ToolResult{true, "地面参数未变化，保留已有结果。", groundData(options)};
            if (assetEditingBusy())
                return gt::ai::toolError(QStringLiteral("请等待当前任务完成后修改地面。"), "busy", false);
            if (!prepareModellingMutation(ModellingMutationImpact::GroundEnvironment, QStringLiteral("AI 设置地面"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            guiModel_.setGroundContactOptions(options);
            for (gt::analysis::AnalysisTask& analysisTask : analysisTaskState_.tasks) {
                analysisTask.resultModel.setGroundContactOptions(options, false);
                analysisTask.staticResult.referenceModel.setGroundContactOptions(options, false);
                analysisTask.drivenResult.baseModel.setGroundContactOptions(options, false);
            }
            clearAnalysisPreviewCache();
            refreshSceneModelBindings();
            markProjectDirty();
            return gt::ai::ToolResult{true, QStringLiteral("地面设置已更新。"), groundData(guiModel_.groundContactOptions())};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("load.update"), QStringLiteral("Update loads. Fixed schema: pointLoads/lineLoads/surfaceLoads/temperatureLoads/inflationLoads arrays; each item requires id. Inflation items may set groupId, pressureMode, initialGaugePressure, pressureUnit, externalPressure, referenceVolumeDelta, gasTemperature, volumeRegularization, closureMode, reverseDirection. For sealed_gas, referenceVolumeDelta is added to the current modelling cavity volume."), gt::ai::toolSchema(R"JSON({"properties":{"pointLoads":{"type":"array","items":{"type":"object","required":["id"],"properties":{"id":{"type":"integer"},"targetSubnodeId":{"type":"integer"},"groupId":{"type":"integer"},"fx":{"type":"number"},"fy":{"type":"number"},"fz":{"type":"number"}}}},"lineLoads":{"type":"array","items":{"type":"object","required":["id"],"properties":{"id":{"type":"integer"},"groupId":{"type":"integer"},"px":{"type":"number"},"py":{"type":"number"},"pz":{"type":"number"}}}},"surfaceLoads":{"type":"array","items":{"type":"object","required":["id"],"properties":{"id":{"type":"integer"},"groupId":{"type":"integer"},"px":{"type":"number"},"py":{"type":"number"},"pz":{"type":"number"}}}},"temperatureLoads":{"type":"array","items":{"type":"object","required":["id"],"properties":{"id":{"type":"integer"},"groupId":{"type":"integer"},"deltaTemperature":{"type":"number"},"thermalExpansionCoefficient":{"type":"number"}}}},"inflationLoads":{"type":"array","items":{"type":"object","required":["id"],"properties":{"id":{"type":"integer"},"groupId":{"type":"integer"},"pressureMode":{"type":"string","enum":["constant_pressure","sealed_gas"]},"initialGaugePressure":{"type":"number"},"pressureUnit":{"type":"string","enum":["Pa","kPa"]},"externalPressure":{"type":"number"},"referenceVolumeDelta":{"type":"number"},"gasTemperature":{"type":"number"},"volumeRegularization":{"type":"number"},"closureMode":{"type":"string","enum":["closed_surface","auto_planar_cap"]},"reverseDirection":{"type":"boolean"}}}}},"type":"object"})JSON")},
        [this, finishAnalysisInputMutation](const QJsonObject& parameters) {
            const QJsonArray pointLoads = parameters.value(QStringLiteral("pointLoads")).toArray();
            const QJsonArray lineLoads = parameters.value(QStringLiteral("lineLoads")).toArray();
            const QJsonArray surfaceLoads = parameters.value(QStringLiteral("surfaceLoads")).toArray();
            const QJsonArray temperatureLoads = parameters.value(QStringLiteral("temperatureLoads")).toArray();
            const QJsonArray inflationLoads = parameters.value(QStringLiteral("inflationLoads")).toArray();
            if (pointLoads.isEmpty() && lineLoads.isEmpty() && surfaceLoads.isEmpty() && temperatureLoads.isEmpty() && inflationLoads.isEmpty()) {
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("At least one of pointLoads, lineLoads, surfaceLoads, temperatureLoads, or inflationLoads must be a non-empty array."),
                    {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::AnalysisInputOnly, QStringLiteral("AI Update Loads"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            int updated = 0;
            int failed = 0;
            QJsonArray updatedIds;
            for (const QJsonValue& value : pointLoads) {
                const QJsonObject object = value.toObject();
                const int id = object.value(QStringLiteral("id")).toInt();
                const gt::model::PointLoad* existing = guiModel_.findLoad(id);
                if (existing == nullptr) {
                    ++failed;
                    continue;
                }
                const int targetSubnodeId = object.value(QStringLiteral("targetSubnodeId")).toInt(existing->targetSubnodeId);
                const int groupId = object.value(QStringLiteral("groupId")).toInt(existing->groupId);
                const QVector3D load = vector3FromJsonObject(object, QStringLiteral("load"), "fx", "fy", "fz", existing->force);
                if (guiModel_.updateLoad(id, targetSubnodeId, groupId, load)) {
                    ++updated;
                    updatedIds.push_back(QStringLiteral("point:%1").arg(id));
                } else {
                    ++failed;
                }
            }
            for (const QJsonValue& value : lineLoads) {
                const QJsonObject object = value.toObject();
                const int id = object.value(QStringLiteral("id")).toInt();
                const gt::model::LineLoad* existing = guiModel_.findLineLoad(id);
                if (existing == nullptr) {
                    ++failed;
                    continue;
                }
                const int groupId = object.value(QStringLiteral("groupId")).toInt(existing->groupId);
                const QVector3D load = vector3FromJsonObject(object, QStringLiteral("load"), "px", "py", "pz", existing->load);
                if (guiModel_.updateLineLoad(id, groupId, load)) {
                    ++updated;
                    updatedIds.push_back(QStringLiteral("line:%1").arg(id));
                } else {
                    ++failed;
                }
            }
            for (const QJsonValue& value : surfaceLoads) {
                const QJsonObject object = value.toObject();
                const int id = object.value(QStringLiteral("id")).toInt();
                const gt::model::SurfaceLoad* existing = guiModel_.findSurfaceLoad(id);
                if (existing == nullptr) {
                    ++failed;
                    continue;
                }
                const int groupId = object.value(QStringLiteral("groupId")).toInt(existing->groupId);
                const QVector3D load = vector3FromJsonObject(object, QStringLiteral("load"), "px", "py", "pz", existing->load);
                if (guiModel_.updateSurfaceLoad(id, groupId, load)) {
                    ++updated;
                    updatedIds.push_back(QStringLiteral("surface:%1").arg(id));
                } else {
                    ++failed;
                }
            }
            for (const QJsonValue& value : temperatureLoads) {
                const QJsonObject object = value.toObject();
                const int id = object.value(QStringLiteral("id")).toInt();
                const gt::model::TemperatureLoad* existing = guiModel_.findTemperatureLoad(id);
                if (existing == nullptr) {
                    ++failed;
                    continue;
                }
                const int groupId = object.value(QStringLiteral("groupId")).toInt(existing->groupId);
                const double dT = object.value(QStringLiteral("deltaTemperature")).toDouble(existing->deltaTemperature);
                const double alpha =
                    object.value(QStringLiteral("thermalExpansionCoefficient")).toDouble(existing->thermalExpansionCoefficient);
                QString error;
                if (guiModel_.updateTemperatureLoad(id, groupId, dT, alpha, &error)) {
                    ++updated;
                    updatedIds.push_back(QStringLiteral("temperature:%1").arg(id));
                } else {
                    ++failed;
                }
            }
            for (const QJsonValue& value : inflationLoads) {
                const QJsonObject object = value.toObject();
                const int id = object.value(QStringLiteral("id")).toInt();
                const gt::model::InflationLoad* existing = guiModel_.findInflationLoad(id);
                if (existing == nullptr) {
                    ++failed;
                    continue;
                }
                const int groupId = object.value(QStringLiteral("groupId")).toInt(existing->groupId);
                const QString pressureModeText = object.value(QStringLiteral("pressureMode")).toString().trimmed().toLower();
                const gt::model::InflationPressureMode pressureMode =
                    pressureModeText == QStringLiteral("sealed_gas")
                        ? gt::model::InflationPressureMode::SealedGas
                        : (pressureModeText == QStringLiteral("constant_pressure")
                               ? gt::model::InflationPressureMode::ConstantPressure
                               : existing->pressureMode);
                double initialGaugePressure =
                    object.value(QStringLiteral("initialGaugePressure")).toDouble(existing->initialGaugePressure);
                const QString pressureUnit = object.value(QStringLiteral("pressureUnit")).toString(QStringLiteral("Pa")).trimmed().toLower();
                if (pressureUnit == QStringLiteral("kpa") || pressureUnit == QStringLiteral("kn/m2")) {
                    initialGaugePressure *= 1000.0;
                }
                const QString closureModeText = object.value(QStringLiteral("closureMode")).toString().trimmed().toLower();
                const gt::model::InflationClosureMode closureMode =
                    closureModeText == QStringLiteral("auto_planar_cap")
                        ? gt::model::InflationClosureMode::AutoPlanarCap
                        : (closureModeText == QStringLiteral("closed_surface")
                               ? gt::model::InflationClosureMode::ClosedSurface
                               : existing->closureMode);
                double referenceVolume = 0.0;
                if (pressureMode == gt::model::InflationPressureMode::SealedGas) {
                    double currentVolume = 0.0;
                    QString volumeError;
                    if (!guiModel_.inflationCavityVolume(existing->targetMembraneElementIds,
                                                         closureMode,
                                                         &currentVolume,
                                                         &volumeError)) {
                        ++failed;
                        continue;
                    }
                    const double volumeDelta =
                        object.contains(QStringLiteral("referenceVolumeDelta"))
                            ? object.value(QStringLiteral("referenceVolumeDelta")).toDouble(0.0)
                            : existing->referenceVolume - currentVolume;
                    referenceVolume = currentVolume + volumeDelta;
                    if (!(referenceVolume > 1.0e-8)) {
                        ++failed;
                        continue;
                    }
                }
                QString error;
                if (guiModel_.updateInflationLoad(id,
                                                  groupId,
                                                  pressureMode,
                                                  initialGaugePressure,
                                                  object.value(QStringLiteral("externalPressure")).toDouble(existing->externalPressure),
                                                  referenceVolume,
                                                  object.value(QStringLiteral("gasTemperature")).toDouble(existing->gasTemperature),
                                                  object.value(QStringLiteral("volumeRegularization")).toDouble(existing->volumeRegularization),
                                                  closureMode,
                                                  object.value(QStringLiteral("reverseDirection")).toBool(existing->reverseDirection),
                                                  &error)) {
                    ++updated;
                    updatedIds.push_back(QStringLiteral("inflation:%1").arg(id));
                } else {
                    ++failed;
                }
            }
            if (updated <= 0) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("No loads updated."), {}};
            }
            finishAnalysisInputMutation();
            QJsonObject data;
            data.insert(QStringLiteral("updated"), updated);
            data.insert(QStringLiteral("failed"), failed);
            data.insert(QStringLiteral("ids"), updatedIds);
            return gt::ai::ToolResult{true, QStringLiteral("Loads updated."), data};
        });
}
