#include "MainWindow.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QSet>
#include <QVector>

namespace {

int intFromJsonValue(const QJsonValue& value) {
    if (value.isDouble()) {
        return value.toInt();
    }
    if (value.isString()) {
        bool ok = false;
        const int id = value.toString().trimmed().toInt(&ok);
        return ok ? id : 0;
    }
    return 0;
}

QVector<int> intQVectorFromJsonArray(const QJsonArray& array) {
    QVector<int> values;
    QSet<int> seen;
    for (const QJsonValue& value : array) {
        const int id = intFromJsonValue(value);
        if (id > 0 && !seen.contains(id)) {
            seen.insert(id);
            values.push_back(id);
        }
    }
    return values;
}

} // namespace

void MainWindow::registerAiSelectionTools() {
    aiToolRegistry_.registerTool(
        {QStringLiteral("selection.set"), QStringLiteral("按 subnodeIds, lineElementIds, beamElementIds, ownerNodeIds, pointLoadIds, lineLoadIds, surfaceLoadIds, temperatureLoadIds, inflationLoadIds, constraintIds 设置选择集。"), gt::ai::toolSchema(R"JSON({"properties":{"subnodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"}},"beamElementIds":{"type":"array","items":{"type":"integer"}},"ownerNodeIds":{"type":"array","items":{"type":"integer"}},"pointLoadIds":{"type":"array","items":{"type":"integer"}},"lineLoadIds":{"type":"array","items":{"type":"integer"}},"surfaceLoadIds":{"type":"array","items":{"type":"integer"}},"temperatureLoadIds":{"type":"array","items":{"type":"integer"}},"inflationLoadIds":{"type":"array","items":{"type":"integer"}},"constraintIds":{"type":"array","items":{"type":"integer"}}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            const QVector<int> subnodeIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("subnodeIds")).toArray());
            const QVector<int> lineElementIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("lineElementIds")).toArray());
            const QVector<int> beamElementIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("beamElementIds")).toArray());
            const QVector<int> ownerNodeIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("ownerNodeIds")).toArray());
            const QVector<int> pointLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("pointLoadIds")).toArray());
            const QVector<int> lineLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("lineLoadIds")).toArray());
            const QVector<int> surfaceLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("surfaceLoadIds")).toArray());
            const QVector<int> temperatureLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("temperatureLoadIds")).toArray());
            const QVector<int> inflationLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("inflationLoadIds")).toArray());
            const QVector<int> constraintIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("constraintIds")).toArray());
            if (pointLoadIds.isEmpty() && lineLoadIds.isEmpty() && surfaceLoadIds.isEmpty() && temperatureLoadIds.isEmpty() && inflationLoadIds.isEmpty() && constraintIds.isEmpty()) {
                setLargeViewportSelection(ownerNodeIds, lineElementIds, beamElementIds, subnodeIds);
            } else {
                QVector<ModelTreeModel::ItemRef> refs;
                refs.reserve(pointLoadIds.size() + lineLoadIds.size() + surfaceLoadIds.size() + temperatureLoadIds.size() + inflationLoadIds.size() + constraintIds.size());
                for (int id : pointLoadIds) refs.push_back({ModelTreeModel::ItemKind::Load, id});
                for (int id : lineLoadIds) refs.push_back({ModelTreeModel::ItemKind::LineLoad, id});
                for (int id : surfaceLoadIds) refs.push_back({ModelTreeModel::ItemKind::SurfaceLoad, id});
                for (int id : temperatureLoadIds) refs.push_back({ModelTreeModel::ItemKind::TemperatureLoad, id});
                for (int id : inflationLoadIds) refs.push_back({ModelTreeModel::ItemKind::InflationLoad, id});
                for (int id : constraintIds) refs.push_back({ModelTreeModel::ItemKind::Constraint, id});
                selectModelTreeItems(refs, true, true);
            }
            QJsonObject data;
            data.insert(QStringLiteral("subnodes"), subnodeIds.size());
            data.insert(QStringLiteral("lineElements"), lineElementIds.size());
            data.insert(QStringLiteral("beamElements"), beamElementIds.size());
            data.insert(QStringLiteral("ownerNodes"), ownerNodeIds.size());
            data.insert(QStringLiteral("pointLoads"), pointLoadIds.size());
            data.insert(QStringLiteral("lineLoads"), lineLoadIds.size());
            data.insert(QStringLiteral("surfaceLoads"), surfaceLoadIds.size());
            data.insert(QStringLiteral("temperatureLoads"), temperatureLoadIds.size());
            data.insert(QStringLiteral("inflationLoads"), inflationLoadIds.size());
            data.insert(QStringLiteral("constraints"), constraintIds.size());
            return gt::ai::ToolResult{true, QStringLiteral("选择集已更新。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("selection.clear"), QStringLiteral("清除当前选择集。"), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            clearViewportSelection();
            return gt::ai::ToolResult{true, QStringLiteral("选择集已清除。"), {}};
        });
}
