#include "ai/SolidModelingAiTools.h"

#include "ai/StructureReadTool.h"
#include "geometry/GeometryWorkbench.h"
#include "modelling/SolidModelingKernel.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QHash>
#include <QJsonArray>
#include <QJsonObject>
#include <QStringList>

#include <algorithm>
#include <cmath>
#include <utility>

namespace gt::ai {
namespace {

namespace solid = gt::modelling::solid;
using WorkspaceObject = gt::geometry::GeometryWorkbench::WorkspaceObject;

constexpr int kMaxSteps = 60;

double tidy(double value) {
    const double rounded = std::round(value * 1.0e6) / 1.0e6;
    return std::abs(rounded) < 5.0e-10 ? 0.0 : rounded;
}

QString number(double value) {
    return QString::number(tidy(value), 'g', 7);
}

QJsonArray vectorJson(const QVector3D& value) {
    return QJsonArray{tidy(value.x()), tidy(value.y()), tidy(value.z())};
}

QString vectorText(const QVector3D& value) {
    return QStringLiteral("(%1, %2, %3)").arg(number(value.x()), number(value.y()), number(value.z()));
}

QString kindKey(solid::ShapeKind kind) {
    switch (kind) {
    case solid::ShapeKind::Solid:
        return QStringLiteral("solid");
    case solid::ShapeKind::Profile:
        return QStringLiteral("profile");
    case solid::ShapeKind::Path:
        return QStringLiteral("path");
    case solid::ShapeKind::Empty:
        break;
    }
    return QStringLiteral("empty");
}

const solid::Properties& cachedProperties(const solid::Shape& shape) {
    static QHash<const void*, std::pair<solid::Shape, solid::Properties>> cache;
    const void* key = shape.data().get();
    auto it = cache.find(key);
    if (it == cache.end()) {
        if (cache.size() > 512) {
            cache.clear();
        }
        it = cache.insert(key, {shape, solid::properties(shape)});
    }
    return it->second;
}

const WorkspaceObject* findObject(const gt::geometry::GeometryWorkbench& dialog, int id) {
    for (const WorkspaceObject& object : dialog.objects()) {
        if (object.id == id) return &object;
    }
    return nullptr;
}

QJsonObject objectJson(const WorkspaceObject& object, bool selected) {
    const solid::Properties& props = cachedProperties(object.shape);
    QJsonObject json{{QStringLiteral("id"), object.id},
                     {QStringLiteral("name"), object.name},
                     {QStringLiteral("kind"), kindKey(object.shape.kind())},
                     {QStringLiteral("bboxMin"), vectorJson(props.boundsMin)},
                     {QStringLiteral("bboxMax"), vectorJson(props.boundsMax)}};
    if (object.shape.kind() == solid::ShapeKind::Solid) {
        if (object.bodyNodeId > 0) json.insert(QStringLiteral("bodyId"), object.bodyNodeId);
        json.insert(QStringLiteral("volume"), tidy(props.volume));
        json.insert(QStringLiteral("surfaceArea"), tidy(props.area));
        json.insert(QStringLiteral("centroid"), vectorJson(props.centroid));
        if (props.solidCount > 1) json.insert(QStringLiteral("solidCount"), props.solidCount);
    } else if (object.shape.kind() == solid::ShapeKind::Profile) {
        json.insert(QStringLiteral("area"), tidy(props.area));
        QVector3D centroid;
        QVector3D normal;
        if (solid::profilePlane(object.shape, &centroid, &normal)) {
            json.insert(QStringLiteral("center"), vectorJson(centroid));
            json.insert(QStringLiteral("normal"), vectorJson(normal));
        }
    }
    if (selected) json.insert(QStringLiteral("selected"), true);
    if (!object.visible) json.insert(QStringLiteral("visible"), false);
    return json;
}

QString objectLine(const WorkspaceObject& object, bool selected) {
    const solid::Properties& props = cachedProperties(object.shape);
    QString line = QStringLiteral("- #%1 %2 [%3]").arg(object.id).arg(object.name, solid::kindLabel(object.shape.kind()));
    if (object.shape.kind() == solid::ShapeKind::Solid) {
        line += QStringLiteral(" 体积 %1").arg(number(props.volume));
    } else if (object.shape.kind() == solid::ShapeKind::Profile) {
        line += QStringLiteral(" 面积 %1").arg(number(props.area));
        QVector3D centroid;
        QVector3D normal;
        if (solid::profilePlane(object.shape, &centroid, &normal)) {
            line += QStringLiteral(" 中心 %1 法向 %2").arg(vectorText(centroid), vectorText(normal));
        }
    }
    line += QStringLiteral(" 包围盒 %1~%2").arg(vectorText(props.boundsMin), vectorText(props.boundsMax));
    if (selected) line += QStringLiteral(" 〔已选〕");
    return line;
}

// 命令目录中按 key、别名或名称找命令。
QJsonObject findCatalogCommand(const QString& name) {
    static const QJsonArray catalog = gt::geometry::GeometryWorkbench::commandCatalog();
    const QString needle = name.trimmed();
    for (const QJsonValue& value : catalog) {
        const QJsonObject command = value.toObject();
        if (command.value(QStringLiteral("key")).toString().compare(needle, Qt::CaseInsensitive) == 0
            || command.value(QStringLiteral("title")).toString() == needle) {
            return command;
        }
        for (const QJsonValue& alias : command.value(QStringLiteral("aliases")).toArray()) {
            if (alias.toString().compare(needle, Qt::CaseInsensitive) == 0) return command;
        }
    }
    return {};
}

// 对象引用 → id：整数 id、"#id"、本批前面步骤的 label、对象名称、"selected"（当前选择），或它们的数组。
bool resolveObjectRefs(const QJsonValue& value,
                       const QHash<QString, QList<int>>& labels,
                       const gt::geometry::GeometryWorkbench& dialog,
                       QList<int>* ids,
                       QString* error) {
    const auto add = [ids](int id) {
        if (!ids->contains(id)) ids->push_back(id);
    };
    if (value.isArray()) {
        for (const QJsonValue& item : value.toArray()) {
            if (!resolveObjectRefs(item, labels, dialog, ids, error)) return false;
        }
        return true;
    }
    if (value.isDouble()) {
        add(value.toInt());
        return true;
    }
    if (!value.isString()) {
        *error = QStringLiteral("对象引用应为 id、label 或对象名称");
        return false;
    }
    const QString text = value.toString().trimmed();
    if (labels.contains(text)) {
        for (int id : labels.value(text)) add(id);
        return true;
    }
    if (text.compare(QStringLiteral("selected"), Qt::CaseInsensitive) == 0 || text == QStringLiteral("已选")
        || text == QStringLiteral("选中")) {
        for (int id : dialog.selectedObjectIds()) add(id);
        return true;
    }
    bool ok = false;
    const int id = (text.startsWith(QLatin1Char('#')) ? text.mid(1) : text).toInt(&ok);
    if (ok) {
        add(id);
        return true;
    }
    for (const WorkspaceObject& object : dialog.objects()) {
        if (object.name == text) {
            add(object.id);
            return true;
        }
    }
    *error = QStringLiteral("无法识别的对象引用“%1”（可用对象 id、本批前面步骤的 label 或对象名称）").arg(text);
    return false;
}

QString paramReference(const QJsonObject& param) {
    const QString type = param.value(QStringLiteral("type")).toString();
    const QString key = param.value(QStringLiteral("key")).toString();
    const QString label = param.value(QStringLiteral("label")).toString();
    const QJsonValue fallback = param.value(QStringLiteral("default"));
    const auto vectorDefault = [&fallback]() {
        const QJsonArray array = fallback.toArray();
        return QStringLiteral("[%1,%2,%3]").arg(number(array.at(0).toDouble()), number(array.at(1).toDouble()),
                                               number(array.at(2).toDouble()));
    };
    static const QHash<QString, QString> kindNames = {{QStringLiteral("solid"), QStringLiteral("实体")},
                                                      {QStringLiteral("profile"), QStringLiteral("轮廓")},
                                                      {QStringLiteral("path"), QStringLiteral("路径")}};
    const auto accepts = [&param]() {
        QStringList names;
        for (const QJsonValue& kind : param.value(QStringLiteral("accepts")).toArray()) {
            names << kindNames.value(kind.toString(), kind.toString());
        }
        return names.join(QLatin1Char('/'));
    };
    if (type == QStringLiteral("length") || type == QStringLiteral("number") || type == QStringLiteral("angle")) {
        const QString shortType = type == QStringLiteral("length") ? QStringLiteral("len")
                                  : type == QStringLiteral("angle") ? QStringLiteral("ang") : QStringLiteral("num");
        QString text = QStringLiteral("%1:%2=%3(%4").arg(key, shortType, number(fallback.toDouble()), label);
        const double minimum = param.value(QStringLiteral("min")).toDouble();
        const double maximum = param.value(QStringLiteral("max")).toDouble();
        if (minimum > -1.0e5 && maximum < 1.0e5) {
            text += QStringLiteral("，%1~%2").arg(number(minimum), number(maximum));
        } else if (minimum < -1.0e5 && type == QStringLiteral("length")) {
            text += QStringLiteral("，可为负");
        }
        return text + QLatin1Char(')');
    }
    if (type == QStringLiteral("integer")) {
        return QStringLiteral("%1:int=%2(%3，%4~%5)").arg(key).arg(fallback.toInt()).arg(label)
            .arg(param.value(QStringLiteral("min")).toInt()).arg(param.value(QStringLiteral("max")).toInt());
    }
    if (type == QStringLiteral("bool")) {
        return QStringLiteral("%1:bool=%2(%3)").arg(key, fallback.toBool() ? QStringLiteral("true") : QStringLiteral("false"), label);
    }
    if (type == QStringLiteral("choice")) {
        QStringList options;
        const QJsonArray choices = param.value(QStringLiteral("choices")).toArray();
        for (int index = 0; index < choices.size(); ++index) {
            options << QStringLiteral("%1 %2").arg(index).arg(choices.at(index).toString());
        }
        return QStringLiteral("%1:choice=%2(%3：%4)").arg(key).arg(fallback.toInt()).arg(label, options.join(QStringLiteral(" / ")));
    }
    if (type == QStringLiteral("point") || type == QStringLiteral("vector")) {
        return QStringLiteral("%1:%2=%3(%4)").arg(key, type == QStringLiteral("point") ? QStringLiteral("pt") : QStringLiteral("vec"),
                                                 vectorDefault(), label);
    }
    if (type == QStringLiteral("object")) {
        return QStringLiteral("%1:obj<%2>(%3，必填)").arg(key, accepts(), label);
    }
    if (type == QStringLiteral("objects")) {
        return QStringLiteral("%1:objs<%2>(%3，必填)").arg(key, accepts(), label);
    }
    if (type == QStringLiteral("points")) {
        return QStringLiteral("%1:pts(%2，必填)").arg(key, label);
    }
    return key;
}

ToolResult runSteps(gt::geometry::GeometryWorkbench* dialog, const QJsonObject& parameters) {
    const QJsonArray steps = parameters.value(QStringLiteral("steps")).toArray();
    if (steps.isEmpty()) {
        return toolError(QStringLiteral("steps 为空。"), QStringLiteral("invalid_parameters"), true);
    }
    if (steps.size() > kMaxSteps) {
        return toolError(QStringLiteral("一批最多 %1 步，请拆成多批。").arg(kMaxSteps), QStringLiteral("too_many_steps"), true);
    }
    QHash<QString, QList<int>> labels;
    QJsonArray results;
    int failedAt = -1;
    QString failure;
    // 整批一个撤销步；视图与状态栏刷新合并，结束时（以及较慢的批次中每 250 ms）补上一次。
    struct Batch {
        gt::geometry::GeometryWorkbench* dialog;
        explicit Batch(gt::geometry::GeometryWorkbench* target) : dialog(target) {
            dialog->beginUndoGroup();
            dialog->beginDeferredRefresh();
        }
        ~Batch() {
            dialog->setCommandLogPrefix(QString());
            dialog->endDeferredRefresh();
            dialog->endUndoGroup();
        }
    } batch(dialog);
    QElapsedTimer sinceShown;
    sinceShown.start();
    for (int index = 0; index < steps.size(); ++index) {
        const QJsonObject step = steps.at(index).toObject();
        // 命令历史里每步一行：“AI ▸ 2/5 圆柱：已创建 …”。
        dialog->setCommandLogPrefix(QStringLiteral("AI ▸ %1/%2 ").arg(index + 1).arg(steps.size()));
        const QString label = step.value(QStringLiteral("label")).toString().trimmed();
        const QString commandName = step.value(QStringLiteral("command")).toString().trimmed();
        QJsonObject result{{QStringLiteral("step"), index + 1}, {QStringLiteral("command"), commandName}};
        if (!label.isEmpty()) result.insert(QStringLiteral("label"), label);
        const auto stepFailed = [&](const QString& text) {
            result.insert(QStringLiteral("ok"), false);
            result.insert(QStringLiteral("message"), text);
            results.append(result);
            failedAt = index;
            failure = text;
        };
        const QJsonObject command = findCatalogCommand(commandName);
        if (command.isEmpty()) {
            stepFailed(QStringLiteral("未知命令“%1”，command 应为命令参考中的 key").arg(commandName));
            dialog->appendCommandLog(QStringLiteral("未知命令“%1”").arg(commandName), true);
            break;
        }
        const QString key = command.value(QStringLiteral("key")).toString();
        result.insert(QStringLiteral("command"), key);
        QJsonObject params = step.value(QStringLiteral("params")).toObject();
        QString refError;
        for (const QJsonValue& value : command.value(QStringLiteral("params")).toArray()) {
            const QJsonObject param = value.toObject();
            const QString type = param.value(QStringLiteral("type")).toString();
            const QString paramKey = param.value(QStringLiteral("key")).toString();
            if ((type != QStringLiteral("object") && type != QStringLiteral("objects")) || !params.contains(paramKey)) {
                continue;
            }
            QList<int> ids;
            if (!resolveObjectRefs(params.value(paramKey), labels, *dialog, &ids, &refError)) {
                refError = QStringLiteral("参数 %1：%2").arg(paramKey, refError);
                break;
            }
            QJsonArray array;
            for (int id : ids) array.append(id);
            params.insert(paramKey, array);
        }
        if (!refError.isEmpty()) {
            stepFailed(refError);
            dialog->appendCommandLog(QStringLiteral("%1：%2").arg(command.value(QStringLiteral("title")).toString(), refError), true);
            break;
        }
        QString message;
        QList<int> resultIds;
        if (!dialog->executeJsonCommand(key, params, &message, &resultIds)) {
            stepFailed(message.isEmpty() ? QStringLiteral("执行失败") : message);
            break;
        }
        if (!label.isEmpty()) labels.insert(label, resultIds);
        QJsonArray objects;
        for (int id : resultIds) {
            if (const WorkspaceObject* object = findObject(*dialog, id)) objects.append(objectJson(*object, false));
        }
        result.insert(QStringLiteral("ok"), true);
        result.insert(QStringLiteral("message"), message);
        result.insert(QStringLiteral("results"), objects);
        results.append(result);
        // 较慢的批次（复杂布尔、圆角）让已执行的步骤先显示出来；快的批次不额外花时间。
        if (index + 1 < steps.size() && sinceShown.elapsed() >= 250) {
            dialog->flushDeferredRefresh();
            QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
            sinceShown.restart();
        }
    }
    QJsonObject data{{QStringLiteral("steps"), results}, {QStringLiteral("objectCount"), static_cast<int>(dialog->objects().size())}};
    if (failedAt >= 0) {
        data.insert(QStringLiteral("failedStep"), failedAt + 1);
        const int skipped = static_cast<int>(steps.size()) - failedAt - 1;
        QString text = QStringLiteral("第 %1 步失败：%2。").arg(failedAt + 1).arg(failure);
        text += failedAt > 0 ? QStringLiteral("此前 %1 步已执行并保留（整批可用 solid.undo 撤回）").arg(failedAt)
                             : QStringLiteral("本批没有做任何修改");
        if (skipped > 0) {
            text += QStringLiteral("，其后 %1 步未执行").arg(skipped);
        }
        return toolError(text + QStringLiteral("。"), QStringLiteral("step_failed"), true, data);
    }
    return ToolResult{true, QStringLiteral("已执行 %1 步。").arg(steps.size()), data};
}

} // namespace

QString solidCommandReference() {
    QStringList lines;
    QString group;
    for (const QJsonValue& value : gt::geometry::GeometryWorkbench::commandCatalog()) {
        const QJsonObject command = value.toObject();
        if (!command.value(QStringLiteral("ai")).toBool(true)) continue;
        const QString commandGroup = command.value(QStringLiteral("group")).toString();
        if (commandGroup != group) {
            group = commandGroup;
            lines << QStringLiteral("【%1】").arg(group);
        }
        QString line = QStringLiteral("- %1 %2").arg(command.value(QStringLiteral("key")).toString(),
                                                     command.value(QStringLiteral("title")).toString());
        QString hint = command.value(QStringLiteral("aiHint")).toString(command.value(QStringLiteral("hint")).toString());
        hint.replace(QLatin1Char('\n'), QLatin1Char(' '));
        if (!hint.isEmpty()) line += QStringLiteral("：") + hint;
        QStringList params;
        for (const QJsonValue& param : command.value(QStringLiteral("params")).toArray()) {
            params << paramReference(param.toObject());
        }
        if (!params.isEmpty()) line += QStringLiteral(" 参数 ") + params.join(QStringLiteral("; "));
        lines << line;
    }
    return lines.join(QLatin1Char('\n'));
}

QHash<QString, QString> solidCommandTitles() {
    QHash<QString, QString> titles;
    for (const QJsonValue& value : gt::geometry::GeometryWorkbench::commandCatalog()) {
        const QJsonObject command = value.toObject();
        titles.insert(command.value(QStringLiteral("key")).toString(), command.value(QStringLiteral("title")).toString());
    }
    return titles;
}

namespace {

// 几何对象部分：对象、尺寸、选择。
QString geometryObjectsContext(const gt::geometry::GeometryWorkbench& dialog, int maxObjects) {
    const std::vector<WorkspaceObject>& objects = dialog.objects();
    if (objects.empty()) {
        return QStringLiteral("工作区现状：空（还没有对象）。");
    }
    const QList<int> selection = dialog.selectedObjectIds();
    QStringList selected;
    for (int id : selection) selected << QStringLiteral("#%1").arg(id);
    QStringList lines;
    lines << QStringLiteral("工作区现状（单位 m）：共 %1 个对象%2。")
                 .arg(objects.size())
                 .arg(selected.isEmpty() ? QString() : QStringLiteral("，已选 ") + selected.join(QStringLiteral("、")));
    int listed = 0;
    for (const WorkspaceObject& object : objects) {
        if (listed >= maxObjects) break;
        lines << objectLine(object, selection.contains(object.id));
        ++listed;
    }
    if (static_cast<int>(objects.size()) > listed) {
        lines << QStringLiteral("…其余 %1 个对象未列出，可用 solid.list_objects 查询。").arg(static_cast<int>(objects.size()) - listed);
    }
    return lines.join(QLatin1Char('\n'));
}

} // namespace

QString solidWorkspaceContext(const gt::geometry::GeometryWorkbench& dialog, int maxObjects) {
    QString text = geometryObjectsContext(dialog, maxObjects);
    const QString structure = structureContextSummary(dialog.structureView());
    if (!structure.isEmpty()) text += QLatin1Char('\n') + structure;
    return text;
}

void registerSolidModelingTools(ToolRegistry& registry, gt::geometry::GeometryWorkbench* dialog) {
    registry.registerTool(
        {QStringLiteral("solid.run"),
         QStringLiteral("按顺序执行一批建模命令（整批一次撤销）。每步 {label, command, params}：command 为命令参考中的 key；"
                        "点/向量写 [x,y,z]，点列写 [[x,y,z],...]，选项写序号；对象参数可写对象 id、本批前面步骤的 label 或对象名称。"
                        "返回每步结果对象的 id、类型、体积与包围盒；某步失败则停止，此前的步骤保留。"),
         toolSchema(R"({"type":"object","properties":{
             "steps":{"type":"array","description":"按顺序执行的命令","items":{"type":"object","properties":{
                 "label":{"type":"string","description":"本步结果的名称，后续步骤的对象参数可引用"},
                 "command":{"type":"string","description":"命令 key，如 box、cylinder、rect、extrude、subtract、fillet、array"},
                 "params":{"type":"object","description":"命令参数（见命令参考）；省略的数值参数取默认值"}},
                 "required":["command"]}}},
             "required":["steps"]})")},
        [dialog](const QJsonObject& parameters) { return runSteps(dialog, parameters); });

    registry.registerTool(
        {QStringLiteral("solid.list_objects"),
         QStringLiteral("列出工作区对象：id、名称、类型（solid/profile/path）、体积/面积、质心、轮廓中心与法向、包围盒、是否选中。"),
         toolSchema(R"({"type":"object","properties":{
             "ids":{"type":"array","items":{"type":"integer"},"description":"只列这些对象；省略则列出全部"}}})")},
        [dialog](const QJsonObject& parameters) {
            QList<int> filter;
            for (const QJsonValue& value : parameters.value(QStringLiteral("ids")).toArray()) filter << value.toInt();
            const QList<int> selection = dialog->selectedObjectIds();
            QJsonArray objects;
            for (const WorkspaceObject& object : dialog->objects()) {
                if (filter.isEmpty() || filter.contains(object.id)) objects.append(objectJson(object, selection.contains(object.id)));
            }
            return ToolResult{true, QStringLiteral("共 %1 个对象。").arg(objects.size()), {{QStringLiteral("objects"), objects}}};
        });

    // 结构模型只读：依附构件建模时取构件的端点、方向与截面，不能借此修改结构模型。
    registry.registerTool({QStringLiteral("solid.read_structure"), structureReadDescription(), structureReadSchema()},
                          [dialog](const QJsonObject& parameters) { return readStructure(dialog->structureView(), parameters); });

    registry.registerTool(
        {QStringLiteral("solid.select"),
         QStringLiteral("设置当前选择（用户要求选中某些对象时使用）。ids 可写对象 id 或对象名称；all=true 选全部；空列表清除选择。"),
         toolSchema(R"({"type":"object","properties":{
             "ids":{"type":"array","items":{},"description":"对象 id 或名称"},
             "all":{"type":"boolean"}}})")},
        [dialog](const QJsonObject& parameters) {
            QList<int> ids;
            if (parameters.value(QStringLiteral("all")).toBool()) {
                for (const WorkspaceObject& object : dialog->objects()) ids << object.id;
            } else {
                QString error;
                if (!resolveObjectRefs(parameters.value(QStringLiteral("ids")).toArray(), {}, *dialog, &ids, &error)) {
                    return toolError(error, QStringLiteral("invalid_reference"), true);
                }
            }
            QStringList missing;
            for (int id : ids) {
                if (findObject(*dialog, id) == nullptr) missing << QStringLiteral("#%1").arg(id);
            }
            if (!missing.isEmpty()) {
                return toolError(QStringLiteral("对象不存在：%1").arg(missing.join(QStringLiteral("、"))), QStringLiteral("unknown_object"), true);
            }
            dialog->setSelectedObjectIds(ids);
            return ToolResult{true, QStringLiteral("已选 %1 个对象。").arg(dialog->selectedObjectIds().size()), {}};
        });

    const auto registerHistory = [&registry, dialog](const QString& name, const QString& description, bool undo) {
        registry.registerTool(
            {name, description,
             toolSchema(R"({"type":"object","properties":{"steps":{"type":"integer","description":"次数，默认 1"}}})")},
            [dialog, undo](const QJsonObject& parameters) {
                const int steps = std::clamp(parameters.value(QStringLiteral("steps")).toInt(1), 1, 50);
                int done = 0;
                while (done < steps && (undo ? dialog->undo() : dialog->redo())) ++done;
                if (done == 0) {
                    return toolError(undo ? QStringLiteral("没有可撤销的操作。") : QStringLiteral("没有可重做的操作。"),
                                     QStringLiteral("nothing_to_do"), false);
                }
                return ToolResult{true, QStringLiteral("已%1 %2 步，工作区现有 %3 个对象。")
                                            .arg(undo ? QStringLiteral("撤销") : QStringLiteral("重做")).arg(done)
                                            .arg(dialog->objects().size()),
                                  {}};
            });
    };
    registerHistory(QStringLiteral("solid.undo"),
                    QStringLiteral("撤销最近的操作：一次撤回一整批 solid.run（或用户的一条交互命令）。"), true);
    registerHistory(QStringLiteral("solid.redo"), QStringLiteral("重做被撤销的操作。"), false);

    registry.registerTool(
        {QStringLiteral("solid.view"),
         QStringLiteral("调整建模视图：iso 轴测、top 俯视、front 前视、right 右视（同时切换工作平面）、fit 全部显示。"),
         toolSchema(R"({"type":"object","properties":{
             "preset":{"type":"string","enum":["iso","top","front","right","fit"]}},"required":["preset"]})")},
        [dialog](const QJsonObject& parameters) {
            const QString preset = parameters.value(QStringLiteral("preset")).toString();
            if (!dialog->applyViewPreset(preset)) {
                return toolError(QStringLiteral("未知视图“%1”。").arg(preset), QStringLiteral("invalid_parameters"), true);
            }
            return ToolResult{true, QStringLiteral("视图已切换。"), {}};
        });
}

} // namespace gt::ai
