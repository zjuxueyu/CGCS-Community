#include <QCoreApplication>
#include "construction/ConstructionPlanEditor.h"

#include <QHash>
#include <QMap>
#include <QSet>
#include <QUuid>

#include <algorithm>
#include <cmath>
#include <exception>
#include <optional>

#include "construction/ConstructionStageLoads.h"

namespace gt::construction {

namespace {

using gt::model::GuiModel;

struct PlanError {
    QString message;
};

[[noreturn]] void fail(const QString& message) {
    throw PlanError{message};
}

QString elementKey(int id) {
    return QStringLiteral("element:%1").arg(id);
}

QString beamKey(int id) {
    return QStringLiteral("beam:%1").arg(id);
}

bool isBeamGroup(const gt::model::ItemGroup& group) {
    return group.objectType.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
           || group.objectType.compare(QStringLiteral("beamElement"), Qt::CaseInsensitive) == 0;
}

bool isSupport(const gt::model::Constraint& constraint) {
    return constraint.type.compare(QStringLiteral("support"), Qt::CaseInsensitive) == 0;
}

// 模型中可参与施工的全部构件（模型顺序）。
struct Universe {
    QStringList keys;
    QHash<QString, QString> kind; // line / membrane / contact / beam
    QSet<int> elasticLineIds;     // 可张拉、可自定义安装长度的弹性索杆
};

Universe universeOf(const GuiModel& model) {
    Universe universe;
    for (const auto& element : model.elements()) {
        const QString key = elementKey(element.id);
        const QString kind = gt::model::isMembraneElement(element) ? QStringLiteral("membrane")
                             : gt::model::isLineElement(element)   ? QStringLiteral("line")
                                                                   : QStringLiteral("contact");
        universe.keys.push_back(key);
        universe.kind.insert(key, kind);
        if (kind == QStringLiteral("line") && element.analysisType == 1) {
            universe.elasticLineIds.insert(element.id);
        }
    }
    for (const auto& beam : model.beamElements()) {
        const QString key = beamKey(beam.id);
        universe.keys.push_back(key);
        universe.kind.insert(key, QStringLiteral("beam"));
    }
    return universe;
}

QStringList ordered(const Universe& universe, const QSet<QString>& keys) {
    QStringList result;
    result.reserve(keys.size());
    for (const QString& key : universe.keys) {
        if (keys.contains(key)) {
            result.push_back(key);
        }
    }
    return result;
}

QString stageLabel(int index, const QJsonObject& stage) {
    // 绘图窗口列表里初始状态是第 1 步，阶段 k 显示为第 k+1 步。
    return QCoreApplication::translate("CGCS", "阶段 %1「%2」（列表第 %3 步）")
        .arg(index + 1)
        .arg(stage.value(QStringLiteral("name")).toString())
        .arg(index + 2);
}

QSet<QString> initialInactive(const GuiModel& model, const QJsonObject& settings) {
    QSet<QString> inactive;
    // 与 ConstructionSimulationService 一致：没有显式列表的旧方案只把停用的梁视为未安装。
    if (!settings.contains(QStringLiteral("initialInactive"))) {
        for (const auto& beam : model.beamElements()) {
            if (!beam.enabled) {
                inactive.insert(beamKey(beam.id));
            }
        }
        return inactive;
    }
    for (const auto& value : settings.value(QStringLiteral("initialInactive")).toArray()) {
        inactive.insert(value.toString());
    }
    return inactive;
}

void applyActivation(const QJsonObject& stage, QSet<QString>* inactive) {
    for (const auto& value : stage.value(QStringLiteral("activation")).toArray()) {
        const QJsonObject operation = value.toObject();
        const QString key = operation.value(QStringLiteral("key")).toString();
        if (operation.value(QStringLiteral("active")).toBool()) {
            inactive->remove(key);
        } else {
            inactive->insert(key);
        }
    }
}

QSet<QString> inactiveBefore(const GuiModel& model, const QJsonObject& settings, int stageIndex) {
    QSet<QString> inactive = initialInactive(model, settings);
    const QJsonArray stages = settings.value(QStringLiteral("stages")).toArray();
    for (int index = 0; index < stageIndex && index < stages.size(); ++index) {
        applyActivation(stages[index].toObject(), &inactive);
    }
    return inactive;
}

std::optional<int> integerValue(const QJsonValue& value) {
    if (value.isDouble()) {
        const double number = value.toDouble();
        if (std::isfinite(number) && number == std::floor(number)) {
            return static_cast<int>(number);
        }
        return std::nullopt;
    }
    if (value.isString()) {
        bool ok = false;
        const int number = value.toString().trimmed().toInt(&ok);
        if (ok) {
            return number;
        }
    }
    return std::nullopt;
}

// 数值可写成数字或数字字符串（AI 偶尔会给字符串）。
std::optional<double> numberValue(const QJsonValue& value) {
    if (value.isDouble()) {
        return value.toDouble();
    }
    if (value.isString()) {
        bool ok = false;
        const double number = value.toString().trimmed().toDouble(&ok);
        if (ok) {
            return number;
        }
    }
    return std::nullopt;
}

double numberOr(const QJsonObject& object, const QString& key, double fallback, const QString& what) {
    if (!object.contains(key)) {
        return fallback;
    }
    const std::optional<double> number = numberValue(object.value(key));
    if (!number || !std::isfinite(*number)) {
        fail(QCoreApplication::translate("CGCS", "%1：%2 必须是有限数值。").arg(what, key));
    }
    return *number;
}

QJsonArray asArray(const QJsonValue& value) {
    if (value.isArray()) {
        return value.toArray();
    }
    if (value.isUndefined() || value.isNull()) {
        return {};
    }
    return QJsonArray{value};
}

QString joinLimited(const QStringList& items, int limit = 12) {
    QStringList shown = items.mid(0, limit);
    QString text = shown.join(QStringLiteral("、"));
    if (items.size() > limit) {
        text += QCoreApplication::translate("CGCS", " 等 %1 个").arg(items.size());
    }
    return text;
}

// ---------------------------------------------------------------- 构件选择器

struct SelectorContext {
    const GuiModel& model;
    const GuiModel& groupModel;
    const Universe& universe;
    // "remaining" 的含义：安装时 = 此刻未安装的构件，拆除时 = 此刻已安装的构件。
    QSet<QString> remaining;
    bool remainingAllowed = true;
};

QStringList groupNames(const GuiModel& model, int filter) {
    QStringList names;
    for (const auto& group : model.elementGroups()) {
        const bool beam = isBeamGroup(group);
        if ((filter == 1 && beam) || (filter == 2 && !beam)) {
            continue;
        }
        names.push_back(QStringLiteral("%1(#%2)").arg(group.name).arg(group.id));
    }
    return names;
}

// filter：0 任意分组，1 单元组，2 梁组。
void addGroups(const SelectorContext& context, const QJsonValue& value, int filter, QSet<QString>* out,
               const QString& what) {
    for (const auto& item : asArray(value)) {
        // 数字按分组编号匹配；字符串按名称匹配（忽略大小写），名称都不中时再当编号试一次。
        const std::optional<int> id = integerValue(item);
        const QString name = item.toString().trimmed();
        const auto collect = [&](bool byName) {
            std::vector<const gt::model::ItemGroup*> matches;
            for (const auto& group : context.groupModel.elementGroups()) {
                const bool beam = isBeamGroup(group);
                if ((filter == 1 && beam) || (filter == 2 && !beam)) {
                    continue;
                }
                if (byName ? group.name.trimmed().compare(name, Qt::CaseInsensitive) == 0 : (id && group.id == *id)) {
                    matches.push_back(&group);
                }
            }
            return matches;
        };
        std::vector<const gt::model::ItemGroup*> found = item.isString() ? collect(true) : collect(false);
        if (found.empty() && item.isString() && id) {
            found = collect(false);
        }
        if (found.empty()) {
            const QStringList available = groupNames(context.groupModel, filter);
            fail(QCoreApplication::translate("CGCS", "%1：找不到分组 %2。现有分组：%3。")
                     .arg(what,
                          item.isDouble() ? QStringLiteral("#%1").arg(item.toInt()) : name,
                          available.isEmpty() ? QStringLiteral("（模型中没有分组）") : joinLimited(available, 30)));
        }
        for (const auto* group : found) {
            const bool beam = isBeamGroup(*group);
            for (int memberId : group->memberIds) {
                const QString key = beam ? beamKey(memberId) : elementKey(memberId);
                if (context.universe.kind.contains(key)) {
                    out->insert(key);
                }
            }
        }
    }
}

QSet<QString> resolveSelector(const SelectorContext& context, const QJsonValue& value, const QString& what) {
    QSet<QString> out;
    if (value.isUndefined() || value.isNull()) {
        return out;
    }
    if (value.isString()) {
        const QString text = value.toString().trimmed();
        if (text == QStringLiteral("all")) {
            for (const QString& key : context.universe.keys) {
                out.insert(key);
            }
            return out;
        }
        if (text == QStringLiteral("remaining")) {
            if (!context.remainingAllowed) {
                fail(QCoreApplication::translate("CGCS", "%1：这里不能使用 remaining。").arg(what));
            }
            return context.remaining;
        }
        fail(QCoreApplication::translate("CGCS", "%1：构件选择应为对象、构件键数组、\"all\" 或 \"remaining\"，收到 \"%2\"。").arg(what, text));
    }
    QStringList missing;
    const auto requireKey = [&](const QString& key) {
        if (context.universe.kind.contains(key)) {
            out.insert(key);
        } else {
            missing.push_back(key);
        }
    };
    if (value.isArray()) {
        for (const auto& item : value.toArray()) {
            requireKey(item.toString().trimmed());
        }
    } else if (value.isObject()) {
        const QJsonObject object = value.toObject();
        static const QStringList kFields = {
            QStringLiteral("keys"),       QStringLiteral("elementIds"),    QStringLiteral("lineElementIds"),
            QStringLiteral("membraneElementIds"), QStringLiteral("beamIds"), QStringLiteral("beamElementIds"),
            QStringLiteral("groups"),     QStringLiteral("elementGroups"), QStringLiteral("beamGroups"),
            QStringLiteral("all"),        QStringLiteral("remaining"),     QStringLiteral("exclude")};
        for (const QString& field : object.keys()) {
            if (!kFields.contains(field)) {
                fail(QCoreApplication::translate("CGCS", "%1：构件选择含未知字段 %2；可用字段：%3。").arg(what, field, kFields.join(QStringLiteral(", "))));
            }
        }
        for (const auto& item : object.value(QStringLiteral("keys")).toArray()) {
            requireKey(item.toString().trimmed());
        }
        const auto addIds = [&](const QString& field, const QString& kind) {
            for (const auto& item : object.value(field).toArray()) {
                const std::optional<int> id = integerValue(item);
                if (!id) {
                    fail(QCoreApplication::translate("CGCS", "%1：%2 必须是整数数组。").arg(what, field));
                }
                const QString key = kind == QStringLiteral("beam") ? beamKey(*id) : elementKey(*id);
                if (!context.universe.kind.contains(key)) {
                    missing.push_back(key);
                    continue;
                }
                if (!kind.isEmpty() && kind != QStringLiteral("beam") && context.universe.kind.value(key) != kind) {
                    fail(QCoreApplication::translate("CGCS", "%1：%2 中的单元 %3 不是%4。")
                             .arg(what, field)
                             .arg(*id)
                             .arg(kind == QStringLiteral("line") ? QStringLiteral("索杆单元") : QStringLiteral("膜单元")));
                }
                out.insert(key);
            }
        };
        addIds(QStringLiteral("elementIds"), QString());
        addIds(QStringLiteral("lineElementIds"), QStringLiteral("line"));
        addIds(QStringLiteral("membraneElementIds"), QStringLiteral("membrane"));
        addIds(QStringLiteral("beamIds"), QStringLiteral("beam"));
        addIds(QStringLiteral("beamElementIds"), QStringLiteral("beam"));
        addGroups(context, object.value(QStringLiteral("groups")), 0, &out, what);
        addGroups(context, object.value(QStringLiteral("elementGroups")), 1, &out, what);
        addGroups(context, object.value(QStringLiteral("beamGroups")), 2, &out, what);
        if (object.value(QStringLiteral("all")).toBool()) {
            for (const QString& key : context.universe.keys) {
                out.insert(key);
            }
        }
        if (object.value(QStringLiteral("remaining")).toBool()) {
            if (!context.remainingAllowed) {
                fail(QCoreApplication::translate("CGCS", "%1：这里不能使用 remaining。").arg(what));
            }
            out.unite(context.remaining);
        }
        if (object.contains(QStringLiteral("exclude"))) {
            SelectorContext excludeContext = context;
            out.subtract(resolveSelector(excludeContext, object.value(QStringLiteral("exclude")), what));
        }
    } else {
        fail(QCoreApplication::translate("CGCS", "%1：构件选择格式无效。").arg(what));
    }
    if (!missing.isEmpty()) {
        fail(QCoreApplication::translate("CGCS", "%1：施工基准模型中没有这些构件：%2。").arg(what, joinLimited(missing)));
    }
    return out;
}

// ---------------------------------------------------------------- 阶段内容

const QStringList& installModes() {
    static const QStringList modes = {QStringLiteral("preserve"), QStringLiteral("stress_free"),
                                      QStringLiteral("custom_length")};
    return modes;
}

const QStringList& tensionModes() {
    static const QStringList modes = {QStringLiteral("rest_length"), QStringLiteral("length_delta"),
                                      QStringLiteral("initial_strain")};
    return modes;
}

int resolveStageIndex(const QJsonArray& stages, const QJsonValue& reference) {
    if (const std::optional<int> number = integerValue(reference); number && reference.isDouble()) {
        if (*number < 1 || *number > stages.size()) {
            fail(QCoreApplication::translate("CGCS", "阶段编号 %1 超出范围（现有 %2 个阶段，编号从 1 开始，不含初始状态）。").arg(*number).arg(stages.size()));
        }
        return *number - 1;
    }
    const QString name = reference.toString().trimmed();
    if (name.isEmpty()) {
        fail(QStringLiteral("需要用 stage 指定阶段：阶段编号（从 1 开始，不含初始状态）或阶段名称。"));
    }
    int found = -1;
    for (int index = 0; index < stages.size(); ++index) {
        if (stages[index].toObject().value(QStringLiteral("name")).toString().trimmed() == name) {
            if (found >= 0) {
                fail(QCoreApplication::translate("CGCS", "有多个阶段叫「%1」，请改用阶段编号。").arg(name));
            }
            found = index;
        }
    }
    if (found < 0) {
        if (const std::optional<int> number = integerValue(reference)) {
            return resolveStageIndex(stages, QJsonValue(*number));
        }
        fail(QCoreApplication::translate("CGCS", "找不到名为「%1」的阶段。").arg(name));
    }
    return found;
}

int resolveLoadGroup(const GuiModel& model, const QJsonValue& reference, const QString& what) {
    if (reference.isDouble()) {
        const int id = reference.toInt();
        if (model.findLoadGroup(id) == nullptr) {
            fail(QCoreApplication::translate("CGCS", "%1：荷载组 #%2 不存在。").arg(what).arg(id));
        }
        return id;
    }
    const QString name = reference.toString().trimmed();
    for (const auto& group : model.loadGroups()) {
        if (group.name.trimmed().compare(name, Qt::CaseInsensitive) == 0) {
            return group.id;
        }
    }
    QStringList names;
    for (const auto& group : model.loadGroups()) {
        names.push_back(QStringLiteral("%1(#%2)").arg(group.name).arg(group.id));
    }
    fail(QCoreApplication::translate("CGCS", "%1：找不到荷载组「%2」。现有荷载组：%3。")
             .arg(what, name, names.isEmpty() ? QStringLiteral("（无）") : names.join(QStringLiteral("、"))));
}

// spec 中的荷载：在“该阶段之前的荷载状态”上替换荷载组系数/自重开关，APP 局部荷载保留。
QJsonObject buildLoads(const GuiModel& model, const QJsonObject& settingsBefore, int stageIndex,
                       const QJsonValue& spec, const QString& what) {
    if (!spec.isObject()) {
        fail(QCoreApplication::translate("CGCS", "%1：loads 应为对象 {groupFactors:[{group,factor}], considerSelfWeight}，或字符串 \"inherit\"。").arg(what));
    }
    const QJsonObject object = spec.toObject();
    QJsonObject state;
    try {
        state = stageIndex < 0 ? ConstructionStageLoads::initialState(model, settingsBefore)
                               : ConstructionStageLoads::stateBeforeStage(model, settingsBefore, stageIndex);
    } catch (const std::exception& error) {
        fail(QStringLiteral("%1：%2").arg(what, QString::fromUtf8(error.what())));
    }
    if (object.contains(QStringLiteral("groupFactors"))) {
        QJsonArray groups;
        for (const auto& value : object.value(QStringLiteral("groupFactors")).toArray()) {
            const QJsonObject item = value.toObject();
            const QJsonValue reference = item.contains(QStringLiteral("group")) ? item.value(QStringLiteral("group"))
                                         : item.contains(QStringLiteral("groupId")) ? item.value(QStringLiteral("groupId"))
                                                                                     : item.value(QStringLiteral("groupName"));
            groups.append(QJsonObject{{QStringLiteral("groupId"), resolveLoadGroup(model, reference, what)},
                                      {QStringLiteral("factor"), numberOr(item, QStringLiteral("factor"), 1.0, what)}});
        }
        state[QStringLiteral("groupFactors")] = groups;
    }
    if (object.contains(QStringLiteral("considerSelfWeight"))) {
        state[QStringLiteral("considerSelfWeight")] = object.value(QStringLiteral("considerSelfWeight")).toBool();
    }
    try {
        return ConstructionStageLoads::normalizedState(model, state);
    } catch (const std::exception& error) {
        fail(QStringLiteral("%1：%2").arg(what, QString::fromUtf8(error.what())));
    }
}

// 按 spec 写入（或改写）一个阶段。stages 中 index 之前的阶段决定此刻的安装状态。
QJsonObject buildStage(const GuiModel& model, const GuiModel& groupModel, const Universe& universe, const QJsonObject& settings, int index,
                       QJsonObject stage, const QJsonObject& spec, QStringList* notes) {
    static const QStringList kFields = {
        QStringLiteral("op"),          QStringLiteral("stage"),          QStringLiteral("position"),
        QStringLiteral("name"),        QStringLiteral("install"),        QStringLiteral("remove"),
        QStringLiteral("installMode"), QStringLiteral("installLengthDelta"), QStringLiteral("tension"),
        QStringLiteral("lift"),        QStringLiteral("loads"),          QStringLiteral("substeps")};
    for (const QString& field : spec.keys()) {
        if (!kFields.contains(field)) {
            fail(QCoreApplication::translate("CGCS", "阶段设置含未知字段 %1；可用字段：%2。").arg(field, kFields.join(QStringLiteral(", "))));
        }
    }
    if (spec.contains(QStringLiteral("name"))) {
        stage[QStringLiteral("name")] = spec.value(QStringLiteral("name")).toString().trimmed();
    }
    if (stage.value(QStringLiteral("name")).toString().isEmpty()) {
        stage[QStringLiteral("name")] = QCoreApplication::translate("CGCS", "阶段 %1").arg(index + 1);
    }
    const QString what = stageLabel(index, stage);
    if (spec.contains(QStringLiteral("substeps"))) {
        const std::optional<int> substeps = integerValue(spec.value(QStringLiteral("substeps")));
        if (!substeps || *substeps < 1 || *substeps > 10000) {
            fail(QCoreApplication::translate("CGCS", "%1：substeps 必须是 1–10000 的整数。").arg(what));
        }
        stage[QStringLiteral("substeps")] = *substeps;
    }

    const QSet<QString> inactive = inactiveBefore(model, settings, index);
    QSet<QString> installed;
    for (const QString& key : universe.keys) {
        if (!inactive.contains(key)) {
            installed.insert(key);
        }
    }
    QJsonArray previous = stage.value(QStringLiteral("activation")).toArray();
    QJsonArray activation;
    const bool replaceInstall = spec.contains(QStringLiteral("install"));
    const bool replaceRemove = spec.contains(QStringLiteral("remove"));
    const bool changeMode = spec.contains(QStringLiteral("installMode")) || spec.contains(QStringLiteral("installLengthDelta"));

    QString mode = spec.value(QStringLiteral("installMode")).toString(QStringLiteral("preserve")).trimmed();
    if (!installModes().contains(mode)) {
        fail(QCoreApplication::translate("CGCS", "%1：installMode 必须为 %2。").arg(what, installModes().join(QStringLiteral("|"))));
    }
    const bool customLength = mode == QStringLiteral("custom_length");
    const double lengthDelta = numberOr(spec, QStringLiteral("installLengthDelta"), 0.0, what);
    if (customLength && !spec.contains(QStringLiteral("installLengthDelta"))) {
        fail(QCoreApplication::translate("CGCS", "%1：installMode=custom_length 需要 installLengthDelta（相对无应力安装长度的增量，m）。").arg(what));
    }
    if (!std::isfinite(lengthDelta)) {
        fail(QCoreApplication::translate("CGCS", "%1：installLengthDelta 必须是有限数。").arg(what));
    }
    const auto installOperation = [&](const QString& key) {
        QJsonObject operation{{QStringLiteral("key"), key}, {QStringLiteral("active"), true},
                              {QStringLiteral("installation"), mode}};
        if (customLength) {
            const int id = key.section(QLatin1Char(':'), 1).toInt();
            if (!key.startsWith(QStringLiteral("element:")) || !universe.elasticLineIds.contains(id)) {
                fail(QCoreApplication::translate("CGCS", "%1：自定义安装长度只适用于弹性索杆，%2 不是。").arg(what, key));
            }
            operation[QStringLiteral("installationLengthDelta")] = lengthDelta;
        }
        return operation;
    };

    QSet<QString> installKeys;
    if (replaceInstall) {
        SelectorContext context{model, groupModel, universe, inactive, true};
        const QSet<QString> requested = resolveSelector(context, spec.value(QStringLiteral("install")), what + QStringLiteral(" 安装"));
        QSet<QString> skipped = requested;
        skipped.intersect(installed);
        installKeys = requested;
        installKeys.subtract(installed);
        if (!skipped.isEmpty()) {
            notes->push_back(QCoreApplication::translate("CGCS", "%1：%2 个构件此时已安装，未重复安装（%3）。")
                                 .arg(what)
                                 .arg(skipped.size())
                                 .arg(joinLimited(ordered(universe, skipped), 8)));
        }
        if (installKeys.isEmpty() && !requested.isEmpty()) {
            notes->push_back(QCoreApplication::translate("CGCS", "%1：所选构件都已安装，本阶段没有安装操作。").arg(what));
        }
    }
    QSet<QString> removeKeys;
    if (replaceRemove) {
        SelectorContext context{model, groupModel, universe, installed, true};
        const QSet<QString> requested = resolveSelector(context, spec.value(QStringLiteral("remove")), what + QStringLiteral(" 拆除"));
        QSet<QString> skipped = requested;
        skipped.intersect(inactive);
        removeKeys = requested;
        removeKeys.subtract(inactive);
        if (!skipped.isEmpty()) {
            notes->push_back(QCoreApplication::translate("CGCS", "%1：%2 个构件此时尚未安装，未做拆除（%3）。")
                                 .arg(what)
                                 .arg(skipped.size())
                                 .arg(joinLimited(ordered(universe, skipped), 8)));
        }
    }
    QSet<QString> overlap = installKeys;
    overlap.intersect(removeKeys);
    if (!overlap.isEmpty()) {
        fail(QCoreApplication::translate("CGCS", "%1：同一阶段不能既安装又拆除 %2。").arg(what, joinLimited(ordered(universe, overlap))));
    }
    for (const auto& value : previous) {
        const QJsonObject operation = value.toObject();
        const bool active = operation.value(QStringLiteral("active")).toBool();
        if (active && replaceInstall) continue;
        if (!active && replaceRemove) continue;
        if (active && changeMode && !replaceInstall) {
            activation.append(installOperation(operation.value(QStringLiteral("key")).toString()));
            continue;
        }
        activation.append(operation);
    }
    for (const QString& key : ordered(universe, installKeys)) {
        activation.append(installOperation(key));
    }
    for (const QString& key : ordered(universe, removeKeys)) {
        activation.append(QJsonObject{{QStringLiteral("key"), key}, {QStringLiteral("active"), false},
                                      {QStringLiteral("installation"), QStringLiteral("preserve")}});
    }
    stage[QStringLiteral("activation")] = activation;

    // 本阶段安装/拆除生效后的已安装集合：张拉只能作用于它。
    QSet<QString> after = inactive;
    applyActivation(stage, &after);

    if (spec.contains(QStringLiteral("tension"))) {
        QJsonArray changes;
        QSet<int> seen;
        for (const auto& value : asArray(spec.value(QStringLiteral("tension")))) {
            if (!value.isObject()) {
                fail(QCoreApplication::translate("CGCS", "%1：tension 的每一项应为对象 {members|lineElementIds, mode, value}。").arg(what));
            }
            QJsonObject item = value.toObject();
            const QString tensionMode = item.value(QStringLiteral("mode")).toString().trimmed();
            if (!tensionModes().contains(tensionMode)) {
                fail(QCoreApplication::translate("CGCS", "%1：张拉 mode 必须为 %2。").arg(what, tensionModes().join(QStringLiteral("|"))));
            }
            if (!item.contains(QStringLiteral("value"))) {
                fail(QCoreApplication::translate("CGCS", "%1：张拉需要 value。").arg(what));
            }
            const double amount = numberOr(item, QStringLiteral("value"), 0.0, what + QStringLiteral(" 张拉"));
            if (tensionMode == QStringLiteral("initial_strain") && amount <= -1.0) {
                fail(QCoreApplication::translate("CGCS", "%1：初应变必须大于 -1。").arg(what));
            }
            if (tensionMode == QStringLiteral("rest_length") && amount <= 0.0) {
                fail(QCoreApplication::translate("CGCS", "%1：目标原长必须大于零。").arg(what));
            }
            QJsonValue selector;
            if (item.contains(QStringLiteral("members"))) {
                selector = item.value(QStringLiteral("members"));
            } else {
                item.remove(QStringLiteral("mode"));
                item.remove(QStringLiteral("value"));
                selector = item;
            }
            SelectorContext context{model, groupModel, universe, {}, false};
            const QSet<QString> members = resolveSelector(context, selector, what + QStringLiteral(" 张拉"));
            if (members.isEmpty()) {
                fail(QCoreApplication::translate("CGCS", "%1：张拉没有选中任何构件。").arg(what));
            }
            QStringList invalid;
            QStringList uninstalled;
            for (const QString& key : ordered(universe, members)) {
                const int id = key.section(QLatin1Char(':'), 1).toInt();
                if (!key.startsWith(QStringLiteral("element:")) || !universe.elasticLineIds.contains(id)) {
                    invalid.push_back(key);
                    continue;
                }
                if (after.contains(key)) {
                    uninstalled.push_back(key);
                    continue;
                }
                if (seen.contains(id)) {
                    fail(QCoreApplication::translate("CGCS", "%1：索杆 %2 在本阶段重复张拉。").arg(what).arg(id));
                }
                seen.insert(id);
                changes.append(QJsonObject{{QStringLiteral("elementId"), id},
                                           {QStringLiteral("mode"), tensionMode},
                                           {QStringLiteral("value"), amount}});
            }
            if (!invalid.isEmpty()) {
                fail(QCoreApplication::translate("CGCS", "%1：张拉只适用于弹性索杆（analysisType=1），这些不是：%2。").arg(what, joinLimited(invalid)));
            }
            if (!uninstalled.isEmpty()) {
                fail(QCoreApplication::translate("CGCS", "%1：这些索杆在本阶段结束时未安装，不能张拉：%2。").arg(what, joinLimited(uninstalled)));
            }
        }
        stage[QStringLiteral("lineChanges")] = changes;
    }

    if (spec.contains(QStringLiteral("lift"))) {
        QJsonArray lifts;
        QSet<int> seen;
        for (const auto& value : asArray(spec.value(QStringLiteral("lift")))) {
            const QJsonObject item = value.toObject();
            QJsonArray ids = item.value(QStringLiteral("constraintIds")).toArray();
            if (item.contains(QStringLiteral("constraintId"))) {
                ids.append(item.value(QStringLiteral("constraintId")));
            }
            if (ids.isEmpty()) {
                fail(QCoreApplication::translate("CGCS", "%1：提升需要 constraintIds（支座编号）。").arg(what));
            }
            for (const auto& idValue : ids) {
                const std::optional<int> id = integerValue(idValue);
                const gt::model::Constraint* constraint = id ? model.findConstraint(*id) : nullptr;
                if (constraint == nullptr || !isSupport(*constraint)) {
                    fail(QCoreApplication::translate("CGCS", "%1：支座 %2 不存在。").arg(what, idValue.toVariant().toString()));
                }
                if (seen.contains(*id)) {
                    fail(QCoreApplication::translate("CGCS", "%1：支座 %2 在本阶段重复设置。").arg(what).arg(*id));
                }
                seen.insert(*id);
                QJsonObject lift{{QStringLiteral("constraintId"), *id}};
                const QString axes[] = {QStringLiteral("dx"), QStringLiteral("dy"), QStringLiteral("dz")};
                for (int axis = 0; axis < 3; ++axis) {
                    const double increment = numberOr(item, axes[axis], 0.0, what + QStringLiteral(" 提升"));
                    if (increment != 0.0 && !constraint->fixedTranslations[static_cast<std::size_t>(axis)]) {
                        fail(QCoreApplication::translate("CGCS", "%1：支座 %2 的 %3 方向未约束，不能提升。").arg(what).arg(*id).arg(axes[axis]));
                    }
                    lift[axes[axis]] = increment;
                }
                lifts.append(lift);
            }
        }
        stage[QStringLiteral("supportChanges")] = lifts;
    }

    if (spec.contains(QStringLiteral("loads"))) {
        const QJsonValue loads = spec.value(QStringLiteral("loads"));
        if (loads.isString() && loads.toString().trimmed() == QStringLiteral("inherit")) {
            stage.remove(QStringLiteral("loads"));
        } else {
            stage[QStringLiteral("loads")] = buildLoads(model, settings, index, loads, what);
        }
    }
    return stage;
}

QJsonObject newStage() {
    return {{QStringLiteral("id"), QUuid::createUuid().toString(QUuid::WithoutBraces)},
            {QStringLiteral("name"), QString()},
            {QStringLiteral("substeps"), 10},
            {QStringLiteral("activation"), QJsonArray()},
            {QStringLiteral("lineChanges"), QJsonArray()},
            {QStringLiteral("supportChanges"), QJsonArray()}};
}

QString validateImpl(const GuiModel& model, const QJsonObject& settings) {
    const Universe universe = universeOf(model);
    if (settings.contains(QStringLiteral("initialInactive"))) {
        if (!settings.value(QStringLiteral("initialInactive")).isArray()) {
            fail(QStringLiteral("initialInactive 必须为数组。"));
        }
        for (const auto& value : settings.value(QStringLiteral("initialInactive")).toArray()) {
            if (!universe.kind.contains(value.toString())) {
                fail(QCoreApplication::translate("CGCS", "初始状态：施工构件 %1 不存在。").arg(value.toString()));
            }
        }
    }
    if (settings.contains(QStringLiteral("initialLoads"))) {
        try {
            ConstructionStageLoads::initialState(model, settings);
        } catch (const std::exception& error) {
            fail(QCoreApplication::translate("CGCS", "初始荷载：%1").arg(QString::fromUtf8(error.what())));
        }
    }
    QSet<QString> inactive = initialInactive(model, settings);
    const QJsonArray stages = settings.value(QStringLiteral("stages")).toArray();
    for (int index = 0; index < stages.size(); ++index) {
        if (!stages[index].isObject()) {
            fail(QCoreApplication::translate("CGCS", "阶段 %1 不是对象。").arg(index + 1));
        }
        const QJsonObject stage = stages[index].toObject();
        const QString what = stageLabel(index, stage);
        QSet<QString> changed;
        for (const auto& value : stage.value(QStringLiteral("activation")).toArray()) {
            const QJsonObject operation = value.toObject();
            const QString key = operation.value(QStringLiteral("key")).toString();
            if (!universe.kind.contains(key)) {
                fail(QCoreApplication::translate("CGCS", "%1：施工构件 %2 不存在。").arg(what, key));
            }
            if (changed.contains(key)) {
                fail(QCoreApplication::translate("CGCS", "%1：同一阶段重复设置构件 %2。").arg(what, key));
            }
            changed.insert(key);
            const bool active = operation.value(QStringLiteral("active")).toBool();
            if (active && !inactive.contains(key)) {
                fail(QCoreApplication::translate("CGCS", "%1：构件 %2 此时已安装，不能重复安装。").arg(what, key));
            }
            if (!active && inactive.contains(key)) {
                fail(QCoreApplication::translate("CGCS", "%1：构件 %2 此时尚未安装或已拆除，不能拆除。").arg(what, key));
            }
            const QString installation = operation.value(QStringLiteral("installation")).toString(QStringLiteral("preserve"));
            if (!installModes().contains(installation)) {
                fail(QCoreApplication::translate("CGCS", "%1：构件 %2 的安装方式 %3 无效。").arg(what, key, installation));
            }
            if (active && installation == QStringLiteral("custom_length")) {
                const int id = key.section(QLatin1Char(':'), 1).toInt();
                if (!key.startsWith(QStringLiteral("element:")) || !universe.elasticLineIds.contains(id)) {
                    fail(QCoreApplication::translate("CGCS", "%1：自定义安装长度只适用于弹性索杆，%2 不是。").arg(what, key));
                }
            }
            if (active) {
                inactive.remove(key);
            } else {
                inactive.insert(key);
            }
        }
        QSet<int> lines;
        for (const auto& value : stage.value(QStringLiteral("lineChanges")).toArray()) {
            const QJsonObject change = value.toObject();
            const int id = change.value(QStringLiteral("elementId")).toInt();
            if (!universe.elasticLineIds.contains(id) || inactive.contains(elementKey(id))) {
                fail(QCoreApplication::translate("CGCS", "%1：张拉只适用于本阶段已安装的弹性索杆（构件 %2）。").arg(what).arg(id));
            }
            if (lines.contains(id)) {
                fail(QCoreApplication::translate("CGCS", "%1：同一阶段重复张拉索杆 %2。").arg(what).arg(id));
            }
            lines.insert(id);
            const QString mode = change.value(QStringLiteral("mode")).toString();
            if (!tensionModes().contains(mode)) {
                fail(QCoreApplication::translate("CGCS", "%1：张拉方式 %2 无效。").arg(what, mode));
            }
            const double amount = change.value(QStringLiteral("value")).toDouble();
            if (!std::isfinite(amount) || (mode == QStringLiteral("initial_strain") && amount <= -1.0)
                || (mode == QStringLiteral("rest_length") && amount <= 0.0)) {
                fail(QCoreApplication::translate("CGCS", "%1：索杆 %2 的张拉数值无效。").arg(what).arg(id));
            }
        }
        QSet<int> supports;
        for (const auto& value : stage.value(QStringLiteral("supportChanges")).toArray()) {
            const QJsonObject change = value.toObject();
            const int id = change.value(QStringLiteral("constraintId")).toInt();
            const gt::model::Constraint* constraint = model.findConstraint(id);
            if (constraint == nullptr || !isSupport(*constraint)) {
                fail(QCoreApplication::translate("CGCS", "%1：支座 %2 不存在。").arg(what).arg(id));
            }
            if (supports.contains(id)) {
                fail(QCoreApplication::translate("CGCS", "%1：同一阶段重复调整支座 %2。").arg(what).arg(id));
            }
            supports.insert(id);
            const QString axes[] = {QStringLiteral("dx"), QStringLiteral("dy"), QStringLiteral("dz")};
            for (int axis = 0; axis < 3; ++axis) {
                const double increment = change.value(axes[axis]).toDouble(0.0);
                if (increment != 0.0 && !constraint->fixedTranslations[static_cast<std::size_t>(axis)]) {
                    fail(QCoreApplication::translate("CGCS", "%1：支座 %2 的 %3 方向未约束，不能提升。").arg(what).arg(id).arg(axes[axis]));
                }
            }
        }
        if (stage.contains(QStringLiteral("substeps"))) {
            const std::optional<int> substeps = integerValue(stage.value(QStringLiteral("substeps")));
            if (!substeps || *substeps < 1) {
                fail(QCoreApplication::translate("CGCS", "%1：substeps 必须是正整数。").arg(what));
            }
        }
        if (stage.contains(QStringLiteral("loads"))) {
            try {
                ConstructionStageLoads::normalizedState(model, stage.value(QStringLiteral("loads")).toObject());
            } catch (const std::exception& error) {
                fail(QStringLiteral("%1：%2").arg(what, QString::fromUtf8(error.what())));
            }
        }
    }
    try {
        // 荷载状态逐阶段继承时同一定义不能改类型/目标，借用现有检查。
        ConstructionStageLoads::stateBeforeStage(model, settings, static_cast<int>(stages.size()));
    } catch (const std::exception& error) {
        fail(QCoreApplication::translate("CGCS", "阶段荷载：%1").arg(QString::fromUtf8(error.what())));
    }
    return {};
}

// ---------------------------------------------------------------- 摘要

QJsonObject memberSummary(const GuiModel& model, const Universe& universe, const QSet<QString>& keys,
                          int maxKeys = 40) {
    QJsonObject summary;
    QHash<QString, int> counts;
    for (const QString& key : keys) {
        ++counts[universe.kind.value(key)];
    }
    summary.insert(QStringLiteral("count"), keys.size());
    for (auto it = counts.cbegin(); it != counts.cend(); ++it) {
        summary.insert(it.key(), it.value());
    }
    if (keys.isEmpty()) {
        return summary;
    }
    // 完整包含的分组：AI 用分组名向用户复述比罗列编号清楚。
    QJsonArray groups;
    QSet<QString> covered;
    for (const auto& group : model.elementGroups()) {
        const bool beam = isBeamGroup(group);
        QSet<QString> members;
        for (int id : group.memberIds) {
            const QString key = beam ? beamKey(id) : elementKey(id);
            if (universe.kind.contains(key)) {
                members.insert(key);
            }
        }
        if (members.isEmpty() || !keys.contains(members)) {
            continue;
        }
        groups.append(QJsonObject{{QStringLiteral("id"), group.id},
                                  {QStringLiteral("name"), group.name},
                                  {QStringLiteral("type"), beam ? QStringLiteral("beam") : QStringLiteral("element")},
                                  {QStringLiteral("count"), members.size()}});
        covered.unite(members);
    }
    if (!groups.isEmpty()) {
        summary.insert(QStringLiteral("fullGroups"), groups);
        summary.insert(QStringLiteral("notInListedGroups"), keys.size() - static_cast<int>((covered & keys).size()));
    }
    const QStringList list = ordered(universe, keys);
    QJsonArray shown;
    for (int index = 0; index < list.size() && index < maxKeys; ++index) {
        shown.append(list[index]);
    }
    summary.insert(QStringLiteral("keys"), shown);
    if (list.size() > maxKeys) {
        summary.insert(QStringLiteral("keysTruncated"), true);
    }
    return summary;
}

} // namespace

QJsonObject ConstructionPlanEditor::defaultSettings(const GuiModel& baseline) {
    QJsonArray inactive;
    for (const auto& element : baseline.elements()) {
        inactive.append(elementKey(element.id));
    }
    for (const auto& beam : baseline.beamElements()) {
        inactive.append(beamKey(beam.id));
    }
    return {{QStringLiteral("name"), QStringLiteral("施工过程")},
            {QStringLiteral("initialInactive"), inactive},
            {QStringLiteral("considerSelfWeight"), false},
            {QStringLiteral("initialLoads"),
             QJsonObject{{QStringLiteral("groupFactors"), QJsonArray()},
                         {QStringLiteral("considerSelfWeight"), false},
                         {QStringLiteral("customLoads"), QJsonArray()}}},
            {QStringLiteral("solver"),
             QJsonObject{{QStringLiteral("maxIterations"), 1000},
                         {QStringLiteral("residualTolerance"), 1e-6},
                         {QStringLiteral("autoResidualTolerance"), true}}},
            {QStringLiteral("stages"), QJsonArray()}};
}

ConstructionPlanEditResult ConstructionPlanEditor::apply(const GuiModel& baseline, const QJsonObject& settings,
                                                         const QJsonArray& operations, const GuiModel* groupSource) {
    const GuiModel& groups = groupSource != nullptr ? *groupSource : baseline;
    ConstructionPlanEditResult result;
    QJsonObject plan = settings.isEmpty() ? defaultSettings(baseline) : settings;
    const Universe universe = universeOf(baseline);
    try {
        if (operations.isEmpty()) {
            fail(QStringLiteral("operations 不能为空。"));
        }
        for (int opIndex = 0; opIndex < operations.size(); ++opIndex) {
            if (!operations[opIndex].isObject()) {
                fail(QCoreApplication::translate("CGCS", "第 %1 个操作不是对象。").arg(opIndex + 1));
            }
            const QJsonObject operation = operations[opIndex].toObject();
            const QString op = operation.value(QStringLiteral("op")).toString().trimmed();
            QJsonArray stages = plan.value(QStringLiteral("stages")).toArray();
            if (op == QStringLiteral("set_initial")) {
                const QString mode = operation.value(QStringLiteral("mode")).toString(QStringLiteral("replace"));
                QSet<QString> inactive = initialInactive(baseline, plan);
                SelectorContext context{baseline, groups, universe, {}, false};
                const QSet<QString> members =
                    resolveSelector(context, operation.value(QStringLiteral("installed")), QStringLiteral("初始状态"));
                if (mode == QStringLiteral("replace")) {
                    inactive.clear();
                    for (const QString& key : universe.keys) {
                        if (!members.contains(key)) {
                            inactive.insert(key);
                        }
                    }
                } else if (mode == QStringLiteral("add")) {
                    inactive.subtract(members);
                } else if (mode == QStringLiteral("remove")) {
                    inactive.unite(members);
                } else {
                    fail(QStringLiteral("set_initial 的 mode 必须为 replace|add|remove。"));
                }
                plan[QStringLiteral("initialInactive")] = QJsonArray::fromStringList(ordered(universe, inactive));
                result.focusStage = -1;
            } else if (op == QStringLiteral("set_initial_loads")) {
                plan[QStringLiteral("initialLoads")] =
                    buildLoads(baseline, plan, -1, operation.value(QStringLiteral("loads")), QStringLiteral("初始荷载"));
                result.focusStage = -1;
            } else if (op == QStringLiteral("add_stage")) {
                int position = static_cast<int>(stages.size());
                if (operation.contains(QStringLiteral("position"))) {
                    const std::optional<int> requested = integerValue(operation.value(QStringLiteral("position")));
                    if (!requested || *requested < 1 || *requested > stages.size() + 1) {
                        fail(QCoreApplication::translate("CGCS", "add_stage 的 position 必须在 1–%1 之间（插入后的阶段编号）。").arg(stages.size() + 1));
                    }
                    position = *requested - 1;
                }
                // 插入位置之后的阶段先移走：新阶段只看它之前的安装状态。
                QJsonObject before = plan;
                QJsonArray head;
                for (int index = 0; index < position; ++index) {
                    head.append(stages[index]);
                }
                before[QStringLiteral("stages")] = head;
                const QJsonObject stage = buildStage(baseline, groups, universe, before, position, newStage(), operation, &result.notes);
                stages.insert(position, stage);
                plan[QStringLiteral("stages")] = stages;
                result.focusStage = position;
            } else if (op == QStringLiteral("update_stage")) {
                const int index = resolveStageIndex(stages, operation.value(QStringLiteral("stage")));
                stages[index] = buildStage(baseline, groups, universe, plan, index, stages[index].toObject(), operation, &result.notes);
                plan[QStringLiteral("stages")] = stages;
                result.focusStage = index;
            } else if (op == QStringLiteral("delete_stage")) {
                const int index = resolveStageIndex(stages, operation.value(QStringLiteral("stage")));
                stages.removeAt(index);
                plan[QStringLiteral("stages")] = stages;
                result.focusStage = std::min(index, static_cast<int>(stages.size()) - 1);
            } else if (op == QStringLiteral("move_stage")) {
                const int index = resolveStageIndex(stages, operation.value(QStringLiteral("stage")));
                const std::optional<int> to = integerValue(operation.value(QStringLiteral("to")));
                if (!to || *to < 1 || *to > stages.size()) {
                    fail(QCoreApplication::translate("CGCS", "move_stage 的 to 必须在 1–%1 之间。").arg(stages.size()));
                }
                const QJsonValue moved = stages[index];
                stages.removeAt(index);
                stages.insert(*to - 1, moved);
                plan[QStringLiteral("stages")] = stages;
                result.focusStage = *to - 1;
            } else if (op == QStringLiteral("clear_stages")) {
                plan[QStringLiteral("stages")] = QJsonArray();
                result.focusStage = -1;
            } else if (op == QStringLiteral("set_name")) {
                const QString name = operation.value(QStringLiteral("name")).toString().trimmed();
                if (name.isEmpty()) {
                    fail(QStringLiteral("set_name 需要非空的 name。"));
                }
                plan[QStringLiteral("name")] = name;
            } else {
                fail(QStringLiteral("未知操作 op=\"%1\"；可用：set_initial, set_initial_loads, add_stage, update_stage, "
                                    "delete_stage, move_stage, clear_stages, set_name。")
                         .arg(op));
            }
        }
        const QString problem = validateImpl(baseline, plan);
        if (!problem.isEmpty()) {
            fail(problem);
        }
    } catch (const PlanError& error) {
        result.error = error.message;
        return result;
    }
    result.ok = true;
    result.settings = plan;
    return result;
}

QString ConstructionPlanEditor::validate(const GuiModel& baseline, const QJsonObject& settings) {
    try {
        return validateImpl(baseline, settings);
    } catch (const PlanError& error) {
        return error.message;
    }
}

QJsonObject ConstructionPlanEditor::summarize(const GuiModel& baseline, const QJsonObject& settings,
                                              const GuiModel* groupSource) {
    const GuiModel& groups = groupSource != nullptr ? *groupSource : baseline;
    const Universe universe = universeOf(baseline);
    QJsonObject summary;
    summary.insert(QStringLiteral("name"), settings.value(QStringLiteral("name")).toString(QStringLiteral("施工过程")));
    QHash<QString, int> totals;
    for (const QString& key : universe.keys) {
        ++totals[universe.kind.value(key)];
    }
    QJsonObject members{{QStringLiteral("total"), universe.keys.size()}};
    for (auto it = totals.cbegin(); it != totals.cend(); ++it) {
        members.insert(it.key(), it.value());
    }
    summary.insert(QStringLiteral("members"), members);

    QSet<QString> inactive = initialInactive(baseline, settings);
    QSet<QString> installed;
    for (const QString& key : universe.keys) {
        if (!inactive.contains(key)) {
            installed.insert(key);
        }
    }
    QJsonObject initial{{QStringLiteral("installed"), memberSummary(groups, universe, installed)}};
    if (settings.contains(QStringLiteral("initialLoads"))) {
        initial.insert(QStringLiteral("loads"), settings.value(QStringLiteral("initialLoads")));
    }
    summary.insert(QStringLiteral("initialState"), initial);

    QJsonArray stagesOut;
    const QJsonArray stages = settings.value(QStringLiteral("stages")).toArray();
    for (int index = 0; index < stages.size(); ++index) {
        const QJsonObject stage = stages[index].toObject();
        QSet<QString> install;
        QSet<QString> remove;
        QJsonObject modes;
        for (const auto& value : stage.value(QStringLiteral("activation")).toArray()) {
            const QJsonObject operation = value.toObject();
            const QString key = operation.value(QStringLiteral("key")).toString();
            if (operation.value(QStringLiteral("active")).toBool()) {
                install.insert(key);
                const QString mode = operation.value(QStringLiteral("installation")).toString(QStringLiteral("preserve"));
                modes.insert(mode, modes.value(mode).toInt() + 1);
            } else {
                remove.insert(key);
            }
        }
        QJsonObject out{{QStringLiteral("stage"), index + 1},
                        {QStringLiteral("listStep"), index + 2},
                        {QStringLiteral("name"), stage.value(QStringLiteral("name")).toString()}};
        if (!install.isEmpty()) {
            out.insert(QStringLiteral("install"), memberSummary(groups, universe, install));
            out.insert(QStringLiteral("installModes"), modes);
        }
        if (!remove.isEmpty()) {
            out.insert(QStringLiteral("remove"), memberSummary(groups, universe, remove));
        }
        // 张拉按 (mode, value) 归并，避免逐根罗列。
        QMap<QString, QJsonArray> tension;
        for (const auto& value : stage.value(QStringLiteral("lineChanges")).toArray()) {
            const QJsonObject change = value.toObject();
            const QString key = QStringLiteral("%1|%2").arg(change.value(QStringLiteral("mode")).toString())
                                    .arg(change.value(QStringLiteral("value")).toDouble(), 0, 'g', 12);
            tension[key].append(change.value(QStringLiteral("elementId")).toInt());
        }
        if (!tension.isEmpty()) {
            QJsonArray tensionOut;
            for (auto it = tension.cbegin(); it != tension.cend(); ++it) {
                QJsonArray ids;
                for (int i = 0; i < it.value().size() && i < 30; ++i) {
                    ids.append(it.value()[i]);
                }
                tensionOut.append(QJsonObject{{QStringLiteral("mode"), it.key().section(QLatin1Char('|'), 0, 0)},
                                              {QStringLiteral("value"), it.key().section(QLatin1Char('|'), 1).toDouble()},
                                              {QStringLiteral("count"), it.value().size()},
                                              {QStringLiteral("elementIds"), ids}});
            }
            out.insert(QStringLiteral("tension"), tensionOut);
        }
        const QJsonArray lifts = stage.value(QStringLiteral("supportChanges")).toArray();
        if (!lifts.isEmpty()) {
            out.insert(QStringLiteral("lift"), lifts);
        }
        if (!stage.value(QStringLiteral("lineChanges")).toArray().isEmpty() || !lifts.isEmpty()) {
            out.insert(QStringLiteral("substeps"), stage.value(QStringLiteral("substeps")).toInt(1));
        }
        out.insert(QStringLiteral("loads"), stage.contains(QStringLiteral("loads")) ? stage.value(QStringLiteral("loads"))
                                                                                  : QJsonValue(QStringLiteral("inherit")));
        stagesOut.append(out);
        applyActivation(stage, &inactive);
    }
    summary.insert(QStringLiteral("stages"), stagesOut);
    summary.insert(QStringLiteral("uninstalledAtEnd"), memberSummary(groups, universe, inactive, 20));

    QJsonArray groupList;
    for (const auto& group : groups.elementGroups()) {
        groupList.append(QJsonObject{{QStringLiteral("id"), group.id},
                                  {QStringLiteral("name"), group.name},
                                  {QStringLiteral("type"), isBeamGroup(group) ? QStringLiteral("beam") : QStringLiteral("element")},
                                  {QStringLiteral("count"), static_cast<int>(group.memberIds.size())}});
    }
    summary.insert(QStringLiteral("groups"), groupList);
    QJsonArray loadGroups;
    for (const auto& group : baseline.loadGroups()) {
        loadGroups.append(QJsonObject{{QStringLiteral("id"), group.id},
                                      {QStringLiteral("name"), group.name},
                                      {QStringLiteral("selfWeight"), group.autoGenerated}});
    }
    summary.insert(QStringLiteral("loadGroups"), loadGroups);
    const QString problem = validate(baseline, settings);
    summary.insert(QStringLiteral("valid"), problem.isEmpty());
    if (!problem.isEmpty()) {
        summary.insert(QStringLiteral("problem"), problem);
    }
    return summary;
}

} // namespace gt::construction
