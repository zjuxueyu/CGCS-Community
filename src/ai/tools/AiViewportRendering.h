#pragma once

#include "ai/AiToolRegistry.h"
#include "dialogs/ViewportExportDialog.h"
#include "rendering/RenderFields.h"

#include <QFileInfo>
#include <QJsonArray>
#include <algorithm>
#include <cmath>

namespace gt::ai::renderingTools {
using gt::rendering::RenderMode;
using gt::rendering::RenderSettings;

inline const QStringList modes{"wireframe", "engineering", "realistic", "presentation"};
inline QString modeName(RenderMode mode) { return modes.value(int(mode)); }
inline RenderMode modeFromName(const QString& value) {
    // Inputs have already passed the mode enum in the tool schema.
    return RenderMode(modes.indexOf(value.trimmed().toLower()));
}

struct Toggle {
    const char* name;
    bool RenderSettings::*member;
};
inline constexpr Toggle toggles[] = {
    {"shadows", &RenderSettings::shadows}, {"ambientOcclusion", &RenderSettings::ambientOcclusion},
    {"ground", &RenderSettings::ground}, {"grid", &RenderSettings::grid},
    {"gradient", &RenderSettings::gradient}, {"depthOfField", &RenderSettings::depthOfField}
};

inline QJsonObject renderSchema() {
    QJsonObject props{
        {"mode", QJsonObject{{"type", "string"}, {"enum", QJsonArray::fromStringList(modes)}}},
        {"reset", QJsonObject{{"type", "boolean"}, {"description", "先恢复渲染默认值，保留当前模式"}}},
        {"shadowSize", QJsonObject{{"type", "integer"}, {"enum", QJsonArray{1024, 2048, 4096}}}},
        {"background", QJsonObject{{"type", "string"}, {"description", "#RRGGBB；给颜色时默认关闭渐变"}}},
        {"floorColor", QJsonObject{{"type", "string"}, {"description", "#RRGGBB"}}},
        {"environmentFile", QJsonObject{{"type", "string"}, {"description", "可读的 .hdr 文件路径，空字符串恢复内置环境"}}}
    };
    for (const auto& t : toggles) props[t.name] = QJsonObject{{"type", "boolean"}};
    for (const auto& f : gt::rendering::renderNumericFields)
        props[f.key] = QJsonObject{{"type", "number"}, {"minimum", f.low}, {"maximum", f.high}};
    return {{"type", "object"}, {"properties", props}};
}

inline QJsonObject describe(const RenderSettings& settings) {
    QJsonObject data{{"mode", modeName(settings.mode)}, {"shadowSize", settings.shadowSize},
                     {"background", settings.background.name().toUpper()}, {"floorColor", settings.floorColor.name().toUpper()},
                     {"environmentFile", settings.environmentFile}};
    for (const auto& t : toggles) data[t.name] = settings.*t.member;
    for (const auto& f : gt::rendering::renderNumericFields) data[f.key] = settings.*f.member;
    return data;
}

// Registry checks required keys, enum values and field types. Enforce the remaining
// numeric bounds and reject misspellings before any display change or file write.
inline QString validate(const QJsonObject& p, const QJsonObject& schema, const QString& prefix = {}) {
    const auto props = schema.value("properties").toObject();
    for (auto it = p.begin(); it != p.end(); ++it) {
        const QString key = prefix + it.key();
        if (!props.contains(it.key())) return QStringLiteral("未知参数 %1。").arg(key);
        const auto field = props.value(it.key()).toObject();
        const auto type = field.value("type").toString();
        if (type == "number" || type == "integer") {
            bool ok = false;
            double x = it.value().toVariant().toDouble(&ok);
            if (!ok || !std::isfinite(x)
                || (field.contains("minimum") && x < field.value("minimum").toDouble())
                || (field.contains("maximum") && x > field.value("maximum").toDouble()))
                return QStringLiteral("%1 必须在 %2 到 %3 之间。").arg(key)
                    .arg(field.value("minimum").toDouble()).arg(field.value("maximum").toDouble());
        } else if (type == "array" && field.value("items").toObject().value("type") == "object") {
            int index = 0;
            for (const auto& row : it.value().toArray()) {
                const auto issue = validate(row.toObject(), field.value("items").toObject(), key + QStringLiteral("[%1].").arg(index++));
                if (!issue.isEmpty()) return issue;
            }
        }
    }
    return {};
}

inline QColor rgb(const QJsonValue& value) {
    const auto text = value.toString().trimmed();
    return text.size() == 7 && text.startsWith('#') ? QColor(text) : QColor();
}

inline QString patch(RenderSettings& settings, const QJsonObject& p) {
    const auto issue = validate(p, renderSchema());
    if (!issue.isEmpty()) return issue;
    const auto previousMode = settings.mode;
    if (p["reset"].toBool()) settings = RenderSettings{};
    settings.mode = p.contains("mode") ? modeFromName(p["mode"].toString()) : previousMode;
    for (const auto& t : toggles)
        if (p.contains(t.name)) settings.*t.member = p[t.name].toBool();
    for (const auto& f : gt::rendering::renderNumericFields)
        if (p.contains(f.key)) settings.*f.member = p[f.key].toVariant().toDouble();
    if (p.contains("shadowSize")) settings.shadowSize = int(p["shadowSize"].toVariant().toDouble());
    if (p.contains("background")) {
        settings.background = rgb(p["background"]);
        if (!p.contains("gradient")) settings.gradient = false;
    }
    if (p.contains("floorColor")) settings.floorColor = rgb(p["floorColor"]);
    if (!settings.background.isValid() || !settings.floorColor.isValid())
        return QStringLiteral("渲染背景和地面颜色必须为 #RRGGBB。");
    if (p.contains("environmentFile")) {
        const auto path = p["environmentFile"].toString().trimmed();
        QFileInfo info(path);
        if (!path.isEmpty() && (!info.isFile() || !info.isReadable() || info.suffix().toLower() != "hdr"))
            return QStringLiteral("请选择可读取的 .hdr 环境贴图，或传空字符串恢复内置环境。");
        settings.environmentFile = path.isEmpty() ? QString{} : info.absoluteFilePath();
    }
    return {};
}

// Keep the animation overlay and the table query on the same fd::curve selection contract.
inline QJsonObject withForceSelection(QJsonObject schema) {
    auto props = schema.value("properties").toObject();
    props["selection"] = toolSchema(R"JSON({"type":"object","properties":{
      "springId":{"type":"integer"},"springMeasure":{"type":"string","enum":["extension","length","compression"]},
      "nodeId":{"type":"integer"},"referenceId":{"type":"integer"},
      "component":{"type":"string","enum":["x","y","z","norm"]},
      "forceKey":{"type":"string"},"forceKeys":{"type":"array","items":{"type":"string"},
        "description":"Instead of forceKey, sum distinct individual sources of one kind with the same units and components before taking a component or norm."},
      "forceComponent":{"type":"string"},"xSign":{"type":"integer"},"ySign":{"type":"integer"}
    }})JSON");
    schema["properties"] = props;
    return schema;
}

inline QJsonObject animationSchema() {
    return withForceSelection(toolSchema(R"JSON({"type":"object","properties":{
      "frame":{"type":"integer","minimum":1,"maximum":2147483647,"description":"滑块帧号，从 1 开始，定位时默认暂停"},
      "playing":{"type":"boolean"},"reverse":{"type":"boolean"},
      "speed":{"type":"number","minimum":0.05,"maximum":20},
      "result":{"type":"string","enum":["appearance","displacement","force"]},
      "curve":{"type":"string","enum":["off","overview","forceDisplacement"],"description":"关闭、显示默认曲线或显示荷载–位移。省略保持当前曲线。"},
      "curveAxis":{"type":"string","enum":["displacement","time"],"description":"荷载–位移横轴，默认位移。time 按结果显示时间、驱动步或荷载系数。"},
      "curveTitle":{"type":"string","description":"同屏曲线标题，可省略。"},
      "scale":{"type":"number","enum":[1,5,10,20,50,100,200,500,1000]}}})JSON"));
}

inline QJsonObject exportSchema(bool imageOnly = false) {
    auto schema = toolSchema(R"JSON({"type":"object","properties":{
        "path":{"type":"string"},"overwrite":{"type":"boolean"},
        "width":{"type":"integer","minimum":320,"maximum":7680},
        "height":{"type":"integer","minimum":240,"maximum":4320},
        "background":{"type":"string","description":"#RRGGBB，仅本次导出时生效"},
        "gradient":{"type":"boolean"},"highQuality":{"type":"boolean"},
        "transparent":{"type":"boolean","description":"仅无云图且为真实或展示模式的 PNG"},
        "widthScale":{"type":"number","minimum":0.25,"maximum":4,"description":"线框或工程模式的线宽与节点粗细倍率"},
        "fps":{"type":"integer","minimum":1,"maximum":60},
        "motionBlur":{"type":"boolean","description":"仅动力时程 MP4"},
        "follow":{"type":"integer","minimum":-1,"maximum":2147483647,"description":"0 固定，-1 结构中心，正数为刚体节点 ID"},
        "cameraKeys":{"type":"array","items":{"type":"object","required":["progress"],"properties":{
            "progress":{"type":"number","minimum":0,"maximum":1},
            "yawDeg":{"type":"number","minimum":-36000,"maximum":36000},
            "pitchDeg":{"type":"number","minimum":-89,"maximum":89},
            "zoomScale":{"type":"number","minimum":0.0001,"maximum":100000},
            "panX":{"type":"number","minimum":-100000,"maximum":100000},
            "panY":{"type":"number","minimum":-100000,"maximum":100000}}}}
    }})JSON");
    if (imageOnly) {
        schema["required"] = QJsonArray{"path"};
        auto props = schema["properties"].toObject();
        for (auto key : {"fps", "motionBlur", "follow", "cameraKeys"}) props.remove(key);
        schema["properties"] = props;
    }
    return schema;
}
} // namespace gt::ai::renderingTools
