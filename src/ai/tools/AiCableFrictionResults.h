#pragma once

#include "AiDynamicAnalysis.h"

namespace gt::ai::sliding {

inline QJsonObject readSchema() {
    return toolSchema(R"JSON({"type":"object","additionalProperties":false,"required":["taskId"],"properties":{
        "taskId":{"type":"integer","minimum":1},
        "frame":{"type":"integer","minimum":1,"description":"从 1 起算的保存帧。不指定时默认读最后一帧。"},
        "elementId":{"type":"integer","minimum":1,"description":"按原连续索 ID 筛选。"},
        "contactIndex":{"type":"integer","minimum":1,"description":"沿原索从 1 起算。和 elementId 一起指定且省略 frame 时读取该导向点的时程。"},
        "offset":{"type":"integer","minimum":0,"description":"从 0 起算的记录偏移量。"},
        "limit":{"type":"integer","minimum":1,"maximum":100,"description":"每页最多 100 条，默认 20。"}
    }})JSON");
}

// Read saved records only. Solver segment IDs can be transient. The ordered
// contact index maps to the two physical cable spans before and after it.
inline ToolResult read(const QJsonObject& p, const analysis::AnalysisTask* task) {
    const auto invalid = [](const QString& error) {
        return toolError(error, "invalid_parameters", true);
    };
    const auto issue = dynamic::checkFields(p, readSchema());
    if (!issue.isEmpty()) return invalid(issue);
    if (!task || !task->hasResult || task->id <= 0 || task->id != p["taskId"].toInt())
        return toolError("请指定已有求解结果的任务。", "no_cable_result", true);
    const bool driven = task->typeKey == "drivensimulation";
    const bool timed = task->typeKey == "dynamic";
    const auto& base = task->staticResult;
    const int count = int(driven ? task->drivenResult.steps.size() : base.frictionSteps.size());
    if ((!driven && !timed && task->typeKey != "static") || count == 0)
        return toolError("该任务没有保存连续索摩擦记录。", "no_cable_result", true);
    const int element = p["elementId"].toInt();
    const int contact = p["contactIndex"].toInt();
    const int offset = p["offset"].toInt(), limit = p["limit"].toInt(20);
    const bool series = p.contains("contactIndex") && !p.contains("frame");
    const int frame = p["frame"].toInt(count);
    if (frame < 1 || frame > count || offset < 0 || limit < 1 || limit > 100 ||
        (p.contains("elementId") && element <= 0) ||
        (p.contains("contactIndex") && (contact <= 0 || element <= 0)))
        return invalid("帧号、索 ID 和接触序号从 1 起算。contactIndex 须与 elementId 同用。offset 从 0 起算，limit 为 1 至 100。");

    QJsonArray records;
    int total = 0;
    double energy = 0.;
    bool hasEnergy = true;
    const auto append = [&](const auto& contacts, int index, double time) {
        for (const auto& c : contacts) {
            if ((element && c.elementId != element) || (contact && c.contactIndex != contact)) continue;
            // Dissipation is cumulative. Sum independent contacts at one frame,
            // never the cumulative energy of successive samples.
            if (series) {
                energy = 0.;
                hasEnergy = true;
            }
            if (std::isfinite(c.dissipatedEnergy)) energy += c.dissipatedEnergy;
            else hasEnergy = false;
            if (++total <= offset || records.size() >= limit) continue;
            QJsonObject row{{"frame", index + 1}, {"elementId", c.elementId},
                            {"contactIndex", c.contactIndex}, {"subnodeId", c.subnodeId},
                            {"leftSegmentIndex", c.contactIndex}, {"rightSegmentIndex", c.contactIndex + 1},
                            {"leftForce", c.leftForce}, {"rightForce", c.rightForce},
                            {"wrapAngle", c.wrapAngle}, {"state", c.state}, {"slip", c.slip},
                            {"dissipatedEnergy", std::isfinite(c.dissipatedEnergy)
                                ? QJsonValue(c.dissipatedEnergy) : QJsonValue(QJsonValue::Null)}};
            if (time >= 0.) row["time"] = time;
            if (task->typeKey == "static") row["loadFactor"] = base.frictionSteps.at(index).stepEndFactor;
            records.append(row);
        }
    };
    for (int i = series ? 0 : frame - 1; i < (series ? count : frame); ++i) {
        if (driven) {
            const auto& step = task->drivenResult.steps.at(i);
            append(step.frictionContacts, i, step.time);
        } else {
            const double time = timed && i < int(base.responseXAxisValues.size())
                ? base.responseXAxisValues.at(i) : -1.;
            append(base.frictionSteps.at(i).contacts, i, time);
        }
    }
    if (!total)
        return toolError("没有匹配的连续索摩擦记录。请核对任务、帧号及原索 ID。", "no_cable_result", true);
    if (offset >= total) return invalid("offset 超出记录范围。");
    const int next = offset + int(records.size());
    QJsonObject data{{"taskId", task->id}, {"frameCount", count}, {"mode", series ? "history" : "frame"},
                     {"offset", offset}, {"total", total}, {"records", records},
                     {"units", QJsonObject{{"time","s"},{"force","N"},{"slip","m"},
                                            {"wrapAngle","rad"},{"dissipatedEnergy","J"}}},
                     {"nextOffset", next < total ? QJsonValue(next) : QJsonValue(QJsonValue::Null)}};
    if (!series) data["frame"] = frame;
    data[series ? "finalDissipatedEnergy" : "sumDissipatedEnergy"] =
        hasEnergy ? QJsonValue(energy) : QJsonValue(QJsonValue::Null);
    return {true, "已读取连续索摩擦记录。耗能为累计值，旧记录缺值时为 null。", data};
}
} // namespace gt::ai::sliding
