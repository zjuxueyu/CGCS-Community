#pragma once

#include "ai/AiToolRegistry.h"
#include "model/ContactPairPick.h"
#include <QJsonArray>
#include <QJsonObject>
#include <cmath>
#include <stdexcept>

namespace gt::ai::surfaces {

// All model, support drive and dynamic tools accept the same editable rows.
// The finite geometry belongs to the project and never passes through the LLM.
inline QJsonObject schema() {
    return toolSchema(R"JSON({
      "type":"array","description":"整组替换面接触，[] 清空。新建用 masterBody、slaveBody 和 pick。读取后可原样回传每一行。无选面编号时用 existingPair 保留原几何。",
      "items":{"type":"object","additionalProperties":false,"properties":{
        "masterBody":{"type":"integer","minimum":1,"description":"主面刚体编号"},
        "slaveBody":{"type":"integer","minimum":1,"description":"从面刚体编号"},
        "pick":{"type":"object","required":["master","slave"],"additionalProperties":false,"properties":{
          "master":{"type":"integer","minimum":0,"description":"主面三角形编号，从 0 开始"},
          "slave":{"type":"integer","minimum":0,"description":"从面三角形编号，从 0 开始"},
          "mode":{"type":"string","enum":["auto","surface","planar"],"description":"auto 自动识别，surface 通用面面，planar 仅限平面"},
          "reverse":{"type":"boolean","description":"翻转主面方向"},
          "masterMesh":{"type":"string","description":"原样保留读取的主面网格标识"},
          "slaveMesh":{"type":"string","description":"原样保留读取的从面网格标识"}
        }},
        "existingPair":{"type":"integer","minimum":1,"description":"当前同一组已有接触序号，从 1 开始。仅保留原几何并调整力学参数，不与 pick 同传"},
        "contactMethod":{"type":"string","enum":["penalty","augmented_lagrangian"],"description":"法向接触方法，penalty 罚函数法（默认）或 augmented_lagrangian 增广拉格朗日法。每对独立设置。"},
        "mu":{"type":"number","minimum":0,"maximum":10,"description":"接触摩擦系数"},
        "stiffness":{"type":"number","minimum":1e-6,"maximum":1e15,"description":"法向刚度 N/m"},
        "dampingRatio":{"type":"number","minimum":0,"maximum":5,"description":"动力法向阻尼比。有阻尼时选择 surface"}
      }}
    })JSON");
}

inline QJsonObject addSchema(QJsonObject root) {
    auto fields=root.value("properties").toObject();
    fields["surfaceContacts"]=schema();
    root["properties"]=fields;
    return root;
}

inline QJsonObject editableRow(const QJsonObject& full, int index) {
    const auto compact=gt::model::compactContact(full);
    QJsonObject row;
    for (auto key:{"masterBody","slaveBody","stiffness","mu","dampingRatio"})
        if (full.contains(key)) row[key]=full[key];
    row["contactMethod"]=full.value("contactMethod").toString("penalty");
    const auto src=compact.value("pick").toObject();
    if (src["master"].toInt(-1)>=0 && src["slave"].toInt(-1)>=0) {
        QJsonObject pick;
        for (auto key:{"master","slave","masterMesh","slaveMesh","reverse"})
            if (src.contains(key)) pick[key]=src[key];
        pick["mode"]=full.contains("facePair") ? "planar" : "surface";
        row["pick"]=pick;
    } else {
        row["existingPair"]=index+1;
    }
    return row;
}

inline QJsonArray editableRows(const QJsonArray& stored) {
    QJsonArray rows;
    for (int i=0;i<stored.size();++i) rows.append(editableRow(stored.at(i).toObject(),i));
    return rows;
}

// Validate independently of the registry, which permits unknown keys and
// numeric strings. Resolve all existingPair references against the same snapshot.
inline QJsonArray resolve(const model::GuiModel& model,const QJsonValue& request,const QJsonArray& prior) {
    if (!request.isArray()) throw std::invalid_argument("surfaceContacts 必须为数组。");
    const auto fields=schema().value("items").toObject().value("properties").toObject();
    const auto pickFields=fields["pick"].toObject().value("properties").toObject();
    auto validate=[](const QJsonObject& values,const QJsonObject& rules) {
        for(auto it=values.constBegin();it!=values.constEnd();++it) {
            if(!rules.contains(it.key()))
                throw std::invalid_argument(QStringLiteral("未知面接触参数 %1。请仅提交选面编号或 existingPair 和力学参数。").arg(it.key()).toStdString());
            const auto rule=rules[it.key()].toObject();
            const auto type=rule["type"].toString();
            const auto v=it.value();
            if ((type=="object" && !v.isObject()) || (type=="boolean" && !v.isBool()) ||
                (type=="string" && !v.isString()) ||
                (rule.contains("enum") && !rule["enum"].toArray().contains(v)) ||
                ((type=="integer" || type=="number") &&
                 (!v.isDouble() || !std::isfinite(v.toDouble()) ||
                  (type=="integer" && v.toDouble()!=v.toInt()) ||
                  (rule.contains("minimum") && v.toDouble()<rule["minimum"].toDouble()) ||
                  (rule.contains("maximum") && v.toDouble()>rule["maximum"].toDouble()))))
                throw std::invalid_argument(QStringLiteral("面接触参数 %1 无效。").arg(it.key()).toStdString());
        }
    };
    QJsonArray result;
    for (const auto& item:request.toArray()) {
        const auto row=item.toObject();
        validate(row,fields);
        if (row.contains("existingPair")) {
            const int index=row["existingPair"].toInt()-1;
            if(row.contains("pick") || index<0 || index>=prior.size())
                throw std::invalid_argument("existingPair 必须指向同组的已有接触，不能与 pick 同时使用。");
            auto saved=prior.at(index).toObject();
            for (auto id:{"masterBody","slaveBody"})
                if (row.contains(id) && row[id]!=saved.value(id))
                    throw std::invalid_argument("existingPair 不能更换主从刚体。请重新选面。");
            for (auto key:{"stiffness","mu","dampingRatio","contactMethod"})
                if(row.contains(key)) saved[key]=row[key];
            result.append(saved);
        } else {
            const auto pick=row["pick"].toObject();
            validate(pick,pickFields);
            if (!row.contains("masterBody") || !row.contains("slaveBody") ||
                !pick.contains("master") || !pick.contains("slave"))
                throw std::invalid_argument("请指定 masterBody、slaveBody 和 pick.master、pick.slave。");
            result.append(gt::model::resolveContactPick(model,row));
        }
    }
    return result;
}
} // namespace gt::ai::surfaces
