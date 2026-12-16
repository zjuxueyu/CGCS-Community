#include "io/AiImportPropertyMerge.h"
#include "model/ImportReviewGroup.h"
#include <QJsonArray>
#include <QDateTime>
#include <QMap>
#include <cmath>

namespace gt::io {
QJsonObject mergeImportProperties(QJsonObject* output,const QJsonObject& properties) {
    auto model=*output;auto audit=model.value("importAudit").toObject();
    if(!audit.contains("defaultEntries"))return {{"ok",false},{"message","当前工程没有可用于安全补充的默认属性记录，请使用新版智能导入建立工程。"}};
    const QMap<QString,QString> names{{"E","elasticModulus"},{"nu","poissonRatio"},{"density","density"},{"area","area"},
        {"Iy","inertiaY"},{"Iz","inertiaZ"},{"J","torsionConstant"},{"thickness","thickness"}};
    const auto equal=[](const QJsonValue& a,const QJsonValue& b){return a.isDouble()&&b.isDouble()
        &&std::abs(a.toDouble()-b.toDouble())<=1e-12*std::max(1e-12,std::abs(b.toDouble()));};
    int changed=0,preserved=0,objects=0;QJsonArray pending;
    for(const auto& item:audit.value("defaultEntries").toArray()) {
        auto entry=item.toObject();auto remaining=entry.value("values").toObject();auto baseline=entry.value("baseline").toObject();
        const auto kind=entry.value("kind").toString();const QString bucket=kind=="beam"?"beamElements":"elements";
        auto elements=model.value(bucket).toArray();int index=-1;
        for(int i=0;i<elements.size();++i)if(elements[i].toObject().value("id")==entry.value("nativeId")){index=i;break;}
        if(index<0){pending.append(entry);continue;}
        auto object=elements[index].toObject();bool sameIdentity=true;
        for(const auto* key:{"startSubnodeId","endSubnodeId","subnodeIds","analysisType","role"})
            if(baseline.contains(key)&&object.value(key)!=baseline.value(key))sameIdentity=false;
        if(!sameIdentity){preserved+=remaining.size();pending.append(entry);continue;}
        const bool axial=kind!="beam"&&kind!="membrane";
        bool axialEdited=false;
        if(axial)for(const auto* key:{"stiffness","restLength","forceValue"})
            if(baseline.contains(key)&&!equal(object.value(key),baseline.value(key)))axialEdited=true;
        int updates=0;QStringList updatedKeys;
        for(auto it=names.begin();it!=names.end();++it) {
            if(!remaining.contains(it.key()))continue;
            const bool material=it.key()=="E"||it.key()=="nu"||it.key()=="density";
            const auto incoming=properties.value(material?"materials":"sections").toObject().value(entry.value(material?"material":"section").toString()).toObject();
            if(!incoming.contains(it.key()))continue;
            // Compare to the actual serialized original field, not a rounded label.
            if(!equal(object.value(it.value()),baseline.value(it.value()))
                || (axialEdited&&(it.key()=="E"||it.key()=="area"))){++preserved;continue;}
            const auto value=incoming.value(it.key());
            if(!value.isDouble()||!std::isfinite(value.toDouble())
                || (it.key()=="nu"?(value.toDouble()<=-1||value.toDouble()>=.5):it.key()=="density"?value.toDouble()<0:value.toDouble()<=0))
                return {{"ok",false},{"message","补充属性超出有效数值范围，未应用。"}};
            object.insert(it.value(),value);remaining.remove(it.key());updatedKeys.append(it.value());++updates;++changed;
        }
        if(updates) {
            if(kind!="beam") {
                const double e=object.value("elasticModulus").toDouble();
                const double ea=e*object.value(kind=="membrane"?"thickness":"area").toDouble();
                if(!(ea>0)||!std::isfinite(ea))return {{"ok",false},{"message","补充后的刚度无效，未应用。"}};
                const bool stiffnessChanged=updatedKeys.contains("elasticModulus")||updatedKeys.contains("area")||updatedKeys.contains("thickness");
                if(axial&&stiffnessChanged) {
                    const double oldEa=baseline.value("stiffness").toDouble();const double force=baseline.value("forceValue").toDouble();
                    const double length=baseline.value("restLength").toDouble()*(1+force/oldEa);
                    const double rest=length/(1+force/ea);
                    if(!std::isfinite(rest)||rest<=0)return {{"ok",false},{"message","补充后预应力与初始长度冲突，未应用。"}};
                    object.insert("restLength",rest);
                    updatedKeys.append("restLength");
                }
                if(stiffnessChanged){object.insert("stiffness",ea);updatedKeys.append("stiffness");}
                if(updatedKeys.contains("elasticModulus")||updatedKeys.contains("density")) {
                    object.insert("rhoOverE",object.value("density").toDouble()/e);updatedKeys.append("rhoOverE");
                }
            }
            elements[index]=object;model.insert(bucket,elements);++objects;
            // Programmatic changes become the baseline for a later supplement;
            // untouched user fields retain the previous baseline for comparison.
            for(const auto& key:updatedKeys)baseline.insert(key,object.value(key));
        }
        entry.insert("values",remaining);entry.insert("baseline",baseline);if(!remaining.isEmpty())pending.append(entry);
    }
    if(!changed)return {{"ok",false},{"message","没有可补充的同编号默认属性；已修改的值和几何保持原样。"},{"data",QJsonObject{{"preservedFields",preserved}}}};
    audit.insert("defaultEntries",pending);
    int pendingFields=0;
    for(const auto& item:pending)pendingFields+=item.toObject().value("values").toObject().size();
    audit.insert("defaultedElementCount",pending.size());
    audit.insert("defaultedFieldCount",pendingFields);
    auto history=audit.value("supplements").toArray();history.append(QJsonObject{{"at",QDateTime::currentDateTimeUtc().toString(Qt::ISODate)},
        {"properties",properties},{"updatedFields",changed},{"preservedFields",preserved}});audit.insert("supplements",history);
    QJsonArray groups;int maxId=0;
    for(const auto& item:model.value("elementGroups").toArray()) {
        const auto group=item.toObject();maxId=std::max(maxId,group.value("id").toInt());
        if(!gt::model::isImportReviewGroup(group.value("name").toString(),group.value("summary").toString()))groups.append(group);
    }
    QMap<QString,QJsonArray> memberships;
    for(const auto& item:pending) {const auto entry=item.toObject();const auto key=entry.value("kind").toString()+":"+entry.value("values").toObject().keys().join('/');memberships[key].append(entry.value("nativeId"));}
    QJsonArray summaries;
    for(auto it=memberships.begin();it!=memberships.end();++it) {
        QJsonObject group{{"id",++maxId},{"name",QStringLiteral("待核对·")+it.key()},
            {"objectType",it.key().startsWith("beam:")?"beam":"element"},{"memberIds",it.value()},
            {"summary",gt::model::importReviewSummaryPrefix()+QStringLiteral("已补充匹配的参数；本组仍有待核对项，已手动修改的值保留。")}};
        groups.append(group);group.remove("id");group.remove("memberIds");group.insert("elements",it.value().size());summaries.append(group);
    }
    audit.insert("defaultSummary",summaries);
    model.insert("elementGroups",groups);model.insert("importAudit",audit);*output=model;
    return {{"ok",true},{"message",QStringLiteral("已补充 %1 个单元的 %2 个默认属性，保留 %3 个已修改字段。").arg(objects).arg(changed).arg(preserved)},
        {"data",QJsonObject{{"updatedElements",objects},{"updatedFields",changed},{"preservedFields",preserved}}}};
}
}
