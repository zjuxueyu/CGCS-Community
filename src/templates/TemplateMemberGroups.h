#pragma once

#include <QJsonArray>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

// 模板生成构件的分组：组名用中文构件名（「上弦」「环索1」…），按首次加入的顺序排列；
// 写回模型时与同类既有分组重名的依次改为「名称 (2)」「名称 (3)」…。
class TemplateMemberGroups {
public:
    // targetType：elements（索杆、膜）/ beams / nodes。
    explicit TemplateMemberGroups(QString targetType);

    // memberId <= 0（未建成的构件）忽略。
    void add(const QString& name, int memberId);
    void add(const QString& name, const std::vector<int>& memberIds);

    // 写入模型；summary 非空时为每个分组追加 {name, targetType, memberCount}（name 为实际写入的名称）。
    void apply(gt::model::GuiModel& model, QJsonArray* summary = nullptr) const;

private:
    gt::model::ItemGroup& group(const QString& name);

    QString targetType_;
    std::vector<gt::model::ItemGroup> groups_;
};

} // namespace gt::templates
