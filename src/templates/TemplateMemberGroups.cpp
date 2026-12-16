#include "templates/TemplateMemberGroups.h"

#include "model/GroupingService.h"

#include <QJsonObject>

#include <utility>

namespace gt::templates {

TemplateMemberGroups::TemplateMemberGroups(QString targetType)
    : targetType_(std::move(targetType)) {}

gt::model::ItemGroup& TemplateMemberGroups::group(const QString& name) {
    for (gt::model::ItemGroup& existing : groups_) {
        if (existing.name == name) {
            return existing;
        }
    }
    gt::model::ItemGroup created;
    created.name = name;
    groups_.push_back(std::move(created));
    return groups_.back();
}

void TemplateMemberGroups::add(const QString& name, int memberId) {
    if (memberId > 0) {
        group(name).memberIds.push_back(memberId);
    }
}

void TemplateMemberGroups::add(const QString& name, const std::vector<int>& memberIds) {
    for (int memberId : memberIds) {
        add(name, memberId);
    }
}

void TemplateMemberGroups::apply(gt::model::GuiModel& model, QJsonArray* summary) const {
    if (groups_.empty()) {
        return;
    }
    const std::vector<QString> names = gt::model::GroupingService::addNamedGroups(model, targetType_, groups_);
    if (summary == nullptr) {
        return;
    }
    for (std::size_t index = 0; index < groups_.size(); ++index) {
        if (names[index].isEmpty()) {
            continue;
        }
        QJsonObject entry;
        entry.insert(QStringLiteral("name"), names[index]);
        entry.insert(QStringLiteral("targetType"), targetType_);
        entry.insert(QStringLiteral("memberCount"), static_cast<int>(groups_[index].memberIds.size()));
        summary->append(entry);
    }
}

} // namespace gt::templates
