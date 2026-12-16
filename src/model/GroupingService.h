#pragma once

#include <QString>
#include <vector>

#include "model/GuiModel.h"

namespace gt::model {

struct GroupingCandidate {
    int id = 0;
    QString targetType;
    QString label;
    QString previewText;
    int groupCount = 0;
    double tolerance = 0.0;
    double rawScore = 0.0;
    double score = 0.0;
    double withinScore = 0.0;
    double betweenScore = 0.0;
    double complexityPenalty = 0.0;
    std::vector<ItemGroup> groups;
};

class GroupingService {
public:
    static std::vector<GroupingCandidate> buildCandidates(const GuiModel& guiModel,
                                                          const QString& targetType);
    static std::vector<GroupingCandidate> buildCandidates(const GuiModel& guiModel,
                                                          const QString& targetType,
                                                          const std::vector<int>& memberIds);
    static std::vector<GroupingCandidate> buildBeamCandidates(const GuiModel& guiModel,
                                                              const std::vector<int>& memberIds);

    // targetType：nodes / elements（索杆、膜）/ beams。
    static QString defaultGroupPrefix(const QString& targetType);

    // 把分组写回模型：memberIds 先从同类既有分组中移出（移空的分组删除），再追加 groups。
    // name 非空时只有一个新分组就叫 name，多个则为“name 1”“name 2”…；为空时用默认名
    // （节点组 / 单元组 / 梁单元组 + 编号）。新名称与同类其他分组重名时拒绝。
    // 成功返回新分组编号；失败返回空并写 error。
    static std::vector<int> applyGroups(GuiModel& model,
                                        const QString& targetType,
                                        const std::vector<int>& memberIds,
                                        const std::vector<ItemGroup>& groups,
                                        const QString& name = QString(),
                                        QString* error = nullptr);

    // 追加各自命名的分组（模板生成的构件组）：成员先从同类既有分组中移出；与同类分组重名时
    // 依次改为「名称 (2)」「名称 (3)」…；空组跳过。返回实际名称，与 groups 一一对应（跳过的为空）。
    static std::vector<QString> addNamedGroups(GuiModel& model,
                                               const QString& targetType,
                                               const std::vector<ItemGroup>& groups);

    // 重命名分组；名称不能为空，也不能与同类其他分组重名（忽略大小写）。
    static bool renameGroup(GuiModel& model,
                            const QString& targetType,
                            int groupId,
                            const QString& name,
                            QString* error = nullptr);
};

} // namespace gt::model
