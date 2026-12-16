#pragma once
#include <QString>

namespace gt::model {
// Selection/review annotations use the existing persisted name and summary;
// they must not impose equal-force constraints in grouped self-stress solving.
inline QString importReviewSummaryPrefix() { return QStringLiteral("智能导入默认参数记录（仅用于核对和修改）："); }
inline bool isImportReviewGroup(const QString& name, const QString& summary) {
    return name.startsWith(QStringLiteral("待核对·")) && summary.startsWith(importReviewSummaryPrefix());
}
}
