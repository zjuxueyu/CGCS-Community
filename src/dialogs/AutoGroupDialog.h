#pragma once

#include <QDialog>
#include <functional>
#include <map>
#include <vector>

#include "model/GroupingService.h"

class QComboBox;
class QLineEdit;
class QPlainTextEdit;

class AutoGroupDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        QString targetType;
        int candidateIndex = -1;
        bool hasCandidate = false;
        gt::model::GroupingCandidate candidate;
        // 空表示自动命名；生成多个分组时依次加编号。
        QString name;
    };

    using CandidateProvider = std::function<std::vector<gt::model::GroupingCandidate>(const QString&)>;

    explicit AutoGroupDialog(QWidget* parent = nullptr);

    void setAvailableTargets(const QStringList& targetTypes);
    void setCandidates(const QString& targetType,
                       std::vector<gt::model::GroupingCandidate> candidates);
    // 惰性求解：只有用户真正切到某个对象类型时才计算它的候选方案。
    // 此前弹窗显示前就把 nodes/elements/beams 三种全算完，用户通常只看其中一种。
    void setCandidateProvider(CandidateProvider provider);
    Result result() const;

signals:
    void previewCandidateChanged(const QString& targetType,
                                 bool hasCandidate,
                                 gt::model::GroupingCandidate candidate);
    void previewCleared();

private:
    void refreshUi();
    const std::vector<gt::model::GroupingCandidate>& candidatesFor(const QString& normalizedTarget);

    QComboBox* targetCombo_ = nullptr;
    QComboBox* candidateCombo_ = nullptr;
    QLineEdit* nameEdit_ = nullptr;
    QPlainTextEdit* previewEdit_ = nullptr;
    bool refreshing_ = false;
    CandidateProvider candidateProvider_;
    std::map<QString, std::vector<gt::model::GroupingCandidate>> candidatesByTarget_;
};
