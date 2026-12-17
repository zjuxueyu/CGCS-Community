#include <QCoreApplication>
#include "dialogs/AutoGroupDialog.h"

#include <QApplication>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QScopedValueRollback>
#include <QSignalBlocker>
#include <QStringList>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

AutoGroupDialog::AutoGroupDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "自动分组"));
    setModal(true);
    resize(gt::ui::dps(460, 320));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "自动分组"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(12));
    formLayout->setVerticalSpacing(8);

    targetCombo_ = new QComboBox(this);
    targetCombo_->addItem(QCoreApplication::translate("CGCS", "节点分组"), QStringLiteral("nodes"));
    targetCombo_->addItem(QCoreApplication::translate("CGCS", "单元分组"), QStringLiteral("elements"));
    targetCombo_->addItem(QCoreApplication::translate("CGCS", "梁单元分组"), QStringLiteral("beams"));
    formLayout->addRow(QCoreApplication::translate("CGCS", "对象"), targetCombo_);

    candidateCombo_ = new QComboBox(this);
    formLayout->addRow(QCoreApplication::translate("CGCS", "方案"), candidateCombo_);
    nameEdit_ = new QLineEdit(this);
    nameEdit_->setObjectName(QStringLiteral("autoGroupName"));
    nameEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "如：柱、网架；留空自动命名，多个分组依次编号"));
    nameEdit_->setClearButtonEnabled(true);
    formLayout->addRow(QCoreApplication::translate("CGCS", "分组名称"), nameEdit_);
    rootLayout->addLayout(formLayout);

    previewEdit_ = new QPlainTextEdit(this);
    previewEdit_->setReadOnly(true);
    previewEdit_->setMinimumHeight(150);
    rootLayout->addWidget(previewEdit_, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(targetCombo_, &QComboBox::currentIndexChanged, this, [this]() { refreshUi(); });
    connect(candidateCombo_, &QComboBox::currentIndexChanged, this, [this]() { refreshUi(); });
    connect(this, &QDialog::finished, this, [this](int) { emit previewCleared(); });
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(460, 320));
}

void AutoGroupDialog::setAvailableTargets(const QStringList& targetTypes) {
    if (targetCombo_ == nullptr) {
        return;
    }

    const QString currentTarget = targetCombo_->currentData().toString().trimmed().toLower();
    const QSignalBlocker blocker(targetCombo_);
    targetCombo_->clear();

    auto addTarget = [this, &targetTypes](const QString& key, const QString& label) {
        if (targetTypes.contains(key, Qt::CaseInsensitive)) {
            targetCombo_->addItem(label, key);
        }
    };
    addTarget(QStringLiteral("nodes"), QStringLiteral("节点分组"));
    addTarget(QStringLiteral("elements"), QStringLiteral("单元分组"));
    addTarget(QStringLiteral("beams"), QStringLiteral("梁单元分组"));

    if (targetCombo_->count() <= 0) {
        targetCombo_->addItem(QCoreApplication::translate("CGCS", "单元分组"), QStringLiteral("elements"));
    }

    const int restoredIndex = targetCombo_->findData(currentTarget);
    if (restoredIndex >= 0) {
        targetCombo_->setCurrentIndex(restoredIndex);
    } else {
        targetCombo_->setCurrentIndex(0);
    }
    refreshUi();
}

void AutoGroupDialog::setCandidates(const QString& targetType,
                                    std::vector<gt::model::GroupingCandidate> candidates) {
    candidatesByTarget_[targetType.trimmed().toLower()] = std::move(candidates);
    refreshUi();
}

void AutoGroupDialog::setCandidateProvider(CandidateProvider provider) {
    candidateProvider_ = std::move(provider);
}

const std::vector<gt::model::GroupingCandidate>& AutoGroupDialog::candidatesFor(
    const QString& normalizedTarget) {
    const auto cached = candidatesByTarget_.find(normalizedTarget);
    if (cached != candidatesByTarget_.end()) {
        return cached->second;
    }

    std::vector<gt::model::GroupingCandidate> computed;
    if (candidateProvider_) {
        QApplication::setOverrideCursor(Qt::WaitCursor);
        computed = candidateProvider_(normalizedTarget);
        QApplication::restoreOverrideCursor();
    }
    return candidatesByTarget_.emplace(normalizedTarget, std::move(computed)).first->second;
}

AutoGroupDialog::Result AutoGroupDialog::result() const {
    Result value;
    value.targetType = targetCombo_ != nullptr ? targetCombo_->currentData().toString() : QStringLiteral("nodes");
    value.candidateIndex = candidateCombo_ != nullptr ? candidateCombo_->currentData().toInt() : -1;
    value.name = nameEdit_ != nullptr ? nameEdit_->text().trimmed() : QString();
    const QString normalizedTarget = value.targetType.trimmed().toLower();
    const auto it = candidatesByTarget_.find(normalizedTarget);
    if (it != candidatesByTarget_.end()
        && value.candidateIndex >= 0
        && value.candidateIndex < static_cast<int>(it->second.size())) {
        value.hasCandidate = true;
        value.candidate = it->second[static_cast<std::size_t>(value.candidateIndex)];
    }
    return value;
}

void AutoGroupDialog::refreshUi() {
    if (targetCombo_ == nullptr || candidateCombo_ == nullptr || previewEdit_ == nullptr) {
        return;
    }
    if (refreshing_) {
        return;
    }
    QScopedValueRollback<bool> refreshGuard(refreshing_, true);

    const QString targetType = targetCombo_->currentData().toString().trimmed().toLower();
    const std::vector<gt::model::GroupingCandidate>& targetCandidates = candidatesFor(targetType);

    const QVariant previousCandidateData = candidateCombo_->currentData();
    bool hasPreviousCandidate = false;
    const int previousCandidateIndex = previousCandidateData.toInt(&hasPreviousCandidate);
    const QSignalBlocker candidateBlocker(candidateCombo_);
    candidateCombo_->clear();
    for (int idx = 0; idx < static_cast<int>(targetCandidates.size()); ++idx) {
        candidateCombo_->addItem(targetCandidates[static_cast<std::size_t>(idx)].label, idx);
    }
    candidateCombo_->setEnabled(candidateCombo_->count() > 0);
    const int restoredIndex =
        hasPreviousCandidate && previousCandidateIndex >= 0 && previousCandidateIndex < candidateCombo_->count()
            ? previousCandidateIndex
            : 0;
    if (candidateCombo_->count() > 0) {
        candidateCombo_->setCurrentIndex(restoredIndex);
    }

    if (candidateCombo_->count() <= 0) {
        previewEdit_->setPlainText(QCoreApplication::translate("CGCS", "没有可用分组方案"));
        emit previewCleared();
        return;
    }

    const QVariant currentCandidateData = candidateCombo_->currentData();
    bool hasCurrentCandidate = false;
    const int currentCandidateIndex = currentCandidateData.toInt(&hasCurrentCandidate);
    const int candidateIndex =
        hasCurrentCandidate
            ? std::clamp(currentCandidateIndex, 0, candidateCombo_->count() - 1)
            : std::clamp(candidateCombo_->currentIndex(), 0, candidateCombo_->count() - 1);
    const gt::model::GroupingCandidate& candidate = targetCandidates[static_cast<std::size_t>(candidateIndex)];

    QStringList lines;
    lines << candidate.previewText
          << QString()
          << QCoreApplication::translate("CGCS", "生成分组数：%1").arg(candidate.groups.size());
    for (const auto& group : candidate.groups) {
        lines << QCoreApplication::translate("CGCS", "%1：%2 个对象").arg(group.name).arg(group.memberIds.size());
    }
    previewEdit_->setPlainText(lines.join(QChar::LineFeed));
    emit previewCandidateChanged(targetType, true, candidate);
}
