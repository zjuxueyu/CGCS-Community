#pragma once

#include <QDialog>
#include <QJsonArray>
#include <QJsonObject>

class QButtonGroup;
class QPlainTextEdit;
class QPushButton;

// A human answer is collected here, never from AI-generated tool parameters.
class AiImportQuestionDialog : public QDialog {
public:
    explicit AiImportQuestionDialog(const QJsonObject& confirmation, QWidget* parent = nullptr);
    QString answer() const;

private:
    QButtonGroup* choices_ = nullptr;
    QPlainTextEdit* custom_ = nullptr;
    QPushButton* continue_ = nullptr;
    int customId_ = 0;
    QJsonArray optionValues_;
    void updateContinue();
};
