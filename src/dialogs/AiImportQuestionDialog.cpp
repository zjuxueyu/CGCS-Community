#include <QCoreApplication>
#include "dialogs/AiImportQuestionDialog.h"

#include <QAbstractButton>
#include <QButtonGroup>
#include <QDialogButtonBox>
#include <QJsonArray>
#include <QLabel>
#include <QMap>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QScrollArea>
#include <QVBoxLayout>

AiImportQuestionDialog::AiImportQuestionDialog(const QJsonObject& confirmation, QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "智能导入 · 需要你确认"));
    setObjectName(QStringLiteral("aiImportQuestionDialog"));
    resize(700, 650);
    setMinimumSize(540, 480);
    const auto request = confirmation.value(QStringLiteral("request")).toObject();
    optionValues_ = request.value(QStringLiteral("choices")).toArray();
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(22, 20, 22, 18);
    layout->setSpacing(12);
    const QMap<QString, QString> stageNames{{"sources",QStringLiteral("识别资料")},{"units",QStringLiteral("核对单位与坐标")},
        {"nodes",QStringLiteral("提取节点")},{"materials",QStringLiteral("提取材料")},{"sections",QStringLiteral("提取截面")},
        {"elements",QStringLiteral("建立单元关系")},{"supports",QStringLiteral("提取支座")},
        {"load_cases",QStringLiteral("识别工况")},{"loads",QStringLiteral("提取荷载")},{"review",QStringLiteral("检查导入结果")}};
    const auto stage = stageNames.value(confirmation.value(QStringLiteral("stage")).toString(),QStringLiteral("检查资料"));
    auto* step = new QLabel(QCoreApplication::translate("CGCS", "正在%1 · 已提取的数据会保留").arg(stage),this);
    step->setTextFormat(Qt::PlainText);
    layout->addWidget(step);
    auto* scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* body = new QWidget(scroll);
    auto* bodyLayout = new QVBoxLayout(body);
    bodyLayout->setContentsMargins(0,0,8,0);
    bodyLayout->setSpacing(12);
    const auto addText = [body,bodyLayout](const QString& text, bool bold) {
        auto* label = new QLabel(text,body);
        label->setTextFormat(Qt::PlainText);
        label->setWordWrap(true);
        label->setTextInteractionFlags(Qt::TextSelectableByMouse);
        auto font=label->font(); font.setBold(bold); label->setFont(font);
        bodyLayout->addWidget(label);
    };
    addText(request.value(QStringLiteral("question")).toString(),true);
    addText(request.value(QStringLiteral("reason")).toString(),false);
    const auto excerpts = confirmation.value(QStringLiteral("excerpts")).toString();
    if (!excerpts.isEmpty()) {
        addText(QCoreApplication::translate("CGCS", "相关原文"),true);
        auto* source = new QPlainTextEdit(body);
        source->setObjectName(QStringLiteral("sourceExcerpt"));
        source->setReadOnly(true);
        source->setPlainText(excerpts);
        source->setMinimumHeight(90);
        source->setMaximumHeight(160);
        bodyLayout->addWidget(source);
    }
    addText(QCoreApplication::translate("CGCS", "请选择解释，或填写你的判断"),true);
    choices_=new QButtonGroup(this);
    choices_->setExclusive(true);
    for (int i=0; i<optionValues_.size(); ++i) {
        const auto option=optionValues_[i].toObject();
        auto* radio=new QRadioButton(option.value(QStringLiteral("label")).toString(),body);
        radio->setObjectName(QStringLiteral("choice_%1").arg(i));
        choices_->addButton(radio,i);
        bodyLayout->addWidget(radio);
        const auto explanation=option.value(QStringLiteral("description")).toString();
        if (!explanation.isEmpty()) addText(explanation,false);
    }
    customId_=optionValues_.size();
    auto* customChoice=new QRadioButton(QCoreApplication::translate("CGCS", "我来补充"),body);
    customChoice->setObjectName(QStringLiteral("customChoice"));
    choices_->addButton(customChoice,customId_);
    bodyLayout->addWidget(customChoice);
    custom_=new QPlainTextEdit(body);
    custom_->setObjectName(QStringLiteral("customAnswer"));
    custom_->setPlaceholderText(QCoreApplication::translate("CGCS", "例如：这个表使用 mm，材料弹性模量使用 MPa。"));
    custom_->setMaximumHeight(85);
    bodyLayout->addWidget(custom_);
    bodyLayout->addStretch();
    scroll->setWidget(body);
    layout->addWidget(scroll,1);
    auto* note = new QLabel(QCoreApplication::translate("CGCS", "确认内容会记入导入记录；选择“暂不确定”将暂停导入。"),this);
    note->setTextFormat(Qt::PlainText); note->setWordWrap(true);
    layout->addWidget(note);
    auto* buttons = new QDialogButtonBox(this);
    continue_=buttons->addButton(QCoreApplication::translate("CGCS", "确认并继续"),QDialogButtonBox::AcceptRole);
    continue_->setObjectName(QStringLiteral("confirmAnswer"));
    continue_->setEnabled(false);
    continue_->setAutoDefault(false);
    auto* pause=buttons->addButton(QCoreApplication::translate("CGCS", "暂不确定"),QDialogButtonBox::RejectRole);
    pause->setObjectName(QStringLiteral("deferAnswer"));
    pause->setAutoDefault(false);
    layout->addWidget(buttons);
    connect(choices_,&QButtonGroup::idClicked,this,[this](int){updateContinue();});
    connect(custom_,&QPlainTextEdit::textChanged,this,[this,customChoice](){
        if (!custom_->toPlainText().isEmpty()) customChoice->setChecked(true);
        updateContinue();
    });
    connect(buttons,&QDialogButtonBox::accepted,this,[this](){if(!answer().isEmpty()) accept();});
    connect(buttons,&QDialogButtonBox::rejected,this,&QDialog::reject);
}

QString AiImportQuestionDialog::answer() const {
    const int selected=choices_->checkedId();
    if(selected==customId_) return custom_->toPlainText().trimmed();
    if(selected>=0 && selected<optionValues_.size()) return optionValues_[selected].toObject().value(QStringLiteral("label")).toString();
    return {};
}

void AiImportQuestionDialog::updateContinue() {
    const auto text=answer();
    continue_->setEnabled(!text.isEmpty() && text.size()<=8000);
}
