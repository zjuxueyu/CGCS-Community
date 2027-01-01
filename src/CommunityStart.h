#pragma once
#include "ui/UiLanguage.h"
#include <QApplication>
#include <QCheckBox>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QLabel>
#include <QMessageBox>
#include <QProcess>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QUrl>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include "AppVersion.h"
#include "updates/ReleaseUpdates.h"

namespace cgcs::community {
inline const QStringList &exampleFiles() {
    static const QStringList names = {"01-Robot.cgcs", "02-Frame.cgcs", "03-Membrane.cgcs"};
    return names;
}

inline QString examplePath(const QString &name) {
    return QDir(QCoreApplication::applicationDirPath()).filePath("examples/" + name);
}

// Never modify the bundled data. A second open also gets a separate workspace.
inline QString personalCopy(const QString &name) {
    const QString userDocs = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
    if (userDocs.isEmpty() || !exampleFiles().contains(name)) return {};
    const QDir folder(QDir(userDocs).filePath("CGCS/Examples"));
    if (!folder.mkpath(".")) return {};
    for (int i = 1; i <= 9999; ++i) {
        const QString dest = folder.filePath(i == 1 ? name :
            QFileInfo(name).completeBaseName() + "-" + QString::number(i) + ".cgcs");
        if (QFileInfo::exists(dest)) continue;
        if (QFile::copy(examplePath(name), dest)) return dest;
        if (!QFileInfo::exists(dest)) break;
    }
    return {};
}

inline QString welcome(QWidget *parent, bool force) {
    const QString key = "Community/showWelcome";
    QSettings settings;
    if (!force && !settings.value(key,true).toBool()) return {};
    if (!QFileInfo::exists(examplePath(exampleFiles().first()))) return {};
    QDialog dlg(parent);
    dlg.setWindowTitle(QStringLiteral("CGCS Community · ") + gt::app::kDisplayVersion);
    dlg.setMinimumWidth(gt::ui::isEnglish() ? 600 : 520);
    dlg.setStyleSheet("QDialog{background:#101a26;} QLabel,QCheckBox{color:#cddbea;}"
        "QPushButton{background:#1d3043;color:#f3f7fb;border:1px solid #415369;padding:10px 15px;"
        "border-radius:7px;text-align:left;} QPushButton:hover{background:#29435d;border-color:#ff8955;}"
        "QPushButton:focus{border-color:#ff8955;}");
    auto *box = new QVBoxLayout(&dlg);
    box->setContentsMargins(24,20,24,22);
    box->setSpacing(10);
    auto *title = new QLabel(QStringLiteral("<b style='font-size:21px;color:#ff8c54'>CGCS</b>"
        "　<span style='color:white;font-size:18px'>打开第一个工程</span>"), &dlg);
    if (gt::ui::isEnglish()) title->setText(QStringLiteral("<b style='font-size:21px;color:#ff8c54'>CGCS</b>　<span style='color:white;font-size:18px'>Open a starter project</span>"));
    box->addWidget(title);
    box->addWidget(new QLabel(QStringLiteral("三个算例都含计算结果。打开时会在文档目录创建一份副本。"), &dlg));
    const QStringList labels = {
        QStringLiteral("01　六杆机器人跌落　　回放断索、触地与回弹"),
        QStringLiteral("02　小网架　　　　　　查看最大位移与节点位置"),
        QStringLiteral("03　伞状膜　　　　　　查看等应力找形结果")};
    QString selected;
    for (int i=0;i<labels.size();++i) {
        auto *button = new QPushButton(labels.at(i),&dlg);
        button->setEnabled(QFileInfo::exists(examplePath(exampleFiles().at(i))));
        button->setCursor(Qt::PointingHandCursor);
        box->addWidget(button);
        QObject::connect(button,&QPushButton::clicked,&dlg,[&dlg,&selected,i](){
            selected=personalCopy(exampleFiles().at(i));
            if (!selected.isEmpty()) dlg.accept();
            else QMessageBox::warning(&dlg,QStringLiteral("无法复制示例"),
                QStringLiteral("请检查文档目录的写入权限，或手动将 examples 中的工程另存到可写目录。"));
        });
    }
    auto *actions=new QHBoxLayout;
    box->addLayout(actions);
    auto *guide=new QPushButton(QStringLiteral("图文教程 / Guide"),&dlg);
    actions->addWidget(guide);
    QObject::connect(guide,&QPushButton::clicked,&dlg,[](){
        auto url = QUrl::fromLocalFile(QDir(QCoreApplication::applicationDirPath()).filePath("START.html"));
        if (gt::ui::isEnglish()) url.setFragment(QStringLiteral("en"));
        QDesktopServices::openUrl(url);
    });
    auto* updates = new QPushButton(gt::ui::isEnglish() ? QStringLiteral("Check for updates") : QStringLiteral("检查更新"), &dlg);
    actions->addWidget(updates);
    QObject::connect(updates, &QPushButton::clicked, &dlg, [&dlg] { cgcs::updates::checkNow(&dlg); });
    auto* language = new QPushButton(gt::ui::isEnglish() ? QStringLiteral("简体中文") : QStringLiteral("English"), &dlg);
    language->setObjectName(QStringLiteral("languageButton"));
    actions->addWidget(language);
    QObject::connect(language, &QPushButton::clicked, &dlg, [&] {
        const QString code = gt::ui::isEnglish() ? QStringLiteral("zh") : QStringLiteral("en");
        settings.setValue(QStringLiteral("ui/language"),code);
        QMessageBox::information(&dlg,QStringLiteral("CGCS"),gt::ui::isEnglish()
            ? QStringLiteral("下次启动 CGCS 时将使用简体中文。")
            : QStringLiteral("CGCS will open in English the next time you start it."));
    });
    auto *empty=new QPushButton(QStringLiteral("进入工作区"),&dlg);
    actions->addWidget(empty);
    QObject::connect(empty,&QPushButton::clicked,&dlg,&QDialog::reject);
    auto *show=new QCheckBox(QStringLiteral("启动时显示　·　按 F1 可再次打开"),&dlg);
    show->setChecked(settings.value(key,true).toBool());
    box->addWidget(show);
    dlg.exec();
    settings.setValue(key,show->isChecked());
    return selected;
}
} // namespace cgcs::community
