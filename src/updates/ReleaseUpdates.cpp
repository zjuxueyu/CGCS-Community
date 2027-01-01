#include "ReleaseUpdates.h"
#include "ReleaseNetwork.h"
#include "AppVersion.h"
#include "ui/UiLanguage.h"

#include <QApplication>
#include <QCheckBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QDialog>
#include <QDir>
#include <QFile>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPointer>
#include <QProcess>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QVBoxLayout>
#include <memory>

namespace cgcs::updates {
namespace {
const QString current = QString::fromLatin1(gt::app::kVersion);
const QString autoKey = QStringLiteral("Updates/checkOnStartup");
const QString lastKey = QStringLiteral("Updates/lastAttempt");
const QString skipKey = QStringLiteral("Updates/skipVersion");

QString text(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

class UpdateDialog final : public QDialog {
public:
    explicit UpdateDialog(QWidget* parent) : QDialog(parent) {
        setWindowTitle(text("CGCS 软件更新", "CGCS updates"));
        setMinimumWidth(460);
        setAttribute(Qt::WA_DeleteOnClose);
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(22, 18, 22, 18);
        layout->setSpacing(12);
        auto* heading = new QLabel("CGCS Community   v" + current);
        QFont font = heading->font();
        font.setBold(true);
        font.setPointSize(13);
        heading->setFont(font);
        layout->addWidget(heading);
        status_->setWordWrap(true);
        status_->setTextFormat(Qt::PlainText);
        layout->addWidget(status_);
        notes_->setReadOnly(true);
        notes_->setMaximumHeight(178);
        notes_->hide();
        layout->addWidget(notes_);
        progress_->hide();
        layout->addWidget(progress_);
        auto* automatic = new QCheckBox(text("启动时检查更新（每天最多一次）", "Check on startup (at most once a day)"));
        automatic->setChecked(QSettings().value(autoKey, true).toBool());
        connect(automatic, &QCheckBox::toggled, this, [](bool on) { QSettings().setValue(autoKey, on); });
        layout->addWidget(automatic);
        auto* actions = new QHBoxLayout;
        layout->addLayout(actions);
        auto* browse = new QPushButton(text("发布页", "Release page"));
        actions->addWidget(browse);
        connect(browse, &QPushButton::clicked, this, [this] {
            QDesktopServices::openUrl(release_ ? release_->page() : QUrl(repository + "/releases/latest"));
        });
        actions->addStretch();
        actions->addWidget(skip_);
        actions->addWidget(close_);
        actions->addWidget(action_);
        skip_->hide();
        action_->hide();
        connect(skip_, &QPushButton::clicked, this, [this] {
            QSettings().setValue(skipKey, release_->version);
            reject();
        });
        connect(close_, &QPushButton::clicked, this, &QDialog::reject);
        connect(action_, &QPushButton::clicked, this, [this] {
            if (ready_) launch();
            else download();
        });
        // Enter must never start a download or installer implicitly.
        for (auto* button : findChildren<QPushButton*>()) button->setAutoDefault(false);
        status_->setText(text("正在检查 GitHub 上的最新正式版…", "Checking GitHub for the latest stable release…"));
    }

    void check() {
        open();
        fetchLatest(network_, current, [this](auto release) { showResult(std::move(release)); });
    }

    void showResult(std::optional<Release> result) {
        release_ = std::move(result);
        if (!release_) {
            status_->setText(text("未能获取正式版信息。请稍后重试或打开发布页。", "Could not check for updates. Try later or open the release page."));
        } else if (!release_->newerThan(current)) {
            status_->setText(text("当前已是最新版本。", "CGCS is up to date."));
        } else {
            QString message = text("发现新版本 v%1", "Version %1 is available").arg(release_->version);
            if (release_->package) {
                const auto& pkg = *release_->package;
                message += QStringLiteral("  ·  %1  ·  %2 MiB\n")
                    .arg(pkg.delta ? text("增量更新", "Incremental update") : text("完整安装包", "Full installer"))
                    .arg(double(pkg.bytes) / 1048576., 0, 'f', 1);
                message += text("新版将安装到独立目录，旧版与工程文件保留。", "Installs separately. Your existing version and projects are kept.");
                action_->show();
            } else {
                message += text("。暂无可校验的安装包，请到发布页查看。", ". Visit the release page for download options.");
            }
            status_->setText(message);
            if (!release_->notes.isEmpty()) {
                notes_->setPlainText(release_->notes.section(QStringLiteral("\n---"), 0, 0).trimmed());
                notes_->show();
            }
            skip_->show();
            close_->setText(text("稍后", "Later"));
        }
        adjustSize();
    }

private:
    void failed() {
        status_->setText(text("下载或校验失败，未启动安装。请稍后重试，或从发布页获取完整包。",
                              "Download or verification failed. Nothing was started. Retry or use the release page."));
        progress_->hide();
        action_->setEnabled(true);
        action_->setText(text("重试", "Retry"));
        close_->setText(text("关闭", "Close"));
    }

    void download() {
        const auto& pkg = *release_->package;
        const auto location = QStandardPaths::writableLocation(QStandardPaths::DownloadLocation);
        if (location.isEmpty() || !QDir().mkpath(location)) return failed();
        folder_ = std::make_unique<QTemporaryDir>(QDir(location).filePath("CGCS-" + release_->version + "-XXXXXX"));
        if (!folder_->isValid()) return failed();
        path_ = folder_->filePath(pkg.name);
        skip_->hide();
        progress_->setValue(0);
        progress_->show();
        action_->setEnabled(false);
        status_->setText(text("正在下载并校验 %1", "Downloading and verifying %1").arg(pkg.name));
        close_->setText(text("取消下载", "Cancel"));
        auto* transfer = new Transfer(network_, pkg, path_,
            [this, size = pkg.bytes](qint64 count) { progress_->setValue(int(100 * count / size)); },
            [this](bool ok) {
                if (!ok) return failed();
                folder_->setAutoRemove(false);
                ready_ = true;
                status_->setText(text("SHA-256 校验通过。请先保存工程，再启动安装。\n%1",
                                      "SHA-256 verified. Save your work before starting setup.\n%1")
                                     .arg(QDir::toNativeSeparators(path_)));
                action_->setText(text("启动安装", "Run setup"));
                action_->setEnabled(true);
                close_->setText(text("关闭", "Close"));
            });
        transfer->start();
    }

    void launch() {
        // Check the saved file again, since the user may leave this dialog open.
        QFile file(path_);
        QCryptographicHash hash(QCryptographicHash::Sha256);
        const auto& pkg = *release_->package;
        if (!file.open(QIODevice::ReadOnly) || file.size() != pkg.bytes || !hash.addData(&file)
            || hash.result() != pkg.sha256) {
            ready_ = false;
            return failed();
        }
        QStringList args;
        if (pkg.delta) args << "--source-dir" << QDir::toNativeSeparators(QCoreApplication::applicationDirPath());
        if (!QProcess::startDetached(path_, args, folder_->path())) {
            status_->setText(text("安装程序无法启动。请检查下载目录。\n%1", "Could not start setup. Check the file in Downloads.\n%1").arg(path_));
            return;
        }
        accept();
    }

    QLabel* status_ = new QLabel;
    QPlainTextEdit* notes_ = new QPlainTextEdit;
    QProgressBar* progress_ = new QProgressBar;
    QPushButton* skip_ = new QPushButton(text("跳过此版本", "Skip version"));
    QPushButton* close_ = new QPushButton(text("关闭", "Close"));
    QPushButton* action_ = new QPushButton(text("下载更新", "Download"));
    std::optional<Release> release_;
    std::unique_ptr<QTemporaryDir> folder_;
    QString path_;
    bool ready_ = false;
    QNetworkAccessManager network_;
};

QPointer<UpdateDialog> dialog;
} // namespace

void checkNow(QWidget* parent) {
    if (dialog) {
        dialog->raise();
        dialog->activateWindow();
        return;
    }
    dialog = new UpdateDialog(parent);
    dialog->check();
}

void scheduleCheck(QWidget* mainWindow) {
    QTimer::singleShot(4500, mainWindow, [mainWindow] {
        QSettings settings;
        const auto now = QDateTime::currentSecsSinceEpoch();
        const auto last = settings.value(lastKey, 0).toLongLong();
        if (dialog || !settings.value(autoKey, true).toBool() ||
            (now >= last && now - last < 86400)) return;
        settings.setValue(lastKey, now);
        settings.sync();
        auto* network = new QNetworkAccessManager(mainWindow);
        fetchLatest(*network, current, [network, mainWindow](const auto& release) {
            network->deleteLater();
            if (!release || !release->newerThan(current) || dialog || QApplication::activeModalWidget()
                || !QSettings().value(autoKey, true).toBool()
                || QSettings().value(skipKey).toString() == release->version) return;
            dialog = new UpdateDialog(mainWindow);
            dialog->showResult(release);
            dialog->show();
        });
    });
}
} // namespace cgcs::updates
