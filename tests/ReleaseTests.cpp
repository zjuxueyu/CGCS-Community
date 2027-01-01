// Standalone test: link Qt6Core and Qt6Network. No installation or download.
// Optional --live reads only public metadata from the official GitHub release.
#include "updates/ReleaseNetwork.h"
#include <QCoreApplication>
#include <QTemporaryDir>
#include <QDebug>
#include <QEventLoop>
#include <cstring>
#include <cstdlib>

using namespace cgcs::updates;
#define CHECK(expr) do { if (!(expr)) { qCritical() << "FAILED" << __LINE__ << #expr; return 1; } } while (false)

// Drive the same request, redirect, streaming and commit path without contacting
// GitHub or counting a download of any real release asset.
class TestReply final : public QNetworkReply {
public:
    TestReply(QObject* parent, const QUrl& url, const QUrl& location, QByteArray contents)
        : QNetworkReply(parent), body(std::move(contents)) {
        setUrl(url);
        setAttribute(QNetworkRequest::HttpStatusCodeAttribute, location.isEmpty() ? 200 : 302);
        if (!location.isEmpty()) setAttribute(QNetworkRequest::RedirectionTargetAttribute, location);
        open(QIODevice::ReadOnly | QIODevice::Unbuffered);
        QTimer::singleShot(0, this, [this] {
            emit readyRead();
            if (!isFinished()) { setFinished(true); emit finished(); }
        });
    }
    void abort() override {
        if (isFinished()) return;
        setError(OperationCanceledError, "cancelled");
        setFinished(true);
        emit finished();
    }
    qint64 bytesAvailable() const override { return body.size(); }
private:
    qint64 readData(char* out, qint64 maxSize) override {
        const auto n = qMin<qint64>(maxSize, body.size());
        std::memcpy(out, body.constData(), static_cast<size_t>(n));
        body.remove(0, n);
        return n;
    }
    QByteArray body;
};

class TestNetwork final : public QNetworkAccessManager {
public:
    QUrl redirect;
    QByteArray response;
    int requests = 0;
    QNetworkReply* createRequest(Operation, const QNetworkRequest& request, QIODevice*) override {
        ++requests;
        if (requests == 1) return new TestReply(this, request.url(), redirect, "redirect");
        return new TestReply(this, request.url(), {}, response);
    }
};

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    const QString tag = "v0.12.10";
    const QString old = "0.12.9";
    const QByteArray bytes("installer data");
    const auto digest = QCryptographicHash::hash(bytes, QCryptographicHash::Sha256);
    const auto asset = [&](const QString& file) {
        return QJsonObject{{"name", file}, {"size", bytes.size()}, {"state", "uploaded"},
            {"browser_download_url", repository + "/releases/download/" + tag + "/" + file},
            {"digest", "sha256:" + QString::fromLatin1(digest.toHex())}};
    };
    const auto full = asset("CGCS_Setup.exe");
    auto delta = asset("CGCS-Update-0.12.9-to-0.12.10.exe");
    QJsonObject data{{"tag_name", tag}, {"html_url", repository + "/releases/tag/" + tag},
        {"draft", false}, {"prerelease", false}, {"assets", QJsonArray{full, delta}}};
    const auto read = [&] { return parseRelease(QJsonDocument(data).toJson(), old); };
    const auto latest = read();
    CHECK(latest && latest->package && latest->package->delta && latest->package->sha256 == digest);
    CHECK(latest->newerThan(old) && !latest->newerThan("0.13.0") && !latest->newerThan("0.12.10"));
    CHECK(!isVersion("0.12.1-alpha") && !isVersion("0.12") && !isVersion("00.12.1"));
    CHECK(!parseRelease("{", old) && !parseRelease(QByteArray(metadataLimit+1, 'x'), old));
    for (const char* key : {"draft", "prerelease"}) {
        data[key] = true;
        CHECK(!read());
        data[key] = false;
    }
    data["tag_name"] = "v0.12.10-rc1";
    CHECK(!read());
    data["tag_name"] = tag;
    delta["browser_download_url"] = "https://example.com/unrelated.exe";
    data["assets"] = QJsonArray{delta, full};
    CHECK(read()->package && !read()->package->delta);
    data["assets"] = QJsonArray{delta};
    CHECK(!read()->package);
    auto invalid = full;
    invalid["digest"] = "sha256:";
    data["assets"] = QJsonArray{invalid};
    CHECK(!read()->package);
    CHECK(allowedRedirect(QUrl("https://release-assets.githubusercontent.com/github-production-release-asset/a?x=2")));
    CHECK(!allowedRedirect(QUrl("https://github.com.bad.example/a")));
    CHECK(!allowedRedirect(QUrl("http://objects.githubusercontent.com/a")));
    CHECK(!allowedRedirect(QUrl("https://objects.githubusercontent.com:555/a")));
    CHECK(!allowedRedirect(QUrl("https://bad@objects.githubusercontent.com/a")));
    QTemporaryDir dir;
    CHECK(dir.isValid());
    const QString file = dir.filePath("setup.bin");
    for (auto wrong : {QByteArray("installer fake"), bytes.left(3), bytes+"x"}) {
        VerifiedFile out(file, *latest->package);
        CHECK(out.open());
        CHECK(!out.write(wrong) || !out.finish());
        CHECK(!QFile::exists(file));
    }
    {
        VerifiedFile out(file, *latest->package);
        CHECK(out.open() && out.write(bytes.left(4)) && out.write(bytes.mid(4)) && out.finish());
        QFile result(file);
        CHECK(result.open(QIODevice::ReadOnly) && result.readAll()==bytes);
    }
    for (int mode = 0; mode < 3; ++mode) {
        TestNetwork network;
        network.redirect = QUrl(mode == 1 ? "https://example.org/payload" : "https://release-assets.githubusercontent.com/test");
        network.response = mode == 2 ? QByteArray("installer fake") : bytes;
        QEventLoop loop;
        std::optional<bool> success;
        const QString destination = dir.filePath(QString::number(mode));
        auto* transfer = new Transfer(network, *latest->package, destination, [](qint64) {},
            [&](bool ok) { success = ok; loop.quit(); });
        transfer->start();
        QTimer::singleShot(2000, &loop, &QEventLoop::quit);
        if (!success) loop.exec();
        CHECK(success && *success == (mode == 0));
        CHECK(QFile::exists(destination) == (mode == 0));
        CHECK(network.requests == (mode == 1 ? 1 : 2));
    }
    qInfo() << "OK: release selection, downgrade and redirect guards, verified transfers";
    if (!app.arguments().contains("--live")) return 0;
    QNetworkAccessManager network;
    fetchLatest(network, "0.12.0", [&](const std::optional<Release>& release) {
        if (release) qInfo() << release->version << (release->package ? release->package->name : "no package");
        app.exit(release && release->package ? 0 : 2);
    });
    return app.exec();
}
