#pragma once

#include "ReleaseInfo.h"
#include <QCryptographicHash>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QSaveFile>
#include <QTimer>
#include <functional>

namespace cgcs::updates {

inline QNetworkRequest requestFor(const QUrl& url) {
    QNetworkRequest request(url);
    request.setHeader(QNetworkRequest::UserAgentHeader, QStringLiteral("CGCS-Community-Updater"));
    request.setRawHeader("Accept-Encoding", "identity");
    request.setAttribute(QNetworkRequest::CookieLoadControlAttribute, QNetworkRequest::Manual);
    request.setAttribute(QNetworkRequest::CookieSaveControlAttribute, QNetworkRequest::Manual);
    request.setAttribute(QNetworkRequest::AuthenticationReuseAttribute, QNetworkRequest::Manual);
    request.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::ManualRedirectPolicy);
    request.setTransferTimeout(30000);
    return request;
}

using OnRelease = std::function<void(std::optional<Release>)>;
inline void fetchLatest(QNetworkAccessManager& network, const QString& current, OnRelease done) {
    auto request = requestFor(latestApi);
    request.setRawHeader("Accept", "application/vnd.github+json");
    auto* reply = network.get(request);
    reply->setReadBufferSize(metadataLimit + 1);
    QTimer::singleShot(15000, reply, [reply] { if (reply->isRunning()) reply->abort(); });
    QObject::connect(reply, &QIODevice::readyRead, reply, [reply] {
        if (reply->bytesAvailable() > metadataLimit) reply->abort();
    });
    QObject::connect(reply, &QNetworkReply::finished, &network, [reply, current, done] {
        reply->deleteLater();
        if (reply->error() != QNetworkReply::NoError ||
            reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() != 200) {
            done(std::nullopt);
            return;
        }
        done(parseRelease(reply->readAll(), current));
    });
}

// A partial file is never published. Only a package of the exact length and
// digest announced by GitHub for this release can become an installer.
class VerifiedFile {
public:
    VerifiedFile(const QString& path, const Package& package) : file_(path), package_(package) {}
    bool open() { return file_.open(QIODevice::WriteOnly); }
    bool write(const QByteArray& chunk) {
        if (chunk.isEmpty() || chunk.size() > package_.bytes - bytes_ ||
            file_.write(chunk) != chunk.size()) {
            file_.cancelWriting();
            return false;
        }
        hash_.addData(chunk);
        bytes_ += chunk.size();
        return true;
    }
    qint64 bytes() const { return bytes_; }
    bool finish() {
        return bytes_ == package_.bytes && hash_.result() == package_.sha256 && file_.commit();
    }
private:
    QSaveFile file_;
    Package package_;
    qint64 bytes_ = 0;
    QCryptographicHash hash_{QCryptographicHash::Sha256};
};

class Transfer final : public QObject {
public:
    using Progress = std::function<void(qint64)>;
    using Done = std::function<void(bool)>;

    Transfer(QNetworkAccessManager& network, const Package& pkg, const QString& path,
             Progress progress, Done done)
        : QObject(&network), network_(network), pkg_(pkg), output_(path, pkg),
          progress_(std::move(progress)), done_(std::move(done)) {}

    void start() {
        if (!output_.open()) return complete(false);
        get(pkg_.url, 0);
    }

private:
    void complete(bool ok) {
        deleteLater();
        done_(ok);
    }
    bool drain(QNetworkReply* reply) {
        while (reply->bytesAvailable() > 0) {
            if (!output_.write(reply->read(256 * 1024))) return false;
        }
        progress_(output_.bytes());
        return true;
    }
    void get(const QUrl& url, int redirects) {
        auto* reply = network_.get(requestFor(url));
        reply->setReadBufferSize(512 * 1024);
        connect(reply, &QIODevice::readyRead, this, [this, reply] {
            if (reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() == 200) {
                if (!drain(reply)) reply->abort();
            } else {
                reply->readAll();
            }
        });
        connect(reply, &QNetworkReply::finished, this, [this, reply, redirects] {
            reply->deleteLater();
            if (reply->error() != QNetworkReply::NoError) return complete(false);
            const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
            if (status == 301 || status == 302 || status == 303 || status == 307 || status == 308) {
                const auto dest = reply->attribute(QNetworkRequest::RedirectionTargetAttribute).toUrl();
                if (redirects >= 3 || !allowedRedirect(dest)) return complete(false);
                return get(dest, redirects + 1);
            }
            complete(status == 200 && drain(reply) && output_.finish());
        });
    }

    QNetworkAccessManager& network_;
    Package pkg_;
    VerifiedFile output_;
    Progress progress_;
    Done done_;
};
} // namespace cgcs::updates
