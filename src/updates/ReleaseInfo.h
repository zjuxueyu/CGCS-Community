#pragma once

#include <QByteArray>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QRegularExpression>
#include <QUrl>
#include <QVersionNumber>
#include <optional>

namespace cgcs::updates {

inline const QString repository = QStringLiteral("https://github.com/zjuxueyu/CGCS-Community");
inline const QUrl latestApi(QStringLiteral("https://api.github.com/repos/zjuxueyu/CGCS-Community/releases/latest"));
inline constexpr qint64 metadataLimit = 2 * 1024 * 1024;

struct Package {
    QString name;
    QUrl url;
    QByteArray sha256;
    qint64 bytes = 0;
    bool delta = false;
};

struct Release {
    QString version;
    QString notes;
    std::optional<Package> package;

    QUrl page() const { return QUrl(repository + "/releases/tag/v" + version); }
    bool newerThan(const QString& current) const {
        return QVersionNumber::fromString(version) > QVersionNumber::fromString(current);
    }
};

inline bool isVersion(const QString& text) {
    static const QRegularExpression pattern(QStringLiteral(R"(\A(?:0|[1-9][0-9]{0,5})(?:\.(?:0|[1-9][0-9]{0,5})){2}\z)"));
    return pattern.match(text).hasMatch();
}

inline bool allowedRedirect(const QUrl& target) {
    return target.isValid() && target.scheme() == "https" && target.userInfo().isEmpty()
        && target.port(443) == 443 && !target.hasFragment()
        && (target.host() == "release-assets.githubusercontent.com"
            || target.host() == "objects.githubusercontent.com");
}

// Never use arbitrary URLs or file names from release notes. A missing digest
// disables automatic download, but users can still open the official release.
inline std::optional<Release> parseRelease(const QByteArray& data, const QString& current) {
    if (data.size() > metadataLimit || !isVersion(current)) return {};
    const auto doc = QJsonDocument::fromJson(data).object();
    const auto tag = doc.value("tag_name").toString();
    if (!tag.startsWith('v') || !isVersion(tag.mid(1)) ||
        doc.value("draft").toBool(true) || doc.value("prerelease").toBool(true)) return {};
    Release r{tag.mid(1), doc.value("body").toString().left(4000), std::nullopt};
    if (doc.value("html_url").toString() != r.page().toString()) return {};
    const auto delta = QStringLiteral("CGCS-Update-%1-to-%2.exe").arg(current, r.version);
    const auto assets = doc.value("assets").toArray();
    for (const auto& value : assets) {
        const auto asset = value.toObject();
        const auto name = asset.value("name").toString();
        if (name != delta && name != "CGCS_Setup.exe") continue;
        const auto url = repository + "/releases/download/" + tag + "/" + name;
        const auto digest = asset.value("digest").toString();
        const auto bytes = asset.value("size").toInteger(-1);
        static const QRegularExpression sha(QStringLiteral(R"(\Asha256:[0-9a-f]{64}\z)"));
        if (asset.value("state").toString() != "uploaded" || asset.value("browser_download_url").toString() != url
            || !sha.match(digest).hasMatch() || bytes <= 0 || bytes > 1024LL * 1024 * 1024) continue;
        r.package = Package{name, QUrl(url), QByteArray::fromHex(digest.mid(7).toLatin1()), bytes, name == delta};
        if (name == delta) break;
    }
    return r;
}
} // namespace cgcs::updates
