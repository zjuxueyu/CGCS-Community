#include "ai/AiImageInput.h"

#include <QBuffer>
#include <QFileInfo>
#include <QImageReader>
#include <QMimeData>
#include <QPainter>
#include <QUrl>

#include <algorithm>

namespace gt::ai {
namespace {

// A PNG above this size is a photo or a rendering, which JPEG holds in a
// fraction of the bytes; line drawings and UI screenshots stay below it.
constexpr qsizetype kMaxPngBytes = 600 * 1024;

QStringList readableImageSuffixes() {
    QStringList suffixes;
    for (const QByteArray& format : QImageReader::supportedImageFormats()) {
        const QString suffix = QString::fromLatin1(format).toLower();
        // Vector and icon formats are not pictures of a structure.
        if (suffix == QStringLiteral("svg") || suffix == QStringLiteral("svgz") || suffix == QStringLiteral("ico")
            || suffix == QStringLiteral("cur") || suffix == QStringLiteral("icns")) {
            continue;
        }
        if (!suffixes.contains(suffix)) suffixes << suffix;
    }
    return suffixes;
}

QStringList localImageFiles(const QMimeData* data) {
    QStringList files;
    if (data == nullptr || !data->hasUrls()) return files;
    for (const QUrl& url : data->urls()) {
        if (!url.isLocalFile()) return {};
        const QString path = url.toLocalFile();
        // A mixed selection is not an image drop.
        if (!isReadableImageFile(path)) return {};
        files << path;
    }
    return files;
}

QByteArray encoded(const QImage& image, const char* format, int quality) {
    QByteArray bytes;
    QBuffer buffer(&bytes);
    buffer.open(QIODevice::WriteOnly);
    if (!image.save(&buffer, format, quality)) return {};
    return bytes;
}

} // namespace

ImageAttachment encodeImageAttachment(const QImage& source) {
    ImageAttachment attachment;
    if (source.isNull()) return attachment;
    QImage image = source;
    if (std::max(image.width(), image.height()) > kMaxImageSide) {
        image = image.scaled(kMaxImageSide, kMaxImageSide, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    }
    QByteArray bytes = encoded(image, "PNG", -1);
    attachment.mediaType = QStringLiteral("image/png");
    if (bytes.isEmpty() || bytes.size() > kMaxPngBytes) {
        // JPEG has no alpha: transparent areas go white, as a viewer shows them.
        QImage opaque(image.size(), QImage::Format_RGB32);
        opaque.fill(Qt::white);
        QPainter painter(&opaque);
        painter.drawImage(0, 0, image);
        painter.end();
        const QByteArray jpeg = encoded(opaque, "JPEG", 88);
        if (!jpeg.isEmpty() && (bytes.isEmpty() || jpeg.size() < bytes.size())) {
            bytes = jpeg;
            attachment.mediaType = QStringLiteral("image/jpeg");
        }
    }
    if (bytes.isEmpty()) return {};
    attachment.base64 = bytes.toBase64();
    attachment.width = image.width();
    attachment.height = image.height();
    return attachment;
}

bool isReadableImageFile(const QString& path) {
    static const QStringList suffixes = readableImageSuffixes();
    const QFileInfo info(path);
    return info.isFile() && suffixes.contains(info.suffix().toLower());
}

bool mimeDataCarriesImages(const QMimeData* data) {
    if (data == nullptr) return false;
    if (!localImageFiles(data).isEmpty()) return true;
    return data->hasImage() && !data->hasText();
}

QList<QImage> imagesFromMimeData(const QMimeData* data) {
    QList<QImage> images;
    if (data == nullptr) return images;
    const QStringList files = localImageFiles(data);
    if (!files.isEmpty()) {
        for (const QString& path : files) {
            QImageReader reader(path);
            reader.setAutoTransform(true); // phone photos carry their rotation as metadata
            const QImage image = reader.read();
            if (!image.isNull()) images << image;
        }
        return images;
    }
    if (data->hasImage() && !data->hasText()) {
        const QImage image = qvariant_cast<QImage>(data->imageData());
        if (!image.isNull()) images << image;
    }
    return images;
}

bool ChatInputEdit::canInsertFromMimeData(const QMimeData* source) const {
    return (onImages && mimeDataCarriesImages(source)) || QPlainTextEdit::canInsertFromMimeData(source);
}

void ChatInputEdit::insertFromMimeData(const QMimeData* source) {
    if (onImages && mimeDataCarriesImages(source)) {
        onImages(imagesFromMimeData(source));
        return;
    }
    QPlainTextEdit::insertFromMimeData(source);
}

} // namespace gt::ai
