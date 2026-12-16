#pragma once

#include "ai/AiNativeTools.h"

#include <QImage>
#include <QList>
#include <QPlainTextEdit>

#include <functional>

class QMimeData;

namespace gt::ai {

// Images one message may carry.
constexpr int kMaxImagesPerMessage = 4;
// Longer side of an image as sent; larger ones are scaled down.
constexpr int kMaxImageSide = 1568;

// Scales the image to at most kMaxImageSide and encodes it (PNG, or JPEG
// when the PNG would be large). A null image gives an empty attachment.
ImageAttachment encodeImageAttachment(const QImage& image);

// Images in clipboard or drag data: local image files, or raw image data
// that does not come with text (a copied spreadsheet range carries both a
// picture and its text; that is pasted as text).
bool mimeDataCarriesImages(const QMimeData* data);
QList<QImage> imagesFromMimeData(const QMimeData* data);

// Whether the file is an image in a format Qt can read here.
bool isReadableImageFile(const QString& path);

// The chat input: pasted or dropped images go to onImages instead of the text.
class ChatInputEdit : public QPlainTextEdit {
public:
    using QPlainTextEdit::QPlainTextEdit;
    std::function<void(const QList<QImage>&)> onImages;

protected:
    bool canInsertFromMimeData(const QMimeData* source) const override;
    void insertFromMimeData(const QMimeData* source) override;
};

} // namespace gt::ai
