// AI 对话的图片输入：粘贴的截图、拖入的图片文件成为输入框上方的附件（带文字的剪贴板内容仍按文字粘贴），
// 每条消息最多 4 张，可逐张移除；发送后图片随用户消息进入对话记录和请求体（Chat Completions 的 image_url、
// Responses 的 input_image、文本协议同样带图），聊天区显示缩略图；只发图片也能发送；模型拒绝图片后
// 请求里改为一句说明、图片仍留在对话中。构建运行（先把 docs/ai 拷到工作目录的 docs/ai）：
//   python tests/run_solid_modeling_integration_tests.py --source tests/AiImageInputTests.cpp
//          --work-dir build/ai-image-input-tests [--shots DIR]
#include "MainWindow.h"
#include "ai/AiImageInput.h"
#include "ai/AiNativeTools.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QDir>
#include <QDockWidget>
#include <QEventLoop>
#include <QJsonArray>
#include <QJsonDocument>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMimeData>
#include <QPainter>
#include <QPlainTextEdit>
#include <QRandomGenerator>
#include <QSettings>
#include <QTemporaryDir>
#include <QTextDocument>
#include <QTextEdit>
#include <QTimer>
#include <QToolButton>
#include <QUrl>

#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {

template<class Tag, typename Tag::type Member> struct Access {
    friend typename Tag::type member(Tag) { return Member; }
};
#define ACCESS(Name, Type, Field) struct Name { using type = Type; friend type member(Name); }; \
    template struct Access<Name, &Field>;
ACCESS(Conversation, QTextEdit* MainWindow::*, MainWindow::aiConversationEdit_)
ACCESS(InputEdit, QPlainTextEdit* MainWindow::*, MainWindow::aiInputEdit_)
ACCESS(AttachmentPanel, QWidget* MainWindow::*, MainWindow::aiAttachmentPanel_)
ACCESS(BuildDock, void (MainWindow::*)(), MainWindow::buildAiDockWindow)
ACCESS(Dock, QDockWidget* MainWindow::*, MainWindow::aiDock_)
ACCESS(UrlEdit, QLineEdit* MainWindow::*, MainWindow::aiUrlEdit_)
ACCESS(KeyEdit, QLineEdit* MainWindow::*, MainWindow::aiApiKeyEdit_)
ACCESS(Transcript, gt::ai::NativeTranscript MainWindow::*, MainWindow::aiNativeTranscript_)
ACCESS(LoadedPacks, QStringList MainWindow::*, MainWindow::aiLoadedGuidePacks_)
ACCESS(ImagesUnsupported, bool MainWindow::*, MainWindow::aiImageInputUnsupported_)
ACCESS(NativeUnsupported, bool MainWindow::*, MainWindow::aiNativeToolsUnsupported_)
ACCESS(AddImages, void (MainWindow::*)(const QList<QImage>&), MainWindow::addAiPendingImages)
ACCESS(BuildPayload, QJsonObject (MainWindow::*)(const QString&, const QStringList&, bool) const, MainWindow::buildAiRequestPayload)
ACCESS(InsertMime, void (gt::ai::ChatInputEdit::*)(const QMimeData*), gt::ai::ChatInputEdit::insertFromMimeData)
ACCESS(CanInsertMime, bool (gt::ai::ChatInputEdit::*)(const QMimeData*) const, gt::ai::ChatInputEdit::canInsertFromMimeData)
#undef ACCESS

int checks = 0;

void check(bool value, const std::string& message) {
    ++checks;
    std::cout << "  [" << checks << "] " << message << (value ? "" : "  <-- FAILED") << '\n';
    if (!value) {
        throw std::runtime_error(message);
    }
}

void drainEvents(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    loop.exec();
}

QString gShotsDir;

void shoot(MainWindow& window, const QString& name) {
    if (gShotsDir.isEmpty()) {
        return;
    }
    drainEvents(120);
    if (QDockWidget* dock = window.*member(Dock{})) {
        dock->grab().save(QDir(gShotsDir).filePath(name));
    }
}

// 一张像结构截图的图：浅色背景上的网格线。
QImage drawing(int width, int height, const QColor& line) {
    QImage image(width, height, QImage::Format_ARGB32);
    image.fill(QColor(245, 247, 250));
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(line, 2));
    const int step = std::max(20, width / 12);
    for (int x = step; x < width; x += step) {
        painter.drawLine(x, height - 10, width / 2, 10);
        painter.drawLine(x, height - 10, x - step, height - 10);
    }
    painter.end();
    return image;
}

int attachmentCount(QWidget* panel) {
    int count = 0;
    for (QLabel* label : panel->findChildren<QLabel*>(QString(), Qt::FindDirectChildrenOnly)) {
        if (label->objectName().startsWith(QStringLiteral("aiAttachment")) && !label->isHidden()) ++count;
    }
    return count;
}

void pressEnter(QPlainTextEdit* input) {
    QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
    QApplication::sendEvent(input, &enter);
    drainEvents(150);
}

void checkEncoding() {
    const gt::ai::ImageAttachment small = gt::ai::encodeImageAttachment(drawing(800, 500, QColor(40, 90, 200)));
    check(small.mediaType == QStringLiteral("image/png") && small.width == 800 && small.height == 500 && !small.base64.isEmpty(),
          "a line drawing is sent as PNG at its own size");
    QImage decoded;
    check(decoded.loadFromData(QByteArray::fromBase64(small.base64)) && decoded.size() == QSize(800, 500),
          "the attachment decodes back to the image");
    const gt::ai::ImageAttachment large = gt::ai::encodeImageAttachment(drawing(4000, 2000, QColor(200, 60, 40)));
    check(large.width == gt::ai::kMaxImageSide && large.height == gt::ai::kMaxImageSide / 2,
          "a large image is scaled down to the size limit");
    // 照片一样的噪声图：PNG 很大，改用 JPEG。
    QImage noise(1400, 1000, QImage::Format_RGB32);
    QRandomGenerator random(7);
    for (int y = 0; y < noise.height(); ++y) {
        auto* line = reinterpret_cast<QRgb*>(noise.scanLine(y));
        for (int x = 0; x < noise.width(); ++x) line[x] = qRgb(random.bounded(256), random.bounded(256), random.bounded(256));
    }
    const gt::ai::ImageAttachment photo = gt::ai::encodeImageAttachment(noise);
    check(photo.mediaType == QStringLiteral("image/jpeg") && photo.dataUrl().startsWith(QStringLiteral("data:image/jpeg;base64,")),
          "an image whose PNG would be large is sent as JPEG");
    check(gt::ai::encodeImageAttachment(QImage()).base64.isEmpty(), "a null image gives no attachment");
}

void checkAttachments(MainWindow& window, const QString& directory) {
    QWidget* panel = window.*member(AttachmentPanel{});
    auto* input = dynamic_cast<gt::ai::ChatInputEdit*>(window.*member(InputEdit{}));
    check(panel != nullptr && input != nullptr && !panel->isVisible(), "no attachment strip before any image");
    check(window.findChild<QWidget*>(QStringLiteral("aiAttachImageButton")) == nullptr,
          "images come in by paste or drop only: there is no image button");

    // 粘贴截图。
    QMimeData screenshot;
    screenshot.setImageData(drawing(1200, 700, QColor(40, 90, 200)));
    check((input->*member(CanInsertMime{}))(&screenshot), "image data can be pasted into the input");
    (input->*member(InsertMime{}))(&screenshot);
    drainEvents(30);
    check(panel->isVisible() && attachmentCount(panel) == 1 && input->toPlainText().isEmpty(),
          "a pasted screenshot becomes an attachment, not text");

    // 同时带文字和图片的剪贴板内容（如表格区域）按文字粘贴。
    QMimeData cells;
    cells.setText(QStringLiteral("跨度 60 m"));
    cells.setImageData(drawing(200, 100, Qt::black));
    (input->*member(InsertMime{}))(&cells);
    drainEvents(30);
    check(attachmentCount(panel) == 1 && input->toPlainText() == QStringLiteral("跨度 60 m"),
          "clipboard content with text is pasted as text");
    input->clear();

    // 拖入图片文件。
    const QString pngPath = QDir(directory).filePath(QStringLiteral("dome.png"));
    const QString jpgPath = QDir(directory).filePath(QStringLiteral("truss.jpg"));
    check(drawing(900, 600, QColor(20, 140, 90)).save(pngPath) && drawing(640, 480, QColor(160, 80, 20)).save(jpgPath),
          "test image files are written");
    QMimeData files;
    files.setUrls({QUrl::fromLocalFile(pngPath), QUrl::fromLocalFile(jpgPath)});
    check((input->*member(CanInsertMime{}))(&files), "image files can be dropped on the input");
    (input->*member(InsertMime{}))(&files);
    drainEvents(30);
    check(attachmentCount(panel) == 3 && input->toPlainText().isEmpty(), "dropped image files become attachments");

    // 混有非图片文件的拖放不当作图片。
    const QString textPath = QDir(directory).filePath(QStringLiteral("notes.txt"));
    QFile notes(textPath);
    check(notes.open(QIODevice::WriteOnly) && notes.write("notes") > 0, "a text file is written");
    notes.close();
    QMimeData mixed;
    mixed.setUrls({QUrl::fromLocalFile(pngPath), QUrl::fromLocalFile(textPath)});
    check(!gt::ai::mimeDataCarriesImages(&mixed), "a drop that mixes in other files is not an image drop");

    // 上限 4 张。
    (window.*member(AddImages{}))({drawing(300, 200, Qt::red), drawing(300, 200, Qt::blue), drawing(300, 200, Qt::green)});
    drainEvents(30);
    check(attachmentCount(panel) == gt::ai::kMaxImagesPerMessage, "one message carries at most four images");
    shoot(window, QStringLiteral("image-attachments.png"));

    // 逐张移除。
    auto* remove = panel->findChild<QToolButton*>(QStringLiteral("aiAttachmentRemove2"));
    check(remove != nullptr, "each attachment has a remove button");
    remove->click();
    drainEvents(30);
    check(attachmentCount(panel) == 3 && panel->isVisible(), "the remove button drops that image");
}

QByteArray payloadJson(MainWindow& window, const QString& message, bool nativeTools) {
    return QJsonDocument((window.*member(BuildPayload{}))(message, {}, nativeTools)).toJson(QJsonDocument::Compact);
}

void checkSending(MainWindow& window) {
    QWidget* panel = window.*member(AttachmentPanel{});
    QPlainTextEdit* input = window.*member(InputEdit{});
    QTextEdit* conversation = window.*member(Conversation{});
    gt::ai::NativeTranscript& transcript = window.*member(Transcript{});

    const QString request = QStringLiteral("按这张图建一个网架，跨度 60 m");
    input->setPlainText(request);
    pressEnter(input);
    const gt::ai::NativeTranscript::Message* last = transcript.last();
    check(last != nullptr && last->role == QStringLiteral("user") && last->content == request && last->images.size() == 3,
          "the sent message carries its text and three images");
    check(attachmentCount(panel) == 0 && !panel->isVisible() && input->toPlainText().isEmpty(),
          "sending clears the input and the attachment strip");
    check(conversation->toHtml().count(QStringLiteral("cgcs-chat-image:")) == 3 && conversation->toPlainText().contains(request),
          "the chat shows the three thumbnails and the text");
    check((window.*member(LoadedPacks{})).contains(QStringLiteral("image_input")), "a message with images loads the image guide");
    shoot(window, QStringLiteral("image-message-sent.png"));
    if (!gShotsDir.isEmpty()) {
        // 整个对话文档（不受滚动位置影响），核对缩略图与文字的排版。
        QTextDocument* document = conversation->document();
        QImage page(document->size().toSize().expandedTo(QSize(1, 1)), QImage::Format_ARGB32);
        page.fill(QColor(27, 32, 38));
        QPainter painter(&page);
        document->drawContents(&painter);
        painter.end();
        page.save(QDir(gShotsDir).filePath(QStringLiteral("image-chat-document.png")));
    }

    // 请求体：三种协议都带图。
    QLineEdit* url = window.*member(UrlEdit{});
    url->setText(QStringLiteral("https://example.invalid/v1/chat/completions"));
    QByteArray chat = payloadJson(window, request, true);
    check(chat.count("\"type\":\"image_url\"") == 3 && chat.count("\"url\":\"data:image/") == 3
              && chat.contains("image_input.md"),
          "Chat Completions request: three image_url parts and the image guide");
    url->setText(QStringLiteral("https://example.invalid/v1/responses"));
    QByteArray responses = payloadJson(window, request, true);
    check(responses.count("\"type\":\"input_image\"") == 3 && !responses.contains("\"type\":\"image_url\""),
          "Responses request: three input_image parts");
    const QByteArray textProtocol = payloadJson(window, request, false);
    check(textProtocol.count("\"type\":\"input_image\"") == 3 && textProtocol.contains("随本次请求附 3 张图片"),
          "text protocol request carries the images with the current request");
    const QByteArray followUp = payloadJson(window, QStringLiteral("继续执行计划。"), false);
    check(followUp.count("\"type\":\"input_image\"") == 3, "later rounds of the text protocol keep the images in the history");

    // 模型拒绝图片后：请求里是一句说明，图片仍在对话中。
    window.*member(ImagesUnsupported{}) = true;
    url->setText(QStringLiteral("https://example.invalid/v1/chat/completions"));
    chat = payloadJson(window, request, true);
    check(!chat.contains("data:image/") && chat.contains("不支持图片输入") && transcript.imageCount() == 3,
          "a model without image input gets a note; the images stay for another model");
    check(!payloadJson(window, request, false).contains("data:image/"), "the text protocol leaves the images out too");
    window.*member(ImagesUnsupported{}) = false;
    url->clear();

    // 只发图片。
    (window.*member(AddImages{}))({drawing(500, 300, Qt::darkCyan)});
    drainEvents(30);
    pressEnter(input);
    last = transcript.last();
    check(last != nullptr && last->images.size() == 1 && last->content.contains(QStringLiteral("只发了图片")),
          "an image without text is sent with a placeholder text");
    check(transcript.imageCount() == 4 && (window.*member(LoadedPacks{})).contains(QStringLiteral("modelling")),
          "an image-only message also loads the modelling guide");
    check(conversation->toHtml().count(QStringLiteral("cgcs-chat-image:")) == 4, "its thumbnail is in the chat");

    // 再发新图：最早的图片移出上下文。
    (window.*member(AddImages{}))({drawing(500, 300, Qt::darkMagenta)});
    input->setPlainText(QStringLiteral("再看这张"));
    pressEnter(input);
    check(transcript.imageCount() == 2, "older images leave the conversation when new ones arrive");
    bool noted = false;
    for (const auto& message : transcript.messages()) {
        noted = noted || (message.content.startsWith(request) && message.content.contains(QStringLiteral("已移出上下文")));
    }
    check(noted, "the message that lost its images says so");
}

} // namespace

int main(int argc, char** argv) {
    std::cout << std::unitbuf;
    QApplication app(argc, argv);
    QTemporaryDir settingsDirectory;
    QTemporaryDir imageDirectory;
    QCoreApplication::setOrganizationName(QStringLiteral("CGCS-AiImageInput"));
    QCoreApplication::setApplicationName(QStringLiteral("AiImageInput"));
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDirectory.path());
    gt::ui::UiScale::instance().initialize();
    // 发送会弹“未连接”提示框：自动关掉，测试不被阻塞，也不访问网络。
    QTimer modalCloser;
    QObject::connect(&modalCloser, &QTimer::timeout, []() {
        if (auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget())) {
            box->done(0);
        }
    });
    modalCloser.start(50);
    int code = 0;
    try {
        checkEncoding();
        MainWindow window;
        window.resize(1400, 900);
        window.show();
        if (window.*member(Dock{}) == nullptr) {
            (window.*member(BuildDock{}))();
        }
        (window.*member(UrlEdit{}))->clear();
        (window.*member(KeyEdit{}))->clear();
        (window.*member(Dock{}))->show();
        drainEvents(200);
        gShotsDir = argc > 1 ? QString::fromLocal8Bit(argv[1]) : QString();
        if (!gShotsDir.isEmpty()) {
            QDir().mkpath(gShotsDir);
        }
        checkAttachments(window, imageDirectory.path());
        checkSending(window);
        std::cout << "AiImageInputTests passed " << checks << " checks\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED " << error.what() << " (after " << checks << " checks)\n";
        code = 1;
    }
    std::_Exit(code);
}
