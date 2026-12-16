#pragma once

#include <QByteArray>
#include <QString>
#include <QStringDecoder>

namespace gt::util {

// 异常文本解码：本工程以 /utf-8 编译，throw 的中文窄字符串字面量在 ex.what() 里是
// UTF-8 字节；系统 API/第三方库抛出的文本则可能是本地编码(GBK)。先按 UTF-8 严格
// 解码，非法再回退本地编码——两类来源都不乱码。（此前统一 fromLocal8Bit 会把 UTF-8
// 中文按 GBK 解出乱码，状态栏/任务信息受影响。）
inline QString decodeExceptionText(const char* what) {
    const QByteArray raw(what == nullptr ? "" : what);
    QStringDecoder utf8Decoder(QStringDecoder::Utf8, QStringDecoder::Flag::Stateless);
    QString text = utf8Decoder(raw);
    if (!utf8Decoder.hasError()) {
        return text;
    }
    return QString::fromLocal8Bit(raw);
}

} // namespace gt::util
