#include "export/DocxBuilder.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

#include <QByteArray>
#include <QDate>
#include <QFile>

namespace gt::exporting {
namespace {

constexpr int kPageWidthTwips = 11906;   // A4 210mm
constexpr int kPageHeightTwips = 16838;  // A4 297mm
constexpr int kMarginLeftTwips = 1389;   // 24.5mm
constexpr int kMarginRightTwips = 1389;  // 24.5mm
constexpr int kMarginTopTwips = 1304;    // 23.0mm
constexpr int kMarginBottomTwips = 1247; // 22.0mm
constexpr int kContentWidthTwips = kPageWidthTwips - kMarginLeftTwips - kMarginRightTwips; // 9128 twips (~16.10 cm)
constexpr qint64 kEmuPerCm = 360000;

std::array<std::uint32_t, 256> makeCrc32Table() {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint32_t c = i;
        for (int k = 0; k < 8; ++k) {
            c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
        }
        table[i] = c;
    }
    return table;
}

std::uint32_t computeCrc32(const QByteArray& data) {
    static const std::array<std::uint32_t, 256> table = makeCrc32Table();
    std::uint32_t crc = 0xFFFFFFFFu;
    const auto* ptr = reinterpret_cast<const unsigned char*>(data.constData());
    for (qsizetype i = 0; i < data.size(); ++i) {
        crc = table[(crc ^ ptr[i]) & 0xFFu] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

void appendLe16(QByteArray& out, std::uint16_t v) {
    out.append(static_cast<char>(v & 0xFFu));
    out.append(static_cast<char>((v >> 8) & 0xFFu));
}

void appendLe32(QByteArray& out, std::uint32_t v) {
    out.append(static_cast<char>(v & 0xFFu));
    out.append(static_cast<char>((v >> 8) & 0xFFu));
    out.append(static_cast<char>((v >> 16) & 0xFFu));
    out.append(static_cast<char>((v >> 24) & 0xFFu));
}

class MinimalZipWriter {
public:
    void addFile(const QString& pathInZip, const QByteArray& data, bool compress = true) {
        const QByteArray nameUtf8 = pathInZip.toUtf8();
        const std::uint32_t crc = computeCrc32(data);
        const std::uint32_t uncompSize = static_cast<std::uint32_t>(data.size());

        std::uint16_t method = 0; // STORE
        QByteArray payload = data;
        if (compress && data.size() > 64) {
            // qCompress 输出格式：[4字节大端未压缩长度][2字节zlib头][原始DEFLATE流][4字节Adler32]
            const QByteArray qz = qCompress(data, 6);
            if (qz.size() > 10) {
                const QByteArray rawDeflate = qz.mid(6, qz.size() - 10);
                if (rawDeflate.size() < data.size()) {
                    method = 8; // DEFLATE
                    payload = rawDeflate;
                }
            }
        }

        const std::uint32_t compSize = static_cast<std::uint32_t>(payload.size());
        const std::uint32_t localOffset = static_cast<std::uint32_t>(buffer_.size());

        // Local file header
        appendLe32(buffer_, 0x04034B50u);
        appendLe16(buffer_, 20u);     // version needed
        appendLe16(buffer_, 0x0800u); // UTF-8 filename flag
        appendLe16(buffer_, method);
        appendLe16(buffer_, 0u);      // mod time
        appendLe16(buffer_, 0x5421u); // mod date
        appendLe32(buffer_, crc);
        appendLe32(buffer_, compSize);
        appendLe32(buffer_, uncompSize);
        appendLe16(buffer_, static_cast<std::uint16_t>(nameUtf8.size()));
        appendLe16(buffer_, 0u);      // extra length
        buffer_.append(nameUtf8);
        buffer_.append(payload);

        CentralEntry entry;
        entry.nameUtf8 = nameUtf8;
        entry.method = method;
        entry.crc = crc;
        entry.compSize = compSize;
        entry.uncompSize = uncompSize;
        entry.localOffset = localOffset;
        entries_.push_back(entry);
    }

    QByteArray finalize() const {
        QByteArray out = buffer_;
        const std::uint32_t centralDirOffset = static_cast<std::uint32_t>(out.size());
        for (const CentralEntry& e : entries_) {
            appendLe32(out, 0x02014B50u);
            appendLe16(out, 20u);     // version made by
            appendLe16(out, 20u);     // version needed
            appendLe16(out, 0x0800u); // UTF-8
            appendLe16(out, e.method);
            appendLe16(out, 0u);
            appendLe16(out, 0x5421u);
            appendLe32(out, e.crc);
            appendLe32(out, e.compSize);
            appendLe32(out, e.uncompSize);
            appendLe16(out, static_cast<std::uint16_t>(e.nameUtf8.size()));
            appendLe16(out, 0u); // extra
            appendLe16(out, 0u); // comment
            appendLe16(out, 0u); // disk number
            appendLe16(out, 0u); // internal attr
            appendLe32(out, 0u); // external attr
            appendLe32(out, e.localOffset);
            out.append(e.nameUtf8);
        }
        const std::uint32_t centralDirSize = static_cast<std::uint32_t>(out.size()) - centralDirOffset;

        // End of central directory record
        appendLe32(out, 0x06054B50u);
        appendLe16(out, 0u);
        appendLe16(out, 0u);
        appendLe16(out, static_cast<std::uint16_t>(entries_.size()));
        appendLe16(out, static_cast<std::uint16_t>(entries_.size()));
        appendLe32(out, centralDirSize);
        appendLe32(out, centralDirOffset);
        appendLe16(out, 0u); // comment length
        return out;
    }

private:
    struct CentralEntry {
        QByteArray nameUtf8;
        std::uint16_t method = 0;
        std::uint32_t crc = 0;
        std::uint32_t compSize = 0;
        std::uint32_t uncompSize = 0;
        std::uint32_t localOffset = 0;
    };

    QByteArray buffer_;
    QVector<CentralEntry> entries_;
};

QString statusColorHex(const QString& cellText) {
    const QString t = cellText.trimmed();
    if (t.contains(QStringLiteral("不满足"))
        || t.contains(QStringLiteral("超限"))
        || t.contains(QStringLiteral("失败"))
        || t.contains(QStringLiteral("失稳"))
        || t.contains(QStringLiteral("NG"))) {
        return QStringLiteral("B02A37"); // 工程警示红
    }
    if (t.contains(QStringLiteral("注意"))
        || t.contains(QStringLiteral("警告"))
        || t.contains(QStringLiteral("复核"))) {
        return QStringLiteral("B45309"); // 工程提醒琥珀
    }
    if (t.contains(QStringLiteral("满足"))
        || t.contains(QStringLiteral("通过"))
        || t.contains(QStringLiteral("合格"))
        || t.contains(QStringLiteral("OK"))) {
        return QStringLiteral("157347"); // 工程通过绿
    }
    return QString();
}

} // namespace

DocxBuilder::DocxBuilder() = default;

void DocxBuilder::setHeaderFooterTitle(const QString& projectName, const QString& docSubtitle) {
    headerProjectName_ = projectName.trimmed();
    headerDocSubtitle_ = docSubtitle.trimmed().isEmpty() ? QStringLiteral("结构计算书") : docSubtitle.trimmed();
}

QString DocxBuilder::xmlEscape(const QString& text) {
    QString out;
    out.reserve(text.size() + 16);
    for (const QChar ch : text) {
        switch (ch.unicode()) {
            case '&':  out += QStringLiteral("&amp;"); break;
            case '<':  out += QStringLiteral("&lt;"); break;
            case '>':  out += QStringLiteral("&gt;"); break;
            case '"':  out += QStringLiteral("&quot;"); break;
            case '\'': out += QStringLiteral("&apos;"); break;
            case '\r': break;
            default:
                if (ch.unicode() >= 0x20 || ch == QLatin1Char('\t') || ch == QLatin1Char('\n')) {
                    out += ch;
                }
                break;
        }
    }
    return out;
}

QString DocxBuilder::alignToXml(Alignment align) {
    switch (align) {
        case Alignment::Left:    return QStringLiteral("left");
        case Alignment::Center:  return QStringLiteral("center");
        case Alignment::Right:   return QStringLiteral("right");
        case Alignment::Justify: return QStringLiteral("both");
    }
    return QStringLiteral("left");
}

QString DocxBuilder::buildFormattedRuns(const QString& text, const QString& baseRunPrInnerXml) {
    auto emitRun = [&](const QString& seg, const QString& extraPr) -> QString {
        if (seg.isEmpty()) return QString();
        const QString fullPr = baseRunPrInnerXml + extraPr;
        if (fullPr.isEmpty()) {
            return QStringLiteral("<w:r><w:t xml:space=\"preserve\">%1</w:t></w:r>").arg(xmlEscape(seg));
        }
        return QStringLiteral("<w:r><w:rPr>%1</w:rPr><w:t xml:space=\"preserve\">%2</w:t></w:r>")
            .arg(fullPr, xmlEscape(seg));
    };

    if (!text.contains(QStringLiteral("_{")) && !text.contains(QStringLiteral("^{"))) {
        return emitRun(text, QString());
    }

    QString out;
    QString plainBuf;
    const int n = text.size();
    int i = 0;
    while (i < n) {
        if (i + 2 < n && (text[i] == QLatin1Char('_') || text[i] == QLatin1Char('^'))
            && text[i + 1] == QLatin1Char('{')) {
            const int closeIdx = text.indexOf(QLatin1Char('}'), i + 2);
            if (closeIdx > i + 2) {
                if (!plainBuf.isEmpty()) {
                    out += emitRun(plainBuf, QString());
                    plainBuf.clear();
                }
                const QString inner = text.mid(i + 2, closeIdx - i - 2);
                const QString alignVal = (text[i] == QLatin1Char('_'))
                                             ? QStringLiteral("<w:vertAlign w:val=\"subscript\"/>")
                                             : QStringLiteral("<w:vertAlign w:val=\"superscript\"/>");
                out += emitRun(inner, alignVal);
                i = closeIdx + 1;
                continue;
            }
        }
        plainBuf += text[i];
        ++i;
    }
    if (!plainBuf.isEmpty()) {
        out += emitRun(plainBuf, QString());
    }
    return out;
}

QString DocxBuilder::ommlVar(const QString& text) {
    return QStringLiteral(
               "<m:r>"
               "<w:rPr><w:rFonts w:ascii=\"Cambria Math\" w:hAnsi=\"Cambria Math\"/>"
               "<w:sz w:val=\"22\"/><w:szCs w:val=\"22\"/></w:rPr>"
               "<m:t xml:space=\"preserve\">%1</m:t>"
               "</m:r>")
        .arg(xmlEscape(text));
}

QString DocxBuilder::ommlText(const QString& text) {
    return QStringLiteral(
               "<m:r>"
               "<m:rPr><m:sty m:val=\"p\"/></m:rPr>"
               "<w:rPr><w:rFonts w:ascii=\"Cambria Math\" w:hAnsi=\"Cambria Math\"/>"
               "<w:sz w:val=\"22\"/><w:szCs w:val=\"22\"/></w:rPr>"
               "<m:t xml:space=\"preserve\">%1</m:t>"
               "</m:r>")
        .arg(xmlEscape(text));
}

QString DocxBuilder::ommlFrac(const QString& numXml, const QString& denXml) {
    return QStringLiteral("<m:f><m:fPr><m:type m:val=\"bar\"/></m:fPr><m:num>%1</m:num><m:den>%2</m:den></m:f>")
        .arg(numXml, denXml);
}

QString DocxBuilder::ommlSub(const QString& baseXml, const QString& subXml) {
    return QStringLiteral("<m:sSub><m:e>%1</m:e><m:sub>%2</m:sub></m:sSub>").arg(baseXml, subXml);
}

QString DocxBuilder::ommlSup(const QString& baseXml, const QString& supXml) {
    return QStringLiteral("<m:sSup><m:e>%1</m:e><m:sup>%2</m:sup></m:sSup>").arg(baseXml, supXml);
}

QString DocxBuilder::ommlDelim(const QString& innerXml, const QString& begChr, const QString& endChr) {
    return QStringLiteral("<m:d><m:dPr><m:begChr m:val=\"%1\"/><m:endChr m:val=\"%2\"/></m:dPr><m:e>%3</m:e></m:d>")
        .arg(xmlEscape(begChr), xmlEscape(endChr), innerXml);
}

QString DocxBuilder::addMedia(const QByteArray& pngBytes) {
    const int idx = mediaEntries_.size() + 1;
    const QString rId = QStringLiteral("rId%1").arg(idx + 4); // rId1..4 保留给 styles/settings/header/footer
    const QString fileName = QStringLiteral("image%1.png").arg(idx);
    mediaEntries_.push_back(MediaEntry{rId, fileName, pngBytes});
    return rId;
}

QString DocxBuilder::buildDrawingXml(const QString& rId,
                                     int docPrId,
                                     const QString& name,
                                     qint64 cxEmu,
                                     qint64 cyEmu) const {
    return QStringLiteral(
               "<w:drawing>"
               "<wp:inline distT=\"0\" distB=\"0\" distL=\"0\" distR=\"0\">"
               "<wp:extent cx=\"%1\" cy=\"%2\"/>"
               "<wp:effectExtent l=\"0\" t=\"0\" r=\"0\" b=\"0\"/>"
               "<wp:docPr id=\"%3\" name=\"%4\"/>"
               "<wp:cNvGraphicFramePr>"
               "<a:graphicFrameLocks xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\" noChangeAspect=\"1\"/>"
               "</wp:cNvGraphicFramePr>"
               "<a:graphic xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\">"
               "<a:graphicData uri=\"http://schemas.openxmlformats.org/drawingml/2006/picture\">"
               "<pic:pic xmlns:pic=\"http://schemas.openxmlformats.org/drawingml/2006/picture\">"
               "<pic:nvPicPr>"
               "<pic:cNvPr id=\"%3\" name=\"%4\"/>"
               "<pic:cNvPicPr/>"
               "</pic:nvPicPr>"
               "<pic:blipFill>"
               "<a:blip r:embed=\"%5\"/>"
               "<a:stretch><a:fillRect/></a:stretch>"
               "</pic:blipFill>"
               "<pic:spPr>"
               "<a:xfrm><a:off x=\"0\" y=\"0\"/><a:ext cx=\"%1\" cy=\"%2\"/></a:xfrm>"
               "<a:prstGeom prst=\"rect\"><a:avLst/></a:prstGeom>"
               "</pic:spPr>"
               "</pic:pic>"
               "</a:graphicData>"
               "</a:graphic>"
               "</wp:inline>"
               "</w:drawing>")
        .arg(cxEmu)
        .arg(cyEmu)
        .arg(docPrId)
        .arg(xmlEscape(name), rId);
}

void DocxBuilder::addCoverPage(const CoverInfo& cover) {
    const QString projectTitle = cover.projectName.trimmed().isEmpty()
                                     ? QStringLiteral("大型空间结构计算书")
                                     : cover.projectName.trimmed();
    const QString dateStr = cover.dateText.trimmed().isEmpty()
                                ? QDate::currentDate().toString(QStringLiteral("yyyy 年 MM 月 dd 日"))
                                : cover.dateText.trimmed();

    // 顶部深蓝装饰条
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr>"
        "<w:pBdr><w:top w:val=\"single\" w:sz=\"36\" w:space=\"4\" w:color=\"1B365D\"/></w:pBdr>"
        "<w:spacing w:before=\"0\" w:after=\"120\"/>"
        "</w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"黑体\"/>"
        "<w:color w:val=\"4A607A\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/></w:rPr>"
        "<w:t>%1</w:t></w:r>"
        "</w:p>")
                    .arg(xmlEscape(cover.projectCode.trimmed().isEmpty()
                                       ? QStringLiteral("CGCS 工程结构计算分析报告")
                                       : QStringLiteral("工程编号：%1").arg(cover.projectCode.trimmed())));

    // 留白
    bodyXml_ += QStringLiteral("<w:p><w:pPr><w:spacing w:before=\"1200\" w:after=\"200\"/></w:pPr></w:p>");

    // 工程名称（一号黑体居中）
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:spacing w:before=\"120\" w:after=\"240\" w:line=\"440\" w:lineRule=\"auto\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"1B365D\"/><w:sz w:val=\"52\"/><w:szCs w:val=\"52\"/></w:rPr>"
        "<w:t>%1</w:t></w:r>"
        "</w:p>")
                    .arg(xmlEscape(projectTitle));

    // 副标题：结构计算书
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr>"
        "<w:pBdr><w:bottom w:val=\"single\" w:sz=\"18\" w:space=\"12\" w:color=\"1B365D\"/></w:pBdr>"
        "<w:spacing w:before=\"80\" w:after=\"900\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"2B547E\"/><w:sz w:val=\"40\"/><w:szCs w:val=\"40\"/></w:rPr>"
        "<w:t>结 构 计 算 书</w:t></w:r>"
        "</w:p>");

    // 封面元数据签署表（居中、下划线风格）
    const QVector<QPair<QString, QString>> metaRows = {
        {QStringLiteral("设 计 单 位"), cover.designUnit.trimmed().isEmpty() ? QStringLiteral(" ") : cover.designUnit.trimmed()},
        {QStringLiteral("结 构 体 系"), cover.structureType.trimmed()},
        {QStringLiteral("设 计 阶 段"), cover.designStage.trimmed()},
        {QStringLiteral("计 算 软 件"), cover.softwareVersion.trimmed()},
        {QStringLiteral("编       制"), cover.designer.trimmed().isEmpty() ? QStringLiteral(" ") : cover.designer.trimmed()},
        {QStringLiteral("校       核"), cover.checker.trimmed().isEmpty() ? QStringLiteral(" ") : cover.checker.trimmed()},
        {QStringLiteral("审       核"), cover.approver.trimmed().isEmpty() ? QStringLiteral(" ") : cover.approver.trimmed()},
        {QStringLiteral("日       期"), dateStr}
    };

    bodyXml_ += QStringLiteral(
        "<w:tbl>"
        "<w:tblPr>"
        "<w:tblW w:w=\"6600\" w:type=\"dxa\"/>"
        "<w:jc w:val=\"center\"/>"
        "<w:tblBorders>"
        "<w:top w:val=\"none\"/><w:left w:val=\"none\"/><w:bottom w:val=\"none\"/>"
        "<w:right w:val=\"none\"/><w:insideH w:val=\"none\"/><w:insideV w:val=\"none\"/>"
        "</w:tblBorders>"
        "<w:tblCellMar><w:top w:w=\"95\" w:type=\"dxa\"/><w:bottom w:w=\"95\" w:type=\"dxa\"/>"
        "<w:left w:w=\"120\" w:type=\"dxa\"/><w:right w:w=\"120\" w:type=\"dxa\"/></w:tblCellMar>"
        "</w:tblPr>"
        "<w:tblGrid><w:gridCol w:w=\"2100\"/><w:gridCol w:w=\"4500\"/></w:tblGrid>");

    for (const auto& [label, val] : metaRows) {
        bodyXml_ += QStringLiteral(
            "<w:tr><w:trPr><w:cantSplit/></w:trPr>"
            "<w:tc><w:tcPr><w:tcW w:w=\"2100\" w:type=\"dxa\"/><w:vAlign w:val=\"center\"/></w:tcPr>"
            "<w:p><w:pPr><w:spacing w:before=\"40\" w:after=\"40\"/><w:jc w:val=\"right\"/></w:pPr>"
            "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"黑体\"/>"
            "<w:b/><w:color w:val=\"1B365D\"/><w:sz w:val=\"24\"/><w:szCs w:val=\"24\"/></w:rPr>"
            "<w:t>%1：</w:t></w:r></w:p></w:tc>"
            "<w:tc><w:tcPr><w:tcW w:w=\"4500\" w:type=\"dxa\"/>"
            "<w:tcBorders><w:bottom w:val=\"single\" w:sz=\"6\" w:space=\"0\" w:color=\"9AA8B8\"/></w:tcBorders>"
            "<w:vAlign w:val=\"center\"/></w:tcPr>"
            "<w:p><w:pPr><w:spacing w:before=\"40\" w:after=\"40\"/><w:jc w:val=\"center\"/></w:pPr>"
            "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
            "<w:color w:val=\"1F2937\"/><w:sz w:val=\"24\"/><w:szCs w:val=\"24\"/></w:rPr>"
            "<w:t xml:space=\"preserve\">%2</w:t></w:r></w:p></w:tc>"
            "</w:tr>")
                        .arg(xmlEscape(label), xmlEscape(val));
    }
    bodyXml_ += QStringLiteral("</w:tbl>");

    // 封面底部落款装饰
    bodyXml_ += QStringLiteral(
        "<w:p><w:pPr><w:spacing w:before=\"1200\" w:after=\"0\"/>"
        "<w:pBdr><w:top w:val=\"single\" w:sz=\"6\" w:space=\"8\" w:color=\"CBD5E1\"/></w:pBdr>"
        "<w:jc w:val=\"center\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"64748B\"/><w:sz w:val=\"18\"/><w:szCs w:val=\"18\"/></w:rPr>"
        "<w:t>本计算书依据国家现行工程结构设计标准，由 CGCS 空间结构设计分析软件生成</w:t></w:r></w:p>");

    // 封面节结束符（无页眉页脚，下一页进入目录节）
    bodyXml_ += QStringLiteral(
        "<w:p><w:pPr><w:sectPr>"
        "<w:pgSz w:w=\"%1\" w:h=\"%2\"/>"
        "<w:pgMar w:top=\"%3\" w:right=\"%4\" w:bottom=\"%5\" w:left=\"%6\" w:header=\"720\" w:footer=\"720\" w:gutter=\"0\"/>"
        "</w:sectPr></w:pPr></w:p>")
                    .arg(kPageWidthTwips)
                    .arg(kPageHeightTwips)
                    .arg(kMarginTopTwips)
                    .arg(kMarginRightTwips)
                    .arg(kMarginBottomTwips)
                    .arg(kMarginLeftTwips);
}

void DocxBuilder::addTableOfContents(const QString& title) {
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr>"
        "<w:pBdr><w:bottom w:val=\"single\" w:sz=\"12\" w:space=\"6\" w:color=\"1B365D\"/></w:pBdr>"
        "<w:spacing w:before=\"80\" w:after=\"220\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"1B365D\"/><w:sz w:val=\"32\"/><w:szCs w:val=\"32\"/></w:rPr>"
        "<w:t>%1</w:t></w:r>"
        "</w:p>")
                    .arg(xmlEscape(title));

    // 标准 Word 自动目录域（配合 settings.xml 的 updateFields=true，在 Word 打开时自动更新精确页码；
    // 同时在域缓存区自动填充完整章节条目，确保在 WPS / LibreOffice / 快速预览中也直接呈现规范目录）。
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:spacing w:before=\"0\" w:after=\"40\"/></w:pPr>"
        "<w:r><w:fldChar w:fldCharType=\"begin\"/></w:r>"
        "<w:r><w:instrText xml:space=\"preserve\"> TOC \\o \"1-3\" \\h \\z \\u </w:instrText></w:r>"
        "<w:r><w:fldChar w:fldCharType=\"separate\"/></w:r>"
        "</w:p>"
        "<!--__CGCS_TOC_ITEMS__-->"
        "<w:p>"
        "<w:pPr><w:spacing w:before=\"120\" w:after=\"40\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"64748B\"/><w:sz w:val=\"18\"/><w:szCs w:val=\"18\"/></w:rPr>"
        "<w:t>（提示：在 Word 中打开时允许“更新域”，或右键目录选择“更新域”，即可自动刷新各章节精确页码。）</w:t></w:r>"
        "<w:r><w:fldChar w:fldCharType=\"end\"/></w:r>"
        "</w:p>");

    // 目录节结束符（无页眉页脚，下一页正文从第 1 页起算）
    bodyXml_ += QStringLiteral(
        "<w:p><w:pPr><w:sectPr>"
        "<w:pgSz w:w=\"%1\" w:h=\"%2\"/>"
        "<w:pgMar w:top=\"%3\" w:right=\"%4\" w:bottom=\"%5\" w:left=\"%6\" w:header=\"720\" w:footer=\"720\" w:gutter=\"0\"/>"
        "</w:sectPr></w:pPr></w:p>")
                    .arg(kPageWidthTwips)
                    .arg(kPageHeightTwips)
                    .arg(kMarginTopTwips)
                    .arg(kMarginRightTwips)
                    .arg(kMarginBottomTwips)
                    .arg(kMarginLeftTwips);
}

void DocxBuilder::addHeading1(const QString& title, bool pageBreakBefore) {
    ++chapterIndex_;
    sectionIndex_ = 0;
    subsectionIndex_ = 0;
    figureIndexInChapter_ = 0;
    tableIndexInChapter_ = 0;

    const QString fullTitle = QStringLiteral("%1  %2").arg(chapterIndex_).arg(title);
    tocEntries_.push_back(TocEntry{1, fullTitle});
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr>"
        "<w:pStyle w:val=\"Heading1\"/>"
        "<w:keepNext/>"
        "%1"
        "</w:pPr>"
        "<w:r><w:t>%2</w:t></w:r>"
        "</w:p>")
                    .arg(pageBreakBefore ? QStringLiteral("<w:pageBreakBefore/>") : QString(),
                         xmlEscape(fullTitle));
}

void DocxBuilder::addHeading2(const QString& title) {
    if (chapterIndex_ <= 0) {
        chapterIndex_ = 1;
    }
    ++sectionIndex_;
    subsectionIndex_ = 0;
    const QString fullTitle = QStringLiteral("%1.%2  %3").arg(chapterIndex_).arg(sectionIndex_).arg(title);
    tocEntries_.push_back(TocEntry{2, fullTitle});
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:pStyle w:val=\"Heading2\"/><w:keepNext/></w:pPr>"
        "<w:r><w:t>%1</w:t></w:r>"
        "</w:p>")
                    .arg(xmlEscape(fullTitle));
}

void DocxBuilder::addHeading3(const QString& title) {
    if (chapterIndex_ <= 0) {
        chapterIndex_ = 1;
    }
    if (sectionIndex_ <= 0) {
        sectionIndex_ = 1;
    }
    ++subsectionIndex_;
    const QString fullTitle =
        QStringLiteral("%1.%2.%3  %4").arg(chapterIndex_).arg(sectionIndex_).arg(subsectionIndex_).arg(title);
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:pStyle w:val=\"Heading3\"/><w:keepNext/></w:pPr>"
        "<w:r><w:t>%1</w:t></w:r>"
        "</w:p>")
                    .arg(xmlEscape(fullTitle));
}

void DocxBuilder::addParagraph(const QString& text, bool firstLineIndent, Alignment align) {
    const QString indentXml = firstLineIndent
                                  ? QStringLiteral("<w:ind w:firstLineChars=\"200\" w:firstLine=\"420\"/>")
                                  : QString();
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:pStyle w:val=\"Normal\"/>%1<w:jc w:val=\"%2\"/></w:pPr>"
        "%3"
        "</w:p>")
                    .arg(indentXml, alignToXml(align), buildFormattedRuns(text));
}

void DocxBuilder::addRichParagraph(const QString& boldPrefix, const QString& bodyText, bool firstLineIndent) {
    const QString indentXml = firstLineIndent
                                  ? QStringLiteral("<w:ind w:firstLineChars=\"200\" w:firstLine=\"420\"/>")
                                  : QString();
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:pStyle w:val=\"Normal\"/>%1<w:jc w:val=\"both\"/></w:pPr>"
        "%2%3"
        "</w:p>")
                    .arg(indentXml,
                         buildFormattedRuns(boldPrefix, QStringLiteral("<w:b/><w:color w:val=\"1B365D\"/>")),
                         buildFormattedRuns(bodyText));
}

void DocxBuilder::addBulletItem(const QString& label, const QString& text) {
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:pStyle w:val=\"Normal\"/>"
        "<w:spacing w:before=\"15\" w:after=\"30\" w:line=\"280\" w:lineRule=\"auto\"/>"
        "<w:ind w:left=\"420\" w:hanging=\"220\"/>"
        "<w:jc w:val=\"both\"/></w:pPr>"
        "%1%2"
        "</w:p>")
                    .arg(buildFormattedRuns(QStringLiteral("▪  ") + label, QStringLiteral("<w:b/><w:color w:val=\"1B365D\"/>")),
                         buildFormattedRuns(text));
}

void DocxBuilder::addCalloutBox(const QString& title,
                                const QStringList& lines,
                                const QString& accentHex,
                                const QString& fillHex) {
    bodyXml_ += QStringLiteral(
        "<w:tbl>"
        "<w:tblPr>"
        "<w:tblW w:w=\"%1\" w:type=\"dxa\"/>"
        "<w:jc w:val=\"center\"/>"
        "<w:tblBorders>"
        "<w:top w:val=\"single\" w:sz=\"4\" w:space=\"0\" w:color=\"D6DFEA\"/>"
        "<w:left w:val=\"single\" w:sz=\"24\" w:space=\"0\" w:color=\"%2\"/>"
        "<w:bottom w:val=\"single\" w:sz=\"4\" w:space=\"0\" w:color=\"D6DFEA\"/>"
        "<w:right w:val=\"single\" w:sz=\"4\" w:space=\"0\" w:color=\"D6DFEA\"/>"
        "</w:tblBorders>"
        "<w:tblCellMar><w:top w:w=\"120\" w:type=\"dxa\"/><w:bottom w:w=\"120\" w:type=\"dxa\"/>"
        "<w:left w:w=\"180\" w:type=\"dxa\"/><w:right w:w=\"160\" w:type=\"dxa\"/></w:tblCellMar>"
        "</w:tblPr>"
        "<w:tblGrid><w:gridCol w:w=\"%1\"/></w:tblGrid>"
        "<w:tr><w:trPr><w:cantSplit/></w:trPr>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%1\" w:type=\"dxa\"/>"
        "<w:shd w:val=\"clear\" w:color=\"auto\" w:fill=\"%3\"/></w:tcPr>")
                    .arg(kContentWidthTwips)
                    .arg(accentHex, fillHex);

    if (!title.trimmed().isEmpty()) {
        bodyXml_ += QStringLiteral(
            "<w:p><w:pPr><w:spacing w:before=\"0\" w:after=\"60\" w:line=\"300\" w:lineRule=\"auto\"/></w:pPr>"
            "<w:r><w:rPr><w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
            "<w:b/><w:color w:val=\"%1\"/><w:sz w:val=\"21\"/><w:szCs w:val=\"21\"/></w:rPr>"
            "<w:t>%2</w:t></w:r></w:p>")
                        .arg(accentHex, xmlEscape(title));
    }

    for (const QString& line : lines) {
        const QString linePr = QStringLiteral(
            "<w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
            "<w:color w:val=\"1F2937\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/>");
        bodyXml_ += QStringLiteral(
            "<w:p><w:pPr><w:spacing w:before=\"20\" w:after=\"40\" w:line=\"300\" w:lineRule=\"auto\"/></w:pPr>"
            "%1</w:p>")
                        .arg(buildFormattedRuns(line, linePr));
    }

    bodyXml_ += QStringLiteral("</w:tc></w:tr></w:tbl>");
    bodyXml_ += QStringLiteral("<w:p><w:pPr><w:spacing w:before=\"0\" w:after=\"80\"/></w:pPr></w:p>");
}

void DocxBuilder::addFormulaLine(const QString& formulaText, const QString& formulaNumber) {
    const int leftW = 1000;
    const int centerW = kContentWidthTwips - 2000;
    const int rightW = 1000;

    // 若公式前带中文说明（如“截面强度：...”），中文部分保持正体深蓝，数学表达式采用 Cambria Math
    QString prefixText;
    QString mathText = formulaText;
    const int colonIdx = formulaText.indexOf(QStringLiteral("："));
    if (colonIdx > 0 && colonIdx < 16) {
        prefixText = formulaText.left(colonIdx + 1) + QStringLiteral("  ");
        mathText = formulaText.mid(colonIdx + 1).trimmed();
    }

    QString formulaRuns;
    if (!prefixText.isEmpty()) {
        formulaRuns += QStringLiteral(
                           "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"黑体\"/>"
                           "<w:color w:val=\"1B365D\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/></w:rPr>"
                           "<w:t xml:space=\"preserve\">%1</w:t></w:r>")
                           .arg(xmlEscape(prefixText));
    }
    formulaRuns += QStringLiteral(
                       "<w:r><w:rPr><w:rFonts w:ascii=\"Cambria Math\" w:hAnsi=\"Cambria Math\" w:eastAsia=\"宋体\"/>"
                       "<w:color w:val=\"111827\"/><w:sz w:val=\"21\"/><w:szCs w:val=\"21\"/></w:rPr>"
                       "<w:t xml:space=\"preserve\">%1</w:t></w:r>")
                       .arg(xmlEscape(mathText));

    bodyXml_ += QStringLiteral(
        "<w:tbl>"
        "<w:tblPr>"
        "<w:tblW w:w=\"%1\" w:type=\"dxa\"/>"
        "<w:jc w:val=\"center\"/>"
        "<w:tblBorders>"
        "<w:top w:val=\"none\"/><w:left w:val=\"none\"/><w:bottom w:val=\"none\"/>"
        "<w:right w:val=\"none\"/><w:insideH w:val=\"none\"/><w:insideV w:val=\"none\"/>"
        "</w:tblBorders>"
        "</w:tblPr>"
        "<w:tblGrid><w:gridCol w:w=\"%2\"/><w:gridCol w:w=\"%3\"/><w:gridCol w:w=\"%4\"/></w:tblGrid>"
        "<w:tr><w:trPr><w:cantSplit/></w:trPr>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%2\" w:type=\"dxa\"/></w:tcPr><w:p/></w:tc>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%3\" w:type=\"dxa\"/><w:vAlign w:val=\"center\"/></w:tcPr>"
        "<w:p><w:pPr><w:spacing w:before=\"45\" w:after=\"45\"/><w:jc w:val=\"center\"/></w:pPr>"
        "%5</w:p></w:tc>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%4\" w:type=\"dxa\"/><w:vAlign w:val=\"center\"/></w:tcPr>"
        "<w:p><w:pPr><w:spacing w:before=\"45\" w:after=\"45\"/><w:jc w:val=\"right\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"4B5563\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/></w:rPr>"
        "<w:t>%6</w:t></w:r></w:p></w:tc>"
        "</w:tr></w:tbl>")
                    .arg(kContentWidthTwips)
                    .arg(leftW)
                    .arg(centerW)
                    .arg(rightW)
                    .arg(formulaRuns, xmlEscape(formulaNumber));
}

void DocxBuilder::addOmmlFormulaLine(const QString& labelPrefix,
                                     const QString& ommlInnerXml,
                                     const QString& formulaNumber) {
    const int leftW = 1600;
    const int rightW = 1100;
    const int centerW = kContentWidthTwips - leftW - rightW;

    const QString prefixXml =
        labelPrefix.trimmed().isEmpty()
            ? QStringLiteral("<w:p/>")
            : QStringLiteral(
                  "<w:p><w:pPr><w:spacing w:before=\"60\" w:after=\"60\"/><w:jc w:val=\"right\"/></w:pPr>"
                  "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"黑体\"/>"
                  "<w:color w:val=\"1B365D\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/></w:rPr>"
                  "<w:t xml:space=\"preserve\">%1</w:t></w:r></w:p>")
                  .arg(xmlEscape(labelPrefix));

    bodyXml_ += QStringLiteral(
        "<w:tbl>"
        "<w:tblPr>"
        "<w:tblW w:w=\"%1\" w:type=\"dxa\"/>"
        "<w:jc w:val=\"center\"/>"
        "<w:tblBorders>"
        "<w:top w:val=\"none\"/><w:left w:val=\"none\"/><w:bottom w:val=\"none\"/>"
        "<w:right w:val=\"none\"/><w:insideH w:val=\"none\"/><w:insideV w:val=\"none\"/>"
        "</w:tblBorders>"
        "</w:tblPr>"
        "<w:tblGrid><w:gridCol w:w=\"%2\"/><w:gridCol w:w=\"%3\"/><w:gridCol w:w=\"%4\"/></w:tblGrid>"
        "<w:tr><w:trPr><w:cantSplit/></w:trPr>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%2\" w:type=\"dxa\"/><w:vAlign w:val=\"center\"/></w:tcPr>%5</w:tc>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%3\" w:type=\"dxa\"/><w:vAlign w:val=\"center\"/></w:tcPr>"
        "<w:p><w:pPr><w:spacing w:before=\"60\" w:after=\"60\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<m:oMath>%6</m:oMath>"
        "</w:p></w:tc>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%4\" w:type=\"dxa\"/><w:vAlign w:val=\"center\"/></w:tcPr>"
        "<w:p><w:pPr><w:spacing w:before=\"60\" w:after=\"60\"/><w:jc w:val=\"right\"/></w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"4B5563\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/></w:rPr>"
        "<w:t>%7</w:t></w:r></w:p></w:tc>"
        "</w:tr></w:tbl>")
                    .arg(kContentWidthTwips)
                    .arg(leftW)
                    .arg(centerW)
                    .arg(rightW)
                    .arg(prefixXml, ommlInnerXml, xmlEscape(formulaNumber));
}

void DocxBuilder::addTable(const QString& caption,
                           const QVector<TableColumn>& columns,
                           const QVector<QStringList>& rows,
                           bool highlightLastRowAsTotal) {
    if (columns.isEmpty()) {
        return;
    }

    if (!caption.trimmed().isEmpty()) {
        ++tableIndexInChapter_;
        const int chap = std::max(1, chapterIndex_);
        const QString numberedCaption =
            QStringLiteral("表 %1-%2  %3").arg(chap).arg(tableIndexInChapter_).arg(caption.trimmed());
        bodyXml_ += QStringLiteral(
            "<w:p>"
            "<w:pPr><w:pStyle w:val=\"Caption\"/><w:keepNext/>"
            "<w:spacing w:before=\"100\" w:after=\"50\"/><w:jc w:val=\"center\"/></w:pPr>"
            "<w:r><w:rPr><w:b/></w:rPr><w:t>%1</w:t></w:r>"
            "</w:p>")
                        .arg(xmlEscape(numberedCaption));
    }

    // 多列表格自动收紧字号与边距，防止表头单字折行或跨页溢出
    const bool wideTable = columns.size() >= 8;
    const int fontSz = wideTable ? 17 : 18; // 8.5pt vs 9pt
    const int padV = wideTable ? 46 : 58;
    const int padH = wideTable ? 55 : 85;

    // 计算列宽（twips）
    QVector<int> colTwips(columns.size(), 0);
    double explicitSum = 0.0;
    int unspecifiedCount = 0;
    for (const TableColumn& col : columns) {
        if (col.widthPercent > 0.0) {
            explicitSum += col.widthPercent;
        } else {
            ++unspecifiedCount;
        }
    }
    const double remainingPct = std::max(0.0, 100.0 - explicitSum);
    const double defaultPct = unspecifiedCount > 0 ? (remainingPct / unspecifiedCount) : 0.0;
    double totalPct = 0.0;
    QVector<double> pcts(columns.size(), 0.0);
    for (int i = 0; i < columns.size(); ++i) {
        pcts[i] = columns[i].widthPercent > 0.0 ? columns[i].widthPercent : defaultPct;
        if (pcts[i] <= 0.0) {
            pcts[i] = 100.0 / columns.size();
        }
        totalPct += pcts[i];
    }
    int usedTwips = 0;
    for (int i = 0; i < columns.size(); ++i) {
        if (i + 1 == columns.size()) {
            colTwips[i] = std::max(380, kContentWidthTwips - usedTwips);
        } else {
            colTwips[i] = std::max(380, static_cast<int>(std::round(kContentWidthTwips * (pcts[i] / totalPct))));
            usedTwips += colTwips[i];
        }
    }

    // 表格头（工程三线增强表：顶/底 1.5pt 深蓝线，内部浅灰细线，无外侧竖线）
    bodyXml_ += QStringLiteral(
        "<w:tbl>"
        "<w:tblPr>"
        "<w:tblW w:w=\"%1\" w:type=\"dxa\"/>"
        "<w:jc w:val=\"center\"/>"
        "<w:tblBorders>"
        "<w:top w:val=\"single\" w:sz=\"12\" w:space=\"0\" w:color=\"1B365D\"/>"
        "<w:left w:val=\"none\"/>"
        "<w:bottom w:val=\"single\" w:sz=\"12\" w:space=\"0\" w:color=\"1B365D\"/>"
        "<w:right w:val=\"none\"/>"
        "<w:insideH w:val=\"single\" w:sz=\"4\" w:space=\"0\" w:color=\"D6DFEA\"/>"
        "<w:insideV w:val=\"single\" w:sz=\"4\" w:space=\"0\" w:color=\"E5EBF2\"/>"
        "</w:tblBorders>"
        "<w:tblCellMar><w:top w:w=\"%2\" w:type=\"dxa\"/><w:bottom w:w=\"%2\" w:type=\"dxa\"/>"
        "<w:left w:w=\"%3\" w:type=\"dxa\"/><w:right w:w=\"%3\" w:type=\"dxa\"/></w:tblCellMar>"
        "<w:tblLayout w:type=\"fixed\"/>"
        "</w:tblPr>"
        "<w:tblGrid>")
                    .arg(kContentWidthTwips)
                    .arg(padV)
                    .arg(padH);

    for (int w : colTwips) {
        bodyXml_ += QStringLiteral("<w:gridCol w:w=\"%1\"/>").arg(w);
    }
    bodyXml_ += QStringLiteral("</w:tblGrid>");

    // 表头行（跨页重复 + 不跨页断开 + 与首行保持同页）
    bodyXml_ += QStringLiteral("<w:tr><w:trPr><w:cantSplit/><w:tblHeader/></w:trPr>");
    const QString headerRunPr = QStringLiteral(
        "<w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"1B365D\"/><w:sz w:val=\"%1\"/><w:szCs w:val=\"%1\"/>")
                                    .arg(fontSz);
    for (int c = 0; c < columns.size(); ++c) {
        bodyXml_ += QStringLiteral(
            "<w:tc>"
            "<w:tcPr>"
            "<w:tcW w:w=\"%1\" w:type=\"dxa\"/>"
            "<w:tcBorders><w:bottom w:val=\"single\" w:sz=\"8\" w:space=\"0\" w:color=\"1B365D\"/></w:tcBorders>"
            "<w:shd w:val=\"clear\" w:color=\"auto\" w:fill=\"E8EEF5\"/>"
            "<w:vAlign w:val=\"center\"/>"
            "</w:tcPr>"
            "<w:p><w:pPr><w:keepNext/><w:spacing w:before=\"15\" w:after=\"15\" w:line=\"245\" w:lineRule=\"auto\"/><w:jc w:val=\"center\"/></w:pPr>"
            "%2</w:p>"
            "</w:tc>")
                        .arg(colTwips[c])
                        .arg(buildFormattedRuns(columns[c].header, headerRunPr));
    }
    bodyXml_ += QStringLiteral("</w:tr>");

    // 数据行
    for (int r = 0; r < rows.size(); ++r) {
        const bool isTotalRow = highlightLastRowAsTotal && (r + 1 == rows.size());
        const bool altRow = (r % 2 == 1);
        const QString rowFill = isTotalRow ? QStringLiteral("EBF1F6")
                                           : (altRow ? QStringLiteral("F8FAFC") : QStringLiteral("FFFFFF"));
        const QStringList& row = rows[r];

        bodyXml_ += QStringLiteral("<w:tr><w:trPr><w:cantSplit/></w:trPr>");
        for (int c = 0; c < columns.size(); ++c) {
            const QString cellText = c < row.size() ? row[c] : QString();
            const QString statusHex = columns[c].isStatusColumn ? statusColorHex(cellText) : QString();
            QString colorXml;
            if (!statusHex.isEmpty()) {
                colorXml = QStringLiteral("<w:b/><w:color w:val=\"%1\"/>").arg(statusHex);
            } else if (isTotalRow) {
                colorXml = QStringLiteral("<w:b/><w:color w:val=\"1B365D\"/>");
            } else {
                colorXml = QStringLiteral("<w:color w:val=\"1F2937\"/>");
            }

            const QString totalTopBorder =
                isTotalRow
                    ? QStringLiteral("<w:tcBorders><w:top w:val=\"single\" w:sz=\"6\" w:space=\"0\" w:color=\"1B365D\"/></w:tcBorders>")
                    : QString();

            const QString cellRunPr = QStringLiteral(
                "<w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
                "%1<w:sz w:val=\"%2\"/><w:szCs w:val=\"%2\"/>")
                                          .arg(colorXml)
                                          .arg(fontSz);

            bodyXml_ += QStringLiteral(
                "<w:tc>"
                "<w:tcPr>"
                "<w:tcW w:w=\"%1\" w:type=\"dxa\"/>"
                "%2"
                "<w:shd w:val=\"clear\" w:color=\"auto\" w:fill=\"%3\"/>"
                "<w:vAlign w:val=\"center\"/>"
                "</w:tcPr>"
                "<w:p><w:pPr><w:spacing w:before=\"12\" w:after=\"12\" w:line=\"240\" w:lineRule=\"auto\"/>"
                "<w:jc w:val=\"%4\"/></w:pPr>"
                "%5</w:p>"
                "</w:tc>")
                            .arg(colTwips[c])
                            .arg(totalTopBorder, rowFill, alignToXml(columns[c].align), buildFormattedRuns(cellText, cellRunPr));
        }
        bodyXml_ += QStringLiteral("</w:tr>");
    }

    bodyXml_ += QStringLiteral("</w:tbl>");
    bodyXml_ += QStringLiteral("<w:p><w:pPr><w:spacing w:before=\"0\" w:after=\"70\"/></w:pPr></w:p>");
}

void DocxBuilder::addImage(const QByteArray& pngBytes,
                           int pixelWidth,
                           int pixelHeight,
                           double displayWidthCm,
                           const QString& caption) {
    if (pngBytes.isEmpty() || pixelWidth <= 0 || pixelHeight <= 0) {
        return;
    }

    const QString rId = addMedia(pngBytes);
    const double clampedWidthCm = std::clamp(displayWidthCm, 4.0, 15.8);
    const double aspect = static_cast<double>(pixelHeight) / static_cast<double>(pixelWidth);
    const double displayHeightCm = std::clamp(clampedWidthCm * aspect, 2.5, 19.5);

    const qint64 cxEmu = static_cast<qint64>(std::llround(clampedWidthCm * kEmuPerCm));
    const qint64 cyEmu = static_cast<qint64>(std::llround(displayHeightCm * kEmuPerCm));
    const int docPrId = nextDrawingId_++;

    // 图片段落（keepNext 保证图片与下方图题在同一页）
    bodyXml_ += QStringLiteral(
        "<w:p>"
        "<w:pPr><w:keepNext/><w:spacing w:before=\"100\" w:after=\"40\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r>%1</w:r>"
        "</w:p>")
                    .arg(buildDrawingXml(rId, docPrId, QStringLiteral("Figure_%1").arg(docPrId), cxEmu, cyEmu));

    if (!caption.trimmed().isEmpty()) {
        ++figureIndexInChapter_;
        const int chap = std::max(1, chapterIndex_);
        const QString numberedCaption =
            QStringLiteral("图 %1-%2  %3").arg(chap).arg(figureIndexInChapter_).arg(caption.trimmed());
        bodyXml_ += QStringLiteral(
            "<w:p>"
            "<w:pPr><w:pStyle w:val=\"Caption\"/><w:spacing w:before=\"20\" w:after=\"120\"/><w:jc w:val=\"center\"/></w:pPr>"
            "<w:r><w:t>%1</w:t></w:r>"
            "</w:p>")
                        .arg(xmlEscape(numberedCaption));
    }
}

void DocxBuilder::addImagePair(const QByteArray& leftPng,
                               int leftPxW,
                               int leftPxH,
                               const QString& leftCaption,
                               const QByteArray& rightPng,
                               int rightPxW,
                               int rightPxH,
                               const QString& rightCaption,
                               double totalWidthCm) {
    if (leftPng.isEmpty() && rightPng.isEmpty()) {
        return;
    }
    if (rightPng.isEmpty()) {
        addImage(leftPng, leftPxW, leftPxH, std::min(totalWidthCm, 14.2), leftCaption);
        return;
    }
    if (leftPng.isEmpty()) {
        addImage(rightPng, rightPxW, rightPxH, std::min(totalWidthCm, 14.2), rightCaption);
        return;
    }

    const double clampedTotal = std::clamp(totalWidthCm, 10.0, 15.8);
    const double eachWidthCm = (clampedTotal - 0.5) * 0.5;
    const int halfTwips = kContentWidthTwips / 2;

    const QString leftRId = addMedia(leftPng);
    const QString rightRId = addMedia(rightPng);

    const double leftAspect = leftPxW > 0 ? static_cast<double>(leftPxH) / leftPxW : 0.65;
    const double rightAspect = rightPxW > 0 ? static_cast<double>(rightPxH) / rightPxW : 0.65;
    const qint64 leftCx = static_cast<qint64>(std::llround(eachWidthCm * kEmuPerCm));
    const qint64 leftCy = static_cast<qint64>(std::llround(eachWidthCm * leftAspect * kEmuPerCm));
    const qint64 rightCx = static_cast<qint64>(std::llround(eachWidthCm * kEmuPerCm));
    const qint64 rightCy = static_cast<qint64>(std::llround(eachWidthCm * rightAspect * kEmuPerCm));

    const int leftId = nextDrawingId_++;
    const int rightId = nextDrawingId_++;

    const int chap = std::max(1, chapterIndex_);
    ++figureIndexInChapter_;
    const QString leftCapNum = QStringLiteral("图 %1-%2  %3").arg(chap).arg(figureIndexInChapter_).arg(leftCaption.trimmed());
    ++figureIndexInChapter_;
    const QString rightCapNum = QStringLiteral("图 %1-%2  %3").arg(chap).arg(figureIndexInChapter_).arg(rightCaption.trimmed());

    bodyXml_ += QStringLiteral(
        "<w:tbl>"
        "<w:tblPr>"
        "<w:tblW w:w=\"%1\" w:type=\"dxa\"/>"
        "<w:jc w:val=\"center\"/>"
        "<w:tblBorders>"
        "<w:top w:val=\"none\"/><w:left w:val=\"none\"/><w:bottom w:val=\"none\"/>"
        "<w:right w:val=\"none\"/><w:insideH w:val=\"none\"/><w:insideV w:val=\"none\"/>"
        "</w:tblBorders>"
        "<w:tblCellMar><w:top w:w=\"40\" w:type=\"dxa\"/><w:bottom w:w=\"40\" w:type=\"dxa\"/>"
        "<w:left w:w=\"50\" w:type=\"dxa\"/><w:right w:w=\"50\" w:type=\"dxa\"/></w:tblCellMar>"
        "<w:tblLayout w:type=\"fixed\"/>"
        "</w:tblPr>"
        "<w:tblGrid><w:gridCol w:w=\"%2\"/><w:gridCol w:w=\"%2\"/></w:tblGrid>"
        "<w:tr><w:trPr><w:cantSplit/></w:trPr>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%2\" w:type=\"dxa\"/><w:vAlign w:val=\"bottom\"/></w:tcPr>"
        "<w:p><w:pPr><w:keepNext/><w:spacing w:before=\"40\" w:after=\"30\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r>%3</w:r></w:p>"
        "<w:p><w:pPr><w:pStyle w:val=\"Caption\"/><w:spacing w:before=\"10\" w:after=\"60\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r><w:t>%4</w:t></w:r></w:p>"
        "</w:tc>"
        "<w:tc><w:tcPr><w:tcW w:w=\"%2\" w:type=\"dxa\"/><w:vAlign w:val=\"bottom\"/></w:tcPr>"
        "<w:p><w:pPr><w:keepNext/><w:spacing w:before=\"40\" w:after=\"30\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r>%5</w:r></w:p>"
        "<w:p><w:pPr><w:pStyle w:val=\"Caption\"/><w:spacing w:before=\"10\" w:after=\"60\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:r><w:t>%6</w:t></w:r></w:p>"
        "</w:tc>"
        "</w:tr></w:tbl>")
                    .arg(kContentWidthTwips)
                    .arg(halfTwips)
                    .arg(buildDrawingXml(leftRId, leftId, QStringLiteral("Figure_%1").arg(leftId), leftCx, leftCy),
                         xmlEscape(leftCapNum),
                         buildDrawingXml(rightRId, rightId, QStringLiteral("Figure_%1").arg(rightId), rightCx, rightCy),
                         xmlEscape(rightCapNum));

    bodyXml_ += QStringLiteral("<w:p><w:pPr><w:spacing w:before=\"0\" w:after=\"80\"/></w:pPr></w:p>");
}

void DocxBuilder::addPageBreak() {
    bodyXml_ += QStringLiteral("<w:p><w:r><w:br w:type=\"page\"/></w:r></w:p>");
}

QByteArray DocxBuilder::buildContentTypesXml() const {
    return QByteArray(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
        "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
        "<Default Extension=\"xml\" ContentType=\"application/xml\"/>"
        "<Default Extension=\"png\" ContentType=\"image/png\"/>"
        "<Override PartName=\"/word/document.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.document.main+xml\"/>"
        "<Override PartName=\"/word/styles.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.styles+xml\"/>"
        "<Override PartName=\"/word/settings.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.settings+xml\"/>"
        "<Override PartName=\"/word/header1.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.header+xml\"/>"
        "<Override PartName=\"/word/footer1.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.wordprocessingml.footer+xml\"/>"
        "</Types>");
}

QByteArray DocxBuilder::buildRootRelsXml() const {
    return QByteArray(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
        "<Relationship Id=\"rId1\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument\" Target=\"word/document.xml\"/>"
        "</Relationships>");
}

QByteArray DocxBuilder::buildDocumentRelsXml() const {
    QString xml = QStringLiteral(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
        "<Relationship Id=\"rId1\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles\" Target=\"styles.xml\"/>"
        "<Relationship Id=\"rId2\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/settings\" Target=\"settings.xml\"/>"
        "<Relationship Id=\"rId3\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/header\" Target=\"header1.xml\"/>"
        "<Relationship Id=\"rId4\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/footer\" Target=\"footer1.xml\"/>");

    for (const MediaEntry& m : mediaEntries_) {
        xml += QStringLiteral(
                   "<Relationship Id=\"%1\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/image\" Target=\"media/%2\"/>")
                   .arg(m.rId, m.fileName);
    }
    xml += QStringLiteral("</Relationships>");
    return xml.toUtf8();
}

QByteArray DocxBuilder::buildStylesXml() const {
    return QByteArray(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<w:styles xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\">"
        "<w:docDefaults>"
        "<w:rPrDefault><w:rPr>"
        "<w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\" w:cs=\"Times New Roman\"/>"
        "<w:color w:val=\"1F2937\"/>"
        "<w:sz w:val=\"21\"/><w:szCs w:val=\"21\"/>"
        "<w:lang w:val=\"en-US\" w:eastAsia=\"zh-CN\"/>"
        "</w:rPr></w:rPrDefault>"
        "<w:pPrDefault><w:pPr>"
        "<w:spacing w:before=\"0\" w:after=\"80\" w:line=\"310\" w:lineRule=\"auto\"/>"
        "</w:pPr></w:pPrDefault>"
        "</w:docDefaults>"

        "<w:style w:type=\"paragraph\" w:default=\"1\" w:styleId=\"Normal\">"
        "<w:name w:val=\"Normal\"/>"
        "<w:pPr><w:spacing w:before=\"0\" w:after=\"80\" w:line=\"310\" w:lineRule=\"auto\"/></w:pPr>"
        "<w:rPr>"
        "<w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"1F2937\"/><w:sz w:val=\"21\"/><w:szCs w:val=\"21\"/>"
        "</w:rPr>"
        "</w:style>"

        "<w:style w:type=\"paragraph\" w:styleId=\"Heading1\">"
        "<w:name w:val=\"heading 1\"/>"
        "<w:basedOn w:val=\"Normal\"/><w:next w:val=\"Normal\"/>"
        "<w:pPr>"
        "<w:keepNext/><w:keepLines/>"
        "<w:pBdr><w:bottom w:val=\"single\" w:sz=\"10\" w:space=\"4\" w:color=\"1B365D\"/></w:pBdr>"
        "<w:spacing w:before=\"180\" w:after=\"100\" w:line=\"300\" w:lineRule=\"auto\"/>"
        "<w:outlineLvl w:val=\"0\"/>"
        "</w:pPr>"
        "<w:rPr>"
        "<w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"1B365D\"/><w:sz w:val=\"30\"/><w:szCs w:val=\"30\"/>"
        "</w:rPr>"
        "</w:style>"

        "<w:style w:type=\"paragraph\" w:styleId=\"Heading2\">"
        "<w:name w:val=\"heading 2\"/>"
        "<w:basedOn w:val=\"Normal\"/><w:next w:val=\"Normal\"/>"
        "<w:pPr>"
        "<w:keepNext/><w:keepLines/>"
        "<w:spacing w:before=\"140\" w:after=\"70\" w:line=\"285\" w:lineRule=\"auto\"/>"
        "<w:outlineLvl w:val=\"1\"/>"
        "</w:pPr>"
        "<w:rPr>"
        "<w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"1F4E79\"/><w:sz w:val=\"25\"/><w:szCs w:val=\"25\"/>"
        "</w:rPr>"
        "</w:style>"

        "<w:style w:type=\"paragraph\" w:styleId=\"Heading3\">"
        "<w:name w:val=\"heading 3\"/>"
        "<w:basedOn w:val=\"Normal\"/><w:next w:val=\"Normal\"/>"
        "<w:pPr>"
        "<w:keepNext/><w:keepLines/>"
        "<w:spacing w:before=\"110\" w:after=\"60\" w:line=\"270\" w:lineRule=\"auto\"/>"
        "<w:outlineLvl w:val=\"2\"/>"
        "</w:pPr>"
        "<w:rPr>"
        "<w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
        "<w:b/><w:color w:val=\"2E5C8A\"/><w:sz w:val=\"22\"/><w:szCs w:val=\"22\"/>"
        "</w:rPr>"
        "</w:style>"

        "<w:style w:type=\"paragraph\" w:styleId=\"Caption\">"
        "<w:name w:val=\"caption\"/>"
        "<w:basedOn w:val=\"Normal\"/><w:next w:val=\"Normal\"/>"
        "<w:pPr><w:spacing w:before=\"40\" w:after=\"100\" w:line=\"260\" w:lineRule=\"auto\"/><w:jc w:val=\"center\"/></w:pPr>"
        "<w:rPr>"
        "<w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"374151\"/><w:sz w:val=\"19\"/><w:szCs w:val=\"19\"/>"
        "</w:rPr>"
        "</w:style>"
        "</w:styles>");
}

QByteArray DocxBuilder::buildSettingsXml() const {
    return QByteArray(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<w:settings xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\">"
        "<w:updateFields w:val=\"true\"/>"
        "<w:defaultTabStop w:val=\"420\"/>"
        "</w:settings>");
}

QByteArray DocxBuilder::buildHeaderXml() const {
    const QString leftText = headerProjectName_.isEmpty() ? QStringLiteral("空间结构工程") : headerProjectName_;
    const QString rightText = headerDocSubtitle_;
    const QString xml = QStringLiteral(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<w:hdr xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\">"
        "<w:p>"
        "<w:pPr>"
        "<w:pBdr><w:bottom w:val=\"single\" w:sz=\"6\" w:space=\"4\" w:color=\"9AA8B8\"/></w:pBdr>"
        "<w:tabs><w:tab w:val=\"right\" w:pos=\"%1\"/></w:tabs>"
        "<w:spacing w:before=\"0\" w:after=\"40\"/>"
        "</w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"4B5563\"/><w:sz w:val=\"18\"/><w:szCs w:val=\"18\"/></w:rPr>"
        "<w:t>%2</w:t><w:tab/><w:t>%3</w:t></w:r>"
        "</w:p>"
        "</w:hdr>")
                            .arg(kContentWidthTwips)
                            .arg(xmlEscape(leftText), xmlEscape(rightText));
    return xml.toUtf8();
}

QByteArray DocxBuilder::buildFooterXml() const {
    return QByteArray(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<w:ftr xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\">"
        "<w:p>"
        "<w:pPr>"
        "<w:pBdr><w:top w:val=\"single\" w:sz=\"4\" w:space=\"4\" w:color=\"CBD5E1\"/></w:pBdr>"
        "<w:spacing w:before=\"40\" w:after=\"0\"/><w:jc w:val=\"center\"/>"
        "</w:pPr>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"4B5563\"/><w:sz w:val=\"18\"/><w:szCs w:val=\"18\"/></w:rPr>"
        "<w:t xml:space=\"preserve\">— 第 </w:t></w:r>"
        "<w:r><w:fldChar w:fldCharType=\"begin\"/></w:r>"
        "<w:r><w:instrText xml:space=\"preserve\"> PAGE </w:instrText></w:r>"
        "<w:r><w:fldChar w:fldCharType=\"separate\"/></w:r>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"4B5563\"/><w:sz w:val=\"18\"/><w:szCs w:val=\"18\"/></w:rPr><w:t>1</w:t></w:r>"
        "<w:r><w:fldChar w:fldCharType=\"end\"/></w:r>"
        "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
        "<w:color w:val=\"4B5563\"/><w:sz w:val=\"18\"/><w:szCs w:val=\"18\"/></w:rPr>"
        "<w:t xml:space=\"preserve\"> 页 —</w:t></w:r>"
        "</w:p>"
        "</w:ftr>");
}

QByteArray DocxBuilder::buildDocumentXml() const {
    QString xml = QStringLiteral(
        "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?>"
        "<w:document "
        "xmlns:w=\"http://schemas.openxmlformats.org/wordprocessingml/2006/main\" "
        "xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\" "
        "xmlns:wp=\"http://schemas.openxmlformats.org/drawingml/2006/wordprocessingDrawing\" "
        "xmlns:m=\"http://schemas.openxmlformats.org/officeDocument/2006/math\">"
        "<w:body>");

    QString resolvedBody = bodyXml_;
    if (resolvedBody.contains(QStringLiteral("<!--__CGCS_TOC_ITEMS__-->"))) {
        QString tocXml;
        for (const TocEntry& entry : tocEntries_) {
            if (entry.level == 1) {
                tocXml += QStringLiteral(
                              "<w:p><w:pPr><w:spacing w:before=\"90\" w:after=\"35\" w:line=\"280\" w:lineRule=\"auto\"/>"
                              "<w:pBdr><w:bottom w:val=\"dotted\" w:sz=\"4\" w:space=\"2\" w:color=\"E2E8F0\"/></w:pBdr></w:pPr>"
                              "<w:r><w:rPr><w:rFonts w:ascii=\"Arial\" w:hAnsi=\"Arial\" w:eastAsia=\"黑体\"/>"
                              "<w:b/><w:color w:val=\"1B365D\"/><w:sz w:val=\"22\"/><w:szCs w:val=\"22\"/></w:rPr>"
                              "<w:t>%1</w:t></w:r></w:p>")
                              .arg(xmlEscape(entry.title));
            } else {
                tocXml += QStringLiteral(
                              "<w:p><w:pPr><w:spacing w:before=\"25\" w:after=\"25\" w:line=\"260\" w:lineRule=\"auto\"/>"
                              "<w:ind w:left=\"420\"/></w:pPr>"
                              "<w:r><w:rPr><w:rFonts w:ascii=\"Times New Roman\" w:hAnsi=\"Times New Roman\" w:eastAsia=\"宋体\"/>"
                              "<w:color w:val=\"374151\"/><w:sz w:val=\"20\"/><w:szCs w:val=\"20\"/></w:rPr>"
                              "<w:t>%1</w:t></w:r></w:p>")
                              .arg(xmlEscape(entry.title));
            }
        }
        resolvedBody.replace(QStringLiteral("<!--__CGCS_TOC_ITEMS__-->"), tocXml);
    }

    xml += resolvedBody;

    // 正文节属性：带页眉页脚，页码从 1 开始
    xml += QStringLiteral(
               "<w:sectPr>"
               "<w:headerReference w:type=\"default\" r:id=\"rId3\"/>"
               "<w:footerReference w:type=\"default\" r:id=\"rId4\"/>"
               "<w:pgSz w:w=\"%1\" w:h=\"%2\"/>"
               "<w:pgMar w:top=\"%3\" w:right=\"%4\" w:bottom=\"%5\" w:left=\"%6\" w:header=\"720\" w:footer=\"720\" w:gutter=\"0\"/>"
               "<w:pgNumType w:start=\"1\"/>"
               "</w:sectPr>"
               "</w:body>"
               "</w:document>")
               .arg(kPageWidthTwips)
               .arg(kPageHeightTwips)
               .arg(kMarginTopTwips)
               .arg(kMarginRightTwips)
               .arg(kMarginBottomTwips)
               .arg(kMarginLeftTwips);

    return xml.toUtf8();
}

bool DocxBuilder::saveToFile(const QString& filePath, QString* errorMessage) const {
    MinimalZipWriter zip;
    zip.addFile(QStringLiteral("[Content_Types].xml"), buildContentTypesXml(), true);
    zip.addFile(QStringLiteral("_rels/.rels"), buildRootRelsXml(), true);
    zip.addFile(QStringLiteral("word/document.xml"), buildDocumentXml(), true);
    zip.addFile(QStringLiteral("word/_rels/document.xml.rels"), buildDocumentRelsXml(), true);
    zip.addFile(QStringLiteral("word/styles.xml"), buildStylesXml(), true);
    zip.addFile(QStringLiteral("word/settings.xml"), buildSettingsXml(), true);
    zip.addFile(QStringLiteral("word/header1.xml"), buildHeaderXml(), true);
    zip.addFile(QStringLiteral("word/footer1.xml"), buildFooterXml(), true);

    for (const MediaEntry& m : mediaEntries_) {
        // PNG 已压缩，使用 STORE 打包更快且无二次膨胀
        zip.addFile(QStringLiteral("word/media/%1").arg(m.fileName), m.bytes, false);
    }

    const QByteArray docxBytes = zip.finalize();
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("无法写入 Word 文件：%1（%2）").arg(filePath, file.errorString());
        }
        return false;
    }
    if (file.write(docxBytes) != docxBytes.size()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("写入 Word 文件不完整：%1").arg(filePath);
        }
        return false;
    }
    file.close();
    return true;
}

} // namespace gt::exporting
