#pragma once

#include <QByteArray>
#include <QString>
#include <QStringList>
#include <QVector>

namespace gt::exporting {

// 纯 C++ 原生 OOXML (.docx) 文档构造器（零外部依赖，内置 ZIP+DEFLATE 打包）。
// 版式按国内大型空间钢结构/索膜结构计算书交付标准设计：
//   - A4 竖向页面、规范页边距、封面/目录/正文分节与独立页眉页脚
//   - 中文宋体/黑体 + 西文/数字 Times New Roman 混排
//   - 自动章节编号、自动图/表题注编号、Word 自动目录域
//   - 三线/工程表格（跨页重复表头、行不跨页断开、斑马纹、满足/超限状态着色）
//   - 工程结论框、居中公式行、高清单图与双图并排插图
class DocxBuilder {
public:
    enum class Alignment {
        Left,
        Center,
        Right,
        Justify
    };

    struct CoverInfo {
        QString projectName = QStringLiteral("空间结构计算书");
        QString projectCode;
        QString structureType = QStringLiteral("大型空间钢结构 / 索杆张力结构");
        QString designStage = QStringLiteral("施工图设计");
        QString designUnit;
        QString designer;
        QString checker;
        QString approver;
        QString dateText;
        QString softwareVersion = QStringLiteral("CGCS 空间结构设计分析软件");
    };

    struct TableColumn {
        QString header;
        double widthPercent = 0.0; // <= 0 表示均分剩余宽度
        Alignment align = Alignment::Center;
        bool isStatusColumn = false; // 自动识别“满足/通过/超限/不满足”着色
    };

    DocxBuilder();

    void setHeaderFooterTitle(const QString& projectName, const QString& docSubtitle = QStringLiteral("结构计算书"));

    // 封面（带分节符，封面不显示页眉页脚）
    void addCoverPage(const CoverInfo& cover);

    // 目录页（插入 Word 自动目录域，打开时自动提示更新页码；带分节符，正文从第 1 页重新编号）
    void addTableOfContents(const QString& title = QStringLiteral("目  录"));

    // 多级标题（自动维护 1 / 1.1 / 1.1.1 编号，同时记录当前章号供图/表题注使用）
    void addHeading1(const QString& title, bool pageBreakBefore = false);
    void addHeading2(const QString& title);
    void addHeading3(const QString& title);

    // 正文段落与列表
    void addParagraph(const QString& text, bool firstLineIndent = true, Alignment align = Alignment::Justify);
    void addRichParagraph(const QString& boldPrefix, const QString& bodyText, bool firstLineIndent = true);
    void addBulletItem(const QString& label, const QString& text);

    // 工程结论/提示信息框（左侧深蓝/绿/红竖条 + 浅色底纹）
    void addCalloutBox(const QString& title,
                       const QStringList& lines,
                       const QString& accentHex = QStringLiteral("1B365D"),
                       const QString& fillHex = QStringLiteral("F2F6FA"));

    // 规范公式行（居中公式文本 + 右对齐编号）
    void addFormulaLine(const QString& formulaText, const QString& formulaNumber = QString());

    // Word 原生公式编辑器（OMML <m:oMath>）公式行：支持真分式、规范上下标与右侧编号
    void addOmmlFormulaLine(const QString& labelPrefix,
                            const QString& ommlInnerXml,
                            const QString& formulaNumber = QString());

    // OMML 公式元素构造辅助（可直接拼装传入 addOmmlFormulaLine）
    static QString ommlVar(const QString& text);
    static QString ommlText(const QString& text);
    static QString ommlFrac(const QString& numXml, const QString& denXml);
    static QString ommlSub(const QString& baseXml, const QString& subXml);
    static QString ommlSup(const QString& baseXml, const QString& supXml);
    static QString ommlDelim(const QString& innerXml,
                             const QString& begChr = QStringLiteral("("),
                             const QString& endChr = QStringLiteral(")"));

    // 工程规范表格（自动表题“表 X-Y ...”，跨页重复表头，行不跨页；可选末行合计样式）
    void addTable(const QString& caption,
                  const QVector<TableColumn>& columns,
                  const QVector<QStringList>& rows,
                  bool highlightLastRowAsTotal = false);

    // 单张高清插图（自动图题“图 X-Y ...”）
    void addImage(const QByteArray& pngBytes,
                  int pixelWidth,
                  int pixelHeight,
                  double displayWidthCm,
                  const QString& caption);

    // 双图并排插图（常用于轴测+俯视、前视+侧视对比）
    void addImagePair(const QByteArray& leftPng,
                      int leftPxW,
                      int leftPxH,
                      const QString& leftCaption,
                      const QByteArray& rightPng,
                      int rightPxW,
                      int rightPxH,
                      const QString& rightCaption,
                      double totalWidthCm = 15.6);

    void addPageBreak();

    // 保存为标准 .docx 文件
    bool saveToFile(const QString& filePath, QString* errorMessage = nullptr) const;

private:
    struct MediaEntry {
        QString rId;
        QString fileName;
        QByteArray bytes;
    };

    static QString xmlEscape(const QString& text);
    static QString alignToXml(Alignment align);
    static QString buildFormattedRuns(const QString& text, const QString& baseRunPrInnerXml = QString());
    QString addMedia(const QByteArray& pngBytes);
    QString buildDrawingXml(const QString& rId,
                            int docPrId,
                            const QString& name,
                            qint64 cxEmu,
                            qint64 cyEmu) const;

    QByteArray buildContentTypesXml() const;
    QByteArray buildRootRelsXml() const;
    QByteArray buildDocumentRelsXml() const;
    QByteArray buildStylesXml() const;
    QByteArray buildSettingsXml() const;
    QByteArray buildHeaderXml() const;
    QByteArray buildFooterXml() const;
    QByteArray buildDocumentXml() const;

    struct TocEntry {
        int level = 1;
        QString title;
    };

    QString headerProjectName_;
    QString headerDocSubtitle_ = QStringLiteral("结构计算书");

    QString bodyXml_;
    QVector<MediaEntry> mediaEntries_;
    QVector<TocEntry> tocEntries_;

    int chapterIndex_ = 0;
    int sectionIndex_ = 0;
    int subsectionIndex_ = 0;
    int figureIndexInChapter_ = 0;
    int tableIndexInChapter_ = 0;
    int nextDrawingId_ = 1;
};

} // namespace gt::exporting
