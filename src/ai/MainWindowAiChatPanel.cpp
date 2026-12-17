// MainWindow AI 聊天面板与连接设置（buildAiChatPanel/appendAiChatMessage/
// AI 连接配置等）。从 MainWindow.cpp 拆出的编译单元，无匿名命名空间依赖。
#include "MainWindow.h"


#include "util/ExceptionText.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"
#include "ai/AiImageInput.h"
#include "ai/AiToolHelpers.h"
#include "ai/AiToolRegistry.h"
#include "dialogs/AutoGroupDialog.h"
#include "dialogs/BeamElementBatchEditDialog.h"
#include "dialogs/CableDomeTemplateDialog.h"
#include "dialogs/CableNetTemplateDialog.h"
#include "dialogs/CableTrussTemplateDialog.h"
#include "dialogs/RingTrussTemplateDialog.h"
#include "dialogs/CopyDialog.h"
#include "dialogs/ConstraintCreationDialog.h"
#include "dialogs/CurveGridFrameTemplateDialog.h"
#include "dialogs/ElementCreationDialog.h"
#include "dialogs/GeneralizedNodeEditDialog.h"
#include "dialogs/GradientAnalysisDialog.h"
#include "dialogs/LoadCreationDialog.h"
#include "dialogs/MembraneElementDialog.h"
#include "dialogs/MembraneCuttingPatternDialog.h"
#include "model/MembraneDirectionFieldService.h"
#include "dialogs/ModalAnalysisTaskDialog.h"
#include "dialogs/NodeCreationDialog.h"
#include "dialogs/ForceFindingTaskDialog.h"
#include "dialogs/ForceOptimizationDialog.h"
#include "dialogs/ParameterDesignTaskDialog.h"
#include "dialogs/TopologyFindingTaskDialog.h"
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/DynamicResponseCurveDialog.h"
#include "dialogs/DrivenResponseCurveDialog.h"
#include "dialogs/InflatableCapsuleTemplateDialog.h"
#include "dialogs/ViewportExportDialog.h"
#include "dialogs/SolveMonitorDialog.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "dialogs/SectionOptimizationTaskDialog.h"
#include "dialogs/SectionSelectionDialog.h"
#include "dialogs/SpaceFrameTemplateDialog.h"
#include "dialogs/SphericalShellTemplateDialog.h"
#include "dialogs/StaticAnalysisTaskDialog.h"
#include "analysis/StaticFrictionAnalysisService.h"
#include "dialogs/StabilityTaskDialog.h"
#include "dialogs/StlAnchorImportDialog.h"
#include "dialogs/SubnodeEditDialog.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/ForceFindingService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingService.h"
#include "analysis/InitialLagrangeEstimator.h"
#include "analysis/MembraneMaterial.h"
#include "analysis/ModalAnalysisService.h"
#include "analysis/SelfStressOptimizationService.h"
#include "analysis/SensitivityAnalysisService.h"
#include "analysis/SectionOptimizationService.h"
#include "analysis/StabilityAnalysisService.h"
#include "analysis/TopologyFindingService.h"
#include "io/CadGeometryImportService.h"
#include "io/MidasMgtFileService.h"
#include "io/ProjectFileService.h"
#include "io/StlMeshIO.h"
#include "io/TxtModelFileService.h"
#include "export/ViewportVideoExporter.h"
#include "managers/ConstraintCreationManager.h"
#include "managers/ElementCreationManager.h"
#include "managers/LoadCreationManager.h"
#include "managers/MembraneCreationManager.h"
#include "SceneViewportWidget.h"
#include "model/ConstraintValidationService.h"
#include "model/DesignBaselineService.h"
#include "model/FormFindingResultApplier.h"
#include "model/GroupingService.h"
#include "model/RealJointBuilder.h"
#include "model/SectionLibraryService.h"
#include "model/StlAnchorService.h"
#include "tree/ModelTreeModel.h"
#include "templates/CableDomeTemplateService.h"
#include "templates/CableNetTemplateService.h"
#include "templates/CurveGridFrameTemplateService.h"
#include "templates/InflatableCapsuleTemplateService.h"
#include "templates/SpaceFrameTemplateService.h"
#include "templates/SphericalShellTemplateService.h"
#include "ui/ChineseLocalization.h"
#include "ui/CgcsIcon.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <QAbstractSpinBox>
#include <QAbstractItemView>
#include <QAbstractButton>
#include <QAction>
#include <QApplication>
#include <QButtonGroup>
#include <QBrush>
#include <QBuffer>
#include <QCloseEvent>
#include <QColorDialog>
#include <QComboBox>
#include <QCoreApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QDateTime>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QDir>
#include <QEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFont>
#include <QFrame>
#include <QFormLayout>
#include <QGridLayout>
#include <QGuiApplication>
#include <QHash>
#include <QHBoxLayout>
#include <QToolTip>
#include <QUrl>
#include <QHeaderView>
#include <QIcon>
#include <QInputDialog>
#include <QItemSelection>
#include <QKeyEvent>
#include <QLabel>
#include <QImage>
#include <QImageWriter>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLineF>
#include <QList>
#include <QListWidget>
#include <QEventLoop>
#include <QMessageBox>
#include <QItemSelectionModel>
#include <QPainter>
#include <QPainterPath>
#include <QRadioButton>
#include <QLineEdit>
#include <QLocale>
#include <QMouseEvent>
#include <QMenu>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QPlainTextEdit>
#include <QProgressDialog>
#include <QPixmap>
#include <QSpinBox>
#include <QDoubleValidator>
#include <QStyle>
#include <QElapsedTimer>
#include <QIntValidator>
#include <QShortcut>
#include <QScrollArea>
#include <QScrollBar>
#include <QScreen>
#include <QSlider>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStackedWidget>
#include <QSettings>
#include <QTime>
#include <QTimer>
#include <QSet>
#include <QTextBrowser>
#include <QTextEdit>
#include <QTextBlock>
#include <QTextCursor>
#include <QTextDocument>
#include <QTextStream>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QWidgetAction>
#include <QToolButton>
#include <QTreeView>
#include <QTreeWidget>
#include <QTreeWidgetItemIterator>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <QWidget>
#include <cmath>
#include <cstring>
#include <exception>
#include <numbers>
#include <limits>
#include <memory>
#include <map>
#include <mutex>
#include <numeric>
#include <thread>
#include <tuple>
#include <optional>
#include <set>
#include <unordered_set>
#include <utility>
#include <functional>
#include <QVector2D>
#include <QPointer>
#include <QRegularExpression>

#include <algorithm>
#include <chrono>
#include <Eigen/SVD>

#include "analysis/FormFindingService.h"

using namespace gt::mainwindow_post;

namespace {

// 选项按钮：可换行的标签（QPushButton 不换行），点击调用 onClick。
class AiChoiceItem final : public QLabel {
public:
    AiChoiceItem(const QString& text, QWidget* parent) : QLabel(text, parent) {
        setWordWrap(true);
        setTextFormat(Qt::PlainText);
        setCursor(Qt::PointingHandCursor);
        setAttribute(Qt::WA_Hover, true);
    }
    std::function<void()> onClick;

protected:
    void mouseReleaseEvent(QMouseEvent* event) override {
        if (event->button() == Qt::LeftButton && rect().contains(event->position().toPoint()) && onClick) {
            onClick();
            return;
        }
        QLabel::mouseReleaseEvent(event);
    }
};

// Markdown 管道表格的一行拆成单元格（去掉首尾的 |，\| 为字面竖线）。
QStringList splitMarkdownTableRow(const QString& line) {
    QString text = line.trimmed();
    if (text.startsWith(QLatin1Char('|'))) {
        text.remove(0, 1);
    }
    if (text.endsWith(QLatin1Char('|')) && !text.endsWith(QStringLiteral("\\|"))) {
        text.chop(1);
    }
    QStringList cells;
    QString cell;
    for (qsizetype i = 0; i < text.size(); ++i) {
        if (text[i] == QLatin1Char('\\') && i + 1 < text.size() && text[i + 1] == QLatin1Char('|')) {
            cell += QLatin1Char('|');
            ++i;
        } else if (text[i] == QLatin1Char('|')) {
            cells << cell.trimmed();
            cell.clear();
        } else {
            cell += text[i];
        }
    }
    cells << cell.trimmed();
    return cells;
}

// 分隔行（| --- | :---: | ---: |）：返回各列对齐，不是分隔行时返回空。
QVector<Qt::Alignment> markdownTableDelimiter(const QString& line) {
    if (!line.contains(QLatin1Char('|')) || !line.contains(QLatin1Char('-'))) {
        return {};
    }
    static const QRegularExpression cellPattern(QStringLiteral("^(:?)-+(:?)$"));
    QVector<Qt::Alignment> alignments;
    for (const QString& cell : splitMarkdownTableRow(line)) {
        const QRegularExpressionMatch match = cellPattern.match(QString(cell).remove(QLatin1Char(' ')));
        if (!match.hasMatch()) {
            return {};
        }
        const bool left = !match.captured(1).isEmpty();
        const bool right = !match.captured(2).isEmpty();
        alignments << (left && right ? Qt::AlignHCenter : right ? Qt::AlignRight : left ? Qt::AlignLeft : Qt::Alignment());
    }
    return alignments;
}

} // namespace

QString MainWindow::aiChatMessageBodyHtml(const QString& text) {
    QString normalized = text;
    normalized.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    normalized.replace(QLatin1Char('\r'), QLatin1Char('\n'));
    const QStringList lines = normalized.split(QLatin1Char('\n'));

    static const QRegularExpression boldPattern(QStringLiteral("\\*\\*([^*\\n]+?)\\*\\*"));
    static const QRegularExpression codePattern(QStringLiteral("`([^`\\n]+)`"));
    const auto inlineHtml = [](const QString& raw) {
        QString html = raw.toHtmlEscaped();
        html.replace(boldPattern, QStringLiteral("<b>\\1</b>"));
        html.replace(codePattern, QStringLiteral("<span style=\"font-family:Consolas,'Courier New',monospace; "
                                                 "background-color:#2a313a;\">\\1</span>"));
        return linkifyAiReferences(html);
    };
    static const QRegularExpression numberPattern(
        QStringLiteral("^[-+−]?\\d[\\d,]*(\\.\\d+)?([eE][-+]?\\d+)?\\s*[^\\s\\d]{0,8}$"));

    QStringList blocks;
    QStringList paragraph;
    const auto flushParagraph = [&]() {
        while (!paragraph.isEmpty() && paragraph.front().trimmed().isEmpty()) paragraph.removeFirst();
        while (!paragraph.isEmpty() && paragraph.back().trimmed().isEmpty()) paragraph.removeLast();
        if (paragraph.isEmpty()) {
            return;
        }
        QStringList htmlLines;
        for (const QString& line : paragraph) {
            htmlLines << inlineHtml(line);
        }
        blocks << htmlLines.join(QStringLiteral("<br>"));
        paragraph.clear();
    };

    for (qsizetype i = 0; i < lines.size(); ++i) {
        const QString& line = lines[i];
        const QVector<Qt::Alignment> alignments =
            line.contains(QLatin1Char('|')) && i + 1 < lines.size() ? markdownTableDelimiter(lines[i + 1]) : QVector<Qt::Alignment>{};
        const QStringList header = alignments.isEmpty() ? QStringList{} : splitMarkdownTableRow(line);
        if (alignments.isEmpty() || header.size() != alignments.size()) {
            paragraph << line;
            continue;
        }
        flushParagraph();
        const int columns = header.size();
        QVector<QStringList> rows;
        qsizetype next = i + 2;
        while (next < lines.size() && !lines[next].trimmed().isEmpty() && lines[next].contains(QLatin1Char('|'))) {
            QStringList cells = splitMarkdownTableRow(lines[next]);
            while (cells.size() < columns) cells << QString();
            while (cells.size() > columns) cells.removeLast();
            rows << cells;
            ++next;
        }
        // 没写对齐的列：正文全是数值（可带单位）时右对齐。
        QVector<Qt::Alignment> columnAlign = alignments;
        for (int column = 0; column < columns; ++column) {
            if (columnAlign[column] != Qt::Alignment()) {
                continue;
            }
            bool numeric = !rows.isEmpty();
            bool anyValue = false;
            for (const QStringList& row : rows) {
                const QString cell = row[column].trimmed();
                if (cell.isEmpty() || cell == QStringLiteral("-") || cell == QStringLiteral("—")) {
                    continue;
                }
                anyValue = true;
                numeric = numeric && numberPattern.match(cell).hasMatch();
            }
            columnAlign[column] = numeric && anyValue ? Qt::AlignRight : Qt::AlignLeft;
        }
        const auto alignAttribute = [](Qt::Alignment alignment) {
            return alignment == Qt::AlignRight ? QStringLiteral("right")
                   : alignment == Qt::AlignHCenter ? QStringLiteral("center")
                                                  : QStringLiteral("left");
        };
        QString table = QStringLiteral(
            "<table border=\"1\" cellspacing=\"0\" cellpadding=\"4\" "
            "style=\"border-collapse:collapse; border-color:#3a4550; border-style:solid; margin-top:4px; margin-bottom:4px;\">");
        table += QStringLiteral("<tr>");
        for (int column = 0; column < columns; ++column) {
            table += QStringLiteral("<th align=\"%1\" style=\"background-color:#2a333d; color:#dde5ec; font-weight:600;\">%2</th>")
                         .arg(alignAttribute(columnAlign[column]), inlineHtml(header[column]));
        }
        table += QStringLiteral("</tr>");
        for (int row = 0; row < rows.size(); ++row) {
            table += row % 2 == 1 ? QStringLiteral("<tr style=\"background-color:#1f252c;\">") : QStringLiteral("<tr>");
            for (int column = 0; column < columns; ++column) {
                table += QStringLiteral("<td align=\"%1\">%2</td>")
                             .arg(alignAttribute(columnAlign[column]), inlineHtml(rows[row][column]));
            }
            table += QStringLiteral("</tr>");
        }
        table += QStringLiteral("</table>");
        blocks << table;
        i = next - 1;
    }
    flushParagraph();
    return blocks.join(QString());
}

void MainWindow::hideAiChoices() {
    if (aiChoicePanel_ == nullptr) {
        return;
    }
    aiChoicePanel_->hide();
    // 点击回调里会走到这里：选项控件延后删除。
    for (QWidget* child : aiChoicePanel_->findChildren<QWidget*>(QString(), Qt::FindDirectChildrenOnly)) {
        child->hide();
        child->deleteLater();
    }
}

void MainWindow::answerAiChoice(const QString& answer) {
    if (aiInputEdit_ == nullptr || aiStatus_.busy || answer.trimmed().isEmpty()) {
        return;
    }
    aiInputEdit_->setPlainText(answer);
    handleAiSendClicked();
}

void MainWindow::showAiChoices() {
    hideAiChoices();
    if (aiChoicePanel_ == nullptr || !aiAgentTask_.awaitingUser() || aiAgentTask_.pendingOptions().isEmpty()) {
        return;
    }
    auto* layout = qobject_cast<QVBoxLayout*>(aiChoicePanel_->layout());
    if (layout == nullptr) {
        return;
    }
    const QStringList options = aiAgentTask_.pendingOptions();
    const bool multiSelect = aiAgentTask_.pendingMultiSelect();
    const QString itemStyle = QStringLiteral(
        "QLabel { color: #c9d3dc; background: #232a32; border: 1px solid #2f3841; border-radius: 6px; padding: 5px 8px; }"
        "QLabel:hover { border-color: #2f6fed; background: #26303b; }"
        "QLabel[selected=\"true\"] { color: #e6efff; background: #243043; border-color: #4a7bd0; }");
    auto selected = std::make_shared<QVector<bool>>(options.size(), false);
    QPushButton* confirm = nullptr;
    if (multiSelect) {
        confirm = new QPushButton(QCoreApplication::translate("CGCS", "确定"), aiChoicePanel_);
        confirm->setObjectName(QStringLiteral("aiChoiceConfirm"));
        confirm->setEnabled(false);
        confirm->setCursor(Qt::PointingHandCursor);
    }
    for (int index = 0; index < options.size(); ++index) {
        auto* item = new AiChoiceItem(QStringLiteral("%1. %2").arg(index + 1).arg(options[index]), aiChoicePanel_);
        item->setObjectName(QStringLiteral("aiChoice%1").arg(index + 1));
        item->setStyleSheet(itemStyle);
        item->setProperty("selected", false);
        const QString option = options[index];
        if (multiSelect) {
            item->onClick = [item, index, selected, confirm]() {
                (*selected)[index] = !(*selected)[index];
                item->setProperty("selected", (*selected)[index]);
                item->style()->unpolish(item);
                item->style()->polish(item);
                confirm->setEnabled(std::any_of(selected->begin(), selected->end(), [](bool value) { return value; }));
            };
        } else {
            item->onClick = [this, option]() { answerAiChoice(option); };
        }
        layout->addWidget(item);
    }
    if (confirm != nullptr) {
        connect(confirm, &QPushButton::clicked, this, [this, options, selected]() {
            QStringList chosen;
            for (int index = 0; index < options.size(); ++index) {
                if ((*selected)[index]) chosen << options[index];
            }
            answerAiChoice(chosen.join(QStringLiteral("、")));
        });
        layout->addWidget(confirm, 0, Qt::AlignRight);
    }
    aiChoicePanel_->show();
    hideAiFollowUpActions();
}

void MainWindow::refreshAiPlanPanel() {
    if (aiPlanPanel_ == nullptr || aiPlanToggleBtn_ == nullptr || aiPlanStepsLabel_ == nullptr) {
        return;
    }
    const auto& steps = aiAgentTask_.steps();
    if (steps.empty()) {
        aiPlanPanel_->hide();
        return;
    }
    int doneCount = 0;
    int blockedCount = 0;
    QString activeTitle;
    QStringList lines;
    lines.reserve(static_cast<int>(steps.size()));
    for (const gt::ai::AgentTask::Step& step : steps) {
        QString icon = QStringLiteral("○");
        QString color = QStringLiteral("#9aa8b6");
        QString titleHtml = step.title.toHtmlEscaped();
        if (step.status == QStringLiteral("done")) {
            ++doneCount;
            icon = QStringLiteral("✓");
            color = QStringLiteral("#59c28a");
        } else if (step.status == QStringLiteral("in_progress")) {
            icon = QStringLiteral("▶");
            color = QStringLiteral("#63a8ff");
            titleHtml = QStringLiteral("<b>%1</b>").arg(titleHtml);
            if (activeTitle.isEmpty()) activeTitle = step.title;
        } else if (step.status == QStringLiteral("blocked")) {
            ++blockedCount;
            icon = QStringLiteral("⚠");
            color = QStringLiteral("#e6b352");
        } else if (step.status == QStringLiteral("skipped")) {
            ++doneCount;
            icon = QStringLiteral("–");
            color = QStringLiteral("#7d8a96");
        }
        QString line = QStringLiteral("<span style=\"color:%1;\">%2</span> %3")
                           .arg(color, icon, titleHtml);
        if (!step.note.trimmed().isEmpty()) {
            QString shortNote = step.note.trimmed().simplified();
            if (shortNote.size() > 42) shortNote = shortNote.left(42) + QStringLiteral("…");
            line += QStringLiteral(" <span style=\"color:#7e8c99;\">(%1)</span>").arg(shortNote.toHtmlEscaped());
        }
        lines << line;
    }
    const int total = static_cast<int>(steps.size());
    const bool allDone = (doneCount == total && blockedCount == 0);
    QString headerText = aiPlanCollapsed_ ? QStringLiteral("▸ ") : QStringLiteral("▾ ");
    if (allDone) {
        headerText += QCoreApplication::translate("CGCS", "任务已完成 · %1/%2").arg(doneCount).arg(total);
    } else if (blockedCount > 0) {
        headerText += QCoreApplication::translate("CGCS", "任务计划 · %1/%2（%3 项受阻）").arg(doneCount).arg(total).arg(blockedCount);
    } else {
        headerText += QCoreApplication::translate("CGCS", "任务计划 · %1/%2").arg(doneCount).arg(total);
        if (aiPlanCollapsed_ && !activeTitle.isEmpty()) {
            QString shortActive = activeTitle;
            if (shortActive.size() > 22) shortActive = shortActive.left(22) + QStringLiteral("…");
            headerText += QStringLiteral(" · %1").arg(shortActive);
        }
    }
    aiPlanToggleBtn_->setText(headerText);
    aiPlanStepsLabel_->setText(lines.join(QStringLiteral("<br>")));
    aiPlanStepsLabel_->setVisible(!aiPlanCollapsed_);
    aiPlanPanel_->show();
}

void MainWindow::hideAiFollowUpActions() {
    if (aiFollowUpPanel_ == nullptr) {
        return;
    }
    aiFollowUpPanel_->hide();
    if (QLayout* layout = aiFollowUpPanel_->layout()) {
        while (QLayoutItem* item = layout->takeAt(0)) {
            if (QWidget* widget = item->widget()) {
                widget->hide();
                widget->deleteLater();
            }
            delete item;
        }
    }
}

void MainWindow::triggerAiFollowUpPrompt(const QString& prompt) {
    if (aiInputEdit_ == nullptr || aiStatus_.busy || prompt.trimmed().isEmpty()) {
        return;
    }
    const QString previousDraft = aiInputEdit_->toPlainText();
    aiInputEdit_->setPlainText(prompt);
    handleAiSendClicked();
    if (!previousDraft.trimmed().isEmpty()) {
        aiInputEdit_->setPlainText(previousDraft);
    }
}

void MainWindow::refreshAiFollowUpActions() {
    if (aiFollowUpPanel_ == nullptr) {
        return;
    }
    hideAiFollowUpActions();
    if (aiStatus_.busy || aiAgentTask_.awaitingUser() || aiImportTask_.participates() || aiLastTurnTools_.isEmpty()) {
        return;
    }
    auto hasPrefix = [this](const QString& prefix) {
        for (const QString& tool : aiLastTurnTools_) {
            if (tool.startsWith(prefix)) return true;
        }
        return false;
    };
    auto hasTool = [this](const QString& name) { return aiLastTurnTools_.contains(name); };

    struct QuickAction {
        QString label;
        QString prompt;
    };
    QVector<QuickAction> actions;
    if (aiLastTurnHadNonConverged_) {
        actions.push_back({QStringLiteral("诊断不收敛"), QStringLiteral("诊断刚才不收敛的原因，并检查模型健康状态。")});
        actions.push_back({QStringLiteral("阻尼牛顿重算"), QStringLiteral("请换用 damped_newton 求解器重新建立静力任务并计算。")});
    } else if (hasTool(QStringLiteral("section.optimize_full_stress"))) {
        actions.push_back({QStringLiteral("查看截面分配"), QStringLiteral("汇总展示当前模型的截面分配情况。")});
        actions.push_back({QStringLiteral("显示应力云图"), QStringLiteral("显示最新静力结果的应力云图并标注前 5 大应力构件。")});
    } else if (hasTool(QStringLiteral("structure.optimize"))) {
        actions.push_back({QStringLiteral("静力复核"), QStringLiteral("按当前优化后的模型建立并运行静力分析，核对最大位移与索力。")});
        actions.push_back({QStringLiteral("标注控制点"), QStringLiteral("高亮并标注优化后的主要移动节点。")});
    } else if (hasTool(QStringLiteral("analysis.run_task")) || hasTool(QStringLiteral("analysis.create_static_task"))) {
        actions.push_back({QStringLiteral("标注前5内力"), QStringLiteral("在图上标注本次静力结果中前 5 大内力构件，并聚焦查看。")});
        actions.push_back({QStringLiteral("位移云图"), QStringLiteral("显示本次静力分析的总位移云图。")});
        actions.push_back({QStringLiteral("满应力选截面"), QStringLiteral("按当前荷载工况做一次满应力截面选配。")});
    } else if (hasPrefix(QStringLiteral("template.")) || hasTool(QStringLiteral("geometry.build"))
               || hasTool(QStringLiteral("membrane.create_patches"))
               || hasTool(QStringLiteral("model.create_beam_elements"))
               || hasTool(QStringLiteral("model.create_line_elements"))) {
        actions.push_back({QStringLiteral("施加常规荷载"), QStringLiteral("给当前结构施加合理的常规荷载并检查支座，然后说明假设。")});
        actions.push_back({QStringLiteral("运行静力分析"), QStringLiteral("基于当前模型和荷载建立并运行静力分析。")});
        actions.push_back({QStringLiteral("显示实际截面"), QStringLiteral("打开三维实际截面显示并适配视图。")});
    }
    if (actions.isEmpty()) {
        return;
    }
    auto* layout = qobject_cast<QHBoxLayout*>(aiFollowUpPanel_->layout());
    if (layout == nullptr) {
        return;
    }
    for (const QuickAction& action : actions) {
        auto* btn = new QToolButton(aiFollowUpPanel_);
        btn->setText(action.label);
        btn->setToolTip(action.prompt);
        btn->setCursor(Qt::PointingHandCursor);
        btn->setAutoRaise(false);
        btn->setFixedHeight(gt::ui::dp(24));
        btn->setStyleSheet(QStringLiteral(
            "QToolButton { color: #b7d4f6; background: #1f2833; border: 1px solid #324459; "
            "border-radius: 11px; padding: 1px 10px; font-size: 11px; }"
            "QToolButton:hover { background: #29384a; border-color: #5488c7; color: #eef5fd; }"));
        const QString prompt = action.prompt;
        connect(btn, &QToolButton::clicked, this, [this, prompt]() { triggerAiFollowUpPrompt(prompt); });
        layout->addWidget(btn);
    }
    layout->addStretch(1);
    aiFollowUpPanel_->show();
}

void MainWindow::queueAiSteerMessage() {
    if (aiInputEdit_ == nullptr || !aiStatus_.busy || aiImportTask_.participates()) {
        return;
    }
    const QString message = aiInputEdit_->toPlainText().trimmed();
    if (message.isEmpty()) {
        return;
    }
    aiQueuedSteerMessages_.push_back(message);
    aiInputEdit_->clear();
    appendAiChatMessage(QStringLiteral("User"), message);
    appendAiChatMessage(QStringLiteral("系统"),
                        QCoreApplication::translate("CGCS", "已排队中途补充指令（共 %1 条，将在下一轮自动注入）。").arg(aiQueuedSteerMessages_.size()));
}

QString MainWindow::consumeQueuedAiSteerText(QStringList* extraGuidePacks) {
    if (aiQueuedSteerMessages_.isEmpty()) {
        return QString();
    }
    const QString combined = aiQueuedSteerMessages_.join(QStringLiteral("\n"));
    aiQueuedSteerMessages_.clear();
    const QStringList routed = aiGuidePacksForRequest(combined, {});
    if (extraGuidePacks != nullptr) {
        for (const QString& pack : routed) {
            if (!extraGuidePacks->contains(pack)) {
                extraGuidePacks->push_back(pack);
            }
        }
    }
    loadAiGuidePacks(routed);
    aiAgentTask_.resume(combined, routed);
    appendAiConversationMemory(QStringLiteral("user"), QStringLiteral("【中途补充指令】") + combined);
    aiNativeTranscript_.appendUser(QStringLiteral("【中途补充指令】") + combined);
    refreshAiPlanPanel();
    return combined;
}

void MainWindow::dispatchQueuedAiSteerIfIdle() {
    if (aiStatus_.busy || aiQueuedSteerMessages_.isEmpty() || aiInputEdit_ == nullptr) {
        return;
    }
    const QString combined = aiQueuedSteerMessages_.join(QStringLiteral("\n"));
    aiQueuedSteerMessages_.clear();
    triggerAiFollowUpPrompt(combined);
}

QWidget* MainWindow::buildAiChatPanel(QWidget* parent) {
    auto* panel = new QWidget(parent);
    auto* layout = new QVBoxLayout(panel);
    layout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(4), gt::ui::dp(4), gt::ui::dp(6));
    layout->setSpacing(gt::ui::dp(4));

    auto* chatHeader = new QWidget(panel);
    auto* chatHeaderLayout = new QHBoxLayout(chatHeader);
    chatHeaderLayout->setContentsMargins(0, 0, 0, 0);
    chatHeaderLayout->setSpacing(gt::ui::dp(4));
    auto* intelligentImportBtn = new QToolButton(chatHeader);
    intelligentImportBtn->setObjectName(QStringLiteral("aiIntelligentImportButton"));
    intelligentImportBtn->setText(QCoreApplication::translate("CGCS", "智能导入"));
    intelligentImportBtn->setToolTip(QCoreApplication::translate("CGCS", "选择单个文件或整个文件夹，提取并校验后直接新建工程；不确定时弹窗确认"));
    intelligentImportBtn->setAutoRaise(true);
    intelligentImportBtn->setCursor(Qt::PointingHandCursor);
    intelligentImportBtn->setPopupMode(QToolButton::InstantPopup);
    auto* importMenu = new QMenu(intelligentImportBtn);
    auto* fileAction = importMenu->addAction(QCoreApplication::translate("CGCS", "选择单个文件…"));
    auto* folderAction = importMenu->addAction(QCoreApplication::translate("CGCS", "选择整个文件夹…"));
    auto* resumeAction = importMenu->addAction(QCoreApplication::translate("CGCS", "恢复上次导入…"));
    auto* propertiesAction=importMenu->addAction(QCoreApplication::translate("CGCS", "补充当前模型的材料或截面…"));
    fileAction->setObjectName(QStringLiteral("aiImportSingleFile"));
    folderAction->setObjectName(QStringLiteral("aiImportFolder"));
    intelligentImportBtn->setMenu(importMenu);
    chatHeaderLayout->addWidget(intelligentImportBtn);
    const auto beginImport = [this](const QString& input,bool propertiesOnly=false) {
        if (aiStatus_.busy) {
            QMessageBox::information(this, QCoreApplication::translate("CGCS", "智能导入"), QCoreApplication::translate("CGCS", "AI 正在处理任务，请等待当前步骤完成或先停止。"));
            return;
        }
        if (input.isEmpty()) return;
        const bool singleFile=QFileInfo(input).isFile();
        if(propertiesOnly && !guiModel_.importAudit().contains("defaultEntries")) {
            QMessageBox::information(this,QCoreApplication::translate("CGCS", "补充参数"),QCoreApplication::translate("CGCS", "当前工程没有新版智能导入的默认属性记录，无法可靠匹配补充。"));return;
        }
        if(propertiesOnly)aiImportTask_.requestPropertySupplement(input);else aiImportTask_.requestNewProject(input);
        const auto started = aiToolRegistry_.execute({QStringLiteral("project.import_workflow"),
            {{QStringLiteral("action"), QStringLiteral("start")}, {QStringLiteral("path"), input},{QStringLiteral("properties_only"),propertiesOnly}}});
        if (!started.ok) {
            aiImportTask_ = gt::ai::ImportTask();
            QMessageBox::warning(this, QCoreApplication::translate("CGCS", "智能导入"), started.message);
            return;
        }
        // Known layouts execute locally before making any network request.
        // Unsupported cards leave the snapshot unchanged and fall back to AI.
        const auto state=aiToolRegistry_.execute({QStringLiteral("project.import_workflow"),{{"action","status"}}});
        bool ready=state.data.value("stage")==QStringLiteral("ready");
        if(!propertiesOnly && !ready && state.data.value("stage")==QStringLiteral("sources")) {
            setAiActivity(QStringLiteral("本地提取"),QStringLiteral("正在检查已知格式并执行提取方案。"));
            const auto local=aiToolRegistry_.execute({QStringLiteral("project.import_workflow"),{{"action","auto_extract"}}});
            ready=local.ok && local.data.value("stage")==QStringLiteral("ready");
            if(local.data.value("stopReason")==QStringLiteral("cancelled")) {
                setAiActivity(QStringLiteral("导入已暂停"),QStringLiteral("已取消本地提取，进度已保存。"),false);return;
            }
            if(!ready) {
                // The synchronous local attempt has ended. Release its busy
                // state before handleAiSendClicked checks for an active request.
                // sendAiRequest will acquire the busy state for the real request.
                setAiActivity(QStringLiteral("准备智能提取"),local.message,false);
            }
        }
        if(ready) {
            const auto created=aiToolRegistry_.execute({QStringLiteral("project.import_workflow"),{{"action","create_project"}}});
            if(created.ok) {
                const auto message=aiImportTask_.completionMessage();
                appendAiChatMessage(QStringLiteral("AI"),message);
                aiImportTask_.next(0);
                setAiActivity(QStringLiteral("智能导入完成"),message,false,QColor(89,194,138));
            }else setAiActivity(QStringLiteral("导入已暂停"),created.message,false,QColor(230,179,82));
            return;
        }
        const QString previousDraft = aiInputEdit_->toPlainText();
        // 导入请求由程序代发：输入框里没发出去的图片不随它走，发完放回原处。
        auto imageDraft = std::move(aiPendingImages_);
        aiPendingImages_.clear();
        const auto restoreImageDraft = [this, &imageDraft]() {
            aiPendingImages_ = std::move(imageDraft);
            refreshAiAttachmentPanel();
        };
        if(propertiesOnly) {
            QJsonArray targets;
            QSet<QString> seen;
            for(const auto& item:guiModel_.importAudit().value("defaultEntries").toArray()) {
                const auto entry=item.toObject();const auto key=entry.value("material").toString()+"|"+entry.value("section").toString();
                if(seen.contains(key))continue;seen.insert(key);
                if(targets.size()<50)targets.append(QJsonObject{{"material",entry.value("material")},{"section",entry.value("section")},{"missingFields",QJsonArray::fromStringList(entry.value("values").toObject().keys())}});
            }
            aiInputEdit_->setPlainText(QStringLiteral("请继续智能导入：从所选资料补充当前模型的材料/截面参数。propertiesOnly=true：只执行 sources→units→materials→sections→review，跳过节点、单元、支座及荷载阶段。保留资料中的原始材料/截面编号，不根据名称猜测编号。ready 后调用 create_project，程序会只更新当前工程仍为导入占位值的属性。未匹配或已手动修改的字段保留。待补充编号及缺项示例：%1").arg(QString::fromUtf8(QJsonDocument(targets).toJson(QJsonDocument::Compact))));
            handleAiSendClicked();aiInputEdit_->setPlainText(previousDraft);restoreImageDraft();return;
        }
        aiInputEdit_->setPlainText(QStringLiteral(
            "请智能导入%1“%2”。%3"
            "请按照固定的格式转换工作流，依次提取和核对模型信息。"
            "先确定节点及单元连接关系，再按单元需求找材料和截面。材料、截面缺项采用程序默认值并标记待核对，保留已识别参数。"
            "长度/力单位、坐标系、连接关系或不支持的语义不确定时弹窗确认；未声明且尚未使用的质量单位可填 unspecified。"
            "校验成功后直接新建未保存工程，无需选择生成文件名或保存位置。"
            "报告提取结果和确认事项。")
            .arg(singleFile ? QCoreApplication::translate("CGCS", "单个文件") : QCoreApplication::translate("CGCS", "整个文件夹"),
                 QDir::fromNativeSeparators(input),
                 singleFile ? QStringLiteral("只允许从这个文件读取信息，不得扫描父目录或读取旁边的文件。")
                            : QStringLiteral("递归检查此文件夹及其所有子文件夹中的资料，不能漏读相关信息。")));
        handleAiSendClicked();
        aiInputEdit_->setPlainText(previousDraft);
        restoreImageDraft();
    };
    const auto selectImportSource=[this,beginImport](bool singleFile) {
        const auto input=singleFile?QFileDialog::getOpenFileName(this,QCoreApplication::translate("CGCS", "选择模型资料文件（仅读取此文件）"),QString(),QCoreApplication::translate("CGCS", "所有文件 (*.*)"))
            :QFileDialog::getExistingDirectory(this,QCoreApplication::translate("CGCS", "选择模型资料文件夹（包含所有子文件夹）"));
        beginImport(input);
    };
    connect(fileAction, &QAction::triggered, this, [selectImportSource]() { selectImportSource(true); });
    connect(folderAction, &QAction::triggered, this, [selectImportSource]() { selectImportSource(false); });
    connect(resumeAction,&QAction::triggered,this,[this,beginImport](){
        QSettings settings;const auto input=settings.value(QStringLiteral("aiImport/lastInput")).toString();
        if(input.isEmpty()||!QFileInfo::exists(input)){QMessageBox::information(this,QCoreApplication::translate("CGCS", "恢复导入"),QCoreApplication::translate("CGCS", "没有可恢复的来源，请重新选择文件或文件夹。"));return;}
        beginImport(input,settings.value(QStringLiteral("aiImport/lastPropertiesOnly"),false).toBool());
    });
    connect(propertiesAction,&QAction::triggered,this,[this,beginImport](){beginImport(QFileDialog::getOpenFileName(this,QCoreApplication::translate("CGCS", "选择材料或截面补充资料"),QString(),QCoreApplication::translate("CGCS", "所有文件 (*.*)")),true);});
    chatHeaderLayout->addStretch(1);
    aiCameraLockBtn_ = new QToolButton(chatHeader);
    aiCameraLockBtn_->setCheckable(true);
    aiCameraLockBtn_->setChecked(aiAllowCameraControl_);
    aiCameraLockBtn_->setText(QCoreApplication::translate("CGCS", "视角跟随"));
    aiCameraLockBtn_->setToolTip(QCoreApplication::translate("CGCS", "勾选时允许 AI 自动聚焦/适配三维视角；取消勾选可锁定当前相机视角"));
    aiCameraLockBtn_->setAutoRaise(true);
    aiCameraLockBtn_->setCursor(Qt::PointingHandCursor);
    aiCameraLockBtn_->setFixedHeight(gt::ui::dp(22));
    aiCameraLockBtn_->setStyleSheet(QStringLiteral(
        "QToolButton { color: #8a97a4; border: 1px solid transparent; border-radius: 4px; padding: 1px 6px; }"
        "QToolButton:checked { color: #8cc2ff; background: #1f2b38; border-color: #35506d; }"
        "QToolButton:hover { background: #262d35; border-color: #3a4550; color: #dde5ec; }"));
    connect(aiCameraLockBtn_, &QToolButton::toggled, this, [this](bool checked) {
        aiAllowCameraControl_ = checked;
        if (aiCameraLockBtn_ != nullptr) {
            aiCameraLockBtn_->setText(checked ? QCoreApplication::translate("CGCS", "视角跟随") : QCoreApplication::translate("CGCS", "视角已锁"));
        }
    });
    chatHeaderLayout->addWidget(aiCameraLockBtn_, 0, Qt::AlignRight | Qt::AlignVCenter);
    aiExportTraceBtn_ = new QToolButton(chatHeader);
    aiExportTraceBtn_->setText(QCoreApplication::translate("CGCS", "轨迹"));
    aiExportTraceBtn_->setToolTip(QCoreApplication::translate("CGCS", "查看或导出当前 AI 运行统计（Token、工具调用、耗时、成功状态）"));
    aiExportTraceBtn_->setAutoRaise(true);
    aiExportTraceBtn_->setCursor(Qt::PointingHandCursor);
    aiExportTraceBtn_->setFixedHeight(gt::ui::dp(22));
    aiExportTraceBtn_->setStyleSheet(QStringLiteral(
        "QToolButton { color: #8a97a4; border: 1px solid transparent; border-radius: 4px; padding: 1px 6px; }"
        "QToolButton:hover { background: #262d35; border-color: #3a4550; color: #dde5ec; }"));
    connect(aiExportTraceBtn_, &QToolButton::clicked, this, &MainWindow::exportAiTrace);
    chatHeaderLayout->addWidget(aiExportTraceBtn_, 0, Qt::AlignRight | Qt::AlignVCenter);
    aiClearHistoryBtn_ = new QToolButton(chatHeader);
    aiClearHistoryBtn_->setText(QCoreApplication::translate("CGCS", "清空"));
    aiClearHistoryBtn_->setToolTip(QCoreApplication::translate("CGCS", "清空AI对话记录和上下文"));
    aiClearHistoryBtn_->setAutoRaise(true);
    aiClearHistoryBtn_->setCursor(Qt::PointingHandCursor);
    aiClearHistoryBtn_->setFixedHeight(gt::ui::dp(22));
    aiClearHistoryBtn_->setStyleSheet(QStringLiteral(
        "QToolButton { color: #8a97a4; border: 1px solid transparent; border-radius: 4px; padding: 1px 6px; }"
        "QToolButton:hover { background: #262d35; border-color: #3a4550; color: #dde5ec; }"));
    connect(aiClearHistoryBtn_, &QToolButton::clicked, this, &MainWindow::clearAiConversationHistory);
    chatHeaderLayout->addWidget(aiClearHistoryBtn_, 0, Qt::AlignRight | Qt::AlignVCenter);
    layout->addWidget(chatHeader, 0);

    // 顶部可折叠任务进度卡片（绑定 agent.plan，有计划时显示）。
    aiPlanPanel_ = new QWidget(panel);
    aiPlanPanel_->setObjectName(QStringLiteral("aiPlanPanel"));
    aiPlanPanel_->setStyleSheet(QStringLiteral(
        "QWidget#aiPlanPanel { background: #1e252d; border: 1px solid #2e3945; border-radius: 6px; }"));
    auto* planLayout = new QVBoxLayout(aiPlanPanel_);
    planLayout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(4), gt::ui::dp(8), gt::ui::dp(6));
    planLayout->setSpacing(gt::ui::dp(3));
    aiPlanToggleBtn_ = new QToolButton(aiPlanPanel_);
    aiPlanToggleBtn_->setText(QCoreApplication::translate("CGCS", "▾ 任务计划"));
    aiPlanToggleBtn_->setAutoRaise(true);
    aiPlanToggleBtn_->setCursor(Qt::PointingHandCursor);
    aiPlanToggleBtn_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    aiPlanToggleBtn_->setStyleSheet(QStringLiteral(
        "QToolButton { color: #c7d6e6; font-weight: 600; font-size: 11px; text-align: left; border: none; padding: 1px 0; }"
        "QToolButton:hover { color: #eef5fd; }"));
    connect(aiPlanToggleBtn_, &QToolButton::clicked, this, [this]() {
        aiPlanCollapsed_ = !aiPlanCollapsed_;
        refreshAiPlanPanel();
    });
    planLayout->addWidget(aiPlanToggleBtn_);
    aiPlanStepsLabel_ = new QLabel(aiPlanPanel_);
    aiPlanStepsLabel_->setTextFormat(Qt::RichText);
    aiPlanStepsLabel_->setWordWrap(true);
    aiPlanStepsLabel_->setStyleSheet(QStringLiteral("QLabel { color: #cfd8e3; font-size: 11px; background: transparent; border: none; }"));
    planLayout->addWidget(aiPlanStepsLabel_);
    aiPlanPanel_->hide();
    layout->addWidget(aiPlanPanel_, 0);

    // QTextBrowser 只为让 cgcs: 链接可点（对象引用定位、还原视图），不自行跳转。
    auto* conversationBrowser = new QTextBrowser(panel);
    conversationBrowser->setOpenLinks(false);
    conversationBrowser->setOpenExternalLinks(false);
    connect(conversationBrowser, &QTextBrowser::anchorClicked, this, &MainWindow::handleAiConversationLink);
    connect(conversationBrowser, qOverload<const QUrl&>(&QTextBrowser::highlighted),
            this, &MainWindow::hoverAiConversationLink);
    aiConversationEdit_ = conversationBrowser;
    aiConversationEdit_->setReadOnly(true);
    aiConversationEdit_->setPlainText(QCoreApplication::translate("CGCS", "AI助手已就绪。\n可以输入：建立一个10米×10米的网架结构"));
    layout->addWidget(aiConversationEdit_, 1);
    aiConversationEdit_->setAcceptRichText(true);
    aiConversationEdit_->setFrameShape(QFrame::NoFrame);
    aiConversationEdit_->document()->setDocumentMargin(gt::ui::dp(4));
    aiConversationEdit_->setStyleSheet(QStringLiteral(
        "QTextEdit { background: transparent; border: none; }"));
    aiConversationEdit_->clear();
    appendAiChatMessage(QStringLiteral("AI"),
                        QStringLiteral("可以输入：建立一个10米×10米的网架结构"));

    aiFollowUpPanel_ = new QWidget(panel);
    aiFollowUpPanel_->setObjectName(QStringLiteral("aiFollowUpPanel"));
    auto* followUpLayout = new QHBoxLayout(aiFollowUpPanel_);
    followUpLayout->setContentsMargins(0, gt::ui::dp(2), 0, gt::ui::dp(2));
    followUpLayout->setSpacing(gt::ui::dp(6));
    aiFollowUpPanel_->hide();
    layout->addWidget(aiFollowUpPanel_);

    aiChoicePanel_ = new QWidget(panel);
    aiChoicePanel_->setObjectName(QStringLiteral("aiChoicePanel"));
    auto* choiceLayout = new QVBoxLayout(aiChoicePanel_);
    choiceLayout->setContentsMargins(0, 0, 0, 0);
    choiceLayout->setSpacing(gt::ui::dp(4));
    aiChoicePanel_->hide();
    layout->addWidget(aiChoicePanel_);

    // 待发送的图片：缩略图排在输入框上方，没有图片时不占位置。
    aiAttachmentPanel_ = new QWidget(panel);
    aiAttachmentPanel_->setObjectName(QStringLiteral("aiAttachmentPanel"));
    auto* attachmentLayout = new QHBoxLayout(aiAttachmentPanel_);
    attachmentLayout->setContentsMargins(0, 0, 0, 0);
    attachmentLayout->setSpacing(gt::ui::dp(6));
    aiAttachmentPanel_->hide();
    layout->addWidget(aiAttachmentPanel_);

    // 粘贴的截图、拖进来的图片文件成为附件，不进文字。
    auto* inputEdit = new gt::ai::ChatInputEdit(panel);
    inputEdit->onImages = [this](const QList<QImage>& images) { addAiPendingImages(images); };
    aiInputEdit_ = inputEdit;
    aiInputEdit_->setFixedHeight(gt::ui::dp(72));
    aiInputEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "输入结构设计要求（Enter 发送，Shift+Enter 换行）"));
    aiInputEdit_->setStyleSheet(QStringLiteral(
        "QPlainTextEdit { background: #232a32; border: 1px solid #2f3841; border-radius: 6px; padding: 5px; }"
        "QPlainTextEdit:focus { border: 1px solid #2f6fed; background: #232a32; }"));
    aiInputEdit_->installEventFilter(this);
    layout->addWidget(aiInputEdit_);
    return panel;
}

void MainWindow::addAiPendingImages(const QList<QImage>& images) {
    bool skipped = false;
    for (const QImage& image : images) {
        if (image.isNull()) continue;
        if (static_cast<int>(aiPendingImages_.size()) >= gt::ai::kMaxImagesPerMessage) {
            skipped = true;
            break;
        }
        AiPendingImage pending;
        pending.attachment = gt::ai::encodeImageAttachment(image);
        if (pending.attachment.base64.isEmpty()) continue;
        // 预览留 2 倍像素，高分屏上不糊。
        pending.preview = image.scaled(480, 320, Qt::KeepAspectRatio, Qt::SmoothTransformation);
        aiPendingImages_.push_back(std::move(pending));
    }
    refreshAiAttachmentPanel();
    if (skipped && aiInputEdit_ != nullptr) {
        QToolTip::showText(aiInputEdit_->mapToGlobal(QPoint(0, 0)),
                           QCoreApplication::translate("CGCS", "每条消息最多 %1 张图片").arg(gt::ai::kMaxImagesPerMessage), aiInputEdit_);
    }
    if (aiInputEdit_ != nullptr) aiInputEdit_->setFocus();
}

void MainWindow::removeAiPendingImage(int index) {
    if (index < 0 || index >= static_cast<int>(aiPendingImages_.size())) return;
    aiPendingImages_.erase(aiPendingImages_.begin() + index);
    refreshAiAttachmentPanel();
}

void MainWindow::refreshAiAttachmentPanel() {
    if (aiAttachmentPanel_ == nullptr) return;
    auto* layout = qobject_cast<QHBoxLayout*>(aiAttachmentPanel_->layout());
    if (layout == nullptr) return;
    // 移除按钮的点击回调会走到这里：旧控件延后删除。
    while (QLayoutItem* item = layout->takeAt(0)) {
        if (QWidget* widget = item->widget()) {
            widget->hide();
            widget->deleteLater();
        }
        delete item;
    }
    const qreal ratio = aiAttachmentPanel_->devicePixelRatioF();
    const int thumbHeight = gt::ui::dp(52);
    const int thumbMaxWidth = gt::ui::dp(96);
    for (int index = 0; index < static_cast<int>(aiPendingImages_.size()); ++index) {
        QPixmap pixmap = QPixmap::fromImage(aiPendingImages_[index].preview.scaled(
            QSize(thumbMaxWidth, thumbHeight) * ratio, Qt::KeepAspectRatio, Qt::SmoothTransformation));
        pixmap.setDevicePixelRatio(ratio);
        auto* thumb = new QLabel(aiAttachmentPanel_);
        thumb->setObjectName(QStringLiteral("aiAttachment%1").arg(index + 1));
        thumb->setPixmap(pixmap);
        thumb->setAlignment(Qt::AlignCenter);
        thumb->setStyleSheet(QStringLiteral("QLabel { background: #1b2026; border: 1px solid #2f3841; border-radius: 4px; }"));
        const QSize pixmapSize = pixmap.deviceIndependentSize().toSize();
        // 留出右上角移除按钮的位置，窄图也够点。
        thumb->setFixedSize(std::max(pixmapSize.width(), gt::ui::dp(36)) + 2, thumbHeight + 2);
        auto* remove = new QToolButton(thumb);
        remove->setObjectName(QStringLiteral("aiAttachmentRemove%1").arg(index + 1));
        remove->setText(QStringLiteral("×"));
        remove->setToolTip(QCoreApplication::translate("CGCS", "移除这张图片"));
        remove->setCursor(Qt::PointingHandCursor);
        remove->setFixedSize(gt::ui::dps(16, 16));
        remove->setStyleSheet(QStringLiteral(
            "QToolButton { color: #dde5ec; background: rgba(20, 24, 30, 210); border: none; border-radius: 3px; padding: 0; }"
            "QToolButton:hover { background: #b23b3b; }"));
        remove->move(thumb->width() - remove->width() - 1, 1);
        connect(remove, &QToolButton::clicked, this, [this, index]() { removeAiPendingImage(index); });
        layout->addWidget(thumb);
    }
    layout->addStretch(1);
    aiAttachmentPanel_->setVisible(!aiPendingImages_.empty());
}

void MainWindow::appendAiChatImages(const QList<QImage>& previews) {
    if (aiConversationEdit_ == nullptr || previews.isEmpty()) return;
    closeAiReasoningStream();
    discardAiReplyStream();
    const int maxWidth = gt::ui::dp(132);
    const int maxHeight = gt::ui::dp(84);
    QTextCursor cursor(aiConversationEdit_->document());
    cursor.movePosition(QTextCursor::End);
    // 自己的段落格式：沿用上一条消息的 1.55 倍行高会把图片行撑出一大片空白。
    QTextBlockFormat imageBlock;
    imageBlock.setAlignment(Qt::AlignLeft);
    imageBlock.setTopMargin(gt::ui::dp(6));
    imageBlock.setBottomMargin(gt::ui::dp(4));
    imageBlock.setLineHeight(0, QTextBlockFormat::SingleHeight);
    if (cursor.block().length() > 1) {
        cursor.insertBlock(imageBlock, QTextCharFormat());
    } else {
        cursor.setBlockFormat(imageBlock);
        cursor.setBlockCharFormat(QTextCharFormat());
    }
    for (const QImage& preview : previews) {
        if (preview.isNull()) continue;
        // 文档里按逻辑尺寸显示，资源本身保留预览的全部像素。
        const QSize shown = preview.size().scaled(maxWidth, maxHeight, Qt::KeepAspectRatio);
        const QUrl url(QStringLiteral("cgcs-chat-image:%1").arg(aiNextChatImageId_++));
        aiConversationEdit_->document()->addResource(QTextDocument::ImageResource, url, preview);
        QTextImageFormat image;
        image.setName(url.toString());
        image.setWidth(shown.width());
        image.setHeight(shown.height());
        cursor.insertImage(image);
        cursor.insertText(QStringLiteral(" "), QTextCharFormat());
    }
    // 下一条消息（这条的文字，或 AI 的回复）另起一段。
    cursor.insertBlock(QTextBlockFormat(), QTextCharFormat());
    aiConversationEdit_->setTextCursor(cursor);
}

void MainWindow::setAiActivity(const QString& title, const QString& detail, bool busy, const QColor& color) {
    aiStatus_.setPhase(title, detail, color, busy);
    if (aiStatusWidget_) aiStatusWidget_->refresh();
    // While busy the send button becomes the stop button (see its click handler).
    if (aiSendBtn_) {
        aiSendBtn_->setEnabled(!busy || !aiStopRequested_);
        aiSendBtn_->setText(busy ? QCoreApplication::translate("CGCS", "停止") : QCoreApplication::translate("CGCS", "发送"));
        aiSendBtn_->setToolTip(busy ? QCoreApplication::translate("CGCS", "当前请求或工具结束后停止 AI 自动执行；任务计划保留，可输入“继续”恢复")
                                    : QString());
    }
    if (aiConnectBtn_) aiConnectBtn_->setEnabled(!busy);
    if (aiSettingsBtn_) aiSettingsBtn_->setEnabled(!busy);
    if (aiModelCombo_) aiModelCombo_->setEnabled(!busy);
    if (aiClearHistoryBtn_) aiClearHistoryBtn_->setEnabled(!busy);
    if (aiInputEdit_) {
        aiInputEdit_->setPlaceholderText(
            busy && !aiImportTask_.participates()
                ? QCoreApplication::translate("CGCS", "AI 运行中，输入补充要求按 Enter 可在下一轮插入…")
                : QCoreApplication::translate("CGCS", "输入结构设计要求（Enter 发送，Shift+Enter 换行）"));
    }
    if (busy) {
        hideAiFollowUpActions();
    } else {
        refreshAiPlanPanel();
        refreshAiFollowUpActions();
        if (!aiQueuedSteerMessages_.isEmpty()) {
            QTimer::singleShot(0, this, &MainWindow::dispatchQueuedAiSteerIfIdle);
        }
    }
}

void MainWindow::updateAiConnectionStatus(const QString& text, const QColor& color) {
    QString title = text;
    QString detail;
    bool busy = false;
    if (text == QStringLiteral("思考中")) {
        title = QStringLiteral("等待模型回复");
        detail = QStringLiteral("请求已发送，等待服务端生成完整回复。"); busy = true;
    } else if (text == QStringLiteral("意图识别中")) {
        detail = QStringLiteral("正在判断任务需要的功能模块，尚未执行工具。"); busy = true;
    } else if (text == QStringLiteral("连接中") || text == QStringLiteral("自动连接")) {
        title = QStringLiteral("正在测试连接");
        detail = QStringLiteral("向当前模型发送测试请求，等待有效回复。"); busy = true;
    } else if (text == QStringLiteral("已连接")) {
        title = QStringLiteral("回复已接收");
        detail = QStringLiteral("正在解析回复并检查下一步操作。"); busy = true;
    } else if (text == QStringLiteral("获取模型")) {
        detail = QStringLiteral("正在读取服务端模型列表；列表可用不等于模型调用成功。"); busy = true;
    } else if (text == QStringLiteral("重试中")) {
        detail = QStringLiteral("请求暂未成功，正在等待自动重试。"); busy = true;
    } else if (text == QStringLiteral("连接")) {
        title = QStringLiteral("尚未验证连接");
        detail = QStringLiteral("可点击“测试连接”验证当前接口和模型。");
    } else if (text == QStringLiteral("缺少密钥")) {
        detail = QStringLiteral("请在“配置”中填写 API Key 后重试。");
    } else if (text == QStringLiteral("请选模型")) {
        detail = QStringLiteral("模型列表已加载，请选择或输入模型名称，再测试连接。");
    } else {
        detail = QStringLiteral("当前步骤未成功完成，请检查配置或重试。详情中可查看最近请求信息。");
    }
    setAiActivity(title, detail, busy, color);
}

void MainWindow::updateAiTokenUsageLabel() {
    if (aiStatusWidget_) aiStatusWidget_->refresh();
}

void MainWindow::clearAiConversationHistory() {
    if (aiStatus_.busy) return;
    aiImportTask_.onUserMessage(false);
    aiConversationMemory_.clear();
    aiNativeTranscript_.clear();
    aiPendingNativeTurn_ = {};
    aiAgentTask_.clear();
    aiLoadedGuidePacks_.clear();
    aiHistoryBudgetReduced_ = false;
    clearAiToolCache();
    aiSessionSummary_.clear();
    aiTraceEvents_ = QJsonArray{};
    aiTraceSessionStartedAt_ = QDateTime();
    aiDisplayedThinkingText_.clear();
    aiConsecutiveToolFailureRetries_ = 0;
    aiViewReplayLog_.clear();
    aiViewSnapshots_.clear();
    aiViewLogChanged_ = false;
    aiLastTurnTools_.clear();
    aiLastTurnHadNonConverged_ = false;
    aiQueuedSteerMessages_.clear();
    hideAiChoices();
    hideAiFollowUpActions();
    refreshAiPlanPanel();
    if (aiConversationEdit_ != nullptr) {
        aiConversationEdit_->clear();
        // Positions recorded in the old document mean nothing in the new one.
        aiReplyStreamStart_ = aiReplyStreamEnd_ = -1;
        aiReplyStreamPending_ = false;
        aiReplyStreamText_.clear();
        aiToolStatusStart_ = aiToolStatusEnd_ = -1;
        aiReasoningStreamEnd_ = -1;
        appendAiChatMessage(QStringLiteral("AI"), QStringLiteral("对话记录已清空。"));
    }
}

void MainWindow::recordAiTraceEvent(const QString& type, const QJsonObject& payload) {
    if (!aiTraceSessionStartedAt_.isValid()) {
        aiTraceSessionStartedAt_ = QDateTime::currentDateTime();
    }
    QJsonObject entry = payload;
    entry.insert(QStringLiteral("seq"), aiTraceEvents_.size() + 1);
    entry.insert(QStringLiteral("type"), type);
    entry.insert(QStringLiteral("timestamp"), QDateTime::currentDateTime().toString(Qt::ISODateWithMs));
    aiTraceEvents_.append(entry);
}

void MainWindow::exportAiTrace() {
    if (aiTraceEvents_.isEmpty()) {
        QMessageBox::information(this, QCoreApplication::translate("CGCS", "AI 运行轨迹"),
                                 QCoreApplication::translate("CGCS", "当前会话还没有 AI 运行记录。"));
        return;
    }

    int llmRequests = 0;
    int llmSucceeded = 0;
    int llmFailed = 0;
    qint64 totalLlmElapsedMs = 0;
    int toolCalls = 0;
    int toolSucceeded = 0;
    int toolFailed = 0;
    qint64 totalToolElapsedMs = 0;
    qint64 totalInputTokens = 0;
    qint64 totalOutputTokens = 0;
    qint64 totalCachedInputTokens = 0;
    qint64 totalTokens = 0;
    bool hasTokenTotals = false;

    struct ToolStat {
        int total = 0;
        int ok = 0;
        int failed = 0;
        qint64 elapsedMs = 0;
    };
    QMap<QString, ToolStat> toolStats;
    QStringList failureNotes;

    for (const QJsonValue& val : aiTraceEvents_) {
        const QJsonObject ev = val.toObject();
        const QString type = ev.value(QStringLiteral("type")).toString();
        if (type == QStringLiteral("llm_request_finished")) {
            ++llmRequests;
            const bool ok = ev.value(QStringLiteral("success")).toBool();
            if (ok) {
                ++llmSucceeded;
            } else {
                ++llmFailed;
                failureNotes << QCoreApplication::translate("CGCS", "- 第 %1 轮模型请求失败（HTTP %2）")
                                    .arg(llmRequests)
                                    .arg(ev.value(QStringLiteral("httpStatus")).toInt());
            }
            totalLlmElapsedMs += ev.value(QStringLiteral("elapsedMs")).toInteger(0);
            const QJsonObject usage = ev.value(QStringLiteral("usage")).toObject();
            if (usage.value(QStringLiteral("hasUsage")).toBool()) {
                hasTokenTotals = true;
                const qint64 inTok = usage.value(QStringLiteral("inputTokens")).toInteger(-1);
                const qint64 outTok = usage.value(QStringLiteral("outputTokens")).toInteger(-1);
                const qint64 cachedTok = usage.value(QStringLiteral("cachedInputTokens")).toInteger(-1);
                const qint64 totTok = usage.value(QStringLiteral("totalTokens")).toInteger(-1);
                if (inTok >= 0) totalInputTokens += inTok;
                if (outTok >= 0) totalOutputTokens += outTok;
                if (cachedTok >= 0) totalCachedInputTokens += cachedTok;
                if (totTok >= 0) totalTokens += totTok;
                else if (inTok >= 0 && outTok >= 0) totalTokens += (inTok + outTok);
            }
        } else if (type == QStringLiteral("tool_call")) {
            ++toolCalls;
            const bool ok = ev.value(QStringLiteral("ok")).toBool();
            const qint64 ms = ev.value(QStringLiteral("elapsedMs")).toInteger(0);
            const QString toolName = ev.value(QStringLiteral("tool")).toString();
            totalToolElapsedMs += ms;
            if (ok) {
                ++toolSucceeded;
            } else {
                ++toolFailed;
                QString msg = ev.value(QStringLiteral("message")).toString().simplified();
                if (msg.size() > 80) msg = msg.left(80) + QStringLiteral("...");
                failureNotes << QCoreApplication::translate("CGCS", "- 工具 %1 失败：%2").arg(toolName, msg);
            }
            if (!toolName.isEmpty()) {
                ToolStat& s = toolStats[toolName];
                s.total += 1;
                if (ok) s.ok += 1;
                else s.failed += 1;
                s.elapsedMs += ms;
            }
        }
    }

    const qint64 totalRunMs = totalLlmElapsedMs + totalToolElapsedMs;
    const bool overallSuccess = (llmRequests > 0) && (llmFailed == 0) && (toolFailed == 0);
    const QString modelLabel = !aiStatus_.returnedModel.trimmed().isEmpty()
        ? aiStatus_.returnedModel.trimmed()
        : aiModelName();

    // 按调用次数降序排列工具
    QVector<QPair<QString, ToolStat>> sortedTools;
    sortedTools.reserve(toolStats.size());
    for (auto it = toolStats.cbegin(); it != toolStats.cend(); ++it) {
        sortedTools.push_back({it.key(), it.value()});
    }
    std::sort(sortedTools.begin(), sortedTools.end(), [](const auto& a, const auto& b) {
        if (a.second.total != b.second.total) return a.second.total > b.second.total;
        return a.first < b.first;
    });

    auto fmtSec = [](qint64 ms) {
        return QCoreApplication::translate("CGCS", "%1 秒").arg(QString::number(ms / 1000.0, 'f', 2));
    };

    QStringList lines;
    lines << QStringLiteral("=== CGCS AI 运行统计 ===");
    lines << QCoreApplication::translate("CGCS", "模型：%1").arg(modelLabel.isEmpty() ? QStringLiteral("未配置") : modelLabel);
    if (aiTraceSessionStartedAt_.isValid()) {
        lines << QCoreApplication::translate("CGCS", "开始时间：%1").arg(aiTraceSessionStartedAt_.toString(QStringLiteral("yyyy-MM-dd HH:mm:ss")));
    }
    lines << QCoreApplication::translate("CGCS", "整体状态：%1").arg(
        overallSuccess
            ? QStringLiteral("成功（无报错）")
            : QCoreApplication::translate("CGCS", "存在失败（模型请求失败 %1 次，工具失败 %2 次）").arg(llmFailed).arg(toolFailed));
    lines << QCoreApplication::translate("CGCS", "请求轮数：%1 轮（成功 %2，失败 %3）").arg(llmRequests).arg(llmSucceeded).arg(llmFailed);
    lines << QCoreApplication::translate("CGCS", "运行时间：%1（模型等待 %2，工具执行 %3）")
                 .arg(fmtSec(totalRunMs), fmtSec(totalLlmElapsedMs), fmtSec(totalToolElapsedMs));
    if (hasTokenTotals) {
        lines << QCoreApplication::translate("CGCS", "Token 消耗：总计 %1（输入 %2，缓存命中 %3，输出 %4）")
                     .arg(totalTokens)
                     .arg(totalInputTokens)
                     .arg(totalCachedInputTokens)
                     .arg(totalOutputTokens);
    } else {
        lines << QStringLiteral("Token 消耗：服务端未返回统计");
    }
    if (!aiLoadedGuidePacks_.isEmpty()) {
        lines << QCoreApplication::translate("CGCS", "已加载指南包：%1").arg(aiLoadedGuidePacks_.join(QStringLiteral(", ")));
    }
    lines << QString();
    lines << QCoreApplication::translate("CGCS", "工具调用统计（共 %1 次，成功 %2，失败 %3）：").arg(toolCalls).arg(toolSucceeded).arg(toolFailed);
    if (sortedTools.isEmpty()) {
        lines << QStringLiteral("  （无工具调用）");
    } else {
        for (const auto& item : sortedTools) {
            const ToolStat& s = item.second;
            lines << QCoreApplication::translate("CGCS", "  - %1：%2 次（成功 %3，失败 %4，耗时 %5 ms）")
                         .arg(item.first)
                         .arg(s.total)
                         .arg(s.ok)
                         .arg(s.failed)
                         .arg(s.elapsedMs);
        }
    }
    if (!failureNotes.isEmpty()) {
        lines << QString();
        lines << QStringLiteral("失败记录：");
        for (const QString& note : failureNotes) {
            lines << QStringLiteral("  ") + note;
        }
    }
    const QString reportText = lines.join(QLatin1Char('\n'));

    // 精简 JSON 版本（供导出为 .json 时使用）
    QJsonArray toolsJson;
    for (const auto& item : sortedTools) {
        toolsJson.append(QJsonObject{
            {QStringLiteral("tool"), item.first},
            {QStringLiteral("count"), item.second.total},
            {QStringLiteral("succeeded"), item.second.ok},
            {QStringLiteral("failed"), item.second.failed},
            {QStringLiteral("elapsedMs"), item.second.elapsedMs}
        });
    }
    QJsonObject compactJson{
        {QStringLiteral("model"), modelLabel},
        {QStringLiteral("startedAt"), aiTraceSessionStartedAt_.isValid()
            ? aiTraceSessionStartedAt_.toString(Qt::ISODate) : QString()},
        {QStringLiteral("exportedAt"), QDateTime::currentDateTime().toString(Qt::ISODate)},
        {QStringLiteral("success"), overallSuccess},
        {QStringLiteral("llmRequests"), llmRequests},
        {QStringLiteral("llmFailed"), llmFailed},
        {QStringLiteral("toolCalls"), toolCalls},
        {QStringLiteral("toolFailed"), toolFailed},
        {QStringLiteral("totalElapsedSec"), totalRunMs / 1000.0},
        {QStringLiteral("llmElapsedSec"), totalLlmElapsedMs / 1000.0},
        {QStringLiteral("toolElapsedSec"), totalToolElapsedMs / 1000.0},
        {QStringLiteral("tokens"), hasTokenTotals
            ? QJsonObject{
                {QStringLiteral("total"), totalTokens},
                {QStringLiteral("input"), totalInputTokens},
                {QStringLiteral("cachedInput"), totalCachedInputTokens},
                {QStringLiteral("output"), totalOutputTokens}
            }
            : QJsonObject{{QStringLiteral("available"), false}}},
        {QStringLiteral("loadedGuidePacks"), QJsonArray::fromStringList(aiLoadedGuidePacks_)},
        {QStringLiteral("tools"), toolsJson},
        {QStringLiteral("failures"), QJsonArray::fromStringList(failureNotes)}
    };

    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "AI 运行轨迹"));
    dialog.resize(gt::ui::dp(560), gt::ui::dp(420));
    auto* vbox = new QVBoxLayout(&dialog);
    auto* viewer = new QPlainTextEdit(&dialog);
    viewer->setReadOnly(true);
    viewer->setPlainText(reportText);
    vbox->addWidget(viewer, 1);

    auto* btnRow = new QHBoxLayout();
    auto* copyBtn = new QPushButton(QCoreApplication::translate("CGCS", "复制"), &dialog);
    auto* exportBtn = new QPushButton(QCoreApplication::translate("CGCS", "导出..."), &dialog);
    auto* closeBtn = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), &dialog);
    btnRow->addWidget(copyBtn);
    btnRow->addWidget(exportBtn);
    btnRow->addStretch(1);
    btnRow->addWidget(closeBtn);
    vbox->addLayout(btnRow);

    connect(copyBtn, &QPushButton::clicked, &dialog, [reportText, copyBtn]() {
        if (QClipboard* cb = QApplication::clipboard()) {
            cb->setText(reportText);
        }
        copyBtn->setText(QCoreApplication::translate("CGCS", "已复制"));
    });
    connect(exportBtn, &QPushButton::clicked, &dialog, [this, &dialog, reportText, compactJson]() {
        const QString defaultName = QStringLiteral("cgcs_ai_stats_%1.txt")
            .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd_HHmmss")));
        const QString filePath = QFileDialog::getSaveFileName(
            &dialog,
            QCoreApplication::translate("CGCS", "导出 AI 运行统计"),
            defaultName,
            QStringLiteral("文本文件 (*.txt);;Markdown 文件 (*.md);;精简 JSON (*.json);;所有文件 (*.*)"));
        if (filePath.isEmpty()) {
            return;
        }
        QFile file(filePath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
            QMessageBox::warning(&dialog, QCoreApplication::translate("CGCS", "导出失败"),
                                 QCoreApplication::translate("CGCS", "无法写入文件：%1\n%2").arg(filePath, file.errorString()));
            return;
        }
        if (filePath.endsWith(QStringLiteral(".json"), Qt::CaseInsensitive)) {
            file.write(QJsonDocument(compactJson).toJson(QJsonDocument::Indented));
        } else {
            file.write(reportText.toUtf8());
        }
        file.close();
        QMessageBox::information(&dialog, QCoreApplication::translate("CGCS", "导出成功"),
                                 QCoreApplication::translate("CGCS", "已保存到：\n%1").arg(QDir::toNativeSeparators(filePath)));
    });
    connect(closeBtn, &QPushButton::clicked, &dialog, &QDialog::accept);
    dialog.exec();
}

void MainWindow::appendAiChatMessage(const QString& speaker, const QString& message) {
    if (aiConversationEdit_ == nullptr) {
        return;
    }
    const QString normalizedSpeaker = speaker.trimmed();
    const QString trimmedMessage = message.trimmed();
    if (trimmedMessage.isEmpty()) {
        return;
    }

    {
        const bool simpleUser = normalizedSpeaker.compare(QStringLiteral("User"), Qt::CaseInsensitive) == 0
                                || normalizedSpeaker == QStringLiteral("用户");
        const bool simpleAi = normalizedSpeaker.compare(QStringLiteral("AI"), Qt::CaseInsensitive) == 0;
        const bool simpleThinking = normalizedSpeaker.compare(QStringLiteral("Thinking"), Qt::CaseInsensitive) == 0;
        // Task plan progress is shown so a long run stays readable at a glance:
        // the whole plan under a heading, later status changes as bare lines.
        const bool simplePlanProgress = normalizedSpeaker == QStringLiteral("计划进度");
        const bool simplePlan = simplePlanProgress || normalizedSpeaker == QStringLiteral("计划");
        if (simpleThinking) {
            appendAiThinkingDelta(trimmedMessage);
            return;
        }
        if (!simpleUser && !simpleAi && !simplePlan) {
            return;
        }
        closeAiReasoningStream();
        // The finished reply takes the place of its live preview.
        discardAiReplyStream();

        QString simpleSafeMessage;
        if (simplePlan) {
            simpleSafeMessage = ((simplePlanProgress ? QString() : QStringLiteral("任务计划\n")) + trimmedMessage).toHtmlEscaped();
            simpleSafeMessage.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
            simpleSafeMessage.replace(QLatin1Char('\r'), QLatin1Char('\n'));
            simpleSafeMessage.replace(QLatin1Char('\n'), QStringLiteral("<br>"));
        } else {
            // 表格、粗体、对象引用链接（点击定位并闪烁该对象）。
            simpleSafeMessage = aiChatMessageBodyHtml(trimmedMessage);
        }
        if (simpleAi) {
            // 这条回复之前 AI 改过高亮/标注/相机：附一个还原链接，回看旧回复时能回到当时的画面。
            simpleSafeMessage += captureAiViewSnapshotLinkHtml();
        }

        const QString simpleAlign = simpleUser ? QStringLiteral("right") : QStringLiteral("left");
        const QString simpleColor = simpleUser
            ? QStringLiteral("#6ba3ff")
            : (simplePlan ? QStringLiteral("#7fb0d8") : QStringLiteral("#c9d3dc"));
        const QString simpleMargin = simpleUser
            ? QStringLiteral("margin-left:28px;")
            : QStringLiteral("margin-right:8px;");
        const QString simpleHtml =
            QStringLiteral("<div style=\"text-align:%1; margin:7px 0;\">"
                           "<div style=\"display:inline-block; max-width:98%; text-align:left; %2"
                           "color:%3; font-size:12px; line-height:1.55; white-space:normal;\">%4</div>"
                           "</div>")
                .arg(simpleAlign, simpleMargin, simpleColor, simpleSafeMessage);
        aiConversationEdit_->moveCursor(QTextCursor::End);
        aiConversationEdit_->insertHtml(simpleHtml);
        aiConversationEdit_->insertHtml(QStringLiteral("<br>"));
        QTextCursor simpleCursor = aiConversationEdit_->textCursor();
        simpleCursor.movePosition(QTextCursor::End);
        aiConversationEdit_->setTextCursor(simpleCursor);
        if (simpleAi) {
            aiDisplayedThinkingText_.clear();
        }
        return;
    }

    auto splitMessageItems = [](const QString& text) {
        QString normalized = text.trimmed();
        normalized.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
        normalized.replace(QLatin1Char('\r'), QLatin1Char('\n'));
        normalized.replace(QStringLiteral("?"), QStringLiteral("?\n"));
        normalized.replace(QStringLiteral("?"), QStringLiteral("?\n"));
        normalized.replace(QStringLiteral(";"), QStringLiteral(";\n"));
        normalized.replace(QStringLiteral("?"), QStringLiteral("?\n"));
        normalized.replace(QStringLiteral("?"), QStringLiteral("?\n"));
        normalized.replace(QStringLiteral("!"), QStringLiteral("!\n"));
        normalized.replace(QStringLiteral("?"), QStringLiteral("?\n"));
        normalized.replace(QRegularExpression(QStringLiteral(R"(((\\?\",\\?\"thinking\\?\")|(\",\"thinking\")))")), QStringLiteral("\n\\1"));
        normalized.replace(QRegularExpression(QStringLiteral(R"(((\\?\",\\?\"thinking\\?\")|(\",\"thinking\")))")), QStringLiteral("\n\\1"));
        normalized.replace(QRegularExpression(QStringLiteral(R"(((\\?\",\\?\"thinking\\?\")|(\",\"thinking\")))")), QStringLiteral("\n\\1"));

        QStringList items;
        for (QString line : normalized.split(QLatin1Char('\n'))) {
            line = line.trimmed();
            if (line.isEmpty()) {
                continue;
            }
            static const QRegularExpression bulletPattern(QStringLiteral(R"(^(\s*[-*?]|\s*\d+[.)])\s*)"));
            line.remove(bulletPattern);
            if (!line.trimmed().isEmpty()) {
                items.push_back(line.trimmed());
            }
        }
        if (items.isEmpty()) {
            items.push_back(text.trimmed());
        }
        return items;
    };

    const bool isUser = normalizedSpeaker.compare(QStringLiteral("User"), Qt::CaseInsensitive) == 0
                        || normalizedSpeaker == QStringLiteral("用户");
    const bool isThinking = normalizedSpeaker.compare(QStringLiteral("Thinking"), Qt::CaseInsensitive) == 0;
    const bool isToolCall = normalizedSpeaker == QStringLiteral("工具调用");
    const bool isToolResult = normalizedSpeaker == QStringLiteral("工具结果");
    const bool isSystem = normalizedSpeaker.compare(QStringLiteral("System"), Qt::CaseInsensitive) == 0
                          || normalizedSpeaker == QStringLiteral("系统");

    QString title = normalizedSpeaker;
    QString background = QStringLiteral("#232a32");
    QString border = QStringLiteral("#2f3841");
    QString color = QStringLiteral("#c9d3dc");
    QString align = isUser ? QStringLiteral("right") : QStringLiteral("left");
    QString margin = isUser ? QStringLiteral("margin-left:28px;") : QStringLiteral("margin-right:8px;");

    if (isUser) {
        title = QStringLiteral("我");
        background = QStringLiteral("#243043");
        border = QStringLiteral("#31507e");
    } else if (isThinking) {
        title = QStringLiteral("AI助手");
        background = QStringLiteral("#2e2a1c");
        border = QStringLiteral("#6b5a2a");
        color = QStringLiteral("#d9a441");
    } else if (isToolCall) {
        title = QStringLiteral("工具调用");
        background = QStringLiteral("#262b3d");
        border = QStringLiteral("#4a5680");
    } else if (isToolResult) {
        title = QStringLiteral("工具结果");
        background = QStringLiteral("#1f2e24");
        border = QStringLiteral("#3f6b4d");
    } else if (isSystem) {
        title = QStringLiteral("系统");
        background = QStringLiteral("#232a32");
        border = QStringLiteral("#3a4550");
        color = QStringLiteral("#8a97a4");
        align = QStringLiteral("center");
        margin = QStringLiteral("margin-left:10px; margin-right:10px;");
    } else if (normalizedSpeaker.compare(QStringLiteral("AI"), Qt::CaseInsensitive) == 0) {
        title = QStringLiteral("AI助手");
        background = QStringLiteral("#232a32");
        border = QStringLiteral("#2f3841");
    }

    const QString safeTitle = title.toHtmlEscaped();
    const QStringList messageItems = splitMessageItems(trimmedMessage);
    QStringList safeMessageItems;
    safeMessageItems.reserve(messageItems.size());
    for (const QString& item : messageItems) {
        safeMessageItems.push_back(item.toHtmlEscaped());
    }
    QString safeMessage;
    if (safeMessageItems.size() <= 1) {
        safeMessage = safeMessageItems.value(0);
    } else {
        safeMessage = QStringLiteral("<div style=\"display:flex; flex-direction:column; gap:4px;\">");
        for (const QString& item : safeMessageItems) {
            safeMessage += QStringLiteral("<div>%1</div>").arg(item);
        }
        safeMessage += QStringLiteral("</div>");
    }
    const QString html =
        QStringLiteral("<div style=\"text-align:%1; margin:8px 0;\">"
                       "<div style=\"display:inline-block; max-width:96%; text-align:left; %2"
                       "background:%3; color:%4; border:1px solid %5; border-radius:10px; padding:8px 10px;\">"
                       "<div style=\"font-size:11px; font-weight:700; color:%4; margin-bottom:4px;\">%6</div>"
                       "<div style=\"font-size:12px; line-height:1.45; white-space:normal;\">%7</div>"
                       "</div></div>")
            .arg(align, margin, background, color, border, safeTitle, safeMessage);
    aiConversationEdit_->moveCursor(QTextCursor::End);
    aiConversationEdit_->insertHtml(html);
    aiConversationEdit_->insertHtml(QStringLiteral("<br>"));
    QTextCursor richCursor = aiConversationEdit_->textCursor();
    richCursor.movePosition(QTextCursor::End);
    aiConversationEdit_->setTextCursor(richCursor);
    return;

    QString block;
    if (normalizedSpeaker.compare(QStringLiteral("Thinking"), Qt::CaseInsensitive) == 0) {
        block = QCoreApplication::translate("CGCS", "\n╔════ Thinking / 思考链 ════\n%1\n╚════════════════════").arg(trimmedMessage);
    } else if (normalizedSpeaker == QStringLiteral("工具调用")) {
        block = QCoreApplication::translate("CGCS", "\n┌─ 工具结果 ──────────\n%1\n└──────────────────").arg(trimmedMessage);
    } else if (normalizedSpeaker == QStringLiteral("工具结果")) {
        block = QCoreApplication::translate("CGCS", "\n┌─ 工具结果 ──────────\n%1\n└──────────────────").arg(trimmedMessage);
    } else {
        block = QStringLiteral("\n[%1]\n%2").arg(normalizedSpeaker, trimmedMessage);
    }
    aiConversationEdit_->append(block);
    QTextCursor cursor = aiConversationEdit_->textCursor();
    cursor.movePosition(QTextCursor::End);
    aiConversationEdit_->setTextCursor(cursor);
}

void MainWindow::showAiReplyStream(const QString& text) {
    // Re-rendering the reply for every few characters would lay the whole
    // message out dozens of times a second; a short interval reads as live.
    constexpr qint64 kRenderIntervalMs = 120;
    aiReplyStreamText_ = text;
    aiReplyStreamPending_ = true;
    if (aiReplyStreamTimerArmed_) {
        return;
    }
    const qint64 wait = kRenderIntervalMs - (QDateTime::currentMSecsSinceEpoch() - aiReplyStreamRenderedMs_);
    if (wait <= 0) {
        renderAiReplyStream();
        return;
    }
    // The trailing render keeps the last characters from waiting for a next
    // chunk that may be minutes away (the model moves on to tool arguments).
    aiReplyStreamTimerArmed_ = true;
    QTimer::singleShot(wait, this, [this]() {
        aiReplyStreamTimerArmed_ = false;
        if (aiReplyStreamPending_) {
            renderAiReplyStream();
        }
    });
}

void MainWindow::renderAiReplyStream() {
    aiReplyStreamPending_ = false;
    aiReplyStreamRenderedMs_ = QDateTime::currentMSecsSinceEpoch();
    const QString text = aiReplyStreamText_.trimmed();
    // Tool instructions written as prose are never executed and never shown.
    if (aiConversationEdit_ == nullptr || text.isEmpty() || gt::ai::looksLikeBrokenToolEnvelope(text)) {
        return;
    }
    QScrollBar* scrollBar = aiConversationEdit_->verticalScrollBar();
    // Follow the reply only while the user is reading its end.
    const bool follow = scrollBar == nullptr || scrollBar->value() >= scrollBar->maximum() - gt::ui::dp(12);
    const int scrollValue = scrollBar == nullptr ? 0 : scrollBar->value();
    removeAiReplyStreamBlock();
    closeAiReasoningStream();
    QTextDocument* document = aiConversationEdit_->document();
    QTextCursor cursor(document);
    cursor.movePosition(QTextCursor::End);
    aiReplyStreamStart_ = cursor.position();
    cursor.insertHtml(QStringLiteral("<div style=\"text-align:left; margin:7px 0;\">"
                                     "<div style=\"display:inline-block; max-width:98%; text-align:left; margin-right:8px;"
                                     "color:#c9d3dc; font-size:12px; line-height:1.55; white-space:normal;\">%1</div>"
                                     "</div>")
                          .arg(aiChatMessageBodyHtml(text)));
    cursor.insertHtml(QStringLiteral("<br>"));
    aiReplyStreamEnd_ = document->characterCount();
    if (follow) {
        aiConversationEdit_->setTextCursor(cursor);
    } else {
        scrollBar->setValue(scrollValue);
    }
}

void MainWindow::removeAiReplyStreamBlock() {
    if (aiConversationEdit_ == nullptr || aiReplyStreamStart_ < 0) {
        return;
    }
    QTextDocument* document = aiConversationEdit_->document();
    // Everything is appended at the end, so the block still sits at the
    // positions recorded when it was drawn, whatever followed it.
    const int lastPosition = std::min(aiReplyStreamEnd_, document->characterCount()) - 1;
    if (lastPosition > aiReplyStreamStart_) {
        QTextCursor cursor(document);
        cursor.setPosition(aiReplyStreamStart_);
        cursor.setPosition(lastPosition, QTextCursor::KeepAnchor);
        cursor.removeSelectedText();
    }
    aiReplyStreamStart_ = -1;
    aiReplyStreamEnd_ = -1;
}

void MainWindow::discardAiReplyStream() {
    aiReplyStreamPending_ = false;
    aiReplyStreamText_.clear();
    removeAiReplyStreamBlock();
}

void MainWindow::appendAiToolStatusMessage(const QString& toolName,
                                           const QString& statusText,
                                           const QColor& accentColor,
                                           bool running) {
    Q_UNUSED(accentColor);
    if (aiConversationEdit_ == nullptr) {
        return;
    }
    QString safeStatus = statusText.trimmed().isEmpty()
                             ? QStringLiteral("正在执行...")
                             : statusText.trimmed().toHtmlEscaped();
    safeStatus.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    safeStatus.replace(QLatin1Char('\r'), QLatin1Char('\n'));
    safeStatus.replace(QLatin1Char('\n'), QStringLiteral("<br>"));

    const QString html =
        QStringLiteral("<div style=\"text-align:left; margin:4px 0;\">"
                       "<div style=\"display:inline-block; max-width:98%; text-align:left; margin-right:8px;"
                       "color:#8a97a4; font-size:12px; line-height:1.45; white-space:normal;\">%1</div>"
                       "</div>")
            .arg(safeStatus);
    closeAiReasoningStream();
    discardAiReplyStream();
    QTextDocument* document = aiConversationEdit_->document();
    QTextCursor cursor(document);
    // The outcome of a command takes the place of its "running" line, so each
    // command leaves one line in the conversation instead of two.
    if (!running && aiToolStatusStart_ >= 0 && aiToolStatusTool_ == toolName
        && aiToolStatusEnd_ == document->characterCount()) {
        cursor.setPosition(aiToolStatusStart_);
        cursor.movePosition(QTextCursor::End, QTextCursor::KeepAnchor);
        cursor.removeSelectedText();
    } else {
        cursor.movePosition(QTextCursor::End);
    }
    const int start = cursor.position();
    cursor.insertHtml(html);
    cursor.insertHtml(QStringLiteral("<br>"));
    aiConversationEdit_->setTextCursor(cursor);
    aiToolStatusStart_ = running ? start : -1;
    aiToolStatusEnd_ = running ? document->characterCount() : -1;
    aiToolStatusTool_ = running ? toolName : QString();
}

void MainWindow::appendAiReasoningStream(const QString& delta, bool startNewBlock) {
    if (aiConversationEdit_ == nullptr || delta.isEmpty()) {
        return;
    }
    QString text = delta;
    text.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    text.replace(QLatin1Char('\r'), QLatin1Char('\n'));
    QTextDocument* document = aiConversationEdit_->document();
    // Reasoning arrives a few characters per chunk: extend the current block
    // unless anything else was inserted since the previous chunk.
    const bool continuing = !startNewBlock && aiReasoningStreamEnd_ == document->characterCount();
    QTextCursor cursor(document);
    cursor.movePosition(QTextCursor::End);
    if (!continuing) {
        qsizetype first = 0;
        while (first < text.size() && text.at(first).isSpace()) ++first;
        text = text.mid(first);
        if (text.isEmpty()) {
            aiReasoningStreamEnd_ = -1;
            return;
        }
        QTextBlockFormat blockFormat;
        blockFormat.setTopMargin(7);
        blockFormat.setBottomMargin(7);
        blockFormat.setLeftMargin(0);
        blockFormat.setRightMargin(8);
        blockFormat.setAlignment(Qt::AlignLeft);
        blockFormat.setLineHeight(155, QTextBlockFormat::ProportionalHeight);
        if (cursor.block().text().isEmpty()) cursor.setBlockFormat(blockFormat);
        else cursor.insertBlock(blockFormat);
    }
    QTextCharFormat format;
    format.setForeground(QColor(0xd9, 0xa4, 0x41));
    QFont font = aiConversationEdit_->font();
    font.setPixelSize(12);
    format.setFont(font);
    cursor.insertText(text, format);
    aiReasoningStreamEnd_ = document->characterCount();
    aiConversationEdit_->setTextCursor(cursor);
}

void MainWindow::closeAiReasoningStream() {
    if (aiConversationEdit_ == nullptr) {
        return;
    }
    QTextDocument* document = aiConversationEdit_->document();
    // Start the next message on its own line after a streamed reasoning block.
    if (aiReasoningStreamEnd_ > 0 && aiReasoningStreamEnd_ == document->characterCount()) {
        QTextCursor cursor(document);
        cursor.movePosition(QTextCursor::End);
        cursor.insertBlock(QTextBlockFormat(), QTextCharFormat());
        aiConversationEdit_->setTextCursor(cursor);
    }
    aiReasoningStreamEnd_ = -1;
}

void MainWindow::appendAiThinkingDelta(const QString& message) {
    if (aiConversationEdit_ == nullptr) {
        return;
    }
    closeAiReasoningStream();
    const QString trimmed = message.trimmed().isEmpty() ? QStringLiteral("思考中...") : message.trimmed();
    QString safeMessage = trimmed.toHtmlEscaped();
    safeMessage.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    safeMessage.replace(QLatin1Char('\r'), QLatin1Char('\n'));
    safeMessage.replace(QLatin1Char('\n'), QStringLiteral("<br>"));
    const QString html =
        QStringLiteral("<div style=\"text-align:left; margin:7px 0;\">"
                       "<div style=\"display:inline-block; max-width:98%; text-align:left; margin-right:8px;"
                       "color:#d9a441; font-size:12px; line-height:1.55; white-space:normal;\">%1</div>"
                       "</div>")
            .arg(safeMessage);

    aiConversationEdit_->moveCursor(QTextCursor::End);
    aiConversationEdit_->insertHtml(html);
    aiConversationEdit_->insertHtml(QStringLiteral("<br>"));
    QTextCursor endCursor = aiConversationEdit_->textCursor();
    endCursor.movePosition(QTextCursor::End);
    aiConversationEdit_->setTextCursor(endCursor);
}

QString MainWindow::aiEndpointUrl() const {
    return aiUrlEdit_ == nullptr ? QString() : aiUrlEdit_->text().trimmed();
}

QString MainWindow::aiModelsEndpointUrl() const {
    QString endpoint = aiEndpointUrl();
    if (endpoint.endsWith(QStringLiteral("/responses"), Qt::CaseInsensitive)) {
        endpoint.chop(QStringLiteral("/responses").size());
        return endpoint + QStringLiteral("/models");
    }
    if (endpoint.endsWith(QStringLiteral("/chat/completions"), Qt::CaseInsensitive)) {
        endpoint.chop(QStringLiteral("/chat/completions").size());
        return endpoint + QStringLiteral("/models");
    }
    if (endpoint.endsWith(QLatin1Char('/'))) {
        endpoint.chop(1);
    }
    return endpoint + QStringLiteral("/models");
}

QString MainWindow::aiModelName() const {
    if (aiModelCombo_ == nullptr) {
        return QString();
    }
    const QString value = aiModelCombo_->currentText().trimmed();
    if (!value.isEmpty()) {
        return value;
    }
    const QString currentData = aiModelCombo_->currentData().toString().trimmed();
    if (!currentData.isEmpty()) {
        return currentData;
    }
    if (aiModelCombo_->count() > 0) {
        return aiModelCombo_->itemText(std::max(0, aiModelCombo_->currentIndex())).trimmed();
    }
    return QString();
}

QString MainWindow::aiApiKey() const {
    return aiApiKeyEdit_ == nullptr ? QString() : aiApiKeyEdit_->text().trimmed();
}

bool MainWindow::aiUsesChatCompletionsEndpoint() const {
    return aiEndpointUrl().endsWith(QStringLiteral("/chat/completions"), Qt::CaseInsensitive);
}

void MainWindow::loadAiConnectionSettings() {
    QSettings settings;
    settings.beginGroup(QStringLiteral("aiConnection"));
    const QString endpoint = settings.value(QStringLiteral("endpoint")).toString().trimmed();
    const QString apiKey = settings.value(QStringLiteral("apiKey")).toString();
    const QString model = settings.value(QStringLiteral("model")).toString().trimmed();
    aiNativeToolCallsEnabled_ = settings.value(QStringLiteral("nativeToolCalls"), true).toBool();
    aiShowReasoning_ = settings.value(QStringLiteral("showReasoning"), false).toBool();
    aiContextWindowTokensK_ = std::max(0, settings.value(QStringLiteral("contextWindowK"), 0).toInt());
    settings.endGroup();

    if (aiUrlEdit_ != nullptr && !endpoint.isEmpty()) {
        aiUrlEdit_->setText(endpoint);
    }
    if (aiApiKeyEdit_ != nullptr && !apiKey.isEmpty()) {
        aiApiKeyEdit_->setText(apiKey);
    }
    if (aiModelCombo_ != nullptr && !model.isEmpty()) {
        const QSignalBlocker blocker(aiModelCombo_);
        aiModelCombo_->setEnabled(true);
        aiModelCombo_->clear();
        aiModelCombo_->addItem(model);
        aiModelCombo_->setCurrentText(model);
        aiModelCombo_->setEditText(model);
    }
}

void MainWindow::saveAiConnectionSettings() const {
    if (aiUrlEdit_ == nullptr || aiApiKeyEdit_ == nullptr || aiModelCombo_ == nullptr) {
        return;
    }
    QSettings settings;
    settings.beginGroup(QStringLiteral("aiConnection"));
    settings.setValue(QStringLiteral("endpoint"), aiEndpointUrl());
    settings.setValue(QStringLiteral("apiKey"), aiApiKey());
    settings.setValue(QStringLiteral("model"), aiModelName());
    settings.setValue(QStringLiteral("nativeToolCalls"), aiNativeToolCallsEnabled_);
    settings.setValue(QStringLiteral("showReasoning"), aiShowReasoning_);
    settings.setValue(QStringLiteral("contextWindowK"), aiContextWindowTokensK_);
    settings.endGroup();
}

void MainWindow::scheduleAiAutoConnect() {
    if (aiUrlEdit_ == nullptr || aiApiKeyEdit_ == nullptr || aiModelCombo_ == nullptr) {
        return;
    }
    if (aiEndpointUrl().isEmpty() || aiApiKey().isEmpty() || aiModelName().isEmpty()) {
        return;
    }
    QTimer::singleShot(800, this, [this]() {
        if (aiEndpointUrl().isEmpty() || aiApiKey().isEmpty() || aiModelName().isEmpty()) {
            return;
        }
        if (aiStatus_.busy) return;
        updateAiConnectionStatus(QStringLiteral("自动连接"), QColor(210, 140, 0));
        sendAiRequest(QString(), true);
    });
}

void MainWindow::handleAiConnectClicked() {
    if (aiStatus_.busy) return;
    if (aiModelCombo_ != nullptr && (aiModelCombo_->count() == 0 || aiModelName().isEmpty())) {
        updateAiConnectionStatus(QStringLiteral("获取模型"), QColor(210, 140, 0));
        if (aiConnectBtn_ != nullptr) {
            aiConnectBtn_->setEnabled(false);
        }
        requestAiModelList(true);
        return;
    }
    sendAiRequest(QString(), true);
}

void MainWindow::handleAiSettingsClicked() {
    if (aiStatus_.busy) return;
    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "AI连接配置"));
    dialog.setModal(true);

    auto* rootLayout = new QVBoxLayout(&dialog);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* formLayout = new QFormLayout();
    formLayout->setHorizontalSpacing(gt::ui::dp(10));
    formLayout->setVerticalSpacing(gt::ui::dp(8));

    auto* urlEdit = new QLineEdit(&dialog);
    urlEdit->setPlaceholderText(QCoreApplication::translate("CGCS", "Responses 或 Chat Completions 地址"));
    urlEdit->setText(aiEndpointUrl());
    urlEdit->setMinimumWidth(gt::ui::dp(420));
    formLayout->addRow(QCoreApplication::translate("CGCS", "接口地址"), urlEdit);

    auto* keyEdit = new QLineEdit(&dialog);
    keyEdit->setEchoMode(QLineEdit::Password);
    keyEdit->setPlaceholderText(QStringLiteral("API key"));
    keyEdit->setText(aiApiKey());
    formLayout->addRow(QStringLiteral("API Key"), keyEdit);

    auto* nativeToolsCheck = new QCheckBox(QCoreApplication::translate("CGCS", "使用原生工具调用（推荐）"), &dialog);
    nativeToolsCheck->setObjectName(QStringLiteral("aiNativeToolCalls"));
    nativeToolsCheck->setChecked(aiNativeToolCallsEnabled_);
    nativeToolsCheck->setToolTip(QStringLiteral(
        "由服务端直接返回结构化的工具调用（OpenAI/DeepSeek 的 tools 接口），格式出错更少。\n"
        "服务不支持时会自动退回文本协议；智能导入始终使用文本协议。"));
    formLayout->addRow(QString(), nativeToolsCheck);

    auto* showReasoningCheck = new QCheckBox(QCoreApplication::translate("CGCS", "显示完整思考过程"), &dialog);
    showReasoningCheck->setObjectName(QStringLiteral("aiShowReasoning"));
    showReasoningCheck->setChecked(aiShowReasoning_);
    showReasoningCheck->setToolTip(QStringLiteral(
        "把模型（如 DeepSeek 思考模式）的完整推理过程实时写入对话区，主要用于排查问题。\n"
        "关闭时只在下方状态栏显示“模型思考中（已思考约 N 字）”。"));
    formLayout->addRow(QString(), showReasoningCheck);

    auto* contextSpin = new QSpinBox(&dialog);
    contextSpin->setObjectName(QStringLiteral("aiContextWindowK"));
    contextSpin->setRange(0, 2000);
    contextSpin->setSingleStep(8);
    contextSpin->setSuffix(QStringLiteral(" k tokens"));
    contextSpin->setSpecialValueText(QStringLiteral("自动（按模型名推断）"));
    contextSpin->setValue(aiContextWindowTokensK_);
    contextSpin->setToolTip(QStringLiteral(
        "模型的上下文长度，决定保留多少对话历史。\n"
        "自动：按模型名推断（如 deepseek 128k、gpt-4.1 1M），未知模型按 128k 处理。"));
    formLayout->addRow(QCoreApplication::translate("CGCS", "上下文长度"), contextSpin);

    rootLayout->addLayout(formLayout);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    gt::ui::finalizeDialogWindow(&dialog, this, QSize(520, 230));
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    if (aiUrlEdit_ != nullptr) {
        aiUrlEdit_->setText(urlEdit->text().trimmed());
    }
    if (aiApiKeyEdit_ != nullptr) {
        aiApiKeyEdit_->setText(keyEdit->text().trimmed());
    }
    aiNativeToolCallsEnabled_ = nativeToolsCheck->isChecked();
    aiShowReasoning_ = showReasoningCheck->isChecked();
    aiContextWindowTokensK_ = contextSpin->value();
    // A different endpoint may support different parameters and tools.
    resetAiProviderAdaptations();
    aiStatus_.lastSuccess = {}; // A changed API key also invalidates the previous test.
    aiStatus_.configure(aiEndpointUrl(), QString());
    updateAiConnectionStatus(QStringLiteral("连接"), QColor(143, 163, 183));
    if (aiModelCombo_ != nullptr) {
        aiModelCombo_->clear();
        aiModelCombo_->setCurrentIndex(-1);
        aiModelCombo_->setEditText(QString());
        aiModelCombo_->setEnabled(false);
    }
    saveAiConnectionSettings();
}

void MainWindow::handleAiSendClicked() {
    if (aiInputEdit_ == nullptr) {
        return;
    }
    if (aiStatus_.busy) {
        queueAiSteerMessage();
        return;
    }
    aiDisplayedThinkingText_.clear();
    aiLastTurnTools_.clear();
    aiLastTurnHadNonConverged_ = false;
    hideAiFollowUpActions();
    QString message = aiInputEdit_->toPlainText().trimmed();
    std::vector<gt::ai::ImageAttachment> images;
    QList<QImage> imagePreviews;
    for (const AiPendingImage& pending : aiPendingImages_) {
        images.push_back(pending.attachment);
        imagePreviews << pending.preview;
    }
    if (message.isEmpty() && images.empty()) {
        return;
    }
    // 带选项的问题：只输入序号也算选了该项（多选可写“1、3”）。
    const QStringList pendingOptions = aiAgentTask_.awaitingUser() ? aiAgentTask_.pendingOptions() : QStringList{};
    if (!pendingOptions.isEmpty()) {
        static const QRegularExpression numbersPattern(QStringLiteral("^\\d+(?:[\\s,，、]+\\d+)*$"));
        static const QRegularExpression separatorPattern(QStringLiteral("[\\s,，、]+"));
        if (numbersPattern.match(message).hasMatch()) {
            QStringList chosen;
            bool valid = true;
            for (const QString& part : message.split(separatorPattern, Qt::SkipEmptyParts)) {
                const int number = part.toInt();
                if (number < 1 || number > pendingOptions.size()) {
                    valid = false;
                    break;
                }
                if (!chosen.contains(pendingOptions[number - 1])) {
                    chosen << pendingOptions[number - 1];
                }
            }
            if (valid && (chosen.size() == 1 || aiAgentTask_.pendingMultiSelect())) {
                message = chosen.join(QStringLiteral("、"));
            }
        }
    }
    hideAiChoices();
    appendAiChatImages(imagePreviews);
    appendAiChatMessage(QStringLiteral("User"), message);
    aiInputEdit_->clear();
    aiPendingImages_.clear();
    refreshAiAttachmentPanel();
    updateAiConnectionStatus(QStringLiteral("思考中"), QColor(210, 140, 0));
    // 用户原话里的关键词决定首批指南包。没命中时不再单独发一次意图路由请求：
    // 模型需要时用 guide.load_packs 自行加载，写工具缺契约时循环内还有自动补发兜底。
    QStringList localGuidePacks = aiGuidePacksForRequest(message, {});
    if (!images.empty()) {
        const bool imageOnly = message.isEmpty();
        // 只发图不说话，最常见的意思是“照这个建”：带上建模指南，省一轮加载。
        for (const QString& pack : imageOnly ? QStringList{QStringLiteral("image_input"), QStringLiteral("modelling")}
                                             : QStringList{QStringLiteral("image_input")}) {
            if (!localGuidePacks.contains(pack)) localGuidePacks << pack;
        }
        if (imageOnly) message = QStringLiteral("（只发了图片，没有文字说明。）");
        // 被拒绝过图片的模型，再发新图时重试一次：用户可能已经换了服务端配置。
        aiImageInputUnsupported_ = false;
    }
    const bool cancelImport = message.startsWith(QStringLiteral("停止")) || message.startsWith(QStringLiteral("取消"));
    const bool resumeImport = !cancelImport && (localGuidePacks.contains(QStringLiteral("import_workflow"))
        || message.contains(QStringLiteral("继续")) || message.contains(QStringLiteral("接着"))
        || message.contains(QStringLiteral("恢复导入")));
    aiImportTask_.onUserMessage(resumeImport);
    aiStopRequested_ = false;
    aiConsecutiveToolFailureRetries_ = 0;
    recordAiTraceEvent(QStringLiteral("user_message"), QJsonObject{
        {QStringLiteral("text"), message},
        {QStringLiteral("imageCount"), static_cast<int>(images.size())},
        {QStringLiteral("routedGuidePacks"), QJsonArray::fromStringList(localGuidePacks)},
        {QStringLiteral("workspaceTab"), static_cast<int>(currentWorkspaceTab_)}
    });
    if (aiImportTask_.participates()) {
        appendAiConversationMemory(QStringLiteral("user"), message, images);
    } else {
        // Keep the native transcript valid even if a previous run ended abruptly.
        aiNativeTranscript_.answerOpenCalls(QStringLiteral("未执行：任务已中断。"));
        // Contracts named by the message go in before it: into the base guide
        // of a fresh conversation, otherwise appended at the current end.
        loadAiGuidePacks(localGuidePacks);
        appendAiConversationMemory(QStringLiteral("user"), message, images);
        aiNativeTranscript_.appendUser(message, images);
        // An answer to the AI's question, or "继续", resumes the saved goal and
        // plan with the modules the task has already used; anything else
        // starts a new task.
        if (aiAgentTask_.continuesWith(message)) {
            const bool answering = aiAgentTask_.awaitingUser();
            aiAgentTask_.resume(message, localGuidePacks);
            refreshAiPlanPanel();
            QString note = answering ? QStringLiteral("已作为对 AI 问题的回答，继续当前任务。")
                                     : QCoreApplication::translate("CGCS", "继续上一个任务：%1").arg(aiAgentTask_.goal());
            if (aiAgentTask_.hasPlan()) note += QStringLiteral("\n%1").arg(aiAgentTask_.planText());
            appendAiChatMessage(QStringLiteral("系统"), note);
            sendAiRequest(message, false, 0, 0, aiAgentTask_.guidePacks());
            return;
        }
        aiAgentTask_.begin(message, localGuidePacks);
        refreshAiPlanPanel();
    }
    sendAiRequest(message, false, 0, 0, localGuidePacks);
}
