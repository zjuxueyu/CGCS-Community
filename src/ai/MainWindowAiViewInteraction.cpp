// AI 与绘图区互动的主窗口部分：绘图区右键“问 AI”插入对象引用，聊天里的 cgcs: 链接
// （点对象引用定位并闪烁、点“还原此时视图”回到那条回复时 AI 摆出的画面），以及记录
// AI 改变显示的工具调用供还原重放。视图描述与每轮上下文见 MainWindowAiViewTools.cpp。
#include "ui/UiLanguage.h"
#include <QCoreApplication>
#include "MainWindow.h"

#include "ai/AiToolHelpers.h"

#include <QAction>
#include <QDockWidget>
#include <QMenu>
#include <QPlainTextEdit>
#include <QRegularExpression>
#include <QTextCursor>
#include <QUrl>

#include <algorithm>
#include <cstddef>

namespace {

constexpr std::size_t kMaxViewReplayCalls = 80;
constexpr std::size_t kMaxViewSnapshots = 60;

// 只改变显示、可以安全重放的工具；相机类（view.fit/view.focus_items）不重放，快照直接记相机。
bool isReplayableAiViewTool(const QString& tool) {
    static const QStringList kTools = {
        QStringLiteral("view.highlight_groups"), QStringLiteral("view.highlight_items"),
        QStringLiteral("view.add_annotations"), QStringLiteral("view.annotate_values"),
        QStringLiteral("view.clear_annotations"), QStringLiteral("view.isolate_items"),
        QStringLiteral("view.show_all"), QStringLiteral("post.show_result"),
        QStringLiteral("post.annotate_result")};
    return kTools.contains(tool);
}

QString referenceKindForWord(const QString& word) {
    if (word == QStringLiteral("子节点")) return QStringLiteral("subnode");
    if (word == QStringLiteral("节点") || word == QStringLiteral("主节点") || word == QStringLiteral("广义节点")) {
        return QStringLiteral("ownerNode");
    }
    if (word == QStringLiteral("梁") || word == QStringLiteral("梁单元")) return QStringLiteral("beamElement");
    if (word == QStringLiteral("约束") || word == QStringLiteral("支座")) return QStringLiteral("constraint");
    if (word == QStringLiteral("点荷载")) return QStringLiteral("pointLoad");
    if (word == QStringLiteral("线荷载")) return QStringLiteral("lineLoad");
    if (word == QStringLiteral("面荷载")) return QStringLiteral("surfaceLoad");
    return QStringLiteral("lineElement");
}

QString referenceLinkHtml(const QString& kind, const QString& id, const QString& text) {
    return QStringLiteral("<a href=\"cgcs:item/") + kind + QLatin1Char('/') + id
           + QStringLiteral("\" style=\"color:#7fb8ff; text-decoration:none;\">") + text + QStringLiteral("</a>");
}

} // namespace

QString MainWindow::linkifyAiReferences(const QString& escapedText) {
    // “类别 #id”，后面可跟“、#13、#14”这样的同类 id 列表。
    static const QRegularExpression pattern(QStringLiteral(
        "(子节点|广义节点|主节点|节点|线单元|梁单元|单元|索|杆|膜|梁|约束|支座|点荷载|线荷载|面荷载)"
        "[ \\t]*#(\\d{1,9})((?:[ \\t]*[、，,/和及与][ \\t]*#\\d{1,9})*)"));
    static const QRegularExpression tailIdPattern(QStringLiteral("#(\\d{1,9})"));
    QString output;
    output.reserve(escapedText.size() + 64);
    qsizetype last = 0;
    QRegularExpressionMatchIterator matches = pattern.globalMatch(escapedText);
    while (matches.hasNext()) {
        const QRegularExpressionMatch match = matches.next();
        output += escapedText.mid(last, match.capturedStart() - last);
        const QString kind = referenceKindForWord(match.captured(1));
        output += referenceLinkHtml(kind, match.captured(2),
                                    escapedText.mid(match.capturedStart(), match.capturedEnd(2) - match.capturedStart()));
        const QString tail = match.captured(3);
        qsizetype tailLast = 0;
        QRegularExpressionMatchIterator tailMatches = tailIdPattern.globalMatch(tail);
        while (tailMatches.hasNext()) {
            const QRegularExpressionMatch tailMatch = tailMatches.next();
            output += tail.mid(tailLast, tailMatch.capturedStart() - tailLast);
            output += referenceLinkHtml(kind, tailMatch.captured(1), tailMatch.captured(0));
            tailLast = tailMatch.capturedEnd();
        }
        output += tail.mid(tailLast);
        last = match.capturedEnd();
    }
    output += escapedText.mid(last);
    return output;
}

void MainWindow::handleAiConversationLink(const QUrl& url) {
    if (url.scheme() != QStringLiteral("cgcs")) {
        return;
    }
    const QStringList parts = url.path().split(QLatin1Char('/'), Qt::SkipEmptyParts);
    if (parts.size() >= 3 && parts[0] == QStringLiteral("item")) {
        const int id = parts[2].toInt();
        if (id > 0) {
            focusAiReference(parts[1], {id});
        }
    } else if (parts.size() >= 2 && parts[0] == QStringLiteral("view")) {
        restoreAiViewSnapshot(parts[1].toInt());
    }
}

void MainWindow::hoverAiConversationLink(const QUrl& url) {
    static QUrl lastHoveredUrl;
    if (url == lastHoveredUrl) {
        return;
    }
    lastHoveredUrl = url;
    if (viewport_ == nullptr) {
        return;
    }
    if (url.isEmpty() || url.scheme() != QStringLiteral("cgcs")) {
        return;
    }
    const QStringList parts = url.path().split(QLatin1Char('/'), Qt::SkipEmptyParts);
    if (parts.size() < 3 || parts[0] != QStringLiteral("item")) {
        return;
    }
    const int id = parts[2].toInt();
    if (id <= 0) {
        return;
    }
    const gt::model::GuiModel* model = activeSceneModel();
    if (model == nullptr) {
        return;
    }
    QVector<int> ownerIds;
    QVector<int> lineElementIds;
    QVector<int> beamElementIds;
    const QString key = parts[1].trimmed().toLower();
    if (key == QStringLiteral("lineelement") || key == QStringLiteral("element")) {
        if (model->findElement(id) != nullptr) {
            gt::ai::appendUniqueInt(lineElementIds, id);
        } else if (model->findBeamElement(id) != nullptr) {
            gt::ai::appendUniqueInt(beamElementIds, id);
        }
    } else if (key == QStringLiteral("beamelement") || key == QStringLiteral("beam")) {
        if (model->findBeamElement(id) != nullptr) gt::ai::appendUniqueInt(beamElementIds, id);
    } else if (key == QStringLiteral("ownernode") || key == QStringLiteral("node")) {
        if (model->findGeneralizedNode(id) != nullptr) gt::ai::appendUniqueInt(ownerIds, id);
    } else if (key == QStringLiteral("subnode")) {
        gt::ai::appendUniqueInt(ownerIds, model->ownerNodeIdForSubnode(id));
    } else if (key == QStringLiteral("constraint")) {
        if (const gt::model::Constraint* c = model->findConstraint(id)) {
            for (int subnodeId : c->subnodeIds) gt::ai::appendUniqueInt(ownerIds, model->ownerNodeIdForSubnode(subnodeId));
        }
    } else if (key == QStringLiteral("pointload") || key == QStringLiteral("load")) {
        if (const gt::model::PointLoad* load = model->findLoad(id)) {
            gt::ai::appendUniqueInt(ownerIds, model->ownerNodeIdForSubnode(load->targetSubnodeId));
        }
    } else if (key == QStringLiteral("lineload")) {
        if (const gt::model::LineLoad* load = model->findLineLoad(id)) {
            if (load->targetKind == gt::model::LineLoadTargetKind::BeamElement) {
                gt::ai::appendUniqueInt(beamElementIds, load->targetElementId);
            } else {
                gt::ai::appendUniqueInt(lineElementIds, load->targetElementId);
            }
        }
    } else if (key == QStringLiteral("surfaceload")) {
        if (const gt::model::SurfaceLoad* load = model->findSurfaceLoad(id)) {
            for (int subnodeId : load->targetSubnodeIds) gt::ai::appendUniqueInt(ownerIds, model->ownerNodeIdForSubnode(subnodeId));
        }
    }
    constexpr int kHoverFlashMs = 650;
    if (!ownerIds.isEmpty()) viewport_->flashHighlightedOwnerIds(ownerIds, kHoverFlashMs);
    if (!lineElementIds.isEmpty()) viewport_->flashHighlightedElementIds(lineElementIds, kHoverFlashMs);
    if (!beamElementIds.isEmpty()) viewport_->flashHighlightedBeamElementIds(beamElementIds, kHoverFlashMs);
    if (!ownerIds.isEmpty() || !lineElementIds.isEmpty() || !beamElementIds.isEmpty()) {
        viewport_->update();
    }
}

void MainWindow::focusAiReference(const QString& kind, const QVector<int>& ids) {
    if (viewport_ == nullptr || ids.isEmpty()) {
        return;
    }
    const gt::model::GuiModel* model = activeSceneModel();
    if (model == nullptr) {
        return;
    }
    QVector<QVector3D> points;
    QVector<int> ownerIds;
    QVector<int> subnodeIds;
    QVector<int> lineElementIds;
    QVector<int> beamElementIds;
    QVector<ModelTreeModel::ItemRef> treeRefs;
    const auto addSubnode = [&](int subnodeId, bool flashOwner) {
        const gt::model::Subnode* subnode = model->findSubnode(subnodeId);
        if (subnode == nullptr) {
            return;
        }
        points.push_back(subnode->localCoord);
        if (flashOwner) {
            gt::ai::appendUniqueInt(subnodeIds, subnodeId);
            gt::ai::appendUniqueInt(ownerIds, model->ownerNodeIdForSubnode(subnodeId));
        }
    };
    const auto addLineElement = [&](int elementId) {
        const gt::model::Element* element = model->findElement(elementId);
        if (element == nullptr) {
            return;
        }
        gt::ai::appendUniqueInt(lineElementIds, elementId);
        for (int subnodeId : element->subnodeIds) {
            addSubnode(subnodeId, false);
        }
    };
    const auto addBeamElement = [&](int beamId) {
        const gt::model::BeamElement* beam = model->findBeamElement(beamId);
        if (beam == nullptr) {
            return;
        }
        gt::ai::appendUniqueInt(beamElementIds, beamId);
        addSubnode(beam->startSubnodeId, false);
        addSubnode(beam->endSubnodeId, false);
    };
    const QString key = kind.trimmed().toLower();
    for (int id : ids) {
        if (key == QStringLiteral("lineelement") || key == QStringLiteral("element")) {
            if (model->findElement(id) != nullptr) {
                addLineElement(id);
            } else if (model->findBeamElement(id) != nullptr) {
                addBeamElement(id);
            }
        } else if (key == QStringLiteral("beamelement") || key == QStringLiteral("beam")) {
            addBeamElement(id);
        } else if (key == QStringLiteral("ownernode") || key == QStringLiteral("node")) {
            if (const gt::model::GeneralizedNode* node = model->findGeneralizedNode(id)) {
                gt::ai::appendUniqueInt(ownerIds, id);
                for (const gt::model::Subnode& subnode : node->subnodes) {
                    points.push_back(subnode.localCoord);
                }
            }
        } else if (key == QStringLiteral("subnode")) {
            addSubnode(id, true);
        } else if (key == QStringLiteral("constraint")) {
            if (const gt::model::Constraint* constraint = model->findConstraint(id)) {
                treeRefs.push_back({ModelTreeModel::ItemKind::Constraint, id});
                for (int subnodeId : constraint->subnodeIds) {
                    addSubnode(subnodeId, true);
                }
            }
        } else if (key == QStringLiteral("pointload") || key == QStringLiteral("load")) {
            if (const gt::model::PointLoad* load = model->findLoad(id)) {
                treeRefs.push_back({ModelTreeModel::ItemKind::Load, id});
                addSubnode(load->targetSubnodeId, true);
            }
        } else if (key == QStringLiteral("lineload")) {
            if (const gt::model::LineLoad* load = model->findLineLoad(id)) {
                treeRefs.push_back({ModelTreeModel::ItemKind::LineLoad, id});
                if (load->targetKind == gt::model::LineLoadTargetKind::BeamElement) {
                    addBeamElement(load->targetElementId);
                } else {
                    addLineElement(load->targetElementId);
                }
            }
        } else if (key == QStringLiteral("surfaceload")) {
            if (const gt::model::SurfaceLoad* load = model->findSurfaceLoad(id)) {
                treeRefs.push_back({ModelTreeModel::ItemKind::SurfaceLoad, id});
                for (int subnodeId : load->targetSubnodeIds) {
                    addSubnode(subnodeId, true);
                }
            }
        }
    }
    if (points.isEmpty()) {
        return;
    }
    // 点击链接直接持久选中高亮（并同步右侧属性/模型树），不再闪烁一下就消失。
    if (!treeRefs.isEmpty()) {
        selectModelTreeItems(treeRefs, true, true);
    } else {
        setLargeViewportSelection(ownerIds, lineElementIds, beamElementIds, subnodeIds);
    }
    // 悬停已负责不移动相机的预览；显式点击链接时（未锁视角）直接平滑聚焦到目标对象。
    if (aiAllowCameraControl_) {
        viewport_->focusOnModelPoints(points, 0.35, 350);
    }
    viewport_->update();
}

void MainWindow::recordAiViewToolCall(const gt::ai::ToolCall& call) {
    if (call.tool == QStringLiteral("view.clear_highlights")) {
        aiViewReplayLog_.clear();
        aiViewLogChanged_ = true;
        return;
    }
    if (call.tool == QStringLiteral("view.fit") || call.tool == QStringLiteral("view.focus_items")) {
        aiViewLogChanged_ = true;
        return;
    }
    if (!isReplayableAiViewTool(call.tool)) {
        return;
    }
    aiViewReplayLog_.push_back(call);
    if (aiViewReplayLog_.size() > kMaxViewReplayCalls) {
        aiViewReplayLog_.erase(aiViewReplayLog_.begin(),
                               aiViewReplayLog_.begin()
                                   + static_cast<std::ptrdiff_t>(aiViewReplayLog_.size() - kMaxViewReplayCalls));
    }
    aiViewLogChanged_ = true;
}

QString MainWindow::captureAiViewSnapshotLinkHtml() {
    if (!aiViewLogChanged_ || viewport_ == nullptr) {
        return QString();
    }
    aiViewLogChanged_ = false;
    const int id = aiNextViewSnapshotId_++;
    aiViewSnapshots_[id] = AiViewSnapshot{aiViewReplayLog_, viewport_->cameraState()};
    while (aiViewSnapshots_.size() > kMaxViewSnapshots) {
        aiViewSnapshots_.erase(aiViewSnapshots_.begin());
    }
    return QStringLiteral("<br><a href=\"cgcs:view/%1\" style=\"color:#8fa6bd; text-decoration:none; font-size:11px;\">"
                          "↺ 还原此时视图</a>")
        .arg(id);
}

void MainWindow::restoreAiViewSnapshot(int snapshotId) {
    const auto found = aiViewSnapshots_.find(snapshotId);
    if (found == aiViewSnapshots_.end() || viewport_ == nullptr) {
        return;
    }
    const AiViewSnapshot snapshot = found->second;
    const bool isolated = std::any_of(aiViewReplayLog_.begin(), aiViewReplayLog_.end(), [](const gt::ai::ToolCall& call) {
        return call.tool == QStringLiteral("view.isolate_items");
    });
    aiToolRegistry_.execute({QStringLiteral("view.clear_highlights"), {}});
    if (isolated) {
        aiToolRegistry_.execute({QStringLiteral("view.show_all"), {}});
    }
    for (const gt::ai::ToolCall& call : snapshot.calls) {
        aiToolRegistry_.execute(call);
    }
    viewport_->setCameraState(snapshot.camera);
    viewport_->update();
    aiViewReplayLog_ = snapshot.calls;
    aiViewLogChanged_ = false;
}

void MainWindow::insertAiReference(const QString& text) {
    if (aiDock_ == nullptr) {
        buildAiDockWindow();
    }
    if (aiDock_ != nullptr && !aiDock_->isVisible()) {
        toggleAiDockWindow();
    }
    if (aiInputEdit_ == nullptr) {
        return;
    }
    QTextCursor cursor = aiInputEdit_->textCursor();
    const QString before = aiInputEdit_->toPlainText().left(cursor.position());
    QString insertion = text;
    if (!before.isEmpty() && !before.endsWith(QLatin1Char(' ')) && !before.endsWith(QLatin1Char('\n'))) {
        insertion.prepend(QLatin1Char(' '));
    }
    insertion += QLatin1Char(' ');
    cursor.insertText(insertion);
    aiInputEdit_->setTextCursor(cursor);
    aiInputEdit_->setFocus();
}

void MainWindow::handleViewportContextClick(const QPoint& globalPosition, const QPointF& localPosition) {
    if (viewport_ == nullptr || currentWorkspaceTab_ == GeometryTab) {
        return;
    }
    const gt::model::GuiModel* model = activeSceneModel();
    if (model == nullptr) {
        return;
    }
    const SceneViewportWidget::ViewportHit hit = viewport_->hitTestAt(localPosition);
    QMenu menu(this);
    if (!hit.kind.isEmpty()) {
        const QString label = gt::ai::referenceLabel(*model, hit.kind, hit.id);
        QAction* action = menu.addAction(QCoreApplication::translate("CGCS", "问 AI：%1").arg(label));
        action->setObjectName(QStringLiteral("askAiAboutItem"));
        connect(action, &QAction::triggered, this, [this, label, hit]() {
            insertAiReference(QStringLiteral("「%1」").arg(label));
            focusAiReference(hit.kind, {hit.id});
        });
    }

    QStringList selectionParts;
    const QVector<int> lineIds = aiSelectedLineElementIds();
    const QVector<int> beamIds = aiSelectedBeamElementIds();
    int ownerCount = 0;
    int constraintCount = 0;
    int loadCount = 0;
    for (const ModelTreeModel::ItemRef& itemRef : currentSelectedItemRefs()) {
        switch (itemRef.kind) {
        case ModelTreeModel::ItemKind::GeneralizedNode:
            ++ownerCount;
            break;
        case ModelTreeModel::ItemKind::Constraint:
            ++constraintCount;
            break;
        case ModelTreeModel::ItemKind::Load:
        case ModelTreeModel::ItemKind::LineLoad:
        case ModelTreeModel::ItemKind::SurfaceLoad:
        case ModelTreeModel::ItemKind::TemperatureLoad:
        case ModelTreeModel::ItemKind::InflationLoad:
            ++loadCount;
            break;
        default:
            break;
        }
    }
    if (ownerCount == 0 && lineIds.isEmpty() && beamIds.isEmpty()) {
        ownerCount = selectedOwnerNodeIds().size();
    }
    if (!lineIds.isEmpty()) selectionParts << QCoreApplication::translate("CGCS", "线单元 %1 根").arg(lineIds.size());
    if (!beamIds.isEmpty()) selectionParts << QCoreApplication::translate("CGCS", "梁 %1 根").arg(beamIds.size());
    if (ownerCount > 0) selectionParts << QCoreApplication::translate("CGCS", "节点 %1 个").arg(ownerCount);
    if (constraintCount > 0) selectionParts << QCoreApplication::translate("CGCS", "约束 %1 个").arg(constraintCount);
    if (loadCount > 0) selectionParts << QCoreApplication::translate("CGCS", "荷载 %1 个").arg(loadCount);
    if (!selectionParts.isEmpty()) {
        const QString summary = selectionParts.join(gt::ui::isEnglish() ? QStringLiteral(", ") : QStringLiteral("、"));
        QAction* action = menu.addAction(QCoreApplication::translate("CGCS", "问 AI：当前选择（%1）").arg(summary));
        action->setObjectName(QStringLiteral("askAiAboutSelection"));
        connect(action, &QAction::triggered, this, [this, summary]() {
            insertAiReference(QCoreApplication::translate("CGCS", "「当前选择：%1」").arg(summary));
        });
    }
    QAction* viewAction = menu.addAction(QCoreApplication::translate("CGCS", "问 AI：当前视图"));
    viewAction->setObjectName(QStringLiteral("askAiAboutView"));
    connect(viewAction, &QAction::triggered, this, [this]() { insertAiReference(QCoreApplication::translate("CGCS", "「当前视图」")); });
    menu.exec(globalPosition);
}
