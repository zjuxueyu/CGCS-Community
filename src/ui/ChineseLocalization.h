#pragma once

#include <QString>

class QCoreApplication;
class QTreeWidget;
class QTreeWidgetItem;
class QWidget;

namespace gt::ui {

QString zhText(const QString& text);
void installChineseLocalization(QCoreApplication& app);
void localizeWidgetTree(QWidget* root);
void localizeTreeWidget(QTreeWidget* tree);
void localizeTreeItem(QTreeWidgetItem* item);

} // namespace gt::ui
