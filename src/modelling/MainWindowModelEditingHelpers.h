#pragma once

#include <QVector3D>

namespace gt::model {
class GuiModel;
}

// MainWindow 建模编辑与其余 MainWindow 编译单元共用的小助手（原 MainWindow.cpp
// 匿名命名空间，拆分建模编辑块时提出）。
namespace gt::mainwindow_modelling {

bool isInteractiveSubnode(const gt::model::GuiModel& guiModel, int subnodeId);
QVector3D generalizedNodeCenter(const gt::model::GuiModel& guiModel, int ownerId);

} // namespace gt::mainwindow_modelling
