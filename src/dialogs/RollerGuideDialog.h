#pragma once
class QWidget;
namespace gt::io {struct ProjectWorkspace;}
namespace gt::ui {
bool createRollerGuide(QWidget* owner,io::ProjectWorkspace& workspace);
}
