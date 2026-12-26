#pragma once

#include <QColor>
#include <QWidget>
#include <functional>
#include <memory>

namespace gt::model {
class GuiModel;
}

namespace gt::ui {

// A view of the commanded pose, independent of the time-history solver.
class JointDrivePreview final : public QWidget {
public:
    explicit JointDrivePreview(const gt::model::GuiModel& model, QWidget* parent = nullptr);
    ~JointDrivePreview() override;
    void setFrame(const QJsonArray& drives, double seconds, int selectedJoint, const QString& selectedAxis);
    void setAccentColor(const QColor& color);
    std::function<void(int, const QString&)> onJointSelected;

protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;
    void wheelEvent(QWheelEvent*) override;

private:
    struct Scene;
    std::unique_ptr<Scene> scene_;
};
} // namespace gt::ui
