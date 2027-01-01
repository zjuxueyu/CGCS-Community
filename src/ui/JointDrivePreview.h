#pragma once

#include <QColor>
#include <QPair>
#include <QSet>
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
    // An empty eligible set highlights the current group without taking over joint picking.
    // selected contains whole cables. Spans are (element ID, one-based segment index).
    void setCableSelection(const QSet<int>& eligible, const QSet<int>& selected,
                           const QSet<QPair<int, int>>& spans = {});
    void setHighlightedMembranes(const QSet<int>& elementIds);
    std::function<void(int, const QString&)> onJointSelected;
    std::function<void(const QSet<int>&)> onCablesPicked;

protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;
    void leaveEvent(QEvent*) override;
    void wheelEvent(QWheelEvent*) override;

private:
    struct Scene;
    std::unique_ptr<Scene> scene_;
};
} // namespace gt::ui
