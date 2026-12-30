#pragma once

#include <QDialog>
#include <QSet>
#include <memory>

class QComboBox;
namespace gt::model { class GuiModel; }
namespace gt::ui { void populateAppearanceMaterials(QComboBox* combo); }

class AssetAppearanceDialog final : public QDialog {
public:
    explicit AssetAppearanceDialog(const gt::model::GuiModel& model, QWidget* parent = nullptr);
    ~AssetAppearanceDialog() override;
    void setSelectedIds(const QSet<int>& owners, const QSet<int>& elements, const QSet<int>& beams);
    bool changed() const;
    bool collisionChanged() const;
    bool physicsChanged() const;
    void applyTo(gt::model::GuiModel& model) const;

private:
    struct Impl;
    std::unique_ptr<Impl> d;
};
