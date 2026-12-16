#pragma once

#include <QDialog>
#include <QJsonObject>
#include <QStringList>
#include <memory>

namespace gt::model { class GuiModel; }

class ConstructionLoadsDialog final : public QDialog {
    Q_OBJECT
public:
    ConstructionLoadsDialog(const gt::model::GuiModel& baseline,
                            QJsonObject initialState,
                            const QStringList& selectedMembers = {},
                            QWidget* parent = nullptr);
    ~ConstructionLoadsDialog() override;
    QJsonObject loadState() const;
private:
    struct Impl;
    std::unique_ptr<Impl> d;
};
