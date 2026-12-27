#pragma once
#include "model/GuiModel.h"

namespace gt::model {
// An absent key inherits legacy task settings. An empty profileContacts array
// is an intentional removal, even if older tasks still contain those contacts.
inline const QJsonObject& modelContactOptions(const GuiModel& model) noexcept {
    return model.modelContactOptions();
}
bool setModelContactOptions(GuiModel& model, const QJsonObject& options, QString* error = nullptr,
                            bool preserveStrain = true);
} // namespace gt::model
