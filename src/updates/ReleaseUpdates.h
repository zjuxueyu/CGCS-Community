#pragma once

class QWidget;

namespace cgcs::updates {
void checkNow(QWidget* parent);
void scheduleCheck(QWidget* mainWindow);
} // namespace cgcs::updates
