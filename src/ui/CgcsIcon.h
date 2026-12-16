#pragma once

#include <QCursor>
#include <QIcon>
#include <QString>

namespace gt::ui {

// Returns a code-drawn CGCS line icon. Unknown keys return a null icon so
// callers can fall back to legacy resources while the icon set evolves.
QIcon cgcsIcon(const QString& key);

// Cursor shown while orbiting a 3D view (shared by every viewport so the
// navigation looks and feels the same).
QCursor cgcsRotateCursor();

} // namespace gt::ui
