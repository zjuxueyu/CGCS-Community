#pragma once

#include <QString>
#include <functional>

namespace gt::io {

// Progress hook of the model file readers: value of maximum plus a short phase text. It is called
// on the reader's thread. A background open abandons the read by throwing LoadCancelled from it.
using LoadProgressCallback = std::function<void(int value, int maximum, const QString& message)>;

// Not a std::exception, so the readers' `catch (const std::exception&)` handlers let it through.
struct LoadCancelled {};

} // namespace gt::io
