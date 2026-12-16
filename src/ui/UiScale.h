#pragma once

#include <QFont>
#include <QSize>
#include <QString>

class QScreen;
class QWidget;

namespace gt::ui {

class UiScale {
public:
    static UiScale& instance();

    void initialize(QScreen* screen = nullptr);
    void refreshForScreen(QScreen* screen);

    double autoScale() const noexcept { return autoScale_; }
    double userScale() const noexcept { return userScale_; }
    bool autoMode() const noexcept { return autoMode_; }
    double scale() const noexcept { return scale_; }
    double fontScale() const noexcept { return fontScale_; }

    int dp(double value) const;
    QSize size(double width, double height) const;
    QFont font(double pointSize, bool bold = false, const QString& family = QStringLiteral("Microsoft YaHei")) const;

    QString globalStyleSheet() const;
    void applyApplicationFont() const;
    void applyToWidgetTree(QWidget* root) const;

private:
    UiScale() = default;

    void loadUserScale();
    void recompute(QScreen* screen);

    double autoScale_ = 1.0;
    double userScale_ = 1.0;
    bool autoMode_ = true;
    double scale_ = 1.0;
    double fontScale_ = 1.0;
};

inline int dp(double value) {
    return UiScale::instance().dp(value);
}

inline QSize dps(double width, double height) {
    return UiScale::instance().size(width, height);
}

inline QFont scaledFont(double pointSize, bool bold = false, const QString& family = QStringLiteral("Microsoft YaHei")) {
    return UiScale::instance().font(pointSize, bold, family);
}

} // namespace gt::ui
