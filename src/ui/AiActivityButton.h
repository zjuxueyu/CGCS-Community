#pragma once

#include <QElapsedTimer>
#include <QLinearGradient>
#include <QStylePainter>
#include <QStyleOptionToolButton>
#include <QTimer>
#include <QToolButton>

namespace gt::ui {

// A single moving highlight across the icon and text, independent of dock visibility.
class AiActivityButton : public QToolButton {
public:
    explicit AiActivityButton(QWidget* parent = nullptr) : QToolButton(parent) {
        animation_.setInterval(33);
        connect(&animation_, &QTimer::timeout, this, [this]() { update(); });
    }

    void setWorking(bool working) {
        if (working_ == working) return;
        working_ = working;
        if (working) {
            clock_.restart();
            animation_.start();
        } else {
            animation_.stop();
        }
        update();
    }

protected:
    void paintEvent(QPaintEvent* event) override {
        if (!working_) {
            QToolButton::paintEvent(event);
            return;
        }
        QStyleOptionToolButton option;
        initStyleOption(&option);
        QStylePainter painter(this);
        auto background = option;
        background.text.clear();
        background.icon = QIcon();
        painter.drawComplexControl(QStyle::CC_ToolButton, background);

        const int gap = qMax(2, iconSize().width() / 4);
        const int textWidth = fontMetrics().horizontalAdvance(text());
        const int totalWidth = iconSize().width() + gap + textWidth;
        const int left = (width() - totalWidth) / 2;
        // Compose the complete foreground first. SourceIn confines the highlight
        // to its alpha mask, including the star icon (not just the tiny AI text).
        QPixmap foreground(size() * devicePixelRatioF());
        foreground.setDevicePixelRatio(devicePixelRatioF());
        foreground.fill(Qt::transparent);
        QPainter label(&foreground);
        label.setFont(font());
        icon().paint(&label, QRect(left, (height() - iconSize().height()) / 2,
                                   iconSize().width(), iconSize().height()),
                     Qt::AlignCenter, QIcon::Normal, isChecked() ? QIcon::On : QIcon::Off);
        const QRect textRect(left + iconSize().width() + gap, 0, textWidth, height());
        label.setPen(Qt::white);
        label.drawText(textRect, Qt::AlignCenter, text());
        const qreal phase = (clock_.elapsed() % 1800) / 1800.0;
        const qreal band = totalWidth * 0.55;
        const qreal center = left - band + phase * (totalWidth + 2 * band);
        QLinearGradient shimmer(center - band, 0, center + band, 0);
        // A deliberate luminance range is visible at the toolbar's 50x28 size;
        // the theme's already-bright text color barely changes when mixed with white.
        const QColor base(133, 93, 170);
        const QColor glow(255, 245, 255);
        shimmer.setColorAt(0, base);
        shimmer.setColorAt(0.25, QColor(177, 126, 218));
        shimmer.setColorAt(0.5, glow);
        shimmer.setColorAt(0.75, QColor(177, 126, 218));
        shimmer.setColorAt(1, base);
        label.setCompositionMode(QPainter::CompositionMode_SourceIn);
        label.fillRect(rect(), shimmer);
        label.end();
        painter.drawPixmap(0, 0, foreground);
    }

private:
    bool working_ = false;
    QTimer animation_;
    QElapsedTimer clock_;
};

} // namespace gt::ui
