#pragma once

#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFont>
#include <QLayout>
#include <QRect>
#include <QScreen>
#include <QSize>
#include <QSpinBox>
#include <QWheelEvent>
#include <QWidget>
#include <algorithm>
#include <cmath>

#include "ui/UiScale.h"
#include "ui/ChineseLocalization.h"

namespace gt::ui {

class SmartDoubleSpinBox : public QDoubleSpinBox {
public:
    explicit SmartDoubleSpinBox(QWidget* parent = nullptr)
        : QDoubleSpinBox(parent) {
        setKeyboardTracking(false);
        setFocusPolicy(Qt::StrongFocus);
        setStepType(QAbstractSpinBox::AdaptiveDecimalStepType);
    }

protected:
    QString textFromValue(double value) const override {
        if (!std::isfinite(value)) {
            return QDoubleSpinBox::textFromValue(value);
        }

        if (std::abs(value) < std::pow(10.0, -static_cast<double>(decimals())) * 0.5) {
            value = 0.0;
        }

        QString text = locale().toString(value, 'f', decimals());
        const QString decimalPoint = locale().decimalPoint();
        // Only zeros after the decimal point are redundant ("20" with 0 decimals stays "20").
        if (text.contains(decimalPoint)) {
            while (text.endsWith(QLatin1Char('0'))) {
                text.chop(1);
            }
            if (text.endsWith(decimalPoint)) {
                text.chop(1);
            }
        }
        if (text == QStringLiteral("-0")) {
            text = QStringLiteral("0");
        }
        return text;
    }

    void wheelEvent(QWheelEvent* event) override {
        if (event == nullptr) {
            return;
        }
        if (!hasFocus()) {
            event->ignore();
            return;
        }
        QDoubleSpinBox::wheelEvent(event);
    }
};

// 与 SmartDoubleSpinBox 同一套滚轮策略：未获得焦点时忽略滚轮，让事件继续冒泡给
// 外层 QScrollArea/表格。弹窗把控件放进滚动区时，默认的 Qt::WheelFocus 会让鼠标
// 划过下拉框就静默换选项（例如断索表里换掉要断的那根索），必须挡掉。
class SmartComboBox : public QComboBox {
public:
    explicit SmartComboBox(QWidget* parent = nullptr)
        : QComboBox(parent) {
        setFocusPolicy(Qt::StrongFocus);
    }

protected:
    void wheelEvent(QWheelEvent* event) override {
        if (event == nullptr) {
            return;
        }
        if (!hasFocus()) {
            event->ignore();
            return;
        }
        QComboBox::wheelEvent(event);
    }
};

// 整数版滚轮守卫，策略同 SmartDoubleSpinBox。
class SmartSpinBox : public QSpinBox {
public:
    explicit SmartSpinBox(QWidget* parent = nullptr)
        : QSpinBox(parent) {
        setKeyboardTracking(false);
        setFocusPolicy(Qt::StrongFocus);
    }

protected:
    void wheelEvent(QWheelEvent* event) override {
        if (event == nullptr) {
            return;
        }
        if (!hasFocus()) {
            event->ignore();
            return;
        }
        QSpinBox::wheelEvent(event);
    }
};

inline void placeDialogTopRight(QWidget* dialog, QWidget* anchor, int margin = 18) {
    if (dialog == nullptr) {
        return;
    }

    QWidget* anchorWindow = anchor != nullptr ? anchor->window() : nullptr;
    QRect referenceRect = anchorWindow != nullptr
                              ? anchorWindow->geometry()
                              : QApplication::primaryScreen()->availableGeometry();
    QScreen* screen = anchorWindow != nullptr && anchorWindow->screen() != nullptr
                          ? anchorWindow->screen()
                          : QApplication::primaryScreen();
    if (screen == nullptr) {
        return;
    }

    const QRect availableRect = screen->availableGeometry();
    constexpr int frameLeftMarginEstimate = 10;
    constexpr int frameTopMarginEstimate = 42;
    constexpr int frameRightMarginEstimate = 10;
    constexpr int frameBottomMarginEstimate = 12;

    const int scaledMargin = gt::ui::dp(margin);
    const int minX = availableRect.left() + scaledMargin + frameLeftMarginEstimate;
    const int maxX = availableRect.right() - dialog->width() - scaledMargin - frameRightMarginEstimate + 1;
    const int minY = availableRect.top() + scaledMargin + frameTopMarginEstimate;
    const int maxY = availableRect.bottom() - dialog->height() - scaledMargin - frameBottomMarginEstimate + 1;

    const int x = maxX < minX
                      ? minX
                      : std::clamp(referenceRect.right() - dialog->width() - scaledMargin - frameRightMarginEstimate + 1,
                                   minX,
                                   maxX);
    const int y = maxY < minY
                      ? minY
                          : std::clamp(referenceRect.top() + scaledMargin + frameTopMarginEstimate,
                                   minY,
                                   maxY);
    dialog->move(x, y);
}

inline void finalizeDialogWindow(QDialog* dialog,
                                 QWidget* anchor = nullptr,
                                 const QSize& minimumSize = QSize(),
                                 int margin = 18,
                                 bool fixedSize = true) {
    if (dialog == nullptr) {
        return;
    }

    gt::ui::UiScale::instance().applyToWidgetTree(dialog);
    gt::ui::localizeWidgetTree(dialog);

    if (dialog->layout() != nullptr) {
        dialog->layout()->setSizeConstraint(fixedSize ? QLayout::SetFixedSize
                                                      : QLayout::SetMinimumSize);
    }

    QSize targetSize = dialog->sizeHint();
    if (minimumSize.isValid()) {
        targetSize = targetSize.expandedTo(gt::ui::UiScale::instance().size(minimumSize.width(), minimumSize.height()));
    }
    targetSize += gt::ui::UiScale::instance().size(24, 18);
    if (!targetSize.isValid() || targetSize.isEmpty()) {
        targetSize = dialog->size();
    }

    QWidget* anchorWidget = anchor != nullptr ? anchor : dialog->parentWidget();
    QWidget* anchorWindow = anchorWidget != nullptr ? anchorWidget->window() : nullptr;
    QScreen* screen = anchorWindow != nullptr && anchorWindow->screen() != nullptr
                          ? anchorWindow->screen()
                          : QApplication::primaryScreen();
    if (screen != nullptr) {
        const QRect availableRect = screen->availableGeometry();
        constexpr int frameHorizontalReserve = 20;
        constexpr int frameVerticalReserve = 54;
        const int scaledMargin = gt::ui::dp(margin);
        const QSize maxClientSize(std::max(1, availableRect.width() - 2 * scaledMargin - frameHorizontalReserve),
                                  std::max(1, availableRect.height() - 2 * scaledMargin - frameVerticalReserve));
        targetSize = targetSize.boundedTo(maxClientSize);
    }

    if (targetSize.isValid() && !targetSize.isEmpty()) {
        dialog->resize(targetSize);
        if (fixedSize) {
            dialog->setFixedSize(targetSize);
        } else {
            dialog->setMinimumSize(targetSize);
        }
    }

    placeDialogTopRight(dialog, anchorWidget, margin);
}

} // namespace gt::ui
