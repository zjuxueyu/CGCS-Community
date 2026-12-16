#include "ui/AiActivityButton.h"
#include "ui/CgcsIcon.h"

#include <QApplication>
#include <QFontDatabase>
#include <QImage>
#include <QTest>
#include <algorithm>
#include <cstdlib>
#include <iostream>

static void check(bool condition, const char* message) {
    if (!condition) { std::cerr << "FAIL: " << message << '\n'; std::exit(1); }
}

class PaintCounter : public QObject {
public:
    int paints = 0;
    bool eventFilter(QObject*, QEvent* event) override {
        if (event->type() == QEvent::Paint) ++paints;
        return false;
    }
};

// Count pixels whose brightness changes substantially over a full animation cycle.
static int animatedPixels(const QList<QImage>& frames, QRect region) {
    int count = 0;
    for (int y = region.top(); y <= region.bottom(); ++y) {
        for (int x = region.left(); x <= region.right(); ++x) {
            int low = 255, high = 0;
            for (const auto& frame : frames) {
                const int value = qGray(frame.pixel(x, y));
                low = std::min(low, value); high = std::max(high, value);
            }
            if (high - low >= 60) ++count;
        }
    }
    return count;
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    app.setStyle("Fusion");
    QFontDatabase::addApplicationFont(QStringLiteral("C:/Windows/Fonts/msyh.ttc"));
    QWidget host;
    host.resize(160, 70);
    host.setStyleSheet(QStringLiteral(
        "QWidget { background:#171d24; color:#d5dde5; }"
        "QToolButton#topAiActionButton { background:transparent; border:none;"
        "border-radius:4px; padding:0px 2px; font-family:'Microsoft YaHei';"
        "font-size:12px; font-weight:600; color:#d58cff; }"
        "QToolButton#topAiActionButton:checked { color:#f2c2ff; background:rgba(172,103,255,20%); }"));
    gt::ui::AiActivityButton button(&host);
    button.setObjectName(QStringLiteral("topAiActionButton"));
    button.setText(QStringLiteral("AI"));
    button.setIcon(gt::ui::cgcsIcon(QStringLiteral("ai")));
    button.setIconSize(QSize(16, 16));
    button.setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    button.setFixedSize(50, 28);
    button.setCheckable(true);
    button.move(50, 20);
    PaintCounter counter;
    button.installEventFilter(&counter);
    host.show();
    QTest::qWait(50);
    for (bool checked : {false, true}) {
        button.setChecked(checked); // AI dock closed and open, respectively.
        QTest::qWait(20);
        const QImage idle = button.grab().toImage();
        button.setWorking(true);
        counter.paints = 0;
        QTest::qWait(180);
        check(counter.paints >= 2, "timer repaints without screenshots or mouse input");
        QList<QImage> frames;
        for (int i = 0; i < 20; ++i) {
            button.setWorking(true); // Repeated status polling must not restart the sweep.
            QTest::qWait(100);
            frames.append(button.grab().toImage());
        }
        const qreal dpr = frames.first().devicePixelRatio();
        const int textWidth = button.fontMetrics().horizontalAdvance(button.text());
        const int left = (button.width() - 16 - 4 - textWidth) / 2;
        const QRect iconRect(qRound(left*dpr), qRound(6*dpr), qRound(16*dpr), qRound(16*dpr));
        const QRect textRect(qRound((left+20)*dpr), 0, qRound(textWidth*dpr), frames.first().height());
        check(animatedPixels(frames, iconRect) >= 8, "AI icon must visibly shimmer while working");
        check(animatedPixels(frames, textRect) >= 8, "AI text must visibly shimmer while working");
        button.setWorking(false);
        QTest::qWait(50);
        check(button.grab().toImage() == idle, "completion restores the original button");
        counter.paints = 0;
        QTest::qWait(120);
        check(counter.paints == 0, "completion stops the animation timer");
        check(button.grab().toImage() == idle, "idle button stays static");
    }
    std::cout << "AI activity animation checks passed\n";
}
