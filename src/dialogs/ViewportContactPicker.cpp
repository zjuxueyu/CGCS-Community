#include "dialogs/ViewportContactPicker.h"
#include "dialogs/ContactFaceDialog.h"

#include "SceneViewportWidget.h"
#include "model/ContactPairPick.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QApplication>
#include <QComboBox>
#include <QEventLoop>
#include <QFrame>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPointer>
#include <QTimer>
#include <QToolButton>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace gt::ui {
namespace {
struct Hit {
    int body=0, triangle=-1;
    double depth=0.;
    bool valid() const { return body>0 && triangle>=0; }
};
struct Vertex {
    QPointF pixel;
    double depth=0.;
};
struct ProjectedBody {
    int id;
    std::vector<Vertex> vertices;
};

class Overlay final : public QWidget {
public:
    explicit Overlay(QWidget* view):QWidget(view) {
        setObjectName("viewportContactOverlay");
        setAttribute(Qt::WA_NoSystemBackground);
        setMouseTracking(true);
        setFocusPolicy(Qt::StrongFocus);
        setCursor(Qt::CrossCursor);
    }
    std::function<void(QPainter&)> paint;
    void paintEvent(QPaintEvent*) override {
        if (paint) {
            QPainter p(this);
            paint(p);
        }
    }
};

double cross(QPointF a,QPointF b) { return a.x()*b.y()-a.y()*b.x(); }

class Picker final : public QObject {
    QPointer<SceneViewportWidget> view_;
    QPointer<QWidget> window_;
    QPointer<Overlay> overlay_;
    QPointer<QWidget> oldFocus_;
    const model::GuiModel* displayed_;
    const model::GuiModel& model_;
    const QJsonObject previous_;
    QEventLoop loop_;
    QJsonObject result_;
    QFrame* bar_=nullptr;
    QLabel *step_=nullptr, *hint_=nullptr;
    QToolButton* reset_=nullptr;
    QComboBox *named_=nullptr, *mode_=nullptr;
    const bool en_=isEnglish();
    std::vector<ProjectedBody> meshes_;
    quint64 revision_=0;
    bool projected_=false, done_=false, dragging_=false, inside_=false;
    Qt::MouseButton button_=Qt::NoButton;
    QPointF cursor_, press_, last_;
    QVector3D pivot_;
    std::vector<Hit> hits_;
    int layer_=0;
    Hit first_, hover_;
    QSet<int> selected_, hovered_;

    void finish(QJsonObject value={}) {
        if (done_) return;
        done_=true;
        result_=std::move(value);
        loop_.quit();
    }
    void layout() {
        if (!view_ || !overlay_) return;
        overlay_->setGeometry(view_->rect());
        const int gap=dp(12);
        const int w=std::min(bar_->sizeHint().width(),std::max(1,view_->width()-gap*2));
        bar_->setGeometry((view_->width()-w)/2,gap,w,bar_->sizeHint().height());
        hint_->setMaximumWidth(std::max(dp(100),std::min(dp(465),view_->width()-gap*2)));
        hint_->adjustSize();
        hint_->move((view_->width()-hint_->width())/2,bar_->geometry().bottom()+dp(6));
    }
    void hint(const QString& text,bool error=false) {
        hint_->setStyleSheet(error
            ? "background:#582e25;color:#ffe3ce;border:1px solid #ef9a70;border-radius:5px;padding:4px 9px;"
            : "background:#182533;color:#dfecf6;border:1px solid #405467;border-radius:5px;padding:4px 9px;");
        hint_->setText(text);
        hint_->setVisible(!text.isEmpty());
        layout();
    }
    void status() {
        step_->setText(first_.valid()
            ? (en_ ? QString("2 / 2   Pick the other face    ·    #%1 selected") : QString("2 / 2   点选另一个面    ·    已选 #%1")).arg(first_.body)
            : (en_ ? QString("1 / 2   Pick the first face") : QString("1 / 2   点选第一个面")));
        reset_->setEnabled(first_.valid());
        overlay_->setProperty("firstBody",first_.body);
        overlay_->setProperty("firstTriangle",first_.triangle);
        hint({});
        bar_->setToolTip(en_ ? "Right drag to orbit · Middle drag to pan · Wheel to zoom · Tab for deeper faces"
                             : "右键旋转 · 中键平移 · 滚轮缩放 · Tab 穿透选面");
    }
    void buildBar() {
        bar_=new QFrame(overlay_);
        bar_->setObjectName("viewportContactBar");
        bar_->setCursor(Qt::ArrowCursor);
        bar_->setStyleSheet(
            "QFrame#viewportContactBar {background:#162537;border:1px solid #497695;border-radius:8px;}"
            "QLabel#viewportContactStep {background:transparent;color:#e5f5ff;font-weight:600;}"
            "QToolButton {color:#e0ecf5;background:#283e53;border:1px solid #425d74;padding:4px 8px;border-radius:4px;}"
            "QToolButton:hover {background:#375c7c;} QToolButton:disabled {color:#7b95ab;}");
        auto* row=new QHBoxLayout(bar_);
        row->setContentsMargins(dp(12),dp(7),dp(8),dp(7));
        row->setSpacing(dp(7));
        step_=new QLabel(bar_);
        step_->setObjectName("viewportContactStep");
        row->addWidget(step_,1);
        mode_=new QComboBox(bar_);
        mode_->setObjectName("viewportContactMode");
        configureContactModes(mode_,previous_);
        row->addWidget(mode_);
        named_=new QComboBox(bar_);
        named_->setObjectName("viewportContactFeature");
        named_->addItem(en_ ? "Named faces…" : "工作面…");
        for (const auto& body:model_.generalizedNodes()) {
            if (body.meshFaces.empty() || body.meshVertices.empty()) continue;
            meshes_.push_back({body.id,{}});
            for (const auto raw : body.meshParts) {
                const auto part=raw.toObject();
                for (const auto f:part["contactFaces"].toArray()) {
                    const auto face=f.toObject();
                    const auto ids=face["triangles"].toArray();
                    if (ids.isEmpty()) continue;
                    const auto title=QString("#%1  %2  /  %3").arg(body.id).arg(part["name"].toString(),face["name"].toString());
                    named_->addItem(title,QJsonObject{{"id",body.id},{"t",ids.at(ids.size()/2)}});
                }
            }
        }
        named_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        named_->setFixedWidth(dp(en_?135:102));
        named_->setVisible(named_->count()>1);
        row->addWidget(named_);
        connect(named_,&QComboBox::activated,this,[this](int i) {
            const auto data=named_->itemData(i).toJsonObject();
            named_->setCurrentIndex(0);
            if (i>0) choose({data["id"].toInt(), data["t"].toInt(-1)});
        });
        auto button=[&](const char* name,QString text) {
            auto* b=new QToolButton(bar_);
            b->setObjectName(name);
            b->setText(text);
            row->addWidget(b);
            return b;
        };
        reset_=button("viewportContactReset",en_?"Restart":"重选");
        connect(reset_,&QToolButton::clicked,this,[this]{reset();});
        connect(button("viewportContactCancel",en_?"Cancel  Esc":"取消  Esc"),
                &QToolButton::clicked,this,[this]{finish();});
        hint_=new QLabel(overlay_);
        hint_->setObjectName("viewportContactHint");
        hint_->setAttribute(Qt::WA_TransparentForMouseEvents);
        hint_->setWordWrap(true);
        hint_->setTextFormat(Qt::PlainText);
        hint_->setAlignment(Qt::AlignCenter);
        status();
    }

    // Use the actual main canvas projection, including its safe area, pan and current zoom.
    // Store only projected vertices; the original triangle indices are the persistent face references.
    void project() {
        const auto revision=view_->layerViewRevision();
        if (projected_ && revision==revision_) return;
        revision_=revision;
        projected_=true;
        for (auto& mesh:meshes_) {
            const auto* body=model_.findGeneralizedNode(mesh.id);
            mesh.vertices.clear();
            if (!body) continue;
            mesh.vertices.reserve(body->meshVertices.size());
            for (const auto& point:body->meshVertices) {
                Vertex v;
                v.pixel=view_->layerProjectToScreen(point,&v.depth);
                mesh.vertices.push_back(v);
            }
        }
    }
    static bool valid(const std::array<int,3>& f,const ProjectedBody& mesh) {
        return std::all_of(f.begin(),f.end(),[&](int i){return i>=0 && i<int(mesh.vertices.size());});
    }
    std::vector<Hit> hits(QPointF p) {
        project();
        std::vector<Hit> result;
        for (const auto& mesh:meshes_) {
            if (mesh.id==first_.body) continue; // Reach a mating face behind the first body.
            const auto* body=model_.findGeneralizedNode(mesh.id);
            if (!body) continue;
            for (int i=0;i<int(body->meshFaces.size());++i) {
                const auto& face=body->meshFaces[i];
                if (!valid(face,mesh)) continue;
                const auto& a=mesh.vertices[face[0]];
                const auto& b=mesh.vertices[face[1]];
                const auto& c=mesh.vertices[face[2]];
                const auto ab=b.pixel-a.pixel, ac=c.pixel-a.pixel, ap=p-a.pixel;
                const double area=cross(ab,ac);
                if (std::abs(area)<1.e-10) continue;
                const double u=cross(ap,ac)/area, v=cross(ab,ap)/area;
                if (u< -1.e-8 || v< -1.e-8 || u+v>1.+1.e-8) continue;
                result.push_back({mesh.id,i,(1.-u-v)*a.depth+u*b.depth+v*c.depth});
            }
        }
        std::stable_sort(result.begin(),result.end(),[](Hit a,Hit b){return a.depth<b.depth;});
        result.erase(std::unique(result.begin(),result.end(),[](Hit a,Hit b) {
            return a.body==b.body && std::abs(a.depth-b.depth)<1.e-8;
        }),result.end());
        return result;
    }
    QSet<int> patch(Hit hit) const {
        QSet<int> indices;
        if (const auto* body=model_.findGeneralizedNode(hit.body); body && hit.valid()) {
            for (auto i:model::contactHighlight(*body,hit.triangle)) indices.insert(i.toInt(-1));
            if (indices.isEmpty()) indices.insert(hit.triangle);
        }
        return indices;
    }
    void drawPatch(QPainter& p,Hit hit,const QSet<int>& indices,QColor color) {
        if (!hit.valid()) return;
        const auto* body=model_.findGeneralizedNode(hit.body);
        auto mesh=std::find_if(meshes_.begin(),meshes_.end(),[&](const auto& m){return m.id==hit.body;});
        if (!body || mesh==meshes_.end()) return;
        QPainterPath fill;
        fill.setFillRule(Qt::WindingFill);
        QSet<quint64> edge;
        for (int i:indices) {
            if (i<0 || i>=int(body->meshFaces.size())) continue;
            const auto& f=body->meshFaces[i];
            if (!valid(f,*mesh)) continue;
            const auto a=mesh->vertices[f[0]].pixel;
            auto b=mesh->vertices[f[1]].pixel,c=mesh->vertices[f[2]].pixel;
            if (cross(b-a,c-a)<0.) std::swap(b,c);
            fill.moveTo(a); fill.lineTo(b); fill.lineTo(c); fill.closeSubpath();
            for (int j=0;j<3;++j) {
                auto x=f[j],y=f[(j+1)%3];
                if (x>y) std::swap(x,y);
                auto key=(quint64(x)<<32)|quint32(y);
                if (!edge.remove(key)) edge.insert(key);
            }
        }
        QColor wash=color;
        wash.setAlpha(114);
        p.fillPath(fill,wash);
        p.setPen(QPen(color,dp(2),Qt::SolidLine,Qt::RoundCap));
        for (auto e:edge)
            p.drawLine(mesh->vertices[int(e>>32)].pixel,mesh->vertices[int(quint32(e))].pixel);
    }
    void paint(QPainter& p) {
        if (!view_ || done_) return;
        project();
        p.setRenderHint(QPainter::Antialiasing);
        drawPatch(p,first_,selected_,QColor("#21efcc"));
        drawPatch(p,hover_,hovered_,QColor("#ffbd50"));
        if (hover_.valid() && !dragging_) {
            const QString text=hits_.size()>1
                ? (en_?QString("#%1   ·   %2/%3   Tab"):QString("#%1   ·   %2/%3   Tab 穿透")).arg(hover_.body).arg(layer_+1).arg(int(hits_.size()))
                : QString("#%1").arg(hover_.body);
            const auto rect=p.fontMetrics().boundingRect(text);
            const int w=rect.width()+dp(18),h=rect.height()+dp(8);
            const QRect bubble(std::max(0,std::min(int(cursor_.x())+dp(16),overlay_->width()-w)),
                               std::max(0,std::min(int(cursor_.y())+dp(16),overlay_->height()-h)),w,h);
            p.setBrush(QColor(21,32,46,225)); p.setPen(QColor("#ffbd50"));
            p.drawRoundedRect(bubble,dp(4),dp(4));
            p.drawText(bubble,Qt::AlignCenter,text);
        }
    }
    void setHover(Hit h) {
        if (h.body!=hover_.body || (h.triangle!=hover_.triangle && !hovered_.contains(h.triangle)))
            hovered_=patch(h);
        if (h.valid() && hint_->isVisible() && (h.body!=hover_.body || h.triangle!=hover_.triangle)) hint({});
        hover_=h;
        overlay_->setProperty("hoverBody",h.body);
        overlay_->setProperty("hoverTriangle",h.triangle);
        overlay_->setProperty("hitCount",int(hits_.size()));
        overlay_->setProperty("hitIndex",layer_);
        overlay_->update();
    }
    void clearHover() {
        hits_.clear(); layer_=0;
        setHover({});
    }
    void moveTo(QPointF p) {
        inside_=true;
        if ((cursor_-p).manhattanLength()>dp(3)) layer_=0;
        cursor_=p;
        hits_=hits(p);
        if (layer_>=int(hits_.size())) layer_=0;
        setHover(hits_.empty() ? Hit{} : hits_[layer_]);
    }
    void reset() {
        first_={}; selected_.clear();
        clearHover(); status();
    }
    void choose(Hit h) {
        if (!h.valid()) {
            hint(en_?"Pick a face on another visible body.":"请点选刚体表面。第二个面须在另一刚体上。",true);
            return;
        }
        if (!first_.valid()) {
            first_=h;
            selected_=(h.body==hover_.body && h.triangle==hover_.triangle) ? hovered_ : patch(h);
            clearHover(); status();
            return;
        }
        QString error;
        const auto pair=model::contactFromPick(model_,first_.body,first_.triangle,h.body,h.triangle,previous_,&error,
                                               model::ContactPickMode(mode_->currentData().toInt()));
        if (!pair.isEmpty()) finish(pair);
        else hint(error.isEmpty() ? (en_?"Choose another face.":"请重新选择第二个面。") : error,true);
    }
    bool pointer(QMouseEvent* e) {
        const auto pos=e->position();
        const auto kind=e->type();
        if (kind==QEvent::MouseButtonPress || kind==QEvent::MouseButtonDblClick) {
            if (button_!=Qt::NoButton) return true;
            button_=e->button();
            press_=last_=pos;
            dragging_=false;
            moveTo(pos);
            pivot_=view_->layerUnproject(pos,hover_.valid()?hover_.depth:0.);
        } else if (kind==QEvent::MouseMove) {
            if (button_==Qt::NoButton || !e->buttons().testFlag(button_)) {
                button_=Qt::NoButton;
                dragging_=false;
                overlay_->setCursor(Qt::CrossCursor);
                moveTo(pos);
                return true;
            }
            if (!dragging_ && (pos-press_).manhattanLength()<dp(4)) return true;
            dragging_=true;
            const bool pan=button_==Qt::MiddleButton || (e->modifiers() & Qt::ShiftModifier);
            overlay_->setCursor(pan ? Qt::ClosedHandCursor : Qt::SizeAllCursor);
            const auto delta=pos-last_;
            last_=cursor_=pos;
            auto camera=view_->cameraState();
            if (pan) camera.panOffset+=delta;
            else {
                camera.yawDeg+=float(.55*delta.x());
                camera.pitchDeg=std::clamp(camera.pitchDeg+float(.40*delta.y()),-89.f,89.f);
                const QPointF before=view_->layerProjectToScreen(pivot_);
                view_->setCameraState(camera);
                camera.panOffset+=before-view_->layerProjectToScreen(pivot_);
            }
            view_->setCameraState(camera);
            clearHover();
        } else if (kind==QEvent::MouseButtonRelease && e->button()==button_) {
            const bool click=!dragging_ && (pos-press_).manhattanLength()<dp(4);
            button_=Qt::NoButton;
            dragging_=false;
            overlay_->setCursor(Qt::CrossCursor);
            moveTo(pos);
            if (click && e->button()==Qt::LeftButton) choose(hover_);
            if (click && e->button()==Qt::RightButton && first_.valid()) reset();
        }
        return true;
    }
    static bool within(QObject* o,const QObject* root) {
        for (;o;o=o->parent()) if (o==root) return true;
        return false;
    }
    bool eventFilter(QObject* o,QEvent* event) override {
        if (done_) return false;
        const auto k=event->type();
        if (!view_ || !overlay_ || !window_ || view_->displayedModel()!=displayed_) {
            finish(); return false;
        }
        if (o==view_ || o==window_ || o==overlay_) {
            if (k==QEvent::Hide || k==QEvent::Destroy) { finish(); return false; }
            if (k==QEvent::Close) {
                // End the transient edit before a second close can tear down the owning draft.
                event->ignore(); finish(); return true;
            }
            if (o==view_ && k==QEvent::Resize) layout();
        }
        if (k==QEvent::ApplicationDeactivate) { finish(); return false; }
        if (o==window_ && k==QEvent::WindowDeactivate) {
            QTimer::singleShot(0,this,[this] {
                auto* active=QApplication::activeWindow();
                if (active && active!=window_ && !within(active,bar_) && !QApplication::activePopupWidget())
                    finish();
            });
        }
        if (k==QEvent::ShortcutOverride) { event->accept(); return true; }
        if (k==QEvent::Shortcut) return true;
        if (k==QEvent::KeyPress) {
            auto* key=static_cast<QKeyEvent*>(event);
            if (key->key()==Qt::Key_Escape) { finish(); return true; }
            if (QApplication::activePopupWidget() && within(o,bar_)) return false;
            if (key->key()==Qt::Key_Backspace) reset();
            if ((key->key()==Qt::Key_Tab || key->key()==Qt::Key_Backtab) && hits_.size()>1) {
                const int n=int(hits_.size());
                layer_=(layer_+(key->key()==Qt::Key_Tab?1:-1)+n)%n;
                setHover(hits_[layer_]);
            }
            return true;
        }
        if (k==QEvent::KeyRelease) return !within(o,bar_);
        if (k==QEvent::DragEnter || k==QEvent::DragMove || k==QEvent::Drop || k==QEvent::ContextMenu) {
            event->ignore(); return true;
        }
        // Native windows dispatch mouse input to QWidget in a second pass.
        if (!o->isWidgetType()) return false;
        const bool canvas=o==overlay_ || o==view_;
        if (canvas && k==QEvent::Leave) {
            inside_=false;
            if (!dragging_) clearHover();
            return false;
        }
        if (within(o,bar_)) return false;
        if (k==QEvent::MouseButtonPress || k==QEvent::MouseButtonRelease ||
            k==QEvent::MouseButtonDblClick || k==QEvent::MouseMove) {
            if (!canvas) return true;
            auto* mouse=static_cast<QMouseEvent*>(event);
            if (button_==Qt::NoButton && bar_->geometry().contains(mouse->position().toPoint())) return true;
            mouse->accept();
            return pointer(mouse);
        }
        if (k==QEvent::Wheel) {
            if (o==view_) return false;
            if (o==overlay_) {
                auto* wheel=static_cast<QWheelEvent*>(event);
                const auto pos=wheel->position();
                QCoreApplication::sendEvent(view_,event);
                if (view_ && !done_) moveTo(pos);
            }
            return true;
        }
        return k==QEvent::TabletPress || k==QEvent::TabletMove || k==QEvent::TabletRelease ||
               k==QEvent::TouchBegin || k==QEvent::TouchUpdate || k==QEvent::TouchEnd || k==QEvent::Gesture;
    }
public:
    Picker(SceneViewportWidget* view,const model::GuiModel& model,const QJsonObject& previous)
        : view_(view),window_(view->window()),overlay_(new Overlay(view)),oldFocus_(QApplication::focusWidget()),
          displayed_(view->displayedModel()),model_(model),previous_(previous) {
        buildBar();
        overlay_->paint=[this](QPainter& p){paint(p);};
        clearHover();
        connect(view,&QObject::destroyed,this,[this]{finish();});
        connect(overlay_,&QObject::destroyed,this,[this]{finish();});
        connect(view,&SceneViewportWidget::cameraChanged,this,[this] {
            if (done_ || !overlay_) return;
            if (inside_ && button_==Qt::NoButton) moveTo(cursor_);
            else overlay_->update();
        });
    }
    QJsonObject run() {
        overlay_->show();
        overlay_->raise();
        overlay_->setFocus(Qt::OtherFocusReason);
        layout();
        qApp->installEventFilter(this);
        if (!done_) loop_.exec();
        qApp->removeEventFilter(this);
        done_=true;
        if (overlay_) {
            overlay_->hide();
            delete overlay_.data();
        }
        if (oldFocus_ && oldFocus_->isVisible()) oldFocus_->setFocus(Qt::OtherFocusReason);
        if (view_) view_->update();
        return result_;
    }
};
} // namespace

QJsonObject pickViewportContact(SceneViewportWidget* viewport,const model::GuiModel& model,
                                const QJsonObject& previous) {
    if (!viewport || !viewport->isVisible() || viewport->findChild<QWidget*>("viewportContactOverlay")) return {};
    return Picker(viewport,model,previous).run();
}
} // namespace gt::ui
