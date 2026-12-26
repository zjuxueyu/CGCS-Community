// A real desktop GL test. No external models, HDR maps or screen captures required.
#include "rendering/StudioRenderer.h"
#include <QGuiApplication>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>
#include <QOpenGLFramebufferObject>
#include <QTemporaryFile>
#include <QImage>
#include <QTextStream>
#include <cmath>
#include <stdexcept>

using namespace gt::rendering;

static void require(bool value, const char* message) {
    if (!value) throw std::runtime_error(message);
}

static int differences(const QImage& a, const QImage& b) {
    int count=0;
    for (int y=0;y<a.height();++y)
        for (int x=0;x<a.width();++x) count+=a.pixel(x,y)!=b.pixel(x,y);
    return count;
}

int main(int argc,char** argv) try {
    QGuiApplication app(argc,argv);
    QSurfaceFormat fmt;
    fmt.setRenderableType(QSurfaceFormat::OpenGL);
    fmt.setVersion(3,3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    QOpenGLContext ctx;
    ctx.setFormat(fmt);
    require(ctx.create(),"desktop GL context");
    QOffscreenSurface surface;
    surface.setFormat(ctx.format());
    surface.create();
    require(ctx.makeCurrent(&surface),"offscreen surface");
    auto* gl=ctx.extraFunctions();
    StudioMesh mesh;
    const StudioMaterial paint(QColor("#3172ea"),.3f,.28f);
    const StudioMaterial steel(QColor("#ccd0d9"),.8f,.32f);
    std::vector<QVector3D> points;
    for(int i=0;i<8;++i)
        points.emplace_back(i&1?.5f:-.5f,i&2?.5f:-.5f,i&4?1.f:0.f);
    require(mesh.roundedBox(points,.04f,paint),"box bevel");
    points[0].setY(1.f);
    require(!mesh.roundedBox(points,.04f,paint),"avoid bevel on invalid box");
    mesh.tube({-1,-.6f,0},{.8f,-.6f,1.5f},.14f,steel);
    StudioView view;
    view.center={0,0,.4f};
    view.eye=QVector3D(1,-2,1).normalized();
    view.width=4;
    view.depthRange=12;
    view.floor=true;
    view.floorZ=0;
    view.camera.ortho(-2,2,-1.5f,1.5f,0,12);
    view.camera.lookAt(view.center+view.eye*6,view.center,{0,0,1});
    StudioRenderer renderer;
    RenderSettings options;
    options.mode=RenderMode::Presentation;
    options.shadowSize=1024;
    auto render=[&](QSize size=QSize(512,384)) {
        QOpenGLFramebufferObject buffer(size,QOpenGLFramebufferObject::CombinedDepthStencil);
        require(buffer.isValid() && buffer.bind(),"render target");
        gl->glViewport(0,0,size.width(),size.height());
        gl->glDisable(GL_DEPTH_TEST);
        gl->glEnable(GL_BLEND);
        gl->glActiveTexture(GL_TEXTURE3);
        gl->glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
        const auto key=quint64(12);
        if (renderer.cached(key))
            require(renderer.draw({},view,options,key),"cached mesh");
        else
            require(renderer.draw(mesh,view,options,key),"shader, buffers and draw");
        require(renderer.cached(key) && !renderer.cached(key+1),"geometry invalidation");
        GLint current=0;
        gl->glGetIntegerv(GL_ACTIVE_TEXTURE,&current);
        require(buffer.isBound() && gl->glIsEnabled(GL_BLEND) && !gl->glIsEnabled(GL_DEPTH_TEST)
                && current==GL_TEXTURE3,"restore previous GL state");
        require(gl->glGetError()==GL_NO_ERROR,"GL error");
        auto image=buffer.toImage();
        require(!image.isNull(),"readback");
        return image;
    };
    const auto base=render();
    options.shadows=false;
    require(differences(base,render())>100,"cast shadows");
    options.shadows=true;
    options.ambientOcclusion=false;
    require(differences(base,render())>30,"ambient occlusion");
    options.ambientOcclusion=true;
    options.grid=false;
    require(differences(base,render())>1000,"ground grid");
    options.grid=true;
    options.depthOfField=true;
    options.focus=-.55;
    require(differences(base,render())>100,"depth of field");
    options.depthOfField=false;
    QTemporaryFile env;
    require(env.open(),"HDR fixture");
    env.write("#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 4 +X 8\n");
    for(int i=0;i<4;++i) env.write(QByteArray::fromHex("0202000888fe881088108882"));
    env.close();
    options.environmentFile=env.fileName();
    require(differences(base,render())>1000,"HDR environment");
    options.environmentFile.clear();
    options.transparentBackground=true;
    options.highQuality=true;
    const auto transparent=render({3840,2160});
    require(transparent.size()==QSize(3840,2160) && transparent.pixelColor(0,0).alpha()==0
            && transparent.pixelColor(1920,1080).alpha()==255,"4K alpha");
    options.transparentBackground=false;
    options.highQuality=false;
    require(differences(base,render())==0,"resize, mode switches and reset");
    QTextStream(stdout)<<"PASS GL "<<ctx.format().majorVersion()<<"."<<ctx.format().minorVersion()
        <<" shadows AO grid DOF HDR 4K alpha GL-state reset\n";
    return 0;
} catch (const std::exception& e) {
    QTextStream(stderr)<<"FAIL "<<e.what()<<"\n";
    return 1;
}
