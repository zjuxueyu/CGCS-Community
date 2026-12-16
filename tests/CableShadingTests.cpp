// Standalone OpenGL regression: exercise the production GLSL at different
// surface angles and texture footprints, without loading a project or solver.
#include <QGuiApplication>
#include <QFile>
#include <QOffscreenSurface>
#include <QOpenGLContext>
#include <QOpenGLFramebufferObject>
#include <QOpenGLShaderProgram>
#include <QOpenGLFunctions_2_1>
#include <QOpenGLVersionFunctionsFactory>
#include <QPainter>
#include <QTextStream>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace {
QByteArray fragment(const QString& path, bool gpu) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error("cannot read viewport source");
    const auto source = file.readAll();
    const int function = source.indexOf(gpu ? "void SceneViewportWidget::initializeSectionGpuShader()"
                                           : "void SceneViewportWidget::initializeSectionShader()");
    const QByteArray marker = "kFragmentShader = R\"(";
    const int declaration = source.indexOf(marker, function);
    const int start = declaration + marker.size();
    const int end = source.indexOf(")\";", start);
    if (function < 0 || declaration < 0 || end < start) throw std::runtime_error("shader source missing");
    return source.mid(start, end-start);
}
const char* vertex = R"(
    uniform vec3 uNormal;
    uniform vec4 uColor;
    uniform float uFootprint;
    uniform float uMaterial;
    uniform float uUseStress;
    uniform float uSelected;
    uniform float uStress;
    varying vec3 vNormal;
    varying vec4 vColor;
    varying vec3 vViewPosition;
    varying vec3 vCableCoord;
    varying float vUseStress;
    varying float vSelected;
    varying float vStress;
    void main() {
        gl_Position = gl_Vertex;
        vNormal = uNormal;
        vColor = uColor;
        vViewPosition = gl_Vertex.xyz;
        vCableCoord = vec3((gl_Vertex.x+1.0)*128.0*uFootprint/6.28318530718, 0.0, uMaterial);
        vUseStress = uUseStress;
        vSelected = uSelected;
        vStress = uStress;
    }
)";
std::array<double,3> chroma(QColor color) {
    const double sum = std::max(1, color.red()+color.green()+color.blue());
    return {color.red()/sum, color.green()/sum, color.blue()/sum};
}
double deviation(const QImage& image, QColor expected) {
    const auto target = chroma(expected);
    double worst = 0;
    for (int x=2;x<image.width()-2;++x) {
        const auto actual = chroma(image.pixelColor(x,image.height()/2));
        for(int c=0;c<3;++c) worst = std::max(worst,std::abs(actual[c]-target[c]));
    }
    return worst;
}
QImage render(QOpenGLShaderProgram& program, QOpenGLFunctions_2_1& gl,
              QVector3D normal, float footprint, float material,
              QColor color, bool stress=false, bool selected=false, float value=0) {
    QOpenGLFramebufferObject fbo(256,64);
    if (!fbo.isValid() || !fbo.bind() || !program.bind()) throw std::runtime_error("render setup failed");
    gl.glViewport(0,0,256,64);
    program.setUniformValue("uNormal",normal.normalized());
    program.setUniformValue("uColor",QVector4D(color.redF(),color.greenF(),color.blueF(),1));
    program.setUniformValue("uFootprint",footprint);
    program.setUniformValue("uMaterial",material);
    program.setUniformValue("uUseStress",stress?1.0f:0.0f);
    program.setUniformValue("uSelected",selected?1.0f:0.0f);
    program.setUniformValue("uStress",value);
    program.setUniformValue("uMaxAbsStress",1.0f);
    gl.glBegin(GL_QUADS);
    gl.glVertex2f(-1,-1); gl.glVertex2f(1,-1); gl.glVertex2f(1,1); gl.glVertex2f(-1,1);
    gl.glEnd(); program.release();
    const auto image = fbo.toImage();
    if (image.isNull() || gl.glGetError()!=GL_NO_ERROR) throw std::runtime_error("OpenGL render failed");
    return image;
}
void compile(QOpenGLShaderProgram& program, const QByteArray& source) {
    if (!program.addShaderFromSourceCode(QOpenGLShader::Vertex,vertex)
        || !program.addShaderFromSourceCode(QOpenGLShader::Fragment,source)
        || !program.link()) throw std::runtime_error(program.log().toStdString());
}
}
int main(int argc,char** argv) {
    QSurfaceFormat format; format.setVersion(2,1);
    format.setProfile(QSurfaceFormat::CompatibilityProfile);
    QSurfaceFormat::setDefaultFormat(format);
    QGuiApplication app(argc,argv); QTextStream out(stdout);
    try {
        const auto args=app.arguments();
        if(args.size()<3) throw std::runtime_error("usage: test SceneViewportWidget.cpp output-prefix [baseline.cpp]");
        QOffscreenSurface surface; surface.setFormat(format); surface.create();
        QOpenGLContext context; context.setFormat(format);
        if(!context.create() || !context.makeCurrent(&surface)) throw std::runtime_error("OpenGL unavailable");
        auto* gl=QOpenGLVersionFunctionsFactory::get<QOpenGLFunctions_2_1>(&context);
        if(!gl || !gl->initializeOpenGLFunctions()) throw std::runtime_error("compatibility GL unavailable");
        const std::array<QVector3D,8> normals = {QVector3D(0,0,1),{-.2f,.25f,1},{.4f,-.2f,1},
            {1,0,.1f},{-1,0,.1f},{0,1,.1f},{0,-1,.1f},{0,0,-1}};
        const std::array<float,3> footprints={.2f,1.2f,6.0f};
        int checks=0, failures=0;
        for(bool gpu:{false,true}) {
            QOpenGLShaderProgram program,baseline;
            compile(program,fragment(args[1],gpu));
            if(args.size()>3) compile(baseline,fragment(args[3],gpu));
            QImage montage(256*8,64*3,QImage::Format_RGB32); montage.fill(Qt::black);
            QPainter painter(&montage); double maxChroma=0;
            for(int row=0;row<3;++row) for(int col=0;col<8;++col) {
                const QColor gold(192,174,114); // actual material color after metalBaseColor
                auto image=render(program,*gl,normals[col],footprints[row],1,gold);
                painter.drawImage(col*256,row*64,image);
                const double error=deviation(image,gold); maxChroma=std::max(maxChroma,error);
                ++checks; if(error>.015) ++failures;
                if(args.size()>3) for(float material:{2.0f,3.0f}) {
                    const QColor base=material==2 ? QColor(246,252,251):QColor(232,222,194);
                    ++checks;
                    if(render(program,*gl,normals[col],footprints[row],material,base)
                        !=render(baseline,*gl,normals[col],footprints[row],material,base)) ++failures;
                }
                if(gpu) {
                    auto selected=render(program,*gl,normals[col],footprints[row],1,QColor(255,170,26),false,true);
                    ++checks; if(deviation(selected,QColor(255,193,36))>.015) ++failures;
                    for(const auto pair:{std::pair(-1.0f,QColor(0,0,180)),std::pair(0.0f,QColor(38,190,82)),
                                         std::pair(1.0f,QColor(220,0,0))}) {
                        auto contour=render(program,*gl,normals[col],footprints[row],1,gold,true,false,pair.first);
                        ++checks; if(deviation(contour,pair.second)>.015) ++failures;
                    }
                }
            }
            painter.end();
            if(!montage.save(args[2]+(gpu?"-gpu.png":"-legacy.png"))) throw std::runtime_error("image save failed");
            out<<(gpu?"GPU":"legacy")<<" max normalized RGB deviation="<<maxChroma<<Qt::endl;
        }
        out<<checks<<" checks, "<<failures<<" failures"<<Qt::endl;
        return failures?1:0;
    } catch(const std::exception& ex) {out<<"FAIL "<<ex.what()<<Qt::endl;return 2;}
}
