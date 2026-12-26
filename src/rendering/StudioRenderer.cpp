#include "rendering/StudioRenderer.h"

#include <QFile>
#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>
#include <QOpenGLShaderProgram>
#include <QPointer>
#include <QVector2D>
#include <QtMath>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace gt::rendering {
using V = QVector3D;
using Program = QOpenGLShaderProgram;
using GL = QOpenGLExtraFunctions;

StudioMaterial::StudioMaterial(const QColor& fallback, float m, float r, const AssetAppearance& a)
    : metal(m), rough(r) {
    QColor color = fallback;
    if (a.material == "steel") { color=QColor("#b6c4d5"); metal=.88f; rough=.29f; }
    else if (a.material == "aluminum") { color=QColor("#d0dae6"); metal=.77f; rough=.37f; }
    else if (a.material == "plastic") { color=QColor("#4588dd"); metal=.02f; rough=.41f; }
    else if (a.material == "rubber") { color=QColor("#374352"); metal=.0f; rough=.83f; }
    else if (a.material == "cable") { color=QColor("#38dfcd"); metal=.18f; rough=.42f; }
    else if (a.material == "paint") { color=QColor("#256ad5"); metal=.29f; rough=.3f; }
    if (a.color.isValid()) color=a.color;
    if (a.metalness>=0) metal=float(a.metalness);
    if (a.roughness>=0) rough=float(a.roughness);
    base=V(color.redF(),color.greenF(),color.blueF());
}

void StudioMesh::triangle(const V& a, const V& b, const V& c, const V& na, const V& nb, const V& nc, StudioMaterial surface) {
    const unsigned start=unsigned(vertices.size());
    vertices.insert(vertices.end(),{{a,na,surface},{b,nb,surface},{c,nc,surface}});
    indices.insert(indices.end(),{start,start+1,start+2});
}

void StudioMesh::tube(V a, V b,float diameter,StudioMaterial material) {
    V d=(b-a).normalized();
    if (d.isNull() || !(diameter>0)) return;
    V u=V::crossProduct(d,std::abs(d.z())>.8f ? V(0,1,0) : V(0,0,1)).normalized();
    V v=V::crossProduct(d,u);
    constexpr unsigned count=12;
    unsigned start=unsigned(vertices.size());
    for (unsigned i=0;i<count;++i) {
        const float theta=6.2831853f*i/count;
        const V n=u*std::cos(theta)+v*std::sin(theta),offset=n*(.5f*diameter);
        vertices.push_back({a+offset,n,material});
        vertices.push_back({b+offset,n,material});
        const unsigned j=start+2*i,k=start+2*((i+1)%count);
        indices.insert(indices.end(),{j,k,k+1,j,k+1,j+1});
    }
    for (unsigned i=1;i+1<count;++i) {
        const unsigned j=start+2*i;
        indices.insert(indices.end(),{start,j+2,j,start+1,j+1,j+3});
    }
}

// Recognize a cuboid independent of vertex order and pose. The bevel lives in the
// draw buffer only. Neither picking nor the contact hull uses these new vertices.
bool StudioMesh::roundedBox(const std::vector<V>& p,float fraction,StudioMaterial material) {
    if (p.size()!=8 || !(fraction>0)) return false;
    V axis[3]; V center;
    for (const V& v:p) center+=v/8;
    float size[3]{};
    std::array<int,7> order{1,2,3,4,5,6,7};
    std::sort(order.begin(),order.end(),[&](int i,int j){return (p[i]-p[0]).lengthSquared()<(p[j]-p[0]).lengthSquared();});
    int count=0;
    for (int i:order) {
        V d=p[i]-p[0]; const float len=d.length();
        if (!(len>1.e-8f)) return false;
        d/=len;
        bool ortho=true;
        for (int j=0;j<count;++j) if (std::abs(V::dotProduct(axis[j],d))>1.e-4f) ortho=false;
        if (ortho) {size[count]=len*.5f; axis[count++]=d;}
        if (count==3) break;
    }
    if (count!=3) return false;
    for (const V& v:p) for (int k=0;k<3;++k)
        if (std::abs(std::abs(V::dotProduct(v-center,axis[k]))-size[k])>size[k]*2.e-4f) return false;
    const float r=std::min({size[0],size[1],size[2]})*std::min(.16f,2*fraction);
    for (int k=0;k<3;++k) for(float sign:{-1.f,1.f}) {
        const int a=(k+1)%3,b=(k+2)%3;
        const unsigned start=unsigned(vertices.size());
        const auto at=[](float half,int i,float radius) {
            return i<4 ? -half+i*radius/3 : half-(7-i)*radius/3;
        };
        for (int y=0;y<8;++y) for(int x=0;x<8;++x) {
            const float u=at(size[a],x,r), v=at(size[b],y,r);
            const float su=std::clamp(u,r-size[a],size[a]-r),sv=std::clamp(v,r-size[b],size[b]-r);
            const V n=(axis[k]*sign+axis[a]*((u-su)/r)+axis[b]*((v-sv)/r)).normalized();
            vertices.push_back({center+axis[k]*(sign*(size[k]-r))+axis[a]*su+axis[b]*sv+n*r,n,material});
            if (x&&y) {
                unsigned j=start+8*y+x;
                indices.insert(indices.end(),{j-9,j-8,j,j-9,j,j-1});
            }
        }
    }
    return true;
}

namespace {
constexpr auto meshVs=R"(#version 330 core
layout(location=0) in vec3 pos;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 base;
layout(location=3) in vec2 finish;
uniform mat4 camera;
out vec3 P,N,B;
out vec2 M;
void main(){ P=pos; N=normal; B=base; M=finish; gl_Position=camera*vec4(pos,1.); }
)";
constexpr auto quadVs=R"(#version 330 core
out vec2 uv;
void main(){
    uv=vec2((gl_VertexID<<1)&2,gl_VertexID&2);
    gl_Position=vec4(uv*2.-1.,0.,1.);
}
)";
constexpr auto shadowFs=R"(#version 330 core
void main(){}
)";
constexpr auto shadowVs=R"(#version 330 core
layout(location=0) in vec3 pos;
uniform mat4 light;
void main(){ gl_Position=light*vec4(pos,1.); }
)";
constexpr auto lightCode=R"(
uniform mat4 light;
uniform vec3 eye,sun;
uniform sampler2DShadow shadowMap;
uniform sampler2D environmentMap;
uniform bool hdr, fine;
uniform float strength,brightness,ambient,ev,envMips;
layout(location=0) out vec4 fragment;
float visibility(vec3 p,float slope) {
    if(strength<=0.)return 1.;
    vec3 q=(light*vec4(p,1.)).xyz*.5+.5;
    if(any(lessThan(q,vec3(.002)))||any(greaterThan(q,vec3(.998))))return 1.;
    vec2 dx=1./vec2(textureSize(shadowMap,0));
    q.z-=dx.x*(.3+1.15*(1.-slope));
    int radius=fine?2:1;
    float v=0.;
    for(int i=-radius;i<=radius;i++) for(int j=-radius;j<=radius;j++)
        v+=texture(shadowMap,vec3(q.xy+vec2(i,j)*dx*1.15,q.z));
    return mix(1.,v/float((radius*2+1)*(radius*2+1)),strength);
}
vec3 tone(vec3 linear){
    vec3 x=max(linear*exp2(ev),vec3(0.));
    vec3 over=max(x-.66,vec3(0.));
    return pow(min(x,vec3(.66))+.34*over/(over+.34),vec3(1./2.2));
}
vec3 environment(vec3 d,float rough) {
    if(hdr) {
        vec2 t=vec2(.5+atan(d.y,d.x)/6.2831853,.5-asin(clamp(d.z,-1.,1.))/3.14159265);
        return textureLod(environmentMap,t,rough*envMips).rgb;
    }
    vec3 sky=mix(vec3(.17,.19,.22),vec3(.82,.93,1.04),smoothstep(-.50,.8,d.z));
    float strip=abs(d.z-.29+.12*d.x);
    return sky+vec3(1.65,1.75,1.90)*exp(-strip*strip/(.003+.1*rough*rough))*(1.-rough);
}
)";
constexpr auto meshFs=R"(
in vec3 P,N,B;
in vec2 M;
void main(){
    vec3 n=normalize(N);
    if(dot(n,eye)<0.) n=-n;
    float metal=clamp(M.x,0.,1.), rough=clamp(M.y,.14,1.);
    vec3 base=pow(clamp(B,0.,1.),vec3(2.2));
    vec3 H=normalize(eye+sun);
    float nl=max(0.,dot(n,sun)), nv=max(.001,dot(n,eye));
    float nh=max(0.,dot(n,H)),vh=max(0.,dot(eye,H));
    float a=rough*rough,a2=a*a, k=(rough+1.)*(rough+1.)*.125;
    float d=nh*nh*(a2-1.)+1.;
    float D=a2/(3.14159265*d*d);
    float G=nv*nl/((nv*(1.-k)+k)*(nl*(1.-k)+k));
    vec3 f0=mix(vec3(.04),base,metal);
    vec3 F=f0+(1.-f0)*pow(1.-vh,5.);
    vec3 brdf=(1.-F)*(1.-metal)*base/3.14159265 + D*G*F/max(4.*nv*nl,.0001);
    vec3 direct=vec3(1.,.96,.91)*brightness*2.55*nl*brdf*visibility(P,nl);
    vec3 refl=reflect(-eye,n);
    vec3 envF=f0+(max(vec3(1.-rough),f0)-f0)*pow(1.-nv,5.);
    vec3 indirect=environment(n,.90)*base*(1.-metal)*.78+
                  environment(refl,rough)*envF*(1.-.38*rough);
    fragment=vec4(tone(direct+ambient*indirect),1.);
}
)";
constexpr auto floorFs=R"(
in vec2 uv;
uniform vec3 background,floorBase;
uniform bool ground,gradient,grid;
uniform mat4 invView,camera;
uniform float floorZ,gridStep;
float lines(vec2 pos){
    vec2 fw=max(fwidth(pos),vec2(1.e-6));
    vec2 a=abs(fract(pos-.5)-.5)/fw;
    return (1.-smoothstep(0.,1.,min(a.x,a.y)))*(1.-smoothstep(.18,.55,max(fw.x,fw.y)));
}
void main(){
    vec3 bg=background*(gradient?mix(.77,1.28,uv.y):1.);
    vec3 q=(invView*vec4(2.*uv-1.,0.,1.)).xyz;
    float t=(floorZ-q.z)/max(eye.z,.00001);
    vec3 p=q+eye*t;
    float fade=exp(-.95*dot(uv-.5,uv-.5));
    float l1=lines(p.xy/gridStep);
    float l2=lines(p.xy/(gridStep*5.));
    gl_FragDepth=1.;
    if(ground && eye.z>.025){
        vec3 floorColor=pow(floorBase,vec3(2.2))*(.72*ambient+.28*brightness);
        if(grid)floorColor+=vec3(.024,.036,.049)*(l1*.50+l2*.58);
        gl_FragDepth=clamp((camera*vec4(p,1.)).z*.5+.5,.002,.999);
        float vis=visibility(p,max(0.,sun.z));
        vec3 col=tone(floorColor*vis);
        bg=mix(bg,col,(gradient?fade:1.)*smoothstep(.025,.16,eye.z));
    }
    fragment=vec4(bg,1.);
}
)";
constexpr auto postFs=R"(#version 330 core
in vec2 uv;
uniform sampler2D imageMap, zMap;
uniform mat4 inverseCamera;
uniform float occlusion,focus,blur,depthScale;
uniform bool fine;
layout(location=0) out vec4 outColor;
vec3 worldAt(vec2 p,float depth){
    return (inverseCamera*vec4(vec3(p,depth)*2.-1.,1.)).xyz;
}
void main(){
    vec2 px=1./vec2(textureSize(zMap,0));
    float z=texture(zMap,uv).r;
    vec4 col=texture(imageMap,uv);
    float coc=blur*smoothstep(.015,.18,abs((.5-z)*depthScale-focus));
    vec3 p=worldAt(uv,z);
    vec3 n=normalize(cross(dFdx(p),dFdy(p)));
    float acc=0.;
    float weight=1.;
    int samples=fine?24:12;
    // Ignore the far and near depth clamps of the infinite plane. They are not physical edges.
    bool ao=occlusion>0. && z>.0021 && z<.9989;
    if(ao || coc>.25){
        float radius=min(58.,.026/px.x);
        float angle=6.2831853*fract(52.982*fract(dot(gl_FragCoord.xy,vec2(.06711056,.00583715))));
        for(int i=0;i<samples;i++){
            float r=sqrt((float(i)+.35)/float(samples));
            vec2 ray=vec2(cos(angle),sin(angle))*r*px;
            angle+=2.399963;
            if(ao){
                vec2 t=uv+ray*radius;
                float d=texture(zMap,t).r;
                vec3 b=worldAt(t,d)-p;
                float dist=max(1.e-8,length(b));
                vec3 viewRay=worldAt(uv+vec2(radius*px.x,0.),z)-p;
                float range=max(length(viewRay),1.e-7);
                float horizon=dot(n,b)/dist;
                if(d>.0021 && d<.9989 && all(greaterThan(t,vec2(0.))) && all(lessThan(t,vec2(1.))))
                    acc+=max(horizon-.065,0.)*(1.-smoothstep(.25,1.65,dist/range));
            }
            if(coc>.25){
                vec2 t=uv+ray*coc;
                float d=texture(zMap,t).r;
                float w=mix(1.,.08,smoothstep(.0,.06,(z-d)*depthScale));
                col+=texture(imageMap,t)*w;
                weight+=w;
            }
        }
    }
    col.rgb*=1.-occlusion*min(.68,acc*2.85/float(samples));
    outColor=col/weight;
    gl_FragDepth=z;
}
)";

// RGBE run lengths are channel-local. Reject malformed or unbounded inputs
// before allocating the floating point texture.
bool readEnvironment(const QString& name, int& w,int& h,std::vector<float>& pixels) {
    QFile file(name);
    if(!file.open(QIODevice::ReadOnly) || file.size()>256ll*1024*1024)return false;
    const QByteArray header=file.readLine(100).trimmed();
    if(header!="#?RADIANCE" && header!="#?RGBE") return false;
    bool format=false;
    for(int i=0;i<128;++i) {
        const auto s=file.readLine(1024).trimmed();
        if(s.isEmpty())break;
        if(s=="FORMAT=32-bit_rle_rgbe")format=true;
    }
    const auto spec=file.readLine(128).simplified().split(' ');
    if(!format||spec.size()!=4 || spec[0]!="-Y" || spec[2]!="+X")return false;
    h=spec[1].toInt();w=spec[3].toInt();
    if(w<1||h<1||w>8192||h>4096||qint64(w)*h>16777216)return false;
    pixels.resize(size_t(w)*h*3);
    std::vector<unsigned char> scan(4*w);
    for (int y=0;y<h;++y){
        unsigned char first[4];
        if(file.read(reinterpret_cast<char*>(first),4)!=4)return false;
        if(w>=8 && first[0]==2 && first[1]==2 && first[2]<128){
            if(256*first[2]+first[3]!=w)return false;
            for (int c=0;c<4;++c) for(int x=0;x<w;){
                char flag;
                if(!file.getChar(&flag))return false;
                int n=static_cast<unsigned char>(flag);
                const bool repeat=n>128;
                if(repeat)n-=128;
                if(!n||x+n>w)return false;
                char ch=0;
                for(int j=0;j<n;++j){
                    if((j==0||!repeat)&&!file.getChar(&ch))return false;
                    scan[4*x+c]=static_cast<unsigned char>(ch);
                    ++x;
                }
            }
        } else {
            std::copy_n(first,4,scan.begin());
            if(file.read(reinterpret_cast<char*>(scan.data()+4),4*w-4)!=4*w-4)return false;
        }
        for(int x=0;x<w;++x) {
            const int e=scan[4*x+3];
            const float scale=e?std::ldexp(1.f,e-136):0.f;
            for(int j=0;j<3;++j)pixels[3*(size_t(y)*w+x)+j]=std::min(65504.f,scale*scan[4*x+j]);
        }
    }
    return true;
}

struct Restore {
    GL* f;
    GLint draw,read,viewport[4],texture,program,depthFunc,array,vao,buffer,bound[2];
    GLboolean depth,blend,cull,scissor,mask;
    GLfloat clear[4];
    explicit Restore(GL* g):f(g) {
        f->glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING,&draw);
        f->glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING,&read);
        f->glGetIntegerv(GL_VIEWPORT,viewport);
        f->glGetIntegerv(GL_CURRENT_PROGRAM,&program);
        f->glGetIntegerv(GL_ACTIVE_TEXTURE,&texture);
        f->glGetIntegerv(GL_ARRAY_BUFFER_BINDING,&array);
        f->glGetIntegerv(GL_VERTEX_ARRAY_BINDING,&vao);
        f->glGetIntegerv(GL_RENDERBUFFER_BINDING,&buffer);
        f->glGetIntegerv(GL_DEPTH_FUNC,&depthFunc);
        f->glGetFloatv(GL_COLOR_CLEAR_VALUE,clear);
        depth=f->glIsEnabled(GL_DEPTH_TEST);blend=f->glIsEnabled(GL_BLEND);
        scissor=f->glIsEnabled(GL_SCISSOR_TEST);cull=f->glIsEnabled(GL_CULL_FACE);
        f->glGetBooleanv(GL_DEPTH_WRITEMASK,&mask);
        for(int i=1;i>=0;--i) {
            f->glActiveTexture(GL_TEXTURE0+i);
            f->glGetIntegerv(GL_TEXTURE_BINDING_2D,&bound[i]);
        }
    }
    ~Restore() {
        f->glBindFramebuffer(GL_DRAW_FRAMEBUFFER,draw);
        f->glBindFramebuffer(GL_READ_FRAMEBUFFER,read);
        f->glBindRenderbuffer(GL_RENDERBUFFER,buffer);
        f->glViewport(viewport[0],viewport[1],viewport[2],viewport[3]);
        f->glBindVertexArray(vao);
        f->glBindBuffer(GL_ARRAY_BUFFER,array);
        f->glUseProgram(program);
        f->glDepthFunc(depthFunc);f->glDepthMask(mask);
        f->glClearColor(clear[0],clear[1],clear[2],clear[3]);
        auto restore=[&](GLenum cap,GLboolean enabled){if(enabled)f->glEnable(cap);else f->glDisable(cap);};
        restore(GL_DEPTH_TEST,depth); restore(GL_BLEND,blend);
        restore(GL_SCISSOR_TEST,scissor); restore(GL_CULL_FACE,cull);
        for(int i=0;i<=1;++i){
            f->glActiveTexture(GL_TEXTURE0+i);f->glBindTexture(GL_TEXTURE_2D,bound[i]);
        }
        f->glActiveTexture(texture);
    }
};
} // namespace

struct StudioRenderer::State {
    QPointer<QOpenGLContext> owner;
    GL* f=nullptr;
    Program object, floor, sun, composite;
    GLuint vao=0,vbo=0,ibo=0,depth=0,color=0,shadow=0,environment=0;
    GLuint lit=0,atlas=0,ms=0,msColor=0,msDepth=0;
    bool initialized=false, available=false, useHdr=false;
    float mips=0;
    int width=0,height=0,shadowEdge=0,maxSide=0;
    QString lastFile;
    quint64 geometryKey=0;
    GLsizei indexCount=0;
    V lower,upper;
    QMatrix4x4 lastLight;
    bool shadowReady=false;
    ~State(){
        if(!owner||owner!=QOpenGLContext::currentContext()||!vao)return;
        const GLuint buffers[]={vbo,ibo}, textures[]={shadow,depth,color,environment};
        const GLuint targets[]={lit,atlas,ms}, multisample[]={msColor,msDepth};
        f->glDeleteBuffers(2,buffers); f->glDeleteVertexArrays(1,&vao);
        f->glDeleteTextures(4,textures);f->glDeleteFramebuffers(3,targets);
        f->glDeleteRenderbuffers(2,multisample);
    }
    bool init() {
        if(initialized)return available;
        initialized=true;
        auto program=[](Program& prog,const char* vs,const QByteArray& fs){
            if(prog.addShaderFromSourceCode(QOpenGLShader::Vertex,vs)
               &&prog.addShaderFromSourceCode(QOpenGLShader::Fragment,fs)&&prog.link())return true;
            qWarning()<<"Studio shader failed"<<prog.log();
            return false;
        };
        const auto prefix=QByteArray("#version 330 core\n")+lightCode;
        if(!program(object,meshVs,prefix+meshFs) || !program(floor,quadVs,prefix+floorFs)
                || !program(sun,shadowVs,shadowFs) || !program(composite,quadVs,postFs))return false;
        f->glGetIntegerv(GL_MAX_TEXTURE_SIZE,&maxSide);
        f->glGenVertexArrays(1,&vao);f->glBindVertexArray(vao);
        f->glGenBuffers(1,&vbo);f->glGenBuffers(1,&ibo);
        f->glBindBuffer(GL_ARRAY_BUFFER,vbo);f->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,ibo);
        auto attribute=[&](int index,int size,size_t offset){
            f->glEnableVertexAttribArray(index);
            f->glVertexAttribPointer(index,size,GL_FLOAT,GL_FALSE,sizeof(StudioVertex),
                                      reinterpret_cast<const void*>(offset));
        };
        attribute(0,3,offsetof(StudioVertex,position));attribute(1,3,offsetof(StudioVertex,normal));
        attribute(2,3,offsetof(StudioVertex,material)+offsetof(StudioMaterial,base));
        attribute(3,2,offsetof(StudioVertex,material)+offsetof(StudioMaterial,metal));
        f->glGenTextures(1,&shadow); f->glGenTextures(1,&color); f->glGenTextures(1,&depth);
        f->glGenTextures(1,&environment);
        f->glGenFramebuffers(1,&lit);f->glGenFramebuffers(1,&atlas);f->glGenFramebuffers(1,&ms);
        f->glGenRenderbuffers(1,&msColor);f->glGenRenderbuffers(1,&msDepth);
        available=true;
        return true;
    }
    void setupTexture(GLuint id,GLint filter){
        f->glBindTexture(GL_TEXTURE_2D,id);
        f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,filter);
        f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MAG_FILTER,filter);
        f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_T,GL_CLAMP_TO_EDGE);
        f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_CLAMP_TO_EDGE);
    }
    void updateEnvironment(const QString& path){
        if(path==lastFile)return;
        lastFile=path;
        std::vector<float> rgb;
        int w=0,h=0;
        useHdr=!path.isEmpty()&&readEnvironment(path,w,h,rgb)&&w<=maxSide&&h<=maxSide;
        if(!useHdr) {
            if(!path.isEmpty())qWarning()<<"Cannot decode RGBE panorama, using studio sky"<<path;
            return;
        }
        setupTexture(environment,GL_LINEAR);
        f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_WRAP_S,GL_REPEAT);
        f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_MIN_FILTER,GL_LINEAR_MIPMAP_LINEAR);
        f->glTexImage2D(GL_TEXTURE_2D,0,GL_RGB16F,w,h,0,GL_RGB,GL_FLOAT,rgb.data());
        f->glGenerateMipmap(GL_TEXTURE_2D);
        mips=std::max(0.f,float(std::floor(std::log2(std::max(w,h))))-1.f);
    }
    bool multisample=false;
    bool resize(int w,int h,int resolution){
        if(w<=0||h<=0||w>maxSide||h>maxSide)return false;
        auto allocate=[&](GLuint id,GLenum type,int x,int y,GLint filter){
            setupTexture(id,filter);
            const bool z=type==GL_DEPTH_COMPONENT24;
            f->glTexImage2D(GL_TEXTURE_2D,0,type,x,y,0,z?GL_DEPTH_COMPONENT:GL_RGBA,
                            z?GL_UNSIGNED_INT:GL_UNSIGNED_BYTE,nullptr);
            f->glFramebufferTexture2D(GL_FRAMEBUFFER,z?GL_DEPTH_ATTACHMENT:GL_COLOR_ATTACHMENT0,GL_TEXTURE_2D,id,0);
        };
        auto complete=[&](){return f->glCheckFramebufferStatus(GL_FRAMEBUFFER)==GL_FRAMEBUFFER_COMPLETE;};
        if(shadowEdge!=resolution){
            f->glBindFramebuffer(GL_FRAMEBUFFER,atlas);
            allocate(shadow,GL_DEPTH_COMPONENT24,resolution,resolution,GL_LINEAR);
            f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_COMPARE_MODE,GL_COMPARE_REF_TO_TEXTURE);
            f->glTexParameteri(GL_TEXTURE_2D,GL_TEXTURE_COMPARE_FUNC,GL_LEQUAL);
            const GLenum none=GL_NONE;
            f->glDrawBuffers(1,&none); f->glReadBuffer(GL_NONE);
            if(!complete())return false;
            shadowEdge=resolution;
            shadowReady=false;
        }
        if(width!=w||height!=h){
            f->glBindFramebuffer(GL_FRAMEBUFFER,lit);
            allocate(color,GL_RGBA8,w,h,GL_LINEAR);
            allocate(depth,GL_DEPTH_COMPONENT24,w,h,GL_NEAREST);
            if(!complete())return false;
            width=w;height=h;multisample=false;
            GLint maxSamples=0;
            f->glGetIntegerv(GL_MAX_SAMPLES,&maxSamples);
            if(maxSamples>=4 && qint64(w)*h<=3840*2160) {
                f->glBindFramebuffer(GL_FRAMEBUFFER,ms);
                auto attach=[&](GLuint id,GLenum fmt,GLenum at) {
                    f->glBindRenderbuffer(GL_RENDERBUFFER,id);
                    f->glRenderbufferStorageMultisample(GL_RENDERBUFFER,4,fmt,w,h);
                    f->glFramebufferRenderbuffer(GL_FRAMEBUFFER,at,GL_RENDERBUFFER,id);
                };
                attach(msColor,GL_RGBA8,GL_COLOR_ATTACHMENT0);
                attach(msDepth,GL_DEPTH_COMPONENT24,GL_DEPTH_ATTACHMENT);
                multisample=complete();
            }
        }
        return true;
    }
};

StudioRenderer::StudioRenderer()=default;
StudioRenderer::~StudioRenderer()=default;

bool StudioRenderer::cached(quint64 key) const {
    return key && state_ && state_->owner && state_->owner==QOpenGLContext::currentContext()
           && state_->geometryKey==key && state_->indexCount>0;
}

bool StudioRenderer::draw(const StudioMesh& mesh,const StudioView& view,const RenderSettings& options,quint64 key) {
    auto* ctx=QOpenGLContext::currentContext();
    if (!ctx || ctx->isOpenGLES() || ctx->format().version()<std::pair{3,3}
        || (!cached(key) && (mesh.vertices.empty() || mesh.indices.empty()))
        || mesh.indices.size()>size_t(std::numeric_limits<GLsizei>::max()))return false;
    GL* f=ctx->extraFunctions();
    if(!state_||state_->owner!=ctx){
        state_=std::make_unique<State>();
        state_->owner=ctx;state_->f=f;
    }
    State& s=*state_;
    Restore restore(f);
    if(!s.init())return false;
    int w=restore.viewport[2],h=restore.viewport[3];
    int tile=std::min(s.maxSide,options.highQuality?4096:std::clamp(options.shadowSize,512,4096));
    if(!options.shadows)tile=4;
    if(!s.resize(w,h,tile))return false;
    s.updateEnvironment(options.environmentFile);

    const bool upload=!cached(key);
    if(upload) {
        s.lower=s.upper=mesh.vertices.front().position;
        for(const auto& v:mesh.vertices) {
            for(int i=0;i<3;++i){
                s.lower[i]=std::min(s.lower[i],v.position[i]);
                s.upper[i]=std::max(s.upper[i],v.position[i]);
            }
        }
    }
    const V lo=s.lower,hi=s.upper;
    const float floorZ=view.autoFloor?std::min(0.f,lo.z()):view.floorZ;
    const float az=qDegreesToRadians(float(options.sunAzimuth));
    const float el=qDegreesToRadians(std::clamp(float(options.sunElevation),1.f,89.9f));
    const V sun(std::cos(az)*std::cos(el),std::sin(az)*std::cos(el),std::sin(el));
    const V center=(lo+hi)*.5f;
    const float radius=std::max((hi-lo).length()*.53f,1.e-5f);
    QMatrix4x4 light;
    // Cover only the objects in light XY, but allow receivers below the scene.
    const float range=std::max(3.f*radius, std::abs(hi.z()-floorZ)/sun.z()+2*radius);
    light.ortho(-radius,radius,-radius,radius,0.f,range+2*radius);
    light.lookAt(center+sun*(2*radius),center,V(0,0,1));
    const QMatrix4x4 inverse=view.camera.inverted();
    f->glDisable(GL_SCISSOR_TEST);
    f->glDisable(GL_CULL_FACE);
    f->glDisable(GL_BLEND);
    f->glEnable(GL_DEPTH_TEST);
    f->glDepthMask(GL_TRUE);
    f->glDepthFunc(GL_LEQUAL);
    f->glBindVertexArray(s.vao);
    if(upload) {
        f->glBindBuffer(GL_ARRAY_BUFFER,s.vbo);
        f->glBufferData(GL_ARRAY_BUFFER,GLsizeiptr(mesh.vertices.size()*sizeof(StudioVertex)),mesh.vertices.data(),GL_STREAM_DRAW);
        f->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER,s.ibo);
        f->glBufferData(GL_ELEMENT_ARRAY_BUFFER,GLsizeiptr(mesh.indices.size()*sizeof(unsigned)),mesh.indices.data(),GL_STREAM_DRAW);
        s.geometryKey=key;
        s.indexCount=GLsizei(mesh.indices.size());
        s.shadowReady=false;
    }
    auto triangles=[&](){f->glDrawElements(GL_TRIANGLES,s.indexCount,GL_UNSIGNED_INT,nullptr);};
    auto screen=[&](){f->glDrawArrays(GL_TRIANGLES,0,3);};

    if(options.shadows && (!s.shadowReady || light!=s.lastLight)){
        f->glBindFramebuffer(GL_FRAMEBUFFER,s.atlas);
        f->glViewport(0,0,tile,tile);
        f->glClear(GL_DEPTH_BUFFER_BIT);
        s.sun.bind();s.sun.setUniformValue("light",light);
        triangles();
        s.lastLight=light;
        s.shadowReady=true;
    }
    f->glActiveTexture(GL_TEXTURE0);f->glBindTexture(GL_TEXTURE_2D,s.shadow);
    f->glActiveTexture(GL_TEXTURE1);f->glBindTexture(GL_TEXTURE_2D,s.environment);
    f->glBindFramebuffer(GL_FRAMEBUFFER,s.multisample?s.ms:s.lit);
    f->glViewport(0,0,w,h);
    f->glClearColor(0,0,0,0);
    f->glClear(GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT);
    auto shade=[&](Program& p){
        p.bind();p.setUniformValue("camera",view.camera);p.setUniformValue("light",light);
        p.setUniformValue("eye",view.eye);p.setUniformValue("sun",sun);
        p.setUniformValue("shadowMap",0);p.setUniformValue("environmentMap",1);
        p.setUniformValue("hdr",int(s.useHdr));p.setUniformValue("envMips",s.mips);
        p.setUniformValue("strength",float(options.shadows?options.shadowStrength:0.));
        p.setUniformValue("brightness",float(options.sunIntensity));
        p.setUniformValue("ambient",float(options.environmentIntensity));p.setUniformValue("ev",float(options.exposure));
        p.setUniformValue("fine",int(options.highQuality));
    };
    if(!options.transparentBackground){
        const auto rgb=[](QColor c){return V(c.redF(),c.greenF(),c.blueF());};
        shade(s.floor);
        s.floor.setUniformValue("ground",int(view.floor));
        s.floor.setUniformValue("gradient",int(options.gradient));
        s.floor.setUniformValue("grid",int(options.grid));
        s.floor.setUniformValue("floorZ",floorZ);
        s.floor.setUniformValue("invView",inverse);
        s.floor.setUniformValue("background",rgb(options.background));
        s.floor.setUniformValue("floorBase",rgb(options.floorColor));
        const float raw=std::max(1.e-10f,view.width/16.f);
        const float unit=std::pow(10.f,std::floor(std::log10(raw)));
        s.floor.setUniformValue("gridStep",unit*(raw/unit>=5.f?5.f:raw/unit>=2.f?2.f:1.f));
        screen();
    }
    shade(s.object);
    triangles();
    if(s.multisample){
        f->glBindFramebuffer(GL_READ_FRAMEBUFFER,s.ms);
        f->glBindFramebuffer(GL_DRAW_FRAMEBUFFER,s.lit);
        f->glBlitFramebuffer(0,0,w,h,0,0,w,h,GL_COLOR_BUFFER_BIT|GL_DEPTH_BUFFER_BIT,GL_NEAREST);
    }
    f->glBindFramebuffer(GL_FRAMEBUFFER,restore.draw);
    f->glViewport(restore.viewport[0],restore.viewport[1],w,h);
    f->glActiveTexture(GL_TEXTURE0);f->glBindTexture(GL_TEXTURE_2D,s.color);
    f->glActiveTexture(GL_TEXTURE1);f->glBindTexture(GL_TEXTURE_2D,s.depth);
    f->glDepthFunc(GL_ALWAYS);
    auto& p=s.composite;p.bind();
    p.setUniformValue("imageMap",0);p.setUniformValue("zMap",1);
    p.setUniformValue("inverseCamera",inverse);
    p.setUniformValue("fine",int(options.highQuality));
    p.setUniformValue("depthScale",view.depthRange/view.width);
    p.setUniformValue("occlusion",float(options.ambientOcclusion?options.occlusionStrength:0.));
    p.setUniformValue("focus",float(options.focus));
    p.setUniformValue("blur",float(options.depthOfField?options.blur:0.));
    screen();
    return true;
}
} // namespace gt::rendering
