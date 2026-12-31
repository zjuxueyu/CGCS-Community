#include "analysis/DynamicSurfaceContact.h"
#include "analysis/ContactPairSet.h"
#include "analysis/AugmentedContact.h"
#include "analysis/ContactRateProjection.h"
#include "analysis/RigidContactGeometry.h"
#include "analysis/ContactLaw.h"
#include "analysis/SurfacePair.h"
#include "analysis/UnifiedContact.h"
#include "analysis/UnifiedGroundSites.h"
#include "analysis/MechanismPlane.h"
#include <QJsonArray>
#include <QJsonObject>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <set>
#include <stdexcept>

namespace gt::analysis {
namespace {
using namespace gt::math;
using casadi::SX;
using casadi::DM;
using casadi::Slice;

// Rotate material offsets with the same Rx Ry Rz convention as the structural
// kinematics. All torque terms and their derivatives come from the point map.
SX rotate(const SX& q, SX point, bool inverse=false) {
    for (int k=0; k<3; ++k) {
        const int axis=inverse ? k : 2-k;
        const int i=(axis+1)%3, j=(axis+2)%3;
        const SX c=SX::cos(q(axis)), s=SX::sin(inverse ? -q(axis) : SX(q(axis)));
        const SX a=point(i), b=point(j);
        point(i)=c*a-s*b;
        point(j)=s*a+c*b;
    }
    return point;
}

casadi::Function buildKernel(const DynamicAnalysisOptions& o, bool explicitPair=false) {
    // Evaluate a local two-body patch. Inactive columns (plane, translational
    // node) are eliminated on scatter. The two tractions act at the SAME
    // spatial point so their resultant force and moment cancel exactly.
    const SX q=SX::sym("q",12), b=SX::sym("velocity_intercept",12);
    const SX p=SX::sym("point_data",explicitPair ? 28 : 18);
    const SX a=q(Slice(0,3)), master=q(Slice(6,9));
    const SX ra=q(Slice(3,6)), rb=q(Slice(9,12));
    const SX k=p(10), width=p(11);
    SX n=p(Slice(6,9)), J, gap;
    if (!explicitPair) {
        const SX delta=a+rotate(ra,p(Slice(0,3)))-master-rotate(rb,p(Slice(3,6)));
        J=SX::jacobian(delta,q);
        gap=SX::dot(n,delta)+p(9);
    } else {
        // The active witness is expressed in the master's material frame.
        // Its local signed-distance jet includes curvature on smooth surfaces.
        const SX center=a+rotate(ra,p(Slice(0,3)));
        const SX dx=rotate(rb,center-master,true)-p(Slice(3,6));
        const SX tangent=p(Slice(22,25));
        const SX ds=SX::dot(tangent,dx), dn=p(19);
        gap=p(9)+SX::dot(n,dx)+.5*dn*ds*ds;
        n=rotate(rb,n+dn*ds*tangent);
        const SX point=center-(p(18)+.5*gap)*n;
        // The velocity of a material point is not that of the moving witness.
        // Differentiate with material offsets fixed, then evaluate them at the
        // witness so the Newton tangent includes its motion and the changing arm.
        const SX arms=SX::sym("arms",6);
        const SX delta=a+rotate(ra,arms(Slice(0,3)))-master-rotate(rb,arms(Slice(3,6)));
        const SX offsets=SX::vertcat({rotate(ra,point-a,true),rotate(rb,point-master,true)});
        J=substitute(SX::jacobian(delta,q),arms,offsets);
    }
    const SX v=SX::mtimes(J,b+p(14)*q);
    // Compact unilateral penalty, C1 compression from zero up to width.
    // It has exactly zero energy and damping outside the contact patch.
    const SX depth=SX::if_else(gap<0.,-gap,SX(0.));
    const SX u=depth/width;
    const SX compression=SX::if_else(depth<width,.5*depth*u,depth-.5*width);
    const SX weight=SX::if_else(depth<width,u,SX(1.));
    SX energy=.5*k*compression*compression;
    SX elastic=k*compression*weight;
    SX dampingWeight=weight;
    if(explicitPair) {
        // The inequality g>=0 uses a projected multiplier, kept constant
        // for the entire Newton solve, including all line search evaluations.
        // Differentiate the augmented potential in the same local AD graph.
        const SX lambda=p(25),rho=p(26),augmented=p(27);
        const SX projected=SX::fmax(0.,lambda-rho*gap);
        energy=SX::if_else(augmented,(projected*projected-lambda*lambda)/(2.*rho),energy);
        elastic=SX::if_else(augmented,projected,elastic);
        dampingWeight=SX::if_else(augmented,SX::fmin(1.,projected/(k*width)),weight);
    }
    const SX trial=elastic-p(12)*dampingWeight*dampingWeight*SX::dot(v,n);
    const SX total=SX::if_else(trial>0.,trial,SX(0.));
    const SX mu=explicitPair ? SX(p(20)) : SX(o.frictionMu);
    const SX staticMu=explicitPair ? SX(p(21)) : SX(o.staticFrictionMu>0. ? o.staticFrictionMu : o.frictionMu);
    const SX prior=explicitPair ? rotate(rb,p(Slice(15,18))) : SX(p(Slice(15,18)));
    const auto friction=contact::tangentResponse(v,n,total,mu,
        std::max(1.e-9,o.frictionRegularizationVelocity),o.contactStickSlip,
        staticMu,k,prior,p(13));
    const SX f=-SX::gradient(energy,q)+SX::mtimes(J.T(),(total-elastic)*n+friction.force);
    return casadi::Function("surface_patch",{q,b,p},{SX::densify(f),
        SX::densify(SX::jacobian(f,q)),SX::densify(friction.slip),total});
}

struct Object {
    int id=-1, base=-1;
    bool solid=false;
    RigidContactShape shape;
    RigidContactPose pose;
    Eigen::Matrix3d axes=Eigen::Matrix3d::Zero();
    void update(const Vector& q) {
        pose.center=q.segment<3>(base);
        if (!solid) return;
        const auto rx=Eigen::AngleAxisd(q[base+3],Eigen::Vector3d::UnitX()).toRotationMatrix();
        const Eigen::Matrix3d rxy=rx*Eigen::AngleAxisd(q[base+4],Eigen::Vector3d::UnitY());
        pose.rotation=rxy*Eigen::AngleAxisd(q[base+5],Eigen::Vector3d::UnitZ());
        axes.col(0)=Eigen::Vector3d::UnitX();
        axes.col(1)=rx.col(1);
        axes.col(2)=rxy.col(2);
    }
};

struct SurfacePatch {
    int index;
    Object slave,master;
    double lengthScale,stiffness,dampingRatio,mu,staticMu;
    std::shared_ptr<const surface3d::Pair> surface;
    Vec3 originA=Vec3::Zero(),originB=Vec3::Zero();
    bool augmented=false;
    AugmentedPoints accepted,iterate,trial;
    double rho=0., error=0., massScale=0.;
    std::pair<Eigen::Matrix3d,Vec3> relative(const RigidContactPose& a,const RigidContactPose& b) const {
        const Eigen::Matrix3d R=b.rotation.transpose()*a.rotation;
        return {R,originB+b.rotation.transpose()*(a.center-b.center)-R*originA};
    }
};

// Bound rotations about the actual body origin, including parameterized
// surfaces with no tessellation supplied in the model.
double surfaceBound(const QJsonObject& face,const Vec3& origin) {
    double r=0.;
    for (const auto& xyz:face["triangles"].toArray())
        r=std::max(r,(plane_contact::coordinates(xyz)-origin).norm());
    const auto kind=face["kind"].toString();
    if (kind=="sphere")
        return (plane_contact::coordinates(face["center"])-origin).norm()+face["radius"].toDouble();
    const auto range=face["range"].toArray();
    if (kind=="cylinder") {
        const Vec3 center=plane_contact::coordinates(face["center"]);
        const Vec3 axis=plane_contact::coordinates(face["axis"]).normalized();
        for (const auto& w:range)
            r=std::max(r,(center-origin+(w.toDouble()-axis.dot(center))*axis).norm()+face["radius"].toDouble());
    } else if (kind=="extrusion") {
        const auto axes=mechanismAxes(face.value("plane"));
        for (const auto& xy:face["points"].toArray()) {
            const auto uv=xy.toArray();
            Vec3 point;
            point[axes[0]]=uv.at(0).toDouble();
            point[axes[1]]=uv.at(1).toDouble();
            for (const auto& w:range) {
                point[axes[2]]=w.toDouble();
                r=std::max(r,(point-origin).norm());
            }
        }
    }
    return r;
}

SurfacePatch readSurface(const QJsonObject& data,int index,const SolverTables& tables,
                         const DynamicAnalysisOptions& options) {
    const auto fail=[&](const char* reason) {
        throw std::invalid_argument(QStringLiteral("surfaceContacts[%1]: %2").arg(index).arg(reason).toStdString());
    };
    if (!data["surfacePair"].isObject()) fail("expected a surfacePair object");
    auto number=[&](const QJsonValue& value) {
        if (!value.isDouble() || !std::isfinite(value.toDouble())) fail("expected a finite number");
        return value.toDouble();
    };
    auto body=[&](int id, Vec3& reference) {
        const auto record=std::find_if(tables.bodyRecords.begin(),tables.bodyRecords.end(),
            [&](const auto& b){ return b.nodeId==id; });
        if (id<=0 || record==tables.bodyRecords.end() || record->baseIndex<0 ||
            record->solverType!=3 || record->initialActiveCoords.size()<3)
            fail("masterBody and slaveBody must be existing 6-DOF bodies with three non-collinear active anchors");
        reference.setZero();
        for (const auto& point:record->initialActiveCoords) reference+=point;
        reference/=double(record->initialActiveCoords.size());
        Object result;
        result.id=id;
        result.base=record->baseIndex;
        result.solid=true;
        return result;
    };
    Vec3 masterOrigin,slaveOrigin;
    auto master=body(data["masterBody"].toInt(),masterOrigin);
    auto slave=body(data["slaveBody"].toInt(),slaveOrigin);
    if (master.id==slave.id) fail("masterBody and slaveBody must be different bodies");
    const auto pair=data["surfacePair"].toObject();
    const double lengthScale=pair["slave"].toObject()["radius"].toDouble(.01);
    const double k=data.contains("stiffness") ? number(data["stiffness"]) : options.contactStiffness;
    const double ratio=data.contains("dampingRatio") ? number(data["dampingRatio"]) : options.contactDampingRatio;
    const double mu=data.contains("mu") ? number(data["mu"]) : options.frictionMu;
    const double staticMu=data.contains("mu") || options.staticFrictionMu<=0. ? mu : options.staticFrictionMu;
    if (!(lengthScale>0.) || !std::isfinite(lengthScale) || !(k>=1.e-6 && k<=1.e15) ||
        !(ratio>=0. && ratio<=5.) || !(mu>=0. && mu<=10.))
        fail("invalid surface scale, stiffness, dampingRatio or mu");
    auto surface=std::make_shared<surface3d::Pair>(pair);
    master.shape.radius=surfaceBound(pair["master"].toObject(),masterOrigin);
    slave.shape.radius=surfaceBound(pair["slave"].toObject(),slaveOrigin);
    SurfacePatch result{index,std::move(slave),std::move(master),lengthScale,k,ratio,mu,staticMu,
                        std::move(surface),slaveOrigin,masterOrigin};
    result.augmented=usesAugmentedContact(data);
    if(result.augmented) result.iterate=result.accepted=readAugmentedPoints(data);
    result.rho=k;
    return result;
}

struct Anchor {
    int a,b,pairIndex;
    Vec3 armA,armB,n,slip;
};
using BodyPair=std::pair<int,int>;
BodyPair ordered(int a,int b) {return {std::min(a,b),std::max(a,b)};}
} // namespace

struct DynamicSurfaceContact::Impl {
    const DynamicAnalysisOptions& o;
    casadi::Function kernel,surfaceKernel;
    std::vector<Object> solids,nodes;
    std::vector<SurfacePatch> pairs;
    std::set<BodyPair> exclude;
    std::vector<Anchor> history;
    bool unified=false;
    double restitution=-1.,loss=0.,impactLoss=0.;
    int maxSweeps=0, warmStarts=0, reductions=0;
    double frameTime=0.;
    Vector velocityJump;
    std::vector<FrameForce> impulses;
    std::vector<unified::Anchor> previous;
    std::vector<UnifiedGroundSite> ground;
    Vector rate;
    std::vector<FrameForce> reactions;
    bool plane=false;
    double z=0., groundK=0., groundWidth=0., groundRatio=0.;
    double minLength=std::numeric_limits<double>::infinity();
    double maxDepth=0., maxNormal=0.;
    struct Impact { Vector normal; double restitution, force, h; int pairIndex; bool persistent; };
    std::vector<Impact> impacts;
    int maxPoints=0, augmentedPairs=0, augmentations=0, impactEvents=0;
    double maxAugmentedDepth=0.;
    int size=0, projectSize=0;
    SparseLUSolver projected;
    Vector inverseDiagonal;
    bool factored=false;

    explicit Impl(const DynamicAnalysisOptions& options) : o(options), kernel(buildKernel(o)) {}
    double inverseMass(const Vector& dir) {
        if (factored) {
            Vector rhs=Vector::Zero(projectSize);
            rhs.head(size)=dir;
            Vector sol=projected.solve(rhs);
            if (projected.info()==Eigen::Success && sol.allFinite())
                return std::max(0.,sol.head(size).dot(dir));
        }
        return dir.cwiseProduct(dir).dot(inverseDiagonal);
    }
};

DynamicSurfaceContact::~DynamicSurfaceContact()=default;

DynamicSurfaceContact::DynamicSurfaceContact(SolverTables& t,const DynamicAnalysisOptions& o,
        std::vector<QString>& warnings):p(std::make_unique<Impl>(o)) {
    p->unified=t.modelContactOptions.value("unifiedContact").toBool();
    if(p->unified && t.modelContactOptions.contains("contactRestitution")) {
        p->restitution=t.modelContactOptions.value("contactRestitution").toDouble(-1.);
        if(!(p->restitution>=0. && p->restitution<=1.))
            throw std::invalid_argument("contactRestitution must be in [0,1].");
    }
    const auto contacts=o.robotDynamics.value("surfaceContacts");
    if (!contacts.isUndefined() && !contacts.isArray())
        throw std::invalid_argument("robotDynamics.surfaceContacts must be an array");
    // Finite plane pairs enter through the equilibrium operator. Never add
    // automatic hull response for bodies with an explicit contact pair.
    for (const auto& value:t.surfaceContacts) {
        const auto row=value.toObject();
        p->exclude.insert(ordered(row["slaveBody"].toInt(),row["masterBody"].toInt()));
    }
    int index=0;
    ContactPairSet seen;
    for (const auto& value:contacts.toArray()) {
        const auto row=asSpatialContact(value.toObject(),p->unified);
        const int pairIndex=index++;
        if (!seen.insert(row)) {
            warnings.push_back(QStringLiteral("接触对 %1 与已有定义完全重复，仅计算一次。").arg(pairIndex + 1));
            continue;
        }
        p->exclude.insert(ordered(row["slaveBody"].toInt(),row["masterBody"].toInt()));
        if (row.contains("facePair")) {
            if (row.contains("surfacePair")) throw std::invalid_argument("Specify a single face geometry per pair.");
            continue;
        }
        auto& patch=p->pairs.emplace_back(readSurface(row,pairIndex,t,o));
        if(p->unified) patch.augmented=false;
        if(patch.augmented) ++p->augmentedPairs;
        p->minLength=std::min(p->minLength,2.*patch.lengthScale);
    }
    if (!p->pairs.empty()) {
        p->surfaceKernel=buildKernel(o,true);
        warnings.push_back(QStringLiteral("启用 %1 个三维面面接触，已排除同对刚体的自动凸包碰撞。")
            .arg(int(p->pairs.size())));
    }
    // Explicit pairs work even when automatic collision is off.
    const auto collectGround=[&] {
        if(!p->unified) return;
        p->ground=unifiedGroundSites(t);
        // Transfer ownership before building the smooth equilibrium graph.
        t.groundContactTable.resize(0,t.groundContactTable.cols());
    };
    if (!o.rigidBodyContact) {
        collectGround();
        return;
    }
    if (o.excludeJointContacts)
        p->exclude.insert(t.jointBodyPairs.begin(),t.jointBodyPairs.end());
    std::set<int> solidSites;
    int disabledCount=0;
    std::unordered_map<int,int> owners;
    for (const auto& body : t.bodyRecords) {
        for (int id:body.solverNodeIds) owners.emplace(id,body.nodeId);
        if (body.baseIndex<0) continue;
        const auto m=std::find_if(t.contactMeshes.begin(),t.contactMeshes.end(),
            [&](const auto& mesh){return mesh.nodeId==body.nodeId;});
        if (m==t.contactMeshes.end()) {
            if (o.rigidNodeContact && (body.solverType==4 || body.solverType==6)
                && body.ownedSubnodeIds.size()==1) {
                Object node;
                node.base=body.baseIndex;
                node.id=body.nodeId;
                p->nodes.push_back(std::move(node));
            }
            continue;
        }
        // Excluded bodies must not silently regain contact through their
        // anchor points. Explicit contact elements are kept separately.
        solidSites.insert(body.solverNodeIds.begin(),body.solverNodeIds.end());
        if (m->disabled) {
            ++disabledCount;
            continue;
        }
        auto& solid=p->solids.emplace_back();
        solid.id=body.nodeId;
        solid.base=body.baseIndex;
        solid.solid=true;
        if (body.solverType==3 && m->sphereRadius>0.) {
            solid.shape.sphereCenter=solid.shape.boxCenter=m->sphereCenter;
            solid.shape.sphereRadius=m->sphereRadius;
            solid.shape.boxHalfExtent=Vec3::Constant(m->sphereRadius);
            solid.shape.radius=m->sphereCenter.norm()+m->sphereRadius;
            solid.shape.minThickness=2.*m->sphereRadius;
        } else if (body.solverType!=3 || !buildRigidContactShape(m->vertices,m->triangles,solid.shape))
            throw std::invalid_argument(QStringLiteral("刚体 #%1 没有可用的三维碰撞体积，请检查网格和子节点。")
                                           .arg(body.nodeId).toStdString());
        if (solid.shape.convexified)
            warnings.push_back(QStringLiteral("刚体 #%1 含凹面，碰撞采用单一外凸包，孔洞和内腔会被填充。").arg(body.nodeId));
        p->minLength=std::min(p->minLength,solid.shape.minThickness);
    }
    if (disabledCount>0)
        warnings.push_back(QStringLiteral("已按对象设置排除 %1 个刚体的自动碰撞和外形接地。").arg(disabledCount));
    if (p->solids.empty() && p->pairs.empty() && t.surfaceContacts.isEmpty() && disabledCount==0)
        throw std::invalid_argument("已启用刚体接触，但模型中没有可参与动力分析的实体网格。请先将实体生成带子节点的结构刚体。");
    // An explicitly specified contact element takes precedence over the
    // automatic interaction of the same two owners (including adhesion).
    for (int i=0;i<t.contactPairTable.rows();++i) {
        const int a=int(t.contactPairTable(i,0)), b=int(t.contactPairTable(i,1));
        if (owners.contains(a) && owners.contains(b)) p->exclude.insert(ordered(owners[a],owners[b]));
    }
    auto& g=t.groundContactTable;
    int retained=0;
    for (int i=0;i<g.rows();++i) {
        if (!solidSites.contains(int(g(i,0)))) {
            if (i!=retained) g.row(retained)=g.row(i);
            ++retained;
            continue;
        }
        p->plane=!p->solids.empty();
        p->z=g(i,2)+g(i,4);
        p->groundK=g(i,3);
        p->groundWidth=std::max(g(i,5),1.e-12);
        p->groundRatio=g.cols()>6 ? g(i,6) : 0.;
    }
    if (retained!=g.rows()) g.conservativeResize(retained,g.cols());
    collectGround();
    warnings.push_back(QStringLiteral("外形接触：%1 个凸体，%2 个结构节点，%3；运动副过滤%4，显式接触单元优先。")
        .arg(int(p->solids.size())).arg(int(p->nodes.size()))
        .arg(p->plane ? QStringLiteral("刚体由外形接地") : QStringLiteral("无实体地面"))
        .arg(o.excludeJointContacts ? QStringLiteral("开启") : QStringLiteral("关闭")));
}

void DynamicSurfaceContact::initializeStatic(int dofNumber) {
    if (dofNumber <= 0 || p->unified || p->augmentedPairs || !p->o.contactStickSlip ||
        p->o.contactDampingRatio != 0. || p->o.staticFrictionMu != p->o.frictionMu)
        throw std::logic_error("Static contact requires rate-independent penalty settings.");
    p->size=dofNumber;
    p->groundRatio=0.;
    for (auto& patch:p->pairs) patch.dampingRatio=0.;
}

Vector DynamicSurfaceContact::staticForce(const Vector& x,const Vector& previous,
                                         SparseMatrix* tangent,bool commit) {
    // Unit load increment: J(q)*(q-q_n) replaces h*J(q)*velocity.
    // Only a converged solve can change the stored tangential springs.
    return force(x,x.head(p->size)-previous.head(p->size),1.,1.,tangent,commit);
}

double DynamicSurfaceContact::initialize(const SparseMatrix& mass,const SparseMatrix& projection,
        std::vector<QString>& warnings) {
    p->size=int(mass.rows());
    if(p->unified) {
        warnings.push_back(QStringLiteral("动力统一接触已启用，使用约束质量投影、圆形摩擦锥和持续接触热启动。"));
        return 0.;
    }
    if (p->solids.empty() && p->pairs.empty()) return 0.;
    p->projectSize=int(projection.rows());
    p->projected.compute(projection);
    p->factored=p->projected.info()==Eigen::Success;
    if (!p->factored)
        warnings.push_back(QStringLiteral("实体接触有效质量投影失败，阻尼回退至质量对角近似。请检查支座和冗余约束。"));
    p->inverseDiagonal=mass.diagonal().unaryExpr([](double x){return x>1.e-15 ? 1./x : 0.;});
    // Estimate maximum contact mobility from projected translation and
    // rotation. Four simultaneous patch points, with both bodies moving.
    double worst=0.;
    const auto bound=[&](const Object& b) {
        double translation=0.,rotation=0.;
        for (int i=0;i<(b.solid ? 6 : 3);++i) {
            Vector dir=Vector::Zero(p->size);
            dir[b.base+i]=1.;
            const double m=p->inverseMass(dir);
            if (i<3) translation=std::max(translation,m);
            else rotation=std::max(rotation,m);
        }
        return translation+b.shape.radius*b.shape.radius*rotation;
    };
    for (const auto& obj:p->solids) worst=std::max(worst,bound(obj));
    if (!p->solids.empty()) for (const auto& obj:p->nodes) worst=std::max(worst,bound(obj));
    const double stiffness=std::max(p->groundK,p->o.contactStiffness);
    const double scale=p->solids.size()>1 || !p->nodes.empty() ? 8. : 4.;
    double rate2=scale*stiffness*worst*std::pow(std::max({1.,p->o.contactDampingRatio,p->groundRatio}),2);
    // Numerical augmentation is a constraint iteration parameter, not
    // a physical spring. Only penalty patches contribute oscillator periods.
    for(auto& patch:p->pairs) {
        const double mobility=bound(patch.slave)+bound(patch.master);
        if(patch.augmented) {
            if(mobility>1.e-10) patch.massScale=1./mobility;
        } else rate2+=patch.stiffness*mobility*std::pow(std::max(1.,patch.dampingRatio),2);
    }
    if (!(rate2>0.)) return 0.;
    return 2.*std::numbers::pi/(std::max(4,p->o.contactStepsPerPeriod)*std::sqrt(rate2));
}

bool DynamicSurfaceContact::needsSubdivision(const Vector& v,double h) const {
    double speed=0.;
    for (const auto& s:p->solids)
        speed=std::max(speed,v.segment<3>(s.base).norm()+s.shape.radius*v.segment<3>(s.base+3).lpNorm<1>());
    for (const auto& node:p->nodes) speed=std::max(speed,v.segment<3>(node.base).norm());
    for (const auto& patch:p->pairs) {
        double relativeBound=0.;
        for (const auto* obj:{&patch.slave,&patch.master})
            relativeBound+=v.segment<3>(obj->base).norm()+obj->shape.radius*v.segment<3>(obj->base+3).lpNorm<1>();
        if (relativeBound*h>.25*patch.lengthScale) return true;
    }
    return p->minLength>0. && 2.*speed*h>0.4*p->minLength;
}

const std::vector<FrameForce>& DynamicSurfaceContact::lastReactions() const {
    return p->reactions;
}

double DynamicSurfaceContact::impactFraction(const Vector& start,const Vector& end) const {
    auto pose=[](const Object& object,const Vector& x){
        Object tmp;
        tmp.base=object.base;tmp.solid=true;tmp.update(x);
        return tmp.pose;
    };
    double first=1.;
    for(const auto& pair:p->pairs) {
        const auto [r0,t0]=pair.relative(pose(pair.slave,start),pose(pair.master,start));
        const auto [r1,t1]=pair.relative(pose(pair.slave,end),pose(pair.master,end));
        const double f=pair.surface->impactFraction(r0,t0,r1,t1);
        // A resolved small step already includes the pressure of the closing
        // face. Splitting it again at its trial TOI would recursively chase
        // the change in the trajectory caused by that same pressure.
        const double travel=((r1-r0)*pair.originA+t1-t0).norm()
                            +(r1-r0).norm()*pair.slave.shape.radius;
        if(f<first) {
            if(travel<=.1*pair.lengthScale && !pair.surface->contacts(r1,t1).empty()) continue;
            first=f;
        } else if(f==1. && travel>.1*pair.lengthScale && first>.5) {
            // A sweep starting at the preceding impact returns no NEW
            // event. Resolve fast inward motion before the slave can pass
            // right through the master in the remaining part of the step.
            for(const auto& hit:pair.surface->contacts(r0,t0,1.e-9)) {
                const Vec3 endPoint=r1*(r0.transpose()*(hit.a-t0))+t1;
                if(hit.n.dot(endPoint-hit.a)<-.05*pair.lengthScale) {first=.5;break;}
            }
        }
    }
    for(std::size_t i=0;i<p->solids.size();++i) {
        const auto& a=p->solids[i];
        for(std::size_t j=i+1;j<p->solids.size();++j) {
            const auto& b=p->solids[j];
            if(p->exclude.contains(ordered(a.id,b.id))) continue;
            const auto a0=pose(a,start),a1=pose(a,end),b0=pose(b,start),b1=pose(b,end);
            const double f=surface3d::rigidImpactFraction(a.shape,a0,a1,b.shape,b0,b1);
            const double travel=((a1.center-a0.center)-(b1.center-b0.center)).norm()+
                (a1.rotation-a0.rotation).norm()*a.shape.radius+(b1.rotation-b0.rotation).norm()*b.shape.radius;
            const double scale=std::max(1.e-9,std::min(a.shape.minThickness,b.shape.minThickness));
            if(f<first) {
                if(!p->unified && travel<=.1*scale && !rigidSurfaceContacts(a.shape,a1,b.shape,b1,0.).empty()) continue;
                first=f;
            } else if(f==1. && travel>.1*scale && first>.5) {
                for(const auto& hit:rigidSurfaceContacts(a.shape,a0,b.shape,b0,1.e-9)) {
                    const Vec3 da=a1.center+a1.rotation*(a0.rotation.transpose()*(hit.pointA-a0.center))-hit.pointA;
                    const Vec3 db=b1.center+b1.rotation*(b0.rotation.transpose()*(hit.pointB-b0.center))-hit.pointB;
                    if(hit.normal.dot(da-db)<-.05*scale) {first=.5;break;}
                }
            }
        }
    }
    return first;
}

const Vector& DynamicSurfaceContact::contactRate() const { return p->rate; }

// An impact may fall between two output frames or in the first of several
// accepted substeps. Preserve integrated impulses over the output interval.
void DynamicSurfaceContact::finishFrame() {
    if(p->frameTime<=0.) return;
    p->rate=p->velocityJump/p->frameTime;
    p->velocityJump.setZero();
    p->reactions.swap(p->impulses);
    p->impulses.clear();
    for(auto& row:p->reactions) {
        row.value/=p->frameTime;
        row.normal/=p->frameTime;
    }
    p->frameTime=0.;
}

bool DynamicSurfaceContact::solveUnified(Vector& x,Vector& v,const Vector& priorVelocity,double h,
        const std::function<SparseMatrix(bool)>& projection,QString& reason) {
    constexpr double margin=2.e-8;
    const auto& o=p->o;
    unified::Step step;
    auto add=[&](const Object& a,const Object* b,const SurfaceContact& hit,
                 const SurfacePatch* patch=nullptr,double weight=1.) {
        auto& c=step.points.emplace_back();
        c.gap=hit.normal.dot(hit.pointA-hit.pointB);
        c.weight=weight;
        c.anchor.a=a.id;
        c.anchor.b=b?b->id:0;
        c.anchor.pair=patch?patch->index:-1;
        c.reach=std::max(1.e-6,.25*(patch?patch->lengthScale:p->minLength));
        c.mu=patch?patch->mu:o.frictionMu;
        if(o.contactStickSlip) c.staticMu=patch?patch->staticMu:o.staticFrictionMu;
        const double ratio=patch?patch->dampingRatio:(b?o.contactDampingRatio:p->groundRatio);
        c.prepare(p->size,hit.normal,ratio,p->restitution);
        // One common application point guarantees equal and opposite moments.
        const Vec3 point=b && a.solid ? Vec3(.5*(hit.pointA+hit.pointB)) : hit.pointA;
        auto bind=[&](const Object& object,double sign)->Vec3 {
            const Vec3 arm=point-object.pose.center;
            for(int d=0;d<3;++d) {
                const Vec3 dir=sign*c.axes.col(d);
                c.J[d].segment<3>(object.base)+=dir;
                if(object.solid)
                    c.J[d].segment<3>(object.base+3)+=object.axes.transpose()*arm.cross(dir);
            }
            return object.pose.rotation.transpose()*arm;
        };
        c.anchor.localA=bind(a,1.);
        if(b) c.anchor.localB=bind(*b,-1.);
    };
    for(auto& patch:p->pairs) {
        auto& a=patch.slave;
        auto& b=patch.master;
        a.update(x);
        b.update(x);
        const auto [R,t]=patch.relative(a.pose,b.pose);
        const auto world=[&](const Vec3& pt)->Vec3 {
            return b.pose.center+b.pose.rotation*(pt-patch.originB);
        };
        for(const auto& e:patch.surface->contacts(R,t,margin))
            add(a,&b,{world(e.a),world(e.b),b.pose.rotation*e.n},&patch,e.weight);
    }
    for(auto& a:p->solids) a.update(x);
    for(auto& a:p->nodes) a.update(x);
    for(std::size_t i=0;i<p->solids.size();++i) {
        const auto& a=p->solids[i];
        if(p->plane)
            for(const auto& pt:groundSurfaceContacts(a.shape,a.pose,p->z,margin))
                add(a,nullptr,pt);
        for(std::size_t j=i+1;j<p->solids.size();++j) {
            const auto& b=p->solids[j];
            if(p->exclude.contains(ordered(a.id,b.id))) continue;
            for(const auto& pt:rigidSurfaceContacts(a.shape,a.pose,b.shape,b.pose,margin))
                add(a,&b,pt);
        }
        for(const auto& node:p->nodes) {
            if(p->exclude.contains(ordered(a.id,node.id))) continue;
            for(const auto& pt:nodeSurfaceContacts(node.pose.center,a.shape,a.pose,margin))
                add(node,&a,pt);
        }
    }
    for(const auto& site:p->ground) {
        const double gap=site.position(x).z()-site.z;
        if(gap>margin) continue;
        auto& c=step.points.emplace_back();
        c.gap=gap;
        c.anchor.a=site.id;
        c.anchor.site=site.site;
        c.reach=1.e-6;
        c.mu=o.frictionMu;
        if(o.contactStickSlip) c.staticMu=o.staticFrictionMu;
        c.prepare(p->size,Vec3::UnitZ(),site.ratio,p->restitution);
        for(int d=0;d<3;++d) site.scatter(x,c.axes.col(d),c.J[d]);
    }
    if(!step.points.empty()) {
        // For a curved face the local tangent is valid only near the
        // witness. Reject an excessive free excursion before correcting it.
        for(const auto& c:step.points) {
            if(c.anchor.pair>=0 && c.gap < -std::max(1.e-6,.04*c.reach) &&
               h*c.J[0].dot(priorVelocity)>.5*c.gap) {
                reason=QStringLiteral("接触面试算穿透超出局部线性化范围，请检查初始间隙或减小步长。");
                return false;
            }
        }
        if(!step.solve(projection(false),v,priorVelocity,h,p->previous,
                       o.frictionRegularizationVelocity,reason)) return false;
        // Prescribed motions recover the smooth reaction at the corrected
        // pose. Use only the mass response of the external impulse for
        // those outputs: K*dq and C*dv are already in the smooth force.
        const SparseMatrix recovery=projection(true);
        Vector jump=h*step.rate;
        if(recovery.rows()) {
            Vector rhs=Vector::Zero(recovery.rows());
            for(const auto& c:step.points)
                for(int d=0;d<3;++d) rhs.head(p->size).noalias()+=c.impulse[d]*c.J[d];
            if(!unified::recoverImpulse(recovery,rhs,p->size,jump)) {
                reason=QStringLiteral("统一接触支座反力恢复失败，请检查冗余运动约束。");
                return false;
            }
        }
        x.head(p->size)+=step.correction;
        v.noalias()+=h*step.rate.head(p->size);
        if(!p->velocityJump.size()) p->velocityJump=Vector::Zero(step.rate.size());
        p->velocityJump+=jump;
    }
    // No trial history survives a rejected piece or an interval of flight.
    p->frameTime+=h;
    p->previous.clear();
    p->reductions+=step.reductions;
    p->loss+=std::max(0.,step.loss);
    p->impactEvents+=step.impacts;
    p->maxSweeps=std::max(p->maxSweeps,step.sweeps);
    auto& rows=p->impulses;
    int active=0;
    for(auto& c:step.points) {
        const double gap=c.gap+c.J[0].dot(step.correction);
        p->maxDepth=std::max(p->maxDepth,-gap);
        const double normal=c.impulse.x()/h;
        // A redundant corner may unload while the patch remains closed.
        // Keep the witness with zero impulse to avoid repeated restitution.
        if(normal<=0.) {
            if(gap<=margin) p->previous.push_back(c.anchor);
            continue;
        }
        ++active;
        // Relative normal work on newly impacting points, using accepted
        // endpoint velocities. Persistent reactions are excluded here.
        if(!c.persistent && c.J[0].dot(priorVelocity)<-1.e-3 && c.incoming.x()<-1.e-3)
            p->impactLoss-=.5*c.impulse.x()*(c.J[0].dot(priorVelocity)+c.J[0].dot(v));
        p->maxNormal=std::max(p->maxNormal,normal);
        if(c.persistent) ++p->warmStarts;
        auto& a=c.anchor;
        a.force=c.axes*c.impulse/h;
        // A separating impact is not a load to reuse on the next step.
        if(c.target>0.) {
            auto& row=p->previous.emplace_back(a);
            row.force.setZero();
        } else p->previous.push_back(a);
        auto row=std::find_if(rows.begin(),rows.end(),[&](const FrameForce& r){
            return r.a==a.a && r.b==a.b && r.pairIndex==a.pair;
        });
        if(row==rows.end()) {
            rows.push_back({FrameForce::Kind::Surface,a.a,a.b,a.pair});
            row=std::prev(rows.end());
        }
        row->value+=h*a.force;
        row->normal+=c.impulse.x();
    }
    p->maxPoints=std::max(p->maxPoints,active);
    return true;
}

void DynamicSurfaceContact::beginPiece() {
    if(!p->augmentedPairs) return;
    for(auto& patch:p->pairs) if(patch.augmented) {
        patch.iterate=patch.accepted;
        patch.rho=patch.stiffness;
        patch.error=0.;
    }
}

// Called only on a converged primal state. A retry starts afresh from
// accepted multipliers. Increase the local augmentation when inertia
// dominates the user's initial scale at short time steps.
bool DynamicSurfaceContact::augment() {
    if(!p->augmentedPairs) return false;
    bool repeat=false;
    for(auto& patch:p->pairs) if(patch.augmented && patch.error>augmentedGapTolerance) {
        patch.iterate=patch.trial;
        patch.rho=std::min(1.e15,8.*patch.rho);
        repeat=true;
    }
    if(repeat) ++p->augmentations;
    return repeat;
}

Vector DynamicSurfaceContact::force(const Vector& x,const Vector& v,double h,double slope,
                                   SparseMatrix* tangent,bool commit) {
    if(p->unified) {
        if(tangent) {tangent->resize(p->size,p->size); tangent->setZero();}
        return Vector::Zero(p->size);
    }
    for (auto& b:p->solids) b.update(x);
    for (auto& b:p->nodes) b.update(x);
    Vector force=Vector::Zero(p->size);
    std::vector<Triplet> triplets;
    std::vector<Anchor> next;
    std::vector<bool> used(p->history.size());
    int nActive=0;
    const bool record=commit || h==0.;
    if(commit) p->impacts.clear();
    if (record) p->reactions.clear();
    const auto process=[&](const Object& a,const Object* b,const SurfaceContact& pair,
                           const SurfacePatch* patch=nullptr,const surface3d::Sample* sample=nullptr,double lambda=0.,bool persistent=false) {
        const auto& o=p->o;
        const Vec3 n=pair.normal;
        const double gap=n.dot(pair.pointA-pair.pointB);
        const bool augmented=patch && patch->augmented;
        if (augmented ? lambda<=patch->rho*gap : gap>=0.) return;
        const int pairIndex=patch ? patch->index : -1;
        const double k=patch ? patch->stiffness : (b ? o.contactStiffness : p->groundK);
        const double width=patch ? std::clamp(2.e-5*patch->lengthScale,1.e-10,1.e-5)
            : (b ? std::max(1.e-10,std::min(1.e-5,1.e-4*p->minLength)) : p->groundWidth);
        const double ratio=patch ? patch->dampingRatio : (b ? o.contactDampingRatio : p->groundRatio);
        const Vec3 point=b && a.solid ? Vec3(0.5*(pair.pointA+pair.pointB)) : pair.pointA;
        std::array<int,12> indices;
        indices.fill(-1);
        std::vector<double> q(12), intercept(12), params(patch ? 28 : 18);
        Vector dir=Vector::Zero(p->size);
        const auto bind=[&](const Object& obj,int start,int offset,double sign)->Vec3 {
            const Vec3 arm=point-obj.pose.center;
            const Vec3 local=obj.pose.rotation.transpose()*arm;
            for (int i=0;i<(obj.solid?6:3);++i) {
                const int col=obj.base+i;
                indices[start+i]=col;
                q[start+i]=x[col];
                intercept[start+i]=v[col]-slope*x[col];
                dir[col]=sign*(i<3 ? n[i] : obj.axes.col(i-3).dot(arm.cross(n)));
            }
            for (int i=0;i<3;++i) params[offset+i]=local[i];
            return local;
        };
        const Vec3 localA=bind(a,0,0,1.);
        Vec3 localB=Vec3::Zero();
        if (b) localB=bind(*b,6,3,-1.);
        else for (int i=0;i<3;++i) params[3+i]=point[i]; // Fixed plane has zero q and velocity.
        const double mobility=ratio>0. ? p->inverseMass(dir) : 0.;
        const double c=mobility>1.e-12 ? 2.*ratio*std::sqrt(k/mobility) : 0.;
        const int idB=b ? b->id : -1;
        if (o.contactStickSlip) {
            double best=0.04*std::pow(a.shape.radius+(b ? b->shape.radius : 0.),2);
            int matched=-1;
            for (int i=0;i<int(p->history.size());++i) {
                const auto& old=p->history[i];
                if (used[i] || old.a!=a.id || old.b!=idB || old.pairIndex!=pairIndex || old.n.dot(n)<.9) continue;
                const double d=(old.armA-localA).squaredNorm()+(old.armB-localB).squaredNorm();
                if (d<best) {matched=i; best=d;}
            }
            if (matched>=0) {
                used[matched]=true;
                for (int i=0;i<3;++i) params[15+i]=p->history[matched].slip[i];
            }
        }
        for (int i=0;i<3;++i) params[6+i]=n[i];
        params[9]=gap; params[10]=k; params[11]=width; params[12]=c;
        params[13]=h; params[14]=slope;
        if (patch) {
            const Vec3 center=pair.pointA+sample->radius*n;
            const Vec3 localCenter=a.pose.rotation.transpose()*(center-a.pose.center);
            const Vec3 relative=b->pose.rotation.transpose()*(center-b->pose.center);
            const Vec3 localNormal=b->pose.rotation.transpose()*n;
            params[10]*=sample->weight;
            params[12]*=sample->weight;
            for (int i=0;i<3;++i) {
                params[i]=localCenter[i];
                params[3+i]=relative[i];
                params[6+i]=localNormal[i];
                params[22+i]=sample->tangent[i];
            }
            params[18]=sample->radius;
            params[19]=sample->dn;
            params[20]=patch->mu;
            params[21]=patch->staticMu;
            params[25]=lambda*sample->weight;
            params[26]=patch->rho*sample->weight;
            params[27]=augmented ? 1. : 0.;
        }
        const auto& kernel=patch ? p->surfaceKernel : p->kernel;
        const auto out=kernel(std::vector<DM>{DM(q),DM(intercept),DM(params)});
        const auto& f=out[0].nonzeros();
        const auto& jac=out[1].nonzeros();
        for (int i=0;i<12;++i) {
            if (indices[i]<0) continue;
            force[indices[i]]+=f[i];
            if (tangent) for (int j=0;j<12;++j)
                if (indices[j]>=0 && jac[i+12*j]!=0.)
                    triplets.emplace_back(indices[i],indices[j],jac[i+12*j]);
        }
        if (record) {
            // Sum all patches of this pair. Output order follows the ordered
            // pairs visited by each loop below, including explicit pair indices.
            auto& rows=p->reactions;
            const int other=b ? b->id : 0;
            if (rows.empty() || rows.back().a!=a.id || rows.back().b!=other ||
                rows.back().pairIndex!=pairIndex)
                rows.push_back({FrameForce::Kind::Surface,a.id,other,pairIndex});
            rows.back().value+=Vec3(f[0],f[1],f[2]);
            rows.back().normal+=double(out[3]);
        }
        if (commit) {
            const double normal=double(out[3]);
            p->maxDepth=std::max(p->maxDepth,-gap);
            if(augmented) {
                p->maxAugmentedDepth=std::max(p->maxAugmentedDepth,-gap);
                if(normal>0.) {
                    // Equivalent restitution of a damped normal half cycle.
                    const double e=ratio>=1. ? 0. : std::exp(-std::numbers::pi*ratio/std::sqrt(1.-ratio*ratio));
                    p->impacts.push_back({dir,e,normal,h,pairIndex,persistent});
                }
            }
            p->maxNormal=std::max(p->maxNormal,normal);
            if (normal>0.) {
                ++nActive;
                if (o.contactStickSlip) {
                    const auto& slip=out[2].nonzeros();
                    Vec3 accepted(slip[0],slip[1],slip[2]);
                    if (patch) accepted=b->pose.rotation.transpose()*accepted;
                    next.push_back({a.id,idB,pairIndex,localA,localB,n,accepted});
                }
            }
        }
    };
    for (auto& patch:p->pairs) {
        auto& a=patch.slave;
        auto& b=patch.master;
        a.update(x);
        b.update(x);
        const auto [R,t]=patch.relative(a.pose,b.pose);
        const auto world=[&](const Vec3& pt)->Vec3 {
            return b.pose.center+b.pose.rotation*(pt-patch.originB);
        };
        double margin=0.;
        std::vector<bool> used,previousUsed;
        if(patch.augmented) {
            // At short steps the inertial tangent scales as M/h². Keep the
            // augmentation commensurate so multiplier recovery does not lag
            // the normal acceleration by hundreds of integration steps.
            constexpr double inertiaFraction=.05;
            if(h>0.) patch.rho=std::max(patch.rho,std::min(1.e15,inertiaFraction*patch.massScale/(h*h)));
            patch.error=0.;
            patch.trial.clear();
            used.resize(patch.iterate.size());
            if(commit) previousUsed.resize(patch.accepted.size());
            for(const auto& pt:patch.iterate) margin=std::max(margin,pt.lambda/patch.rho);
        }
        for (const auto& e:patch.surface->contacts(R,t,margin)) {
            double lambda=0.;
            bool persistent=false;
            if(patch.augmented) {
                const Vec3 anchor=R.transpose()*(e.a-t);
                const double reach=std::max({8.*augmentedGapTolerance,4.*margin,.25*patch.lengthScale});
                lambda=matchAugmentedPoint(patch.iterate,used,anchor,e.b,reach);
                const double projected=std::max(0.,lambda-patch.rho*e.gap);
                patch.error=std::max(patch.error,std::abs(projected-lambda)/patch.rho);
                if(projected>0.) {
                    patch.trial.push_back({anchor,e.b,projected});
                    if(commit)
                        persistent=matchAugmentedPoint(patch.accepted,previousUsed,anchor,e.b,reach)>0.;
                }
            }
            process(a,&b,{world(e.a),world(e.b),b.pose.rotation*e.n},&patch,&e,lambda,persistent);
        }
        if(commit && patch.augmented) patch.accepted=patch.trial;
    }
    for (std::size_t i=0;i<p->solids.size();++i) {
        const auto& a=p->solids[i];
        if (p->plane)
            for (const auto& point:groundSurfaceContacts(a.shape,a.pose,p->z,0.))
                process(a,nullptr,point);
        for (std::size_t j=i+1;j<p->solids.size();++j) {
            const auto& b=p->solids[j];
            if (p->exclude.contains(ordered(a.id,b.id))) continue;
            for (const auto& point:rigidSurfaceContacts(a.shape,a.pose,b.shape,b.pose,0.))
                process(a,&b,point);
        }
        for (const auto& node:p->nodes) {
            if (p->exclude.contains(ordered(a.id,node.id))) continue;
            for (const auto& point:nodeSurfaceContacts(node.pose.center,a.shape,a.pose,0.))
                process(node,&a,point);
        }
    }
    if (tangent) {
        tangent->resize(p->size,p->size);
        tangent->setFromTriplets(triplets.begin(),triplets.end());
    }
    if (commit) {
        p->history=std::move(next);
        p->maxPoints=std::max(p->maxPoints,nActive);
    }
    return force;
}

bool DynamicSurfaceContact::hasAugmentedPairs() const { return p->augmentedPairs>0; }

bool DynamicSurfaceContact::hasClosingImpact(const Vector& previous) const {
    for(const auto& impact:p->impacts)
        if(impact.persistent || impact.normal.dot(previous)<=1.e-6) return true;
    return false;
}

// A newly active rigid constraint cannot carry an impulsive acceleration
// into the next Newmark predictor. Project the rates in the instantaneous
// constrained mass metric; this preserves all bilateral velocity constraints.
// The quadrature witnesses on a planar patch can be linearly dependent.
// Sequential sweeps avoid inverting a singular contact-space matrix.
void DynamicSurfaceContact::resolveImpact(const SparseMatrix& projection,const Vector& previous,
                                         Vector& velocity,Vector& acceleration) {
    SparseLUSolver solver;
    if (!unified::factor(projection, p->size, solver))
        throw std::runtime_error("增广接触冲击投影失败，请检查质量与运动约束。");
    std::vector<contact_rate::Mode> modes;
    for(const auto& impact:p->impacts) {
        const double closing=-impact.normal.dot(previous);
        if(!impact.persistent && closing< -1.e-6) continue;
        Vector rhs=Vector::Zero(projection.rows());
        rhs.head(p->size)=impact.normal;
        Vector solution;
        if (!unified::checkedSolve(projection, solver, rhs, solution))
            throw std::runtime_error("增广接触冲击速度投影未收敛。");
        const double mobility=impact.normal.dot(solution.head(p->size));
        if(mobility<=1.e-12) continue;
        // Replace the trial normal force in the velocity update with a
        // compression-only impulse. Keep the non-contact acceleration.
        const Vector contribution=impact.force*solution.head(p->size);
        const double gamma=p->o.integrator==DynamicIntegrator::HHTAlpha
            ? .5-std::clamp(p->o.hhtAlpha,-1./3.,0.) : p->o.newmarkGamma;
        velocity.noalias()-=(gamma*impact.h)*contribution;
        acceleration-=contribution;
        const double speed=impact.persistent ? 0. : std::max(0.,closing)*impact.restitution;
        modes.push_back({impact.normal,solution.head(p->size)/mobility,speed});
        // Restitution supplies the separating rate. Do not carry the impulse
        // as a static pressure on an opening face.
        if(speed>1.e-6)
            for(auto& patch:p->pairs) if(patch.index==impact.pairIndex) patch.accepted.clear();
    }
    if(modes.empty()) return;
    if(std::any_of(p->impacts.begin(),p->impacts.end(),[](const auto& i){return !i.persistent;}))
        ++p->impactEvents;
    contact_rate::project(modes,p->impacts.front().h,velocity,acceleration);
}

void DynamicSurfaceContact::summarize(std::vector<QString>& warnings) const {
    if(p->unified)
        warnings.push_back(QStringLiteral("统一接触：新冲击点 %1 次，持续接触复用 %2 次，单段最多 %3 轮，恢复目标降级 %4 次。新冲击点法向净耗能估计 %5 J。投影累计负功 %6 J（含持续接触数值耗散）。")
            .arg(p->impactEvents).arg(p->warmStarts).arg(p->maxSweeps).arg(p->reductions)
            .arg(p->impactLoss,0,'g',8).arg(p->loss,0,'g',8));
    if(p->augmentedPairs)
        warnings.push_back(QStringLiteral("增广拉格朗日面接触 %1 对，乘子更新 %2 次，已接受步最大嵌入 %3 mm，冲击投影 %4 次。")
            .arg(p->augmentedPairs).arg(p->augmentations).arg(1000.*p->maxAugmentedDepth,0,'g',6).arg(p->impactEvents));
    warnings.push_back((p->unified
        ? QStringLiteral("实体接触：最多同时受压 %1 点，单点峰值法向力 %2 N，线性化间隙最大残余穿透 %3 mm。")
        : QStringLiteral("实体接触：最多同时受压 %1 点，单点峰值法向力 %2 N，最大嵌入 %3 mm。"))
                       .arg(p->maxPoints).arg(p->maxNormal,0,'g',6).arg(1000.*p->maxDepth,0,'g',6));
}
} // namespace gt::analysis
