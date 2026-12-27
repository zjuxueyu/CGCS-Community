#include "analysis/DynamicSurfaceContact.h"
#include "analysis/RigidContactGeometry.h"
#include "analysis/ContactLaw.h"
#include "analysis/ProfileContactGeometry.h"
#include "analysis/SurfacePair.h"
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

casadi::Function buildKernel(const DynamicAnalysisOptions& o, bool profile=false) {
    // Evaluate a local two-body patch. Inactive columns (plane, translational
    // node) are eliminated on scatter. The two tractions act at the SAME
    // spatial point so their resultant force and moment cancel exactly.
    const SX q=SX::sym("q",12), b=SX::sym("velocity_intercept",12);
    const SX p=SX::sym("point_data",profile ? 25 : 18);
    const SX a=q(Slice(0,3)), rail=q(Slice(6,9));
    const SX ra=q(Slice(3,6)), rb=q(Slice(9,12));
    const SX k=p(10), width=p(11);
    SX n=p(Slice(6,9)), J, gap;
    if (!profile) {
        const SX delta=a+rotate(ra,p(Slice(0,3)))-rail-rotate(rb,p(Slice(3,6)));
        J=SX::jacobian(delta,q);
        gap=SX::dot(n,delta)+p(9);
    } else {
        // Reproject the centre at every trial pose. At this point the following
        // jet has the exact value, gradient and curvature of the signed distance
        // to the active spline branch. Its extrusion-axis derivative is zero.
        const SX center=a+rotate(ra,p(Slice(0,3)));
        const SX dx=rotate(rb,center-rail,true)-p(Slice(3,6));
        const SX tangent=p(Slice(22,25));
        const SX ds=SX::dot(tangent,dx), dn=p(19);
        gap=p(9)+SX::dot(n,dx)+.5*dn*ds*ds;
        n=rotate(rb,n+dn*ds*tangent);
        const SX point=center-(p(18)+.5*gap)*n;
        // The velocity of a material point is not that of the moving witness.
        // Differentiate with material offsets fixed, then evaluate them at the
        // witness so the Newton tangent includes its motion and the changing arm.
        const SX arms=SX::sym("arms",6);
        const SX delta=a+rotate(ra,arms(Slice(0,3)))-rail-rotate(rb,arms(Slice(3,6)));
        const SX offsets=SX::vertcat({rotate(ra,point-a,true),rotate(rb,point-rail,true)});
        J=substitute(SX::jacobian(delta,q),arms,offsets);
    }
    const SX v=SX::mtimes(J,b+p(14)*q);
    // Compact unilateral penalty, C1 compression from zero up to width.
    // It has exactly zero energy and damping outside the contact patch.
    const SX depth=SX::if_else(gap<0.,-gap,SX(0.));
    const SX u=depth/width;
    const SX compression=SX::if_else(depth<width,.5*depth*u,depth-.5*width);
    const SX weight=SX::if_else(depth<width,u,SX(1.));
    const SX energy=.5*k*compression*compression;
    const SX elastic=k*compression*weight;
    const SX trial=elastic-p(12)*weight*weight*SX::dot(v,n);
    const SX total=SX::if_else(trial>0.,trial,SX(0.));
    const SX mu=profile ? SX(p(20)) : SX(o.frictionMu);
    const SX staticMu=profile ? SX(p(21)) : SX(o.staticFrictionMu>0. ? o.staticFrictionMu : o.frictionMu);
    const SX prior=profile ? rotate(rb,p(Slice(15,18))) : SX(p(Slice(15,18)));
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

struct Profile {
    int index;
    std::shared_ptr<const ProfileContactGeometry> curve;
    Object roller, rail;
    Vec3 center; // initial local offset from the roller reference point
    double radius, stiffness, dampingRatio, mu, staticMu;
    std::array<int,3> plane;
    std::vector<ProfileContactHit> accepted;
    std::shared_ptr<const surface3d::Pair> surface;
    Vec3 originA=Vec3::Zero(),originB=Vec3::Zero();
    std::pair<Eigen::Matrix3d,Vec3> relative(const RigidContactPose& a,const RigidContactPose& b) const {
        const Eigen::Matrix3d R=b.rotation.transpose()*a.rotation;
        return {R,originB+b.rotation.transpose()*(a.center-b.center)-R*originA};
    }
};

Profile readProfile(const QJsonObject& data, int index, const SolverTables& tables,
                    const DynamicAnalysisOptions& options) {
    const auto fail=[&](const char* reason) {
        throw std::invalid_argument(QStringLiteral("profileContacts[%1]: %2").arg(index).arg(reason).toStdString());
    };
    auto number=[&](const QJsonValue& value) {
        if (!value.isDouble() || !std::isfinite(value.toDouble())) fail("expected a finite number");
        return value.toDouble();
    };
    auto body=[&](int id, Vec3& reference,Vec3* siteCenter=nullptr) {
        const auto record=std::find_if(tables.bodyRecords.begin(),tables.bodyRecords.end(),
            [&](const auto& b){ return b.nodeId==id; });
        if (id<=0 || record==tables.bodyRecords.end() || record->baseIndex<0 ||
            record->solverType!=3 || record->initialActiveCoords.size()<3)
            fail("rail and roller must be existing 6-DOF bodies with three non-collinear active anchors");
        if (siteCenter && data.contains("rollerSite")) {
            const int idSite=data["rollerSite"].toInt();
            const auto& ids=record->activeSubnodeIds;
            const auto site=std::find(ids.cbegin(),ids.cend(),idSite);
            if (idSite<=0 || site==ids.cend() || std::size_t(site-ids.cbegin())>=record->initialActiveCoords.size())
                fail("rollerSite must be an active site on the roller body");
            *siteCenter=record->initialActiveCoords.at(site-ids.cbegin());
        }
        reference.setZero();
        for (const auto& point:record->initialActiveCoords) reference+=point;
        reference/=double(record->initialActiveCoords.size());
        Object result;
        result.id=id;
        result.base=record->baseIndex;
        result.solid=true;
        return result;
    };
    Vec3 railOrigin, rollerOrigin, center=Vec3::Zero();
    auto rail=body(data["rail"].toInt(),railOrigin);
    auto roller=body(data["roller"].toInt(),rollerOrigin,&center);
    if (rail.id==roller.id) fail("rail and roller must be different bodies");
    const auto pair=data["surfacePair"].toObject();
    const double radius=data.contains("surfacePair")?pair["slave"].toObject()["radius"].toDouble(.01):
        number(data["radius"]);
    const int side=data.contains("side") ? data["side"].toInt() : 1;
    const double k=data.contains("stiffness") ? number(data["stiffness"]) : options.contactStiffness;
    const double ratio=data.contains("dampingRatio") ? number(data["dampingRatio"]) : options.contactDampingRatio;
    const double mu=data.contains("mu") ? number(data["mu"]) : options.frictionMu;
    const double staticMu=data.contains("mu") || options.staticFrictionMu<=0. ? mu : options.staticFrictionMu;
    if (radius<=0. || k<=0. || ratio<0. || ratio>5. || mu<0. || mu>10. || (side!=1 && side!=-1))
        fail("invalid radius, stiffness, dampingRatio, mu or side");
    const auto plane=mechanismAxes(data.value("plane"));
    // An explicit center may be offset from the referenced material site.
    if (data.contains("center")) {
        const auto c=data["center"].toArray();
        if (c.size()!=3) fail("center must contain three coordinates in metres");
        center=Vec3(number(c[0]),number(c[1]),number(c[2]));
    } else if (!data.contains("rollerSite")) {
        fail("provide rollerSite or center");
    }
    const Vec3 offset=center-rollerOrigin;
    roller.shape.radius=offset.norm()+radius;
    if(data.contains("surfacePair")) {
        const auto bound=[](const QJsonObject& face,const Vec3& origin){
            double r=0.;
            for(const auto& xyz:face["triangles"].toArray())
                r=std::max(r,(plane_contact::coordinates(xyz)-origin).norm());
            if(face.value("center").isArray()) r=std::max(r,(plane_contact::coordinates(face["center"])-origin).norm()+
                                                          face["radius"].toDouble());
            return r;
        };
        rail.shape.radius=bound(pair["master"].toObject(),railOrigin);
        roller.shape.radius=bound(pair["slave"].toObject(),rollerOrigin);
        return {index,nullptr,std::move(roller),std::move(rail),offset,radius,k,ratio,mu,staticMu,plane,{},
                std::make_shared<surface3d::Pair>(pair),rollerOrigin,railOrigin};
    }
    const auto samples=data["points"].toArray();
    std::vector<Eigen::Vector2d> points;
    points.reserve(samples.size());
    for (const auto& value:samples) {
        const auto uv=value.toArray();
        if (uv.size()!=2) fail("points must contain ordered plane coordinates in metres");
        points.emplace_back(number(uv[0])-railOrigin[plane[0]],number(uv[1])-railOrigin[plane[1]]);
        rail.shape.radius=std::max(rail.shape.radius,points.back().norm());
    }
    // The profile extends along the rail's third local axis. Include the initial
    // out-of-plane arm when bounding its rotational contribution to mobility.
    rail.shape.radius=std::hypot(rail.shape.radius,center[plane[2]]-railOrigin[plane[2]]);
    return {index,std::make_shared<ProfileContactGeometry>(points,side),std::move(roller),std::move(rail),offset,
            radius,k,ratio,mu,staticMu,plane,{}};
}

struct Anchor {
    int a,b,profile;
    Vec3 armA,armB,n,slip;
};
using BodyPair=std::pair<int,int>;
BodyPair ordered(int a,int b) {return {std::min(a,b),std::max(a,b)};}
} // namespace

struct DynamicSurfaceContact::Impl {
    const DynamicAnalysisOptions& o;
    casadi::Function kernel,profileKernel;
    std::vector<Object> solids,nodes;
    std::vector<Profile> profiles;
    std::set<BodyPair> exclude;
    std::vector<Anchor> history;
    std::vector<FrameForce> reactions;
    bool plane=false;
    double z=0., groundK=0., groundWidth=0., groundRatio=0.;
    double minLength=std::numeric_limits<double>::infinity();
    double maxDepth=0., maxNormal=0.;
    int maxPoints=0;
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
    const auto profiles=o.robotDynamics.value("profileContacts");
    if (!profiles.isUndefined() && !profiles.isArray())
        throw std::invalid_argument("robotDynamics.profileContacts must be an array");
    // Face pairs and time-driven tracks already enter through the equilibrium
    // operator. Never add an automatic hull response for the same two bodies.
    for (const auto& value:t.profileContacts) {
        const auto row=value.toObject();
        p->exclude.insert(ordered(row["roller"].toInt(),row["rail"].toInt()));
    }
    int index=0;
    for (const auto& value:profiles.toArray()) {
        const auto row=value.toObject();
        const int profileIndex=index++;
        if (row.contains("facePair")) continue;
        auto& profile=p->profiles.emplace_back(readProfile(row,profileIndex,t,o));
        p->exclude.insert(ordered(profile.roller.id,profile.rail.id));
        p->minLength=std::min(p->minLength,2.*profile.radius);
    }
    if (!p->profiles.empty()) {
        p->profileKernel=buildKernel(o,true);
        const auto count=std::count_if(p->profiles.begin(),p->profiles.end(),[](const Profile& s){return bool(s.surface);});
        warnings.push_back(QStringLiteral("启用 %1 个通用面面接触、%2 个随体平面轮廓接触，已排除同对刚体的自动凸包碰撞。")
            .arg(count).arg(p->profiles.size()-count));
    }
    // Model-defined profiles work even when automatic collision is off.
    if (!o.rigidBodyContact) return;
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
    if (p->solids.empty() && p->profiles.empty() && t.profileContacts.isEmpty() && disabledCount==0)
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
    warnings.push_back(QStringLiteral("外形接触：%1 个凸体，%2 个结构节点，%3；运动副过滤%4，显式接触单元优先。")
        .arg(int(p->solids.size())).arg(int(p->nodes.size()))
        .arg(p->plane ? QStringLiteral("刚体由外形接地") : QStringLiteral("无实体地面"))
        .arg(o.excludeJointContacts ? QStringLiteral("开启") : QStringLiteral("关闭")));
}

double DynamicSurfaceContact::initialize(const SparseMatrix& mass,const SparseMatrix& projection,
        std::vector<QString>& warnings) {
    p->size=int(mass.rows());
    if (p->solids.empty() && p->profiles.empty()) return 0.;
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
    for (const auto& profile:p->profiles)
        rate2+=profile.stiffness*(bound(profile.roller)+bound(profile.rail))*std::pow(std::max(1.,profile.dampingRatio),2);
    if (!(rate2>0.)) return 0.;
    return 2.*std::numbers::pi/(std::max(4,p->o.contactStepsPerPeriod)*std::sqrt(rate2));
}

bool DynamicSurfaceContact::needsSubdivision(const Vector& v,double h) const {
    double speed=0.;
    for (const auto& s:p->solids)
        speed=std::max(speed,v.segment<3>(s.base).norm()+s.shape.radius*v.segment<3>(s.base+3).lpNorm<1>());
    for (const auto& node:p->nodes) speed=std::max(speed,v.segment<3>(node.base).norm());
    for (const auto& profile:p->profiles) {
        double relativeBound=0.;
        for (const auto* obj:{&profile.roller,&profile.rail})
            relativeBound+=v.segment<3>(obj->base).norm()+obj->shape.radius*v.segment<3>(obj->base+3).lpNorm<1>();
        if (relativeBound*h>.25*profile.radius) return true;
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
    for(const auto& pair:p->profiles) if(pair.surface) {
        const auto [r0,t0]=pair.relative(pose(pair.roller,start),pose(pair.rail,start));
        const auto [r1,t1]=pair.relative(pose(pair.roller,end),pose(pair.rail,end));
        const double f=pair.surface->impactFraction(r0,t0,r1,t1);
        // A resolved small step already includes the pressure of the closing
        // face. Splitting it again at its trial TOI would recursively chase
        // the change in the trajectory caused by that same pressure.
        const double travel=((r1-r0)*pair.originA+t1-t0).norm()
                            +(r1-r0).norm()*pair.roller.shape.radius;
        if(f<first) {
            if(travel<=.1*pair.radius && !pair.surface->contacts(r1,t1).empty()) continue;
            first=f;
        } else if(f==1. && travel>.1*pair.radius && first>.5) {
            // A sweep starting at the preceding impact returns no NEW
            // event. Resolve fast inward motion before the slave can pass
            // right through the master in the remaining part of the step.
            for(const auto& hit:pair.surface->contacts(r0,t0,1.e-9)) {
                const Vec3 endPoint=r1*(r0.transpose()*(hit.a-t0))+t1;
                if(hit.n.dot(endPoint-hit.a)<-.05*pair.radius) {first=.5;break;}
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
                if(travel<=.1*scale && !rigidSurfaceContacts(a.shape,a1,b.shape,b1,0.).empty()) continue;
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

Vector DynamicSurfaceContact::force(const Vector& x,const Vector& v,double h,double slope,
                                   SparseMatrix* tangent,bool commit) {
    for (auto& b:p->solids) b.update(x);
    for (auto& b:p->nodes) b.update(x);
    Vector force=Vector::Zero(p->size);
    std::vector<Triplet> triplets;
    std::vector<Anchor> next;
    std::vector<bool> used(p->history.size());
    int nActive=0;
    const bool record=commit || h==0.;
    if (record) p->reactions.clear();
    const auto process=[&](const Object& a,const Object* b,const SurfaceContact& pair,
                           const Profile* profile=nullptr, double dn=0.,const surface3d::Sample* sample=nullptr) {
        const auto& o=p->o;
        const Vec3 n=pair.normal;
        const double gap=n.dot(pair.pointA-pair.pointB);
        if (gap>=0.) return;
        const int profileId=profile ? profile->index : -1;
        const double k=profile ? profile->stiffness : (b ? o.contactStiffness : p->groundK);
        const double width=profile ? std::clamp(2.e-5*profile->radius,1.e-10,1.e-5)
            : (b ? std::max(1.e-10,std::min(1.e-5,1.e-4*p->minLength)) : p->groundWidth);
        const double ratio=profile ? profile->dampingRatio : (b ? o.contactDampingRatio : p->groundRatio);
        const Vec3 point=b && a.solid ? Vec3(0.5*(pair.pointA+pair.pointB)) : pair.pointA;
        std::array<int,12> indices;
        indices.fill(-1);
        std::vector<double> q(12), intercept(12), params(profile ? 25 : 18);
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
                if (used[i] || old.a!=a.id || old.b!=idB || old.profile!=profileId || old.n.dot(n)<.9) continue;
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
        if (profile) {
            const Vec3 center=sample ? Vec3(pair.pointA+sample->radius*n) :
                Vec3(a.pose.center+a.pose.rotation*profile->center);
            const Vec3 localCenter=sample?Vec3(a.pose.rotation.transpose()*(center-a.pose.center)):profile->center;
            if(sample) {
                params[10]*=sample->weight;
                params[12]*=sample->weight;
            }
            const Vec3 relative=b->pose.rotation.transpose()*(center-b->pose.center);
            const Vec3 localNormal=b->pose.rotation.transpose()*n;
            for (int i=0;i<3;++i) {
                params[i]=localCenter[i];
                params[3+i]=relative[i];
                params[6+i]=localNormal[i];
            }
            params[18]=sample?sample->radius:profile->radius;
            params[19]=dn;
            params[20]=profile->mu;
            params[21]=profile->staticMu;
            const auto& plane=profile->plane;
            params[22+plane[0]]=-localNormal[plane[1]];
            params[22+plane[1]]= localNormal[plane[0]];
            if(sample) for(int i=0;i<3;++i) params[22+i]=sample->tangent[i];
        }
        const auto& kernel=profile ? p->profileKernel : p->kernel;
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
            // pairs visited by each loop below, including profile identities.
            auto& rows=p->reactions;
            const int other=b ? b->id : 0;
            if (rows.empty() || rows.back().a!=a.id || rows.back().b!=other ||
                rows.back().profile!=profileId)
                rows.push_back({FrameForce::Kind::Surface,a.id,other,profileId});
            rows.back().value+=Vec3(f[0],f[1],f[2]);
            rows.back().normal+=double(out[3]);
        }
        if (commit) {
            const double normal=double(out[3]);
            p->maxDepth=std::max(p->maxDepth,-gap);
            p->maxNormal=std::max(p->maxNormal,normal);
            if (normal>0.) {
                ++nActive;
                if (o.contactStickSlip) {
                    const auto& slip=out[2].nonzeros();
                    Vec3 accepted(slip[0],slip[1],slip[2]);
                    if (profile) accepted=b->pose.rotation.transpose()*accepted;
                    next.push_back({a.id,idB,profileId,localA,localB,n,accepted});
                }
            }
        }
    };
    for (auto& profile:p->profiles) {
        auto& a=profile.roller;
        auto& b=profile.rail;
        a.update(x);
        b.update(x);
        if(profile.surface) {
            const auto [R,t]=profile.relative(a.pose,b.pose);
            const auto world=[&](const Vec3& pt)->Vec3 {
                return b.pose.center+b.pose.rotation*(pt-profile.originB);
            };
            for(const auto& e:profile.surface->contacts(R,t))
                process(a,&b,{world(e.a),world(e.b),b.pose.rotation*e.n},&profile,e.dn,&e);
            continue;
        }
        const Vec3 center=a.pose.center+a.pose.rotation*profile.center;
        const Vec3 local=b.pose.rotation.transpose()*(center-b.pose.center);
        const int first=profile.plane[0], second=profile.plane[1];
        const Eigen::Vector2d uv(local[first],local[second]);
        auto hits=profile.curve->continuingContacts(uv,profile.radius,profile.accepted);
        for (const auto& hit:hits) {
            Vec3 normal=Vec3::Zero(), localPoint=local;
            normal[first]=hit.normal.x();
            normal[second]=hit.normal.y();
            localPoint[first]=hit.point.x();
            localPoint[second]=hit.point.y();
            const Vec3 n=b.pose.rotation*normal;
            const Vec3 surface=b.pose.center+b.pose.rotation*localPoint;
            process(a,&b,{center-profile.radius*n,surface,n},&profile,hit.normalDerivative(profile.radius));
        }
        if (commit) profile.accepted=std::move(hits);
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

void DynamicSurfaceContact::summarize(std::vector<QString>& warnings) const {
    warnings.push_back(QStringLiteral("实体接触：最多同时受压 %1 点，单点峰值法向力 %2 N，最大嵌入 %3 mm。")
                       .arg(p->maxPoints).arg(p->maxNormal,0,'g',6).arg(1000.*p->maxDepth,0,'g',6));
}
} // namespace gt::analysis
