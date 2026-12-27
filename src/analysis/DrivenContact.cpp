#include "analysis/DrivenContact.h"
#include "analysis/SurfacePair.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/MechanismPlane.h"
#include "analysis/PlanePairContact.h"
#include "analysis/ProfileContactGeometry.h"

#include <Eigen/Geometry>
#include <casadi/casadi.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <stdexcept>

namespace gt::analysis {
namespace {
using V=math::Vector;
using V2=Eigen::Vector2d;
using V3=math::Vector3;
using Mat=math::Matrix;
using Array=QJsonArray;
using Obj=QJsonObject;
using SX=casadi::SX;
using DM=casadi::DM;

void require(bool condition,const char* message) {
    if (!condition) throw std::invalid_argument(message);
}

std::vector<V2> pointsFrom(const Array& points) {
    std::vector<V2> result;
    result.reserve(points.size());
    for(const auto& item:points) {
        const auto row=item.toArray();
        require(row.size()==2 && row[0].isDouble() && row[1].isDouble() &&
                std::isfinite(row[0].toDouble()) && std::isfinite(row[1].toDouble()),
                "轮廓点应为两个有限坐标，单位为 m。");
        result.emplace_back(row[0].toDouble(),row[1].toDouble());
    }
    return result;
}

const BodyRecord& bodyAt(const SolverTables& tables,int id) {
    for(const auto& body:tables.bodyRecords) if(body.nodeId==id) {
        require(body.solverType==3 && body.baseIndex>=0,"轮廓接触的两个物体都需要刚体自由度。");
        return body;
    }
    throw std::invalid_argument("轮廓接触引用了不存在的刚体。");
}
V3 origin(const BodyRecord& body) {
    V3 center=V3::Zero();
    for(const auto& v:body.initialActiveCoords) center+=v;
    return center/double(body.initialActiveCoords.size());
}

SX rotation(const SX& q,int start) {
    SX r=SX::eye(3);
    for(int k=0;k<3;++k) {
        const int i=(k+1)%3,j=(k+2)%3;
        const SX a=q(start+k);
        SX t=SX::eye(3);
        t(i,i)=cos(a); t(i,j)=-sin(a);
        t(j,i)=sin(a); t(j,j)=cos(a);
        r=SX::mtimes(r,t);
    }
    return r;
}

// p(q) is the roller centre in the reference frame of the rail. Build one
// small kinematic AD kernel per thread, independent of the number of knots.
// The two-body contribution follows from d(-F.dp), including the geometric
// stiffness of both rotating moment arms.
casadi::Function bodyKernel() {
    const SX q=SX::sym("q",12),r=SX::sym("arm",3);
    const auto a=rotation(q,3),b=rotation(q,9);
    SX d=SX::mtimes(a,r);
    for(int i=0;i<3;++i) d(i)+=q(i)-q(6+i);
    const SX p=SX::mtimes(b.T(),d);
    const SX j=SX::jacobian(p,q);
    std::vector<SX> out{SX::densify(p),SX::densify(j)};
    for(int i=0;i<3;++i) out.push_back(SX::densify(SX::jacobian(j(i,casadi::Slice()),q)));
    return casadi::Function("profile_kinematics",{q,r},out);
}

// Express the moving face in the master's material frame. Differentiate only
// this fixed-size rigid transform with CasADi, independently of triangle count.
casadi::Function affineKernel() {
    const SX q=SX::sym("q",12);
    const SX a=rotation(q,3),back=rotation(q,9).T();
    SX d=SX::zeros(3,1);
    for(int i=0;i<3;++i) d(i)=q(i)-q(6+i);
    const SX map=SX::reshape(SX::horzcat({SX::mtimes(back,d),SX::mtimes(back,a)}),12,1);
    const SX j=SX::jacobian(map,q);
    std::vector<SX> out{SX::densify(map),SX::densify(j)};
    for(int i=0;i<12;++i) out.push_back(SX::densify(SX::jacobian(j(i,casadi::Slice()),q)));
    return casadi::Function("face_kinematics",{q},out);
}

V3 rollerArm(const Obj& spec,const BodyRecord& body) {
    const auto site=std::find(body.activeSubnodeIds.begin(),body.activeSubnodeIds.end(),spec["rollerSite"].toInt());
    require(site!=body.activeSubnodeIds.end() || (!spec.contains("rollerSite") && spec.contains("center")),
            "从面或滚轮子节点必须属于指定刚体。");
    const V3 center=spec.contains("center") ? V3(plane_contact::coordinates(spec["center"]))
                                            : body.initialActiveCoords.at(site-body.activeSubnodeIds.begin());
    return center-origin(body);
}

struct Patch {
    int first,second,roller,rail,index;
    std::array<int,3> axes;
    V3 arm,ref,source,step=V3::Zero();
    V2 motion=V2::Zero(),previous=V2::Zero();
    bool hasPrevious=false;
    double k,radius,mu,slipWidth;
    std::shared_ptr<const ProfileContactGeometry> curve;
    std::vector<ProfileContactHit> accepted;
    std::shared_ptr<const plane_contact::Pair> faces;
    std::shared_ptr<const surface3d::Pair> surface;
    std::optional<plane_contact::Affine> lastMap;
};

// Each driven step builds a fresh equilibrium table, but its reference
// tracks are normally unchanged. Retain only the last set on this thread.
struct CachedTrack {
    Array points;
    int side=0;
    std::shared_ptr<const ProfileContactGeometry> geometry;
    Obj facePair;
    V3 originA=V3::Zero(),originB=V3::Zero();
    std::shared_ptr<const plane_contact::Pair> faces;
    std::shared_ptr<const surface3d::Pair> surface;
};
std::vector<Patch> patches(const SolverTables& tables) {
    std::vector<Patch> result;
    thread_local std::vector<CachedTrack> cache;
    cache.resize(tables.profileContacts.size());
    for(const auto& entry:tables.profileContacts) {
        const auto s=entry.toObject();
        Patch p;
        p.roller=s["roller"].toInt();p.rail=s["rail"].toInt();
        p.index=int(result.size());p.axes=mechanismAxes(s.value("plane"));
        const auto& a=bodyAt(tables,p.roller);
        const auto& b=bodyAt(tables,p.rail);
        p.first=a.baseIndex;p.second=b.baseIndex;
        p.arm=rollerArm(s,a);
        p.ref=origin(b);
        p.k=s["stiffness"].toDouble(1.e5);p.mu=s["mu"].toDouble();p.radius=s["radius"].toDouble();
        p.slipWidth=s.value("_slipWidth").toDouble(std::max(1.e-10,1.e-5*p.radius));
        auto& track=cache[p.index];
        if(s.contains("facePair") || s.contains("surfacePair")) {
            const bool surface=s.contains("surfacePair");
            const auto pair=s[surface?"surfacePair":"facePair"].toObject();
            const V3 originA=origin(a);
            if((surface?!track.surface:!track.faces) || track.facePair!=pair || track.originA!=originA || track.originB!=p.ref) {
                track={};
                if(surface) track.surface=std::make_shared<surface3d::Pair>(pair);
                else track.faces=std::make_shared<plane_contact::Pair>(pair,p.ref,originA);
                track.facePair=pair;track.originA=originA;track.originB=p.ref;
            }
            p.faces=track.faces;p.surface=track.surface;p.source=originA;
            if(s.contains("_motion")) p.step=plane_contact::coordinates(s["_motion"]);
            p.slipWidth=std::max(1.e-12,s.value("_slipWidth").toDouble(1.e-7));
            const auto saved=s["_previousMap"].toArray();
            if(saved.size()==12) {
                auto& map=p.lastMap.emplace();
                for(int j=0;j<12;++j) map.data()[j]=saved[j].toDouble();
            }
            result.push_back(std::move(p));
            continue;
        }
        const auto move=s["_motion"].toArray(),last=s["_previous"].toArray();
        if(move.size()==3) p.motion=V2(move[p.axes[0]].toDouble(),move[p.axes[1]].toDouble());
        if(last.size()==2) {
            p.previous=V2(last[0].toDouble(),last[1].toDouble());
            p.hasPrevious=true;
        }
        const auto xy=s["points"].toArray();
        const int side=s["side"].toInt(1);
        if(!track.geometry || track.side!=side || xy!=track.points)
            track={xy,side,std::make_shared<ProfileContactGeometry>(pointsFrom(xy),side)};
        p.curve=track.geometry;
        if(p.hasPrevious) p.accepted=p.curve->contacts(p.previous,p.radius,1.e-5*p.radius);
        result.push_back(std::move(p));
    }
    return result;
}

using LocalMatrix=Eigen::Matrix<double,12,12>;
using LocalVector=Eigen::Matrix<double,12,1>;
struct Response {
    LocalMatrix jac;
    LocalVector residual;
    V3 force;
    double normal;
};
Eigen::Matrix3d railRotation(const V& x,int start) {
    return (Eigen::AngleAxisd(x[start+3],V3::UnitX())*
            Eigen::AngleAxisd(x[start+4],V3::UnitY())*
            Eigen::AngleAxisd(x[start+5],V3::UnitZ())).toRotationMatrix();
}

Response evaluate(const Patch& p,const V& x,bool tangent) {
    static thread_local const auto kernel=bodyKernel();
    std::vector<double> q(12);
    for(int j=0;j<6;++j) {
        q[j]=x[p.first+j];q[j+6]=x[p.second+j];
    }
    if(p.faces || p.surface) {
        static thread_local const auto affine=affineKernel();
        const auto map=affine(std::vector<DM>{DM(q)});
        const Eigen::Map<const plane_contact::Affine> transform(map[0].ptr());
        const auto local=p.surface?
            p.surface->evaluate(transform,p.lastMap,p.source,p.ref,p.step,p.k,p.mu,p.slipWidth,tangent):
            p.faces->evaluate(transform,p.lastMap,p.k,p.mu,p.slipWidth,tangent);
        const Eigen::Map<const LocalMatrix> J(map[1].ptr());
        Response out;
        out.residual=J.transpose()*local.residual;
        out.jac.setZero();
        if(tangent) {
            out.jac.noalias()=J.transpose()*local.jac*J;
            for(int j=0;j<12;++j)
                out.jac+=local.residual[j]*Eigen::Map<const LocalMatrix>(map[j+2].ptr());
        }
        out.force=-out.residual.head<3>();
        out.normal=local.normal;
        return out;
    }
    auto data=kernel(std::vector<DM>{DM(q),DM(std::vector<double>{p.arm[0],p.arm[1],p.arm[2]})});
    const int u=p.axes[0],v=p.axes[1];
    const V3 world=Eigen::Map<const V3>(data[0].ptr())+p.ref;
    const V2 point(world[u],world[v]);
    const Eigen::Map<const Eigen::Matrix<double,3,12>> fullJ(data[1].ptr());
    Eigen::Matrix<double,2,12> J;
    J.row(0)=fullJ.row(u);J.row(1)=fullJ.row(v);
    V2 force=V2::Zero();
    Eigen::Matrix2d stiffness=Eigen::Matrix2d::Zero();
    double normal=0.;
    // At an initially tangent position a few nanometres of CAD rounding
    // must not let Newton jump through a preloaded guide. Choose the
    // closing-side tangent there, without applying any tensile force.
    const double touch=1.e-5*p.radius;
    auto hits=p.curve->continuingContacts(point,p.radius,p.accepted);
    if(tangent && hits.empty()) hits=p.curve->contacts(point,p.radius,touch);
    for(const auto& hit:hits) {
        if(hit.gap>touch || (hit.gap>=0. && !tangent)) continue;
        // U = k/2 * min(g,0)^2. Coulomb sliding opposes the
        // tangential increment. At the turnaround the two coincident
        // targets have distinct incoming and outgoing sliding limits.
        const V2 n=hit.normal,t(n.y(),-n.x());
        const double N=p.k*std::max(0.,-hit.gap);
        const bool prescribed=p.motion.squaredNorm()>1.e-30;
        const V2 slip=prescribed ? p.motion : p.hasPrevious ? V2(point-p.previous) : V2::Zero();
        const double eps=p.slipWidth;
        const double sign=std::tanh(t.dot(slip)/eps);
        const V2 direction=n-p.mu*sign*t;
        normal+=N;
        force+=N*direction;
        if(!tangent) continue;
        const auto dn=(hit.normalDerivative(p.radius)*t*t.transpose()).eval();
        Eigen::Matrix2d dt;
        dt.row(0)=dn.row(1);dt.row(1)=-dn.row(0);
        Eigen::RowVector2d ds=slip.transpose()*dt;
        if(!prescribed && p.hasPrevious) ds+=t.transpose();
        ds*=(1.-sign*sign)/eps;
        stiffness+=-p.k*direction*n.transpose()+N*(dn-p.mu*(sign*dt+t*ds));
    }
    Response out;
    out.residual=-J.transpose()*force;
    if(tangent) {
        const Eigen::Map<const LocalMatrix> hu(data[2+u].ptr()),hv(data[2+v].ptr());
        out.jac=-J.transpose()*stiffness*J-force[0]*hu-force[1]*hv;
    } else out.jac.setZero();
    V3 local=V3::Zero();local[u]=force.x();local[v]=force.y();
    out.force=railRotation(x,p.second)*local;
    out.normal=normal;
    return out;
}

template<class F>
void addTangent(const std::vector<Patch>& contacts,const V& x,F add) {
    for(const auto& p:contacts) {
        const auto a=evaluate(p,x,true);
        auto idx=[&](int i){return i<6?p.first+i:p.second+i-6;};
        for(int i=0;i<12;++i) for(int j=0;j<12;++j)
            if(a.jac(i,j)!=0.) add(idx(i),idx(j),a.jac(i,j));
    }
}
} // namespace

void validateDrivenContactOptions(const Obj& options) {
    for(auto it=options.begin();it!=options.end();++it)
        require((it.key()=="pulleys" || it.key()=="profileContacts") && it.value().isArray(),
                "轮廓设置仅接受 profileContacts 和 pulleys 数组。");
    std::set<int> cables;
    for(const auto& entry:options["pulleys"].toArray()) {
        const auto s=entry.toObject();
        mechanismAxes(s.value("plane"));
        for(auto it=s.begin();it!=s.end();++it)
            require(QStringList{"elementId","plane","side","radius"}.contains(it.key()),"未知滑轮字段。");
        const int id=s["elementId"].toInt();
        require(id>0 && cables.insert(id).second && s["radius"].toDouble()>0. &&
                (!s.contains("side") || std::abs(s["side"].toInt())==1),"滑轮索编号、半径或方向无效。");
    }
    for(const auto& entry:options["profileContacts"].toArray()) {
        const auto s=entry.toObject();
        mechanismAxes(s.value("plane"));
        for(auto it=s.begin();it!=s.end();++it)
            require(QStringList{"roller","rail","rollerSite","plane","points","radius","side","mu","stiffness",
                                "center","facePair","surfacePair","pick","dampingRatio"}.contains(it.key()),
                    "未知轮廓字段。");
        const auto a=s["roller"].toInt(),b=s["rail"].toInt();
        const int side=s.contains("side")?s["side"].toInt():1;
        const bool hasCenter=s.contains("rollerSite") ? s["rollerSite"].toInt()>0 : s.contains("center");
        const double ratio=s.contains("dampingRatio") ? s["dampingRatio"].toDouble(-1.) : 0.;
        require(a>0 && b>0 && a!=b && hasCenter && ratio>=0. && ratio<=5. &&
                (!s.contains("stiffness") || s["stiffness"].toDouble()>0.) &&
                (!s.contains("pick") || s["pick"].isObject()) &&
                (!s.contains("mu") || s["mu"].toDouble(-1.)>=0.) && (side==1 || side==-1),
                "请检查轮廓两侧的刚体、滚轮子节点、工作面方向及接触参数。");
        if(s.contains("center")) (void)plane_contact::coordinates(s["center"]);
        if(s.contains("surfacePair")) {
            require(!s.contains("facePair") && !s.contains("points"),"接触对只能指定一种面几何。");
            (void)surface3d::Pair(s["surfacePair"].toObject());
        } else if(s.contains("facePair")) {
            require(ratio==0.,"面面接触不支持法向阻尼比，请使用滚轮轮廓接触或删除 dampingRatio。");
            (void)plane_contact::Pair(s["facePair"].toObject(),V3::Zero(),V3::Zero());
        } else {
            require(s["radius"].toDouble()>0.,"滚轮半径应为正数。");
            const ProfileContactGeometry curve(pointsFrom(s["points"].toArray()),side);
        }
    }
}

void setDrivenContactReference(Obj& options,const SolverTables& tables,const V& x) {
    Array tracks;
    for(const auto& raw:options.value("profileContacts").toArray()) {
        auto s=raw.toObject();
        const auto& a=bodyAt(tables,s.value("roller").toInt());
        const auto& b=bodyAt(tables,s.value("rail").toInt());
        require(x.size()>=std::max(a.baseIndex,b.baseIndex)+6,
                "轮廓接触的滚轮中心或刚体状态无效。");
        const auto axes=mechanismAxes(s.value("plane"));
        const V3 arm=rollerArm(s,a);
        if(options.contains("_slipWidth")) s["_slipWidth"]=options.value("_slipWidth");
        if(s.contains("facePair") || s.contains("surfacePair")) {
            const Eigen::Matrix3d back=railRotation(x,b.baseIndex).transpose();
            plane_contact::Affine map;
            map.col(0)=back*(x.segment<3>(a.baseIndex)-x.segment<3>(b.baseIndex));
            map.rightCols<3>()=back*railRotation(x,a.baseIndex);
            Array saved;
            for(int j=0;j<12;++j) saved.append(map.data()[j]);
            s["_previousMap"]=saved;
            if(s.contains("_increment")) {
                const V3 delta=back*plane_contact::coordinates(s["_increment"]);
                s["_motion"]=Array{delta[0],delta[1],delta[2]};
            }
            tracks.append(s);
            continue;
        }
        const V3 world=x.segment<3>(a.baseIndex)+railRotation(x,a.baseIndex)*arm;
        const Eigen::Matrix3d back=railRotation(x,b.baseIndex).transpose();
        const V3 local=origin(b)+back*(world-x.segment<3>(b.baseIndex));
        s["_previous"]=Array{local[axes[0]],local[axes[1]]};
        const auto inc=s.value("_increment").toArray();
        if(inc.size()==3) {
            const V3 v=back*V3(inc[0].toDouble(),inc[1].toDouble(),inc[2].toDouble());
            s["_motion"]=Array{v[0],v[1],v[2]};
        }
        tracks.append(s);
    }
    if(!tracks.empty()) options["profileContacts"]=tracks;
}

void addDrivenContact(CasadiEquilibriumSystem& system,const SolverTables& tables) {
    if(tables.profileContacts.empty()) return;
    const auto tracks=std::make_shared<std::vector<Patch>>(patches(tables));
    system.residualFunction=[tracks,base=system.residualFunction](const V& x) {
        V residual=base(x);
        for(const auto& p:*tracks) {
            const auto local=evaluate(p,x,false);
            residual.segment<6>(p.first)+=local.residual.head<6>();
            residual.segment<6>(p.second)+=local.residual.tail<6>();
        }
        return residual;
    };
    system.jacobianFunction=[tracks,base=system.jacobianFunction](const V& x) {
        Mat J=base(x);
        addTangent(*tracks,x,[&](int i,int j,double v){J(i,j)+=v;});
        return J;
    };
    if(system.sparseJacobianFunction)
        system.sparseJacobianFunction=[tracks,base=system.sparseJacobianFunction](const V& x) {
            math::SparseMatrix J=base(x);
            addTangent(*tracks,x,[&](int i,int j,double v){J.coeffRef(i,j)+=v;});
            J.makeCompressed();return J;
        };
}

std::vector<FrameForce> profileReactions(const SolverTables& tables,const V& q) {
    std::vector<FrameForce> result;
    for(const auto& p:patches(tables)) {
        const auto local=evaluate(p,q,false);
        result.push_back({FrameForce::Kind::Surface,p.roller,p.rail,p.index,local.force,local.normal});
    }
    return result;
}

} // namespace gt::analysis
