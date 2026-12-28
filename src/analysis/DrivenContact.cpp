#include "analysis/DrivenContact.h"
#include "analysis/ContactPairSet.h"
#include "analysis/SurfacePair.h"
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/MechanismPlane.h"
#include "analysis/PlanePairContact.h"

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
using V3=math::Vector3;
using Mat=math::Matrix;
using Array=QJsonArray;
using Obj=QJsonObject;
using SX=casadi::SX;
using DM=casadi::DM;

void require(bool condition,const char* message) {
    if (!condition) throw std::invalid_argument(message);
}

const BodyRecord& bodyAt(const SolverTables& tables,int id) {
    for(const auto& body:tables.bodyRecords) if(body.nodeId==id) {
        require(body.solverType==3 && body.baseIndex>=0 && body.initialActiveCoords.size()>=3,"面面接触的两个物体都需要刚体自由度。");
        return body;
    }
    throw std::invalid_argument("面面接触引用了不存在的刚体。");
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

struct Patch {
    int first,second,slave,master,index;
    V3 ref,source,step=V3::Zero();
    double k,mu,slipWidth;
    std::shared_ptr<const plane_contact::Pair> faces;
    std::shared_ptr<const surface3d::Pair> surface;
    std::optional<plane_contact::Affine> lastMap;
    std::optional<AugmentedPoints> multipliers;
};

// A driven step gets a fresh equilibrium table but reuses the same local
// triangles. Keep only the last batch of geometry on this thread.
struct CachedPair {
    Obj geometry;
    V3 originA=V3::Zero(),originB=V3::Zero();
    std::shared_ptr<const plane_contact::Pair> faces;
    std::shared_ptr<const surface3d::Pair> surface;
};
std::vector<Patch> patches(const SolverTables& tables) {
    std::vector<Patch> result;
    thread_local std::vector<CachedPair> cache;
    cache.resize(tables.surfaceContacts.size());
    ContactPairSet seen;
    int index = 0;
    for(const auto& entry:tables.surfaceContacts) {
        const int pairIndex = index++;
        const auto s=asSpatialContact(entry.toObject());
        if (!seen.insert(s)) continue;
        Patch p;
        if(usesAugmentedContact(s)) p.multipliers=readAugmentedPoints(s);
        p.slave=s["slaveBody"].toInt();p.master=s["masterBody"].toInt();
        p.index=pairIndex;
        const auto& a=bodyAt(tables,p.slave);
        const auto& b=bodyAt(tables,p.master);
        p.first=a.baseIndex;p.second=b.baseIndex;
        p.source=origin(a);p.ref=origin(b);
        p.k=s["stiffness"].toDouble(1.e5);p.mu=s["mu"].toDouble();
        p.slipWidth=std::max(1.e-12,s.value("_slipWidth").toDouble(1.e-7));
        auto& cached=cache[p.index];
        const bool surface=s.contains("surfacePair");
        require(surface!=s.contains("facePair"),"每个接触对必须且只能指定一种面几何。");
        const auto pair=s[surface?"surfacePair":"facePair"].toObject();
        if((surface?!cached.surface:!cached.faces) || cached.geometry!=pair ||
           cached.originA!=p.source || cached.originB!=p.ref) {
            cached={};
            if(surface) cached.surface=std::make_shared<surface3d::Pair>(pair);
            else cached.faces=std::make_shared<plane_contact::Pair>(pair,p.ref,p.source);
            cached.geometry=pair;cached.originA=p.source;cached.originB=p.ref;
        }
        p.faces=cached.faces;p.surface=cached.surface;
        if(s.contains("_motion")) p.step=plane_contact::coordinates(s["_motion"]);
        const auto saved=s["_previousMap"].toArray();
        if(saved.size()==12) {
            auto& map=p.lastMap.emplace();
            for(int j=0;j<12;++j) map.data()[j]=saved[j].toDouble();
        }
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
Eigen::Matrix3d bodyRotation(const V& x,int start) {
    return (Eigen::AngleAxisd(x[start+3],V3::UnitX())*
            Eigen::AngleAxisd(x[start+4],V3::UnitY())*
            Eigen::AngleAxisd(x[start+5],V3::UnitZ())).toRotationMatrix();
}

Response evaluate(const Patch& p,const V& x,bool tangent,surface3d::Projection* projection=nullptr) {
    std::vector<double> q(12);
    for(int j=0;j<6;++j) {
        q[j]=x[p.first+j];q[j+6]=x[p.second+j];
    }
    static thread_local const auto affine=affineKernel();
    const auto map=affine(std::vector<DM>{DM(q)});
    const Eigen::Map<const plane_contact::Affine> transform(map[0].ptr());
    const auto local=p.surface?
        p.surface->evaluate(transform,p.lastMap,p.source,p.ref,p.step,p.k,p.mu,p.slipWidth,tangent,
                            p.multipliers ? &*p.multipliers : nullptr,projection):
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
        require((it.key()=="pulleys" || it.key()=="surfaceContacts") && it.value().isArray(),
                "面接触设置仅接受 surfaceContacts 和 pulleys 数组。");
    std::set<int> cables;
    for(const auto& entry:options["pulleys"].toArray()) {
        const auto s=entry.toObject();
        mechanismAxes(s.value("plane"));
        for(auto it=s.begin();it!=s.end();++it)
            require(QStringList{"elementId","plane","side","radius"}.contains(it.key()),"未知滑轮字段。");
        const int id=s["elementId"].toInt();
        const double radius=s["radius"].toDouble();
        const int side=s.contains("side")?s["side"].toInt():1;
        require(id>0 && cables.insert(id).second && radius>0. && std::isfinite(radius) &&
                (side==1 || side==-1),"滑轮索编号、半径或方向无效。");
    }
    for(const auto& entry:options["surfaceContacts"].toArray()) {
        const auto s=entry.toObject();
        for(auto it=s.begin();it!=s.end();++it)
            require(QStringList{"slaveBody","masterBody","mu","stiffness","facePair","surfacePair","pick",
                                "dampingRatio","contactMethod"}.contains(it.key()),"未知面接触字段。");
        (void)usesAugmentedContact(s);
        const auto a=s["slaveBody"].toInt(),b=s["masterBody"].toInt();
        require(a>0 && b>0 && a!=b,"主面和从面必须属于不同的有效刚体。");
        require(!s.contains("pick") || s["pick"].isObject(),"pick 必须为几何面引用。");
        const auto range=[&](const QString& key,double lo,double hi) {
            const double x=s.value(key).toDouble(-1.);
            return !s.contains(key) || (std::isfinite(x) && x>=lo && x<=hi);
        };
        require(range("mu",0.,10.) && range("stiffness",1.e-6,1.e15) && range("dampingRatio",0.,5.),
                "mu 范围 0 至 10，dampingRatio 范围 0 至 5，stiffness 范围 1e-6 至 1e15 N/m。");
        require(s.contains("surfacePair")!=s.contains("facePair"),"每个接触对必须且只能指定一种面几何。");
        if(s.contains("surfacePair")) {
            (void)surface3d::Pair(s["surfacePair"].toObject());
        } else {
            require(s["dampingRatio"].toDouble()==0.,"有限平面对不支持法向阻尼，请使用三维 surfacePair。");
            (void)plane_contact::Pair(s["facePair"].toObject(),V3::Zero(),V3::Zero());
        }
    }
}

void setDrivenContactReference(Obj& options,const SolverTables& tables,const V& x) {
    Array contacts;
    for(const auto& raw:options.value("surfaceContacts").toArray()) {
        auto s=raw.toObject();
        if(usesAugmentedContact(s) && contacts.size()<tables.surfaceContacts.size()) {
            const auto previous=tables.surfaceContacts.at(contacts.size()).toObject();
            if(previous["slaveBody"]==s.value("slaveBody") && previous["masterBody"]==s.value("masterBody")
               && previous.contains("_al")) s["_al"]=previous.value("_al");
        }
        const auto& a=bodyAt(tables,s.value("slaveBody").toInt());
        const auto& b=bodyAt(tables,s.value("masterBody").toInt());
        require(x.size()>=std::max(a.baseIndex,b.baseIndex)+6,"面接触刚体状态无效。");
        if(options.contains("_slipWidth")) s["_slipWidth"]=options.value("_slipWidth");
        const Eigen::Matrix3d back=bodyRotation(x,b.baseIndex).transpose();
        plane_contact::Affine map;
        map.col(0)=back*(x.segment<3>(a.baseIndex)-x.segment<3>(b.baseIndex));
        map.rightCols<3>()=back*bodyRotation(x,a.baseIndex);
        Array saved;
        for(int j=0;j<12;++j) saved.append(map.data()[j]);
        s["_previousMap"]=saved;
        if(s.contains("_increment")) {
            const V3 delta=back*plane_contact::coordinates(s["_increment"]);
            s["_motion"]=Array{delta[0],delta[1],delta[2]};
        }
        contacts.append(s);
    }
    if(!contacts.empty()) options["surfaceContacts"]=contacts;
}

ContactAugmentation addDrivenContact(CasadiEquilibriumSystem& system,const SolverTables& tables) {
    if(tables.surfaceContacts.empty()) return {};
    const auto contacts=std::make_shared<std::vector<Patch>>(patches(tables));
    system.residualFunction=[contacts,base=system.residualFunction](const V& x) {
        V residual=base(x);
        for(const auto& p:*contacts) {
            const auto local=evaluate(p,x,false);
            residual.segment<6>(p.first)+=local.residual.head<6>();
            residual.segment<6>(p.second)+=local.residual.tail<6>();
        }
        return residual;
    };
    system.jacobianFunction=[contacts,base=system.jacobianFunction](const V& x) {
        Mat J=base(x);
        addTangent(*contacts,x,[&](int i,int j,double v){J(i,j)+=v;});
        return J;
    };
    if(system.sparseJacobianFunction)
        system.sparseJacobianFunction=[contacts,base=system.sparseJacobianFunction](const V& x) {
            math::SparseMatrix J=base(x);
            addTangent(*contacts,x,[&](int i,int j,double v){J.coeffRef(i,j)+=v;});
            J.makeCompressed();return J;
        };
    if(std::none_of(contacts->begin(),contacts->end(),[](const Patch& p){return p.multipliers.has_value();}))
        return {};
    return [contacts](const V& x,SolverTables& accepted) {
        std::vector<surface3d::Projection> updates(accepted.surfaceContacts.size());
        double error=0.;
        for(const auto& p:*contacts) if(p.multipliers) {
            auto& update=updates[p.index];
            evaluate(p,x,false,&update);
            error=std::max(error,update.error);
        }
        // At convergence keep the multiplier that produced the reaction,
        // but advect its anchors. Otherwise accumulated travel over several
        // accepted increments can exceed the local witness matching radius.
        const bool repeat=error>augmentedGapTolerance;
        for(auto& p:*contacts) if(p.multipliers) {
            auto& update=updates[p.index];
            *p.multipliers=repeat ? std::move(update.points) : std::move(update.anchors);
            auto row=accepted.surfaceContacts.at(p.index).toObject();
            row["_al"]=writeAugmentedPoints(*p.multipliers);
            accepted.surfaceContacts.replace(p.index,row);
        }
        return repeat;
    };
}

std::vector<FrameForce> surfaceReactions(const SolverTables& tables,const V& q) {
    std::vector<FrameForce> result;
    for(const auto& p:patches(tables)) {
        const auto local=evaluate(p,q,false);
        result.push_back({FrameForce::Kind::Surface,p.slave,p.master,p.index,local.force,local.normal});
    }
    return result;
}

} // namespace gt::analysis
