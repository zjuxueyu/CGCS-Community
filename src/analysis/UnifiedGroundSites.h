#pragma once
#include "analysis/FormFindingTypes.h"

#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace gt::analysis {

// Same active-site coordinates and Euler axes as the equilibrium AD graph.
// The solver-node id addresses a kinematic site, not a three-DOF row offset.
struct UnifiedGroundSite {
    int id=0, site=0;
    double z=0., ratio=0.;
    int base=-1, type=0;
    math::Vector3 local=math::Vector3::Zero();

    math::Vector3 position(const math::Vector& x) const {
        math::Vector3 point=x.segment<3>(base);
        if(type==2 || type==3) point+=arm(x);
        return point;
    }

    void scatter(const math::Vector& x,const math::Vector3& direction,math::Vector& col) const {
        col.segment<3>(base)+=direction;
        // The six-DOF beam node (type 6) has no lever arm at its own site.
        if(type!=2 && type!=3) return;
        const math::Vector3 moment=arm(x).cross(direction);
        const Eigen::AngleAxisd rx(x[base+3],Eigen::Vector3d::UnitX());
        col[base+3]+=moment.x();
        col[base+4]+=moment.dot(rx*Eigen::Vector3d::UnitY());
        if(type==3) {
            const Eigen::AngleAxisd ry(x[base+4],Eigen::Vector3d::UnitY());
            col[base+5]+=moment.dot(rx*(ry*Eigen::Vector3d::UnitZ()));
        }
    }

private:
    math::Vector3 arm(const math::Vector& x) const {
        const Eigen::AngleAxisd rx(x[base+3],Eigen::Vector3d::UnitX());
        const Eigen::AngleAxisd ry(x[base+4],Eigen::Vector3d::UnitY());
        math::Vector3 r=local;
        if(type==3) r=Eigen::AngleAxisd(x[base+5],Eigen::Vector3d::UnitZ())*local;
        return rx*(ry*r);
    }
};

inline std::vector<UnifiedGroundSite> unifiedGroundSites(const SolverTables& t) {
    const auto& table=t.groundContactTable;
    std::vector<UnifiedGroundSite> sites;
    if(table.rows()==0 || table.cols()<6) return sites;
    std::unordered_map<int,UnifiedGroundSite> byNode;
    for(const auto& body:t.bodyRecords) {
        const int type=body.solverType;
        if(body.baseIndex<0 || body.solverNodeIds.empty() ||
           (type!=2 && type!=3 && type!=4 && type!=6)) continue;
        const auto& coords=body.initialActiveCoords;
        math::Vector3 center=math::Vector3::Zero(),axis=math::Vector3::UnitX();
        if(type==2 || type==3) {
            if(coords.size()<body.solverNodeIds.size())
                throw std::invalid_argument("Missing active coordinates for a rigid ground site.");
            for(const auto& v:coords) center+=v;
            center/=double(coords.size());
            if(type==2 && coords.size()>1) {
                const math::Vector3 d=coords.back()-coords.front();
                if(d.squaredNorm()>1.e-12) axis=d.normalized();
            }
        }
        for(size_t j=0;j<body.solverNodeIds.size();++j) {
            const int solverId=body.solverNodeIds[j];
            auto& s=byNode[solverId];
            s.id=body.nodeId;
            s.site=j<body.activeSubnodeIds.size() ? body.activeSubnodeIds[j] : solverId;
            s.base=body.baseIndex;
            s.type=type;
            if(type==3) s.local=coords[j]-center;
            // A five-DOF line is parameterized by Rx Ry applied to +Z.
            if(type==2) s.local.z()=(coords[j]-center).dot(axis);
            if(type==4 || type==6) break;
        }
    }
    sites.reserve(table.rows());
    for(int row=0;row<table.rows();++row) {
        const int solverId=int(std::llround(table(row,0)));
        if(solverId<=0 || !(table(row,3)>0.)) continue;
        const auto it=byNode.find(solverId);
        if(it==byNode.end()) throw std::invalid_argument("Ground contact refers to a missing solver node.");
        auto& s=sites.emplace_back(it->second);
        if(table(row,1)>0.) s.site=int(std::llround(table(row,1)));
        s.z=table(row,2)+table(row,4);
        s.ratio=table.cols()>6 ? table(row,6) : 0.;
    }
    return sites;
}

} // namespace gt::analysis
