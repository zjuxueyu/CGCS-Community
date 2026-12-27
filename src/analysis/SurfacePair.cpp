#include "analysis/SurfacePair.h"
#include "analysis/MechanismPlane.h"

namespace gt::analysis::surface3d {
namespace {
using P=Eigen::Vector2d;
using plane_contact::coordinates;
using plane_contact::Derivative;
struct Arc {
    P a,b,c,d;
    P at(double s) const {return a+s*(b+s*(c+s*d));}
    P first(double s) const {return b+s*(2.*c+3.*s*d);}
    P second(double s) const {return 2.*c+6.*s*d;}
};
struct Tree {
    Eigen::AlignedBox2d box;
    int left=-1,right=-1;
};
struct Closest {
    double squared=std::numeric_limits<double>::infinity(),s=0.;
    int i=-1;
};
std::pair<double,double> bounds(const QJsonObject& face) {
    const auto r=face["range"].toArray();
    if (r.size()!=2 || !r[0].isDouble() || !r[1].isDouble() || !(r[0].toDouble()<r[1].toDouble()))
        throw std::invalid_argument("需要有效的曲面轴向范围。");
    return {r[0].toDouble(),r[1].toDouble()};
}
Derivative material(const V& arm) {
    Derivative D;
    D.leftCols<3>().setIdentity();
    for(int i=0;i<3;++i) D.middleCols<3>(3+3*i)=arm[i]*M::Identity();
    return D;
}
} // namespace

// Two finite surfaces with parallel rulings. Interpolate the measured
// working face, independently of the tessellation used to display it.
// Bezier control bounds contain the entire segment, including its extrema.
struct Pair::Strip {
    int u,v,w,side;
    V center,axis;
    double radius,lo,hi,start,end;
    std::vector<Arc> arcs;
    std::vector<Tree> tree;
    Strip(const QJsonObject& a,const QJsonObject& b) {
        const auto axes=mechanismAxes(a["plane"]);
        u=axes[0];v=axes[1];w=axes[2];
        side=a["side"].toInt(1);
        std::tie(lo,hi)=bounds(a);
        std::tie(start,end)=bounds(b);
        center=coordinates(b["center"]);axis=coordinates(b["axis"]);
        radius=b["radius"].toDouble();
        if(std::abs(axis.norm()-1.)>1.e-7 || !(radius>0.) || (side!=1 && side!=-1))
            throw std::invalid_argument("请检查圆柱轴线、半径和曲面方向。");
        std::vector<P> p;
        for(const auto& row:a["points"].toArray()) {
            const auto q=row.toArray();
            if(q.size()!=2 || !q[0].isDouble() || !q[1].isDouble())
                throw std::invalid_argument("挤出面母线需要有限坐标。");
            const P pt(q[0].toDouble(),q[1].toDouble());
            if(p.empty() || (pt-p.back()).norm()>1.e-12) p.push_back(pt);
        }
        const int count=int(p.size());
        if(count<2) throw std::invalid_argument("挤出面母线至少需要两个不同的点。");
        std::vector<P> slope(count);
        slope.front()=(p[1]-p[0]).normalized();
        slope.back()=(p.back()-p[count-2]).normalized();
        for(int i=1;i+1<count;++i) {
            const P l=p[i]-p[i-1],r=p[i+1]-p[i];
            slope[i]=(r.norm()*l.normalized()+l.norm()*r.normalized())/(l.norm()+r.norm());
        }
        if(count>2) {
            slope.front()=2.*slope.front()-slope[1];
            slope.back()=2.*slope.back()-slope[count-2];
        }
        for(int i=1;i<count;++i) {
            const P d=p[i]-p[i-1],l=slope[i-1]*d.norm(),r=slope[i]*d.norm();
            arcs.push_back({p[i-1],l,3.*d-2.*l-r,l+r-2.*d});
        }
        tree.reserve(2*arcs.size());build(0,int(arcs.size()));
    }
    int build(int from,int to) {
        const int k=int(tree.size());
        tree.emplace_back();
        if(to==from+1) {
            const auto& a=arcs[from];
            tree[k].left=from;
            tree[k].box.extend(a.a).extend(P(a.a+a.b/3.)).extend(P(a.at(1.)-a.first(1.)/3.)).extend(a.at(1.));
        } else {
            const int mid=(from+to)/2,l=build(from,mid),r=build(mid,to);
            tree[k].left=l;tree[k].right=r;
            tree[k].box=tree[l].box.merged(tree[r].box);
        }
        return k;
    }
    void search(int k,const P& p,Closest& hit) const {
        const Tree& node=tree[k];
        const int l=node.left,r=node.right;
        if(r>=0) {
            const double x=tree[l].box.squaredExteriorDistance(p),y=tree[r].box.squaredExteriorDistance(p);
            if(std::min(x,y)<hit.squared) search(x<=y?l:r,p,hit);
            if(std::max(x,y)<hit.squared) search(x<=y?r:l,p,hit);
            return;
        }
        const auto& a=arcs[l];
        const P d=a.at(1.)-a.a;
        double s=std::clamp((p-a.a).dot(d)/d.squaredNorm(),0.,1.);
        for(int j=0;j<7;++j) {
            const P v=a.first(s),q=a.at(s)-p;
            const double den=v.squaredNorm()+q.dot(a.second(s));
            if(den<=1.e-26) break;
            const double prev=s;
            s=std::clamp(s-q.dot(v)/den,0.,1.);
            if(std::abs(s-prev)<1.e-12) break;
        }
        for(double h:{0.,s,1.}) {
            const double f=(a.at(h)-p).squaredNorm();
            if(f<hit.squared) hit={f,h,l};
        }
    }
    bool aligned(const M& R) const {
        const V ax=R*axis;
        // Residual support rotations of a few tens of nanoradians must not
        // replace a smooth cylinder by its polygonal approximation. Bound
        // both the tilt and the lateral shift at the more distant end.
        const double tilt=std::hypot(ax[u],ax[v]);
        const double c=axis.dot(center);
        const double arm=std::max(std::abs(start-c),std::abs(end-c));
        return tilt<=1.e-6 && tilt*arm<=std::min(1.e-8,1.e-5*radius);
    }
    // Return a conservative separation for continuous translation queries.
    double query(const M& R,const V& t,double margin,std::vector<Sample>* out) const {
        const V c=R*center+t;
        const double f=(R*axis)[w],base=c[w]-f*axis.dot(center);
        const double left=std::max(lo,base+f*(f>0.?start:end));
        const double right=std::min(hi,base+f*(f>0.?end:start));
        if(out && left>=right) return left-right;
        const P p(c[u],c[v]);
        Closest nearest;
        search(0,p,nearest);
        const double sep=std::max(left-right,std::sqrt(nearest.squared)-radius);
        if(!out || sep>margin) return sep;
        const auto& arc=arcs[nearest.i];
        const double s=nearest.s;
        const P q=arc.at(s),d=arc.first(s),delta=p-q;
        if(d.squaredNorm()<1.e-24) return sep;
        const P tangent=d.normalized();
        P n=side*P(-tangent.y(),tangent.x());
        const double height=n.dot(delta);
        if(height<-1.e-10) return sep; // open, one-sided surface
        const double curvature=n.dot(arc.second(s))/d.squaredNorm();
        double dn=-curvature/std::max(.001,1.-curvature*height);
        if(((nearest.i==0 && s==0.) || (nearest.i+1==int(arcs.size()) && s==1.)) &&
           delta.norm()>1.e-12) {
            n=delta.normalized();dn=1./delta.norm();
        }
        V N=V::Zero(),T=V::Zero(),B=V::Zero();
        N[u]=n.x();N[v]=n.y();T[u]=n.y();T[v]=-n.x();B[u]=q.x();B[v]=q.y();
        // Integrate total pair stiffness over the actual common width.
        for(double sign:{-1.,1.}) {
            B[w]=.5*(left+right)+sign*(right-left)/std::sqrt(12.);
            V A=c-radius*N;A[w]=B[w];
            out->push_back({{A,B,N,N.dot(A-B),.5},T,dn,radius});
        }
        return sep;
    }
};
Pair::Pair(const QJsonObject& pair):geometry(pair) {
    const auto a=pair["master"].toObject(),b=pair["slave"].toObject();
    if(a["kind"]=="extrusion" && b["kind"]=="cylinder")
        strip=std::make_shared<Strip>(a,b);
    if(b["kind"]=="sphere") ballRadius=b["radius"].toDouble();
}
std::vector<Sample> Pair::contacts(const M& R,const V& t,double margin) const {
    std::vector<Sample> out;
    if(strip && strip->aligned(R)) strip->query(R,t,margin,&out);
    else for(const auto& hit:geometry.contacts(R,t,margin))
        out.push_back({hit,V::Zero(),0.,ballRadius});
    return out;
}
double Pair::impactFraction(const M& r0,const V& t0,const M& r1,const V& t1) const {
    if(strip && strip->aligned(r0) && (r0-r1).squaredNorm()<1.e-24) {
        const double speed=(t1-t0).norm();
        if(speed<=1.e-11) return 1.;
        double f=0.;
        for(int i=0;i<48 && f<1.;++i) {
            const double gap=strip->query(r0,t0+f*(t1-t0),0.,nullptr);
            if(gap<1.e-10) return f>0.?f:1.;
            f+=gap/speed;
        }
        return 1.;
    }
    return geometry.impactFraction(r0,t0,r1,t1);
}
plane_contact::Response Pair::evaluate(const plane_contact::Affine& map,
        const std::optional<plane_contact::Affine>& previous,const V& originA,const V& originB,
        const V& motion,double stiffness,double mu,double width,bool tangent,
        const AugmentedPoints* multipliers,Projection* projection) const {
    const M R=map.rightCols<3>();
    const V t=originB+map.col(0)-R*originA;
    plane_contact::Response result;
    const double radius=strip?strip->radius:ballRadius;
    // At first touch take the closing one-sided tangent. CAD roundoff
    // can otherwise make a prestressed equilibrium jump through the guide.
    const double onset=tangent ? std::max(1.e-5*radius,multipliers ? augmentedGapTolerance : 0.) : 0.;
    double margin=onset;
    std::vector<bool> used;
    if(multipliers) {
        used.resize(multipliers->size());
        // A positive multiplier may support a slightly open witness.
        for(const auto& point:*multipliers) margin=std::max(margin,point.lambda/stiffness);
    }
    for(const auto& e:contacts(R,t,margin)) {
        const V n=e.n;
        const double k=e.weight*stiffness;
        double N=k*std::max(0.,-e.gap);
        if(multipliers) {
            const V a=R.transpose()*(e.a-t);
            const double reach=std::max({8.*augmentedGapTolerance,4.*margin,.25*(radius>0.?radius:.01)});
            const double lambda=matchAugmentedPoint(*multipliers,used,a,e.b,reach);
            // Derivative of w * ([lambda - k g]_+^2 - lambda^2) / (2 k).
            // Friction, virtual work and the consistent tangent use the same N.
            const double next=std::max(0.,lambda-stiffness*e.gap);
            if(projection) {
                projection->error=std::max(projection->error,std::abs(next-lambda)/stiffness);
                if(next>0.) {
                    projection->points.push_back({a,e.b,next});
                    if(lambda>0.) projection->anchors.push_back({a,e.b,lambda});
                }
            }
            if(lambda<stiffness*(e.gap-onset)) continue;
            N=e.weight*next;
        }
        const V arm=R.transpose()*(e.a+e.radius*n-t)-originA;
        const Derivative D=material(arm);
        const Derivative dn=e.dn*e.tangent*e.tangent.transpose()*D;
        const plane_contact::Row dN=-k*n.transpose()*D;
        result.normal+=N;
        result.residual.noalias()-=D.transpose()*(N*n);
        if(tangent) result.jac.noalias()-=D.transpose()*(n*dN+N*dn);
        if(mu<=0.) continue;
        const V offset=R.transpose()*(.5*(e.a+e.b)-t)-originA;
        const Derivative W=material(offset);
        const bool prescribed=motion.squaredNorm()>1.e-30;
        if(!prescribed && !previous) continue;
        const V step=prescribed?motion:V((map-*previous)*Eigen::Vector4d(1.,offset.x(),offset.y(),offset.z()));
        const M P=M::Identity()-n*n.transpose();
        const V slip=P*step;
        const double l=slip.norm(),s=std::tanh(l/width);
        const V dir=l>1.e-15?V(slip/l):V::Zero();
        result.residual.noalias()+=W.transpose()*(mu*N*s*dir);
        if(!tangent) continue;
        // Use the common spatial midpoint for tangential work on both
        // bodies. Its material offset also moves as the normal rotates.
        const double distance=e.radius+.5*e.gap;
        Derivative offsetD=-distance*R.transpose()*dn-.5*(R.transpose()*n)*(n.transpose()*D);
        for(int j=0;j<3;++j) offsetD.block<1,3>(j,3+3*j)-=distance*n.transpose();
        Derivative ds=-(n*step.transpose()+n.dot(step)*M::Identity())*dn;
        if(!prescribed) ds+=P*(W+(R-previous->rightCols<3>())*offsetD);
        const M dd=l<1.e-15?M(M::Identity()/width):
            M((s/l)*M::Identity()+((1.-s*s)/width-s/l)*dir*dir.transpose());
        result.jac.noalias()+=mu*W.transpose()*(s*dir*dN+N*dd*ds);
        for(int j=0;j<3;++j)
            result.jac.middleRows<3>(3+3*j).noalias()+=mu*N*s*dir*offsetD.row(j);
    }
    if(multipliers && projection)
        for(size_t i=0;i<used.size();++i)
            if(!used[i]) projection->error=std::max(projection->error,(*multipliers)[i].lambda/stiffness);
    return result;
}
} // namespace gt::analysis::surface3d
