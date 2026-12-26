#pragma once

#include <Eigen/Geometry>
#include <QJsonArray>
#include <QJsonObject>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace gt::analysis::plane_contact {

using V = Eigen::Vector3d;
using Affine = Eigen::Matrix<double,3,4>; // master coordinates of p = [translation | relative rotation] [1; r]
using Gradient = Eigen::Matrix<double,12,1>;
using Tangent = Eigen::Matrix<double,12,12>;
using Derivative = Eigen::Matrix<double,3,12>;
using Row = Eigen::Matrix<double,1,12>;

inline V coordinates(const QJsonValue& input) {
    const auto v=input.toArray();
    if(v.size()!=3 || !v.at(0).isDouble() || !v.at(1).isDouble() || !v.at(2).isDouble())
        throw std::invalid_argument("接触点需要三个有限的初始全局坐标，单位为 m。");
    V point(v.at(0).toDouble(),v.at(1).toDouble(),v.at(2).toDouble());
    if(!point.allFinite()) throw std::invalid_argument("接触点坐标必须有限。");
    return point;
}

struct Face {
    using Tri = std::array<V,3>;
    std::vector<Tri> triangles;
    V normal, origin;
    double area=0.;

    Face(const QJsonArray& vertices,const V& center) {
        if(vertices.isEmpty() || vertices.size()%3)
            throw std::invalid_argument("请为每个接触面指定完整的三角形。");
        triangles.reserve(vertices.size()/3);
        double largest=0.;
        V first=V::Zero();
        for(qsizetype i=0;i<vertices.size();i+=3) {
            Tri tri;
            for(int j=0;j<3;++j) tri[j]=coordinates(vertices.at(i+j))-center;
            const V cross=(tri[1]-tri[0]).cross(tri[2]-tri[0]);
            const double size=cross.norm();
            if(size<=1.e-20) continue;
            if(triangles.empty()) first=cross;
            if(size>largest) {
                normal=cross/size;
                origin=tri[0];
                largest=size;
            }
            area+=.5*size;
            triangles.push_back(tri);
        }
        if(!std::isfinite(area) || area<=1.e-20)
            throw std::invalid_argument("接触面包含退化或无效的三角形。");
        if(normal.dot(first)<0.) normal=-normal;
        // Remove only mesh storage roundoff. A curved patch requires a different contact law.
        const double tol=std::max(1.e-8,2.e-6*std::sqrt(area));
        for(auto& tri:triangles) {
            for(V& p:tri) {
                const double gap=normal.dot(p-origin);
                if(std::abs(gap)>tol)
                    throw std::invalid_argument("平面接触要求每侧为共面三角形，请重新选面。");
                p-=gap*normal;
            }
            if((tri[1]-tri[0]).cross(tri[2]-tri[0]).dot(normal)<0.) std::swap(tri[1],tri[2]);
        }
    }
};

struct Response {
    Gradient residual=Gradient::Zero();
    Tangent jac=Tangent::Zero();
    double normal=0.;
};

class Pair {
    Face master, slave;
    // Project along the working normal, then reject disjoint triangles by
    // their 2D bounds. The tree stays fixed in the master's material frame.
    using Box=Eigen::AlignedBox2d;
    struct Node {
        Box bounds;
        size_t first,last,after;
    };
    Eigen::Matrix<double,2,3> projection;
    std::vector<Node> tree;

    void build(size_t first,size_t last) {
        const size_t index=tree.size();
        Box bounds;
        for(size_t i=first;i<last;++i)
            for(const auto& p:master.triangles[i]) bounds.extend(projection*p);
        tree.push_back({bounds,first,last,0});
        if(last-first>4) {
            const int axis=bounds.sizes().x()>bounds.sizes().y()?0:1;
            const auto centroid=[&](const Face::Tri& t) {
                return projection.row(axis).dot(t[0]+t[1]+t[2]);
            };
            const size_t mid=first+(last-first)/2;
            auto base=master.triangles.begin();
            std::nth_element(base+first,base+mid,base+last,
                             [&](const auto& a,const auto& b){return centroid(a)<centroid(b);});
            build(first,mid);
            build(mid,last);
        }
        tree[index].after=tree.size();
    }

    // Work in the slave's material coordinates r throughout clipping. Differentiate
    // intersections too, so sliding across a finite edge changes the area, centroid
    // and moment arms in the implicit tangent. No forces outside the chosen faces.
    struct Vertex {
        V r;
        Derivative dr=Derivative::Zero();
    };
    using Polygon=std::vector<Vertex>;

    static Derivative partial(const V& r) {
        Derivative d=Derivative::Zero();
        d.leftCols<3>().setIdentity();
        for(int j=0;j<3;++j) d.middleCols<3>(3+3*j).diagonal().setConstant(r[j]);
        return d;
    }

    // Keep the half-space n.(t + R r - origin) >= 0.
    static void clip(Polygon& source,Polygon& dest,const Affine& map,const V& origin,const V& n,bool tangent) {
        if(source.empty()) return;
        dest.clear();
        const auto R=map.rightCols<3>();
        const auto distance=[&](const Vertex& a){return n.dot(map.col(0)+R*a.r-origin);};
        const Vertex* a=&source.back();
        double da=distance(*a);
        for(const auto& b:source) {
            const double db=distance(b);
            if((da<0.)!=(db<0.)) {
                const double alpha=da/(da-db);
                Vertex c{a->r+alpha*(b.r-a->r)};
                if(tangent) {
                    c.dr=(1.-alpha)*a->dr+alpha*b.dr;
                    const Row dalpha=(n.transpose()*(partial(c.r)+R*c.dr))/(da-db);
                    c.dr.noalias()+=(b.r-a->r)*dalpha;
                }
                dest.push_back(c);
            }
            if(db>=0.) dest.push_back(b);
            a=&b;
            da=db;
        }
        source.swap(dest);
    }

    void integrate(Response& out,const Affine& map,const std::optional<Affine>& previous,
                   const Vertex& a,const Vertex& b,const Vertex& c,double k,double mu,
                   double slipWidth,bool tangent) const {
        const V ab=b.r-a.r, ac=c.r-a.r;
        const double weight=slave.normal.dot(ab.cross(ac))/6.; // triangle area / 3
        if(weight<=0.) return;
        Row dw=Row::Zero();
        if(tangent) dw=(ac.cross(slave.normal).transpose()*(b.dr-a.dr)
                         +slave.normal.cross(ab).transpose()*(c.dr-a.dr))/6.;
        const V& n=master.normal;
        const Eigen::Matrix3d P=Eigen::Matrix3d::Identity()-n*n.transpose();
        // Degree-two triangle quadrature integrates the normal pressure and
        // its first moments exactly, including a partially closed wedge.
        for(const auto* vertex:{&a,&b,&c}) {
            const V r=(a.r+b.r+c.r)/6.+.5*vertex->r;
            const V point=map.col(0)+map.rightCols<3>()*r;
            const double pressure=k*std::max(0.,n.dot(master.origin-point));
            out.normal+=weight*pressure;
            Derivative dr=Derivative::Zero(),dp=Derivative::Zero(),ddir=Derivative::Zero();
            if(tangent) {
                dr=(a.dr+b.dr+c.dr)/6.+.5*vertex->dr;
                dp=partial(r)+map.rightCols<3>()*dr;
            }
            V direction=n;
            if(mu>0. && previous) {
                // Relative material slip in the master's corotating frame.
                const V slip=P*(point-previous->col(0)-previous->rightCols<3>()*r);
                const double length=slip.norm();
                const double s=std::tanh(length/slipWidth);
                const double scale=length<1.e-6*slipWidth ? 1./slipWidth : s/length;
                direction-=mu*scale*slip;
                if(tangent) {
                    Eigen::Matrix3d D=scale*P;
                    if(length>=1.e-6*slipWidth)
                        D+=(((1.-s*s)/slipWidth-scale)/(length*length))*(slip*slip.transpose());
                    ddir=-mu*D*(dp-previous->rightCols<3>()*dr);
                }
            }
            const V force=weight*pressure*direction;
            Derivative df=Derivative::Zero();
            if(tangent)
                df=direction*(pressure*dw-weight*k*(n.transpose()*dp))+weight*pressure*ddir;
            // At each material point virtual work is f.(dt + dR r).
            out.residual.head<3>()-=force;
            if(tangent) out.jac.topRows<3>()-=df;
            for(int j=0;j<3;++j) {
                out.residual.segment<3>(3+3*j)-=r[j]*force;
                if(tangent) out.jac.middleRows<3>(3+3*j)-=r[j]*df+force*dr.row(j);
            }
        }
    }

public:
    Pair(const QJsonObject& input,const V& masterCenter,const V& slaveCenter)
        :master(input["master"].toArray(),masterCenter),slave(input["slave"].toArray(),slaveCenter) {
        if(input.size()!=2) throw std::invalid_argument("面接触仅接受 master 和 slave 两组三角形。");
        const V u=master.normal.unitOrthogonal();
        projection.row(0)=u.transpose();
        projection.row(1)=master.normal.cross(u).transpose();
        build(0,master.triangles.size());
    }

    Response evaluate(const Affine& map,const std::optional<Affine>& previous,
                      double stiffness,double mu,double slipWidth,bool tangent) const {
        Response out;
        const V& n=master.normal;
        // A line/edge contact has no contact area in this surface law.
        if(std::abs(n.dot(map.rightCols<3>()*slave.normal))<1.e-10) return out;
        const double k=stiffness/std::min(master.area,slave.area);
        Polygon initial,poly,temp;
        initial.reserve(8); poly.reserve(8); temp.reserve(8);
        for(const auto& s:slave.triangles) {
            initial.clear();
            for(const auto& r:s) initial.push_back({r});
            clip(initial,temp,map,master.origin,-n,tangent);
            if(initial.size()<3) continue;
            Box query;
            for(const auto& v:initial) query.extend(projection*(map.col(0)+map.rightCols<3>()*v.r));
            for(size_t index=0;index<tree.size();) {
                const auto& node=tree[index++];
                if(!node.bounds.intersects(query)) { index=node.after;continue; }
                if(index!=node.after) continue;
                for(size_t f=node.first;f<node.last;++f) {
                    const auto& m=master.triangles[f];
                    poly=initial;
                    for(int i=0;i<3 && poly.size()>=3;++i)
                        clip(poly,temp,map,m[i],n.cross(m[(i+1)%3]-m[i]),tangent);
                    for(size_t j=2;j<poly.size();++j)
                        integrate(out,map,previous,poly[0],poly[j-1],poly[j],k,mu,slipWidth,tangent);
                }
            }
        }
        return out;
    }
};

} // namespace gt::analysis::plane_contact
