// Compiled with the frictional AD builder to share its coordinate map and
// sparse CasADi conversion routines. No extra structural degrees of freedom.
#include "analysis/SlidingCableLaw.h"
#include "analysis/CableStockError.h"
#include "analysis/PulleyCableTables.h"
#include <numeric>
#include <optional>
namespace gt::analysis {
namespace material {
using S=casadi::SX;
using F=casadi::Function;
struct Cable {
    int id=0, first=0, row=-1;
    double ea=0.,fraction=1.;
    std::vector<int> nodes, ids, rows;
    std::vector<double> scale;
    std::optional<PulleyCableRow> wheel;
    Vector initial, input, oldSlip;
    bool split=false;
    int count() const {return int(nodes.size())-1;}
};

struct Response {
    Vector lengths, angle, tension, rest;
};

// A sticking guide preserves the amount of material on either side.
// On a sliding block T[i+1]/T[i]=exp(sign*mu*theta[i]). Its common
// multiplier is fixed by sum l[i]/(1+T[i]/EA)=sum L0[i]. This is local
// elimination of sliding variables, not a second motion integrator.
static void solveBlock(const Cable& c,const Vector& L,const Vector& logCap,
                       const Vector& preferred,const std::vector<int>& active,
                       int i,int end,Vector& tension,Vector& rest) {
    const int count=end-i;
    const double stock=preferred.segment(i,count).sum();
    const double length=L.segment(i,count).sum();
    if(stock<=0.) {
        // A large inlet increment can temporarily exhaust a single span.
        // Mark its shortage for the next merge, never evaluate an invalid spring.
        tension.segment(i,count).setConstant(1.e25);
        rest.segment(i,count).setZero();
        return;
    }
    if(length<=stock) {
        tension.segment(i,count).setZero();
        rest.segment(i,count)=L.segment(i,count);
        const Vector extra=(preferred.segment(i,count)-L.segment(i,count)).cwiseMax(0.);
        if(extra.sum()>0.)rest.segment(i,count)+=extra*((stock-length)/extra.sum());
        return;
    }
    if(count==1) {
        tension[i]=c.ea*(length-stock)/stock;
        rest[i]=stock;
        return;
    }
    Vector factor(count);factor[0]=0.;
    for(int j=1;j<count;++j)factor[j]=factor[j-1]+active[i+j-1]*logCap[i+j-1];
    const double high=factor.maxCoeff();
    for(int j=0;j<count;++j)factor[j]=std::exp(std::max(-650.,factor[j]-high));
    double z=(length-stock)/length;
    for(int it=0;it<90;++it) {
        double g=-stock, slope=0.;
        for(int j=0;j<count;++j){
            const double inv=1./(1.+factor[j]*z);
            g+=L[i+j]*inv;
            slope+=L[i+j]*factor[j]*inv*inv;
        }
        if(std::abs(g)<=1.e-14*length)break;
        if(it==89 || !(slope>0.))throw std::runtime_error("Sliding cable length balance failed.");
        z+=g/slope;
    }
    for(int j=0;j<count;++j){
        tension[i+j]=c.ea*factor[j]*z;
        rest[i+j]=L[i+j]/(1.+factor[j]*z);
    }
}

static void respond(const Cable& c,Response& r,std::vector<Triplet>* tangent) {
    const int n=c.count(),k=c.first;
    const Vector L=r.lengths.segment(k,n);
    Vector preferred=c.initial+c.input;
    for(int i=0;i<n-1;++i){
        preferred[i]-=c.oldSlip[i];
        preferred[i+1]+=c.oldSlip[i];
    }
    if(!(preferred.sum()>1.e-12) || !preferred.allFinite())
        throw std::invalid_argument("滑索的总原长必须大于零，请检查收索行程。");
    Vector cap(n-1),T(n),R(n);
    std::vector<int> active(n-1);
    for(int i=0;i<n-1;++i){
        cap[i]=c.fraction*c.scale[i]*r.angle[k+i];
        if(cap[i]<1.e-13)active[i]=1;
    }
    // Primal/dual active set. Merge violating blocks; release a saturated
    // guide when its computed material transfer has the opposite sign.
    const double threshold=1.e-12*std::max(1.,c.ea);
    if(L.sum()<=preferred.sum()){
        solveBlock(c,L,cap,preferred,active,0,n,T,R);
    } else for(int pass=0;;++pass) {
        if(pass>12*n+16)throw std::runtime_error("滑索黏滑状态未稳定，请减小增量。");
        for(int i=0,j;i<n;i=j){
            for(j=i+1;j<n && active[j-1];++j){}
            solveBlock(c,L,cap,preferred,active,i,j,T,R);
        }
        double worst=threshold;
        int at=-1,sign=0;
        for(int i=0;i<n-1;++i)if(!active[i]){
            const double excess=std::max(T[i],T[i+1])-std::exp(std::min(650.,cap[i]))*std::min(T[i],T[i+1]);
            if(excess>worst){worst=excess;at=i;sign=T[i+1]>T[i]?1:-1;}
        }
        if(at>=0){active[at]=sign;continue;}
        double slip=0.,reverse=1.e-13*std::max(1.,L.sum());
        for(int i=0;i<n-1;++i){
            slip+=preferred[i]-R[i];
            if(active[i] && cap[i]>1.e-13 && -active[i]*slip>reverse){
                at=i;reverse=-active[i]*slip;
            }
        }
        if(at<0)break;
        active[at]=0;
    }
    // A negative preferred span is legal until all possible material
    // transfers have been tried. Never commit the exhausted trial block.
    if (R.allFinite() && R.minCoeff() <= 0. && preferred.minCoeff() <= 0.)
        throw CableStockError();
    if(!T.allFinite() || !R.allFinite() || R.minCoeff()<=0. ||
        std::abs(R.sum()-preferred.sum())>1.e-9*std::max(1.,L.sum()))
        throw std::runtime_error("Invalid sliding cable material balance.");
    r.tension.segment(k,n)=T;r.rest.segment(k,n)=R;
    if(!tangent || T.maxCoeff()==0.)return;
    // H = dT/d(lengths, angles). Only spans in the same sliding block
    // interact. A sticking guide ends a block, so no global DOFs enter here.
    const int offset=int(r.lengths.size());
    for(int i=0,j;i<n;i=j){
        for(j=i+1;j<n && active[j-1];++j){}
        if(j==i+1){
            tangent->emplace_back(k+i,k+i,c.ea/R[i]);
            continue;
        }
        // d log(T) jumps at each active guide. Material conservation
        // subtracts the weighted mean jump from every span in the block.
        double weight=0.;
        for(int t=i;t<j;++t)weight+=R[t]*T[t]/(c.ea+T[t]);
        double downstream=0.;
        for(int s=j-1;s>=i;--s){
            const double jump=s+1<j ? active[s]*c.fraction*c.scale[s] : 0.;
            for(int t=i;t<j;++t){
                if(weight>1.e-22)
                    tangent->emplace_back(k+t,k+s,T[t]*(R[s]/L[s])/weight);
                if(jump!=0.){
                    const double local=t>s ? jump : 0.;
                    const double angle=weight>1.e-22
                        ? T[t]*(local-jump*downstream/weight) : local;
                    if(angle!=0.)tangent->emplace_back(k+t,offset+k+s,angle);
                }
            }
            downstream+=R[s]*T[s]/(c.ea+T[s]);
        }
    }
}
static S angle(const S& u,const S& v){
    const S cross=S::cross(u,v);
    return atan2(sqrt(dot3(cross,cross)+1.e-24),dot3(u,v));
}
static S unit(const S& v){return v/sqrt(dot3(v,v)+1.e-28);}
static S rotate(const S& v,const std::array<int,3>& axes,const S& angle){
    S d=v;
    d(axes[0])=cos(angle)*v(axes[0])-sin(angle)*v(axes[1]);
    d(axes[1])=sin(angle)*v(axes[0])+cos(angle)*v(axes[1]);
    return d;
}
static void geometry(const Cable& c,const S& xyz,std::vector<S>& lengths,std::vector<S>& angles){
    const int n=c.count();
    std::vector<S> dirs;
    for(int i=0;i<n;++i){
        const S d=vectorFromRow(xyz,c.nodes[i+1],0)-vectorFromRow(xyz,c.nodes[i],0);
        dirs.push_back(unit(d));
        lengths.push_back(sqrt(dot3(d,d)+1.e-28));
        angles.emplace_back(0.);
    }
    if(c.wheel){
        const int i=n==4?1:0;
        const auto& p=*c.wheel;
        const int u=p.axes[0],v=p.axes[1];
        const double radius=p.radius;
        auto& a=lengths[c.first+i];auto& b=lengths[c.first+i+1];
        const S da=asin(radius/a),db=asin(radius/b);
        const S x=dirs[i],y=dirs[i+1];
        const S turn=atan2(p.side*(x(v)*y(u)-x(u)*y(v)),x(u)*y(u)+x(v)*y(v));
        const S wrap=turn+da+db;
        // The two lumped elastic spans each include half of the current arc.
        // Tails meet the adjacent *tangents*, not the radii to the wheel centre.
        a=sqrt(a*a-radius*radius)+.5*radius*wrap;
        b=sqrt(b*b-radius*radius)+.5*radius*wrap;
        dirs[i]=rotate(x,p.axes,p.side*da);
        dirs[i+1]=rotate(y,p.axes,-p.side*db);
        angles[c.first+i]=wrap;
    }
    for(int i=0;i<n-1;++i)
        if(!c.wheel || i!=(n==4?1:0)) angles[c.first+i]=angle(dirs[i],dirs[i+1]);
}
} // namespace material

struct SlidingCableLaw::Data {
    using S=material::S;
    std::vector<material::Cable> cables;
    int size=0, dofs=0;
    material::F shape, differential, work;
    std::vector<DrivenFrictionContactStepResult> history;
    Vector acceptedLengths,acceptedTension;
    void compile(const SolverTables& t,int nd){
        if(dofs==nd && !shape.is_null())return;
        dofs=nd;
        const S q=S::sym("q",nd),force=S::sym("force",size);
        auto [xyz,q0]=buildModifiedNodeCoordinates(t,q);
        std::vector<S> lengths,angles;
        for(auto& c:cables){
            // Timed drives may add otherwise unused axis sites to carry
            // rotary inertia. Their solver-node numbers differ from the
            // design snapshot; bind the AD route to the active table.
            if(!c.split){
                auto seq=getNodeSequence(t.elementTable,c.row);
                if(seq.size()!=c.nodes.size())throw std::invalid_argument("滑索节点数量发生变化。");
                for(size_t j=0;j<seq.size();++j)c.nodes[j]=seq[j]-1;
            }
            material::geometry(c,xyz,lengths,angles);
        }
        const S spans=S::vertcat(lengths);
        const S values=S::vertcat({spans,S::vertcat(angles)});
        const S G=S::gradient(S::dot(spans,force),q);
        shape=material::F("cable_geometry",{q},{values});
        work=material::F("cable_force",{q,force},{G});
        differential=material::F("cable_tangent",{q,force},{S::jacobian(values,q),S::jacobian(G,q)});
        const auto v=dmToVector(shape(std::vector<casadi::DM>{vectorToDm(q0)})[0]);
        for(auto& c:cables)if(!c.split){
            const auto l=v.segment(c.first,c.count());
            const double stock=c.initial.sum();
            if(!(stock>0.) || !(l.minCoeff()>1.e-11) || !l.allFinite())
                throw std::invalid_argument("连续索存在零长段或原长无效。");
            c.initial=l*(stock/l.sum());
        }
    }

    material::Response evaluate(const Vector& x,SparseMatrix* K=nullptr,Vector* residual=nullptr) const {
        material::Response r;
        const auto q=vectorToDm(x.head(dofs));
        const auto value=dmToVector(shape(std::vector<casadi::DM>{q})[0]);
        if(!value.allFinite())throw std::runtime_error("无效的连续索绕行几何。");
        r.lengths=value.head(size);r.angle=value.tail(size);
        r.tension.resize(size);r.rest.resize(size);
        std::vector<Triplet> entries;
        if(K)entries.reserve(4*size);
        for(const auto& c:cables)material::respond(c,r,K ? &entries : nullptr);
        if(residual)
            *residual=dmToVector(work(std::vector<casadi::DM>{q,vectorToDm(r.tension)})[0]);
        if(K){
            const auto d=differential(std::vector<casadi::DM>{q,vectorToDm(r.tension)});
            // Geometric stiffness + (dL/dq)^T H d(L,angles)/dq.
            const SparseMatrix jac=dmToSparseMatrix(d[0]);
            SparseMatrix H(size,2*size);
            H.setFromTriplets(entries.begin(),entries.end());
            const SparseMatrix dT=H*jac;
            const SparseMatrix dL=jac.topRows(size);
            *K=dmToSparseMatrix(d[1]);
            *K+=SparseMatrix(dL.transpose()*dT);
            K->makeCompressed();
        }
        return r;
    }
};

SlidingCableLaw::SlidingCableLaw(const SolverTables& t,const model::GuiModel* model,
                                 double mu,const std::vector<FrictionalCableDefinition>& segmented)
    :data(std::make_shared<Data>()){
    if(!std::isfinite(mu)||mu<0.)throw std::invalid_argument("Invalid sliding cable friction.");
    const auto pulleys=pulleyCableRows(t);
    const int offset=int(t.elementTable.rows()-t.lineElementIds.size());
    auto add=[&](material::Cable c){
        const int n=c.count();
        if(n<2 || !(c.ea>0.) || n!=c.initial.size())throw std::invalid_argument("连续索分段或 EA 不正确。");
        c.first=data->size;data->size+=n;
        c.oldSlip=Vector::Zero(n-1);
        c.input=Vector::Zero(n);
        for(int j=1;j<n;++j) {
            const int site=t.solverNodeToSubnodeId.at(c.nodes[j]);
            const auto* body=model?model->findGeneralizedNode(model->ownerNodeIdForSubnode(site)):nullptr;
            if(body && body->realJoint["options"].toObject()["cableConnection"]=="sliding")c.scale[j-1]=0.;
            DrivenFrictionContactStepResult out;
            out.elementId=c.id;out.subnodeId=site;out.contactIndex=j;
            if(c.split){
                out.leftSegmentElementId=c.ids[j-1];out.rightSegmentElementId=c.ids[j];
            }
            data->history.push_back(out);
        }
        data->cables.push_back(std::move(c));
    };
    for(const auto& f:segmented){
        if (!std::isfinite(f.mu) || f.mu < 0.)
            throw std::invalid_argument("连续索摩擦系数必须非负。");
        material::Cable c;c.split=true;c.id=f.originalElementId;c.ea=f.axialRigidity;
        c.ids=f.segmentElementIds;
        for(int id:c.ids){
            int row=lineRowForElementId(t,id);
            if(row<0)throw std::invalid_argument("滑索段单元缺失。");
            c.rows.push_back(row);
            auto seq=getNodeSequence(t.elementTable,row);
            if(seq.size()!=2 || (!c.nodes.empty() && c.nodes.back()!=seq.front()-1))
                throw std::invalid_argument("连续索段顺序无效。");
            if(c.nodes.empty())c.nodes.push_back(seq.front()-1);
            c.nodes.push_back(seq.back()-1);
        }
        c.initial=Eigen::Map<const Vector>(f.referenceRestLengths.data(),f.referenceRestLengths.size());
        c.scale.assign(c.count()-1,f.mu);
        add(std::move(c));
    }
    if(!segmented.empty())return;
    for(int row=offset;row<t.elementTable.rows();++row){
        if(t.elementTable(row,1)!=1. || t.elementTable(row,5)<3)continue;
        const int id=t.lineElementIds.at(row-offset);
        const auto* e=model?model->findElement(id):nullptr;
        if(model && (!e || !model::isLineElement(*e) || !model::isCableRole(e->role)))continue;
        material::Cable c;c.id=id;c.row=row;c.rows={row};c.ea=t.elementTable(row,2);
        c.nodes=getNodeSequence(t.elementTable,row);
        for(int& s:c.nodes)--s;
        const int n=c.count();
        c.initial=Vector::Constant(n,t.elementTable(row,4)/n);
        c.scale.assign(n-1,mu);
        if(auto it=pulleys.find(row);it!=pulleys.end())c.wheel=it->second;
        add(std::move(c));
    }
}

bool SlidingCableLaw::empty()const{return data->cables.empty();}
bool SlidingCableLaw::contains(int id)const{
    for(const auto& c:data->cables)if(c.id==id)return true;
    return false;
}
void SlidingCableLaw::prescribe(int id,int segment,double delta){
    for(auto& c:data->cables)if(c.id==id){
        const int i=segment==0?0:segment-1;
        if(i<0 || i>=c.count() || !std::isfinite(delta))throw std::invalid_argument("Invalid cable drive segment.");
        c.input[i]=delta;return;
    }
}
void SlidingCableLaw::trialFrictionFraction(double fraction){
    for(auto& c:data->cables)c.fraction=fraction;
}
void SlidingCableLaw::restore(const QJsonArray& savedGuides){
    for(const auto& value:savedGuides) {
        const auto v=value.toArray();
        if(v.size()!=4 || !v[2].isDouble() || !v[3].isDouble())
            throw std::invalid_argument("无效的初始滑移状态。");
        for(auto& c:data->cables)if(c.id==v.at(0).toInt()){
            const int i=v.at(1).toInt()-1;
            if(i<0 || i>=c.count()-1)throw std::invalid_argument("滑索导孔序号与基准不一致。");
            c.oldSlip[i]=v.at(2).toDouble();
            for(auto& r:data->history)if(r.elementId==c.id && r.contactIndex==i+1){
                r.slip=c.oldSlip[i];r.dissipatedEnergy=std::max(0.,v.at(3).toDouble());
            }
        }
    }
}
void SlidingCableLaw::strip(SolverTables& t)const{
    for (const auto& c : data->cables) {
        for (size_t j=0; j<c.rows.size(); ++j) {
            const int row=c.rows[j];
            const int id=c.split ? c.ids[j] : c.id;
            if (row != lineRowForElementId(t,id))
                throw std::invalid_argument("连续索单元与求解表不匹配。");
            // An automatic stress failure can zero EA during a rebuild. Do
            // not silently reapply tension to a line that has already broken.
            if (!(t.elementTable(row,2)>0.))
                throw std::invalid_argument("同一根索不能同时模拟断索和连续索滑移。");
            t.elementTable(row,2)=0.;
            t.elementTable(row,3)=0.;
        }
    }
    QJsonArray other;
    for(const auto& v:t.pulleys)if(!contains(v.toObject()["elementId"].toInt()))other.append(v);
    t.pulleys=other;
}
void SlidingCableLaw::attach(CasadiEquilibriumSystem& sys,const SolverTables& t){
    if(empty())return;
    data->compile(t,sys.dofNumber);
    auto d=data;
    sys.residualFunction=[d,f=sys.residualFunction](const Vector& x)->Vector{
        Vector v=f(x),g;
        d->evaluate(x,nullptr,&g);
        v.head(d->dofs)+=g;return v;
    };
    sys.jacobianFunction=[d,f=sys.jacobianFunction](const Vector& x)->Matrix{
        Matrix m=f(x);
        SparseMatrix K;
        d->evaluate(x,&K);
        m.topLeftCorner(d->dofs,d->dofs)+=K;
        return m;
    };
    if(sys.sparseJacobianFunction)
        sys.sparseJacobianFunction=[d,f=sys.sparseJacobianFunction](const Vector& x)->SparseMatrix{
            SparseMatrix m=f(x);
            SparseMatrix correction;
            d->evaluate(x,&correction);
            correction.conservativeResize(m.rows(),m.cols());
            m+=correction;m.makeCompressed();return m;
        };
    // Keep a hot line update from re-introducing the energy already assembled above.
    sys.setLineRestLength=[d,f=sys.setLineRestLength](int row,double length){
        for(auto& c:d->cables){
            if(row==c.row){
                c.input[0]=length-c.initial.sum();return true;
            }
            if(c.split)for(size_t j=0;j<c.rows.size();++j)if(c.rows[j]==row){
                c.input[j]=length-c.initial[j];return true;
            }
        }
        return f && f(row,length);
    };
    sys.derivativeBackendReason+=QStringLiteral(" + sliding cable AD, condensed capstan tangent");
}

void SlidingCableLaw::commit(const Vector& x){
    if(empty())return;
    const auto r=data->evaluate(x);
    data->acceptedLengths=r.rest;data->acceptedTension=r.tension;
    size_t at=0;
    for(auto& c:data->cables){
        double slip=0.;
        for(int j=0;j<c.count()-1;++j){
            const int i=j+c.first;
            slip+=c.initial[j]+c.input[j]-r.rest[i];
            auto& q=data->history.at(at++);
            const double ds=slip-c.oldSlip[j];
            q.previousState=q.state;
            q.state=ds>1.e-12?"slip_forward":ds< -1.e-12?"slip_backward":"stick";
            q.stateChanged=q.previousState!=q.state;
            q.slip=slip;c.oldSlip[j]=slip;
            q.wrapAngle=r.angle[i];q.capstanLimit=c.scale[j]*q.wrapAngle;
            q.leftLength=r.lengths[i];q.rightLength=r.lengths[i+1];
            q.leftRestLength=r.rest[i];q.rightRestLength=r.rest[i+1];
            q.leftForce=r.tension[i];q.rightForce=r.tension[i+1];
            q.logForceRatio=std::log(std::max(q.rightForce,1.e-15)/std::max(q.leftForce,1.e-15));
            q.utilization=q.capstanLimit>1.e-12 ? std::abs(q.logForceRatio)/q.capstanLimit:0.;
            q.capstanLogResidual=std::max(0.,std::abs(q.logForceRatio)-q.capstanLimit);
            q.capstanForceResidual=std::max(0.,std::max(q.leftForce,q.rightForce)-
                   std::exp(std::min(q.capstanLimit,650.))*std::min(q.leftForce,q.rightForce));
            // Conjugate to material length for U=EA*(l-L0)^2/(2*L0).
            if(q.capstanLimit>0.)
                q.dissipatedEnergy+=std::max(0.,(q.rightForce-q.leftForce)*ds*
                                             (1.+(q.leftForce+q.rightForce)/(2.*c.ea)));
        }
    }
}
const std::vector<DrivenFrictionContactStepResult>& SlidingCableLaw::records()const{return data->history;}
std::vector<double> SlidingCableLaw::segmentRestLengths()const{
    const auto& v=data->acceptedLengths;return {v.data(),v.data()+v.size()};
}
void SlidingCableLaw::applyForces(FormFindingResult& frame)const{
    for(const auto& c:data->cables){
        auto it=std::find(frame.tables.modelElementIds.begin(),frame.tables.modelElementIds.end(),c.id);
        if(it==frame.tables.modelElementIds.end())continue;
        const auto idx=static_cast<size_t>(it-frame.tables.modelElementIds.begin());
        if(idx<frame.elementForces.size() && data->acceptedTension.size()>c.first){
            frame.elementForces[idx]=data->acceptedTension[c.first];
            const double* start=data->acceptedTension.data()+c.first;
            frame.elementSegmentForces[c.id].assign(start,start+c.count());
        }
    }
}
} // namespace gt::analysis
