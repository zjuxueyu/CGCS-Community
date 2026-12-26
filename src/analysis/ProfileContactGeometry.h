#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace gt::analysis {

// In rail coordinates, with signed distance positive on the working side.
// The roller is a circle in this plane. A closed profile repeats its first point.
struct ProfileContactHit {
    Eigen::Vector2d point, normal;
    double gap = 0., curvature = 0.;
    bool endpoint = false, front = true;
    double parameter = 0.; // span index + local coordinate, for merging shared knots

    // Nonzero eigenvalue of the Hessian of signed distance, along the tangent.
    double normalDerivative(double radius) const {
        const double distance = gap + radius;
        if (endpoint) return std::abs(distance) > 1.e-14 ? 1. / distance : 0.;
        const double scale = 1. - distance * curvature;
        return scale > 1.e-10 ? -curvature / scale : 0.; // singular projection at a focal point
    }
};

class ProfileContactGeometry {
    using V = Eigen::Vector2d;
    struct Span {
        V a, b, c, d, lo, hi;
        V point(double u) const { return a + u*(b + u*(c + u*d)); }
        V tangent(double u) const { return b + u*(2.*c + 3.*u*d); }
    };
    // Ordered, pre-order BVH. Skipping a subtree jumps to 'after'; walking
    // forward still visits knots in their original order, even on a closed rail.
    struct Box {
        V lo, hi;
        int begin, end, after;
        bool leaf() const { return end-begin <= 8; }
    };
    std::vector<Span> spans_;
    std::vector<Box> boxes_;
    int side_;
    bool closed_;

    static double distance2(const V& center, const auto& box) {
        const double x=std::max({box.lo.x()-center.x(),0.,center.x()-box.hi.x()});
        const double y=std::max({box.lo.y()-center.y(),0.,center.y()-box.hi.y()});
        return x*x+y*y;
    }

    int buildBoxes(int first, int end) {
        const int index=int(boxes_.size());
        Box box{spans_[first].lo,spans_[first].hi,first,end,0};
        boxes_.push_back(box);
        if (box.leaf()) {
            for (int i=first+1;i<end;++i) {
                box.lo=box.lo.cwiseMin(spans_[i].lo);
                box.hi=box.hi.cwiseMax(spans_[i].hi);
            }
        } else {
            const int middle=first+(end-first)/2;
            const int left=buildBoxes(first,middle), right=buildBoxes(middle,end);
            box.lo=boxes_[left].lo.cwiseMin(boxes_[right].lo);
            box.hi=boxes_[left].hi.cwiseMax(boxes_[right].hi);
        }
        box.after=int(boxes_.size());
        boxes_[index]=box;
        return index;
    }

    // An endpoint is a feasible upper bound, not a contact. It lets an
    // ordered closest-point search prune the far end before finding a root.
    double initialBound2(const V& center) const {
        int i=0;
        while (!boxes_[i].leaf()) {
            const int left=i+1, right=boxes_[left].after;
            i=distance2(center,boxes_[left])<=distance2(center,boxes_[right]) ? left : right;
        }
        const auto& box=boxes_[i];
        double best=(spans_[box.end-1].point(1.)-center).squaredNorm();
        for (int j=box.begin;j<box.end;++j)
            best=std::min(best,(spans_[j].a-center).squaredNorm());
        return best;
    }

    // Isolate the roots in [0,1] using the critical points of a polynomial to
    // partition it into monotone intervals. This also finds tangential roots.
    using Coefficients = std::array<double, 6>;
    static int roots(Coefficients a, int n, Coefficients& out) {
        double scale = 0.;
        for (int i=0; i<=n; ++i) scale = std::max(scale, std::abs(a[i]));
        const double eps = 64.*std::numeric_limits<double>::epsilon()*scale;
        while (n && std::abs(a[n]) <= eps) --n;
        if (!n) return 0;
        if (n == 1) {
            const double x = -a[0]/a[1];
            if (x < -1.e-12 || x > 1.+1.e-12) return 0;
            out[0] = std::clamp(x, 0., 1.);
            return 1;
        }
        auto value = [&](double x) {
            double y = a[n];
            for (int i=n-1; i>=0; --i) y = x*y + a[i];
            return y;
        };
        Coefficients derivative{}, critical{};
        for (int i=1; i<=n; ++i) derivative[i-1] = i*a[i];
        int count = roots(derivative, n-1, critical);
        critical[count++] = 1.;
        int found = 0;
        double left = 0., fl = a[0];
        if (std::abs(fl) <= eps) out[found++] = 0.;
        for (int i=0; i<count && found<n; ++i) {
            const double right = critical[i], fr = value(right);
            if (std::abs(fr) <= eps) {
                if (!found || right-out[found-1] > 1.e-12) out[found++] = right;
            } else if (std::abs(fl) > eps && (fl < 0.) != (fr < 0.)) {
                double l = left, r = right;
                for (int k=0; k<45; ++k) {
                    const double m = .5*(l+r);
                    if ((value(m) < 0.) == (fl < 0.)) l = m;
                    else r = m;
                }
                out[found++] = .5*(l+r);
            }
            left = right;
            fl = fr;
        }
        return found;
    }

    std::vector<ProfileContactHit> query(const V& center, double radius, double margin, bool nearest,
                                         bool includeBack=false) const {
        if (!center.allFinite() || !std::isfinite(radius) || radius < 0. ||
            !std::isfinite(margin) || margin < 0.) throw std::invalid_argument("Invalid profile contact query");
        std::vector<ProfileContactHit> result;
        double limit = nearest ? std::numeric_limits<double>::infinity() : radius+margin;
        const auto padded2=[](double r) {
            const double bound=r+1.e-13+32.*std::numeric_limits<double>::epsilon()*r;
            return bound*bound;
        };
        double cutoff2=padded2(nearest ? std::sqrt(initialBound2(center)) : limit);
        const auto append = [&](int index, double u, bool cap) {
            const Span& s = spans_[index];
            const V point = s.point(u), offset = center-point, tangent = s.tangent(u);
            const double norm = tangent.norm(), distance = offset.norm();
            if (distance > limit + 1.e-13 || norm <= 1.e-15) return;
            const V n = V(-tangent.y(), tangent.x())*(side_/norm);
            const bool front = offset.dot(n) >= -1.e-14;
            if (!nearest && !includeBack && !front) return;
            const double signedDistance = front ? distance : -distance;
            const double curvature = n.dot(2.*s.c + 6.*u*s.d)/(norm*norm);
            if (!cap && 1.-signedDistance*curvature < -1.e-10) return; // local maximum
            ProfileContactHit hit{point, n, signedDistance-radius, cap ? 0. : curvature, cap, front, index+u};
            if (cap && distance > 1.e-14) hit.normal = offset/signedDistance;
            if (nearest) {
                if (distance >= limit) return;
                limit = distance;
                cutoff2 = padded2(distance);
                result.clear();
            } else if (!result.empty() && std::abs(hit.parameter-result.back().parameter) < 1.e-9) {
                return; // same minimum seen from both sides of an interpolation knot
            }
            result.push_back(hit);
        };
        const int count = int(spans_.size());
        const auto visit = [&](int i) {
            const auto& s = spans_[i];
            if (distance2(center,s)>cutoff2) return;
            const V e = s.a-center;
            if (!closed_ && i==0 && e.dot(s.b)>0.) append(i,0.,true);
            // Stationarity of squared distance to a cubic is a quintic.
            Coefficients candidates{};
            const int size = roots({e.dot(s.b), s.b.squaredNorm()+2.*e.dot(s.c),
                3.*(e.dot(s.d)+s.b.dot(s.c)), 4.*s.b.dot(s.d)+2.*s.c.squaredNorm(),
                5.*s.c.dot(s.d), 3.*s.d.squaredNorm()}, 5, candidates);
            for (int j=0; j<size; ++j) append(i,candidates[j],false);
            if (!closed_ && i+1==count && (s.point(1.)-center).dot(s.tangent(1.))<0.) append(i,1.,true);
        };
        for (int i=0;i<int(boxes_.size());) {
            const auto& box=boxes_[i];
            if (distance2(center,box)>cutoff2) {
                i=box.after;
                continue;
            }
            if (box.leaf())
                for (int j=box.begin;j<box.end;++j) visit(j);
            ++i;
        }
        // A singular nearest branch can lack a usable normal. In that rare
        // case retry without the knot bound, retaining the original fallback.
        if (nearest && result.empty()) {
            cutoff2=std::numeric_limits<double>::infinity();
            for (int i=0;i<count;++i) visit(i);
        }
        if (closed_ && result.size()>1 && count+result.front().parameter-result.back().parameter<1.e-9)
            result.pop_back();
        return result;
    }

public:
    explicit ProfileContactGeometry(const std::vector<V>& points, int side=1)
        : side_(side), closed_(points.size()>2 && (points.front()-points.back()).norm()<1.e-12) {
        if ((side!=1 && side!=-1) || points.size() < (closed_ ? 4u : 2u))
            throw std::invalid_argument("Profile needs an ordered curve and side +1 or -1");
        const int n = int(points.size())-1;
        std::vector<double> h(n), diag(n+1), coeff(n+1);
        std::vector<V> slope(n), second(n+1,V::Zero());
        for (int i=0; i<n; ++i) {
            const V delta = (closed_ && i+1==n ? points[0] : points[i+1])-points[i];
            h[i] = delta.norm();
            if (!std::isfinite(h[i]) || h[i]<1.e-12)
                throw std::invalid_argument("Invalid or repeated adjacent profile points");
            slope[i] = delta/h[i];
        }
        // Chord-length C2 interpolant. Natural boundary conditions on open
        // rails, or eliminate the single shared endpoint on periodic rails.
        if (closed_) {
            coeff[1] = -h[0];
            coeff[n-1] -= h[n-1];
        }
        for (int i=1; i<n; ++i) {
            const double w = i>1 ? h[i-1]/diag[i-1] : 0.;
            diag[i] = 2.*(h[i-1]+h[i])-w*h[i-1];
            second[i] = 6.*(slope[i]-slope[i-1])-w*second[i-1];
            coeff[i] -= w*coeff[i-1];
        }
        for (int i=n-1; i>0; --i) {
            second[i] = (second[i]-h[i]*second[i+1])/diag[i];
            coeff[i] = (coeff[i]-h[i]*coeff[i+1])/diag[i];
        }
        if (closed_) {
            second[0] = second[n] = (6.*(slope[0]-slope[n-1])-h[0]*second[1]-h[n-1]*second[n-1]) /
                (2.*(h[0]+h[n-1])+h[0]*coeff[1]+h[n-1]*coeff[n-1]);
            for (int i=1; i<n; ++i) second[i] += coeff[i]*second[0];
        }
        spans_.reserve(n);
        for (int i=0; i<n; ++i) {
            auto& s = spans_.emplace_back();
            s.a = points[i];
            s.c = .5*h[i]*h[i]*second[i];
            s.d = (h[i]*h[i]/6.)*(second[i+1]-second[i]);
            s.b = h[i]*slope[i]-s.c-s.d;
            // Convex hull of the cubic Bezier controls gives a conservative box.
            s.lo = s.hi = s.a;
            const std::array<V,3> hull{s.a+s.b/3., s.point(1.)-s.tangent(1.)/3., s.point(1.)};
            for (const auto& p : hull) { s.lo=s.lo.cwiseMin(p); s.hi=s.hi.cwiseMax(p); }
            if (s.b.norm()<1.e-14 || s.tangent(1.).norm()<1.e-14)
                throw std::invalid_argument("Profile has a cusp at a knot");
        }
        boxes_.reserve(n/2+1);
        buildBoxes(0,n);
    }

    ProfileContactHit closest(const V& center, double radius) const {
        auto hits = query(center,radius,0.,true);
        if (hits.empty()) throw std::domain_error("Undefined nearest point on profile");
        return hits.front();
    }
    std::vector<ProfileContactHit> contacts(const V& center, double radius, double margin=0.) const {
        return query(center,radius,margin,false);
    }

    // Keep the signed normal law on an already compressed face if a trial
    // centre crosses it. Never activate the opposite side of an unrelated
    // branch. Open end caps release when the roller passes around the end.
    std::vector<ProfileContactHit> continuingContacts(const V& center, double radius,
                                                      const std::vector<ProfileContactHit>& previous) const {
        if (previous.empty()) return contacts(center,radius);
        double margin = 0.;
        for (const auto& old : previous)
            margin = std::max(margin,(center-old.point).norm()-radius);
        auto result = query(center,radius,margin,false,true);
        std::erase_if(result,[&](const ProfileContactHit& h) {
            if (h.front) return h.gap > 0.;
            if (h.endpoint) return true;
            return std::none_of(previous.begin(),previous.end(),[&](const ProfileContactHit& old) {
                return !old.endpoint && old.normal.dot(h.normal)>.9 &&
                       (old.point-h.point).squaredNorm() < .25*radius*radius;
            });
        });
        return result;
    }
};

} // namespace gt::analysis
