#include "curvature_comb.hpp"
#include "compute/polyline.hpp"
#include <limits>

namespace pathrefine {
namespace {

// Carry the sampling phase across smooth joins, even across spline knots.
struct Sampler {
    double spacing;
    const std::function<bool()>& canceled;
    CurvatureComb runs;
    std::vector<CombSample> run;
    std::optional<CombSample> last;
    double next=0;
    std::size_t count=0;

    void add(CombSample sample) {
        if (!finite_point(sample.curvature)) {
            if (!run.empty()) { runs.emplace_back(std::move(run)); run.clear(); }
            return;
        }
        if (++count>2'000'000) { throw std::invalid_argument("Increase Spacing to display at most two million teeth."); }
        run.push_back(sample);
    }
    void finish() {
        if (last && finite_point(last->curvature) &&
            (run.empty() || !same_point(run.back().position,last->position) ||
             !same_point(run.back().curvature,last->curvature))) { add(*last); }
        if (!run.empty()) { runs.emplace_back(std::move(run)); run.clear(); }
        next=0;
        last.reset();
    }
    template<class Evaluate>
    void interval(double length,Evaluate evaluate,bool keep_end=true) {
        if (!(length>0)) { return; }
        for (;next<length;next+=spacing) {
            if (canceled && canceled()) { return; }
            add(evaluate(next/length));
        }
        next-=length;
        if (keep_end) { last=evaluate(1.); }
    }
};

struct CircleEstimate {
    Point curvature;
    Point uncertainty;
};

Point rounding_step(Point p,Point a,Point b) {
    const auto magnitude=[](double x,double y,double z) {
        return std::max({std::abs(x),std::abs(y),std::abs(z)});
    };
    const Point scale{magnitude(p.x,a.x,b.x),magnitude(p.y,a.y,b.y),magnitude(p.z,a.z,b.z)};
    return scale*std::numeric_limits<float>::epsilon();
}

// Project the XYZ rounding budget onto the direction being tested. A large
// coordinate on one axis must not hide a small bend on another.
bool resolved(Point value,Point uncertainty) {
    return norm_sq(value)>dot({std::abs(value.x),std::abs(value.y),std::abs(value.z)},uncertainty);
}

bool sharp_turn(Point a,Point p,Point b) {
    // Rounding a very short edge can create a large apparent turn.
    return direction_angle(p-a,b-p)>=std::acos(-1.)/6 &&
           resolved(point_to_segment_offset(p,a,b,0),rounding_step(p,a,b));
}

CircleEstimate circle_estimate(Point p,Point a,Point b,bool interior) {
    const Point u=a-p,v=b-p;
    const double lu=norm(u),lv=norm(v),chord=norm(b-a);
    const Point invalid{std::numeric_limits<double>::quiet_NaN(),0,0};
    if (!lu || !lv || !chord) { return {invalid,{}}; }
    const Point normal=cross(u/lu,v/lv);
    const double sine=norm(normal);
    if (!sine && interior && dot(u,v)>0) { return {invalid,{}}; }

    // The second difference amplifies position error by 4/(h1*h2).
    // Allow one float step per coordinate, including rounding of edge lengths.
    const Point precision=rounding_step(p,a,b);
    const Point uncertainty=precision*(4/(lu*(interior ? lv : chord)));
    if (!sine) { return {{},uncertainty}; }
    const Point direction=cross(v/lv,normal)*lu+cross(normal,u/lu)*lv;
    return {direction*((2*sine/chord)/norm(direction)),uncertainty};
}

Point polyline_curvature(const Points& points,std::size_t i,bool closed) {
    const auto last=points.size()-1;
    if (closed && i==last) { i=0; }
    CircleEstimate best{};
    // Widen the three-point circle only within this smooth span. Wrap around
    // a closed seam and use one-sided samples near open ends.
    for (std::size_t step=1;2*step<=(closed ? last-1 : last);step*=2) {
        const bool interior=closed || (step<=i && i+step<=last);
        std::size_t a,b;
        if (closed) {
            a=(i+last-step)%last;
            b=(i+step)%last;
        } else if (interior) {
            a=i-step;
            b=i+step;
        } else if (i+2*step<=last) {
            a=i+step;
            b=i+2*step;
        } else if (i>=2*step) {
            a=i-step;
            b=i-2*step;
        } else { break; }

        const auto candidate=circle_estimate(points[i],points[a],points[b],interior);
        if (!finite_point(candidate.curvature)) {
            if (step==1) { return candidate.curvature; }
            break;
        }
        // A change larger than rounding can explain is a real local feature.
        if (step>1 && resolved(candidate.curvature-best.curvature,candidate.uncertainty+best.uncertainty)) { break; }
        best=candidate;
        // A relative uncertainty of 1/64 corresponds to about one degree.
        if (norm_sq(best.curvature)>=64*64*norm_sq(best.uncertainty)) { break; }
    }
    return resolved(best.curvature,best.uncertainty) ? best.curvature : Point{};
}

void sample_polyline_span(const Points& p,bool closed,Sampler& out) {
    if (p.size()<2) { return; }
    // On dense paths most edges contain no tooth. Only estimate curvature
    // at the endpoints used for interpolation or at a break in the envelope.
    std::optional<Point> left;
    for (std::size_t i=1;i<p.size();++i) {
        if (out.canceled && out.canceled()) { return; }
        const bool end=i+1==p.size() || sharp_turn(p[i-1],p[i],p[i+1]);
        std::optional<Point> right;
        out.interval(norm(p[i]-p[i-1]),[&](double t) {
            if (!left) { left=polyline_curvature(p,i-1,closed); }
            if (!right) { right=polyline_curvature(p,i,closed); }
            Point curvature=*left*(1-t)+*right*t;
            if (!finite_point(*left) && t>0) { curvature=*right; }
            if (!finite_point(*right) && t<1) { curvature=*left; }
            return CombSample{p[i-1]*(1-t)+p[i]*t,curvature};
        },end);
        if (end) { out.finish(); }
        left=right;
    }
}

void sample_polyline(const StoredPoints& path,std::size_t begin,std::size_t end,
                     const CornerIndices& corners,Sampler& out) {
    const auto first=std::lower_bound(corners.begin(),corners.end(),begin);
    const auto past=std::upper_bound(first,corners.end(),end);
    const bool loop=begin==0 && end+1==path.size() && same_point(path[begin].precise(),path[end].precise());
    Points span;
    // On a loop, start at a protected corner so a smooth seam stays inside a span.
    const auto start=loop && first!=past ? *first : begin;
    auto visit=[&](std::size_t from,std::size_t to) {
        auto corner=std::lower_bound(first,past,from);
        for (auto i=from;i<=to;++i) {
            if (out.canceled && out.canceled()) { return; }
            const auto point=path[i].precise();
            if (span.empty() || !same_point(point,span.back())) { span.push_back(point); }
            if (corner!=past && *corner==i) {
                sample_polyline_span(span,false,out);
                span.assign(1,point);
                ++corner;
            }
        }
    };
    visit(start,end);
    if (start>begin) { visit(begin+1,start); }
    sample_polyline_span(span,loop && first==past && span.size()>3,out);
}

// Hermite form on one clipped cubic. One-sided endpoint velocities are
// essential at repeated knots. Derivatives below use the local [0,1] scale.
struct Cubic {
    Point origin,linear,quadratic,cubic;
    Point velocity(double t) const { return linear+(quadratic*2+cubic*(3*t))*t; }
    CombSample sample(double t) const {
        const Point v=velocity(t),a=quadratic*2+cubic*(6*t);
        const double speed=norm(v);
        const Point p=origin+(linear+(quadratic+cubic*t)*t)*t;
        if (speed<=1e-13*std::max({norm(linear),norm(quadratic),norm(cubic)})) {
            return {p,{std::numeric_limits<double>::quiet_NaN(),0,0}};
        }
        const Point tangent=v/speed;
        return {p,(a-tangent*dot(tangent,a))/(speed*speed)};
    }
    double length(double lo,double hi) const {
        // Five-point Gauss-Legendre on a subinterval.
        const double mid=(hi+lo)/2,half=(hi-lo)/2;
        double sum=.5688888888888889*norm(velocity(mid));
        for (auto [x,w] : {std::pair{.5384693101056831,.4786286704993665},
                             std::pair{.9061798459386640,.2369268850561891}}) {
            sum+=w*(norm(velocity(mid-half*x))+norm(velocity(mid+half*x)));
        }
        return sum*half;
    }
};

void sample_cubic(const Cubic& c,Sampler& out) {
    // Split at possible stationary points so an envelope never bridges a cusp.
    const Point a=c.cubic*3,b=c.quadratic*2,d=c.linear;
    const std::array<std::array<double,3>,3> components{{
        {a.x,b.x,d.x},{a.y,b.y,d.y},{a.z,b.z,d.z}
    }};
    const auto strongest=std::max_element(components.begin(),components.end(),[](auto x,auto y) {
        return std::abs(x[0])+std::abs(x[1]) < std::abs(y[0])+std::abs(y[1]);
    });
    const auto [A,B,C]=*strongest;
    std::vector<double> cuts{0,1};
    const auto root=[&](double t) {
        if (t>0 && t<1 && !finite_point(c.sample(t).curvature)) { cuts.push_back(t); }
    };
    if (B!=0 && A==0) { root(-C/B); }
    else if (A!=0 && B*B>=4*A*C) {
        const double q=-.5*(B+std::copysign(std::sqrt(B*B-4*A*C),B));
        root(q/A);
        if (q) { root(C/q); }
    }
    std::sort(cuts.begin(),cuts.end());
    for (std::size_t i=1;i<cuts.size();++i) {
        if (i>1) { out.finish(); }
        for (int j=0;j<4;++j) {
            const double lo=cuts[i-1]+(cuts[i]-cuts[i-1])*j/4;
            const double hi=cuts[i-1]+(cuts[i]-cuts[i-1])*(j+1)/4;
            const double length=c.length(lo,hi);
            out.interval(length,[&](double fraction) {
                if (fraction<=0 || fraction>=1) { return c.sample(fraction<=0 ? lo : hi); }
                double left=lo,right=hi;
                for (int n=0;n<32;++n) {
                    const double mid=(left+right)/2;
                    if (c.length(lo,mid)<length*fraction) { left=mid; } else { right=mid; }
                }
                return c.sample((left+right)/2);
            });
        }
    }
}
} // namespace

CurvatureComb calculate_curvature_comb(const std::vector<Segment>& segments,double spacing,
                                       const std::vector<CornerIndices>& corner_indices,
                                       const std::function<bool()>& canceled) {
    if (!(spacing>0) || !std::isfinite(spacing)) { throw std::invalid_argument("Spacing must be finite and positive."); }
    Sampler out{spacing,canceled,{}, {}, {}};
    const CornerIndices empty;
    for (std::size_t i=0;i<segments.size();++i) {
        const auto& segment=segments[i];
        const auto& corners=corner_indices.empty() ? empty : corner_indices.at(i);
        if (canceled && canceled()) { return {}; }
        if (segment.points.empty()) { continue; }
        std::size_t cursor=0;
        const DisplaySpline* previous=nullptr;
        Spline derivative;
        Point tangent{};
        int hint=0;
        for (const auto& range : segment.curves) {
            if (canceled && canceled()) { return {}; }
            const auto* geometry=range.geometry.get();
            if (cursor<range.begin) {
                out.finish();
                sample_polyline(segment.points,cursor,std::size_t(range.begin),corners,out);
            }
            if (geometry!=previous) {
                out.finish();
                derivative=geometry->curve.derivative();
                hint=0;
            }
            const double lo=range.parameter(range.begin),hi=range.parameter(range.end);
            const Point p=geometry->curve.evaluate(lo,hint),q=geometry->curve.evaluate(hi,hint,true);
            const Point v=derivative.evaluate(lo,hint)*(hi-lo),w=derivative.evaluate(hi,hint,true)*(hi-lo);
            const Cubic c{geometry->origin+p,v,(q-p)*3-v*2-w,(p-q)*2+v+w};
            const auto k=c.sample(0).curvature;
            if (out.last && (!finite_point(k) || !finite_point(out.last->curvature) ||
                direction_angle(tangent,v)>1e-7 ||
                norm(out.last->curvature-k)>1e-8*std::max({1.,norm(out.last->curvature),norm(k)}))) {
                out.finish();
            }
            sample_cubic(c,out);
            previous=geometry;
            tangent=w;
            cursor=std::size_t(range.end);
        }
        out.finish();
        if (cursor+1<segment.points.size()) { sample_polyline(segment.points,cursor,segment.points.size()-1,corners,out); }
    }
    if (canceled && canceled()) { return {}; }
    return std::move(out.runs);
}
}
