#include "path_deviation.hpp"
#include "compute/polyline.hpp"
#include <QtConcurrentMap>
#include <array>
#include <limits>
#include <stdexcept>

namespace pathrefine {
namespace {

struct Box {
    Point low,high;

    Box(Point a,Point b) :
        low{std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)},
        high{std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)} {}

    void include(Point p) {
        low=Box(low,p).low;
        high=Box(high,p).high;
    }

    double distance_sq_to(const Box& other) const {
        const Point gap{std::max({0.,low.x-other.high.x,other.low.x-high.x}),
            std::max({0.,low.y-other.high.y,other.low.y-high.y}),
            std::max({0.,low.z-other.high.z,other.low.z-high.z})};
        return norm_sq(gap);
    }

    double distance_sq_to(Point point) const {
        const Point gap{std::max({0.,low.x-point.x,point.x-high.x}),
            std::max({0.,low.y-point.y,point.y-high.y}),
            std::max({0.,low.z-point.z,point.z-high.z})};
        return norm_sq(gap);
    }
};

struct Nearest {
    Point position;
    std::size_t edge;
    double distance;
};

// A balanced bounding-box tree over consecutive edges of one imported cutting run.
class EdgeIndex {
public:
    explicit EdgeIndex(const StoredPoints& points) : points_(points) {
        const auto count=std::max<std::size_t>(1,points.size()-1);
        edges_.reserve(count);
        for (std::size_t i=0;i<count;++i) {
            const auto direction=end(i)-start(i);
            edges_.push_back({direction,norm_sq(direction)});
        }
        build(0,count);
    }

    // Queries in the group's box may use these leaves only up to radius_sq.
    // Beyond it an omitted leaf could change the nearest edge or certificate.
    struct Neighborhood {
        std::array<std::size_t,8> leaves{};
        std::size_t count=0;
        double radius_sq=0;
    };

    Neighborhood neighborhood(const Nearest& a,const Nearest& b) const {
        // Distance to the reference changes by at most the distance traveled.
        const double radius=std::max(a.distance,b.distance)+.5*norm(b.position-a.position);
        return neighborhood(Box(a.position,b.position),radius);
    }

    Neighborhood neighborhood(const Box& bounds,double radius) const {
        Neighborhood local;
        const auto& p=bounds.low;
        const auto& q=bounds.high;
        const double scale=std::max({radius,std::abs(p.x),std::abs(p.y),std::abs(p.z),
                                     std::abs(q.x),std::abs(q.y),std::abs(q.z)});
        const double padded=radius+64*std::numeric_limits<double>::epsilon()*scale;
        local.radius_sq=padded*padded;
        if (!collect_leaves(0,bounds,local.radius_sq,local)) { local.count=0; }
        return local;
    }

    Nearest nearest(Point p,std::size_t hint,const Neighborhood* local=nullptr) const {
        auto edge=hint;
        double best=edge_distance_sq(p,edge);
        if (local && local->count) {
            bool tied=false;
            for (std::size_t k=0;k<local->count;++k) {
                const auto& leaf=nodes_[local->leaves[k]];
                if (leaf.box.distance_sq_to(p)>best) { continue; }
                for (auto i=leaf.begin;i<leaf.end;++i) {
                    const double d=edge_distance_sq(p,i);
                    if (d<best) { best=d; edge=i; tied=false; }
                    else if (d==best && edge!=hint && i!=edge) { tied=true; }
                }
            }
            if (!tied && best<local->radius_sq) { return {p,edge,std::sqrt(best)}; }
            // The full traversal also resolves ties in the original order.
            return nearest(p,hint);
        }
        if (nodes_[0].box.distance_sq_to(p)<best) { visit_nearest(0,p,edge,best); }
        return {p,edge,std::sqrt(best)};
    }

    bool fits(const Nearest& a,const Nearest& b,const Nearest& mid,const Neighborhood* local) const {
        constexpr double error=min_deviation_scale_mm/128;
        const double left=a.distance,right=b.distance;
        if (std::abs(mid.distance-(left+right)*.5)>error) { return false; }

        // Distance to any single reference edge is convex. Its endpoint values
        // bound the entire chord from above, including values beyond the current color scale.
        if (edge_distance_sq(a.position,mid.edge)>(left+error)*(left+error) ||
             edge_distance_sq(b.position,mid.edge)>(right+error)*(right+error)) { return false; }

        const double cutoff=std::max(left,right)-error;
        if (cutoff<=0) { return true; }
        const double cutoff_sq=cutoff*cutoff;
        const Box query(a.position,b.position);
        const auto half=(b.position-a.position)*.5;
        const auto above=[&](std::size_t node) {
            return above_lower_bound(node,query,mid.position,half,left-error,right-error,cutoff_sq);
        };
        if (!local || !local->count || cutoff_sq>=local->radius_sq) { return above(0); }
        for (std::size_t k=0;k<local->count;++k) {
            if (!above(local->leaves[k])) { return false; }
        }
        return true;
    }

private:
    struct Node {
        Box box;
        std::size_t begin,end,right_child=0;
    };
    const StoredPoints& points_;
    struct Edge { Point direction; double length_sq; };
    std::vector<Edge> edges_;
    std::vector<Node> nodes_;

    Point start(std::size_t edge) const { return points_[edge].precise(); }
    Point end(std::size_t edge) const { return points_[std::min(edge+1,points_.size()-1)].precise(); }
    double edge_distance_sq(Point p,std::size_t edge) const {
        return norm_sq(edge_offset(p,edge));
    }
    Point edge_offset(Point p,std::size_t edge) const {
        const auto& e=edges_[edge];
        return segment_projection_offset(p-start(edge),e.direction,e.length_sq,0);
    }

    std::size_t build(std::size_t begin,std::size_t end_edge) {
        const auto index=nodes_.size();
        Box bounds(start(begin),end(end_edge-1));
        nodes_.push_back({bounds,begin,end_edge});
        if (end_edge-begin<=8) {
            for (auto i=begin;i<end_edge;++i) {
                bounds.include(start(i));
            }
        } else {
            const auto middle=begin+(end_edge-begin)/2;
            const auto left=build(begin,middle),right=build(middle,end_edge);
            nodes_[index].right_child=right;
            bounds.low=Box(nodes_[left].box.low,nodes_[right].box.low).low;
            bounds.high=Box(nodes_[left].box.high,nodes_[right].box.high).high;
        }
        nodes_[index].box=bounds;
        return index;
    }

    bool collect_leaves(std::size_t index,const Box& box,double radius_sq,Neighborhood& local) const {
        const auto& node=nodes_[index];
        if (node.box.distance_sq_to(box)>radius_sq) { return true; }
        if (node.right_child) {
            return collect_leaves(index+1,box,radius_sq,local) &&
                   collect_leaves(node.right_child,box,radius_sq,local);
        }
        if (local.count==local.leaves.size()) { return false; }
        local.leaves[local.count++]=index;
        return true;
    }

    void visit_nearest(std::size_t index,Point p,std::size_t& edge,double& best) const {
        const auto& node=nodes_[index];
        if (node.right_child) {
            auto first=index+1,second=node.right_child;
            double first_bound=nodes_[first].box.distance_sq_to(p),second_bound=nodes_[second].box.distance_sq_to(p);
            if (first_bound>second_bound) {
                std::swap(first,second);
                std::swap(first_bound,second_bound);
            }
            if (first_bound<best) { visit_nearest(first,p,edge,best); }
            if (second_bound<best) { visit_nearest(second,p,edge,best); }
        } else {
            for (auto i=node.begin;i<node.end;++i) {
                const auto d=edge_distance_sq(p,i);
                if (d<best) { best=d; edge=i; }
            }
        }
    }

    bool above_lower_bound(std::size_t index,const Box& query,Point middle,Point half_chord,
                           double left,double right,double cutoff_sq) const {
        const auto& node=nodes_[index];
        if (node.box.distance_sq_to(query)>=cutoff_sq) { return true; }
        if (node.right_child) {
            return above_lower_bound(index+1,query,middle,half_chord,left,right,cutoff_sq) &&
                above_lower_bound(node.right_child,query,middle,half_chord,left,right,cutoff_sq);
        }
        for (auto i=node.begin;i<node.end;++i) {
            // The supporting plane through the closest point gives a linear lower
            // bound on distance to this edge everywhere along the current chord.
            const auto normal=edge_offset(middle,i);
            const double distance=norm(normal);
            const double slope=distance>0 ? dot(half_chord,normal)/distance : 0;
            if (distance-slope<left || distance+slope<right) { return false; }
        }
        return true;
    }
};

void sample_chord(const EdgeIndex& index,const Nearest& a,const Nearest& b,
                  std::vector<DeviationSample>& samples,const std::function<bool()>& canceled,
                  const EdgeIndex::Neighborhood* local=nullptr) {
    if (canceled && canceled()) { return; }
    const auto mid=index.nearest((a.position+b.position)*.5,a.edge,local);
    if (!same_point(a.position,mid.position) && !same_point(b.position,mid.position) &&
        !index.fits(a,b,mid,local)) {
        // Build a chord-local neighborhood if the block supplied none.
        EdgeIndex::Neighborhood children;
        if (!local) { children=index.neighborhood(a,b); local=&children; }
        sample_chord(index,a,mid,samples,canceled,local);
        sample_chord(index,mid,b,samples,canceled,local);
    } else {
        samples.push_back({b.position,b.distance});
    }
}

} // namespace

DeviationProfile sample_path_deviation(const std::vector<Segment>& current,const Toolpath& imported,
                                       const std::function<bool()>& canceled) {
    std::vector<std::optional<EdgeIndex>> indices(imported.segments.size());
    // The GUI already invokes this function from the global worker pool.
    QThreadPool sampling_pool;
    DeviationProfile profile;
    profile.reserve(current.size());
    for (const auto& segment : current) {
        if (canceled && canceled()) { return {}; }
        auto& samples=profile.emplace_back();
        if (segment.points.size()<2) { continue; }
        const auto id=segment.metadata.imported_segment;
        const auto& reference=imported.segments.at(id).points;
        samples.reserve(segment.points.size());
        if (equal_points(segment.points,reference)) {
            for (auto point : segment.points) { samples.push_back({point.precise(),0}); }
            continue;
        }
        if (reference.empty()) { throw std::invalid_argument("The imported cutting run is empty."); }
        auto& index=indices[id];
        if (!index) { index.emplace(reference); }
        const auto first=index->nearest(segment.points.front().precise(),0);
        samples.push_back({first.position,first.distance});
        constexpr std::size_t block_edges=256;
        const auto edges=segment.points.size()-1;
        if (edges<=block_edges) {
            auto a=first;
            for (std::size_t i=1;i<=edges;++i) {
                if (canceled && canceled()) { return {}; }
                const auto b=index->nearest(segment.points[i].precise(),a.edge);
                sample_chord(*index,a,b,samples,canceled);
                a=b;
            }
        } else {
            std::vector<Nearest> vertices(segment.points.size());
            vertices.front()=first;
            constexpr std::size_t group_edges=16;
            struct Block {
                std::size_t begin,end;
                std::vector<DeviationSample> samples;
                std::array<EdgeIndex::Neighborhood,(block_edges+group_edges-1)/group_edges> neighborhoods;
            };
            std::vector<Block> blocks;
            blocks.reserve(1+(edges-1)/block_edges);
            for (std::size_t i=1;i<vertices.size();i+=block_edges) {
                blocks.push_back({i,std::min(i+block_edges,vertices.size()),{},{}});
            }
            QtConcurrent::blockingMap(&sampling_pool,blocks,[&](Block& block) {
                auto hint=first.edge;
                for (auto begin=block.begin;begin<block.end;begin+=group_edges) {
                    const auto end=std::min(begin+group_edges,block.end);
                    Box bounds(segment.points[begin-1].precise(),segment.points[begin].precise());
                    for (auto i=begin+1;i<end;++i) { bounds.include(segment.points[i].precise()); }
                    // Estimate the search radius from local spacing and the last measured distance.
                    // Both nearest() and fits() check it before accepting a local answer.
                    const double spacing=norm(bounds.high-bounds.low)/double(end-begin);
                    const double radius=spacing+(begin==block.begin ? 0 : vertices[begin-1].distance);
                    auto& local=block.neighborhoods[(begin-block.begin)/group_edges];
                    local=index->neighborhood(bounds,radius);
                    for (auto i=begin;i<end;++i) {
                        if (canceled && canceled()) { return; }
                        vertices[i]=index->nearest(segment.points[i].precise(),hint,&local);
                        hint=vertices[i].edge;
                    }
                }
            });
            if (canceled && canceled()) { return {}; }
            // At equal distances the incoming edge hint wins. Replay only the
            // block prefix until its hint matches the sequential traversal.
            for (const auto& block : blocks) {
                if (vertices[block.begin-1].edge==first.edge) { continue; }
                for (auto i=block.begin;i<block.end;++i) {
                    if (canceled && canceled()) { return {}; }
                    const auto& local=block.neighborhoods[(i-block.begin)/group_edges];
                    const auto ordered=index->nearest(vertices[i].position,vertices[i-1].edge,&local);
                    if (ordered.edge==vertices[i].edge) { break; }
                    vertices[i]=ordered;
                }
            }
            QtConcurrent::blockingMap(&sampling_pool,blocks,[&](Block& block) {
                block.samples.reserve(block.end-block.begin);
                for (auto i=block.begin;i<block.end;++i) {
                    if (canceled && canceled()) { return; }
                    const auto& local=block.neighborhoods[(i-block.begin)/group_edges];
                    sample_chord(*index,vertices[i-1],vertices[i],block.samples,canceled,local.count ? &local : nullptr);
                }
            });
            if (canceled && canceled()) { return {}; }
            std::size_t size=samples.size();
            for (const auto& block : blocks) { size+=block.samples.size(); }
            samples.reserve(size);
            for (const auto& block : blocks) { samples.insert(samples.end(),block.samples.begin(),block.samples.end()); }
        }
        if (canceled && canceled()) { return {}; }
    }
    return profile;
}

} // namespace pathrefine
