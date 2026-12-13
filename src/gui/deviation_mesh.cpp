#include "deviation_mesh.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace pathrefine {
namespace {

constexpr std::size_t block_edges=2048;
constexpr float max_merge_pixels=.25f;

float max_plane_value(const Bounds& box,const QVector4D& plane) {
    const auto& low=box.minimum;
    const auto& high=box.maximum;
    return plane.x()*(plane.x()<0 ? low.x() : high.x())+
           plane.y()*(plane.y()<0 ? low.y() : high.y())+
           plane.z()*(plane.z()<0 ? low.z() : high.z())+plane.w();
}

} // namespace

std::shared_ptr<const DeviationMesh> build_deviation_mesh(const std::vector<Segment>& segments,
    const DeviationProfile& profile,const std::function<bool()>& canceled) {
    auto mesh=std::make_shared<DeviationMesh>();
    std::size_t size=0;
    for (const auto& run : profile) { size+=run.size(); }
    constexpr auto capacity=std::numeric_limits<int>::max()/sizeof(DeviationVertex);
    if (size>capacity) { throw std::length_error("The deviation preview exceeds the GPU buffer size limit."); }

    // Choose overview vertices before allocating the full buffer. Target a
    // 3072-pixel view of the run and check the actual projection at draw time.
    std::vector<int> indices;
    std::size_t offset=0;
    for (std::size_t r=0;r<profile.size();++r) {
        const auto& run=profile[r];
        const auto& path=segments.at(r).points;
        Bounds bounds;
        bounds.include(path);
        const double step=bounds.extent()*max_merge_pixels/3072;
        std::size_t next_point=1;
        for (std::size_t start=0;start+1<run.size();start+=block_edges) {
            if (canceled && canceled()) { return {}; }
            const auto end=std::min(start+block_edges,run.size()-1);
            const DeviationMesh::Strip detail{int(offset+start),int(end-start+1)};
            const auto before=indices.size();
            if (indices.empty() || indices.back()!=detail.first) { indices.push_back(detail.first); }
            const auto first=indices.size()-1;
            Bounds box;
            box.include(store_point(run[start].position));
            std::size_t last=start;
            double longest_sq=0;
            for (auto i=start+1;i<=end;++i) {
                const auto point=store_point(run[i].position);
                box.include(point);
                if (run.size()==path.size()) { continue; }
                // Sampling emits every original chord endpoint in order.
                // Never merge across a bend, peak, valley or plateau boundary.
                if (next_point<path.size() && same_point(run[i].position,path[next_point].precise())) {
                    ++next_point;
                } else if (i<end && (run[i].distance-run[i-1].distance)*(run[i+1].distance-run[i].distance)>0 &&
                           distance_sq(run[last].position,run[i+1].position)<=step*step) {
                    continue;
                }
                if (i>last+1) {
                    const auto previous=store_point(run[last].position);
                    longest_sq=std::max(longest_sq,distance_sq(previous.precise(),point.precise()));
                }
                indices.push_back(int(offset+i));
                last=i;
            }
            DeviationMesh::Strip overview=detail;
            if (longest_sq>0 && size+indices.size()<=capacity) {
                overview={int(size+first),int(indices.size()-first)};
            } else {
                indices.resize(before);
            }
            mesh->blocks.push_back({box,detail,overview,float(std::sqrt(longest_sq))});
        }
        offset+=run.size();
    }
    auto& vertices=mesh->vertices;
    vertices.reserve(size+indices.size());
    for (const auto& run : profile) {
        for (const auto& sample : run) {
            vertices.push_back({store_point(sample.position),float(sample.distance)});
            mesh->maximum=std::max(mesh->maximum,sample.distance);
        }
        if (canceled && canceled()) { return {}; }
    }
    for (const auto index : indices) { vertices.push_back(vertices[index]); }
    return mesh;
}

void DeviationMesh::visible_strips(const QMatrix4x4& matrix,QSize pixels,float line_width,
                                   std::vector<int>& first,std::vector<int>& count) const {
    first.clear();
    count.clear();
    if (pixels.isEmpty()) { return; }
    const auto w=matrix.row(3);
    const auto x=matrix.row(0),y=matrix.row(1);
    // Expand the side planes for the line footprint and multisample coverage.
    const float margin=line_width+2;
    const auto wx=w*(1+margin/pixels.width()),wy=w*(1+margin/pixels.height());
    const QVector4D planes[]={wx+x,wx-x,wy+y,wy-y,w+matrix.row(2),w-matrix.row(2)};
    // Bound perspective magnification at the closest depth in the block,
    // including the radial motion caused by a change in depth.
    const float focal=.5f*pixels.width()*x.toVector3D().length();
    const float radius=.5f*std::hypot(pixels.width()+margin,pixels.height()+margin);
    const float scale=std::hypot(focal,radius);
    for (const auto& block : blocks) {
        const auto& box=block.bounds;
        if (std::any_of(std::begin(planes),std::end(planes),[&](const auto& p) { return max_plane_value(box,p)<0; })) { continue; }
        const float depth=-max_plane_value(box,-w);
        const auto strip=block.longest_merge*scale<=max_merge_pixels*depth ? block.overview : block.detail;
        // Only consecutive blocks of the same cut and detail level share a vertex.
        if (!first.empty() && first.back()+count.back()-1==strip.first) {
            count.back()+=strip.count-1;
        } else {
            first.push_back(strip.first);
            count.push_back(strip.count);
        }
    }
}

} // namespace pathrefine
