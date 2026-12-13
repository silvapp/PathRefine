#include "scene.hpp"
#include <algorithm>
#include <functional>

namespace pathrefine {
namespace {
constexpr int lines=0x0001,points=0x0000,triangles=0x0004;
QVector4D rgba(const QString& color,double intensity=1,double alpha=1) {
    const QColor c(color);
    return {float(c.redF()*intensity),float(c.greenF()*intensity),float(c.blueF()*intensity),float(alpha)};
}
// A knot can fall inside an output chord, especially after adaptive resampling.
StoredPoint point_at(const StoredPoints& path,double position) {
    const auto index=std::size_t(position);
    const double t=position-double(index);
    if (t==0) { return path[index]; }
    const auto start=path[index].precise();
    return store_point(start+(path[index+1].precise()-start)*t);
}
class Builder {
public:
    Scene scene;
    void vertex(QVector3D p,QVector4D c) { scene.vertices.push_back({p.x(),p.y(),p.z(),c.x(),c.y(),c.z(),c.w()}); }
    void vertex(StoredPoint p,QVector4D c) { vertex(QVector3D(p.x,p.y,p.z),c); }
    void batch(SceneLayer layer,int mode,float width,const std::function<void()>& add) {
        const auto first=scene.vertices.size(); add();
        const auto count=scene.vertices.size()-first;
        if (count) { scene.batches.push_back({layer,mode,int(first),int(count),width}); }
    }
    void polyline(const StoredPoints& path,QVector4D color) {
        for (std::size_t i=1;i<path.size();++i) { vertex(path[i-1],color); vertex(path[i],color); }
    }
};
} // namespace

Scene build_scene(const Toolpath& path,MaterialSize material,const UiConfig& ui,const PathSelection& selection,
                  const Points& detected_corners,
                  const std::vector<SplineRanges>* spline_spans,const CurvatureComb* comb) {
    Builder b;
    b.scene.bounds=path_bounds(path);
    float x0=0,x1=1,y0=0,y1=1;
    if (material.x>0 && material.y>0) {
        x1=material.x; y1=material.y;
        if (ui.origin_position.contains("Right")) { x0=-x1; x1=0; }
        if (ui.origin_position.contains("Top")) { y0=-y1; y1=0; }
    } else if (b.scene.bounds.valid) {
        x0=b.scene.bounds.minimum.x(); x1=b.scene.bounds.maximum.x();
        y0=b.scene.bounds.minimum.y(); y1=b.scene.bounds.maximum.y();
        if (x1-x0<1) { x1=x0+1; } if (y1-y0<1) { y1=y0+1; }
    }
    const float bottom=-std::max(0.,material.z);
    const QVector3D corners[]={{x0,y0,0},{x1,y0,0},{x1,y1,0},{x0,y1,0},
        {x0,y0,bottom},{x1,y0,bottom},{x1,y1,bottom},{x0,y1,bottom}};
    const int faces[][4]={{0,1,2,3},{4,7,6,5},{0,4,5,1},{1,5,6,2},{2,6,7,3},{3,7,4,0}};
    b.batch(SceneLayer::Material,triangles,1,[&] {
        for (int f=0;f<(material.z>0 ? 6 : 1);++f) {
            for (int index : {0,1,2,0,2,3}) { b.vertex(corners[faces[f][index]],rgba(ui.material_block_color,1,.22)); }
        }
    });
    b.batch(SceneLayer::MaterialEdges,lines,1,[&] {
        for (int z=0;z<(material.z>0 ? 2 : 1);++z) {
            for (int i=0;i<4;++i) {
                b.vertex(corners[z*4+i],rgba(ui.material_block_color,1,.65));
                b.vertex(corners[z*4+(i+1)%4],rgba(ui.material_block_color,1,.65));
                if (z) { b.vertex(corners[i],rgba(ui.material_block_color,1,.65)); b.vertex(corners[4+i],rgba(ui.material_block_color,1,.65)); }
            }
        }
    });
    const auto low=rgba(ui.toolpath_min_color,ui.toolpath_min_intensity),high=rgba(ui.toolpath_max_color,ui.toolpath_max_intensity);
    b.batch(SceneLayer::Toolpath,lines,1,[&] {
        static const QVector4D palette[]={{.50f,.72f,1,1},{1,.74f,.26f,1},{.8f,.55f,1,1},{.56f,.90f,.42f,1}};
        std::size_t palette_offset=0;
        for (std::size_t i=0;i<path.segments.size();++i) {
            const auto& vertices=path.segments[i].points;
            if (vertices.size()<2) { continue; }
            float minimum=vertices.front().z,maximum=minimum;
            for (auto p : vertices) { minimum=std::min(minimum,p.z); maximum=std::max(maximum,p.z); }
            const auto depth_color=[&](StoredPoint p) {
                const float t=maximum>minimum ? (p.z-minimum)/(maximum-minimum) : 1;
                return low*(1-t)+high*t;
            };
            const auto draw_range=[&](double begin,double end,const auto& color) {
                if (begin>=end) { return; }
                auto current=point_at(vertices,begin);
                const auto edge_to=[&](StoredPoint next) {
                    b.vertex(current,color(current)); b.vertex(next,color(next));
                    current=next;
                };
                for (auto v=std::size_t(begin)+1;double(v)<end;++v) { edge_to(vertices[v]); }
                edge_to(point_at(vertices,end));
            };

            double cursor=0;
            std::size_t span_count=0;
            if (spline_spans && i<spline_spans->size()) {
                for (const auto& range : (*spline_spans)[i]) {
                    draw_range(cursor,range.begin,depth_color);
                    const auto shade=palette[(palette_offset+range.id)%std::size(palette)];
                    draw_range(range.begin,range.end,[shade](StoredPoint) { return shade; });
                    cursor=range.end;
                    span_count=std::max(span_count,range.id+1);
                }
            }
            draw_range(cursor,double(vertices.size()-1),depth_color);
            palette_offset+=span_count;
        }
    });
    for (const auto layer : {SceneLayer::Plunges,SceneLayer::Rapids}) {
        b.batch(layer,lines,2,[&] {
            const auto edge=[&](StoredPoint start,StoredPoint end) {
                if (start.x==end.x && start.y==end.y && start.z==end.z) { return; }
                const bool descending=end.z<start.z;
                if (descending!=(layer==SceneLayer::Plunges)) { return; }
                const QVector4D color=descending ? QVector4D(0,1,0,1) : QVector4D(1,0,0,1);
                // Use the same rasterization direction for coincident plunges and retracts.
                if (descending) { std::swap(start,end); }
                b.vertex(start,color); b.vertex(end,color);
            };
            const auto link=[&](const StoredPoints& moves,const Segment* next) {
                for (std::size_t i=1;i<moves.size();++i) { edge(moves[i-1],moves[i]); }
                // The cutting run omits its initial move from clearance to cutting depth.
                if (next && !next->points.empty() && !moves.empty()) {
                    edge(moves.back(),next->points.front());
                }
            };
            link(path.rapid_entry,path.segments.empty() ? nullptr : &path.segments.front());
            for (std::size_t i=0;i<path.rapid_segments.size();++i) {
                link(path.rapid_segments[i],i+1<path.segments.size() ? &path.segments[i+1] : nullptr);
            }
            link(path.rapid_exit,nullptr);
        });
    }
    b.batch(SceneLayer::Points,points,ui.sprite_size_px,[&] {
        const auto color=rgba(ui.sprite_color);
        for (const auto& segment : path.segments) {
            // Only linear runs own path vertices. The vertices inside analytic
            // spline ranges tessellate the display curve, including its knots.
            std::size_t next=0;
            for (const auto& curve : segment.curves) {
                if (double(next)<curve.begin) {
                    while (double(next)<=curve.begin) { b.vertex(segment.points[next++],color); }
                }
                next=static_cast<std::size_t>(curve.end);
            }
            if (segment.curves.empty() || next+1<segment.points.size()) {
                for (;next<segment.points.size();++next) { b.vertex(segment.points[next],color); }
            }
        }
    });
    if (comb) {
        b.batch(SceneLayer::Comb,lines,1,[&] {
            // The shader scales the curvature vector in the color attribute.
            // Zero offset is the tooth base. Both envelope endpoints use tips.
            for (const auto& run : *comb) {
                std::optional<CombSample> previous;
                const auto tip=[&](const CombSample& s) {
                    const auto k=s.curvature;
                    b.vertex(store_point(s.position),{float(k.x),float(k.y),float(k.z),1});
                };
                for (const auto& sample : run) {
                    b.vertex(store_point(sample.position),{0,0,0,1});
                    tip(sample);
                    if (previous) { tip(*previous); tip(sample); }
                    previous=sample;
                }
            }
        });
    }
    b.batch(SceneLayer::Selection,lines,4,[&] {
        for (const auto& segment : selection.highlights) { b.polyline(segment,{0,.95,1,1}); }
    });
    const bool right=ui.origin_position.contains("Right"),top=ui.origin_position.contains("Top");
    const QVector3D origin(right ? x1 : x0,top ? y1 : y0,.15);
    const float length=std::clamp(std::min(x1-x0,y1-y0)*.08f,8.f,80.f);
    const float arrow_length=std::max(2.f,length*.22f),arrow_width=std::max(1.2f,length*.11f);
    const QVector3D dirs[]={{right ? -1.f : 1.f,0,0},{0,top ? -1.f : 1.f,0},{0,0,1}};
    const QVector3D sides[]={dirs[1],dirs[0],dirs[0]};
    const QVector4D colors[]={{.92,.18,.14,1},{.16,.82,.32,1},{.18,.48,1,1}};
    b.batch(SceneLayer::Origin,lines,2.5,[&] {
        for (int a=0;a<3;++a) {
            const auto end=origin+dirs[a]*length,base=end-dirs[a]*arrow_length;
            b.vertex(origin,colors[a]); b.vertex(end,colors[a]);
            b.vertex(end,colors[a]); b.vertex(base+sides[a]*arrow_width,colors[a]);
            b.vertex(end,colors[a]); b.vertex(base-sides[a]*arrow_width,colors[a]);
            b.scene.labels.push_back({QString(QChar('X'+a)),end+dirs[a]*std::max(1.5f,length*.16f)});
        }
    });
    b.batch(SceneLayer::Origin,triangles,1,[&] {
        const float radius=std::max(1.2f,length*.08f);
        const double pi=std::acos(-1.);
        const auto sphere=[&](int row,int column) {
            const double latitude=pi*row/10,longitude=2*pi*column/16;
            return origin+QVector3D(radius*std::sin(latitude)*std::cos(longitude),
                radius*std::sin(latitude)*std::sin(longitude),radius*std::cos(latitude));
        };
        for (int row=0;row<10;++row) {
            for (int column=0;column<16;++column) {
                const QVector3D face[]={sphere(row,column),sphere(row+1,column),sphere(row+1,column+1),sphere(row,column+1)};
                for (int index : {0,1,2,0,2,3}) { b.vertex(face[index],{.92,.94,.96,1}); }
            }
        }
    });
    b.batch(SceneLayer::DetectedCorners,points,9,[&] {
        for (const auto& p : detected_corners) { b.vertex(QVector3D(p.x,p.y,p.z),{1,0,0,1}); }
    });
    if (!b.scene.bounds.valid) {
        b.scene.bounds.include({x0,y0,bottom}); b.scene.bounds.include({x1,y1,0});
    }
    return std::move(b.scene);
}

} // namespace pathrefine
