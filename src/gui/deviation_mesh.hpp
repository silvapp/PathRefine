#pragma once

#include "camera.hpp"
#include "core/path_deviation.hpp"
#include <memory>

namespace pathrefine {

struct DeviationVertex {
    StoredPoint position;
    float distance;
};

struct DeviationMesh {
    struct Strip { int first,count; };
    struct Block {
        Bounds bounds;
        Strip detail,overview;
        float longest_merge;
    };
    std::vector<DeviationVertex> vertices;
    std::vector<Block> blocks;
    double maximum=0;

    // Parallel arrays for glMultiDrawArrays. Each cut starts a separate strip.
    void visible_strips(const QMatrix4x4& matrix,QSize pixels,float line_width,
                        std::vector<int>& first,std::vector<int>& count) const;
};

std::shared_ptr<const DeviationMesh> build_deviation_mesh(const std::vector<Segment>& segments,
    const DeviationProfile& profile,const std::function<bool()>& canceled = {});

} // namespace pathrefine
