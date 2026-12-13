#pragma once

#include <QScopeGuard>
#include <QThreadPool>
#include <algorithm>
#include <cstddef>
#include <future>
#include <vector>

namespace pathrefine {

// Only borrow idle workers. A fit running inside a segment worker always
// makes progress on the caller, even when every other worker is occupied.
template<class Function>
void parallel_ranges(std::size_t count, std::size_t grain, const Function& work) {
    if (count < 2*grain) { work(0,count); return; }
    auto* pool = QThreadPool::globalInstance();
    const int available = pool->maxThreadCount() - std::max(1,pool->activeThreadCount());
    if (available <= 0) { work(0,count); return; }

    const auto parts = std::min(count/grain, static_cast<std::size_t>(available)+1);
    const auto width = count/parts;
    std::vector<std::future<void>> workers;
    workers.reserve(parts-1);
    const auto join = qScopeGuard([&] {
        for (auto& worker : workers) { if (worker.valid()) { worker.wait(); } }
    });
    std::size_t first = 0;
    for (std::size_t i=1; i<parts; ++i) {
        const auto last = first + width;
        std::packaged_task<void()> task([&,first,last] { work(first,last); });
        auto finished = task.get_future();
        if (!pool->tryStart([task=std::move(task)]() mutable { task(); })) { break; }
        workers.push_back(std::move(finished));
        first = last;
    }
    work(first,count);
    for (auto& worker : workers) { worker.get(); }
}

} // namespace pathrefine
