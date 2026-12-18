#pragma once
#include <convex_free_space/detail/coverage_tracker.hpp>
#include <algorithm>
#include <array>
#include <limits>
#include <queue>
#include <tuple>

namespace convex_free_space::detail
{
    // G / (1 + lambda * repeated / G). Volumes use the same subvoxel units.
    inline double overlapScore(double gain, double volume, double penalty)
    {
        return gain > 0 ? gain / (1 + penalty * std::max(0., volume / gain - 1)) : 0;
    }

    // All bounds are half-open integer intervals. A box may overlap previously
    // accepted geometry but may never grow across an unknown or occupied cell.
    class BoxProposals
    {
        using Index = std::array<int, 3>;
        struct Box
        {
            Index lo, hi;
            size_t seed, gain;
            double rank{0};
            bool operator<(const Box &b) const
            {
                if (rank != b.rank) return rank < b.rank;
                return std::tie(gain, lo, hi) < std::tie(b.gain, b.lo, b.hi);
            }
        };
        const Grid &g;
        Index n;
        std::vector<size_t> prefix;
        std::vector<Box> priority;
        std::priority_queue<Box> heap;
        Box last{};
        // Only trim fully covered outer slabs. No new free subcube is lost.
        void trim(Box &b, const CoverageTracker &coverage, int halo) const
        {
            Index lo=b.hi, hi=b.lo;
            for (int x=b.lo[0]; x<b.hi[0]; ++x)
                for (int y=b.lo[1]; y<b.hi[1]; ++y)
                    for (int z=b.lo[2]; z<b.hi[2]; ++z)
                    {
                        const size_t i=index(x,y,z);
                        if (coverage.covered(i)) continue;
                        const Index p{x,y,z};
                        for (int d=0;d<3;++d)
                        {
                            lo[d]=std::min(lo[d],p[d]);
                            hi[d]=std::max(hi[d],p[d]+1);
                        }
                    }
            for (int d=0;d<3;++d)
            {
                b.lo[d]=lo[d]-std::min(halo,lo[d]-b.lo[d]);
                b.hi[d]=hi[d]+std::min(halo,b.hi[d]-hi[d]);
            }
            // Prefer an uncovered anchor near the middle of the residual.
            double best=std::numeric_limits<double>::infinity();
            for (int x=lo[0];x<hi[0];++x)
                for (int y=lo[1];y<hi[1];++y)
                    for (int z=lo[2];z<hi[2];++z)
                    {
                        const size_t i=index(x,y,z);
                        if (coverage.covered(i)) continue;
                        const Index p{x,y,z};
                        double cost=0;
                        for (int d=0;d<3;++d)
                        {
                            const double v=2.*p[d]+1-lo[d]-hi[d];
                            cost+=v*v;
                        }
                        if (cost<best) {best=cost;b.seed=i;}
                    }
        }

        size_t offset(int x, int y, int z) const
        {
            return (size_t(x) * (n[1]+1) + y) * (n[2]+1) + z;
        }
        size_t index(int x, int y, int z) const
        {
            return (size_t(x) * n[1] + y) * n[2] + z;
        }
        Index cell(size_t i) const
        {
            return {int(i/n[2]/n[1]), int(i/n[2]%n[1]), int(i%n[2])};
        }
        bool emptyOfBlockers(const Index &a, const Index &b) const
        {
            auto slab = [&](int x, int y) {
                return prefix[offset(x,y,b[2])] - prefix[offset(x,y,a[2])];
            };
            return slab(b[0],b[1])-slab(b[0],a[1]) == slab(a[0],b[1])-slab(a[0],a[1]);
        }
        Box grow(size_t seed, int order) const
        {
            static constexpr int axes[6][3]={{0,1,2},{1,2,0},{2,0,1},{0,2,1},{1,0,2},{2,1,0}};
            Box box{cell(seed),cell(seed),seed,1};
            for (int &v : box.hi) ++v;
            for (int d : axes[order])
            {
                while (box.lo[d]>0)
                {
                    --box.lo[d];
                    if (!emptyOfBlockers(box.lo,box.hi)) { ++box.lo[d]; break; }
                }
                while (box.hi[d]<n[d])
                {
                    ++box.hi[d];
                    if (!emptyOfBlockers(box.lo,box.hi)) { --box.hi[d]; break; }
                }
                box.gain *= box.hi[d]-box.lo[d];
            }
            return box;
        }
        size_t remaining(const Box &box, const CoverageTracker &coverage) const
        {
            size_t sum=0;
            for (int i=box.lo[0];i<box.hi[0];++i)
                for (int j=box.lo[1];j<box.hi[1];++j)
                    for (int k=box.lo[2];k<box.hi[2];++k)
                        sum+=coverage.remainingUnits(index(i,j,k));
            return sum;
        }
    public:
        BoxProposals(const Grid &grid, const CoverageTracker &coverage)
            : g(grid), n{g.size.x(),g.size.y(),g.size.z()},
              prefix(size_t(n[0]+1)*(n[1]+1)*(n[2]+1),0)
        {
            // A summed-volume table makes every extension test constant-time.
            for (int x=1;x<=n[0];++x)
                for (int y=1;y<=n[1];++y)
                {
                    size_t blocked=0;
                    for (int z=1;z<=n[2];++z)
                    {
                        blocked+=!g.free[index(x-1,y-1,z-1)];
                        prefix[offset(x,y,z)]=blocked+prefix[offset(x-1,y,z)]
                            +prefix[offset(x,y-1,z)]-prefix[offset(x-1,y-1,z)];
                    }
                }
            std::vector<uint8_t> seen(g.free.size());
            std::vector<size_t> queue;
            std::vector<Box> boxes, anchors;
            boxes.reserve(coverage.pending().size());
            const size_t strides[]={size_t(n[1])*n[2],size_t(n[2]),1};
            for (size_t start : coverage.pending())
            {
                if (seen[start]) continue;
                seen[start]=1;
                queue.clear();
                queue.push_back(start);
                Box best{};
                bool touched=false;
                for (size_t q=0;q<queue.size();++q)
                {
                    const size_t i=queue[q];
                    const auto p=cell(i);
                    for (int d=0;d<3;++d)
                        for (int sign : {-1,1})
                        {
                            if (p[d]+sign<0 || p[d]+sign>=n[d]) continue;
                            const size_t j=sign<0? i-strides[d]:i+strides[d];
                            if (g.free[j] && !seen[j]) { seen[j]=1; queue.push_back(j); }
                        }
                    if (coverage.covered(i)) { touched=true; continue; }
                    Box b=grow(i,int(q%6));
                    if (b.gain>best.gain) best=b;
                    boxes.push_back(b);
                    // Grid alignment can put the ROI centre on a cell boundary.
                    if (std::abs(2*p[0]+1-n[0])<=1 && std::abs(2*p[1]+1-n[1])<=1 &&
                        std::abs(2*p[2]+1-n[2])<=1)
                        anchors.push_back(b);
                }
                if (!touched && queue.size()>=8 && best.gain) priority.push_back(best);
            }
            std::sort(priority.begin(),priority.end());
            priority.insert(priority.end(),anchors.begin(),anchors.end());
            std::sort(boxes.begin(),boxes.end());
            boxes.erase(std::unique(boxes.begin(),boxes.end(),[](const Box &a,const Box &b)
                {return a.lo==b.lo && a.hi==b.hi;}),boxes.end());
            for (auto &b : boxes)
            {
                b.gain*=coverage.unitsPerVoxel();
                b.rank=b.gain;
            }
            heap=std::priority_queue<Box>(std::less<Box>(),std::move(boxes));
        }
        // A W proposal can win without covering the whole residual box.
        // Reinsert the original with its previous gain as an upper bound.
        void defer() { heap.push(last); }
        bool next(const CoverageTracker &coverage, Region &out, size_t &seed, int halo=-1, double penalty=0)
        {
            // Gains only decrease. Re-evaluate the best remaining upper bound
            // lazily instead of scoring every candidate on every iteration.
            while (!priority.empty() || !heap.empty())
            {
                const bool first=!priority.empty();
                Box b=first?priority.back():heap.top();
                if (first) priority.pop_back(); else heap.pop();
                if (first && coverage.covered(b.seed)) continue;
                b.gain=remaining(b,coverage);
                if (!b.gain) continue;
                // Fixed untrimmed volume makes this a monotone upper bound as
                // coverage grows. Trimming can only improve the winning box.
                const double volume=double(coverage.unitsPerVoxel())*(b.hi[0]-b.lo[0])*
                                    (b.hi[1]-b.lo[1])*(b.hi[2]-b.lo[2]);
                b.rank=overlapScore(b.gain, volume, penalty);
                if (!first && !heap.empty() && b.rank<heap.top().rank)
                {
                    heap.push(b);
                    continue;
                }
                if (halo>=0)
                {
                    last=b;
                    trim(b,coverage,halo);
                }
                seed=b.seed;
                out.seed=g.center(seed);
                out.planes=Planes::Zero(6,4);
                for (int d=0;d<3;++d)
                {
                    out.planes(2*d,d)=1;
                    out.planes(2*d,3)=-(g.lower[d]+g.resolution*b.hi[d]);
                    out.planes(2*d+1,d)=-1;
                    out.planes(2*d+1,3)=g.lower[d]+g.resolution*b.lo[d];
                }
                return true;
            }
            return false;
        }
    };
}
