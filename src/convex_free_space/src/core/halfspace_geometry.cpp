#include <convex_free_space/detail/halfspace_geometry.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace convex_free_space::detail
{
    namespace
    {
        constexpr double inf = std::numeric_limits<double>::infinity();
        constexpr double epsilon = 1e-6; // Same exclusion test as firi::firi.
        struct ActiveColumn
        {
            Column span;
            int nearest;
            double distance;
        };

        // Intersect a z-sorted blocker list with one halfspace. Missing cells
        // between endpoints are allowed. Return false for an empty intersection.
        template<class Excluded>
        bool trim(Column &span, bool upper, Excluded excluded)
        {
            if (excluded(upper ? span.begin : span.end-1)) return false;
            if (!excluded(upper ? span.end-1 : span.begin)) return true;
            int l=span.begin, r=span.end-1;
            while (l+1 < r)
            {
                int mid=l+(r-l)/2;
                if (excluded(mid)==upper) r=mid;
                else l=mid;
            }
            if (upper) span.end=r;
            else span.begin=r;
            return true;
        }
    }

    bool columnFirstRound(const Planes &bounds, const Eigen::Matrix3Xd &points,
                          const Columns &columns, const Vec3 &seed, double resolution,
                          Planes &raw)
    {
        // The window cannot remove a grid center at this tolerance. Fall back
        // when coordinate precision cannot guarantee distinct interior centers.
        if (bounds.rows()!=6 || columns.empty() || !bounds.allFinite() || !seed.allFinite())
            return false;
        const double scale = std::max(1.,bounds.col(3).cwiseAbs().maxCoeff());
        if (resolution/2 <= epsilon+16*scale*std::numeric_limits<double>::epsilon())
            return false;
        auto update = [&](ActiveColumn &c, int i) {
            const double d=(points.col(i)-seed).norm();
            if (d<c.distance)
            {
                c.distance=d;
                c.nearest=i;
            }
        };
        std::vector<ActiveColumn> live;
        live.reserve(columns.size());
        for (auto span : columns)
        {
            int l=span.begin, r=span.end;
            while (l<r)
            {
                const int mid=l+(r-l)/2;
                if (points(2,mid)<seed.z()) l=mid+1;
                else r=mid;
            }
            ActiveColumn c{span,-1,inf};
            if (l>span.begin) update(c,l-1);
            if (l<span.end) update(c,l);
            if (c.nearest<0 || c.distance<=0) return false;
            live.push_back(c);
        }
        std::array<double,6> boundary;
        for (int k=0;k<6;++k)
        {
            boundary[k]=-(bounds(k,3)+bounds.row(k).head<3>().dot(seed));
            if (!(boundary[k]>0) || !std::isfinite(boundary[k])) return false;
        }
        std::vector<Eigen::Vector4d> faces;
        faces.reserve(24);
        int remaining=6;
        while (remaining || !live.empty())
        {
            auto b=std::min_element(boundary.begin(),boundary.end());
            auto best=std::min_element(live.begin(),live.end(),[](const auto &a,const auto &b) {
                return a.distance<b.distance;
            });
            // Match original ordering: obstacle before boundary on ties,
            // and original point order for equally close obstacles.
            if (best==live.end() || *b<best->distance)
            {
                if (!remaining) return false;
                faces.push_back(bounds.row(b-boundary.begin()));
                faces.back()[3]=-*b;
                *b=inf;
                --remaining;
                continue;
            }
            const Vec3 n=(points.col(best->nearest)-seed)/best->distance;
            const double d=best->distance;
            const bool upper=n.z()>=0;
            auto excluded=[&](int i) {
                return n.dot(points.col(i)-seed)-d > -epsilon;
            };
            if (!excluded(best->nearest)) return false; // guarantees progress
            faces.emplace_back(n.x(),n.y(),n.z(),-d);
            size_t count=0;
            for (auto c : live)
            {
                if (!trim(c.span,upper,excluded)) continue;
                // If the minimizer was removed, the new one is at the cut end.
                if (c.nearest<c.span.begin || c.nearest>=c.span.end)
                {
                    c.distance=inf;
                    update(c,upper ? c.span.end-1 : c.span.begin);
                    if (!std::isfinite(c.distance)) return false;
                }
                live[count++]=c;
            }
            live.resize(count);
        }
        raw.resize(faces.size(),4);
        for (int i=0;i<raw.rows();++i)
        {
            raw.row(i)=faces[i];
            raw(i,3)-=raw.block<1,3>(i,0).dot(seed);
        }
        return raw.allFinite();
    }
}
