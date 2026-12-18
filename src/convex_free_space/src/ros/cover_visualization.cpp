#include <convex_free_space/ros/cover_node.hpp>
#include <convex_free_space/detail/window.hpp>
#include <algorithm>
#include <iomanip>
#include <sstream>
namespace convex_free_space
{
    namespace
    {
        geometry_msgs::Point point(const Vec3 &p)
        {
            geometry_msgs::Point q;
            q.x = p.x();
            q.y = p.y();
            q.z = p.z();
            return q;
        }
        void triangulateRegion(const Region &region, const Eigen::Matrix3Xd &vertices,
                               visualization_msgs::Marker &mesh, visualization_msgs::Marker &edges)
        {
            for (int k = 0; k < region.planes.rows(); ++k)
            {
                Vec3 n = region.planes.row(k).head<3>();
                std::vector<Vec3> face;
                for (int j = 0; j < vertices.cols(); ++j)
                {
                    if (std::abs(n.dot(vertices.col(j)) + region.planes(k, 3)) < 1e-6 * n.norm())
                    {
                        face.push_back(vertices.col(j));
                    }
                }
                if (face.size() < 3)
                {
                    continue;
                }
                Vec3 c = Vec3::Zero();
                for (const auto &v : face)
                {
                    c += v;
                }
                c /= face.size();
                const Vec3 u = n.unitOrthogonal(), v = n.normalized().cross(u);
                std::sort(face.begin(), face.end(),
                          [&](const Vec3 &a, const Vec3 &b)
                          {
                              return std::atan2(v.dot(a - c), u.dot(a - c)) <
                                     std::atan2(v.dot(b - c), u.dot(b - c));
                          });
                for (size_t j = 0; j < face.size(); ++j)
                {
                    edges.points.push_back(point(face[j]));
                    edges.points.push_back(point(face[(j + 1) % face.size()]));
                    mesh.points.push_back(point(c));
                    mesh.points.push_back(point(face[j]));
                    mesh.points.push_back(point(face[(j + 1) % face.size()]));
                }
            }
        }

    } // namespace
    void CoverNode::visualize(const Grid &grid, const Result &result)
    {
        visualization_msgs::MarkerArray array;
        visualization_msgs::Marker clear;
        clear.action = clear.DELETEALL;
        array.markers.push_back(clear);
        auto base = [&](const std::string &ns, int id, int type)
        {
            visualization_msgs::Marker m;
            m.header.frame_id = frame_;
            m.header.stamp = source_stamp_.isZero() ? ros::Time::now() : source_stamp_;
            m.ns = ns;
            m.id = id;
            m.type = type;
            m.action = m.ADD;
            m.pose.orientation.w = 1;
            m.scale.x = m.scale.y = m.scale.z = 1;
            return m;
        };
        auto blocked = base("blocked_inflated", 0, visualization_msgs::Marker::CUBE_LIST);
        blocked.scale.x = blocked.scale.y = blocked.scale.z = grid.resolution * 0.96;
        blocked.color.r = blocked.color.g = blocked.color.b = 1;
        blocked.color.a = 1;
        auto remaining = blocked;
        remaining.ns = "uncovered";
        remaining.color.r = 1;
        remaining.color.g = 0.1;
        remaining.color.b = 0.1;
        remaining.color.a = 0.15;
        for (size_t i = 0; i < grid.free.size(); ++i)
        {
            const Vec3 c = grid.center(i);
            if (!grid.free[i])
            {
                blocked.points.push_back(point(c));
                // Height: red -> yellow -> green -> cyan -> blue -> violet.
                const double t = std::clamp(
                    (c.z() - grid.lower.z()) / (grid.upper().z() - grid.lower.z()), 0.0, 1.0);
                const double hue = 5.0 * t;
                const int sector = std::min(5, int(hue));
                const double fraction = hue - sector;
                const double low = 0.08, down = 1 - (1 - low) * fraction,
                             up = low + (1 - low) * fraction;
                std_msgs::ColorRGBA color;
                color.a = 1;
                switch (sector)
                {
                case 0:
                    color.r = 1;
                    color.g = up;
                    color.b = low;
                    break;
                case 1:
                    color.r = down;
                    color.g = 1;
                    color.b = low;
                    break;
                case 2:
                    color.r = low;
                    color.g = 1;
                    color.b = up;
                    break;
                case 3:
                    color.r = low;
                    color.g = down;
                    color.b = 1;
                    break;
                default:
                    color.r = up;
                    color.g = low;
                    color.b = 1;
                    break;
                }
                blocked.colors.push_back(color);
                continue;
            }
            if (!publish_diagnostics_)
            {
                continue;
            }
            bool covered = false;
            for (const auto &region : result.regions)
            {
                if (contains(region.planes, c, 0.5 * grid.resolution))
                {
                    covered = true;
                    break;
                }
            }
            if (!covered)
            {
                remaining.points.push_back(point(c));
            }
        }
        array.markers.push_back(std::move(blocked));
        array.markers.push_back(std::move(remaining));
        auto seeds = base("seeds", 0, visualization_msgs::Marker::SPHERE_LIST);
        seeds.scale.x = seeds.scale.y = seeds.scale.z = 0.15;
        seeds.color.r = 1;
        seeds.color.g = 0.8;
        seeds.color.b = 0.1;
        seeds.color.a = 1;
        for (const auto &region : result.regions)
        {
            seeds.points.push_back(point(region.seed));
        }
        array.markers.push_back(seeds);
        // Publish the exact ROI and its meshes in one MarkerArray. The live
        // ROG window may already be several frames ahead of this result.
        auto roi = base("completed_roi", 0, visualization_msgs::Marker::LINE_LIST);
        roi.scale.x = .045;
        roi.color.r = .1;
        roi.color.g = .45;
        roi.color.b = .65;
        roi.color.a = 1;
        for (int corner=0; corner<8; ++corner)
            for (int bit : {1,2,4})
                if (!(corner & bit))
                    for (int v : {corner, corner | bit})
                    {
                        Vec3 p = grid.lower;
                        for (int k=0; k<3; ++k)
                            if (v & (1<<k)) p[k] = grid.upper()[k];
                        roi.points.push_back(point(p));
                    }
        array.markers.push_back(std::move(roi));
        int id = 0;
        for (const auto &region : result.regions)
        {
            Eigen::Matrix3Xd vertices;
            if (!detail::windowVertices(grid, region, vertices))
            {
                continue;
            }
            auto mesh = base("corridors", id, visualization_msgs::Marker::TRIANGLE_LIST);
            mesh.color.r = 0.18;
            mesh.color.g = 0.26;
            mesh.color.b = 0.49;
            mesh.color.a = 0.10;
            if (options_.seed_strategy == "w_point" || options_.seed_strategy == "w_controlled")
            {
                // Keep overlapping cells translucent and color adjacent seeds differently.
                constexpr double palette[][3] = {{.03,.58,.65}, {.19,.50,.91}, {.28,.72,.49},
                                                  {.48,.42,.84}, {.05,.68,.81}};
                const auto &color = palette[id % 5];
                mesh.color.r = color[0];
                mesh.color.g = color[1];
                mesh.color.b = color[2];
                mesh.color.a = .052;
            }
            auto edges = mesh;
            edges.ns = "edges";
            edges.type = edges.LINE_LIST;
            edges.scale.x = 0.008;
            edges.color.r = 0.19;
            edges.color.g = 0.25;
            edges.color.b = 0.42;
            edges.color.a = 0.22;
            triangulateRegion(region, vertices, mesh, edges);
            array.markers.push_back(std::move(mesh));
            array.markers.push_back(std::move(edges));
            ++id;
        }
        auto label = base("metrics", 0, visualization_msgs::Marker::TEXT_VIEW_FACING);
        label.pose.position =
            point(Vec3((grid.lower.x() + grid.upper().x()) / 2,
                       (grid.lower.y() + grid.upper().y()) / 2, grid.upper().z() + 0.8));
        label.scale.z = 0.28;
        label.color.r = label.color.g = label.color.b = 0.2;
        label.color.a = 1;
        std::ostringstream text;
        if (options_.seed_strategy == "w_point")
            text << "W  |  ";
        else if (options_.seed_strategy == "w_controlled")
            text << "W controlled  |  ";
        text << std::fixed << std::setprecision(1)
             << "Free-space coverage >= " << 100 * result.freeSpaceCoverage()
             << "% | Geometry/grid " << 100 * result.memoryRatio() << "% | "
             << result.regions.size() << " regions\n"
             << result.status;
        if (input_source_ == "rog_map")
        {
            text << " | last completed snapshot #" << source_seq_ << " | core "
                 << result.seconds * 1000 << " ms";
        }
        label.text = text.str();
        array.markers.push_back(label);
        // Separate latched streams: viewers never need to hide one giant mixed display.
        visualization_msgs::MarkerArray occupancy, regions, edges, seeds_only, diagnostics;
        for (auto *group : {&occupancy, &regions, &edges, &seeds_only, &diagnostics})
        {
            group->markers.push_back(clear);
        }
        for (const auto &marker : array.markers)
        {
            if (marker.action == marker.DELETEALL)
            {
                continue;
            }
            if (marker.ns == "blocked_inflated")
            {
                occupancy.markers.push_back(marker);
            }
            else if (marker.ns == "corridors" || marker.ns == "completed_roi")
            {
                regions.markers.push_back(marker);
            }
            else if (marker.ns == "edges")
            {
                edges.markers.push_back(marker);
            }
            else if (marker.ns == "seeds")
            {
                seeds_only.markers.push_back(marker);
            }
            else
            {
                diagnostics.markers.push_back(marker);
            }
        }
        occupancy_viz_pub_.publish(occupancy);
        regions_viz_pub_.publish(regions);
        edges_viz_pub_.publish(edges);
        seeds_viz_pub_.publish(seeds_only);
        diagnostics_viz_pub_.publish(diagnostics);
        marker_pub_.publish(array); // Legacy/debug consumers retain the complete scene.
    }
} // namespace convex_free_space
