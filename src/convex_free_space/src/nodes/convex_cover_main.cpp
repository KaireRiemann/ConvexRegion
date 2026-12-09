#include <convex_free_space/ros/cover_node.hpp>
int main(int argc, char **argv)
{
    ros::init(argc, argv, "convex_cover");
    try
    {
        convex_free_space::CoverNode node;
        bool pass = true;
        if (node.demo())
        {
            pass = node.run();
        }
        bool once = false;
        ros::NodeHandle("~").param("exit_after_extract", once, false);
        if (!once || !node.demo())
        {
            ros::spin();
        }
        return pass ? node.exitCode() : 2;
    }
    catch (const std::exception &e)
    {
        ROS_FATAL_STREAM(e.what());
        return 1;
    }
}
