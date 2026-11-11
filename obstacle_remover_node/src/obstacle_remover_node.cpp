#include "obstacle_remover_node/obstacle_remover_node.hpp"

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <tf2/exceptions.h>

namespace xchallenge::ball_knocking
{

namespace
{
// Czysta funkcja filtrująca: usuwa punkty bliżej niż radius od któregoś ze środków oraz punkty
// niepoprawne (NaN). Chmura wyjściowa jest nieuporządkowana (height 1).
pcl::PointCloud<pcl::PointXYZ> FilterBalls(
    const pcl::PointCloud<pcl::PointXYZ> & cloud_in,
    const std::vector<geometry_msgs::msg::Point> & centres,
    double radius)
{
    pcl::PointCloud<pcl::PointXYZ> cloud_out;
    cloud_out.header = cloud_in.header;
    cloud_out.points.reserve(cloud_in.points.size());

    const double radius_sq = radius * radius;

    for (const auto & point : cloud_in.points)
    {
        if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
        {
            continue;
        }

        bool remove_point = false;
        for (const auto & centre : centres)
        {
            const double dx = point.x - centre.x;
            const double dy = point.y - centre.y;
            const double dz = point.z - centre.z;

            if (dx * dx + dy * dy + dz * dz <= radius_sq)
            {
                remove_point = true;
                break;
            }
        }

        if (!remove_point)
        {
            cloud_out.points.push_back(point);
        }
    }

    cloud_out.width = static_cast<std::uint32_t>(cloud_out.points.size());
    cloud_out.height = 1;
    cloud_out.is_dense = true;

    return cloud_out;
}

// Opis błędu w parametrach albo pusty, gdy wszystkie są poprawne.
std::string Validate(double ball_radius, double mask_margin, double live_frame_timeout, double publish_rate,
                     double voxel_leaf)
{
    if (ball_radius <= 0.0)
    {
        return "ball_radius musi być dodatni";
    }
    if (mask_margin < 0.0)
    {
        return "mask_margin nie może być ujemny";
    }
    if (live_frame_timeout <= 0.0)
    {
        return "live_frame_timeout musi być dodatni";
    }
    if (publish_rate < 0.0)
    {
        return "publish_rate nie może być ujemny (0 = każda chmura)";
    }
    if (voxel_leaf < 0.0)
    {
        return "voxel_leaf nie może być ujemny (0 = bez przerzedzania)";
    }
    return "";
}
}  // namespace

ObstacleRemoverNode::ObstacleRemoverNode(const rclcpp::NodeOptions & options)
    : Node("obstacle_remover_node", options)
{
    // Tematów nie da się zmienić w trakcie pracy: subskrypcja i publikator powstają tylko tu.
    rcl_interfaces::msg::ParameterDescriptor read_only;
    read_only.read_only = true;

    const auto input_topic =
        declare_parameter<std::string>("input_topic", "/utlidar/cloud_livox_mid360", read_only);
    const auto output_topic = declare_parameter<std::string>("output_topic", "cloud_filtered", read_only);

    config_.enabled = declare_parameter("enabled", config_.enabled);
    config_.mask_frames = declare_parameter<std::vector<std::string>>("mask_frames", config_.mask_frames);
    config_.live_frames = declare_parameter<std::vector<std::string>>("live_frames", config_.live_frames);
    config_.ball_radius = declare_parameter("ball_radius", config_.ball_radius);
    config_.mask_margin = declare_parameter("mask_margin", config_.mask_margin);
    config_.live_frame_timeout = declare_parameter("live_frame_timeout", config_.live_frame_timeout);
    config_.publish_rate = declare_parameter("publish_rate", config_.publish_rate);
    config_.voxel_leaf = declare_parameter("voxel_leaf", config_.voxel_leaf);

    const std::string error = Validate(config_.ball_radius, config_.mask_margin, config_.live_frame_timeout,
                                       config_.publish_rate, config_.voxel_leaf);
    if (!error.empty())
    {
        throw std::invalid_argument(error);
    }

    // Dopiero po deklaracjach: w Humble callback jest wołany także przy declare_parameter.
    parameters_handle_ = add_on_set_parameters_callback(
        std::bind(&ObstacleRemoverNode::onParameters, this, std::placeholders::_1));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    rclcpp::SensorDataQoS qos;

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic, qos,
        std::bind(&ObstacleRemoverNode::cloudCallback, this, std::placeholders::_1));

    // Dla OctoMapy MoveIt (sensors_3d_task_2.yaml w g1_moveit).
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic, qos);

    RCLCPP_INFO(get_logger(), "Wycinanie piłek z %s do %s (kula o promieniu %.3f m, publish_rate %.1f Hz, 0 = każda chmura).",
                input_topic.c_str(), cloud_pub_->get_topic_name(), config_.ball_radius + config_.mask_margin,
                config_.publish_rate);
}

rcl_interfaces::msg::SetParametersResult ObstacleRemoverNode::onParameters(
    const std::vector<rclcpp::Parameter> & parameters)
{
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    Config next;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        next = config_;
    }

    // Typy sprawdza już rclcpp (parametry zadeklarowane z typem), więc as_*() nie rzuci.
    for (const auto & parameter : parameters)
    {
        const std::string & name = parameter.get_name();

        if (name == "enabled")
        {
            next.enabled = parameter.as_bool();
        }
        else if (name == "mask_frames")
        {
            next.mask_frames = parameter.as_string_array();
        }
        else if (name == "live_frames")
        {
            next.live_frames = parameter.as_string_array();
        }
        else if (name == "ball_radius")
        {
            next.ball_radius = parameter.as_double();
        }
        else if (name == "mask_margin")
        {
            next.mask_margin = parameter.as_double();
        }
        else if (name == "live_frame_timeout")
        {
            next.live_frame_timeout = parameter.as_double();
        }
        else if (name == "publish_rate")
        {
            next.publish_rate = parameter.as_double();
        }
        else if (name == "voxel_leaf")
        {
            next.voxel_leaf = parameter.as_double();
        }
    }

    result.reason = Validate(next.ball_radius, next.mask_margin, next.live_frame_timeout, next.publish_rate,
                             next.voxel_leaf);
    if (!result.reason.empty())
    {
        result.successful = false;
        return result;
    }

    // Od tej chwili każda nowa chmura używa nowej maski: na tę odpowiedź czeka Logic Node.
    {
        std::lock_guard<std::mutex> lock(mutex_);
        config_ = next;
    }

    RCLCPP_INFO(get_logger(), "%s, maska: %zu ramek stałych i %zu żywych.",
                next.enabled ? "Włączony" : "Wyłączony", next.mask_frames.size(), next.live_frames.size());
    return result;
}

std::vector<geometry_msgs::msg::Point> ObstacleRemoverNode::lookupCentres(
    const Config & config,
    const std::string & cloud_frame,
    const rclcpp::Time & cloud_stamp)
{
    std::vector<geometry_msgs::msg::Point> centres;

    const auto add_centre = [&centres](const geometry_msgs::msg::TransformStamped & transform)
    {
        geometry_msgs::msg::Point centre;
        centre.x = transform.transform.translation.x;
        centre.y = transform.transform.translation.y;
        centre.z = transform.transform.translation.z;
        centres.push_back(centre);
    };

    // Najnowsza transformata, nie z chwili chmury: przy pozycji roboczej robot stoi, a żywe ramki
    // wizji przychodzą później niż chmura (czas detekcji), więc zapytanie o chwilę chmury często
    // kończyłoby się błędem ekstrapolacji.
    for (const auto & frame : config.mask_frames)
    {
        try
        {
            add_centre(tf_buffer_->lookupTransform(cloud_frame, frame, tf2::TimePointZero));
        }
        catch (const tf2::TransformException & e)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                                 "Brak TF %s w %s: ta piłka zostaje w OctoMapie (%s)",
                                 frame.c_str(), cloud_frame.c_str(), e.what());
        }
    }

    for (const auto & frame : config.live_frames)
    {
        try
        {
            const auto transform = tf_buffer_->lookupTransform(cloud_frame, frame, tf2::TimePointZero);
            const rclcpp::Time stamp(transform.header.stamp, cloud_stamp.get_clock_type());

            // Wizja publikuje żywą ramkę tylko wtedy, gdy widzi piłkę: stara ramka to piłka, której już
            // nie widać. Stempel 0 ma tylko łańcuch w całości statyczny.
            if (stamp.nanoseconds() != 0 && (cloud_stamp - stamp).seconds() > config.live_frame_timeout)
            {
                continue;
            }

            add_centre(transform);
        }
        catch (const tf2::TransformException &)
        {
            // Ramki jeszcze nie ma: wizja nie widziała tej piłki. To nie błąd.
        }
    }

    return centres;
}

void ObstacleRemoverNode::cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
    Config config;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        config = config_;
    }

    // Bez odbiorcy szkoda czasu na konwersje chmury.
    if (!config.enabled || cloud_pub_->get_subscription_count() == 0)
    {
        return;
    }

    // Częstotliwość liczona po stemplach chmur, więc działa też z czasem symulacji. Stempel
    // wcześniejszy od ostatniego (np. zapętlony bag) zaczyna liczenie od nowa.
    const rclcpp::Time stamp(msg->header.stamp);
    if (config.publish_rate > 0.0 && last_published_ && stamp >= *last_published_ &&
        (stamp - *last_published_).seconds() < 1.0 / config.publish_rate)
    {
        return;
    }
    last_published_ = stamp;

    const auto centres = lookupCentres(config, msg->header.frame_id, stamp);

    if (centres.empty() && config.voxel_leaf <= 0.0)
    {
        cloud_pub_->publish(*msg);
        return;
    }

    pcl::PointCloud<pcl::PointXYZ> cloud_in;
    pcl::fromROSMsg(*msg, cloud_in);

    auto cloud_out = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>(
        FilterBalls(cloud_in, centres, config.ball_radius + config.mask_margin));

    // OctoMapa ma rozdzielczość 2,5 cm, więc gęstsza chmura tylko obciąża MoveIt i DDS. Przy zbyt
    // małym oczku dla zakresu chmury (lidar widzi całą halę) PCL ostrzega i zwraca chmurę bez
    // przerzedzania.
    if (config.voxel_leaf > 0.0)
    {
        const auto leaf = static_cast<float>(config.voxel_leaf);

        pcl::VoxelGrid<pcl::PointXYZ> grid;
        grid.setInputCloud(cloud_out);
        grid.setLeafSize(leaf, leaf, leaf);

        auto thinned = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        grid.filter(*thinned);
        cloud_out = std::move(thinned);
    }

    sensor_msgs::msg::PointCloud2 output_msg;
    pcl::toROSMsg(*cloud_out, output_msg);
    output_msg.header = msg->header;
    cloud_pub_->publish(output_msg);
}

}  // namespace xchallenge::ball_knocking
