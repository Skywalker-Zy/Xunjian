#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <unitree/common/json/jsonize.hpp>
#include <unitree/idl/ros2/Odometry_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/client/client.hpp>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Odometry = nav_msgs::msg::dds_::Odometry_;
using unitree::common::FromJson;
using unitree::common::FromJsonString;
using unitree::common::JsonMap;
using RosPose = geometry_msgs::msg::PoseStamped;
using PosePublisher = rclcpp::Publisher<RosPose>;

constexpr char NetworkInterface[] = "enP8p1s0";
constexpr char MappingTopic[] = "rt/unitree/slam_mapping/odom";
constexpr char RosPoseTopic[] = "/robot/slam_pose";
constexpr int StartMapping = 1801;
constexpr int StopSlam = 1901;
constexpr auto PoseTimeout = 1500ms;
constexpr auto DisplayPeriod = 100ms;
constexpr auto MappingQuietPeriod = 1500ms;
constexpr auto MappingStopTimeout = 5s;

volatile std::sig_atomic_t stopping = 0;
void requestStop(int) {
    stopping = 1;
}

struct Position {
    Clock::time_point received;
    std::uint64_t sequence;
    std::int32_t sec;
    std::uint32_t nanosec;
    double x;
    double y;
    double z;
    double qx;
    double qy;
    double qz;
    double qw;
    std::string frame;
};

class MappingPositions {
public:
    MappingPositions() : subscriber_(MappingTopic) {
        subscriber_.InitChannel([this](const void* message) {
            const auto& odometry = *static_cast<const Odometry*>(message);
            const auto& stamp = odometry.header().stamp();
            const auto& point = odometry.pose().pose().position();
            const auto& orientation = odometry.pose().pose().orientation();
            const auto now = Clock::now();
            std::lock_guard<std::mutex> lock(mutex_);
            lastDelivery_ = now;
            // Repeated nonzero timestamps must not keep an old position alive.
            if (latest_ && (stamp.sec() != 0 || stamp.nanosec() != 0) &&
                stamp.sec() == latest_->sec && stamp.nanosec() == latest_->nanosec) {
                return;
            }
            latest_ = Position{now, ++sequence_, stamp.sec(), stamp.nanosec(),
                               point.x(), point.y(), point.z(),
                               orientation.x(), orientation.y(), orientation.z(), orientation.w(),
                               odometry.header().frame_id()};
        });
    }

    std::optional<Position> latest(Clock::time_point after) {
        std::lock_guard<std::mutex> lock(mutex_);
        return latest_ && latest_->received >= after ? latest_ : std::nullopt;
    }

    Clock::time_point lastDelivery() {
        std::lock_guard<std::mutex> lock(mutex_);
        return lastDelivery_;
    }

private:
    std::mutex mutex_;
    std::optional<Position> latest_;
    std::uint64_t sequence_ = 0;
    Clock::time_point lastDelivery_{};
    unitree::robot::ChannelSubscriber<Odometry> subscriber_;
};

enum class RequestResult { accepted, rejected, unavailable };

class SlamClient : public unitree::robot::Client {
public:
    SlamClient() : Client("slam_operate", false) {}

    void Init() override {
        SetApiVersion("1.0.0.1");
        RegistApi(StartMapping, 0);
        RegistApi(StopSlam, 0);
        SetTimeout(5.0f);
    }

    bool startMapping() {
        return request(StartMapping, R"({"data":{"slam_type":"indoor"}})") == RequestResult::accepted;
    }

    RequestResult stopSlam() {
        return request(StopSlam, R"({"data":{}})");
    }

private:
    RequestResult request(int api, const std::string& parameter) {
        std::string response;
        const int rc = Call(api, parameter, response);
        auto status = RequestResult::unavailable;
        if (rc == 0) {
            try {
                JsonMap result;
                FromJsonString(response, result);
                bool succeed = false;
                std::int32_t error = -1;
                FromJson(result.at("succeed"), succeed);
                FromJson(result.at("errorCode"), error);
                status = succeed && error == 0 ? RequestResult::accepted
                                               : RequestResult::rejected;
            } catch (const std::exception& error) {
                std::cerr << "无法解析 SLAM 响应  " << error.what() << '\n';
            }
        }
        if (status != RequestResult::accepted) {
            std::cerr << "SLAM API " << api << " 执行失败  SDK 返回码 " << rc
                      << "  响应 " << response << '\n';
        }
        return status;
    }
};

enum class PoseStatus { waiting, stale, invalid, valid };

PoseStatus statusOf(const std::optional<Position>& pose) {
    if (!pose) {
        return PoseStatus::waiting;
    }
    if (Clock::now() - pose->received >= PoseTimeout) {
        return PoseStatus::stale;
    }
    const double orientationNorm = std::hypot(std::hypot(pose->qx, pose->qy),
                                              std::hypot(pose->qz, pose->qw));
    if (pose->frame.empty() || !std::isfinite(pose->x) || !std::isfinite(pose->y) ||
        !std::isfinite(pose->z) || !std::isfinite(orientationNorm) || orientationNorm == 0.0) {
        return PoseStatus::invalid;
    }
    return PoseStatus::valid;
}

class PositionOutput {
public:
    explicit PositionOutput(const PosePublisher::SharedPtr& publisher)
        : publisher_(publisher), terminal_(isatty(STDOUT_FILENO)) {}
    ~PositionOutput() {
        if (terminal_) {
            std::cout << '\n';
        }
    }

    void update(const std::optional<Position>& pose) {
        const auto status = statusOf(pose);
        if (lastStatus_ == status && (status != PoseStatus::valid || lastSequence_ == pose->sequence)) {
            return;
        }
        lastStatus_ = status;
        if (status == PoseStatus::valid) {
            lastSequence_ = pose->sequence;
            position(*pose);
        } else {
            unavailable(status);
        }
    }

private:
    void position(const Position& pose) const {
        RosPose message;
        message.header.stamp.sec = pose.sec;
        message.header.stamp.nanosec = pose.nanosec;
        message.header.frame_id = pose.frame;
        message.pose.position.x = pose.x;
        message.pose.position.y = pose.y;
        message.pose.position.z = pose.z;
        message.pose.orientation.x = pose.qx;
        message.pose.orientation.y = pose.qy;
        message.pose.orientation.z = pose.qz;
        message.pose.orientation.w = pose.qw;
        publisher_->publish(message);

        if (terminal_) {
            std::cout << "\r\033[2K" << std::fixed << std::setprecision(3)
                      << "建图原点 XYZ（m）  " << pose.x << " / " << pose.y << " / " << pose.z
                      << "    坐标系 " << pose.frame << std::flush;
        }
    }

    void unavailable(PoseStatus status) const {
        if (terminal_) {
            const char* message = status == PoseStatus::stale ? "建图位姿已超时，等待新数据"
                                : status == PoseStatus::invalid ? "建图位姿无效" : "等待建图位姿";
            std::cout << "\r\033[2K" << message << std::flush;
        }
    }

    PosePublisher::SharedPtr publisher_;
    bool terminal_;
    std::optional<PoseStatus> lastStatus_;
    std::uint64_t lastSequence_ = 0;
};

bool waitForMappingSilence(MappingPositions& positions, Clock::time_point after) {
    const auto deadline = after + MappingStopTimeout;
    while (!stopping && Clock::now() < deadline) {
        const auto delivered = positions.lastDelivery();
        const auto quietSince = delivered > after ? delivered : after;
        if (Clock::now() - quietSince >= MappingQuietPeriod) {
            return true;
        }
        std::this_thread::sleep_for(DisplayPeriod);
    }
    return false;
}

int run(bool listenOnly) {
    auto node = std::make_shared<rclcpp::Node>("a2_slam_position");
    auto publisher = node->create_publisher<RosPose>(RosPoseTopic, rclcpp::QoS(10));
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    unitree::robot::ChannelFactory::Instance()->Init(0, NetworkInterface);
    MappingPositions positions;
    std::optional<SlamClient> client;
    Clock::time_point publishAfter{};
    if (!listenOnly) {
        client.emplace();
        client->Init();
        // Discover any old mapping stream before interpreting a rejected stop.
        const auto discoveryDeadline = Clock::now() + MappingQuietPeriod;
        while (!stopping && Clock::now() < discoveryDeadline &&
               positions.lastDelivery() == Clock::time_point{}) {
            std::this_thread::sleep_for(DisplayPeriod);
        }
        if (stopping) {
            return 0;
        }
        std::cerr << "正在结束旧 SLAM 会话…\n";
        const auto stopped = client->stopSlam();
        if (stopping) {
            return 0;
        }
        if (stopped == RequestResult::unavailable) {
            std::cerr << "旧会话停止接口未收到有效响应，未启动新建图。\n";
            return 1;
        }
        if (!waitForMappingSilence(positions, Clock::now())) {
            if (!stopping) {
                std::cerr << "旧建图位姿仍在发布，未启动新建图。\n";
            }
            return stopping ? 0 : 1;
        }
        if (stopping) {
            return 0;
        }
        if (stopped == RequestResult::rejected) {
            if (positions.lastDelivery() != Clock::time_point{}) {
                std::cerr << "已检测到旧建图，但停止请求未获确认，未启动新建图。\n";
                return 1;
            }
            std::cerr << "未检测到运行中的建图位姿，尝试建立新会话。\n";
        }
        if (!client->startMapping()) {
            return 1;
        }
        publishAfter = Clock::now();
        std::cerr << "已启动新的建图会话。Ctrl+C 结束本次会话。\n";
    }

    std::cerr << "ROS 2 位姿话题  " << RosPoseTopic << '\n';
    int result = 0;
    try {
        PositionOutput output(publisher);
        while (!stopping && rclcpp::ok()) {
            executor.spin_some();
            output.update(positions.latest(publishAfter));
            std::this_thread::sleep_for(DisplayPeriod);
        }
    } catch (const std::exception& error) {
        std::cerr << "ROS 2 位姿发布出错  " << error.what() << '\n';
        result = 1;
    }
    if (client && client->stopSlam() != RequestResult::accepted) {
        return 1;
    }
    return result;
}
}  // namespace

int main(int argc, char** argv) {
    const bool listenOnly = argc == 2 && std::string_view(argv[1]) == "--listen-only";
    if (argc != 1 && !listenOnly) {
        std::cerr << "用法  slam_position [--listen-only]\n";
        return 2;
    }
    std::signal(SIGINT, requestStop);
    std::signal(SIGTERM, requestStop);
    std::signal(SIGHUP, requestStop);
    std::signal(SIGPIPE, SIG_IGN);
    try {
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        const int result = run(listenOnly);
        rclcpp::shutdown();
        return result;
    } catch (const std::exception& error) {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        std::cerr << "SLAM 位姿程序出错  " << error.what() << '\n';
        return 1;
    }
}
