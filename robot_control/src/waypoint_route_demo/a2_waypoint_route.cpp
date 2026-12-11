#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <json-c/json.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/robot/a2/sport/sport_client.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

#include "inspection_child.hpp"

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Pose = geometry_msgs::msg::PoseStamped;
using Text = std_msgs::msg::String;
using PublisherId = std::array<std::uint8_t, RMW_GID_STORAGE_SIZE>;
using Sport = unitree::robot::a2::SportClient;
using SportState = unitree_go::msg::dds_::SportModeState_;
constexpr char Topic[] = "/robot/slam_pose";
constexpr double B = 0.7;
constexpr double C = 2.0;
constexpr double D = 4.5;
constexpr double Tolerance = 0.30;
constexpr double MaxLateralError = 0.60;
constexpr double MaxStartYaw = 0.26;
constexpr double HeightStep = 0.05;
constexpr float RouteSpeed = 0.6f;
constexpr float DescentSpeed = 1.2f;
constexpr float FlatStopSpeed = 0.18f;
constexpr float DescentStopSpeed = 0.22f;
constexpr double FlatDeceleration = 0.40;
constexpr double DescentDeceleration = 0.75;
constexpr double StopSpeedHoldDistance = 0.10;
constexpr float DefaultDescentHeight = 0.48f;
constexpr int A2wHeightMode = 9;  // fsm_name=ai_phase_height on the installed firmware
constexpr auto MotionPoseMaxAge = 500ms;
constexpr auto CommandPeriod = 50ms;
constexpr auto StandSettle = 3500ms;
constexpr auto DescentSettle = 4s;
constexpr auto HeightStablePeriod = 600ms;
constexpr auto HeightTimeout = 8s;
constexpr float HeightStableBand = 0.008f;
constexpr float MinimumHeightDrop = 0.01f;
constexpr float MotionTimeout = 0.18f;
constexpr float SetupTimeout = 0.4f;
constexpr char LiftArrival[] = "/robot/cameras/top/at_target";
constexpr char GimbalStatus[] = "/robot/cameras/top/task_status";
constexpr float InspectionSpeed = 0.5f;
constexpr double ArrivalRadius = 0.10;
constexpr double Pi = 3.141592653589793;
// 巡检转向调试参数。角速度单位为 rad/s，角度阈值单位为度。
constexpr double MinYawSpeedRadS = 0.40;
constexpr double MaxYawSpeedRadS = 1.00;
constexpr double YawToleranceDeg = 10.0;
constexpr double TurnInPlaceThresholdDeg = 20.0;
constexpr double YawSpeedGain = 1.5;

static_assert(MinYawSpeedRadS > 0.0 && MaxYawSpeedRadS >= MinYawSpeedRadS);
static_assert(YawToleranceDeg > 0.0 && YawToleranceDeg < TurnInPlaceThresholdDeg &&
              TurnInPlaceThresholdDeg < 180.0);
constexpr double YawToleranceRad = YawToleranceDeg * Pi / 180.0;
constexpr double TurnInPlaceThresholdRad = TurnInPlaceThresholdDeg * Pi / 180.0;

struct InspectionOptions {
    std::string project;
    bool startMapping = false;
    std::optional<std::string> column;
};

struct Point {
    double x;
    double y;
};

double headingError(double desired, double current) {
    return std::remainder(desired - current, 2.0 * Pi);
}

float yawCommand(double error) {
    if (std::abs(error) <= YawToleranceRad) {
        return 0.0f;
    }
    const double speed = std::clamp(std::abs(error) * YawSpeedGain, MinYawSpeedRadS, MaxYawSpeedRadS);
    return static_cast<float>(std::copysign(speed, error));
}

bool validHeight(float height) {
    return height >= 0.25f && height <= 0.70f;
}
volatile std::sig_atomic_t interrupted = 0;

void interrupt(int) { interrupted = 1; }

class Terminal {
public:
    Terminal() {
        if (tcgetattr(STDIN_FILENO, &original_) != 0) {
            throw std::runtime_error("请在 VS Code SSH 交互终端运行，空格用于急停");
        }
        auto settings = original_;
        settings.c_lflag &= ~(ICANON | ECHO);
        settings.c_cc[VMIN] = 0;
        settings.c_cc[VTIME] = 0;
        if (tcsetattr(STDIN_FILENO, TCSAFLUSH, &settings) != 0) {
            throw std::runtime_error("无法启用终端按键读取");
        }
    }

    ~Terminal() { tcsetattr(STDIN_FILENO, TCSANOW, &original_); }

    void pollKeys() {
        pollfd input{STDIN_FILENO, POLLIN, 0};
        if (::poll(&input, 1, 0) <= 0) {
            return;
        }
        if (input.revents & POLLIN) {
            char keys[128];
            const auto count = read(STDIN_FILENO, keys, sizeof(keys));
            for (ssize_t i = 0; i < count; ++i) {
                emergency_ |= keys[i] == ' ';
                escape_ |= keys[i] == '\x1b';
            }
        }
        disconnected_ |= (input.revents & (POLLHUP | POLLERR | POLLNVAL)) != 0;
    }

    bool emergency() const { return emergency_; }
    bool escape() const { return escape_; }
    bool disconnected() const { return disconnected_; }

private:
    termios original_{};
    bool emergency_ = false;
    bool escape_ = false;
    bool disconnected_ = false;
};

class Route {
public:
    Route(Terminal& terminal, bool dry, bool flat, std::optional<float> standingHeight,
          std::optional<InspectionOptions> inspection)
        : terminal_(terminal), dry_(dry), flat_(flat), standingHeight_(standingHeight),
          inspection_(std::move(inspection)),
          acceptPose_(!inspection_ || !inspection_->startMapping || dry_),
          node_(std::make_shared<rclcpp::Node>("a2_waypoint_route")) {
        subscription_ = node_->create_subscription<Pose>(
            Topic, rclcpp::QoS(1),
            [this](const Pose& message, const rclcpp::MessageInfo& info) { updatePose(message, info); });
        if (inspection_ && !dry_) {
            liftArrival_ = node_->create_subscription<Text>(
                LiftArrival, rclcpp::QoS(10),
                [this](const Text& message) { updateHoming(false, message); });
            gimbalStatus_ = node_->create_subscription<Text>(
                GimbalStatus, rclcpp::QoS(10).transient_local(),
                [this](const Text& message) { updateHoming(true, message); });
        }
        executor_.add_node(node_);

        if (!dry_) {
            unitree::robot::ChannelFactory::Instance()->Init(0, "enP8p1s0");
            sport_ = std::make_unique<Sport>();
            sport_->Init();
            motion_ = std::make_unique<unitree::robot::ChannelSubscriber<SportState>>(
                "rt/lf/sportmodestate");
            motion_->InitChannel([this](const void* input) {
                const auto& state = *static_cast<const SportState*>(input);
                std::lock_guard<std::mutex> lock(motionMutex_);
                body_ = {Clock::now(), state.mode(),
                         std::hypot(state.velocity()[0], state.velocity()[1]), state.position()[2],
                         state.yaw_speed()};
            }, 1);
        }
    }

    int run() {
        int result = 1;
        try {
            result = inspection_ ? runInspection() : followRoute();
        } catch (const std::exception& error) {
            terminal_.pollKeys();
            std::cerr << error.what() << '\n';
            if (terminal_.emergency()) {
                stop(true);
            } else if (moveSent_ || (inspection_ && (terminal_.escape() || interrupted ||
                                                    terminal_.disconnected() || active_))) {
                stop(false);
            }
        }
        if (inspection_ && !shutdownChildren()) {
            result = 1;
        }
        return result;
    }

private:
    struct XY {
        double x;
        double y;
        double yaw;
        std::string frame;
        std::int64_t stamp;
        Clock::time_point received;
    };

    struct Body {
        Clock::time_point received{};
        int mode = -1;
        float speed = 0.0f;
        float z = 0.0f;
        float yawSpeed = 0.0f;
    };

    void updatePose(const Pose& message, const rclcpp::MessageInfo& info) {
        if (!acceptPose_) {
            return;
        }
        PublisherId publisher{};
        if (inspection_) {
            std::copy_n(info.get_rmw_message_info().publisher_gid.data, publisher.size(), publisher.begin());
            if ((posePublisher_ && publisher != *posePublisher_) ||
                std::find(previousPublishers_.begin(), previousPublishers_.end(), publisher) !=
                    previousPublishers_.end()) {
                return;
            }
        }
        const auto& p = message.pose.position;
        const auto& q = message.pose.orientation;
        const auto stamp = static_cast<std::int64_t>(message.header.stamp.sec) * 1000000000 +
                           message.header.stamp.nanosec;
        const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
        if (message.header.frame_id.empty() || stamp <= 0 || !std::isfinite(p.x) ||
            !std::isfinite(p.y) || !std::isfinite(norm) || norm < 0.5 || norm > 1.5) {
            return;
        }
        const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      norm * norm - 2.0 * (q.y * q.y + q.z * q.z));
        if (pose_) {
            if (pose_->frame != message.header.frame_id || stamp < pose_->stamp) {
                poseFault_ = "SLAM 坐标系或时间戳改变";
                return;
            }
            if (stamp == pose_->stamp) {
                return;
            }
            if (std::hypot(p.x - pose_->x, p.y - pose_->y) > 0.65) {
                poseFault_ = "SLAM 位姿突然跳变";
                return;
            }
        }
        pose_ = XY{p.x, p.y, yaw, message.header.frame_id, stamp, Clock::now()};
        if (inspection_) {
            posePublisher_ = publisher;
        }
    }

    void checkInput() {
        terminal_.pollKeys();
        if (terminal_.emergency()) {
            throw std::runtime_error("空格急停");
        }
        if (inspection_ && terminal_.escape()) {
            throw std::runtime_error("Esc 停车并结束巡检");
        }
        if (interrupted || terminal_.disconnected() || !rclcpp::ok()) {
            throw std::runtime_error("终端中断，结束运行");
        }
    }

    void tick() {
        checkInput();
        executor_.spin_some(5ms);
        if (inspection_) {
            checkChild(initChild_, "伸缩杆和云台启动进程");
            checkChild(mappingChild_, "建图位姿进程");
        }
        if (poseFault_) {
            throw std::runtime_error(poseFault_);
        }
        if (active_ && (!pose_ || Clock::now() - pose_->received >= MotionPoseMaxAge)) {
            throw std::runtime_error("SLAM 位姿超时");
        }
    }

    void waitUntil(Clock::time_point deadline, const std::function<bool()>& ready,
                   const char* error) {
        while (Clock::now() < deadline) {
            tick();
            if (ready()) {
                return;
            }
            std::this_thread::sleep_for(10ms);
        }
        throw std::runtime_error(error);
    }

    Body body() {
        std::lock_guard<std::mutex> lock(motionMutex_);
        return body_;
    }

    template <typename Operation>
    int command(const char* name, Operation operation, float timeout = MotionTimeout) {
        if (dry_) {
            std::cout << "DRY " << name << std::endl;
            return 0;
        }
        sport_->SetTimeout(timeout);
        const int result = operation(*sport_);
        if (result != 0) {
            std::cerr << name << " 失败，错误码 " << result << '\n';
        }
        return result;
    }

    template <typename Operation>
    void send(const char* name, Operation operation, float timeout = MotionTimeout) {
        checkInput();
        if (command(name, operation, timeout) != 0) {
            throw std::runtime_error(std::string("运动命令失败  ") + name);
        }
        checkInput();
    }

    bool stop(bool damp) {
        for (int attempt = 0; attempt < 3; ++attempt) {
            terminal_.pollKeys();
            damp |= terminal_.emergency();
            const auto result = damp
                ? command("Damp", [](Sport& sport) { return sport.Damp(); })
                : command("StopMove", [](Sport& sport) { return sport.StopMove(); });
            terminal_.pollKeys();
            if (!damp && terminal_.emergency()) {
                damp = true;
                continue;
            }
            if (result == 0) {
                active_ = false;
                moveSent_ = false;
                std::cerr << (damp ? "阻尼指令已确认\n" : "停车指令已确认\n");
                return !damp;
            }
            std::this_thread::sleep_for(30ms);
        }
        if (!damp && !terminal_.emergency() && !dry_ && body().mode == A2wHeightMode) {
            const int zero = command("Move 0（降高模式停车）",
                                     [](Sport& sport) { return sport.Move(0.0f, 0.0f, 0.0f); });
            terminal_.pollKeys();
            if (terminal_.emergency()) {
                return stop(true);
            }
            if (zero == 0) {
                active_ = false;
                moveSent_ = false;
                std::cerr << "降高模式的零速度指令已确认\n";
                return true;
            }
        }
        std::cerr << "机器人未确认停车，使用实体遥控器接管\n";
        return false;
    }

    void prepareMotion() {
        using namespace unitree::robot::a2;
        const auto stand = [](Sport& sport) { return sport.StandUp(); };
        const auto balance = [](Sport& sport) { return sport.BalanceStand(); };
        if (dry_) {
            send("StandUp", stand);
            send("BalanceStand", balance);
            return;
        }

        const auto still = [](const Body& state) {
            return Clock::now() - state.received < 300ms && state.speed < 0.08f;
        };
        waitUntil(Clock::now() + 2s, [&] { return still(body()); }, "缺少新鲜的静止运动状态");
        const auto inDefaultMode = [&] {
            const auto state = body();
            return state.mode == ID_DEFAULT_MODE && still(state);
        };
        if (!inDefaultMode()) {
            if (body().mode != ID_STAND_UP) {
                send("StandUp", stand, SetupTimeout);
            }
            // StandUp acknowledges the request before the standing motion finishes.
            const auto settledAt = Clock::now() + StandSettle;
            const auto deadline = settledAt + 3s;
            waitUntil(deadline, [&] {
                const auto state = body();
                return inDefaultMode() || (Clock::now() >= settledAt &&
                                           state.mode == ID_STAND_UP && still(state));
            }, "站立未就绪，未开始行进");
            while (!inDefaultMode()) {
                checkInput();
                if (Clock::now() >= deadline) {
                    throw std::runtime_error("BalanceStand 尚未被接受，未开始行进");
                }
                const auto current = body();
                if (current.mode == ID_STAND_UP && still(current)) {
                    const int result = command("BalanceStand", balance, SetupTimeout);
                    if (result == 0) {
                        break;
                    }
                    if (result != -1) {
                        throw std::runtime_error("BalanceStand 接口失败，未开始行进");
                    }
                }
                const auto nextAttempt = Clock::now() + 250ms;
                waitUntil(nextAttempt + 500ms, [&] {
                    return inDefaultMode() || Clock::now() >= nextAttempt;
                }, "切换步态等待超时");
            }
            waitUntil(Clock::now() + 2s, inDefaultMode, "机器人未确认进入默认步态");
        }
        send("StopMove（前进前检查）", [](Sport& sport) { return sport.StopMove(); }, SetupTimeout);
        std::cerr << "默认步态和停车接口已确认\n";
    }

    void waitStopped(bool checkYaw, const char* error) {
        active_ = true;
        std::optional<Clock::time_point> stillSince;
        waitUntil(Clock::now() + 3s, [&] {
            if (dry_) {
                return true;
            }
            const auto state = body();
            const auto now = Clock::now();
            if (now - state.received >= 300ms || !(state.speed < 0.05f) ||
                (checkYaw && !(std::abs(state.yawSpeed) < 0.05f))) {
                stillSince.reset();
                return false;
            }
            if (!stillSince) {
                stillSince = now;
            }
            return now - *stillSince >= 300ms;
        }, error);
    }

    bool pauseAtC() {
        std::cerr << "到达 C，停车并等待停稳\n";
        if (!stop(false)) {
            return false;
        }
        waitStopped(false, "C 点未确认停稳，结束路线");

        if (!flat_) {
            const float target = standingHeight_
                ? *standingHeight_ - static_cast<float>(HeightStep) : DefaultDescentHeight;
            const auto before = body();
            if (!dry_ && (Clock::now() - before.received >= 300ms || !std::isfinite(before.z))) {
                throw std::runtime_error("C 点缺少有效的降高前里程计，保持停车");
            }
            std::cerr << "C 点 BodyHeight 参数 " << target << "，等待高度稳定\n";
            send("BodyHeight", [=](Sport& sport) { return sport.BodyHeight(target); }, SetupTimeout);
            const auto requestedAt = Clock::now();
            std::optional<Body> stableFrom;
            waitUntil(requestedAt + HeightTimeout, [&] {
                if (dry_) {
                    return true;
                }
                const auto state = body();
                const auto now = Clock::now();
                if (state.received < requestedAt || now - state.received >= 300ms ||
                    state.mode != A2wHeightMode || !(state.speed < 0.05f) ||
                    !std::isfinite(state.z) || !(before.z - state.z >= MinimumHeightDrop)) {
                    stableFrom.reset();
                    return false;
                }
                if (!stableFrom || std::abs(state.z - stableFrom->z) > HeightStableBand) {
                    stableFrom = state;
                }
                return now - requestedAt >= DescentSettle &&
                       state.received - stableFrom->received >= HeightStablePeriod;
            }, "C 点未确认降高完成并稳定，保持停车");
            if (!dry_) {
                std::cerr << "C 点高度已稳定，里程计 Z 降幅 " << before.z - body().z << " m\n";
            }
            send("Move 0", [](Sport& sport) { return sport.Move(0.0f, 0.0f, 0.0f); });
        }
        return true;
    }

    int followRoute() {
        std::cerr << "等待 " << Topic << "。请将机身对准地图 +X，按空格进入阻尼。\n";
        if (inspection_) {
            while (!pose_ || Clock::now() - pose_->received >= MotionPoseMaxAge) {
                tick();
                std::this_thread::sleep_for(10ms);
            }
        } else {
            waitUntil(Clock::now() + 12s, [this] { return pose_.has_value(); },
                      "未收到有效 SLAM 位姿");
        }
        if (std::hypot(pose_->x, pose_->y) > Tolerance || std::abs(pose_->yaw) > MaxStartYaw) {
            throw std::runtime_error("起点须距离 A 不超过 0.30 m，机身须朝地图 +X（±15°）");
        }

        checkInput();
        active_ = true;
        prepareMotion();

        if (std::hypot(pose_->x, pose_->y) > Tolerance || std::abs(pose_->yaw) > MaxStartYaw) {
            throw std::runtime_error("站立后已偏离 A 或未朝地图 +X");
        }

        auto nextMove = Clock::now();
        auto progressTime = nextMove;
        auto deadline = nextMove + 18s;
        double progress = pose_->x;
        bool passedB = false;
        bool passedC = false;
        bool lateralReported = false;
        bool braking = false;
        float speedLimit = RouteSpeed;
        std::cerr << "A → B，0.6 m/s\n";
        for (;;) {
            tick();
            const auto now = Clock::now();
            if (std::abs(pose_->y) > MaxLateralError) {
                throw std::runtime_error("横向偏差超过 0.60 m");
            }
            if (passedC && pose_->x >= D) {
                std::cerr << "通过 D 的 X 坐标，停车。XY " << pose_->x << ' ' << pose_->y << '\n';
                return stop(false) ? 0 : 1;
            }
            if (pose_->x >= progress + 0.10) {
                progress = pose_->x;
                progressTime = now;
            }
            if (now > deadline || now - progressTime > 2400ms) {
                throw std::runtime_error("路线超时或未检测到向前进展");
            }
            if (std::abs(pose_->y) > Tolerance && !lateralReported) {
                std::cerr << "横向偏差超过 0.30 m，保持机身前向速度\n";
                lateralReported = true;
            }
            if (!passedB && pose_->x >= B) {
                passedB = true;
                std::cerr << "B → C，巡航上限 0.6 m/s\n";
            }
            if (!passedC && pose_->x >= C) {
                if (!pauseAtC()) {
                    return 1;
                }
                passedC = true;
                nextMove = Clock::now();
                deadline += nextMove - now;
                progressTime = nextMove;
                progress = pose_->x;
                braking = false;
                speedLimit = flat_ ? RouteSpeed : DescentSpeed;
                std::cerr << "C → D，巡航上限 " << speedLimit << " m/s\n";
                continue;
            }
            if (Clock::now() >= nextMove) {
                nextMove = Clock::now() + CommandPeriod;
                const bool descending = passedC && !flat_;
                const float cruiseSpeed = descending ? DescentSpeed : RouteSpeed;
                if (passedC) {
                    const double minSpeed = descending ? DescentStopSpeed : FlatStopSpeed;
                    const double deceleration = descending ? DescentDeceleration : FlatDeceleration;
                    const double remaining = std::max(D - pose_->x - StopSpeedHoldDistance, 0.0);
                    const float limit = static_cast<float>(
                        std::sqrt(minSpeed * minSpeed + 2.0 * deceleration * remaining));

                    // Do not accelerate again if the estimated X jitters backward while braking.
                    speedLimit = std::min(speedLimit, limit);
                    if (!braking && speedLimit < cruiseSpeed) {
                        braking = true;
                        std::cerr << "接近 D，开始减速\n";
                    }
                }

                moveSent_ = true;
                const std::string log = dry_ ? "Move " + std::to_string(speedLimit) : "Move";
                send(log.c_str(), [speed = speedLimit](Sport& sport) {
                    return sport.Move(speed, 0.0f, 0.0f);
                });
            }
            std::this_thread::sleep_for(10ms);
        }
    }

    void updateHoming(bool gimbal, const Text& message) {
        if (!waitingForHome_) {
            return;
        }
        std::unique_ptr<json_object, decltype(&json_object_put)> status(
            json_tokener_parse(message.data.c_str()), json_object_put);
        json_object* requestId = nullptr;
        if (!json_object_is_type(status.get(), json_type_object) ||
            !json_object_object_get_ex(status.get(), "request_id", &requestId) || requestId) {
            return;
        }
        const auto field = [&](const char* name) -> std::string_view {
            json_object* value = nullptr;
            if (!json_object_object_get_ex(status.get(), name, &value) ||
                !json_object_is_type(value, json_type_string)) {
                return {};
            }
            return json_object_get_string(value);
        };
        if (gimbal && field("kind") != "startup_home") {
            return;
        }
        const auto state = field("state");
        if (state == "succeeded") {
            (gimbal ? gimbalHomed_ : liftHomed_) = true;
        } else if (state == "failed" || state == "rejected" || state == "cancelled") {
            homingError_ = gimbal ? "云台启动回零失败" : "伸缩杆启动回零失败";
            const auto reason = field(gimbal ? "message" : "reason");
            if (!reason.empty()) {
                homingError_ += "：";
                homingError_ += reason;
            }
        }
    }

    static void checkChild(InspectionChild& child, const char* name) {
        if (const auto code = child.exitCode()) {
            throw std::runtime_error(std::string(name) + "已退出，退出码 " + std::to_string(*code));
        }
    }

    void startInspectionServices() {
        if (dry_) {
            std::cerr << "DRY 初始化伸缩杆和云台；使用外部测试位姿\n";
            return;
        }
        const auto discoveryEnds = Clock::now() + 750ms;
        waitUntil(discoveryEnds + 250ms, [&] {
            if (node_->count_publishers(LiftArrival) || node_->count_publishers(GimbalStatus)) {
                throw std::runtime_error("已发现运行中的伸缩杆或云台，请先结束旧的初始化进程");
            }
            return Clock::now() >= discoveryEnds;
        }, "准备初始化时 ROS 2 发现超时");
        std::cerr << "初始化伸缩杆和云台，等待两者回零完成\n";
        waitingForHome_ = true;
        initChild_.start(inspection_->project + "/src/init_lift_gimbal.sh");
        waitUntil(Clock::now() + 80s, [&] {
            if (!homingError_.empty()) {
                throw std::runtime_error(homingError_);
            }
            return liftHomed_ && gimbalHomed_;
        }, "等待伸缩杆和云台启动回零超时");
        waitingForHome_ = false;

        if (inspection_->startMapping) {
            for (const auto& endpoint : node_->get_publishers_info_by_topic(Topic)) {
                previousPublishers_.push_back(endpoint.endpoint_gid());
            }
            const auto log = inspection_->project + "/build/slam_position.log";
            std::cerr << "在后台启动新建图。巡检退出后建图继续运行，日志 " << log << '\n';
            mappingChild_.start(inspection_->project + "/src/slam_position_demo/run.sh", log);
            acceptPose_ = true;
        }
    }

    void inspectionMove(float speed, float yawSpeed) {
        moveSent_ = true;
        const std::string label = dry_
            ? "Move " + std::to_string(speed) + " 0 " + std::to_string(yawSpeed)
            : "Move";
        send(label.c_str(), [=](Sport& sport) { return sport.Move(speed, 0.0f, yawSpeed); });
    }

    void stopAndSettle(const char* error) {
        if (!stop(false)) {
            throw std::runtime_error(error);
        }
        waitStopped(true, error);
    }

    void align(double yaw) {
        const auto deadline = Clock::now() + 18s;
        do {
            auto nextCommand = Clock::now();
            waitUntil(deadline, [&] {
                const auto speed = yawCommand(headingError(yaw, pose_->yaw));
                if (speed == 0.0f) {
                    return true;
                }
                const auto now = Clock::now();
                if (now >= nextCommand) {
                    nextCommand = now + CommandPeriod;
                    inspectionMove(0.0f, speed);
                }
                return false;
            }, "原地转向超时");
            stopAndSettle("转向后未确认停稳");
            if (std::abs(headingError(yaw, pose_->yaw)) <= YawToleranceRad) {
                return;
            }
        } while (Clock::now() < deadline);
        throw std::runtime_error("原地转向超时，停稳后朝向仍超出容差");
    }

    void driveTo(const char* label, Point goal) {
        tick();
        const Point start{pose_->x, pose_->y};
        const double dx = goal.x - start.x;
        const double dy = goal.y - start.y;
        const double length = std::hypot(dx, dy);
        std::cerr << "前往 " << label << "，目标 XY " << goal.x << ' ' << goal.y << '\n';
        if (length <= ArrivalRadius) {
            return;
        }
        align(std::atan2(dy, dx));

        auto nextCommand = Clock::now();
        const auto travelTime = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(8.0 + length / 0.2));
        auto progressAt = nextCommand;
        double progressDistance = length;
        float speedLimit = InspectionSpeed;
        bool lateralReported = false;
        bool braking = false;
        waitUntil(nextCommand + travelTime, [&] {
            const auto now = Clock::now();
            const double remainingX = goal.x - pose_->x;
            const double remainingY = goal.y - pose_->y;
            const double distance = std::hypot(remainingX, remainingY);
            if (distance <= ArrivalRadius) {
                return true;
            }
            const double lateral = std::abs(dx * (pose_->y - start.y) - dy * (pose_->x - start.x)) / length;
            if (lateral > MaxLateralError) {
                throw std::runtime_error("路点横向偏差超过 0.60 m");
            }
            if (lateral > Tolerance && !lateralReported) {
                std::cerr << "路点横向偏差超过 0.30 m，修正航向\n";
                lateralReported = true;
            }
            if (progressDistance - distance >= 0.08) {
                progressDistance = distance;
                progressAt = now;
            }
            if (now - progressAt > 2400ms) {
                throw std::runtime_error("未检测到朝路点前进");
            }
            if (now >= nextCommand) {
                const double heading = std::atan2(remainingY, remainingX);
                const double error = headingError(heading, pose_->yaw);
                if (std::abs(error) > TurnInPlaceThresholdRad) {
                    std::cerr << "航向偏差超过 " << TurnInPlaceThresholdDeg << "°，原地对准后继续前进\n";
                    align(heading);
                    progressAt = nextCommand = Clock::now();
                    return false;
                }
                nextCommand = now + CommandPeriod;
                const double brakingDistance = std::max(distance - ArrivalRadius - StopSpeedHoldDistance, 0.0);
                const auto limit = static_cast<float>(std::sqrt(
                    FlatStopSpeed * FlatStopSpeed + 2.0 * FlatDeceleration * brakingDistance));
                speedLimit = std::min(speedLimit, limit);
                if (!braking && speedLimit < InspectionSpeed) {
                    std::cerr << "接近 " << label << "，开始减速\n";
                    braking = true;
                }
                inspectionMove(speedLimit, yawCommand(error));
            }
            return false;
        }, "路点行驶超时");
        stopAndSettle("到达路点后未确认停稳");
        if (std::hypot(goal.x - pose_->x, goal.y - pose_->y) > Tolerance) {
            throw std::runtime_error("停稳后偏离目标路点超过 0.30 m");
        }
        std::cerr << "已到达 " << label << "，停车坐标 " << pose_->x << ' ' << pose_->y << '\n';
    }

    void scanAt(const char* label, Point point, const std::string& column) {
        driveTo(label, point);
        std::cerr << label << " 对齐地图 yaw 180°\n";
        align(Pi);
        std::cerr << label << " 已停稳，开始左侧扫码，第 " << column << " 列\n";
        if (dry_) {
            std::cerr << "DRY 跳过硬件扫码\n";
        } else {
            scanChild_.start(inspection_->project + "/src/run_scan_left_qr.sh", {}, column);
            std::optional<int> scanResult;
            waitUntil(Clock::now() + 5min, [&] {
                scanResult = scanChild_.exitCode();
                return scanResult.has_value();
            }, "等待扫码结束超时");
            if (*scanResult != 0) {
                throw std::runtime_error("扫码未完成，退出码 " + std::to_string(*scanResult));
            }
        }
    }

    int runInspection() {
        std::cerr << "巡检启动。空格进入阻尼，Esc 停车。\n";
        checkInput();
        startInspectionServices();
        if (const int slopeResult = followRoute(); slopeResult != 0) {
            return slopeResult;
        }
        waitStopped(true, "下坡到达 D 后未确认停稳");
        if (!inspection_->column || *inspection_->column == "1") {
            scanAt("E", {4.941, -3.855}, "1");
        }
        if (!inspection_->column || *inspection_->column == "2") {
            scanAt("第二列扫码点", {4.401, -3.742}, "2");
        }
        driveTo("返程点 1", {1.988, -1.589});
        driveTo("返程点 2", {0.0, -1.589});
        driveTo("原点", {0.0, 0.0});
        std::cerr << "原点对齐地图 yaw 0°\n";
        align(0.0);
        send("StandDown", [](Sport& sport) { return sport.StandDown(); }, SetupTimeout);
        active_ = false;
        if (!dry_) {
            const auto settledAt = Clock::now() + StandSettle;
            waitUntil(settledAt + 3s, [&] {
                const auto state = body();
                return Clock::now() >= settledAt && Clock::now() - state.received < 300ms &&
                       state.mode == unitree::robot::a2::ID_STAND_DOWN && state.speed < 0.05f;
            }, "未确认机器狗趴下");
        }
        checkInput();
        std::cerr << "巡检完成，机器狗已趴下\n";
        return 0;
    }

    bool shutdownChildren() {
        mappingChild_.release();
        const std::array<InspectionChild*, 2> children{&scanChild_, &initChild_};
        for (const auto child : children) {
            child->signal(SIGTERM);
        }
        bool handledDamp = terminal_.emergency();
        bool handledEscape = terminal_.escape();
        auto handleKeys = [&] {
            terminal_.pollKeys();
            if (!handledDamp && terminal_.emergency()) {
                stop(true);
                handledDamp = true;
            } else if (!handledDamp && !handledEscape && terminal_.escape()) {
                stop(false);
                handledEscape = true;
            }
        };
        const auto deadline = Clock::now() + 12s;
        do {
            handleKeys();
            bool allStopped = true;
            for (const auto child : children) {
                allStopped &= !child->running();
            }
            if (allStopped) {
                return !handledDamp && !handledEscape;
            }
            std::this_thread::sleep_for(10ms);
        } while (Clock::now() < deadline);
        std::cerr << "子进程关闭超时\n";
        return false;
    }

    Terminal& terminal_;
    bool dry_;
    bool flat_;
    std::optional<float> standingHeight_;
    std::optional<InspectionOptions> inspection_;
    bool acceptPose_;
    std::vector<PublisherId> previousPublishers_;
    std::optional<PublisherId> posePublisher_;
    InspectionChild initChild_;
    InspectionChild mappingChild_;
    InspectionChild scanChild_;
    bool waitingForHome_ = false;
    bool liftHomed_ = false;
    bool gimbalHomed_ = false;
    std::string homingError_;
    bool active_ = false;
    bool moveSent_ = false;
    const char* poseFault_ = nullptr;
    std::optional<XY> pose_;
    std::mutex motionMutex_;
    Body body_;
    std::unique_ptr<Sport> sport_;
    std::unique_ptr<unitree::robot::ChannelSubscriber<SportState>> motion_;
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<Pose>::SharedPtr subscription_;
    rclcpp::Subscription<Text>::SharedPtr liftArrival_;
    rclcpp::Subscription<Text>::SharedPtr gimbalStatus_;
    rclcpp::executors::SingleThreadedExecutor executor_;
};
}  // namespace

int main(int argc, char** argv) {
    bool dry = false;
    bool flat = false;
    bool startMapping = false;
    std::string inspectionProject;
    std::optional<std::string> inspectionColumn;
    std::optional<float> standingHeight;
    for (int i = 1; i < argc; ++i) {
        const std::string_view option(argv[i]);
        if (option == "--dry-run") {
            dry = true;
        } else if (option == "--flat") {
            flat = true;
        } else if (option == "--inspection" && i + 1 < argc) {
            inspectionProject = argv[++i];
        } else if (option == "--start-mapping") {
            startMapping = true;
        } else if (option == "--standing-height" && i + 1 < argc) {
            try {
                const std::string value(argv[++i]);
                std::size_t used = 0;
                const float height = std::stof(value, &used);
                if (used != value.size() || !validHeight(height)) {
                    throw std::invalid_argument("standing height");
                }
                standingHeight = height;
            } catch (const std::exception&) {
                std::cerr << "--standing-height 需要 0.25 到 0.70 之间的实测米数\n";
                return 2;
            }
        } else if (!inspectionProject.empty() && !inspectionColumn &&
                   (option == "1" || option == "2")) {
            inspectionColumn = std::string(option);
        } else {
            std::cerr << "用法  a2_waypoint_route [--dry-run] [--flat | --standing-height 米数]\n";
            std::cerr << "巡检  run_inspection.sh [1|2] 或 run_inspection_with_mapping.sh [1|2]，默认依次扫两列\n";
            return option == "--help" ? 0 : 2;
        }
    }
    if (flat && standingHeight) {
        std::cerr << "--flat 与 --standing-height 不能同时使用\n";
        return 2;
    }
    std::optional<InspectionOptions> inspection;
    if (!inspectionProject.empty()) {
        inspection = InspectionOptions{inspectionProject, startMapping, inspectionColumn};
    } else if (startMapping) {
        std::cerr << "--start-mapping 需要通过巡检脚本调用\n";
        return 2;
    }
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    std::signal(SIGHUP, interrupt);
    try {
        Terminal terminal;
        rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
        int result;
        {
            Route route(terminal, dry, flat, standingHeight, std::move(inspection));
            result = route.run();
        }
        rclcpp::shutdown();
        return result;
    } catch (const std::exception& error) {
        if (rclcpp::ok()) {
            rclcpp::shutdown();
        }
        std::cerr << error.what() << '\n';
        return 1;
    }
}
