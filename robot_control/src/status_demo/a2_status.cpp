#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <sys/ioctl.h>
#include <unistd.h>

#include <unitree/idl/go2/SportModeState_.hpp>
#include <unitree/idl/hg/BmsState_.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/ros2/Odometry_.hpp>
#include <unitree/robot/channel/channel_subscriber.hpp>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Motion = unitree_go::msg::dds_::SportModeState_;
using Battery = unitree_hg::msg::dds_::BmsState_;
using LowState = unitree_hg::msg::dds_::LowState_;
using SlamOdometry = nav_msgs::msg::dds_::Odometry_;

constexpr char NetworkInterface[] = "enP8p1s0";
constexpr auto RefreshPeriod = 100ms;
constexpr auto MotionTimeout = 1s;
constexpr auto SlamOdometryTimeout = 2s;
constexpr auto BatteryTimeout = 5s;
constexpr float DegreesPerRadian = 57.2957795f;

volatile std::sig_atomic_t exitRequested = 0;

void onSignal(int) {
    exitRequested = 1;
}

template <typename Message>
struct Sample {
    Message data;
    Clock::time_point received;
};

template <typename Message>
class Latest {
public:
    explicit Latest(const char* topic) : subscriber_(topic) {
        subscriber_.InitChannel([this](const void* message) {
            const auto received = Clock::now();
            std::lock_guard<std::mutex> lock(mutex_);
            sample_ = Sample<Message>{*static_cast<const Message*>(message), received};
        });
    }

    std::optional<Sample<Message>> read() {
        std::lock_guard<std::mutex> lock(mutex_);
        return sample_;
    }

private:
    std::mutex mutex_;
    std::optional<Sample<Message>> sample_;
    // Release the DDS subscription before destroying the callback's data.
    unitree::robot::ChannelSubscriber<Message> subscriber_;
};

class TerminalPanel {
public:
    TerminalPanel() {
        std::cout << "\033[?1049h\033[?25l\033[?7l\033[2J" << std::flush;
    }

    ~TerminalPanel() {
        std::cout << "\033[?7h\033[?25h\033[?1049l" << std::flush;
    }

    void draw(const std::vector<std::string>& lines) const {
        winsize window{};
        ioctl(STDOUT_FILENO, TIOCGWINSZ, &window);
        const auto count = window.ws_row == 0
            ? lines.size() : std::min<std::size_t>(window.ws_row, lines.size());
        std::ostringstream frame;
        for (std::size_t row = 0; row < count; ++row) {
            frame << "\033[" << row + 1 << ";1H\033[2K" << lines[row];
        }
        std::cout << frame.str() << std::flush;
    }
};

const char* motionMode(unsigned id) {
    static constexpr std::array<const char*, 16> names = {
        "阻尼（被动）", "趴下", "站高", "默认行走", "跑步", "攀爬",
        "左侧步态", "右侧步态", "倒立", "双足站立", "前翻", "后翻",
        "恢复站立", "机身高度控制", "机身位置控制", "姿态控制"
    };
    return id < names.size() ? names[id] : "未知模式";
}

std::string triplet(const std::array<float, 3>& values, float scale = 1.0f) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(3)
         << values[0] * scale << " / "
         << values[1] * scale << " / "
         << values[2] * scale;
    return text.str();
}

std::string batteryStatus(const std::optional<Sample<Battery>>& sample, Clock::time_point now) {
    if (!sample) {
        return "未收到数据";
    }
    if (now - sample->received >= BatteryTimeout) {
        return "数据超时";
    }
    const unsigned soc = sample->data.soc();
    if (soc > 100) {
        return "电量无效（原始值 " + std::to_string(soc) + "）";
    }
    return std::to_string(soc) + "%";
}

void appendMappingPose(std::vector<std::string>& lines,
                       const std::optional<Sample<SlamOdometry>>& sample, Clock::time_point now) {
    std::string status = "等待建图数据（按 q 开始后更新）";
    std::string coordinates = "--";
    std::string frames = "--";
    if (sample && now - sample->received >= SlamOdometryTimeout) {
        status = "数据超时";
    } else if (sample) {
        const auto& data = sample->data;
        const auto& position = data.pose().pose().position();
        const auto& parent = data.header().frame_id();
        const auto& child = data.child_frame_id();
        frames = (parent.empty() ? "未标注" : parent) + " → " +
                 (child.empty() ? "未标注" : child);
        if (std::isfinite(position.x()) && std::isfinite(position.y()) &&
            std::isfinite(position.z())) {
            status = "正在接收";
            std::ostringstream xyz;
            xyz << std::fixed << std::setprecision(3)
                << position.x() << " / " << position.y() << " / " << position.z();
            coordinates = xyz.str();
        } else {
            status = "坐标无效";
        }
    }
    lines.emplace_back("SLAM 建图位姿  " + status);
    lines.emplace_back("SLAM 建图 XYZ（m）  " + coordinates);
    lines.emplace_back("SLAM 建图坐标系  " + frames);
}

void run() {
    Latest<Motion> motion("rt/lf/sportmodestate");
    Latest<SlamOdometry> mapping("rt/unitree/slam_mapping/odom");
    Latest<LowState> lowState("rt/lf/lowstate");
    Latest<Battery> mainBattery("rt/lf/bmsstate");
    Latest<Battery> secondBattery("rt/lf/secondary_bmsstate");
    TerminalPanel panel;

    while (!exitRequested && std::cout) {
        const auto state = motion.read();
        const auto mappingPose = mapping.read();
        const auto imu = lowState.read();
        const auto main = mainBattery.read();
        const auto second = secondBattery.read();
        const auto now = Clock::now();
        std::vector<std::string> lines{
            "A2W 实时状态（只读）",
            std::string("网口  ") + NetworkInterface + "    刷新 10 Hz    Ctrl+C 退出"
        };
        appendMappingPose(lines, mappingPose, now);
        lines.emplace_back("主电池电量  " + batteryStatus(main, now));
        lines.emplace_back("第二电池电量  " + batteryStatus(second, now));

        if (!state || now - state->received >= MotionTimeout) {
            lines.emplace_back(state ? "运动状态  数据超时" : "运动状态  等待 DDS 数据");
            lines.insert(lines.end(), {
                "运动模式  --",
                "速度 XYZ（m/s）  --",
                "偏航角速度（rad/s）  --",
                "位置 XYZ（里程计，m）  --",
                "步态编号 / 动作进度  --"
            });
        } else {
            const auto& data = state->data;
            const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 now - state->received).count();
            std::ostringstream info;
            info << "运动状态  在线    数据年龄 " << age << " ms    运动错误码 0x"
                 << std::hex << data.error_code();
            lines.push_back(info.str());
            lines.emplace_back(std::string("运动模式  ") + motionMode(data.mode()) +
                               "（" + std::to_string(data.mode()) + "）");
            lines.emplace_back("速度 XYZ（m/s）  " + triplet(data.velocity()));
            std::ostringstream yaw;
            yaw << "偏航角速度（rad/s）  " << std::fixed << std::setprecision(3) << data.yaw_speed();
            lines.push_back(yaw.str());
            lines.emplace_back("位置 XYZ（里程计，m）  " + triplet(data.position()));
            std::ostringstream gait;
            gait << "步态编号 / 动作进度  " << static_cast<unsigned>(data.gait_type())
                 << " / " << std::fixed << std::setprecision(2) << data.progress();
            lines.push_back(gait.str());
        }

        const std::string attitudeLabel = "姿态 横滚 / 俯仰 / 偏航（°，机身 IMU）  ";
        if (!imu) {
            lines.push_back(attitudeLabel + "未收到数据");
        } else if (now - imu->received >= MotionTimeout) {
            lines.push_back(attitudeLabel + "数据超时");
        } else {
            lines.push_back(attitudeLabel + triplet(imu->data.imu_state().rpy(), DegreesPerRadian));
        }

        panel.draw(lines);
        std::this_thread::sleep_until(now + RefreshPeriod);
    }
}
}  // namespace

int main() {
    if (!isatty(STDOUT_FILENO)) {
        std::cerr << "请在终端中直接运行状态面板。\n";
        return 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGHUP, onSignal);
    try {
        unitree::robot::ChannelFactory::Instance()->Init(0, NetworkInterface);
        run();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "状态订阅启动失败  " << error.what() << '\n';
        return 1;
    }
}
