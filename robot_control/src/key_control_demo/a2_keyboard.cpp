#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <poll.h>
#include <string>
#include <string_view>
#include <unistd.h>

#include <unitree/robot/a2/sport/sport_client.hpp>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using SportClient = unitree::robot::a2::SportClient;

constexpr unsigned Forward = 1, Back = 2, YawLeft = 4, YawRight = 8;
constexpr unsigned Left = 16, Right = 32, Stand = 64, Down = 128;
constexpr unsigned Emergency = 256, Enabled = 512, Directions = 63;
constexpr auto InputTimeout = 350ms;
constexpr auto MovePeriod = 50ms;
constexpr char NetworkInterface[] = "enP8p1s0";
constexpr float TravelSpeed = 0.3f, StrafeSpeed = 0.4f, YawSpeed = 0.4f;

volatile std::sig_atomic_t quitting = 0;
void onSignal(int) { quitting = 1; }

class Controller {
public:
    explicit Controller(SportClient* sport) : sport_(sport) {}

    void frame(std::string_view line, Clock::time_point now) {
        const auto split = line.find(' ');
        if (split == std::string_view::npos) {
            return;
        }
        long long timestamp = 0;
        unsigned keys = 0;
        const auto timeResult = std::from_chars(line.data(), line.data() + split, timestamp);
        const auto keysResult = std::from_chars(line.data() + split + 1, line.data() + line.size(), keys);
        if (timeResult.ec != std::errc{} || timeResult.ptr != line.data() + split ||
            keysResult.ec != std::errc{} || keysResult.ptr != line.data() + line.size() ||
            keys > (Enabled | Emergency | Stand | Down | Directions)) {
            return;
        }

        const auto current = std::chrono::duration_cast<std::chrono::milliseconds>(
                                 now.time_since_epoch()).count();
        if (timestamp < current - InputTimeout.count() || timestamp > current) {
            return;
        }

        lastInput_ = Clock::time_point(std::chrono::milliseconds(timestamp));
        if (!(keys & Enabled)) {
            resetInput();
            return;
        }

        pressed_ |= keys & ~keys_;
        keys_ = keys;
        if (armed_ && !(keys_ & (Stand | Down | Emergency | Directions))) {
            waitForNeutral_ = false;
        }
    }

    void update(Clock::time_point now) {
        if (now - lastInput_ >= InputTimeout) {
            resetInput();
        }

        const unsigned pressed = pressed_;
        pressed_ = 0;

        if (pressed & Emergency) {
            std::cout << "Emergency stop (Space); press R to re-arm." << std::endl;
            disarm();
            stop(true);
            return;
        }
        if (keys_ & Emergency) {
            stop(false);
            return;
        }
        if (pressed & Down) {
            disarm();
            if (stop(false)) {
                call("StandDown", 1.0f, [&] { return sport_->StandDown(); });
            }
            return;
        }
        if (pressed & Stand) {
            disarm();
            if (stop(false)) {
                armed_ = call("StandUp", 1.0f, [&] { return sport_->StandUp(); });
                standReadyAt_ = Clock::now() + 900ms;
            }
            return;
        }
        if (!(keys_ & Enabled) || !armed_ || (keys_ & (Stand | Down))) {
            stop(false);
            return;
        }

        const unsigned direction = keys_ & Directions;
        if (direction == 0) {
            waitForNeutral_ = false;
            stop(false);
            return;
        }
        if (waitForNeutral_ || now < standReadyAt_ || now < nextMove_) {
            return;
        }

        const float vx = TravelSpeed * axis(direction, Forward, Back);
        const float vy = StrafeSpeed * axis(direction, Left, Right);
        const float yaw = YawSpeed * axis(direction, YawLeft, YawRight);
        if (vx == 0 && vy == 0 && yaw == 0) {
            stop(false);
            return;
        }

        if (!balanced_) {
            balanced_ = call("BalanceStand", 0.4f, [&] { return sport_->BalanceStand(); });
            if (!balanced_) {
                disarm();
                stop(true);
            }
            // Read any pending key-up or stop event before sending a velocity.
            return;
        }

        nextMove_ = now + MovePeriod;
        moving_ = true;
        if (!sport_) {
            std::cout << "DRY Move " << vx << ' ' << vy << ' ' << yaw << std::endl;
            return;
        }
        sport_->SetTimeout(0.20f);
        const int result = sport_->Move(vx, vy, yaw);
        if (result != 0) {
            std::cerr << "Move failed: " << result << std::endl;
            disarm();
            stop(true);
        }
    }

    void shutdown() { resetInput(); stop(false); }

private:
    static int axis(unsigned keys, unsigned positive, unsigned negative) {
        return static_cast<int>((keys & positive) != 0) -
               static_cast<int>((keys & negative) != 0);
    }

    template <class Call>
    bool call(const char* name, float timeout, Call operation) {
        if (!sport_) {
            std::cout << "DRY " << name << std::endl;
            return true;
        }
        sport_->SetTimeout(timeout);
        const int result = operation();
        if (result == 0) {
            std::cout << name << " OK" << std::endl;
            return true;
        }
        std::cerr << name << " failed: " << result << std::endl;
        return false;
    }

    bool stop(bool force) {
        if (!force && !moving_) {
            return true;
        }
        if (Clock::now() < nextStop_) {
            return false;
        }
        const bool stopped = call("StopMove", 0.20f, [&] { return sport_->StopMove(); });
        moving_ = !stopped;
        if (!stopped) {
            nextStop_ = Clock::now() + 100ms;
            disarm();
        }
        return stopped;
    }

    void disarm() {
        armed_ = false;
        balanced_ = false;
        waitForNeutral_ = true;
    }

    void resetInput() {
        if (keys_ & Enabled) {
            std::cout << "Input inactive; press R to re-arm." << std::endl;
        }
        keys_ = 0;
        // Preserve a Space press even if focus was lost immediately afterward.
        pressed_ &= Emergency;
        disarm();
    }

    SportClient* sport_;
    unsigned keys_ = 0;
    unsigned pressed_ = 0;
    bool armed_ = false;
    bool balanced_ = false;
    bool waitForNeutral_ = true;
    bool moving_ = false;
    Clock::time_point lastInput_{};
    Clock::time_point nextMove_{};
    Clock::time_point nextStop_{};
    Clock::time_point standReadyAt_{};
};

void run(Controller& controller) {
    std::string pending;
    while (!quitting) {
        pollfd input{STDIN_FILENO, POLLIN, 0};
        const int ready = poll(&input, 1, 20);
        if (ready < 0 || (ready > 0 && !(input.revents & POLLIN))) {
            break;
        }
        if (ready > 0) {
            char bytes[4096];
            const auto count = read(STDIN_FILENO, bytes, sizeof(bytes));
            if (count <= 0) {
                break;
            }
            pending.append(bytes, static_cast<std::size_t>(count));
            std::size_t start = 0;
            for (auto end = pending.find('\n'); end != std::string::npos;
                 end = pending.find('\n', start)) {
                controller.frame(std::string_view(pending).substr(start, end - start), Clock::now());
                start = end + 1;
            }
            pending.erase(0, start);
            if (pending.size() > 128) {
                break;
            }
            // Drain already buffered frames before acting, including key releases.
            if (input.revents & POLLHUP) {
                break;
            }
        }
        if (!quitting) {
            controller.update(Clock::now());
        }
    }
    controller.shutdown();
}
}  // namespace

int main(int argc, char** argv) {
    const bool dryRun = argc == 2 && std::string_view(argv[1]) == "--dry-run";
    if (argc != 1 && !dryRun) {
        std::cerr << "Usage: a2_keyboard [--dry-run]\n";
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    if (dryRun) {
        Controller controller(nullptr);
        run(controller);
        return 0;
    }
    try {
        unitree::robot::ChannelFactory::Instance()->Init(0, NetworkInterface);
        SportClient sport;
        sport.Init();
        Controller controller(&sport);
        run(controller);
    } catch (const std::exception& error) {
        std::cerr << "A2 SDK: " << error.what() << '\n';
        return 1;
    }
}
