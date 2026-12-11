#pragma once

#include <cerrno>
#include <csignal>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

extern char** environ;

// Launchers never read the control terminal. Persistent launchers get their own session.
class InspectionChild {
public:
    InspectionChild() = default;
    InspectionChild(const InspectionChild&) = delete;
    InspectionChild& operator=(const InspectionChild&) = delete;

    ~InspectionChild() {
        if (pid_ > 0) {
            signal(SIGKILL);
            while (waitpid(pid_, nullptr, 0) < 0 && errno == EINTR) {}
        }
    }

    void start(std::string path, const std::string& backgroundLog = {}, std::string argument = {}) {
        posix_spawnattr_t attributes;
        int error = posix_spawnattr_init(&attributes);
        if (error != 0) {
            throw std::system_error(error, std::generic_category(), "posix_spawnattr_init");
        }
        posix_spawn_file_actions_t actions;
        error = posix_spawn_file_actions_init(&actions);
        if (error != 0) {
            posix_spawnattr_destroy(&attributes);
            throw std::system_error(error, std::generic_category(), "posix_spawn_file_actions_init");
        }
        const bool persistent = !backgroundLog.empty();
        error = posix_spawnattr_setflags(
            &attributes, persistent ? POSIX_SPAWN_SETSID : POSIX_SPAWN_SETPGROUP);
        if (error == 0 && !persistent) {
            error = posix_spawnattr_setpgroup(&attributes, 0);
        }
        if (error == 0) {
            error = posix_spawn_file_actions_addopen(&actions, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
        }
        if (error == 0 && persistent) {
            error = posix_spawn_file_actions_addopen(&actions, STDOUT_FILENO, "/dev/null", O_WRONLY, 0);
        }
        if (error == 0 && persistent) {
            error = posix_spawn_file_actions_addopen(
                &actions, STDERR_FILENO, backgroundLog.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
        }
        if (error == 0) {
            // In particular, keep the inspection flock from leaking into persistent SLAM.
            error = posix_spawn_file_actions_addclosefrom_np(&actions, STDERR_FILENO + 1);
        }
        if (error == 0) {
            char* arguments[] = {path.data(), argument.empty() ? nullptr : argument.data(), nullptr};
            pid_t child;
            error = posix_spawn(&child, path.c_str(), &actions, &attributes, arguments, environ);
            if (error == 0) {
                pid_ = child;
                exitCode_.reset();
            }
        }
        posix_spawn_file_actions_destroy(&actions);
        posix_spawnattr_destroy(&attributes);
        if (error != 0) {
            throw std::system_error(error, std::generic_category(), path);
        }
    }

    void release() noexcept { pid_ = -1; }

    void signal(int number) const {
        if (pid_ > 0) {
            kill(-pid_, number);
        }
    }

    std::optional<int> exitCode() {
        if (pid_ > 0) {
            int status = 0;
            const auto result = waitpid(pid_, &status, WNOHANG);
            if (result == pid_) {
                pid_ = -1;
                exitCode_ = WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
            } else if (result < 0 && errno != EINTR) {
                throw std::system_error(errno, std::generic_category(), "waitpid");
            }
        }
        return exitCode_;
    }

    bool running() {
        exitCode();
        return pid_ > 0;
    }

private:
    pid_t pid_ = -1;
    std::optional<int> exitCode_;
};
