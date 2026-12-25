#include "contact_sensor/core.hpp"

#include "mors_msgs/contact_sensor_msg.hpp"

#include <lcm/lcm-cpp.hpp>
#include <yaml-cpp/yaml.h>

#include <asm/termbits.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>

namespace
{

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr unsigned int kBaudRate = 250000;
constexpr auto kReconnectPeriod = 1s;
constexpr auto kStatsPeriod = 10s;
constexpr std::size_t kReadBufferSize = 4096;

volatile std::sig_atomic_t stop_requested = 0;

void HandleSignal(int)
{
    stop_requested = 1;
}

std::string GetRequiredEnv(const char* name)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
    {
        throw std::runtime_error(std::string(name) + " must be set");
    }
    return value;
}

std::string LoadContactChannel(const std::filesystem::path& path)
{
    const YAML::Node channels = YAML::LoadFile(path.string());
    const YAML::Node contact_channel = channels["contact_state"];
    if (!contact_channel || !contact_channel.IsScalar())
    {
        throw std::runtime_error(
            "missing scalar 'contact_state' in " + path.string());
    }

    const std::string channel = contact_channel.as<std::string>();
    if (channel.empty())
    {
        throw std::runtime_error(
            "'contact_state' must not be empty in " + path.string());
    }
    return channel;
}

class SerialPort
{
public:
    SerialPort() = default;

    ~SerialPort()
    {
        Close();
    }

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    void Open(const std::string& path)
    {
        Close();

        const int fd = ::open(
            path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0)
        {
            throw std::system_error(
                errno, std::generic_category(), "unable to open " + path);
        }

        try
        {
            Configure(fd, path);
        }
        catch (...)
        {
            ::close(fd);
            throw;
        }

        fd_ = fd;
    }

    void Close() noexcept
    {
        if (fd_ >= 0)
        {
            ::close(fd_);
            fd_ = -1;
        }
    }

    [[nodiscard]] bool IsOpen() const noexcept
    {
        return fd_ >= 0;
    }

    [[nodiscard]] int Get() const noexcept
    {
        return fd_;
    }

private:
    static void Configure(int fd, const std::string& path)
    {
        termios2 settings{};
        if (::ioctl(fd, TCGETS2, &settings) < 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "TCGETS2 failed for " + path);
        }

        // Raw 8N1, no software or hardware flow control. BOTHER is required
        // because glibc does not expose a standard B250000 baud constant.
        settings.c_iflag = 0;
        settings.c_oflag = 0;
        settings.c_lflag = 0;
        settings.c_cflag = BOTHER | CS8 | CREAD | CLOCAL;
        // O_NONBLOCK prevents this from blocking. VMIN=1 ensures that a
        // fully drained TTY reports EAGAIN instead of a zero-length read.
        settings.c_cc[VMIN] = 1;
        settings.c_cc[VTIME] = 0;
        settings.c_ispeed = kBaudRate;
        settings.c_ospeed = kBaudRate;

        if (::ioctl(fd, TCSETS2, &settings) < 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "TCSETS2 failed for " + path);
        }
    }

    int fd_ = -1;
};

mors_msgs::contact_sensor_msg MakeMessage(
    const contact_sensor::ScaledRawData& raw_data,
    const contact_sensor::ContactStates& contact_states,
    const contact_sensor::ChannelReadiness& readiness)
{
    mors_msgs::contact_sensor_msg message{};
    for (std::size_t index = 0; index < contact_sensor::kLegCount; ++index)
    {
        message.raw_data[index] = raw_data[index];
        message.contact_states[index] = contact_states[index] ? 1 : 0;
        message.readiness[index] = readiness[index] ? 1 : 0;
    }
    return message;
}

mors_msgs::contact_sensor_msg MakeFallbackMessage()
{
    contact_sensor::ScaledRawData invalid;
    invalid.fill(contact_sensor::kInvalidMeasurement);
    return MakeMessage(
        invalid, contact_sensor::ContactStates{},
        contact_sensor::ChannelReadiness{});
}

void Publish(
    lcm::LCM& publisher,
    const std::string& channel,
    const mors_msgs::contact_sensor_msg& message)
{
    if (publisher.publish(channel, &message) < 0)
    {
        throw std::runtime_error("failed to publish LCM message on " + channel);
    }
}

int PollTimeout(
    Clock::time_point now,
    Clock::time_point fallback_deadline,
    bool port_is_open,
    Clock::time_point reconnect_deadline)
{
    Clock::time_point deadline = fallback_deadline;
    if (!port_is_open)
    {
        deadline = std::min(deadline, reconnect_deadline);
    }

    if (deadline <= now)
    {
        return 0;
    }

    const auto timeout =
        std::chrono::ceil<std::chrono::milliseconds>(deadline - now);
    return static_cast<int>(std::min<std::int64_t>(
        timeout.count(), std::numeric_limits<int>::max()));
}

long long ToMilliseconds(Clock::duration duration)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(duration)
        .count();
}

// Reports the link state that is invisible at the OS level: an open port
// that delivers no bytes, or bytes that never form a valid frame.
class LinkDiagnostics
{
public:
    LinkDiagnostics(
        const contact_sensor::FrameAccumulator& accumulator,
        Clock::time_point now)
        : accumulator_(accumulator), last_frame_(now), stats_start_(now)
    {
    }

    void OnBytes(std::size_t count) noexcept
    {
        bytes_since_frame_ += count;
        stats_bytes_ += count;
    }

    void OnFrame(Clock::time_point now)
    {
        if (silent_)
        {
            // std::cerr << "[ContactSensor]: frames resumed after "
            //           << ToMilliseconds(now - last_frame_) << " ms\n";
            silent_ = false;
        }
        last_frame_ = now;
        bytes_since_frame_ = 0;
        rejected_at_last_frame_ = accumulator_.rejected_candidates();
        ++stats_frames_;
    }

    void OnFallback(Clock::time_point now)
    {
        if (silent_)
        {
            return;
        }
        silent_ = true;
        // std::cerr << "[ContactSensor]: no valid frames for "
        //           << ToMilliseconds(now - last_frame_) << " ms ("
        //           << bytes_since_frame_ << " bytes received, "
        //           << accumulator_.rejected_candidates() -
        //                  rejected_at_last_frame_
        //           << " frames rejected); publishing invalid channels\n";
    }

    void ReportStats(Clock::time_point now)
    {
        const auto elapsed = now - stats_start_;
        if (elapsed < kStatsPeriod)
        {
            return;
        }

        const double seconds = std::chrono::duration<double>(elapsed).count();
        const std::size_t rejected = accumulator_.rejected_candidates();
        // std::cout << "[ContactSensor]: link: "
        //           << static_cast<double>(stats_frames_) / seconds
        //           << " frames/s, "
        //           << static_cast<double>(stats_bytes_) / seconds << " B/s, "
        //           << rejected - stats_rejected_ << " frames rejected\n";

        stats_start_ = now;
        stats_frames_ = 0;
        stats_bytes_ = 0;
        stats_rejected_ = rejected;
    }

private:
    const contact_sensor::FrameAccumulator& accumulator_;
    bool silent_ = true;
    Clock::time_point last_frame_;
    std::size_t bytes_since_frame_ = 0;
    std::size_t rejected_at_last_frame_ = 0;
    Clock::time_point stats_start_;
    std::size_t stats_frames_ = 0;
    std::size_t stats_bytes_ = 0;
    std::size_t stats_rejected_ = 0;
};

// Transport availability and calibration readiness are separate diagnostics.
class ChannelDiagnostics
{
public:
    void OnFrame(const contact_sensor::ChannelReadiness& available,
                 const contact_sensor::ZeroOffsetCalibrator& calibrator)
    {
        constexpr std::array<const char*, 4> names{"R1", "L1", "R2", "L2"};
        for (std::size_t leg = 0; leg < contact_sensor::kLegCount; ++leg)
        {
            if (!known_[leg] || available_[leg] != available[leg])
            {
                std::cout << "[ContactSensor]: " << names[leg]
                          << (available[leg] ? " data available"
                                             : " data unavailable")
                          << '\n';
            }
            if (!calibrated_[leg] && calibrator.IsCalibrated(leg))
            {
                std::cout << "[ContactSensor]: " << names[leg]
                          << " calibration complete; offset: "
                          << calibrator.offset()[leg] << '\n';
            }
            known_[leg] = true;
            available_[leg] = available[leg];
            calibrated_[leg] = calibrator.IsCalibrated(leg);
        }
    }

private:
    contact_sensor::ContactStates known_{};
    contact_sensor::ContactStates available_{};
    contact_sensor::ContactStates calibrated_{};
};

void InstallSignalHandlers()
{
    struct sigaction action
    {
    };
    action.sa_handler = HandleSignal;
    ::sigemptyset(&action.sa_mask);
    action.sa_flags = 0;

    if (::sigaction(SIGINT, &action, nullptr) < 0 ||
        ::sigaction(SIGTERM, &action, nullptr) < 0)
    {
        const int error_number = errno;
        throw std::system_error(
            error_number,
            std::generic_category(),
            "unable to install signal handlers");
    }
}

int Run()
{
    const std::filesystem::path config_directory = GetRequiredEnv("CONFIGPATH");
    const std::string lcm_url = GetRequiredEnv("LCM_LOCOMOTION_URL");
    const std::string contact_channel =
        LoadContactChannel(config_directory / "channels.yaml");
    const contact_sensor::Config config =
        contact_sensor::LoadConfig(config_directory / "sensors.yaml");

    lcm::LCM publisher(lcm_url);
    if (!publisher.good())
    {
        throw std::runtime_error("unable to initialize LCM at " + lcm_url);
    }

    InstallSignalHandlers();

    std::cout << "[ContactSensor]: control LCM URL: " << lcm_url << '\n'
              << "[ContactSensor]: channel: " << contact_channel << '\n'
              << "[ContactSensor]: serial port: " << config.serial_port << '\n'
              << "[ContactSensor]: raw data divisor: "
              << config.raw_data_divisor << '\n'
              << "[ContactSensor]: calibration samples: "
              << config.calibration_samples << '\n'
              << "[ContactSensor]: starting\n";

    SerialPort serial_port;
    contact_sensor::FrameAccumulator frame_accumulator;
    contact_sensor::ZeroOffsetCalibrator calibrator(
        config.calibration_samples);
    contact_sensor::FallbackScheduler fallback_scheduler(Clock::now());
    LinkDiagnostics diagnostics(frame_accumulator, Clock::now());
    ChannelDiagnostics channel_diagnostics;
    bool serial_error_reported = false;
    Clock::time_point next_reconnect = Clock::now();
    const mors_msgs::contact_sensor_msg fallback_message = MakeFallbackMessage();
    contact_sensor::ContactStates contacts{};

    while (stop_requested == 0)
    {
        auto now = Clock::now();
        if (!serial_port.IsOpen() && now >= next_reconnect)
        {
            try
            {
                serial_port.Open(config.serial_port);
                frame_accumulator.Reset();
                serial_error_reported = false;
                std::cout << "[ContactSensor]: serial port opened\n";
            }
            catch (const std::exception& error)
            {
                if (!serial_error_reported)
                {
                    std::cerr << "[ContactSensor]: " << error.what()
                              << "; retrying every " << kReconnectPeriod.count()
                              << " s\n";
                    serial_error_reported = true;
                }
                fallback_scheduler.OnIoError(now);
                next_reconnect = now + kReconnectPeriod;
            }
        }

        const int timeout_ms = PollTimeout(
            now,
            fallback_scheduler.NextDeadline(),
            serial_port.IsOpen(),
            next_reconnect);

        pollfd descriptor{};
        descriptor.fd = serial_port.Get();
        descriptor.events = POLLIN;

        const int poll_result = ::poll(
            serial_port.IsOpen() ? &descriptor : nullptr,
            serial_port.IsOpen() ? 1 : 0,
            timeout_ms);

        bool io_error = false;
        if (poll_result < 0)
        {
            if (errno != EINTR)
            {
                const int error_number = errno;
                std::cerr << "[ContactSensor]: poll failed: "
                          << std::strerror(error_number) << '\n';
                io_error = true;
            }
        }
        else if (poll_result > 0)
        {
            if ((descriptor.revents & POLLIN) != 0)
            {
                std::array<std::uint8_t, kReadBufferSize> read_buffer{};
                while (stop_requested == 0)
                {
                    const ssize_t bytes_read = ::read(
                        serial_port.Get(), read_buffer.data(), read_buffer.size());

                    if (bytes_read > 0)
                    {
                        diagnostics.OnBytes(
                            static_cast<std::size_t>(bytes_read));
                        const auto frames = frame_accumulator.Append(std::span(
                            read_buffer.data(),
                            static_cast<std::size_t>(bytes_read)));

                        for (const contact_sensor::DecodedFrame& frame : frames)
                        {
                            const auto frame_time = Clock::now();
                            if (fallback_scheduler.IsDue(frame_time))
                            {
                                contacts = {};
                                calibrator.ResetIncomplete();
                            }
                            fallback_scheduler.OnFrame(frame_time);
                            diagnostics.OnFrame(frame_time);
                            const auto corrected_data = calibrator.Process(
                                frame.raw_data, frame.readiness,
                                config.raw_data_divisor);
                            channel_diagnostics.OnFrame(
                                frame.readiness, calibrator);
                            const auto absolute_data =
                                contact_sensor::AbsoluteRawData(corrected_data);
                            contacts = contact_sensor::DetectContacts(
                                absolute_data, config.thresholds, config.release_thresholds, contacts);
                            Publish(
                                publisher,
                                contact_channel,
                                MakeMessage(
                                    absolute_data, contacts,
                                    corrected_data.valid));
                        }
                        continue;
                    }

                    if (bytes_read == 0)
                    {
                        std::cerr
                            << "[ContactSensor]: serial connection closed\n";
                        io_error = true;
                        break;
                    }

                    if (errno == EINTR)
                    {
                        continue;
                    }
                    if (errno == EAGAIN || errno == EWOULDBLOCK)
                    {
                        break;
                    }

                    const int error_number = errno;
                    std::cerr << "[ContactSensor]: read failed: "
                              << std::strerror(error_number) << '\n';
                    io_error = true;
                    break;
                }
            }

            if (!io_error &&
                (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
            {
                std::cerr << "[ContactSensor]: serial connection lost\n";
                io_error = true;
            }
        }

        now = Clock::now();
        if (io_error)
        {
            serial_port.Close();
            frame_accumulator.Reset();
            calibrator.ResetIncomplete();
            fallback_scheduler.OnIoError(now);
            next_reconnect = now + kReconnectPeriod;
        }

        if (stop_requested != 0)
        {
            break;
        }

        if (fallback_scheduler.IsDue(now))
        {
            diagnostics.OnFallback(now);
            contacts = {};
            calibrator.ResetIncomplete();
            channel_diagnostics.OnFrame(
                contact_sensor::ChannelReadiness{}, calibrator);
            Publish(publisher, contact_channel, fallback_message);
            fallback_scheduler.MarkPublished(now);
        }

        diagnostics.ReportStats(now);
    }

    std::cout << "[ContactSensor]: stopped\n";
    return EXIT_SUCCESS;
}

} // namespace

int main()
{
    try
    {
        return Run();
    }
    catch (const std::exception& error)
    {
        std::cerr << "[ContactSensor]: fatal error: " << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
