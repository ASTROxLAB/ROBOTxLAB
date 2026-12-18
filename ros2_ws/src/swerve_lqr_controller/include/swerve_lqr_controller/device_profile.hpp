#pragma once

#include <array>
#include <cstdint>
#include <string>

namespace swerve_lqr
{

  enum class DeviceKind
  {
    Desktop = 0,
    IntelNuc = 1,
    RaspberryPi = 2,
    NvidiaJetson = 3
  };

  struct DeviceProfileSpec
  {
    DeviceKind kind{DeviceKind::Desktop};
    const char *id{"desktop"};
    const char *display_name{"Desktop Workstation (x86_64)"};
    const char *short_tag{"PC"};
    const char *urdf_compute{"generic"};
    const char *urdf_detail{"full"};
    double recommended_rate_hz{50.0};
    double prediction_horizon_s{1.6};
    int marker_stride{2};
    bool default_use_rviz{true};
    double warn_temp_c{80.0};
    double crit_temp_c{95.0};
  };

  struct HostDeviceInfo
  {
    DeviceKind detected_kind{DeviceKind::Desktop};
    std::string arch{"unknown"};
    std::string model_name{"Generic Linux Host"};
    std::string build_target{"GENERIC"};
    unsigned int cpu_cores{1};
  };

  struct HostHealthSample
  {
    double cpu_usage_pct{0.0};
    double cpu_temp_c{-1.0}; // < 0 if no thermal sysfs sensor available
    double ram_used_mb{0.0};
    double ram_total_mb{0.0};
    bool thermal_warning{false};
    bool thermal_throttled{false};
  };

  const std::array<DeviceProfileSpec, 4> &allDeviceProfiles();
  const DeviceProfileSpec &deviceProfileSpec(DeviceKind kind);
  DeviceKind parseDeviceKind(const std::string &id_or_alias);
  const char *deviceKindId(DeviceKind kind);

  /**
   * @brief Auto-detects whether the current Linux machine is an Intel NUC, Raspberry Pi,
   *        NVIDIA Jetson, or general workstation using /proc/device-tree, DMI, and CPU info.
   */
  HostDeviceInfo detectHostDevice();

  /**
   * @brief Lightweight non-blocking Linux /proc and /sys/class/thermal health reader
   *        for onboard Intel NUC, Raspberry Pi, and NVIDIA Jetson diagnostics.
   */
  class HostHealthSampler
  {
  public:
    HostHealthSampler() = default;

    HostHealthSample sample(DeviceKind active_profile = DeviceKind::Desktop);

  private:
    std::uint64_t prev_idle_{0};
    std::uint64_t prev_total_{0};
    bool has_prev_cpu_{false};
    double last_cpu_pct_{0.0};
  };

} // namespace swerve_lqr
