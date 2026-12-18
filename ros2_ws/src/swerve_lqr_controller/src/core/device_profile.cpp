#include "swerve_lqr_controller/device_profile.hpp"

// ============================================================================
// Module: core/device_profile.cpp
// Purpose: Hardware platform profile definitions (Desktop, Intel NUC,
//          Raspberry Pi, NVIDIA Jetson) and Linux host auto-detection.
//          Live /proc & thermal health sampling lives in host_health.cpp.
// ============================================================================

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>

#ifndef SWERVE_BUILD_TARGET
#define SWERVE_BUILD_TARGET "GENERIC"
#endif

namespace swerve_lqr
{

  namespace
  {
    std::string toLower(std::string s)
    {
      std::transform(s.begin(), s.end(), s.begin(),
                     [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      return s;
    }

    std::string trimString(const std::string &s)
    {
      std::size_t first = 0;
      while (first < s.size() &&
             (s[first] == '\0' || std::isspace(static_cast<unsigned char>(s[first]))))
      {
        ++first;
      }
      std::size_t last = s.size();
      while (last > first &&
             (s[last - 1] == '\0' || std::isspace(static_cast<unsigned char>(s[last - 1]))))
      {
        --last;
      }
      return s.substr(first, last - first);
    }

    std::string readFirstLine(const std::filesystem::path &p)
    {
      std::ifstream ifs(p);
      if (!ifs)
      {
        return {};
      }
      std::string line;
      std::getline(ifs, line);
      return trimString(line);
    }

    std::string detectCpuArch()
    {
#if defined(__aarch64__) || defined(_M_ARM64)
      return "aarch64";
#elif defined(__arm__) || defined(_M_ARM)
      return "armv7l";
#elif defined(__x86_64__) || defined(_M_X64)
      return "x86_64";
#elif defined(__i386__) || defined(_M_IX86)
      return "x86";
#else
      return "unknown";
#endif
    }

    std::string readCpuModelName()
    {
      std::ifstream ifs("/proc/cpuinfo");
      if (!ifs)
      {
        return {};
      }
      std::string line;
      std::string fallback_hw;
      while (std::getline(ifs, line))
      {
        const auto colon = line.find(':');
        if (colon == std::string::npos)
        {
          continue;
        }
        const std::string key = trimString(line.substr(0, colon));
        const std::string val = trimString(line.substr(colon + 1));
        if ((key == "model name" || key == "Model") && !val.empty())
        {
          return val;
        }
        if (key == "Hardware" && !val.empty())
        {
          fallback_hw = val;
        }
      }
      return fallback_hw;
    }
  } // namespace

  const std::array<DeviceProfileSpec, 4> &allDeviceProfiles()
  {
    static const std::array<DeviceProfileSpec, 4> kProfiles = {{
        DeviceProfileSpec{
            DeviceKind::Desktop, "desktop", "Desktop Workstation (x86_64)", "PC",
            "generic", "full", 50.0, 1.6, 2, true, 82.0, 95.0},
        DeviceProfileSpec{
            DeviceKind::IntelNuc, "intel_nuc", "Intel NUC Mini-PC (x86_64 AVX2)", "NUC",
            "nuc", "full", 100.0, 2.0, 2, false, 82.0, 96.0},
        DeviceProfileSpec{
            DeviceKind::RaspberryPi, "raspberry_pi", "Raspberry Pi 4 / 5 (ARM64 NEON)", "RPi",
            "rpi", "lite", 50.0, 1.0, 4, false, 72.0, 82.0},
        DeviceProfileSpec{
            DeviceKind::NvidiaJetson, "jetson", "NVIDIA Jetson Orin / Xavier (ARM64)", "JETSON",
            "jetson", "full", 50.0, 1.6, 2, false, 78.0, 90.0},
    }};
    return kProfiles;
  }

  const DeviceProfileSpec &deviceProfileSpec(DeviceKind kind)
  {
    const auto &all = allDeviceProfiles();
    for (const auto &spec : all)
    {
      if (spec.kind == kind)
      {
        return spec;
      }
    }
    return all[0];
  }

  DeviceKind parseDeviceKind(const std::string &id_or_alias)
  {
    const std::string key = toLower(trimString(id_or_alias));
    if (key == "auto")
    {
      return detectHostDevice().detected_kind;
    }
    if (key == "intel_nuc" || key == "nuc" || key == "intel")
    {
      return DeviceKind::IntelNuc;
    }
    if (key == "raspberry_pi" || key == "rpi" || key == "pi" || key == "raspi" ||
        key == "raspberrypi")
    {
      return DeviceKind::RaspberryPi;
    }
    if (key == "jetson" || key == "nvidia_jetson" || key == "orin" || key == "xavier")
    {
      return DeviceKind::NvidiaJetson;
    }
    return DeviceKind::Desktop;
  }

  const char *deviceKindId(DeviceKind kind)
  {
    return deviceProfileSpec(kind).id;
  }

  HostDeviceInfo detectHostDevice()
  {
    HostDeviceInfo info;
    info.arch = detectCpuArch();
    info.build_target = SWERVE_BUILD_TARGET;
    info.cpu_cores = std::max(1u, std::thread::hardware_concurrency());

    const std::string dt_model = readFirstLine("/proc/device-tree/model");
    const std::string dmi_prod = readFirstLine("/sys/devices/virtual/dmi/id/product_name");
    const std::string dmi_board = readFirstLine("/sys/devices/virtual/dmi/id/board_name");
    const std::string dmi_vendor = readFirstLine("/sys/devices/virtual/dmi/id/sys_vendor");
    const std::string cpu_model = readCpuModelName();

    const std::string dt_lower = toLower(dt_model);
    const std::string dmi_combined = toLower(dmi_prod + " " + dmi_board + " " + dmi_vendor);

    if (dt_lower.find("raspberry pi") != std::string::npos)
    {
      info.detected_kind = DeviceKind::RaspberryPi;
      info.model_name = dt_model;
      return info;
    }

    if (dt_lower.find("jetson") != std::string::npos ||
        dt_lower.find("orin") != std::string::npos ||
        dt_lower.find("xavier") != std::string::npos ||
        dt_lower.find("nvidia") != std::string::npos ||
        std::filesystem::exists("/etc/nv_tegra_release"))
    {
      info.detected_kind = DeviceKind::NvidiaJetson;
      info.model_name = !dt_model.empty() ? dt_model : "NVIDIA Jetson (Tegra)";
      return info;
    }

    if (dmi_combined.find("nuc") != std::string::npos)
    {
      info.detected_kind = DeviceKind::IntelNuc;
      info.model_name = !dmi_prod.empty() ? dmi_prod : (!cpu_model.empty() ? cpu_model : "Intel NUC");
      return info;
    }

    info.detected_kind = DeviceKind::Desktop;
    if (!dt_model.empty()) info.model_name = dt_model;
    else if (!cpu_model.empty()) info.model_name = cpu_model;
    else if (!dmi_prod.empty()) info.model_name = dmi_prod;
    return info;
  }

} // namespace swerve_lqr
