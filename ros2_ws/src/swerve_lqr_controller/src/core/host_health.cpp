#include "swerve_lqr_controller/device_profile.hpp"

// ============================================================================
// Module: core/host_health.cpp
// Purpose: Non-blocking Linux /proc/stat, /proc/meminfo, and /sys/class/thermal
//          sampler for live onboard CPU load, RAM, and SoC thermal monitoring.
// ============================================================================

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace swerve_lqr
{

  HostHealthSample HostHealthSampler::sample(DeviceKind active_profile)
  {
    HostHealthSample out;

    // 1. Aggregate CPU usage from /proc/stat
    {
      std::ifstream stat_fs("/proc/stat");
      std::string tag;
      std::uint64_t user = 0, nice = 0, sys = 0, idle = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
      if (stat_fs >> tag >> user >> nice >> sys >> idle >> iowait >> irq >> softirq >> steal &&
          tag == "cpu")
      {
        const std::uint64_t idle_all = idle + iowait;
        const std::uint64_t total = user + nice + sys + idle_all + irq + softirq + steal;
        if (has_prev_cpu_ && total > prev_total_)
        {
          const double d_total = static_cast<double>(total - prev_total_);
          const double d_idle = static_cast<double>(idle_all - prev_idle_);
          last_cpu_pct_ = std::clamp(100.0 * (1.0 - d_idle / d_total), 0.0, 100.0);
        }
        prev_idle_ = idle_all;
        prev_total_ = total;
        has_prev_cpu_ = true;
      }
      out.cpu_usage_pct = last_cpu_pct_;
    }

    // 2. Memory usage from /proc/meminfo
    {
      std::ifstream mem_fs("/proc/meminfo");
      std::string line;
      double total_kb = 0.0;
      double avail_kb = 0.0;
      int found = 0;
      while (found < 2 && std::getline(mem_fs, line))
      {
        std::istringstream iss(line);
        std::string key;
        double val = 0.0;
        if (iss >> key >> val)
        {
          if (key == "MemTotal:")
          {
            total_kb = val;
            ++found;
          }
          else if (key == "MemAvailable:")
          {
            avail_kb = val;
            ++found;
          }
        }
      }
      if (total_kb > 0.0)
      {
        out.ram_total_mb = total_kb / 1024.0;
        out.ram_used_mb = std::max(0.0, (total_kb - avail_kb) / 1024.0);
      }
    }

    // 3. Peak CPU / SoC temperature across /sys/class/thermal/thermal_zone*
    {
      double max_c = -1.0;
      std::error_code ec;
      const std::filesystem::path thermal_root("/sys/class/thermal");
      if (std::filesystem::exists(thermal_root, ec))
      {
        for (const auto &entry : std::filesystem::directory_iterator(thermal_root, ec))
        {
          const std::string fname = entry.path().filename().string();
          if (fname.rfind("thermal_zone", 0) != 0)
          {
            continue;
          }
          std::ifstream tfs(entry.path() / "temp");
          long raw_milli = 0;
          if (tfs >> raw_milli && raw_milli > 0)
          {
            const double deg_c =
                (raw_milli > 1000) ? (static_cast<double>(raw_milli) / 1000.0)
                                   : static_cast<double>(raw_milli);
            if (deg_c > 5.0 && deg_c < 135.0)
            {
              max_c = std::max(max_c, deg_c);
            }
          }
        }
      }
      out.cpu_temp_c = max_c;
    }

    const auto &spec = deviceProfileSpec(active_profile);
    if (out.cpu_temp_c > 0.0)
    {
      out.thermal_warning = (out.cpu_temp_c >= spec.warn_temp_c);
      out.thermal_throttled = (out.cpu_temp_c >= spec.crit_temp_c);
    }

    // Raspberry Pi firmware undervoltage & thermal throttle bitmask if present
    {
      std::ifstream rpi_thr("/sys/devices/platform/soc/soc:firmware/get_throttled");
      unsigned int mask = 0;
      if (rpi_thr >> std::hex >> mask)
      {
        if ((mask & 0x7u) != 0u)
        {
          out.thermal_throttled = true;
        }
      }
    }

    return out;
  }

} // namespace swerve_lqr
