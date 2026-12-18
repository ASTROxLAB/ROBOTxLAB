#include "swerve_lqr_controller/track_preset.hpp"


namespace swerve_lqr
{

  PresetTrack presetTrack(const std::string &preset_name)
  {
    if (preset_name == "corner90")
    {
      return PresetTrack{
          {{-6.2, -2.6}, {-2.2, -2.6}, {1.2, -2.5}, {2.4, -1.4}, {2.5, 0.6}, {2.5, 3.1}},
          false};
    }
    if (preset_name == "slalom")
    {
      return PresetTrack{
          {{-7.0, 0.0}, {-4.2, 2.2}, {-1.4, -2.2}, {1.4, 2.2}, {4.2, -2.2}, {7.0, 0.0}},
          false};
    }
    if (preset_name == "sprint")
    {
      return PresetTrack{
          {{-6.8, 0.0}, {-2.2, 0.0}, {2.2, 0.0}, {6.8, 0.0}},
          false};
    }
    if (preset_name == "circuit")
    {
      return PresetTrack{
          {{-5.6, -2.4}, {0.0, -2.8}, {5.8, -2.2}, {6.2, 0.6},
           {3.2, 2.6}, {0.4, 1.0}, {-2.6, 2.6}, {-6.0, 1.2}},
          true};
    }
    if (preset_name == "figure8")
    {
      return PresetTrack{
          {{0.0, 0.0}, {2.8, 2.4}, {6.0, 1.8}, {6.0, -1.8}, {2.8, -2.4},
           {0.0, 0.0}, {-2.8, 2.4}, {-6.0, 1.8}, {-6.0, -1.8}, {-2.8, -2.4}},
          true};
    }
    // Default: scurve
    return PresetTrack{
        {{-6.8, -2.0}, {-3.8, -2.0}, {-1.4, 1.8}, {1.4, 1.8}, {3.8, -1.8}, {6.8, -1.8}},
        false};
  }

} // namespace swerve_lqr
