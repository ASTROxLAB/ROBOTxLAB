#pragma once

// ============================================================================
// Module: web_json.hpp
// Purpose: Minimal, zero-dependency JSON parser and locale-safe JSON
//          formatting utilities used by the standalone ROS 2 web server.
// ============================================================================

#include <map>
#include <string>

namespace swerve_lqr_web
{

  struct JsonVal
  {
    enum class Type
    {
      Null,
      Bool,
      Number,
      String
    };

    Type type{Type::Null};
    bool bool_v{false};
    double num_v{0.0};
    std::string str_v;

    std::string asString(const std::string &fallback = {}) const
    {
      return (type == Type::String) ? str_v : fallback;
    }
    double asDouble(double fallback = 0.0) const
    {
      return (type == Type::Number) ? num_v : fallback;
    }
    int asInt(int fallback = 0) const;
    bool asBool(bool fallback = false) const
    {
      return (type == Type::Bool) ? bool_v : fallback;
    }
  };

  using FlatJson = std::map<std::string, JsonVal>;

  // Parses a flat {"key": value, ...} JSON request body into a key-value map.
  bool parseFlatJsonObject(const std::string &src, FlatJson &out, std::string &err);

  // Escapes special characters so arbitrary strings are safe inside JSON quotes.
  std::string jsonEscape(const std::string &s);

  // Formats finite floating-point numbers using classic '.' decimal locale.
  std::string jsonNum(double v, int precision = 4);

} // namespace swerve_lqr_web
