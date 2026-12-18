#include "web_json.hpp"

// ============================================================================
// Module: web_json.cpp
// Purpose: Implementation of locale-safe JSON string/number helpers and
//          lightweight flat-object JSON request parsing.
// ============================================================================

#include <cctype>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <locale>
#include <sstream>
#include <utility>

namespace swerve_lqr_web
{

  int JsonVal::asInt(int fallback) const
  {
    return (type == Type::Number) ? static_cast<int>(std::llround(num_v)) : fallback;
  }

  std::string jsonEscape(const std::string &s)
  {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s)
    {
      switch (c)
      {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (c < 0x20)
        {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
          out += buf;
        }
        else
        {
          out.push_back(static_cast<char>(c));
        }
        break;
      }
    }
    return out;
  }

  std::string jsonNum(double v, int precision)
  {
    if (!std::isfinite(v))
    {
      return "0.0";
    }
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
    oss << std::fixed << std::setprecision(precision) << v;
    return oss.str();
  }

  namespace
  {
    void skipWs(const std::string &s, std::size_t &i)
    {
      while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i])))
      {
        ++i;
      }
    }

    bool parseJsonString(const std::string &s, std::size_t &i, std::string &out)
    {
      if (i >= s.size() || s[i] != '"')
      {
        return false;
      }
      ++i;
      out.clear();
      while (i < s.size())
      {
        const char c = s[i++];
        if (c == '"')
        {
          return true;
        }
        if (c == '\\')
        {
          if (i >= s.size())
          {
            return false;
          }
          const char esc = s[i++];
          switch (esc)
          {
          case '"':
          case '\\':
          case '/':
            out.push_back(esc);
            break;
          case 'b':
            out.push_back('\b');
            break;
          case 'f':
            out.push_back('\f');
            break;
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          case 'u':
            if (i + 4 > s.size())
            {
              return false;
            }
            i += 4;
            out.push_back('?');
            break;
          default:
            out.push_back(esc);
            break;
          }
        }
        else
        {
          out.push_back(c);
        }
      }
      return false;
    }

    bool parseJsonValue(const std::string &s, std::size_t &i, JsonVal &val)
    {
      skipWs(s, i);
      if (i >= s.size())
      {
        return false;
      }
      if (s[i] == '"')
      {
        val.type = JsonVal::Type::String;
        return parseJsonString(s, i, val.str_v);
      }
      if (s.compare(i, 4, "true") == 0)
      {
        val.type = JsonVal::Type::Bool;
        val.bool_v = true;
        i += 4;
        return true;
      }
      if (s.compare(i, 5, "false") == 0)
      {
        val.type = JsonVal::Type::Bool;
        val.bool_v = false;
        i += 5;
        return true;
      }
      if (s.compare(i, 4, "null") == 0)
      {
        val.type = JsonVal::Type::Null;
        i += 4;
        return true;
      }

      const std::size_t start = i;
      if (s[i] == '-' || s[i] == '+')
      {
        ++i;
      }
      bool has_digit = false;
      while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i])))
      {
        ++i;
        has_digit = true;
      }
      if (i < s.size() && s[i] == '.')
      {
        ++i;
        while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i])))
        {
          ++i;
          has_digit = true;
        }
      }
      if (i < s.size() && (s[i] == 'e' || s[i] == 'E'))
      {
        ++i;
        if (i < s.size() && (s[i] == '+' || s[i] == '-'))
        {
          ++i;
        }
        while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i])))
        {
          ++i;
        }
      }
      if (!has_digit)
      {
        return false;
      }

      std::istringstream iss(s.substr(start, i - start));
      iss.imbue(std::locale::classic());
      double num = 0.0;
      if (!(iss >> num) || !std::isfinite(num))
      {
        return false;
      }
      val.type = JsonVal::Type::Number;
      val.num_v = num;
      return true;
    }
  } // namespace

  bool parseFlatJsonObject(const std::string &src, FlatJson &out, std::string &err)
  {
    out.clear();
    std::size_t i = 0;
    skipWs(src, i);
    if (i >= src.size() || src[i] != '{')
    {
      err = "Expected '{' at start of JSON object";
      return false;
    }
    ++i;
    skipWs(src, i);
    if (i < src.size() && src[i] == '}')
    {
      ++i;
      return true;
    }

    while (i < src.size())
    {
      skipWs(src, i);
      std::string key;
      if (!parseJsonString(src, i, key))
      {
        err = "Expected string key in JSON object";
        return false;
      }
      skipWs(src, i);
      if (i >= src.size() || src[i] != ':')
      {
        err = "Expected ':' after key '" + key + "'";
        return false;
      }
      ++i;
      JsonVal val;
      if (!parseJsonValue(src, i, val))
      {
        err = "Invalid JSON value for key '" + key + "'";
        return false;
      }
      out[key] = std::move(val);
      skipWs(src, i);
      if (i < src.size() && src[i] == ',')
      {
        ++i;
        continue;
      }
      if (i < src.size() && src[i] == '}')
      {
        ++i;
        return true;
      }
      err = "Expected ',' or '}' in JSON object";
      return false;
    }
    err = "Unexpected end of JSON object";
    return false;
  }

} // namespace swerve_lqr_web
