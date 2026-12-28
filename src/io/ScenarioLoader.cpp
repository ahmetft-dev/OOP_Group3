#include "io/ScenarioLoader.h"
#include "io/ScenarioValidator.h"

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <variant>

namespace
{

    struct JsonValue;
    using JsonArray = std::vector<JsonValue>;
    using JsonObject = std::map<std::string, JsonValue>;

    struct JsonValue
    {
        std::variant<std::nullptr_t, bool, double, std::string, JsonArray, JsonObject> data;

        bool isNull() const { return std::holds_alternative<std::nullptr_t>(data); }
        bool isNumber() const { return std::holds_alternative<double>(data); }
        bool isString() const { return std::holds_alternative<std::string>(data); }
        bool isArray() const { return std::holds_alternative<JsonArray>(data); }
        bool isObject() const { return std::holds_alternative<JsonObject>(data); }

        double asNumber() const { return std::get<double>(data); }
        const std::string &asString() const { return std::get<std::string>(data); }
        const JsonArray &asArray() const { return std::get<JsonArray>(data); }
        const JsonObject &asObject() const { return std::get<JsonObject>(data); }
    };

    class JsonParser
    {
    public:
        explicit JsonParser(const std::string &text) : text_(text) {}

        bool parse(JsonValue &out, std::string &error)
        {
            skipWhitespace();
            if (!parseValue(out, error))
            {
                return false;
            }
            skipWhitespace();
            if (pos_ != text_.size())
            {
                error = "Unexpected trailing characters at position " + std::to_string(pos_);
                return false;
            }
            return true;
        }

    private:
        const std::string &text_;
        std::size_t pos_ = 0;

        void skipWhitespace()
        {
            while (pos_ < text_.size() &&
                   std::isspace(static_cast<unsigned char>(text_[pos_])))
            {
                ++pos_;
            }
        }

        bool consume(char expected)
        {
            if (pos_ < text_.size() && text_[pos_] == expected)
            {
                ++pos_;
                return true;
            }
            return false;
        }

        bool parseValue(JsonValue &out, std::string &error)
        {
            skipWhitespace();
            if (pos_ >= text_.size())
            {
                error = "Unexpected end of JSON input";
                return false;
            }

            const char c = text_[pos_];
            if (c == '{')
                return parseObject(out, error);
            if (c == '[')
                return parseArray(out, error);
            if (c == '"')
            {
                std::string s;
                if (!parseString(s, error))
                    return false;
                out.data = std::move(s);
                return true;
            }
            if (c == 't')
                return parseLiteral("true", true, out, error);
            if (c == 'f')
                return parseLiteral("false", false, out, error);
            if (c == 'n')
                return parseNull(out, error);
            if (c == '-' || std::isdigit(static_cast<unsigned char>(c)))
            {
                return parseNumber(out, error);
            }

            error = "Unexpected character '" + std::string(1, c) +
                    "' at position " + std::to_string(pos_);
            return false;
        }

        bool parseLiteral(const char *literal, bool value, JsonValue &out, std::string &error)
        {
            const std::size_t len = std::char_traits<char>::length(literal);
            if (text_.compare(pos_, len, literal) == 0)
            {
                pos_ += len;
                out.data = value;
                return true;
            }
            error = "Invalid literal at position " + std::to_string(pos_);
            return false;
        }

        bool parseNull(JsonValue &out, std::string &error)
        {
            if (text_.compare(pos_, 4, "null") == 0)
            {
                pos_ += 4;
                out.data = nullptr;
                return true;
            }
            error = "Invalid null literal at position " + std::to_string(pos_);
            return false;
        }

        bool parseHex4(unsigned int &value)
        {
            if (pos_ + 4 > text_.size()) return false;
            unsigned int v = 0;
            for (int i = 0; i < 4; ++i)
            {
                const char h = text_[pos_++];
                v <<= 4;
                if (h >= '0' && h <= '9') v |= static_cast<unsigned int>(h - '0');
                else if (h >= 'a' && h <= 'f') v |= static_cast<unsigned int>(h - 'a' + 10);
                else if (h >= 'A' && h <= 'F') v |= static_cast<unsigned int>(h - 'A' + 10);
                else return false;
            }
            value = v;
            return true;
        }

        static void appendUtf8(std::string &out, unsigned int cp)
        {
            if (cp <= 0x7Fu) {
                out.push_back(static_cast<char>(cp));
            } else if (cp <= 0x7FFu) {
                out.push_back(static_cast<char>(0xC0u | (cp >> 6)));
                out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
            } else if (cp <= 0xFFFFu) {
                out.push_back(static_cast<char>(0xE0u | (cp >> 12)));
                out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
                out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
            } else {
                out.push_back(static_cast<char>(0xF0u | (cp >> 18)));
                out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
                out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
                out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
            }
        }

        bool parseString(std::string &out, std::string &error)
        {
            if (!consume('"'))
            {
                error = "Expected '\"' at position " + std::to_string(pos_);
                return false;
            }
            out.clear();
            while (pos_ < text_.size())
            {
                const char c = text_[pos_++];
                if (c == '"') return true;
                if (static_cast<unsigned char>(c) < 0x20u)
                {
                    error = "Unescaped control character in string at position " + std::to_string(pos_ - 1);
                    return false;
                }
                if (c == '\\')
                {
                    if (pos_ >= text_.size())
                    {
                        error = "Unterminated escape sequence in string";
                        return false;
                    }
                    const char esc = text_[pos_++];
                    switch (esc)
                    {
                    case '"':  out.push_back('"');  break;
                    case '\\': out.push_back('\\'); break;
                    case '/':  out.push_back('/');  break;
                    case 'b':  out.push_back('\b'); break;
                    case 'f':  out.push_back('\f'); break;
                    case 'n':  out.push_back('\n'); break;
                    case 'r':  out.push_back('\r'); break;
                    case 't':  out.push_back('\t'); break;
                    case 'u':
                    {
                        unsigned int u1 = 0;
                        if (!parseHex4(u1)) { error = "Invalid \\u escape sequence"; return false; }
                        if (u1 >= 0xDC00u && u1 <= 0xDFFFu) { error = "Unexpected low surrogate in \\u escape"; return false; }
                        unsigned int cp = u1;
                        if (u1 >= 0xD800u && u1 <= 0xDBFFu)
                        {
                            if (pos_ + 2 > text_.size() || text_[pos_] != '\\' || text_[pos_ + 1] != 'u')
                            {
                                error = "Missing low surrogate after high surrogate";
                                return false;
                            }
                            pos_ += 2;
                            unsigned int u2 = 0;
                            if (!parseHex4(u2) || u2 < 0xDC00u || u2 > 0xDFFFu)
                            {
                                error = "Invalid low surrogate in \\u escape";
                                return false;
                            }
                            cp = 0x10000u + (((u1 - 0xD800u) << 10) | (u2 - 0xDC00u));
                        }
                        appendUtf8(out, cp);
                        break;
                    }
                    default:
                        error = "Invalid escape sequence '\\" + std::string(1, esc) + "'";
                        return false;
                    }
                }
                else
                {
                    out.push_back(c);
                }
            }
            error = "Unterminated string literal";
            return false;
        }

        bool parseNumber(JsonValue &out, std::string &error)
        {
            const std::size_t numStart = pos_;
            std::size_t p = pos_;
            if (p < text_.size() && text_[p] == '-') ++p;
            if (p >= text_.size()) { error = "Invalid number at position " + std::to_string(numStart); return false; }
            if (text_[p] == '0')
            {
                ++p;
                if (p < text_.size() && std::isdigit(static_cast<unsigned char>(text_[p])))
                {
                    error = "Leading zeros are not allowed in JSON numbers at position " + std::to_string(numStart);
                    return false;
                }
            }
            else if (text_[p] >= '1' && text_[p] <= '9')
            {
                while (p < text_.size() && std::isdigit(static_cast<unsigned char>(text_[p]))) ++p;
            }
            else
            {
                error = "Invalid number at position " + std::to_string(numStart);
                return false;
            }
            if (p < text_.size() && text_[p] == '.')
            {
                ++p;
                if (p >= text_.size() || !std::isdigit(static_cast<unsigned char>(text_[p])))
                {
                    error = "Expected digit after decimal point at position " + std::to_string(p);
                    return false;
                }
                while (p < text_.size() && std::isdigit(static_cast<unsigned char>(text_[p]))) ++p;
            }
            if (p < text_.size() && (text_[p] == 'e' || text_[p] == 'E'))
            {
                ++p;
                if (p < text_.size() && (text_[p] == '+' || text_[p] == '-')) ++p;
                if (p >= text_.size() || !std::isdigit(static_cast<unsigned char>(text_[p])))
                {
                    error = "Expected digit in exponent at position " + std::to_string(p);
                    return false;
                }
                while (p < text_.size() && std::isdigit(static_cast<unsigned char>(text_[p]))) ++p;
            }
            const std::string token = text_.substr(numStart, p - numStart);
            char *endPtr = nullptr;
            const double val = std::strtod(token.c_str(), &endPtr);
            if (endPtr != token.c_str() + token.size() || !std::isfinite(val))
            {
                error = "Invalid or non-finite number at position " + std::to_string(numStart);
                return false;
            }
            pos_ = p;
            out.data = val;
            return true;
        }
        bool parseArray(JsonValue &out, std::string &error)
        {
            consume('[');
            JsonArray arr;
            skipWhitespace();
            if (consume(']'))
            {
                out.data = std::move(arr);
                return true;
            }

            while (true)
            {
                JsonValue elem;
                if (!parseValue(elem, error))
                    return false;
                arr.push_back(std::move(elem));
                skipWhitespace();
                if (consume(']'))
                {
                    out.data = std::move(arr);
                    return true;
                }
                if (!consume(','))
                {
                    error = "Expected ',' or ']' in array at position " + std::to_string(pos_);
                    return false;
                }
            }
        }

        bool parseObject(JsonValue &out, std::string &error)
        {
            consume('{');
            JsonObject obj;
            skipWhitespace();
            if (consume('}'))
            {
                out.data = std::move(obj);
                return true;
            }

            while (true)
            {
                skipWhitespace();
                std::string key;
                if (!parseString(key, error))
                    return false;
                skipWhitespace();
                if (!consume(':'))
                {
                    error = "Expected ':' after key '" + key + "' at position " + std::to_string(pos_);
                    return false;
                }
                JsonValue val;
                if (!parseValue(val, error))
                    return false;
                obj[std::move(key)] = std::move(val);
                skipWhitespace();
                if (consume('}'))
                {
                    out.data = std::move(obj);
                    return true;
                }
                if (!consume(','))
                {
                    error = "Expected ',' or '}' in object at position " + std::to_string(pos_);
                    return false;
                }
            }
        }
    };

    bool isValidUtf8(const std::string &s, std::size_t &badOffset)
    {
        std::size_t i = 0;
        const std::size_t n = s.size();
        while (i < n)
        {
            const unsigned char c0 = static_cast<unsigned char>(s[i]);
            if (c0 <= 0x7Fu) { ++i; continue; }
            if (c0 >= 0xC2u && c0 <= 0xDFu) {
                if (i + 1 >= n || (static_cast<unsigned char>(s[i + 1]) & 0xC0u) != 0x80u) { badOffset = i; return false; }
                i += 2; continue;
            }
            if (c0 >= 0xE0u && c0 <= 0xEFu) {
                if (i + 2 >= n) { badOffset = i; return false; }
                const unsigned char c1 = static_cast<unsigned char>(s[i + 1]);
                const unsigned char c2 = static_cast<unsigned char>(s[i + 2]);
                if ((c1 & 0xC0u) != 0x80u || (c2 & 0xC0u) != 0x80u) { badOffset = i; return false; }
                if (c0 == 0xE0u && c1 < 0xA0u) { badOffset = i; return false; }
                if (c0 == 0xEDu && c1 >= 0xA0u) { badOffset = i; return false; }
                i += 3; continue;
            }
            if (c0 >= 0xF0u && c0 <= 0xF4u) {
                if (i + 3 >= n) { badOffset = i; return false; }
                const unsigned char c1 = static_cast<unsigned char>(s[i + 1]);
                const unsigned char c2 = static_cast<unsigned char>(s[i + 2]);
                const unsigned char c3 = static_cast<unsigned char>(s[i + 3]);
                if ((c1 & 0xC0u) != 0x80u || (c2 & 0xC0u) != 0x80u || (c3 & 0xC0u) != 0x80u) { badOffset = i; return false; }
                if (c0 == 0xF0u && c1 < 0x90u) { badOffset = i; return false; }
                if (c0 == 0xF4u && c1 > 0x8Fu) { badOffset = i; return false; }
                i += 4; continue;
            }
            badOffset = i;
            return false;
        }
        return true;
    }
    const JsonValue *findField(const JsonObject &obj, const std::string &key)
    {
        const auto it = obj.find(key);
        return (it != obj.end()) ? &it->second : nullptr;
    }

    bool readDouble(const JsonObject &obj, const std::string &key, double &out,
                    const std::string &ctx, std::vector<std::string> &errors)
    {
        const JsonValue *val = findField(obj, key);
        if (!val || !val->isNumber())
        {
            errors.push_back(ctx + ": missing or non-numeric field '" + key + "'");
            return false;
        }
        out = val->asNumber();
        return true;
    }

    void readOptionalDouble(const JsonObject &obj, const std::string &key, double &out,
                            const std::string &ctx, std::vector<std::string> &errors)
    {
        const JsonValue *val = findField(obj, key);
        if (!val || val->isNull())
            return;
        if (!val->isNumber())
        {
            errors.push_back(ctx + ": field '" + key + "' must be numeric");
            return;
        }
        out = val->asNumber();
    }

    bool readInt(const JsonObject &obj, const std::string &key, int &out,
                 const std::string &ctx, std::vector<std::string> &errors)
    {
        double d = 0.0;
        if (!readDouble(obj, key, d, ctx, errors))
            return false;
        if (std::floor(d) != d || d < std::numeric_limits<int>::min() ||
            d > std::numeric_limits<int>::max())
        {
            errors.push_back(ctx + ": field '" + key + "' must be an integer");
            return false;
        }
        out = static_cast<int>(d);
        return true;
    }

    bool readString(const JsonObject &obj, const std::string &key, std::string &out,
                    const std::string &ctx, std::vector<std::string> &errors)
    {
        const JsonValue *val = findField(obj, key);
        if (!val || !val->isString())
        {
            errors.push_back(ctx + ": missing or non-string field '" + key + "'");
            return false;
        }
        out = val->asString();
        return true;
    }

    bool readVec2(const JsonObject &obj, const std::string &key, Vec2 &out,
                  const std::string &ctx, std::vector<std::string> &errors)
    {
        const JsonValue *val = findField(obj, key);
        if (!val || !val->isObject())
        {
            errors.push_back(ctx + ": missing or invalid Vec2 object '" + key + "'");
            return false;
        }
        const std::string subCtx = ctx + "." + key;
        const bool okX = readDouble(val->asObject(), "x", out.x, subCtx, errors);
        const bool okY = readDouble(val->asObject(), "y", out.y, subCtx, errors);
        return okX && okY;
    }

    bool parseZoneArray(const JsonObject &root, const std::string &key,
                        std::vector<ZoneSpec> &out, std::vector<std::string> &errors)
    {
        const JsonValue *arrVal = findField(root, key);
        if (!arrVal || arrVal->isNull())
        {
            return true;
        }
        if (!arrVal->isArray())
        {
            errors.push_back("root: field '" + key + "' must be an array");
            return false;
        }

        const auto &arr = arrVal->asArray();
        for (std::size_t i = 0; i < arr.size(); ++i)
        {
            const std::string ctx = key + "[" + std::to_string(i) + "]";
            if (!arr[i].isObject())
            {
                errors.push_back(ctx + ": must be an object");
                continue;
            }
            const auto &zObj = arr[i].asObject();
            ZoneSpec zone;
            readString(zObj, "id", zone.id, ctx, errors);

            std::string shapeStr;
            if (readString(zObj, "shape", shapeStr, ctx, errors))
            {
                if (shapeStr == "Rectangle")
                {
                    zone.shape = ZoneShape::Rectangle;
                }
                else if (shapeStr == "Circle")
                {
                    zone.shape = ZoneShape::Circle;
                }
                else
                {
                    errors.push_back(ctx + ": unknown shape '" + shapeStr + "'");
                }
            }

            readVec2(zObj, "position", zone.position, ctx, errors);
            readOptionalDouble(zObj, "width", zone.width, ctx, errors);
            readOptionalDouble(zObj, "height", zone.height, ctx, errors);
            readOptionalDouble(zObj, "radius", zone.radius, ctx, errors);
            out.push_back(std::move(zone));
        }
        return true;
    }

} // namespace

ScenarioLoadResult ScenarioLoader::loadFromFile(const std::string &filePath) const
{
    std::ifstream file(filePath, std::ios::binary);
    if (!file.is_open())
    {
        return {std::nullopt, {"Failed to open scenario file: " + filePath}};
    }

    std::ostringstream buffer;
    buffer << file.rdbuf();
    return loadFromString(buffer.str());
}

ScenarioLoadResult ScenarioLoader::loadFromString(const std::string &jsonText) const
{
    std::size_t badUtf8Offset = 0;
    if (!isValidUtf8(jsonText, badUtf8Offset))
    {
        ScenarioLoadResult result;
        result.errors.push_back("Invalid UTF-8 byte sequence at byte offset " + std::to_string(badUtf8Offset));
        return result;
    }
    JsonValue rootVal;
    std::string parseError;
    JsonParser parser(jsonText);
    if (!parser.parse(rootVal, parseError))
    {
        return {std::nullopt, {"JSON parse error: " + parseError}};
    }

    if (!rootVal.isObject())
    {
        return {std::nullopt, {"JSON root must be an object"}};
    }

    const JsonObject &root = rootVal.asObject();
    Scenario scenario;
    std::vector<std::string> errors;

    // version
    readInt(root, "version", scenario.version, "root", errors);

    // optional seed
    if (const JsonValue *seedVal = findField(root, "seed"); seedVal && !seedVal->isNull())
    {
        if (!seedVal->isNumber() || seedVal->asNumber() < 0.0 ||
            seedVal->asNumber() > static_cast<double>(std::numeric_limits<unsigned int>::max()) ||
            std::floor(seedVal->asNumber()) != seedVal->asNumber())
        {
            errors.push_back("root: 'seed' must be a non-negative integer");
        }
        else
        {
            scenario.seed = static_cast<unsigned int>(seedVal->asNumber());
        }
    }

    // map
    if (const JsonValue *mapVal = findField(root, "map"); !mapVal || !mapVal->isObject())
    {
        errors.push_back("root: missing or invalid 'map' object");
    }
    else
    {
        const auto &m = mapVal->asObject();
        readDouble(m, "width", scenario.map.width, "map", errors);
        readDouble(m, "height", scenario.map.height, "map", errors);
        readDouble(m, "cell_size", scenario.map.cellSize, "map", errors);
    }

    // base
    if (const JsonValue *baseVal = findField(root, "base"); !baseVal || !baseVal->isObject())
    {
        errors.push_back("root: missing or invalid 'base' object");
    }
    else
    {
        const auto &b = baseVal->asObject();
        readVec2(b, "position", scenario.base.position, "base", errors);
        readDouble(b, "comm_range", scenario.base.commRange, "base", errors);
    }

    // optional formation
    if (const JsonValue *formVal = findField(root, "formation"); formVal && !formVal->isNull())
    {
        if (!formVal->isString())
        {
            errors.push_back("root: 'formation' must be a string");
        }
        else
        {
            const std::string &f = formVal->asString();
            if (f == "None")
                scenario.formation = FormationType::None;
            else if (f == "V")
                scenario.formation = FormationType::V;
            else if (f == "Circle")
                scenario.formation = FormationType::Circle;
            else
                errors.push_back("root: unknown formation '" + f + "'");
        }
    }

    // uavs
    if (const JsonValue *uavsVal = findField(root, "uavs"); !uavsVal || !uavsVal->isArray())
    {
        errors.push_back("root: missing or invalid 'uavs' array");
    }
    else
    {
        const auto &arr = uavsVal->asArray();
        for (std::size_t i = 0; i < arr.size(); ++i)
        {
            const std::string ctx = "uavs[" + std::to_string(i) + "]";
            if (!arr[i].isObject())
            {
                errors.push_back(ctx + ": must be an object");
                continue;
            }
            const auto &uObj = arr[i].asObject();
            UAVSpec uav;
            readInt(uObj, "id", uav.id, ctx, errors);

            std::string typeStr;
            if (readString(uObj, "type", typeStr, ctx, errors))
            {
                if (typeStr == "Recon")
                    uav.type = UAVType::Recon;
                else if (typeStr == "Cargo")
                    uav.type = UAVType::Cargo;
                else if (typeStr == "Relay")
                    uav.type = UAVType::Relay;
                else
                    errors.push_back(ctx + ": unknown UAV type '" + typeStr + "'");
            }

            readVec2(uObj, "position", uav.position, ctx, errors);
            readDouble(uObj, "max_speed", uav.maxSpeed, ctx, errors);
            readDouble(uObj, "battery_pct", uav.batteryPct, ctx, errors);
            readDouble(uObj, "comm_range", uav.commRange, ctx, errors);
            readVec2(uObj, "target", uav.target, ctx, errors);

            // Optional extended Core fields
            readOptionalDouble(uObj, "max_turn_rate_rad_per_sec", uav.maxTurnRateRadPerSec, ctx, errors);
            readOptionalDouble(uObj, "max_acceleration", uav.maxAcceleration, ctx, errors);
            readOptionalDouble(uObj, "payload_weight_kg", uav.payloadWeightKg, ctx, errors);
            readOptionalDouble(uObj, "sensor_duty", uav.sensorDuty, ctx, errors);

            if (const JsonValue *wpVal = findField(uObj, "patrol_waypoints");
                wpVal && !wpVal->isNull())
            {
                if (!wpVal->isArray())
                {
                    errors.push_back(ctx + ": 'patrol_waypoints' must be an array");
                }
                else
                {
                    for (std::size_t j = 0; j < wpVal->asArray().size(); ++j)
                    {
                        const auto &item = wpVal->asArray()[j];
                        if (!item.isObject())
                        {
                            errors.push_back(ctx + ".patrol_waypoints[" + std::to_string(j) + "]: must be an object");
                            continue;
                        }
                        Vec2 pt;
                        const std::string wpCtx = ctx + ".patrol_waypoints[" + std::to_string(j) + "]";
                        readDouble(item.asObject(), "x", pt.x, wpCtx, errors);
                        readDouble(item.asObject(), "y", pt.y, wpCtx, errors);
                        uav.patrolWaypoints.push_back(pt);
                    }
                }
            }

            scenario.uavs.push_back(std::move(uav));
        }
    }

    // obstacles & no_fly_zones
    parseZoneArray(root, "obstacles", scenario.obstacles, errors);
    parseZoneArray(root, "no_fly_zones", scenario.noFlyZones, errors);

    // radar_zones
    if (const JsonValue *radVal = findField(root, "radar_zones"); radVal && !radVal->isNull())
    {
        if (!radVal->isArray())
        {
            errors.push_back("root: 'radar_zones' must be an array");
        }
        else
        {
            const auto &arr = radVal->asArray();
            for (std::size_t i = 0; i < arr.size(); ++i)
            {
                const std::string ctx = "radar_zones[" + std::to_string(i) + "]";
                if (!arr[i].isObject())
                {
                    errors.push_back(ctx + ": must be an object");
                    continue;
                }
                const auto &rObj = arr[i].asObject();
                ThreatZone tz;
                readString(rObj, "id", tz.id, ctx, errors);
                readVec2(rObj, "center", tz.center, ctx, errors);
                readDouble(rObj, "radius", tz.radius, ctx, errors);
                readDouble(rObj, "cost", tz.cost, ctx, errors);
                scenario.radarZones.push_back(std::move(tz));
            }
        }
    }

    // mission_events (optional sequential one-shot target triggers)
    if (const JsonValue *evVal = findField(root, "mission_events"); evVal && !evVal->isNull())
    {
        if (!evVal->isArray())
        {
            errors.push_back("root: 'mission_events' must be an array");
        }
        else
        {
            const auto &arr = evVal->asArray();
            for (std::size_t i = 0; i < arr.size(); ++i)
            {
                const std::string ctx = "mission_events[" + std::to_string(i) + "]";
                if (!arr[i].isObject())
                {
                    errors.push_back(ctx + ": must be an object");
                    continue;
                }
                const auto &eObj = arr[i].asObject();
                MissionEvent ev;
                readString(eObj, "id", ev.id, ctx, errors);

                const JsonValue *whenVal = findField(eObj, "when");
                if (!whenVal || !whenVal->isObject())
                {
                    errors.push_back(ctx + ": missing or invalid 'when' object");
                }
                else
                {
                    const auto &wObj = whenVal->asObject();
                    const std::string wCtx = ctx + ".when";
                    if (findField(wObj, "uavId"))
                        readInt(wObj, "uavId", ev.when.uavId, wCtx, errors);
                    else
                        readInt(wObj, "uav_id", ev.when.uavId, wCtx, errors);

                    std::string axisStr;
                    if (readString(wObj, "axis", axisStr, wCtx, errors))
                    {
                        if (axisStr == "x")
                            ev.when.axis = MissionTriggerAxis::X;
                        else if (axisStr == "y")
                            ev.when.axis = MissionTriggerAxis::Y;
                        else
                            errors.push_back(wCtx + ": invalid axis '" + axisStr + "' (expected 'x' or 'y')");
                    }

                    if (findField(wObj, "atLeast"))
                        readDouble(wObj, "atLeast", ev.when.atLeast, wCtx, errors);
                    else
                        readDouble(wObj, "at_least", ev.when.atLeast, wCtx, errors);
                }

                const JsonValue *tVal = findField(eObj, "targets");
                if (!tVal || !tVal->isArray())
                {
                    errors.push_back(ctx + ": missing or invalid 'targets' array");
                }
                else
                {
                    const auto &tArr = tVal->asArray();
                    for (std::size_t j = 0; j < tArr.size(); ++j)
                    {
                        const std::string tCtx = ctx + ".targets[" + std::to_string(j) + "]";
                        if (!tArr[j].isObject())
                        {
                            errors.push_back(tCtx + ": must be an object");
                            continue;
                        }
                        const auto &tObj = tArr[j].asObject();
                        MissionTargetUpdate tu;
                        if (findField(tObj, "id"))
                            readInt(tObj, "id", tu.uavId, tCtx, errors);
                        else
                            readInt(tObj, "uav_id", tu.uavId, tCtx, errors);
                        readDouble(tObj, "x", tu.target.x, tCtx, errors);
                        readDouble(tObj, "y", tu.target.y, tCtx, errors);
                        ev.targets.push_back(tu);
                    }
                }

                scenario.missionEvents.push_back(std::move(ev));
            }
        }
    }

    if (!errors.empty())
    {
        return {std::nullopt, std::move(errors)};
    }

    ScenarioValidator validator;
    std::vector<std::string> validationErrors = validator.validate(scenario);
    if (!validationErrors.empty())
    {
        return {std::nullopt, std::move(validationErrors)};
    }

    return {std::move(scenario), {}};
}