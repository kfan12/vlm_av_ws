#pragma once
// JSON-on-String helpers - every v2 JSON topic goes through these two.
// Schemas: docs/v2_interfaces.md. Malformed input -> nullopt (drop + count at
// the call site), never throw on the message path.
#include <optional>
#include <string>

#include <nlohmann/json.hpp>
#include <std_msgs/msg/string.hpp>

namespace av
{

    using json = nlohmann::json;

    // Parse a std_msgs/String as JSON without throwing.
    // @param msg the String message whose data is the JSON text
    // @return the parsed value, or nullopt when the text is not valid JSON (the caller drops and
    //        counts it)
    inline std::optional<json> parse_msg(const std_msgs::msg::String &msg)
    {
        json j = json::parse(msg.data, nullptr, /*allow_exceptions=*/false);
        if (j.is_discarded())
            return std::nullopt;
        return j;
    }

    // Serialize a JSON value into a std_msgs/String (compact dump).
    inline std_msgs::msg::String to_msg(const json &j)
    {
        std_msgs::msg::String m;
        m.data = j.dump();
        return m;
    }

    // Tolerant field access (consumers must tolerate missing/extra fields).
    // @param j the parsed message
    // @param key field name
    // @param def value used when the field is missing, null or of the wrong type
    // @return the field converted to T, or def
    template <typename T>
    inline T get_or(const json &j, const char *key, T def)
    {
        if (!j.is_object() || !j.contains(key))
            return def;
        try
        {
            if (j.at(key).is_null())
                return def;
            return j.at(key).get<T>();
        }
        catch (...)
        {
            return def;
        }
    }

} // namespace av