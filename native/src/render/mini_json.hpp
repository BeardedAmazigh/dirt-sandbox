// A small JSON reader for the bits of glTF that cgltf gives only as floats or raw text (material colours,
// asset.extras): numbers are read as doubles (strtod, correctly rounded, as JSON.parse reads them).
#pragma once

#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace json {

struct Value {
    enum Kind { Null, Bool, Number, String, Array, Object } kind = Null;
    double number = 0;
    bool boolean = false;
    std::string text;
    std::vector<Value> items;
    std::vector<std::pair<std::string, Value>> members;  // in the file's order

    const Value* get(const std::string& key) const {
        for (const auto& [k, v] : members)
            if (k == key) return &v;
        return nullptr;
    }
    double num(const std::string& key, double fallback = 0) const {
        const Value* v = get(key);
        return v && v->kind == Number ? v->number : fallback;
    }
};

namespace detail {
inline void skip(const char*& p, const char* e) {
    while (p < e && (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t')) ++p;
}
inline bool parse(const char*& p, const char* e, Value& out, int depth);
inline bool parse_string(const char*& p, const char* e, std::string& out) {
    if (p >= e || *p != '"') return false;
    ++p;
    while (p < e && *p != '"') {
        if (*p == '\\' && p + 1 < e) {
            ++p;
            switch (*p) {
            case 'n': out += '\n'; break;
            case 't': out += '\t'; break;
            case 'r': out += '\r'; break;
            case 'b': out += '\b'; break;
            case 'f': out += '\f'; break;
            case 'u': {  // kept as the escape (the readers here need ASCII keys only)
                out += "\\u";
                break;
            }
            default: out += *p;
            }
            ++p;
        } else out += *p++;
    }
    if (p >= e) return false;
    ++p;
    return true;
}
inline bool parse(const char*& p, const char* e, Value& out, int depth) {
    if (depth > 64) return false;
    skip(p, e);
    if (p >= e) return false;
    if (*p == '{') {
        out.kind = Value::Object;
        ++p;
        skip(p, e);
        if (p < e && *p == '}') return ++p, true;
        while (true) {
            skip(p, e);
            std::string key;
            if (!parse_string(p, e, key)) return false;
            skip(p, e);
            if (p >= e || *p != ':') return false;
            ++p;
            Value v;
            if (!parse(p, e, v, depth + 1)) return false;
            out.members.emplace_back(std::move(key), std::move(v));
            skip(p, e);
            if (p < e && *p == ',') {
                ++p;
                continue;
            }
            if (p < e && *p == '}') return ++p, true;
            return false;
        }
    }
    if (*p == '[') {
        out.kind = Value::Array;
        ++p;
        skip(p, e);
        if (p < e && *p == ']') return ++p, true;
        while (true) {
            Value v;
            if (!parse(p, e, v, depth + 1)) return false;
            out.items.push_back(std::move(v));
            skip(p, e);
            if (p < e && *p == ',') {
                ++p;
                continue;
            }
            if (p < e && *p == ']') return ++p, true;
            return false;
        }
    }
    if (*p == '"') {
        out.kind = Value::String;
        return parse_string(p, e, out.text);
    }
    if (e - p >= 4 && std::string(p, 4) == "true") return out.kind = Value::Bool, out.boolean = true, p += 4, true;
    if (e - p >= 5 && std::string(p, 5) == "false") return out.kind = Value::Bool, p += 5, true;
    if (e - p >= 4 && std::string(p, 4) == "null") return p += 4, true;
    const std::string chunk(p, size_t(std::min<std::ptrdiff_t>(e - p, 64)));
    char* stop = nullptr;
    out.number = std::strtod(chunk.c_str(), &stop);
    if (stop == chunk.c_str()) return false;
    out.kind = Value::Number;
    p += stop - chunk.c_str();
    return true;
}
}  // namespace detail

/// Parses `text`; a Null value when it is not JSON.
inline Value parse(const std::string& text) {
    Value v;
    const char* p = text.data();
    if (!detail::parse(p, text.data() + text.size(), v, 0)) return Value{};
    return v;
}

}  // namespace json
