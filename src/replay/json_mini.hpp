// json_mini.hpp -- a tiny, dependency-free JSON reader for parsing the
// self-describing header of an activation recording (and any small manifest
// subset the replay/apps layer needs). It deliberately supports only what this
// project emits: objects, arrays, strings (with the standard escapes), numbers,
// booleans, and null. It is NOT a general-purpose validator -- it is permissive
// about trailing content and whitespace and returns a null value on malformed
// input rather than throwing.
//
// MuJoCo-free and header-only, so it is unit-tested in the MuJoCo-free CI gate.
#ifndef BIOMECH_REPLAY_JSON_MINI_HPP
#define BIOMECH_REPLAY_JSON_MINI_HPP

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace biomech::jsonmini {

class Value;
using Array = std::vector<Value>;
// Ordered by key; object key order is not significant for our readers.
using Object = std::map<std::string, Value>;

enum class Type { Null, Bool, Number, String, Array, Object };

class Value {
public:
    Value() = default;
    Type type() const { return type_; }

    bool is_null() const { return type_ == Type::Null; }
    bool is_object() const { return type_ == Type::Object; }
    bool is_array() const { return type_ == Type::Array; }
    bool is_string() const { return type_ == Type::String; }
    bool is_number() const { return type_ == Type::Number; }
    bool is_bool() const { return type_ == Type::Bool; }

    bool as_bool(bool dflt = false) const { return is_bool() ? bool_ : dflt; }
    double as_number(double dflt = 0.0) const { return is_number() ? num_ : dflt; }
    int64_t as_int(int64_t dflt = 0) const {
        return is_number() ? static_cast<int64_t>(num_) : dflt;
    }
    const std::string& as_string(const std::string& dflt = kEmptyString) const {
        return is_string() ? str_ : dflt;
    }
    const Array& as_array() const { return is_array() ? *arr_ : kEmptyArray; }
    const Object& as_object() const { return is_object() ? *obj_ : kEmptyObject; }

    // Object member access; returns a null Value if absent or not an object.
    const Value& operator[](const std::string& key) const {
        if (is_object()) {
            auto it = obj_->find(key);
            if (it != obj_->end()) return it->second;
        }
        return kNull;
    }
    bool has(const std::string& key) const {
        return is_object() && obj_->find(key) != obj_->end();
    }

    // Factory helpers used by the parser.
    static Value make_null() { return Value(); }
    static Value make_bool(bool b) {
        Value v;
        v.type_ = Type::Bool;
        v.bool_ = b;
        return v;
    }
    static Value make_number(double n) {
        Value v;
        v.type_ = Type::Number;
        v.num_ = n;
        return v;
    }
    static Value make_string(std::string s) {
        Value v;
        v.type_ = Type::String;
        v.str_ = std::move(s);
        return v;
    }
    static Value make_array(Array a) {
        Value v;
        v.type_ = Type::Array;
        v.arr_ = std::make_shared<Array>(std::move(a));
        return v;
    }
    static Value make_object(Object o) {
        Value v;
        v.type_ = Type::Object;
        v.obj_ = std::make_shared<Object>(std::move(o));
        return v;
    }

private:
    Type type_ = Type::Null;
    bool bool_ = false;
    double num_ = 0.0;
    std::string str_;
    std::shared_ptr<Array> arr_;
    std::shared_ptr<Object> obj_;

    static const std::string kEmptyString;
    static const Array kEmptyArray;
    static const Object kEmptyObject;
    static const Value kNull;
};

inline const std::string Value::kEmptyString{};
inline const Array Value::kEmptyArray{};
inline const Object Value::kEmptyObject{};
inline const Value Value::kNull{};

namespace detail {

struct Parser {
    const char* p;
    const char* end;
    bool ok = true;

    void skip_ws() {
        while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) ++p;
    }

    Value parse_value() {
        skip_ws();
        if (p >= end) { ok = false; return Value::make_null(); }
        switch (*p) {
            case '{': return parse_object();
            case '[': return parse_array();
            case '"': return Value::make_string(parse_string());
            case 't': case 'f': return parse_bool();
            case 'n': return parse_null();
            default: return parse_number();
        }
    }

    Value parse_object() {
        Object obj;
        ++p; // consume '{'
        skip_ws();
        if (p < end && *p == '}') { ++p; return Value::make_object(std::move(obj)); }
        while (p < end) {
            skip_ws();
            if (p >= end || *p != '"') { ok = false; break; }
            std::string key = parse_string();
            skip_ws();
            if (p >= end || *p != ':') { ok = false; break; }
            ++p; // consume ':'
            Value v = parse_value();
            obj.emplace(std::move(key), std::move(v));
            skip_ws();
            if (p < end && *p == ',') { ++p; continue; }
            if (p < end && *p == '}') { ++p; break; }
            ok = false;
            break;
        }
        return Value::make_object(std::move(obj));
    }

    Value parse_array() {
        Array arr;
        ++p; // consume '['
        skip_ws();
        if (p < end && *p == ']') { ++p; return Value::make_array(std::move(arr)); }
        while (p < end) {
            arr.push_back(parse_value());
            skip_ws();
            if (p < end && *p == ',') { ++p; continue; }
            if (p < end && *p == ']') { ++p; break; }
            ok = false;
            break;
        }
        return Value::make_array(std::move(arr));
    }

    std::string parse_string() {
        std::string s;
        ++p; // consume opening quote
        while (p < end) {
            char c = *p++;
            if (c == '"') return s;
            if (c == '\\' && p < end) {
                char e = *p++;
                switch (e) {
                    case '"': s += '"'; break;
                    case '\\': s += '\\'; break;
                    case '/': s += '/'; break;
                    case 'n': s += '\n'; break;
                    case 't': s += '\t'; break;
                    case 'r': s += '\r'; break;
                    case 'b': s += '\b'; break;
                    case 'f': s += '\f'; break;
                    case 'u': {
                        // Decode a \uXXXX code point to UTF-8 (BMP only; surrogate
                        // pairs are left as their raw code units, which is
                        // sufficient for ASCII model/channel names).
                        if (p + 4 <= end) {
                            unsigned cp = 0;
                            for (int i = 0; i < 4; ++i) {
                                cp <<= 4;
                                char h = *p++;
                                if (h >= '0' && h <= '9') cp |= (h - '0');
                                else if (h >= 'a' && h <= 'f') cp |= (h - 'a' + 10);
                                else if (h >= 'A' && h <= 'F') cp |= (h - 'A' + 10);
                            }
                            if (cp < 0x80) {
                                s += static_cast<char>(cp);
                            } else if (cp < 0x800) {
                                s += static_cast<char>(0xC0 | (cp >> 6));
                                s += static_cast<char>(0x80 | (cp & 0x3F));
                            } else {
                                s += static_cast<char>(0xE0 | (cp >> 12));
                                s += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
                                s += static_cast<char>(0x80 | (cp & 0x3F));
                            }
                        }
                        break;
                    }
                    default: s += e; break;
                }
            } else {
                s += c;
            }
        }
        ok = false; // unterminated string
        return s;
    }

    Value parse_bool() {
        if (end - p >= 4 && std::string(p, p + 4) == "true") { p += 4; return Value::make_bool(true); }
        if (end - p >= 5 && std::string(p, p + 5) == "false") { p += 5; return Value::make_bool(false); }
        ok = false;
        return Value::make_null();
    }

    Value parse_null() {
        if (end - p >= 4 && std::string(p, p + 4) == "null") { p += 4; return Value::make_null(); }
        ok = false;
        return Value::make_null();
    }

    Value parse_number() {
        const char* start = p;
        if (p < end && (*p == '-' || *p == '+')) ++p;
        bool any = false;
        while (p < end && ((*p >= '0' && *p <= '9') || *p == '.' || *p == 'e' || *p == 'E' ||
                           *p == '+' || *p == '-')) {
            ++p;
            any = true;
        }
        if (!any) { ok = false; return Value::make_null(); }
        std::string tok(start, p);
        try {
            return Value::make_number(std::stod(tok));
        } catch (...) {
            ok = false;
            return Value::make_null();
        }
    }
};

} // namespace detail

// Parse `text` as JSON. On malformed input returns a null Value and sets *ok
// false (if provided). Trailing content after the first value is ignored.
inline Value parse(const std::string& text, bool* ok = nullptr) {
    detail::Parser parser{text.data(), text.data() + text.size()};
    Value v = parser.parse_value();
    if (ok) *ok = parser.ok;
    return parser.ok ? v : Value::make_null();
}

} // namespace biomech::jsonmini

#endif // BIOMECH_REPLAY_JSON_MINI_HPP
