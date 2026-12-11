// Minimal, self-contained JSON parser / writer for the bearing library ABI.
// Not a general-purpose JSON library: enough for the request/response schema.
#ifndef BEARING_JSON_MIN_HPP
#define BEARING_JSON_MIN_HPP

#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <algorithm>

namespace bjson {

enum class Type { Null, Bool, Number, String, Array, Object };

class Value {
public:
    Type type = Type::Null;
    bool b = false;
    double num = 0.0;
    std::string str;
    std::vector<Value> arr;
    std::vector<std::pair<std::string, Value>> obj;

    Value() {}
    Value(bool v) : type(Type::Bool), b(v) {}
    Value(int v) : type(Type::Number), num((double)v) {}
    Value(long long v) : type(Type::Number), num((double)v) {}
    Value(double v) : type(Type::Number), num(v) {}
    Value(const char* s) : type(Type::String), str(s ? s : "") {}
    Value(const std::string& s) : type(Type::String), str(s) {}

    bool is(Type t) const { return type == t; }
    bool has(const std::string& key) const { return find(key) != nullptr; }
    Value* find(const std::string& key) {
        if (type != Type::Object) return nullptr;
        for (auto& kv : obj) if (kv.first == key) return &kv.second;
        return nullptr;
    }
    const Value* find(const std::string& key) const {
        if (type != Type::Object) return nullptr;
        for (const auto& kv : obj) if (kv.first == key) return &kv.second;
        return nullptr;
    }
    double number(const std::string& key, double def) const {
        const Value* v = find(key);
        return (v && v->type == Type::Number) ? v->num : def;
    }
    bool boolean(const std::string& key, bool def) const {
        const Value* v = find(key);
        return (v && v->type == Type::Bool) ? v->b : def;
    }
    std::string string(const std::string& key, const std::string& def) const {
        const Value* v = find(key);
        return (v && v->type == Type::String) ? v->str : def;
    }
    const Value& at(size_t i) const { return arr.at(i); }
    size_t size() const {
        if (type == Type::Array) return arr.size();
        if (type == Type::Object) return obj.size();
        return 0;
    }
    void push(const Value& v) { type = Type::Array; arr.push_back(v); }
    void set(const std::string& key, const Value& v) {
        type = Type::Object;
        for (auto& kv : obj) if (kv.first == key) { kv.second = v; return; }
        obj.emplace_back(key, v);
    }
};

class Parser {
public:
    explicit Parser(const std::string& s) : s_(s) {}

    Value parse() {
        skipWs();
        Value v = parseValue();
        skipWs();
        if (pos_ != s_.size()) throw std::runtime_error("json: trailing characters");
        return v;
    }

private:
    const std::string& s_;
    size_t pos_ = 0;

    [[noreturn]] void fail(const std::string& msg) {
        throw std::runtime_error("json parse error at " + std::to_string(pos_) + ": " + msg);
    }
    char peek() const { return pos_ < s_.size() ? s_[pos_] : '\0'; }
    char get() { if (pos_ >= s_.size()) fail("unexpected end"); return s_[pos_++]; }
    void skipWs() {
        while (pos_ < s_.size()) {
            char c = s_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') ++pos_;
            else break;
        }
    }
    void expect(char c) { if (get() != c) fail(std::string("expected '") + c + "'"); }

    Value parseValue() {
        skipWs();
        char c = peek();
        if (c == '{') return parseObject();
        if (c == '[') return parseArray();
        if (c == '"') return Value(parseString());
        if (c == 't') { parseLit("true"); return Value(true); }
        if (c == 'f') { parseLit("false"); return Value(false); }
        if (c == 'n') { parseLit("null"); return Value(); }
        if (c == '-' || (c >= '0' && c <= '9')) return parseNumber();
        fail("unexpected character");
    }
    void parseLit(const char* lit) {
        for (const char* p = lit; *p; ++p) if (get() != *p) fail("bad literal");
    }
    Value parseObject() {
        Value v; v.type = Type::Object;
        expect('{'); skipWs();
        if (peek() == '}') { ++pos_; return v; }
        while (true) {
            skipWs();
            if (peek() != '"') fail("expected string key");
            std::string key = parseString();
            skipWs(); expect(':');
            Value val = parseValue();
            v.obj.emplace_back(std::move(key), std::move(val));
            skipWs();
            char c = get();
            if (c == '}') break;
            if (c != ',') fail("expected ',' or '}'");
        }
        return v;
    }
    Value parseArray() {
        Value v; v.type = Type::Array;
        expect('['); skipWs();
        if (peek() == ']') { ++pos_; return v; }
        while (true) {
            v.arr.push_back(parseValue());
            skipWs();
            char c = get();
            if (c == ']') break;
            if (c != ',') fail("expected ',' or ']'");
        }
        return v;
    }
    std::string parseString() {
        expect('"');
        std::string out;
        while (true) {
            char c = get();
            if (c == '"') break;
            if (c == '\\') {
                char e = get();
                switch (e) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        unsigned code = 0;
                        for (int k = 0; k < 4; ++k) {
                            char h = get(); code <<= 4;
                            if (h >= '0' && h <= '9') code |= (unsigned)(h - '0');
                            else if (h >= 'a' && h <= 'f') code |= (unsigned)(h - 'a' + 10);
                            else if (h >= 'A' && h <= 'F') code |= (unsigned)(h - 'A' + 10);
                            else fail("bad unicode escape");
                        }
                        if (code < 0x80) out.push_back((char)code);
                        else if (code < 0x800) {
                            out.push_back((char)(0xC0 | (code >> 6)));
                            out.push_back((char)(0x80 | (code & 0x3F)));
                        } else {
                            out.push_back((char)(0xE0 | (code >> 12)));
                            out.push_back((char)(0x80 | ((code >> 6) & 0x3F)));
                            out.push_back((char)(0x80 | (code & 0x3F)));
                        }
                        break;
                    }
                    default: fail("bad escape");
                }
            } else {
                out.push_back(c);
            }
        }
        return out;
    }
    Value parseNumber() {
        size_t start = pos_;
        if (peek() == '-') ++pos_;
        while (pos_ < s_.size()) {
            char c = s_[pos_];
            if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E' || c == '+' || c == '-') ++pos_;
            else break;
        }
        std::string tok = s_.substr(start, pos_ - start);
        try { return Value(std::stod(tok)); }
        catch (...) { fail("bad number " + tok); }
    }
};

inline Value parse(const std::string& s) { return Parser(s).parse(); }

// ---- Writer ---------------------------------------------------------------

inline void writeJson(std::string& out, const Value& v) {
    switch (v.type) {
        case Type::Null: out += "null"; break;
        case Type::Bool: out += v.b ? "true" : "false"; break;
        case Type::Number: {
            if (std::isfinite(v.num)) {
                std::ostringstream oss;
                oss.precision(17);
                oss << v.num;
                out += oss.str();
            } else out += "null";
            break;
        }
        case Type::String: {
            out.push_back('"');
            for (unsigned char c : v.str) {
                switch (c) {
                    case '"': out += "\\\""; break;
                    case '\\': out += "\\\\"; break;
                    case '\b': out += "\\b"; break;
                    case '\f': out += "\\f"; break;
                    case '\n': out += "\\n"; break;
                    case '\r': out += "\\r"; break;
                    case '\t': out += "\\t"; break;
                    default:
                        if (c < 0x20) {
                            static const char* hex = "0123456789abcdef";
                            out += "\\u00";
                            out.push_back(hex[c >> 4]);
                            out.push_back(hex[c & 15]);
                        } else out.push_back((char)c);
                }
            }
            out.push_back('"');
            break;
        }
        case Type::Array: {
            out.push_back('[');
            for (size_t i = 0; i < v.arr.size(); ++i) {
                if (i) out.push_back(',');
                writeJson(out, v.arr[i]);
            }
            out.push_back(']');
            break;
        }
        case Type::Object: {
            out.push_back('{');
            for (size_t i = 0; i < v.obj.size(); ++i) {
                if (i) out.push_back(',');
                writeJson(out, Value(v.obj[i].first));
                out.push_back(':');
                writeJson(out, v.obj[i].second);
            }
            out.push_back('}');
            break;
        }
    }
}

inline std::string dumpJson(const Value& v) {
    std::string out;
    out.reserve(1024);
    writeJson(out, v);
    return out;
}

// Convenience builders.
inline Value JObj(std::initializer_list<std::pair<std::string, Value>> kvs) {
    Value v; v.type = Type::Object;
    for (auto& kv : kvs) v.obj.emplace_back(kv.first, kv.second);
    return v;
}

} // namespace bjson

#endif
