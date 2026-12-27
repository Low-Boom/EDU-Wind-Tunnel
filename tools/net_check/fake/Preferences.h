#pragma once
#include <Arduino.h>

class Preferences {
public:
    bool begin(const char *, bool) { return true; }
    void end() {}
    size_t putBytes(const char *, const void *b, size_t n) {
        _data.assign((const char *)b, n);
        return n;
    }
    size_t getBytes(const char *, void *b, size_t n) {
        if (_data.size() != n) return 0;
        memcpy(b, _data.data(), n);
        return n;
    }

private:
    std::string _data;
};
