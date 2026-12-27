#pragma once
#include <Arduino.h>

class NetworkClient {
public:
    NetworkClient(int fd = -1) : _fd(fd) {}
    explicit operator bool() const { return _fd >= 0; }
    int fd() const { return _fd; }
    int available() {
        char b[4096];
        int n = recv(_fd, b, sizeof(b), MSG_PEEK);
        return n > 0 ? n : 0;
    }
    int read() {
        uint8_t c;
        return read(&c, 1) == 1 ? c : -1;
    }
    int read(uint8_t *b, size_t n) { return recv(_fd, (char *)b, (int)n, 0); }
    bool connected() {
        char c;
        int n = recv(_fd, &c, 1, MSG_PEEK);
        return n > 0 || (n < 0 && errno == EAGAIN);
    }
    void stop() {
        if (_fd >= 0) closesocket_(_fd);
        _fd = -1;
    }
    IPAddress localIP() { return {}; }
    IPAddress remoteIP() { return {}; }

private:
    int _fd;
};
