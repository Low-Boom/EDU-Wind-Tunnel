#pragma once
#include <Arduino.h>
#include <vector>

// Model the core's 1436-byte receive buffer and its FIN handling. The real
// NetworkClient can have unread bytes in that buffer after connected() goes
// false; the tests use this to catch commands lost at connection close.
class NetworkClient {
public:
    NetworkClient(int fd = -1) : _fd(fd), _connected(fd >= 0) {}
    explicit operator bool() const { return _fd >= 0; }
    int fd() const { return _fd; }

    int available() {
        if (_fd < 0) return 0;
        return (int)(_rx.size() - _pos) + socketAvailable();
    }

    int read() {
        if (_pos == _rx.size() && !fillBuffer()) return -1;
        return _rx[_pos++];
    }

    int read(uint8_t *b, size_t n) {
        size_t done = 0;
        while (done < n) {
            int c = read();
            if (c < 0) break;
            b[done++] = (uint8_t)c;
        }
        return (int)done;
    }

    bool connected() {
        if (_fd < 0 || !_connected) return false;
        char c;
        int n = recv(_fd, &c, 1, MSG_DONTWAIT | MSG_PEEK);
        if (n > 0 || (n < 0 && errno == EAGAIN)) return true;
        if (n == 0 && !_finSeen) {  // the core returns true on the first FIN
            _finSeen = true;
            return true;
        }
        _connected = false;
        return false;
    }

    void stop() {
        if (_fd >= 0) closesocket_(_fd);
        _fd = -1;
        _connected = false;
        _rx.clear();
        _pos = 0;
    }

    IPAddress localIP() { return {}; }
    IPAddress remoteIP() { return {}; }

private:
    int socketAvailable() {
        char c;
        return recv(_fd, &c, 1, MSG_DONTWAIT | MSG_PEEK) > 0 ? 1 : 0;
    }

    bool fillBuffer() {
        _rx.clear();
        _pos = 0;
        uint8_t buffer[1436];
        int n = recv(_fd, (char *)buffer, sizeof(buffer), MSG_DONTWAIT);
        if (n <= 0) return false;
        _rx.assign(buffer, buffer + n);
        return true;
    }

    int _fd;
    bool _connected;
    bool _finSeen = false;
    std::vector<uint8_t> _rx;
    size_t _pos = 0;
};
