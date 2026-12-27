#pragma once
#include <NetworkClient.h>

inline void setNonblocking(int fd) {
#ifdef _WIN32
    u_long on = 1;
    ioctlsocket(fd, FIONBIO, &on);
#else
    fcntl(fd, F_SETFL, O_NONBLOCK);
#endif
}

class NetworkServer {
public:
    NetworkServer(uint16_t port, int backlog) : _port(port), _backlog(backlog) {}
    explicit operator bool() const { return _fd >= 0; }
    void begin() {  // on 127.0.0.1, port + 28000
        int fd = (int)socket(AF_INET, SOCK_STREAM, 0);
#ifndef _WIN32  // on Windows this option would share a port that is in use
        int on = 1;
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
#endif
        sockaddr_in a = {};
        a.sin_family = AF_INET;
        a.sin_port = htons(_port + 28000);
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (bind(fd, (sockaddr *)&a, sizeof(a)) != 0 || listen(fd, _backlog) != 0) {
            fprintf(stderr, "port %d is in use\n", _port + 28000);
            exit(1);
        }
        _fd = fd;
        setNonblocking(fd);
    }
    NetworkClient accept() {
        int fd = (int)::accept(_fd, nullptr, nullptr);
        if (fd >= 0) setNonblocking(fd);
        return NetworkClient(fd);
    }

private:
    uint16_t _port;
    int _backlog, _fd = -1;
};
