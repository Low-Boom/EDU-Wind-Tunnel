#pragma once
// The few Arduino and ESP32 names that NetLink.cpp needs, on PC sockets.
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <cctype>
#include <strings.h>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef int socklen_t;
#undef errno
#define errno (WSAGetLastError() == WSAEWOULDBLOCK ? EAGAIN : EIO)
#define closesocket_ closesocket
inline int setsockopt(int fd, int level, int name, const int *value, int size) {
    return ::setsockopt((SOCKET)fd, level, name, (const char *)value, size);
}
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#define closesocket_ close
#endif
#include <cerrno>
#ifndef MSG_DONTWAIT
#define MSG_DONTWAIT 0  // the sockets are nonblocking
#endif
#ifndef EWOULDBLOCK
#define EWOULDBLOCK EAGAIN
#endif
#define PROGMEM

inline unsigned long millis() {
    using namespace std::chrono;
    return (unsigned long)duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

struct String : std::string {
    using std::string::string;
};

struct IPAddress {
    String toString() const { return "127.0.0.1"; }
};

class Print {
public:
    virtual ~Print() {}
    virtual size_t write(uint8_t) = 0;
    virtual size_t write(const uint8_t *, size_t) = 0;
    virtual int availableForWrite() { return 0; }
    size_t print(const char *s) { return write((const uint8_t *)s, strlen(s)); }
    size_t print(int n) { return print(std::to_string(n).c_str()); }
    size_t println(const char *s = "") { return print(s) + print("\r\n"); }
};

struct FakeSerial {
    size_t write(const uint8_t *b, size_t n) { return fwrite(b, 1, n, stdout); }
    int availableForWrite() { return 128; }
};
extern FakeSerial Serial;
