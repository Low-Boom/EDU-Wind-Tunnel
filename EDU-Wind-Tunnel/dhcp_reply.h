#pragma once
// The DHCP server of the USB network link (usb_net.h): it has one address to give, to the
// computer at the other end of the cable. Free of hardware calls: tools/net_check tests it.
//
// It gives no gateway and no DNS server. With one, the computer could send its internet
// traffic to the board. (The core's own DHCP server gives both.)

#include <cstddef>
#include <cstdint>
#include <cstring>

constexpr size_t kDhcpReplySize = 300;  // the smallest BOOTP message; the options fit

// The reply to the DHCP message in[0..n), or 0 for none. `server`, `host`: the address of
// the board and the one that it gives.
inline size_t dhcpReply(const uint8_t *in, size_t n, const uint8_t server[4], const uint8_t host[4],
                        uint8_t out[kDhcpReplySize]) {
    constexpr size_t kOptions = 240;
    static constexpr uint8_t kCookie[4] = {99, 130, 83, 99};
    enum : uint8_t { DISCOVER = 1, OFFER = 2, REQUEST = 3, ACK = 5, NAK = 6 };
    if (n < kOptions || in[0] != 1 || in[1] != 1 || in[2] != 6 || memcmp(in + 236, kCookie, 4) != 0) {
        return 0;
    }
    uint8_t type = 0;
    const uint8_t *asked = in + 12;  // ciaddr: a host that renews its address
    for (size_t i = kOptions; i < n && in[i] != 255;) {
        if (in[i] == 0) {  // padding
            ++i;
            continue;
        }
        if (i + 2 > n || i + 2 + in[i + 1] > n) {
            return 0;
        }
        const uint8_t code = in[i], len = in[i + 1], *value = in + i + 2;
        if (code == 53 && len == 1) {
            type = *value;
        } else if (code == 50 && len == 4) {
            asked = value;
        } else if (code == 54 && len == 4 && memcmp(value, server, 4) != 0) {
            return 0;  // for another server
        }
        i += 2 + len;
    }
    if (type != DISCOVER && type != REQUEST) {
        return 0;
    }
    const uint8_t reply = type == DISCOVER ? OFFER : memcmp(asked, host, 4) == 0 ? ACK : NAK;

    memset(out, 0, kDhcpReplySize);
    out[0] = 2, out[1] = 1, out[2] = 6;
    memcpy(out + 4, in + 4, 4);     // transaction
    memcpy(out + 10, in + 10, 2);   // flags
    memcpy(out + 28, in + 28, 16);  // the host's MAC address
    memcpy(out + 236, kCookie, 4);
    uint8_t *o = out + kOptions;
    auto option = [&o](uint8_t code, uint8_t len, const uint8_t *value) {
        *o++ = code;
        *o++ = len;
        memcpy(o, value, len);
        o += len;
    };
    option(53, 1, &reply);
    option(54, 4, server);
    if (reply != NAK) {
        static constexpr uint8_t kLease[4] = {0, 1, 0x51, 0x80};  // 1 day, in s
        static constexpr uint8_t kMask[4] = {255, 255, 255, 0};
        memcpy(out + 16, host, 4);
        option(51, 4, kLease);
        option(1, 4, kMask);
    }
    *o = 255;
    return kDhcpReplySize;
}
