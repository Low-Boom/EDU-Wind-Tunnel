#include "UsbNet.h"

#if defined(CONFIG_IDF_TARGET_ESP32P4)

#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT

// Serial uses the chip's USB port in this build, so the port is not free.
namespace usbnet {
bool begin() { return false; }
void service() {}
bool isUsbPeer(const IPAddress &, const IPAddress &) { return false; }
}  // namespace usbnet

#else

#include <errno.h>
#include <string.h>
#include <esp_mac.h>
#include <esp_netif.h>
#include <esp_netif_defaults.h>
#include <esp_private/usb_phy.h>
#include <hal/usb_wrap_ll.h>
#include <lwip/sockets.h>
#include <net/if.h>
#include <tusb.h>
#include "dhcp_reply.h"

namespace {

constexpr uint8_t kBoardIp[4] = {192, 168, 242, 1};
constexpr uint8_t kHostIp[4] = {192, 168, 242, 2};
constexpr uint16_t kMaxFrame = 1514;
constexpr uint8_t kFsPort = 0;          // TinyUSB: 0 = full speed, 1 = high speed
constexpr uint8_t kEpNotify = 0x81, kEpOut = 0x02, kEpIn = 0x82;
constexpr UBaseType_t kTxFrames = 12;   // more than one TCP send window

struct Frame {
    uint16_t len;
    uint8_t data[];
};

QueueHandle_t g_tx = nullptr;           // Frame *, from lwIP to the USB task
esp_netif_t *g_netif = nullptr;
int g_dhcp = -1;
char g_hostMac[13];                     // the computer's side, as USB text

// Called by lwIP. It must not wait for the computer: a frame that does not fit
// is dropped and TCP sends it again.
esp_err_t transmit(void *, void *buffer, size_t len) {
    if (len > kMaxFrame) return ESP_ERR_INVALID_SIZE;
    if (!usbnet::usbForwardAllowed((const uint8_t *)buffer, len, kBoardIp)) return ESP_OK;
    Frame *f = (Frame *)malloc(sizeof(Frame) + len);
    if (!f) return ESP_ERR_NO_MEM;
    f->len = (uint16_t)len;
    memcpy(f->data, buffer, len);
    if (xQueueSend(g_tx, &f, 0) == pdTRUE) return ESP_OK;
    free(f);
    return ESP_ERR_NO_MEM;
}

void freeRx(void *, void *buffer) { free(buffer); }

// The only task that calls TinyUSB, so the stack needs no lock.
void usbTask(void *) {
    for (;;) {
        tud_task_ext(1, false);
        Frame *f;
        while (xQueuePeek(g_tx, &f, 0) == pdTRUE) {
            if (tud_ready()) {
                if (!tud_network_can_xmit(f->len)) break;  // again in 1 ms
                tud_network_xmit(f, 0);                    // copies the frame
            }
            xQueueReceive(g_tx, &f, 0);
            free(f);
        }
    }
}

bool startUsb() {
    usb_phy_config_t config = {};
    config.controller = USB_PHY_CTRL_OTG;
    config.target = USB_PHY_TARGET_INT;
    config.otg_mode = USB_OTG_MODE_DEVICE;
    config.otg_speed = USB_PHY_SPEED_FULL;
    usb_phy_handle_t phy = nullptr;
    if (usb_new_phy(&config, &phy) != ESP_OK) return false;
    // The connector is on GPIO24/25 (PHY 0). By default that PHY belongs to
    // the USB Serial/JTAG unit and the OTG controller has GPIO26/27.
    usb_wrap_ll_phy_select(&USB_WRAP, 0);
    delay(20);  // no pull-up: the computer sees that the Serial/JTAG device is gone

    tusb_rhport_init_t init = {};
    init.role = TUSB_ROLE_DEVICE;
    init.speed = TUSB_SPEED_FULL;
    if (!tusb_init(kFsPort, &init)) return false;
    return xTaskCreate(usbTask, "usbnet", 4096, nullptr, 5, nullptr) == pdPASS;
}

bool startNetif(const uint8_t mac[6]) {
    esp_netif_ip_info_t ip = {};        // no gateway: internet traffic stays off the cable
    memcpy(&ip.ip, kBoardIp, 4);
    IP4_ADDR(&ip.netmask, 255, 255, 255, 0);
    esp_netif_inherent_config_t base = {};
    base.flags = ESP_NETIF_FLAG_AUTOUP;
    base.ip_info = &ip;
    base.if_key = "USB_NCM";
    base.if_desc = "usb";
    base.route_prio = 1;
    esp_netif_driver_ifconfig_t driver = {};
    driver.handle = (void *)1;          // not used, but must not be null
    driver.transmit = transmit;
    driver.driver_free_rx_buffer = freeRx;
    esp_netif_config_t config = {&base, &driver, ESP_NETIF_NETSTACK_DEFAULT_ETH};
    g_netif = esp_netif_new(&config);
    if (!g_netif) return false;
    esp_netif_set_mac(g_netif, const_cast<uint8_t *>(mac));
    esp_netif_action_start(g_netif, nullptr, 0, nullptr);
    return true;
}

// The core's DHCP server names the board as DNS server, which would slow down
// the computer's name lookups. dhcp_reply.h gives only an address.
bool startDhcp() {
    g_dhcp = socket(AF_INET, SOCK_DGRAM, 0);
    if (g_dhcp < 0) return false;
    ifreq device = {};
    int on = 1;
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(67);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    // Bound to the USB interface: never a DHCP server on the Wi-Fi network.
    if (esp_netif_get_netif_impl_name(g_netif, device.ifr_name) == ESP_OK &&
        setsockopt(g_dhcp, SOL_SOCKET, SO_BINDTODEVICE, &device, sizeof(device)) == 0 &&
        setsockopt(g_dhcp, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on)) == 0 &&
        bind(g_dhcp, (sockaddr *)&address, sizeof(address)) == 0) {
        return true;
    }
    close(g_dhcp);
    g_dhcp = -1;
    return false;
}

}  // namespace

// ---- TinyUSB callbacks; the core has weak versions of them ----

extern "C" bool tud_network_recv_cb(const uint8_t *src, uint16_t size) {
    void *copy = g_netif ? malloc(size) : nullptr;
    if (copy) {
        memcpy(copy, src, size);
        esp_netif_receive(g_netif, copy, size, copy);  // frees it through freeRx()
    }
    tud_network_recv_renew();
    return true;
}

extern "C" uint16_t tud_network_xmit_cb(uint8_t *dst, void *ref, uint16_t) {
    const Frame *f = (const Frame *)ref;
    memcpy(dst, f->data, f->len);
    return f->len;
}

extern "C" uint8_t const *tud_descriptor_device_cb(void) {
    static const tusb_desc_device_t device = {
        .bLength = sizeof(tusb_desc_device_t),
        .bDescriptorType = TUSB_DESC_DEVICE,
        .bcdUSB = 0x0200,
        .bDeviceClass = TUSB_CLASS_MISC,
        .bDeviceSubClass = MISC_SUBCLASS_COMMON,
        .bDeviceProtocol = MISC_PROTOCOL_IAD,
        .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
        .idVendor = 0x303A,             // Espressif
        .idProduct = 0x4001,
        .bcdDevice = 0x0100,
        .iManufacturer = 1,
        .iProduct = 2,
        .iSerialNumber = 3,
        .bNumConfigurations = 1,
    };
    return (uint8_t const *)&device;
}

extern "C" uint8_t const *tud_descriptor_configuration_cb(uint8_t) {
    static const uint8_t config[] = {
        TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_NCM_DESC_LEN, 0, 500),
        TUD_CDC_NCM_DESCRIPTOR(0, 2, 3, kEpNotify, 64, kEpOut, kEpIn, 64, kMaxFrame, 50, 0),
    };
    return config;
}

extern "C" uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t) {
    static uint16_t out[33];
    const char *const text[] = {nullptr, "Low-Boom", "EDU Wind Tunnel network", g_hostMac};
    uint8_t n = 1;
    if (index == 0) {
        out[1] = 0x0409;                // English
    } else if (index < 4) {
        for (n = 0; text[index][n] && n < 32; ++n) out[1 + n] = text[index][n];
    } else {
        return nullptr;
    }
    out[0] = (uint16_t)((TUSB_DESC_STRING << 8) | (2 * n + 2));
    return out;
}

namespace usbnet {

bool begin() {
    uint8_t mac[6];
    if (esp_read_mac(mac, ESP_MAC_BASE) != ESP_OK) return false;
    mac[0] = 0x02;                      // locally administered: the computer's side
    snprintf(g_hostMac, sizeof(g_hostMac), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    mac[0] = 0x06;                      // the board's side
    g_tx = xQueueCreate(kTxFrames, sizeof(Frame *));
    esp_netif_init();                   // no effect if the core did it already
    return g_tx && startNetif(mac) && startDhcp() && startUsb();
}

void service() {
    if (g_dhcp < 0) return;
    static uint8_t in[600], out[kDhcpReplySize];
    int n = recv(g_dhcp, in, sizeof(in), MSG_DONTWAIT);
    if (n <= 0) return;
    size_t size = dhcpReply(in, (size_t)n, kBoardIp, kHostIp, out);
    if (!size) return;
    sockaddr_in to = {};
    to.sin_family = AF_INET;
    to.sin_port = htons(68);
    to.sin_addr.s_addr = htonl(INADDR_BROADCAST);
    sendto(g_dhcp, out, size, MSG_DONTWAIT, (sockaddr *)&to, sizeof(to));
}

bool isUsbPeer(const IPAddress &local, const IPAddress &remote) {
    return local == IPAddress(kBoardIp) && remote == IPAddress(kHostIp);
}

}  // namespace usbnet

#endif
#endif
