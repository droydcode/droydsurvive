// All MIT/x11 Licensed Code in this file may be relicensed freely under the GPL
// or LGPL licenses.
//
// driver_esp32_bridge.c — libsurvive driver that receives raw Vive tracker USB
// endpoint data from an ESP32 WiFi bridge (xiao-vive-bridge.ino).
//
// The ESP32 acts as USB host, reads HID interrupt IN data from the tracker's
// endpoints, and forwards it over WiFi UDP with a thin header. This driver
// listens for those packets, creates a SurviveObject, and feeds the raw data
// into libsurvive's existing data processing pipeline (survive_data_cb).
//
// Wire format (ESP32 → Host):
//   [4B magic 'VIVE'] [1B endpoint] [1B interface] [2B data_len]
//   [8B timestamp_us]  [NB raw_data]
//
// Reverse channel (Host → ESP32):
//   [4B magic 'VRPT'] [1B report_id] [1B interface] [2B data_len] [NB data]

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>

#include "os_generic.h"
#include "survive.h"
#include "survive_default_devices.h"
#include "driver_vive.h"

#define ESP32_BRIDGE_PORT 8892
#define ESP32_BRIDGE_MAGIC 0x45564956  // 'VIVE' little-endian
#define ESP32_BRIDGE_VRPT  0x54505256  // 'VRPT' little-endian

// Vive tracker endpoint → libsurvive interface type mapping
// Tracker v1 (PID 0x2022): EP 0x81=IMU, 0x82=Lightcap, 0x83=Buttons
// Tracker v2 (PID 0x2300): same layout
static enum USB_IF_t ep_to_interface(uint8_t ep_addr) {
	switch (ep_addr) {
	case 0x81: return USB_IF_TRACKER0_IMU;
	case 0x82: return USB_IF_TRACKER0_LIGHTCAP;
	case 0x83: return USB_IF_TRACKER0_BUTTONS;
	default:   return USB_IF_TRACKER0_IMU;  // fallback
	}
}

static const char *ep_to_name(uint8_t ep_addr) {
	switch (ep_addr) {
	case 0x81: return "IMU";
	case 0x82: return "Lightcap";
	case 0x83: return "Buttons";
	default:   return "Unknown";
	}
}

struct SurviveDriverESP32Bridge {
	SurviveContext *ctx;
	SurviveObject *so;
	struct SurviveUSBInfo *usbInfo;
	int sock;
	struct sockaddr_in listen_addr;
	struct sockaddr_in bridge_addr;  // ESP32 address (for reverse channel)
	bool bridge_addr_known;

	// Synthetic SurviveUSBInterface for feeding data into survive_data_cb
	SurviveUSBInterface imu_iface;
	SurviveUSBInterface lightcap_iface;
	SurviveUSBInterface buttons_iface;

	uint64_t rx_count;
	uint64_t last_log_time;
};

typedef struct SurviveDriverESP32Bridge SurviveDriverESP32Bridge;

// Send a SET_REPORT command back to the ESP32 bridge
static int esp32_bridge_send_report(SurviveDriverESP32Bridge *driver,
                                     uint8_t report_id, uint8_t iface,
                                     const uint8_t *data, uint16_t data_len) {
	if (!driver->bridge_addr_known || driver->sock < 0) return -1;

	uint8_t pkt[80];
	uint32_t magic = ESP32_BRIDGE_VRPT;
	memcpy(pkt, &magic, 4);
	pkt[4] = report_id;
	pkt[5] = iface;
	memcpy(pkt + 6, &data_len, 2);
	if (data_len > 64) return -1;
	memcpy(pkt + 8, data, data_len);

	sendto(driver->sock, pkt, 8 + data_len, MSG_NOSIGNAL,
	       (struct sockaddr *)&driver->bridge_addr, sizeof(driver->bridge_addr));
	return 0;
}

// Get the appropriate synthetic interface for an endpoint
static SurviveUSBInterface *get_iface_for_ep(SurviveDriverESP32Bridge *driver, uint8_t ep_addr) {
	switch (ep_addr) {
	case 0x81: return &driver->imu_iface;
	case 0x82: return &driver->lightcap_iface;
	case 0x83: return &driver->buttons_iface;
	default:   return &driver->imu_iface;
	}
}

static void init_synthetic_iface(SurviveUSBInterface *iface, SurviveContext *ctx,
                                  SurviveObject *so, struct SurviveUSBInfo *usbInfo,
                                  enum USB_IF_t which, const char *name) {
	memset(iface, 0, sizeof(*iface));
	iface->ctx = ctx;
	iface->assoc_obj = so;
	iface->usbInfo = usbInfo;
	iface->which_interface_am_i = which;
	iface->hname = name;
	iface->cb = survive_data_cb;
	iface->buffer = iface->swap_buffer[0];
}

static void *ESP32Bridge_poll(void *_driver) {
	SurviveDriverESP32Bridge *driver = _driver;
	SurviveContext *ctx = driver->ctx;

	SV_INFO("ESP32 Bridge driver listening on UDP port %d", ESP32_BRIDGE_PORT);

	uint8_t buffer[256];

	for (;;) {
		struct sockaddr_in from_addr;
		socklen_t from_len = sizeof(from_addr);

		ssize_t n = recvfrom(driver->sock, buffer, sizeof(buffer), 0,
		                     (struct sockaddr *)&from_addr, &from_len);
		if (n < 0) {
			if (errno == EINTR) continue;
			SV_WARN("ESP32 Bridge: recvfrom error: %s", strerror(errno));
			break;
		}
		if (n < 16) continue;  // minimum header size

		// Parse header
		uint32_t magic;
		memcpy(&magic, buffer, 4);
		if (magic != ESP32_BRIDGE_MAGIC) continue;

		uint8_t ep_addr = buffer[4];
		// uint8_t ep_iface = buffer[5];  // USB interface number (for multi-tracker)
		uint16_t data_len;
		memcpy(&data_len, buffer + 6, 2);
		int64_t timestamp_us;
		memcpy(&timestamp_us, buffer + 8, 8);

		if (data_len == 0 || data_len > 64 || 16 + data_len > n) continue;

		// Remember bridge address for reverse channel
		if (!driver->bridge_addr_known) {
			driver->bridge_addr = from_addr;
			driver->bridge_addr_known = true;
			SV_INFO("ESP32 Bridge: connected to bridge at %s:%d",
			        inet_ntoa(from_addr.sin_addr), ntohs(from_addr.sin_port));

			// Now that we have the bridge, register the device and send magic
			// enable sequences (if not already done by the ESP32 side)
		}

		// Feed raw data into libsurvive via the synthetic interface
		SurviveUSBInterface *iface = get_iface_for_ep(driver, ep_addr);

		// Copy data into the interface buffer (mimicking USB transfer completion)
		memcpy(iface->buffer, buffer + 16, data_len);
		iface->actual_len = data_len;

		// Convert ESP32 microsecond timestamp to host time
		// For now use host receive time — proper NTP sync would improve this
		uint64_t host_time_us = OGGetAbsoluteTimeUS();

		// Call into libsurvive's data processing (survive_data_cb handles its own locking)
		survive_data_cb(host_time_us, iface);

		driver->rx_count++;

		// Periodic logging
		uint64_t now = OGGetAbsoluteTimeUS();
		if (now - driver->last_log_time > 5000000) {  // every 5 seconds
			SV_INFO("ESP32 Bridge: rx=%llu ep=0x%02X(%s) last_len=%d",
			        (unsigned long long)driver->rx_count, ep_addr,
			        ep_to_name(ep_addr), data_len);
			driver->last_log_time = now;
		}
	}

	return 0;
}

static int ESP32Bridge_close(struct SurviveContext *ctx, void *_driver) {
	SurviveDriverESP32Bridge *driver = _driver;
	if (driver->sock >= 0) {
		close(driver->sock);
		driver->sock = -1;
	}
	free(driver);
	return 0;
}

int DriverRegESP32Bridge(SurviveContext *ctx) {
	SurviveDriverESP32Bridge *driver = SV_CALLOC(sizeof(SurviveDriverESP32Bridge));
	driver->ctx = ctx;
	driver->bridge_addr_known = false;
	driver->rx_count = 0;
	driver->last_log_time = 0;

	SV_INFO("Setting up ESP32 Bridge driver");

	// Create SurviveObject for the bridged tracker
	SurviveObject *so = survive_create_device(ctx, "ESP", driver, "EB0", 0);
	driver->so = so;
	survive_add_object(ctx, so);

	// Register with the Vive driver subsystem so survive_data_cb knows
	// how to parse the endpoint data (tracker v1 by default)
	driver->usbInfo = survive_vive_register_driver(so, 0x28DE, 0x2022);

	// Initialize synthetic USB interfaces
	init_synthetic_iface(&driver->imu_iface, ctx, so, driver->usbInfo,
	                     USB_IF_TRACKER0_IMU, "ESP32-IMU");
	init_synthetic_iface(&driver->lightcap_iface, ctx, so, driver->usbInfo,
	                     USB_IF_TRACKER0_LIGHTCAP, "ESP32-Lightcap");
	init_synthetic_iface(&driver->buttons_iface, ctx, so, driver->usbInfo,
	                     USB_IF_TRACKER0_BUTTONS, "ESP32-Buttons");

	// Set up UDP socket
	driver->sock = socket(AF_INET, SOCK_DGRAM, 0);
	if (driver->sock < 0) {
		SV_WARN("ESP32 Bridge: socket() failed: %s", strerror(errno));
		free(driver);
		return -1;
	}

	// Allow multiple listeners on same port (for dev)
	int reuse = 1;
	setsockopt(driver->sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

	memset(&driver->listen_addr, 0, sizeof(driver->listen_addr));
	driver->listen_addr.sin_family = AF_INET;
	driver->listen_addr.sin_addr.s_addr = htonl(INADDR_ANY);
	driver->listen_addr.sin_port = htons(ESP32_BRIDGE_PORT);

	if (bind(driver->sock, (struct sockaddr *)&driver->listen_addr,
	         sizeof(driver->listen_addr)) < 0) {
		SV_WARN("ESP32 Bridge: bind() failed on port %d: %s",
		        ESP32_BRIDGE_PORT, strerror(errno));
		close(driver->sock);
		free(driver);
		return -1;
	}

	SV_INFO("ESP32 Bridge: bound to UDP port %d, waiting for data...", ESP32_BRIDGE_PORT);

	survive_add_threaded_driver(ctx, driver, "ESP32Bridge", ESP32Bridge_poll, ESP32Bridge_close);
	return 0;
}

REGISTER_LINKTIME(DriverRegESP32Bridge)
