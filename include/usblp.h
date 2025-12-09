/**
 * USB Printer (USBLP) Driver Header for ESP32-S3 USB Host Mode
 */

#ifndef USBLP_DRIVER_H
#define USBLP_DRIVER_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "freertos/semphr.h"
#include "usb/usb_host.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TAG "USBLP"

// USB Printer Class Codes
#define USB_CLASS_PRINTER           0x07
#define USB_SUBCLASS_PRINTER        0x01
#define USB_PROTOCOL_UNIDIRECTIONAL 0x01
#define USB_PROTOCOL_BIDIRECTIONAL  0x02
#define USB_PROTOCOL_1284_4         0x03

// Printer Class-Specific Requests
#define USBLP_REQ_GET_DEVICE_ID     0x00
#define USBLP_REQ_GET_PORT_STATUS   0x01
#define USBLP_REQ_SOFT_RESET        0x02

// Port Status bits
#define USBLP_STATUS_PAPER_EMPTY    (1 << 5)
#define USBLP_STATUS_SELECT         (1 << 4)
#define USBLP_STATUS_NOT_ERROR      (1 << 3)

// Transfer timeout
#define USBLP_TIMEOUT_MS            5000

typedef struct {
    usb_host_client_handle_t client_hdl;
    usb_device_handle_t dev_hdl;
    uint8_t dev_addr;
    uint8_t bulk_out_ep;
    uint8_t bulk_in_ep;
    uint16_t bulk_out_mps;
    uint16_t bulk_in_mps;
    uint8_t intf_num;
    bool bidirectional;
    bool connected;
    SemaphoreHandle_t mutex;
    SemaphoreHandle_t xfer_done;
} usblp_dev_t;

esp_err_t usblp_init(void);
void usblp_deinit(void);
static esp_err_t usblp_parse_device(usblp_dev_t *dev);
static esp_err_t usblp_claim_interface(usblp_dev_t *dev);
static void usblp_transfer_cb(usb_transfer_t *transfer);
esp_err_t usblp_get_device_id(char *buf, size_t buf_size);
esp_err_t usblp_get_status(uint8_t *status);
esp_err_t usblp_soft_reset(void);
esp_err_t usblp_reset_pipes(void);
esp_err_t usblp_write(const uint8_t *data, size_t len, size_t *written);
esp_err_t usblp_read(uint8_t *data, size_t len, size_t *read_bytes);
static esp_err_t usblp_clear_halt(uint8_t ep_addr);
static void usblp_client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg);
void usblp_host_task(void *arg);
bool usblp_is_connected(void);
void usblp_flush_read(void);


#ifdef __cplusplus
}
#endif

#endif // USBLP_DRIVER_H

