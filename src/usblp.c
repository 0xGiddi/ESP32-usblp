/**
 * USB Printer (USBLP) Driver for ESP32 USB Host Mode
 *
 * Supports USB printers using the printer class protocol (07/01/xx)
 * Supports USB printer class GET_DEVICE_ID, GET_PORT_STATUS and SOFT_RESET
 * and generic read/write to BULK endpoints.
 * 
 * TODO:
 *  - Make printer config instanceable, supporting multiple printers.
 *  - Remove USB install code and require user to install.
 *  - Parse IEEE 1284 device ID string to convenient struct.
 *  - usblp_reset_pipes/usblp_clear_halt needed?
 */

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "usb/usb_host.h"
#include "esp_log.h"

#include "usblp.h"

// Global printer config
static usblp_dev_t *g_printer = NULL;


/**
 * Initialize USB printer driver
 * 
 */
esp_err_t usblp_init(void)
{
    esp_err_t ret;

    // Install USB Host Library
    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
   
    ret = usb_host_install(&host_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to install USB host: %s", esp_err_to_name(ret));
        return ret;
    }

    // Allocate printer structure
    g_printer = calloc(1, sizeof(usblp_dev_t));
    if (!g_printer) {
        usb_host_uninstall();
        return ESP_ERR_NO_MEM;
    }

    g_printer->mutex = xSemaphoreCreateMutex();
    if (!g_printer->mutex) {
        free(g_printer);
        usb_host_uninstall();
        return ESP_ERR_NO_MEM;
    }

    g_printer->xfer_done = xSemaphoreCreateBinary();
    if (!g_printer->xfer_done) {
        vSemaphoreDelete(g_printer->mutex);
        free(g_printer);
        usb_host_uninstall();
        return ESP_ERR_NO_MEM;
    }

    // Register USB host client
    const usb_host_client_config_t client_config = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {
            .client_event_callback = usblp_client_event_cb,
            .callback_arg = g_printer,
        },
    };

    ret = usb_host_client_register(&client_config, &g_printer->client_hdl);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register client: %s", esp_err_to_name(ret));
        vSemaphoreDelete(g_printer->xfer_done);
        vSemaphoreDelete(g_printer->mutex);
        free(g_printer);
        usb_host_uninstall();
        return ret;
    }

    ESP_LOGI(TAG, "USB printer driver initialized");
    return ESP_OK;
}

/**
 * Deinitialize USB printer driver
 */
void usblp_deinit(void)
{
    if (g_printer) {
        if (g_printer->dev_hdl) {
            usb_host_device_close(g_printer->client_hdl, g_printer->dev_hdl);
        }
        if (g_printer->client_hdl) {
            usb_host_client_deregister(g_printer->client_hdl);
        }
        if (g_printer->mutex) {
            vSemaphoreDelete(g_printer->mutex);
        }
        if (g_printer->xfer_done) {
            vSemaphoreDelete(g_printer->xfer_done);
        }
        free(g_printer);
        g_printer = NULL;
    }
    usb_host_uninstall();
}

/**
 * Parse device descriptors and find printer endpoints
 */
static esp_err_t usblp_parse_device(usblp_dev_t *dev)
{
    const usb_device_desc_t *dev_desc;
    const usb_config_desc_t *cfg_desc;
   
    esp_err_t ret = usb_host_get_device_descriptor(dev->dev_hdl, &dev_desc);
    if (ret != ESP_OK) return ret;

    ret = usb_host_get_active_config_descriptor(dev->dev_hdl, &cfg_desc);
    if (ret != ESP_OK) return ret;

    // Parse configuration to find printer interface
    int offset = 0;
    const usb_standard_desc_t *desc = (const usb_standard_desc_t *)cfg_desc;
    uint16_t total_len = cfg_desc->wTotalLength;

    while (offset < total_len) {
        desc = (const usb_standard_desc_t *)(((uint8_t *)cfg_desc) + offset);
       
        if (desc->bDescriptorType == USB_B_DESCRIPTOR_TYPE_INTERFACE) {
            const usb_intf_desc_t *intf = (const usb_intf_desc_t *)desc;
           
            if (intf->bInterfaceClass == USB_CLASS_PRINTER &&
                intf->bInterfaceSubClass == USB_SUBCLASS_PRINTER) {
               
                dev->intf_num = intf->bInterfaceNumber;
                dev->bidirectional = (intf->bInterfaceProtocol == USB_PROTOCOL_BIDIRECTIONAL ||
                                     intf->bInterfaceProtocol == USB_PROTOCOL_1284_4);
               
                ESP_LOGI(TAG, "Found printer interface %d, protocol: %s",
                        dev->intf_num,
                        dev->bidirectional ? "bidirectional" : "unidirectional");
               
                // Find endpoints
                int ep_offset = offset + intf->bLength;
                for (int i = 0; i < intf->bNumEndpoints; i++) {
                    const usb_ep_desc_t *ep = (const usb_ep_desc_t *)(((uint8_t *)cfg_desc) + ep_offset);
                   
                    if (ep->bDescriptorType == USB_B_DESCRIPTOR_TYPE_ENDPOINT) {
                        if ((ep->bmAttributes & USB_BM_ATTRIBUTES_XFERTYPE_MASK) == USB_BM_ATTRIBUTES_XFER_BULK) {
                            if (ep->bEndpointAddress & USB_B_ENDPOINT_ADDRESS_EP_DIR_MASK) {
                                // IN endpoint
                                dev->bulk_in_ep = ep->bEndpointAddress;
                                dev->bulk_in_mps = ep->wMaxPacketSize;
                                ESP_LOGI(TAG, "Bulk IN EP: 0x%02x, MPS: %d", dev->bulk_in_ep, dev->bulk_in_mps);
                            } else {
                                // OUT endpoint
                                dev->bulk_out_ep = ep->bEndpointAddress;
                                dev->bulk_out_mps = ep->wMaxPacketSize;
                                ESP_LOGI(TAG, "Bulk OUT EP: 0x%02x, MPS: %d", dev->bulk_out_ep, dev->bulk_out_mps);
                            }
                        }
                        ep_offset += ep->bLength;
                    }
                }
               
                return ESP_OK;
            }
        }
       
        offset += desc->bLength;
    }

    return ESP_ERR_NOT_FOUND;
}

/**
 * Claim printer interface
 */
static esp_err_t usblp_claim_interface(usblp_dev_t *dev)
{
    esp_err_t ret = usb_host_interface_claim(dev->client_hdl, dev->dev_hdl,
                                             dev->intf_num, 0);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to claim interface: %s", esp_err_to_name(ret));
        return ret;
    }

    // Clear endpoint halt conditions
    //usb_host_endpoint_clear(dev->dev_hdl, dev->bulk_out_ep);
    //usb_host_endpoint_clear(dev->dev_hdl, dev->bulk_in_ep);

    ESP_LOGI(TAG, "Claimed interface %d", dev->intf_num);
    return ESP_OK;
}

/**
 * Transfer completion callback
 */
static void usblp_transfer_cb(usb_transfer_t *transfer)
{
    ESP_LOGI(TAG, "Transfer callback! Status: %d, Endpoint: 0x%02X", transfer->status, transfer->bEndpointAddress);
    if (g_printer && g_aprinter->xfer_done) {
        xSemaphoreGive(g_printer->xfer_done);
    }
}

/**
 * Get printer device ID string (IEEE 1284)
 */
esp_err_t usblp_get_device_id(char *buf, size_t buf_size)
{
    if (!g_printer || !g_printer->connected || !buf) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(g_printer->mutex, portMAX_DELAY);

    usb_transfer_t *xfer;
    esp_err_t ret = usb_host_transfer_alloc(8 + buf_size + 2, 0, &xfer);
    if (ret != ESP_OK) {
        xSemaphoreGive(g_printer->mutex);
        return ret;
    }

    xfer->device_handle = g_printer->dev_hdl;
    xfer->bEndpointAddress = 0;
    xfer->callback = usblp_transfer_cb;
    xfer->context = NULL;
    xfer->timeout_ms = USBLP_TIMEOUT_MS;
    xfer->num_bytes = 8 + buf_size + 2;

    usb_setup_packet_t *setup = (usb_setup_packet_t *)xfer->data_buffer;
    setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN |
                          USB_BM_REQUEST_TYPE_TYPE_CLASS |
                          USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    setup->bRequest = USBLP_REQ_GET_DEVICE_ID;
    setup->wValue = 0;
    setup->wIndex = g_printer->intf_num;
    setup->wLength = buf_size + 2;

    ret = usb_host_transfer_submit_control(g_printer->client_hdl, xfer);
    if (ret == ESP_OK) {
        if (xSemaphoreTake(g_printer->xfer_done, pdMS_TO_TICKS(USBLP_TIMEOUT_MS)) == pdTRUE) {
            if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
                uint16_t len = (xfer->data_buffer[8] << 8) | xfer->data_buffer[9];
                len = (len < buf_size) ? len : buf_size - 1;
               
                if (len > 2) {
                    memcpy(buf, &xfer->data_buffer[10], len - 2);
                    buf[len - 2] = '\0';
                    ESP_LOGI(TAG, "Device ID: %s", buf);
                } else {
                    buf[0] = '\0';
                    ESP_LOGW(TAG, "Device ID empty");
                }
            } else {
                ESP_LOGE(TAG, "Transfer failed with status: %d", xfer->status);
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGE(TAG, "Transfer timeout");
            ret = ESP_ERR_TIMEOUT;
        }
    }

    usb_host_transfer_free(xfer);
    xSemaphoreGive(g_printer->mutex);
   
    return ret;
}

/**
 * Get printer port status
 */
esp_err_t usblp_get_status(uint8_t *status)
{
    if (!g_printer || !g_printer->connected || !status) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(g_printer->mutex, portMAX_DELAY);

    usb_transfer_t *xfer;
    esp_err_t ret = usb_host_transfer_alloc(8 + 1, 0, &xfer);
    if (ret != ESP_OK) {
        xSemaphoreGive(g_printer->mutex);
        return ret;
    }

    xfer->device_handle = g_printer->dev_hdl;
    xfer->bEndpointAddress = 0;
    xfer->callback = usblp_transfer_cb;
    xfer->context = NULL;
    xfer->timeout_ms = USBLP_TIMEOUT_MS;
    xfer->num_bytes = 8 + 1;
   
    usb_setup_packet_t *setup = (usb_setup_packet_t *)xfer->data_buffer;
    setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_IN |
                          USB_BM_REQUEST_TYPE_TYPE_CLASS |
                          USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    setup->bRequest = USBLP_REQ_GET_PORT_STATUS;
    setup->wValue = 0;
    setup->wIndex = g_printer->intf_num;
    setup->wLength = 1;

    ret = usb_host_transfer_submit_control(g_printer->client_hdl, xfer);
    if (ret == ESP_OK) {
        if (xSemaphoreTake(g_printer->xfer_done, pdMS_TO_TICKS(USBLP_TIMEOUT_MS)) == pdTRUE) {
            if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
                *status = xfer->data_buffer[8];
               
                ESP_LOGI(TAG, "Status: 0x%02x (Paper: %s, Select: %s, Error: %s)",
                        *status,
                        (*status & USBLP_STATUS_PAPER_EMPTY) ? "Empty" : "OK",
                        (*status & USBLP_STATUS_SELECT) ? "Selected" : "Not selected",
                        (*status & USBLP_STATUS_NOT_ERROR) ? "No error" : "Error");
            } else {
                ESP_LOGE(TAG, "Transfer failed with status: %d", xfer->status);
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGE(TAG, "Transfer timeout");
            ret = ESP_ERR_TIMEOUT;
        }
    }

    usb_host_transfer_free(xfer);
    xSemaphoreGive(g_printer->mutex);
   
    return ret;
}

/**
 * Soft reset printer
 */
esp_err_t usblp_soft_reset(void)
{
    if (!g_printer || !g_printer->connected) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(g_printer->mutex, portMAX_DELAY);

    usb_transfer_t *xfer;
    esp_err_t ret = usb_host_transfer_alloc(8, 0, &xfer);
    if (ret != ESP_OK) {
        xSemaphoreGive(g_printer->mutex);
        return ret;
    }

    xfer->device_handle = g_printer->dev_hdl;
    xfer->bEndpointAddress = 0;
    xfer->callback = usblp_transfer_cb;
    xfer->context = NULL;
    xfer->timeout_ms = USBLP_TIMEOUT_MS;
    xfer->num_bytes = 8;
   
    usb_setup_packet_t *setup = (usb_setup_packet_t *)xfer->data_buffer;
    setup->bmRequestType = USB_BM_REQUEST_TYPE_DIR_OUT |
                          USB_BM_REQUEST_TYPE_TYPE_CLASS |
                          USB_BM_REQUEST_TYPE_RECIP_INTERFACE;
    setup->bRequest = USBLP_REQ_SOFT_RESET;
    setup->wValue = 0;
    setup->wIndex = g_printer->intf_num;
    setup->wLength = 0;

    ret = usb_host_transfer_submit_control(g_printer->client_hdl, xfer);
    if (ret == ESP_OK) {
        if (xSemaphoreTake(g_printer->xfer_done, pdMS_TO_TICKS(USBLP_TIMEOUT_MS)) == pdTRUE) {
            if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
                ESP_LOGI(TAG, "Soft reset completed");
            } else {
                ESP_LOGE(TAG, "Soft reset failed with status: %d", xfer->status);
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGE(TAG, "Transfer timeout");
            ret = ESP_ERR_TIMEOUT;
        }
    }
   
    usb_host_transfer_free(xfer);
    xSemaphoreGive(g_printer->mutex);
   
    return ret;
}

esp_err_t usblp_reset_pipes(void)
{
    if (!g_printer || !g_printer->connected) return ESP_FAIL;

    ESP_LOGI(TAG, "Resetting USB Pipes (Data Toggles)...");


    usb_host_endpoint_clear(g_printer->dev_hdl, g_printer->bulk_out_ep);
    usb_host_endpoint_clear(g_printer->dev_hdl, g_printer->bulk_in_ep);

    return ESP_OK;
}

/**
 * Write data to printer
 */
esp_err_t usblp_write(const uint8_t *data, size_t len, size_t *written)
{
    if (!g_printer || !g_printer->connected || !data) {
        ESP_LOGE(TAG, "Write got bad argument");
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(g_printer->mutex, portMAX_DELAY);

    usb_transfer_t *xfer;
    esp_err_t ret = usb_host_transfer_alloc(len, 0, &xfer);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Write usb_host_transfer_alloc failed %s", esp_err_to_name(ret));
        xSemaphoreGive(g_printer->mutex);
        return ret;
    }

    xfer->device_handle = g_printer->dev_hdl;
    xfer->bEndpointAddress = g_printer->bulk_out_ep;
    xfer->callback = usblp_transfer_cb;
    xfer->context = NULL;
    xfer->timeout_ms = USBLP_TIMEOUT_MS;
    xfer->num_bytes = len;
   
    memcpy(xfer->data_buffer, data, len);

    //ESP_LOGI(TAG, "Submitting bulk OUT: %d bytes to EP 0x%02X", len, g_printer->bulk_out_ep);
    ret = usb_host_transfer_submit(xfer);
    //ESP_LOGI(TAG, "Submit returned: %s", esp_err_to_name(ret));
    if (ret == ESP_OK) {
        if (xSemaphoreTake(g_printer->xfer_done, pdMS_TO_TICKS(USBLP_TIMEOUT_MS)) == pdTRUE) {
            if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
                if (written) {
                    *written = xfer->actual_num_bytes;
                }
            } else {
                ESP_LOGE(TAG, "Transfer failed with status: %d", xfer->status);
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGE(TAG, "Transfer timeout");
            ret = ESP_ERR_TIMEOUT;
        }
    }

    usb_host_transfer_free(xfer);
    xSemaphoreGive(g_printer->mutex);
   
    return ret;
}

/**
 * Read data from printer (for bidirectional printers)
 */
esp_err_t usblp_read(uint8_t *data, size_t len, size_t *read_bytes)
{
    if (!g_printer || !g_printer->connected || !g_printer->bidirectional || !data) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(g_printer->mutex, portMAX_DELAY);

    usb_transfer_t *xfer;
    esp_err_t ret = usb_host_transfer_alloc(len, 0, &xfer);
    if (ret != ESP_OK) {
        xSemaphoreGive(g_printer->mutex);
        return ret;
    }

    xfer->device_handle = g_printer->dev_hdl;
    xfer->bEndpointAddress = g_printer->bulk_in_ep;
    xfer->callback = usblp_transfer_cb;
    xfer->context = NULL;
    xfer->timeout_ms = USBLP_TIMEOUT_MS;
    xfer->num_bytes = len;

    ret = usb_host_transfer_submit(xfer);
    if (ret == ESP_OK) {
        if (xSemaphoreTake(g_printer->xfer_done, pdMS_TO_TICKS(USBLP_TIMEOUT_MS)) == pdTRUE) {
            if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
                memcpy(data, xfer->data_buffer, xfer->actual_num_bytes);
                if (read_bytes) {
                    *read_bytes = xfer->actual_num_bytes;
                }
            } else {
                ESP_LOGE(TAG, "Transfer failed with status: %d", xfer->status);
                ret = ESP_FAIL;
            }
        } else {
            ESP_LOGE(TAG, "Transfer timeout");
            ret = ESP_ERR_TIMEOUT;
        }
    }

    usb_host_transfer_free(xfer);
    xSemaphoreGive(g_printer->mutex);
   
    return ret;
}

static esp_err_t usblp_clear_halt(uint8_t ep_addr)
{
    if (!g_printer || !g_printer->dev_hdl) return ESP_ERR_INVALID_STATE;
   
    usb_transfer_t *xfer;
    esp_err_t ret = usb_host_transfer_alloc(8, 0, &xfer);
    if (ret != ESP_OK) return ret;

    xfer->device_handle = g_printer->dev_hdl;
    xfer->bEndpointAddress = 0;
    xfer->callback = usblp_transfer_cb;
    xfer->context = NULL;
    xfer->timeout_ms = 1000;
    xfer->num_bytes = 8;
   
    usb_setup_packet_t *setup = (usb_setup_packet_t *)xfer->data_buffer;
    setup->bmRequestType = 0x02;  
    setup->bRequest = 0x01;       
    setup->wValue = 0x00;         
    setup->wIndex = ep_addr;
    setup->wLength = 0;

    ret = usb_host_transfer_submit_control(g_printer->client_hdl, xfer);
    if (ret == ESP_OK) {
        xSemaphoreTake(g_printer->xfer_done, pdMS_TO_TICKS(1000));
    }
   
    usb_host_transfer_free(xfer);
    ESP_LOGI(TAG, "Cleared halt on EP 0x%02X", ep_addr);
    return ret;
}


/**
 * USB client event callback
 */
static void usblp_client_event_cb(const usb_host_client_event_msg_t *event_msg, void *arg)
{
    usblp_dev_t *dev = (usblp_dev_t *)arg;
   
    switch (event_msg->event) {
        case USB_HOST_CLIENT_EVENT_NEW_DEV:
            ESP_LOGI(TAG, "New USB device detected");
           
            if (usb_host_device_open(dev->client_hdl, event_msg->new_dev.address,
                                     &dev->dev_hdl) == ESP_OK) {
                dev->dev_addr = event_msg->new_dev.address;
               
                if (usblp_parse_device(dev) == ESP_OK) {
                    if (usblp_claim_interface(dev) == ESP_OK) {
                        dev->connected = true;
                        ESP_LOGI(TAG, "Printer ready");
                    }
                }
            }
            break;
           
        case USB_HOST_CLIENT_EVENT_DEV_GONE:
            ESP_LOGI(TAG, "Device disconnected");
            dev->connected = false;
            if (dev->dev_hdl) {
                usb_host_device_close(dev->client_hdl, dev->dev_hdl);
                dev->dev_hdl = NULL;
            }
            break;
           
        default:
            break;
    }
}

/**
 * Task to handle USB host events
 */
void usblp_host_task(void *arg)
{
    ESP_LOGI(TAG, "USB Host Task Started");
   
    bool has_client = false;

    while (1) {
        uint32_t event_flags;
        usb_host_lib_handle_events(10, &event_flags);

        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_NO_CLIENTS) {
            ESP_LOGD(TAG, "No clients registered");
            has_client = false;
        }
        if (event_flags & USB_HOST_LIB_EVENT_FLAGS_ALL_FREE) {
            ESP_LOGD(TAG, "All devices freed");
        }

        if (g_printer && g_printer->client_hdl) {
            has_client = true;
            usb_host_client_handle_events(g_printer->client_hdl, 0);
        }

        if (!has_client) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}

/**
 * Check if printer is connected
 */
bool usblp_is_connected(void)
{
    return g_printer && g_printer->connected;
}

/* Read until pipes are empty */
void usblp_flush_read(void)
{
    uint8_t buf[64];
    size_t read_len = 0;
    esp_err_t ret;

    ESP_LOGI(TAG, "Flushing Read Pipe...");

    for (int i = 0; i < 5; i++) {
        ret = usblp_read(buf, sizeof(buf), &read_len);
       
        if (ret == ESP_OK && read_len > 0) {
            ESP_LOGW(TAG, "Discarded %d stale bytes from IN pipe", read_len);
        } else {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    ESP_LOGI(TAG, "Read Pipe Flushed.");
}
