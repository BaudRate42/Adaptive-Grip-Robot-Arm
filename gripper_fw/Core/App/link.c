/*
 * link.c - USB CDC text link (see link.h).
 */
#include "link.h"
#include "config.h"
#include "main.h"
#include "usbd_def.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;

/* ring buffers: one writer, one reader, sizes are powers of two */
static uint8_t s_rx[LINK_RX_RING_SIZE];
static volatile uint32_t s_rx_head = 0;   /* written by the USB interrupt */
static volatile uint32_t s_rx_tail = 0;   /* read by the main loop        */

static uint8_t s_tx[LINK_TX_RING_SIZE];
static uint32_t s_tx_head = 0;
static uint32_t s_tx_tail = 0;

static uint8_t s_usb_buf[64];             /* data handed to the USB driver */
static char s_line[LINK_LINE_MAX];
static size_t s_line_len = 0;
static bool s_line_overflow = false;
static uint32_t s_dropped = 0;

void link_init(void)
{
    s_rx_head = s_rx_tail = 0;
    s_tx_head = s_tx_tail = 0;
    s_line_len = 0;
}

void link_rx_isr(const uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++) {
        uint32_t next = (s_rx_head + 1u) & (LINK_RX_RING_SIZE - 1u);
        if (next == s_rx_tail) {
            return;                       /* full: drop the rest */
        }
        s_rx[s_rx_head] = buf[i];
        s_rx_head = next;
    }
}

bool link_read_line(char *out, size_t cap)
{
    while (s_rx_tail != s_rx_head) {
        char ch = (char)s_rx[s_rx_tail];
        s_rx_tail = (s_rx_tail + 1u) & (LINK_RX_RING_SIZE - 1u);

        if (ch == '\r') {
            continue;
        }
        if (ch == '\n') {
            bool good = !s_line_overflow;
            s_line[s_line_len] = '\0';
            size_t n = s_line_len;
            s_line_len = 0;
            s_line_overflow = false;
            if (!good) {
                continue;                 /* line was too long: ignore it */
            }
            if (n >= cap) {
                n = cap - 1u;
            }
            memcpy(out, s_line, n);
            out[n] = '\0';
            return true;
        }
        if (s_line_len < LINK_LINE_MAX - 1u) {
            s_line[s_line_len++] = ch;
        } else {
            s_line_overflow = true;
        }
    }
    return false;
}

static uint32_t tx_free(void)
{
    return (s_tx_tail - s_tx_head - 1u) & (LINK_TX_RING_SIZE - 1u);
}

void link_write(const char *s)
{
    size_t n = strlen(s);
    if (n > tx_free()) {
        s_dropped++;
        return;                           /* keep whole lines only */
    }
    for (size_t i = 0; i < n; i++) {
        s_tx[s_tx_head] = (uint8_t)s[i];
        s_tx_head = (s_tx_head + 1u) & (LINK_TX_RING_SIZE - 1u);
    }
}

void link_writeln(const char *s)
{
    size_t n = strlen(s);
    if (n + 2u > tx_free()) {
        s_dropped++;
        return;
    }
    link_write(s);
    link_write("\r\n");
}

bool link_usb_ready(void)
{
    return hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != NULL;
}

void link_poll(void)
{
    if (s_tx_tail == s_tx_head || !link_usb_ready()) {
        return;
    }
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc->TxState != 0u) {
        return;                           /* previous packet still sending */
    }
    /* up to 63 bytes, so a packet is never exactly 64 bytes long (a full
     * packet would need an extra empty packet to end the transfer)        */
    uint32_t n = 0;
    while (s_tx_tail != s_tx_head && n < sizeof(s_usb_buf) - 1u) {
        s_usb_buf[n++] = s_tx[s_tx_tail];
        s_tx_tail = (s_tx_tail + 1u) & (LINK_TX_RING_SIZE - 1u);
    }
    (void)CDC_Transmit_FS(s_usb_buf, (uint16_t)n);
}

uint32_t link_dropped(void)
{
    return s_dropped;
}
