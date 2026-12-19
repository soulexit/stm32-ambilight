/*
 * Minimal USB CDC ACM driver for STM32F103
 * Shows up as a virtual COM port on the host (Windows/Linux/Mac)
 */

#include <stdint.h>
#include "usb_cdc.h"

/* ---- USB Peripheral Registers ---- */
#define USB_BASE        0x40005C00UL
#define USB_EPR(n)      (*(volatile uint32_t *)(USB_BASE + (n) * 4))
#define USB_CNTR        (*(volatile uint32_t *)(USB_BASE + 0x40))
#define USB_ISTR        (*(volatile uint32_t *)(USB_BASE + 0x44))
#define USB_DADDR       (*(volatile uint32_t *)(USB_BASE + 0x4C))
#define USB_BTABLE      (*(volatile uint32_t *)(USB_BASE + 0x50))

/* PMA (Packet Memory Area) — 512 bytes, 16-bit access at 32-bit stride */
#define PMA_BASE        0x40006000UL
#define PMA(off)        (*(volatile uint16_t *)(PMA_BASE + (uint32_t)(off) * 2))

/* BDT entries: each EP has 4 half-words (tx_addr, tx_count, rx_addr, rx_count) */
#define BDT_TX_ADDR(ep)  PMA((ep) * 8 + 0)
#define BDT_TX_COUNT(ep) PMA((ep) * 8 + 2)
#define BDT_RX_ADDR(ep)  PMA((ep) * 8 + 4)
#define BDT_RX_COUNT(ep) PMA((ep) * 8 + 6)

/* PMA buffer offsets */
#define EP0_TX_BUF      0x20
#define EP0_RX_BUF      0x60
#define EP1_TX_BUF      0xA0
#define EP2_TX_BUF      0xB0
#define EP2_RX_BUF      0xF0

/* EPnR bit manipulation helpers */
#define EP_RW_MASK      0x070FU  /* EP_TYPE[10:9], EP_KIND[8], EA[3:0] */
#define EP_CTR_KEEP     0x8080U  /* Write 1 to CTR_RX/CTR_TX = don't clear */

/* EP_TYPE values */
#define EP_BULK         0x0000U
#define EP_CONTROL      0x0200U
#define EP_INTERRUPT    0x0600U

/* STAT values */
#define STAT_DISABLED   0
#define STAT_STALL      1
#define STAT_NAK        2
#define STAT_VALID      3

/* RCC */
#define RCC_APB1ENR     (*(volatile uint32_t *)0x4002101CUL)

/* GPIOA */
#define GPIOA_CRH_REG  (*(volatile uint32_t *)0x40010804UL)
#define GPIOA_ODR       (*(volatile uint32_t *)0x4001080CUL)

/* NVIC */
#define NVIC_ISER0      (*(volatile uint32_t *)0xE000E100UL)

/* ---- EP register helpers ---- */

static void ep_set_stat_tx(int ep, uint16_t stat) {
    uint16_t v = USB_EPR(ep);
    USB_EPR(ep) = (v & EP_RW_MASK) | EP_CTR_KEEP
                | ((v & 0x0030U) ^ ((stat & 3U) << 4));
}

static void ep_set_stat_rx(int ep, uint16_t stat) {
    uint16_t v = USB_EPR(ep);
    USB_EPR(ep) = (v & EP_RW_MASK) | EP_CTR_KEEP
                | ((v & 0x3000U) ^ ((stat & 3U) << 12));
}

static void ep_set_stat_txrx(int ep, uint16_t stx, uint16_t srx) {
    uint16_t v = USB_EPR(ep);
    USB_EPR(ep) = (v & EP_RW_MASK) | EP_CTR_KEEP
                | ((v & 0x0030U) ^ ((stx & 3U) << 4))
                | ((v & 0x3000U) ^ ((srx & 3U) << 12));
}

static void ep_clear_ctr_rx(int ep) {
    uint16_t v = USB_EPR(ep);
    USB_EPR(ep) = (v & EP_RW_MASK) | (1U << 7); /* CTR_TX=1 keep, CTR_RX=0 clear */
}

static void ep_clear_ctr_tx(int ep) {
    uint16_t v = USB_EPR(ep);
    USB_EPR(ep) = (v & EP_RW_MASK) | (1U << 15); /* CTR_RX=1 keep, CTR_TX=0 clear */
}

/* ---- PMA read/write ---- */

static void pma_write(uint16_t pma_off, const uint8_t *src, uint16_t len) {
    volatile uint16_t *dst = (volatile uint16_t *)(PMA_BASE + (uint32_t)pma_off * 2);
    for (uint16_t i = 0; i < len; i += 2) {
        uint16_t val = src[i];
        if (i + 1 < len) val |= (uint16_t)src[i + 1] << 8;
        *dst = val;
        dst += 2; /* 32-bit stride */
    }
}

static void pma_read(uint16_t pma_off, uint8_t *dst, uint16_t len) {
    volatile uint16_t *src = (volatile uint16_t *)(PMA_BASE + (uint32_t)pma_off * 2);
    for (uint16_t i = 0; i < len; i += 2) {
        uint16_t val = *src;
        dst[i] = val & 0xFF;
        if (i + 1 < len) dst[i + 1] = (val >> 8) & 0xFF;
        src += 2;
    }
}

/* ---- Ring buffer for received data ---- */
#define RX_BUF_SIZE 1024
static volatile uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head, rx_tail;

static void rx_push(const uint8_t *data, uint16_t len) {
    for (uint16_t i = 0; i < len; i++) {
        uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
        if (next == rx_tail) break; /* full */
        rx_buf[rx_head] = data[i];
        rx_head = next;
    }
}

uint16_t usb_cdc_available(void) {
    return (rx_head - rx_tail + RX_BUF_SIZE) % RX_BUF_SIZE;
}

uint8_t usb_cdc_getc(void) {
    if (rx_head == rx_tail) return 0;
    uint8_t c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
    return c;
}

/* ---- USB Descriptors ---- */

static const uint8_t dev_desc[] = {
    18,         /* bLength */
    0x01,       /* bDescriptorType: DEVICE */
    0x00, 0x02, /* bcdUSB: 2.00 */
    0x02,       /* bDeviceClass: CDC */
    0x02,       /* bDeviceSubClass: ACM */
    0x00,       /* bDeviceProtocol */
    64,         /* bMaxPacketSize0 */
    0x83, 0x04, /* idVendor: 0x0483 (ST) */
    0x40, 0x57, /* idProduct: 0x5740 */
    0x00, 0x02, /* bcdDevice: 2.00 */
    1,          /* iManufacturer */
    2,          /* iProduct */
    3,          /* iSerialNumber */
    1,          /* bNumConfigurations */
};

static const uint8_t cfg_desc[] = {
    /* Configuration */
    9, 0x02, 67, 0, 2, 1, 0, 0x80, 250, /* 500mA */

    /* Interface 0: CDC Control */
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0x01, 0,

    /* CDC Header */
    5, 0x24, 0x00, 0x10, 0x01,

    /* CDC Call Management */
    5, 0x24, 0x01, 0x00, 0x01,

    /* CDC ACM */
    4, 0x24, 0x02, 0x02,

    /* CDC Union */
    5, 0x24, 0x06, 0x00, 0x01,

    /* EP1 IN: Interrupt notification */
    7, 0x05, 0x81, 0x03, 8, 0, 0xFF,

    /* Interface 1: CDC Data */
    9, 0x04, 1, 0, 2, 0x0A, 0x00, 0x00, 0,

    /* EP2 OUT: Bulk */
    7, 0x05, 0x02, 0x02, 64, 0, 0,

    /* EP2 IN: Bulk */
    7, 0x05, 0x82, 0x02, 64, 0, 0,
};

/* String descriptor 0: Language ID */
static const uint8_t str0[] = { 4, 0x03, 0x09, 0x04 };

/* "STM32" */
static const uint8_t str1[] = {
    12, 0x03, 'S',0, 'T',0, 'M',0, '3',0, '2',0
};

/* "Ambilight" */
static const uint8_t str2[] = {
    20, 0x03, 'A',0, 'm',0, 'b',0, 'i',0, 'l',0, 'i',0, 'g',0, 'h',0, 't',0
};

/* "001" */
static const uint8_t str3[] = {
    8, 0x03, '0',0, '0',0, '1',0
};

static const uint8_t *const str_descs[] = { str0, str1, str2, str3 };

/* Default line coding: 115200 8N1 */
static uint8_t line_coding[7] = {
    0x00, 0xC2, 0x01, 0x00,  /* 115200 LE */
    0x00,                     /* 1 stop bit */
    0x00,                     /* no parity */
    0x08,                     /* 8 data bits */
};

/* ---- EP0 control transfer state ---- */
static struct {
    const uint8_t *tx_ptr;
    uint16_t tx_remaining;
    uint8_t  pending_addr;
    uint8_t  wait_status_in;
} ep0;

static volatile uint8_t configured;
static volatile uint8_t tx_busy;
static volatile uint8_t dtr_state;

uint8_t usb_cdc_is_configured(void) { return configured; }
uint8_t usb_cdc_dtr(void) { return dtr_state; }

/* ---- EP0 helpers ---- */

static void ep0_send(const uint8_t *data, uint16_t len, uint16_t max_len) {
    if (len > max_len) len = max_len;
    ep0.tx_ptr = data;
    ep0.tx_remaining = len;

    uint16_t chunk = len > 64 ? 64 : len;
    pma_write(EP0_TX_BUF, data, chunk);
    BDT_TX_COUNT(0) = chunk;
    ep0.tx_ptr += chunk;
    ep0.tx_remaining -= chunk;
    ep_set_stat_tx(0, STAT_VALID);
}

static void ep0_send_zlp(void) {
    BDT_TX_COUNT(0) = 0;
    ep_set_stat_tx(0, STAT_VALID);
}

static void ep0_stall(void) {
    ep_set_stat_txrx(0, STAT_STALL, STAT_STALL);
}

/* ---- Setup packet handler ---- */

static void handle_setup(void) {
    uint8_t setup[8];
    pma_read(EP0_RX_BUF, setup, 8);

    uint8_t  bmReq  = setup[0];
    uint8_t  bReq   = setup[1];
    uint16_t wValue = setup[2] | ((uint16_t)setup[3] << 8);
    uint16_t wIndex = setup[4] | ((uint16_t)setup[5] << 8);
    uint16_t wLen   = setup[6] | ((uint16_t)setup[7] << 8);
    (void)wIndex;

    ep0.pending_addr = 0;
    ep0.wait_status_in = 0;

    /* Standard device requests */
    if ((bmReq & 0x60) == 0x00) {
        switch (bReq) {
        case 0x06: /* GET_DESCRIPTOR */ {
            uint8_t type = wValue >> 8;
            uint8_t idx  = wValue & 0xFF;
            switch (type) {
            case 1: /* DEVICE */
                ep0_send(dev_desc, sizeof(dev_desc), wLen);
                return;
            case 2: /* CONFIGURATION */
                ep0_send(cfg_desc, sizeof(cfg_desc), wLen);
                return;
            case 3: /* STRING */
                if (idx < sizeof(str_descs)/sizeof(str_descs[0])) {
                    ep0_send(str_descs[idx], str_descs[idx][0], wLen);
                    return;
                }
                break;
            case 6: /* DEVICE_QUALIFIER (not supported for FS-only) */
                break;
            }
            ep0_stall();
            return;
        }
        case 0x05: /* SET_ADDRESS */
            ep0.pending_addr = wValue & 0x7F;
            ep0.wait_status_in = 1;
            ep0_send_zlp();
            return;
        case 0x09: /* SET_CONFIGURATION */
            configured = (wValue != 0);
            if (configured) {
                /* EP1: Interrupt IN */
                USB_EPR(1) = EP_INTERRUPT | 1;
                ep_set_stat_tx(1, STAT_NAK);

                /* EP2: Bulk, bidirectional */
                USB_EPR(2) = EP_BULK | 2;
                BDT_TX_ADDR(2) = EP2_TX_BUF;
                BDT_TX_COUNT(2) = 0;
                BDT_RX_ADDR(2) = EP2_RX_BUF;
                BDT_RX_COUNT(2) = 0x8400; /* BL_SIZE=1, NUM_BLOCK=2 → 64 bytes */
                ep_set_stat_txrx(2, STAT_NAK, STAT_VALID);
            }
            ep0_send_zlp();
            return;
        case 0x00: /* GET_STATUS */ {
            static const uint8_t status[2] = {0, 0};
            ep0_send(status, 2, wLen);
            return;
        }
        default:
            break;
        }
    }

    /* CDC class requests */
    if ((bmReq & 0x60) == 0x20) {
        switch (bReq) {
        case 0x20: /* SET_LINE_CODING — host sends 7 bytes */
            ep0.tx_remaining = 0;
            ep0.wait_status_in = 1;
            ep_set_stat_rx(0, STAT_VALID);
            return;
        case 0x21: /* GET_LINE_CODING */
            ep0_send(line_coding, 7, wLen);
            return;
        case 0x22: /* SET_CONTROL_LINE_STATE */
            dtr_state = wValue & 1; /* bit 0 = DTR */
            ep0_send_zlp();
            return;
        }
    }

    ep0_stall();
}

/* ---- Send data to host (EP2 IN) ---- */

void usb_cdc_send(const uint8_t *data, uint16_t len) {
    if (!configured || len == 0) return;
    while (tx_busy) {}
    tx_busy = 1;
    uint16_t chunk = len > 64 ? 64 : len;
    pma_write(EP2_TX_BUF, data, chunk);
    BDT_TX_COUNT(2) = chunk;
    ep_set_stat_tx(2, STAT_VALID);
}

/* ---- USB Interrupt Handler ---- */

void USB_LP_CAN_RX0_IRQHandler(void) {
    uint32_t istr = USB_ISTR;

    /* USB Reset */
    if (istr & (1 << 10)) {
        USB_ISTR = ~(1 << 10);
        configured = 0;
        tx_busy = 0;

        USB_BTABLE = 0;

        /* EP0: Control */
        BDT_TX_ADDR(0) = EP0_TX_BUF;
        BDT_TX_COUNT(0) = 0;
        BDT_RX_ADDR(0) = EP0_RX_BUF;
        BDT_RX_COUNT(0) = 0x8400; /* 64 bytes */
        USB_EPR(0) = EP_CONTROL | 0;
        ep_set_stat_txrx(0, STAT_NAK, STAT_VALID);

        /* EP1: Interrupt IN (notification) */
        BDT_TX_ADDR(1) = EP1_TX_BUF;
        BDT_TX_COUNT(1) = 0;

        USB_DADDR = 0x80; /* EF=1, ADDR=0 */
        return;
    }

    /* Correct Transfer */
    if (istr & (1 << 15)) {
        uint8_t ep = istr & 0x0F;
        uint8_t dir = (istr >> 4) & 1; /* 0=IN(TX), 1=OUT(RX) */

        if (ep == 0) {
            uint16_t epr = USB_EPR(0);

            /* SETUP or OUT */
            if (epr & (1 << 15)) { /* CTR_RX */
                ep_clear_ctr_rx(0);

                if (epr & (1 << 11)) { /* SETUP */
                    handle_setup();
                } else {
                    /* DATA_OUT phase (e.g., SET_LINE_CODING data) */
                    uint16_t count = BDT_RX_COUNT(0) & 0x03FF;
                    if (count == 7) {
                        pma_read(EP0_RX_BUF, line_coding, 7);
                    }
                    if (ep0.wait_status_in) {
                        ep0.wait_status_in = 0;
                        ep0_send_zlp();
                    } else {
                        ep_set_stat_rx(0, STAT_VALID);
                    }
                }
            }

            /* IN completed */
            if (epr & (1 << 7)) { /* CTR_TX */
                ep_clear_ctr_tx(0);

                if (ep0.pending_addr) {
                    USB_DADDR = 0x80 | ep0.pending_addr;
                    ep0.pending_addr = 0;
                }

                if (ep0.tx_remaining > 0) {
                    uint16_t chunk = ep0.tx_remaining > 64 ? 64 : ep0.tx_remaining;
                    pma_write(EP0_TX_BUF, ep0.tx_ptr, chunk);
                    BDT_TX_COUNT(0) = chunk;
                    ep0.tx_ptr += chunk;
                    ep0.tx_remaining -= chunk;
                    ep_set_stat_tx(0, STAT_VALID);
                } else {
                    ep_set_stat_rx(0, STAT_VALID);
                }
            }

        } else if (ep == 2) {
            uint16_t epr = USB_EPR(2);

            /* Data received from host */
            if (epr & (1 << 15)) {
                ep_clear_ctr_rx(2);
                uint16_t count = BDT_RX_COUNT(2) & 0x03FF;
                if (count > 0 && count <= 64) {
                    uint8_t tmp[64];
                    pma_read(EP2_RX_BUF, tmp, count);
                    rx_push(tmp, count);
                }
                ep_set_stat_rx(2, STAT_VALID);
            }

            /* Data sent to host completed */
            if (epr & (1 << 7)) {
                ep_clear_ctr_tx(2);
                tx_busy = 0;
            }
        }
    }

    /* Clear other interrupt flags */
    USB_ISTR = 0;
}

/* ---- Initialization ---- */

void usb_cdc_init(void) {
    /* Force USB disconnect by pulling D+ (PA12) low briefly */
    GPIOA_CRH_REG = (GPIOA_CRH_REG & ~(0xFU << 16)) | (0x3U << 16); /* PA12 output PP 50MHz */
    GPIOA_ODR &= ~(1U << 12); /* PA12 low */
    for (volatile int i = 0; i < 720000; i++) {} /* ~10ms at 72MHz */
    GPIOA_CRH_REG = (GPIOA_CRH_REG & ~(0xFU << 16)) | (0x4U << 16); /* PA12 floating input */

    /* Enable USB clock */
    RCC_APB1ENR |= (1 << 23); /* USBEN */

    /* USB power-on sequence */
    USB_CNTR = 1; /* FRES (force reset) */
    for (volatile int i = 0; i < 72; i++) {} /* >1us */
    USB_CNTR = 0; /* Clear FRES */
    USB_ISTR = 0; /* Clear pending interrupts */

    /* Enable reset and CTR interrupts */
    USB_CNTR = (1 << 10) | (1 << 15); /* RESETM | CTRM */

    /* Enable USB LP IRQ (IRQ 20) */
    NVIC_ISER0 |= (1 << 20);

    rx_head = 0;
    rx_tail = 0;
    configured = 0;
    tx_busy = 0;
}
