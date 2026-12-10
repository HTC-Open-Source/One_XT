/*
 * drivers/serial/serial_sc8800g.c
 *
 * Serial driver over SPI for Spreadtrum SC8800G modem
 *
 * Copyright (C) 2011 NVIDIA Corporation
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms of the GNU General Public License as published by the
 * Free Software Foundation; either version 2 of the License, or (at your
 * option) any later version.
 *
 * This program is distributed in the hope that it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License along
 * with this program; if not, write to the Free Software Foundation, Inc.,
 * 51 Franklin Street, Fifth Floor, Boston, MA  02110-1301, USA.
 */

#define DEBUG           1
#define VERBOSE_DEBUG   1

#define ENABLE_SC8800G_HTC_EXT_FUNC

#include <linux/module.h>
#include <linux/serial.h>
#include <linux/serial_core.h>
#include <linux/termios.h>
#include <linux/irq.h>
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/string.h>
#include <linux/gpio.h>
#include <linux/spi/spi.h>
//#include <linux/debugfs.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/serial_sc8800g.h>
#include <linux/kthread.h>
#include <linux/ctype.h>
#include <mach/dma.h>
#include <mach/clk.h>
#include <linux/types.h>	/* for standard types */
#include <linux/wakelock.h>
#include <mach/cable_detect.h>

/* build options */
//#define AP_RTS_REQUEST_IN_TASKLET
/*
 * TODO:
 * Modem still doesn't pull MDM_ALIVE pin in a correct way, we need to workaround
 * for its abnormal behaviors, ask Spreadtrum to fix these issues.
 */
#define MDM_ALIVE_WORKAROUND
#define NO_COLLISION_DETECTION
#define USE_TASKLET 	/* handle bp_rdy# irq bottom half in tasklet */

//#define HAS_GPIO_TRIGGER 	/* has a gpio trigger for driver debugging */
#ifdef HAS_GPIO_TRIGGER
#define TEGRA_GPIO_PE0		32
#define TRIGGER_GPIO_PIN	TEGRA_GPIO_PE0
#endif

/* debugging stuffs */
#define DRIVER_NAME "sc8800g: "
#define LEVEL_VERBOSE   5
#define LEVEL_DEBUG     4
#define LEVEL_INFO      3
#define LEVEL_WARNING   2
#define LEVEL_ERROR     1

static int sc8800g_debug = LEVEL_DEBUG;
module_param(sc8800g_debug, int, S_IRUGO|S_IWUSR);
MODULE_PARM_DESC(sc8800g_debug, "level 0~5");

#ifdef VERBOSE_DEBUG
#define VDBG(fmt, args...) \
	do { \
		if (sc8800g_debug >= LEVEL_VERBOSE) \
		pr_debug(DRIVER_NAME fmt, ## args); \
	} while (0);
#else
#define VDBG(fmt, args...) do {} while (0);
#endif

#ifdef DEBUG
#define DBG(fmt, args...) \
	do { \
		if (sc8800g_debug >= LEVEL_DEBUG) \
		pr_debug(DRIVER_NAME fmt, ## args); \
	} while (0);
#else
#define DBG(fmt, args...) do {} while (0);
#endif

#define INFO(fmt, args...) \
	do { \
		if (sc8800g_debug >= LEVEL_INFO) \
			pr_info(DRIVER_NAME fmt, ## args);\
	} while (0);

#define WARNING(fmt, args...) \
	do { \
		if (sc8800g_debug >= LEVEL_WARNING) \
			pr_warn(DRIVER_NAME fmt, ## args); \
	} while (0);

#define ERROR(fmt, args...) \
	do { \
		if (sc8800g_debug >= LEVEL_ERROR) \
			pr_err(DRIVER_NAME fmt, ## args); \
	} while (0);

#ifdef VERBOSE_DEBUG
static int dumpsize = 0;
module_param(dumpsize, int, S_IRUGO|S_IWUSR);
MODULE_PARM_DESC(dumpsize, "max data length to dump");

static void hexdump(const unsigned char *data, int len)
{
#define DATA_PER_LINE   16
#define CHAR_PER_DATA   3 /* in "%02X " format */
        char linebuf[DATA_PER_LINE*CHAR_PER_DATA + 1];
        int i;
        char *ptr = &linebuf[0];

        if (len > dumpsize)
                len = dumpsize;

        for (i = 0; i < len; i++) {
		if (isprint(data[i]))
			sprintf(ptr, "  %c", data[i]);
		else
			sprintf(ptr, " %02x ", data[i]);
		ptr += CHAR_PER_DATA;
		if (((i + 1) % DATA_PER_LINE) == 0) {
			*ptr = '\0';
			VDBG("%s\n", linebuf);
			ptr = &linebuf[0];
                }
        }

        /* print the last line */
        if (ptr != &linebuf[0]) {
                *ptr = '\0';
                VDBG("%s\n", linebuf);
        }

}
#else
#define hexdump(args...) do {} while (0);
#endif
static void error_hexdump(const unsigned char *data, int len)
{
#define DATA_PER_LINE   16
#define CHAR_PER_DATA   3 /* in "%02X " format */
        char linebuf[DATA_PER_LINE*CHAR_PER_DATA + 1];
        int i;
        char *ptr = &linebuf[0];

        for (i = 0; i < len; i++) {
                sprintf(ptr, " %02x ", data[i]);
                ptr += CHAR_PER_DATA;
                if (((i +1) % DATA_PER_LINE) == 0) {
                        *ptr = '\0';
                        ERROR("%s\n", linebuf);
                        ptr = &linebuf[0];
                }
        }

        /* print the last line */
        if (ptr != &linebuf[0]) {
                *ptr = '\0';
                ERROR("%s\n", linebuf);
        }

}
#ifdef HAS_GPIO_TRIGGER
char trigger_gpio_name[] = "sc8800g_trigger";
static void init_trigger(void)
{
	if (gpio_request(TRIGGER_GPIO_PIN, trigger_gpio_name) < 0) {
		ERROR("[%s] gpio_request failed for %s\n",
			__func__, trigger_gpio_name);
		return;
	}

	/* initially set to output low */
	if (gpio_direction_output(TRIGGER_GPIO_PIN, 0) < 0) {
		ERROR("[%s] gpio_direction_output failed for %s\n",
			__func__, trigger_gpio_name);
		return;
	}

	if (gpio_export(TRIGGER_GPIO_PIN, 1)) {
		ERROR("[%s] gpio_export failed for %s\n",
			__func__, trigger_gpio_name);
		return;
	}
	tegra_gpio_enable(TRIGGER_GPIO_PIN);
}

static void deinit_trigger(void)
{
	tegra_gpio_disable(TRIGGER_GPIO_PIN);
	gpio_unexport(TRIGGER_GPIO_PIN);
	gpio_free(TRIGGER_GPIO_PIN);
}

static inline void pull_trigger(int value)
{
	gpio_set_value(TRIGGER_GPIO_PIN, value);
}
#endif
#define sc8800g_align(len, align)		(((len) + (align) - 1)/(align)) * (align)

#define sc8800g_assert_ap_rts(_pd) do { \
	gpio_set_value(_pd->gpio[AP_RTS].pinnum, 1); \
} while (0)

#define sc8800g_deassert_ap_rts(_pd) do { \
	gpio_set_value(_pd->gpio[AP_RTS].pinnum, 0); \
} while (0)

#define sc8800g_ap_rts_asserted(_pd) \
	(gpio_get_value(_pd->gpio[AP_RTS].pinnum) == 1)

#define sc8800g_assert_ap_rdy(_pd) do { \
	gpio_set_value(_pd->gpio[AP_RDY].pinnum, 0); \
} while (0)

#define sc8800g_deassert_ap_rdy(_pd) do { \
	gpio_set_value(_pd->gpio[AP_RDY].pinnum, 1); \
} while (0)

#define sc8800g_ap_rdy_asserted(_pd) \
	(gpio_get_value(_pd->gpio[AP_RDY].pinnum) == 0)

#define sc8800g_mdm_rdy_asserted(_pd) \
	(gpio_get_value(_pd->gpio[MDM_RDY].pinnum) == 0)

#define sc8800g_mdm_rts_asserted(_pd) \
	(gpio_get_value(_pd->gpio[MDM_RTS].pinnum) == 0)

#ifdef ENRTD
#define sc8800g_assert_mdm_power(_pd) do { \
	gpio_set_value(_pd->gpio[MDM_POWER].pinnum, 1); \
} while (0)

#define sc8800g_deassert_mdm_power(_pd) do { \
	gpio_set_value(_pd->gpio[MDM_POWER].pinnum, 0); \
} while (0)

#define sc8800g_mdm_power_asserted(_pd) \
	(gpio_get_value(_pd->gpio[MDM_POWER].pinnum) == 1)

#define sc8800g_mdm_alive_asserted(_pd) \
	(gpio_get_value(_pd->gpio[MDM_ALIVE].pinnum) == 1)
#endif
#define sc8800g_assert_ap_resend(_pd) do { \
	gpio_set_value(_pd->gpio[AP_RESEND].pinnum, 1); \
} while (0)

#define sc8800g_deassert_ap_resend(_pd) do { \
	gpio_set_value(_pd->gpio[AP_RESEND].pinnum, 0); \
} while (0)

#define sc8800g_ap_resend_asserted(_pd) \
	(gpio_get_value(_pd->gpio[AP_RESEND].pinnum) == 1)

static void sc8800g_show_info(struct sc8800g_mdm_dev *mdv)
{
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;

	INFO("[%s] ap_rts %s, ap_rdy# %s\n", __func__,
		sc8800g_ap_rts_asserted(pdata) ? "asserted" : "de-asserted",
		sc8800g_ap_rdy_asserted(pdata) ? "asserted" : "de-asserted");
	INFO("[%s] mdm_rts# %s, mdm_rdy# %s\n", __func__,
		sc8800g_mdm_rts_asserted(pdata) ? "asserted" : "de-asserted",
		sc8800g_mdm_rdy_asserted(pdata) ? "asserted" : "de-asserted");
#ifdef ENRTD
	INFO("[%s] ap_resend %s, mdm_alive %s\n", __func__,
		sc8800g_ap_resend_asserted(pdata) ? "asserted" : "de-asserted",
		sc8800g_mdm_alive_asserted(pdata) ? "asserted" : "de-asserted");
#endif
	INFO("[%s] flags=0x%lX\n", __func__, mdv->flags);

}

/* local shared */
static DEFINE_MUTEX(dev_mutex);
static struct tty_driver *sc8800g_tty_driver = NULL;
static int tty_registered = 0;

#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
static inline unsigned int sc8800g_checksum( const unsigned char * data_buf, uint buf_size );
static int sc8800g_gpio_print(struct serial_sc8800g_platform_data *pdata);
static int sc8800g_gpio_print_ext(struct serial_sc8800g_platform_data *pdata, int n_gpio);
static int sc8800g_irq_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_IRQ_STATE onoff, struct sc8800g_mdm_dev *mdv);
static int sc8800g_gpio_onoff_ext(struct serial_sc8800g_platform_data *pdata, int n_gpio, MODEM_GPIO_STATE onoff);
static int sc8800g_gpio_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_GPIO_STATE onoff, bool include_power);
static void sc8800g_notify_kobject_release(struct kobject *kobj);
static irqreturn_t sc8800g_irq_crash(int irq, void *data);
static void sc8800g_crash_notify_work_func(struct work_struct *work);
static irqreturn_t sc8800g_irq_mdm_to_ap1(int irq, void *data);
static void sc8800g_mdm_to_ap1_work_func(struct work_struct *work);
static irqreturn_t sc8800g_irq_sim_door(int irq, void *data);
static void sc8800g_sim_door_notify_work_func(struct work_struct *work);
static void sc8800g_usb_plugged_func(int cable_type);
static int sc8800g_power_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_PWR_STATE onoff);
static int sc8800g_htc_ext_func_init(struct sc8800g_mdm_dev *mdv);
static int sc8800g_htc_ext_func_destroy(struct sc8800g_mdm_dev *mdv);
static inline int sc8800g_rx_checksum_valid(struct sc8800g_mdm_dev *mdv);

static struct sc8800g_mdm_dev *sc8800g_mdv = NULL;
static struct wake_lock sc8800g_wakeup_wake_lock;
static int g_sc8800g_usb_status_notifier_init = 0;
#endif

sc8800g_transfer_in_progress_locked(struct sc8800g_mdm_dev *mdv)
{
	BUG_ON(!mdv);
	return (test_bit(FLAG_BP_RTS, &mdv->flags) ||
			test_bit(FLAG_BP_RDY, &mdv->flags));
}

static inline int sc8800g_transfer_in_progress(struct sc8800g_mdm_dev *mdv)
{
	unsigned long flags;
	int in_progress;
	BUG_ON(!mdv);
	spin_lock_irqsave(&mdv->lock, flags);
	in_progress = (test_bit(FLAG_BP_RTS, &mdv->flags) ||
			test_bit(FLAG_BP_RDY, &mdv->flags));
	spin_unlock_irqrestore(&mdv->lock, flags);
	return in_progress;
}

/* renew modem device context */
static void sc8800g_dev_renew(struct sc8800g_mdm_dev *mdv)
{
	WARNING("[%s]\n", __func__);

	/* stop outstanding asynchronous works */
	del_timer(&mdv->bp_rdy_timer);
	del_timer(&mdv->mdm2ap1_timer);
#ifndef AP_RTS_REQUEST_IN_TASKLET
	del_timer(&mdv->ap_rts_request_timer);
#endif
	mdv->flags = 0;
	mdv->rx_look_for_header = 1;
	mdv->rx_retry = 0;
	mdv->last_ap_rts_jiffies = 0;

	mdv->ignore_mdm2ap1 = 1;
	mdv->ignore_mdm_rts = 1;
	mdv->ignore_mdm_rdy = 1;
	mdv->ignore_mdm_alive = 1;

	if (mdv->suspending) {
		INFO("[%s] wake_up suspending handler\n", __func__);
		wake_up(&mdv->continue_suspend);
	}
	if (mdv->tty_closing) {
		INFO("[%s] wake_up tty_closing handler\n", __func__);
		wake_up(&mdv->continue_close);
	}
}

static void sc8800g_spi_tx_complete(void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	packet_header *phead = NULL;
	unsigned long flags;
	unsigned char *c;

	spin_lock_irqsave(&mdv->lock, flags);
	if (!mdv->tx_m.status) {
		DBG("[%s] clear FLAG_BP_RDY\n", __func__);
		clear_bit(FLAG_BP_RDY, &mdv->flags);

		hexdump(mdv->tx_t.tx_buf,  mdv->tx_t.len);
		phead = (packet_header *)mdv->tx_t.tx_buf;
		c = (unsigned char *)mdv->tx_t.tx_buf;
		c += PACKET_HEADER_SIZE;
		mdv->tx_data_len -= phead->length;
		VDBG("[%s] sent %d bytes: 0x%02X 0x%02X ... 0x%02X 0x%02X, tx_data_len=%lu \n",
			__func__, phead->length, c[0], c[1],
			c[phead->length - 2], c[phead->length - 1], mdv->tx_data_len);

#if 0
		if (!(mdv->tx_cirbuf.head == mdv->tx_cirbuf.tail))
			tasklet_schedule(&mdv->ap_rts_tasklet);
#endif
	}
	else {
		ERROR("[%s] spi transfer error, tx_m.status=%d\n",
			__func__, mdv->tx_m.status);
		BUG();
		tasklet_hi_schedule(&mdv->tx_tasklet);
		/* TODO :error handling */
	}
	if (mdv->suspending) {
		INFO("[%s] wake_up suspending handler\n", __func__);
		wake_up(&mdv->continue_suspend);
	}
	if (mdv->tty_closing) {
		INFO("[%s] wake_up tty_closing handler\n", __func__);
		wake_up(&mdv->continue_close);
	}
	mdv->last_ap_rts_jiffies = 0;
	INFO("[%s] de-assert ap_rts\n", __func__);
	sc8800g_deassert_ap_rts(pdata);

	spin_unlock_irqrestore(&mdv->lock, flags);
}

static void sc8800g_tx_tasklet(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	struct sc8800g_mdm_packet *pkt;
	struct circ_buf	*cb; /* a circular buffer */
	int size;
	int copied = 0;
	unsigned char *pktbuf;
	unsigned long flags;
	int pkt_len;
	int origin_cirbuf_tail;
	int ret;

	spin_lock_irqsave(&mdv->lock, flags);

	if (!test_bit(FLAG_BP_RTS, &mdv->flags)) {

		if (timer_pending(&mdv->bp_rdy_timer)) {
			del_timer_sync(&mdv->bp_rdy_timer);
		}

		cb = &mdv->tx_cirbuf;
		pkt = (struct sc8800g_mdm_packet *)mdv->sendbuf;

		pkt->head.tag = HEADER_TAG;
		pkt->head.type = HEADER_TYPE;
		pkt->head.index = 0;
		pkt->head.header_valid = HEADER_INVALID;

		pktbuf = (unsigned char *)pkt->data;

		origin_cirbuf_tail = cb->tail;
		while ((size = CIRC_CNT_TO_END
			(cb->head, cb->tail, SC8800G_TX_BUFSIZE)) > 0) {
			memcpy(pktbuf, cb->buf + cb->tail, size);
			cb->tail = (cb->tail + size) & (SC8800G_TX_BUFSIZE - 1);
			pktbuf += size;
			copied += size;
		}

		if (!copied) {
			clear_bit(FLAG_BP_RDY, &mdv->flags);
			DBG("[%s] nothing to do, clear FLAG_BP_RDY\n", __func__);
			if (sc8800g_ap_rts_asserted(pdata)) {
				INFO("[%s] de-assert ap_rts\n", __func__);
				sc8800g_deassert_ap_rts(pdata);
			}
			spin_unlock_irqrestore(&mdv->lock, flags);
			return; /* nothing to send */
		}

		pkt->head.length = copied;

#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
		pkt->head.header_valid = sc8800g_checksum((const unsigned char *)pkt->data, pkt->head.length);
#endif

		pkt_len = pkt->head.length + PACKET_HEADER_SIZE;
		pkt_len = sc8800g_align(pkt_len, PACKET_TX_ALIGNMENT);
		mdv->tx_t.tx_buf = mdv->sendbuf;
		mdv->tx_t.len = (size_t) pkt_len;
		mdv->tx_t.bits_per_word = SC8800G_TRANSFER_BITS_PER_WORD;
		mdv->tx_t.speed_hz = spi->max_speed_hz;

		VDBG("[%s] pkt->head.length=%d mdv->tx_t.len=%d\n", __func__,
			pkt->head.length, mdv->tx_t.len);

		spi_message_init(&mdv->tx_m);

		mdv->tx_m.context = mdv;
		mdv->tx_m.complete = sc8800g_spi_tx_complete;
		spi_message_add_tail(&mdv->tx_t, &mdv->tx_m);

		if ((ret = spi_async(spi, &mdv->tx_m)) != 0) {
			/* enqueue spi message failed, try later */
			ERROR("[%s] spi_async failed, ret=%d\n", __func__, ret);
			BUG();
			DBG("[%s] clear FLAG_BP_RDY\n", __func__);
			clear_bit(FLAG_BP_RDY, &mdv->flags);
			tasklet_hi_schedule(&mdv->tx_tasklet);
			cb->tail = origin_cirbuf_tail;
		}

	} else {
		/* Actually, this shouldn't happen at all. */
		/* If we got here, it means modem pulls mdm_rts# before rx complete */
		BUG();
	        /* RX currently in transfer, schedule */
                if (printk_ratelimit())
                        DBG("[%s] FLAG_BP_RTS\n", __func__);
                tasklet_hi_schedule(&mdv->tx_tasklet);
	}
	spin_unlock_irqrestore(&mdv->lock, flags);
}

static int sc8800g_tty_rx(struct sc8800g_mdm_dev *mdv, unsigned char *buf, ssize_t len)
{
	struct tty_struct *tty = mdv->tty;
	VDBG("[%s] len=%d\n", __func__, len);
	hexdump(buf, len);

	if (!tty) {
		ERROR("[%s]++: tty is NULL.\n", __func__);
		return -1;
	}

	if(tty_buffer_request_room(tty, len) < len) {
		ERROR("[%s]++: tty_buffer_request_room less than needed.\n", __func__);
		return -1;
	} else {
		tty_insert_flip_string(tty, buf, len);
		tty_flip_buffer_push(tty);
	}

	return 0;
}

static inline int sc8800g_rx_check_header(packet_header *phead)
{
	if ((phead->tag != HEADER_TAG) || (phead->type != HEADER_TYPE)) {
		ERROR("[%s] header not found!\n", __func__);
		goto error_out;
	}
	if (phead->length > MAX_RX_PACKET_LENGTH) {
		ERROR("[%s] packet length invalid!\n", __func__);
		goto error_out;
	}

	return 0;
error_out:
#ifdef HAS_GPIO_TRIGGER
		pull_trigger(1);
#endif
	error_hexdump((unsigned char*)phead, RX_FIRST_PACKET_LENGTH);
	return -1;
}

#define RX_ASSEMBLE
#define SPI_RX_MAX_RETRY	5
static void sc8800g_spi_rx_complete(void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	packet_header *phead = NULL;
	int payload_size;
	int max_payload;
	int head_offset = 0;
	unsigned long flags;

	/* serialized by spi master controller */
	spin_lock_irqsave(&mdv->lock, flags);
	if (mdv->rx_m.status) {
		ERROR("[%s] spi transfer error, rx_m.status=%d\n",
			__func__, mdv->rx_m.status);
		BUG();
		spin_unlock_irqrestore(&mdv->lock, flags);
		return tasklet_hi_schedule(&mdv->rx_tasklet);
		/* TODO: error handling */
	}

	if (mdv->rx_look_for_header) {
		phead = (packet_header *) mdv->recvbuf;
		if (sc8800g_rx_check_header(phead) != 0) {
			BUG_ON(1);
			if (mdv->rx_retry++ < SPI_RX_MAX_RETRY) {
				/* schedule re-send */
				if (!sc8800g_ap_resend_asserted(pdata)) {
					INFO("[%s] assert ap_resend\n", __func__);
					sc8800g_assert_ap_resend(pdata);
					udelay(10);
				}
				goto out;
			} else {
				/* TODO: error handling */
				ERROR("[%s] retried %d times, can't get header!\n",
					__func__, SPI_RX_MAX_RETRY);
				mdv->rx_retry = 0;
				INFO("[%s] de-assert ap_resend\n", __func__);
				sc8800g_deassert_ap_resend(pdata);
				udelay(10);
				goto out;
			}
		}
		mdv->rx_look_for_header = 0;
		mdv->rx_retry = 0;
		mdv->rx_packet_size = phead->length;
#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
		mdv->rx_valid_val = phead->header_valid;
#endif
		if (phead->length >
				(RX_FIRST_PACKET_LENGTH - PACKET_HEADER_SIZE)) {
			/* has to read more from modem */
			payload_size =
				(RX_FIRST_PACKET_LENGTH - PACKET_HEADER_SIZE);
		} else
			payload_size = phead->length;

		mdv->rx_bytes_left = phead->length - payload_size;
		VDBG("[%s] phead->length=%d payload_size=%d\n", __func__,
				phead->length, payload_size);
#ifndef RX_ASSEMBLE
		sc8800g_tty_rx(mdv, mdv->recv.buf + PACKET_HEADER_SIZE,
				payload_size);
#endif
		if (unlikely(sc8800g_ap_resend_asserted(pdata))) {
			INFO("[%s] de-assert ap_resend\n", __func__);
			sc8800g_deassert_ap_resend(pdata);
			udelay(10);
		}
	} else {
		/* reading payload */
		if (mdv->rx_t.len > mdv->rx_bytes_left) {
			/* discard padding */
			mdv->rx_t.len = mdv->rx_bytes_left;
		}
		payload_size = mdv->rx_t.len;
		VDBG("[%s] rx_bytes_left=%d payload_size=%d\n", __func__,
			mdv->rx_bytes_left, payload_size);
		mdv->rx_bytes_left -= payload_size;
#ifndef RX_ASSEMBLE
		sc8800g_tty_rx(mdv, mdv->recv.buf, payload_size);
#endif
		BUG_ON(mdv->rx_bytes_left != 0);
	}

check_for_schedule:
	if (mdv->rx_bytes_left) {
		/* schedule next rx */
		VDBG("[%s] rx_bytes_left=%d, schedule next rx\n",
			__func__, mdv->rx_bytes_left);
		tasklet_hi_schedule(&mdv->rx_tasklet);
		spin_unlock_irqrestore(&mdv->lock, flags);
		return ;
	} else {

#ifdef RX_ASSEMBLE

#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
		sc8800g_rx_checksum_valid(mdv);
#endif

		/* got everything, push to tty core */
		sc8800g_tty_rx(mdv, mdv->recvbuf + PACKET_HEADER_SIZE,
				mdv->rx_packet_size);
#endif
		mdv->rx_packet_size = 0;
		mdv->rx_look_for_header = 1;
#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
		mdv->rx_valid_val = 0;
#endif
	}

out:
	DBG("[%s] clear FLAG_BP_RTS\n", __func__);
	clear_bit(FLAG_BP_RTS, &mdv->flags);
	INFO("[%s] de-assert ap_rdy#\n", __func__);
	sc8800g_deassert_ap_rdy(pdata);
	if (mdv->suspending) {
		INFO("[%s] wake_up suspending handler\n", __func__);
		wake_up(&mdv->continue_suspend);
	}
	if (mdv->tty_closing) {
		INFO("[%s] wake_up tty_closing handler\n", __func__);
		wake_up(&mdv->continue_close);
	}
#if 0 /* schedule ap_rts_tasklet in completion? */
	if (!(mdv->tx_cirbuf.head == mdv->tx_cirbuf.tail))
		tasklet_schedule(&mdv->ap_rts_tasklet);
#endif
	spin_unlock_irqrestore(&mdv->lock, flags);
}

static void sc8800g_rx_tasklet(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *) data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	int temp;
	int ret;
	unsigned long flags;

	spin_lock_irqsave(&mdv->lock, flags);
	if (!test_bit(FLAG_BP_RDY, &mdv->flags)) {
		if (!sc8800g_ap_rdy_asserted(pdata)) {
			INFO("[%s] assert ap_rdy#\n", __func__);
			sc8800g_assert_ap_rdy(pdata);
		} else {
			DBG("[%s] start next rx\n", __func__);
		}
		if (mdv->rx_look_for_header) {
			/* receiving for packet header */
			mdv->rx_t.rx_buf = mdv->recvbuf;
			mdv->rx_t.len = RX_FIRST_PACKET_LENGTH;
		} else {

			/* receiving for trailing data */
#ifdef RX_ASSEMBLE
			temp = mdv->rx_packet_size -
			               mdv->rx_bytes_left +
			               PACKET_HEADER_SIZE;
			if (temp != RX_FIRST_PACKET_LENGTH) {
				ERROR("[%s] temp=%d, mdv->rx_packet_size = %d, "
					"mdv->rx_bytes_left=%d\n", __func__, temp,
					mdv->rx_packet_size, mdv->rx_bytes_left);
			}
			mdv->rx_t.rx_buf =
				&mdv->recvbuf[RX_FIRST_PACKET_LENGTH];
#else
			mdv->rx_t.rx_buf = mdv->recvbuf;
#endif
			if (mdv->rx_bytes_left > RECV_BUFFER_SIZE) {
				ERROR("[%s] jumbo packet? mdv->rx_bytes_left = %d",
					__func__, mdv->rx_bytes_left);
				BUG_ON(1);
			}
			else
				mdv->rx_t.len = (size_t) mdv->rx_bytes_left;
		}

		mdv->rx_t.len
		        = sc8800g_align(mdv->rx_t.len, PACKET_RX_ALIGNMENT);
		mdv->rx_t.bits_per_word = SC8800G_TRANSFER_BITS_PER_WORD;
		mdv->rx_t.speed_hz = spi->max_speed_hz;

		spi_message_init(&mdv->rx_m);

		mdv->rx_m.context = mdv;
		mdv->rx_m.complete = sc8800g_spi_rx_complete;
		spi_message_add_tail(&mdv->rx_t, &mdv->rx_m);

		if ((ret = spi_async(spi, &mdv->rx_m)) != 0) {
			ERROR("[%s] spi_async failed, ret=%d\n", __func__, ret);
			BUG();
			DBG("[%s] clear FLAG_BP_RTS\n", __func__);
			clear_bit(FLAG_BP_RTS, &mdv->flags);
			tasklet_hi_schedule(&mdv->rx_tasklet);
			spin_unlock_irqrestore(&mdv->lock, flags);
			return;
		}

	} else {
		/* Actually, this shouldn't happen at all. */
		/* If we got here, it means modem pulls mdm_rts# before tx complete */
		BUG();
		/* TX currently in transfer, schedule */
		if (printk_ratelimit())
			DBG("[%s] FLAG_BP_RDY\n", __func__);
		tasklet_hi_schedule(&mdv->rx_tasklet);
	}
	spin_unlock_irqrestore(&mdv->lock, flags);
}

/* local functions */
static int sc8800g_tty_open(struct tty_struct *tty, struct file *filp)
{
	struct device *tty_dev;
	struct sc8800g_mdm_dev *mdv;
	unsigned long flags;
	int ret = 0;

	mutex_lock(&dev_mutex);
	VDBG("[%s+]\n", __func__);

	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}

	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);

	mdv = dev_get_drvdata(tty_dev);
	BUG_ON(!mdv);

	spin_lock_irqsave(&mdv->lock, flags);
	if (!mdv->tty_closed) {
		/* has been opened, allow single open only */
		ret = -EBUSY;
		goto spin_unlock;
	}
	mdv->tty_closed = 0;

	if (mdv->power != SC8800G_ON) {
		INFO("[%s] tty opened while modem han't been powered on\n",
			__func__);
	}

	BUG_ON(sc8800g_transfer_in_progress_locked(mdv));
	mdv->tty = tty;
	SC8800G_CIRCBUF_RESET(&mdv->tx_cirbuf);
	mdv->tx_data_len = 0;

spin_unlock:
	spin_unlock_irqrestore(&mdv->lock, flags);

out:
	DBG("[%s-]\n", __func__);
	mutex_unlock(&dev_mutex);
	return ret;
}
#define SC8800G_CLOSE_TIMEOUT	(5*HZ)
static void sc8800g_tty_close(struct tty_struct *tty, struct file *filp)
{
	struct device *tty_dev;
	struct sc8800g_mdm_dev *mdv;
	unsigned long flags;
	int ret;

	mutex_lock(&dev_mutex);
	VDBG("[%s+]\n", __func__);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}

	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);

	mdv = dev_get_drvdata(tty_dev);
	BUG_ON(!mdv);

	spin_lock_irqsave(&mdv->lock, flags);
	mdv->tty = NULL;

	if (!sc8800g_transfer_in_progress_locked(mdv)) {
		spin_unlock_irqrestore(&mdv->lock, flags);
		goto out;
	}
	mdv->tty_closing = 1;
	spin_unlock_irqrestore(&mdv->lock, flags);

	/* either rx or tx is in place, allow the transfer to be completed */
	DBG("[%s] wait for current transfer...\n", __func__);
	ret = wait_event_timeout(mdv->continue_close,
		(!sc8800g_transfer_in_progress(mdv)), SC8800G_CLOSE_TIMEOUT);
	if (!ret) {
		ERROR("[%s] close timeout\n", __func__);
		BUG(); /* shouldn't happened */
	}
	DBG("[%s] transfer completed, continue close\n", __func__);

out:
	mdv->tty_closing = 0;
	mdv->tty_closed = 1;
	VDBG("[%s-]\n", __func__);
	mutex_unlock(&dev_mutex);
}

#define AP_RTS_RETRY_TIMEOUT	(3*HZ) 		/* 3 second timeout */
#define AP_RTS_RETRY_PERIOD	(HZ/1000) 	/* 1ms retry interval */
#ifdef NO_COLLISION_DETECTION

static void sc8800g_ap_rts_request(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;

	if (!test_and_set_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags)) {
		spin_lock_irqsave(&mdv->lock, flags);

		if (mdv->tty_closing) {
			DBG("[%s] mdv->tty_closing, skip\n", __func__);
			goto out;
		}

		if (mdv->tty_closed) {
			DBG("[%s] mdv->tty_closed, skip\n", __func__);
			goto out;
		}

		if (mdv->suspending) {
			DBG("[%s] mdv->suspending, skip\n", __func__);
			goto out;
		}

		if (sc8800g_ap_rts_asserted(pdata)) {
#if defined (PRINT_IN_AP_RTS_REQUEST)
			WARNING("[%s] ap_rts# has been asserted\n", __func__);
#endif
			goto out;
		}

		/* last_ap_rts_jiffies initialization */
		if (!mdv->last_ap_rts_jiffies)
			mdv->last_ap_rts_jiffies = jiffies;
#if 0
		if (sc8800g_ap_rdy_asserted(pdata)) {
#if defined (PRINT_IN_AP_RTS_REQUEST)
			if (printk_ratelimit())
				INFO("[%s] ap_rdy# asserted, skip asserting ap_rts\n", __func__);
#endif
			/* we have a rx in place, try later */
			goto schedule_for_later_exec;
		}
#endif

		/* mdm_rdy should be de-asserted before asserting ap_rts */
		if (sc8800g_mdm_rdy_asserted(pdata)) {
#if defined (PRINT_IN_AP_RTS_REQUEST)
			if (printk_ratelimit())
				INFO("[%s] mdm_rdy# asserted, skip asserting ap_rts\n",
					__func__);
#endif
			/* we have a tx in place, try later */
			goto schedule_for_later_exec;
		}

		/* mdm_rts should be de-asserted before asserting ap_rts */
		if (sc8800g_mdm_rts_asserted(pdata)) {
#if defined (PRINT_IN_AP_RTS_REQUEST)
			if (printk_ratelimit())
				INFO("[%s] mdm_rts# asserted, skip asserting ap_rts\n",
					__func__);
#endif
			/* we have a tx in place, try later */
			goto schedule_for_later_exec;
		}
		sc8800g_assert_ap_rts(pdata);
		INFO("[%s] assert ap_rts\n", __func__);

#ifndef AP_RTS_REQUEST_IN_TASKLET
		/* delete fired timer if there is any */
		if (timer_pending(&mdv->ap_rts_request_timer))
			del_timer_sync(&mdv->ap_rts_request_timer);
#endif
		mdv->last_ap_rts_jiffies = jiffies;

#if 0
		/* fire a timer for mdm_rdy# */
		if (timer_pending(&mdv->bp_rdy_timer))
			del_timer_sync(&mdv->bp_rdy_timer);
		mdv->bp_rdy_timer.expires = (jiffies + BP_RDY_TIMEOUT);
		add_timer(&mdv->bp_rdy_timer);
#else
		mod_timer(&mdv->bp_rdy_timer, jiffies + BP_RDY_TIMEOUT);
#endif
		/* ap_rts asserted successfully */
		goto out;

schedule_for_later_exec:
		if (time_before(jiffies,
			mdv->last_ap_rts_jiffies + AP_RTS_RETRY_TIMEOUT)) {
#ifdef AP_RTS_REQUEST_IN_TASKLET
#if 0
			/* transaction busy, let's schedule in tx/rx completion */
#else
			udelay(10);
			tasklet_schedule(&mdv->ap_rts_tasklet);
#endif
#else
#if 0
			/* fire a timer to check mdm_rdy# later */
			if (timer_pending(&mdv->ap_rts_request_timer))
				del_timer_sync(&mdv->ap_rts_request_timer);
			mdv->ap_rts_request_timer.expires =
					(jiffies + AP_RTS_RETRY_PERIOD);
			add_timer(&mdv->ap_rts_request_timer);
#else
			mod_timer(&mdv->ap_rts_request_timer,
						jiffies + AP_RTS_RETRY_PERIOD);
#endif

#endif
		} else {
			/* TODO: timeout error handling */
			mdv->last_ap_rts_jiffies = 0;
			ERROR("[%s] failed to assert ap_rts in the past %d second(s)\n",
				__func__, AP_RTS_RETRY_TIMEOUT/HZ);
			sc8800g_show_info(mdv);
		}
	} else { /* if (!test_and_set()) */
		ERROR("[%s] skip\n", __func__);
		/* haven't had a lock */
		return;
	}
out:
	clear_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags);
	spin_unlock_irqrestore(&mdv->lock, flags);
	return;
}
#else
static void sc8800g_ap_rts_request(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;

	/* TODO: lock in modem hasn't been powered up */
	if (!test_and_set_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags)) {
		spin_lock_irqsave(&mdv->lock, flags);
		if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
			WARNING("[%s] ap_rts# has been asserted\n", __func__);
			clear_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags);
			spin_unlock_irqrestore(&mdv->lock, flags);
			return;
		}
#if 0
		/* skip asserting if we are in a tx or rx */
		if ((test_bit(FLAG_BP_RTS, &mdv->flags) ||
			(test_bit(FLAG_BP_RDY, &mdv->flags))))
			goto schedule_for_later_exec;
#endif
		/* last_ap_rts_jiffies initialization */
		if (!mdv->last_ap_rts_jiffies)
			mdv->last_ap_rts_jiffies = jiffies;

		/* mdm_rdy should be high before asserting ap_rts */
		if (unlikely(sc8800g_mdm_rdy_asserted(pdata))) {
			if (printk_ratelimit())
				INFO("[%s] mdm_rdy# asserted, skip asserting ap_rts\n",
				__func__);
			goto schedule_for_later_exec;
		}
#if 0
		if (unlikely(test_bit(FLAG_BP_RTS, &mdv->flags))) {
#else
		if (sc8800g_mdm_rts_asserted(pdata)) {
#endif
			if (printk_ratelimit())
				INFO("[%s] mdm_rts# asserted, skip asserting ap_rts\n",
				__func__);
			goto schedule_for_later_exec;
		}

		if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
#if 1
			BUG_ON(1);
#else
			INFO("[%s] de-assert ap_rts\n", __func__);
			sc8800g_deassert_ap_rts(pdata);
			udelay(10); /* TODO: ask Spreadturm for an upper bound */
#endif
		}

		INFO("[%s] assert ap_rts\n", __func__);
		sc8800g_assert_ap_rts(pdata);
		udelay(200);
#if 0
		if (test_bit(FLAG_BP_RTS, &mdv->flags)) {
#else
		if (sc8800g_mdm_rts_asserted(pdata)) {
#endif
		//	if (printk_ratelimit())
			WARNING("[%s] mdm_rts# asserted during asserting ap_rts\n",
				__func__);
			WARNING("[%s] de-asserted\n", __func__);
			sc8800g_deassert_ap_rts(pdata);
			goto schedule_for_later_exec;
		}
#ifndef AP_RTS_REQUEST_IN_TASKLET
		if (timer_pending(&mdv->ap_rts_request_timer))
			del_timer_sync(&mdv->ap_rts_request_timer);
#endif
		mdv->last_ap_rts_jiffies = jiffies;

		if (timer_pending(&mdv->bp_rdy_timer))
			del_timer_sync(&mdv->bp_rdy_timer);
		mdv->bp_rdy_timer.expires = (jiffies + BP_RDY_TIMEOUT);
		add_timer(&mdv->bp_rdy_timer);

		clear_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags);
		spin_unlock_irqrestore(&mdv->lock, flags);
		return;

schedule_for_later_exec:
		if (time_before(jiffies,
			mdv->last_ap_rts_jiffies + AP_RTS_RETRY_TIMEOUT)) {

#ifdef AP_RTS_REQUEST_IN_TASKLET
			/* transaction busy, let's schedule in tx/rx completion */
#if 1
			udelay(10);
			tasklet_schedule(&mdv->ap_rts_tasklet);
#endif
#else
			mdv->ap_rts_request_timer.expires =
						(jiffies + AP_RTS_RETRY_PERIOD);
			if (timer_pending(&mdv->ap_rts_request_timer))
				del_timer_sync(&mdv->ap_rts_request_timer);
			add_timer(&mdv->ap_rts_request_timer);
#endif
		} else {
			/* TODO: timeout error handling */
			mdv->last_ap_rts_jiffies = 0;
			ERROR("[%s] failed to assert ap_rts in the past %d second(s)\n",
				__func__, AP_RTS_RETRY_TIMEOUT/HZ);
			sc8800g_show_info(mdv);
		}

		clear_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags);
		spin_unlock_irqrestore(&mdv->lock, flags);
	} else { /* if (!test_and_set()) */
		ERROR("[%s] skip\n", __func__);
	}
	return;
}
#endif

static int sc8800g_tty_write(struct tty_struct *tty,
					const unsigned char *buf, int count)
{
	struct sc8800g_mdm_dev *mdv;
	unsigned long flags;
	int bs;	/* max available consecutive buffer size */
	struct circ_buf *cb; /* a circular buffer */
	int buffered = 0;
	struct device *tty_dev;

	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);
	mdv = dev_get_drvdata(tty_dev);

	BUG_ON(!mdv);

	if (mdv->power != SC8800G_ON) {
		ERROR("[%s] modem hasn't been powered on, state=%d\n",
			__func__, mdv->power);
		return -ENODEV;
	}

	VDBG("[%s] +count=%d\n", __func__, count);
	cb = &mdv->tx_cirbuf;

	spin_lock_irqsave(&mdv->lock, flags);
	BUG_ON(mdv->tty_closed);
	BUG_ON(mdv->tty_closing);

	if (mdv->suspending) {
		/* ignore write if suspending */
		DBG("[%s] mdv->suspending\n", __func__);
		spin_unlock_irqrestore(&mdv->lock, flags);
		return 0;
	}

	if (mdv->suspended) {
		/* ignore write if suspended, shouldn't happen */
		DBG("[%s] mdv->suspended\n", __func__);
		spin_unlock_irqrestore(&mdv->lock, flags);
		return 0;
	}

	while ((bs = CIRC_SPACE_TO_END(cb->head, cb->tail,
						SC8800G_TX_BUFSIZE)) > 0) {
		bs = (count < bs) ? count : bs;
		memcpy(cb->buf + cb->head, buf, bs);
		cb->head = ((cb->head + bs) & (SC8800G_TX_BUFSIZE - 1));
		buf += bs; /* advance the source */
		buffered += bs;
		count -= bs;
		if (count <= 0)
			break; /* all source buffered */
	}
	mdv->tx_data_len += buffered;
	DBG("[%s] -buffered=%d tx_data_len=%lu &mdv->flags=0x%lX\n",
				__func__, buffered, mdv->tx_data_len, mdv->flags);
	spin_unlock_irqrestore(&mdv->lock, flags);

#ifdef AP_RTS_REQUEST_IN_TASKLET
	tasklet_schedule(&mdv->ap_rts_tasklet);
#else
	sc8800g_ap_rts_request((unsigned long) mdv);
#endif
	return buffered;
}

static int sc8800g_tty_write_room(struct tty_struct *tty)
{
	struct sc8800g_mdm_dev *mdv;
	unsigned long flags;
	struct circ_buf *cb; /* a circular buffer */
	int room;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);
	mdv = dev_get_drvdata(tty_dev);

	if (unlikely(!mdv || !mdv->tx_cirbuf.buf)) {
		ERROR("[%s] missing mdv or mdv->tx_buf.buf\n", __func__);
		room = -ENODEV;
		goto out;
	}

	cb = &mdv->tx_cirbuf;
	spin_lock_irqsave(&mdv->lock, flags);
	room = CIRC_SPACE(cb->head, cb->tail, SC8800G_TX_BUFSIZE);
	spin_unlock_irqrestore(&mdv->lock, flags);
out:
//	VDBG("[%s] write_room %d\n", __func__, room);
	mutex_unlock(&dev_mutex);
	return room;
}

static void sc8800g_tty_flush_buffer(struct tty_struct *tty)
{
	struct sc8800g_mdm_dev *mdv;
	unsigned long flags;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}

	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);
	mdv = dev_get_drvdata(tty_dev);

	DBG("[%s]\n", __func__);
	spin_lock_irqsave(&mdv->lock, flags);
	SC8800G_CIRCBUF_RESET(&mdv->tx_cirbuf);
	mdv->tx_data_len = 0;
	spin_unlock_irqrestore(&mdv->lock, flags);
	mutex_unlock(&dev_mutex);
}

static int sc8800g_tty_chars_in_buffer(struct tty_struct *tty)
{
	int pending_size;
	struct sc8800g_mdm_dev *mdv;
	struct circ_buf *cb; /* a circular buffer */
	unsigned long flags;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);
	mdv = dev_get_drvdata(tty_dev);

	cb = &mdv->tx_cirbuf;
	spin_lock_irqsave(&mdv->lock, flags);
	pending_size = CIRC_CNT(cb->head, cb->tail, SC8800G_TX_BUFSIZE);
	spin_unlock_irqrestore(&mdv->lock, flags);

	VDBG("[%s] pending_size %d\n", __func__, pending_size);
	mutex_unlock(&dev_mutex);
	return pending_size;
}


/* private ioctls need to be communicated to user space */
#define SC8800G_IO_IGNORE_MDM_ALIVE		0x54F0
#define SC8800G_IO_IGNORE_ALL_IRQ		0x54F1
#define SC8800G_IO_IGNORE_ALL_IRQ_BUT_MDM2AP1	0x54F2
#define SC8800G_IO_ENABLE_ALL_IRQ		0x54F3
static int
sc8800g_tty_ioctl(struct tty_struct *tty, unsigned int cmd, unsigned long arg)
{
	struct sc8800g_mdm_dev *mdv;
	int ret = 0;
	unsigned long flags;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	BUG_ON(tty_dev != tty->dev);
	mdv = dev_get_drvdata(tty_dev);

	spin_lock_irqsave(&mdv->lock, flags);
	switch (cmd)
	{
		case SC8800G_IO_IGNORE_MDM_ALIVE:
			DBG("[%s] SC8800G_IO_IGNORE_MDM_ALIVE\n", __func__);
			mdv->ignore_mdm_alive = 1;
			break;

		case SC8800G_IO_IGNORE_ALL_IRQ:
			DBG("[%s] SC8800G_IO_IGNORE_ALL_IRQ\n", __func__);
			mdv->ignore_mdm_alive = 1;
			mdv->ignore_mdm_rts = 1;
			mdv->ignore_mdm_rdy = 1;
			mdv->ignore_mdm2ap1 = 1;
			break;

		case SC8800G_IO_IGNORE_ALL_IRQ_BUT_MDM2AP1:
			DBG("[%s] SC8800G_IO_IGNORE_ALL_IRQ_BUT_MDM2AP1\n", __func__);
			mdv->ignore_mdm_alive = 1;
			mdv->ignore_mdm_rts = 1;
			mdv->ignore_mdm_rdy = 1;
			mdv->ignore_mdm2ap1 = 0;
			/* timeout for mdm2ap1 */
			mod_timer(&mdv->mdm2ap1_timer, jiffies + (HZ));
			break;

		case SC8800G_IO_ENABLE_ALL_IRQ:
			DBG("[%s] SC8800G_IO_ENABLE_ALL_IRQ\n", __func__);
			mdv->ignore_mdm_alive = 0;
			mdv->ignore_mdm_rts = 0;
			mdv->ignore_mdm_rdy = 0;
			mdv->ignore_mdm2ap1 = 0;
			break;

		default:
			VDBG("[%s] unsupported cmd=0x%X\n", __func__, cmd);
			ret = -ENOIOCTLCMD;
			break;

	}
	spin_unlock_irqrestore(&mdv->lock, flags);
	mutex_unlock(&dev_mutex);
	return ret;
}

const struct tty_operations sc8800g_tty_ops = {
	.open = sc8800g_tty_open,
	.close = sc8800g_tty_close,
	.write = sc8800g_tty_write,
	.write_room = sc8800g_tty_write_room,
	.flush_buffer = sc8800g_tty_flush_buffer,
	.chars_in_buffer = sc8800g_tty_chars_in_buffer,
	.ioctl = sc8800g_tty_ioctl,
};

#define SC8800G_POWER_UP_MDM_ALIVE_COUNT	3
static irqreturn_t sc8800g_irq_alive(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;

	VDBG("[%s] mdm_alive %s\n", __func__,
		sc8800g_mdm_alive_asserted(pdata) ? "asserted":"de-asserted");

	if (mdv->ignore_mdm_alive) {
		VDBG("[%s] ignore_mdm_alive\n", __func__);
		goto out;
	}

	switch (mdv->power)
	{
		case SC8800G_POWERING:
			mdv->mdm_alive_cout++;
			if (mdv->mdm_alive_cout ==
					SC8800G_POWER_UP_MDM_ALIVE_COUNT) {
				wake_up(&mdv->power_on_done);
				mdv->mdm_alive_cout = 0;
				mdv->power = SC8800G_ON;
			}
			break;
		case SC8800G_ON:
			ERROR("[%s] modem crash\n", __func__);
			/* TODO: notify user space */
			mdv->power = SC8800G_CRASH;
			break;
		case SC8800G_OFF:
		case SC8800G_CRASH:
			/* shouldn't happen, nothing to do */
			break;
	}
out:
	return IRQ_HANDLED;
}

static irqreturn_t sc8800g_irq_mdm2ap1(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;

	if (mdv->ignore_mdm2ap1) {
		VDBG("[%s] ignore_mdm2ap1\n", __func__);
		goto out;
	}

	switch (mdv->power)
	{
		case SC8800G_CRASH:
		case SC8800G_ON:
			INFO("[%s] de-assert mdm_power\n", __func__);
			sc8800g_deassert_mdm_power(pdata);
			sc8800g_deassert_ap_resend(pdata);
			sc8800g_deassert_ap_rts(pdata);
			sc8800g_deassert_ap_rdy(pdata);
			sc8800g_dev_renew(mdv);
			mdv->power = SC8800G_OFF;
			break;

		case SC8800G_POWERING:
			WARN(1, "got mdm2ap1 while modem powering on\n");
			/* shouldn't happen, nothing to do */
			break;
		case SC8800G_OFF:
			WARN(1, "got mdm2ap1 while modem powered off\n");
			/* shouldn't happen, nothing to do */
			break;
	}

out:
	return IRQ_HANDLED;
}


/*
 * interrupt handler for bp_rdy
 *
 */
static irqreturn_t sc8800g_irq_rdy(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	unsigned long flags;

	spin_lock_irqsave(&mdv->lock, flags);
	VDBG("[%s]\n", __func__);

	/* checks related to power on/off */
	if (mdv->ignore_mdm_rdy) {
		DBG("[%s] ignore_mdm_rdy\n", __func__);
		goto out;
	}

	/* checks related to system power management */
	if(mdv->suspending) {
		DBG("[%s] sc8800g is suspending!\n", __func__);
		goto out;
	}

	/* checks related to open/close */
	if (mdv->tty_closed) {
		/* ignore mdm_rts# if closed */
		DBG("[%s] mdv->closed\n", __func__);
		goto out;
	}

	DBG("[%s] set FLAG_BP_RDY\n", __func__);
	set_bit(FLAG_BP_RDY, &mdv->flags);
	tasklet_hi_schedule(&mdv->tx_tasklet);

out:
	spin_unlock_irqrestore(&mdv->lock, flags);
	return IRQ_HANDLED;
}

static irqreturn_t sc8800g_irq_rts(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;

	spin_lock_irqsave(&mdv->lock, flags);
	VDBG("[%s]\n", __func__);

	/* checks related to power on/off */
	if (mdv->ignore_mdm_rts) {
		DBG("[%s] ignore_mdm_rts\n", __func__);
		goto out;
	}

	/* checks related to system power management */
	if (mdv->suspending) {
		/* ignore mdm_rts# if suspending */
		DBG("[%s] mdv->suspending\n", __func__);
		goto out;
	}

	if (mdv->suspended) {
		mdv->suspended = 0;
		INFO("[%s] remote wake up\n", __func__);
		wake_lock_timeout(&sc8800g_wakeup_wake_lock, (HZ));
	}

	/* checks related to open/close */
	if (mdv->tty_closed) {
		/* ignore mdm_rts# if closed */
		DBG("[%s] mdv->closed\n", __func__);
	}
	if (mdv->tty_closing) {
		/* ignore mdm_rts# if tty_closing */
		DBG("[%s] mdv->tty_closing\n", __func__);
	}
/*
 *  need to allow mdm_rts at closed/closing, otherwise, we will see on next open
 *  TODO: ask modem to clarify
[   98.554908] sc8800g: [sc8800g_rx_check_header] packet length invalid!
[   98.556496] sc8800g:  7f 7e 55 aa 7f 7e 55 aa 68 0a 00 00 00 00 00 00
[   98.557393] sc8800g:  00 ef cd ab f9 0f ef 04 06 69 c6 71 12 9f 3a 47
[   98.558962] sc8800g:  77 fd 50 04 48 08 69 fc 04 7b 9e a7 4b c1 51 bd
[   98.559869] sc8800g:  1f 8c f6 e4 06 95 fd d3 7e 15 b0 41 65 73 54 4d
 */


	DBG("[%s] set FLAG_BP_RTS\n", __func__);
	set_bit(FLAG_BP_RTS, &mdv->flags);
	tasklet_hi_schedule(&mdv->rx_tasklet);
out:
	spin_unlock_irqrestore(&mdv->lock, flags);
	return IRQ_HANDLED;
}

static void sc8800g_bp_rdy_timer_expired(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;


#ifdef HAS_GPIO_TRIGGER
	pull_trigger(1);
#endif
	if (!sc8800g_mdm_rdy_asserted(pdata)) {
		WARNING("[%s] modem didn't acknowledge at_rts in %lu jiffies\n",
			__func__, BP_RDY_TIMEOUT);
		sc8800g_show_info(mdv);
	}
	/* TODO: report to user space and cleanup */
}

static void sc8800g_mdm2ap1_timer_expired(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	if (mdv->power != SC8800G_OFF) {
		INFO("[%s] de-assert mdm_power\n", __func__);
		sc8800g_deassert_mdm_power(pdata);
		sc8800g_deassert_ap_resend(pdata);
		sc8800g_deassert_ap_rts(pdata);
		sc8800g_deassert_ap_rdy(pdata);
		sc8800g_dev_renew(mdv);
		mdv->power = SC8800G_OFF;
	}
}

static ssize_t sc8800g_onoff_show(struct device *dev,
        struct device_attribute *attr, char *buf) {
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	int power_onoff;

	VDBG("[%s]\n", __func__);
	/* check for platform data */
	if (!pdata)
		return -EINVAL;

	if (sc8800g_mdm_power_asserted(pdata))
		power_onoff = 1;
	else
		power_onoff = 0;

	return sprintf(buf, "%d\n", power_onoff);
}

static struct sc8800g_mdm_dev *sc8800g_dev_alloc(struct spi_device *spi)
{
	struct serial_sc8800g_platform_data *pdata;
	void *ret;
	struct sc8800g_mdm_dev *mdv;

	pdata = (struct serial_sc8800g_platform_data *) spi->dev.platform_data;

	mdv = kzalloc(sizeof(struct sc8800g_mdm_dev), GFP_KERNEL);
	if (!mdv) {
		ERROR("[%s] kzalloc mdv failed\n", __func__);
		return ERR_PTR(-ENOMEM);
	}

#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
	sc8800g_mdv = mdv;
#endif

	mdv->spi = spi;
	mdv->pdata = pdata;

	mdv->sendbuf = kzalloc(SEND_BUFFER_SIZE, GFP_KERNEL);
	if (!mdv->sendbuf) {
		ERROR("[%s] kzalloc mdv->sendbuf failed\n", __func__);
		ret = ERR_PTR(-ENOMEM);
		goto alloc_sendbuf_failed;
	}

	mdv->recvbuf = (unsigned char *)kzalloc(RECV_BUFFER_SIZE, GFP_KERNEL);
	if (!mdv->recvbuf) {
		ERROR("[%s] kzalloc mdv->recvbuf failed\n", __func__);
		ret = ERR_PTR(-ENOMEM);
		goto alloc_recvbuf_failed;
	}

	mdv->rts_irq = gpio_to_irq(pdata->gpio[MDM_RTS].pinnum);
#ifndef ENABLE_SC8800G_HTC_EXT_FUNC
	if (request_irq(mdv->rts_irq, sc8800g_irq_rts, IRQF_TRIGGER_FALLING,
			"MODEM RTS", mdv)) {
		ERROR("[%s] request rts_irq failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto request_rts_irq_failed;
	}
#endif
	mdv->rdy_irq = gpio_to_irq(pdata->gpio[MDM_RDY].pinnum);
#ifndef ENABLE_SC8800G_HTC_EXT_FUNC
	if (request_irq(mdv->rdy_irq, sc8800g_irq_rdy, IRQF_TRIGGER_FALLING,
			"MODEM RDY", mdv)) {
		ERROR("[%s] request rdy_irq failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto request_rdy_irq_failed;
	}

	mdv->mdm2ap1_irq = gpio_to_irq(pdata->gpio[MDM_TO_AP1].pinnum);
	if (request_irq(mdv->mdm2ap1_irq, sc8800g_irq_mdm2ap1, IRQF_TRIGGER_FALLING,
		"MODEM TO AP1", mdv)) {
		ERROR("[%s] request poweroff_irq failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto request_mdm2ap1_irq_failed;
	}

	mdv->alive_irq = gpio_to_irq(pdata->gpio[MDM_ALIVE].pinnum);
	if (request_irq(mdv->alive_irq, sc8800g_irq_alive,
		IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING,
		"MODEM ALIVE", mdv)) {
		ERROR("[%s] request alive_irq failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto request_alive_irq_failed;
	}
#endif

	mdv->tx_cirbuf.buf = (unsigned char *)get_zeroed_page(GFP_KERNEL);
	if (!mdv->tx_cirbuf.buf) {
		ERROR("[%s] get_zeroed_page failed\n", __func__);
		ret = ERR_PTR(-ENOMEM);
		goto alloc_tx_cirbuf_failed;
	}
	SC8800G_CIRCBUF_RESET(&mdv->tx_cirbuf);
	mdv->tx_data_len = 0;

	tasklet_init(&mdv->rx_tasklet, sc8800g_rx_tasklet, (unsigned long) mdv);
	tasklet_init(&mdv->tx_tasklet, sc8800g_tx_tasklet, (unsigned long) mdv);
#ifdef AP_RTS_REQUEST_IN_TASKLET
	tasklet_init(&mdv->ap_rts_tasklet, sc8800g_ap_rts_request, (unsigned long) mdv);
#else
	init_timer(&mdv->ap_rts_request_timer);
	mdv->ap_rts_request_timer.data = (unsigned long) mdv;
	mdv->ap_rts_request_timer.function = sc8800g_ap_rts_request;
#endif

	mdv->flags = 0;

	mdv->suspending = 0;
	mdv->suspended = 0;
	mdv->tty_closed = 1;
	mdv->tty_closing = 0;

	mdv->power = SC8800G_OFF;
	mdv->ignore_mdm2ap1 = 1;
	mdv->ignore_mdm_rts = 1;
	mdv->ignore_mdm_rdy = 1;
	mdv->ignore_mdm_alive = 1;

	mdv->rx_look_for_header = 1;
	spin_lock_init(&mdv->lock);

	init_waitqueue_head(&mdv->continue_close);
	init_waitqueue_head(&mdv->continue_suspend);
	init_waitqueue_head(&mdv->power_on_done);

	init_timer(&mdv->bp_rdy_timer);
	mdv->bp_rdy_timer.data = (unsigned long) mdv;
	mdv->bp_rdy_timer.function = sc8800g_bp_rdy_timer_expired;

	init_timer(&mdv->mdm2ap1_timer);
	mdv->mdm2ap1_timer.data = (unsigned long) mdv;
	mdv->mdm2ap1_timer.function = sc8800g_mdm2ap1_timer_expired;

	wake_lock_init(&sc8800g_wakeup_wake_lock,
			WAKE_LOCK_SUSPEND, "sc8800g_wake_lock");
	mdv->last_ap_rts_jiffies = 0;
#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
	sc8800g_htc_ext_func_init(mdv);
#endif
	return mdv;

alloc_tx_cirbuf_failed:
	free_irq(mdv->alive_irq, mdv);
request_alive_irq_failed:
	free_irq(mdv->mdm2ap1_irq, mdv);
request_mdm2ap1_irq_failed:
	free_irq(mdv->rdy_irq, mdv);
request_rdy_irq_failed:
	free_irq(mdv->rts_irq, mdv);
request_rts_irq_failed:
	kfree(mdv->recvbuf);
alloc_recvbuf_failed:
	kfree(mdv->sendbuf);
alloc_sendbuf_failed:
	kfree(mdv);
	return ret;
}

static void sc8800g_dev_free(struct sc8800g_mdm_dev *mdv)
{
	VDBG("[%s]\n", __func__);
	if (mdv) {
		wake_lock_destroy(&sc8800g_wakeup_wake_lock);

		if (timer_pending(&mdv->bp_rdy_timer))
			del_timer_sync(&mdv->bp_rdy_timer);

		if (timer_pending(&mdv->mdm2ap1_timer))
			del_timer_sync(&mdv->mdm2ap1_timer);

		tasklet_kill(&mdv->rx_tasklet);
		tasklet_kill(&mdv->tx_tasklet);
#ifdef AP_RTS_REQUEST_IN_TASKLET
		tasklet_kill(&mdv->ap_rts_tasklet);
#else
		if (timer_pending(&mdv->ap_rts_request_timer))
			del_timer_sync(&mdv->ap_rts_request_timer);
#endif
#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
		sc8800g_htc_ext_func_destroy(mdv);
#else
		free_irq(mdv->rts_irq, mdv);
		free_irq(mdv->rdy_irq, mdv);
		free_irq(mdv->mdm2ap1_irq, mdv);
		free_irq(mdv->alive_irq, mdv);
#endif
		if (mdv->tx_cirbuf.buf) {
			free_page((unsigned long)mdv->tx_cirbuf.buf);
			mdv->tx_cirbuf.buf = NULL;
		}
		kfree(mdv->recvbuf);
		kfree(mdv->sendbuf);
		kfree(mdv);
#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
		sc8800g_mdv = NULL;
#endif
	}
}

#define SC8800G_MDM_POWER_TIMEOUT	(15*HZ)
static int sc8800g_power_on(struct device *dev)
{
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	struct device *tty_dev;
	struct sc8800g_mdm_dev *mdv;
	int ret = 0;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}

	tty_dev = sc8800g_tty_driver->driver_state;
	mdv = dev_get_drvdata(tty_dev);
	if (!mdv)
		BUG();

	VDBG("[%s]\n", __func__);
	if (sc8800g_mdm_power_asserted(pdata)) {
		DBG("[%s] modem has been powered on already.\n", __func__);
		goto out;
	}

#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
	sc8800g_power_onoff(pdata, PWR_ON);
#else//#ifndef ENABLE_SC8800G_HTC_EXT_FUNC
	/* no need to check transfer progress since mdm_power de-asserted */
	sc8800g_deassert_ap_resend(pdata);
	sc8800g_deassert_ap_rts(pdata);
	sc8800g_deassert_ap_rdy(pdata);

	mdv->power = SC8800G_POWERING;
	/* listen to mdm_alive */
	mdv->ignore_mdm_alive = 0;
	/* At last, power on modem. */
	INFO("[%s] assert mdm_power\n", __func__);
	sc8800g_assert_mdm_power(pdata);
	INFO("[%s] wait for modem ready...\n", __func__);
	ret = wait_event_timeout(mdv->power_on_done, mdv->power == SC8800G_ON,
			SC8800G_MDM_POWER_TIMEOUT);
	if (!ret) {
		/* TODO: what can we do ? */
		WARN(1, "modem power on timeout %d seconds\n",
					SC8800G_MDM_POWER_TIMEOUT/HZ);
		ret = -EIO;
		goto out;
	}
	INFO("[%s] modem powered on\n", __func__);
#endif//#ifndef ENABLE_SC8800G_HTC_EXT_FUNC
	mdv->ignore_mdm2ap1 = 0;
	mdv->ignore_mdm_rdy = 0;
	mdv->ignore_mdm_rts = 0;
out:
	mutex_unlock(&dev_mutex);
	return ret;
}

static int sc8800g_power_off(struct device *dev)
{
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	struct device *tty_dev;
	struct sc8800g_mdm_dev *mdv;
	unsigned long flags;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	mdv = dev_get_drvdata(tty_dev);
	BUG_ON(!mdv);

	VDBG("[%s]\n", __func__);
	if (!sc8800g_mdm_power_asserted(pdata)) {
		DBG("[%s] modem has been powered off already.\n", __func__);
		goto out;
	}

	spin_lock_irqsave(&mdv->lock, flags);
#ifdef MDM_ALIVE_WORKAROUND
	sc8800g_power_onoff(pdata, PWR_OFF);
#endif
#ifndef MDM_ALIVE_WORKAROUND
	sc8800g_deassert_ap_resend(pdata);
	sc8800g_deassert_ap_rts(pdata);
	sc8800g_deassert_ap_rdy(pdata);
	sc8800g_deassert_mdm_power(pdata);
#endif

	sc8800g_dev_renew(mdv);
	mdv->power = SC8800G_OFF;
	spin_unlock_irqrestore(&mdv->lock, flags);
out:
	mutex_unlock(&dev_mutex);
	return 0;
}

static ssize_t sc8800g_onoff_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count) {
	int ret;
	int power_onoff;

	VDBG("[%s]\n", __func__);

	if (sscanf(buf, "%d", &power_onoff) != 1)
		return -EINVAL;

	if (power_onoff == 0)
		ret = sc8800g_power_off(dev);
	else if (power_onoff == 1)
		ret = sc8800g_power_on(dev);
	else
		return -EINVAL;

	if (ret)
		return ret;
	else
		return count;
}
static DEVICE_ATTR(onoff_v2, S_IRUSR | S_IWUSR | S_IRGRP,
	sc8800g_onoff_show, sc8800g_onoff_store);

static int sc8800g_create_sysfs_attrs(struct device *dev) {

	VDBG("[%s]", __func__);

	return device_create_file(dev, &dev_attr_onoff_v2);
}

static void sc8800g_remove_sysfs_attrs(struct device *dev) {

	VDBG("[%s]", __func__);

	device_remove_file(dev, &dev_attr_onoff_v2);
}

static int sc8800g_gpio_init(struct serial_sc8800g_platform_data *pdata)
{
	struct sc8800g_gpio *gpio;
	int i;
	bool True = (1 == 1);
	/*initial gpio setting*/
	for (i = 0; i < SC8800G_GPIO_MAX; i++) {
		gpio = &pdata->gpio[i];

		VDBG("[%s] i=%d, name=%s, num=%d, type=%d\n",
			__func__, i, gpio->name, gpio->pinnum, gpio->type );

		if ( (!gpio->name) || (!strlen(gpio->name))) {
			ERROR("[%s] invalid name for gpio %d\n", __func__, i);
			return -1;
		}

		if ((gpio->type != INPUT_PIN) && (gpio->type != OUTPUT_PIN)) {
			ERROR("[%s] invalid gpio pin type for %s\n", __func__, gpio->name);
			return -1;
		}

		if (gpio_request(gpio->pinnum, gpio->name) < 0) {
			ERROR("[%s] gpio_request failed for %s\n", __func__, gpio->name);
			return -1;
		}

		if (gpio->type == INPUT_PIN) {
			if (gpio_direction_input(gpio->pinnum) < 0) {
				ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
				return -1;
			}
		}

		if (gpio->type == OUTPUT_PIN) {
			if (gpio_direction_output(gpio->pinnum,
				gpio->init_output) < 0) {
				ERROR("[%s] gpio_direction_output failed for %s\n", __func__, gpio->name);
				return -1;
			}
			if (gpio_export(gpio->pinnum, True)) {
				ERROR("[%s] gpio_export failed for %s\n", __func__, gpio->name);
				return -1;
			}
		}

		tegra_gpio_enable(gpio->pinnum);
	}
	return 0;
}

static void sc8800g_gpio_deinit(struct serial_sc8800g_platform_data *pdata)
{
	struct sc8800g_gpio *gpio;
	int i;

	for (i = 0; i < SC8800G_GPIO_MAX; i++) {
		gpio = &pdata->gpio[i];

		VDBG("[%s] i=%d, name=%s, num=%d, type=%d\n",
			__func__, i, gpio->name, gpio->pinnum, gpio->type );

		if ( (!gpio->name) || (!strlen(gpio->name))) {
			ERROR("[%s] invalid name for gpio %d\n", __func__, i);
			continue;
		}

		if ((gpio->type != INPUT_PIN) && (gpio->type != OUTPUT_PIN)) {
			ERROR("[%s] invalid gpio pin type for %s\n", __func__, gpio->name);
			continue;
		}

		tegra_gpio_disable(gpio->pinnum);
		gpio_free(gpio->pinnum);
	}
}

static int sc8800g_tty_register(void)
{
	int ret;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);

	if (sc8800g_tty_driver) {
		WARNING("[%s] sc8800g_tty_driver has been allocated\n", __func__);
		mutex_unlock(&dev_mutex);
		return 0;
	}
	/* support only one modem */
	sc8800g_tty_driver = alloc_tty_driver(1);
	if (!sc8800g_tty_driver) {
		ERROR("[%s] alloc_tty_driver failed\n", __func__);
		ret =  -ENOMEM;
		goto alloc_tty_failed;
	}
	VDBG("[%s] alloc_tty_driver done\n", __func__);

	sc8800g_tty_driver->owner = THIS_MODULE;
	sc8800g_tty_driver->driver_name = "sc8800g_tty_driver";
	sc8800g_tty_driver->name = "ttySC";
	sc8800g_tty_driver->major = 0;
	sc8800g_tty_driver->minor_start = 0;
	sc8800g_tty_driver->type = TTY_DRIVER_TYPE_SERIAL;
	sc8800g_tty_driver->subtype = SERIAL_TYPE_NORMAL;
	sc8800g_tty_driver->init_termios = tty_std_termios;
	sc8800g_tty_driver->init_termios.c_iflag = 0;
	sc8800g_tty_driver->init_termios.c_oflag = 0;
	sc8800g_tty_driver->init_termios.c_lflag = 0;
	sc8800g_tty_driver->flags = TTY_DRIVER_RESET_TERMIOS |
		TTY_DRIVER_REAL_RAW | TTY_DRIVER_DYNAMIC_DEV;

		tty_set_operations(sc8800g_tty_driver, &sc8800g_tty_ops);
	VDBG("[%s] tty_set_operations done\n", __func__);

	if ((ret = tty_register_driver(sc8800g_tty_driver)) != 0) {
		ERROR("[%s] tty_register_driver failed\n", __func__);
		goto tty_register_driver_failed;
	}
	VDBG("[%s] tty_register_driver done\n", __func__);

	tty_dev = tty_register_device(sc8800g_tty_driver, 0, NULL);
	if (IS_ERR(tty_dev)) {
		ERROR("[%s] tty_register_device failed\n", __func__);
		ret = PTR_ERR(tty_dev);
		goto tty_register_device_failed;
	}
	sc8800g_tty_driver->driver_state = tty_dev;
	VDBG("[%s] tty_register_device done\n", __func__);

	dev_set_drvdata(tty_dev, NULL);
	VDBG("[%s] tty_registered\n", __func__);

	mutex_unlock(&dev_mutex);
	return 0;

tty_register_device_failed:
	tty_unregister_driver(sc8800g_tty_driver);
tty_register_driver_failed:
	put_tty_driver(sc8800g_tty_driver);
alloc_tty_failed:
	sc8800g_tty_driver = NULL;
	mutex_unlock(&dev_mutex);
	return ret;
}

static void sc8800g_tty_unregister(void)
{
	mutex_lock(&dev_mutex);

	if (!sc8800g_tty_driver) {
		WARNING("[%s] sc8800g_tty_driver hasn't been allocated\n", __func__);
		goto out;
	}

	tty_unregister_device(sc8800g_tty_driver, 0);
	tty_unregister_driver(sc8800g_tty_driver);
	put_tty_driver(sc8800g_tty_driver);
	sc8800g_tty_driver = NULL;
out:
	mutex_unlock(&dev_mutex);
	return;
}

static int __devinit sc8800g_probe(struct spi_device *spi)
{
	struct serial_sc8800g_platform_data *pdata;
	struct sc8800g_mdm_dev *mdv;
	struct device *tty_dev;
	int ret;

#ifdef HAS_GPIO_TRIGGER
	init_trigger();
#endif

	pdata = (struct serial_sc8800g_platform_data *)spi->dev.platform_data;
	if (!pdata) {
		ERROR("[%s] missing platform data\n", __func__);
		return -ENODEV;
	}
	VDBG("[%s] got serial_sc8800g_platform_data\n", __func__);

	spi->bits_per_word = SC8800G_TRANSFER_BITS_PER_WORD;
	if ((ret = spi_setup(spi)) < 0) {
		ERROR("[%s] spi_setup failed\n", __func__);
		/* propagate error code */
		return ret;
	}
	VDBG("[%s] spi_setup done\n", __func__);

	if (sc8800g_gpio_init(pdata) < 0) {
		ERROR("[%s] sc8800g_gpio_init failed\n", __func__);
		return -EBUSY;
	}
	VDBG("[%s] sc8800g_gpio_init done\n", __func__);

	if ((ret = sc8800g_tty_register()) < 0) {
		ERROR("[%s] sc8800g_tty_register failed\n", __func__);
		goto tty_register_failed;
	}

	mdv = sc8800g_dev_alloc(spi);
	if (IS_ERR(mdv)) {
		ERROR("[%s] sc8800g_dev_alloc failed\n", __func__);
		ret = PTR_ERR(mdv);
		goto mdv_alloc_failed;
	}
	VDBG("[%s] sc8800g_dev_alloc done\n", __func__);

	tty_dev = sc8800g_tty_driver->driver_state;

	/* install modem device context */
	dev_set_drvdata(tty_dev, mdv);

	if ((ret = sc8800g_create_sysfs_attrs(&spi->dev)) != 0) {
		ERROR("[%s] sc8800g_create_sysfs_attrs failed\n", __func__);
		goto creat_sysfs_failed;
	}

#ifdef ENRTD
#ifdef MDM_ALIVE_WORKAROUND
	mdv->ignore_mdm_alive = 1;
	mdv->ignore_mdm2ap1 = 1;
	mdv->ignore_mdm_rdy = 1;
	mdv->ignore_mdm_rts = 1;

#ifndef ENABLE_SC8800G_HTC_EXT_FUNC
	/* need a power cycle to make modem pull mdm_alive */
	INFO("[%s] MDM_ALIVE_WORKAROUND assert mdm_power\n", __func__);
	sc8800g_assert_mdm_power(pdata);
	msleep(1);
	INFO("[%s] MDM_ALIVE_WORKAROUND de-assert mdm_power\n", __func__);
	sc8800g_deassert_mdm_power(pdata);
	msleep(1);
#endif
#endif
#endif//ENABLE_SC8800G_HTC_EXT_FUNC
	sc8800g_power_on(&spi->dev);

	return 0;

creat_sysfs_failed:
	sc8800g_dev_free(mdv);
mdv_alloc_failed:
	sc8800g_tty_unregister();
tty_register_failed:
	sc8800g_gpio_deinit(pdata);
	return ret;
}

static int sc8800g_remove(struct spi_device *spi)
{
	struct serial_sc8800g_platform_data *pdata;
	struct device *tty_dev;
	struct sc8800g_mdm_dev *mdv;
	VDBG("[%s]\n", __func__);
	pdata = (struct serial_sc8800g_platform_data *)spi->dev.platform_data;

	if (!pdata) {
		ERROR("[%s] missing platform data\n", __func__);
		return -ENODEV;
	}
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	mdv = dev_get_drvdata(tty_dev);

	sc8800g_power_off(&spi->dev);
	sc8800g_gpio_deinit(pdata);
	sc8800g_dev_free(mdv);
	sc8800g_remove_sysfs_attrs(&spi->dev);
	sc8800g_tty_unregister();

	return 0;
}

#ifdef CONFIG_PM_SLEEP
#define SC8800G_SUSPEND_TIMEOUT	(3*HZ)
static int sc8800g_suspend(struct spi_device *spi, pm_message_t state)
{
	struct sc8800g_mdm_dev *mdv;
	int ret;
	unsigned long flags;
	struct serial_sc8800g_platform_data *pdata;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	mdv = dev_get_drvdata(tty_dev);
	pdata = (struct serial_sc8800g_platform_data *)spi->dev.platform_data;

	DBG("[%s+]\n", __func__);

	spin_lock_irqsave(&mdv->lock, flags);
	mdv->suspending = 1;
	if (!sc8800g_transfer_in_progress_locked(mdv)) {
		spin_unlock_irqrestore(&mdv->lock, flags);
		goto out;
	}
	/* either rx or tx is in place */
	spin_unlock_irqrestore(&mdv->lock, flags);

	DBG("[%s] wait for current transfer...\n", __func__);
	ret = wait_event_timeout(mdv->continue_suspend,
		(!sc8800g_transfer_in_progress(mdv)), SC8800G_SUSPEND_TIMEOUT);
	if (!ret) {
		ERROR("[%s] suspend timeout\n", __func__);
		BUG(); /* shouldn't happened */
	}
	DBG("[%s] transfer completed, continue suspending\n", __func__);
out:
	if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
		ERROR("[%s] ap_rts asserted?", __func__);
		BUG(); /* shouldn't happend */
		sc8800g_deassert_ap_rts(pdata);
	}
	if (unlikely(sc8800g_ap_rdy_asserted(pdata))) {
		ERROR("[%s] ap_rdy# asserted?", __func__);
		BUG(); /* shouldn't happend */
		sc8800g_deassert_ap_rdy(pdata);
	}
	if (unlikely(sc8800g_ap_resend_asserted(pdata))) {
		ERROR("[%s] ap_resend# asserted?", __func__);
		BUG(); /* shouldn't happend */
		sc8800g_deassert_ap_resend(pdata);
	}
	mdv->suspending = 0;
	mdv->suspended = 1;
	ret = irq_set_irq_wake(mdv->rts_irq, 1);
	if (ret < 0) {
		ERROR("[%s] irq_set_irq_wake rts_irq failed %d\n", __func__, ret);
	}

	DBG("[%s-]\n", __func__);
	mutex_unlock(&dev_mutex);
	return 0;
}

static int sc8800g_resume(struct spi_device *spi)
{
	struct sc8800g_mdm_dev *mdv;
	int ret;
	unsigned long flags;
	struct device *tty_dev;

	mutex_lock(&dev_mutex);
	if (!sc8800g_tty_driver) {
		/* couldn't happen */
		ERROR("[%s] sc8800g_tty_driver doesn't exist\n", __func__);
		BUG();
	}
	tty_dev = sc8800g_tty_driver->driver_state;
	mdv = dev_get_drvdata(tty_dev);

	DBG("[%s+]\n", __func__);
	spin_lock_irqsave(&mdv->lock, flags);
	mdv->suspended = 0;
	ret = irq_set_irq_wake(mdv->rts_irq, 0);
	if (ret < 0) {
		ERROR("[%s] irq_set_irq_wake rts_irq failed %d\n", __func__, ret);
	}
	spin_unlock_irqrestore(&mdv->lock, flags);
	DBG("[%s-]\n", __func__);

	mutex_unlock(&dev_mutex);
	return 0;
}
#endif /* CONFIG_PM_SLEEP */

static struct spi_driver sc8800g_driver = {
	.driver = {
		.name		= "sc8800g",
		.bus		= &spi_bus_type,
		.owner		= THIS_MODULE,
	},
	.probe		= sc8800g_probe,
	.remove		= __devexit_p(sc8800g_remove),
#ifdef CONFIG_PM_SLEEP
	.suspend	= sc8800g_suspend,
	.resume		= sc8800g_resume,
#endif
};

/*
 * Module initialization
 */

static int __init serial_sc8800g_init(void)
{
	DBG("[%s]\n", __func__);
	return spi_register_driver(&sc8800g_driver);
}

static void __exit serial_sc8800g_exit(void)
{
	DBG("[%s]\n", __func__);
	spi_unregister_driver(&sc8800g_driver);
}

#ifdef ENABLE_SC8800G_HTC_EXT_FUNC
static inline unsigned int sc8800g_checksum( const unsigned char * data_buf, uint buf_size )
{
	int i = 0;
	unsigned int sum =0;

	if ( data_buf == NULL || buf_size == 0 ) {
		ERROR("[%s] data_buf=[0x%p], buf_size=[%d]\n", __func__, data_buf, buf_size);
		return 0;
	}

	for ( i = 0; i < buf_size; i++ ) {
	        sum += data_buf[i];
	}

       return sum;
}

static int sc8800g_gpio_print(struct serial_sc8800g_platform_data *pdata)
{
	struct sc8800g_gpio *gpio = NULL;
	int i = 0;
	int val_gpio = 0;
	/*initial gpio setting*/
	for (i = 0; i < SC8800G_GPIO_MAX; i++) {
		gpio = &pdata->gpio[i];

		if ( (!gpio->name) || (!strlen(gpio->name))) {
			ERROR("[%s] invalid name for gpio %d\n", __func__, i);
			return -1;
		}

		val_gpio = gpio_get_value( gpio->pinnum);

		INFO("[%s]: i=%d, name=%s, num=%d, type=%d, val=%d\n",
			__func__, i, gpio->name, gpio->pinnum, gpio->type, val_gpio );
	}
	return 0;
}

static int sc8800g_gpio_print_ext(struct serial_sc8800g_platform_data *pdata, int n_gpio)
{
	struct sc8800g_gpio *gpio = NULL;
	int val_gpio = 0;

	if ( n_gpio < 0 && n_gpio > SC8800G_GPIO_MAX ) {
		VDBG("[%s]: n_gpio=[%d]\n", __func__, n_gpio);
		return 0;
	}
	gpio = &pdata->gpio[n_gpio];

	if ( gpio == NULL ) {
		VDBG("[%s]: gpio(%d) == NULL\n", __func__, n_gpio);
		return 0;
	}

	/*initial gpio setting*/

	if ( (!gpio->name) || (!strlen(gpio->name))) {
		ERROR("[%s] invalid name \n", __func__);
		return -1;
	}

	val_gpio = gpio_get_value( gpio->pinnum);

	INFO("name=%s, num=%d, type=%d, val=%d\n",
		gpio->name, gpio->pinnum, gpio->type, val_gpio );
	return 0;
}

static int sc8800g_irq_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_IRQ_STATE onoff, struct sc8800g_mdm_dev *mdv)
{
	int ret = 0;
	struct sc8800g_gpio
		*gpio_mdm_rts = NULL,
		*gpio_mdm_rdy = NULL,
		*gpio_mdm_alive = NULL,
		*gpio_mdm_to_ap1 = NULL,
		*gpio_sim_door = NULL;

	if ( pdata == NULL ) {
		ERROR("[%s] pdata = NULL\n",  __func__);
		ret = -1;
		goto end;
	}
	if ( mdv == NULL ) {
		ERROR("[%s] mdv = NULL\n",  __func__);
		ret = -1;
		goto end;
	}
	gpio_mdm_rts = &pdata->gpio[MDM_RTS];
	gpio_mdm_rdy = &pdata->gpio[MDM_RDY];
	gpio_mdm_alive = &pdata->gpio[MDM_ALIVE];
	gpio_mdm_to_ap1 = &pdata->gpio[MDM_TO_AP1];
	gpio_sim_door = &pdata->gpio[SIM_DOOR];

	if ( onoff == MDM_IRQ_REQ ) {

		mdv->rts_irq = gpio_to_irq(gpio_mdm_rts->pinnum);
		INFO("[%s] mdv->rts_irq=[%d].\n",  __func__, mdv->rts_irq);
		mdv->rdy_irq = gpio_to_irq(gpio_mdm_rdy->pinnum);
		INFO("[%s] mdv->rdy_irq=[%d].\n",  __func__, mdv->rdy_irq);
		mdv->crash_irq = gpio_to_irq(gpio_mdm_alive->pinnum);
		INFO("[%s] mdv->crash_irq=[%d].\n",  __func__, mdv->crash_irq);
		mdv->mdm_to_ap1_irq = gpio_to_irq(gpio_mdm_to_ap1->pinnum);
		INFO("[%s] mdv->mdm_to_ap1_irq=[%d].\n",  __func__, mdv->mdm_to_ap1_irq);
		mdv->sim_door_irq = gpio_to_irq(gpio_sim_door->pinnum);
		INFO("[%s] mdv->sim_door_irq=[%d].\n",  __func__, mdv->sim_door_irq);

		ret = request_irq(mdv->rts_irq, sc8800g_irq_rts, IRQF_TRIGGER_FALLING, "MODEM RTS", mdv);
		if (ret) {
			ERROR("[%s] MODEM request rts irq failed.\n",  __func__);
		}
		gpio_mdm_rts->irq_enabled = true;

		ret = request_irq(mdv->rdy_irq, sc8800g_irq_rdy, IRQF_TRIGGER_FALLING, "MODEM RDY", mdv);
		if (ret) {
			ERROR("[%s] MODEM request rdy irq failed.\n",  __func__);
		}
		gpio_mdm_rdy->irq_enabled = true;

		ret = request_irq(mdv->crash_irq, sc8800g_irq_crash, IRQF_TRIGGER_FALLING, "MDM CRASH", mdv);
		if (ret) {
			ERROR("[%s] MODEM request mdm crash irq failed.\n",  __func__);
		}
		gpio_mdm_alive->irq_enabled = true;

		ret = request_irq(mdv->mdm_to_ap1_irq, sc8800g_irq_mdm_to_ap1, IRQF_TRIGGER_FALLING, "MDM TO AP", mdv);
		if (ret) {
			ERROR("[%s] MODEM request mdm to ap 1 irq failed.\n",  __func__);
		}
		gpio_mdm_to_ap1->irq_enabled = true;

		ret = request_irq(mdv->sim_door_irq, sc8800g_irq_sim_door, IRQF_TRIGGER_FALLING | IRQF_TRIGGER_RISING, "SIM DOOR", mdv);
		if (ret) {
			ERROR("[%s] MODEM request sim_door irq failed.\n",  __func__);
		}
		gpio_sim_door->irq_enabled = true;
	} else if ( onoff == MDM_IRQ_ENABLE) {
		if (gpio_mdm_rts->irq_enabled == false) {
			INFO("[%s] enable_irq mdm_rts_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_rts_gpio));
			enable_irq(gpio_to_irq(pdata->mdm_rts_gpio));
			gpio_mdm_rts->irq_enabled = true;
		}
		if (gpio_mdm_rdy->irq_enabled == false) {
			INFO("[%s] enable_irq mdm_rdy_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_rdy_gpio));
			enable_irq(gpio_to_irq(pdata->mdm_rdy_gpio));
			gpio_mdm_rdy->irq_enabled = true;
		}
		if (gpio_mdm_alive->irq_enabled == false) {
			INFO("[%s] enable_irq mdm_alive_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_alive_gpio));
			enable_irq(gpio_to_irq(pdata->mdm_alive_gpio));
			gpio_mdm_alive->irq_enabled = true;
		}
		if (gpio_mdm_to_ap1->irq_enabled == false) {
			INFO("[%s] enable_irq mdm_to_ap1_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_to_ap1_gpio));
			enable_irq(gpio_to_irq(pdata->mdm_to_ap1_gpio));
			gpio_mdm_to_ap1->irq_enabled = true;
		}
	} else if ( onoff == MDM_IRQ_DISABLE) {
		if (gpio_mdm_rts->irq_enabled == true) {
			INFO("[%s] disable_irq mdm_rts_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_rts_gpio));
			disable_irq(gpio_to_irq(pdata->mdm_rts_gpio));
			gpio_mdm_rts->irq_enabled = false;
		}
		if (gpio_mdm_rdy->irq_enabled == true) {
			INFO("[%s] disable_irq mdm_rdy_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_rdy_gpio));
			disable_irq(gpio_to_irq(pdata->mdm_rdy_gpio));
			gpio_mdm_rdy->irq_enabled = false;
		}
		if (gpio_mdm_alive->irq_enabled == true) {
			INFO("[%s] disable_irq mdm_alive_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_alive_gpio));
			disable_irq(gpio_to_irq(pdata->mdm_alive_gpio));
			gpio_mdm_alive->irq_enabled = false;
		}
		if (gpio_mdm_to_ap1->irq_enabled == true) {
			INFO("[%s] disable_irq mdm_to_ap1_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_to_ap1_gpio));
			disable_irq(gpio_to_irq(pdata->mdm_to_ap1_gpio));
			gpio_mdm_to_ap1->irq_enabled = false;
		}
	} else if ( onoff == MDM_IRQ_WAKE_ENABLE) {
		if ( gpio_get_value(mdv->pdata->mdm_alive_gpio) == 1 ) {
			if (gpio_mdm_rts->irq_enabled == true) {
				INFO("[%s]: enable mdm_rts[%d] wake-up.\n", __func__, mdv->rts_irq);
				enable_irq_wake(mdv->rts_irq);
			}
			if (gpio_mdm_rdy->irq_enabled == true) {
				INFO("[%s]: enable mdm_rdy[%d] wake-up.\n", __func__, mdv->rdy_irq);
				enable_irq_wake(mdv->rdy_irq);
			}
			if (gpio_mdm_alive->irq_enabled == true) {
				INFO("[%s]: enable mdm_alive_irq[%d] wake-up.\n", __func__, mdv->crash_irq);
				enable_irq_wake(mdv->crash_irq);
			}
			/* remove MDM_TO_AP1 irq wakw setting because it is not a wakeup pin */
#if 0
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: enable mdm_to_ap1_irq[%d] wake-up.\n", __func__, mdv->mdm_to_ap1_irq);
				enable_irq_wake(mdv->mdm_to_ap1_irq);
			}
#endif
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: enable sim_door_irq[%d] wake-up.\n", __func__, mdv->sim_door_irq);
				enable_irq_wake(mdv->sim_door_irq);
			}
		}

	} else if ( onoff == MDM_IRQ_WAKE_DISABLE) {
		if ( gpio_get_value(mdv->pdata->mdm_alive_gpio) == 1 ) {
			if (gpio_mdm_rts->irq_enabled == true) {
				INFO("[%s]: disable mdm_rts[%d] wake-up.\n", __func__, mdv->rts_irq);
				disable_irq_wake(mdv->rts_irq);
			}
			if (gpio_mdm_rdy->irq_enabled == true) {
				INFO("[%s]: disable mdm_rdy[%d] wake-up.\n", __func__, mdv->rdy_irq);
				disable_irq_wake(mdv->rdy_irq);
			}
			if (gpio_mdm_alive->irq_enabled == true) {
				INFO("[%s]: disable mdm_alive_irq[%d] wake-up.\n", __func__, mdv->crash_irq);
				disable_irq_wake(mdv->crash_irq);
			}
			/* remove MDM_TO_AP1 irq wakw setting because it is not a wakeup pin */
#if 0
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: disable mdm_to_ap1_irq[%d] wake-up.\n", __func__, mdv->mdm_to_ap1_irq);
				disable_irq_wake(mdv->mdm_to_ap1_irq);
			}
#endif
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: disable sim_door_irq[%d] wake-up.\n", __func__, mdv->sim_door_irq);
				disable_irq_wake(mdv->sim_door_irq);
			}
		}
	}else if (onoff == MDM_IRQ_FREE) {
		free_irq(mdv->rts_irq, mdv);
		INFO("[%s] free_irq(rts_irq=[%d])\n",  __func__, mdv->rts_irq);
		free_irq(mdv->rdy_irq, mdv);
		INFO("[%s] free_irq(rdy_irq=[%d])\n",  __func__, mdv->rdy_irq);
		free_irq(mdv->crash_irq, mdv);
		INFO("[%s] free_irq(crash_irq=[%d])\n",  __func__, mdv->crash_irq);
		free_irq(mdv->mdm_to_ap1_irq, mdv);
		INFO("[%s] free_irq(mdm_to_ap1_irq=[%d])\n",  __func__, mdv->mdm_to_ap1_irq);
		free_irq(mdv->sim_door_irq, mdv);
		INFO("[%s] free_irq(sim_door_irq=[%d])\n",  __func__, mdv->sim_door_irq);
	}
	
end:
	return ret;
}

static int sc8800g_gpio_onoff_ext(struct serial_sc8800g_platform_data *pdata, int n_gpio, MODEM_GPIO_STATE onoff)
{
	struct sc8800g_gpio *gpio = NULL;
	int i = 0;
	bool True = (1 == 1);

	VDBG("[%s]: onoff=[%d]\n", __func__, onoff);
	if ( n_gpio < 0 && n_gpio > SC8800G_GPIO_MAX ) {
		VDBG("[%s]: n_gpio=[%d]\n", __func__, n_gpio);
		return 0;
	}
	gpio = &pdata->gpio[n_gpio];

	if ( gpio == NULL ) {
		VDBG("[%s]: gpio(%d) == NULL\n", __func__, n_gpio);
		return 0;
	}

	if ( onoff == MDM_GPIO_ON
		|| onoff == MDM_GPIO_INPUT
		|| onoff == MDM_GPIO_OUTPUT_LOW
		|| onoff == MDM_GPIO_OUTPUT_HIGH ) {
		/*initial gpio setting*/
		VDBG("[%s]: enable GPIO: i=%d, name=%s, num=%d, type=%d, disabled=%d\n",
			__func__, i, gpio->name, gpio->pinnum, gpio->type, gpio->disabled);

		if (gpio->is_spi == 1) {
			tegra_gpio_disable(gpio->pinnum);
			return 0;
		}

		if ( (!gpio->name) || (!strlen(gpio->name))) {
			ERROR("[%s] invalid name for gpio %d\n", __func__, i);
			return -1;
		}

		if ((gpio->type != INPUT_PIN) && (gpio->type != OUTPUT_PIN)) {
			ERROR("[%s] invalid gpio pin type for %s\n", __func__, gpio->name);
			return -1;
		}

		if ( gpio->requested == 0 ) {
			gpio_request(gpio->pinnum, gpio->name);
			gpio->requested = 1;
		}

		if (onoff == MDM_GPIO_ON) {
			if (gpio->type == INPUT_PIN) {
				if (gpio_direction_input(gpio->pinnum) < 0) {
					ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
					return -1;
				}
			}

			if (gpio->type == OUTPUT_PIN) {
				if (gpio_direction_output(gpio->pinnum,
					gpio->init_output) < 0) {
					ERROR("[%s] gpio_direction_output failed for %s\n", __func__, gpio->name);
					return -1;
				}
			}
		} else if ( onoff == MDM_GPIO_INPUT) {
			INFO("[%s] set GPIO to input\n", __func__);
			if (gpio_direction_input(gpio->pinnum) < 0) {
				ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
				return -1;
			}
		} else if ( onoff == MDM_GPIO_OUTPUT_LOW || onoff == MDM_GPIO_OUTPUT_HIGH ) {
			int val_def = ( (onoff == MDM_GPIO_OUTPUT_LOW) ? 0 : 1);

			if ( onoff == MDM_GPIO_OUTPUT_LOW ) {
				INFO("[%s] set GPIO to output low\n", __func__);
			} else if ( onoff == MDM_GPIO_OUTPUT_HIGH ) {
				INFO("[%s] set GPIO to output high\n", __func__);
			}

			INFO("[%s] val_def=[%d]\n", __func__, val_def);
			if (gpio_direction_output(gpio->pinnum,
				val_def) < 0) {
				ERROR("[%s] gpio_direction_output failed for %s\n", __func__, gpio->name);
				return -1;
			}
		}
		if ( gpio->exported == 0 ) {
			gpio_export(gpio->pinnum, True);
			gpio->exported = 1;
		}
		tegra_gpio_enable(gpio->pinnum);
	} else if ( onoff == MDM_GPIO_OFF ) {
		VDBG("[%s]: disable GPIO: i=%d, name=%s, num=%d, type=%d, disabled=%d\n",
			__func__, i, gpio->name, gpio->pinnum, gpio->type, gpio->disabled);

		if ( (!gpio->name) || (!strlen(gpio->name))) {
			ERROR("[%s] invalid name for gpio %d\n", __func__, i);
			return -1;
		}

		if ( gpio->requested == 0 ) {
			gpio_request(gpio->pinnum, gpio->name);
			gpio->requested = 1;
		}

		if ( gpio->offtype == INPUT_PIN ) {
			if (gpio_direction_input(gpio->pinnum) < 0) {
				ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
				return -1;
			}
		} else if ( gpio->offtype == OUTPUT_PIN ) {
			if (gpio_direction_output(gpio->pinnum,
				gpio->init_output) < 0) {
				ERROR("[%s] gpio_direction_output failed for %s\n", __func__, gpio->name);
				return -1;
			}
		}
		if ( gpio->exported == 0 ) {
			gpio_export(gpio->pinnum, True);
			gpio->exported = 1;
		}
		tegra_gpio_enable(gpio->pinnum);
	}

	return 0;
}

static int sc8800g_gpio_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_GPIO_STATE onoff, bool include_power)
{
	struct sc8800g_gpio *gpio = NULL;
	int i = 0;
	bool True = (1 == 1);

	INFO("[%s]: onoff=[%d]\n", __func__, onoff);
	if ( onoff == MDM_GPIO_ON ) {
		for (i = 0; i < SC8800G_GPIO_MAX; i++) {
			gpio = &pdata->gpio[i];

			if ( gpio->disabled == 1 ) {
				continue;
			}

			if (i == MDM_POWER && !include_power) {
				continue;
			}

			if (gpio->is_spi == 1) {
				tegra_gpio_disable(gpio->pinnum);
				continue;
			}

			if ( (!gpio->name) || (!strlen(gpio->name))) {
				ERROR("[%s] invalid name for gpio %d\n", __func__, i);
				return -1;
			}

			if ((gpio->type != INPUT_PIN) && (gpio->type != OUTPUT_PIN)) {
				ERROR("[%s] invalid gpio pin type for %s\n", __func__, gpio->name);
				return -1;
			}

			if ( gpio->requested == 0 ) {
				gpio_request(gpio->pinnum, gpio->name);
				gpio->requested = 1;
			}

			if (gpio->type == INPUT_PIN) {
				if (gpio_direction_input(gpio->pinnum) < 0) {
					ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
					return -1;
				}
			}

			if (gpio->type == OUTPUT_PIN) {
				if (gpio_direction_output(gpio->pinnum,
					gpio->init_output) < 0) {
					ERROR("[%s] gpio_direction_output failed for %s\n", __func__, gpio->name);
					return -1;
				}
			}
			if ( gpio->exported == 0 ) {
				gpio_export(gpio->pinnum, True);
				gpio->exported = 1;
			}

			tegra_gpio_enable(gpio->pinnum);
		}
	} else if ( onoff == MDM_GPIO_OFF ) {
		for (i = 0; i < SC8800G_GPIO_MAX; i++) {
			gpio = &pdata->gpio[i];

			if (i == MDM_POWER && !include_power) {
				continue;
			}

			if ( (!gpio->name) || (!strlen(gpio->name))) {
				ERROR("[%s] invalid name for gpio %d\n", __func__, i);
				return -1;
			}

			if ( gpio->requested == 0 ) {
				gpio_request(gpio->pinnum, gpio->name);
				gpio->requested = 1;
			}

			if ( gpio->offtype == INPUT_PIN ) {
				if (gpio_direction_input(gpio->pinnum) < 0) {
					ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
					return -1;
				}
			} else if ( gpio->offtype == OUTPUT_PIN ) {
				if (gpio_direction_output(gpio->pinnum, 0) < 0) {
					ERROR("[%s] gpio_direction_output failed for %s\n", __func__, gpio->name);
					return -1;
				}
			}
			if ( gpio->exported == 0 ) {
				gpio_export(gpio->pinnum, True);
				gpio->exported = 1;
			}
			tegra_gpio_enable(gpio->pinnum);
		}

	} else if ( onoff == MDM_GPIO_INPUT) {
		for (i = 0; i < SC8800G_GPIO_MAX; i++) {
			gpio = &pdata->gpio[i];

			if (i == MDM_POWER && !include_power) {
				continue;
			}

			if ( (!gpio->name) || (!strlen(gpio->name))) {
				ERROR("[%s] invalid name for gpio %d\n", __func__, i);
				return -1;
			}

			if ( gpio->requested == 0 ) {
				gpio_request(gpio->pinnum, gpio->name);
				gpio->requested = 1;
			}
			if (gpio_direction_input(gpio->pinnum) < 0) {
				ERROR("[%s] gpio_direction_input failed for %s\n", __func__, gpio->name);
				return -1;
			}
			if ( gpio->exported == 0 ) {
				gpio_export(gpio->pinnum, True);
				gpio->exported = 1;
			}
			tegra_gpio_enable(gpio->pinnum);
		}

	}
	return 0;
}

static void sc8800g_notify_kobject_release(struct kobject *kobj)
{
	INFO("sc8800g_notify_kobject_release\n");
	return;
}

static struct kobj_type sc8800g_notify_ktype = {
	.release = sc8800g_notify_kobject_release,
};

static irqreturn_t sc8800g_irq_crash(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	INFO("[%s]\n", __func__);

	if ( data == NULL ) {
		ERROR("[%s] data=NULL", __func__);
		goto out;
	}
	mdv = data;
	schedule_work(&mdv->crash_notify_work);
out:
	return IRQ_HANDLED;
}

static void sc8800g_crash_notify_work_func(struct work_struct *work)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	struct spi_device *spi = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	struct sc8800g_gpio *gpio_alive = NULL, *gpio_power = NULL, *gpio_mdm2ap1 = NULL;
	int val_alive = 0, val_power = 0, val_mdm2ap1 = 0;
	char message[20] = "GPIO_MDM_CRASH";
	char *envp[] = { message, NULL };

	mdv = container_of(work, struct sc8800g_mdm_dev, crash_notify_work);

	if ( mdv == NULL ) {
		ERROR("[%s] mdv=NULL", __func__);
		goto out;
	}

	if ( mdv->spi == NULL ) {
		ERROR("[%s] mdv->spi=NULL", __func__);
		goto out;
	}

	spi = mdv->spi;
	pdata = spi->dev.platform_data;
	gpio_alive = &pdata->gpio[MDM_ALIVE];
	gpio_power = &pdata->gpio[MDM_POWER];
	gpio_mdm2ap1 = &pdata->gpio[MDM_TO_AP1];

	val_alive = gpio_get_value(gpio_alive->pinnum);
	val_power = gpio_get_value(gpio_power->pinnum);
	val_mdm2ap1 = gpio_get_value(gpio_mdm2ap1->pinnum);

	INFO("[%s] val_alive=[%d], val_power=[%d], val_mdm2ap1=[%d]\n", __func__, val_alive, val_power, val_mdm2ap1);

	// Only notify modem crash when MDM_ALIVE is low && MDM_POWER is hi
	if( val_alive == 0 && val_power == 1 ) {
		INFO("[%s] kobject_uevent_env+, send=[%s]\n", __func__, envp[0]);
		kobject_uevent_env(&mdv->crash_kobj, KOBJ_CHANGE, envp);
		INFO("[%s] kobject_uevent_env-\n", __func__);
	}
out:
	return;
}

static irqreturn_t sc8800g_irq_mdm_to_ap1(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	int val_mdm_to_ap1 = 0;

	if ( data == NULL ) {
		ERROR("[%s] data=NULL", __func__);
		goto out;
	}

	mdv = data;
	pdata = mdv->pdata;
	if ( pdata == NULL ) {
		ERROR("[%s] pdata=NULL", __func__);
		goto out;
	}
	if ( gpio_get_value(pdata->gpio[MDM_TO_AP1].pinnum) == 1 ) {
		pdata->mdm_to_ap1_gpio_value = 1;
		INFO("[%s] MDM_TO_AP1=[1]", __func__);
	} else {
		pdata->mdm_to_ap1_gpio_value = 0;
		schedule_work(&mdv->mdm_to_ap1_work);
	}
out:
	return IRQ_HANDLED;
}

static void sc8800g_mdm_to_ap1_work_func(struct work_struct *work)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	struct spi_device *spi = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	struct sc8800g_gpio
		*gpio_mdm_rts = NULL,
		*gpio_mdm_rdy = NULL,
		*gpio_mdm_alive = NULL,
		*gpio_mdm_to_ap1 = NULL;

	mdv = container_of(work, struct sc8800g_mdm_dev, mdm_to_ap1_work);
	if ( mdv == NULL ) {
		ERROR("[%s] mdv=NULL", __func__);
		goto out;
	}

	if ( mdv->spi == NULL ) {
		ERROR("[%s] mdv->spi=NULL", __func__);
		goto out;
	}
	spi = mdv->spi;
	pdata = spi->dev.platform_data;

	if ( pdata == NULL ) {
		ERROR("[%s] pdata=NULL", __func__);
		goto out;
	}

	mutex_lock(&mdv->power_mutex);

	gpio_mdm_rts = &pdata->gpio[MDM_RTS];
	gpio_mdm_rdy = &pdata->gpio[MDM_RDY];
	gpio_mdm_alive = &pdata->gpio[MDM_ALIVE];
	gpio_mdm_to_ap1 = &pdata->gpio[MDM_TO_AP1];

	sc8800g_irq_onoff( pdata, MDM_IRQ_DISABLE, mdv );
	sc8800g_gpio_onoff_ext( pdata, MDM_POWER, MDM_GPIO_OFF );
	sc8800g_gpio_onoff( pdata, MDM_GPIO_OFF, true );
	atomic_set(&mdv->modem_live, 0);
	sc8800g_dev_renew(mdv);
	mdv->power = SC8800G_OFF;

	mutex_unlock(&mdv->power_mutex);

	INFO("[%s] modem power off process done\n", __func__);
out:
	return;
}

static irqreturn_t sc8800g_irq_sim_door(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	VDBG("[%s]\n", __func__);

	if ( data == NULL ) {
		ERROR("[%s] data=NULL", __func__);
		goto out;
	}
	mdv = data;
	schedule_work(&mdv->sim_door_notify_work);
out:
	return IRQ_HANDLED;
}

static void sc8800g_sim_door_notify_work_func(struct work_struct *work)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	struct spi_device *spi = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	struct sc8800g_gpio *gpio = NULL;
	int val_sim_door = 0;
	char message[20] = "GPIO_SIM_DOOR:%d";
	char *envp[] = { message, NULL };

	mdv = container_of(work, struct sc8800g_mdm_dev, sim_door_notify_work);

	if ( mdv == NULL ) {
		ERROR("[%s] mdv=NULL", __func__);
		goto out;
	}

	if ( mdv->spi == NULL ) {
		ERROR("[%s] mdv->spi=NULL", __func__);
		goto out;
	}
	spi = mdv->spi;
	pdata = spi->dev.platform_data;
	gpio = &pdata->gpio[SIM_DOOR];
	mdelay(100);

	val_sim_door = gpio_get_value(gpio->pinnum);

	INFO("[%s] new sim_door=[%d], old sim_door=[%d]\n", __func__, val_sim_door, mdv->sim_door_state);
	if(mdv->sim_door_state != val_sim_door) {
		mdv->sim_door_state = val_sim_door;
		sprintf( envp[0], "GPIO_SIM_DOOR:%d", val_sim_door);
		INFO("[%s] kobject_uevent_env+, send=[%s]\n", __func__, envp[0]);
		kobject_uevent_env(&mdv->sim_door_kobj, KOBJ_CHANGE, envp);
		INFO("[%s] kobject_uevent_env-\n", __func__);
	}
out:
	return;
}

static void sc8800g_usb_plugged_func(int cable_type)
{
	struct sc8800g_mdm_dev *mdv = sc8800g_mdv;
	char message[20] = "USB_PLUG";
	char *envp[] = { message, NULL };

	if ( mdv == NULL ) {
		INFO("[%s] USB plug status=[%d], mdv==NULL\n", __func__, cable_type);
		return;
	}

	INFO("[%s] USB plug status=[%d]\n", __func__, cable_type);
	sprintf( envp[0], "USB_PLUG:%d", cable_type);

	INFO("[%s] kobject_uevent_env+, send=[%s]\n", __func__, envp[0]);
	kobject_uevent_env(&mdv->usb_plugged_kobj, KOBJ_CHANGE, envp);
	INFO("[%s] kobject_uevent_env-\n", __func__);
out:
	return;
}

static int sc8800g_power_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_PWR_STATE onoff)
{
	struct sc8800g_gpio* g_mdm_pwr = NULL;
	struct sc8800g_gpio* g_mdm_state = NULL;
	struct sc8800g_gpio* g_mdm_to_ap1 = NULL;
	struct timeval tv = {NULL}, tv_start = {NULL};

	int ret = 0;
	int val_alive = 0;
	int val_power = 0;
	int val_mdm2ap1 = 0;
	int i = 0;
	if ( pdata == NULL ) {
		ERROR("[%s] pdata == NULL\n", __func__);
		ret = -1;
		goto end;
	}

	if (sc8800g_mdv == NULL ) {
		ERROR("[%s] sc8800g_mdv == NULL\n", __func__);
		ret = -1;
		goto end;
	}

	/* check modem power state */
	g_mdm_pwr = &pdata->gpio[MDM_POWER];
	g_mdm_state = &pdata->gpio[MDM_ALIVE];
	g_mdm_to_ap1 = &pdata->gpio[MDM_TO_AP1];

	/* get power status value*/
	val_power = gpio_get_value(g_mdm_pwr->pinnum);
	val_alive = gpio_get_value(g_mdm_state->pinnum);

	sc8800g_gpio_print_ext(pdata, MDM_POWER);
	sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);
	sc8800g_gpio_print_ext(pdata, MDM_ALIVE);

	sc8800g_gpio_print(pdata);

	if ( onoff == PWR_ON ) {
		/* power on modem */
		INFO("[%s] power on modem+\n", __func__);

		sc8800g_mdv->power = SC8800G_POWERING;
		if (val_power == 0) {
			int alive_hi_count = 0;
			int val_alive_new = 0;
			int val_mdm_to_ap1_new = 0;
			bool is_turn_on_gpio = false;
			mutex_lock(&sc8800g_mdv->power_mutex);
			VDBG("[%s] sc8800g_gpio_onoff+\n", __func__);
			ret = sc8800g_gpio_onoff (pdata, MDM_GPIO_OFF, true);
			VDBG("[%s] sc8800g_gpio_onoff-, r=[%d]\n", __func__, ret);

			val_alive = gpio_get_value(g_mdm_state->pinnum);
			if (val_alive == 1) {
				ERROR("[%s] val_alive should lo\n", __func__);
				val_alive = 0;
			}
			sc8800g_gpio_print_ext(pdata, MDM_ALIVE);

			sc8800g_gpio_onoff_ext(pdata, AP_RDY, MDM_GPIO_ON);
			/* for offline log, need enable AP_TO_MDM2 before power on modem */
			sc8800g_gpio_onoff_ext(pdata, AP_TO_MDM2, MDM_GPIO_ON);
			/* pull nboot to high */
			sc8800g_gpio_onoff_ext(pdata, MDM_NBOOT, MDM_GPIO_ON);

			sc8800g_gpio_onoff_ext(pdata, MDM_ALIVE, MDM_GPIO_ON);

			sc8800g_gpio_onoff_ext(pdata, MDM_TO_AP1, MDM_GPIO_ON);
			/* set AP side gpio output pins to default setting*/
			//gpio_set_value(pdata->gpio[AP_RDY].pinnum, 1);
			gpio_set_value(pdata->gpio[AP_RTS].pinnum, 0);
			gpio_set_value(pdata->gpio[AP_RESEND].pinnum, 0);

			/* keep the time for MDM_POWER_ON */
			do_gettimeofday(&tv_start);

			/* set MDM_POWER to high */
			gpio_set_value(g_mdm_pwr->pinnum, 1);
			mdelay(50);
			sc8800g_gpio_print_ext(pdata, MDM_POWER);
			sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
			sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);

			/* Wait MDM_ALIVE high for 10 seconds */
			for ( i = 0; i < 200; i++ ) {
				/* print message every 500 ms*/
				if ( i % 10 == 0 ) {
					sc8800g_gpio_print_ext(pdata, MDM_POWER);
					sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
					sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);
				}
				/* get MDM_ALIVE value*/
				val_alive_new = gpio_get_value(g_mdm_state->pinnum);
				val_mdm2ap1 = gpio_get_value(g_mdm_to_ap1->pinnum);
				VDBG("[%s] PWR_STATE: [%s]=[%d]\n", __func__, g_mdm_state->name, val_alive_new);
				if (val_alive_new != val_alive) {
					INFO("[%s] val_alive_new != val_alive: val_alive_new=[%d], val_mdm2ap1=[%d]\n", __func__, val_alive_new, val_mdm2ap1);
					if (val_alive_new == 1 && val_mdm2ap1 == 0) {
						// Check mdm_to_ap1 to make sure modem is turn on.
						INFO("[%s] val_alive_new=[%d], val_mdm2ap1=[%d]\n", __func__, val_alive_new, val_mdm2ap1);
						val_alive_new = 0;
					}
					if (val_alive_new == 1) {
						alive_hi_count++;
						if ( alive_hi_count == 1 ) {
							INFO("[%s] sc8800g_gpio_onoff+\n", __func__);
							ret = sc8800g_gpio_onoff (pdata, MDM_GPIO_ON, false);
							INFO("[%s] sc8800g_gpio_onoff-, r=[%d]\n", __func__, ret);
							is_turn_on_gpio = true;
						}
						/* don't break and we wll check ap_alive after mdm_power_on 5 secs*/
						/*
						if (alive_hi_count >= 2 ) {
							break;
						}
						*/
					}
					val_alive = val_alive_new;
				}

				/* check ap_alive after power_on 5 secs */
				do_gettimeofday(&tv);
				if ( (tv.tv_sec - tv_start.tv_sec) >= 5 ) {
					if ( val_alive_new == 1 && alive_hi_count > 0) {
						INFO("[%s] get ap_alive 1, alive_hi_count=[%d]\n", __func__, alive_hi_count);
						break;
					}
				}
				mdelay(50);
			}

			if ( is_turn_on_gpio == false ) {
				/* if we can't get MDM_ALIVE hi, we still need to enable all GPIO at final*/
				INFO("[%s] sc8800g_gpio_onoff+\n", __func__);
				ret = sc8800g_gpio_onoff (pdata, MDM_GPIO_ON, false);
				INFO("[%s] sc8800g_gpio_onoff-, r=[%d]\n", __func__, ret);
				is_turn_on_gpio = true;
			}
			INFO("[%s] sc8800g_irq_onoff+\n", __func__);
			sc8800g_irq_onoff( pdata, MDM_IRQ_ENABLE,  sc8800g_mdv);
			INFO("[%s] sc8800g_irq_onoff-\n", __func__);
			atomic_set(&sc8800g_mdv->modem_live, 1);
			pdata->mdm_to_ap1_gpio_value = gpio_get_value(g_mdm_to_ap1->pinnum);
			mutex_unlock(&sc8800g_mdv->power_mutex);
		} else {
			INFO("[%s] MDM_POWER already high\n", __func__);
		}
		sc8800g_gpio_print_ext(pdata, MDM_POWER);
		sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);
		sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
		sc8800g_mdv->power = SC8800G_ON;
		INFO("[%s] power on modem-\n", __func__);
	} else if ( onoff == PWR_OFF ){
		/* power off modem */
		INFO("[%s] power off modem+\n", __func__);
		sc8800g_mdv->power = SC8800G_OFF;
		if (val_power == 1) {
			/*wait 6 secs for CPOF MDM_TO_AP1 irq trigger*/
			for ( i = 0; i < ( 1000 * POWER_MDM_TO_AP1_WAIT_TIMEOUT ); i++ ) {
				if ( gpio_get_value(g_mdm_pwr->pinnum) == 0 ) {
//					atomic_set(&mdv->modem_live, 0);
					INFO("[%s] mdm_pwr=[0]\n", __func__);
					goto end;
				}
				mdelay(1);
			}
			mutex_lock(&sc8800g_mdv->power_mutex);

			/* set ap side gpio output pins to low*/
			gpio_set_value(pdata->gpio[AP_RDY].pinnum, 0);
			gpio_set_value(pdata->gpio[AP_RTS].pinnum, 0);
			gpio_set_value(pdata->gpio[AP_RESEND].pinnum, 0);
			sc8800g_irq_onoff( pdata, MDM_IRQ_DISABLE,  sc8800g_mdv);

			/*set GPIO to input*/
			INFO("[%s] set GPIO to input\n", __func__);
			sc8800g_gpio_onoff(pdata, MDM_GPIO_INPUT, false);

			/* Wait g_mdm_to_ap1 low for 6 second */
			for ( i = 0; i < ( 100 * POWER_MDM_TO_AP1_WAIT_TIMEOUT ); i++ ) {
				val_alive = gpio_get_value(g_mdm_to_ap1->pinnum);
				/* print message every 100 ms*/
				if ( i % 10 == 0 ) {
					INFO("[%s] PWR_STATE: [%s]=[%d]\n", __func__, g_mdm_to_ap1->name, val_alive);
				}
				if (val_alive == 0) {
					break;
				}
				mdelay(10);
			}
			INFO("[%s] PWR_STATE: [%s]=[%d]\n", __func__, g_mdm_to_ap1->name, val_alive);

			//disable all gpio and set to output low
			VDBG("[%s] sc8800g_gpio_onoff+\n", __func__);
			ret = sc8800g_gpio_onoff (pdata, MDM_GPIO_OFF, false);
			VDBG("[%s] sc8800g_gpio_onoff-, r=[%d]\n", __func__, ret);
			gpio_set_value(pdata->gpio[MDM_POWER].pinnum, 0);
			atomic_set(&sc8800g_mdv->modem_live, 0);
			mutex_unlock(&sc8800g_mdv->power_mutex);
		} else {
			VDBG("[%s] MDM_POWER already low\n", __func__);
		}
		sc8800g_gpio_print_ext(pdata, MDM_POWER);
		sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);
		sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
		sc8800g_mdv->power = SC8800G_OFF;
		INFO("[%s] power off modem-\n", __func__);
	} else {
		VDBG("[%s] unsupported state=[%d]\n", __func__, onoff);
	}
end:
	return ret;
}

static int sc8800g_htc_ext_func_init(struct sc8800g_mdm_dev *mdv)
{

	struct spi_device *spi = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	int ret = 0;
	INFO("[%s] +\n", __func__);

	if ( mdv == NULL ) {
		ERROR("[%s] mdv=NULL", __func__);
		INFO("[%s] -\n", __func__);
		return -1;
	}

	if ( mdv->spi == NULL ) {
		ERROR("[%s] mdv->spi=NULL", __func__);
		INFO("[%s] -\n", __func__);
		return -1;
	}
	spi = mdv->spi;
	pdata = spi->dev.platform_data;

	INFO("[%s] sc8800g_gpio_onoff+\n", __func__);
	ret = sc8800g_gpio_onoff (pdata, MDM_GPIO_OFF, true);
	INFO("[%s] sc8800g_gpio_onoff-\n", __func__);

	INFO("[%s] sc8800g_irq_onoff+\n", __func__);
	sc8800g_irq_onoff(pdata, MDM_IRQ_REQ,  mdv);
	INFO("[%s] sc8800g_irq_onoff-\n", __func__);

	INFO("[%s] sc8800g_irq_onoff+\n", __func__);
	sc8800g_irq_onoff(pdata, MDM_IRQ_DISABLE,  mdv);
	INFO("[%s] sc8800g_irq_onoff-\n", __func__);

	mutex_init(&mdv->power_mutex);

	mutex_init(&mdv->data_mutex);

	INIT_WORK(&mdv->sim_door_notify_work, sc8800g_sim_door_notify_work_func);
	INIT_WORK(&mdv->crash_notify_work, sc8800g_crash_notify_work_func);
	INIT_WORK(&mdv->mdm_to_ap1_work, sc8800g_mdm_to_ap1_work_func);
	mdv->notify_kset = kset_create_and_add("event", NULL, kobject_get(&spi->dev.kobj));

	mdv->sim_door_kobj.kset = mdv->notify_kset;

	ret = kobject_init_and_add(&mdv->sim_door_kobj,
			&sc8800g_notify_ktype, NULL, "sim_door_notify");
	if (ret) {
		kobject_put(&mdv->sim_door_kobj);
	}

	mdv->crash_kobj.kset = mdv->notify_kset;

	ret = kobject_init_and_add(&mdv->crash_kobj,
			&sc8800g_notify_ktype, NULL, "crash_notify");
	if (ret) {
		kobject_put(&mdv->crash_kobj);
	}
	if ( pdata->enable_usb_status_to_mdm == 1 && g_sc8800g_usb_status_notifier_init == 0 ) {
		static struct t_usb_status_notifier usb_status_notifier = {
			.name = "sc8800g",
			.func = sc8800g_usb_plugged_func,
		};
		usb_register_notifier(&usb_status_notifier);
		mdv->usb_plugged_kobj.kset = mdv->notify_kset;

		ret = kobject_init_and_add(&mdv->usb_plugged_kobj,
				&sc8800g_notify_ktype, NULL, "usb_plugged_notify");
		if (ret) {
			kobject_put(&mdv->usb_plugged_kobj);
		}
		g_sc8800g_usb_status_notifier_init = 1;
	}
	INFO("[%s] -\n", __func__);
	return 0;
}

static int sc8800g_htc_ext_func_destroy(struct sc8800g_mdm_dev *mdv)
{
	struct spi_device *spi = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	INFO("[%s] +\n", __func__);

	if ( mdv == NULL ) {
		ERROR("[%s] mdv=NULL", __func__);
		goto out;
	}

	if ( mdv->spi == NULL ) {
		ERROR("[%s] mdv->spi=NULL", __func__);
		goto out;
	}
	spi = mdv->spi;
	pdata = spi->dev.platform_data;

	if ( pdata == NULL ) {
		ERROR("[%s] pdata=NULL", __func__);
		goto out;
	}
	INFO("[%s] sc8800g_irq_onoff+\n", __func__);
	sc8800g_irq_onoff(pdata, MDM_IRQ_DISABLE, mdv);
	INFO("[%s] sc8800g_irq_onoff-\n", __func__);
	INFO("[%s] sc8800g_irq_onoff+\n", __func__);
	sc8800g_irq_onoff(pdata, MDM_IRQ_FREE, mdv);
	INFO("[%s] sc8800g_irq_onoff-\n", __func__);
	INFO("[%s] cancel_work_sync+\n", __func__);
	cancel_work_sync(&mdv->sim_door_notify_work);
	INFO("[%s] cancel_work_sync-\n", __func__);
	INFO("[%s] cancel_work_sync+\n", __func__);
	cancel_work_sync(&mdv->crash_notify_work);
	INFO("[%s] cancel_work_sync-\n", __func__);
out:
	INFO("[%s] -\n", __func__);
	return 0;
}

static inline int sc8800g_rx_checksum_valid(struct sc8800g_mdm_dev *mdv)
{
	static int error_times = 0;
	uint val_checksum = 0;
	int ret = 0;

	val_checksum = sc8800g_checksum( (unsigned char *)mdv->recvbuf + PACKET_HEADER_SIZE, mdv->rx_packet_size );

	if ( mdv->rx_valid_val != val_checksum) {
		ret = -1;
		if ( error_times <= CHECKSUM_ERROR_PRINT_TIMES )
			error_times ++;
		if ( error_times < CHECKSUM_ERROR_PRINT_TIMES ) {
			ERROR("[%s] phead->header_valid=[%d], val_checksum=[%d]", __func__, mdv->rx_valid_val, val_checksum);
			error_hexdump((void*)mdv->recvbuf, mdv->rx_packet_size );
		} else if ( error_times == CHECKSUM_ERROR_PRINT_TIMES ) {
			ERROR("[%s] checksum invalid over 100 times, stop dump data", __func__);
		}
	} else {
		if ( error_times > 0 )
			error_times --;
	}
	return ret;
}

#endif

module_init(serial_sc8800g_init);
module_exit(serial_sc8800g_exit);
MODULE_DESCRIPTION("Serial driver over SPI for Spreadtrum SC8800G modem");
MODULE_LICENSE("GPL");
