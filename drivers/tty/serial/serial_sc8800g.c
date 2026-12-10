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

#ifdef SC8800_ENABLE_LOG
#define DEBUG           1
#define VERBOSE_DEBUG   1
#endif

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
//#define AP_RTS_REQUEST_IN_TASKLET

#define ENABLE_SC8800_AP_RDY_DELAY
#define ENABLE_SC8800_DATA_CHECKSUM

/*
 * TODO:
 * Modem still doesn't pull MDM_ALIVE pin in a correct way, we need to workaround
 * for its abnormal behaviors, ask Spreadtrum to fix these issues.
 */
#define MDM_ALIVE_WORKAROUND

#define USE_TASKLET
#if 0
#define HAS_GPIO_TRIGGER
#define TEGRA_GPIO_PE0		32
#define TRIGGER_GPIO_PIN	TEGRA_GPIO_PE0
#endif

/* debugging stuffs */
#define DRIVER_NAME "sc8800g: "
#define LEVEL_VERBOSE	5
#define LEVEL_DEBUG		4
#define LEVEL_INFO		3
#define LEVEL_WARNING	2
#define LEVEL_ERROR		1

/* TODO JC: remove after finishing tasklet developing */
static int use_tasklet = 1;
module_param(use_tasklet, int, S_IRUGO|S_IWUSR);
MODULE_PARM_DESC(use_tasklet, "1 (yes) or 0 (no)");

static int sc8800g_debug = LEVEL_VERBOSE;
//static int sc8800g_debug = LEVEL_INFO;
module_param(sc8800g_debug, int, S_IRUGO|S_IWUSR);
MODULE_PARM_DESC(sc8800g_debug, "level 0~5");

#ifdef VERBOSE_DEBUG
#define VDBG(fmt, args...) if (sc8800g_debug >= LEVEL_VERBOSE) \
        pr_debug(DRIVER_NAME fmt, ## args);
#else
#define VDBG(fmt, args...)
#endif

#ifdef DEBUG
#define DBG(fmt, args...) if (sc8800g_debug >= LEVEL_DEBUG) \
        pr_debug(DRIVER_NAME fmt, ## args);
#else
#define DBG(fmt, args...)
#endif

#define INFO(fmt, args...) if (sc8800g_debug >= LEVEL_INFO) \
        pr_info(DRIVER_NAME fmt, ## args);

#define WARNING(fmt, args...) if (sc8800g_debug >= LEVEL_WARNING) \
        pr_warn(DRIVER_NAME fmt, ## args);

#define ERROR(fmt, args...) if (sc8800g_debug >= LEVEL_ERROR) \
        pr_err(DRIVER_NAME fmt, ## args);

static int dumpsize = 16 * 8;
#ifdef VERBOSE_DEBUG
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
#if 0//disable char transfer
		if (isprint(data[i]))
			sprintf(ptr, "  %c", data[i]);
		else
#endif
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
#define hexdump(args...)
#endif
static void error_hexdump(const unsigned char *data, int len)
{
#define DATA_PER_LINE   16
#define CHAR_PER_DATA   3 /* in "%02X " format */
        char linebuf[DATA_PER_LINE*CHAR_PER_DATA + 1];
        int i;
        char *ptr = &linebuf[0];

        if (len > dumpsize)
                len = dumpsize;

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

#define sc8800g_align(len, align)		(((len) + (align) - 1)/(align)) * (align)

struct sc8800g_mdm_dev *sc8800g_mdv = NULL;

static int sc8800g_irq_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_IRQ_STATE onoff, struct sc8800g_mdm_dev *mdv);
static int sc8800g_power_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_PWR_STATE onoff);
static int sc8800g_gpio_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_GPIO_STATE onoff, bool include_power);
static int sc8800g_gpio_onoff_ext(struct serial_sc8800g_platform_data *pdata, int n_gpio, MODEM_GPIO_STATE onoff);

#ifdef ENABLE_SC8800_DATA_CHECKSUM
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
#endif

static void sc8800g_notify_kobject_release(struct kobject *kobj)
{
	INFO("sc8800g_notify_kobject_release_v1\n");
	return;
}

static struct kobj_type sc8800g_notify_ktype = {
	.release = sc8800g_notify_kobject_release,
};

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

static void sc8800g_crash_notify_work_func(struct work_struct *work)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	struct spi_device *spi = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;
	struct sc8800g_gpio *gpio_alive = NULL, *gpio_power = NULL;;
	int val_alive = 0, val_power = 0;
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

	val_alive = gpio_get_value(gpio_alive->pinnum);
	val_power = gpio_get_value(gpio_power->pinnum);

	INFO("[%s] val_alive=[%d], val_power=[%d]\n", __func__, val_alive, val_power);

	// Only notify modem crash when MDM_ALIVE is low && MDM_POWER is hi
	if( val_alive == 0 && val_power == 1 ) {
		INFO("[%s] kobject_uevent_env+, send=[%s]\n", __func__, envp[0]);
		kobject_uevent_env(&mdv->crash_kobj, KOBJ_CHANGE, envp);
		INFO("[%s] kobject_uevent_env-\n", __func__);
	}
out:
	return;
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
	//unsigned long flags = 0;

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

	//spin_lock_irqsave(&mdv->power_lock, flags);
	mutex_lock(&mdv->power_mutex);

	gpio_mdm_rts = &pdata->gpio[MDM_RTS];
	gpio_mdm_rdy = &pdata->gpio[MDM_RDY];
	gpio_mdm_alive = &pdata->gpio[MDM_ALIVE];
	gpio_mdm_to_ap1 = &pdata->gpio[MDM_TO_AP1];


	if (gpio_mdm_rts->irq_enabled == true) {
		//INFO("[%s] disable_irq mdm_rts_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_rts_gpio));
		disable_irq(gpio_to_irq(pdata->mdm_rts_gpio));
		gpio_mdm_rts->irq_enabled = false;
	}
	if (gpio_mdm_rdy->irq_enabled == true) {
		//INFO("[%s] disable_irq mdm_rdy_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_rdy_gpio));
		disable_irq(gpio_to_irq(pdata->mdm_rdy_gpio));
		gpio_mdm_rdy->irq_enabled = false;
	}
	if (gpio_mdm_alive->irq_enabled == true) {
		//INFO("[%s] disable_irq mdm_alive_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_alive_gpio));
		disable_irq(gpio_to_irq(pdata->mdm_alive_gpio));
		gpio_mdm_alive->irq_enabled = false;
	}
	if (gpio_mdm_to_ap1->irq_enabled == true) {
		//INFO("[%s] disable_irq mdm_to_ap1_gpio[%d].\n",  __func__, gpio_to_irq(pdata->mdm_to_ap1_gpio));
		disable_irq(gpio_to_irq(pdata->mdm_to_ap1_gpio));
		gpio_mdm_to_ap1->irq_enabled = false;
	}

	sc8800g_gpio_onoff_ext( pdata, MDM_POWER, MDM_GPIO_OFF );
	sc8800g_gpio_onoff( pdata, MDM_GPIO_OFF, true );
	//spin_unlock_irqrestore(&mdv->power_lock, flags);
	mutex_unlock(&mdv->power_mutex);

	INFO("[%s] modem power off process done\n", __func__);
out:
	return;
}

static int sc8800g_gpio_print(struct serial_sc8800g_platform_data *pdata)
{
	struct sc8800g_gpio *gpio;
	int i;
	int val_gpio = 0;
	/*initial gpio setting*/
	for (i = 0; i < SC8800G_GPIO_MAX; i++) {
		gpio = &pdata->gpio[i];

		if ( (!gpio->name) || (!strlen(gpio->name))) {
			ERROR("[%s] invalid name for gpio %d\n", __func__, i);
			return -1;
		}

		val_gpio = gpio_get_value( gpio->pinnum);

		VDBG("[%s]: i=%d, name=%s, num=%d, type=%d, val=%d\n",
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
	gpio_set_value(121, 1); \
	mdelay(2000); \
	gpio_set_value(_pd->gpio[MDM_POWER].pinnum, 1); \
} while (0)

#define sc8800g_deassert_mdm_power(_pd) do { \
	gpio_set_value(_pd->gpio[MDM_POWER].pinnum, 0); \
	gpio_set_value(121, 1); \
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
	struct sc8800g_gpio *gpio;
	int i = 0;
	bool True = (1 == 1);

	VDBG("[%s]: onoff=[%d]\n", __func__, onoff);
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


#ifdef ENRTD

/*
 * TODO: implement full power sequence once MDM_ALIVE MDM_TO_AP1 is ready.
 */
#define SC8800G_MDM_POWER_TIMEOUT	80	/* in 100ms, total 8 seconds */
static int sc8800g_power_onoff_nv(struct serial_sc8800g_platform_data *pdata,
        int onoff) {
	int modem_alive;
	int power_timeout_100ms = SC8800G_MDM_POWER_TIMEOUT;


	if (pdata == NULL) {
		ERROR("[%s] missing platform data\n", __func__);
		return -1;
	}
	modem_alive = sc8800g_mdm_alive_asserted(pdata);

	VDBG("[%s] onoff = %d\n", __func__, onoff);
	/* TODO: lock? */
	if (onoff == 1) {
		if (modem_alive) {
			WARNING("[%s] modem has been powered up\n", __func__);
			return 0;
		}
		sc8800g_deassert_ap_resend(pdata);
		sc8800g_deassert_ap_rts(pdata);
		sc8800g_deassert_ap_rdy(pdata);
		sc8800g_deassert_mdm_power(pdata);
		mdelay(2000);
		sc8800g_assert_mdm_power(pdata);

#ifdef MDM_ALIVE_WORKAROUND
		/* mdm_alive currently be pulled in low-high-low sequence */
		/* sleep 5 seconds to make sure the abnormal sequence is gone */
		power_timeout_100ms -= 50;
		msleep(50*100);
#endif

		while ((power_timeout_100ms-- > 0) &&
				(!sc8800g_mdm_alive_asserted(pdata))) {
			msleep(100);
		}
	}

	if (onoff == 0) {
		if (!modem_alive) {
			WARNING("[%s] modem has been powered off\n", __func__);
			return 0;
		}
		sc8800g_deassert_ap_resend(pdata);
		sc8800g_deassert_ap_rts(pdata);
		sc8800g_deassert_ap_rdy(pdata);
		sc8800g_deassert_mdm_power(pdata);
		while ((power_timeout_100ms-- > 0) &&
			(sc8800g_mdm_alive_asserted(pdata))) {
			msleep(100);
		}
	}

	if (power_timeout_100ms != 0) {
		INFO("[%s] modem has been successfully powered %s in %d ms\n",
			__func__, (onoff)?"on":"off",
			100*(SC8800G_MDM_POWER_TIMEOUT - power_timeout_100ms));
	} else {
		ERROR("[%s] failed to power %s in %d ms\n",
			__func__, (onoff)?"on":"off",
				100*SC8800G_MDM_POWER_TIMEOUT);
		/* TODO: error handling */
	}

	return 0;
}

static ssize_t sc8800g_onoff_show(struct device *dev,
        struct device_attribute *attr, char *buf) {
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	int power_onoff = 0;

	VDBG("[%s]\n", __func__);
	/* check for platform data */
	if (!pdata)
		return -EINVAL;

	power_onoff = pdata->mdm_to_ap1_gpio_value;
	VDBG("[%s] mdm_to_ap1=[%d]\n", __func__, power_onoff);

	return sprintf(buf, "%d\n", power_onoff);
}

static ssize_t sc8800g_onoff_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count) {
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	int power_onoff;

	VDBG("[%s]\n", __func__);

	if (!pdata)
		return -EINVAL;

	if (sscanf(buf, "%d", &power_onoff) != 1)
		return -EINVAL;

	if (power_onoff == 0)
		sc8800g_power_onoff(pdata, PWR_OFF);
//		sc8800g_power_onoff_nv(pdata, PWR_OFF);
	else if (power_onoff == 1)
		sc8800g_power_onoff(pdata, PWR_ON);
	else
		return -EINVAL;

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

static ssize_t sc8800g_data_trans_onoff_show(struct device *dev,
        struct device_attribute *attr, char *buf) {
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	int stop_data_trans;

	VDBG("[%s]\n", __func__);
	/* check for platform data */
	if (!pdata)
		return -EINVAL;

	if (sc8800g_mdv->stop_data_trans == 0)
		stop_data_trans = 0;
	else
		stop_data_trans = 1;

	return sprintf(buf, "%d\n", stop_data_trans);
}

static ssize_t sc8800g_data_trans_onoff_store(struct device *dev,
        struct device_attribute *attr, const char *buf, size_t count) {
	struct serial_sc8800g_platform_data *pdata = dev->platform_data;
	int stop_data_trans;

	VDBG("[%s]\n", __func__);

	if (!pdata)
		return -EINVAL;

	if (sscanf(buf, "%d", &stop_data_trans) != 1)
		return -EINVAL;

	if (stop_data_trans == 0)
		sc8800g_mdv->stop_data_trans = 0;
	else if (stop_data_trans == 1)
		sc8800g_mdv->stop_data_trans = 1;
	else
		return -EINVAL;

	return count;

}
static DEVICE_ATTR(stop_data_trans, S_IRUSR | S_IWUSR | S_IRGRP,
	sc8800g_data_trans_onoff_show, sc8800g_data_trans_onoff_store);

static int sc8800g_create_sysfs_trans_attrs(struct device *dev) {

	VDBG("[%s]", __func__);

	return device_create_file(dev, &dev_attr_stop_data_trans);
}

static void sc8800g_remove_sysfs_trans_attrs(struct device *dev) {

	VDBG("[%s]", __func__);

	device_remove_file(dev, &dev_attr_stop_data_trans);
}

#endif
static inline int sc8800g_atomic_read_timeout(atomic_t *ato, int loop)
{
	if(loop <= 0)
		return 0;
	while(1 == atomic_read(ato) && loop--) {
		udelay(10);
//		usleep(1);
	}
	if(loop) {
		return 0;
	} else {
		return -1;
	}
}

static inline void sc8800g_tx_data_set(struct sc8800g_mdm_dev *mdv, const unsigned char *buf, ssize_t len)
{
	unsigned long flags;

	spin_lock_irqsave(&mdv->tx_lock, flags);
	mdv->tx.addr = (void *)buf;
	mdv->tx.len = len;
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
}

static inline void sc8800g_tx_data_clear(struct sc8800g_mdm_dev *mdv)
{
	unsigned long flags;

	spin_lock_irqsave(&mdv->tx_lock, flags);
	mdv->tx.addr = NULL;
	mdv->tx.len = 0;
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
}



static int sc8800g_write(struct sc8800g_mdm_dev *mdv, const u8 * buf,
			  int count)
{
	struct spi_transfer	t;
	struct spi_message	m;
	struct spi_device *spi = mdv->spi;

	int ret;

	DBG("[%s] %d bytes\n", __func__, count);
#ifdef SC8800_DATA_DEBUG
	hexdump(buf, count);
#endif
#if 1
	memset(&t, 0, sizeof(struct spi_transfer));
	t.tx_buf = buf;
	t.len = count;
	t.bits_per_word = SC8800G_TRANSFER_BITS_PER_WORD;
	t.speed_hz = spi->max_speed_hz;

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	ret = spi_sync(spi, &m);
#else
	ret = spi_write(spi, buf, count);
#endif
	if (ret) {
		ERROR("[%s] spi_sync failed, ret=%d\n",	__func__, ret);
	}
	return count;
}


static void sc8800g_spi_tx_complete(void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	packet_header *phead = NULL;
	int head_offset = 0;
	unsigned long flags;

	spin_lock_irqsave(&mdv->tx_lock, flags);
	if (!mdv->tx_m.status) {
		DBG("[%s] clear FLAG_TRANSFER_IN_PROGRESS\n", __func__);
		clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
		VDBG("[%s] sent %d bytes\n", __func__, mdv->tx_t.len);
#ifdef SC8800_DATA_DEBUG
		hexdump(mdv->tx_t.tx_buf,  mdv->tx_t.len);
#endif
		if (mdv->suspended)
			wake_up_interruptible(&mdv->continue_suspend);
#if 0
		if (!(mdv->tx_cirbuf.head == mdv->tx_cirbuf.tail))
			tasklet_schedule(&mdv->ap_rts_tasklet);
#endif
	}
	else {
		ERROR("[%s] spi transfer error, tx_m.status=%d\n",
			__func__, mdv->tx_m.status);
//		BUG_ON(1);
		tasklet_hi_schedule(&mdv->tx_tasklet);
		/* TODO :error handling */
	}
#ifdef SC8800_ENABLE_LOG
	INFO("[%s] de-assert ap_rts\n", __func__);
#endif
	sc8800g_deassert_ap_rts(pdata);
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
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

	if(mdv->suspended) {
		/* TODO */
		INFO("[%s] mdv->suspended\n", __func__);
	}

	if(!atomic_read(&mdv->modem_live)) {
		/* TODO */
	}
	spin_lock_irqsave(&mdv->tx_lock, flags);
#if 0
#if 0
	if(!test_and_set_bit(FLAG_TX_TASKLET_BUSY, &mdv->flags)) {
#else
	if (!test_and_set_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags)) {
#endif
#else
	if (!test_bit(FLAG_BP_RTS, &mdv->flags)) {
#endif
		VDBG("[%s]\n", __func__);
		/* TODO: check bp_rdy? */
		if (timer_pending(&mdv->bp_rdy_timer)) {
			del_timer_sync(&mdv->bp_rdy_timer);
		}

		cb = &mdv->tx_cirbuf;
		pkt = (struct sc8800g_mdm_packet *)mdv->send.buf;

		pkt->head.tag = HEADER_TAG;
		pkt->head.type = HEADER_TYPE;
		pkt->head.index = 0;
#ifndef ENABLE_SC8800_DATA_CHECKSUM
		pkt->head.header_valid = HEADER_INVALID;
#endif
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
			clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
			VDBG("[%s] nothing to do, clear FLAG_TRANSFER_IN_PROGRESS\n", __func__);
			if (sc8800g_ap_rts_asserted(pdata)) {
#ifdef SC8800_ENABLE_LOG
				INFO("[%s] de-assert ap_rts\n", __func__);
#endif
				sc8800g_deassert_ap_rts(pdata);
			}
			spin_unlock_irqrestore(&mdv->tx_lock, flags);
			return; /* nothing to send */
		}
		pkt->head.length = copied;

#ifdef ENABLE_SC8800_DATA_CHECKSUM
		pkt->head.header_valid = sc8800g_checksum((const unsigned char *)pktbuf, pkt->head.length);
#endif

		pkt_len = pkt->head.length + PACKET_HEADER_SIZE;
		pkt_len = sc8800g_align(pkt_len, PACKET_TX_ALIGNMENT);

		mdv->tx_t.tx_buf = mdv->send.buf;
		mdv->tx_t.len = (size_t) pkt_len;
		mdv->tx_t.bits_per_word = SC8800G_TRANSFER_BITS_PER_WORD;
		mdv->tx_t.speed_hz = spi->max_speed_hz;

		spi_message_init(&mdv->tx_m);

		mdv->tx_m.context = mdv;
		mdv->tx_m.complete = sc8800g_spi_tx_complete;
		spi_message_add_tail(&mdv->tx_t, &mdv->tx_m);

		if ((ret = spi_async(spi, &mdv->tx_m)) != 0) {
			/* enqueue spi message failed, try later */
			ERROR("[%s] spi_async failed, ret=%d\n", __func__, ret);
#if 0
			clear_bit(FLAG_TX_TASKLET_BUSY, &mdv->flags);
#else
			clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
#endif
			tasklet_hi_schedule(&mdv->tx_tasklet);
			cb->tail = origin_cirbuf_tail;
		}

		clear_bit(FLAG_BP_RDY, &mdv->flags);
	} else {
	        /* RX currently in transfer, schedule */
                if (printk_ratelimit())
                        DBG("[%s] FLAG_BP_RTS\n", __func__);
                tasklet_hi_schedule(&mdv->tx_tasklet);
	}
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
}

/* AP--BP handshaking */
static int sc8800g_tty_rx(struct sc8800g_mdm_dev *mdv, unsigned char *buf, ssize_t len)
{
	struct tty_struct *tty = mdv->tty;

	DBG("[%s] len=%d\n", __func__, len);
#ifdef SC8800_DATA_DEBUG
	hexdump(buf, len);
#endif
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

static packet_header *sc8800g_rx_find_header(void *buf, int len, int *offset)
{
	u8 *phead = (u8 *)buf;
	int find = 0;
	int i = len;

	while(i > 0) {
		if((((packet_header *)phead)->tag == HEADER_TAG) &&
			(((packet_header *)phead)->type == HEADER_TYPE)) {
			find = 1;
			*offset = len-i;
			break;
		}
		phead++;
		i--;
	}
	if(find)
		return (packet_header *)phead;
	else
		return NULL;
}

#ifdef ENABLE_SC8800_DATA_CHECKSUM
static inline int sc8800g_rx_checksum_valid(packet_header *phead)
{
	static int error_times = 0;
	uint val_checksum = 0;
	int ret = 0;

	val_checksum = sc8800g_checksum( (unsigned char *)phead + PACKET_HEADER_SIZE, phead->length );
	if ( phead->header_valid != val_checksum) {
		ret = -1;
		if ( error_times <= CHECKSUM_ERROR_PRINT_TIMES )
			error_times ++;
		if ( error_times < CHECKSUM_ERROR_PRINT_TIMES ) {
			ERROR("[%s] phead->header_valid=[%d], val_checksum=[%d]", __func__, phead->header_valid, val_checksum);
			error_hexdump((void*)phead, phead->length + PACKET_HEADER_SIZE );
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

/* check packet header. */
static inline int sc8800g_rx_header_valid(packet_header *phead)
{
	if ((phead->length > MAX_RX_PACKET_LENGTH)) {
		return -1;
	} else {		/* ok */
		return 0;
	}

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

#ifdef ENABLE_SC8800_DATA_CHECKSUM
	sc8800g_rx_checksum_valid(phead);
#endif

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
#ifdef ENABLE_SC8800_AP_RDY_DELAY
	u64 nsec_diff = 0, nsec_end = 0;
#endif

	/* serialized by spi master controller */
	spin_lock_irqsave(&mdv->tx_lock, flags);
	if (mdv->rx_m.status) {
		ERROR("[%s] spi transfer error, rx_m.status=%d\n",
			__func__, mdv->rx_m.status);
	//	BUG_ON(1);

//		clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
		return tasklet_hi_schedule(&mdv->rx_tasklet);
		/* TODO: error handling */
	}

	if (mdv->rx_look_for_header) {
		phead = (packet_header *) mdv->recv.buf;
		if (sc8800g_rx_check_header(phead) != 0) {
		//	BUG_ON(1);
			if (mdv->rx_retry++ < SPI_RX_MAX_RETRY) {
				/* schedule re-send */
				if (!sc8800g_ap_resend_asserted(pdata)) {
					VDBG("[%s] assert ap_resend\n", __func__);
					sc8800g_assert_ap_resend(pdata);
					udelay(10);
				}
				goto out;
			} else {
				/* TODO: error handling */
				ERROR("[%s] retried %d times, can't get header!\n",
					__func__, SPI_RX_MAX_RETRY);
				mdv->rx_retry = 0;
				VDBG("[%s] de-assert ap_resend\n", __func__);
				sc8800g_deassert_ap_resend(pdata);
				udelay(10);
				goto out;
			}
		}
		mdv->rx_look_for_header = 0;
		mdv->rx_retry = 0;
		mdv->rx_packet_size = phead->length;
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

#ifdef ENABLE_SC8800_AP_RDY_DELAY
		nsec_end = cpu_clock(UINT_MAX);
		nsec_diff = nsec_end - mdv->nsec_rx_start;

		if ( (nsec_diff / 1000 ) < 1010 && nsec_diff > 0 ) {
			udelay((1010 - ((int)nsec_diff / 1000)));
		}
#endif

		if (unlikely(sc8800g_ap_resend_asserted(pdata))) {
			VDBG("[%s] de-assert ap_resend\n", __func__);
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
		DBG("[%s] rx_bytes_left=%d payload_size=%d\n", __func__,
			mdv->rx_bytes_left, payload_size);
		mdv->rx_bytes_left -= payload_size;
#ifndef RX_ASSEMBLE
		sc8800g_tty_rx(mdv, mdv->recv.buf, payload_size);
#endif
		//BUG_ON(mdv->rx_bytes_left != 0);
	}


	if (mdv->suspended)
		wake_up_interruptible(&mdv->continue_suspend);
check_for_schedule:
	if (mdv->rx_bytes_left) {
		/* schedule next rx */
#if 0
		DBG("[%s] rx_bytes_left=%d clear FLAG_TRANSFER_IN_PROGRESS\n",
			__func__, mdv->rx_bytes_left);
		clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
#else
		DBG("[%s] rx_bytes_left=%d, schedule next rx\n",
			__func__, mdv->rx_bytes_left);
#endif
		tasklet_hi_schedule(&mdv->rx_tasklet);
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
		return ;
	} else {

#ifdef RX_ASSEMBLE
		/* got everything, push to tty core */
		sc8800g_tty_rx(mdv, mdv->recv.buf + PACKET_HEADER_SIZE,
				mdv->rx_packet_size);
#endif
		mdv->rx_packet_size = 0;
		mdv->rx_look_for_header = 1;
	}

out:
	DBG("[%s] clear FLAG_BP_RTS\n", __func__);
	clear_bit(FLAG_BP_RTS, &mdv->flags);
#ifdef SC8800_ENABLE_LOG
	INFO("[%s] de-assert ap_rdy#\n", __func__);
#endif
	sc8800g_deassert_ap_rdy(pdata);
#if 0
	DBG("[%s] clear FLAG_TRANSFER_IN_PROGRESS\n", __func__);
	clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
#endif

#if 0
	if (!(mdv->tx_cirbuf.head == mdv->tx_cirbuf.tail))
		tasklet_schedule(&mdv->ap_rts_tasklet);
#endif
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
}

static void sc8800g_rx_tasklet(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *) data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	int temp;
	int ret;
	unsigned long flags;

	spin_lock_irqsave(&mdv->tx_lock, flags);
#if 0
	if (!test_and_set_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags)) {
#else
	if (!test_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags)) {
#endif

#ifdef ENABLE_SC8800_AP_RDY_DELAY
		mdv->nsec_rx_start = cpu_clock(UINT_MAX);
#endif

		if (!sc8800g_ap_rdy_asserted(pdata)) {
#ifdef SC8800_ENABLE_LOG
			INFO("[%s] assert ap_rdy#\n", __func__);
#endif
			sc8800g_assert_ap_rdy(pdata);
		} else {
			DBG("[%s] start next rx\n", __func__);
		}

		if (mdv->rx_look_for_header) {
			/* receiving for packet header */
			mdv->rx_t.rx_buf = mdv->recv.buf;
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
				&mdv->recv.buf[RX_FIRST_PACKET_LENGTH];
#else
			mdv->rx_t.rx_buf = mdv->recv.buf;
#endif
			if (mdv->rx_bytes_left > RECV_BUFFER_SIZE) {
				ERROR("[%s] jumbo packet? mdv->rx_bytes_left = %d",
					__func__, mdv->rx_bytes_left);
				//BUG_ON(1);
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
	//		clear_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags);
			clear_bit(FLAG_BP_RTS, &mdv->flags);
			tasklet_hi_schedule(&mdv->rx_tasklet);
			spin_unlock_irqrestore(&mdv->tx_lock, flags);
			return;
		}

	} else {
		/* TX currently in transfer, schedule */
		if (printk_ratelimit())
			DBG("[%s] FLAG_TRANSFER_IN_PROGRESS\n", __func__);
		tasklet_hi_schedule(&mdv->rx_tasklet);
	}
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
}

static int sc8800g_read(struct sc8800g_mdm_dev *mdv, void *buffer, int length)
{
	struct spi_transfer	t;
	struct spi_message	m;
	struct spi_device *spi = mdv->spi;

	int offset = 0;
	int temp_size = 0;
	//int len = length;
	int ret = 0;
#ifdef CONFIG_MODEM_PERF_PROFILING
	ktime_t start, diff;
#endif
	DBG("[%s]\n", __func__);

	memset(&t, 0, sizeof(struct spi_transfer));

	while (length) {
	#ifdef CONFIG_MODEM_PERF_PROFILING
		start = ktime_get();
	#endif
		temp_size = (length >= RECV_SIZE_ONE_LOOP) ? RECV_SIZE_ONE_LOOP : length;

		t.rx_buf = buffer + offset;
		t.len = (size_t) temp_size;
		t.bits_per_word = SC8800G_TRANSFER_BITS_PER_WORD;
		t.speed_hz = spi->max_speed_hz;

		spi_message_init(&m);
		spi_message_add_tail(&t, &m);
		ret = spi_sync(spi, &m);

		if (ret) {
			ERROR("%s: read from modem device error!",
				 __func__);
			break;
		}
		offset += temp_size;
		length -= temp_size;

	#ifdef CONFIG_MODEM_PERF_PROFILING
		diff = ktime_sub(ktime_get(), start);
		mdv->perf.rbytes_drv += temp_size;
		mdv->perf.rtime_spi =	ktime_add(mdv->perf.rtime_spi, diff);
	#endif

	}
	//if(len >= 48) {
		//printk("============read data convert========");
		//sc8800g_convert_data((u8 *)buffer, len);
	//}

	DBG("[%s] read %d bytes: \n", __func__, offset);
#ifdef SC8800_DATA_DEBUG
	hexdump(buffer, offset);
#endif
	return ret;
}
#if 0
/*
 * run in a kernel thread (mdv->rx_thread).
 */
static int sc8800g_rx_irq_process(struct sc8800g_mdm_dev *mdv)
{
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	packet_header *phead = NULL;
	int head_offset = 0;
	int bytes_read;
	int bytes_to_read, bytes_to_read_align;
	int ret = -1;

	/* TODO: lock */
	DBG("[%s]++\n", __func__);
	if(test_and_clear_bit(FLAG_BP_RTS, &mdv->flags)) {
		ret = sc8800g_atomic_read_timeout(&mdv->tx_pending, 1000);
		if(ret < 0) {
			ERROR("[%s] tx still pending, 10ms timeout\n", __func__);
			return ret;
		}

		atomic_set(&mdv->rx_pending, 1);
		mdv->transfer_pending = 1;

		DBG("[%s] assert ap_rdy#\n", __func__);
		sc8800g_assert_ap_rdy(pdata);
		/* TODO: JC find out why delay 100us here */
	//	udelay (100);

		ret = sc8800g_read(mdv, mdv->recv.buf, RX_FIRST_PACKET_LENGTH);
		if(ret < 0) {
			ERROR("[%s] sc8800g read error!\n", __func__);
			goto rx_end;
		}

		phead = sc8800g_rx_find_header(mdv->recv.buf, RX_FIRST_PACKET_LENGTH, &head_offset);
		if(!phead){
			ERROR("[%s] RX Header NOT found!\n", __func__);
			ret = -1;
			goto rx_end;
		}

		//if(head_offset > 0)
		//	MODEM_INFO("RX: header corrected\n");
		ret = sc8800g_rx_header_valid(phead);
		if(ret < 0) {
			ERROR("[%s] RX: Header invalid!\n", __func__);
			goto rx_end;
		}

		//MODEM_INFO("packet info: tag = %04x, type = %04x, len = %04x, index = %d\n",
		//	packet->tag, packet->type, packet->length, packet->index);
		bytes_read = RX_FIRST_PACKET_LENGTH - PACKET_HEADER_SIZE - head_offset;

		if(phead->length > bytes_read) {
			bytes_to_read = phead->length - bytes_read;
			bytes_to_read_align = sc8800g_align(bytes_to_read, PACKET_RX_ALIGNMENT);
			ret = sc8800g_read(mdv, mdv->recv.buf + RX_FIRST_PACKET_LENGTH, bytes_to_read_align);
			if(ret < 0) {
				ERROR("[%s] Read left data error!\n", __func__);
				goto rx_end;
			}
			INFO("[%s] RX: left len: %d, align to %d!\n", __func__, bytes_to_read, bytes_to_read_align);
		}

		/*Pull AP_RDY to HIGH  and clear rx_pending before sending the data to
		 * tty core.
		 */

//		sc8800g_tty_rx (mdv,(unsigned char *)phead + PACKET_HEADER_SIZE, phead->length);

rx_end:
		DBG("[%s]set AP_RDY to High, MDM_RTS=%d\n", __func__, gpio_get_value(pdata->gpio[MDM_RTS].pinnum));
		sc8800g_deassert_ap_rdy(pdata);

		atomic_set(&mdv->rx_pending, 0);
		mdv->transfer_pending = 0;

		if (ret == 0)
			sc8800g_tty_rx(mdv,(unsigned char *)phead + PACKET_HEADER_SIZE, phead->length);

		if (mdv->suspended)
			wake_up_interruptible(&mdv->continue_suspend);

		#ifdef CONFIG_MODEM_PERF_THREAD
		if(1 == atomic_read(&mdv->wait_rx)) {
			atomic_set(&mdv->wait_rx, 0);
		}
		#endif

	}
	DBG("[%s]--\n", __func__);
	return ret;
}

static int sc8800g_rx_thread(void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
#ifdef CONFIG_MODEM_PERF_PROFILING
	ktime_t start, diff;
#endif
	do {
		set_current_state(TASK_INTERRUPTIBLE);
		if (!test_bit(FLAG_BP_RTS, &mdv->flags))
			schedule();
		set_current_state(TASK_RUNNING);
	#ifdef CONFIG_MODEM_PERF_PROFILING
		start = ktime_get();
	#endif
		mutex_lock(&mdv->rw_mutex);
		mutex_lock(&mdv->close_mutex);
		if (mdv->mdm_closed != 1) {
			sc8800g_rx_irq_process(mdv);
		} else {
			/*modem has been closed, skip to handle rx process*/
			clear_bit(FLAG_BP_RTS, &mdv->flags);
		}
		mutex_unlock(&mdv->close_mutex);
		mutex_unlock(&mdv->rw_mutex);
	#ifdef CONFIG_MODEM_PERF_PROFILING
		diff = ktime_sub(ktime_get(), start);
		mdv->perf.rtime_drv =	ktime_add(mdv->perf.rtime_drv, diff);
	#endif

	} while (!kthread_should_stop());

	return 0;
}
#endif
static int sc8800g_wait_for_send(struct sc8800g_mdm_dev *mdv)
{
	long timeout = TX_END_WAIT_TIMEOUT;
	atomic_set(&mdv->tx_done, 0);

	timeout = wait_event_interruptible_timeout(mdv->tx_end_wait,
		(atomic_read(&mdv->tx_done)!=0), TX_END_WAIT_TIMEOUT);

	if (!timeout && !atomic_read(&mdv->tx_done))
		return -ETIME;
	else
		return 0;

}
/* local functions */
static int sc8800g_tty_open(struct tty_struct *tty, struct file *filp)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(tty->dev);

	DBG("[%s]\n", __func__);
	mdv->tty = tty;
	/* TODO: a better lock */
	mutex_lock(&mdv->close_mutex);
	mdv->mdm_closed = 0;
	mutex_unlock(&mdv->close_mutex);
	uart_circ_clear(&mdv->tx_cirbuf);
	return 0;
}

static void sc8800g_tty_close(struct tty_struct *tty, struct file *filp)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(tty->dev);

	DBG("[%s]\n", __func__);
#ifdef HAS_GPIO_TRIGGER
	pull_trigger(0);
#endif
	/* TODO: a better lock */
	cancel_work_sync(&mdv->tx_work);

	mutex_lock(&mdv->close_mutex);
	mdv->mdm_closed = 1;
	mutex_unlock(&mdv->close_mutex);

}

#if 0
static struct sc8800g_mdm_packet *sc8800g_tx_pack_data(struct sc8800g_mdm_dev *mdv, int *len)
{
	struct sc8800g_mdm_packet *pkt;

	pkt = (struct sc8800g_mdm_packet *)mdv->send.buf;

	pkt->head.tag = HEADER_TAG;
	pkt->head.type = HEADER_TYPE;
	pkt->head.length = mdv->tx.len;
	pkt->head.index = 0;//no sense
	pkt->head.header_valid = HEADER_INVALID;//no sense

	/*TODO: CACY: clear all data to ZERO before copying
	 * the data in. Need to evaluate this later
	 */
	memset((void *)pkt->data, 0x00, SEND_BUFFER_SIZE);

	memcpy((void *)pkt->data, mdv->tx.addr, mdv->tx.len);

	*len = pkt->head.length + PACKET_HEADER_SIZE;

	return pkt;

}
static int sc8800g_ap_rts_request(struct sc8800g_mdm_dev *mdv)
{
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	int i;
	int mdm_rts;

	/* mdm_rdy should be high before asserting ap_rts */
	if (unlikely(sc8800g_mdm_rdy_asserted(pdata))) {
		WARNING("[%s] mdm_rdy# asserted, skip asserting ap_rts\n",
			__func__);
		return -EAGAIN;
	}

	if (unlikely(test_bit(FLAG_BP_RTS, &mdv->flags))) {
		WARNING("[%s] mdm_rts# asserted, skip asserting ap_rts\n",
			__func__);
		return -EAGAIN;
	}

#if 0
	/* mdm_rts should be high before asserting ap_rts */
	for (i = 0; i < 2000; i++) {
		if (sc8800g_mdm_rts_asserted(pdata)) {
			udelay(10);
		} else {
			break;
		}
	}

	if (sc8800g_mdm_rts_asserted(pdata))
		goto err_ret;
#endif

	if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
		DBG("[%s] de-assert ap_rts\n", __func__);
		sc8800g_deassert_ap_rts(pdata);
		udelay(10);
	}

	DBG("[%s] assert ap_rts\n", __func__);
	sc8800g_assert_ap_rts(pdata);

	if (unlikely(test_bit(FLAG_BP_RTS, &mdv->flags))) {
		ERROR("[%s] mdm_rts# asserted during asserting ap_rts\n",
			__func__);
		/* TODO JC: handle collision */
		WARN_ON(1);
	}
	/* TODO JC: add a timer to time-out for BP_RDY */
	/*TODO: CACY:Need to check whether BP_RDY is issued?*/
	return 0;
}
static void sc8800g_tx_work(struct work_struct * work)
{
	struct sc8800g_mdm_dev *mdv = container_of(work, struct sc8800g_mdm_dev, tx_work);
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	struct sc8800g_mdm_packet *pkt = NULL;
	unsigned long flags;
	int pkt_len;
	int ret = -1;

	if(mdv->suspended) {
		goto tx_work_end;
	}

	if(!atomic_read(&mdv->modem_live))
		goto tx_work_end;

	/* TODO: should lock with interrupt disabled, spin_lock_irqsave() */
	spin_lock_irqsave(&mdv->tx_lock, flags);
	if(!mdv->tx.addr || (0 == mdv->tx.len)) {
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
		goto tx_work_end;
	}
	spin_unlock_irqrestore(&mdv->tx_lock, flags);

	if(test_and_clear_bit(FLAG_BP_RDY, &mdv->flags)) {
		ret = sc8800g_atomic_read_timeout(&mdv->rx_pending, 2000);
		if(ret < 0) {
			ERROR("[%s] rx still pending, 20ms timeout.\n", __func__);
			goto tx_work_end;
		}

		atomic_set(&mdv->tx_pending, 1);
		mdv->transfer_pending = 1;

		pkt = sc8800g_tx_pack_data(mdv, &pkt_len);

		pkt_len = sc8800g_align(pkt_len, PACKET_TX_ALIGNMENT);

		ret = sc8800g_write(mdv, (const u8 *)pkt, pkt_len);
		if(ret < 0) {
			ERROR("[%s] sc8800g tx error, ret=%d\n", __func__, ret);
		}

		atomic_set(&mdv->tx_pending, 0);
		mdv->transfer_pending = 0;
	}

tx_work_end:
	/*deassert ap_rts*/
	DBG("[%s] de-assert ap_rts\n", __func__);
	sc8800g_deassert_ap_rts(pdata);
	atomic_set(&mdv->tx_done, (ret < 0)? 0:1);
	wake_up_interruptible(&mdv->tx_end_wait);
	return;
}
/*
 *
 */
static int sc8800g_tty_write(struct tty_struct *tty,
			const unsigned char *buf, int count)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(tty->dev);
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	int ret;
	unsigned long flags;
#ifdef HAS_GPIO_TRIGGER
	pull_trigger(1);
#endif

	DBG("[%s] ++, count=%d bytes in_atomic=%d in_interrupt=%d.\n", __func__, count, in_atomic(), in_interrupt());
	//	hexdump(buf, count);

	if (unlikely(!mdv)) {
		ERROR("[%s] missing mdv\n", __func__);
		return -EINVAL;
	}

	if (mdv->suspended) {
		ERROR("[%s] sc8800g is suspending!\n", __func__);
		return -EINVAL;
	}

	if (!atomic_read(&mdv->modem_live)) {
		ERROR("[%s] sc8800g is not alive!\n", __func__);
		return -EINVAL;
	}

	if (1 == atomic_read(&mdv->tx_pending)) {
		ERROR("[%s] sc8800g tx buffer pending!\n", __func__);
		return -EAGAIN;
	}
	mutex_lock(&mdv->rw_mutex);
	sc8800g_tx_data_set(mdv, buf, count);

	spin_lock_irqsave(&mdv->tx_lock, flags);
	ret = sc8800g_ap_rts_request(mdv);
	spin_unlock_irqrestore(&mdv->tx_lock, flags);

	if (ret < 0) {
		ERROR("[%s] sc8800g_ap_rts_request failed, ret=%d\n", __func__, ret);
		goto out;
	}
	ret = sc8800g_wait_for_send(mdv);
	if (ret < 0) {
		ERROR("[%s] sc8800g tx wait finish timeout\n", __func__);
	}

out:
	if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
		DBG("[%s] de-assert ap_rts\n", __func__);
		sc8800g_deassert_ap_rts(pdata);
	}
	mutex_unlock(&mdv->rw_mutex);
	sc8800g_tx_data_clear(mdv);
	if (mdv->suspended)
		wake_up_interruptible(&mdv->continue_suspend);


#ifdef HAS_GPIO_TRIGGER
	pull_trigger(0);
#endif
	DBG("[%s] -- ret=%d count=%d\n", __func__, ret, count);
	if (ret < 0)
		return ret;
	else
		return count;
}
static int sc8800g_tty_write_room(struct tty_struct *tty)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(tty->dev);

	int room = -ENODEV;

	if (!mdv)
		goto exit;
#if 0
	if(!(mdv->send.alloc)) {
		goto exit;
		}
#endif
	room = SEND_BUFFER_SIZE;
exit:
	DBG("[%s] write_room=%d\n", __func__, room);
	return room;
}
#else

#define AP_RTS_RETRY_TIMEOUT	(3*HZ) 	/* 3 second timeout */
#define AP_RTS_RETRY_PERIOD	(HZ/1000) /* 1ms */
#define NO_COLLISION_DETECTION
#ifdef NO_COLLISION_DETECTION
static void sc8800g_ap_rts_request(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;

	/* TODO: lock in modem hasn't been powered up */
	if (!test_and_set_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags)) {
		spin_lock_irqsave(&mdv->tx_lock, flags);
		if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
			WARNING("[%s] ap_rts# has been asserted\n", __func__);
			clear_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags);
			spin_unlock_irqrestore(&mdv->tx_lock, flags);
			return;
		}

		/* last_ap_rts_jiffies initialization */
		if (!mdv->last_ap_rts_jiffies)
			mdv->last_ap_rts_jiffies = jiffies;

		/* mdm_rdy should be de-asserted before asserting ap_rts */
		if (unlikely(sc8800g_mdm_rdy_asserted(pdata))) {
			if (printk_ratelimit())
				INFO("[%s] mdm_rdy# asserted, skip asserting ap_rts\n",
					__func__);
			goto schedule_for_later_exec;
		}

#ifdef SC8800_ENABLE_LOG
		INFO("[%s] assert ap_rts\n", __func__);
#endif
		sc8800g_assert_ap_rts(pdata);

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
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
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
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
	} else { /* if (!test_and_set()) */
		ERROR("[%s] skip\n", __func__);
	}
	return;
}

#else
#if 0
static void sc8800g_ap_rts_request(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;

	/* TODO: lock in modem hasn't been powered up */
	if (!test_and_set_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags)) {
		spin_lock_irqsave(&mdv->tx_lock, flags);
		if (unlikely(sc8800g_ap_rts_asserted(pdata))) {
			WARNING("[%s] ap_rts# has been asserted\n", __func__);
			clear_bit(FLAG_AP_RTS_REQUESTING, &mdv->flags);
			spin_unlock_irqrestore(&mdv->tx_lock, flags);
			return;
		}
#if 0
		/* skip asserting if we are in a tx or rx */
		if ((test_bit(FLAG_BP_RTS, &mdv->flags) ||
			(test_bit(FLAG_TRANSFER_IN_PROGRESS, &mdv->flags))))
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
			//BUG_ON(1);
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
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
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
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
	} else { /* if (!test_and_set()) */
		ERROR("[%s] skip\n", __func__);
	}
	return;
}
#endif
#endif

/* atomic version */
static int sc8800g_tty_write(struct tty_struct *tty,
					const unsigned char *buf, int count)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(tty->dev);
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;
	int bs;	/* max available consecutive buffer size */
	struct circ_buf *cb; /* a circular buffer */
	int buffered = 0;

	/* TODO: lock with power */
	if (unlikely(!mdv || !mdv->tx_cirbuf.buf)) {
		ERROR("[%s] missing mdv or mdv->tx_buf.buf\n", __func__);
		return -ENODEV;
	}

	DBG("[%s] +count=%d\n", __func__, count);
	cb = &mdv->tx_cirbuf;
	spin_lock_irqsave(&mdv->tx_lock, flags);
#if 0
	if (!(cb->head == cb->tail)) {
		if (printk_ratelimit())
			DBG("[%s] -buffered=%d &mdv->flags=0x%lX\n", __func__, buffered, mdv->flags);
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
		tasklet_schedule(&mdv->ap_rts_tasklet);
		return 0;
	}
#endif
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
	DBG("[%s] -buffered=%d &mdv->flags=0x%lX\n", __func__, buffered, mdv->flags);
	mdv->last_ap_rts_jiffies = 0; /* new write */
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
#ifdef AP_RTS_REQUEST_IN_TASKLET
	tasklet_schedule(&mdv->ap_rts_tasklet);
#else
	sc8800g_ap_rts_request((unsigned long)mdv);
#endif
	return buffered;
}

static int sc8800g_tty_write_room(struct tty_struct *tty)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(tty->dev);
	unsigned long flags;
	struct circ_buf *cb; /* a circular buffer */
	int room;

	if (unlikely(!mdv || !mdv->tx_cirbuf.buf)) {
		ERROR("[%s] missing mdv or mdv->tx_buf.buf\n", __func__);
		return -ENODEV;
	}

	cb = &mdv->tx_cirbuf;
	spin_lock_irqsave(&mdv->tx_lock, flags);
	room = CIRC_SPACE(cb->head, cb->tail, SC8800G_TX_BUFSIZE);
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
exit:
//	VDBG("[%s] write_room=%d\n", __func__, room);
	return room;
}

static struct sc8800g_mdm_packet *sc8800g_tx_pack_data(struct sc8800g_mdm_dev *mdv, int *len)
{
	struct sc8800g_mdm_packet *pkt;

	pkt = (struct sc8800g_mdm_packet *)mdv->send.buf;

	pkt->head.tag = HEADER_TAG;
	pkt->head.type = HEADER_TYPE;
	pkt->head.length = mdv->tx.len;
	pkt->head.index = 0;//no sense
#ifdef ENABLE_SC8800_DATA_CHECKSUM
	pkt->head.header_valid = sc8800g_checksum((const unsigned char *)mdv->tx.addr, mdv->tx.len);//no sense
#else
	pkt->head.header_valid = HEADER_INVALID;//no sense
#endif

	/*TODO: CACY: clear all data to ZERO before copying
	 * the data in. Need to evaluate this later
	 */
	memset((void *)pkt->data, 0x00, SEND_BUFFER_SIZE);

	memcpy((void *)pkt->data, mdv->tx.addr, mdv->tx.len);

	*len = pkt->head.length + PACKET_HEADER_SIZE;

	return pkt;

}
#endif


static void sc8800g_tty_flush_buffer(struct tty_struct *tty)
{
	DBG("[%s]\n", __func__);
}

static int sc8800g_tty_chars_in_buffer(struct tty_struct *tty)
{
//	DBG("[%s]\n", __func__);
	return 0;
}

static void sc8800g_tty_throttle(struct tty_struct *tty)
{
	DBG("[%s]\n", __func__);
}

static void sc8800g_tty_unthrottle(struct tty_struct *tty)
{
	DBG("[%s]\n", __func__);
}

static int sc8800g_tty_ioctl(struct tty_struct *tty, unsigned int cmd, unsigned long arg)
{
	DBG("[%s] cmd=0x%X\n", __func__, cmd);
	return -ENOIOCTLCMD;
}

const struct tty_operations sc8800g_tty_ops = {
	.open = sc8800g_tty_open,
	.close = sc8800g_tty_close,
	.write = sc8800g_tty_write,
	.write_room = sc8800g_tty_write_room,
	.flush_buffer = sc8800g_tty_flush_buffer,
	.chars_in_buffer = sc8800g_tty_chars_in_buffer,
#if 0
	.throttle = sc8800g_tty_throttle,
	.unthrottle = sc8800g_tty_unthrottle,
#endif
	.ioctl = sc8800g_tty_ioctl,
};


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

static irqreturn_t sc8800g_irq_crash(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	VDBG("[%s]\n", __func__);

	if ( data == NULL ) {
		ERROR("[%s] data=NULL", __func__);
		goto out;
	}
	mdv = data;
	schedule_work(&mdv->crash_notify_work);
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

	VDBG("[%s]\n", __func__);
	spin_lock_irqsave(&mdv->tx_lock, flags);
#ifdef SC8800_ENABLE_LOG
	INFO("[%s] got lock\n", __func__);
#endif
	if(mdv->suspended) {
		VDBG("[%s] sc8800g is suspending!\n", __func__);
		goto out;
	}

	if(!atomic_read(&mdv->modem_live)) {
		VDBG("[%s] sc8800g is not alive!\n", __func__);
		goto out;
	}
#if 0
	if (!use_tasklet) {
		spin_lock_irqsave(&mdv->tx_lock, flags);
		if(unlikely((!mdv->tx.addr || (0 == mdv->tx.len)))) {
			spin_unlock_irqrestore(&mdv->tx_lock, flags);
			VDBG("[%s] sc8800g tx buffer is not ready.\n", __func__);

			goto out;
		}
		spin_unlock_irqrestore(&mdv->tx_lock, flags);
	}
#endif
	set_bit(FLAG_BP_RDY, &mdv->flags);

	if (use_tasklet)
		tasklet_hi_schedule(&mdv->tx_tasklet);
	else
		queue_work(mdv->tx_workqueue, &mdv->tx_work);

out:
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
	return IRQ_HANDLED;
}

static irqreturn_t sc8800g_irq_mdm_to_ap1(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = NULL;
	struct serial_sc8800g_platform_data *pdata = NULL;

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

static irqreturn_t sc8800g_irq_rts(int irq, void *data)
{
	struct sc8800g_mdm_dev *mdv = data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	unsigned long flags;
	VDBG("[%s]\n", __func__);

	spin_lock_irqsave(&mdv->tx_lock, flags);
	VDBG("[%s] got lock\n", __func__);
	if(!atomic_read(&mdv->modem_live)) {
		VDBG("[%s] sc8800g is not alive!\n", __func__);
		goto out;
	}

	set_bit(FLAG_BP_RTS, &mdv->flags);

	if (use_tasklet)
		tasklet_hi_schedule(&mdv->rx_tasklet);
	else
		wake_up_process(mdv->rx_thread);
out:
	spin_unlock_irqrestore(&mdv->tx_lock, flags);
	return IRQ_HANDLED;
}

static int sc8800g_irq_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_IRQ_STATE onoff, struct sc8800g_mdm_dev *mdv) {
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

	if ( onoff == MDM_IRQ_REQ) {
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

		ret = request_irq(mdv->mdm_to_ap1_irq, sc8800g_irq_mdm_to_ap1, IRQF_TRIGGER_FALLING, "MDM TO AP 1", mdv);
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
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: enable mdm_to_ap1_irq[%d] wake-up.\n", __func__, mdv->mdm_to_ap1_irq);
				enable_irq_wake(mdv->mdm_to_ap1_irq);
			}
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
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: disable mdm_to_ap1_irq[%d] wake-up.\n", __func__, mdv->mdm_to_ap1_irq);
				disable_irq_wake(mdv->mdm_to_ap1_irq);
			}
			if (gpio_mdm_to_ap1->irq_enabled == true) {
				INFO("[%s]: disable sim_door_irq[%d] wake-up.\n", __func__, mdv->sim_door_irq);
				disable_irq_wake(mdv->sim_door_irq);
			}
		}
	}
end:
	return ret;
}

static int sc8800g_power_onoff(struct serial_sc8800g_platform_data *pdata, MODEM_PWR_STATE onoff)
{
	struct sc8800g_gpio* g_mdm_pwr = NULL;
	struct sc8800g_gpio* g_mdm_state = NULL;
	struct sc8800g_gpio* g_mdm_to_ap1 = NULL;
	int ret = 0;
	int val_alive = 0;
	int val_power = 0;
	int i = 0;

	if ( pdata == NULL ) {
		VDBG("[%s] pdata == NULL\n", __func__);
		return -1;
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

	if ( onoff == PWR_ON ) {
		/* power on modem */
		INFO("[%s] power on modem\n", __func__);

		if (val_power == 0) {
			int alive_hi_count = 0;
			int val_alive_new = 0;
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
			/* pull nboot to high because it will enter radiorouter mode if NBOOT is low */
			sc8800g_gpio_onoff_ext(pdata, MDM_NBOOT, MDM_GPIO_ON);
			/* set AP side gpio output pins to default setting*/
			gpio_set_value(pdata->gpio[AP_RDY].pinnum, 1);
			gpio_set_value(pdata->gpio[AP_RTS].pinnum, 0);
			gpio_set_value(pdata->gpio[AP_RESEND].pinnum, 0);

			/* set MDM_POWER to high */
			gpio_set_value(g_mdm_pwr->pinnum, 1);
			mdelay(50);
			sc8800g_gpio_print_ext(pdata, MDM_POWER);
			sc8800g_gpio_print_ext(pdata, MDM_ALIVE);

			/* Wait MDM_ALIVE high for 10 seconds */
			for ( i = 0; i < 200; i++ ) {
				/* print message every 500 ms */
				if ( i % 10 == 0 ) {
					sc8800g_gpio_print_ext(pdata, MDM_POWER);
					sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
				}
				/* get MDM_ALIVE value*/
				val_alive_new = gpio_get_value(g_mdm_state->pinnum);
				VDBG("[%s] PWR_STATE: [%s]=[%d]\n", __func__, g_mdm_state->name, val_alive_new);
				if (val_alive_new != val_alive) {
					if (val_alive_new == 1) {
						alive_hi_count++;
						if (alive_hi_count >= 2 ) {
							break;
						}
					}
					val_alive = val_alive_new;
				}
				mdelay(50);
			}
			INFO("[%s] PWR_STATE: [%s]=[%d]\n", __func__, g_mdm_state->name, val_alive_new);

			VDBG("[%s] sc8800g_gpio_onoff+\n", __func__);
			ret = sc8800g_gpio_onoff(pdata, MDM_GPIO_ON, false);
			VDBG("[%s] sc8800g_gpio_onoff-, r=[%d]\n", __func__, ret);
			pdata->mdm_to_ap1_gpio_value = gpio_get_value(g_mdm_to_ap1->pinnum);
			sc8800g_irq_onoff( pdata, MDM_IRQ_ENABLE,  sc8800g_mdv );
			mutex_unlock(&sc8800g_mdv->power_mutex);
		} else {
			INFO("[%s] MDM_POWER already high\n", __func__);
		}
		sc8800g_gpio_print_ext(pdata, MDM_POWER);
		sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);
		sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
		INFO("[%s] power on modem done\n", __func__);
	} else if ( onoff == PWR_OFF ){
		/* power off modem */
		INFO("[%s] power off modem\n", __func__);
		INFO("[%s] flags=[0x%x]\n", __func__, sc8800g_mdv->flags);
		if (val_power == 1) {
			/*wait 6 secs for CPOF MDM_TO_AP1 irq trigger*/
			for ( i = 0; i < ( 1000 * POWER_MDM_TO_AP1_WAIT_TIMEOUT ); i++ ) {
				if ( gpio_get_value(g_mdm_pwr->pinnum) == 0 ) {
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
			INFO("[%s] Disable IRQ\n", __func__);
			sc8800g_irq_onoff( pdata, MDM_IRQ_DISABLE,  sc8800g_mdv );
			INFO("[%s] flags=[0x%x]\n", __func__, sc8800g_mdv->flags);

			INFO("[%s] set GPIO to input\n", __func__);
			/*set GPIO to input*/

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

			//disable all gpio except power_on and g_mdm_to_ap1
			VDBG("[%s] sc8800g_gpio_onoff_v1+\n", __func__);
			ret = sc8800g_gpio_onoff(pdata, MDM_GPIO_OFF, true);
			VDBG("[%s] sc8800g_gpio_onoff_v1-, r=[%d]\n", __func__, ret);
			mutex_unlock(&sc8800g_mdv->power_mutex);
		} else {
			VDBG("[%s] MDM_POWER already low\n", __func__);
		}
		sc8800g_gpio_print_ext(pdata, MDM_POWER);
		sc8800g_gpio_print_ext(pdata, MDM_TO_AP1);
		sc8800g_gpio_print_ext(pdata, MDM_ALIVE);
		INFO("[%s] power off modem done\n", __func__);
	} else {
		VDBG("[%s] unsupported state=[%d]\n", __func__, onoff);
	}
end:
	return ret;
}

static void sc8800g_dev_free(struct sc8800g_mdm_dev *mdv)
{
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;
	VDBG("[%s]\n", __func__);
	if (mdv) {
		if (timer_pending(&mdv->bp_rdy_timer))
			del_timer_sync(&mdv->bp_rdy_timer);
		if (timer_pending(&mdv->ap_rts_request_timer))
			del_timer_sync(&mdv->ap_rts_request_timer);
#ifdef ENRTD
		sc8800g_power_onoff(pdata, PWR_OFF);
#endif
		tasklet_kill(&mdv->rx_tasklet);
		tasklet_kill(&mdv->tx_tasklet);
		tasklet_kill(&mdv->ap_rts_tasklet);
		free_irq(mdv->rts_irq, mdv);
		free_irq(mdv->rdy_irq, mdv);
		cancel_work_sync(&mdv->tx_work);
		destroy_workqueue(mdv->tx_workqueue);
//		kthread_stop(mdv->rx_thread);
		if (mdv->tx_cirbuf.buf) {
			free_page((unsigned long)mdv->tx_cirbuf.buf);
			mdv->tx_cirbuf.buf = NULL;
		}
		kfree(mdv->recv.buf);
		kfree(mdv->send.buf);
		kfree(mdv);

	}
}

static void sc8800g_bp_rdy_timer_expired(unsigned long data)
{
	struct sc8800g_mdm_dev *mdv = (struct sc8800g_mdm_dev *)data;
	struct spi_device *spi = mdv->spi;
	struct serial_sc8800g_platform_data *pdata = spi->dev.platform_data;

	/* TODO: wait for new AP_RTS collision mechanism ready*/
#ifdef HAS_GPIO_TRIGGER
	pull_trigger(1);
#endif
	if (!test_bit(FLAG_BP_RDY, &mdv->flags)) {
		WARNING("[%s] modem didn't acknowledge at_rts in %lu jiffies\n",
			__func__, BP_RDY_TIMEOUT);
		sc8800g_show_info(mdv);
	//	tasklet_schedule(&mdv->ap_rts_tasklet);
#ifdef NO_COLLISION_DETECTION
		WARNING("[%s] de-assert ap_rts\n", __func__);
		sc8800g_deassert_ap_rts(pdata);
#else
#endif

	}
	/* TODO: report to user space and cleanup */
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

	mdv->spi = spi;
	mdv->pdata = pdata;

	mdv->send.buf = (unsigned char *)kzalloc(SEND_BUFFER_SIZE, GFP_KERNEL);
	if (!mdv->send.buf) {
		ERROR("[%s] kzalloc mdv->sendbuf failed\n", __func__);
		ret = ERR_PTR(-ENOMEM);
		goto error_free1;
	}

	mdv->recv.buf = (unsigned char *)kzalloc(RECV_BUFFER_SIZE, GFP_KERNEL);
	if (!mdv->recv.buf) {
		ERROR("[%s] kzalloc mdv->recvbuf failed\n", __func__);
		ret = ERR_PTR(-ENOMEM);
		goto error_free2;
	}

	mdv->flags = 0;
	mdv->pwr_sts = PWR_RESETING;

	atomic_set(&mdv->modem_live, 0);
	atomic_set(&mdv->tx_done, 0);
	atomic_set(&mdv->tx_pending, 0);
	atomic_set(&mdv->rx_pending, 0);
	mdv->transfer_pending = 0;
	mdv->suspended = 0;

	mdv->rx_look_for_header = 1;
	spin_lock_init(&mdv->tx_lock);
	spin_lock_init(&mdv->usr_lock);
	spin_lock_init(&mdv->pm_lock);

	mutex_init(&mdv->power_mutex);
	mutex_init(&mdv->close_mutex);
	mutex_init(&mdv->rw_mutex);
	/* TODO: CACY: check whether this could be removed later */
//	INIT_LIST_HEAD(&mdv->dev_list);
	init_waitqueue_head(&mdv->tx_end_wait);
	init_waitqueue_head(&mdv->continue_suspend);

	init_timer(&mdv->bp_rdy_timer);
	mdv->bp_rdy_timer.data = (unsigned long) mdv;
	mdv->bp_rdy_timer.function = sc8800g_bp_rdy_timer_expired;
	init_timer(&mdv->ap_rts_request_timer);
	mdv->ap_rts_request_timer.data = (unsigned long) mdv;
	mdv->ap_rts_request_timer.function = sc8800g_ap_rts_request;
	mdv->last_ap_rts_jiffies = 0;
	/* TODO: implement wakelock */
//	wake_lock_init(&sc8800g_wakeup_wake_lock, WAKE_LOCK_SUSPEND, "sc8800g_wake_lock");

	/* TODO:CACY: Need to check this code later. */
#if 0
	hrtimer_init(&mdv->timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	mdv->timer.function = sc8800g_timer;
#endif

	/* Create workqueue */
	mdv->tx_workqueue = create_freezable_workqueue("kmodemtxd");
	if (!mdv->tx_workqueue) {
		ERROR("[%s] create tx_workqueue failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto error_free3;
	}
#if 0 /* use tasklet */
	INIT_WORK(&mdv->tx_work, sc8800g_tx_work);
#endif
/*
	mdv->rx_thread = kthread_run(sc8800g_rx_thread, mdv, "kmodemrxd");
	if (IS_ERR(mdv->rx_thread)) {
		ERROR("[%s] create rx_thread failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto error_free4;
	}
*/
/*
	mdv->rts_irq = gpio_to_irq(pdata->gpio[MDM_RTS].pinnum);
	if (request_irq(mdv->rts_irq, sc8800g_irq_rts, IRQF_TRIGGER_FALLING,
			"MODEM RTS", mdv)) {
		ERROR("[%s] request rts_irq failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto error_free5;
	}

	mdv->rdy_irq = gpio_to_irq(pdata->gpio[MDM_RDY].pinnum);
	if (request_irq(mdv->rdy_irq, sc8800g_irq_rdy, IRQF_TRIGGER_FALLING,
			"MODEM RDY", mdv)) {
		ERROR("[%s] request rdy_irq failed\n", __func__);
		ret = ERR_PTR(-EBUSY);
		goto error_free6;
	}
*/
	mdv->tx_cirbuf.buf = (unsigned char *)get_zeroed_page(GFP_KERNEL);
	if (!mdv->tx_cirbuf.buf) {
		ERROR("[%s] request rdy_irq failed\n", __func__);
		ret = ERR_PTR(-ENOMEM);
		goto error_free7;
	}
	uart_circ_clear(&mdv->tx_cirbuf);

	dev_set_drvdata(&spi->dev, mdv);
	atomic_set(&mdv->modem_live, 1);
	mdv->pwr_sts = PWR_ON;

	tasklet_init(&mdv->rx_tasklet, sc8800g_rx_tasklet, (unsigned long) mdv);
	tasklet_init(&mdv->tx_tasklet, sc8800g_tx_tasklet, (unsigned long) mdv);
	tasklet_init(&mdv->ap_rts_tasklet, sc8800g_ap_rts_request, (unsigned long) mdv);

	return mdv;

error_free7:
	free_irq(mdv->rdy_irq, mdv);
error_free6:
	free_irq(mdv->rts_irq, mdv);
error_free5:
//	kthread_stop(mdv->rx_thread);
error_free4:
	destroy_workqueue(mdv->tx_workqueue);
error_free3:
	kfree(mdv->recv.buf);
error_free2:
	kfree(mdv->send.buf);
error_free1:
	kfree(mdv);
	return ret;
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

		gpio->requested = true;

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

			gpio->exported = true;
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

static struct tty_driver *sc8800g_tty_driver;
static int tty_registered = 0;;
static int __devinit sc8800g_probe(struct spi_device *spi)
{
	struct serial_sc8800g_platform_data *pdata;
	struct device *tty_dev;
	struct sc8800g_mdm_dev *mdv;
	int ret;
	struct sc8800g_gpio *sim_door_gpio = NULL;

	/* TODO: check if we can get rid of tty_registered */
	if (tty_registered) {
		ERROR("[%s] tty_registered, support only one modem\n", __func__);
		return -EBUSY;
	}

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

	mdv = sc8800g_dev_alloc(spi);
	if (IS_ERR(mdv)) {
		ERROR("[%s] sc8800g_dev_alloc failed\n", __func__);
		ret = PTR_ERR(mdv);
		goto error_free1;
	}
	sc8800g_mdv = mdv;
	VDBG("[%s] sc8800g_dev_alloc done\n", __func__);

	/* support only one modem */
	sc8800g_tty_driver = alloc_tty_driver(1);
	if (!sc8800g_tty_driver) {
		ERROR("[%s] alloc_tty_driver failed\n", __func__);
		ret =  -ENOMEM;
		goto error_free2;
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
		goto error_free3;
	}
	VDBG("[%s] tty_register_driver done\n", __func__);

	tty_dev = tty_register_device(sc8800g_tty_driver, 0, NULL);
	if (IS_ERR(tty_dev)) {
		ERROR("[%s] tty_register_device failed\n", __func__);
		ret = PTR_ERR(tty_dev);
		goto error_free4;
	}
	VDBG("[%s] tty_register_device done\n", __func__);

	mdv->tty_dev = tty_dev;
	dev_set_drvdata(tty_dev, mdv);
#ifdef ENRTD
	if ((ret = sc8800g_create_sysfs_attrs(&spi->dev)) != 0) {
		ERROR("[%s] sc8800g_create_sysfs_attrs failed\n", __func__);
		goto error_free4;
	}
#endif
	tty_registered = 1;
	VDBG("[%s] tty_registered\n", __func__);

	VDBG("[%s] sc8800g_gpio_onoff+\n", __func__);
	ret = sc8800g_gpio_onoff(pdata, MDM_GPIO_OFF, true);
	VDBG("[%s] sc8800g_gpio_onoff-\n", __func__);
	if (ret)
		goto error_free4;
	sc8800g_gpio_print(pdata);
	sim_door_gpio = &pdata->gpio[SIM_DOOR];
	mdv->sim_door_state = gpio_get_value(sim_door_gpio->pinnum);

	//Add notify function
	INIT_WORK(&mdv->sim_door_notify_work, sc8800g_sim_door_notify_work_func);
//	mdv->sim_door_notify_wq = create_singlethread_workqueue("sc8800g_sim_door_notify");

	INIT_WORK(&mdv->crash_notify_work, sc8800g_crash_notify_work_func);
//	mdv->crash_notify_wq = create_singlethread_workqueue("sc8800g_crash_notify");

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

	INIT_WORK(&mdv->mdm_to_ap1_work, sc8800g_mdm_to_ap1_work_func);

	sc8800g_irq_onoff(pdata, MDM_IRQ_REQ,  mdv);

	sc8800g_irq_onoff(pdata, MDM_IRQ_DISABLE,  mdv);

#ifdef ENRTD
#ifdef MDM_ALIVE_WORKAROUND
	/* need a power cycle to make modem pull mdm_alive */
	sc8800g_power_onoff(pdata, PWR_ON);
#endif
#endif
	return 0;

error_free4:
	tty_unregister_driver(sc8800g_tty_driver);
error_free3:
	put_tty_driver(sc8800g_tty_driver);
error_free2:
	sc8800g_dev_free(mdv);
error_free1:
	sc8800g_gpio_deinit(pdata);
	return ret;
}

static int sc8800g_remove(struct spi_device *spi)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(&spi->dev);
	struct serial_sc8800g_platform_data *pdata;
	DBG("[%s]\n", __func__);
	pdata = (struct serial_sc8800g_platform_data *)spi->dev.platform_data;

	if (!pdata) {
		ERROR("[%s] missing platform data\n", __func__);
		return -ENODEV;
	}

	cancel_work_sync(&mdv->sim_door_notify_work);
	cancel_work_sync(&mdv->crash_notify_work);
	cancel_work_sync(&mdv->mdm_to_ap1_work);

	tty_unregister_device(sc8800g_tty_driver, 0);
	tty_unregister_driver(sc8800g_tty_driver);
	put_tty_driver(sc8800g_tty_driver);
	tty_registered = 0;
	sc8800g_dev_free(mdv);
	sc8800g_gpio_deinit(pdata);
#ifdef ENRTD
	sc8800g_remove_sysfs_attrs(&spi->dev);
	sc8800g_remove_sysfs_trans_attrs(&spi->dev);
#endif
#ifdef HAS_GPIO_TRIGGER
	deinit_trigger();
#endif
	return 0;
}

#ifdef CONFIG_PM
static int sc8800g_suspend(struct spi_device *spi, pm_message_t state)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(&spi->dev);
	unsigned long flags = 0;
	INFO("[%s]\n", __func__);

	spin_lock_irqsave(&mdv->pm_lock, flags);
	mdv->suspended = 1;
	spin_unlock_irqrestore(&mdv->pm_lock, flags);

	sc8800g_irq_onoff(mdv->pdata, MDM_IRQ_WAKE_ENABLE, mdv);
	return 0;
}

static int sc8800g_resume(struct spi_device *spi)
{
	struct sc8800g_mdm_dev *mdv = dev_get_drvdata(&spi->dev);
	unsigned long flags = 0;
	INFO("[%s]\n", __func__);

	sc8800g_irq_onoff(mdv->pdata, MDM_IRQ_WAKE_DISABLE, mdv);

	spin_lock_irq(&mdv->pm_lock);
	mdv->suspended = 0;
	spin_unlock_irq(&mdv->pm_lock);

	return 0;
}
#endif
static struct spi_driver sc8800g_driver = {
	.driver = {
		.name		= "sc8800g",
		.bus		= &spi_bus_type,
		.owner		= THIS_MODULE,
	},
	.probe		= sc8800g_probe,
	.remove		= __devexit_p(sc8800g_remove),
#ifdef CONFIG_PM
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

module_init(serial_sc8800g_init);
module_exit(serial_sc8800g_exit);
MODULE_DESCRIPTION("Serial driver over SPI for Spreadtrum SC8800G modem");
MODULE_LICENSE("GPL");
