// SPDX-License-Identifier: GPL-2.0-only
/*
 * Headset jack detection of Samsung boards with a Qualcomm SoC
 *
 * These boards (e.g. Samsung Galaxy A9 (2018)) do not wire the 3.5 mm jack to
 * the MBHC of the codec. A GPIO reports insertion, a second GPIO reports a button
 * press, and the mic line voltage with the headset bias on is read through a
 * PMIC ADC channel: it tells a headset from headphones and decodes the button.
 * The thresholds in mV are from the downstream sec_jack device tree.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/soc-jack.h>

#include "samsung-jack.h"

#define SAMSUNG_JACK_4POLE_MIN_MV	955
#define SAMSUNG_JACK_MICBIAS		"MIC BIAS External2"
#define SAMSUNG_JACK_BUTTONS		(SND_JACK_BTN_0 | SND_JACK_BTN_1 | \
					 SND_JACK_BTN_2 | SND_JACK_BTN_3)

struct samsung_jack_button {
	int max_mv;
	enum snd_jack_types btn;
};

static const struct samsung_jack_button samsung_jack_buttons[] = {
	{ 382, SND_JACK_BTN_0 },
	{ 421, SND_JACK_BTN_1 },
	{ 520, SND_JACK_BTN_2 },
	{ 800, SND_JACK_BTN_3 },
};

struct samsung_jack {
	struct snd_soc_card *card;
	struct snd_soc_jack *jack;
	struct gpio_desc *det_gpio;
	struct gpio_desc *key_gpio;
	struct iio_channel *adc;
	struct delayed_work det_work;
	struct delayed_work key_work;
	struct mutex lock;	/* jack state */
	int det_irq;
	int key_irq;
	int status;
	bool bias_on;
	bool started;
};

/* Must be called with sj->lock held */
static void samsung_jack_set_bias(struct samsung_jack *sj, bool on)
{
	struct snd_soc_dapm_context *dapm = snd_soc_card_to_dapm(sj->card);

	if (sj->bias_on == on)
		return;

	if (on)
		snd_soc_dapm_force_enable_pin(dapm, SAMSUNG_JACK_MICBIAS);
	else
		snd_soc_dapm_disable_pin(dapm, SAMSUNG_JACK_MICBIAS);
	snd_soc_dapm_sync(dapm);
	sj->bias_on = on;
}

static int samsung_jack_read_mv(struct samsung_jack *sj)
{
	int uv, ret;

	ret = iio_read_channel_processed(sj->adc, &uv);
	if (ret < 0) {
		dev_err(sj->card->dev, "jack ADC read failed: %d\n", ret);
		return ret;
	}

	return uv / 1000;
}

static void samsung_jack_det_work(struct work_struct *work)
{
	struct samsung_jack *sj = container_of(work, struct samsung_jack, det_work.work);
	int status = 0, mv = -1, i;

	mutex_lock(&sj->lock);

	if (gpiod_get_value_cansleep(sj->det_gpio)) {
		samsung_jack_set_bias(sj, true);
		/* Let the bias settle; take the last of a few readings */
		for (i = 0; i < 3; i++) {
			msleep(50);
			mv = samsung_jack_read_mv(sj);
		}
		if (mv >= SAMSUNG_JACK_4POLE_MIN_MV) {
			status = SND_JACK_HEADSET;
		} else {
			status = SND_JACK_HEADPHONE;
			samsung_jack_set_bias(sj, false);
		}
		/* The plug may have been pulled while we measured */
		if (!gpiod_get_value_cansleep(sj->det_gpio)) {
			status = 0;
			samsung_jack_set_bias(sj, false);
		}
	} else {
		samsung_jack_set_bias(sj, false);
	}

	if (status != sj->status) {
		dev_info(sj->card->dev, "jack: %s (%d mV)\n",
			 status == SND_JACK_HEADSET ? "headset" :
			 status ? "headphones" : "removed", mv);
		sj->status = status;
		snd_soc_jack_report(sj->jack, status, SND_JACK_HEADSET | SAMSUNG_JACK_BUTTONS);
	}

	if (!!gpiod_get_value_cansleep(sj->det_gpio) != !!sj->status) {
		mutex_unlock(&sj->lock);
		mod_delayed_work(system_power_efficient_wq, &sj->det_work,
				 msecs_to_jiffies(50));
		return;
	}

	mutex_unlock(&sj->lock);
	enable_irq(sj->det_irq);
}

static void samsung_jack_key_work(struct work_struct *work)
{
	struct samsung_jack *sj = container_of(work, struct samsung_jack, key_work.work);
	int btn = 0, mv, i;

	mutex_lock(&sj->lock);

	if (sj->status != SND_JACK_HEADSET)
		goto out;

	if (gpiod_get_value_cansleep(sj->key_gpio)) {
		mv = samsung_jack_read_mv(sj);
		for (i = 0; mv >= 0 && i < ARRAY_SIZE(samsung_jack_buttons); i++) {
			if (mv <= samsung_jack_buttons[i].max_mv) {
				btn = samsung_jack_buttons[i].btn;
				break;
			}
		}
		dev_dbg(sj->card->dev, "jack button %#x (%d mV)\n", btn, mv);
	}

	snd_soc_jack_report(sj->jack, sj->status | btn, SAMSUNG_JACK_BUTTONS);
out:
	mutex_unlock(&sj->lock);
	enable_irq(sj->key_irq);
}

/*
 * Plug and button lines bounce for thousands of edges on insertion: mask
 * the line until its debounce work has run, as the downstream sec_jack
 * does.
 */
static irqreturn_t samsung_jack_det_irq(int irq, void *arg)
{
	struct samsung_jack *sj = arg;

	disable_irq_nosync(irq);
	mod_delayed_work(system_power_efficient_wq, &sj->det_work, msecs_to_jiffies(150));
	return IRQ_HANDLED;
}

static irqreturn_t samsung_jack_key_irq(int irq, void *arg)
{
	struct samsung_jack *sj = arg;

	disable_irq_nosync(irq);
	mod_delayed_work(system_power_efficient_wq, &sj->key_work, msecs_to_jiffies(30));
	return IRQ_HANDLED;
}

/**
 * samsung_jack_parse_of - get the GPIOs and the ADC channel of the jack
 * @dev: device of the sound card
 *
 * Return: the jack, NULL when the board has no such jack, or an error pointer
 */
struct samsung_jack *samsung_jack_parse_of(struct device *dev)
{
	struct samsung_jack *sj;

	if (!device_property_present(dev, "headset-detect-gpios"))
		return NULL;

	sj = devm_kzalloc_obj(dev, *sj);
	if (!sj)
		return ERR_PTR(-ENOMEM);

	sj->det_gpio = devm_gpiod_get(dev, "headset-detect", GPIOD_IN);
	if (IS_ERR(sj->det_gpio))
		return dev_err_ptr_probe(dev, PTR_ERR(sj->det_gpio), "jack detect GPIO\n");

	sj->key_gpio = devm_gpiod_get(dev, "headset-key", GPIOD_IN);
	if (IS_ERR(sj->key_gpio))
		return dev_err_ptr_probe(dev, PTR_ERR(sj->key_gpio), "jack key GPIO\n");

	sj->adc = devm_iio_channel_get(dev, "headset-detect");
	if (IS_ERR(sj->adc))
		return dev_err_ptr_probe(dev, PTR_ERR(sj->adc), "jack ADC channel\n");

	sj->det_irq = gpiod_to_irq(sj->det_gpio);
	if (sj->det_irq < 0)
		return dev_err_ptr_probe(dev, sj->det_irq, "jack detect IRQ\n");

	sj->key_irq = gpiod_to_irq(sj->key_gpio);
	if (sj->key_irq < 0)
		return dev_err_ptr_probe(dev, sj->key_irq, "jack key IRQ\n");

	mutex_init(&sj->lock);
	INIT_DELAYED_WORK(&sj->det_work, samsung_jack_det_work);
	INIT_DELAYED_WORK(&sj->key_work, samsung_jack_key_work);

	return sj;
}
EXPORT_SYMBOL_GPL(samsung_jack_parse_of);

/**
 * samsung_jack_start - report the state of the jack from now on
 * @sj: the jack from samsung_jack_parse_of()
 * @card: the sound card, with all its widgets
 * @jack: the jack to report to
 *
 * Return: 0 or a negative error code
 */
int samsung_jack_start(struct samsung_jack *sj, struct snd_soc_card *card,
		       struct snd_soc_jack *jack)
{
	int ret;

	sj->card = card;
	sj->jack = jack;
	sj->status = 0;
	sj->bias_on = false;

	/* Mask at once rather than on the next edge, so a bounce stays quiet */
	irq_set_status_flags(sj->det_irq, IRQ_DISABLE_UNLAZY);
	irq_set_status_flags(sj->key_irq, IRQ_DISABLE_UNLAZY);

	/* The first check below enables the detect line when it has run */
	ret = request_threaded_irq(sj->det_irq, NULL, samsung_jack_det_irq,
				   IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
				   IRQF_ONESHOT | IRQF_NO_AUTOEN,
				   "jack-detect", sj);
	if (ret) {
		dev_err(card->dev, "failed to request the jack detect IRQ: %d\n", ret);
		return ret;
	}

	ret = request_threaded_irq(sj->key_irq, NULL, samsung_jack_key_irq,
				   IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING |
				   IRQF_ONESHOT, "jack-key", sj);
	if (ret) {
		dev_err(card->dev, "failed to request the jack key IRQ: %d\n", ret);
		free_irq(sj->det_irq, sj);
		return ret;
	}

	sj->started = true;

	/* Report a plug that was already in at boot */
	mod_delayed_work(system_power_efficient_wq, &sj->det_work, msecs_to_jiffies(500));

	return 0;
}
EXPORT_SYMBOL_GPL(samsung_jack_start);

/**
 * samsung_jack_stop - stop using the sound card and its jack
 * @sj: the jack from samsung_jack_parse_of()
 *
 * Can be called more than once.
 */
void samsung_jack_stop(struct samsung_jack *sj)
{
	if (!sj->started)
		return;

	sj->started = false;

	/* The works enable the lines again, so hold them disabled until then */
	disable_irq(sj->det_irq);
	disable_irq(sj->key_irq);
	cancel_delayed_work_sync(&sj->det_work);
	cancel_delayed_work_sync(&sj->key_work);
	free_irq(sj->det_irq, sj);
	free_irq(sj->key_irq, sj);
}
EXPORT_SYMBOL_GPL(samsung_jack_stop);

MODULE_IMPORT_NS("IIO_CONSUMER");
MODULE_DESCRIPTION("Headset jack detection of Samsung boards with a Qualcomm SoC");
MODULE_LICENSE("GPL");
