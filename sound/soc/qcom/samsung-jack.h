/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __QCOM_SND_SAMSUNG_JACK_H__
#define __QCOM_SND_SAMSUNG_JACK_H__

#include <linux/kconfig.h>

struct device;
struct samsung_jack;
struct snd_soc_card;
struct snd_soc_jack;

#if IS_REACHABLE(CONFIG_SND_SOC_QCOM_SAMSUNG_JACK)
struct samsung_jack *samsung_jack_parse_of(struct device *dev);
int samsung_jack_start(struct samsung_jack *sj, struct snd_soc_card *card,
		       struct snd_soc_jack *jack);
void samsung_jack_stop(struct samsung_jack *sj);
#else
static inline struct samsung_jack *samsung_jack_parse_of(struct device *dev)
{
	return NULL;
}

static inline int samsung_jack_start(struct samsung_jack *sj,
				     struct snd_soc_card *card,
				     struct snd_soc_jack *jack)
{
	return 0;
}

static inline void samsung_jack_stop(struct samsung_jack *sj)
{
}
#endif

#endif
