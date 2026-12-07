// SPDX-License-Identifier: GPL-2.0-only

#include <linux/bitfield.h>
#include <linux/crc32.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <sound/soc.h>

#if IS_REACHABLE(CONFIG_SND_SOC_QDSP6_AFE)
#include "../qcom/qdsp6/q6afe.h"
#define TFA_HAVE_Q6AFE 1
#endif

#define TFA987X_SYS_CTRL0		0x00
#define TFA987X_SYS_CTRL0_PWDN_MSK	BIT(0)
#define TFA987X_SYS_CTRL0_I2CR_MSK	BIT(1)
#define TFA987X_SYS_CTRL0_AMPE_MSK	BIT(3)
#define TFA987X_SYS_CTRL0_DCDC_MSK	BIT(4)

#define TFA987X_SYS_CTRL1		0x01
#define TFA987X_SYS_CTRL1_MANSCONF_MSK	BIT(2)
#define TFA987X_SYS_CTRL1_MANAOOSC_MSK	BIT(4)

#define TFA987X_SYS_CTRL2		0x02
#define TFA987X_REV			0x03
#define TFA987X_CLK_GATING_CTRL		0x05
#define TFA987X_HIDE_UNHIDE_KEY		0x0f

#define TFA987X_TDM_CFG0		0x20
#define TFA987X_TDM_CFG0_FSBCLKS_MSK	GENMASK(15, 12)
#define TFA987X_TDM_CFG1		0x21
#define TFA987X_TDM_CFG1_NSLOTS_MSK	GENMASK(3, 0)
#define TFA987X_TDM_CFG1_SLOTBITS_MSK	GENMASK(8, 4)
#define TFA987X_TDM_CFG2		0x22
#define TFA987X_TDM_CFG2_SWIDTH_MSK	GENMASK(6, 2)
#define TFA987X_TDM_CFG3		0x23
#define TFA987X_TDM_CFG3_SPKE_MSK	BIT(0)
#define TFA987X_TDM_CFG3_DCE_MSK	BIT(1)
#define TFA987X_TDM_CFG3_CSE_MSK	BIT(3)
#define TFA987X_TDM_CFG3_VSE_MSK	BIT(4)
#define TFA987X_TDM_CFG6		0x26
#define TFA987X_TDM_CFG6_SPKS_MSK	GENMASK(3, 0)

#define TFA987X_AUDIO_CTRL		0x51
#define TFA987X_AUDIO_CTRL_DPSA_MSK	BIT(7)

#define TFA987X_AMP_CFG			0x52
#define TFA987X_TDM_CFG8		0x61
#define TFA987X_LOW_NOISE_GAIN2		0x63
#define TFA987X_MODE1_DET1		0x64
#define TFA987X_MODE1_DET1_LPM1MODE_MSK	GENMASK(15, 14)
#define TFA987X_MODE1_DET2		0x65
#define TFA987X_CURSENSE_COMP		0x6f

#define TFA987X_DCDC_CTRL0		0x70
#define TFA9872_DCDC_CTRL0_DCVOS_MSK	GENMASK(2, 0)
#define TFA987X_DCDC_CTRL0_MCC_MSK	GENMASK(6, 3)
#define TFA987X_DCDC_CTRL0_DCIE_MSK	BIT(9)
#define TFA987X_DCDC_CTRL1		0x71
#define TFA987X_DCDC_CTRL4		0x74
#define TFA9872_DCDC_CTRL4_DCVOF_MSK	GENMASK(2, 0)
#define TFA987X_DCDC_CTRL4_DCTRIP_MSK	GENMASK(8, 4)
#define TFA987X_DCDC_CTRL5		0x75
#define TFA987X_DCDC_CTRL5_DCTRIP2_MSK	GENMASK(7, 3)
#define TFA987X_DCDC_CTRL6		0x76
#define TFA9874_DCDC_CTRL6_DCVOF_MSK	GENMASK(8, 3)
#define TFA9874_DCDC_CTRL6_DCVOS_MSK	GENMASK(14, 9)

#define TFA987X_MTP0			0xf0
#define TFA987X_MTP0_MTPEX_MSK		BIT(1)
#define TFA987X_R25C			0xf5

/*
 * Speaker protection for the TFA9872 runs in the NXP TFADSP module of the
 * Qualcomm ADSP, on the AFE port that feeds the amp. Its settings come from the
 * NXP container file (.cnt) of the device: the cold start messages (24-bit
 * packed) of the first device and of its first profile are sent as one
 * multi-message ("mm"), ending with SetRe25 from the MTP.
 *
 * Without it nothing limits the speaker, so the amp is only enabled once the
 * DSP has accepted the messages.
 */
#define TFADSP_MODULE_ID		0x1000B910
#define TFADSP_PARAM_SEND_MSG		0x1000B921
#define TFADSP_PKT_DATA			448
#define TFADSP_MAX_BLOB			(64 * 1024)

/* Item types in the container, in the top byte of an item descriptor */
#define TFA_CNT_DEVICE			0
#define TFA_CNT_PROFILE			1
#define TFA_CNT_FILE			4
#define TFA_CNT_CMD			21
#define TFA_CNT_OFFSET_MSK		GENMASK(23, 0)
#define TFA_CNT_TYPE_MSK		GENMASK(31, 24)

struct tfa_cnt_hdr {
	char id[2];
	char version[2];
	char subversion[2];
	__le32 size;			/* of the whole container */
	__le32 crc;			/* of everything after this field */
	__le16 rev;
	char customer[8];
	char application[8];
	char type[8];
	__le16 ndev;
	__le16 nprof;
	__le16 nlivedata;
	__le32 index[];			/* item descriptors, devices first */
} __packed;

struct tfa_cnt_device {
	u8 length;
	u8 bus;
	u8 dev;
	u8 func;
	__le32 devid;
	__le32 name;
	__le32 list[];
} __packed;

struct tfa_cnt_profile {
	u8 length;			/* including the name */
	u8 group;
	__le16 id;
	__le32 name;
	__le32 list[];
} __packed;

struct tfa_cnt_file {
	__le32 name;
	__le32 size;
	struct tfa_cnt_file_hdr {
		char id[2];
		char version[2];
		char subversion[2];
		__le16 size;		/* including this header */
		__le32 crc;
		char customer[8];
		char application[8];
		char type[8];
	} __packed hdr;
	u8 data[];
} __packed;

/* Speaker file: name, vendor, type, dimensions and impedance, then a version */
#define TFA_CNT_SPEAKER_SKIP		(8 + 16 + 8 + 3 + 2 + 3)
#define TFA_CNT_VSTEP_VERSION		3

/* Volume step message types, and the command each needs on a cold start */
#define TFA_VSTEP_MSG_ALGO		0
#define TFA_VSTEP_MSG_MBDRC		2
#define TFA_VSTEP_MSG_COEFFS		3
#define TFADSP_SET_ALGO_PARAMS		0x00
#define TFADSP_SET_MBDRC		0x07

struct tfa987x {
	struct device *dev;
	struct regmap *rmap;
	struct delayed_work dsp_work;
	const struct firmware *fw;
	const char *fw_name;
	u32 dsp_port;
	int dsp_tries;
};

struct tfadsp_blob {
	u8 *data;
	int pos;
	bool speaker;
	bool profile;
};

#define TFADSP_TRIES			5

/*
 * The chip sets AMPE by itself when it powers up, so clearing that bit alone
 * does not keep it silent. It does wait for MANSCONF ("configured") first.
 */
static void tfa987x_amp_enable(struct tfa987x *tfa, bool on)
{
	regmap_update_bits(tfa->rmap, TFA987X_SYS_CTRL0,
			   TFA987X_SYS_CTRL0_AMPE_MSK,
			   on ? TFA987X_SYS_CTRL0_AMPE_MSK : 0);
	regmap_update_bits(tfa->rmap, TFA987X_SYS_CTRL1,
			   TFA987X_SYS_CTRL1_MANSCONF_MSK,
			   on ? TFA987X_SYS_CTRL1_MANSCONF_MSK : 0);
}

static unsigned int tfadsp_delay_ms = 20;
module_param(tfadsp_delay_ms, uint, 0644);
static bool tfadsp_enable = true;
module_param(tfadsp_enable, bool, 0644);

/* Append one 24-bit message as sign extended 32-bit words, with its length */
static int tfadsp_add_msg(struct tfadsp_blob *blob, const u8 *msg, size_t len)
{
	size_t n = len / 3 * 4, i;
	u8 *dst = blob->data + blob->pos;

	if (!len || len % 3 || n + 2 > TFADSP_MAX_BLOB - blob->pos)
		return -EINVAL;

	put_unaligned_be16(n, dst);
	dst += 2;
	for (i = 0; i < len; i += 3, dst += 4)
		put_unaligned_le32(sign_extend32(get_unaligned_be24(msg + i), 23), dst);
	blob->pos += n + 2;

	return 0;
}

/* Return a part of the container, or NULL if it is not all inside the file */
static const void *tfa_cnt_get(const struct firmware *fw, size_t off, size_t len)
{
	if (off > fw->size || len > fw->size - off)
		return NULL;

	return fw->data + off;
}

/* Add the messages of the first step of a volume step file */
static int tfa_cnt_add_vstep(struct tfadsp_blob *blob, const u8 *d, size_t size)
{
	size_t off = TFA_CNT_VSTEP_VERSION, len;
	unsigned int count, type;
	int start, ret;

	/* Number of steps, then the register settings and messages of each */
	if (size < off + 2 || !d[off])
		return -EINVAL;
	off++;

	/* The register settings are for chips with their own DSP */
	off += 1 + d[off] * 4;
	if (off >= size)
		return -EINVAL;

	for (count = d[off++]; count; count--) {
		if (size - off < 4)
			return -EINVAL;
		type = d[off];
		len = get_unaligned_be24(d + off + 1);
		if (type != TFA_VSTEP_MSG_COEFFS)
			len *= 3;
		off += 4;
		if (len > size - off)
			return -EINVAL;

		if (type != TFA_VSTEP_MSG_COEFFS) {
			start = blob->pos;
			ret = tfadsp_add_msg(blob, d + off, len);
			if (ret)
				return ret;

			/* The low byte of the first word is the command */
			if (type == TFA_VSTEP_MSG_ALGO) {
				blob->data[start + 2] = TFADSP_SET_ALGO_PARAMS;
				blob->profile = true;
			} else if (type == TFA_VSTEP_MSG_MBDRC) {
				blob->data[start + 2] = TFADSP_SET_MBDRC;
			}
		}
		off += len;
	}

	return 0;
}

static int tfa_cnt_add_file(struct tfadsp_blob *blob, const struct firmware *fw,
			    size_t off)
{
	const struct tfa_cnt_file *file = tfa_cnt_get(fw, off, sizeof(*file));
	size_t size;
	int ret;

	if (!file)
		return -EINVAL;

	size = le16_to_cpu(file->hdr.size);
	if (size < sizeof(file->hdr) || size > le32_to_cpu(file->size) ||
	    !tfa_cnt_get(fw, off + offsetof(struct tfa_cnt_file, hdr), size))
		return -EINVAL;
	size -= sizeof(file->hdr);

	if (!memcmp(file->hdr.id, "MG", 2))
		return tfadsp_add_msg(blob, file->data, size);

	if (!memcmp(file->hdr.id, "VP", 2))
		return tfa_cnt_add_vstep(blob, file->data, size);

	if (!memcmp(file->hdr.id, "SP", 2)) {
		if (size < TFA_CNT_SPEAKER_SKIP)
			return -EINVAL;
		ret = tfadsp_add_msg(blob, file->data + TFA_CNT_SPEAKER_SKIP,
				     size - TFA_CNT_SPEAKER_SKIP);
		if (!ret)
			blob->speaker = true;
		return ret;
	}

	return 0;
}

/* Add the messages of a list, and return the first profile it refers to */
static int tfa_cnt_add_list(struct tfadsp_blob *blob, const struct firmware *fw,
			    size_t off, unsigned int count, size_t *profile)
{
	const __le32 *list = tfa_cnt_get(fw, off, count * sizeof(*list));
	unsigned int i;
	int ret;

	if (!list)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		u32 dsc = get_unaligned_le32(list + i);
		size_t item = FIELD_GET(TFA_CNT_OFFSET_MSK, dsc);
		const u8 *cmd;
		size_t len;

		ret = 0;
		switch (FIELD_GET(TFA_CNT_TYPE_MSK, dsc)) {
		case TFA_CNT_FILE:
			ret = tfa_cnt_add_file(blob, fw, item);
			break;
		case TFA_CNT_CMD:
			cmd = tfa_cnt_get(fw, item, 2);
			if (!cmd)
				return -EINVAL;
			len = get_unaligned_le16(cmd);
			cmd = tfa_cnt_get(fw, item + 2, len);
			ret = cmd ? tfadsp_add_msg(blob, cmd, len) : -EINVAL;
			break;
		case TFA_CNT_PROFILE:
			if (profile && !*profile)
				*profile = item;
			break;
		}
		if (ret)
			return ret;
	}

	return 0;
}

static int tfa_cnt_parse(struct tfadsp_blob *blob, const struct firmware *fw)
{
	const struct tfa_cnt_hdr *hdr = tfa_cnt_get(fw, 0, sizeof(*hdr) + 4);
	const size_t crc_end = offsetofend(struct tfa_cnt_hdr, crc);
	const struct tfa_cnt_profile *prof;
	const struct tfa_cnt_device *dev;
	size_t off, profile = 0;
	u32 dsc;
	int ret;

	if (!hdr || memcmp(hdr->id, "PM", 2) || memcmp(hdr->subversion, "01", 2) ||
	    le32_to_cpu(hdr->size) != fw->size || !hdr->ndev ||
	    ~crc32_le(~0, fw->data + crc_end, fw->size - crc_end) != le32_to_cpu(hdr->crc))
		return -EINVAL;

	dsc = le32_to_cpu(hdr->index[0]);
	off = FIELD_GET(TFA_CNT_OFFSET_MSK, dsc);
	dev = tfa_cnt_get(fw, off, sizeof(*dev));
	if (!dev || FIELD_GET(TFA_CNT_TYPE_MSK, dsc) != TFA_CNT_DEVICE)
		return -EINVAL;

	ret = tfa_cnt_add_list(blob, fw, off + sizeof(*dev), dev->length, &profile);
	if (ret)
		return ret;

	prof = tfa_cnt_get(fw, profile, sizeof(*prof));
	if (!profile || !prof || !prof->length)
		return -EINVAL;

	ret = tfa_cnt_add_list(blob, fw, profile + sizeof(*prof), prof->length - 1, NULL);
	if (ret)
		return ret;

	/* There is no protection without the speaker model and the limits */
	return blob->speaker && blob->profile ? 0 : -EINVAL;
}

static int tfadsp_build(struct tfa987x *tfa, u8 *data)
{
	struct tfadsp_blob blob = { .data = data, .pos = 4 };
	unsigned int mtp, r25c;
	u8 re25[9] = { 0x00, 0x81, 0x05 };
	int cal, i, ret;

	ret = tfa_cnt_parse(&blob, tfa->fw);
	if (ret)
		return ret;

	/* SetRe25: the calibrated value from MTP, zeros make the DSP calibrate */
	regmap_read(tfa->rmap, TFA987X_MTP0, &mtp);
	regmap_read(tfa->rmap, TFA987X_R25C, &r25c);
	cal = (mtp & TFA987X_MTP0_MTPEX_MSK) ? r25c * 65536 / 1000 : 0;
	for (i = 0; i < 2; i++) {
		re25[3 + 3 * i] = cal >> 16;
		re25[4 + 3 * i] = cal >> 8;
		re25[5 + 3 * i] = cal;
	}
	ret = tfadsp_add_msg(&blob, re25, sizeof(re25));
	if (ret)
		return ret;

	data[0] = 'm';
	data[1] = 'm';
	put_unaligned_be16(blob.pos - 4, data + 2);

	return blob.pos;
}

#ifdef TFA_HAVE_Q6AFE
/* Packets carry a u16 BE id (1, 2, ..., 0xffff for the last) and size */
static int tfadsp_send(struct tfa987x *tfa, const u8 *blob, int size)
{
	u8 *pkt;
	int off = 0, id = 1, ret = 0;

	pkt = kmalloc(TFADSP_PKT_DATA + 4, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	while (off < size) {
		int n = min(size - off, TFADSP_PKT_DATA);
		/* like the downstream driver: only a short tail is marked as last */
		u16 pid = (n < TFADSP_PKT_DATA) ? 0xffff : id++;

		pkt[0] = pid >> 8;
		pkt[1] = pid & 0xff;
		pkt[2] = n >> 8;
		pkt[3] = n & 0xff;
		memcpy(pkt + 4, blob + off, n);
		ret = q6afe_port_set_module_param(tfa->dsp_port,
						  TFADSP_MODULE_ID,
						  TFADSP_PARAM_SEND_MSG,
						  pkt, n + 4);
		if (ret)
			break;
		off += n;
	}

	kfree(pkt);
	return ret;
}
#else
static int tfadsp_send(struct tfa987x *tfa, const u8 *blob, int size)
{
	return -ENODEV;
}
#endif

static void tfadsp_work(struct work_struct *work)
{
	struct tfa987x *tfa = container_of(work, struct tfa987x,
					   dsp_work.work);
	u8 *blob;
	int size, ret;

	if (!tfa->fw) {
		ret = request_firmware(&tfa->fw, tfa->fw_name, tfa->dev);
		if (ret) {
			dev_err(tfa->dev, "no TFADSP firmware %s: %d\n",
				tfa->fw_name, ret);
			goto muted;
		}
	}

	blob = kvzalloc(TFADSP_MAX_BLOB, GFP_KERNEL);
	if (!blob)
		goto muted;

	size = tfadsp_build(tfa, blob);
	if (size < 0) {
		dev_err(tfa->dev, "bad TFADSP firmware %s: %d\n",
			tfa->fw_name, size);
		kvfree(blob);
		release_firmware(tfa->fw);
		tfa->fw = NULL;
		goto muted;
	}

	ret = tfadsp_send(tfa, blob, size);
	dev_info(tfa->dev, "TFADSP cold start, %d bytes to port 0x%x: %d\n",
		 size, tfa->dsp_port, ret);
	kvfree(blob);
	if (ret) {
		if (++tfa->dsp_tries < TFADSP_TRIES) {
			schedule_delayed_work(&tfa->dsp_work,
					      msecs_to_jiffies(tfadsp_delay_ms));
			return;
		}
		goto muted;
	}

	tfa987x_amp_enable(tfa, true);
	return;

muted:
	dev_err(tfa->dev, "no speaker protection, keeping the amp off\n");
}

static int tfa987x_digital_mute(struct snd_soc_dai *codec_dai, int mute, int stream)
{
	struct snd_soc_component *component = codec_dai->component;
	struct tfa987x *tfa = snd_soc_component_get_drvdata(component);

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	if (mute) {
		cancel_delayed_work_sync(&tfa->dsp_work);
	} else if (tfa->fw_name && tfadsp_enable) {
		/* The work enables the amp */
		tfa->dsp_tries = 0;
		schedule_delayed_work(&tfa->dsp_work,
				      msecs_to_jiffies(tfadsp_delay_ms));
		return 0;
	}

	tfa987x_amp_enable(tfa, !mute);

	return 0;
}

static int tfa987x_set_dai_fmt(struct snd_soc_dai *codec_dai, unsigned int fmt)
{
	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBC_CFC:
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_DSP_A:
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct snd_soc_dapm_widget tfa987x_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_OUT_DRV_E("PWUP", TFA987X_SYS_CTRL0, 0, 1, NULL, 0, NULL, 0),
};

static const struct snd_soc_dapm_route tfa987x_dapm_routes[] = {
	{"PWUP", NULL, "HiFi Playback"},
	{"OUT", NULL, "PWUP"},
};

static const struct snd_soc_component_driver tfa987x_component = {
	.dapm_widgets		= tfa987x_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa987x_dapm_widgets),
	.dapm_routes		= tfa987x_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa987x_dapm_routes),
	.idle_bias_on		= 1,
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static const struct snd_soc_dai_ops tfa987x_dai_ops = {
	.mute_stream = tfa987x_digital_mute,
	.set_fmt = tfa987x_set_dai_fmt,
};

static struct snd_soc_dai_driver tfa987x_dai = {
	.name = "tfa987x-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_48000,
		.rate_min	= 48000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa987x_dai_ops,
};

static const struct regmap_config tfa987x_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0xff,
};

static void tfa9872_init_n1b2(struct regmap *rmap)
{
	unsigned int val = 0;

	regmap_write(rmap, TFA987X_HIDE_UNHIDE_KEY, 0x5a6b);
	regmap_read(rmap, 0xfb, &val);
	regmap_write(rmap, 0xa0, val ^ 0x005a);
	regmap_write(rmap, 0xa1, 0x005a);

	regmap_write(rmap, TFA987X_SYS_CTRL2, 0x2dc8);
	regmap_write(rmap, TFA987X_TDM_CFG0, 0x0890);
	regmap_write(rmap, TFA987X_TDM_CFG2, 0x043c);
	regmap_write(rmap, TFA987X_TDM_CFG3, 0x0001);
	regmap_write(rmap, TFA987X_AUDIO_CTRL, 0x0000);
	regmap_write(rmap, TFA987X_AMP_CFG, 0x5a1c);
	regmap_write(rmap, TFA987X_TDM_CFG8, 0x019a);
	regmap_write(rmap, TFA987X_LOW_NOISE_GAIN2, 0x0a9a);
	regmap_write(rmap, TFA987X_MODE1_DET2, 0x0a82);
	regmap_write(rmap, TFA987X_CURSENSE_COMP, 0x01e3);
	regmap_write(rmap, TFA987X_DCDC_CTRL0, 0x06fd);
	regmap_write(rmap, TFA987X_DCDC_CTRL1, 0x307e);
	regmap_write(rmap, TFA987X_DCDC_CTRL4, 0xcc84);
	regmap_write(rmap, TFA987X_DCDC_CTRL5, 0x1132);
	regmap_write(rmap, 0x82, 0x01ed);
	regmap_write(rmap, 0x83, 0x001a);

	regmap_update_bits(rmap, TFA987X_SYS_CTRL1,
			   TFA987X_SYS_CTRL1_MANAOOSC_MSK,
			   TFA987X_SYS_CTRL1_MANAOOSC_MSK);
	regmap_update_bits(rmap, 0xb0, BIT(3), BIT(3));
	regmap_update_bits(rmap, TFA987X_CLK_GATING_CTRL, BIT(8) | BIT(6), 0);

	regmap_write(rmap, 0xa1, 0x0000);
	regmap_write(rmap, TFA987X_HIDE_UNHIDE_KEY, 0x0000);
}

static bool tfa987x_setup_dcdc(struct device *dev, struct regmap *rmap, u16 rev)
{
	u32 mcc = 0, dcvof = 0, dcvos = 0, dctrip = 0, dctrip2 = 0;
	u32 *dest[] = { &mcc, &dcvof, &dcvos, &dctrip, &dctrip2 };
	const char * const props[] = {
		"nxp,max-coil-current",
		"nxp,first-boost-voltage",
		"nxp,second-boost-voltage",
		"nxp,first-boost-trip-lvl",
		"nxp,second-boost-trip-lvl",
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(props); i++) {
		int ret = of_property_read_u32(dev->of_node, props[i], dest[i]);

		if (ret < 0 && ret != -EINVAL)
			return false;
	}

	if (!FIELD_FIT(TFA987X_DCDC_CTRL0_MCC_MSK, mcc) ||
	    !FIELD_FIT(TFA987X_DCDC_CTRL4_DCTRIP_MSK, dctrip) ||
	    !FIELD_FIT(TFA987X_DCDC_CTRL5_DCTRIP2_MSK, dctrip2))
		return false;

	switch (rev & 0xff) {
	case 0x72:
		if (!FIELD_FIT(TFA9872_DCDC_CTRL4_DCVOF_MSK, dcvof) ||
		    !FIELD_FIT(TFA9872_DCDC_CTRL0_DCVOS_MSK, dcvos))
			return false;

		if (dcvof)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL4,
					   TFA9872_DCDC_CTRL4_DCVOF_MSK,
					   FIELD_PREP(TFA9872_DCDC_CTRL4_DCVOF_MSK, dcvof));
		if (dcvos)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL0,
					   TFA9872_DCDC_CTRL0_DCVOS_MSK,
					   FIELD_PREP(TFA9872_DCDC_CTRL0_DCVOS_MSK, dcvos));
		break;
	case 0x74:
		if (!FIELD_FIT(TFA9874_DCDC_CTRL6_DCVOF_MSK, dcvof) ||
		    !FIELD_FIT(TFA9874_DCDC_CTRL6_DCVOS_MSK, dcvos))
			return false;

		if (dcvof)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL6,
					   TFA9874_DCDC_CTRL6_DCVOF_MSK,
					   FIELD_PREP(TFA9874_DCDC_CTRL6_DCVOF_MSK, dcvof));
		if (dcvos)
			regmap_update_bits(rmap, TFA987X_DCDC_CTRL6,
					   TFA9874_DCDC_CTRL6_DCVOS_MSK,
					   FIELD_PREP(TFA9874_DCDC_CTRL6_DCVOS_MSK, dcvos));
		break;
	default:
		return false;
	}

	if (dctrip)
		regmap_update_bits(rmap, TFA987X_DCDC_CTRL4,
				   TFA987X_DCDC_CTRL4_DCTRIP_MSK,
				   FIELD_PREP(TFA987X_DCDC_CTRL4_DCTRIP_MSK, dctrip));
	if (dctrip2)
		regmap_update_bits(rmap, TFA987X_DCDC_CTRL5,
				   TFA987X_DCDC_CTRL5_DCTRIP2_MSK,
				   FIELD_PREP(TFA987X_DCDC_CTRL5_DCTRIP2_MSK, dctrip2));
	if (mcc)
		regmap_update_bits(rmap, TFA987X_DCDC_CTRL0,
				   TFA987X_DCDC_CTRL0_MCC_MSK |
				   TFA987X_DCDC_CTRL0_DCIE_MSK,
				   FIELD_PREP(TFA987X_DCDC_CTRL0_MCC_MSK, mcc) |
				   TFA987X_DCDC_CTRL0_DCIE_MSK);

	return mcc != 0;
}

static void tfa987x_release(void *data)
{
	struct tfa987x *tfa = data;

	cancel_delayed_work_sync(&tfa->dsp_work);
	release_firmware(tfa->fw);
}

static int tfa987x_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct tfa987x *tfa;
	struct regmap *rmap;
	unsigned int rev;
	int ret;

	tfa = devm_kzalloc(dev, sizeof(*tfa), GFP_KERNEL);
	if (!tfa)
		return -ENOMEM;

	rmap = devm_regmap_init_i2c(i2c, &tfa987x_regmap_config);
	if (IS_ERR(rmap))
		return PTR_ERR(rmap);

	tfa->dev = dev;
	tfa->rmap = rmap;
	INIT_DELAYED_WORK(&tfa->dsp_work, tfadsp_work);
	if (!of_property_read_u32(dev->of_node, "nxp,tfadsp-afe-port",
				  &tfa->dsp_port) &&
	    of_property_read_string(dev->of_node, "firmware-name",
				    &tfa->fw_name))
		tfa->fw_name = "Tfa9872.cnt";
	if (!tfa->dsp_port)
		tfa->fw_name = NULL;
	i2c_set_clientdata(i2c, tfa);
	ret = devm_add_action_or_reset(dev, tfa987x_release, tfa);
	if (ret)
		return ret;

	ret = regmap_read(rmap, TFA987X_REV, &rev);
	if (ret < 0) {
		dev_err(dev, "Failed to read revision register: %d\n", ret);
		return ret;
	}

	switch (rev) {
	case 0x1b72:
	case 0x2b72:
	case 0x3b72:
	case 0x0c74:
		dev_info(dev, "Chip revision: 0x%04x\n", rev);
		break;
	default:
		dev_err(dev, "Unsupported chip revision: 0x%04x\n", rev);
		return -ENODEV;
	}

	regmap_write(rmap, TFA987X_SYS_CTRL0, TFA987X_SYS_CTRL0_I2CR_MSK);

	if ((rev & 0xff) == 0x72)
		tfa9872_init_n1b2(rmap);

	regmap_update_bits(rmap, TFA987X_SYS_CTRL0, TFA987X_SYS_CTRL0_DCDC_MSK,
			   FIELD_PREP(TFA987X_SYS_CTRL0_DCDC_MSK,
				      (u16)tfa987x_setup_dcdc(dev, rmap, rev)));

	regmap_update_bits(rmap, TFA987X_AUDIO_CTRL,
			   TFA987X_AUDIO_CTRL_DPSA_MSK, 0);

	regmap_update_bits(rmap, TFA987X_TDM_CFG0,
			   TFA987X_TDM_CFG0_FSBCLKS_MSK,
			   FIELD_PREP(TFA987X_TDM_CFG0_FSBCLKS_MSK, 0));
	regmap_update_bits(rmap, TFA987X_TDM_CFG1,
			   TFA987X_TDM_CFG1_NSLOTS_MSK |
			   TFA987X_TDM_CFG1_SLOTBITS_MSK,
			   FIELD_PREP(TFA987X_TDM_CFG1_NSLOTS_MSK, 1) |
			   FIELD_PREP(TFA987X_TDM_CFG1_SLOTBITS_MSK, 15));
	regmap_update_bits(rmap, TFA987X_TDM_CFG2,
			   TFA987X_TDM_CFG2_SWIDTH_MSK,
			   FIELD_PREP(TFA987X_TDM_CFG2_SWIDTH_MSK, 15));

	regmap_update_bits(rmap, TFA987X_TDM_CFG3,
			   TFA987X_TDM_CFG3_SPKE_MSK |
			   TFA987X_TDM_CFG3_DCE_MSK |
			   TFA987X_TDM_CFG3_CSE_MSK |
			   TFA987X_TDM_CFG3_VSE_MSK,
			   TFA987X_TDM_CFG3_SPKE_MSK);
	regmap_update_bits(rmap, TFA987X_TDM_CFG6,
			   TFA987X_TDM_CFG6_SPKS_MSK,
			   FIELD_PREP(TFA987X_TDM_CFG6_SPKS_MSK, 0));

	if ((rev & 0xff) == 0x72)
		regmap_update_bits(rmap, TFA987X_MODE1_DET1,
				   TFA987X_MODE1_DET1_LPM1MODE_MSK,
				   FIELD_PREP(TFA987X_MODE1_DET1_LPM1MODE_MSK, 1));

	/* Unmuting a stream starts the amp */
	tfa987x_amp_enable(tfa, false);
	regmap_update_bits(rmap, TFA987X_SYS_CTRL0,
			   TFA987X_SYS_CTRL0_PWDN_MSK, 0);

	return devm_snd_soc_register_component(dev, &tfa987x_component,
					       &tfa987x_dai, 1);
}

static const struct of_device_id tfa987x_of_match[] = {
	{ .compatible = "nxp,tfa9872" },
	{ .compatible = "nxp,tfa9874" },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa987x_of_match);

static struct i2c_driver tfa987x_i2c_driver = {
	.driver = {
		.name = "tfa987x",
		.of_match_table = tfa987x_of_match,
	},
	.probe = tfa987x_i2c_probe,
};
module_i2c_driver(tfa987x_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP Semiconductors TFA9872/TFA9874 driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("Tfa9872.cnt");
