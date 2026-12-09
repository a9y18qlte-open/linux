// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S2MM005 USB Type-C / PD controller driver
 *
 * Copyright (C) 2015 Samsung Electronics
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/usb/pd.h>
#include <linux/usb/role.h>
#include <linux/usb/typec.h>

#define S2MM005_REG_SW_VERSION		0x0008
#define S2MM005_REG_I2C_SLV_CMD		0x0010
#define S2MM005_REG_FUNC_STATE		0x0020
#define S2MM005_REG_SYNC_STATUS		0x0030
#define S2MM005_REG_LP_STATE		0x0060
#define S2MM005_REG_TX_REQUEST		0x0240
#define S2MM005_REG_RX_SRC_CAP		0x0260

#define S2MM005_INT_STATUS_LEN		48

/* FUNC_STATE fields */
#define S2MM005_FUNC_PD_STATE_MASK	GENMASK(7, 0)
#define S2MM005_FUNC_IS_SOURCE		BIT(25)
#define S2MM005_FUNC_IS_DFP		BIT(26)
#define S2MM005_FUNC_RP_LVL_MASK	GENMASK(28, 27)
#define S2MM005_FUNC_RP_LVL_SHIFT	27
#define S2MM005_RP_LVL_DEFAULT		1
#define S2MM005_RP_LVL_1_5A		2
#define S2MM005_RP_LVL_3_0A		3
#define S2MM005_FUNC_VBUS_CC_SHORT	BIT(29)
#define S2MM005_FUNC_VBUS_SBU_SHORT	BIT(30)

/* LP_STATE fields */
#define S2MM005_FUNC_RESET		BIT(31)

#define S2MM005_LP_AUTO_LPM		BIT(0)
#define S2MM005_LP_WATER_DET		BIT(3)
#define S2MM005_LP_SLEEP_CABLE_DET	BIT(8)
#define S2MM005_LP_SBU_CHECK_DONE	BIT(9)

/* PD states */
#define S2MM005_PE_INITIAL_DETACH	0
#define S2MM005_PE_SRC_SEND_CAPS	3
#define S2MM005_PE_SRC_NEGOTIATE_CAP	4
#define S2MM005_PE_SRC_TRANSITION_SUP	5
#define S2MM005_PE_SRC_READY		6
#define S2MM005_PE_SRC_DISABLED		7
#define S2MM005_PE_SRC_WAIT_NEW_CAPS	14
#define S2MM005_PE_SNK_WAIT_FOR_CAPS	17
#define S2MM005_PE_SNK_EVALUATE_CAP	18
#define S2MM005_PE_SNK_READY		21
#define S2MM005_PE_ERROR_RECOVERY	29
#define S2MM005_PE_PRS_SRC_OFF		52
#define S2MM005_PE_PRS_SRC_ON		64

/* I2C slave commands */
#define S2MM005_CMD_INT_CLEAR		0x01
#define S2MM005_CMD_TOGGLE_CTRL		0x02
#define S2MM005_CMD_MODE_CTRL		0x03
#define S2MM005_CMD_LPM			0x0f
#define S2MM005_LPM_AUTO		0x06
#define S2MM005_LPM_CABLE_WAKE		0x0d
#define S2MM005_MODE_ALT_START		0x31
#define S2MM005_MODE_DPM_START		0x42
#define S2MM005_MODE_DETACH		0x12
#define S2MM005_MODE_SRC		0x13
#define S2MM005_MODE_SNK		0x14

struct s2mm005 {
	struct device *dev;
	struct i2c_client *i2c;
	struct mutex i2c_lock;	/* I2C transfers */
	struct mutex supply_lock;	/* sink, pd, current_ua and voltage_uv */
	struct typec_port *port;
	struct typec_partner *partner;
	struct usb_role_switch *role_sw;
	struct power_supply *psy;
	struct regulator *vbus;
	bool vbus_on;
	bool sink;
	bool pd;
	int current_ua;
	int voltage_uv;
	u8 pd_state;
	u32 func_state;
};

static int s2mm005_read(struct s2mm005 *s2mm, u16 reg, void *buf, size_t len)
{
	u8 wbuf[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{
			.addr = s2mm->i2c->addr,
			.flags = 0,
			.len = sizeof(wbuf),
			.buf = wbuf,
		},
		{
			.addr = s2mm->i2c->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret, retry;

	mutex_lock(&s2mm->i2c_lock);
	for (retry = 0; retry < 5; retry++) {
		ret = i2c_transfer(s2mm->i2c->adapter, msgs, ARRAY_SIZE(msgs));
		if (ret == ARRAY_SIZE(msgs)) {
			ret = 0;
			break;
		}
		if (ret >= 0)
			ret = -EIO;
	}
	mutex_unlock(&s2mm->i2c_lock);

	if (ret < 0)
		dev_err(s2mm->dev, "i2c read reg 0x%04x failed: %d\n", reg, ret);

	return ret;
}

static int s2mm005_write(struct s2mm005 *s2mm, u16 reg, const u8 *data, size_t len)
{
	u8 buf[16];
	struct i2c_msg msg = {
		.addr = s2mm->i2c->addr,
		.flags = 0,
		.len = len + 2,
		.buf = buf,
	};
	int ret, retry;

	if (len + 2 > sizeof(buf))
		return -EINVAL;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;
	memcpy(&buf[2], data, len);

	mutex_lock(&s2mm->i2c_lock);
	for (retry = 0; retry < 5; retry++) {
		ret = i2c_transfer(s2mm->i2c->adapter, &msg, 1);
		if (ret == 1) {
			ret = 0;
			break;
		}
		if (ret >= 0)
			ret = -EIO;
	}
	mutex_unlock(&s2mm->i2c_lock);

	if (ret < 0)
		dev_err(s2mm->dev, "i2c write reg 0x%04x failed: %d\n", reg, ret);

	return ret;
}

static void s2mm005_int_clear(struct s2mm005 *s2mm)
{
	u8 val = S2MM005_CMD_INT_CLEAR;

	s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, &val, sizeof(val));
}

/*
 * Automatic low power mode is off after a reset of the chip. A cable that was
 * plugged in while it slept needs S2MM005_LPM_CABLE_WAKE.
 */
static void s2mm005_set_lpm(struct s2mm005 *s2mm, u8 mode)
{
	const u8 cmd[] = { S2MM005_CMD_LPM, mode };
	u8 val;
	int i;

	/* Reads wake the chip, as in the downstream driver */
	for (i = 0; i < 5; i++)
		s2mm005_read(s2mm, S2MM005_REG_SW_VERSION, &val, sizeof(val));
	usleep_range(10, 20);
	s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, sizeof(cmd));
}

static int s2mm005_set_mode(struct s2mm005 *s2mm, u8 mode)
{
	const u8 cmd[] = { S2MM005_CMD_MODE_CTRL, mode };

	return s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, sizeof(cmd));
}

/* What the downstream driver sets up in probe. The chip forgets it in a reset. */
static void s2mm005_start(struct s2mm005 *s2mm, u32 lp_state)
{
	if (!(lp_state & S2MM005_LP_AUTO_LPM))
		s2mm005_set_lpm(s2mm, S2MM005_LPM_AUTO);
	s2mm005_set_mode(s2mm, S2MM005_MODE_ALT_START);
}

/* Look for both kinds of partner again */
static int s2mm005_toggle_drp(struct s2mm005 *s2mm)
{
	static const u8 cmd[] = { S2MM005_CMD_TOGGLE_CTRL, 0x01, 0x00, 0x50, 0x03 };

	return s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, sizeof(cmd));
}

static enum typec_pwr_opmode s2mm005_get_pwr_opmode(u32 func_state, u8 pd_state)
{
	u32 rp_lvl;

	if (pd_state == S2MM005_PE_SRC_READY || pd_state == S2MM005_PE_SNK_READY)
		return TYPEC_PWR_MODE_PD;

	rp_lvl = (func_state & S2MM005_FUNC_RP_LVL_MASK) >>
		 S2MM005_FUNC_RP_LVL_SHIFT;
	switch (rp_lvl) {
	case S2MM005_RP_LVL_1_5A:
		return TYPEC_PWR_MODE_1_5A;
	case S2MM005_RP_LVL_3_0A:
		return TYPEC_PWR_MODE_3_0A;
	default:
		return TYPEC_PWR_MODE_USB;
	}
}

/*
 * What the source advertises with its Rp. 0 while that is not certain: before
 * the SBU check and with VBUS shorted to CC or SBU.
 */
static int s2mm005_rp_current(u32 func_state, u32 lp_state)
{
	u32 rp_lvl = (func_state & S2MM005_FUNC_RP_LVL_MASK) >> S2MM005_FUNC_RP_LVL_SHIFT;

	if (!(lp_state & S2MM005_LP_SBU_CHECK_DONE) ||
	    func_state & (S2MM005_FUNC_VBUS_CC_SHORT | S2MM005_FUNC_VBUS_SBU_SHORT))
		return 0;

	switch (rp_lvl) {
	case S2MM005_RP_LVL_DEFAULT:
		return 500000;
	case S2MM005_RP_LVL_1_5A:
		return 1500000;
	case S2MM005_RP_LVL_3_0A:
		return 3000000;
	default:
		return 0;
	}
}

/* The PD contract that the chip made by itself: what it asked for of the offer */
static bool s2mm005_get_contract(struct s2mm005 *s2mm, int *voltage_uv, int *current_ua)
{
	__le32 msg[1 + PDO_MAX_OBJECTS];
	u32 rdo, pdo;
	int pos;

	/* Each message is a header and the data objects */
	if (s2mm005_read(s2mm, S2MM005_REG_TX_REQUEST, msg, 2 * sizeof(msg[0])) < 0)
		return false;
	rdo = le32_to_cpu(msg[1]);
	pos = rdo_index(rdo);

	if (s2mm005_read(s2mm, S2MM005_REG_RX_SRC_CAP, msg, sizeof(msg)) < 0)
		return false;
	if (!pos || pos > pd_header_cnt(le32_to_cpu(msg[0])))
		return false;
	pdo = le32_to_cpu(msg[pos]);
	if (pdo_type(pdo) != PDO_TYPE_FIXED)
		return false;

	*voltage_uv = pdo_fixed_voltage(pdo) * 1000;
	*current_ua = min(pdo_max_current(pdo), rdo_op_current(rdo)) * 1000;
	return true;
}

static void s2mm005_update_supply(struct s2mm005 *s2mm, bool sink, u32 func_state,
				  u32 lp_state)
{
	int voltage_uv = 0, current_ua = 0;
	bool pd = false;

	if (sink && (func_state & S2MM005_FUNC_PD_STATE_MASK) == S2MM005_PE_SNK_READY) {
		pd = s2mm005_get_contract(s2mm, &voltage_uv, &current_ua);
	} else if (sink) {
		voltage_uv = 5000000;
		current_ua = s2mm005_rp_current(func_state, lp_state);
	}

	scoped_guard(mutex, &s2mm->supply_lock) {
		if (sink == s2mm->sink && pd == s2mm->pd &&
		    voltage_uv == s2mm->voltage_uv && current_ua == s2mm->current_ua)
			return;
		s2mm->sink = sink;
		s2mm->pd = pd;
		s2mm->voltage_uv = voltage_uv;
		s2mm->current_ua = current_ua;
	}
	if (pd)
		dev_info(s2mm->dev, "PD contract: %d mV, %d mA\n", voltage_uv / 1000,
			 current_ua / 1000);
	power_supply_changed(s2mm->psy);
}

static void s2mm005_set_vbus(struct s2mm005 *s2mm, bool on)
{
	int ret;

	if (!s2mm->vbus || on == s2mm->vbus_on)
		return;

	ret = on ? regulator_enable(s2mm->vbus) : regulator_disable(s2mm->vbus);
	if (ret) {
		dev_err(s2mm->dev, "failed to turn VBUS %s: %d\n", on ? "on" : "off", ret);
		return;
	}
	s2mm->vbus_on = on;
	dev_info(s2mm->dev, "VBUS %s\n", on ? "on" : "off");
}

/* The same states as downstream. All others keep VBUS as it is. */
static void s2mm005_update_vbus(struct s2mm005 *s2mm, u8 pd_state)
{
	switch (pd_state) {
	case S2MM005_PE_SRC_SEND_CAPS:
	case S2MM005_PE_SRC_NEGOTIATE_CAP:
	case S2MM005_PE_SRC_TRANSITION_SUP:
	case S2MM005_PE_SRC_READY:
	case S2MM005_PE_SRC_DISABLED:
	case S2MM005_PE_PRS_SRC_ON:
		s2mm005_set_vbus(s2mm, true);
		break;
	case S2MM005_PE_INITIAL_DETACH:
	case S2MM005_PE_SNK_WAIT_FOR_CAPS:
	case S2MM005_PE_SNK_EVALUATE_CAP:
	case S2MM005_PE_SNK_READY:
	case S2MM005_PE_ERROR_RECOVERY:
	case S2MM005_PE_PRS_SRC_OFF:
		s2mm005_set_vbus(s2mm, false);
		break;
	}
}

static void s2mm005_update_state(struct s2mm005 *s2mm, u32 func_state, u32 lp_state)
{
	u8 pd_state = func_state & S2MM005_FUNC_PD_STATE_MASK;
	enum typec_role pwr_role;
	enum typec_data_role data_role;
	enum typec_pwr_opmode opmode;
	enum usb_role usb_role;

	if (func_state != s2mm->func_state)
		dev_info(s2mm->dev, "state %u, func %#x, lp %#x\n", pd_state, func_state,
			 lp_state);
	s2mm->func_state = func_state;

	if (func_state & S2MM005_FUNC_RESET)
		s2mm005_start(s2mm, lp_state);

	if (pd_state == S2MM005_PE_SRC_WAIT_NEW_CAPS &&
	    lp_state & S2MM005_LP_SLEEP_CABLE_DET) {
		s2mm005_set_lpm(s2mm, S2MM005_LPM_CABLE_WAKE);
		return;
	}
	/*
	 * The chip does not go on as a source, and so never asks for VBUS,
	 * before this command. The downstream driver sends it in probe. Here it
	 * waits for a USB device, as it may also allow a higher voltage from a
	 * charger.
	 */
	if (pd_state == S2MM005_PE_SRC_WAIT_NEW_CAPS) {
		s2mm005_set_mode(s2mm, S2MM005_MODE_DPM_START);
		return;
	}

	s2mm005_update_vbus(s2mm, pd_state);

	if (pd_state == S2MM005_PE_INITIAL_DETACH) {
		if (s2mm->partner) {
			typec_unregister_partner(s2mm->partner);
			s2mm->partner = NULL;
		}
		typec_set_pwr_role(s2mm->port, TYPEC_SINK);
		typec_set_data_role(s2mm->port, TYPEC_DEVICE);
		typec_set_pwr_opmode(s2mm->port, TYPEC_PWR_MODE_USB);
		if (s2mm->role_sw)
			usb_role_switch_set_role(s2mm->role_sw, USB_ROLE_NONE);
		s2mm005_update_supply(s2mm, false, 0, 0);
		if (s2mm->pd_state != S2MM005_PE_INITIAL_DETACH)
			s2mm005_toggle_drp(s2mm);
		s2mm->pd_state = pd_state;
		return;
	}

	pwr_role = (func_state & S2MM005_FUNC_IS_SOURCE) ?
		   TYPEC_SOURCE : TYPEC_SINK;
	data_role = (func_state & S2MM005_FUNC_IS_DFP) ?
		    TYPEC_HOST : TYPEC_DEVICE;
	opmode = s2mm005_get_pwr_opmode(func_state, pd_state);
	usb_role = (data_role == TYPEC_HOST) ? USB_ROLE_HOST : USB_ROLE_DEVICE;

	typec_set_pwr_role(s2mm->port, pwr_role);
	typec_set_data_role(s2mm->port, data_role);
	typec_set_pwr_opmode(s2mm->port, opmode);
	if (s2mm->role_sw)
		usb_role_switch_set_role(s2mm->role_sw, usb_role);

	if (!s2mm->partner) {
		struct typec_partner_desc desc = {
			.usb_pd = (opmode == TYPEC_PWR_MODE_PD),
			.accessory = TYPEC_ACCESSORY_NONE,
		};
		struct typec_partner *partner;

		partner = typec_register_partner(s2mm->port, &desc);
		if (IS_ERR(partner))
			dev_err(s2mm->dev, "failed to register partner: %ld\n",
				PTR_ERR(partner));
		else
			s2mm->partner = partner;
	}

	s2mm005_update_supply(s2mm, pwr_role == TYPEC_SINK, func_state, lp_state);
	s2mm->pd_state = pd_state;
}

static irqreturn_t s2mm005_irq_thread(int irq, void *data)
{
	struct s2mm005 *s2mm = data;
	u8 lp_buf[4], func_buf[4], int_buf[S2MM005_INT_STATUS_LEN];
	u32 lp_state, func_state;
	int ret;

	ret = s2mm005_read(s2mm, S2MM005_REG_LP_STATE, lp_buf, sizeof(lp_buf));
	if (ret < 0)
		goto out;
	lp_state = le32_to_cpup((__le32 *)lp_buf);

	if (lp_state & S2MM005_LP_WATER_DET) {
		dev_warn(s2mm->dev, "moisture detected on Type-C port\n");
		s2mm005_set_vbus(s2mm, false);
		s2mm005_update_supply(s2mm, false, 0, 0);
		s2mm005_int_clear(s2mm);
		goto out;
	}

	ret = s2mm005_read(s2mm, S2MM005_REG_FUNC_STATE, func_buf, sizeof(func_buf));
	if (ret < 0)
		goto out;
	func_state = le32_to_cpup((__le32 *)func_buf);

	s2mm005_read(s2mm, S2MM005_REG_SYNC_STATUS, int_buf, sizeof(int_buf));
	s2mm005_int_clear(s2mm);

	s2mm005_update_state(s2mm, func_state, lp_state);
out:
	return IRQ_HANDLED;
}

static int s2mm005_port_type_set(struct typec_port *port,
				 enum typec_port_type type)
{
	struct s2mm005 *s2mm = typec_get_drvdata(port);
	u8 cmd[2];
	int ret;

	switch (type) {
	case TYPEC_PORT_SRC:
		cmd[0] = S2MM005_CMD_MODE_CTRL;
		cmd[1] = S2MM005_MODE_DETACH;
		ret = s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, 2);
		if (ret < 0)
			return ret;
		msleep(200);
		cmd[1] = S2MM005_MODE_SRC;
		return s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, 2);
	case TYPEC_PORT_SNK:
		cmd[0] = S2MM005_CMD_MODE_CTRL;
		cmd[1] = S2MM005_MODE_DETACH;
		ret = s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, 2);
		if (ret < 0)
			return ret;
		msleep(200);
		cmd[1] = S2MM005_MODE_SNK;
		return s2mm005_write(s2mm, S2MM005_REG_I2C_SLV_CMD, cmd, 2);
	case TYPEC_PORT_DRP:
		return s2mm005_toggle_drp(s2mm);
	default:
		return -EINVAL;
	}
}

static const struct typec_operations s2mm005_ops = {
	.port_type_set = s2mm005_port_type_set,
};

static int s2mm005_psy_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct s2mm005 *s2mm = power_supply_get_drvdata(psy);

	guard(mutex)(&s2mm->supply_lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = s2mm->sink;
		return 0;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = s2mm->pd ? POWER_SUPPLY_USB_TYPE_PD : POWER_SUPPLY_USB_TYPE_C;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = s2mm->voltage_uv;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = s2mm->current_ua;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property s2mm005_psy_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

/* Tells the charger what the port advertises; not a charger of its own */
static const struct power_supply_desc s2mm005_psy_desc = {
	.name = "s2mm005",
	.type = POWER_SUPPLY_TYPE_UNKNOWN,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_C) | BIT(POWER_SUPPLY_USB_TYPE_PD),
	.properties = s2mm005_psy_props,
	.num_properties = ARRAY_SIZE(s2mm005_psy_props),
	.get_property = s2mm005_psy_get_property,
};

static int s2mm005_probe(struct i2c_client *i2c)
{
	struct power_supply_config psy_cfg = {};
	struct s2mm005 *s2mm;
	struct typec_capability cap = {};
	u8 sw_ver[4], func_buf[4], lp_buf[4];
	int ret;

	if (!i2c_check_functionality(i2c->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	s2mm = devm_kzalloc(&i2c->dev, sizeof(*s2mm), GFP_KERNEL);
	if (!s2mm)
		return -ENOMEM;

	s2mm->dev = &i2c->dev;
	s2mm->i2c = i2c;
	mutex_init(&s2mm->i2c_lock);
	mutex_init(&s2mm->supply_lock);
	i2c_set_clientdata(i2c, s2mm);

	ret = s2mm005_read(s2mm, S2MM005_REG_SW_VERSION, sw_ver, sizeof(sw_ver));
	if (ret < 0)
		return ret;

	dev_info(s2mm->dev, "S2MM005 SW version: %02x.%02x.%02x (boot %02x)\n",
		 sw_ver[2], sw_ver[1], sw_ver[0], sw_ver[3]);

	psy_cfg.drv_data = s2mm;
	psy_cfg.fwnode = dev_fwnode(s2mm->dev);
	s2mm->psy = devm_power_supply_register(s2mm->dev, &s2mm005_psy_desc, &psy_cfg);
	if (IS_ERR(s2mm->psy))
		return dev_err_probe(s2mm->dev, PTR_ERR(s2mm->psy),
				     "failed to register power supply\n");

	s2mm->vbus = devm_regulator_get_optional(s2mm->dev, "vbus");
	if (IS_ERR(s2mm->vbus)) {
		if (PTR_ERR(s2mm->vbus) != -ENODEV)
			return dev_err_probe(s2mm->dev, PTR_ERR(s2mm->vbus),
					     "failed to get the VBUS supply\n");
		s2mm->vbus = NULL;
	}

	s2mm->role_sw = usb_role_switch_get(s2mm->dev);
	if (IS_ERR(s2mm->role_sw))
		return dev_err_probe(s2mm->dev, PTR_ERR(s2mm->role_sw),
				     "failed to get usb role switch\n");

	cap.revision = USB_TYPEC_REV_1_2;
	cap.pd_revision = 0x0300;
	cap.type = TYPEC_PORT_DRP;
	cap.data = TYPEC_PORT_DRD;
	cap.prefer_role = TYPEC_NO_PREFERRED_ROLE;
	cap.fwnode = dev_fwnode(s2mm->dev);
	cap.driver_data = s2mm;
	cap.ops = &s2mm005_ops;

	s2mm->port = typec_register_port(s2mm->dev, &cap);
	if (IS_ERR(s2mm->port)) {
		ret = PTR_ERR(s2mm->port);
		goto err_role_sw;
	}

	s2mm005_start(s2mm, 0);

	ret = s2mm005_read(s2mm, S2MM005_REG_LP_STATE, lp_buf, sizeof(lp_buf));
	if (ret == 0)
		ret = s2mm005_read(s2mm, S2MM005_REG_FUNC_STATE, func_buf, sizeof(func_buf));
	if (ret == 0)
		s2mm005_update_state(s2mm, le32_to_cpup((__le32 *)func_buf),
				     le32_to_cpup((__le32 *)lp_buf));

	if (i2c->irq > 0) {
		s2mm005_int_clear(s2mm);
		ret = devm_request_threaded_irq(s2mm->dev, i2c->irq, NULL,
						s2mm005_irq_thread,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"s2mm005-typec", s2mm);
		if (ret < 0) {
			dev_err(s2mm->dev, "failed to request IRQ %d: %d\n",
				i2c->irq, ret);
			goto err_port;
		}
	}

	return 0;

err_port:
	s2mm005_set_vbus(s2mm, false);
	if (s2mm->partner)
		typec_unregister_partner(s2mm->partner);
	typec_unregister_port(s2mm->port);
err_role_sw:
	if (s2mm->role_sw)
		usb_role_switch_put(s2mm->role_sw);
	return ret;
}

static void s2mm005_remove(struct i2c_client *i2c)
{
	struct s2mm005 *s2mm = i2c_get_clientdata(i2c);

	if (i2c->irq > 0)
		disable_irq(i2c->irq);
	s2mm005_set_vbus(s2mm, false);
	if (s2mm->partner)
		typec_unregister_partner(s2mm->partner);
	typec_unregister_port(s2mm->port);
	if (s2mm->role_sw)
		usb_role_switch_put(s2mm->role_sw);
}

static void s2mm005_shutdown(struct i2c_client *i2c)
{
	struct s2mm005 *s2mm = i2c_get_clientdata(i2c);

	if (i2c->irq > 0)
		disable_irq(i2c->irq);
	s2mm005_set_vbus(s2mm, false);
}

static const struct of_device_id s2mm005_of_match[] = {
	{ .compatible = "samsung,s2mm005" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mm005_of_match);

static struct i2c_driver s2mm005_driver = {
	.driver = {
		.name = "s2mm005",
		.of_match_table = s2mm005_of_match,
	},
	.probe = s2mm005_probe,
	.remove = s2mm005_remove,
	.shutdown = s2mm005_shutdown,
};
module_i2c_driver(s2mm005_driver);

MODULE_DESCRIPTION("Samsung S2MM005 USB Type-C controller driver");
MODULE_LICENSE("GPL");
