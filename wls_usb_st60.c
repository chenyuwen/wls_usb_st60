#include <linux/module.h>
#include <linux/i2c.h>

#include "wls_usb_st60.h"

static int st60_read_reg(struct wls_usb_st60 *wusb, unsigned int reg,
	unsigned int shift, unsigned long mask)
{
	int val = 0, ret = 0;

	ret = regmap_read(wusb->regmap, reg, &val);
	if (ret < 0) {
		dev_err(wusb->dev, "read %u failed.\n", reg);
		return ret;
	}

	return ((val & mask) >> shift);
}
#define ST60_READ_SUBREG(wusb, reg, subreg) \
	st60_read_reg(wusb, ST60_REG_##reg, ST60_##reg##_##subreg##_SHIFT, \
		ST60_##reg##_##subreg##_MASK)

#define ST60_READ_REG(wusb, reg) \
	st60_read_reg(wusb, ST60_REG_##reg, 0, 0xFF)

static int st60_write_reg(struct wls_usb_st60 *wusb, unsigned int reg,
	unsigned int shift, unsigned long mask, unsigned int val)
{
	int newval = 0, ret = 0;

	ret = regmap_read(wusb->regmap, reg, &newval);
	if (ret < 0) {
		dev_err(wusb->dev, "read %u failed.\n", reg);
		return ret;
	}

	if ((val & (~(mask >> shift)))) {
		dev_err(wusb->dev, "The register value 0x%x was too large.\n", val);
		dump_stack();
	}

	newval = (newval & ((~mask) & 0xFF)) | ((val << shift) & mask);
	ret = regmap_write(wusb->regmap, reg, newval);
	if (ret < 0) {
		dev_err(wusb->dev, "read %u failed.\n", reg);
		return ret;
	}

	return 0;
}
#define ST60_WRITE_SUBREG(wusb, reg, subreg, val) \
	st60_write_reg(wusb, ST60_REG_##reg, ST60_##reg##_##subreg##_SHIFT, \
		ST60_##reg##_##subreg##_MASK, val)

#define ST60_WRITE_REG(wusb, reg, val) \
	st60_write_reg(wusb, ST60_REG_##reg, 0, 0xFF, val)


static int st60_remote_wait_for_ready(struct wls_usb_st60 *wusb)
{
	int ret = 0, retry = 30;

retry:
	ret = ST60_READ_SUBREG(wusb, RMT_STATUS, REMOTE_BUSY);
	if (ret < 0) {
		return -EINVAL;
	}

	if (ret == 0) {
		return 0;
	}

	if (ret && retry--) {
		msleep(2);
		goto retry;
	}

	return -ETIMEDOUT;
}

static int st60_remote_read_reg(struct wls_usb_st60 *wusb, unsigned int reg,
	unsigned int shift, unsigned long mask)
{
	int ret = 0;

	mutex_lock(&wusb->remote_mutex);
	ret = st60_remote_wait_for_ready(wusb);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = ST60_WRITE_REG(wusb, RMT_ADDR, reg);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = ST60_WRITE_REG(wusb, RMT_CTRL, 0x1);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = st60_remote_wait_for_ready(wusb);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = st60_read_reg(wusb, ST60_REG_RMT_DATA_RD, shift, mask);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}
	mutex_unlock(&wusb->remote_mutex);
	return ret;
}
#define ST60_REMOTE_READ_SUBREG(wusb, reg, subreg) \
	st60_remote_read_reg(wusb, ST60_REG_##reg, ST60_##reg##_##subreg##_SHIFT, \
		ST60_##reg##_##subreg##_MASK)

#define ST60_REMOTE_READ_REG(wusb, reg) \
	st60_remote_read_reg(wusb, ST60_REG_##reg, 0, 0xFF)

static int st60_remote_write_reg(struct wls_usb_st60 *wusb, unsigned int reg,
	unsigned int shift, unsigned long mask, unsigned int val)
{
	int ret = 0;

	mutex_lock(&wusb->remote_mutex);
	ret = st60_remote_wait_for_ready(wusb);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = ST60_WRITE_REG(wusb, RMT_ADDR, reg);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = st60_write_reg(wusb, ST60_REG_RMT_DATA_WR, shift, mask, val);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = ST60_WRITE_REG(wusb, RMT_CTRL, 0x3);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}

	ret = st60_remote_wait_for_ready(wusb);
	if (ret < 0) {
		mutex_unlock(&wusb->remote_mutex);
		return ret;
	}
	mutex_unlock(&wusb->remote_mutex);
	return 0;
}
#define ST60_REMOTE_WRITE_SUBREG(wusb, reg, subreg, val) \
	st60_remote_write_reg(wusb, ST60_REG_##reg, ST60_##reg##_##subreg##_SHIFT, \
		ST60_##reg##_##subreg##_MASK, val)

#define ST60_REMOTE_WRITE_REG(wusb, reg, val) \
	st60_remote_write_reg(wusb, ST60_REG_##reg, 0, 0xFF, val)

static const struct regmap_config st60_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= ST60_REG_ADDR_END,
};

static int st60_local_device_mode(struct wls_usb_st60 *wusb)
{
	int ret = 0;

	ret = ST60_WRITE_SUBREG(wusb, CFG_LOCAL_ID2, LOCAL_ID_OTA, ST60_IDO_LOCAL);
	if (ret) {
		dev_err(wusb->dev, "failed to write id2 register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, CFG_LOCAL_ID2, LOCAL_ID_DISCOVERY,
		ST60_IDD_FULL_DETECTION);
	if (ret) {
		dev_err(wusb->dev, "failed to write id2 register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, CFG_PARTNER_ID2, PARTNER_ID_OTA, ST60_IDO_REMOTE);
	if (ret) {
		dev_err(wusb->dev, "failed to write id2 register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, CFG_PARTNER_ID2, PARTNER_ID_DISCOVERY,
		ST60_IDD_PASSIVE_DETECTION);
	if (ret) {
		dev_err(wusb->dev, "failed to write id2 register\n");
		return ret;
	}

	/* rf link direction and protocol */
	ret = ST60_WRITE_SUBREG(wusb, CFG_LOCAL_ID1, LOCAL_ID_DIRECTION,
		ST60_IDD_SLAVE_SINK_DOWNSTEAM);
	if (ret) {
		dev_err(wusb->dev, "failed to write id2 register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, CFG_LOCAL_ID1, LOCAL_ID_PROTOCOL,
		ST60_IDP_EUSB2_DSPp_EUSB2_USPh);
	if (ret) {
		dev_err(wusb->dev, "failed to write id2 register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, CFG_PARTNER_ID1, PARTNER_ID_DIRECTION,
		ST60_IDD_MASTER_SOURCE_UPSTREAM);
	if (ret) {
		dev_err(wusb->dev, "failed to write partner_id1 register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, CFG_PARTNER_ID1, PARTNER_ID_PROTOCOL,
		ST60_IDP_EUSB2_DSPr_EUSB2_USPr);
	if (ret) {
		dev_err(wusb->dev, "failed to write partner_id1 register\n");
		return ret;
	}

	/* enable sleep */
	ret = ST60_WRITE_REG(wusb, WATCHDOG_TIMER, 0x3c);
	if (ret) {
		dev_err(wusb->dev, "failed to write watchdog timer register\n");
		return ret;
	}

	ret = ST60_WRITE_REG(wusb, SLEEP_TIMER, 0x32);
	if (ret) {
		dev_err(wusb->dev, "failed to write watc timer register\n");
		return ret;
	}

	ret = ST60_WRITE_SUBREG(wusb, POWER_CTRL1, SLEEP_EN, 1);
	if (ret) {
		dev_err(wusb->dev, "failed to write sleep_en register\n");
		return ret;
	}

	/* enable HL watchdog */
	ret = st60_write_reg(wusb, ST60_REG_EXTENDED_CTRL_ADDR, 0, 0xFF,
		ST60_REG_EXT_CTRL_3);
	if (ret) {
		dev_err(wusb->dev, "failed to write hw_wdg_sens register\n");
		return ret;
	}

	ret = st60_write_reg(wusb, ST60_REG_EXTENDED_CTRL_DATA, 0, 0xFF,
		ST60_EXT_CTRL_3_HL_WDG_SENS_MASK);
	if (ret) {
		dev_err(wusb->dev, "failed to write hw_wdg_sens register\n");
		return ret;
	}
	return 0;
}

static int st60_remote_device_mode(struct wls_usb_st60 *wusb)
{
	int ret = 0;

	ret = ST60_REMOTE_WRITE_REG(wusb, WATCHDOG_TIMER, 0x3c);
	if (ret) {
		goto out;
	}

	ret = ST60_REMOTE_WRITE_REG(wusb, SLEEP_TIMER, 0x32);
	if (ret) {
		goto out;
	}
	ST60_REMOTE_WRITE_SUBREG(wusb, POWER_CTRL1, SLEEP_EN, 1);

out:
	st60_remote_write_reg(wusb, ST60_REG_EXTENDED_CTRL_ADDR, 0, 0xFF,
		ST60_REG_EXT_CTRL_3);
	st60_remote_write_reg(wusb, ST60_REG_EXTENDED_CTRL_DATA, 0, 0xFF,
		ST60_EXT_CTRL_3_HL_WDG_SENS_MASK);
	return 0;
}

static int st60_wireless_usb_enable(struct wls_usb_st60 *wusb)
{
	int ret = 0;

	if (wusb->is_enabled && !wusb->force_reconfig) {
		dev_info(wusb->dev, "The wireless usb was Enabled\n");
		return 0;
	}
	wusb->force_reconfig = 0;

	pinctrl_select_state(wusb->pinctrl, wusb->pins_enable);

	ret = st60_local_device_mode(wusb);
	if (ret) {
		dev_err(wusb->dev, "enter device mode failed.\n");
		return ret;
	}

	ret = st60_remote_device_mode(wusb);
	if (ret) {
		dev_err(wusb->dev, "enter device mode failed.\n");
		return ret;
	}

	/* enable tunneling */
	ret = ST60_WRITE_SUBREG(wusb, TUNNELING_CMD, TUNNELING_CMD, 1);
	if (ret) {
		dev_err(wusb->dev, "failed to write tunneling_cmd register\n");
		return ret;
	}

	wusb->is_enabled = 1;
	dev_info(wusb->dev, "Enable wireless usb successful\n");
	return 0;
}

static int st60_wireless_usb_disable(struct wls_usb_st60 *wusb)
{
	int ret = 0;

	if (!wusb->is_enabled && !wusb->force_reconfig) {
		dev_info(wusb->dev, "The wireless usb was Disabled\n");
		return 0;
	}
	wusb->force_reconfig = 0;

	ret = st60_local_device_mode(wusb);
	if (ret) {
		dev_err(wusb->dev, "enter device mode failed.\n");
		return ret;
	}

	pinctrl_select_state(wusb->pinctrl, wusb->pins_disable);

	wusb->is_enabled = 0;
	dev_info(wusb->dev, "Disable wireless usb successful\n");
	return 0;
}

#define LINK_STATUS_FILTER_DELAY_MS (100)
static irqreturn_t st60_irq_handler(int irq, void *data)
{
	struct wls_usb_st60 *wusb = data;
	int int_event1 = ST60_READ_REG(wusb, INT_EVENT1);

	dev_err(wusb->dev, "%s: INT_EVENT1: 0x%x\n", __func__,
		ST60_READ_REG(wusb, INT_EVENT1));
	dev_err(wusb->dev, "%s: INT_EVENT2: 0x%x\n", __func__,
		ST60_READ_REG(wusb, INT_EVENT2));
	dev_err(wusb->dev, "%s: INT_EVENT3: 0x%x\n", __func__,
		ST60_READ_REG(wusb, INT_EVENT3));

	if (int_event1 & ST60_INT1_EVT_LINK_DISABLED_MASK) {
		wusb->force_reconfig = 1;
	}

	dev_err(wusb->dev, "link_status: %d",
		ST60_READ_SUBREG(wusb, RF_LINK_STATUS, LINK_STATE));
	mod_delayed_work(system_wq, &wusb->link_status_work,
		msecs_to_jiffies(LINK_STATUS_FILTER_DELAY_MS));

	ST60_WRITE_REG(wusb, INT_CLEAR1, 0xFF);
	ST60_WRITE_REG(wusb, INT_CLEAR2, 0xFF);
	ST60_WRITE_REG(wusb, INT_CLEAR3, 0xFF);
	return IRQ_HANDLED;
}

#ifdef CONFIG_DEBUG_FS
const unsigned int register_lists[] = {
	/* CHIP_ID */
	ST60_REG_ID_1,

	/* RF_PATH */
	ST60_REG_TX_MOD60G_ALC,

	/* GPIO */
	ST60_REG_GPIO_DAT_VAL,
	ST60_REG_GPIO_DAT_SC,
	ST60_REG_GPIO0_CTRL,
	ST60_REG_GPIO1_CTRL,
	ST60_REG_GPIO2_CTRL,
	ST60_REG_GPIO3_CTRL,
	ST60_REG_RF_EN_CTRL,

	/* TEMP */
	ST60_REG_TEMP_SENS_CTRL0,
	ST60_REG_TEMP_SENS_CTRL1,
	ST60_REG_TEMP_SENS_CTRL3,
	ST60_REG_TEMP_DATA,
	ST60_REG_TEMP_DATA_PRV,

	/* POUT_CAL */
	ST60_REG_PWR_TEMP_COMP_CTRL,

	/* RESET */
	ST60_REG_MAIN_RESET,
	ST60_REG_RST_SPARE1,

	/* RF_LINK */
	ST60_REG_CFG_LOCAL_ID1,
	ST60_REG_CFG_PARTNER_ID1,
	ST60_REG_TUNNELING_CMD,
	ST60_REG_LOW_POWER_CMD,
	ST60_REG_CFG_LOCAL_ID2,
	ST60_REG_CFG_PARTNER_ID2,
	ST60_REG_RF_LINK_STATUS,
	ST60_REG_POWER_CTRL1,

	/* RFDET_LOW_POWER */
	ST60_REG_WATCHDOG_TIMER,
	ST60_REG_SLEEP_TIMER,
	ST60_REG_DISCO_SPARE1,

	/* RRA */
	ST60_REG_RMT_DATA_WR,
	ST60_REG_RMT_ADDR,
	ST60_REG_RMT_CTRL,
	ST60_REG_RMT_STATUS,
	ST60_REG_RMT_DATA_RD,
	ST60_REG_NOTEPAD0,
	ST60_REG_NOTEPAD1,
	ST60_REG_NOTEPAD2,
	ST60_REG_NOTEPAD3,
	ST60_REG_NOTEPAD4,
	ST60_REG_NOTEPAD5,
	ST60_REG_NOTEPAD6,
	ST60_REG_NOTEPAD7,

	/* ABB_FTC */
	ST60_REG_ABB_FTC_DC,
	ST60_REG_ABB_FTC_CW0,
	ST60_REG_ABB_FTC_CW1,

	/* ABB_DCD */
	ST60_REG_ABB_DCC_DC2,

	/* INTERRUPTS */
	ST60_REG_INT_EVENT1,
	ST60_REG_INT_EVENT2,
	ST60_REG_INT_EVENT3,
	ST60_REG_INT_MASK1,
	ST60_REG_INT_MASK2,
	ST60_REG_INT_MASK3,
	ST60_REG_INT_CLEAR1,
	ST60_REG_INT_CLEAR2,
	ST60_REG_INT_CLEAR3,
	ST60_REG_FAILED_ATTEMPT_CLR,
	ST60_REG_FAILED_ATTEMPT,

	/* TUNNEL */
	ST60_REG_LOW_SPEED_CONFIG,
	ST60_REG_EUSB2_CONFIG,
	ST60_REG_TUNNELING_STATUS2,
	ST60_REG_TUNNELING_TEST,

	/* EXTENDED */
	ST60_REG_EXTENDED_CTRL_ADDR,
	ST60_REG_EXTENDED_CTRL_DATA,
};

static int st60_register_read(struct seq_file *seq, void *offset)
{
	struct wls_usb_st60 *wusb = dev_get_drvdata(seq->private);
	int ret = 0, i = 0;

	for (i = 0; i < ARRAY_SIZE(register_lists); i++) {
		ret = st60_read_reg(wusb, register_lists[i], 0, 0xFF);
		if (ret < 0) {
			continue;
		}

		seq_printf(seq, "%.2x: %.2x\n", register_lists[i], ret);
	}
	return 0;
}

static int st60_remote_register_read(struct seq_file *seq, void *offset)
{
	struct wls_usb_st60 *wusb = dev_get_drvdata(seq->private);
	int ret = 0, i = 0;

	for (i = 0; i < ARRAY_SIZE(register_lists); i++) {
		ret = st60_remote_read_reg(wusb, register_lists[i], 0, 0xFF);
		if (ret < 0) {
			continue;
		}

		seq_printf(seq, "%.2x: %.2x\n", register_lists[i], ret);
	}
	return 0;
}

static int st60_address_get(void *data, u64 *val)
{
	struct wls_usb_st60 *wusb = data;

	*val = wusb->address;
	return 0;
}

static int st60_address_set(void *data, u64 val)
{
	struct wls_usb_st60 *wusb = data;

	wusb->address = (unsigned int)val;
	return 0;
}
DEFINE_SIMPLE_ATTRIBUTE(st60_address_fops, st60_address_get, st60_address_set, "%llx\n");

static int st60_remote_address_get(void *data, u64 *val)
{
	struct wls_usb_st60 *wusb = data;

	*val = wusb->remote_address;
	return 0;
}

static int st60_remote_address_set(void *data, u64 val)
{
	struct wls_usb_st60 *wusb = data;

	wusb->remote_address = (unsigned int)val;
	return 0;
}
DEFINE_SIMPLE_ATTRIBUTE(st60_remote_address_fops, st60_remote_address_get,
	st60_remote_address_set, "%llx\n");

static int st60_data_get(void *data, u64 *val)
{
	struct wls_usb_st60 *wusb = data;
	int ret = 0;

	ret = st60_read_reg(wusb, wusb->address, 0, 0xFF);
	if (ret < 0) {
		return ret;
	}

	*val = ret;
	return 0;
}

static int st60_data_set(void *data, u64 val)
{
	struct wls_usb_st60 *wusb = data;

	return st60_write_reg(wusb, wusb->address, 0, 0xFF, val);
}
DEFINE_SIMPLE_ATTRIBUTE(st60_data_fops, st60_data_get, st60_data_set, "%llx\n");

static int st60_remote_data_get(void *data, u64 *val)
{
	struct wls_usb_st60 *wusb = data;
	int ret = 0;

	ret = st60_remote_read_reg(wusb, wusb->remote_address, 0, 0xFF);
	if (ret < 0) {
		return ret;
	}

	*val = ret;
	return 0;
}

static int st60_remote_data_set(void *data, u64 val)
{
	struct wls_usb_st60 *wusb = data;

	return st60_remote_write_reg(wusb, wusb->remote_address, 0, 0xFF, val);
}
DEFINE_SIMPLE_ATTRIBUTE(st60_remote_data_fops, st60_remote_data_get,
	st60_remote_data_set, "%llx\n");

static int st60_enable_get(void *data, u64 *val)
{
	struct wls_usb_st60 *wusb = data;

	*val = wusb->is_enabled;
	return 0;
}

static int st60_enable_set(void *data, u64 val)
{
	struct wls_usb_st60 *wusb = data;
	int ret = 0;

	if (val) {
		mutex_lock(&wusb->mutex);
		ret = st60_wireless_usb_enable(wusb);
		mutex_unlock(&wusb->mutex);
	} else {
		mutex_lock(&wusb->mutex);
		ret = st60_wireless_usb_disable(wusb);
		mutex_unlock(&wusb->mutex);
	}
	return ret;
}
DEFINE_SIMPLE_ATTRIBUTE(st60_enable_fops, st60_enable_get, st60_enable_set, "%llu\n");
#endif

static int st60_chip_link_reset(struct wls_usb_st60 *wusb)
{
	int ret = 0, sleep_time = 0;

	ret = ST60_WRITE_SUBREG(wusb, POWER_CTRL1, SLEEP_EN, 0);
	if (ret) {
		dev_err(wusb->dev, "failed to write sleep_en register\n");
		return ret;
	}

	ret = ST60_READ_REG(wusb, SLEEP_TIMER);
	if (ret) {
		dev_err(wusb->dev, "failed to read sleep timer register\n");
		return ret;
	}
	sleep_time = ret;

	ret = ST60_WRITE_SUBREG(wusb, MAIN_RESET, LINK_RESET, 1);
	if (ret < 0) {
		dev_err(wusb->dev, "failed to write link reset register\n");
		return ret;
	}

	msleep(ST60_SLEEP_TIME_TO_MS(sleep_time));

	ret = ST60_WRITE_SUBREG(wusb, POWER_CTRL1, SLEEP_EN, 1);
	if (ret) {
		dev_err(wusb->dev, "failed to write sleep_en register\n");
		return ret;
	}

	return 0;
}

static void st60_link_status_work(struct work_struct *work)
{
	struct wls_usb_st60 *wusb = container_of(to_delayed_work(work),
		struct wls_usb_st60, link_status_work);

	if (!wusb->is_set_usb_mode) {
		wusb->is_set_usb_mode = 1;

		/* link reset */
		st60_chip_link_reset(wusb);
		st60_local_device_mode(wusb);

		/* Enable interrupt */
		ST60_WRITE_REG(wusb, INT_MASK1, 0);
		ST60_WRITE_REG(wusb, INT_MASK2, 0);
		ST60_WRITE_REG(wusb, INT_MASK3, 0);
	}

	if (ST60_READ_SUBREG(wusb, RF_LINK_STATUS, LINK_STATE) == 1) {
		mutex_lock(&wusb->mutex);
		st60_wireless_usb_enable(wusb);
		mutex_unlock(&wusb->mutex);

		if (wusb->usb_role_sw) {
			usb_role_switch_set_role(wusb->usb_role_sw, USB_ROLE_DEVICE);
		}

		if (wusb->edev) {
			extcon_set_state_sync(wusb->edev, EXTCON_USB, 1);
		}

		mod_delayed_work(system_wq, &wusb->link_status_work,
			msecs_to_jiffies(30 * 1000));
	} else {
		if (wusb->usb_role_sw) {
			usb_role_switch_set_role(wusb->usb_role_sw, USB_ROLE_NONE);
		}

		if (wusb->edev) {
			extcon_set_state_sync(wusb->edev, EXTCON_USB, 0);
		}

		mutex_lock(&wusb->mutex);
		st60_wireless_usb_disable(wusb);
		mutex_unlock(&wusb->mutex);
	}
}

static const unsigned int st60_extcon_cable[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,
	EXTCON_NONE,
};

static int st60_i2c_probe(struct i2c_client *i2c)
{
	struct device_node *np = i2c->dev.of_node;
	struct wls_usb_st60 *wusb = NULL;
	int ret, irq_flags;

	if (!np)
		return -EINVAL;

	wusb = devm_kzalloc(&i2c->dev, sizeof(*wusb), GFP_KERNEL);
	if (!wusb)
		return -ENOMEM;
	i2c_set_clientdata(i2c, wusb);

	wusb->dev = &i2c->dev;
	wusb->i2c = i2c;
	wusb->irq = i2c->irq;
	mutex_init(&wusb->mutex);
	mutex_init(&wusb->remote_mutex);
	INIT_DELAYED_WORK(&wusb->link_status_work, st60_link_status_work);

	wusb->regmap = devm_regmap_init_i2c(i2c, &st60_regmap_config);
	if (IS_ERR(wusb->regmap)) {
		ret = PTR_ERR(wusb->regmap);
		dev_err(wusb->dev, "failed to allocate register map: %d\n",
				   ret);
		return ret;
	}

	if (ST60_READ_SUBREG(wusb, ID_1, MAJOR_REV) != ST60_MAJOR_REV) {
		dev_err(wusb->dev, "Did not support, id: %u\n",
			ST60_READ_SUBREG(wusb, ID_1, MAJOR_REV));
		return -EINVAL;
	}

	wusb->pinctrl = devm_pinctrl_get(wusb->dev);
	if (IS_ERR(wusb->pinctrl)) {
		ret = PTR_ERR(wusb->pinctrl);
		dev_err(wusb->dev, "Cannot find pinctrl!\n");
		return ret;
	}

	wusb->pins_enable = pinctrl_lookup_state(wusb->pinctrl, "enable");
	if (IS_ERR(wusb->pins_enable)) {
		ret = PTR_ERR(wusb->pins_enable);
		dev_err(wusb->dev, "Cannot find pinctrl enable!\n");
		return ret;
	}

	wusb->pins_disable = pinctrl_lookup_state(wusb->pinctrl, "disable");
	if (IS_ERR(wusb->pins_disable)) {
		ret = PTR_ERR(wusb->pins_disable);
		dev_err(wusb->dev, "Cannot find pinctrl disable!\n");
		return ret;
	}

	wusb->edev = devm_extcon_dev_allocate(wusb->dev, st60_extcon_cable);
	if (IS_ERR(wusb->edev)) {
		dev_err(wusb->dev, "failed to allocate memory for extcon\n");
		return PTR_ERR(wusb->edev);
	}

	ret = devm_extcon_dev_register(wusb->dev, wusb->edev);
	if (ret) {
		dev_err(wusb->dev, "failed to register extcon device\n");
		return ret;
	}

	irq_flags = IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING | IRQF_ONESHOT
		| IRQF_NO_SUSPEND;
	ret = devm_request_threaded_irq(wusb->dev, wusb->irq, NULL,
					st60_irq_handler,
					irq_flags,
					"wls_usb_st60", wusb);
	if (ret) {
		dev_err(wusb->dev,
			"failed: irq request (IRQ: %d, error :%d)\n",
			wusb->irq, ret);
		return ret;
	}

#ifdef CONFIG_DEBUG_FS
	wusb->debugfs_root = debugfs_create_dir("wls_usb_st60", NULL);
	if (!wusb->debugfs_root) {
		goto out;
	}
	debugfs_create_devm_seqfile(wusb->dev, "register", wusb->debugfs_root,
		st60_register_read);
	debugfs_create_file("address", 0444, wusb->debugfs_root,
		wusb, &st60_address_fops);
	debugfs_create_file("data", 0444, wusb->debugfs_root,
		wusb, &st60_data_fops);
	debugfs_create_file("enable", 0444, wusb->debugfs_root,
		wusb, &st60_enable_fops);

	debugfs_create_devm_seqfile(wusb->dev, "remote_register", wusb->debugfs_root,
		st60_remote_register_read);
	debugfs_create_file("remote_address", 0444, wusb->debugfs_root,
		wusb, &st60_remote_address_fops);
	debugfs_create_file("remote_data", 0444, wusb->debugfs_root,
		wusb, &st60_remote_data_fops);
#endif

	/* sw reset */
	pinctrl_select_state(wusb->pinctrl, wusb->pins_disable);
	ST60_WRITE_SUBREG(wusb, MAIN_RESET, SW_RESET, 1);

	schedule_delayed_work(&wusb->link_status_work,
		msecs_to_jiffies(LINK_STATUS_FILTER_DELAY_MS));

out:
	return 0;
}

static const struct of_device_id st60_dt_match[] = {
	{ .compatible = "st,st60a3h1", },
	{ },
};
MODULE_DEVICE_TABLE(of, st60_dt_match);

static const struct i2c_device_id st60_i2c_id[] = {
	{ "st60a3h1", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, st60_i2c_id);

static struct i2c_driver st60_i2c_driver = {
	.driver		= {
		.name	= "st60",
		.of_match_table = st60_dt_match,
	},
	.probe_new = st60_i2c_probe,
	.id_table = st60_i2c_id,
};

static int __init wls_usb_st60_initcall(void)
{
	return i2c_add_driver(&st60_i2c_driver);
}

module_init(wls_usb_st60_initcall);
MODULE_LICENSE("GPL");
MODULE_AUTHOR("Yuwen Chen<ywen.chen@foxmail.com>");
