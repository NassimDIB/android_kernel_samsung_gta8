// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only view of the SC2730 fuel gauge of the Samsung Galaxy Tab A8
 * (SM-X200).
 *
 * The gauge keeps its state across reboots and belongs to the vendor kernel
 * that shares the tablet, so nothing here may change it. This driver only
 * reads registers: it requests no interrupt and has no PM or shutdown
 * callback. It never enables the gauge either; if the gauge is found disabled,
 * its block is left alone.
 *
 * Unless gta8_fgu_ro.expose=0, what is read is shown to user space as two
 * power supplies, "battery" and "usb". Neither has a writable property, and
 * reading one of their properties returns the values of the last sample
 * without any register access. The capacity is worked out in RAM, see
 * gta8_fgu_soc.h. The battery temperature is not measured, as a conversion of
 * the PMIC ADC writes to its registers: a fixed value is reported.
 *
 * Two things keep it that way:
 *  - ro_read() is the only register access, and it refuses every register
 *    that is not listed in ro_regs[];
 *  - the regmap write API is poisoned right after the includes, so a write
 *    does not compile. The Makefile also checks the symbols of the object.
 */

#define pr_fmt(fmt) "gta8-fgu-ro: " fmt

#include <linux/bits.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "gta8_fgu_soc.h"

#pragma GCC poison regmap_write regmap_update_bits regmap_update_bits_base
#pragma GCC poison regmap_set_bits regmap_clear_bits regmap_assign_bits
#pragma GCC poison regmap_bulk_write regmap_raw_write regmap_multi_reg_write
#pragma GCC poison regmap_field_write regmap_write_bits
#pragma GCC poison regmap_write_async regmap_raw_write_async
#pragma GCC poison regmap_update_bits_async regmap_update_bits_check
#pragma GCC poison regmap_update_bits_check_async regmap_noinc_write
#pragma GCC poison regmap_multi_reg_write_bypassed regmap_register_patch
#pragma GCC poison regmap_field_force_write regmap_field_update_bits
#pragma GCC poison regmap_field_update_bits_base regmap_field_set_bits
#pragma GCC poison regmap_field_clear_bits regmap_field_force_update_bits
#pragma GCC poison regmap_fields_write regmap_fields_force_write
#pragma GCC poison regmap_fields_update_bits regmap_fields_update_bits_base
#pragma GCC poison regmap_fields_force_update_bits
#pragma GCC poison regcache_sync regcache_sync_region regcache_cache_only
#pragma GCC poison regcache_cache_bypass regcache_mark_dirty

/* PMIC global registers */
#define SC2730_MODULE_EN0		0x1808
#define SC2730_FGU_EN			BIT(7)
#define SC2730_CLK_EN0			0x1810
#define SC2730_FGU_RTC_EN		BIT(6)
#define SC2730_CHARGE_STATUS		0x1b9c
#define SC2730_CHG_DET_DONE		BIT(11)
#define SC2730_SDP_INT			BIT(7)
#define SC2730_DCP_INT			BIT(6)
#define SC2730_CDP_INT			BIT(5)
#define SC2730_CHGR_INT			BIT(2)

/* Fuel gauge block */
#define FGU_BASE			0xc00
#define FGU_START			(FGU_BASE + 0x00)
#define FGU_CONFIG			(FGU_BASE + 0x04)
#define FGU_ADC_CONFIG			(FGU_BASE + 0x08)
#define FGU_STATUS			(FGU_BASE + 0x0c)
#define FGU_INT_EN			(FGU_BASE + 0x10)
#define FGU_INT_CLR			(FGU_BASE + 0x14)
#define FGU_INT_RAW			(FGU_BASE + 0x18)
#define FGU_INT_STS			(FGU_BASE + 0x1c)
#define FGU_VOLTAGE			(FGU_BASE + 0x20)
#define FGU_OCV				(FGU_BASE + 0x24)
#define FGU_POCV			(FGU_BASE + 0x28)
#define FGU_CURRENT			(FGU_BASE + 0x2c)
#define FGU_CLBCNT_VALH			(FGU_BASE + 0x68)
#define FGU_CLBCNT_VALL			(FGU_BASE + 0x6c)
#define FGU_CLBCNT_QMAXL		(FGU_BASE + 0x74)
#define FGU_USER_AREA_STATUS		(FGU_BASE + 0xa8)
#define FGU_USER_AREA_STATUS1		(FGU_BASE + 0xc8)
#define FGU_VOLTAGE_BUF			(FGU_BASE + 0xd0)
#define FGU_CURRENT_BUF			(FGU_BASE + 0xf0)

#define FGU_BUF_CNT			8
#define FGU_REG_MASK			0xffffU
#define FGU_CUR_BASIC_ADC		8192
#define FGU_SAMPLE_HZ			2

#define FGU_AREA_MODE(v)		(((v) >> 12) & 0xf)
#define FGU_AREA_MODE_NORMAL		0x5
#define FGU_AREA_CAP(v)			((v) & 0xfff)
#define FGU_AREA_CAP_DEFAULT		0xfff
#define FGU_AREA_CAP_INT(v)		((v) & 0xff)
#define FGU_AREA_CAP_DEC(v)		(((v) >> 8) & 0xf)

/* Battery fitted to the tablet: node "battery2" of the vendor device tree */
#define GTA8_BAT_UAH			6799000
#define GTA8_BAT_MOHM			101

/* Not measured, see the top of this file: 25.0 degrees */
#define GTA8_BAT_TEMP_FIXED		250

#define GTA8_PERIOD_MIN_S		5U
#define GTA8_PERIOD_MAX_S		3600U
#define GTA8_PERIOD_EXPOSED_S		10U
#define GTA8_PERIOD_MUTE_S		30U
#define GTA8_LOG_S			60U

#define GTA8_MOVED_BAT			BIT(0)
#define GTA8_MOVED_USB			BIT(1)

static bool enable = true;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Read and log the fuel gauge (default 1)");

static bool expose = true;
module_param(expose, bool, 0444);
MODULE_PARM_DESC(expose,
		 "Register the battery and usb power supplies (default 1, 0 = log only)");

static unsigned int period_s;
module_param(period_s, uint, 0644);
MODULE_PARM_DESC(period_s,
		 "Seconds between two samples (default 0 = 10 when exposed, else 30)");

static unsigned int floor_pct = 5;
module_param(floor_pct, uint, 0644);
MODULE_PARM_DESC(floor_pct,
		 "Lowest capacity reported while the battery is at 3450 mV or more (default 5)");

static bool unproven;
module_param(unproven, bool, 0444);
MODULE_PARM_DESC(unproven,
		 "Also read the registers no reference driver reads (default 0)");

/* ADC counts for 1000 mV and 1000 mA; the vendor kernel derives them from eFuse */
static unsigned int vol_1000mv_adc = 690;
module_param(vol_1000mv_adc, uint, 0444);
static unsigned int cur_1000ma_adc = 1380;
module_param(cur_1000ma_adc, uint, 0444);

/*
 * Registers ro_read() accepts: @count registers from @reg, 4 apart. The
 * entries flagged @unproven are read by neither the vendor nor the mainline
 * gauge driver, so nothing shows that reading them is harmless; they are
 * skipped unless gta8_fgu_ro.unproven=1.
 */
struct ro_reg {
	u16 reg;
	u8 count;
	bool unproven;
};

static const struct ro_reg ro_regs[] = {
	{ SC2730_MODULE_EN0, 1, false },
	{ SC2730_CLK_EN0, 1, false },
	{ SC2730_CHARGE_STATUS, 1, false },
	{ FGU_START, 1, false },
	{ FGU_CONFIG, 1, true },
	{ FGU_ADC_CONFIG, 1, false },
	{ FGU_STATUS, 1, true },
	{ FGU_INT_EN, 1, false },
	{ FGU_INT_CLR, 1, false },
	{ FGU_INT_RAW, 1, false },
	{ FGU_INT_STS, 1, false },
	{ FGU_VOLTAGE, 1, false },
	{ FGU_OCV, 1, true },
	{ FGU_POCV, 1, false },
	{ FGU_CURRENT, 1, false },
	{ FGU_CLBCNT_VALH, 1, false },
	{ FGU_CLBCNT_VALL, 1, false },
	{ FGU_CLBCNT_QMAXL, 1, false },
	{ FGU_USER_AREA_STATUS, 1, false },
	{ FGU_USER_AREA_STATUS1, 1, false },
	{ FGU_VOLTAGE_BUF, FGU_BUF_CNT, false },
	{ FGU_CURRENT_BUF, FGU_BUF_CNT, false },
};

/* OCV (uV) to capacity (%) at 20 degrees, "battery2" of the vendor device tree */
static const struct {
	int ocv_uv;
	int cap;
} gta8_ocv_table[] = {
	{ 4350000, 100 },
	{ 4293000, 95 },
	{ 4236000, 90 },
	{ 4180000, 85 },
	{ 4126000, 80 },
	{ 4075000, 75 },
	{ 4027000, 70 },
	{ 3984000, 65 },
	{ 3941000, 60 },
	{ 3887000, 55 },
	{ 3854000, 50 },
	{ 3830000, 45 },
	{ 3810000, 40 },
	{ 3795000, 35 },
	{ 3781000, 30 },
	{ 3762000, 25 },
	{ 3743000, 20 },
	{ 3719000, 15 },
	{ 3691000, 10 },
	{ 3680000, 5 },
	{ 3400000, 0 },
};

/* What the power supplies report: the last sample, in their units */
struct gta8_psy_vals {
	int status;
	int level;
	int capacity;
	int online;
	int v_uv;
	int v_avg_uv;
	int i_ua;
	int i_avg_ua;
	int counter_uah;
};

struct gta8_fgu_ro {
	struct regmap *regmap;
	struct delayed_work work;
	bool running;
	bool exposed;
	s32 clbcnt0;
	/* capacity saved by the vendor kernel in USER_AREA_STATUS1, 0.1 % */
	int anchor;
	bool anchor_valid;

	struct gta8_soc soc;
	bool soc_started;
	ktime_t last_sample;
	unsigned long last_log;

	struct power_supply *bat;
	struct power_supply *usb;
	/* protects vals */
	spinlock_t lock;
	struct gta8_psy_vals vals;
};

struct fgu_sample {
	unsigned int v_adc;
	unsigned int i_adc;
	int v_mv;
	int v_avg_mv;
	int i_ma;
	int i_avg_ma;
	s32 clbcnt;
	unsigned int chg;
	int ocv_uv;
	int soc_ocv;
};

static bool ro_reg_allowed(unsigned int reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ro_regs); i++) {
		const struct ro_reg *r = &ro_regs[i];

		if (reg < r->reg || reg > r->reg + 4 * (r->count - 1))
			continue;
		if ((reg - r->reg) % 4)
			return false;
		return !r->unproven || unproven;
	}

	return false;
}

/* The one and only register access of this driver */
static int ro_read(struct gta8_fgu_ro *d, unsigned int reg, unsigned int *val)
{
	int ret;

	if (WARN_ONCE(!ro_reg_allowed(reg), "register 0x%04x is not readable\n",
		      reg))
		return -EACCES;

	ret = regmap_read(d->regmap, reg, val);
	if (ret)
		pr_err("read of 0x%04x failed: %d\n", reg, ret);

	return ret;
}

static int adc_to_mv(unsigned int adc)
{
	return DIV_ROUND_CLOSEST(adc * 1000, vol_1000mv_adc);
}

/* Positive while charging */
static int adc_to_ma(int adc)
{
	return DIV_ROUND_CLOSEST(adc * 1000, (int)cur_1000ma_adc);
}

/* Coulomb counter to uAh: the counter adds the current ADC value 2 times a second */
static s64 clbcnt_to_uah(s64 clbcnt)
{
	return div_s64(clbcnt * 10000,
		       36 * FGU_SAMPLE_HZ * (int)cur_1000ma_adc);
}

/* Capacity in 0.1 % for an open circuit voltage */
static int ocv_to_soc(int ocv_uv)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(gta8_ocv_table); i++)
		if (ocv_uv > gta8_ocv_table[i].ocv_uv)
			break;

	if (i == 0)
		return gta8_ocv_table[0].cap * 10;
	if (i == ARRAY_SIZE(gta8_ocv_table))
		return gta8_ocv_table[i - 1].cap * 10;

	return gta8_ocv_table[i].cap * 10 +
	       (gta8_ocv_table[i - 1].cap - gta8_ocv_table[i].cap) * 10 *
	       (ocv_uv - gta8_ocv_table[i].ocv_uv) /
	       (gta8_ocv_table[i - 1].ocv_uv - gta8_ocv_table[i].ocv_uv);
}

/* Print @v, a count of 1/@div units, with @digits decimals */
static const char *fmt_frac(char *buf, size_t len, s64 v, unsigned int div,
			    int digits)
{
	u64 a = v < 0 ? -v : v;
	u32 rem;

	a = div_u64_rem(a, div, &rem);
	snprintf(buf, len, "%s%llu.%0*u", v < 0 ? "-" : "", a, digits, rem);

	return buf;
}

static const char *charger_name(unsigned int chg)
{
	if (!(chg & SC2730_CHGR_INT))
		return "none";

	switch (chg & (SC2730_SDP_INT | SC2730_DCP_INT | SC2730_CDP_INT)) {
	case SC2730_SDP_INT:
		return "SDP";
	case SC2730_DCP_INT:
		return "DCP";
	case SC2730_CDP_INT:
		return "CDP";
	default:
		return "unknown";
	}
}

/* High word, low word, high word again: retry if a carry went by */
static int ro_read_clbcnt(struct gta8_fgu_ro *d, s32 *clbcnt)
{
	unsigned int h1, h2, l;
	int ret, try;

	ret = ro_read(d, FGU_CLBCNT_VALH, &h1);
	if (ret)
		return ret;

	for (try = 0; try < 3; try++) {
		ret = ro_read(d, FGU_CLBCNT_VALL, &l);
		if (ret)
			return ret;

		ret = ro_read(d, FGU_CLBCNT_VALH, &h2);
		if (ret)
			return ret;

		if ((h1 & FGU_REG_MASK) == (h2 & FGU_REG_MASK)) {
			*clbcnt = (s32)(((h2 & FGU_REG_MASK) << 16) |
					(l & FGU_REG_MASK));
			return 0;
		}

		h1 = h2;
	}

	pr_err("coulomb counter kept changing while read\n");
	return -EAGAIN;
}

static int ro_sample(struct gta8_fgu_ro *d, struct fgu_sample *s)
{
	unsigned int val;
	int ret, i, sum;

	ret = ro_read(d, FGU_VOLTAGE, &s->v_adc);
	if (ret)
		return ret;
	s->v_adc &= FGU_REG_MASK;
	s->v_mv = adc_to_mv(s->v_adc);

	for (i = 0, sum = 0; i < FGU_BUF_CNT; i++) {
		ret = ro_read(d, FGU_VOLTAGE_BUF + i * 4, &val);
		if (ret)
			return ret;
		sum += adc_to_mv(val & FGU_REG_MASK);
	}
	s->v_avg_mv = sum / FGU_BUF_CNT;

	ret = ro_read(d, FGU_CURRENT, &s->i_adc);
	if (ret)
		return ret;
	s->i_adc &= FGU_REG_MASK;
	s->i_ma = adc_to_ma((int)s->i_adc - FGU_CUR_BASIC_ADC);

	for (i = 0, sum = 0; i < FGU_BUF_CNT; i++) {
		ret = ro_read(d, FGU_CURRENT_BUF + i * 4, &val);
		if (ret)
			return ret;
		sum += adc_to_ma((int)(val & FGU_REG_MASK) -
				 FGU_CUR_BASIC_ADC);
	}
	s->i_avg_ma = sum / FGU_BUF_CNT;

	ret = ro_read_clbcnt(d, &s->clbcnt);
	if (ret)
		return ret;

	ret = ro_read(d, SC2730_CHARGE_STATUS, &s->chg);
	if (ret)
		return ret;

	s->ocv_uv = s->v_avg_mv * 1000 - s->i_avg_ma * GTA8_BAT_MOHM;
	s->soc_ocv = ocv_to_soc(s->ocv_uv);

	return 0;
}

static unsigned int gta8_fgu_ro_period(const struct gta8_fgu_ro *d)
{
	if (!period_s)
		return d->exposed ? GTA8_PERIOD_EXPOSED_S : GTA8_PERIOD_MUTE_S;

	return clamp(period_s, GTA8_PERIOD_MIN_S, GTA8_PERIOD_MAX_S);
}

static const char *status_name(enum gta8_soc_status status)
{
	switch (status) {
	case GTA8_SOC_CHARGING:
		return "Charging";
	case GTA8_SOC_NOT_CHARGING:
		return "Not charging";
	case GTA8_SOC_IS_FULL:
		return "Full";
	default:
		return "Discharging";
	}
}

static int status_to_psy(enum gta8_soc_status status)
{
	switch (status) {
	case GTA8_SOC_CHARGING:
		return POWER_SUPPLY_STATUS_CHARGING;
	case GTA8_SOC_NOT_CHARGING:
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	case GTA8_SOC_IS_FULL:
		return POWER_SUPPLY_STATUS_FULL;
	default:
		return POWER_SUPPLY_STATUS_DISCHARGING;
	}
}

static int level_to_psy(enum gta8_soc_level level)
{
	switch (level) {
	case GTA8_SOC_LEVEL_CRITICAL:
		return POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
	case GTA8_SOC_LEVEL_LOW:
		return POWER_SUPPLY_CAPACITY_LEVEL_LOW;
	case GTA8_SOC_LEVEL_FULL:
		return POWER_SUPPLY_CAPACITY_LEVEL_FULL;
	default:
		return POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
	}
}

/*
 * Feed a sample to the capacity estimate and refresh what the power supplies
 * report. Returns which of them now shows something else, or a negative
 * error if the sample is not a battery voltage.
 */
static int gta8_fgu_ro_update(struct gta8_fgu_ro *d,
			      const struct fgu_sample *s)
{
	struct gta8_soc_in in = {
		.clbcnt = s->clbcnt,
		.v_mv = s->v_mv,
		.v_avg_mv = s->v_avg_mv,
		.i_ma = s->i_ma,
		.i_avg_ma = s->i_avg_ma,
		.soc_ocv = s->soc_ocv,
		.charger = !!(s->chg & SC2730_CHGR_INT),
	};
	ktime_t now = ktime_get_boottime();
	struct gta8_psy_vals v;
	unsigned long flags;
	int moved = 0;

	if (!gta8_soc_sample_ok(&in)) {
		pr_warn_ratelimited("sample dropped: V=%d mV (avg %d) is not a battery voltage\n",
				    s->v_mv, s->v_avg_mv);
		return -ERANGE;
	}

	if (d->soc_started)
		in.dt_s = div_s64(ktime_ms_delta(now, d->last_sample), 1000);
	d->soc_started = true;
	d->last_sample = now;

	gta8_soc_step(&d->soc, &in, floor_pct);

	v.status = status_to_psy(d->soc.status);
	v.level = level_to_psy(d->soc.level);
	v.capacity = d->soc.pct;
	v.online = in.charger;
	v.v_uv = s->v_mv * 1000;
	v.v_avg_uv = s->v_avg_mv * 1000;
	v.i_ua = s->i_ma * 1000;
	v.i_avg_ua = s->i_avg_ma * 1000;
	v.counter_uah = div_s64((s64)d->soc.est * GTA8_BAT_UAH, GTA8_SOC_FULL);

	spin_lock_irqsave(&d->lock, flags);
	if (v.status != d->vals.status || v.level != d->vals.level ||
	    v.capacity != d->vals.capacity)
		moved |= GTA8_MOVED_BAT;
	if (v.online != d->vals.online)
		moved |= GTA8_MOVED_USB;
	d->vals = v;
	spin_unlock_irqrestore(&d->lock, flags);

	return moved;
}

static void gta8_fgu_ro_log(struct gta8_fgu_ro *d, const struct fgu_sample *s)
{
	char est[24], soc_ocv[24];

	pr_info("V=%d mV (avg %d) I=%+d mA (avg %+d) cnt=%d soc=%d %% (est %s %%, ocv %s %%) status=%s chg=%s\n",
		s->v_mv, s->v_avg_mv, s->i_ma, s->i_avg_ma, s->clbcnt,
		d->soc.pct, fmt_frac(est, sizeof(est), d->soc.est, 1000, 3),
		fmt_frac(soc_ocv, sizeof(soc_ocv), s->soc_ocv, 10, 1),
		status_name(d->soc.status), charger_name(s->chg));
	d->last_log = jiffies;
}

static void gta8_fgu_ro_work(struct work_struct *work)
{
	struct gta8_fgu_ro *d = container_of(to_delayed_work(work),
					     struct gta8_fgu_ro, work);
	struct fgu_sample s;
	int moved;

	if (!ro_sample(d, &s)) {
		moved = gta8_fgu_ro_update(d, &s);

		/* Every sample when mute, else once a minute or on a change */
		if (moved >= 0 &&
		    (!d->exposed || moved ||
		     time_after_eq(jiffies, d->last_log + GTA8_LOG_S * HZ)))
			gta8_fgu_ro_log(d, &s);

		if (moved > 0 && d->exposed) {
			if (moved & GTA8_MOVED_USB)
				power_supply_changed(d->usb);
			power_supply_changed(d->bat);
		}
	}

	if (d->running)
		queue_delayed_work(system_freezable_wq, &d->work,
				   gta8_fgu_ro_period(d) * HZ);
}

static const enum power_supply_property gta8_bat_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_AVG,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_TEMP,
};

static const enum power_supply_property gta8_usb_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
};

/* Both power supplies only hand out the last sample: no register is read */
static int gta8_psy_get_property(struct power_supply *psy,
				 enum power_supply_property psp,
				 union power_supply_propval *val)
{
	struct gta8_fgu_ro *d = power_supply_get_drvdata(psy);
	struct gta8_psy_vals v;
	unsigned long flags;

	spin_lock_irqsave(&d->lock, flags);
	v = d->vals;
	spin_unlock_irqrestore(&d->lock, flags);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = v.status;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = v.capacity;
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		val->intval = v.level;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = v.v_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_AVG:
		val->intval = v.v_avg_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = v.i_ua;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		val->intval = v.i_avg_ua;
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		val->intval = v.counter_uah;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		val->intval = GTA8_BAT_UAH;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = GTA8_BAT_TEMP_FIXED;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = v.online;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

/* No set_property and no property_is_writeable: nothing can be written */
static const struct power_supply_desc gta8_bat_desc = {
	.name = "battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = gta8_bat_props,
	.num_properties = ARRAY_SIZE(gta8_bat_props),
	.get_property = gta8_psy_get_property,
	.no_thermal = true,
};

static const struct power_supply_desc gta8_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = gta8_usb_props,
	.num_properties = ARRAY_SIZE(gta8_usb_props),
	.get_property = gta8_psy_get_property,
	.no_thermal = true,
};

static int gta8_fgu_ro_expose(struct platform_device *pdev,
			      struct gta8_fgu_ro *d)
{
	struct power_supply_config cfg = {
		.drv_data = d,
		.no_wakeup_source = true,
	};

	d->bat = devm_power_supply_register(&pdev->dev, &gta8_bat_desc, &cfg);
	if (IS_ERR(d->bat))
		return PTR_ERR(d->bat);

	d->usb = devm_power_supply_register(&pdev->dev, &gta8_usb_desc, &cfg);
	if (IS_ERR(d->usb))
		return PTR_ERR(d->usb);

	pr_info("temperature not measured: battery TEMP is a fixed %d.%d C and HEALTH a fixed Good\n",
		GTA8_BAT_TEMP_FIXED / 10, GTA8_BAT_TEMP_FIXED % 10);
	pr_info("power supplies battery and usb registered, read-only, floor %u %%\n",
		min(floor_pct, GTA8_SOC_FLOOR_MAX_PCT));

	return 0;
}

static void gta8_fgu_ro_log_area(const char *name, unsigned int reg,
				 unsigned int val)
{
	pr_info("%s[0x%04x]=0x%04x mode=0x%x cap=%u.%u %%\n", name, reg, val,
		FGU_AREA_MODE(val), FGU_AREA_CAP_INT(val),
		FGU_AREA_CAP_DEC(val));
}

/* One-off report; returns an error if the gauge could not be read */
static int gta8_fgu_ro_report(struct gta8_fgu_ro *d)
{
	static const unsigned int head[] = {
		FGU_START, FGU_CONFIG, FGU_ADC_CONFIG, FGU_STATUS,
		FGU_INT_EN, FGU_INT_CLR, FGU_INT_RAW, FGU_INT_STS,
	};
	char line[128], b1[24], b2[24], b3[24];
	unsigned int val, area, area1, pocv, qmaxl;
	struct fgu_sample s;
	int ret, i, n, oci_ma, pocv_mv, boot_ocv_uv;
	s64 cnt_full;

	for (i = 0, n = 0; i < ARRAY_SIZE(head); i++) {
		if (!ro_reg_allowed(head[i])) {
			n += scnprintf(line + n, sizeof(line) - n,
				       " %03x=skip", head[i]);
			continue;
		}

		ret = ro_read(d, head[i], &val);
		if (ret)
			return ret;
		n += scnprintf(line + n, sizeof(line) - n, " %03x=%04x",
			       head[i], val & FGU_REG_MASK);
	}
	pr_info("raw%s\n", line);

	if (ro_reg_allowed(FGU_OCV)) {
		ret = ro_read(d, FGU_OCV, &val);
		if (ret)
			return ret;
		val &= FGU_REG_MASK;
		pr_info("ocv register adc=%u -> %d mV\n", val, adc_to_mv(val));
	} else {
		pr_info("ocv register 0x%04x skipped (gta8_fgu_ro.unproven=0)\n",
			FGU_OCV);
	}

	ret = ro_sample(d, &s);
	if (ret)
		return ret;

	pr_info("vbat now=%d mV (adc %u) avg=%d mV\n", s.v_mv, s.v_adc,
		s.v_avg_mv);
	pr_info("ibat now=%+d mA (adc %u) avg=%+d mA, positive = charging\n",
		s.i_ma, s.i_adc, s.i_avg_ma);
	pr_info("ocv estimate=%d uV (avg V - avg I x %d mOhm) -> %s %%\n",
		s.ocv_uv, GTA8_BAT_MOHM,
		fmt_frac(b1, sizeof(b1), s.soc_ocv, 10, 1));

	ret = ro_read(d, FGU_POCV, &pocv);
	if (ret)
		return ret;
	ret = ro_read(d, FGU_CLBCNT_QMAXL, &qmaxl);
	if (ret)
		return ret;
	pocv &= FGU_REG_MASK;
	qmaxl &= FGU_REG_MASK;
	pocv_mv = adc_to_mv(pocv);
	oci_ma = adc_to_ma((int)(qmaxl << 1) - FGU_CUR_BASIC_ADC);
	boot_ocv_uv = pocv_mv * 1000 - oci_ma * GTA8_BAT_MOHM;
	pr_info("pocv adc=%u -> %d mV, qmaxl=0x%04x -> %+d mA, power-on ocv=%d uV -> %s %%\n",
		pocv, pocv_mv, qmaxl, oci_ma, boot_ocv_uv,
		fmt_frac(b1, sizeof(b1), ocv_to_soc(boot_ocv_uv), 10, 1));

	pr_info("clbcnt=0x%08x (%d) -> %s mAh\n", (u32)s.clbcnt, s.clbcnt,
		fmt_frac(b1, sizeof(b1), clbcnt_to_uah(s.clbcnt), 1000, 3));

	ret = ro_read(d, FGU_USER_AREA_STATUS, &area);
	if (ret)
		return ret;
	ret = ro_read(d, FGU_USER_AREA_STATUS1, &area1);
	if (ret)
		return ret;
	area &= FGU_REG_MASK;
	area1 &= FGU_REG_MASK;
	gta8_fgu_ro_log_area("user_area_status", FGU_USER_AREA_STATUS, area);
	gta8_fgu_ro_log_area("user_area_status1", FGU_USER_AREA_STATUS1,
			     area1);

	pr_info("charge_status[0x%04x]=0x%04x charger=%s type=%s detection=%s\n",
		SC2730_CHARGE_STATUS, s.chg,
		s.chg & SC2730_CHGR_INT ? "present" : "absent",
		charger_name(s.chg),
		s.chg & SC2730_CHG_DET_DONE ? "done" : "not done");

	/* Coulomb counter steps for the whole battery: 9936 a mAh */
	cnt_full = div_s64((s64)36 * FGU_SAMPLE_HZ * cur_1000ma_adc *
			   (GTA8_BAT_UAH / 1000), 10);

	/*
	 * The vendor kernel marks USER_AREA_STATUS with a boot mode and leaves
	 * 0xfff in a capacity it never saved: no anchor then.
	 */
	d->clbcnt0 = s.clbcnt;
	d->anchor = FGU_AREA_CAP_INT(area1) * 10 + FGU_AREA_CAP_DEC(area1);
	d->anchor_valid = FGU_AREA_MODE(area) == FGU_AREA_MODE_NORMAL &&
			  FGU_AREA_CAP(area) != FGU_AREA_CAP_DEFAULT &&
			  FGU_AREA_CAP(area1) != FGU_AREA_CAP_DEFAULT &&
			  FGU_AREA_CAP_INT(area1) <= 100 &&
			  FGU_AREA_CAP_DEC(area1) <= 9;

	fmt_frac(b3, sizeof(b3), div64_s64((s64)s.clbcnt * 1000, cnt_full),
		 10, 1);
	if (d->anchor_valid)
		pr_info("soc: anchor (status1)=%s %%, ocv table=%s %%, counter alone=%s %%, battery %d uAh %d mOhm\n",
			fmt_frac(b1, sizeof(b1), d->anchor, 10, 1),
			fmt_frac(b2, sizeof(b2), s.soc_ocv, 10, 1), b3,
			GTA8_BAT_UAH, GTA8_BAT_MOHM);
	else
		pr_info("soc: no valid anchor in the user area, starting from the ocv table=%s %%, counter alone=%s %%, battery %d uAh %d mOhm\n",
			fmt_frac(b2, sizeof(b2), s.soc_ocv, 10, 1), b3,
			GTA8_BAT_UAH, GTA8_BAT_MOHM);

	gta8_soc_init(&d->soc, d->anchor_valid, d->anchor, s.soc_ocv, s.clbcnt,
		      cnt_full);
	ret = gta8_fgu_ro_update(d, &s);
	if (ret < 0)
		return ret;

	gta8_fgu_ro_log(d, &s);

	return 0;
}

static int gta8_fgu_ro_probe(struct platform_device *pdev)
{
	struct gta8_fgu_ro *d;
	unsigned int module_en, clk_en;
	int ret;

	/* Only for the node written for it, never for a bare MFD cell */
	if (!pdev->dev.of_node)
		return -ENODEV;

	if (!enable) {
		pr_info("disabled by gta8_fgu_ro.enable=0, nothing read\n");
		return -ENODEV;
	}

	if (!vol_1000mv_adc || !cur_1000ma_adc) {
		pr_err("ADC scales must not be 0\n");
		return -EINVAL;
	}

	d = devm_kzalloc(&pdev->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!d->regmap) {
		pr_err("no PMIC regmap\n");
		return -ENODEV;
	}

	INIT_DELAYED_WORK(&d->work, gta8_fgu_ro_work);
	spin_lock_init(&d->lock);
	platform_set_drvdata(pdev, d);

	ret = ro_read(d, SC2730_MODULE_EN0, &module_en);
	if (ret)
		return ret;
	ret = ro_read(d, SC2730_CLK_EN0, &clk_en);
	if (ret)
		return ret;

	pr_info("module_en0[0x%04x]=0x%04x fgu_en=%d, clk_en0[0x%04x]=0x%04x fgu_rtc_en=%d\n",
		SC2730_MODULE_EN0, module_en, !!(module_en & SC2730_FGU_EN),
		SC2730_CLK_EN0, clk_en, !!(clk_en & SC2730_FGU_RTC_EN));

	if (!(module_en & SC2730_FGU_EN) || !(clk_en & SC2730_FGU_RTC_EN)) {
		pr_warn("fuel gauge is not enabled: block 0x%03x left unread, nothing is enabled here\n",
			FGU_BASE);
		return 0;
	}

	ret = gta8_fgu_ro_report(d);
	if (ret) {
		pr_err("report failed: %d, nothing exposed, periodic log not started\n",
		       ret);
		return 0;
	}

	if (expose) {
		ret = gta8_fgu_ro_expose(pdev, d);
		if (ret) {
			pr_err("power supply registration failed: %d\n", ret);
			return ret;
		}
		d->exposed = true;
	} else {
		pr_info("gta8_fgu_ro.expose=0: no power supply registered\n");
	}

	d->running = true;
	queue_delayed_work(system_freezable_wq, &d->work,
			   gta8_fgu_ro_period(d) * HZ);

	return 0;
}

static void gta8_fgu_ro_remove(struct platform_device *pdev)
{
	struct gta8_fgu_ro *d = platform_get_drvdata(pdev);

	d->running = false;
	cancel_delayed_work_sync(&d->work);
}

static const struct of_device_id gta8_fgu_ro_of_match[] = {
	{ .compatible = "gta8,sc2730-fgu-ro" },
	{ }
};
MODULE_DEVICE_TABLE(of, gta8_fgu_ro_of_match);

static struct platform_driver gta8_fgu_ro_driver = {
	.probe = gta8_fgu_ro_probe,
	.remove = gta8_fgu_ro_remove,
	.driver = {
		.name = "gta8-fgu-ro",
		.of_match_table = gta8_fgu_ro_of_match,
	},
};
module_platform_driver(gta8_fgu_ro_driver);

MODULE_DESCRIPTION("Galaxy Tab A8 read-only SC2730 fuel gauge");
MODULE_LICENSE("GPL");
