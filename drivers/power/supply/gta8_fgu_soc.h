/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * State of charge of the Galaxy Tab A8 battery, worked out in RAM from what
 * the read-only gauge driver samples. Nothing here touches a register: these
 * are plain integer functions, so that they can also be built and exercised
 * in user space.
 *
 * The capacity is counted in 0.001 % ("m%").
 */
#ifndef GTA8_FGU_SOC_H
#define GTA8_FGU_SOC_H

#ifdef __KERNEL__
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>
#endif

#define GTA8_SOC_FULL			100000

/* Counter-based and OCV-based capacities may differ by this much... */
#define GTA8_SOC_PULL_START		15000
/* ...and once the estimate is being pulled, it is pulled down to this gap */
#define GTA8_SOC_PULL_STOP		10000
/* Pull by 1 % a minute at most, whatever the time between two samples */
#define GTA8_SOC_SLEW_PER_S		17
#define GTA8_SOC_SLEW_MAX_S		60U

/* Below this current the battery voltage is close to its open circuit one */
#define GTA8_SOC_QUIET_MA		150
#define GTA8_SOC_QUIET_SAMPLES		3U

/* "No current" for the full detection and the status */
#define GTA8_SOC_ZERO_MA		100
#define GTA8_SOC_CHARGING_MA		50
#define GTA8_SOC_FULL_MV		4280
#define GTA8_SOC_FULL_SAMPLES		3U
#define GTA8_SOC_FULL_PCT		99

/* Never less than the floor above the first, 0 % only below the second */
#define GTA8_SOC_FLOOR_MV		3450
#define GTA8_SOC_EMPTY_MV		3300
#define GTA8_SOC_EMPTY_SAMPLES		3U
#define GTA8_SOC_FLOOR_MAX_PCT		20U

/* A reading outside of this range is not a battery voltage */
#define GTA8_SOC_MIN_MV			2000
#define GTA8_SOC_MAX_MV			4700

/* The displayed percent moves once the estimate is this far from it */
#define GTA8_SOC_UI_HYST		600

#define GTA8_SOC_LOW_PCT		15

enum gta8_soc_status {
	GTA8_SOC_DISCHARGING,
	GTA8_SOC_CHARGING,
	GTA8_SOC_NOT_CHARGING,
	GTA8_SOC_IS_FULL,
};

enum gta8_soc_level {
	GTA8_SOC_LEVEL_CRITICAL,
	GTA8_SOC_LEVEL_LOW,
	GTA8_SOC_LEVEL_NORMAL,
	GTA8_SOC_LEVEL_FULL,
};

struct gta8_soc_in {
	s32 clbcnt;
	int v_mv;
	int v_avg_mv;
	/* positive while charging */
	int i_ma;
	int i_avg_ma;
	/* capacity of the OCV table for this sample, 0.1 % */
	int soc_ocv;
	bool charger;
	/* seconds since the previous sample */
	unsigned int dt_s;
};

struct gta8_soc {
	/* coulomb counter steps for 100 % */
	s64 cnt_full;
	/* estimate = base + what the counter moved by since cnt_ref */
	s32 cnt_ref;
	int base;
	bool from_ocv;

	unsigned int quiet;
	unsigned int full_cnt;
	unsigned int low_cnt;
	bool pulling;
	bool empty;
	bool ui_set;

	/* results of the last step */
	int est;
	int ui;
	int pct;
	enum gta8_soc_status status;
	enum gta8_soc_level level;
};

static inline bool gta8_soc_sample_ok(const struct gta8_soc_in *in)
{
	return in->v_mv >= GTA8_SOC_MIN_MV && in->v_mv <= GTA8_SOC_MAX_MV &&
	       in->v_avg_mv >= GTA8_SOC_MIN_MV &&
	       in->v_avg_mv <= GTA8_SOC_MAX_MV;
}

/*
 * @anchor is the capacity the vendor kernel saved, in 0.1 %, and @clbcnt the
 * coulomb counter read at the same time. Without a valid anchor the estimate
 * starts from the OCV table instead. @cnt_full is the number of counter steps
 * for the whole battery: 9936 a mAh times 6799 mAh here.
 */
static inline void gta8_soc_init(struct gta8_soc *s, bool anchor_valid,
				 int anchor, int soc_ocv, s32 clbcnt,
				 s64 cnt_full)
{
	*s = (struct gta8_soc){ 0 };
	s->cnt_full = cnt_full;
	s->cnt_ref = clbcnt;
	s->from_ocv = !anchor_valid;
	s->base = clamp((anchor_valid ? anchor : soc_ocv) * 100, 0,
			GTA8_SOC_FULL);
	s->est = s->base;
}

static inline int gta8_soc_abs(int v)
{
	return v < 0 ? -v : v;
}

/* Move the estimate by @adj and keep it between 0 and 100 % */
static inline void gta8_soc_shift(struct gta8_soc *s, int adj)
{
	int est = s->est + adj;

	est = clamp(est, 0, GTA8_SOC_FULL);
	s->base += est - s->est;
	s->est = est;
}

/*
 * One sample. The caller must have checked it with gta8_soc_sample_ok().
 * @floor_pct is the percent never undercut while the battery voltage is sane.
 */
static inline void gta8_soc_step(struct gta8_soc *s,
				 const struct gta8_soc_in *in,
				 unsigned int floor_pct)
{
	int max_step = min(in->dt_s, GTA8_SOC_SLEW_MAX_S) *
		       GTA8_SOC_SLEW_PER_S;
	int i_abs = max(gta8_soc_abs(in->i_ma), gta8_soc_abs(in->i_avg_ma));
	int floor = min(floor_pct, GTA8_SOC_FLOOR_MAX_PCT);
	int err, pct;

	/* Whatever the counter says beyond 0 or 100 % is dropped for good */
	s->est = s->base +
		 (int)div64_s64(((s64)in->clbcnt - s->cnt_ref) * GTA8_SOC_FULL,
				s->cnt_full);
	gta8_soc_shift(s, 0);

	if (i_abs < GTA8_SOC_QUIET_MA) {
		if (s->quiet < GTA8_SOC_QUIET_SAMPLES)
			s->quiet++;
	} else {
		s->quiet = 0;
	}

	if (in->charger && i_abs < GTA8_SOC_ZERO_MA &&
	    in->v_avg_mv >= GTA8_SOC_FULL_MV) {
		if (s->full_cnt < GTA8_SOC_FULL_SAMPLES)
			s->full_cnt++;
	} else {
		s->full_cnt = 0;
	}

	if (in->v_mv < GTA8_SOC_EMPTY_MV && in->v_avg_mv < GTA8_SOC_EMPTY_MV) {
		if (s->low_cnt < GTA8_SOC_EMPTY_SAMPLES)
			s->low_cnt++;
	} else {
		s->low_cnt = 0;
	}

	if (s->full_cnt >= GTA8_SOC_FULL_SAMPLES) {
		/*
		 * Charger in, no current and a full battery voltage: the
		 * charge is over. The OCV table reads about 97 % there, so it
		 * is not asked.
		 */
		s->pulling = false;
		gta8_soc_shift(s, min(max_step, GTA8_SOC_FULL - s->est));
	} else if (s->quiet >= GTA8_SOC_QUIET_SAMPLES) {
		err = in->soc_ocv * 100 - s->est;

		if (gta8_soc_abs(err) > GTA8_SOC_PULL_START)
			s->pulling = true;
		else if (gta8_soc_abs(err) <= GTA8_SOC_PULL_STOP)
			s->pulling = false;

		if (s->pulling) {
			if (err > 0)
				gta8_soc_shift(s, min(max_step,
						      err - GTA8_SOC_PULL_STOP));
			else
				gta8_soc_shift(s, -min(max_step,
						       -err - GTA8_SOC_PULL_STOP));
		}
	}

	if (s->low_cnt >= GTA8_SOC_EMPTY_SAMPLES) {
		s->empty = true;
		gta8_soc_shift(s, -s->est);
	} else if (in->v_avg_mv >= GTA8_SOC_FLOOR_MV) {
		s->empty = false;
	}

	if (!s->ui_set) {
		s->ui = DIV_ROUND_CLOSEST(s->est, 1000);
		s->ui_set = true;
	}
	while (s->est > s->ui * 1000 + GTA8_SOC_UI_HYST)
		s->ui++;
	while (s->est < s->ui * 1000 - GTA8_SOC_UI_HYST)
		s->ui--;

	pct = s->ui;
	if (s->empty) {
		pct = 0;
	} else {
		if (pct < 1)
			pct = 1;
		if (in->v_avg_mv >= GTA8_SOC_FLOOR_MV && pct < floor)
			pct = floor;
	}
	s->pct = pct;

	if (!in->charger)
		s->status = GTA8_SOC_DISCHARGING;
	else if (in->i_avg_ma > GTA8_SOC_CHARGING_MA)
		s->status = GTA8_SOC_CHARGING;
	else if (pct >= GTA8_SOC_FULL_PCT &&
		 gta8_soc_abs(in->i_avg_ma) < GTA8_SOC_ZERO_MA)
		s->status = GTA8_SOC_IS_FULL;
	else
		s->status = GTA8_SOC_NOT_CHARGING;

	if (pct == 0)
		s->level = s->status == GTA8_SOC_CHARGING ?
			   GTA8_SOC_LEVEL_LOW : GTA8_SOC_LEVEL_CRITICAL;
	else if (s->status == GTA8_SOC_IS_FULL)
		s->level = GTA8_SOC_LEVEL_FULL;
	else if (pct <= GTA8_SOC_LOW_PCT)
		s->level = GTA8_SOC_LEVEL_LOW;
	else
		s->level = GTA8_SOC_LEVEL_NORMAL;
}

#endif /* GTA8_FGU_SOC_H */
