// SPDX-License-Identifier: GPL-2.0-only
/*
 * Smart-PA hooks of the vendor sound card that have no hardware behind
 * them on this board.
 */
#include <linux/platform_device.h>
#include <sound/soc.h>

/*
 * SIA81xx / SIPA smart-PA hooks: that external amplifier family is not
 * fitted on this board (the RG Rotate uses a GPIO-controlled aw87xxx),
 * so the vendor card's optional aux hooks collapse to no-ops.
 */
int sipa_audio_power_scene_set(int on)
{
	return 0;
}

int soc_aux_init_only_sia81xx(struct platform_device *pdev,
			      struct snd_soc_card *card)
{
	return 0;
}
