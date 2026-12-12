/*
 * SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Core entry points the DM-32UV bring-up cannot provide yet and for which
 * OpenRTX has no generic driver stub: voice prompts (core/voicePrompts.c)
 * stay out until the audio path is brought up.  Radio, audio, codeplug and
 * settings storage use the shared stubs in platform/drivers/stubs/.
 */

#include <stdint.h>
#include <stdbool.h>
#include "core/voicePrompts.h"

void vp_init()
{
}

void vp_stop()
{
}

void vp_tick()
{
}

void vp_play()
{
}

void vp_flush()
{
}

bool vp_isPlaying()
{
    return false;
}

void vp_beep(uint16_t freq, uint16_t duration)
{
    (void)freq;
    (void)duration;
}

void vp_beepSeries(const uint16_t *beepSeries)
{
    (void)beepSeries;
}

void vp_queueInteger(const int value)
{
    (void)value;
}

void vp_queuePrompt(const uint16_t prompt)
{
    (void)prompt;
}

void vp_queueString(const char *string, enum vpFlags flags)
{
    (void)string;
    (void)flags;
}

void vp_queueStringTableEntry(const char *const *e)
{
    (void)e;
}
