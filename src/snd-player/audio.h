/*************************************************************************
Title:    I2S Audio Functions (Polyphonic Mixer)
Authors:  Michael Petersen <railfan@drgw.net>
File:     audio.h
License:  GNU General Public License v3

LICENSE:
    Copyright (C) 2025 Michael Petersen

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 2 of the License, or
    any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

*************************************************************************/

#pragma once

#include "sound.h"

#define VOL_STEP_MAX          30
#define VOL_STEP_NOM          20

#define AUDIO_MAX_CHANNELS    5
#define AUDIO_CHANNEL_AMBIENT 4
#define AUDIO_SAMPLE_RATE     SOUND_OUTPUT_SAMPLE_RATE

// Per-channel playback control (channels 0..3 = event1..event4, 4 = ambient)
bool audioChannelQueue(uint8_t ch, Sound *sound, bool seamlessPlay);
void audioChannelQueueOverwrite(uint8_t ch, Sound *sound, bool seamlessPlay);
void audioChannelClearQueue(uint8_t ch);
bool audioChannelHasQueued(uint8_t ch);
void audioChannelStop(uint8_t ch);
bool audioChannelIsPlaying(uint8_t ch);

// Per-channel fade/mute and relative mix level (0..100%)
void audioChannelMute(uint8_t ch);
void audioChannelUnmute(uint8_t ch);
void audioChannelSetGainFull(uint8_t ch);
void audioChannelSetMutedImmediate(uint8_t ch);
bool audioChannelIsMuted(uint8_t ch);
void audioChannelSetLevel(uint8_t ch, uint8_t percent);
uint8_t audioChannelGetLevel(uint8_t ch);

// Global playback & master volume control
void audioStopAll(void);
bool audioIsPlaying(void);

void audioSetVolumeStep(uint8_t);
void audioSetVolumeUpCoef(uint8_t);
uint8_t audioGetVolumeUpCoef(void);
void audioSetVolumeDownCoef(uint8_t);
uint8_t audioGetVolumeDownCoef(void);

void audioProcessVolume(void);

void audioInit(void);
void audioTerminate(void);
