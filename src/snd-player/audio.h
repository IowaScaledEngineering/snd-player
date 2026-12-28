/*************************************************************************
Title:    I2S Audio Functions (Polyphonic Mixer)
Authors:  Michael Petersen <railfan@drgw.net>
          Nathan D. Holmes <maverick@drgw.net>
File:     audio.h
License:  GNU General Public License v3 (with Helix MP3 linking exception)

LICENSE:
    Copyright (C) 2025-2026 Michael Petersen, Nathan D. Holmes

    This program is free software; you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation; either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    Additional permission under GNU GPL version 3 section 7:
    If you modify this Program, or any covered work, by linking or
    combining it with the RealNetworks Helix DNA fixed-point MP3 decoder
    (libhelix-mp3, including as packaged via chmorgan/esp-libhelix-mp3 in
    Arduino-ESP32) (or a modified version of that library), containing
    parts covered by the terms of the RealNetworks Public Source License
    Version 1.0 (RPSL 1.0) or RealNetworks Community Source License
    Version 1.0 (RCSL 1.0), the licensors of this Program grant you
    additional permission to convey the resulting work. Corresponding
    Source for a non-source form of such a combination shall include the
    source code for the parts of libhelix-mp3 used as well as that of the
    covered work. See THIRD_PARTY_LICENSES.md for full attributions.

*************************************************************************/

#pragma once

#include "sound.h"

#define VOL_STEP_MAX          30
#define VOL_STEP_NOM          20

#define AUDIO_MAX_CHANNELS    5
#define AUDIO_CHANNEL_AMBIENT 4
#define AUDIO_SAMPLE_RATE     SOUND_OUTPUT_SAMPLE_RATE

// Per-channel playback control (channels 0..3 = event1..event4, 4 = ambient)
bool audioChannelQueue(uint8_t ch, Sound *sound);
void audioChannelQueueOverwrite(uint8_t ch, Sound *sound);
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
