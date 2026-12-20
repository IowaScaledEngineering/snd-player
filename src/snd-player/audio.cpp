/*************************************************************************
Title:    I2S Audio Functions (Polyphonic Mixer with Lookahead Limiter)
Authors:  Michael Petersen <railfan@drgw.net>
File:     audio.cpp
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

#include <FS.h>
#include "driver/i2s_std.h"
#include "driver/gpio.h"

#include "io.h"
#include "sound.h"
#include "audio.h"

// Frames per I2S DMA buffer and number of DMA descriptors
// Total DMA cushion = 256 * 12 = 3072 frames (~69.6 ms @ 44.1 kHz, 12288 bytes)
#define I2S_NFRAMES          256
#define I2S_NBUFFERS          12

// Frames mixed and written per I2S transfer (must be power of 2: 128 = 1 << 7, ~2.9 ms @ 44.1 kHz)
#define MIX_BLOCK_FRAMES     128
#define MIX_BLOCK_SHIFT        7

// Per-channel gain scale (matches volumeLevels[VOL_STEP_NOM] so fade coefs feel identical)
#define CHANNEL_GAIN_MAX   10000

// Lookahead linear limiter constants (Q15 gain: 32768 = 1.0x unity)
#define LIMITER_GAIN_UNITY 32768
#define LIMITER_CEILING    30720  // 93.75% full scale (-0.56 dBFS safety margin for DAC/amp)
#define LIMITER_RELEASE      256  // Q15 gain recovery per 2.9 ms block (~185 ms from 0.5x to 1.0x)

// Seamless loop/transition micro-crossfade length (power of 2: 256 samples = ~5.8 ms @ 44.1 kHz)
#define XFADE_SAMPLES        256
#define XFADE_MASK           (XFADE_SAMPLES - 1)

static i2s_chan_handle_t i2s_tx_handle;

typedef enum
{
	PLAYER_IDLE,
	PLAYER_START,
	PLAYER_PLAY,
	PLAYER_FLUSH,
	PLAYER_RESET,
} PlayerState;

struct AudioChannel
{
	// Owned exclusively by audioPump while open
	Sound *activeSound;
	bool activeSeamless;

	// Shared between main loop and audioPump (protected by mixerMux)
	Sound *queuedSound;
	bool queuedSeamless;
	bool hasQueued;
	bool stopRequested;
	bool isPlaying;

	// Per-channel fade/mute state (updated every 10ms by audioProcessVolume)
	volatile bool unmute;
	volatile uint16_t gain;       // 0..CHANNEL_GAIN_MAX (10000)
	volatile uint8_t levelPct;    // Optional static mix level 0..100%
};

static AudioChannel channels[AUDIO_MAX_CHANNELS];

// Ambient-only tail capture + crossfade buffer (owned exclusively by audioPump)
// Event channels (especially BME) are authored for phase-exact sample-accurate joins and must NOT be crossfaded
static int16_t ambTailRing[XFADE_SAMPLES];
static uint16_t ambTailPos = 0;
static uint16_t ambTailCount = 0;
static int16_t ambXfadeBuf[XFADE_SAMPLES];
static uint16_t ambXfadePos = 0;
static uint16_t ambXfadeLen = 0;
static portMUX_TYPE mixerMux = portMUX_INITIALIZER_UNLOCKED;

static volatile PlayerState playerState = PLAYER_IDLE;
static volatile bool killPlayer = false;

static uint8_t audioVolumeStep = VOL_STEP_NOM;
static volatile uint16_t masterVolume = 0;
static uint8_t audioVolumeUpCoef = 10;
static uint8_t audioVolumeDownCoef = 8;

static const uint16_t volumeLevels[] = {
		0,      // 0
		100,
		200,
		300,
		400,
		500,
		600,
		700,
		800,
		900,
		1000,   // 10
		1900,
		2800,
		3700,
		4600,
		5500,
		6400,
		7300,
		8200,
		9100,
		10000,  // 20
		11000,
		12000,
		13000,
		14000,
		15000,
		16000,
		17000,
		18000,
		19000,
		20000,  // 30
};

static uint32_t dmaBufferSize = 0;
static TaskHandle_t audioPumpHandle = NULL;

// Static block buffers in internal SRAM (avoids task stack bloat & PSRAM latency)
static int32_t mixBufA[MIX_BLOCK_FRAMES];
static int32_t mixBufB[MIX_BLOCK_FRAMES];
static uint32_t mixOutBuf[MIX_BLOCK_FRAMES];


static inline uint16_t rampToward(uint16_t current, uint16_t target, uint8_t upCoef, uint8_t downCoef)
{
	if(current < target)
	{
		uint16_t delta = target - current;
		if(delta < upCoef)
			delta = upCoef;
		uint16_t step = delta / upCoef;
		return (current + step > target) ? target : (current + step);
	}
	else if(current > target)
	{
		uint16_t delta = current - target;
		if(delta < downCoef)
			delta = downCoef;
		uint16_t step = delta / downCoef;
		return (step >= current - target) ? target : (current - step);
	}
	return current;
}


static inline int32_t computeTargetGain(int32_t peak)
{
	if(peak <= LIMITER_CEILING)
		return LIMITER_GAIN_UNITY;
	int32_t g = (int32_t)(((int64_t)LIMITER_CEILING << 15) / peak);
	return (g < 1) ? 1 : g;
}


// Zero-overshoot 1-block (2.9 ms) lookahead linear limiter:
// Keeps single sounds at full 1.0x gain while smoothly reducing linear gain before
// overlapping peaks arrive, preventing both clipping and waveshaper intermodulation.
static void renderLimitedBlock(const int32_t *inBuf, int32_t inPeak, int32_t nextPeak, int32_t *limiterGainState)
{
	int32_t curGain = *limiterGainState;
	int32_t inTarget = computeTargetGain(inPeak);
	int32_t nextTarget = computeTargetGain(nextPeak);

	if(curGain > inTarget)
		curGain = inTarget;

	int32_t desiredEnd = (inTarget < nextTarget) ? inTarget : nextTarget;

	int32_t endGain;
	if(desiredEnd < curGain)
	{
		// Smooth linear attack across all 128 frames to reach desiredEnd before nextBuf starts
		endGain = desiredEnd;
	}
	else
	{
		// Smooth linear release
		endGain = curGain + LIMITER_RELEASE;
		if(endGain > desiredEnd)
			endGain = desiredEnd;
	}

	// Q22 fixed-point per-sample interpolation (MIX_BLOCK_FRAMES == 1 << MIX_BLOCK_SHIFT)
	int32_t gainQ22 = curGain << MIX_BLOCK_SHIFT;
	int32_t stepQ22 = endGain - curGain;

	for(uint32_t f = 0; f < MIX_BLOCK_FRAMES; f++)
	{
		int32_t gQ15 = gainQ22 >> MIX_BLOCK_SHIFT;
		int32_t val;
		if(LIMITER_GAIN_UNITY == gQ15)
		{
			val = inBuf[f];
		}
		else
		{
			val = (int32_t)(((int64_t)inBuf[f] * (int64_t)gQ15) >> 15);
		}
		if(val > 32767)
			val = 32767;
		else if(val < -32768)
			val = -32768;

		uint16_t uSample = (uint16_t)(int16_t)val;
		mixOutBuf[f] = ((uint32_t)uSample << 16) | uSample;
		gainQ22 += stepQ22;
	}

	*limiterGainState = endGain;
}


bool audioChannelQueue(uint8_t ch, Sound *sound, bool seamlessPlay)
{
	if((ch >= AUDIO_MAX_CHANNELS) || (NULL == sound))
		return false;

	bool queued = false;
	taskENTER_CRITICAL(&mixerMux);
	if(!channels[ch].hasQueued)
	{
		channels[ch].queuedSound = sound;
		channels[ch].queuedSeamless = seamlessPlay;
		channels[ch].hasQueued = true;
		channels[ch].stopRequested = false;
		queued = true;
	}
	taskEXIT_CRITICAL(&mixerMux);
	return queued;
}


void audioChannelQueueOverwrite(uint8_t ch, Sound *sound, bool seamlessPlay)
{
	if((ch >= AUDIO_MAX_CHANNELS) || (NULL == sound))
		return;

	taskENTER_CRITICAL(&mixerMux);
	channels[ch].queuedSound = sound;
	channels[ch].queuedSeamless = seamlessPlay;
	channels[ch].hasQueued = true;
	channels[ch].stopRequested = false;
	taskEXIT_CRITICAL(&mixerMux);
}


void audioChannelClearQueue(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;

	taskENTER_CRITICAL(&mixerMux);
	channels[ch].queuedSound = NULL;
	channels[ch].hasQueued = false;
	taskEXIT_CRITICAL(&mixerMux);
}


bool audioChannelHasQueued(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return false;

	taskENTER_CRITICAL(&mixerMux);
	bool q = channels[ch].hasQueued;
	taskEXIT_CRITICAL(&mixerMux);
	return q;
}


void audioChannelStop(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;

	taskENTER_CRITICAL(&mixerMux);
	channels[ch].queuedSound = NULL;
	channels[ch].hasQueued = false;
	if(channels[ch].isPlaying)
	{
		channels[ch].stopRequested = true;
	}
	taskEXIT_CRITICAL(&mixerMux);
}


bool audioChannelIsPlaying(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return false;

	taskENTER_CRITICAL(&mixerMux);
	bool busy = channels[ch].isPlaying || channels[ch].hasQueued;
	taskEXIT_CRITICAL(&mixerMux);
	return busy;
}


void audioChannelMute(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;

	channels[ch].unmute = false;
}


void audioChannelUnmute(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;

	channels[ch].unmute = true;
}


void audioChannelSetGainFull(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;

	taskENTER_CRITICAL(&mixerMux);
	channels[ch].unmute = true;
	channels[ch].gain = CHANNEL_GAIN_MAX;
	taskEXIT_CRITICAL(&mixerMux);
}


void audioChannelSetMutedImmediate(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;

	taskENTER_CRITICAL(&mixerMux);
	channels[ch].unmute = false;
	channels[ch].gain = 0;
	taskEXIT_CRITICAL(&mixerMux);
}


bool audioChannelIsMuted(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return true;

	return ((channels[ch].unmute == false) && (0 == channels[ch].gain));
}


void audioChannelSetLevel(uint8_t ch, uint8_t percent)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return;
	if(percent > 100)
		percent = 100;
	channels[ch].levelPct = percent;
}


uint8_t audioChannelGetLevel(uint8_t ch)
{
	if(ch >= AUDIO_MAX_CHANNELS)
		return 0;
	return channels[ch].levelPct;
}


void audioStopAll(void)
{
	for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
	{
		audioChannelStop(ch);
	}
}


bool audioIsPlaying(void)
{
	return (PLAYER_IDLE != playerState);
}


void audioSetVolumeStep(uint8_t newVolumeStep)
{
	if(newVolumeStep > VOL_STEP_MAX)
		newVolumeStep = VOL_STEP_MAX;
	audioVolumeStep = newVolumeStep;
}


void audioSetVolumeUpCoef(uint8_t value)
{
	audioVolumeUpCoef = (0 == value) ? 1 : value;
}


uint8_t audioGetVolumeUpCoef(void)
{
	return audioVolumeUpCoef;
}


void audioSetVolumeDownCoef(uint8_t value)
{
	audioVolumeDownCoef = (0 == value) ? 1 : value;
}


uint8_t audioGetVolumeDownCoef(void)
{
	return audioVolumeDownCoef;
}


void audioProcessVolume(void)
{
	uint8_t upCoef = (0 == audioVolumeUpCoef) ? 1 : audioVolumeUpCoef;
	uint8_t downCoef = (0 == audioVolumeDownCoef) ? 1 : audioVolumeDownCoef;

	// Ramp master volume smoothly toward current volume step
	uint16_t masterTarget = volumeLevels[audioVolumeStep];
	masterVolume = rampToward(masterVolume, masterTarget, upCoef, downCoef);

	// Ramp each channel's independent fade/mute gain
	for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
	{
		uint16_t chTarget = channels[ch].unmute ? CHANNEL_GAIN_MAX : 0;
		channels[ch].gain = rampToward(channels[ch].gain, chTarget, upCoef, downCoef);
	}
}


static bool anyChannelActiveOrQueued(void)
{
	bool active = false;
	taskENTER_CRITICAL(&mixerMux);
	for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
	{
		if((NULL != channels[ch].activeSound) || channels[ch].hasQueued)
		{
			active = true;
			break;
		}
	}
	taskEXIT_CRITICAL(&mixerMux);
	return active;
}


// Service pending stops and newly queued sounds on idle channels
static bool serviceChannels(void)
{
	bool anyActive = false;

	for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
	{
		bool doStop = false;
		Sound *nextSound = NULL;
		bool nextSeamless = false;

		taskENTER_CRITICAL(&mixerMux);
		if(channels[ch].stopRequested)
		{
			doStop = true;
			channels[ch].stopRequested = false;
		}
		else if((NULL == channels[ch].activeSound) && channels[ch].hasQueued)
		{
			nextSound = channels[ch].queuedSound;
			nextSeamless = channels[ch].queuedSeamless;
			channels[ch].queuedSound = NULL;
			channels[ch].hasQueued = false;
			channels[ch].isPlaying = true;
		}
		taskEXIT_CRITICAL(&mixerMux);

		if(doStop)
		{
			if(NULL != channels[ch].activeSound)
			{
				channels[ch].activeSound->close();
				channels[ch].activeSound = NULL;
			}
			if(AUDIO_CHANNEL_AMBIENT == ch)
			{
				ambTailPos = 0;
				ambTailCount = 0;
				ambXfadePos = 0;
				ambXfadeLen = 0;
			}
			taskENTER_CRITICAL(&mixerMux);
			channels[ch].isPlaying = false;
			taskEXIT_CRITICAL(&mixerMux);
		}
		else if(NULL != nextSound)
		{
			if(AUDIO_CHANNEL_AMBIENT == ch)
			{
				ambTailPos = 0;
				ambTailCount = 0;
				ambXfadePos = 0;
				ambXfadeLen = 0;
			}
			nextSound->open();
			channels[ch].activeSound = nextSound;
			channels[ch].activeSeamless = nextSeamless;
		}

		if(NULL != channels[ch].activeSound)
		{
			anyActive = true;
		}
	}

	return anyActive;
}


static void closeAllChannels(void)
{
	for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
	{
		if(NULL != channels[ch].activeSound)
		{
			channels[ch].activeSound->close();
			channels[ch].activeSound = NULL;
		}
		taskENTER_CRITICAL(&mixerMux);
		channels[ch].queuedSound = NULL;
		channels[ch].hasQueued = false;
		channels[ch].stopRequested = false;
		channels[ch].isPlaying = false;
		taskEXIT_CRITICAL(&mixerMux);
	}
	ambTailPos = 0;
	ambTailCount = 0;
	ambXfadePos = 0;
	ambXfadeLen = 0;
}


static inline uint16_t effectiveChannelGain(uint8_t ch)
{
	uint16_t g = channels[ch].gain;
	uint8_t lvl = channels[ch].levelPct;
	if(100 == lvl)
		return g;
	if(0 == lvl)
		return 0;
	// Perceptual quadratic audio taper: (lvl / 100)^2
	// 100% = 0 dB, 70% = -6.2 dB, 50% = -12.0 dB, 25% = -24.1 dB, 10% = -40 dB
	uint32_t scale = (uint32_t)lvl * (uint32_t)lvl;  // 0..10000
	return (uint16_t)(((uint32_t)g * scale) / 10000UL);
}


static void audioPump(void *args)
{
	(void)args;
	size_t bytesWritten;
	uint32_t flushBytes = 0;
	uint32_t noBlockStreak = 0;
	bool i2sEnabled = false;

	int32_t *prevBuf = mixBufA;
	int32_t *currBuf = mixBufB;
	int32_t prevPeak = 0;
	bool hasPrevBlock = false;
	int32_t limiterGain = LIMITER_GAIN_UNITY;

	playerState = PLAYER_IDLE;

	while(1)
	{
		switch(playerState)
		{
			case PLAYER_IDLE:
				if(anyChannelActiveOrQueued())
				{
					playerState = PLAYER_START;
				}
				break;

			case PLAYER_START:
				if(!i2sEnabled)
				{
					i2s_channel_enable(i2s_tx_handle);
					gpio_set_level(I2S_SD, 1);  // Enable amplifier
					i2sEnabled = true;
				}
				noBlockStreak = 0;
				hasPrevBlock = false;
				prevPeak = 0;
				limiterGain = LIMITER_GAIN_UNITY;
				playerState = PLAYER_PLAY;
				break;

			case PLAYER_PLAY:
			{
				bool anyActive = serviceChannels();
				if(!anyActive)
				{
					if(hasPrevBlock)
					{
						// Output final lookahead block before flushing silence
						renderLimitedBlock(prevBuf, prevPeak, 0, &limiterGain);
						i2s_channel_write(i2s_tx_handle, mixOutBuf, sizeof(mixOutBuf), &bytesWritten, portMAX_DELAY);
						hasPrevBlock = false;
						prevPeak = 0;
					}
					if(!anyChannelActiveOrQueued())
					{
						flushBytes = 0;
						playerState = PLAYER_FLUSH;
					}
					break;
				}

				uint16_t curMasterVol = masterVolume;
				uint16_t chGain[AUDIO_MAX_CHANNELS];
				for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
				{
					chGain[ch] = effectiveChannelGain(ch);
				}

				gpio_set_level(AUX2, 1);  ///////////////////////////////////////////////////////////////////////////////////////////
				unsigned long blockStart = millis();
				int32_t currPeak = 0;

				for(uint32_t f = 0; f < MIX_BLOCK_FRAMES; f++)
				{
					int32_t mixSum = 0;

					for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
					{
						Sound *snd = channels[ch].activeSound;
						if(NULL == snd)
							continue;

						int16_t sample = 0;
						if(!snd->readSample(&sample))
						{
							// Current sound reached EOF; check for queued next sound (seamless loop/transition)
							Sound *nextSound = NULL;
							bool nextSeamless = false;
							taskENTER_CRITICAL(&mixerMux);
							if(channels[ch].hasQueued && !channels[ch].stopRequested)
							{
								nextSound = channels[ch].queuedSound;
								nextSeamless = channels[ch].queuedSeamless;
								channels[ch].queuedSound = NULL;
								channels[ch].hasQueued = false;
							}
							else
							{
								channels[ch].isPlaying = false;
								channels[ch].stopRequested = false;
							}
							taskEXIT_CRITICAL(&mixerMux);

							if(NULL != nextSound)
							{
								if(AUDIO_CHANNEL_AMBIENT == ch)
								{
									// Capture mirrored tail into ambXfadeBuf for click-free 5.8 ms ambient loop crossfade
									uint16_t n = ambTailCount;
									for(uint16_t k = 0; k < n; k++)
									{
										uint16_t idx = (ambTailPos - 1 - k) & XFADE_MASK;
										ambXfadeBuf[k] = ambTailRing[idx];
									}
									ambXfadeLen = n;
									ambXfadePos = 0;
									ambTailPos = 0;
									ambTailCount = 0;
								}

								if(nextSound == snd)
								{
									// Fast in-place rewind avoids slow SD close/open when looping same file
									snd->rewind();
								}
								else
								{
									snd->close();
									nextSound->open();
									channels[ch].activeSound = nextSound;
								}
								channels[ch].activeSeamless = nextSeamless;
								chGain[ch] = effectiveChannelGain(ch);

								if(!channels[ch].activeSound->readSample(&sample))
								{
									channels[ch].activeSound->close();
									channels[ch].activeSound = NULL;
									if(AUDIO_CHANNEL_AMBIENT == ch)
									{
										ambXfadeLen = 0;
										ambXfadePos = 0;
									}
									taskENTER_CRITICAL(&mixerMux);
									channels[ch].isPlaying = false;
									taskEXIT_CRITICAL(&mixerMux);
									sample = 0;
								}
							}
							else
							{
								snd->close();
								channels[ch].activeSound = NULL;
								if(AUDIO_CHANNEL_AMBIENT == ch)
								{
									ambTailPos = 0;
									ambTailCount = 0;
									ambXfadeLen = 0;
									ambXfadePos = 0;
								}
								sample = 0;
							}
						}

						if(AUDIO_CHANNEL_AMBIENT == ch)
						{
							// Apply micro-crossfade after seamless ambient loop/transition
							if(ambXfadePos < ambXfadeLen)
							{
								uint16_t pos = ambXfadePos++;
								uint16_t len = ambXfadeLen;
								int32_t oldS = ambXfadeBuf[pos];
								int32_t newS = sample;
								sample = (int16_t)((oldS * (int32_t)(len - pos) + newS * (int32_t)pos) / (int32_t)len);
							}

							// Record active ambient output into tail ring for next loop
							if(NULL != channels[ch].activeSound)
							{
								ambTailRing[ambTailPos] = sample;
								ambTailPos = (ambTailPos + 1) & XFADE_MASK;
								if(ambTailCount < XFADE_SAMPLES)
								{
									ambTailCount++;
								}
							}
						}

						uint16_t g = chGain[ch];
						if(CHANNEL_GAIN_MAX == g)
						{
							mixSum += (int32_t)sample;
						}
						else if(g > 0)
						{
							mixSum += ((int32_t)sample * (int32_t)g) / CHANNEL_GAIN_MAX;
						}
					}

					int32_t scaled = (int32_t)(((int64_t)mixSum * (int64_t)curMasterVol) / volumeLevels[VOL_STEP_NOM]);
					currBuf[f] = scaled;
					int32_t absVal = (scaled < 0) ? -scaled : scaled;
					if(absVal > currPeak)
					{
						currPeak = absVal;
					}
				}

				unsigned long blockElapsed = millis() - blockStart;
				if(blockElapsed > 150)
				{
					// Reading/decoding took longer than 150ms (likely SD card removed)
					// Delay task for 1s to allow main loop to clean up
					vTaskDelay(1000 / portTICK_PERIOD_MS);
				}
				else if(blockElapsed > 40)
				{
					Serial.printf("[AUD] slow block: %lu ms\n", blockElapsed);
				}
				gpio_set_level(AUX2, 0);  ///////////////////////////////////////////////////////////////////////////////////////////

				if(!hasPrevBlock)
				{
					// Prime 1-block (2.9 ms) lookahead before writing first block
					int32_t *tmp = prevBuf;
					prevBuf = currBuf;
					currBuf = tmp;
					prevPeak = currPeak;
					hasPrevBlock = true;
					break;
				}

				renderLimitedBlock(prevBuf, prevPeak, currPeak, &limiterGain);

				// Advance lookahead buffer
				int32_t *tmp = prevBuf;
				prevBuf = currBuf;
				currBuf = tmp;
				prevPeak = currPeak;

				gpio_set_level(AUX3, 1);  ///////////////////////////////////////////////////////////////////////////////////////////
				unsigned long writeStart = millis();
				i2s_channel_write(i2s_tx_handle, mixOutBuf, sizeof(mixOutBuf), &bytesWritten, portMAX_DELAY);
				unsigned long writeElapsed = millis() - writeStart;
				gpio_set_level(AUX3, 0);  ///////////////////////////////////////////////////////////////////////////////////////////

				// Watchdog safety net on single-core ESP32-S2: if sustained underrun causes
				// i2s_channel_write to stop blocking, yield briefly so loop() & IDLE run
				if(0 == writeElapsed)
				{
					noBlockStreak++;
					if(noBlockStreak >= 32)
					{
						noBlockStreak = 0;
						vTaskDelay(1);
					}
				}
				else
				{
					noBlockStreak = 0;
				}
				break;
			}

			case PLAYER_FLUSH:
				memset(mixOutBuf, 0, sizeof(mixOutBuf));
				if(anyChannelActiveOrQueued())
				{
					// New sound triggered during flush; resume immediately without toggling amp
					hasPrevBlock = false;
					prevPeak = 0;
					limiterGain = LIMITER_GAIN_UNITY;
					playerState = PLAYER_PLAY;
					break;
				}
				i2s_channel_write(i2s_tx_handle, mixOutBuf, sizeof(mixOutBuf), &bytesWritten, portMAX_DELAY);
				flushBytes += bytesWritten;
				if(flushBytes >= dmaBufferSize)
				{
					playerState = PLAYER_RESET;
				}
				break;

			case PLAYER_RESET:
				if(i2sEnabled)
				{
					gpio_set_level(I2S_SD, 0);  // Disable amplifier
					i2s_channel_disable(i2s_tx_handle);
					i2sEnabled = false;
				}
				hasPrevBlock = false;
				prevPeak = 0;
				limiterGain = LIMITER_GAIN_UNITY;
				playerState = PLAYER_IDLE;
				break;
		}

		if(killPlayer)
		{
			closeAllChannels();
			if(i2sEnabled)
			{
				gpio_set_level(I2S_SD, 0);
				i2s_channel_disable(i2s_tx_handle);
				i2sEnabled = false;
			}
			playerState = PLAYER_IDLE;
			killPlayer = false;
			break;
		}

		if(PLAYER_IDLE == playerState)
		{
			vTaskDelay(10 / portTICK_PERIOD_MS);  // Block task for 10ms while completely idle
		}
	}

	vTaskDelete(NULL);
}


void audioInit(void)
{
	pinMode(I2S_SD, OUTPUT);
	gpio_set_level(I2S_SD, 0);  // Keep amplifier disabled until audio plays

	for(uint8_t ch = 0; ch < AUDIO_MAX_CHANNELS; ch++)
	{
		channels[ch].activeSound = NULL;
		channels[ch].activeSeamless = false;
		channels[ch].queuedSound = NULL;
		channels[ch].queuedSeamless = false;
		channels[ch].hasQueued = false;
		channels[ch].stopRequested = false;
		channels[ch].isPlaying = false;
		channels[ch].unmute = true;
		channels[ch].gain = CHANNEL_GAIN_MAX;
		// Preserve levelPct configured from config.txt before audioInit()
		if(0 == channels[ch].levelPct)
		{
			// Note: levelPct is initialized in snd-player.ino before reading config.txt
		}
	}

	ambTailPos = 0;
	ambTailCount = 0;
	ambXfadePos = 0;
	ambXfadeLen = 0;

	masterVolume = volumeLevels[audioVolumeStep];
	killPlayer = false;
	playerState = PLAYER_IDLE;

	// Total DMA size = 256 * 12 * 2 * 16 / 8 = 12288 bytes (~69.6 ms @ 44.1 kHz)
	i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
	chan_cfg.dma_frame_num = I2S_NFRAMES;
	chan_cfg.dma_desc_num = I2S_NBUFFERS;
	Serial.print("dma_frame_num: ");
	Serial.println(chan_cfg.dma_frame_num);
	Serial.print("dma_desc_num: ");
	Serial.println(chan_cfg.dma_desc_num);
	i2s_new_channel(&chan_cfg, &i2s_tx_handle, NULL);

	i2s_std_config_t std_cfg = {
		.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
		.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
		.gpio_cfg = {
			.mclk = I2S_GPIO_UNUSED,
			.bclk = I2S_BCLK,
			.ws = I2S_LRCLK,
			.dout = I2S_DOUT,
			.din = I2S_GPIO_UNUSED,
			.invert_flags = {
				.mclk_inv = false,
				.bclk_inv = false,
				.ws_inv = false,
			},
		},
	};

	i2s_channel_init_std_mode(i2s_tx_handle, &std_cfg);

	i2s_channel_enable(i2s_tx_handle);
	i2s_chan_info_t chan_info;
	i2s_channel_get_info(i2s_tx_handle, &chan_info);
	dmaBufferSize = chan_info.total_dma_buf_size;
	i2s_channel_disable(i2s_tx_handle);

	Serial.print("Mixer sample rate: ");
	Serial.println(AUDIO_SAMPLE_RATE);
	Serial.print("DMA buffer size: ");
	Serial.println(dmaBufferSize);

	xTaskCreate(audioPump, "audioPump", 10240, NULL, 5, &audioPumpHandle);
}


void audioTerminate(void)
{
	gpio_set_level(I2S_SD, 0);  // Disable amplifier
	killPlayer = true;
	while(killPlayer)
	{
		delay(10);  // Wait for the task to terminate
	}
	i2s_del_channel(i2s_tx_handle);
}
