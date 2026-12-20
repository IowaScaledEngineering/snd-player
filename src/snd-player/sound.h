/*************************************************************************
Title:    Sound Functions
Authors:  Michael Petersen <railfan@drgw.net>
File:     sound.h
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

/*
  Polyphonic Fixed-Rate Resampling (Output Rate: 44,100 Hz)

  All valid source sample rates (8,000 / 11,025 / 12,000 / 16,000 / 22,050 /
  24,000 / 32,000 / 44,100 / 48,000 Hz) are resampled on the fly to the common
  mixer output rate (SOUND_OUTPUT_SAMPLE_RATE = 44,100 Hz) using a 16.16
  fixed-point phase accumulator with 4-point Catmull-Rom cubic interpolation.

  - 44,100 Hz takes a direct 1:1 bypass path (no interpolation overhead).
  - All other rates use 4-point Catmull-Rom cubic interpolation in fast
    overflow-safe integer arithmetic so any combination of sample rates can
    play and mix simultaneously with low aliasing and no I2S reconfiguration.
*/

#pragma once

#include <FS.h>

extern "C" {
#include "mp3common.h"
}

#define SOUND_OUTPUT_SAMPLE_RATE 44100
#define FILE_BUFFER_SIZE         4096
#define MP3_FILE_BUFFER_SIZE     4096
#define MP3_MAX_PCM_SAMPLES      (MAX_NGRAN * MAX_NSAMP * MAX_NCHAN)

class Sound
{
	protected:
		size_t dataSize;
		size_t byteCount;
		uint32_t sourceSampleRate;
		uint32_t phaseInc;
		uint32_t phase;
		int16_t s0;
		int16_t s1;
		int16_t s2;
		int16_t s3;
		uint8_t bufferedAhead;
		bool resamplerPrimed;
		bool finished;

		void configureSampleRate(uint32_t sr);
		void resetResampler(void);
		virtual size_t sourceAvailable(void);
		virtual bool getNextSourceSample(int16_t *sample) = 0;

	public:
		static bool isValidSampleRate(uint32_t sr);

		virtual ~Sound() {}
		virtual void open(void) = 0;
		virtual void rewind(void);
		virtual bool readSample(int16_t *outSample);
		virtual void close(void) = 0;
		uint32_t getSourceSampleRate(void) const { return sourceSampleRate; }
};

class SdSound : public Sound
{
	char *fileName;
	size_t dataOffset;
	uint16_t channels;
	File wavFile;
	uint8_t *fileBuffer;
	size_t fileBufferLength;  // might be less than actual buffer size
	size_t fileBufferPosition;

	void resetStreamState(void);
	size_t fileBufferAvailable(void) const;

	protected:
		size_t sourceAvailable(void) override;
		bool getNextSourceSample(int16_t *sample) override;

	public:
		SdSound(const char *fname, size_t numBytes, size_t offset, uint32_t sr, uint16_t ch = 1);
		~SdSound() override;
		void open(void) override;
		void rewind(void) override;
		void close(void) override;
};

class SdMp3Sound : public Sound
{
	char *fileName;
	size_t dataOffset;
	File mp3File;
	uint8_t *fileBuffer;
	size_t fileBufferLength;
	size_t fileBufferPosition;
	MP3DecInfo *mp3DecInfo;
	int16_t *pcmBuffer;
	size_t pcmLength;
	size_t pcmPosition;
	uint32_t skipSamples;
	uint32_t maxOutputSamples;
	uint32_t samplesSkipped;
	uint32_t samplesEmitted;
	bool hasGaplessInfo;
	bool leadSilenceTrimmed;

	void resetStreamState(void);
	size_t fileBufferAvailable(void) const;
	size_t pcmSamplesAvailable(void) const;

	static int findSyncWord(const uint8_t *buf, int nBytes);
	static int unpackFrameHeader(MP3DecInfo *decInfo, const uint8_t *buf, int bytesLeft);
	int decodeFrame(MP3DecInfo *decInfo, uint8_t **inbuf, int *bytesLeft, int16_t *outbuf);
	void refillFileBuffer(void);
	bool decodeNextFrame(void);

	protected:
		bool getNextSourceSample(int16_t *sample) override;

	public:
		static bool parseHeader(const uint8_t *hdr, uint32_t *sr, uint32_t *frameSize, uint32_t *sideInfoSize, MPEGVersion *verOut);

		SdMp3Sound(const char *fname, size_t numBytes, size_t offset, uint32_t sr,
		           uint32_t encDelay = 0, uint32_t encPadding = 0, uint32_t totalFrames = 0, uint32_t samplesPerFrame = 1152);
		~SdMp3Sound() override;
		void open(void) override;
		void rewind(void) override;
		void close(void) override;
};
