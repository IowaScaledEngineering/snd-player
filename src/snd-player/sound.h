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
#include "esp_heap_caps.h"
#include "sd_compat.h"

extern "C" {
#include "mp3common.h"
}

#define SOUND_OUTPUT_SAMPLE_RATE 44100
#define FILE_BUFFER_SIZE         4096
#define MP3_FILE_BUFFER_SIZE     4096
#define MP3_MAX_PCM_SAMPLES      (MAX_NGRAN * MAX_NSAMP * MAX_NCHAN)

static inline void *soundAllocFast(size_t bytes)
{
	void *ptr = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
	if(NULL == ptr)
	{
		ptr = malloc(bytes);
	}
	return ptr;
}

class Sound
{
	protected:
		size_t dataSize;
		size_t byteCount;
		uint32_t sourceSampleRate;
		uint32_t sampleRate;
		uint32_t phaseInc;
		uint32_t phase;
		int16_t s0;
		int16_t s1;
		int16_t s2;
		int16_t s3;
		uint8_t bufferedAhead;
		bool resamplerPrimed;
		bool finished;

		void configureSampleRate(uint32_t sr)
		{
			sourceSampleRate = sr;
			sampleRate = SOUND_OUTPUT_SAMPLE_RATE;
			if(SOUND_OUTPUT_SAMPLE_RATE == sr)
			{
				phaseInc = 65536UL;
			}
			else
			{
				phaseInc = (uint32_t)((((uint64_t)sr << 16) + (SOUND_OUTPUT_SAMPLE_RATE / 2)) / SOUND_OUTPUT_SAMPLE_RATE);
			}
			resetResampler();
		}

		void resetResampler(void)
		{
			phase = 0;
			s0 = 0;
			s1 = 0;
			s2 = 0;
			s3 = 0;
			bufferedAhead = 0;
			resamplerPrimed = false;
			finished = false;
		}

		virtual size_t sourceAvailable(void)
		{
			if(dataSize > byteCount)
				return(dataSize - byteCount);
			else
				return 0;
		}

		virtual bool getNextSourceSample(int16_t *sample) = 0;

	public:
		static bool isValidSampleRate(uint32_t sr)
		{
			return((8000 == sr) || (11025 == sr) || (12000 == sr) ||
			       (16000 == sr) || (22050 == sr) || (24000 == sr) ||
			       (32000 == sr) || (44100 == sr) || (48000 == sr));
		}

		virtual ~Sound()
		{
		}
		virtual void open(void) = 0;
		virtual void rewind(void)
		{
			close();
			open();
		}
		virtual size_t available(void)
		{
			if(finished)
				return 0;
			if(65536UL == phaseInc)
				return sourceAvailable();
			if(resamplerPrimed)
				return 1;
			return sourceAvailable();
		}
		virtual bool readSample(int16_t *outSample)
		{
			if(finished)
			{
				*outSample = 0;
				return false;
			}

			if(65536UL == phaseInc)
			{
				if(getNextSourceSample(outSample))
				{
					return true;
				}
				finished = true;
				*outSample = 0;
				return false;
			}

			if(!resamplerPrimed)
			{
				if(!getNextSourceSample(&s1))
				{
					finished = true;
					*outSample = 0;
					return false;
				}
				s0 = s1;
				if(getNextSourceSample(&s2))
				{
					bufferedAhead = 1;
					if(getNextSourceSample(&s3))
					{
						bufferedAhead = 2;
					}
					else
					{
						s3 = s2;
					}
				}
				else
				{
					s2 = s1;
					s3 = s1;
					bufferedAhead = 0;
				}
				phase = 0;
				resamplerPrimed = true;
			}

			// 4-point Catmull-Rom cubic interpolation in overflow-safe Q11 integer math
			int32_t t = (int32_t)(phase >> 5);  // 0..2047 (Q11)
			int32_t p0 = s0;
			int32_t p1 = s1;
			int32_t p2 = s2;
			int32_t p3 = s3;
			int32_t a0 = p1 << 1;
			int32_t a1 = p2 - p0;
			int32_t a2 = (p0 << 1) - 5 * p1 + (p2 << 2) - p3;
			int32_t a3 = 3 * (p1 - p2) + (p3 - p0);
			int32_t v = ((a3 * t) >> 11) + a2;
			v = ((v * t) >> 11) + a1;
			v = ((v * t) >> 11) + a0;
			int32_t out = (v + 1) >> 1;
			if(out > 32767)
				out = 32767;
			else if(out < -32768)
				out = -32768;
			*outSample = (int16_t)out;

			// Advance phase to the next output sample position
			phase += phaseInc;
			while(phase >= 65536UL)
			{
				phase -= 65536UL;
				if(0 == bufferedAhead)
				{
					finished = true;
					break;
				}
				s0 = s1;
				s1 = s2;
				s2 = s3;
				bufferedAhead--;
				if(1 == bufferedAhead)
				{
					if(getNextSourceSample(&s3))
					{
						bufferedAhead = 2;
					}
					else
					{
						s3 = s2;
					}
				}
				else
				{
					s2 = s1;
					s3 = s1;
				}
			}

			return true;
		}
		virtual int16_t getNextSample(void)
		{
			int16_t sample = 0;
			readSample(&sample);
			return sample;
		}
		virtual void close(void) = 0;
		uint32_t getSampleRate(void)
		{
			return sampleRate;
		}
		uint32_t getSourceSampleRate(void)
		{
			return sourceSampleRate;
		}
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
	int16_t sampleValue;

	public:
		SdSound(const char *fname, size_t numBytes, size_t offset, uint32_t sr, uint16_t ch = 1)
		{
			fileName = strdup(fname);
			dataOffset = offset;
			dataSize = numBytes;
			channels = ch;
			fileBuffer = NULL;
			fileBufferLength = 0;
			fileBufferPosition = 0;
			byteCount = 0;
			configureSampleRate(sr);
		}
		~SdSound()
		{
			close();
			free(fileName);
		}
		void open(void)
		{
			close();
			wavFile = sdFS().open(String("/") + fileName);
			fileBuffer = (uint8_t *)soundAllocFast(FILE_BUFFER_SIZE);
			if(!wavFile || (NULL == fileBuffer))
			{
				Serial.print("! Failed to open WAV: ");
				Serial.println(fileName);
				close();
				byteCount = dataSize;
				finished = true;
				return;
			}
			wavFile.seek(dataOffset);
			Serial.print("Open: ");
			Serial.print(fileName);
			Serial.print(" (");
			Serial.print(sourceSampleRate);
			Serial.println(" Hz)");
			byteCount = 0;
			fileBufferLength = 0;
			fileBufferPosition = 0;
			resetResampler();
		}
		void rewind(void)
		{
			if(!wavFile || (NULL == fileBuffer))
			{
				open();
				return;
			}
			wavFile.seek(dataOffset);
			Serial.print("Rewind: ");
			Serial.print(fileName);
			Serial.print(" (");
			Serial.print(sourceSampleRate);
			Serial.println(" Hz)");
			byteCount = 0;
			fileBufferLength = 0;
			fileBufferPosition = 0;
			resetResampler();
		}
		size_t fileBufferAvailable(void)
		{
			if(fileBufferLength > fileBufferPosition)
				return(fileBufferLength - fileBufferPosition);
			else
				return 0;
		}
	protected:
		size_t sourceAvailable(void)
		{
			size_t frameBytes = 2 * channels;
			if(dataSize >= byteCount + frameBytes)
				return(dataSize - byteCount);
			else
				return 0;
		}
		bool getNextSourceSample(int16_t *sample)
		{
			if(!wavFile || (NULL == fileBuffer))
			{
				byteCount = dataSize;
				*sample = 0;
				return false;
			}
			size_t bytesToRead, bytesRead;
			size_t frameBytes = 2 * channels;
			size_t bufAvail = fileBufferAvailable();

			if( (bufAvail < frameBytes) && (sourceAvailable() > bufAvail) )
			{
				// We're out of bytes for a full frame and there's more of the file to grab
				if((bufAvail > 0) && (fileBufferPosition > 0))
				{
					memmove(fileBuffer, fileBuffer + fileBufferPosition, bufAvail);
				}
				fileBufferLength = bufAvail;
				fileBufferPosition = 0;

				size_t remainingInFile = sourceAvailable() - bufAvail;
				size_t space = FILE_BUFFER_SIZE - bufAvail;
				bytesToRead = (remainingInFile < space) ? remainingInFile : space;

				gpio_set_level(AUX5, 1);  ///////////////////////////////////////////////////////////////////////////////////////////
				bytesRead = wavFile.read(fileBuffer + bufAvail, bytesToRead);
				gpio_set_level(AUX5, 0);  ///////////////////////////////////////////////////////////////////////////////////////////
				if(0 == bytesRead)
				{
					byteCount = dataSize;
				}
				else
				{
					fileBufferLength = bufAvail + bytesRead;
				}
			}

			if(fileBufferAvailable() >= frameBytes)
			{
				if(2 == channels)
				{
					int16_t left = *((int16_t *)(fileBuffer + fileBufferPosition));
					int16_t right = *((int16_t *)(fileBuffer + fileBufferPosition + 2));
					sampleValue = (int16_t)(((int32_t)left + (int32_t)right) / 2);
				}
				else
				{
					sampleValue = *((int16_t *)(fileBuffer + fileBufferPosition));
				}
				fileBufferPosition += frameBytes;
				byteCount += frameBytes;
				*sample = sampleValue;
				return true;
			}
			else
			{
				// We got called even though there was nothing to send
				byteCount = dataSize;
				*sample = 0;
				return false;
			}
		}
	public:
		void close(void)
		{
			if(wavFile)
			{
				wavFile.close();
			}
			if(NULL != fileBuffer)
			{
				free(fileBuffer);
				fileBuffer = NULL;
			}
			fileBufferLength = 0;
			fileBufferPosition = 0;
		}
};

class SdMp3Sound : public Sound
{
	typedef enum
	{
		MP3_STEREO = 0x00,
		MP3_JOINT  = 0x01,
		MP3_DUAL   = 0x02,
		MP3_MONO   = 0x03
	} Mp3StereoMode;

	// Matches Helix internal FrameHeader layout (56 bytes)
	struct Mp3FrameHeader
	{
		MPEGVersion ver;
		int layer;
		int crc;
		int brIdx;
		int srIdx;
		int paddingBit;
		int privateBit;
		Mp3StereoMode sMode;
		int modeExt;
		int copyFlag;
		int origFlag;
		int emphasis;
		int CRCWord;
		const SFBandTable *sfBand;
	};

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

	size_t fileBufferAvailable(void)
	{
		if(fileBufferLength > fileBufferPosition)
			return(fileBufferLength - fileBufferPosition);
		else
			return 0;
	}

	size_t pcmSamplesAvailable(void)
	{
		if(pcmLength > pcmPosition)
			return(pcmLength - pcmPosition);
		else
			return 0;
	}

	static int findSyncWord(const uint8_t *buf, int nBytes)
	{
		for(int i = 0; i < nBytes - 1; i++)
		{
			if((0xFF == buf[i]) && (0xE0 == (buf[i + 1] & 0xE0)))
				return i;
		}
		return -1;
	}

	static int unpackFrameHeader(MP3DecInfo *decInfo, const uint8_t *buf, int bytesLeft)
	{
		if((NULL == decInfo) || (NULL == decInfo->FrameHeaderPS) || (bytesLeft < 4))
			return -1;

		uint32_t sr = 0, frameSize = 0, sideInfoSize = 0;
		MPEGVersion ver = MPEG1;
		if(!parseHeader(buf, &sr, &frameSize, &sideInfoSize, &ver))
			return -1;

		int layer = 4 - ((buf[1] >> 1) & 0x03);
		int crc = (~buf[1]) & 0x01;
		if(crc && (bytesLeft < 6))
			return -1;

		int brIdx = (buf[2] >> 4) & 0x0F;
		int srIdx = (buf[2] >> 2) & 0x03;
		int paddingBit = (buf[2] >> 1) & 0x01;
		int privateBit = buf[2] & 0x01;
		Mp3StereoMode sMode = (Mp3StereoMode)((buf[3] >> 6) & 0x03);
		int modeExt = (MP3_JOINT == sMode) ? ((buf[3] >> 4) & 0x03) : 0;
		int copyFlag = (buf[3] >> 3) & 0x01;
		int origFlag = (buf[3] >> 2) & 0x01;
		int emphasis = buf[3] & 0x03;

		int fhBytes = crc ? 6 : 4;
		int nSlots = (int)frameSize - (int)sideInfoSize - fhBytes;
		if((nSlots < 0) || (nSlots > MAINBUF_SIZE))
			return -1;

		Mp3FrameHeader *fh = (Mp3FrameHeader *)decInfo->FrameHeaderPS;
		fh->ver = ver;
		fh->layer = layer;
		fh->crc = crc;
		fh->brIdx = brIdx;
		fh->srIdx = srIdx;
		fh->paddingBit = paddingBit;
		fh->privateBit = privateBit;
		fh->sMode = sMode;
		fh->modeExt = modeExt;
		fh->copyFlag = copyFlag;
		fh->origFlag = origFlag;
		fh->emphasis = emphasis;
		fh->CRCWord = crc ? (((int)buf[4] << 8) | (int)buf[5]) : 0;
		fh->sfBand = &sfBandTable[ver][srIdx];

		decInfo->nChans = (MP3_MONO == sMode) ? 1 : 2;
		decInfo->samprate = (int)sr;
		decInfo->nGrans = (MPEG1 == ver) ? NGRANS_MPEG1 : NGRANS_MPEG2;
		decInfo->nGranSamps = ((int)samplesPerFrameTab[ver][layer - 1]) / decInfo->nGrans;
		decInfo->layer = layer;
		decInfo->version = ver;
		decInfo->bitrate = ((int)bitrateTab[ver][layer - 1][brIdx]) * 1000;
		decInfo->nSlots = nSlots;

		return fhBytes;
	}

	int decodeFrame(MP3DecInfo *decInfo, uint8_t **inbuf, int *bytesLeft, int16_t *outbuf)
	{
		int fhBytes = unpackFrameHeader(decInfo, *inbuf, *bytesLeft);
		if(fhBytes < 0)
			return ERR_MP3_INVALID_FRAMEHEADER;

		if((uint32_t)decInfo->samprate != sourceSampleRate)
			return ERR_MP3_INVALID_FRAMEHEADER;

		int sideBytes = sideBytesTab[decInfo->version][(1 == decInfo->nChans) ? 0 : 1];
		int totalFrameBytes = fhBytes + sideBytes + decInfo->nSlots;
		if(*bytesLeft < totalFrameBytes)
			return ERR_MP3_INDATA_UNDERFLOW;

		int siBytes = UnpackSideInfo(decInfo, *inbuf + fhBytes);
		if(siBytes < 0)
			return ERR_MP3_INVALID_SIDEINFO;

		*inbuf += fhBytes + siBytes;
		*bytesLeft -= (fhBytes + siBytes);

		if((decInfo->mainDataBegin < 0) || (decInfo->mainDataBegin + decInfo->nSlots > MAINBUF_SIZE))
		{
			*inbuf += decInfo->nSlots;
			*bytesLeft -= decInfo->nSlots;
			decInfo->mainDataBytes = 0;
			return ERR_MP3_INVALID_SIDEINFO;
		}

		if(decInfo->mainDataBytes < decInfo->mainDataBegin)
		{
			// Bit reservoir does not have enough bytes yet; append and move to next frame
			if(decInfo->mainDataBytes + decInfo->nSlots <= MAINBUF_SIZE)
			{
				memcpy(decInfo->mainBuf + decInfo->mainDataBytes, *inbuf, decInfo->nSlots);
				decInfo->mainDataBytes += decInfo->nSlots;
			}
			else
			{
				int keep = MAINBUF_SIZE - decInfo->nSlots;
				if(keep > 0)
				{
					memmove(decInfo->mainBuf, decInfo->mainBuf + decInfo->mainDataBytes - keep, keep);
					memcpy(decInfo->mainBuf + keep, *inbuf, decInfo->nSlots);
					decInfo->mainDataBytes = MAINBUF_SIZE;
				}
				else
				{
					decInfo->mainDataBytes = 0;
				}
			}
			*inbuf += decInfo->nSlots;
			*bytesLeft -= decInfo->nSlots;
			return ERR_MP3_MAINDATA_UNDERFLOW;
		}

		if(decInfo->mainDataBegin > 0)
		{
			memmove(decInfo->mainBuf, decInfo->mainBuf + decInfo->mainDataBytes - decInfo->mainDataBegin, decInfo->mainDataBegin);
		}
		memcpy(decInfo->mainBuf + decInfo->mainDataBegin, *inbuf, decInfo->nSlots);
		decInfo->mainDataBytes = decInfo->mainDataBegin + decInfo->nSlots;
		*inbuf += decInfo->nSlots;
		*bytesLeft -= decInfo->nSlots;

		unsigned char *mainPtr = decInfo->mainBuf;
		int bitOffset = 0;
		int availBits = decInfo->mainDataBytes << 3;

		for(int gr = 0; gr < decInfo->nGrans; gr++)
		{
			for(int ch = 0; ch < decInfo->nChans; ch++)
			{
				int prevBitOffset = bitOffset;
				int nBytes = UnpackScaleFactors(decInfo, mainPtr, &bitOffset, availBits, gr, ch);
				int sfBits = 8 * nBytes - prevBitOffset + bitOffset;
				int huffBlockBits = decInfo->part23Length[gr][ch] - sfBits;
				mainPtr += nBytes;
				availBits -= sfBits;
				if((nBytes < 0) || (availBits < huffBlockBits))
					return ERR_MP3_INVALID_SCALEFACT;

				prevBitOffset = bitOffset;
				nBytes = DecodeHuffman(decInfo, mainPtr, &bitOffset, huffBlockBits, gr, ch);
				if(nBytes < 0)
					return ERR_MP3_INVALID_HUFFCODES;
				mainPtr += nBytes;
				availBits -= (8 * nBytes - prevBitOffset + bitOffset);
			}
			if(Dequantize(decInfo, gr) < 0)
				return ERR_MP3_INVALID_DEQUANTIZE;
			for(int ch = 0; ch < decInfo->nChans; ch++)
			{
				if(IMDCT(decInfo, gr, ch) < 0)
					return ERR_MP3_INVALID_IMDCT;
			}
			if(Subband(decInfo, outbuf + gr * decInfo->nGranSamps * decInfo->nChans) < 0)
				return ERR_MP3_INVALID_SUBBAND;
		}

		return ERR_MP3_NONE;
	}

	void refillFileBuffer(void)
	{
		if(!mp3File || (NULL == fileBuffer))
			return;
		size_t avail = fileBufferAvailable();
		if((avail < 1600) && (byteCount < dataSize))
		{
			if((avail > 0) && (fileBufferPosition > 0))
			{
				memmove(fileBuffer, fileBuffer + fileBufferPosition, avail);
			}
			fileBufferLength = avail;
			fileBufferPosition = 0;

			// Align the first read to a 512-byte SD sector boundary, then read 2048 bytes (4 sectors) at a time
			size_t sectorOffset = (dataOffset + byteCount) & 511;
			size_t targetRead = (0 != sectorOffset) ? (2560 - sectorOffset) : 2048;
			size_t space = MP3_FILE_BUFFER_SIZE - fileBufferLength;
			if(targetRead > space)
			{
				targetRead = space;
			}
			size_t remainingInFile = dataSize - byteCount;
			size_t bytesToRead = (remainingInFile < targetRead) ? remainingInFile : targetRead;

			gpio_set_level(AUX5, 1);  ///////////////////////////////////////////////////////////////////////////////////////////
			size_t bytesRead = mp3File.read(fileBuffer + fileBufferLength, bytesToRead);
			gpio_set_level(AUX5, 0);  ///////////////////////////////////////////////////////////////////////////////////////////

			if(0 == bytesRead)
			{
				byteCount = dataSize;
			}
			else
			{
				fileBufferLength += bytesRead;
				byteCount += bytesRead;
			}
		}
	}

	bool decodeNextFrame(void)
	{
		if(!mp3File || (NULL == fileBuffer) || (NULL == mp3DecInfo) || (NULL == pcmBuffer))
			return false;

		for(int attempts = 0; attempts < 128; attempts++)
		{
			refillFileBuffer();

			size_t avail = fileBufferAvailable();
			if(avail < 4)
			{
				fileBufferPosition = 0;
				fileBufferLength = 0;
				byteCount = dataSize;
				return false;
			}

			int syncOffset = findSyncWord(fileBuffer + fileBufferPosition, (int)avail);
			if(syncOffset < 0)
			{
				size_t keep = (0xFF == fileBuffer[fileBufferLength - 1]) ? 1 : 0;
				fileBufferPosition = fileBufferLength - keep;
				if(byteCount >= dataSize)
				{
					fileBufferPosition = 0;
					fileBufferLength = 0;
					return false;
				}
				continue;
			}

			if(syncOffset > 0)
			{
				fileBufferPosition += syncOffset;
				if((fileBufferAvailable() < 1600) && (byteCount < dataSize))
				{
					continue;
				}
			}

			uint8_t *inPtr = fileBuffer + fileBufferPosition;
			int bytesLeft = (int)fileBufferAvailable();
			gpio_set_level(AUX4, 1);  ///////////////////////////////////////////////////////////////////////////////////////////
			int err = decodeFrame(mp3DecInfo, &inPtr, &bytesLeft, pcmBuffer);
			gpio_set_level(AUX4, 0);  ///////////////////////////////////////////////////////////////////////////////////////////

			if(ERR_MP3_NONE == err)
			{
				fileBufferPosition = (size_t)(inPtr - fileBuffer);
				size_t monoSamples = (size_t)(mp3DecInfo->nGrans * mp3DecInfo->nGranSamps);
				if(2 == mp3DecInfo->nChans)
				{
					// Downmix interleaved stereo to mono in-place
					for(size_t i = 0; i < monoSamples; i++)
					{
						int32_t left = pcmBuffer[2 * i];
						int32_t right = pcmBuffer[2 * i + 1];
						pcmBuffer[i] = (int16_t)((left + right) / 2);
					}
				}
				pcmLength = monoSamples;
				pcmPosition = 0;
				return true;
			}
			else if(ERR_MP3_MAINDATA_UNDERFLOW == err)
			{
				fileBufferPosition = (size_t)(inPtr - fileBuffer);
				continue;
			}
			else if(ERR_MP3_INDATA_UNDERFLOW == err)
			{
				if(byteCount >= dataSize)
				{
					// Truncated frame at end of file
					fileBufferPosition = 0;
					fileBufferLength = 0;
					return false;
				}
				// Otherwise advance 1 byte if buffer was already full to avoid getting stuck
				if(fileBufferAvailable() >= 1600)
				{
					fileBufferPosition++;
				}
				continue;
			}
			else
			{
				// Invalid header or corrupt frame: advance past the byte or consumed frame
				size_t consumed = (size_t)(inPtr - (fileBuffer + fileBufferPosition));
				fileBufferPosition += (consumed > 0) ? consumed : 1;
			}
		}

		// Exceeded retry limit on corrupt data
		fileBufferPosition = 0;
		fileBufferLength = 0;
		byteCount = dataSize;
		return false;
	}

	public:
		static bool parseHeader(const uint8_t *hdr, uint32_t *sr, uint32_t *frameSize, uint32_t *sideInfoSize, MPEGVersion *verOut)
		{
			if((0xFF != hdr[0]) || (0xE0 != (hdr[1] & 0xE0)))
				return false;

			uint8_t verBits = (hdr[1] >> 3) & 0x03;
			if(1 == verBits)
				return false;  // Reserved MPEG version
			MPEGVersion ver = (0 == verBits) ? MPEG25 : ((3 == verBits) ? MPEG1 : MPEG2);

			int layer = 4 - ((hdr[1] >> 1) & 0x03);
			if(3 != layer)
				return false;  // Must be Layer III

			int brIdx = (hdr[2] >> 4) & 0x0F;
			if((0 == brIdx) || (15 == brIdx))
				return false;

			int srIdx = (hdr[2] >> 2) & 0x03;
			if(3 == srIdx)
				return false;

			int emphasis = hdr[3] & 0x03;
			if(2 == emphasis)
				return false;

			int paddingBit = (hdr[2] >> 1) & 0x01;
			Mp3StereoMode sMode = (Mp3StereoMode)((hdr[3] >> 6) & 0x03);
			int sideBytes = sideBytesTab[ver][(MP3_MONO == sMode) ? 0 : 1];
			int totalBytes = slotTab[ver][srIdx][brIdx] + paddingBit;
			int fhBytes = ((~hdr[1]) & 0x01) ? 6 : 4;

			if(totalBytes - sideBytes - fhBytes < 0)
				return false;

			if(sr)
				*sr = (uint32_t)samplerateTab[ver][srIdx];
			if(frameSize)
				*frameSize = (uint32_t)totalBytes;
			if(sideInfoSize)
				*sideInfoSize = (uint32_t)sideBytes;
			if(verOut)
				*verOut = ver;
			return true;
		}

		SdMp3Sound(const char *fname, size_t numBytes, size_t offset, uint32_t sr,
		           uint32_t encDelay = 0, uint32_t encPadding = 0, uint32_t totalFrames = 0, uint32_t samplesPerFrame = 1152)
		{
			fileName = strdup(fname);
			dataOffset = offset;
			dataSize = numBytes;
			fileBuffer = NULL;
			mp3DecInfo = NULL;
			pcmBuffer = NULL;
			pcmLength = 0;
			pcmPosition = 0;
			fileBufferLength = 0;
			fileBufferPosition = 0;
			byteCount = 0;

			// Helix MP3 decoder synthesis filterbank introduces 529 samples of startup delay
			const uint32_t HELIX_DECODER_DELAY = 529;
			if((totalFrames > 0) && ((encDelay > 0) || (encPadding > 0)))
			{
				hasGaplessInfo = true;
				skipSamples = encDelay + HELIX_DECODER_DELAY;
				uint64_t totalPcm = (uint64_t)totalFrames * (uint64_t)samplesPerFrame;
				uint64_t trimTotal = (uint64_t)encDelay + (uint64_t)encPadding;
				maxOutputSamples = (totalPcm > trimTotal) ? (uint32_t)(totalPcm - trimTotal) : 0;
			}
			else
			{
				hasGaplessInfo = false;
				skipSamples = HELIX_DECODER_DELAY;
				maxOutputSamples = 0;  // 0 = play until natural EOF
			}
			samplesSkipped = 0;
			samplesEmitted = 0;
			leadSilenceTrimmed = false;
			configureSampleRate(sr);
		}
		~SdMp3Sound()
		{
			close();
			free(fileName);
		}
		void open(void)
		{
			close();
			mp3File = sdFS().open(String("/") + fileName);
			fileBuffer = (uint8_t *)soundAllocFast(MP3_FILE_BUFFER_SIZE);
			mp3DecInfo = AllocateBuffers();
			pcmBuffer = (int16_t *)soundAllocFast(MP3_MAX_PCM_SAMPLES * sizeof(int16_t));
			if(!mp3File || (NULL == fileBuffer) || (NULL == mp3DecInfo) || (NULL == pcmBuffer))
			{
				Serial.print("! Failed to open MP3: ");
				Serial.println(fileName);
				close();
				byteCount = dataSize;
				finished = true;
				return;
			}
			mp3File.seek(dataOffset);
			Serial.print("Open: ");
			Serial.print(fileName);
			Serial.print(" (");
			Serial.print(sourceSampleRate);
			Serial.println(" Hz)");
			byteCount = 0;
			fileBufferLength = 0;
			fileBufferPosition = 0;
			pcmLength = 0;
			pcmPosition = 0;
			samplesSkipped = 0;
			samplesEmitted = 0;
			leadSilenceTrimmed = false;
			resetResampler();
		}
		void rewind(void)
		{
			if(!mp3File || (NULL == fileBuffer) || (NULL == mp3DecInfo) || (NULL == pcmBuffer))
			{
				open();
				return;
			}
			mp3File.seek(dataOffset);
			FreeBuffers(mp3DecInfo);
			mp3DecInfo = AllocateBuffers();
			if(NULL == mp3DecInfo)
			{
				close();
				byteCount = dataSize;
				finished = true;
				return;
			}
			Serial.print("Rewind: ");
			Serial.print(fileName);
			Serial.print(" (");
			Serial.print(sourceSampleRate);
			Serial.println(" Hz)");
			byteCount = 0;
			fileBufferLength = 0;
			fileBufferPosition = 0;
			pcmLength = 0;
			pcmPosition = 0;
			samplesSkipped = 0;
			samplesEmitted = 0;
			leadSilenceTrimmed = false;
			resetResampler();
		}
	protected:
		size_t sourceAvailable(void)
		{
			if((maxOutputSamples > 0) && (samplesEmitted >= maxOutputSamples))
				return 0;
			size_t pcmAvailBytes = pcmSamplesAvailable() * 2;
			size_t unreadFileBytes = (dataSize > byteCount) ? (dataSize - byteCount) : 0;
			size_t inBufAvail = fileBufferAvailable();
			if(pcmAvailBytes > 0)
				return(pcmAvailBytes + inBufAvail + unreadFileBytes);
			if(inBufAvail + unreadFileBytes >= 8)
				return(inBufAvail + unreadFileBytes);
			return 0;
		}
		bool getNextSourceSample(int16_t *sample)
		{
			if((maxOutputSamples > 0) && (samplesEmitted >= maxOutputSamples))
			{
				*sample = 0;
				return false;
			}

			while(true)
			{
				if(0 == pcmSamplesAvailable())
				{
					if(!decodeNextFrame())
					{
						*sample = 0;
						return false;
					}
				}
				else if(pcmPosition == (pcmLength >> 1))
				{
					// Refill file buffer midway through the decoded PCM frame so SD reads
					// and MP3 frame decompression do not happen on the same sample period
					refillFileBuffer();
				}

				int16_t s = pcmBuffer[pcmPosition++];

				// Trim leading encoder/decoder delay samples
				if(samplesSkipped < skipSamples)
				{
					samplesSkipped++;
					continue;
				}

				// For MP3s without a LAME/Lavc gapless header, trim any remaining near-zero
				// encoder startup delay (up to ~35 ms = 1536 samples) so loops don't dip
				if(!hasGaplessInfo && !leadSilenceTrimmed)
				{
					if((s > -16) && (s < 16) && (samplesSkipped < skipSamples + 1536))
					{
						samplesSkipped++;
						continue;
					}
					leadSilenceTrimmed = true;
				}

				samplesEmitted++;
				*sample = s;
				return true;
			}
		}
	public:
		void close(void)
		{
			if(mp3File)
			{
				mp3File.close();
			}
			if(NULL != fileBuffer)
			{
				free(fileBuffer);
				fileBuffer = NULL;
			}
			if(NULL != mp3DecInfo)
			{
				FreeBuffers(mp3DecInfo);
				mp3DecInfo = NULL;
			}
			if(NULL != pcmBuffer)
			{
				free(pcmBuffer);
				pcmBuffer = NULL;
			}
			pcmLength = 0;
			pcmPosition = 0;
			fileBufferLength = 0;
			fileBufferPosition = 0;
		}
};

class MemSound : public Sound
{
	const uint8_t *dataPtr;
	uint8_t soundNum;
	int16_t sampleValue;

	public:
		MemSound(uint8_t num, const uint8_t *sound, size_t numBytes, uint32_t sr)
		{
			soundNum = num;
			dataPtr = sound;
			dataSize = numBytes;
			configureSampleRate(sr);
		}
		~MemSound()
		{
			// No need to free dataPtr since it is const
		}
		void open(void)
		{
			Serial.print("Open: Internal ");
			Serial.println(soundNum);
			byteCount = 0;
			resetResampler();
		}
		void rewind(void)
		{
			Serial.print("Rewind: Internal ");
			Serial.println(soundNum);
			byteCount = 0;
			resetResampler();
		}
	protected:
		bool getNextSourceSample(int16_t *sample)
		{
			if(sourceAvailable() >= 2)
			{
				sampleValue = *((int16_t *)(dataPtr+byteCount));
				byteCount += 2;
				*sample = sampleValue;
				return true;
			}
			else
			{
				*sample = 0;
				return false;
			}
		}
	public:
		void close(void)
		{
			return;
		}
};
