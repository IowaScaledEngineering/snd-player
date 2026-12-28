/*************************************************************************
Title:    Sound Player
Authors:  Michael Petersen <railfan@drgw.net>
          Nathan D. Holmes <maverick@drgw.net>
File:     snd-player.ino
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

#include <FS.h>
#include <Preferences.h>
#include <vector>
#include <strings.h>
#include <errno.h>
#include "driver/i2s_std.h"
#include "driver/gpio.h"
#include "esp_task_wdt.h"
#include "esp_heap_caps.h"

#include "io.h"
#include "sd_compat.h"
#include "sound.h"
#include "audio.h"

// 3 sec watchdog 
#define TWDT_TIMEOUT_MS    3000

// Maximum seconds for random trigger intervals (keeps ms * 1000 + 1 <= INT32_MAX and rollover-safe)
#define RANDOM_TRIGGER_MAX_SECS  2000000UL

// Bit positions for inputs
#define VOL_UP_BUTTON   0x01
#define VOL_DN_BUTTON   0x02
#define EN1_INPUT       0x10
#define EN2_INPUT       0x20
#define EN3_INPUT       0x40
#define EN4_INPUT       0x80

uint8_t volumeStep = VOL_STEP_NOM;

bool restart = false;

uint32_t silenceDecisecsMax = 0;
uint32_t silenceDecisecsMin = 0;

Preferences preferences;

typedef enum
{
	MODE_ONESHOT,
	MODE_CONTINUOUS,
	MODE_BME,
} ConfigMode;

struct EventConfig {
	ConfigMode mode;
	bool shuffle;
	bool level;
	int32_t beginIndex;
	int32_t endIndex;
};

struct EventRandomConfig {
	bool enabled;
	uint32_t minSecs;
	uint32_t maxSecs;
	uint32_t holdMinSecs;
	uint32_t holdMaxSecs;
};

struct AudioFileInfo {
	uint32_t sampleRate;
	uint32_t dataSize;
	size_t dataStartPosition;
	uint16_t channels;
	uint32_t mp3EncDelay;
	uint32_t mp3EncPadding;
	uint32_t mp3TotalFrames;
	uint32_t mp3SamplesPerFrame;
};

typedef enum
{
	AMB_INIT,
	AMB_QUEUE,
	AMB_PLAY,
	AMB_SILENCE,
} AmbientState;

typedef enum
{
	EVT_IDLE,
	EVT_WAIT_FOR_END,
	EVT_CONTINUOUS_INIT,
	EVT_CONTINUOUS_RANDOM,
	EVT_CONTINUOUS_SAME,
	EVT_CONTINUOUS_WAIT,
	EVT_CONTINUOUS_MUTE,
	EVT_BME_BEGIN,
	EVT_BME_WAIT1,
	EVT_BME_MIDDLE,
	EVT_BME_WAIT2,
	EVT_BME_END,
	EVT_BME_WAIT3,
} EventState;

typedef enum
{
	RND_IDLE,
	RND_WAITING,
	RND_HOLDING,
	RND_PLAYING,
} RandomTriggerState;

struct EventRandomRuntime
{
	RandomTriggerState state;
	bool active;
	unsigned long timerStartMs;
	uint32_t waitDurationMs;
	unsigned long holdStartMs;
	uint32_t holdDurationMs;
};

struct EventRuntime
{
	EventState state;
	uint32_t sampleNum;
	uint32_t lastSampleNum;
};

struct AmbientRuntime
{
	AmbientState state;
	uint32_t lastSampleNum;
	uint32_t silenceDecisecs;
	unsigned long silenceStart;
	unsigned long silenceTick;
};

struct SoundLibrary
{
	std::vector<Sound *> ambientSounds;
	std::vector<Sound *> eventSounds[4];
	EventConfig ambientConfig;  // not used, kept for symmetry with scanSoundDirectory()
	EventConfig eventConfig[4];
	uint32_t eventOffDelayDecisecs[4];
	EventRandomConfig eventRandom[4];
	bool hasAmbient;
	bool hasEvents;
};

struct InputRuntime
{
	uint8_t inputStatus;
	uint8_t buttonsPressed;
	uint8_t oldButtonsPressed;
	unsigned long pressTime;
	uint32_t blinkCount;
	bool physEnable[4];
	bool enableInput[4];
	bool oldEnableInput[4];
	bool risingInput[4];
	unsigned long lastInputActiveTime[4];
	bool anyEnable;
};



uint8_t debounce(uint8_t debouncedState, uint8_t newInputs)
{
	static uint8_t clock_A = 0, clock_B = 0;
	uint8_t delta = newInputs ^ debouncedState; // Find all of the changes
	uint8_t changes;

	clock_A ^= clock_B; //Increment the counters
	clock_B  = ~clock_B;

	clock_A &= delta; //Reset the counters if no changes
	clock_B &= delta; //were detected.

	changes = ~((~delta) | clock_A | clock_B);
	debouncedState ^= changes;
	return(debouncedState);
}

char* rtrim(char* in)
{
	size_t len = strlen(in);
	if (0 == len)
		return in;
	char* endPtr = in + len - 1;
	while (endPtr >= in && isspace((unsigned char)*endPtr))
		*endPtr-- = 0;

	return in;
}

char* ltrim(char* in)
{
	char* startPtr = in;
	uint32_t bytesToMove = strlen(in);
	while(isspace((unsigned char)*startPtr))
		startPtr++;
	bytesToMove -= (startPtr - in);
	memmove(in, startPtr, bytesToMove);
	in[bytesToMove] = 0;
	return in;
}

bool configKeyValueSplit(char* key, uint32_t keySz, char* value, uint32_t valueSz, const char* configLine)
{
	char lineBuffer[256];
	char* separatorPtr = NULL;
	char* lineBufferPtr = NULL;
	uint32_t bytesToCopy;

	if ((0 == keySz) || (0 == valueSz))
		return false;

	separatorPtr = strchr(configLine, '=');
	if (NULL == separatorPtr)
		return false;

	memset(key, 0, keySz);
	memset(value, 0, valueSz);

	// Copy the part that's eligible to be a key into the line buffer
	bytesToCopy = separatorPtr - configLine;
	if (bytesToCopy > sizeof(lineBuffer) - 1)
		bytesToCopy = sizeof(lineBuffer) - 1;
	memset(lineBuffer, 0, sizeof(lineBuffer));
	strncpy(lineBuffer, configLine, bytesToCopy);

	lineBufferPtr = ltrim(rtrim(lineBuffer));
	if (0 == strlen(lineBufferPtr) || '#' == lineBufferPtr[0])
		return false;

	strncpy(key, lineBufferPtr, keySz - 1);

	memset(lineBuffer, 0, sizeof(lineBuffer));
	strncpy(lineBuffer, separatorPtr + 1, sizeof(lineBuffer) - 1);
	// Strip any inline '#' comment from value
	char* commentPtr = strchr(lineBuffer, '#');
	if (NULL != commentPtr)
		*commentPtr = 0;
	lineBufferPtr = ltrim(rtrim(lineBuffer));
	if (0 == strlen(lineBufferPtr))
	{
		memset(key, 0, keySz);
		return false;
	}
	strncpy(value, lineBufferPtr, valueSz - 1);
	return true;
}


void printMemoryUsage(void)
{
	Serial.printf("\n[SYS]: stack: %u heap: %u\n\n", uxTaskGetStackHighWaterMark(NULL), xPortGetFreeHeapSize());
}


#ifdef WRAP_TINYUSB_STRING_DESC
extern "C" uint8_t __real_tinyusb_add_string_descriptor(const char *str);
extern "C" uint8_t __wrap_tinyusb_add_string_descriptor(const char *str)
{
	if((NULL != str) && (0 == strcmp(str, "TinyUSB CDC")))
	{
		return __real_tinyusb_add_string_descriptor(USB_PRODUCT);
	}
	return __real_tinyusb_add_string_descriptor(str);
}
#endif

hw_timer_t * timer = NULL;
volatile bool timerTick = false;

void IRAM_ATTR tickTimer(void)
{
	timerTick = true;
}

void setup()
{
	// Keep allocations up to 32 KB (including Helix MP3 decoder buffers) in fast internal SRAM
	// instead of QSPI PSRAM (default threshold is 4 KB) so multi-stream MP3 decode doesn't thrash cache
	heap_caps_malloc_extmem_enable(32768);

	// Open serial communications and wait for port to open:
	Serial.begin();

	pinMode(SDDET, INPUT_PULLUP);

	pinMode(VOLDN, INPUT_PULLUP);
	pinMode(VOLUP, INPUT_PULLUP);

	pinMode(LEDA, OUTPUT);
	pinMode(LEDB, OUTPUT);
	gpio_set_level(LEDA, 0);
	gpio_set_level(LEDB, 0);

	pinMode(EN1, INPUT_PULLUP);
	pinMode(EN2, INPUT_PULLUP);
	pinMode(EN3, INPUT_PULLUP);
	pinMode(EN4, INPUT_PULLUP);

	pinMode(AUX1, OUTPUT);
	pinMode(AUX2, OUTPUT);
	pinMode(AUX3, OUTPUT);
	pinMode(AUX4, OUTPUT);
	pinMode(AUX5, OUTPUT);

	esp_task_wdt_config_t twdt_config = {
		.timeout_ms = TWDT_TIMEOUT_MS,
		.idle_core_mask = (1 << CONFIG_FREERTOS_NUMBER_OF_CORES) - 1,    // Bitmask of all cores
		.trigger_panic = false,
	};
	esp_task_wdt_init(&twdt_config);
    	esp_task_wdt_add(NULL); //add current thread to WDT watch
	esp_task_wdt_reset();

	// Open NVS preferences namespace once at startup
	preferences.begin("soundplayer", false);

	timer = timerBegin(1000000);                  // 1MHz = 1us
	timerAttachInterrupt(timer, &tickTimer);
	timerAlarm(timer, 10000, true, 0);            // 1us * 10000 = 10ms, autoreload, unlimited reloads
}


bool validateWavFile(File *wavFile, struct AudioFileInfo *audioInfo)
{
	const char *fileName;
	size_t fileNameLength;
	uint16_t channels;
	uint16_t bitsPerSample;
	uint32_t sampleRate;
	uint32_t wavDataSize;

	fileName = wavFile->name();
	fileNameLength = strlen(fileName);
	if(fileNameLength < 5)
		return false;  // Filename too short (x.wav = min 5 chars)
	const char *extension = &fileName[strlen(fileName)-4];
	if(strcasecmp(extension, ".wav"))
	{
		return false;  // Not a wav file (by extension anyway)
	}
	
	if(!wavFile->find("fmt "))  // Includes trailing space
	{
		Serial.print("! No fmt section: ");
		Serial.println(fileName);
		return false;
	}

	wavFile->seek(wavFile->position() + 6);  // Seek to number of channels
	wavFile->read((uint8_t*)&channels, 2);  // Read channels - WAV is little endian, only works if uC is also little endian
	audioInfo->channels = channels;

	if((1 != channels) && (2 != channels))
	{
		Serial.print("! Invalid channel count: ");
		Serial.println(fileName);
		return false;
	}

	wavFile->read((uint8_t*)&sampleRate, 4);  // Read sample rate - WAV is little endian, only works if uC is also little endian
	audioInfo->sampleRate = sampleRate;

	if(!Sound::isValidSampleRate(sampleRate))
	{
		Serial.print("! Incorrect sample rate: ");
		Serial.println(fileName);
		return false;
	}

	wavFile->seek(wavFile->position() + 6);  // Seek to bits per sample
	wavFile->read((uint8_t*)&bitsPerSample, 2);	// Read bits per sample - WAV is little endian, only works if uC is also little endian

	if(16 != bitsPerSample)
	{
		Serial.print("! Not 16-bit: ");
		Serial.println(fileName);
		return false;
	}

	if(!wavFile->find("data"))
	{
		Serial.print("! No data section: ");
		Serial.println(fileName);
		return false;
	}

	wavFile->read((uint8_t*)&wavDataSize, 4);	// Read data size - WAV is little endian, only works if uC is also little endian
	audioInfo->dataSize = wavDataSize;
	// Actual data is now the current position
	
	audioInfo->dataStartPosition = wavFile->position();
	return true;
}

bool validateMp3File(File *mp3File, struct AudioFileInfo *mp3Data)
{
	const char *fileName = mp3File->name();
	size_t fileNameLength = strlen(fileName);
	if(fileNameLength < 5)
		return false;  // Filename too short (x.mp3 = min 5 chars)
	const char *extension = &fileName[fileNameLength - 4];
	if(strcasecmp(extension, ".mp3"))
		return false;  // Not an mp3 file

	size_t fileSize = mp3File->size();
	if(fileSize < 16)
	{
		Serial.print("! Invalid MP3 file: ");
		Serial.println(fileName);
		return false;
	}

	// Skip any leading ID3v2 tags
	size_t pos = 0;
	uint8_t id3Header[10];
	while(pos + 10 <= fileSize)
	{
		mp3File->seek(pos);
		if(10 != mp3File->read(id3Header, 10))
			break;
		if(('I' == id3Header[0]) && ('D' == id3Header[1]) && ('3' == id3Header[2]) &&
		   (0xFF != id3Header[3]) && (0xFF != id3Header[4]) &&
		   (0 == ((id3Header[6] | id3Header[7] | id3Header[8] | id3Header[9]) & 0x80)))
		{
			uint32_t tagSize = ((uint32_t)(id3Header[6] & 0x7F) << 21) |
			                   ((uint32_t)(id3Header[7] & 0x7F) << 14) |
			                   ((uint32_t)(id3Header[8] & 0x7F) << 7) |
			                   (uint32_t)(id3Header[9] & 0x7F);
			pos += 10 + tagSize;
			if(id3Header[5] & 0x10)
				pos += 10;  // ID3v2 footer
		}
		else
		{
			break;
		}
	}

	// Exclude trailing 128-byte ID3v1 tag if present
	size_t endPos = fileSize;
	if(endPos >= pos + 128)
	{
		uint8_t tag[3];
		mp3File->seek(endPos - 128);
		if((3 == mp3File->read(tag, 3)) && ('T' == tag[0]) && ('A' == tag[1]) && ('G' == tag[2]))
		{
			endPos -= 128;
		}
	}

	// Search for the first valid MP3 Layer III frame
	uint8_t scanBuf[512];
	size_t scanLimit = pos + 16384;
	if(scanLimit > endPos)
		scanLimit = endPos;

	size_t searchPos = pos;
	while(searchPos + 4 <= scanLimit)
	{
		esp_task_wdt_reset();
		mp3File->seek(searchPos);
		size_t toRead = scanLimit - searchPos;
		if(toRead > sizeof(scanBuf))
			toRead = sizeof(scanBuf);
		size_t bytesRead = mp3File->read(scanBuf, toRead);
		if(bytesRead < 4)
			break;

		for(size_t i = 0; i + 4 <= bytesRead; i++)
		{
			uint32_t sr = 0, frameSize = 0, sideInfoSize = 0;
			MPEGVersion ver = MPEG1;
			if(SdMp3Sound::parseHeader(&scanBuf[i], &sr, &frameSize, &sideInfoSize, &ver))
			{
				size_t candidatePos = searchPos + i;
				bool valid = false;

				if(candidatePos + frameSize + 4 <= endPos)
				{
					uint8_t nextHdr[4];
					uint32_t nextSr = 0, nextFrameSize = 0, nextSideInfo = 0;
					MPEGVersion nextVer = MPEG1;
					mp3File->seek(candidatePos + frameSize);
					if((4 == mp3File->read(nextHdr, 4)) &&
					   SdMp3Sound::parseHeader(nextHdr, &nextSr, &nextFrameSize, &nextSideInfo, &nextVer) &&
					   (nextSr == sr) && (nextVer == ver))
					{
						valid = true;
					}
				}
				else if(candidatePos + frameSize == endPos)
				{
					valid = true;
				}

				if(valid)
				{
					mp3Data->mp3EncDelay = 0;
					mp3Data->mp3EncPadding = 0;
					mp3Data->mp3TotalFrames = 0;
					mp3Data->mp3SamplesPerFrame = (MPEG1 == ver) ? 1152 : 576;

					// Check if the first frame is a Xing / Info / VBRI metadata frame,
					// parse LAME/Lavc gapless delay & padding if present, and skip the header frame
					if(candidatePos + frameSize < endPos)
					{
						uint8_t vbrBuf[256];
						size_t checkLen = (frameSize < sizeof(vbrBuf)) ? frameSize : sizeof(vbrBuf);
						mp3File->seek(candidatePos);
						if(checkLen == mp3File->read(vbrBuf, checkLen))
						{
							size_t fhBytes = ((~vbrBuf[1]) & 0x01) ? 6 : 4;
							size_t xingOffset = fhBytes + sideInfoSize;
							bool isVbrHeader = false;
							if((xingOffset + 8 <= checkLen) &&
							   ((0 == memcmp(&vbrBuf[xingOffset], "Xing", 4)) ||
							    (0 == memcmp(&vbrBuf[xingOffset], "Info", 4))))
							{
								isVbrHeader = true;
								uint32_t xingFlags = ((uint32_t)vbrBuf[xingOffset + 4] << 24) |
								                     ((uint32_t)vbrBuf[xingOffset + 5] << 16) |
								                     ((uint32_t)vbrBuf[xingOffset + 6] << 8) |
								                     (uint32_t)vbrBuf[xingOffset + 7];
								size_t p = xingOffset + 8;
								if((xingFlags & 0x01) && (p + 4 <= checkLen))
								{
									mp3Data->mp3TotalFrames = ((uint32_t)vbrBuf[p] << 24) |
									                          ((uint32_t)vbrBuf[p + 1] << 16) |
									                          ((uint32_t)vbrBuf[p + 2] << 8) |
									                          (uint32_t)vbrBuf[p + 3];
									p += 4;
								}
								if(xingFlags & 0x02) p += 4;    // Bytes field
								if(xingFlags & 0x04) p += 100;  // TOC field
								if(xingFlags & 0x08) p += 4;    // Quality / VBR scale

								// Parse 36-byte LAME / Lavc / Lavf Info tag for gapless enc_delay & enc_padding
								if((p + 24 <= checkLen) &&
								   ((0 == memcmp(&vbrBuf[p], "LAME", 4)) ||
								    (0 == memcmp(&vbrBuf[p], "Lavc", 4)) ||
								    (0 == memcmp(&vbrBuf[p], "Lavf", 4))))
								{
									mp3Data->mp3EncDelay = ((uint32_t)vbrBuf[p + 21] << 4) | (vbrBuf[p + 22] >> 4);
									mp3Data->mp3EncPadding = (((uint32_t)vbrBuf[p + 22] & 0x0F) << 8) | vbrBuf[p + 23];
								}
							}
							else if((40 <= checkLen) && (0 == memcmp(&vbrBuf[36], "VBRI", 4)))
							{
								isVbrHeader = true;
							}
							if(isVbrHeader)
							{
								candidatePos += frameSize;
							}
						}
					}

					mp3Data->sampleRate = sr;
					mp3Data->dataStartPosition = candidatePos;
					mp3Data->dataSize = endPos - candidatePos;
					return true;
				}
			}
		}

		if(bytesRead < sizeof(scanBuf))
			break;
		searchPos += bytesRead - 3;
	}

	Serial.print("! Invalid MP3 file: ");
	Serial.println(fileName);
	return false;
}

void scanSoundDirectory(File *rootDir, String dirName, std::vector<Sound *> *soundsVector, EventConfig *config)
{
	File entry;
	AudioFileInfo audioInfo;

	while(true)
	{
		esp_task_wdt_reset();
		entry = rootDir->openNextFile();

		if (!entry)
		{
			break;	// No more files
		}
		if(entry.isDirectory())
		{
			Serial.print("	Skipping directory: ");
			Serial.println(entry.name());
		}
		else
		{
			const char *fileName = entry.name();
			if('/' == fileName[0])
				fileName++;
			size_t fileNameLength = strlen(fileName);
			const char *extension = (fileNameLength >= 5) ? &fileName[fileNameLength - 4] : "";

			// One Shot Mode: No option file
			// Beginning-Middle-End Mode: bme.opt
			// Continuous Mode: continuous.opt (optional: shuffle.opt, level.opt)
			if(0 == strcasecmp(fileName, "bme.opt"))
			{
				config->mode = MODE_BME;
			}
			else if(0 == strcasecmp(fileName, "continuous.opt"))
			{
				config->mode = MODE_CONTINUOUS;
			}
			else if(0 == strcasecmp(fileName, "shuffle.opt"))
			{
				config->shuffle = true;
			}
			else if(0 == strcasecmp(fileName, "level.opt"))
			{
				config->level = true;
			}
			else if(0 == strcasecmp(extension, ".wav"))
			{
				if(validateWavFile(&entry, &audioInfo))
				{
					String fullFileName = dirName + fileName;

					Serial.print("+ Adding ");
					Serial.print(fullFileName);
					Serial.print(" (");
					Serial.print(audioInfo.sampleRate);
					Serial.print(",");
					Serial.print(audioInfo.dataSize);
					Serial.print(",");
					Serial.print(audioInfo.dataStartPosition);
					Serial.print(")");

					if(!strcasecmp(fileName, "begin.wav"))
					{
						config->beginIndex = soundsVector->size();   // Current size will be index of the newly pushed object below
						Serial.print(" - BME BEGIN");
					}
					else if(!strcasecmp(fileName, "end.wav"))
					{
						config->endIndex = soundsVector->size();   // Current size will be index of the newly pushed object below
						Serial.print(" - BME END");
					}

					Serial.println("");

					soundsVector->push_back(new SdSound(fullFileName.c_str(), audioInfo.dataSize, audioInfo.dataStartPosition, audioInfo.sampleRate, audioInfo.channels));
				}
			}
			else if(0 == strcasecmp(extension, ".mp3"))
			{
				if(validateMp3File(&entry, &audioInfo))
				{
					String fullFileName = dirName + fileName;

					Serial.print("+ Adding ");
					Serial.print(fullFileName);
					Serial.print(" (");
					Serial.print(audioInfo.sampleRate);
					Serial.print(",");
					Serial.print(audioInfo.dataSize);
					Serial.print(",");
					Serial.print(audioInfo.dataStartPosition);
					Serial.print(")");

					if(!strcasecmp(fileName, "begin.mp3"))
					{
						config->beginIndex = soundsVector->size();   // Current size will be index of the newly pushed object below
						Serial.print(" - BME BEGIN");
					}
					else if(!strcasecmp(fileName, "end.mp3"))
					{
						config->endIndex = soundsVector->size();   // Current size will be index of the newly pushed object below
						Serial.print(" - BME END");
					}

					if(audioInfo.mp3TotalFrames > 0)
					{
						Serial.print(" [gapless d=");
						Serial.print(audioInfo.mp3EncDelay);
						Serial.print(" p=");
						Serial.print(audioInfo.mp3EncPadding);
						Serial.print(" f=");
						Serial.print(audioInfo.mp3TotalFrames);
						Serial.print("]");
					}

					Serial.println("");

					soundsVector->push_back(new SdMp3Sound(fullFileName.c_str(), audioInfo.dataSize, audioInfo.dataStartPosition, audioInfo.sampleRate,
					                                       audioInfo.mp3EncDelay, audioInfo.mp3EncPadding, audioInfo.mp3TotalFrames, audioInfo.mp3SamplesPerFrame));
				}
			}
			else if(fileNameLength >= 5)
			{
				Serial.print("	Ignoring: ");
				Serial.println(fileName);
			}
		}
		entry.close();
	}
}


static uint32_t pickRandomSoundIndex(size_t count, uint32_t lastIdx, bool printRetryStar)
{
	uint32_t idx = random(0, count);
	if(count > 2)
	{
		// With three or more sounds, don't repeat the last one
		while(idx == lastIdx)
		{
			esp_task_wdt_reset();
			idx = random(0, count);
			if(printRetryStar)
				Serial.println("*");
		}
	}
	return idx;
}


static int32_t pickBmeMiddleSound(const std::vector<Sound *> &sounds, const EventConfig &cfg)
{
	uint32_t middleCount = 0;
	for(uint32_t idx = 0; idx < sounds.size(); idx++)
	{
		if(((int32_t)idx != cfg.beginIndex) && ((int32_t)idx != cfg.endIndex))
			middleCount++;
	}
	if(0 == middleCount)
		return -1;

	uint32_t pick = random(0, middleCount);
	uint32_t seen = 0;
	for(uint32_t idx = 0; idx < sounds.size(); idx++)
	{
		if(((int32_t)idx == cfg.beginIndex) || ((int32_t)idx == cfg.endIndex))
			continue;
		if(seen == pick)
			return (int32_t)idx;
		seen++;
	}
	return -1;
}


static bool parseUint32Seconds(const char **p, uint32_t *outVal)
{
	const char *s = *p;
	while(*s && isspace((unsigned char)*s))
		s++;
	if(!isdigit((unsigned char)*s))
		return false;

	errno = 0;
	char *endPtr = NULL;
	unsigned long val = strtoul(s, &endPtr, 10);
	if(endPtr == s)
		return false;
	if((ERANGE == errno) || (val > RANDOM_TRIGGER_MAX_SECS))
		val = RANDOM_TRIGGER_MAX_SECS;

	while(*endPtr && isspace((unsigned char)*endPtr))
		endPtr++;

	*outVal = (uint32_t)val;
	*p = endPtr;
	return true;
}


// Parses: <min>,<max>[,<hold>[,<holdMax>]] (all values in whole seconds)
static bool parseEventRandomConfig(const char *valueStr, EventRandomConfig &cfg)
{
	uint32_t vals[4] = {0, 0, 0, 0};
	uint8_t count = 0;
	const char *p = valueStr;

	while(count < 4)
	{
		if(!parseUint32Seconds(&p, &vals[count]))
			return false;
		count++;

		if('\0' == *p)
			break;
		if(',' != *p)
			return false;
		p++;
		if(4 == count)
			return false;  // Trailing comma or extra values
	}

	if(count < 2)
		return false;

	uint32_t minSecs = vals[0];
	uint32_t maxSecs = vals[1];
	if(minSecs > maxSecs)
	{
		uint32_t tmp = minSecs;
		minSecs = maxSecs;
		maxSecs = tmp;
	}

	if(0 == maxSecs)
	{
		cfg = {false, 0, 0, 0, 0};
		return true;
	}

	uint32_t holdMinSecs = 0;
	uint32_t holdMaxSecs = 0;
	if(3 == count)
	{
		holdMinSecs = vals[2];
		holdMaxSecs = vals[2];
	}
	else if(4 == count)
	{
		holdMinSecs = vals[2];
		holdMaxSecs = vals[3];
		if(holdMinSecs > holdMaxSecs)
		{
			uint32_t tmp = holdMinSecs;
			holdMinSecs = holdMaxSecs;
			holdMaxSecs = tmp;
		}
	}

	cfg.enabled = true;
	cfg.minSecs = minSecs;
	cfg.maxSecs = maxSecs;
	cfg.holdMinSecs = holdMinSecs;
	cfg.holdMaxSecs = holdMaxSecs;
	return true;
}


static uint32_t pickRandomDurationMs(uint32_t minSecs, uint32_t maxSecs)
{
	uint32_t minMs = minSecs * 1000UL;
	uint32_t maxMs = maxSecs * 1000UL;
	if(maxMs > minMs)
	{
		return (uint32_t)random((long)minMs, (long)maxMs + 1L);
	}
	return minMs;
}


static void initSoundLibrary(SoundLibrary &lib)
{
	lib.hasAmbient = false;
	lib.hasEvents = false;
	lib.ambientConfig = {MODE_ONESHOT, false, false, -1, -1};
	for(uint8_t i = 0; i < 4; i++)
	{
		lib.eventConfig[i] = {MODE_ONESHOT, false, false, -1, -1};
		lib.eventOffDelayDecisecs[i] = 0;
		lib.eventRandom[i] = {false, 0, 0, 0, 0};
	}
}


static void cleanupSoundLibrary(SoundLibrary &lib)
{
	for(size_t i = 0; i < lib.ambientSounds.size(); i++)
	{
		delete lib.ambientSounds[i];
	}
	lib.ambientSounds.clear();

	for(uint8_t ch = 0; ch < 4; ch++)
	{
		for(size_t i = 0; i < lib.eventSounds[ch].size(); i++)
		{
			delete lib.eventSounds[ch][i];
		}
		lib.eventSounds[ch].clear();
	}
}


static void loadConfigFile(SoundLibrary &lib)
{
	File f = sdFS().open("/config.txt");
	if(!f)
		return;

	while(f.available())
	{
		char keyStr[128];
		char valueStr[128];
		if(!configKeyValueSplit(keyStr, sizeof(keyStr), valueStr, sizeof(valueStr), f.readStringUntil('\n').c_str()))
			continue;

		if(0 == strcasecmp(keyStr, "silenceMax"))
		{
			silenceDecisecsMax = atoi(valueStr);
		}
		else if(0 == strcasecmp(keyStr, "silenceMin"))
		{
			silenceDecisecsMin = atoi(valueStr);
		}
		else if(0 == strcasecmp(keyStr, "volumeUp"))
		{
			audioSetVolumeUpCoef(atoi(valueStr));
		}
		else if(0 == strcasecmp(keyStr, "volumeDown"))
		{
			audioSetVolumeDownCoef(atoi(valueStr));
		}
		else if(0 == strcasecmp(keyStr, "ambientVolume"))
		{
			audioChannelSetLevel(AUDIO_CHANNEL_AMBIENT, (uint8_t)constrain(atoi(valueStr), 0, 100));
		}
		else if(0 == strcasecmp(keyStr, "event1Volume"))
		{
			audioChannelSetLevel(0, (uint8_t)constrain(atoi(valueStr), 0, 100));
		}
		else if(0 == strcasecmp(keyStr, "event2Volume"))
		{
			audioChannelSetLevel(1, (uint8_t)constrain(atoi(valueStr), 0, 100));
		}
		else if(0 == strcasecmp(keyStr, "event3Volume"))
		{
			audioChannelSetLevel(2, (uint8_t)constrain(atoi(valueStr), 0, 100));
		}
		else if(0 == strcasecmp(keyStr, "event4Volume"))
		{
			audioChannelSetLevel(3, (uint8_t)constrain(atoi(valueStr), 0, 100));
		}
		else if(0 == strcasecmp(keyStr, "event1OffDelay"))
		{
			int val = atoi(valueStr);
			lib.eventOffDelayDecisecs[0] = (val > 0) ? (uint32_t)val : 0;
		}
		else if(0 == strcasecmp(keyStr, "event2OffDelay"))
		{
			int val = atoi(valueStr);
			lib.eventOffDelayDecisecs[1] = (val > 0) ? (uint32_t)val : 0;
		}
		else if(0 == strcasecmp(keyStr, "event3OffDelay"))
		{
			int val = atoi(valueStr);
			lib.eventOffDelayDecisecs[2] = (val > 0) ? (uint32_t)val : 0;
		}
		else if(0 == strcasecmp(keyStr, "event4OffDelay"))
		{
			int val = atoi(valueStr);
			lib.eventOffDelayDecisecs[3] = (val > 0) ? (uint32_t)val : 0;
		}
		else if(0 == strcasecmp(keyStr, "event1SelfTrigger"))
		{
			if(!parseEventRandomConfig(valueStr, lib.eventRandom[0]))
			{
				Serial.print("! Invalid event1SelfTrigger: ");
				Serial.println(valueStr);
			}
		}
		else if(0 == strcasecmp(keyStr, "event2SelfTrigger"))
		{
			if(!parseEventRandomConfig(valueStr, lib.eventRandom[1]))
			{
				Serial.print("! Invalid event2SelfTrigger: ");
				Serial.println(valueStr);
			}
		}
		else if(0 == strcasecmp(keyStr, "event3SelfTrigger"))
		{
			if(!parseEventRandomConfig(valueStr, lib.eventRandom[2]))
			{
				Serial.print("! Invalid event3SelfTrigger: ");
				Serial.println(valueStr);
			}
		}
		else if(0 == strcasecmp(keyStr, "event4SelfTrigger"))
		{
			if(!parseEventRandomConfig(valueStr, lib.eventRandom[3]))
			{
				Serial.print("! Invalid event4SelfTrigger: ");
				Serial.println(valueStr);
			}
		}
	}

	f.close();
}


static void loadSoundLibrary(SoundLibrary &lib)
{
	File rootDir;

	esp_task_wdt_reset();
	if((rootDir = sdFS().open("/ambient")))
	{
		if(rootDir.isDirectory())
		{
			Serial.println("\nFound ambient directory");
			scanSoundDirectory(&rootDir, "ambient/", &lib.ambientSounds, &lib.ambientConfig);
			if(lib.ambientSounds.size() > 0)
			{
				lib.hasAmbient = true;
			}
		}
		rootDir.close();
	}

	// Always scan event1..event4 directories (supports hybrid ambient + polyphonic events)
	for(uint8_t i = 0; i < 4; i++)
	{
		esp_task_wdt_reset();
		char rootDirectory[8] = "/event_";  // SD.open needs preceding slash
		rootDirectory[6] = '1' + i;
		char directoryName[8] = "event_/";  // filename needs trailing slash
		directoryName[5] = '1' + i;
		if((rootDir = sdFS().open(rootDirectory)))
		{
			if(rootDir.isDirectory())
			{
				scanSoundDirectory(&rootDir, directoryName, &lib.eventSounds[i], &lib.eventConfig[i]);
			}
			rootDir.close();
		}
	}
	lib.hasEvents = (lib.eventSounds[0].size() > 0) || (lib.eventSounds[1].size() > 0) ||
	                (lib.eventSounds[2].size() > 0) || (lib.eventSounds[3].size() > 0);

	// Fallback: if no sounds were found in /ambient or /event1..4, treat WAV/MP3 files in / as ambient
	if(!lib.hasAmbient && !lib.hasEvents)
	{
		esp_task_wdt_reset();
		if((rootDir = sdFS().open("/")))
		{
			if(rootDir.isDirectory())
			{
				Serial.println("\nNo sounds in ambient/event folders; scanning root directory as ambient");
				scanSoundDirectory(&rootDir, "", &lib.ambientSounds, &lib.ambientConfig);
				if(lib.ambientSounds.size() > 0)
				{
					lib.hasAmbient = true;
				}
			}
			else
			{
				Serial.println("! Root path / is not a directory");
			}
			rootDir.close();
		}
		else
		{
			Serial.println("! Failed to open root directory /");
		}
	}
}


static void printStartupSummary(const SoundLibrary &lib)
{
	Serial.println("");

	if(lib.hasAmbient && lib.hasEvents)
	{
		Serial.println("Mode: Polyphonic Ambient + Event");
	}
	else if(lib.hasAmbient)
	{
		Serial.println("Mode: Ambient Only (input-gated)");
	}
	else if(lib.hasEvents)
	{
		Serial.println("Mode: Polyphonic Event");
	}

	if(lib.hasEvents)
	{
		for(uint8_t i = 0; i < 4; i++)
		{
			Serial.print("Event ");
			Serial.print(i + 1);
			Serial.print(" Mode: ");
			switch(lib.eventConfig[i].mode)
			{
				case MODE_ONESHOT:
					Serial.println("One Shot");
					break;
				case MODE_CONTINUOUS:
					Serial.print("Continuous");
					if(lib.eventConfig[i].level)
						Serial.print(" Level");
					if(lib.eventConfig[i].shuffle)
						Serial.print(" Shuffle");
					Serial.println("");
					break;
				case MODE_BME:
					Serial.println("Beginning-Middle-End");
					break;
			}
		}
	}

	Serial.print("\n");

	// Print configuration values
	Serial.print("Volume: ");
	Serial.println(volumeStep);
	Serial.print("Silence Max: ");
	Serial.print(silenceDecisecsMax/10.0, 1);
	Serial.println("s");
	Serial.print("Silence Min: ");
	Serial.print(silenceDecisecsMin/10.0, 1);
	Serial.println("s");
	Serial.print("Volume Up Coef: ");
	Serial.println(audioGetVolumeUpCoef());
	Serial.print("Volume Down Coef: ");
	Serial.println(audioGetVolumeDownCoef());
	Serial.print("Ambient Level: ");
	Serial.print(audioChannelGetLevel(AUDIO_CHANNEL_AMBIENT));
	Serial.println("%");
	for(uint8_t i = 0; i < 4; i++)
	{
		Serial.print("Event ");
		Serial.print(i + 1);
		Serial.print(" Level: ");
		Serial.print(audioChannelGetLevel(i));
		Serial.print("%, Off Delay: ");
		Serial.print(lib.eventOffDelayDecisecs[i]/10.0, 1);
		Serial.print("s, Self Trigger: ");
		if(lib.eventRandom[i].enabled)
		{
			Serial.print(lib.eventRandom[i].minSecs);
			Serial.print("-");
			Serial.print(lib.eventRandom[i].maxSecs);
			Serial.print("s");
			if(lib.eventRandom[i].holdMaxSecs > 0)
			{
				Serial.print(" (Hold ");
				Serial.print(lib.eventRandom[i].holdMinSecs);
				if(lib.eventRandom[i].holdMaxSecs != lib.eventRandom[i].holdMinSecs)
				{
					Serial.print("-");
					Serial.print(lib.eventRandom[i].holdMaxSecs);
				}
				Serial.print("s)");
			}
			Serial.println("");
		}
		else
		{
			Serial.println("Off");
		}
	}

	Serial.println("");
}


static void blinkStartupReady(void)
{
	// Two sets of fast double blinks on blue LED
	for(uint8_t i = 0; i < 2; i++)
	{
		gpio_set_level(LEDA, 1); delay(100); gpio_set_level(LEDA, 0); delay(100);
		gpio_set_level(LEDA, 1); delay(100); gpio_set_level(LEDA, 0); delay((0 == i) ? 350 : 250);
		esp_task_wdt_reset();
	}
}


static void waitForSdCardInsert(unsigned long *sdDetectTime)
{
	// Blink blue / orange until an SD card is continuously inserted for 500ms
	while(1)
	{
		gpio_set_level(LEDA, 1); delay(250); gpio_set_level(LEDA, 0);
		esp_task_wdt_reset();
		gpio_set_level(LEDB, 1); delay(250); gpio_set_level(LEDB, 0);
		esp_task_wdt_reset();
		if(0 == gpio_get_level(SDDET))
		{
			if(millis() - *sdDetectTime >= 500)  // Need 500ms of continuous insertion
			{
				Serial.println("SD Card Inserted");
				restart = true;
				break;
			}
		}
		else
		{
			*sdDetectTime = millis();
		}
	}
}


static uint8_t readHardwareInputs(void)
{
	uint8_t status = 0;
	if(!gpio_get_level(VOLUP)) status |= VOL_UP_BUTTON;
	if(!gpio_get_level(VOLDN)) status |= VOL_DN_BUTTON;
	if(!gpio_get_level(EN1))   status |= EN1_INPUT;
	if(!gpio_get_level(EN2))   status |= EN2_INPUT;
	if(!gpio_get_level(EN3))   status |= EN3_INPUT;
	if(!gpio_get_level(EN4))   status |= EN4_INPUT;
	return status;
}


static void updateVolumeControls(InputRuntime &in)
{
	// Turn off volume LED after hold duration
	uint16_t ledHoldTime;
	switch(volumeStep)
	{
		case 0:
		case VOL_STEP_MAX:
			ledHoldTime = 50;
			break;
		case VOL_STEP_NOM:
			ledHoldTime = 1000;
			break;
		default:
			ledHoldTime = 100;
			break;
	}
	if(millis() - in.pressTime >= ledHoldTime)
	{
		gpio_set_level(LEDB, 0);
	}

	if((0 == volumeStep) || (VOL_STEP_MAX == volumeStep))
	{
		if((millis() - in.pressTime >= (unsigned long)(2 * ledHoldTime)) && (in.blinkCount < 4))
		{
			in.pressTime = millis();  // Trigger another blink
			gpio_set_level(LEDB, 1);
			in.blinkCount++;
		}
	}

	// Find rising edge of volume up button
	if((in.buttonsPressed ^ in.oldButtonsPressed) & (in.buttonsPressed & VOL_UP_BUTTON))
	{
		in.pressTime = millis();
		if(volumeStep < VOL_STEP_MAX)
		{
			volumeStep++;
			audioSetVolumeStep(volumeStep);
			preferences.putUChar("volume", volumeStep);
		}
		Serial.print("Vol Up: ");
		Serial.println(volumeStep);
		gpio_set_level(LEDB, 1);
		in.blinkCount = 0;
	}

	// Find rising edge of volume down button
	if((in.buttonsPressed ^ in.oldButtonsPressed) & (in.buttonsPressed & VOL_DN_BUTTON))
	{
		in.pressTime = millis();
		if(volumeStep > 0)
		{
			volumeStep--;
			audioSetVolumeStep(volumeStep);
			preferences.putUChar("volume", volumeStep);
		}
		Serial.print("Vol Dn: ");
		Serial.println(volumeStep);
		gpio_set_level(LEDB, 1);
		in.blinkCount = 0;
	}

	in.oldButtonsPressed = in.buttonsPressed;
}


static void handleSerialCommands(void)
{
	if(Serial.available() > 0)
	{
		uint8_t serialChar = Serial.read();
		switch(serialChar)
		{
			case 'q':
				restart = true;
				break;
			case '~':
				Serial.print("Clearing preferences...");
				preferences.clear();
				break;
		}
	}
}


static void scheduleNextRandomTrigger(uint8_t ch, EventRandomRuntime &rnd, const EventRandomConfig &cfg, unsigned long nowMs)
{
	rnd.waitDurationMs = pickRandomDurationMs(cfg.minSecs, cfg.maxSecs);
	rnd.timerStartMs = nowMs;
	rnd.active = false;
	rnd.state = RND_WAITING;

	Serial.print("Event ");
	Serial.print(ch + 1);
	Serial.print(" Self Trigger: next in ");
	Serial.print(rnd.waitDurationMs / 1000.0, 1);
	Serial.println("s");
}


static void updateRandomTriggers(EventRandomRuntime rnd[4], const EventRuntime evt[4], const InputRuntime &in, const SoundLibrary &lib)
{
	static const uint8_t enableMasks[4] = {EN1_INPUT, EN2_INPUT, EN3_INPUT, EN4_INPUT};
	unsigned long nowMs = millis();

	for(uint8_t ch = 0; ch < 4; ch++)
	{
		const EventRandomConfig &cfg = lib.eventRandom[ch];
		if(!cfg.enabled || (0 == lib.eventSounds[ch].size()))
		{
			rnd[ch].active = false;
			continue;
		}

		bool physRawActive = (0 != (in.buttonsPressed & enableMasks[ch]));
		bool channelBusy = (EVT_IDLE != evt[ch].state) || in.physEnable[ch] || physRawActive;

		switch(rnd[ch].state)
		{
			case RND_IDLE:
				if(channelBusy)
				{
					rnd[ch].active = false;
					rnd[ch].state = RND_PLAYING;
				}
				else
				{
					scheduleNextRandomTrigger(ch, rnd[ch], cfg, nowMs);
				}
				break;

			case RND_WAITING:
				if(channelBusy)
				{
					// Physical trigger or active playback takes over; reschedule after returning to idle
					rnd[ch].active = false;
					rnd[ch].state = RND_PLAYING;
				}
				else if(nowMs - rnd[ch].timerStartMs >= rnd[ch].waitDurationMs)
				{
					rnd[ch].holdDurationMs = (cfg.holdMaxSecs > 0)
					                         ? pickRandomDurationMs(cfg.holdMinSecs, cfg.holdMaxSecs)
					                         : 0;
					rnd[ch].holdStartMs = nowMs;
					rnd[ch].active = true;
					rnd[ch].state = RND_HOLDING;

					Serial.print("Event ");
					Serial.print(ch + 1);
					if(rnd[ch].holdDurationMs > 0)
					{
						Serial.print(" Self Trigger: active (hold ");
						Serial.print(rnd[ch].holdDurationMs / 1000.0, 1);
						Serial.println("s)");
					}
					else
					{
						Serial.println(" Self Trigger: active");
					}
				}
				break;

			case RND_HOLDING:
				if((0 == rnd[ch].holdDurationMs) || (nowMs - rnd[ch].holdStartMs >= rnd[ch].holdDurationMs))
				{
					rnd[ch].active = false;
					rnd[ch].state = RND_PLAYING;
				}
				break;

			case RND_PLAYING:
				rnd[ch].active = false;
				if(!channelBusy)
				{
					scheduleNextRandomTrigger(ch, rnd[ch], cfg, nowMs);
				}
				break;
		}
	}
}


static void updateEnableInputs(InputRuntime &in, const SoundLibrary &lib, const EventRandomRuntime rnd[4])
{
	static const uint8_t enableMasks[4] = {EN1_INPUT, EN2_INPUT, EN3_INPUT, EN4_INPUT};
	unsigned long nowMs = millis();

	in.anyEnable = false;
	for(uint8_t i = 0; i < 4; i++)
	{
		bool rawActive = (0 != (in.buttonsPressed & enableMasks[i]));
		if(rawActive)
		{
			in.physEnable[i] = true;
			in.lastInputActiveTime[i] = nowMs;
		}
		else if(in.physEnable[i] && (lib.eventOffDelayDecisecs[i] > 0))
		{
			if(nowMs - in.lastInputActiveTime[i] >= (100UL * lib.eventOffDelayDecisecs[i]))
			{
				in.physEnable[i] = false;
			}
		}
		else
		{
			in.physEnable[i] = false;
		}

		in.enableInput[i] = in.physEnable[i] || rnd[i].active;
		in.risingInput[i] = in.enableInput[i] && !in.oldEnableInput[i];
		in.oldEnableInput[i] = in.enableInput[i];
		if(in.enableInput[i])
		{
			in.anyEnable = true;
		}
	}

	gpio_set_level(LEDA, in.anyEnable ? 1 : 0);
}


static void updateAmbientChannel(AmbientRuntime &amb, const SoundLibrary &lib, bool anyEnable)
{
	switch(amb.state)
	{
		case AMB_INIT:
			Serial.println("Ambient Channel Init");
			audioChannelSetMutedImmediate(AUDIO_CHANNEL_AMBIENT);
			if(lib.hasEvents)
			{
				// Hybrid mode: fade ambient in and play continuously in background
				audioChannelUnmute(AUDIO_CHANNEL_AMBIENT);
			}
			amb.state = AMB_QUEUE;
			break;

		case AMB_QUEUE:
			if(!audioChannelHasQueued(AUDIO_CHANNEL_AMBIENT))
			{
				printMemoryUsage();

				uint32_t ambSampleNum = pickRandomSoundIndex(lib.ambientSounds.size(), amb.lastSampleNum, true);
				Serial.print("Ambient Queueing... ");
				Serial.println(ambSampleNum);
				audioChannelQueue(AUDIO_CHANNEL_AMBIENT, lib.ambientSounds[ambSampleNum]);
				amb.lastSampleNum = ambSampleNum;
				amb.state = AMB_PLAY;
			}
			break;

		case AMB_PLAY:
			if(!lib.hasEvents)
			{
				// Ambient-only mode: any input unmutes ambient, no input mutes ambient
				if(anyEnable)
					audioChannelUnmute(AUDIO_CHANNEL_AMBIENT);
				else
					audioChannelMute(AUDIO_CHANNEL_AMBIENT);
			}
			else
			{
				// Hybrid mode: ambient plays continuously alongside events
				audioChannelUnmute(AUDIO_CHANNEL_AMBIENT);
			}

			if(0 == silenceDecisecsMax)
			{
				// No silence configured: pre-queue next ambient track immediately for seamless gapless looping
				if(!audioChannelHasQueued(AUDIO_CHANNEL_AMBIENT))
				{
					uint32_t ambSampleNum = pickRandomSoundIndex(lib.ambientSounds.size(), amb.lastSampleNum, false);
					Serial.print("Ambient Queueing... ");
					Serial.println(ambSampleNum);
					audioChannelQueue(AUDIO_CHANNEL_AMBIENT, lib.ambientSounds[ambSampleNum]);
					amb.lastSampleNum = ambSampleNum;
				}
			}
			else if(!audioChannelIsPlaying(AUDIO_CHANNEL_AMBIENT))
			{
				// Done playing, add configured silence
				amb.silenceDecisecs = (silenceDecisecsMax > silenceDecisecsMin)
				                      ? random(silenceDecisecsMin, silenceDecisecsMax)
				                      : silenceDecisecsMin;
				Serial.print("Silence... ");
				Serial.print(amb.silenceDecisecs/10.0, 1);
				Serial.println("s");
				amb.silenceStart = millis();
				amb.silenceTick = amb.silenceStart;
				amb.state = AMB_SILENCE;
			}
			break;

		case AMB_SILENCE:
			if(millis() - amb.silenceTick >= 1000)
			{
				amb.silenceTick += 1000;
				Serial.print("-");
			}
			if(millis() - amb.silenceStart >= (100UL * amb.silenceDecisecs))
			{
				if(amb.silenceTick != amb.silenceStart)
					Serial.print("\n");   // We printed some ticks above, so send a newline
				amb.state = AMB_QUEUE;
			}
			break;
	}
}


static void updateEventChannel(uint8_t ch, EventRuntime &evt, const SoundLibrary &lib, bool enableIn, bool risingIn)
{
	const std::vector<Sound *> &sounds = lib.eventSounds[ch];
	const EventConfig &cfg = lib.eventConfig[ch];

	switch(evt.state)
	{
		case EVT_IDLE:
			if(enableIn)
			{
				if(risingIn && (MODE_ONESHOT == cfg.mode))
				{
					audioChannelSetGainFull(ch);
					printMemoryUsage();
					Serial.print("Event ");
					Serial.print(ch + 1);
					Serial.println(": One Shot Mode");

					evt.sampleNum = random(0, sounds.size());
					Serial.print("Queueing... ");
					Serial.println(evt.sampleNum);
					audioChannelQueue(ch, sounds[evt.sampleNum]);
					evt.state = EVT_WAIT_FOR_END;
				}
				else if(MODE_CONTINUOUS == cfg.mode)
				{
					evt.state = EVT_CONTINUOUS_INIT;
				}
				else if(MODE_BME == cfg.mode)
				{
					evt.state = EVT_BME_BEGIN;
				}
			}
			break;

		case EVT_WAIT_FOR_END:
			if(!audioChannelIsPlaying(ch))
			{
				audioChannelSetGainFull(ch);
				evt.state = EVT_IDLE;
			}
			break;

		case EVT_CONTINUOUS_INIT:
			audioChannelSetGainFull(ch);
			printMemoryUsage();
			Serial.print("Event ");
			Serial.print(ch + 1);
			Serial.println(": Continuous Mode");
			evt.lastSampleNum = UINT32_MAX;
			evt.state = EVT_CONTINUOUS_RANDOM;
			break;

		case EVT_CONTINUOUS_RANDOM:
			evt.sampleNum = pickRandomSoundIndex(sounds.size(), evt.lastSampleNum, true);
			Serial.print("Event ");
			Serial.print(ch + 1);
			Serial.print(" Queueing... ");
			Serial.println(evt.sampleNum);
			audioChannelQueue(ch, sounds[evt.sampleNum]);
			evt.lastSampleNum = evt.sampleNum;
			evt.state = EVT_CONTINUOUS_WAIT;
			break;

		case EVT_CONTINUOUS_SAME:
			Serial.print("Event ");
			Serial.print(ch + 1);
			Serial.print(" Re-Queueing... ");
			Serial.println(evt.sampleNum);
			audioChannelQueue(ch, sounds[evt.sampleNum]);
			evt.state = EVT_CONTINUOUS_WAIT;
			break;

		case EVT_CONTINUOUS_WAIT:
			if(enableIn)
			{
				// Enable still active
				if(!audioChannelHasQueued(ch))
				{
					// Queue empty
					if(cfg.shuffle)
						evt.state = EVT_CONTINUOUS_RANDOM;
					else
						evt.state = EVT_CONTINUOUS_SAME;
				}
			}
			else
			{
				// Enable not active
				audioChannelClearQueue(ch);  // Remove anything queued so it doesn't play

				evt.lastSampleNum = UINT32_MAX;
				if(cfg.level)
				{
					audioChannelMute(ch);
					evt.state = EVT_CONTINUOUS_MUTE;
				}
				else
				{
					evt.state = EVT_WAIT_FOR_END;
				}
			}
			break;

		case EVT_CONTINUOUS_MUTE:
			audioChannelMute(ch);
			if(audioChannelIsMuted(ch) || !audioChannelIsPlaying(ch))
			{
				audioChannelStop(ch);
				evt.state = EVT_WAIT_FOR_END;
			}
			break;

		case EVT_BME_BEGIN:
			audioChannelSetGainFull(ch);
			printMemoryUsage();
			Serial.print("Event ");
			Serial.print(ch + 1);
			Serial.println(": BME Mode");

			// Queue begin file if one exists
			if(cfg.beginIndex >= 0)
			{
				audioChannelQueue(ch, sounds[cfg.beginIndex]);
			}
			evt.state = EVT_BME_WAIT1;
			break;

		case EVT_BME_WAIT1:
			if(!audioChannelHasQueued(ch))
			{
				if(!enableIn)
					evt.state = EVT_BME_END;
				else
					evt.state = EVT_BME_MIDDLE;
			}
			break;

		case EVT_BME_MIDDLE:
		{
			int32_t middleIdx = pickBmeMiddleSound(sounds, cfg);
			if(middleIdx >= 0)
			{
				evt.sampleNum = (uint32_t)middleIdx;
				audioChannelQueue(ch, sounds[evt.sampleNum]);
			}
			evt.state = EVT_BME_WAIT2;
			break;
		}

		case EVT_BME_WAIT2:
			if(!enableIn)
			{
				evt.state = EVT_BME_END;
			}
			else if(!audioChannelHasQueued(ch))
			{
				int32_t middleIdx = pickBmeMiddleSound(sounds, cfg);
				if(middleIdx >= 0)
				{
					evt.sampleNum = (uint32_t)middleIdx;
					audioChannelQueue(ch, sounds[evt.sampleNum]);
				}
			}
			break;

		case EVT_BME_END:
			// Queue end file if it exists, overwriting any queued middle sound immediately
			if(cfg.endIndex >= 0)
			{
				audioChannelQueueOverwrite(ch, sounds[cfg.endIndex]);
			}
			else
			{
				audioChannelClearQueue(ch);
			}
			evt.state = EVT_BME_WAIT3;
			break;

		case EVT_BME_WAIT3:
			// Wait until the end sound has started playing (dequeued)
			if(!audioChannelHasQueued(ch))
			{
				evt.state = EVT_WAIT_FOR_END;
			}
			break;
	}
}


static void checkSdCardRemoved(unsigned long *sdDetectTime)
{
	gpio_set_level(AUX1, 1);  // AUX1 timing probe: SD detect check
	if(1 == gpio_get_level(SDDET))
	{
		// Card removed
		if(millis() - *sdDetectTime >= 500)  // Need 500ms of continuous removal
		{
			Serial.println("SD Card Removed");
			restart = true;
		}
	}
	else
	{
		*sdDetectTime = millis();
	}
	gpio_set_level(AUX1, 0);
}


void loop()
{
	SoundLibrary lib;
	initSoundLibrary(lib);

	AmbientRuntime ambient = {AMB_INIT, UINT32_MAX, 0, 0, 0};
	EventRuntime evt[4];
	EventRandomRuntime rnd[4];
	for(uint8_t i = 0; i < 4; i++)
	{
		evt[i] = {EVT_IDLE, 0, UINT32_MAX};
		rnd[i] = {RND_IDLE, false, 0, 0, 0, 0};
	}

	InputRuntime inputs = {};
	inputs.blinkCount = UINT32_MAX;  // Prevent blink on startup when at min/max volume

	unsigned long sdDetectTime = millis();

	esp_task_wdt_reset();

	Serial.println("ISE Sound Player (Polyphonic)");
	Serial.print("Version: ");
	Serial.println(VERSION_STRING);
	Serial.print("Git Rev: ");
	Serial.println(GIT_REV, HEX);

	// Read NVM configuration and apply defaults
	volumeStep = preferences.getUChar("volume", VOL_STEP_NOM);
	audioSetVolumeStep(volumeStep);
	silenceDecisecsMax = 0;
	silenceDecisecsMin = 0;
	audioSetVolumeUpCoef(10);
	audioSetVolumeDownCoef(8);
	for(uint8_t i = 0; i < AUDIO_MAX_CHANNELS; i++)
	{
		audioChannelSetLevel(i, 100);
	}

	esp_task_wdt_reset();

	// Mount SD card (ESP-IDF DMA SDSPI driver + automatic block-addressed SDSC support)
	if(sdMount(10))
	{
		loadConfigFile(lib);
		loadSoundLibrary(lib);
	}

	printStartupSummary(lib);
	esp_task_wdt_reset();

	if(lib.hasAmbient || lib.hasEvents)
	{
		size_t totalSounds = lib.ambientSounds.size() + lib.eventSounds[0].size() +
		                     lib.eventSounds[1].size() + lib.eventSounds[2].size() + lib.eventSounds[3].size();
		Serial.print("Using SD card sounds (");
		Serial.print(totalSounds);
		Serial.println(")");
		blinkStartupReady();
	}
	else
	{
		Serial.println("No valid sounds on SD card!");
		waitForSdCardInsert(&sdDetectTime);
		restart = false;
		Serial.print("\n*** Restarting ***\n\n");
		sdUnmount();
		return;
	}

	audioInit();
	printMemoryUsage();

	while(1)
	{
		esp_task_wdt_reset();

		inputs.inputStatus = readHardwareInputs();

		// Do things on 10ms interval
		if(timerTick)
		{
			timerTick = false;
			inputs.buttonsPressed = debounce(inputs.buttonsPressed, inputs.inputStatus);
			audioProcessVolume();
		}

		updateVolumeControls(inputs);
		handleSerialCommands();
		updateRandomTriggers(rnd, evt, inputs, lib);
		updateEnableInputs(inputs, lib, rnd);

		if(lib.hasAmbient)
		{
			updateAmbientChannel(ambient, lib, inputs.anyEnable);
		}

		if(lib.hasEvents)
		{
			for(uint8_t ch = 0; ch < 4; ch++)
			{
				if(lib.eventSounds[ch].size() > 0)
				{
					updateEventChannel(ch, evt[ch], lib, inputs.enableInput[ch], inputs.risingInput[ch]);
				}
			}
		}

		checkSdCardRemoved(&sdDetectTime);

		if(restart)
		{
			restart = false;
			Serial.print("\n*** Restarting ***\n\n");
			audioTerminate();
			cleanupSoundLibrary(lib);
			sdUnmount();
			break;  // Restart the loop() function
		}
	}
}
