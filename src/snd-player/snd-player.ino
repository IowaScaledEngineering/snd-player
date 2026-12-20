/*************************************************************************
Title:    Sound Player
Authors:  Michael Petersen <railfan@drgw.net>
File:     snd-player.ino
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
#include <Preferences.h>
#include <vector>
#include <strings.h>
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

struct WavData {
	uint32_t sampleRate;
	uint32_t wavDataSize;
	size_t dataStartPosition;
	uint16_t channels;
	uint32_t mp3EncDelay;
	uint32_t mp3EncPadding;
	uint32_t mp3TotalFrames;
	uint32_t mp3SamplesPerFrame;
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


bool validateWavFile(File *wavFile, struct WavData *wavData)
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
	wavData->channels = channels;

	if((1 != channels) && (2 != channels))
	{
		Serial.print("! Invalid channel count: ");
		Serial.println(fileName);
		return false;
	}

	wavFile->read((uint8_t*)&sampleRate, 4);  // Read sample rate - WAV is little endian, only works if uC is also little endian
	wavData->sampleRate = sampleRate;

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
	wavData->wavDataSize = wavDataSize;
	// Actual data is now the current position
	
	wavData->dataStartPosition = wavFile->position();
	return true;
}

bool validateMp3File(File *mp3File, struct WavData *mp3Data)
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
					mp3Data->wavDataSize = endPos - candidatePos;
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

void findWavFiles(File *rootDir, String dirName, std::vector<Sound *> *soundsVector, EventConfig *config)
{
	File wavFile;
	WavData wavData;

	while(true)
	{
		esp_task_wdt_reset();
		wavFile = rootDir->openNextFile();

		if (!wavFile)
		{
			break;	// No more files
		}
		if(wavFile.isDirectory())
		{
			Serial.print("	Skipping directory: ");
			Serial.println(wavFile.name());
		}
		else
		{
			const char *fileName = wavFile.name();
			if('/' == fileName[0])
				fileName++;
			size_t fileNameLength = strlen(fileName);
			const char *extension = (fileNameLength >= 5) ? &fileName[fileNameLength - 4] : "";

// One Shot Mode: No option file
//
// Beginning-Middle-End Mode: bme.opt
//
// Continuous Mode: continuous.opt
//    Shuffle after each WAV: shuffle.opt
//    Level sensitive (end immediately): level.opt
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
				if(validateWavFile(&wavFile, &wavData))
				{
					// If we got here, then it looks like a valid wav file
					String fullFileName = dirName + fileName;

					Serial.print("+ Adding ");
					Serial.print(fullFileName);
					Serial.print(" (");
					Serial.print(wavData.sampleRate);
					Serial.print(",");
					Serial.print(wavData.wavDataSize);
					Serial.print(",");
					Serial.print(wavData.dataStartPosition);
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

					soundsVector->push_back(new SdSound(fullFileName.c_str(), wavData.wavDataSize, wavData.dataStartPosition, wavData.sampleRate, wavData.channels));
				}
			}
			else if(0 == strcasecmp(extension, ".mp3"))
			{
				if(validateMp3File(&wavFile, &wavData))
				{
					// If we got here, then it looks like a valid mp3 file
					String fullFileName = dirName + fileName;

					Serial.print("+ Adding ");
					Serial.print(fullFileName);
					Serial.print(" (");
					Serial.print(wavData.sampleRate);
					Serial.print(",");
					Serial.print(wavData.wavDataSize);
					Serial.print(",");
					Serial.print(wavData.dataStartPosition);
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

					if(wavData.mp3TotalFrames > 0)
					{
						Serial.print(" [gapless d=");
						Serial.print(wavData.mp3EncDelay);
						Serial.print(" p=");
						Serial.print(wavData.mp3EncPadding);
						Serial.print(" f=");
						Serial.print(wavData.mp3TotalFrames);
						Serial.print("]");
					}

					Serial.println("");

					soundsVector->push_back(new SdMp3Sound(fullFileName.c_str(), wavData.wavDataSize, wavData.dataStartPosition, wavData.sampleRate,
					                                       wavData.mp3EncDelay, wavData.mp3EncPadding, wavData.mp3TotalFrames, wavData.mp3SamplesPerFrame));
				}
			}
			else if(fileNameLength >= 5)
			{
				Serial.print("	Ignoring: ");
				Serial.println(fileName);
			}
		}
		wavFile.close();
	}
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


void loop()
{
	File rootDir;

	uint32_t ambientLastSampleNum = UINT32_MAX;   // Avoid repeating immediately when >2 sounds

	uint32_t silenceDecisecs = 0;
	unsigned long silenceStart = 0;
	unsigned long silenceTick = 0;

	bool hasAmbient = false;
	bool hasEvents = false;

	uint8_t buttonsPressed = 0, oldButtonsPressed = 0;
	unsigned long pressTime = 0;
	uint32_t blinkCount = UINT32_MAX;  // Prevent blink on startup when at min/max volume
	uint8_t inputStatus = 0;

	unsigned long sdDetectTime = millis();

	uint32_t i, j;

	std::vector<Sound *> ambientSounds;
	std::vector<Sound *> eventSounds[4];

	EventConfig ambientConfig;  // not used, but needed for symmetry with other events
	ambientConfig.mode = MODE_ONESHOT;
	ambientConfig.shuffle = false;
	ambientConfig.level = false;
	ambientConfig.beginIndex = -1;
	ambientConfig.endIndex = -1;

	EventConfig eventConfig[4];
	for(i=0; i<4; i++)
	{
		eventConfig[i].mode = MODE_ONESHOT;
		eventConfig[i].shuffle = false;
		eventConfig[i].level = false;
		eventConfig[i].beginIndex = -1;
		eventConfig[i].endIndex = -1;
	}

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

	struct EventRuntime
	{
		EventState state;
		uint32_t sampleNum;
		uint32_t lastSampleNum;
	};

	AmbientState ambientState = AMB_INIT;
	EventRuntime evt[4];
	for(i=0; i<4; i++)
	{
		evt[i].state = EVT_IDLE;
		evt[i].sampleNum = 0;
		evt[i].lastSampleNum = UINT32_MAX;
	}

	esp_task_wdt_reset();
	
	Serial.println("ISE Sound Player (Polyphonic)");

	Serial.print("Version: ");
	Serial.println(VERSION_STRING);

	Serial.print("Git Rev: ");
	Serial.println(GIT_REV, HEX);

	// Read NVM configuration
	volumeStep = preferences.getUChar("volume", VOL_STEP_NOM);
	audioSetVolumeStep(volumeStep);

	// Set defaults
	silenceDecisecsMax = 0;
	silenceDecisecsMin = 0;
	audioSetVolumeUpCoef(10);
	audioSetVolumeDownCoef(8);
	uint32_t eventOffDelayDecisecs[4] = {0, 0, 0, 0};
	for(i=0; i<AUDIO_MAX_CHANNELS; i++)
	{
		audioChannelSetLevel(i, 100);
	}

	bool enableInput[4] = {false, false, false, false};
	bool oldEnableInput[4] = {false, false, false, false};
	bool risingInput[4] = {false, false, false, false};
	unsigned long lastInputActiveTime[4] = {0, 0, 0, 0};
	bool enable;

	esp_task_wdt_reset();


	// Check SD card (ESP-IDF DMA SDSPI driver + automatic block-addressed SDSC support)
	bool sdReady = sdMount(10);

	if(sdReady)
	{
		// Check for and read config file
		File f = sdFS().open("/config.txt");
		if (f)
		{
			while(f.available())
			{
				char keyStr[128];
				char valueStr[128];
				bool kvFound = configKeyValueSplit(keyStr, sizeof(keyStr), valueStr, sizeof(valueStr), f.readStringUntil('\n').c_str());
				if (!kvFound)
					continue;

				// Okay, looks like we have a valid key/value pair, see if it's something we care about
				if (0 == strcasecmp(keyStr, "silenceMax"))
				{
					silenceDecisecsMax = atoi(valueStr);
				}
				else if (0 == strcasecmp(keyStr, "silenceMin"))
				{
					silenceDecisecsMin = atoi(valueStr);
				}
				else if (0 == strcasecmp(keyStr, "volumeUp"))
				{
					audioSetVolumeUpCoef(atoi(valueStr));
				}
				else if (0 == strcasecmp(keyStr, "volumeDown"))
				{
					audioSetVolumeDownCoef(atoi(valueStr));
				}
				else if (0 == strcasecmp(keyStr, "ambientVolume"))
				{
					audioChannelSetLevel(AUDIO_CHANNEL_AMBIENT, (uint8_t)constrain(atoi(valueStr), 0, 100));
				}
				else if (0 == strcasecmp(keyStr, "event1Volume"))
				{
					audioChannelSetLevel(0, (uint8_t)constrain(atoi(valueStr), 0, 100));
				}
				else if (0 == strcasecmp(keyStr, "event2Volume"))
				{
					audioChannelSetLevel(1, (uint8_t)constrain(atoi(valueStr), 0, 100));
				}
				else if (0 == strcasecmp(keyStr, "event3Volume"))
				{
					audioChannelSetLevel(2, (uint8_t)constrain(atoi(valueStr), 0, 100));
				}
				else if (0 == strcasecmp(keyStr, "event4Volume"))
				{
					audioChannelSetLevel(3, (uint8_t)constrain(atoi(valueStr), 0, 100));
				}
				else if (0 == strcasecmp(keyStr, "event1OffDelay"))
				{
					int val = atoi(valueStr);
					eventOffDelayDecisecs[0] = (val > 0) ? (uint32_t)val : 0;
				}
				else if (0 == strcasecmp(keyStr, "event2OffDelay"))
				{
					int val = atoi(valueStr);
					eventOffDelayDecisecs[1] = (val > 0) ? (uint32_t)val : 0;
				}
				else if (0 == strcasecmp(keyStr, "event3OffDelay"))
				{
					int val = atoi(valueStr);
					eventOffDelayDecisecs[2] = (val > 0) ? (uint32_t)val : 0;
				}
				else if (0 == strcasecmp(keyStr, "event4OffDelay"))
				{
					int val = atoi(valueStr);
					eventOffDelayDecisecs[3] = (val > 0) ? (uint32_t)val : 0;
				}
			}
		}
		f.close();

		esp_task_wdt_reset();
		if((rootDir = sdFS().open("/ambient")))
		{
			if(rootDir.isDirectory())
			{
				Serial.println("\nFound ambient directory");
				findWavFiles(&rootDir, "ambient/", &ambientSounds, &ambientConfig);
				if(ambientSounds.size() > 0)
				{
					hasAmbient = true;
				}
			}
			rootDir.close();
		}

		// Always scan event1..event4 directories (supports hybrid ambient + polyphonic events)
		for(i=0; i<4; i++)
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
					findWavFiles(&rootDir, directoryName, &eventSounds[i], &eventConfig[i]);
				}
				rootDir.close();
			}
		}
		hasEvents = (eventSounds[0].size() > 0) || (eventSounds[1].size() > 0) ||
		            (eventSounds[2].size() > 0) || (eventSounds[3].size() > 0);

		// Fallback: if no sounds were found in /ambient or /event1..4, treat WAV/MP3 files in / as ambient
		if(!hasAmbient && !hasEvents)
		{
			esp_task_wdt_reset();
			if((rootDir = sdFS().open("/")))
			{
				if(rootDir.isDirectory())
				{
					Serial.println("\nNo sounds in ambient/event folders; scanning root directory as ambient");
					findWavFiles(&rootDir, "", &ambientSounds, &ambientConfig);
					if(ambientSounds.size() > 0)
					{
						hasAmbient = true;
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

	Serial.println("");

	if(hasAmbient && hasEvents)
	{
		Serial.println("Mode: Polyphonic Ambient + Event");
	}
	else if(hasAmbient)
	{
		Serial.println("Mode: Ambient Only (input-gated)");
	}
	else if(hasEvents)
	{
		Serial.println("Mode: Polyphonic Event");
	}

	if(hasEvents)
	{
		for(i=0; i<4; i++)
		{
			Serial.print("Event ");
			Serial.print(i + 1);
			Serial.print(" Mode: ");
			switch(eventConfig[i].mode)
			{
				case MODE_ONESHOT:
					Serial.println("One Shot");
					break;
				case MODE_CONTINUOUS:
					Serial.print("Continuous");
					if(eventConfig[i].level)
						Serial.print(" Level");
					if(eventConfig[i].shuffle)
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
	for(i=0; i<4; i++)
	{
		Serial.print("Event ");
		Serial.print(i + 1);
		Serial.print(" Level: ");
		Serial.print(audioChannelGetLevel(i));
		Serial.print("%, Off Delay: ");
		Serial.print(eventOffDelayDecisecs[i]/10.0, 1);
		Serial.println("s");
	}

	Serial.println("");

	esp_task_wdt_reset();

	if(hasAmbient || hasEvents)
	{
		Serial.print("Using SD card sounds (");
		Serial.print(ambientSounds.size() + eventSounds[0].size() + eventSounds[1].size() + eventSounds[2].size() + eventSounds[3].size());
		Serial.println(")");
		// Two sets of fast double blinks on blue LED
		for(i=0; i<2; i++)
		{
			gpio_set_level(LEDA, 1); delay(100); gpio_set_level(LEDA, 0); delay(100);
			gpio_set_level(LEDA, 1); delay(100); gpio_set_level(LEDA, 0); delay((0 == i) ? 350 : 250);
			esp_task_wdt_reset();
		}
	}
	else
	{
		Serial.println("No valid sounds on SD card!");
		// Blink blue / orange
		while(1)
		{
			gpio_set_level(LEDA, 1); delay(250); gpio_set_level(LEDA, 0);
			esp_task_wdt_reset();
			gpio_set_level(LEDB, 1); delay(250); gpio_set_level(LEDB, 0);
			esp_task_wdt_reset();
			if(0 == gpio_get_level(SDDET))
			{
				// Card inserted
				if(millis() - sdDetectTime >= 500)  //  Need 500ms of continuous insertion
				{
					Serial.println("SD Card Inserted");
					restart = true;
					break;
				}
			}
			else
			{
				sdDetectTime = millis();
			}
		}
	}

	audioInit();
	
	printMemoryUsage();

	while(1)
	{
		esp_task_wdt_reset();

		// Read inputs
		if(gpio_get_level(VOLUP))
			inputStatus &= ~VOL_UP_BUTTON;
		else
			inputStatus |= VOL_UP_BUTTON;

		if(gpio_get_level(VOLDN))
			inputStatus &= ~VOL_DN_BUTTON;
		else
			inputStatus |= VOL_DN_BUTTON;

		if(gpio_get_level(EN1))
			inputStatus &= ~EN1_INPUT;
		else
			inputStatus |= EN1_INPUT;

		if(gpio_get_level(EN2))
			inputStatus &= ~EN2_INPUT;
		else
			inputStatus |= EN2_INPUT;

		if(gpio_get_level(EN3))
			inputStatus &= ~EN3_INPUT;
		else
			inputStatus |= EN3_INPUT;

		if(gpio_get_level(EN4))
			inputStatus &= ~EN4_INPUT;
		else
			inputStatus |= EN4_INPUT;

		// Do things on 10ms interval
		if(timerTick)
		{
			timerTick = false;

			// Debounce
			buttonsPressed = debounce(buttonsPressed, inputStatus);
			
			audioProcessVolume();
		}

		// Turn off volume LED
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
		if(millis() - pressTime >= ledHoldTime)
		{
			gpio_set_level(LEDB, 0);
		}

		if( (0 == volumeStep) || (VOL_STEP_MAX == volumeStep) )
		{
			if((millis() - pressTime >= (unsigned long)(2 * ledHoldTime)) && (blinkCount < 4))
			{
				pressTime = millis();  // Trigger another blink
				gpio_set_level(LEDB, 1);
				blinkCount++;
			}
		}

		// Find rising edge of volume up button
		if((buttonsPressed ^ oldButtonsPressed) & (buttonsPressed & VOL_UP_BUTTON))
		{
			pressTime = millis();
			if(volumeStep < VOL_STEP_MAX)
			{
				volumeStep++;
				audioSetVolumeStep(volumeStep);
				preferences.putUChar("volume", volumeStep);
			}
			Serial.print("Vol Up: ");
			Serial.println(volumeStep);
			gpio_set_level(LEDB, 1);
			blinkCount = 0;
		}

		// Find rising edge of volume down button
		if((buttonsPressed ^ oldButtonsPressed) & (buttonsPressed & VOL_DN_BUTTON))
		{
			pressTime = millis();
			if(volumeStep > 0)
			{
				volumeStep--;
				audioSetVolumeStep(volumeStep);
				preferences.putUChar("volume", volumeStep);
			}
			Serial.print("Vol Dn: ");
			Serial.println(volumeStep);
			gpio_set_level(LEDB, 1);
			blinkCount = 0;
		}

		oldButtonsPressed = buttonsPressed;

		// Check for serial input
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

		// Figure out if any enable inputs are active (applying per-channel sensor off-delay) and light LED
		bool rawEnableInput[4];
		rawEnableInput[0] = (buttonsPressed & (EN1_INPUT)) ? true : false;
		rawEnableInput[1] = (buttonsPressed & (EN2_INPUT)) ? true : false;
		rawEnableInput[2] = (buttonsPressed & (EN3_INPUT)) ? true : false;
		rawEnableInput[3] = (buttonsPressed & (EN4_INPUT)) ? true : false;

		unsigned long nowMs = millis();
		for(i=0; i<4; i++)
		{
			if(rawEnableInput[i])
			{
				enableInput[i] = true;
				lastInputActiveTime[i] = nowMs;
			}
			else if(enableInput[i] && (eventOffDelayDecisecs[i] > 0))
			{
				if(nowMs - lastInputActiveTime[i] >= (100UL * eventOffDelayDecisecs[i]))
				{
					enableInput[i] = false;
				}
			}
			else
			{
				enableInput[i] = false;
			}

			if(enableInput[i] && !oldEnableInput[i])
				risingInput[i] = true;
			else
				risingInput[i] = false;
			oldEnableInput[i] = enableInput[i];
		}
		enable = enableInput[0] || enableInput[1] || enableInput[2] || enableInput[3];

		if(enable)
		{
			gpio_set_level(LEDA, 1);
		}
		else
		{
			gpio_set_level(LEDA, 0);
		}

		// Independent Ambient Channel State Machine (Channel 4)
		if(hasAmbient)
		{
			switch(ambientState)
			{
				case AMB_INIT:
					Serial.println("Ambient Channel Init");
					audioChannelSetMutedImmediate(AUDIO_CHANNEL_AMBIENT);
					if(hasEvents)
					{
						// Hybrid mode: fade ambient in and play continuously in background
						audioChannelUnmute(AUDIO_CHANNEL_AMBIENT);
					}
					ambientState = AMB_QUEUE;
					break;

				case AMB_QUEUE:
					if(!audioChannelHasQueued(AUDIO_CHANNEL_AMBIENT))
					{
						printMemoryUsage();

						uint32_t ambSampleNum = random(0, ambientSounds.size());
						if(ambientSounds.size() > 2)
						{
							// With three or more sounds, don't repeat the last one
							while(ambSampleNum == ambientLastSampleNum)
							{
								esp_task_wdt_reset();
								ambSampleNum = random(0, ambientSounds.size());
								Serial.println("*");
							}
						}
						Serial.print("Ambient Queueing... ");
						Serial.println(ambSampleNum);
						audioChannelQueue(AUDIO_CHANNEL_AMBIENT, ambientSounds[ambSampleNum], (0 == silenceDecisecsMax));
						ambientLastSampleNum = ambSampleNum;
						ambientState = AMB_PLAY;
					}
					break;

				case AMB_PLAY:
					if(!hasEvents)
					{
						// Ambient-only mode: any input unmutes ambient, no input mutes ambient
						if(enable)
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
							uint32_t ambSampleNum = random(0, ambientSounds.size());
							if(ambientSounds.size() > 2)
							{
								while(ambSampleNum == ambientLastSampleNum)
								{
									esp_task_wdt_reset();
									ambSampleNum = random(0, ambientSounds.size());
								}
							}
							Serial.print("Ambient Queueing... ");
							Serial.println(ambSampleNum);
							audioChannelQueue(AUDIO_CHANNEL_AMBIENT, ambientSounds[ambSampleNum], true);
							ambientLastSampleNum = ambSampleNum;
						}
					}
					else if(!audioChannelIsPlaying(AUDIO_CHANNEL_AMBIENT))
					{
						// Done playing, add configured silence
						silenceDecisecs = (silenceDecisecsMax > silenceDecisecsMin)
						                  ? random(silenceDecisecsMin, silenceDecisecsMax)
						                  : silenceDecisecsMin;
						Serial.print("Silence... ");
						Serial.print(silenceDecisecs/10.0, 1);
						Serial.println("s");
						silenceStart = millis();
						silenceTick = silenceStart;
						ambientState = AMB_SILENCE;
					}
					break;

				case AMB_SILENCE:
					if(millis() - silenceTick >= 1000)
					{
						silenceTick += 1000;
						Serial.print("-");
					}
					if(millis() - silenceStart >= (100UL * silenceDecisecs))
					{
						if(silenceTick != silenceStart)
							Serial.print("\n");   // We printed some ticks above, so send a newline
						ambientState = AMB_QUEUE;
					}
					break;
			}
		}

		// Independent Event Channel State Machines (Channels 0..3 -> event1..event4)
		if(hasEvents)
		{
			for(uint8_t ch = 0; ch < 4; ch++)
			{
				if(0 == eventSounds[ch].size())
					continue;

				switch(evt[ch].state)
				{
					case EVT_IDLE:
						if(enableInput[ch])
						{
							if((risingInput[ch]) && (MODE_ONESHOT == eventConfig[ch].mode))
							{
								audioChannelSetGainFull(ch);
								printMemoryUsage();
								Serial.print("Event ");
								Serial.print(ch + 1);
								Serial.println(": One Shot Mode");

								evt[ch].sampleNum = random(0, eventSounds[ch].size());
								Serial.print("Queueing... ");
								Serial.println(evt[ch].sampleNum);
								audioChannelQueue(ch, eventSounds[ch][evt[ch].sampleNum], false);
								evt[ch].state = EVT_WAIT_FOR_END;
							}
							else if(MODE_CONTINUOUS == eventConfig[ch].mode)
							{
								evt[ch].state = EVT_CONTINUOUS_INIT;
							}
							else if(MODE_BME == eventConfig[ch].mode)
							{
								evt[ch].state = EVT_BME_BEGIN;
							}
						}
						break;

					case EVT_WAIT_FOR_END:
						if(!audioChannelIsPlaying(ch))
						{
							audioChannelSetGainFull(ch);
							evt[ch].state = EVT_IDLE;
						}
						break;

					case EVT_CONTINUOUS_INIT:
						audioChannelSetGainFull(ch);
						printMemoryUsage();
						Serial.print("Event ");
						Serial.print(ch + 1);
						Serial.println(": Continuous Mode");
						evt[ch].lastSampleNum = UINT32_MAX;
						evt[ch].state = EVT_CONTINUOUS_RANDOM;
						break;

					case EVT_CONTINUOUS_RANDOM:
						evt[ch].sampleNum = random(0, eventSounds[ch].size());
						if(eventSounds[ch].size() > 2)
						{
							// With three or more sounds, don't repeat the last one
							while(evt[ch].sampleNum == evt[ch].lastSampleNum)
							{
								esp_task_wdt_reset();
								evt[ch].sampleNum = random(0, eventSounds[ch].size());
								Serial.println("*");
							}
						}
						Serial.print("Event ");
						Serial.print(ch + 1);
						Serial.print(" Queueing... ");
						Serial.println(evt[ch].sampleNum);
						audioChannelQueue(ch, eventSounds[ch][evt[ch].sampleNum], true);
						evt[ch].lastSampleNum = evt[ch].sampleNum;
						evt[ch].state = EVT_CONTINUOUS_WAIT;
						break;

					case EVT_CONTINUOUS_SAME:
						Serial.print("Event ");
						Serial.print(ch + 1);
						Serial.print(" Re-Queueing... ");
						Serial.println(evt[ch].sampleNum);
						audioChannelQueue(ch, eventSounds[ch][evt[ch].sampleNum], true);
						evt[ch].state = EVT_CONTINUOUS_WAIT;
						break;

					case EVT_CONTINUOUS_WAIT:
						if(enableInput[ch])
						{
							// Enable still active
							if(!audioChannelHasQueued(ch))
							{
								// Queue empty
								if(eventConfig[ch].shuffle)
									evt[ch].state = EVT_CONTINUOUS_RANDOM;
								else
									evt[ch].state = EVT_CONTINUOUS_SAME;
							}
						}
						else
						{
							// Enable not active
							audioChannelClearQueue(ch);  // Remove anything queued so it doesn't play

							evt[ch].lastSampleNum = UINT32_MAX;
							if(eventConfig[ch].level)
							{
								audioChannelMute(ch);
								evt[ch].state = EVT_CONTINUOUS_MUTE;
							}
							else
							{
								evt[ch].state = EVT_WAIT_FOR_END;
							}
						}
						break;

					case EVT_CONTINUOUS_MUTE:
						audioChannelMute(ch);
						if(audioChannelIsMuted(ch) || !audioChannelIsPlaying(ch))
						{
							audioChannelStop(ch);
							evt[ch].state = EVT_WAIT_FOR_END;
						}
						break;

					case EVT_BME_BEGIN:
						audioChannelSetGainFull(ch);
						printMemoryUsage();
						Serial.print("Event ");
						Serial.print(ch + 1);
						Serial.println(": BME Mode");

						// Queue begin file if one exists
						if(eventConfig[ch].beginIndex >= 0)
						{
							audioChannelQueue(ch, eventSounds[ch][eventConfig[ch].beginIndex], true);
						}
						evt[ch].state = EVT_BME_WAIT1;
						break;

					case EVT_BME_WAIT1:
						if(!audioChannelHasQueued(ch))
						{
							if(!enableInput[ch])
								evt[ch].state = EVT_BME_END;
							else
								evt[ch].state = EVT_BME_MIDDLE;
						}
						break;

					case EVT_BME_MIDDLE:
					{
						int32_t middleIdx = pickBmeMiddleSound(eventSounds[ch], eventConfig[ch]);
						if(middleIdx >= 0)
						{
							evt[ch].sampleNum = (uint32_t)middleIdx;
							audioChannelQueue(ch, eventSounds[ch][evt[ch].sampleNum], true);
						}
						evt[ch].state = EVT_BME_WAIT2;
						break;
					}

					case EVT_BME_WAIT2:
						if(!enableInput[ch])
						{
							evt[ch].state = EVT_BME_END;
						}
						else if(!audioChannelHasQueued(ch))
						{
							int32_t middleIdx = pickBmeMiddleSound(eventSounds[ch], eventConfig[ch]);
							if(middleIdx >= 0)
							{
								evt[ch].sampleNum = (uint32_t)middleIdx;
								audioChannelQueue(ch, eventSounds[ch][evt[ch].sampleNum], true);
							}
						}
						break;

					case EVT_BME_END:
						// Queue end file if it exists, overwriting any queued middle sound immediately
						if(eventConfig[ch].endIndex >= 0)
						{
							audioChannelQueueOverwrite(ch, eventSounds[ch][eventConfig[ch].endIndex], true);
						}
						else
						{
							audioChannelClearQueue(ch);
						}
						evt[ch].state = EVT_BME_WAIT3;
						break;

					case EVT_BME_WAIT3:
						// Wait until the end sound has started playing (dequeued)
						if(!audioChannelHasQueued(ch))
						{
							evt[ch].state = EVT_WAIT_FOR_END;
						}
						break;
				}
			}
		}

		gpio_set_level(AUX1, 1);  ///////////////////////////////////////////////////////////////////////////////////////////
		if(1 == gpio_get_level(SDDET))
		{
			// Card removed
			if(millis() - sdDetectTime >= 500)  //  Need 500ms of continuous removal
			{
				Serial.println("SD Card Removed");
				restart = true;
			}
		}
		else
		{
			sdDetectTime = millis();
		}
		gpio_set_level(AUX1, 0);  ///////////////////////////////////////////////////////////////////////////////////////////


		if(restart)
		{
			restart = false;
			Serial.print("\n*** Restarting ***\n\n");

			audioTerminate();

			for(i=0; i<ambientSounds.size(); i++)
			{
				delete ambientSounds[i];
			}
			
			for(j=0; j<4; j++)
			{
				for(i=0; i<eventSounds[j].size(); i++)
				{
					delete eventSounds[j][i];
				}
			}

			ambientSounds.clear();
			eventSounds[0].clear();
			eventSounds[1].clear();
			eventSounds[2].clear();
			eventSounds[3].clear();

			sdUnmount();

			break;	// Restart the loop() function
		}

	}

}
