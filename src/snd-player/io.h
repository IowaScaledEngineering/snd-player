/*************************************************************************
Title:    Common IO Definitions
Authors:  Michael Petersen <railfan@drgw.net>
          Nathan D. Holmes <maverick@drgw.net>
File:     io.h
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

// Pins
#define EN1        GPIO_NUM_9
#define EN2        GPIO_NUM_10
#define EN3        GPIO_NUM_3
#define EN4        GPIO_NUM_21
#define LEDA       GPIO_NUM_11
#define LEDB       GPIO_NUM_12
#define VOLDN      GPIO_NUM_13
#define VOLUP      GPIO_NUM_14
#define AUX1       GPIO_NUM_15
#define AUX2       GPIO_NUM_16
#define AUX3       GPIO_NUM_17
#define AUX4       GPIO_NUM_18
#define AUX5       GPIO_NUM_8
#define I2S_SD     GPIO_NUM_4
#define I2S_DOUT   GPIO_NUM_5
#define I2S_BCLK   GPIO_NUM_6
#define I2S_LRCLK  GPIO_NUM_7
#define SDCLK      36
#define SDMOSI     35
#define SDMISO     37
#define SDCS       34
#define SDDET      GPIO_NUM_33
