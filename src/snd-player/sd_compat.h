/*************************************************************************
Title:    ESP-IDF SDSPI + FATFS Mount Layer (with Block-Addressed SDSC Support)
Authors:  Michael Petersen <railfan@drgw.net>
          Nathan D. Holmes <maverick@drgw.net>
File:     sd_compat.h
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

#include <FS.h>

bool sdMount(uint8_t maxFiles);
void sdUnmount(void);
fs::FS &sdFS(void);
