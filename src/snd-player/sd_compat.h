/*************************************************************************
Title:    ESP-IDF SDSPI + FATFS Mount Layer (with Block-Addressed SDSC Support)
File:     sd_compat.h
License:  GNU General Public License v3
*************************************************************************/

#pragma once

#include <FS.h>

bool sdMount(uint8_t maxFiles);
void sdUnmount(void);
fs::FS &sdFS(void);
