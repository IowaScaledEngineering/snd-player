#*************************************************************************
#Title:    SoundBytes Custom Firmware Makefile
#Authors:  Michael Petersen <railfan@drgw.net>
#          Nathan D. Holmes <maverick@drgw.net>
#File:     Makefile
#*************************************************************************

BASE_NAME = snd-player

GITREV := $(shell git rev-parse --short=6 HEAD)
REV    ?= 2.0.0

BOARD       = esp32:esp32:esp32s2:CDCOnBoot=cdc,UploadMode=cdc,PSRAM=enabled
OPTIONS     = --build-property upload.maximum_size=4063232 \
              --build-property compiler.cpp.extra_flags='-DGIT_REV=0x$(GITREV)L -DVERSION_STRING="$(REV)" -DWRAP_TINYUSB_STRING_DESC' \
              --build-property compiler.c.elf.extra_flags='-Wl,--wrap=tinyusb_add_string_descriptor' \
              --build-property compiler.optimization_flags=-O2
PORT       ?= /dev/ttyACM0

ARDUINO     = arduino-cli
BUILD_DIR   = ./build
RELEASE_DIR = ./release
RELEASE_BIN = $(RELEASE_DIR)/$(BASE_NAME).$(REV)-$(GITREV).bin

COMPILE     = $(ARDUINO) compile -b $(BOARD) --build-path $(BUILD_DIR) $(OPTIONS) $(BASE_NAME) --warnings all

.PHONY: help compile compile-clean compile-verbose upload compile-upload firmware check-clean release-build release terminal clean

help:
	@echo "make compile........ Build $(BASE_NAME)"
	@echo "make compile-clean.. Clean build $(BASE_NAME) (rebuilds core/build_opt.h)"
	@echo "make upload......... Flash the firmware (override port with PORT=COMx)"
	@echo "make compile-upload. Build and flash the firmware"
	@echo "make release-build.. Clean build and package merged release binary"
	@echo "make terminal....... Open uart terminal"
	@echo "make clean.......... Remove $(BUILD_DIR)"

# https://arduino.github.io/arduino-cli/latest/commands/arduino-cli_compile/

compile:
	$(COMPILE)

compile-clean:
	$(COMPILE) --clean

compile-verbose:
	$(COMPILE) -v

upload:
	# Need to provide board option to reliably upload
	$(ARDUINO) upload -v --input-dir $(BUILD_DIR) -b $(BOARD) -p $(PORT) $(BASE_NAME)

compile-upload:
	$(COMPILE) -u -p $(PORT)

firmware:
	./flash $(PORT) $(BIN)

check-clean:
	@if [ -n "$$(git status --porcelain .)" ]; then \
		echo "Error: uncommitted or untracked changes exist in src/. Commit or clean them before running release-build:"; \
		git status --short .; \
		exit 1; \
	fi

release-build: check-clean
	$(COMPILE) --clean
	mkdir -p $(RELEASE_DIR)
	cp $(BUILD_DIR)/$(BASE_NAME).ino.merged.bin $(RELEASE_BIN)
	@echo "Release binary created: $(RELEASE_BIN) (version $(REV), git $(GITREV))"

release: release-build

terminal:
	miniterm.py $(PORT) 115200

