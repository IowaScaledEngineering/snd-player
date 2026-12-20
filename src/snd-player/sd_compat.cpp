/*************************************************************************
Title:    ESP-IDF SDSPI + FATFS Mount Layer (with Block-Addressed SDSC Support)
File:     sd_compat.cpp
License:  GNU General Public License v3

Uses ESP-IDF's DMA-backed SDSPI + SDMMC + VFS FATFS driver directly
(wrapped in Arduino's VFSImpl so existing File API code works unchanged).
Automatically detects and handles commercial small-capacity (e.g. 256 MB)
cards whose controllers report CCS=0 (SDSC) in SPI mode while requiring
SDHC-style block addressing by setting SD_OCR_SDHC_CAP on sdmmc_card_t.
*************************************************************************/

#include "sd_compat.h"
#include "io.h"
#include "vfs_api.h"

extern "C" {
#include "driver/spi_master.h"
#include "driver/sdspi_host.h"
#include "sdmmc_cmd.h"
#include "sd_protocol_defs.h"
#include "esp_vfs_fat.h"
#include "diskio.h"
#include "diskio_impl.h"
#include "diskio_sdmmc.h"
}

#define SD_MOUNT_POINT "/sd"
#define SD_SPI_HOST    SPI2_HOST

class IdfSdFS : public fs::FS
{
public:
	IdfSdFS() : fs::FS(fs::FSImplPtr(new VFSImpl())) {}
	void setMountpoint(const char *mp)
	{
		_impl->mountpoint(mp);
	}
};

static IdfSdFS idfFS;
static bool sdMounted = false;
static bool spiBusInitialized = false;
static bool manualCompatMount = false;

static sdmmc_card_t *sdCard = NULL;
static sdspi_dev_handle_t compatDevHandle = -1;
static BYTE compatPdrv = 0xFF;


static bool initSpiBus(void)
{
	if(spiBusInitialized)
		return true;

	spi_bus_config_t bus_cfg = {};
	bus_cfg.mosi_io_num = SDMOSI;
	bus_cfg.miso_io_num = SDMISO;
	bus_cfg.sclk_io_num = SDCLK;
	bus_cfg.quadwp_io_num = -1;
	bus_cfg.quadhd_io_num = -1;
	bus_cfg.max_transfer_sz = 4096;

	esp_err_t err = spi_bus_initialize(SD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
	if(ESP_OK != err)
	{
		Serial.printf("! spi_bus_initialize failed: 0x%x\n", (unsigned)err);
		return false;
	}

	spiBusInitialized = true;
	return true;
}


static void printCardInfo(const sdmmc_card_t *card, const char *modeTag)
{
	uint64_t sizeMB = ((uint64_t)card->csd.capacity * (uint64_t)card->csd.sector_size) / (1024ULL * 1024ULL);
	Serial.printf("SD mounted via ESP-IDF SDSPI (%s): '%.5s' %llu MB @ %d kHz (OCR=0x%08lX)\n",
	              modeTag,
	              card->cid.name,
	              (unsigned long long)sizeMB,
	              card->real_freq_khz,
	              (unsigned long)card->ocr);
}


static bool tryStandardIdfMount(int maxFreqKhz, uint8_t maxFiles)
{
	sdmmc_host_t host = SDSPI_HOST_DEFAULT();
	host.slot = SD_SPI_HOST;
	host.max_freq_khz = maxFreqKhz;

	sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
	slot_cfg.host_id = SD_SPI_HOST;
	slot_cfg.gpio_cs = (gpio_num_t)SDCS;

	esp_vfs_fat_mount_config_t mount_cfg = {};
	mount_cfg.format_if_mount_failed = false;
	mount_cfg.max_files = maxFiles;
	mount_cfg.allocation_unit_size = 0;
	mount_cfg.disk_status_check_enable = false;

	sdCard = NULL;
	esp_err_t err = esp_vfs_fat_sdspi_mount(SD_MOUNT_POINT, &host, &slot_cfg, &mount_cfg, &sdCard);
	if(ESP_OK == err)
	{
		idfFS.setMountpoint(SD_MOUNT_POINT);
		sdMounted = true;
		manualCompatMount = false;
		printCardInfo(sdCard, "standard");
		return true;
	}

	sdCard = NULL;
	return false;
}


static bool tryBlockAddrSdscIdfMount(int maxFreqKhz, uint8_t maxFiles)
{
	sdspi_device_config_t slot_cfg = SDSPI_DEVICE_CONFIG_DEFAULT();
	slot_cfg.host_id = SD_SPI_HOST;
	slot_cfg.gpio_cs = (gpio_num_t)SDCS;

	sdspi_dev_handle_t devHandle = -1;
	if(ESP_OK != sdspi_host_init())
		return false;

	if(ESP_OK != sdspi_host_init_device(&slot_cfg, &devHandle))
		return false;

	sdmmc_host_t host = SDSPI_HOST_DEFAULT();
	host.slot = devHandle;
	host.max_freq_khz = maxFreqKhz;

	sdmmc_card_t *card = (sdmmc_card_t *)calloc(1, sizeof(sdmmc_card_t));
	if(NULL == card)
	{
		sdspi_host_remove_device(devHandle);
		return false;
	}

	if(ESP_OK != sdmmc_card_init(&host, card))
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	// Only applies to cards that reported CCS=0 (SDSC) while actually using block addressing
	if(0 != (card->ocr & SD_OCR_SDHC_CAP))
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	uint8_t sec[512];
	if(ESP_OK != sdmmc_read_sectors(card, sec, 0, 1))
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	uint16_t sig0 = sec[510] | ((uint16_t)sec[511] << 8);
	uint32_t partLba = 0;
	if(0xAA55 == sig0)
	{
		for(int p = 0; p < 4; p++)
		{
			const uint8_t *e = sec + 446 + p * 16;
			uint8_t ptype = e[4];
			uint32_t lba = (uint32_t)e[8] | ((uint32_t)e[9] << 8) |
			               ((uint32_t)e[10] << 16) | ((uint32_t)e[11] << 24);
			if((0 != ptype) && (0 != lba))
			{
				partLba = lba;
				break;
			}
		}
	}

	if(0 == partLba)
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	// Switch ESP-IDF's sdmmc driver to unshifted block addressing and verify FAT VBR at partLba
	card->ocr |= SD_OCR_SDHC_CAP;
	if(ESP_OK != sdmmc_read_sectors(card, sec, partLba, 1))
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	uint16_t partSig = sec[510] | ((uint16_t)sec[511] << 8);
	uint16_t bps = sec[11] | ((uint16_t)sec[12] << 8);
	if((0xAA55 != partSig) || (512 != bps))
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	// Register card with FatFs + VFS using ESP-IDF's native DMA sdmmc diskio driver
	BYTE pdrv = 0xFF;
	if((ESP_OK != ff_diskio_get_drive(&pdrv)) || (0xFF == pdrv))
	{
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	ff_diskio_register_sdmmc(pdrv, card);
	ff_sdmmc_set_disk_status_check(pdrv, false);

	char drv[3] = {(char)('0' + pdrv), ':', 0};
	esp_vfs_fat_conf_t vfs_cfg = {
		.base_path = SD_MOUNT_POINT,
		.fat_drive = drv,
		.max_files = maxFiles,
	};
	FATFS *fs = NULL;
	if(ESP_OK != esp_vfs_fat_register_cfg(&vfs_cfg, &fs))
	{
		ff_diskio_unregister(pdrv);
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	if(FR_OK != f_mount(fs, drv, 1))
	{
		esp_vfs_fat_unregister_path(SD_MOUNT_POINT);
		ff_diskio_unregister(pdrv);
		free(card);
		sdspi_host_remove_device(devHandle);
		return false;
	}

	sdCard = card;
	compatDevHandle = devHandle;
	compatPdrv = pdrv;
	idfFS.setMountpoint(SD_MOUNT_POINT);
	sdMounted = true;
	manualCompatMount = true;
	printCardInfo(sdCard, "block-addr SDSC compat");
	return true;
}


bool sdMount(uint8_t maxFiles)
{
	sdUnmount();

	if(!initSpiBus())
		return false;

	// Try standard ESP-IDF SDSPI mount at 20 MHz, then 4 MHz
	if(tryStandardIdfMount(20000, maxFiles))
		return true;

	delay(50);

	if(tryStandardIdfMount(4000, maxFiles))
		return true;

	delay(50);

	// Fallback for commercial small-capacity cards reporting CCS=0 while using block addressing
	if(tryBlockAddrSdscIdfMount(20000, maxFiles))
		return true;

	delay(50);

	if(tryBlockAddrSdscIdfMount(4000, maxFiles))
		return true;

	Serial.println("! SD card mount failed (check card / FAT format)");
	sdUnmount();
	return false;
}


void sdUnmount(void)
{
	idfFS.setMountpoint(NULL);

	if(sdMounted)
	{
		if(manualCompatMount)
		{
			if(0xFF != compatPdrv)
			{
				char drv[3] = {(char)('0' + compatPdrv), ':', 0};
				f_mount(NULL, drv, 0);
				esp_vfs_fat_unregister_path(SD_MOUNT_POINT);
				ff_diskio_unregister(compatPdrv);
				compatPdrv = 0xFF;
			}
			if(compatDevHandle >= 0)
			{
				sdspi_host_remove_device(compatDevHandle);
				compatDevHandle = -1;
			}
			if(NULL != sdCard)
			{
				free(sdCard);
				sdCard = NULL;
			}
		}
		else if(NULL != sdCard)
		{
			esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, sdCard);
			sdCard = NULL;
		}
		sdMounted = false;
		manualCompatMount = false;
	}

	if(spiBusInitialized)
	{
		spi_bus_free(SD_SPI_HOST);
		spiBusInitialized = false;
	}
}


fs::FS &sdFS(void)
{
	return idfFS;
}
