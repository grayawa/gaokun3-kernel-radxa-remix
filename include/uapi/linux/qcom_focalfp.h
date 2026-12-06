/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * UAPI for Qualcomm QSEECOM FocalTech FTE7001 fingerprint driver.
 */
#ifndef _UAPI_LINUX_QCOM_FOCALFP_H
#define _UAPI_LINUX_QCOM_FOCALFP_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FOCALFP_IOC_MAGIC		'F'

/* FocalTech fingerpr.mbn QSEECOM TA commands */
#define FOCALFP_TA_CMD_SPI_READ_ALT	0x8000
#define FOCALFP_TA_CMD_SPI_WRITE_ALT	0x8001
#define FOCALFP_TA_CMD_SPI_PROBE_ALT	0x8002
#define FOCALFP_TA_CMD_SPI_MODE_ALT	0x8003

#define FOCALFP_TA_CMD_SPI_READ		0x8020
#define FOCALFP_TA_CMD_SPI_WRITE	0x8021
#define FOCALFP_TA_CMD_SPI_PROBE	0x8022
#define FOCALFP_TA_CMD_SPI_MODE		0x8023
#define FOCALFP_TA_CMD_ENROLL		0x8026
#define FOCALFP_TA_CMD_VERIFY		0x8027
#define FOCALFP_TA_CMD_TPL_OP		0x8029
#define FOCALFP_TA_CMD_CAPTURE_IMAGE	0x802c
#define FOCALFP_TA_CMD_GET_IMAGE	0x802d
#define FOCALFP_TA_CMD_GET_TPL_COUNT	0x802f
#define FOCALFP_TA_CMD_DEL_ALL		0x8030
#define FOCALFP_TA_CMD_INIT_STATUS	0x8031

#define FOCALFP_TA_STATUS_OK		0x5aa5
#define FOCALFP_MAX_PAYLOAD_SIZE	(32768 - 12)

/**
 * struct focalfp_ta_cmd - Execute a raw command against fingerpr.mbn.
 * @cmd:       TA command ID (e.g. FOCALFP_TA_CMD_SPI_READ).
 * @tx_len:    Number of request payload bytes at @tx_buf.
 * @rx_len:    Number of response payload bytes expected at @rx_buf.
 * @ta_status: Output TA status word from req[0..3] (0x5aa5 on success).
 * @tx_buf:    Userspace pointer to TX payload (may be 0 if @tx_len == 0).
 * @rx_buf:    Userspace pointer to RX buffer (may be 0 if @rx_len == 0).
 */
struct focalfp_ta_cmd {
	__u32 cmd;
	__u32 tx_len;
	__u32 rx_len;
	__u32 ta_status;
	__u64 tx_buf;
	__u64 rx_buf;
};

/**
 * struct focalfp_spi_xfer - Perform a half-duplex SPI write and/or read via TA.
 * @tx_len:   Bytes to write via FOCALFP_TA_CMD_SPI_WRITE (0 to skip write).
 * @rx_len:   Bytes to read via FOCALFP_TA_CMD_SPI_READ (0 to skip read).
 * @delay_us: Optional delay in microseconds between write and read.
 * @flags:    Reserved (must be 0).
 * @tx_buf:   Userspace pointer to TX buffer.
 * @rx_buf:   Userspace pointer to RX buffer.
 */
struct focalfp_spi_xfer {
	__u32 tx_len;
	__u32 rx_len;
	__u32 delay_us;
	__u32 flags;
	__u64 tx_buf;
	__u64 rx_buf;
};

/**
 * struct focalfp_probe_result - Result of built-in 0x8022 SPI probe.
 * @ta_status: TA status word (0x5aa5 on success).
 * @len:       Number of valid bytes in @data (typically 7).
 * @data:      Raw bytes read from MCU after sending 02 00 01 3a 3b.
 */
struct focalfp_probe_result {
	__u32 ta_status;
	__u32 len;
	__u8 data[16];
};

/**
 * struct focalfp_info - Device state and capabilities.
 * @app_id:         Loaded QSEE TA application ID (0 if not loaded).
 * @irq_count:      Total number of GPIO interrupt events observed.
 * @flags:          Bit 0 = TA loaded, Bit 1 = reset GPIO present, Bit 2 = IRQ present.
 * @reserved:       Reserved (0).
 */
struct focalfp_info {
	__u32 app_id;
	__u32 flags;
	__u64 irq_count;
	__u64 reserved;
};

#define FOCALFP_INFO_FLAG_LOADED	(1U << 0)
#define FOCALFP_INFO_FLAG_HAS_RESET	(1U << 1)
#define FOCALFP_INFO_FLAG_HAS_IRQ	(1U << 2)

#define FOCALFP_IOC_GET_INFO		_IOR(FOCALFP_IOC_MAGIC, 0x01, struct focalfp_info)
#define FOCALFP_IOC_PROBE		_IOR(FOCALFP_IOC_MAGIC, 0x02, struct focalfp_probe_result)
#define FOCALFP_IOC_TA_CMD		_IOWR(FOCALFP_IOC_MAGIC, 0x03, struct focalfp_ta_cmd)
#define FOCALFP_IOC_SPI_XFER		_IOWR(FOCALFP_IOC_MAGIC, 0x04, struct focalfp_spi_xfer)
#define FOCALFP_IOC_RESET		_IO(FOCALFP_IOC_MAGIC, 0x05)

#endif /* _UAPI_LINUX_QCOM_FOCALFP_H */
