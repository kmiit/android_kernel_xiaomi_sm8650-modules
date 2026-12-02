// SPDX-License-Identifier: GPL-2.0-only
/*
 * SEM1217S firmware update sequence based on Xiaomi's camera driver.
 */

#include <asm/unaligned.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/moduleparam.h>
#include <linux/slab.h>

#include "cam_debug_util.h"
#include "sem1217s.h"

#define SEM1217S_OIS_CTRL		0x0000
#define SEM1217S_OIS_STATUS		0x0001
#define SEM1217S_AF_CTRL		0x0200
#define SEM1217S_AF_STATUS		0x0201
#define SEM1217S_FW_UPDATE_CTRL		0x1000
#define SEM1217S_FW_UPDATE_ERR		0x1001
#define SEM1217S_FW_CHECKSUM		0x1002
#define SEM1217S_APP_VERSION		0x1008
#define SEM1217S_DATA_BUFFER		0x1100

#define SEM1217S_STATE_READY		0x01
#define SEM1217S_STATE_FW_UPDATE	0x02
#define SEM1217S_START_UPDATE_256	0x07
#define SEM1217S_RESET_REQUEST		0x80
#define SEM1217S_FW_SIZE		(48 * 1024)
#define SEM1217S_FW_VERSION_OFFSET	(SEM1217S_FW_SIZE - 12)
#define SEM1217S_CHUNK_SIZE		256

static int semco_ois_fw_update_op;
module_param(semco_ois_fw_update_op, int, 0644);

static int sem1217s_read(struct cam_ois_ctrl_t *o_ctrl, u16 addr, u8 *data, size_t len)
{
	int rc;

	rc = camera_io_dev_read_seq(&o_ctrl->io_master_info, addr, data,
		CAMERA_SENSOR_I2C_TYPE_WORD, CAMERA_SENSOR_I2C_TYPE_BYTE, len);
	cam_cci_record_io_result(&o_ctrl->cci_error, &o_ctrl->io_master_info, rc);
	if (rc)
		CAM_ERR(CAM_OIS, "SEM1217S read at 0x%04x failed: %d", addr, rc);

	return rc;
}

static int sem1217s_write(struct cam_ois_ctrl_t *o_ctrl,
	struct cam_sensor_i2c_reg_array *regs, u16 addr, const u8 *data, u16 len)
{
	struct cam_sensor_i2c_reg_setting setting = {
		.reg_setting = regs,
		.size = len,
		.addr_type = CAMERA_SENSOR_I2C_TYPE_WORD,
		.data_type = CAMERA_SENSOR_I2C_TYPE_BYTE,
	};
	int i, rc;

	for (i = 0; i < len; i++) {
		regs[i].reg_addr = addr;
		regs[i].reg_data = data[i];
	}

	rc = camera_io_dev_write_continuous(&o_ctrl->io_master_info, &setting,
		CAM_SENSOR_I2C_WRITE_SEQ);
	cam_cci_record_io_result(&o_ctrl->cci_error, &o_ctrl->io_master_info, rc);
	if (rc)
		CAM_ERR(CAM_OIS, "SEM1217S write at 0x%04x failed: %d", addr, rc);

	return rc;
}

static int sem1217s_stop_if_active(struct cam_ois_ctrl_t *o_ctrl,
	struct cam_sensor_i2c_reg_array *regs, u16 status_addr, u16 ctrl_addr)
{
	const u8 off = 0;
	u8 status;
	int rc;

	rc = sem1217s_read(o_ctrl, status_addr, &status, 1);
	if (rc || status == SEM1217S_STATE_READY)
		return rc;

	return sem1217s_write(o_ctrl, regs, ctrl_addr, &off, 1);
}

static int sem1217s_update(struct cam_ois_ctrl_t *o_ctrl,
	struct cam_sensor_i2c_reg_array *regs, const u8 *fw, u32 current_version,
	u32 new_version)
{
	u8 data[sizeof(u32)];
	u16 checksum = 0;
	size_t offset, i;
	int rc;

	if (current_version) {
		rc = sem1217s_stop_if_active(o_ctrl, regs, SEM1217S_OIS_STATUS, SEM1217S_OIS_CTRL);
		if (rc)
			return rc;
		rc = sem1217s_stop_if_active(o_ctrl, regs, SEM1217S_AF_STATUS, SEM1217S_AF_CTRL);
		if (rc)
			return rc;
	}

	data[0] = SEM1217S_START_UPDATE_256;
	rc = sem1217s_write(o_ctrl, regs, SEM1217S_FW_UPDATE_CTRL, data, 1);
	if (rc)
		return rc;
	msleep(60);

	rc = sem1217s_read(o_ctrl, SEM1217S_OIS_STATUS, data, 1);
	if (rc)
		return rc;
	if (data[0] != SEM1217S_STATE_FW_UPDATE)
		return -EIO;

	rc = sem1217s_read(o_ctrl, SEM1217S_APP_VERSION, data, sizeof(data));
	if (rc)
		return rc;
	if (get_unaligned_le32(data))
		return -EIO;

	for (offset = 0; offset < SEM1217S_FW_SIZE; offset += SEM1217S_CHUNK_SIZE) {
		for (i = 0; i < SEM1217S_CHUNK_SIZE; i += sizeof(u16))
			checksum += get_unaligned_le16(fw + offset + i);

		rc = sem1217s_write(o_ctrl, regs, SEM1217S_DATA_BUFFER, fw + offset,
			SEM1217S_CHUNK_SIZE);
		if (rc)
			return rc;
		msleep(20);
	}

	put_unaligned_le16(checksum, data);
	rc = sem1217s_write(o_ctrl, regs, SEM1217S_FW_CHECKSUM, data, sizeof(checksum));
	if (rc)
		return rc;
	msleep(200);

	rc = sem1217s_read(o_ctrl, SEM1217S_FW_CHECKSUM, data, sizeof(checksum));
	if (rc)
		return rc;
	CAM_DBG(CAM_OIS, "SEM1217S firmware checksum 0x%04x", get_unaligned_le16(data));

	rc = sem1217s_read(o_ctrl, SEM1217S_FW_UPDATE_ERR, data, 1);
	if (rc)
		return rc;
	if (data[0]) {
		CAM_ERR(CAM_OIS, "SEM1217S firmware update status 0x%02x", data[0]);
		return -EIO;
	}

	data[0] = SEM1217S_RESET_REQUEST;
	rc = sem1217s_write(o_ctrl, regs, SEM1217S_FW_UPDATE_CTRL, data, 1);
	if (rc)
		return rc;
	msleep(200);

	rc = sem1217s_read(o_ctrl, SEM1217S_APP_VERSION, data, sizeof(data));
	if (rc)
		return rc;
	if (get_unaligned_le32(data) != new_version)
		return -EIO;

	return 0;
}

int sem1217s_ois_fw_download(struct cam_ois_ctrl_t *o_ctrl)
{
	char name[MAX_OIS_NAME_SIZE + sizeof(".prog")];
	struct cam_sensor_i2c_reg_array *regs;
	const struct firmware *fw;
	u8 data[sizeof(u32)];
	u32 current_version, new_version;
	int rc;

	snprintf(name, sizeof(name), "%s.prog", o_ctrl->ois_name);
	rc = request_firmware(&fw, name, o_ctrl->soc_info.dev);
	if (rc) {
		CAM_ERR(CAM_OIS, "Failed to load %s: %d", name, rc);
		return rc;
	}

	if (fw->size < SEM1217S_FW_SIZE) {
		CAM_ERR(CAM_OIS, "SEM1217S firmware %s is too short: %zu bytes", name, fw->size);
		rc = -EINVAL;
		goto release_fw;
	}

	rc = sem1217s_read(o_ctrl, SEM1217S_APP_VERSION, data, sizeof(data));
	if (rc)
		goto release_fw;

	current_version = get_unaligned_le32(data);
	new_version = get_unaligned_le32(fw->data + SEM1217S_FW_VERSION_OFFSET);
	if (current_version == new_version && READ_ONCE(semco_ois_fw_update_op) != 1)
		goto release_fw;

	regs = kcalloc(SEM1217S_CHUNK_SIZE, sizeof(*regs), GFP_KERNEL);
	if (!regs) {
		rc = -ENOMEM;
		goto release_fw;
	}

	rc = sem1217s_update(o_ctrl, regs, fw->data, current_version, new_version);
	kfree(regs);
	if (rc)
		CAM_ERR(CAM_OIS, "SEM1217S update from 0x%x to 0x%x failed: %d",
			current_version, new_version, rc);
	else
		CAM_INFO(CAM_OIS, "SEM1217S updated to firmware 0x%x", new_version);

release_fw:
	release_firmware(fw);
	return rc;
}
