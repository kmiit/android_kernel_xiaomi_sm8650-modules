/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2017-2019, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022 Qualcomm Innovation Center, Inc. All rights reserved.
 */
#ifndef _CAM_OIS_CORE_H_
#define _CAM_OIS_CORE_H_

#include <linux/cma.h>
#include "cam_ois_dev.h"

int cam_ois_read_little_endian(struct cam_sensor_cci_client *client,
	uint32_t addr, uint32_t *data, enum camera_sensor_i2c_type addr_type,
	enum camera_sensor_i2c_type data_type, bool is_probing);
int cam_ois_poll_little_endian(struct cam_sensor_cci_client *client,
	uint32_t addr, uint32_t expected, uint32_t mask,
	enum camera_sensor_i2c_type data_type, enum camera_sensor_i2c_type addr_type,
	uint32_t delay_ms);
int cam_ois_publish_dev_info(struct cam_req_mgr_device_info *info);
int cam_ois_establish_link(struct cam_req_mgr_core_dev_link_setup *link);
int cam_ois_apply_request(struct cam_req_mgr_apply_request *apply);
int cam_ois_flush_request(struct cam_req_mgr_flush_request *flush);
#define OIS_ENDIANNESS_MASK_FW              0x0F
#define OIS_ENDIANNESS_MASK_INPUTPARAM      0xF0


/**
 * @power_info: power setting info to control the power
 *
 * This API construct the default ois power setting.
 *
 * @return Status of operation. Negative in case of error. Zero otherwise.
 */
int32_t cam_ois_construct_default_power_setting(
	struct cam_sensor_power_ctrl_t *power_info);


int cam_ois_driver_cmd(struct cam_ois_ctrl_t *e_ctrl, void *arg);

/**
 * @o_ctrl: OIS ctrl structure
 *
 * This API handles the shutdown ioctl/close
 */
void cam_ois_shutdown(struct cam_ois_ctrl_t *o_ctrl);
void cam_ois_release_fw_cache(struct cam_ois_ctrl_t *o_ctrl);

struct completion *cam_ois_get_i3c_completion(uint32_t index);

#endif
/* _CAM_OIS_CORE_H_ */
