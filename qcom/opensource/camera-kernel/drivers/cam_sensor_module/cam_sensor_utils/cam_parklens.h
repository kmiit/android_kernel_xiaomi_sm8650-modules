/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _CAM_PARKLENS_H_
#define _CAM_PARKLENS_H_

#include <linux/wait.h>
#include <linux/workqueue.h>
#include "cam_sensor_io.h"

struct cam_parklens {
	struct work_struct work;
	wait_queue_head_t wait;
	struct i2c_settings_array settings;
	struct camera_io_master *io_master;
	struct cam_hw_soc_info *soc_info;
	struct cam_sensor_power_ctrl_t *power_info;
	struct wakeup_source *wakeup;
	unsigned int max_steps;
	bool stop;
	bool owns_power;
	bool powered;
	int power_down_rc;
};

void cam_parklens_init(struct cam_parklens *park, struct camera_io_master *io_master,
	struct cam_hw_soc_info *soc_info, struct cam_sensor_power_ctrl_t *power_info);
int cam_parklens_queue(struct cam_parklens *park, struct cam_cmd_buf_desc *cmd_desc,
	unsigned int max_steps);
void cam_parklens_stop(struct cam_parklens *park);
int cam_parklens_resume(struct cam_parklens *park);
int cam_parklens_power_down(struct cam_parklens *park);
void cam_parklens_free_power_settings(struct cam_parklens *park);
bool cam_parklens_bus_matches(struct cam_parklens *park, u16 slave_addr, u8 freq_mode);

#endif
