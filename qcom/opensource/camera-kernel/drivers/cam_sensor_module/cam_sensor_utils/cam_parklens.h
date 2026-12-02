/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _CAM_PARKLENS_H_
#define _CAM_PARKLENS_H_

#include <linux/workqueue.h>
#include "cam_sensor_io.h"

struct cam_parklens {
	struct work_struct work;
	struct i2c_settings_array settings;
	struct camera_io_master *io_master;
	struct wakeup_source *wakeup;
	unsigned int max_steps;
};

void cam_parklens_init(struct cam_parklens *park);
int cam_parklens_queue(struct cam_parklens *park, struct device *dev,
	struct camera_io_master *io_master, struct cam_cmd_buf_desc *cmd_desc,
	unsigned int max_steps);

#endif
