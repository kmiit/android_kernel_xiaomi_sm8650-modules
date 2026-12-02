// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/pm_wakeup.h>
#include "cam_debug_util.h"
#include "cam_parklens.h"
#include "cam_sensor_util.h"

static void cam_parklens_work(struct work_struct *work)
{
	struct cam_parklens *park = container_of(work, struct cam_parklens, work);
	struct i2c_settings_list *setting;
	unsigned int step = 0;
	unsigned int elapsed = 0;
	unsigned int delay;
	int rc;

	list_for_each_entry(setting, &park->settings.list_head, list) {
		if (step++ >= park->max_steps || elapsed >= 1000)
			break;

		delay = setting->i2c_settings.delay;
		if (delay < 10 || delay >= 100)
			delay = 10;
		setting->i2c_settings.delay = 0;

		rc = cam_sensor_util_i2c_apply_setting(park->io_master, setting);
		if (rc) {
			CAM_ERR(MI_PARKLENS, "Failed to park lens: %d", rc);
			break;
		}
		msleep(delay);
		elapsed += delay;
	}

	delete_request(&park->settings);
	wakeup_source_unregister(park->wakeup);
}

void cam_parklens_init(struct cam_parklens *park)
{
	INIT_WORK(&park->work, cam_parklens_work);
	INIT_LIST_HEAD(&park->settings.list_head);
}

/* Call under the controller mutex after draining any previous park work. */
int cam_parklens_queue(struct cam_parklens *park, struct device *dev,
	struct camera_io_master *io_master, struct cam_cmd_buf_desc *cmd_desc,
	unsigned int max_steps)
{
	int rc;

	park->settings.request_id = 0;
	park->settings.is_settings_valid = 1;
	rc = cam_sensor_i2c_command_parser(io_master, &park->settings, cmd_desc, 1, NULL);
	if (rc || list_empty(&park->settings.list_head)) {
		delete_request(&park->settings);
		return rc ?: -EINVAL;
	}

	park->io_master = io_master;
	park->max_steps = max_steps;
	park->wakeup = wakeup_source_register(dev, "camera-parklens");
	if (!park->wakeup) {
		delete_request(&park->settings);
		return -ENOMEM;
	}

	__pm_stay_awake(park->wakeup);
	schedule_work(&park->work);
	return 0;
}
