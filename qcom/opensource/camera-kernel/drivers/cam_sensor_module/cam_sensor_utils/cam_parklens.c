// SPDX-License-Identifier: GPL-2.0-only

#include <linux/i2c.h>
#include <linux/pm_wakeup.h>
#include "cam_debug_util.h"
#include "cam_parklens.h"
#include "cam_sensor_util.h"

#define CAM_OIS_PARK_DELAY_MS 100

/*
 * Queueing hands the bus and power settings to the worker. Controller
 * callers hold their device mutex and must stop the worker before using
 * those settings again. The worker never takes the device mutex.
 */
int cam_parklens_power_down(struct cam_parklens *park)
{
	struct mutex *power_lock;
	int rc;

	if (!park->powered)
		return 0;

	power_lock = camera_io_lock_cci_power(park->io_master);
	rc = cam_sensor_util_power_down(park->power_info, park->soc_info);
	if (!rc) {
		camera_io_release(park->io_master);
		park->powered = false;
	}
	if (power_lock)
		mutex_unlock(power_lock);

	park->power_down_rc = rc;
	return rc;
}

void cam_parklens_free_power_settings(struct cam_parklens *park)
{
	struct cam_sensor_power_ctrl_t *power_info = park->power_info;

	kfree(power_info->power_setting);
	kfree(power_info->power_down_setting);
	power_info->power_setting = NULL;
	power_info->power_down_setting = NULL;
	power_info->power_setting_size = 0;
	power_info->power_down_setting_size = 0;
}

static void cam_parklens_work(struct work_struct *work)
{
	struct cam_parklens *park = container_of(work, struct cam_parklens, work);
	struct i2c_settings_list *setting;
	unsigned int step = 0, elapsed = 0;
	unsigned int delay;
	bool ois = park->max_steps == UINT_MAX;
	int rc;

	list_for_each_entry(setting, &park->settings.list_head, list) {
		if (READ_ONCE(park->stop) || step++ >= park->max_steps ||
		    (ois && elapsed >= CAM_OIS_PARK_DELAY_MS))
			break;

		delay = setting->i2c_settings.delay;
		if (ois)
			delay = min_t(unsigned int, delay, CAM_OIS_PARK_DELAY_MS - elapsed);
		else if (delay < 10 || delay >= 100)
			delay = 10;
		setting->i2c_settings.delay = 0;

		rc = cam_sensor_util_i2c_apply_setting(park->io_master, setting);
		if (rc) {
			CAM_ERR(MI_PARKLENS, "Failed to park lens: %d", rc);
			break;
		}

		if (delay)
			wait_event_hrtimeout(park->wait, READ_ONCE(park->stop), ms_to_ktime(delay));
		elapsed += delay;
	}

	if (!READ_ONCE(park->stop)) {
		rc = cam_parklens_power_down(park);
		if (rc)
			CAM_ERR(MI_PARKLENS, "Lens power-down failed: %d", rc);
		else
			cam_parklens_free_power_settings(park);
	}

	delete_request(&park->settings);
	wakeup_source_unregister(park->wakeup);
}

void cam_parklens_init(struct cam_parklens *park, struct camera_io_master *io_master,
	struct cam_hw_soc_info *soc_info, struct cam_sensor_power_ctrl_t *power_info)
{
	INIT_WORK(&park->work, cam_parklens_work);
	init_waitqueue_head(&park->wait);
	INIT_LIST_HEAD(&park->settings.list_head);
	park->io_master = io_master;
	park->soc_info = soc_info;
	park->power_info = power_info;
}

int cam_parklens_queue(struct cam_parklens *park, struct cam_cmd_buf_desc *cmd_desc,
	unsigned int max_steps)
{
	int rc;

	if (!park->powered)
		return -EINVAL;

	park->settings.request_id = 0;
	park->settings.is_settings_valid = 1;
	rc = cam_sensor_i2c_command_parser(park->io_master, &park->settings, cmd_desc, 1, NULL);
	if (rc || list_empty(&park->settings.list_head)) {
		delete_request(&park->settings);
		return rc ?: -EINVAL;
	}

	park->max_steps = max_steps;
	park->wakeup = wakeup_source_register(park->soc_info->dev, "camera-parklens");
	if (!park->wakeup) {
		delete_request(&park->settings);
		return -ENOMEM;
	}

	WRITE_ONCE(park->stop, false);
	park->owns_power = true;
	__pm_stay_awake(park->wakeup);
	schedule_work(&park->work);
	return 0;
}

void cam_parklens_stop(struct cam_parklens *park)
{
	if (!park->owns_power)
		return;

	WRITE_ONCE(park->stop, true);
	wake_up(&park->wait);
	flush_work(&park->work);
	park->owns_power = false;
}

int cam_parklens_resume(struct cam_parklens *park)
{
	int rc;

	cam_parklens_stop(park);
	if (!park->power_down_rc)
		return 0;

	/* Finish a failed power-down before attempting a fresh power-up. */
	rc = cam_parklens_power_down(park);
	if (!rc)
		cam_parklens_free_power_settings(park);

	return rc;
}

bool cam_parklens_bus_matches(struct cam_parklens *park, u16 slave_addr, u8 freq_mode)
{
	struct camera_io_master *io = park->io_master;

	if (io->master_type == CCI_MASTER)
		return io->cci_client->sid == (slave_addr >> 1) &&
			io->cci_client->i2c_freq_mode == freq_mode;
	if (io->master_type == I2C_MASTER)
		return io->client->addr == slave_addr;

	return false;
}
