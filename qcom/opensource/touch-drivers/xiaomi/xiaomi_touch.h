/* SPDX-License-Identifier: GPL-2.0 */

#ifndef __XIAOMI__TOUCH_H
#define __XIAOMI__TOUCH_H

#include <linux/xiaomi_touch.h>
#include <linux/types.h>

/*
 * Touch host processing (THP).
 *
 * With THP the touch IC streams raw capacitance frames and a userspace
 * daemon (Xiaomi's touch_report) computes the touch points, writing them
 * back into the touchscreen's own evdev node. xiaomi_touch provides the
 * daemon facing interface (frame ring, shared memory, command queue and
 * the legacy ioctl ABI it speaks); the touchscreen driver provides the
 * frames and executes the daemon's commands on the IC.
 */

/* Mode ids >= XIAOMI_THP_CMD_BASE are THP commands (daemon -> driver). */
#define XIAOMI_THP_CMD_BASE 1000

enum xiaomi_thp_cmd {
	XIAOMI_THP_LOCK_SCAN_MODE = XIAOMI_THP_CMD_BASE + 0,
	XIAOMI_THP_FOD_DOWNUP = XIAOMI_THP_CMD_BASE + 1,
	XIAOMI_THP_SELF_CAP_SCAN = XIAOMI_THP_CMD_BASE + 2,
	XIAOMI_THP_REPORT_POINT_SWITCH = XIAOMI_THP_CMD_BASE + 3,
	XIAOMI_THP_HAL_INIT_READY = XIAOMI_THP_CMD_BASE + 4,
	XIAOMI_THP_HAL_CHARGING_STATUS = XIAOMI_THP_CMD_BASE + 10,
	XIAOMI_THP_HAL_REPORT_RATE = XIAOMI_THP_CMD_BASE + 11,
	XIAOMI_THP_HAL_DISPLAY_FPS = XIAOMI_THP_CMD_BASE + 12,
	XIAOMI_THP_KNOCK_FRAME_COUNT = XIAOMI_THP_CMD_BASE + 13,
	XIAOMI_THP_HAL_TOUCH_SENSOR = XIAOMI_THP_CMD_BASE + 15,
	XIAOMI_THP_CALIBRATION = XIAOMI_THP_CMD_BASE + 16,
};

/* Mode ids below XIAOMI_THP_CMD_BASE understood by the daemon (driver -> daemon). */
enum xiaomi_thp_daemon_mode {
	XIAOMI_THP_MODE_GAME = 0,
	XIAOMI_THP_MODE_ACTIVE = 1,
	XIAOMI_THP_MODE_EDGE_FILTER = 7,
	XIAOMI_THP_MODE_ORIENTATION = 8,
	XIAOMI_THP_MODE_GRIP = 15,
};

/**
 * struct xiaomi_touch_thp_ops - Callbacks of a touchscreen driver supporting THP.
 * @cmd:         Execute a THP command (enum xiaomi_thp_cmd) sent by the daemon.
 *               Called in process context, may sleep.
 * @host_attach: The daemon attached (true) or went away / stalled (false).
 *               The driver switches the IC between host processing and on-chip
 *               coordinate reporting and, on attach, replays its current state
 *               (rate, orientation, ...) with xiaomi_touch_thp_send(). Called from
 *               a workqueue, may sleep.
 * @tx_num:      Number of force (tx) channels.
 * @rx_num:      Number of sense (rx) channels.
 */
struct xiaomi_touch_thp_ops {
	int (*cmd)(void *private, int cmd, int value);
	void (*host_attach)(void *private, bool attached);
	int (*tx_num)(void *private);
	int (*rx_num)(void *private);
};

/*
 * Interface for interacting with Xiaomi touch functionality.
 * Provides methods to configure and query touch-related modes.
 */
struct xiaomi_touch_interface {
	/**
	 * set_mode_value: - Sets the value of a specified mode.
	 * @private: Private data from the touchscreen driver.
	 * @type: The mode to configure.
	 * @value: The value to assign to the mode (e.g., enable/disable or a parameter).
	 *
	 * Returns: 0 on success, or a negative error code on failure.
	 */
	int (*set_mode_value)(void *private, enum touch_mode mode, int value);

	/**
	 * get_mode_value: - Retrieves the current value of a specified mode.
	 * @private: Private data from the touchscreen driver.
	 * @type: The mode to query.
	 *
	 * Returns: The current value of the mode on success, or a negative error code on failure.
	 */
	int (*get_mode_value)(void *private, enum touch_mode mode);

	/**
	 * grip_zones: - Optional. Lists the grip rejection zones in effect.
	 * @private: Pointer to private data for the touch driver.
	 * @buf: PAGE_SIZE sysfs buffer.
	 *
	 * One line with the panel size ("<width> <height>"), then one line
	 * per zone: "<type> <x0> <y0> <x1> <y1>", in panel pixels of the
	 * natural orientation; type 0 is a corner, 1 an edge, 2 a dead zone.
	 *
	 * Return: Number of bytes written, or a negative error code.
	 */
	ssize_t (*grip_zones)(void *private, char *buf);

	/*
	 * Optional THP support, see struct xiaomi_touch_thp_ops. Only honoured
	 * for TOUCH_ID_PRIMARY; leave NULL if the driver has no THP support.
	 */
	const struct xiaomi_touch_thp_ops *thp;

	/*
	 * Private data from the touchscreen driver.
	 * This typically contains the core data necessary for the callbacks.
	 */
	void *private;
};

enum touch_id {
	TOUCH_ID_PRIMARY,
	TOUCH_ID_SECONDARY,
	TOUCH_ID_NUM,
};

/**
 * register_xiaomi_touch_client: - Register a client of xiaomi touch.
 * @touch_id: Type of the touchscreen this client belongs to.
 * @interface: Implemented interface providing the callbacks to get/set modes.
 *
 * Stores a pointer to the interface and associates the provided touch_id with it.
 * The interface must be held in memory until unregister_xiaomi_touch_client is called.
 */
int register_xiaomi_touch_client(enum touch_id touch_id,
				 struct xiaomi_touch_interface *interface);

/**
 * unregister_xiaomi_touch_client: - Unregister a client of xiaomi touch.
 * @touch_id: Type of the touchscreen whose client should be unregistered.
 */
int unregister_xiaomi_touch_client(enum touch_id touch_id);

enum oneshot_sensor_type {
	ONESHOT_SENSOR_SINGLE_TAP,
	ONESHOT_SENSOR_DOUBLE_TAP,
	ONESHOT_SENSOR_FOD_PRESS,
	ONESHOT_SENSOR_TYPE_NUM,
};

/**
 * notify_oneshot_sensor: - Update the value of a oneshot sensor and notify user space.
 * @sensor_type: Which sensors value to update.
 * @value:       Sensor event value.
 *
 * Updates the pending_event value of a oneshot sensor and notifies
 * user space about it. When userspace reads the value, it will be
 * reset to 0. value is usually 0/1 to indicate that the event
 * happened or was revoked.
 */
int notify_oneshot_sensor(enum oneshot_sensor_type sensor_type, int value);

/**
 * xiaomi_touch_set_suspend_state: - Report the touchscreen power state.
 * @suspended: true once the touchscreen is suspended, false once resumed.
 *
 * Exposed as the suspend_state node, which the THP daemon polls.
 */
void xiaomi_touch_set_suspend_state(bool suspended);

/**
 * xiaomi_touch_thp_frame_begin: - Get the ring slot for the next THP frame.
 * @size: Out: capacity of the returned buffer in bytes.
 *
 * Single producer only (the touchscreen's irq thread). The returned buffer
 * stays private to the caller until xiaomi_touch_thp_frame_commit().
 * Returns NULL if THP is not active.
 */
void *xiaomi_touch_thp_frame_begin(size_t *size);

/**
 * xiaomi_touch_thp_frame_commit: - Publish the frame filled after _begin().
 * @len: Number of valid bytes, 0 to discard the slot.
 */
void xiaomi_touch_thp_frame_commit(size_t len);

/**
 * xiaomi_touch_thp_send: - Queue a mode change for the THP daemon.
 * @mode:  Daemon mode id (enum xiaomi_thp_daemon_mode or THP command id).
 * @value: Mode value.
 *
 * Never blocks. Dropped (returns -ENOTCONN) while no daemon is attached;
 * drivers replay their state from the host_attach callback instead.
 */
int xiaomi_touch_thp_send(int mode, int value);

/**
 * xiaomi_touch_thp_send_long: - Queue a multi-value mode change for the daemon.
 * @mode:   Daemon mode id.
 * @values: Values.
 * @count:  Number of values.
 */
int xiaomi_touch_thp_send_long(int mode, const int *values, int count);

/**
 * xiaomi_touch_thp_host_attached: - Whether a THP daemon is currently attached.
 */
bool xiaomi_touch_thp_host_attached(void);

#endif
