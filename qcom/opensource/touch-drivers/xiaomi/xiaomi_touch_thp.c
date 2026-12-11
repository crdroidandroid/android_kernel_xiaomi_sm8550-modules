// SPDX-License-Identifier: GPL-2.0
/*
 * Xiaomi touch - touch host processing (THP) daemon interface.
 *
 * Implements the kernel side of the protocol spoken by Xiaomi's THP daemon
 * (touch_report): a frame ring handed out one frame per read of the
 * update_rawdata node through a shared memory page, a command queue towards
 * the daemon (touch_thp_cmd) and the legacy SET_CUR_VALUE ioctl it uses to
 * send commands back. On top of what stock provides:
 *  - the daemon's presence is tracked. The touchscreen driver keeps using
 *    on-chip coordinates until the daemon is ready, and falls back to them
 *    when the daemon exits or stops consuming frames, so touch never dies
 *    with the daemon;
 *  - nothing ever blocks waiting for the daemon;
 *  - bounded, lock protected rings with drop accounting (touch_thp_stats).
 *
 * Copyright (C) 2026 The LineageOS Project
 */

#define pr_fmt(fmt) "xiaomi_touch_thp: " fmt

#include "xiaomi_touch.h"
#include "xiaomi_touch_thp.h"

#include <linux/atomic.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/kernfs.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/proc_fs.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

/* Shared memory: page 0 = frame handed to the daemon, page 1 = daemon's diff/raw copy. */
#define THP_SHM_SIZE (2 * PAGE_SIZE)

/* Frame ring. Power of two; at most THP_SLOTS - 1 frames are queued. */
#define THP_SLOTS 16
#define THP_SLOT_SIZE PAGE_SIZE

/* Command records towards the daemon. It reads at most 0x200 bytes per command. */
#define THP_CMD_INTS 128
#define THP_CMD_DEPTH 16

/* Legacy ioctl command codes of the daemon (_IO('T', nr), int buffer argument). */
#define THP_LEGACY_SET_CUR_VALUE 0
#define THP_LEGACY_SET_LONG_VALUE 7

/* Delay between the daemon's HAL_INIT_READY and switching the IC to host processing. */
#define THP_ATTACH_DELAY_MS 500
/* The daemon is considered stalled if frames back up for this long without a read. */
#define THP_STALL_NS (1000 * NSEC_PER_MSEC)
/* While stalled, nudge the daemon this often to find out whether it recovered. */
#define THP_STALL_PROBE_MS 1000
/* A stall within this long after attaching doubles the re-attach delay (up to 32 s). */
#define THP_FLAP_WINDOW_NS (10ULL * NSEC_PER_SEC)
#define THP_MAX_BACKOFF 32

/*
 * The daemon's frame thread reads update_rawdata, its processing thread writes
 * touch_thp_mem_notify once per processed frame. If set, this many frames read
 * without such a write mark the daemon as stalled (processing thread hung).
 */
static unsigned int heartbeat_frames;
module_param(heartbeat_frames, uint, 0644);
MODULE_PARM_DESC(heartbeat_frames,
		 "Frames the THP daemon may read without processing one before it counts as stalled (0 = off)");

#define THP_BUF_NODE_SIZE 256
#define THP_HAL_VERSION_SIZE 64

struct thp_cmd_rec {
	u32 count;
	s32 data[THP_CMD_INTS];
};

struct thp_buf_node {
	struct mutex lock;
	size_t len;
	char data[THP_BUF_NODE_SIZE];
};

static void thp_attach_handler(struct work_struct *work);
static void thp_stall_probe_handler(struct work_struct *work);

static struct {
	/* Protects iface and the attach state machine. */
	struct mutex lock;
	struct xiaomi_touch_interface *iface;
	struct device *dev;

	/* Frame ring, single producer (touchscreen irq thread). */
	spinlock_t ring_lock;
	u8 *ring;
	u32 ring_len[THP_SLOTS];
	unsigned int head; /* next frame to hand out */
	unsigned int tail; /* next slot to fill */
	u64 backlog_since_ns; /* time the ring last became non-empty */
	void *shm;

	/* Command queue towards the daemon. */
	spinlock_t cmd_lock;
	DECLARE_KFIFO(cmd_fifo, struct thp_cmd_rec, THP_CMD_DEPTH);

	/* Daemon presence. */
	struct file *host_file; /* file that mapped page 0: the daemon */
	pid_t host_tgid;
	bool host_ready; /* HAL_INIT_READY received since the daemon attached */
	bool stalled;
	bool applied; /* attach state last reported to the driver */
	bool accepting; /* frames are accepted into the ring */
	unsigned int stall_backoff; /* re-attach delay after a stall, in probe periods */
	u64 attached_at_ns;
	atomic64_t last_read_ns;
	atomic_t frames_since_heartbeat;
	bool heartbeat_seen;
	struct delayed_work attach_work;
	struct delayed_work stall_probe_work;

	/* Nodes. */
	struct kernfs_node *kn_rawdata;
	struct kernfs_node *kn_cmd;
	struct kernfs_node *kn_suspend;
	atomic_t suspend_state;
	struct thp_buf_node cmd_data;
	struct thp_buf_node abnormal_event;
	char hal_version[THP_HAL_VERSION_SIZE];
	struct proc_dir_entry *proc_hal_version;

	/* Statistics. */
	atomic64_t frames;
	atomic64_t frames_read;
	atomic64_t frames_dropped;
	atomic64_t frames_discarded;
	atomic64_t cmds_sent;
	atomic64_t cmds_dropped;
	atomic64_t cmds_received;
	atomic64_t heartbeats;
	atomic_t attaches;
	atomic_t stalls;
} thp = {
	.attach_work = __DELAYED_WORK_INITIALIZER(thp.attach_work,
						  thp_attach_handler, 0),
	.stall_probe_work = __DELAYED_WORK_INITIALIZER(thp.stall_probe_work,
						       thp_stall_probe_handler, 0),
	.lock = __MUTEX_INITIALIZER(thp.lock),
	.ring_lock = __SPIN_LOCK_UNLOCKED(thp.ring_lock),
	.cmd_lock = __SPIN_LOCK_UNLOCKED(thp.cmd_lock),
	.cmd_data = { .lock = __MUTEX_INITIALIZER(thp.cmd_data.lock) },
	.abnormal_event = { .lock = __MUTEX_INITIALIZER(thp.abnormal_event.lock) },
};

/* Only the daemon may consume frames and commands; other readers see nothing. */
static inline bool thp_is_host(void)
{
	return READ_ONCE(thp.host_tgid) == task_tgid_nr(current);
}

static inline bool thp_available(void)
{
	return READ_ONCE(thp.iface) != NULL;
}

/* ---------------------------------------------------------------------------
 * Attach state machine
 */

static void thp_reset_queues(void)
{
	struct thp_cmd_rec rec;
	unsigned long flags;

	spin_lock(&thp.ring_lock);
	thp.head = thp.tail;
	spin_unlock(&thp.ring_lock);

	spin_lock_irqsave(&thp.cmd_lock, flags);
	while (kfifo_get(&thp.cmd_fifo, &rec))
		;
	spin_unlock_irqrestore(&thp.cmd_lock, flags);
}

static void thp_attach_handler(struct work_struct *work)
{
	struct xiaomi_touch_interface *iface;
	bool want;

	mutex_lock(&thp.lock);
	iface = thp.iface;
	want = iface && thp.host_file && thp.host_ready && !thp.stalled;
	if (want == thp.applied)
		goto out;

	if (want) {
		/* Drop anything stale, then accept frames before the IC switches. */
		thp_reset_queues();
		atomic_set(&thp.frames_since_heartbeat, 0);
		thp.attached_at_ns = ktime_get_ns();
		WRITE_ONCE(thp.accepting, true);
		thp.applied = true;
		atomic_inc(&thp.attaches);
		pr_info("daemon attached, switching to host processing\n");
		iface->thp->host_attach(iface->private, true);
	} else {
		WRITE_ONCE(thp.accepting, false);
		thp.applied = false;
		if (thp.stalled) {
			/* Back off if the daemon keeps stalling right after attaching. */
			if (ktime_get_ns() - thp.attached_at_ns < THP_FLAP_WINDOW_NS)
				thp.stall_backoff = clamp(thp.stall_backoff * 2,
							  1U, THP_MAX_BACKOFF);
			else
				thp.stall_backoff = 0;
		}
		pr_info("daemon %s, switching to on-chip touch reporting\n",
			thp.stalled ? "stalled" : "detached");
		if (iface)
			iface->thp->host_attach(iface->private, false);
		thp_reset_queues();
	}
out:
	mutex_unlock(&thp.lock);
}

static void thp_schedule_attach(unsigned long delay_ms)
{
	mod_delayed_work(system_wq, &thp.attach_work,
			 msecs_to_jiffies(delay_ms));
}

/*
 * While stalled the IC reports on-chip coordinates and no frames reach the
 * daemon. Periodically notify update_rawdata: if the daemon recovered it
 * reads the node, which re-attaches it. Page 0 is zeroed when stalling, so
 * such a read only shows the daemon an empty frame (valid CRC, no touches).
 */
static void thp_stall_probe_handler(struct work_struct *work)
{
	if (!READ_ONCE(thp.stalled) || !READ_ONCE(thp.host_file))
		return;
	if (thp.kn_rawdata)
		sysfs_notify_dirent(thp.kn_rawdata);
	schedule_delayed_work(&thp.stall_probe_work,
			      msecs_to_jiffies(THP_STALL_PROBE_MS));
}

static void thp_set_stalled(void)
{
	if (xchg(&thp.stalled, true))
		return;
	atomic_inc(&thp.stalls);
	spin_lock(&thp.ring_lock);
	memset(thp.shm, 0, PAGE_SIZE);
	spin_unlock(&thp.ring_lock);
	thp_schedule_attach(0);
	schedule_delayed_work(&thp.stall_probe_work,
			      msecs_to_jiffies(THP_STALL_PROBE_MS));
}

bool xiaomi_touch_thp_host_attached(void)
{
	return READ_ONCE(thp.accepting);
}
EXPORT_SYMBOL_GPL(xiaomi_touch_thp_host_attached);

/* ---------------------------------------------------------------------------
 * Frames (driver -> daemon)
 */

void *xiaomi_touch_thp_frame_begin(size_t *size)
{
	if (!READ_ONCE(thp.accepting))
		return NULL;

	*size = THP_SLOT_SIZE;
	/* Only the producer moves tail, no lock needed to read it. */
	return thp.ring + (READ_ONCE(thp.tail) % THP_SLOTS) * THP_SLOT_SIZE;
}
EXPORT_SYMBOL_GPL(xiaomi_touch_thp_frame_begin);

void xiaomi_touch_thp_frame_commit(size_t len)
{
	bool stall = false;
	u64 now;

	if (!len || len > THP_SLOT_SIZE || !READ_ONCE(thp.accepting)) {
		atomic64_inc(&thp.frames_discarded);
		return;
	}

	spin_lock(&thp.ring_lock);
	now = ktime_get_ns();
	thp.ring_len[thp.tail % THP_SLOTS] = len;
	if (thp.tail == thp.head)
		thp.backlog_since_ns = now;
	thp.tail++;
	/* Keep the slot filled next out of the readable range: drop the oldest. */
	if (thp.tail - thp.head > THP_SLOTS - 1) {
		thp.head = thp.tail - (THP_SLOTS - 1);
		atomic64_inc(&thp.frames_dropped);
		/* Only judge the daemon while the screen is on; it is frozen in suspend. */
		if (!atomic_read(&thp.suspend_state) &&
		    (s64)(now - max_t(u64, thp.backlog_since_ns,
				      atomic64_read(&thp.last_read_ns))) >
			    (s64)THP_STALL_NS)
			stall = true;
	}
	spin_unlock(&thp.ring_lock);

	atomic64_inc(&thp.frames);
	sysfs_notify_dirent(thp.kn_rawdata);

	if (stall) {
		pr_warn("daemon is not consuming frames\n");
		thp_set_stalled();
	}
}
EXPORT_SYMBOL_GPL(xiaomi_touch_thp_frame_commit);

/*
 * Reading update_rawdata hands the oldest queued frame to the daemon through
 * shared memory page 0 and returns how many frames were queued (0 = none).
 */
static ssize_t update_rawdata_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	unsigned int queued, idx, limit;

	if (!thp_is_host())
		return sysfs_emit(buf, "0\n");

	spin_lock(&thp.ring_lock);
	queued = thp.tail - thp.head;
	if (queued) {
		idx = thp.head % THP_SLOTS;
		memcpy(thp.shm, thp.ring + idx * THP_SLOT_SIZE,
		       thp.ring_len[idx]);
		thp.head++;
		thp.backlog_since_ns = ktime_get_ns();
	}
	spin_unlock(&thp.ring_lock);

	atomic64_set(&thp.last_read_ns, ktime_get_ns());

	if (READ_ONCE(thp.stalled)) {
		pr_info("daemon is reading frames again\n");
		WRITE_ONCE(thp.stalled, false);
		thp_schedule_attach(READ_ONCE(thp.stall_backoff) *
				    THP_STALL_PROBE_MS);
	} else if (queued) {
		atomic64_inc(&thp.frames_read);
		limit = READ_ONCE(heartbeat_frames);
		if (limit && READ_ONCE(thp.heartbeat_seen) &&
		    atomic_inc_return(&thp.frames_since_heartbeat) > limit) {
			pr_warn("daemon reads frames but does not process them\n");
			thp_set_stalled();
		}
	}

	return sysfs_emit(buf, "%u\n", queued);
}

/* Writing update_rawdata re-arms the notification while frames are queued. */
static ssize_t update_rawdata_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	bool pending;

	spin_lock(&thp.ring_lock);
	pending = thp.tail != thp.head;
	spin_unlock(&thp.ring_lock);

	if (pending)
		sysfs_notify_dirent(thp.kn_rawdata);

	return count;
}

/* ---------------------------------------------------------------------------
 * Commands (driver -> daemon)
 */

static int thp_queue_cmd(const struct thp_cmd_rec *rec)
{
	unsigned long flags;
	int ok;

	if (!READ_ONCE(thp.accepting))
		return -ENOTCONN;

	spin_lock_irqsave(&thp.cmd_lock, flags);
	ok = kfifo_put(&thp.cmd_fifo, *rec);
	spin_unlock_irqrestore(&thp.cmd_lock, flags);

	if (!ok) {
		atomic64_inc(&thp.cmds_dropped);
		pr_warn_ratelimited("command queue full, dropped mode %d\n",
				    rec->data[2]);
		return -ENOSPC;
	}

	atomic64_inc(&thp.cmds_sent);
	sysfs_notify_dirent(thp.kn_cmd);
	return 0;
}

int xiaomi_touch_thp_send(int mode, int value)
{
	struct thp_cmd_rec rec = {
		.count = 4,
		.data = { THP_LEGACY_SET_CUR_VALUE, TOUCH_ID_PRIMARY, mode,
			  value },
	};

	return thp_queue_cmd(&rec);
}
EXPORT_SYMBOL_GPL(xiaomi_touch_thp_send);

int xiaomi_touch_thp_send_long(int mode, const int *values, int count)
{
	struct thp_cmd_rec rec = {
		.data = { THP_LEGACY_SET_LONG_VALUE, TOUCH_ID_PRIMARY, mode,
			  count },
	};

	if (count < 0 || count > THP_CMD_INTS - 4)
		return -EINVAL;

	memcpy(&rec.data[4], values, count * sizeof(*values));
	rec.count = 4 + count;
	return thp_queue_cmd(&rec);
}
EXPORT_SYMBOL_GPL(xiaomi_touch_thp_send_long);

/* Reading touch_thp_cmd pops one command as raw ints; -ENODATA when empty. */
static ssize_t touch_thp_cmd_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct thp_cmd_rec rec;
	unsigned long flags;
	bool got, more;

	if (!thp_is_host())
		return -ENODATA;

	spin_lock_irqsave(&thp.cmd_lock, flags);
	got = kfifo_get(&thp.cmd_fifo, &rec);
	more = !kfifo_is_empty(&thp.cmd_fifo);
	spin_unlock_irqrestore(&thp.cmd_lock, flags);

	if (more)
		sysfs_notify_dirent(thp.kn_cmd);
	if (!got)
		return -ENODATA;

	memcpy(buf, rec.data, rec.count * sizeof(rec.data[0]));
	return rec.count * sizeof(rec.data[0]);
}

/* Writing "mode value" to touch_thp_cmd queues a command (debugging aid). */
static ssize_t touch_thp_cmd_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	int mode, value, ret;

	if (sscanf(buf, "%d %d", &mode, &value) != 2)
		return -EINVAL;

	ret = xiaomi_touch_thp_send(mode, value);
	return ret ? ret : count;
}

/* ---------------------------------------------------------------------------
 * Commands (daemon -> driver): legacy ioctl
 */

long xiaomi_touch_thp_legacy_ioctl(unsigned int cmd, unsigned long arg)
{
	struct xiaomi_touch_interface *iface;
	s32 req[3]; /* touch id, mode, value */
	int ret;

	if (_IOC_NR(cmd) != THP_LEGACY_SET_CUR_VALUE)
		return -ENOTTY;
	if (copy_from_user(req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	if (req[0] != TOUCH_ID_PRIMARY || req[1] < XIAOMI_THP_CMD_BASE)
		return -EOPNOTSUPP;

	atomic64_inc(&thp.cmds_received);
	pr_debug("daemon cmd %d value %d\n", req[1], req[2]);

	if (req[1] == XIAOMI_THP_HAL_INIT_READY) {
		if (!thp_is_host())
			return -EPERM;
		mutex_lock(&thp.lock);
		thp.host_ready = true;
		mutex_unlock(&thp.lock);
		thp_schedule_attach(THP_ATTACH_DELAY_MS);
		return 0;
	}

	/*
	 * Passed on even before the daemon is attached: it configures the IC
	 * (rate, calibration) during its init, ahead of HAL_INIT_READY. The
	 * driver caches such settings and applies them once in host mode.
	 */
	mutex_lock(&thp.lock);
	iface = thp.iface;
	ret = iface ? iface->thp->cmd(iface->private, req[1], req[2]) :
		      -ENODEV;
	mutex_unlock(&thp.lock);

	return ret;
}

/* ---------------------------------------------------------------------------
 * Shared memory
 */

int xiaomi_touch_thp_mmap(struct file *file, struct vm_area_struct *vma)
{
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long off = vma->vm_pgoff << PAGE_SHIFT;
	int ret;

	if (!thp_available())
		return -ENODEV;
	if (off >= THP_SHM_SIZE || size > THP_SHM_SIZE - off)
		return -EINVAL;

	ret = remap_vmalloc_range(vma, thp.shm, vma->vm_pgoff);
	if (ret)
		return ret;

	/*
	 * Whoever first maps the frame page (page 0) is the daemon. Others, like
	 * the daemon's raw dump mode, only map page 1 and are not tracked.
	 */
	if (vma->vm_pgoff != 0)
		return 0;

	mutex_lock(&thp.lock);
	if (!thp.host_file) {
		thp.host_file = file;
		WRITE_ONCE(thp.host_tgid, task_tgid_nr(current));
		thp.host_ready = false;
		thp.stall_backoff = 0;
		thp.heartbeat_seen = false;
		WRITE_ONCE(thp.stalled, false);
		pr_info("daemon %s[%d] mapped frame memory\n", current->comm,
			task_tgid_nr(current));
	}
	mutex_unlock(&thp.lock);

	return 0;
}

void xiaomi_touch_thp_release(struct file *file)
{
	bool was_host;

	mutex_lock(&thp.lock);
	was_host = thp.host_file == file;
	if (was_host) {
		thp.host_file = NULL;
		WRITE_ONCE(thp.host_tgid, 0);
		thp.host_ready = false;
	}
	mutex_unlock(&thp.lock);

	if (was_host) {
		pr_info("daemon closed frame memory\n");
		thp_schedule_attach(0);
	}
}

/* ---------------------------------------------------------------------------
 * Plain nodes used by the daemon
 */

struct thp_int_attr {
	struct device_attribute attr;
	atomic_t value;
	bool notify; /* notify pollers of this node when written */
};

#define to_thp_int_attr(_attr) container_of(_attr, struct thp_int_attr, attr)

static struct thp_int_attr thp_attr_touch_thp_mem_notify;

static ssize_t thp_int_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%d\n",
			  atomic_read(&to_thp_int_attr(attr)->value));
}

static ssize_t thp_int_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct thp_int_attr *ia = to_thp_int_attr(attr);
	int value;

	/* The daemon writes single unterminated digits ("1"), possibly NUL padded. */
	if (kstrtoint(buf, 10, &value))
		return -EINVAL;

	atomic_set(&ia->value, value);
	if (ia == &thp_attr_touch_thp_mem_notify) {
		/* Written once per frame by the daemon's processing thread. */
		atomic_set(&thp.frames_since_heartbeat, 0);
		WRITE_ONCE(thp.heartbeat_seen, true);
		atomic64_inc(&thp.heartbeats);
	}
	if (ia->notify)
		sysfs_notify(&dev->kobj, NULL, attr->attr.name);

	return count;
}

#define THP_INT_ATTR(_name, _notify)                                          \
	static struct thp_int_attr thp_attr_##_name = {                        \
		.attr = __ATTR(_name, 0664, thp_int_show, thp_int_store),      \
		.value = ATOMIC_INIT(0),                                       \
		.notify = _notify,                                             \
	}

/* Written by the daemon, consumed by others (touchsensor, tools). */
THP_INT_ATTR(touch_finger_status, true);
THP_INT_ATTR(touch_sensor_ctrl, true);
THP_INT_ATTR(touch_thp_mem_notify, true);
THP_INT_ATTR(touch_thp_testresult, false);
/*
 * The daemon writes its palm detection result here and also polls the node
 * for palm sensor requests from the framework, so writes must not notify.
 */
THP_INT_ATTR(palm_sensor_data, false);
/* Polled by the daemon; written by test tools. */
THP_INT_ATTR(touch_thp_dump, true);
THP_INT_ATTR(touch_thp_testmode, true);
THP_INT_ATTR(touch_thp_preset_point, true);

static ssize_t thp_buf_show(struct thp_buf_node *node, char *buf)
{
	ssize_t len;

	mutex_lock(&node->lock);
	len = node->len;
	memcpy(buf, node->data, len);
	mutex_unlock(&node->lock);

	return len;
}

static ssize_t thp_buf_store(struct thp_buf_node *node, struct device *dev,
			     const char *name, const char *buf, size_t count)
{
	if (count > THP_BUF_NODE_SIZE)
		return -EINVAL;

	mutex_lock(&node->lock);
	memcpy(node->data, buf, count);
	node->len = count;
	mutex_unlock(&node->lock);
	sysfs_notify(&dev->kobj, NULL, name);

	return count;
}

static ssize_t touch_thp_cmd_data_show(struct device *dev,
				       struct device_attribute *attr, char *buf)
{
	return thp_buf_show(&thp.cmd_data, buf);
}

static ssize_t touch_thp_cmd_data_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	return thp_buf_store(&thp.cmd_data, dev, attr->attr.name, buf, count);
}

static ssize_t abnormal_event_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	return thp_buf_show(&thp.abnormal_event, buf);
}

static ssize_t abnormal_event_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	return thp_buf_store(&thp.abnormal_event, dev, attr->attr.name, buf,
			     count);
}

static ssize_t thp_channels_show(char *buf, bool tx)
{
	struct xiaomi_touch_interface *iface;
	int num = -ENODEV;

	mutex_lock(&thp.lock);
	iface = thp.iface;
	if (iface)
		num = tx ? iface->thp->tx_num(iface->private) :
			   iface->thp->rx_num(iface->private);
	mutex_unlock(&thp.lock);

	return num < 0 ? num : sysfs_emit(buf, "%d\n", num);
}

static ssize_t touch_thp_tx_num_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return thp_channels_show(buf, true);
}

static ssize_t touch_thp_rx_num_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return thp_channels_show(buf, false);
}

/* 0 = resumed, 1 = suspended. Polled by the daemon. */
static ssize_t suspend_state_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", atomic_read(&thp.suspend_state));
}

/* The daemon opens the node read-write; writes are accepted and ignored. */
static ssize_t suspend_state_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	return count;
}

void xiaomi_touch_set_suspend_state(bool suspended)
{
	if (atomic_xchg(&thp.suspend_state, suspended) == suspended)
		return;
	if (!suspended) {
		/* Give the daemon a fresh grace period after resume. */
		spin_lock(&thp.ring_lock);
		thp.backlog_since_ns = ktime_get_ns();
		spin_unlock(&thp.ring_lock);
	}
	if (thp.kn_suspend)
		sysfs_notify_dirent(thp.kn_suspend);
}
EXPORT_SYMBOL_GPL(xiaomi_touch_set_suspend_state);

/* ---------------------------------------------------------------------------
 * Statistics (touch_thp_stats; debugfs is not available on user builds)
 */

/* Minimal printf target so the stats read like a seq_file but go to sysfs. */
struct thp_stats_buf {
	char *buf;
	int len;
};
#define seq_printf(sb, fmt, ...) \
	((sb)->len += sysfs_emit_at((sb)->buf, (sb)->len, fmt, ##__VA_ARGS__))

static int thp_stats_show(struct thp_stats_buf *s)
{
	unsigned int queued;

	spin_lock(&thp.ring_lock);
	queued = thp.tail - thp.head;
	spin_unlock(&thp.ring_lock);

	seq_printf(s, "host_tgid: %d\n", READ_ONCE(thp.host_tgid));
	seq_printf(s, "host_ready: %d\n", thp.host_ready);
	seq_printf(s, "attached: %d\n", thp.applied);
	seq_printf(s, "stalled: %d\n", READ_ONCE(thp.stalled));
	seq_printf(s, "attaches: %d\n", atomic_read(&thp.attaches));
	seq_printf(s, "stalls: %d\n", atomic_read(&thp.stalls));
	seq_printf(s, "stall_backoff: %u\n", READ_ONCE(thp.stall_backoff));
	seq_printf(s, "heartbeats: %lld\n", atomic64_read(&thp.heartbeats));
	seq_printf(s, "frames: %lld\n", atomic64_read(&thp.frames));
	seq_printf(s, "frames_read: %lld\n", atomic64_read(&thp.frames_read));
	seq_printf(s, "frames_dropped: %lld\n",
		   atomic64_read(&thp.frames_dropped));
	seq_printf(s, "frames_discarded: %lld\n",
		   atomic64_read(&thp.frames_discarded));
	seq_printf(s, "frames_queued: %u\n", queued);
	seq_printf(s, "cmds_sent: %lld\n", atomic64_read(&thp.cmds_sent));
	seq_printf(s, "cmds_dropped: %lld\n", atomic64_read(&thp.cmds_dropped));
	seq_printf(s, "cmds_received: %lld\n",
		   atomic64_read(&thp.cmds_received));
	seq_printf(s, "hal_version: %s\n", thp.hal_version);
	return 0;
}
#undef seq_printf

static ssize_t touch_thp_stats_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct thp_stats_buf sb = { .buf = buf };

	thp_stats_show(&sb);
	return sb.len;
}
static DEVICE_ATTR_RO(touch_thp_stats);

static DEVICE_ATTR_RW(update_rawdata);
static DEVICE_ATTR_RW(touch_thp_cmd);
static DEVICE_ATTR_RW(touch_thp_cmd_data);
static DEVICE_ATTR_RW(abnormal_event);
static DEVICE_ATTR_RO(touch_thp_tx_num);
static DEVICE_ATTR_RO(touch_thp_rx_num);
static DEVICE_ATTR_RW(suspend_state);

static struct attribute *thp_attrs[] = {
	&dev_attr_update_rawdata.attr,
	&dev_attr_touch_thp_cmd.attr,
	&dev_attr_touch_thp_cmd_data.attr,
	&dev_attr_abnormal_event.attr,
	&dev_attr_touch_thp_tx_num.attr,
	&dev_attr_touch_thp_rx_num.attr,
	&dev_attr_suspend_state.attr,
	&dev_attr_touch_thp_stats.attr,
	&thp_attr_touch_finger_status.attr.attr,
	&thp_attr_touch_sensor_ctrl.attr.attr,
	&thp_attr_touch_thp_mem_notify.attr.attr,
	&thp_attr_touch_thp_testresult.attr.attr,
	&thp_attr_palm_sensor_data.attr.attr,
	&thp_attr_touch_thp_dump.attr.attr,
	&thp_attr_touch_thp_testmode.attr.attr,
	&thp_attr_touch_thp_preset_point.attr.attr,
	NULL,
};

/*
 * The nodes always exist; the daemon cannot start before the THP client
 * registered anyway, since /proc/tp_hal_version only exists from then on.
 */
const struct attribute_group xiaomi_touch_thp_group = {
	.attrs = thp_attrs,
};

/* /proc/tp_hal_version: the daemon writes its version string here. */
static ssize_t hal_version_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	return simple_read_from_buffer(buf, count, ppos, thp.hal_version,
				       strnlen(thp.hal_version,
					       sizeof(thp.hal_version)));
}

static ssize_t hal_version_write(struct file *file, const char __user *buf,
				 size_t count, loff_t *ppos)
{
	char version[THP_HAL_VERSION_SIZE] = { 0 };

	if (copy_from_user(version, buf,
			   min(count, sizeof(version) - 1)))
		return -EFAULT;

	mutex_lock(&thp.lock);
	strscpy(thp.hal_version, strim(version), sizeof(thp.hal_version));
	mutex_unlock(&thp.lock);
	pr_info("daemon version: %s\n", thp.hal_version);

	return count;
}

static const struct proc_ops hal_version_ops = {
	.proc_read = hal_version_read,
	.proc_write = hal_version_write,
	.proc_lseek = default_llseek,
};


/* ---------------------------------------------------------------------------
 * Registration
 */

int xiaomi_touch_thp_register(struct xiaomi_touch_interface *iface)
{
	const struct xiaomi_touch_thp_ops *ops = iface->thp;

	if (!ops->cmd || !ops->host_attach || !ops->tx_num || !ops->rx_num)
		return -EINVAL;

	mutex_lock(&thp.lock);
	if (thp.iface) {
		mutex_unlock(&thp.lock);
		return -EBUSY;
	}
	thp.iface = iface;
	thp.applied = false;
	thp.host_ready = false;
	thp.stalled = false;
	mutex_unlock(&thp.lock);

	thp.proc_hal_version =
		proc_create("tp_hal_version", 0664, NULL, &hal_version_ops);
	if (!thp.proc_hal_version)
		pr_err("failed to create /proc/tp_hal_version\n");

	pr_info("THP client registered\n");
	/* A daemon that is already running re-attaches on its next INIT_READY. */
	return 0;
}

void xiaomi_touch_thp_unregister(void)
{
	mutex_lock(&thp.lock);
	if (!thp.iface) {
		mutex_unlock(&thp.lock);
		return;
	}
	WRITE_ONCE(thp.accepting, false);
	thp.applied = false;
	WRITE_ONCE(thp.stalled, false);
	thp.iface = NULL;
	mutex_unlock(&thp.lock);

	cancel_delayed_work_sync(&thp.attach_work);
	cancel_delayed_work_sync(&thp.stall_probe_work);
	proc_remove(thp.proc_hal_version);
	thp.proc_hal_version = NULL;
	thp_reset_queues();
	pr_info("THP client unregistered\n");
}

int xiaomi_touch_thp_init(struct device *dev)
{
	thp.dev = dev;
	INIT_KFIFO(thp.cmd_fifo);

	thp.shm = vmalloc_user(THP_SHM_SIZE);
	thp.ring = vzalloc(THP_SLOTS * THP_SLOT_SIZE);
	if (!thp.shm || !thp.ring)
		goto err_alloc;

	/* The group is one of the device's groups; look up the notified nodes once. */
	thp.kn_rawdata = sysfs_get_dirent(dev->kobj.sd, "update_rawdata");
	thp.kn_cmd = sysfs_get_dirent(dev->kobj.sd, "touch_thp_cmd");
	thp.kn_suspend = sysfs_get_dirent(dev->kobj.sd, "suspend_state");
	if (!thp.kn_rawdata || !thp.kn_cmd || !thp.kn_suspend) {
		sysfs_put(thp.kn_rawdata);
		sysfs_put(thp.kn_cmd);
		sysfs_put(thp.kn_suspend);
		goto err_alloc;
	}


	return 0;

err_alloc:
	vfree(thp.ring);
	vfree(thp.shm);
	thp.ring = NULL;
	thp.shm = NULL;
	return -ENOMEM;
}

/* Called after the device is unregistered: no sysfs reader can queue work anymore. */
void xiaomi_touch_thp_exit(void)
{
	xiaomi_touch_thp_unregister();
	cancel_delayed_work_sync(&thp.attach_work);
	cancel_delayed_work_sync(&thp.stall_probe_work);
	sysfs_put(thp.kn_rawdata);
	sysfs_put(thp.kn_cmd);
	sysfs_put(thp.kn_suspend);
	vfree(thp.ring);
	vfree(thp.shm);
}
