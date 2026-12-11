/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Xiaomi touch - THP daemon interface, internal to the xiaomi_touch module.
 *
 * Copyright (C) 2026 The LineageOS Project
 */

#ifndef __XIAOMI_TOUCH_THP_H
#define __XIAOMI_TOUCH_THP_H

#include <linux/fs.h>
#include <linux/mm_types.h>
#include <linux/sysfs.h>

struct device;
struct xiaomi_touch_interface;

extern const struct attribute_group xiaomi_touch_thp_group;

int xiaomi_touch_thp_init(struct device *dev);
void xiaomi_touch_thp_exit(void);

int xiaomi_touch_thp_register(struct xiaomi_touch_interface *iface);
void xiaomi_touch_thp_unregister(void);

long xiaomi_touch_thp_legacy_ioctl(unsigned int cmd, unsigned long arg);
int xiaomi_touch_thp_mmap(struct file *file, struct vm_area_struct *vma);
void xiaomi_touch_thp_release(struct file *file);

#endif
