/* SPDX-License-Identifier: GPL-2.0-only */
/* fw_prism.h -- volatile Intersil/Prism Primary and Station firmware
 * download.
 */
#ifndef _ORINOCO_FW_PRISM_H_
#define _ORINOCO_FW_PRISM_H_

#include <linux/errno.h>
#include <linux/types.h>

struct net_device;
struct orinoco_private;
struct work_struct;

#if IS_ENABLED(CONFIG_HERMES_PRISM_FWDL)
/* Must be called before register_netdev(): net_device.sysfs_groups[] is
 * only consumed at kobject registration time.
 */
void orinoco_prism_fw_sysfs_init(struct net_device *dev);
int orinoco_prism_fw_boot(struct orinoco_private *priv);
void orinoco_prism_fw_probe(struct orinoco_private *priv);
bool orinoco_prism_fw_check(struct orinoco_private *priv);
void orinoco_prism_fw_redownload(struct orinoco_private *priv);
void orinoco_prism_fw_work(struct work_struct *work);
#else
static inline void orinoco_prism_fw_sysfs_init(struct net_device *dev) {}
static inline int orinoco_prism_fw_boot(struct orinoco_private *priv)
{
	return -EOPNOTSUPP;
}

static inline void orinoco_prism_fw_probe(struct orinoco_private *priv) {}
static inline bool orinoco_prism_fw_check(struct orinoco_private *priv)
{
	return false;
}

static inline void orinoco_prism_fw_redownload(struct orinoco_private *priv) {}
static inline void orinoco_prism_fw_work(struct work_struct *work) {}
#endif

#endif /* _ORINOCO_FW_PRISM_H_ */
