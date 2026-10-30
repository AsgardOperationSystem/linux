// SPDX-License-Identifier: GPL-2.0-only
/*
 * Asgard: expose the bootloader's log (reserved-memory xbl-dt-log-merged-region,
 * no-map, so /dev/mem can't read it under STRICT_DEVMEM) read-only at
 * /sys/kernel/debug/xbl_log. After an unexplained reset it holds XBL's view of
 * the reset reason. ponytail: first matching node only, mapped for the whole uptime.
 */
#include <linux/debugfs.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>

static struct debugfs_blob_wrapper xbl_log_blob;

static int __init xbl_log_init(void)
{
	struct device_node *parent, *np;
	struct resource res;
	void *va = NULL;

	parent = of_find_node_by_path("/reserved-memory");
	if (!parent)
		return 0;
	for_each_child_of_node(parent, np) {
		if (strncmp(np->name, "xbl-dt-log", 10) || of_address_to_resource(np, 0, &res))
			continue;
		va = memremap(res.start, resource_size(&res), MEMREMAP_WB);
		of_node_put(np);
		break;
	}
	of_node_put(parent);
	if (!va)
		return 0;

	xbl_log_blob.data = va;
	xbl_log_blob.size = resource_size(&res);
	debugfs_create_blob("xbl_log", 0400, NULL, &xbl_log_blob);
	pr_info("asgard-xbl-log: %pR at debugfs xbl_log\n", &res);
	return 0;
}
late_initcall(xbl_log_init);
MODULE_LICENSE("GPL");
