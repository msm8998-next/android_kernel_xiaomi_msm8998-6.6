// SPDX-License-Identifier: GPL-2.0-only
/*
 * sagit: dump the console record of the previous boot from the ramoops area.
 *
 * The USB console only registers at ~25 s, so everything the kernel prints
 * before that is invisible on ttyGS0.  ramoops (0xac000000, 2 MiB) keeps the
 * previous boot's console log, but reading /sys/fs/pstore needs a working
 * userspace, which is exactly what hangs.  Scan the area from the kernel and
 * print it once the console is alive.
 */

#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define SAGIT_RAMOOPS_PA	0xac000000
#define SAGIT_RAMOOPS_SZ	0x200000
#define SAGIT_DUMP_BYTES	(96 * 1024)

static struct delayed_work sagit_prev_log_work;

static void sagit_prev_log_dump(struct work_struct *work)
{
	void __iomem *base;
	char *buf;
	char *chunk;
	int i, start = -1;

	base = ioremap(SAGIT_RAMOOPS_PA, SAGIT_RAMOOPS_SZ);
	if (!base)
		return;

	buf = kmalloc(SAGIT_RAMOOPS_SZ, GFP_KERNEL);
	chunk = kmalloc(1025, GFP_KERNEL);
	if (!buf || !chunk)
		goto out;

	memcpy_fromio(buf, base, SAGIT_RAMOOPS_SZ);

	for (i = 0; i + 16 < SAGIT_RAMOOPS_SZ; i++) {
		if (!memcmp(buf + i, "Booting Linux", 13)) {
			start = i;
			break;
		}
	}

	if (start < 0) {
		pr_info("sagit: no previous console record found\n");
		goto out;
	}

	pr_info("sagit: ---- previous boot log, %d bytes ----\n",
		SAGIT_DUMP_BYTES);

	for (i = start; i < SAGIT_RAMOOPS_SZ && i < start + SAGIT_DUMP_BYTES;
	     i += 1024) {
		memcpy(chunk, buf + i, 1024);
		chunk[1024] = '\0';
		pr_info("%s", chunk);
	}

	pr_info("sagit: ---- end of previous boot log ----\n");

out:
	kfree(chunk);
	kfree(buf);
	iounmap(base);
}

static int __init sagit_prev_log_init(void)
{
	INIT_DELAYED_WORK(&sagit_prev_log_work, sagit_prev_log_dump);
	schedule_delayed_work(&sagit_prev_log_work, 35 * HZ);
	return 0;
}
late_initcall(sagit_prev_log_init);
