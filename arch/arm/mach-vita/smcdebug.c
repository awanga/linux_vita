// SPDX-License-Identifier: GPL-2.0
/*
 * Experimental: execute one secure monitor call from a debugfs write, to
 * find out whether the Vita's secure world answers a non-secure kernel and
 * what a given call does.  Not for upstream.
 *
 * Write "id a0 a1 a2 a3" (hexadecimal) to /sys/kernel/debug/vita-smc; the
 * result registers r0..r3 are kept and read back from the same file.
 */
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/uaccess.h>

static u32 result[4];

static ssize_t smc_write(struct file *file, const char __user *ubuf, size_t len, loff_t *off)
{
	char buf[96];
	u32 id, a0, a1, a2, a3;
	register u32 r0 asm("r0");
	register u32 r1 asm("r1");
	register u32 r2 asm("r2");
	register u32 r3 asm("r3");
	register u32 r12 asm("r12");

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (sscanf(buf, "%x %x %x %x %x", &id, &a0, &a1, &a2, &a3) != 5)
		return -EINVAL;

	pr_info("vita-smc: id 0x%x args 0x%x 0x%x 0x%x 0x%x\n", id, a0, a1, a2, a3);
	r0 = a0;
	r1 = a1;
	r2 = a2;
	r3 = a3;
	r12 = id;
	asm volatile(".arch_extension sec\n\tsmc #0"
		     : "+r"(r0), "+r"(r1), "+r"(r2), "+r"(r3)
		     : "r"(r12)
		     : "memory");
	result[0] = r0;
	result[1] = r1;
	result[2] = r2;
	result[3] = r3;
	pr_info("vita-smc: returned 0x%x 0x%x 0x%x 0x%x\n", result[0], result[1], result[2],
		result[3]);
	return len;
}

static int smc_show(struct seq_file *m, void *unused)
{
	seq_printf(m, "%08x %08x %08x %08x\n", result[0], result[1], result[2], result[3]);
	return 0;
}

static int smc_open(struct inode *inode, struct file *file)
{
	return single_open(file, smc_show, NULL);
}

static const struct file_operations smc_fops = {
	.open = smc_open,
	.read = seq_read,
	.write = smc_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static int __init vita_smc_init(void)
{
	debugfs_create_file("vita-smc", 0600, NULL, NULL, &smc_fops);
	return 0;
}
late_initcall(vita_smc_init);
