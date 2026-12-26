// SPDX-License-Identifier: GPL-2.0

#include <linux/console.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/log2.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>

#define SEC_LOG_MAGIC 0x4d474f4c

static phys_addr_t sec_log_phys;
static size_t sec_log_size;
static u32 __iomem *sec_log_mag;
static u32 __iomem *sec_log_ptr;
static u8 __iomem *sec_log_buf;
static DEFINE_RAW_SPINLOCK(sec_log_lock);

static int __init sec_log_param(char *str)
{
	unsigned long base;
	unsigned long size;

	size = memparse(str, &str);
	if (!size || !is_power_of_2(size) || *str != '@')
		return -EINVAL;

	if (kstrtoul(str + 1, 0, &base))
		return -EINVAL;

	sec_log_phys = base;
	sec_log_size = size;
	return 0;
}
early_param("sec_log", sec_log_param);

static void sec_log_console_write(struct console *con, const char *s,
				  unsigned int count)
{
	unsigned long flags;
	u32 mask = sec_log_size - 1;
	u32 ptr;
	unsigned int i;

	if (!sec_log_buf || !sec_log_ptr)
		return;

	raw_spin_lock_irqsave(&sec_log_lock, flags);
	ptr = readl(sec_log_ptr);
	for (i = 0; i < count; i++) {
		writeb(s[i], sec_log_buf + (ptr & mask));
		ptr++;
	}
	writel(ptr, sec_log_ptr);
	wmb();
	raw_spin_unlock_irqrestore(&sec_log_lock, flags);
}

static struct console sec_log_console = {
	.name = "seclog",
	.write = sec_log_console_write,
	.flags = CON_PRINTBUFFER | CON_ENABLED | CON_ANYTIME,
	.index = -1,
};

static int __init sec_log_init(void)
{
	void __iomem *va;

	if (!sec_log_phys || !sec_log_size)
		return 0;

	va = ioremap_wc(sec_log_phys - PAGE_SIZE, sec_log_size + PAGE_SIZE);
	if (!va)
		return -ENOMEM;

	sec_log_mag = va + PAGE_SIZE - 8;
	sec_log_ptr = va + PAGE_SIZE - 4;
	sec_log_buf = va + PAGE_SIZE;

	if (readl(sec_log_mag) != SEC_LOG_MAGIC) {
		writel(0, sec_log_ptr);
		writel(SEC_LOG_MAGIC, sec_log_mag);
		wmb();
	}

	register_console(&sec_log_console);
	return 0;
}
pure_initcall(sec_log_init);
