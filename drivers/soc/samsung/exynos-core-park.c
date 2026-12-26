// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos4412 can only power down the ARM block (AFTR) from CPU0 with the other
 * cores off. While user space allows it, take them offline at low load.
 */

#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/workqueue.h>

#define SAMPLE_MS		500
#define PARK_SAMPLES		4

static unsigned int park_load = 35;
module_param(park_load, uint, 0644);
static unsigned int unpark_load = 75;
module_param(unpark_load, uint, 0644);
static unsigned int parked_count;
module_param(parked_count, uint, 0444);

static bool enable;
static struct workqueue_struct *park_wq;
static struct delayed_work park_work;
static DEFINE_PER_CPU(u64, prev_idle);
static DEFINE_PER_CPU(u64, prev_wall);
static unsigned int low_samples;
static cpumask_t parked;

/* load in percent of one core at its highest frequency */
static unsigned int park_sample(void)
{
	unsigned int max = cpufreq_get_hw_max_freq(0);
	unsigned int freq = cpufreq_quick_get(0);
	unsigned int cpu, load = 0;

	for_each_online_cpu(cpu) {
		u64 wall, idle = get_cpu_idle_time(cpu, &wall, 1);
		u64 dw = wall - per_cpu(prev_wall, cpu);
		u64 di = idle - per_cpu(prev_idle, cpu);

		per_cpu(prev_wall, cpu) = wall;
		per_cpu(prev_idle, cpu) = idle;
		if (dw && dw > di)
			load += div64_u64(100 * (dw - di), dw);
	}

	return max ? load * freq / max : load;
}

static void unpark_all(void)
{
	unsigned int cpu;

	for_each_cpu(cpu, &parked)
		if (!add_cpu(cpu))
			cpumask_clear_cpu(cpu, &parked);
}

static void park_all(void)
{
	unsigned int cpu;

	for (cpu = nr_cpu_ids - 1; cpu > 0; cpu--) {
		if (!READ_ONCE(enable))
			return;
		if (cpu_online(cpu) && !remove_cpu(cpu))
			cpumask_set_cpu(cpu, &parked);
	}
	parked_count++;
}

static void park_fn(struct work_struct *work)
{
	unsigned int load;

	if (!READ_ONCE(enable)) {
		low_samples = 0;
		unpark_all();
		if (!cpumask_empty(&parked))
			queue_delayed_work(park_wq, &park_work,
					   msecs_to_jiffies(SAMPLE_MS));
		return;
	}

	load = park_sample();
	if (!cpumask_empty(&parked)) {
		if (load > unpark_load) {
			low_samples = 0;
			unpark_all();
		}
	} else if (load >= park_load) {
		low_samples = 0;
	} else if (++low_samples > PARK_SAMPLES) {
		park_all();
		park_sample();
	}

	queue_delayed_work(park_wq, &park_work, msecs_to_jiffies(SAMPLE_MS));
}

static int enable_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret && park_wq)
		mod_delayed_work(park_wq, &park_work, 0);

	return ret;
}

static const struct kernel_param_ops enable_ops = {
	.set = enable_set,
	.get = param_get_bool,
};
module_param_cb(enable, &enable_ops, &enable, 0644);

static int __init core_park_init(void)
{
	if (!of_machine_is_compatible("samsung,exynos4412"))
		return 0;

	INIT_DELAYED_WORK(&park_work, park_fn);
	park_wq = alloc_workqueue("core_park", WQ_FREEZABLE | WQ_UNBOUND, 1);
	if (!park_wq)
		return -ENOMEM;
	if (enable)
		queue_delayed_work(park_wq, &park_work, HZ);

	return 0;
}
late_initcall(core_park_init);
