// SPDX-License-Identifier: GPL-2.0
/*
 * HDX platform parameters
 *
 * Copyright (c) 2026 HDX bring-up team
 *
 * Tunables of the Polycom HDX terminal (Freescale MPC83xx / e300) that have
 * to be known *before* the individual drivers are probed.  They are collected
 * here so that a single mechanism covers all of them:
 *
 *   - the kernel command line is the only input available that early, and
 *   - sysfs gives the effective values back to userspace once the system is
 *     up (and lets a running system change the harmless ones).
 *
 * This file deliberately uses nothing but the mainline module parameter
 * machinery (module_param()): no printk hook, no private parser for the
 * command line and no re-implementation of anything the kernel already
 * offers.  The kernel matches the command line against the built-in module
 * parameters in init/main.c (parse_args() over the __param section), so a
 * parameter that is declared here is picked up from the command line exactly
 * like a core parameter is.
 *
 * Two names for the same storage
 * -------------------------------
 * Mainline derives the sysfs group of a built-in parameter from the text in
 * front of the first '.' of the parameter name (param_sysfs_builtin() in
 * kernel/params.c), while the command line is matched against that whole
 * name.  The name of the module and the prefix of the command line
 * therefore cannot be chosen independently:
 *
 *   hdx_params.debug   ->  /sys/module/hdx_params/parameters/debug
 *   hdx.debug          ->  would land in /sys/module/hdx/parameters/debug
 *
 * To offer both, every tunable is declared twice over the same variable:
 *
 *   - "hdx_params.<name>" is the canonical name.  It is the one that shows up
 *     in sysfs (perm 0644) and it is the one the module is named after.
 *   - "hdx.<name>" is a short alias accepted on the kernel command line
 *     only.  It is declared with perm 0, so it does not create a second,
 *     redundant sysfs group; it just makes "hdx.debug=1" work.
 *
 * The two sets cannot live in the same scope: module_param() builds the
 * parameter name out of the macro argument, so the same argument would
 * define the same identifiers twice.  Putting the alias set inside a dummy
 * function gives it its own scope, hence its own identifiers.  This is the
 * same trick the 8250 core uses to keep the legacy "8250." syntax alive
 * (drivers/tty/serial/8250/8250_platform.c).
 */

#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>

/*
 * Canonical names: hdx_params.<name>.
 *
 * The prefix is spelled out instead of relying on KBUILD_MODNAME so that the
 * two sets below cannot drift apart by accident.
 */
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "hdx_params."

/* Verbosity of the HDX platform drivers: 0 = errors only .. 3 = verbose. */
static int hdx_debug = 1;
module_param_named(debug, hdx_debug, int, 0644);
MODULE_PARM_DESC(debug, "HDX platform driver verbosity (0=errors only .. 3=verbose)");

/* Log the HDX events (camera, IR, VISCA, FPGA UART) to the console. */
static int hdx_log;
module_param_named(log, hdx_log, int, 0644);
MODULE_PARM_DESC(log, "log the HDX events to the console (1=on, 0=off)");

/* Suppress the HDX banner printed at boot. */
static int hdx_quiet;
module_param_named(quiet, hdx_quiet, int, 0644);
MODULE_PARM_DESC(quiet, "suppress the HDX boot banner (1=quiet, 0=loud)");

/*
 * HSI (high speed interface) UART: -1 = probe it, 0 = leave it alone,
 * N = use the N-th HSI port.
 */
static int hdx_hsi = -1;
module_param_named(hsi, hdx_hsi, int, 0644);
MODULE_PARM_DESC(hsi, "HSI UART to use (-1=auto, 0=off, N=port index)");

/*
 * I2C adapter of the HDX baseboard: -1 = probe it, 0 = leave it alone,
 * N = use the N-th I2C adapter.
 */
static int hdx_i2c = -1;
module_param_named(i2c, hdx_i2c, int, 0644);
MODULE_PARM_DESC(i2c, "I2C adapter to use (-1=auto, 0=off, N=adapter index)");

/*
 * Command line aliases: hdx.<name>.
 *
 * Declared inside a dummy function so that the generated identifiers do not
 * clash with the canonical set above (see the comment at the top).  perm 0
 * keeps them out of sysfs; the value itself is shared with the canonical
 * parameter, so "hdx.debug=1" and "hdx_params.debug=1" are the same knob.
 */
#undef MODULE_PARAM_PREFIX
#define MODULE_PARAM_PREFIX "hdx."

static void __used hdx_params_cmdline_aliases(void)
{
	module_param_cb(debug, &param_ops_int, &hdx_debug, 0);
	module_param_cb(log, &param_ops_int, &hdx_log, 0);
	module_param_cb(quiet, &param_ops_int, &hdx_quiet, 0);
	module_param_cb(hsi, &param_ops_int, &hdx_hsi, 0);
	module_param_cb(i2c, &param_ops_int, &hdx_i2c, 0);
}

/*
 * Accessors for the other HDX drivers.  They read the very same variables
 * the command line writes to, so there is a single source of truth.
 */
int hdx_param_debug(void)
{
	return hdx_debug;
}
EXPORT_SYMBOL_GPL(hdx_param_debug);

int hdx_param_log(void)
{
	return hdx_log;
}
EXPORT_SYMBOL_GPL(hdx_param_log);

int hdx_param_quiet(void)
{
	return hdx_quiet;
}
EXPORT_SYMBOL_GPL(hdx_param_quiet);

int hdx_param_hsi(void)
{
	return hdx_hsi;
}
EXPORT_SYMBOL_GPL(hdx_param_hsi);

int hdx_param_i2c(void)
{
	return hdx_i2c;
}
EXPORT_SYMBOL_GPL(hdx_param_i2c);

static int __init hdx_params_init(void)
{
	if (hdx_quiet)
		return 0;

	pr_info("HDX parameters: debug=%d log=%d hsi=%d i2c=%d\n",
		hdx_debug, hdx_log, hdx_hsi, hdx_i2c);
	return 0;
}
fs_initcall(hdx_params_init);

MODULE_AUTHOR("HDX bring-up team");
MODULE_DESCRIPTION("Polycom HDX platform tunables (hdx.* kernel parameters)");
MODULE_LICENSE("GPL");
