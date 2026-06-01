// SPDX-License-Identifier: GPL-2.0
/*
 * qconcrpc_bus_type: a Linux bus that exposes each (program, version) ONC-
 * RPC service announced by the modem as a struct device, so that driver
 * binding follows standard kernel rules.
 *
 * Devices are instantiated by the rpmsg transport
 * (rpmsg_qconcrpc.c::qconcrpc_remember_server) when it observes a
 * NEW_SERVER announcement -- queued to a workqueue so device_register()
 * doesn't run from the rpmsg rx atomic context.
 *
 * Drivers (e.g. phy-qcom-msm7x30-hsusb, qcom-pmapp-vreg, ...) declare an
 * id_table of (program, version_mask, version) tuples; the bus matches
 * and the driver's probe() runs when the modem-side service becomes
 * available. No more polling for qconcrpc_transport_ready() from
 * consumers; standard deferred-probe owns the timing.
 */

#include <linux/device.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <linux/qconcrpc.h>

#include "qconcrpc.h"

/* ------------------------------------------------------------------- *
 * bus_type plumbing
 * ------------------------------------------------------------------- */

static int qconcrpc_bus_match(struct device *dev, const struct device_driver *drv)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	const struct qconcrpc_driver *qdrv =
		container_of(drv, struct qconcrpc_driver, driver);
	const struct qconcrpc_device_id *id;

	if (!qdrv->id_table)
		return 0;

	for (id = qdrv->id_table; id->program; id++) {
		if (id->program != qd->program)
			continue;
		if (id->version_mask) {
			if ((qd->version & id->version_mask) !=
			    (id->version & id->version_mask))
				continue;
		} else if (id->version && id->version != qd->version) {
			/* version=0 + mask=0 is a wildcard ("match any
			 * version of this program"). Anything else demands
			 * an exact match. Useful for drivers that don't
			 * care which AMSS build the modem is running. */
			continue;
		}
		return 1;
	}
	return 0;
}

static int qconcrpc_bus_probe(struct device *dev)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	struct qconcrpc_driver *qdrv =
		container_of(dev->driver, struct qconcrpc_driver, driver);

	if (!qdrv->probe)
		return -ENODEV;
	return qdrv->probe(qd);
}

static void qconcrpc_bus_remove(struct device *dev)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	struct qconcrpc_driver *qdrv =
		container_of(dev->driver, struct qconcrpc_driver, driver);

	if (qdrv->remove)
		qdrv->remove(qd);
}

static int qconcrpc_bus_uevent(const struct device *dev,
			       struct kobj_uevent_env *env)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);

	return add_uevent_var(env, "MODALIAS=qconcrpc:prog%08Xv%08X",
			      qd->program, qd->version);
}

/* Forward declaration -- defined below near the lookup table. */
static const char *qconcrpc_program_name(u32 program);

/* ------------------------------------------------------------------- *
 * Per-device sysfs attributes
 *
 * Exposed at /sys/bus/qconcrpc/devices/<dev>/, e.g.:
 *   name      friendly service name from the known-names table
 *             ("hsusb_api"), or "(unknown)" if not in the table.
 *   program   "0x30000064"
 *   version   "0x00010002"
 *   pid       "0x0"  (remote modem-side pid)
 *   cid       "0x1"  (remote modem-side cid)
 *   status    "bound" or "unbound" depending on driver attach state.
 *   type      "stream" (today all services ride the RPCCALL stream
 *             channel; packet-channel transports would say "packet").
 * ------------------------------------------------------------------- */

static ssize_t qconcrpc_name_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	const char *n = qconcrpc_program_name(qd->program);
	return sysfs_emit(buf, "%s\n", n ?: "(unknown)");
}
static DEVICE_ATTR(name, 0444, qconcrpc_name_show, NULL);

static ssize_t qconcrpc_program_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0x%08x\n", to_qconcrpc_device(dev)->program);
}
static DEVICE_ATTR(program, 0444, qconcrpc_program_show, NULL);

static ssize_t qconcrpc_version_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0x%08x\n", to_qconcrpc_device(dev)->version);
}
static DEVICE_ATTR(version, 0444, qconcrpc_version_show, NULL);

static ssize_t qconcrpc_pid_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0x%x\n", to_qconcrpc_device(dev)->pid);
}
static DEVICE_ATTR(pid, 0444, qconcrpc_pid_show, NULL);

static ssize_t qconcrpc_cid_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "0x%x\n", to_qconcrpc_device(dev)->cid);
}
static DEVICE_ATTR(cid, 0444, qconcrpc_cid_show, NULL);

static ssize_t qconcrpc_status_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", dev->driver ? "bound" : "unbound");
}
static DEVICE_ATTR(status, 0444, qconcrpc_status_show, NULL);

static ssize_t qconcrpc_type_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	/* All RPC services today ride the RPCCALL stream channel. If we ever
	 * add packet-channel-backed services, key off something on @qd. */
	return sysfs_emit(buf, "stream\n");
}
static DEVICE_ATTR(type, 0444, qconcrpc_type_show, NULL);

/* --- bring-up RPC test attribute ------------------------------------- *
 *
 * /sys/bus/qconcrpc/devices/<dev>/call is a synchronous test harness for
 * arbitrary procedure calls against this (program, version):
 *
 *   echo "21" > .../call                # SET_VIB_ON_OFF, no args
 *   echo "21 00000bb8" > .../call       # proc 21 with one __be32 = 3000
 *   cat .../call                        # "status=0 [reply_hex]" or
 *                                       # "status=-121" on RPC error
 *
 * Args are big-endian hex byte sequences; separators (space/tab/colon
 * /comma) are tolerated, hex prefix "0x" is not. The reply is hex-
 * encoded too, up to QCONCRPC_TEST_REPLY_MAX bytes (the rest are dropped,
 * size of the actual reply is reported separately).
 *
 * Lets us reverse-engineer procedure tables on AMSS variants the
 * downstream HTC references don't cover -- e.g. a Speedy on a 1.x
 * baseband whose pm_lib doesn't expose proc 21.
 */
#define QCONCRPC_TEST_ARGS_MAX	256
#define QCONCRPC_TEST_REPLY_MAX	256
#define QCONCRPC_TEST_TIMEOUT_MS 500

struct qconcrpc_test_state {
	struct mutex	lock;	/* serialises probes from concurrent shells */
	int		status;
	u32		proc;
	size_t		reply_len;
	u8		reply[QCONCRPC_TEST_REPLY_MAX];
};

static struct qconcrpc_test_state *qconcrpc_test_state(struct qconcrpc_device *qd)
{
	struct qconcrpc_test_state *s = qd->test_state;

	if (s)
		return s;
	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return NULL;
	mutex_init(&s->lock);
	s->status = -ENODATA;
	/* Racy on first allocation; the loser frees its copy. */
	if (cmpxchg(&qd->test_state, NULL, s)) {
		kfree(s);
		s = qd->test_state;
	}
	return s;
}

static int hexdigit(char c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

/* Decode whitespace/:/,-separated hex into @out. Returns bytes written or
 * negative errno. Tolerant of arbitrary separators between hex pairs. */
static int qconcrpc_test_parse_hex(const char *src, u8 *out, size_t out_cap)
{
	size_t n = 0;
	int hi = -1, lo;

	while (*src) {
		if (*src == ' ' || *src == '\t' || *src == ':' ||
		    *src == ',' || *src == '-' || *src == '\n') {
			if (hi >= 0)
				return -EINVAL;	/* dangling nibble */
			src++;
			continue;
		}
		lo = hexdigit(*src++);
		if (lo < 0)
			return -EINVAL;
		if (hi < 0) {
			hi = lo;
		} else {
			if (n >= out_cap)
				return -E2BIG;
			out[n++] = (hi << 4) | lo;
			hi = -1;
		}
	}
	if (hi >= 0)
		return -EINVAL;
	return (int)n;
}

static ssize_t qconcrpc_call_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	struct qconcrpc_test_state *s = qconcrpc_test_state(qd);
	char hex[2 * QCONCRPC_TEST_REPLY_MAX + 1] = { 0 };
	size_t i;

	if (!s)
		return -ENOMEM;
	mutex_lock(&s->lock);
	for (i = 0; i < s->reply_len && i < QCONCRPC_TEST_REPLY_MAX; i++)
		sprintf(hex + i * 2, "%02x", s->reply[i]);
	if (s->status == -ENODATA) {
		mutex_unlock(&s->lock);
		return sysfs_emit(buf, "(no call yet)\n");
	}
	mutex_unlock(&s->lock);
	return sysfs_emit(buf, "status=%d proc=%u reply_len=%zu reply=%s\n",
			  s->status, s->proc, s->reply_len, hex);
}

static ssize_t qconcrpc_call_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	struct qconcrpc_test_state *s = qconcrpc_test_state(qd);
	u8 args[QCONCRPC_TEST_ARGS_MAX];
	u8 reply[QCONCRPC_TEST_REPLY_MAX];
	size_t reply_actual = 0;
	unsigned int proc;
	int args_len = 0, ret;
	const char *p, *end;

	if (!s)
		return -ENOMEM;

	/* Skip leading whitespace then parse the decimal proc number. */
	p = buf;
	end = buf + count;
	while (p < end && (*p == ' ' || *p == '\t' || *p == '\n'))
		p++;
	if (sscanf(p, "%u", &proc) != 1)
		return -EINVAL;
	while (p < end && *p >= '0' && *p <= '9')
		p++;
	while (p < end && (*p == ' ' || *p == '\t'))
		p++;

	/* Remaining bytes (until end / newline) are the hex args. The buffer
	 * is heap-allocated to keep this function's stack frame small. */
	if (p < end && *p != '\n') {
		const size_t cap = 2 * QCONCRPC_TEST_ARGS_MAX + 1;
		size_t left = end - p, take = min(left, cap - 1);
		char *argsbuf = kzalloc(cap, GFP_KERNEL);

		if (!argsbuf)
			return -ENOMEM;
		memcpy(argsbuf, p, take);
		while (take > 0 && argsbuf[take - 1] == '\n')
			argsbuf[--take] = 0;
		args_len = qconcrpc_test_parse_hex(argsbuf, args, sizeof(args));
		kfree(argsbuf);
		if (args_len < 0)
			return args_len;
	}

	mutex_lock(&s->lock);
	ret = qconcrpc_call(qd, proc,
			    args_len ? args : NULL, args_len,
			    reply, sizeof(reply), &reply_actual,
			    QCONCRPC_TEST_TIMEOUT_MS);
	s->status = ret;
	s->proc   = proc;
	s->reply_len = min(reply_actual, sizeof(s->reply));
	memcpy(s->reply, reply, s->reply_len);
	mutex_unlock(&s->lock);

	return count;
}
static DEVICE_ATTR(call, 0644, qconcrpc_call_show, qconcrpc_call_store);

static struct attribute *qconcrpc_dev_attrs[] = {
	&dev_attr_name.attr,
	&dev_attr_program.attr,
	&dev_attr_version.attr,
	&dev_attr_pid.attr,
	&dev_attr_cid.attr,
	&dev_attr_status.attr,
	&dev_attr_type.attr,
	&dev_attr_call.attr,
	NULL,
};
ATTRIBUTE_GROUPS(qconcrpc_dev);

struct bus_type qconcrpc_bus_type = {
	.name		= "qconcrpc",
	.match		= qconcrpc_bus_match,
	.probe		= qconcrpc_bus_probe,
	.remove		= qconcrpc_bus_remove,
	.uevent		= qconcrpc_bus_uevent,
	.dev_groups	= qconcrpc_dev_groups,
};
EXPORT_SYMBOL_GPL(qconcrpc_bus_type);

int __qconcrpc_driver_register(struct qconcrpc_driver *drv, struct module *owner)
{
	drv->driver.bus = &qconcrpc_bus_type;
	drv->driver.owner = owner;
	return driver_register(&drv->driver);
}
EXPORT_SYMBOL_GPL(__qconcrpc_driver_register);

void qconcrpc_driver_unregister(struct qconcrpc_driver *drv)
{
	driver_unregister(&drv->driver);
}
EXPORT_SYMBOL_GPL(qconcrpc_driver_unregister);

/* ------------------------------------------------------------------- *
 * device lifecycle (called from rpmsg_qconcrpc.c)
 * ------------------------------------------------------------------- */

static void qconcrpc_device_release(struct device *dev)
{
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);
	struct qconcrpc_test_state *s = qd->test_state;

	if (s) {
		mutex_destroy(&s->lock);
		kfree(s);
	}
	kfree(qd);
}

/*
 * Friendly-name lookup for well-known modem-side ONC RPC services.
 * Used to suffix the sysfs device name so /sys/bus/qconcrpc/devices/
 * is readable at a glance:
 *
 *   30000064.00010002.hsusb_api   instead of just 30000064.00010002
 *
 * Program numbers are stable across MSM7x00/7x30 variants; service
 * versions occasionally bump. Match on program only; mention the version
 * in the sysfs name suffix but don't filter on it.
 *
 * Sourced from downstream Qualcomm/Codeaurora and HTC tree references:
 *   arch/arm/mach-msm/rpc_*.c, include/mach/rpc_*.h, board-*.c files
 *   that call msm_rpc_register_client(name, prog, ...).
 */
static const struct {
	u32 program;
	const char *name;
} qconcrpc_known_names[] = {
	{ 0x30000000, "ping"		},
	{ 0x30000003, "pmic_remote_api"	},
	{ 0x3000000e, "ath_audio_api"	},
	{ 0x3000000f, "snd_api"		},
	{ 0x30000012, "battery"		},
	{ 0x30000014, "rapi"		},
	{ 0x30000016, "wms_test"	},
	{ 0x30000017, "wms"		},
	{ 0x30000019, "cm"		},
	{ 0x3000001a, "chg"		},
	{ 0x3000001b, "diag_xml"	},
	{ 0x3000001d, "voice_api"	},
	{ 0x3000001f, "time_remote_atomic" },
	{ 0x30000020, "dog_keepalive"	},
	{ 0x30000024, "drm_main_api"	},
	{ 0x3000003c, "sdcc_dml"	},
	{ 0x30000048, "miscta"		},
	{ 0x3000005b, "audmgr"		},
	{ 0x30000060, "pmapp"		},
	{ 0x30000061, "pm_lib"		},
	{ 0x30000064, "hsusb_api"	},
	{ 0x3000006b, "voc_pcm"		},
	{ 0x3000006c, "voc_cmd"		},
	{ 0x30000081, "smd_bridge"	},
	{ 0x30000089, "misc_modem"	},
	{ 0x3000008c, "miscapi"		},
	{ 0x30000091, "battery_chg"	},
	{ 0x3000009f, "time_remote"	},
	{ 0x300000a1, "wlan"		},
	{ 0x300000a3, "fota"		},
	{ 0x300000a4, "vsmem"		},
	{ 0x300000ab, "rfm"		},
	{ 0x30100001, "pm_strs"		},
	{ 0x30100002, "ping_mdm"	},
	{ 0x30100005, "audmgr_cb"	},
	{ 0x3000fe00, "dsm"		},
	{ 0x3000fffd, "registry"	},
	{ 0, NULL }
};

static const char *qconcrpc_program_name(u32 program)
{
	int i;
	for (i = 0; qconcrpc_known_names[i].name; i++) {
		if (qconcrpc_known_names[i].program == program)
			return qconcrpc_known_names[i].name;
	}
	return NULL;
}

/*
 * Allocate + register a qconcrpc_device for the service identified by
 * (program, version, pid, cid). Sleeps -- caller must be in process
 * context.
 *
 * Returns 0 on success or a negative errno on failure.
 */
int qconcrpc_register_device(u32 program, u32 version, u32 pid, u32 cid)
{
	struct qconcrpc_device *qd;
	const char *fname;
	int ret;

	qd = kzalloc(sizeof(*qd), GFP_KERNEL);
	if (!qd)
		return -ENOMEM;

	qd->program = program;
	qd->version = version;
	qd->pid	    = pid;
	qd->cid	    = cid;

	qd->dev.bus     = &qconcrpc_bus_type;
	qd->dev.release = qconcrpc_device_release;

	fname = qconcrpc_program_name(program);
	if (fname)
		dev_set_name(&qd->dev, "%08x.%08x.%s",
			     program, version, fname);
	else
		dev_set_name(&qd->dev, "%08x.%08x",
			     program, version);

	ret = device_register(&qd->dev);
	if (ret) {
		put_device(&qd->dev);	/* frees via release */
		return ret;
	}
	return 0;
}

/* ------------------------------------------------------------------- *
 * Device lookup (called from consumer driver probe() to find the
 * qconcrpc_device for a particular (program, version) modem service).
 * ------------------------------------------------------------------- */

struct qconcrpc_lookup_ctx {
	u32 program;
	u32 version;
	struct qconcrpc_device *result;
};

static int qconcrpc_lookup_match(struct device *dev, const void *data)
{
	const struct qconcrpc_lookup_ctx *ctx = data;
	struct qconcrpc_device *qd = to_qconcrpc_device(dev);

	if (qd->program == ctx->program && qd->version == ctx->version)
		return 1;	/* stop iteration; bus_find_device raises ref */
	return 0;
}

struct qconcrpc_device *qconcrpc_device_get(u32 program, u32 version)
{
	struct qconcrpc_lookup_ctx ctx = {
		.program = program,
		.version = version,
		.result  = NULL,
	};
	struct device *dev;

	dev = bus_find_device(&qconcrpc_bus_type, NULL, &ctx,
			      qconcrpc_lookup_match);
	if (!dev)
		return NULL;
	/* bus_find_device already raised the refcount; return that ref. */
	return to_qconcrpc_device(dev);
}
EXPORT_SYMBOL_GPL(qconcrpc_device_get);

/* ------------------------------------------------------------------- *
 * Per-device synchronous call helper (wraps qconcrpc_kcall)
 * ------------------------------------------------------------------- */

int qconcrpc_call(struct qconcrpc_device *qd, u32 proc,
		  const void *args, size_t args_len,
		  void *reply, size_t reply_cap, size_t *reply_actual,
		  unsigned int timeout_ms)
{
	return qconcrpc_kcall(qd->program, qd->version, proc,
			      args, args_len,
			      reply, reply_cap, reply_actual,
			      timeout_ms);
}
EXPORT_SYMBOL_GPL(qconcrpc_call);

/* ------------------------------------------------------------------- *
 * Bus registration (called from af_qconcrpc.c module_init)
 * ------------------------------------------------------------------- */

int qconcrpc_bus_init(void)
{
	int ret = bus_register(&qconcrpc_bus_type);
	if (ret)
		pr_err("qconcrpc: bus_register failed: %d\n", ret);
	return ret;
}

void qconcrpc_bus_exit(void)
{
	bus_unregister(&qconcrpc_bus_type);
}
