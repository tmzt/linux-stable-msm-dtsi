/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Qualcomm ONC-RPC service bus.
 *
 * The MSM7x30 modem advertises a set of ONC-RPC services (PMIC, PMAPP,
 * HSUSB, audio, time, ...) over a single SMD channel ("RPCCALL"). Each
 * service is identified by an (program, version) pair. As NEW_SERVER
 * announcements arrive from the modem, the rpmsg-qconcrpc transport
 * instantiates a struct qconcrpc_device for each, and the bus matches
 * them against registered struct qconcrpc_drivers via standard Linux
 * device-driver binding.
 *
 * Driver writers don't poll for the modem -- they declare what services
 * they consume (id_table) and the kernel's deferred-probe machinery
 * runs probe() when the matching NEW_SERVER arrives. Consumers don't
 * see RPC at all -- the driver translates probe() into framework
 * registration (regulator, clk, phy, ...).
 */
#ifndef _LINUX_QCONCRPC_H
#define _LINUX_QCONCRPC_H

#include <linux/device.h>
#include <linux/mod_devicetable.h>

struct qconcrpc_device_id {
	__u32 program;
	/*
	 * If version_mask is 0: match @version exactly.
	 * Otherwise:           match (qd_version & version_mask)
	 *                            == (id_version & version_mask).
	 * The conventional split is major in high 16 bits, minor in low 16,
	 * so version_mask=0xffff0000 matches any minor of a given major.
	 */
	__u32 version_mask;
	__u32 version;
};

/*
 * A live (program, version) RPC service exported by the remote
 * processor. Created by the rpmsg transport when it observes a
 * NEW_SERVER announcement; destroyed when the service goes away
 * (REMOVE_SERVER) or the channel tears down.
 */
struct qconcrpc_device {
	struct device dev;
	u32 program;
	u32 version;
	u32 pid;	/* remote pid (modem-side process id) */
	u32 cid;	/* remote cid (modem-side channel id)  */
};

#define to_qconcrpc_device(_dev) \
	container_of(_dev, struct qconcrpc_device, dev)

struct qconcrpc_driver {
	struct device_driver driver;
	const struct qconcrpc_device_id *id_table;
	int  (*probe)(struct qconcrpc_device *qd);
	void (*remove)(struct qconcrpc_device *qd);
};

#define to_qconcrpc_driver(_drv) \
	container_of(_drv, struct qconcrpc_driver, driver)

extern struct bus_type qconcrpc_bus_type;

int  __qconcrpc_driver_register(struct qconcrpc_driver *drv,
				struct module *owner);
#define qconcrpc_driver_register(drv) \
	__qconcrpc_driver_register(drv, THIS_MODULE)

void qconcrpc_driver_unregister(struct qconcrpc_driver *drv);

#define module_qconcrpc_driver(__drv) \
	module_driver(__drv, qconcrpc_driver_register, \
		      qconcrpc_driver_unregister)

/*
 * Look up the qconcrpc_device representing the modem-side (prog, vers)
 * service. Returns the device with a refcount raised (caller must
 * put_device() / qconcrpc_device_put() when done), or NULL if the
 * modem has not advertised this service yet.
 *
 * Drivers that depend on a particular service should call this from
 * their probe() and return -EPROBE_DEFER on NULL; the kernel's
 * deferred-probe machinery will retry when the qconcrpc_device appears
 * (which happens when the rpmsg transport receives the NEW_SERVER
 * announcement from the modem).
 */
struct qconcrpc_device *qconcrpc_device_get(u32 program, u32 version);
static inline void qconcrpc_device_put(struct qconcrpc_device *qd)
{
	if (qd)
		put_device(&qd->dev);
}

/*
 * Synchronous RPC call to the modem-side service backing @qd. Wraps the
 * lower-level qconcrpc_kcall() helper, automatically supplying the
 * (program, version) from the device. Safe to sleep; not safe to call
 * from atomic context.
 *
 * @args/@args_len:        request payload (may be NULL/0)
 * @reply/@reply_cap:      receive buffer for the reply (NULL/0 to discard)
 * @reply_actual:          set to number of bytes written to @reply
 * @timeout_ms:            wait at most this long for a reply
 *
 * Returns 0 on success, or a negative errno (-ETIMEDOUT, -ENOMEM, ...).
 */
int qconcrpc_call(struct qconcrpc_device *qd, u32 proc,
		  const void *args, size_t args_len,
		  void *reply, size_t reply_cap, size_t *reply_actual,
		  unsigned int timeout_ms);

/*
 * Block until the qconcrpc bus has been idle (no new service
 * registrations) for at least @quiet_ms, or until @timeout_ms total
 * has elapsed. Used to gate work that needs the full modem service
 * directory to be populated -- the modem advertises services in a
 * burst with no terminal "I am done" message, so we approximate
 * "enumeration complete" as "quiet for long enough".
 *
 * Returns 0 if quiet window was satisfied, -ETIMEDOUT on overall
 * timeout. May sleep; not safe in atomic context.
 */
int qconcrpc_wait_for_idle(unsigned int quiet_ms, unsigned int timeout_ms);

#endif /* _LINUX_QCONCRPC_H */
