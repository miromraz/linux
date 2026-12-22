/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __Q6VOICE_H__
#define __Q6VOICE_H__

#include <linux/kref.h>
#include <linux/soc/qcom/apr.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>

enum q6voice_service_type {
	Q6VOICE_SERVICE_MVM,
	Q6VOICE_SERVICE_CVP,
	Q6VOICE_SERVICE_COUNT
};

/*
 * Modem voice sessions shared with the modem by name. A session uses
 * Q6VOICE_PORT(path) as its APR port; port 0 is left for session-less
 * queries.
 */
enum q6voice_path_type {
	Q6VOICE_PATH_VOICE,
	Q6VOICE_PATH_VOICEMMODE1,
	Q6VOICE_PATH_VOICEMMODE2,
	Q6VOICE_PATH_COUNT
};

#define Q6VOICE_PORT(path)	((path) + 1)

struct q6voice_service;

/* An AFE port of a vocproc: its DAI ID and the format its back end runs. */
struct q6voice_port {
	int id;
	unsigned int rate;
	unsigned int channels;
	unsigned int bits;
};

struct q6voice_session {
	struct q6voice_service *svc;
	struct device *dev;
	struct kref refcount;
	enum q6voice_path_type path;
	u16 handle;
	wait_queue_head_t wait;

	/* Protects the reply state below. */
	spinlock_t lock;
	u32 expected_opcode;
	u32 token;
	bool done;
	u32 status;
};

int q6voice_service_probe(struct apr_device *adev, enum q6voice_service_type type);
void q6voice_service_remove(struct apr_device *adev);
int q6voice_service_callback(struct apr_device *adev, const struct apr_resp_pkt *data);
int q6voice_service_query(enum q6voice_service_type type,
			  int (*query)(struct apr_device *adev, void *arg), void *arg);

struct q6voice_session *q6voice_session_create(enum q6voice_service_type type,
					       enum q6voice_path_type path,
					       struct apr_pkt *pkt);
void q6voice_session_release(struct q6voice_session *s);
int q6voice_session_send(struct q6voice_session *s, struct apr_pkt *pkt);
const char *q6voice_session_name(enum q6voice_path_type path);

extern struct apr_driver q6mvm_driver;
int q6mvm_get_cvd_version(char *buf, size_t size);
struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path);
int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp, bool attach);
int q6mvm_start(struct q6voice_session *mvm, bool start);

extern struct apr_driver q6cvp_driver;
/* CVD firmware version, as compared by the vendor driver. */
#define Q6VOICE_CVD(major, minor)	((major) * 100 + (minor))

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path, unsigned int cvd,
					     const struct q6voice_port *tx,
					     const struct q6voice_port *rx);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

#endif /* __Q6VOICE_H__ */
