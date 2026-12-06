// SPDX-License-Identifier: GPL-2.0-only
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold
//
// Session handling for the APR voice services, based on the SDM670 mainline
// q6voice-common.c, with session lifetime tied to the bound service.

#include <linux/device.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include "q6voice.h"

#define APRV2_IBASIC_CMD_DESTROY_SESSION	0x0001003C
#define Q6VOICE_TIMEOUT_MS			300

struct q6voice_service {
	struct apr_device *adev;
	enum q6voice_service_type type;
	struct kref refcount;

	/* Serializes commands with each other and with unbinding. */
	struct mutex send_lock;
	bool removed;

	/* Protects sessions[]. */
	spinlock_t lock;
	struct q6voice_session *sessions[Q6VOICE_PATH_COUNT];
};

static DEFINE_SPINLOCK(services_lock);
static struct q6voice_service *services[Q6VOICE_SERVICE_COUNT];

static const char * const session_names[Q6VOICE_PATH_COUNT] = {
	[Q6VOICE_PATH_VOICE] = "default modem voice",
	[Q6VOICE_PATH_VOICEMMODE1] = "11C05000",
	[Q6VOICE_PATH_VOICEMMODE2] = "11DC5000",
};

const char *q6voice_session_name(enum q6voice_path_type path)
{
	return session_names[path];
}

static void q6voice_service_free(struct kref *ref)
{
	kfree(container_of(ref, struct q6voice_service, refcount));
}

static struct q6voice_service *q6voice_service_get(enum q6voice_service_type type)
{
	struct q6voice_service *svc;

	spin_lock(&services_lock);
	svc = services[type];
	if (svc)
		kref_get(&svc->refcount);
	spin_unlock(&services_lock);

	return svc;
}

int q6voice_service_probe(struct apr_device *adev, enum q6voice_service_type type)
{
	struct q6voice_service *svc;
	int ret = 0;

	svc = kzalloc_obj(*svc);
	if (!svc)
		return -ENOMEM;

	svc->adev = adev;
	svc->type = type;
	kref_init(&svc->refcount);
	mutex_init(&svc->send_lock);
	spin_lock_init(&svc->lock);

	spin_lock(&services_lock);
	if (services[type])
		ret = -EBUSY;
	else
		services[type] = svc;
	spin_unlock(&services_lock);

	if (ret) {
		kfree(svc);
		return ret;
	}

	dev_set_drvdata(&adev->dev, svc);
	return 0;
}

void q6voice_service_remove(struct apr_device *adev)
{
	struct q6voice_service *svc = dev_get_drvdata(&adev->dev);

	spin_lock(&services_lock);
	services[svc->type] = NULL;
	spin_unlock(&services_lock);

	/* Sessions that outlive the device fail their commands from now on. */
	mutex_lock(&svc->send_lock);
	svc->removed = true;
	mutex_unlock(&svc->send_lock);

	kref_put(&svc->refcount, q6voice_service_free);
}

/* Run @query with the service's device while commands are serialized. */
int q6voice_service_query(enum q6voice_service_type type,
			  int (*query)(struct apr_device *adev, void *arg), void *arg)
{
	struct q6voice_service *svc = q6voice_service_get(type);
	int ret;

	if (!svc)
		return -ENODEV;

	mutex_lock(&svc->send_lock);
	ret = svc->removed ? -ENODEV : query(svc->adev, arg);
	mutex_unlock(&svc->send_lock);

	kref_put(&svc->refcount, q6voice_service_free);
	return ret;
}

static void q6voice_session_free(struct kref *ref)
{
	struct q6voice_session *s = container_of(ref, struct q6voice_session, refcount);

	kref_put(&s->svc->refcount, q6voice_service_free);
	kfree(s);
}

int q6voice_service_callback(struct apr_device *adev, const struct apr_resp_pkt *data)
{
	struct q6voice_service *svc = dev_get_drvdata(&adev->dev);
	const struct apr_hdr *hdr = &data->hdr;
	const struct aprv2_ibasic_rsp_result_t *result = data->payload;
	struct q6voice_session *s = NULL;
	bool matched = false;

	if (hdr->opcode != APR_BASIC_RSP_RESULT)
		return 0;

	if (data->payload_size < (int)sizeof(*result)) {
		dev_warn(&adev->dev, "short reply (%d bytes)\n", data->payload_size);
		return 0;
	}

	if (hdr->dest_port >= Q6VOICE_PORT(0) &&
	    hdr->dest_port < Q6VOICE_PORT(Q6VOICE_PATH_COUNT)) {
		spin_lock(&svc->lock);
		s = svc->sessions[hdr->dest_port - Q6VOICE_PORT(0)];
		if (s)
			kref_get(&s->refcount);
		spin_unlock(&svc->lock);
	}

	if (s) {
		spin_lock(&s->lock);
		if (!s->done && s->expected_opcode && result->opcode == s->expected_opcode &&
		    hdr->token == s->token && (!s->handle || s->handle == hdr->src_port)) {
			if (!s->handle)
				s->handle = hdr->src_port;
			s->status = result->status;
			s->done = true;
			matched = true;
			wake_up(&s->wait);
		}
		spin_unlock(&s->lock);
		kref_put(&s->refcount, q6voice_session_free);
	}

	if (!matched)
		dev_warn(&adev->dev,
			 "unexpected reply: opcode %#x status %#x port %u session %u token %u\n",
			 result->opcode, result->status, hdr->dest_port, hdr->src_port,
			 hdr->token);

	return 0;
}

int q6voice_session_send(struct q6voice_session *s, struct apr_pkt *pkt)
{
	struct q6voice_service *svc = s->svc;
	struct apr_hdr *hdr = &pkt->hdr;
	u32 opcode = hdr->opcode;
	u32 status = 0;
	bool done = false;
	int ret;

	mutex_lock(&svc->send_lock);
	if (svc->removed) {
		ret = -ENODEV;
		goto out;
	}

	hdr->hdr_field = APR_SEQ_CMD_HDR_FIELD;
	hdr->src_port = Q6VOICE_PORT(s->path);
	hdr->dest_port = s->handle;

	spin_lock(&s->lock);
	hdr->token = ++s->token;
	s->expected_opcode = opcode;
	s->done = false;
	spin_unlock(&s->lock);

	ret = apr_send_pkt(svc->adev, pkt);
	if (ret >= 0)
		wait_event_timeout(s->wait, READ_ONCE(s->done),
				   msecs_to_jiffies(Q6VOICE_TIMEOUT_MS));

	/* A reply that arrives after this point no longer matches. */
	spin_lock(&s->lock);
	done = s->done;
	status = s->status;
	s->expected_opcode = 0;
	s->done = false;
	spin_unlock(&s->lock);

	if (ret < 0)
		dev_err(s->dev, "failed to send command %#x: %d\n", opcode, ret);
	else if (!done)
		ret = -ETIMEDOUT;
	else if (status)
		ret = -EIO;
	else
		ret = 0;

	if (ret == -ETIMEDOUT || ret == -EIO)
		dev_err(s->dev, "command %#x on session %u failed: %s %#x\n", opcode,
			s->handle, done ? "status" : "timeout", status);
out:
	mutex_unlock(&svc->send_lock);
	return ret;
}

struct q6voice_session *q6voice_session_create(enum q6voice_service_type type,
					       enum q6voice_path_type path,
					       struct apr_pkt *pkt)
{
	struct q6voice_service *svc;
	struct q6voice_session *s;
	int ret = 0;

	svc = q6voice_service_get(type);
	if (!svc)
		return ERR_PTR(-ENODEV);

	s = kzalloc_obj(*s);
	if (!s) {
		kref_put(&svc->refcount, q6voice_service_free);
		return ERR_PTR(-ENOMEM);
	}

	/* The session's reference keeps svc; s->dev is used only while bound. */
	s->svc = svc;
	s->dev = &svc->adev->dev;
	s->path = path;
	kref_init(&s->refcount);
	init_waitqueue_head(&s->wait);
	spin_lock_init(&s->lock);

	spin_lock(&svc->lock);
	if (svc->sessions[path])
		ret = -EBUSY;
	else
		svc->sessions[path] = s;
	spin_unlock(&svc->lock);

	if (ret) {
		kref_put(&s->refcount, q6voice_session_free);
		return ERR_PTR(ret);
	}

	ret = q6voice_session_send(s, pkt);
	if (!ret && !s->handle)
		ret = -EPROTO;
	if (ret) {
		q6voice_session_release(s);
		return ERR_PTR(ret);
	}

	return s;
}

void q6voice_session_release(struct q6voice_session *s)
{
	struct q6voice_service *svc = s->svc;
	struct apr_pkt pkt = {
		.hdr.pkt_size = APR_HDR_SIZE,
		.hdr.opcode = APRV2_IBASIC_CMD_DESTROY_SESSION,
	};

	/* Errors are logged by the send; the DSP drops the session on restart. */
	if (s->handle)
		q6voice_session_send(s, &pkt);

	spin_lock(&svc->lock);
	if (svc->sessions[s->path] == s)
		svc->sessions[s->path] = NULL;
	spin_unlock(&svc->lock);

	kref_put(&s->refcount, q6voice_session_free);
}
