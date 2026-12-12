/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOMTEE_FP_TOKEN_TEST_H
#define QCOMTEE_FP_TOKEN_TEST_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/ioctl.h>
#include <linux/string.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stddef.h>
#include <string.h>
#include <linux/ioctl.h>
#include <linux/types.h>
#endif

#define FP_TOKEN_TEST_VERSION 1
#define FP_TOKEN_RESPONSE_SIZE 256
/* Diagnostic only: one participant is not Android's complete shared-secret setup. */
#define FP_TOKEN_TEST_F_NEGOTIATE_SINGLE 1U
#define FP_KM64_SHARED_SECRET_NOT_READY (-10020)
#define FP_KM64_GET_HMAC_SHARING_PARAMS 0x220e
#define FP_KM64_COMPUTE_SHARING_HMAC 0x220f
#define FP_KM64_MESSAGE_VERSION 4
#define FP_KM64_NONCE_SIZE 32
#define FP_KM64_RESPONSE_MAX 1024

enum fp_token_test_stage {
	FP_TOKEN_STAGE_START,
	FP_TOKEN_STAGE_LOOKUP,
	FP_TOKEN_STAGE_LOAD,
	FP_TOKEN_STAGE_REQUEST,
	FP_TOKEN_STAGE_VALIDATE,
	FP_TOKEN_STAGE_FORWARD,
	FP_TOKEN_STAGE_UNLOAD,
	FP_TOKEN_STAGE_DONE,
	/* Append only: preserve the original version-1 stage numbers. */
	FP_TOKEN_STAGE_NEGOTIATE_GET,
	FP_TOKEN_STAGE_NEGOTIATE_COMPUTE,
	FP_TOKEN_STAGE_RETRY_REQUEST,
	FP_TOKEN_STAGE_RETRY_VALIDATE,
};

/* Fixed-size metadata only: no payload pointers, keys, or HATs. */
struct fp_token_test_result {
	__u32 version;
	__u32 flags;
	__u32 stage;
	__u32 reserved;
	__s32 error;
	__s32 km_status;
	__s32 fp_status;
	__s32 unload_error;
	__u32 km_response_len;
	__u32 key_offset;
	__u32 key_len;
	__u32 fp_response_len;
	/* These four words were reserved_out in the original version-1 ABI. */
	__s32 negotiate_get_status;
	__s32 negotiate_compute_status;
	__u32 negotiate_get_len;
	__u32 negotiate_compute_len;
};

#define QCOMTEE_FP_IOCTL_TOKEN_TEST \
	_IOWR('F', 0x12, struct fp_token_test_result)

static inline __u32 fp_token_read_le32(const unsigned char *p)
{
	return (__u32)p[0] | (__u32)p[1] << 8 |
	       (__u32)p[2] << 16 | (__u32)p[3] << 24;
}

static inline void fp_token_write_le32(unsigned char *p, __u32 value)
{
	p[0] = value;
	p[1] = value >> 8;
	p[2] = value >> 16;
	p[3] = value >> 24;
}

/* Parse only status and bounds; the blob is left opaque and never exported. */
static inline int fp_token_validate_response(const unsigned char *response,
					     size_t size, __s32 *status,
					     __u32 *offset, __u32 *length)
{
	__u32 off, len;

	*status = -1;
	*offset = 0;
	*length = 0;
	if (size < sizeof(__u32) || size > FP_TOKEN_RESPONSE_SIZE)
		return -EPROTO;
	*status = (__s32)fp_token_read_le32(response);
	if (*status)
		return -EREMOTEIO;
	if (size < 3 * sizeof(__u32))
		return -EPROTO;
	off = fp_token_read_le32(response + sizeof(__u32));
	len = fp_token_read_le32(response + 2 * sizeof(__u32));
	if (off < 3 * sizeof(__u32) || off > size || !len || len > size - off)
		return -EPROTO;
	*offset = off;
	*length = len;
	return 0;
}

/* GET: status, blob(seed), nonce[32]. Check status even in a four-byte error. */
static inline int fp_km64_validate_sharing_params(const unsigned char *response,
						size_t size, __s32 *status,
						__u32 *seed_length)
{
	__u32 len;

	*status = -1;
	*seed_length = 0;
	if (size < sizeof(__u32) || size > FP_KM64_RESPONSE_MAX)
		return -EPROTO;
	*status = (__s32)fp_token_read_le32(response);
	if (*status)
		return -EREMOTEIO;
	if (size < 2 * sizeof(__u32) + FP_KM64_NONCE_SIZE)
		return -EPROTO;
	len = fp_token_read_le32(response + sizeof(__u32));
	if (len > size - 2 * sizeof(__u32) - FP_KM64_NONCE_SIZE)
		return -EPROTO;
	*seed_length = len;
	return 0;
}

/*
 * Explicit one-participant diagnostic. Preserve the returned nonce exactly,
 * including an all-zero nonce; never invent a replacement or persist the seed.
 */
static inline int fp_km64_build_single_compute(const unsigned char *response,
					      size_t size,
					      unsigned char *request,
					      size_t capacity,
					      size_t *request_size)
{
	__u32 seed_len;
	__s32 status;
	size_t len;
	int ret;

	*request_size = 0;
	ret = fp_km64_validate_sharing_params(response, size, &status, &seed_len);
	if (ret)
		return ret;
	len = 4 * sizeof(__u32) + seed_len + FP_KM64_NONCE_SIZE;
	if (len > capacity)
		return -EMSGSIZE;
	fp_token_write_le32(request, FP_KM64_COMPUTE_SHARING_HMAC);
	fp_token_write_le32(request + 4, FP_KM64_MESSAGE_VERSION);
	fp_token_write_le32(request + 8, 1);
	fp_token_write_le32(request + 12, seed_len);
	memcpy(request + 16, response + 8, seed_len + FP_KM64_NONCE_SIZE);
	*request_size = len;
	return 0;
}

/* COMPUTE: status, blob(sharing_check). Do not expose or reuse that blob as a key. */
static inline int fp_km64_validate_compute(const unsigned char *response,
					  size_t size, __s32 *status)
{
	__u32 len;

	*status = -1;
	if (size < sizeof(__u32) || size > FP_KM64_RESPONSE_MAX)
		return -EPROTO;
	*status = (__s32)fp_token_read_le32(response);
	if (*status)
		return -EREMOTEIO;
	if (size < 2 * sizeof(__u32))
		return -EPROTO;
	len = fp_token_read_le32(response + sizeof(__u32));
	if (!len || len > size - 2 * sizeof(__u32))
		return -EPROTO;
	return 0;
}

#endif /* QCOMTEE_FP_TOKEN_TEST_H */
