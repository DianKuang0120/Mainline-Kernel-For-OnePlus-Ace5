// SPDX-License-Identifier: GPL-2.0-only
/*
 * Load the QSEE5/QTEE fingerprint TA through smcinvoke.
 *
 * SM8650 no longer implements the legacy QSEECOM APP_START SMC.  The vendor
 * loader opens the QSEEComCompatAppLoader service (UID 122) through
 * smcinvoke and calls loadFromRegion with a memory object holding the TA ELF.
 *
 * The qcomtee object API is used directly from the driver's private context;
 * the TA image is allocated from qcom_tzmem (SHM Bridge), which can provide
 * the 9 MiB contiguous buffer that the user-space TEE SHM pool cannot.
 */

#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/cred.h>
#include <linux/capability.h>
#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/fs.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/uaccess.h>

#include "qcomtee.h"
#include "fp_token_test.h"

#define QSEECOM_COMPAT_APP_LOADER_UID	122
#define QSEECOM_COMPAT_APPLOADER_OP_LOAD_FROM_REGION	0
#define IQSEEComCompat_OP_SEND_REQUEST			0
#define QSEECOM_TEE_MAX_IMAGE		SZ_16M
#define KM64_TEST_BUFFER_SIZE			SZ_4K
#define KM64_TEST_RESPONSE_SIZE			SZ_1K
#define KM64_GET_AUTH_TOKEN_KEY			0x205
#define KM64_AUTH_TOKEN_KEY_ARGUMENT		2
#define KM64_AUTH_TOKEN_KEY_REQUEST_SIZE	8
#define KM64_AUTH_TOKEN_KEY_RESPONSE_SIZE	256
#define FP_SET_HMACKEY_CMD			0x7e4
#define FP_SET_HMACKEY_MESSAGE_SIZE		0x130
#define FP_SET_HMACKEY_PAYLOAD_SIZE		(FP_SET_HMACKEY_MESSAGE_SIZE - 0x30)

static bool qcomtee_km64_hmac_test;
module_param_named(km64_hmac_test, qcomtee_km64_hmac_test, bool, 0400);
MODULE_PARM_DESC(km64_hmac_test,
		 "Enable the opt-in keymaster HMAC/StrongBox probe");

static bool qcomtee_km64_authkey_handoff;
module_param_named(km64_authkey_handoff, qcomtee_km64_authkey_handoff,
		   bool, 0400);
MODULE_PARM_DESC(km64_authkey_handoff,
		 "Opt-in: retrieve Keymaster auth-token key and pass it to uff_jv");

static int qcomtee_fp_send(struct qcomtee *qtee, struct qcomtee_object *ctl,
			   const void *req, size_t req_len, void *resp,
			   size_t resp_len, size_t *resp_out,
			   struct qcomtee_object *mem);
static DEFINE_MUTEX(qcomtee_fp_lock);

static int qcomtee_fp_load_image(struct qcomtee *qtee,
				 struct tee_context *tee_ctx,
				 const char *app_name,
				 const char *fw_base,
				 struct qcomtee_object **ctl)
{
	const struct firmware *b00 = NULL, *last_fw = NULL, *seg;
	struct qcom_tzmem_pool_config pool_config = {
		.policy = QCOM_TZMEM_POLICY_STATIC,
	};
	struct qcom_tzmem_pool *pool;
	struct qcomtee_object *mem = NULL;
	struct qcomtee_object *client_env = NULL;
	struct qcomtee_object *app_loader = NULL;
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_arg u[4] = { 0 };
	struct elf64_hdr *ehdr;
	struct elf64_phdr *phdr;
	size_t *offsets = NULL;
	size_t img_len, stage_len;
	char fw[64];
	void *stage;
	int num_images, last, i;
	int ret, result = 0;

	if (ctl)
		*ctl = NULL;

	/*
	 * The smcinvoke app loader wants the ELF file layout: the .b00 header
	 * and every .bNN segment at the p_offset recorded in that header.
	 * This is not the same as the concatenated QSEECOM image.
	 */
	snprintf(fw, sizeof(fw), "%s.b00", fw_base);
	ret = request_firmware(&b00, fw, qtee->dev);
	if (ret) {
		pr_info("fingerprint firmware %s not available: %d\n", fw, ret);
		return ret;
	}

	if (b00->size < sizeof(*ehdr) || memcmp(b00->data, ELFMAG, SELFMAG) ||
	    b00->data[EI_CLASS] != ELFCLASS64) {
		pr_err("%s: not an ELF64 header\n", fw);
		release_firmware(b00);
		return -EINVAL;
	}

	ehdr = (void *)b00->data;
	num_images = ehdr->e_phnum;
	phdr = (void *)(b00->data + ehdr->e_phoff);
	if (num_images < 2 ||
	    ehdr->e_phoff + num_images * sizeof(*phdr) > b00->size) {
		pr_err("%s: bad program header table\n", fw);
		release_firmware(b00);
		return -EINVAL;
	}

	offsets = kcalloc(num_images, sizeof(*offsets), GFP_KERNEL);
	if (!offsets) {
		release_firmware(b00);
		return -ENOMEM;
	}
	for (i = 1; i < num_images; i++)
		offsets[i] = phdr[i].p_offset;

	last = num_images - 1;
	snprintf(fw, sizeof(fw), "%s.b%02d", fw_base, last);
	ret = request_firmware(&last_fw, fw, qtee->dev);
	if (ret) {
		pr_err("fingerprint firmware %s not available: %d\n", fw, ret);
		goto out_free_offsets;
	}

	img_len = offsets[last] + last_fw->size;
	if (!img_len || img_len > QSEECOM_TEE_MAX_IMAGE) {
		pr_err("bad '%s' image size: %zu\n", app_name, img_len);
		ret = -EFBIG;
		goto out_free_last;
	}

	stage_len = PAGE_ALIGN(img_len);
	pool_config.initial_size = stage_len;
	pool_config.max_size = stage_len;
	pool = qcom_tzmem_pool_new(&pool_config);
	if (IS_ERR(pool)) {
		pr_err("qcom_tzmem_pool_new failed: %ld\n", PTR_ERR(pool));
		ret = PTR_ERR(pool);
		goto out_free_last;
	}

	stage = qcom_tzmem_alloc(pool, stage_len, GFP_KERNEL);
	if (!stage) {
		pr_err("qcom_tzmem_alloc(%zu) failed\n", stage_len);
		qcom_tzmem_pool_free(pool);
		ret = -ENOMEM;
		goto out_free_last;
	}
	memset(stage, 0, stage_len);

	memcpy(stage, b00->data, b00->size);
	for (i = 1; i < last; i++) {
		snprintf(fw, sizeof(fw), "%s.b%02d", fw_base, i);
		ret = request_firmware(&seg, fw, qtee->dev);
		if (ret)
			goto out_free_stage;
		if (offsets[i] + seg->size > stage_len) {
			release_firmware(seg);
			ret = -EINVAL;
			goto out_free_stage;
		}
		memcpy(stage + offsets[i], seg->data, seg->size);
		release_firmware(seg);
	}
	memcpy(stage + offsets[last], last_fw->data, last_fw->size);

	release_firmware(b00);
	release_firmware(last_fw);
	kfree(offsets);
	offsets = NULL;
	last_fw = NULL;

	ret = qcomtee_memobj_tzmem_init(&mem, pool, stage, stage, stage_len);
	if (ret) {
		pr_err("memobj init failed: %d\n", ret);
		qcom_tzmem_free(stage);
		qcom_tzmem_pool_free(pool);
		return ret;
	}

	oic = qcomtee_object_invoke_ctx_alloc(tee_ctx);
	if (!oic) {
		ret = -ENOMEM;
		goto out_put_mem;
	}

	client_env = qcomtee_object_get_client_env(oic);
	if (client_env == NULL_QCOMTEE_OBJECT) {
		ret = -EIO;
		goto out_free_oic;
	}

	app_loader = qcomtee_object_get_service(oic, client_env,
						QSEECOM_COMPAT_APP_LOADER_UID);
	if (app_loader == NULL_QCOMTEE_OBJECT) {
		ret = -ENOENT;
		goto out_put_client;
	}

	u[0].b.addr = (void *)app_name;
	u[0].b.size = strlen(app_name);
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[1].o = mem;
	u[1].type = QCOMTEE_ARG_TYPE_IO;
	u[2].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, app_loader,
				       QSEECOM_COMPAT_APPLOADER_OP_LOAD_FROM_REGION,
				       u, &result);
	/* qcomtee_object_do_invoke() takes ownership of the CB input object. */
	mem = NULL;

	if (!ret && !result && u[2].o != NULL_QCOMTEE_OBJECT) {
		*ctl = u[2].o;
		pr_info("loaded '%s' (img %zu bytes)\n", app_name, img_len);
	} else {
		pr_err("loadFromRegion '%s' failed: ret=%d result=%d\n",
		       app_name, ret, result);
		if (u[2].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[2].o);
		if (!ret)
			ret = -EIO;
	}

out_put_client:
	qcomtee_object_put(client_env);
out_free_oic:
	kfree(oic);
out_put_mem:
	if (mem)
		qcomtee_object_put(mem);

	if (app_loader && app_loader != NULL_QCOMTEE_OBJECT)
		qcomtee_object_put(app_loader);

	return ret;

out_free_stage:
	qcom_tzmem_free(stage);
	qcom_tzmem_pool_free(pool);
out_free_last:
	if (last_fw)
		release_firmware(last_fw);
out_free_offsets:
	kfree(offsets);
	if (b00)
		release_firmware(b00);
	return ret;
}

static int qcomtee_fp_load_op2(struct qcomtee *qtee, const char *name,
			       struct qcomtee_object **ctl)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_object *client_env, *app_loader;
	struct qcomtee_arg u[3] = { 0 };
	u32 app_id = 0;
	int ret, result = 0;

	*ctl = NULL;
	oic = qcomtee_object_invoke_ctx_alloc(qtee->ctx);
	if (!oic)
		return -ENOMEM;

	client_env = qcomtee_object_get_client_env(oic);
	if (client_env == NULL_QCOMTEE_OBJECT) {
		kfree(oic);
		return -EIO;
	}
	app_loader = qcomtee_object_get_service(oic, client_env,
						QSEECOM_COMPAT_APP_LOADER_UID);
	if (app_loader == NULL_QCOMTEE_OBJECT) {
		qcomtee_object_put(client_env);
		kfree(oic);
		return -ENOENT;
	}

	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = (void *)name;
	u[0].b.size = strlen(name);
	u[1].type = QCOMTEE_ARG_TYPE_OB;
	u[1].b.addr = &app_id;
	u[1].b.size = sizeof(app_id);
	u[2].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, app_loader, 2, u, &result);
	if (!ret && !result && u[2].o != NULL_QCOMTEE_OBJECT)
		*ctl = u[2].o;
	else if (u[2].o != NULL_QCOMTEE_OBJECT)
		qcomtee_object_put(u[2].o);
	if (!ret && result)
		ret = -EIO;

	pr_info("lookupTA '%s': ret=%d result=%d app_id=%u\n",
		name, ret, result, app_id);

	qcomtee_object_put(app_loader);
	qcomtee_object_put(client_env);
	kfree(oic);
	return ret;
}

/*
 * Load a whole-ELF TA (e.g. keymaster64) through loadFromBuffer (op 1).
 * The keymaster TA is stored as a single ELF file in the keymaster partition,
 * not as the .mdt/.bNN splitbin layout used by the fingerprint TAs.
 */
static int qcomtee_km64_load(struct qcomtee *qtee, struct tee_context *tee_ctx,
			     const char *app_name, const char *fw_name,
			     struct qcomtee_object **ctl)
{
	const struct firmware *fw = NULL;
	struct qcomtee_object *client_env = NULL;
	struct qcomtee_object *app_loader = NULL;
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_arg u[4] = { 0 };
	char dist_name[64] = { 0 };
	int ret, result = 0;

	if (ctl)
		*ctl = NULL;

	ret = request_firmware(&fw, fw_name, qtee->dev);
	if (ret) {
		pr_info("TA firmware %s not available: %d\n", fw_name, ret);
		return ret;
	}
	if (fw->size < 64 || memcmp(fw->data, ELFMAG, SELFMAG)) {
		pr_err("%s: not an ELF image\n", fw_name);
		ret = -EINVAL;
		goto out_release;
	}

	oic = qcomtee_object_invoke_ctx_alloc(tee_ctx);
	if (!oic) {
		ret = -ENOMEM;
		goto out_release;
	}

	client_env = qcomtee_object_get_client_env(oic);
	if (client_env == NULL_QCOMTEE_OBJECT) {
		ret = -EIO;
		goto out_free_oic;
	}

	app_loader = qcomtee_object_get_service(oic, client_env,
						QSEECOM_COMPAT_APP_LOADER_UID);
	if (app_loader == NULL_QCOMTEE_OBJECT) {
		ret = -ENOENT;
		goto out_put_client;
	}

	/* loadFromBuffer: IB elf, IB name, OB dist_name, OO controller. */
	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = (void *)fw->data;
	u[0].b.size = fw->size;
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = (void *)app_name;
	u[1].b.size = strlen(app_name);
	u[2].type = QCOMTEE_ARG_TYPE_OB;
	u[2].b.addr = dist_name;
	u[2].b.size = sizeof(dist_name);
	u[3].type = QCOMTEE_ARG_TYPE_OO;

	ret = qcomtee_object_do_invoke(oic, app_loader, 1, u, &result);
	pr_info("km64 loadFromBuffer '%s': ret=%d result=%d dist='%.*s'\n",
		app_name, ret, result, (int)sizeof(dist_name), dist_name);

	if (!ret && !result && u[3].o != NULL_QCOMTEE_OBJECT) {
		if (ctl)
			*ctl = u[3].o;
	} else {
		if (u[3].o != NULL_QCOMTEE_OBJECT)
			qcomtee_object_put(u[3].o);
		if (!ret)
			ret = -EIO;
	}

out_put_client:
	qcomtee_object_put(app_loader);
	qcomtee_object_put(client_env);
out_free_oic:
	kfree(oic);
out_release:
	release_firmware(fw);
	return ret;
}

/*
 * Send a keymaster command to the keymaster64 TA via IQSEEComCompat_sendRequest.
 * The request is the raw keymaster message: [command_id u32 LE] + [message body].
 */
static int qcomtee_km64_send_cmd(struct qcomtee *qtee,
				 struct qcomtee_object *ctl,
				 const void *req, size_t req_len,
				 void *resp, size_t resp_len,
				 size_t *resp_out)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_arg u[11] = { 0 };
	u32 is64 = 1;
	int i, ret, result = 0;

	if (!ctl)
		return -ENODEV;

	oic = qcomtee_object_invoke_ctx_alloc(qtee->ctx);
	if (!oic)
		return -ENOMEM;

	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = (void *)req;
	u[0].b.size = req_len;
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = resp;
	u[1].b.size = resp_len;
	u[2].type = QCOMTEE_ARG_TYPE_IB;
	u[2].b.addr = &is64;	/* empty embedded-offset array */
	u[2].b.size = 0;
	u[3].type = QCOMTEE_ARG_TYPE_IB;
	u[3].b.addr = &is64;
	u[3].b.size = sizeof(is64);
	u[4].type = QCOMTEE_ARG_TYPE_OB;
	u[4].b.addr = (void *)req;
	u[4].b.size = req_len;
	u[5].type = QCOMTEE_ARG_TYPE_OB;
	u[5].b.addr = resp;
	u[5].b.size = resp_len;
	for (i = 6; i < 10; i++) {
		u[i].type = QCOMTEE_ARG_TYPE_IO;
		u[i].o = NULL_QCOMTEE_OBJECT;
	}

	ret = qcomtee_object_do_invoke(oic, ctl,
				       IQSEEComCompat_OP_SEND_REQUEST,
				       u, &result);
	if (!ret && result)
		ret = -EIO;
	if (resp_out)
		*resp_out = u[5].b.size;

	kfree(oic);
	return ret;
}

/*
 * Opt-in keymaster HMAC probe. The GET response contains seed material, so
 * never dump either request or response buffers. The normal qcomtee probe
 * leaves this disabled; enable with the module parameter only for a deliberate
 * diagnostic run.
 */
static int qcomtee_km64_negotiate_single(struct qcomtee *qtee,
					 struct qcomtee_object *ctl,
					 struct fp_token_test_result *report)
{
	u8 *req, *resp;
	size_t out = 0, req_len = 0;
	u32 seed_len;
	int ret = -ENOMEM;

	report->stage = FP_TOKEN_STAGE_NEGOTIATE_GET;
	report->negotiate_get_status = -1;
	report->negotiate_compute_status = -1;
	if (!ctl)
		return -ENODEV;

	req = kzalloc(KM64_TEST_BUFFER_SIZE, GFP_KERNEL);
	resp = kzalloc(KM64_TEST_BUFFER_SIZE, GFP_KERNEL);
	if (!req || !resp)
		goto out_wipe;

	/* Exactly command + message version: the GET request has no body. */
	put_unaligned_le32(FP_KM64_GET_HMAC_SHARING_PARAMS, req);
	put_unaligned_le32(FP_KM64_MESSAGE_VERSION, req + sizeof(u32));
	ret = qcomtee_km64_send_cmd(qtee, ctl, req, 2 * sizeof(u32), resp,
				    KM64_TEST_RESPONSE_SIZE, &out);
	report->negotiate_get_len = out;
	if (ret)
		goto out_wipe;
	ret = fp_km64_validate_sharing_params(resp, out,
					     &report->negotiate_get_status,
					     &seed_len);
	if (ret)
		goto out_wipe;

	/* One participant only, preserving the TA's nonce, even if it is zero. */
	ret = fp_km64_build_single_compute(resp, out, req,
					 KM64_TEST_BUFFER_SIZE, &req_len);
	if (ret)
		goto out_wipe;
	memzero_explicit(resp, KM64_TEST_BUFFER_SIZE);
	out = 0;
	report->stage = FP_TOKEN_STAGE_NEGOTIATE_COMPUTE;
	ret = qcomtee_km64_send_cmd(qtee, ctl, req, req_len, resp,
				    KM64_TEST_RESPONSE_SIZE, &out);
	report->negotiate_compute_len = out;
	if (!ret)
		ret = fp_km64_validate_compute(resp, out,
					       &report->negotiate_compute_status);

out_wipe:
	if (req) {
		memzero_explicit(req, KM64_TEST_BUFFER_SIZE);
		kfree(req);
	}
	if (resp) {
		memzero_explicit(resp, KM64_TEST_BUFFER_SIZE);
		kfree(resp);
	}
	return ret;
}

static void qcomtee_km64_test_hmac(struct qcomtee *qtee,
				   struct qcomtee_object *ctl)
{
	struct fp_token_test_result report = { 0 };
	int ret;

	ret = qcomtee_km64_negotiate_single(qtee, ctl, &report);
	pr_info("km64 single-participant diagnostic: ret=%d stage=%u get=%d get_len=%u compute=%d compute_len=%u\n",
		ret, report.stage, report.negotiate_get_status,
		report.negotiate_get_len, report.negotiate_compute_status,
		report.negotiate_compute_len);
}

static int qcomtee_fp_send_spi_init(struct qcomtee *qtee,
				    struct qcomtee_object *ctl)
{
	const struct firmware *fw;
	struct qcomtee_object *mem = NULL;
	struct tee_shm *shm;
	void *req, *resp, *va;
	size_t out = 0;
	int ret;

	ret = request_firmware(&fw, "fp_spi_init.bin", qtee->dev);
	if (ret) {
		pr_warn("fp_spi_init.bin not available: %d\n", ret);
		return ret;
	}
	req = kzalloc(64, GFP_KERNEL);
	resp = kzalloc(2048, GFP_KERNEL);
	shm = tee_shm_alloc_priv_buf(qtee->ctx, fw->size);
	if (!req || !resp || IS_ERR(shm)) {
		if (!IS_ERR(shm))
			tee_shm_put(shm);
		kfree(req);
		kfree(resp);
		release_firmware(fw);
		return -ENOMEM;
	}
	va = tee_shm_get_va(shm, 0);
	if (IS_ERR(va)) {
		ret = PTR_ERR(va);
		tee_shm_put(shm);
		kfree(req);
		kfree(resp);
		release_firmware(fw);
		return ret;
	}
	memcpy(va, fw->data, fw->size);
	*(u32 *)req = fw->size;
	ret = qcomtee_memobj_shm_init(&mem, shm);
	if (ret) {
		tee_shm_put(shm);
		kfree(req);
		kfree(resp);
		release_firmware(fw);
		return ret;
	}
	qcomtee_object_get(mem);
	ret = qcomtee_fp_send(qtee, ctl, req, 64, resp, 2048, &out, mem);
	pr_info("spi init modified: ret=%d out=%zu\n", ret, out);
	qcomtee_object_put(mem);
	kfree(req);
	kfree(resp);
	release_firmware(fw);
	return ret;
}

/*
 * IQSEEComCompat_unload (op 2): gracefully unload an app controller while the
 * TZ keeps the TA runtime state alive.  This is what QSEECom_shutdown_app()
 * does in userspace; it must NOT be replaced by qcomtee_object_put() (which is
 * Object release / 0xffff and tears the TA instance down, losing the sensor
 * state that the JV core needs for capture).
 */
static int qcomtee_fp_unload(struct qcomtee *qtee,
			     struct qcomtee_object *ctl)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_arg u[1] = { { .type = QCOMTEE_ARG_TYPE_INV } };
	int ret, result = 0;

	if (!ctl)
		return -ENODEV;

	oic = qcomtee_object_invoke_ctx_alloc(qtee->ctx);
	if (!oic)
		return -ENOMEM;

	ret = qcomtee_object_do_invoke(oic, ctl, 2, u, &result);
	pr_info("unload app: ret=%d result=%d\n", ret, result);
	kfree(oic);

	if (!ret && result)
		ret = -EIO;

	return ret;
}

int qcomtee_fp_load(struct qcomtee *qtee)
{
	struct qcomtee_object *spi_region = NULL;
	struct qcomtee_object *spi_app = NULL;
	int spi_init_ret, unload_ret;
	int ret;

	/*
	 * Follow the vendor order exactly: load the uff_spi splitbin, start its
	 * app from the region, send the 408-byte SPI init blob (which leaves the
	 * sensor initialized), then *unload* (not release) the SPI app controller
	 * before loading uff_jv.  IQSEEComCompat_unload (op 2) keeps the TA
	 * runtime state in TZ; Object release (0xffff) would tear the sensor
	 * instance down and JV's capture would fail with 0x66.
	 */
	ret = qcomtee_fp_load_image(qtee, qtee->ctx,
				    "/odm/vendor/firmware/uff_spi",
				    "uff_spi", &spi_region);
	if (ret)
		goto out_spi;

	ret = qcomtee_fp_load_op2(qtee, "/odm/vendor/firmware/uff_spi",
				  &spi_app);
	if (ret || !spi_app) {
		if (!ret)
			ret = -EIO;
		goto out_spi;
	}

	spi_init_ret = qcomtee_fp_send_spi_init(qtee, spi_app);
	/* Always attempt the vendor shutdown, even if SPI initialization failed. */
	unload_ret = qcomtee_fp_unload(qtee, spi_app);
	qcomtee_object_put(spi_app);
	spi_app = NULL;
	qcomtee_object_put(spi_region);
	spi_region = NULL;
	if (spi_init_ret) {
		ret = spi_init_ret;
		goto out_spi;
	}
	if (unload_ret) {
		ret = unload_ret;
		goto out_spi;
	}
	msleep(500);

	ret = qcomtee_fp_load_image(qtee, qtee->ctx,
				    "/odm/vendor/firmware/uff_jv",
				    "uff_jv", &qtee->fp_jv_region);
	if (!ret)
		ret = qcomtee_fp_load_op2(qtee, "/odm/vendor/firmware/uff_jv",
					  &qtee->fp_ctl);
	if (!ret && !qtee->fp_ctl)
		ret = -EIO;
	if (ret) {
		pr_err("fingerprint JV setup failed: %d\n", ret);
		return ret;
	}

	/* Keymaster/StrongBox probing is opt-in; it is not part of FP startup. */
	if (qcomtee_km64_hmac_test) {
		ret = qcomtee_km64_load(qtee, qtee->ctx, "keymaster64",
					"keymaster64", &qtee->fp_km64_ctl);
		if (ret)
			pr_warn("km64 test load failed: %d\n", ret);
		else
			qcomtee_km64_test_hmac(qtee, qtee->fp_km64_ctl);
	}

	return 0;

out_spi:
	if (spi_app)
		qcomtee_object_put(spi_app);
	if (spi_region)
		qcomtee_object_put(spi_region);
	pr_err("fingerprint SPI setup failed: %d\n", ret);
	return ret;
}

/*
 * IQSEEComCompat sendRequest: four input buffers (request, response, embedded
 * offsets, is64), two output buffers (same request/response buffers), and four
 * input objects (unused here).  This is the simple QSEECom_send_cmd path.
 */
static int qcomtee_fp_send(struct qcomtee *qtee, struct qcomtee_object *ctl,
			   const void *req, size_t req_len, void *resp,
			   size_t resp_len, size_t *resp_out,
			   struct qcomtee_object *mem)
{
	struct qcomtee_object_invoke_ctx *oic;
	struct qcomtee_arg u[11] = { 0 };
	u32 embedded[4] = { 4, 0, 0, 0 };
	u32 is64 = 1;
	int i, ret, result = 0;

	if (!ctl) {
		ret = -ENODEV;
		goto out_put_input_mem;
	}
	if (req_len < 64 || resp_len < 64) {
		ret = -EINVAL;
		goto out_put_input_mem;
	}

	oic = qcomtee_object_invoke_ctx_alloc(qtee->ctx);
	if (!oic) {
		ret = -ENOMEM;
		goto out_put_input_mem;
	}

	u[0].type = QCOMTEE_ARG_TYPE_IB;
	u[0].b.addr = (void *)req;
	u[0].b.size = req_len;
	u[1].type = QCOMTEE_ARG_TYPE_IB;
	u[1].b.addr = resp;
	u[1].b.size = resp_len;
	u[2].type = QCOMTEE_ARG_TYPE_IB;
	if (mem) {
		/* Tell QSEEComCompat to write the object handle at req[4]. */
		u[2].b.addr = embedded;
		u[2].b.size = sizeof(embedded);
	} else {
		u[2].b.addr = &is64;	/* Zero-length embedded-offset array. */
		u[2].b.size = 0;
	}
	u[3].type = QCOMTEE_ARG_TYPE_IB;
	u[3].b.addr = &is64;
	u[3].b.size = sizeof(is64);
	u[4].type = QCOMTEE_ARG_TYPE_OB;
	u[4].b.addr = (void *)req;
	u[4].b.size = req_len;
	u[5].type = QCOMTEE_ARG_TYPE_OB;
	u[5].b.addr = resp;
	u[5].b.size = resp_len;
	for (i = 6; i < 10; i++) {
		u[i].type = QCOMTEE_ARG_TYPE_IO;
		u[i].o = NULL_QCOMTEE_OBJECT;
	}
	if (mem)
		u[6].o = mem;

	ret = qcomtee_object_do_invoke(oic, ctl,
				       IQSEEComCompat_OP_SEND_REQUEST,
				       u, &result);
	if (!ret && result)
		ret = -EIO;
	if (resp_out)
		*resp_out = u[5].b.size;

	kfree(oic);
	return ret;

out_put_input_mem:
	/* Match the ownership transfer made by qcomtee_object_do_invoke(). */
	if (mem)
		qcomtee_object_put(mem);
	return ret;
}

/*
 * Exercise the vendor HMAC-key handoff without exposing its response bytes.
 * The Keymaster response is copied verbatim into SET_HMACKEY's payload, as
 * the Android HAL does. Only status and bounds metadata are logged.
 */
static int qcomtee_km64_test_authkey_handoff(struct qcomtee *qtee,
					   struct fp_token_test_result *report)
{
	struct qcomtee_object *km_ctl = NULL;
	struct qcomtee_object *mem = NULL;
	struct tee_shm *shm = NULL;
	u8 km_req[64] = { 0 };
	u8 km_resp[KM64_AUTH_TOKEN_KEY_RESPONSE_SIZE] = { 0 };
	u8 fp_req[64] = { 0 };
	u8 fp_resp[64] = { 0 };
	u8 *fp_msg = NULL;
	void *fp_va = NULL;
	size_t km_out = 0, fp_out = 0;
	u32 key_offset = 0, key_len = 0;
	s32 km_status = -1, fp_status = -1;
	int ret, unload_ret = 0;
	enum fp_token_test_stage stage = FP_TOKEN_STAGE_START;

	report->negotiate_get_status = -1;
	report->negotiate_compute_status = -1;
	if (!qtee->fp_ctl) {
		ret = -ENODEV;
		goto out;
	}
	stage = FP_TOKEN_STAGE_LOOKUP;
	ret = qcomtee_fp_load_op2(qtee, "keymaster64", &km_ctl);
	if (ret || !km_ctl) {
		stage = FP_TOKEN_STAGE_LOAD;
		ret = qcomtee_km64_load(qtee, qtee->ctx, "keymaster64",
					"keymaster64", &km_ctl);
	}
	if (ret || !km_ctl) {
		if (!ret)
			ret = -EIO;
		stage = FP_TOKEN_STAGE_LOAD;
		goto out;
	}

	put_unaligned_le32(KM64_GET_AUTH_TOKEN_KEY, km_req);
	put_unaligned_le32(KM64_AUTH_TOKEN_KEY_ARGUMENT, km_req + sizeof(u32));
	stage = FP_TOKEN_STAGE_REQUEST;
	ret = qcomtee_km64_send_cmd(qtee, km_ctl, km_req,
				    KM64_AUTH_TOKEN_KEY_REQUEST_SIZE, km_resp,
				    sizeof(km_resp), &km_out);
	if (ret)
		goto out;

	stage = FP_TOKEN_STAGE_VALIDATE;
	ret = fp_token_validate_response(km_resp, km_out, &km_status,
					 &key_offset, &key_len);
	if (ret == -EREMOTEIO && km_status == FP_KM64_SHARED_SECRET_NOT_READY &&
	    (report->flags & FP_TOKEN_TEST_F_NEGOTIATE_SINGLE)) {
		ret = qcomtee_km64_negotiate_single(qtee, km_ctl, report);
		stage = report->stage;
		if (ret)
			goto out;
		memzero_explicit(km_resp, sizeof(km_resp));
		km_out = 0;
		km_status = -1;
		stage = FP_TOKEN_STAGE_RETRY_REQUEST;
		ret = qcomtee_km64_send_cmd(qtee, km_ctl, km_req,
					    KM64_AUTH_TOKEN_KEY_REQUEST_SIZE,
					    km_resp, sizeof(km_resp), &km_out);
		if (ret)
			goto out;
		stage = FP_TOKEN_STAGE_RETRY_VALIDATE;
		ret = fp_token_validate_response(km_resp, km_out, &km_status,
						 &key_offset, &key_len);
	}
	if (ret)
		goto out;

	/* Match the recovered HAL order: close Keymaster before forwarding. */
	stage = FP_TOKEN_STAGE_UNLOAD;
	unload_ret = qcomtee_fp_unload(qtee, km_ctl);
	qcomtee_object_put(km_ctl);
	km_ctl = NULL;
	if (unload_ret) {
		ret = unload_ret;
		goto out;
	}

	stage = FP_TOKEN_STAGE_FORWARD;
	fp_msg = kzalloc(FP_SET_HMACKEY_MESSAGE_SIZE, GFP_KERNEL);
	if (!fp_msg) {
		ret = -ENOMEM;
		goto out;
	}
	put_unaligned_le32(2, fp_msg);
	put_unaligned_le32(FP_SET_HMACKEY_CMD, fp_msg + sizeof(u32));
	/* An untouched shared buffer must not be mistaken for TA success. */
	put_unaligned_le32(U32_MAX, fp_msg + 8);
	put_unaligned_le32(FP_SET_HMACKEY_MESSAGE_SIZE, fp_msg + 0x18);
	put_unaligned_le32(0, fp_msg + 0x1c);
	memcpy(fp_msg + 0x30, km_resp, sizeof(km_resp));

	shm = tee_shm_alloc_priv_buf(qtee->ctx, FP_SET_HMACKEY_MESSAGE_SIZE);
	if (IS_ERR(shm)) {
		ret = PTR_ERR(shm);
		shm = NULL;
		goto out;
	}
	fp_va = tee_shm_get_va(shm, 0);
	if (IS_ERR(fp_va)) {
		ret = PTR_ERR(fp_va);
		fp_va = NULL;
		goto out;
	}
	memcpy(fp_va, fp_msg, FP_SET_HMACKEY_MESSAGE_SIZE);
	ret = qcomtee_memobj_shm_init(&mem, shm);
	if (ret)
		goto out;
	shm = NULL; /* The memory object now owns the tee_shm reference. */

	put_unaligned_le32(0xf000 + FP_SET_HMACKEY_MESSAGE_SIZE, fp_req);
	stage = FP_TOKEN_STAGE_FORWARD;
	qcomtee_object_get(mem);
	ret = qcomtee_fp_send(qtee, qtee->fp_ctl, fp_req, sizeof(fp_req),
			      fp_resp, sizeof(fp_resp), &fp_out, mem);
	/* Read status from the actual shared object, not the original copy. */
	if (!ret)
		fp_status = (s32)get_unaligned_le32(fp_va + 8);
	memzero_explicit(fp_va, FP_SET_HMACKEY_MESSAGE_SIZE);
	if (!ret && fp_status)
		ret = -EREMOTEIO;

out:
	stage = ret ? stage : FP_TOKEN_STAGE_DONE;
	if (km_ctl) {
		unload_ret = qcomtee_fp_unload(qtee, km_ctl);
		if (!ret && unload_ret) {
			ret = unload_ret;
			stage = FP_TOKEN_STAGE_UNLOAD;
		}
		qcomtee_object_put(km_ctl);
	}
	if (fp_va)
		memzero_explicit(fp_va, FP_SET_HMACKEY_MESSAGE_SIZE);
	if (mem)
		qcomtee_object_put(mem);
	if (shm)
		tee_shm_put(shm);
	if (fp_msg) {
		memzero_explicit(fp_msg, FP_SET_HMACKEY_MESSAGE_SIZE);
		kfree(fp_msg);
	}
	memzero_explicit(km_req, sizeof(km_req));
	memzero_explicit(km_resp, sizeof(km_resp));
	memzero_explicit(fp_req, sizeof(fp_req));
	memzero_explicit(fp_resp, sizeof(fp_resp));

	report->stage = stage;
	report->error = ret;
	report->km_status = km_status;
	report->fp_status = fp_status;
	report->unload_error = unload_ret;
	report->km_response_len = km_out;
	report->key_offset = key_offset;
	report->key_len = key_len;
	report->fp_response_len = fp_out;
	return ret;
}

static long qcomtee_fp_ioctl_token_test(struct qcomtee *qtee, void __user *uarg)
{
	struct fp_token_test_result report;
	u32 flags;

	if (!capable(CAP_SYS_ADMIN) || !qcomtee_km64_authkey_handoff)
		return -EPERM;
	if (copy_from_user(&report, uarg, sizeof(report)))
		return -EFAULT;
	if (report.version != FP_TOKEN_TEST_VERSION || report.reserved ||
	    (report.flags & ~FP_TOKEN_TEST_F_NEGOTIATE_SINGLE))
		return -EINVAL;

	flags = report.flags;
	memset(&report, 0, sizeof(report));
	report.version = FP_TOKEN_TEST_VERSION;
	report.flags = flags;
	/* Test failures are returned as metadata; ioctl errors mean ABI/access failure. */
	qcomtee_km64_test_authkey_handoff(qtee, &report);
	if (copy_to_user(uarg, &report, sizeof(report)))
		return -EFAULT;
	return 0;
}

#define QCOMTEE_FP_IOCTL_SEND _IOWR('F', 0x10, struct qcomtee_fp_send_arg)
#define QCOMTEE_FP_IOCTL_SEND_DATA \
	_IOWR('F', 0x11, struct qcomtee_fp_send_data_arg)

struct qcomtee_fp_send_arg {
	__u64 req;
	__u32 req_len;
	__u32 resp_len;
	__u64 resp;
};

struct qcomtee_fp_send_data_arg {
	__u64 req;
	__u32 req_len;
	__u32 resp_len;
	__u64 resp;
	__u64 data;
	__u32 data_len;
	__u32 data_out_len;
	/* QSEECom request word 0; 0 means data_len. */
	__u32 qsee_len;
	/* Shared-object capacity; 0 means data_len. */
	__u32 data_cap;
};

static struct qcomtee *qcomtee_fp_qtee;

static int qcomtee_fp_open(struct inode *inode, struct file *filp)
{
	if (!qcomtee_fp_qtee)
		return -ENODEV;
	filp->private_data = qcomtee_fp_qtee;

	return 0;
}

static long qcomtee_fp_ioctl_send_data(struct qcomtee *qtee,
				       void __user *uarg)
{
	struct qcomtee_fp_send_data_arg a;
	struct qcomtee_object *mem;
	struct tee_shm *shm;
	void __user *req_user;
	void __user *resp_user;
	void __user *data_user;
	void *req, *resp;
	void *va;
	size_t shm_len;
	size_t out = 0;
	int ret;

	if (copy_from_user(&a, uarg, sizeof(a)))
		return -EFAULT;

	if (!a.req || !a.resp || !a.data || a.req_len < 64 ||
	    a.resp_len < 64 || a.data_len < 48 || a.data_len > SZ_1M ||
	    a.req_len > SZ_1M || a.resp_len > SZ_1M)
		return -EINVAL;

	req_user = (void __user *)(uintptr_t)a.req;
	resp_user = (void __user *)(uintptr_t)a.resp;
	data_user = (void __user *)(uintptr_t)a.data;

	/* The vendor HAL reserves a large trailing buffer (normally 0xf000). */
	shm_len = a.data_cap ? a.data_cap : a.data_len;
	if (shm_len < a.data_len || shm_len > SZ_1M)
		return -EINVAL;

	req = memdup_user(req_user, a.req_len);
	if (IS_ERR(req))
		return PTR_ERR(req);
	resp = kzalloc(a.resp_len, GFP_KERNEL);
	if (!resp) {
		ret = -ENOMEM;
		goto out_free_req;
	}

	shm = tee_shm_alloc_priv_buf(qtee->ctx, shm_len);
	if (IS_ERR(shm)) {
		ret = PTR_ERR(shm);
		goto out_free_resp;
	}
	va = tee_shm_get_va(shm, 0);
	if (IS_ERR(va)) {
		ret = PTR_ERR(va);
		goto out_put_shm;
	}
	if (copy_from_user(va, data_user, a.data_len)) {
		ret = -EFAULT;
		goto out_put_shm;
	}
	if (shm_len > a.data_len)
		memset(va + a.data_len, 0, shm_len - a.data_len);

	ret = qcomtee_memobj_shm_init(&mem, shm);
	if (ret) {
		tee_shm_put(shm);
		goto out_free_resp;
	}

	/* QSEEComCompat command header: word 0 is normally the length. */
	*(u32 *)req = a.qsee_len ? a.qsee_len : a.data_len;

	/* One reference for the invocation, one for reading the response. */
	qcomtee_object_get(mem);
	ret = qcomtee_fp_send(qtee, qtee->fp_ctl, req, a.req_len, resp,
				 a.resp_len, &out,
			      mem);
	if (!ret) {
		/*
		 * CAPTURE_IMG starts the sensor capture and may fill the shared
		 * object asynchronously.  Keep the memory object alive briefly so
		 * that the TA has a chance to write the image before we copy it.
		 */
		if (a.data_len >= 8 && *(u32 *)(va + 4) == 0x7d4)
			msleep(200);
		if (copy_to_user(data_user, va, shm_len)) {
			ret = -EFAULT;
			goto out_put_mem;
		}
		if (out > a.resp_len)
			out = a.resp_len;
		if (copy_to_user(resp_user, resp, out)) {
			ret = -EFAULT;
			goto out_put_mem;
		}
		a.resp_len = out;
		a.data_out_len = shm_len;
		if (copy_to_user(uarg, &a, sizeof(a)))
			ret = -EFAULT;
	}

out_put_mem:
	qcomtee_object_put(mem);
out_free_resp:
	kfree(resp);
out_free_req:
	kfree(req);
	return ret;

out_put_shm:
	tee_shm_put(shm);
	goto out_free_resp;
}

static long qcomtee_fp_ioctl_locked(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct qcomtee *qtee = filp->private_data;
	struct qcomtee_fp_send_arg a;
	void __user *req_user;
	void __user *resp_user;
	void *req, *resp;
	size_t out = 0;
	int ret;

	if (cmd == QCOMTEE_FP_IOCTL_TOKEN_TEST)
		return qcomtee_fp_ioctl_token_test(qtee, (void __user *)arg);
	if (cmd == QCOMTEE_FP_IOCTL_SEND_DATA)
		return qcomtee_fp_ioctl_send_data(qtee, (void __user *)arg);
	if (cmd != QCOMTEE_FP_IOCTL_SEND)
		return -ENOTTY;
	if (copy_from_user(&a, (void __user *)arg, sizeof(a)))
		return -EFAULT;

	if (!a.req || !a.resp || a.req_len < 64 || a.resp_len < 64 ||
	    a.req_len > SZ_1M || a.resp_len > SZ_1M)
		return -EINVAL;

	req_user = (void __user *)(uintptr_t)a.req;
	resp_user = (void __user *)(uintptr_t)a.resp;

	req = memdup_user(req_user, a.req_len);
	if (IS_ERR(req))
		return PTR_ERR(req);

	resp = kzalloc(a.resp_len, GFP_KERNEL);
	if (!resp) {
		ret = -ENOMEM;
		goto out_free_req;
	}

	ret = qcomtee_fp_send(qtee, qtee->fp_ctl, req, a.req_len, resp,
				 a.resp_len, &out,
			      NULL);
	if (!ret) {
		if (out > a.resp_len)
			out = a.resp_len;
		if (copy_to_user(resp_user, resp, out)) {
			ret = -EFAULT;
			goto out_free_resp;
		}
		a.resp_len = out;
		if (copy_to_user((void __user *)arg, &a, sizeof(a)))
			ret = -EFAULT;
	}

out_free_resp:
	kfree(resp);
out_free_req:
	kfree(req);
	return ret;
}

static long qcomtee_fp_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	long ret;

	if (mutex_lock_interruptible(&qcomtee_fp_lock))
		return -ERESTARTSYS;
	ret = qcomtee_fp_ioctl_locked(filp, cmd, arg);
	mutex_unlock(&qcomtee_fp_lock);
	return ret;
}

static const struct file_operations qcomtee_fp_fops = {
	.owner = THIS_MODULE,
	.open = qcomtee_fp_open,
	.unlocked_ioctl = qcomtee_fp_ioctl,
	.llseek = noop_llseek,
};

int qcomtee_fp_init(struct qcomtee *qtee)
{
	int ret;

	qtee->fp_misc.minor = MISC_DYNAMIC_MINOR;
	qtee->fp_misc.name = "qcomtee_fp";
	qtee->fp_misc.fops = &qcomtee_fp_fops;
	qtee->fp_misc.mode = 0600;

	ret = misc_register(&qtee->fp_misc);
	if (ret)
		return ret;

	qcomtee_fp_qtee = qtee;
	qtee->fp_misc_ok = true;
	pr_info("fingerprint command device /dev/qcomtee_fp ready\n");

	return 0;
}

void qcomtee_fp_exit(struct qcomtee *qtee)
{
	if (qtee->fp_misc_ok) {
		misc_deregister(&qtee->fp_misc);
		qtee->fp_misc_ok = false;
	}
	if (qcomtee_fp_qtee == qtee)
		qcomtee_fp_qtee = NULL;
}
