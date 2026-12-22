// SPDX-License-Identifier: GPL-2.0-only
/*
 * Phase-A register-only stub: binds APR svc 9/10/11, zero audio path.
 * Phase-B draft: /dev/msm_audio_cal ioctl stub + register-leg stubs.
 * Phase-C draft: ALSA PCM backend stub + CVP-create cal-gate stubs.
 *
 * Template: q6asm_probe() in sound/soc/qcom/qdsp6/q6asm.c (devm_kzalloc,
 * store adev, dev_set_drvdata) + q6core remove shape in q6core.c.
 * Misc template: adi_miscdev in drivers/char/adi.c:207. No miscdevice
 * exists under sound/soc/qcom at HEAD (zero hits, checker recomputes).
 * One apr_driver x three compatibles (q6voice Phase-A option), unlike
 * the one-driver-per-service siblings q6core/q6afe/q6asm/q6adm.
 *
 * ponytail: probe/remove/callback-log only. No session sends, no cal
 * data path. Ioctl validates magic/nr only, logs, returns -EOPNOTSUPP.
 * Phase-C PCM ops are stubs: hw_params accepts 8000/16000 mono S16_LE
 * only, prepare/trigger return -EOPNOTSUPP. Add each leg (and the
 * dma-buf import) when the cal store lands; upgrade path is the
 * ported q6voice engine.
 */
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/soc/qcom/apr.h>
#include <dt-bindings/soc/qcom,apr.h>
#include <sound/soc.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

/* Downstream: CAL_IOCTL_MAGIC 'a', nr 200-205
 * (linux-android/techpack/audio/include/uapi/linux/msm_audio_calibration.h:7,9). */
#define Q6VOICE_CAL_IOCTL_MAGIC	'a'
#define Q6VOICE_CAL_NR_MIN	200
#define Q6VOICE_CAL_NR_MAX	205

struct q6voice {
	struct apr_device *adev;
	struct miscdevice miscdev;
	bool cal_registered;
};

static int q6voice_callback(struct apr_device *adev,
			    struct apr_resp_pkt *data)
{
	dev_dbg(&adev->dev, "q6voice svc %u rsp opcode 0x%x dropped (register-only)\n",
		adev->svc_id, data->hdr.opcode);
	return 0;
}

/* UNSIZED-HOLE: dma-buf import leg. Downstream msm_audio_ion_import
 * (linux-android/techpack/audio/dsp/audio_cal_utils.c:611, alloc leg
 * cal_block_ion_alloc:601) has no mainline qdsp6 equivalent: q6asm/
 * q6afe/q6adm/q6core have zero ion/misc/dma_buf hits. Until a
 * mem_handle -> dma-buf -> paddr/kvaddr import exists, paddr stays 0
 * and no register leg below may send to ADSP. */
static int __maybe_unused q6voice_cal_import(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* TODO Phase-B leg 1/4 (CVS): downstream voice_send_cvs_register_cal_cmd
 * (linux-android/techpack/audio/dsp/q6voice.c:2624, 97 lines), opcode
 * 0x00011369 (include/dsp/q6voice.h:780), apr send :2690. */
static int __maybe_unused q6voice_register_cvs_cal(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* TODO Phase-B leg 2/4 (CVP devcfg): downstream
 * voice_send_cvp_register_dev_cfg_cmd (dsp/q6voice.c:2921, 87 lines),
 * opcode 0x00011371 (include/dsp/q6voice.h:1279), send :2976. */
static int __maybe_unused q6voice_register_cvp_devcfg(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* TODO Phase-B leg 3/4 (CVP cal): downstream
 * voice_send_cvp_register_cal_cmd (dsp/q6voice.c:3070, 105 lines),
 * opcode 0x00011373 (include/dsp/q6voice.h:1289), send :3144. */
static int __maybe_unused q6voice_register_cvp_cal(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* TODO Phase-B leg 4/4 (CVP vol): downstream
 * voice_send_cvp_register_vol_cal_cmd (dsp/q6voice.c:3238, 98 lines),
 * opcode 0x00011374 (include/dsp/q6voice.h:1292), send :3304.
 * Fixed upload order CVS, devcfg, CVP cal, vol: dsp/q6voice.c:4403. */
static int __maybe_unused q6voice_register_cvp_vol_cal(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* Stub errno: -EOPNOTSUPP (95, include/uapi/asm-generic/errno.h:78) for
 * valid nr 200-205; -EINVAL (22, errno-base.h:26) outside. -ENOSYS (38,
 * errno.h:18) deliberately avoided: errno.h:13-17 says syscall/impl
 * code should refrain from returning -ENOSYS. No payload peek yet:
 * cal_type 0-8 validation rides with the cal store/import leg. */
static long q6voice_cal_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	unsigned int type = _IOC_TYPE(cmd);
	unsigned int nr = _IOC_NR(cmd);

	if (type != Q6VOICE_CAL_IOCTL_MAGIC ||
	    nr < Q6VOICE_CAL_NR_MIN || nr > Q6VOICE_CAL_NR_MAX)
		return -EINVAL;

	pr_info("msm_audio_cal ioctl nr %u stub (-EOPNOTSUPP)\n", nr);
	return -EOPNOTSUPP;
}

static const struct file_operations q6voice_cal_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= q6voice_cal_ioctl,
};

/* Phase-C cal gates at the CVP-create points (tmp/lane_q6phasec
 * phasec_table.tsv cal_edge rows). Downstream CVP create needs the
 * RX/TX topology blocks (UAPI types 0/1) before seq 11-14 run:
 * voice_send_cvp_create_cmd at dsp/q6voice.c:2814 reads topology ids
 * via voc_get_tx_rx_topology:2855 and voice_set_topology_specific_
 * info:2859-2860 (cal_edge/topo_ids_create). Media-fmt seq 09 and
 * topology-commit seq 10 consume the same types 0/1 blocks
 * indirectly (cal_edge/topo_channels_mediafmt, :8804). No APR reg
 * leg carries types 0/1; ids ride the create payload. */
/* TODO cal_edge/topo_ids_create: fetch types 0/1 blocks, copy ids and
 * channel mapping into the CVP create payload. */
static int __maybe_unused q6voice_gate_cvp_create_topo(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* UNSIZED-HOLE (inherited Phase-B q6voice_cal_import above): the
 * PCM-probe shared-memory leg. Downstream msm_pcm_probe calls
 * voc_alloc_cal_shared_memory at asoc/msm-pcm-voice-v2.c:778 before
 * platform registration (cal_edge/shared_mem_probe); remap sets
 * q6map_handle from common.cal_mem_handle and every reg leg needs
 * a mapped handle. Until the dma-buf import lands, no handle. */
/* TODO cal_edge/shared_mem_probe: alloc the cal shared memory. */
static int __maybe_unused q6voice_gate_cal_shared_mem(struct q6voice *voice)
{
	return -EOPNOTSUPP;
}

/* ALSA PCM backend stub. Templates: mainline q6asm-dai.c component
 * ops (q6asm_fe_dai_component:1214, open:352, hw_params:476,
 * prepare:212, trigger:321, pointer:463) and downstream voice PCM
 * ops table at asoc/msm-pcm-voice-v2.c:728 (old platform API; the
 * modern port re-shapes it as this component driver, Phase-C
 * alsa_ds/ops_table). Hardware limits are the downstream
 * msm_pcm_hardware values verbatim: S16_LE, 8000|16000, mono,
 * 2x4096 buffer, periods 2-4 (msm-pcm-voice-v2.c:38-57).
 * ponytail: no machine dai-link yet (mainline sm8250.c has 8 links,
 * none voice, and its BE fixup forces 48000 at sm8250.c:58-67; the
 * voice link needs an exemption, Phase-C alsa_ml/be_fixup_48k).
 * Registration below therefore creates no card and no PCM device
 * until the port lane adds that link. */
static const struct snd_pcm_hardware q6voice_pcm_hardware = {
	.info		= (SNDRV_PCM_INFO_INTERLEAVED |
			   SNDRV_PCM_INFO_PAUSE | SNDRV_PCM_INFO_RESUME),
	.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	.rates		= SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
	.rate_min	= 8000,
	.rate_max	= 16000,
	.channels_min	= 1,
	.channels_max	= 1,
	.buffer_bytes_max = 4096 * 2,
	.period_bytes_min = 2048,
	.period_bytes_max = 4096,
	.periods_min	= 2,
	.periods_max	= 4,
	.fifo_size	= 0,
};

static int q6voice_pcm_open(struct snd_soc_component *component,
			    struct snd_pcm_substream *substream)
{
	substream->runtime->hw = q6voice_pcm_hardware;
	snd_soc_set_runtime_hwparams(substream, &q6voice_pcm_hardware);
	substream->runtime->private_data =
		snd_soc_component_get_drvdata(component);
	return 0;
}

/* Accept only the downstream constraint set (8000/16000 Hz, mono,
 * S16_LE; alsa_ds/hw_rates). Deliberate deviation: downstream
 * msm_pcm_hw_params:283 is a no-op beyond the runtime buffer, this
 * stub enforces the rates so a 48000 Hz machine fixup fails here
 * with -EINVAL instead of silently programming nothing. Valid
 * params are logged only: no vocoder rate is programmed (the AP
 * never configures it downstream, alsa_ds/hw_params_stub). */
static int q6voice_pcm_hw_params(struct snd_soc_component *component,
				 struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params)
{
	unsigned int rate = params_rate(params);
	unsigned int channels = params_channels(params);

	if ((rate != 8000 && rate != 16000) || channels != 1 ||
	    params_format(params) != SNDRV_PCM_FORMAT_S16_LE) {
		dev_err(component->dev,
			"q6voice hw_params reject rate %u ch %u fmt %u (-EINVAL)\n",
			rate, channels, params_format(params));
		return -EINVAL;
	}
	dev_info(component->dev,
		 "q6voice hw_params rate %u ch 1 S16_LE accepted (stub)\n",
		 rate);
	return 0;
}

static int q6voice_pcm_close(struct snd_soc_component *component,
			     struct snd_pcm_substream *substream)
{
	/* TODO: downstream msm_pcm_close:233 ends the call via
	 * voc_end_voice_call at msm-pcm-voice-v2.c:253 on last close. */
	return 0;
}

/* Stub errno -EOPNOTSUPP (95, include/uapi/asm-generic/errno.h:78):
 * prepare must not fake a session start. Downstream
 * msm_pcm_prepare:259 calls voc_start_voice_call at :276 once both
 * directions are prepared (alsa_ds/prepare_start); that call is
 * gated here first on q6voice_gate_cvp_create_topo and
 * q6voice_gate_cal_shared_mem above. */
static int q6voice_pcm_prepare(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	dev_info(component->dev,
		 "q6voice pcm prepare stub (-EOPNOTSUPP)\n");
	return -EOPNOTSUPP;
}

/* Downstream trigger START/STOP are explicitly not handled
 * (msm-pcm-voice-v2.c:308: prepare/close drive the session,
 * alsa_ds/trigger_unhandled). This stub returns -EOPNOTSUPP for
 * every command until the session legs land. */
static int q6voice_pcm_trigger(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream, int cmd)
{
	dev_info(component->dev,
		 "q6voice pcm trigger cmd %d stub (-EOPNOTSUPP)\n", cmd);
	return -EOPNOTSUPP;
}

/* No frame counter exists downstream (Phase-C falsifier F4 is
 * pr_debug-only, UNKNOWN at info level); stub reports frame 0. */
static snd_pcm_uframes_t q6voice_pcm_pointer(
	struct snd_soc_component *component,
	struct snd_pcm_substream *substream)
{
	return 0;
}

static const struct snd_soc_component_driver q6voice_fe_component = {
	.name		= "q6voice-fe",
	.open		= q6voice_pcm_open,
	.hw_params	= q6voice_pcm_hw_params,
	.close		= q6voice_pcm_close,
	.prepare	= q6voice_pcm_prepare,
	.trigger	= q6voice_pcm_trigger,
	.pointer	= q6voice_pcm_pointer,
};

/* One FE DAI, both directions mono 8k/16k. Stream names are a
 * placeholder shape only (cf. downstream VoiceMMode1 precedents):
 * the exact /proc/asound id stays UNKNOWN until the machine link
 * chooses a stream_name (Phase-C falsifier/f3_pcm_listed). */
static struct snd_soc_dai_driver q6voice_fe_dai = {
	.name = "Voice",
	.playback = {
		.stream_name = "Voice Playback",
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
		.channels_min = 1,
		.channels_max = 1,
		.rate_min = 8000,
		.rate_max = 16000,
	},
	.capture = {
		.stream_name = "Voice Capture",
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
		.channels_min = 1,
		.channels_max = 1,
		.rate_min = 8000,
		.rate_max = 16000,
	},
};

static int q6voice_probe(struct apr_device *adev)
{
	struct q6voice *voice;
	int ret;

	voice = devm_kzalloc(&adev->dev, sizeof(*voice), GFP_KERNEL);
	if (!voice)
		return -ENOMEM;

	voice->adev = adev;
	dev_set_drvdata(&adev->dev, voice);
	dev_info(&adev->dev, "q6voice svc %u bound (register-only, no audio)\n",
		 adev->svc_id);

	/* Register /dev/msm_audio_cal once, on the MVM bind only.
	 * ponytail: svc-9-owned node; move to a real singleton when
	 * Phase-A-full splits per-service state. */
	if (adev->svc_id == APR_SVC_ADSP_MVM) {
		voice->miscdev.minor = MISC_DYNAMIC_MINOR;
		voice->miscdev.name = "msm_audio_cal";
		voice->miscdev.fops = &q6voice_cal_fops;
		voice->miscdev.parent = &adev->dev;
		ret = misc_register(&voice->miscdev);
		if (ret)
			return ret;
		voice->cal_registered = true;
		dev_info(&adev->dev,
			 "msm_audio_cal registered (/dev/msm_audio_cal, ioctl stub)\n");

		/* Register the Phase-C PCM component once, on the MVM
		 * bind (same svc-9-owned pattern as the misc node).
		 * ponytail: no machine dai-link references it yet, so
		 * this creates no card and no /proc/asound entry;
		 * registration rides the sm8250 machine port. */
		ret = devm_snd_soc_register_component(&adev->dev,
						      &q6voice_fe_component,
						      &q6voice_fe_dai, 1);
		if (ret)
			return ret;
		dev_info(&adev->dev,
			 "q6voice pcm component registered (stub, no machine link)\n");
	}
	return 0;
}

static void q6voice_remove(struct apr_device *adev)
{
	struct q6voice *voice = dev_get_drvdata(&adev->dev);

	if (voice && voice->cal_registered)
		misc_deregister(&voice->miscdev);
	dev_info(&adev->dev, "q6voice svc %u unbound\n", adev->svc_id);
}

#ifdef CONFIG_OF
static const struct of_device_id q6voice_device_id[] = {
	{ .compatible = "qcom,q6voice-mvm" },
	{ .compatible = "qcom,q6voice-cvs" },
	{ .compatible = "qcom,q6voice-cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6voice_device_id);
#endif

static struct apr_driver qcom_q6voice_driver = {
	.probe = q6voice_probe,
	.remove = q6voice_remove,
	.callback = q6voice_callback,
	.driver = {
		.name = "qcom-q6voice",
		.of_match_table = of_match_ptr(q6voice_device_id),
	},
};

module_apr_driver(qcom_q6voice_driver);
MODULE_DESCRIPTION("Q6 voice APR client (Phase-A register-only stub)");
MODULE_LICENSE("GPL v2");
