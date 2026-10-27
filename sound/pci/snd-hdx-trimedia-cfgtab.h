/* SPDX-License-Identifier: GPL-2.0 */
/*
 * GENERADO por tools/tm1700-config/gen_alsa_ctls.py desde
 * tools/tm1700-config/tm_control_map.json (doc 33f): no editar a mano.
 *
 * Los controles ALSA de los ítems de configuración del firmware del
 * TriMedia; cada uno escribe "config <ítem> 0 <valor>" por remmsg.
 */
#ifndef SND_HDX_TRIMEDIA_CFGTAB_H
#define SND_HDX_TRIMEDIA_CFGTAB_H

static const DECLARE_TLV_DB_SCALE(hdx_tm_cfg_tlv0, -2000, 100, 0);
static const char *const hdx_tm_cfg_opt1[] = { "+6", "+4", "+2", "0", "-2", "-4", "-6", NULL };
static const char *const hdx_tm_cfg_opt21[] = { "LINE_INPUT", "Microphone", NULL };
static const char *const hdx_tm_cfg_lbl21[] = { "Line", "Microphone", NULL };
static const char *const hdx_tm_cfg_opt23[] = { "Variable", "Fixed", NULL };
static const char *const hdx_tm_cfg_lbl23[] = { "Variable", "Fixed", NULL };
static const char *const hdx_tm_cfg_opt25[] = { "Left_Plus_Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_lbl25[] = { "Left+Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_opt26[] = { "Left_Plus_Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_lbl26[] = { "Left+Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_opt27[] = { "Left_Plus_Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_lbl27[] = { "Left+Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_opt28[] = { "Left_Plus_Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_lbl28[] = { "Left+Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_opt29[] = { "Left_Plus_Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_lbl29[] = { "Left+Right", "Left", "Right", NULL };
static const char *const hdx_tm_cfg_opt30[] = { "Left", "Right", NULL };
static const char *const hdx_tm_cfg_lbl30[] = { "Left", "Right", NULL };
static const char *const hdx_tm_cfg_opt33[] = { "Wide", "Long", NULL };
static const char *const hdx_tm_cfg_lbl33[] = { "Wide", "Long", NULL };
static const char *const hdx_tm_cfg_opt35[] = { "+6", "+4", "+2", "0", "-2", "-4", "-6", NULL };
static const char *const hdx_tm_cfg_opt36[] = { "Auto", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", NULL };
static const char *const hdx_tm_cfg_lbl36[] = { "Auto", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", NULL };

static const struct hdx_tm_cfg_ctl hdx_tm_cfg_ctls[] = {
	{	/* VERIFICADO (cadenas a0 0x286cc4/0x286cd7/0x2886c2) */
		.name = "Transmit Capture Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "audiotransmitlevel" },
		.min = -20, .max = 30,
		.tlv = hdx_tm_cfg_tlv0,
		.def = "0",
	},
	{	/* VERIFICADO */
		.name = "Tone Control - Bass",
		.index = 0,
		.kind = HDX_TM_CFG_ENUMINT,
		.cfg = { "bass" },
		.min = -6, .max = 6,
		.step = 2,
		.options = hdx_tm_cfg_opt1,
		.def = "0",
	},
	{	/* VERIFICADO (nombre); efecto INFERIDO */
		.name = "Far End Keyboard NR Bypass Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "bypassfarendkeyboardnoisereduce" },
		.def = "False",
	},
	{	/* VERIFICADO */
		.name = "AEC Echo Reduction",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "echorid" },
		.min = 1, .max = 16,
		.def = "2",
	},
	{	/* VERIFICADO */
		.name = "AEC Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enableaec" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "AGC Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enableagc" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Built-in Mic Capture Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablebuiltinmic" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Echo Suppression Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enableechosuppression" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Hawkeye Mic Capture Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablehawkeyemics" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Mic Phantom Power Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablemicrophonepower" },
		.def = "False",
	},
	{	/* VERIFICADO */
		.name = "Noise Fill Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablenoisefill" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Noise Suppression Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablenoisesuppression" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Polycom Mic Capture Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablepolycommics" },
		.def = "True",
	},
	{	/* VERIFICADO (cadenas 0x28c8a0..; 'ERROR (MicConfigAutoRotatio */
		.name = "Mic Stereo Auto Rotation Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablestereoautorotation0" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Mic Stereo Auto Rotation Switch",
		.index = 1,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablestereoautorotation1" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Mic Stereo Auto Rotation Switch",
		.index = 2,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablestereoautorotation2" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Mic Stereo Auto Rotation Switch",
		.index = 3,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablestereoautorotation3" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Mic Stereo Auto Rotation Switch",
		.index = 4,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enablestereoautorotation4" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Tap Suppression Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "enabletapsuppression" },
		.def = "True",
	},
	{	/* VERIFICADO */
		.name = "Line In AEC Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "lineinechocanceller" },
		.def = "False",
	},
	{	/* VERIFICADO */
		.name = "Line Capture Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "lineinlevel" },
		.min = 0, .max = 10,
		.def = "5",
	},
	{	/* VERIFICADO */
		.name = "Line In Type",
		.index = 0,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "lineintype" },
		.options = hdx_tm_cfg_opt21,
		.labels = hdx_tm_cfg_lbl21,
		.def = "LINE_INPUT",
	},
	{	/* VERIFICADO */
		.name = "Line Out Playback Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "lineoutlevel" },
		.min = 0, .max = 10,
		.def = "5",
	},
	{	/* VERIFICADO (cadenas); efecto INFERIDO */
		.name = "Line Out Mode",
		.index = 0,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "lineoutmode" },
		.options = hdx_tm_cfg_opt23,
		.labels = hdx_tm_cfg_lbl23,
		.def = "Variable",
	},
	{	/* VERIFICADO */
		.name = "Media Capture Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "mediainlevel" },
		.min = 0, .max = 10,
		.def = "5",
	},
	{	/* VERIFICADO */
		.name = "Mic Mode",
		.index = 0,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "micmode0" },
		.options = hdx_tm_cfg_opt25,
		.labels = hdx_tm_cfg_lbl25,
		.def = "Left_Plus_Right",
	},
	{	/* VERIFICADO */
		.name = "Mic Mode",
		.index = 1,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "micmode1" },
		.options = hdx_tm_cfg_opt26,
		.labels = hdx_tm_cfg_lbl26,
		.def = "Left_Plus_Right",
	},
	{	/* VERIFICADO */
		.name = "Mic Mode",
		.index = 2,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "micmode2" },
		.options = hdx_tm_cfg_opt27,
		.labels = hdx_tm_cfg_lbl27,
		.def = "Left_Plus_Right",
	},
	{	/* VERIFICADO */
		.name = "Mic Mode",
		.index = 3,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "micmode3" },
		.options = hdx_tm_cfg_opt28,
		.labels = hdx_tm_cfg_lbl28,
		.def = "Left_Plus_Right",
	},
	{	/* VERIFICADO */
		.name = "Mic Mode",
		.index = 4,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "micmode4" },
		.options = hdx_tm_cfg_opt29,
		.labels = hdx_tm_cfg_lbl29,
		.def = "Left_Plus_Right",
	},
	{	/* VERIFICADO (avc-audio/control-map.c:2790-2815) */
		.name = "Mic Swap",
		.index = 0,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "micswap" },
		.options = hdx_tm_cfg_opt30,
		.labels = hdx_tm_cfg_lbl30,
		.def = "Left",
	},
	{	/* VERIFICADO */
		.name = "PCM Playback Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "soundeffectsvolume" },
		.min = 0, .max = 10,
		.def = "3",
	},
	{	/* VERIFICADO (avc AudioModeCmd escribe stereoenable: control-m */
		.name = "Stereo Mode Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "stereoenable" },
		.def = "False",
	},
	{	/* VERIFICADO */
		.name = "Stereo Table Style",
		.index = 0,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "stereotablestyle" },
		.options = hdx_tm_cfg_opt33,
		.labels = hdx_tm_cfg_lbl33,
		.def = "Wide",
	},
	{	/* VERIFICADO */
		.name = "Telepresence Audio Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "telepresenceaudio" },
		.def = "False",
	},
	{	/* VERIFICADO */
		.name = "Tone Control - Treble",
		.index = 0,
		.kind = HDX_TM_CFG_ENUMINT,
		.cfg = { "treble" },
		.min = -6, .max = 6,
		.step = 2,
		.options = hdx_tm_cfg_opt35,
		.def = "0",
	},
	{	/* VERIFICADO */
		.name = "VCR Capture Level",
		.index = 0,
		.kind = HDX_TM_CFG_ENUM,
		.cfg = { "vcrdvdinlevel" },
		.options = hdx_tm_cfg_opt36,
		.labels = hdx_tm_cfg_lbl36,
		.def = "Auto",
	},
	{	/* VERIFICADO */
		.name = "VCR Out Playback Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "vcrdvdoutlevel" },
		.min = 0, .max = 10,
		.def = "5",
	},
	{	/* VERIFICADO */
		.name = "VCR Out Playback Switch",
		.index = 0,
		.kind = HDX_TM_CFG_BOOL,
		.cfg = { "vcrdvdouton" },
		.def = "True",
	},
	{	/* VERIFICADO (audio1.c:4693-4733; control-map.c:495-511) */
		.name = "Master Playback Volume",
		.index = 0,
		.kind = HDX_TM_CFG_INT,
		.cfg = { "speakervolumeraw0", "speakervolumeraw1" },
		.min = 0, .max = 50,
		.def = "25",
	},
};

#endif /* SND_HDX_TRIMEDIA_CFGTAB_H */
