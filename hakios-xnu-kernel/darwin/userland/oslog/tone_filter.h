/* --tone-preview: turn a matching audio event into fixed labels and strictly
 * delimited numeric audio errors only. Never
 * print the composed message, route/device names, file paths or identifiers.
 * Labels are keyword evidence, not proof that an operation succeeded. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <strings.h>

static const char *const tone_clients[] = {
	"Preferences", "SpringBoard", "audiomxd", "mediaplaybackd", "mediaparserd", "tone_probe"
};
#define TONE_CLIENTS (sizeof(tone_clients) / sizeof(tone_clients[0]))

static int
tone_client(const char *process)
{
	for (unsigned i = 0; process && i < TONE_CLIENTS; i++) {
		if (strcmp(process, tone_clients[i]) == 0) return (int)i;
	}
	return -1;
}

struct tone_label {
	const char *topic, *hint;
	bool priority;
};

static bool
tone_label_event(const char *context, const char *msg, unsigned type, struct tone_label *out)
{
	if (!context || !msg) return false;
#define HAS(t) (strcasestr(msg, (t)) != NULL)
#define TOPIC(t) (HAS(t) || strcasestr(context, (t)) != NULL)
	const char *topic = NULL;
	if (TOPIC("ringtone") || TOPIC("tonelibrary") || TOPIC("toneplayer") || TOPIC("tonepicker") ||
	    TOPIC("tonekit") || TOPIC("tltone") || TOPIC(".m4r")) topic = "tone";
	else if (TOPIC("systemsound") || TOPIC("system sound") || TOPIC("audioservices")) topic = "system-sound";
	else if (TOPIC("ringer") || TOPIC("ringerswitch")) topic = "ringer";
	else if (TOPIC("audiosession") || TOPIC("audio session") || TOPIC("avsystemcontroller") ||
	    TOPIC("figsession") || TOPIC("mxsession")) topic = "session";
	else if (TOPIC("audioqueue") || TOPIC("audio queue") || TOPIC("audiorenderer") ||
	    TOPIC("audiooutput") || TOPIC("audio output") || TOPIC("audiounit")) topic = "render";
	else if (TOPIC("avplayer") || TOPIC("figplayer") || TOPIC("figplayback") || TOPIC("avfaudio")) topic = "player";
	else if (TOPIC("audio") && (TOPIC("route") || TOPIC("speaker") || TOPIC("porttype"))) topic = "route";
	else if (TOPIC("audio") && (TOPIC("codec") || TOPIC("decode") || TOPIC("converter"))) topic = "decode";
	else if (TOPIC("audio") && (type == 0x10 || type == 0x11)) topic = "audio";
	if (!topic) return false;

	const char *hint = NULL;
	bool priority = true;
	if (HAS("denied") || HAS("not permitted") || HAS("not allowed") || HAS("reject")) hint = "deny";
	else if (HAS("cannot activate") || HAS("failed to activate") || HAS("activation failed")) hint = "activation-failure";
	else if (HAS("no route") || HAS("no output") || HAS("null_device")) hint = "missing-output";
	else if (HAS("failed") || HAS("unable to") || HAS("timed out")) hint = "failure";
	else if (type == 0x10 || type == 0x11) hint = "error-level";
	else if (HAS("cancel")) hint = "cancel";
	else if (HAS("interrupt")) hint = "interruption";
	else if (HAS("suppress")) hint = "suppression";
	else {
		priority = false;
		if (HAS("deactivat") || HAS("setactive:0") || HAS("setactive:false")) hint = "deactivate";
		else if (HAS("activat") || HAS("setactive")) hint = "activate";
		else if (HAS("muted") || HAS("mute") || HAS("silent")) hint = "mute-state";
		else if (HAS("speaker")) hint = "speaker";
		else if (HAS("route")) hint = "route";
		else if (HAS("stop") || HAS("pause")) hint = "stop";
		else if (HAS("preroll") || HAS("preload") || HAS("prepare")) hint = "prepare";
		else if (HAS("start") || HAS("playtone") || HAS("playsystemsound") || HAS("playback requested")) hint = "start";
		else if (HAS("category")) hint = "category";
		else if (!strcmp(topic, "tone") || !strcmp(topic, "system-sound")) hint = "mention";
	}
#undef TOPIC
#undef HAS
	if (!hint) return false;
	*out = (struct tone_label){ topic, hint, priority };
	return true;
}

/* Only OSStatus and explicit NSError domain/code pairs. Do not interpret
 * arbitrary numbers (such as timestamps, PIDs or device IDs) as errors. */
struct tone_error {
	const char *domain;
	int32_t code;
};

static bool
tone_number(const char *p, int32_t *code)
{
	while (*p == ' ' || *p == '\t') p++;
	bool neg = *p == '-';
	if (neg) p++;
	unsigned base = 10;
	if (!neg && p[0] == '0' && (p[1] == 'x' || p[1] == 'X')) {
		base = 16;
		p += 2;
	}
	uint64_t value = 0;
	const char *first = p;
	for (;; p++) {
		unsigned digit;
		if (*p >= '0' && *p <= '9') digit = *p - '0';
		else if (base == 16 && *p >= 'a' && *p <= 'f') digit = *p - 'a' + 10;
		else if (base == 16 && *p >= 'A' && *p <= 'F') digit = *p - 'A' + 10;
		else break;
		value = value * base + digit;
		if (value > UINT32_MAX || p - first >= (base == 16 ? 8 : 10)) return false;
	}
	if (!value || (neg && value > 2147483648ULL) || (*p && !strchr(" \t\r\n,;)}]", *p))) return false;
	int64_t signed_value = (int64_t)value;
	if (neg) signed_value = -signed_value;
	else if (value > INT32_MAX) signed_value -= 4294967296LL;
	*code = (int32_t)signed_value;
	return true;
}

static bool
tone_error_code(const char *msg, struct tone_error *out)
{
	static const struct { const char *key, *domain; } fields[] = {
		{ "Domain=NSOSStatusErrorDomain Code=", "osstatus" },
		{ "Domain=AVFoundationErrorDomain Code=", "avfoundation" },
		{ "Domain=AVFAudioErrorDomain Code=", "avfaudio" },
		{ "Domain=AVAudioSessionErrorDomain Code=", "session" },
		{ "Domain=CoreMediaErrorDomain Code=", "coremedia" },
		{ "OSStatus=", "osstatus" }, { "OSStatus:", "osstatus" }, { "OSStatus ", "osstatus" }
	};
	for (unsigned i = 0; i < sizeof(fields) / sizeof(fields[0]); i++) {
		const char *p = msg;
		while ((p = strcasestr(p, fields[i].key)) != NULL) {
			bool boundary = p == msg || strchr(" \t\r\n:({[;,=", p[-1]);
			p += strlen(fields[i].key);
			int32_t code;
			if (boundary && tone_number(p, &code)) {
				*out = (struct tone_error){ fields[i].domain, code };
				return true;
			}
		}
	}
	return false;
}

/* MediaToolbox reports some failures with a bare integer, not an NSError.
 * Do NOT add generic "err=" or "error" to tone_error_code: even in a media
 * process those fields can belong to unrelated subsystems. Only parse the
 * immediate argument of a recognized diagnostic. "media-log" denotes the
 * source of the number, not an assumed OSStatus/NSError domain. */
static bool
tone_media_event(const char *msg, struct tone_label *label, struct tone_error *error)
{
	static const struct {
		const char *prefix, *text, *hint;
		bool has_code;
	} patterns[] = {
		{ NULL, "failed to fetch speech transcriber best audio format", "caption-format", false },
		{ NULL, "transcriber fetch audio format failed", "caption-format", false },
		{ NULL, "failed to create AudioSession clock (err = ", "clock-fallback", true },
		{ NULL, "FigAudioQueueTimingShimGetCurrentTime failed, err = ", "clock-read", true },
		{ NULL, "FigAudioQueueTimingShimWaitForStartUp returned error ", "clock-start", true },
		{ NULL, "error decoding audio data, err = ", "decode-data", true },
		{ NULL, "audio queue failed to start with error ", "queue-start", true },
		{ NULL, "restart of active audio queue failed (err = ", "queue-restart", true },
		{ NULL, "createAlertQueue: AudioQueueNewOutput err ", "alert-create", true },
		{ NULL, "startAlertQueue: AudioQueueStart err ", "alert-start", true },
		{ NULL, "failed to create audio to PCM render pipeline with err=", "pipeline-create", true },
		{ NULL, "itemfig_rebuildRenderPipelinesAndBoss() failed with err=", "pipeline-rebuild", true },
		{ "RenderPipeline", "failed to start with error ", "pipeline-start", true },
		{ "RenderPipeline", "failed to start with unknown error", "pipeline-start", false },
		{ NULL, "failed to set preferred audio hardware format to ", "hardware-format", false },
		{ NULL, "failed to set session preferred sample rate to ", "sample-rate", false },
		{ NULL, "FigPlaybackBossStartPreroll() failed with err=", "preroll", true },
		{ NULL, "failed to enter playback state (err=", "enter-playback", true },
		{ NULL, "posting FailedToBecomeReadyForPlayback due to error ", "not-ready", true },
		{ NULL, "FailedToPlayToEnd (deferred)", "end-error", false },
		{ NULL, "Failed to play to end due to render pipeline error", "end-error", false },
	};
	if (!msg || !(strcasestr(msg, "fail") || strcasestr(msg, "error") || strcasestr(msg, "AlertQueue:"))) return false;
	for (unsigned i = 0; i < sizeof(patterns) / sizeof(patterns[0]); i++) {
		const char *prefix = patterns[i].prefix;
		const char *start = prefix ? strcasestr(msg, prefix) : msg;
		if (!start) continue;
		const char *match = strcasestr(start, patterns[i].text);
		if (!match) continue;
		const char *arg = match + strlen(patterns[i].text);
		const char *hint = patterns[i].hint;
		bool coded = patterns[i].has_code;
		if (!strcmp(hint, "clock-fallback") && !strcasestr(arg, "falling back to HAL clock")) {
			hint = "clock-create";
		}
		if (!strcmp(hint, "hardware-format") || !strcmp(hint, "sample-rate")) {
			/* Ignore the actual format and rate; only the final status matters. */
			const char *key = !strcmp(hint, "hardware-format") ? " (err = " : " -- err ";
			arg = strcasestr(arg, key);
			if (arg) {
				arg += strlen(key);
				coded = true;
			}
		}
		*label = (struct tone_label){ "media", hint, true };
		*error = (struct tone_error){0};
		if (coded && tone_number(arg, &error->code)) error->domain = "media-log";
		return true;
	}
	return false;
}

static bool
tone_classify(const char *context, const char *msg, unsigned type, struct tone_label *label, struct tone_error *error)
{
	*error = (struct tone_error){0};
	if (!context || !msg) return false;
	/* Specific failures win over broad topic matches such as "audio". */
	if (!tone_media_event(msg, label, error) && !tone_label_event(context, msg, type, label)) return false;
	if (!error->domain && label->priority) (void)tone_error_code(msg, error);
	return true;
}

/* Prevent a burst of interruption mentions from consuming the error budget. */
enum tone_lane { TONE_NORMAL, TONE_PRIORITY, TONE_CODE, TONE_LANES };
struct tone_budget {
	uint64_t second;
	unsigned used[TONE_CLIENTS][TONE_LANES];
	unsigned matched, printed;
};

static bool
tone_allow(struct tone_budget *budget, uint64_t second, unsigned client, unsigned lane)
{
	if (client >= TONE_CLIENTS || lane >= TONE_LANES) return false;
	if (second > budget->second) {
		budget->second = second;
		memset(budget->used, 0, sizeof(budget->used));
	}
	budget->matched++;
	if (budget->used[client][lane] >= 2) return false;
	budget->used[client][lane]++;
	budget->printed++;
	return true;
}
