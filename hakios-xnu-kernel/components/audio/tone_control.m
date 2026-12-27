/* Standalone USB diagnostic ONLY. No arguments = no playback. Use the packed
 * short, amplitude-limited fixtures, never a caller-supplied URL. AVPlayer
 * gets AAC and WAV; AVAudioPlayer gets the same AAC; SystemSound gets that
 * same WAV. --aac-only runs just the missing first control. Do not run
 * alongside the Settings preview test. */
#import <AVFoundation/AVFoundation.h>
#import <AVFAudio/AVFAudio.h>
#import <AudioToolbox/AudioToolbox.h>
#include <notify.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

static uint64_t
now_ms(void)
{
	return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000000;
}
#define REPORT(fmt, ...) printf("tone-ab: ms=%llu " fmt "\n", (unsigned long long)now_ms(), ##__VA_ARGS__)

static const char *
domain_name(NSString *domain)
{
	if ([domain isEqualToString:NSOSStatusErrorDomain]) return "osstatus";
	if ([domain isEqualToString:AVFoundationErrorDomain]) return "avfoundation";
	if ([domain isEqualToString:@"CoreMediaErrorDomain"]) return "coremedia";
	if ([domain isEqualToString:@"AVAudioSessionErrorDomain"]) return "session";
	if ([domain isEqualToString:NSPOSIXErrorDomain]) return "posix";
	return "other";
}

static void
report_error(const char *stage, NSError *e)
{
	for (int i = 0; i < 3 && [e isKindOfClass:NSError.class]; i++) {
		REPORT("stage=%s depth=%d domain=%s code=%ld", stage, i, domain_name(e.domain), (long)e.code);
		e = e.userInfo[NSUnderlyingErrorKey];
	}
}

static int ringer_token;
static const char *
speaker_gate(void)
{
	AVAudioSession *s = AVAudioSession.sharedInstance;
	if (!s) return "session";
	NSArray<AVAudioSessionPortDescription *> *out = s.currentRoute.outputs;
	uint64_t state = 0;
	if (notify_get_state(ringer_token, &state) != 0) return "notify";
	if (state != 1) return "ringer";
	if (out.count != 1) return "outputs";
	if (![out.firstObject.portType isEqualToString:AVAudioSessionPortBuiltInSpeaker]) return "route";
	float volume = s.outputVolume;
	if (!(volume > 0 && volume <= 0.65f)) return "volume";
	if (s.otherAudioPlaying) return "busy";
	return NULL;
}

/* Even a query can consume the entire slot. Check time afterwards and
 * never reuse a positive result from warm-up. */
static bool
speaker_ready(const char *phase, uint64_t deadline)
{
	uint64_t before = now_ms();
	const char *blocked = speaker_gate();
	uint64_t after = now_ms();
	if (!blocked && after < deadline) return true;
	REPORT("stage=blocked phase=%s reason=%s late=%d check_ms=%llu", phase,
	    blocked ?: "deadline", (int)(after >= deadline), (unsigned long long)(after - before));
	return false;
}

static void
pump(void)
{
	CFRunLoopRunInMode(kCFRunLoopDefaultMode, 0.05, false);
}

static void
media_trial(NSURL *url, uint64_t end)
{
	AVPlayerItem *item = [AVPlayerItem playerItemWithURL:url];
	AVPlayer *player = [AVPlayer playerWithPlayerItem:item];
	if (!item || !player) { REPORT("stage=media-create unavailable"); return; }
	player.allowsExternalPlayback = NO;
	player.volume = 0.5f;
	__block BOOL finished = NO;
	NSNotificationCenter *nc = NSNotificationCenter.defaultCenter;
	id failed = [nc addObserverForName:AVPlayerItemFailedToPlayToEndTimeNotification object:item
	    queue:NSOperationQueue.mainQueue usingBlock:^(NSNotification *n) {
		REPORT("stage=media-failed");
		report_error("media-notify", n.userInfo[AVPlayerItemFailedToPlayToEndTimeErrorKey]);
		finished = YES;
	}];
	id completed = [nc addObserverForName:AVPlayerItemDidPlayToEndTimeNotification object:item
	    queue:NSOperationQueue.mainQueue usingBlock:^(NSNotification *n) {
		(void)n;
		REPORT("stage=media-ended");
		finished = YES;
	}];
	if (speaker_ready("media", end)) {
		REPORT("stage=media-play");
		[player play];
		NSInteger last = -1;
		unsigned max_ms = 0;
		while (!finished && now_ms() < end) {
			pump();
			NSInteger control = player.timeControlStatus, status = item.status;
			NSInteger key = 16 * player.status + 4 * status + control;
			if (last != key) {
				REPORT("stage=media-state player=%ld item=%ld control=%ld", (long)player.status, (long)status, (long)control);
				last = key;
			}
			double pos = CMTimeGetSeconds(player.currentTime);
			if (pos > 0 && pos < 2 && (unsigned)(pos * 1000) > max_ms) max_ms = (unsigned)(pos * 1000);
			if (status == AVPlayerItemStatusFailed || player.status == AVPlayerStatusFailed || finished ||
			    !speaker_ready("media-running", end)) break;
		}
		REPORT("stage=media-result finished=%d progress_ms=%u", (int)finished, max_ms);
	} else REPORT("stage=media-skip");
	[player pause];
	report_error("media-player",player.error);
	report_error("media-item",item.error);
	AVPlayerItemErrorLogEvent *event = item.errorLog.events.lastObject;
	if (event) REPORT("stage=media-log domain=%s code=%ld", domain_name(event.errorDomain), (long)event.errorStatusCode);
	[nc removeObserver:failed];
	[nc removeObserver:completed];
	[player replaceCurrentItemWithPlayerItem:nil];
}

static void
local_trial(NSURL *url, uint64_t end)
{
	NSError *error = nil;
	AVAudioPlayer *player = [[AVAudioPlayer alloc] initWithContentsOfURL:url error:&error];
	report_error("local-create",error);
	if (!player || !(player.duration > 0 && player.duration < 1)) { REPORT("stage=local-invalid"); return; }
	player.volume = 0.5f;
	BOOL ready = [player prepareToPlay];
	BOOL started = ready && speaker_ready("local", end) && [player play];
	REPORT("stage=local-play prepared=%d started=%d", (int)ready, (int)started);
	unsigned max_ms = 0;
	while (started && now_ms() < end && player.isPlaying && speaker_ready("local-running", end)) {
		pump();
		double pos = player.currentTime;
		if (pos > 0 && pos < 2 && (unsigned)(pos * 1000) > max_ms) max_ms = (unsigned)(pos * 1000);
	}
	[player stop];
	REPORT("stage=local-result progress_ms=%u", max_ms);
}

static void
system_trial(NSURL *url, uint64_t end)
{
	SystemSoundID sid = 0;
	OSStatus status = AudioServicesCreateSystemSoundID((__bridge CFURLRef)url, &sid);
	REPORT("stage=system-create code=%d", (int)status);
	if (status != noErr) return;
	if (speaker_ready("system", end)) {
		__block BOOL callback = NO;
		REPORT("stage=system-play");
		AudioServicesPlaySystemSoundWithCompletion(sid, ^{
			dispatch_async(dispatch_get_main_queue(), ^{ callback = YES; });
		});
		while (!callback && now_ms() < end) pump();
		REPORT("stage=system-result callback=%d", (int)callback);
	} else REPORT("stage=system-skip");
	AudioServicesDisposeSystemSoundID(sid);
}

int
main(int argc, char **argv)
{
	if (argc != 2) return 2;
	bool single = strcmp(argv[1], "--aac-only") == 0;
	if (!single && strcmp(argv[1], "--short-controls") != 0) return 2;
	setvbuf(stdout,NULL,_IOLBF,0);
	alarm(single ? 36 : 50);
	uint64_t start = now_ms();
	@autoreleasepool {
		if (notify_register_check("com.apple.springboard.ringerstate", &ringer_token)) {
			REPORT("stage=register-failed");
			return 1;
		}
		while (now_ms() < start + 24000) pump();
		uint64_t warm = now_ms();
		const char *reason = speaker_gate();
		REPORT("stage=warm reason=%s check_ms=%llu", reason ?: "ready", (unsigned long long)(now_ms() - warm));
		/* Wait for the boot chime and HAL idle, then leave a full idle window
		 * between stages. Never catch up by playing two trials back to back. */
		for (unsigned i = 0; i < (single ? 1u : 4u); i++) {
			uint64_t at = start + 30000 + 5000 * i;
			while (now_ms() < at) pump();
			@autoreleasepool {
				if (!speaker_ready("admission", at + 501)) {
					REPORT("stage=skip index=%u delay_ms=%llu", i, (unsigned long long)(now_ms() - at));
					continue;
				}
				NSURL *aac = [NSURL fileURLWithPath:@"/hakios/etc/tone-control.m4r"];
				NSURL *wav = [NSURL fileURLWithPath:@"/hakios/etc/tone-control.wav"];
				REPORT("stage=begin index=%u",i);
				if (i == 0) media_trial(aac, at + 2400);
				if (i == 1) media_trial(wav, at + 2400);
				if (i == 2) local_trial(aac, at + 2400);
				if (i == 3) system_trial(wav, at + 2400);
			}
		}
		notify_cancel(ringer_token);
		REPORT("stage=done");
	}
	return 0;
}
