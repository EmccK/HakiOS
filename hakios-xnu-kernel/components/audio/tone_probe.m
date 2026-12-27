/* Passive control for a short USB diagnostic run. Never start playback or change
 * the session/category, route, volume or ringer. Run separately from Settings:
 * the probe's file accesses are not evidence of a preview by the user. */
#import <AVFAudio/AVFAudio.h>
#import <Foundation/Foundation.h>
#include <AudioToolbox/AudioToolbox.h>
#include <notify.h>
#include <stdio.h>
#include <unistd.h>

/* Decode at most two seconds of a bundled sample, without sending it to HAL. */
static void
probe_file(NSString *name, unsigned index)
{
	NSURL *url = [NSURL fileURLWithPath:[@"/Library/Ringtones" stringByAppendingPathComponent:name]];
	ExtAudioFileRef file = NULL;
	OSStatus status = ExtAudioFileOpenURL((__bridge CFURLRef)url, &file);
	printf("tone-probe: control=%u open=%d\n", index, (int)status);
	if (status || !file) {
		return;
	}
	AudioStreamBasicDescription fmt = {
		.mFormatID = kAudioFormatLinearPCM, .mFormatFlags = kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked,
		.mBitsPerChannel = 16, .mSampleRate = 44100, .mChannelsPerFrame = 2, .mFramesPerPacket = 1,
		.mBytesPerFrame = 4, .mBytesPerPacket = 4,
	};
	status = ExtAudioFileSetProperty(file, kExtAudioFileProperty_ClientDataFormat, sizeof(fmt), &fmt);
	int16_t samples[1024 * 2];
	unsigned peak = 0;
	UInt32 total = 0;
	while (!status && total < 88200) {
		UInt32 frames = MIN(1024u, 88200u - total);
		AudioBufferList buffers = { .mNumberBuffers = 1, .mBuffers = {{2, frames * 4, samples}} };
		status = ExtAudioFileRead(file, &frames, &buffers);
		if (status || !frames) {
			break;
		}
		if (frames > 1024 || buffers.mBuffers[0].mDataByteSize < frames * 4) {
			status = kAudio_ParamError;
			break;
		}
		for (UInt32 i = 0; i < frames * 2; i++) {
			unsigned amplitude = (unsigned)abs(samples[i]);
			if (amplitude > peak) peak = amplitude;
		}
		total += frames;
	}
	ExtAudioFileDispose(file);
	printf("tone-probe: control=%u decode=%d frames=%u peak=%u\n", index, (int)status, (unsigned)total, peak);
}

int
main(void)
{
	setvbuf(stdout, NULL, _IOLBF, 0);
	int token = -1;
	uint32_t registration = notify_register_check("com.apple.springboard.ringerstate", &token);
	printf("tone-probe: passive observer registration=%u\n", (unsigned)registration);
	/* Limit the lifetime even if an audio service does not answer. */
	alarm(78);
	sleep(20);
	for (unsigned tick = 0; tick < 25; tick++) {
		@autoreleasepool {
			uint64_t state = 0;
			uint32_t error = registration ? registration : notify_get_state(token, &state);
			if (tick == 0) {
				printf("tone-probe: control begin (no playback)\n");
				probe_file(@"Arpeggio-EncoreInfinitum.m4r", 1);
				probe_file(@"Chalet-EncoreInfinitum.m4r", 2);
				printf("tone-probe: control end\n");
			}
			AVAudioSession *session = AVAudioSession.sharedInstance;
			NSArray<AVAudioSessionPortDescription *> *outputs = session.currentRoute.outputs;
			BOOL speaker = NO;
			for (AVAudioSessionPortDescription *port in outputs) {
				if ([port.portType isEqualToString:AVAudioSessionPortBuiltInSpeaker]) speaker = YES;
			}
			/* No device names or UIDs. The session here is the probe's, not Settings'. */
			printf("tone-probe: tick=%u notify=%u ringer=%lld own_outputs=%lu speaker=%d own_volume=%.3f\n",
			    tick, (unsigned)error, error ? -1LL : (long long)state,
			    (unsigned long)outputs.count, (int)speaker, session.outputVolume);
		}
		sleep(2);
	}
	if (!registration) notify_cancel(token);
	return 0;
}
