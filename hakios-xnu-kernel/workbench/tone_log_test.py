#!/usr/bin/env python3
"""Exercise the tone event labels and per-second budgets; no live logging or phone."""
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

src = Path(__file__).resolve().parents[1] / 'darwin/userland/oslog'
common = shlex.split(os.getenv('CC', 'cc')) + ['-Wall', '-Wextra', '-Werror', '-O1', '-I', src,
                                            *shlex.split(os.environ.get('CFLAGS', ''))]
fixture = r'''
#define _GNU_SOURCE
#include <assert.h>
#include "tone_filter.h"
int main(void) {
    assert(tone_client(NULL) == -1 && tone_client("fakePreferences") == -1);
    int pref = tone_client("Preferences"), audio = tone_client("audiomxd");
    assert(pref >= 0 && audio >= 0 && pref != audio);
    struct tone_label e;
    assert(!tone_label_event("network", "failed to start", 0x10, &e));
    assert(!tone_label_event("audio", "status=0", 0, &e));
    assert(tone_label_event("AudioSession", "Cannot activate requested session", 0x10, &e));
    assert(e.priority && !strcmp(e.topic,"session") && !strcmp(e.hint,"activation-failure"));
    assert(tone_label_event("ToneLibrary", "request denied", 0, &e));
    assert(e.priority && !strcmp(e.topic,"tone") && !strcmp(e.hint,"deny"));
    assert(tone_label_event("AudioQueue", "cannot start: No Output", 0, &e));
    assert(e.priority && !strcmp(e.hint,"missing-output"));
    assert(tone_label_event("AudioSession", "DEACTIVATING", 0, &e));
    assert(!e.priority && !strcmp(e.hint,"deactivate"));
    assert(tone_label_event("AVPlayer", "prepare before start", 0, &e));
    assert(!strcmp(e.hint,"prepare"));
    assert(tone_label_event("AudioServices", "PlaySystemSound", 0, &e));
    assert(!strcmp(e.topic,"system-sound") && !strcmp(e.hint,"start"));
    assert(tone_label_event("AudioSession", "muted=false", 0, &e));
    assert(!strcmp(e.hint,"mute-state"));
    struct tone_error err;
    assert(tone_error_code("Error Domain=AVFoundationErrorDomain Code=-11800 (details)",&err));
    assert(err.code==-11800 && !strcmp(err.domain,"avfoundation"));
    assert(tone_error_code("Error Domain=NSOSStatusErrorDomain Code=561015905",&err));
    assert(err.code==561015905 && !strcmp(err.domain,"osstatus"));
    assert(tone_error_code("OSStatus=0xFFFFFFCE; foo",&err) && err.code==-50);
    assert(tone_error_code("OSStatus: -2147483648",&err) && err.code==INT32_MIN);
    assert(tone_error_code("OSStatus 4294967295",&err) && err.code==-1);
    assert(tone_error_code("OSStatus=0, OSStatus=-50",&err) && err.code==-50);
    const char *bad[] = {"Domain=Custom Code=9", "PID=123 Code=12", "file/OSStatus=501", "OSStatus=0x",
        "OSStatus=0", "OSStatus=0xffffffff0", "OSStatus=123.45", "OSStatus=-2147483649", "OSStatus=4294967296",
        "OSStatus=12abc", "OSStatus=12/file", "OSStatus=<private>", "OSStatus=0x1AZ", "MyOSStatus=99"};
    for (unsigned i=0; i<sizeof(bad)/sizeof(bad[0]);i++) assert(!tone_error_code(bad[i],&err));
    struct { const char *message, *hint; int code; } media[] = {
        {"FigFilePlayer: RenderPipeline (0x77) failed to start with error -11800 = '....'. Removing item.","pipeline-start",-11800},
        {"RenderPipeline (0x1234) failed to start with unknown error. Removing item.","pipeline-start",0},
        {"<<<< FAQ >>>> audio queue failed to start with error -66680 = '....'", "queue-start", -66680},
        {"FigAudioQueueTimingShimWaitForStartUp returned error -50 = '....'", "clock-start",-50},
        {"Error decoding audio data, err = -42 = '....'", "decode-data",-42},
        {"failed to create AudioSession clock (err = -9). Falling back to HAL clock.", "clock-fallback",-9},
        {"failed to create AudioSession clock (err = <private>).", "clock-create",0},
        {"Failed to create audio to PCM render pipeline with err=-13", "pipeline-create",-13},
        {"itemfig_rebuildRenderPipelinesAndBoss() failed with err=-17", "pipeline-rebuild",-17},
        {"FAILED to set preferred audio hardware format to 48000 (err = -8)","hardware-format",-8},
        {"FAILED to set session preferred sample rate to 44100.000 -- err -50", "sample-rate",-50},
        {"FAILED to set session preferred sample rate to 44100.000", "sample-rate",0},
        {"posting FailedToBecomeReadyForPlayback due to error -13", "not-ready",-13},
        {"mediaplaybackd failed to fetch speech transcriber best audio format err=42", "caption-format",0},
        {"createAlertQueue: AudioQueueNewOutput err -50", "alert-create",-50},
        {"startAlertQueue: AudioQueueStart err <private>", "alert-start",0},
    };
    for (unsigned i=0;i<sizeof(media)/sizeof(media[0]);i++) {
        assert(tone_classify("CoreMedia",media[i].message,0x10,&e,&err));
        assert(!strcmp(e.topic,"media") && !strcmp(e.hint,media[i].hint) && e.priority);
        assert(err.code==media[i].code);
        if (err.code) assert(!strcmp(err.domain,"media-log"));
        else assert(!err.domain);
    }
    assert(!tone_classify("network","request failed to start with error 12345",0x10,&e,&err));
    assert(tone_classify("Audio","failed to start with error 12345",0x10,&e,&err) && !err.domain);
    assert(tone_classify("Audio","failed, err=1234 session=5",0x10,&e,&err) && !err.domain);
    assert(tone_classify("Audio","failed, OSStatus=-50",0x10,&e,&err) && err.code==-50);
    assert(!tone_classify(NULL,NULL,0,&e,&err) && !err.domain);
    struct tone_budget b = {0};
    for (int i=0;i<10;i++) assert(tone_allow(&b,30,pref,TONE_NORMAL)==(i<2));
    for (int i=0;i<10;i++) assert(tone_allow(&b,30,pref,TONE_PRIORITY)==(i<2));
    for (int i=0;i<10;i++) assert(tone_allow(&b,30,pref,TONE_CODE)==(i<2));
    assert(!tone_allow(&b,30,pref,TONE_LANES));
    assert(!tone_allow(&b,29,pref,TONE_CODE));
    assert(tone_allow(&b,30,audio,TONE_NORMAL));
    assert(tone_allow(&b,31,pref,TONE_NORMAL));
    assert(!tone_allow(&b,31,TONE_CLIENTS,TONE_NORMAL));
    assert(b.matched==33 && b.printed==8);
}
'''
# Exercise the real Foundation filter and output function with fake records on macOS.
objc = r'''
#define main unused_oslog_main
#import "oslog.m"
#undef main
@interface Fake : NSObject <OSLogEventProxy>
@property(nonatomic,strong) NSString *process;
@property(nonatomic,strong) NSString *composedMessage;
@property(nonatomic,strong) NSString *subsystem;
@property(nonatomic,strong) NSString *category;
@property(nonatomic,strong) NSDate *date;
@property(nonatomic) unsigned char logType;
@property(nonatomic) int processIdentifier;
@end
@implementation Fake
@end
int main(void) {
    @autoreleasepool {
        tone_lock = [NSObject new];
        Fake *e = [Fake new];
        e.process = @"Unrelated";
        e.subsystem = @"ToneLibrary";
        e.category = @"unprinted-category";
        e.composedMessage = @"request denied for /private/var/unprinted-data.m4r Error Domain=NSOSStatusErrorDomain Code=-50";
        NSPredicate *p = tone_predicate();
        if ([p evaluateWithObject:e]) return 1;
        tone_event(e);
        e.process = @"Preferences";
        if (![p evaluateWithObject:e]) return 2;
        tone_event(e);
        e.process = @"mediaplaybackd";
        e.subsystem = @"CoreMedia";
        e.composedMessage = @"RenderPipeline (0xFA112233) failed to start with error -42 = 'hide'. Removing item.";
        tone_event(e);
        if (tone_seen != 2 || tone_budget.printed != 2) return 3;
    }
}
'''
with tempfile.TemporaryDirectory() as d:
    exe = Path(d)/'test'
    subprocess.run(common + ['-std=c11', '-x', 'c', '-', '-o', exe], input=fixture, text=True, check=True)
    subprocess.run([exe], check=True)
    if sys.platform == 'darwin':
        subprocess.run(common + ['-fobjc-arc', '-framework', 'Foundation', '-x', 'objective-c', '-', '-o', exe],
                       input=objc, text=True, check=True)
        result = subprocess.run([exe], capture_output=True, check=True, text=True)
        assert result.stdout.count('\n') == 2 and 'proc=Preferences topic=tone hint=deny' in result.stdout
        assert 'proc=mediaplaybackd topic=media hint=pipeline-start' in result.stdout
        assert 'domain=media-log code=-42' in result.stdout
        assert 'FA112233' not in result.stdout and 'hide' not in result.stdout
        assert 'domain=osstatus code=-50' in result.stdout
        assert 'unprinted' not in result.stdout + result.stderr and '/private/' not in result.stdout
print('tone log: process allowlist, labels, separate budgets and reset OK')
