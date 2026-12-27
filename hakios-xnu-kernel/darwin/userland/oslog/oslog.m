/*
 * oslog [PREDICATE]: the system's log as it is written, every process's, from logd's live stream -- what `log stream`
 * is on a Mac (LoggingSupport's OSLogEventLiveStore / OSLogEventLiveStream). The processes whose standard error goes
 * nowhere -- XPC services, application extensions -- can be heard only this way: OS_ACTIVITY_DT_MODE puts a
 * program's log on its stderr, and a service's stderr is /dev/null.
 *
 * PREDICATE is an NSPredicate over the events, as `log stream --predicate` takes it:
 *   oslog 'process == "PhotosReliveWidget"'
 *   oslog 'eventMessage CONTAINS "exception"'
 * One line per event: time, process[pid], type, subsystem:category, message.
 *
 * oslog --tone-preview: short diagnostic to the console. Fixed labels, numeric audio errors and counters;
 * no raw event messages or file on the data volume. Used only in a diagnostic ramdisk.
 *
 * oslog --boot: from the start of the run (a line of rc.jobs), for what happens once, as the system comes up, and is
 * gone by the time anyone can log in: with boot-arg oslog=NAME[,NAME...] the events of the processes whose name
 * contains one of the NAMEs go to /private/var/tmp/oslog-boot.txt; without the boot-arg it does nothing.
 */
#import <Foundation/Foundation.h>
#include <dlfcn.h>
#include <sys/sysctl.h>
#include <time.h>
#include <unistd.h>
#include "tone_filter.h"

/* (the private framework is opened at run time: the SDK has nothing to link it with) */
@protocol OSLogEventLiveStore
+ (id)liveLocalStore;
- (void)prepareWithCompletionHandler:(void (^)(id source, NSError *error))handler;
@end
@protocol OSLogEventProxy
@property (readonly) NSString *composedMessage;
@property (readonly) NSString *process;
@property (readonly) int processIdentifier;
@property (readonly) NSString *subsystem;
@property (readonly) NSString *category;
@property (readonly) NSDate *date;
@property (readonly) unsigned char logType;
@end
@protocol OSLogEventLiveStream
- (instancetype)initWithLiveSource:(id)source;
- (void)setEventHandler:(void (^)(id<OSLogEventProxy> event))handler;
- (void)setInvalidationHandler:(void (^)(int reason, id info))handler;
- (void)setFilterPredicate:(NSPredicate *)predicate;
- (void)setFlags:(unsigned long long)flags;
- (void)activate;
@end

static const char *
type_name(unsigned char t)
{
	switch (t) {
	case 0x00: return "default";
	case 0x01: return "info";
	case 0x02: return "debug";
	case 0x10: return "error";
	case 0x11: return "fault";
	default: return "-";
	}
}

/* --boot: the predicate the boot-arg oslog=NAME[,NAME...] asks for, or nil (no boot-arg) */
static NSPredicate *
boot_predicate(void)
{
	char args[1024] = "";
	size_t size = sizeof(args) - 1;
	NSMutableArray *terms = [NSMutableArray array];

	if (sysctlbyname("kern.bootargs", args, &size, NULL, 0) != 0) {
		return nil;
	}
	for (NSString *word in [@(args) componentsSeparatedByString:@" "]) {
		if ([word hasPrefix:@"oslog="]) {
			for (NSString *name in [[word substringFromIndex:6] componentsSeparatedByString:@","]) {
				if (name.length != 0) {
					[terms addObject:[NSPredicate predicateWithFormat:@"process CONTAINS %@", name]];
				}
			}
		}
	}
	return terms.count != 0 ? [NSCompoundPredicate orPredicateWithSubpredicates:terms] : nil;
}

/* Filter both at the stream and at the point of consumption. In particular,
 * never fall back to the ordinary printer if the stream ignores a predicate. */
static NSPredicate *
tone_predicate(void)
{
	NSMutableArray *terms = [NSMutableArray array];
	for (unsigned i = 0; i < TONE_CLIENTS; i++) {
		[terms addObject:[NSPredicate predicateWithFormat:@"process == %@", @(tone_clients[i])]];
	}
	return [NSCompoundPredicate orPredicateWithSubpredicates:terms];
}

static struct tone_budget tone_budget;
static NSObject *tone_lock;
static unsigned tone_seen;

static void
tone_event(id<OSLogEventProxy> event)
{
	int client = tone_client(event.process.UTF8String);
	if (client < 0) return;
	NSString *context = [NSString stringWithFormat:@"%@:%@", event.subsystem ?: @"", event.category ?: @""];
	NSString *message = event.composedMessage ?: @"";
	struct tone_label label;
	unsigned type = event.logType;
	struct tone_error error;
	bool match = tone_classify(context.UTF8String, message.UTF8String, type, &label, &error);
	bool coded = error.domain != NULL;
	unsigned lane = coded ? TONE_CODE : (match && label.priority ? TONE_PRIORITY : TONE_NORMAL);
	@synchronized (tone_lock) {
		tone_seen++;
		uint64_t ms = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000000;
		if (match && tone_allow(&tone_budget, ms / 1000, (unsigned)client, lane)) {
			char suffix[64] = "";
			if (coded) snprintf(suffix, sizeof(suffix), " domain=%s code=%d", error.domain, (int)error.code);
			printf("tone-log: ms=%llu proc=%s topic=%s hint=%s level=%s%s\n", (unsigned long long)ms,
			    tone_clients[client], label.topic, label.hint, type_name(type), suffix);
		}
	}
}

static void
tone_heartbeat(unsigned remaining)
{
	dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 5 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
		@synchronized (tone_lock) {
			printf("tone-log: seen=%u matched=%u emitted=%u\n", tone_seen, tone_budget.matched, tone_budget.printed);
		}
		if (remaining == 1) exit(0);
		tone_heartbeat(remaining - 1);
	});
}

int
main(int argc, char **argv)
{
	@autoreleasepool {
		NSPredicate *predicate = nil;
		NSDateFormatter *clock = [NSDateFormatter new];

		BOOL tone = argc > 1 && strcmp(argv[1], "--tone-preview") == 0;
		if (tone) {
			if (argc != 2) return 2;
			setvbuf(stdout, NULL, _IOLBF, 0);
			alarm(78); /* bound even an unanswered prepare callback */
			sleep(12);
			tone_lock = [NSObject new];
			predicate = tone_predicate();
			if (!predicate) return 1;
			puts("tone-log: preparing");
			tone_heartbeat(12);
		} else if (argc > 1 && strcmp(argv[1], "--boot") == 0) {
			predicate = boot_predicate();
			if (predicate == nil) {
				return 0;
			}
			if (freopen("/private/var/tmp/oslog-boot.txt", "a", stdout) == NULL) {
				return 1;
			}
		} else if (argc > 1) {
			@try {
				predicate = [NSPredicate predicateWithFormat:@(argv[1])];
			} @catch (NSException *e) {
				fprintf(stderr, "oslog: not a predicate: %s\n", e.reason.UTF8String);
				return 2;
			}
		}
		if (dlopen("/System/Library/PrivateFrameworks/LoggingSupport.framework/LoggingSupport", RTLD_NOW) == NULL) {
			if (tone) puts("tone-log: framework unavailable");
			else fprintf(stderr, "oslog: %s\n", dlerror());
			return 1;
		}
		clock.dateFormat = @"HH:mm:ss.SSS";
		if (!tone) setvbuf(stdout, NULL, _IOLBF, 0);
		id<OSLogEventLiveStore> store = [(Class<OSLogEventLiveStore>)NSClassFromString(@"OSLogEventLiveStore") liveLocalStore];
		if (tone && !store) {
			puts("tone-log: store unavailable");
			return 1;
		}
		[store prepareWithCompletionHandler:^(id source, NSError *error) {
			if (source == nil) {
				if (tone) puts("tone-log: source unavailable");
				else fprintf(stderr, "oslog: no live source: %s\n", error.description.UTF8String);
				exit(1);
			}
			id<OSLogEventLiveStream> stream = [[NSClassFromString(@"OSLogEventLiveStream") alloc] initWithLiveSource:source];

			if (tone && !stream) {
				puts("tone-log: stream unavailable");
				exit(1);
			}
			/* Omit debug traffic during the bounded audio run. */
			[stream setFlags:tone ? 0x1 : 0x3];
			if (predicate != nil) {
				[stream setFilterPredicate:predicate];
			}
			[stream setEventHandler:^(id<OSLogEventProxy> e) {
				if (tone) {
					@autoreleasepool { tone_event(e); }
					return;
				}
				printf("%s %s[%d] %s %s:%s %s\n", [clock stringFromDate:e.date].UTF8String, e.process.UTF8String ?: "?",
				    e.processIdentifier, type_name(e.logType), e.subsystem.UTF8String ?: "", e.category.UTF8String ?: "",
				    e.composedMessage.UTF8String ?: "");
			}];
			[stream setInvalidationHandler:^(int reason, id info) {
				(void)info;
				if (tone) printf("tone-log: ended reason=%d\n", reason);
				else fprintf(stderr, "oslog: the stream ended (%d)\n", reason);
				exit(0);
			}];
			[stream activate];
			if (tone) puts("tone-log: activated");
			(void)CFBridgingRetain(stream);
		}];
		dispatch_main();
	}
}
