/*
 * libhakios-nearbyd.dylib: inside nearbyd, answer its MachServices with immediate
 * connection invalidation when this board has no UWB (Rose) hardware.
 *
 * Without this, nearbyd aborts in ConstructRegulatoryTxPowerTableMap
 * (roseRegulatoryCompliancePowerTables.cpp:1079) during startup before opening
 * any XPC listener, and launchd respawns it every ~10 s (14 crashes in 170 s in
 * run 6, contributing to sustained 97-100 C thermal throttling).
 *
 * Checking in to every MachService listed in com.apple.nearbyd.plist and
 * cancelling incoming peer connections gives synchronous and asynchronous XPC
 * clients an immediate invalidation error instead of hanging, with zero crashes
 * and zero respawns.
 */
#include <dispatch/dispatch.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

typedef void *xpc_object_t;
typedef xpc_object_t xpc_connection_t;
extern const struct _xpc_type_s _xpc_type_connection;
#define XPC_TYPE_CONNECTION                     (&_xpc_type_connection)
#define XPC_CONNECTION_MACH_SERVICE_LISTENER    (1u << 0)
extern xpc_connection_t xpc_connection_create_mach_service(const char *name, dispatch_queue_t queue, uint64_t flags);
extern void xpc_connection_set_event_handler(xpc_connection_t connection, void (^handler)(xpc_object_t object));
extern void xpc_connection_resume(xpc_connection_t connection);
extern void xpc_connection_cancel(xpc_connection_t connection);
extern const struct _xpc_type_s *xpc_get_type(xpc_object_t object);

static const char *const nearbyd_services[] = {
	"com.apple.nearbyd.xpc.beacon",
	"com.apple.nearbyd.xpc.BTRanging",
	"com.apple.nearbyd.xpc.companion",
	"com.apple.nearbyd.xpc.diagnostics",
	"com.apple.nearbyd.xpc.nearbyinteraction",
	"com.apple.nearbyd.xpc.nearbyinteraction.observer",
	"com.apple.nearbyd.xpc.ranging",
};
static xpc_connection_t listeners[sizeof(nearbyd_services) / sizeof(nearbyd_services[0])];

static void
say(const char *format, ...) __attribute__((format(printf, 1, 2)));

static void
say(const char *format, ...)
{
	char line[256];
	va_list ap;
	int n;

	va_start(ap, format);
	n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	if (n > (int)sizeof(line) - 1) {
		n = (int)sizeof(line) - 1;
	}
	if (n > 0) {
		write(2, line, (size_t)n);
	}
}

__attribute__((constructor))
static void
nearbyd_stub_init(void)
{
	if (strcmp(getprogname(), "nearbyd") != 0) {
		return;
	}
	for (size_t i = 0; i < sizeof(nearbyd_services) / sizeof(nearbyd_services[0]); i++) {
		xpc_connection_t l = xpc_connection_create_mach_service(nearbyd_services[i], NULL,
		    XPC_CONNECTION_MACH_SERVICE_LISTENER);

		if (l == NULL) {
			continue;
		}
		xpc_connection_set_event_handler(l, ^(xpc_object_t peer) {
			if (xpc_get_type(peer) == XPC_TYPE_CONNECTION) {
				xpc_connection_cancel(peer);
			}
		});
		xpc_connection_resume(l);
		listeners[i] = l;
	}
	say("hakios: nearbyd: no UWB hardware; serving instant XPC cancel on %zu services\n",
	    sizeof(nearbyd_services) / sizeof(nearbyd_services[0]));
	dispatch_main();
}
