/*
 * SpringBoard, iOS 27 under a newer iPhone's identity (iPhone18,1): the camera's privacy indicator.
 * SpringBoard builds a secure indicator layer for the camera, and at its first Core Animation commit
 * -[CASecureIndicatorLayer _copyRenderLayer:layerFlags:commitFlags:] raises CASecureIndicatorLayerInvalidName
 * ("Invalid indicator name Camera"): the window server registers indicator slots per display, our display has
 * none, so every name is invalid, and the exception ends SpringBoard (lakr233/vphone-cli,
 * Research/Guest/iphone_duo_bringup.md, "SpringBoard fold-guard"). The method is wrapped so that the exception
 * is caught and the layer has no render layer: there is no camera dot, and SpringBoard goes on.
 */
#import <Foundation/Foundation.h>
#include <objc/runtime.h>
#include <stdlib.h>
#include <string.h>

typedef uintptr_t (*copy_render_layer_fn)(id, SEL, uintptr_t, uintptr_t, uintptr_t);
static copy_render_layer_fn original;
static int caught;

static uintptr_t
guarded_copy_render_layer(id self, SEL cmd, uintptr_t transaction, uintptr_t layer_flags, uintptr_t commit_flags)
{
	@try {
		return original(self, cmd, transaction, layer_flags, commit_flags);
	} @catch (NSException *e) {
		if (caught++ < 5) {
			NSLog(@"hakios: SpringBoard: %@ (%@) caught; the indicator is left out", e.name, e.reason);
		}
		return 0;
	}
}

__attribute__((constructor)) static void
secure_indicator_guard(void)
{
	const char *name = getprogname();
	Class cls = objc_getClass("CASecureIndicatorLayer");
	SEL sel = sel_registerName("_copyRenderLayer:layerFlags:commitFlags:");
	unsigned int count = 0;
	Method *methods;

	if (name == NULL || strcmp(name, "SpringBoard") != 0 || cls == Nil) {
		return;
	}
	/* (the class's own method only: the inherited one is CALayer's, every layer's) */
	methods = class_copyMethodList(cls, &count);
	for (unsigned int i = 0; i < count; i++) {
		if (method_getName(methods[i]) == sel) {
			original = (copy_render_layer_fn)method_setImplementation(methods[i], (IMP)guarded_copy_render_layer);
			NSLog(@"hakios: SpringBoard: -[CASecureIndicatorLayer _copyRenderLayer:layerFlags:commitFlags:] guarded");
			break;
		}
	}
	free(methods);
}
