// Instance transport, blending, queue, and ownership tests.
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "n25d.h"

static int fails = 0;
#define CHECK(cond, msg) do { if (cond) printf("PASS %s\n", msg); else { printf("FAIL %s\n", msg); fails++; } } while (0)
#define CHECK_NEAR(actual, expected, msg) CHECK(fabsf((actual) - (expected)) < 1e-4f, msg)

static int32_t add_linear(n25dModel* model, int32_t param, float duration,
	float first, float last)
{
	int32_t motion = n25dModelMotionNew(model, NULL, 0);
	if (motion < 0)
		return -1;
	int32_t curve = n25dModelMotionAddCurve(model, motion, param);
	if (curve < 0)
		return -1;
	if (n25dModelMotionCurveAddKey(model, motion, curve, 0.0f, first) < 0 ||
		n25dModelMotionCurveAddKey(model, motion, curve, duration, last) < 0)
		return -1;
	return motion;
}

static void test_transport(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	CHECK(model != NULL, "transport: model created");
	if (model == NULL)
		return;
	int32_t param = n25dModelParamNew(model, "NPARAM_INSTANCE", 15, 0.0f, 0.0f, 1.0f);
	CHECK(param >= 0 && n25dModelGetParamID(model, "NPARAM_INSTANCE", 15) == param,
		"transport: full instance param name");
	int32_t other = n25dModelParamNew(model, "NPARAM_OTHER", 12, 0.42f, 0.0f, 1.0f);
	int32_t motion = add_linear(model, param, 2.0f, 0.0f, 1.0f);
	int32_t empty = n25dModelMotionNew(model, NULL, 0);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(instance != NULL && n25dInstanceGetModel(instance) == model,
		"transport: instance takes model ownership");
	if (instance == NULL)
	{
		n25dModelFree(model);
		return;
	}
	CHECK(n25dInstancePlay(instance, motion) == 0, "transport: play valid motion");
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.0f, "transport: play samples time zero");
	CHECK(n25dInstanceSeek(instance, 0.5f) == 0, "transport: seek valid time");
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.25f, "transport: seek samples absolute time");
	n25dModelSampleMotion(model, motion, 1.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.75f, "transport: direct sample remains stateless");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.5f,
		"transport: direct sample does not move instance clock");
	CHECK_NEAR(n25dModelGetParamValue(model, other), 0.42f,
		"transport: unowned param unchanged");
	n25dInstancePause(instance);
	n25dInstanceUpdate(instance, 1.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.5f, "transport: pause freezes clock");
	n25dInstanceResume(instance);
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.75f, "transport: resume continues clock");
	n25dInstanceSetLoop(instance, 1);
	n25dInstanceUpdate(instance, 1.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.25f, "transport: loop wraps positive duration");
	CHECK(n25dInstanceSeek(instance, 2.5f) == 0, "transport: looping seek accepted");
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.25f, "transport: looping seek wraps");
	n25dInstanceSetLoop(instance, 0);
	CHECK(n25dInstanceSeek(instance, 99.0f) == 0, "transport: non looping seek accepted");
	CHECK_NEAR(n25dModelGetParamValue(model, param), 1.0f, "transport: non looping seek clamps");
	n25dInstanceUpdate(instance, 0.0f);
	n25dInstanceUpdate(instance, 1.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 1.0f, "transport: completion holds final value");
	CHECK(n25dInstancePlay(instance, empty) == 0, "transport: empty motion accepted");
	n25dInstanceSetLoop(instance, 1);
	n25dInstanceUpdate(instance, 10.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 1.0f, "transport: zero duration never wraps");
	CHECK(n25dInstancePlay(instance, -1) == -1 && n25dInstancePlay(instance, 99) == -1,
		"transport: invalid motion ids rejected");
	CHECK(n25dInstanceSeek(instance, NAN) == -1 && n25dInstanceSeek(instance, INFINITY) == -1,
		"transport: non finite seek rejected");
	n25dInstanceUpdate(instance, -1.0f);
	n25dInstanceUpdate(instance, NAN);
	n25dInstanceFree(instance);
}

static void test_fade(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t param = n25dModelParamNew(model, "NPARAM_FADE", 11, 0.0f, 0.0f, 1.0f);
	int32_t other = n25dModelParamNew(model, "NPARAM_SIDE", 11, 0.42f, 0.0f, 1.0f);
	int32_t motion = add_linear(model, param, 2.0f, 0.0f, 1.0f);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(model != NULL && instance != NULL, "fade: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, motion);
	n25dModelSetParam(model, param, 0.8f);
	CHECK(n25dInstanceFade(instance, 1.0f) == 0, "fade: fade started");
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.8f, "fade: zero weight preserves bus");
	n25dInstanceUpdate(instance, 0.25f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.63125f,
		"fade: time based quarter weight");
	CHECK_NEAR(n25dModelGetParamValue(model, other), 0.42f,
		"fade: unowned param unchanged");
	n25dInstanceUpdate(instance, 0.25f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.525f,
		"fade: time based half weight");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.5f, "fade: full weight samples motion");
	CHECK(n25dInstanceFade(instance, -1.0f) == -1 && n25dInstanceFade(instance, NAN) == -1,
		"fade: invalid durations rejected");
	CHECK(n25dInstanceFade(instance, 0.0f) == 0, "fade: zero duration accepted");
	CHECK(n25dInstanceFadeOut(instance, -1.0f) == -1 &&
		n25dInstanceFadeOut(instance, NAN) == -1, "fade out: invalid durations rejected");
	CHECK(n25dInstanceFadeOut(instance, 1.0f) == 0, "fade out: started");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.625f,
		"fade out: time based half weight");
	CHECK_NEAR(n25dModelGetParamValue(model, other), 0.42f,
		"fade out: unowned param unchanged");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.5f,
		"fade out: completion restores captured bus");
	n25dInstancePlay(instance, motion);
	CHECK(n25dInstanceFadeOut(instance, 0.0f) == 0, "fade out: zero duration accepted");
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.0f,
		"fade out: zero duration restores captured bus");
	n25dInstanceFree(instance);
}

static void test_crossfade(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t shared = n25dModelParamNew(model, "NPARAM_SHARED", 13, 0.0f, 0.0f, 1.0f);
	int32_t old_only = n25dModelParamNew(model, "NPARAM_OLD", 10, 0.0f, 0.0f, 1.0f);
	int32_t new_only = n25dModelParamNew(model, "NPARAM_NEW", 10, 0.6f, 0.0f, 1.0f);
	int32_t other = n25dModelParamNew(model, "NPARAM_UNOWNED", 14, 0.42f, 0.0f, 1.0f);
	int32_t old_motion = n25dModelMotionNew(model, NULL, 0);
	int32_t old_shared = n25dModelMotionAddCurve(model, old_motion, shared);
	int32_t old_unique = n25dModelMotionAddCurve(model, old_motion, old_only);
	n25dModelMotionCurveAddKey(model, old_motion, old_shared, 0.0f, 0.0f);
	n25dModelMotionCurveAddKey(model, old_motion, old_shared, 4.0f, 1.0f);
	n25dModelMotionCurveAddKey(model, old_motion, old_unique, 0.0f, 0.0f);
	n25dModelMotionCurveAddKey(model, old_motion, old_unique, 4.0f, 1.0f);
	int32_t new_motion = n25dModelMotionNew(model, NULL, 0);
	int32_t new_shared = n25dModelMotionAddCurve(model, new_motion, shared);
	int32_t new_unique = n25dModelMotionAddCurve(model, new_motion, new_only);
	n25dModelMotionCurveAddKey(model, new_motion, new_shared, 0.0f, 1.0f);
	n25dModelMotionCurveAddKey(model, new_motion, new_shared, 2.0f, 0.0f);
	n25dModelMotionCurveAddKey(model, new_motion, new_unique, 0.0f, 0.0f);
	n25dModelMotionCurveAddKey(model, new_motion, new_unique, 2.0f, 1.0f);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(model != NULL && instance != NULL, "crossfade: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, old_motion);
	n25dInstanceSeek(instance, 1.0f);
	CHECK(n25dInstanceCrossfade(instance, new_motion, 2.0f) == 0, "crossfade: started");
	CHECK_NEAR(n25dModelGetParamValue(model, shared), 0.25f, "crossfade: initial old weight");
	CHECK_NEAR(n25dModelGetParamValue(model, new_only), 0.6f, "crossfade: initial new param base");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, shared), 0.46875f,
		"crossfade: independent clocks and normalized shared weight");
	CHECK_NEAR(n25dModelGetParamValue(model, old_only), 0.34375f,
		"crossfade: old-only param blends to base");
	CHECK_NEAR(n25dModelGetParamValue(model, new_only), 0.5125f,
		"crossfade: new-only param blends from base");
	CHECK_NEAR(n25dModelGetParamValue(model, other), 0.42f,
		"crossfade: unowned param unchanged");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, shared), 0.5f, "crossfade: half weights");
	CHECK_NEAR(n25dModelGetParamValue(model, old_only), 0.375f, "crossfade: old-only midpoint");
	CHECK_NEAR(n25dModelGetParamValue(model, new_only), 0.55f, "crossfade: new-only midpoint");
	n25dInstanceUpdate(instance, 1.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, shared), 0.0f, "crossfade: final new sample");
	CHECK_NEAR(n25dModelGetParamValue(model, old_only), 0.25f,
		"crossfade: final old-only base restored");
	CHECK_NEAR(n25dModelGetParamValue(model, new_only), 1.0f, "crossfade: final new-only sample");
	CHECK_NEAR(n25dModelGetParamValue(model, other), 0.42f,
		"crossfade: final unowned param unchanged");
	CHECK(n25dInstanceCrossfade(instance, old_motion, -1.0f) == -1,
		"crossfade: invalid duration rejected");
	n25dInstanceFree(instance);
}

static void test_blend_endpoints(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t param = n25dModelParamNew(model, "NPARAM_ENDPOINT", 15, 0.0f, 0.0f, 1.0f);
	int32_t old_motion = n25dModelMotionNew(model, NULL, 0);
	int32_t old_curve = n25dModelMotionAddCurve(model, old_motion, param);
	n25dModelMotionCurveAddKey(model, old_motion, old_curve, 0.0f, NAN);
	n25dModelMotionCurveAddKey(model, old_motion, old_curve, 1.0f, NAN);
	int32_t new_motion = add_linear(model, param, 1.0f, 0.25f, 0.75f);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(model != NULL && instance != NULL, "blend endpoint: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, old_motion);
	CHECK(isnan((double)n25dModelGetParamValue(model, param)),
		"blend endpoint: outgoing NaN fixture");
	n25dInstanceCrossfade(instance, new_motion, 1.0f);
	n25dInstanceUpdate(instance, 1.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, param), 0.75f,
		"blend endpoint: zero old weight ignores NaN");
	n25dInstanceFree(instance);
}

static void test_queue(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t first_param = n25dModelParamNew(model, "NPARAM_FIRST", 12, 0.0f, 0.0f, 1.0f);
	int32_t second_param = n25dModelParamNew(model, "NPARAM_SECOND", 13, 0.0f, 0.0f, 1.0f);
	int32_t first = add_linear(model, first_param, 1.0f, 0.0f, 1.0f);
	int32_t second = add_linear(model, second_param, 1.0f, 0.0f, 1.0f);
	int32_t empty = n25dModelMotionNew(model, NULL, 0);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(model != NULL && instance != NULL, "queue: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, first);
	CHECK(n25dInstanceQueue(instance, second) == 0 && n25dInstanceQueue(instance, empty) == 0,
		"queue: entries appended");
	n25dInstanceUpdate(instance, 1.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, first_param), 1.0f, "queue: first final value");
	CHECK_NEAR(n25dModelGetParamValue(model, second_param), 0.5f,
		"queue: completion carries leftover into next motion");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, second_param), 1.0f,
		"queue: second final value");
	CHECK(n25dInstanceQueue(instance, first) == 0, "queue: idle queue starts motion");
	CHECK_NEAR(n25dModelGetParamValue(model, first_param), 0.0f,
		"queue: idle start samples time zero");
	n25dInstanceUpdate(instance, 1.0f);
	CHECK_NEAR(n25dModelGetParamValue(model, first_param), 1.0f,
		"queue: final motion completes safely");
	n25dInstanceFree(instance);
}

static void test_pause_queue(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t first_param = n25dModelParamNew(model, "NPARAM_PAUSE_A", 14, 0.0f, 0.0f, 1.0f);
	int32_t second_param = n25dModelParamNew(model, "NPARAM_PAUSE_B", 14, 0.0f, 0.0f, 1.0f);
	int32_t first = add_linear(model, first_param, 1.0f, 0.0f, 1.0f);
	int32_t second = add_linear(model, second_param, 1.0f, 0.0f, 1.0f);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(model != NULL && instance != NULL, "pause queue: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, first);
	n25dInstanceQueue(instance, second);
	n25dInstancePause(instance);
	CHECK(n25dInstanceFadeOut(instance, 0.0f) == 0, "pause queue: zero fade out");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, second_param), 0.0f,
		"pause queue: queued motion stays paused");
	n25dInstanceResume(instance);
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, second_param), 0.5f,
		"pause queue: resume advances queued motion");
	n25dInstancePause(instance);
	CHECK(n25dInstanceFadeOut(instance, 0.0f) == 0, "pause queue: idle fade out");
	CHECK(n25dInstanceQueue(instance, first) == 0, "pause queue: idle queue start");
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, first_param), 0.0f,
		"pause queue: idle start preserves pause");
	n25dInstanceResume(instance);
	n25dInstanceUpdate(instance, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, first_param), 0.5f,
		"pause queue: idle resume advances motion");
	n25dInstanceFree(instance);
}

static void test_transition_queue(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t old_param = n25dModelParamNew(model, "NPARAM_OLD_Q", 12, 0.0f, 0.0f, 1.0f);
	int32_t new_param = n25dModelParamNew(model, "NPARAM_NEW_Q", 12, 0.0f, 0.0f, 1.0f);
	int32_t next_param = n25dModelParamNew(model, "NPARAM_NEXT_Q", 13, 0.0f, 0.0f, 1.0f);
	int32_t old_motion = add_linear(model, old_param, 1.0f, 0.0f, 1.0f);
	int32_t new_motion = add_linear(model, new_param, 0.5f, 0.0f, 1.0f);
	int32_t next_motion = add_linear(model, next_param, 1.0f, 0.0f, 1.0f);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(model != NULL && instance != NULL, "transition queue: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, old_motion);
	n25dInstanceQueue(instance, next_motion);
	CHECK(n25dInstanceCrossfade(instance, new_motion, 1.0f) == 0,
		"transition queue: crossfade started");
	n25dInstanceUpdate(instance, 1.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, new_param), 1.0f,
		"transition queue: new motion holds final value");
	CHECK_NEAR(n25dModelGetParamValue(model, next_param), 1.0f,
		"transition queue: active completion carries all remaining time");
	CHECK_NEAR(n25dModelGetParamValue(model, old_param), 0.0f,
		"transition queue: old-only param returns to base");
	n25dInstancePlay(instance, new_motion);
	n25dModelSetParam(model, next_param, 0.25f);
	n25dInstanceQueue(instance, next_motion);
	CHECK(n25dInstanceFadeOut(instance, 1.0f) == 0, "transition queue: fade out started");
	n25dInstanceUpdate(instance, 1.5f);
	CHECK_NEAR(n25dModelGetParamValue(model, next_param), 1.0f,
		"transition queue: fade out advances queued motion");
	CHECK_NEAR(n25dModelGetParamValue(model, new_param), 0.0f,
		"transition queue: fade out restores captured bus");
	n25dInstanceFree(instance);
}

static void test_queue_bound_and_null(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t param = n25dModelParamNew(model, "NPARAM_BOUNDS", 13, 0.0f, 0.0f, 1.0f);
	int32_t motion = add_linear(model, param, 1.0f, 0.0f, 1.0f);
	n25dInstance* instance = n25dInstanceNew(model);
	CHECK(n25dInstanceNew(NULL) == NULL && n25dInstanceGetModel(NULL) == NULL,
		"ownership: NULL constructor and getter");
	n25dInstanceFree(NULL);
	n25dInstancePause(NULL);
	n25dInstanceResume(NULL);
	n25dInstanceSetLoop(NULL, 1);
	n25dInstanceUpdate(NULL, 1.0f);
	CHECK(n25dInstancePlay(NULL, 0) == -1 && n25dInstanceSeek(NULL, 0.0f) == -1 &&
		n25dInstanceFade(NULL, 1.0f) == -1 && n25dInstanceFadeOut(NULL, 1.0f) == -1 &&
		n25dInstanceCrossfade(NULL, 0, 1.0f) == -1 &&
		n25dInstanceQueue(NULL, 0) == -1, "ownership: NULL operations safe");
	CHECK(model != NULL && instance != NULL, "ownership: fixture created");
	if (model == NULL || instance == NULL)
	{
		if (instance != NULL) n25dInstanceFree(instance); else n25dModelFree(model);
		return;
	}
	n25dInstancePlay(instance, motion);
	int32_t bounded = 1;
	for (int32_t i = 0; i < N25D_INSTANCE_MAX_QUEUE; i++)
		if (n25dInstanceQueue(instance, motion) != 0)
			bounded = 0;
	CHECK(bounded, "queue: bounded entries accepted");
	CHECK(n25dInstanceQueue(instance, motion) == -1, "queue: capacity is bounded");
	CHECK(n25dInstanceQueue(instance, -1) == -1, "queue: invalid id rejected");
	int32_t wraparound = 1;
	for (int32_t cycle = 0; cycle < 2; cycle++)
	{
		if (cycle > 0)
		{
			n25dInstancePlay(instance, motion);
			for (int32_t i = 0; i < N25D_INSTANCE_MAX_QUEUE; i++)
				if (n25dInstanceQueue(instance, motion) != 0)
					wraparound = 0;
		}
		for (int32_t i = 0; i <= N25D_INSTANCE_MAX_QUEUE; i++)
			n25dInstanceUpdate(instance, 1.0f);
		if (n25dInstanceFadeOut(instance, 0.0f) != -1)
			wraparound = 0;
	}
	CHECK(wraparound, "queue: ring wraparound after repeated cycles");
	n25dInstanceFree(instance);
}

static n25dInstance* make_instance(float* initial, int32_t* param_out)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	if (model == NULL)
		return NULL;
	int32_t param = n25dModelParamNew(model, "NPARAM_INSTANCE", 15, *initial, 0.0f, 1.0f);
	add_linear(model, param, 1.0f, 0.0f, 1.0f);
	n25dInstance* instance = n25dInstanceNew(model);
	if (instance == NULL)
	{
		n25dModelFree(model);
		return NULL;
	}
	*param_out = param;
	return instance;
}

static void test_independent_instances(void)
{
	float initial = 0.0f;
	int32_t first_param = -1;
	int32_t second_param = -1;
	n25dInstance* first = make_instance(&initial, &first_param);
	n25dInstance* second = make_instance(&initial, &second_param);
	CHECK(first != NULL && second != NULL && first != second,
		"instances: distinct instances created");
	if (first == NULL || second == NULL)
	{
		if (first != NULL) n25dInstanceFree(first);
		if (second != NULL) n25dInstanceFree(second);
		return;
	}
	n25dModel* first_model = n25dInstanceGetModel(first);
	n25dModel* second_model = n25dInstanceGetModel(second);
	CHECK(first_model != second_model, "instances: distinct mutable models");
	// Unnamed motions are found by their known creation order in this fixture.
	n25dInstancePlay(first, 0);
	n25dInstancePlay(second, 0);
	n25dInstanceSetLoop(first, 1);
	n25dInstanceSetLoop(second, 1);
	n25dInstanceSeek(first, 0.25f);
	n25dInstanceSeek(second, 0.75f);
	n25dInstanceUpdate(first, 0.25f);
	n25dInstanceUpdate(second, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(first_model, first_param), 0.5f,
		"instances: first clock independent");
	CHECK_NEAR(n25dModelGetParamValue(second_model, second_param), 0.25f,
		"instances: second clock independent");
	n25dInstanceUpdate(first, 0.5f);
	CHECK_NEAR(n25dModelGetParamValue(first_model, first_param), 0.0f,
		"instances: first wraps without changing second");
	CHECK_NEAR(n25dModelGetParamValue(second_model, second_param), 0.25f,
		"instances: second value preserved");
	n25dInstanceFree(first);
	n25dInstanceUpdate(second, 0.25f);
	CHECK_NEAR(n25dModelGetParamValue(second_model, second_param), 0.5f,
		"instances: freeing one instance leaves other usable");
	n25dInstanceFree(second);
}

int main(void)
{
	test_transport();
	test_fade();
	test_crossfade();
	test_blend_endpoints();
	test_queue();
	test_pause_queue();
	test_transition_queue();
	test_queue_bound_and_null();
	test_independent_instances();
	if (fails != 0)
	{
		printf("RESULT: FAIL (%d)\n", fails);
		return 1;
	}
	printf("RESULT: ALL PASS\n");
	return 0;
}
