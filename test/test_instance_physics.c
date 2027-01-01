// Native instance physics, fixed-step composition, and payload integration.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "n25d.h"
#include "n25dfile.h"

static int32_t fails = 0;
#define CHECK(cond, text) do { if (cond) printf("PASS %s\n", text); else { printf("FAIL %s\n", text); fails++; } } while (0)
#define NEAR(a, b, eps) (fabs((double)(a) - (double)(b)) <= (eps))

//The makefile wraps these allocation entry points for this test. A shared
//serial fails exactly one allocation, across malloc/calloc/realloc, per pass.
static int alloc_serial = 0;
static int alloc_fail_at = -1;
static int alloc_failed = 0;
static int alloc_malloc_failed = 0;
static int alloc_realloc_failed = 0;
static int alloc_calloc_failed = 0;

static int alloc_should_fail(void)
{
	int call = alloc_serial++;
	if (call != alloc_fail_at)
		return 0;
	alloc_failed = 1;
	return 1;
}

void* __real_malloc(size_t size);
void* __wrap_malloc(size_t size)
{
	if (alloc_should_fail())
	{
		alloc_malloc_failed = 1;
		return NULL;
	}
	return __real_malloc(size);
}

void* __real_realloc(void* ptr, size_t size);
void* __wrap_realloc(void* ptr, size_t size)
{
	if (alloc_should_fail())
	{
		alloc_realloc_failed = 1;
		return NULL;
	}
	return __real_realloc(ptr, size);
}

void* __real_calloc(size_t count, size_t size);
void* __wrap_calloc(size_t count, size_t size)
{
	if (alloc_should_fail())
	{
		alloc_calloc_failed = 1;
		return NULL;
	}
	return __real_calloc(count, size);
}

static void alloc_disarm(void)
{
	alloc_serial = 0;
	alloc_fail_at = -1;
	alloc_failed = 0;
	alloc_malloc_failed = 0;
	alloc_realloc_failed = 0;
	alloc_calloc_failed = 0;
}

static void alloc_arm(int at)
{
	alloc_serial = 0;
	alloc_fail_at = at;
	alloc_failed = 0;
	alloc_malloc_failed = 0;
	alloc_realloc_failed = 0;
	alloc_calloc_failed = 0;
}

static n25dPhysics* make_definition(double outputWeight)
{
	n25dPhysics* physics = (n25dPhysics*)calloc(1, sizeof(*physics));
	if (physics == NULL)
		return NULL;
	physics->version = N25D_PHYSICS_SOURCE_VERSION;
	physics->fps = 60.0; //Metadata must not select the fixed evaluation rate.
	physics->gravity.y = -1.0;
	physics->dictionaryCount = 1;
	physics->settingCount = 1;
	physics->inputCount = 1;
	physics->outputCount = 1;
	physics->vertexCount = 2;
	physics->dictionary = (n25dPhysicsDictionaryEntry*)calloc(1, sizeof(*physics->dictionary));
	physics->settings = (n25dPhysicsSetting*)calloc(1, sizeof(*physics->settings));
	if (physics->dictionary == NULL || physics->settings == NULL)
		goto fail;
	strcpy(physics->dictionary[0].id, "S");
	n25dPhysicsSetting* setting = &physics->settings[0];
	strcpy(setting->id, "S");
	setting->inputCount = 1;
	setting->outputCount = 1;
	setting->vertexCount = 2;
	setting->inputs = (n25dPhysicsInput*)calloc(1, sizeof(*setting->inputs));
	setting->outputs = (n25dPhysicsOutput*)calloc(1, sizeof(*setting->outputs));
	setting->vertices = (n25dPhysicsVertex*)calloc(2, sizeof(*setting->vertices));
	if (setting->inputs == NULL || setting->outputs == NULL || setting->vertices == NULL)
		goto fail;
	strcpy(setting->inputs[0].id, "NPARAM_INPUT");
	setting->inputs[0].weight = 100.0;
	setting->inputs[0].type = N25D_PHYSICS_X;
	strcpy(setting->outputs[0].id, "NPARAM_OUTPUT");
	setting->outputs[0].vertexIndex = 1;
	setting->outputs[0].scale = 1.0;
	setting->outputs[0].weight = outputWeight;
	setting->outputs[0].type = N25D_PHYSICS_ANGLE;
	setting->vertices[1].position.y = 1.0;
	setting->vertices[0].mobility = 1.0;
	setting->vertices[0].delay = 1.0;
	setting->vertices[1].mobility = 1.0;
	setting->vertices[1].delay = 1.0;
	setting->vertices[1].radius = 1.0;
	setting->normalizationPosition.minimum = -10.0;
	setting->normalizationPosition.maximum = 10.0;
	setting->normalizationAngle = setting->normalizationPosition;
	if (!n25dPhysicsValidate(physics))
		goto fail;
	return physics;

fail:
	n25dPhysicsFree(physics);
	free(physics);
	return NULL;
}

static n25dModel* make_model(const n25dPhysics* definition, int32_t withMotion,
	int32_t* inputOut, int32_t* outputOut, int32_t* motionOut)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	int32_t input, output, motion = -1;
	if (model == NULL)
		return NULL;
	if (n25dPartNew(model, n25dTexture_id(0), 0.0f, 0.0f, 10.0f, 10.0f) != 0)
		goto fail;
	input = n25dModelParamNew(model, "NPARAM_INPUT", 12, 0.0f, -1.0f, 1.0f);
	output = n25dModelParamNew(model, "NPARAM_OUTPUT", 13, 0.0f, -1.0f, 1.0f);
	if (input != 0 || output != 1 || n25dModelSetPhysics(model, definition) != 0)
		goto fail;
	//Exercise all three ordinary transform stages on the physics destination.
	n25dPartSetParamVertexPos(model, 0, output, 1, 0, 0.5f, 0.25f);
	n25dPartSetParamRotate(model, 0, output, 1, 0.5f);
	n25dPartSetAlphaParam(model, 0, output, 0.25f, 0.5f);
	if (withMotion)
	{
		int32_t inputCurve, outputCurve;
		motion = n25dModelMotionNew(model, "NMOTION_INSTANCE", 16);
		if (motion < 0)
			goto fail;
		inputCurve = n25dModelMotionAddCurve(model, motion, input);
		outputCurve = n25dModelMotionAddCurve(model, motion, output);
		if (inputCurve < 0 || outputCurve < 0 ||
			n25dModelMotionCurveAddKey(model, motion, inputCurve, 0.0f, 0.0f) != 0 ||
			n25dModelMotionCurveAddKey(model, motion, inputCurve, 1.0f, 1.0f) != 0 ||
			n25dModelMotionCurveAddKey(model, motion, outputCurve, 0.0f, 0.0f) != 0 ||
			n25dModelMotionCurveAddKey(model, motion, outputCurve, 1.0f, 0.0f) != 0)
			goto fail;
	}
	n25dModelApplyParams(model);
	if (inputOut != NULL) *inputOut = input;
	if (outputOut != NULL) *outputOut = output;
	if (motionOut != NULL) *motionOut = motion;
	return model;

fail:
	n25dModelFree(model);
	return NULL;
}

static n25dInstance* make_instance(const n25dPhysics* definition, int32_t withMotion,
	int32_t* inputOut, int32_t* outputOut, int32_t* motionOut)
{
	n25dModel* model = make_model(definition, withMotion, inputOut, outputOut, motionOut);
	n25dInstance* instance;
	if (model == NULL)
		return NULL;
	instance = n25dInstanceNew(model);
	if (instance == NULL)
		n25dModelFree(model);
	return instance;
}

static void set_input(n25dInstance* instance, int32_t input, float value)
{
	n25dModel* model = n25dInstanceGetModel(instance);
	n25dModelSetParam(model, input, value);
	n25dModelApplyParams(model);
}

static int32_t rename_param_for_test(n25dModel* model, int32_t paramID, const char* name)
{
	size_t len = strlen(name);
	char* copy = (char*)malloc(len + 1);
	if (copy == NULL)
		return 0;
	memcpy(copy, name, len + 1);
	free(model->nParam[paramID].name);
	model->nParam[paramID].name = copy;
	model->nParam[paramID].name_len = (int32_t)len;
	return 1;
}

static void test_native_steps_and_publication(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* instance = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	float initial = 0.0f, held = 0.0f, stepped = 0.0f;
	CHECK(definition != NULL && instance != NULL && model != NULL,
		"instance physics: native fixture created");
	if (definition == NULL || instance == NULL)
		goto done;
	CHECK(n25dInstancePhysicsSettingCount(instance) == 1 &&
		n25dInstancePhysicsVertexCount(instance) == 2,
		"instance physics: definition counts available without another handle");
	set_input(instance, 0, 1.0f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0,
		"instance physics: zero dt publishes without advancing");
	initial = n25dModelGetParamValue(model, 1);
	CHECK(NEAR(initial, 0.0, 1e-6), "instance physics: authored chain starts at zero angle");
	CHECK(n25dInstanceUpdatePhysics(instance, 1.0 / 60.0) == 0 &&
		NEAR(n25dModelGetParamValue(model, 1), initial, 1e-6),
		"instance physics: half step accumulates without a spring advance");
	held = n25dModelGetParamValue(model, 1);
	CHECK(n25dInstanceUpdatePhysics(instance, 1.0 / 60.0) == 0,
		"instance physics: second half step completes one fixed step");
	stepped = n25dModelGetParamValue(model, 1);
	CHECK(fabs(stepped) > 1e-5 && !NEAR(stepped, held, 1e-6),
		"instance physics: fixed step produces a composed output");
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		NEAR(n25dModelGetParamValue(model, 1), stepped, 1e-6),
		"instance physics: render-only publication holds the current springs");

 done:
	if (instance != NULL) n25dInstanceFree(instance); //Also frees the owned model.
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_fixed_step_determinism(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* whole = make_instance(definition, 0, NULL, NULL, NULL);
	n25dInstance* halves = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* wholeModel = whole != NULL ? n25dInstanceGetModel(whole) : NULL;
	n25dModel* halvesModel = halves != NULL ? n25dInstanceGetModel(halves) : NULL;
	CHECK(whole != NULL && halves != NULL, "instance physics: determinism fixtures created");
	if (whole == NULL || halves == NULL)
		goto done;
	set_input(whole, 0, 1.0f);
	set_input(halves, 0, 1.0f);
	CHECK(n25dInstanceUpdatePhysics(whole, 1.0 / 30.0) == 0 &&
		n25dInstanceUpdatePhysics(halves, 1.0 / 60.0) == 0 &&
		n25dInstanceUpdatePhysics(halves, 1.0 / 60.0) == 0,
		"instance physics: whole and accumulated half updates succeed");
	CHECK(NEAR(n25dModelGetParamValue(wholeModel, 1),
		n25dModelGetParamValue(halvesModel, 1), 1e-6),
		"instance physics: fixed steps are independent of host dt partitioning");
	CHECK(n25dInstanceUpdatePhysics(whole, 0.0) == 0 &&
		n25dInstanceUpdatePhysics(halves, 0.0) == 0 &&
		NEAR(n25dModelGetParamValue(wholeModel, 1),
			n25dModelGetParamValue(halvesModel, 1), 1e-6),
		"instance physics: output-only calls preserve deterministic state");
	{
		int32_t i;
		int32_t repeated = 1;
		for (i = 1; i < 24; i++)
			if (n25dInstanceUpdatePhysics(whole, 1.0 / 30.0) != 0 ||
				n25dInstanceUpdatePhysics(whole, 0.0) != 0)
				repeated = 0;
		for (i = 2; i < 48; i++)
			if (n25dInstanceUpdatePhysics(halves, 1.0 / 60.0) != 0 ||
				n25dInstanceUpdatePhysics(halves, 0.0) != 0)
				repeated = 0;
		CHECK(repeated, "instance physics: repeated fixed and half-step updates remain valid");
		CHECK(NEAR(n25dModelGetParamValue(wholeModel, 1),
			n25dModelGetParamValue(halvesModel, 1), 1e-6),
			"instance physics: 24 fixed steps equal 48 accumulated half steps");
	}

 done:
	if (whole != NULL) n25dInstanceFree(whole);
	if (halves != NULL) n25dInstanceFree(halves);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_weight_blending(void)
{
	n25dPhysics* weightedDefinition = make_definition(50.0);
	n25dPhysics* fullDefinition = make_definition(100.0);
	n25dInstance* weighted = make_instance(weightedDefinition, 0, NULL, NULL, NULL);
	n25dInstance* full = make_instance(fullDefinition, 0, NULL, NULL, NULL);
	n25dModel* weightedModel = weighted != NULL ? n25dInstanceGetModel(weighted) : NULL;
	n25dModel* fullModel = full != NULL ? n25dInstanceGetModel(full) : NULL;
	CHECK(weighted != NULL && full != NULL, "instance physics: weight fixtures created");
	if (weighted == NULL || full == NULL)
		goto done;
	set_input(weighted, 0, 1.0f);
	set_input(full, 0, 1.0f);
	n25dModelSetParam(weightedModel, 1, 0.25f);
	n25dModelSetParam(fullModel, 1, 0.25f);
	n25dModelApplyParams(weightedModel);
	n25dModelApplyParams(fullModel);
	CHECK(n25dInstanceCapturePhysicsBase(weighted) == 0 &&
		n25dInstanceCapturePhysicsBase(full) == 0,
		"instance physics: explicit base capture accepts raw output writes");
	CHECK(n25dInstanceUpdatePhysics(weighted, 1.0 / 30.0) == 0 &&
		n25dInstanceUpdatePhysics(full, 1.0 / 30.0) == 0,
		"instance physics: weighted and full-weight updates succeed");
	{
		float raw = n25dModelGetParamValue(fullModel, 1);
		float blended = n25dModelGetParamValue(weightedModel, 1);
		CHECK(fabs(raw) > 1e-5 && NEAR(blended, 0.5 * 0.25 + 0.5 * raw, 1e-5),
			"instance physics: Weight<100 blends from base, not prior output");
	}

 done:
	if (weighted != NULL) n25dInstanceFree(weighted);
	if (full != NULL) n25dInstanceFree(full);
	n25dPhysicsFree(weightedDefinition);
	n25dPhysicsFree(fullDefinition);
	free(weightedDefinition);
	free(fullDefinition);
}

static void test_motion_composition(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* instance = make_instance(definition, 1, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	int32_t motion = -1;
	float composed = 0.0f;
	CHECK(instance != NULL && model != NULL, "instance physics: motion fixture created");
	if (instance == NULL)
		goto done;
	motion = model->nMotionC > 0 ? 0 : -1;
	CHECK(motion == 0 && n25dInstancePlay(instance, motion) == 0,
		"instance physics: motion starts with physics attached");
	n25dInstanceUpdate(instance, 1.0f / 30.0f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0,
		"instance physics: composed update and explicit publication succeed");
	composed = n25dModelGetParamValue(model, 1);
	CHECK(fabs(composed) > 1e-5, "instance physics: motion excites native springs");
	n25dInstanceUpdateMotion(instance, 1.0f / 60.0f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		NEAR(n25dModelGetParamValue(model, 1), composed, 1e-6),
		"instance physics: motion output curve does not erase a non-step composition");
	{
		float vertices[6 * 9];
		float repeated[6 * 9];
		int32_t count = n25dGetTransformedVertexData(model, 0, vertices, 6 * 9);
		int32_t i;
		int32_t finite = count == 6 * 9;
		for (i = 0; finite && i < count; i++)
			finite = isfinite((double)vertices[i]);
		CHECK(finite, "instance physics: position rotation and alpha stages stay finite");
		n25dModelApplyParams(model);
		CHECK(n25dGetTransformedVertexData(model, 0, repeated, 6 * 9) == count &&
			(count <= 0 || memcmp(vertices, repeated, (size_t)count * sizeof(float)) == 0),
			"instance physics: repeated publication does not accumulate transform stages");
	}

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	n25dPhysicsFree(definition);
	free(definition);
}

static int32_t add_second_motion(n25dModel* model)
{
	static const char name[] = "NMOTION_SECOND";
	int32_t motion = n25dModelMotionNew(model, (char*)name, (int32_t)strlen(name));
	int32_t inputCurve, outputCurve;
	if (motion < 0)
		return -1;
	inputCurve = n25dModelMotionAddCurve(model, motion, 0);
	outputCurve = n25dModelMotionAddCurve(model, motion, 1);
	if (inputCurve < 0 || outputCurve < 0 ||
		n25dModelMotionCurveAddKey(model, motion, inputCurve, 0.0f, 1.0f) != 0 ||
		n25dModelMotionCurveAddKey(model, motion, inputCurve, 1.0f, 0.0f) != 0 ||
		n25dModelMotionCurveAddKey(model, motion, outputCurve, 0.0f, 0.0f) != 0 ||
		n25dModelMotionCurveAddKey(model, motion, outputCurve, 1.0f, 1.0f) != 0)
		return -1;
	return motion;
}

static void test_motion_transitions(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* instance = make_instance(definition, 1, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	int32_t second = model != NULL ? add_second_motion(model) : -1;
	int32_t i;
	CHECK(instance != NULL && second >= 0, "instance physics: transition fixture created");
	if (instance == NULL || second < 0)
		goto done;
	CHECK(n25dInstancePlay(instance, 0) == 0 &&
		n25dInstanceCrossfade(instance, second, 0.5f) == 0,
		"instance physics: crossfade starts with physics attached");
	n25dInstanceUpdate(instance, 0.25f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		NEAR(n25dModelGetParamValue(model, 0), 0.5f, 1e-4f),
		"instance physics: crossfade preserves the motion blend");
	n25dInstanceUpdate(instance, 0.25f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0,
		"instance physics: crossfade completes before fade-out");
	CHECK(n25dInstanceFadeOut(instance, 0.25f) == 0,
		"instance physics: fade-out starts after crossfade");
	n25dInstanceUpdate(instance, 0.25f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0,
		"instance physics: fade-out and physics complete safely");
	for (i = 0; i < model->nParamC; i++)
		CHECK(isfinite((double)n25dModelGetParamValue(model, i)),
			"instance physics: transition parameters remain finite");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_independent_instances(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* first = make_instance(definition, 0, NULL, NULL, NULL);
	n25dInstance* second = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* firstModel = first != NULL ? n25dInstanceGetModel(first) : NULL;
	n25dModel* secondModel = second != NULL ? n25dInstanceGetModel(second) : NULL;
	float secondBefore = 0.0f;
	CHECK(first != NULL && second != NULL && firstModel != secondModel,
		"instance physics: independent model/state fixtures created");
	if (first == NULL || second == NULL)
		goto done;
	set_input(first, 0, 1.0f);
	set_input(second, 0, 1.0f);
	CHECK(n25dInstanceUpdatePhysics(first, 1.0 / 30.0) == 0,
		"instance physics: first character advances");
	secondBefore = n25dModelGetParamValue(secondModel, 1);
	CHECK(fabs(n25dModelGetParamValue(firstModel, 1)) > 1e-5 &&
		NEAR(n25dModelGetParamValue(secondModel, 1), secondBefore, 1e-6),
		"instance physics: advancing one character leaves the other untouched");
	CHECK(n25dInstanceUpdatePhysics(second, 1.0 / 60.0) == 0 &&
		n25dInstanceUpdatePhysics(second, 1.0 / 60.0) == 0 &&
		NEAR(n25dModelGetParamValue(firstModel, 1),
			n25dModelGetParamValue(secondModel, 1), 1e-6),
		"instance physics: independent accumulators produce the same fixed-step state");
	set_input(second, 0, -1.0f);
	CHECK(n25dInstanceUpdatePhysics(second, 1.0 / 30.0) == 0 &&
		!NEAR(n25dModelGetParamValue(firstModel, 1),
			n25dModelGetParamValue(secondModel, 1), 1e-6),
		"instance physics: different inputs retain different spring results");

 done:
	if (first != NULL) n25dInstanceFree(first);
	if (second != NULL) n25dInstanceFree(second);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_reset_and_invalid_updates(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* instance = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	float before = 0.0f;
	CHECK(definition != NULL && instance != NULL, "instance physics: reset fixture created");
	if (definition == NULL || instance == NULL)
		goto done;
	set_input(instance, 0, 1.0f);
	CHECK(n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) == 0,
		"instance physics: reset fixture advances");
	before = n25dModelGetParamValue(model, 1);
	CHECK(n25dInstanceUpdatePhysics(instance, -1.0) == -1 &&
		n25dInstanceUpdatePhysics(instance, (double)NAN) == -1 &&
		n25dInstanceUpdatePhysics(instance, (double)INFINITY) == -1 &&
		NEAR(n25dModelGetParamValue(model, 1), before, 1e-6),
		"instance physics: invalid dt is rejected without changing the bus");
	CHECK(n25dInstanceUpdatePhysics(instance, 2.0) == 0 &&
		isfinite((double)n25dModelGetParamValue(model, 1)),
		"instance physics: large host dt uses the bounded fixed-step accumulator");
	CHECK(n25dModelSetPhysics(model, NULL) == 0 &&
		n25dInstanceUpdatePhysics(instance, 0.0) == -1 &&
		n25dInstancePhysicsSettingCount(instance) == 0 &&
		n25dInstanceResetPhysics(instance) == 0 &&
		n25dInstanceCapturePhysicsBase(instance) == 0 &&
		n25dInstanceRestorePhysicsBase(instance) == 0,
		"instance physics: definition removal is safe before reset");
	CHECK(n25dModelSetPhysics(model, definition) == 0 &&
		n25dInstanceResetPhysics(instance) == 0 &&
		n25dInstancePhysicsSettingCount(instance) == 1 &&
		n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) == 0,
		"instance physics: reset re-reads a replacement definition");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else n25dModelFree(model);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_constructor_failure_ownership(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dModel* model = NULL;
	n25dInstance* instance = NULL;
	CHECK(definition != NULL, "instance physics: failure fixture definition created");
	if (definition == NULL)
		goto done;
	strcpy(definition->settings[0].inputs[0].id, "NPARAM_MISSING");
	model = make_model(definition, 0, NULL, NULL, NULL);
	CHECK(model != NULL && n25dModelGetPhysics(model) != NULL,
		"instance physics: unresolved-ID model created");
	if (model == NULL)
		goto done;
	instance = n25dInstanceNew(model);
	CHECK(instance == NULL, "instance physics: constructor rejects unresolved IDs");
	//Construction failure leaves ownership with the caller; no instance free is
	//performed here, so this also checks the failure-path model contract.

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else n25dModelFree(model);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_restore_same_value_write(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* instance = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	float published = 0.0f;
	float actual = 0.0f;
	CHECK(definition != NULL && instance != NULL,
		"instance physics: same-value regression fixture created");
	if (definition == NULL || instance == NULL)
		goto done;
	set_input(instance, 0, 1.0f);
	n25dModelSetParam(model, 1, 0.25f);
	n25dModelApplyParams(model);
	if (n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0)
	{
		CHECK(0, "instance physics: same-value initial update succeeds");
		goto done;
	}
	published = n25dModelGetParamValue(model, 1);
	CHECK(fabs((double)published) > 1e-6 &&
		fabs((double)published - 0.25) > 1e-6,
		"instance physics: same-value fixture separates base and publication");
	if (n25dInstanceRestorePhysicsBase(instance) != 0 ||
		!NEAR(n25dModelGetParamValue(model, 1), 0.25f, 1e-6))
	{
		CHECK(0, "instance physics: RestorePhysicsBase restores authored output base");
		goto done;
	}
	//Write the old published value after restoring the base. SyncBase must
	//recognize this raw write even though it equals the previous publication.
	n25dModelSetParam(model, 1, published);
	n25dModelApplyParams(model);
	if (n25dInstanceUpdatePhysics(instance, 0.0) != 0)
	{
		CHECK(0, "instance physics: same-value output update succeeds");
		goto done;
	}
	actual = n25dModelGetParamValue(model, 1);
	//The fixture starts with base=0.25, raw=-1 and Weight=50. The raw write
	//makes the old publication P the new base, so output is 0.5*P + 0.5*(-1).
	CHECK(NEAR(actual, 0.5 * (double)published - 0.5, 1e-5),
		"instance physics: RestorePhysicsBase preserves raw same-value write");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_capture_same_value_calm(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* actual = make_instance(definition, 0, NULL, NULL, NULL);
	n25dInstance* expected = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* actualModel = actual != NULL ? n25dInstanceGetModel(actual) : NULL;
	n25dModel* expectedModel = expected != NULL ? n25dInstanceGetModel(expected) : NULL;
	n25dInstance* pair[2] = { actual, expected };
	n25dPhysicsDeadzoneConfig config;
	float stale[6 * 9], recomputed[6 * 9], reference[6 * 9];
	float published = 0.0f, actualOutput = 0.0f, expectedOutput = 0.0f;
	int32_t staleCount, recomputedCount, referenceCount;
	int32_t i, j, ok = 1, changed = 0, same = 1;

	CHECK(definition != NULL && actual != NULL && expected != NULL,
		"instance physics: calm capture fixtures created");
	if (definition == NULL || actual == NULL || expected == NULL)
		goto done;
	n25dPhysicsDeadzoneDefault(&config);
	config.dwell = N25D_INSTANCE_PHYSICS_STEP;
	for (i = 0; i < 2; i++)
	{
		n25dModel* model = n25dInstanceGetModel(pair[i]);
		if (n25dInstanceSetPhysicsDeadzone(pair[i], &config) != 0)
			ok = 0;
		set_input(pair[i], 0, 1.0f);
		n25dModelSetParam(model, 1, 0.25f);
		n25dModelApplyParams(model);
		if (n25dInstanceCapturePhysicsBase(pair[i]) != 0)
			ok = 0;
	}
	for (i = 0; i < 16 &&
		(n25dInstancePhysicsChainCalm(actual, 0) != 1 ||
		 n25dInstancePhysicsChainCalm(expected, 0) != 1); i++)
	{
		if (n25dInstanceUpdatePhysics(actual, N25D_INSTANCE_PHYSICS_STEP) != 0 ||
			n25dInstanceUpdatePhysics(expected, N25D_INSTANCE_PHYSICS_STEP) != 0)
		{
			ok = 0;
			break;
		}
	}
	published = n25dModelGetParamValue(actualModel, 1);
	if (!ok || n25dInstancePhysicsChainCalm(actual, 0) != 1 ||
		n25dInstancePhysicsChainCalm(expected, 0) != 1 ||
		fabs((double)published - 0.25) < 1e-4 ||
		!NEAR(published, n25dModelGetParamValue(expectedModel, 1), 1e-6))
	{
		CHECK(0, "instance physics: calm capture fixture separates base and publication");
		goto done;
	}
	//A further fixed step must not move a calm spring or its publication.
	if (n25dInstanceUpdatePhysics(actual, N25D_INSTANCE_PHYSICS_STEP) != 0 ||
		n25dInstanceUpdatePhysics(expected, N25D_INSTANCE_PHYSICS_STEP) != 0 ||
		!NEAR(published, n25dModelGetParamValue(actualModel, 1), 1e-6))
	{
		CHECK(0, "instance physics: calm capture fixture keeps springs frozen");
		goto done;
	}
	//Both writers repeat the published value. The expected instance additionally
	//restores its captured base, which explicitly requests the reference publish.
	for (i = 0; i < 2; i++)
	{
		n25dModel* model = n25dInstanceGetModel(pair[i]);
		n25dModelSetParam(model, 1, published);
		n25dModelApplyParams(model);
		if (n25dInstanceCapturePhysicsBase(pair[i]) != 0)
			ok = 0;
	}
	if (n25dInstanceRestorePhysicsBase(expected) != 0)
		ok = 0;
	staleCount = n25dGetTransformedVertexData(actualModel, 0, stale, 6 * 9);
	if (n25dInstanceUpdatePhysics(actual, 0.0) != 0 ||
		n25dInstanceUpdatePhysics(expected, 0.0) != 0)
		ok = 0;
	recomputedCount = n25dGetTransformedVertexData(actualModel, 0, recomputed, 6 * 9);
	referenceCount = n25dGetTransformedVertexData(expectedModel, 0, reference, 6 * 9);
	actualOutput = n25dModelGetParamValue(actualModel, 1);
	expectedOutput = n25dModelGetParamValue(expectedModel, 1);
	if (staleCount != 6 * 9 || recomputedCount != staleCount || referenceCount != staleCount)
		ok = 0;
	for (j = 0; ok && j < staleCount; j++)
	{
		if (!NEAR(stale[j], recomputed[j], 1e-6))
			changed = 1;
		if (!NEAR(recomputed[j], reference[j], 1e-5))
			same = 0;
	}
	CHECK(ok && changed && same &&
		!NEAR(actualOutput, published, 1e-5) &&
		NEAR(actualOutput, expectedOutput, 1e-6) &&
		n25dInstancePhysicsChainCalm(actual, 0) == 1,
		"instance physics: CaptureBase republishes calm output and transforms from new base");

 done:
	if (actual != NULL) n25dInstanceFree(actual);
	if (expected != NULL) n25dInstanceFree(expected);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_update_equivalence(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* separate = make_instance(definition, 1, NULL, NULL, NULL);
	n25dInstance* combined = make_instance(definition, 1, NULL, NULL, NULL);
	n25dModel* separateModel = separate != NULL ? n25dInstanceGetModel(separate) : NULL;
	n25dModel* combinedModel = combined != NULL ? n25dInstanceGetModel(combined) : NULL;
	float dt = 1.0f / 30.0f;
	int32_t frame, p, ok = 1;
	CHECK(definition != NULL && separate != NULL && combined != NULL,
		"instance physics: independent update fixtures created");
	if (definition == NULL || separate == NULL || combined == NULL)
		goto done;
	if (n25dInstancePlay(separate, 0) != 0 || n25dInstancePlay(combined, 0) != 0)
	{
		CHECK(0, "instance physics: independent update motions start");
		goto done;
	}
	for (frame = 0; frame < 4; frame++)
	{
		float separateVertices[6 * 9], combinedVertices[6 * 9];
		int32_t separateCount, combinedCount, i;
		n25dInstanceUpdateMotion(separate, dt);
		if (n25dInstanceUpdatePhysics(separate, (double)dt) != 0)
			ok = 0;
		n25dInstanceUpdate(combined, dt);
		for (p = 0; p < 2; p++)
			if (!NEAR(n25dModelGetParamValue(separateModel, p),
				n25dModelGetParamValue(combinedModel, p), 1e-6))
				ok = 0;
		separateCount = n25dGetTransformedVertexData(separateModel, 0,
			separateVertices, 6 * 9);
		combinedCount = n25dGetTransformedVertexData(combinedModel, 0,
			combinedVertices, 6 * 9);
		if (separateCount != 6 * 9 || combinedCount != 6 * 9)
		{
			ok = 0;
			continue;
		}
		for (i = 0; i < separateCount; i++)
			if (!NEAR(separateVertices[i], combinedVertices[i], 1e-5))
				ok = 0;
	}
	CHECK(ok &&
		fabs((double)n25dModelGetParamValue(separateModel, 0)) > 1e-5 &&
		fabs((double)n25dModelGetParamValue(separateModel, 1)) > 1e-5 &&
		fabs((double)n25dModelGetParamValue(combinedModel, 1)) > 1e-5,
		"instance physics: independent updates equal combined nonzero updates");

 done:
	if (separate != NULL) n25dInstanceFree(separate);
	if (combined != NULL) n25dInstanceFree(combined);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_reset_preserves_base(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dPhysics* replacement = make_definition(100.0);
	int32_t mode;
	CHECK(definition != NULL && replacement != NULL,
		"instance physics: reset base fixtures created");
	if (definition == NULL || replacement == NULL)
		goto done;
	//The replacement owns the appended destination instead of the old weighted
	//output. Reset must synchronize with the old map before adopting this one.
	strcpy(replacement->settings[0].outputs[0].id, "NPARAM_EXTRA");
	for (mode = 0; mode < 2; mode++)
	{
		n25dInstance* instance = make_instance(definition, 0, NULL, NULL, NULL);
		n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
		float published = 0.0f;
		int32_t mode_ok = 1;
		if (instance == NULL)
		{
			CHECK(0, "instance physics: reset base instance created");
			continue;
		}
		set_input(instance, 0, 1.0f);
		n25dModelSetParam(model, 1, 0.25f);
		n25dModelApplyParams(model);
		if (n25dInstanceCapturePhysicsBase(instance) != 0 ||
			n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0)
			mode_ok = 0;
		published = n25dModelGetParamValue(model, 1);
		if (fabs((double)published - 0.25) <= 1e-5 ||
			n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.375f, -1.0f, 1.0f) != 2)
			mode_ok = 0;
		if (mode == 0)
		{
			if (n25dModelSetPhysics(model, replacement) != 0 ||
				n25dInstanceResetPhysics(instance) != 0 ||
				n25dInstancePhysicsSettingCount(instance) != 1)
				mode_ok = 0;
		}
		else
		{
			if (n25dModelSetPhysics(model, NULL) != 0 ||
				n25dInstanceResetPhysics(instance) != 0 ||
				n25dInstancePhysicsSettingCount(instance) != 0)
				mode_ok = 0;
		}
		if (n25dInstanceRestorePhysicsBase(instance) != 0 ||
			!NEAR(n25dModelGetParamValue(model, 1), 0.25f, 1e-6) ||
			!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6))
			mode_ok = 0;
		if (mode == 0 && n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0)
			mode_ok = 0;
		if (mode == 1 && n25dInstanceUpdatePhysics(instance, 0.0) != -1)
			mode_ok = 0;
		CHECK(mode_ok, mode == 0 ?
			"instance physics: appended-param replacement reset preserves weighted old base" :
			"instance physics: appended-param removal reset preserves weighted old base");
		n25dInstanceFree(instance);
	}

 done:
	n25dPhysicsFree(definition);
	n25dPhysicsFree(replacement);
	free(definition);
	free(replacement);
}

static void test_state_lifecycle(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dPhysicsState state = { 0 };
	char msg[256];
	CHECK(definition != NULL, "instance physics: state lifecycle fixture created");
	if (definition == NULL)
		goto done;
	CHECK(n25dPhysicsStateInit(&state, definition, msg, sizeof(msg)) == 0 &&
		state.springs != NULL && state.count == 2,
		"instance physics: zero-initialized state initializes");
	CHECK(n25dPhysicsStateInit(&state, definition, msg, sizeof(msg)) != 0 &&
		state.count == 2,
		"instance physics: initialized state is rejected without loss");
	n25dPhysicsStateFree(&state);
	CHECK(state.springs == NULL && state.count == 0 && state.layoutHash == 0,
		"instance physics: state free clears all fields");
	n25dPhysicsStateFree(&state);
	CHECK(n25dPhysicsStateInit(&state, definition, msg, sizeof(msg)) == 0 &&
		state.count == 2,
		"instance physics: freed state can be initialized again");

 done:
	n25dPhysicsStateFree(&state);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_constructor_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t completed = 0;
	for (at = 0; at < 32 && !completed; at++)
	{
		n25dModel* model;
		n25dInstance* instance;
		int32_t injected, malloc_injected, calloc_injected;
		alloc_disarm();
		model = make_model(definition, 0, NULL, NULL, NULL);
		if (model == NULL)
		{
			ok = 0;
			break;
		}
		alloc_arm(at);
		instance = n25dInstanceNew(model);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			if (instance != NULL || n25dModelGetParamCount(model) != 2)
				ok = 0;
		}
		else
		{
			if (instance == NULL)
				ok = 0;
			completed = 1;
		}
		if (instance != NULL) n25dInstanceFree(instance);
		else n25dModelFree(model);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && completed,
		"instance physics: constructor OOM preserves ownership and cleanup");
}

static void test_update_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t completed = 0;
	for (at = 0; at < 40 && !completed; at++)
	{
		n25dInstance* instance;
		n25dModel* model;
		float before[2];
		int32_t injected, malloc_injected, calloc_injected, rc, p;
		alloc_disarm();
		instance = make_instance(definition, 0, NULL, NULL, NULL);
		if (instance == NULL)
		{
			ok = 0;
			break;
		}
		model = n25dInstanceGetModel(instance);
		set_input(instance, 0, 1.0f);
		n25dModelSetParam(model, 1, 0.25f);
		n25dModelApplyParams(model);
		if (n25dInstanceCapturePhysicsBase(instance) != 0 ||
			n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0)
		{
			ok = 0;
			n25dInstanceFree(instance);
			break;
		}
		for (p = 0; p < 2; p++)
			before[p] = n25dModelGetParamValue(model, p);
		alloc_arm(at);
		rc = n25dInstanceUpdatePhysics(instance, 1.0 / 30.0);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			if (rc != -1)
				ok = 0;
			for (p = 0; p < 2; p++)
				if (n25dModelGetParamValue(model, p) != before[p])
					ok = 0;
			//A failed update is atomic and the instance remains freeable/retryable.
			if (n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0)
				ok = 0;
		}
		else
		{
			if (rc != 0)
				ok = 0;
			completed = 1;
		}
		n25dInstanceFree(instance);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && completed,
		"instance physics: update OOM is atomic and freeable");
}

static void test_reset_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t saw_retained = 0, completed = 0;
	for (at = 0; at < 32 && !completed; at++)
	{
		n25dInstance* instance;
		n25dModel* model;
		float before[3];
		int32_t injected, malloc_injected, calloc_injected, rc, p;
		alloc_disarm();
		instance = make_instance(definition, 0, NULL, NULL, NULL);
		if (instance == NULL)
		{
			ok = 0;
			break;
		}
		model = n25dInstanceGetModel(instance);
		set_input(instance, 0, 1.0f);
		n25dModelSetParam(model, 1, 0.25f);
		n25dModelApplyParams(model);
		if (n25dInstanceCapturePhysicsBase(instance) != 0 ||
			n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0 ||
			n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.0f, -1.0f, 1.0f) != 2)
		{
			ok = 0;
			n25dInstanceFree(instance);
			break;
		}
		for (p = 0; p < 3; p++)
			before[p] = n25dModelGetParamValue(model, p);
		//Growing the bus makes reset synchronize snapshots before re-init, so
		//early OOM also covers the retained-state path.
		alloc_arm(at);
		rc = n25dInstanceResetPhysics(instance);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			if (n25dInstancePhysicsSettingCount(instance) == 1)
				saw_retained = 1;
			if (rc != -1 || n25dInstancePhysicsSettingCount(instance) != 1)
				ok = 0;
			for (p = 0; p < 3; p++)
				if (n25dModelGetParamValue(model, p) != before[p])
					ok = 0;
			//Retry directly from the preserved publication, then verify that the
			//original non-physics base and a usable instance remain available.
			if (n25dInstanceResetPhysics(instance) != 0 ||
				n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0 ||
				n25dInstanceRestorePhysicsBase(instance) != 0 ||
				!NEAR(n25dModelGetParamValue(model, 1), 0.25f, 1e-6))
				ok = 0;
		}
		else
		{
			if (rc != 0 || n25dInstanceRestorePhysicsBase(instance) != 0 ||
				!NEAR(n25dModelGetParamValue(model, 1), 0.25f, 1e-6))
				ok = 0;
			completed = 1;
		}
		n25dInstanceFree(instance);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && saw_retained && completed,
		"instance physics: reset OOM preserves publication, base, and retry state");
}

static void test_motion_sample_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t completed = 0;
	for (at = 0; at < 16 && !completed; at++)
	{
		n25dInstance* instance;
		n25dModel* model;
		float before_input, before_output;
		int32_t injected, malloc_injected, calloc_injected, rc;
		alloc_disarm();
		instance = make_instance(definition, 1, NULL, NULL, NULL);
		if (instance == NULL)
		{
			ok = 0;
			break;
		}
		model = n25dInstanceGetModel(instance);
		if (n25dInstancePlay(instance, 0) != 0 ||
			n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.375f, -1.0f, 1.0f) != 2)
		{
			ok = 0;
			n25dInstanceFree(instance);
			break;
		}
		before_input = n25dModelGetParamValue(model, 0);
		before_output = n25dModelGetParamValue(model, 1);
		//Seek samples after the bus grows. Every injected snapshot allocation
		//must reject the sample; an identical seek then retries successfully.
		alloc_arm(at);
		rc = n25dInstanceSeek(instance, 0.25f);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			if (rc != -1 || n25dModelGetParamValue(model, 0) != before_input ||
				n25dModelGetParamValue(model, 1) != before_output)
				ok = 0;
			rc = n25dInstanceSeek(instance, 0.25f);
		}
		else
		{
			if (rc != 0)
				ok = 0;
			completed = 1;
		}
		if (rc != 0 || !NEAR(n25dModelGetParamValue(model, 0), 0.25f, 1e-6) ||
			!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6) ||
			n25dInstanceUpdatePhysics(instance, 0.0) != 0)
			ok = 0;
		n25dInstanceFree(instance);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && completed,
		"instance physics: motion sample OOM rejects and retries after parameter growth");
}

static void test_queue_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t completed = 0;
	for (at = 0; at < 16 && !completed; at++)
	{
		n25dInstance* instance;
		n25dModel* model;
		float before[3];
		int32_t injected, malloc_injected, calloc_injected, rc, p;
		alloc_disarm();
		instance = make_instance(definition, 1, NULL, NULL, NULL);
		if (instance == NULL)
		{
			ok = 0;
			break;
		}
		model = n25dInstanceGetModel(instance);
		set_input(instance, 0, 0.25f);
		if (n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.375f, -1.0f, 1.0f) != 2)
		{
			ok = 0;
			n25dInstanceFree(instance);
			break;
		}
		for (p = 0; p < 3; p++)
			before[p] = n25dModelGetParamValue(model, p);
		//The idle start needs to grow all three physics snapshots. A failed
		//call must not consume the entry; retrying the same call starts once.
		alloc_arm(at);
		rc = n25dInstanceQueue(instance, 0);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			if (rc != -1)
				ok = 0;
			for (p = 0; p < 3; p++)
				if (n25dModelGetParamValue(model, p) != before[p])
					ok = 0;
			if (n25dInstanceQueue(instance, 0) != 0)
				ok = 0;
		}
		else
		{
			if (rc != 0)
				ok = 0;
			completed = 1;
		}
		//A duplicated retry would restart at time zero when the first motion
		//completes; one start advances halfway and then holds the final value.
		n25dInstanceUpdateMotion(instance, 0.5f);
		if (!NEAR(n25dModelGetParamValue(model, 0), 0.5f, 1e-5))
			ok = 0;
		n25dInstanceUpdateMotion(instance, 0.5f);
		if (!NEAR(n25dModelGetParamValue(model, 0), 1.0f, 1e-5) ||
			!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6) ||
			n25dInstanceUpdatePhysics(instance, 0.0) != 0)
			ok = 0;
		n25dInstanceFree(instance);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && completed,
		"instance physics: idle queue OOM is retryable without duplication");
}

//Leave a nonzero physics publication distinct from its authored output base,
//then append a parameter so the next motion/blend must grow both snapshot sets.
static int32_t prepare_published_growth(n25dInstance* instance)
{
	n25dModel* model = n25dInstanceGetModel(instance);
	float published;
	if (model == NULL)
		return 0;
	set_input(instance, 0, 1.0f);
	n25dModelSetParam(model, 1, 0.25f);
	n25dModelApplyParams(model);
	if (n25dInstanceCapturePhysicsBase(instance) != 0 ||
		n25dInstanceUpdatePhysics(instance, 1.0 / 30.0) != 0)
		return 0;
	published = n25dModelGetParamValue(model, 1);
	if (fabs((double)published) <= 1e-5 ||
		fabs((double)published - 0.25) <= 1e-5)
		return 0;
	return n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.375f, -1.0f, 1.0f) == 2;
}

static void test_transition_blend_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t saw_realloc = 0, completed = 0;
	for (at = 0; at < 16 && !completed; at++)
	{
		n25dInstance* instance;
		n25dModel* model;
		float before[3];
		int32_t injected, malloc_injected, calloc_injected, realloc_injected, p;
		alloc_disarm();
		instance = make_instance(definition, 1, NULL, NULL, NULL);
		if (instance == NULL)
		{
			ok = 0;
			break;
		}
		model = n25dInstanceGetModel(instance);
		if (add_second_motion(model) != 1 || n25dInstancePlay(instance, 0) != 0 ||
			n25dInstanceSeek(instance, 0.25f) != 0 ||
			n25dInstanceCrossfade(instance, 1, 0.5f) != 0 ||
			n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.375f, -1.0f, 1.0f) != 2)
		{
			ok = 0;
			n25dInstanceFree(instance);
			break;
		}
		for (p = 0; p < 3; p++)
			before[p] = n25dModelGetParamValue(model, p);
		//Finish an existing crossfade after both snapshot arrays need growth.
		//A failed blend must not complete the transition or consume its clocks.
		alloc_arm(at);
		n25dInstanceUpdateMotion(instance, 0.5f);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		realloc_injected = alloc_realloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			saw_realloc |= realloc_injected;
			for (p = 0; p < 3; p++)
				if (n25dModelGetParamValue(model, p) != before[p])
					ok = 0;
			//A new fade is rejected while the failed transition is still active.
			if (n25dInstanceFade(instance, 0.0f) != -1)
				ok = 0;
			//Replaying the same dt must reproduce the completed blend exactly.
			n25dInstanceUpdateMotion(instance, 0.5f);
		}
		else
			completed = 1;
		if (!NEAR(n25dModelGetParamValue(model, 0), 0.5f, 1e-5) ||
			!NEAR(n25dModelGetParamValue(model, 1), 0.5f, 1e-5) ||
			!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6) ||
			n25dInstanceUpdatePhysics(instance, 0.0) != 0)
			ok = 0;
		n25dInstanceFree(instance);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && saw_realloc && completed,
		"instance physics: transition blend OOM retains state and retries after growth");
}

static n25dInstance* make_combined_update_oom_instance(const n25dPhysics* definition)
{
	n25dInstance* instance = make_instance(definition, 1, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	if (instance == NULL)
		return NULL;
	if (add_second_motion(model) != 1 || n25dInstancePlay(instance, 0) != 0 ||
		n25dInstanceSeek(instance, 0.25f) != 0 ||
		n25dInstanceCrossfade(instance, 1, 0.5f) != 0 ||
		n25dModelParamNew(model, "NPARAM_EXTRA", 12, 0.375f, -1.0f, 1.0f) != 2)
	{
		n25dInstanceFree(instance);
		return NULL;
	}
	return instance;
}

static void test_combined_update_oom(const n25dPhysics* definition)
{
	n25dInstance* instance = NULL;
	n25dInstance* reference = NULL;
	n25dModel* model;
	n25dModel* referenceModel;
	float before[3];
	float failed_output;
	float dt = 0.5f;
	int32_t ok = 1, injected, realloc_injected, p;
	alloc_disarm();
	instance = make_combined_update_oom_instance(definition);
	reference = make_combined_update_oom_instance(definition);
	CHECK(instance != NULL && reference != NULL,
		"instance physics: combined update OOM fixtures created");
	if (instance == NULL || reference == NULL)
	{
		ok = 0;
		goto done;
	}
	model = n25dInstanceGetModel(instance);
	referenceModel = n25dInstanceGetModel(reference);
	for (p = 0; p < 3; p++)
		before[p] = n25dModelGetParamValue(model, p);
	//The first allocation grows the motion base. Its failure rolls back only
	//the blend; the combined call must still commit its independent physics step.
	alloc_arm(0);
	n25dInstanceUpdate(instance, dt);
	injected = alloc_failed;
	realloc_injected = alloc_realloc_failed;
	alloc_disarm();
	//The reference performs the physics half without a motion update. Matching
	//it proves that the failed blend did not discard the physics commit.
	if (!injected || !realloc_injected ||
		n25dInstanceUpdatePhysics(reference, (double)dt) != 0)
		ok = 0;
	for (p = 0; p < 3; p++)
		if (!NEAR(n25dModelGetParamValue(model, p),
			n25dModelGetParamValue(referenceModel, p), 1e-6))
			ok = 0;
	failed_output = n25dModelGetParamValue(model, 1);
	if (!NEAR(n25dModelGetParamValue(model, 0), before[0], 1e-6) ||
		!NEAR(n25dModelGetParamValue(model, 2), before[2], 1e-6) ||
		NEAR(failed_output, before[1], 1e-6))
		ok = 0;
	//Replay the same combined dt after the failure. The reference now performs
	//one motion update followed by physics, matching the retry's independent halves.
	n25dInstanceUpdate(instance, dt);
	n25dInstanceUpdateMotion(reference, dt);
	if (n25dInstanceUpdatePhysics(reference, (double)dt) != 0)
		ok = 0;
	for (p = 0; p < 3; p++)
		if (!NEAR(n25dModelGetParamValue(model, p),
			n25dModelGetParamValue(referenceModel, p), 1e-6))
			ok = 0;
	if (!NEAR(n25dModelGetParamValue(model, 0), 0.5f, 1e-5) ||
		NEAR(n25dModelGetParamValue(model, 1), failed_output, 1e-6) ||
		!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6))
		ok = 0;

 done:
	alloc_disarm();
	if (instance != NULL) n25dInstanceFree(instance);
	if (reference != NULL) n25dInstanceFree(reference);
	CHECK(ok, "instance physics: combined update OOM preserves physics commit and retry");
}

static void test_transition_publication_oom(const n25dPhysics* definition)
{
	int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
	int32_t saw_realloc = 0, completed = 0;
	for (at = 0; at < 16 && !completed; at++)
	{
		n25dInstance* instance;
		n25dModel* model;
		float before[3];
		int32_t injected, malloc_injected, calloc_injected, realloc_injected, p, rc;
		alloc_disarm();
		instance = make_instance(definition, 1, NULL, NULL, NULL);
		if (instance == NULL)
		{
			ok = 0;
			break;
		}
		model = n25dInstanceGetModel(instance);
		if (add_second_motion(model) != 1 || n25dInstancePlay(instance, 0) != 0 ||
			n25dInstanceSeek(instance, 0.25f) != 0 ||
			n25dInstanceCrossfade(instance, 1, 0.5f) != 0 ||
			!prepare_published_growth(instance))
		{
			ok = 0;
			n25dInstanceFree(instance);
			break;
		}
		for (p = 0; p < 3; p++)
			before[p] = n25dModelGetParamValue(model, p);
		//The active crossfade needs a new motion-base allocation and new physics
		//snapshots. Neither may restore the authored base before an allocation
		//failure has a chance to preserve the published bus.
		alloc_arm(at);
		rc = n25dInstanceSeek(instance, 0.25f);
		injected = alloc_failed;
		malloc_injected = alloc_malloc_failed;
		calloc_injected = alloc_calloc_failed;
		realloc_injected = alloc_realloc_failed;
		alloc_disarm();
		if (injected)
		{
			saw_failure = 1;
			saw_malloc |= malloc_injected;
			saw_calloc |= calloc_injected;
			saw_realloc |= realloc_injected;
			if (rc != -1)
				ok = 0;
			for (p = 0; p < 3; p++)
				if (n25dModelGetParamValue(model, p) != before[p])
					ok = 0;
			//The failed seek leaves the transition active; an identical seek
			//must retry the composition after the allocation succeeds.
			if (n25dInstanceFade(instance, 0.0f) != -1 ||
				n25dInstanceSeek(instance, 0.25f) != 0)
				ok = 0;
		}
		else
		{
			if (rc != 0)
				ok = 0;
			completed = 1;
		}
		if (n25dInstanceUpdatePhysics(instance, 0.0) != 0 ||
			!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6))
			ok = 0;
		n25dInstanceFree(instance);
	}
	alloc_disarm();
	CHECK(ok && saw_failure && saw_malloc && saw_calloc && saw_realloc && completed,
		"instance physics: transition blend OOM preserves nonzero publication and retries");
}

static void test_realloc_oom(const n25dPhysics* definition)
{
	n25dInstance* instance = make_instance(definition, 1, NULL, NULL, NULL);
	int32_t rc, injected, realloc_injected;
	CHECK(instance != NULL, "instance physics: realloc failure fixture created");
	if (instance == NULL)
		return;
	if (n25dInstancePlay(instance, 0) != 0)
	{
		CHECK(0, "instance physics: realloc failure motion starts");
		n25dInstanceFree(instance);
		return;
	}
	//Play does not allocate the motion base. Fade captures it, making the first
	//wrapped allocation a realloc and exercising the existing wrapper convention.
	alloc_arm(0);
	rc = n25dInstanceFade(instance, 0.5f);
	injected = alloc_failed;
	realloc_injected = alloc_realloc_failed;
	alloc_disarm();
	CHECK(injected && realloc_injected && rc == -1,
		"instance physics: realloc failure rejects motion base capture");
	CHECK(n25dInstanceFade(instance, 0.5f) == 0,
		"instance physics: motion base capture retries after realloc failure");
	n25dInstanceFree(instance);
}

static int32_t call_capture_transition(n25dInstance* instance, int32_t mode)
{
	if (mode == 0)
		return n25dInstanceFade(instance, 0.5f);
	if (mode == 1)
		return n25dInstanceFadeOut(instance, 0.5f);
	return n25dInstanceCrossfade(instance, 1, 0.5f);
}

static void test_capture_publication_oom(const n25dPhysics* definition)
{
	int32_t mode;
	for (mode = 0; mode < 3; mode++)
	{
		int32_t at, ok = 1, saw_failure = 0, saw_malloc = 0, saw_calloc = 0;
		int32_t saw_realloc = 0, completed = 0;
		for (at = 0; at < 16 && !completed; at++)
		{
			n25dInstance* instance;
			n25dModel* model;
			float before[3];
			int32_t injected, malloc_injected, calloc_injected, realloc_injected, p, rc;
			alloc_disarm();
			instance = make_instance(definition, 1, NULL, NULL, NULL);
			if (instance == NULL)
			{
				ok = 0;
				break;
			}
			model = n25dInstanceGetModel(instance);
			if ((mode == 2 && add_second_motion(model) != 1) ||
				n25dInstancePlay(instance, 0) != 0 || !prepare_published_growth(instance))
			{
				ok = 0;
				n25dInstanceFree(instance);
				break;
			}
			for (p = 0; p < 3; p++)
				before[p] = n25dModelGetParamValue(model, p);
			//Capture must reserve its motion base before restoring the physics
			//base. Every injected allocation failure must preserve this publication.
			alloc_arm(at);
			rc = call_capture_transition(instance, mode);
			injected = alloc_failed;
			malloc_injected = alloc_malloc_failed;
			calloc_injected = alloc_calloc_failed;
			realloc_injected = alloc_realloc_failed;
			alloc_disarm();
			if (injected)
			{
				saw_failure = 1;
				saw_malloc |= malloc_injected;
				saw_calloc |= calloc_injected;
				saw_realloc |= realloc_injected;
				if (rc != -1)
					ok = 0;
				for (p = 0; p < 3; p++)
					if (n25dModelGetParamValue(model, p) != before[p])
						ok = 0;
				if (call_capture_transition(instance, mode) != 0)
					ok = 0;
			}
			else
			{
				if (rc != 0)
					ok = 0;
				completed = 1;
			}
			n25dInstanceFree(instance);
		}
		alloc_disarm();
		CHECK(ok && saw_failure && saw_malloc && saw_calloc && saw_realloc && completed,
			mode == 0 ?
			"instance physics: fade capture OOM preserves publication and retries" :
			mode == 1 ?
			"instance physics: fade-out capture OOM preserves publication and retries" :
			"instance physics: crossfade capture OOM preserves publication and retries");
	}
}

static void test_reset_definition_oom(const n25dPhysics* definition)
{
	n25dPhysics* replacement = make_definition(100.0);
	int32_t mode;
	CHECK(replacement != NULL, "instance physics: reset definition OOM fixture created");
	if (replacement == NULL)
		return;
	strcpy(replacement->settings[0].outputs[0].id, "NPARAM_EXTRA");
	for (mode = 0; mode < 2; mode++)
	{
		int32_t at, ok = 1, saw_failure = 0, completed = 0;
		for (at = 0; at < 16 && !completed; at++)
		{
			n25dInstance* instance;
			n25dModel* model;
			float before[3];
			int32_t injected, rc, p;
			alloc_disarm();
			instance = make_instance(definition, 0, NULL, NULL, NULL);
			if (instance == NULL || !prepare_published_growth(instance))
			{
				ok = 0;
				if (instance != NULL) n25dInstanceFree(instance);
				break;
			}
			model = n25dInstanceGetModel(instance);
			if ((mode == 0 && n25dModelSetPhysics(model, replacement) != 0) ||
				(mode == 1 && n25dModelSetPhysics(model, NULL) != 0))
			{
				ok = 0;
				n25dInstanceFree(instance);
				break;
			}
			for (p = 0; p < 3; p++)
				before[p] = n25dModelGetParamValue(model, p);
			alloc_arm(at);
			rc = n25dInstanceResetPhysics(instance);
			injected = alloc_failed;
			alloc_disarm();
			if (injected)
			{
				saw_failure = 1;
				if (rc != -1)
					ok = 0;
				for (p = 0; p < 3; p++)
					if (n25dModelGetParamValue(model, p) != before[p])
						ok = 0;
				if (n25dInstanceResetPhysics(instance) != 0)
					ok = 0;
			}
			else
			{
				if (rc != 0)
					ok = 0;
				completed = 1;
			}
			if (n25dInstanceRestorePhysicsBase(instance) != 0 ||
				!NEAR(n25dModelGetParamValue(model, 1), 0.25f, 1e-6) ||
				!NEAR(n25dModelGetParamValue(model, 2), 0.375f, 1e-6))
				ok = 0;
			n25dInstanceFree(instance);
		}
		alloc_disarm();
		CHECK(ok && saw_failure && completed, mode == 0 ?
			"instance physics: replacement reset OOM preserves publication and retries" :
			"instance physics: removed reset OOM preserves publication and retries");
	}
	n25dPhysicsFree(replacement);
	free(replacement);
}

static void test_calm_allocation_fast_path(const n25dPhysics* definition);

static void test_allocation_failures(void)
{
	n25dPhysics* definition;
	alloc_disarm();
	definition = make_definition(50.0);
	CHECK(definition != NULL, "instance physics: OOM fixture definition created");
	if (definition == NULL)
		goto done;
	test_constructor_oom(definition);
	test_update_oom(definition);
	test_reset_oom(definition);
	test_reset_definition_oom(definition);
	test_motion_sample_oom(definition);
	test_queue_oom(definition);
	test_transition_blend_oom(definition);
	test_combined_update_oom(definition);
	test_transition_publication_oom(definition);
	test_realloc_oom(definition);
	test_capture_publication_oom(definition);
	test_calm_allocation_fast_path(definition);

 done:
	alloc_disarm();
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_calm_allocation_fast_path(const n25dPhysics* definition)
{
	n25dInstance* instance = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	n25dPhysicsDeadzoneConfig config;
	int32_t i, rc, serial, failed;
	CHECK(instance != NULL, "instance physics: calm allocation fixture created");
	if (instance == NULL)
		return;
	if (n25dModelParamNew(model, "NPARAM_UNUSED", 13, (float)NAN, 1.0f, -1.0f) != 2)
	{
		n25dInstanceFree(instance);
		return;
	}
	n25dPhysicsDeadzoneDefault(&config);
	config.dwell = N25D_INSTANCE_PHYSICS_STEP;
	if (n25dInstanceSetPhysicsDeadzone(instance, &config) != 0)
	{
		n25dInstanceFree(instance);
		return;
	}
	for (i = 0; i < 12 && n25dInstancePhysicsChainCalm(instance, 0) != 1; i++)
		if (n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP) != 0)
			break;
	alloc_disarm();
	alloc_arm(-1); //Count allocations without injecting a failure.
	rc = n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP);
	serial = alloc_serial;
	failed = alloc_failed;
	alloc_disarm();
	CHECK(n25dInstancePhysicsChainCalm(instance, 0) == 1 && rc == 0 &&
		isnan((double)n25dModelGetParamValue(model, 2)) && serial == 0 && !failed,
		"instance physics: calm update ignores an unreferenced NaN without allocations");
	n25dModelSetParam(model, 0, (float)NAN);
	n25dModelApplyParams(model);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == -1,
		"instance physics: referenced NaN validation still fails");
	n25dInstanceFree(instance);
}

static void test_referenced_nan_snapshot_validation(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dInstance* instance = make_instance(definition, 0, NULL, NULL, NULL);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	n25dPhysicsDeadzoneConfig config;
	int32_t i, ok = instance != NULL && model != NULL;
	CHECK(definition != NULL && instance != NULL,
		"instance physics: referenced NaN snapshot fixture created");
	if (!ok)
		goto done;
	if (n25dModelParamNew(model, "NPARAM_UNUSED", 13, (float)NAN, 1.0f, -1.0f) != 2)
	{
		ok = 0;
		goto done;
	}
	n25dPhysicsDeadzoneDefault(&config);
	config.dwell = N25D_INSTANCE_PHYSICS_STEP;
	if (n25dInstanceSetPhysicsDeadzone(instance, &config) != 0)
		ok = 0;
	for (i = 0; i < 12 && n25dInstancePhysicsChainCalm(instance, 0) != 1; i++)
		if (n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP) != 0)
			ok = 0;
	if (n25dInstanceUpdatePhysics(instance, 0.0) != 0)
		ok = 0;
	//The unused NaN has equal current/published/base snapshots. Rename the
	//parameters without changing the definition layout so it becomes referenced
	//while those snapshots still compare equal.
	if (!rename_param_for_test(model, 0, "NPARAM_OLD") ||
		!rename_param_for_test(model, 2, "NPARAM_INPUT"))
		ok = 0;
	CHECK(ok && n25dInstanceUpdatePhysics(instance, 0.0) == -1,
		"instance physics: referenced NaN validation survives equal snapshots");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else if (model != NULL) n25dModelFree(model);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_calm_base_value_validation(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dModel* model = make_model(definition, 0, NULL, NULL, NULL);
	n25dInstance* instance = NULL;
	n25dPhysicsDeadzoneConfig config;
	float baseValues[3];
	float savedMin;
	char msg[256];
	int32_t i, rc, serial, failed, ok = definition != NULL && model != NULL;
	CHECK(ok, "instance physics: calm base-value fixture created");
	if (!ok)
		goto done;
	if (n25dModelParamNew(model, "NPARAM_UNUSED", 13, 0.0f, -1.0f, 1.0f) != 2)
		ok = 0;
	instance = n25dInstanceNew(model);
	if (instance == NULL)
		ok = 0;
	if (!ok)
		goto done;
	n25dPhysicsDeadzoneDefault(&config);
	config.dwell = N25D_INSTANCE_PHYSICS_STEP;
	if (n25dInstanceSetPhysicsDeadzone(instance, &config) != 0)
		ok = 0;
	for (i = 0; i < 32 && n25dInstancePhysicsChainCalm(instance, 0) != 1; i++)
		if (n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP) != 0)
			ok = 0;
	//Capture an infinite output base, then restore it through finite metadata.
	//Publication clamps the visible value to the finite maximum while the saved
	//base remains infinite. The extra slot becomes the output during this pass.
	model->nParam[1].param_cur = (float)INFINITY;
	if (n25dInstanceCapturePhysicsBase(instance) != 0 ||
		!rename_param_for_test(model, 1, "NPARAM_OLD") ||
		!rename_param_for_test(model, 2, "NPARAM_OUTPUT") ||
		n25dInstanceRestorePhysicsBase(instance) != 0 ||
		n25dInstanceUpdatePhysics(instance, 0.0) != 0)
		ok = 0;
	for (i = 0; i < 32 && n25dInstancePhysicsChainCalm(instance, 0) != 1; i++)
		if (n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP) != 0)
			ok = 0;
	//Make the infinite base referenced without changing any snapshots. The
	//current published value is finite, so validating param_cur would miss it.
	if (!rename_param_for_test(model, 0, "NPARAM_OLD") ||
		!rename_param_for_test(model, 1, "NPARAM_INPUT"))
		ok = 0;
	alloc_disarm();
	alloc_arm(-1);
	rc = n25dInstanceUpdatePhysics(instance, 0.0);
	serial = alloc_serial;
	failed = alloc_failed;
	alloc_disarm();
	CHECK(ok && rc == -1 && serial == 0 && !failed &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1 &&
		n25dModelGetParamValue(model, 1) == 1.0f,
		"instance physics: calm validation rejects infinite saved base despite finite publication");
	if (ok && instance != NULL)
	{
		//A force change forces the allocating slow path over the same base bus.
		model->nPhysics.gravity.x = 0.001;
		CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == -1,
			"instance physics: slow path rejects the same infinite saved base");
		for (i = 0; i < 3; i++)
			baseValues[i] = n25dModelGetParamValue(model, i);
		baseValues[1] = (float)INFINITY;
		CHECK(n25dPhysicsValidateModelParams(n25dModelGetPhysics(model), model,
				baseValues, msg, sizeof(msg)) == -1 &&
			n25dPhysicsValidateModelParams(n25dModelGetPhysics(model), model,
				NULL, msg, sizeof(msg)) == 0,
			"instance physics: model validator honors supplied base values");
		savedMin = model->nParam[1].param_min;
		baseValues[1] = 1.0f;
		model->nParam[1].param_min = (float)NAN;
		CHECK(n25dPhysicsValidateModelParams(n25dModelGetPhysics(model), model,
				baseValues, msg, sizeof(msg)) == -1,
			"instance physics: supplied values preserve model metadata checks");
		model->nParam[1].param_min = savedMin;
	}

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else if (model != NULL) n25dModelFree(model);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_calm_id_validation_mode(int32_t infinite)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dModel* model = make_model(definition, 0, NULL, NULL, NULL);
	n25dInstance* instance = NULL;
	n25dPhysicsDeadzoneConfig config;
	float before[3] = { 0.0f, 0.0f, 0.0f };
	int32_t i, rc, serial, failed, ok = definition != NULL && model != NULL;
	const char* label = infinite ?
		"instance physics: calm referenced infinity rejects without allocation" :
		"instance physics: calm finite rename rejects unresolved ID without allocation";
	CHECK(ok, infinite ? "instance physics: infinity calm ID fixture created" :
		"instance physics: finite-rename calm ID fixture created");
	if (!ok)
		goto done;
	if (infinite)
	{
		if (n25dModelParamNew(model, "NPARAM_UNUSED", 13, 0.0f,
			(float)-INFINITY, (float)INFINITY) != 2)
			ok = 0;
		else
			model->nParam[2].param_cur = (float)INFINITY;
	}
	if (!ok)
	{
		CHECK(0, "instance physics: calm ID fixture parameter setup");
		goto done;
	}
	instance = n25dInstanceNew(model);
	if (instance == NULL)
	{
		CHECK(0, "instance physics: calm ID fixture instance created");
		goto done;
	}
	n25dPhysicsDeadzoneDefault(&config);
	config.dwell = N25D_INSTANCE_PHYSICS_STEP;
	if (n25dInstanceSetPhysicsDeadzone(instance, &config) != 0)
		ok = 0;
	for (i = 0; i < 32 && n25dInstancePhysicsChainCalm(instance, 0) != 1; i++)
		if (n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP) != 0)
			ok = 0;
	if (n25dInstancePhysicsChainCalm(instance, 0) != 1)
		ok = 0;
	//Prove the fixture is on the allocation-free calm path while the extra
	//infinite value is still unreferenced.
	alloc_disarm();
	alloc_arm(-1);
	rc = n25dInstanceUpdatePhysics(instance, 0.0);
	serial = alloc_serial;
	failed = alloc_failed;
	alloc_disarm();
	if (rc != 0 || serial != 0 || failed)
		ok = 0;
	if (!ok)
	{
		CHECK(0, "instance physics: calm ID fixture reaches fast path");
		goto done;
	}
	for (i = 0; i < model->nParamC; i++)
		before[i] = n25dModelGetParamValue(model, i);
	if (infinite)
	{
		//Keep the infinite value and its equal snapshots, but give the newly
		//referenced entry finite metadata so the value itself is the failure.
		model->nParam[2].param_min = -1.0f;
		model->nParam[2].param_max = 1.0f;
		model->nParam[2].param_def = 0.0f;
		if (!rename_param_for_test(model, 0, "NPARAM_OLD") ||
			!rename_param_for_test(model, 2, "NPARAM_INPUT"))
			ok = 0;
	}
	else if (!rename_param_for_test(model, 0, "NPARAM_OLD"))
		ok = 0;
	if (!ok)
	{
		CHECK(0, "instance physics: calm ID fixture raw rename");
		goto done;
	}
	alloc_disarm();
	alloc_arm(-1);
	rc = n25dInstanceUpdatePhysics(instance, N25D_INSTANCE_PHYSICS_STEP);
	serial = alloc_serial;
	failed = alloc_failed;
	alloc_disarm();
	for (i = 0; i < model->nParamC; i++)
		if (n25dModelGetParamValue(model, i) != before[i])
			ok = 0;
	CHECK(ok && rc == -1 && serial == 0 && !failed &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1, label);

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else if (model != NULL) n25dModelFree(model);
	n25dPhysicsFree(definition);
	free(definition);
}

static void test_calm_id_validation(void)
{
	test_calm_id_validation_mode(0);
	test_calm_id_validation_mode(1);
}

static void test_save_load_payload(void)
{
	n25dPhysics* definition = make_definition(50.0);
	n25dModel* original = make_model(definition, 0, NULL, NULL, NULL);
	n25dInstance* originalInstance = NULL;
	n25dInstance* loadedInstance = NULL;
	n25dModel* loaded = NULL;
	int8_t* saved = NULL;
	int32_t savedLen = 0;
	CHECK(original != NULL && definition != NULL, "instance physics: payload fixture created");
	if (original == NULL || definition == NULL)
		goto done;
	saved = n25dSaveToMemory(original, &savedLen);
	loaded = saved != NULL ? n25dLoadFromMemory(saved, savedLen) : NULL;
	CHECK(saved != NULL && loaded != NULL && n25dModelGetPhysics(loaded) != NULL,
		"instance physics: native definition survives save/load");
	if (loaded == NULL)
		goto done;
	originalInstance = n25dInstanceNew(original);
	loadedInstance = n25dInstanceNew(loaded);
	CHECK(originalInstance != NULL && loadedInstance != NULL,
		"instance physics: loaded payload initializes an instance");
	if (originalInstance == NULL || loadedInstance == NULL)
		goto done;
	set_input(originalInstance, 0, 1.0f);
	set_input(loadedInstance, 0, 1.0f);
	CHECK(n25dInstanceUpdatePhysics(originalInstance, 1.0 / 30.0) == 0 &&
		n25dInstanceUpdatePhysics(loadedInstance, 1.0 / 30.0) == 0 &&
		NEAR(n25dModelGetParamValue(n25dInstanceGetModel(originalInstance), 1),
			n25dModelGetParamValue(n25dInstanceGetModel(loadedInstance), 1), 1e-6),
		"instance physics: original and reloaded payloads evaluate identically");

 done:
	if (originalInstance != NULL) n25dInstanceFree(originalInstance);
	else n25dModelFree(original);
	if (loadedInstance != NULL) n25dInstanceFree(loadedInstance);
	else n25dModelFree(loaded);
	free(saved);
	n25dPhysicsFree(definition);
	free(definition);
}

int main(void)
{
	test_native_steps_and_publication();
	test_fixed_step_determinism();
	test_weight_blending();
	test_motion_composition();
	test_motion_transitions();
	test_independent_instances();
	test_reset_and_invalid_updates();
	test_constructor_failure_ownership();
	test_restore_same_value_write();
	test_capture_same_value_calm();
	test_update_equivalence();
	test_reset_preserves_base();
	test_state_lifecycle();
	test_allocation_failures();
	test_referenced_nan_snapshot_validation();
	test_calm_base_value_validation();
	test_calm_id_validation();
	test_save_load_payload();
	CHECK(n25dInstanceUpdatePhysics(NULL, 0.0) == -1 &&
		n25dInstanceCapturePhysicsBase(NULL) == -1 &&
		n25dInstanceRestorePhysicsBase(NULL) == -1 &&
		n25dInstanceResetPhysics(NULL) == -1 &&
		n25dInstancePhysicsSettingCount(NULL) == 0 &&
		n25dInstancePhysicsVertexCount(NULL) == 0,
		"instance physics: NULL APIs are safe");
	printf(fails ? "RESULT: %d FAILURES\n" : "RESULT: ALL PASS\n", fails);
	return fails ? 1 : 0;
}
