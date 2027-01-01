// Per-chain runtime deadzone, wake, publication, and long-run regressions.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "n25d.h"

static int32_t fails = 0;
#define CHECK(cond, text) do { if (cond) printf("PASS %s\n", text); else { printf("FAIL %s\n", text); fails++; } } while (0)
#define NEAR(a, b, eps) (fabs((double)(a) - (double)(b)) <= (eps))
#define STEP (1.0 / 30.0)

static void free_definition(n25dPhysics* physics)
{
	if (physics != NULL)
	{
		n25dPhysicsFree(physics);
		free(physics);
	}
}

static n25dPhysics* make_definition(int32_t chains, double outputWeight)
{
	n25dPhysics* physics = (n25dPhysics*)calloc(1, sizeof(*physics));
	int32_t s;
	if (physics == NULL || chains < 1 || chains > 4)
		goto fail;
	physics->version = N25D_PHYSICS_SOURCE_VERSION;
	physics->fps = 30.0;
	physics->dictionaryCount = chains;
	physics->settingCount = chains;
	physics->inputCount = chains;
	physics->outputCount = chains;
	physics->vertexCount = chains * 2;
	physics->dictionary = (n25dPhysicsDictionaryEntry*)calloc((size_t)chains,
		sizeof(*physics->dictionary));
	physics->settings = (n25dPhysicsSetting*)calloc((size_t)chains,
		sizeof(*physics->settings));
	if (physics->dictionary == NULL || physics->settings == NULL)
		goto fail;
	for (s = 0; s < chains; s++)
	{
		n25dPhysicsSetting* setting = &physics->settings[s];
		snprintf(physics->dictionary[s].id, sizeof(physics->dictionary[s].id), "S%d", s);
		snprintf(setting->id, sizeof(setting->id), "S%d", s);
		setting->inputBase = s;
		setting->outputBase = s;
		setting->vertexBase = s * 2;
		setting->inputCount = 1;
		setting->outputCount = 1;
		setting->vertexCount = 2;
		setting->inputs = (n25dPhysicsInput*)calloc(1, sizeof(*setting->inputs));
		setting->outputs = (n25dPhysicsOutput*)calloc(1, sizeof(*setting->outputs));
		setting->vertices = (n25dPhysicsVertex*)calloc(2, sizeof(*setting->vertices));
		if (setting->inputs == NULL || setting->outputs == NULL || setting->vertices == NULL)
			goto fail;
		snprintf(setting->inputs[0].id, sizeof(setting->inputs[0].id), "NPARAM_INPUT_%d", s);
		setting->inputs[0].weight = 100.0;
		setting->inputs[0].type = N25D_PHYSICS_X;
		snprintf(setting->outputs[0].id, sizeof(setting->outputs[0].id), "NPARAM_OUTPUT_%d", s);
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
		setting->normalizationPosition.minimum = -1.0;
		setting->normalizationPosition.maximum = 1.0;
		setting->normalizationAngle = setting->normalizationPosition;
	}
	if (!n25dPhysicsValidate(physics))
		goto fail;
	return physics;

fail:
	free_definition(physics);
	return NULL;
}

static void init_params(const n25dPhysics* physics, n25dPhysicsParam* params)
{
	int32_t s;
	memset(params, 0, (size_t)physics->settingCount * 2 * sizeof(*params));
	for (s = 0; s < physics->settingCount; s++)
	{
		n25dPhysicsParam* input = &params[s * 2];
		n25dPhysicsParam* output = &params[s * 2 + 1];
		input->id = physics->settings[s].inputs[0].id;
		input->idLen = (int32_t)strlen(input->id);
		input->minimum = -1.0f;
		input->maximum = 1.0f;
		output->id = physics->settings[s].outputs[0].id;
		output->idLen = (int32_t)strlen(output->id);
		output->minimum = -1.0f;
		output->maximum = 1.0f;
	}
}

static n25dModel* make_model(const n25dPhysics* definition, int32_t withMotion,
	int32_t* inputs, int32_t* outputs)
{
	n25dModel* model;
	int32_t s;
	if (definition == NULL)
		return NULL;
	model = n25dModelNew(10.0f, 10.0f);
	if (model == NULL)
		return NULL;
	if (n25dPartNew(model, n25dTexture_id(0), 0.0f, 0.0f, 10.0f, 10.0f) != 0)
		goto fail;
	for (s = 0; s < definition->settingCount; s++)
	{
		int32_t input = n25dModelParamNew(model, definition->settings[s].inputs[0].id,
			(int32_t)strlen(definition->settings[s].inputs[0].id), 0.0f, -1.0f, 1.0f);
		int32_t output = n25dModelParamNew(model, definition->settings[s].outputs[0].id,
			(int32_t)strlen(definition->settings[s].outputs[0].id), 0.0f, -1.0f, 1.0f);
		if (input != s * 2 || output != s * 2 + 1)
			goto fail;
		if (inputs != NULL) inputs[s] = input;
		if (outputs != NULL) outputs[s] = output;
	}
	if (n25dModelSetPhysics(model, definition) != 0)
		goto fail;
	if (withMotion)
	{
		int32_t motion = n25dModelMotionNew(model, "NMOTION_DEADZONE", 17);
		int32_t inputCurve, outputCurve;
		if (motion < 0)
			goto fail;
		inputCurve = n25dModelMotionAddCurve(model, motion, inputs != NULL ? inputs[0] : 0);
		outputCurve = n25dModelMotionAddCurve(model, motion, outputs != NULL ? outputs[0] : 1);
		if (inputCurve < 0 || outputCurve < 0 ||
			n25dModelMotionCurveAddKey(model, motion, inputCurve, 0.0f, 0.0f) != 0 ||
			n25dModelMotionCurveAddKey(model, motion, inputCurve, 1.0f, 1.0f) != 0 ||
			n25dModelMotionCurveAddKey(model, motion, outputCurve, 0.0f, 0.0f) != 0 ||
			n25dModelMotionCurveAddKey(model, motion, outputCurve, 1.0f, 0.0f) != 0)
			goto fail;
	}
	n25dModelApplyParams(model);
	return model;

fail:
	n25dModelFree(model);
	return NULL;
}

static n25dInstance* make_instance(const n25dPhysics* definition, int32_t withMotion,
	int32_t* inputs, int32_t* outputs)
{
	n25dModel* model = make_model(definition, withMotion, inputs, outputs);
	n25dInstance* instance;
	if (model == NULL)
		return NULL;
	instance = n25dInstanceNew(model);
	if (instance == NULL)
		n25dModelFree(model);
	return instance;
}

static void fast_config(n25dPhysicsDeadzoneConfig* config)
{
	n25dPhysicsDeadzoneDefault(config);
	config->dwell = STEP;
}

static void set_input(n25dInstance* instance, int32_t param, float value)
{
	n25dModel* model = n25dInstanceGetModel(instance);
	n25dModelSetParam(model, param, value);
	n25dModelApplyParams(model);
}

static int32_t run_to_calm(n25dInstance* instance, int32_t setting, int32_t limit)
{
	int32_t i;
	for (i = 0; i < limit; i++)
	{
		if (n25dInstanceUpdatePhysics(instance, STEP) != 0)
			return 0;
		if (n25dInstancePhysicsChainCalm(instance, setting) == 1)
			return 1;
	}
	return 0;
}

static int32_t vertices_finite(n25dModel* model)
{
	float vertices[6 * 9];
	int32_t count = n25dGetTransformedVertexData(model, 0, vertices, 6 * 9);
	int32_t i;
	if (count != 6 * 9)
		return 0;
	for (i = 0; i < count; i++)
		if (!isfinite((double)vertices[i]))
			return 0;
	return 1;
}

static void test_config_before_init(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	n25dPhysicsState state = { 0 };
	n25dPhysicsDeadzoneConfig config;
	char msg[256];
	fast_config(&config);
	CHECK(definition != NULL && n25dPhysicsStateSetDeadzone(&state, &config) == 0 &&
		n25dPhysicsStateInit(&state, definition, msg, sizeof(msg)) == 0 &&
		state.deadzone.enabled == 1,
		"deadzone core: config survives StateInit");
	n25dPhysicsStateFree(&state);
	free_definition(definition);
}

static void test_core_calm_hysteresis(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	n25dPhysicsState state = { 0 };
	n25dPhysicsParam params[2];
	n25dPhysicsParam invalidParams[2];
	n25dPhysicsSpring before[2];
	n25dPhysicsChainState chainBefore;
	n25dPhysicsDeadzoneConfig config;
	char msg[256];
	float zeroBase;
	int32_t i;
	CHECK(definition != NULL, "deadzone core: definition created");
	if (definition == NULL)
		return;
	init_params(definition, params);
	CHECK(n25dPhysicsStateInit(&state, definition, msg, sizeof(msg)) == 0,
		"deadzone core: state initialized");
	fast_config(&config);
	config.dwell = 2.0 * STEP;
	CHECK(n25dPhysicsStateSetDeadzone(&state, &config) == 0,
		"deadzone core: config installed");
	for (i = 0; i < 6 && n25dPhysicsStateChainCalm(&state, 0) != 1; i++)
		if (n25dPhysicsEvaluate(definition, &state, params, 2, STEP, msg, sizeof(msg)) != 0)
			break;
	CHECK(n25dPhysicsStateChainCalm(&state, 0) == 1,
		"deadzone core: sustained quiet interval enters calm");
	memcpy(before, state.springs, sizeof(before));
	chainBefore = state.chains[0];
	params[1].value = 0.0f;
	CHECK(n25dPhysicsEvaluate(definition, &state, params, 2, STEP, msg, sizeof(msg)) == 0 &&
		n25dPhysicsStateChainCalm(&state, 0) == 1 &&
		memcmp(before, state.springs, sizeof(before)) == 0 &&
		memcmp(&chainBefore, &state.chains[0], sizeof(chainBefore)) == 0,
		"deadzone core: calm skips spring and chain advancement");
	params[0].value = 0.02f;
	memcpy(before, state.springs, sizeof(before));
	CHECK(n25dPhysicsEvaluate(definition, &state, params, 2, 0.0, msg, sizeof(msg)) == 0 &&
		n25dPhysicsStateChainCalm(&state, 0) == 1 &&
		memcmp(before, state.springs, sizeof(before)) == 0,
		"deadzone core: zero-dt Evaluate remains a no-op");
	params[1].value = 0.0f;
	CHECK(n25dPhysicsEvaluateOutputs(definition, &state, params, 2, msg, sizeof(msg)) == 0,
		"deadzone core: zero-base output publication");
	zeroBase = params[1].value;
	params[1].value = 0.25f;
	CHECK(n25dPhysicsEvaluateOutputs(definition, &state, params, 2, msg, sizeof(msg)) == 0 &&
		NEAR(params[1].value, zeroBase + 0.125, 1e-5),
		"deadzone core: Weight<100 uses supplied base without feedback");
	params[0].value = 0.005f;
	memcpy(before, state.springs, sizeof(before));
	CHECK(n25dPhysicsEvaluate(definition, &state, params, 2, STEP, msg, sizeof(msg)) == 0 &&
		n25dPhysicsStateChainCalm(&state, 0) == 1 &&
		memcmp(before, state.springs, sizeof(before)) == 0,
		"deadzone core: change between sleep and wake thresholds stays calm");
	params[0].value = 0.02f;
	CHECK(n25dPhysicsEvaluate(definition, &state, params, 2, STEP, msg, sizeof(msg)) == 0 &&
		n25dPhysicsStateChainCalm(&state, 0) == 0 && fabs(state.springs[0].x) > 1e-6,
		"deadzone core: wake threshold advances the chain");
	memcpy(invalidParams, params, sizeof(params));
	memcpy(before, state.springs, sizeof(before));
	CHECK(n25dPhysicsEvaluate(definition, &state, params, 2, -1.0, msg, sizeof(msg)) != 0 &&
		n25dPhysicsEvaluate(definition, &state, params, 2, (double)NAN, msg, sizeof(msg)) != 0 &&
		n25dPhysicsEvaluate(definition, &state, params, 2, 2.0, msg, sizeof(msg)) != 0 &&
		memcmp(before, state.springs, sizeof(before)) == 0 &&
		memcmp(invalidParams, params, sizeof(params)) == 0,
		"deadzone core: invalid dt is atomic");

	n25dPhysicsStateFree(&state);
	free_definition(definition);
}

static void test_instance_wake_and_weight(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	int32_t input = -1, output = -1;
	n25dInstance* instance = make_instance(definition, 1, &input, &output);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	n25dPhysicsDeadzoneConfig config;
	float composed, zeroBase;
	int32_t i;
	CHECK(definition != NULL && instance != NULL && input == 0 && output == 1,
		"deadzone instance: fixture created");
	if (definition == NULL || instance == NULL)
		goto done;
	fast_config(&config);
	CHECK(n25dInstanceSetPhysicsDeadzone(instance, &config) == 0 &&
		run_to_calm(instance, 0, 8),
		"deadzone instance: calm entry through public API");
	composed = n25dModelGetParamValue(model, output);
	for (i = 0; i < 3; i++)
		if (n25dInstanceUpdatePhysics(instance, 0.0) != 0)
			composed = NAN;
	CHECK(isfinite((double)composed) &&
		NEAR(n25dModelGetParamValue(model, output), composed, 1e-6) &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1,
		"deadzone instance: zero-dt calm publication is stable");
	CHECK(n25dInstanceRestorePhysicsBase(instance) == 0 &&
		n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		NEAR(n25dModelGetParamValue(model, output), composed, 1e-6) &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1,
		"deadzone instance: RestoreBase republishes calm outputs");
	n25dModelSetParam(model, output, 0.0f);
	n25dModelApplyParams(model);
	CHECK(n25dInstanceCapturePhysicsBase(instance) == 0 &&
		n25dInstanceUpdatePhysics(instance, 0.0) == 0,
		"deadzone instance: zero output base captured");
	zeroBase = n25dModelGetParamValue(model, output);
	n25dModelSetParam(model, output, 1.0f);
	n25dModelApplyParams(model);
	CHECK(n25dInstanceCapturePhysicsBase(instance) == 0 &&
		n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		NEAR(n25dModelGetParamValue(model, output) - zeroBase, 0.5, 1e-5) &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1,
		"deadzone instance: Weight<100 blends from each new base while calm");
	set_input(instance, input, 0.005f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1,
		"deadzone instance: small raw write retains hysteresis");
	set_input(instance, input, 0.02f);
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		n25dInstancePhysicsChainCalm(instance, 0) == 0,
		"deadzone instance: meaningful raw write wakes on zero-dt call");
	CHECK(n25dInstanceUpdatePhysics(instance, STEP) == 0 && vertices_finite(model),
		"deadzone instance: woke chain integrates finite geometry");
	set_input(instance, input, 0.0f);
	CHECK(run_to_calm(instance, 0, 10),
		"deadzone instance: chain can become calm again");
	CHECK(n25dInstancePlay(instance, 0) == 0 && n25dInstanceSeek(instance, 0.5f) == 0 &&
		n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		n25dInstancePhysicsChainCalm(instance, 0) == 0,
		"deadzone instance: motion write wakes the chain");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else if (model != NULL) n25dModelFree(model);
	free_definition(definition);
}

static void test_independent_chains_and_instances(void)
{
	n25dPhysics* definition = make_definition(2, 50.0);
	int32_t inputs[2] = { -1, -1 }, outputs[2] = { -1, -1 };
	n25dInstance* instance = make_instance(definition, 0, inputs, outputs);
	n25dPhysicsDeadzoneConfig config;
	int32_t i;
	CHECK(definition != NULL && instance != NULL,
		"deadzone independence: two-chain fixture created");
	if (definition == NULL || instance == NULL)
		goto done;
	fast_config(&config);
	n25dInstanceSetPhysicsDeadzone(instance, &config);
	for (i = 0; i < 8; i++)
	{
		set_input(instance, inputs[1], (i & 1) ? 1.0f : -1.0f);
		if (n25dInstanceUpdatePhysics(instance, STEP) != 0)
			break;
	}
	CHECK(n25dInstancePhysicsChainCalm(instance, 0) == 1 &&
		n25dInstancePhysicsChainCalm(instance, 1) == 0,
		"deadzone independence: calm and active chains coexist");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	free_definition(definition);
	{
		n25dPhysics* one = make_definition(1, 50.0);
		int32_t firstInput = -1, secondInput = -1, firstOutput = -1, secondOutput = -1;
		n25dInstance* first = make_instance(one, 0, &firstInput, &firstOutput);
		n25dInstance* second = make_instance(one, 0, &secondInput, &secondOutput);
		CHECK(one != NULL && first != NULL && second != NULL,
			"deadzone independence: two instance fixtures created");
		if (one != NULL && first != NULL && second != NULL)
		{
			fast_config(&config);
			n25dInstanceSetPhysicsDeadzone(first, &config);
			n25dInstanceSetPhysicsDeadzone(second, &config);
			CHECK(run_to_calm(first, 0, 8) && run_to_calm(second, 0, 8),
				"deadzone independence: both instances initially calm");
			set_input(first, firstInput, 0.02f);
			CHECK(n25dInstanceUpdatePhysics(first, 0.0) == 0 &&
				n25dInstancePhysicsChainCalm(first, 0) == 0 &&
				n25dInstancePhysicsChainCalm(second, 0) == 1,
				"deadzone independence: waking one instance leaves the other calm");
		}
		if (first != NULL) n25dInstanceFree(first);
		if (second != NULL) n25dInstanceFree(second);
		free_definition(one);
	}
}

static void test_reset_and_force_changes(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	n25dPhysics* replacement = make_definition(1, 100.0);
	int32_t input = -1, output = -1;
	n25dInstance* instance = make_instance(definition, 0, &input, &output);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	n25dPhysicsDeadzoneConfig config;
	CHECK(definition != NULL && replacement != NULL && instance != NULL,
		"deadzone reset: fixtures created");
	if (definition == NULL || replacement == NULL || instance == NULL)
		goto done;
	fast_config(&config);
	n25dInstanceSetPhysicsDeadzone(instance, &config);
	CHECK(run_to_calm(instance, 0, 8),
		"deadzone reset: initial calm entry");
	model->nPhysics.fps = (double)NAN;
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == -1,
		"deadzone reset: calm fast path still validates definition changes");
	model->nPhysics.fps = 30.0;
	model->nPhysics.wind.x = 0.005;
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		n25dInstancePhysicsChainCalm(instance, 0) == 1,
		"deadzone reset: small force change retains hysteresis");
	model->nPhysics.wind.x = 0.02;
	CHECK(n25dInstanceUpdatePhysics(instance, 0.0) == 0 &&
		n25dInstancePhysicsChainCalm(instance, 0) == 0,
		"deadzone reset: gravity/wind change wakes without reset");
	CHECK(n25dInstanceUpdatePhysics(instance, STEP) == 0 && vertices_finite(model),
		"deadzone reset: changed wind integrates finite geometry");
	replacement->gravity.y = -1.0;
	CHECK(n25dModelSetPhysics(model, replacement) == 0 &&
		n25dInstanceResetPhysics(instance) == 0 &&
		n25dInstancePhysicsChainCalm(instance, 0) == 0 &&
		n25dInstanceUpdatePhysics(instance, STEP) == 0 && vertices_finite(model),
		"deadzone reset: definition replacement resets and wakes state");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else if (model != NULL) n25dModelFree(model);
	free_definition(definition);
	free_definition(replacement);
}

static int32_t reset_config_behavior(n25dInstance* instance, int32_t customEnabled)
{
	int32_t i;
	int32_t updates = customEnabled ? 2 : 12;
	for (i = 0; i < updates; i++)
		if (n25dInstanceUpdatePhysics(instance, STEP) != 0)
			return 0;
	if (customEnabled)
		return n25dInstancePhysicsChainCalm(instance, 0) == 1;
	return n25dInstancePhysicsChainCalm(instance, 0) == 0;
}

static void test_reset_preserves_deadzone_config(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	n25dPhysics* replacement = make_definition(1, 100.0);
	int32_t mode;
	CHECK(definition != NULL && replacement != NULL,
		"deadzone reset config: fixtures created");
	if (definition == NULL || replacement == NULL)
		goto done;
	for (mode = 0; mode < 3; mode++)
	{
		int32_t input = -1, output = -1;
		n25dInstance* instance = make_instance(definition, 0, &input, &output);
		n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
		n25dPhysicsDeadzoneConfig config;
		int32_t ok = instance != NULL && model != NULL;
		if (!ok)
		{
			if (instance != NULL) n25dInstanceFree(instance);
			continue;
		}
		if (mode == 0)
		{
			if (n25dInstanceSetPhysicsDeadzone(instance, NULL) != 0)
				ok = 0;
		}
		else
		{
			n25dPhysicsDeadzoneDefault(&config);
			config.dwell = STEP;
			if (mode == 1)
				config.enabled = 0;
			if (n25dInstanceSetPhysicsDeadzone(instance, &config) != 0)
				ok = 0;
		}
		//Same-definition reset, direct replacement, then removal/replacement.
		if (n25dInstanceResetPhysics(instance) != 0 ||
			!reset_config_behavior(instance, mode == 2))
			ok = 0;
		if (n25dModelSetPhysics(model, replacement) != 0 ||
			n25dInstanceResetPhysics(instance) != 0 ||
			!reset_config_behavior(instance, mode == 2))
			ok = 0;
		if (n25dModelSetPhysics(model, NULL) != 0 ||
			n25dInstanceResetPhysics(instance) != 0 ||
			n25dModelSetPhysics(model, replacement) != 0 ||
			n25dInstanceResetPhysics(instance) != 0 ||
			!reset_config_behavior(instance, mode == 2))
			ok = 0;
		CHECK(ok, mode == 0 ?
			"deadzone reset config: NULL survives reset and removal/replacement" :
			mode == 1 ?
			"deadzone reset config: explicit disabled config survives reset and removal/replacement" :
			"deadzone reset config: custom thresholds survive reset and removal/replacement");
		n25dInstanceFree(instance);
	}

 done:
	free_definition(definition);
	free_definition(replacement);
}

static void test_reset_failure_preserves_deadzone_config(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	n25dPhysics* invalid = make_definition(1, 100.0);
	int32_t input = -1, output = -1;
	n25dInstance* instance = make_instance(definition, 0, &input, &output);
	n25dModel* model = instance != NULL ? n25dInstanceGetModel(instance) : NULL;
	n25dPhysicsDeadzoneConfig config;
	int32_t ok = definition != NULL && invalid != NULL && instance != NULL && model != NULL;
	if (!ok)
		goto done;
	fast_config(&config);
	if (n25dInstanceSetPhysicsDeadzone(instance, &config) != 0)
		ok = 0;
	strcpy(invalid->settings[0].inputs[0].id, "NPARAM_MISSING");
	if (n25dModelSetPhysics(model, invalid) != 0 ||
		n25dInstanceResetPhysics(instance) == 0 ||
		n25dInstancePhysicsSettingCount(instance) != 1)
		ok = 0;
	//The failed replacement retains the old state. Repair its unresolved ID and
	//retry: the custom dwell must still produce calm after two quiet steps.
	strcpy(model->nPhysics.settings[0].inputs[0].id, "NPARAM_INPUT_0");
	if (n25dInstanceResetPhysics(instance) != 0 ||
		!reset_config_behavior(instance, 1))
		ok = 0;
	CHECK(ok, "deadzone reset config: failed reset and retry retain custom config");

 done:
	if (instance != NULL) n25dInstanceFree(instance);
	else if (model != NULL) n25dModelFree(model);
	free_definition(definition);
	free_definition(invalid);
}

static void test_long_run_calm_drift(void)
{
	n25dPhysics* definition = make_definition(1, 50.0);
	n25dPhysicsState state = { 0 };
	n25dPhysicsParam params[2];
	n25dPhysicsSpring calm[2];
	n25dPhysicsDeadzoneConfig config;
	char msg[256];
	int32_t i, ok = 1;
	CHECK(definition != NULL, "deadzone long-run: fixture created");
	if (definition == NULL)
		return;
	init_params(definition, params);
	if (n25dPhysicsStateInit(&state, definition, msg, sizeof(msg)) != 0)
		ok = 0;
	fast_config(&config);
	if (n25dPhysicsStateSetDeadzone(&state, &config) != 0)
		ok = 0;
	for (i = 0; i < 8 && n25dPhysicsStateChainCalm(&state, 0) != 1; i++)
		if (n25dPhysicsEvaluate(definition, &state, params, 2, STEP, msg, sizeof(msg)) != 0)
			ok = 0;
	if (n25dPhysicsStateChainCalm(&state, 0) != 1)
		ok = 0;
	memcpy(calm, state.springs, sizeof(calm));
	for (i = 0; i < 1000; i++)
	{
		params[1].value = 0.0f;
		if (n25dPhysicsEvaluate(definition, &state, params, 2, STEP, msg, sizeof(msg)) != 0 ||
			n25dPhysicsStateChainCalm(&state, 0) != 1 ||
			memcmp(calm, state.springs, sizeof(calm)) != 0)
			ok = 0;
		for (int32_t j = 0; j < state.count; j++)
			if (!isfinite(state.springs[j].x) || !isfinite(state.springs[j].y) ||
				!isfinite(state.springs[j].vx) || !isfinite(state.springs[j].vy))
				ok = 0;
	}
	CHECK(ok, "deadzone long-run: calm remains finite with zero spring drift");
	n25dPhysicsStateFree(&state);
	free_definition(definition);
}

int main(void)
{
	test_config_before_init();
	test_core_calm_hysteresis();
	test_instance_wake_and_weight();
	test_independent_chains_and_instances();
	test_reset_and_force_changes();
	test_reset_preserves_deadzone_config();
	test_reset_failure_preserves_deadzone_config();
	test_long_run_calm_drift();
	CHECK(n25dInstanceSetPhysicsDeadzone(NULL, NULL) == -1 &&
		n25dInstancePhysicsChainCalm(NULL, 0) == -1 &&
		n25dPhysicsStateChainCalm(NULL, 0) == -1 &&
		n25dPhysicsStateSetDeadzone(NULL, NULL) == -1 &&
		n25dPhysicsValidateState(NULL, NULL, NULL, 0) == -1 &&
		n25dPhysicsStateWakeForParams(NULL, NULL, NULL, 0, NULL, 0) == -1,
		"deadzone: NULL APIs are safe");
	printf(fails ? "RESULT: %d FAILURES\n" : "RESULT: ALL PASS\n", fails);
	return fails ? 1 : 0;
}
