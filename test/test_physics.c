// test_physics.c - native definition binary, ownership, and v2 marker regressions.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "n25d.h"
#include "n25dfile.h"

static int32_t fails = 0;
#define CHECK(cond, text) do { if (cond) printf("PASS %s\n", text); else { printf("FAIL %s\n", text); fails++; } } while (0)

static uint32_t get32(const int8_t* data, int32_t offset)
{
	const uint8_t* p = (const uint8_t*)data + offset;
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
		((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put32(int8_t* data, int32_t* offset, uint32_t value)
{
	int32_t i;
	for (i = 0; i < 4; i++)
		data[*offset + i] = (int8_t)((value >> (i * 8)) & 0xffu);
	*offset += 4;
}

static void set32(int8_t* data, int32_t offset, uint32_t value)
{
	int32_t at = offset;
	put32(data, &at, value);
}

static void freeDefinition(n25dPhysics* physics)
{
	if (physics != NULL)
	{
		n25dPhysicsFree(physics);
		free(physics);
	}
}

static n25dPhysics* makeDefinition(int32_t settingCount, int32_t withEntries)
{
	n25dPhysics* physics = (n25dPhysics*)calloc(1, sizeof(*physics));
	int32_t s, i, verticesPerSetting = withEntries ? 2 : 1;
	if (physics == NULL || settingCount <= 0 || settingCount > N25D_PHYSICS_MAX_SETTINGS)
	{
		freeDefinition(physics);
		return NULL;
	}
	physics->version = 3;
	physics->fps = 30.0;
	physics->gravity.y = -1.0;
	physics->settingCount = settingCount;
	physics->dictionaryCount = settingCount;
	physics->inputCount = withEntries ? settingCount : 0;
	physics->outputCount = withEntries ? settingCount : 0;
	physics->vertexCount = settingCount * verticesPerSetting;
	physics->dictionary = (n25dPhysicsDictionaryEntry*)calloc((size_t)settingCount,
		sizeof(*physics->dictionary));
	physics->settings = (n25dPhysicsSetting*)calloc((size_t)settingCount,
		sizeof(*physics->settings));
	if (physics->dictionary == NULL || physics->settings == NULL)
	{
		freeDefinition(physics);
		return NULL;
	}
	for (s = 0; s < settingCount; s++)
	{
		n25dPhysicsDictionaryEntry* dictionary = &physics->dictionary[s];
		n25dPhysicsSetting* setting = &physics->settings[s];
		snprintf(dictionary->id, sizeof(dictionary->id), "S%03d", s);
		if (withEntries)
			snprintf(dictionary->name, sizeof(dictionary->name), "Setting %d", s);
		else
			memset(dictionary->name, 'N', sizeof(dictionary->name) - 1);
		snprintf(setting->id, sizeof(setting->id), "S%03d", s);
		setting->inputBase = withEntries ? s : 0;
		setting->outputBase = withEntries ? s : 0;
		setting->vertexBase = s * verticesPerSetting;
		setting->inputCount = withEntries ? 1 : 0;
		setting->outputCount = withEntries ? 1 : 0;
		setting->vertexCount = verticesPerSetting;
		if (withEntries)
		{
			setting->inputs = (n25dPhysicsInput*)calloc(1, sizeof(*setting->inputs));
			setting->outputs = (n25dPhysicsOutput*)calloc(1, sizeof(*setting->outputs));
			if (setting->inputs == NULL || setting->outputs == NULL)
			{
				freeDefinition(physics);
				return NULL;
			}
			snprintf(setting->inputs[0].id, sizeof(setting->inputs[0].id), "NPARAM_INPUT");
			setting->inputs[0].weight = 100.0;
			setting->inputs[0].type = N25D_PHYSICS_X;
			setting->inputs[0].reflect = 0;
			snprintf(setting->outputs[0].id, sizeof(setting->outputs[0].id), "NPARAM_OUTPUT");
			setting->outputs[0].vertexIndex = 1;
			setting->outputs[0].scale = 2.0;
			setting->outputs[0].weight = 50.0;
			setting->outputs[0].type = N25D_PHYSICS_ANGLE;
			setting->outputs[0].reflect = 0;
		}
		setting->vertices = (n25dPhysicsVertex*)calloc((size_t)setting->vertexCount,
			sizeof(*setting->vertices));
		if (setting->vertices == NULL)
		{
			freeDefinition(physics);
			return NULL;
		}
		for (i = 0; i < setting->vertexCount; i++)
		{
			setting->vertices[i].position.y = (double)(i + 1) * 9.0;
			setting->vertices[i].mobility = 0.95;
			setting->vertices[i].delay = 0.9;
			setting->vertices[i].acceleration = 1.5;
			setting->vertices[i].radius = (double)(i + 1) * 9.0;
		}
		setting->normalizationPosition.minimum = -10.0;
		setting->normalizationPosition.defaultValue = 0.0;
		setting->normalizationPosition.maximum = 10.0;
		setting->normalizationAngle = setting->normalizationPosition;
	}
	if (!n25dPhysicsValidate(physics))
	{
		freeDefinition(physics);
		return NULL;
	}
	return physics;
}

static n25dModel* makeModel(void)
{
	n25dModel* model = n25dModelNew(10.0f, 10.0f);
	const char* input = "NPARAM_INPUT";
	const char* output = "NPARAM_OUTPUT";
	if (model == NULL)
		return NULL;
	if (n25dPartNew(model, n25dTexture_id(0), 0.0f, 0.0f, 10.0f, 10.0f) < 0 ||
		n25dModelParamNew(model, (char*)input, (int32_t)strlen(input), 0.0f, -1.0f, 1.0f) < 0 ||
		n25dModelParamNew(model, (char*)output, (int32_t)strlen(output), 0.0f, -1.0f, 1.0f) < 0)
	{
		n25dModelFree(model);
		return NULL;
	}
	return model;
}

static int32_t bufferContains(const int8_t* data, int32_t len, const char* text)
{
	size_t textLen = strlen(text);
	int32_t i;
	if (textLen == 0 || textLen > (size_t)len)
		return 0;
	for (i = 0; i + (int32_t)textLen <= len; i++)
		if (memcmp(data + i, text, textLen) == 0)
			return 1;
	return 0;
}

static int32_t findPhysicsMarker(const int8_t* data, int32_t len)
{
	int32_t i;
	for (i = len - 12; i >= 20; i--)
	{
		int32_t payloadLen;
		if (get32(data, i) != (uint32_t)n25FileT_ModelPhysics_next ||
			get32(data, i - 4) != (uint32_t)n25FileT_ModelPhysics)
			continue;
		payloadLen = (int32_t)get32(data, i + 4);
		if (payloadLen > 0 && (int64_t)i + 8 + payloadLen <= (int64_t)len - 4)
			return i;
	}
	return -1;
}

static int32_t craftStreamLayout(int8_t* data, int32_t cap, int32_t finalMarker,
	const void* payload, int32_t payloadLen, int32_t oldDraft, int32_t splitPhysics)
{
	int32_t o = 0;
	put32(data, &o, (uint32_t)n25dSignature);
	put32(data, &o, 2);
	put32(data, &o, 0); // parts
	put32(data, &o, 0); // params
	put32(data, &o, 0); // poses
	put32(data, &o, (uint32_t)n25FileT_Begin);
	put32(data, &o, (uint32_t)n25FileT_ModelName);
	put32(data, &o, 0);
	put32(data, &o, (uint32_t)n25FileT_ModelParams);
	put32(data, &o, (uint32_t)n25FileT_ModelParts);
	put32(data, &o, (uint32_t)n25FileT_ModelPoses);
	put32(data, &o, (uint32_t)n25FileT_ModelMotions);
	if (payloadLen > 0)
	{
		if (oldDraft)
		{
			put32(data, &o, 19);
			put32(data, &o, 20);
		}
		else
		{
			put32(data, &o, (uint32_t)n25FileT_ModelPhysics);
			if (splitPhysics)
				put32(data, &o, (uint32_t)n25FileT_ModelGroups);
			put32(data, &o, (uint32_t)n25FileT_ModelPhysics_next);
		}
		put32(data, &o, (uint32_t)payloadLen);
		if (o + payloadLen > cap)
			return -1;
		memcpy(data + o, payload, (size_t)payloadLen);
		o += payloadLen;
	}
	put32(data, &o, (uint32_t)finalMarker);
	return o <= cap ? o : -1;
}

static int32_t craftStream(int8_t* data, int32_t cap, int32_t finalMarker,
	const void* payload, int32_t payloadLen, int32_t oldDraft)
{
	return craftStreamLayout(data, cap, finalMarker, payload, payloadLen, oldDraft, 0);
}

static void testBinaryRoundTrip(void)
{
	n25dPhysics* source = makeDefinition(1, 1);
	n25dPhysics decoded = { 0 }, copy = { 0 }, rejected = { 0 };
	void* payload = NULL, *payload2 = NULL, *copyPayload = NULL;
	int32_t payloadLen = 0, payload2Len = 0, copyPayloadLen = 0;
	int32_t cut[] = { 1, 8, 15, 16, 31 };
	int32_t i;
	uint8_t* corrupted = NULL;

	CHECK(source != NULL && n25dPhysicsValidate(source) != 0,
		"physics: native definition constructed and validated");
	if (source == NULL)
		return;
	CHECK(n25dPhysicsSerialize(source, &payload, &payloadLen) == 0 && payload != NULL &&
		payloadLen > N25D_PHYSICS_HEADER_SIZE &&
		memcmp(payload, N25D_PHYSICS_MAGIC, N25D_PHYSICS_MAGIC_SIZE) == 0,
		"physics: deterministic native envelope serialized");
	CHECK(payload != NULL && !bufferContains((const int8_t*)payload, payloadLen, "PhysicsSettings") &&
		!bufferContains((const int8_t*)payload, payloadLen, "EffectiveForces") &&
		!bufferContains((const int8_t*)payload, payloadLen, "\"Version\""),
		"physics: payload contains native structs, not JSON text");
	CHECK(n25dPhysicsDeserialize(payload, payloadLen, &decoded) == 0 &&
		decoded.settingCount == source->settingCount && decoded.inputCount == 1 &&
		decoded.outputCount == 1 && decoded.vertexCount == 2 &&
		decoded.settings[0].inputs != source->settings[0].inputs &&
		strcmp(decoded.settings[0].outputs[0].id, "NPARAM_OUTPUT") == 0,
		"physics: native binary round-trip deep-deserializes complete structs");
	CHECK(n25dPhysicsSerialize(&decoded, &payload2, &payload2Len) == 0 &&
		payload2Len == payloadLen && memcmp(payload, payload2, (size_t)payloadLen) == 0,
		"physics: decode/serialize is byte-deterministic");
	CHECK(n25dPhysicsClone(&copy, source) == 0 && copy.settings != source->settings &&
		copy.settings[0].inputs != source->settings[0].inputs,
		"physics: typed clone owns independent arrays");
	CHECK(n25dPhysicsClone(&copy, &copy) == 0 && copy.settingCount == 1 &&
		copy.settings[0].inputs[0].weight == 100.0,
		"physics: self-clone preserves ownership and values");
	if (copy.settingCount > 0)
	{
		source->settings[0].inputs[0].weight = 1.0;
		source->dictionary[0].name[0] = 'X';
		CHECK(copy.settings[0].inputs[0].weight == 100.0 && copy.dictionary[0].name[0] == 'S',
			"physics: clone is unaffected by source mutation");
	}
	CHECK(n25dPhysicsSerialize(&copy, &copyPayload, &copyPayloadLen) == 0 &&
		copyPayloadLen == payloadLen && memcmp(copyPayload, payload, (size_t)payloadLen) == 0,
		"physics: deep copy preserves exact native bytes");

	CHECK(n25dPhysicsDeserialize("not json", 8, &rejected) != 0 && rejected.settings == NULL,
		"physics: JSON text is not accepted as a native payload");
	for (i = 0; i < (int32_t)(sizeof(cut) / sizeof(cut[0])); i++)
	{
		n25dPhysics partial = { 0 };
		CHECK(n25dPhysicsDeserialize(payload, cut[i], &partial) != 0 && partial.settings == NULL,
			"physics: truncated native payload rejected");
	}
	corrupted = (uint8_t*)malloc((size_t)payloadLen + 1);
	CHECK(corrupted != NULL, "physics: corruption buffer allocated");
	if (corrupted != NULL)
	{
		memcpy(corrupted, payload, (size_t)payloadLen);
		corrupted[N25D_PHYSICS_HEADER_SIZE] = 4; // unsupported source version
		CHECK(n25dPhysicsDeserialize(corrupted, payloadLen, &rejected) != 0,
			"physics: malformed native field rejected");
		memcpy(corrupted, payload, (size_t)payloadLen);
		corrupted[payloadLen] = 0;
		set32((int8_t*)corrupted, N25D_PHYSICS_MAGIC_SIZE + 4,
			(uint32_t)(payloadLen + 1 - N25D_PHYSICS_HEADER_SIZE));
		CHECK(n25dPhysicsDeserialize(corrupted, payloadLen + 1, &rejected) != 0,
			"physics: trailing native bytes rejected");
		free(corrupted);
	}
	n25dPhysicsFree(&rejected);
	n25dPhysicsFree(&copy);
	n25dPhysicsFree(&decoded);
	freeDefinition(source);
	free(copyPayload);
	free(payload2);
	free(payload);
}

static void testModelOwnershipAndFile(void)
{
	n25dPhysics* source = makeDefinition(1, 1);
	n25dModel* model = makeModel();
	n25dModel* loaded = NULL;
	const n25dPhysics* installed;
	const n25dPhysics* loadedDefinition;
	void* payload = NULL, *loadedPayload = NULL;
	int32_t payloadLen = 0, loadedPayloadLen = 0;
	int8_t* saved = NULL, *corrupt = NULL;
	int32_t savedLen = 0, marker;

	CHECK(source != NULL && model != NULL, "physics: ownership fixture created");
	if (source == NULL || model == NULL)
		goto done;
	CHECK(n25dPhysicsSerialize(source, &payload, &payloadLen) == 0 &&
		n25dModelSetPhysics(model, source) == 0,
		"physics: model installs a typed definition");
	source->settings[0].outputs[0].weight = 7.0;
	installed = n25dModelGetPhysics(model);
	CHECK(installed != NULL && installed->settings[0].outputs[0].weight == 50.0,
		"physics: model setter deep-copies definition ownership");
	saved = n25dSaveToMemory(model, &savedLen);
	CHECK(saved != NULL && savedLen > 0 &&
		!bufferContains(saved, savedLen, "PhysicsSettings") &&
		!bufferContains(saved, savedLen, "EffectiveForces") &&
		!bufferContains(saved, savedLen, "\"Version\""),
		"physics: .n25d contains no JSON physics text");
	if (saved != NULL && savedLen > 0)
	{
		loaded = n25dLoadFromMemory(saved, savedLen);
		CHECK(loaded != NULL && n25dModelGetPhysics(loaded) != NULL,
			"physics: native definition survives save/load");
		loadedDefinition = n25dModelGetPhysics(loaded);
		CHECK(loadedDefinition != NULL &&
			n25dPhysicsSerialize(loadedDefinition, &loadedPayload, &loadedPayloadLen) == 0 &&
			loadedPayloadLen == payloadLen && memcmp(loadedPayload, payload, (size_t)payloadLen) == 0,
			"physics: loaded definition re-serializes to identical native bytes");
		CHECK(n25dLoadFromMemory(saved, savedLen - 1) == NULL,
			"physics: truncated file stream rejected");
		marker = findPhysicsMarker(saved, savedLen);
		CHECK(marker >= 0, "physics: native payload marker located");
		if (marker >= 0)
		{
			int32_t payloadAt = marker + 8;
			corrupt = (int8_t*)malloc((size_t)savedLen);
			CHECK(corrupt != NULL, "physics: file corruption copy allocated");
			if (corrupt != NULL)
			{
				memcpy(corrupt, saved, (size_t)savedLen);
				corrupt[payloadAt + N25D_PHYSICS_HEADER_SIZE] = 4;
				CHECK(n25dLoadFromMemory(corrupt, savedLen) == NULL,
					"physics: core loader rejects malformed native payload");
				free(corrupt);
				corrupt = NULL;
			}
		}
	}
	CHECK(n25dModelSetPhysicsBinary(model, "not json", 8) == -1 &&
		n25dModelGetPhysics(model) != NULL,
		"physics: invalid binary replacement preserves prior definition");
	CHECK(n25dModelSetPhysicsBinary(model, payload, payloadLen) == 0 &&
		n25dModelGetPhysics(model) != NULL,
		"physics: binary setter accepts embedded NUL scalar bytes");
	CHECK(n25dModelSetPhysics(model, NULL) == 0 && n25dModelGetPhysics(model) == NULL,
		"physics: NULL typed setter clears definition");
	CHECK(n25dModelSetPhysicsBinary(model, NULL, 0) == 0 && n25dModelGetPhysics(model) == NULL,
		"physics: NULL binary setter clears definition");
	CHECK(n25dModelSetPhysicsBinary(model, payload, payloadLen) == 0 &&
		n25dModelSetPhysicsBinary(model, payload, 0) == 0 && n25dModelGetPhysics(model) == NULL,
		"physics: zero-length binary setter clears definition");

 done:
	n25dModelFree(loaded);
	n25dModelFree(model);
	freeDefinition(source);
	free(corrupt);
	free(loadedPayload);
	free(payload);
	free(saved);
}

static void testMarkersAndLargePayload(void)
{
	n25dPhysics* source = makeDefinition(1, 1);
	void* payload = NULL;
	int32_t payloadLen = 0;
	int8_t stream[1024];
	int32_t streamLen;
	int32_t oldEof;

	CHECK(source != NULL && n25dPhysicsSerialize(source, &payload, &payloadLen) == 0,
		"physics: marker fixture payload serialized");
	if (source != NULL && payload != NULL)
	{
		n25dModel* loaded;
		streamLen = craftStream(stream, (int32_t)sizeof(stream), (int32_t)n25FileT_EOF,
			payload, payloadLen, 0);
		loaded = streamLen > 0 ? n25dLoadFromMemory(stream, streamLen) : NULL;
		CHECK(n25FileT_ModelPhysics == 18 && n25FileT_ModelPhysics_next == 19 &&
			n25FileT_EOF == 20 && loaded != NULL && n25dModelGetPhysics(loaded) != NULL,
			"physics: canonical v2 native marker layout loads");
		n25dModelFree(loaded);
		streamLen = craftStreamLayout(stream, (int32_t)sizeof(stream), (int32_t)n25FileT_EOF,
			payload, payloadLen, 0, 1);
		loaded = streamLen > 0 ? n25dLoadFromMemory(stream, streamLen) : NULL;
		CHECK(streamLen > 0 && loaded != NULL && n25dModelGetPhysics(loaded) != NULL,
			"physics: layout-independent sections allow split physics markers");
		n25dModelFree(loaded);
		for (oldEof = 18; oldEof <= 21; oldEof++)
		{
			n25dModel* rejected;
			streamLen = craftStream(stream, (int32_t)sizeof(stream), oldEof,
				payload, payloadLen, 1);
			rejected = streamLen > 0 ? n25dLoadFromMemory(stream, streamLen) : NULL;
			CHECK(streamLen > 0 && rejected == NULL,
				"physics: unreleased draft EOF/layout is not a compatibility alias");
			n25dModelFree(rejected);
		}
		streamLen = craftStream(stream, (int32_t)sizeof(stream), (int32_t)n25FileT_EOF,
			NULL, 0, 0);
		loaded = streamLen > 0 ? n25dLoadFromMemory(stream, streamLen) : NULL;
		CHECK(loaded != NULL && n25dModelGetPhysics(loaded) == NULL,
			"physics: current EOF=20 remains physical terminator");
		n25dModelFree(loaded);
	}
	freeDefinition(source);
	free(payload);

	//A many-setting definition exceeds the file writer's small chunks while
	//remaining within all native count and payload bounds.
	{
		n25dPhysics* large = makeDefinition(64, 0);
		n25dModel* model = makeModel();
		n25dModel* loaded = NULL;
		void* largePayload = NULL, *loadedPayload = NULL;
		int32_t largeLen = 0, loadedLen = 0;
		int8_t* saved = NULL;
		int32_t savedLen = 0;
		CHECK(large != NULL && model != NULL &&
			n25dPhysicsSerialize(large, &largePayload, &largeLen) == 0 &&
			largeLen > MAX_BUFFER / 4,
			"physics: large native definition exceeds small write chunks");
		if (large != NULL && model != NULL && largePayload != NULL)
		{
			CHECK(n25dModelSetPhysicsBinary(model, largePayload, largeLen) == 0,
				"physics: large native payload installs");
			saved = n25dSaveToMemory(model, &savedLen);
			if (saved != NULL)
				loaded = n25dLoadFromMemory(saved, savedLen);
			CHECK(loaded != NULL && n25dModelGetPhysics(loaded) != NULL &&
				n25dPhysicsSerialize(n25dModelGetPhysics(loaded), &loadedPayload, &loadedLen) == 0 &&
				loadedLen == largeLen && memcmp(loadedPayload, largePayload, (size_t)largeLen) == 0,
				"physics: multi-chunk native payload round-trips exactly");
		}
		n25dModelFree(loaded);
		n25dModelFree(model);
		freeDefinition(large);
		free(loadedPayload);
		free(largePayload);
		free(saved);
	}
}

int main(void)
{
	n25dPhysics empty = { 0 };
	testBinaryRoundTrip();
	testModelOwnershipAndFile();
	testMarkersAndLargePayload();
	CHECK(n25dModelGetPhysics(NULL) == NULL && n25dModelSetPhysics(NULL, NULL) == -1 &&
		n25dModelSetPhysicsBinary(NULL, NULL, 0) == -1,
		"physics: NULL model APIs are safe");
	CHECK(n25dPhysicsClone(&empty, NULL) == 0 && empty.settings == NULL,
		"physics: NULL clone clears output");
	n25dPhysicsFree(&empty);
	n25dPhysicsFree(&empty);
	printf(fails ? "RESULT: %d FAILURES\n" : "RESULT: ALL PASS\n", fails);
	return fails ? 1 : 0;
}
