/*
// 2026 November 13
//
// The MIT License
//
// Copyright (c) 2026 neonr-0
//
//	Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.
*/
// Deterministic native physics definition validation and binary encoding.
#include "n25d.h"

#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int32_t physicsStringValid(const char* text, size_t cap, int32_t allowEmpty)
{
	const char* terminator;
	size_t len;
	if (text == NULL)
		return 0;
	terminator = (const char*)memchr(text, '\0', cap);
	if (terminator == NULL)
		return 0;
	len = (size_t)(terminator - text);
	return allowEmpty || len > 0;
}

static int32_t physicsVecValid(const n25dPhysicsVec* value)
{
	return value != NULL && isfinite(value->x) && isfinite(value->y);
}

static int32_t physicsRangeValid(const n25dPhysicsRange* range)
{
	return range != NULL && isfinite(range->minimum) &&
		isfinite(range->defaultValue) && isfinite(range->maximum) &&
		range->minimum < range->maximum &&
		range->defaultValue >= range->minimum &&
		range->defaultValue <= range->maximum;
}

static int32_t physicsAddTotal(int32_t* total, int32_t add, int32_t cap)
{
	if (add < 0 || *total < 0 || add > cap - *total)
		return 0;
	*total += add;
	return 1;
}

static int32_t physicsTypeValid(int32_t type)
{
	return type == N25D_PHYSICS_X || type == N25D_PHYSICS_Y ||
		type == N25D_PHYSICS_ANGLE;
}

int32_t n25dPhysicsValidate(const n25dPhysics* physics)
{
	int32_t s, i, j;
	int32_t inputs = 0, outputs = 0, vertices = 0;
	if (physics == NULL || physics->version != N25D_PHYSICS_SOURCE_VERSION ||
		physics->settingCount < 0 || physics->settingCount > N25D_PHYSICS_MAX_SETTINGS ||
		physics->dictionaryCount != physics->settingCount ||
		physics->inputCount < 0 || physics->inputCount > N25D_PHYSICS_MAX_INPUTS ||
		physics->outputCount < 0 || physics->outputCount > N25D_PHYSICS_MAX_OUTPUTS ||
		physics->vertexCount < 0 || physics->vertexCount > N25D_PHYSICS_MAX_VERTICES ||
		(physics->dictionaryCount > 0 && physics->dictionary == NULL) ||
		(physics->settingCount > 0 && physics->settings == NULL) ||
		!isfinite(physics->fps) || physics->fps <= 0.0 || physics->fps > N25D_PHYSICS_MAX_FPS ||
		!physicsVecValid(&physics->gravity) || !physicsVecValid(&physics->wind))
		return 0;
	for (i = 0; i < physics->dictionaryCount; i++)
	{
		const n25dPhysicsDictionaryEntry* entry = &physics->dictionary[i];
		if (!physicsStringValid(entry->id, sizeof(entry->id), 0) ||
			!physicsStringValid(entry->name, sizeof(entry->name), 1))
			return 0;
		for (j = 0; j < i; j++)
			if (strcmp(physics->dictionary[j].id, entry->id) == 0)
				return 0;
	}
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		int32_t dictionaryFound = 0;
		if (!physicsStringValid(setting->id, sizeof(setting->id), 0))
			return 0;
		for (i = 0; i < physics->dictionaryCount; i++)
			if (strcmp(physics->dictionary[i].id, setting->id) == 0)
				dictionaryFound = 1;
		if (!dictionaryFound)
			return 0;
		for (i = 0; i < s; i++)
			if (strcmp(physics->settings[i].id, setting->id) == 0)
				return 0;
		if (setting->inputCount < 0 || setting->inputCount > N25D_PHYSICS_MAX_INPUTS ||
			setting->outputCount < 0 || setting->outputCount > N25D_PHYSICS_MAX_OUTPUTS ||
			setting->vertexCount <= 0 || setting->vertexCount > N25D_PHYSICS_MAX_VERTICES ||
			setting->inputBase != inputs || setting->outputBase != outputs ||
			setting->vertexBase != vertices ||
			(setting->inputCount > 0 && setting->inputs == NULL) ||
			(setting->outputCount > 0 && setting->outputs == NULL) ||
			setting->vertices == NULL ||
			!physicsAddTotal(&inputs, setting->inputCount, N25D_PHYSICS_MAX_INPUTS) ||
			!physicsAddTotal(&outputs, setting->outputCount, N25D_PHYSICS_MAX_OUTPUTS) ||
			!physicsAddTotal(&vertices, setting->vertexCount, N25D_PHYSICS_MAX_VERTICES) ||
			!physicsRangeValid(&setting->normalizationPosition) ||
			!physicsRangeValid(&setting->normalizationAngle))
			return 0;
		for (i = 0; i < setting->inputCount; i++)
		{
			const n25dPhysicsInput* input = &setting->inputs[i];
			if (!physicsStringValid(input->id, sizeof(input->id), 0) ||
				!isfinite(input->weight) || input->weight < 0.0 ||
				!physicsTypeValid(input->type) ||
				(input->reflect != 0 && input->reflect != 1))
				return 0;
		}
		for (i = 0; i < setting->outputCount; i++)
		{
			const n25dPhysicsOutput* output = &setting->outputs[i];
			if (!physicsStringValid(output->id, sizeof(output->id), 0) ||
				output->vertexIndex < 1 || output->vertexIndex >= setting->vertexCount ||
				!isfinite(output->scale) || !isfinite(output->weight) || output->weight < 0.0 ||
				!physicsTypeValid(output->type) ||
				(output->reflect != 0 && output->reflect != 1))
				return 0;
		}
		for (i = 0; i < setting->vertexCount; i++)
		{
			const n25dPhysicsVertex* vertex = &setting->vertices[i];
			if (!physicsVecValid(&vertex->position) ||
				!isfinite(vertex->mobility) || vertex->mobility < 0.0 || vertex->mobility > 1.0 ||
				!isfinite(vertex->delay) || vertex->delay < 0.0 ||
				!isfinite(vertex->acceleration) || vertex->acceleration < 0.0 ||
				!isfinite(vertex->radius) || vertex->radius < 0.0)
				return 0;
		}
	}
	return inputs == physics->inputCount && outputs == physics->outputCount &&
		vertices == physics->vertexCount;
}

void n25dPhysicsFree(n25dPhysics* physics)
{
	int32_t i;
	if (physics == NULL)
		return;
	if (physics->settings != NULL)
	{
		for (i = 0; i < physics->settingCount; i++)
		{
			free(physics->settings[i].inputs);
			free(physics->settings[i].outputs);
			free(physics->settings[i].vertices);
		}
	}
	free(physics->settings);
	free(physics->dictionary);
	memset(physics, 0, sizeof(*physics));
}

typedef struct physicsWriter
{
	uint8_t* data;
	int64_t size;
	int64_t capacity;
	int32_t failed;
} physicsWriter;

static void physicsWriteBytes(physicsWriter* writer, const void* data, int32_t count)
{
	if (count < 0 || writer->size < 0 || writer->size > INT64_MAX - count)
	{
		writer->failed = 1;
		return;
	}
	if (writer->data != NULL)
	{
		if (writer->size > writer->capacity || count > writer->capacity - writer->size)
		{
			writer->failed = 1;
			return;
		}
		if (count > 0)
			memcpy(writer->data + (size_t)writer->size, data, (size_t)count);
	}
	writer->size += count;
}

static void physicsWriteU32(physicsWriter* writer, uint32_t value)
{
	uint8_t bytes[4];
	int32_t i;
	for (i = 0; i < 4; i++)
		bytes[i] = (uint8_t)((value >> (i * 8)) & 0xffu);
	physicsWriteBytes(writer, bytes, 4);
}

static void physicsWriteI32(physicsWriter* writer, int32_t value)
{
	physicsWriteU32(writer, (uint32_t)value);
}

static void physicsWriteU64(physicsWriter* writer, uint64_t value)
{
	uint8_t bytes[8];
	int32_t i;
	for (i = 0; i < 8; i++)
		bytes[i] = (uint8_t)((value >> (i * 8)) & 0xffu);
	physicsWriteBytes(writer, bytes, 8);
}

static void physicsWriteF64(physicsWriter* writer, double value)
{
	uint64_t bits = 0;
	memcpy(&bits, &value, sizeof(bits));
	physicsWriteU64(writer, bits);
}

static void physicsWriteString(physicsWriter* writer, const char* text, size_t cap,
	int32_t allowEmpty)
{
	const char* terminator;
	size_t len;
	if (!physicsStringValid(text, cap, allowEmpty))
	{
		writer->failed = 1;
		return;
	}
	terminator = (const char*)memchr(text, '\0', cap);
	len = (size_t)(terminator - text);
	physicsWriteU32(writer, (uint32_t)len);
	physicsWriteBytes(writer, text, (int32_t)len);
}

static void physicsWriteVec(physicsWriter* writer, const n25dPhysicsVec* value)
{
	physicsWriteF64(writer, value->x);
	physicsWriteF64(writer, value->y);
}

static void physicsWriteRange(physicsWriter* writer, const n25dPhysicsRange* range)
{
	physicsWriteF64(writer, range->minimum);
	physicsWriteF64(writer, range->defaultValue);
	physicsWriteF64(writer, range->maximum);
}

static void physicsWriteBody(physicsWriter* writer, const n25dPhysics* physics)
{
	int32_t s, i;
	physicsWriteI32(writer, physics->version);
	physicsWriteF64(writer, physics->fps);
	physicsWriteVec(writer, &physics->gravity);
	physicsWriteVec(writer, &physics->wind);
	physicsWriteI32(writer, physics->dictionaryCount);
	for (i = 0; i < physics->dictionaryCount; i++)
	{
		physicsWriteString(writer, physics->dictionary[i].id,
			sizeof(physics->dictionary[i].id), 0);
		physicsWriteString(writer, physics->dictionary[i].name,
			sizeof(physics->dictionary[i].name), 1);
	}
	physicsWriteI32(writer, physics->settingCount);
	physicsWriteI32(writer, physics->inputCount);
	physicsWriteI32(writer, physics->outputCount);
	physicsWriteI32(writer, physics->vertexCount);
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		physicsWriteString(writer, setting->id, sizeof(setting->id), 0);
		physicsWriteI32(writer, setting->inputBase);
		physicsWriteI32(writer, setting->outputBase);
		physicsWriteI32(writer, setting->vertexBase);
		physicsWriteI32(writer, setting->inputCount);
		physicsWriteI32(writer, setting->outputCount);
		physicsWriteI32(writer, setting->vertexCount);
		for (i = 0; i < setting->inputCount; i++)
		{
			const n25dPhysicsInput* input = &setting->inputs[i];
			physicsWriteString(writer, input->id, sizeof(input->id), 0);
			physicsWriteF64(writer, input->weight);
			physicsWriteI32(writer, input->type);
			physicsWriteI32(writer, input->reflect);
		}
		for (i = 0; i < setting->outputCount; i++)
		{
			const n25dPhysicsOutput* output = &setting->outputs[i];
			physicsWriteString(writer, output->id, sizeof(output->id), 0);
			physicsWriteI32(writer, output->vertexIndex);
			physicsWriteF64(writer, output->scale);
			physicsWriteF64(writer, output->weight);
			physicsWriteI32(writer, output->type);
			physicsWriteI32(writer, output->reflect);
		}
		for (i = 0; i < setting->vertexCount; i++)
		{
			const n25dPhysicsVertex* vertex = &setting->vertices[i];
			physicsWriteVec(writer, &vertex->position);
			physicsWriteF64(writer, vertex->mobility);
			physicsWriteF64(writer, vertex->delay);
			physicsWriteF64(writer, vertex->acceleration);
			physicsWriteF64(writer, vertex->radius);
		}
		physicsWriteRange(writer, &setting->normalizationPosition);
		physicsWriteRange(writer, &setting->normalizationAngle);
	}
}

int32_t n25dPhysicsSerialize(const n25dPhysics* physics, void** outData, int32_t* outLen)
{
	physicsWriter body = { 0 };
	physicsWriter output = { 0 };
	uint8_t* payload = NULL;
	int64_t total;
	if (outData != NULL)
		*outData = NULL;
	if (outLen != NULL)
		*outLen = 0;
	if (outData == NULL || outLen == NULL || !n25dPhysicsValidate(physics))
		return -1;
	physicsWriteBody(&body, physics);
	if (body.failed || body.size < 0 ||
		body.size > (int64_t)N25D_MAX_PHYSICS_BYTES - N25D_PHYSICS_HEADER_SIZE)
		return -1;
	total = (int64_t)N25D_PHYSICS_HEADER_SIZE + body.size;
	payload = (uint8_t*)malloc((size_t)total);
	if (payload == NULL)
		return -1;
	output.data = payload;
	output.capacity = total;
	physicsWriteBytes(&output, N25D_PHYSICS_MAGIC, N25D_PHYSICS_MAGIC_SIZE);
	physicsWriteU32(&output, (uint32_t)N25D_PHYSICS_BINARY_VERSION);
	physicsWriteU32(&output, (uint32_t)body.size);
	physicsWriteBody(&output, physics);
	if (output.failed || output.size != total)
	{
		free(payload);
		return -1;
	}
	*outData = payload;
	*outLen = (int32_t)total;
	return 0;
}

typedef struct physicsReader
{
	const uint8_t* data;
	int32_t length;
	int32_t offset;
	int32_t failed;
} physicsReader;

static uint32_t physicsLoadU32(const uint8_t* data)
{
	return (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
		((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
}

static int32_t physicsReadBytes(physicsReader* reader, void* out, int32_t count)
{
	if (reader->failed || count < 0 || reader->offset < 0 ||
		reader->offset > reader->length || count > reader->length - reader->offset)
	{
		reader->failed = 1;
		return -1;
	}
	if (count > 0)
		memcpy(out, reader->data + reader->offset, (size_t)count);
	reader->offset += count;
	return 0;
}

static int32_t physicsReadU32(physicsReader* reader, uint32_t* out)
{
	uint8_t bytes[4];
	if (physicsReadBytes(reader, bytes, 4) != 0)
		return -1;
	*out = physicsLoadU32(bytes);
	return 0;
}

static int32_t physicsReadI32(physicsReader* reader, int32_t* out)
{
	uint32_t value;
	if (physicsReadU32(reader, &value) != 0)
		return -1;
	*out = (int32_t)value;
	return 0;
}

static int32_t physicsReadF64(physicsReader* reader, double* out)
{
	uint8_t bytes[8];
	uint64_t bits = 0;
	int32_t i;
	if (physicsReadBytes(reader, bytes, 8) != 0)
		return -1;
	for (i = 0; i < 8; i++)
		bits |= (uint64_t)bytes[i] << (i * 8);
	memcpy(out, &bits, sizeof(bits));
	return 0;
}

static int32_t physicsReadVec(physicsReader* reader, n25dPhysicsVec* out)
{
	return physicsReadF64(reader, &out->x) == 0 && physicsReadF64(reader, &out->y) == 0 ? 0 : -1;
}

static int32_t physicsReadRange(physicsReader* reader, n25dPhysicsRange* out)
{
	if (physicsReadF64(reader, &out->minimum) != 0 ||
		physicsReadF64(reader, &out->defaultValue) != 0 ||
		physicsReadF64(reader, &out->maximum) != 0)
		return -1;
	return 0;
}

static int32_t physicsReadString(physicsReader* reader, char* out, size_t cap,
	int32_t allowEmpty)
{
	uint32_t len;
	if (physicsReadU32(reader, &len) != 0)
		return -1;
	if (len >= cap || (!allowEmpty && len == 0) ||
		reader->offset < 0 || reader->offset > reader->length ||
		(int64_t)len > (int64_t)(reader->length - reader->offset) ||
		(len > 0 && memchr(reader->data + reader->offset, '\0', len) != NULL))
	{
		reader->failed = 1;
		return -1;
	}
	if (len > 0)
		memcpy(out, reader->data + reader->offset, len);
	out[len] = '\0';
	reader->offset += (int32_t)len;
	return 0;
}

static void* physicsCalloc(int32_t count, size_t size)
{
	if (count <= 0)
		return NULL;
	if ((size_t)count > (size_t)-1 / size)
		return NULL;
	return calloc((size_t)count, size);
}

static int32_t physicsReadBody(physicsReader* reader, n25dPhysics* physics)
{
	int32_t dictionaryCount, settingCount, inputTotal, outputTotal, vertexTotal;
	int32_t expectedInput = 0, expectedOutput = 0, expectedVertex = 0;
	int32_t s, i;
	if (physicsReadI32(reader, &physics->version) != 0 ||
		physicsReadF64(reader, &physics->fps) != 0 ||
		physicsReadVec(reader, &physics->gravity) != 0 ||
		physicsReadVec(reader, &physics->wind) != 0 ||
		physicsReadI32(reader, &dictionaryCount) != 0)
		return -1;
	if (dictionaryCount < 0 || dictionaryCount > N25D_PHYSICS_MAX_SETTINGS)
		return -1;
	physics->dictionaryCount = dictionaryCount;
	physics->dictionary = (n25dPhysicsDictionaryEntry*)physicsCalloc(dictionaryCount,
		sizeof(*physics->dictionary));
	if (dictionaryCount > 0 && physics->dictionary == NULL)
		return -1;
	for (i = 0; i < dictionaryCount; i++)
		if (physicsReadString(reader, physics->dictionary[i].id,
			sizeof(physics->dictionary[i].id), 0) != 0 ||
			physicsReadString(reader, physics->dictionary[i].name,
			sizeof(physics->dictionary[i].name), 1) != 0)
			return -1;
	if (physicsReadI32(reader, &settingCount) != 0 ||
		physicsReadI32(reader, &inputTotal) != 0 ||
		physicsReadI32(reader, &outputTotal) != 0 ||
		physicsReadI32(reader, &vertexTotal) != 0)
		return -1;
	if (settingCount < 0 || settingCount > N25D_PHYSICS_MAX_SETTINGS ||
		inputTotal < 0 || inputTotal > N25D_PHYSICS_MAX_INPUTS ||
		outputTotal < 0 || outputTotal > N25D_PHYSICS_MAX_OUTPUTS ||
		vertexTotal < 0 || vertexTotal > N25D_PHYSICS_MAX_VERTICES ||
		dictionaryCount != settingCount)
		return -1;
	physics->settingCount = settingCount;
	physics->inputCount = inputTotal;
	physics->outputCount = outputTotal;
	physics->vertexCount = vertexTotal;
	physics->settings = (n25dPhysicsSetting*)physicsCalloc(settingCount,
		sizeof(*physics->settings));
	if (settingCount > 0 && physics->settings == NULL)
		return -1;
	for (s = 0; s < settingCount; s++)
	{
		n25dPhysicsSetting* setting = &physics->settings[s];
		if (physicsReadString(reader, setting->id, sizeof(setting->id), 0) != 0 ||
			physicsReadI32(reader, &setting->inputBase) != 0 ||
			physicsReadI32(reader, &setting->outputBase) != 0 ||
			physicsReadI32(reader, &setting->vertexBase) != 0 ||
			physicsReadI32(reader, &setting->inputCount) != 0 ||
			physicsReadI32(reader, &setting->outputCount) != 0 ||
			physicsReadI32(reader, &setting->vertexCount) != 0)
			return -1;
		if (setting->inputCount < 0 || setting->inputCount > N25D_PHYSICS_MAX_INPUTS ||
			setting->outputCount < 0 || setting->outputCount > N25D_PHYSICS_MAX_OUTPUTS ||
			setting->vertexCount <= 0 || setting->vertexCount > N25D_PHYSICS_MAX_VERTICES ||
			setting->inputBase != expectedInput || setting->outputBase != expectedOutput ||
			setting->vertexBase != expectedVertex ||
			!physicsAddTotal(&expectedInput, setting->inputCount, N25D_PHYSICS_MAX_INPUTS) ||
			!physicsAddTotal(&expectedOutput, setting->outputCount, N25D_PHYSICS_MAX_OUTPUTS) ||
			!physicsAddTotal(&expectedVertex, setting->vertexCount, N25D_PHYSICS_MAX_VERTICES))
			return -1;
		setting->inputs = (n25dPhysicsInput*)physicsCalloc(setting->inputCount,
			sizeof(*setting->inputs));
		setting->outputs = (n25dPhysicsOutput*)physicsCalloc(setting->outputCount,
			sizeof(*setting->outputs));
		setting->vertices = (n25dPhysicsVertex*)physicsCalloc(setting->vertexCount,
			sizeof(*setting->vertices));
		if ((setting->inputCount > 0 && setting->inputs == NULL) ||
			(setting->outputCount > 0 && setting->outputs == NULL) || setting->vertices == NULL)
			return -1;
		for (i = 0; i < setting->inputCount; i++)
		{
			n25dPhysicsInput* input = &setting->inputs[i];
			if (physicsReadString(reader, input->id, sizeof(input->id), 0) != 0 ||
				physicsReadF64(reader, &input->weight) != 0 ||
				physicsReadI32(reader, &input->type) != 0 ||
				physicsReadI32(reader, &input->reflect) != 0)
				return -1;
		}
		for (i = 0; i < setting->outputCount; i++)
		{
			n25dPhysicsOutput* output = &setting->outputs[i];
			if (physicsReadString(reader, output->id, sizeof(output->id), 0) != 0 ||
				physicsReadI32(reader, &output->vertexIndex) != 0 ||
				physicsReadF64(reader, &output->scale) != 0 ||
				physicsReadF64(reader, &output->weight) != 0 ||
				physicsReadI32(reader, &output->type) != 0 ||
				physicsReadI32(reader, &output->reflect) != 0)
				return -1;
		}
		for (i = 0; i < setting->vertexCount; i++)
		{
			n25dPhysicsVertex* vertex = &setting->vertices[i];
			if (physicsReadVec(reader, &vertex->position) != 0 ||
				physicsReadF64(reader, &vertex->mobility) != 0 ||
				physicsReadF64(reader, &vertex->delay) != 0 ||
				physicsReadF64(reader, &vertex->acceleration) != 0 ||
				physicsReadF64(reader, &vertex->radius) != 0)
				return -1;
		}
		if (physicsReadRange(reader, &setting->normalizationPosition) != 0 ||
			physicsReadRange(reader, &setting->normalizationAngle) != 0)
			return -1;
	}
	if (expectedInput != inputTotal || expectedOutput != outputTotal ||
		expectedVertex != vertexTotal || reader->offset != reader->length ||
		!n25dPhysicsValidate(physics))
		return -1;
	return 0;
}

int32_t n25dPhysicsDeserialize(const void* data, int32_t dataLen, n25dPhysics* out)
{
	const uint8_t* bytes = (const uint8_t*)data;
	physicsReader reader;
	n25dPhysics parsed;
	uint32_t binaryVersion, bodyLength;
	if (out == NULL)
		return -1;
	memset(out, 0, sizeof(*out));
	memset(&parsed, 0, sizeof(parsed));
	if (data == NULL || dataLen < N25D_PHYSICS_HEADER_SIZE ||
		dataLen > N25D_MAX_PHYSICS_BYTES ||
		memcmp(bytes, N25D_PHYSICS_MAGIC, N25D_PHYSICS_MAGIC_SIZE) != 0)
		return -1;
	binaryVersion = physicsLoadU32(bytes + N25D_PHYSICS_MAGIC_SIZE);
	bodyLength = physicsLoadU32(bytes + N25D_PHYSICS_MAGIC_SIZE + 4);
	if (binaryVersion != (uint32_t)N25D_PHYSICS_BINARY_VERSION ||
		(int64_t)bodyLength + N25D_PHYSICS_HEADER_SIZE != (int64_t)dataLen)
		return -1;
	reader.data = bytes;
	reader.length = dataLen;
	reader.offset = N25D_PHYSICS_HEADER_SIZE;
	reader.failed = 0;
	if (physicsReadBody(&reader, &parsed) != 0 || reader.failed)
	{
		n25dPhysicsFree(&parsed);
		return -1;
	}
	*out = parsed;
	return 0;
}

int32_t n25dPhysicsClone(n25dPhysics* out, const n25dPhysics* source)
{
	void* payload = NULL;
	int32_t payloadLen = 0;
	n25dPhysics copy = { 0 };
	int32_t rc;
	if (out == NULL)
		return -1;
	if (source == NULL)
	{
		if (out == source)
			n25dPhysicsFree(out);
		else
			memset(out, 0, sizeof(*out));
		return 0;
	}
	//Serialize before touching out so source == out is a safe self-clone.
	if (n25dPhysicsSerialize(source, &payload, &payloadLen) != 0)
	{
		if (out == source)
			n25dPhysicsFree(out);
		else
			memset(out, 0, sizeof(*out));
		return -1;
	}
	rc = n25dPhysicsDeserialize(payload, payloadLen, &copy);
	free(payload);
	if (rc != 0)
	{
		if (out == source)
			n25dPhysicsFree(out);
		else
			memset(out, 0, sizeof(*out));
		return -1;
	}
	if (out == source)
		n25dPhysicsFree(out);
	else
		memset(out, 0, sizeof(*out));
	*out = copy;
	return 0;
}
