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
// Deterministic native physics definitions, binary encoding, and spring evaluation.
#include "n25d.h"

#include <limits.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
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

// Native spring evaluation: shared by converter adapters and n25dInstance.
#define N25D_PHYSICS_PI 3.14159265358979323846264338327950288

#if defined(__GNUC__)
__attribute__((format(printf, 3, 4)))
#endif
static void physicsEvalMsg(char* msg, int32_t len, const char* fmt, ...)
{
	va_list ap;
	if (msg == NULL || len <= 0)
		return;
	msg[0] = 0;
	if (fmt == NULL)
		return;
	va_start(ap, fmt);
	vsnprintf(msg, (size_t)len, fmt, ap);
	va_end(ap);
}

static int32_t physicsEvalFail(char* msg, int32_t len, const char* why)
{
	physicsEvalMsg(msg, len, "physics: %s", why);
	return -1;
}

static int32_t physicsSpringFinite(const n25dPhysicsSpring* spring)
{
	return spring != NULL && isfinite(spring->x) && isfinite(spring->y) &&
		isfinite(spring->vx) && isfinite(spring->vy) &&
		isfinite(spring->lastGravityX) && isfinite(spring->lastGravityY);
}

static int32_t physicsSpringDeadzoneFinite(const n25dPhysicsSpring* spring)
{
	return spring != NULL && isfinite(spring->previousX) && isfinite(spring->previousY);
}

static int32_t physicsDeadzoneConfigValid(const n25dPhysicsDeadzoneConfig* config)
{
	if (config == NULL || (config->enabled != 0 && config->enabled != 1) ||
		!isfinite(config->sleepVelocity) || !isfinite(config->wakeVelocity) ||
		!isfinite(config->sleepInput) || !isfinite(config->wakeInput) ||
		!isfinite(config->sleepForce) || !isfinite(config->wakeForce) ||
		!isfinite(config->sleepDisplacement) || !isfinite(config->wakeDisplacement) ||
		!isfinite(config->dwell) || config->sleepVelocity < 0.0 ||
		config->wakeVelocity < 0.0 || config->sleepInput < 0.0 ||
		config->wakeInput < 0.0 || config->sleepForce < 0.0 ||
		config->wakeForce < 0.0 || config->sleepDisplacement < 0.0 ||
		config->wakeDisplacement < 0.0 || config->dwell < 0.0)
		return 0;
	if (!config->enabled)
		return 1;
	return config->dwell > 0.0 && config->sleepVelocity < config->wakeVelocity &&
		config->sleepInput < config->wakeInput && config->sleepForce < config->wakeForce &&
		config->sleepDisplacement < config->wakeDisplacement;
}

void n25dPhysicsDeadzoneDefault(n25dPhysicsDeadzoneConfig* config)
{
	if (config == NULL)
		return;
	config->enabled = 1;
	config->sleepVelocity = N25D_PHYSICS_DEADZONE_SLEEP_VELOCITY;
	config->wakeVelocity = N25D_PHYSICS_DEADZONE_WAKE_VELOCITY;
	config->sleepInput = N25D_PHYSICS_DEADZONE_SLEEP_INPUT;
	config->wakeInput = N25D_PHYSICS_DEADZONE_WAKE_INPUT;
	config->sleepForce = N25D_PHYSICS_DEADZONE_SLEEP_FORCE;
	config->wakeForce = N25D_PHYSICS_DEADZONE_WAKE_FORCE;
	config->sleepDisplacement = N25D_PHYSICS_DEADZONE_SLEEP_DISPLACEMENT;
	config->wakeDisplacement = N25D_PHYSICS_DEADZONE_WAKE_DISPLACEMENT;
	config->dwell = N25D_PHYSICS_DEADZONE_DWELL;
}

void n25dPhysicsStateWakeChain(n25dPhysicsState* state, int32_t settingIndex)
{
	n25dPhysicsChainState* chain;
	if (state == NULL || settingIndex < 0 || settingIndex >= state->chainCount ||
		state->chainCount > N25D_PHYSICS_MAX_SETTINGS)
		return;
	chain = &state->chains[settingIndex];
	chain->calm = 0;
	chain->calmTime = 0.0;
}

void n25dPhysicsStateWake(n25dPhysicsState* state)
{
	int32_t s;
	if (state == NULL)
		return;
	for (s = 0; s < state->chainCount && s < N25D_PHYSICS_MAX_SETTINGS; s++)
		n25dPhysicsStateWakeChain(state, s);
}

int32_t n25dPhysicsStateSetDeadzone(n25dPhysicsState* state,
	const n25dPhysicsDeadzoneConfig* config)
{
	n25dPhysicsDeadzoneConfig next = { 0 };
	if (state == NULL)
		return -1;
	if (config != NULL)
	{
		if (!physicsDeadzoneConfigValid(config))
			return -1;
		next = *config;
	}
	state->deadzone = next;
	n25dPhysicsStateWake(state);
	return 0;
}

int32_t n25dPhysicsStateChainCalm(const n25dPhysicsState* state, int32_t settingIndex)
{
	const n25dPhysicsChainState* chain;
	if (state == NULL || settingIndex < 0 || settingIndex >= state->chainCount ||
		state->chainCount > N25D_PHYSICS_MAX_SETTINGS ||
		(state->count > 0 && state->springs == NULL))
		return -1;
	chain = &state->chains[settingIndex];
	if (chain->vertexBase < 0 || chain->vertexBase >= state->count)
		return -1;
	return chain->calm != 0;
}

static double physicsDirection(double fromX, double fromY, double toX, double toY)
{
	double angle = atan2(toY, toX) - atan2(fromY, fromX);
	if (angle < -N25D_PHYSICS_PI)
		angle += 2.0 * N25D_PHYSICS_PI;
	else if (angle > N25D_PHYSICS_PI)
		angle -= 2.0 * N25D_PHYSICS_PI;
	return angle;
}

static void physicsRotate(double* x, double* y, double angle)
{
	double c = cos(angle);
	double s = sin(angle);
	double oldX = *x;
	double oldY = *y;
	*x = oldX * c - oldY * s;
	//Keep the same component evaluation order as the reference equations.
	*y = *x * s + oldY * c;
}

static double physicsNormalize(double value, double parameterMinimum,
	double parameterMaximum, const n25dPhysicsRange* range, int32_t reflect)
{
	double low = parameterMinimum < parameterMaximum ? parameterMinimum : parameterMaximum;
	double high = parameterMinimum < parameterMaximum ? parameterMaximum : parameterMinimum;
	double rangeLow = range->minimum < range->maximum ? range->minimum : range->maximum;
	double rangeHigh = range->minimum < range->maximum ? range->maximum : range->minimum;
	double midpoint = (low + high) * 0.5;
	double offset;
	double result = range->defaultValue;

	if (value < low)
		value = low;
	else if (value > high)
		value = high;
	offset = value - midpoint;
	if (offset > 0.0 && high != midpoint)
		result = offset * (rangeHigh - range->defaultValue) / (high - midpoint) + range->defaultValue;
	else if (offset < 0.0 && low != midpoint)
		result = offset * (rangeLow - range->defaultValue) / (low - midpoint) + range->defaultValue;
	//The source normalization convention negates the unreflected result.
	return reflect ? result : -result;
}

static int32_t physicsIdLength(const char* id)
{
	int32_t len = 0;
	if (id == NULL)
		return 0;
	while (len < N25D_PHYSICS_ID_LEN && id[len] != 0)
		len++;
	return len;
}

static int32_t physicsParamFind(const n25dPhysicsParam* params, int32_t paramCount,
	const char* id)
{
	int32_t idLen = physicsIdLength(id);
	int32_t i;
	if (idLen <= 0 || idLen >= N25D_PHYSICS_ID_LEN)
		return -1;
	for (i = 0; i < paramCount; i++)
		if (params[i].id != NULL && params[i].idLen == idLen &&
			memcmp(params[i].id, id, (size_t)idLen) == 0)
			return i;
	return -1;
}

static int32_t physicsParamReferenced(const n25dPhysics* physics,
	const n25dPhysicsParam* param)
{
	int32_t s, i;
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		for (i = 0; i < setting->inputCount; i++)
		{
			const char* id = setting->inputs[i].id;
			int32_t len = physicsIdLength(id);
			if (len == param->idLen && len > 0 &&
				memcmp(param->id, id, (size_t)len) == 0)
				return 1;
		}
		for (i = 0; i < setting->outputCount; i++)
		{
			const char* id = setting->outputs[i].id;
			int32_t len = physicsIdLength(id);
			if (len == param->idLen && len > 0 &&
				memcmp(param->id, id, (size_t)len) == 0)
				return 1;
		}
	}
	return 0;
}

static int32_t physicsParamFiniteValid(const n25dPhysicsParam* param)
{
	return isfinite((double)param->value) && isfinite((double)param->minimum) &&
		isfinite((double)param->maximum) && isfinite((double)param->defaultValue) &&
		param->minimum <= param->maximum &&
		param->defaultValue >= param->minimum && param->defaultValue <= param->maximum;
}

static int32_t physicsValidateParams(const n25dPhysics* physics,
	const n25dPhysicsParam* params, int32_t paramCount, char* msg, int32_t msgLen)
{
	int32_t i, j, s;
	if (paramCount < 0 || paramCount > N25D_PHYSICS_MAX_PARAMS ||
		(paramCount > 0 && params == NULL))
		return physicsEvalFail(msg, msgLen, "parameter table outside bounds");
	for (i = 0; i < paramCount; i++)
	{
		if (params[i].idLen < 0)
			return physicsEvalFail(msg, msgLen, "invalid parameter table entry");
		//Unnamed and unreferenced entries stay in the caller's table for
		//write-back, but do not make an otherwise valid physics update fail.
		if (params[i].idLen == 0 || params[i].id == NULL ||
			params[i].idLen >= N25D_PHYSICS_ID_LEN ||
			!physicsParamReferenced(physics, &params[i]))
			continue;
		if (!physicsParamFiniteValid(&params[i]))
			return physicsEvalFail(msg, msgLen, "invalid parameter table entry");
		for (j = 0; j < i; j++)
			if (params[j].id != NULL && params[i].idLen == params[j].idLen &&
				memcmp(params[i].id, params[j].id, (size_t)params[i].idLen) == 0)
				return physicsEvalFail(msg, msgLen, "duplicate parameter Id");
	}
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		for (i = 0; i < setting->inputCount; i++)
			if (physicsParamFind(params, paramCount, setting->inputs[i].id) < 0)
				return physicsEvalFail(msg, msgLen, "input parameter Id is unresolved");
		for (i = 0; i < setting->outputCount; i++)
			if (physicsParamFind(params, paramCount, setting->outputs[i].id) < 0)
				return physicsEvalFail(msg, msgLen, "output parameter Id is unresolved");
	}
	return 0;
}

static int32_t physicsValidateDocument(const n25dPhysics* physics, char* msg, int32_t msgLen)
{
	//The core validator is the single semantic contract for parsed JSON,
	//deserialized native payloads, and evaluator calls.
	if (!n25dPhysicsValidate(physics))
		return physicsEvalFail(msg, msgLen, "invalid native physics definition");
	return 0;
}

int32_t n25dPhysicsValidateParams(const n25dPhysics* physics,
	const n25dPhysicsParam* params, int32_t paramCount, char* msg, int32_t msgLen)
{
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	return physicsValidateParams(physics, params, paramCount, msg, msgLen);
}

static int32_t physicsModelParamFind(const n25dModel* model, const char* id)
{
	int32_t idLen = physicsIdLength(id);
	int32_t i;
	if (idLen <= 0 || idLen >= N25D_PHYSICS_ID_LEN || model->nParam == NULL)
		return -1;
	for (i = 0; i < model->nParamC; i++)
	{
		const n25dParam* param = &model->nParam[i];
		if (param->name != NULL && param->name_len == idLen &&
			memcmp(param->name, id, (size_t)idLen) == 0)
			return i;
	}
	return -1;
}

//The calm fast paths cannot allocate the evaluator's parameter table. Walk
//the borrowed model directly while applying the same referenced-entry rules.
int32_t n25dPhysicsValidateModelParams(const n25dPhysics* physics,
	const n25dModel* model, const float* values, char* msg, int32_t msgLen)
{
	int32_t i, j, s;
	int32_t count;
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	if (model == NULL)
		return physicsEvalFail(msg, msgLen, "missing model parameter bus");
	count = model->nParamC;
	if (count < 0 || count > N25D_PHYSICS_MAX_PARAMS ||
		(count > 0 && model->nParam == NULL))
		return physicsEvalFail(msg, msgLen, "parameter table outside bounds");
	for (i = 0; i < count; i++)
	{
		const n25dParam* source = &model->nParam[i];
		n25dPhysicsParam view;
		if (source->name_len < 0 || source->name_len >= N25D_PHYSICS_ID_LEN ||
			(source->name_len > 0 && source->name == NULL))
			return physicsEvalFail(msg, msgLen, "invalid parameter table entry");
		view.id = source->name_len > 0 ? source->name : NULL;
		view.idLen = source->name_len;
		view.value = values != NULL ? values[i] : source->param_cur;
		view.minimum = source->param_min;
		view.maximum = source->param_max;
		view.defaultValue = source->param_def;
		if (view.idLen == 0 || view.id == NULL ||
			!physicsParamReferenced(physics, &view))
			continue;
		if (!physicsParamFiniteValid(&view))
			return physicsEvalFail(msg, msgLen, "invalid parameter table entry");
		for (j = 0; j < i; j++)
		{
			const n25dParam* previous = &model->nParam[j];
			if (previous->name != NULL && view.idLen == previous->name_len &&
				memcmp(view.id, previous->name, (size_t)view.idLen) == 0)
				return physicsEvalFail(msg, msgLen, "duplicate parameter Id");
		}
	}
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		for (i = 0; i < setting->inputCount; i++)
			if (physicsModelParamFind(model, setting->inputs[i].id) < 0)
				return physicsEvalFail(msg, msgLen, "input parameter Id is unresolved");
		for (i = 0; i < setting->outputCount; i++)
			if (physicsModelParamFind(model, setting->outputs[i].id) < 0)
				return physicsEvalFail(msg, msgLen, "output parameter Id is unresolved");
	}
	return 0;
}

//FNV-1a over semantic layout fields, with integer bytes in little-endian order.
//Fps is provenance only and evaluation is fixed at N25D_PHYSICS_REFERENCE_FPS.
//Gravity and wind are live forces rather than layout identity: changing them
//wakes calm chains without invalidating an otherwise matching spring state.
static void physicsHashBytes(uint64_t* hash, const void* data, size_t size)
{
	const unsigned char* bytes = (const unsigned char*)data;
	size_t i;
	for (i = 0; i < size; i++)
	{
		*hash ^= (uint64_t)bytes[i];
		*hash *= 1099511628211ULL;
	}
}

static void physicsHashU32(uint64_t* hash, int32_t value)
{
	uint32_t bits = (uint32_t)value;
	int32_t i;
	for (i = 0; i < 4; i++)
	{
		*hash ^= (uint64_t)((bits >> (i * 8)) & 0xffu);
		*hash *= 1099511628211ULL;
	}
}

static void physicsHashU64(uint64_t* hash, uint64_t value)
{
	int32_t i;
	for (i = 0; i < 8; i++)
	{
		*hash ^= (uint64_t)((value >> (i * 8)) & 0xffu);
		*hash *= 1099511628211ULL;
	}
}

static void physicsHashDouble(uint64_t* hash, double value)
{
	uint64_t bits = 0;
	size_t size = sizeof(value) < sizeof(bits) ? sizeof(value) : sizeof(bits);
	memcpy(&bits, &value, size);
	physicsHashU64(hash, bits);
}

static void physicsHashString(uint64_t* hash, const char* text, size_t cap)
{
	size_t len = 0;
	if (text == NULL)
	{
		physicsHashU64(hash, 0);
		physicsHashU32(hash, 1);
		return;
	}
	while (len < cap && text[len] != 0)
		len++;
	physicsHashU64(hash, (uint64_t)len);
	if (len > 0)
		physicsHashBytes(hash, text, len);
	physicsHashU32(hash, len == cap ? 1 : 0);
}

static void physicsHashRange(uint64_t* hash, const n25dPhysicsRange* range)
{
	physicsHashDouble(hash, range->minimum);
	physicsHashDouble(hash, range->defaultValue);
	physicsHashDouble(hash, range->maximum);
}

static uint64_t physicsLayoutHash(const n25dPhysics* physics)
{
	uint64_t hash = 14695981039346656037ULL;
	int32_t s, i;
	physicsHashU32(&hash, physics->version);
	physicsHashU32(&hash, physics->dictionaryCount);
	physicsHashU32(&hash, physics->settingCount);
	physicsHashU32(&hash, physics->inputCount);
	physicsHashU32(&hash, physics->outputCount);
	physicsHashU32(&hash, physics->vertexCount);
	for (s = 0; s < physics->dictionaryCount; s++)
	{
		const n25dPhysicsDictionaryEntry* entry = &physics->dictionary[s];
		physicsHashString(&hash, entry->id, sizeof(entry->id));
		physicsHashString(&hash, entry->name, sizeof(entry->name));
	}
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		physicsHashString(&hash, setting->id, sizeof(setting->id));
		physicsHashU32(&hash, setting->inputBase);
		physicsHashU32(&hash, setting->outputBase);
		physicsHashU32(&hash, setting->vertexBase);
		physicsHashU32(&hash, setting->inputCount);
		physicsHashU32(&hash, setting->outputCount);
		physicsHashU32(&hash, setting->vertexCount);
		for (i = 0; i < setting->inputCount; i++)
		{
			const n25dPhysicsInput* input = &setting->inputs[i];
			physicsHashString(&hash, input->id, sizeof(input->id));
			physicsHashDouble(&hash, input->weight);
			physicsHashU32(&hash, input->type);
			physicsHashU32(&hash, input->reflect);
		}
		for (i = 0; i < setting->outputCount; i++)
		{
			const n25dPhysicsOutput* output = &setting->outputs[i];
			physicsHashString(&hash, output->id, sizeof(output->id));
			physicsHashU32(&hash, output->vertexIndex);
			physicsHashDouble(&hash, output->scale);
			physicsHashDouble(&hash, output->weight);
			physicsHashU32(&hash, output->type);
			physicsHashU32(&hash, output->reflect);
		}
		for (i = 0; i < setting->vertexCount; i++)
		{
			const n25dPhysicsVertex* vertex = &setting->vertices[i];
			physicsHashDouble(&hash, vertex->position.x);
			physicsHashDouble(&hash, vertex->position.y);
			physicsHashDouble(&hash, vertex->mobility);
			physicsHashDouble(&hash, vertex->delay);
			physicsHashDouble(&hash, vertex->acceleration);
			physicsHashDouble(&hash, vertex->radius);
		}
		physicsHashRange(&hash, &setting->normalizationPosition);
		physicsHashRange(&hash, &setting->normalizationAngle);
	}
	return hash;
}

int32_t n25dPhysicsStateInit(n25dPhysicsState* state, const n25dPhysics* physics,
	char* msg, int32_t msgLen)
{
	int32_t i, s, j;
	double gravityLength;
	n25dPhysicsDeadzoneConfig deadzone;
	if (state == NULL || physics == NULL)
		return physicsEvalFail(msg, msgLen, "missing state or document");
	deadzone = state->deadzone;
	if (!physicsDeadzoneConfigValid(&deadzone))
		return physicsEvalFail(msg, msgLen, "invalid deadzone config");
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	//The public precondition makes this initialized-state check valid. Do not
	//zero unconditionally: a live state must be rejected without leaking it.
	//A config may be installed before StateInit and is preserved here.
	if (state->springs != NULL || state->count != 0 || state->layoutHash != 0 ||
		state->chainCount != 0)
		return physicsEvalFail(msg, msgLen, "state is already initialized");
	if (physics->vertexCount < 0 || physics->vertexCount > N25D_PHYSICS_MAX_VERTICES)
		return physicsEvalFail(msg, msgLen, "document vertex count outside bounds");
	state->chainCount = 0;
	memset(state->chains, 0, sizeof(state->chains));
	state->deadzone = deadzone;
	state->springs = (n25dPhysicsSpring*)physicsCalloc(physics->vertexCount, sizeof(*state->springs));
	if (physics->vertexCount > 0 && state->springs == NULL)
		return physicsEvalFail(msg, msgLen, "out of memory for spring state");
	gravityLength = hypot(physics->gravity.x, physics->gravity.y);
	state->chainCount = physics->settingCount;
	for (s = 0; s < physics->settingCount; s++)
	{
		const n25dPhysicsSetting* setting = &physics->settings[s];
		n25dPhysicsChainState* chain = &state->chains[s];
		chain->vertexBase = setting->vertexBase;
		chain->gravityX = physics->gravity.x;
		chain->gravityY = physics->gravity.y;
		chain->windX = physics->wind.x;
		chain->windY = physics->wind.y;
		for (j = 0; j < setting->vertexCount; j++)
		{
			const n25dPhysicsVertex* vertex = &setting->vertices[j];
			n25dPhysicsSpring* spring = &state->springs[setting->vertexBase + j];
			spring->x = vertex->position.x;
			spring->y = vertex->position.y;
			spring->previousX = spring->x;
			spring->previousY = spring->y;
			spring->vx = 0.0;
			spring->vy = 0.0;
			if (gravityLength > 0.0 && isfinite(gravityLength))
			{
				spring->lastGravityX = -physics->gravity.x / gravityLength;
				spring->lastGravityY = -physics->gravity.y / gravityLength;
			}
			else
			{
				spring->lastGravityX = 0.0;
				spring->lastGravityY = 1.0;
			}
			if (!physicsSpringFinite(spring))
			{
				n25dPhysicsStateFree(state);
				return physicsEvalFail(msg, msgLen, "non-finite initial spring state");
			}
		}
	}
	state->count = physics->vertexCount;
	for (i = 0; i < state->count; i++)
		if (!physicsSpringFinite(&state->springs[i]))
		{
			n25dPhysicsStateFree(state);
			return physicsEvalFail(msg, msgLen, "invalid initial spring state");
		}
	state->layoutHash = physicsLayoutHash(physics);
	physicsEvalMsg(msg, msgLen, "ok");
	return 0;
}

void n25dPhysicsStateFree(n25dPhysicsState* state)
{
	if (state == NULL)
		return;
	free(state->springs);
	memset(state, 0, sizeof(*state));
}

static int32_t physicsChainFinite(const n25dPhysicsChainState* chain)
{
	return chain != NULL && (chain->calm == 0 || chain->calm == 1) &&
		(chain->haveInput == 0 || chain->haveInput == 1) &&
		isfinite(chain->calmTime) && chain->calmTime >= 0.0 &&
		isfinite(chain->inputX) && isfinite(chain->inputY) &&
		isfinite(chain->inputAngle) && isfinite(chain->gravityX) &&
		isfinite(chain->gravityY) && isfinite(chain->windX) && isfinite(chain->windY);
}

static int32_t physicsValidateState(const n25dPhysics* physics, const n25dPhysicsState* state,
	char* msg, int32_t msgLen)
{
	int32_t i, s;
	if (state == NULL || state->count != physics->vertexCount ||
		(state->count > 0 && state->springs == NULL) ||
		state->chainCount != physics->settingCount ||
		state->layoutHash != physicsLayoutHash(physics) ||
		!physicsDeadzoneConfigValid(&state->deadzone))
		return physicsEvalFail(msg, msgLen, "state does not match document layout");
	for (s = 0; s < physics->settingCount; s++)
		if (!physicsChainFinite(&state->chains[s]) ||
			state->chains[s].vertexBase != physics->settings[s].vertexBase)
			return physicsEvalFail(msg, msgLen, "invalid chain runtime state");
	for (i = 0; i < state->count; i++)
		if (!physicsSpringFinite(&state->springs[i]) ||
			(state->deadzone.enabled && !physicsSpringDeadzoneFinite(&state->springs[i])))
			return physicsEvalFail(msg, msgLen, "non-finite spring state");
	return 0;
}

int32_t n25dPhysicsValidateState(const n25dPhysics* physics, const n25dPhysicsState* state,
	char* msg, int32_t msgLen)
{
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	return physicsValidateState(physics, state, msg, msgLen);
}

//Output composition is shared by fixed-step evaluation and render-only
//publication. The fixed-step spring equations are deliberately unchanged.
static int32_t physicsWriteOutputs(const n25dPhysics* physics,
	const n25dPhysicsSetting* setting, const n25dPhysicsSpring* springs,
	n25dPhysicsParam* params, int32_t paramCount)
{
	int32_t i;
	for (i = 0; i < setting->outputCount; i++)
	{
		const n25dPhysicsOutput* output = &setting->outputs[i];
		const n25dPhysicsSpring* spring = &springs[setting->vertexBase + output->vertexIndex];
		const n25dPhysicsSpring* previous = &springs[setting->vertexBase + output->vertexIndex - 1];
		int32_t index = physicsParamFind(params, paramCount, output->id);
		n25dPhysicsParam* param = &params[index];
		double deltaX = spring->x - previous->x;
		double deltaY = spring->y - previous->y;
		double raw, weight, value;
		if (!isfinite(deltaX) || !isfinite(deltaY))
			return -1;
		if (output->type == N25D_PHYSICS_X)
			raw = deltaX;
		else if (output->type == N25D_PHYSICS_Y)
			raw = deltaY;
		else
		{
			double fromX, fromY;
			if (output->vertexIndex >= 2)
			{
				const n25dPhysicsSpring* before = &springs[setting->vertexBase + output->vertexIndex - 2];
				fromX = previous->x - before->x;
				fromY = previous->y - before->y;
				if (!isfinite(fromX) || !isfinite(fromY))
					return -1;
			}
			else
			{
				fromX = -physics->gravity.x;
				fromY = -physics->gravity.y;
			}
			raw = physicsDirection(fromX, fromY, deltaX, deltaY);
		}
		if (output->reflect)
			raw = -raw;
		//Reference applies Reflect before scale: translationScale is zero for
		//X/Y, while source Scale is angleScale for Angle.
		if (output->type == N25D_PHYSICS_X || output->type == N25D_PHYSICS_Y)
			raw *= 0.0;
		else
			raw *= output->scale;
		if (!isfinite(raw))
			return -1;
		if (raw < (double)param->minimum)
			raw = (double)param->minimum;
		else if (raw > (double)param->maximum)
			raw = (double)param->maximum;
		weight = output->weight / 100.0;
		if (weight >= 1.0)
			value = raw;
		else
			value = (double)param->value * (1.0 - weight) + raw * weight;
		if (value < (double)param->minimum)
			value = (double)param->minimum;
		else if (value > (double)param->maximum)
			value = (double)param->maximum;
		if (!isfinite(value) || !isfinite((double)(float)value))
			return -1;
		param->value = (float)value;
	}
	return 0;
}

static double physicsMax3(double a, double b, double c)
{
	double result = fabs(a);
	if (fabs(b) > result)
		result = fabs(b);
	if (fabs(c) > result)
		result = fabs(c);
	return result;
}

static double physicsChainVelocity(const n25dPhysicsSetting* setting,
	const n25dPhysicsSpring* springs)
{
	double result = 0.0;
	int32_t j;
	for (j = 0; j < setting->vertexCount; j++)
	{
		const n25dPhysicsSpring* spring = &springs[setting->vertexBase + j];
		double speed = hypot(spring->vx, spring->vy);
		if (speed > result)
			result = speed;
	}
	return result;
}

static double physicsChainDisplacement(const n25dPhysicsSetting* setting,
	const n25dPhysicsSpring* springs)
{
	double result = 0.0;
	int32_t j;
	for (j = 0; j < setting->vertexCount; j++)
	{
		const n25dPhysicsSpring* spring = &springs[setting->vertexBase + j];
		double distance = hypot(spring->x - spring->previousX,
			spring->y - spring->previousY);
		if (distance > result)
			result = distance;
	}
	return result;
}

static double physicsInputDelta(const n25dPhysicsChainState* chain,
	double inputX, double inputY, double inputAngle)
{
	return physicsMax3(inputX - chain->inputX, inputY - chain->inputY,
		inputAngle - chain->inputAngle);
}

static double physicsForceDelta(const n25dPhysicsChainState* chain,
	const n25dPhysics* physics)
{
	double result = fabs(physics->gravity.x - chain->gravityX);
	double value = fabs(physics->gravity.y - chain->gravityY);
	if (value > result) result = value;
	value = fabs(physics->wind.x - chain->windX);
	if (value > result) result = value;
	value = fabs(physics->wind.y - chain->windY);
	if (value > result) result = value;
	return result;
}

static void physicsChainRememberForces(n25dPhysicsChainState* chain,
	const n25dPhysics* physics)
{
	chain->gravityX = physics->gravity.x;
	chain->gravityY = physics->gravity.y;
	chain->windX = physics->wind.x;
	chain->windY = physics->wind.y;
}

static int32_t physicsEvaluateInputs(const n25dPhysicsSetting* setting,
	const n25dPhysicsParam* params, int32_t paramCount,
	double* outX, double* outY, double* outAngle, double* outDirectionX, double* outDirectionY)
{
	double inputX = 0.0, inputY = 0.0, inputAngle = 0.0;
	double angleRadians, directionX, directionY;
	int32_t i;
	for (i = 0; i < setting->inputCount; i++)
	{
		const n25dPhysicsInput* input = &setting->inputs[i];
		int32_t index = physicsParamFind(params, paramCount, input->id);
		const n25dPhysicsParam* param = &params[index];
		const n25dPhysicsRange* range = input->type == N25D_PHYSICS_ANGLE ?
			&setting->normalizationAngle : &setting->normalizationPosition;
		double normalized = physicsNormalize((double)param->value, (double)param->minimum,
			(double)param->maximum, range, input->reflect);
		double contribution = normalized * (input->weight / 100.0);
		if (!isfinite(normalized) || !isfinite(contribution))
			return -1;
		if (input->type == N25D_PHYSICS_X)
			inputX += contribution;
		else if (input->type == N25D_PHYSICS_Y)
			inputY += contribution;
		else
			inputAngle += contribution;
	}
	if (!isfinite(inputX) || !isfinite(inputY) || !isfinite(inputAngle))
		return -1;
	angleRadians = -inputAngle * N25D_PHYSICS_PI / 180.0;
	physicsRotate(&inputX, &inputY, angleRadians);
	if (!isfinite(inputX) || !isfinite(inputY))
		return -1;
	angleRadians = inputAngle * N25D_PHYSICS_PI / 180.0;
	directionX = sin(angleRadians);
	directionY = cos(angleRadians);
	if (!isfinite(directionX) || !isfinite(directionY))
		return -1;
	*outX = inputX;
	*outY = inputY;
	*outAngle = inputAngle;
	*outDirectionX = directionX;
	*outDirectionY = directionY;
	return 0;
}

static int32_t physicsEvaluateSetting(const n25dPhysics* physics,
	const n25dPhysicsSetting* setting, n25dPhysicsSpring* springs,
	n25dPhysicsChainState* chain, const n25dPhysicsDeadzoneConfig* deadzone,
	n25dPhysicsParam* params, int32_t paramCount, double dt)
{
	double inputX, inputY, inputAngle;
	double directionX, directionY;
	double oldInputX = 0.0, oldInputY = 0.0, oldInputAngle = 0.0;
	double oldCalmTime = 0.0;
	int32_t integrate = 1;
	int32_t j;

	if (physicsEvaluateInputs(setting, params, paramCount, &inputX, &inputY,
		&inputAngle, &directionX, &directionY) != 0)
		return -1;

	if (deadzone->enabled)
	{
		if (chain->calm && chain->haveInput)
		{
			double inputDelta = physicsInputDelta(chain, inputX, inputY, inputAngle);
			double forceDelta = physicsForceDelta(chain, physics);
			double velocity = physicsChainVelocity(setting, springs);
			double displacement = physicsChainDisplacement(setting, springs);
			if (inputDelta <= deadzone->wakeInput && forceDelta <= deadzone->wakeForce &&
				velocity <= deadzone->wakeVelocity &&
				displacement <= deadzone->wakeDisplacement)
				integrate = 0;
		}
		if (!integrate)
			return physicsWriteOutputs(physics, setting, springs, params, paramCount);
		oldInputX = chain->inputX;
		oldInputY = chain->inputY;
		oldInputAngle = chain->inputAngle;
		oldCalmTime = chain->calm ? 0.0 : chain->calmTime;
		chain->calm = 0;
		chain->calmTime = 0.0;
		//The previous position is the start of this step. If this step is quiet
		//long enough to sleep, it is replaced by the final position below.
		for (j = 0; j < setting->vertexCount; j++)
		{
			n25dPhysicsSpring* spring = &springs[setting->vertexBase + j];
			spring->previousX = spring->x;
			spring->previousY = spring->y;
		}
	}

	if (setting->vertexCount > 0)
	{
		n25dPhysicsSpring* root = &springs[setting->vertexBase];
		root->x = inputX;
		root->y = inputY;
		root->vx = 0.0;
		root->vy = 0.0;
	}
	for (j = 1; j < setting->vertexCount; j++)
	{
		const n25dPhysicsVertex* vertex = &setting->vertices[j];
		n25dPhysicsSpring* spring = &springs[setting->vertexBase + j];
		n25dPhysicsSpring* previous = &springs[setting->vertexBase + j - 1];
		double oldX = spring->x, oldY = spring->y;
		double forceX = directionX * vertex->acceleration + physics->wind.x;
		double forceY = directionY * vertex->acceleration + physics->wind.y;
		double delay = vertex->delay * dt * N25D_PHYSICS_REFERENCE_FPS;
		double segmentX = spring->x - previous->x;
		double segmentY = spring->y - previous->y;
		double turn = physicsDirection(spring->lastGravityX, spring->lastGravityY,
			directionX, directionY) / 5.0;
		double newX, newY, deltaX, deltaY, length;
		if (!isfinite(forceX) || !isfinite(forceY) || !isfinite(delay) ||
			!isfinite(segmentX) || !isfinite(segmentY) || !isfinite(turn))
			return -1;
		physicsRotate(&segmentX, &segmentY, turn);
		newX = previous->x + segmentX + spring->vx * delay + forceX * delay * delay;
		newY = previous->y + segmentY + spring->vy * delay + forceY * delay * delay;
		deltaX = newX - previous->x;
		deltaY = newY - previous->y;
		length = hypot(deltaX, deltaY);
		if (!isfinite(newX) || !isfinite(newY) || !isfinite(length))
			return -1;
		if (length > 1e-12)
		{
			deltaX /= length;
			deltaY /= length;
		}
		else
		{
			deltaX = directionX;
			deltaY = directionY;
		}
		newX = previous->x + deltaX * vertex->radius;
		newY = previous->y + deltaY * vertex->radius;
		if (fabs(newX) < 0.001 * fabs(setting->normalizationPosition.maximum))
			newX = 0.0;
		if (!isfinite(newX) || !isfinite(newY))
			return -1;
		spring->x = newX;
		spring->y = newY;
		if (delay != 0.0)
		{
			spring->vx = (newX - oldX) / delay * vertex->mobility;
			spring->vy = (newY - oldY) / delay * vertex->mobility;
		}
		spring->lastGravityX = directionX;
		spring->lastGravityY = directionY;
		if (!physicsSpringFinite(spring))
			return -1;
	}

	if (deadzone->enabled)
	{
		double inputDelta = chain->haveInput ?
			physicsMax3(inputX - oldInputX, inputY - oldInputY,
				inputAngle - oldInputAngle) : 0.0;
		double forceDelta = chain->haveInput ? physicsForceDelta(chain, physics) : 0.0;
		double velocity = physicsChainVelocity(setting, springs);
		double displacement = physicsChainDisplacement(setting, springs);
		int32_t quiet = chain->haveInput &&
			inputDelta <= deadzone->sleepInput && forceDelta <= deadzone->sleepForce &&
			velocity <= deadzone->sleepVelocity &&
			displacement <= deadzone->sleepDisplacement;
		if (quiet)
			chain->calmTime = oldCalmTime + dt;
		else
			chain->calmTime = 0.0;
		chain->inputX = inputX;
		chain->inputY = inputY;
		chain->inputAngle = inputAngle;
		physicsChainRememberForces(chain, physics);
		chain->haveInput = 1;
		if (chain->calmTime + 1e-12 >= deadzone->dwell)
		{
			chain->calm = 1;
			chain->calmTime = deadzone->dwell;
			for (j = 0; j < setting->vertexCount; j++)
			{
				n25dPhysicsSpring* spring = &springs[setting->vertexBase + j];
				spring->previousX = spring->x;
				spring->previousY = spring->y;
			}
		}
	}

	return physicsWriteOutputs(physics, setting, springs, params, paramCount);
}

//Observe a base bus without advancing springs. Large input/force changes and
//external spring motion wake calm chains; smaller changes retain hysteresis.
int32_t n25dPhysicsStateWakeForParams(const n25dPhysics* physics,
	n25dPhysicsState* state, const n25dPhysicsParam* params, int32_t paramCount,
	char* msg, int32_t msgLen)
{
	n25dPhysicsState observed;
	int32_t s;
	if (physics == NULL || state == NULL)
		return physicsEvalFail(msg, msgLen, "invalid document or state");
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	if (physicsValidateParams(physics, params, paramCount, msg, msgLen) != 0 ||
		physicsValidateState(physics, state, msg, msgLen) != 0)
		return -1;
	observed = *state;
	if (observed.deadzone.enabled)
		for (s = 0; s < physics->settingCount; s++)
		{
			const n25dPhysicsSetting* setting = &physics->settings[s];
			n25dPhysicsChainState* chain = &observed.chains[s];
			double inputX, inputY, inputAngle, directionX, directionY;
			if (!chain->calm)
				continue;
			if (physicsEvaluateInputs(setting, params, paramCount, &inputX,
				&inputY, &inputAngle, &directionX, &directionY) != 0)
				return physicsEvalFail(msg, msgLen, "non-finite input observation");
			if (!chain->haveInput ||
				physicsInputDelta(chain, inputX, inputY, inputAngle) > observed.deadzone.wakeInput ||
				physicsForceDelta(chain, physics) > observed.deadzone.wakeForce ||
				physicsChainVelocity(setting, observed.springs) > observed.deadzone.wakeVelocity ||
				physicsChainDisplacement(setting, observed.springs) > observed.deadzone.wakeDisplacement)
				n25dPhysicsStateWakeChain(&observed, s);
		}
	if (observed.deadzone.enabled)
	{
		memcpy(state->chains, observed.chains, sizeof(state->chains));
		state->deadzone = observed.deadzone;
	}
	physicsEvalMsg(msg, msgLen, "ok");
	return 0;
}

int32_t n25dPhysicsEvaluateOutputs(const n25dPhysics* physics,
	const n25dPhysicsState* state, n25dPhysicsParam* params, int32_t paramCount,
	char* msg, int32_t msgLen)
{
	n25dPhysicsParam* temporary = NULL;
	int32_t i, s;
	if (physics == NULL || state == NULL)
		return physicsEvalFail(msg, msgLen, "invalid document or state");
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	if (physicsValidateParams(physics, params, paramCount, msg, msgLen) != 0 ||
		physicsValidateState(physics, state, msg, msgLen) != 0)
		return -1;
	temporary = (n25dPhysicsParam*)malloc((size_t)(paramCount > 0 ? paramCount : 1) * sizeof(*temporary));
	if (temporary == NULL)
		return physicsEvalFail(msg, msgLen, "out of memory for output update");
	if (paramCount > 0)
		memcpy(temporary, params, (size_t)paramCount * sizeof(*temporary));
	for (s = 0; s < physics->settingCount; s++)
		if (physicsWriteOutputs(physics, &physics->settings[s], state->springs,
			temporary, paramCount) != 0)
		{
			physicsEvalMsg(msg, msgLen, "physics: non-finite output update");
			free(temporary);
			return -1;
		}
	for (i = 0; i < paramCount; i++)
		params[i].value = temporary[i].value;
	free(temporary);
	physicsEvalMsg(msg, msgLen, "ok");
	return 0;
}

int32_t n25dPhysicsEvaluate(const n25dPhysics* physics, n25dPhysicsState* state,
	n25dPhysicsParam* params, int32_t paramCount, double dt,
	char* msg, int32_t msgLen)
{
	n25dPhysicsSpring* nextSprings = NULL;
	float* nextValues = NULL;
	n25dPhysicsState nextState;
	int32_t i, s;
	int32_t copySprings;
	int32_t rc = -1;

	if (physics == NULL || state == NULL || !isfinite(dt) || dt < 0.0 || dt > N25D_PHYSICS_MAX_DT)
		return physicsEvalFail(msg, msgLen, "invalid document, state, or dt");
	if (physicsValidateDocument(physics, msg, msgLen) != 0)
		return -1;
	if (physicsValidateParams(physics, params, paramCount, msg, msgLen) != 0 ||
		physicsValidateState(physics, state, msg, msgLen) != 0)
		return -1;
	if (dt == 0.0)
	{
		physicsEvalMsg(msg, msgLen, "ok");
		return 0;
	}
	nextState = *state;
	//A later setting can consume an earlier setting's output parameter. Keep a
	//transactional spring copy for that case even when every chain starts calm.
	copySprings = !state->deadzone.enabled || physics->settingCount > 1;
	if (state->deadzone.enabled)
	{
		if (n25dPhysicsStateWakeForParams(physics, &nextState, params, paramCount,
			msg, msgLen) != 0)
			return -1;
		if (!copySprings)
			for (s = 0; s < physics->settingCount; s++)
				if (!nextState.chains[s].calm)
				{
					copySprings = 1;
					break;
				}
	}
	if (copySprings && state->count > 0)
	{
		nextSprings = (n25dPhysicsSpring*)malloc((size_t)state->count * sizeof(*nextSprings));
		if (nextSprings == NULL)
			return physicsEvalFail(msg, msgLen, "out of memory for spring update");
		memcpy(nextSprings, state->springs, (size_t)state->count * sizeof(*nextSprings));
	}
	nextState.springs = nextSprings != NULL ? nextSprings : state->springs;
	if (paramCount > 0)
	{
		nextValues = (float*)malloc((size_t)paramCount * sizeof(*nextValues));
		if (nextValues == NULL)
		{
			free(nextSprings);
			return physicsEvalFail(msg, msgLen, "out of memory for parameter update");
		}
		for (i = 0; i < paramCount; i++)
			nextValues[i] = params[i].value;
	}
	//Use a temporary parameter table so an unresolved or non-finite result is atomic.
	{
		n25dPhysicsParam* temporary = (n25dPhysicsParam*)malloc((size_t)(paramCount > 0 ? paramCount : 1) * sizeof(*temporary));
		if (temporary == NULL)
		{
			free(nextSprings);
			free(nextValues);
			return physicsEvalFail(msg, msgLen, "out of memory for parameter update");
		}
		if (paramCount > 0)
			memcpy(temporary, params, (size_t)paramCount * sizeof(*temporary));
		for (i = 0; i < paramCount; i++)
			temporary[i].value = nextValues[i];
		for (s = 0; s < physics->settingCount; s++)
			if (physicsEvaluateSetting(physics, &physics->settings[s], nextState.springs,
				&nextState.chains[s], &nextState.deadzone,
				temporary, paramCount, dt) != 0)
			{
				physicsEvalMsg(msg, msgLen, "physics: non-finite or invalid spring update");
				free(temporary);
				goto done;
			}
		for (i = 0; i < paramCount; i++)
			nextValues[i] = temporary[i].value;
		free(temporary);
	}
	if (nextSprings != NULL)
		memcpy(state->springs, nextSprings, (size_t)state->count * sizeof(*nextSprings));
	memcpy(state->chains, nextState.chains, sizeof(state->chains));
	state->chainCount = nextState.chainCount;
	state->layoutHash = nextState.layoutHash;
	state->deadzone = nextState.deadzone;
	for (i = 0; i < paramCount; i++)
		params[i].value = nextValues[i];
	physicsEvalMsg(msg, msgLen, "ok");
	rc = 0;

done:
	free(nextSprings);
	free(nextValues);
	return rc;
}
