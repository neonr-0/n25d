/*
// 2019 November 2
//
// The MIT License
//
// Copyright (c) 2019 NEON Software Solutions. http://neonsoftsol.com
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
#pragma once
#ifndef N25D_MAIN_H
#define N25D_MAIN_H

//Dependencies
#include <stdint.h>
#include <stdlib.h>

//Internal headers
#include "n25dtypes.h"

//Definitions
#define N25D_VERSION_MAJOR 0
#define N25D_VERSION_MINOR 4
//Dynamic memory allocation steps values
#define MAX_ALLOC_N25D_OBJ 10
#define MAX_ALLOC_N25D_PARTS 16
#define MAX_ALLOC_N25D_PARAMS 40
#define MAX_PARAM_NAME 128 //max parameter name length in bytes (enforced by n25dModelParamNew + loader)
#define MAX_POSE_NAME 128 //max pose name length in bytes (enforced by n25dModelPoseNew + loader)
#define MAX_ALLOC_N25D_POSES 8
#define MAX_ALLOC_N25D_POSE_ENTRIES 8
#define MAX_MOTION_NAME 128 //max motion name length in bytes (enforced by n25dModelMotionNew + loader)
#define N25D_MAX_PHYSICS_BYTES (16 * 1024 * 1024) //bounded native definition payload
#define N25D_PHYSICS_MAX_DT 1.0 //maximum host dt accepted by one evaluation
//Native physics payload envelope. The body is a deterministic scalar encoding,
//not a raw C struct dump. All integer and IEEE-754 fields are little-endian.
#define N25D_PHYSICS_MAGIC "N25DPHY1"
#define N25D_PHYSICS_MAGIC_SIZE 8
#define N25D_PHYSICS_HEADER_SIZE 16
#define N25D_PHYSICS_BINARY_VERSION 1
#define MAX_ALLOC_N25D_MOTIONS 8
#define MAX_ALLOC_N25D_MOTION_CURVES 8
#define MAX_ALLOC_N25D_MOTION_KEYS 16
#define N25D_MAX_MORPH_KEYS 65536
#define N25D_INSTANCE_MAX_QUEUE 64 // waiting motion IDs per instance
#define N25D_INSTANCE_PHYSICS_STEP (1.0 / 30.0)
#define N25D_INSTANCE_PHYSICS_MAX_ACCUMULATOR 0.25
#define N25D_INSTANCE_PHYSICS_MAX_STEPS 8

typedef struct n25dInstance n25dInstance;

//////////////////////////////////////////////////////////////////////////
// n25dModelNew(float width, float height);
// return pointer of allocated data n25dModel
//	parameters:
//				width - RESERVED (may be NULL, may be not needed at all)
//				height - RESERVED (may be NULL, may be not needed at all)
//////////////////////////////////////////////////////////////////////////
n25dModel* n25dModelNew(float width, float height);
//////////////////////////////////////////////////////////////////////////
// n25dModelSetName(n25dModel* p_n25dmodel, char* charA, int32_t charLen);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model (to allocate new model use function n25dModelNew())
//				charA - UTF8 string
//				charLen - Length of string
//////////////////////////////////////////////////////////////////////////
void n25dModelSetName(n25dModel* p_n25dmodel, char* charA, int32_t charLen);
// Borrowed model name; name_len is authoritative. NULL/-1 on a NULL model.
// Pointer valid until the next n25dModelSetName or model free; do not free.
char* n25dModelGetName(n25dModel* p_n25dModel, int32_t* name_len);

//Native physics definition ownership and binary representation.
//A definition owns its dictionary, settings, and entry arrays. It does not
//own spring positions, velocities, or a simulation clock.
int32_t n25dPhysicsValidate(const n25dPhysics* physics);
void n25dPhysicsFree(n25dPhysics* physics);
//Deep-copy a definition into a zero-initialized/freed output. A NULL source
//clears out. On failure out is empty. The source remains caller-owned; source
//and out may alias for a self-clone.
int32_t n25dPhysicsClone(n25dPhysics* out, const n25dPhysics* source);
//Serialize the complete definition into a deterministic native binary payload.
//The caller owns *outData and must free it. No pointers or struct padding are
//written; strings are length-prefixed and scalars are little-endian.
int32_t n25dPhysicsSerialize(const n25dPhysics* physics, void** outData, int32_t* outLen);
//Deserialize and validate one native payload. dataLen is authoritative; input
//need not be NUL-terminated and may contain embedded NUL scalar bytes. On
//success out owns deep copies of all strings/arrays; on failure out is empty.
//The caller must free an existing out before reusing it for another decode.
int32_t n25dPhysicsDeserialize(const void* data, int32_t dataLen, n25dPhysics* out);

//Install a deep copy of a native definition. NULL clears the model definition.
//Invalid input/allocation failure leaves the previous definition unchanged.
int32_t n25dModelSetPhysics(n25dModel* p_n25dModel, const n25dPhysics* physics);
//Install a native binary payload by deserializing it into model-owned storage.
//Zero length clears; NULL with positive length is invalid. Other invalid,
//truncated, or malformed payloads return -1 and leave the previous definition
//unchanged. Embedded NUL bytes are permitted.
int32_t n25dModelSetPhysicsBinary(n25dModel* p_n25dModel, const void* data, int32_t dataLen);
//Borrowed native definition; NULL when absent or for a NULL model. The pointer
//and its arrays are valid until the next physics setter or model free; do not free.
const n25dPhysics* n25dModelGetPhysics(const n25dModel* p_n25dModel);

//Native spring evaluation. The definition and parameter table are borrowed;
//state owns its spring array and fixed per-chain runtime records. All functions
//validate before mutation and commit parameter/spring updates atomically. dt is
//in seconds and must be in [0, N25D_PHYSICS_MAX_DT]. A zero-dt Evaluate is a
//validated no-op; use WakeForParams to observe a base bus and EvaluateOutputs to
//publish current springs without advancing them. Deadzone is opt-in per state.
//StateInit requires zero-initialized or already-freed state storage (never
//uninitialized storage), and rejects an already-initialized state. A deadzone
//config may be installed before or after StateInit and is preserved by Init.
//StateFree is NULL-safe, accepts zero/partial state, and leaves it zeroed for reuse.
int32_t n25dPhysicsValidateParams(const n25dPhysics* physics,
	const n25dPhysicsParam* params, int32_t paramCount, char* msg, int32_t msgLen);
//Validate a model's parameter bus against a definition without allocating a
//temporary parameter table. IDs, ranges, and defaults always come from model.
//If values is non-NULL, values[i] supplies the value checked for parameter i
//(normally the saved base bus); otherwise param_cur is used. A non-NULL values
//array must have model->nParamC entries. Unnamed and unreferenced entries retain
//the same non-finite metadata exemption as ValidateParams.
int32_t n25dPhysicsValidateModelParams(const n25dPhysics* physics,
	const n25dModel* model, const float* values, char* msg, int32_t msgLen);
//Validate a definition/state association without evaluating or allocating.
int32_t n25dPhysicsValidateState(const n25dPhysics* physics,
	const n25dPhysicsState* state, char* msg, int32_t msgLen);
int32_t n25dPhysicsStateInit(n25dPhysicsState* state, const n25dPhysics* physics,
	char* msg, int32_t msgLen);
void n25dPhysicsStateFree(n25dPhysicsState* state);
//Fill a config with the enabled defaults above. A zero-initialized state has
//deadzone disabled, preserving explicit/reference evaluation. SetDeadzone may
//be called before or after StateInit, accepts NULL to disable and wakes every
//chain; invalid thresholds are rejected without changing the config. WakeChain
//uses a zero-based setting index.
int32_t n25dPhysicsStateSetDeadzone(n25dPhysicsState* state,
	const n25dPhysicsDeadzoneConfig* config);
void n25dPhysicsDeadzoneDefault(n25dPhysicsDeadzoneConfig* config);
void n25dPhysicsStateWake(n25dPhysicsState* state);
void n25dPhysicsStateWakeChain(n25dPhysicsState* state, int32_t settingIndex);
//Return 1 for a calm chain, 0 for an active chain, or -1 for a bad index/state.
int32_t n25dPhysicsStateChainCalm(const n25dPhysicsState* state, int32_t settingIndex);
//Observe a base parameter bus without advancing springs. Calm chains wake when
//input/force or spring activity exceeds the wake thresholds; smaller changes
//retain hysteresis. Validation and errors are atomic.
int32_t n25dPhysicsStateWakeForParams(const n25dPhysics* physics,
	n25dPhysicsState* state, const n25dPhysicsParam* params, int32_t paramCount,
	char* msg, int32_t msgLen);
int32_t n25dPhysicsEvaluate(const n25dPhysics* physics, n25dPhysicsState* state,
	n25dPhysicsParam* params, int32_t paramCount, double dt, char* msg, int32_t msgLen);
//For a deadzone-enabled state, call WakeForParams first when base inputs may
//have changed; output-only publication itself does not advance or wake springs.
int32_t n25dPhysicsEvaluateOutputs(const n25dPhysics* physics,
	const n25dPhysicsState* state, n25dPhysicsParam* params, int32_t paramCount,
	char* msg, int32_t msgLen);
#pragma region n25dParts
//////////////////////////////////////////////////////////////////////////
// Parts section
//////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////
// n25dPartNew(n25dModel* p_n25dModel, n25dTexture in_texture, float x, float y, float width, float height);
// return part ID
//	parameters:
//				p_n25dModel - pointer to allocated model (to allocate new model use function n25dModelNew())
//				n25dTexture - your texture, use n25dTexture_ptr(pointer) for DirectX or n25dTexture_id() for OpenGL
//				x - relative coordinate from x of Model
//				y - same as x but y
//				width - part width
//				height - part height
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartNew(n25dModel* p_n25dModel, n25dTexture in_texture, float x, float y, float width, float height);
// Return part count, or -1 for a NULL model.
int32_t n25dModelGetPartCount(n25dModel* p_n25dModel);
//////////////////////////////////////////////////////////////////////////
// n25dPartSetAlpha(n25dModel* p_n25dModel, int32_t n25dPartID, float base_alpha);
// return 0 on success, -1 on failure
// Sets the part's base alpha, clamped to [0,1]. NaN is rejected; infinities
// clamp. The optional param binding is preserved. clamp01(x) is 0 for NaN or
// x<=0, 1 for x>=1, otherwise x.
// Rendered vertex alpha is clamp01(origin_alpha * part_opacity).
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartSetAlpha(n25dModel* p_n25dModel, int32_t n25dPartID, float base_alpha);
//////////////////////////////////////////////////////////////////////////
// n25dPartSetAlphaParam(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t paramID, float scale, float offset);
// return 0 on success, -1 on failure
// Binds part opacity to a named parameter: part_opacity =
// clamp01(base_alpha + param_cur * scale + offset). paramID == -1 disables
// the binding and clears scale/offset. Scale/offset must be finite. The binding
// is evaluated by n25dModelApplyParams; setters also refresh alpha immediately.
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartSetAlphaParam(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t paramID, float scale, float offset);
//////////////////////////////////////////////////////////////////////////
// n25dPartSetVisibility(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t visible);
// return 0 on success, -1 on failure
// Zero hides the part; any nonzero value shows it. Hiding also sets rendered
// vertex alpha to zero. Showing restores alpha from the current bindings.
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartSetVisibility(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t visible);
//////////////////////////////////////////////////////////////////////////
// n25dPartGetVisibility(n25dModel* p_n25dModel, int32_t n25dPartID);
// return 1 when visible, 0 when hidden, -1 on a bad model/part id
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartGetVisibility(n25dModel* p_n25dModel, int32_t n25dPartID);
// Return 0 and store the full uint32 texture id, or -1 for a bad model/part
// id. Out param avoids sentinel ambiguity: any uint32 id is valid data.
int32_t n25dPartGetTextureID(n25dModel* p_n25dModel, int32_t n25dPartID, uint32_t* outTextureID);
//////////////////////////////////////////////////////////////////////////
// n25dPartParamNew(n25dPart* pPart);
// no return data
//	parameters:
//				pPart - pointer to Part where will be created new parameter
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartParamNew(n25dPart* pPart);
//////////////////////////////////////////////////////////////////////////
// n25dPartSetUVTexture(n25dModel* p_n25dModel, int32_t n25dPartID, float u, float v, float u_end, float v_end);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model (to allocate new model use function n25dModelNew())
//				n25dPartID - part ID
//				u - beginning u texture coordinate (if you use atlas set your texture coordinate, if not use 0.0f)
//				v - beginning v texture coordinate (if you use atlas set your texture coordinate, if not use 0.0f)
//				u_end - end u texture coordinate (if you use atlas set your texture coordinate, if not use atlas set 1.0f)
//				v_end - end v texture coordinate (if you use atlas set your texture coordinate, if not use atlas set 1.0f)
//////////////////////////////////////////////////////////////////////////
void n25dPartSetUVTexture(n25dModel* p_n25dModel, int32_t n25dPartID, float u, float v, float u_end, float v_end);
//////////////////////////////////////////////////////////////////////////
// n25dMeshReallocateMemory(n25dMesh* p_n25Mesh, int32_t point_count);
// no return data
//	parameters:
//				p_n25Mesh - pointer to allocated model (to allocate new model use function n25dModelNew())
//				point_count - part ID
//	note:
//	Cleaning all current vertex information and allocating memory
//////////////////////////////////////////////////////////////////////////
void n25dMeshReallocateMemory(n25dMesh* p_n25Mesh, int32_t point_count);

//////////////////////////////////////////////////////////////////////////
// n25dMeshCopy(n25dMesh* p_n25dMeshIn, n25dMesh* p_n25dMeshOut);
// no return data
//	parameters:
//				p_n25dMeshIn - source mesh
//				p_n25dMeshOut - destination mesh (must be allocated with the same point count)
//	note:
//	Copies all vertex data and texture coordinates
//////////////////////////////////////////////////////////////////////////
void n25dMeshCopy(n25dMesh* p_n25dMeshIn, n25dMesh* p_n25dMeshOut);

//////////////////////////////////////////////////////////////////////////
// n25dMeshFree(n25dMesh* p_n25Mesh);
// no return data
//	parameters:
//				p_n25Mesh - pointer to mesh to free (vertex arrays only, mesh struct stays)
//////////////////////////////////////////////////////////////////////////
void n25dMeshFree(n25dMesh* p_n25Mesh);

//////////////////////////////////////////////////////////////////////////
// n25dModelFree(n25dModel* p_n25dModel);
// no return data
//	parameters:
//				p_n25dModel - pointer to model to free (all parts, meshes, params, name
//				and the model struct itself; do NOT free it again afterwards)
//////////////////////////////////////////////////////////////////////////
void n25dModelFree(n25dModel* p_n25dModel);

//////////////////////////////////////////////////////////////////////////
// n25dGetTransformedVertexData(n25dModel* p_n25dModel, int32_t partID, float* out_data, int32_t max_size);
// returns number of floats written, required size in floats if out_data is NULL, -1 on error
// For an invisible part, both size query and write return 0; out_data is untouched.
//	parameters:
//				p_n25dModel - pointer to allocated model
//				partID - part ID
//				out_data - output buffer (flat: x,y,z,r,g,b,a,tu,tv per vertex) or NULL to query size
//				max_size - output buffer size in floats
//////////////////////////////////////////////////////////////////////////
int32_t n25dGetTransformedVertexData(n25dModel* p_n25dModel, int32_t partID, float* out_data, int32_t max_size);

//////////////////////////////////////////////////////////////////////////
//Parts rotation settings
//////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////
// n25dPartSetAnchor(n25dModel* p_n25dModel, int32_t n25dPartID, float x, float y);
// no return data
//	parameters:
//				p_n25dModel - pointer to model
//				n25dPartID - part ID
//				x - anchor x coordinate
//				y - anchor y coordinate
//////////////////////////////////////////////////////////////////////////
void n25dPartSetAnchor(n25dModel* p_n25dModel, int32_t n25dPartID, float x, float y);
//////////////////////////////////////////////////////////////////////////
// n25dPartAddRotaryParent(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t n25dPartParentID);
// no return data
//	parameters:
//				p_n25dModel - pointer to model
//				n25dPartID - part ID
//				n25dPartParentID - another part ID to create rotation dependence
// Use this if part need rotation at another part (like a bone)
//////////////////////////////////////////////////////////////////////////
void n25dPartAddRotaryParent(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t n25dPartParentID);
#pragma endregion n25dParts
//////////////////////////////////////////////////////////////////////////
// Parameters (parts modifications)
// PLEASE Set parameters after create model and all parts!
//////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////
// n25dModelParamNew(n25dModel* p_n25dModel, char* name, int32_t name_len, float default_param, float min_param, float max_param);
// return parameter ID
//	parameters:
//				p_n25dModel - pointer to allocated model (to allocate new model use function n25dModelNew())
//				name - parameter name (stable identity); may be NULL when name_len == 0
//				name_len - name length in bytes (authoritative, no NUL required)
//				default_param - default parameter
//				min_param - minimum parameter
//				max_param - maximum parameter
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelParamNew(n25dModel* p_n25dModel, char* name, int32_t name_len, float default_param, float min_param, float max_param);

//////////////////////////////////////////////////////////////////////////
// n25dModelGetParamID(n25dModel* p_n25dModel, char* name, int32_t name_len);
// return parameter ID, or -1 if not found
//	parameters:
//				p_n25dModel - pointer to allocated model
//				name - parameter name to look up
//				name_len - name length in bytes
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelGetParamID(n25dModel* p_n25dModel, char* name, int32_t name_len);

// Return param count, or -1 for a NULL model.
int32_t n25dModelGetParamCount(n25dModel* p_n25dModel);
// Borrowed param name; name_len is authoritative. NULL/-1 on a bad id.
// Pointer valid until model free; do not free.
char* n25dModelGetParamName(n25dModel* p_n25dModel, int32_t paramID, int32_t* name_len);
// Return param def/min/max/live value, or 0.0f on a bad id.
float n25dModelGetParamDef(n25dModel* p_n25dModel, int32_t paramID);
float n25dModelGetParamMin(n25dModel* p_n25dModel, int32_t paramID);
float n25dModelGetParamMax(n25dModel* p_n25dModel, int32_t paramID);
float n25dModelGetParamValue(n25dModel* p_n25dModel, int32_t paramID);

//////////////////////////////////////////////////////////////////////////
// n25dModelSetParam(n25dModel* p_n25dModel, int32_t ParamID, float value);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//				ParamID - parameter ID
//				value - new value (clamped to [min,max]); does not recompute the mesh
//////////////////////////////////////////////////////////////////////////
void n25dModelSetParam(n25dModel* p_n25dModel, int32_t ParamID, float value);

//////////////////////////////////////////////////////////////////////////
// n25dModelApplyParams(n25dModel* p_n25dModel);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//	recomputes all transformed meshes from current param values
//An active grid replaces the x/y position contributions of its two parameters
//on one part. Angle, rotation, parent, and alpha stages still run. If evaluation
//fails, use the existing per-parameter hi/low/PWL position path. Loading rejects
//malformed file payloads. No status return is added to this void API.
//////////////////////////////////////////////////////////////////////////
void n25dModelApplyParams(n25dModel* p_n25dModel);

//////////////////////////////////////////////////////////////////////////
// Optional two-parameter evaluator payload. The model owns a deep copy.
// keys_a/keys_b are finite, strictly increasing parameter keys. xy contains
// absolute pre-rotation x/y pairs in part vertex order, indexed by
// ((key_a * key_count_b + key_b) * pointcount + vertex). Evaluation is
// bilinear between keys and clamps to the nearest end key outside the axes.
// return 0 on success, -1 on invalid input, duplicate part, or allocation failure.
int32_t n25dModelAddEvaluatorBand(n25dModel* p_n25dModel, int32_t partID,
	int32_t paramA, int32_t paramB, const float* keysA, int32_t keyCountA,
	const float* keysB, int32_t keyCountB, const float* xy, int32_t pointcount);
// Free every evaluator band and detach the payload. Safe on a NULL model.
void n25dModelClearEvaluator(n25dModel* p_n25dModel);

//////////////////////////////////////////////////////////////////////////
// n25dModelPoseNew(n25dModel* p_n25dModel, char* name, int32_t name_len);
// return pose ID, or -1 on failure
//	parameters:
//				p_n25dModel - pointer to allocated model
//				name - pose name (stable identity); may be NULL when name_len == 0
//				name_len - name length in bytes (authoritative, no NUL required)
//	Creates an empty pose (no param entries yet); add them with n25dModelPoseAddParam.
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelPoseNew(n25dModel* p_n25dModel, char* name, int32_t name_len);

//////////////////////////////////////////////////////////////////////////
// n25dModelPoseAddParam(n25dModel* p_n25dModel, int32_t poseID, int32_t paramID, float value);
// return 0 on success, -1 on failure
//	parameters:
//				p_n25dModel - pointer to allocated model
//				poseID - pose ID (from n25dModelPoseNew)
//				paramID - parameter ID (from n25dModelGetParamID)
//				value - value to set when the pose is applied
//	Appends one (param -> value) entry. Duplicates are allowed; last wins on apply.
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelPoseAddParam(n25dModel* p_n25dModel, int32_t poseID, int32_t paramID, float value);

//////////////////////////////////////////////////////////////////////////
// n25dModelGetPoseID(n25dModel* p_n25dModel, char* name, int32_t name_len);
// return pose ID, or -1 if not found
//	parameters:
//				p_n25dModel - pointer to allocated model
//				name - pose name to look up
//				name_len - name length in bytes
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelGetPoseID(n25dModel* p_n25dModel, char* name, int32_t name_len);

// Return pose count, or -1 for a NULL model.
int32_t n25dModelGetPoseCount(n25dModel* p_n25dModel);
// Borrowed pose name; name_len is authoritative. NULL/-1 on a bad id.
// Pointer valid until model free; do not free.
char* n25dModelGetPoseName(n25dModel* p_n25dModel, int32_t poseID, int32_t* name_len);

//////////////////////////////////////////////////////////////////////////
// n25dModelApplyPose(n25dModel* p_n25dModel, int32_t poseID);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//				poseID - pose ID
//	Sets each of the pose's params (clamped to [min,max]) and recomputes all
//	meshes. Params not in the pose are left unchanged (partial override).
//////////////////////////////////////////////////////////////////////////
void n25dModelApplyPose(n25dModel* p_n25dModel, int32_t poseID);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionNew(n25dModel* p_n25dModel, char* name, int32_t name_len);
// return motion ID, or -1 on failure
//	parameters:
//				p_n25dModel - pointer to allocated model
//				name - motion name (stable identity); may be NULL when name_len == 0
//				name_len - name length in bytes (authoritative, no NUL required)
//	Creates an empty motion (no curves yet); add them with n25dModelMotionAddCurve.
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionNew(n25dModel* p_n25dModel, char* name, int32_t name_len);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionAddCurve(n25dModel* p_n25dModel, int32_t motionID, int32_t paramID);
// return curve index, or -1 on failure
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID (from n25dModelMotionNew)
//				paramID - parameter ID (from n25dModelGetParamID); must be valid
//	Attaches a curve for paramID to the motion; add keys with n25dModelMotionCurveAddKey.
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionAddCurve(n25dModel* p_n25dModel, int32_t motionID, int32_t paramID);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionCurveAddKey(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex, float time, float value);
// return 0 on success, -1 on failure
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//				curveIndex - curve index (from n25dModelMotionAddCurve)
//				time - key time in seconds
//				value - parameter value at the key time
//	Appends a key (defaults to N25EASE_LINEAR, bezier control points 0).
//	Fails if time < the curve's current last key time (keys stay sorted).
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionCurveAddKey(n25dModel* p_n25dModel, int32_t motionID,
									   int32_t curveIndex, float time, float value);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionCurveKeySetEase(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex, int32_t keyIndex, int32_t ease, float bz0, float bz1, float bz2, float bz3);
// return 0 on success, -1 on failure
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//				curveIndex - curve index
//				keyIndex - key index within the curve
//				ease - N25EASE_LINEAR or N25EASE_BEZIER (any other value fails);
//					applies to the segment from this key to the next
//				bz0..bz3 - bezier control points x1,y1,x2,y2 (meaningful for N25EASE_BEZIER only)
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionCurveKeySetEase(n25dModel* p_n25dModel, int32_t motionID,
										   int32_t curveIndex, int32_t keyIndex,
										   int32_t ease,
										   float bz0, float bz1, float bz2, float bz3);

//////////////////////////////////////////////////////////////////////////
// n25dModelGetMotionID(n25dModel* p_n25dModel, char* name, int32_t name_len);
// return motion ID, or -1 if not found
//	parameters:
//				p_n25dModel - pointer to allocated model
//				name - motion name to look up
//				name_len - name length in bytes
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelGetMotionID(n25dModel* p_n25dModel, char* name, int32_t name_len);

// Return motion count, or -1 for a NULL model.
int32_t n25dModelGetMotionCount(n25dModel* p_n25dModel);
// Borrowed motion name; name_len is authoritative. NULL/-1 on a bad id.
// Pointer valid until model free; do not free.
char* n25dModelGetMotionName(n25dModel* p_n25dModel, int32_t motionID, int32_t* name_len);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionGetCurveCount(n25dModel* p_n25dModel, int32_t motionID);
// return curve count, or -1 on a bad motion id
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionGetCurveCount(n25dModel* p_n25dModel, int32_t motionID);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionCurveGetParamID(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex);
// return the curve's parameter ID, or -1 on a bad motion/curve id
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//				curveIndex - curve index
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionCurveGetParamID(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex);

//////////////////////////////////////////////////////////////////////////
// n25dModelMotionCurveGetKeyCount(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex);
// return key count, or -1 on a bad motion/curve id
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//				curveIndex - curve index
//////////////////////////////////////////////////////////////////////////
int32_t n25dModelMotionCurveGetKeyCount(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex);

//////////////////////////////////////////////////////////////////////////
// n25dMotionGetDuration(n25dModel* p_n25dModel, int32_t motionID);
// return motion duration in seconds (max key time across all curves; 0 if no keys
// or a bad motion id), derived on demand, never stored
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//////////////////////////////////////////////////////////////////////////
float   n25dMotionGetDuration(n25dModel* p_n25dModel, int32_t motionID);

//////////////////////////////////////////////////////////////////////////
// n25dMotionCurveValueAt(n25dModel* p_n25dModel, int32_t motionID, int32_t curveIndex, float time);
// return the curve's interpolated value at `time` (pure read: no bus write, no
// recompute; 0.0f on a bad motion/curve id). Holds the first/last key value
// outside the key time range. A curve with 0 keys always yields 0.0f.
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID
//				curveIndex - curve index
//				time - time in seconds
//////////////////////////////////////////////////////////////////////////
float   n25dMotionCurveValueAt(n25dModel* p_n25dModel, int32_t motionID,
								   int32_t curveIndex, float time);

//////////////////////////////////////////////////////////////////////////
// n25dModelSampleMotion(n25dModel* p_n25dModel, int32_t motionID, float time);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//				motionID - motion ID (bad id is a no-op)
//				time - time in seconds
//	Writes every curve's value at `time` to the bus (clamped to [min,max]) and
//	recomputes all meshes. Params without a curve are left unchanged (partial
//	override). A curve with 0 keys writes 0.0f to its param. The caller owns the
//	clock (looping/fading wrap `time` before calling).
//////////////////////////////////////////////////////////////////////////
void    n25dModelSampleMotion(n25dModel* p_n25dModel, int32_t motionID, float time);

// Instance state is runtime-only. Successful n25dInstanceNew takes ownership of
// model; use one distinct model per instance and do not free it separately.
// On allocation failure, ownership remains with the caller.
n25dInstance* n25dInstanceNew(n25dModel* model);
// NULL-safe. Frees instance, its queue state, and its owned model.
void n25dInstanceFree(n25dInstance* instance);
// Borrowed model pointer; NULL on a NULL instance. Valid until instance free.
n25dModel* n25dInstanceGetModel(n25dInstance* instance);

// Motion operations with a status return report invalid input or snapshot
// allocation failure with -1. A failed transition blend retains its state so a
// later update can retry it.
// Start/restart motion at time 0. Queue entries are preserved.
int32_t n25dInstancePlay(n25dInstance* instance, int32_t motionID);
// Pause freezes clocks and transition weights across queue advancement.
// Resume/Play explicitly resume; NULL-safe.
void n25dInstancePause(n25dInstance* instance);
void n25dInstanceResume(n25dInstance* instance);
// Seek the active (newest) clock. Outgoing crossfade clock is unchanged.
// Negative times clamp to 0; positive durations wrap only when loop is on.
int32_t n25dInstanceSeek(n25dInstance* instance, float time);
// Apply loop setting to active, outgoing, and queued motions. NULL-safe.
void n25dInstanceSetLoop(n25dInstance* instance, int32_t loop);
// Fade active motion from current bus values over duration seconds.
// duration == 0 samples immediately. A new transition requires no active one.
int32_t n25dInstanceFade(n25dInstance* instance, float duration);
// Fade active motion to captured bus values, then complete it and advance queue.
int32_t n25dInstanceFadeOut(n25dInstance* instance, float duration);
// Crossfade active motion to motionID over duration seconds. Both motions
// keep independent clocks and use normalized weights. duration == 0 switches now.
int32_t n25dInstanceCrossfade(n25dInstance* instance, int32_t motionID, float duration);
// Append a waiting motion; starts immediately when idle. Full/invalid -> -1.
int32_t n25dInstanceQueue(n25dInstance* instance, int32_t motionID);
// Advance motion and, when the model has a native definition, automatic
// physics by the same host dt. Motion completion carries leftover time into
// queue, including when motion completion ends a fade or crossfade early.
// Physics uses an independent per-instance accumulator and fixed 1/30 steps;
// output publication occurs on calls with pending writes or active chains. A
// fully calm, unchanged update may skip allocation/recompute. Invalid dt is ignored.
// NULL-safe. Motion rollback does not roll back an independently successful
// physics update. This best-effort API discards physics status; use the separate
// n25dInstanceUpdateMotion and n25dInstanceUpdatePhysics calls for independent
// scheduling and physics error reporting.
void n25dInstanceUpdate(n25dInstance* instance, float dt);
// Advance only motion clocks. This is the composition counterpart to
// n25dInstanceUpdatePhysics when motion and physics have independent hosts.
// A failed transition blend restores the previous clocks and leaves the
// transition active, so repeating the same dt retries the composition.
void n25dInstanceUpdateMotion(n25dInstance* instance, float dt);
// Advance automatic physics only. dt must be finite and nonnegative. Host time
// is accumulated per instance (capped at N25D_INSTANCE_PHYSICS_MAX_ACCUMULATOR);
// exactly 1/30-second steps advance active springs. Calm chains do not advance.
// dt==0 adds no host time, but an already accumulated due step may still run;
// output-only publication still occurs after RestoreBase or a bus write. Fully
// calm unchanged calls may skip publication. Returns 0 on success/-1
// on invalid dt, missing definition, unresolved IDs, or evaluation failure.
int32_t n25dInstanceUpdatePhysics(n25dInstance* instance, double dt);
// Capture the current non-physics bus after a raw writer. Restore it before a
// writer when the writer may rewrite a physics-owned output with its old value.
int32_t n25dInstanceCapturePhysicsBase(n25dInstance* instance);
int32_t n25dInstanceRestorePhysicsBase(n25dInstance* instance);
// Restore the saved non-physics bus, then re-read the model's current native
// definition and reset springs/accumulator. The model retains definition
// ownership; call after n25dModelSetPhysics* when an already-created instance
// must follow a replacement or removal. A failed reset preserves the prior
// published bus and retains any old state until re-init succeeds; retry is safe.
int32_t n25dInstanceResetPhysics(n25dInstance* instance);
int32_t n25dInstancePhysicsSettingCount(const n25dInstance* instance);
int32_t n25dInstancePhysicsVertexCount(const n25dInstance* instance);
//Automatic instances and viewer states opt into the per-chain deadzone with
//these enabled defaults. NULL disables it. Configuration changes wake chains.
int32_t n25dInstanceSetPhysicsDeadzone(n25dInstance* instance,
	const n25dPhysicsDeadzoneConfig* config);
//Return 1 for calm, 0 for active, or -1 for an invalid instance/setting index.
int32_t n25dInstancePhysicsChainCalm(const n25dInstance* instance, int32_t settingIndex);

//////////////////////////////////////////////////////////////////////////
// n25dPartSetParamVertexPos(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID, int32_t Key, int32_t v, float x, float y);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//				n25dPartID - part ID
//				ParamID - parameter ID
//				Key - parameter key (may be 1,0,-1)
//				v - vertex number
//				x - vertex x position
//				y - vertex y position
//////////////////////////////////////////////////////////////////////////
void n25dPartSetParamVertexPos(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID, int32_t Key, int32_t v, float x, float y);
//////////////////////////////////////////////////////////////////////////
// n25dPartSetParamVertexPosPwl(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID,
//                              const float* values, int32_t keyC, const float* x, const float* y);
// return 0 on success, -1 on failure
//	values - strictly increasing finite parameter values, keyC entries
//	keyC - 1..N25D_MAX_MORPH_KEYS
//	x/y - key-major vertex offset arrays, keyC * part->pointcount entries each
//	Offsets are added to the origin mesh, not multiplied by the parameter value.
//	A PWL track replaces hi/low position offsets for this part/parameter; angle
//	hi/low remains independent. A default key should carry zero offsets.
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartSetParamVertexPosPwl(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID,
	const float* values, int32_t keyC, const float* x, const float* y);
//////////////////////////////////////////////////////////////////////////
// n25dPartClearParamVertexPosPwl(...)
// return 0 on success, -1 on a bad model/part/param id
// Removes the optional PWL track and restores hi/low fallback when present.
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartClearParamVertexPosPwl(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID);
//////////////////////////////////////////////////////////////////////////
// n25dPartGetParamVertexPosPwlKeyCount(...)
// return key count, or -1 when no track/bad id
//////////////////////////////////////////////////////////////////////////
int32_t n25dPartGetParamVertexPosPwlKeyCount(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID);
//////////////////////////////////////////////////////////////////////////
// n25dPartSetParamRotate(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID, int32_t Key, float angle_rad);
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//				n25dPartID - part ID
//				ParamID - parameter ID
//				Key - parameter key (may be 1,0,-1)
//				angle_rad - rotation angle (in radians)
//////////////////////////////////////////////////////////////////////////
void n25dPartSetParamRotate(n25dModel* p_n25dModel, int32_t n25dPartID, int32_t ParamID, int32_t Key, float angle_rad);

//////////////////////////////////////////////////////////////////////////
// Transformations
//////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////
// n25dModelTransformationBegin(n25dModel* p_n25dModel)
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//////////////////////////////////////////////////////////////////////////
void n25dModelTransformationBegin(n25dModel* p_n25dModel);
//////////////////////////////////////////////////////////////////////////
// n25dModelTransformation(n25dModel* p_n25dModel, int32_t ParamID, float f_param)
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//				ParamID - parameter ID
//				f_param - transformation parameter (linear from min to max, defaults -1.0f to 1.0f)
//////////////////////////////////////////////////////////////////////////
void n25dModelTransformation(n25dModel* p_n25dModel, int32_t ParamID, float f_param);
//////////////////////////////////////////////////////////////////////////
// n25dModelTransformationEnd(n25dModel* p_n25dModel)
// no return data
//	parameters:
//				p_n25dModel - pointer to allocated model
//////////////////////////////////////////////////////////////////////////
void n25dModelTransformationEnd(n25dModel* p_n25dModel);

//////////////////////////////////////////////////////////////////////////
// Helper functions 
//////////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////////
// n25dTexture_ptr(void *ptr)
// return n25dTexture
//	parameters:
//				ptr - pointer to DirectX texture
//////////////////////////////////////////////////////////////////////////
n25dTexture n25dTexture_ptr(void *ptr);
//////////////////////////////////////////////////////////////////////////
// n25dTexture_ptr(uint32_t id)
// return n25dTexture
//	parameters:
//				id - OpenGL texture ID
//////////////////////////////////////////////////////////////////////////
n25dTexture n25dTexture_id(uint32_t id);
//////////////////////////////////////////////////////////////////////////
// n25dMemoryDynHelper(void* MemPointer, size_t MemorySize, int32_t* MaximumMemory, int32_t MemoryStep)
// return reallocated memory pointer or zero if failed
// On failure, *MaximumMemory is unchanged; retain MemPointer for cleanup or retry.
//	parameters:
//				MemPointer - Memory pointer to increase
//				MemorySize - size of element
//				MaximumMemory - return maximum allocated memory
//				MemoryStep - elements count
//////////////////////////////////////////////////////////////////////////
void* n25dMemoryDynHelper(void* MemPointer, size_t MemorySize, int32_t* MaximumMemory, int32_t MemoryStep);

#endif /* N25D_MAIN_H */