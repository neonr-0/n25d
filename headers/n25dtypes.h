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

#include <stdint.h>

//////////////////////////////////////////////////////////////////////////
// Universal structure to hold texture ID (OpenGL) or pointer (DirectX)
//////////////////////////////////////////////////////////////////////////
typedef union { void *ptr; uint32_t id; } n25dTexture;
//////////////////////////////////////////////////////////////////////////
// n25dParam structure hold parameters data range
//////////////////////////////////////////////////////////////////////////
struct n25dParam
{
	float param_cur;
	float param_min;
	float param_max;
	float param_def;   // default/reset value; == param_cur at creation
	char*   name;      // stable identity; NULL when name_len == 0
	int32_t name_len;  // name length in bytes (authoritative, no NUL required)
};
typedef struct n25dParam n25dParam;
//////////////////////////////////////////////////////////////////////////
// Mesh structure use to copy data on render
// x,y,z - vertex position, maximum vertex count data holds on pointcount
//////////////////////////////////////////////////////////////////////////
struct n25dMesh
{
	int32_t pointcount; // Vertex count
	int32_t DrawOrder; // RESERVED
	n25dTexture TextureID; //Assigned texture
	float texture_param[4]; //RESERVED: Texture additional parameters
							//Texture uv map
	float u, v, u_end, v_end;
	//Vertex
	float* x;
	float* y;
	float* z; //always zero for 2d
			  //Colors
	float* r;
	float* g;
	float* b;
	float* a;
	//Texture uv coordinates
	float* tu;
	float* tv;
};
typedef struct n25dMesh n25dMesh;
//////////////////////////////////////////////////////////////////////////
// Mesh transformation
// Displaying mesh (vertex data)
// *_hi - for parameters 0.0f~1.0f
// *_low - for parameters -1.0f~-0.0f
//////////////////////////////////////////////////////////////////////////
struct n25dMatrixTransform
{
	float* x_hi;
	float* x_low;
	float* y_hi;
	float* y_low;
	float angle_hi, angle_low;
};
typedef struct n25dMatrixTransform n25dMatrixTransform;
//////////////////////////////////////////////////////////////////////////
// Optional sorted piecewise-linear vertex offsets for one part/parameter.
// values has keyC entries; x/y have keyC * pointcount entries, key-major.
// Offsets are relative to the origin mesh; a default key should have zero offsets.
//////////////////////////////////////////////////////////////////////////
struct n25dMeshPwlTrack
{
	int32_t keyC;
	int32_t pointcount;
	float* values;
	float* x;
	float* y;
};
typedef struct n25dMeshPwlTrack n25dMeshPwlTrack;
//////////////////////////////////////////////////////////////////////////
// Optional two-parameter evaluator grid for one part. keys[0/1] are sorted
// parameter values. xy is absolute, pre-rotation model-space geometry in part
// vertex order, indexed as ((key_a * key_count_b + key_b) * pointcount + vertex).
// Each vertex stores x,y as adjacent floats. active is runtime-only state.
//////////////////////////////////////////////////////////////////////////
struct n25dEvaluatorBand
{
	int32_t part_id;
	int32_t param_id[2];
	int32_t key_count[2];
	int32_t pointcount;
	float* keys[2];
	float* xy;
	int32_t active;
};
typedef struct n25dEvaluatorBand n25dEvaluatorBand;
//////////////////////////////////////////////////////////////////////////
// n25dAffine - 2D affine transform: row-major 2x2 linear part + 2D translation.
// x' = m00*x + m01*y + m02 ; y' = m10*x + m11*y + m12
// Composition a*b means: apply b first, then a, so (a*b)*p == a*(b*p).
//////////////////////////////////////////////////////////////////////////
typedef struct n25dAffine
{
	float m00, m01, m02;   // x' = m00*x + m01*y + m02
	float m10, m11, m12;   // y' = m10*x + m11*y + m12
} n25dAffine;
//////////////////////////////////////////////////////////////////////////
// n25dPart
//////////////////////////////////////////////////////////////////////////
struct n25dPart
{
	int32_t pointcount; // Vertex count
	n25dTexture TextureID; //Assigned texture
	int32_t DrawOrder;
	//Opacity: clamp01(alpha_base + (bound ? param_cur*scale + offset : 0)).
	int32_t alpha_param_id; //-1 disables the optional param binding
	float alpha_base;
	float alpha_scale;
	float alpha_offset;
	int32_t visible; //0 hides the part; nonzero shows it
	//Part coordinates (relative of model coordinate x,y)
	float x;
	float y;
	float z; //always zero for 2d
	float width;
	float height;
	//Rotation control
	float anchor_x; //relative x coordinate to rotate at pivot point
	float anchor_y; //same as anchor_y but y
	float angle; //rotation angle in RADIANS, for child parts used sum all previous parents
	int32_t ParentPartID;
	int32_t ParentPartIDC; //internal counter Parent parts (rotation dependencies)
	n25dAffine RotationMatrix; // rotation state: 2D affine (rotation-about-pivot + translation; rigid for now, general 2x2+translation for future scale)
	//box sprite (on this moment)
	int32_t nMeshCount; //deprecated
	n25dMesh n25dMeshTransform; //Transformed mesh (to render data)
	//Original mesh
	n25dMesh n25dMeshOrigin;
	//Transforming parameters (use to change mesh state like rotate or transform vertex data)
	n25dMatrixTransform* n25dMeshParam;
	int32_t n25dMeshParamC; // Counter parameters
	int32_t n25dMeshParamCMAX; // Maximum parameters is used (need to dynamic allocate data)
	//Optional PWL tracks, indexed by parameter id. NULL means no track array.
	n25dMeshPwlTrack** n25dMeshPwl;
	int32_t n25dMeshPwlCMAX; // Allocated pointer slots
};
typedef struct n25dPart n25dPart;
//////////////////////////////////////////////////////////////////////////
// n25dPose - a named bundle of (param_id -> value) pairs. A saved pose of
// the param bus.
//////////////////////////////////////////////////////////////////////////
struct n25dPoseParam
{
	int32_t param_id;
	float value;
};
typedef struct n25dPoseParam n25dPoseParam;

struct n25dPose
{
	char*   name;      // stable identity; NULL when name_len == 0
	int32_t name_len;  // name length in bytes (authoritative, no NUL required)
	n25dPoseParam* entries;
	int32_t entryC;
	int32_t entryCMAX;
};
typedef struct n25dPose n25dPose;
//////////////////////////////////////////////////////////////////////////
// n25dMotion - a named, time-keyframed set of parameter curves.
// Easing is per segment: each key carries the easing applied to the segment
// from this key to the next (the last key's easing is unused).
//////////////////////////////////////////////////////////////////////////
// Per-segment easing. N25EASE_LINEAR = plain lerp; N25EASE_BEZIER = a cubic
// bezier with control points in the key's bz[4] (x1,y1,x2,y2) and implicit
// endpoints (0,0) and (1,1).
enum n25dMotionEase {
	N25EASE_LINEAR = 0,
	N25EASE_BEZIER = 1,
};

struct n25dMotionKey {
	float   time;    // seconds
	float   value;
	int32_t ease;    // n25dMotionEase; applies to [this key -> next key]
	float   bz[4];   // bezier control points x1,y1,x2,y2 (ease==N25EASE_BEZIER)
};
typedef struct n25dMotionKey n25dMotionKey;

struct n25dMotionCurve {
	int32_t     param_id;   // references a model param by id (params load first)
	n25dMotionKey* keys;    // sorted by time (non-decreasing)
	int32_t     keyC;
	int32_t     keyCMAX;
};
typedef struct n25dMotionCurve n25dMotionCurve;

struct n25dMotion {
	char*             name;      // stable identity; NULL when name_len == 0
	int32_t           name_len;  // name length in bytes (authoritative, no NUL required)
	n25dMotionCurve*  curves;
	int32_t           curveC;
	int32_t           curveCMAX;
};
typedef struct n25dMotion n25dMotion;
//////////////////////////////////////////////////////////////////////////
// Native physics definition. These are definition values only: spring
// positions, velocities, and other evaluation state remain caller-owned.
// Arrays and fixed-size strings are owned by the containing definition.
//////////////////////////////////////////////////////////////////////////
#define N25D_PHYSICS_MAX_SETTINGS 64
#define N25D_PHYSICS_MAX_INPUTS 4096
#define N25D_PHYSICS_MAX_OUTPUTS 4096
#define N25D_PHYSICS_MAX_VERTICES 4096
#define N25D_PHYSICS_MAX_PARAMS 4096
#define N25D_PHYSICS_SOURCE_VERSION 3
#define N25D_PHYSICS_MAX_FPS 1000.0
#define N25D_PHYSICS_REFERENCE_FPS 30.0
//Optional per-chain runtime deadzone defaults. Input thresholds use normalized
//input units; force thresholds use model units; displacement is model units
//per fixed step; velocity is model units/second; dwell is seconds.
#define N25D_PHYSICS_DEADZONE_SLEEP_VELOCITY 0.001
#define N25D_PHYSICS_DEADZONE_WAKE_VELOCITY 0.01
#define N25D_PHYSICS_DEADZONE_SLEEP_INPUT 0.001
#define N25D_PHYSICS_DEADZONE_WAKE_INPUT 0.01
#define N25D_PHYSICS_DEADZONE_SLEEP_FORCE 0.001
#define N25D_PHYSICS_DEADZONE_WAKE_FORCE 0.01
#define N25D_PHYSICS_DEADZONE_SLEEP_DISPLACEMENT 0.001
#define N25D_PHYSICS_DEADZONE_WAKE_DISPLACEMENT 0.01
#define N25D_PHYSICS_DEADZONE_DWELL 0.25
//129/256 bytes including NUL: IDs are at most 128 bytes, names 255 bytes.
#define N25D_PHYSICS_ID_LEN 129
#define N25D_PHYSICS_NAME_LEN 256

enum n25dPhysicsType {
	N25D_PHYSICS_X = 0,
	N25D_PHYSICS_Y = 1,
	N25D_PHYSICS_ANGLE = 2,
};

typedef struct n25dPhysicsVec
{
	double x;
	double y;
} n25dPhysicsVec;

typedef struct n25dPhysicsRange
{
	double minimum;
	double defaultValue;
	double maximum;
} n25dPhysicsRange;

typedef struct n25dPhysicsDictionaryEntry
{
	char id[N25D_PHYSICS_ID_LEN];
	char name[N25D_PHYSICS_NAME_LEN];
} n25dPhysicsDictionaryEntry;

typedef struct n25dPhysicsInput
{
	char id[N25D_PHYSICS_ID_LEN];
	double weight;
	int32_t type; // enum n25dPhysicsType
	int32_t reflect;
} n25dPhysicsInput;

typedef struct n25dPhysicsOutput
{
	char id[N25D_PHYSICS_ID_LEN];
	int32_t vertexIndex;
	double scale;
	double weight;
	int32_t type; // enum n25dPhysicsType
	int32_t reflect;
} n25dPhysicsOutput;

typedef struct n25dPhysicsVertex
{
	n25dPhysicsVec position;
	double mobility;
	double delay;
	double acceleration;
	double radius;
} n25dPhysicsVertex;

typedef struct n25dPhysicsSetting
{
	char id[N25D_PHYSICS_ID_LEN];
	int32_t inputBase;
	int32_t outputBase;
	int32_t vertexBase;
	n25dPhysicsInput* inputs;
	int32_t inputCount;
	n25dPhysicsOutput* outputs;
	int32_t outputCount;
	n25dPhysicsVertex* vertices;
	int32_t vertexCount;
	n25dPhysicsRange normalizationPosition;
	n25dPhysicsRange normalizationAngle;
} n25dPhysicsSetting;

typedef struct n25dPhysics
{
	int32_t version; // source definition version; currently 3
	//Fps is provenance metadata. Evaluation always uses the fixed 30 Hz rate.
	double fps;
	n25dPhysicsVec gravity;
	n25dPhysicsVec wind;
	n25dPhysicsDictionaryEntry* dictionary;
	int32_t dictionaryCount;
	n25dPhysicsSetting* settings;
	int32_t settingCount;
	int32_t inputCount;
	int32_t outputCount;
	int32_t vertexCount;
} n25dPhysics;

//Runtime spring state is caller-owned and is never part of the saved model.
//One record per native definition vertex, in setting/vertex order. Gravity and
//wind are live inputs, so they are excluded from layoutHash and observed as
//deadzone wake events rather than requiring a layout reset.
typedef struct n25dPhysicsSpring
{
	double x;
	double y;
	double vx;
	double vy;
	double lastGravityX;
	double lastGravityY;
	//Previous integrated position, used only by the optional runtime deadzone.
	//It is runtime state and is never serialized in a model definition.
	double previousX;
	double previousY;
} n25dPhysicsSpring;

//Per-state deadzone thresholds. Input deltas use rotated normalized input units;
//force deltas use model units, displacement is model units per fixed step,
//velocity is model units/second, and dwell is seconds. Sleep thresholds must
//be smaller than their corresponding wake thresholds.
typedef struct n25dPhysicsDeadzoneConfig
{
	int32_t enabled;
	double sleepVelocity;
	double wakeVelocity;
	double sleepInput;
	double wakeInput;
	double sleepForce;
	double wakeForce;
	double sleepDisplacement;
	double wakeDisplacement;
	double dwell;
} n25dPhysicsDeadzoneConfig;

//One runtime record per native setting (chain). The fixed array keeps state
//copies transactional without another allocation. Input/force/calm bookkeeping
//is per chain; every spring stores previousX/Y for displacement activity.
typedef struct n25dPhysicsChainState
{
	int32_t vertexBase;
	int32_t calm;
	int32_t haveInput;
	double calmTime;
	double inputX;
	double inputY;
	double inputAngle;
	double gravityX;
	double gravityY;
	double windX;
	double windY;
} n25dPhysicsChainState;

//Zero-initialize before n25dPhysicsStateInit, or pass a state already cleared
//by n25dPhysicsStateFree. Do not pass uninitialized storage. Init rejects a
//live/already-initialized state; StateFree accepts zero or partial state and
//leaves every field zero so the state can be reused safely. Deadzone is
//disabled in a zero-initialized state; runtime instances opt in explicitly.
//Spring/state layouts are public by-value ABI; recompile all consumers together.
typedef struct n25dPhysicsState
{
	n25dPhysicsSpring* springs;
	int32_t count;
	uint64_t layoutHash;
	int32_t chainCount;
	n25dPhysicsChainState chains[N25D_PHYSICS_MAX_SETTINGS];
	n25dPhysicsDeadzoneConfig deadzone;
} n25dPhysicsState;

//Borrowed, length-checked view of the mutable parameter bus. Evaluation writes
//only value; ids and ranges remain caller-owned for the duration of the call.
typedef struct n25dPhysicsParam
{
	const char* id;
	int32_t idLen;
	float value;
	float minimum;
	float maximum;
	float defaultValue;
} n25dPhysicsParam;
//////////////////////////////////////////////////////////////////////////
// n25dModel 
//////////////////////////////////////////////////////////////////////////
//ABI restriction: native physics extends this public by-value layout. Recompile
//all consumers with the current headers and link n25dphysics.c; old binaries
//must not be mixed with this library, especially when copying n25dModel by value.
struct n25dModel
{
	//Position
	float x;
	float y;
	float z; //always zero for 2d
	//Size
	float width;
	float height;
	//Texture
	n25dTexture texture;
	//Parts
	int32_t nPartCount;
	int32_t nPartCount_max;
	//Global parameters (need for transforming meshes)
	int32_t nParamC;
	int32_t nParamCMAX;
	//Model name
	int32_t nModelNameLen;
	//Poses (named param-value bundles)
	int32_t nPoseC;
	int32_t nPoseCMAX;
	//Motions (named time-keyframed param curves)
	int32_t nMotionC;
	int32_t nMotionCMAX;
	//Optional two-parameter evaluator grids, at most one band per part
	int32_t nEvaluatorBandC;
	int32_t nEvaluatorBandCMAX;
	//Pointers
	n25dParam* nParam;
	n25dPart* nPart;
	n25dPose* nPose;
	n25dMotion* nMotion;
	n25dEvaluatorBand* nEvaluatorBand;
	char* nModelName;
	//Optional self-contained native physics definition. Appended to preserve
	//existing field offsets. The model owns all arrays in nPhysics; spring
	//state is not part of the model. nPhysicsPresent distinguishes an absent
	//definition from a present, valid empty definition.
	n25dPhysics nPhysics;
	int32_t nPhysicsPresent;
};
typedef struct n25dModel n25dModel;