//-----------------------------------------------------------------------------
// A library wrapper around SolveSpace, to permit someone to use its constraint
// solver without coupling their program too much to SolveSpace's internals.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include <algorithm>
#include "solvespace.h"
#include <slvs.h>
#include <string>

namespace SolveSpace {

Sketch SK = {};

// Thrown when the host asks to unwind. Private to this file: it is
// caught at the guarded entry point and never crosses extern "C".
namespace { struct SlvsRecoverableError {}; }

// True only while control is inside an entry point that can catch the
// throw above. Unwinding from anywhere else would reach no handler and
// call std::terminate(), which is strictly worse than the abort() this
// is meant to avoid, so outside a guarded call we still abort.
static bool g_inGuardedCall = false;

static Slvs_FatalErrorHandler g_fatalErrorHandler  = NULL;
static void                  *g_fatalErrorContext  = NULL;
static bool                   g_inFatalErrorHandler = false;

// The single point at which the library gives up and hands control to the
// host. Everything that would otherwise abort() outright funnels through
// here, so there is one place to audit, test, and reason about.
//
// Returns what the host wants done. With no handler installed, or if a
// fault is raised from inside the handler itself, it preserves the previous
// behavior: write the diagnostic to stderr and ask to abort.
static Slvs_FatalErrorAction Slvs_HandoffToHost(const char *message) {
    if(!g_fatalErrorHandler || g_inFatalErrorHandler) {
        fprintf(stderr, "%s", message);
        return SLVS_FATAL_ABORT;
    }

    g_inFatalErrorHandler = true;
    Slvs_FatalErrorAction action =
        g_fatalErrorHandler(message, g_fatalErrorContext);
    g_inFatalErrorHandler = false;
    return action;
}

void Platform::FatalError(const std::string &message) {
    if(Slvs_HandoffToHost(message.c_str()) == SLVS_FATAL_RETURN_ERROR
           && g_inGuardedCall) {
        throw SlvsRecoverableError();
    }
    abort();
}

void Group::GenerateEquations(Sketch *, IdList<Equation,hEquation> *) {
    // Nothing to do for now.
}

} // namespace SolveSpace

using namespace SolveSpace;

static System SYS;
static ParamSet dragged;
static std::map<uint32_t, double> paramWeight;  // [HobbyCAD 0009]

extern "C" {

void Slvs_SetFatalErrorHandler(Slvs_FatalErrorHandler handler, void *context) {
    g_fatalErrorHandler = handler;
    g_fatalErrorContext = context;
}

const char *Slvs_GetVersion(void) {
    return SLVS_LIBRARY_VERSION;
}

// [HobbyCAD] The C API's block and the internal one are the same number.
static_assert(SLVS_HOBBYCAD_TYPE_BASE == HOBBYCAD_TYPE_BASE,
              "slvs.h and sketch.h disagree on the fork's type block");

bool Slvs_CheckAbi(int abiVersion, size_t systemSize,
                   size_t entitySize, size_t constraintSize) {
    return abiVersion == SLVS_ABI_VERSION
        && systemSize == sizeof(Slvs_System)
        && entitySize == sizeof(Slvs_Entity)
        && constraintSize == sizeof(Slvs_Constraint);
}

static ConstraintBase::Type Slvs_CTypeToConstraintBaseType(int type) {
    switch(type) {
case SLVS_C_POINTS_COINCIDENT:   return ConstraintBase::Type::POINTS_COINCIDENT;
case SLVS_C_PT_PT_DISTANCE:      return ConstraintBase::Type::PT_PT_DISTANCE;
case SLVS_C_PT_PT_DISTANCE_MIN:  return ConstraintBase::Type::PT_PT_DISTANCE_MIN;
case SLVS_C_PT_PT_DISTANCE_MAX:  return ConstraintBase::Type::PT_PT_DISTANCE_MAX;
case SLVS_C_PT_PLANE_DISTANCE:   return ConstraintBase::Type::PT_PLANE_DISTANCE;
case SLVS_C_PT_LINE_DISTANCE:    return ConstraintBase::Type::PT_LINE_DISTANCE;
case SLVS_C_PT_FACE_DISTANCE:    return ConstraintBase::Type::PT_FACE_DISTANCE;
case SLVS_C_PT_IN_PLANE:         return ConstraintBase::Type::PT_IN_PLANE;
case SLVS_C_PT_ON_LINE:          return ConstraintBase::Type::PT_ON_LINE;
case SLVS_C_PT_ON_CUBIC:         return ConstraintBase::Type::PT_ON_CUBIC;
case SLVS_C_CURVATURE:           return ConstraintBase::Type::CURVATURE;
case SLVS_C_PT_ON_RATIONAL_CUBIC: return ConstraintBase::Type::PT_ON_RATIONAL_CUBIC;
case SLVS_C_TANGENT_ANGLE:       return ConstraintBase::Type::TANGENT_ANGLE;
case SLVS_C_CURVATURE_RATIONAL:  return ConstraintBase::Type::CURVATURE_RATIONAL;
case SLVS_C_TANGENT_ANGLE_RATIONAL: return ConstraintBase::Type::TANGENT_ANGLE_RATIONAL;
case SLVS_C_ARC_MIDPOINT:        return ConstraintBase::Type::ARC_MIDPOINT;
case SLVS_C_PT_ON_FACE:          return ConstraintBase::Type::PT_ON_FACE;
case SLVS_C_EQUAL_LENGTH_LINES:  return ConstraintBase::Type::EQUAL_LENGTH_LINES;
case SLVS_C_LENGTH_RATIO:        return ConstraintBase::Type::LENGTH_RATIO;
case SLVS_C_ARC_ARC_LEN_RATIO:   return ConstraintBase::Type::ARC_ARC_LEN_RATIO;
case SLVS_C_ARC_LINE_LEN_RATIO:  return ConstraintBase::Type::ARC_LINE_LEN_RATIO;
case SLVS_C_EQ_LEN_PT_LINE_D:    return ConstraintBase::Type::EQ_LEN_PT_LINE_D;
case SLVS_C_EQ_PT_LN_DISTANCES:  return ConstraintBase::Type::EQ_PT_LN_DISTANCES;
case SLVS_C_EQUAL_ANGLE:         return ConstraintBase::Type::EQUAL_ANGLE;
case SLVS_C_EQUAL_LINE_ARC_LEN:  return ConstraintBase::Type::EQUAL_LINE_ARC_LEN;
case SLVS_C_LENGTH_DIFFERENCE:   return ConstraintBase::Type::LENGTH_DIFFERENCE;
case SLVS_C_ARC_ARC_DIFFERENCE:  return ConstraintBase::Type::ARC_ARC_DIFFERENCE;
case SLVS_C_ARC_LINE_DIFFERENCE: return ConstraintBase::Type::ARC_LINE_DIFFERENCE;
case SLVS_C_SYMMETRIC:           return ConstraintBase::Type::SYMMETRIC;
case SLVS_C_SYMMETRIC_HORIZ:     return ConstraintBase::Type::SYMMETRIC_HORIZ;
case SLVS_C_SYMMETRIC_VERT:      return ConstraintBase::Type::SYMMETRIC_VERT;
case SLVS_C_SYMMETRIC_LINE:      return ConstraintBase::Type::SYMMETRIC_LINE;
case SLVS_C_AT_MIDPOINT:         return ConstraintBase::Type::AT_MIDPOINT;
case SLVS_C_HORIZONTAL:          return ConstraintBase::Type::HORIZONTAL;
case SLVS_C_VERTICAL:            return ConstraintBase::Type::VERTICAL;
case SLVS_C_DIAMETER:            return ConstraintBase::Type::DIAMETER;
case SLVS_C_PT_ON_CIRCLE:        return ConstraintBase::Type::PT_ON_CIRCLE;
case SLVS_C_SAME_ORIENTATION:    return ConstraintBase::Type::SAME_ORIENTATION;
case SLVS_C_ANGLE:               return ConstraintBase::Type::ANGLE;
case SLVS_C_PARALLEL:            return ConstraintBase::Type::PARALLEL;
case SLVS_C_PERPENDICULAR:       return ConstraintBase::Type::PERPENDICULAR;
case SLVS_C_ARC_LINE_TANGENT:    return ConstraintBase::Type::ARC_LINE_TANGENT;
case SLVS_C_CIRCLE_LINE_TANGENT: return ConstraintBase::Type::CIRCLE_LINE_TANGENT;
case SLVS_C_PT_ON_ELLIPSE:       return ConstraintBase::Type::PT_ON_ELLIPSE;
case SLVS_C_ELLIPSE_LINE_TANGENT: return ConstraintBase::Type::ELLIPSE_LINE_TANGENT;
case SLVS_C_CUBIC_LINE_TANGENT:  return ConstraintBase::Type::CUBIC_LINE_TANGENT;
case SLVS_C_EQUAL_RADIUS:        return ConstraintBase::Type::EQUAL_RADIUS;
case SLVS_C_PROJ_PT_DISTANCE:    return ConstraintBase::Type::PROJ_PT_DISTANCE;
case SLVS_C_WHERE_DRAGGED:       return ConstraintBase::Type::WHERE_DRAGGED;
case SLVS_C_CURVE_CURVE_TANGENT: return ConstraintBase::Type::CURVE_CURVE_TANGENT;
case SLVS_C_CURVATURE_CONTINUOUS: return ConstraintBase::Type::CURVATURE_CONTINUOUS;
default: Platform::FatalError("bad constraint type " + std::to_string(type));
    }
}

static EntityBase::Type Slvs_CTypeToEntityBaseType(int type) {
    switch(type) {
case SLVS_E_POINT_IN_3D:        return EntityBase::Type::POINT_IN_3D;
case SLVS_E_POINT_IN_2D:        return EntityBase::Type::POINT_IN_2D;
case SLVS_E_NORMAL_IN_3D:       return EntityBase::Type::NORMAL_IN_3D;
case SLVS_E_NORMAL_IN_2D:       return EntityBase::Type::NORMAL_IN_2D;
case SLVS_E_DISTANCE:           return EntityBase::Type::DISTANCE;
case SLVS_E_WORKPLANE:          return EntityBase::Type::WORKPLANE;
case SLVS_E_LINE_SEGMENT:       return EntityBase::Type::LINE_SEGMENT;
case SLVS_E_CUBIC:              return EntityBase::Type::CUBIC;
case SLVS_E_CIRCLE:             return EntityBase::Type::CIRCLE;
case SLVS_E_ARC_OF_CIRCLE:      return EntityBase::Type::ARC_OF_CIRCLE;
case SLVS_E_TRANSFORM:          return EntityBase::Type::POINT_N_TRANSFORM;
case SLVS_E_TRANSFORM_ROT:      return EntityBase::Type::POINT_N_TRANSFORM_ROT;
case SLVS_E_TRANSFORM_SCALE:    return EntityBase::Type::POINT_N_TRANSFORM_SCALE;
case SLVS_E_TRANSFORM_ROT3D:    return EntityBase::Type::POINT_N_TRANSFORM_ROT3D;
case SLVS_E_RATIONAL_CUBIC:     return EntityBase::Type::RATIONAL_CUBIC;
case SLVS_E_ELLIPSE:            return EntityBase::Type::ELLIPSE;
default: Platform::FatalError("bad entity type " + std::to_string(type));
    }
}

static bool Slvs_CanInitiallySatisfy(const ConstraintBase &c) {
    switch(c.type) {
    case ConstraintBase::Type::CUBIC_LINE_TANGENT:
    case ConstraintBase::Type::PARALLEL:
        // Can't initially satisfy if not projected onto a workplane
        return c.workplane != EntityBase::FREE_IN_3D;

    case ConstraintBase::Type::PT_PT_DISTANCE:
    // [HobbyCAD] MIN/MAX are NOT auto-satisfied on creation: the C-API caller
    // supplies an explicit bound, so ModifyToSatisfy must not overwrite valA
    // with the current distance. The slack (seeded in Generate) starts them
    // reasonably and the solve enforces the bound.
    case ConstraintBase::Type::PROJ_PT_DISTANCE:
    case ConstraintBase::Type::PT_LINE_DISTANCE:
    case ConstraintBase::Type::PT_PLANE_DISTANCE:
    case ConstraintBase::Type::PT_FACE_DISTANCE:
    case ConstraintBase::Type::EQUAL_LENGTH_LINES:
    case ConstraintBase::Type::EQ_LEN_PT_LINE_D:
    case ConstraintBase::Type::EQ_PT_LN_DISTANCES:
    case ConstraintBase::Type::LENGTH_RATIO:
    case ConstraintBase::Type::ARC_ARC_LEN_RATIO:
    case ConstraintBase::Type::ARC_LINE_LEN_RATIO:
    case ConstraintBase::Type::LENGTH_DIFFERENCE:
    case ConstraintBase::Type::ARC_ARC_DIFFERENCE:
    case ConstraintBase::Type::ARC_LINE_DIFFERENCE:
    case ConstraintBase::Type::DIAMETER:
    case ConstraintBase::Type::CURVATURE:
    case ConstraintBase::Type::TANGENT_ANGLE:
    case ConstraintBase::Type::CURVATURE_RATIONAL:
    case ConstraintBase::Type::TANGENT_ANGLE_RATIONAL:
    case ConstraintBase::Type::EQUAL_RADIUS:
    case ConstraintBase::Type::EQUAL_LINE_ARC_LEN:
    case ConstraintBase::Type::PT_IN_PLANE:
    case ConstraintBase::Type::PT_ON_FACE:
    case ConstraintBase::Type::PT_ON_CIRCLE:
    case ConstraintBase::Type::HORIZONTAL:
    case ConstraintBase::Type::VERTICAL:
    case ConstraintBase::Type::PERPENDICULAR:
    case ConstraintBase::Type::ANGLE:
    case ConstraintBase::Type::EQUAL_ANGLE:
    case ConstraintBase::Type::ARC_LINE_TANGENT:
    case ConstraintBase::Type::CIRCLE_LINE_TANGENT:
    case ConstraintBase::Type::CURVE_CURVE_TANGENT:
    case ConstraintBase::Type::CURVATURE_CONTINUOUS:
        return true;

    case ConstraintBase::Type::ARC_MIDPOINT:
    case ConstraintBase::Type::AT_MIDPOINT:
        // Can initially satisfy if between a line segment and a workplane
        return c.ptA == EntityBase::NO_ENTITY;

    case ConstraintBase::Type::PT_ON_LINE:
        // The parametric form carries t; ModifyToSatisfy projects the point
        // onto the line, otherwise t starts at 0 and a satisfied constraint
        // still moves the geometry on every solve (upstream #1775).
        return true;

    case ConstraintBase::Type::POINTS_COINCIDENT:
    case ConstraintBase::Type::PT_ON_CUBIC:
    case ConstraintBase::Type::PT_ON_RATIONAL_CUBIC:
    case ConstraintBase::Type::PT_ON_ELLIPSE:
    case ConstraintBase::Type::ELLIPSE_LINE_TANGENT:
        // [HobbyCAD 0028] Nothing to seed: no value, no parameter.
    case ConstraintBase::Type::PT_PT_DISTANCE_MIN:
    case ConstraintBase::Type::PT_PT_DISTANCE_MAX:
    case ConstraintBase::Type::SYMMETRIC:
    case ConstraintBase::Type::SYMMETRIC_HORIZ:
    case ConstraintBase::Type::SYMMETRIC_VERT:
    case ConstraintBase::Type::SYMMETRIC_LINE:
    case ConstraintBase::Type::SAME_ORIENTATION:
    case ConstraintBase::Type::WHERE_DRAGGED:
    case ConstraintBase::Type::COMMENT:
    case ConstraintBase::Type::RELATION:
        // Can't initially satisfy these constraints
        return false;
    }
    ssassert(false, "Unexpected constraint type");
}

bool Slvs_IsFreeIn3D(Slvs_Entity e) {
    return e.h == SLVS_FREE_IN_3D;
}

bool Slvs_Is3D(Slvs_Entity e) {
    return e.wrkpl == SLVS_FREE_IN_3D;
}

bool Slvs_IsNone(Slvs_Entity e) {
    return e.h == 0;
}

bool Slvs_IsPoint2D(Slvs_Entity e) {
    return e.type == SLVS_E_POINT_IN_2D;
}

bool Slvs_IsPoint3D(Slvs_Entity e) {
    return e.type == SLVS_E_POINT_IN_3D;
}

bool Slvs_IsNormal2D(Slvs_Entity e) {
    return e.type == SLVS_E_NORMAL_IN_2D;
}

bool Slvs_IsNormal3D(Slvs_Entity e) {
    return e.type == SLVS_E_NORMAL_IN_3D;
}

bool Slvs_IsLine(Slvs_Entity e) {
    return e.type == SLVS_E_LINE_SEGMENT;
}

bool Slvs_IsLine2D(Slvs_Entity e) {
    return e.type == SLVS_E_LINE_SEGMENT && !Slvs_Is3D(e);
}

bool Slvs_IsLine3D(Slvs_Entity e) {
    return e.type == SLVS_E_LINE_SEGMENT && Slvs_Is3D(e);
}

bool Slvs_IsCubic(Slvs_Entity e) {
    return e.type == SLVS_E_CUBIC;
}

bool Slvs_IsArc(Slvs_Entity e) {
    return e.type == SLVS_E_ARC_OF_CIRCLE;
}

bool Slvs_IsWorkplane(Slvs_Entity e) {
    return e.type == SLVS_E_WORKPLANE;
}

bool Slvs_IsDistance(Slvs_Entity e) {
    return e.type == SLVS_E_DISTANCE;
}

bool Slvs_IsPoint(Slvs_Entity e) {
    switch(e.type) {
        case SLVS_E_POINT_IN_3D:
        case SLVS_E_POINT_IN_2D:
            return true;
        default:
            return false;
    }
}

bool Slvs_IsCircle(Slvs_Entity e) {
    return e.type == SLVS_E_CIRCLE || e.type == SLVS_E_ARC_OF_CIRCLE;
}

Slvs_hParam Slvs_AddParam(double val) {
    Param pa = {};
    pa.val   = val;
    SK.param.AddAndAssignId(&pa);
    return pa.h.v;
}

// entities
Slvs_Entity Slvs_AddPoint2D(uint32_t grouph, double u, double v, Slvs_Entity workplane) {
    Slvs_hParam uph      = Slvs_AddParam(u);
    Slvs_hParam vph      = Slvs_AddParam(v);
    EntityBase e  = {};
    e.type        = EntityBase::Type::POINT_IN_2D;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.param[0].v  = uph;
    e.param[1].v  = vph;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_POINT_IN_2D;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.param[0] = uph;
    ce.param[1] = vph;
    return ce;
}

Slvs_Entity Slvs_AddPoint3D(uint32_t grouph, double x, double y, double z) {
    Slvs_hParam xph      = Slvs_AddParam(x);
    Slvs_hParam yph      = Slvs_AddParam(y);
    Slvs_hParam zph      = Slvs_AddParam(z);
    EntityBase e  = {};
    e.type        = EntityBase::Type::POINT_IN_3D;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.param[0].v  = xph;
    e.param[1].v  = yph;
    e.param[2].v  = zph;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_POINT_IN_3D;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.param[0] = xph;
    ce.param[1] = yph;
    ce.param[2] = zph;
    return ce;
}

/* [HobbyCAD] A live-source transformed point: src translated by (dx,dy,dz),
   the translation being three solver params. The copy follows the source
   symbolically (unlike POINT_N_TRANS, a numeric step-and-repeat snapshot). */
Slvs_Entity Slvs_AddTransform(uint32_t grouph, Slvs_Entity src,
                              double dx, double dy, double dz) {
    Slvs_hParam xph = Slvs_AddParam(dx);
    Slvs_hParam yph = Slvs_AddParam(dy);
    Slvs_hParam zph = Slvs_AddParam(dz);
    EntityBase e  = {};
    e.type        = EntityBase::Type::POINT_N_TRANSFORM;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.point[0].v  = src.h;
    e.param[0].v  = xph;
    e.param[1].v  = yph;
    e.param[2].v  = zph;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_TRANSFORM;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.point[0] = src.h;
    ce.param[0] = xph;
    ce.param[1] = yph;
    ce.param[2] = zph;
    return ce;
}

/* [HobbyCAD] Live-source point rotated about Z by `angle` (radians), then
   translated by (dx,dy,dz); the angle and translation are all solved. */
Slvs_Entity Slvs_AddTransformRot(uint32_t grouph, Slvs_Entity src,
                                 double dx, double dy, double dz, double angle) {
    Slvs_hParam xph = Slvs_AddParam(dx);
    Slvs_hParam yph = Slvs_AddParam(dy);
    Slvs_hParam zph = Slvs_AddParam(dz);
    Slvs_hParam aph = Slvs_AddParam(angle);
    EntityBase e  = {};
    e.type        = EntityBase::Type::POINT_N_TRANSFORM_ROT;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.point[0].v  = src.h;
    e.param[0].v  = xph;
    e.param[1].v  = yph;
    e.param[2].v  = zph;
    e.param[3].v  = aph;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_TRANSFORM_ROT;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.point[0] = src.h;
    ce.param[0] = xph;
    ce.param[1] = yph;
    ce.param[2] = zph;
    ce.param[3] = aph;
    return ce;
}

/* [HobbyCAD] Live-source point scaled about the origin by `scale`, then
   translated by (dx,dy,dz); scale and translation are all solved. */
Slvs_Entity Slvs_AddTransformScale(uint32_t grouph, Slvs_Entity src,
                                   double dx, double dy, double dz, double scale) {
    Slvs_hParam xph = Slvs_AddParam(dx);
    Slvs_hParam yph = Slvs_AddParam(dy);
    Slvs_hParam zph = Slvs_AddParam(dz);
    Slvs_hParam sph = Slvs_AddParam(scale);
    EntityBase e  = {};
    e.type        = EntityBase::Type::POINT_N_TRANSFORM_SCALE;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.point[0].v  = src.h;
    e.param[0].v  = xph;
    e.param[1].v  = yph;
    e.param[2].v  = zph;
    e.param[3].v  = sph;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_TRANSFORM_SCALE;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.point[0] = src.h;
    ce.param[0] = xph;
    ce.param[1] = yph;
    ce.param[2] = zph;
    ce.param[3] = sph;
    return ce;
}

/* [HobbyCAD] Live-source point rotated about a fixed arbitrary axis (ax,ay,az;
   normalized and held constant in numPoint -- not a solver param) by `angle`
   (radians, solved), then translated by (dx,dy,dz) (solved). */
Slvs_Entity Slvs_AddTransformRot3D(uint32_t grouph, Slvs_Entity src,
                                   double dx, double dy, double dz,
                                   double ax, double ay, double az, double angle) {
    Slvs_hParam xph = Slvs_AddParam(dx);
    Slvs_hParam yph = Slvs_AddParam(dy);
    Slvs_hParam zph = Slvs_AddParam(dz);
    Slvs_hParam aph = Slvs_AddParam(angle);
    EntityBase e  = {};
    e.type        = EntityBase::Type::POINT_N_TRANSFORM_ROT3D;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.point[0].v  = src.h;
    double m = sqrt(ax*ax + ay*ay + az*az);
    if(m > 0) { ax /= m; ay /= m; az /= m; }
    e.numPoint    = Vector::From(ax, ay, az);   // fixed unit rotation axis
    e.param[0].v  = xph;
    e.param[1].v  = yph;
    e.param[2].v  = zph;
    e.param[3].v  = aph;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_TRANSFORM_ROT3D;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.point[0] = src.h;
    ce.param[0] = xph;
    ce.param[1] = yph;
    ce.param[2] = zph;
    ce.param[3] = aph;
    return ce;
}

Slvs_Entity Slvs_AddNormal2D(uint32_t grouph, Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::NORMAL_IN_2D;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_NORMAL_IN_2D;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    return ce;
}

Slvs_Entity Slvs_AddNormal3D(uint32_t grouph, double qw, double qx, double qy, double qz) {
    Slvs_hParam wph      = Slvs_AddParam(qw);
    Slvs_hParam xph      = Slvs_AddParam(qx);
    Slvs_hParam yph      = Slvs_AddParam(qy);
    Slvs_hParam zph      = Slvs_AddParam(qz);
    EntityBase e  = {};
    e.type        = EntityBase::Type::NORMAL_IN_3D;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.param[0].v  = wph;
    e.param[1].v  = xph;
    e.param[2].v  = yph;
    e.param[3].v  = zph;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_NORMAL_IN_3D;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.param[0] = wph;
    ce.param[1] = xph;
    ce.param[2] = yph;
    ce.param[3] = zph;
    return ce;
}

Slvs_Entity Slvs_AddDistance(uint32_t grouph, double value, Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    }
    Slvs_hParam valueph  = Slvs_AddParam(value);
    EntityBase e  = {};
    e.type        = EntityBase::Type::DISTANCE;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.param[0].v  = valueph;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_DISTANCE;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.param[0] = valueph;
    return ce;
}

Slvs_Entity Slvs_AddLine2D(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    } else if(!Slvs_IsPoint2D(ptA)) {
        Platform::FatalError("ptA argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptB)) {
        Platform::FatalError("ptB argument is not a 2d point");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::LINE_SEGMENT;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.point[0].v  = ptA.h;
    e.point[1].v  = ptB.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_LINE_SEGMENT;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.point[0] = ptA.h;
    ce.point[1] = ptB.h;
    return ce;
}

Slvs_Entity Slvs_AddLine3D(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB) {
    if(!Slvs_IsPoint3D(ptA)) {
        Platform::FatalError("ptA argument is not a 3d point");
    } else if(!Slvs_IsPoint3D(ptB)) {
        Platform::FatalError("ptB argument is not a 3d point");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::LINE_SEGMENT;
    e.group.v     = grouph;
    e.workplane.v = EntityBase::FREE_IN_3D.v;
    e.point[0].v  = ptA.h;
    e.point[1].v  = ptB.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_LINE_SEGMENT;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.point[0] = ptA.h;
    ce.point[1] = ptB.h;
    return ce;
}

Slvs_Entity Slvs_AddCubic(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity ptC, Slvs_Entity ptD, Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    } else if(!Slvs_IsPoint2D(ptA)) {
        Platform::FatalError("ptA argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptB)) {
        Platform::FatalError("ptB argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptC)) {
        Platform::FatalError("ptC argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptD)) {
        Platform::FatalError("ptD argument is not a 2d point");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::CUBIC;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.point[0].v  = ptA.h;
    e.point[1].v  = ptB.h;
    e.point[2].v  = ptC.h;
    e.point[3].v  = ptD.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_CUBIC;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.point[0] = ptA.h;
    ce.point[1] = ptB.h;
    ce.point[2] = ptC.h;
    ce.point[3] = ptD.h;
    return ce;
}

Slvs_Entity Slvs_AddRationalCubic(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity ptC, Slvs_Entity ptD, double w0, double w1, double w2, double w3, Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    } else if(!Slvs_IsPoint2D(ptA)) { Platform::FatalError("ptA argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptB)) { Platform::FatalError("ptB argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptC)) { Platform::FatalError("ptC argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(ptD)) { Platform::FatalError("ptD argument is not a 2d point"); }
    Slvs_hParam w0h = Slvs_AddParam(w0);
    Slvs_hParam w1h = Slvs_AddParam(w1);
    Slvs_hParam w2h = Slvs_AddParam(w2);
    Slvs_hParam w3h = Slvs_AddParam(w3);
    EntityBase e  = {};
    e.type        = EntityBase::Type::RATIONAL_CUBIC;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.point[0].v  = ptA.h; e.point[1].v = ptB.h; e.point[2].v = ptC.h; e.point[3].v = ptD.h;
    e.param[0].v  = w0h; e.param[1].v = w1h; e.param[2].v = w2h; e.param[3].v = w3h;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v; ce.type = SLVS_E_RATIONAL_CUBIC;
    ce.group = grouph; ce.wrkpl = workplane.h;
    ce.point[0]=ptA.h; ce.point[1]=ptB.h; ce.point[2]=ptC.h; ce.point[3]=ptD.h;
    ce.param[0]=w0h; ce.param[1]=w1h; ce.param[2]=w2h; ce.param[3]=w3h;
    return ce;
}


Slvs_Entity Slvs_AddArc(uint32_t grouph, Slvs_Entity normal, Slvs_Entity center, Slvs_Entity start, Slvs_Entity end,
                            Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    } else if(!Slvs_IsNormal3D(normal)) {
        Platform::FatalError("normal argument is not a 3d normal");
    } else if(!Slvs_IsPoint2D(center)) {
        Platform::FatalError("center argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(start)) {
        Platform::FatalError("start argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(end)) {
        Platform::FatalError("end argument is not a 2d point");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::ARC_OF_CIRCLE;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.normal.v    = normal.h;
    e.point[0].v  = center.h;
    e.point[1].v  = start.h;
    e.point[2].v  = end.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_ARC_OF_CIRCLE;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.normal = normal.h;
    ce.point[0] = center.h;
    ce.point[1] = start.h;
    ce.point[2] = end.h;
    return ce;
}

// [HobbyCAD 0028] Ellipse: center, +major end, +minor end, all 2d points on
// the workplane. The entity itself keeps the two axes perpendicular.
Slvs_Entity Slvs_AddEllipse(uint32_t grouph, Slvs_Entity normal, Slvs_Entity center, Slvs_Entity majorEnd, Slvs_Entity minorEnd,
                            Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    } else if(!Slvs_IsNormal3D(normal)) {
        Platform::FatalError("normal argument is not a 3d normal");
    } else if(!Slvs_IsPoint2D(center)) {
        Platform::FatalError("center argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(majorEnd)) {
        Platform::FatalError("majorEnd argument is not a 2d point");
    } else if(!Slvs_IsPoint2D(minorEnd)) {
        Platform::FatalError("minorEnd argument is not a 2d point");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::ELLIPSE;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.normal.v    = normal.h;
    e.point[0].v  = center.h;
    e.point[1].v  = majorEnd.h;
    e.point[2].v  = minorEnd.h;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_ELLIPSE;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.normal = normal.h;
    ce.point[0] = center.h;
    ce.point[1] = majorEnd.h;
    ce.point[2] = minorEnd.h;
    return ce;
}

Slvs_Entity Slvs_AddCircle(uint32_t grouph, Slvs_Entity normal, Slvs_Entity center, Slvs_Entity radius,
                            Slvs_Entity workplane) {
    if(!Slvs_IsWorkplane(workplane)) {
        Platform::FatalError("workplane argument is not a workplane");
    } else if(!Slvs_IsNormal3D(normal)) {
        Platform::FatalError("normal argument is not a 3d normal");
    } else if(!Slvs_IsPoint2D(center)) {
        Platform::FatalError("center argument is not a 2d point");
    } else if(!Slvs_IsDistance(radius)) {
        Platform::FatalError("radius argument is not a distance");
    }
    EntityBase e  = {};
    e.type        = EntityBase::Type::CIRCLE;
    e.group.v     = grouph;
    e.workplane.v = workplane.h;
    e.normal.v    = normal.h;
    e.point[0].v  = center.h;
    e.distance.v  = radius.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_CIRCLE;
    ce.group = grouph;
    ce.wrkpl = workplane.h;
    ce.normal = normal.h;
    ce.point[0] = center.h;
    ce.distance = radius.h;
    return ce;
}

Slvs_Entity Slvs_AddWorkplane(uint32_t grouph, Slvs_Entity origin, Slvs_Entity nm) {
    EntityBase e  = {};
    e.type        = EntityBase::Type::WORKPLANE;
    e.group.v     = grouph;
    e.workplane.v = SLVS_FREE_IN_3D;
    e.point[0].v  = origin.h;
    e.normal.v    = nm.h;
    e.sketch = &SK;
    SK.entity.AddAndAssignId(&e);

    Slvs_Entity ce = Slvs_Entity {};
    ce.h = e.h.v;
    ce.type = SLVS_E_WORKPLANE;
    ce.group = grouph;
    ce.wrkpl = SLVS_FREE_IN_3D;
    ce.point[0] = origin.h;
    ce.normal = nm.h;
    return ce;
}

Slvs_Entity Slvs_AddBase2D(uint32_t grouph) {
    Vector u      = {1, 0, 0};
    Vector v      = {0, 1, 0};
    Quaternion q  = Quaternion::From(u, v);
    Slvs_Entity nm = Slvs_AddNormal3D(grouph, q.w, q.vx, q.vy, q.vz);
    return Slvs_AddWorkplane(grouph, Slvs_AddPoint3D(grouph, 0, 0, 0), nm);
}

// constraints

Slvs_Constraint Slvs_AddConstraint(uint32_t grouph,
    int type, Slvs_Entity workplane, double val, Slvs_Entity ptA,
    Slvs_Entity ptB = SLVS_E_NONE, Slvs_Entity entityA = SLVS_E_NONE,
    Slvs_Entity entityB = SLVS_E_NONE, Slvs_Entity entityC = SLVS_E_NONE,
    Slvs_Entity entityD = SLVS_E_NONE, int other = 0, int other2 = 0) {
    ConstraintBase c = {};
    c.type           = Slvs_CTypeToConstraintBaseType(type);
    c.group.v        = grouph;
    c.workplane.v    = workplane.h;
    c.valA           = val;
    c.ptA.v          = ptA.h;
    c.ptB.v          = ptB.h;
    c.entityA.v      = entityA.h;
    c.entityB.v      = entityB.h;
    c.entityC.v      = entityC.h;
    c.entityD.v      = entityD.h;
    c.other          = other ? true : false;
    c.other2         = other2 ? true : false;
    SK.constraint.AddAndAssignId(&c);

    Slvs_Constraint cc = Slvs_Constraint {};
    cc.h = c.h.v;
    cc.type = type;
    cc.group = grouph;
    cc.wrkpl = workplane.h;
    cc.valA = val;
    cc.ptA = ptA.h;
    cc.ptB = ptB.h;
    cc.entityA = entityA.h;
    cc.entityB = entityB.h;
    cc.entityC = entityC.h;
    cc.entityD = entityD.h;
    cc.other = other ? true : false;
    cc.other2 = other2 ? true : false;
    return cc;
}

Slvs_Constraint Slvs_Coincident(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsPoint(entityA) && Slvs_IsPoint(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_POINTS_COINCIDENT, workplane, 0., entityA, entityB);
    } else if(Slvs_IsPoint(entityA) && Slvs_IsWorkplane(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_PT_IN_PLANE, SLVS_E_FREE_IN_3D, 0., entityA, SLVS_E_NONE, entityB);
    } else if(Slvs_IsPoint(entityA) && Slvs_IsLine(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_PT_ON_LINE, workplane, 0., entityA, SLVS_E_NONE, entityB);
    } else if(Slvs_IsPoint(entityA) && (Slvs_IsCircle(entityB) || Slvs_IsArc(entityB))) {
        return Slvs_AddConstraint(grouph, SLVS_C_PT_ON_CIRCLE, workplane, 0., entityA, SLVS_E_NONE, entityB);
    }
    Platform::FatalError("Invalid arguments for coincident constraint");
}

Slvs_Constraint Slvs_Distance(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value, Slvs_Entity workplane) {
    if(Slvs_IsPoint(entityA) && Slvs_IsPoint(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_PT_PT_DISTANCE, workplane, value, entityA, entityB);
    } else if(Slvs_IsPoint(entityA) && Slvs_IsWorkplane(entityB) && Slvs_Is3D(workplane)) {
        return Slvs_AddConstraint(grouph, SLVS_C_PT_PLANE_DISTANCE, entityB, value, entityA, SLVS_E_NONE, entityB);
    } else if(Slvs_IsPoint(entityA) && Slvs_IsLine(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_PT_LINE_DISTANCE, workplane, value, entityA, SLVS_E_NONE, entityB);
    }
    Platform::FatalError("Invalid arguments for distance constraint");
}

Slvs_Constraint Slvs_Equal(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsLine(entityA) && Slvs_IsLine(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_EQUAL_LENGTH_LINES, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    } else if(Slvs_IsLine(entityA) && (Slvs_IsArc(entityB) || Slvs_IsCircle(entityB))) {
        return Slvs_AddConstraint(grouph, SLVS_C_EQUAL_LINE_ARC_LEN, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    } else if((Slvs_IsArc(entityA) || Slvs_IsCircle(entityA)) && (Slvs_IsArc(entityB) || Slvs_IsCircle(entityB))) {
        return Slvs_AddConstraint(grouph, SLVS_C_EQUAL_RADIUS, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for equal constraint");
}

Slvs_Constraint Slvs_EqualAngle(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity entityC, Slvs_Entity entityD, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsLine2D(entityA) && Slvs_IsLine2D(entityB) && Slvs_IsLine2D(entityC) && Slvs_IsLine2D(entityD) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_EQUAL_ANGLE, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB, entityC, entityD);
    }
    Platform::FatalError("Invalid arguments for equal angle constraint");
}

Slvs_Constraint Slvs_EqualPointToLine(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity entityC, Slvs_Entity entityD, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsPoint2D(entityA) && Slvs_IsLine2D(entityB) && Slvs_IsPoint2D(entityC) && Slvs_IsLine2D(entityD) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_EQ_PT_LN_DISTANCES, workplane, 0., entityA, entityB, entityC, entityD);
    }
    Platform::FatalError("Invalid arguments for equal point to line constraint");
}

Slvs_Constraint Slvs_Ratio(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsLine2D(entityA) && Slvs_IsLine2D(entityB) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_LENGTH_RATIO, workplane, value, SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for ratio constraint");
}

Slvs_Constraint Slvs_Symmetric(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity entityC = SLVS_E_NONE, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsPoint3D(entityA) && Slvs_IsPoint3D(entityB) && Slvs_IsWorkplane(entityC) && Slvs_IsFreeIn3D(workplane)) {
        return Slvs_AddConstraint(grouph, SLVS_C_SYMMETRIC, workplane, 0., entityA, entityB, entityC);
    } else if(Slvs_IsPoint2D(entityA) && Slvs_IsPoint2D(entityB) && Slvs_IsWorkplane(entityC) && Slvs_IsFreeIn3D(workplane)) {
        return Slvs_AddConstraint(grouph, SLVS_C_SYMMETRIC, entityC, 0., entityA, entityB, entityC);
    } else if(Slvs_IsPoint2D(entityA) && Slvs_IsPoint2D(entityB) && Slvs_IsLine(entityC)) {
        if(Slvs_IsFreeIn3D(workplane)) {
            Platform::FatalError("3d workplane given for a 2d constraint");
        }
        return Slvs_AddConstraint(grouph, SLVS_C_SYMMETRIC_LINE, workplane, 0., entityA, entityB, entityC);
    }
    Platform::FatalError("Invalid arguments for symmetric constraint");
}

Slvs_Constraint Slvs_SymmetricH(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity workplane) {
    if(Slvs_IsFreeIn3D(workplane)) {
        Platform::FatalError("3d workplane given for a 2d constraint");
    } else if(Slvs_IsPoint2D(ptA) && Slvs_IsPoint2D(ptB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_SYMMETRIC_HORIZ, workplane, 0., ptA, ptB);
    }
    Platform::FatalError("Invalid arguments for symmetric horizontal constraint");
}

Slvs_Constraint Slvs_SymmetricV(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity workplane) {
    if(Slvs_IsFreeIn3D(workplane)) {
        Platform::FatalError("3d workplane given for a 2d constraint");
    } else if(Slvs_IsPoint2D(ptA) && Slvs_IsPoint2D(ptB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_SYMMETRIC_VERT, workplane, 0., ptA, ptB);
    }
    Platform::FatalError("Invalid arguments for symmetric vertical constraint");
}

Slvs_Constraint Slvs_Midpoint(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsPoint(ptA) && Slvs_IsLine(ptB) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_AT_MIDPOINT, workplane, 0., ptA, SLVS_E_NONE, ptB);
    }
    Platform::FatalError("Invalid arguments for midpoint constraint");
}

Slvs_Constraint Slvs_Horizontal(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity workplane, Slvs_Entity entityB = SLVS_E_NONE) {
    if(Slvs_IsFreeIn3D(workplane)) {
        Platform::FatalError("Horizontal constraint is not supported in 3D");
    } else if(Slvs_IsLine2D(entityA)) {
        return Slvs_AddConstraint(grouph, SLVS_C_HORIZONTAL, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA);
    } else if(Slvs_IsPoint2D(entityA) && Slvs_IsPoint2D(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_HORIZONTAL, workplane, 0., entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for horizontal constraint");
}

Slvs_Constraint Slvs_Vertical(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity workplane, Slvs_Entity entityB = SLVS_E_NONE) {
    if(Slvs_IsFreeIn3D(workplane)) {
        Platform::FatalError("Vertical constraint is not supported in 3D");
    } else if(Slvs_IsLine2D(entityA)) {
        return Slvs_AddConstraint(grouph, SLVS_C_VERTICAL, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA);
    } else if(Slvs_IsPoint2D(entityA) && Slvs_IsPoint2D(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_VERTICAL, workplane, 0., entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for horizontal constraint");
}

Slvs_Constraint Slvs_Diameter(uint32_t grouph, Slvs_Entity entityA, double value) {
    if(Slvs_IsArc(entityA) || Slvs_IsCircle(entityA)) {
        return Slvs_AddConstraint(grouph, SLVS_C_DIAMETER, SLVS_E_FREE_IN_3D, value, SLVS_E_NONE, SLVS_E_NONE, entityA);
    }
    Platform::FatalError("Invalid arguments for diameter constraint");
}

Slvs_Constraint Slvs_SameOrientation(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB) {
    if(Slvs_IsNormal3D(entityA) && Slvs_IsNormal3D(entityB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_SAME_ORIENTATION, SLVS_E_FREE_IN_3D, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for same orientation constraint");
}

Slvs_Constraint Slvs_Angle(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value, Slvs_Entity workplane = SLVS_E_FREE_IN_3D, int inverse = 0) {
    if(Slvs_IsLine2D(entityA) && Slvs_IsLine2D(entityB) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_ANGLE, workplane, value, SLVS_E_NONE, SLVS_E_NONE, entityA, entityB, SLVS_E_NONE, SLVS_E_NONE, inverse);
    }
    Platform::FatalError("Invalid arguments for angle constraint");
}

Slvs_Constraint Slvs_Perpendicular(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity workplane = SLVS_E_FREE_IN_3D, int inverse = 0) {
    if(Slvs_IsLine2D(entityA) && Slvs_IsLine2D(entityB) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_PERPENDICULAR, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB, SLVS_E_NONE, SLVS_E_NONE, inverse);
    }
    Platform::FatalError("Invalid arguments for perpendicular constraint");
}

Slvs_Constraint Slvs_Parallel(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsLine2D(entityA) && Slvs_IsLine2D(entityB) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_PARALLEL, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for parallel constraint");
}

Slvs_Constraint Slvs_Tangent(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(entityA.type == SLVS_E_CIRCLE && Slvs_IsLine2D(entityB)) { // Slvs_IsCircle includes arcs
        return Slvs_AddConstraint(grouph, SLVS_C_CIRCLE_LINE_TANGENT, workplane, 0., SLVS_E_NONE,
                                  SLVS_E_NONE, entityA, entityB, SLVS_E_NONE, SLVS_E_NONE);
    } else if(Slvs_IsArc(entityA) && Slvs_IsLine2D(entityB)) {
        if(Slvs_IsFreeIn3D(workplane)) {
            Platform::FatalError("3d workplane given for a 2d constraint");
        }
        Vector a1 = SK.entity.FindById(hEntity { entityA.point[1] })->PointGetNum(),
               a2 = SK.entity.FindById(hEntity { entityA.point[2] })->PointGetNum();
        Vector l0 = SK.entity.FindById(hEntity { entityB.point[0] })->PointGetNum(),
               l1 = SK.entity.FindById(hEntity { entityB.point[1] })->PointGetNum();
        int other;
        if(l0.Equals(a1) || l1.Equals(a1)) {
            other = 0;
        } else if(l0.Equals(a2) || l1.Equals(a2)) {
            other = 1;
        } else {
            Platform::FatalError("The tangent arc and line segment must share an "
                                        "endpoint. Constrain them with Constrain -> "
                                        "On Point before constraining tangent.");
        }
        return Slvs_AddConstraint(grouph, SLVS_C_ARC_LINE_TANGENT, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB, SLVS_E_NONE, SLVS_E_NONE, other);
    } else if(Slvs_IsCubic(entityA) && Slvs_IsLine2D(entityB) && Slvs_IsFreeIn3D(workplane)) {
        EntityBase* skEntityA = SK.entity.FindById(hEntity { entityA.h });
        Vector as = skEntityA->CubicGetStartNum(), af = skEntityA->CubicGetFinishNum();
        Vector l0 = SK.entity.FindById(hEntity { entityB.point[0] })->PointGetNum(),
               l1 = SK.entity.FindById(hEntity { entityB.point[1] })->PointGetNum();
        int other;
        if(l0.Equals(as) || l1.Equals(as)) {
            other = 0;
        } else if(l0.Equals(af) || l1.Equals(af)) {
            other = 1;
        } else {
            Platform::FatalError("The tangent cubic and line segment must share an "
                                        "endpoint. Constrain them with Constrain -> "
                                        "On Point before constraining tangent.");
        }
        return Slvs_AddConstraint(grouph, SLVS_C_CUBIC_LINE_TANGENT, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB, SLVS_E_NONE, SLVS_E_NONE, other);
    } else if((Slvs_IsArc(entityA) || Slvs_IsCubic(entityA)) && (Slvs_IsArc(entityB) || Slvs_IsCubic(entityB))) {
        if(Slvs_IsFreeIn3D(workplane)) {
            Platform::FatalError("3d workplane given for a 2d constraint");
        }
        EntityBase* skEntityA = SK.entity.FindById(hEntity { entityA.h });
        EntityBase* skEntityB = SK.entity.FindById(hEntity { entityB.h });
        Vector as = skEntityA->EndpointStart(), af = skEntityA->EndpointFinish(),
               bs = skEntityB->EndpointStart(), bf = skEntityB->EndpointFinish();
        int other;
        int other2;
        if(as.Equals(bs)) {
            other  = 0;
            other2 = 0;
        } else if(as.Equals(bf)) {
            other  = 0;
            other2 = 1;
        } else if(af.Equals(bs)) {
            other  = 1;
            other2 = 0;
        } else if(af.Equals(bf)) {
            other  = 1;
            other2 = 1;
        } else {
            Platform::FatalError("The curves must share an endpoint. Constrain them "
                                        "with Constrain -> On Point before constraining "
                                        "tangent.");
        }
        return Slvs_AddConstraint(grouph, SLVS_C_CURVE_CURVE_TANGENT, workplane, 0., SLVS_E_NONE, SLVS_E_NONE, entityA, entityB, SLVS_E_NONE, SLVS_E_NONE, other, other2);
    }
    Platform::FatalError("Invalid arguments for tangent constraint");
}

Slvs_Constraint Slvs_DistanceProj(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, double value) {
    if(Slvs_IsPoint(ptA) && Slvs_IsPoint(ptB)) {
        return Slvs_AddConstraint(grouph, SLVS_C_PROJ_PT_DISTANCE, SLVS_E_FREE_IN_3D, value, ptA, ptB);
    }
    Platform::FatalError("Invalid arguments for projected distance constraint");
}

Slvs_Constraint Slvs_LengthDiff(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsLine(entityA) && Slvs_IsLine(entityB) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_LENGTH_DIFFERENCE, workplane, value, SLVS_E_NONE, SLVS_E_NONE, entityA, entityB);
    }
    Platform::FatalError("Invalid arguments for length difference constraint");
}

Slvs_Constraint Slvs_Dragged(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity workplane = SLVS_E_FREE_IN_3D) {
    if(Slvs_IsPoint(ptA) && (Slvs_IsWorkplane(workplane) || Slvs_IsFreeIn3D(workplane))) {
        return Slvs_AddConstraint(grouph, SLVS_C_WHERE_DRAGGED, workplane, 0., ptA);
    }
    Platform::FatalError("Invalid arguments for dragged constraint");
}

void Slvs_QuaternionU(double qw, double qx, double qy, double qz,
                         double *x, double *y, double *z)
{
    Quaternion q = Quaternion::From(qw, qx, qy, qz);
    Vector v = q.RotationU();
    *x = v.x;
    *y = v.y;
    *z = v.z;
}

void Slvs_QuaternionV(double qw, double qx, double qy, double qz,
                         double *x, double *y, double *z)
{
    Quaternion q = Quaternion::From(qw, qx, qy, qz);
    Vector v = q.RotationV();
    *x = v.x;
    *y = v.y;
    *z = v.z;
}

void Slvs_QuaternionN(double qw, double qx, double qy, double qz,
                         double *x, double *y, double *z)
{
    Quaternion q = Quaternion::From(qw, qx, qy, qz);
    Vector v = q.RotationN();
    *x = v.x;
    *y = v.y;
    *z = v.z;
}

void Slvs_MakeQuaternion(double ux, double uy, double uz,
                         double vx, double vy, double vz,
                         double *qw, double *qx, double *qy, double *qz)
{
    Vector u = {ux, uy, uz},
           v = {vx, vy, vz};
    Quaternion q = Quaternion::From(u, v);
    *qw = q.w;
    *qx = q.vx;
    *qy = q.vy;
    *qz = q.vz;
}

void Slvs_ClearSketch()
{
    dragged.clear();
    paramWeight.clear();
    SYS.Clear();
    SK.param.Clear();
    SK.entity.Clear();
    SK.constraint.Clear();
}

void Slvs_MarkDragged(Slvs_Entity ptA) {
    if(Slvs_IsPoint(ptA)) {
        const size_t params = Slvs_IsPoint3D(ptA) ? 3 : 2;
        for(size_t i = 0; i < params; ++i) {
            hParam p = hParam { ptA.param[i] };
            dragged.insert(p);
        }
    } else {
        SolveSpace::Platform::FatalError("Invalid entity for marking dragged");
    }
}

// [HobbyCAD 0009] Give a point's parameters a drag STIFFNESS for the next solve.
// weight > 1 makes the point resist the solve that many times harder (stays near
// its current position); weight < 1 lets it move more freely; weight == 1 is a
// plain point. The tunable soft fix, vs the binary dragged/not. Cleared by
// Slvs_ClearSketch, like the dragged set.
void Slvs_MarkWeight(Slvs_Entity ptA, double weight) {
    if(Slvs_IsPoint(ptA)) {
        const size_t params = Slvs_IsPoint3D(ptA) ? 3 : 2;
        for(size_t i = 0; i < params; ++i) {
            paramWeight[ptA.param[i]] = weight;
        }
    } else {
        SolveSpace::Platform::FatalError("Invalid entity for marking weight");
    }
}

Slvs_SolveResult Slvs_SolveSketch(uint32_t shg, Slvs_hConstraint **bad = nullptr)
{
    SYS.Clear();

    Group g = {};
    g.h.v = shg;

    // add params from entities on sketch
    for(EntityBase &ent : SK.entity) {
        EntityBase *e = &ent;
        // skip entities from other groups
        if (e->group.v != shg) {
            continue;
        }
        for (hParam &parh : e->param) {
            if (parh.v != 0) {
                // get params for this entity and add it to the system
                Param *p = SK.GetParam(parh);
                p->known = false;
                SYS.param.Add(p);
            }
        }
    }

    // add params from constraints
    for(ConstraintBase &con : SK.constraint) {
        ConstraintBase *c = &con;
        if(c->group.v != shg)
            continue;
        // If we're solving a sketch twice without calling `Slvs_ClearSketch()` in between,
        // we already have a constraint param in the sketch, and regeneration would simply
        // create another one and orphan the existing one. While this doesn't create any
        // correctness issues, it does waste memory, so identify this case and regenerate
        // only if we actually need to.
        if(c->valP.v) {
            SYS.param.Add(SK.GetParam(c->valP));
            continue;
        }
        // If `valP` is 0, this is either a constraint which doesn't have a param, or one
        // which we haven't seen before, so try to regenerate.
        // This generates at most a single additional param
        c->Generate(&SK.param);
        if(c->valP.v) {
            if(Slvs_CanInitiallySatisfy(*c)) {
                c->ModifyToSatisfy(&SK);
            }
            SYS.param.Add(SK.GetParam(c->valP));
        }
    }

    // mark dragged params
    for(hParam p : dragged) {
        SYS.dragged.insert(p);
    }
    // [HobbyCAD 0009] copy explicit per-param drag weights into the system
    for(std::map<uint32_t, double>::const_iterator it = paramWeight.begin();
        it != paramWeight.end(); ++it) {
        SYS.paramWeight[it->first] = it->second;
    }

    // for(hParam &par : SYS.dragged) {
    //     std::cout << "DraggedParam( h:" << par.v << " )\n";
    // }

    // for(Param &par : SYS.param) {
    //     std::cout << "SysParam( " << par.ToString() << " )\n";
    // }

    // for(EntityBase &ent : SK.entity) {
    //     std::cout << "SketchEntityBase( " << ent.ToString() << " )\n";
    // }

    // for(ConstraintBase &con : SK.constraint) {
    //     std::cout << "SketchConstraintBase( " << con.ToString() << " )\n";
    // }

    List<hConstraint> badList;
    bool andFindBad = bad != nullptr;

    int dof = 0;
    SolveResult status = SYS.Solve(&SK, &g, &dof, &badList, andFindBad, false, false);
    Slvs_SolveResult sr = {};
    sr.dof = dof;
    sr.nbad = badList.n;
    if(bad) {
        if(sr.nbad <= 0) {
            *bad = nullptr;
        } else {
            *bad = static_cast<Slvs_hConstraint *>(malloc(sizeof(Slvs_hConstraint) * sr.nbad));
            for(int i = 0; i < sr.nbad; ++i) {
                (*bad)[i] = badList[i].v;
            }
        }
    }
    sr.result = 0;
    switch(status) {
        case SolveResult::OKAY: {
            sr.result = SLVS_RESULT_OKAY;
            return sr;
        }
        case SolveResult::DIDNT_CONVERGE: {
            sr.result = SLVS_RESULT_DIDNT_CONVERGE;
            return sr;
        }
        case SolveResult::REDUNDANT_DIDNT_CONVERGE: {
            sr.result = SLVS_RESULT_INCONSISTENT;
            return sr;
        }
        case SolveResult::REDUNDANT_OKAY: {
            sr.result = SLVS_RESULT_REDUNDANT_OKAY;
            return sr;
        }
        case SolveResult::TOO_MANY_UNKNOWNS: {
            sr.result = SLVS_RESULT_TOO_MANY_UNKNOWNS;
            return sr;
        }
        case SolveResult::UNKNOWN_NAME: {
            // Only dimensions typed in the GUI have expressions with names
            sr.result = SLVS_RESULT_DIDNT_CONVERGE;
            return sr;
        }
    }
    return sr;
}

double Slvs_GetParamValue(uint32_t ph)
{
    Param* p = SK.param.FindById(hParam { ph });
    return p->val;
}

void Slvs_SetParamValue(uint32_t ph, double value)
{
    Param* p = SK.param.FindById(hParam { ph });
    p->val = value;
}

// [HobbyCAD 0018] Validate a constraint's operand entity types before it
// reaches equation generation. The array solve path (Slvs_Solve) -- unlike the
// incremental Slvs_Constrain* helpers -- never type-checked its operands, so a
// caller that put a NON-POINT handle in a point slot (ptA/ptB), or referenced a
// handle that names no entity, drove EntityBase::PointGetExprs() to ssassert
// and aborted the ENTIRE solve ("Unexpected entity type"). ptA/ptB always hold
// points in SolveSpace's model, so a non-point there is a caller error, not a
// valid configuration. Returns false for such a constraint so the caller can
// reject it (report it as failed) instead of crashing the whole system.
static bool Slvs_ConstraintOperandsValid(const ConstraintBase &c) {
    auto entExists = [](hEntity h) -> bool {
        return h.v == 0 || SK.entity.FindByIdNoOops(h) != nullptr;
    };
    auto isPointSlot = [](hEntity h) -> bool {
        if(h.v == 0) return true;                 // an unused slot is fine
        EntityBase *e = SK.entity.FindByIdNoOops(h);
        return e != nullptr && e->IsPoint();
    };
    if(!isPointSlot(c.ptA) || !isPointSlot(c.ptB)) return false;
    if(!entExists(c.entityA) || !entExists(c.entityB) ||
       !entExists(c.entityC) || !entExists(c.entityD)) return false;
    return true;
}

void Slvs_Solve(Slvs_System *ssys, uint32_t shg)
{
    // Hoisted above the guard so the recovery path can release it.
    List<hConstraint> bad = {};
    g_inGuardedCall = true;
    try {
    SYS.Clear();
    SK.param.Clear();
    SK.entity.Clear();
    SK.constraint.Clear();
    int i;
    for(i = 0; i < ssys->params; i++) {
        Slvs_Param *sp = &(ssys->param[i]);
        Param p = {};

        p.h.v = sp->h;
        p.val = sp->val;
        SK.param.Add(&p);
        if(sp->group == shg) {
            SYS.param.Add(&p);
        }
    }

    for(i = 0; i < ssys->entities; i++) {
        Slvs_Entity *se = &(ssys->entity[i]);
        EntityBase e = {};
        e.type = Slvs_CTypeToEntityBaseType(se->type);
        e.h.v           = se->h;
        e.group.v       = se->group;
        e.workplane.v   = se->wrkpl;
        e.point[0].v    = se->point[0];
        e.point[1].v    = se->point[1];
        e.point[2].v    = se->point[2];
        e.point[3].v    = se->point[3];
        e.normal.v      = se->normal;
        e.distance.v    = se->distance;
        e.param[0].v    = se->param[0];
        e.param[1].v    = se->param[1];
        e.param[2].v    = se->param[2];
        e.param[3].v    = se->param[3];

        e.sketch = &SK;
        SK.entity.Add(&e);
    }
    ParamList params = {};
    // [HobbyCAD 0018] constraints rejected by operand validation, folded into
    // the reported bad list after the solve.
    List<hConstraint> rejected = {};
    for(i = 0; i < ssys->constraints; i++) {
        Slvs_Constraint *sc = &(ssys->constraint[i]);
        ConstraintBase c = {};
        c.type = Slvs_CTypeToConstraintBaseType(sc->type);
        c.h.v           = sc->h;
        c.group.v       = sc->group;
        c.workplane.v   = sc->wrkpl;
        c.valA          = sc->valA;
        c.ptA.v         = sc->ptA;
        c.ptB.v         = sc->ptB;
        c.entityA.v     = sc->entityA;
        c.entityB.v     = sc->entityB;
        c.entityC.v     = sc->entityC;
        c.entityD.v     = sc->entityD;
        c.other         = (sc->other) ? true : false;
        c.other2        = (sc->other2) ? true : false;

        // [HobbyCAD 0018] reject a type-invalid constraint instead of letting
        // it abort the solve in PointGetExprs.
        if(!Slvs_ConstraintOperandsValid(c)) {
            rejected.Add(&c.h);
            continue;
        }

        c.Generate(&params);
        if(!params.IsEmpty()) {
            for(Param &p : params) {
                p.h = SK.param.AddAndAssignId(&p);
                c.valP = p.h;
            }
            params.Clear();

            // ModifyToSatisfy writes the sketch copy; the solver works on its
            // own copy, so add that one afterwards (upstream #1775).
            if(Slvs_CanInitiallySatisfy(c)) {
                c.ModifyToSatisfy(&SK);
            }
            SYS.param.Add(SK.GetParam(c.valP));
        }

        SK.constraint.Add(&c);
    }

    for(i = 0; i < ssys->ndragged; i++) {
        if(ssys->dragged[i]) {
            hParam hp = { ssys->dragged[i] };
            SYS.dragged.insert(hp);
        }
    }
    // [HobbyCAD 0009] per-parameter drag stiffness from the struct arrays
    if(ssys->weightParam && ssys->weightVal) {
        for(i = 0; i < ssys->nweight; i++) {
            SYS.paramWeight[ssys->weightParam[i]] = ssys->weightVal[i];
        }
    }

    Group g = {};
    g.h.v = shg;


    // Now we're finally ready to solve!
    bool andFindBad = ssys->calculateFaileds ? true : false;
    // [HobbyCAD] find free params only when the caller wants them (opt-in).
    bool andFindFree = (ssys->freeParams != NULL);
    SolveResult how = SYS.Solve(&SK, &g, &(ssys->dof), &bad, andFindBad, andFindFree);

    // [HobbyCAD 0018] surface constraints dropped by operand validation as
    // failed, so the caller learns which ones were rejected.
    for(int rj = 0; rj < rejected.n; rj++) bad.Add(&rejected[rj]);
    rejected.Clear();

    switch(how) {
        case SolveResult::OKAY:
            ssys->result = SLVS_RESULT_OKAY;
            break;

        case SolveResult::DIDNT_CONVERGE:
            ssys->result = SLVS_RESULT_DIDNT_CONVERGE;
            break;

        case SolveResult::REDUNDANT_DIDNT_CONVERGE:
            ssys->result = SLVS_RESULT_INCONSISTENT;
            break;

        case SolveResult::REDUNDANT_OKAY:
            ssys->result = SLVS_RESULT_REDUNDANT_OKAY;
            break;

        case SolveResult::TOO_MANY_UNKNOWNS:
            ssys->result = SLVS_RESULT_TOO_MANY_UNKNOWNS;
            break;

        case SolveResult::UNKNOWN_NAME:
            // Only dimensions typed in the GUI have expressions with names
            ssys->result = SLVS_RESULT_DIDNT_CONVERGE;
            break;
    }

    // Write the new parameter values back to our caller.
    for(i = 0; i < ssys->params; i++) {
        Slvs_Param *sp = &(ssys->param[i]);
        hParam hp = { sp->h };
        sp->val = SK.GetParam(hp)->val;
    }

    // [HobbyCAD] Report which of the caller's parameters remain free. The
    // solver set Param::free on each param during Solve() (MarkParamsFree,
    // gated by andFindFree above); surface the free handles to the caller.
    if(ssys->freeParams) {
        int nf = 0;
        for(i = 0; i < ssys->params; i++) {
            hParam hp = { ssys->param[i].h };
            if(SK.GetParam(hp)->free) {
                ssys->freeParams[nf++] = ssys->param[i].h;
            }
        }
        ssys->nfreeParams = nf;
    }

    if(ssys->failed) {
        // Copy over any the list of problematic constraints.
        for(i = 0; i < ssys->faileds && i < bad.n; i++) {
            ssys->failed[i] = bad[i].v;
        }
        ssys->faileds = bad.n;
    }

    bad.Clear();
    SYS.Clear();
    SK.param.Clear();
    SK.entity.Clear();
    SK.constraint.Clear();

    Platform::FreeAllTemporary();

    } catch(const SlvsRecoverableError &) {
        // The same teardown the normal path performs, so the next call
        // starts from a clean sketch rather than inheriting half-built
        // state. SK is a file-scope global; skipping this would corrupt
        // the following solve, not merely leak.
        bad.Clear();
        SYS.Clear();
        SK.param.Clear();
        SK.entity.Clear();
        SK.constraint.Clear();
        Platform::FreeAllTemporary();

        ssys->result  = SLVS_RESULT_INTERNAL_ERROR;
        ssys->dof     = -1;
        ssys->faileds = 0;
    }
    g_inGuardedCall = false;
}

} /* extern "C" */
