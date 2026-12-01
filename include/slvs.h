/*-----------------------------------------------------------------------------
 * Data structures and prototypes for slvs.lib, a geometric constraint solver.
 *
 * See the comments in this file, the accompanying sample code that uses
 * this library, and the accompanying documentation (DOC.txt).
 *
 * Copyright 2009-2013 Jonathan Westhues.
 *---------------------------------------------------------------------------*/

#ifndef __SLVS_H
#define __SLVS_H

/* ------------------------------------------------------------------
 * HobbyCAD patch-series identification.
 *
 * Upstream SolveSpace release this is based on, plus the revision of the
 * local patch series applied on top.  A library reporting "3.3hc" carries
 * the fatal-error handoff (0002) and the unwind-and-report behavior (0003);
 * a stock "3.3" carries neither and will abort() the host process on a
 * kernel assertion.
 *
 * Test the FEATURE macros, not this string, when deciding what the library
 * can do.
 * ------------------------------------------------------------------ */
#define SLVS_UPSTREAM_VERSION_STRING  "3.3"
#define SLVS_HOBBYCAD_PATCHLEVEL      1
#define SLVS_VERSION_STRING           "3.3hc"

/* True for any HobbyCAD-patched libslvs.  Lets a consumer branch on
 * "is this our build at all" without parsing the version string. */
#define SLVS_IS_HOBBYCAD_BUILD        1
/* [HobbyCAD] Layout of the public structs and the values of the public
 * constants this header describes. Raised whenever a program built against
 * this header could misread a library built from another: a struct changing
 * size or field order, or a constant changing value. The library is
 * libslvshc (SONAME libslvshc.so.2), apart from stock libslvs, whose
 * Slvs_System layout differs. Slvs_CheckAbi() compares the two at run time.
 * 2: the fork-only types moved to SLVS_HOBBYCAD_TYPE_BASE, and
 *    SLVS_C_CIRCLE_LINE_TANGENT took upstream's 100038 (was 100048). */
#define SLVS_ABI_VERSION              2
#define SLVS_HAS_ABI_CHECK            1
/* [HobbyCAD] Slvs_System exposes the free (under-constrained) parameters. */
#define SLVS_HAS_FREE_PARAMS 1
/* [HobbyCAD 0009] Slvs_MarkWeight per-param drag stiffness is available. */
#define SLVS_HAS_DRAG_WEIGHTS 1
/* [HobbyCAD G2] SLVS_C_CURVATURE_CONTINUOUS: equal curvature at two cubic ends. */
#define SLVS_HAS_CURVATURE 1
/* [HobbyCAD] SLVS_C_PT_ON_CUBIC: constrain a point onto a cubic Bezier. */
#define SLVS_HAS_PT_ON_CUBIC 1
/* [HobbyCAD] CURVATURE_CONTINUOUS also accepts an arc on either side. */
#define SLVS_HAS_CURVATURE_ARC 1
/* [HobbyCAD] SLVS_C_CURVATURE: dimension signed curvature at a cubic end. */
#define SLVS_HAS_CURVATURE_DIM 1
/* [HobbyCAD] SLVS_C_CURVATURE's valA, and a cubic's side of
 * SLVS_C_CURVATURE_CONTINUOUS, are the true curvature (1/radius). Before
 * this, both used 1.5 times the true curvature of a cubic: a valA of 1/R
 * gave a radius of 1.5 R, and a cubic held curvature-continuous with an arc
 * ended at 2/3 of the arc's curvature. */
#define SLVS_HAS_TRUE_CURVATURE 1
/* [HobbyCAD] The solver's numerical decisions no longer depend on the
 * sketch's size: convergence and the unsatisfied-constraint report measure
 * each residual against its own gradient, the rank test equilibrates rows
 * and columns, constant folding keeps small factors, and the curvature-
 * continuous equation is a curvature difference rather than a fifth power
 * of length. Before this, G2 failed (or converged to an S-bend) from about
 * 100 mm, and mm^2 and 1/mm constraints failed or lied at 10-100 m. */
#define SLVS_HAS_SCALE_INVARIANT_SOLVE 1
/* [HobbyCAD] SLVS_E_RATIONAL_CUBIC + SLVS_C_PT_ON_RATIONAL_CUBIC (weighted). */
#define SLVS_HAS_RATIONAL_CUBIC 1
/* [HobbyCAD] SLVS_C_TANGENT_ANGLE: directed 0-360 tangent-angle dimension. */
#define SLVS_HAS_TANGENT_ANGLE 1
/* [HobbyCAD] The array Slvs_Solve() validates constraint operand entity
 * types and rejects a bad constraint (reported via failed[]) instead of
 * aborting the whole solve in PointGetExprs. */
#define SLVS_HAS_OPERAND_VALIDATION 1
/* [HobbyCAD 0017] SLVS_C_CURVATURE_RATIONAL: dimension signed curvature at a
 * RATIONAL cubic end, honoring the segment's weights. */
#define SLVS_HAS_CURVATURE_RATIONAL 1
/* [HobbyCAD 0016] SLVS_C_TANGENT_ANGLE_RATIONAL: directed tangent-angle at a
 * RATIONAL cubic end (computed from the weighted forward tangent). */
#define SLVS_HAS_TANGENT_ANGLE_RATIONAL 1
/* [HobbyCAD 0019] SLVS_C_ARC_MIDPOINT: constrain a point to an arc's midpoint
 * (the perimeter point at the angular mid of the arc). */
#define SLVS_HAS_ARC_MIDPOINT 1
/* [HobbyCAD 0028] SLVS_E_ELLIPSE: an ellipse as its center and the two points
 * at the ends of its +major and +minor semi-axes. The entity keeps the two
 * axes perpendicular itself (as an arc keeps its two radii equal), so the
 * six point parameters carry 5 degrees of freedom. With it come
 * SLVS_C_PT_ON_ELLIPSE and SLVS_C_ELLIPSE_LINE_TANGENT, both exact. */
#define SLVS_HAS_ELLIPSE 1

#if defined(WIN32) && !defined(STATIC_LIB)
#   ifdef EXPORT_DLL
#       define DLL __declspec( dllexport )
#   else
#       define DLL __declspec( dllimport )
#   endif
#else
#   define DLL
#endif

#ifdef __cplusplus
extern "C" {
#endif

#ifdef _MSC_VER
typedef unsigned __int32 uint32_t;
#else
#include <stdint.h>
#endif
#include <stdbool.h>
#include <string.h>

typedef uint32_t Slvs_hParam;
typedef uint32_t Slvs_hEntity;
typedef uint32_t Slvs_hConstraint;
typedef uint32_t Slvs_hGroup;

/* To obtain the 3d (not projected into a workplane) of a constraint or
 * an entity, specify this instead of the workplane. */
#define SLVS_FREE_IN_3D         0

typedef struct {
    Slvs_hParam     h;
    Slvs_hGroup     group;
    double          val;
} Slvs_Param;


#define SLVS_E_POINT_IN_3D          50000
#define SLVS_E_POINT_IN_2D          50001

#define SLVS_E_NORMAL_IN_3D         60000
#define SLVS_E_NORMAL_IN_2D         60001

#define SLVS_E_DISTANCE             70000

/* The special point, normal, and distance types used for parametric step
 * and repeat, extrude, and assembly are currently not exposed. Please
 * contact us if you are interested in using these. */

#define SLVS_E_WORKPLANE            80000
#define SLVS_E_LINE_SEGMENT         80001
#define SLVS_E_CUBIC                80002
#define SLVS_E_CIRCLE               80003
#define SLVS_E_ARC_OF_CIRCLE        80004

typedef struct {
    Slvs_hEntity    h;
    Slvs_hGroup     group;

    int             type;

    Slvs_hEntity    wrkpl;
    Slvs_hEntity    point[4];
    Slvs_hEntity    normal;
    Slvs_hEntity    distance;

    Slvs_hParam     param[4];
} Slvs_Entity;

#define SLVS_C_POINTS_COINCIDENT        100000
#define SLVS_C_PT_PT_DISTANCE           100001
#define SLVS_C_PT_PLANE_DISTANCE        100002
#define SLVS_C_PT_LINE_DISTANCE         100003
#define SLVS_C_PT_FACE_DISTANCE         100004
#define SLVS_C_PT_IN_PLANE              100005
#define SLVS_C_PT_ON_LINE               100006
#define SLVS_C_PT_ON_FACE               100007
#define SLVS_C_EQUAL_LENGTH_LINES       100008
#define SLVS_C_LENGTH_RATIO             100009
#define SLVS_C_EQ_LEN_PT_LINE_D         100010
#define SLVS_C_EQ_PT_LN_DISTANCES       100011
#define SLVS_C_EQUAL_ANGLE              100012
#define SLVS_C_EQUAL_LINE_ARC_LEN       100013
#define SLVS_C_SYMMETRIC                100014
#define SLVS_C_SYMMETRIC_HORIZ          100015
#define SLVS_C_SYMMETRIC_VERT           100016
#define SLVS_C_SYMMETRIC_LINE           100017
#define SLVS_C_AT_MIDPOINT              100018
#define SLVS_C_HORIZONTAL               100019
#define SLVS_C_VERTICAL                 100020
#define SLVS_C_DIAMETER                 100021
#define SLVS_C_PT_ON_CIRCLE             100022
#define SLVS_C_SAME_ORIENTATION         100023
#define SLVS_C_ANGLE                    100024
#define SLVS_C_PARALLEL                 100025
#define SLVS_C_PERPENDICULAR            100026
#define SLVS_C_ARC_LINE_TANGENT         100027
#define SLVS_C_CUBIC_LINE_TANGENT       100028
#define SLVS_C_EQUAL_RADIUS             100029
#define SLVS_C_PROJ_PT_DISTANCE         100030
#define SLVS_C_WHERE_DRAGGED            100031
#define SLVS_C_CURVE_CURVE_TANGENT      100032
#define SLVS_C_LENGTH_DIFFERENCE        100033
#define SLVS_C_ARC_ARC_LEN_RATIO        100034
#define SLVS_C_ARC_LINE_LEN_RATIO       100035
#define SLVS_C_ARC_ARC_DIFFERENCE       100036
#define SLVS_C_ARC_LINE_DIFFERENCE      100037
#define SLVS_C_CIRCLE_LINE_TANGENT      100038

typedef struct {
    Slvs_hConstraint    h;
    Slvs_hGroup         group;

    int                 type;

    Slvs_hEntity        wrkpl;

    double              valA;
    Slvs_hEntity        ptA;
    Slvs_hEntity        ptB;
    Slvs_hEntity        entityA;
    Slvs_hEntity        entityB;
    Slvs_hEntity        entityC;
    Slvs_hEntity        entityD;

    int                 other;
    int                 other2;
} Slvs_Constraint;

/* ------------------------------------------------------------------
 * [HobbyCAD] Fork-only entity and constraint types.
 *
 * Upstream numbers its types in sequence and reserves nothing, so a fork
 * value placed at upstream's next free number collides with upstream's next
 * addition: 3.3hc gave SLVS_C_CURVATURE_CONTINUOUS 100038, which upstream
 * then gave to SLVS_C_CIRCLE_LINE_TANGENT. Every fork-only value is therefore
 * SLVS_HOBBYCAD_TYPE_BASE plus a number shaped like upstream's own for its
 * kind, far above anything upstream uses, and upstream's values are never
 * renumbered. When upstream adopts one of these features under its own
 * number, the fork moves that one value down to upstream's and raises
 * SLVS_ABI_VERSION. src/sketch.h holds the internal types to the same rule
 * (HOBBYCAD_TYPE_BASE), and every value stays below 2^31 because .slvs files
 * store those with %d.
 * ------------------------------------------------------------------ */
#define SLVS_HOBBYCAD_TYPE_BASE       1200000000

#define SLVS_E_RATIONAL_CUBIC         (SLVS_HOBBYCAD_TYPE_BASE + 80005)  /* [HobbyCAD] rational cubic Bezier */
#define SLVS_E_TRANSFORM              (SLVS_HOBBYCAD_TYPE_BASE + 80006)  /* [HobbyCAD] live-source transformed point: a copy of a source point plus a solver-adjustable translation; the copy follows the source. Translate-first; rotate/scale to follow. */
#define SLVS_E_TRANSFORM_ROT          (SLVS_HOBBYCAD_TYPE_BASE + 80007)  /* [HobbyCAD] live-source point rotated about Z by a free angle, then translated (planar; arbitrary-axis 3D later). */
#define SLVS_E_TRANSFORM_SCALE        (SLVS_HOBBYCAD_TYPE_BASE + 80008)  /* [HobbyCAD] live-source point scaled about origin by a free factor, then translated. */
#define SLVS_E_TRANSFORM_ROT3D        (SLVS_HOBBYCAD_TYPE_BASE + 80009)  /* [HobbyCAD] live-source point rotated about a fixed arbitrary axis by a free angle, then translated. */
#define SLVS_E_ELLIPSE                (SLVS_HOBBYCAD_TYPE_BASE + 80010)  /* [HobbyCAD] ellipse: center, +major end, +minor end; the entity keeps the axes perpendicular. */

#define SLVS_C_CURVATURE_CONTINUOUS   (SLVS_HOBBYCAD_TYPE_BASE + 100038)  /* [HobbyCAD G2] */
#define SLVS_C_PT_ON_CUBIC            (SLVS_HOBBYCAD_TYPE_BASE + 100039)  /* [HobbyCAD] point on cubic */
#define SLVS_C_CURVATURE              (SLVS_HOBBYCAD_TYPE_BASE + 100040)  /* [HobbyCAD] curvature dimension */
#define SLVS_C_PT_ON_RATIONAL_CUBIC   (SLVS_HOBBYCAD_TYPE_BASE + 100041)  /* [HobbyCAD] point on rational cubic */
#define SLVS_C_TANGENT_ANGLE          (SLVS_HOBBYCAD_TYPE_BASE + 100042)  /* [HobbyCAD] directed tangent-angle dim */
#define SLVS_C_CURVATURE_RATIONAL     (SLVS_HOBBYCAD_TYPE_BASE + 100043)  /* [HobbyCAD] curvature dim, rational cubic */
#define SLVS_C_TANGENT_ANGLE_RATIONAL (SLVS_HOBBYCAD_TYPE_BASE + 100044)  /* [HobbyCAD] tangent-angle dim, rational cubic */
#define SLVS_C_ARC_MIDPOINT           (SLVS_HOBBYCAD_TYPE_BASE + 100045)  /* [HobbyCAD] point at an arc's midpoint */
#define SLVS_C_PT_PT_DISTANCE_MIN     (SLVS_HOBBYCAD_TYPE_BASE + 100046)  /* [HobbyCAD] d >= valA (inequality via slack; from 0xSeren) */
#define SLVS_C_PT_PT_DISTANCE_MAX     (SLVS_HOBBYCAD_TYPE_BASE + 100047)  /* [HobbyCAD] d <= valA (inequality via slack; from 0xSeren) */
#define SLVS_C_PT_ON_ELLIPSE          (SLVS_HOBBYCAD_TYPE_BASE + 100049)  /* [HobbyCAD] point on an ellipse (ptA on entityA) */
#define SLVS_C_ELLIPSE_LINE_TANGENT   (SLVS_HOBBYCAD_TYPE_BASE + 100050)  /* [HobbyCAD] ellipse (entityA) tangent to a line (entityB) */


typedef struct {
    /*** INPUT VARIABLES
     *
     * Here, we specify the parameters and their initial values, the entities,
     * and the constraints. For example, param[] points to the array of
     * parameters, which has length params, so that the last valid element
     * is param[params-1].
     *
     * param[] is actually an in/out variable; if the solver is successful,
     * then the new values (that satisfy the constraints) are written to it. */
    Slvs_Param          *param;
    int                 params;
    Slvs_Entity         *entity;
    int                 entities;
    Slvs_Constraint     *constraint;
    int                 constraints;

    /* If a parameter corresponds to a point (distance, normal, etc.) being
     * dragged, then specify it here. This will cause the solver to favor
     * that parameter, and attempt to change it as little as possible even
     * if that requires it to change other parameters more.
     *
     * Note that the solver is still allowed to change the values of parameters
     * specified this way. If you want to lock a dragged entity in place, use
     * a SLVS_C_WHERE_DRAGGED constraint (though note that it can overconstrain
     * e.g in case the dragged entity has less than two degrees of freedom in
     * a workplane or less than 3 degrees of freedom in free space). */
    Slvs_hParam         *dragged;
    int                 ndragged;


    /* If the solver fails, then it can determine which constraints are
     * causing the problem. But this is a relatively slow process (for
     * a system with n constraints, about n times as long as just solving).
     * If calculateFaileds is true, then the solver will do so, otherwise
     * not. */
    int                 calculateFaileds;

    /*** OUTPUT VARIABLES
     *
     * If the solver fails, then it can report which constraints are causing
     * the problem. The caller should allocate the array failed[], and pass
     * its size in faileds.
     *
     * The solver will set faileds equal to the number of problematic
     * constraints, and write their Slvs_hConstraints into failed[]. To
     * ensure that there is sufficient space for any possible set of
     * failing constraints, faileds should be greater than or equal to
     * constraints. */
    Slvs_hConstraint    *failed;
    int                 faileds;

    /* The solver indicates the number of unconstrained degrees of freedom. */
    int                 dof;

    /* [HobbyCAD] Optional output: the parameters that remain FREE (under-
     * constrained) after the solve -- the geometry the user can still move.
     * Opt-in: leave freeParams NULL to skip the extra work (default). To use
     * it, point freeParams at a caller-allocated buffer of at least `params`
     * entries; the solver writes the free parameter handles there and sets
     * nfreeParams to the count. Requires SLVS_HAS_FREE_PARAMS. */
    Slvs_hParam         *freeParams;
    int                 nfreeParams;

    /* The solver indicates whether the solution succeeded. */
#define SLVS_RESULT_OKAY                0
#define SLVS_RESULT_INCONSISTENT        1
#define SLVS_RESULT_DIDNT_CONVERGE      2
#define SLVS_RESULT_TOO_MANY_UNKNOWNS   3
#define SLVS_RESULT_REDUNDANT_OKAY      4
/* The library hit a condition it could not continue from and the
 * installed handler asked it to return. The system should be
 * discarded and rebuilt before solving again. */
#define SLVS_RESULT_INTERNAL_ERROR      5
    int                 result;

    /* [HobbyCAD 0009] Optional per-parameter drag STIFFNESS, as parallel arrays
     * of length nweight. weightParam[i] is a parameter handle and weightVal[i]
     * its resistance: >1 holds it that many times harder (stays near its current
     * value), <1 moves more freely, ==1 is plain. Leave weightParam NULL to skip.
     * Composes with `dragged` (which behaves like stiffness 20). Appended at the
     * struct end so it does not shift any existing field. Requires
     * SLVS_HAS_DRAG_WEIGHTS. */
    Slvs_hParam         *weightParam;
    double              *weightVal;
    int                 nweight;
} Slvs_System;

typedef struct {
    int                 result;
    int                 dof;
    int                 nbad;
} Slvs_SolveResult;

/* Our base coordinate system has basis vectors
 *     (1, 0, 0)  (0, 1, 0)  (0, 0, 1)
 * A unit quaternion defines a rotation to a new coordinate system with
 * basis vectors
 *         U          V          N
 * which these functions compute from the quaternion. */
DLL void Slvs_QuaternionU(double qw, double qx, double qy, double qz,
                             double *x, double *y, double *z);
DLL void Slvs_QuaternionV(double qw, double qx, double qy, double qz,
                             double *x, double *y, double *z);
DLL void Slvs_QuaternionN(double qw, double qx, double qy, double qz,
                             double *x, double *y, double *z);

/* Similarly, compute a unit quaternion in terms of two basis vectors. */
DLL void Slvs_MakeQuaternion(double ux, double uy, double uz,
                             double vx, double vy, double vz,
                             double *qw, double *qx, double *qy, double *qz);


/*-------------------------------------
 * These are just convenience functions, to save you the trouble of filling
 * out the structures by hand. The code is included in the header file to
 * let the compiler inline them if possible. */

static inline Slvs_Param Slvs_MakeParam(Slvs_hParam h, Slvs_hGroup group, double val)
{
    Slvs_Param r;
    r.h = h;
    r.group = group;
    r.val = val;
    return r;
}
static inline Slvs_Entity Slvs_MakePoint2d(Slvs_hEntity h, Slvs_hGroup group,
                                           Slvs_hEntity wrkpl,
                                           Slvs_hParam u, Slvs_hParam v)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_POINT_IN_2D;
    r.wrkpl = wrkpl;
    r.param[0] = u;
    r.param[1] = v;
    return r;
}
static inline Slvs_Entity Slvs_MakePoint3d(Slvs_hEntity h, Slvs_hGroup group,
                                           Slvs_hParam x, Slvs_hParam y, Slvs_hParam z)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_POINT_IN_3D;
    r.wrkpl = SLVS_FREE_IN_3D;
    r.param[0] = x;
    r.param[1] = y;
    r.param[2] = z;
    return r;
}
static inline Slvs_Entity Slvs_MakeNormal3d(Slvs_hEntity h, Slvs_hGroup group,
                                            Slvs_hParam qw, Slvs_hParam qx,
                                            Slvs_hParam qy, Slvs_hParam qz)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_NORMAL_IN_3D;
    r.wrkpl = SLVS_FREE_IN_3D;
    r.param[0] = qw;
    r.param[1] = qx;
    r.param[2] = qy;
    r.param[3] = qz;
    return r;
}
static inline Slvs_Entity Slvs_MakeNormal2d(Slvs_hEntity h, Slvs_hGroup group,
                                            Slvs_hEntity wrkpl)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_NORMAL_IN_2D;
    r.wrkpl = wrkpl;
    return r;
}
static inline Slvs_Entity Slvs_MakeDistance(Slvs_hEntity h, Slvs_hGroup group,
                                            Slvs_hEntity wrkpl, Slvs_hParam d)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_DISTANCE;
    r.wrkpl = wrkpl;
    r.param[0] = d;
    return r;
}
static inline Slvs_Entity Slvs_MakeLineSegment(Slvs_hEntity h, Slvs_hGroup group,
                                               Slvs_hEntity wrkpl,
                                               Slvs_hEntity ptA, Slvs_hEntity ptB)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_LINE_SEGMENT;
    r.wrkpl = wrkpl;
    r.point[0] = ptA;
    r.point[1] = ptB;
    return r;
}
static inline Slvs_Entity Slvs_MakeCubic(Slvs_hEntity h, Slvs_hGroup group,
                                         Slvs_hEntity wrkpl,
                                         Slvs_hEntity pt0, Slvs_hEntity pt1,
                                         Slvs_hEntity pt2, Slvs_hEntity pt3)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_CUBIC;
    r.wrkpl = wrkpl;
    r.point[0] = pt0;
    r.point[1] = pt1;
    r.point[2] = pt2;
    r.point[3] = pt3;
    return r;
}

/* [HobbyCAD] array-path maker for a rational cubic: 4 control-point handles +
 * 4 weight PARAM handles (the caller adds the weight params to the system). */
static inline Slvs_Entity Slvs_MakeRationalCubic(Slvs_hEntity h, Slvs_hGroup group,
                                         Slvs_hEntity wrkpl,
                                         Slvs_hEntity pt0, Slvs_hEntity pt1,
                                         Slvs_hEntity pt2, Slvs_hEntity pt3,
                                         Slvs_hParam w0, Slvs_hParam w1,
                                         Slvs_hParam w2, Slvs_hParam w3)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_RATIONAL_CUBIC;
    r.wrkpl = wrkpl;
    r.point[0] = pt0; r.point[1] = pt1; r.point[2] = pt2; r.point[3] = pt3;
    r.param[0] = w0;  r.param[1] = w1;  r.param[2] = w2;  r.param[3] = w3;
    return r;
}
static inline Slvs_Entity Slvs_MakeArcOfCircle(Slvs_hEntity h, Slvs_hGroup group,
                                               Slvs_hEntity wrkpl,
                                               Slvs_hEntity normal,
                                               Slvs_hEntity center,
                                               Slvs_hEntity start, Slvs_hEntity end)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_ARC_OF_CIRCLE;
    r.wrkpl = wrkpl;
    r.normal = normal;
    r.point[0] = center;
    r.point[1] = start;
    r.point[2] = end;
    return r;
}
/* [HobbyCAD] array-path maker for an ellipse: the center, the point at the end
   of the +major semi-axis, the point at the end of the +minor semi-axis. All
   three are 2d points on `wrkpl`; the entity is workplane-only, like an arc.
   Six parameters less the entity's own perpendicularity equation: 5 DOF. */
static inline Slvs_Entity Slvs_MakeEllipse(Slvs_hEntity h, Slvs_hGroup group,
                                           Slvs_hEntity wrkpl,
                                           Slvs_hEntity normal,
                                           Slvs_hEntity center,
                                           Slvs_hEntity majorEnd, Slvs_hEntity minorEnd)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_ELLIPSE;
    r.wrkpl = wrkpl;
    r.normal = normal;
    r.point[0] = center;
    r.point[1] = majorEnd;
    r.point[2] = minorEnd;
    return r;
}
static inline Slvs_Entity Slvs_MakeCircle(Slvs_hEntity h, Slvs_hGroup group,
                                          Slvs_hEntity wrkpl,
                                          Slvs_hEntity center,
                                          Slvs_hEntity normal, Slvs_hEntity radius)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_CIRCLE;
    r.wrkpl = wrkpl;
    r.point[0] = center;
    r.normal = normal;
    r.distance = radius;
    return r;
}
static inline Slvs_Entity Slvs_MakeWorkplane(Slvs_hEntity h, Slvs_hGroup group,
                                             Slvs_hEntity origin, Slvs_hEntity normal)
{
    Slvs_Entity r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = SLVS_E_WORKPLANE;
    r.wrkpl = SLVS_FREE_IN_3D;
    r.point[0] = origin;
    r.normal = normal;
    return r;
}

static inline Slvs_Constraint Slvs_MakeConstraint(Slvs_hConstraint h,
                                                  Slvs_hGroup group,
                                                  int type,
                                                  Slvs_hEntity wrkpl,
                                                  double valA,
                                                  Slvs_hEntity ptA,
                                                  Slvs_hEntity ptB,
                                                  Slvs_hEntity entityA,
                                                  Slvs_hEntity entityB)
{
    Slvs_Constraint r;
    memset(&r, 0, sizeof(r));
    r.h = h;
    r.group = group;
    r.type = type;
    r.wrkpl = wrkpl;
    r.valA = valA;
    r.ptA = ptA;
    r.ptB = ptB;
    r.entityA = entityA;
    r.entityB = entityB;
    return r;
}

DLL bool Slvs_IsFreeIn3D(Slvs_Entity e);
DLL bool Slvs_Is3D(Slvs_Entity e);
DLL bool Slvs_IsNone(Slvs_Entity e);
DLL bool Slvs_IsPoint2D(Slvs_Entity e);
DLL bool Slvs_IsPoint3D(Slvs_Entity e);
DLL bool Slvs_IsNormal2D(Slvs_Entity e);
DLL bool Slvs_IsNormal3D(Slvs_Entity e);
DLL bool Slvs_IsLine(Slvs_Entity e);
DLL bool Slvs_IsLine2D(Slvs_Entity e);
DLL bool Slvs_IsLine3D(Slvs_Entity e);
DLL bool Slvs_IsCubic(Slvs_Entity e);
DLL bool Slvs_IsArc(Slvs_Entity e);
DLL bool Slvs_IsWorkplane(Slvs_Entity e);
DLL bool Slvs_IsDistance(Slvs_Entity e);
DLL bool Slvs_IsPoint(Slvs_Entity e);
DLL bool Slvs_IsCircle(Slvs_Entity e);

static const Slvs_Entity SLVS_E_NONE = { 0 };
static const Slvs_Entity SLVS_E_FREE_IN_3D = { 0 };

DLL Slvs_Entity Slvs_AddPoint2D(uint32_t grouph, double u, double v, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddPoint3D(uint32_t grouph, double x, double y, double z);
#define SLVS_HAS_TRANSFORM 1
/* [HobbyCAD] SLVS_E_TRANSFORM: a point that is `src` translated by (dx,dy,dz),
   where the translation is solved. The copy tracks the live source entity. */
DLL Slvs_Entity Slvs_AddTransform(uint32_t grouph, Slvs_Entity src, double dx, double dy, double dz);
#define SLVS_HAS_TRANSFORM_ROT 1
/* [HobbyCAD] SLVS_E_TRANSFORM_ROT: `src` rotated about Z by `angle` (radians,
   solved) then translated by (dx,dy,dz) (also solved). Copy tracks live src. */
DLL Slvs_Entity Slvs_AddTransformRot(uint32_t grouph, Slvs_Entity src, double dx, double dy, double dz, double angle);
#define SLVS_HAS_TRANSFORM_SCALE 1
/* [HobbyCAD] SLVS_E_TRANSFORM_SCALE: `src` scaled about the origin by `scale`
   (solved) then translated by (dx,dy,dz) (solved). Copy tracks live src. */
DLL Slvs_Entity Slvs_AddTransformScale(uint32_t grouph, Slvs_Entity src, double dx, double dy, double dz, double scale);
#define SLVS_HAS_TRANSFORM_ROT3D 1
/* [HobbyCAD] SLVS_E_TRANSFORM_ROT3D: `src` rotated about the fixed axis
   (ax,ay,az) (normalized; held constant) by `angle` (radians, solved) then
   translated by (dx,dy,dz) (solved). Copy tracks live src. */
DLL Slvs_Entity Slvs_AddTransformRot3D(uint32_t grouph, Slvs_Entity src, double dx, double dy, double dz, double ax, double ay, double az, double angle);
DLL Slvs_Entity Slvs_AddNormal2D(uint32_t grouph, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddNormal3D(uint32_t grouph, double qw, double qx, double qy, double qz);
DLL Slvs_Entity Slvs_AddDistance(uint32_t grouph, double value, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddLine2D(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddLine3D(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB);
DLL Slvs_Entity Slvs_AddCubic(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity ptC, Slvs_Entity ptD, Slvs_Entity workplane);
/* [HobbyCAD] rational cubic: 4 control points + 4 weights. */
DLL Slvs_Entity Slvs_AddRationalCubic(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, Slvs_Entity ptC, Slvs_Entity ptD, double w0, double w1, double w2, double w3, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddArc(uint32_t grouph, Slvs_Entity normal, Slvs_Entity center, Slvs_Entity start, Slvs_Entity end, Slvs_Entity workplane);
/* [HobbyCAD] ellipse: center, +major end, +minor end (2d points on the workplane). */
DLL Slvs_Entity Slvs_AddEllipse(uint32_t grouph, Slvs_Entity normal, Slvs_Entity center, Slvs_Entity majorEnd, Slvs_Entity minorEnd, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddCircle(uint32_t grouph, Slvs_Entity normal, Slvs_Entity center, Slvs_Entity radius, Slvs_Entity workplane);
DLL Slvs_Entity Slvs_AddWorkplane(uint32_t grouph, Slvs_Entity origin, Slvs_Entity nm);
DLL Slvs_Entity Slvs_AddBase2D(uint32_t grouph);


DLL Slvs_Constraint Slvs_AddConstraint(uint32_t grouph, int type, Slvs_Entity workplane, double val, Slvs_Entity ptA,
    Slvs_Entity ptB, Slvs_Entity entityA,
    Slvs_Entity entityB, Slvs_Entity entityC,
    Slvs_Entity entityD, int other, int other2);
DLL Slvs_Constraint Slvs_Coincident(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Distance(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Equal(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_EqualAngle(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, Slvs_Entity entityC,
                                    Slvs_Entity entityD,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_EqualPointToLine(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity entityC, Slvs_Entity entityD,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Ratio(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Symmetric(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity entityC  ,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_SymmetricH(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_SymmetricV(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Midpoint(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Horizontal(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity workplane,
                                    Slvs_Entity entityB);
DLL Slvs_Constraint Slvs_Vertical(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity workplane,
                                    Slvs_Entity entityB);
DLL Slvs_Constraint Slvs_Diameter(uint32_t grouph, Slvs_Entity entityA, double value);
DLL Slvs_Constraint Slvs_SameOrientation(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB);
DLL Slvs_Constraint Slvs_Angle(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value,
                                    Slvs_Entity workplane,
                                    int inverse);
DLL Slvs_Constraint Slvs_Perpendicular(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity workplane,
                                    int inverse);
DLL Slvs_Constraint Slvs_Parallel(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Tangent(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_DistanceProj(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity ptB, double value);
DLL Slvs_Constraint Slvs_LengthDiff(uint32_t grouph, Slvs_Entity entityA, Slvs_Entity entityB, double value,
                                    Slvs_Entity workplane);
DLL Slvs_Constraint Slvs_Dragged(uint32_t grouph, Slvs_Entity ptA, Slvs_Entity workplane);

DLL double Slvs_GetParamValue(uint32_t ph);
DLL void Slvs_SetParamValue(uint32_t ph, double value);

DLL void Slvs_Solve(Slvs_System *sys, uint32_t hg);
DLL void Slvs_MarkDragged(Slvs_Entity ptA);
/* [HobbyCAD 0009] Set a point's drag STIFFNESS for the next solve: weight > 1
 * resists the solve that many times harder (stays near its current position),
 * weight < 1 moves more freely, weight == 1 is a plain point. A tunable soft fix
 * beyond the binary dragged/not. Cleared by Slvs_ClearSketch. */
DLL void Slvs_MarkWeight(Slvs_Entity ptA, double weight);
/**
 * Setting `bad` to a non NULL pointer enables finding of bad constraints.
 * If such constraints are found, `bad` is set to a heap allocated array containing
 * the handles of those constraints, while the `nbad` member of the returned
 * `Slvs_SolveResult` struct is set to the number of the bad constraints.
 * NOTE: the user is responsible for freeing the heap allocated memory using `free()`.
 */
DLL Slvs_SolveResult Slvs_SolveSketch(uint32_t hg, Slvs_hConstraint **bad);
DLL void Slvs_ClearSketch();

/* ---- Fatal error handoff -------------------------------------------
 *
 * The library terminates the process when it reaches a condition it cannot
 * continue from. An embedding application can install a handler so that it
 * is consulted at that moment, and can record the diagnostic or save the
 * user's work before anything ends.
 *
 * With no handler installed behavior is unchanged: the message goes to
 * stderr and the process aborts. With one installed the message is handed
 * to the host instead, because where a diagnostic belongs is a decision
 * only the host can make.
 *
 * The handler runs while the library is in an unusable state. Do the
 * minimum, and do not assume anything about library state.
 */
#define SLVS_HAS_FATAL_ERROR_HANDLER 1

typedef enum {
    /* Terminate, exactly as with no handler installed. */
    SLVS_FATAL_ABORT        = 0,
    /* Unwind to the nearest entry point and report to the caller. */
    SLVS_FATAL_RETURN_ERROR = 1
} Slvs_FatalErrorAction;

typedef Slvs_FatalErrorAction (*Slvs_FatalErrorHandler)(
        const char *message, void *context);

/* Install a handler. NULL restores the default.
 * The pointer is global state: install once during startup, before any
 * solving begins, and do not swap it while a solve is running. */
DLL void Slvs_SetFatalErrorHandler(Slvs_FatalErrorHandler handler,
                                   void *context);

/* ---- Version and ABI check -------------------------------------------
 *
 * SLVS_VERSION_STRING is the header's version; the library reports its own,
 * which for a nightly carries the date as well, e.g. "3.3hc.2026.10.15".
 *
 * A program built against this header can be run against a different build
 * of the library, most easily on Windows and macOS, where a DLL or dylib of
 * the same name is not checked for compatibility. Call SLVS_CHECK_ABI() once
 * at startup: it is true when the library's ABI version and struct sizes are
 * the ones this header describes. A false result means every structure
 * passed to the library would be misread, so do not solve.
 */
DLL const char *Slvs_GetVersion(void);
DLL bool Slvs_CheckAbi(int abiVersion, size_t systemSize,
                       size_t entitySize, size_t constraintSize);
#define SLVS_CHECK_ABI() \
    Slvs_CheckAbi(SLVS_ABI_VERSION, sizeof(Slvs_System), \
                  sizeof(Slvs_Entity), sizeof(Slvs_Constraint))

#ifdef __cplusplus
}
#endif

#endif
