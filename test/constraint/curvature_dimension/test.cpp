#include "solvespace.h"

#include "harness.h"

// [HobbyCAD] SLVS_C_CURVATURE (Constraint::Type::CURVATURE) dimensions the
// TRUE signed curvature at a cubic's end. 3.3hc set 1.5 times it: the
// derivatives it used were C'/3 and C''/6. The fixture is upstream's
// request/cubic model reduced to one four-point segment (extraPoints 0); the
// constraint is added here, as a library user would.

static const hGroup  GROUP     = { 2 };
static const hEntity CUBIC     = { 0x00040000 };
static const hEntity WORKPLANE = { 0x80020000 };

// True signed curvature of the cubic at an end, from its solved points:
// (C' x C'').n / |C'|^3 with C' and C'' the Bezier derivatives there.
static double TrueCurvature(bool finish) {
    Vector p[4];
    for(int i = 0; i < 4; i++) {
        p[i] = SK.GetEntity(hEntity{ CUBIC.v + 1 + (uint32_t)i })->PointGetNum();
    }
    Vector d1, d2;
    if(finish) {
        d1 = p[3].Minus(p[2]).ScaledBy(3);
        d2 = p[3].Minus(p[2].ScaledBy(2)).Plus(p[1]).ScaledBy(6);
    } else {
        d1 = p[1].Minus(p[0]).ScaledBy(3);
        d2 = p[0].Minus(p[1].ScaledBy(2)).Plus(p[2]).ScaledBy(6);
    }
    Vector n = SK.GetEntity(WORKPLANE)->Normal()->NormalN();
    double m = d1.Magnitude();
    return d1.Cross(d2).Dot(n) / (m * m * m);
}

// Dimension one end to 1.3 times its current curvature and solve; returns
// the requested curvature.
static double DimensionEnd(bool finish) {
    const double target = 1.3 * TrueCurvature(finish);
    Constraint c = {};
    c.type      = Constraint::Type::CURVATURE;
    c.group     = GROUP;
    c.workplane = WORKPLANE;
    c.entityA   = CUBIC;
    c.other     = finish;
    c.valA      = target;
    Constraint::AddConstraint(&c, false);
    SS.MarkGroupDirty(GROUP);
    SS.GenerateAll();
    return target;
}

TEST_CASE(true_curvature_at_finish) {
    CHECK_LOAD("cubic.slvs");
    const double target = DimensionEnd(true);
    CHECK_TRUE(fabs(target) > 1e-6);
    CHECK_TRUE(SK.GetGroup(GROUP)->solved.how == SolveResult::OKAY);
    CHECK_EQ_EPS(TrueCurvature(true) / target, 1.0);
}

TEST_CASE(true_curvature_at_start) {
    CHECK_LOAD("cubic.slvs");
    const double target = DimensionEnd(false);
    CHECK_TRUE(fabs(target) > 1e-6);
    CHECK_TRUE(SK.GetGroup(GROUP)->solved.how == SolveResult::OKAY);
    CHECK_EQ_EPS(TrueCurvature(false) / target, 1.0);
}
