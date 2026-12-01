#include "solvespace.h"

#include "harness.h"

// [HobbyCAD] #1378: the arc's sweep formula was chosen from the sweep when
// the equation was written, so one solve that carried the sweep across 135
// or 225 degrees solved the wrong formula and reported success. Hold the
// arc's center and start (so only its sweep can change), dimension the line,
// and check the sweep after ONE solve. The fixture's arc starts near 90 degrees.
static const hGroup  GROUP     = { 2 };
static const hEntity WORKPLANE = { 0x80020000 };
static const hEntity ARC       = { 0x00040000 };
static const hEntity LINE      = { 0x00050000 };

static double SweepDegrees() {
    double thetas, thetaf, dtheta;
    SK.GetEntity(ARC)->ArcGetAngles(&thetas, &thetaf, &dtheta);
    return dtheta * 180 / PI;
}

static double Radius() {
    Entity *arc = SK.GetEntity(ARC);
    return SK.GetEntity(arc->point[1])->PointGetNum().Minus(
               SK.GetEntity(arc->point[0])->PointGetNum()).Magnitude();
}

// Pins the arc's center and start and adds the line's length; returns the
// length constraint, so a test can change it and solve again.
static hConstraint HoldArcAndDimensionLine(double sweepDegrees) {
    const hEntity center = SK.GetEntity(ARC)->point[0];
    const hEntity start  = SK.GetEntity(ARC)->point[1];
    for(hEntity p : { center, start }) {
        Constraint c = {};
        c.type      = Constraint::Type::WHERE_DRAGGED;
        c.group     = GROUP;
        c.workplane = WORKPLANE;
        c.ptA       = p;
        Constraint::AddConstraint(&c, false);
    }
    Constraint d = {};
    d.type      = Constraint::Type::PT_PT_DISTANCE;
    d.group     = GROUP;
    d.workplane = WORKPLANE;
    d.ptA       = SK.GetEntity(LINE)->point[0];
    d.ptB       = SK.GetEntity(LINE)->point[1];
    d.valA      = Radius() * sweepDegrees * PI / 180;
    return Constraint::AddConstraint(&d, false);
}

static void SolveOnce() {
    SS.MarkGroupDirty(GROUP);
    SS.GenerateAll();
}

TEST_CASE(sweep_crosses_135_and_180_in_one_solve) {
    CHECK_LOAD("normal.slvs");
    CHECK_TRUE(SweepDegrees() < 135);   // so 200 crosses the old 135 boundary
    HoldArcAndDimensionLine(200);
    SolveOnce();
    CHECK_TRUE(SK.GetGroup(GROUP)->solved.how == SolveResult::OKAY);
    CHECK_EQ_EPS(SweepDegrees(), 200);
}

TEST_CASE(sweep_crosses_225_in_one_solve) {
    CHECK_LOAD("normal.slvs");
    HoldArcAndDimensionLine(300);
    SolveOnce();
    CHECK_TRUE(SK.GetGroup(GROUP)->solved.how == SolveResult::OKAY);
    CHECK_EQ_EPS(SweepDegrees(), 300);
}

TEST_CASE(sweep_crosses_back_down_in_one_solve) {
    CHECK_LOAD("normal.slvs");
    hConstraint d = HoldArcAndDimensionLine(300);
    SolveOnce();
    CHECK_EQ_EPS(SweepDegrees(), 300);
    SK.GetConstraint(d)->valA = Radius() * 100 * PI / 180;
    SolveOnce();
    CHECK_TRUE(SK.GetGroup(GROUP)->solved.how == SolveResult::OKAY);
    CHECK_EQ_EPS(SweepDegrees(), 100);
}

TEST_CASE(normal_roundtrip) {
    CHECK_LOAD("normal.slvs");
    CHECK_RENDER("normal.png");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v20) {
    CHECK_LOAD("normal_v20.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v22) {
    CHECK_LOAD("normal_v22.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(pi) {
    CHECK_LOAD("pi.slvs");
    CHECK_RENDER("pi.png");
}

TEST_CASE(tau) {
    CHECK_LOAD("tau.slvs");
    CHECK_RENDER("tau.png");
}
