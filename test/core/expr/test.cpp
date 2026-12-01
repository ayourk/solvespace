#include "expr.h"

#include "harness.h"

#define CHECK_PARSE(var, expr) \
    do { \
      var = Expr::From(expr, false); \
      CHECK_TRUE(var != NULL); \
    } while(0)

#define CHECK_PARSE_ERR(expr, msg) \
    do { \
      std::string err; \
      Expr *e = Expr::Parse(expr, &err); \
      CHECK_TRUE(e == NULL); \
      CHECK_TRUE(err.find(msg) != std::string::npos); \
    } while(0)

TEST_CASE(constant) {
  Expr *e;
  CHECK_PARSE(e, "pi");
  CHECK_EQ_EPS(e->Eval(), 3.1415926);
}

TEST_CASE(literal) {
  Expr *e;
  CHECK_PARSE(e, "42");
  CHECK_TRUE(e->Eval() == 42);
  CHECK_PARSE(e, "42.5");
  CHECK_TRUE(e->Eval() == 42.5);
  CHECK_PARSE(e, "1_000_000");
  CHECK_TRUE(e->Eval() == 1000000);
}

TEST_CASE(unary_ops) {
  Expr *e;
  CHECK_PARSE(e, "-10");
  CHECK_TRUE(e->Eval() == -10);
}

TEST_CASE(binary_ops) {
  Expr *e;
  CHECK_PARSE(e, "1 + 2");
  CHECK_TRUE(e->Eval() == 3);
  CHECK_PARSE(e, "1 - 2");
  CHECK_TRUE(e->Eval() == -1);
  CHECK_PARSE(e, "3 * 4");
  CHECK_TRUE(e->Eval() == 12);
  CHECK_PARSE(e, "3 / 4");
  CHECK_TRUE(e->Eval() == 0.75);
}

TEST_CASE(parentheses) {
  Expr *e;
  CHECK_PARSE(e, "(1 + 2) * 3");
  CHECK_TRUE(e->Eval() == 9);
  CHECK_PARSE(e, "1 + (2 * 3)");
  CHECK_TRUE(e->Eval() == 7);
}

TEST_CASE(functions) {
  Expr *e;
  CHECK_PARSE(e, "sqrt(2)");
  CHECK_EQ_EPS(e->Eval(), 1.414213);
  CHECK_PARSE(e, "square(3)");
  CHECK_EQ_EPS(e->Eval(), 9);
  CHECK_PARSE(e, "sin(180)");
  CHECK_EQ_EPS(e->Eval(), 0);
  CHECK_PARSE(e, "sin(90)");
  CHECK_EQ_EPS(e->Eval(), 1);
  CHECK_PARSE(e, "cos(180)");
  CHECK_EQ_EPS(e->Eval(), -1);
  CHECK_PARSE(e, "asin(1)");
  CHECK_EQ_EPS(e->Eval(), 90);
  CHECK_PARSE(e, "acos(0)");
  CHECK_EQ_EPS(e->Eval(), 90);
}

TEST_CASE(precedence) {
  Expr *e;
  CHECK_PARSE(e, "2 + 3 * 4");
  CHECK_TRUE(e->Eval() == 14);
  CHECK_PARSE(e, "2 - 3 / 4");
  CHECK_TRUE(e->Eval() == 1.25);
  CHECK_PARSE(e, "-3 + 2");
  CHECK_TRUE(e->Eval() == -1);
  CHECK_PARSE(e, "2 + 3 - 4");
  CHECK_TRUE(e->Eval() == 1);
}

// [HobbyCAD] Folding keeps every constant factor that is not exactly 0 or 1.
// The Jacobian is built from folded derivatives; folding a factor below 0.001
// to 0 erased the row of an equation divided by a small constant.
TEST_CASE(fold_keeps_small_factors) {
  hParam p = { 5 };
  Expr *x = Expr::From(p);
  Expr *d;
  d = x->Times(Expr::From(1e-4))->PartialWrt(p)->FoldConstants();
  CHECK_TRUE(d->Eval() == 1e-4);
  d = x->Times(Expr::From(1.0005))->PartialWrt(p)->FoldConstants();
  CHECK_TRUE(d->Eval() == 1.0005);
  d = x->Div(Expr::From(1e-6))->PartialWrt(p)->FoldConstants();
  CHECK_EQ_EPS(d->Eval() * 1e-6, 1);
  d = x->Plus(Expr::From(5e-4))->FoldConstants();
  CHECK_TRUE(d->op != Expr::Op::PARAM);   // the 5e-4 is still added
  // Exact identities still fold.
  CHECK_TRUE(x->Times(Expr::From(0.0))->FoldConstants()->IsZeroConst());
  CHECK_TRUE(x->Times(Expr::From(1.0))->FoldConstants()->op == Expr::Op::PARAM);
}

// [HobbyCAD] ATAN2, used for an arc's sweep (#1378).
TEST_CASE(atan2_op) {
  Expr *one = Expr::From(1.0), *mone = Expr::From(-1.0);
  CHECK_EQ_EPS(one->Atan2(mone)->Eval(), 3 * PI / 4);
  CHECK_EQ_EPS(mone->Atan2(mone)->Eval(), -3 * PI / 4);
  CHECK_EQ_EPS(mone->Atan2(one)->Eval(), -PI / 4);
  // 0 - y keeps an exact zero positive, so pi + atan2(0 - y, -x) of a
  // full circle (y = 0, x > 0) is 2 pi, not 0.
  Expr *y = Expr::From(0.5)->Minus(Expr::From(0.5));
  Expr *sweep = Expr::From(PI)->Plus((Expr::From(0.0)->Minus(y))->Atan2(one->Negate()));
  CHECK_EQ_EPS(sweep->Eval(), 2 * PI);
  // Constants fold through it.
  Expr *f = one->Atan2(mone)->FoldConstants();
  CHECK_TRUE(f->op == Expr::Op::CONSTANT);
  CHECK_EQ_EPS(f->v, 3 * PI / 4);
}

TEST_CASE(errors) {
  CHECK_PARSE_ERR("\x01",
                  "Unexpected character");
  CHECK_PARSE_ERR("notavar",
                  "'notavar' is not a valid variable, function or constant");
  CHECK_PARSE_ERR("Var",
                  "'Var' is not a valid variable, function or constant");
  CHECK_PARSE_ERR("1e2e3",
                  "'1e2e3' is not a valid number");
  CHECK_PARSE_ERR("_",
                  "'_' is not a valid operator");
  CHECK_PARSE_ERR("2 2",
                  "Expected an operator");
  CHECK_PARSE_ERR("2 + +",
                  "Expected an operand");
  CHECK_PARSE_ERR("( 2 + 2",
                  "Expected ')'");
  CHECK_PARSE_ERR("(",
                  "Expected ')'");
}
