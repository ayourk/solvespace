//-----------------------------------------------------------------------------
// Once we've written our constraint equations in the symbolic algebra system,
// these routines linearize them, and solve by a modified Newton's method.
// This also contains the routines to detect non-convergence or inconsistency,
// and report diagnostics to the user.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

#include <Eigen/Core>
#include <Eigen/SparseQR>
#include <Eigen/SVD>

namespace SolveSpace {

// The solver will converge all unknowns to within this tolerance. This must
// always be much less than LENGTH_EPS, and in practice should be much less.
const double System::CONVERGE_TOLERANCE = (LENGTH_EPS/(1e2));

constexpr size_t LikelyPartialCountPerEq = 10;

bool System::WriteJacobian(Sketch *sketch, int tag) {
    // Clear all
    mat.param.clear();
    mat.eq.clear();
    mat.A.sym.setZero();
    mat.B.sym.clear();
    mat.rowNorm.resize(0);

    for(Equation &e : eq) {
        if(e.tag != tag) continue;
        mat.eq.push_back(&e);
    }
    if(mat.eq.size() >= MAX_UNKNOWNS) {
        return false;
    }
    mat.m = mat.eq.size();

    std::unordered_map<uint32_t, int> paramToIndex;
    for(Param &p : param) {
        if(p.tag != tag) continue;
        // Fill the param id to index map
        paramToIndex[p.h.v] = mat.param.size();
        mat.param.push_back(p.h);
    }
    mat.n = mat.param.size();

    // In some experimenting, this is almost always the right size.
    // Value is usually between 0 and 20, comes from number of constraints?
    mat.A.sym.resize(mat.m, mat.n);
    mat.A.sym.reserve(Eigen::VectorXi::Constant(mat.n, LikelyPartialCountPerEq));

    mat.B.sym.reserve(mat.eq.size());
    for(size_t i = 0; i < mat.eq.size(); i++) {
        Equation *e = mat.eq[i];
        // Deep-copy and simplify (fold) the current equation.
        Expr *f = e->e->DeepCopyWithParamsAsPointers(&param, &(sketch->param),
                                                     /*foldConstants=*/true);

        ParamSet paramsUsed;
        f->ParamsUsedList(&paramsUsed);

        for(hParam p : paramsUsed) {
            // Find the index of this parameter
            auto it = paramToIndex.find(p.v);
            if(it == paramToIndex.end()) continue;
            // this is the parameter index
            const int j = it->second;
            // compute partial derivative of f
            Expr *pd = f->PartialWrt(p);
            pd = pd->FoldConstants(/*allocCopy=*/false);
            if(pd->IsZeroConst())
                continue;
            mat.A.sym.insert(i, j) = pd;
        }
        mat.B.sym.push_back(f);
    }
    return true;
}

void System::EvalJacobian() {
    using namespace Eigen;
    mat.A.num.setZero();
    mat.A.num.resize(mat.m, mat.n);
    const int size = mat.A.sym.outerSize();

    for(int k = 0; k < size; k++) {
        for(SparseMatrix <Expr *>::InnerIterator it(mat.A.sym, k); it; ++it) {
            double value = it.value()->Eval();
            if(EXACT(value == 0.0)) continue;
            mat.A.num.insert(it.row(), it.col()) = value;
        }
    }
    mat.A.num.makeCompressed();
}

bool System::IsDragged(hParam p) {
    return dragged.find(p) != dragged.end();
}

// [HobbyCAD 0009] Least-squares column weight for a parameter. An explicit
// paramWeight overrides everything; otherwise a dragged param keeps its 1/20
// default and every other param is 1.
double System::WeightOf(hParam p) {
    std::map<uint32_t, double>::const_iterator it = paramWeight.find(p.v);
    if(it != paramWeight.end()) {
        // Stored value is a stiffness/resistance: >1 resists the solve that
        // many times harder, <1 moves more freely. The column scale is its
        // reciprocal (a smaller scale keeps a param near its current value).
        double w = it->second > 1e-12 ? it->second : 1e-12;
        return 1.0 / w;
    }
    return IsDragged(p) ? (1.0 / 20.0) : 1.0;
}

SubstitutionMap System::SolveBySubstitution() {
    // Contains pointers to last substitutions in a substitution chain
    std::vector<Param *> subVec;
    // Maps a parameter to the index of its last substitution in  `subVec`
    std::unordered_map<hParam, size_t, HandleHasher<hParam>> leaves;
    // Tracks how many slots in `subVec` contain a specific last substitution
    // (this can happen as slots that once contained a specific substitution
    //  are updated to point to another over the run of the substitution algorithm)
    std::unordered_map<hParam, std::vector<size_t>, HandleHasher<hParam>> slotTrack;

    for(auto &teq : eq) {
        Expr *tex = teq.e;

        // If we have `(a - b) = 0` where both a and b are parameters, then `a = b` and we can substitute
        if(tex->op    == Expr::Op::MINUS &&
           tex->a->op == Expr::Op::PARAM &&
           tex->b->op == Expr::Op::PARAM)
        {
            Param *sub = param.FindByIdNoOops(tex->a->parh);
            Param *by = param.FindByIdNoOops(tex->b->parh);
            if(!sub || !by) {
                // Don't substitute unless they're both solver params;
                // otherwise it's an equation that can be solved immediately,
                // or an error to flag later.
                continue;
            }

            if(sub->h == by->h) {
                teq.tag = EQ_SUBSTITUTED;
                continue;
            }

            // Take the last substitution of parameter a
            size_t subIdx = 0;
            auto it = leaves.find(sub->h);
            if(it != leaves.end()) {
                subIdx = it->second;
                sub = subVec.at(it->second - 1);
            }

            // Take the last substitution of parameter b
            size_t byIdx = 0;
            it = leaves.find(by->h);
            if(it != leaves.end()) {
                byIdx = it->second;
                by = subVec.at(it->second - 1);
            }

            // If the last substituton of `a` is a dragged param, keep it
            // and substitute the other param
            if(IsDragged(sub->h)) {
                std::swap(sub, by);
                std::swap(subIdx, byIdx);
            }

            if(subIdx == 0) {
                if(byIdx == 0) {
                    // Neither `sub` nor `by` are in the map, so add them and
                    // set the target index
                    subVec.push_back(by);
                    leaves[by->h] = leaves[sub->h] = subVec.size();
                } else {
                    // `sub` isn't in the map, but `by` is, so just add `sub` to
                    // the map with `by` as the target
                    leaves[sub->h] = byIdx;
                }
            } else {
                // `sub` already exists in the map, so just update any slots
                // that point to it as the last substitution to point to `by`
                // instead
                auto it = slotTrack.find(sub->h);
                if(it == slotTrack.end()) {
                    // There's only this one slot, so just replace it with `by`
                    subVec[subIdx - 1] = by;

                    // If `by` was already in the map, that means we now have
                    // an additional slot where it resides, so add it to the
                    // slot tracker
                    if(byIdx != 0) {
                        // If `by` is already in the slot tracker, we'll get
                        // back a vector with at least two elements; otherwise
                        // this access will add a new item to the slot tracker
                        // with an empty vector
                        auto &bySlots = slotTrack[by->h];
                        if(bySlots.empty()) {
                            bySlots.push_back(byIdx);
                        }
                        bySlots.push_back(subIdx);
                    }
                } else {
                    // We have more than one slot pointing to `sub`, so update
                    // all of the slots to point to `by`
                    for(size_t i : it->second) {
                        subVec[i - 1] = by;
                    }

                    // No more slots are pointing to `sub`, so extract the slot list
                    // and erase `sub` from the tracker
                    auto subSlots = std::move(it->second);
                    slotTrack.erase(it);

                    // Same as above: this access either gives us an existing vector
                    // with at least two elements, or creates an empty vector
                    auto &bySlots = slotTrack[by->h];
                    if(bySlots.empty()) {
                        bySlots = std::move(subSlots);
                        if(byIdx != 0) {
                            bySlots.push_back(byIdx);
                        }
                    } else {
                        bySlots.insert(bySlots.end(), subSlots.begin(), subSlots.end());
                    }
                }

                leaves[by->h] = subIdx;
            }

            sub->tag = VAR_SUBSTITUTED;
            teq.tag = EQ_SUBSTITUTED;
        }
    }

    SubstitutionMap subMap;
    for(auto &sub : leaves) {
        Param *by = subVec[sub.second - 1];
        if(sub.first != by->h) {
            subMap[sub.first] = by;
        }
    }

    // Substitute all the equations
    for(auto &req : eq) {
        req.e->Substitute(subMap);
    }

    return subMap;
}

//-----------------------------------------------------------------------------
// Calculate the rank of the Jacobian matrix
//-----------------------------------------------------------------------------
int System::CalculateRank() {
    using namespace Eigen;
    if(mat.n == 0 || mat.m == 0) return 0;
    // Equilibrate the Jacobian, rows then columns, and use a tight pivot
    // threshold before the rank test. Eigen's SparseQR calls a column linearly
    // dependent below a threshold proportional to the largest column norm, and
    // our equations and parameters mix dimensionless, length, area and higher
    // magnitudes whose spread grows as the sketch moves away from unit size
    // either way: at large scale a genuine pivot slips under the threshold and
    // a non-redundant constraint is reported redundant (#1769). Scaling every
    // row and column to unit norm makes the criterion unit-consistent, and a
    // tight absolute threshold still catches a true dependency. Rank is
    // invariant under nonsingular row and column scaling, so only the
    // numerical decision changes.
    SparseMatrix<double> A = mat.A.num;
    VectorXd rowSq = VectorXd::Zero(A.rows());
    for(int j = 0; j < A.outerSize(); j++)
        for(SparseMatrix<double>::InnerIterator it(A, j); it; ++it)
            rowSq[it.row()] += it.value() * it.value();
    for(int j = 0; j < A.outerSize(); j++)
        for(SparseMatrix<double>::InnerIterator it(A, j); it; ++it)
            if(rowSq[it.row()] > 0.0) it.valueRef() /= sqrt(rowSq[it.row()]);
    for(int j = 0; j < A.outerSize(); j++) {
        double norm = 0.0;
        for(SparseMatrix<double>::InnerIterator it(A, j); it; ++it)
            norm += it.value() * it.value();
        norm = sqrt(norm);
        if(norm > 0.0) {
            const double inv = 1.0 / norm;
            for(SparseMatrix<double>::InnerIterator it(A, j); it; ++it)
                it.valueRef() *= inv;
        }
    }
    SparseQR <SparseMatrix<double>, COLAMDOrdering<int>> solver;
    solver.setPivotThreshold(1e-9);   // absolute, on equilibrated rows and columns
    solver.compute(A);
    int result = solver.rank();

    // SparseQR orders columns to reduce fill, not for numerical pivoting, so
    // near dependent equations can still come out as full row rank, and a
    // small Newton step later flips the answer: a redundancy that appears
    // only on the second solve (#1723). Keep the fast path, but when QR says
    // full row rank while its R diagonal spans more than six orders of
    // magnitude, take the rank from an SVD of the equilibrated matrix. From
    // upstream PR #1818 (alken1t15), which applies the same check to the
    // unequilibrated Jacobian; here it runs on the matrix QR just saw.
    if(result == mat.m && mat.m > 1) {
        double smallest = HUGE_VAL, largest = 0.0;
        const auto &r = solver.matrixR();
        for(int i = 0; i < result; i++) {
            const double pivot = fabs(r.coeff(i, i));
            smallest = std::min(smallest, pivot);
            largest  = std::max(largest, pivot);
        }
        if(smallest < 1e-6 * largest) {
            JacobiSVD<MatrixXd> svd{MatrixXd(A)};
            svd.setThreshold(1e-9);   // relative to the largest singular value
            result = (int)svd.rank();
        }
    }
    return result;
}

double System::ScaledResidual(int i) const {
    const double f = fabs(mat.B.num[i]);
    if(i < mat.rowNorm.size() && mat.rowNorm[i] > 0.0) return f / mat.rowNorm[i];
    return f;
}

bool System::TestRank(int *dof, int *rank) {
    EvalJacobian();
    int jacobianRank = CalculateRank();
    // We are calculating dof based on real rank, not mat.m.
    // Using this approach we can calculate real dof even when redundant is allowed.
    if(dof != NULL) *dof = mat.n - jacobianRank;
    if(rank) {
        *rank = jacobianRank;
    }
    return jacobianRank == mat.m;
}

bool System::SolveLinearSystem(const Eigen::SparseMatrix <double> &A,
                               const Eigen::VectorXd &B, Eigen::VectorXd *X)
{
    if(A.outerSize() == 0) return true;
    using namespace Eigen;
    SparseQR<SparseMatrix<double>, COLAMDOrdering<int>> solver;
    //SimplicialLDLT<SparseMatrix<double>> solver;
    solver.compute(A);
    *X = solver.solve(B);
    return (solver.info() == Success);
}

bool System::SolveLeastSquares() {
    using namespace Eigen;
    // Scale the columns; this scale weights the parameters for the least
    // squares solve, so that we can encourage the solver to make bigger
    // changes in some parameters, and smaller in others.
    VectorXd scale = VectorXd::Ones(mat.n);
    for(int c = 0; c < mat.n; c++) {
        // [HobbyCAD 0009] WeightOf keeps the dragged 1/20 default (a dragged
        // param needs only a small change for a large effect) and applies any
        // explicit per-param weight a caller set via Slvs_MarkWeight.
        scale[c] = WeightOf(mat.param[c]);
    }

    const int size = mat.A.num.outerSize();
    for(int k = 0; k < size; k++) {
        for(SparseMatrix<double>::InnerIterator it(mat.A.num, k); it; ++it) {
            it.valueRef() *= scale[it.col()];
        }
    }

    if(mat.m == 0 || mat.n == 0) {
        mat.X = VectorXd::Zero(mat.n);
        return true;
    }

    if(mat.m <= mat.n) {
        // We want the minimum norm solution of the underdetermined system
        // A*x = B, which is x = A'*(A*A')^-1*B. Forming the normal equations
        // A*A' explicitly squares the condition number of A; since our
        // Jacobian mixes dimensionless quantities with lengths, areas and
        // volumes, its condition number already grows with the size of the
        // sketch, and squaring it is what makes large models fail. Eigen's
        // rank-revealing QR then drops pivots below a threshold proportional
        // to the largest column norm, and its rank-truncated solve silently
        // zeroes the corresponding component of the Newton step, so the
        // residual of one equation can never be driven to zero and we report
        // unsolvable constraints for a perfectly solvable sketch.
        //
        // Factor A' instead, as A'*P = Q*R. Then A*A' = P*R'*R*P', so
        //     z = (A*A')^-1*B = P*R^-1*R'^-1*P'*B,
        // which is two triangular solves, and the rank decision is taken on
        // R (whose pivots scale like A, not like A*A').
        //
        // [HobbyCAD] That decision still compares rows of different units:
        // on a 100 m sketch a tangency row (mm^2) has a gradient of about
        // 1e5 and a curvature row about 1e-10, and QR drops the curvature
        // row as if it were zero, so every step leaves it unsolved. Scaling
        // each row to unit norm first gives the same minimum-norm step when
        // the rows are independent (D*A*x = D*B has the solutions of
        // A*x = B), so do that, unless the scaled factorization is rank
        // deficient or ill-conditioned (its R diagonal spans more than six
        // orders of magnitude, the test CalculateRank() uses). Then the
        // system is redundant or nearly so, and which nearly dependent row
        // gets dropped matters: keep the unscaled step, which converges on
        // those (#1723's model diverges with the scaled one).
        auto minNormStep = [&](const VectorXd &rs, bool *wellConditioned) {
            SparseMatrix<double> As = rs.asDiagonal() * mat.A.num;
            SparseMatrix<double> At = As.transpose();
            At.makeCompressed();

            SparseQR<SparseMatrix<double>, COLAMDOrdering<int>> solver;
            solver.compute(At);
            if(solver.info() != Success) return false;

            const int rank = (int)solver.rank();
            double rmin = HUGE_VAL, rmax = 0.0;
            for(int k = 0; k < rank; k++) {
                const double d = fabs(solver.matrixR().coeff(k, k));
                rmin = std::min(rmin, d);
                rmax = std::max(rmax, d);
            }
            *wellConditioned = (rank == mat.m && rmin >= 1e-6 * rmax);

            VectorXd rhs = solver.colsPermutation().transpose() * rs.cwiseProduct(mat.B.num);
            VectorXd v   = VectorXd::Zero(mat.m);
            if(rank > 0) {
                SparseMatrix<double> R = solver.matrixR().topLeftCorner(rank, rank);
                VectorXd w = R.triangularView<Upper>().transpose()
                                 .solve(rhs.topRows(rank));
                v.topRows(rank) = R.triangularView<Upper>().solve(w);
            }
            VectorXd z = solver.colsPermutation() * v;

            mat.X = As.transpose() * z;
            return true;
        };

        VectorXd rowSq = VectorXd::Zero(mat.m);
        for(int k = 0; k < mat.A.num.outerSize(); k++) {
            for(SparseMatrix<double>::InnerIterator it(mat.A.num, k); it; ++it) {
                rowSq[it.row()] += it.value() * it.value();
            }
        }
        VectorXd rs = VectorXd::Ones(mat.m);
        for(int k = 0; k < mat.m; k++) {
            if(rowSq[k] > 0.0) rs[k] = 1.0 / sqrt(rowSq[k]);
        }
        bool wellConditioned;
        if(!minNormStep(rs, &wellConditioned)) return false;
        if(!wellConditioned) {
            if(!minNormStep(VectorXd::Ones(mat.m), &wellConditioned)) return false;
        }
    } else {
        // More equations than unknowns; A' is wide, which Eigen's sparse QR
        // does not handle, so fall back to the normal equations. A system
        // like that is redundant anyway, and gets reported as such.
        SparseMatrix<double> AAt = mat.A.num * mat.A.num.transpose();
        AAt.makeCompressed();
        VectorXd z(mat.m);

        if(!SolveLinearSystem(AAt, mat.B.num, &z)) return false;

        mat.X = mat.A.num.transpose() * z;
    }

    for(int c = 0; c < mat.n; c++) {
        mat.X[c] *= scale[c];
    }
    return true;
}

bool System::NewtonSolve() {

    int iter = 0;
    bool converged = false;
    int i;

    // Evaluate the functions at our operating point.
    mat.B.num = Eigen::VectorXd(mat.m);
    for(i = 0; i < mat.m; i++) {
        mat.B.num[i] = (mat.B.sym[i])->Eval();
    }

    // [HobbyCAD] Converged when every equation is within CONVERGE_TOLERANCE of
    // satisfied, measured as ScaledResidual(): |F_i| / |grad F_i|, the same
    // first-order distance the line search below weighs by. Comparing |F_i|
    // itself with an absolute tolerance treats an area, a curvature and a
    // fifth power of length as if they were lengths, which the sketch's size
    // decides: a big sketch can never get a mm^2 residual under 1e-8 and fails
    // to converge, while a 1/mm residual passes long before the geometry is
    // right. The Jacobian evaluated here is reused by the next iteration.
    bool jacobianFresh = false;
    auto evalRowNorms = [&]() {
        EvalJacobian();
        jacobianFresh = true;
        mat.rowNorm = Eigen::VectorXd::Zero(mat.m);
        for(int k = 0; k < mat.A.num.outerSize(); k++) {
            for(Eigen::SparseMatrix<double>::InnerIterator it(mat.A.num, k); it; ++it) {
                mat.rowNorm[it.row()] += it.value()*it.value();
            }
        }
        mat.rowNorm = mat.rowNorm.cwiseSqrt();
    };
    auto isConverged = [&]() {
        evalRowNorms();
        for(int k = 0; k < mat.m; k++) {
            if(ScaledResidual(k) > CONVERGE_TOLERANCE) return false;
        }
        return true;
    };

    // Where we were before we took the step, so that we can take a shorter
    // one from the same operating point if the first one is no good.
    std::vector<double> prevVal(mat.n);

    // The line search below needs a measure of how far we are from a
    // solution, and |F|^2 is the wrong one. Our equations mix quantities of
    // different kinds and units -- a distance in mm, a dot product of unit
    // vectors, a determinant with units of area -- and adding their squares
    // weighs an error of 0.5 in a cosine against 40 mm of distance as if
    // they were the same thing. That refuses a step which fixes the angle
    // at the cost of a distance error that the next iteration removes. So
    // weight each equation by the inverse norm of its row of the Jacobian:
    // F_i/|grad F_i| is the first-order distance from the operating point
    // to the set where equation i is satisfied, in parameter units,
    // whatever the units of F_i.
    Eigen::VectorXd rowScale;
    auto merit = [&]() {
        return mat.B.num.cwiseProduct(rowScale).squaredNorm();
    };

    // Take the Newton step,
    //      J(x_n) (x_{n+1} - x_n) = 0 - F(x_n)
    // scaled by relax, and re-evaluate the functions, since the params have
    // just changed. Returns false if that took us somewhere clearly useless.
    // A NaN would be rejected by the line search anyway (NaN < err is
    // false), but a parameter or residual that is merely huge would not,
    // and that is what IsReasonable() catches.
    auto takeStep = [&](double relax) {
        for(int k = 0; k < mat.n; k++) {
            Param *p = param.FindById(mat.param[k]);
            p->val = prevVal[k] - relax*mat.X[k];
            if(IsReasonable(p->val)) return false;
        }
        for(int k = 0; k < mat.m; k++) {
            mat.B.num[k] = (mat.B.sym[k])->Eval();
            // [HobbyCAD] Judge the residual in its own units, as the
            // convergence test does (rowScale is 1/|grad F_k| at the point
            // the step starts from): a raw 1e11 is reached by a mm^5
            // residual on a 1 m sketch, which is nowhere near runaway.
            if(IsReasonable(mat.B.num[k] * rowScale[k])) return false;
        }
        return true;
    };

    // If the system is already solved then there is no step to take, and
    // no step could improve on a zero residual, so don't go looking for one.
    converged = isConverged();
    if(!converged) do {
        // The Jacobian at our operating point, which the convergence test
        // has normally just evaluated.
        if(!jacobianFresh) evalRowNorms();
        jacobianFresh = false;   // SolveLeastSquares() scales it in place

        rowScale = Eigen::VectorXd::Ones(mat.m);
        for(i = 0; i < mat.m; i++) {
            if(mat.rowNorm[i] > 0) rowScale[i] = 1/mat.rowNorm[i];
        }

        if(!SolveLeastSquares()) break;

        for(i = 0; i < mat.n; i++) {
            prevVal[i] = param.FindById(mat.param[i])->val;
        }
        const double err = merit();

        // A Newton step is only as good as the linearization of F about our
        // operating point, so where F is strongly curved the full step can
        // land much further from the solution than it started; and if it
        // lands near a critical point of F, then the step after that one is
        // enormous, and the geometry runs away to nowhere. But the step is a
        // descent direction for the merit, so if the full step makes things
        // worse, then a short enough step along the same direction makes
        // them better. So backtrack until the merit actually decreases.
        bool accepted = false;
        double relax = 1.0;
        for(int tries = 0; tries < 8 && !accepted; tries++, relax /= 2) {
            accepted = takeStep(relax) && merit() < err;
        }
        if(!accepted) {
            // Nothing along this direction is an improvement, not even a
            // step of 1/128 of the Newton step. Very bad, and clearly not
            // convergent.
            return false;
        }

        converged = isConverged();
    } while(iter++ < 50 && !converged);

    return converged;
}

void System::WriteEquationsExceptFor(Sketch *sketch, hConstraint hc, Group *g) {
    // Generate all the equations from constraints in this group
    for(auto &con : sketch->constraint) {
        ConstraintBase *c = &con;
        if(c->group != g->h) continue;
        if(c->h == hc) continue;

        if(c->HasLabel() && c->type != Constraint::Type::COMMENT &&
                c->type != Constraint::Type::RELATION && g->allDimsReference)
        {
            // When all dimensions are reference, we adjust them to display
            // the correct value, and then don't generate any equations.
            c->ModifyToSatisfy(sketch);
            continue;
        }
        if(g->relaxConstraints && c->type != Constraint::Type::POINTS_COINCIDENT) {
            // When the constraints are relaxed, we keep only the point-
            // coincident constraints, and the constraints generated by
            // the entities and groups.
            continue;
        }

        c->GenerateEquations(sketch, &eq);
    }
    // And the equations from entities
    for(auto &ent : sketch->entity) {
        EntityBase *e = &ent;
        if(e->group != g->h) continue;

        e->GenerateEquations(&eq);
    }
    // And from the groups themselves
    g->GenerateEquations(sketch, &eq);
}

void System::FindWhichToRemoveToFixJacobian(Sketch *sketch, Group *g, List<hConstraint> *bad,
                                            bool forceDofCheck) {
    auto time = GetMilliseconds();
    g->solved.timeout = false;
    int a;

    for(a = 0; a < 2; a++) {
        for(auto &con : sketch->constraint) {
            if((GetMilliseconds() - time) > g->solved.findToFixTimeout) {
                g->solved.timeout = true;
                return;
            }

            ConstraintBase *c = &con;
            if(c->group != g->h) continue;
            if((c->type == Constraint::Type::POINTS_COINCIDENT && a == 0) ||
               (c->type != Constraint::Type::POINTS_COINCIDENT && a == 1))
            {
                // Do the constraints in two passes: first everything but
                // the point-coincident constraints, then only those
                // constraints (so they appear last in the list).
                continue;
            }

            param.ClearTags();
            eq.Clear();
            WriteEquationsExceptFor(sketch, c->h, g);
            eq.ClearTags();

            // It's a major speedup to solve the easy ones by substitution here,
            // and that doesn't break anything.
            if(!forceDofCheck) {
                SolveBySubstitution();
            }

            WriteJacobian(sketch, 0);
            EvalJacobian();

            int rank = CalculateRank();
            if(rank == mat.m) {
                // We fixed it by removing this constraint
                bad->Add(&(c->h));
            }
        }
    }
}

SolveResult System::Solve(Sketch *sketch, Group *g, int *dof, List<hConstraint> *bad,
                          bool andFindBad, bool andFindFree, bool forceDofCheck)
{
    WriteEquationsExceptFor(sketch, Constraint::NO_CONSTRAINT, g);

    bool rankOk;

    // int x;
    // printf("%d equations", eq.n);
    // for(x = 0; x < eq.n; x++) {
    //     printf("  %.3f = %s = 0", eq[x].e->Eval(), eq[x].e->Print().c_str());
    // }
    // printf("%d parameters", param.n);
    // for(x = 0; x < param.n; x++) {
    //     printf("   param %08x at %.3f", param[x].h.v, param[x].val);
    // }

    // All params and equations are assigned to group zero.
    param.ClearTags();
    eq.ClearTags();

    SubstitutionMap subMap;

    // Since we are suppressing dof calculation or allowing redundant, we
    // can't / don't want to catch result of dof checking without substitution
    if(g->suppressDofCalculation || g->allowRedundant || !forceDofCheck) {
        subMap = SolveBySubstitution();
    }

    // Before solving the big system, see if we can find any equations that
    // are soluble alone. This can be a huge speedup. We don't know whether
    // the system is consistent yet, but if it isn't then we'll catch that
    // later.
    int alone = 1;
    for(auto &e : eq) {
        if(e.tag != 0)
            continue;

        hParam hp = e.e->ReferencedParams(&param);
        if(hp == Expr::NO_PARAMS) continue;
        if(hp == Expr::MULTIPLE_PARAMS) continue;

        Param *p = param.FindById(hp);
        if(p->tag != 0) continue; // let rank test catch inconsistency

        e.tag  = alone;
        p->tag = alone;
        WriteJacobian(sketch, alone);
        if(!NewtonSolve()) {
            // We don't do the rank test, so let's arbitrarily return
            // the DIDNT_CONVERGE result here.
            rankOk = true;
            // Failed to converge, bail out early
            goto didnt_converge;
        }
        alone++;
    }

    // Now write the Jacobian for what's left, and do a rank test; that
    // tells us if the system is inconsistently constrained.
    if(!WriteJacobian(sketch, 0)) {
        return SolveResult::TOO_MANY_UNKNOWNS;
    }
    // Clear dof value in order to have indication when dof is actually not calculated
    if(dof != NULL) *dof = -1;
    // We are suppressing or allowing redundant, so we no need to catch unsolveable + redundant
    rankOk = (!g->suppressDofCalculation && !g->allowRedundant) ? TestRank(dof) : true;

    // And do the leftovers as one big system
    if(!NewtonSolve()) {
        goto didnt_converge;
    }

    // Here we are want to calculate dof even when redundant is allowed, so just handle suppressing
    rankOk = (!g->suppressDofCalculation) ? TestRank(dof) : true;
    if(!rankOk) {
        if(andFindBad) FindWhichToRemoveToFixJacobian(sketch, g, bad, forceDofCheck);
    } else {
        MarkParamsFree(sketch, andFindFree);
    }
    // System solved correctly, so write the new values back in to the
    // main parameter table.
    for(auto &p : param) {
        auto it = subMap.find(p.h);
        double val = it == subMap.end() ? p.val : it->second->val;

        Param *pp = sketch->GetParam(p.h);
        pp->val = val;
        pp->known = true;
        // [HobbyCAD] Propagate free-ness through substitution the same way the
        // value is: a param eliminated by substitution (e.g. a coincident
        // point's coord) is free iff the param it was substituted into is
        // free. Without this, substituted-out params always read constrained,
        // so coincident free geometry is mis-reported. Only affects the free
        // flag, only meaningful when andFindFree is on (else all free==false).
        pp->free  = (it == subMap.end()) ? p.free : it->second->free;
    }
    return rankOk ? SolveResult::OKAY : SolveResult::REDUNDANT_OKAY;

didnt_converge:
    sketch->constraint.ClearTags();
    // Not using range-for here because index is used in additional ways
    for(size_t i = 0; i < mat.eq.size(); i++) {
        // [HobbyCAD] The same measure the convergence test used.
        const double residual = ScaledResidual((int)i);
        if(residual > CONVERGE_TOLERANCE || IsReasonable(residual)) {
            // This constraint is unsatisfied.
            if(!mat.eq[i]->h.isFromConstraint()) continue;

            hConstraint hc = mat.eq[i]->h.constraint();
            ConstraintBase *c = sketch->constraint.FindByIdNoOops(hc);
            if(!c) continue;
            // Don't double-show constraints that generated multiple
            // unsatisfied equations
            if(!c->tag) {
                bad->Add(&(c->h));
                c->tag = 1;
            }
        }
    }

    return rankOk ? SolveResult::DIDNT_CONVERGE : SolveResult::REDUNDANT_DIDNT_CONVERGE;
}

SolveResult System::SolveRank(Sketch *sketch, Group *g, int *rank, int *dof, List<hConstraint> *bad,
                              bool andFindBad, bool andFindFree)
{
    WriteEquationsExceptFor(sketch, Constraint::NO_CONSTRAINT, g);

    // All params and equations are assigned to group zero.
    param.ClearTags();
    eq.ClearTags();

    // Now write the Jacobian, and do a rank test; that
    // tells us if the system is inconsistently constrained.
    if(!WriteJacobian(sketch, 0)) {
        return SolveResult::TOO_MANY_UNKNOWNS;
    }

    bool rankOk = TestRank(dof, rank);
    if(!rankOk) {
        // When we are testing with redundant allowed, we don't want to have additional info
        // about redundants since this test is working only for single redundant constraint
        if(!g->suppressDofCalculation && !g->allowRedundant) {
            if(andFindBad) FindWhichToRemoveToFixJacobian(sketch, g, bad, true);
        }
    } else {
        MarkParamsFree(sketch, andFindFree);
    }
    return rankOk ? SolveResult::OKAY : SolveResult::REDUNDANT_OKAY;
}

void System::Clear() {
    entity.Clear();
    param.Clear();
    eq.Clear();
    dragged.clear();
    paramWeight.clear();
    mat.A.num.setZero();
    mat.A.sym.setZero();
}

void System::MarkParamsFree(Sketch *sketch, bool find) {
    // If requested, find all the free (unbound) variables. This might be
    // more than the number of degrees of freedom. Don't always do this,
    // because the display would get annoying and it's slow.
    for(auto &p : param) {
        p.free = false;

        if(find) {
            if(p.tag == 0) {
                p.tag = VAR_DOF_TEST;
                WriteJacobian(sketch, 0);
                EvalJacobian();
                int rank = CalculateRank();
                if(rank == mat.m) {
                    p.free = true;
                }
                p.tag = 0;
            }
        }
    }
}

} // namespace SolveSpace
