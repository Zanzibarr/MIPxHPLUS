#include <limits>

#include "cli_descriptions.hpp"
#include "solver.hpp"
#include "utils.hpp"

// Exact fractional landmark separator, ported from v2.3.0 (get_violated_landmark): STATISTICS ONLY, it never posts a cut.
// MIP (min cut between the reached facts and the goal): min sum_a x*_a z_a
//   z_a >= sum_{p in pre(a)} y_p - |pre(a)| + 1 - y_q   for each action a and effect q in eff(a)
//   sum_{p in G} y_p <= |G| - 1
// Columns: z_a in [0, m), y_p in [m, m + n). The objective is replaced by the fractional point at each call.
// The MIP lives in its own CPLEX environment (one per thread, built lazily), so the main search model is untouched.
auto Solver::exact_lm_separation_(const std::vector<double>& actions_weights) -> ExactLmStatus {
    const auto m = static_cast<int>(inst_.m);
    const auto n = static_cast<int>(inst_.n);

    if (local_.exact_lm.env == nullptr) {
        int cpxerror = 0;
        local_.exact_lm.env = CPXopenCPLEX(&cpxerror);
        call_cplex(cpxerror);
        local_.exact_lm.lp = CPXcreateprob(local_.exact_lm.env, &cpxerror, "exact_lm_detection");
        call_cplex(cpxerror);
        auto* env = local_.exact_lm.env;
        auto* lp = local_.exact_lm.lp;
        // One thread: the thread count of the main search is not altered by this model
        call_cplex(CPXsetintparam(env, CPXPARAM_Threads, 1));
        call_cplex(CPXsetintparam(env, CPXPARAM_ScreenOutput, CPX_OFF));
        call_cplex(CPXsetintparam(env, CPX_PARAM_CLONELOG, 0));
        call_cplex(CPXsetdblparam(env, CPXPARAM_MIP_Tolerances_MIPGap, 0));
        call_cplex(CPXsetdblparam(env, CPXPARAM_MIP_Tolerances_Integrality, constants::epsilon));
        call_cplex(CPXsetdblparam(env, CPXPARAM_MIP_Limits_TreeMemory, 12000));
        call_cplex(CPXsetdblparam(env, CPXPARAM_WorkMem, 4050));
        call_cplex(CPXsetintparam(env, CPXPARAM_MIP_Strategy_File, 3));
        call_cplex(CPXsetterminate(env, &GLOBAL_TERMINATE_CONDITION));
        call_cplex(CPXsetintparam(env, CPXPARAM_RandomSeed, params_.get<cli_desc::seed, int>()));

        const auto ncols = static_cast<size_t>(m + n);
        std::vector<double> objs(ncols, 0.0);
        std::vector<double> lbs(ncols, 0.0);
        std::vector<double> ubs(ncols, 1.0);
        std::vector<char> types(ncols, 'B');
        call_cplex(CPXnewcols(env, lp, static_cast<int>(ncols), objs.data(), lbs.data(), ubs.data(), types.data(), nullptr));

        std::vector<int> ind(inst_.n + 1);
        std::vector<double> val(inst_.n + 1);
        constexpr char sense{'L'};
        constexpr int begin{0};
        for (unsigned int act_i = 0; act_i < inst_.m; ++act_i) {
            const auto& act = inst_.actions[act_i];
            int nnz{0};
            ind[nnz] = static_cast<int>(act_i);
            val[nnz++] = -1;
            const double rhs{static_cast<double>(act.pre_sparse.size()) - 1};
            for (const auto p : act.pre_sparse) {
                ind[nnz] = m + static_cast<int>(p);
                val[nnz++] = 1;
            }
            for (const auto q : act.eff_sparse) {
                ind[nnz] = m + static_cast<int>(q);
                val[nnz] = -1;
                call_cplex(CPXaddrows(env, lp, 0, 1, nnz + 1, &rhs, &sense, &begin, ind.data(), val.data(), nullptr, nullptr));
            }
        }
        int nnz{0};
        for (const auto p : global_.goal_sparse) {
            ind[nnz] = m + static_cast<int>(p);
            val[nnz++] = 1;
        }
        const double rhs{static_cast<double>(global_.goal_sparse.size()) - 1};
        call_cplex(CPXaddrows(env, lp, 0, 1, nnz, &rhs, &sense, &begin, ind.data(), val.data(), nullptr, nullptr));
    }

    auto* env = local_.exact_lm.env;
    auto* lp = local_.exact_lm.lp;

    // Time limit: the same global limit of the main search (INT_MAX means none). No exception here: we are inside a CPLEX callback
    if (const int total_tl = params_.get<cli_desc::time_limit, int>(); total_tl < std::numeric_limits<int>::max()) {
        const double remaining = static_cast<double>(total_tl) - elapsed_seconds_();
        if (remaining <= 0) {
            return ExactLmStatus::LIMIT;
        }
        call_cplex(CPXsetdblparam(env, CPXPARAM_TimeLimit, remaining));
    } else {
        call_cplex(CPXsetdblparam(env, CPXPARAM_TimeLimit, 1e75));
    }

    // Adapt the objective to the current fractional point
    std::vector<int> obj_ind(inst_.m);
    std::iota(obj_ind.begin(), obj_ind.end(), 0);
    call_cplex(CPXchgobj(env, lp, m, obj_ind.data(), actions_weights.data()));
    call_cplex(CPXmipopt(env, lp));

    const int status = CPXgetstat(env, lp);
    if (status != CPXMIP_OPTIMAL && status != CPXMIP_OPTIMAL_TOL) {
        return ExactLmStatus::LIMIT;
    }

    double cutval{constants::infeas_bound};
    call_cplex(CPXgetobjval(env, lp, &cutval));
    if (is_gr_or_eq_double(cutval, 1)) {
        return ExactLmStatus::NOT_FOUND;
    }

    // Same acceptance test as lmcut_relax_separation_: a landmark with x*(L) >= 1 - lm_relax_violation is discarded there by design,
    // so it is not a separation failure of LM-Cut
    if (is_gr_or_eq_double(cutval, 1 - constants::lm_relax_violation)) {
        return ExactLmStatus::WEAK;
    }

    return ExactLmStatus::FOUND;
}
