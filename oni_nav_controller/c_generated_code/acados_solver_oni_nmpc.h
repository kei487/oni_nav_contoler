/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * The 2-Clause BSD License
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice,
 * this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice,
 * this list of conditions and the following disclaimer in the documentation
 * and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.;
 */

#ifndef ACADOS_SOLVER_oni_nmpc_H_
#define ACADOS_SOLVER_oni_nmpc_H_

#include "acados/utils/types.h"

#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"

#define ONI_NMPC_NX     6
#define ONI_NMPC_NZ     0
#define ONI_NMPC_NU     3
#define ONI_NMPC_NP     40
#define ONI_NMPC_NBX    1
#define ONI_NMPC_NBX0   6
#define ONI_NMPC_NBU    3
#define ONI_NMPC_NSBX   0
#define ONI_NMPC_NSBU   0
#define ONI_NMPC_NSH    16
#define ONI_NMPC_NSH0   0
#define ONI_NMPC_NSG    0
#define ONI_NMPC_NSPHI  0
#define ONI_NMPC_NSHN   16
#define ONI_NMPC_NSGN   0
#define ONI_NMPC_NSPHIN 0
#define ONI_NMPC_NSPHI0 0
#define ONI_NMPC_NSBXN  0
#define ONI_NMPC_NS     16
#define ONI_NMPC_NS0    0
#define ONI_NMPC_NSN    16
#define ONI_NMPC_NG     0
#define ONI_NMPC_NBXN   1
#define ONI_NMPC_NGN    0
#define ONI_NMPC_NY0    0
#define ONI_NMPC_NY     0
#define ONI_NMPC_NYN    0
#define ONI_NMPC_N      20
#define ONI_NMPC_NH     17
#define ONI_NMPC_NHN    17
#define ONI_NMPC_NH0    0
#define ONI_NMPC_NPHI0  0
#define ONI_NMPC_NPHI   0
#define ONI_NMPC_NPHIN  0
#define ONI_NMPC_NR     0

#ifdef __cplusplus
extern "C" {
#endif


// ** capsule for solver data **
typedef struct oni_nmpc_solver_capsule
{
    // acados objects
    ocp_nlp_in *nlp_in;
    ocp_nlp_out *nlp_out;
    ocp_nlp_out *sens_out;
    ocp_nlp_solver *nlp_solver;
    void *nlp_opts;
    ocp_nlp_plan_t *nlp_solver_plan;
    ocp_nlp_config *nlp_config;
    ocp_nlp_dims *nlp_dims;

    // number of expected runtime parameters
    unsigned int nlp_np;

    /* external functions */
    // dynamics

    external_function_external_param_casadi *forw_vde_casadi;
    external_function_external_param_casadi *expl_ode_fun;

    external_function_external_param_casadi *hess_vde_casadi;



    // cost

    external_function_external_param_casadi *ext_cost_fun;
    external_function_external_param_casadi *ext_cost_fun_jac;
    external_function_external_param_casadi *ext_cost_fun_jac_hess;





    external_function_external_param_casadi ext_cost_0_fun;
    external_function_external_param_casadi ext_cost_0_fun_jac;
    external_function_external_param_casadi ext_cost_0_fun_jac_hess;




    external_function_external_param_casadi ext_cost_e_fun;
    external_function_external_param_casadi ext_cost_e_fun_jac;
    external_function_external_param_casadi ext_cost_e_fun_jac_hess;



    // constraints
    external_function_external_param_casadi *nl_constr_h_fun_jac;
    external_function_external_param_casadi *nl_constr_h_fun;
    external_function_external_param_casadi *nl_constr_h_fun_jac_hess;






    external_function_external_param_casadi nl_constr_h_e_fun_jac;
    external_function_external_param_casadi nl_constr_h_e_fun;
    external_function_external_param_casadi nl_constr_h_e_fun_jac_hess;

} oni_nmpc_solver_capsule;

ACADOS_SYMBOL_EXPORT oni_nmpc_solver_capsule * oni_nmpc_acados_create_capsule(void);
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_free_capsule(oni_nmpc_solver_capsule *capsule);

ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_create(oni_nmpc_solver_capsule * capsule);

ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_reset(oni_nmpc_solver_capsule* capsule, int reset_qp_solver_mem);

/**
 * Generic version of oni_nmpc_acados_create which allows to use a different number of shooting intervals than
 * the number used for code generation. If new_time_steps=NULL and n_time_steps matches the number used for code
 * generation, the time-steps from code generation is used.
 */
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_create_with_discretization(oni_nmpc_solver_capsule * capsule, int n_time_steps, double* new_time_steps);
/**
 * Update the time step vector. Number N must be identical to the currently set number of shooting nodes in the
 * nlp_solver_plan. Returns 0 if no error occurred and a otherwise a value other than 0.
 */
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_update_time_steps(oni_nmpc_solver_capsule * capsule, int N, double* new_time_steps);
/**
 * This function is used for updating an already initialized solver with a different number of qp_cond_N.
 */
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_update_qp_solver_cond_N(oni_nmpc_solver_capsule * capsule, int qp_solver_cond_N);
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_update_params(oni_nmpc_solver_capsule * capsule, int stage, double *value, int np);
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_update_params_sparse(oni_nmpc_solver_capsule * capsule, int stage, int *idx, double *p, int n_update);

ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_solve(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void oni_nmpc_acados_batch_solve(oni_nmpc_solver_capsule ** capsules, int N_batch);
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_free(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void oni_nmpc_acados_print_stats(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int oni_nmpc_acados_custom_update(oni_nmpc_solver_capsule* capsule, double* data, int data_len);


ACADOS_SYMBOL_EXPORT ocp_nlp_in *oni_nmpc_acados_get_nlp_in(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *oni_nmpc_acados_get_nlp_out(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *oni_nmpc_acados_get_sens_out(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_solver *oni_nmpc_acados_get_nlp_solver(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_config *oni_nmpc_acados_get_nlp_config(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void *oni_nmpc_acados_get_nlp_opts(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_dims *oni_nmpc_acados_get_nlp_dims(oni_nmpc_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_plan_t *oni_nmpc_acados_get_nlp_plan(oni_nmpc_solver_capsule * capsule);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // ACADOS_SOLVER_oni_nmpc_H_
