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


// standard
#include <stdio.h>
#include <stdlib.h>
// acados
#include "acados/utils/print.h"
#include "acados/utils/math.h"
#include "acados_c/sim_interface.h"
#include "acados_sim_solver_oni_nmpc.h"

#define NX     ONI_NMPC_NX
#define NZ     ONI_NMPC_NZ
#define NU     ONI_NMPC_NU
#define NP     ONI_NMPC_NP


int main()
{
    int status = 0;
    oni_nmpc_sim_solver_capsule *capsule = oni_nmpc_acados_sim_solver_create_capsule();
    status = oni_nmpc_acados_sim_create(capsule);

    if (status)
    {
        printf("acados_create() returned status %d. Exiting.\n", status);
        exit(1);
    }

    sim_config *acados_sim_config = oni_nmpc_acados_get_sim_config(capsule);
    sim_in *acados_sim_in = oni_nmpc_acados_get_sim_in(capsule);
    sim_out *acados_sim_out = oni_nmpc_acados_get_sim_out(capsule);
    void *acados_sim_dims = oni_nmpc_acados_get_sim_dims(capsule);

    // initial condition
    double x_current[NX];
    x_current[0] = 0.0;
    x_current[1] = 0.0;
    x_current[2] = 0.0;
    x_current[3] = 0.0;
    x_current[4] = 0.0;
    x_current[5] = 0.0;

  
    x_current[0] = 0;
    x_current[1] = 0;
    x_current[2] = 0;
    x_current[3] = 0;
    x_current[4] = 0;
    x_current[5] = 0;
    
  


    // initial value for control input
    double u0[NU];
    u0[0] = 0.0;
    u0[1] = 0.0;
    u0[2] = 0.0;
    // set parameters
    double p[NP];
    p[0] = 0;
    p[1] = 0;
    p[2] = 0;
    p[3] = 0;
    p[4] = 0;
    p[5] = 0.55;
    p[6] = 300;
    p[7] = 100;
    p[8] = 1000;
    p[9] = 1000;
    p[10] = 1000;
    p[11] = 1000;
    p[12] = 1000;
    p[13] = 1000;
    p[14] = 1000;
    p[15] = 1000;
    p[16] = 1000;
    p[17] = 1000;
    p[18] = 1000;
    p[19] = 1000;
    p[20] = 1000;
    p[21] = 1000;
    p[22] = 1000;
    p[23] = 1000;
    p[24] = 1000;
    p[25] = 1000;
    p[26] = 1000;
    p[27] = 1000;
    p[28] = 1000;
    p[29] = 1000;
    p[30] = 1000;
    p[31] = 1000;
    p[32] = 1000;
    p[33] = 1000;
    p[34] = 1000;
    p[35] = 1000;
    p[36] = 1000;
    p[37] = 1000;
    p[38] = 1000;
    p[39] = 1000;

    oni_nmpc_acados_sim_update_params(capsule, p, NP);
  

  


    int n_sim_steps = 3;
    // solve ocp in loop
    for (int ii = 0; ii < n_sim_steps; ii++)
    {
        // set inputs
        sim_in_set(acados_sim_config, acados_sim_dims,
            acados_sim_in, "x", x_current);
        sim_in_set(acados_sim_config, acados_sim_dims,
            acados_sim_in, "u", u0);

        // solve
        status = oni_nmpc_acados_sim_solve(capsule);
        if (status != ACADOS_SUCCESS)
        {
            printf("acados_solve() failed with status %d.\n", status);
        }

        // get outputs
        sim_out_get(acados_sim_config, acados_sim_dims,
               acados_sim_out, "x", x_current);

    

        // print solution
        printf("\nx_current, %d\n", ii);
        for (int jj = 0; jj < NX; jj++)
        {
            printf("%e\n", x_current[jj]);
        }
    }

    printf("\nPerformed %d simulation steps with acados integrator successfully.\n\n", n_sim_steps);

    // free solver
    status = oni_nmpc_acados_sim_free(capsule);
    if (status) {
        printf("oni_nmpc_acados_sim_free() returned status %d. \n", status);
    }

    oni_nmpc_acados_sim_solver_free_capsule(capsule);

    return status;
}
