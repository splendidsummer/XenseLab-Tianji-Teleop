#include <api.h>
// Fixed-size arm/torso problem with 17 two-sided bounds and m-17 upper constraints.
int solve17(int m, double *H, double *f, double *A, double *ub, double *lb, double *out) {
    if (m<17 || m>512) return -100;
    int sense[512]={0};
    double lam[512];
    DAQPProblem p={17,m,17,H,f,A,ub,lb,sense,0,0,0};
    DAQPSettings settings;
    daqp_default_settings(&settings);
    settings.primal_tol=settings.dual_tol=1e-9;
    DAQPResult result={0};
    result.x=out;
    result.lam=lam;
    daqp_quadprog(&result,&p,&settings);
    return result.exitflag;
}
