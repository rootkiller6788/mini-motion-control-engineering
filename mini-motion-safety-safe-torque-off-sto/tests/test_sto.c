#include <stdio.h>
#include <math.h>
#include <string.h>
#include "sto_core.h"
#include "sto_channel.h"
#include "sto_diagnostics.h"
#include "sto_edm.h"
#include "sto_safety_function.h"
#include "sto_timing.h"

#define EPS 1e-9
static int passed = 0, failed = 0;
#define T(n,c) do{ if(c){passed++;}else{printf("FAIL: %s\n",n);failed++;} }while(0)
#define TN(n,v,e,t) do{ if(fabs((v)-(e))<=(t)){passed++;}else{printf("FAIL: %s (got %e, exp %e)\n",n,v,e);failed++;} }while(0)

int main(void) {
    printf("=== STO Safety Test Suite ===\n\n");
    /* L1 */
    TN("SIL4 PFDmax", sto_sil_to_pfdavg_max(SIL_4), 1e-4, EPS);
    T("PFD->SIL4", sto_pfdavg_to_sil(5e-5) == SIL_4);
    /* L4 */
    TN("SFF", sto_compute_sff(5e-6,3e-6,2e-6), 0.8, EPS);
    /* L5 */
    double ldu=1e-6, t1=8760.0;
    TN("1oo1", sto_pfdavg_1oo1(ldu,t1), 4.38e-3, 1e-5);
    T("1oo2<1oo1", sto_pfdavg_1oo2(ldu,t1,0.05) < sto_pfdavg_1oo1(ldu,t1));
    /* L2 */
    STO_Params p; sto_params_init(&p);
    T("valid", sto_validate_parameters(&p));
    STO_SubsystemFailureRates r; sto_rates_init_typical(&r);
    STO_SafetyStatus s;
    T("compute", sto_compute_safety_status(&p,&r,&s)==0);
    /* L2 Channel */
    STO_Channel ch; sto_channel_init(&ch,0,"A");
    T("not safe", !sto_channel_is_safe(&ch));
    sto_channel_assert_sto(&ch); T("safe", sto_channel_is_safe(&ch));
    /* L2 Dual */
    STO_DualChannel dc; sto_dual_channel_init(&dc,STO_ARCH_1oo2);
    T("dc 2ch", dc.num_channels==2);
    /* L5 Safety func */
    STO_SafetyFunctionSpec sf; sto_sf_spec_init_sto(&sf);
    STO_SafetyVerification v;
    T("verify", sto_sf_verify(&sf,&r,2,8.0,&v)==0);
    T("SIL met", v.sil_met);
    /* L7 */
    sto_sf_siemens_sinamics_sto(&sf); T("Siemens", sf.required_sil==SIL_3);
    /* L5 EDM */
    STO_EDM_Config ec; memset(&ec,0,sizeof(ec));
    ec.contact_type=EDM_NORMALLY_CLOSED;
    ec.enable_on_sto_activation=true;
    STO_EDM_Contactor ect[2]; memset(ect,0,sizeof(ect));
    ect[0].b10d_cycles=1e6; ect[0].feedback_healthy=true;
    ect[1].b10d_cycles=1e6; ect[1].feedback_healthy=true;
    STO_EDM_System edm; sto_edm_init(&edm,&ec,ect,2);
    T("EDM ok", !sto_edm_is_faulted(&edm));
    /* L8 Markov */
    T("Markov>0", sto_pfdavg_1oo2_markov(1e-6,8760.0,8760.0,100.0)>0.0);
    /* L4 STR */
    T("STR", sto_str_1oo2(5e-6,3e-6,0.05)>sto_str_1oo1(5e-6));
    /* L8 Bayes */
    T("Bayes", sto_bayesian_update_failure_rate(1e-6,0.5,1000,0,8760.0)>0.0);
    /* L5 Timing */
    STO_TimingBudget tb; memset(&tb,0,sizeof(tb));
    tb.t_input_max_ms=2; tb.t_logic_max_ms=3; tb.t_power_max_ms=1;
    tb.t_specified_max_ms=10; sto_timing_compute_budget(&tb);
    T("timing", tb.meets_specification);
    /* Final */
    printf("\n=== %d passed, %d failed ===\n", passed, failed);
    return (failed==0)?0:1;
}
