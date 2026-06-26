import os

extra = (
    "\n/*===========================================================================\n"
    " * L5: CCF Assessment - IEC 61508-6 Annex D Checklist Method\n"
    " *===========================================================================*/\n\n"
    "void sto_ccf_assess(const STO_CCF_Assessment *assess, double *beta_out) {\n"
    "    if (!assess || !beta_out) return;\n"
    "    int total = assess->separation_score + assess->diversity_score +\n"
    "                assess->complexity_score + assess->analysis_score +\n"
    "                assess->procedures_score + assess->competence_score +\n"
    "                assess->environmental_control_score +\n"
    "                assess->environmental_testing_score;\n"
    "    int max_score = assess->max_possible_score > 0 ?\n"
    "                    assess->max_possible_score : 40;\n"
    "    double score_ratio = (double)total / (double)max_score;\n"
    "    double beta_intr = assess->beta_intrinsic > 0.0 ?\n"
    "                       assess->beta_intrinsic : 0.10;\n"
    "    double beta;\n"
    "    if (score_ratio >= 0.85)      beta = 0.005;\n"
    "    else if (score_ratio >= 0.70) beta = 0.01;\n"
    "    else if (score_ratio >= 0.55) beta = 0.02;\n"
    "    else if (score_ratio >= 0.40) beta = 0.05;\n"
    "    else if (score_ratio >= 0.25) beta = 0.07;\n"
    "    else                          beta = 0.10;\n"
    "    if (beta > beta_intr) beta = beta_intr;\n"
    "    *beta_out = beta;\n"
    "}\n\n"
)

with open('src/sto_core.c', 'a') as f:
    f.write(extra)
print(f'Appended {len(extra)} chars to sto_core.c')
