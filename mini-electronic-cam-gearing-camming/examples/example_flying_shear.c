/**
 * @file example_flying_shear.c
 * @brief Flying Shear Electronic Cam — L6 Canonical Problem
 *
 * Knowledge Level: L6 — Canonical Engineering Problem
 *
 * The flying shear is a classic electronic cam application where
 * a cutting tool (slave) must synchronize with moving material
 * (master) during the cut, then return to start position.
 *
 * Cam profile:
 *   - Sync zone: slave matches master velocity (ratio = 1:1)
 *   - Return zone: slave returns to start (ratio ramps to negative, then zero)
 *
 * This replaces mechanical flying shear linkages with programmable
 * electronic camming for flexible cutoff length.
 *
 * @see PLCOpen Application Note: Flying Saw
 * @see Siemens Simotion Flying Shear Application
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "ecam_types.h"
#include "ecam_profile.h"
#include "ecam_camming.h"
#include "ecam_sync.h"

int main(void)
{
    printf("=== Flying Shear Electronic Cam Example ===\n\n");

    /* Flying shear parameters */
    double cutoff_length = 500.0;   /* mm of material per cut */
    double sync_length = 100.0;     /* mm of synchronized motion per cut */
    double return_length = 400.0;   /* mm for return stroke */
    double master_cycle = cutoff_length + sync_length;

    printf("Cutoff length: %.1f mm\n", cutoff_length);
    printf("Sync length:   %.1f mm\n", sync_length);
    printf("Master cycle:  %.1f mm\n", master_cycle);

    /* Build flying shear cam table:
     *   Master 0..100:    Slave follows 1:1 (sync zone)
     *   Master 100..500:  Slave returns to 0 (return zone)
     */
    ecam_table_t shear_cam;
    ecam_table_init(&shear_cam, 1, 0, master_cycle);

    int N = 50;
    for (int i = 0; i <= N; i++) {
        double m = (double)i * master_cycle / (double)N;
        double s;
        if (m <= sync_length) {
            /* Sync zone: slave = master */
            s = m;
        } else {
            /* Return zone: polynomial return to zero */
            double x = (m - sync_length) / return_length;
            /* 3-4-5 polynomial for smooth return */
            double poly = 10.0*x*x*x - 15.0*x*x*x*x + 6.0*x*x*x*x*x;
            s = sync_length * (1.0 - poly);
        }
        ecam_table_add_point(&shear_cam, m, s, 0.0, 0.0);
    }

    printf("Cam table built: %u points\n", ecam_table_size(&shear_cam));

    /* Simulate flying shear operation for 5 cycles */
    printf("\nSimulating 5 cutting cycles:\n");
    printf("  Master(mm)  Slave(mm)   Zone\n");
    printf("  ----------  ---------   ----\n");

    double dt = 0.001;  /* 1 ms servo cycle */
    double master_vel = 1000.0;  /* mm/s line speed */
    double master_pos = 0.0;

    for (int cycle = 0; cycle < 5; cycle++) {
        for (double m = 0; m < master_cycle; m += master_vel * dt) {
            master_pos += master_vel * dt;
            double m_mod = fmod(master_pos, master_cycle);

            double s, v;
            ecam_table_eval(&shear_cam, m_mod, &s, &v, NULL);

            const char *zone = (m_mod <= sync_length) ? "SYNC" : "RETURN";

            /* Print every 50mm */
            if (fmod(m_mod, 50.0) < master_vel * dt * 1.1) {
                printf("  %10.1f  %9.1f   %s\n", m_mod, s, zone);
            }
        }
    }

    /* Max kinematics */
    double v_max, a_max;
    ecam_table_kinematics_max(&shear_cam, master_vel, &v_max, &a_max, NULL);
    printf("\nKinematics at %.0f mm/s line speed:\n", master_vel);
    printf("  Max slave velocity:     %.1f mm/s\n", v_max);
    printf("  Max slave acceleration: %.1f mm/s^2\n", a_max);

    return 0;
}
