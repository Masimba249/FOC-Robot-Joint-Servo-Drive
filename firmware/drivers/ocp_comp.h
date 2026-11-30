/**
 * @file ocp_comp.h
 * @brief Hardware over-current protection: COMP1/2/4 with DAC3 thresholds
 *        wired to the TIM1 break input (no software in the trip path).
 */
#ifndef OCP_COMP_H
#define OCP_COMP_H

/** Configure DAC3 + comparators for a trip at |i| > trip_amps. */
void ocp_init(float trip_amps);

#endif /* OCP_COMP_H */
