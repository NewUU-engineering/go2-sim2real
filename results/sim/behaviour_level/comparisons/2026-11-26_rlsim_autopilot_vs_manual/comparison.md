# Run comparison

|                                | 2026-11-26_rlsim_L1_run1     | 2026-11-26_rlsim_L1_run2     | 2026-11-26_rlsim_L1_run3     | 2026-11-26_rlsim_L1_manual1   |
|:-------------------------------|:-----------------------------|:-----------------------------|:-----------------------------|:------------------------------|
| duration_s                     | 38.4                         | 38.2                         | 38.7                         | 37.8                          |
| has_dds_log                    | False                        | False                        | False                        | False                         |
| torque_source                  | tau_cal (computed PD torque) | tau_cal (computed PD torque) | tau_cal (computed PD torque) | tau_cal (computed PD torque)  |
| joint_tracking_rmse_rad        | 0.135                        | 0.146                        | 0.135                        | 0.139                         |
| joint_tracking_rmse_moving_rad | 0.135                        | 0.156                        | 0.133                        | 0.137                         |
| torque_rms_Nm                  | 5.286                        | 5.89                         | 5.203                        | 5.345                         |
| torque_peak_Nm                 | 21.164                       | 33.5                         | 21.503                       | 22.614                        |
| mech_power_moving_W            | 13.417                       | 32.295                       | 13.524                       | 13.9                          |
| stride_freq_Hz                 | 0.891                        | 0.852                        | 0.848                        | 0.976                         |

Same command timetable in every run is required for a fair comparison.
