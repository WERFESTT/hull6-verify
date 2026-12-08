# Engineering Result Report

- job_id: job_fbed70c99bbb44ba
- result_id: result_2333f9b212134a84
- status: completed
- success: None
- physical_success: None
- result_outcome_class: physics_fail
- failure_reason: diagnostic_acceptance_failed:contact_formation_duration,final_mug_angular_speed,final_mug_linear_speed,final_receiving_support_contact,forbidden_contact_absent,hold_three_pad_duration,minimum_measured_lift_reached,placement_orientation_error,placement_position_error,release_and_retreat_duration,support_load_transferred_to_three_pads
- infrastructure_status: ok
- threshold_set_id: contact_slip_thresholds_v1
- contact_stats_status: attached
- precision_quality: {"affects_physical_success":false,"calibration_dataset_id":null,"diagnostic_displacement_limit_m":0.005,"first_target_exceeded_step":7365,"first_target_exceeded_time_s":14.73,"max_relative_slip_speed_m_s":31.148681292075413,"max_relative_slip_speed_step":8364,"max_rotation_deg":179.94178205688235,"max_target_met":false,"max_translation_m":42.26790438186147,"max_translation_step":8364,"max_translation_time_s":16.728,"measurement_uncertainty_u95_m":null,"normalized_translation_ratio":361.31355041596686,"orientation_evaluation":"full_orientation","physics_step_count":1000,"policy_id":"grasp_precision_quality_v1","policy_status":"target_only_unqualified","precision_target_m":0.001,"quality_class":"migration_limit_exceeded","reference_frame":"object_relative_to_palm","reference_phase":"pre_hold_after_lift","terminal_rotation_deg":100.39992438473584,"terminal_target_met":false,"terminal_translation_m":42.26790438186147}

## Summary

The diagnostic digital experiment failed. This result is not qualified for release.

## Acceptance, revision 2

| Criterion | Verdict | Evidence |
| --- | --- | --- |
| all_three_allowed_pads_observed | passed | ASSESSMENT_INPUTS.json · measurements.all_three_allowed_pads_observed.pads, contact_policy · 1–12364 · ["hb_index_distal_pad","hb_middle_distal_pad","hb_thumb_distal_pad"] pads · required subset observed and count(observed intersect allowed) >= minimum_count · {"allowed":["hb_thumb_distal_pad","hb_index_distal_pad","hb_middle_distal_pad"],"forbidden":["hb_ring","hb_little"],"force_threshold_n":0.02,"minimum_count":3,"required":[]} pads |
| contact_formation_duration | violated | ASSESSMENT_INPUTS.json · measurements.contact_formation_duration.confirmed, measurements.contact_formation_duration.possible, measurements.contact_formation_duration.required_steps · 1–12364 · 0 steps · longest contiguous interval >= required_steps · 250 steps |
| controller_action_count | passed | ASSESSMENT_INPUTS.json · measurements.controller_action_count.delivered, measurements.controller_action_count.expected · 1–12364 · 2473 calls · count of observed calls == expected · 2473 calls |
| final_mug_angular_speed | violated | ASSESSMENT_INPUTS.json · measurements.final_mug_angular_speed.value, measurements.final_mug_angular_speed.limit · 12364–12364 · 8.065277703829674 rad/s · norm(final_angular_velocity) <= limit · 0.1 rad/s |
| final_mug_linear_speed | violated | ASSESSMENT_INPUTS.json · measurements.final_mug_linear_speed.value, measurements.final_mug_linear_speed.limit · 12364–12364 · 109.41508501999182 m/s · norm(final_velocity) <= limit · 0.01 m/s |
| final_receiving_support_contact | violated | ASSESSMENT_INPUTS.json · measurements.final_receiving_support_contact.points, measurements.final_receiving_support_contact.unknown_steps · 12364–12364 · 0 contacts · number of loaded contacts >0 · 0 contacts |
| final_robot_object_contact_absent | passed | ASSESSMENT_INPUTS.json · measurements.final_robot_object_contact_absent.points, measurements.final_robot_object_contact_absent.unknown_steps · 12364–12364 · 0 contacts · number of loaded contacts ==0 · 0 contacts |
| forbidden_contact_absent | violated | ASSESSMENT_INPUTS.json · measurements.forbidden_contact_absent.points, measurements.forbidden_contact_absent.unknown_steps · 1–12364 · 14357 contacts · number of loaded contacts ==0 · 0 contacts |
| hold_three_pad_duration | violated | ASSESSMENT_INPUTS.json · measurements.hold_three_pad_duration.confirmed, measurements.hold_three_pad_duration.possible, measurements.hold_three_pad_duration.required_steps · 1–12364 · 0 steps · longest contiguous interval >= required_steps · 1000 steps |
| mass_properties_readback | passed | ASSESSMENT_INPUTS.json · measurements.mass_properties_readback.errors, measurements.mass_properties_readback.tolerances · 0–0 · {"center_of_mass_component_m":9.66049656936363e-10,"mass_kg":7.152557435219364e-10,"principal_axes_rotation_rad":0.0,"principal_inertia_kg_m2":1.4726533970684137e-11} kg, m, kg*m^2, rad · each absolute error <= matching tolerance · {"center_of_mass_component_m":9.685656063249209e-09,"mass_kg":2.8133392333984374e-08,"principal_axes_rotation_rad":3.814704541596492e-06,"principal_inertia_kg_m2":2.6185334313365e-10} kg, m, kg*m^2, rad |
| minimum_measured_lift_reached | violated | ASSESSMENT_INPUTS.json · measurements.minimum_measured_lift_reached.value, measurements.minimum_measured_lift_reached.limit · 1–12364 · 0.006544753909111023 m · max(z - initial_z) >= limit · 0.0999 m |
| minimum_transfer_horizontal_displacement | violated | ASSESSMENT_INPUTS.json · transfer.origin, transfer.rows[].xyz, transfer.rows[].pads, transfer.rows[].complete, transfer.rows[].support, transfer.rows[].forbidden, contact_policy, transfer.range · 8365–9364 · null m · max(dist_xy(position,pretransfer_origin)) during continuous confirmed TRANSFER grip >= limit · 0.22 m |
| physics_step_count | passed | ASSESSMENT_INPUTS.json · measurements.physics_step_count.measured, measurements.physics_step_count.expected · 1–12364 · 12364 steps · count of observed calls == expected · 12364 steps |
| placement_orientation_error | violated | ASSESSMENT_INPUTS.json · measurements.placement_orientation_error.value, measurements.placement_orientation_error.limit · 12364–12364 · 2.597662729113804 rad · 2*acos(abs(dot(unit(q),unit(target_q)))) <= limit · 0.13962634015954636 rad |
| placement_position_error | violated | ASSESSMENT_INPUTS.json · measurements.placement_position_error.value, measurements.placement_position_error.limit · 12364–12364 · 610.4085430439011 m · norm(final_xyz - target_xyz) <= limit · 0.01 m |
| release_and_retreat_duration | violated | ASSESSMENT_INPUTS.json · measurements.release_and_retreat_duration.confirmed, measurements.release_and_retreat_duration.possible, measurements.release_and_retreat_duration.required_steps · 1–12364 · 0 steps · longest contiguous interval >= required_steps · 500 steps |
| robot_support_contact_absent | passed | ASSESSMENT_INPUTS.json · measurements.robot_support_contact_absent.points, measurements.robot_support_contact_absent.unknown_steps · 1–12364 · 0 contacts · number of loaded contacts ==0 · 0 contacts |
| state_streams_finite | passed | ASSESSMENT_INPUTS.json · measurements.state_streams_finite.expected_samples, measurements.state_streams_finite.observed_effort_steps, measurements.state_streams_finite.observed_state_steps · 1–12364 · [2472,2472] samples · finite observed state and effort counts == expected samples · 2472 samples |
| support_load_transferred_to_three_pads | violated | ASSESSMENT_INPUTS.json · measurements.support_load_transferred_to_three_pads.confirmed, measurements.support_load_transferred_to_three_pads.possible, measurements.support_load_transferred_to_three_pads.required_steps · 1–12364 · 0 steps · longest contiguous interval >= required_steps · 100 steps |

Full values, units, steps, comparisons and tolerances are in ASSESSMENT_V2.json.

## Recorded diagnostic result

- Object: object_b36e80afdd514ddd (118 g)
- Acceptance criteria passed: 8/19
- Forbidden contact points in the run receipt: 14357
- Contact violation in the event stream: recorded
- Cause status: C0_not_established
- First confirmed contact violation at step 2185: hb_palm_link_collision / HandleHook

## Limitations

- no physical transfer claim
- hold_success is not full_cycle_success
- kinematic_diagnostic is not product success
- hidden evaluator and threshold values are not included


## Recipient watermark

- Watermark ID: wm_f798fbe0c11de9385fd137ad
- Key ID: db89a3e792d263fb
- Measurement values were not modified.
