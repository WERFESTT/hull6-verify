# Engineering Result Report

- job_id: job_a622c9584ba24959
- result_id: result_5382021cf9af51a0
- status: completed
- success: None
- physical_success: None
- result_outcome_class: diagnostic_digital_full_cycle_success
- failure_reason: None
- infrastructure_status: ok
- threshold_set_id: contact_slip_thresholds_v1
- contact_stats_status: attached
- precision_quality: {"affects_physical_success":false,"calibration_dataset_id":null,"diagnostic_displacement_limit_m":0.005,"first_target_exceeded_step":null,"first_target_exceeded_time_s":null,"max_relative_slip_speed_m_s":0.00030088805231663504,"max_relative_slip_speed_step":7468,"max_rotation_deg":0.005807162991295525,"max_target_met":true,"max_translation_m":4.289422263418746e-06,"max_translation_step":8089,"max_translation_time_s":16.178,"measurement_uncertainty_u95_m":null,"normalized_translation_ratio":0.00010723555658546864,"orientation_evaluation":"full_orientation","physics_step_count":1000,"policy_id":"grasp_precision_quality_v1","policy_status":"target_only_unqualified","precision_target_m":0.001,"quality_class":"at_or_below_target","reference_frame":"object_relative_to_palm","reference_phase":"pre_hold_after_lift","terminal_rotation_deg":0.005457137353188128,"terminal_target_met":true,"terminal_translation_m":3.8071339119384204e-06}

## Summary

The diagnostic digital experiment passed. This result is not qualified for release.

## Acceptance, revision 2

| Criterion | Verdict | Evidence |
| --- | --- | --- |
| all_three_allowed_pads_observed | passed | ASSESSMENT_INPUTS.json · measurements.all_three_allowed_pads_observed.pads, contact_policy · 1–12364 · ["hb_index_distal_pad","hb_middle_distal_pad","hb_thumb_distal_pad"] pads · required subset observed and count(observed intersect allowed) >= minimum_count · {"allowed":["hb_thumb_distal_pad","hb_index_distal_pad","hb_middle_distal_pad"],"forbidden":["hb_ring","hb_little"],"force_threshold_n":0.02,"minimum_count":3,"required":[]} pads |
| contact_formation_duration | passed | ASSESSMENT_INPUTS.json · measurements.contact_formation_duration.confirmed, measurements.contact_formation_duration.possible, measurements.contact_formation_duration.required_steps · 1–12364 · 5048 steps · longest contiguous interval >= required_steps · 250 steps |
| controller_action_count | passed | ASSESSMENT_INPUTS.json · measurements.controller_action_count.delivered, measurements.controller_action_count.expected · 1–12364 · 2473 calls · count of observed calls == expected · 2473 calls |
| final_mug_angular_speed | passed | ASSESSMENT_INPUTS.json · measurements.final_mug_angular_speed.value, measurements.final_mug_angular_speed.limit · 12364–12364 · 3.2693749171595547e-09 rad/s · norm(final_angular_velocity) <= limit · 0.1 rad/s |
| final_mug_linear_speed | passed | ASSESSMENT_INPUTS.json · measurements.final_mug_linear_speed.value, measurements.final_mug_linear_speed.limit · 12364–12364 · 4.622051525380011e-11 m/s · norm(final_velocity) <= limit · 0.01 m/s |
| final_receiving_support_contact | passed | ASSESSMENT_INPUTS.json · measurements.final_receiving_support_contact.points, measurements.final_receiving_support_contact.unknown_steps · 12364–12364 · 3 contacts · number of loaded contacts >0 · 0 contacts |
| final_robot_object_contact_absent | passed | ASSESSMENT_INPUTS.json · measurements.final_robot_object_contact_absent.points, measurements.final_robot_object_contact_absent.unknown_steps · 12364–12364 · 0 contacts · number of loaded contacts ==0 · 0 contacts |
| forbidden_contact_absent | passed | ASSESSMENT_INPUTS.json · measurements.forbidden_contact_absent.points, measurements.forbidden_contact_absent.unknown_steps · 1–12364 · 0 contacts · number of loaded contacts ==0 · 0 contacts |
| hold_three_pad_duration | passed | ASSESSMENT_INPUTS.json · measurements.hold_three_pad_duration.confirmed, measurements.hold_three_pad_duration.possible, measurements.hold_three_pad_duration.required_steps · 1–12364 · 1000 steps · longest contiguous interval >= required_steps · 1000 steps |
| mass_properties_readback | passed | ASSESSMENT_INPUTS.json · measurements.mass_properties_readback.errors, measurements.mass_properties_readback.tolerances · 0–0 · {"center_of_mass_component_m":8.692344032057431e-10,"mass_kg":1.0132789607375514e-08,"principal_axes_rotation_rad":2.906254164619129e-08,"principal_inertia_kg_m2":5.270063722982547e-12} kg, m, kg*m^2, rad · each absolute error <= matching tolerance · {"center_of_mass_component_m":9.685656063249209e-09,"mass_kg":2.8133392333984374e-08,"principal_axes_rotation_rad":3.814704541596492e-06,"principal_inertia_kg_m2":2.6185334313365e-10} kg, m, kg*m^2, rad |
| minimum_measured_lift_reached | passed | ASSESSMENT_INPUTS.json · measurements.minimum_measured_lift_reached.value, measurements.minimum_measured_lift_reached.limit · 1–12364 · 0.1022876501083374 m · max(z - initial_z) >= limit · 0.0999 m |
| minimum_transfer_horizontal_displacement | passed | ASSESSMENT_INPUTS.json · transfer.origin, transfer.rows[].xyz, transfer.rows[].pads, transfer.rows[].complete, transfer.rows[].support, transfer.rows[].forbidden, contact_policy, transfer.range · 8365–9364 · 0.226679459652997 m · max(dist_xy(position,pretransfer_origin)) during continuous confirmed TRANSFER grip >= limit · 0.22 m |
| physics_step_count | passed | ASSESSMENT_INPUTS.json · measurements.physics_step_count.measured, measurements.physics_step_count.expected · 1–12364 · 12364 steps · count of observed calls == expected · 12364 steps |
| placement_orientation_error | passed | ASSESSMENT_INPUTS.json · measurements.placement_orientation_error.value, measurements.placement_orientation_error.limit · 12364–12364 · 0.006640514551167787 rad · 2*acos(abs(dot(unit(q),unit(target_q)))) <= limit · 0.13962634015954636 rad |
| placement_position_error | passed | ASSESSMENT_INPUTS.json · measurements.placement_position_error.value, measurements.placement_position_error.limit · 12364–12364 · 0.0006557257694482351 m · norm(final_xyz - target_xyz) <= limit · 0.01 m |
| release_and_retreat_duration | passed | ASSESSMENT_INPUTS.json · measurements.release_and_retreat_duration.confirmed, measurements.release_and_retreat_duration.possible, measurements.release_and_retreat_duration.required_steps · 1–12364 · 1866 steps · longest contiguous interval >= required_steps · 500 steps |
| robot_support_contact_absent | passed | ASSESSMENT_INPUTS.json · measurements.robot_support_contact_absent.points, measurements.robot_support_contact_absent.unknown_steps · 1–12364 · 0 contacts · number of loaded contacts ==0 · 0 contacts |
| state_streams_finite | passed | ASSESSMENT_INPUTS.json · measurements.state_streams_finite.expected_samples, measurements.state_streams_finite.observed_effort_steps, measurements.state_streams_finite.observed_state_steps · 1–12364 · [2472,2472] samples · finite observed state and effort counts == expected samples · 2472 samples |
| support_load_transferred_to_three_pads | passed | ASSESSMENT_INPUTS.json · measurements.support_load_transferred_to_three_pads.confirmed, measurements.support_load_transferred_to_three_pads.possible, measurements.support_load_transferred_to_three_pads.required_steps · 1–12364 · 4032 steps · longest contiguous interval >= required_steps · 100 steps |

Full values, units, steps, comparisons and tolerances are in ASSESSMENT_V2.json.

## Recorded diagnostic result

- Object: object_4632a7acda5f48a6 (120 g)
- Acceptance criteria passed: 19/19
- Forbidden contact points in the run receipt: 0
- Contact violation in the event stream: none_recorded
- Cause status: not_applicable

## Limitations

- no physical transfer claim
- hold_success is not full_cycle_success
- kinematic_diagnostic is not product success
- hidden evaluator and threshold values are not included


## Recipient watermark

- Watermark ID: wm_dc128c5eaa0b0d221daeabd6
- Key ID: db89a3e792d263fb
- Measurement values were not modified.
