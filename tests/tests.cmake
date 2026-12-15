foreach(t codec_roundtrip codec_rejects_bad_structure codec_rejects_out_of_range
          startup_sequence_order shutdown_sequence_order precharge_failure_enters_safe_state
          bms_timeout_enters_safe_state safe_state_is_latched safe_state_cleared_by_key_cycle
          frozen_counter_detected out_of_range_pedal_never_reaches_torque
          brake_override_cancels_drive_torque overtemp_warning_derates_torque overtemp_derate_limits_full_pedal full_pedal_without_derate_reaches_max_torque regen_respects_battery_charge_limit
          fc_fault_enters_limp_mode hydrogen_low_enters_limp_mode fc_power_ramp_respected
          power_follower_is_charge_sustaining thermostat_stays_in_soc_band speed_tracking)
  add_test(NAME ${t} COMMAND vcu_tests ${t})
endforeach()
