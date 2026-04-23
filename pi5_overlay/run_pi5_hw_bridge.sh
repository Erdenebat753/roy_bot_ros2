#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /home/pi5/ros2_ws/install/setup.bash

ARGS=(
  "i2c_bus:=${PI5_HW_BRIDGE_I2C_BUS:--1}"
  "i2c_bus_name_contains:=${PI5_HW_BRIDGE_I2C_BUS_NAME_CONTAINS:-CH341 I2C USB}"
  "poll_rate_hz:=${PI5_HW_BRIDGE_POLL_RATE_HZ:-20.0}"
  "enable_aux_sensors:=${PI5_HW_BRIDGE_ENABLE_AUX_SENSORS:-true}"
  "aux_reconnect_period_sec:=${PI5_HW_BRIDGE_AUX_RECONNECT_PERIOD_SEC:-2.0}"
  "aux_read_retries:=${PI5_HW_BRIDGE_AUX_READ_RETRIES:-4}"
  "imu_read_retries:=${PI5_HW_BRIDGE_IMU_READ_RETRIES:-4}"
  "bumper_activate_samples:=${PI5_HW_BRIDGE_BUMPER_ACTIVATE_SAMPLES:-2}"
  "bumper_release_samples:=${PI5_HW_BRIDGE_BUMPER_RELEASE_SAMPLES:-2}"
  "battery_min_voltage_v:=${PI5_HW_BRIDGE_BATTERY_MIN_VOLTAGE_V:-10.0}"
  "battery_max_voltage_v:=${PI5_HW_BRIDGE_BATTERY_MAX_VOLTAGE_V:-17.2}"
  "battery_percentage_empty_voltage_v:=${PI5_HW_BRIDGE_BATTERY_PERCENTAGE_EMPTY_VOLTAGE_V:-12.2}"
  "battery_percentage_full_voltage_v:=${PI5_HW_BRIDGE_BATTERY_PERCENTAGE_FULL_VOLTAGE_V:-16.4}"
  "battery_charge_connected_voltage_v:=${PI5_HW_BRIDGE_BATTERY_CHARGE_CONNECTED_VOLTAGE_V:-15.8}"
  "battery_charge_trend_window_sec:=${PI5_HW_BRIDGE_BATTERY_CHARGE_TREND_WINDOW_SEC:-4.0}"
  "battery_charge_rise_threshold_v:=${PI5_HW_BRIDGE_BATTERY_CHARGE_RISE_THRESHOLD_V:-0.5}"
  "battery_charge_drop_threshold_v:=${PI5_HW_BRIDGE_BATTERY_CHARGE_DROP_THRESHOLD_V:-0.5}"
  "battery_invalid_hold_sec:=${PI5_HW_BRIDGE_BATTERY_INVALID_HOLD_SEC:-1.0}"
  "battery_transition_delta_v:=${PI5_HW_BRIDGE_BATTERY_TRANSITION_DELTA_V:-0.8}"
  "battery_transition_confirm_samples:=${PI5_HW_BRIDGE_BATTERY_TRANSITION_CONFIRM_SAMPLES:-3}"
  "battery_transition_tolerance_v:=${PI5_HW_BRIDGE_BATTERY_TRANSITION_TOLERANCE_V:-0.25}"
  "battery_shutdown_voltage_v:=${PI5_HW_BRIDGE_BATTERY_SHUTDOWN_VOLTAGE_V:-12.2}"
  "battery_shutdown_confirm_sec:=${PI5_HW_BRIDGE_BATTERY_SHUTDOWN_CONFIRM_SEC:-3.0}"
  "battery_stale_timeout_sec:=${PI5_HW_BRIDGE_BATTERY_STALE_TIMEOUT_SEC:-5.0}"
  "battery_shutdown_enabled:=${PI5_HW_BRIDGE_BATTERY_SHUTDOWN_ENABLED:-true}"
  "battery_shutdown_command:=${PI5_HW_BRIDGE_BATTERY_SHUTDOWN_COMMAND:-sudo -n /usr/local/bin/pi5-safe-shutdown}"
)

exec ros2 launch pi3_hw_bridge pi3_hw_bridge.launch.py "${ARGS[@]}" "$@"
