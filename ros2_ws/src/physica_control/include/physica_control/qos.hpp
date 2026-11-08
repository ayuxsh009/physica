// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// QoS profiles from PLAN.md §5 "Topics and QoS". Keep in sync with
// physica_bringup/physica_bringup/qos.py.
#pragma once

#include <chrono>

#include <rclcpp/qos.hpp>

namespace physica_control {

// /physica/cmd/{manual,autonomy,external}: reliable, volatile, depth 10, deadline 200 ms.
inline rclcpp::QoS CommandQos() {
  rclcpp::QoS qos(rclcpp::KeepLast(10));
  qos.reliable().durability_volatile().deadline(std::chrono::milliseconds(200));
  return qos;
}

}  // namespace physica_control
