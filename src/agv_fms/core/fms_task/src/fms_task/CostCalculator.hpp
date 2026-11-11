/*
 * Copyright (C) 2021 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/

#ifndef SRC__FMS_TASK__COSTCALCULATOR_HPP
#define SRC__FMS_TASK__COSTCALCULATOR_HPP

#include "internal_task_planning.hpp"

#include <fms_traffic/Time.hpp>

namespace fms_task {

class CostCalculator
{
public:

  /// Compute the total cost of a node while factoring in the prioritization scheme
  virtual double compute_cost(
    const Node& n,
    fms_traffic::Time time_now,
    bool check_priority) const = 0;

  /// Compute the cost of assignments
  virtual double compute_cost(
    fms_task::TaskPlanner::Assignments assignments) const = 0;

  virtual ~CostCalculator() = default;
};

} // namespace fms_task

#endif // SRC__FMS_TASK__COSTCALCULATOR_HPP
