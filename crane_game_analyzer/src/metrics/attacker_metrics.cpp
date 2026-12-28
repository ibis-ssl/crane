// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "crane_game_analyzer/metrics/attacker_metrics.hpp"

#include <algorithm>
#include <chrono>
#include <vector>

namespace crane::metrics
{

AttackerCandidateMetric::AttackerCandidateMetric()
: MetricBase(MetricId::ATTACKER_CANDIDATE, "AttackerCandidate")
{
}

auto AttackerCandidateMetric::compute(MetricContext & ctx) -> void
{
  const auto & world_model = *ctx.world_model;
  const auto is_allowed = [&](const Point & point) {
    return world_model.point_checker.isFieldInside(point) &&
           !world_model.point_checker.isPenaltyArea(point);
  };
  std::vector<AttackerSelector::Candidate> candidates;
  for (const auto & robot :
       ctx.world_model->ours().robotsWhere().available().excludeGoalie().get()) {
    candidates.push_back(
      {robot->id, estimateBallContactTime(
                    world_model.ball(), robot->pose.pos, robot->vel.linear,
                    world_model.getSlackConfig(), is_allowed)});
  }

  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  const auto selected = selector_.select(candidates, std::chrono::duration<double>(now).count());
  if (!selected) {
    ctx.analysis.recommended_attacker_id = -1;
    ctx.analysis.attacker_suitability_score = 0.0;
    return;
  }
  const double contact_time =
    std::ranges::find(candidates, *selected, &AttackerSelector::Candidate::id)->contact_time;
  ctx.analysis.recommended_attacker_id = *selected;
  ctx.analysis.attacker_suitability_score = 1.0 / (1.0 + contact_time);
}

}  // namespace crane::metrics
