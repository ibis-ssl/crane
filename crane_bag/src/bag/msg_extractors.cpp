// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "msg_extractors.hpp"

#include <cmath>
#include <optional>
#include <string_view>
#include <unordered_map>

namespace crane::bag
{

namespace
{

// ─── FlatMessage アクセサユーティリティ ────────────────────────────────────────

/// FlatMessage の数値フィールド（value）を suffix でルックアップするキャッシュ。
/// 構築コストを避けるため、呼び出し元が毎回再構築せずに再利用できるよう設計。
struct FlatValueMap
{
  std::unordered_map<std::string, double> numeric;
  std::unordered_map<std::string, std::string> text;
  std::string prefix;

  explicit FlatValueMap(const RosMsgParser::FlatMessage & flat)
  {
    auto find_prefix = [](const std::string & path) {
      auto pos = path.find('/', 1);
      return pos != std::string::npos ? path.substr(0, pos) : path;
    };
    if (!flat.value.empty()) prefix = find_prefix(flat.value[0].first.toStdString());
    for (const auto & [fv, var] : flat.value) {
      if (var.getTypeID() == RosMsgParser::STRING) {
        text[fv.toStdString()] = var.extract<std::string>();
      } else if (var.getTypeID() == RosMsgParser::INT64) {
        // convert<double>() は 2^53 を超える整数（ナノ秒の時刻など）で丸めが出ると例外を投げる
        numeric[fv.toStdString()] = static_cast<double>(var.extract<int64_t>());
      } else if (var.getTypeID() == RosMsgParser::UINT64) {
        numeric[fv.toStdString()] = static_cast<double>(var.extract<uint64_t>());
      } else {
        numeric[fv.toStdString()] = var.convert<double>();
      }
    }
  }

  double get_d_exact(const std::string & path, double def = 0.0) const
  {
    auto it = numeric.find(path);
    return it != numeric.end() ? it->second : def;
  }
  int32_t get_i32(const std::string & path) const
  {
    return static_cast<int32_t>(get_d_exact(path));
  }
  uint32_t get_u32(const std::string & path) const
  {
    return static_cast<uint32_t>(get_d_exact(path));
  }
  float get_f(const std::string & path) const { return static_cast<float>(get_d_exact(path)); }
  uint8_t get_u8(const std::string & path) const { return static_cast<uint8_t>(get_d_exact(path)); }
  bool get_b(const std::string & path) const { return get_d_exact(path) != 0.0; }

  std::string get_s_exact(const std::string & path, const std::string & def = "") const
  {
    auto it = text.find(path);
    return it != text.end() ? it->second : def;
  }

  std::optional<double> find_first_nonzero(std::initializer_list<std::string> keys) const
  {
    for (const auto & k : keys) {
      auto it = numeric.find(k);
      if (it != numeric.end() && it->second != 0.0) return it->second;
    }
    return std::nullopt;
  }

  // keys を順に検索し最初に見つかった値を返す（ゼロ含む）
  std::optional<double> find_first(std::initializer_list<std::string> keys) const
  {
    for (const auto & k : keys) {
      auto it = numeric.find(k);
      if (it != numeric.end()) return it->second;
    }
    return std::nullopt;
  }

  // 配列の要素数をカウント（rosx_introspectionは "prefix[N]/field" 形式でキーを生成する）
  size_t count_array(const std::string & prefix) const
  {
    size_t max_idx = 0;
    bool found = false;

    auto scan_key = [&](const std::string & k) {
      if (k.size() <= prefix.size() || k.compare(0, prefix.size(), prefix) != 0) return;
      size_t start = prefix.size();
      if (k[start] != '[') return;
      size_t close = k.find(']', start + 1);
      if (close == std::string::npos) return;
      try {
        size_t idx = std::stoull(k.substr(start + 1, close - start - 1));
        if (idx >= max_idx) max_idx = idx + 1;
        found = true;
      } catch (...) {
      }
    };
    for (const auto & [k, v] : numeric) scan_key(k);
    for (const auto & [k, v] : text) scan_key(k);
    return found ? max_idx : 0;
  }

  // 配列要素の完全パスを生成するヘルパー（rosx_introspectionの "prefix[N]/field" 形式）
  static std::string arr_path(const std::string & prefix, size_t idx, const std::string & field)
  {
    return prefix + "[" + std::to_string(idx) + "]/" + field;
  }
};

}  // namespace

// ─── WorldModel ───────────────────────────────────────────────────────────────

WorldModel extract_world_model(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  WorldModel wm;

  wm.ball_info.position.x = m.get_d_exact(p + "/ball_info/position/x");
  wm.ball_info.position.y = m.get_d_exact(p + "/ball_info/position/y");
  wm.ball_info.position.z = m.get_d_exact(p + "/ball_info/position/z");
  wm.ball_info.velocity.x = m.get_d_exact(p + "/ball_info/velocity/x");
  wm.ball_info.velocity.y = m.get_d_exact(p + "/ball_info/velocity/y");

  wm.field_info.x = m.get_d_exact(p + "/field_info/x");
  wm.field_info.y = m.get_d_exact(p + "/field_info/y");

  // goal_size（ゴール判定の幅に使う。未記録の古いbagでは 0 のまま）
  wm.goal_size.x = m.get_d_exact(p + "/goal_size/x");
  wm.goal_size.y = m.get_d_exact(p + "/goal_size/y");

  wm.is_yellow = m.get_d_exact(p + "/is_yellow") != 0.0;

  // on_positive_half（自陣が +x 側か）
  wm.on_positive_half = m.get_d_exact(p + "/on_positive_half") != 0.0;

  auto fill_robots = [&](const std::string & prefix, std::vector<RobotInfo> & out) {
    size_t n = m.count_array(prefix);
    out.resize(n);
    for (size_t i = 0; i < n; ++i) {
      auto & r = out[i];
      r.id = static_cast<uint8_t>(m.get_d_exact(FlatValueMap::arr_path(prefix, i, "id")));
      r.pose.x = m.get_d_exact(FlatValueMap::arr_path(prefix, i, "pose/x"));
      r.pose.y = m.get_d_exact(FlatValueMap::arr_path(prefix, i, "pose/y"));
      r.pose.theta = m.get_d_exact(FlatValueMap::arr_path(prefix, i, "pose/theta"));
      r.velocity.x = m.get_d_exact(FlatValueMap::arr_path(prefix, i, "velocity/x"));
      r.velocity.y = m.get_d_exact(FlatValueMap::arr_path(prefix, i, "velocity/y"));
      r.available_vision =
        m.get_d_exact(FlatValueMap::arr_path(prefix, i, "available_vision")) != 0.0;
      r.ball_contact_last_ns =
        static_cast<int64_t>(m.get_d_exact(
          FlatValueMap::arr_path(prefix, i, "ball_contact/last_contacted_time/sec"))) *
          1'000'000'000LL +
        static_cast<int64_t>(m.get_d_exact(
          FlatValueMap::arr_path(prefix, i, "ball_contact/last_contacted_time/nanosec")));
    }
  };
  fill_robots(p + "/robot_info_ours", wm.robot_info_ours);
  fill_robots(p + "/robot_info_theirs", wm.robot_info_theirs);

  // header stamp（ball_contact と同一クロックでの時刻基準）
  wm.header_stamp_ns =
    static_cast<int64_t>(m.get_d_exact(p + "/header/stamp/sec")) * 1'000'000'000LL +
    static_cast<int64_t>(m.get_d_exact(p + "/header/stamp/nanosec"));

  // 内包 game_analysis の抜粋（パス解析用）。ball-only モードや古いbagでは既定値のまま。
  const std::string ga = p + "/game_analysis";
  wm.pass_target_id = static_cast<int32_t>(m.get_d_exact(ga + "/pass_target_id", -1.0));
  wm.recommended_pass_receiver_id =
    static_cast<int32_t>(m.get_d_exact(ga + "/recommended_pass_receiver_id", -1.0));
  const std::string ok_prefix = ga + "/ongoing_kick";
  if (m.count_array(ok_prefix) > 0) {
    wm.ongoing_kick.present = true;
    wm.ongoing_kick.kicker_id =
      static_cast<int32_t>(m.get_d_exact(FlatValueMap::arr_path(ok_prefix, 0, "kicker_id"), -1.0));
    wm.ongoing_kick.is_kicker_friend =
      m.get_d_exact(FlatValueMap::arr_path(ok_prefix, 0, "is_kicker_friend")) != 0.0;
    wm.ongoing_kick.origin.x = m.get_d_exact(FlatValueMap::arr_path(ok_prefix, 0, "origin_x"));
    wm.ongoing_kick.origin.y = m.get_d_exact(FlatValueMap::arr_path(ok_prefix, 0, "origin_y"));
    wm.ongoing_kick.direction = m.get_d_exact(FlatValueMap::arr_path(ok_prefix, 0, "direction"));
  }

  return wm;
}

// ─── PlaySituation ────────────────────────────────────────────────────────────

PlaySituation extract_play_situation(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  PlaySituation ps;
  ps.command_name = m.get_s_exact(p + "/command/name");
  ps.reason_text = m.get_s_exact(p + "/reason_text");
  return ps;
}

// ─── RobotCommands ────────────────────────────────────────────────────────────

RobotCommands extract_robot_commands(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  RobotCommands rc;
  const std::string cmds_prefix = p + "/robot_commands";
  size_t n = m.count_array(cmds_prefix);
  rc.robot_commands.resize(n);

  for (size_t i = 0; i < n; ++i) {
    auto & cmd = rc.robot_commands[i];
    auto ap = [&](const std::string & f) { return FlatValueMap::arr_path(cmds_prefix, i, f); };
    cmd.robot_id = m.get_u8(ap("robot_id"));
    cmd.kick_power = m.get_f(ap("kick_power"));
    cmd.dribble_power = m.get_f(ap("dribble_power"));
    cmd.stop_flag = m.get_b(ap("stop_flag"));
    cmd.chip_enable = m.get_b(ap("chip_enable"));
    cmd.control_mode = m.get_u8(ap("control_mode"));
    cmd.current_pose.x = m.get_d_exact(ap("current_pose/x"));
    cmd.current_pose.y = m.get_d_exact(ap("current_pose/y"));
    cmd.current_pose.theta = m.get_d_exact(ap("current_pose/theta"));
    cmd.current_velocity.x = m.get_d_exact(ap("current_velocity/x"));
    cmd.current_velocity.y = m.get_d_exact(ap("current_velocity/y"));
    cmd.planner_name = m.get_s_exact(ap("planner_name"));

    const std::string pf_prefix = ap("planning_factors");
    cmd.planning_factors.resize(m.count_array(pf_prefix));
    for (size_t j = 0; j < cmd.planning_factors.size(); ++j) {
      cmd.planning_factors[j].name = m.get_s_exact(FlatValueMap::arr_path(pf_prefix, j, "name"));
      cmd.planning_factors[j].value = m.get_s_exact(FlatValueMap::arr_path(pf_prefix, j, "value"));
    }

    const std::string pos_prefix = ap("position_target_mode");
    cmd.position_target_mode.resize(m.count_array(pos_prefix));
    for (size_t j = 0; j < cmd.position_target_mode.size(); ++j) {
      cmd.position_target_mode[j].target_x =
        m.get_f(FlatValueMap::arr_path(pos_prefix, j, "target_x"));
      cmd.position_target_mode[j].target_y =
        m.get_f(FlatValueMap::arr_path(pos_prefix, j, "target_y"));
      cmd.position_target_mode[j].terminal_velocity_x =
        m.get_f(FlatValueMap::arr_path(pos_prefix, j, "terminal_velocity_x"));
      cmd.position_target_mode[j].terminal_velocity_y =
        m.get_f(FlatValueMap::arr_path(pos_prefix, j, "terminal_velocity_y"));
    }

    const std::string vel_prefix = ap("polar_velocity_target_mode");
    cmd.polar_velocity_target_mode.resize(m.count_array(vel_prefix));
    for (size_t j = 0; j < cmd.polar_velocity_target_mode.size(); ++j) {
      cmd.polar_velocity_target_mode[j].target_velocity_r =
        m.get_f(FlatValueMap::arr_path(vel_prefix, j, "target_velocity_r"));
      cmd.polar_velocity_target_mode[j].target_velocity_theta =
        m.get_f(FlatValueMap::arr_path(vel_prefix, j, "target_velocity_theta"));
    }
  }

  return rc;
}

// ─── GameAnalysis ─────────────────────────────────────────────────────────────

GameAnalysis extract_game_analysis(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  GameAnalysis ga;
  ga.recommended_attacker_id = m.get_i32(p + "/recommended_attacker_id");
  ga.attacker_suitability_score = m.get_f(p + "/attacker_suitability_score");
  ga.pass_target_id = static_cast<int32_t>(m.get_d_exact(p + "/pass_target_id", -1.0));
  return ga;
}

// ─── PassPlan ─────────────────────────────────────────────────────────────────

PassPlan extract_pass_plan(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  PassPlan plan;
  plan.plan_id = m.get_u32(p + "/plan_id");
  plan.state = m.get_u8(p + "/state");
  plan.kicker_id = m.get_i32(p + "/kicker_id");
  plan.receiver_id = m.get_i32(p + "/receiver_id");
  return plan;
}

// ─── RobotSelectResults ───────────────────────────────────────────────────────

RobotSelectResults extract_robot_select_results(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  RobotSelectResults rsr;
  const std::string results_prefix = p + "/results";
  size_t n = m.count_array(results_prefix);
  rsr.results.resize(n);

  for (size_t i = 0; i < n; ++i) {
    auto & r = rsr.results[i];
    r.name = m.get_s_exact(FlatValueMap::arr_path(results_prefix, i, "name"));

    const std::string robots_prefix = FlatValueMap::arr_path(results_prefix, i, "selected_robots");
    size_t n_robots = m.count_array(robots_prefix);
    r.selected_robots.resize(n_robots);
    for (size_t j = 0; j < n_robots; ++j) {
      // selected_robots の要素はプリミティブ (uint8) なのでサブフィールドを持たず、
      // "selected_robots[j]" がそのままキーになる
      const std::string elem_key = robots_prefix + "[" + std::to_string(j) + "]";
      auto it = m.numeric.find(elem_key);
      r.selected_robots[j] = (it != m.numeric.end()) ? static_cast<uint8_t>(it->second) : 0;
    }
  }

  return rsr;
}

// ─── LogMessage (rosout) ─────────────────────────────────────────────────────

LogMessage extract_log_message(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  LogMessage log;
  log.level = m.get_u8(p + "/level");
  log.name = m.get_s_exact(p + "/name");
  log.msg = m.get_s_exact(p + "/msg");
  return log;
}

// ─── Referee ─────────────────────────────────────────────────────────────────

Referee extract_referee(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  auto fill_team = [&](TeamInfo & ti, const std::string & cp) {
    ti.name = m.get_s_exact(cp + "/name");
    ti.score = m.get_u32(cp + "/score");
    ti.yellow_cards = m.get_u32(cp + "/yellow_cards");
    ti.red_cards = m.get_u32(cp + "/red_cards");
    ti.foul_counter = m.get_u32(cp + "/foul_counter");
    ti.goalkeeper = m.get_u32(cp + "/goalkeeper");
  };

  Referee ref;
  ref.command_value = m.get_i32(p + "/command/value");
  ref.command_counter = m.get_u32(p + "/command_counter");
  ref.stage_value = m.get_i32(p + "/stage/value");
  ref.has_field = m.get_u32(p + "/has_field");
  ref.current_action_time_remaining = m.get_i32(p + "/current_action_time_remaining");
  fill_team(ref.yellow, p + "/yellow");
  fill_team(ref.blue, p + "/blue");
  // designated_position（has_field にかかわらず値を読む。表示側でフラグチェック）
  ref.designated_position_x = m.get_f(p + "/designated_position/x");
  ref.designated_position_y = m.get_f(p + "/designated_position/y");
  ref.next_command_value = m.get_i32(p + "/next_command/value");

  const std::string ge_prefix = p + "/game_events";
  size_t n_ge = m.count_array(ge_prefix);
  ref.game_events.resize(n_ge);

  for (size_t i = 0; i < n_ge; ++i) {
    auto & ge = ref.game_events[i];
    ge.type_value = m.get_i32(FlatValueMap::arr_path(ge_prefix, i, "type/value"));

    // 全サブフィールドが存在するため、各フィールドは複数候補パスから最初の有効値を採用
    const std::string ev = FlatValueMap::arr_path(ge_prefix, i, "event");

    if (
      auto v = m.find_first_nonzero({
        ev + "/bot_crash_unique/by_team/value",
        ev + "/bot_crash_unique_skipped/by_team/value",
        ev + "/bot_too_fast_in_stop/by_team/value",
        ev + "/bot_pushed_bot/by_team/value",
        ev + "/bot_pushed_bot_skipped/by_team/value",
        ev + "/bot_dribbled_ball_too_far/by_team/value",
        ev + "/keeper_held_ball/by_team/value",
        ev + "/defender_in_defense_area/by_team/value",
        ev + "/attacker_too_close_to_defense_area/by_team/value",
        ev + "/attacker_touched_ball_in_defense_area/by_team/value",
        ev + "/bot_held_ball_deliberately/by_team/value",
        ev + "/bot_interfered_placement/by_team/value",
        ev + "/attacker_double_touched_ball/by_team/value",
        ev + "/bot_kicked_ball_too_fast/by_team/value",
        ev + "/aimless_kick/by_team/value",
      }))
      ge.by_team_value = static_cast<int32_t>(*v);

    if (
      auto v = m.find_first(
        {ev + "/bot_crash_unique/violator", ev + "/bot_crash_unique_skipped/violator"}))
      ge.violator = static_cast<uint32_t>(*v);

    if (
      auto v =
        m.find_first({ev + "/bot_crash_unique/victim", ev + "/bot_crash_unique_skipped/victim"}))
      ge.victim = static_cast<uint32_t>(*v);
    if (ge.victim == 0)
      if (
        auto v =
          m.find_first({ev + "/bot_pushed_bot/victim", ev + "/bot_pushed_bot_skipped/victim"}))
        ge.victim = static_cast<uint32_t>(*v);

    if (
      auto v = m.find_first_nonzero({
        ev + "/bot_too_fast_in_stop/by_bot",
        ev + "/bot_dribbled_ball_too_far/by_bot",
        ev + "/defender_in_defense_area/by_bot",
        ev + "/attacker_too_close_to_defense_area/by_bot",
        ev + "/attacker_touched_ball_in_defense_area/by_bot",
        ev + "/bot_held_ball_deliberately/by_bot",
        ev + "/bot_interfered_placement/by_bot",
        ev + "/attacker_double_touched_ball/by_bot",
        ev + "/bot_kicked_ball_too_fast/by_bot",
        ev + "/aimless_kick/by_bot",
      }))
      ge.by_bot = static_cast<uint32_t>(*v);

    // location（bot_crash_unique 優先、次いで各種イベント）
    for (const auto & sub : {
           std::string("bot_crash_unique"),
           std::string("bot_too_fast_in_stop"),
           std::string("bot_pushed_bot"),
           std::string("bot_pushed_bot_skipped"),
           std::string("keeper_held_ball"),
           std::string("defender_in_defense_area"),
           std::string("attacker_too_close_to_defense_area"),
           std::string("attacker_touched_ball_in_defense_area"),
           std::string("bot_held_ball_deliberately"),
           std::string("attacker_double_touched_ball"),
           std::string("aimless_kick"),
         }) {
      auto xi = m.numeric.find(ev + "/" + sub + "/location/x");
      auto yi = m.numeric.find(ev + "/" + sub + "/location/y");
      if (
        xi != m.numeric.end() &&
        (xi->second != 0.0 || (yi != m.numeric.end() && yi->second != 0.0))) {
        ge.location_x = static_cast<float>(xi->second);
        ge.location_y = yi != m.numeric.end() ? static_cast<float>(yi->second) : 0.0f;
        break;
      }
    }

    if (
      auto v = m.find_first(
        {ev + "/bot_crash_unique/crash_speed", ev + "/bot_crash_unique_skipped/crash_speed"}))
      ge.crash_speed = static_cast<float>(*v);
    if (auto v = m.find_first({ev + "/bot_too_fast_in_stop/speed"}))
      ge.speed = static_cast<float>(*v);
    if (auto v = m.find_first({ev + "/keeper_held_ball/duration"}))
      ge.duration = static_cast<float>(*v);
  }

  return ref;
}

// ─── KickPredictionTrace ────────────────────────────────────────────────────

KickPredictionTraceData extract_kick_prediction_trace(const RosMsgParser::FlatMessage & flat)
{
  const FlatValueMap m(flat);
  const std::string & p = m.prefix;

  KickPredictionTraceData tr;
  tr.reference_timestamp_ns = static_cast<int64_t>(m.get_d_exact(p + "/reference_timestamp_ns"));
  tr.trace_id = m.get_u32(p + "/trace_id");

  const std::string pp = p + "/prediction_point";
  if (m.count_array(pp) > 0) {
    tr.has_prediction = true;
    tr.source = m.get_s_exact(FlatValueMap::arr_path(pp, 0, "source"));
    tr.kick_power = m.get_d_exact(FlatValueMap::arr_path(pp, 0, "kick_power"));
    tr.is_chip_kick = m.get_d_exact(FlatValueMap::arr_path(pp, 0, "is_chip_kick")) != 0.0;
    tr.predicted_ball_speed = m.get_d_exact(FlatValueMap::arr_path(pp, 0, "predicted_ball_speed"));
    tr.predicted_stop_distance =
      m.get_d_exact(FlatValueMap::arr_path(pp, 0, "predicted_stop_distance"));
  }

  const std::string ac = p + "/actual";
  if (m.count_array(ac) > 0) {
    tr.has_actual = true;
    tr.actual_ball_speed = m.get_d_exact(FlatValueMap::arr_path(ac, 0, "actual_ball_speed"));
    tr.actual_stop_distance = m.get_d_exact(FlatValueMap::arr_path(ac, 0, "actual_stop_distance"));
    tr.speed_error = m.get_d_exact(FlatValueMap::arr_path(ac, 0, "speed_error"));
    tr.speed_error_percent = m.get_d_exact(FlatValueMap::arr_path(ac, 0, "speed_error_percent"));
    tr.distance_error = m.get_d_exact(FlatValueMap::arr_path(ac, 0, "distance_error"));
    tr.distance_error_percent =
      m.get_d_exact(FlatValueMap::arr_path(ac, 0, "distance_error_percent"));
  }

  return tr;
}

}  // namespace crane::bag
