// Copyright (c) 2025 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "bag_reader.hpp"

#include <zstd.h>

#include <cstdio>
#include <filesystem>
#include <map>
#include <mcap/reader.hpp>
#include <memory>
#include <optional>
#include <regex>
#include <rosx_introspection/deserializer.hpp>
#include <rosx_introspection/ros_parser.hpp>
#include <rosx_introspection/ros_type.hpp>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "msg_extractors.hpp"

namespace crane::bag
{

namespace
{

/// bag_path がディレクトリの場合、その中の .mcap ファイルを探して返す。
std::string resolve_mcap_path(const std::string & bag_path)
{
  std::filesystem::path p(bag_path);
  const auto throw_file_compressed = [](const std::filesystem::path & path) {
    throw std::runtime_error(
      "ファイル全体を圧縮した bag は読めません。先に展開してください: zstd -d " + path.string());
  };
  if (p.extension() == ".zstd") {
    throw_file_compressed(p);
  }
  if (std::filesystem::is_directory(p)) {
    std::filesystem::path compressed;
    for (const auto & entry : std::filesystem::directory_iterator(p)) {
      if (entry.path().extension() == ".mcap") {
        return entry.path().string();
      }
      if (entry.path().extension() == ".zstd") {
        compressed = entry.path();
      }
    }
    if (!compressed.empty()) {
      throw_file_compressed(compressed);
    }
    throw std::runtime_error("ディレクトリ内に .mcap ファイルが見つかりません: " + bag_path);
  }
  return bag_path;
}

/// メッセージの本体を CDR にする。`ros2 bag record --compression-mode message` の bag では
/// 本体が 1 件ずつ zstd で圧縮されている。圧縮の有無は metadata.yaml ではなく中身で見分ける。
/// 途中で止まった記録には metadata.yaml が無く、.mcap を直接渡されることもあるため。
/// CDR は必ず 0x00 で始まるので、zstd の先頭（0x28）と取り違えることはない。
class PayloadDecoder
{
public:
  RosMsgParser::Span<const uint8_t> decode(const uint8_t * data, size_t size)
  {
    if (size == 0) {
      throw std::runtime_error("本体が空です");
    }
    if (data[0] == 0x00) {
      return {data, size};
    }
    const auto content_size = ZSTD_getFrameContentSize(data, size);
    if (content_size == ZSTD_CONTENTSIZE_ERROR) {
      throw std::runtime_error("CDR でも zstd でもない形式です");
    }
    if (content_size == ZSTD_CONTENTSIZE_UNKNOWN) {
      throw std::runtime_error("zstd の展開後の大きさが記録されていません");
    }
    // 壊れた大きさのまま巨大な領域を確保しないための上限
    if (content_size > kMaxMessageSize) {
      throw std::runtime_error("zstd の展開後の大きさが異常です");
    }
    buffer_.resize(content_size);
    const size_t written =
      ZSTD_decompressDCtx(context_.get(), buffer_.data(), buffer_.size(), data, size);
    if (ZSTD_isError(written)) {
      throw std::runtime_error(std::string("zstd を展開できません: ") + ZSTD_getErrorName(written));
    }
    return {buffer_.data(), written};
  }

private:
  static constexpr size_t kMaxMessageSize = 256 * 1024 * 1024;  // [byte]
  std::unique_ptr<ZSTD_DCtx, decltype(&ZSTD_freeDCtx)> context_{ZSTD_createDCtx(), &ZSTD_freeDCtx};
  std::vector<uint8_t> buffer_;
};

/// トピックごとの、読めなかったメッセージの数と最初の理由
struct TopicReadResult
{
  size_t attempted = 0;
  size_t failed = 0;
  std::string first_error;
};

/// 読めなかったメッセージを stderr に知らせる。1 件も読めなければ例外にする
void report_failures(const std::map<std::string, TopicReadResult> & results)
{
  bool any_read = results.empty();
  std::string summary;
  for (const auto & [topic, result] : results) {
    any_read |= result.failed < result.attempted;
    if (result.failed > 0) {
      summary += "\n  " + topic + ": " + std::to_string(result.attempted) + " 件中 " +
                 std::to_string(result.failed) + " 件 (" + result.first_error + ")";
    }
  }
  if (!any_read) {
    throw std::runtime_error("bag のメッセージを読めません:" + summary);
  }
  if (!summary.empty()) {
    std::fprintf(stderr, "警告: 読めないメッセージを除いて解析します:%s\n", summary.c_str());
  }
}

std::string schema_data_to_string(const mcap::Schema & schema)
{
  return std::string(reinterpret_cast<const char *>(schema.data.data()), schema.data.size());
}

const std::unordered_set<std::string> & target_topics()
{
  static const std::unordered_set<std::string> s = {
    "/play_situation",         "/world_model", "/control_targets",      "/robot_commands",
    "/game_analysis",          "/rosout",      "/robot_select_results", "/referee",
    "/kick_prediction_traces", "/pass_plan",
  };
  return s;
}

/// bag を開いて要約まで読む。開けないか 1 件も読めなければ、理由を付けて例外にする
void open_bag(mcap::McapReader & reader, const std::string & bag_path)
{
  const std::string mcap_path = resolve_mcap_path(bag_path);
  auto status = reader.open(mcap_path);
  if (!status.ok()) {
    throw std::runtime_error(
      "mcapファイルを開けません: " + mcap_path + " (" + status.message + ")");
  }
  status = reader.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan);
  if (!status.ok()) {
    throw std::runtime_error("bag を読めません: " + mcap_path + " (" + status.message + ")");
  }
  // 末尾の footer は、記録が正常に終わったときだけ書かれる
  if (!reader.footer()) {
    const auto & stats = reader.statistics();
    if (!stats || stats->messageCount == 0) {
      throw std::runtime_error(
        "記録が正常に終わっていない bag で、読めるメッセージがありません: " + mcap_path);
    }
    std::fprintf(
      stderr, "警告: 記録が正常に終わっていない bag です。残っている範囲だけを読みます\n");
  }
}

/// readSummary 済みの McapReader から BagInfo を構築する共通ロジック
BagInfo populate_bag_info(const std::string & bag_path, const mcap::McapReader & reader)
{
  BagInfo info;
  info.path = bag_path;

  // McapReader::channels() / schemas() は const 参照ではなく「マップを値で」返す。
  //   auto it = reader.channels().find(id);          // 一時オブジェクトへのイテレータ
  //   if (it != reader.channels().end()) { ... }     // しかも別の一時オブジェクトの end()
  // と書くと、解放済みメモリを指すイテレータを別コンテナの終端と比較することになり、
  // 実際にトピック名・型・メッセージ数が入れ替わって出力されていた。
  // 必ずローカルにコピーしてから引くこと。
  const auto channels = reader.channels();
  const auto schemas = reader.schemas();

  const auto & stats = reader.statistics();
  if (stats.has_value()) {
    info.start_time_ns = static_cast<int64_t>(stats->messageStartTime);
    int64_t end_ns = static_cast<int64_t>(stats->messageEndTime);
    info.end_time_ns = end_ns;
    info.duration_sec = static_cast<double>(end_ns - info.start_time_ns) / 1e9;
    for (const auto & [ch_id, count] : stats->channelMessageCounts) {
      auto ch_it = channels.find(ch_id);
      if (ch_it != channels.end()) {
        info.topic_counts[ch_it->second->topic] += count;
      }
    }
  }

  for (const auto & [ch_id, ch] : channels) {
    // メッセージが 1 件も無いトピックも一覧には出す（統計には現れないため）
    info.topic_counts.try_emplace(ch->topic, 0);
    auto it = schemas.find(ch->schemaId);
    if (it != schemas.end()) {
      info.topic_types[ch->topic] = it->second->name;
    }
  }

  return info;
}

}  // namespace

BagInfo BagReader::read_info(const std::string & bag_path)
{
  mcap::McapReader reader;
  open_bag(reader, bag_path);
  BagInfo info = populate_bag_info(bag_path, reader);
  reader.close();
  return info;
}

BagData BagReader::read(const std::string & bag_path, const ReadOptions & opts)
{
  mcap::McapReader reader;
  open_bag(reader, bag_path);

  BagData data;
  data.info = populate_bag_info(bag_path, reader);

  // --- rosx_introspection パーサを構築 ---
  // readSummary() のスキーマID対応は bagによっては不正確なため、
  // メッセージイテレーション中に view.schema から直接登録する。
  RosMsgParser::ParsersCollection<RosMsgParser::ROS2_Deserializer> parsers;
  std::unordered_set<std::string> registered_topics;

  // /world_model の ball-only 用パーサ（ロボット配列を破棄する MaxArrayPolicy を適用）。
  // ParsersCollection は既定ポリシーで生成されるため、専用 Parser を別管理する。
  std::optional<RosMsgParser::Parser> wm_ball_only_parser;
  RosMsgParser::FlatMessage wm_ball_only_flat;
  RosMsgParser::ROS2_Deserializer wm_ball_only_deser;
  bool wm_ball_only_registered = false;

  // --- 読み込み対象トピック（空指定なら全デフォルトターゲット）---
  const std::unordered_set<std::string> & targets =
    opts.topics.empty() ? target_topics() : opts.topics;

  // --- トピックごとの読み込み時ダウンサンプル状態 ---
  std::unordered_map<std::string, int64_t> last_kept_ns;

  // --- 時間範囲フィルタを設定 ---
  mcap::Timestamp start_ts = 0;
  mcap::Timestamp end_ts = mcap::MaxTime;
  if (opts.time_range && data.info.start_time_ns != 0) {
    int64_t bag_start = data.info.start_time_ns;
    start_ts =
      static_cast<mcap::Timestamp>(bag_start + static_cast<int64_t>(opts.time_range->first * 1e9));
    end_ts =
      static_cast<mcap::Timestamp>(bag_start + static_cast<int64_t>(opts.time_range->second * 1e9));
  }

  // --- メッセージをワンパスで読み込み ---
  std::string first_problem;
  const auto on_problem = [&first_problem](const mcap::Status & problem) {
    if (first_problem.empty()) first_problem = problem.message;
  };
  PayloadDecoder payload_decoder;
  std::map<std::string, TopicReadResult> results;
  for (const auto & view : reader.readMessages(on_problem, start_ts, end_ts)) {
    const std::string & topic = view.channel->topic;
    if (targets.find(topic) == targets.end()) continue;

    const int64_t ts = static_cast<int64_t>(view.message.logTime);

    // 読み込み時ダウンサンプル（BagData::sample と同一の貪欲規則: last 初期値0）。
    // last_kept は「デシリアライズに成功して格納したフレーム」でのみ進める（下のpush後）。
    // 生ストリーム基準で進めると、デシリアライズに失敗するフレームがあったときに、
    // 格納済みフレームへ BagData::sample を掛けた場合と採用フレームがずれる。
    bool ds_candidate = false;
    {
      auto di = opts.downsample_interval_sec.find(topic);
      if (di != opts.downsample_interval_sec.end() && di->second > 0.0) {
        const int64_t interval_ns = static_cast<int64_t>(di->second * 1e9);
        auto lk = last_kept_ns.find(topic);
        const int64_t last = (lk != last_kept_ns.end()) ? lk->second : 0;
        if (ts - last < interval_ns) continue;  // 間隔未満はデシリアライズせずスキップ
        ds_candidate = true;                    // 採用候補。格納成功後に last_kept を進める
      }
    }

    const bool ball_only_wm = opts.world_model_ball_only && topic == "/world_model";

    // 初回出現時にパーサを登録（view.schema はチャンネルに紐付く正確なスキーマ）
    auto build_definition = [&]() {
      std::string definition = schema_data_to_string(*view.schema);
      // rosx_introspection は bounded sequence 記法 [<=N] を isArray=false に誤パースする。
      // [] (unbounded) に正規化して可変長シーケンスとして正しく扱わせる。
      return std::regex_replace(definition, std::regex(R"(\[<=\d+\])"), "[]");
    };
    if (ball_only_wm) {
      if (!wm_ball_only_registered && view.schema && view.schema->encoding == "ros2msg") {
        wm_ball_only_parser.emplace(
          topic, RosMsgParser::ROSType(view.schema->name), build_definition());
        // ロボット配列（要素数 > 1）を破棄し、ball_info/field_info 等のスカラのみ抽出する。
        wm_ball_only_parser->setMaxArrayPolicy(RosMsgParser::Parser::DISCARD_LARGE_ARRAYS, 1);
        wm_ball_only_registered = true;
      }
    } else if (registered_topics.find(topic) == registered_topics.end()) {
      if (view.schema && view.schema->encoding == "ros2msg") {
        parsers.registerParser(topic, RosMsgParser::ROSType(view.schema->name), build_definition());
        registered_topics.insert(topic);
      }
    }

    const uint8_t * raw = reinterpret_cast<const uint8_t *>(view.message.data);
    size_t raw_size = view.message.dataSize;

    auto & result = results[topic];
    ++result.attempted;
    try {
      // ROS2_Deserializer (CDR) が encapsulation header（00 01 00 00）を自前で読み込む。
      // スキップせずそのまま渡す。
      const auto buf = payload_decoder.decode(raw, raw_size);
      const RosMsgParser::FlatMessage * flat = nullptr;
      if (ball_only_wm) {
        if (wm_ball_only_parser) {
          // 配列破棄により false が返るが、ball_info/field_info は抽出済み。
          wm_ball_only_parser->deserialize(buf, &wm_ball_only_flat, &wm_ball_only_deser);
          flat = &wm_ball_only_flat;
        }
      } else {
        flat = parsers.deserialize(topic, buf);
      }
      if (!flat) throw std::runtime_error("bag に ros2msg 形式の型定義がありません");

      // opts.topics に含めるトピックは必ず下のいずれかの分岐で push すること。
      // 分岐の無いトピックを追加すると、格納せずに ds_candidate のカーソルだけ進み
      // ダウンサンプルの整合性が崩れる。
      if (topic == "/play_situation") {
        data.play_situations.push_back({ts, extract_play_situation(*flat)});
      } else if (topic == "/world_model") {
        data.world_models.push_back({ts, extract_world_model(*flat)});
      } else if (topic == "/control_targets") {
        data.control_targets.push_back({ts, extract_robot_commands(*flat)});
      } else if (topic == "/robot_commands") {
        data.robot_commands.push_back({ts, extract_robot_commands(*flat)});
      } else if (topic == "/game_analysis") {
        data.game_analyses.push_back({ts, extract_game_analysis(*flat)});
      } else if (topic == "/pass_plan") {
        data.pass_plans.push_back({ts, extract_pass_plan(*flat)});
      } else if (topic == "/robot_select_results") {
        data.robot_select_results.push_back({ts, extract_robot_select_results(*flat)});
      } else if (topic == "/rosout") {
        data.rosout.push_back({ts, extract_log_message(*flat)});
      } else if (topic == "/referee") {
        data.referees.push_back({ts, extract_referee(*flat)});
      } else if (topic == "/kick_prediction_traces") {
        data.kick_prediction_traces.push_back({ts, extract_kick_prediction_trace(*flat)});
      }

      // 格納に成功したフレームでのみダウンサンプルのカーソルを進める。
      if (ds_candidate) last_kept_ns[topic] = ts;
    } catch (const std::exception & e) {
      // 読めないメッセージは飛ばして数え、最後にまとめて知らせる。
      // last_kept は進めないため、次フレームが同じ間隔基準で再評価される。
      if (result.failed++ == 0) result.first_error = e.what();
    }
  }

  reader.close();
  if (!first_problem.empty()) {
    if (results.empty()) {
      throw std::runtime_error("bag が壊れていて、対象のメッセージを読めません: " + first_problem);
    }
    std::fprintf(
      stderr, "警告: bag に壊れた部分があります。読めた範囲だけを解析します: %s\n",
      first_problem.c_str());
  }
  report_failures(results);
  return data;
}

}  // namespace crane::bag
