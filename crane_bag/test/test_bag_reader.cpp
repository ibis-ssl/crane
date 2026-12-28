// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>
#include <zstd.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mcap/writer.hpp>
#include <string>
#include <vector>

#include "bag_reader.hpp"

namespace cb = crane::bag;
namespace fs = std::filesystem;

namespace
{

using Bytes = std::vector<uint8_t>;

constexpr int kMessageCount = 5;

Bytes pass_plan_cdr(uint32_t plan_id)
{
  Bytes cdr = {0, 1, 0, 0};  // リトルエンディアンの CDR
  for (int shift = 0; shift < 32; shift += 8) {
    cdr.push_back(static_cast<uint8_t>(plan_id >> shift));
  }
  return cdr;
}

Bytes compress(const Bytes & raw)
{
  Bytes out(ZSTD_compressBound(raw.size()));
  out.resize(ZSTD_compress(out.data(), out.size(), raw.data(), raw.size(), 1));
  return out;
}

class BagReaderTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = fs::path(::testing::TempDir()) / (std::string("test_bag_reader_") + info->name());
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }

  /// metadata.yaml の無い bag を書く
  std::string write_bag(
    const std::vector<Bytes> & payloads, const std::string & topic = "/pass_plan",
    const std::string & type = "crane_msgs/msg/PassPlan",
    const std::string & definition = "uint32 plan_id\n")
  {
    const std::string path = (dir_ / "bag_0.mcap").string();
    mcap::McapWriterOptions options("ros2");
    options.compression = mcap::Compression::None;
    options.chunkSize = 1;  // 1 件ごとにチャンクを閉じ、途中で切っても前半が残るようにする
    mcap::McapWriter writer;
    EXPECT_TRUE(writer.open(path, options).ok());
    mcap::Schema schema(type, "ros2msg", definition);
    writer.addSchema(schema);
    mcap::Channel channel(topic, "cdr", schema.id);
    writer.addChannel(channel);
    for (size_t i = 0; i < payloads.size(); ++i) {
      mcap::Message message;
      message.channelId = channel.id;
      message.logTime = message.publishTime = (i + 1) * 1'000'000'000ULL;
      message.data = reinterpret_cast<const std::byte *>(payloads[i].data());
      message.dataSize = payloads[i].size();
      EXPECT_TRUE(writer.write(message).ok());
    }
    writer.close();
    return path;
  }

  fs::path dir_;
};

std::vector<Bytes> plans(bool compressed)
{
  std::vector<Bytes> out;
  for (uint32_t id = 1; id <= kMessageCount; ++id) {
    out.push_back(compressed ? compress(pass_plan_cdr(id)) : pass_plan_cdr(id));
  }
  return out;
}

void expect_all_plans(const cb::BagData & data)
{
  ASSERT_EQ(data.pass_plans.size(), static_cast<size_t>(kMessageCount));
  for (uint32_t i = 0; i < kMessageCount; ++i) {
    EXPECT_EQ(data.pass_plans[i].msg.plan_id, i + 1);
  }
}

template <typename F>
std::string error_of(F && f)
{
  try {
    f();
  } catch (const std::exception & e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST_F(BagReaderTest, ReadsUncompressedMessages)
{
  expect_all_plans(cb::BagReader::read(write_bag(plans(false))));
}

TEST_F(BagReaderTest, ReadsZstdMessagesFromFileAndDirectory)
{
  const std::string path = write_bag(plans(true));
  expect_all_plans(cb::BagReader::read(path));
  expect_all_plans(cb::BagReader::read(dir_.string()));
}

/// plan_id のメッセージの途中で bag を切る
void truncate_at(const std::string & path, uint32_t plan_id)
{
  const Bytes payload = compress(pass_plan_cdr(plan_id));
  std::ifstream in(path, std::ios::binary);
  const std::string content((std::istreambuf_iterator<char>(in)), {});
  const auto cut = content.find(std::string(payload.begin(), payload.end()));
  ASSERT_NE(cut, std::string::npos);
  fs::resize_file(path, cut + 2);
}

TEST_F(BagReaderTest, ReadsFirstPartOfTruncatedBagWithWarning)
{
  const std::string path = write_bag(plans(true));
  truncate_at(path, 4);

  ::testing::internal::CaptureStderr();
  const auto data = cb::BagReader::read(path);
  EXPECT_NE(
    ::testing::internal::GetCapturedStderr().find("正常に終わっていない"), std::string::npos);
  EXPECT_EQ(data.pass_plans.size(), 3u);
}

TEST_F(BagReaderTest, ThrowsWhenTruncatedBeforeFirstMessage)
{
  const std::string path = write_bag(plans(true));
  truncate_at(path, 1);
  EXPECT_NE(
    error_of([&] { cb::BagReader::read_info(path); }).find("正常に終わっていない"),
    std::string::npos);
  EXPECT_NE(
    error_of([&] { cb::BagReader::read(path); }).find("正常に終わっていない"), std::string::npos);
}

TEST_F(BagReaderTest, BrokenMessageIsSkippedWithReason)
{
  auto payloads = plans(true);
  payloads[2].pop_back();
  ::testing::internal::CaptureStderr();
  const auto data = cb::BagReader::read(write_bag(payloads));
  const std::string warning = ::testing::internal::GetCapturedStderr();
  EXPECT_NE(warning.find("/pass_plan: 5 件中 1 件"), std::string::npos) << warning;
  EXPECT_EQ(data.pass_plans.size(), 4u);
}

TEST_F(BagReaderTest, ThrowsWithReasonWhenNothingIsReadable)
{
  const std::string path = write_bag({{0x04, 0x22, 0x4d, 0x18, 0x00}});  // LZ4
  const std::string error = error_of([&] { cb::BagReader::read(path); });
  EXPECT_NE(error.find("CDR でも zstd でもない"), std::string::npos) << error;
}

TEST_F(BagReaderTest, ThrowsWhenAllPayloadsAreEmpty)
{
  const std::string path = write_bag({{}, {}});
  const std::string error = error_of([&] { cb::BagReader::read(path); });
  EXPECT_NE(error.find("本体が空"), std::string::npos) << error;
}

TEST_F(BagReaderTest, ThrowsWhenDeclaredSizeIsAbnormal)
{
  // 展開後の大きさに 2^40 バイトと書いた zstd の先頭（8 バイトの大きさ・単一セグメント）
  const std::string path = write_bag({{0x28, 0xb5, 0x2f, 0xfd, 0xe0, 0, 0, 0, 0, 0, 1, 0, 0}});
  const std::string error = error_of([&] { cb::BagReader::read(path); });
  EXPECT_NE(error.find("大きさが異常"), std::string::npos) << error;
}

TEST_F(BagReaderTest, ThrowsWhenDataIsBrokenBeforeFirstMessage)
{
  const std::string path = write_bag(plans(true));
  // 先頭のチャンク（opcode 0x06）の長さを壊す。末尾の要約は読めるまま残る
  std::fstream file(path, std::ios::in | std::ios::out | std::ios::binary);
  file.seekg(8);
  while (file.peek() != 0x06) {
    file.get();
    uint64_t length = 0;
    file.read(reinterpret_cast<char *>(&length), sizeof(length));
    file.seekg(static_cast<std::streamoff>(length), std::ios::cur);
    ASSERT_TRUE(file.good());
  }
  file.seekp(static_cast<std::streamoff>(file.tellg()) + 1);
  file.write("\xff\xff\xff\xff\xff\xff\xff\x7f", 8);
  file.close();

  ::testing::internal::CaptureStderr();
  const std::string error = error_of([&] { cb::BagReader::read(path); });
  ::testing::internal::GetCapturedStderr();
  EXPECT_NE(error.find("壊れていて"), std::string::npos) << error;
}

TEST_F(BagReaderTest, ReadsNanosecondTimestampNotRepresentableAsDouble)
{
  constexpr int64_t kStampNs = 1'798'267'715'960'831'357;
  Bytes cdr = {0, 1, 0, 0};
  for (int shift = 0; shift < 64; shift += 8) {
    cdr.push_back(static_cast<uint8_t>(kStampNs >> shift));
  }
  const auto data = cb::BagReader::read(write_bag(
    {cdr}, "/kick_prediction_traces", "crane_msgs/msg/KickPredictionTrace",
    "int64 reference_timestamp_ns\n"));
  ASSERT_EQ(data.kick_prediction_traces.size(), 1u);
  EXPECT_NEAR(
    static_cast<double>(data.kick_prediction_traces[0].msg.reference_timestamp_ns - kStampNs), 0.0,
    256.0);
}

TEST_F(BagReaderTest, FileCompressedBagIsRejectedWithInstruction)
{
  std::ofstream(dir_ / "bag_0.mcap.zstd") << "x";
  for (const auto & path : {dir_, dir_ / "bag_0.mcap.zstd"}) {
    const std::string error = error_of([&] { cb::BagReader::read_info(path.string()); });
    EXPECT_NE(error.find("zstd -d"), std::string::npos) << error;
  }
}
